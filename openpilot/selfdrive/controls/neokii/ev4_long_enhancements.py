"""EV4 longitudinal enhancements ported from kovapilot with EV4 safety gating.

Contains:
- SpeedRamp: analytic 3-phase jerk-limited S-curve speed camera deceleration profile
- FreeRoadRaise: city/suburban (<52 km/h) clear-road acceleration raise (lifts model candidate only)
- FollowBoost: accelerating-lead follow boost with 3-tier exit + 1s cooldown
- curve_over_steer_limit: widens a_cruise_min (-0.5 -> -1.2 m/s^2) only on steer-saturating bends
- LaunchEnhancer: 30m rolling-lead tracking, model 10s speed gate, 0.5s release confirm, 3s LeadDepartedAlert
- LongDecisionTracer: logs winning candidate/stop/wait transitions to ev4_feature_diag
"""
from __future__ import annotations

import json
import math
import os
import time
from typing import Any

import numpy as np

from openpilot.selfdrive.controls.neokii.ev4_feature_diag import log_feature_event

LEAD_DEPARTED_SHM_PATH = "/dev/shm/ev4_lead_departed.json"


# ---------------------------------------------------------------------------
# 1. Analytic 3-phase jerk-limited S-curve speed camera profile
# ---------------------------------------------------------------------------
class SpeedRamp:
  """Analytic jerk-limited deceleration profile: v(d) for distance d before camera."""

  def __init__(self, accel_mps2: float = 1.2, jerk_mps3: float = 0.8, recovery_accel_mps2: float = 0.55) -> None:
    self.accel = max(0.2, float(accel_mps2))
    self.jerk = max(0.2, float(jerk_mps3))
    self.recovery_accel = max(0.15, float(recovery_accel_mps2))

  def speed_drop_time(self, dv: float) -> float:
    if dv <= 0.0:
      return 0.0
    t_ramp = self.accel / self.jerk
    dv_tri = self.accel * t_ramp
    if dv <= dv_tri:
      return 2.0 * math.sqrt(dv / self.jerk)
    return 2.0 * t_ramp + (dv - dv_tri) / self.accel

  def stopping_distance(self, v_start: float, v_end: float) -> float:
    dv = v_start - v_end
    if dv <= 0.0:
      return 0.0
    t = self.speed_drop_time(dv)
    return 0.5 * (v_start + v_end) * t

  def speed_at_distance(self, distance_m: float, v_target_ms: float, v_current_ms: float) -> float:
    """Maximum speed v >= v_target_ms from which we can still reach v_target_ms in distance_m."""
    if distance_m <= 0.0:
      return v_target_ms
    if v_current_ms <= v_target_ms:
      return v_target_ms
    if self.stopping_distance(v_current_ms, v_target_ms) <= distance_m:
      return v_current_ms
    lo = v_target_ms
    hi = v_current_ms
    for _ in range(18):
      mid = 0.5 * (lo + hi)
      if self.stopping_distance(mid, v_target_ms) <= distance_m:
        lo = mid
      else:
        hi = mid
    return lo


# ---------------------------------------------------------------------------
# 2. City/suburban clear-road raise (< 52 km/h, lifts model candidate only)
# ---------------------------------------------------------------------------
class FreeRoadRaise:
  RAISE_ACCEL_BY_GAP = {1: 1.0, 2: 0.7, 3: 0.55, 4: 0.45}
  MIN_V_EGO = 3.0        # 10.8 km/h
  MAX_V_EGO = 14.5       # ~52 km/h (hands off to OpenRoadCruiseGuard >= 50 km/h)
  WAIT_S = 3.0
  RAISE_JERK = 0.6       # m/s^3
  SETTLE_TIME_S = 2.0
  MIN_E2E_ACCEL = -0.3
  PLAN_DROP_LIMIT_MS = 3.0 / 3.6  # 3 km/h drop over 6 s

  def __init__(self) -> None:
    self._clear_s = 0.0
    self._raise_a = 0.0
    self._active = False
    self._last_state = "off"

  def reset(self) -> None:
    self._clear_s = 0.0
    self._raise_a = 0.0
    self._active = False
    if self._last_state != "off":
      self._last_state = "off"
      log_feature_event("long_enh", "free_road_state", state="off", reason="reset")

  def update(
    self,
    *,
    enabled: bool,
    dt: float,
    v_ego: float,
    v_cruise: float,
    a_e2e: float,
    should_stop_e2e: bool,
    gap_bar: int,
    has_lead: bool,
    cap_active: bool,
    curve_offset: float,
    cits_active: bool,
    plan_drop_6s_ms: float = 0.0,
    extra_obstacle: bool = False,
  ) -> float | None:
    blocked_reason = ""
    if not enabled:
      blocked_reason = "disabled"
    elif cits_active:
      blocked_reason = "cits"
    elif has_lead:
      blocked_reason = "lead"
    elif extra_obstacle:
      blocked_reason = "extra_obs"
    elif cap_active or curve_offset < -0.02:
      blocked_reason = "cap_or_curve"
    elif should_stop_e2e or a_e2e < self.MIN_E2E_ACCEL:
      blocked_reason = "e2e_brake"
    elif plan_drop_6s_ms > self.PLAN_DROP_LIMIT_MS:
      blocked_reason = "plan_drop"
    elif v_ego < self.MIN_V_EGO or v_ego >= self.MAX_V_EGO:
      blocked_reason = "speed_range"
    elif (v_cruise - v_ego) < 0.8:
      blocked_reason = "near_set"

    if blocked_reason:
      was_active = self._active
      self._clear_s = 0.0
      self._raise_a = 0.0
      self._active = False
      if was_active:
        self._last_state = "off"
        log_feature_event("long_enh", "free_road_state", state="off", reason=blocked_reason, v_ego=round(v_ego, 2))
      return None

    self._clear_s += max(0.0, dt)
    if self._clear_s < self.WAIT_S:
      return None

    level = int(max(1, min(4, gap_bar or 2)))
    max_a = self.RAISE_ACCEL_BY_GAP[level]
    settle_a = max(0.0, (v_cruise - v_ego) / self.SETTLE_TIME_S)
    target_a = min(max_a, settle_a)
    if not self._active:
      self._raise_a = max(0.0, a_e2e)
      self._active = True
      self._last_state = "active"
      log_feature_event("long_enh", "free_road_state", state="active", gap=level, v_ego=round(v_ego, 2), target_a=round(target_a, 2))

    max_step = self.RAISE_JERK * max(0.0, dt)
    if target_a > self._raise_a:
      self._raise_a = min(target_a, self._raise_a + max_step)
    else:
      self._raise_a = max(target_a, self._raise_a - max_step)
    return self._raise_a


# ---------------------------------------------------------------------------
# 3. Accelerating-lead follow boost (anti-"bung-bung" 3-tier exit + cooldown)
# ---------------------------------------------------------------------------
class FollowBoost:
  PARAMS_BY_GAP = {
    1: (0.20, 0.15),
    2: (0.15, 0.10),
    3: (0.12, 0.10),
    4: (0.10, 0.10),
  }
  MIN_V_EGO = 2.0
  SOFT_EXIT_JERK_1 = 0.5  # m/s^3: lead stops pulling away
  SOFT_EXIT_JERK_2 = 1.0  # m/s^3: mild slow / inside gap / 1-frame drop
  RESTART_WAIT_S = 1.0

  def __init__(self) -> None:
    self._active = False
    self._boost = 0.0
    self._cooldown_s = 0.0
    self._last_state = "off"

  def reset(self) -> None:
    self._active = False
    self._boost = 0.0
    self._cooldown_s = 0.0
    self._last_state = "off"

  def _fade(self, dt: float, jerk: float, reason: str) -> float:
    self._boost = max(0.0, self._boost - jerk * max(0.0, dt))
    if self._boost <= 1e-4:
      self._boost = 0.0
      if self._active:
        self._active = False
        self._cooldown_s = self.RESTART_WAIT_S
        self._last_state = "cooldown"
        log_feature_event("long_enh", "follow_boost_state", state="cooldown", reason=reason)
    return self._boost

  def update(
    self,
    *,
    enabled: bool,
    dt: float,
    v_ego: float,
    gap_bar: int,
    a_e2e: float,
    has_radar_lead: bool,
    lead_model_prob: float,
    v_rel: float,
    a_lead: float,
    cits_active: bool,
    cap_active: bool,
    should_stop: bool,
  ) -> float:
    if self._cooldown_s > 0.0:
      self._cooldown_s = max(0.0, self._cooldown_s - max(0.0, dt))

    # Tier 3: immediate cancel
    if (not enabled) or cits_active or cap_active or should_stop or v_ego < self.MIN_V_EGO or a_lead < -0.3 or a_e2e < -0.3:
      was = self._active or self._boost > 0.0
      self._active = False
      self._boost = 0.0
      if was:
        self._cooldown_s = self.RESTART_WAIT_S
        self._last_state = "off"
        log_feature_event("long_enh", "follow_boost_state", state="off", reason="hard_exit")
      return 0.0

    # Tier 2: soft exit (mild slowing or 1-frame radar dropout)
    if (not has_radar_lead) or lead_model_prob < 0.5:
      return self._fade(dt, self.SOFT_EXIT_JERK_2, "lead_drop") if self._active else 0.0
    if (-0.3 <= a_lead < -0.1) or (-0.3 <= a_e2e < -0.05):
      return self._fade(dt, self.SOFT_EXIT_JERK_2, "mild_slow") if self._active else 0.0

    level = int(max(1, min(4, gap_bar or 2)))
    bias, gain = self.PARAMS_BY_GAP[level]
    a_lead_f = float(a_lead) if math.isfinite(float(a_lead)) else 0.0
    a_lead_pos = min(4.0, max(0.0, a_lead_f))

    if not self._active:
      if self._cooldown_s > 0.0:
        return 0.0
      if v_rel >= 0.5 and a_lead_f >= 0.2 and a_e2e >= 0.0:
        self._active = True
        self._last_state = "active"
        target = bias + gain * a_lead_pos
        self._boost = min(target, self._boost + self.SOFT_EXIT_JERK_2 * max(0.0, dt))
        log_feature_event("long_enh", "follow_boost_state", state="active", gap=level, v_rel=round(v_rel, 2), a_lead=round(a_lead_f, 2))
        return self._boost
      return 0.0

    # Hold hysteresis
    if v_rel >= 0.2 and a_lead_f >= -0.1 and a_e2e >= -0.05:
      target = bias + gain * a_lead_pos
      step = self.SOFT_EXIT_JERK_1 * max(0.0, dt)
      if target >= self._boost:
        self._boost = min(target, self._boost + step)
      else:
        self._boost = max(target, self._boost - step)
      return self._boost

    return self._fade(dt, self.SOFT_EXIT_JERK_1, "lead_steady")


# ---------------------------------------------------------------------------
# 4. Steer-limit-aware curve decel cap (-0.5 -> -1.2 m/s^2 on sharp bends only)
# ---------------------------------------------------------------------------
def curve_over_steer_limit(model_v2: Any, v_ego: float, roll: float = 0.0, fraction: float = 0.9, max_lat_accel: float = 3.0) -> bool:
  if model_v2 is None or v_ego < 3.0:
    return False
  try:
    vel = getattr(model_v2, "velocity", None)
    ori_rate = getattr(model_v2, "orientationRate", None)
    if vel is None or ori_rate is None:
      return False
    vx = vel.x
    wz = ori_rate.z
    n = min(len(vx), len(wz), 20)
    if n < 3:
      return False
    roll_f = float(roll) if math.isfinite(float(roll)) else 0.0
    limit = max(1.0, max_lat_accel - abs(roll_f) * 9.81) * fraction
    for i in range(n):
      vi = float(vx[i])
      if vi < 1.0:
        continue
      curv = float(wz[i]) / vi
      lat_a = abs(curv * (v_ego ** 2))
      if lat_a > limit:
        return True
  except Exception:
    return False
  return False


# ---------------------------------------------------------------------------
# 5. Launch enhancer (30m rolling lead, model 10s speed gate, 0.5s release confirm, 3s alert)
# ---------------------------------------------------------------------------
def _write_lead_departed_shm(active: bool, seq: int, elapsed_s: float) -> None:
  try:
    payload = {
      "active": bool(active),
      "seq": int(seq),
      "elapsed_s": round(elapsed_s, 2),
      "ts": time.time(),
      "mono": time.monotonic(),
    }
    tmp = f"{LEAD_DEPARTED_SHM_PATH}.tmp.{os.getpid()}"
    with open(tmp, "w", encoding="utf-8") as f:
      json.dump(payload, f, separators=(",", ":"))
    os.replace(tmp, LEAD_DEPARTED_SHM_PATH)
  except Exception:
    pass


class LaunchEnhancer:
  """Augments StandstillLeadLaunchGuard with:
  - 30m rolling-lead departure detection
  - model 10s velocity > 3.0 m/s gate (0.2s confirm / 1.0s loss debounce)
  - 0.5s standing release confirm (bypassed on confirmed lead departure or front_green)
  - 3.0s silent-wait LeadDepartedAlert writer
  NOTE: intentionally omits kovapilot's +0.15/+0.30 Go Cap to preserve EV4 IEB launch_boost_armed (+0.55).
  """
  ROLLING_LEAD_MAX_D_M = 30.0
  ROLLING_SAFE_D_MIN_M = 3.0
  ROLLING_RELEASE_V_EGO = 2.2
  ROLLING_HOLD_MAX_S = 3.0
  MODEL_END_V_MIN_MS = 3.0
  MODEL_CONFIRM_S = 0.2
  MODEL_LOSS_DEBOUNCE_S = 1.0
  RELEASE_CONFIRM_S = 0.5
  DEPARTED_ALERT_S = 3.0

  def __init__(self) -> None:
    self._rolling_base_d: float | None = None
    self._rolling_confirm_s = 0.0
    self._rolling_active = False
    self._rolling_hold_s = 0.0
    self._model_ok_s = 0.0
    self._model_loss_s = 0.0
    self._model_go_ok = False
    self._release_confirm_s = 0.0
    self._departed_wait_s = 0.0
    self._alert_seq = 0
    self._alert_sent = False
    self._shm_alert_active = False

  @property
  def rolling_active(self) -> bool:
    return bool(self._rolling_active)

  def _clear_alert_shm(self) -> None:
    if self._shm_alert_active:
      self._alert_seq = max(self._alert_seq + 1, time.monotonic_ns())
      _write_lead_departed_shm(False, self._alert_seq, 0.0)
      self._shm_alert_active = False

  def reset(self) -> None:
    self._clear_alert_shm()
    self._rolling_base_d = None
    self._rolling_confirm_s = 0.0
    self._rolling_active = False
    self._rolling_hold_s = 0.0
    self._model_ok_s = 0.0
    self._model_loss_s = 0.0
    self._model_go_ok = False
    self._release_confirm_s = 0.0
    self._departed_wait_s = 0.0
    self._alert_sent = False

  def update(
    self,
    *,
    dt: float,
    stopped: bool,
    v_ego: float,
    lead_present: bool,
    lead_radar: bool,
    lead_d_rel: float,
    lead_v_lead: float,
    model_end_v_ms: float | None,
    base_lead_launch: bool,
    front_green_go: bool,
    a_e2e: float,
    enabled: bool = True,
  ) -> dict[str, Any]:
    dt = max(0.0, float(dt))

    # Always update model 10s end speed confirmation (0.2s on, 1.0s loss debounce)
    # so stale _model_go_ok=True from cruising never survives a red-light stop while enabled=False.
    if model_end_v_ms is not None and math.isfinite(model_end_v_ms):
      if model_end_v_ms > self.MODEL_END_V_MIN_MS:
        self._model_ok_s += dt
        self._model_loss_s = 0.0
        if self._model_ok_s >= self.MODEL_CONFIRM_S:
          self._model_go_ok = True
      else:
        self._model_loss_s += dt
        self._model_ok_s = 0.0
        if self._model_loss_s >= self.MODEL_LOSS_DEBOUNCE_S:
          self._model_go_ok = False
    else:
      self._model_go_ok = True  # safe fallback if velocity field unavailable

    close_lead_block = bool(lead_present and ((not math.isfinite(lead_d_rel)) or lead_d_rel < self.ROLLING_SAFE_D_MIN_M))
    lead_stopped_again = bool(
      lead_present and lead_radar and math.isfinite(lead_d_rel)
      and lead_d_rel <= self.ROLLING_LEAD_MAX_D_M and lead_v_lead < 0.3
    )

    if not stopped:
      self._clear_alert_shm()
      self._rolling_base_d = None
      self._rolling_confirm_s = 0.0
      self._release_confirm_s = 0.0
      self._departed_wait_s = 0.0
      self._alert_sent = False
      rolling_go = False
      if enabled and self._rolling_active and self._model_go_ok and (not close_lead_block) and (not lead_stopped_again) and v_ego < self.ROLLING_RELEASE_V_EGO:
        self._rolling_hold_s += dt
        if self._rolling_hold_s < self.ROLLING_HOLD_MAX_S:
          rolling_go = True
        else:
          self._rolling_active = False
          self._rolling_hold_s = 0.0
      else:
        self._rolling_active = False
        self._rolling_hold_s = 0.0
      return {
        "allow_lead_launch": bool((base_lead_launch or rolling_go) and self._model_go_ok) if enabled else False,
        "rolling_30m_go": rolling_go,
        "release_confirmed": True,
        "departed_alert": False,
      }

    # Gate rolling_go, allow_lead_launch, and departed_alert on enabled (while still tracking release_confirmed)
    rolling_go = False
    allow_lead_launch = False
    alert_now = False
    if enabled:
      if lead_present and lead_radar and math.isfinite(lead_d_rel) and 3.0 <= lead_d_rel <= self.ROLLING_LEAD_MAX_D_M:
        if self._rolling_base_d is None or lead_d_rel < self._rolling_base_d:
          self._rolling_base_d = lead_d_rel
          self._rolling_confirm_s = 0.0
        elif (lead_d_rel - self._rolling_base_d) >= 1.5 and lead_v_lead >= 1.0:
          self._rolling_confirm_s += dt
          if self._rolling_confirm_s >= 0.25:
            rolling_go = True
        else:
          self._rolling_confirm_s = 0.0
      else:
        self._rolling_base_d = None
        self._rolling_confirm_s = 0.0

      if rolling_go and self._model_go_ok and (not close_lead_block):
        if not self._rolling_active:
          self._rolling_hold_s = 0.0
        self._rolling_active = True
      elif self._rolling_active:
        if self._model_go_ok and (not close_lead_block) and (not lead_stopped_again) and v_ego < self.ROLLING_RELEASE_V_EGO:
          self._rolling_hold_s += dt
          if self._rolling_hold_s < self.ROLLING_HOLD_MAX_S:
            rolling_go = True
          else:
            self._rolling_active = False
            self._rolling_hold_s = 0.0
        else:
          self._rolling_active = False
          self._rolling_hold_s = 0.0

      raw_go = bool(base_lead_launch or rolling_go)
      if raw_go and not self._model_go_ok:
        log_feature_event(
          "long_enh", "launch_enhancer", event_type="model_veto",
          lead_d=round(lead_d_rel, 1), model_end_v=round(model_end_v_ms or 0.0, 2),
          throttle_key="launch_model_veto", min_interval_s=2.0,
        )
      allow_lead_launch = bool(raw_go and self._model_go_ok)

      # 3s silent-wait LeadDepartedAlert (only when model-confirmed allow_lead_launch is True)
      if allow_lead_launch and v_ego < 0.3:
        self._departed_wait_s += dt
        if self._departed_wait_s >= self.DEPARTED_ALERT_S and not self._alert_sent:
          self._alert_sent = True
          self._shm_alert_active = True
          self._alert_seq = max(self._alert_seq + 1, time.monotonic_ns())
          alert_now = True
          _write_lead_departed_shm(True, self._alert_seq, self._departed_wait_s)
          log_feature_event("long_enh", "launch_enhancer", event_type="lead_departed_alert", wait_s=round(self._departed_wait_s, 2))
      else:
        # Keep SHM active=True if allow_lead_launch ended solely due to ROLLING_HOLD_MAX_S timeout
        # while the vehicle is still stopped & path/lead remain clear (prevents racing selfdrived's 200ms poll).
        if not (v_ego < 0.3 and self._model_go_ok and (not close_lead_block) and (not lead_stopped_again)):
          self._clear_alert_shm()
        self._departed_wait_s = 0.0
        self._alert_sent = False
    else:
      self._clear_alert_shm()
      self._rolling_base_d = None
      self._rolling_confirm_s = 0.0
      self._rolling_active = False
      self._rolling_hold_s = 0.0
      self._departed_wait_s = 0.0
      self._alert_sent = False

    # Standing release confirmation (0.5s chatter guard; bypassed immediately on lead-go or front_green)
    if allow_lead_launch or front_green_go:
      self._release_confirm_s = self.RELEASE_CONFIRM_S
      release_confirmed = True
    elif a_e2e > 0.12:
      self._release_confirm_s += dt
      release_confirmed = self._release_confirm_s >= self.RELEASE_CONFIRM_S
    else:
      self._release_confirm_s = 0.0
      release_confirmed = False

    return {
      "allow_lead_launch": allow_lead_launch,
      "rolling_30m_go": rolling_go,
      "release_confirmed": release_confirmed,
      "departed_alert": alert_now,
    }


# ---------------------------------------------------------------------------
# 6. Decision tracer (logs only on state transitions)
# ---------------------------------------------------------------------------
class LongDecisionTracer:
  def __init__(self) -> None:
    self._prev_sig: tuple[str, int, int] | None = None

  def update(self, long_win: str, long_stop: int, long_wait: int) -> None:
    sig = (str(long_win), int(long_stop), int(long_wait))
    if sig != self._prev_sig:
      self._prev_sig = sig
      log_feature_event(
        "long_enh", "long_win_change",
        long_win=sig[0], long_stop=sig[1], long_wait=sig[2],
        throttle_key="long_win_change", min_interval_s=0.25,
      )
