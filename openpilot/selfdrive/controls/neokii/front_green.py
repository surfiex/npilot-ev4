"""Planner-side fusion and safety gates for front green-light auto-launch.

All 7 gates must pass simultaneously before returning go=True:
  1. ntune `frontGreenGo` >= 0.5
  2. C-ITS controller NOT active (C-ITS always takes priority)
  3. First in line: valid radarState with no leadOne/leadTwo <= 25.0m
  4. Blinker gate clear (no blinker active within 1.0s before green onset)
  5. Model 10s path x[-1] > 25.0m sustained >= 0.5s (0.5s pre-green lookback)
  6. Fresh frame (< 200ms) and lag lockout clear (>500ms locks out; <200ms for 5s recovers)
  7. >= 2.0s after any big/small model switch
"""
from __future__ import annotations

import json
import math
import os
import time
from typing import Any

from openpilot.selfdrive.controls.neokii.ev4_feature_diag import log_feature_event
from openpilot.selfdrive.controls.neokii.front_green_detect import GO, BLINKER_HELD

FRONT_GREEN_SHM_PATH = "/dev/shm/ev4_front_green.json"
FRESH_NS = 200_000_000
LATE_ON_MS = 500.0
LATE_RECOVER_MS = 200.0
LATE_RECOVER_S = 5.0
PATH_DIST_MIN_M = 25.0
PATH_CONFIRM_S = 0.5
FIRST_IN_LINE_MAX_LEAD_M = 25.0
NEW_MODEL_GUARD_S = 2.0
LAUNCH_RELEASE_V_EGO = 2.2
LAUNCH_HOLD_MAX_S = 3.0
LAUNCH_E2E_BRAKE_GUARD = -0.30


def _now_boottime_ns() -> int:
  try:
    return time.clock_gettime_ns(time.CLOCK_BOOTTIME)
  except AttributeError:
    return time.monotonic_ns()


def read_front_green_shm(path: str = FRONT_GREEN_SHM_PATH, max_age_s: float = 0.6) -> dict[str, Any] | None:
  try:
    st = os.stat(path)
    if (time.time() - st.st_mtime) > max_age_s:
      return None
    with open(path, encoding="utf-8") as f:
      data = json.load(f)
    return data if isinstance(data, dict) else None
  except Exception:
    return None


class FrontGreenController:
  def __init__(self, shm_path: str = FRONT_GREEN_SHM_PATH) -> None:
    self.shm_path = shm_path
    self._last_sig: tuple[int, int] | None = None
    self._cached_data: dict[str, Any] | None = None
    self._late_locked = False
    self._late_recover_s = 0.0
    self._path_ok_since: float | None = None
    self._last_model_big: bool | None = None
    self._model_switch_mono = -1e9
    self._prev_go = False
    self._launch_start_mono: float | None = None

  def _load_shm(self, now_wall: float, now_mono: float) -> dict[str, Any] | None:
    try:
      st = os.stat(self.shm_path)
      if (now_wall - st.st_mtime) > 0.6:
        self._cached_data = None
        return None
      sig = (st.st_mtime_ns, st.st_ino)
      if sig != self._last_sig:
        with open(self.shm_path, encoding="utf-8") as f:
          raw = json.load(f)
        self._last_sig = sig
        self._cached_data = raw if isinstance(raw, dict) else None
      data = self._cached_data
      if isinstance(data, dict):
        upd_ns = int(data.get("updated_mono_ns", 0) or 0)
        if upd_ns > 0 and (now_mono * 1e9 - upd_ns) > 600_000_000:
          return None
      return data
    except Exception:
      self._cached_data = None
      return None

  @staticmethod
  def _first_in_line(radar_state: Any) -> bool:
    if radar_state is None:
      return False
    r_err = getattr(radar_state, "radarErrors", None)
    if r_err is not None:
      try:
        if hasattr(r_err, "to_dict") and any(r_err.to_dict().values()):
          return False
      except Exception:
        return False
    for attr in ("leadOne", "leadTwo"):
      lead = getattr(radar_state, attr, None)
      if lead is not None and bool(getattr(lead, "status", False) or getattr(lead, "present", False)):
        d = float(getattr(lead, "dRel", 999.0))
        if (not math.isfinite(d)) or d <= FIRST_IN_LINE_MAX_LEAD_M:
          return False
    return True

  @staticmethod
  def _model_path_end_m(model_v2: Any) -> float | None:
    if model_v2 is None:
      return None
    try:
      pos = getattr(model_v2, "position", None)
      xs = getattr(pos, "x", None) if pos is not None else None
      if xs is not None and len(xs) >= 2:
        val = float(xs[len(xs) - 1])
        return val if math.isfinite(val) else None
    except Exception:
      return None
    return None

  def _veto(self, reason: str, **fields: Any) -> bool:
    if self._prev_go:
      log_feature_event("front_green", "launch_end", reason=reason)
      self._prev_go = False
    self._launch_start_mono = None
    log_feature_event(
      "front_green", "veto", reason=reason,
      throttle_key=f"fg_veto_{reason}", min_interval_s=2.0, **fields,
    )
    return False

  def _eval_rollout_hold(
    self,
    *,
    nm: float,
    v_ego: float,
    a_e2e: float | None,
    cits_active: bool,
    blinker_active: bool,
    radar_state: Any,
    end_m: float | None,
  ) -> bool:
    """Bounded rollout launch-hold latch: front_greend stops decoding at >= 0.1 m/s."""
    end_reason = None
    if v_ego >= LAUNCH_RELEASE_V_EGO:
      end_reason = "speed_reached"
    elif self._launch_start_mono is None or (nm - self._launch_start_mono) >= LAUNCH_HOLD_MAX_S:
      end_reason = "hold_timeout"
    elif a_e2e is not None and math.isfinite(a_e2e) and a_e2e < LAUNCH_E2E_BRAKE_GUARD:
      end_reason = "e2e_brake"
    elif cits_active:
      end_reason = "cits_active"
    elif blinker_active:
      end_reason = "blinker"
    elif (nm - self._model_switch_mono) < NEW_MODEL_GUARD_S:
      end_reason = "model_switch"
    elif not self._first_in_line(radar_state):
      end_reason = "lead_present"
    elif end_m is None or end_m <= PATH_DIST_MIN_M:
      end_reason = "model_path"
    if end_reason is None:
      return True
    log_feature_event("front_green", "launch_end", reason=end_reason)
    self._prev_go = False
    self._launch_start_mono = None
    return False

  def update(
    self,
    *,
    enabled: bool,
    dt: float,
    stopped: bool,
    cits_active: bool,
    radar_state: Any,
    model_v2: Any,
    blinker_active: bool = False,
    v_ego: float = 0.0,
    a_e2e: float | None = None,
    now_mono: float | None = None,
    now_wall: float | None = None,
    now_boot_ns: int | None = None,
  ) -> bool:
    nm = time.monotonic() if now_mono is None else float(now_mono)
    nw = time.time() if now_wall is None else float(now_wall)
    nb = _now_boottime_ns() if now_boot_ns is None else int(now_boot_ns)

    # Track big/small model switch guard (2.0s)
    is_big = bool(getattr(model_v2, "big", False)) if model_v2 is not None else False
    if self._last_model_big is not None and is_big != self._last_model_big:
      self._model_switch_mono = nm
    self._last_model_big = is_big

    end_m = self._model_path_end_m(model_v2)

    if not enabled:
      self._path_ok_since = None
      self._launch_start_mono = None
      self._late_recover_s = 0.0
      if self._prev_go:
        log_feature_event("front_green", "launch_end", reason="disabled")
        self._prev_go = False
      return False

    if not stopped:
      self._path_ok_since = None
      self._late_recover_s = 0.0
      if self._prev_go:
        return self._eval_rollout_hold(
          nm=nm, v_ego=v_ego, a_e2e=a_e2e, cits_active=cits_active,
          blinker_active=blinker_active, radar_state=radar_state, end_m=end_m,
        )
      self._launch_start_mono = None
      return False

    # Track model 10s path continuity (>= 25m for 0.5s) strictly while stopped
    if end_m is not None and end_m > PATH_DIST_MIN_M:
      if self._path_ok_since is None:
        self._path_ok_since = nm
    else:
      self._path_ok_since = None

    data = self._load_shm(nw, nm)
    if data is None or not bool(data.get("enabled", False)):
      self._late_recover_s = 0.0
      if self._prev_go:
        log_feature_event("front_green", "launch_end", reason="shm_unavailable")
        self._prev_go = False
      self._launch_start_mono = None
      return False

    ts_ns = int(data.get("frame_timestamp_sof_ns", 0) or 0)
    raw_lag = data.get("lag_ms")
    lag_ms = float(raw_lag) if raw_lag is not None else 0.0
    age_ns = (nb - ts_ns) if ts_ns > 0 else -1
    eff_lag_ms = max(lag_ms, age_ns * 1e-6) if (ts_ns > 0 and age_ns >= 0) else lag_ms

    # Lag lockout safety (kova_greenlag_1230); idle ts_ns==0 heartbeats never clear lockout
    if eff_lag_ms > LATE_ON_MS or lag_ms < 0.0 or (ts_ns > 0 and age_ns < 0):
      if not self._late_locked:
        self._late_locked = True
        log_feature_event("front_green", "lag_lockout", lag_ms=round(eff_lag_ms, 1))
      self._late_recover_s = 0.0
    elif self._late_locked:
      if ts_ns > 0 and 0.0 <= eff_lag_ms < LATE_RECOVER_MS:
        self._late_recover_s += max(0.0, dt)
        if self._late_recover_s >= LATE_RECOVER_S:
          self._late_locked = False
          self._late_recover_s = 0.0
      else:
        self._late_recover_s = 0.0

    raw_go = bool(data.get("go", False))
    state = int(data.get("state", 0) or 0)
    if not raw_go and state != BLINKER_HELD:
      if self._prev_go and not bool(data.get("standing", True)):
        # Async race: 100 Hz front_greend already observed rollout (>= 0.1 m/s) ahead of 20 Hz plannerd snapshot
        return self._eval_rollout_hold(
          nm=nm, v_ego=v_ego, a_e2e=a_e2e, cits_active=cits_active,
          blinker_active=blinker_active, radar_state=radar_state, end_m=end_m,
        )
      if self._prev_go:
        log_feature_event("front_green", "launch_end", reason="signal_cleared")
        self._prev_go = False
      self._launch_start_mono = None
      return False

    if self._late_locked:
      return self._veto("lag", lag_ms=round(eff_lag_ms, 1))
    if cits_active:
      return self._veto("cits_active")
    if blinker_active or bool(data.get("blinker_held", False)) or state == BLINKER_HELD:
      return self._veto("blinker")
    if (nm - self._model_switch_mono) < NEW_MODEL_GUARD_S:
      return self._veto("model_switch")
    if not self._first_in_line(radar_state):
      return self._veto("lead_present")
    if ts_ns <= 0 or age_ns < 0 or age_ns >= FRESH_NS:
      return self._veto("stale_frame", age_ms=round(age_ns * 1e-6, 1) if ts_ns > 0 else -1.0)
    if self._path_ok_since is None or (nm - self._path_ok_since) < PATH_CONFIRM_S:
      return self._veto("model_path", end_m=round(end_m or 0.0, 1))
    if a_e2e is not None and math.isfinite(a_e2e) and a_e2e < LAUNCH_E2E_BRAKE_GUARD:
      return self._veto("e2e_brake", a_e2e=round(a_e2e, 2))

    if not self._prev_go:
      self._launch_start_mono = nm
      log_feature_event("front_green", "launch_start", end_m=round(end_m or 0.0, 1), lag_ms=round(eff_lag_ms, 1))
    self._prev_go = True
    return True
