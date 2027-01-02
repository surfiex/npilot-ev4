"""EV4 safety guards ported from kovapilot with strict EV4 invariants.

Contains:
- PandaFastCutTracker: ~300ms (3x 10 Hz packets) longitudinal cut on fresh !controlsAllowed after engaged_mono_ns + 0.5s unknown-gear pause
- SoftFaultWindow: 0.5s/1.0s sliding-window debounce for transient soft faults (never delays critical/immediate faults)
- DriverConditionPolicy: quiet parked pause for door/seatbelt while keeping driving prompt active
- SteerStopWarning: guarantees Priority.HIGH warning on any unwhitelisted latActive True->False drop
- AngleCommandFilter: mirrors EV4 AngleStepSmoother to remove lag false positives + flags angle_held_at_limit
"""
from __future__ import annotations

import math
from collections import deque
from typing import Any

from openpilot.selfdrive.controls.neokii.ev4_feature_diag import log_feature_event

# Events that MUST NEVER be delayed by SoftFaultWindow
CRITICAL_NO_DEBOUNCE_NAMES = frozenset({
  "relayMalfunction",
  "canError",
  "canBusMissing",
  "controlsMismatch",
  "accFaulted",
  "steerTimeLimit",
  "bigModelFailed",
  "excessiveActuation",
  "steerUnavailable",
  "cruiseDisabled",
  "speedTooLow",
  "driverDistracted3",
  "driverUnresponsive3",
})

# Explicit allowlist of transient soft faults eligible for SoftFaultWindow debounce
TRANSIENT_SOFT_FAULT_NAMES = frozenset({
  "locationdTemporaryError",
  "paramsdTemporaryError",
  "posenetInvalid",
  "sensorDataInvalid",
  "modeldLagging",
  "selfdrivedLagging",
  "commIssue",
  "commIssueAvgFreq",
})

PANDA_DISALLOWED_STEPS = 3  # 3 consecutive fresh 10 Hz pandaStates packets (~300ms)
GEAR_UNKNOWN_PAUSE_NS = 500_000_000  # 0.5s
SOFT_FAULT_HOLD_S = 0.5
SOFT_FAULT_WINDOW_S = 1.0


class PandaFastCutTracker:
  """Detects genuine post-engage Panda !controlsAllowed for 3 consecutive fresh 10 Hz packets (~300ms)."""

  def __init__(self, required_steps: int = PANDA_DISALLOWED_STEPS) -> None:
    self.required_steps = int(max(1, required_steps))
    self._engaged_mono_ns: int = 0
    self._was_enabled: bool = False
    self._consecutive: int = 0
    self._last_panda_mono_ns: int = 0
    self._gear_unknown_since_ns: int | None = None
    self._gear_pause_logged: bool = False

  def update(
    self,
    *,
    enabled: bool,
    now_mono_ns: int,
    panda_states: Any,
    panda_log_mono_ns: int,
    ignored_safety_modes: set | frozenset | tuple,
  ) -> bool:
    if not enabled:
      self._was_enabled = False
      self._engaged_mono_ns = 0
      self._consecutive = 0
      return False

    if not self._was_enabled:
      self._was_enabled = True
      self._engaged_mono_ns = max(int(now_mono_ns), int(panda_log_mono_ns))
      self._last_panda_mono_ns = int(panda_log_mono_ns)
      self._consecutive = 0
      return False

    # Never react to stale pandaStates published before this engagement started
    if panda_log_mono_ns <= self._engaged_mono_ns:
      return False

    # Only advance once per fresh pandaStates message
    if panda_log_mono_ns <= self._last_panda_mono_ns:
      return self._consecutive >= self.required_steps
    self._last_panda_mono_ns = panda_log_mono_ns

    disallowed = any(
      (not bool(getattr(ps, "controlsAllowed", True)))
      for ps in (panda_states or ())
      if getattr(ps, "safetyModel", None) not in ignored_safety_modes
    )
    if disallowed:
      self._consecutive += 1
      if self._consecutive == self.required_steps:
        log_feature_event(
          "safety_guard", "panda_fast_cut",
          engaged_mono_delta_ms=round((panda_log_mono_ns - self._engaged_mono_ns) * 1e-6, 1),
          consecutive=self._consecutive,
        )
    else:
      # Reset immediately on healthy packet (fixes monotonic mismatch accumulation)
      self._consecutive = 0

    return self._consecutive >= self.required_steps

  def check_gear_unknown_pause(self, is_unknown: bool, now_mono_ns: int) -> bool:
    """Return True if brief (<0.5s) unknown gear shifter pass-through should be tolerated silently."""
    if not is_unknown:
      self._gear_unknown_since_ns = None
      self._gear_pause_logged = False
      return False
    if self._gear_unknown_since_ns is None:
      self._gear_unknown_since_ns = int(now_mono_ns)
    elapsed_ns = int(now_mono_ns) - self._gear_unknown_since_ns
    if elapsed_ns < GEAR_UNKNOWN_PAUSE_NS:
      if not self._gear_pause_logged:
        self._gear_pause_logged = True
        log_feature_event("safety_guard", "gear_unknown_pause", throttle_key="gear_unknown", min_interval_s=2.0)
      return True
    return False


class SoftFaultWindow:
  """Absorbs transient SOFT_DISABLE blips (<0.5s accumulated in 1.0s sliding window)."""

  def __init__(self, hold_s: float = SOFT_FAULT_HOLD_S, window_s: float = SOFT_FAULT_WINDOW_S) -> None:
    self.hold_s = float(hold_s)
    self.window_s = float(window_s)
    self._fault_steps: deque[tuple[float, float]] = deque()  # (mono_s, dt_s)
    self._tripped = False

  def reset(self) -> None:
    self._fault_steps.clear()
    self._tripped = False

  def update(self, *, now_s: float, dt_s: float, soft_names: list[str], has_critical: bool) -> bool:
    """Return True if the soft fault should be allowed to trigger disabling, False if absorbed."""
    cutoff = now_s - self.window_s
    while self._fault_steps and self._fault_steps[0][0] < cutoff:
      self._fault_steps.popleft()

    if has_critical or any((n in CRITICAL_NO_DEBOUNCE_NAMES) or (n not in TRANSIENT_SOFT_FAULT_NAMES) for n in soft_names):
      self._fault_steps.append((now_s, max(0.0, dt_s)))
      self._tripped = True
      return True

    if not soft_names:
      self._tripped = False
      return False

    self._fault_steps.append((now_s, max(0.0, dt_s)))
    acc = sum(d for _, d in self._fault_steps)
    if acc >= self.hold_s:
      if not self._tripped:
        self._tripped = True
        log_feature_event("safety_guard", "soft_fault_tripped", names=soft_names[:8], acc_s=round(acc, 3))
      return True

    log_feature_event(
      "safety_guard", "soft_fault_absorbed", names=soft_names[:8], acc_s=round(acc, 3),
      throttle_key="soft_fault_abs", min_interval_s=1.0,
    )
    return False


class DriverConditionPolicy:
  """Separates parked door/seatbelt (quiet NO_ENTRY pause) from driving (prompt warning)."""

  @staticmethod
  def is_parked_or_stopped(gear_name: str, v_ego: float) -> bool:
    return (gear_name in ("park", "reverse", "neutral")) or (abs(float(v_ego)) < 0.1)

  @staticmethod
  def should_suppress_soft_disable(gear_name: str, v_ego: float, event_name: str) -> bool:
    if event_name not in ("doorOpen", "seatbeltNotLatched"):
      return False
    if DriverConditionPolicy.is_parked_or_stopped(gear_name, v_ego):
      log_feature_event(
        "safety_guard", "driver_condition_parked_pause", event_name=event_name, gear=gear_name,
        throttle_key=f"dc_park_{event_name}", min_interval_s=5.0,
      )
      return True
    log_feature_event(
      "safety_guard", "driver_condition_driving_prompt", event_name=event_name, v_ego=round(v_ego, 1),
      throttle_key=f"dc_drv_{event_name}", min_interval_s=5.0,
    )
    return False


class SteerStopWarning:
  """Detects any unwhitelisted latActive True -> False transition so steering never drops silently."""

  def __init__(self) -> None:
    self._prev_lat_active = False

  def reset(self) -> None:
    self._prev_lat_active = False

  def update(
    self,
    *,
    lat_active: bool,
    intentional_stop: bool,
    alert_already_high: bool,
    reason: str = "",
  ) -> bool:
    dropped = self._prev_lat_active and (not lat_active)
    self._prev_lat_active = bool(lat_active)
    if dropped and (not intentional_stop) and (not alert_already_high):
      log_feature_event("safety_guard", "steer_stop_warning", reason=reason or "unexpected_drop")
      return True
    return False


class AngleCommandFilter:
  """Mirrors EV4 `AngleStepSmoother` (0/40/50 km/h -> tau 18/15/0 ms) for lag-free saturation check."""

  SPEED_BP = (0.0, 11.1, 13.9)
  TAU_V = (0.018, 0.015, 0.0)

  def __init__(self) -> None:
    self._val = 0.0
    self._initialized = False

  def reset(self, val: float = 0.0) -> None:
    self._val = float(val)
    self._initialized = False

  def update(self, target_deg: float, v_ego: float, dt: float, active: bool) -> float:
    if not active or not self._initialized:
      self._val = float(target_deg)
      self._initialized = bool(active)
      return self._val
    # Piecewise linear tau matching AngleStepSmoother
    v = max(0.0, float(v_ego))
    if v <= self.SPEED_BP[1]:
      frac = (v - self.SPEED_BP[0]) / (self.SPEED_BP[1] - self.SPEED_BP[0])
      tau = self.TAU_V[0] + frac * (self.TAU_V[1] - self.TAU_V[0])
    elif v <= self.SPEED_BP[2]:
      frac = (v - self.SPEED_BP[1]) / (self.SPEED_BP[2] - self.SPEED_BP[1])
      tau = self.TAU_V[1] + frac * (self.TAU_V[2] - self.TAU_V[1])
    else:
      tau = 0.0
    if tau <= 0.0 or dt <= 0.0:
      self._val = float(target_deg)
    else:
      alpha = dt / (tau + dt)
      self._val += alpha * (float(target_deg) - self._val)
    return self._val


def is_angle_held_at_limit(
  desired_angle_deg: float,
  *,
  spas_wide_zone: bool = False,
  margin_deg: float = 2.5,
) -> bool:
  limit = 450.0 if spas_wide_zone else 176.7
  return math.isfinite(desired_angle_deg) and abs(float(desired_angle_deg)) > (limit + margin_deg)
