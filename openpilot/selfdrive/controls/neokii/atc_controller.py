"""EV4 TBT Automatic Turn & Lane-Change Controller (ATC).

Unifies Priority-1 external navigation (CarrotLink / NDA TBT) and Priority-2 Kia EV4
stock navigation (0x2A3 TBT, 0x098/0x09A ADASIS exit stubs, 0x1EA ego lane position,
0x161 camera lane-line style, 0x364 highway/tunnel flags, 0x1EA/0x1BA/0x1E5 BSD) into
safe, predictable automatic pre-lane positioning, IC/JC fork exits, optional urban turns,
and self-blinker echo isolation for SPAS2 (0x16A) auto turn signals.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
import re
import time
from typing import Any

from openpilot.common.constants import CV

try:
  from opendbc.car.hyundai.spas import (
    read_ev4_blinker_driver_shm,
    write_ev4_atc_status_shm,
  )
except Exception:
  def read_ev4_blinker_driver_shm(*_args: Any, **_kwargs: Any) -> dict[str, Any] | None:
    return None

  def write_ev4_atc_status_shm(*_args: Any, **_kwargs: Any) -> bool:
    return False

try:
  from openpilot.selfdrive.controls.neokii.ev4_adas_navi import read_ev4_adas_navi_shm
except Exception:
  def read_ev4_adas_navi_shm(*_args: Any, **_kwargs: Any) -> dict[str, Any] | None:
    return None

try:
  from openpilot.selfdrive.controls.neokii.navi_controller import read_navi_nda_status_shm
except Exception:
  def read_navi_nda_status_shm(*_args: Any, **_kwargs: Any) -> dict[str, Any] | None:
    return None

try:
  from openpilot.selfdrive.controls.neokii.cits_traffic_light import read_cits_stop_status_shm
except Exception:
  def read_cits_stop_status_shm(*_args: Any, **_kwargs: Any) -> dict[str, Any] | None:
    return None

try:
  from openpilot.selfdrive.controls.ntune import ntune_common_enabled, ntune_common_get
except Exception:
  def ntune_common_enabled(_key: str) -> bool:
    return False

  def ntune_common_get(_key: str) -> float:
    return 0.0


ATC_MODE_OFF = 0
ATC_MODE_GUIDE_ONLY = 1
ATC_MODE_HIGHWAY = 2
ATC_MODE_FULL = 3

ATC_PRE_LANE_MIN_SPEED_MS = 30.0 * CV.KPH_TO_MS
ATC_FORK_MIN_SPEED_MS = 25.0 * CV.KPH_TO_MS
ATC_CITY_TURN_MAX_SPEED_MS = 60.0 * CV.KPH_TO_MS
ATC_CITY_TURN_MAX_STEER_DEG = 155.0  # Stay safely below EV4 176.7 deg MDPS ACI Lv2 ceiling

ATC_HIGHWAY_PRE_LANE_FAR_M = 2000.0
ATC_HIGHWAY_PRE_LANE_UNKNOWN_M = 1200.0
ATC_CITY_PRE_LANE_MAX_M = 500.0
ATC_CITY_PRE_LANE_MIN_M = 100.0
ATC_FORK_MIN_DIST_M = 20.0
ATC_FORK_MIN_TRIGGER_M = 180.0
ATC_FORK_MAX_TRIGGER_M = 360.0
ATC_FORK_TRIGGER_TIME_S = 9.0

ATC_SOLID_HOLD_S = 1.2
ATC_DASHED_CONFIRM_S = 0.25
ATC_PRE_BLINK_PRE_LANE_S = 1.2
ATC_PRE_BLINK_FORK_S = 0.8
ATC_PRE_BLINK_MAX_WAIT_S = 4.5
ATC_INTER_LANE_COOLDOWN_S = 3.5
ATC_CANCEL_SUPPRESS_S = 15.0
ATC_EARLIER_EXIT_GAP_M = 120.0
ATC_EARLIER_EXIT_NEAR_M = 350.0
KOREA_LAW_INTERSECTION_GUARD_M = 45.0
MANUAL_LC_MAX_CURVATURE = 0.0032     # ~312 m radius ceiling for automatic blinker lane change

# Special maneuver smooth pre-deceleration envelopes (roundabout / U-turn / Hi-Pass tollgate)
ATC_ROUNDABOUT_MAX_DIST_M = 180.0
ATC_ROUNDABOUT_TARGET_KPH = 28.0
ATC_ROUNDABOUT_EXIT_BLINK_M = 35.0
ATC_UTURN_PRE_LANE_MAX_M = 450.0
ATC_UTURN_DECEL_MAX_DIST_M = 140.0
ATC_UTURN_BLINK_DIST_M = 60.0
ATC_UTURN_TARGET_KPH = 20.0
ATC_TOLL_DECEL_MAX_DIST_M = 300.0
ATC_TOLL_TARGET_KPH = 55.0

# Auto Overtake v2 (5-stage: lock target -> lane change left -> passing speed boost -> physical pass verify -> safe right return)
OVERTAKE_PRE_BLINK_S = 1.2
OVERTAKE_FAST_CONFIRM_S = 1.5
OVERTAKE_FAST_MIN_DIST_M = 25.0
OVERTAKE_FAST_MAX_DIST_M = 100.0
OVERTAKE_SLOW_MAX_LEAD_DIST_M = 90.0
OVERTAKE_MAX_CURVATURE = 0.0018      # ~555 m curve radius ceiling (never initiate overtake in highway bends)
OVERTAKE_MAX_STEER_DEG = 8.0
OVERTAKE_TBT_SUPPRESS_DIST_M = 1200.0
OVERTAKE_STUB_SUPPRESS_DIST_M = 500.0
OVERTAKE_MANUAL_COOLDOWN_S = 15.0    # Suppress Auto Overtake after driver manual blinker/lane change
OVERTAKE_RETURN_MIN_HOLD_S = 8.0
OVERTAKE_RETURN_RECEDING_HOLD_S = 5.0
OVERTAKE_RETURN_CLEAR_CONFIRM_S = 2.5
OVERTAKE_RETURN_EXPIRE_S = 45.0
OVERTAKE_PASS_TIMEOUT_S = 24.0       # Release passing speed boost if target cannot be passed within 24s
OVERTAKE_PASS_MARGIN_M = 18.0        # Integrated distance margin past initial lead distance d0
OVERTAKE_RETURN_FRONT_SLOW_DIST_M = 75.0  # Do not return right behind another slow vehicle within 75m
OVERTAKE_RETURN_RECEDING_MIN_DIST_M = 14.0
OVERTAKE_BLOCKED_RESET_S = 15.0
OVERTAKE_LATCH_MAX_S = 6.0
OVERTAKE_BOOST_MAX_KPH = 20.0


@dataclass
class AutoOvertakeConfig:
  enabled: bool = False
  min_speed_kph: float = 60.0
  speed_drop_pct: float = 10.0
  max_drop_pct: float = 30.0
  fast_speed_diff_kph: float = 20.0
  slow_time_s: float = 10.0
  cooldown_s: float = 30.0
  return_right: bool = True
  far_bsd_guard: bool = True
  multi_radar_guard: bool = True
  boost_kph: float = 10.0

_RB_CLOCK_RE = re.compile(r"(?:^|[^0-9])(1[0-2]|[1-9])\s*시")


def is_roundabout_dir(tbt_dir: str) -> bool:
  d = str(tbt_dir or "").strip().lower()
  return d in ("roundabout", "rotary") or d.startswith("rotary_") or d.startswith("roundabout_")


def parse_roundabout_clock(tbt_dir: str, tbt_label: str = "") -> int:
  """Return roundabout exit clock hour 1..12 (0 if generic/unspecified)."""
  d = str(tbt_dir or "").strip().lower()
  for pref in ("rotary_", "roundabout_"):
    if d.startswith(pref):
      suf = d[len(pref):]
      if suf.isdigit():
        hr = int(suf)
        if 1 <= hr <= 12:
          return hr
      if suf in ("right", "east"):
        return 3
      if suf in ("straight", "north", "thru"):
        return 12
      if suf in ("left", "west"):
        return 9
      if suf in ("uturn", "south", "back"):
        return 6
  lbl = str(tbt_label or "")
  m = _RB_CLOCK_RE.search(lbl)
  if m:
    hr = int(m.group(1))
    if 1 <= hr <= 12:
      return hr
  if "(우)" in lbl or "우측" in lbl or "우회전" in lbl:
    return 3
  if "(좌)" in lbl or "좌측" in lbl or "좌회전" in lbl:
    return 9
  if "(직)" in lbl or "직진" in lbl or "통과" in lbl:
    return 12
  if "회차" in lbl or "유턴" in lbl:
    return 6
  return 0


def _compute_approach_speed_kph(
  dist_m: float,
  target_kph: float,
  *,
  decel_ms2: float = 1.0,
  buffer_m: float = 18.0,
) -> float:
  """Smooth kinematic deceleration speed envelope reaching target_kph `buffer_m` before the maneuver."""
  v_tgt_ms = max(4.0, float(target_kph) * CV.KPH_TO_MS)
  eff_dist = max(0.0, float(dist_m) - float(buffer_m))
  v_env_ms = math.sqrt(v_tgt_ms * v_tgt_ms + 2.0 * max(0.5, float(decel_ms2)) * eff_dist)
  return round(v_env_ms * CV.MS_TO_KPH, 1)


@dataclass
class BlinkerClassification:
  """Separates physical driver blinker input from our own 0x16A SPAS2 kick lamp echo."""

  driver_dir: str = "none"         # "none" | "left" | "right" | "hazard"
  driver_confirmed: bool = False   # True when physical stalk or unambiguous non-kick lamp
  stalk_pressed_dir: str = "none"  # Rising/active physical stalk direction
  self_kick_masked: bool = False   # True when vehicle lamp is our own SPAS2 echo
  spas_ready: bool = False


@dataclass
class AtcDecision:
  mode: int = ATC_MODE_OFF
  active: bool = False
  action: str = "none"             # "none" | "pre_lane_left" | "pre_lane_right" | "fork_left" | "fork_right" | "turn_left" | "turn_right"
  side: str = "none"               # "none" | "left" | "right"
  desire_type: str = "none"        # "none" | "lane_change" | "turn"
  should_execute: bool = False     # True when mode permits active maneuver (not guide-only)
  gates_clear: bool = False        # True when all line/BSD/geometry/tunnel guards pass
  pre_blink_sec: float = 0.0       # Required pre-blink duration before steering starts
  blinker_req: str = "none"        # "none" | "left" | "right"
  blinker_req_id: int = 0
  tbt_source: str = ""
  tbt_dir: str = "none"
  tbt_dist_m: float = 0.0
  tbt_label: str = ""
  current_lane: int = 0
  lane_count: int = 0
  target_speed_kph: float = 0.0
  blocked_reason: str = ""
  hud_badge: str = ""
  # Smart Overtake v2 & Unified Status Fields
  overtake_stage: str = "none"         # "none"|"approach"|"changing_left"|"passing"|"pass_verified"|"returning_right"
  overtake_boost_kph: float = 0.0      # Temporary passing speed boost (+km/h above vCruise; 0 on cams/curves)
  abort_guard_dir: str = "none"        # "none"|"left"|"right" (Layer-2 zombie-E2E abort guard for controlsd)
  manual_blocked_reason: str = ""      # Manual blinker auto-LC law/side wait reason for HUD & selfdrived
  queued_dir: str = "none"             # "none"|"left"|"right" (continuous 2-lane stalk queue)


def classify_blinker_inputs(
  carstate: Any,
  blinker_shm: dict[str, Any] | None,
  now: float,
  *,
  local_kick_dir: str = "none",
  local_kick_until: float = 0.0,
) -> BlinkerClassification:
  """Classify vehicle blinker lamps vs physical 0x3E3 driver stalk vs our own SPAS2 kick echo."""
  left_lamp = bool(getattr(carstate, "leftBlinker", False))
  right_lamp = bool(getattr(carstate, "rightBlinker", False))

  # Zero-latency physical stalk events from CarState.buttonEvents (emitted by carstate.py from 0x3E3)
  evt_left = False
  evt_right = False
  for ev in getattr(carstate, "buttonEvents", ()) or ():
    if not getattr(ev, "pressed", False):
      continue
    ev_type = str(getattr(ev, "type", ""))
    if ev_type == "leftBlinker":
      evt_left = True
    elif ev_type == "rightBlinker":
      evt_right = True

  stalk_valid = False
  shm_left_stalk = False
  shm_right_stalk = False
  shm_driver_dir = "none"
  shm_kick_dir = "none"
  shm_kick_until = 0.0
  spas_ready = False

  if isinstance(blinker_shm, dict):
    shm_mono = float(blinker_shm.get("mono", 0.0) or 0.0)
    if shm_mono <= 0.0 or (0.0 <= (now - shm_mono) <= 1.5):
      stalk_valid = bool(blinker_shm.get("stalk_valid", False))
      shm_left_stalk = bool(blinker_shm.get("left_stalk", False))
      shm_right_stalk = bool(blinker_shm.get("right_stalk", False))
      shm_driver_dir = str(blinker_shm.get("driver_dir") or "none")
      shm_kick_dir = str(blinker_shm.get("kick_dir") or "none")
      shm_kick_until = float(blinker_shm.get("kick_hold_until", 0.0) or 0.0)
      spas_ready = bool(blinker_shm.get("spas_ready", False))

  # Hazard lights always cancel everything immediately
  if (left_lamp and right_lamp) or shm_driver_dir == "hazard":
    return BlinkerClassification(
      driver_dir="hazard",
      driver_confirmed=True,
      spas_ready=spas_ready,
    )

  phys_left = evt_left or shm_left_stalk
  phys_right = evt_right or shm_right_stalk
  stalk_dir = "left" if (phys_left and not phys_right) else ("right" if (phys_right and not phys_left) else "none")

  # Physical stalk press (or latched manual driver blinker from 0x3E3) ALWAYS wins
  if stalk_dir != "none":
    return BlinkerClassification(
      driver_dir=stalk_dir,
      driver_confirmed=True,
      stalk_pressed_dir=stalk_dir,
      spas_ready=spas_ready,
    )
  if stalk_valid and shm_driver_dir in ("left", "right"):
    return BlinkerClassification(
      driver_dir=shm_driver_dir,
      driver_confirmed=True,
      spas_ready=spas_ready,
    )

  # Determine whether our own SPAS2 kick owns the current lamp echo
  kick_window = (
    shm_kick_dir in ("left", "right")
    or local_kick_dir in ("left", "right")
    or (shm_kick_until > 0.0 and now < shm_kick_until)
    or (local_kick_until > 0.0 and now < local_kick_until)
  )
  owned_dir = (
    shm_kick_dir if shm_kick_dir in ("left", "right") else (
      local_kick_dir if local_kick_dir in ("left", "right") else "none"
    )
  )

  lamp_dir = "left" if (left_lamp and not right_lamp) else ("right" if (right_lamp and not left_lamp) else "none")
  if kick_window:
    if lamp_dir == "none":
      return BlinkerClassification(driver_dir="none", self_kick_masked=False, spas_ready=spas_ready)
    if owned_dir == "none" or lamp_dir == owned_dir:
      # Same-direction lamp during our SPAS2 kick / 1.8s tail with zero physical stalk -> our own echo!
      return BlinkerClassification(driver_dir="none", self_kick_masked=True, spas_ready=spas_ready)
    # Opposite-direction lamp appeared -> treat as immediate driver override!
    return BlinkerClassification(driver_dir=lamp_dir, driver_confirmed=True, spas_ready=spas_ready)

  # Normal non-kick operation: standard lamp-based blinker (100% backwards-compatible)
  return BlinkerClassification(
    driver_dir=lamp_dir,
    driver_confirmed=(lamp_dir != "none"),
    spas_ready=spas_ready,
  )


class Ev4AtcController:
  """Navigation-driven automatic lane change, IC/JC fork exit, and optional city turn planner."""

  def __init__(self) -> None:
    self._last_mono: float = 0.0
    self._ext_anchor_key: tuple[str, int] | None = None
    self._ext_anchor_dist_m: float = 0.0
    self._ext_anchor_odo_m: float = 0.0
    self._total_odo_m: float = 0.0

    # Lane-line hysteresis (1.0s solid hold + 0.2s dashed sustain)
    self._solid_last_seen: dict[str, float] = {"left": -1e9, "right": -1e9}
    self._dashed_sustain_s: dict[str, float] = {"left": 0.0, "right": 0.0}

    # Maneuver latches & cooldowns
    self._cooldown_until: float = 0.0
    self._suppressed_key: tuple[str, str] | None = None
    self._suppressed_until: float = 0.0
    self._fork_done_key: tuple[str, str] | None = None
    self._last_tbt_dist_m: float = 0.0
    self._tbt_epoch: int = 0
    self._last_tbt_dir: str = "none"

    # Active blinker request tracking (shared with carcontroller via /dev/shm/ev4_atc_status.json)
    self._blinker_req_id: int = 0
    self._active_blinker_key: tuple[str, str, int] | None = None
    self._last_shm_sig: tuple | None = None
    self._last_shm_mono: float = 0.0

    # Auto Overtake v2 state machine (target lock -> left LC -> passing boost -> physical pass verify -> safe right return)
    self._ot_slow_timer: float = 0.0
    self._ot_fast_timer: float = 0.0
    self._ot_blocked_timer: float = 0.0
    self._ot_cooldown_until: float = 0.0
    self._ot_manual_suppress_until: float = 0.0
    self._ot_last_cooldown_s: float = 30.0
    self._ot_epoch: int = 0
    self._ot_latch_action: str = "none"
    self._ot_latch_mode: str = "slow"   # "slow" | "fast" | "return"
    self._ot_latch_until: float = 0.0
    self._ot_return_pending: bool = False
    self._ot_completed_mono: float = 0.0
    self._ot_clear_right_timer: float = 0.0
    self._ot_passed_receding_seen: bool = False
    self._ot_seen_beside: bool = False
    self._ot_target_d0_m: float = 0.0
    self._ot_target_v_kph: float = 0.0
    self._ot_passed_dist_m: float = 0.0
    self._ot_pending_target_d0_m: float = 0.0
    self._ot_pending_target_v_kph: float = 0.0
    # Cached latest context for manual blinker law/4-zone side shield evaluation
    self._last_ctx: dict[str, Any] = {}

  def reset_session(self) -> None:
    self._active_blinker_key = None
    self._reset_overtake_timers(clear_return=True)

  def _reset_overtake_timers(self, *, clear_return: bool = False) -> None:
    self._ot_slow_timer = 0.0
    self._ot_fast_timer = 0.0
    self._ot_blocked_timer = 0.0
    self._ot_latch_action = "none"
    self._ot_latch_until = 0.0
    if clear_return:
      self._ot_return_pending = False
      self._ot_clear_right_timer = 0.0
      self._ot_passed_receding_seen = False
      self._ot_seen_beside = False
      self._ot_target_d0_m = 0.0
      self._ot_target_v_kph = 0.0
      self._ot_passed_dist_m = 0.0

  def notify_manual_lane_change(self, now: float) -> None:
    """Suppress Auto Overtake cleanly after any driver-initiated blinker / lane change."""
    self._ot_manual_suppress_until = max(self._ot_manual_suppress_until, float(now) + OVERTAKE_MANUAL_COOLDOWN_S)
    self._reset_overtake_timers(clear_return=True)

  def notify_lane_change_completed(self, action: str, now: float) -> None:
    self._cooldown_until = float(now) + ATC_INTER_LANE_COOLDOWN_S
    if action in ("fork_left", "fork_right"):
      self._fork_done_key = (self._last_tbt_dir, str(self._tbt_epoch))
    elif action == "overtake_left":
      self._ot_epoch += 1
      self._ot_slow_timer = 0.0
      self._ot_fast_timer = 0.0
      self._ot_blocked_timer = 0.0
      self._ot_latch_action = "none"
      self._ot_latch_until = 0.0
      self._ot_cooldown_until = float(now) + self._ot_last_cooldown_s
      self._ot_return_pending = True
      self._ot_completed_mono = float(now)
      self._ot_clear_right_timer = 0.0
      self._ot_passed_receding_seen = False
      self._ot_seen_beside = False
      self._ot_target_d0_m = max(0.0, float(self._ot_pending_target_d0_m))
      self._ot_target_v_kph = max(0.0, float(self._ot_pending_target_v_kph))
      self._ot_passed_dist_m = 0.0
      self._active_blinker_key = None
    elif action == "overtake_return_right":
      self._ot_epoch += 1
      self._ot_return_pending = False
      self._ot_clear_right_timer = 0.0
      self._ot_passed_receding_seen = False
      self._ot_seen_beside = False
      self._ot_target_d0_m = 0.0
      self._ot_target_v_kph = 0.0
      self._ot_passed_dist_m = 0.0
      self._ot_latch_action = "none"
      self._ot_latch_until = 0.0
      self._ot_cooldown_until = float(now) + self._ot_last_cooldown_s
      self._active_blinker_key = None

  def notify_driver_cancel(self, now: float) -> None:
    if self._last_tbt_dir != "none":
      self._suppressed_key = (self._last_tbt_dir, str(self._tbt_epoch))
      self._suppressed_until = float(now) + ATC_CANCEL_SUPPRESS_S
    self._reset_overtake_timers(clear_return=True)
    self._ot_cooldown_until = max(self._ot_cooldown_until, float(now) + self._ot_last_cooldown_s)
    self._active_blinker_key = None

  @staticmethod
  def _read_overtake_config(cfg: AutoOvertakeConfig | None) -> AutoOvertakeConfig:
    if cfg is not None:
      return cfg
    def _num(key: str, default: float, lo: float, hi: float) -> float:
      try:
        v = float(ntune_common_get(key))
        if not math.isfinite(v):
          return default
        return max(lo, min(hi, v))
      except Exception:
        return default
    def _flag(key: str, default: bool) -> bool:
      try:
        return bool(ntune_common_enabled(key))
      except Exception:
        return default
    return AutoOvertakeConfig(
      enabled=_flag("autoOvertakeEnabled", False),
      min_speed_kph=_num("autoOvertakeMinSpeed", 60.0, 40.0, 110.0),
      speed_drop_pct=_num("autoOvertakeSpeedDropPct", 10.0, 5.0, 30.0),
      max_drop_pct=_num("autoOvertakeMaxDropPct", 30.0, 0.0, 70.0),
      fast_speed_diff_kph=_num("autoOvertakeFastSpeedDiff", 20.0, 0.0, 50.0),
      slow_time_s=_num("autoOvertakeSlowTime", 10.0, 3.0, 30.0),
      cooldown_s=_num("autoOvertakeCooldown", 30.0, 10.0, 120.0),
      return_right=_flag("autoOvertakeReturnRight", True),
      far_bsd_guard=_flag("autoOvertakeFarBsdGuard", True),
      multi_radar_guard=_flag("autoOvertakeMultiRadar", True),
      boost_kph=_num("autoOvertakeBoostKph", 10.0, 0.0, OVERTAKE_BOOST_MAX_KPH),
    )

  @staticmethod
  def _read_settings(
    atc_mode: int | None,
    pre_lane_enabled: bool | None,
    blinker_kick_enabled: bool | None,
    far_bsd_block: bool | None,
  ) -> tuple[int, bool, bool, bool]:
    if atc_mode is None:
      try:
        atc_mode = int(round(float(ntune_common_get("atcMode"))))
      except Exception:
        atc_mode = ATC_MODE_OFF
    if pre_lane_enabled is None:
      try:
        pre_lane_enabled = bool(ntune_common_enabled("atcPreLaneChange"))
      except Exception:
        pre_lane_enabled = True
    if blinker_kick_enabled is None:
      try:
        blinker_kick_enabled = bool(ntune_common_enabled("ev4AutoBlinkerKick"))
      except Exception:
        blinker_kick_enabled = True
    if far_bsd_block is None:
      try:
        far_bsd_block = bool(ntune_common_enabled("ev4FarBsdBlock"))
      except Exception:
        far_bsd_block = False
    return max(0, min(3, int(atc_mode))), bool(pre_lane_enabled), bool(blinker_kick_enabled), bool(far_bsd_block)

  def _resolve_tbt(
    self,
    ev4_shm: dict[str, Any] | None,
    nda_shm: dict[str, Any] | None,
    v_ego: float,
    dt: float,
  ) -> tuple[bool, str, str, float, str, bool, bool, float]:
    """Return (active, source, tbt_dir, dist_m, label, controlled_access, tunnel_active, stub_dist_m)."""
    adasis = ev4_shm.get("adasis") if isinstance(ev4_shm, dict) and isinstance(ev4_shm.get("adasis"), dict) else {}
    link_class = int(adasis.get("link_class", 0) or 0)
    road_class = int(adasis.get("road_class", 0) or 0)
    tunnel_active = bool(adasis.get("tunnel_active", False))
    stub_dist_m = float(adasis.get("stub_dist_m", 0.0) or 0.0)
    stub_exit_side = int(adasis.get("stub_exit_side", 0) or 0)
    adasis_ctrl = (link_class in (1, 2, 3)) or (road_class in (1, 2))
    # Also honor NDA tunnel zone (sdiType 24 / 65) as tunnel_active
    nda_law = nda_shm.get("law_zones") if isinstance(nda_shm, dict) and isinstance(nda_shm.get("law_zones"), dict) else {}
    if bool(nda_law.get("tunnel_zone", False)) or bool(nda_law.get("tunnel_no_lc_zone", False)):
      tunnel_active = True

    # Priority 1: External NDA / CarrotLink TBT
    if isinstance(nda_shm, dict):
      ext_tbt = nda_shm.get("tbt")
      if isinstance(ext_tbt, dict) and bool(ext_tbt.get("active", False)):
        tdir = str(ext_tbt.get("dir") or "none")
        raw_dist = float(ext_tbt.get("dist_m", 0.0) or 0.0)
        if tdir != "none" and raw_dist > 0.0:
          key = (tdir, int(round(raw_dist)))
          if key != self._ext_anchor_key:
            self._ext_anchor_key = key
            self._ext_anchor_dist_m = raw_dist
            self._ext_anchor_odo_m = self._total_odo_m
          traveled = max(0.0, self._total_odo_m - self._ext_anchor_odo_m)
          dist_m = max(0.0, self._ext_anchor_dist_m - min(traveled, 80.0))
          ext_hwy = bool(nda_shm.get("is_highway", False))
          ctrl = adasis_ctrl or ext_hwy or (tdir in ("fork_left", "fork_right") and v_ego >= 19.4)
          src = str(ext_tbt.get("source") or "carrotlink")
          lbl = str(ext_tbt.get("label") or "")
          return True, src, tdir, dist_m, lbl, ctrl, tunnel_active, stub_dist_m, stub_exit_side

    self._ext_anchor_key = None

    # Priority 2: EV4 Stock 0x2A3 / CarPlay / ADASIS Horizon TBT
    if isinstance(ev4_shm, dict):
      st_tbt = ev4_shm.get("tbt")
      if isinstance(st_tbt, dict) and bool(st_tbt.get("active", False)):
        tdir = str(st_tbt.get("direction") or "none")
        dist_m = float(st_tbt.get("dist_m", 0.0) or 0.0)
        if tdir != "none" and dist_m > 0.0:
          ctrl = adasis_ctrl or (tdir in ("fork_left", "fork_right") and v_ego >= 19.4)
          src = str(st_tbt.get("mode") or "stock")
          lbl = str(st_tbt.get("label") or "")
          return True, src, tdir, dist_m, lbl, ctrl, tunnel_active, stub_dist_m, stub_exit_side

    return False, "", "none", 0.0, "", adasis_ctrl, tunnel_active, stub_dist_m, stub_exit_side

  def _update_lane_cam_timers(self, lane_cam: dict[str, Any], now: float, dt: float) -> tuple[bool, str, str, int, int, bool]:
    avail = bool(lane_cam.get("available", False))
    left_style = str(lane_cam.get("left_style") or "none")
    right_style = str(lane_cam.get("right_style") or "none")
    left_solid = bool(lane_cam.get("left_solid", False)) or left_style in ("solid_white", "solid_yellow", "blue_solid")
    right_solid = bool(lane_cam.get("right_solid", False)) or right_style in ("solid_white", "solid_yellow", "blue_solid")

    if left_solid:
      self._solid_last_seen["left"] = now
      self._dashed_sustain_s["left"] = 0.0
    elif left_style in ("dashed", "dashed_yellow"):
      self._dashed_sustain_s["left"] = min(5.0, self._dashed_sustain_s["left"] + dt)
    else:
      self._dashed_sustain_s["left"] = 0.0

    if right_solid:
      self._solid_last_seen["right"] = now
      self._dashed_sustain_s["right"] = 0.0
    elif right_style in ("dashed", "dashed_yellow"):
      self._dashed_sustain_s["right"] = min(5.0, self._dashed_sustain_s["right"] + dt)
    else:
      self._dashed_sustain_s["right"] = 0.0

    lane_pos_valid = bool(lane_cam.get("lane_pos_valid", False))
    cur_lane = int(lane_cam.get("current_lane", 0) or 0)
    lane_cnt = int(lane_cam.get("lane_count", 0) or 0)
    if not (lane_pos_valid and 1 <= cur_lane <= lane_cnt < 15):
      lane_pos_valid = False
      cur_lane, lane_cnt = 0, 0
    return avail, left_style, right_style, cur_lane, lane_cnt, lane_pos_valid

  @staticmethod
  def _read_law_flags() -> tuple[bool, bool, bool]:
    try:
      solid_on = bool(ntune_common_enabled("ev4SolidLineBlock"))
    except Exception:
      solid_on = True
    try:
      bus_on = bool(ntune_common_enabled("ev4BusLaneBlock"))
    except Exception:
      bus_on = True
    try:
      law_on = bool(ntune_common_enabled("ev4KoreaLawGuard"))
    except Exception:
      law_on = True
    return solid_on, bus_on, law_on

  def _korea_law_block(
    self,
    *,
    side: str,
    side_style: str,
    lane_cam: dict[str, Any],
    cur_lane: int,
    lane_cnt: int,
    lane_pos_valid: bool,
    ctrl_access: bool,
    tunnel_active: bool,
    law_zones: dict[str, Any],
    tsr_dict: dict[str, Any],
    cits_dist_m: float,
    tbt_active: bool,
    tbt_dist_m: float,
    is_overtake: bool = False,
    solid_on: bool = True,
    bus_on: bool = True,
    law_on: bool = True,
    is_pre_lane: bool = True,
    now: float = 0.0,
  ) -> str:
    """Return Korean Road Traffic Act restriction reason (empty string if legal)."""
    # 1. Bus-only lane (blue solid OR blue dashed on 0x362, OR NDA bus_lane_zone moving into Lane 1)
    if bus_on:
      is_blue = (
        side_style in ("blue_solid", "blue_dashed")
        or bool(lane_cam.get("left_blue" if side == "left" else "right_blue", False))
      )
      if is_blue:
        return "버스전용차로 대기"
      if bool(law_zones.get("bus_lane_zone", False)):
        # Korean expressway bus lane is always Lane 1 (leftmost); city curbside bus lane is outermost right
        if ctrl_access and side == "left" and (not lane_pos_valid or cur_lane <= 2):
          return "버스전용차로 대기"
        if (not ctrl_access) and is_overtake and side == "left" and (not lane_pos_valid or cur_lane <= 2):
          return "버스전용차로 대기"

    # 2. Yellow centerline protection (solid_yellow ALWAYS; dashed_yellow on left of Lane 1 or non-highway)
    if solid_on:
      if side_style == "solid_yellow":
        return "중앙선 차단"
      if side_style == "dashed_yellow" and side == "left" and ((not ctrl_access) or (lane_pos_valid and cur_lane <= 1)):
        return "중앙선 차단"

    # 3. Korean Road Traffic Act prohibited road zones (tunnel / bridge / underpass / railroad / no-cutin / school / intersection)
    if tunnel_active:
      return "터널 대기"
    if law_on:
      if bool(law_zones.get("tunnel_no_lc_zone", False)) or bool(law_zones.get("tunnel_zone", False)):
        return "터널 대기"
      if bool(law_zones.get("no_cutin_zone", False)):
        return "진로변경금지 대기"
      if bool(law_zones.get("bridge_zone", False)):
        return "교량 대기"
      if bool(law_zones.get("underpass_zone", False)):
        return "지하차도 대기"
      if bool(law_zones.get("railroad_zone", False)):
        return "철길건널목 대기"
      if bool(law_zones.get("variable_lane_zone", False)):
        return "가변차로 대기"
      if bool(law_zones.get("shoulder_cam_zone", False)) and side == "right" and (not lane_pos_valid or cur_lane >= lane_cnt):
        return "갓길단속 대기"
      if bool(law_zones.get("school_zone", False)) or bool(tsr_dict.get("school_zone", False)) or bool(tsr_dict.get("school_zone_380", False)):
        return "스쿨존 대기"
      if is_overtake and int(tsr_dict.get("aux_sign_code", 0) or 0) == 16:
        return "추월금지 표지판"
      if 0.0 < cits_dist_m <= KOREA_LAW_INTERSECTION_GUARD_M:
        return "교차로 직전 대기"
      if (not ctrl_access) and is_pre_lane and tbt_active and 0.0 < tbt_dist_m <= KOREA_LAW_INTERSECTION_GUARD_M:
        return "교차로 직전 대기"

    # 4. Solid line hold (1.2s hysteresis) & dashed confirmation
    if solid_on:
      if side_style in ("solid_white", "solid_yellow", "blue_solid") or (now - self._solid_last_seen[side]) < ATC_SOLID_HOLD_S:
        return "실선 대기"
      if is_pre_lane and bool(lane_cam.get("available", False)):
        if side_style == "undecided":
          return "차선 불명확 대기"
        if side_style not in ("dashed", "dashed_yellow") or self._dashed_sustain_s[side] < ATC_DASHED_CONFIRM_S:
          return "점선 확인중"
    return ""

  def _side_gates(
    self,
    *,
    side: str,
    is_pre_lane: bool,
    lane_cam_avail: bool,
    side_style: str,
    bsd_active: bool,
    bsd_hold_active: bool,
    geom_available: bool,
    rear_radar: dict[str, Any],
    tunnel_active: bool,
    far_bsd_block: bool,
    now: float,
    strict_rear_dist: bool = False,
    allow_receding_rear: bool = False,
    multi_radar: dict[str, Any] | None = None,
    lane_cam: dict[str, Any] | None = None,
    law_zones: dict[str, Any] | None = None,
    tsr_dict: dict[str, Any] | None = None,
    cur_lane: int = 0,
    lane_cnt: int = 0,
    lane_pos_valid: bool = False,
    ctrl_access: bool = True,
    cits_dist_m: float = 0.0,
    tbt_active: bool = False,
    tbt_dist_m: float = 0.0,
    is_overtake: bool = False,
    solid_on: bool = True,
    bus_on: bool = True,
    law_on: bool = True,
  ) -> tuple[bool, str]:
    # ── Zone 3: Mid Blindspot (OEM 0x1BA + 0x1EA + hold) ──
    if bsd_active or bsd_hold_active:
      return False, "후측방 대기"

    # ── Zone 2: Front-Corner Vehicles (0x1EA LF/RF + Bus 1 corner multi-radar) ──
    fc_key = "front_left" if side == "left" else "front_right"
    fc = rear_radar.get(fc_key) if isinstance(rear_radar, dict) else None
    if isinstance(fc, dict) and bool(fc.get("blocking", False)):
      return False, "측방차량 대기"

    mr_side = multi_radar.get(f"{side}_lane") if isinstance(multi_radar, dict) else None
    if isinstance(mr_side, dict):
      if bool(mr_side.get("close_blocking", False)):
        return False, "측방차량 대기"
      if bool(mr_side.get("front_ttc_unsafe", False)):
        return False, "목표차로 저속"

    # ── Zone 4: Rear Corner Radar (measured distance, closing speed dv/dt, far high-speed approach) ──
    sd = rear_radar.get(side) if isinstance(rear_radar, dict) else None
    if isinstance(sd, dict):
      if bool(sd.get("oem_bsd", False)):
        return False, "후측방 대기"
      rr_d = float(sd.get("dist_m", 0.0) or 0.0)
      rr_close = float(sd.get("closing_ms", 0.0) or 0.0)
      rr_ttc = float(sd.get("rear_ttc_s", 99.0) or 99.0)
      rr_rec = bool(sd.get("receding", False))
      # Fast closing rear vehicle in measured range (<24.9m) ALWAYS blocks!
      if 0.1 <= rr_d < 24.9 and (rr_close >= 2.5 or rr_ttc < 3.2):
        return False, "후측방 고속접근"
      if strict_rear_dist and 0.1 <= rr_d < 24.9:
        if not (allow_receding_rear and rr_rec and rr_d >= OVERTAKE_RETURN_RECEDING_MIN_DIST_M and rr_close <= 0.2):
          return False, "후측방 근접"
      if far_bsd_block and bool(sd.get("far_approach", False)):
        return False, "후방접근 대기"

    # ── Korean Road Traffic Act Rules (Solid, Bus Lane, Centerline, Tunnel/Bridge/No-Cutin/Intersection) ──
    lc_dict = dict(lane_cam) if isinstance(lane_cam, dict) else {"available": lane_cam_avail}
    if "available" not in lc_dict:
      lc_dict["available"] = lane_cam_avail
    law_reason = self._korea_law_block(
      side=side,
      side_style=side_style,
      lane_cam=lc_dict,
      cur_lane=cur_lane,
      lane_cnt=lane_cnt,
      lane_pos_valid=lane_pos_valid,
      ctrl_access=ctrl_access,
      tunnel_active=tunnel_active,
      law_zones=law_zones if isinstance(law_zones, dict) else {},
      tsr_dict=tsr_dict if isinstance(tsr_dict, dict) else {},
      cits_dist_m=cits_dist_m,
      tbt_active=tbt_active,
      tbt_dist_m=tbt_dist_m,
      is_overtake=is_overtake,
      solid_on=solid_on,
      bus_on=bus_on,
      law_on=law_on,
      is_pre_lane=is_pre_lane,
      now=now,
    )
    if law_reason:
      return False, law_reason

    if not geom_available:
      return False, "차로 공간 대기"

    return True, ""

  def check_manual_side_shield(
    self,
    *,
    side: str,
    bsd_active: bool,
    bsd_hold_active: bool,
    geom_available: bool,
    curvature: float,
    now: float,
    ev4_shm: dict[str, Any] | None = None,
    nda_shm: dict[str, Any] | None = None,
    cits_shm: dict[str, Any] | None = None,
  ) -> tuple[bool, str, bool]:
    """Evaluate unified 4-Zone Side Safety Shield + Korean Traffic Law for manual blinker auto lane change.

    Returns (clear, blocked_reason, hard_safety_block).
    - hard_safety_block=True for immediate collision risks (BSD / front-corner / close multi-radar / fast rear closing)
    - hard_safety_block=False for law/geometry blocks (solid line, bus lane, tunnel, etc.), which allow explicit driver torque override.
    """
    if side not in ("left", "right"):
      return True, "", False
    ctx = self._last_ctx
    ev4 = ev4_shm if isinstance(ev4_shm, dict) else ctx.get("ev4_data", {})
    nda = nda_shm if isinstance(nda_shm, dict) else ctx.get("nda_data", {})
    cits = cits_shm if isinstance(cits_shm, dict) else ctx.get("cits_data", {})
    lane_cam = ev4.get("lane_cam") if isinstance(ev4, dict) and isinstance(ev4.get("lane_cam"), dict) else {}
    rear_radar = ev4.get("rear_radar") if isinstance(ev4, dict) and isinstance(ev4.get("rear_radar"), dict) else {}
    multi_radar = ev4.get("multi_radar") if isinstance(ev4, dict) and isinstance(ev4.get("multi_radar"), dict) else {}
    adasis = ev4.get("adasis") if isinstance(ev4, dict) and isinstance(ev4.get("adasis"), dict) else {}
    tsr_dict = ev4.get("tsr") if isinstance(ev4, dict) and isinstance(ev4.get("tsr"), dict) else {}
    law_zones = nda.get("law_zones") if isinstance(nda, dict) and isinstance(nda.get("law_zones"), dict) else {}

    # 1. Hard physical collision guards (ALWAYS active, NEVER disabled by ev4SolidLineBlock!)
    if bsd_active or bsd_hold_active:
      return False, "후측방 대기", True
    fc = rear_radar.get("front_left" if side == "left" else "front_right") if isinstance(rear_radar, dict) else None
    if isinstance(fc, dict) and bool(fc.get("blocking", False)):
      return False, "측방차량 대기", True
    mr_side = multi_radar.get(f"{side}_lane") if isinstance(multi_radar, dict) else None
    if isinstance(mr_side, dict):
      if bool(mr_side.get("close_blocking", False)):
        return False, "측방차량 대기", True
      if bool(mr_side.get("front_ttc_unsafe", False)):
        return False, "목표차로 저속", False
    sd = rear_radar.get(side) if isinstance(rear_radar, dict) else None
    try:
      far_bsd_on = bool(ntune_common_enabled("ev4FarBsdBlock"))
    except Exception:
      far_bsd_on = False
    if isinstance(sd, dict):
      if bool(sd.get("oem_bsd", False)):
        return False, "후측방 대기", True
      rr_d = float(sd.get("dist_m", 0.0) or 0.0)
      rr_close = float(sd.get("closing_ms", 0.0) or 0.0)
      rr_ttc = float(sd.get("rear_ttc_s", 99.0) or 99.0)
      if 0.1 <= rr_d < 24.9 and (rr_close >= 2.5 or rr_ttc < 3.0):
        return False, "후측방 고속접근", True
      if far_bsd_on and bool(sd.get("far_approach", False)):
        return False, "후방접근 대기", False

    # 2. Sharp curve guard for automatic blinker LC
    curv_abs = abs(float(curvature)) if math.isfinite(float(curvature)) else 0.0
    if curv_abs > MANUAL_LC_MAX_CURVATURE:
      return False, "급커브 대기", False

    # 3. Korean Traffic Law rules (solid 1.2s hold, bus lane, centerline, tunnel/bridge/no-cutin/school/intersection)
    solid_on, bus_on, law_on = self._read_law_flags()
    lc_avail = bool(lane_cam.get("available", False))
    side_style = str(lane_cam.get("left_style" if side == "left" else "right_style") or "none")
    lane_pos_valid = bool(lane_cam.get("lane_pos_valid", False))
    cur_lane = int(lane_cam.get("current_lane", 0) or 0)
    lane_cnt = int(lane_cam.get("lane_count", 0) or 0)
    link_class = int(adasis.get("link_class", 0) or 0)
    road_class = int(adasis.get("road_class", 0) or 0)
    ctrl_access = (link_class in (1, 2, 3)) or (road_class in (1, 2)) or bool(nda.get("is_highway", False))
    tunnel_active = bool(adasis.get("tunnel_active", False))
    cits_dist_m = float(cits.get("dist_m", 0.0) or 0.0) if (isinstance(cits, dict) and cits.get("active")) else 0.0
    tbt_active = bool(ctx.get("tbt_active", False))
    tbt_dist_m = float(ctx.get("tbt_dist_m", 0.0) or 0.0)

    # For manual blinker auto-LC, enforce solid hold + undecided check without blocking when lane_cam is absent
    law_reason = self._korea_law_block(
      side=side,
      side_style=side_style,
      lane_cam=lane_cam,
      cur_lane=cur_lane,
      lane_cnt=lane_cnt,
      lane_pos_valid=lane_pos_valid,
      ctrl_access=ctrl_access,
      tunnel_active=tunnel_active,
      law_zones=law_zones,
      tsr_dict=tsr_dict,
      cits_dist_m=cits_dist_m,
      tbt_active=tbt_active,
      tbt_dist_m=tbt_dist_m,
      is_overtake=False,
      solid_on=solid_on,
      bus_on=bus_on,
      law_on=law_on,
      is_pre_lane=False,
      now=now,
    )
    if not law_reason and solid_on and lc_avail and side_style == "undecided":
      law_reason = "차선 불명확 대기"
    if law_reason:
      return False, law_reason, False

    if not geom_available:
      return False, "차로 공간 대기", False
    return True, "", False

  def _next_blinker_id(self, action: str, side: str) -> int:
    epoch = self._ot_epoch if action.startswith("overtake_") else self._tbt_epoch
    key = (action, side, epoch)
    if key != self._active_blinker_key:
      self._active_blinker_key = key
      self._blinker_req_id += 1
    return self._blinker_req_id

  @staticmethod
  def _extract_lead_info(radar_state: Any) -> tuple[bool, bool, float, float]:
    """Return (present, radar_confirmed, d_rel_m, v_lead_kph) from radarState.leadOne."""
    if radar_state is None:
      return False, False, 0.0, 0.0
    l1 = getattr(radar_state, "leadOne", None)
    if l1 is None and isinstance(radar_state, dict):
      l1 = radar_state.get("leadOne")
    if l1 is None:
      return False, False, 0.0, 0.0
    if isinstance(l1, dict):
      present = bool(l1.get("present", l1.get("status", False)))
      radar_ok = bool(l1.get("radar", False))
      d_rel = float(l1.get("dRel", 0.0) or 0.0)
      v_lead_ms = float(l1.get("vLeadK", l1.get("vLead", 0.0)) or 0.0)
    else:
      present = bool(getattr(l1, "present", getattr(l1, "status", False)))
      radar_ok = bool(getattr(l1, "radar", False))
      d_rel = float(getattr(l1, "dRel", 0.0) or 0.0)
      v_lead_k = getattr(l1, "vLeadK", None)
      v_lead_ms = float(v_lead_k if (v_lead_k is not None and math.isfinite(float(v_lead_k))) else (getattr(l1, "vLead", 0.0) or 0.0))
    if not (present and math.isfinite(d_rel) and math.isfinite(v_lead_ms) and d_rel > 0.0):
      return False, False, 0.0, 0.0
    return True, radar_ok, max(0.0, d_rel), max(0.0, v_lead_ms * CV.MS_TO_KPH)

  @staticmethod
  def _resolve_v_cruise_kph(carstate: Any, v_cruise_kph: float | None, cruise_enabled: bool | None = None) -> tuple[bool, float]:
    cs_obj = getattr(carstate, "cruiseState", None)
    if cruise_enabled is not None:
      cruise_on = bool(cruise_enabled)
    else:
      cruise_on = bool(getattr(cs_obj, "enabled", False)) if cs_obj is not None else True
    if v_cruise_kph is not None and math.isfinite(float(v_cruise_kph)) and 0.0 < float(v_cruise_kph) < 250.0:
      return cruise_on, float(v_cruise_kph)
    vc = float(getattr(carstate, "vCruise", 0.0) or 0.0)
    if math.isfinite(vc) and 0.0 < vc < 250.0:
      return cruise_on, vc
    vc_clu = float(getattr(carstate, "vCruiseCluster", 0.0) or 0.0)
    if math.isfinite(vc_clu) and 0.0 < vc_clu < 250.0:
      return cruise_on, vc_clu
    if cs_obj is not None:
      sp = float(getattr(cs_obj, "speed", 0.0) or 0.0)
      if math.isfinite(sp) and 0.0 < sp < 70.0:
        return cruise_on, sp * CV.MS_TO_KPH
    return False, 0.0

  @staticmethod
  def _has_active_camera_or_section(
    adasis_dict: dict[str, Any],
    section_dict: dict[str, Any],
    tsr_dict: dict[str, Any],
    nda_data: dict[str, Any],
  ) -> bool:
    if isinstance(adasis_dict, dict):
      if bool(adasis_dict.get("cam_active", False)) or bool(adasis_dict.get("section_active", False)):
        return True
      if float(adasis_dict.get("cam_limit_kph", 0.0) or 0.0) > 0.0:
        return True
      if float(adasis_dict.get("section_limit_kph", 0.0) or 0.0) > 0.0:
        return True
    if isinstance(section_dict, dict):
      if bool(section_dict.get("active", False)) or float(section_dict.get("limit_kph", 0.0) or 0.0) > 0.0:
        return True
    if isinstance(tsr_dict, dict):
      if bool(tsr_dict.get("section_alert", False)) or bool(tsr_dict.get("speed_cam", False)):
        return True
    if isinstance(nda_data, dict):
      if bool(nda_data.get("is_cam", False)) or bool(nda_data.get("section_active", False)):
        return True
      if float(nda_data.get("cam_limit", 0.0) or 0.0) > 0.0 or float(nda_data.get("section_limit", 0.0) or 0.0) > 0.0:
        return True
      sl = float(nda_data.get("speed_limit", 0.0) or 0.0)
      sd = float(nda_data.get("speed_limit_distance", 0.0) or 0.0)
      if sl > 0.0 and 0.0 < sd <= 800.0:
        return True
    return False

  def _evaluate_auto_overtake(
    self,
    *,
    carstate: Any,
    lateral_active: bool,
    radar_state: Any,
    v_cruise_kph: float | None,
    cruise_enabled: bool | None,
    curvature: float,
    mode: int,
    ot_cfg: AutoOvertakeConfig,
    kick_on: bool,
    v_ego: float,
    t: float,
    dt: float,
    lc_avail: bool,
    l_style: str,
    r_style: str,
    cur_lane: int,
    lane_cnt: int,
    lane_pos_valid: bool,
    rear_radar: dict[str, Any],
    adasis_dict: dict[str, Any],
    chassis_dict: dict[str, Any],
    multi_radar: dict[str, Any] | None = None,
    lane_cam: dict[str, Any] | None = None,
    law_zones: dict[str, Any] | None = None,
    tsr_dict: dict[str, Any] | None = None,
    section_dict: dict[str, Any] | None = None,
    nda_data: dict[str, Any] | None = None,
    ctrl_access: bool = True,
    tunnel_active: bool = False,
    adasis_toll_active: bool = False,
    tbt_active: bool = False,
    tbt_dist_m: float = 0.0,
    stub_dist_m: float = 0.0,
    left_bsd_hold: bool = False,
    right_bsd_hold: bool = False,
    left_geom_ok: bool = True,
    right_geom_ok: bool = True,
    cits_shm: dict[str, Any] | None = None,
    publish_shm: bool = True,
  ) -> AtcDecision:
    self._ot_last_cooldown_s = ot_cfg.cooldown_s
    dec = AtcDecision(mode=mode, current_lane=cur_lane, lane_count=lane_cnt)

    if not ot_cfg.enabled:
      self._reset_overtake_timers(clear_return=True)
      if publish_shm:
        self.publish_status(dec, "idle" if mode > ATC_MODE_OFF else "off", t)
      return dec

    # Hard environmental, Korean traffic law & navigation priority guards
    solid_on, bus_on, law_on = self._read_law_flags()
    lz = law_zones if isinstance(law_zones, dict) else {}
    tsr = tsr_dict if isinstance(tsr_dict, dict) else {}
    sec = section_dict if isinstance(section_dict, dict) else {}
    nda = nda_data if isinstance(nda_data, dict) else {}

    tbt_near = bool(tbt_active and 0.0 < tbt_dist_m <= OVERTAKE_TBT_SUPPRESS_DIST_M)
    stub_near = bool(0.0 < stub_dist_m <= OVERTAKE_STUB_SUPPRESS_DIST_M)
    school_zone = bool(
      adasis_dict.get("school_zone", False)
      or adasis_dict.get("school_zone_380", False)
      or lz.get("school_zone", False)
    )
    slip_active = bool(chassis_dict.get("slip_active", False))
    cits_data = cits_shm if cits_shm is not None else read_cits_stop_status_shm(max_age_s=2.0)
    cits_stop = bool(isinstance(cits_data, dict) and cits_data.get("active", False))
    cits_dist_m = float(cits_data.get("dist_m", 0.0) or 0.0) if cits_stop else 0.0
    no_overtake_zone = bool(
      law_on
      and (
        lz.get("no_cutin_zone", False)
        or lz.get("tunnel_no_lc_zone", False)
        or lz.get("bridge_zone", False)
        or lz.get("underpass_zone", False)
        or lz.get("railroad_zone", False)
        or lz.get("variable_lane_zone", False)
        or int(tsr.get("aux_sign_code", 0) or 0) == 16
      )
    )

    if tbt_near or stub_near or adasis_toll_active or tunnel_active or school_zone or slip_active or cits_stop or no_overtake_zone:
      self._reset_overtake_timers(clear_return=True)
      if publish_shm:
        self.publish_status(dec, "idle" if mode > ATC_MODE_OFF else "off", t)
      return dec

    # Vehicle readiness & driver input checks
    can_valid = bool(getattr(carstate, "canValid", True))
    gear_str = str(getattr(carstate, "gearShifter", "drive"))
    steering_pressed = bool(getattr(carstate, "steeringPressed", False))
    brake_pressed = bool(getattr(carstate, "brakePressed", False))
    gas_pressed = bool(getattr(carstate, "gasPressed", False))
    steer_fault = bool(getattr(carstate, "steerFaultTemporary", False) or getattr(carstate, "steerFaultPermanent", False))
    steer_abs = abs(float(getattr(carstate, "steeringAngleDeg", 0.0) or 0.0))
    curv_abs = abs(float(curvature)) if math.isfinite(float(curvature)) else 0.0
    cruise_on, set_kph = self._resolve_v_cruise_kph(carstate, v_cruise_kph, cruise_enabled)
    v_ego_kph = v_ego * CV.MS_TO_KPH

    if (
      not lateral_active
      or not can_valid
      or gear_str != "drive"
      or steer_fault
      or not cruise_on
      or set_kph < ot_cfg.min_speed_kph
    ):
      self._reset_overtake_timers(clear_return=True)
      if publish_shm:
        self.publish_status(dec, "idle" if mode > ATC_MODE_OFF else "off", t)
      return dec

    if steering_pressed or brake_pressed or gas_pressed:
      self._ot_slow_timer = 0.0
      self._ot_fast_timer = 0.0
      self._ot_latch_action = "none"
      self._ot_latch_until = 0.0
      if publish_shm:
        self.publish_status(dec, "idle" if mode > ATC_MODE_OFF else "off", t)
      return dec

    if curv_abs > OVERTAKE_MAX_CURVATURE or steer_abs > OVERTAKE_MAX_STEER_DEG:
      self._ot_slow_timer = max(0.0, self._ot_slow_timer - dt * 2.0)
      self._ot_fast_timer = 0.0
      self._ot_clear_right_timer = 0.0
      if publish_shm:
        self.publish_status(dec, "idle" if mode > ATC_MODE_OFF else "off", t)
      return dec

    lead_present, lead_radar, lead_d_rel, lead_v_kph = self._extract_lead_info(radar_state)
    cam_or_section = self._has_active_camera_or_section(adasis_dict, sec, tsr, nda)

    # ── Phase C: Passing Acceleration + Physical Pass Verification + Anti-Ping-Pong Right Return ──
    if self._ot_return_pending:
      elapsed_after = t - self._ot_completed_mono
      if elapsed_after > OVERTAKE_RETURN_EXPIRE_S or v_ego_kph < ot_cfg.min_speed_kph * 0.7:
        self._ot_return_pending = False
        self._ot_clear_right_timer = 0.0
        self._ot_passed_receding_seen = False
        self._ot_seen_beside = False
        self._ot_target_d0_m = 0.0
        self._ot_target_v_kph = 0.0
        self._ot_passed_dist_m = 0.0
      else:
        # 1. Track physical pass progress via right side sensors + relative speed integration
        rr_right = rear_radar.get("right") if isinstance(rear_radar, dict) else None
        fc_right = rear_radar.get("front_right") if isinstance(rear_radar, dict) else None
        mr_r = multi_radar.get("right_lane") if isinstance(multi_radar, dict) else None
        right_bsd_now = bool(getattr(carstate, "rightBlindspot", False))
        right_fc_blk = bool(isinstance(fc_right, dict) and fc_right.get("blocking", False))
        right_mr_close = bool(isinstance(mr_r, dict) and mr_r.get("close_blocking", False))
        right_mr_d = float(mr_r.get("front_closest_d_m", 0.0) or 0.0) if isinstance(mr_r, dict) else 0.0
        rr_d = float(rr_right.get("dist_m", 0.0) or 0.0) if isinstance(rr_right, dict) else 0.0

        if right_bsd_now or right_fc_blk or right_mr_close or (0.1 <= rr_d <= 8.0) or (0.5 <= right_mr_d <= 12.0):
          self._ot_seen_beside = True
        if isinstance(rr_right, dict) and bool(rr_right.get("receding", False)):
          self._ot_passed_receding_seen = True

        target_v_ms = (self._ot_target_v_kph * CV.KPH_TO_MS) if self._ot_target_v_kph > 0.0 else max(0.0, v_ego - 3.0)
        self._ot_passed_dist_m += max(0.0, v_ego - target_v_ms) * dt

        beside_cleared = (
          self._ot_seen_beside
          and not right_bsd_now
          and not right_bsd_hold
          and not right_fc_blk
          and not right_mr_close
        )
        radar_passed = bool(self._ot_passed_receding_seen or beside_cleared)
        dist_passed = bool(
          self._ot_target_d0_m > 0.0
          and self._ot_passed_dist_m >= (self._ot_target_d0_m + OVERTAKE_PASS_MARGIN_M)
        )
        fallback_passed = bool(self._ot_target_d0_m <= 0.0 and elapsed_after >= OVERTAKE_RETURN_MIN_HOLD_S)
        physically_passed = bool(radar_passed or dist_passed or fallback_passed)

        # 2. Compute safe passing speed boost (+boost_kph, forced 0 on cameras/section/close lead/timeout)
        boost_safe = bool(
          ot_cfg.boost_kph > 0.0
          and elapsed_after <= OVERTAKE_PASS_TIMEOUT_S
          and not cam_or_section
          and not (lead_present and lead_d_rel < 48.0)
          and curv_abs <= OVERTAKE_MAX_CURVATURE
        )
        passing_boost_kph = round(min(OVERTAKE_BOOST_MAX_KPH, ot_cfg.boost_kph), 1) if boost_safe else 0.0

        if not ot_cfg.return_right:
          if physically_passed or elapsed_after > OVERTAKE_PASS_TIMEOUT_S:
            self._ot_return_pending = False
            self._ot_clear_right_timer = 0.0
            self._ot_passed_receding_seen = False
            self._ot_seen_beside = False
          else:
            dec.overtake_stage = "passing"
            dec.overtake_boost_kph = passing_boost_kph
            dec.hud_badge = f"추월 가속 +{int(round(passing_boost_kph))}" if passing_boost_kph >= 1.0 else "추월 주행중"
            if publish_shm:
              self.publish_status(dec, "passing", t)
            return dec
        else:
          right_lane_exists = (not lane_pos_valid) or (lane_cnt >= 2 and cur_lane < lane_cnt)
          if not right_lane_exists:
            self._ot_return_pending = False
            self._ot_clear_right_timer = 0.0
          else:
            min_hold_s = OVERTAKE_RETURN_RECEDING_HOLD_S if self._ot_passed_receding_seen else OVERTAKE_RETURN_MIN_HOLD_S
            r_clear, r_reason = self._side_gates(
              side="right",
              is_pre_lane=True,
              lane_cam_avail=lc_avail,
              side_style=r_style,
              bsd_active=right_bsd_now,
              bsd_hold_active=right_bsd_hold,
              geom_available=right_geom_ok,
              rear_radar=rear_radar,
              tunnel_active=tunnel_active,
              far_bsd_block=ot_cfg.far_bsd_guard,
              now=t,
              strict_rear_dist=True,
              allow_receding_rear=True,
              multi_radar=multi_radar if ot_cfg.multi_radar_guard else None,
              lane_cam=lane_cam,
              law_zones=lz,
              tsr_dict=tsr,
              cur_lane=cur_lane,
              lane_cnt=lane_cnt,
              lane_pos_valid=lane_pos_valid,
              ctrl_access=ctrl_access,
              cits_dist_m=cits_dist_m,
              tbt_active=tbt_active,
              tbt_dist_m=tbt_dist_m,
              is_overtake=False,
              solid_on=solid_on,
              bus_on=bus_on,
              law_on=law_on,
            )
            # Anti-ping-pong right return guard: don't dive back behind another slow vehicle in right lane!
            if r_clear and ot_cfg.multi_radar_guard and isinstance(mr_r, dict):
              rf_d = float(mr_r.get("front_slow_dist_m", 0.0) or 0.0)
              rf_v = float(mr_r.get("front_slow_v_kph", 0.0) or 0.0)
              if 5.0 <= rf_d <= OVERTAKE_RETURN_FRONT_SLOW_DIST_M and rf_v > 0.0 and rf_v < (set_kph - 6.0):
                r_clear, r_reason = False, "우차로저속(추월유지)"

            if physically_passed and elapsed_after >= min_hold_s and r_clear:
              self._ot_clear_right_timer = min(10.0, self._ot_clear_right_timer + dt)
            else:
              self._ot_clear_right_timer = 0.0

            ret_latched = (self._ot_latch_action == "overtake_return_right" and t <= self._ot_latch_until)
            if ret_latched or self._ot_clear_right_timer >= OVERTAKE_RETURN_CLEAR_CONFIRM_S:
              if not ret_latched:
                self._ot_latch_action = "overtake_return_right"
                self._ot_latch_mode = "return"
                self._ot_latch_until = t + OVERTAKE_LATCH_MAX_S
              dec.active = True
              dec.action = "overtake_return_right"
              dec.side = "right"
              dec.desire_type = "lane_change"
              dec.should_execute = True
              dec.pre_blink_sec = OVERTAKE_PRE_BLINK_S if kick_on else 0.0
              dec.gates_clear = r_clear
              dec.blocked_reason = "" if r_clear else r_reason
              dec.overtake_stage = "returning_right"
              dec.overtake_boost_kph = 0.0
              if r_clear:
                dec.blinker_req = "right"
                dec.blinker_req_id = self._next_blinker_id(dec.action, "right")
                dec.hud_badge = "추월 후 우측 복귀"
              else:
                dec.hud_badge = f"우측 복귀 대기 · {r_reason}"
              if publish_shm:
                self.publish_status(dec, "ready" if r_clear else "waiting", t)
              return dec

            # Still actively passing in the left lane (dec.active stays False so no desire/blinker yet)
            dec.overtake_stage = "passing"
            dec.overtake_boost_kph = passing_boost_kph if (not physically_passed or elapsed_after < min_hold_s) else 0.0
            if dec.overtake_boost_kph >= 1.0:
              dec.hud_badge = f"추월 가속 +{int(round(dec.overtake_boost_kph))}"
            elif not physically_passed:
              dec.hud_badge = "추월 통과중"
            elif not r_clear and r_reason:
              dec.hud_badge = f"우측 복귀 대기 · {r_reason}"
            else:
              dec.hud_badge = "추월 완료 확인중"
            if publish_shm:
              self.publish_status(dec, "passing", t)
            return dec

    # ── Left Overtake Evaluation (Path B: Preemptive Fast Overtake + Path A: Slow-Lead Overtake) ──
    # Suppress auto overtake right after a driver-initiated manual lane change (15s)
    if t < self._ot_manual_suppress_until:
      self._ot_slow_timer = 0.0
      self._ot_fast_timer = 0.0
      self._ot_blocked_timer = 0.0
      if publish_shm:
        self.publish_status(dec, "idle" if mode > ATC_MODE_OFF else "off", t)
      return dec

    # Already in Lane 1 (leftmost passing lane) or single-lane road -> never overtake left
    if lane_pos_valid and (cur_lane <= 1 or lane_cnt < 2):
      self._ot_slow_timer = 0.0
      self._ot_fast_timer = 0.0
      self._ot_blocked_timer = 0.0
      if publish_shm:
        self.publish_status(dec, "idle" if mode > ATC_MODE_OFF else "off", t)
      return dec

    # Respect cooldown unless an active overtake is already latched in pre_blink/execution
    ot_latched = (self._ot_latch_action == "overtake_left" and t <= self._ot_latch_until)
    if not ot_latched and t < self._ot_cooldown_until:
      self._ot_slow_timer = 0.0
      self._ot_fast_timer = 0.0
      if publish_shm:
        self.publish_status(dec, "idle" if mode > ATC_MODE_OFF else "off", t)
      return dec

    drop_pct = ((set_kph - v_ego_kph) / max(1.0, set_kph)) * 100.0
    congested = bool(ot_cfg.max_drop_pct > 0.0 and drop_pct >= ot_cfg.max_drop_pct)

    # Path B: Preemptive Fast Overtake on Highway/Expressway before slowing down
    fast_cond = bool(
      ot_cfg.fast_speed_diff_kph > 0.0
      and ctrl_access
      and lead_present
      and lead_radar
      and OVERTAKE_FAST_MIN_DIST_M <= lead_d_rel <= OVERTAKE_FAST_MAX_DIST_M
      and (set_kph - lead_v_kph) >= ot_cfg.fast_speed_diff_kph
      and v_ego_kph >= max(35.0, ot_cfg.min_speed_kph * 0.85)
      and not congested
    )
    if fast_cond:
      self._ot_fast_timer = min(10.0, self._ot_fast_timer + dt)
    else:
      self._ot_fast_timer = max(0.0, self._ot_fast_timer - dt * 3.0)

    # Path A: Standard Slow-Lead Sustained Speed-Drop Overtake
    slow_cond = bool(
      lead_present
      and lead_d_rel <= OVERTAKE_SLOW_MAX_LEAD_DIST_M
      and v_ego_kph >= max(35.0, ot_cfg.min_speed_kph * 0.55)
      and not congested
      and drop_pct >= ot_cfg.speed_drop_pct
      and lead_v_kph < set_kph * (1.0 - ot_cfg.speed_drop_pct * 0.008)
    )
    if congested or not lead_present:
      self._ot_slow_timer = 0.0
    elif slow_cond:
      self._ot_slow_timer = min(60.0, self._ot_slow_timer + dt)
    else:
      self._ot_slow_timer = max(0.0, self._ot_slow_timer - dt * 2.0)

    want_fast = self._ot_fast_timer >= OVERTAKE_FAST_CONFIRM_S
    want_slow = self._ot_slow_timer >= ot_cfg.slow_time_s
    if not (ot_latched or want_fast or want_slow):
      self._ot_blocked_timer = 0.0
      if publish_shm:
        self.publish_status(dec, "idle" if mode > ATC_MODE_OFF else "off", t)
      return dec

    l_clear, l_reason = self._side_gates(
      side="left",
      is_pre_lane=True,
      lane_cam_avail=lc_avail,
      side_style=l_style,
      bsd_active=bool(getattr(carstate, "leftBlindspot", False)),
      bsd_hold_active=left_bsd_hold,
      geom_available=left_geom_ok,
      rear_radar=rear_radar,
      tunnel_active=tunnel_active,
      far_bsd_block=ot_cfg.far_bsd_guard,
      now=t,
      strict_rear_dist=True,
      multi_radar=multi_radar if ot_cfg.multi_radar_guard else None,
      lane_cam=lane_cam,
      law_zones=lz,
      tsr_dict=tsr,
      cur_lane=cur_lane,
      lane_cnt=lane_cnt,
      lane_pos_valid=lane_pos_valid,
      ctrl_access=ctrl_access,
      cits_dist_m=cits_dist_m,
      tbt_active=tbt_active,
      tbt_dist_m=tbt_dist_m,
      is_overtake=True,
      solid_on=solid_on,
      bus_on=bus_on,
      law_on=law_on,
    )
    if l_clear and ot_cfg.multi_radar_guard:
      mr_l = multi_radar.get("left_lane") if isinstance(multi_radar, dict) else None
      if isinstance(mr_l, dict):
        if bool(mr_l.get("close_blocking", False)):
          l_clear, l_reason = False, "좌측멀티근접"
        else:
          lf_d = float(mr_l.get("front_slow_dist_m", 0.0) or 0.0)
          lf_v = float(mr_l.get("front_slow_v_kph", 0.0) or 0.0)
          if 5.0 <= lf_d <= 85.0 and lf_v > 0.0 and lf_v < min(set_kph - 8.0, lead_v_kph + 6.0):
            l_clear, l_reason = False, "좌차로저속(헛추월방지)"

    if l_clear:
      self._ot_blocked_timer = 0.0
      if not ot_latched:
        self._ot_latch_action = "overtake_left"
        self._ot_latch_mode = "fast" if want_fast else "slow"
        self._ot_latch_until = t + OVERTAKE_LATCH_MAX_S
        if lead_present:
          self._ot_pending_target_d0_m = max(10.0, lead_d_rel)
          self._ot_pending_target_v_kph = max(20.0, lead_v_kph)
    else:
      self._ot_blocked_timer += dt
      if ot_latched and self._ot_blocked_timer > 1.5:
        # Side became unsafe during pre-blink hold -> release latch safely
        self._ot_latch_action = "none"
        self._ot_latch_until = 0.0
      elif self._ot_blocked_timer >= OVERTAKE_BLOCKED_RESET_S:
        # Left lane stayed occupied too long -> reset timers cleanly
        self._ot_slow_timer = 0.0
        self._ot_fast_timer = 0.0
        self._ot_blocked_timer = 0.0
        if publish_shm:
          self.publish_status(dec, "idle" if mode > ATC_MODE_OFF else "off", t)
        return dec

    is_fast_tag = (self._ot_latch_mode == "fast") if ot_latched else want_fast
    dec.active = True
    dec.action = "overtake_left"
    dec.side = "left"
    dec.desire_type = "lane_change"
    dec.should_execute = True
    dec.pre_blink_sec = OVERTAKE_PRE_BLINK_S if kick_on else 0.0
    dec.gates_clear = l_clear
    dec.blocked_reason = "" if l_clear else l_reason
    dec.overtake_stage = "changing_left" if l_clear else "waiting_left"
    if l_clear and ot_cfg.boost_kph > 0.0 and not cam_or_section:
      dec.overtake_boost_kph = round(min(OVERTAKE_BOOST_MAX_KPH, ot_cfg.boost_kph) * 0.5, 1)
    if l_clear:
      dec.blinker_req = "left"
      dec.blinker_req_id = self._next_blinker_id(dec.action, "left")
      dec.hud_badge = "선제 추월 좌측" if is_fast_tag else "자동 추월 좌측"
    else:
      dec.hud_badge = f"추월 대기 · {l_reason}" if l_reason else "자동 추월 대기"
    if publish_shm:
      self.publish_status(dec, "ready" if l_clear else "waiting", t)
    return dec

  def update(
    self,
    carstate: Any,
    lateral_active: bool,
    *,
    left_bsd_hold: bool = False,
    right_bsd_hold: bool = False,
    left_geom_ok: bool = True,
    right_geom_ok: bool = True,
    now: float | None = None,
    ev4_shm: dict[str, Any] | None = None,
    nda_shm: dict[str, Any] | None = None,
    cits_shm: dict[str, Any] | None = None,
    radar_state: Any = None,
    v_cruise_kph: float | None = None,
    cruise_enabled: bool | None = None,
    curvature: float = 0.0,
    atc_mode: int | None = None,
    pre_lane_enabled: bool | None = None,
    blinker_kick_enabled: bool | None = None,
    far_bsd_block: bool | None = None,
    overtake_cfg: AutoOvertakeConfig | None = None,
    publish_shm: bool = True,
  ) -> AtcDecision:
    t = time.monotonic() if now is None else float(now)
    dt = max(0.0, min(0.25, t - self._last_mono)) if self._last_mono > 0.0 else 0.05
    self._last_mono = t

    v_ego_raw = float(getattr(carstate, "vEgo", 0.0) or 0.0)
    v_ego = max(0.0, v_ego_raw) if math.isfinite(v_ego_raw) else 0.0
    self._total_odo_m += v_ego * dt

    mode, pre_lane_on, kick_on, far_bsd_on = self._read_settings(
      atc_mode, pre_lane_enabled, blinker_kick_enabled, far_bsd_block,
    )
    solid_on, bus_on, law_on = self._read_law_flags()
    ot_cfg = self._read_overtake_config(overtake_cfg)

    ev4_data = ev4_shm if ev4_shm is not None else read_ev4_adas_navi_shm(max_age_s=2.5)
    nda_data = nda_shm if nda_shm is not None else read_navi_nda_status_shm(max_age_s=4.5)
    cits_data = cits_shm if cits_shm is not None else read_cits_stop_status_shm(max_age_s=2.0)

    lane_cam = ev4_data.get("lane_cam") if isinstance(ev4_data, dict) and isinstance(ev4_data.get("lane_cam"), dict) else {}
    rear_radar = ev4_data.get("rear_radar") if isinstance(ev4_data, dict) and isinstance(ev4_data.get("rear_radar"), dict) else {}
    chassis_dict = ev4_data.get("chassis") if isinstance(ev4_data, dict) and isinstance(ev4_data.get("chassis"), dict) else {}
    tsr_dict = ev4_data.get("tsr") if isinstance(ev4_data, dict) and isinstance(ev4_data.get("tsr"), dict) else {}
    section_dict = ev4_data.get("section") if isinstance(ev4_data, dict) and isinstance(ev4_data.get("section"), dict) else {}
    law_zones = nda_data.get("law_zones") if isinstance(nda_data, dict) and isinstance(nda_data.get("law_zones"), dict) else {}
    cits_dist_m = float(cits_data.get("dist_m", 0.0) or 0.0) if (isinstance(cits_data, dict) and cits_data.get("active")) else 0.0
    lc_avail, l_style, r_style, cur_lane, lane_cnt, lane_pos_valid = self._update_lane_cam_timers(lane_cam, t, dt)

    tbt_active, tbt_src, tbt_dir, dist_m, tbt_lbl, ctrl_access, tunnel_active, stub_dist_m, stub_exit_side = self._resolve_tbt(
      ev4_data, nda_data, v_ego, dt,
    )
    self._last_ctx = {
      "ev4_data": ev4_data if isinstance(ev4_data, dict) else {},
      "nda_data": nda_data if isinstance(nda_data, dict) else {},
      "cits_data": cits_data if isinstance(cits_data, dict) else {},
      "tbt_active": bool(tbt_active and tbt_dir != "straight"),
      "tbt_dist_m": dist_m,
    }

    if mode == ATC_MODE_OFF and not ot_cfg.enabled:
      dec = AtcDecision(mode=ATC_MODE_OFF, current_lane=cur_lane, lane_count=lane_cnt)
      self._active_blinker_key = None
      self._reset_overtake_timers(clear_return=True)
      if publish_shm:
        self.publish_status(dec, "off", t)
      return dec

    # Detect new TBT maneuver (direction changed or distance jumped forward by >150 m)
    adasis_dict = ev4_data.get("adasis") if isinstance(ev4_data, dict) and isinstance(ev4_data.get("adasis"), dict) else {}
    multi_radar_dict = ev4_data.get("multi_radar") if isinstance(ev4_data, dict) and isinstance(ev4_data.get("multi_radar"), dict) else {}
    adasis_toll_active = bool(adasis_dict.get("toll_active", False))
    stock_tbt_dict = ev4_data.get("tbt") if isinstance(ev4_data, dict) and isinstance(ev4_data.get("tbt"), dict) else {}
    roundabout_exiting = bool(stock_tbt_dict.get("roundabout_exiting", False))

    if mode == ATC_MODE_OFF:
      return self._evaluate_auto_overtake(
        carstate=carstate,
        lateral_active=lateral_active,
        radar_state=radar_state,
        v_cruise_kph=v_cruise_kph,
        cruise_enabled=cruise_enabled,
        curvature=curvature,
        mode=mode,
        ot_cfg=ot_cfg,
        kick_on=kick_on,
        v_ego=v_ego,
        t=t,
        dt=dt,
        lc_avail=lc_avail,
        l_style=l_style,
        r_style=r_style,
        cur_lane=cur_lane,
        lane_cnt=lane_cnt,
        lane_pos_valid=lane_pos_valid,
        rear_radar=rear_radar,
        adasis_dict=adasis_dict,
        chassis_dict=chassis_dict,
        multi_radar=multi_radar_dict,
        lane_cam=lane_cam,
        law_zones=law_zones,
        tsr_dict=tsr_dict,
        section_dict=section_dict,
        nda_data=nda_data if isinstance(nda_data, dict) else {},
        ctrl_access=ctrl_access,
        tunnel_active=tunnel_active,
        adasis_toll_active=adasis_toll_active,
        tbt_active=bool(tbt_active and tbt_dir != "straight"),
        tbt_dist_m=dist_m,
        stub_dist_m=stub_dist_m,
        left_bsd_hold=left_bsd_hold,
        right_bsd_hold=right_bsd_hold,
        left_geom_ok=left_geom_ok,
        right_geom_ok=right_geom_ok,
        cits_shm=cits_data,
        publish_shm=publish_shm,
      )

    if not tbt_active:
      self._last_tbt_dir = "none"
      self._last_tbt_dist_m = 0.0
      if adasis_toll_active:
        self._active_blinker_key = None
        self._reset_overtake_timers(clear_return=True)
        dec = AtcDecision(
          mode=mode,
          active=True,
          action="toll",
          tbt_source="adasis",
          tbt_dir="toll",
          tbt_label="톨게이트",
          current_lane=cur_lane,
          lane_count=lane_cnt,
          target_speed_kph=ATC_TOLL_TARGET_KPH if mode >= ATC_MODE_HIGHWAY else 0.0,
          hud_badge="ATC 톨게이트 감속",
        )
        if publish_shm:
          self.publish_status(dec, "ready", t)
        return dec
      if ot_cfg.enabled:
        return self._evaluate_auto_overtake(
          carstate=carstate,
          lateral_active=lateral_active,
          radar_state=radar_state,
          v_cruise_kph=v_cruise_kph,
          cruise_enabled=cruise_enabled,
          curvature=curvature,
          mode=mode,
          ot_cfg=ot_cfg,
          kick_on=kick_on,
          v_ego=v_ego,
          t=t,
          dt=dt,
          lc_avail=lc_avail,
          l_style=l_style,
          r_style=r_style,
          cur_lane=cur_lane,
          lane_cnt=lane_cnt,
          lane_pos_valid=lane_pos_valid,
          rear_radar=rear_radar,
          adasis_dict=adasis_dict,
          chassis_dict=chassis_dict,
          multi_radar=multi_radar_dict,
          lane_cam=lane_cam,
          law_zones=law_zones,
          tsr_dict=tsr_dict,
          section_dict=section_dict,
          nda_data=nda_data if isinstance(nda_data, dict) else {},
          ctrl_access=ctrl_access,
          tunnel_active=tunnel_active,
          adasis_toll_active=adasis_toll_active,
          tbt_active=False,
          tbt_dist_m=0.0,
          stub_dist_m=stub_dist_m,
          left_bsd_hold=left_bsd_hold,
          right_bsd_hold=right_bsd_hold,
          left_geom_ok=left_geom_ok,
          right_geom_ok=right_geom_ok,
          cits_shm=cits_data,
          publish_shm=publish_shm,
        )
      self._active_blinker_key = None
      dec = AtcDecision(mode=mode, current_lane=cur_lane, lane_count=lane_cnt)
      if publish_shm:
        self.publish_status(dec, "idle", t)
      return dec

    if tbt_dir != self._last_tbt_dir or (dist_m > self._last_tbt_dist_m + 150.0 and self._last_tbt_dist_m > 0.0):
      self._tbt_epoch += 1
      self._fork_done_key = None
      self._suppressed_key = None
    self._last_tbt_dir = tbt_dir
    self._last_tbt_dist_m = dist_m

    maneuver_key = (tbt_dir, str(self._tbt_epoch))
    dec = AtcDecision(
      mode=mode,
      tbt_source=tbt_src,
      tbt_dir=tbt_dir,
      tbt_dist_m=round(dist_m, 1),
      tbt_label=tbt_lbl,
      current_lane=cur_lane,
      lane_count=lane_cnt,
    )

    # Basic vehicle readiness (needed by special maneuvers as well as lane-change/turn branches)
    can_valid = bool(getattr(carstate, "canValid", True))
    gear_str = str(getattr(carstate, "gearShifter", "drive"))
    steering_pressed = bool(getattr(carstate, "steeringPressed", False))
    steer_fault = bool(getattr(carstate, "steerFaultTemporary", False) or getattr(carstate, "steerFaultPermanent", False))
    vehicle_ready = bool(lateral_active and can_valid and gear_str == "drive" and not steer_fault)

    # ── Special Branch A: Roundabout / Rotary (all 12 clock directions: 1시~12시, smooth pre-decel + exit blinker) ──
    if is_roundabout_dir(tbt_dir):
      if dist_m <= ATC_ROUNDABOUT_MAX_DIST_M:
        dec.active = True
        dec.action = "roundabout"
        dec.desire_type = "none"
        rb_clock = parse_roundabout_clock(tbt_dir, tbt_lbl)
        env_kph = _compute_approach_speed_kph(dist_m, ATC_ROUNDABOUT_TARGET_KPH, decel_ms2=1.05, buffer_m=18.0)
        if mode >= ATC_MODE_HIGHWAY and env_kph < 95.0:
          dec.target_speed_kph = env_kph
        # Right blinker exit assist: confirmed stock 0x43 exit OR immediate right-quadrant exit (2~5시) at <= 35m
        exit_blink_eligible = bool(roundabout_exiting or (rb_clock in (2, 3, 4, 5) and dist_m <= ATC_ROUNDABOUT_EXIT_BLINK_M))
        if (
          exit_blink_eligible
          and dist_m <= ATC_ROUNDABOUT_EXIT_BLINK_M
          and mode == ATC_MODE_FULL
          and kick_on
          and vehicle_ready
          and not steering_pressed
          and v_ego <= 38.0 * CV.KPH_TO_MS
        ):
          dec.side = "right"
          dec.blinker_req = "right"
          dec.blinker_req_id = self._next_blinker_id("roundabout_exit", "right")
          dec.hud_badge = f"ATC 회전교차로 {rb_clock}시 탈출" if rb_clock > 0 else "ATC 회전교차로 탈출"
          phase = "ready"
        else:
          if rb_clock > 0:
            dir_tag = f"{rb_clock}시 회차" if rb_clock == 6 else (f"{rb_clock}시 직진" if rb_clock == 12 else f"{rb_clock}시")
            dec.hud_badge = f"ATC 회전교차로 {dir_tag} 주의" if dist_m <= 35.0 else f"ATC 회전교차로 {dir_tag} 감속"
          else:
            dec.hud_badge = "ATC 회전교차로 주의" if dist_m <= 35.0 else "ATC 회전교차로 감속"
          phase = "waiting"
        if publish_shm:
          self.publish_status(dec, phase, t)
        return dec
      if publish_shm:
        self.publish_status(dec, "idle", t)
      return dec

    # ── Special Branch B: Hi-Pass / Expressway Tollgate (smooth 55 km/h entry pre-deceleration) ──
    if tbt_dir == "toll" or (tbt_dir == "straight" and adasis_toll_active):
      if tbt_dir == "toll" and dist_m <= ATC_TOLL_DECEL_MAX_DIST_M:
        dec.active = True
        dec.action = "toll"
        dec.desire_type = "none"
        env_kph = _compute_approach_speed_kph(dist_m, ATC_TOLL_TARGET_KPH, decel_ms2=0.95, buffer_m=25.0)
        if mode >= ATC_MODE_HIGHWAY and env_kph < 120.0:
          dec.target_speed_kph = env_kph
        dec.hud_badge = "ATC 톨게이트 감속"
        if publish_shm:
          self.publish_status(dec, "ready", t)
        return dec
      if adasis_toll_active:
        dec.active = True
        dec.action = "toll"
        dec.desire_type = "none"
        if mode >= ATC_MODE_HIGHWAY:
          dec.target_speed_kph = ATC_TOLL_TARGET_KPH
        dec.hud_badge = "ATC 톨게이트 감속"
        if publish_shm:
          self.publish_status(dec, "ready", t)
        return dec
      if publish_shm:
        self.publish_status(dec, "idle", t)
      return dec

    # ── Special Branch C: U-Turn (auto pre-move to Lane 1 at 100~450m + smooth 20 km/h decel + driver steer) ──
    if tbt_dir == "uturn":
      dec.side = "left"
      if self._suppressed_key == maneuver_key and t < self._suppressed_until:
        dec.blocked_reason = "운전자 취소"
        if publish_shm:
          self.publish_status(dec, "cancelled", t)
        return dec
      if dist_m <= ATC_UTURN_DECEL_MAX_DIST_M:
        dec.active = True
        dec.action = "uturn"
        dec.desire_type = "none"
        env_kph = _compute_approach_speed_kph(dist_m, ATC_UTURN_TARGET_KPH, decel_ms2=1.05, buffer_m=15.0)
        if mode >= ATC_MODE_HIGHWAY and env_kph < 85.0:
          dec.target_speed_kph = env_kph
        if (
          dist_m <= ATC_UTURN_BLINK_DIST_M
          and mode == ATC_MODE_FULL
          and kick_on
          and vehicle_ready
          and not steering_pressed
          and not tunnel_active
          and v_ego <= 45.0 * CV.KPH_TO_MS
          and (not lane_pos_valid or cur_lane == 1)
        ):
          dec.blinker_req = "left"
          dec.blinker_req_id = self._next_blinker_id("uturn", "left")
        dec.hud_badge = "ATC 유턴 감속" if dist_m > ATC_UTURN_BLINK_DIST_M else "ATC 유턴 직접 조향"
        if publish_shm:
          self.publish_status(dec, "waiting", t)
        return dec
      if (
        mode in (ATC_MODE_GUIDE_ONLY, ATC_MODE_FULL)
        and pre_lane_on
        and ATC_CITY_PRE_LANE_MIN_M < dist_m <= ATC_UTURN_PRE_LANE_MAX_M
        and lane_pos_valid
      ):
        if cur_lane > 1:
          dec.active = True
          dec.action = "pre_lane_left"
          dec.desire_type = "lane_change"
          dec.should_execute = mode == ATC_MODE_FULL
          dec.pre_blink_sec = ATC_PRE_BLINK_PRE_LANE_S if kick_on else 0.0
          if not vehicle_ready:
            dec.blocked_reason = "조향 비활성"
          elif v_ego < ATC_PRE_LANE_MIN_SPEED_MS:
            dec.blocked_reason = "저속 대기"
          elif steering_pressed:
            dec.blocked_reason = "운전자 조향"
          elif t < self._cooldown_until:
            dec.blocked_reason = "차로 안정화"
          else:
            dec.gates_clear, dec.blocked_reason = self._side_gates(
              side="left",
              is_pre_lane=True,
              lane_cam_avail=lc_avail,
              side_style=l_style,
              bsd_active=bool(getattr(carstate, "leftBlindspot", False)),
              bsd_hold_active=left_bsd_hold,
              geom_available=left_geom_ok,
              rear_radar=rear_radar,
              tunnel_active=tunnel_active,
              far_bsd_block=far_bsd_on,
              now=t,
              multi_radar=multi_radar_dict,
              lane_cam=lane_cam,
              law_zones=law_zones,
              tsr_dict=tsr_dict,
              cur_lane=cur_lane,
              lane_cnt=lane_cnt,
              lane_pos_valid=lane_pos_valid,
              ctrl_access=ctrl_access,
              cits_dist_m=cits_dist_m,
              tbt_active=True,
              tbt_dist_m=dist_m,
              solid_on=solid_on,
              bus_on=bus_on,
              law_on=law_on,
            )
          dec.hud_badge = "ATC 1차로 유턴 이동" if dec.gates_clear else f"ATC {dec.blocked_reason or '유턴 대기'}"
          if dec.should_execute and dec.gates_clear:
            dec.blinker_req = "left"
            dec.blinker_req_id = self._next_blinker_id(dec.action, "left")
          if publish_shm:
            self.publish_status(dec, "ready" if dec.gates_clear else "waiting", t)
          return dec
        dec.hud_badge = "ATC 1차로 유턴 대기"
      if publish_shm:
        self.publish_status(dec, "idle", t)
      return dec

    # Map TBT direction -> side + highway/urban class
    if tbt_dir == "fork_left":
      side, is_fork = "left", True
    elif tbt_dir == "fork_right":
      side, is_fork = "right", True
    elif tbt_dir == "left":
      side, is_fork = "left", ctrl_access
    elif tbt_dir == "right":
      side, is_fork = "right", ctrl_access
    else:
      # Non-turning TBT (e.g., "straight" along a highway) -> allow Auto Overtake cleanly!
      if ot_cfg.enabled:
        return self._evaluate_auto_overtake(
          carstate=carstate,
          lateral_active=lateral_active,
          radar_state=radar_state,
          v_cruise_kph=v_cruise_kph,
          cruise_enabled=cruise_enabled,
          curvature=curvature,
          mode=mode,
          ot_cfg=ot_cfg,
          kick_on=kick_on,
          v_ego=v_ego,
          t=t,
          dt=dt,
          lc_avail=lc_avail,
          l_style=l_style,
          r_style=r_style,
          cur_lane=cur_lane,
          lane_cnt=lane_cnt,
          lane_pos_valid=lane_pos_valid,
          rear_radar=rear_radar,
          adasis_dict=adasis_dict,
          chassis_dict=chassis_dict,
          multi_radar=multi_radar_dict,
          lane_cam=lane_cam,
          law_zones=law_zones,
          tsr_dict=tsr_dict,
          section_dict=section_dict,
          nda_data=nda_data if isinstance(nda_data, dict) else {},
          ctrl_access=ctrl_access,
          tunnel_active=tunnel_active,
          adasis_toll_active=adasis_toll_active,
          tbt_active=False,
          tbt_dist_m=0.0,
          stub_dist_m=stub_dist_m,
          left_bsd_hold=left_bsd_hold,
          right_bsd_hold=right_bsd_hold,
          left_geom_ok=left_geom_ok,
          right_geom_ok=right_geom_ok,
          cits_shm=cits_data,
          publish_shm=publish_shm,
        )
      if publish_shm:
        self.publish_status(dec, "idle", t)
      return dec

    dec.side = side

    # Check suppression (driver manually cancelled this maneuver)
    if self._suppressed_key == maneuver_key and t < self._suppressed_until:
      dec.blocked_reason = "운전자 취소"
      if publish_shm:
        self.publish_status(dec, "cancelled", t)
      return dec

    lanes_to_edge = (max(0, lane_cnt - cur_lane) if side == "right" else max(0, cur_lane - 1)) if lane_pos_valid else -1
    already_edge = lane_pos_valid and (lanes_to_edge == 0)

    side_style = l_style if side == "left" else r_style
    side_bsd = bool(getattr(carstate, "leftBlindspot" if side == "left" else "rightBlindspot", False))
    side_bsd_hold = left_bsd_hold if side == "left" else right_bsd_hold
    side_geom_ok = left_geom_ok if side == "left" else right_geom_ok
    side_kr = "좌측" if side == "left" else "우측"

    # ── Branch 1: Highway / Expressway (IC / JC / Fork) ──
    if ctrl_access or is_fork:
      fork_trigger_m = max(ATC_FORK_MIN_TRIGGER_M, min(ATC_FORK_MAX_TRIGGER_M, v_ego * ATC_FORK_TRIGGER_TIME_S))
      pre_max_m = (
        ATC_HIGHWAY_PRE_LANE_FAR_M if lanes_to_edge >= 2 else (
          min(1600.0, max(800.0, v_ego * 48.0)) if lane_pos_valid else ATC_HIGHWAY_PRE_LANE_UNKNOWN_M
        )
      )

      # Earlier-exit guard: avoid entering outermost exit lane before an earlier unrelated exit stub on the same side
      same_side_stub = (stub_exit_side == 0) or (stub_exit_side == (1 if side == "left" else 2))
      earlier_exit = (
        same_side_stub
        and stub_dist_m > 0.0
        and stub_dist_m <= ATC_EARLIER_EXIT_NEAR_M
        and (dist_m - stub_dist_m) > ATC_EARLIER_EXIT_GAP_M
        and (not lane_pos_valid or lanes_to_edge <= 1)
      )

      if ATC_FORK_MIN_DIST_M <= dist_m <= fork_trigger_m:
        if self._fork_done_key == maneuver_key:
          dec.hud_badge = f"ATC {side_kr} 진출완료"
          if publish_shm:
            self.publish_status(dec, "done", t)
          return dec
        dec.active = True
        dec.action = f"fork_{side}"
        dec.desire_type = "lane_change"
        dec.should_execute = mode >= ATC_MODE_HIGHWAY
        dec.pre_blink_sec = ATC_PRE_BLINK_FORK_S if kick_on else 0.0

        if not vehicle_ready:
          dec.blocked_reason = "조향 비활성"
        elif v_ego < ATC_FORK_MIN_SPEED_MS:
          dec.blocked_reason = "저속 대기"
        elif steering_pressed:
          dec.blocked_reason = "운전자 조향"
        elif earlier_exit:
          dec.blocked_reason = "앞선 분기 대기"
        else:
          dec.gates_clear, dec.blocked_reason = self._side_gates(
            side=side,
            is_pre_lane=False,
            lane_cam_avail=lc_avail,
            side_style=side_style,
            bsd_active=side_bsd,
            bsd_hold_active=side_bsd_hold,
            geom_available=side_geom_ok,
            rear_radar=rear_radar,
            tunnel_active=tunnel_active,
            far_bsd_block=far_bsd_on,
            now=t,
            multi_radar=multi_radar_dict,
            lane_cam=lane_cam,
            law_zones=law_zones,
            tsr_dict=tsr_dict,
            cur_lane=cur_lane,
            lane_cnt=lane_cnt,
            lane_pos_valid=lane_pos_valid,
            ctrl_access=ctrl_access,
            cits_dist_m=cits_dist_m,
            tbt_active=True,
            tbt_dist_m=dist_m,
            solid_on=solid_on,
            bus_on=bus_on,
            law_on=law_on,
          )
        dec.hud_badge = f"ATC {side_kr} 진출" if dec.gates_clear else f"ATC {dec.blocked_reason or '진출 대기'}"

      elif pre_lane_on and (fork_trigger_m < dist_m <= pre_max_m) and not already_edge:
        dec.active = True
        dec.action = f"pre_lane_{side}"
        dec.desire_type = "lane_change"
        dec.should_execute = mode >= ATC_MODE_HIGHWAY
        dec.pre_blink_sec = ATC_PRE_BLINK_PRE_LANE_S if kick_on else 0.0

        if not vehicle_ready:
          dec.blocked_reason = "조향 비활성"
        elif v_ego < ATC_PRE_LANE_MIN_SPEED_MS:
          dec.blocked_reason = "저속 대기"
        elif steering_pressed:
          dec.blocked_reason = "운전자 조향"
        elif t < self._cooldown_until:
          dec.blocked_reason = "차로 안정화"
        elif earlier_exit:
          dec.blocked_reason = "앞선 분기 대기"
        else:
          dec.gates_clear, dec.blocked_reason = self._side_gates(
            side=side,
            is_pre_lane=True,
            lane_cam_avail=lc_avail,
            side_style=side_style,
            bsd_active=side_bsd,
            bsd_hold_active=side_bsd_hold,
            geom_available=side_geom_ok,
            rear_radar=rear_radar,
            tunnel_active=tunnel_active,
            far_bsd_block=far_bsd_on,
            now=t,
            multi_radar=multi_radar_dict,
            lane_cam=lane_cam,
            law_zones=law_zones,
            tsr_dict=tsr_dict,
            cur_lane=cur_lane,
            lane_cnt=lane_cnt,
            lane_pos_valid=lane_pos_valid,
            ctrl_access=ctrl_access,
            cits_dist_m=cits_dist_m,
            tbt_active=True,
            tbt_dist_m=dist_m,
            solid_on=solid_on,
            bus_on=bus_on,
            law_on=law_on,
          )
        dec.hud_badge = f"ATC {side_kr} 차로이동" if dec.gates_clear else f"ATC {dec.blocked_reason or '이동 대기'}"

      elif already_edge and dist_m <= pre_max_m:
        dec.hud_badge = f"ATC {side_kr} 끝차로 대기"

    # ── Branch 2: Urban / Arterial Intersection (only when atcMode == FULL or GUIDE_ONLY) ──
    elif mode in (ATC_MODE_GUIDE_ONLY, ATC_MODE_FULL):
      turn_exec_dist = max(45.0, min(75.0, v_ego * 4.5))
      turn_blink_dist = max(70.0, min(120.0, v_ego * 7.0))
      steer_abs = abs(float(getattr(carstate, "steeringAngleDeg", 0.0) or 0.0))

      if 8.0 <= dist_m <= turn_blink_dist and tbt_dir in ("left", "right"):
        dec.active = True
        dec.action = f"turn_{side}"
        dec.desire_type = "turn"
        dec.should_execute = (mode == ATC_MODE_FULL) and (dist_m <= turn_exec_dist)
        dec.pre_blink_sec = 0.0

        if not vehicle_ready:
          dec.blocked_reason = "조향 비활성"
        elif v_ego > ATC_CITY_TURN_MAX_SPEED_MS:
          dec.blocked_reason = "고속 회전제한"
        elif steer_abs > ATC_CITY_TURN_MAX_STEER_DEG:
          dec.blocked_reason = "조향각 한계"
        elif steering_pressed:
          dec.blocked_reason = "운전자 조향"
        elif tunnel_active:
          dec.blocked_reason = "터널 대기"
        else:
          dec.gates_clear = True
        if mode == ATC_MODE_FULL and vehicle_ready and not steering_pressed and not tunnel_active and v_ego <= ATC_CITY_TURN_MAX_SPEED_MS:
          dec.blinker_req = side
          dec.blinker_req_id = self._next_blinker_id(dec.action, side)
        dec.hud_badge = f"ATC {side_kr} 회전" if dec.gates_clear else f"ATC {dec.blocked_reason or '회전 대기'}"

      elif pre_lane_on and (ATC_CITY_PRE_LANE_MIN_M < dist_m <= ATC_CITY_PRE_LANE_MAX_M) and lane_pos_valid and not already_edge:
        dec.active = True
        dec.action = f"pre_lane_{side}"
        dec.desire_type = "lane_change"
        dec.should_execute = mode == ATC_MODE_FULL
        dec.pre_blink_sec = ATC_PRE_BLINK_PRE_LANE_S if kick_on else 0.0

        if not vehicle_ready:
          dec.blocked_reason = "조향 비활성"
        elif v_ego < ATC_PRE_LANE_MIN_SPEED_MS:
          dec.blocked_reason = "저속 대기"
        elif steering_pressed:
          dec.blocked_reason = "운전자 조향"
        elif t < self._cooldown_until:
          dec.blocked_reason = "차로 안정화"
        else:
          dec.gates_clear, dec.blocked_reason = self._side_gates(
            side=side,
            is_pre_lane=True,
            lane_cam_avail=lc_avail,
            side_style=side_style,
            bsd_active=side_bsd,
            bsd_hold_active=side_bsd_hold,
            geom_available=side_geom_ok,
            rear_radar=rear_radar,
            tunnel_active=tunnel_active,
            far_bsd_block=far_bsd_on,
            now=t,
            multi_radar=multi_radar_dict,
            lane_cam=lane_cam,
            law_zones=law_zones,
            tsr_dict=tsr_dict,
            cur_lane=cur_lane,
            lane_cnt=lane_cnt,
            lane_pos_valid=lane_pos_valid,
            ctrl_access=ctrl_access,
            cits_dist_m=cits_dist_m,
            tbt_active=True,
            tbt_dist_m=dist_m,
            solid_on=solid_on,
            bus_on=bus_on,
            law_on=law_on,
          )
        dec.hud_badge = f"ATC {side_kr} 차로이동" if dec.gates_clear else f"ATC {dec.blocked_reason or '이동 대기'}"

    if dec.active:
      # Navigation ATC maneuver takes strict priority over Auto Overtake
      self._reset_overtake_timers(clear_return=True)
    elif ot_cfg.enabled and dist_m > OVERTAKE_TBT_SUPPRESS_DIST_M:
      return self._evaluate_auto_overtake(
        carstate=carstate,
        lateral_active=lateral_active,
        radar_state=radar_state,
        v_cruise_kph=v_cruise_kph,
        cruise_enabled=cruise_enabled,
        curvature=curvature,
        mode=mode,
        ot_cfg=ot_cfg,
        kick_on=kick_on,
        v_ego=v_ego,
        t=t,
        dt=dt,
        lc_avail=lc_avail,
        l_style=l_style,
        r_style=r_style,
        cur_lane=cur_lane,
        lane_cnt=lane_cnt,
        lane_pos_valid=lane_pos_valid,
        rear_radar=rear_radar,
        adasis_dict=adasis_dict,
        chassis_dict=chassis_dict,
        multi_radar=multi_radar_dict,
        lane_cam=lane_cam,
        law_zones=law_zones,
        tsr_dict=tsr_dict,
        section_dict=section_dict,
        nda_data=nda_data if isinstance(nda_data, dict) else {},
        ctrl_access=ctrl_access,
        tunnel_active=tunnel_active,
        adasis_toll_active=adasis_toll_active,
        tbt_active=True,
        tbt_dist_m=dist_m,
        stub_dist_m=stub_dist_m,
        left_bsd_hold=left_bsd_hold,
        right_bsd_hold=right_bsd_hold,
        left_geom_ok=left_geom_ok,
        right_geom_ok=right_geom_ok,
        cits_shm=cits_data,
        publish_shm=publish_shm,
      )
    elif dist_m <= OVERTAKE_TBT_SUPPRESS_DIST_M:
      self._reset_overtake_timers(clear_return=True)

    if dec.desire_type == "lane_change" and dec.should_execute and dec.gates_clear:
      dec.blinker_req = side
      dec.blinker_req_id = self._next_blinker_id(dec.action, side)
    elif dec.desire_type != "turn":
      dec.blinker_req = "none"
      dec.blinker_req_id = 0

    if publish_shm:
      phase = "ready" if (dec.active and dec.gates_clear) else ("waiting" if dec.active else "idle")
      self.publish_status(dec, phase, t)
    return dec

  def publish_status(self, dec: AtcDecision, phase: str, now: float, *, force: bool = False) -> None:
    sig = (
      dec.mode,
      dec.active,
      phase,
      dec.action,
      dec.blinker_req,
      dec.blinker_req_id,
      dec.desire_type,
      dec.tbt_source,
      dec.tbt_dir,
      int(round(dec.tbt_dist_m / 10.0)),
      dec.current_lane,
      dec.lane_count,
      int(round(dec.target_speed_kph)),
      dec.blocked_reason,
      dec.hud_badge,
      dec.overtake_stage,
      int(round(dec.overtake_boost_kph)),
      dec.abort_guard_dir,
      dec.manual_blocked_reason,
      dec.queued_dir,
    )
    if not force and sig == self._last_shm_sig and (now - self._last_shm_mono) < 0.25:
      return
    self._last_shm_sig = sig
    self._last_shm_mono = now
    write_ev4_atc_status_shm({
      "mono": round(now, 3),
      "wall": round(time.time(), 3),
      "mode": dec.mode,
      "active": dec.active,
      "phase": phase,
      "action": dec.action,
      "blinker_req": dec.blinker_req,
      "blinker_req_id": dec.blinker_req_id,
      "desire_type": dec.desire_type,
      "tbt_source": dec.tbt_source,
      "tbt_dir": dec.tbt_dir,
      "tbt_dist_m": int(round(dec.tbt_dist_m)),
      "tbt_label": dec.tbt_label,
      "current_lane": dec.current_lane,
      "lane_count": dec.lane_count,
      "target_speed_kph": round(dec.target_speed_kph, 1),
      "blocked_reason": dec.blocked_reason,
      "hud_badge": dec.hud_badge,
      "overtake_stage": dec.overtake_stage,
      "overtake_boost_kph": round(dec.overtake_boost_kph, 1),
      "abort_guard_dir": dec.abort_guard_dir,
      "manual_blocked_reason": dec.manual_blocked_reason,
      "queued_dir": dec.queued_dir,
    })
