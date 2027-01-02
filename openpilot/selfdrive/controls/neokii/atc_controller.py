"""EV4 TBT Automatic Turn & Lane-Change Controller (ATC).

Unifies Priority-1 external navigation (CarrotLink / NDA TBT) and Priority-2 Kia EV4
stock navigation (0x2A3 TBT, 0x098/0x09A ADASIS exit stubs, 0x1EA ego lane position,
0x161 camera lane-line style, 0x364 highway/tunnel flags, 0x1EA/0x1BA/0x1E5 BSD) into
safe, predictable automatic pre-lane positioning, IC/JC fork exits, optional urban turns,
and self-blinker echo isolation for SPAS2 (0x16A) auto turn signals.
"""
from __future__ import annotations

from collections import deque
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
  from openpilot.selfdrive.controls.ntune import ntune_common_enabled, ntune_common_get, ntune_scc_get
except Exception:
  def ntune_common_enabled(_key: str) -> bool:
    return False

  def ntune_common_get(_key: str) -> float:
    return 0.0

  def ntune_scc_get(_key: str) -> float:
    return 0.0


ATC_MODE_OFF = 0
ATC_MODE_GUIDE_ONLY = 1
ATC_MODE_HIGHWAY = 2
ATC_MODE_FULL = 3

ATC_PRE_LANE_MIN_SPEED_MS = 30.0 * CV.KPH_TO_MS
ATC_FORK_MIN_SPEED_MS = 25.0 * CV.KPH_TO_MS
ATC_CITY_TURN_MAX_SPEED_MS = 60.0 * CV.KPH_TO_MS
ATC_CITY_TURN_MAX_STEER_DEG = 155.0  # Stay safely below EV4 176.7 deg MDPS ACI Lv2 ceiling
ATC_CITY_TURN_SPAS_MAX_STEER_DEG = 430.0  # Low-speed SPAS1 (0x165) ceiling when enabled
ATC_CITY_TURN_TARGET_KPH = 21.0
ATC_CITY_TURN_DECEL_MAX_DIST_M = 115.0

ATC_HIGHWAY_PRE_LANE_FAR_M = 2000.0
ATC_HIGHWAY_PRE_LANE_MAX_M = 2500.0
ATC_HIGHWAY_PRE_LANE_UNKNOWN_M = 1200.0
ATC_CITY_PRE_LANE_MAX_M = 500.0
ATC_CITY_PRE_LANE_MIN_M = 100.0


def compute_atc_prep_start_dist_m(
  v_ego_ms: float,
  remaining_changes: int,
  *,
  is_freeway: bool,
  max_dist_m: float,
  lane_change_delay_s: float = 0.0,
  road_limit_kph: float = 50.0,
) -> float:
  """Speed- and remaining-lane-change-adaptive ATC pre-lane preparation start distance.

  Ported & calibrated from ssikssik-pilot commit 9cbc683e5: prevents excessively early
  pre-lane changes at low speeds or 1-lane offsets while giving multi-lane highway moves
  up to 2500 m of smooth preparation horizon.
  """
  changes = max(0, int(remaining_changes))
  if changes == 0:
    return 0.0
  v = max(0.0, float(v_ego_ms))
  delay = max(0.0, float(lane_change_delay_s))
  cap = max(0.0, float(max_dist_m))
  if is_freeway:
    reserve = 450.0
    move = max(250.0, v * (18.0 + delay))
    extra = max(move, 500.0)
    start = reserve + move + float(changes - 1) * extra
  else:
    lim = max(30.0, min(100.0, float(road_limit_kph)))
    if lim <= 50.0:
      reserve = 160.0 + (lim - 30.0) * (40.0 / 20.0)
    else:
      reserve = 200.0 + (lim - 50.0) * (150.0 / 50.0)
    move = max(100.0, v * (10.0 + delay))
    start = reserve + move + float(changes - 1) * move
  return min(cap, start)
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
OVERTAKE_LEFT_CLEAR_CONFIRM_S = 0.8  # Continuous left-lane clear confirmation before latching EV4 overtake (ssikssik 3a18125d4)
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

# FSD v3 Ultra Tactical Overtake Profiles & Adaptive Guards
OVERTAKE_PROFILE_CHILL = 0
OVERTAKE_PROFILE_STANDARD = 1
OVERTAKE_PROFILE_HURRY = 2

OVERTAKE_CANCEL_MEMORY_S = 45.0          # Suppress auto-overtake & keep-right for 45s after driver cancel
OVERTAKE_CONVOY_MAX_S = 35.0             # Max continuous multi-vehicle convoy pass duration in left lane
OVERTAKE_RETURN_BACKOFF_S = 3.0          # Backoff delay before retrying right return after BSD abort
OVERTAKE_RETURN_RETRY_WINDOW_S = 25.0    # Max elapsed time for return retries before driver manual handover
OVERTAKE_MANUAL_RETURN_ALERT_S = 6.0     # Visual + voice handover prompt duration ("우측 직접 복귀")
OVERTAKE_KEEP_RIGHT_HOLD_S = 12.0        # Continuous empty Lane-1 duration before Keep-Right yield
OVERTAKE_MERGE_YIELD_CONFIRM_S = 0.6     # Confirm right-side merging vehicle before Merge-Yield left
OVERTAKE_GAP_SEEK_YIELD_MAX_S = 4.0      # Max duration for yield gap-seeking (-4..-8 km/h)
OVERTAKE_GAP_SEEK_ADV_MAX_S = 3.5        # Max duration for advance gap-seeking (+4..+7 km/h)
OVERTAKE_GAP_SEEK_COOLDOWN_S = 6.0       # Cooldown after gap-seek window expires
OVERTAKE_LEAD_REACCEL_A_MS2 = 0.35       # Lead actively accelerating -> suppress unnecessary overtake
OVERTAKE_LEAD_REACCEL_DV_KPH = 5.0       # Lead gained +5 km/h over last 2s -> suppress overtake
OVERTAKE_LEAD_REACCEL_WIN_S = 2.0
OVERTAKE_LOW_QUAL_HOLD_S = 1.0           # Sustained 0x1B5 low lane quality duration before ODD pause
OVERTAKE_MIN_PASS_DIFF_KPH = 10.0        # Minimum passing speed advantage over target vehicle (km/h)
OVERTAKE_ADASIS_CURVE_DIST_M = 250.0     # ADASIS 0x094 curve preview lookahead window

OVERTAKE_PROFILE_SPECS: dict[int, dict[str, Any]] = {
  OVERTAKE_PROFILE_CHILL: {
    "name": "Chill",
    "label_kr": "안정",
    "ttc_max_s": 7.0,
    "fast_confirm_s": 2.2,
    "slow_time_default_s": 10.0,
    "d_safe_floor_mult": 0.80,
    "a_lead_freeze_ms2": -1.5,
    "boost_cap_kph": 5.0,
    "pass_margin_kph": 12.0,
    "accel_cap_ms2": 0.90,
    "min_hold_receding_s": 6.0,
    "min_hold_no_rec_s": 9.0,
    "clear_confirm_s": 2.5,
    "cooldown_default_s": 40.0,
    "gap_seek_yield_max_kph": 5.0,
    "gap_seek_adv_max_kph": 0.0,
    "allow_merge_yield": True,
    "allow_keep_right": True,
  },
  OVERTAKE_PROFILE_STANDARD: {
    "name": "Standard",
    "label_kr": "표준",
    "ttc_max_s": 9.5,
    "fast_confirm_s": 1.5,
    "slow_time_default_s": 7.0,
    "d_safe_floor_mult": 0.65,
    "a_lead_freeze_ms2": -1.8,
    "boost_cap_kph": 15.0,
    "pass_margin_kph": 15.0,
    "accel_cap_ms2": 1.15,
    "min_hold_receding_s": 5.0,
    "min_hold_no_rec_s": 8.0,
    "clear_confirm_s": 1.5,
    "cooldown_default_s": 25.0,
    "gap_seek_yield_max_kph": 8.0,
    "gap_seek_adv_max_kph": 5.0,
    "allow_merge_yield": True,
    "allow_keep_right": True,
  },
  OVERTAKE_PROFILE_HURRY: {
    "name": "Hurry",
    "label_kr": "신속",
    "ttc_max_s": 11.0,
    "fast_confirm_s": 1.1,
    "slow_time_default_s": 5.0,
    "d_safe_floor_mult": 0.55,
    "a_lead_freeze_ms2": -2.0,
    "boost_cap_kph": 20.0,
    "pass_margin_kph": 15.0,
    "accel_cap_ms2": 1.35,
    "min_hold_receding_s": 4.0,
    "min_hold_no_rec_s": 6.0,
    "clear_confirm_s": 1.2,
    "cooldown_default_s": 15.0,
    "gap_seek_yield_max_kph": 8.0,
    "gap_seek_adv_max_kph": 7.0,
    "allow_merge_yield": True,
    "allow_keep_right": True,
  },
}

_HEADWAY_BAR_TO_SEC: dict[int, float] = {1: 1.0, 2: 1.25, 3: 1.5, 4: 1.8}


def compute_adaptive_safety_envelope(
  v_ego_ms: float,
  v_lead_ms: float,
  *,
  lead_distance_bars: int = 3,
  follow_factor: float = 1.0,
  stop_distance_m: float = 5.0,
  floor_mult: float = 0.65,
) -> dict[str, float]:
  """Compute adaptive following & emergency-braking envelope from EV4 headway bars & speed."""
  v_e = max(0.0, float(v_ego_ms))
  v_l = max(0.0, float(v_lead_ms))
  bars = int(lead_distance_bars) if int(lead_distance_bars) in _HEADWAY_BAR_TO_SEC else 3
  f_fac = max(0.6, min(2.0, float(follow_factor) if (math.isfinite(follow_factor) and follow_factor > 0.0) else 1.0))
  stop_d = max(3.0, min(8.0, float(stop_distance_m) if (math.isfinite(stop_distance_m) and stop_distance_m > 0.0) else 5.0))
  t_headway = max(0.8, min(3.0, _HEADWAY_BAR_TO_SEC[bars] * f_fac))

  d_safe = v_e * t_headway + stop_d
  if v_e > v_l:
    d_brake_45 = ((v_e * v_e - v_l * v_l) / (2.0 * 4.5)) + v_e * 0.4 + stop_d
  else:
    d_brake_45 = v_e * 0.4 + stop_d
  d_safe_eff = max(d_safe, d_brake_45)
  d_hard_floor = max(14.0, float(floor_mult) * d_safe_eff)
  d_slow_max = min(115.0, max(80.0, 1.8 * d_safe_eff))
  d_fast_max = min(130.0, max(85.0, 2.3 * d_safe_eff))
  d_target_stop_margin = max(20.0, 0.9 * d_brake_45)
  return {
    "t_headway_s": round(t_headway, 3),
    "d_safe_m": round(d_safe, 2),
    "d_brake_45_m": round(d_brake_45, 2),
    "d_safe_eff_m": round(d_safe_eff, 2),
    "d_hard_floor_m": round(d_hard_floor, 2),
    "d_slow_max_m": round(d_slow_max, 2),
    "d_fast_max_m": round(d_fast_max, 2),
    "d_target_stop_margin_m": round(d_target_stop_margin, 2),
  }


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
  profile: int = OVERTAKE_PROFILE_STANDARD
  gap_seek: bool = True
  keep_right: bool = True
  prefer_lane2: bool = False
  merge_yield: bool = True
  return_retry_max: int = 2
  adjacent_shyness: bool = True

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
  lane_est_left: int = 0
  lane_est_right: int = 0
  lane_est_conf: float = 0.0
  lane_est_source: str = "none"    # "navi" | "edge_map" | "sensor" | "map_only" | "none"
  lane_est_label: str = ""
  tmap_target_lane: int = 0        # 1-based target lane from TMAP CarrotNavi v2 lane_current
  tmap_recommended_lanes: tuple[int, ...] = ()
  target_speed_kph: float = 0.0
  blocked_reason: str = ""
  hud_badge: str = ""
  # Smart Overtake v2 & Unified Status Fields
  overtake_stage: str = "none"         # "none"|"approach"|"waiting_left"|"changing_left"|"passing"|"returning_right"|"returning_backoff"|"manual_return"
  overtake_boost_kph: float = 0.0      # Temporary passing speed boost (+km/h above vCruise; 0 on cams/curves/rain)
  abort_guard_dir: str = "none"        # "none"|"left"|"right" (Layer-2 zombie-E2E abort guard for controlsd)
  manual_blocked_reason: str = ""      # Manual blinker auto-LC law/side wait reason for HUD & selfdrived
  queued_dir: str = "none"             # "none"|"left"|"right" (continuous 2-lane stalk queue)
  # FSD v3 Ultra Tactical & Longitudinal Extensions
  gap_seek_offset_kph: float = 0.0     # -8.0..+7.0 km/h tactical gap-seeking speed offset
  gap_seek_mode: str = "none"          # "none"|"yield"|"advance"
  overtake_accel_cap: float = 0.0      # Temporary highway passing accel ceiling (0.0=stock, 0.90~1.35 m/s^2)
  manual_return_alert: bool = False    # True when right return aborted/exhausted -> driver manual handover
  return_retry_count: int = 0          # Right-return BSD aborts counted in current pass
  return_retry_max: int = 2            # Max right-return retries before manual handover
  odd_degraded_reason: str = ""        # Active weather/sensor/DM degradation reason
  pass_through_active: bool = False    # True when adjacent vehicle just passed & gap opened
  shyness_offset_m: float = 0.0        # -0.25..0.0 m left lateral shyness bias during passing
  profile: int = OVERTAKE_PROFILE_STANDARD


def resolve_tmap_lane_target(
  lane_guidance: dict[str, Any] | None,
  cur_lane: int,
  lane_cnt: int,
  side: str,
) -> tuple[bool, int, bool, int]:
  """Fuse TMAP CarrotNavi v2 recommended lanes with EV4 real lane position (0x1EA).

  Returns `(used, lanes_to_target, already_in_target, target_lane_1b)`.
  Only engages when TMAP lane count matches EV4 `lane_cnt` exactly, preventing lane-index drift
  at temporary merge/deceleration pockets.
  """
  if not isinstance(lane_guidance, dict) or not bool(lane_guidance.get("active", False)):
    return False, 0, False, 0
  if not (1 <= cur_lane <= lane_cnt <= 16):
    return False, 0, False, 0
  tmap_cnt = int(lane_guidance.get("count", 0) or 0)
  if tmap_cnt != lane_cnt:
    return False, 0, False, 0

  rec = [int(x) for x in (lane_guidance.get("recommended_lanes") or ()) if 1 <= int(x) <= lane_cnt]
  target_lanes = rec
  if not target_lanes:
    dir_lanes = lane_guidance.get("direction_lanes") if isinstance(lane_guidance.get("direction_lanes"), dict) else {}
    if side == "right":
      cand = list(dir_lanes.get("fork_right") or ()) + list(dir_lanes.get("right") or ())
    elif side == "left":
      cand = list(dir_lanes.get("fork_left") or ()) + list(dir_lanes.get("left") or ())
    else:
      cand = []
    target_lanes = sorted({int(x) for x in cand if 1 <= int(x) <= lane_cnt})
  if not target_lanes:
    target_lanes = [int(x) for x in (lane_guidance.get("available_lanes") or ()) if 1 <= int(x) <= lane_cnt]
  if not target_lanes:
    return False, 0, False, 0

  if cur_lane in target_lanes:
    return True, 0, True, cur_lane

  best_tgt = min(target_lanes, key=lambda l: abs(l - cur_lane))
  if side == "right" and best_tgt <= cur_lane:
    return False, 0, False, 0
  if side == "left" and best_tgt >= cur_lane:
    return False, 0, False, 0
  return True, abs(best_tgt - cur_lane), False, best_tgt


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
    self._atc_turn_done_key: tuple[str, str] | None = None
    self._atc_turn_peak_steer_deg: float = 0.0
    self._atc_turn_yaw_accum_deg: float = 0.0
    self._atc_turn_stopped_s: float = 0.0
    self._atc_turn_rearm_on_go: bool = False
    self._atc_turn_rearm_fired: bool = False
    self._atc_turn_rearm_count: int = 0
    self._atc_turn_moving_after_rearm_s: float = 0.0
    self._last_tbt_dist_m: float = 0.0
    self._tbt_epoch: int = 0
    self._last_tbt_dir: str = "none"

    # Active blinker request tracking (shared with carcontroller via /dev/shm/ev4_atc_status.json)
    self._blinker_req_id: int = 0
    self._active_blinker_key: tuple[str, str, int] | None = None
    self._last_shm_sig: tuple | None = None
    self._last_shm_mono: float = 0.0

    # Auto Overtake v2/v3 state machine (target lock -> left LC -> passing boost -> physical pass verify -> safe right return)
    self._ot_slow_timer: float = 0.0
    self._ot_fast_timer: float = 0.0
    self._ot_left_clear_timer: float = 0.0
    self._ot_blocked_timer: float = 0.0
    self._ot_cooldown_until: float = 0.0
    self._ot_manual_suppress_until: float = 0.0
    self._ot_cancel_memory_until: float = 0.0
    self._ot_last_cooldown_s: float = 30.0
    self._ot_epoch: int = 0
    self._ot_latch_action: str = "none"
    self._ot_latch_mode: str = "slow"   # "slow" | "fast" | "return" | "keep_right" | "merge_yield"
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
    # FSD v3 Ultra tactical trackers
    self._ot_return_retry_count: int = 0
    self._ot_return_retry_max: int = 2
    self._ot_return_backoff_until: float = 0.0
    self._ot_manual_return_until: float = 0.0
    self._ot_low_qual_timer: float = 0.0
    self._lead_v_hist: deque[tuple[float, float]] = deque(maxlen=40)
    self._lane1_cruise_timer: float = 0.0
    self._lane3_cruise_timer: float = 0.0
    self._merge_yield_timer: float = 0.0
    self._gap_seek_mode: str = "none"
    self._gap_seek_timer_s: float = 0.0
    self._gap_seek_cooldown_until: float = 0.0
    # Cached latest context for manual blinker law/4-zone side shield evaluation
    self._last_ctx: dict[str, Any] = {}
    self._last_lane_est_meta: tuple[int, int, int, int, float, str, str] = (0, 0, 0, 0, 0.0, "none", "")

  def _stamp_lane_est(self, dec: AtcDecision) -> AtcDecision:
    ecur, etot, el, er, econf, esrc, elbl = self._last_lane_est_meta
    if dec.current_lane <= 0 and ecur > 0:
      dec.current_lane = ecur
    if dec.lane_count <= 0 and etot > 0:
      dec.lane_count = etot
    if not dec.lane_est_source or dec.lane_est_source == "none":
      dec.lane_est_left = el
      dec.lane_est_right = er
      dec.lane_est_conf = econf
      dec.lane_est_source = esrc
      dec.lane_est_label = elbl
    return dec

  def reset_session(self) -> None:
    self._active_blinker_key = None
    self._atc_turn_done_key = None
    self._atc_turn_peak_steer_deg = 0.0
    self._atc_turn_yaw_accum_deg = 0.0
    self._atc_turn_stopped_s = 0.0
    self._atc_turn_rearm_on_go = False
    self._atc_turn_rearm_fired = False
    self._atc_turn_rearm_count = 0
    self._atc_turn_moving_after_rearm_s = 0.0
    self._ot_manual_return_until = 0.0
    self._ot_low_qual_timer = 0.0
    self._lead_v_hist.clear()
    self._lane1_cruise_timer = 0.0
    self._lane3_cruise_timer = 0.0
    self._merge_yield_timer = 0.0
    self._gap_seek_mode = "none"
    self._gap_seek_timer_s = 0.0
    self._gap_seek_cooldown_until = 0.0
    self._reset_overtake_timers(clear_return=True)

  def _reset_overtake_timers(self, *, clear_return: bool = False) -> None:
    self._ot_slow_timer = 0.0
    self._ot_fast_timer = 0.0
    self._ot_left_clear_timer = 0.0
    self._ot_blocked_timer = 0.0
    self._ot_latch_action = "none"
    self._ot_latch_until = 0.0
    self._merge_yield_timer = 0.0
    self._gap_seek_mode = "none"
    self._gap_seek_timer_s = 0.0
    if clear_return:
      self._ot_return_pending = False
      self._ot_clear_right_timer = 0.0
      self._ot_passed_receding_seen = False
      self._ot_seen_beside = False
      self._ot_target_d0_m = 0.0
      self._ot_target_v_kph = 0.0
      self._ot_passed_dist_m = 0.0
      self._ot_return_retry_count = 0
      self._ot_return_backoff_until = 0.0

  def clear_manual_return_alert(self) -> None:
    """Acknowledge & clear manual right-return handover alert (e.g. when driver activates right blinker)."""
    self._ot_manual_return_until = 0.0
    self._ot_return_retry_count = 0

  def notify_manual_lane_change(self, now: float) -> None:
    """Suppress Auto Overtake cleanly after any driver-initiated blinker / lane change."""
    self._ot_manual_suppress_until = max(self._ot_manual_suppress_until, float(now) + OVERTAKE_MANUAL_COOLDOWN_S)
    self._ot_manual_return_until = 0.0
    self._lane1_cruise_timer = 0.0
    self._lane3_cruise_timer = 0.0
    self._reset_overtake_timers(clear_return=True)

  def notify_lane_change_aborted(self, action: str, reason: str, now: float) -> None:
    """Handle mid-maneuver abort from DesireHelper (esp. unforgiving right-return BSD retry/handover)."""
    t = float(now)
    self._ot_latch_action = "none"
    self._ot_latch_until = 0.0
    self._ot_clear_right_timer = 0.0
    self._active_blinker_key = None
    self._gap_seek_mode = "none"
    self._gap_seek_timer_s = 0.0
    if action == "overtake_return_right":
      self._ot_epoch += 1
      self._ot_return_retry_count += 1
      elapsed = (t - self._ot_completed_mono) if self._ot_completed_mono > 0.0 else 0.0
      if self._ot_return_retry_count > max(0, int(self._ot_return_retry_max)) or elapsed > OVERTAKE_RETURN_RETRY_WINDOW_S:
        self._ot_return_pending = False
        self._ot_return_backoff_until = 0.0
        self._ot_manual_return_until = t + OVERTAKE_MANUAL_RETURN_ALERT_S
      else:
        self._ot_return_pending = True
        self._ot_return_backoff_until = t + OVERTAKE_RETURN_BACKOFF_S
    elif action == "overtake_left":
      self._ot_epoch += 1
      self._ot_slow_timer = 0.0
      self._ot_fast_timer = 0.0
      self._ot_left_clear_timer = 0.0
      self._ot_blocked_timer = 0.0
      self._ot_cooldown_until = max(self._ot_cooldown_until, t + 5.0)
    elif action in ("keep_right_return", "merge_yield_left", "prefer_lane2_left"):
      self._ot_epoch += 1
      self._lane1_cruise_timer = 0.0
      self._lane3_cruise_timer = 0.0
      self._merge_yield_timer = 0.0
      self._ot_cooldown_until = max(self._ot_cooldown_until, t + 10.0)

  def notify_lane_change_completed(self, action: str, now: float) -> None:
    self._cooldown_until = float(now) + ATC_INTER_LANE_COOLDOWN_S
    if action in ("fork_left", "fork_right"):
      self._fork_done_key = (self._last_tbt_dir, str(self._tbt_epoch))
    elif action == "overtake_left":
      self._ot_epoch += 1
      self._ot_slow_timer = 0.0
      self._ot_fast_timer = 0.0
      self._ot_left_clear_timer = 0.0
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
      self._ot_return_retry_count = 0
      self._ot_return_backoff_until = 0.0
      self._ot_manual_return_until = 0.0
      self._lane1_cruise_timer = 0.0
      self._lane3_cruise_timer = 0.0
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
      self._ot_return_retry_count = 0
      self._ot_return_backoff_until = 0.0
      self._ot_manual_return_until = 0.0
      self._ot_latch_action = "none"
      self._ot_latch_until = 0.0
      self._ot_cooldown_until = float(now) + self._ot_last_cooldown_s
      self._lane1_cruise_timer = 0.0
      self._lane3_cruise_timer = 0.0
      self._active_blinker_key = None
    elif action in ("keep_right_return", "merge_yield_left", "prefer_lane2_left"):
      self._ot_epoch += 1
      self._ot_latch_action = "none"
      self._ot_latch_until = 0.0
      self._lane1_cruise_timer = 0.0
      self._lane3_cruise_timer = 0.0
      self._merge_yield_timer = 0.0
      self._ot_cooldown_until = float(now) + min(self._ot_last_cooldown_s, 15.0)
      self._active_blinker_key = None

  def notify_driver_cancel(self, now: float) -> None:
    if self._last_tbt_dir != "none":
      self._suppressed_key = (self._last_tbt_dir, str(self._tbt_epoch))
      self._suppressed_until = float(now) + ATC_CANCEL_SUPPRESS_S
    self._reset_overtake_timers(clear_return=True)
    self._ot_manual_return_until = 0.0
    self._lane1_cruise_timer = 0.0
    self._lane3_cruise_timer = 0.0
    self._ot_cancel_memory_until = max(self._ot_cancel_memory_until, float(now) + OVERTAKE_CANCEL_MEMORY_S)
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
    prof = int(round(_num("autoOvertakeProfile", float(OVERTAKE_PROFILE_STANDARD), 0.0, 2.0)))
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
      profile=prof,
      gap_seek=_flag("autoOvertakeGapSeek", True),
      keep_right=_flag("autoKeepRightEnabled", True),
      prefer_lane2=_flag("autoPreferLane2", False),
      merge_yield=_flag("autoMergeYieldEnabled", True),
      return_retry_max=int(round(_num("autoOvertakeReturnRetryMax", 2.0, 0.0, 3.0))),
      adjacent_shyness=_flag("fsdAdjacentShyness", True),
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
        raw_dist_m = float(st_tbt.get("raw_dist_m", dist_m) if st_tbt.get("raw_dist_m") is not None else dist_m)
        in_inter = bool(st_tbt.get("in_intersection", False)) or (
          -25.0 <= raw_dist_m <= 0.0 and int(st_tbt.get("turn_source", 0) or 0) == 2
        )
        if tdir != "none" and (dist_m > 0.0 or (tdir in ("left", "right") and in_inter)):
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
      if bool(mr_side.get("mutual_merge", False)):
        return False, "동시변경 차단"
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
      if (far_bsd_block or (strict_rear_dist and is_overtake)) and bool(sd.get("far_approach", False)):
        return False, "후방접근 대기"
      if strict_rear_dist and is_overtake and rr_d >= 24.9 and not rr_rec:
        return False, "후방포화 대기"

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
    manual_priority: bool = False,
  ) -> tuple[bool, str, bool]:
    """Evaluate unified 4-Zone Side Safety Shield + Korean Traffic Law for manual blinker auto lane change.

    Returns (clear, blocked_reason, hard_safety_block).
    - When manual_priority=True (user explicitly turned on the blinker), physical collision
      hazards (live OEM BSD, side-by-side <=6.5m / front-corner <=5.5m & lat<=2.6m,
      fast-closing rear <18m) hard-block, while clear solid lines, bus lanes, tunnels,
      no adjacent lane/shoulder, and sharp curves pause automatic execution with
      hard_safety_block=False (allowing intentional driver steering torque override when
      BSD is clear). Ambiguous/dashed-yellow lines and extra strict law zones are bypassed.
    - When manual_priority=False (strict law mode), full Korean traffic law checks apply.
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

    # 1. Hard physical collision guards
    if bsd_active or (not manual_priority and bsd_hold_active):
      return False, "후측방 대기", True
    fc = rear_radar.get("front_left" if side == "left" else "front_right") if isinstance(rear_radar, dict) else None
    if isinstance(fc, dict) and bool(fc.get("blocking", False)):
      fc_d = float(fc.get("dist_m", 0.0) or 0.0)
      fc_lat = float(fc.get("lat_m", 0.0) or 0.0)
      fc_close = (fc_lat <= 0.0) or (fc_d <= 5.5 and fc_lat <= 2.6)
      if not manual_priority or fc_close:
        return False, "측방차량 대기", True
    mr_side = multi_radar.get(f"{side}_lane") if isinstance(multi_radar, dict) else None
    if isinstance(mr_side, dict):
      if not manual_priority and bool(mr_side.get("mutual_merge", False)):
        return False, "동시변경 차단", False
      if bool(mr_side.get("close_blocking", False)):
        mr_d = float(mr_side.get("front_closest_d_m", 0.0) or 0.0)
        mr_immediate = (mr_d <= 0.0) or (0.1 <= mr_d <= 6.5)
        if mr_immediate:
          return False, "측방차량 대기", True
        if not manual_priority:
          return False, "측방차량 대기", False
      if not manual_priority and bool(mr_side.get("front_ttc_unsafe", False)):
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
      if manual_priority:
        if 0.1 <= rr_d < 18.0 and (rr_close >= 3.0 or rr_ttc < 2.5):
          return False, "후측방 고속접근", True
      else:
        if 0.1 <= rr_d < 24.9 and (rr_close >= 2.5 or rr_ttc < 3.0):
          return False, "후측방 고속접근", True
        if far_bsd_on and bool(sd.get("far_approach", False)):
          return False, "후방접근 대기", False

    # Prevent oncoming-lane / intersection left-turn laneChangeLeft even when manual_priority=True
    if side == "left":
      left_style = str(lane_cam.get("left_style") or "")
      left_yellow = bool(lane_cam.get("left_yellow", False))
      left_solid = bool(lane_cam.get("left_solid", False))
      cur_lane_l = int(lane_cam.get("current_lane", 0) or 0)
      lane_pos_valid_l = bool(lane_cam.get("lane_pos_valid", False))
      solid_yellow_center = left_yellow and (left_solid or left_style in ("solid_yellow", "double_yellow"))
      lane1_no_left = bool(lane_cam.get("available", False)) and lane_pos_valid_l and cur_lane_l == 1 and not geom_available
      tbt_d_obj = ev4.get("tbt") if isinstance(ev4, dict) and isinstance(ev4.get("tbt"), dict) else {}
      tbt_d = str(ctx.get("tbt_dir") or tbt_d_obj.get("direction") or tbt_d_obj.get("dir") or "")
      tbt_dist_l = float(ctx.get("tbt_dist_m", 0.0) or 0.0)
      if tbt_dist_l <= 0.0 and tbt_d_obj:
        tbt_dist_l = float(tbt_d_obj.get("dist_m", 0.0) or 0.0)
      tbt_in_inter_l = bool(tbt_d_obj.get("in_intersection", False)) or (
        bool(ctx.get("tbt_active", False)) and tbt_d == "left" and tbt_dist_l == 0.0
      )
      approaching_tbt_left = (tbt_d == "left" and ((0.0 < tbt_dist_l <= 85.0) or (tbt_in_inter_l and tbt_dist_l == 0.0)))
      if solid_yellow_center or lane1_no_left or approaching_tbt_left:
        return False, "중앙선/교차로 좌회전 보호", True

    solid_on, bus_on, law_on = self._read_law_flags()
    side_style = str(lane_cam.get("left_style" if side == "left" else "right_style") or "none")
    tunnel_active = (
      bool(adasis.get("tunnel_active", False))
      or bool(law_zones.get("tunnel_zone", False))
      or bool(law_zones.get("tunnel_no_lc_zone", False))
    )
    curv_abs = abs(float(curvature)) if math.isfinite(float(curvature)) else 0.0

    # User-priority manual blinker mode: enforce minimum non-negotiable rules for automatic
    # blinker LC (all hard_safety_block=False so driver steering torque can still override
    # when BSD is clear), while bypassing extra strict checks (bridge/school/undecided/dashed_yellow/far BSD).
    if manual_priority:
      if bus_on and (side_style in ("blue_solid", "blue_dashed") or bool(lane_cam.get("left_blue" if side == "left" else "right_blue", False))):
        return False, "버스전용차로 대기", False
      if solid_on and (
        side_style in ("solid_white", "solid_yellow", "blue_solid")
        or bool(lane_cam.get("left_solid" if side == "left" else "right_solid", False))
        or (now - self._solid_last_seen[side]) < ATC_SOLID_HOLD_S
      ):
        return False, "실선 대기", False
      if tunnel_active:
        return False, "터널 대기", False
      if not geom_available:
        return False, "차로 공간 대기", False
      if curv_abs > MANUAL_LC_MAX_CURVATURE:
        return False, "급커브 대기", False
      return True, "", False

    # 2. Sharp curve guard for automatic blinker LC
    if curv_abs > MANUAL_LC_MAX_CURVATURE:
      return False, "급커브 대기", False

    # 3. Korean Traffic Law rules (solid 1.2s hold, bus lane, centerline, tunnel/bridge/no-cutin/school/intersection)
    lc_avail = bool(lane_cam.get("available", False))
    lane_pos_valid = bool(lane_cam.get("lane_pos_valid", False))
    cur_lane = int(lane_cam.get("current_lane", 0) or 0)
    lane_cnt = int(lane_cam.get("lane_count", 0) or 0)
    link_class = int(adasis.get("link_class", 0) or 0)
    road_class = int(adasis.get("road_class", 0) or 0)
    ctrl_access = (link_class in (1, 2, 3)) or (road_class in (1, 2)) or bool(nda.get("is_highway", False))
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
    is_ot_act = action in ("overtake_left", "overtake_return_right", "keep_right_return", "merge_yield_left", "prefer_lane2_left")
    epoch = self._ot_epoch if is_ot_act else self._tbt_epoch
    key = (action, side, epoch)
    if key != self._active_blinker_key:
      self._active_blinker_key = key
      self._blinker_req_id += 1
    return self._blinker_req_id

  @staticmethod
  def _extract_single_lead(lead_obj: Any) -> tuple[bool, bool, float, float, float]:
    """Return (present, radar_confirmed, d_rel_m, v_lead_kph, a_lead_ms2) from leadOne/leadTwo."""
    if lead_obj is None:
      return False, False, 0.0, 0.0, 0.0
    if isinstance(lead_obj, dict):
      present = bool(lead_obj.get("present", lead_obj.get("status", False)))
      radar_ok = bool(lead_obj.get("radar", False))
      d_rel = float(lead_obj.get("dRel", 0.0) or 0.0)
      v_lead_ms = float(lead_obj.get("vLeadK", lead_obj.get("vLead", 0.0)) or 0.0)
      a_raw = lead_obj.get("aLeadK", lead_obj.get("aLead", 0.0))
      a_lead = float(a_raw or 0.0)
    else:
      present = bool(getattr(lead_obj, "present", getattr(lead_obj, "status", False)))
      radar_ok = bool(getattr(lead_obj, "radar", False))
      d_rel = float(getattr(lead_obj, "dRel", 0.0) or 0.0)
      v_lead_k = getattr(lead_obj, "vLeadK", None)
      v_lead_ms = float(v_lead_k if (v_lead_k is not None and math.isfinite(float(v_lead_k))) else (getattr(lead_obj, "vLead", 0.0) or 0.0))
      a_lead_k = getattr(lead_obj, "aLeadK", None)
      a_lead = float(a_lead_k if (a_lead_k is not None and math.isfinite(float(a_lead_k))) else (getattr(lead_obj, "aLead", 0.0) or 0.0))
    if not (present and math.isfinite(d_rel) and math.isfinite(v_lead_ms) and d_rel > 0.0):
      return False, False, 0.0, 0.0, 0.0
    if not math.isfinite(a_lead):
      a_lead = 0.0
    return True, radar_ok, max(0.0, d_rel), max(0.0, v_lead_ms * CV.MS_TO_KPH), a_lead

  @classmethod
  def _extract_lead_info(cls, radar_state: Any) -> tuple[bool, bool, float, float]:
    """Return (present, radar_confirmed, d_rel_m, v_lead_kph) from radarState.leadOne."""
    if radar_state is None:
      return False, False, 0.0, 0.0
    l1 = getattr(radar_state, "leadOne", None)
    if l1 is None and isinstance(radar_state, dict):
      l1 = radar_state.get("leadOne")
    p, r, d, v, _ = cls._extract_single_lead(l1)
    return p, r, d, v

  @classmethod
  def _extract_lead_ext(cls, radar_state: Any) -> tuple[bool, bool, float, float, float, bool, float, float, float]:
    """Return leadOne + leadTwo kinematics including aLeadK for Brake-First & Re-Accel filters."""
    if radar_state is None:
      return False, False, 0.0, 0.0, 0.0, False, 0.0, 0.0, 0.0
    l1 = getattr(radar_state, "leadOne", None)
    l2 = getattr(radar_state, "leadTwo", None)
    if isinstance(radar_state, dict):
      if l1 is None:
        l1 = radar_state.get("leadOne")
      if l2 is None:
        l2 = radar_state.get("leadTwo")
    p1, r1, d1, v1, a1 = cls._extract_single_lead(l1)
    p2, _r2, d2, v2, a2 = cls._extract_single_lead(l2)
    return p1, r1, d1, v1, a1, p2, d2, v2, a2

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
  def _extract_speed_enforcement(
    adasis_dict: dict[str, Any],
    section_dict: dict[str, Any],
    tsr_dict: dict[str, Any],
    nda_data: dict[str, Any],
  ) -> tuple[bool, bool, float]:
    """Return (spot_cam_active, section_active, section_limit_kph)."""
    cam = False
    sec = False
    sec_lim = 0.0
    if isinstance(adasis_dict, dict):
      if bool(adasis_dict.get("cam_active", False)) or float(adasis_dict.get("cam_limit_kph", 0.0) or 0.0) > 0.0:
        cam = True
      s_lim = float(adasis_dict.get("section_limit_kph", 0.0) or 0.0)
      if bool(adasis_dict.get("section_active", False)) or s_lim > 0.0:
        sec = True
        if s_lim > 0.0:
          sec_lim = s_lim
    if isinstance(section_dict, dict):
      s_lim2 = float(section_dict.get("limit_kph", 0.0) or 0.0)
      if bool(section_dict.get("active", False)) or s_lim2 > 0.0:
        sec = True
        if s_lim2 > 0.0:
          sec_lim = min(sec_lim, s_lim2) if sec_lim > 0.0 else s_lim2
    if isinstance(tsr_dict, dict):
      if bool(tsr_dict.get("speed_cam", False)):
        cam = True
      if bool(tsr_dict.get("section_alert", False)):
        sec = True
    if isinstance(nda_data, dict):
      if bool(nda_data.get("is_cam", False)) or float(nda_data.get("cam_limit", 0.0) or 0.0) > 0.0:
        cam = True
      s_lim3 = float(nda_data.get("section_limit", 0.0) or 0.0)
      if bool(nda_data.get("section_active", False)) or s_lim3 > 0.0:
        sec = True
        if s_lim3 > 0.0:
          sec_lim = min(sec_lim, s_lim3) if sec_lim > 0.0 else s_lim3
      sl = float(nda_data.get("speed_limit", 0.0) or 0.0)
      sd = float(nda_data.get("speed_limit_distance", 0.0) or 0.0)
      if sl > 0.0 and 0.0 < sd <= 800.0:
        cam = True
    return cam, sec, sec_lim

  @classmethod
  def _has_active_camera_or_section(
    cls,
    adasis_dict: dict[str, Any],
    section_dict: dict[str, Any],
    tsr_dict: dict[str, Any],
    nda_data: dict[str, Any],
  ) -> bool:
    cam, sec, _ = cls._extract_speed_enforcement(adasis_dict, section_dict, tsr_dict, nda_data)
    return bool(cam or sec)

  @staticmethod
  def _overtake_tbt_suppress_dist(
    v_ego: float,
    lane_pos_valid: bool,
    cur_lane: int,
    lane_cnt: int,
    tbt_dir: str,
  ) -> float:
    if lane_pos_valid and tbt_dir in ("fork_right", "right", "fork_left", "left"):
      lanes_needed = max(1, (lane_cnt - cur_lane) if tbt_dir in ("fork_right", "right") else (cur_lane - 1))
      return max(1000.0, min(1800.0, float(v_ego) * 30.0 + float(lanes_needed) * 220.0))
    return OVERTAKE_TBT_SUPPRESS_DIST_M

  @staticmethod
  def _right_return_bsd_blocking(
    carstate: Any,
    right_bsd_hold: bool,
    rear_radar: dict[str, Any],
    mr_r: dict[str, Any] | None,
    far_bsd_guard: bool,
  ) -> tuple[bool, str]:
    """Unforgiving right-return BSD guard: ANY presence/approach (<24.9m, incl. receding) blocks immediately."""
    if bool(getattr(carstate, "rightBlindspot", False)) or right_bsd_hold:
      return True, "후측방 대기"
    fc_r = rear_radar.get("front_right") if isinstance(rear_radar, dict) else None
    if isinstance(fc_r, dict) and bool(fc_r.get("blocking", False)):
      return True, "측방차량 대기"
    if isinstance(mr_r, dict):
      if bool(mr_r.get("mutual_merge", False)):
        return True, "동시변경 차단"
      if bool(mr_r.get("close_blocking", False)):
        return True, "측방차량 대기"
      if bool(mr_r.get("front_ttc_unsafe", False)):
        return True, "목표차로 저속"
    rr = rear_radar.get("right") if isinstance(rear_radar, dict) else None
    if isinstance(rr, dict):
      if bool(rr.get("oem_bsd", False)):
        return True, "후측방 대기"
      rr_d = float(rr.get("dist_m", 0.0) or 0.0)
      rr_close = float(rr.get("closing_ms", 0.0) or 0.0)
      rr_ttc = float(rr.get("rear_ttc_s", 99.0) or 99.0)
      if 0.1 <= rr_d < 24.9:
        if rr_close >= 2.5 or rr_ttc < 3.2:
          return True, "후측방 고속접근"
        return True, "후측방 근접"
      if far_bsd_guard and bool(rr.get("far_approach", False)):
        return True, "후방접근 대기"
      if rr_d >= 24.9 and not bool(rr.get("receding", False)):
        return True, "후방포화 대기"
    return False, ""

  def _update_gap_seek(self, desired_mode: str, desired_kph: float, dt: float, t: float) -> tuple[str, float]:
    if desired_mode == "none" or abs(desired_kph) < 0.5 or t < self._gap_seek_cooldown_until:
      self._gap_seek_mode = "none"
      self._gap_seek_timer_s = 0.0
      return "none", 0.0
    if desired_mode != self._gap_seek_mode:
      self._gap_seek_mode = desired_mode
      self._gap_seek_timer_s = 0.0
    self._gap_seek_timer_s += dt
    max_dur = OVERTAKE_GAP_SEEK_YIELD_MAX_S if desired_mode == "yield" else OVERTAKE_GAP_SEEK_ADV_MAX_S
    if self._gap_seek_timer_s > max_dur:
      self._gap_seek_cooldown_until = t + OVERTAKE_GAP_SEEK_COOLDOWN_S
      self._gap_seek_mode = "none"
      self._gap_seek_timer_s = 0.0
      return "none", 0.0
    return desired_mode, round(max(-8.0, min(7.0, float(desired_kph))), 1)

  @staticmethod
  def _compute_passing_boost_and_accel(
    ot_cfg: AutoOvertakeConfig,
    prof: dict[str, Any],
    set_kph: float,
    ref_target_v_kph: float,
    *,
    rain_mode: bool,
    cam_or_section: bool,
    lead_present: bool,
    lead_d_rel: float,
    curv_abs: float,
    stage: str,
  ) -> tuple[float, float]:
    """Compute passing speed boost (km/h) & highway accel cap (m/s^2) with minimum passing speed advantage."""
    if rain_mode or cam_or_section or curv_abs > OVERTAKE_MAX_CURVATURE:
      return 0.0, 0.0
    base_b = min(OVERTAKE_BOOST_MAX_KPH, max(0.0, float(ot_cfg.boost_kph)))
    if prof["name"] == "Chill":
      boost_ceiling = min(OVERTAKE_BOOST_MAX_KPH, min(base_b, float(prof["boost_cap_kph"])))
    else:
      boost_ceiling = min(OVERTAKE_BOOST_MAX_KPH, max(base_b, float(prof["boost_cap_kph"])))
    eff_b = 0.0
    if base_b > 0.0:
      if ref_target_v_kph > 0.0:
        needed_b = (ref_target_v_kph + float(prof["pass_margin_kph"])) - set_kph
        eff_b = min(boost_ceiling, max(min(base_b, boost_ceiling), needed_b))
      else:
        eff_b = min(base_b, boost_ceiling)

    if stage == "passing":
      if lead_present and lead_d_rel < 48.0:
        return 0.0, 0.0
      accel_cap = float(prof["accel_cap_ms2"]) if (not lead_present or lead_d_rel >= 55.0) else 0.0
      return round(eff_b, 1), round(accel_cap, 2)
    if stage == "changing_left":
      accel_cap = round(float(prof["accel_cap_ms2"]) * 0.85, 2) if (not lead_present or lead_d_rel >= 30.0) else 0.0
      return round(eff_b * 0.5, 1), accel_cap
    return 0.0, 0.0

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
    tbt_dir: str = "none",
    tbt_dist_m: float = 0.0,
    stub_dist_m: float = 0.0,
    left_bsd_hold: bool = False,
    right_bsd_hold: bool = False,
    left_geom_ok: bool = True,
    right_geom_ok: bool = True,
    cits_shm: dict[str, Any] | None = None,
    dm_alert: bool = False,
    publish_shm: bool = True,
  ) -> AtcDecision:
    self._ot_last_cooldown_s = ot_cfg.cooldown_s
    self._ot_return_retry_max = max(0, min(3, int(ot_cfg.return_retry_max)))
    raw_prof = max(0, min(2, int(ot_cfg.profile)))
    weather_code = int(adasis_dict.get("weather_code", 0) or 0) if isinstance(adasis_dict, dict) else 0
    rain_mode = (weather_code == 1)
    eff_prof_id = OVERTAKE_PROFILE_CHILL if rain_mode else raw_prof
    prof = OVERTAKE_PROFILE_SPECS[eff_prof_id]

    dec = AtcDecision(
      mode=mode,
      current_lane=cur_lane,
      lane_count=lane_cnt,
      return_retry_count=self._ot_return_retry_count,
      return_retry_max=self._ot_return_retry_max,
      profile=eff_prof_id,
      odd_degraded_reason="우천 안정모드" if rain_mode else "",
    )

    if not ot_cfg.enabled:
      self._reset_overtake_timers(clear_return=True)
      self._ot_manual_return_until = 0.0
      self._lane1_cruise_timer = 0.0
      self._lane3_cruise_timer = 0.0
      if publish_shm:
        self.publish_status(dec, "idle" if mode > ATC_MODE_OFF else "off", t)
      return dec

    # Active manual right-return driver handover alert takes priority until driver acknowledges or 6s expires
    if t < self._ot_manual_return_until:
      dec.overtake_stage = "manual_return"
      dec.manual_return_alert = True
      dec.hud_badge = "우측 직접 복귀"
      if publish_shm:
        self.publish_status(dec, "manual_return", t)
      return dec

    # Hard environmental, Korean traffic law, ODD degradation & navigation priority guards
    solid_on, bus_on, law_on = self._read_law_flags()
    lz = law_zones if isinstance(law_zones, dict) else {}
    tsr = tsr_dict if isinstance(tsr_dict, dict) else {}
    sec = section_dict if isinstance(section_dict, dict) else {}
    nda = nda_data if isinstance(nda_data, dict) else {}
    lc_d = lane_cam if isinstance(lane_cam, dict) else {}

    tbt_suppress_m = self._overtake_tbt_suppress_dist(v_ego, lane_pos_valid, cur_lane, lane_cnt, tbt_dir)
    tbt_near = bool(tbt_active and 0.0 < tbt_dist_m <= tbt_suppress_m)
    stub_near = bool(0.0 < stub_dist_m <= OVERTAKE_STUB_SUPPRESS_DIST_M)
    school_zone = bool(
      adasis_dict.get("school_zone", False)
      or adasis_dict.get("school_zone_380", False)
      or lz.get("school_zone", False)
    )
    slip_active = bool(chassis_dict.get("slip_active", False))
    tcs_state = int(chassis_dict.get("tcs_state", 0) or 0)
    sensor_blocked = bool(adasis_dict.get("sensor_blocked", False) or lc_d.get("sensor_blocked", False))

    # Empirical 0x1B5 quality guard: ONLY active when fresh_1b5 is True & sustained >= 1.0s (or both sides <= 1)
    fresh_1b5 = bool(lc_d.get("fresh_1b5", False))
    lq_1b5 = int(lc_d.get("left_qual", 3) if lc_d.get("left_qual") is not None else 3)
    rq_1b5 = int(lc_d.get("right_qual", 3) if lc_d.get("right_qual") is not None else 3)
    if fresh_1b5 and (lq_1b5 <= 1 or rq_1b5 <= 1):
      self._ot_low_qual_timer = min(5.0, self._ot_low_qual_timer + dt)
    else:
      self._ot_low_qual_timer = max(0.0, self._ot_low_qual_timer - dt * 2.0)
    cam_qual_bad = bool(
      fresh_1b5 and ((self._ot_low_qual_timer >= OVERTAKE_LOW_QUAL_HOLD_S) or (lq_1b5 <= 1 and rq_1b5 <= 1))
    )

    odd_pause_reason = ""
    if weather_code >= 2:
      odd_pause_reason = "악천후 추월제한"
    elif slip_active or tcs_state == 5:
      odd_pause_reason = "노면미끄럼 추월제한"
    elif sensor_blocked:
      odd_pause_reason = "센서오염 추월제한"
    elif cam_qual_bad:
      odd_pause_reason = "차선인식불량 추월제한"
    elif dm_alert:
      odd_pause_reason = "운전자주의 추월제한"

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

    if tbt_near or stub_near or adasis_toll_active or tunnel_active or school_zone or cits_stop or no_overtake_zone or odd_pause_reason:
      self._reset_overtake_timers(clear_return=True)
      self._lane1_cruise_timer = 0.0
      self._lane3_cruise_timer = 0.0
      if odd_pause_reason:
        dec.odd_degraded_reason = odd_pause_reason
        dec.hud_badge = odd_pause_reason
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
      self._lane1_cruise_timer = 0.0
      self._lane3_cruise_timer = 0.0
      if publish_shm:
        self.publish_status(dec, "idle" if mode > ATC_MODE_OFF else "off", t)
      return dec

    if steering_pressed or brake_pressed or gas_pressed:
      self._ot_slow_timer = 0.0
      self._ot_fast_timer = 0.0
      self._ot_latch_action = "none"
      self._ot_latch_until = 0.0
      self._gap_seek_mode = "none"
      self._gap_seek_timer_s = 0.0
      self._lane1_cruise_timer = 0.0
      self._lane3_cruise_timer = 0.0
      if publish_shm:
        self.publish_status(dec, "idle" if mode > ATC_MODE_OFF else "off", t)
      return dec

    if curv_abs > OVERTAKE_MAX_CURVATURE or steer_abs > OVERTAKE_MAX_STEER_DEG:
      self._ot_slow_timer = max(0.0, self._ot_slow_timer - dt * 2.0)
      self._ot_fast_timer = 0.0
      self._ot_clear_right_timer = 0.0
      self._gap_seek_mode = "none"
      self._gap_seek_timer_s = 0.0
      if publish_shm:
        self.publish_status(dec, "idle" if mode > ATC_MODE_OFF else "off", t)
      return dec

    # Extended lead kinematics (leadOne + leadTwo) + Adaptive Safety-Braking Envelope
    lead_present, lead_radar, lead_d_rel, lead_v_kph, lead_a_ms2, l2_present, l2_d_rel, _l2_v_kph, l2_a_ms2 = self._extract_lead_ext(radar_state)
    spot_cam, sec_active, sec_limit_kph = self._extract_speed_enforcement(adasis_dict, sec, tsr, nda)
    cam_or_section = bool(spot_cam or sec_active)

    # Lead speed history for Re-Accel Filter (+5 km/h over last 2s)
    if lead_present:
      self._lead_v_hist.append((t, lead_v_kph))
      while self._lead_v_hist and (t - self._lead_v_hist[0][0]) > OVERTAKE_LEAD_REACCEL_WIN_S + 0.5:
        self._lead_v_hist.popleft()
    else:
      self._lead_v_hist.clear()

    lead_bars = int(getattr(carstate, "leadDistanceBars", 3) or 3)
    try:
      scc_follow = float(ntune_scc_get("followDistanceFactor"))
      scc_stop_d = float(ntune_scc_get("stopDistance"))
    except Exception:
      scc_follow, scc_stop_d = 1.0, 5.0
    env = compute_adaptive_safety_envelope(
      v_ego,
      (lead_v_kph * CV.KPH_TO_MS) if lead_present else v_ego,
      lead_distance_bars=lead_bars,
      follow_factor=scc_follow if scc_follow > 0.0 else 1.0,
      stop_distance_m=scc_stop_d if scc_stop_d > 0.0 else 5.0,
      floor_mult=float(prof["d_safe_floor_mult"]),
    )

    mr_l = multi_radar.get("left_lane") if isinstance(multi_radar, dict) else None
    mr_r = multi_radar.get("right_lane") if isinstance(multi_radar, dict) else None
    rr_right = rear_radar.get("right") if isinstance(rear_radar, dict) else None
    rr_left = rear_radar.get("left") if isinstance(rear_radar, dict) else None
    fc_right = rear_radar.get("front_right") if isinstance(rear_radar, dict) else None
    fc_left = rear_radar.get("front_left") if isinstance(rear_radar, dict) else None

    # ── Phase C: Passing Acceleration + Physical Pass Verification + Convoy + Unforgiving Right Return ──
    if self._ot_return_pending:
      self._lane1_cruise_timer = 0.0
      self._lane3_cruise_timer = 0.0
      elapsed_after = t - self._ot_completed_mono
      if elapsed_after > OVERTAKE_RETURN_EXPIRE_S or v_ego_kph < ot_cfg.min_speed_kph * 0.7:
        if self._ot_return_retry_count > 0:
          self._ot_return_pending = False
          self._ot_manual_return_until = t + OVERTAKE_MANUAL_RETURN_ALERT_S
          dec.overtake_stage = "manual_return"
          dec.manual_return_alert = True
          dec.hud_badge = "우측 직접 복귀"
          if publish_shm:
            self.publish_status(dec, "manual_return", t)
          return dec
        self._reset_overtake_timers(clear_return=True)
      else:
        # 1. Track physical pass progress via right side sensors + relative speed integration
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
        fallback_passed = bool(self._ot_target_d0_m <= 0.0 and elapsed_after >= float(prof["min_hold_no_rec_s"]))
        physically_passed = bool(radar_passed or dist_passed or fallback_passed)

        # Adjacent Vehicle Lateral Shyness (left shift -0.15..-0.25m while passing close right-side traffic)
        shy_m = 0.0
        if ot_cfg.adjacent_shyness:
          min_y_r = float(mr_r.get("min_abs_y_near", 99.0) or 99.0) if isinstance(mr_r, dict) else 99.0
          if right_bsd_now or right_fc_blk or (1.5 <= min_y_r <= 2.0):
            shy_m = -0.22
          elif 2.0 < min_y_r <= 2.4:
            shy_m = -0.16
        dec.shyness_offset_m = shy_m

        # 2. Compute safe passing speed boost + Overtake Punch Accel cap (0 on cam/section/rain/close lead/timeout)
        convoy_active = bool(ot_cfg.multi_radar_guard and isinstance(mr_r, dict) and mr_r.get("convoy_active", False))
        pass_time_lim = OVERTAKE_CONVOY_MAX_S if convoy_active else OVERTAKE_PASS_TIMEOUT_S
        if elapsed_after <= pass_time_lim:
          passing_boost_kph, passing_accel_cap = self._compute_passing_boost_and_accel(
            ot_cfg, prof, set_kph, self._ot_target_v_kph,
            rain_mode=rain_mode, cam_or_section=cam_or_section,
            lead_present=lead_present, lead_d_rel=lead_d_rel, curv_abs=curv_abs,
            stage="passing",
          )
        else:
          passing_boost_kph, passing_accel_cap = 0.0, 0.0

        stay_in_lane2 = bool(ot_cfg.prefer_lane2 and ctrl_access and lane_pos_valid and lane_cnt >= 3 and cur_lane == 2)
        if (not ot_cfg.return_right) or stay_in_lane2:
          if (physically_passed and not convoy_active) or elapsed_after > pass_time_lim:
            self._reset_overtake_timers(clear_return=True)
          else:
            dec.overtake_stage = "passing"
            dec.overtake_boost_kph = passing_boost_kph
            dec.overtake_accel_cap = passing_accel_cap
            dec.hud_badge = f"추월 가속 +{int(round(passing_boost_kph))}" if passing_boost_kph >= 1.0 else ("2차로 추월 유지" if stay_in_lane2 else "추월 주행중")
            if publish_shm:
              self.publish_status(dec, "passing", t)
            return dec
        else:
          right_lane_exists = (not lane_pos_valid) or (lane_cnt >= 2 and cur_lane < lane_cnt)
          if not right_lane_exists:
            self._reset_overtake_timers(clear_return=True)
          else:
            min_hold_s = float(prof["min_hold_receding_s"]) if self._ot_passed_receding_seen else float(prof["min_hold_no_rec_s"])
            clear_confirm_s = float(prof["clear_confirm_s"])

            # Unforgiving right-return BSD check (ZERO receding exception!)
            right_bsd_blk, right_bsd_reason = self._right_return_bsd_blocking(
              carstate, right_bsd_hold, rear_radar,
              mr_r if ot_cfg.multi_radar_guard else None,
              ot_cfg.far_bsd_guard,
            )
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
              allow_receding_rear=False,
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
            # Convoy & Anti-ping-pong right return guard
            convoy_hold = False
            if r_clear and ot_cfg.multi_radar_guard and isinstance(mr_r, dict):
              rf_d = float(mr_r.get("front_slow_dist_m", 0.0) or 0.0)
              rf_v = float(mr_r.get("front_slow_v_kph", 0.0) or 0.0)
              if convoy_active and elapsed_after < OVERTAKE_CONVOY_MAX_S:
                r_clear, r_reason = False, "연속추월(우차로저속)"
                convoy_hold = True
              elif 5.0 <= rf_d <= OVERTAKE_RETURN_FRONT_SLOW_DIST_M and rf_v > 0.0 and rf_v < (set_kph - 6.0):
                r_clear, r_reason = False, "우차로저속(추월유지)"
                convoy_hold = bool(elapsed_after < OVERTAKE_CONVOY_MAX_S)

            ret_latched = (self._ot_latch_action == "overtake_return_right" and t <= self._ot_latch_until)

            # Unforgiving immediate abort if right BSD triggers while return is latched (pre-blink / starting)
            if ret_latched and right_bsd_blk:
              self._ot_latch_action = "none"
              self._ot_latch_until = 0.0
              self._ot_clear_right_timer = 0.0
              self._active_blinker_key = None
              self._ot_epoch += 1
              self._ot_return_retry_count += 1
              dec.return_retry_count = self._ot_return_retry_count
              if self._ot_return_retry_count > self._ot_return_retry_max or elapsed_after > OVERTAKE_RETURN_RETRY_WINDOW_S:
                self._ot_return_pending = False
                self._ot_return_backoff_until = 0.0
                self._ot_manual_return_until = t + OVERTAKE_MANUAL_RETURN_ALERT_S
                dec.overtake_stage = "manual_return"
                dec.manual_return_alert = True
                dec.blocked_reason = right_bsd_reason
                dec.hud_badge = "우측 직접 복귀"
                if publish_shm:
                  self.publish_status(dec, "manual_return", t)
                return dec
              self._ot_return_backoff_until = t + OVERTAKE_RETURN_BACKOFF_S
              dec.overtake_stage = "returning_backoff"
              dec.blocked_reason = right_bsd_reason
              dec.hud_badge = f"우측 복귀 재시도 ({self._ot_return_retry_count}/{self._ot_return_retry_max})"
              if publish_shm:
                self.publish_status(dec, "waiting", t)
              return dec

            # Retry window exhausted after prior BSD abort -> driver manual handover
            if self._ot_return_retry_count > 0 and elapsed_after > OVERTAKE_RETURN_RETRY_WINDOW_S:
              self._ot_return_pending = False
              self._ot_return_backoff_until = 0.0
              self._ot_manual_return_until = t + OVERTAKE_MANUAL_RETURN_ALERT_S
              dec.overtake_stage = "manual_return"
              dec.manual_return_alert = True
              dec.hud_badge = "우측 직접 복귀"
              if publish_shm:
                self.publish_status(dec, "manual_return", t)
              return dec

            # 3.0s backoff cooldown after right-return BSD abort
            if t < self._ot_return_backoff_until:
              self._ot_clear_right_timer = 0.0
              dec.overtake_stage = "returning_backoff"
              dec.blocked_reason = right_bsd_reason if right_bsd_blk else r_reason
              dec.hud_badge = f"우측 복귀 재시도 ({self._ot_return_retry_count}/{self._ot_return_retry_max})"
              if publish_shm:
                self.publish_status(dec, "waiting", t)
              return dec

            r_pass_through = bool(isinstance(mr_r, dict) and mr_r.get("pass_through_ready", False))
            if physically_passed and elapsed_after >= min_hold_s and r_clear:
              eff_confirm = min(clear_confirm_s, 0.8) if r_pass_through else clear_confirm_s
              self._ot_clear_right_timer = min(10.0, self._ot_clear_right_timer + dt)
            else:
              eff_confirm = clear_confirm_s
              self._ot_clear_right_timer = 0.0

            if ret_latched or self._ot_clear_right_timer >= eff_confirm:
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
              dec.overtake_accel_cap = 0.0
              dec.shyness_offset_m = 0.0
              dec.pass_through_active = bool(r_clear and r_pass_through)
              if r_clear:
                dec.blinker_req = "right"
                dec.blinker_req_id = self._next_blinker_id(dec.action, "right")
                dec.hud_badge = "통과 직후 진입" if r_pass_through else "추월 후 우측 복귀"
              else:
                dec.hud_badge = f"우측 복귀 대기 · {r_reason}"
              if publish_shm:
                self.publish_status(dec, "ready" if r_clear else "waiting", t)
              return dec

            # Active Gap-Seeking while waiting to return right (ONLY after physically_passed & blocked by traffic)
            gs_mode, gs_kph = "none", 0.0
            if ot_cfg.gap_seek and physically_passed and elapsed_after >= min_hold_s and not r_clear and right_bsd_blk:
              rr_far = bool(isinstance(rr_right, dict) and rr_right.get("far_approach", False))
              rr_close = float(rr_right.get("closing_ms", 0.0) or 0.0) if isinstance(rr_right, dict) else 0.0
              if (rr_far or rr_close >= 2.0) and v_ego_kph >= 55.0:
                gs_mode, gs_kph = self._update_gap_seek("yield", -min(float(prof["gap_seek_yield_max_kph"]), 6.0), dt, t)
              elif (right_bsd_now or right_fc_blk) and float(prof["gap_seek_adv_max_kph"]) > 0.0 and not cam_or_section and not rain_mode and (not lead_present or lead_d_rel >= 60.0):
                gs_mode, gs_kph = self._update_gap_seek("advance", min(float(prof["gap_seek_adv_max_kph"]), 5.0), dt, t)
              else:
                gs_mode, gs_kph = self._update_gap_seek("none", 0.0, dt, t)
            else:
              self._update_gap_seek("none", 0.0, dt, t)

            # Still actively passing in the left lane (dec.active stays False so no desire/blinker yet)
            dec.overtake_stage = "passing"
            keep_boost = (not physically_passed) or (elapsed_after < min_hold_s) or convoy_hold
            dec.overtake_boost_kph = passing_boost_kph if keep_boost else 0.0
            dec.overtake_accel_cap = passing_accel_cap if keep_boost else 0.0
            dec.gap_seek_mode = gs_mode
            dec.gap_seek_offset_kph = gs_kph
            if gs_mode == "yield":
              dec.hud_badge = "갭 정렬 감속"
            elif gs_mode == "advance":
              dec.hud_badge = "갭 정렬 가속"
            elif convoy_hold and r_reason:
              dec.hud_badge = f"연속 추월 · {r_reason}" if "연속추월" not in r_reason else r_reason
            elif dec.overtake_boost_kph >= 1.0:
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

    # ── Suppress active maneuvers during driver manual cooldown (15s) or driver cancel memory (45s) ──
    if t < self._ot_manual_suppress_until or t < self._ot_cancel_memory_until:
      self._ot_slow_timer = 0.0
      self._ot_fast_timer = 0.0
      self._ot_blocked_timer = 0.0
      self._lane1_cruise_timer = 0.0
      self._lane3_cruise_timer = 0.0
      self._merge_yield_timer = 0.0
      if publish_shm:
        self.publish_status(dec, "idle" if mode > ATC_MODE_OFF else "off", t)
      return dec

    # ── Keep-Right (Lane-1 Passing-Lane Yield) when cruising empty Lane 1 on >=3-lane highway ──
    if lane_pos_valid and cur_lane == 1 and lane_cnt >= 3 and ctrl_access:
      kr_latched = (self._ot_latch_action == "keep_right_return" and t <= self._ot_latch_until)
      right_slow_far = True
      if ot_cfg.multi_radar_guard and isinstance(mr_r, dict):
        rf_d = float(mr_r.get("front_slow_dist_m", 0.0) or 0.0)
        rf_v = float(mr_r.get("front_slow_v_kph", 0.0) or 0.0)
        if 5.0 <= rf_d <= 90.0 and rf_v > 0.0 and rf_v < (set_kph - 5.0):
          right_slow_far = False
      if (
        (ot_cfg.keep_right or ot_cfg.prefer_lane2)
        and bool(prof["allow_keep_right"])
        and t >= self._ot_cooldown_until
        and v_ego_kph >= max(65.0, ot_cfg.min_speed_kph)
        and (not lead_present or lead_d_rel > 95.0)
        and right_slow_far
      ):
        self._lane1_cruise_timer = min(60.0, self._lane1_cruise_timer + dt)
      else:
        self._lane1_cruise_timer = 0.0

      if kr_latched or self._lane1_cruise_timer >= OVERTAKE_KEEP_RIGHT_HOLD_S:
        r_bsd_blk, r_bsd_reason = self._right_return_bsd_blocking(
          carstate, right_bsd_hold, rear_radar,
          mr_r if ot_cfg.multi_radar_guard else None,
          ot_cfg.far_bsd_guard,
        )
        r_clear, r_reason = self._side_gates(
          side="right",
          is_pre_lane=True,
          lane_cam_avail=lc_avail,
          side_style=r_style,
          bsd_active=bool(getattr(carstate, "rightBlindspot", False)),
          bsd_hold_active=right_bsd_hold,
          geom_available=right_geom_ok,
          rear_radar=rear_radar,
          tunnel_active=tunnel_active,
          far_bsd_block=ot_cfg.far_bsd_guard,
          now=t,
          strict_rear_dist=True,
          allow_receding_rear=False,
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
        if r_clear and not r_bsd_blk:
          if not kr_latched:
            self._ot_latch_action = "keep_right_return"
            self._ot_latch_mode = "keep_right"
            self._ot_latch_until = t + OVERTAKE_LATCH_MAX_S
          dec.active = True
          dec.action = "keep_right_return"
          dec.side = "right"
          dec.desire_type = "lane_change"
          dec.should_execute = True
          dec.pre_blink_sec = OVERTAKE_PRE_BLINK_S if kick_on else 0.0
          dec.gates_clear = True
          dec.blinker_req = "right"
          dec.blinker_req_id = self._next_blinker_id(dec.action, "right")
          dec.hud_badge = "1차로 양보 →"
          if publish_shm:
            self.publish_status(dec, "ready", t)
          return dec
        elif kr_latched:
          self._ot_latch_action = "none"
          self._ot_latch_until = 0.0
          self._active_blinker_key = None
    else:
      self._lane1_cruise_timer = 0.0

    # Already in Lane 1 (leftmost passing lane) or single-lane road -> never overtake left
    if lane_pos_valid and (cur_lane <= 1 or lane_cnt < 2):
      self._ot_slow_timer = 0.0
      self._ot_fast_timer = 0.0
      self._ot_blocked_timer = 0.0
      self._lane3_cruise_timer = 0.0
      if publish_shm:
        self.publish_status(dec, "idle" if mode > ATC_MODE_OFF else "off", t)
      return dec

    # Respect cooldown unless an active overtake / merge-yield / prefer-lane2 is already latched in pre_blink/execution
    ot_latched = (self._ot_latch_action == "overtake_left" and t <= self._ot_latch_until)
    my_latched = (self._ot_latch_action == "merge_yield_left" and t <= self._ot_latch_until)
    p2_latched = (self._ot_latch_action == "prefer_lane2_left" and t <= self._ot_latch_until)
    if not (ot_latched or my_latched or p2_latched) and t < self._ot_cooldown_until:
      self._ot_slow_timer = 0.0
      self._ot_fast_timer = 0.0
      self._lane3_cruise_timer = 0.0
      self._merge_yield_timer = 0.0
      if publish_shm:
        self.publish_status(dec, "idle" if mode > ATC_MODE_OFF else "off", t)
      return dec

    # ── Highway Merge Yield: outermost right lane yields left for merging vehicle ──
    if (
      ot_cfg.merge_yield
      and bool(prof["allow_merge_yield"])
      and ctrl_access
      and lane_pos_valid
      and lane_cnt >= 2
      and cur_lane == lane_cnt
      and not ot_latched
      and v_ego_kph >= max(60.0, ot_cfg.min_speed_kph)
    ):
      right_merging = bool(
        (isinstance(fc_right, dict) and fc_right.get("blocking", False))
        or (isinstance(mr_r, dict) and (mr_r.get("close_blocking", False) or mr_r.get("front_ttc_unsafe", False) or mr_r.get("mutual_merge", False)))
      )
      if right_merging:
        self._merge_yield_timer = min(5.0, self._merge_yield_timer + dt)
      else:
        self._merge_yield_timer = max(0.0, self._merge_yield_timer - dt * 2.0)

      if my_latched or self._merge_yield_timer >= OVERTAKE_MERGE_YIELD_CONFIRM_S:
        ml_clear, _ml_reason = self._side_gates(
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
        if ml_clear:
          if not my_latched:
            self._ot_latch_action = "merge_yield_left"
            self._ot_latch_mode = "merge_yield"
            self._ot_latch_until = t + OVERTAKE_LATCH_MAX_S
          dec.active = True
          dec.action = "merge_yield_left"
          dec.side = "left"
          dec.desire_type = "lane_change"
          dec.should_execute = True
          dec.pre_blink_sec = OVERTAKE_PRE_BLINK_S if kick_on else 0.0
          dec.gates_clear = True
          dec.blinker_req = "left"
          dec.blinker_req_id = self._next_blinker_id(dec.action, "left")
          dec.hud_badge = "합류차 양보 ←"
          if publish_shm:
            self.publish_status(dec, "ready", t)
          return dec
        elif my_latched:
          self._ot_latch_action = "none"
          self._ot_latch_until = 0.0
          self._active_blinker_key = None
    else:
      self._merge_yield_timer = 0.0

    # ── Highway Prefer-Lane-2 (opt-in): on >=3-lane mainline, cruise-shift from Lane 3+ into Lane 2 when left is clear ──
    if (
      ot_cfg.prefer_lane2
      and ctrl_access
      and lane_pos_valid
      and lane_cnt >= 3
      and cur_lane >= 3
      and not ot_latched
      and not my_latched
      and not rain_mode
    ):
      left_slow_far = True
      if ot_cfg.multi_radar_guard and isinstance(mr_l, dict):
        lf_d = float(mr_l.get("front_slow_dist_m", 0.0) or 0.0)
        lf_v = float(mr_l.get("front_slow_v_kph", 0.0) or 0.0)
        if 5.0 <= lf_d <= 90.0 and lf_v > 0.0 and lf_v < (set_kph - 5.0):
          left_slow_far = False
      if (
        t >= self._ot_cooldown_until
        and v_ego_kph >= max(65.0, ot_cfg.min_speed_kph)
        and (not lead_present or lead_d_rel > 80.0)
        and left_slow_far
      ):
        self._lane3_cruise_timer = min(60.0, self._lane3_cruise_timer + dt)
      else:
        self._lane3_cruise_timer = 0.0

      if p2_latched or self._lane3_cruise_timer >= OVERTAKE_KEEP_RIGHT_HOLD_S:
        p2_clear, _p2_reason = self._side_gates(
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
          allow_receding_rear=False,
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
        if p2_clear:
          if not p2_latched:
            self._ot_latch_action = "prefer_lane2_left"
            self._ot_latch_mode = "prefer_lane2"
            self._ot_latch_until = t + OVERTAKE_LATCH_MAX_S
          dec.active = True
          dec.action = "prefer_lane2_left"
          dec.side = "left"
          dec.desire_type = "lane_change"
          dec.should_execute = True
          dec.pre_blink_sec = OVERTAKE_PRE_BLINK_S if kick_on else 0.0
          dec.gates_clear = True
          dec.blinker_req = "left"
          dec.blinker_req_id = self._next_blinker_id(dec.action, "left")
          dec.hud_badge = "2차로 이동 ←"
          if publish_shm:
            self.publish_status(dec, "ready", t)
          return dec
        elif p2_latched:
          self._ot_latch_action = "none"
          self._ot_latch_until = 0.0
          self._active_blinker_key = None
    else:
      self._lane3_cruise_timer = 0.0

    # ── Left Overtake Evaluation (FSD v3: Brake-First, Adaptive Envelope, Re-Accel Filter, Curve Preview, Smart Section) ──
    # 1. Brake-First Emergency Freeze (hard braking lead1/lead2 or closer than adaptive safety floor)
    brake_first = bool(
      (lead_present and lead_a_ms2 <= float(prof["a_lead_freeze_ms2"]))
      or (l2_present and 0.0 < l2_d_rel <= 95.0 and l2_a_ms2 <= -2.0)
      or (lead_present and lead_d_rel < env["d_hard_floor_m"])
    )
    if brake_first and not ot_latched:
      self._ot_slow_timer = 0.0
      self._ot_fast_timer = 0.0
      self._ot_blocked_timer = 0.0
      self._update_gap_seek("none", 0.0, dt, t)
      dec.blocked_reason = "전방급감속 제동우선"
      if publish_shm:
        self.publish_status(dec, "idle" if mode > ATC_MODE_OFF else "off", t)
      return dec

    # 2. ADASIS 0x094 Curve Preview Lookahead (don't start overtaking right before a sharp curve!)
    curve_prev_kph = float(adasis_dict.get("curve_preview_kph", 0.0) or 0.0) if isinstance(adasis_dict, dict) else 0.0
    curve_dist_m = float(adasis_dict.get("curve_dist_m", 0.0) or 0.0) if isinstance(adasis_dict, dict) else 0.0
    curve_ahead_block = bool(
      curve_prev_kph > 0.0
      and 0.0 < curve_dist_m <= OVERTAKE_ADASIS_CURVE_DIST_M
      and curve_prev_kph < (set_kph - 10.0)
    )
    if curve_ahead_block and not ot_latched:
      self._ot_slow_timer = max(0.0, self._ot_slow_timer - dt * 2.0)
      self._ot_fast_timer = 0.0
      if publish_shm:
        self.publish_status(dec, "idle" if mode > ATC_MODE_OFF else "off", t)
      return dec

    # 3. Lead Re-Acceleration Filter (skip overtake when lead is already accelerating back up)
    hist_dv = (lead_v_kph - self._lead_v_hist[0][1]) if (len(self._lead_v_hist) >= 2 and (t - self._lead_v_hist[0][0]) >= 1.2) else 0.0
    lead_reaccel = bool(lead_present and (lead_a_ms2 >= OVERTAKE_LEAD_REACCEL_A_MS2 or hist_dv >= OVERTAKE_LEAD_REACCEL_DV_KPH))
    if lead_reaccel and not ot_latched:
      self._ot_slow_timer = max(0.0, self._ot_slow_timer - dt * 2.5)
      self._ot_fast_timer = 0.0
      if publish_shm:
        self.publish_status(dec, "idle" if mode > ATC_MODE_OFF else "off", t)
      return dec

    # 4. Smart Section-Speed Zone Gate (boost=0, allow overtake ONLY for ultra-slow lead <= limit - 15 kph)
    if sec_active and not ot_latched:
      eff_sec_lim = sec_limit_kph if sec_limit_kph > 0.0 else set_kph
      if (not lead_present) or lead_v_kph > (eff_sec_lim - 15.0):
        self._ot_slow_timer = 0.0
        self._ot_fast_timer = 0.0
        if publish_shm:
          self.publish_status(dec, "idle" if mode > ATC_MODE_OFF else "off", t)
        return dec

    # 5. Minimum Passing Speed Advantage Guard (need >= +10 km/h speed margin over target vehicle)
    max_pass_boost = 0.0 if (cam_or_section or rain_mode or ot_cfg.boost_kph <= 0.0) else (
      min(OVERTAKE_BOOST_MAX_KPH, min(ot_cfg.boost_kph, float(prof["boost_cap_kph"])))
      if prof["name"] == "Chill"
      else min(OVERTAKE_BOOST_MAX_KPH, max(ot_cfg.boost_kph, float(prof["boost_cap_kph"])))
    )
    has_pass_speed_margin = (not lead_present) or ((set_kph + max_pass_boost - lead_v_kph) >= OVERTAKE_MIN_PASS_DIFF_KPH)

    drop_pct = ((set_kph - v_ego_kph) / max(1.0, set_kph)) * 100.0
    congested = bool(ot_cfg.max_drop_pct > 0.0 and drop_pct >= ot_cfg.max_drop_pct)

    # Path B: Preemptive Fast Overtake on Highway/Expressway (adaptive distance & TTC by profile)
    v_closing_ms = max(0.0, v_ego - (lead_v_kph * CV.KPH_TO_MS))
    lead_ttc_s = (lead_d_rel / v_closing_ms) if v_closing_ms > 0.3 else 99.0
    fast_cond = bool(
      ot_cfg.fast_speed_diff_kph > 0.0
      and ctrl_access
      and lead_present
      and lead_radar
      and has_pass_speed_margin
      and env["d_hard_floor_m"] <= lead_d_rel <= env["d_fast_max_m"]
      and lead_ttc_s <= (float(prof["ttc_max_s"]) + 1e-3)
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
      and has_pass_speed_margin
      and env["d_hard_floor_m"] <= lead_d_rel <= env["d_slow_max_m"]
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

    want_fast = self._ot_fast_timer >= float(prof["fast_confirm_s"])
    want_slow = self._ot_slow_timer >= ot_cfg.slow_time_s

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
    if l_clear and ot_cfg.multi_radar_guard and isinstance(mr_l, dict):
      if bool(mr_l.get("close_blocking", False)):
        l_clear, l_reason = False, "좌측멀티근접"
      else:
        lf_d = float(mr_l.get("front_slow_dist_m", 0.0) or 0.0)
        lf_v = float(mr_l.get("front_slow_v_kph", 0.0) or 0.0)
        lf_flow = float(mr_l.get("flow_kph", 0.0) or 0.0)
        if 5.0 <= lf_d <= 85.0 and lf_v > 0.0 and lf_v < min(set_kph - 8.0, lead_v_kph + 6.0):
          l_clear, l_reason = False, "좌차로저속(헛추월방지)"
        elif 0.0 < lf_d < env["d_target_stop_margin_m"] and lf_v > 0.0 and lf_v < v_ego_kph - 12.0:
          l_clear, l_reason = False, "좌차로제동여유부족"
        elif lf_flow > 0.0 and int(mr_l.get("density", 0) or 0) >= 2 and lf_flow < lead_v_kph + 5.0:
          l_clear, l_reason = False, "좌차로정체(헛추월방지)"

    # Track continuous left-lane clear duration concurrently with overtake trigger timers (EV4 0.8s guard)
    if l_clear and (fast_cond or slow_cond or want_fast or want_slow or ot_latched):
      self._ot_left_clear_timer = min(10.0, self._ot_left_clear_timer + dt)
    else:
      self._ot_left_clear_timer = 0.0

    if not (ot_latched or want_fast or want_slow):
      self._ot_blocked_timer = 0.0
      self._update_gap_seek("none", 0.0, dt, t)
      if publish_shm:
        self.publish_status(dec, "idle" if mode > ATC_MODE_OFF else "off", t)
      return dec

    if l_clear and not ot_latched and (self._ot_left_clear_timer + 1e-6) < OVERTAKE_LEFT_CLEAR_CONFIRM_S:
      self._ot_blocked_timer = 0.0
      self._update_gap_seek("none", 0.0, dt, t)
      dec.gates_clear = False
      dec.blocked_reason = "좌측안전 확인중"
      dec.overtake_stage = "waiting_left"
      dec.hud_badge = "추월 대기 · 좌측안전 확인중"
      if publish_shm:
        self.publish_status(dec, "waiting", t)
      return dec

    l_pass_through = bool(isinstance(mr_l, dict) and mr_l.get("pass_through_ready", False))
    gs_mode, gs_kph = "none", 0.0
    if l_clear:
      self._ot_blocked_timer = 0.0
      self._update_gap_seek("none", 0.0, dt, t)
      if not ot_latched:
        self._ot_latch_action = "overtake_left"
        self._ot_latch_mode = "fast" if want_fast else "slow"
        self._ot_latch_until = t + OVERTAKE_LATCH_MAX_S
        if lead_present:
          self._ot_pending_target_d0_m = max(10.0, lead_d_rel)
          self._ot_pending_target_v_kph = max(20.0, lead_v_kph)
    else:
      self._ot_blocked_timer += dt
      # Active Gap-Seeking when blocked solely by side/rear traffic (never on law/solid/slow-left-lane)
      traffic_blk = l_reason in ("후측방 대기", "측방차량 대기", "후측방 고속접근", "후측방 근접", "후방접근 대기", "좌측멀티근접")
      if ot_cfg.gap_seek and traffic_blk:
        rl_far = bool(isinstance(rr_left, dict) and rr_left.get("far_approach", False))
        rl_close = float(rr_left.get("closing_ms", 0.0) or 0.0) if isinstance(rr_left, dict) else 0.0
        rl_d = float(rr_left.get("dist_m", 0.0) or 0.0) if isinstance(rr_left, dict) else 0.0
        fl_blk = bool(isinstance(fc_left, dict) and fc_left.get("blocking", False))
        ml_slow_d = float(mr_l.get("front_slow_dist_m", 0.0) or 0.0) if isinstance(mr_l, dict) else 0.0
        if (rl_far or rl_close >= 2.0 or fl_blk) and v_ego_kph >= 50.0:
          gs_mode, gs_kph = self._update_gap_seek("yield", -min(float(prof["gap_seek_yield_max_kph"]), 6.0), dt, t)
        elif (
          8.0 <= rl_d < 24.9
          and rl_close <= 2.0
          and float(prof["gap_seek_adv_max_kph"]) > 0.0
          and not cam_or_section
          and not rain_mode
          and (not lead_present or lead_d_rel >= env["d_safe_eff_m"] + 15.0)
          and (ml_slow_d <= 0.0 or ml_slow_d > 45.0)
        ):
          gs_mode, gs_kph = self._update_gap_seek("advance", min(float(prof["gap_seek_adv_max_kph"]), 5.0), dt, t)
        else:
          gs_mode, gs_kph = self._update_gap_seek("none", 0.0, dt, t)
      else:
        self._update_gap_seek("none", 0.0, dt, t)

      if ot_latched and self._ot_blocked_timer > 1.5:
        # Side became unsafe during pre-blink hold -> release latch safely
        self._ot_latch_action = "none"
        self._ot_latch_until = 0.0
      elif self._ot_blocked_timer >= OVERTAKE_BLOCKED_RESET_S:
        # Left lane stayed occupied too long -> reset timers cleanly
        self._ot_slow_timer = 0.0
        self._ot_fast_timer = 0.0
        self._ot_blocked_timer = 0.0
        self._update_gap_seek("none", 0.0, dt, t)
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
    dec.gap_seek_mode = gs_mode
    dec.gap_seek_offset_kph = gs_kph
    dec.pass_through_active = bool(l_clear and l_pass_through)
    if l_clear:
      ref_tv = self._ot_pending_target_v_kph if self._ot_pending_target_v_kph > 0.0 else (lead_v_kph if lead_present else 0.0)
      cl_boost, cl_accel = self._compute_passing_boost_and_accel(
        ot_cfg, prof, set_kph, ref_tv,
        rain_mode=rain_mode, cam_or_section=cam_or_section,
        lead_present=lead_present, lead_d_rel=lead_d_rel, curv_abs=curv_abs,
        stage="changing_left",
      )
      dec.overtake_boost_kph = cl_boost
      dec.overtake_accel_cap = cl_accel
      dec.blinker_req = "left"
      dec.blinker_req_id = self._next_blinker_id(dec.action, "left")
      if l_pass_through:
        dec.hud_badge = "통과 직후 진입"
      else:
        dec.hud_badge = "선제 추월 좌측" if is_fast_tag else "자동 추월 좌측"
    else:
      if gs_mode == "yield":
        dec.hud_badge = "갭 정렬 감속"
      elif gs_mode == "advance":
        dec.hud_badge = "갭 정렬 가속"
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
    dm_alert: bool = False,
    lane_est: Any = None,
    publish_shm: bool = True,
  ) -> AtcDecision:
    dec = self._update_impl(
      carstate,
      lateral_active,
      left_bsd_hold=left_bsd_hold,
      right_bsd_hold=right_bsd_hold,
      left_geom_ok=left_geom_ok,
      right_geom_ok=right_geom_ok,
      now=now,
      ev4_shm=ev4_shm,
      nda_shm=nda_shm,
      cits_shm=cits_shm,
      radar_state=radar_state,
      v_cruise_kph=v_cruise_kph,
      cruise_enabled=cruise_enabled,
      curvature=curvature,
      atc_mode=atc_mode,
      pre_lane_enabled=pre_lane_enabled,
      blinker_kick_enabled=blinker_kick_enabled,
      far_bsd_block=far_bsd_block,
      overtake_cfg=overtake_cfg,
      dm_alert=dm_alert,
      lane_est=lane_est,
      publish_shm=publish_shm,
    )
    return self._stamp_lane_est(dec)

  def _update_impl(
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
    dm_alert: bool = False,
    lane_est: Any = None,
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
    if lane_pos_valid:
      self._last_lane_est_meta = (
        cur_lane, lane_cnt, max(0, cur_lane - 1), max(0, lane_cnt - cur_lane),
        1.0, "navi", f"{cur_lane}/{lane_cnt}",
      )
    elif lane_est is not None and int(getattr(lane_est, "total_lanes", 0) or 0) >= 1:
      est_cur = int(getattr(lane_est, "current_lane", 0) or 0)
      est_tot = int(getattr(lane_est, "total_lanes", 0) or 0)
      est_l = int(getattr(lane_est, "lanes_left", 0) or 0)
      est_r = int(getattr(lane_est, "lanes_right", 0) or 0)
      est_conf = float(getattr(lane_est, "confidence", 0.0) or 0.0)
      est_src = str(getattr(lane_est, "source", "none") or "none")
      est_lbl = str(getattr(lane_est, "label", "") or (f"{est_cur}/{est_tot}" if est_cur > 0 else ""))
      self._last_lane_est_meta = (est_cur, est_tot, est_l, est_r, est_conf, est_src, est_lbl)
      # Feed high-confidence multi-sensor lane estimate into ATC & Auto-Overtake when OEM 0x1EA is 0xFF
      if est_conf >= 0.65 and est_tot >= 2 and 1 <= est_cur <= est_tot:
        cur_lane = est_cur
        lane_cnt = est_tot
        lane_pos_valid = True
    else:
      self._last_lane_est_meta = (0, 0, 0, 0, 0.0, "none", "")

    tbt_active, tbt_src, tbt_dir, dist_m, tbt_lbl, ctrl_access, tunnel_active, stub_dist_m, stub_exit_side = self._resolve_tbt(
      ev4_data, nda_data, v_ego, dt,
    )
    self._last_ctx = {
      "ev4_data": ev4_data if isinstance(ev4_data, dict) else {},
      "nda_data": nda_data if isinstance(nda_data, dict) else {},
      "cits_data": cits_data if isinstance(cits_data, dict) else {},
      "tbt_active": bool(tbt_active and tbt_dir != "straight"),
      "tbt_dir": str(tbt_dir or "none"),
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
    # Korean expressway multi-lane Hi-Pass / Smart-Tolling (3+ lanes, >= 80 kph limit or mainline expressway):
    # pass through smoothly at current cruise speed instead of dropping to 55 km/h (fixes 000000b2--23/24!).
    map_lane_cnt = int(adasis_dict.get("map_lane_count", 0) or 0)
    eff_toll_lanes = max(int(lane_cnt or 0), map_lane_cnt)
    adasis_speed_lim = int(adasis_dict.get("speed_limit_kph", 0) or 0)
    highway_multilane_hipass = bool(
      ctrl_access
      and eff_toll_lanes >= 3
      and (adasis_speed_lim <= 0 or adasis_speed_lim >= 80)
    )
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
        tbt_dir=tbt_dir,
        tbt_dist_m=dist_m,
        stub_dist_m=stub_dist_m,
        left_bsd_hold=left_bsd_hold,
        right_bsd_hold=right_bsd_hold,
        left_geom_ok=left_geom_ok,
        right_geom_ok=right_geom_ok,
        cits_shm=cits_data,
        dm_alert=dm_alert,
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
          target_speed_kph=0.0,
          hud_badge="다차로 하이패스 통과" if highway_multilane_hipass else "톨게이트 통과",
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
          tbt_dir="none",
          tbt_dist_m=0.0,
          stub_dist_m=stub_dist_m,
          left_bsd_hold=left_bsd_hold,
          right_bsd_hold=right_bsd_hold,
          left_geom_ok=left_geom_ok,
          right_geom_ok=right_geom_ok,
          cits_shm=cits_data,
          dm_alert=dm_alert,
          publish_shm=publish_shm,
        )
      self._active_blinker_key = None
      dec = AtcDecision(mode=mode, current_lane=cur_lane, lane_count=lane_cnt)
      if publish_shm:
        self.publish_status(dec, "idle", t)
      return dec

    if tbt_dir != self._last_tbt_dir or (self._last_tbt_dir != "none" and dist_m > self._last_tbt_dist_m + 150.0):
      self._tbt_epoch += 1
      self._fork_done_key = None
      self._atc_turn_done_key = None
      self._atc_turn_peak_steer_deg = 0.0
      self._atc_turn_yaw_accum_deg = 0.0
      self._atc_turn_stopped_s = 0.0
      self._atc_turn_rearm_on_go = False
      self._atc_turn_rearm_fired = False
      self._atc_turn_rearm_count = 0
      self._atc_turn_moving_after_rearm_s = 0.0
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

    # ── Special Branch B: Hi-Pass / Expressway Tollgate (visual awareness + overtake guard only; NO auto-decel) ──
    if tbt_dir == "toll" or (tbt_dir == "straight" and adasis_toll_active):
      if (tbt_dir == "toll" and dist_m <= ATC_TOLL_DECEL_MAX_DIST_M) or adasis_toll_active:
        dec.active = True
        dec.action = "toll"
        dec.desire_type = "none"
        dec.target_speed_kph = 0.0
        dec.hud_badge = "다차로 하이패스 통과" if highway_multilane_hipass else "톨게이트 통과"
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
          tbt_dir="none",
          tbt_dist_m=0.0,
          stub_dist_m=stub_dist_m,
          left_bsd_hold=left_bsd_hold,
          right_bsd_hold=right_bsd_hold,
          left_geom_ok=left_geom_ok,
          right_geom_ok=right_geom_ok,
          cits_shm=cits_data,
          dm_alert=dm_alert,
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
    # Honor EV4 native vNAVI 2500 m fork target lane (0x099/0x09A/0x094) when available (reuses ev4_data adasis_dict)
    fork_prep_lane = int(adasis_dict.get("fork_prep_lane", 0) or 0)
    fork_lane_hold = bool(adasis_dict.get("fork_lane_hold", False))
    if lane_pos_valid and is_fork and 1 <= fork_prep_lane <= lane_cnt:
      if side == "right":
        lanes_to_edge = max(0, fork_prep_lane - cur_lane)
      elif side == "left":
        lanes_to_edge = max(0, cur_lane - fork_prep_lane)
    already_edge = lane_pos_valid and ((lanes_to_edge == 0) or (is_fork and fork_lane_hold))

    # Priority-1 TMAP CarrotNavi v2 recommended-lane fusion with EV4 0x1EA real ego lane
    tmap_lane_used = False
    tmap_in_rec_lane = False
    tmap_lg = nda_data.get("lane_guidance") if isinstance(nda_data, dict) else None
    if lane_pos_valid and isinstance(tmap_lg, dict):
      tmap_lane_used, tmap_steps, tmap_in_rec_lane, tmap_tgt = resolve_tmap_lane_target(
        tmap_lg, cur_lane, lane_cnt, side,
      )
      if tmap_lane_used:
        lanes_to_edge = tmap_steps
        already_edge = tmap_in_rec_lane
        dec.tmap_target_lane = tmap_tgt
        raw_rec = tmap_lg.get("recommended_lanes") or tmap_lg.get("available_lanes") or ()
        dec.tmap_recommended_lanes = tuple(int(x) for x in raw_rec if 1 <= int(x) <= lane_cnt)

    side_style = l_style if side == "left" else r_style
    side_bsd = bool(getattr(carstate, "leftBlindspot" if side == "left" else "rightBlindspot", False))
    side_bsd_hold = left_bsd_hold if side == "left" else right_bsd_hold
    side_geom_ok = left_geom_ok if side == "left" else right_geom_ok
    side_kr = "좌측" if side == "left" else "우측"

    # ── Branch 1: Highway / Expressway (IC / JC / Fork) ──
    if ctrl_access or is_fork:
      fork_trigger_m = max(ATC_FORK_MIN_TRIGGER_M, min(ATC_FORK_MAX_TRIGGER_M, v_ego * ATC_FORK_TRIGGER_TIME_S))
      if lane_pos_valid and lanes_to_edge > 0:
        max_hwy_cap = ATC_HIGHWAY_PRE_LANE_MAX_M if (fork_prep_lane > 0 or lanes_to_edge >= 3) else ATC_HIGHWAY_PRE_LANE_FAR_M
        pre_max_m = compute_atc_prep_start_dist_m(
          v_ego,
          lanes_to_edge,
          is_freeway=True,
          max_dist_m=max_hwy_cap,
        )
      elif lane_pos_valid:
        pre_max_m = min(1600.0, max(800.0, v_ego * 48.0))
      else:
        pre_max_m = ATC_HIGHWAY_PRE_LANE_UNKNOWN_M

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
        dec.hud_badge = (
          f"ATC 추천차로({cur_lane}차로) 유지"
          if (tmap_lane_used and tmap_in_rec_lane)
          else f"ATC {side_kr} 끝차로 대기"
        )

    # ── Branch 2: Urban / Arterial Intersection (only when atcMode == FULL or GUIDE_ONLY) ──
    elif mode in (ATC_MODE_GUIDE_ONLY, ATC_MODE_FULL):
      turn_exec_dist = max(45.0, min(75.0, v_ego * 4.5))
      turn_blink_dist = max(turn_exec_dist, min(100.0, v_ego * 7.0))
      steer_raw = float(getattr(carstate, "steeringAngleDeg", 0.0) or 0.0)
      steer_abs = abs(steer_raw)

      if 0.0 <= dist_m <= turn_blink_dist and tbt_dir in ("left", "right"):
        if self._atc_turn_done_key == maneuver_key:
          dec.hud_badge = f"ATC {side_kr} 회전완료"
          if publish_shm:
            self.publish_status(dec, "done", t)
          return dec
        signed_steer = steer_raw if side == "left" else -steer_raw
        if dist_m <= turn_exec_dist:
          self._atc_turn_peak_steer_deg = max(self._atc_turn_peak_steer_deg, signed_steer)
        # Track signed cumulative yaw inside the intersection zone (left=+yaw_rate, curvature left=-)
        if v_ego > 0.3 and dt > 0.0 and dist_m <= min(turn_exec_dist, 30.0):
          yaw_rate = float(getattr(carstate, "yawRate", 0.0) or 0.0)
          if not math.isfinite(yaw_rate) or abs(yaw_rate) < 1e-4:
            yaw_rate = -float(v_ego) * float(curvature or 0.0)
          if math.isfinite(yaw_rate):
            signed_yr = yaw_rate if side == "left" else -yaw_rate
            dyaw = math.degrees(signed_yr * dt)
            if abs(dyaw) <= 30.0:
              self._atc_turn_yaw_accum_deg = max(0.0, getattr(self, "_atc_turn_yaw_accum_deg", 0.0) + dyaw)
        yaw_done = (
          dist_m <= 25.0
          and getattr(self, "_atc_turn_yaw_accum_deg", 0.0) >= 20.0
          and self._atc_turn_peak_steer_deg >= 30.0
          and abs(signed_steer) < 20.0
        )
        peak_done = (
          dist_m <= 15.0
          and self._atc_turn_peak_steer_deg >= 60.0
          and signed_steer <= max(25.0, self._atc_turn_peak_steer_deg - 40.0)
          and signed_steer < 45.0
        )
        if peak_done or yaw_done:
          self._atc_turn_done_key = maneuver_key
          self._atc_turn_peak_steer_deg = 0.0
          self._atc_turn_yaw_accum_deg = 0.0
          self._atc_turn_stopped_s = 0.0
          self._atc_turn_rearm_on_go = False
          self._atc_turn_rearm_fired = False
          self._atc_turn_rearm_count = 0
          self._atc_turn_moving_after_rearm_s = 0.0
          try:
            from openpilot.selfdrive.controls.neokii.ev4_feature_diag import log_feature_event
            log_feature_event("navi", "atc_turn_complete", reason="yaw_steer" if yaw_done else "peak_unwind", side=side, dist_m=round(dist_m, 1))
          except Exception:
            pass
          dec.hud_badge = f"ATC {side_kr} 회전완료"
          if publish_shm:
            self.publish_status(dec, "done", t)
          return dec

        dec.active = True
        dec.action = f"turn_{side}"
        dec.desire_type = "turn"
        dec.should_execute = (mode == ATC_MODE_FULL) and (dist_m <= turn_exec_dist)
        dec.pre_blink_sec = 0.0

        try:
          spas_max_kph = max(0.0, float(ntune_common_get("ev4SpasSteerMaxKph")))
        except Exception:
          spas_max_kph = 0.0
        eff_turn_max_steer = (
          ATC_CITY_TURN_SPAS_MAX_STEER_DEG
          if (spas_max_kph > 0.0 and (v_ego * CV.MS_TO_KPH) <= (spas_max_kph + 1.5))
          else ATC_CITY_TURN_MAX_STEER_DEG
        )
        if mode == ATC_MODE_FULL and dist_m <= ATC_CITY_TURN_DECEL_MAX_DIST_M:
          env_kph = _compute_approach_speed_kph(dist_m, ATC_CITY_TURN_TARGET_KPH, decel_ms2=1.15, buffer_m=10.0)
          if env_kph < 70.0:
            dec.target_speed_kph = env_kph

        if not vehicle_ready:
          dec.blocked_reason = "조향 비활성"
        elif v_ego > ATC_CITY_TURN_MAX_SPEED_MS:
          dec.blocked_reason = "고속 회전제한"
        elif steer_abs > eff_turn_max_steer:
          dec.blocked_reason = "조향각 한계"
        elif steering_pressed:
          dec.blocked_reason = "운전자 조향"
        elif tunnel_active:
          dec.blocked_reason = "터널 대기"
        else:
          dec.gates_clear = True
        if self._atc_turn_rearm_fired:
          if v_ego >= 1.0:
            self._atc_turn_moving_after_rearm_s = getattr(self, "_atc_turn_moving_after_rearm_s", 0.0) + dt
            if self._atc_turn_moving_after_rearm_s >= 2.0:
              # Allow a second blinker re-arm if vehicle stops again in a long intersection queue
              self._atc_turn_rearm_fired = False
              self._atc_turn_rearm_on_go = False
              self._atc_turn_stopped_s = 0.0
              self._atc_turn_moving_after_rearm_s = 0.0
          else:
            self._atc_turn_moving_after_rearm_s = 0.0
        if v_ego < 0.3 and not self._atc_turn_rearm_fired:
          self._atc_turn_stopped_s = min(60.0, self._atc_turn_stopped_s + dt)
          if self._atc_turn_stopped_s >= 2.0:
            self._atc_turn_rearm_on_go = True
        if mode == ATC_MODE_FULL and vehicle_ready and not steering_pressed and not tunnel_active and v_ego <= ATC_CITY_TURN_MAX_SPEED_MS:
          dec.blinker_req = side
          if self._atc_turn_rearm_on_go and not self._atc_turn_rearm_fired and v_ego >= 0.5:
            self._atc_turn_rearm_fired = True
            self._atc_turn_rearm_count = getattr(self, "_atc_turn_rearm_count", 0) + 1
            self._atc_turn_moving_after_rearm_s = 0.0
          rearm_cnt = getattr(self, "_atc_turn_rearm_count", 0)
          blink_action = f"{dec.action}_go{rearm_cnt}" if rearm_cnt > 0 else dec.action
          dec.blinker_req_id = self._next_blinker_id(blink_action, side)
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

      elif already_edge and tmap_lane_used and tmap_in_rec_lane and dist_m <= ATC_CITY_PRE_LANE_MAX_M:
        dec.hud_badge = f"ATC 추천차로({cur_lane}차로) 유지"

    tbt_ot_suppress_m = self._overtake_tbt_suppress_dist(v_ego, lane_pos_valid, cur_lane, lane_cnt, tbt_dir)
    if dec.active:
      # Navigation ATC maneuver takes strict priority over Auto Overtake
      self._reset_overtake_timers(clear_return=True)
    elif ot_cfg.enabled and dist_m > tbt_ot_suppress_m:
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
        tbt_dir=tbt_dir,
        tbt_dist_m=dist_m,
        stub_dist_m=stub_dist_m,
        left_bsd_hold=left_bsd_hold,
        right_bsd_hold=right_bsd_hold,
        left_geom_ok=left_geom_ok,
        right_geom_ok=right_geom_ok,
        cits_shm=cits_data,
        dm_alert=dm_alert,
        publish_shm=publish_shm,
      )
    elif dist_m <= tbt_ot_suppress_m:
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
    self._stamp_lane_est(dec)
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
      dec.lane_est_left,
      dec.lane_est_right,
      int(round(dec.lane_est_conf * 20.0)),
      dec.lane_est_source,
      dec.tmap_target_lane,
      dec.tmap_recommended_lanes,
      int(round(dec.target_speed_kph)),
      dec.blocked_reason,
      dec.hud_badge,
      dec.overtake_stage,
      int(round(dec.overtake_boost_kph)),
      dec.abort_guard_dir,
      dec.manual_blocked_reason,
      dec.queued_dir,
      dec.gap_seek_mode,
      int(round(dec.gap_seek_offset_kph * 2.0)),
      int(round(dec.overtake_accel_cap * 100.0)),
      dec.manual_return_alert,
      dec.return_retry_count,
      dec.odd_degraded_reason,
      dec.pass_through_active,
      int(round(dec.shyness_offset_m * 100.0)),
      dec.profile,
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
      "lane_est_left": dec.lane_est_left,
      "lane_est_right": dec.lane_est_right,
      "lane_est_conf": round(dec.lane_est_conf, 2),
      "lane_est_source": dec.lane_est_source,
      "lane_est_label": dec.lane_est_label,
      "target_lane": int(dec.tmap_target_lane),
      "tmap_recommended_lanes": list(dec.tmap_recommended_lanes),
      "target_speed_kph": round(dec.target_speed_kph, 1),
      "blocked_reason": dec.blocked_reason,
      "hud_badge": dec.hud_badge,
      "overtake_stage": dec.overtake_stage,
      "overtake_boost_kph": round(dec.overtake_boost_kph, 1),
      "abort_guard_dir": dec.abort_guard_dir,
      "manual_blocked_reason": dec.manual_blocked_reason,
      "queued_dir": dec.queued_dir,
      "gap_seek_offset_kph": round(dec.gap_seek_offset_kph, 1),
      "gap_seek_mode": dec.gap_seek_mode,
      "overtake_accel_cap": round(dec.overtake_accel_cap, 2),
      "manual_return_alert": bool(dec.manual_return_alert),
      "return_retry_count": int(dec.return_retry_count),
      "return_retry_max": int(dec.return_retry_max),
      "odd_degraded_reason": dec.odd_degraded_reason,
      "pass_through_active": bool(dec.pass_through_active),
      "shyness_offset_m": round(dec.shyness_offset_m, 3),
      "profile": int(dec.profile),
    })
