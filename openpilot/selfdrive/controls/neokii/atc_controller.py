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

ATC_SOLID_HOLD_S = 1.0
ATC_DASHED_CONFIRM_S = 0.20
ATC_PRE_BLINK_PRE_LANE_S = 1.2
ATC_PRE_BLINK_FORK_S = 0.8
ATC_PRE_BLINK_MAX_WAIT_S = 4.5
ATC_INTER_LANE_COOLDOWN_S = 3.5
ATC_CANCEL_SUPPRESS_S = 15.0
ATC_EARLIER_EXIT_GAP_M = 120.0
ATC_EARLIER_EXIT_NEAR_M = 350.0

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

  def reset_session(self) -> None:
    self._active_blinker_key = None

  def notify_lane_change_completed(self, action: str, now: float) -> None:
    self._cooldown_until = float(now) + ATC_INTER_LANE_COOLDOWN_S
    if action in ("fork_left", "fork_right"):
      self._fork_done_key = (self._last_tbt_dir, str(self._tbt_epoch))

  def notify_driver_cancel(self, now: float) -> None:
    if self._last_tbt_dir != "none":
      self._suppressed_key = (self._last_tbt_dir, str(self._tbt_epoch))
      self._suppressed_until = float(now) + ATC_CANCEL_SUPPRESS_S
    self._active_blinker_key = None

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
    adasis_ctrl = (link_class in (1, 2, 3)) or (road_class in (1, 2))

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
          return True, src, tdir, dist_m, lbl, ctrl, tunnel_active, stub_dist_m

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
          return True, src, tdir, dist_m, lbl, ctrl, tunnel_active, stub_dist_m

    return False, "", "none", 0.0, "", adasis_ctrl, tunnel_active, stub_dist_m

  def _update_lane_cam_timers(self, lane_cam: dict[str, Any], now: float, dt: float) -> tuple[bool, str, str, int, int, bool]:
    avail = bool(lane_cam.get("available", False))
    left_style = str(lane_cam.get("left_style") or "none")
    right_style = str(lane_cam.get("right_style") or "none")
    left_solid = bool(lane_cam.get("left_solid", False))
    right_solid = bool(lane_cam.get("right_solid", False))

    if left_solid:
      self._solid_last_seen["left"] = now
      self._dashed_sustain_s["left"] = 0.0
    elif left_style == "dashed":
      self._dashed_sustain_s["left"] = min(5.0, self._dashed_sustain_s["left"] + dt)
    else:
      self._dashed_sustain_s["left"] = 0.0

    if right_solid:
      self._solid_last_seen["right"] = now
      self._dashed_sustain_s["right"] = 0.0
    elif right_style == "dashed":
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
  ) -> tuple[bool, str]:
    if tunnel_active:
      return False, "터널 대기"
    if bsd_active or bsd_hold_active:
      return False, "후측방 대기"

    fc_key = "front_left" if side == "left" else "front_right"
    fc = rear_radar.get(fc_key) if isinstance(rear_radar, dict) else None
    if isinstance(fc, dict) and bool(fc.get("blocking", False)):
      return False, "측방차량 대기"

    if far_bsd_block and isinstance(rear_radar, dict):
      sd = rear_radar.get(side)
      if isinstance(sd, dict) and bool(sd.get("far_approach", False)):
        return False, "후방접근 대기"

    if (now - self._solid_last_seen[side]) < ATC_SOLID_HOLD_S:
      return False, "실선 대기"

    if is_pre_lane and lane_cam_avail:
      if side_style != "dashed" or self._dashed_sustain_s[side] < ATC_DASHED_CONFIRM_S:
        return False, "점선 확인중"

    if not geom_available:
      return False, "차로 공간 대기"

    return True, ""

  def _next_blinker_id(self, action: str, side: str) -> int:
    key = (action, side, self._tbt_epoch)
    if key != self._active_blinker_key:
      self._active_blinker_key = key
      self._blinker_req_id += 1
    return self._blinker_req_id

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
    atc_mode: int | None = None,
    pre_lane_enabled: bool | None = None,
    blinker_kick_enabled: bool | None = None,
    far_bsd_block: bool | None = None,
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
    if mode == ATC_MODE_OFF:
      dec = AtcDecision(mode=ATC_MODE_OFF)
      self._active_blinker_key = None
      if publish_shm:
        self.publish_status(dec, "off", t)
      return dec

    ev4_data = ev4_shm if ev4_shm is not None else read_ev4_adas_navi_shm(max_age_s=2.5)
    nda_data = nda_shm if nda_shm is not None else read_navi_nda_status_shm(max_age_s=4.5)

    lane_cam = ev4_data.get("lane_cam") if isinstance(ev4_data, dict) and isinstance(ev4_data.get("lane_cam"), dict) else {}
    rear_radar = ev4_data.get("rear_radar") if isinstance(ev4_data, dict) and isinstance(ev4_data.get("rear_radar"), dict) else {}
    lc_avail, l_style, r_style, cur_lane, lane_cnt, lane_pos_valid = self._update_lane_cam_timers(lane_cam, t, dt)

    tbt_active, tbt_src, tbt_dir, dist_m, tbt_lbl, ctrl_access, tunnel_active, stub_dist_m = self._resolve_tbt(
      ev4_data, nda_data, v_ego, dt,
    )

    # Detect new TBT maneuver (direction changed or distance jumped forward by >150 m)
    adasis_dict = ev4_data.get("adasis") if isinstance(ev4_data, dict) and isinstance(ev4_data.get("adasis"), dict) else {}
    adasis_toll_active = bool(adasis_dict.get("toll_active", False))
    stock_tbt_dict = ev4_data.get("tbt") if isinstance(ev4_data, dict) and isinstance(ev4_data.get("tbt"), dict) else {}
    roundabout_exiting = bool(stock_tbt_dict.get("roundabout_exiting", False))

    if not tbt_active:
      self._last_tbt_dir = "none"
      self._last_tbt_dist_m = 0.0
      self._active_blinker_key = None
      if adasis_toll_active:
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
        rb_clock = parse_roundabout_clock(tbt_dir, tbt_label)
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

      # Earlier-exit guard: avoid entering outermost exit lane before an earlier unrelated exit stub
      earlier_exit = (
        stub_dist_m > 0.0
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
          )
        dec.hud_badge = f"ATC {side_kr} 차로이동" if dec.gates_clear else f"ATC {dec.blocked_reason or '이동 대기'}"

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
    })
