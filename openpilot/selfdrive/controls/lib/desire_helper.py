import math
import time

from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.ntune import ntune_common_enabled, ntune_common_get

try:
  from openpilot.selfdrive.controls.neokii.ev4_adas_navi import read_ev4_adas_navi_shm
except Exception:
  def read_ev4_adas_navi_shm(*_args, **_kwargs):
    return None

try:
  from opendbc.car.hyundai.spas import read_ev4_blinker_driver_shm
except Exception:
  def read_ev4_blinker_driver_shm(*_args, **_kwargs):
    return None

try:
  from openpilot.selfdrive.controls.neokii.atc_controller import (
    ATC_PRE_BLINK_MAX_WAIT_S,
    MANUAL_LC_MAX_CURVATURE,
    AtcDecision,
    Ev4AtcController,
    classify_blinker_inputs,
  )
except Exception:
  ATC_PRE_BLINK_MAX_WAIT_S = 4.5
  MANUAL_LC_MAX_CURVATURE = 0.0032
  AtcDecision = None
  Ev4AtcController = None
  classify_blinker_inputs = None

try:
  from openpilot.selfdrive.controls.neokii.fsd_telemetry import log_fsd_lc_event
except Exception:
  def log_fsd_lc_event(*_args, **_kwargs):
    return False

try:
  from openpilot.selfdrive.controls.neokii.lane_estimator import (
    DEFAULT_LANE_W,
    HybridLaneEstimator,
    LanePositionEstimate,
    extract_model_lane_geometry,
    extract_radar_max_lat,
  )
except Exception:
  DEFAULT_LANE_W = 3.45
  HybridLaneEstimator = None
  LanePositionEstimate = None
  extract_model_lane_geometry = None
  extract_radar_max_lat = None

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection

# Carrot-aligned thresholds for blinker auto lane change
LANE_CHANGE_SPEED_MIN = 25.0 * CV.KPH_TO_MS
LANE_CHANGE_TIME_MAX = 10.0
LANE_CHANGE_START_TIME = 0.5
BSD_HOLD_SEC = 1.0
PASS_THROUGH_BSD_HOLD_SEC = 0.35
BSD_ABORT_WINDOW_SEC = 0.5
DYNAMIC_ABORT_MAX_TIME_S = 1.8
DYNAMIC_ABORT_MIN_LINE_Y_M = 1.05
POST_CROSS_FINISH_MIN_TIME_S = 1.2
POST_CROSS_FINISH_SETTLE_S = 0.45
POST_CROSS_FINISH_MAX_LC_PROB = 0.35
POST_CROSS_FINISH_FORCE_S = 1.0
NEXT_LC_MANUAL_TORQUE_SETTLE_S = 0.4
LOCAL_KICK_ECHO_TAIL_S = 2.8
OPP_TORQUE_INSTANT_ABS = 350.0
OPP_TORQUE_DEBOUNCE_S = 0.15
ABORT_GUARD_MIN_S = 0.6
ABORT_GUARD_MAX_S = 3.0
ABORT_GUARD_REPULSE_S = 0.8
MANUAL_ONE_TOUCH_HOLD_MAX_S = 4.0
MANUAL_LOW_SPEED_TURN_MAX_MS = 25.0 * CV.KPH_TO_MS
MANUAL_TURN_CONTEXT_MAX_MS = 35.0 * CV.KPH_TO_MS
MANUAL_LOW_SPEED_TURN_MIN_MS = 0.8
MANUAL_LOW_SPEED_TURN_MAX_STEER_DEG = 175.0
MANUAL_LOW_SPEED_TURN_SPAS_MAX_STEER_DEG = 430.0
MANUAL_TURN_TARGET_KPH = 21.0
MANUAL_TURN_PEAK_COMMIT_DEG = 65.0
MANUAL_TURN_UNWIND_DROP_DEG = 45.0
MANUAL_TURN_UNWIND_DONE_DEG = 55.0
MANUAL_TURN_OPP_TORQUE_DEBOUNCE_S = 0.25
MANUAL_TURN_OPP_TORQUE_INSTANT_ABS = 650.0
AUTO_LANE_MIN_EDGE_DIST_M = 2.2
AUTO_LANE_MIN_EDGE_DIST_FAR_M = 2.2
AUTO_LANE_OPENING_NEAR_M = 1.6
AUTO_LANE_OPENING_FAR_M = 2.5
AUTO_LANE_OUTER_PROB_MIN = 0.35


class LaneCrossingDetector:
  """Tracks physical lane-line crossing during laneChangeStarting using modelV2.laneLines[1/2].y[0]."""

  NEAR_LINE_M = 1.0
  JUMP_DIST_M = 1.5

  def __init__(self) -> None:
    self.crossed: bool = False
    self.near_line: bool = False
    self.prev_y: float | None = None
    self.last_y: float | None = None

  def reset(self) -> None:
    self.crossed = False
    self.near_line = False
    self.prev_y = None
    self.last_y = None

  def update(self, modeldata, direction) -> tuple[bool, float | None]:
    if modeldata is None or direction not in (LaneChangeDirection.left, LaneChangeDirection.right):
      return self.crossed, None
    lane_lines = getattr(modeldata, "laneLines", None)
    if not lane_lines or len(lane_lines) < 3:
      return self.crossed, None
    line = lane_lines[1] if direction == LaneChangeDirection.left else lane_lines[2]
    ys = getattr(line, "y", None)
    if ys is None or len(ys) < 1:
      return self.crossed, None
    raw_y = float(ys[0])
    if not math.isfinite(raw_y):
      return self.crossed, None
    # Positive distance to the target-side lane boundary ahead of our centerline
    y_side = -raw_y if direction == LaneChangeDirection.left else raw_y
    if self.prev_y is not None:
      if abs(y_side - self.prev_y) >= self.JUMP_DIST_M or (self.near_line and y_side <= 0.15):
        self.crossed = True
    if 0.0 <= y_side <= self.NEAR_LINE_M:
      self.near_line = True
    self.prev_y = y_side
    self.last_y = y_side
    return self.crossed, y_side


def _safe_ntune_enabled(key: str, default: bool = False) -> bool:
  try:
    return bool(ntune_common_enabled(key))
  except Exception:
    return default

# Precomputed linear interpolation indices/weights for ModelConstants.T_IDXS (IDX_N=33, t_i = 10*(i/32)^2)
_MODEL_IDX_N = 33
_T1_IDX = 10
_T1_WEIGHT = (1.0 - 10.0 * (10 / 32.0) ** 2) / (10.0 * (11 / 32.0) ** 2 - 10.0 * (10 / 32.0) ** 2)
_T2_IDX = 14
_T2_WEIGHT = (2.0 - 10.0 * (14 / 32.0) ** 2) / (10.0 * (15 / 32.0) ** 2 - 10.0 * (14 / 32.0) ** 2)


def _interp_at_t1(seq) -> float:
  y0 = float(seq[_T1_IDX])
  y1 = float(seq[_T1_IDX + 1])
  return y0 + (y1 - y0) * _T1_WEIGHT


def _interp_at_t2(seq) -> float:
  y0 = float(seq[_T2_IDX])
  y1 = float(seq[_T2_IDX + 1])
  return y0 + (y1 - y0) * _T2_WEIGHT


class DesireHelper:
  def __init__(self, enable_atc: bool = False):
    self.lane_change_state = LaneChangeState.off
    self.lane_change_direction = LaneChangeDirection.none
    self.lane_change_timer = 0.0
    self.lane_change_ll_prob = 1.0
    self.lane_change_delay_timer = 0.0
    self.prev_one_blinker = False
    self.prev_blinker_direction = LaneChangeDirection.none
    self.blinker_ignore = False
    self.next_lane_change = False
    self.left_bsd_hold = 0
    self.right_bsd_hold = 0
    self.prev_steering_pressed = False
    self.steering_pressed = False
    self.desire = log.Desire.none
    # EV4 TBT ATC & self-blinker echo isolation state
    self.enable_atc = bool(enable_atc and Ev4AtcController is not None)
    self.atc = Ev4AtcController() if self.enable_atc else None
    self.atc_active_lc = False
    self.atc_action = "none"
    self.atc_pre_blink_target = 0.0
    self.atc_pre_blink_wait = 0.0
    self.atc_blinker_req_id = 0
    self.atc_turn_dir = LaneChangeDirection.none
    self.last_atc_decision = AtcDecision() if AtcDecision is not None else None
    self._local_kick_dir = "none"
    self._local_kick_until = 0.0
    # Lane crossing, zombie E2E abort guard, opposite-torque debounce, 2-lane queueing,
    # one-touch blinker wait hold & low-speed manual intersection turn
    self.lane_crossing = LaneCrossingDetector()
    self._post_cross_timer: float = 0.0
    self.abort_guard_dir: str = "none"
    self.abort_guard_timer: float = 0.0
    self._abort_pulse_desire = log.Desire.none
    self._abort_repulsed: bool = False
    self._opp_torque_timer: float = 0.0
    self.manual_blocked_reason: str = ""
    self.queued_dir = LaneChangeDirection.none
    self._prev_stalk_dir: str = "none"
    self._manual_hold_armed: bool = False
    self._manual_hold_active: bool = False
    self._manual_hold_start_t: float = 0.0
    self._manual_hold_dir: str = "none"
    self._manual_hold_req_id: int = 9000
    self.manual_turn_dir = LaneChangeDirection.none
    self._manual_turn_latched_dir = LaneChangeDirection.none
    self._manual_turn_peak_steer_deg: float = 0.0
    self._manual_turn_done_dir = LaneChangeDirection.none
    self._manual_turn_opp_timer: float = 0.0
    self._blinker_ignore_low_speed: bool = False
    self.lane_estimator = HybridLaneEstimator() if HybridLaneEstimator is not None else None
    self.last_lane_estimate = LanePositionEstimate() if LanePositionEstimate is not None else None
    self._last_lane_w: float = DEFAULT_LANE_W

  @staticmethod
  def get_lane_change_direction(CS):
    return LaneChangeDirection.left if CS.leftBlinker else LaneChangeDirection.right

  @staticmethod
  def _side_geom_available(modeldata, direction) -> bool:
    """Check whether road edge / outer lane geometry has room for an automatic lane change.

    Returns True when modeldata is omitted (legacy 3-arg callers/tests) or when an
    adjacent lane / open road edge exists on the target side. Blocks automatic steering
    into a median, guardrail, or curb right next to the current lane.
    """
    if modeldata is None or direction not in (LaneChangeDirection.left, LaneChangeDirection.right):
      return True

    lane_lines = getattr(modeldata, 'laneLines', None)
    road_edges = getattr(modeldata, 'roadEdges', None)
    lane_probs = getattr(modeldata, 'laneLineProbs', None)
    if not lane_lines or len(lane_lines) < 4 or not road_edges or len(road_edges) < 2:
      return True

    if direction == LaneChangeDirection.left:
      outer_lane, cur_lane, road_edge = lane_lines[0], lane_lines[1], road_edges[0]
      outer_prob = float(lane_probs[0]) if lane_probs and len(lane_probs) >= 4 else 0.0
      sign = -1.0  # left is negative y in openpilot coordinates
    else:
      outer_lane, cur_lane, road_edge = lane_lines[3], lane_lines[2], road_edges[1]
      outer_prob = float(lane_probs[3]) if lane_probs and len(lane_probs) >= 4 else 0.0
      sign = 1.0   # right is positive y in openpilot coordinates

    cur_y = getattr(cur_lane, 'y', None)
    outer_y = getattr(outer_lane, 'y', None)
    edge_y = getattr(road_edge, 'y', None)
    if cur_y is None or outer_y is None or edge_y is None:
      return True
    if len(cur_y) != _MODEL_IDX_N or len(outer_y) != _MODEL_IDX_N or len(edge_y) != _MODEL_IDX_N:
      return True

    cur_y_near = _interp_at_t1(cur_y)
    cur_y_far = _interp_at_t2(cur_y)
    outer_y_near = _interp_at_t1(outer_y)
    edge_y_near = _interp_at_t1(edge_y)
    edge_y_far = _interp_at_t2(edge_y)
    if not all(math.isfinite(v) for v in (cur_y_near, cur_y_far, outer_y_near, edge_y_near, edge_y_far, outer_prob)):
      return False

    # Signed clearance in the requested direction (cur_y_far vs edge_y_far stays accurate on curves)
    dist_edge_near = sign * (edge_y_near - cur_y_near)
    dist_edge_far = sign * (edge_y_far - cur_y_far)
    dist_outer_lane = sign * (outer_y_near - cur_y_near)
    lane_width = min(dist_outer_lane, dist_edge_near)

    lane_ok = (outer_prob >= AUTO_LANE_OUTER_PROB_MIN) and (lane_width >= AUTO_LANE_MIN_EDGE_DIST_M)
    edge_ok = (dist_edge_near >= AUTO_LANE_MIN_EDGE_DIST_M) and (dist_edge_far >= AUTO_LANE_MIN_EDGE_DIST_FAR_M)
    opening_lane_ok = (dist_edge_near >= AUTO_LANE_OPENING_NEAR_M) and (dist_edge_far >= AUTO_LANE_OPENING_FAR_M)
    return bool(lane_ok or edge_ok or opening_lane_ok)

  def _get_ev4_data(self, ev4_shm=None):
    if isinstance(ev4_shm, dict):
      return ev4_shm
    if self.atc is not None:
      ctx_ev4 = self.atc._last_ctx.get("ev4_data")
      if isinstance(ctx_ev4, dict) and ctx_ev4:
        return ctx_ev4
    return read_ev4_adas_navi_shm(max_age_s=1.5)

  def _extract_dynamic_side_threat(
    self,
    direction,
    ev4_shm=None,
    *,
    unforgiving_rear: bool = False,
    mid_lc: bool = False,
  ) -> bool:
    """Immediate side collision threat on target side (front corner, close multi-radar, fast closing rear).

    When mid_lc=True (vehicle is already steering/crossing in laneChangeStarting):
    - Never abort on mutual_merge (ego's own lane-change yaw creates false inward velocity on 2-lane-over cars).
    - Narrow close_blocking & front_corner to genuine side-by-side collision distances (<=6.5m / <=5.5m & lat<=2.6m)
      so adjacent cars 8-16m ahead never trigger violent mid-crossing keepLeft/keepRight aborts.
    """
    if direction not in (LaneChangeDirection.left, LaneChangeDirection.right):
      return False
    shm = self._get_ev4_data(ev4_shm)
    if not isinstance(shm, dict):
      return False
    side = "left" if direction == LaneChangeDirection.left else "right"
    rr = shm.get("rear_radar")
    if isinstance(rr, dict):
      fc = rr.get("front_left" if side == "left" else "front_right")
      if isinstance(fc, dict) and bool(fc.get("blocking", False)):
        if not mid_lc:
          return True
        fc_d = float(fc.get("dist_m", 0.0) or 0.0)
        fc_lat = float(fc.get("lat_m", 0.0) or 0.0)
        if fc_lat <= 0.0 or (fc_d <= 5.5 and fc_lat <= 2.6):
          return True
      sd = rr.get(side)
      if isinstance(sd, dict):
        if bool(sd.get("oem_bsd", False)):
          return True
        rr_d = float(sd.get("dist_m", 0.0) or 0.0)
        rr_close = float(sd.get("closing_ms", 0.0) or 0.0)
        rr_ttc = float(sd.get("rear_ttc_s", 99.0) or 99.0)
        if unforgiving_rear:
          if (0.1 <= rr_d < 24.9) or bool(sd.get("far_approach", False)):
            return True
        elif mid_lc:
          if 0.1 <= rr_d < 20.0 and (rr_close >= 3.0 or rr_ttc < 2.5):
            return True
        elif 0.1 <= rr_d < 24.9 and (rr_close >= 2.5 or rr_ttc < 3.0):
          return True
    mr = shm.get("multi_radar")
    if isinstance(mr, dict):
      ms = mr.get(f"{side}_lane")
      if isinstance(ms, dict):
        if not mid_lc and bool(ms.get("mutual_merge", False)):
          return True
        if bool(ms.get("close_blocking", False)):
          if not mid_lc:
            return True
          mr_d = float(ms.get("front_closest_d_m", 0.0) or 0.0)
          if mr_d <= 0.0 or (0.1 <= mr_d <= 6.5):
            return True
    return False

  def _ev4_auto_lc_blocked(self, direction, ev4_shm=None) -> bool:
    """Fallback manual auto-LC blocker when AtcController is disabled (legacy callers/tests)."""
    if direction not in (LaneChangeDirection.left, LaneChangeDirection.right):
      return False
    shm = self._get_ev4_data(ev4_shm)
    if not isinstance(shm, dict):
      return False
    is_left = direction == LaneChangeDirection.left
    # Hard collision sensors ALWAYS block regardless of ev4SolidLineBlock toggle
    if self._extract_dynamic_side_threat(direction, shm):
      return True
    lane_cam = shm.get("lane_cam")
    if isinstance(lane_cam, dict) and lane_cam.get("available"):
      if _safe_ntune_enabled("ev4BusLaneBlock", default=True):
        if bool(lane_cam.get("left_blue" if is_left else "right_blue", False)):
          return True
      if _safe_ntune_enabled("ev4SolidLineBlock", default=False):
        if bool(lane_cam.get("left_solid" if is_left else "right_solid", False)):
          return True
        if bool(lane_cam.get("left_undecided" if is_left else "right_undecided", False)):
          return True
    return False

  def _trigger_abort_guard(self, aborted_dir) -> None:
    """Emit counter-keep desire pulse & arm Layer-2 curvature guard to defeat zombie E2E lane changes."""
    if aborted_dir == LaneChangeDirection.left:
      self.abort_guard_dir = "left"
      self._abort_pulse_desire = log.Desire.keepRight
    elif aborted_dir == LaneChangeDirection.right:
      self.abort_guard_dir = "right"
      self._abort_pulse_desire = log.Desire.keepLeft
    else:
      return
    self.abort_guard_timer = 0.0
    self._abort_repulsed = False

  def _clear_abort_guard(self) -> None:
    self.abort_guard_dir = "none"
    self.abort_guard_timer = 0.0
    self._abort_pulse_desire = log.Desire.none
    self._abort_repulsed = False

  def _stop_manual_hold(self, now: float | None = None, *, mask_tail: bool = False) -> None:
    if self._manual_hold_active and mask_tail and now is not None:
      self._local_kick_dir = self._manual_hold_dir if self._manual_hold_dir in ("left", "right") else "none"
      self._local_kick_until = max(self._local_kick_until, float(now) + LOCAL_KICK_ECHO_TAIL_S)
    self._manual_hold_armed = False
    self._manual_hold_active = False
    self._manual_hold_dir = "none"

  def _clear_manual_turn(self) -> None:
    self.manual_turn_dir = LaneChangeDirection.none
    self._manual_turn_latched_dir = LaneChangeDirection.none
    self._manual_turn_peak_steer_deg = 0.0
    self._manual_turn_opp_timer = 0.0

  def _is_intersection_turn_context(
    self,
    blinker_direction,
    v_ego: float,
    geom_avail_turn: bool,
    curvature: float,
    ev4_eff,
    atc_dec,
  ) -> bool:
    if not _safe_ntune_enabled("manualLowSpeedTurn", default=True):
      return False
    if v_ego < MANUAL_LOW_SPEED_TURN_MAX_MS:
      return True
    if v_ego >= MANUAL_TURN_CONTEXT_MAX_MS:
      return False
    if self._manual_turn_latched_dir == blinker_direction:
      return True
    # Already turning sharply in the blinker direction (EV4: left = negative curvature)
    curv_val = float(curvature) if math.isfinite(float(curvature)) else 0.0
    if (blinker_direction == LaneChangeDirection.left and curv_val <= -0.015) or (
      blinker_direction == LaneChangeDirection.right and curv_val >= 0.015
    ):
      return True
    if isinstance(ev4_eff, dict):
      lc_d = ev4_eff.get("lane_cam") if isinstance(ev4_eff.get("lane_cam"), dict) else {}
      if blinker_direction == LaneChangeDirection.left:
        left_style = str(lc_d.get("left_style") or "")
        if bool(lc_d.get("left_yellow", False)) and (
          bool(lc_d.get("left_solid", False)) or left_style in ("solid_yellow", "double_yellow")
        ):
          return True
        if bool(lc_d.get("available", False)) and bool(lc_d.get("lane_pos_valid", False)) and int(lc_d.get("current_lane", 0) or 0) == 1 and not geom_avail_turn:
          return True
      tbt_d = ev4_eff.get("tbt") if isinstance(ev4_eff.get("tbt"), dict) else {}
      tbt_dir_s = str(tbt_d.get("direction") or tbt_d.get("dir") or "")
      tbt_dist_v = float(tbt_d.get("dist_m", 0.0) or 0.0)
      tbt_in_inter = bool(tbt_d.get("in_intersection", False))
      want_s = "left" if blinker_direction == LaneChangeDirection.left else "right"
      if bool(tbt_d.get("active", False)) and tbt_dir_s == want_s and ((0.0 < tbt_dist_v <= 85.0) or (tbt_in_inter and tbt_dist_v == 0.0)):
        return True
    if atc_dec is not None:
      want_s = "left" if blinker_direction == LaneChangeDirection.left else "right"
      atc_dist_v = float(getattr(atc_dec, "tbt_dist_m", 0.0) or 0.0)
      atc_turn_act = bool(getattr(atc_dec, "active", False)) and str(getattr(atc_dec, "desire_type", "")) == "turn"
      if str(getattr(atc_dec, "tbt_dir", "")) == want_s and ((0.0 < atc_dist_v <= 85.0) or (atc_turn_act and atc_dist_v == 0.0)):
        return True
    return False

  def _reset_to_off(self, *, now: float | None = None, mask_hold_tail: bool = False):
    self._stop_manual_hold(now, mask_tail=mask_hold_tail)
    self.lane_change_state = LaneChangeState.off
    self.lane_change_direction = LaneChangeDirection.none
    self.lane_change_timer = 0.0
    self.lane_change_delay_timer = 0.0
    self.next_lane_change = False
    self.atc_active_lc = False
    self.atc_action = "none"
    self.atc_pre_blink_target = 0.0
    self.atc_pre_blink_wait = 0.0
    self.atc_blinker_req_id = 0
    self.atc_turn_dir = LaneChangeDirection.none
    self.manual_turn_dir = LaneChangeDirection.none
    self.manual_blocked_reason = ""
    self._clear_manual_turn()
    self._manual_turn_done_dir = LaneChangeDirection.none
    self._blinker_ignore_low_speed = False
    self.queued_dir = LaneChangeDirection.none
    self._opp_torque_timer = 0.0
    self._post_cross_timer = 0.0
    self.lane_crossing.reset()
    keep_echo_mask = bool(mask_hold_tail or (now is not None and float(now) < self._local_kick_until))
    if not keep_echo_mask:
      self._local_kick_dir = "none"

  def update(
    self,
    carstate,
    lateral_active,
    lane_change_prob,
    modeldata=None,
    *,
    now: float | None = None,
    ev4_shm=None,
    nda_shm=None,
    cits_shm=None,
    blinker_shm=None,
    radar_state=None,
    v_cruise_kph: float | None = None,
    cruise_enabled: bool | None = None,
    curvature: float = 0.0,
    atc_mode: int | None = None,
    pre_lane_enabled: bool | None = None,
    blinker_kick_enabled: bool | None = None,
    overtake_cfg=None,
    dm_alert: bool = False,
    publish_atc_shm: bool = True,
  ):
    t = time.monotonic() if now is None else float(now)
    v_ego_raw = float(getattr(carstate, 'vEgo', 0.0))
    v_ego = v_ego_raw if math.isfinite(v_ego_raw) else 0.0

    # Separate physical driver blinker from our own SPAS2 (0x16A) auto-blinker lamp echo
    hazard_active = False
    stalk_pressed_dir = "none"
    spas_ready = False
    if self.enable_atc and classify_blinker_inputs is not None:
      bshm = blinker_shm if blinker_shm is not None else read_ev4_blinker_driver_shm(max_age_s=1.5)
      bc = classify_blinker_inputs(
        carstate, bshm, t,
        local_kick_dir="none" if self._manual_hold_active else self._local_kick_dir,
        local_kick_until=0.0 if self._manual_hold_active else self._local_kick_until,
      )
      hazard_active = (bc.driver_dir == "hazard")
      left_blinker = (bc.driver_dir == "left")
      right_blinker = (bc.driver_dir == "right")
      stalk_pressed_dir = bc.stalk_pressed_dir
      spas_ready = bc.spas_ready
    else:
      left_blinker = bool(getattr(carstate, 'leftBlinker', False))
      right_blinker = bool(getattr(carstate, 'rightBlinker', False))
      hazard_active = left_blinker and right_blinker

    # During active one-touch 0x16A wait hold, keep manual blinker alive unless driver touches stalk/hazard/timeout
    fresh_stalk = (stalk_pressed_dir in ("left", "right") and stalk_pressed_dir != self._prev_stalk_dir)
    if self._manual_hold_active:
      hold_expired = (t - self._manual_hold_start_t) > MANUAL_ONE_TOUCH_HOLD_MAX_S
      opposite_hold_input = (
        hazard_active
        or (self._manual_hold_dir == "left" and (right_blinker or stalk_pressed_dir == "right"))
        or (self._manual_hold_dir == "right" and (left_blinker or stalk_pressed_dir == "left"))
      )
      if hold_expired or opposite_hold_input or self.lane_change_state != LaneChangeState.preLaneChange or self.atc_active_lc:
        self._stop_manual_hold(t, mask_tail=True)
        if hold_expired and not opposite_hold_input:
          left_blinker = False
          right_blinker = False
      else:
        if self._manual_hold_dir == "left":
          left_blinker, right_blinker = True, False
        elif self._manual_hold_dir == "right":
          left_blinker, right_blinker = False, True

    one_blinker = (left_blinker != right_blinker) and not hazard_active
    blinker_direction = (
      LaneChangeDirection.left if left_blinker else LaneChangeDirection.right
    ) if one_blinker else LaneChangeDirection.none
    below_lane_change_speed = v_ego < LANE_CHANGE_SPEED_MIN

    left_bsd = bool(getattr(carstate, 'leftBlindspot', False))
    right_bsd = bool(getattr(carstate, 'rightBlindspot', False))
    bsd_hold_frames = int(round(BSD_HOLD_SEC / DT_MDL))
    pass_through_frames = int(round(PASS_THROUGH_BSD_HOLD_SEC / DT_MDL))
    if left_bsd:
      self.left_bsd_hold = bsd_hold_frames
    else:
      self.left_bsd_hold = max(0, self.left_bsd_hold - 1)
    if right_bsd:
      self.right_bsd_hold = bsd_hold_frames
    else:
      self.right_bsd_hold = max(0, self.right_bsd_hold - 1)

    # Pass-Through Launch: shorten post-BSD clear hold (1.0s -> 0.35s) once adjacent vehicle
    # has clearly pulled ahead (v_rel >= +3.5 m/s) AND rear corner radar is completely empty.
    if (not left_bsd and self.left_bsd_hold > pass_through_frames) or (not right_bsd and self.right_bsd_hold > pass_through_frames):
      ev4_pt = self._get_ev4_data(ev4_shm)
      if isinstance(ev4_pt, dict):
        mr_pt = ev4_pt.get("multi_radar") if isinstance(ev4_pt.get("multi_radar"), dict) else {}
        rr_pt = ev4_pt.get("rear_radar") if isinstance(ev4_pt.get("rear_radar"), dict) else {}
        for side_pt, bsd_now, attr in (("left", left_bsd, "left_bsd_hold"), ("right", right_bsd, "right_bsd_hold")):
          if bsd_now or getattr(self, attr) <= pass_through_frames:
            continue
          ms_pt = mr_pt.get(f"{side_pt}_lane")
          rs_pt = rr_pt.get(side_pt)
          fc_pt = rr_pt.get(f"front_{side_pt}")
          rr_d_pt = float(rs_pt.get("dist_m", 0.0) or 0.0) if isinstance(rs_pt, dict) else 0.0
          rr_safe = (
            (not isinstance(rs_pt, dict))
            or (not bool(rs_pt.get("oem_bsd", False)) and not bool(rs_pt.get("far_approach", False)) and not (0.1 <= rr_d_pt < 24.9))
          )
          fc_safe = (not isinstance(fc_pt, dict)) or (not bool(fc_pt.get("blocking", False)))
          if isinstance(ms_pt, dict) and bool(ms_pt.get("pass_through_ready", False)) and rr_safe and fc_safe:
            setattr(self, attr, pass_through_frames)

    # Driver right blinker immediately acknowledges & clears manual right-return handover alert
    if (right_blinker or stalk_pressed_dir == "right") and self.atc is not None:
      self.atc.clear_manual_return_alert()

    if not one_blinker or blinker_direction != self.prev_blinker_direction:
      self.blinker_ignore = False
      self._blinker_ignore_low_speed = False
      self.next_lane_change = False
      self._clear_manual_turn()
      self._manual_turn_done_dir = LaneChangeDirection.none

    auto_lane_change = bool(ntune_common_enabled('autoLaneChange'))
    auto_delay_raw = float(ntune_common_get('autoLaneChangeDelay'))
    auto_delay = max(0.0, min(3.0, auto_delay_raw)) if math.isfinite(auto_delay_raw) else 0.0

    steering_pressed = bool(getattr(carstate, 'steeringPressed', False))
    # Only count steering presses that start after engaging for manual lane-change confirmation
    self.steering_pressed = bool(lateral_active and steering_pressed and (self.steering_pressed or not self.prev_steering_pressed))
    self.prev_steering_pressed = steering_pressed
    torque_raw = float(getattr(carstate, 'steeringTorque', 0.0))
    steering_torque = torque_raw if math.isfinite(torque_raw) else 0.0
    lc_prob_raw = float(lane_change_prob)
    lc_prob = lc_prob_raw if math.isfinite(lc_prob_raw) else 0.0

    # Update HybridLaneEstimator (OEM 0x1EA -> vision roadEdges + 0x362 yellow/blue + Bus 1 multi-radar + ADASIS map)
    ev4_eff = ev4_shm if isinstance(ev4_shm, dict) else (read_ev4_adas_navi_shm(max_age_s=2.5) if self.lane_estimator is not None else None)
    if self.lane_estimator is not None and extract_model_lane_geometry is not None and extract_radar_max_lat is not None:
      geom = extract_model_lane_geometry(modeldata)
      self._last_lane_w = float(geom["lane_width_m"])
      lc_d = ev4_eff.get("lane_cam") if isinstance(ev4_eff, dict) and isinstance(ev4_eff.get("lane_cam"), dict) else {}
      ad_d = ev4_eff.get("adasis") if isinstance(ev4_eff, dict) and isinstance(ev4_eff.get("adasis"), dict) else {}
      mr_d = ev4_eff.get("multi_radar") if isinstance(ev4_eff, dict) and isinstance(ev4_eff.get("multi_radar"), dict) else {}
      navi_valid = bool(lc_d.get("lane_pos_valid", False))
      navi_cur = int(lc_d.get("current_lane", 0) or 0) if navi_valid else 0
      navi_tot = int(lc_d.get("lane_count", 0) or 0) if navi_valid else 0
      map_cnt = int(ad_d.get("map_lane_count", 0) or 0) if ad_d.get("available") else 0
      seg_cnt = int(ad_d.get("segment_lane_count", 0) or 0) if ad_d.get("available") else 0
      tun_act = bool(ad_d.get("tunnel_active", False)) if ad_d.get("available") else False
      rad_l, rad_r = extract_radar_max_lat(radar_state=radar_state, multi_radar=mr_d)
      self.last_lane_estimate = self.lane_estimator.update(
        navi_current_lane=navi_cur,
        navi_lane_count=navi_tot,
        mapped_lane_count=map_cnt,
        segment_lane_count=seg_cnt,
        lane_width_m=self._last_lane_w,
        left_road_edge_m=float(geom["left_road_edge_m"]),
        right_road_edge_m=float(geom["right_road_edge_m"]),
        left_edge_std=float(geom["left_edge_std"]),
        right_edge_std=float(geom["right_edge_std"]),
        left_lane_available=geom["left_lane_available"],
        right_lane_available=geom["right_lane_available"],
        left_line_yellow=bool(lc_d.get("left_yellow", False)),
        left_line_blue=bool(lc_d.get("left_blue", False)),
        right_line_blue=bool(lc_d.get("right_blue", False)),
        right_line_solid=bool(lc_d.get("right_solid", False)),
        left_radar_max_lat_m=rad_l,
        right_radar_max_lat_m=rad_r,
        tunnel_active=tun_act,
      )

    # Evaluate TBT ATC navigation planner + Auto Overtake (Priority 1 TBT -> Auto Overtake when idle)
    atc_dec = None
    if self.enable_atc and self.atc is not None:
      atc_dec = self.atc.update(
        carstate,
        lateral_active,
        left_bsd_hold=(self.left_bsd_hold > 0),
        right_bsd_hold=(self.right_bsd_hold > 0),
        left_geom_ok=self._side_geom_available(modeldata, LaneChangeDirection.left),
        right_geom_ok=self._side_geom_available(modeldata, LaneChangeDirection.right),
        now=t,
        ev4_shm=ev4_eff if ev4_eff is not None else ev4_shm,
        nda_shm=nda_shm,
        cits_shm=cits_shm,
        radar_state=radar_state,
        v_cruise_kph=v_cruise_kph,
        cruise_enabled=cruise_enabled,
        curvature=curvature,
        atc_mode=atc_mode,
        pre_lane_enabled=pre_lane_enabled,
        blinker_kick_enabled=blinker_kick_enabled,
        overtake_cfg=overtake_cfg,
        dm_alert=dm_alert,
        lane_est=self.last_lane_estimate,
        publish_shm=False,
      )
      self.last_atc_decision = atc_dec

    self.atc_turn_dir = LaneChangeDirection.none
    self.manual_turn_dir = LaneChangeDirection.none
    self.manual_blocked_reason = ""

    # Advance active zombie-E2E abort guard window (re-pulse once at 0.8s if E2E LC prob stays high)
    if self.abort_guard_dir != "none":
      self.abort_guard_timer += DT_MDL
      if (
        not lateral_active
        or self.abort_guard_timer >= ABORT_GUARD_MAX_S
        or (self.abort_guard_timer >= ABORT_GUARD_MIN_S and lc_prob < 0.08)
      ):
        self._clear_abort_guard()
      elif not self._abort_repulsed and self.abort_guard_timer >= ABORT_GUARD_REPULSE_S and lc_prob > 0.35:
        self._abort_pulse_desire = (
          log.Desire.keepRight if self.abort_guard_dir == "left" else log.Desire.keepLeft
        )
        self._abort_repulsed = True

    if not lateral_active or hazard_active or self.lane_change_timer > LANE_CHANGE_TIME_MAX:
      if self.lane_change_state == LaneChangeState.laneChangeStarting and lateral_active:
        self._trigger_abort_guard(self.lane_change_direction)
      if self.atc_active_lc and hazard_active and self.atc is not None:
        self.atc.notify_driver_cancel(t)
      self._reset_to_off(now=t, mask_hold_tail=self._manual_hold_active)
      if not lateral_active:
        self._clear_abort_guard()
        self._clear_manual_turn()
        self._manual_turn_done_dir = LaneChangeDirection.none
    else:
      # Physical driver blinker ALWAYS cancels any active ATC maneuver immediately and takes priority
      if self.atc_active_lc and one_blinker:
        if self.lane_change_state == LaneChangeState.laneChangeStarting and blinker_direction != self.lane_change_direction:
          self._trigger_abort_guard(self.lane_change_direction)
        if self.atc is not None:
          self.atc.notify_driver_cancel(t)
          self.atc.notify_manual_lane_change(t)
        self._reset_to_off()

      # Opposite steering torque cancels immediately for ATC or strong driver pull (>=350),
      # and after 0.15s debounce for light hand-rest bumps during manual blinker LC.
      opp_raw = (
        self.lane_change_state != LaneChangeState.off
        and steering_pressed
        and (
          (steering_torque < 0 and self.lane_change_direction == LaneChangeDirection.left) or
          (steering_torque > 0 and self.lane_change_direction == LaneChangeDirection.right)
        )
      )
      if opp_raw:
        self._opp_torque_timer += DT_MDL
      else:
        self._opp_torque_timer = 0.0
      opposite_torque = opp_raw and (
        self.atc_active_lc
        or abs(steering_torque) >= OPP_TORQUE_INSTANT_ABS
        or (self._opp_torque_timer + 1e-6 >= OPP_TORQUE_DEBOUNCE_S)
      )
      if opposite_torque:
        if self.lane_change_state == LaneChangeState.laneChangeStarting:
          self._trigger_abort_guard(self.lane_change_direction)
        if self.atc_active_lc and self.atc is not None:
          self.atc.notify_driver_cancel(t)
        self._reset_to_off(now=t, mask_hold_tail=self._manual_hold_active)
        self.blinker_ignore = True

      elif self.lane_change_state == LaneChangeState.off:
        fresh_blinker = one_blinker and (
          not self.prev_one_blinker or blinker_direction != self.prev_blinker_direction
        )
        geom_avail_turn = self._side_geom_available(modeldata, blinker_direction) if one_blinker else True
        if one_blinker and self.blinker_ignore and not self._blinker_ignore_low_speed and v_ego < MANUAL_LOW_SPEED_TURN_MAX_MS:
          self.blinker_ignore = False
        turn_context = one_blinker and not self.blinker_ignore and self._is_intersection_turn_context(
          blinker_direction, v_ego, geom_avail_turn, curvature, ev4_eff, atc_dec,
        )
        if turn_context:
          # Intersection left/right turn takes priority over preLaneChange/laneChangeLeft
          # so EV4 never changes lanes across a solid yellow centerline into oncoming traffic.
          steer_deg = float(getattr(carstate, "steeringAngleDeg", 0.0) or 0.0)
          signed_steer = steer_deg if blinker_direction == LaneChangeDirection.left else -steer_deg
          opp_turn_raw = steering_pressed and (
            (steering_torque < 0 and blinker_direction == LaneChangeDirection.left) or
            (steering_torque > 0 and blinker_direction == LaneChangeDirection.right)
          )
          if opp_turn_raw:
            self._manual_turn_opp_timer += DT_MDL
          else:
            self._manual_turn_opp_timer = 0.0
          if self._manual_turn_latched_dir == blinker_direction:
            opp_turn_torque = opp_turn_raw and (
              abs(steering_torque) >= MANUAL_TURN_OPP_TORQUE_INSTANT_ABS
              or (self._manual_turn_opp_timer + 1e-6 >= MANUAL_TURN_OPP_TORQUE_DEBOUNCE_S)
            )
          else:
            opp_turn_torque = opp_turn_raw
          try:
            spas_max_kph = max(0.0, float(ntune_common_get("ev4SpasSteerMaxKph")))
          except Exception:
            spas_max_kph = 0.0
          eff_max_steer = (
            MANUAL_LOW_SPEED_TURN_SPAS_MAX_STEER_DEG
            if (spas_max_kph > 0.0 and (v_ego * CV.MS_TO_KPH) <= (spas_max_kph + 1.5))
            else MANUAL_LOW_SPEED_TURN_MAX_STEER_DEG
          )
          if self._manual_turn_done_dir == blinker_direction:
            self.manual_turn_dir = LaneChangeDirection.none
          elif self._manual_turn_latched_dir == blinker_direction:
            self._manual_turn_peak_steer_deg = max(self._manual_turn_peak_steer_deg, signed_steer)
            unwound = (
              self._manual_turn_peak_steer_deg >= MANUAL_TURN_PEAK_COMMIT_DEG
              and signed_steer <= max(25.0, self._manual_turn_peak_steer_deg - MANUAL_TURN_UNWIND_DROP_DEG)
              and signed_steer < MANUAL_TURN_UNWIND_DONE_DEG
            )
            if unwound:
              self._manual_turn_done_dir = blinker_direction
              self._clear_manual_turn()
            elif not opp_turn_torque and abs(steer_deg) < eff_max_steer and v_ego < MANUAL_TURN_CONTEXT_MAX_MS:
              self.manual_turn_dir = blinker_direction
            else:
              if opp_turn_torque:
                self._blinker_ignore_low_speed = True
              self._clear_manual_turn()
          elif v_ego >= MANUAL_LOW_SPEED_TURN_MIN_MS and not opp_turn_torque and abs(steer_deg) < eff_max_steer:
            self._manual_turn_latched_dir = blinker_direction
            self._manual_turn_peak_steer_deg = max(0.0, signed_steer)
            self._manual_turn_opp_timer = 0.0
            self.manual_turn_dir = blinker_direction
        elif fresh_blinker and not below_lane_change_speed and not self.blinker_ignore:
          self.lane_change_state = LaneChangeState.preLaneChange
          self.lane_change_timer = 0.0
          self.lane_change_delay_timer = 0.0
          self.next_lane_change = False
          self.atc_active_lc = False
          self.queued_dir = LaneChangeDirection.none
          self.lane_crossing.reset()
          # Initialize lane change direction to prevent UI alert flicker
          self.lane_change_direction = blinker_direction
          self._manual_hold_armed = True
          self._manual_hold_active = False
          self._manual_hold_start_t = t
          self._manual_hold_dir = "left" if blinker_direction == LaneChangeDirection.left else "right"
          if self.atc is not None:
            self.atc.notify_manual_lane_change(t)
        elif (
          atc_dec is not None
          and not one_blinker
          and atc_dec.active
          and atc_dec.should_execute
          and atc_dec.gates_clear
        ):
          if atc_dec.desire_type == "lane_change" and atc_dec.side in ("left", "right"):
            self.lane_change_state = LaneChangeState.preLaneChange
            self.lane_change_direction = (
              LaneChangeDirection.left if atc_dec.side == "left" else LaneChangeDirection.right
            )
            self.lane_change_timer = 0.0
            self.lane_change_delay_timer = 0.0
            self.next_lane_change = False
            self.atc_active_lc = True
            self.atc_action = atc_dec.action
            self.atc_pre_blink_target = float(atc_dec.pre_blink_sec)
            self.atc_pre_blink_wait = 0.0
            self.atc_blinker_req_id = int(atc_dec.blinker_req_id)
            self.lane_crossing.reset()
            self._local_kick_dir = atc_dec.side
            self._local_kick_until = t + 1.8
          elif atc_dec.desire_type == "turn" and atc_dec.side in ("left", "right"):
            self.atc_turn_dir = (
              LaneChangeDirection.left if atc_dec.side == "left" else LaneChangeDirection.right
            )
            if atc_dec.blinker_req in ("left", "right"):
              self._local_kick_dir = atc_dec.blinker_req
              self._local_kick_until = t + 1.8
        elif (
          atc_dec is not None
          and not one_blinker
          and atc_dec.active
          and (atc_dec.desire_type == "turn" or atc_dec.action in ("roundabout", "uturn"))
          and atc_dec.blinker_req in ("left", "right")
        ):
          # Early city-turn / U-turn / roundabout-exit assist blinker echo isolation
          self._local_kick_dir = atc_dec.blinker_req
          self._local_kick_until = t + 1.8

      elif self.lane_change_state == LaneChangeState.preLaneChange:
        if self.atc_active_lc:
          cur_side = "left" if self.lane_change_direction == LaneChangeDirection.left else "right"
          still_valid = (
            atc_dec is not None
            and atc_dec.active
            and atc_dec.desire_type == "lane_change"
            and atc_dec.should_execute
            and atc_dec.side == cur_side
          )
          if not still_valid or self.atc_pre_blink_wait >= ATC_PRE_BLINK_MAX_WAIT_S:
            aborted_act = self.atc_action
            already_handled = (atc_dec is not None and atc_dec.overtake_stage in ("returning_backoff", "manual_return"))
            if self.atc is not None and not already_handled and aborted_act in ("overtake_left", "overtake_return_right", "keep_right_return", "merge_yield_left", "prefer_lane2_left"):
              self.atc.notify_lane_change_aborted(aborted_act, "pre_blink_abort", t)
            self._local_kick_until = max(self._local_kick_until, t + LOCAL_KICK_ECHO_TAIL_S)
            self._reset_to_off(now=t)
          else:
            self._local_kick_dir = cur_side
            self._local_kick_until = t + LOCAL_KICK_ECHO_TAIL_S
            self.atc_pre_blink_wait += DT_MDL
            if atc_dec.gates_clear:
              self.lane_change_delay_timer += DT_MDL
              if self.lane_change_delay_timer + 1e-6 >= self.atc_pre_blink_target:
                self._clear_abort_guard()
                self.lane_crossing.reset()
                self._post_cross_timer = 0.0
                self.lane_change_state = LaneChangeState.laneChangeStarting
                self.lane_change_timer = 0.0
                self.lane_change_delay_timer = 0.0
                log_fsd_lc_event(
                  "lc_start",
                  action=self.atc_action,
                  side=cur_side,
                  source="auto",
                  v_kph=v_ego * CV.MS_TO_KPH,
                  profile=int(atc_dec.profile) if atc_dec is not None else 1,
                  pass_through=bool(atc_dec.pass_through_active) if atc_dec is not None else False,
                )
        else:
          if not one_blinker or below_lane_change_speed or self.blinker_ignore:
            self._reset_to_off(now=t, mask_hold_tail=self._manual_hold_active)
          else:
            if blinker_direction != self.lane_change_direction:
              self._stop_manual_hold(t, mask_tail=False)
              self.lane_change_direction = blinker_direction
              self.lane_change_delay_timer = 0.0
              self.next_lane_change = False
              self._manual_hold_armed = True
              self._manual_hold_start_t = t
              self._manual_hold_dir = "left" if blinker_direction == LaneChangeDirection.left else "right"

            self.lane_change_delay_timer += DT_MDL

            torque_applied = self.steering_pressed and (
              (steering_torque > 0 and self.lane_change_direction == LaneChangeDirection.left) or
              (steering_torque < 0 and self.lane_change_direction == LaneChangeDirection.right)
            )

            blindspot_detected = (
              (left_bsd and self.lane_change_direction == LaneChangeDirection.left) or
              (right_bsd and self.lane_change_direction == LaneChangeDirection.right)
            )
            bsd_hold_active = (
              (self.left_bsd_hold > 0 and self.lane_change_direction == LaneChangeDirection.left) or
              (self.right_bsd_hold > 0 and self.lane_change_direction == LaneChangeDirection.right)
            )
            geom_available = self._side_geom_available(modeldata, self.lane_change_direction)
            cur_side = "left" if self.lane_change_direction == LaneChangeDirection.left else "right"

            manual_priority = _safe_ntune_enabled("ev4ManualBlinkerPriority", default=True)
            if self.atc is not None and auto_lane_change:
              shield_clear, shield_reason, hard_safety_block = self.atc.check_manual_side_shield(
                side=cur_side,
                bsd_active=blindspot_detected,
                bsd_hold_active=bsd_hold_active,
                geom_available=geom_available,
                curvature=curvature,
                now=t,
                ev4_shm=ev4_shm,
                nda_shm=nda_shm,
                cits_shm=cits_shm,
                manual_priority=manual_priority,
              )
              self.manual_blocked_reason = "" if shield_clear else shield_reason
              auto_ready = (
                auto_lane_change
                and not self.next_lane_change
                and shield_clear
                and (self.lane_change_delay_timer + 1e-6 >= auto_delay)
              )
              manual_torque_ok = (not self.next_lane_change) or (self.lane_change_delay_timer + 1e-6 >= NEXT_LC_MANUAL_TORQUE_SETTLE_S)
              manual_ready = torque_applied and manual_torque_ok and not blindspot_detected and (manual_priority or not hard_safety_block)
            else:
              if manual_priority:
                hard_safety_block = blindspot_detected or self._extract_dynamic_side_threat(
                  self.lane_change_direction, ev4_shm=ev4_shm, mid_lc=True,
                )
                soft_block_reason = ""
                if not hard_safety_block:
                  shm_fb = self._get_ev4_data(ev4_shm)
                  lc_fb = shm_fb.get("lane_cam") if isinstance(shm_fb, dict) and isinstance(shm_fb.get("lane_cam"), dict) else {}
                  ad_fb = shm_fb.get("adasis") if isinstance(shm_fb, dict) and isinstance(shm_fb.get("adasis"), dict) else {}
                  lz_fb = nda_shm.get("law_zones") if isinstance(nda_shm, dict) and isinstance(nda_shm.get("law_zones"), dict) else {}
                  style_fb = str(lc_fb.get("left_style" if cur_side == "left" else "right_style") or "none")
                  bus_on_fb = _safe_ntune_enabled("ev4BusLaneBlock", default=True)
                  solid_on_fb = _safe_ntune_enabled("ev4SolidLineBlock", default=True)
                  tunnel_fb = (
                    bool(ad_fb.get("tunnel_active", False))
                    or bool(lz_fb.get("tunnel_zone", False))
                    or bool(lz_fb.get("tunnel_no_lc_zone", False))
                  )
                  curv_abs_fb = abs(float(curvature)) if math.isfinite(float(curvature)) else 0.0
                  if bus_on_fb and (style_fb in ("blue_solid", "blue_dashed") or bool(lc_fb.get("left_blue" if cur_side == "left" else "right_blue", False))):
                    soft_block_reason = "버스전용차로 대기"
                  elif solid_on_fb and (
                    style_fb in ("solid_white", "solid_yellow", "blue_solid")
                    or bool(lc_fb.get("left_solid" if cur_side == "left" else "right_solid", False))
                  ):
                    soft_block_reason = "실선 대기"
                  elif tunnel_fb:
                    soft_block_reason = "터널 대기"
                  elif not geom_available:
                    soft_block_reason = "차로 공간 대기"
                  elif curv_abs_fb > MANUAL_LC_MAX_CURVATURE:
                    soft_block_reason = "급커브 대기"
                ev4_blocked = hard_safety_block or bool(soft_block_reason)
                self.manual_blocked_reason = (
                  "후측방 대기" if blindspot_detected
                  else ("측방차량 대기" if hard_safety_block else soft_block_reason)
                )
                auto_ready = (
                  auto_lane_change
                  and not self.next_lane_change
                  and not ev4_blocked
                  and (self.lane_change_delay_timer + 1e-6 >= auto_delay)
                )
              else:
                ev4_blocked = self._ev4_auto_lc_blocked(self.lane_change_direction, ev4_shm=ev4_shm) if auto_lane_change else False
                hard_safety_block = blindspot_detected or self._extract_dynamic_side_threat(self.lane_change_direction, ev4_shm=ev4_shm)
                if blindspot_detected or bsd_hold_active:
                  self.manual_blocked_reason = "후측방 대기"
                elif ev4_blocked:
                  self.manual_blocked_reason = "실선/측방 대기"
                elif not geom_available:
                  self.manual_blocked_reason = "차로 공간 대기"
                auto_ready = (
                  auto_lane_change
                  and not self.next_lane_change
                  and not blindspot_detected
                  and not bsd_hold_active
                  and geom_available
                  and not ev4_blocked
                  and (self.lane_change_delay_timer + 1e-6 >= auto_delay)
                )
              manual_torque_ok = (not self.next_lane_change) or (self.lane_change_delay_timer + 1e-6 >= NEXT_LC_MANUAL_TORQUE_SETTLE_S)
              manual_ready = torque_applied and manual_torque_ok and not blindspot_detected and (manual_priority or not hard_safety_block)

            if auto_ready or manual_ready:
              self._stop_manual_hold(t, mask_tail=True)
              self._clear_abort_guard()
              self.lane_crossing.reset()
              self._post_cross_timer = 0.0
              self.manual_blocked_reason = ""
              self.lane_change_state = LaneChangeState.laneChangeStarting
              self.lane_change_timer = 0.0
              self.lane_change_delay_timer = 0.0
              self.next_lane_change = False
              if self.atc is not None:
                self.atc.notify_manual_lane_change(t)
            else:
              # One-touch 0x16A wait hold: keep blinker blinking up to 4.0s while waiting for solid/BSD to clear
              hold_opt_on = (
                self.enable_atc
                and auto_lane_change
                and not self.next_lane_change
                and self._manual_hold_armed
                and bool(self.manual_blocked_reason)
                and spas_ready
                and stalk_pressed_dir == "none"
                and (t - self._manual_hold_start_t) <= MANUAL_ONE_TOUCH_HOLD_MAX_S
                and _safe_ntune_enabled("autoLaneChangeOneTouchHold", default=False)
                and _safe_ntune_enabled("ev4AutoBlinkerKick", default=False)
              )
              if hold_opt_on:
                if not self._manual_hold_active:
                  self._manual_hold_req_id += 1
                self._manual_hold_active = True
                self._manual_hold_dir = cur_side
              elif self._manual_hold_active and ((t - self._manual_hold_start_t) > MANUAL_ONE_TOUCH_HOLD_MAX_S or not self.manual_blocked_reason):
                self._stop_manual_hold(t, mask_tail=True)

      elif self.lane_change_state == LaneChangeState.laneChangeStarting:
        blindspot_detected = (
          (left_bsd and self.lane_change_direction == LaneChangeDirection.left) or
          (right_bsd and self.lane_change_direction == LaneChangeDirection.right)
        )
        crossed, y_side = self.lane_crossing.update(modeldata, self.lane_change_direction)
        if y_side is not None:
          can_abort_safely = (not crossed) and (y_side > DYNAMIC_ABORT_MIN_LINE_Y_M) and (self.lane_change_timer < DYNAMIC_ABORT_MAX_TIME_S)
        else:
          can_abort_safely = self.lane_change_timer < BSD_ABORT_WINDOW_SEC
        unforgiving_right = bool(self.atc_active_lc and self.atc_action in ("overtake_return_right", "keep_right_return"))
        dynamic_threat = blindspot_detected or self._extract_dynamic_side_threat(
          self.lane_change_direction, ev4_shm=ev4_shm, unforgiving_rear=unforgiving_right, mid_lc=True,
        )

        if self.atc_active_lc:
          cur_side = "left" if self.lane_change_direction == LaneChangeDirection.left else "right"
          self._local_kick_dir = cur_side
          self._local_kick_until = t + 1.8

        # Continuous 2-lane stalk queueing: tap same-direction stalk after lane crossing to queue lane #2!
        if not self.atc_active_lc and fresh_stalk and (crossed or self.lane_change_timer >= 0.8):
          stalk_lc_dir = LaneChangeDirection.left if stalk_pressed_dir == "left" else LaneChangeDirection.right
          if stalk_lc_dir == self.lane_change_direction:
            self.queued_dir = stalk_lc_dir
          else:
            self.queued_dir = LaneChangeDirection.none

        # Driver flipped blinker to opposite direction -> abort immediately + arm zombie-E2E guard
        if one_blinker and blinker_direction != self.lane_change_direction:
          self._trigger_abort_guard(self.lane_change_direction)
          self._reset_to_off()
        # Side threat appeared while vehicle has NOT crossed into target lane -> dynamic abort + zombie-E2E guard!
        elif dynamic_threat and can_abort_safely:
          aborted_dir = self.lane_change_direction
          aborted_act = self.atc_action
          was_atc_lc = self.atc_active_lc
          self._trigger_abort_guard(aborted_dir)
          self.lane_change_timer = 0.0
          self.lane_change_delay_timer = 0.0
          self.queued_dir = LaneChangeDirection.none
          self.lane_crossing.reset()
          if was_atc_lc:
            aborted_dur = float(self.lane_change_timer)
            if self.atc is not None:
              self.atc.notify_lane_change_aborted(aborted_act, "dynamic_bsd_threat", t)
              log_fsd_lc_event(
                "lc_abort",
                action=aborted_act,
                side="left" if aborted_dir == LaneChangeDirection.left else "right",
                source="auto",
                v_kph=v_ego * CV.MS_TO_KPH,
                duration_s=aborted_dur,
                reason="dynamic_bsd_threat",
                retry_count=int(self.atc._ot_return_retry_count),
              )
              if atc_dec is not None and aborted_act == "overtake_return_right":
                atc_dec.active = False
                atc_dec.return_retry_count = self.atc._ot_return_retry_count
                atc_dec.return_retry_max = self.atc._ot_return_retry_max
                if t < self.atc._ot_manual_return_until:
                  atc_dec.overtake_stage = "manual_return"
                  atc_dec.manual_return_alert = True
                  atc_dec.hud_badge = "우측 직접 복귀"
                  log_fsd_lc_event(
                    "manual_return_handover",
                    action=aborted_act,
                    side="right",
                    source="auto",
                    v_kph=v_ego * CV.MS_TO_KPH,
                    reason="retry_exhausted",
                    retry_count=int(self.atc._ot_return_retry_count),
                  )
                else:
                  atc_dec.overtake_stage = "returning_backoff"
                  atc_dec.hud_badge = f"우측 복귀 재시도 ({self.atc._ot_return_retry_count}/{self.atc._ot_return_retry_max})"
            self._local_kick_until = max(self._local_kick_until, t + LOCAL_KICK_ECHO_TAIL_S)
            self._reset_to_off(now=t)
          elif one_blinker:
            # Block silent auto-relaunch after mid-LC dynamic threat abort (prevents ping-pong & double-lane crossing)
            self._stop_manual_hold(t, mask_tail=True)
            self.lane_change_state = LaneChangeState.preLaneChange
            self.next_lane_change = True
            self.steering_pressed = False
            self._post_cross_timer = 0.0
          else:
            self._reset_to_off(now=t)
        else:
          self.lane_change_timer += DT_MDL
          if crossed:
            self._post_cross_timer += DT_MDL
          else:
            self._post_cross_timer = 0.0

          prob_done = (
            lc_prob < 0.02
            and self.lane_change_timer >= LANE_CHANGE_START_TIME
            and self.lane_change_ll_prob < 0.05
          )
          cross_done = (
            crossed
            and self.lane_change_timer >= POST_CROSS_FINISH_MIN_TIME_S
            and self.lane_change_ll_prob < 0.05
            and (
              (self._post_cross_timer + 1e-6 >= POST_CROSS_FINISH_SETTLE_S and lc_prob < POST_CROSS_FINISH_MAX_LC_PROB)
              or (self._post_cross_timer + 1e-6 >= POST_CROSS_FINISH_FORCE_S)
            )
          )
          if prob_done or cross_done:
            # Enter smooth 1.0s finishing phase so E2E centers the car in the new lane
            # before UseLanelines or CornerLaneCenterGuard re-engages (prevents post-LC ping-pong).
            self.lane_change_state = LaneChangeState.laneChangeFinishing
            self.lane_change_delay_timer = 0.0
            self._post_cross_timer = 0.0
            if self.atc_active_lc:
              # Stop 0x16A kick as car crosses into new lane, keep 2.8s echo mask for remaining OEM flash tail
              self._local_kick_until = max(self._local_kick_until, t + LOCAL_KICK_ECHO_TAIL_S)

      elif self.lane_change_state == LaneChangeState.laneChangeFinishing:
        if not self.atc_active_lc and fresh_stalk:
          stalk_lc_dir = LaneChangeDirection.left if stalk_pressed_dir == "left" else LaneChangeDirection.right
          if stalk_lc_dir == self.lane_change_direction:
            self.queued_dir = stalk_lc_dir
          else:
            self.queued_dir = LaneChangeDirection.none

        if one_blinker and blinker_direction != self.lane_change_direction:
          self._reset_to_off()
        else:
          self.lane_change_timer += DT_MDL
          if self.lane_change_ll_prob >= 0.99:
            completed_dur = float(self.lane_change_timer)
            completed_side = (
              "left" if self.lane_change_direction == LaneChangeDirection.left else (
                "right" if self.lane_change_direction == LaneChangeDirection.right else "none"
              )
            )
            if completed_side in ("left", "right") and self.lane_estimator is not None:
              self.lane_estimator.notify_lane_change_completed(completed_side, lane_w=self._last_lane_w)
            self.lane_change_timer = 0.0
            self.lane_change_delay_timer = 0.0
            if self.atc_active_lc:
              if self.atc is not None:
                self.atc.notify_lane_change_completed(self.atc_action, t)
              log_fsd_lc_event(
                "lc_complete",
                action=self.atc_action,
                side="left" if self.lane_change_direction == LaneChangeDirection.left else "right",
                source="auto",
                v_kph=v_ego * CV.MS_TO_KPH,
                duration_s=completed_dur,
              )
              self._local_kick_until = max(self._local_kick_until, t + LOCAL_KICK_ECHO_TAIL_S)
              self._reset_to_off(now=t)
            elif self.queued_dir == self.lane_change_direction and not below_lane_change_speed and not self.blinker_ignore:
              # Continuous 2-lane queued shift: start lane #2 automatically without torque!
              next_dir = self.queued_dir
              self.queued_dir = LaneChangeDirection.none
              self.lane_crossing.reset()
              self._post_cross_timer = 0.0
              self.lane_change_state = LaneChangeState.preLaneChange
              self.lane_change_direction = next_dir
              self.next_lane_change = False
              self._manual_hold_armed = True
              self._manual_hold_active = False
              self._manual_hold_start_t = t
              self._manual_hold_dir = "left" if next_dir == LaneChangeDirection.left else "right"
              if self.atc is not None:
                self.atc.notify_manual_lane_change(t)
            elif one_blinker:
              # Latched blinker after completing 1 lane change: require fresh torque or fresh blinker for 2nd lane
              if self.atc is not None:
                self.atc.notify_manual_lane_change(t)
              self.lane_change_state = LaneChangeState.preLaneChange
              self.lane_change_direction = blinker_direction
              self.next_lane_change = True
              self.steering_pressed = False
              self.lane_change_delay_timer = 0.0
            else:
              if self.atc is not None:
                self.atc.notify_manual_lane_change(t)
              self._reset_to_off(now=t)

    self.prev_one_blinker = one_blinker
    self.prev_blinker_direction = blinker_direction
    self._prev_stalk_dir = stalk_pressed_dir

    if self.lane_change_state == LaneChangeState.laneChangeStarting:
      self.lane_change_ll_prob = max(self.lane_change_ll_prob - 2 * DT_MDL, 0.0)
    elif self.lane_change_state == LaneChangeState.laneChangeFinishing:
      self.lane_change_ll_prob = min(self.lane_change_ll_prob + DT_MDL / 1.15, 1.0)
    else:
      self.lane_change_ll_prob = min(self.lane_change_ll_prob + DT_MDL, 1.0)

    self.desire = log.Desire.none
    if self.lane_change_state == LaneChangeState.laneChangeStarting:
      if self.lane_change_direction == LaneChangeDirection.left:
        self.desire = log.Desire.laneChangeLeft
      elif self.lane_change_direction == LaneChangeDirection.right:
        self.desire = log.Desire.laneChangeRight
    elif self._abort_pulse_desire != log.Desire.none:
      self.desire = self._abort_pulse_desire
      self._abort_pulse_desire = log.Desire.none
    elif self.atc_turn_dir == LaneChangeDirection.left:
      self.desire = log.Desire.turnLeft
    elif self.atc_turn_dir == LaneChangeDirection.right:
      self.desire = log.Desire.turnRight
    elif self.manual_turn_dir == LaneChangeDirection.left:
      self.desire = log.Desire.turnLeft
    elif self.manual_turn_dir == LaneChangeDirection.right:
      self.desire = log.Desire.turnRight

    # Publish authoritative ATC status SHM (for carcontroller 0x16A kick, controlsd turn/abort guard, and HUD)
    if self.enable_atc and self.atc is not None and atc_dec is not None:
      atc_dec.abort_guard_dir = self.abort_guard_dir
      atc_dec.manual_blocked_reason = self.manual_blocked_reason
      atc_dec.queued_dir = (
        "left" if self.queued_dir == LaneChangeDirection.left else (
          "right" if self.queued_dir == LaneChangeDirection.right else "none"
        )
      )
      if self.atc_active_lc and self.lane_change_state in (LaneChangeState.preLaneChange, LaneChangeState.laneChangeStarting):
        cur_side = "left" if self.lane_change_direction == LaneChangeDirection.left else "right"
        atc_dec.blinker_req = cur_side
        atc_dec.blinker_req_id = self.atc_blinker_req_id
        phase = "pre_blink" if self.lane_change_state == LaneChangeState.preLaneChange else "lane_change"
        side_kr = "좌측" if cur_side == "left" else "우측"
        if self.atc_action == "overtake_left":
          is_fast_ot = "선제" in str(atc_dec.hud_badge or "")
          ot_lbl = "선제 추월" if is_fast_ot else "자동 추월"
          if phase == "lane_change" and atc_dec.pass_through_active:
            atc_dec.hud_badge = "통과 직후 진입"
          else:
            atc_dec.hud_badge = f"{ot_lbl} 깜빡이" if phase == "pre_blink" else f"{ot_lbl} 좌측"
        elif self.atc_action == "overtake_return_right":
          if phase == "lane_change" and atc_dec.pass_through_active:
            atc_dec.hud_badge = "통과 직후 진입"
          else:
            atc_dec.hud_badge = "우측 복귀 깜빡이" if phase == "pre_blink" else "추월 후 우측 복귀"
        elif self.atc_action == "keep_right_return":
          atc_dec.hud_badge = "1차로 양보 깜빡이" if phase == "pre_blink" else "1차로 양보 →"
        elif self.atc_action == "merge_yield_left":
          atc_dec.hud_badge = "합류차 양보 깜빡이" if phase == "pre_blink" else "합류차 양보 ←"
        elif self.atc_action == "prefer_lane2_left":
          atc_dec.hud_badge = "2차로 이동 깜빡이" if phase == "pre_blink" else "2차로 이동 ←"
        else:
          act_kr = "진출" if self.atc_action.startswith("fork_") else "차로이동"
          atc_dec.hud_badge = f"ATC {side_kr} 깜빡이" if phase == "pre_blink" else f"ATC {side_kr} {act_kr}"
      elif self.atc_active_lc and self.lane_change_state == LaneChangeState.laneChangeFinishing:
        atc_dec.blinker_req = "none"
        atc_dec.blinker_req_id = 0
        phase = "finishing"
      elif self._manual_hold_active and self._manual_hold_dir in ("left", "right"):
        atc_dec.action = "manual_hold"
        atc_dec.side = self._manual_hold_dir
        atc_dec.blinker_req = self._manual_hold_dir
        atc_dec.blinker_req_id = self._manual_hold_req_id
        # Yield-only gap seeking during manual one-touch hold when blocked by adjacent/rear traffic
        traffic_hold = self.manual_blocked_reason in ("후측방 대기", "측방차량 대기", "후측방 고속접근", "후측방 근접", "후방접근 대기")
        if (
          traffic_hold
          and v_ego >= 50.0 * CV.KPH_TO_MS
          and (t - self._manual_hold_start_t) <= 3.5
          and _safe_ntune_enabled("autoOvertakeGapSeek", default=True)
        ):
          atc_dec.gap_seek_mode = "yield"
          atc_dec.gap_seek_offset_kph = -5.0
          atc_dec.hud_badge = "갭 정렬 감속"
        else:
          atc_dec.hud_badge = f"차선변경 대기 · {self.manual_blocked_reason}" if self.manual_blocked_reason else "차선변경 대기"
        phase = "manual_hold"
      elif atc_dec.manual_return_alert or atc_dec.overtake_stage == "manual_return":
        atc_dec.blinker_req = "none"
        atc_dec.blinker_req_id = 0
        phase = "manual_return"
      elif self.atc_turn_dir != LaneChangeDirection.none:
        phase = "turn"
      elif self.manual_turn_dir != LaneChangeDirection.none:
        m_side = "left" if self.manual_turn_dir == LaneChangeDirection.left else "right"
        atc_dec.active = True
        atc_dec.action = f"turn_{m_side}"
        atc_dec.side = m_side
        atc_dec.desire_type = "turn"
        atc_dec.target_speed_kph = (
          min(atc_dec.target_speed_kph, MANUAL_TURN_TARGET_KPH)
          if atc_dec.target_speed_kph > 0.0
          else MANUAL_TURN_TARGET_KPH
        )
        atc_dec.blinker_req = "none"
        atc_dec.blinker_req_id = 0
        atc_dec.hud_badge = f"교차로 {'좌회전' if m_side == 'left' else '우회전'} 보조"
        phase = "turn"
      elif atc_dec.desire_type == "turn" and atc_dec.blinker_req in ("left", "right"):
        phase = "pre_blink"
      elif atc_dec.action in ("roundabout", "uturn") and atc_dec.blinker_req in ("left", "right"):
        phase = "ready" if atc_dec.action == "roundabout" else "waiting"
      elif atc_dec.action == "toll" and atc_dec.active:
        atc_dec.blinker_req = "none"
        atc_dec.blinker_req_id = 0
        phase = "ready"
      elif atc_dec.overtake_stage == "passing":
        atc_dec.blinker_req = "none"
        atc_dec.blinker_req_id = 0
        phase = "passing"
      else:
        atc_dec.blinker_req = "none"
        atc_dec.blinker_req_id = 0
        phase = "waiting" if atc_dec.active else ("idle" if atc_dec.mode > 0 else "off")
      if publish_atc_shm:
        self.atc.publish_status(atc_dec, phase, t)
