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
    AtcDecision,
    Ev4AtcController,
    classify_blinker_inputs,
  )
except Exception:
  ATC_PRE_BLINK_MAX_WAIT_S = 4.5
  AtcDecision = None
  Ev4AtcController = None
  classify_blinker_inputs = None

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection

# Carrot-aligned thresholds for blinker auto lane change
LANE_CHANGE_SPEED_MIN = 30.0 * CV.KPH_TO_MS
LANE_CHANGE_TIME_MAX = 10.0
LANE_CHANGE_START_TIME = 0.5
BSD_HOLD_SEC = 1.0
BSD_ABORT_WINDOW_SEC = 0.5
AUTO_LANE_MIN_EDGE_DIST_M = 2.2
AUTO_LANE_MIN_EDGE_DIST_FAR_M = 2.2
AUTO_LANE_OPENING_NEAR_M = 1.6
AUTO_LANE_OPENING_FAR_M = 2.5
AUTO_LANE_OUTER_PROB_MIN = 0.35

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

  def _ev4_auto_lc_blocked(self, direction) -> bool:
    """Block ONLY automatic lane change when EV4 OEM camera sees solid/yellow line (0x161) or front-corner vehicle (0x1EA)."""
    if direction not in (LaneChangeDirection.left, LaneChangeDirection.right):
      return False
    if not ntune_common_enabled('ev4SolidLineBlock'):
      return False
    shm = read_ev4_adas_navi_shm(max_age_s=1.5)
    if not isinstance(shm, dict):
      return False
    is_left = direction == LaneChangeDirection.left
    lane_cam = shm.get("lane_cam")
    if isinstance(lane_cam, dict) and lane_cam.get("available"):
      if bool(lane_cam.get("left_solid" if is_left else "right_solid", False)):
        return True
    rr = shm.get("rear_radar")
    if isinstance(rr, dict):
      fc = rr.get("front_left" if is_left else "front_right")
      if isinstance(fc, dict) and bool(fc.get("blocking", False)):
        return True
    return False

  def _reset_to_off(self):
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
    publish_atc_shm: bool = True,
  ):
    t = time.monotonic() if now is None else float(now)
    v_ego_raw = float(getattr(carstate, 'vEgo', 0.0))
    v_ego = v_ego_raw if math.isfinite(v_ego_raw) else 0.0

    # Separate physical driver blinker from our own SPAS2 (0x16A) auto-blinker lamp echo
    hazard_active = False
    if self.enable_atc and classify_blinker_inputs is not None:
      bshm = blinker_shm if blinker_shm is not None else read_ev4_blinker_driver_shm(max_age_s=1.5)
      bc = classify_blinker_inputs(
        carstate, bshm, t,
        local_kick_dir=self._local_kick_dir,
        local_kick_until=self._local_kick_until,
      )
      hazard_active = (bc.driver_dir == "hazard")
      left_blinker = (bc.driver_dir == "left")
      right_blinker = (bc.driver_dir == "right")
    else:
      left_blinker = bool(getattr(carstate, 'leftBlinker', False))
      right_blinker = bool(getattr(carstate, 'rightBlinker', False))
      hazard_active = left_blinker and right_blinker

    one_blinker = (left_blinker != right_blinker) and not hazard_active
    blinker_direction = (
      LaneChangeDirection.left if left_blinker else LaneChangeDirection.right
    ) if one_blinker else LaneChangeDirection.none
    below_lane_change_speed = v_ego < LANE_CHANGE_SPEED_MIN

    left_bsd = bool(getattr(carstate, 'leftBlindspot', False))
    right_bsd = bool(getattr(carstate, 'rightBlindspot', False))
    bsd_hold_frames = int(round(BSD_HOLD_SEC / DT_MDL))
    if left_bsd:
      self.left_bsd_hold = bsd_hold_frames
    else:
      self.left_bsd_hold = max(0, self.left_bsd_hold - 1)
    if right_bsd:
      self.right_bsd_hold = bsd_hold_frames
    else:
      self.right_bsd_hold = max(0, self.right_bsd_hold - 1)

    if not one_blinker or blinker_direction != self.prev_blinker_direction:
      self.blinker_ignore = False
      self.next_lane_change = False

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
        overtake_cfg=overtake_cfg,
        publish_shm=False,
      )
      self.last_atc_decision = atc_dec

    self.atc_turn_dir = LaneChangeDirection.none

    if not lateral_active or hazard_active or self.lane_change_timer > LANE_CHANGE_TIME_MAX:
      if self.atc_active_lc and hazard_active and self.atc is not None:
        self.atc.notify_driver_cancel(t)
      self._reset_to_off()
    else:
      # Physical driver blinker ALWAYS cancels any active ATC maneuver immediately and takes priority
      if self.atc_active_lc and one_blinker:
        if self.atc is not None:
          self.atc.notify_driver_cancel(t)
        self._reset_to_off()

      # Carrot-style immediate cancel when driver steers opposite to active lane-change direction
      opposite_torque = (
        self.lane_change_state != LaneChangeState.off
        and steering_pressed
        and (
          (steering_torque < 0 and self.lane_change_direction == LaneChangeDirection.left) or
          (steering_torque > 0 and self.lane_change_direction == LaneChangeDirection.right)
        )
      )
      if opposite_torque:
        if self.atc_active_lc and self.atc is not None:
          self.atc.notify_driver_cancel(t)
        self._reset_to_off()
        self.blinker_ignore = True

      elif self.lane_change_state == LaneChangeState.off:
        fresh_blinker = one_blinker and (
          not self.prev_one_blinker or blinker_direction != self.prev_blinker_direction
        )
        if fresh_blinker and not below_lane_change_speed and not self.blinker_ignore:
          self.lane_change_state = LaneChangeState.preLaneChange
          self.lane_change_timer = 0.0
          self.lane_change_delay_timer = 0.0
          self.next_lane_change = False
          self.atc_active_lc = False
          # Initialize lane change direction to prevent UI alert flicker
          self.lane_change_direction = blinker_direction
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
            self._local_kick_until = max(self._local_kick_until, t + 1.8)
            self._reset_to_off()
          else:
            self._local_kick_dir = cur_side
            self._local_kick_until = t + 1.8
            self.atc_pre_blink_wait += DT_MDL
            if atc_dec.gates_clear:
              self.lane_change_delay_timer += DT_MDL
              if self.lane_change_delay_timer + 1e-6 >= self.atc_pre_blink_target:
                self.lane_change_state = LaneChangeState.laneChangeStarting
                self.lane_change_timer = 0.0
                self.lane_change_delay_timer = 0.0
        else:
          if not one_blinker or below_lane_change_speed or self.blinker_ignore:
            self._reset_to_off()
          else:
            if blinker_direction != self.lane_change_direction:
              self.lane_change_direction = blinker_direction
              self.lane_change_delay_timer = 0.0
              self.next_lane_change = False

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
            ev4_blocked = self._ev4_auto_lc_blocked(self.lane_change_direction) if auto_lane_change else False

            auto_ready = (
              auto_lane_change
              and not self.next_lane_change
              and not blindspot_detected
              and not bsd_hold_active
              and geom_available
              and not ev4_blocked
              and (self.lane_change_delay_timer + 1e-6 >= auto_delay)
            )
            manual_ready = torque_applied and not blindspot_detected

            if auto_ready or manual_ready:
              self.lane_change_state = LaneChangeState.laneChangeStarting
              self.lane_change_timer = 0.0
              self.lane_change_delay_timer = 0.0
              self.next_lane_change = False

      elif self.lane_change_state == LaneChangeState.laneChangeStarting:
        blindspot_detected = (
          (left_bsd and self.lane_change_direction == LaneChangeDirection.left) or
          (right_bsd and self.lane_change_direction == LaneChangeDirection.right)
        )
        if self.atc_active_lc:
          cur_side = "left" if self.lane_change_direction == LaneChangeDirection.left else "right"
          self._local_kick_dir = cur_side
          self._local_kick_until = t + 1.8
        # Driver flipped blinker to opposite direction -> abort immediately
        if one_blinker and blinker_direction != self.lane_change_direction:
          self._reset_to_off()
        # Blindspot appeared before vehicle left lane (< 0.5s) -> abort back to waiting/off
        elif blindspot_detected and self.lane_change_timer < BSD_ABORT_WINDOW_SEC:
          self.lane_change_timer = 0.0
          self.lane_change_delay_timer = 0.0
          if self.atc_active_lc:
            self._local_kick_until = max(self._local_kick_until, t + 1.8)
            self._reset_to_off()
          elif one_blinker:
            self.lane_change_state = LaneChangeState.preLaneChange
          else:
            self._reset_to_off()
        else:
          self.lane_change_timer += DT_MDL

          if lc_prob < 0.02 and self.lane_change_timer >= LANE_CHANGE_START_TIME and self.lane_change_ll_prob < 0.05:
            # Enter smooth 1.0s finishing phase so E2E centers the car in the new lane
            # before UseLanelines or CornerLaneCenterGuard re-engages (prevents post-LC ping-pong).
            self.lane_change_state = LaneChangeState.laneChangeFinishing
            self.lane_change_delay_timer = 0.0
            if self.atc_active_lc:
              # Stop 0x16A kick as car crosses into new lane, keep 1.8s echo mask for remaining OEM flash tail
              self._local_kick_dir = "none"
              self._local_kick_until = max(self._local_kick_until, t + 1.8)

      elif self.lane_change_state == LaneChangeState.laneChangeFinishing:
        if one_blinker and blinker_direction != self.lane_change_direction:
          self._reset_to_off()
        else:
          self.lane_change_timer += DT_MDL
          if self.lane_change_ll_prob >= 0.99:
            self.lane_change_timer = 0.0
            self.lane_change_delay_timer = 0.0
            if self.atc_active_lc:
              if self.atc is not None:
                self.atc.notify_lane_change_completed(self.atc_action, t)
              self._local_kick_until = max(self._local_kick_until, t + 1.8)
              self._reset_to_off()
            elif one_blinker:
              # Latched blinker after completing 1 lane change: require torque or fresh blinker for 2nd lane
              self.lane_change_state = LaneChangeState.preLaneChange
              self.lane_change_direction = blinker_direction
              self.next_lane_change = True
            else:
              self._reset_to_off()

    self.prev_one_blinker = one_blinker
    self.prev_blinker_direction = blinker_direction

    if self.lane_change_state == LaneChangeState.laneChangeStarting:
      self.lane_change_ll_prob = max(self.lane_change_ll_prob - 2 * DT_MDL, 0.0)
    else:
      self.lane_change_ll_prob = min(self.lane_change_ll_prob + DT_MDL, 1.0)

    self.desire = log.Desire.none
    if self.lane_change_state == LaneChangeState.laneChangeStarting:
      if self.lane_change_direction == LaneChangeDirection.left:
        self.desire = log.Desire.laneChangeLeft
      elif self.lane_change_direction == LaneChangeDirection.right:
        self.desire = log.Desire.laneChangeRight
    elif self.atc_turn_dir == LaneChangeDirection.left:
      self.desire = log.Desire.turnLeft
    elif self.atc_turn_dir == LaneChangeDirection.right:
      self.desire = log.Desire.turnRight

    # Publish authoritative ATC status SHM (for carcontroller 0x16A kick, controlsd turn blinker, and TURZX HUD)
    if self.enable_atc and self.atc is not None and atc_dec is not None:
      if self.atc_active_lc and self.lane_change_state in (LaneChangeState.preLaneChange, LaneChangeState.laneChangeStarting):
        cur_side = "left" if self.lane_change_direction == LaneChangeDirection.left else "right"
        atc_dec.blinker_req = cur_side
        atc_dec.blinker_req_id = self.atc_blinker_req_id
        phase = "pre_blink" if self.lane_change_state == LaneChangeState.preLaneChange else "lane_change"
        side_kr = "좌측" if cur_side == "left" else "우측"
        if self.atc_action == "overtake_left":
          is_fast_ot = "선제" in str(atc_dec.hud_badge or "")
          ot_lbl = "선제 추월" if is_fast_ot else "자동 추월"
          atc_dec.hud_badge = f"{ot_lbl} 깜빡이" if phase == "pre_blink" else f"{ot_lbl} 좌측"
        elif self.atc_action == "overtake_return_right":
          atc_dec.hud_badge = "우측 복귀 깜빡이" if phase == "pre_blink" else "추월 후 우측 복귀"
        else:
          act_kr = "진출" if self.atc_action.startswith("fork_") else "차로이동"
          atc_dec.hud_badge = f"ATC {side_kr} 깜빡이" if phase == "pre_blink" else f"ATC {side_kr} {act_kr}"
      elif self.atc_active_lc and self.lane_change_state == LaneChangeState.laneChangeFinishing:
        atc_dec.blinker_req = "none"
        atc_dec.blinker_req_id = 0
        phase = "finishing"
      elif self.atc_turn_dir != LaneChangeDirection.none:
        phase = "turn"
      elif atc_dec.desire_type == "turn" and atc_dec.blinker_req in ("left", "right"):
        phase = "pre_blink"
      elif atc_dec.action in ("roundabout", "uturn") and atc_dec.blinker_req in ("left", "right"):
        phase = "ready" if atc_dec.action == "roundabout" else "waiting"
      elif atc_dec.action == "toll" and atc_dec.active:
        atc_dec.blinker_req = "none"
        atc_dec.blinker_req_id = 0
        phase = "ready"
      else:
        atc_dec.blinker_req = "none"
        atc_dec.blinker_req_id = 0
        phase = "waiting" if atc_dec.active else ("idle" if atc_dec.mode > 0 else "off")
      if publish_atc_shm:
        self.atc.publish_status(atc_dec, phase, t)
