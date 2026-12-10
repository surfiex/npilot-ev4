import math

from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.ntune import ntune_common_enabled, ntune_common_get

try:
  from openpilot.selfdrive.controls.neokii.ev4_adas_navi import read_ev4_adas_navi_shm
except Exception:
  def read_ev4_adas_navi_shm(*_args, **_kwargs):
    return None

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
  def __init__(self):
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

  def update(self, carstate, lateral_active, lane_change_prob, modeldata=None):
    v_ego_raw = float(getattr(carstate, 'vEgo', 0.0))
    v_ego = v_ego_raw if math.isfinite(v_ego_raw) else 0.0
    left_blinker = bool(getattr(carstate, 'leftBlinker', False))
    right_blinker = bool(getattr(carstate, 'rightBlinker', False))
    one_blinker = left_blinker != right_blinker
    blinker_direction = self.get_lane_change_direction(carstate) if one_blinker else LaneChangeDirection.none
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

    if not lateral_active or self.lane_change_timer > LANE_CHANGE_TIME_MAX:
      self._reset_to_off()
    else:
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
          # Initialize lane change direction to prevent UI alert flicker
          self.lane_change_direction = blinker_direction

      elif self.lane_change_state == LaneChangeState.preLaneChange:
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
        # Driver flipped blinker to opposite direction -> abort immediately
        if one_blinker and blinker_direction != self.lane_change_direction:
          self._reset_to_off()
        # Blindspot appeared before vehicle left lane (< 0.5s) -> abort back to waiting/off
        elif blindspot_detected and self.lane_change_timer < BSD_ABORT_WINDOW_SEC:
          self.lane_change_timer = 0.0
          self.lane_change_delay_timer = 0.0
          if one_blinker:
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

      elif self.lane_change_state == LaneChangeState.laneChangeFinishing:
        if one_blinker and blinker_direction != self.lane_change_direction:
          self._reset_to_off()
        else:
          self.lane_change_timer += DT_MDL
          if self.lane_change_ll_prob >= 0.99:
            self.lane_change_timer = 0.0
            self.lane_change_delay_timer = 0.0
            if one_blinker:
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
