from collections import deque
import math
import numpy as np
from openpilot.cereal import log
from openpilot.common.constants import ACCELERATION_DUE_TO_GRAVITY
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.numpy_fast import clip, interp, mean
from openpilot.common.realtime import DT_CTRL, DT_MDL
from openpilot.selfdrive.controls.lib.drive_helpers import (
  CONTROL_N,
  MAX_CURVATURE,
  MAX_LATERAL_JERK,
  clamp,
  max_lateral_accel_no_roll,
)
from openpilot.selfdrive.controls.ntune import ntune_common_get
from openpilot.selfdrive.modeld.constants import ModelConstants

TRAJECTORY_SIZE = 33
ENABLE_ZORROBYTE = True


class LanePlanner:
  def __init__(self):
    self.ll_t = np.zeros((TRAJECTORY_SIZE,))
    self.ll_x = np.zeros((TRAJECTORY_SIZE,))
    self.lll_y = np.zeros((TRAJECTORY_SIZE,))
    self.rll_y = np.zeros((TRAJECTORY_SIZE,))
    self.lane_width_estimate = FirstOrderFilter(3.7, 9.95, DT_MDL)
    self.lane_width_certainty = FirstOrderFilter(1.0, 0.95, DT_MDL)
    self.lane_width = 3.7

    self.lll_prob = 0.
    self.rll_prob = 0.
    self.d_prob = 0.

    self.lll_std = 0.
    self.rll_std = 0.

    self.l_lane_change_prob = 0.
    self.r_lane_change_prob = 0.

    self.camera_offset = 0.0
    self.readings = []
    self.frame = 0

  def parse_model(self, md):
    self.camera_offset = float(ntune_common_get('cameraOffset'))
    lane_lines = md.laneLines
    if len(lane_lines) == 4 and len(lane_lines[0].t) == TRAJECTORY_SIZE:
      self.ll_t = (np.array(lane_lines[1].t) + np.array(lane_lines[2].t)) / 2
      self.ll_x = lane_lines[1].x
      self.lll_y = np.array(lane_lines[1].y) + self.camera_offset
      self.rll_y = np.array(lane_lines[2].y) + self.camera_offset
      self.lll_prob = md.laneLineProbs[1]
      self.rll_prob = md.laneLineProbs[2]
      self.lll_std = md.laneLineStds[1]
      self.rll_std = md.laneLineStds[2]

    desire_state = md.meta.desireState
    if len(desire_state):
      self.l_lane_change_prob = desire_state[log.Desire.laneChangeLeft]
      self.r_lane_change_prob = desire_state[log.Desire.laneChangeRight]

  def get_d_path(self, v_ego, path_t, path_xyz):
    l_prob, r_prob = self.lll_prob, self.rll_prob
    width_pts = self.rll_y - self.lll_y
    prob_mods = []
    for t_check in (0.0, 1.5, 3.0):
      width_at_t = interp(t_check * (v_ego + 7), self.ll_x, width_pts)
      prob_mods.append(interp(width_at_t, [4.3, 5.5], [1.0, 0.0]))
    mod = min(prob_mods)
    l_prob *= mod
    r_prob *= mod

    # openpilot 0.11.3 modelV2 outputs urban laneLineStds around 0.20~0.45 even when
    # laneLineProbs are 0.75~0.94; reject genuinely noisy/missing lines (>0.60, e.g. tight curves).
    l_std_mod = interp(self.lll_std, [0.25, 0.60], [1.0, 0.0])
    r_std_mod = interp(self.rll_std, [0.25, 0.60], [1.0, 0.0])
    l_prob *= l_std_mod
    r_prob *= r_std_mod

    if l_prob > 0.5 and r_prob > 0.5:
      self.frame += 1
      if self.frame > 20:
        self.frame = 0
        current_lane_width = clip(abs(self.rll_y[0] - self.lll_y[0]), 2.6, 3.8)
        self.readings.append(current_lane_width)
        self.lane_width = mean(self.readings)
        if len(self.readings) >= 30:
          self.readings.pop(0)

    clipped_lane_width = min(4.0, self.lane_width)
    path_from_left_lane = self.lll_y + clipped_lane_width / 2.0
    path_from_right_lane = self.rll_y - clipped_lane_width / 2.0

    self.d_prob = l_prob + r_prob - l_prob * r_prob
    if self.d_prob > 0.65:
      self.d_prob = min(self.d_prob * 1.3, 1.0)

    lane_path_y = (l_prob * path_from_left_lane + r_prob * path_from_right_lane) / (l_prob + r_prob + 0.0001)
    ll_x = np.asarray(self.ll_x, dtype=np.float64)
    if (len(ll_x) == len(lane_path_y) and len(ll_x) >= 2 and
        np.all(np.isfinite(ll_x)) and np.all(np.isfinite(lane_path_y)) and
        float(ll_x[-1]) > float(ll_x[0]) + 1.0):
      # Interpolate lane path directly against forward X (ModelConstants.X_IDXS) instead of
      # ll_t, which saturates to 10.0s during braking/low-speed and teleports d_path_xyz[-1]
      # to 192m ahead (3~42m cliff). Clamping plan_x monotonically also prevents stop-noise rollback.
      plan_x = np.asarray(path_xyz[:, 0], dtype=np.float64)
      plan_x_mono = np.maximum.accumulate(np.maximum(np.where(np.isfinite(plan_x), plan_x, 0.0), 0.0))
      lane_path_y_interp = np.interp(plan_x_mono, ll_x, lane_path_y)
      path_xyz[:, 1] = self.d_prob * lane_path_y_interp + (1.0 - self.d_prob) * path_xyz[:, 1]
    else:
      safe_idxs = np.isfinite(self.ll_t)
      if safe_idxs[0]:
        t_valid = self.ll_t[safe_idxs]
        y_valid = lane_path_y[safe_idxs]
        keep = np.ones(len(t_valid), dtype=bool)
        if len(t_valid) > 1:
          keep[1:] = np.diff(t_valid) > 1e-4
        lane_path_y_interp = np.interp(path_t, t_valid[keep], y_valid[keep])
        path_xyz[:, 1] = self.d_prob * lane_path_y_interp + (1.0 - self.d_prob) * path_xyz[:, 1]
    return path_xyz

  @staticmethod
  def get_lag_adjusted_curvature(v_ego, psis, curvatures, distances, roll, lateralDelay,
                                 prev_curvature=None, apply_path_factor=True):
    if len(psis) != CONTROL_N:
      psis = [0.0] * CONTROL_N
      curvatures = [0.0] * CONTROL_N
      distances = [0.0] * CONTROL_N
    v_ego_eff = max(4.0, float(v_ego))

    path_factor = ntune_common_get('pathFactor') if apply_path_factor else 1.0

    current_curvature_desired = curvatures[0]
    psi = interp(lateralDelay, ModelConstants.T_IDXS[:CONTROL_N], psis)
    distance = max(interp(lateralDelay, ModelConstants.T_IDXS[:CONTROL_N], distances), 0.5)
    average_curvature_desired = psi / distance
    desired_curvature = 2 * average_curvature_desired - current_curvature_desired

    anchor_curvature = current_curvature_desired if prev_curvature is None else float(prev_curvature)
    max_curvature_rate = MAX_LATERAL_JERK / (v_ego_eff ** 2)
    new_curvature = clip(desired_curvature * path_factor,
                         anchor_curvature - max_curvature_rate * DT_MDL,
                         anchor_curvature + max_curvature_rate * DT_MDL)

    roll_compensation = roll * ACCELERATION_DUE_TO_GRAVITY
    lat_accel_limit = max_lateral_accel_no_roll(v_ego_eff)
    max_lat_accel = lat_accel_limit + roll_compensation
    min_lat_accel = -lat_accel_limit + roll_compensation
    new_curvature, limited_accel = clamp(new_curvature, min_lat_accel / v_ego_eff ** 2, max_lat_accel / v_ego_eff ** 2)

    new_curvature, limited_max_curv = clamp(new_curvature, -MAX_CURVATURE, MAX_CURVATURE)
    return float(new_curvature), limited_accel or limited_max_curv


def turn_back_end(px_arr: np.ndarray, py_arr: np.ndarray, step_min: float = 0.5) -> int | None:
  """Return last index before a tight (>90 deg) ramp path turns back in x, or None."""
  n = min(len(px_arr), len(py_arr))
  if n < 3:
    return None
  dx = np.diff(px_arr[:n])
  dy = np.diff(py_arr[:n])
  idx = np.flatnonzero(dx <= 0.0)
  if idx.size == 0:
    return None
  k = int(idx[0])
  if k < 1 or (k + 1) >= n:
    return None
  back = float(dx[k])
  side = float(dy[k])
  before = float(dx[k - 1])
  before_side = float(dy[k - 1])
  if not (
    math.hypot(back, side) >= step_min
    and abs(side) >= -back
    and abs(before_side) >= before
    and (side * before_side) > 0.0
  ):
    return None
  return k


class CornerLaneCenterGuard:
  """Near-field (x=0 + short 0.45s preview) E2E lane-centering and road-edge curvature guard.

  Runs in E2E mode (UseLanelines=OFF) to:
    1) Gently nudge the car back toward the desired lane position (`cameraOffset`) on straight
       roads whenever lateral drift exceeds `e2eStraightDeadzone` (default 0.15 m), using
       critically-damped straight gains and a soft straight curvature cap so pure E2E feel stays
       smooth without steering chatter.
    2) Strongly prevent inside-curb / wall cutting on IC loops and tight city curves using
       x=0 + 0.45 s proactive lookahead and physical lane-line / road-edge repulsion.
  User `cameraOffset` shifts only the desired centering target; physical lane-line and road-edge
  safety margins always reference unshifted true measurements.
  """

  MIN_SPEED_MS = 2.2                     # ~8 km/h (covers slow city right/left turns next to curbs)
  CURVE_ACTIVATE_CURV = 0.0030           # 1/m (R <= 333 m)
  CURVE_BLEND_BP = (0.0030, 0.0070)      # geometric curvature blend (tight/urban turns)
  CURVE_LAT_ACCEL_BLEND_BP = (0.65, 1.55) # m/s^2 lateral-accel blend (catches 70-100 km/h highway curves at entry; 0 on straights <=0.35 m/s^2)
  CURVE_DEADZONE_M = 0.05                # m tight curve deadzone (keeps car centered without micro-chatter via C1 soft band)
  STRAIGHT_DEADZONE_M = 0.15             # m default deadzone on straight E2E (user-tunable 0.05..0.35 m)
  DEADZONE_SOFT_BAND_M = 0.12            # m C1 quadratic ramp past deadzone to eliminate chatter even at 0.05 m
  LINE_PROB_BP = (0.35, 0.70)
  CURVE_LINE_PROB_BP = (0.28, 0.65)      # slightly wider curve probability floor to prevent sharp-corner dropouts
  LINE_STD_BP = (0.25, 0.65)
  CURVE_LINE_STD_BP = (0.35, 0.95)       # perspective lane std widens on sharp curves; prevents guard cutout mid-apex
  BARRIER_PROB_BP = (0.25, 0.65)         # wider prob/std envelope for close-range physical curb/line barrier
  BARRIER_STD_BP = (0.35, 0.95)
  WIDTH_VALID_BP = (2.2, 2.5, 4.5, 5.2)
  STRAIGHT_LINE_BARRIER_M = 1.12         # m from car center on straights (battle-tested zero-ping-pong on 2.8~3.0 m Korean lanes)
  LINE_BARRIER_M = 1.24                  # m from car center on curves (~0.31 m outside EV4 0.93 m half-width; auto-capped at 0.40*width)
  STRAIGHT_EDGE_MARGIN_M = 1.30          # m from car center on straights (~0.37 m outside EV4 tire)
  EDGE_MARGIN_M = 1.38                   # m from car center on curves (~0.45 m outside EV4 tire; auto-narrowed on tight streets)
  EDGE_STD_MAX = 1.4
  CURB_ADJ_LANE_GAP_M = 1.90             # m roadEdge-to-laneLine gap above which an adjacent lane exists (do not block low-speed manual LC)
  CURB_TURN_MIN_CURV = 0.010             # 1/m (R <= 100 m) sharp turn curvature where inside line barrier stays active despite wide roadEdge
  INTERSECTION_LEFT_TURN_CURV = 0.020    # 1/m (R <= 50 m) 4-way intersection left turn: ignore painted guide/crossing lines
  INTERSECTION_SHARP_CURV_BP = (0.025, 0.040)  # 1/m (R = 40..25 m) sharp urban intersection turn (even after blinker cancels)
  INTERSECTION_SHARP_MAX_SPEED_MS = 10.5 # m/s (~38 km/h)
  INTERSECTION_EDGE_STD_MAX = 0.75       # tighter roadEdge std inside intersections so only genuine physical curbs/medians fire
  EDGE_MIN_SPAN_M = 2.8
  WHEELBASE_OFFTRACK_COEFF = 0.5 * (2.82 ** 2)  # EV4 2.82 m rear-axle off-tracking: 0.5 * L^2 * |curv|
  WHEELBASE_OFFTRACK_MAX_M = 0.20        # m max extra inside curb margin on tight turns
  LOOKAHEAD_TIME_S = 0.50                # s proactive lookahead on curves (catches apex-cutting without far-field curve projection noise)
  LOOKAHEAD_MIN_X_M = 4.0                # m
  LOOKAHEAD_MAX_X_M = 12.0               # m
  LOOKAHEAD_WEIGHT = 0.40                # max blend weight of proactive lookahead error (scaled smoothly by curve_blend)
  LOOKAHEAD_MAX_ERR_M = 0.95             # m clamp on lookahead deviation
  HEADING_LEAD_GAIN_M = 6.0              # m/rad proactive heading pre-damping when nose points toward curve inside
  HEADING_LEAD_MAX_M = 0.35              # m clamp on heading lead term
  POST_LC_RAMP_S = 2.5                   # s smooth ramp after lane change to prevent overshoot ping-pong
  POST_LC_STRAIGHT_CURVE_BLEND_MAX = 0.30 # straight/mild-bend threshold where post-LC painted-line barrier is quadratically softened
  K_P = 1.10                             # (m/s^2)/m curve & physical-barrier centering stiffness
  K_D = 1.05                             # (m/s^2)/(m/s) critically-damped landing brake (capped far off-center so recovery never collapses)
  CURVE_K_I = 0.34                       # (m/s^2)/(m*s) conditional curve-only leaky integrator cancelling E2E steady-state apex bias
  MAX_I_LAT_ACCEL = 0.75                 # m/s^2 max steady-state integrator trim (anti-windup bounded)
  I_DECAY_TAU_S = 0.55                   # s decay when exiting curve or straight
  I_CROSS_DECAY_TAU_S = 0.10             # s fast decay when crossing past lane center to outside
  I_HOLD_LEAK_TAU_S = 4.0                # s gentle leak while holding dead center on long curves
  STRAIGHT_K_P = 0.45                    # (m/s^2)/m gentle straight-road centering trim (high phase margin, zero ping-pong)
  STRAIGHT_K_D = 0.55                    # (m/s^2)/(m/s) overdamped straight return
  STRAIGHT_V_EFF_MIN = 9.0               # m/s (~32 km/h) prevents 1/v^2 low-speed gain explosion on normal city roads
  CURVE_V_EFF_MIN = 6.0                  # m/s (~22 km/h) responsive curve centering on urban bends
  BARRIER_V_EFF_MIN = 4.0                # m/s (~14 km/h) strong curb-saving authority during real low-speed curb cutting
  STRAIGHT_MAX_CURV_RATE = 0.0022        # (1/m)/s (~5.0 deg/s EV4) eliminates steering jitter / ping-pong
  CURVE_MAX_CURV_RATE = 0.0145           # (1/m)/s (~33 deg/s EV4) keeps pace with curve entry before MDPS lag builds
  BARRIER_MAX_CURV_RATE = 0.0185         # (1/m)/s (~42 deg/s EV4) crisp response during genuine curb/line intrusion
  ANTI_REVERSAL_MIN_CURV = 0.0015        # 1/m (~3.4 deg EV4) never fight E2E turn direction unless severe wall intrusion
  MAX_CURV_SPEED_BP = (3.5, 10.0, 15.0, 25.0)
  MAX_CURV_VALS = (0.0052, 0.0045, 0.0036, 0.0020)
  INSIDE_CUT_MAX_CURV_VALS = (0.0120, 0.0086, 0.0065, 0.0040)
  STRAIGHT_MAX_CURV_BP = (3.5, 10.0, 18.0, 28.0)
  STRAIGHT_MAX_CURV_VALS = (0.0011, 0.0009, 0.0007, 0.0005)
  # ej Centering Guards (boundary-jump geometry suppression & straight entry hold/ramp)
  GEOM_JUMP_WINDOW_S = 0.32              # s sliding window for camera lane-boundary jump detection
  GEOM_SUPPRESS_S = 1.00                 # s non-barrier centering holdoff after a boundary jump
  GEOM_RECOVER_STABLE_S = 0.20           # s stable width & offset required before resuming centering
  GEOM_JUMP_CENTER_MIN_M = 0.18          # m minimum center jump to inspect
  GEOM_JUMP_WIDTH_M = 0.25               # m width jump triggering suppression
  GEOM_JUMP_LARGE_M = 0.65               # m absolute center jump triggering suppression even at high prob
  GEOM_JUMP_WEAK_M = 0.40                # m center jump threshold when line prob < 0.80
  GEOM_JUMP_PATH_MAX_M = 0.18            # m max model-path motion confirming jump is a vision artifact
  GEOM_STABLE_WIDTH_PTP_M = 0.22         # m max width ptp during recovery window
  GEOM_STABLE_CENTER_PTP_M = 0.16        # m max center ptp during recovery window
  STRAIGHT_ENTRY_HOLD_S = 0.20           # s sustained same-side drift required on straight before ramp
  STRAIGHT_ENTRY_RAMP_S = 0.20           # s smoothstep ramp 0->1 after straight entry hold
  AVOIDANCE_MIN_SHIFT_M = 0.22           # m model path shift away from obstacle preserving E2E avoidance

  def __init__(self, dt: float = DT_CTRL):
    self.dt = dt
    self.est_lane_width = FirstOrderFilter(3.4, 5.0, dt)
    self.err_filter = FirstOrderFilter(0.0, 0.12, dt)
    self.derr_filter = FirstOrderFilter(0.0, 0.12, dt)
    self.out_filter = FirstOrderFilter(0.0, 0.08, dt)
    self._prev_err = 0.0
    self._prev_out = 0.0
    self._prev_raw_l_y0: float | None = None
    self._prev_raw_r_y0: float | None = None
    self._lc_ramp = 1.0
    self._shyness_eff = 0.0
    self._md_obj = None
    self._md_frame = None
    self._md_inputs = None
    # ej Centering Guard state (boundary jump suppression & straight entry hold)
    self._sim_t: float = 0.0
    self._geom_hist: deque[tuple[float, float, float, float, float]] = deque(maxlen=40)  # (t, ctr, w, path_y0, min_p)
    self._geom_suppress_until: float = 0.0
    self._geom_stable_hist: deque[tuple[float, float, float]] = deque(maxlen=25)  # (t, ctr, w)
    self._straight_hold_sign: int = 0
    self._straight_hold_s: float = 0.0
    self.geom_suppressed: bool = False
    self.avoidance_active: bool = False
    # Curve-only outward leaky integrator state (m/s^2) & saturation flag for anti-windup
    self._i_lat_accel: float = 0.0
    self._last_sat_sign: int = 0

  def _model_inputs(self, model_v2):
    """Parse Cap'n Proto modelV2 once per model frame (20 Hz) instead of every 100 Hz control tick."""
    frame_id = getattr(model_v2, 'frameId', None)
    if model_v2 is self._md_obj and frame_id == self._md_frame:
      return self._md_inputs
    inputs = self._parse_model(model_v2)
    # Hold a reference so the object id can never be recycled for a different frame
    self._md_obj = model_v2
    self._md_frame = frame_id
    self._md_inputs = inputs
    return inputs

  @staticmethod
  def _parse_model(model_v2):
    lane_lines = getattr(model_v2, 'laneLines', None)
    lane_probs = getattr(model_v2, 'laneLineProbs', None)
    lane_stds = getattr(model_v2, 'laneLineStds', None)
    if not lane_lines or len(lane_lines) < 3 or not lane_probs or len(lane_probs) < 3 or not lane_stds or len(lane_stds) < 3:
      return None
    l_line = lane_lines[1]
    r_line = lane_lines[2]
    l_ys = l_line.y
    r_ys = r_line.y
    if len(l_ys) < 1 or len(r_ys) < 1:
      return None
    vals = (float(l_ys[0]), float(r_ys[0]), float(lane_probs[1]), float(lane_probs[2]),
            float(lane_stds[1]), float(lane_stds[2]))
    if not all(math.isfinite(v) for v in vals):
      return None

    edges = None
    road_edges = getattr(model_v2, 'roadEdges', None)
    edge_stds = getattr(model_v2, 'roadEdgeStds', None)
    if road_edges and len(road_edges) >= 2 and edge_stds and len(edge_stds) >= 2:
      if len(road_edges[0].y) >= 1 and len(road_edges[1].y) >= 1:
        e = (float(road_edges[0].y[0]), float(road_edges[1].y[0]), float(edge_stds[0]), float(edge_stds[1]))
        if all(math.isfinite(v) for v in e):
          edges = e

    look = None
    pos = getattr(model_v2, 'position', None)
    pos_x = getattr(pos, 'x', None) if pos is not None else None
    pos_y = getattr(pos, 'y', None) if pos is not None else None
    ll_x = getattr(l_line, 'x', None)
    if (pos_x is not None and pos_y is not None and ll_x is not None and
        len(pos_x) >= 12 and len(pos_y) == len(pos_x) and
        len(ll_x) >= 12 and len(l_ys) == len(ll_x) and len(r_ys) == len(ll_x)):
      n_p = min(18, len(pos_x))
      n_l = min(18, len(ll_x))
      # Cap'n Proto _DynamicListReader does not support slice indexing; index elements explicitly.
      px_arr = np.fromiter((pos_x[i] for i in range(n_p)), dtype=float, count=n_p)
      py_arr = np.fromiter((pos_y[i] for i in range(n_p)), dtype=float, count=n_p)
      lx_arr = np.fromiter((ll_x[i] for i in range(n_l)), dtype=float, count=n_l)
      l_ya_arr = np.fromiter((l_ys[i] for i in range(n_l)), dtype=float, count=n_l)
      r_ya_arr = np.fromiter((r_ys[i] for i in range(n_l)), dtype=float, count=n_l)
      if all(np.all(np.isfinite(a)) for a in (px_arr, py_arr, lx_arr, l_ya_arr, r_ya_arr)):
        tb = turn_back_end(px_arr, py_arr)
        if tb is not None:
          px_arr = px_arr[:tb + 1]
          py_arr = py_arr[:tb + 1]
        px_mono = np.maximum.accumulate(np.maximum(px_arr, 0.0))
        lx_mono = np.maximum.accumulate(np.maximum(lx_arr, 0.0))
        look = (px_mono, py_arr, lx_mono, l_ya_arr, r_ya_arr)
    lane_geom = None
    if look is not None and float(look[2][-1]) >= 14.0:
      _, _, lx_m, l_ya, r_ya = look
      h = 7.0
      l0 = float(np.interp(0.0, lx_m, l_ya))
      r0 = float(np.interp(0.0, lx_m, r_ya))
      l1 = float(np.interp(h, lx_m, l_ya))
      r1 = float(np.interp(h, lx_m, r_ya))
      l2 = float(np.interp(2.0 * h, lx_m, l_ya))
      r2 = float(np.interp(2.0 * h, lx_m, r_ya))
      w_0, w_1, w_2 = (r0 - l0), (r1 - l1), (r2 - l2)
      if 2.2 <= w_0 <= 5.2 and 2.2 <= w_1 <= 5.2 and 2.2 <= w_2 <= 5.2:
        c0 = 0.5 * (l0 + r0)
        c1 = 0.5 * (l1 + r1)
        c2 = 0.5 * (l2 + r2)
        lk = float(clip((c2 - 2.0 * c1 + c0) / (h * h), -0.03, 0.03))
        lpsi = float(clip((-3.0 * c0 + 4.0 * c1 - c2) / (2.0 * h), -0.15, 0.15))
        if math.isfinite(lk) and math.isfinite(lpsi):
          lane_geom = (lk, lpsi)
    return vals, edges, look, lane_geom

  def reset(self):
    self.err_filter.x = 0.0
    self.derr_filter.x = 0.0
    self.out_filter.x = 0.0
    self._prev_err = 0.0
    self._prev_out = 0.0
    self._prev_raw_l_y0 = None
    self._prev_raw_r_y0 = None
    self._lc_ramp = 1.0
    self._shyness_eff = 0.0
    self._geom_hist.clear()
    self._geom_suppress_until = 0.0
    self._geom_stable_hist.clear()
    self._straight_hold_sign = 0
    self._straight_hold_s = 0.0
    self.geom_suppressed = False
    self.avoidance_active = False
    self._i_lat_accel = 0.0
    self._last_sat_sign = 0

  def _update_boundary_jump_guard(
    self,
    *,
    both_lines: bool,
    raw_center: float,
    width_m: float,
    path_y0: float,
    min_prob: float,
    in_curve: bool = False,
  ) -> bool:
    """Return True when lane geometry is usable; False when a 320 ms camera boundary jump suppresses centering."""
    t = self._sim_t
    if in_curve:
      # On genuine curves, perspective lane-width breathing + ego-frame path_y0≈0 causes false 1 Hz
      # suppression toggles that saw the wheel back and forth. Keep jump suppression for straight/mild roads.
      self._geom_hist.clear()
      self._geom_stable_hist.clear()
      self._geom_suppress_until = 0.0
      self.geom_suppressed = False
      return True
    if not both_lines or not (2.2 <= width_m <= 5.2):
      self._geom_stable_hist.clear()
      self.geom_suppressed = t < self._geom_suppress_until
      return not self.geom_suppressed

    while self._geom_hist and (t - self._geom_hist[0][0]) > self.GEOM_JUMP_WINDOW_S:
      self._geom_hist.popleft()

    jumped = False
    for _, prev_ctr, prev_w, prev_py, _ in self._geom_hist:
      d_ctr = abs(raw_center - prev_ctr)
      if d_ctr < self.GEOM_JUMP_CENTER_MIN_M:
        continue
      d_path = abs(path_y0 - prev_py)
      if d_path > self.GEOM_JUMP_PATH_MAX_M:
        continue
      d_w = abs(width_m - prev_w)
      if (
        d_w >= self.GEOM_JUMP_WIDTH_M
        or d_ctr >= self.GEOM_JUMP_LARGE_M
        or (min_prob < 0.80 and d_ctr >= self.GEOM_JUMP_WEAK_M)
      ):
        jumped = True
        break

    self._geom_hist.append((t, raw_center, width_m, path_y0, min_prob))
    if jumped:
      self._geom_suppress_until = t + self.GEOM_SUPPRESS_S
      self._geom_hist.clear()
      self._geom_stable_hist.clear()
      self.geom_suppressed = True
      return False

    if t < self._geom_suppress_until:
      self._geom_stable_hist.clear()
      self.geom_suppressed = True
      return False

    if self.geom_suppressed:
      if 2.5 <= width_m <= 4.7:
        self._geom_stable_hist.append((t, raw_center, width_m))
        while self._geom_stable_hist and (t - self._geom_stable_hist[0][0]) > (self.GEOM_RECOVER_STABLE_S + 0.05):
          self._geom_stable_hist.popleft()
        span = self._geom_stable_hist[-1][0] - self._geom_stable_hist[0][0]
        if span >= self.GEOM_RECOVER_STABLE_S and len(self._geom_stable_hist) >= 3:
          ctrs = [s[1] for s in self._geom_stable_hist]
          ws = [s[2] for s in self._geom_stable_hist]
          if (max(ws) - min(ws)) <= self.GEOM_STABLE_WIDTH_PTP_M and (max(ctrs) - min(ctrs)) <= self.GEOM_STABLE_CENTER_PTP_M:
            self.geom_suppressed = False
            self._geom_stable_hist.clear()
      else:
        self._geom_stable_hist.clear()
      return not self.geom_suppressed

    return True

  def _update_straight_entry_scale(self, raw_center: float, deadzone: float, active_straight: bool) -> float:
    """Require sustained same-side drift on straight roads before smoothly ramping non-barrier centering."""
    if not active_straight:
      self._straight_hold_sign = 0
      self._straight_hold_s = 0.0
      return 1.0
    abs_err = abs(raw_center)
    sign = 1 if raw_center > 0.0 else (-1 if raw_center < 0.0 else 0)
    if sign == 0 or abs_err < 0.5 * deadzone or (self._straight_hold_sign != 0 and sign != self._straight_hold_sign):
      self._straight_hold_sign = 0
      self._straight_hold_s = 0.0
      return 0.0
    if abs_err >= deadzone:
      self._straight_hold_sign = sign
      self._straight_hold_s += self.dt
    elif self._straight_hold_sign != 0:
      self._straight_hold_s += self.dt
    else:
      return 0.0
    if self._straight_hold_s < self.STRAIGHT_ENTRY_HOLD_S:
      return 0.0
    u = float(clip((self._straight_hold_s - self.STRAIGHT_ENTRY_HOLD_S) / max(self.STRAIGHT_ENTRY_RAMP_S, 1e-3), 0.0, 1.0))
    return u * u * (3.0 - 2.0 * u)

  def _decay(self) -> float:
    self.err_filter.update(0.0)
    self.derr_filter.update(0.0)
    self._prev_err = float(self.err_filter.x)
    self._shyness_eff = 0.0
    self._straight_hold_sign = 0
    self._straight_hold_s = 0.0
    self.avoidance_active = False
    self._i_lat_accel = 0.0
    self._last_sat_sign = 0
    out = float(self.out_filter.update(0.0))
    self._prev_out = out
    return out

  def update(self, active: bool, v_ego: float, e2e_curv: float, model_v2,
             lane_changing: bool = False, camera_offset: float | None = None,
             center_gain: float | None = None, straight_deadzone: float | None = None,
             shyness_offset_m: float = 0.0, inside_curb_only_side: str = "none",
             avoidance_side: int = 0, turn_desire_active: bool = False) -> float:
    self._sim_t += self.dt
    curb_side = inside_curb_only_side if inside_curb_only_side in ("left", "right") else "none"
    if lane_changing and curb_side == "none":
      self._lc_ramp = 0.0
      self._prev_raw_l_y0 = None
      self._prev_raw_r_y0 = None
      return self._decay()
    if not active or v_ego < self.MIN_SPEED_MS or not math.isfinite(e2e_curv):
      if not active:
        self.reset()
        return 0.0
      return self._decay()

    if center_gain is None:
      try:
        gain = float(ntune_common_get('e2eLaneCenterGain'))
      except Exception:
        gain = 1.0
    else:
      gain = float(center_gain)
    if not math.isfinite(gain):
      gain = 1.0
    gain = float(clip(gain, 0.0, 1.5))
    if gain <= 0.01:
      return self._decay()

    if straight_deadzone is None:
      try:
        dz_straight = float(ntune_common_get('e2eStraightDeadzone'))
      except Exception:
        dz_straight = self.STRAIGHT_DEADZONE_M
    else:
      dz_straight = float(straight_deadzone)
    if not math.isfinite(dz_straight):
      dz_straight = self.STRAIGHT_DEADZONE_M
    dz_straight = float(clip(dz_straight, 0.05, 0.35))

    if self._lc_ramp < 1.0:
      self._lc_ramp = min(1.0, self._lc_ramp + self.dt / self.POST_LC_RAMP_S)

    md_inputs = self._model_inputs(model_v2)
    if md_inputs is None:
      return self._decay()
    (raw_l_y0, raw_r_y0, l_p, r_p, l_std, r_std), md_edges, md_look, md_geom = md_inputs

    cam_off = float(ntune_common_get('cameraOffset')) if camera_offset is None else float(camera_offset)
    if not math.isfinite(cam_off):
      cam_off = 0.0
    cam_off = float(clip(cam_off, -0.25, 0.25))
    # Smooth Adjacent Vehicle Lateral Shyness (-0.25..+0.25m, raw barrier/edge guard below stays unshifted!)
    raw_shy = float(shyness_offset_m) if math.isfinite(float(shyness_offset_m)) else 0.0
    raw_shy = float(clip(raw_shy, -0.25, 0.25))
    if not hasattr(self, '_shyness_eff'):
      self._shyness_eff = 0.0
    shy_alpha = self.dt / (0.40 + self.dt)
    self._shyness_eff += shy_alpha * (raw_shy - self._shyness_eff)
    if abs(self._shyness_eff) < 1e-4 and abs(raw_shy) < 1e-4:
      self._shyness_eff = 0.0
    eff_off = float(clip(cam_off + self._shyness_eff, -0.35, 0.35))
    l_y0 = raw_l_y0 + eff_off
    r_y0 = raw_r_y0 + eff_off

    w0 = raw_r_y0 - raw_l_y0
    # Compute curve_blend from BOTH geometric curvature and highway lateral accel (v^2 * |k|),
    # including near-field lane centerline curvature so 40-100 km/h bends wake up right at entry.
    eff_curv_geom = abs(e2e_curv)
    if md_geom is not None and l_p >= 0.50 and r_p >= 0.50 and 2.4 <= w0 <= 4.5:
      lane_k_raw = md_geom[0]
      if (lane_k_raw * e2e_curv) >= 0.0 or (abs(e2e_curv) < 0.0012 and abs(lane_k_raw) >= 0.0020):
        eff_curv_geom = max(eff_curv_geom, min(abs(lane_k_raw), abs(e2e_curv) + 0.0025))
    curv_blend_geom = float(interp(eff_curv_geom, self.CURVE_BLEND_BP, [0.0, 1.0]))
    a_lat_curve = (float(v_ego) ** 2) * eff_curv_geom
    curv_blend_alat = float(interp(a_lat_curve, self.CURVE_LAT_ACCEL_BLEND_BP, [0.0, 1.0]))
    curve_blend = max(curv_blend_geom, curv_blend_alat)

    # Curve-adaptive probability & std envelopes prevent sharp-corner dropouts when perspective widens std.
    p_lo = self.LINE_PROB_BP[0] + curve_blend * (self.CURVE_LINE_PROB_BP[0] - self.LINE_PROB_BP[0])
    p_hi = self.LINE_PROB_BP[1] + curve_blend * (self.CURVE_LINE_PROB_BP[1] - self.LINE_PROB_BP[1])
    s_lo = self.LINE_STD_BP[0] + curve_blend * (self.CURVE_LINE_STD_BP[0] - self.LINE_STD_BP[0])
    s_hi = self.LINE_STD_BP[1] + curve_blend * (self.CURVE_LINE_STD_BP[1] - self.LINE_STD_BP[1])
    w_l = float(interp(l_p, (p_lo, p_hi), [0.0, 1.0]) * interp(l_std, (s_lo, s_hi), [1.0, 0.0]))
    w_r = float(interp(r_p, (p_lo, p_hi), [0.0, 1.0]) * interp(r_std, (s_lo, s_hi), [1.0, 0.0]))
    w_l_bar = float(interp(l_p, self.BARRIER_PROB_BP, [0.0, 1.0]) * interp(l_std, self.BARRIER_STD_BP, [1.0, 0.0]))
    w_r_bar = float(interp(r_p, self.BARRIER_PROB_BP, [0.0, 1.0]) * interp(r_std, self.BARRIER_STD_BP, [1.0, 0.0]))

    if w_l > 0.7 and w_r > 0.7 and 2.7 <= w0 <= 4.0:
      self.est_lane_width.update(w0)
    est_w = float(clip(self.est_lane_width.x, 2.8, 3.8))
    eff_w_now = float(clip(w0, 2.7, 3.8)) if (w_l > 0.5 and w_r > 0.5 and 2.5 <= w0 <= 4.3) else est_w

    lane_err = 0.0
    lane_conf = 0.0
    single_w_min = 0.35 - 0.10 * curve_blend
    if curb_side == "none":
      if w_l > 0.25 and w_r > 0.25:
        w_width = float(interp(w0, self.WIDTH_VALID_BP, [0.0, 1.0, 1.0, 0.0]))
        if w_width > 0.0:
          lane_err = 0.5 * (l_y0 + r_y0)
          lane_conf = min(1.0, 0.5 * (w_l + w_r) + 0.25) * w_width
      elif max(w_l, w_r) > single_w_min:
        # Single strong line (prioritize inside line on tight curves when outer line fades)
        use_right = (w_r >= single_w_min) if (e2e_curv > 0.003 and w_r >= single_w_min) else (
          False if (e2e_curv < -0.003 and w_l >= single_w_min) else (w_r >= w_l)
        )
        if use_right:
          lane_err = r_y0 - 0.5 * est_w
          lane_conf = 0.85 * w_r
        else:
          lane_err = l_y0 + 0.5 * est_w
          lane_conf = 0.85 * w_l

    if curb_side == "none" and curve_blend > 0.0 and lane_conf > 0.2 and md_look is not None:
      px_mono, py_arr, lx_mono, l_ya_arr, r_ya_arr = md_look
      x_look = float(clip(float(v_ego) * self.LOOKAHEAD_TIME_S, self.LOOKAHEAD_MIN_X_M, self.LOOKAHEAD_MAX_X_M))
      if float(px_mono[-1]) >= x_look and float(lx_mono[-1]) >= x_look:
        path_y_a = float(np.interp(x_look, px_mono, py_arr))
        l_ya = float(np.interp(x_look, lx_mono, l_ya_arr)) + cam_off
        r_ya = float(np.interp(x_look, lx_mono, r_ya_arr)) + cam_off
        if all(math.isfinite(val) for val in (path_y_a, l_ya, r_ya)):
          wa = r_ya - l_ya
          ahead_err = None
          if w_l > 0.25 and w_r > 0.25 and 2.4 <= wa <= 4.6:
            ahead_err = 0.5 * (l_ya + r_ya) - path_y_a
          elif max(w_l, w_r) > single_w_min:
            lane_ctr_a = (r_ya - 0.5 * est_w) if w_r >= w_l else (l_ya + 0.5 * est_w)
            ahead_err = lane_ctr_a - path_y_a
          if ahead_err is not None and math.isfinite(ahead_err):
            ahead_err = float(clip(ahead_err, -self.LOOKAHEAD_MAX_ERR_M, self.LOOKAHEAD_MAX_ERR_M))
            # Ignore lookahead when it contradicts a real near-field drift (e.g. intersection turn)
            if abs(lane_err) < 0.08 or (ahead_err * lane_err) >= 0.0:
              la_w = self.LOOKAHEAD_WEIGHT * curve_blend
              lane_err = (1.0 - la_w) * lane_err + la_w * ahead_err

    # Proactive curve-entry heading pre-damping: when nose already points toward the inside of a curve,
    # apply outward lead error BEFORE x=0 drifts 50+ cm into the painted line (never reinforces inside cut).
    if curb_side == "none" and curve_blend >= 0.15 and lane_conf >= 0.45 and md_geom is not None:
      lane_psi = md_geom[1]
      inward_heading = (e2e_curv > 0.0 and lane_psi < -0.005) or (e2e_curv < 0.0 and lane_psi > 0.005)
      if inward_heading:
        heading_err = float(clip(lane_psi * self.HEADING_LEAD_GAIN_M, -self.HEADING_LEAD_MAX_M, self.HEADING_LEAD_MAX_M)) * curve_blend
        if abs(lane_err) < 0.10 or (heading_err * lane_err) >= 0.0:
          lane_err += heading_err

    # Width-adaptive physical lane-boundary & rear-wheel off-tracking margins (never weakened by cameraOffset).
    # On straights (curve_blend=0), keep exact battle-tested 1.12 m / 1.30 m margins for zero ping-pong;
    # on real curves, widen to 1.24 m / 1.38 m and add EV4 rear-axle off-tracking strictly to the INSIDE margin.
    base_line_target = self.STRAIGHT_LINE_BARRIER_M + curve_blend * (self.LINE_BARRIER_M - self.STRAIGHT_LINE_BARRIER_M)
    base_line_barrier = min(base_line_target, 0.40 * eff_w_now)
    offtrack_m = float(clip(self.WHEELBASE_OFFTRACK_COEFF * abs(e2e_curv), 0.0, self.WHEELBASE_OFFTRACK_MAX_M)) * curve_blend
    line_offtrack_m = 0.75 * offtrack_m
    right_barrier_m = base_line_barrier + (line_offtrack_m if (e2e_curv > 0.0 or curb_side == "right") else 0.0)
    left_barrier_m = base_line_barrier + (line_offtrack_m if (e2e_curv < 0.0 or curb_side == "left") else 0.0)

    # In blinker/turn inside_curb_only mode, only enforce the painted lane-line barrier if no full adjacent
    # lane exists outside that line (curb lane) or E2E is actively making a sharp turn (|e2e_curv| >= 0.010).
    # For 4-way intersection LEFT turns (e2e_curv <= -0.020 or active turn desire), painted lines inside the
    # intersection box are guide/crosswalk/crossing lines (NOT a sidewalk curb) -> disable painted-line
    # repulsion so the car is never shoved wide into the adjacent lane.
    in_intersection_left_turn = bool(
      curb_side == "left" and (e2e_curv <= -self.INTERSECTION_LEFT_TURN_CURV or turn_desire_active)
    )
    sharp_turn_suppress = (
      1.0 if turn_desire_active else (
        float(interp(abs(e2e_curv), self.INTERSECTION_SHARP_CURV_BP, [0.0, 1.0]))
        if v_ego < self.INTERSECTION_SHARP_MAX_SPEED_MS else 0.0
      )
    )

    allow_right_line_barrier = (curb_side == "none") or (
      curb_side == "right" and (
        e2e_curv >= self.CURB_TURN_MIN_CURV
        or (md_edges is not None and (md_edges[1] - raw_r_y0) < self.CURB_ADJ_LANE_GAP_M)
      )
    )
    allow_left_line_barrier = (not in_intersection_left_turn) and (
      (curb_side == "none") or (
        curb_side == "left" and (
          e2e_curv <= -self.CURB_TURN_MIN_CURV
          or (md_edges is not None and (raw_l_y0 - md_edges[0]) < self.CURB_ADJ_LANE_GAP_M)
        )
      )
    )

    barrier_err = 0.0
    if allow_right_line_barrier and w_r_bar > 0.20 and raw_r_y0 < right_barrier_m and raw_r_y0 > -0.8:
      barrier_err -= (right_barrier_m - raw_r_y0) * max(w_r_bar, 0.55 if r_p >= 0.70 else w_r_bar)
    if allow_left_line_barrier and w_l_bar > 0.20 and raw_l_y0 > -left_barrier_m and raw_l_y0 < 0.8:
      barrier_err += (left_barrier_m + raw_l_y0) * max(w_l_bar, 0.55 if l_p >= 0.70 else w_l_bar)
    if curb_side == "none" and sharp_turn_suppress > 0.0:
      barrier_err *= (1.0 - sharp_turn_suppress)

    # Physical road-edge / curb repulsion using unshifted raw measurements
    edge_err = 0.0
    if md_edges is not None:
      raw_re_l0, raw_re_r0, re_l_std, re_r_std = md_edges
      edge_span = raw_re_r0 - raw_re_l0
      if edge_span >= self.EDGE_MIN_SPAN_M:
        base_edge_cap = self.STRAIGHT_EDGE_MARGIN_M + curve_blend * (self.EDGE_MARGIN_M - self.STRAIGHT_EDGE_MARGIN_M)
        base_edge_m = float(clip(0.42 * edge_span, 1.28, base_edge_cap))
        right_edge_m = base_edge_m + (offtrack_m if (e2e_curv > 0.0 or curb_side == "right") else 0.0)
        left_edge_m = base_edge_m + (offtrack_m if (e2e_curv < 0.0 or curb_side == "left") else 0.0)
        edge_std_lim_l = self.INTERSECTION_EDGE_STD_MAX if (in_intersection_left_turn or sharp_turn_suppress > 0.5) else self.EDGE_STD_MAX
        edge_std_lim_r = self.INTERSECTION_EDGE_STD_MAX if (curb_side == "none" and sharp_turn_suppress > 0.5) else self.EDGE_STD_MAX
        if curb_side in ("none", "left") and re_l_std < edge_std_lim_l and raw_re_l0 > -left_edge_m:
          edge_err += (raw_re_l0 + left_edge_m) * 0.90
        if curb_side in ("none", "right") and re_r_std < edge_std_lim_r and raw_re_r0 < right_edge_m:
          edge_err += (raw_re_r0 - right_edge_m) * 0.90

    # Detect unannounced lane-index swap (>= 1.5 m jump in L/R line when crossing after blinker turns off early,
    # e.g. 000000b2--34 #20 at 83 km/h) on straight multi-lane roads with no physical wall/curb -> engage post-LC soft ramp!
    if (
      curb_side == "none"
      and curve_blend < self.POST_LC_STRAIGHT_CURVE_BLEND_MAX
      and abs(edge_err) < 0.15
      and self._prev_raw_l_y0 is not None
      and self._prev_raw_r_y0 is not None
      and (abs(raw_l_y0 - self._prev_raw_l_y0) >= 1.5 or abs(raw_r_y0 - self._prev_raw_r_y0) >= 1.5)
    ):
      self._lc_ramp = 0.0
    self._prev_raw_l_y0 = raw_l_y0
    self._prev_raw_r_y0 = raw_r_y0

    # Post-LC settle protection: right after crossing a lane line on straight/mild roads (curve_blend < 0.30),
    # quadratically soften painted-line barrier_err (never physical curb/road-edge edge_err!) so the lane line
    # just crossed cannot trigger a full-authority barrier slam or left-right ping-pong.
    in_post_lc = (curb_side == "none" and self._lc_ramp < 1.0)
    if in_post_lc and curve_blend < self.POST_LC_STRAIGHT_CURVE_BLEND_MAX:
      barrier_err *= (self._lc_ramp * self._lc_ramp)

    geom_ok = True
    if curb_side != "none":
      center_eff = 0.0
      self.avoidance_active = False
    else:
      # 1) ej Centering Guard: 320 ms camera boundary-jump geometry suppression (straight/mild bends only; never disables barrier/edge safety)
      path_y0 = float(md_look[1][0]) if (md_look is not None and len(md_look[1]) > 0) else 0.0
      geom_ok = self._update_boundary_jump_guard(
        both_lines=(w_l > 0.25 and w_r > 0.25),
        raw_center=0.5 * (raw_l_y0 + raw_r_y0),
        width_m=w0,
        path_y0=path_y0,
        min_prob=min(l_p, r_p),
        in_curve=(curve_blend >= 0.25),
      )
      deadzone = dz_straight + curve_blend * (self.CURVE_DEADZONE_M - dz_straight)
      if abs(self._shyness_eff) > 0.02:
        deadzone = max(0.05, deadzone - min(0.08, 0.45 * abs(self._shyness_eff)))
      raw_center = lane_err * lane_conf
      # 2) ej Centering Guard: straight-road entry hold + smoothstep ramp (rejects single-frame noise)
      is_pure_straight = (
        curve_blend < 0.15
        and abs(barrier_err) < 1e-3
        and abs(edge_err) < 1e-3
        and abs(self._shyness_eff) <= 0.02
      )
      entry_scale = self._update_straight_entry_scale(raw_center, deadzone, is_pure_straight)
      excess = abs(raw_center) - deadzone
      if not geom_ok or excess <= 0.0 or entry_scale <= 0.0:
        center_eff = 0.0
      else:
        # Smooth C1 quadratic ramp past deadzone kills micro-chatter even at dz_straight=0.05 m
        soft_excess = excess * min(1.0, excess / self.DEADZONE_SOFT_BAND_M)
        center_eff = math.copysign(soft_excess * entry_scale, raw_center)

      # 3) In-lane roadside obstacle avoidance preservation (LaneAvoidanceGuard concept):
      # If an obstacle is on `obs_side` (+1 right / -1 left) and E2E is cleanly giving extra clearance
      # inside the lane (no barrier/edge intrusion), never let centering push back toward the obstacle.
      obs_side = int(avoidance_side)
      if obs_side == 0 and abs(self._shyness_eff) > 0.04:
        # Positive shyness_offset_m shifts target right (+), meaning obstacle is on left (-1); vice versa
        obs_side = -1 if self._shyness_eff > 0.0 else 1
      self.avoidance_active = False
      if obs_side != 0 and abs(barrier_err) < 1e-3 and abs(edge_err) < 1e-3:
        # In openpilot model y (right positive): obstacle on right (+1) -> pushing right (+center_eff) approaches it
        # Wait: lane_err = 0.5*(l_y0 + r_y0) > 0 means car is left of center, so +center_eff steers right (+).
        raw_ctr_unshifted = 0.5 * (raw_l_y0 + raw_r_y0)
        shifted_away = (obs_side > 0 and raw_ctr_unshifted >= self.AVOIDANCE_MIN_SHIFT_M) or (
          obs_side < 0 and raw_ctr_unshifted <= -self.AVOIDANCE_MIN_SHIFT_M
        )
        pushing_toward_obs = (obs_side > 0 and center_eff > 0.0) or (obs_side < 0 and center_eff < 0.0)
        if shifted_away and pushing_toward_obs:
          center_eff = 0.0
          self.avoidance_active = True
      if sharp_turn_suppress > 0.0:
        center_eff *= (1.0 - sharp_turn_suppress)

    total_err = float(clip(center_eff + 0.85 * barrier_err + edge_err, -1.8, 1.8))

    err_filt = float(self.err_filter.update(total_err))
    raw_derr = (err_filt - self._prev_err) / max(self.dt, 1e-3)
    self._prev_err = err_filt
    derr_filt = float(clip(self.derr_filter.update(raw_derr), -0.7, 0.7))

    # Full curve/barrier authority ONLY on genuine curves or real physical wall/line intrusion;
    # gentle, heavily-damped low-authority trim on straight/city roads eliminates closed-loop ping-pong.
    safety_blend = float(interp(max(abs(barrier_err), abs(edge_err)), [0.06, 0.28], [0.0, 1.0]))
    is_outward_unwinding = (
      (e2e_curv > 0.0 and total_err < 0.0)
      or (e2e_curv < 0.0 and total_err > 0.0)
      or (curb_side == "right" and total_err < 0.0)
      or (curb_side == "left" and total_err > 0.0)
    )
    inside_cut_blend = (
      max(
        float(interp(abs(total_err), [0.30, 0.70], [0.0, 1.0])) * curve_blend,
        safety_blend,
      )
      if is_outward_unwinding
      else 0.0
    )
    auth_blend = max(curve_blend, safety_blend)
    k_p = (self.STRAIGHT_K_P + auth_blend * (self.K_P - self.STRAIGHT_K_P)) * gain
    k_d = (self.STRAIGHT_K_D + auth_blend * (self.K_D - self.STRAIGHT_K_D)) * min(1.25, math.sqrt(gain))

    # Curve-only outward leaky integrator: eliminates steady-state inside-hugging bias (e.g. -0.42 m
    # highway bend freeze) without adding straight-road chatter or ever pushing into a corner.
    if (
      curve_blend < 0.15
      or curb_side != "none"
      or sharp_turn_suppress >= 0.5
      or self._lc_ramp < 0.85
      or self.avoidance_active
      or not geom_ok
    ):
      self._i_lat_accel *= math.exp(-self.dt / self.I_DECAY_TAU_S)
      if abs(self._i_lat_accel) < 1e-4:
        self._i_lat_accel = 0.0
    else:
      # Immediately clear integrator on S-curve direction reversal so it never pushes into the new inside
      if (self._i_lat_accel * e2e_curv) > 0.0:
        self._i_lat_accel = 0.0
      # Fast decay if car has crossed past lane center toward the outside
      elif (self._i_lat_accel * err_filt) < 0.0 and abs(err_filt) > 0.05:
        self._i_lat_accel *= math.exp(-self.dt / self.I_CROSS_DECAY_TAU_S)
      elif is_outward_unwinding and abs(err_filt) > 0.02:
        err_sign = 1 if err_filt > 0.0 else -1
        # Conditional anti-windup: only integrate when stuck off-center (not already rapidly returning
        # toward center) and previous output was not saturated same-sign -> kills outside overshoot!
        returning_speed = -(derr_filt * err_sign)  # >0 when moving back toward center
        if self._last_sat_sign != err_sign and returning_speed < 0.22:
          ret_scale = float(interp(returning_speed, [0.0, 0.22], [1.0, 0.0]))
          i_rate = self.CURVE_K_I * curve_blend * gain * ret_scale * err_filt
          self._i_lat_accel = float(clip(self._i_lat_accel + i_rate * self.dt, -self.MAX_I_LAT_ACCEL, self.MAX_I_LAT_ACCEL))
      else:
        # Hold steady-state trim smoothly while centered on a sustained curve
        self._i_lat_accel *= math.exp(-self.dt / self.I_HOLD_LEAK_TAU_S)
        if abs(self._i_lat_accel) < 1e-4:
          self._i_lat_accel = 0.0

    # Damping gently brakes return toward center: near center (<=0.18 m) allow strong 90% landing brake
    # to eliminate outside overshoot, while far off-center (>=0.40 m) cap opposing damping at 55% so
    # recovery motion can NEVER collapse P to zero mid-corner (prevents sawtooth re-plunge).
    has_err = abs(err_filt) >= 1e-3 and abs(total_err) >= 1e-3
    has_int = abs(self._i_lat_accel) >= 1e-3 and curve_blend >= 0.15
    if not has_err and not has_int:
      raw_delta_curv = 0.0
    else:
      if has_err:
        a_p = k_p * err_filt
        a_d = k_d * derr_filt
        if (a_p * a_d) < 0.0:
          far_cap = 0.70 - 0.15 * auth_blend  # 0.70 straight -> 0.55 curve/barrier when far off-center
          max_brake_frac = float(interp(abs(err_filt), [0.16, 0.40], [0.92, far_cap]))
          a_d_eff = math.copysign(min(abs(a_d), max_brake_frac * abs(a_p)), a_d)
        else:
          a_d_eff = a_d
        a_lat_corr = a_p + a_d_eff + (self._i_lat_accel if has_int else 0.0)
        if err_filt < 0.0:
          a_lat_corr = min(0.0, a_lat_corr)
        else:
          a_lat_corr = max(0.0, a_lat_corr)
      else:
        a_lat_corr = self._i_lat_accel
      v_eff_min = self.STRAIGHT_V_EFF_MIN
      v_eff_min = min(v_eff_min, self.STRAIGHT_V_EFF_MIN + inside_cut_blend * (self.CURVE_V_EFF_MIN - self.STRAIGHT_V_EFF_MIN))
      v_eff_min = min(v_eff_min, self.STRAIGHT_V_EFF_MIN + safety_blend * (self.BARRIER_V_EFF_MIN - self.STRAIGHT_V_EFF_MIN))
      v_eff = max(float(v_ego), v_eff_min)
      raw_delta_curv = a_lat_corr / (v_eff * v_eff)

    curve_max_curv = float(interp(v_ego, self.MAX_CURV_SPEED_BP, self.MAX_CURV_VALS))
    inside_max_curv = float(interp(v_ego, self.MAX_CURV_SPEED_BP, self.INSIDE_CUT_MAX_CURV_VALS))
    eff_curve_max = curve_max_curv + inside_cut_blend * (inside_max_curv - curve_max_curv)
    straight_max_curv = float(interp(v_ego, self.STRAIGHT_MAX_CURV_BP, self.STRAIGHT_MAX_CURV_VALS))
    base_max_curv = straight_max_curv + auth_blend * (eff_curve_max - straight_max_curv)
    # On straight multi-lane roads with NO physical curb/wall nearby (curve_blend < 0.30, edge_err < 0.15),
    # bound painted-line barrier corrections to calm highway trim (~2.7 deg) instead of 9+ deg emergency swerves.
    if curb_side == "none" and curve_blend < self.POST_LC_STRAIGHT_CURVE_BLEND_MAX and abs(edge_err) < 0.15:
      painted_cap = float(interp(v_ego, [10.0, 25.0], [0.0020, 0.0012]))
      w_curve = curve_blend / self.POST_LC_STRAIGHT_CURVE_BLEND_MAX
      eff_cap = painted_cap + w_curve * (base_max_curv - painted_cap)
      base_max_curv = min(base_max_curv, eff_cap)
    max_curv = base_max_curv * float(clip(gain, 0.5, 1.15))
    unclipped_delta = raw_delta_curv
    raw_delta_curv = float(clip(raw_delta_curv, -max_curv, max_curv))

    # Never reverse E2E's steering sign on turns/bends (>= 3.4 deg EV4) unless severe physical wall/curb intrusion.
    # During post-LC settle, always preserve E2E's centering sign against painted-line rebound unless physical edge_err >= 0.25 m.
    anti_rev_min_curv = 0.0006 if in_post_lc else self.ANTI_REVERSAL_MIN_CURV
    if (
      curb_side == "none"
      and abs(e2e_curv) >= anti_rev_min_curv
      and abs(edge_err) < 0.25
      and (in_post_lc or abs(barrier_err) < 0.30)
    ):
      if in_post_lc and curve_blend < self.POST_LC_STRAIGHT_CURVE_BLEND_MAX:
        max_unwind_frac = 0.25
      else:
        max_unwind_frac = min(0.78, 0.55 + 0.15 * safety_blend + 0.12 * inside_cut_blend)
      if e2e_curv > 0.0:
        raw_delta_curv = max(raw_delta_curv, -max_unwind_frac * e2e_curv)
      else:
        raw_delta_curv = min(raw_delta_curv, -max_unwind_frac * e2e_curv)

    if abs(raw_delta_curv - unclipped_delta) > 1e-6:
      self._last_sat_sign = 1 if unclipped_delta > 0.0 else -1
    else:
      self._last_sat_sign = 0

    ramp_eff = 1.0 if curb_side != "none" else self._lc_ramp
    target_out = float(self.out_filter.update(raw_delta_curv * ramp_eff))
    curve_rate = self.CURVE_MAX_CURV_RATE + safety_blend * (self.BARRIER_MAX_CURV_RATE - self.CURVE_MAX_CURV_RATE)
    eff_auth_rate = auth_blend * self._lc_ramp if (in_post_lc and curve_blend < self.POST_LC_STRAIGHT_CURVE_BLEND_MAX and abs(edge_err) < 0.15) else auth_blend
    max_rate = self.STRAIGHT_MAX_CURV_RATE + eff_auth_rate * (curve_rate - self.STRAIGHT_MAX_CURV_RATE)
    max_step = max_rate * max(self.dt, 1e-3)
    out = float(clip(target_out, self._prev_out - max_step, self._prev_out + max_step))
    self._prev_out = out
    return out
