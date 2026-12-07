import numpy as np
from openpilot.cereal import log
from openpilot.common.constants import ACCELERATION_DUE_TO_GRAVITY
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.numpy_fast import clip, interp, mean
from openpilot.common.realtime import DT_MDL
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
