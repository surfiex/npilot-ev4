import time
import numpy as np
import openpilot.cereal.messaging as messaging
from openpilot.cereal import log
from openpilot.common.numpy_fast import interp
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, MIN_SPEED
from openpilot.selfdrive.controls.lib.lateral_mpc_lib.lat_mpc import LateralMpc, N as LAT_MPC_N
from openpilot.selfdrive.controls.neokii.lane_planner import LanePlanner

TRAJECTORY_SIZE = 33

PATH_COST = 1.0
LATERAL_MOTION_COST = 0.11
LATERAL_ACCEL_COST = 0.0
LATERAL_JERK_COST = 0.04
STEERING_RATE_COST = 700.0

LANELINE_MIN_SPEED_ON_MS = 18.0 / 3.6   # 18 km/h
LANELINE_MIN_SPEED_OFF_MS = 15.0 / 3.6  # 15 km/h
LANELINE_D_PROB_ON = 0.35
LANELINE_D_PROB_OFF = 0.25
LANELINE_CURV_V_DIV_MIN = 6.0           # m/s floor for MPC curvature division (prevents low-speed spike)


def _smooth_moving_avg(arr, window=5):
  if window < 2:
    return arr
  if window % 2 == 0:
    window += 1
  pad = window // 2
  arr_pad = np.pad(arr, (pad, pad), mode='edge')
  kernel = np.ones(window) / window
  return np.convolve(arr_pad, kernel, mode='same')[pad:-pad]


def yaw_from_path(path_xyz, v_plan, smooth_window=5, clip_rate=2.0):
  v0 = float(np.asarray(v_plan)[0]) if len(v_plan) else 0.0
  if v0 <= 6.0:
    smooth_window = max(smooth_window, 9)

  n = path_xyz.shape[0]
  x = path_xyz[:, 0].astype(float)
  y = path_xyz[:, 1].astype(float)
  if n < 5:
    return np.zeros(n, np.float32), np.zeros(n, np.float32)

  dx = np.diff(x)
  dy = np.diff(y)
  ds_seg = np.sqrt(dx * dx + dy * dy)
  ds_seg[ds_seg < 0.05] = 0.05
  s = np.zeros(n, float)
  s[1:] = np.cumsum(ds_seg)
  if s[-1] < 0.5:
    return np.zeros(n, np.float32), np.zeros(n, np.float32)

  x_smooth = _smooth_moving_avg(x, smooth_window)
  y_smooth = _smooth_moving_avg(y, smooth_window)

  dx_ds = np.gradient(x_smooth, s)
  dy_ds = np.gradient(y_smooth, s)
  d2x_ds2 = np.gradient(dx_ds, s)
  d2y_ds2 = np.gradient(dy_ds, s)

  yaw = np.unwrap(np.arctan2(dy_ds, dx_ds))
  denom = (dx_ds * dx_ds + dy_ds * dy_ds) ** 1.5
  denom[denom < 1e-9] = 1e-9
  kappa = (dx_ds * d2y_ds2 - dy_ds * d2x_ds2) / denom

  v = np.asarray(v_plan, float)
  yaw_rate = kappa * v
  if v0 <= 6.0:
    yaw_rate = _smooth_moving_avg(yaw_rate, window=7)

  yaw = np.where(np.isfinite(yaw), yaw, 0.0)
  yaw_rate = np.where(np.isfinite(yaw_rate), yaw_rate, 0.0)
  yaw_rate = np.clip(yaw_rate, -abs(clip_rate), abs(clip_rate))
  return yaw.astype(np.float32), yaw_rate.astype(np.float32)


class LateralLanePlanner:
  def __init__(self, CP):
    self.DH = DesireHelper()
    self.LP = LanePlanner()
    self.params = Params()

    self.factor1 = CP.wheelbase - CP.centerToFront
    tire_stiffness_rear_per_mass = max(float(CP.tireStiffnessRearPerMass), 1.0)
    self.factor2 = CP.centerToFront / (CP.wheelbase * tire_stiffness_rear_per_mass)
    self.last_cloudlog_t = 0
    self.solution_invalid_cnt = 0

    self.x_sol = np.zeros((TRAJECTORY_SIZE, 4), dtype=np.float32)
    self.path_xyz = np.zeros((TRAJECTORY_SIZE, 3))
    self.velocity_xyz = np.zeros((TRAJECTORY_SIZE, 3))
    self.plan_yaw = np.zeros((TRAJECTORY_SIZE,))
    self.plan_yaw_rate = np.zeros((TRAJECTORY_SIZE,))
    self.t_idxs = np.arange(TRAJECTORY_SIZE, dtype=np.float64)
    self.y_pts = np.zeros((TRAJECTORY_SIZE,))
    self.v_plan = np.ones((TRAJECTORY_SIZE,)) * MIN_SPEED
    self.v_ego = MIN_SPEED
    self.l_lane_change_prob = 0.0
    self.r_lane_change_prob = 0.0

    self.lat_mpc = LateralMpc()
    self.reset_mpc(np.zeros(4))

    self.use_lane_lines = self.params.get_bool('UseLanelines')
    self.lanelines_active = False
    self._speed_ok = False
    self._d_prob_ok = False
    self._param_counter = 0

  def reset_mpc(self, x0=None):
    if x0 is None:
      x0 = np.zeros(4)
    self.x0 = x0
    self.lat_mpc.reset(x0=self.x0)

  def update(self, sm):
    self._param_counter += 1
    if self._param_counter >= 20:
      self._param_counter = 0
      self.use_lane_lines = self.params.get_bool('UseLanelines')

    cs = sm['carState']
    lat_active = bool(sm['carControl'].latActive)
    measured_curvature = sm['controlsState'].curvature
    v_ego_car = max(float(cs.vEgo), 0.0)

    md = sm['modelV2']
    self.LP.parse_model(md)
    if len(md.position.x) == TRAJECTORY_SIZE and len(md.orientation.x) == TRAJECTORY_SIZE:
      self.path_xyz = np.column_stack([md.position.x, md.position.y, md.position.z])
      self.t_idxs = np.array(md.position.t)
      self.plan_yaw = np.array(md.orientation.z)
      self.plan_yaw_rate = np.array(md.orientationRate.z)
      self.velocity_xyz = np.column_stack([md.velocity.x, md.velocity.y, md.velocity.z])
      car_speed = np.linalg.norm(self.velocity_xyz, axis=1)
      self.v_plan = np.clip(car_speed, MIN_SPEED, np.inf)
      self.v_ego = float(self.v_plan[0])

    lane_change_prob = self.LP.l_lane_change_prob + self.LP.r_lane_change_prob
    self.DH.update(cs, lat_active, lane_change_prob)

    if self.DH.desire in (log.Desire.laneChangeRight, log.Desire.laneChangeLeft):
      self.LP.lll_prob *= self.DH.lane_change_ll_prob
      self.LP.rll_prob *= self.DH.lane_change_ll_prob

    d_path_xyz = self.LP.get_d_path(self.v_ego, self.t_idxs, self.path_xyz.copy())

    # Hysteresis gating: fall back smoothly to E2E at low speeds (<15 km/h), weak lane
    # confidence (d_prob < 0.25), or active lane changes instead of forcing MPC on missing lanes.
    if v_ego_car >= LANELINE_MIN_SPEED_ON_MS:
      self._speed_ok = True
    elif v_ego_car < LANELINE_MIN_SPEED_OFF_MS:
      self._speed_ok = False

    if self.LP.d_prob >= LANELINE_D_PROB_ON:
      self._d_prob_ok = True
    elif self.LP.d_prob < LANELINE_D_PROB_OFF:
      self._d_prob_ok = False

    self.lanelines_active = bool(
      self.use_lane_lines
      and self._speed_ok
      and self._d_prob_ok
      and self.DH.desire == log.Desire.none
    )

    if self.lanelines_active:
      self.plan_yaw, self.plan_yaw_rate = yaw_from_path(d_path_xyz, self.v_plan, smooth_window=5, clip_rate=2.0)

    self.lat_mpc.set_weights(PATH_COST,
                             LATERAL_MOTION_COST,
                             LATERAL_ACCEL_COST,
                             LATERAL_JERK_COST,
                             STEERING_RATE_COST)

    y_pts = d_path_xyz[:LAT_MPC_N + 1, 1]
    heading_pts = self.plan_yaw[:LAT_MPC_N + 1]
    yaw_rate_pts = self.plan_yaw_rate[:LAT_MPC_N + 1]
    self.y_pts = y_pts

    if not lat_active or cs.steeringPressed:
      self.x0[3] = measured_curvature * max(self.v_ego, MIN_SPEED)

    lateral_factor = np.clip(self.factor1 - (self.factor2 * self.v_plan ** 2), 0.0, np.inf)
    p = np.column_stack([self.v_plan, lateral_factor])

    self.lat_mpc.run(self.x0, p, y_pts, heading_pts, yaw_rate_pts)
    self.x0[3] = interp(DT_MDL, self.t_idxs[:LAT_MPC_N + 1], self.lat_mpc.x_sol[:, 3])

    mpc_nans = np.isnan(self.lat_mpc.x_sol[:, 3]).any()
    t = time.monotonic()
    if mpc_nans or self.lat_mpc.solution_status != 0:
      self.reset_mpc()
      self.x0[3] = measured_curvature * self.v_ego
      if t > self.last_cloudlog_t + 5.0:
        self.last_cloudlog_t = t
        cloudlog.warning("Lateral mpc - nan: True")

    if self.lat_mpc.cost > 1e6 or mpc_nans:
      self.solution_invalid_cnt += 1
    else:
      self.solution_invalid_cnt = 0

    self.x_sol = self.lat_mpc.x_sol

  def publish(self, sm, pm):
    plan_solution_valid = self.solution_invalid_cnt < 2
    plan_send = messaging.new_message('lateralPlan')
    plan_send.valid = sm.all_checks(service_list=['carState', 'controlsState', 'modelV2'])

    lateralPlan = plan_send.lateralPlan
    lateralPlan.modelMonoTime = sm.logMonoTime['modelV2']
    lateralPlan.dPathPoints = self.y_pts.tolist()
    lateralPlan.psis = self.lat_mpc.x_sol[0:CONTROL_N, 2].tolist()
    lateralPlan.distances = self.lat_mpc.x_sol[0:CONTROL_N, 0].tolist()

    lateralPlan.position.x = self.x_sol[:, 0].tolist()
    lateralPlan.position.y = self.x_sol[:, 1].tolist()
    lateralPlan.position.z = self.path_xyz[:, 2].tolist()

    if len(self.v_plan) == TRAJECTORY_SIZE:
      v_div = np.maximum(self.v_plan[0:CONTROL_N], LANELINE_CURV_V_DIV_MIN)
      lateralPlan.curvatures = (self.lat_mpc.x_sol[0:CONTROL_N, 3] / v_div).tolist()
    else:
      lateralPlan.curvatures = (self.lat_mpc.x_sol[0:CONTROL_N, 3] / max(self.v_ego, LANELINE_CURV_V_DIV_MIN)).tolist()

    v_div2 = max(self.v_ego, LANELINE_CURV_V_DIV_MIN)
    lateralPlan.curvatureRates = [float(x.item() / v_div2) for x in self.lat_mpc.u_sol[0:CONTROL_N - 1]] + [0.0]
    lateralPlan.mpcSolutionValid = bool(plan_solution_valid)
    lateralPlan.solverExecutionTime = float(self.lat_mpc.solve_time)
    lateralPlan.desire = self.DH.desire
    lateralPlan.useLaneLines = bool(self.lanelines_active and plan_solution_valid)
    lateralPlan.laneChangeState = self.DH.lane_change_state
    lateralPlan.laneChangeDirection = self.DH.lane_change_direction

    pm.send('lateralPlan', plan_send)
