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

    measured_curvature = sm['controlsState'].curvature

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
    self.DH.update(sm['carState'], sm['carControl'].latActive, lane_change_prob)

    if self.DH.desire in (log.Desire.laneChangeRight, log.Desire.laneChangeLeft):
      self.LP.lll_prob *= self.DH.lane_change_ll_prob
      self.LP.rll_prob *= self.DH.lane_change_ll_prob

    d_path_xyz = self.LP.get_d_path(self.v_ego, self.t_idxs, self.path_xyz.copy())

    self.lat_mpc.set_weights(PATH_COST,
                             LATERAL_MOTION_COST,
                             LATERAL_ACCEL_COST,
                             LATERAL_JERK_COST,
                             STEERING_RATE_COST)

    y_pts = d_path_xyz[:LAT_MPC_N + 1, 1]
    heading_pts = self.plan_yaw[:LAT_MPC_N + 1]
    yaw_rate_pts = self.plan_yaw_rate[:LAT_MPC_N + 1]
    self.y_pts = y_pts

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
      lateralPlan.curvatures = (self.lat_mpc.x_sol[0:CONTROL_N, 3] / self.v_plan[0:CONTROL_N]).tolist()
    else:
      lateralPlan.curvatures = (self.lat_mpc.x_sol[0:CONTROL_N, 3] / self.v_ego).tolist()

    lateralPlan.curvatureRates = [float(x.item() / self.v_ego) for x in self.lat_mpc.u_sol[0:CONTROL_N - 1]] + [0.0]
    lateralPlan.mpcSolutionValid = bool(plan_solution_valid)
    lateralPlan.solverExecutionTime = float(self.lat_mpc.solve_time)
    lateralPlan.desire = self.DH.desire
    lateralPlan.useLaneLines = bool(self.use_lane_lines)
    lateralPlan.laneChangeState = self.DH.lane_change_state
    lateralPlan.laneChangeDirection = self.DH.lane_change_direction

    pm.send('lateralPlan', plan_send)
