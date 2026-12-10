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

LANELINE_MIN_SPEED_ON_MS = 22.0 / 3.6   # 22 km/h
LANELINE_MIN_SPEED_OFF_MS = 18.0 / 3.6  # 18 km/h
LANELINE_D_PROB_ON = 0.40
LANELINE_D_PROB_OFF = 0.30
LANELINE_CURV_V_DIV_MIN = 6.0           # m/s floor for MPC curvature division (prevents low-speed spike)

# Braking / strong-deceleration low-speed E2E fallback:
# Below 32 km/h under active braking or strong regen, stopping trajectories plateau early
# and urban intersections/crosswalks lose lane paint; smoothly hand over to E2E.
DECEL_E2E_MAX_SPEED_MS = 32.0 / 3.6     # 32 km/h
DECEL_E2E_ACCEL_ON = -1.3               # m/s^2
DECEL_E2E_ACCEL_OFF = -0.6              # m/s^2
DECEL_E2E_RELEASE_FRAMES = int(0.6 / DT_MDL)

# Hard safety backstop: if LateralMpc curvature ever diverges sharply from E2E desiredCurvature,
# immediately fall back to E2E to prevent runaway steering swings.
CURV_DIV_E2E_ON = 0.0050                # 1/m (~12 deg EV4 disagreement)
CURV_DIV_E2E_OFF = 0.0025               # 1/m
CURV_DIV_RELEASE_FRAMES = int(0.6 / DT_MDL)

# Sharp-curve / flattened-lane E2E fallback (hysteresis-gated to avoid LL<->E2E chatter):
# openpilot 0.11.3 laneLines are projected along straight-ahead X_IDXS and flatten beyond ~15m
# on tight IC ramps/curves, causing LateralMpc to understeer by 20-30 deg while E2E tracks accurately.
CURVE_E2E_CURV_ON = 0.0085        # 1/m (R <= 118 m, ~20 deg EV4)
CURVE_E2E_CURV_OFF = 0.0055       # 1/m (R >= 182 m)
CURVE_E2E_LAT_ACCEL_ON = 1.65     # m/s^2 (keeps moderate IC/highway bends in LL when lanes are clear)
CURVE_E2E_LAT_ACCEL_OFF = 1.15    # m/s^2
CURVE_E2E_PATH_DIV_ON_M = 0.90    # m max |rel_dp - rel_py| over t=0.6..2.5s (idx 8..16)
CURVE_E2E_PATH_DIV_OFF_M = 0.45   # m
CURVE_E2E_PATH_MIN_CURVE_M = 0.60 # m require real lateral curve deflection before divergence trigger
CURVE_E2E_RELEASE_FRAMES = int(0.5 / DT_MDL)
POST_LC_LL_HOLD_FRAMES = int(1.0 / DT_MDL)  # 1.0s extra pure-E2E settle after laneChangeFinishing (total ~2.0s)


def evaluate_curve_e2e_metrics(md, v_ego_car: float, v_plan, path_xyz, d_path_xyz) -> tuple[float, float, float]:
  """Return (eff_curv, eff_lat_accel, path_div_m) for sharp-curve E2E fallback."""
  e2e_curv = 0.0
  action = getattr(md, 'action', None)
  if action is not None:
    val = float(getattr(action, 'desiredCurvature', 0.0))
    if np.isfinite(val):
      e2e_curv = abs(val)

  preview_curv = 0.0
  orient_rate = getattr(md, 'orientationRate', None)
  yr = np.asarray(getattr(orient_rate, 'z', ()), dtype=float) if orient_rate is not None else np.empty(0)
  vp = np.asarray(v_plan, dtype=float)
  n_prev = min(15, len(yr), len(vp))
  if n_prev >= 3:
    valid_c = np.zeros(n_prev, dtype=float)
    valid_m = np.isfinite(yr[:n_prev]) & np.isfinite(vp[:n_prev]) & (vp[:n_prev] >= 3.0)
    valid_c[valid_m] = np.abs(yr[:n_prev][valid_m]) / vp[:n_prev][valid_m]
    for i in range(n_prev - 2):
      if valid_m[i] and valid_m[i + 1] and valid_m[i + 2]:
        a, b, c = valid_c[i], valid_c[i + 1], valid_c[i + 2]
        med = a + b + c - min(a, b, c) - max(a, b, c)
        if med > preview_curv:
          preview_curv = float(med)

  eff_curv = max(e2e_curv, preview_curv)
  eff_lat_accel = eff_curv * (max(float(v_ego_car), 0.0) ** 2)

  path_div_m = 0.0
  if path_xyz.shape[0] >= 17 and d_path_xyz.shape[0] >= 17:
    py_slice = path_xyz[8:17, 1]
    dp_slice = d_path_xyz[8:17, 1]
    if (np.isfinite(path_xyz[0, 1]) and np.isfinite(d_path_xyz[0, 1]) and
        np.all(np.isfinite(py_slice)) and np.all(np.isfinite(dp_slice))):
      rel_py = py_slice - path_xyz[0, 1]
      rel_dp = dp_slice - d_path_xyz[0, 1]
      curve_mag = max(float(np.max(np.abs(rel_py))), float(np.max(np.abs(rel_dp))))
      if curve_mag >= CURVE_E2E_PATH_MIN_CURVE_M:
        path_div_m = float(np.max(np.abs(rel_dp - rel_py)))

  return eff_curv, eff_lat_accel, path_div_m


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
  v_arr = np.asarray(v_plan, dtype=float)
  v0 = float(v_arr[0]) if len(v_arr) else 0.0
  if v0 <= 6.0:
    smooth_window = max(smooth_window, 9)

  n = path_xyz.shape[0]
  x = np.asarray(path_xyz[:, 0], dtype=float)
  y = np.asarray(path_xyz[:, 1], dtype=float)
  if n < 5 or not np.all(np.isfinite(x)) or not np.all(np.isfinite(y)):
    return np.zeros(n, np.float32), np.zeros(n, np.float32)

  # Enforce monotonic forward x so stopping trajectories with slight negative vx noise
  # can never flip arctan2(dy, dx) to +-180 deg (which explodes LateralMpc).
  x_mono = np.maximum.accumulate(np.maximum(x, 0.0))
  dx_raw = np.diff(x_mono)
  dy_raw = np.diff(y)
  ds_seg = np.sqrt(dx_raw * dx_raw + dy_raw * dy_raw)
  ds_seg[ds_seg < 0.05] = 0.05
  s = np.zeros(n, float)
  s[1:] = np.cumsum(ds_seg)
  if s[-1] < 0.5:
    return np.zeros(n, np.float32), np.zeros(n, np.float32)

  x_smooth = _smooth_moving_avg(x_mono, smooth_window)
  y_smooth = _smooth_moving_avg(y, smooth_window)

  dx_ds = np.gradient(x_smooth, s)
  dy_ds = np.gradient(y_smooth, s)
  d2x_ds2 = np.gradient(dx_ds, s)
  d2y_ds2 = np.gradient(dy_ds, s)

  # Hold last valid forward heading wherever forward progress stalls (stopping tail)
  moving = (dx_ds > 0.15) & (v_arr[:n] > 1.0 if len(v_arr) >= n else True)
  yaw = np.zeros(n, dtype=float)
  kappa = np.zeros(n, dtype=float)
  denom = (dx_ds * dx_ds + dy_ds * dy_ds) ** 1.5
  denom[denom < 1e-9] = 1e-9
  raw_yaw = np.arctan2(dy_ds, np.maximum(dx_ds, 1e-3))
  raw_kappa = (dx_ds * d2y_ds2 - dy_ds * d2x_ds2) / denom
  last_yaw = 0.0
  for i in range(n):
    if moving[i]:
      last_yaw = float(np.clip(raw_yaw[i], -np.pi * 0.5, np.pi * 0.5))
      yaw[i] = last_yaw
      kappa[i] = float(raw_kappa[i])
    else:
      yaw[i] = last_yaw
      kappa[i] = 0.0

  yaw = np.clip(np.unwrap(yaw), -np.pi * 0.5, np.pi * 0.5)
  yaw_rate = kappa * (v_arr[:n] if len(v_arr) >= n else v0)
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
    self._curve_e2e_fallback = False
    self._curve_e2e_release_cnt = 0
    self._decel_e2e_fallback = False
    self._decel_e2e_release_cnt = 0
    self._curv_div_fallback = False
    self._curv_div_release_cnt = 0
    self._param_counter = 0
    self._eff_lc_state = log.LaneChangeState.off
    self._eff_lc_dir = log.LaneChangeDirection.none
    self._eff_desire = log.Desire.none
    self._post_lc_hold_frames = 0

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
    self.DH.update(cs, lat_active, lane_change_prob, modeldata=md)

    model_lc_state = md.meta.laneChangeState
    model_lc_dir = md.meta.laneChangeDirection
    model_lc_active = model_lc_state in (
      log.LaneChangeState.laneChangeStarting,
      log.LaneChangeState.laneChangeFinishing,
    )
    if model_lc_active:
      eff_lc_state = model_lc_state
      eff_lc_dir = model_lc_dir
      if model_lc_state == log.LaneChangeState.laneChangeStarting:
        if model_lc_dir == log.LaneChangeDirection.left:
          eff_desire = log.Desire.laneChangeLeft
        elif model_lc_dir == log.LaneChangeDirection.right:
          eff_desire = log.Desire.laneChangeRight
        else:
          eff_desire = self.DH.desire
        if self.DH.lane_change_state != log.LaneChangeState.laneChangeStarting:
          self.DH.lane_change_ll_prob = max(self.DH.lane_change_ll_prob - 2 * DT_MDL, 0.0)
      else:
        eff_desire = log.Desire.none
    else:
      eff_lc_state = self.DH.lane_change_state
      eff_lc_dir = self.DH.lane_change_direction
      eff_desire = self.DH.desire
    self._eff_lc_state = eff_lc_state
    self._eff_lc_dir = eff_lc_dir
    self._eff_desire = eff_desire

    desire_state = getattr(md.meta, 'desireState', None)
    turn_desire_active = bool(
      desire_state is not None
      and len(desire_state) > 2
      and (float(desire_state[1]) + float(desire_state[2])) > 0.1
    )

    lc_in_progress = eff_lc_state in (
      log.LaneChangeState.laneChangeStarting,
      log.LaneChangeState.laneChangeFinishing,
    ) or turn_desire_active
    if lc_in_progress:
      self._post_lc_hold_frames = POST_LC_LL_HOLD_FRAMES
    elif self._post_lc_hold_frames > 0:
      self._post_lc_hold_frames -= 1

    if eff_desire in (log.Desire.laneChangeRight, log.Desire.laneChangeLeft) or self.DH.lane_change_ll_prob < 0.99:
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

    eff_curv, eff_lat_accel, path_div_m = evaluate_curve_e2e_metrics(
      md, v_ego_car, self.v_plan, self.path_xyz, d_path_xyz,
    )
    sharp_on = (
      eff_curv >= CURVE_E2E_CURV_ON
      or eff_lat_accel >= CURVE_E2E_LAT_ACCEL_ON
      or path_div_m >= CURVE_E2E_PATH_DIV_ON_M
    )
    sharp_clear = (
      eff_curv <= CURVE_E2E_CURV_OFF
      and eff_lat_accel <= CURVE_E2E_LAT_ACCEL_OFF
      and path_div_m <= CURVE_E2E_PATH_DIV_OFF_M
    )
    if sharp_on:
      self._curve_e2e_fallback = True
      self._curve_e2e_release_cnt = 0
    elif self._curve_e2e_fallback:
      if sharp_clear:
        self._curve_e2e_release_cnt += 1
        if self._curve_e2e_release_cnt >= CURVE_E2E_RELEASE_FRAMES:
          self._curve_e2e_fallback = False
          self._curve_e2e_release_cnt = 0
      else:
        self._curve_e2e_release_cnt = 0

    decel_on = (
      v_ego_car < DECEL_E2E_MAX_SPEED_MS
      and (bool(cs.brakePressed) or float(cs.aEgo) <= DECEL_E2E_ACCEL_ON)
    )
    decel_clear = (
      not bool(cs.brakePressed)
      and (v_ego_car >= DECEL_E2E_MAX_SPEED_MS or float(cs.aEgo) >= DECEL_E2E_ACCEL_OFF)
    )
    if decel_on:
      self._decel_e2e_fallback = True
      self._decel_e2e_release_cnt = 0
    elif self._decel_e2e_fallback:
      if decel_clear:
        self._decel_e2e_release_cnt += 1
        if self._decel_e2e_release_cnt >= DECEL_E2E_RELEASE_FRAMES:
          self._decel_e2e_fallback = False
          self._decel_e2e_release_cnt = 0
      else:
        self._decel_e2e_release_cnt = 0

    self.lanelines_active = bool(
      self.use_lane_lines
      and self._speed_ok
      and self._d_prob_ok
      and not self._curve_e2e_fallback
      and not self._decel_e2e_fallback
      and not self._curv_div_fallback
      and eff_desire == log.Desire.none
      and not lc_in_progress
      and self._post_lc_hold_frames == 0
      and self.DH.lane_change_ll_prob >= 0.99
    )

    # Keep modelV2's clean orientation/orientationRate (matching original neokii) rather than
    # re-differentiating d_path_xyz via yaw_from_path(), which flipped to +-180..392 deg during
    # braking stops and caused severe MPC steering explosions.

    self.lat_mpc.set_weights(PATH_COST,
                             LATERAL_MOTION_COST,
                             LATERAL_ACCEL_COST,
                             LATERAL_JERK_COST,
                             STEERING_RATE_COST)

    y_pts = d_path_xyz[:LAT_MPC_N + 1, 1]
    heading_pts = self.plan_yaw[:LAT_MPC_N + 1]
    yaw_rate_pts = self.plan_yaw_rate[:LAT_MPC_N + 1]
    self.y_pts = y_pts

    if not lat_active or cs.steeringPressed or not self.lanelines_active:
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

    # Hard curvature-divergence safety backstop against E2E desiredCurvature:
    # Check both t=0 and lag-horizon (~0.1s, idx 2) MPC curvature when actively steering.
    e2e_action_curv = float(getattr(getattr(md, 'action', None), 'desiredCurvature', 0.0))
    v0_div = max(float(self.v_plan[0]) if len(self.v_plan) else self.v_ego, LANELINE_CURV_V_DIV_MIN)
    v2_div = max(float(self.v_plan[2]) if len(self.v_plan) > 2 else v0_div, LANELINE_CURV_V_DIV_MIN)
    mpc_curv0 = float(self.lat_mpc.x_sol[0, 3]) / v0_div
    mpc_curv2 = float(self.lat_mpc.x_sol[2, 3]) / v2_div if self.lat_mpc.x_sol.shape[0] > 2 else mpc_curv0
    finite_curv = np.isfinite(mpc_curv0) and np.isfinite(mpc_curv2) and np.isfinite(e2e_action_curv)
    curv_div_check = max(abs(mpc_curv0 - e2e_action_curv), abs(mpc_curv2 - e2e_action_curv)) if finite_curv else float('inf')
    curv_div_release = abs(mpc_curv2 - e2e_action_curv) if finite_curv else float('inf')
    if not lat_active or cs.steeringPressed:
      self._curv_div_fallback = False
      self._curv_div_release_cnt = 0
    elif mpc_nans or (self.lanelines_active and curv_div_check >= CURV_DIV_E2E_ON):
      self._curv_div_fallback = True
      self._curv_div_release_cnt = 0
      self.lanelines_active = False
      self.x0[3] = measured_curvature * max(self.v_ego, MIN_SPEED)
    elif self._curv_div_fallback:
      if curv_div_release <= CURV_DIV_E2E_OFF:
        self._curv_div_release_cnt += 1
        if self._curv_div_release_cnt >= CURV_DIV_RELEASE_FRAMES:
          self._curv_div_fallback = False
          self._curv_div_release_cnt = 0
      else:
        self._curv_div_release_cnt = 0
      self.lanelines_active = False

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
    lateralPlan.desire = self._eff_desire
    lateralPlan.useLaneLines = bool(self.lanelines_active and plan_solution_valid)
    lateralPlan.laneChangeState = self._eff_lc_state
    lateralPlan.laneChangeDirection = self._eff_lc_dir

    pm.send('lateralPlan', plan_send)
