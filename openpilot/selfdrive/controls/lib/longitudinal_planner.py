#!/usr/bin/env python3
import math
import time
import numpy as np

import openpilot.cereal.messaging as messaging
from openpilot.cereal import log
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.accel_boost import AccelBoost
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import (
  DynamicGapController,
  LongitudinalMpc,
  LongitudinalPlanSource,
  get_stopped_equivalence_factor,
)
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import T_IDXS as T_IDXS_MPC
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, get_accel_from_plan, should_stop
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.selfdrive.controls.ntune import ntune_scc_get
from openpilot.selfdrive.controls.neokii.cits_traffic_light import CitsTrafficLightController
from openpilot.selfdrive.controls.neokii.front_green import FrontGreenController
from openpilot.selfdrive.controls.neokii.ev4_long_enhancements import (
  FollowBoost,
  FreeRoadRaise,
  LaunchEnhancer,
  LongDecisionTracer,
  curve_over_steer_limit,
)
try:
  from openpilot.selfdrive.controls.neokii.ev4_adas_navi import read_ev4_adas_navi_shm
except Exception:
  def read_ev4_adas_navi_shm(*_args, **_kwargs):
    return None
try:
  from opendbc.car.hyundai.spas import read_ev4_atc_status_shm
except Exception:
  def read_ev4_atc_status_shm(*_args, **_kwargs):
    return None
from openpilot.common.swaglog import cloudlog


def compute_target_lane_obstacle(
  *,
  lc_state,
  lc_dir,
  v_ego: float,
  multi_radar: dict | None,
  lead_one,
  comfort_brake: float = 2.6,
):
  """Build a smooth virtual MPC obstacle for a slower target-lane vehicle during laneChangeStarting.

  Prevents surprise hard braking (-4.7 m/s^2) when changing lanes behind a slower vehicle.
  """
  if v_ego < 8.3 or not isinstance(multi_radar, dict):
    return None
  if lc_state != log.LaneChangeState.laneChangeStarting:
    return None
  if lc_dir == log.LaneChangeDirection.left:
    lane_key = "left_lane"
  elif lc_dir == log.LaneChangeDirection.right:
    lane_key = "right_lane"
  else:
    return None
  mr_t = multi_radar.get(lane_key)
  if not isinstance(mr_t, dict):
    return None
  d_tl = float(mr_t.get("front_slow_dist_m", 0.0) or 0.0)
  v_tl_kph = float(mr_t.get("front_slow_v_kph", 0.0) or 0.0)
  v_rel_tl = float(mr_t.get("front_slow_v_rel_ms", 0.0) or 0.0)
  abs_y_tl = float(mr_t.get("front_slow_abs_y_m", 0.0) or 0.0)
  # Reject tracks outside genuine 1-lane-over target lane (> 4.35 m) to prevent 2-lane-over phantom braking
  if abs_y_tl > 4.35:
    return None
  if not (5.0 <= d_tl <= 65.0 and v_tl_kph > 0.0 and v_rel_tl <= -2.0):
    return None
  if d_tl > 45.0 and v_rel_tl > -3.0:
    return None
  ttc_tl = d_tl / max(0.5, -v_rel_tl)
  if ttc_tl > 9.0:
    return None
  if lead_one is not None and bool(getattr(lead_one, "present", False)):
    d_lead = float(getattr(lead_one, "dRel", 0.0) or 0.0)
    if math.isfinite(d_lead) and d_lead > 0.0 and d_lead <= d_tl + 1.5:
      return None
  v_tl = max(0.0, v_tl_kph * CV.KPH_TO_MS)
  buf_m = min(4.0, max(1.5, d_tl * 0.18))
  tl_comfort_brake = min(float(comfort_brake), 2.0)
  x_t = np.maximum(0.0, (d_tl + buf_m) + v_tl * T_IDXS_MPC)
  v_t = np.full_like(T_IDXS_MPC, v_tl, dtype=np.float64)
  return x_t + get_stopped_equivalence_factor(v_t, brake=tl_comfort_brake)

J_CRUISE_VALS = [1.6, 1.2, 0.8, 0.6]
J_CRUISE_BP = [0., 10.0, 25., 40.]
A_CRUISE_MIN = -0.5
A_FORCE_DECEL_MIN = -1.2  # unresponsive driver, soft disable
CLOSE_STOP_DIST = 3.0     # m
CLOSE_STOP_V_EGO = 0.6    # m/s
CLOSE_STOP_V_LEAD = 0.5   # m/s
V_CLU_RATIO_FILTER_TAU = 10.0
V_CLU_RATIO_MIN_V_EGO = 6.0
V_CLU_RATIO_RANGE = (0.85, 1.05)
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]

LEAD_LAUNCH_MIN_D_MAX_M = 15.0
LEAD_LAUNCH_SAFE_D_MIN_M = 3.0
LEAD_LAUNCH_E2E_BRAKE_GUARD = -0.30
LEAD_LAUNCH_RELEASE_V_EGO = 2.2
LEAD_LAUNCH_CONFIRM_FRAMES = 3
LEAD_LAUNCH_MAX_HOLD_S = 5.0

OPEN_ROAD_MIN_V_EGO = 13.89          # 50 km/h activate floor (protects city intersections)
OPEN_ROAD_RELEASE_V_EGO = 12.5       # 45 km/h hysteresis release
OPEN_ROAD_GAP_ON_MS = 1.4            # ~5 km/h below v_cruise to activate
OPEN_ROAD_GAP_OFF_MS = 0.25          # ~0.9 km/h below v_cruise to release
OPEN_ROAD_E2E_BRAKE_GUARD = -0.18    # Release immediately if E2E wants braking
OPEN_ROAD_PLAN_BRAKE_GUARD = -3.0    # Release if 10s E2E plan predicts >11 km/h slowdown ahead
OPEN_ROAD_CURVE_OFFSET_GUARD = -0.05 # Release on any CurveSpeed decel
OPEN_ROAD_MAX_CURV = 0.0025          # R < 400m curve -> keep full E2E
OPEN_ROAD_RELEASE_MAX_CURV = 0.0032  # Hysteresis on gentle highway curves while active
OPEN_ROAD_MIN_LEAD_D_M = 55.0        # Require clear road ahead
OPEN_ROAD_MIN_LEAD_TIME_S = 2.5
OPEN_ROAD_CONFIRM_FRAMES = 6         # 0.30s confirmation at 20Hz
OPEN_ROAD_RAMP_S = 0.8               # Smooth ramp-in duration
OPEN_ROAD_RAMP_DOWN_S = 0.8          # Smooth ramp-out on non-safety exit (prevents step drops)


class OpenRoadCruiseGuard:
  """Relaxes conservative E2E speed capping on clear highway/open-road cruise while preserving braking/lead/curve safety."""

  def __init__(self):
    self.active = False
    self.confirm_frames = 0
    self.alpha = 0.0

  def reset(self):
    self.active = False
    self.confirm_frames = 0
    self.alpha = 0.0

  @staticmethod
  def _lead_too_close(lead, min_dist: float) -> bool:
    if lead is None or not getattr(lead, 'present', False):
      return False
    d_rel = float(getattr(lead, 'dRel', 0.0))
    return (not math.isfinite(d_rel)) or (d_rel < min_dist)

  def update(self, *, enabled: bool, reset: bool, v_cruise_initialized: bool, force_decel: bool,
             v_ego: float, v_cruise: float, lead_one, lead_two,
             a_target_mpc: float, should_stop_mpc: bool,
             a_target_e2e: float, should_stop_e2e: bool,
             a_cruise: float, cruise_should_stop: bool,
             curve_offset: float, desired_curvature: float, plan_ahead: float, dt: float) -> float:
    if (not enabled or reset or not v_cruise_initialized or force_decel
        or should_stop_e2e or should_stop_mpc or cruise_should_stop):
      self.reset()
      return 0.0

    min_lead_dist = max(OPEN_ROAD_MIN_LEAD_D_M, v_ego * OPEN_ROAD_MIN_LEAD_TIME_S)
    safety_block = (
      a_target_mpc <= 0.05
      or a_target_e2e < OPEN_ROAD_E2E_BRAKE_GUARD
      or plan_ahead < OPEN_ROAD_PLAN_BRAKE_GUARD
      or curve_offset < OPEN_ROAD_CURVE_OFFSET_GUARD
      or self._lead_too_close(lead_one, min_lead_dist)
      or self._lead_too_close(lead_two, min_lead_dist)
    )
    if safety_block:
      self.reset()
      return 0.0

    min_v = OPEN_ROAD_RELEASE_V_EGO if self.active else OPEN_ROAD_MIN_V_EGO
    min_gap = OPEN_ROAD_GAP_OFF_MS if self.active else OPEN_ROAD_GAP_ON_MS
    max_curv = OPEN_ROAD_RELEASE_MAX_CURV if self.active else OPEN_ROAD_MAX_CURV
    v_gap = v_cruise - v_ego

    clear_road = (
      v_ego >= min_v
      and v_gap >= min_gap
      and a_cruise > a_target_e2e + 0.02
      and a_cruise > 0.05
      and abs(desired_curvature) <= max_curv
    )

    if not clear_road:
      self.confirm_frames = 0
      if self.active and self.alpha > 0.0:
        self.alpha = max(0.0, self.alpha - dt / OPEN_ROAD_RAMP_DOWN_S)
        if self.alpha <= 0.0:
          self.active = False
        return self.alpha
      self.reset()
      return 0.0

    if not self.active:
      self.confirm_frames += 1
      if self.confirm_frames >= OPEN_ROAD_CONFIRM_FRAMES:
        self.active = True
        self.alpha = min(1.0, dt / OPEN_ROAD_RAMP_S)
      else:
        return 0.0
    else:
      self.alpha = min(1.0, self.alpha + dt / OPEN_ROAD_RAMP_S)

    return self.alpha


class StandstillLeadLaunchGuard:
  """Releases E2E standstill hold when a confirmed radar lead pulls away while MPC is clear."""

  def __init__(self):
    self.min_d: float | None = None
    self.confirm_frames = 0
    self.hold_time = 0.0
    self.active = False

  def reset(self):
    self.min_d = None
    self.confirm_frames = 0
    self.hold_time = 0.0
    self.active = False

  def update(self, reset: bool, v_ego: float, standstill: bool, lead_one,
             a_target_mpc: float, should_stop_mpc: bool, a_target_e2e: float,
             cruise_should_stop: bool, v_cruise: float, force_decel: bool, dt: float) -> bool:
    lead_present = bool(lead_one is not None and getattr(lead_one, 'present', False) and getattr(lead_one, 'radar', False))
    d_rel = float(getattr(lead_one, 'dRel', -1.0)) if lead_present else -1.0
    v_lead = float(getattr(lead_one, 'vLead', 0.0)) if lead_present else 0.0
    lead_radar_ok = lead_present and math.isfinite(d_rel) and math.isfinite(v_lead) and d_rel > 0.5

    if reset or force_decel or v_cruise <= 1.0 or not lead_radar_ok or a_target_e2e < LEAD_LAUNCH_E2E_BRAKE_GUARD or v_ego >= LEAD_LAUNCH_RELEASE_V_EGO:
      self.active = False
      self.confirm_frames = 0
      self.hold_time = 0.0
      if reset or v_ego >= 1.0 or not lead_radar_ok:
        self.min_d = None
      return False

    stopped = (v_ego < 0.4) or standstill
    if stopped and d_rel <= LEAD_LAUNCH_MIN_D_MAX_M:
      if self.min_d is None:
        if v_lead < 0.8 or d_rel < 10.0:
          self.min_d = d_rel
      elif d_rel < self.min_d:
        self.min_d = d_rel

    if self.active:
      if v_ego < 0.3:
        self.hold_time += dt
      else:
        self.hold_time = 0.0
      still_needed = (
        d_rel >= LEAD_LAUNCH_SAFE_D_MIN_M
        and a_target_mpc > 0.05
        and not should_stop_mpc
        and not cruise_should_stop
        and a_target_e2e < a_target_mpc
        and self.hold_time < LEAD_LAUNCH_MAX_HOLD_S
      )
      if not still_needed:
        self.active = False
        self.confirm_frames = 0
        self.hold_time = 0.0
      return self.active

    if stopped and self.min_d is not None:
      delta_d = d_rel - self.min_d
      departing = (
        (v_lead >= 0.9 and delta_d >= 0.45)
        or (v_lead >= 0.5 and delta_d >= 1.1)
        or (delta_d >= 1.8 and v_lead >= 0.15)
      )
      safe_mpc = (
        d_rel >= LEAD_LAUNCH_SAFE_D_MIN_M
        and a_target_mpc >= 0.15
        and not should_stop_mpc
        and not cruise_should_stop
      )
      if departing and safe_mpc:
        self.confirm_frames += 1
        if self.confirm_frames >= LEAD_LAUNCH_CONFIRM_FRAMES:
          self.active = True
          self.hold_time = 0.0
      else:
        self.confirm_frames = 0
    else:
      self.confirm_frames = 0

    return self.active


def compute_overtake_accel_ceiling(
  a_max_car: float,
  atc_shm: dict | None,
  *,
  v_cruise_initialized: bool,
  force_decel: bool,
  cutin_obs: object,
  target_lane_obs: object,
  desired_curv: float,
  curve_offset: float,
  lead_one: object,
) -> tuple[float, bool]:
  """Temporarily lift highway cruise accel ceiling (e.g. 0.325 -> 0.90~1.35 m/s^2) during safe overtake."""
  if (
    not v_cruise_initialized
    or force_decel
    or cutin_obs is not None
    or target_lane_obs is not None
    or not isinstance(atc_shm, dict)
  ):
    return float(a_max_car), False
  stage = str(atc_shm.get("overtake_stage") or "none")
  if stage not in ("changing_left", "passing"):
    return float(a_max_car), False
  cap = float(atc_shm.get("overtake_accel_cap") or 0.0)
  if not (math.isfinite(cap) and 0.5 <= cap <= 1.5):
    return float(a_max_car), False
  if not math.isfinite(desired_curv) or abs(desired_curv) > 0.0018:
    return float(a_max_car), False
  if curve_offset < OPEN_ROAD_CURVE_OFFSET_GUARD:
    return float(a_max_car), False
  min_lead_clear_m = 30.0 if stage == "changing_left" else 55.0
  if getattr(lead_one, 'present', False):
    d_rel = float(getattr(lead_one, 'dRel', 0.0) or 0.0)
    if math.isfinite(d_rel) and d_rel < min_lead_clear_m:
      return float(a_max_car), False
  return min(1.5, max(float(a_max_car), cap)), True


def get_cruise_accel(v_cruise, v_ego, a_cruise_prev, a_target_prev, dt, a_min=A_CRUISE_MIN, a_max=ACCEL_MAX):
  target_accel = float(np.clip(v_cruise - v_ego, a_min, a_max))
  j_cruise = np.interp(v_ego, J_CRUISE_BP, J_CRUISE_VALS)
  target_accel = float(np.clip(target_accel, min(a_cruise_prev, a_target_prev) - j_cruise * dt, a_cruise_prev + j_cruise * dt))

  return target_accel


class LongitudinalPlanner:
  def __init__(self, CP, init_v=0.0, init_a=0.0, dt=DT_MDL):
    self.CP = CP
    self.mpc = LongitudinalMpc(dt=dt)
    self.fcw = False
    self.dt = dt
    self.accel_boost = AccelBoost()
    self.curve_speed = CurveSpeed(dt)
    self.lead_launch_guard = StandstillLeadLaunchGuard()
    self.open_road_guard = OpenRoadCruiseGuard()
    self.cits_tl_ctrl = CitsTrafficLightController()
    self.dynamic_gap = DynamicGapController()
    self.front_green = FrontGreenController()
    self.free_road_raise = FreeRoadRaise()
    self.follow_boost = FollowBoost()
    self.launch_enhancer = LaunchEnhancer()
    self.decision_tracer = LongDecisionTracer()
    self._ev4_shm_cache: dict | None = None
    self._atc_shm_cache: dict | None = None
    self._ev4_shm_poll_mono: float = 0.0
    self._get_pid_accel_limits = None
    try:
      brand = getattr(CP, 'brand', None)
      if brand:
        mod = __import__(f"opendbc.car.{brand}.interface", fromlist=['CarInterface'])
        car_if = getattr(mod, 'CarInterface', None)
        if car_if is not None and hasattr(car_if, 'get_pid_accel_limits'):
          self._get_pid_accel_limits = car_if.get_pid_accel_limits
    except Exception:
      self._get_pid_accel_limits = None

    self.v_desired_filter = FirstOrderFilter(init_v, 2.0, self.dt)
    self.v_clu_ratio_filter = FirstOrderFilter(1.0, V_CLU_RATIO_FILTER_TAU, self.dt, initialized=False)
    self.a_cruise = init_a
    self.output_a_target = init_a
    self.output_should_stop = False

    self.v_desired_trajectory = np.zeros(CONTROL_N)
    self.a_desired_trajectory = np.zeros(CONTROL_N)
    self.j_desired_trajectory = np.zeros(CONTROL_N)

  def _car_accel_limits(self, v_ego: float, v_cruise: float) -> tuple[float, float]:
    if self._get_pid_accel_limits is not None:
      try:
        a_min, a_max = self._get_pid_accel_limits(self.CP, v_ego, v_cruise)
        if math.isfinite(a_min) and math.isfinite(a_max) and a_max > 0.0:
          return max(float(ACCEL_MIN), float(a_min)), min(float(ACCEL_MAX), float(a_max))
      except Exception:
        pass
    return float(ACCEL_MIN), float(ACCEL_MAX)

  def update(self, sm):
    v_ego = sm['carState'].vEgo
    personality = sm['selfdriveState'].personality
    v_cruise_kph = min(sm['carState'].vCruise, V_CRUISE_MAX)
    v_cruise = v_cruise_kph * CV.KPH_TO_MS
    v_clu_ratio_raw = float(sm['carState'].exState.vCluRatio)
    if v_ego >= V_CLU_RATIO_MIN_V_EGO and V_CLU_RATIO_RANGE[0] <= v_clu_ratio_raw <= V_CLU_RATIO_RANGE[1]:
      self.v_clu_ratio_filter.update(v_clu_ratio_raw)
    if self.v_clu_ratio_filter.initialized and V_CLU_RATIO_RANGE[0] <= self.v_clu_ratio_filter.x <= V_CLU_RATIO_RANGE[1]:
      v_cruise = v_cruise * self.v_clu_ratio_filter.x
    elif 0.5 < v_clu_ratio_raw <= V_CLU_RATIO_RANGE[1]:
      v_cruise = v_cruise * v_clu_ratio_raw
    a_min_car, a_max_car = self._car_accel_limits(v_ego, v_cruise)
    a_cruise_min = A_CRUISE_MIN
    if sm['controlsState'].forceDecel:
      v_cruise = 0.0
      a_cruise_min = A_FORCE_DECEL_MIN

    long_control_off = sm['controlsState'].longControlState == LongCtrlState.off

    # Reset current state when not engaged, or user is controlling the speed
    reset_state = long_control_off if self.CP.openpilotLongitudinalControl else not sm['selfdriveState'].enabled
    # PCM cruise speed may be updated a few cycles later, check if initialized
    v_cruise_initialized = sm['carState'].vCruise != V_CRUISE_UNSET
    decel_assist_active = (not long_control_off) and (not v_cruise_initialized)
    reset_state = (reset_state or (not v_cruise_initialized and not decel_assist_active)
                   or sm['carState'].gasPressed or sm['carState'].brakePressed)

    if reset_state:
      self.v_desired_filter.x = v_ego
      self.output_a_target = np.clip(sm['carState'].aEgo, a_min_car, a_max_car)
      self.a_cruise = self.output_a_target if v_cruise_initialized else a_max_car
      self.accel_boost.reset()
      self.curve_speed.reset()
      self.open_road_guard.reset()
      self.launch_enhancer.reset()

    # Prevent divergence, smooth in current v_ego
    self.v_desired_filter.x = max(0.0, self.v_desired_filter.update(v_ego))
    # During low-speed braking or close lead approach, prevent v_desired_filter from
    # lagging below real v_ego (otherwise MPC assumes v=0 and releases brakes while creeping).
    lead_one_now = sm['radarState'].leadOne
    close_lead_now = bool(
      getattr(lead_one_now, 'present', False)
      and math.isfinite(lead_one_now.dRel)
      and lead_one_now.dRel < 25.0
    )
    if not reset_state and (self.output_a_target < -0.05 or close_lead_now) and v_ego < 8.0:
      self.v_desired_filter.x = max(self.v_desired_filter.x, max(0.0, v_ego - 0.15))

    # No change cost when user is controlling the speed, or when standstill
    prev_accel_constraint = not (reset_state or sm['carState'].standstill)

    # Poll EV4 multi-radar, chassis/weather & ATC status SHM before dynamic gap & C-ITS updates
    long_active_now = (not long_control_off) and v_cruise_initialized
    poll_interval_s = 0.05 if long_active_now else 0.25
    now_m = time.monotonic()
    if (now_m - self._ev4_shm_poll_mono) >= poll_interval_s:
      self._ev4_shm_poll_mono = now_m
      try:
        self._ev4_shm_cache = read_ev4_adas_navi_shm()
      except Exception:
        self._ev4_shm_cache = None
      if long_active_now:
        try:
          self._atc_shm_cache = read_ev4_atc_status_shm(max_age_s=1.5)
        except Exception:
          self._atc_shm_cache = None
      else:
        self._atc_shm_cache = None

    has_sm_data = hasattr(sm, 'data')
    has_navi_obs = ('naviObstacles' in sm.data) if has_sm_data else ('naviObstacles' in sm)
    has_navi_data = ('naviData' in sm.data) if has_sm_data else ('naviData' in sm)
    navi_obstacles = sm['naviObstacles'] if has_navi_obs else None
    navi_data = sm['naviData'] if (has_navi_data and (sm.alive.get('naviData', False) if hasattr(sm, 'alive') else True)) else None
    navi_updated = bool(sm.updated.get('naviData', False)) if (has_navi_data and hasattr(sm, 'updated')) else False
    try:
      cits_enabled = float(ntune_scc_get('citsTrafficLightStop')) >= 0.5
      cits_offset_m = float(ntune_scc_get('citsStopLineOffset'))
      stop_dist_m = float(ntune_scc_get('stopDistance'))
      follow_factor = float(ntune_scc_get('followDistanceFactor'))
      dyn_gap_enabled = float(ntune_scc_get('dynamicAutoGap')) >= 0.5
    except Exception:
      cits_enabled = True
      cits_offset_m = 0.0
      stop_dist_m = 5.0
      follow_factor = 1.0
      dyn_gap_enabled = True

    cs_gap = sm['carState']
    rs_gap = sm['radarState']
    dyn_state = self.dynamic_gap.update(
      v_ego=v_ego,
      cruise_gap=int(getattr(cs_gap.cruiseState, 'leadDistanceBars', 0) or 0),
      dynamic_enabled=dyn_gap_enabled,
      follow_factor=follow_factor,
      stop_distance_setting=stop_dist_m,
      personality=personality,
      lead_one=rs_gap.leadOne,
      lead_two=rs_gap.leadTwo,
      ev4_shm=self._ev4_shm_cache,
      stock_fcw=bool(getattr(cs_gap, 'stockFcw', False)),
      stock_aeb=bool(getattr(cs_gap, 'stockAeb', False)),
      dt=self.dt,
      reset=reset_state,
      long_active=long_active_now,
    )
    self.dynamic_gap.maybe_write_shm()
    eff_t_follow = float(dyn_state["eff_t_follow"])
    eff_stop_dist = float(dyn_state["eff_stop_dist"])

    cits_obs, cits_should_stop = self.cits_tl_ctrl.update(
      enabled=cits_enabled,
      stop_offset_m=cits_offset_m,
      stop_distance=eff_stop_dist,
      v_ego=v_ego,
      standstill=bool(sm['carState'].standstill),
      gas_pressed=bool(sm['carState'].gasPressed),
      left_blinker=bool(sm['carState'].leftBlinker),
      right_blinker=bool(sm['carState'].rightBlinker),
      long_active=long_active_now,
      navi_data=navi_data,
      navi_updated=navi_updated,
      dt=self.dt,
    )
    self.cits_tl_ctrl.maybe_write_shm()
    extra_obstacles = [cits_obs] if cits_obs is not None else []

    cutin_obs = None
    target_lane_obs = None
    try:
      cutin_enabled = float(ntune_scc_get('ev4MultiRadarCutin')) >= 0.5
      comfort_brake = float(ntune_scc_get('comportBrake'))
    except Exception:
      cutin_enabled = True
      comfort_brake = 2.6

    # EV4 Bus 1 multi-radar anticipatory Cut-in (>=12 km/h) & Target-Lane Speed-Matching (>=30 km/h) obstacles
    if cutin_enabled and (not long_control_off) and v_cruise_initialized and v_ego >= 3.3:
      cs_now = sm['carState']
      mr = self._ev4_shm_cache.get("multi_radar") if isinstance(self._ev4_shm_cache, dict) else None
      if not (cs_now.gasPressed or cs_now.leftBlinker or cs_now.rightBlinker):
        ci = mr.get("cutin") if isinstance(mr, dict) else None
        if isinstance(ci, dict) and bool(ci.get("active")):
          d_ci = float(ci.get("dist_m", 0.0) or 0.0)
          v_ci = max(0.0, float(ci.get("v_abs_ms", 0.0) or 0.0))
          y_ci_abs = abs(float(ci.get("y_lat_m", 9.9) or 9.9))
          lo = sm['radarState'].leadOne
          # Corner/multi-radar reads 2-3.5m shorter than front SCC leadOne on the same in-lane car (|y| < 1.05m):
          # use 4.5m dedup margin in-lane so we never double-brake behind our own radar-tracked lead car!
          lead_margin_m = 4.5 if y_ci_abs < 1.05 else 1.5
          lead_closer = bool(getattr(lo, "present", False) and float(lo.dRel) <= d_ci + lead_margin_m)
          if 1.0 <= d_ci <= 38.0 and not lead_closer:
            # Zero extra buffer at <=8m for immediate bumper-close cut-in protection, gentle buffer at mid-range
            buf_m = min(1.5, max(0.0, (d_ci - 8.0) * 0.12))
            x_t = np.maximum(0.0, (d_ci + buf_m) + v_ci * T_IDXS_MPC)
            v_t = np.full_like(T_IDXS_MPC, v_ci, dtype=np.float64)
            cutin_obs = x_t + get_stopped_equivalence_factor(v_t, brake=comfort_brake)
            extra_obstacles.append(cutin_obs)
      if v_ego >= 8.3 and not cs_now.gasPressed and isinstance(mr, dict):
        meta_now = sm['modelV2'].meta
        target_lane_obs = compute_target_lane_obstacle(
          lc_state=meta_now.laneChangeState,
          lc_dir=meta_now.laneChangeDirection,
          v_ego=v_ego,
          multi_radar=mr,
          lead_one=sm['radarState'].leadOne,
          comfort_brake=comfort_brake,
        )
        if target_lane_obs is not None:
          extra_obstacles.append(target_lane_obs)

    extra_obstacles_arg = extra_obstacles if extra_obstacles else None

    self.mpc.set_weights(prev_accel_constraint, personality=personality)
    if self.CP.openpilotLongitudinalControl:
      self.mpc.set_cur_state(self.v_desired_filter.x, self.output_a_target)
      self.mpc.update(sm['modelV2'], sm['radarState'], personality=personality, carstate=sm['carState'],
                      navi_obstacles=navi_obstacles, extra_obstacles=extra_obstacles_arg,
                      t_follow_override=eff_t_follow, stop_distance_override=eff_stop_dist)
    else:
      self.mpc.set_cur_state(v_ego, sm['carState'].aEgo)
      self.mpc.update(None, sm['radarState'], personality=personality, carstate=sm['carState'],
                      navi_obstacles=navi_obstacles, extra_obstacles=extra_obstacles_arg,
                      t_follow_override=eff_t_follow, stop_distance_override=eff_stop_dist)

    self.v_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.v_solution)
    self.a_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.a_solution)
    self.j_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC[:-1], self.mpc.j_solution)

    # TODO counter is only needed because radar is glitchy, remove once radar is gone
    self.fcw = self.mpc.crash_cnt > 2 and not sm['carState'].standstill
    if self.fcw:
      cloudlog.info("FCW triggered")

    # Save starting point for next iteration
    a_prev = self.output_a_target

    action_t = ntune_scc_get('longActuatorDelay') + DT_MDL
    output_a_target_mpc = get_accel_from_plan(self.v_desired_trajectory, self.a_desired_trajectory, CONTROL_N_T_IDX,
                                              action_t=action_t)
    lead_one_stop = sm['radarState'].leadOne
    stopped_lead_close = bool(
      getattr(lead_one_stop, 'present', False)
      and math.isfinite(lead_one_stop.dRel) and math.isfinite(lead_one_stop.vLead)
      and 0.5 < lead_one_stop.dRel <= (eff_stop_dist + 1.5)
      and lead_one_stop.vLead < 0.5
    )
    mpc_v_target = float(np.interp(action_t, CONTROL_N_T_IDX, self.v_desired_trajectory))
    output_should_stop_mpc = (
      should_stop(v_ego, output_a_target_mpc)
      or (v_ego < 0.75 and output_a_target_mpc < 0.05 and (stopped_lead_close or mpc_v_target < 0.35))
      or cits_should_stop
    )
    curve_offset = self.curve_speed.update(sm['modelV2'], sm['vehicleParameters'].roll)
    output_a_target_e2e = sm['modelV2'].action.desiredAcceleration + curve_offset
    output_should_stop_e2e = sm['modelV2'].action.shouldStop
    raw_should_stop_e2e = bool(output_should_stop_e2e)
    desired_curv = float(sm['modelV2'].action.desiredCurvature)

    # FSD v3 Overtake Punch Acceleration: unlock highway accel ceiling (0.325 -> 0.90..1.35 m/s^2)
    # when actively overtaking on a straight clear road (strictly bounded <= 1.5 m/s^2, below Panda +2.0 limit).
    atc_pass = self._atc_shm_cache
    a_max_car, overtake_punch_active = compute_overtake_accel_ceiling(
      a_max_car,
      atc_pass,
      v_cruise_initialized=(v_cruise_initialized and not reset_state),
      force_decel=bool(sm['controlsState'].forceDecel),
      cutin_obs=cutin_obs,
      target_lane_obs=target_lane_obs,
      desired_curv=desired_curv,
      curve_offset=curve_offset,
      lead_one=lead_one_now,
    )

    if v_cruise_initialized or sm['controlsState'].forceDecel:
      # Steer-limit-aware curve decel cap: widen -0.5 -> -1.2 m/s^2 only on sharp steer-saturating bends
      try:
        use_curve_steer_decel = float(ntune_scc_get('curveSteerDecel')) >= 0.5
      except Exception:
        use_curve_steer_decel = True
      cs_clu_tmp = float(getattr(sm['carState'], 'vCruiseCluster', 0.0) or 0.0)
      curve_cap_on = (curve_offset < -0.02) or (0.0 < v_cruise_kph < cs_clu_tmp - 0.5 and 0.0 < cs_clu_tmp < 250.0)
      if use_curve_steer_decel and curve_cap_on and not sm['controlsState'].forceDecel:
        if curve_over_steer_limit(sm['modelV2'], v_ego, float(sm['vehicleParameters'].roll)):
          a_cruise_min = A_FORCE_DECEL_MIN
      self.a_cruise = get_cruise_accel(
        v_cruise, self.v_desired_filter.x, self.a_cruise, self.output_a_target, self.dt,
        a_min=a_cruise_min, a_max=a_max_car,
      )
      cruise_should_stop = should_stop(v_ego, self.a_cruise)
    else:
      # Cruise is inactive (e.g. MAD steering-only): never let reset aEgo regen leak into a_cruise.
      self.a_cruise = a_max_car
      cruise_should_stop = False

    if stopped_lead_close:
      self.accel_boost.reset()
    else:
      output_a_target_e2e = self.accel_boost.update(sm, output_a_target_e2e, curve_offset)

    # Read enhancement toggles safely
    try:
      fg_enabled = float(ntune_scc_get('frontGreenGo')) >= 0.5
    except Exception:
      fg_enabled = True
    try:
      city_raise_enabled = float(ntune_scc_get('cityFreeRoadBoost')) >= 0.5
    except Exception:
      city_raise_enabled = True
    try:
      follow_boost_enabled = float(ntune_scc_get('followLeadBoost')) >= 0.5
    except Exception:
      follow_boost_enabled = True

    cits_active_now = bool(cits_should_stop or cits_obs is not None)
    cs_clu_ref = float(getattr(sm['carState'], 'vCruiseCluster', 0.0) or 0.0)
    cap_active_now = bool(0.0 < v_cruise_kph < (cs_clu_ref - 0.5) and 0.0 < cs_clu_ref < 250.0)
    gap_bar_now = int(getattr(sm['carState'].cruiseState, 'leadDistanceBars', 0) or 2)
    has_any_lead = bool(
      getattr(lead_one_now, 'present', False)
      or getattr(sm['radarState'].leadTwo, 'present', False)
    )

    # Compute 6s model plan speed drop for FreeRoadRaise safety gate
    plan_drop_6s_ms = 0.0
    try:
      vel_m = getattr(sm['modelV2'], 'velocity', None)
      vx_m = getattr(vel_m, 'x', None) if vel_m is not None else None
      if vx_m is not None and len(vx_m) >= 6:
        idx_6s = min(len(vx_m) - 1, 25)  # T_IDXS[25] = 6.10s
        plan_drop_6s_ms = max(0.0, float(vx_m[0]) - min(float(vx_m[i]) for i in range(1, idx_6s + 1)))
      model_end_v_ms = float(vx_m[len(vx_m) - 1]) if (vx_m is not None and len(vx_m) >= 2) else None
    except Exception:
      model_end_v_ms = None

    # Front green-light auto-launch (yields strictly to C-ITS)
    # Align `stopped` with front_greend (`standstill and v_ego < 0.1`); FrontGreenController holds launch rollout to 2.2 m/s
    is_stopped_now = bool(sm['carState'].standstill and abs(v_ego) < 0.1)
    fg_go = self.front_green.update(
      enabled=(fg_enabled and not reset_state and v_cruise_initialized and not sm['controlsState'].forceDecel),
      dt=self.dt,
      stopped=is_stopped_now,
      cits_active=cits_active_now,
      radar_state=sm['radarState'],
      model_v2=sm['modelV2'],
      blinker_active=bool(sm['carState'].leftBlinker or sm['carState'].rightBlinker),
      v_ego=v_ego,
      a_e2e=output_a_target_e2e,
    )

    # City/suburban (<52 km/h) clear-road raise (lifts model candidate only, never exceeds MPC/cruise)
    if not reset_state and v_cruise_initialized and not sm['controlsState'].forceDecel:
      city_raise_a = self.free_road_raise.update(
        enabled=city_raise_enabled,
        dt=self.dt,
        v_ego=v_ego,
        v_cruise=v_cruise,
        a_e2e=output_a_target_e2e,
        should_stop_e2e=bool(output_should_stop_e2e),
        gap_bar=gap_bar_now,
        has_lead=has_any_lead,
        cap_active=cap_active_now,
        curve_offset=curve_offset,
        cits_active=cits_active_now,
        plan_drop_6s_ms=plan_drop_6s_ms,
        extra_obstacle=(cutin_obs is not None or target_lane_obs is not None),
      )
      if city_raise_a is not None:
        output_a_target_e2e = max(output_a_target_e2e, city_raise_a)

      # Accelerating-lead follow boost (3-tier hysteresis + 1s cooldown)
      l_present = bool(getattr(lead_one_now, 'present', False))
      l_radar = bool(getattr(lead_one_now, 'radar', False))
      l_prob = float(getattr(lead_one_now, 'modelProb', 0.0) or 0.0)
      l_vrel = float(getattr(lead_one_now, 'vRel', 0.0) or 0.0)
      l_alead = float(getattr(lead_one_now, 'aLeadK', 0.0) or 0.0)
      f_boost = self.follow_boost.update(
        enabled=follow_boost_enabled,
        dt=self.dt,
        v_ego=v_ego,
        gap_bar=gap_bar_now,
        a_e2e=output_a_target_e2e,
        has_radar_lead=(l_present and l_radar),
        lead_model_prob=l_prob,
        v_rel=l_vrel,
        a_lead=l_alead,
        cits_active=cits_active_now,
        cap_active=cap_active_now,
        should_stop=bool(output_should_stop_mpc or output_should_stop_e2e),
      )
      if f_boost > 0.0:
        output_a_target_e2e += f_boost
    else:
      self.free_road_raise.reset()
      self.follow_boost.reset()

    # Honor modelV2.action.shouldStop cleanly below 1.2 m/s while still releasing when AccelBoost commands launch (>= 0.1).
    output_should_stop_e2e = bool(output_should_stop_e2e) and (output_a_target_e2e < 0.1) and (v_ego < 1.2)

    base_lead_launch = self.lead_launch_guard.update(
      reset=reset_state,
      v_ego=v_ego,
      standstill=bool(sm['carState'].standstill),
      lead_one=sm['radarState'].leadOne,
      a_target_mpc=output_a_target_mpc,
      should_stop_mpc=output_should_stop_mpc,
      a_target_e2e=output_a_target_e2e,
      cruise_should_stop=cruise_should_stop,
      v_cruise=v_cruise,
      force_decel=bool(sm['controlsState'].forceDecel),
      dt=self.dt,
    )
    launch_enh_enabled = (
      (not reset_state)
      and v_cruise_initialized
      and (not sm['controlsState'].forceDecel)
      and (not cits_active_now)
      and v_cruise > 1.0
      and (not output_should_stop_mpc)
      and (not cruise_should_stop)
      and (output_a_target_mpc > 0.05 if (base_lead_launch or self.launch_enhancer.rolling_active) else output_a_target_mpc >= 0.15)
      and output_a_target_e2e >= LEAD_LAUNCH_E2E_BRAKE_GUARD
    )
    raw_lead_d = getattr(lead_one_now, 'dRel', None)
    raw_lead_v = getattr(lead_one_now, 'vLead', None)
    launch_info = self.launch_enhancer.update(
      dt=self.dt,
      stopped=bool(sm['carState'].standstill or v_ego < 0.4),
      v_ego=v_ego,
      lead_present=bool(getattr(lead_one_now, 'present', False)),
      lead_radar=bool(getattr(lead_one_now, 'radar', False)),
      lead_d_rel=(float(raw_lead_d) if raw_lead_d is not None else 999.0),
      lead_v_lead=(float(raw_lead_v) if raw_lead_v is not None else 0.0),
      model_end_v_ms=model_end_v_ms,
      base_lead_launch=base_lead_launch,
      front_green_go=fg_go,
      a_e2e=output_a_target_e2e,
      enabled=launch_enh_enabled,
    )
    lead_launch_override = bool(launch_info["allow_lead_launch"] or fg_go)
    # 0.5s standing release confirmation guard prevents chatter when model shouldStop briefly flips False
    if (sm['carState'].standstill or v_ego < 0.4) and not reset_state and (raw_should_stop_e2e or self.output_should_stop) and not lead_launch_override and not launch_info["release_confirmed"]:
      output_should_stop_e2e = True

    pos = sm['modelV2'].position
    plan_ahead = (float(pos.x[-1]) / float(pos.t[-1]) - max(v_ego, 1.0)) if (len(pos.x) and len(pos.t) and pos.t[-1] > 0.1) else 0.0
    try:
      autospeed_enabled = float(ntune_scc_get('autospeed')) >= 0.5
    except Exception:
      autospeed_enabled = True
    try:
      open_road_enabled = float(ntune_scc_get('openRoadCruiseBoost')) >= 0.5
    except Exception:
      open_road_enabled = True

    open_road_alpha = self.open_road_guard.update(
      enabled=(autospeed_enabled and open_road_enabled and cutin_obs is None and target_lane_obs is None),
      reset=reset_state,
      v_cruise_initialized=v_cruise_initialized,
      force_decel=bool(sm['controlsState'].forceDecel),
      v_ego=v_ego,
      v_cruise=v_cruise,
      lead_one=sm['radarState'].leadOne,
      lead_two=sm['radarState'].leadTwo,
      a_target_mpc=output_a_target_mpc,
      should_stop_mpc=output_should_stop_mpc,
      a_target_e2e=output_a_target_e2e,
      should_stop_e2e=output_should_stop_e2e,
      a_cruise=self.a_cruise,
      cruise_should_stop=cruise_should_stop,
      curve_offset=curve_offset,
      desired_curvature=desired_curv,
      plan_ahead=plan_ahead,
      dt=self.dt,
    )

    # Smart Overtake v2/v3 passing acceleration release: prevent E2E from holding back during clean passing
    if overtake_punch_active or (
      not reset_state
      and v_cruise_initialized
      and not sm['controlsState'].forceDecel
      and cutin_obs is None
      and target_lane_obs is None
      and isinstance(atc_pass, dict)
      and atc_pass.get("overtake_stage") == "passing"
      and float(atc_pass.get("overtake_boost_kph") or 0.0) > 0.0
      and abs(desired_curv) <= 0.0018
      and curve_offset >= OPEN_ROAD_CURVE_OFFSET_GUARD
      and not (getattr(lead_one_now, 'present', False) and math.isfinite(lead_one_now.dRel) and lead_one_now.dRel < 45.0)
    ):
      open_road_alpha = max(open_road_alpha, 0.92 if overtake_punch_active else 0.90)

    if not autospeed_enabled or lead_launch_override:
      candidates = [(output_a_target_mpc, self.mpc.source, output_should_stop_mpc),
                    (self.a_cruise, LongitudinalPlanSource.cruise, cruise_should_stop)]
    elif open_road_alpha > 0.0:
      a_open_road = output_a_target_e2e + open_road_alpha * max(0.0, self.a_cruise - output_a_target_e2e)
      candidates = [(output_a_target_mpc, self.mpc.source, output_should_stop_mpc),
                    (self.a_cruise, LongitudinalPlanSource.cruise, cruise_should_stop),
                    (a_open_road, LongitudinalPlanSource.cruise, False)]
    else:
      candidates = [(output_a_target_mpc, self.mpc.source, output_should_stop_mpc),
                    (self.a_cruise, LongitudinalPlanSource.cruise, cruise_should_stop),
                    (output_a_target_e2e, LongitudinalPlanSource.e2e, output_should_stop_e2e)]

    output_a_target, self.mpc.source, _ = min(candidates, key=lambda c: c[0])
    try:
      stop_mask = (1 if output_should_stop_mpc else 0) | (2 if cruise_should_stop else 0) | (4 if output_should_stop_e2e else 0) | (8 if cits_should_stop else 0)
      wait_mask = (1 if fg_go else 0) | (2 if launch_info.get("rolling_30m_go") else 0) | (4 if not launch_info.get("release_confirmed", True) else 0)
      self.decision_tracer.update(str(self.mpc.source), stop_mask, wait_mask)
    except Exception:
      pass
    self.output_should_stop = any(should_stop for _, _, should_stop in candidates)
    # neokii: crawling up close to a stopped lead -> stop now
    lead_close = sm['radarState'].leadOne
    if (
      getattr(lead_close, 'present', False)
      and math.isfinite(lead_close.dRel) and math.isfinite(lead_close.vLead)
      and 0.1 < lead_close.dRel < CLOSE_STOP_DIST
      and lead_close.vLead < CLOSE_STOP_V_LEAD
      and v_ego < CLOSE_STOP_V_EGO
      and output_a_target_mpc < 0.0
    ):
      self.output_should_stop = True
    self.output_a_target = float(np.clip(output_a_target, a_min_car, a_max_car))

    lead_one = sm['radarState'].leadOne
    self.cits_tl_ctrl.maybe_log_diag(
      v_ego=v_ego,
      a_ego=float(sm['carState'].aEgo),
      a_mpc=float(output_a_target_mpc),
      a_target=self.output_a_target,
      mpc_source=str(self.mpc.source),
      should_stop=self.output_should_stop,
      cits_should_stop=bool(cits_should_stop),
      x_virtual=(float(cits_obs[0]) if cits_obs is not None else None),
      long_active=(not long_control_off and v_cruise_initialized),
      gas_pressed=bool(sm['carState'].gasPressed),
      brake_pressed=bool(sm['carState'].brakePressed),
      lead_d=(float(lead_one.dRel) if getattr(lead_one, 'present', False) else None),
    )

    self.v_desired_filter.x = self.v_desired_filter.x + self.dt * (self.output_a_target + a_prev) / 2.0

  def publish(self, sm, pm):
    plan_send = messaging.new_message('longitudinalPlan')

    plan_send.valid = sm.all_checks()

    longitudinalPlan = plan_send.longitudinalPlan
    longitudinalPlan.modelMonoTime = sm.logMonoTime['modelV2']
    longitudinalPlan.processingDelay = (plan_send.logMonoTime - sm.logMonoTime['modelV2']) / 1e9
    longitudinalPlan.solverExecutionTime = self.mpc.solve_time

    longitudinalPlan.speeds = self.v_desired_trajectory.tolist()
    longitudinalPlan.accels = self.a_desired_trajectory.tolist()
    longitudinalPlan.jerks = self.j_desired_trajectory.tolist()

    longitudinalPlan.hasLead = sm['radarState'].leadOne.present or sm['radarState'].leadTwo.present
    longitudinalPlan.longitudinalPlanSource = self.mpc.source
    longitudinalPlan.fcw = self.fcw

    longitudinalPlan.aTarget = float(self.output_a_target)
    longitudinalPlan.shouldStop = bool(self.output_should_stop)
    longitudinalPlan.allowBrake = True

    pm.send('longitudinalPlan', plan_send)
