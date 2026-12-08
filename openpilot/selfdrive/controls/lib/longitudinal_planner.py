#!/usr/bin/env python3
import math
import numpy as np

import openpilot.cereal.messaging as messaging
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.accel_boost import AccelBoost
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc, LongitudinalPlanSource
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import T_IDXS as T_IDXS_MPC
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, get_accel_from_plan, should_stop, smooth_value
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.selfdrive.controls.ntune import ntune_scc_get
from openpilot.common.swaglog import cloudlog

J_CRUISE_VALS = [1.6, 1.2, 0.8, 0.6]
J_CRUISE_BP = [0., 10.0, 25., 40.]
A_CRUISE_MIN = -0.5
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]

LEAD_LAUNCH_MIN_D_MAX_M = 15.0
LEAD_LAUNCH_SAFE_D_MIN_M = 3.0
LEAD_LAUNCH_E2E_BRAKE_GUARD = -0.30
LEAD_LAUNCH_RELEASE_V_EGO = 2.2
LEAD_LAUNCH_CONFIRM_FRAMES = 3
LEAD_LAUNCH_MAX_HOLD_S = 5.0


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


def get_cruise_accel(v_cruise, v_ego, a_cruise_prev, a_target_prev, dt):
  target_accel = smooth_value(v_cruise - v_ego, a_cruise_prev, tau=1.0, dt=dt)
  target_accel = np.clip(target_accel, A_CRUISE_MIN, ACCEL_MAX)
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

    self.v_desired_filter = FirstOrderFilter(init_v, 2.0, self.dt)
    self.a_cruise = init_a
    self.output_a_target = init_a
    self.output_should_stop = False

    self.v_desired_trajectory = np.zeros(CONTROL_N)
    self.a_desired_trajectory = np.zeros(CONTROL_N)
    self.j_desired_trajectory = np.zeros(CONTROL_N)

  def update(self, sm):
    v_ego = sm['carState'].vEgo
    personality = sm['selfdriveState'].personality
    v_cruise_kph = min(sm['carState'].vCruise, V_CRUISE_MAX)
    v_cruise = v_cruise_kph * CV.KPH_TO_MS
    v_clu_ratio = sm['carState'].exState.vCluRatio
    if v_clu_ratio > 0.5:
      v_cruise = int(v_cruise * v_clu_ratio * CV.MS_TO_KPH + 0.25) * CV.KPH_TO_MS
    if sm['controlsState'].forceDecel:
      v_cruise = 0.0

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
      self.output_a_target = np.clip(sm['carState'].aEgo, ACCEL_MIN, ACCEL_MAX)
      self.a_cruise = self.output_a_target
      self.accel_boost.reset()
      self.curve_speed.reset()

    # Prevent divergence, smooth in current v_ego
    self.v_desired_filter.x = max(0.0, self.v_desired_filter.update(v_ego))

    # No change cost when user is controlling the speed, or when standstill
    prev_accel_constraint = not (reset_state or sm['carState'].standstill)

    navi_obstacles = sm['naviObstacles'] if 'naviObstacles' in sm.data else None
    self.mpc.set_weights(prev_accel_constraint, personality=personality)
    if self.CP.openpilotLongitudinalControl:
      self.mpc.set_cur_state(self.v_desired_filter.x, self.output_a_target)
      self.mpc.update(sm['modelV2'], sm['radarState'], personality=personality, carstate=sm['carState'], navi_obstacles=navi_obstacles)
    else:
      self.mpc.set_cur_state(v_ego, sm['carState'].aEgo)
      self.mpc.update(None, sm['radarState'], personality=personality, carstate=sm['carState'], navi_obstacles=navi_obstacles)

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
    output_should_stop_mpc = should_stop(v_ego, output_a_target_mpc)
    curve_offset = self.curve_speed.update(sm['modelV2'], sm['vehicleParameters'].roll)
    output_a_target_e2e = sm['modelV2'].action.desiredAcceleration + curve_offset
    output_should_stop_e2e = sm['modelV2'].action.shouldStop

    self.a_cruise = get_cruise_accel(v_cruise, v_ego, self.a_cruise, self.output_a_target, self.dt)
    cruise_should_stop = should_stop(v_ego, self.a_cruise)

    output_a_target_e2e = self.accel_boost.update(sm, output_a_target_e2e, curve_offset)
    # Re-evaluate E2E stop state after AccelBoost so green-light / lead-launch boost isn't locked by pre-boost shouldStop.
    output_should_stop_e2e = bool(output_should_stop_e2e) and should_stop(v_ego, output_a_target_e2e)

    lead_launch_override = self.lead_launch_guard.update(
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

    if lead_launch_override:
      candidates = [(output_a_target_mpc, self.mpc.source, output_should_stop_mpc),
                    (self.a_cruise, LongitudinalPlanSource.cruise, cruise_should_stop)]
    else:
      candidates = [(output_a_target_mpc, self.mpc.source, output_should_stop_mpc),
                    (self.a_cruise, LongitudinalPlanSource.cruise, cruise_should_stop),
                    (output_a_target_e2e, LongitudinalPlanSource.e2e, output_should_stop_e2e)]

    output_a_target, self.mpc.source, _ = min(candidates, key=lambda c: c[0])
    self.output_should_stop = any(should_stop for _, _, should_stop in candidates)
    self.output_a_target = np.clip(output_a_target, ACCEL_MIN, ACCEL_MAX)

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
