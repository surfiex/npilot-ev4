import numpy as np
from opendbc.car.structs import car
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N
from openpilot.common.pid import PIDController
from openpilot.selfdrive.controls.ntune import ntune_scc_get
from openpilot.selfdrive.modeld.constants import ModelConstants

CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]
LAUNCH_BOOST_MAX_ACCEL = 0.55
LAUNCH_BOOST_RAMP_TIME = 0.25
LAUNCH_BOOST_MAX_TIME = 1.2
LAUNCH_BOOST_MIN_TARGET_ACCEL = 0.10
LAUNCH_BOOST_V_EGO_BP = (0.25, 0.80)

LongCtrlState = car.CarControl.Actuators.LongControlState


def long_control_state_trans(active, long_control_state, should_stop, brake_pressed, cruise_standstill):
  starting_condition = (not should_stop and
                        not cruise_standstill and
                        not brake_pressed)

  if not active:
    long_control_state = LongCtrlState.off

  else:
    if long_control_state == LongCtrlState.off:
      if not starting_condition:
        long_control_state = LongCtrlState.stopping
      else:
        long_control_state = LongCtrlState.pid

    elif long_control_state == LongCtrlState.stopping:
      if starting_condition:
        long_control_state = LongCtrlState.pid

    elif long_control_state == LongCtrlState.pid:
      if should_stop:
        long_control_state = LongCtrlState.stopping

  return long_control_state

class LongControl:
  def __init__(self, CP):
    self.CP = CP
    self.long_control_state = LongCtrlState.off
    self.pid = PIDController(0.0, (CP.longitudinalTuning.kiBP, CP.longitudinalTuning.kiV),
                             rate=1 / DT_CTRL)
    self.last_output_accel = 0.0
    self.launch_boost_armed = False
    self.launch_boost_timer = 0.0

  def reset(self):
    self.pid.reset()
    self.launch_boost_armed = False
    self.launch_boost_timer = 0.0

  def update(self, active, CS, a_target, should_stop, accel_limits):
    """Update longitudinal control. This updates the state machine and runs a PID loop"""
    self.pid.neg_limit = accel_limits[0]
    self.pid.pos_limit = accel_limits[1]

    self.long_control_state = long_control_state_trans(active, self.long_control_state, should_stop,
                                                       CS.brakePressed, CS.cruiseState.standstill)
    if self.long_control_state == LongCtrlState.off:
      self.reset()
      output_accel = 0.

    elif self.long_control_state == LongCtrlState.stopping:
      output_accel = self.last_output_accel
      stopping_decel_rate = float(np.clip(ntune_scc_get('stoppingDecelRate'), 0.4, 2.0))
      if output_accel > self.CP.stopAccel:
        output_accel = min(output_accel, 0.0)
        # Smooth monotonic stopping ramp without stalling at -0.6 m/s^2; keep firmer rate while still moving.
        if CS.vEgo >= 0.35:
          d_accel = max(0.8, stopping_decel_rate)
        else:
          d_accel = max(0.35, stopping_decel_rate * 0.65)
        output_accel -= d_accel * DT_CTRL
      # Never weaken braking below planner's urgent deceleration target while car is still moving
      if CS.vEgo >= 0.15 and a_target < output_accel:
        output_accel = max(float(a_target), output_accel - max(1.5, stopping_decel_rate) * DT_CTRL)
      self.pid.reset()
      self.launch_boost_armed = True
      self.launch_boost_timer = 0.0

    else:  # LongCtrlState.pid
      error = a_target - CS.aEgo
      a_target_factor = ntune_scc_get('accelTargetFactor') if a_target > 0 else ntune_scc_get('decelTargetFactor')
      output_accel = self.pid.update(error, speed=CS.vEgo,
                                     feedforward=a_target * a_target_factor)
      # Smooth standstill breakout floor to overcome EV4 StopReq release deadband (~0.5 m/s^2) without PID windup.
      if self.launch_boost_armed:
        if (CS.vEgo >= LAUNCH_BOOST_V_EGO_BP[1]
            or a_target < LAUNCH_BOOST_MIN_TARGET_ACCEL
            or self.launch_boost_timer >= LAUNCH_BOOST_MAX_TIME):
          self.launch_boost_armed = False
          self.launch_boost_timer = 0.0
        else:
          self.launch_boost_timer += DT_CTRL
          ramp = min(1.0, self.launch_boost_timer / LAUNCH_BOOST_RAMP_TIME)
          speed_scale = float(np.interp(CS.vEgo, LAUNCH_BOOST_V_EGO_BP, [1.0, 0.0]))
          breakout_floor = LAUNCH_BOOST_MAX_ACCEL * ramp * speed_scale
          output_accel = max(output_accel, breakout_floor)

    self.last_output_accel = np.clip(output_accel, accel_limits[0], accel_limits[1])
    return self.last_output_accel
