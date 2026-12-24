import math
import numpy as np
from opendbc.car.structs import car
from openpilot.common.constants import ACCELERATION_DUE_TO_GRAVITY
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

# neokii: real-time Hyundai/Kia stop-and-go braking shortfall integrator & downhill slope comp
BRAKE_COMP_KI = 0.5          # 1/s
BRAKE_COMP_MAX = 0.5         # m/s^2
BRAKE_COMP_DECAY = 1.0       # m/s^2 per s when not braking
BRAKE_COMP_MIN_SPEED = 0.5   # m/s

SLOPE_COMP_GAIN = 0.4
SLOPE_COMP_MAX = 0.5         # m/s^2
SLOPE_COMP_FULL_DECEL = -0.5 # m/s^2
SLOPE_COMP_SPEED_BP = [15., 20.]  # m/s
SLOPE_EST_TAU = 1.0          # s
SLOPE_EST_LIMIT = 1.5        # m/s^2

START_LEAD_MAX_DIST_M = 10.0
START_LEAD_MIN_V_LEAD_K = 0.2

LongCtrlState = car.CarControl.Actuators.LongControlState


def long_control_state_trans(active, long_control_state, should_stop, brake_pressed, cruise_standstill, lead=None):
  starting_condition = (not should_stop and
                        not cruise_standstill and
                        not brake_pressed)

  # neokii: don't launch until a close stopped lead is actually moving away
  if lead is not None and bool(getattr(lead, 'present', False)):
    d_rel = float(getattr(lead, 'dRel', 999.0))
    v_lead_k = float(getattr(lead, 'vLeadK', getattr(lead, 'vLead', 0.0)))
    if math.isfinite(d_rel) and d_rel < START_LEAD_MAX_DIST_M and math.isfinite(v_lead_k):
      starting_condition = starting_condition and (v_lead_k > START_LEAD_MIN_V_LEAD_K)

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
    self.brake_comp_enabled = (CP.brand == "hyundai") and not any(CP.longitudinalTuning.kiV)
    self.brake_comp = 0.0
    self.a_target_hist: list[float] = []
    self.slope_accel = 0.0

  def reset(self):
    self.pid.reset()
    self.launch_boost_armed = False
    self.launch_boost_timer = 0.0
    self.brake_comp = 0.0
    self.a_target_hist = []

  def update_brake_comp(self, CS, a_target) -> float:
    if not self.brake_comp_enabled:
      return 0.0
    delay_n = max(int(round(float(ntune_scc_get('longActuatorDelay')) / DT_CTRL)), 1)
    a_tgt = float(a_target)
    self.a_target_hist.append(a_tgt)
    del self.a_target_hist[:-(delay_n + 1)]
    a_expected = self.a_target_hist[0] if len(self.a_target_hist) > delay_n else a_tgt

    if a_tgt < 0.0 and a_expected < 0.0 and CS.vEgo > BRAKE_COMP_MIN_SPEED:
      self.brake_comp += BRAKE_COMP_KI * (CS.aEgo - a_expected) * DT_CTRL
    else:
      self.brake_comp -= BRAKE_COMP_DECAY * DT_CTRL
    self.brake_comp = float(np.clip(self.brake_comp, 0.0, BRAKE_COMP_MAX))
    return self.brake_comp

  def update_slope_est(self, pitch_rad: float | None) -> None:
    if not self.brake_comp_enabled:
      self.slope_accel = 0.0
      return
    alpha = DT_CTRL / (SLOPE_EST_TAU + DT_CTRL)
    if pitch_rad is None or not math.isfinite(float(pitch_rad)) or abs(float(pitch_rad)) >= 0.35:
      self.slope_accel *= (1.0 - alpha)
      return
    # NED-from-calib Euler pitch: nose up +, nose down -.
    # Downhill -> negative slope_accel -> -self.slope_accel > 0 adds extra braking.
    slope_meas = ACCELERATION_DUE_TO_GRAVITY * math.sin(float(pitch_rad))
    self.slope_accel = float(np.clip(self.slope_accel + alpha * (slope_meas - self.slope_accel),
                                     -SLOPE_EST_LIMIT, SLOPE_EST_LIMIT))

  def get_slope_comp(self, a_target: float, v_ego: float) -> float:
    weight = float(np.interp(a_target, [SLOPE_COMP_FULL_DECEL, 0.0], [1.0, 0.0]) *
                   np.interp(v_ego, SLOPE_COMP_SPEED_BP, [1.0, 0.0]))
    return min(SLOPE_COMP_GAIN * max(-self.slope_accel, 0.0) * weight, SLOPE_COMP_MAX)

  def update(self, active, CS, a_target, should_stop, accel_limits, lead=None, pitch_rad=None):
    """Update longitudinal control. This updates the state machine and runs a PID loop"""
    self.pid.neg_limit = accel_limits[0]
    self.pid.pos_limit = accel_limits[1]
    self.update_slope_est(pitch_rad)

    self.long_control_state = long_control_state_trans(active, self.long_control_state, should_stop,
                                                       CS.brakePressed, CS.cruiseState.standstill, lead=lead)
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
      self.brake_comp = 0.0
      self.a_target_hist = []
      self.launch_boost_armed = True
      self.launch_boost_timer = 0.0

    else:  # LongCtrlState.pid
      error = a_target - CS.aEgo
      a_target_factor = ntune_scc_get('accelTargetFactor') if a_target > 0 else ntune_scc_get('decelTargetFactor')
      output_accel = self.pid.update(error, speed=CS.vEgo,
                                     feedforward=a_target * a_target_factor)
      output_accel -= self.update_brake_comp(CS, a_target) + self.get_slope_comp(a_target, CS.vEgo)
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
