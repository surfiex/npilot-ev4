#!/usr/bin/env python3
import math
from numbers import Number

from openpilot.cereal import log
from opendbc.car.structs import car
import openpilot.cereal.messaging as messaging
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.realtime import config_realtime_process, DT_CTRL, Priority, Ratekeeper
from openpilot.common.swaglog import cloudlog

from opendbc.car.car_helpers import interfaces
from opendbc.car.vehicle_model import VehicleModel
from openpilot.selfdrive.controls.lib.drive_helpers import clip_curvature, laneless_curvature_smooth_tau, smooth_value
from openpilot.selfdrive.controls.lib.latcontrol import LatControl
from openpilot.selfdrive.controls.lib.latcontrol_pid import LatControlPID
from openpilot.selfdrive.controls.lib.latcontrol_angle import LatControlAngle, STEER_ANGLE_SATURATION_THRESHOLD
from openpilot.selfdrive.controls.lib.latcontrol_curvature import LatControlCurvature
from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
from openpilot.selfdrive.controls.lib.longcontrol import LongControl
from openpilot.selfdrive.modeld.modeld import LAT_SMOOTH_SECONDS
from openpilot.selfdrive.locationd.helpers import PoseCalibrator, Pose
from openpilot.selfdrive.controls.ntune import ntune_common_enabled, ntune_common_get, ntune_scc_get
from openpilot.selfdrive.controls.neokii.lane_planner import CornerLaneCenterGuard, LanePlanner

try:
  from opendbc.car.hyundai.spas import read_ev4_atc_status_shm
except Exception:
  def read_ev4_atc_status_shm(*_args, **_kwargs):
    return None

State = log.SelfdriveState.OpenpilotState
LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection
LongitudinalPlanSource = log.LongitudinalPlan.LongitudinalPlanSource

ACTUATOR_FIELDS = tuple(car.CarControl.Actuators.schema.fields.keys())

MAD_DECEL_LEAD_ENTER_ACCEL = -0.45
MAD_DECEL_OPEN_ROAD_ENTER_ACCEL = -0.75
MAD_DECEL_LEAD_EXIT_ACCEL = -0.15
MAD_DECEL_OPEN_ROAD_EXIT_ACCEL = -0.25
MAD_DECEL_CONFIRM_FRAMES = 25
MAD_DECEL_CLOSE_LEAD_MIN_D = 60.0
MAD_DECEL_CLOSE_LEAD_TIME_S = 2.5
MAD_DECEL_STOP_LEAD_MAX_D = 15.0

ANGLE_ENVELOPE_SUSPEND_PRESSED_DEG = 176.7
ANGLE_ENVELOPE_SUSPEND_ABS_DEG = 185.0
ANGLE_ENVELOPE_RESUME_DEG = 165.0
ANGLE_ENVELOPE_RESUME_HOLD_S = 0.3
LIVE_SR_CLAMP_LOW_FACTOR = 0.94
LIVE_SR_CLAMP_HIGH_FACTOR = 1.04


class MadDecelAssistGuard:
  """Engages MAD deceleration assist only on genuine lead/strong-E2E braking, preventing SCC chatter on EV regen coasting."""

  def __init__(self, confirm_frames: int = MAD_DECEL_CONFIRM_FRAMES):
    self.confirm_frames = int(confirm_frames)
    self.active = False
    self.req_frames = 0

  def reset(self):
    self.active = False
    self.req_frames = 0

  def update(self, *, eligible: bool, v_ego: float, plan_a_target: float,
             plan_should_stop: bool, plan_source, lead_one) -> tuple[bool, bool]:
    if not eligible:
      self.reset()
      return False, False

    lead_present = bool(lead_one is not None and getattr(lead_one, 'present', False))
    lead_d = float(getattr(lead_one, 'dRel', 999.0)) if lead_present else 999.0
    lead_v = float(getattr(lead_one, 'vLead', 99.0)) if lead_present else 99.0
    lead_ok = lead_present and math.isfinite(lead_d) and lead_d > 0.5
    close_lead_dist = max(MAD_DECEL_CLOSE_LEAD_MIN_D, float(v_ego) * MAD_DECEL_CLOSE_LEAD_TIME_S)
    has_close_lead = lead_ok and lead_d < close_lead_dist
    lead_stopped_or_slow = bool(lead_ok and lead_d < MAD_DECEL_STOP_LEAD_MAX_D and math.isfinite(lead_v) and lead_v < 1.5)
    plan_lead_stop = bool(
      lead_ok
      and lead_d < MAD_DECEL_STOP_LEAD_MAX_D
      and v_ego < 2.2
      and (
        (plan_should_stop and plan_a_target < 0.05)
        or (lead_stopped_or_slow and v_ego < 0.85 and plan_a_target < 0.05)
      )
    )
    is_cruise_src = (plan_source == LongitudinalPlanSource.cruise or str(plan_source) == 'cruise')

    if not self.active:
      if is_cruise_src:
        self.req_frames = 0
        return False, plan_lead_stop
      low_speed_lead_approach = bool(
        lead_stopped_or_slow
        and 0.25 < v_ego <= 1.5
        and plan_a_target <= MAD_DECEL_LEAD_ENTER_ACCEL
      )
      want_decel = (
        (has_close_lead and v_ego > 1.5 and plan_a_target <= MAD_DECEL_LEAD_ENTER_ACCEL)
        or (not has_close_lead and v_ego > 1.5 and plan_a_target <= MAD_DECEL_OPEN_ROAD_ENTER_ACCEL)
        or low_speed_lead_approach
        or (v_ego > 0.25 and plan_lead_stop)
      )
      if want_decel:
        self.req_frames += 1
        needed = min(self.confirm_frames, 8) if (lead_stopped_or_slow and plan_a_target <= -0.8) else self.confirm_frames
        if self.req_frames >= needed:
          self.active = True
      else:
        self.req_frames = 0
    else:
      exit_accel = MAD_DECEL_LEAD_EXIT_ACCEL if has_close_lead else MAD_DECEL_OPEN_ROAD_EXIT_ACCEL
      # Never drop out mid-stop behind a close stopped/crawling lead when decel eases near standstill
      holding_lead_stop = bool(
        plan_lead_stop
        or (lead_stopped_or_slow and v_ego < 2.2 and plan_a_target < 0.05)
      )
      if (is_cruise_src or plan_a_target >= exit_accel) and not holding_lead_stop:
        self.reset()

    return self.active, plan_lead_stop


class Controls:
  def __init__(self) -> None:
    self.params = Params()
    cloudlog.info("controlsd is waiting for CarParams")
    self.CP = messaging.log_from_bytes(self.params.get("CarParams", block=True), car.CarParams)
    cloudlog.info("controlsd got CarParams")

    self.CI = interfaces[self.CP.carFingerprint](self.CP)

    self.sm = messaging.SubMaster(['lateralDelay', 'vehicleParameters', 'lateralTorqueParameters', 'modelV2', 'selfdriveState',
                                   'extrinsicsCalibration', 'deviceMotion', 'longitudinalPlan', 'lateralManeuverPlan', 'carState', 'carOutput',
                                   'driverMonitoringState', 'onroadEvents', 'driverAssistance', 'radarState', 'lateralPlan'], poll='selfdriveState')
    self.pm = messaging.PubMaster(['carControl', 'controlsState'])

    self.steer_limited_by_safety = False
    self.curvature = 0.0
    self.desired_curvature = 0.0
    self.mad_decel_guard = MadDecelAssistGuard()
    self.mad_decel_active = False
    self.lat_suspend_active = False
    self.lat_suspend_enter_t = 0.0
    self.lat_suspend_hold_t = 0.0
    self.angle_env_suspend = False
    self.angle_env_resume_t = 0.0

    self.pose_calibrator = PoseCalibrator()
    self.calibrated_pose: Pose | None = None

    self.LoC = LongControl(self.CP)
    self.VM = VehicleModel(self.CP)
    self.corner_lane_guard = CornerLaneCenterGuard(DT_CTRL)
    self.LaC: LatControl
    if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
      self.LaC = LatControlAngle(self.CP, self.CI, DT_CTRL)
    elif self.CP.steerControlType == car.CarParams.SteerControlType.curvature:
      self.LaC = LatControlCurvature(self.CP, self.CI, DT_CTRL)
    elif self.CP.lateralTuning.which() == 'pid':
      self.LaC = LatControlPID(self.CP, self.CI, DT_CTRL)
    elif self.CP.lateralTuning.which() == 'torque':
      self.LaC = LatControlTorque(self.CP, self.CI, DT_CTRL)

  def update(self):
    self.sm.update(15)
    if self.sm.updated["extrinsicsCalibration"]:
      self.pose_calibrator.feed_extrinsics_calibration(self.sm['extrinsicsCalibration'])
    if self.sm.updated["deviceMotion"]:
      device_motion = Pose.from_device_motion(self.sm['deviceMotion'])
      self.calibrated_pose = self.pose_calibrator.build_calibrated_pose(device_motion)

  def state_control(self):
    CS = self.sm['carState']

    # Update VehicleModel
    lp = self.sm['vehicleParameters']
    x = max(lp.stiffnessFactor, 0.1)
    if ntune_common_enabled('useLiveSteerRatio'):
      sr = max(lp.steerRatio, 0.1)
      if self.CP.steerControlType == car.CarParams.SteerControlType.angle and self.CP.steerRatio > 1.0:
        sr_lo = self.CP.steerRatio * LIVE_SR_CLAMP_LOW_FACTOR
        sr_hi = self.CP.steerRatio * LIVE_SR_CLAMP_HIGH_FACTOR
        sr = max(sr_lo, min(sr_hi, sr))
    else:
      sr = max(ntune_common_get('steerRatio'), 0.1)
    self.VM.update_params(x, sr)

    steer_angle_without_offset = math.radians(CS.steeringAngleDeg - lp.angleOffsetDeg)
    self.curvature = -self.VM.calc_curvature(steer_angle_without_offset, CS.vEgo, lp.roll)

    # Update Torque Params
    if isinstance(self.LaC, LatControlTorque):
      torque_params = self.sm['lateralTorqueParameters']
      if self.sm.all_checks(['lateralTorqueParameters']) and torque_params.useParams:
        self.LaC.update_torque_parameters(torque_params.latAccelFactorFiltered, torque_params.latAccelOffsetFiltered,
                                           torque_params.frictionCoefficientFiltered)

    long_plan = self.sm['longitudinalPlan']
    model_v2 = self.sm['modelV2']

    CC = car.CarControl.new_message()
    CC.enabled = self.sm['selfdriveState'].enabled
    CC.steerRatio = float(sr)

    # Check which actuators can be enabled
    standstill = abs(CS.vEgo) <= max(self.CP.minSteerSpeed, 0.3) or CS.standstill
    CC.latActive = self.sm['selfdriveState'].active and not CS.steerFaultTemporary and not CS.steerFaultPermanent and \
                   (not standstill or self.CP.steerAtStandstill)
    suspend_angle = float(ntune_common_get('latSuspendAngleDeg'))
    if suspend_angle <= 0.0 or not self.sm['selfdriveState'].active:
      self.lat_suspend_active = False
      self.lat_suspend_enter_t = 0.0
      self.lat_suspend_hold_t = 0.0
    else:
      if not self.lat_suspend_active:
        if CS.steeringPressed and abs(CS.steeringAngleDeg) > suspend_angle:
          self.lat_suspend_enter_t += DT_CTRL
          if self.lat_suspend_enter_t >= 1.0:
            self.lat_suspend_active = True
            self.lat_suspend_hold_t = 0.0
        else:
          self.lat_suspend_enter_t = 0.0
      if self.lat_suspend_active:
        self.lat_suspend_hold_t += DT_CTRL
        if self.lat_suspend_hold_t >= 0.5 and abs(CS.steeringAngleDeg) < 15.0 and not CS.steeringPressed:
          self.lat_suspend_active = False
          self.lat_suspend_enter_t = 0.0
        else:
          CC.latActive = False

    # Automatic EV4 / CAN-FD angle-envelope protection: if driver steers beyond the 176.7 deg MDPS ACI Lv2
    # hardware ceiling (e.g. U-turn / parking garage), suspend latActive cleanly to prevent MDPS AciFltSig_Lv2=2.
    if self.CP.steerControlType == car.CarParams.SteerControlType.angle and self.sm['selfdriveState'].active:
      abs_sw = abs(float(CS.steeringAngleDeg))
      if (CS.steeringPressed and abs_sw > ANGLE_ENVELOPE_SUSPEND_PRESSED_DEG) or abs_sw > ANGLE_ENVELOPE_SUSPEND_ABS_DEG:
        self.angle_env_suspend = True
        self.angle_env_resume_t = 0.0
      elif self.angle_env_suspend:
        if abs_sw <= ANGLE_ENVELOPE_RESUME_DEG and not CS.steeringPressed:
          self.angle_env_resume_t += DT_CTRL
          if self.angle_env_resume_t >= ANGLE_ENVELOPE_RESUME_HOLD_S:
            self.angle_env_suspend = False
            self.angle_env_resume_t = 0.0
        else:
          self.angle_env_resume_t = 0.0
      if self.angle_env_suspend:
        CC.latActive = False
    else:
      self.angle_env_suspend = False
      self.angle_env_resume_t = 0.0
    cruise_enabled = CS.cruiseState.enabled if self.CP.pcmCruise else CC.enabled
    CC.longActive = CC.enabled and not any(e.overrideLongitudinal for e in self.sm['onroadEvents']) and \
                    self.CP.openpilotLongitudinalControl and cruise_enabled

    actuators = CC.actuators

    # Enable blinkers while lane changing (or during ATC city turn)
    atc_turn_active = False
    if model_v2.meta.laneChangeState != LaneChangeState.off:
      CC.leftBlinker = model_v2.meta.laneChangeDirection == LaneChangeDirection.left
      CC.rightBlinker = model_v2.meta.laneChangeDirection == LaneChangeDirection.right
    else:
      atc_st = read_ev4_atc_status_shm(max_age_s=0.6)
      if isinstance(atc_st, dict) and atc_st.get("desire_type") == "turn":
        breq = str(atc_st.get("blinker_req") or "none")
        if breq == "left":
          CC.leftBlinker = True
          atc_turn_active = True
        elif breq == "right":
          CC.rightBlinker = True
          atc_turn_active = True

    if not CC.latActive:
      self.LaC.reset()

    mad_decel_opt = bool(ntune_scc_get('madDecelAssist') >= 0.5)
    mad_decel_eligible = (
      mad_decel_opt
      and self.CP.openpilotLongitudinalControl
      and self.CP.pcmCruise
      and CC.enabled
      and CS.cruiseState.available
      and not cruise_enabled
      and not any(e.overrideLongitudinal for e in self.sm['onroadEvents'])
      and not CS.gasPressed
      and not CS.brakePressed
      and not CS.regenBraking
      and CS.gearShifter == car.CarState.GearShifter.drive
      and not CS.brakeHoldActive
      and not CS.parkingBrake
    )
    plan_a_target = float(long_plan.aTarget) if math.isfinite(long_plan.aTarget) else 0.0
    self.mad_decel_active, plan_lead_stop = self.mad_decel_guard.update(
      eligible=mad_decel_eligible,
      v_ego=float(CS.vEgo),
      plan_a_target=plan_a_target,
      plan_should_stop=bool(long_plan.shouldStop),
      plan_source=long_plan.longitudinalPlanSource,
      lead_one=self.sm['radarState'].leadOne,
    )

    if not (CC.longActive or self.mad_decel_active):
      self.LoC.reset()

    # accel PID loop
    pid_accel_limits = self.CI.get_pid_accel_limits(self.CP, CS.vEgo, CS.vCruise * CV.KPH_TO_MS)
    if self.mad_decel_active and not CC.longActive:
      decel_limits = (max(float(pid_accel_limits[0]), -3.0), 0.0)
      actuators.accel = float(self.LoC.update(True, CS, min(0.0, plan_a_target), plan_lead_stop, decel_limits))
    else:
      actuators.accel = float(self.LoC.update(CC.longActive, CS, long_plan.aTarget, long_plan.shouldStop, pid_accel_limits))
    actuators.longControlState = self.LoC.long_control_state

    # Steering PID loop and lateral MPC
    lat_plan = self.sm['lateralPlan']
    lat_delay = self.sm["lateralDelay"].lateralDelay + LAT_SMOOTH_SECONDS
    path_factor = float(ntune_common_get('pathFactor'))
    if not CC.latActive:
      # Reset desired curvature to current to avoid violating limits on engage
      self.corner_lane_guard.reset()
      new_desired_curvature = self.curvature
    elif lat_plan.useLaneLines and len(lat_plan.curvatures) > 0:
      self.corner_lane_guard.update(False, CS.vEgo, 0.0, model_v2, lane_changing=True)
      scaled_target, _ = LanePlanner.get_lag_adjusted_curvature(
        CS.vEgo, lat_plan.psis, lat_plan.curvatures, lat_plan.distances, lp.roll,
        self.sm["lateralDelay"].lateralDelay, prev_curvature=self.desired_curvature, apply_path_factor=True,
      )
      # Hard bounded-correction envelope around E2E: LaneLines may apply smooth lane-centering
      # correction, but can NEVER diverge violently from E2E (+-6.9 deg low speed .. +-4.1 deg highway).
      e2e_raw = float(model_v2.action.desiredCurvature)
      if math.isfinite(e2e_raw):
        e2e_ref = e2e_raw * path_factor
        if not math.isfinite(scaled_target):
          scaled_target = e2e_ref
        v_t = max(0.0, min(1.0, (float(CS.vEgo) - (30.0 / 3.6)) / (40.0 / 3.6)))
        max_ll_delta_curv = 0.0030 + (0.0018 - 0.0030) * v_t
        scaled_target = max(e2e_ref - max_ll_delta_curv, min(e2e_ref + max_ll_delta_curv, float(scaled_target)))
      lane_tau = laneless_curvature_smooth_tau(CS.vEgo, scaled_target, self.desired_curvature)
      new_desired_curvature = smooth_value(scaled_target, self.desired_curvature, lane_tau, dt=DT_CTRL)
    else:
      if self.sm.valid['lateralManeuverPlan']:
        target_curvature = self.sm['lateralManeuverPlan'].desiredCurvature
      else:
        target_curvature = model_v2.action.desiredCurvature
      scaled_target = target_curvature * path_factor
      lane_changing = bool(
        CS.leftBlinker
        or CS.rightBlinker
        or atc_turn_active
        or model_v2.meta.laneChangeState != LaneChangeState.off
        or lat_plan.laneChangeState != LaneChangeState.off
      )
      guard_delta_curv = self.corner_lane_guard.update(
        active=not CS.steeringPressed,
        v_ego=CS.vEgo,
        e2e_curv=float(scaled_target),
        model_v2=model_v2,
        lane_changing=lane_changing,
      )
      scaled_target = float(scaled_target) + guard_delta_curv
      laneless_tau = laneless_curvature_smooth_tau(CS.vEgo, scaled_target, self.desired_curvature)
      new_desired_curvature = smooth_value(scaled_target, self.desired_curvature, laneless_tau, dt=DT_CTRL)
    self.desired_curvature, curvature_limited = clip_curvature(
      CS.vEgo, self.desired_curvature, new_desired_curvature, lp.roll, apply_path_factor=False
    )

    actuators.curvature = self.desired_curvature
    steer, lateral_output, lac_log = self.LaC.update(CC.latActive, CS, self.VM, lp,
                                                     self.steer_limited_by_safety, self.desired_curvature,
                                                     curvature_limited, lat_delay)
    actuators.torque = float(steer)
    if self.CP.steerControlType == car.CarParams.SteerControlType.curvature:
      actuators.curvature = float(lateral_output)
    else:
      actuators.steeringAngleDeg = float(lateral_output)
    # Ensure no NaNs/Infs
    for p in ACTUATOR_FIELDS:
      attr = getattr(actuators, p)
      if not isinstance(attr, Number):
        continue

      if not math.isfinite(attr):
        cloudlog.error(f"actuators.{p} not finite {actuators.to_dict()}")
        setattr(actuators, p, 0.0)

    return CC, lac_log

  def publish(self, CC, lac_log):
    CS = self.sm['carState']

    # Orientation and angle rates can be useful for carcontroller
    # Only calibrated (car) frame is relevant for the carcontroller
    CC.currentCurvature = self.curvature
    if self.calibrated_pose is not None:
      CC.orientationNED = self.calibrated_pose.orientation.xyz.tolist()
      CC.angularVelocity = self.calibrated_pose.angular_velocity.xyz.tolist()

    CC.cruiseControl.override = CC.enabled and not CC.longActive and self.CP.openpilotLongitudinalControl
    CC.cruiseControl.cancel = CS.cruiseState.enabled and (not CC.enabled or not self.CP.pcmCruise)
    CC.cruiseControl.resume = CC.enabled and CS.cruiseState.standstill and not self.sm['longitudinalPlan'].shouldStop

    hudControl = CC.hudControl
    hudControl.setSpeed = float(CS.vCruiseCluster * CV.KPH_TO_MS)
    hudControl.speedVisible = CC.enabled
    hudControl.lanesVisible = CC.enabled
    hudControl.leadVisible = self.sm['longitudinalPlan'].hasLead
    hudControl.leadDistanceBars = CS.cruiseState.leadDistanceBars if CS.cruiseState.leadDistanceBars > 0 else self.sm['selfdriveState'].personality.raw + 1
    hudControl.visualAlert = self.sm['selfdriveState'].alertHudVisual

    hudControl.rightLaneVisible = True
    hudControl.leftLaneVisible = True
    if self.sm.valid['driverAssistance']:
      hudControl.leftLaneDepart = self.sm['driverAssistance'].leftLaneDeparture
      hudControl.rightLaneDepart = self.sm['driverAssistance'].rightLaneDeparture

    if self.sm['selfdriveState'].active:
      CO = self.sm['carOutput']
      if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
        self.steer_limited_by_safety = abs(CC.actuators.steeringAngleDeg - CO.actuatorsOutput.steeringAngleDeg) > \
                                              STEER_ANGLE_SATURATION_THRESHOLD
      else:
        self.steer_limited_by_safety = abs(CC.actuators.torque - CO.actuatorsOutput.torque) > 1e-2

    # TODO: both controlsState and carControl valids should be set by
    #       sm.all_checks(), but this creates a circular dependency

    # controlsState
    dat = messaging.new_message('controlsState')
    dat.valid = CS.canValid
    cs = dat.controlsState

    cs.curvature = self.curvature
    cs.longitudinalPlanMonoTime = self.sm.logMonoTime['longitudinalPlan']
    cs.lateralPlanMonoTime = self.sm.logMonoTime['modelV2']
    cs.desiredCurvature = self.desired_curvature
    cs.longControlState = self.LoC.long_control_state
    cs.upAccelCmd = float(self.LoC.pid.p)
    cs.uiAccelCmd = float(self.LoC.pid.i)
    cs.ufAccelCmd = float(self.LoC.pid.f)
    cs.forceDecel = bool(self.sm['driverMonitoringState'].noResponseForceDecel or
                         (self.sm['selfdriveState'].state == State.softDisabling))

    # trigger the car's stock driver monitoring escalation
    CC.driverMonitoringEscalation = cs.forceDecel

    lat_tuning = self.CP.lateralTuning.which()
    if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
      cs.lateralControlState.angleState = lac_log
    elif self.CP.steerControlType == car.CarParams.SteerControlType.curvature:
      cs.lateralControlState.curvatureState = lac_log
    elif lat_tuning == 'pid':
      cs.lateralControlState.pidState = lac_log
    elif lat_tuning == 'torque':
      cs.lateralControlState.torqueState = lac_log

    self.pm.send('controlsState', dat)

    # carControl
    cc_send = messaging.new_message('carControl')
    cc_send.valid = CS.canValid
    cc_send.carControl = CC
    self.pm.send('carControl', cc_send)

  def run(self):
    rk = Ratekeeper(100, print_delay_threshold=None)
    while True:
      self.update()
      CC, lac_log = self.state_control()
      self.publish(CC, lac_log)
      rk.monitor_time()


def main():
  config_realtime_process(4, Priority.CTRL_HIGH)
  controls = Controls()
  controls.run()


if __name__ == "__main__":
  main()
