#!/usr/bin/env python3
import math
import os
import time
import threading
from collections import deque

import openpilot.cereal.messaging as messaging

from openpilot.cereal import log
from opendbc.car.structs import car
from openpilot.cereal.visionipc import VisionStreamType
from msgq.visionipc import VisionIpcClient


from openpilot.common.params import Params
from openpilot.common.realtime import config_realtime_process, Priority, Ratekeeper, DT_CTRL
from openpilot.common.swaglog import cloudlog
from openpilot.common.gps import get_gps_location_service

from openpilot.selfdrive.car.car_events import CarEvents
from openpilot.selfdrive.locationd.helpers import PoseCalibrator, Pose
from openpilot.selfdrive.selfdrived.events import (
  Alert,
  AlertSize,
  AlertStatus,
  AudibleAlert,
  ET,
  EVENT_NAME,
  Events,
  Priority as AlertPriority,
  VisualAlert,
)
from openpilot.selfdrive.selfdrived.helpers import ExcessiveActuationCheck
from openpilot.selfdrive.selfdrived.state import StateMachine
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager, set_offroad_alert

from openpilot.common.version import get_build_metadata
from openpilot.common.hardware import HARDWARE
from openpilot.selfdrive.controls.ntune import ntune_common_enabled, ntune_common_get
from openpilot.selfdrive.controls.neokii.ev4_feature_diag import log_feature_event
from openpilot.selfdrive.controls.neokii.ev4_long_enhancements import LEAD_DEPARTED_SHM_PATH
from openpilot.selfdrive.controls.neokii.ev4_safety_guards import (
  DriverConditionPolicy,
  PandaFastCutTracker,
  SoftFaultWindow,
  SteerStopWarning,
  TRANSIENT_SOFT_FAULT_NAMES,
  is_angle_held_at_limit,
)

try:
  from opendbc.car.hyundai.spas import read_ev4_atc_status_shm
except Exception:
  def read_ev4_atc_status_shm(*_args, **_kwargs):
    return None

REPLAY = "REPLAY" in os.environ
SIMULATION = "SIMULATION" in os.environ
TESTING_CLOSET = "TESTING_CLOSET" in os.environ

LONGITUDINAL_PERSONALITY_MAP = {v: k for k, v in log.LongitudinalPersonality.schema.enumerants.items()}

ThermalStatus = log.DeviceState.ThermalStatus
State = log.SelfdriveState.OpenpilotState
PandaType = log.PandaState.PandaType
LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection
EventName = log.OnroadEvent.EventName
ButtonType = car.CarState.ButtonEvent.Type
SafetyModel = car.CarParams.SafetyModel
AlertLevel = log.DriverMonitoringState.AlertLevel
MonitoringPolicy = log.DriverMonitoringState.MonitoringPolicy

IGNORED_SAFETY_MODES = (SafetyModel.silent, SafetyModel.noOutput)
AVG_FREQ_IGNORED_SERVICES = ['deviceState', 'managerState']

DASHCAM_TOGGLE_PRESSES = 5
DASHCAM_TOGGLE_WINDOW_S = 2.5
DASHCAM_TOGGLE_DEBOUNCE_S = 0.06
DASHCAM_TOGGLE_COOLDOWN_S = 10.0
DASHCAM_TOGGLE_BLOCKED_COOLDOWN_S = 2.0
DASHCAM_TOGGLE_MAX_SPEED_MS = 0.5


class DashcamButtonToggle:
  """Toggle true dashcam mode (OpenpilotEnabledToggle + OnroadCycleRequested) on 5x CANCEL press while stopped."""

  def __init__(self) -> None:
    self._press_times: deque[float] = deque(maxlen=DASHCAM_TOGGLE_PRESSES)
    self._last_trigger_t: float = -1e9
    self._last_blocked_t: float = -1e9

  def update(
    self,
    button_events,
    *,
    now: float,
    v_ego: float,
    standstill: bool,
    engaged: bool,
    long_active: bool,
    cruise_enabled: bool,
    passive: bool,
    dashcam_only: bool,
  ) -> tuple[str | None, bool | None]:
    if (now - self._last_trigger_t) < DASHCAM_TOGGLE_COOLDOWN_S:
      self._press_times.clear()
      return None, None

    if button_events:
      for be in button_events:
        if not getattr(be, "pressed", False):
          continue
        btype = getattr(be, "type", None)
        if btype == ButtonType.cancel:
          if self._press_times and (now - self._press_times[-1]) < DASHCAM_TOGGLE_DEBOUNCE_S:
            continue
          self._press_times.append(now)
          cutoff = now - DASHCAM_TOGGLE_WINDOW_S
          while self._press_times and self._press_times[0] < cutoff:
            self._press_times.popleft()
        elif btype not in (ButtonType.leftBlinker, ButtonType.rightBlinker, ButtonType.unknown):
          self._press_times.clear()

    if len(self._press_times) < DASHCAM_TOGGLE_PRESSES:
      return None, None

    self._press_times.clear()
    if dashcam_only:
      return "blocked_unsupported", None

    v_ok = math.isfinite(v_ego) and abs(v_ego) <= DASHCAM_TOGGLE_MAX_SPEED_MS
    stopped = bool(v_ok)
    cruise_off = (not cruise_enabled) and (not long_active)
    if (not stopped) or (not cruise_off):
      if (now - self._last_blocked_t) >= DASHCAM_TOGGLE_BLOCKED_COOLDOWN_S:
        self._last_blocked_t = now
        return "blocked_moving", None
      return None, None

    self._last_trigger_t = now
    # passive=False -> switch to Dashcam Mode (OpenpilotEnabledToggle=False)
    # passive=True  -> return to Openpilot Mode (OpenpilotEnabledToggle=True)
    return "toggle", bool(passive)


def _make_dashcam_toggle_alert(title: str, subtitle: str, *, status, priority, sound, duration: float) -> Alert:
  alert = Alert(title, subtitle, status, AlertSize.mid, priority, VisualAlert.none, sound, duration)
  alert.alert_type = "dashcamButtonToggle"
  alert.event_type = ET.PERMANENT
  return alert


def _collect_comm_issue_logs(sm) -> dict[str, list[str]]:
  return {
    'invalid': [s for s, valid in sm.valid.items() if not valid and s not in sm.ignore_valid],
    'not_alive': [s for s, alive in sm.alive.items() if not alive and s not in sm.ignore_alive],
    'not_freq_ok': [s for s, freq_ok in sm.freq_ok.items() if not freq_ok and sm._check_avg_freq(s)],
  }


class SelfdriveD:
  def __init__(self, CP=None):
    self.params = Params()

    # Ensure the current branch is cached, otherwise the first cycle lags
    build_metadata = get_build_metadata()

    if CP is None:
      cloudlog.info("selfdrived is waiting for CarParams")
      self.CP = messaging.log_from_bytes(self.params.get("CarParams", block=True), car.CarParams)
      cloudlog.info("selfdrived got CarParams")
    else:
      self.CP = CP

    self.car_events = CarEvents(self.CP)

    self.pose_calibrator = PoseCalibrator()
    self.calibrated_pose: Pose | None = None
    self.excessive_actuation_check = ExcessiveActuationCheck()
    self.excessive_actuation = self.params.get("Offroad_ExcessiveActuation") is not None
    self.big_model_loading = False
    self.big_model_active = False
    self.big_model_failed = False
    self.big_model_ready_t = 0.

    # Setup sockets
    self.pm = messaging.PubMaster(['selfdriveState', 'onroadEvents'])

    self.gps_location_service = get_gps_location_service(self.params)
    self.gps_packets = [self.gps_location_service]
    self.sensor_packets = ["accelerometer", "gyroscope"]
    self.camera_packets = ["narrowRoadCameraState", "cabinCameraState", "wideRoadCameraState"]

    # TODO: de-couple selfdrived with card/conflate on carState without introducing controls mismatches
    self.car_state_sock = messaging.sub_sock('carState', timeout=20)

    ignore = self.sensor_packets + self.gps_packets + ['alertDebug', 'lateralManeuverPlan']
    if SIMULATION:
      ignore += ['cabinCameraState', 'managerState']
    if REPLAY:
      # no vipc in replay will make them ignored anyways
      ignore += ['narrowRoadCameraState', 'wideRoadCameraState']
    # deviceState/managerState are non-control 2Hz management packets; keep alive/valid checks active
    # while ignoring brief average-frequency jitter caused by disk/CPU contention.
    ignore_avg_freq = ignore + [s for s in AVG_FREQ_IGNORED_SERVICES if s not in ignore]
    self.sm = messaging.SubMaster(['deviceState', 'pandaStates', 'peripheralState', 'modelV2', 'extrinsicsCalibration',
                                   'carOutput', 'driverMonitoringState', 'longitudinalPlan', 'deviceMotion', 'lateralDelay',
                                   'managerState', 'vehicleParameters', 'radarState', 'lateralTorqueParameters',
                                   'controlsState', 'carControl', 'driverAssistance', 'alertDebug', 'userBookmark',
                                   'lateralManeuverPlan'] + \
                                   self.camera_packets + self.sensor_packets + self.gps_packets,
                                  ignore_alive=list(ignore), ignore_avg_freq=ignore_avg_freq,
                                  ignore_valid=list(ignore), frequency=int(1/DT_CTRL))

    # read params
    self.is_metric = self.params.get_bool("IsMetric")
    self.is_ldw_enabled = self.params.get_bool("IsLdwEnabled")
    self.disengage_on_accelerator = self.params.get_bool("DisengageOnAccelerator")
    self.dm_disabled = self.params.get_bool("DisableDM")
    self.chestnut_loading = self.params.get_bool("ChestnutLoading")
    self.chestnut_active = self.params.get("ChestnutActive")
    openpilot_enabled = self.params.get_bool("OpenpilotEnabledToggle")

    car_recognized = self.CP.brand != 'mock'

    # cleanup old params
    if not self.CP.alphaLongitudinalAvailable:
      self.params.remove("AlphaLongitudinalEnabled")

    self.CS_prev = car.CarState.new_message()
    self._cs_fresh = False
    self.AM = AlertManager()
    self.events = Events()

    self.initialized = False
    self.enabled = False
    self.active = False
    self.mismatch_counter = 0
    self.cruise_mismatch_counter = 0
    self.last_steering_pressed_frame = 0
    self._panda_fast_cut = PandaFastCutTracker()
    self._soft_fault_window = SoftFaultWindow()
    self._last_soft_fault_mono_s: float = 0.0
    self._steer_stop_warning = SteerStopWarning()
    self._prev_steer_stop_intentional = False
    self._prev_steer_stop_high = False
    self._lead_departed_init_mono = time.monotonic()
    self._last_lead_departed_token: tuple[int, float] = (0, 0.0)
    self._last_lead_departed_poll = 0.0
    self.distance_traveled = 0
    self.last_functional_fan_frame = 0
    self.events_prev = []
    self.logged_comm_issue = None
    self.initialized_t: float | None = None
    self.can_valid_since: float | None = None
    self.lagging_logged = False
    self.not_running_prev = None
    self.personality = self._personality_param = self.params.get("LongitudinalPersonality", return_default=True)
    self.recalibrating_seen = False
    self.startup_cruise_checked = False
    self.dm_lockout_set = False
    self.dm_uncertain_alerted = False
    self.dashcam_button_toggle = DashcamButtonToggle()
    self._dashcam_toggle_lock = threading.Lock()
    self._dashcam_toggle_pending: bool | None = None
    self._custom_alerts: list[Alert] = []
    self.state_machine = StateMachine()
    self.rk = Ratekeeper(100, print_delay_threshold=None)

    # Determine startup event
    self.startup_event = EventName.startup
    if HARDWARE.get_device_type() == 'mici':
      self.startup_event = None
    if not car_recognized:
      self.startup_event = EventName.startupNoCar
    elif car_recognized and self.CP.passive:
      self.startup_event = EventName.startupNoControl
    elif self.CP.secOcRequired and not self.CP.secOcKeyAvailable:
      self.startup_event = EventName.startupNoSecOcKey

    set_offroad_alert("Offroad_CarUnrecognized", not car_recognized)
    if not car_recognized and openpilot_enabled:
      self.events.add(EventName.carUnrecognized, static=True)
    elif self.CP.passive:
      self.events.add(EventName.dashcamMode, static=True)

  def update_events(self, CS):
    """Compute onroadEvents from carState"""

    self.events.clear()

    if self.sm['controlsState'].lateralControlState.which() == 'debugState':
      self.events.add(EventName.joystickDebug)
      self.startup_event = None

    loading = self.chestnut_loading
    if self.big_model_loading and not loading:
      self.big_model_ready_t = time.monotonic()
    self.big_model_loading = loading
    if self.big_model_loading:
      self.events.add(EventName.bigModelLoading)

    big_active = self.chestnut_active
    chestnut_present = self.sm['deviceState'].chestnutPresent
    model_unavailable = big_active is True and self.sm.seen['modelV2'] and not self.sm.alive['modelV2']
    big_failed = big_active is False or model_unavailable or (self.big_model_active and not chestnut_present)
    if big_failed and not self.big_model_failed:
      self.events.add(EventName.bigModelFailed)
      self.big_model_ready_t = time.monotonic()
    self.big_model_failed = big_failed

    # soft disable if the big model fails
    if big_active:
      self.big_model_active = True
    if not self.enabled and not model_unavailable:
      self.big_model_active = False

    if self.sm.recv_frame['lateralManeuverPlan'] > 0:
      self.events.add(EventName.lateralManeuver)
      self.startup_event = None
    elif self.sm.recv_frame['alertDebug'] > 0:
      self.events.add(EventName.longitudinalManeuver)
      self.startup_event = None

    # Add startup event
    if self.startup_event is not None:
      self.events.add(self.startup_event)
      self.startup_event = None

    # Don't add any more events if not initialized
    if not self.initialized:
      self.events.add(EventName.selfdriveInitializing)
      return

    # Check for user bookmark press
    if self.sm.updated['userBookmark']:
      prime_type = self.params.get("PrimeType")
      paired = prime_type is not None and int(prime_type) >= 0
      self.events.add(EventName.userBookmark if paired else EventName.userBookmarkNotPaired)

    # EV4 / Hyundai steering-wheel CANCEL 5x (within 2.5s while stopped) toggles true Dashcam Mode
    # (OpenpilotEnabledToggle + OnroadCycleRequested -> Panda NO_OUTPUT stock ADAS pass-through).
    # Evaluated BEFORE `if self.CP.passive: return` so the same 5x press also restores Openpilot mode.
    if not self.CP.notCar and CS.canValid:
      cc_live = self.sm['carControl'] if self.sm.seen['carControl'] else None
      long_active_live = bool(cc_live.longActive) if cc_live is not None else False
      toggle_action, toggle_target = self.dashcam_button_toggle.update(
        CS.buttonEvents if self._cs_fresh else (),
        now=time.monotonic(),
        v_ego=float(CS.vEgo),
        standstill=bool(CS.standstill),
        engaged=bool(self.enabled),
        long_active=long_active_live,
        cruise_enabled=bool(CS.cruiseState.enabled),
        passive=bool(self.CP.passive),
        dashcam_only=bool(self.CP.dashcamOnly),
      )
      if toggle_action == "toggle" and toggle_target is not None:
        if self.enabled and EventName.pcmDisable not in self.events.names:
          self.events.add(EventName.pcmDisable)
        if not REPLAY:
          with self._dashcam_toggle_lock:
            self._dashcam_toggle_pending = bool(toggle_target)
        cloudlog.warning(f"dashcam_button_toggle: OpenpilotEnabledToggle -> {toggle_target} (OnroadCycleRequested)")
        if toggle_target:
          self._custom_alerts.append(_make_dashcam_toggle_alert(
            "오픈파일럿 모드 복귀",
            "제어 모드로 재시작",
            status=AlertStatus.normal,
            priority=AlertPriority.HIGH,
            sound=AudibleAlert.engage,
            duration=3.0,
          ))
        else:
          self._custom_alerts.append(_make_dashcam_toggle_alert(
            "대시캠 모드 전환",
            "순정 ADAS 패스스루 재시작",
            status=AlertStatus.userPrompt,
            priority=AlertPriority.HIGH,
            sound=AudibleAlert.disengage,
            duration=3.0,
          ))
      elif toggle_action == "blocked_moving":
        self._custom_alerts.append(_make_dashcam_toggle_alert(
          "대시캠 전환 대기",
          "정차 후 CANCEL 5회",
          status=AlertStatus.normal,
          priority=AlertPriority.MID,
          sound=AudibleAlert.prompt,
          duration=2.5,
        ))

    # Don't add any more events while in dashcam mode
    if self.CP.passive:
      return

    # Block resume if cruise never previously enabled
    resume_pressed = any(be.type in (ButtonType.accelCruise, ButtonType.resumeCruise) for be in CS.buttonEvents)
    if not self.CP.pcmCruise and CS.vCruise > 250 and resume_pressed:
      self.events.add(EventName.resumeBlocked)

    # Handle DM
    if not self.CP.notCar and self.dm_disabled:
      # nPilot: DM disabled by user (DisableDM) -> no DM events; release any lockout we set before
      if self.dm_lockout_set:
        self.params.remove("DriverTooDistracted")
        self.dm_lockout_set = False
    elif not self.CP.notCar:
      # Block engaging until lockout times out or ignition reset
      if self.sm['driverMonitoringState'].lockout and not self.dm_lockout_set:
        self.params.put_bool("DriverTooDistracted", True)
        self.dm_lockout_set = True
      elif not self.sm['driverMonitoringState'].lockout and self.dm_lockout_set:
        self.params.remove("DriverTooDistracted")
        self.dm_lockout_set = False
      # No entry conditions
      if self.sm['driverMonitoringState'].lockout or self.sm['driverMonitoringState'].alwaysOnLockout:
        self.events.add(EventName.tooDistracted)
      # Alerts
      if self.sm.updated['driverMonitoringState'] and self.sm['driverMonitoringState'].visionPolicyState.alwaysOnSleep.warning and \
         self.sm['driverMonitoringState'].alertLevel == AlertLevel.none:
        self.events.add(EventName.sleepWarning)
      vision_dm = self.sm['driverMonitoringState'].activePolicy == MonitoringPolicy.vision
      if self.sm['driverMonitoringState'].alertLevel == AlertLevel.one:
        self.events.add(EventName.driverDistracted1 if vision_dm else EventName.driverUnresponsive1)
      elif self.sm['driverMonitoringState'].alertLevel == AlertLevel.two:
        self.events.add(EventName.driverDistracted2 if vision_dm else EventName.driverUnresponsive2)
      elif self.sm['driverMonitoringState'].alertLevel == AlertLevel.three:
        self.events.add(EventName.driverDistracted3 if vision_dm else EventName.driverUnresponsive3)
      # Warn consistent DM uncertainty
      if self.sm['driverMonitoringState'].visionPolicyState.uncertainOffroadAlertPercent >= 100 and not self.dm_uncertain_alerted:
        set_offroad_alert("Offroad_DriverMonitoringUncertain", True)
        self.dm_uncertain_alerted = True

    # Add car events, ignore if CAN isn't valid
    if CS.canValid:
      car_events = self.car_events.update(CS, self.CS_prev, self.sm['carControl']).to_msg()
      self.events.add_from_msg(car_events)

      if self.CP.notCar:
        # wait for everything to init first
        if self.sm.frame > int(2. / DT_CTRL) and self.initialized:
          # body always wants to enable
          self.events.add(EventName.pcmEnable)

      # Disable on rising edge of accelerator or brake. Also disable on brake when speed > 0
      mad_mode = self.CP.brand == 'hyundai' and self.CP.pcmCruise
      if not mad_mode:
        if (CS.gasPressed and not self.CS_prev.gasPressed and self.disengage_on_accelerator) or \
          (CS.brakePressed and (not self.CS_prev.brakePressed or not CS.standstill)) or \
          (CS.regenBraking and (not self.CS_prev.regenBraking or not CS.standstill)):
          self.events.add(EventName.pedalPressed)

      # Audible alert when stock cruise was already on at startup, since openpilot will cancel it
      if not self.startup_cruise_checked:
        self.startup_cruise_checked = True
        if CS.cruiseState.enabled and not self.events.contains(ET.ENABLE) and not REPLAY:
          self.events.add(EventName.startupCruiseCanceled)

    # Create events for temperature, disk space, and memory
    if self.sm['deviceState'].thermalStatus >= ThermalStatus.overheated:
      self.events.add(EventName.overheat)
    if self.sm['deviceState'].freeSpacePercent < 7 and not SIMULATION:
      self.events.add(EventName.outOfSpace)
    if self.sm['deviceState'].memoryUsagePercent > 90 and not SIMULATION:
      self.events.add(EventName.lowMemory)

    # Alert if fan isn't spinning for 5 seconds
    if self.sm['peripheralState'].pandaType != log.PandaState.PandaType.unknown:
      if self.sm['peripheralState'].fanSpeedRpm < 500 and self.sm['deviceState'].fanSpeedPercentDesired > 50:
        # allow enough time for the fan controller in the panda to recover from stalls
        if (self.sm.frame - self.last_functional_fan_frame) * DT_CTRL > 15.0:
          self.events.add(EventName.fanMalfunction)
      else:
        self.last_functional_fan_frame = self.sm.frame

    # Handle calibration status
    cal_status = self.sm['extrinsicsCalibration'].calStatus
    if cal_status != log.ExtrinsicsCalibration.Status.calibrated:
      if cal_status == log.ExtrinsicsCalibration.Status.uncalibrated:
        self.events.add(EventName.calibrationIncomplete)
      elif cal_status == log.ExtrinsicsCalibration.Status.recalibrating:
        if not self.recalibrating_seen:
          set_offroad_alert("Offroad_Recalibration", True)
        self.recalibrating_seen = True
        self.events.add(EventName.calibrationRecalibrating)
      else:
        self.events.add(EventName.calibrationInvalid)

    # Lane departure warning
    if self.is_ldw_enabled and self.sm.valid['driverAssistance']:
      if self.sm['driverAssistance'].leftLaneDeparture or self.sm['driverAssistance'].rightLaneDeparture:
        self.events.add(EventName.ldw)

    # ******************************************************************************************
    #  NOTE: To fork maintainers.
    #  Disabling or nerfing safety features will get you and your users banned from our servers.
    #  We recommend that you do not change these numbers from the defaults.
    if self.sm.updated['extrinsicsCalibration']:
      self.pose_calibrator.feed_extrinsics_calibration(self.sm['extrinsicsCalibration'])
    if self.sm.updated['deviceMotion']:
      device_motion = Pose.from_device_motion(self.sm['deviceMotion'])
      self.calibrated_pose = self.pose_calibrator.build_calibrated_pose(device_motion)

    if self.calibrated_pose is not None and not self.CP.notCar:
      excessive_actuation = self.excessive_actuation_check.update(self.sm, CS, self.calibrated_pose)
      if not self.excessive_actuation and excessive_actuation is not None:
        set_offroad_alert("Offroad_ExcessiveActuation", True, extra_text=str(excessive_actuation))
        self.excessive_actuation = True

    if self.excessive_actuation:
      self.events.add(EventName.excessiveActuation)
    # ******************************************************************************************

    # Handle lane change
    if self.sm['modelV2'].meta.laneChangeState == LaneChangeState.preLaneChange:
      direction = self.sm['modelV2'].meta.laneChangeDirection
      atc_side_blocked = False
      try:
        atc_st = read_ev4_atc_status_shm(max_age_s=0.6)
        if isinstance(atc_st, dict):
          blk_txt = str(atc_st.get("manual_blocked_reason") or atc_st.get("blocked_reason") or "")
          atc_side_blocked = any(tok in blk_txt for tok in ("후측방", "측방차량", "후방접근", "멀티근접"))
      except Exception:
        atc_side_blocked = False
      if (CS.leftBlindspot and direction == LaneChangeDirection.left) or \
         (CS.rightBlindspot and direction == LaneChangeDirection.right) or \
         atc_side_blocked:
        self.events.add(EventName.laneChangeBlocked)
      else:
        if direction == LaneChangeDirection.left:
          self.events.add(EventName.preLaneChangeLeft)
        else:
          self.events.add(EventName.preLaneChangeRight)
    elif self.sm['modelV2'].meta.laneChangeState in (LaneChangeState.laneChangeStarting,
                                                    LaneChangeState.laneChangeFinishing):
      self.events.add(EventName.laneChange)

    for i, pandaState in enumerate(self.sm['pandaStates']):
      # All pandas must match the list of safetyConfigs, and if outside this list, must be silent or noOutput
      if i < len(self.CP.safetyConfigs):
        safety_mismatch = pandaState.safetyModel != self.CP.safetyConfigs[i].safetyModel or \
                          pandaState.safetyParam != self.CP.safetyConfigs[i].safetyParam or \
                          pandaState.alternativeExperience != self.CP.alternativeExperience
      else:
        safety_mismatch = pandaState.safetyModel not in IGNORED_SAFETY_MODES

      # safety mismatch allows some time for pandad to set the safety mode and publish it back from panda
      if (safety_mismatch and self.sm.frame*DT_CTRL > 10.) or pandaState.safetyRxChecksInvalid or self.mismatch_counter >= 200:
        self.events.add(EventName.controlsMismatch)

      if log.PandaState.FaultType.relayMalfunction in pandaState.faults:
        self.events.add(EventName.relayMalfunction)

    # Handle HW and system malfunctions
    # Order is very intentional here. Be careful when modifying this.
    # All events here should at least have NO_ENTRY and SOFT_DISABLE.
    num_events = len(self.events)

    if self.big_model_active and big_failed:
      self.events.add(EventName.bigModelFailed)

    not_running = {p.name for p in self.sm['managerState'].processes if not p.running and p.shouldBeRunning}
    if self.sm.recv_frame['managerState'] and len(not_running):
      if not_running != self.not_running_prev:
        cloudlog.event("process_not_running", not_running=not_running, error=True)
      self.not_running_prev = not_running
    if self.sm.recv_frame['managerState'] and not_running:
      self.events.add(EventName.processNotRunning)
    else:
      if not SIMULATION and not self.rk.lagging:
        if not self.sm.all_alive(self.camera_packets):
          self.events.add(EventName.cameraMalfunction)
        elif not self.sm.all_freq_ok(self.camera_packets):
          self.events.add(EventName.cameraFrameRate)
    if not REPLAY and self.rk.lagging:
      self.events.add(EventName.selfdrivedLagging)
      if not self.lagging_logged:
        # One record per lag episode so core-4 CPU saturation shows up in the daily error log
        cloudlog.event("selfdrivedLagging", avg_dt_ms=round(float(self.rk.avg_dt.get_average()) * 1000.0, 2),
                       enabled=self.enabled, **({'error': True} if self.enabled else {}))
        self.lagging_logged = True
    else:
      self.lagging_logged = False
    if self.CP.openpilotLongitudinalControl:
      if self.sm['radarState'].radarErrors.canError:
        self.events.add(EventName.canError)
      elif self.sm['radarState'].radarErrors.radarUnavailableTemporary:
        self.events.add(EventName.radarTempUnavailable)
      elif any(self.sm['radarState'].radarErrors.to_dict().values()):
        self.events.add(EventName.radarFault)
    if CS.canValid:
      if self.can_valid_since is None:
        self.can_valid_since = time.monotonic()
    else:
      self.can_valid_since = None

    if CS.canTimeout:
      self.events.add(EventName.canBusMissing)
    elif not CS.canValid:
      self.events.add(EventName.canError)

    # generic catch-all. ideally, a more specific event should be added above instead
    has_disable_events = self.events.contains(ET.NO_ENTRY) and (self.events.contains(ET.SOFT_DISABLE) or self.events.contains(ET.IMMEDIATE_DISABLE))
    no_system_errors = (not has_disable_events) or (len(self.events) == num_events)
    warmup_sec = 5.
    big_model_settling = self.big_model_loading or time.monotonic() < self.big_model_ready_t + warmup_sec
    if not self.sm.all_checks() and no_system_errors and not big_model_settling:  # the load holds modelV2 and friends back on purpose
      if not self.sm.all_alive():
        self.events.add(EventName.commIssue)
      elif not self.sm.all_freq_ok():
        self.events.add(EventName.commIssueAvgFreq)
      else:
        self.events.add(EventName.commIssue)

      logs = _collect_comm_issue_logs(self.sm)
      if logs != self.logged_comm_issue:
        # Startup / delayed-EV-ready CAN bringup valid-flag cascade is normal while disengaged:
        # keep the event active, but only record it at ERROR level when engaged or after the 20s bringup grace window.
        now_m = time.monotonic()
        in_startup_grace = (self.initialized_t is None) or (now_m - self.initialized_t < 20.0)
        in_can_bringup_grace = (self.can_valid_since is not None) and (now_m - self.can_valid_since < 20.0)
        # NOTE: cloudlog.event treats the mere presence of the 'error' kwarg as ERROR level, so only pass it when true.
        log_as_error = bool(self.enabled or not (in_startup_grace or in_can_bringup_grace))
        cloudlog.event("commIssue", **logs, **({'error': True} if log_as_error else {}))
        self.logged_comm_issue = logs
    else:
      self.logged_comm_issue = None

    if not self.CP.notCar and not big_model_settling:  # localization has nothing to work with during the load
      # the defaults of a message that was never received are not a localizer failure
      if self.sm.seen['deviceMotion'] and not self.sm['deviceMotion'].posenetOK:
        self.events.add(EventName.posenetInvalid)
      if self.sm.seen['deviceMotion'] and not self.sm['deviceMotion'].inputsOK:
        self.events.add(EventName.locationdTemporaryError)
      if (self.sm.seen['vehicleParameters'] and not self.sm['vehicleParameters'].valid and cal_status == log.ExtrinsicsCalibration.Status.calibrated and
          not TESTING_CLOSET and (not SIMULATION or REPLAY)):
        self.events.add(EventName.paramsdTemporaryError)

    # conservative HW alert. if the data or frequency are off, locationd will throw an error
    if any((self.sm.frame - self.sm.recv_frame[s])*DT_CTRL > 10. for s in self.sensor_packets):
      self.events.add(EventName.sensorDataInvalid)

    if not REPLAY:
      # Check for mismatch between openpilot and car's PCM (only flag when car cruise is active without openpilot)
      cruise_mismatch = CS.cruiseState.enabled and (not self.enabled)
      self.cruise_mismatch_counter = self.cruise_mismatch_counter + 1 if cruise_mismatch else 0
      if self.cruise_mismatch_counter > int(6. / DT_CTRL):
        self.events.add(EventName.cruiseMismatch)

    # Model lagging check before SoftFaultWindow so transient blips can be debounced
    if not SIMULATION or REPLAY:
      if self.sm['modelV2'].frameDropPerc > 1 and not big_model_settling:
        self.events.add(EventName.modeldLagging)

    # EV4 safety guards (toggleable live via common.ev4SafetyGuards)
    try:
      ev4_guards_on = bool(ntune_common_enabled("ev4SafetyGuards"))
    except Exception:
      ev4_guards_on = True

    if ev4_guards_on:
      now_boot_ns = time.clock_gettime_ns(time.CLOCK_BOOTTIME) if hasattr(time, 'CLOCK_BOOTTIME') else time.monotonic_ns()
      now_ns = time.monotonic_ns()
      now_s = now_ns * 1e-9
      # 1) Parked door/seatbelt while engaged: clean USER_DISABLE disengage instead of harsh SOFT_DISABLE
      #    (keep ET.NO_ENTRY intact when disengaged so engaging while parked with door open / belt off stays blocked)
      if self.enabled:
        gear_name = str(CS.gearShifter)
        for ev_nm in (EventName.doorOpen, EventName.seatbeltNotLatched):
          if ev_nm in self.events.names:
            ev_str = EVENT_NAME.get(ev_nm, "")
            if DriverConditionPolicy.should_suppress_soft_disable(gear_name, float(CS.vEgo), ev_str):
              self.events.events = [e for e in self.events.events if e != ev_nm]
              if EventName.pcmDisable not in self.events.names:
                self.events.add(EventName.pcmDisable)

      # 2) Brief (<0.5s) gear shifter pass-through unknown tolerance while engaged
      if self._panda_fast_cut.check_gear_unknown_pause(CS.gearShifter == car.CarState.GearShifter.unknown, now_ns):
        if self.enabled and EventName.wrongGear in self.events.names:
          self.events.events = [e for e in self.events.events if e != EventName.wrongGear]

      # 3) ~300ms (3x 10 Hz pandaStates) fast longitudinal cut on fresh post-engage !controlsAllowed (CLOCK_BOOTTIME aligned)
      if self._panda_fast_cut.update(
        enabled=self.enabled,
        now_mono_ns=now_boot_ns,
        panda_states=self.sm['pandaStates'],
        panda_log_mono_ns=int(self.sm.logMonoTime['pandaStates']),
        ignored_safety_modes=IGNORED_SAFETY_MODES,
      ):
        if self.CP.openpilotLongitudinalControl and EventName.cruiseDisabled not in self.events.names:
          self.events.add(EventName.cruiseDisabled)

      # 4) SoftFaultWindow: absorb only explicit transient SOFT_DISABLE blips (<0.5s in 1.0s) while engaged
      #    Use actual elapsed monotonic dt so <50 Hz loop lag / card hang still accumulates past 0.5s.
      step_dt = (
        min(max(now_s - self._last_soft_fault_mono_s, DT_CTRL), self._soft_fault_window.window_s)
        if self._last_soft_fault_mono_s > 0.0
        else DT_CTRL
      )
      self._last_soft_fault_mono_s = now_s
      has_imm = self.events.contains(ET.IMMEDIATE_DISABLE) or self.events.contains(ET.USER_DISABLE)
      transient_soft_evs = [e for e in self.events.events if EVENT_NAME.get(e, "") in TRANSIENT_SOFT_FAULT_NAMES]
      if self.enabled and transient_soft_evs:
        allow_soft = self._soft_fault_window.update(
          now_s=now_s,
          dt_s=step_dt,
          soft_names=[EVENT_NAME.get(e, str(e)) for e in transient_soft_evs],
          has_critical=has_imm,
        )
        if not allow_soft:
          soft_set = set(transient_soft_evs)
          self.events.events = [e for e in self.events.events if e not in soft_set]
      else:
        self._soft_fault_window.update(now_s=now_s, dt_s=step_dt, soft_names=[], has_critical=False)

      # 5) SteerStopWarning: guarantee Priority.HIGH alert on any unwhitelisted latActive True -> False drop
      mad_mode = (self.CP.brand == 'hyundai' and self.CP.pcmCruise)
      lat_act = bool(self.sm['carControl'].latActive) if self.sm.alive['carControl'] else False
      below_steer_speed = (not self.CP.steerAtStandstill) and (abs(float(CS.vEgo)) <= max(float(self.CP.minSteerSpeed), 0.3) + 0.15)
      intentional_stop = (
        bool(CS.standstill)
        or below_steer_speed
        or bool(CS.steeringPressed)
        or (EventName.steerTempUnavailableSilent in self.events.names)
        or CS.gearShifter in (car.CarState.GearShifter.park, car.CarState.GearShifter.reverse, car.CarState.GearShifter.neutral)
        or not self.enabled
        or self.events.contains(ET.USER_DISABLE)
        or (bool(CS.brakePressed) and not mad_mode)
      )
      already_high = self.events.contains(ET.IMMEDIATE_DISABLE) or self.events.contains(ET.SOFT_DISABLE)
      eff_intentional = intentional_stop or self._prev_steer_stop_intentional
      eff_already_high = already_high or self._prev_steer_stop_high
      self._prev_steer_stop_intentional = intentional_stop
      self._prev_steer_stop_high = already_high
      if self._steer_stop_warning.update(lat_active=lat_act, intentional_stop=eff_intentional, alert_already_high=eff_already_high):
        al = Alert(
          "핸들을 잡으세요",
          "조향 보조 해제됨",
          AlertStatus.critical,
          AlertSize.mid,
          AlertPriority.HIGH,
          VisualAlert.steerRequired,
          AudibleAlert.warningSoft,
          2.0,
        )
        al.alert_type = "steerStopWarning/permanent"
        al.event_type = ET.PERMANENT
        self._custom_alerts.append(al)
    else:
      self._panda_fast_cut.update(enabled=False, now_mono_ns=0, panda_states=(), panda_log_mono_ns=0, ignored_safety_modes=IGNORED_SAFETY_MODES)
      self._panda_fast_cut.check_gear_unknown_pause(False, 0)
      self._soft_fault_window.reset()
      self._last_soft_fault_mono_s = 0.0
      self._steer_stop_warning.reset()
      self._prev_steer_stop_intentional = False
      self._prev_steer_stop_high = False

    # 3s silent-wait LeadDepartedAlert (from longitudinal_planner LaunchEnhancer)
    now_ld = time.monotonic()
    if (now_ld - self._last_lead_departed_poll) >= 0.2:
      self._last_lead_departed_poll = now_ld
      try:
        import json as _json
        if os.path.exists(LEAD_DEPARTED_SHM_PATH):
          with open(LEAD_DEPARTED_SHM_PATH, encoding="utf-8") as _f:
            _ld = _json.load(_f)
          if isinstance(_ld, dict) and bool(_ld.get("active", False)):
            mono_ld = float(_ld.get("mono", 0.0) or 0.0)
            tok = (int(_ld.get("seq", 0)), round(mono_ld, 3))
            if mono_ld > self._lead_departed_init_mono and 0.0 <= (now_ld - mono_ld) < 5.0 and tok != self._last_lead_departed_token:
              self._last_lead_departed_token = tok
              al = Alert(
                "앞차가 출발했습니다",
                "주변 확인 후 출발하세요",
                AlertStatus.normal,
                AlertSize.mid,
                AlertPriority.LOW,
                VisualAlert.none,
                AudibleAlert.prompt,
                2.5,
              )
              al.alert_type = "leadDeparted/permanent"
              al.event_type = ET.PERMANENT
              self._custom_alerts.append(al)
      except Exception:
        pass

    # Send a "steering required alert" if saturation count has reached the limit
    if CS.steeringPressed:
      self.last_steering_pressed_frame = self.sm.frame
    recent_steer_pressed = (self.sm.frame - self.last_steering_pressed_frame)*DT_CTRL < 2.0
    controlstate = self.sm['controlsState']
    lac = getattr(controlstate.lateralControlState, controlstate.lateralControlState.which())
    if lac.active and not recent_steer_pressed and not self.CP.notCar:
      clipped_speed = max(CS.vEgo, 0.3)
      actual_lateral_accel = controlstate.curvature * (clipped_speed**2)
      desired_lateral_accel = self.sm['modelV2'].action.desiredCurvature * (clipped_speed**2)
      undershooting = abs(desired_lateral_accel) / abs(1e-3 + actual_lateral_accel) > 1.2
      turning = abs(desired_lateral_accel) > 1.0
      angle_held = False
      if ev4_guards_on and self.CP.carFingerprint == "KIA_EV4" and self.CP.steerControlType == car.CarParams.SteerControlType.angle:
        des_ang = float(getattr(lac, 'steeringAngleDesiredDeg', 0.0) or 0.0)
        spas_wide = False
        try:
          spas_max = min(25.0, max(0.0, float(ntune_common_get("ev4SpasSteerMaxKph"))))
          spas_wide = (
            spas_max > 0.0
            and CS.gearShifter == car.CarState.GearShifter.drive
            and not CS.gasPressed
            and (float(CS.vEgoRaw) * 3.6) <= (spas_max + 1.5)
          )
        except Exception:
          pass
        angle_held = is_angle_held_at_limit(des_ang, spas_wide_zone=spas_wide)
      if (undershooting and turning and lac.saturated) or angle_held:
        self.events.add(EventName.steerSaturated)
        if angle_held:
          log_feature_event("safety_guard", "angle_saturation", held_at_limit=True, v_ego=round(CS.vEgo, 1), throttle_key="ang_sat", min_interval_s=2.0)

    # Check for FCW
    stock_long_is_braking = self.enabled and not self.CP.openpilotLongitudinalControl and CS.aEgo < -1.25
    model_fcw = self.sm['modelV2'].meta.hardBrakePredicted and not CS.brakePressed and not stock_long_is_braking
    planner_fcw = self.sm['longitudinalPlan'].fcw and self.enabled
    if (planner_fcw or model_fcw) and not self.CP.notCar:
      self.events.add(EventName.fcw)
    # EV4 stock front-camera FCW (CCNC_0x161 ALERTS_1 1..5 -> CS.stockFcw) -> comma 'BRAKE!' chime (deduplicated)
    if CS.stockFcw and CS.canValid and not self.CP.notCar and EventName.fcw not in self.events.names:
      self.events.add(EventName.fcw)
      log_feature_event("safety_guard", "stock_fcw_alert", v_ego=round(CS.vEgo, 1), throttle_key="stock_fcw", min_interval_s=1.0)

    # GPS checks
    gps_ok = self.sm.recv_frame[self.gps_location_service] > 0 and (self.sm.frame - self.sm.recv_frame[self.gps_location_service]) * DT_CTRL < 2.0
    if not gps_ok and self.sm['deviceMotion'].inputsOK and (self.distance_traveled > 1500):
      self.events.add(EventName.noGps)
    if gps_ok:
      self.distance_traveled = 0
    self.distance_traveled += abs(CS.vEgo) * DT_CTRL

    # Decrement personality on distance button press (skip when Hyundai CruiseStateManager manages 1-4 gap bars)
    if self.CP.openpilotLongitudinalControl and not (self.CP.brand == 'hyundai' and self.CP.pcmCruise):
      if any(not be.pressed and be.type == ButtonType.gapAdjustCruise for be in CS.buttonEvents):
        self.personality = (self.personality - 1) % 3
        self.params.put('LongitudinalPersonality', self.personality)
        self.events.add(EventName.personalityChanged)

  def data_sample(self):
    _car_state = messaging.recv_one(self.car_state_sock)
    self._cs_fresh = _car_state is not None
    CS = _car_state.carState if _car_state else self.CS_prev

    self.sm.update(0)

    if not self.initialized:
      all_valid = CS.canValid and self.sm.all_checks()
      timed_out = self.sm.frame * DT_CTRL > 12.
      if all_valid or timed_out or (SIMULATION and not REPLAY):
        available_streams = VisionIpcClient.available_streams("camerad", block=False)
        if VisionStreamType.VISION_STREAM_NARROW_ROAD not in available_streams:
          self.sm.ignore_alive.append('narrowRoadCameraState')
          self.sm.ignore_valid.append('narrowRoadCameraState')
        if VisionStreamType.VISION_STREAM_WIDE_ROAD not in available_streams:
          self.sm.ignore_alive.append('wideRoadCameraState')
          self.sm.ignore_valid.append('wideRoadCameraState')

        if REPLAY and any(ps.controlsAllowed for ps in self.sm['pandaStates']):
          self.state_machine.state = State.enabled

        self.initialized = True
        self.initialized_t = time.monotonic()
        if CS.canValid:
          self.can_valid_since = self.initialized_t
        init_logs = _collect_comm_issue_logs(self.sm)
        # Parked pre-EV-Ready boots (canValid=False, standstill) naturally time out before vehicle CAN starts;
        # still log ERROR if CAN is valid (or vehicle is moving) and services failed to initialize.
        parked_can_asleep = (not CS.canValid) and (abs(CS.vEgo) < 0.3)
        init_has_error = bool((not parked_can_asleep) and (timed_out or init_logs['invalid'] or init_logs['not_alive']))
        cloudlog.event(
          "selfdrived.initialized",
          dt=self.sm.frame*DT_CTRL,
          timeout=timed_out,
          canValid=CS.canValid,
          **init_logs,
          **({'error': True} if init_has_error else {}),
        )

    # When the panda and selfdrived do not agree on controls_allowed
    # we want to disengage openpilot. However the status from the panda goes through
    # another socket other than the CAN messages and one can arrive earlier than the other.
    # Therefore we allow a mismatch for two samples, then we trigger the disengagement.
    if not self.enabled:
      self.mismatch_counter = 0

    # All pandas not in silent mode must have controlsAllowed when openpilot is enabled
    if self.enabled and any(not ps.controlsAllowed for ps in self.sm['pandaStates']
           if ps.safetyModel not in IGNORED_SAFETY_MODES):
      self.mismatch_counter += 1
    else:
      self.mismatch_counter = 0

    return CS

  def update_alerts(self, CS):
    clear_event_types = set()
    if ET.WARNING not in self.state_machine.current_alert_types:
      clear_event_types.add(ET.WARNING)
    if self.enabled:
      clear_event_types.add(ET.NO_ENTRY)

    pers = LONGITUDINAL_PERSONALITY_MAP[self.personality]
    alerts = self.events.create_alerts(self.state_machine.current_alert_types, [self.CP, CS, self.sm, self.is_metric,
                                                                                self.state_machine.soft_disable_timer, pers])
    if self._custom_alerts:
      alerts.extend(self._custom_alerts)
      self._custom_alerts.clear()
    self.AM.add_many(self.sm.frame, alerts)
    self.AM.process_alerts(self.sm.frame, clear_event_types)

  def publish_selfdriveState(self, CS):
    # selfdriveState
    ss_msg = messaging.new_message('selfdriveState')
    ss_msg.valid = True
    ss = ss_msg.selfdriveState
    ss.enabled = self.enabled
    ss.active = self.active
    ss.state = self.state_machine.state
    ss.engageable = not self.events.contains(ET.NO_ENTRY)
    ss.personality = self.personality

    ss.alertText1 = self.AM.current_alert.alert_text_1
    ss.alertText2 = self.AM.current_alert.alert_text_2
    ss.alertSize = self.AM.current_alert.alert_size
    ss.alertStatus = self.AM.current_alert.alert_status
    ss.alertType = self.AM.current_alert.alert_type
    ss.alertSound = self.AM.current_alert.audible_alert
    ss.alertHudVisual = self.AM.current_alert.visual_alert

    self.pm.send('selfdriveState', ss_msg)

    # onroadEvents - logged every second or on change
    if (self.sm.frame % int(1. / DT_CTRL) == 0) or (self.events.names != self.events_prev):
      ce_send = messaging.new_message('onroadEvents', len(self.events))
      ce_send.valid = True
      ce_send.onroadEvents = self.events.to_msg()
      self.pm.send('onroadEvents', ce_send)
    self.events_prev = self.events.names.copy()

  def step(self):
    CS = self.data_sample()
    self.update_events(CS)
    if not self.CP.passive and self.initialized:
      self.enabled, self.active = self.state_machine.update(self.events)
    self.update_alerts(CS)

    self.publish_selfdriveState(CS)

    self.CS_prev = CS

  # file reads can block for 100+ ms when the disk is busy, so keep them off the 100 Hz loop
  def params_thread(self, evt):
    while not evt.is_set():
      self.chestnut_loading = self.params.get_bool("ChestnutLoading")
      self.chestnut_active = self.params.get("ChestnutActive")
      self.is_metric = self.params.get_bool("IsMetric")
      self.is_ldw_enabled = self.params.get_bool("IsLdwEnabled")
      self.disengage_on_accelerator = self.params.get_bool("DisengageOnAccelerator")
      self.dm_disabled = self.params.get_bool("DisableDM")
      personality = self.params.get("LongitudinalPersonality", return_default=True)
      if personality != self._personality_param:
        self.personality = self._personality_param = personality
      pending_toggle: bool | None = None
      with self._dashcam_toggle_lock:
        if self._dashcam_toggle_pending is not None:
          pending_toggle = self._dashcam_toggle_pending
          self._dashcam_toggle_pending = None
      if pending_toggle is not None:
        try:
          self.params.put_bool("OpenpilotEnabledToggle", pending_toggle, block=True)
          try:
            from openpilot.selfdrive.controls.ntune import cancel_pending_reboot_param
            cancel_pending_reboot_param("OpenpilotEnabledToggle")
          except Exception:
            pass
          self.params.put_bool("OnroadCycleRequested", True, block=True)
        except Exception:
          cloudlog.exception("dashcam_button_toggle.params_write_failed")
      time.sleep(0.1)

  def run(self):
    e = threading.Event()
    t = threading.Thread(target=self.params_thread, args=(e, ))
    try:
      t.start()
      while True:
        self.step()
        self.rk.monitor_time()
    finally:
      e.set()
      t.join()


def main():
  config_realtime_process(4, Priority.CTRL_HIGH)
  s = SelfdriveD()
  s.run()

if __name__ == "__main__":
  main()
