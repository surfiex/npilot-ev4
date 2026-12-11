from collections import deque
import copy
import math
import time

from opendbc.can import CANDefine, CANParser
from opendbc.can.parser import MessageState
from opendbc.car import Bus, create_button_events, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.hyundai import spas
from opendbc.car.hyundai.hyundaicanfd import CanBus, hkg_can_fd_checksum
from opendbc.car.hyundai.values import HyundaiFlags, HyundaiExFlags, CAR, DBC, Buttons, CarControllerParams
from opendbc.car.interfaces import CarStateBase
from openpilot.selfdrive.controls.neokii.cruise_state_manager import CruiseStateManager

try:
  from openpilot.selfdrive.controls.neokii.ev4_battery import EV4_BATT_CAN_ADDRS, Ev4BatteryDecoder
except Exception:
  EV4_BATT_CAN_ADDRS = ()
  Ev4BatteryDecoder = None

try:
  from openpilot.selfdrive.controls.neokii.ev4_adas_navi import (
    EV4_EXTRA_BUS0_ADDRS,
    EV4_NAVI_BUS0_ADDRS,
    EV4_NAVI_BUS1_ADDRS,
    Ev4AdasNaviManager,
  )
except Exception:
  EV4_EXTRA_BUS0_ADDRS = ()
  EV4_NAVI_BUS0_ADDRS = ()
  EV4_NAVI_BUS1_ADDRS = ()
  Ev4AdasNaviManager = None

try:
  from openpilot.selfdrive.controls.ntune import ntune_common_enabled
except Exception:
  def ntune_common_enabled(_key: str) -> bool:
    return False

ButtonType = structs.CarState.ButtonEvent.Type

PREV_BUTTON_SAMPLES = 8
CLUSTER_SAMPLE_RATE = 20  # frames
STANDSTILL_THRESHOLD = 12 * 0.03125
CANFD_AVH_LAMP_ACTIVE = 2
CANFD_AVH_RELEASE_GRACE_FRAMES = 50


def update_canfd_auto_hold_interlock_state(avh_state: int, avh_lamp: int, oem_hold_latched: bool,
                                           release_grace_frames: int) -> tuple[bool, int]:
  """Track OEM AutoHold without confusing SCC-induced hydraulic holds."""
  if avh_lamp == CANFD_AVH_LAMP_ACTIVE:
    oem_hold_latched = True
    release_grace_frames = CANFD_AVH_RELEASE_GRACE_FRAMES
  elif oem_hold_latched and avh_state == 2:
    release_grace_frames = CANFD_AVH_RELEASE_GRACE_FRAMES
  elif oem_hold_latched:
    release_grace_frames = max(0, release_grace_frames - 1)
    if release_grace_frames == 0:
      oem_hold_latched = False
  else:
    release_grace_frames = 0
  return oem_hold_latched, release_grace_frames

# Cancel button can sometimes be ACC pause/resume button, main button can also enable on some cars
ENABLE_BUTTONS = (Buttons.RES_ACCEL, Buttons.SET_DECEL, Buttons.CANCEL)
BUTTONS_DICT = {Buttons.RES_ACCEL: ButtonType.accelCruise, Buttons.SET_DECEL: ButtonType.decelCruise,
                Buttons.GAP_DIST: ButtonType.gapAdjustCruise, Buttons.CANCEL: ButtonType.cancel}

CANFD_CAMERA_TX_TEMPLATES = (
  ("SCC_CONTROL", "scc_control", 0x1A0, 32),
  ("LFA_ALT", "lfa_alt", 0xCB, 24),
  ("LFA", "lfa", 0x12A, 16),
  ("CCNC_0x161", "ccnc_0x161", 0x161, 32),
  ("CCNC_0x162", "ccnc_0x162", 0x162, 32),
  ("LFAHDA_CLUSTER", "lfahda_cluster", 0x1E0, 16),
  ("ADRV_0x1ea", "adrv_0x1ea", 0x1EA, 32),
  ("ADRV_0x200", "adrv_0x200", 0x200, 8),
)

CANFD_OPTIONAL_PT_MESSAGES = (
  ("DOORS_SEATBELTS", 0x411, True, True),
  ("BLINKERS", 0x413, True, True),
  ("BLINKERS_ALT", 0x3E3, True, True),
  ("MANUAL_SPEED_LIMIT_ASSIST", 0x2E0, True, False),
  ("CRUISE_BUTTONS_ALT2", 0x10B, True, True),
  ("CANFD_HDA_INFO_364", 0x364, True, True),
  ("TPMS", 0x3A0, True, True),
  ("ESP_STATUS", 0x60, False, False),
)


class _RawBurstMessageState(MessageState):
  """MessageState subclass preserving every raw frame in multi-frame CAN bursts (e.g. 0x099/0x09A)."""

  def parse(self, nanos: int, dat: bytes) -> bool:
    ok = super().parse(nanos, dat)
    if ok:
      burst = getattr(self, "raw_burst", None)
      if burst is None:
        burst = deque(maxlen=64)
        self.raw_burst = burst
      burst.append((nanos, bytes(dat)))
    return ok


class CarState(CarStateBase):
  def __init__(self, CP):
    super().__init__(CP)
    can_define = CANDefine(DBC[CP.carFingerprint][Bus.pt])

    self.cruise_buttons: deque = deque([Buttons.NONE] * PREV_BUTTON_SAMPLES, maxlen=PREV_BUTTON_SAMPLES)
    self.main_buttons: deque = deque([Buttons.NONE] * PREV_BUTTON_SAMPLES, maxlen=PREV_BUTTON_SAMPLES)
    self.lda_button = 0

    self.gear_msg_canfd = "ACCELERATOR" if CP.flags & HyundaiFlags.EV else \
                          "GEAR_ALT" if CP.flags & HyundaiFlags.CANFD_ALT_GEARS else \
                          "GEAR_ALT_2" if CP.flags & HyundaiFlags.CANFD_ALT_GEARS_2 else \
                          "GEAR_SHIFTER"
    if CP.flags & HyundaiFlags.CANFD:
      self.shifter_values = can_define.dv[self.gear_msg_canfd]["GEAR"]
    elif CP.flags & (HyundaiFlags.HYBRID | HyundaiFlags.EV):
      self.shifter_values = can_define.dv["ELECT_GEAR"]["Elect_Gear_Shifter"]
    elif self.CP.flags & HyundaiFlags.CLUSTER_GEARS:
      self.shifter_values = can_define.dv["CLU15"]["CF_Clu_Gear"]
    elif self.CP.flags & HyundaiFlags.TCU_GEARS:
      self.shifter_values = can_define.dv["TCU12"]["CUR_GR"]
    elif CP.flags & HyundaiFlags.FCEV:
      self.shifter_values = can_define.dv["EMS20"]["HYDROGEN_GEAR_SHIFTER"]
    else:
      self.shifter_values = can_define.dv["LVR12"]["CF_Lvr_Gear"]

    self.accelerator_msg_canfd = "ACCELERATOR" if CP.flags & HyundaiFlags.EV else \
                                 "ACCELERATOR_ALT" if CP.flags & HyundaiFlags.HYBRID else \
                                 "ACCELERATOR_BRAKE_ALT"
    self.cruise_btns_msg_canfd = "CRUISE_BUTTONS_ALT" if CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS else \
                                 "CRUISE_BUTTONS"
    self.is_metric = False
    self.buttons_counter = 0

    self.cruise_info = {}
    self.cruise_info_raw = None

    # On some cars, CLU15->CF_Clu_VehicleSpeed can oscillate faster than the dash updates. Sample at 5 Hz
    self.cluster_speed = 0
    self.cluster_speed_counter = CLUSTER_SAMPLE_RATE

    self.params = CarControllerParams(CP)
    self.mdps_error_cnt = 0
    self.cruise_unavail_cnt = 0
    self.lfa_btn = 0
    self.lfa_enabled = False
    self.canfd_buttons = None
    self.canfd_buttons_raw = None
    self.cruise_buttons_alt2 = None
    self.lfa_block_msg = None
    self.cp_bsm = None
    self.paddle_button = 0
    self.paddle_hold_frames = 0
    self.left_lane_dashed = False
    self.right_lane_dashed = False
    # EV4 physical blinker stalk (0x3E3) & SPAS stock-stream monitor (0x165/0x16A)
    self.spas_monitor = spas.StockMonitor(bus=CanBus(CP).ECAN) if (
      (CP.flags & HyundaiFlags.CANFD) and (CP.flags & HyundaiFlags.CANFD_CAMERA_SCC)
    ) else None
    self._spas_registered = False
    self._spas_ts: dict[int, int] = {}
    self.ev4_stalk_valid = False
    self.ev4_left_stalk = False
    self.ev4_right_stalk = False
    self._ev4_prev_left_stalk = False
    self._ev4_prev_right_stalk = False
    self.ev4_driver_blinker_dir = "none"
    self._ev4_driver_blinker_until = 0.0
    self.ev4_left_lamp = False
    self.ev4_right_lamp = False
    self.ev4_kick_dir = "none"
    self.ev4_kick_hold_until = 0.0
    self._ev4_blinker_shm_sig: tuple | None = None
    self._ev4_blinker_shm_mono = 0.0
    self._ev4_batt = Ev4BatteryDecoder() if (
      Ev4BatteryDecoder is not None and (CP.flags & HyundaiFlags.EV) and (CP.flags & HyundaiFlags.CANFD)
    ) else None
    self._ev4_batt_registered = False
    self._ev4_batt_ts: dict[int, int] = {}
    self._ev4_adas_navi = Ev4AdasNaviManager() if (
      Ev4AdasNaviManager is not None and (CP.flags & HyundaiFlags.EV) and (CP.flags & HyundaiFlags.CANFD)
    ) else None
    self._ev4_adas_navi_registered = False
    self._ev4_adas_navi_alt_registered = False
    self._ev4_adas_navi_ts: dict[tuple[int, int], int] = {}

    # CAN-FD Camera-SCC (SCC2) live RX templates
    self.mdps = None
    self.mdps_raw = None
    self.tcs = None
    self.tcs_raw = None
    self.scc_control = None
    self.scc_control_raw = None
    self.lfa_alt = None
    self.lfa_alt_raw = None
    self.lfa = None
    self.lfa_raw = None
    self.ccnc_0x161 = None
    self.ccnc_0x161_raw = None
    self.ccnc_0x162 = None
    self.ccnc_0x162_raw = None
    self.lfahda_cluster = None
    self.lfahda_cluster_raw = None
    self.adrv_0x1ea = None
    self.adrv_0x1ea_raw = None
    self.adrv_0x200 = None
    self.adrv_0x200_raw = None

    self.MainMode_ACC = False
    self.ACCMode = 0
    self.main_enabled = bool(CP.openpilotLongitudinalControl and (CP.flags & HyundaiFlags.CANFD))
    self.canfd_scc_hold = False
    self.canfd_avh_hold_latched = False
    self.canfd_avh_release_grace = 0
    self.canfd_steer_rate_angle: float | None = None
    self.canfd_steer_rate_stamp: int = 0
    self.canfd_steer_rate_sign: float = 0.0
    self.radar_state = None
    self.model_v2 = None

    self.mdps12 = None
    self.scc11 = None
    self.scc12 = None
    self.scc13 = None
    self.scc14 = None
    self.clu11 = None
    self.lkas11 = None

  def recent_button_interaction(self) -> bool:
    return any(btn in ENABLE_BUTTONS for btn in self.cruise_buttons) or any(self.main_buttons)

  def _discover_canfd_messages(self, cp: CANParser, cp_cam: CANParser) -> None:
    for name, addr, ign_cnt, ign_crc in CANFD_OPTIONAL_PT_MESSAGES:
      if addr in cp.seen_addresses and addr not in cp.addresses:
        cp._add_message(name, math.nan, ignore_counter=ign_cnt, ignore_checksum=ign_crc)

    if self.CP.flags & HyundaiFlags.HAS_BSM:
      for parser in (cp_cam, cp):
        if 0x1BA in parser.seen_addresses and 0x1BA not in parser.addresses:
          parser._add_message("ADAS_CMD_50_50ms", math.nan, ignore_counter=True, ignore_checksum=True)

    for name, attr, addr, size in CANFD_CAMERA_TX_TEMPLATES:
      if addr in cp_cam.seen_addresses and addr not in cp_cam.addresses:
        cp_cam._add_message(name, math.nan)
      raw = cp_cam.dat.get(addr)
      if raw is not None and len(raw) == size:
        setattr(self, attr, cp_cam.vl[name])
        setattr(self, f"{attr}_raw", raw)

  def update(self, can_parsers) -> structs.CarState:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]

    if self.CP.flags & HyundaiFlags.CANFD:
      return self.update_canfd(can_parsers)

    ret = structs.CarState()
    cp_cruise = cp_cam if (self.CP.flags & HyundaiFlags.CAMERA_SCC or self.CP.sccBus == 2) else cp
    self.is_metric = cp.vl["CLU11"]["CF_Clu_SPEED_UNIT"] == 0
    speed_conv = CV.KPH_TO_MS if self.is_metric else CV.MPH_TO_MS

    ret.doorOpen = any([cp.vl["CGW1"]["CF_Gway_DrvDrSw"], cp.vl["CGW1"]["CF_Gway_AstDrSw"],
                        cp.vl["CGW2"]["CF_Gway_RLDrSw"], cp.vl["CGW2"]["CF_Gway_RRDrSw"]])

    ret.seatbeltUnlatched = cp.vl["CGW1"]["CF_Gway_DrvSeatBeltSw"] == 0

    self.parse_wheel_speeds(ret,
      cp.vl["WHL_SPD11"]["WHL_SPD_FL"],
      cp.vl["WHL_SPD11"]["WHL_SPD_FR"],
      cp.vl["WHL_SPD11"]["WHL_SPD_RL"],
      cp.vl["WHL_SPD11"]["WHL_SPD_RR"],
    )
    ret.standstill = cp.vl["WHL_SPD11"]["WHL_SPD_FL"] <= STANDSTILL_THRESHOLD and cp.vl["WHL_SPD11"]["WHL_SPD_RR"] <= STANDSTILL_THRESHOLD

    self.cluster_speed_counter += 1
    if self.cluster_speed_counter > CLUSTER_SAMPLE_RATE:
      self.cluster_speed = cp.vl["CLU15"]["CF_Clu_VehicleSpeed"]
      self.cluster_speed_counter = 0

      if not self.is_metric and self.CP.carFingerprint not in (CAR.KIA_SORENTO,):
        self.cluster_speed = math.floor(self.cluster_speed * CV.KPH_TO_MPH + CV.KPH_TO_MPH)

    ret.vEgoCluster = self.cluster_speed * speed_conv
    clu_speed = cp.vl["CLU11"]["CF_Clu_Vanz"]
    decimal = cp.vl["CLU11"]["CF_Clu_VanzDecimal"]
    if 0. < decimal < 0.5:
      clu_speed += decimal
    if clu_speed > 0:
      ret.vEgoCluster = clu_speed * speed_conv
    ret.exState.vCluRatio = (ret.vEgo / ret.vEgoCluster) if (ret.vEgoCluster > 3. and ret.vEgo > 3.) else 1.0

    ret.steeringAngleDeg = cp.vl["SAS11"]["SAS_Angle"]
    ret.steeringRateDeg = cp.vl["SAS11"]["SAS_Speed"]
    ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_lamp(
      50, cp.vl["CGW1"]["CF_Gway_TurnSigLh"], cp.vl["CGW1"]["CF_Gway_TurnSigRh"])
    ret.steeringTorque = cp.vl["MDPS12"]["CR_Mdps_StrColTq"]
    ret.steeringTorqueEps = cp.vl["MDPS12"]["CR_Mdps_OutTq"]
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > self.params.STEER_THRESHOLD, 5)
    ret.steerFaultTemporary = cp.vl["MDPS12"]["CF_Mdps_ToiUnavail"] != 0 or cp.vl["MDPS12"]["CF_Mdps_ToiFlt"] != 0

    # cruise state
    if self.CP.openpilotLongitudinalControl and self.CP.sccBus == 0:
      ret.cruiseState.available = cp.vl["TCS13"]["ACCEnable"] == 0
      ret.cruiseState.enabled = cp.vl["TCS13"]["ACC_REQ"] == 1
      ret.cruiseState.standstill = False
      ret.cruiseState.nonAdaptive = False
    else:
      ret.cruiseState.available = cp_cruise.vl["SCC11"]["MainMode_ACC"] == 1
      ret.cruiseState.enabled = cp_cruise.vl["SCC12"]["ACCMode"] != 0
      ret.cruiseState.standstill = cp_cruise.vl["SCC11"]["SCCInfoDisplay"] == 4.
      ret.cruiseState.nonAdaptive = cp_cruise.vl["SCC11"]["SCCInfoDisplay"] == 2.
      ret.cruiseState.speed = cp_cruise.vl["SCC11"]["VSetDis"] * speed_conv
      ret.cruiseState.speedCluster = ret.cruiseState.speed
      ret.cruiseState.leadDistanceBars = int(cp_cruise.vl["SCC11"]["TauGapSet"])

    ret.brakePressed = cp.vl["TCS13"]["DriverOverride"] == 2
    ret.brakeHoldActive = cp.vl["TCS15"]["AVH_LAMP"] == 2
    ret.parkingBrake = cp.vl["TCS13"]["PBRAKE_ACT"] == 1
    ret.espDisabled = cp.vl["TCS11"]["TCS_PAS"] == 1
    ret.espActive = cp.vl["TCS11"]["ABS_ACT"] == 1
    ret.accFaulted = cp.vl["TCS13"]["ACCEnable"] != 0

    if self.CP.flags & (HyundaiFlags.HYBRID | HyundaiFlags.EV | HyundaiFlags.FCEV):
      if self.CP.flags & HyundaiFlags.FCEV:
        ret.gasPressed = cp.vl["FCEV_ACCELERATOR"]["ACCELERATOR_PEDAL"] > 0
      elif self.CP.flags & HyundaiFlags.HYBRID:
        ret.gasPressed = cp.vl["E_EMS11"]["CR_Vcu_AccPedDep_Pos"] > 0
      else:
        ret.gasPressed = cp.vl["E_EMS11"]["Accel_Pedal_Pos"] > 0
    else:
      ret.gasPressed = bool(cp.vl["EMS16"]["CF_Ems_AclAct"])

    if self.CP.flags & (HyundaiFlags.HYBRID | HyundaiFlags.EV):
      gear = cp.vl["ELECT_GEAR"]["Elect_Gear_Shifter"]
    elif self.CP.flags & HyundaiFlags.FCEV:
      gear = cp.vl["EMS20"]["HYDROGEN_GEAR_SHIFTER"]
    elif self.CP.flags & HyundaiFlags.CLUSTER_GEARS:
      gear = cp.vl["CLU15"]["CF_Clu_Gear"]
    elif self.CP.flags & HyundaiFlags.TCU_GEARS:
      gear = cp.vl["TCU12"]["CUR_GR"]
    else:
      gear = cp.vl["LVR12"]["CF_Lvr_Gear"]

    ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(gear))

    if not self.CP.openpilotLongitudinalControl or self.CP.flags & HyundaiFlags.CAMERA_SCC or self.CP.sccBus == 2:
      aeb_src = "FCA11" if self.CP.flags & HyundaiFlags.USE_FCA.value else "SCC12"
      aeb_sig = "FCA_CmdAct" if self.CP.flags & HyundaiFlags.USE_FCA.value else "AEB_CmdAct"
      aeb_warning = cp_cruise.vl[aeb_src]["CF_VSM_Warn"] != 0
      scc_warning = cp_cruise.vl["SCC12"]["TakeOverReq"] == 1
      aeb_braking = cp_cruise.vl[aeb_src]["CF_VSM_DecCmdAct"] != 0 or cp_cruise.vl[aeb_src][aeb_sig] != 0
      ret.stockFcw = (aeb_warning or scc_warning) and not aeb_braking
      ret.stockAeb = aeb_warning and aeb_braking

    if self.CP.flags & HyundaiFlags.HAS_BSM:
      ret.leftBlindspot = cp.vl["LCA11"]["CF_Lca_IndLeft"] != 0
      ret.rightBlindspot = cp.vl["LCA11"]["CF_Lca_IndRight"] != 0

    self.lkas11 = copy.copy(cp_cam.vl["LKAS11"])
    self.clu11 = copy.copy(cp.vl["CLU11"])
    self.steer_state = cp.vl["MDPS12"]["CF_Mdps_ToiActive"]
    prev_cruise_buttons = self.cruise_buttons[-1]
    prev_main_buttons = self.main_buttons[-1]
    prev_lda_button = self.lda_button
    self.cruise_buttons.extend(cp.vl_all["CLU11"]["CF_Clu_CruiseSwState"])
    self.main_buttons.extend(cp.vl_all["CLU11"]["CF_Clu_CruiseSwMain"])
    if self.CP.flags & HyundaiFlags.HAS_LDA_BUTTON:
      self.lda_button = cp.vl["BCM_PO_11"]["LDA_BTN"]

    ret.buttonEvents = [*create_button_events(self.cruise_buttons[-1], prev_cruise_buttons, BUTTONS_DICT),
                        *create_button_events(self.main_buttons[-1], prev_main_buttons, {1: ButtonType.mainCruise}),
                        *create_button_events(self.lda_button, prev_lda_button, {1: ButtonType.lkas}),
                        *create_button_events(int(self.ev4_left_stalk), int(prev_left_stalk), {1: ButtonType.leftBlinker}),
                        *create_button_events(int(self.ev4_right_stalk), int(prev_right_stalk), {1: ButtonType.rightBlinker})]

    if ret.vEgo < (self.CP.minSteerSpeed + 2.) and self.CP.minSteerSpeed > 10.:
      self.low_speed_alert = True
    if ret.vEgo > (self.CP.minSteerSpeed + 4.):
      self.low_speed_alert = False
    ret.lowSpeedAlert = self.low_speed_alert

    ret.blockPcmEnable = False
    self.mdps12 = copy.copy(cp.vl["MDPS12"])
    self.scc11 = copy.copy(cp_cruise.vl["SCC11"]) if (not self.CP.openpilotLongitudinalControl or self.CP.sccBus == 2 or self.CP.flags & HyundaiFlags.CAMERA_SCC) else None
    self.scc12 = copy.copy(cp_cruise.vl["SCC12"]) if self.scc11 is not None else None
    self.scc13 = copy.copy(cp_cruise.vl["SCC13"]) if self.CP.exFlags & HyundaiExFlags.SCC13 else None
    self.scc14 = copy.copy(cp_cruise.vl["SCC14"]) if self.CP.exFlags & HyundaiExFlags.SCC14 else None

    if not ret.standstill and cp.vl["MDPS12"]["CF_Mdps_ToiUnavail"] != 0:
      self.mdps_error_cnt += 1
    else:
      self.mdps_error_cnt = 0
    ret.steerFaultTemporary = self.mdps_error_cnt > 50 or cp.vl["MDPS12"]["CF_Mdps_ToiFlt"] != 0
    ret.exState.brakeLights = bool(cp.vl["TCS13"]["BrakeLight"] or ret.brakePressed)

    if self.scc12 is not None and "aReqValue" in self.scc12:
      ret.exState.aReqValue = float(self.scc12["aReqValue"])

    if self.CP.exFlags & HyundaiExFlags.TPMS:
      tpms = ret.exState.tpms
      tpms.enabled = True
      tpms_unit = cp.vl["TPMS11"]["UNIT"] * 0.725 if int(cp.vl["TPMS11"]["UNIT"]) > 0 else 1.
      tpms.fl = float(tpms_unit * cp.vl["TPMS11"]["PRESSURE_FL"])
      tpms.fr = float(tpms_unit * cp.vl["TPMS11"]["PRESSURE_FR"])
      tpms.rl = float(tpms_unit * cp.vl["TPMS11"]["PRESSURE_RL"])
      tpms.rr = float(tpms_unit * cp.vl["TPMS11"]["PRESSURE_RR"])

    if self.CP.exFlags & HyundaiExFlags.AUTOHOLD:
      ret.exState.autoHold = int(cp.vl["ESP11"]["AVH_STAT"])

    if self.CP.exFlags & HyundaiExFlags.NAVI:
      ret.exState.navSpeedLimit = int(cp.vl["Navi_HU"]["SpeedLim_Nav_Clu"])

    if self.CP.openpilotLongitudinalControl and CruiseStateManager.instance().cruise_state_control:
      available = int(ret.cruiseState.available) if self.CP.sccBus == 2 else -1
      CruiseStateManager.instance().update(ret, self.main_buttons, self.cruise_buttons, BUTTONS_DICT, available)

    return ret

  def update_canfd(self, can_parsers) -> structs.CarState:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]
    self._discover_canfd_messages(cp, cp_cam)

    ret = structs.CarState()

    self.is_metric = cp.vl["CRUISE_BUTTONS_ALT"]["DISTANCE_UNIT"] != 1
    speed_factor = CV.KPH_TO_MS if self.is_metric else CV.MPH_TO_MS

    if self.CP.flags & (HyundaiFlags.EV | HyundaiFlags.HYBRID):
      ret.gasPressed = cp.vl[self.accelerator_msg_canfd]["ACCELERATOR_PEDAL"] > 1e-5
    else:
      ret.gasPressed = bool(cp.vl[self.accelerator_msg_canfd]["ACCELERATOR_PEDAL_PRESSED"])

    ret.brakePressed = cp.vl["TCS"]["DriverBraking"] == 1
    ret.parkingBrake = int(cp.vl["TCS"]["ESC_PrkBrkActvSta"]) == 1

    # DOORS_SEATBELTS (0x411) is absent on Kia EV4; only parse when received
    if 0x411 in cp.dat:
      ret.doorOpen = cp.vl["DOORS_SEATBELTS"]["DRIVER_DOOR"] == 1
      ret.seatbeltUnlatched = cp.vl["DOORS_SEATBELTS"]["DRIVER_SEATBELT"] == 0

    gear = cp.vl[self.gear_msg_canfd]["GEAR"]
    ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(gear))

    self.parse_wheel_speeds(ret,
      cp.vl["WHEEL_SPEEDS"]["WHL_SpdFLVal"],
      cp.vl["WHEEL_SPEEDS"]["WHL_SpdFRVal"],
      cp.vl["WHEEL_SPEEDS"]["WHL_SpdRLVal"],
      cp.vl["WHEEL_SPEEDS"]["WHL_SpdRRVal"],
    )
    ret.standstill = (cp.vl["WHEEL_SPEEDS"]["WHL_SpdFLVal"] <= STANDSTILL_THRESHOLD and
                      cp.vl["WHEEL_SPEEDS"]["WHL_SpdFRVal"] <= STANDSTILL_THRESHOLD and
                      cp.vl["WHEEL_SPEEDS"]["WHL_SpdRLVal"] <= STANDSTILL_THRESHOLD and
                      cp.vl["WHEEL_SPEEDS"]["WHL_SpdRRVal"] <= STANDSTILL_THRESHOLD)

    clu_speed = cp.vl["CRUISE_BUTTONS_ALT"]["CLU_SPEED"]
    if clu_speed > 0 or ret.standstill:
      ret.vEgoCluster = clu_speed * CV.KPH_TO_MS

    steer_sensors_ts = max(cp.ts_nanos.get("STEERING_SENSORS", {}).values(), default=0)
    steer_angle_raw = float(cp.vl["STEERING_SENSORS"]["STEERING_ANGLE"])
    if steer_sensors_ts > self.canfd_steer_rate_stamp:
      if self.canfd_steer_rate_angle is not None and 0 < (steer_sensors_ts - self.canfd_steer_rate_stamp) <= 150_000_000:
        delta = steer_angle_raw - self.canfd_steer_rate_angle
        if abs(delta) > 1e-3:
          self.canfd_steer_rate_sign = math.copysign(1.0, delta)
      else:
        self.canfd_steer_rate_sign = 0.0
      self.canfd_steer_rate_angle = steer_angle_raw
      self.canfd_steer_rate_stamp = steer_sensors_ts
    ret.steeringRateDeg = float(cp.vl["STEERING_SENSORS"]["STEERING_RATE"]) * self.canfd_steer_rate_sign
    if self.CP.flags & HyundaiFlags.ANGLE_CONTROL:
      ret.steeringAngleDeg = cp.vl["MDPS"]["MDPS_EstStrAnglVal"]
    else:
      ret.steeringAngleDeg = cp.vl["STEERING_SENSORS"]["STEERING_ANGLE"]
    ret.steeringTorque = cp.vl["MDPS"]["MDPS_StrTqSnsrVal"]
    ret.steeringTorqueEps = cp.vl["MDPS"]["MDPS_OutTqVal"]
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > self.params.STEER_THRESHOLD, 5)
    ret.steerFaultTemporary = (cp.vl["MDPS"]["MDPS_LkaFailSta"] != 0 or
                               (bool(self.CP.flags & HyundaiFlags.ANGLE_CONTROL) and cp.vl["MDPS"]["MDPS_ADAS_AciFltSig_Lv2"] != 0))

    if 0xEA in cp.dat and len(cp.dat[0xEA]) == 24:
      self.mdps = cp.vl["MDPS"]
      self.mdps_raw = cp.dat[0xEA]
    if 0x175 in cp.dat and len(cp.dat[0x175]) == 24:
      self.tcs = cp.vl["TCS"]
      self.tcs_raw = cp.dat[0x175]

    # Blinkers: 0x413 (BLINKERS) on legacy CAN-FD, 0x3E3 (BLINKERS_ALT) on Kia EV4
    prev_left_stalk = self.ev4_left_stalk
    prev_right_stalk = self.ev4_right_stalk
    now_blink = time.monotonic()
    if 0x413 in cp.dat:
      blink_vl = cp.vl["BLINKERS"]
      if self.CP.carFingerprint == CAR.HYUNDAI_KONA_EV_2ND_GEN:
        left_lamp, right_lamp = blink_vl["LEFT_LAMP_ALT"], blink_vl["RIGHT_LAMP_ALT"]
      else:
        left_lamp = blink_vl["LEFT_LAMP"] or blink_vl["LEFT_LAMP_ALT"]
        right_lamp = blink_vl["RIGHT_LAMP"] or blink_vl["RIGHT_LAMP_ALT"]
      ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_lamp(50, bool(left_lamp), bool(right_lamp))
      self.ev4_stalk_valid = True
      self.ev4_left_stalk = bool(blink_vl.get("LEFT_STALK", 0))
      self.ev4_right_stalk = bool(blink_vl.get("RIGHT_STALK", 0))
      self.ev4_left_lamp = bool(left_lamp)
      self.ev4_right_lamp = bool(right_lamp)
    elif 0x3E3 in cp.dat:
      blink_vl = cp.vl["BLINKERS_ALT"]
      left_lamp = bool(blink_vl["LEFT_LAMP"] or blink_vl["LEFT_LAMP_ALT"])
      right_lamp = bool(blink_vl["RIGHT_LAMP"] or blink_vl["RIGHT_LAMP_ALT"])
      ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_lamp(50, left_lamp, right_lamp)
      # Kia EV4 0x3E3 separates physical stalk (LEFT_BLINKER byte 9 bit 2, RIGHT_BLINKER byte 9 bit 4)
      # from exterior lamp state (byte 11), preserving driver priority during SPAS2 auto-blinker kick.
      self.ev4_stalk_valid = True
      self.ev4_left_stalk = bool(blink_vl["LEFT_BLINKER"])
      self.ev4_right_stalk = bool(blink_vl["RIGHT_BLINKER"])
      self.ev4_left_lamp = left_lamp
      self.ev4_right_lamp = right_lamp
    else:
      self.ev4_stalk_valid = False
      self.ev4_left_stalk = False
      self.ev4_right_stalk = False
      self.ev4_left_lamp = False
      self.ev4_right_lamp = False

    self._update_ev4_driver_blinker_state(ret.leftBlinker, ret.rightBlinker, now_blink)

    # Blindspot monitoring (pick freshest 0x1BA across CAM and ECAN so relay opening never latches a stale bus)
    if self.CP.flags & HyundaiFlags.HAS_BSM:
      bsm_candidates = [p for p in (cp_cam, cp) if 0x1BA in p.dat]
      if bsm_candidates:
        bsm_parser = max(bsm_candidates, key=lambda p: p.ts_nanos["ADAS_CMD_50_50ms"]["BCW_LtIndSta"])
        bsm = bsm_parser.vl["ADAS_CMD_50_50ms"]
        ret.leftBlindspot = bool(bsm["BCW_LtIndSta"])
        ret.rightBlindspot = bool(bsm["BCW_RtIndSta"])
    if self.adrv_0x1ea is not None:
      if 0 < self.adrv_0x1ea.get("LF_DETECT_DISTANCE", 0) < 7.0 or 0 < self.adrv_0x1ea.get("LR_DETECT_DISTANCE", 0) < 7.0:
        ret.leftBlindspot = True
      if 0 < self.adrv_0x1ea.get("RF_DETECT_DISTANCE", 0) < 7.0 or 0 < self.adrv_0x1ea.get("RR_DETECT_DISTANCE", 0) < 7.0:
        ret.rightBlindspot = True

    # AutoHold & BrakeHold (ESP_STATUS 0x60)
    if 0x60 in cp.dat:
      avh_sta = int(cp.vl["ESP_STATUS"]["AVH_Sta"])
      avh_lamp = int(cp.vl["ESP_STATUS"]["AVH_LAMP"])
      self.canfd_avh_hold_latched, self.canfd_avh_release_grace = update_canfd_auto_hold_interlock_state(
        avh_sta, avh_lamp, self.canfd_avh_hold_latched, self.canfd_avh_release_grace
      )
      self.canfd_scc_hold = (avh_sta == 1 and not self.canfd_avh_hold_latched)
      ret.brakeHoldActive = self.canfd_avh_hold_latched
      if self.CP.exFlags & HyundaiExFlags.AUTOHOLD:
        ret.exState.autoHold = 1 if self.canfd_avh_hold_latched else 0

    if self.CP.flags & HyundaiFlags.CANFD_CAMERA_SCC and self.scc_control is not None:
      self.MainMode_ACC = self.scc_control["MainMode_ACC"] == 1
      self.ACCMode = int(self.scc_control["ACCMode"])

    if self.CP.flags & HyundaiFlags.EV and 0x2E0 in cp.dat:
      ret.cruiseState.nonAdaptive = cp.vl["MANUAL_SPEED_LIMIT_ASSIST"]["MSLA_ENABLED"] == 1

    # Physical buttons: 0x10B (CRUISE_BUTTONS_ALT2 on Kia EV4) or 0x1AA / 0x1CF
    prev_cruise_buttons = self.cruise_buttons[-1]
    prev_main_buttons = self.main_buttons[-1]
    prev_lda_button = self.lda_button

    alt2_dat = cp.dat.get(0x10B)
    if alt2_dat is not None and len(alt2_dat) == 16 and (
      int.from_bytes(alt2_dat[:2], "little") == hkg_can_fd_checksum(0x10B, None, bytearray(alt2_dat))
    ):
      self.cruise_buttons_alt2 = copy.copy(cp.vl["CRUISE_BUTTONS_ALT2"])
      raw_btn = int(self.cruise_buttons_alt2["CRUISE_BUTTONS"])
      self.main_buttons.append(1 if raw_btn == 8 else 0)
      self.lda_button = int(self.cruise_buttons_alt2["LFA_BTN"])
      self.cruise_buttons.append(raw_btn if raw_btn < 5 else Buttons.NONE)
      self.buttons_counter = cp.vl["CRUISE_BUTTONS_ALT"]["COUNTER"]
    else:
      self.cruise_buttons.extend(cp.vl_all[self.cruise_btns_msg_canfd]["CRUISE_BUTTONS"])
      adaptive_main = cp.vl_all[self.cruise_btns_msg_canfd]["ADAPTIVE_CRUISE_MAIN_BTN"]
      normal_main = cp.vl_all[self.cruise_btns_msg_canfd]["NORMAL_CRUISE_MAIN_BTN"]
      if adaptive_main and len(adaptive_main) == len(normal_main):
        self.main_buttons.extend(int(a or n) for a, n in zip(adaptive_main, normal_main, strict=True))
      else:
        self.main_buttons.extend(adaptive_main)
      self.lda_button = int(cp.vl[self.cruise_btns_msg_canfd]["LDA_BTN"])
      self.buttons_counter = cp.vl[self.cruise_btns_msg_canfd]["COUNTER"]

    main_released = (self.main_buttons[-1] != prev_main_buttons and not self.main_buttons[-1])
    if self.cruise_buttons[-1] in (Buttons.RES_ACCEL, Buttons.SET_DECEL) and self.CP.openpilotLongitudinalControl:
      self.main_enabled = True
    if main_released and self.CP.openpilotLongitudinalControl:
      self.main_enabled = not self.main_enabled

    # Cruise state
    ret.accFaulted = cp.vl["TCS"]["ACCEnable"] != 0
    if self.CP.openpilotLongitudinalControl:
      ret.cruiseState.available = bool(self.main_enabled and not ret.accFaulted)
      ret.cruiseState.enabled = cp.vl["TCS"]["ACC_REQ"] == 1
      ret.cruiseState.standstill = False
    else:
      cp_cruise_info = cp_cam if self.CP.flags & HyundaiFlags.CANFD_CAMERA_SCC else cp
      ret.cruiseState.available = cp.vl["TCS"]["ACCEnable"] == 0
      ret.cruiseState.enabled = cp_cruise_info.vl["SCC_CONTROL"]["ACCMode"] in (1, 2)
      if cp_cruise_info.vl["SCC_CONTROL"]["MainMode_ACC"] == 1:
        ret.cruiseState.available = True
        if 1 <= cp_cruise_info.vl["SCC_CONTROL"]["DISTANCE_SETTING"] <= 4:
          ret.cruiseState.leadDistanceBars = int(cp_cruise_info.vl["SCC_CONTROL"]["DISTANCE_SETTING"])
      ret.cruiseState.standstill = cp_cruise_info.vl["SCC_CONTROL"]["InfoDisplay"] >= 4
      ret.cruiseState.speed = cp_cruise_info.vl["SCC_CONTROL"]["VSetDis"] * speed_factor
      self.cruise_info = copy.copy(cp_cruise_info.vl["SCC_CONTROL"])
      self.cruise_info_raw = cp_cruise_info.dat.get(0x1A0)

    if self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG and not (self.CP.flags & HyundaiFlags.CANFD_CAMERA_SCC):
      self.lfa_block_msg = copy.copy(cp_cam.vl["CAM_0x362"] if self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG_ALT
                                     else cp_cam.vl["CAM_0x2a4"])

    ret.buttonEvents = [*create_button_events(self.cruise_buttons[-1], prev_cruise_buttons, BUTTONS_DICT),
                        *create_button_events(self.main_buttons[-1], prev_main_buttons, {1: ButtonType.mainCruise}),
                        *create_button_events(self.lda_button, prev_lda_button, {1: ButtonType.lkas}),
                        *create_button_events(int(self.ev4_left_stalk), int(prev_left_stalk), {1: ButtonType.leftBlinker}),
                        *create_button_events(int(self.ev4_right_stalk), int(prev_right_stalk), {1: ButtonType.rightBlinker})]

    ret.blockPcmEnable = False
    ret.exState.vCluRatio = (ret.vEgo / ret.vEgoCluster) if (ret.vEgoCluster > 3. and ret.vEgo > 3.) else 1.0
    ret.exState.brakeLights = bool(ret.brakePressed or int(cp.vl["TCS"]["BrakeLight"]) == 1 or ret.aEgo < -0.5)
    self.canfd_buttons = copy.copy(cp.vl[self.cruise_btns_msg_canfd])
    btn_addr = 0x1AA if (self.CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS) else 0x1CF
    self.canfd_buttons_raw = cp.dat.get(btn_addr)

    lfa_pressed = (self.lfa_btn != self.lda_button and bool(self.lda_button))
    if lfa_pressed:
      self.lfa_enabled = not self.lfa_enabled
    self.lfa_btn = self.lda_button

    if (self.CP.exFlags & HyundaiExFlags.TPMS) and 0x3A0 in cp.dat:
      tpms = ret.exState.tpms
      tpms.enabled = True
      tpms_unit = cp.vl["TPMS"]["UNIT"] * 0.725 if int(cp.vl["TPMS"]["UNIT"]) > 0 else 1.
      tpms.fl = float(tpms_unit * cp.vl["TPMS"]["PRESSURE_FL"])
      tpms.fr = float(tpms_unit * cp.vl["TPMS"]["PRESSURE_FR"])
      tpms.rl = float(tpms_unit * cp.vl["TPMS"]["PRESSURE_RL"])
      tpms.rr = float(tpms_unit * cp.vl["TPMS"]["PRESSURE_RR"])

    if 0x364 in cp.dat:
      spd = int(cp.vl["CANFD_HDA_INFO_364"]["SPEED_LIMIT"])
      if not self.is_metric and 0 < spd < 255:
        spd = int(round(spd * CV.MPH_TO_KPH))
      ret.exState.navSpeedLimit = spd if 0 < spd < 255 else 0

    paddle_button = 0
    if 0x1CF in cp.dat and len(cp.dat[0x1CF]) >= 4:
      b3 = cp.dat[0x1CF][3]
      paddle_button = 1 if ((b3 >> 3) & 1) else (2 if ((b3 >> 1) & 1) else 0)
    elif 0x45 in cp.dat and len(cp.dat[0x45]) >= 8:
      b7 = cp.dat[0x45][7]
      paddle_button = 1 if ((b7 >> 2) & 1) else (2 if ((b7 >> 1) & 1) else 0)
    self.paddle_button = paddle_button
    self.paddle_hold_frames = 30 if paddle_button > 0 else max(0, self.paddle_hold_frames - 1)

    lane_raw = cp_cam.dat.get(0x362)
    if lane_raw is None or len(lane_raw) < 7:
      lane_raw = cp_cam.dat.get(0x2A4)
    if lane_raw is not None and len(lane_raw) >= 7:
      left_type = lane_raw[5] & 0x0F
      right_type = (lane_raw[5] >> 4) & 0x0F
      left_color = lane_raw[6] & 0x0F
      right_color = (lane_raw[6] >> 4) & 0x0F
      self.left_lane_dashed = bool(left_color > 0 and left_type in (0, 5))
      self.right_lane_dashed = bool(right_color > 0 and right_type in (0, 5))
    elif self.ccnc_0x161 is not None:
      # Kia EV4 CAN-FD: 0x362 is on Bus 1, so fall back to CCNC_0x161 (Bus 2) where 2/6 = dashed
      self.left_lane_dashed = int(self.ccnc_0x161.get("LANELINE_LEFT", 0)) in (2, 6)
      self.right_lane_dashed = int(self.ccnc_0x161.get("LANELINE_RIGHT", 0)) in (2, 6)
    else:
      self.left_lane_dashed = False
      self.right_lane_dashed = False

    if self.CP.openpilotLongitudinalControl and CruiseStateManager.instance().cruise_state_control:
      CruiseStateManager.instance().update(ret, self.main_buttons, self.cruise_buttons, BUTTONS_DICT, -1,
                                           lfa_toggle=lfa_pressed, separate_lfa_button=True)
      self.lfa_enabled = bool(ret.cruiseState.available)
    elif not ret.cruiseState.enabled and self.lfa_enabled:
      ret.cruiseState.available = True

    self._update_spas_monitor(cp, now_blink)
    self.publish_ev4_blinker_driver_shm(now_blink)
    self._update_ev4_battery(cp)
    self._update_ev4_adas_navi(cp, cp_cam, ret, cp_alt=can_parsers.get(Bus.alt))
    return ret

  def _update_ev4_driver_blinker_state(self, left_blinker: bool, right_blinker: bool, now: float) -> None:
    if left_blinker and right_blinker:
      self.ev4_driver_blinker_dir = "hazard"
      self._ev4_driver_blinker_until = now + 0.6
      return
    if self.ev4_stalk_valid:
      if self.ev4_left_stalk and not self.ev4_right_stalk:
        self.ev4_driver_blinker_dir = "left"
        self._ev4_driver_blinker_until = now + 1.0
      elif self.ev4_right_stalk and not self.ev4_left_stalk:
        self.ev4_driver_blinker_dir = "right"
        self._ev4_driver_blinker_until = now + 1.0
      elif self.ev4_driver_blinker_dir == "left" and left_blinker:
        self._ev4_driver_blinker_until = now + 0.5
      elif self.ev4_driver_blinker_dir == "right" and right_blinker:
        self._ev4_driver_blinker_until = now + 0.5
      elif now >= self._ev4_driver_blinker_until:
        self.ev4_driver_blinker_dir = "none"
    else:
      self.ev4_driver_blinker_dir = "none"
      self._ev4_driver_blinker_until = 0.0

  def _update_spas_monitor(self, cp: CANParser, now: float) -> None:
    if self.spas_monitor is None:
      return
    if not self._spas_registered:
      self._register_raw_tap(cp, (0x165, 0x16A), "EV4_SPAS", burst=True)
      self._spas_registered = True
    pt_dat = getattr(cp, "dat", None)
    pt_states = getattr(cp, "message_states", None)
    if not isinstance(pt_dat, dict):
      return
    bus = self.spas_monitor.bus
    for addr in (0x165, 0x16A):
      st = pt_states.get(addr) if isinstance(pt_states, dict) else None
      burst = getattr(st, "raw_burst", None) if st is not None else None
      if burst:
        last_ts = None
        while burst:
          ts_b, raw_b = burst.popleft()
          self.spas_monitor.observe(addr, bus, raw_b, now)
          last_ts = ts_b
        if last_ts is not None:
          self._spas_ts[addr] = last_ts
        continue
      raw = pt_dat.get(addr)
      if raw is None:
        continue
      ts = st.timestamps[-1] if (st is not None and getattr(st, "timestamps", None)) else None
      if ts is not None and ts == self._spas_ts.get(addr):
        continue
      if ts is not None:
        self._spas_ts[addr] = ts
      self.spas_monitor.observe(addr, bus, raw, now)

  def publish_ev4_blinker_driver_shm(self, now: float | None = None, *, force: bool = False) -> None:
    if self.spas_monitor is None and not self.ev4_stalk_valid:
      return
    t = time.monotonic() if now is None else float(now)
    spas_ready = bool(self.spas_monitor is not None and self.spas_monitor.stock_ready(t))
    kick_holding = t < self.ev4_kick_hold_until
    sig = (
      self.ev4_stalk_valid,
      self.ev4_left_stalk,
      self.ev4_right_stalk,
      self.ev4_driver_blinker_dir,
      self.ev4_left_lamp,
      self.ev4_right_lamp,
      spas_ready,
      self.ev4_kick_dir,
      kick_holding,
    )
    if not force and sig == self._ev4_blinker_shm_sig and (t - self._ev4_blinker_shm_mono) < 0.20:
      return
    self._ev4_blinker_shm_sig = sig
    self._ev4_blinker_shm_mono = t
    spas.write_ev4_blinker_driver_shm({
      "mono": round(t, 3),
      "wall": round(time.time(), 3),
      "stalk_valid": self.ev4_stalk_valid,
      "left_stalk": self.ev4_left_stalk,
      "right_stalk": self.ev4_right_stalk,
      "driver_dir": self.ev4_driver_blinker_dir,
      "left_lamp": self.ev4_left_lamp,
      "right_lamp": self.ev4_right_lamp,
      "spas_ready": spas_ready,
      "kick_dir": self.ev4_kick_dir,
      "kick_hold_until": round(self.ev4_kick_hold_until, 3),
    })

  def _update_ev4_battery(self, cp: CANParser) -> None:
    if self._ev4_batt is None or not EV4_BATT_CAN_ADDRS:
      return
    msg_states = getattr(cp, "message_states", None)
    if not self._ev4_batt_registered and isinstance(msg_states, dict) and hasattr(cp, "vl") and hasattr(cp, "vl_all") and hasattr(cp, "ts_nanos"):
      for addr in EV4_BATT_CAN_ADDRS:
        if addr not in msg_states:
          msg_states[addr] = MessageState(
            address=addr,
            name=f"EV4_BATT_{addr:03X}",
            size=64,
            signals=[],
            ignore_alive=True,
            ignore_checksum=True,
            ignore_counter=True,
            frequency=0.1,
            timeout_threshold=1e12,
          )
          dict.__setitem__(cp.vl, addr, {})
          cp.vl_all[addr] = {}
          cp.ts_nanos[addr] = {}
      self._ev4_batt_registered = True

    dat_map = getattr(cp, "dat", None)
    if not isinstance(dat_map, dict):
      return
    for addr in EV4_BATT_CAN_ADDRS:
      raw = dat_map.get(addr)
      if raw is None:
        continue
      st = msg_states.get(addr) if isinstance(msg_states, dict) else None
      ts = st.timestamps[-1] if (st is not None and getattr(st, "timestamps", None)) else None
      if ts is not None and ts == self._ev4_batt_ts.get(addr):
        continue
      if ts is not None:
        self._ev4_batt_ts[addr] = ts
      self._ev4_batt.feed_frame(0, addr, raw)
    self._ev4_batt.maybe_write_shm(min_interval=0.5)

  def _register_raw_tap(self, parser: CANParser, addrs: tuple[int, ...], prefix: str, *, burst: bool = False) -> None:
    msg_states = getattr(parser, "message_states", None)
    if not (isinstance(msg_states, dict) and hasattr(parser, "vl") and hasattr(parser, "vl_all") and hasattr(parser, "ts_nanos")):
      return
    state_cls = _RawBurstMessageState if burst else MessageState
    for addr in addrs:
      if addr not in msg_states:
        msg_states[addr] = state_cls(
          address=addr,
          name=f"{prefix}_{addr:03X}",
          size=64,
          signals=[],
          ignore_alive=True,
          ignore_checksum=True,
          ignore_counter=True,
          frequency=0.1,
          timeout_threshold=1e12,
        )
        dict.__setitem__(parser.vl, addr, {})
        parser.vl_all[addr] = {}
        parser.ts_nanos[addr] = {}

  def _update_ev4_adas_navi(self, cp: CANParser, cp_cam: CANParser, ret: structs.CarState,
                            cp_alt: CANParser | None = None) -> None:
    mgr = self._ev4_adas_navi
    if mgr is None:
      return
    if not self._ev4_adas_navi_registered:
      if EV4_NAVI_BUS0_ADDRS:
        self._register_raw_tap(cp, EV4_NAVI_BUS0_ADDRS, "EV4_NAVI", burst=True)
      if EV4_EXTRA_BUS0_ADDRS:
        self._register_raw_tap(cp, EV4_EXTRA_BUS0_ADDRS, "EV4_EXTRA", burst=False)
      self._register_raw_tap(cp_cam, (0x1E5,), "EV4_FBSD", burst=False)
      self._ev4_adas_navi_registered = True
    if cp_alt is not None and not self._ev4_adas_navi_alt_registered and EV4_NAVI_BUS1_ADDRS:
      self._register_raw_tap(cp_alt, EV4_NAVI_BUS1_ADDRS, "EV4_NAVI_ALT", burst=False)
      self._ev4_adas_navi_alt_registered = True

    # 1) Front-corner BSD (0x1E5) + 4-corner radar & byte-15 lane pos (0x1EA) + CCNC lane/TSR (0x161 + 0x162)
    cam_dat = getattr(cp_cam, "dat", None)
    cam_states = getattr(cp_cam, "message_states", None)
    if isinstance(cam_dat, dict):
      raw_1e5 = cam_dat.get(0x1E5)
      if raw_1e5 is not None:
        st = cam_states.get(0x1E5) if isinstance(cam_states, dict) else None
        ts = st.timestamps[-1] if (st is not None and getattr(st, "timestamps", None)) else None
        if ts is None or ts != self._ev4_adas_navi_ts.get((2, 0x1E5)):
          if ts is not None:
            self._ev4_adas_navi_ts[(2, 0x1E5)] = ts
          mgr.feed_frame(2, 0x1E5, raw_1e5)

      raw_1ea = cam_dat.get(0x1EA)
      if raw_1ea is not None and len(raw_1ea) == 32:
        st_1ea = cam_states.get(0x1EA) if isinstance(cam_states, dict) else None
        ts_1ea = st_1ea.timestamps[-1] if (st_1ea is not None and getattr(st_1ea, "timestamps", None)) else None
        if ts_1ea is None or ts_1ea != self._ev4_adas_navi_ts.get((2, 0x1EA)):
          if ts_1ea is not None:
            self._ev4_adas_navi_ts[(2, 0x1EA)] = ts_1ea
          mgr.lane_cam.update_1ea_lane_pos(raw_1ea[15])
          mgr._dirty = True

    fl_bsd, fr_bsd = mgr.rear_radar.front_bsd_active
    if fl_bsd:
      ret.leftBlindspot = True
    if fr_bsd:
      ret.rightBlindspot = True

    lr_1ea = self.adrv_0x1ea.get("LR_DETECT_DISTANCE") if self.adrv_0x1ea is not None else None
    rr_1ea = self.adrv_0x1ea.get("RR_DETECT_DISTANCE") if self.adrv_0x1ea is not None else None
    lf_det = self.adrv_0x1ea.get("LF_DETECT") if self.adrv_0x1ea is not None else None
    lf_dist = self.adrv_0x1ea.get("LF_DETECT_DISTANCE") if self.adrv_0x1ea is not None else None
    lf_lat = self.adrv_0x1ea.get("LF_DETECT_LATERAL") if self.adrv_0x1ea is not None else None
    rf_det = self.adrv_0x1ea.get("RF_DETECT") if self.adrv_0x1ea is not None else None
    rf_dist = self.adrv_0x1ea.get("RF_DETECT_DISTANCE") if self.adrv_0x1ea is not None else None
    rf_lat = self.adrv_0x1ea.get("RF_DETECT_LATERAL") if self.adrv_0x1ea is not None else None
    lr_162 = self.ccnc_0x162.get("LEAD_LEFT_REAR_DISTANCE") if self.ccnc_0x162 is not None else None
    rr_162 = self.ccnc_0x162.get("LEAD_RIGHT_REAR_DISTANCE") if self.ccnc_0x162 is not None else None
    if lr_1ea is not None or lr_162 is not None or lf_det is not None:
      mgr.rear_radar.update_from_decoded(
        lr_1ea=lr_1ea,
        rr_1ea=rr_1ea,
        lr_162=lr_162,
        rr_162=rr_162,
        lf_detect=int(lf_det) if lf_det is not None else None,
        lf_dist_m=float(lf_dist) if lf_dist is not None else None,
        lf_lat_m=float(lf_lat) if lf_lat is not None else None,
        rf_detect=int(rf_det) if rf_det is not None else None,
        rf_dist_m=float(rf_dist) if rf_dist is not None else None,
        rf_lat_m=float(rf_lat) if rf_lat is not None else None,
      )
      mgr._dirty = True

    if self.ccnc_0x161 is not None:
      mgr.lane_cam.update_161_decoded(
        left_raw=int(self.ccnc_0x161.get("LANELINE_LEFT", 0)),
        right_raw=int(self.ccnc_0x161.get("LANELINE_RIGHT", 0)),
        centerline=int(self.ccnc_0x161.get("CENTERLINE", 0)),
        hba_icon=int(self.ccnc_0x161.get("HBA_ICON", 0)),
      )
      mgr._dirty = True

    if self.ccnc_0x162 is not None:
      mgr.tsr.update_162_decoded(
        speed_limit=int(self.ccnc_0x162.get("SPEEDLIMIT", 0)),
        flash=int(self.ccnc_0x162.get("SPEEDLIMIT_FLASH", 0)),
        signs=int(self.ccnc_0x162.get("SIGNS", 0)),
        weather=int(self.ccnc_0x162.get("SPEEDLIMIT_WEATHER", 0)),
        fault_das=int(self.ccnc_0x162.get("FAULT_DAS", 0)),
      )
      mgr._dirty = True

    mgr.update_vehicle_state(
      v_ego_ms=float(getattr(ret, "vEgo", 0.0)),
      left_blinker=bool(getattr(ret, "leftBlinker", False)),
      right_blinker=bool(getattr(ret, "rightBlinker", False)),
      left_bsd_oem=bool(ret.leftBlindspot),
      right_bsd_oem=bool(ret.rightBlindspot),
      steer_deg=float(getattr(ret, "steeringAngleDeg", 0.0)),
      gear_str=str(getattr(ret, "gearShifter", "")),
    )

    if ntune_common_enabled("ev4FarBsdBlock"):
      import time as _time
      now_m = _time.monotonic()
      if mgr.rear_radar.left.is_far_approach_active(now_m):
        ret.leftBlindspot = True
      if mgr.rear_radar.right.is_far_approach_active(now_m):
        ret.rightBlindspot = True

    # 2) Bus 0 ADASIS (burst-ordered so 0x364/0x363/0x099 precede 0x09A at equal ts) + 0x2A3 TBT + 0x206 GPS
    pt_dat = getattr(cp, "dat", None)
    pt_states = getattr(cp, "message_states", None)
    if isinstance(pt_dat, dict):
      import time as _time_navi
      navi_frames: list[tuple[int, int, int, bytes]] = []
      for addr in EV4_NAVI_BUS0_ADDRS:
        prio = 0 if addr in (0x364, 0x363, 0x099) else 1
        st = pt_states.get(addr) if isinstance(pt_states, dict) else None
        burst = getattr(st, "raw_burst", None) if st is not None else None
        if burst:
          last_ts = None
          while burst:
            ts_b, raw_b = burst.popleft()
            navi_frames.append((ts_b, prio, addr, raw_b))
            last_ts = ts_b
          if last_ts is not None:
            self._ev4_adas_navi_ts[(0, addr)] = last_ts
          continue
        raw = pt_dat.get(addr)
        if raw is None:
          continue
        ts = st.timestamps[-1] if (st is not None and getattr(st, "timestamps", None)) else None
        if ts is not None and ts == self._ev4_adas_navi_ts.get((0, addr)):
          continue
        if ts is not None:
          self._ev4_adas_navi_ts[(0, addr)] = ts
        navi_frames.append((ts if ts is not None else 0, prio, addr, raw))
      if len(navi_frames) > 1:
        navi_frames.sort(key=lambda item: (item[0], item[1]))
      now_navi = _time_navi.monotonic()
      max_ts_navi = max((item[0] for item in navi_frames if item[0] > 0), default=0)
      for ts_f, _prio_f, addr_f, raw_f in navi_frames:
        if ts_f > 0 and max_ts_navi > 0:
          frame_now = now_navi - min(2.0, max(0.0, (max_ts_navi - ts_f) * 1e-9))
        else:
          frame_now = now_navi
        mgr.feed_frame(0, addr_f, raw_f, now=frame_now)

      # 3) Bus 0 Extra: 0x1FA TSR + 0x1B5 LaneQual + 0x04A/0x060/0x0A0/0x175/0x2BA Chassis
      for addr in EV4_EXTRA_BUS0_ADDRS:
        raw = pt_dat.get(addr)
        if raw is None:
          continue
        st = pt_states.get(addr) if isinstance(pt_states, dict) else None
        ts = st.timestamps[-1] if (st is not None and getattr(st, "timestamps", None)) else None
        if ts is not None and ts == self._ev4_adas_navi_ts.get((0, addr)):
          continue
        if ts is not None:
          self._ev4_adas_navi_ts[(0, addr)] = ts
        mgr.feed_frame(0, addr, raw)

      # Refine standstill using verified EV4 0x0A0 rear-wheel rotation direction (0=stop, 1=fwd, 2=rev):
      # clears false standstill during hill rollback while preserving zero-rotation confirmation.
      if mgr.chassis.wheel_rollback and float(getattr(ret, "vEgoRaw", 0.0)) > 0.15:
        ret.standstill = False

    # 4) Bus 1 (ACAN): EV4 0x380 24B Navi Status (exact 0x10 section alert & 30 km/h school zone)
    if cp_alt is not None and EV4_NAVI_BUS1_ADDRS:
      alt_dat = getattr(cp_alt, "dat", None)
      alt_states = getattr(cp_alt, "message_states", None)
      if isinstance(alt_dat, dict):
        for addr in EV4_NAVI_BUS1_ADDRS:
          raw = alt_dat.get(addr)
          if raw is None:
            continue
          st = alt_states.get(addr) if isinstance(alt_states, dict) else None
          ts = st.timestamps[-1] if (st is not None and getattr(st, "timestamps", None)) else None
          if ts is not None and ts == self._ev4_adas_navi_ts.get((1, addr)):
            continue
          if ts is not None:
            self._ev4_adas_navi_ts[(1, addr)] = ts
          mgr.feed_frame(1, addr, raw)

    mgr.maybe_write_shm(min_interval=0.15)

  def get_can_parsers_canfd(self, CP):
    msgs = []
    if not (CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS):
      msgs += [
        ("CRUISE_BUTTONS", 1)
      ]
    pt_parser = CANParser(DBC[CP.carFingerprint][Bus.pt], msgs, CanBus(CP).ECAN)
    if CP.flags & HyundaiFlags.EV:
      # Kia EV4 transmits 0x35 (ACCELERATOR) at 50 Hz with a +2 counter stride; keep CRC-16 + 50 Hz timeout checks
      pt_parser._add_message("ACCELERATOR", 50, ignore_counter=True)
    parsers = {
      Bus.pt: pt_parser,
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], [], CanBus(CP).CAM),
    }
    if CP.carFingerprint == CAR.KIA_EV4:
      parsers[Bus.alt] = CANParser(DBC[CP.carFingerprint][Bus.pt], [], CanBus(CP).ACAN)
    return parsers

  def get_can_parsers(self, CP):
    if CP.flags & HyundaiFlags.CANFD:
      return self.get_can_parsers_canfd(CP)

    return {
      Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 0),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 2),
    }
