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
  from openpilot.selfdrive.controls.neokii.ev4_battery import (
    EV4_BATT_CAN_ADDRS,
    EV4_BMS_UDS_RX_ADDR,
    Ev4BatteryDecoder,
  )
except Exception:
  EV4_BATT_CAN_ADDRS = ()
  EV4_BMS_UDS_RX_ADDR = 0x7EC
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

_EV4_BATT_ADDR_SET = frozenset(EV4_BATT_CAN_ADDRS)
_EV4_NAVI_BUS0_SET = frozenset(EV4_NAVI_BUS0_ADDRS)
_EV4_EXTRA_BUS0_SET = frozenset(EV4_EXTRA_BUS0_ADDRS)
_EV4_NAVI_BUS1_SET = frozenset(EV4_NAVI_BUS1_ADDRS)
_EV4_SPAS_ADDR_SET = frozenset((0x165, 0x16A))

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
_CANFD_CAMERA_TX_TEMPLATES_EX = tuple(
  (name, attr, f"{attr}_raw", addr, size) for name, attr, addr, size in CANFD_CAMERA_TX_TEMPLATES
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


def ev4_virtual_gear_override(data: bytes | None, raw_gear: int) -> tuple[int, int]:
  """Resolve Kia EV4 0x035 gear during GT Virtual Gear Shift (VGS) and park init.

  Returns (resolved_gear, gear_step):
  - During VGS (stages 1..6), byte 24 becomes 12 while SHIFT_POSITION (byte 4 bits 0..2) remains 5 (D).
  - During park init (byte 24 == 9), SHIFT_POSITION remains 0 (P).
  """
  if data is None or len(data) != 32:
    return raw_gear, 0
  b24 = data[24]
  shift = data[4] & 7
  vgear = data[31] & 7
  gear = raw_gear
  if b24 == 12 and shift == 5 and 1 <= vgear <= 6:
    gear = 5
  elif b24 == 9 and shift == 0 and vgear == 0:
    gear = 0
  step = vgear if (gear == 5 and 1 <= vgear <= 6) else 0
  return gear, step


_CCNC_161_FCW_CODES = frozenset((1, 2, 3, 4, 5))
_CCNC_161_AEB_CODES = frozenset((11, 12, 13, 14, 15, 21, 22, 23, 24, 25, 26))


def ev4_fca_alerts_from_161(alerts1: int | None) -> tuple[bool, bool]:
  """Decode CCNC_0x161 ALERTS_1 (byte 16 bits 0..5) -> (stockFcw, stockAeb).

  DBC VAL_ 353 ALERTS_1:
    1..5   : WARNING_ONLY_* (FCA forward collision warning) -> stockFcw
    11..15 : EMERGENCY_BRAKING_* (FCA AEB) -> stockAeb
    21..26 : EMERGENCY_STEERING_* (FCA evasive steering) -> stockAeb
    33     : DRIVE_CAREFULLY -> (False, False)
  """
  if alerts1 is None:
    return False, False
  code = int(alerts1) & 0x3F
  return (code in _CCNC_161_FCW_CODES), (code in _CCNC_161_AEB_CODES)


def ev4_esp_disabled_from_060(data: bytes | None) -> bool:
  """True only when CRC16-valid EV4 0x060 (32B) has all 3 ESC-off indicators agreeing (excludes Limited/On)."""
  if data is None or len(data) != 32:
    return False
  if int.from_bytes(data[:2], "little") != hkg_can_fd_checksum(0x060, None, data):
    return False
  tsc = (int.from_bytes(data[5:7], "little") >> 2) & 7
  off_flag = (data[5] >> 5) & 1
  off_status = data[9] & 3
  return tsc == 1 and off_flag == 1 and off_status == 1


def ev4_epb_engaged_from_1f0(data: bytes | None) -> bool:
  """Conservative CRC16-validated EV4 0x1F0 (16B) EPB interlock: Applying (3) or Applied with confirm bit (2 & 1)."""
  if data is None or len(data) != 16:
    return False
  if int.from_bytes(data[:2], "little") != hkg_can_fd_checksum(0x1F0, None, data):
    return False
  state = (data[6] >> 2) & 7
  applied = data[3] & 1
  return state == 3 or (state == 2 and applied == 1)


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
    self._lane_dashed_initialized = False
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
    self._ev4_batt = Ev4BatteryDecoder(async_disk=True) if (
      Ev4BatteryDecoder is not None and (CP.flags & HyundaiFlags.EV) and (CP.flags & HyundaiFlags.CANFD)
    ) else None
    self._ev4_batt_registered = False
    self._ev4_door_belt_registered = False
    self._ev4_batt_ts: dict[int, int] = {}
    self._ev4_adas_navi = Ev4AdasNaviManager() if (
      Ev4AdasNaviManager is not None and (CP.flags & HyundaiFlags.EV) and (CP.flags & HyundaiFlags.CANFD)
    ) else None
    self._ev4_adas_navi_registered = False
    self._ev4_adas_navi_alt_registered = False
    self._ev4_adas_navi_ts: dict[tuple[int, int], int] = {}
    self._alt2_last_dat: bytes | None = None
    self._alt2_last_valid: bool = False
    self._ev4_060_last_dat: bytes | None = None
    self._ev4_060_esp_off: bool = False
    self._ev4_1f0_last_dat: bytes | None = None
    self._ev4_1f0_epb_on: bool = False
    self.ev4_vgear_step: int = 0
    self._is_ev4: bool = (CP.carFingerprint == CAR.KIA_EV4)
    self._spas_seq: int = -1
    self._ev4_batt_seq: int = -1
    self._ev4_navi_pt_seq: int = -1
    self._ev4_navi_alt_seq: int = -1
    self._seen_pt_cnt: int = -1
    self._seen_cam_cnt: int = -1
    self._ev4_far_bsd_cached: bool = False
    self._ev4_far_bsd_mono: float = -1.0
    self._ev4_1ea_ts: int | None = None
    self._ev4_161_ts: int | None = None
    self._ev4_162_ts: int | None = None
    # EV4 0xA0 byte 7 wheel-direction rollback detection (unsigned wheel speeds on grades)
    self.ev4_wheel_dir: str = "unk"
    self.ev4_wheel_ts_ns: int = 0
    self.ev4_wheel_reversing: bool = False
    self.ev4_wheel_stationary: bool = False
    self.ev4_wheel_forward: bool = False
    self._ev4_rev_stamp_ns: int = 0
    self.ev4_rollback_confirmed: bool = False

    # Cache constant CP flag checks as plain bools to avoid per-tick IntFlag.__and__ overhead
    flags = int(CP.flags)
    ex_flags = int(CP.exFlags)
    self._is_canfd = bool(flags & int(HyundaiFlags.CANFD))
    self._is_ev = bool(flags & int(HyundaiFlags.EV))
    self._is_ev_or_hybrid = bool(flags & int(HyundaiFlags.EV | HyundaiFlags.HYBRID))
    self._is_angle_control = bool(flags & int(HyundaiFlags.ANGLE_CONTROL))
    self._has_bsm = bool(flags & int(HyundaiFlags.HAS_BSM))
    self._is_camera_scc = bool(flags & int(HyundaiFlags.CANFD_CAMERA_SCC))
    self._is_alt_buttons = bool(flags & int(HyundaiFlags.CANFD_ALT_BUTTONS))
    self._is_lka_steer_msg = bool(flags & int(HyundaiFlags.CANFD_LKA_STEER_MSG))
    self._is_lka_steer_msg_alt = bool(flags & int(HyundaiFlags.CANFD_LKA_STEER_MSG_ALT))
    self._has_autohold = bool(ex_flags & int(HyundaiExFlags.AUTOHOLD))
    self._has_tpms = bool(ex_flags & int(HyundaiExFlags.TPMS))
    self._btn_addr = 0x1AA if self._is_alt_buttons else 0x1CF
    self._is_kona_ev2 = (CP.carFingerprint == CAR.HYUNDAI_KONA_EV_2ND_GEN)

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
    self.ccnc_0x161_mono: float = 0.0
    self.ccnc_0x162 = None
    self.ccnc_0x162_raw = None
    self.ccnc_0x162_mono: float = 0.0
    self.lfahda_cluster = None
    self.lfahda_cluster_raw = None
    self.adrv_0x1ea = None
    self.adrv_0x1ea_raw = None
    self.adrv_0x1ea_mono: float = 0.0
    self.adrv_0x200 = None
    self.adrv_0x200_raw = None
    self.cp_cam = None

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
    seen_pt = cp.seen_addresses
    seen_cam = cp_cam.seen_addresses
    n_pt = len(seen_pt)
    n_cam = len(seen_cam)
    if n_pt != self._seen_pt_cnt:
      self._seen_pt_cnt = n_pt
      pt_addrs = cp.addresses
      for name, addr, ign_cnt, ign_crc in CANFD_OPTIONAL_PT_MESSAGES:
        if addr in seen_pt and addr not in pt_addrs:
          cp._add_message(name, math.nan, ignore_counter=ign_cnt, ignore_checksum=ign_crc)
      if self._has_bsm and 0x1BA in seen_pt and 0x1BA not in pt_addrs:
        cp._add_message("ADAS_CMD_50_50ms", math.nan, ignore_counter=True, ignore_checksum=True)

    if n_cam != self._seen_cam_cnt:
      self._seen_cam_cnt = n_cam
      cam_addrs = cp_cam.addresses
      if self._has_bsm and 0x1BA in seen_cam and 0x1BA not in cam_addrs:
        cp_cam._add_message("ADAS_CMD_50_50ms", math.nan, ignore_counter=True, ignore_checksum=True)
      for name, _attr, _raw_attr, addr, _size in _CANFD_CAMERA_TX_TEMPLATES_EX:
        if addr in seen_cam and addr not in cam_addrs:
          cp_cam._add_message(name, math.nan)

    self.cp_cam = cp_cam
    cam_dat = cp_cam.dat
    cam_vl = cp_cam.vl
    cam_updated = cp_cam.last_updated_addrs or ()
    now_tmpl = time.monotonic()
    for name, attr, raw_attr, addr, size in _CANFD_CAMERA_TX_TEMPLATES_EX:
      raw = cam_dat.get(addr)
      if raw is not None and len(raw) == size:
        if getattr(self, raw_attr) is not raw or addr in cam_updated:
          setattr(self, attr, cam_vl[name])
          setattr(self, raw_attr, raw)
          if addr == 0x161:
            self.ccnc_0x161_mono = now_tmpl
          elif addr == 0x162:
            self.ccnc_0x162_mono = now_tmpl
          elif addr == 0x1EA:
            self.adrv_0x1ea_mono = now_tmpl

  def update(self, can_parsers) -> structs.CarState:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]

    if self._is_canfd:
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
    cp_vl = cp.vl
    cp_dat = cp.dat
    cam_dat = cp_cam.dat

    clu_alt = cp_vl["CRUISE_BUTTONS_ALT"]
    self.is_metric = clu_alt["DISTANCE_UNIT"] != 1
    speed_factor = CV.KPH_TO_MS if self.is_metric else CV.MPH_TO_MS

    accel_vl = cp_vl[self.accelerator_msg_canfd]
    if self._is_ev_or_hybrid:
      ret.gasPressed = accel_vl["ACCELERATOR_PEDAL"] > 1e-5
    else:
      ret.gasPressed = bool(accel_vl["ACCELERATOR_PEDAL_PRESSED"])

    tcs_vl = cp_vl["TCS"]
    ret.brakePressed = tcs_vl["DriverBraking"] == 1
    ret.parkingBrake = int(tcs_vl["ESC_PrkBrkActvSta"]) == 1

    # DOORS_SEATBELTS (0x411) is absent on Kia EV4; fall back to verified Bus 0 0x3E2 (door), 0x3E0 (belt), 0x1F0 (EPB)
    if 0x411 in cp_dat:
      ds_vl = cp_vl["DOORS_SEATBELTS"]
      ret.doorOpen = ds_vl["DRIVER_DOOR"] == 1
      ret.seatbeltUnlatched = ds_vl["DRIVER_SEATBELT"] == 0
    elif self._is_ev4:
      if not self._ev4_door_belt_registered:
        self._register_raw_tap(cp, (0x3E2, 0x3E0, 0x1F0), "EV4_DOOR_BELT", burst=False)
        self._ev4_door_belt_registered = True
      raw_3e2 = cp_dat.get(0x3E2)
      if raw_3e2 is not None and len(raw_3e2) >= 16:
        ret.doorOpen = bool(raw_3e2[8] & 0x01)
      raw_3e0 = cp_dat.get(0x3E0)
      if raw_3e0 is not None and len(raw_3e0) >= 12:
        # Dual-bit consensus verified on EV4 parked toggle + 104 km/h highway logs:
        # buckled -> B03 bit0=1 & B11 bit1=1; unbuckled -> both 0
        ret.seatbeltUnlatched = ((raw_3e0[3] & 0x01) == 0) and ((raw_3e0[11] & 0x02) == 0)
      raw_1f0 = cp_dat.get(0x1F0)
      if raw_1f0 is not None and len(raw_1f0) == 16:
        if raw_1f0 != self._ev4_1f0_last_dat:
          self._ev4_1f0_last_dat = raw_1f0
          self._ev4_1f0_epb_on = ev4_epb_engaged_from_1f0(raw_1f0)
        if self._ev4_1f0_epb_on:
          ret.parkingBrake = True

    if self._is_ev4:
      raw_060 = cp_dat.get(0x060)
      if raw_060 is not None and len(raw_060) == 32:
        if raw_060 != self._ev4_060_last_dat:
          self._ev4_060_last_dat = raw_060
          self._ev4_060_esp_off = ev4_esp_disabled_from_060(raw_060)
        if self._ev4_060_esp_off:
          ret.espDisabled = True

    gear = accel_vl["GEAR"] if self.gear_msg_canfd == self.accelerator_msg_canfd else cp_vl[self.gear_msg_canfd]["GEAR"]
    if self._is_ev4 and self.gear_msg_canfd == self.accelerator_msg_canfd:
      gear, self.ev4_vgear_step = ev4_virtual_gear_override(cp_dat.get(0x35), int(gear))
    ret.gearShifter = self.parse_gear_shifter(self.shifter_values.get(gear))

    whl = cp_vl["WHEEL_SPEEDS"]
    whl_fl = whl["WHL_SpdFLVal"]
    whl_fr = whl["WHL_SpdFRVal"]
    whl_rl = whl["WHL_SpdRLVal"]
    whl_rr = whl["WHL_SpdRRVal"]
    self.parse_wheel_speeds(ret, whl_fl, whl_fr, whl_rl, whl_rr)
    ret.standstill = (whl_fl <= STANDSTILL_THRESHOLD and
                      whl_fr <= STANDSTILL_THRESHOLD and
                      whl_rl <= STANDSTILL_THRESHOLD and
                      whl_rr <= STANDSTILL_THRESHOLD)

    # EV4 0xA0 byte 7 bits 60..63 wheel direction: 0xA=reverse, 0x5=forward, 0x0+ESC_StdStillVal==1=stationary
    if self.CP.carFingerprint == CAR.KIA_EV4:
      raw_a0 = cp_dat.get(0xA0)
      whl_ts_map = cp.ts_nanos.get("WHEEL_SPEEDS")
      whl_stamp = max(whl_ts_map.values(), default=0) if whl_ts_map else 0
      if raw_a0 is not None and len(raw_a0) >= 8 and whl_stamp > 0:
        dirs = (raw_a0[7] >> 4) & 0x0F
        esc_stdstill = int(tcs_vl.get("ESC_StdStillVal", 0))
        self.ev4_wheel_ts_ns = whl_stamp
        self.ev4_wheel_reversing = (dirs == 0xA)
        self.ev4_wheel_forward = (dirs == 0x5)
        self.ev4_wheel_stationary = (dirs == 0x0 and esc_stdstill == 1)
        self.ev4_wheel_dir = (
          "rev" if self.ev4_wheel_reversing else
          "fwd" if self.ev4_wheel_forward else
          "stop" if self.ev4_wheel_stationary else "unk"
        )
        if not self.ev4_wheel_reversing:
          self._ev4_rev_stamp_ns = 0
          self.ev4_rollback_confirmed = False
        elif whl_stamp != self._ev4_rev_stamp_ns:
          self.ev4_rollback_confirmed = (
            self._ev4_rev_stamp_ns > 0 and 0 < (whl_stamp - self._ev4_rev_stamp_ns) <= 60_000_000
          )
          self._ev4_rev_stamp_ns = whl_stamp
      else:
        self.ev4_wheel_dir = "unk"
        self.ev4_wheel_reversing = False
        self.ev4_wheel_stationary = False
        self.ev4_wheel_forward = False
        self._ev4_rev_stamp_ns = 0
        self.ev4_rollback_confirmed = False

    clu_speed = clu_alt["CLU_SPEED"]
    if clu_speed > 0 or ret.standstill:
      ret.vEgoCluster = clu_speed * CV.KPH_TO_MS

    ss_vl = cp_vl["STEERING_SENSORS"]
    ss_ts_map = cp.ts_nanos.get("STEERING_SENSORS")
    steer_sensors_ts = ss_ts_map.get("STEERING_ANGLE", 0) if ss_ts_map else 0
    steer_angle_raw = float(ss_vl["STEERING_ANGLE"])
    if steer_sensors_ts > self.canfd_steer_rate_stamp:
      if self.canfd_steer_rate_angle is not None and 0 < (steer_sensors_ts - self.canfd_steer_rate_stamp) <= 150_000_000:
        delta = steer_angle_raw - self.canfd_steer_rate_angle
        if abs(delta) > 1e-3:
          self.canfd_steer_rate_sign = math.copysign(1.0, delta)
      else:
        self.canfd_steer_rate_sign = 0.0
      self.canfd_steer_rate_angle = steer_angle_raw
      self.canfd_steer_rate_stamp = steer_sensors_ts
    ret.steeringRateDeg = float(ss_vl["STEERING_RATE"]) * self.canfd_steer_rate_sign
    mdps_vl = cp_vl["MDPS"]
    if self._is_angle_control:
      ret.steeringAngleDeg = mdps_vl["MDPS_EstStrAnglVal"]
    else:
      ret.steeringAngleDeg = steer_angle_raw
    ret.steeringTorque = mdps_vl["MDPS_StrTqSnsrVal"]
    ret.steeringTorqueEps = mdps_vl["MDPS_OutTqVal"]
    ret.steeringPressed = self.update_steering_pressed(abs(ret.steeringTorque) > self.params.STEER_THRESHOLD, 5)
    ret.steerFaultTemporary = (mdps_vl["MDPS_LkaFailSta"] != 0 or
                               (self._is_angle_control and mdps_vl["MDPS_ADAS_AciFltSig_Lv2"] != 0))

    raw_ea = cp_dat.get(0xEA)
    if raw_ea is not None and len(raw_ea) == 24:
      self.mdps = mdps_vl
      self.mdps_raw = raw_ea
    raw_175 = cp_dat.get(0x175)
    if raw_175 is not None and len(raw_175) == 24:
      self.tcs = tcs_vl
      self.tcs_raw = raw_175

    # Blinkers: 0x413 (BLINKERS) on legacy CAN-FD, 0x3E3 (BLINKERS_ALT) on Kia EV4
    prev_left_stalk = self.ev4_left_stalk
    prev_right_stalk = self.ev4_right_stalk
    now_blink = time.monotonic()
    if 0x413 in cp_dat:
      blink_vl = cp_vl["BLINKERS"]
      if self._is_kona_ev2:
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
    elif 0x3E3 in cp_dat:
      blink_vl = cp_vl["BLINKERS_ALT"]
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
    if self._has_bsm:
      bsm_in_cam = 0x1BA in cam_dat
      bsm_in_pt = 0x1BA in cp_dat
      if bsm_in_cam and bsm_in_pt:
        bsm_parser = cp_cam if cp_cam.ts_nanos["ADAS_CMD_50_50ms"]["BCW_LtIndSta"] >= cp.ts_nanos["ADAS_CMD_50_50ms"]["BCW_LtIndSta"] else cp
      elif bsm_in_cam:
        bsm_parser = cp_cam
      elif bsm_in_pt:
        bsm_parser = cp
      else:
        bsm_parser = None
      if bsm_parser is not None:
        bsm = bsm_parser.vl["ADAS_CMD_50_50ms"]
        ret.leftBlindspot = bool(bsm["BCW_LtIndSta"])
        ret.rightBlindspot = bool(bsm["BCW_RtIndSta"])
    if self.adrv_0x1ea is not None:
      adrv = self.adrv_0x1ea
      lf_d = float(adrv.get("LF_DETECT_DISTANCE", 0) or 0)
      lr_d = float(adrv.get("LR_DETECT_DISTANCE", 0) or 0)
      lf_det = int(adrv.get("LF_DETECT", 1) or 0) if "LF_DETECT" in adrv else 1
      lf_lat = float(adrv.get("LF_LATERAL", 2.5) or 0) if "LF_LATERAL" in adrv else 2.5
      if (lf_det > 0 and 0.0 < lf_d < 7.0 and 1.2 <= lf_lat <= 4.2) or (0.0 < lr_d < 7.0):
        ret.leftBlindspot = True
      rf_d = float(adrv.get("RF_DETECT_DISTANCE", 0) or 0)
      rr_d = float(adrv.get("RR_DETECT_DISTANCE", 0) or 0)
      rf_det = int(adrv.get("RF_DETECT", 1) or 0) if "RF_DETECT" in adrv else 1
      rf_lat = float(adrv.get("RF_LATERAL", 2.5) or 0) if "RF_LATERAL" in adrv else 2.5
      if (rf_det > 0 and 0.0 < rf_d < 7.0 and 1.2 <= rf_lat <= 4.2) or (0.0 < rr_d < 7.0):
        ret.rightBlindspot = True

    # AutoHold & BrakeHold (ESP_STATUS 0x60)
    if 0x60 in cp_dat:
      esp_vl = cp_vl["ESP_STATUS"]
      avh_sta = int(esp_vl["AVH_Sta"])
      avh_lamp = int(esp_vl["AVH_LAMP"])
      self.canfd_avh_hold_latched, self.canfd_avh_release_grace = update_canfd_auto_hold_interlock_state(
        avh_sta, avh_lamp, self.canfd_avh_hold_latched, self.canfd_avh_release_grace
      )
      self.canfd_scc_hold = (avh_sta == 1 and not self.canfd_avh_hold_latched)
      ret.brakeHoldActive = self.canfd_avh_hold_latched
      if self._has_autohold:
        ret.exState.autoHold = 1 if self.canfd_avh_hold_latched else 0

    if self._is_camera_scc and self.scc_control is not None:
      self.MainMode_ACC = self.scc_control["MainMode_ACC"] == 1
      self.ACCMode = int(self.scc_control["ACCMode"])

    if self._is_ev and 0x2E0 in cp_dat:
      ret.cruiseState.nonAdaptive = cp_vl["MANUAL_SPEED_LIMIT_ASSIST"]["MSLA_ENABLED"] == 1

    # Physical buttons: 0x10B (CRUISE_BUTTONS_ALT2 on Kia EV4) or 0x1AA / 0x1CF
    prev_cruise_buttons = self.cruise_buttons[-1]
    prev_main_buttons = self.main_buttons[-1]
    prev_lda_button = self.lda_button

    alt2_dat = cp_dat.get(0x10B)
    if alt2_dat is not None and len(alt2_dat) == 16:
      if alt2_dat != self._alt2_last_dat:
        self._alt2_last_dat = alt2_dat
        self._alt2_last_valid = (
          int.from_bytes(alt2_dat[:2], "little") == hkg_can_fd_checksum(0x10B, None, alt2_dat)
        )
      alt2_valid = self._alt2_last_valid
    else:
      alt2_valid = False
    if alt2_valid:
      self.cruise_buttons_alt2 = cp_vl["CRUISE_BUTTONS_ALT2"].copy()
      raw_btn = int(self.cruise_buttons_alt2["CRUISE_BUTTONS"])
      self.main_buttons.append(1 if raw_btn == 8 else 0)
      self.lda_button = int(self.cruise_buttons_alt2["LFA_BTN"])
      self.cruise_buttons.append(raw_btn if raw_btn < 5 else Buttons.NONE)
      self.buttons_counter = clu_alt["COUNTER"]
    else:
      btn_all = cp.vl_all[self.cruise_btns_msg_canfd]
      self.cruise_buttons.extend(btn_all["CRUISE_BUTTONS"])
      adaptive_main = btn_all["ADAPTIVE_CRUISE_MAIN_BTN"]
      normal_main = btn_all["NORMAL_CRUISE_MAIN_BTN"]
      if adaptive_main and len(adaptive_main) == len(normal_main):
        self.main_buttons.extend(int(a or n) for a, n in zip(adaptive_main, normal_main, strict=True))
      else:
        self.main_buttons.extend(adaptive_main)
      btn_vl = cp_vl[self.cruise_btns_msg_canfd]
      self.lda_button = int(btn_vl["LDA_BTN"])
      self.buttons_counter = btn_vl["COUNTER"]

    main_released = (self.main_buttons[-1] != prev_main_buttons and not self.main_buttons[-1])
    if self.cruise_buttons[-1] in (Buttons.RES_ACCEL, Buttons.SET_DECEL) and self.CP.openpilotLongitudinalControl:
      self.main_enabled = True
    if main_released and self.CP.openpilotLongitudinalControl:
      self.main_enabled = not self.main_enabled

    # Cruise state
    ret.accFaulted = tcs_vl["ACCEnable"] != 0
    if self.CP.openpilotLongitudinalControl:
      ret.cruiseState.available = bool(self.main_enabled and not ret.accFaulted)
      ret.cruiseState.enabled = tcs_vl["ACC_REQ"] == 1
      ret.cruiseState.standstill = False
    else:
      cp_cruise_info = cp_cam if self._is_camera_scc else cp
      scc_vl = cp_cruise_info.vl["SCC_CONTROL"]
      ret.cruiseState.available = tcs_vl["ACCEnable"] == 0
      ret.cruiseState.enabled = scc_vl["ACCMode"] in (1, 2)
      if scc_vl["MainMode_ACC"] == 1:
        ret.cruiseState.available = True
        if 1 <= scc_vl["DISTANCE_SETTING"] <= 4:
          ret.cruiseState.leadDistanceBars = int(scc_vl["DISTANCE_SETTING"])
      ret.cruiseState.standstill = scc_vl["InfoDisplay"] >= 4
      ret.cruiseState.speed = scc_vl["VSetDis"] * speed_factor
      self.cruise_info = scc_vl.copy()
      self.cruise_info_raw = cp_cruise_info.dat.get(0x1A0)

    if self._is_lka_steer_msg and not self._is_camera_scc:
      self.lfa_block_msg = (cp_cam.vl["CAM_0x362"] if self._is_lka_steer_msg_alt
                            else cp_cam.vl["CAM_0x2a4"]).copy()

    ret.buttonEvents = [*create_button_events(self.cruise_buttons[-1], prev_cruise_buttons, BUTTONS_DICT),
                        *create_button_events(self.main_buttons[-1], prev_main_buttons, {1: ButtonType.mainCruise}),
                        *create_button_events(self.lda_button, prev_lda_button, {1: ButtonType.lkas}),
                        *create_button_events(int(self.ev4_left_stalk), int(prev_left_stalk), {1: ButtonType.leftBlinker}),
                        *create_button_events(int(self.ev4_right_stalk), int(prev_right_stalk), {1: ButtonType.rightBlinker})]

    ret.blockPcmEnable = False
    ret.exState.vCluRatio = (ret.vEgo / ret.vEgoCluster) if (ret.vEgoCluster > 3. and ret.vEgo > 3.) else 1.0
    ret.exState.brakeLights = bool(ret.brakePressed or int(tcs_vl["BrakeLight"]) == 1 or ret.aEgo < -0.5)
    self.canfd_buttons = cp_vl[self.cruise_btns_msg_canfd].copy()
    self.canfd_buttons_raw = cp_dat.get(self._btn_addr)

    lfa_pressed = (self.lfa_btn != self.lda_button and bool(self.lda_button))
    if lfa_pressed:
      self.lfa_enabled = not self.lfa_enabled
    self.lfa_btn = self.lda_button

    if self._has_tpms and 0x3A0 in cp_dat:
      tpms = ret.exState.tpms
      tpms.enabled = True
      tpms_vl = cp_vl["TPMS"]
      tpms_unit = tpms_vl["UNIT"] * 0.725 if int(tpms_vl["UNIT"]) > 0 else 1.
      tpms.fl = float(tpms_unit * tpms_vl["PRESSURE_FL"])
      tpms.fr = float(tpms_unit * tpms_vl["PRESSURE_FR"])
      tpms.rl = float(tpms_unit * tpms_vl["PRESSURE_RL"])
      tpms.rr = float(tpms_unit * tpms_vl["PRESSURE_RR"])

    if 0x364 in cp_dat:
      spd = int(cp_vl["CANFD_HDA_INFO_364"]["SPEED_LIMIT"])
      if not self.is_metric and 0 < spd < 255:
        spd = int(round(spd * CV.MPH_TO_KPH))
      ret.exState.navSpeedLimit = spd if 0 < spd < 255 else 0

    paddle_button = 0
    raw_1cf = cp_dat.get(0x1CF)
    if raw_1cf is not None and len(raw_1cf) >= 4:
      b3 = raw_1cf[3]
      paddle_button = 1 if ((b3 >> 3) & 1) else (2 if ((b3 >> 1) & 1) else 0)
    else:
      raw_45 = cp_dat.get(0x45)
      if raw_45 is not None and len(raw_45) >= 8:
        b7 = raw_45[7]
        paddle_button = 1 if ((b7 >> 2) & 1) else (2 if ((b7 >> 1) & 1) else 0)
    self.paddle_button = paddle_button
    self.paddle_hold_frames = 30 if paddle_button > 0 else max(0, self.paddle_hold_frames - 1)

    cp_alt = can_parsers.get(Bus.alt)
    lane_raw = cam_dat.get(0x362)
    if (lane_raw is None or len(lane_raw) < 7) and cp_alt is not None:
      alt_dat_lane = getattr(cp_alt, "dat", None)
      if isinstance(alt_dat_lane, dict):
        lane_raw = alt_dat_lane.get(0x362)
    if lane_raw is None or len(lane_raw) < 7:
      lane_raw = cam_dat.get(0x2A4)
    if lane_raw is not None and len(lane_raw) >= 7:
      left_type = lane_raw[5] & 0x0F
      right_type = (lane_raw[5] >> 4) & 0x0F
      left_color = lane_raw[6] & 0x0F
      right_color = (lane_raw[6] >> 4) & 0x0F
      # Color 3 = Korean bus-only blue lane: never flag as ordinary white dashed lane
      new_left_dashed = bool(left_color in (1, 2) and left_type in (0, 5))
      new_right_dashed = bool(right_color in (1, 2) and right_type in (0, 5))
      has_lane_src = True
    elif self.ccnc_0x161 is not None:
      # Kia EV4 CAN-FD: verified against 0x362@b1, 8/10 = dashed and 2/4/6 = solid
      new_left_dashed = int(self.ccnc_0x161.get("LANELINE_LEFT", 0)) in (8, 10)
      new_right_dashed = int(self.ccnc_0x161.get("LANELINE_RIGHT", 0)) in (8, 10)
      has_lane_src = True
    else:
      new_left_dashed = False
      new_right_dashed = False
      has_lane_src = False

    if has_lane_src:
      if not ret.standstill or not self._lane_dashed_initialized:
        self.left_lane_dashed = new_left_dashed
        self.right_lane_dashed = new_right_dashed
        self._lane_dashed_initialized = True
    elif not ret.standstill:
      self.left_lane_dashed = False
      self.right_lane_dashed = False
      self._lane_dashed_initialized = False

    if self.CP.openpilotLongitudinalControl and CruiseStateManager.instance().cruise_state_control:
      CruiseStateManager.instance().update(ret, self.main_buttons, self.cruise_buttons, BUTTONS_DICT, -1,
                                           lfa_toggle=lfa_pressed, separate_lfa_button=True)
      self.lfa_enabled = bool(ret.cruiseState.available)
    elif not ret.cruiseState.enabled and self.lfa_enabled:
      ret.cruiseState.available = True

    if self.ccnc_0x161 is not None and (self.ccnc_0x161_mono == 0.0 or (now_blink - self.ccnc_0x161_mono) <= 0.5):
      alerts1_val = self.ccnc_0x161.get("ALERTS_1")
      if alerts1_val is None and self.ccnc_0x161_raw is not None and len(self.ccnc_0x161_raw) >= 17:
        alerts1_val = self.ccnc_0x161_raw[16] & 0x3F
      fcw_161, aeb_161 = ev4_fca_alerts_from_161(int(alerts1_val) if alerts1_val is not None else None)
      if fcw_161:
        ret.stockFcw = True
      if aeb_161:
        ret.stockAeb = True

    self._update_spas_monitor(cp, now_blink)
    self.publish_ev4_blinker_driver_shm(now_blink)
    self._update_ev4_battery(cp, cp_alt=cp_alt)
    self._update_ev4_adas_navi(cp, cp_cam, ret, cp_alt=cp_alt, now=now_blink)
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
    spas_seq = getattr(cp, "_update_seq", None)
    spas_upd = getattr(cp, "last_updated_addrs", None)
    if isinstance(spas_seq, int) and isinstance(spas_upd, set):
      spas_addrs = (spas_upd & _EV4_SPAS_ADDR_SET) if (spas_seq == self._spas_seq + 1) else (0x165, 0x16A)
      self._spas_seq = spas_seq
    else:
      spas_addrs = (0x165, 0x16A)
      self._spas_seq = -1
    for addr in spas_addrs:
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

  def _update_ev4_battery(self, cp: CANParser, cp_alt: CANParser | None = None) -> None:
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
      self._register_raw_tap(cp, (EV4_BMS_UDS_RX_ADDR,), "EV4_BMS_UDS", burst=True)
      self._ev4_batt_registered = True

    if cp_alt is not None and not getattr(self, "_ev4_batt_alt_registered", False):
      self._register_raw_tap(cp_alt, (EV4_BMS_UDS_RX_ADDR,), "EV4_BMS_UDS_ALT", burst=True)
      self._ev4_batt_alt_registered = True

    dat_map = getattr(cp, "dat", None)
    if not isinstance(dat_map, dict):
      return
    # Drain burst ISO-TP UDS responses on 0x7EC from both Bus 0 (cp) and Bus 1 (cp_alt)
    for uds_bus, uds_parser in ((0, cp), (1, cp_alt)):
      if uds_parser is None:
        continue
      u_states = getattr(uds_parser, "message_states", None)
      u_dat_map = getattr(uds_parser, "dat", None)
      ts_key = (uds_bus, EV4_BMS_UDS_RX_ADDR)
      if isinstance(u_states, dict):
        st_uds = u_states.get(EV4_BMS_UDS_RX_ADDR)
        burst_uds = getattr(st_uds, "raw_burst", None) if st_uds is not None else None
        if burst_uds:
          last_uds_ts = None
          while burst_uds:
            ts_u, raw_u = burst_uds.popleft()
            self._ev4_batt.feed_uds_rx(raw_u, bus=uds_bus)
            last_uds_ts = ts_u
          if last_uds_ts is not None:
            self._ev4_batt_ts[ts_key] = last_uds_ts
        elif isinstance(u_dat_map, dict):
          raw_u = u_dat_map.get(EV4_BMS_UDS_RX_ADDR)
          if raw_u is not None:
            ts_u = st_uds.timestamps[-1] if (st_uds is not None and getattr(st_uds, "timestamps", None)) else None
            if ts_u is None or ts_u != self._ev4_batt_ts.get(ts_key):
              if ts_u is not None:
                self._ev4_batt_ts[ts_key] = ts_u
              self._ev4_batt.feed_uds_rx(raw_u, bus=uds_bus)
    batt_seq = getattr(cp, "_update_seq", None)
    batt_upd = getattr(cp, "last_updated_addrs", None)
    if isinstance(batt_seq, int) and isinstance(batt_upd, set):
      batt_addrs = (batt_upd & _EV4_BATT_ADDR_SET) if (batt_seq == self._ev4_batt_seq + 1) else EV4_BATT_CAN_ADDRS
      self._ev4_batt_seq = batt_seq
    else:
      batt_addrs = EV4_BATT_CAN_ADDRS
      self._ev4_batt_seq = -1
    for addr in batt_addrs:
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
    self._ev4_batt.maybe_write_shm(min_interval=0.25)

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
                            cp_alt: CANParser | None = None, now: float | None = None) -> None:
    mgr = self._ev4_adas_navi
    if mgr is None:
      return
    now_m = time.monotonic() if now is None else now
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

    # Only push decoded 0x1EA/0x161/0x162 updates when fresh frames arrive (20..50 Hz instead of redundant 100 Hz)
    st_1ea_d = cam_states.get(0x1EA) if isinstance(cam_states, dict) else None
    ts_1ea_d = st_1ea_d.timestamps[-1] if (st_1ea_d is not None and st_1ea_d.timestamps) else None
    st_161_d = cam_states.get(0x161) if isinstance(cam_states, dict) else None
    ts_161_d = st_161_d.timestamps[-1] if (st_161_d is not None and st_161_d.timestamps) else None
    st_162_d = cam_states.get(0x162) if isinstance(cam_states, dict) else None
    ts_162_d = st_162_d.timestamps[-1] if (st_162_d is not None and st_162_d.timestamps) else None

    upd_1ea = (self.adrv_0x1ea is not None) and (ts_1ea_d is None or ts_1ea_d != self._ev4_1ea_ts)
    upd_162 = (self.ccnc_0x162 is not None) and (ts_162_d is None or ts_162_d != self._ev4_162_ts)
    if upd_1ea or upd_162:
      if ts_1ea_d is not None:
        self._ev4_1ea_ts = ts_1ea_d
      if ts_162_d is not None:
        self._ev4_162_ts = ts_162_d
      adrv = self.adrv_0x1ea
      c162 = self.ccnc_0x162
      lr_1ea = adrv.get("LR_DETECT_DISTANCE") if adrv is not None else None
      rr_1ea = adrv.get("RR_DETECT_DISTANCE") if adrv is not None else None
      lf_det = adrv.get("LF_DETECT") if adrv is not None else None
      lf_dist = adrv.get("LF_DETECT_DISTANCE") if adrv is not None else None
      lf_lat = adrv.get("LF_DETECT_LATERAL") if adrv is not None else None
      rf_det = adrv.get("RF_DETECT") if adrv is not None else None
      rf_dist = adrv.get("RF_DETECT_DISTANCE") if adrv is not None else None
      rf_lat = adrv.get("RF_DETECT_LATERAL") if adrv is not None else None
      lr_162 = c162.get("LEAD_LEFT_REAR_DISTANCE") if c162 is not None else None
      rr_162 = c162.get("LEAD_RIGHT_REAR_DISTANCE") if c162 is not None else None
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
          now=now_m,
        )
        mgr._dirty = True
      if upd_162 and c162 is not None:
        mgr.tsr.update_162_decoded(
          speed_limit=int(c162.get("SPEEDLIMIT", 0)),
          flash=int(c162.get("SPEEDLIMIT_FLASH", 0)),
          signs=int(c162.get("SIGNS", 0)),
          weather=int(c162.get("SPEEDLIMIT_WEATHER", 0)),
          fault_das=int(c162.get("FAULT_DAS", 0)),
          now=now_m,
        )
        mgr._dirty = True

    if self.ccnc_0x161 is not None and (ts_161_d is None or ts_161_d != self._ev4_161_ts):
      if ts_161_d is not None:
        self._ev4_161_ts = ts_161_d
      c161 = self.ccnc_0x161
      mgr.lane_cam.update_161_decoded(
        left_raw=int(c161.get("LANELINE_LEFT", 0)),
        right_raw=int(c161.get("LANELINE_RIGHT", 0)),
        centerline=int(c161.get("CENTERLINE", 0)),
        hba_icon=int(c161.get("HBA_ICON", 0)),
        now=now_m,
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
      now=now_m,
    )

    if (now_m - self._ev4_far_bsd_mono) >= 0.5:
      self._ev4_far_bsd_mono = now_m
      self._ev4_far_bsd_cached = bool(ntune_common_enabled("ev4FarBsdBlock"))
    if self._ev4_far_bsd_cached:
      if mgr.rear_radar.left.is_far_approach_active(now_m):
        ret.leftBlindspot = True
      if mgr.rear_radar.right.is_far_approach_active(now_m):
        ret.rightBlindspot = True

    # 2) Bus 0 ADASIS (burst-ordered so 0x364/0x363/0x099 precede 0x09A at equal ts) + 0x2A3 TBT + 0x206 GPS
    pt_dat = getattr(cp, "dat", None)
    pt_states = getattr(cp, "message_states", None)
    if isinstance(pt_dat, dict):
      pt_seq = getattr(cp, "_update_seq", None)
      pt_upd = getattr(cp, "last_updated_addrs", None)
      if isinstance(pt_seq, int) and isinstance(pt_upd, set):
        if pt_seq == self._ev4_navi_pt_seq + 1:
          navi_bus0_addrs = (pt_upd & _EV4_NAVI_BUS0_SET) if pt_upd else ()
          extra_bus0_addrs = (pt_upd & _EV4_EXTRA_BUS0_SET) if pt_upd else ()
        else:
          navi_bus0_addrs = EV4_NAVI_BUS0_ADDRS
          extra_bus0_addrs = EV4_EXTRA_BUS0_ADDRS
        self._ev4_navi_pt_seq = pt_seq
      else:
        navi_bus0_addrs = EV4_NAVI_BUS0_ADDRS
        extra_bus0_addrs = EV4_EXTRA_BUS0_ADDRS
        self._ev4_navi_pt_seq = -1

      navi_frames: list[tuple[int, int, int, bytes]] = []
      for addr in navi_bus0_addrs:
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
      if navi_frames:
        if len(navi_frames) > 1:
          navi_frames.sort(key=lambda item: (item[0], item[1]))
        now_navi = time.monotonic()
        max_ts_navi = max((item[0] for item in navi_frames if item[0] > 0), default=0)
        for ts_f, _prio_f, addr_f, raw_f in navi_frames:
          if ts_f > 0 and max_ts_navi > 0:
            frame_now = now_navi - min(2.0, max(0.0, (max_ts_navi - ts_f) * 1e-9))
          else:
            frame_now = now_navi
          mgr.feed_frame(0, addr_f, raw_f, now=frame_now)

      # 3) Bus 0 Extra: 0x1FA TSR + 0x1B5 LaneQual + 0x04A/0x060/0x0A0/0x175/0x2BA Chassis
      for addr in extra_bus0_addrs:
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

    # 4) Bus 1 (ACAN): EV4 0x380 24B Navi Status (exact 0x10 section alert & 30 km/h school zone) + multi-radar
    if cp_alt is not None and EV4_NAVI_BUS1_ADDRS:
      alt_dat = getattr(cp_alt, "dat", None)
      alt_states = getattr(cp_alt, "message_states", None)
      if isinstance(alt_dat, dict):
        alt_seq = getattr(cp_alt, "_update_seq", None)
        alt_upd = getattr(cp_alt, "last_updated_addrs", None)
        if isinstance(alt_seq, int) and isinstance(alt_upd, set):
          if alt_seq == self._ev4_navi_alt_seq + 1:
            alt_addrs = (alt_upd & _EV4_NAVI_BUS1_SET) if alt_upd else ()
          else:
            alt_addrs = EV4_NAVI_BUS1_ADDRS
          self._ev4_navi_alt_seq = alt_seq
        else:
          alt_addrs = EV4_NAVI_BUS1_ADDRS
          self._ev4_navi_alt_seq = -1
        for addr in alt_addrs:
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
