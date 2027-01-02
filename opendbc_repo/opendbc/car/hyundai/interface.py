import copy
from opendbc.car import Bus, get_safety_config, structs, uds
from opendbc.car.carlog import carlog
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.disable_ecu import disable_ecu
from opendbc.car.hyundai.carcontroller import CarController
from opendbc.car.hyundai.carstate import BUTTONS_DICT, CarState
from opendbc.car.hyundai.hyundaicanfd import CanBus, hkg_can_fd_checksum, pack_from_rx_template
from opendbc.car.hyundai.radar_interface import RADAR_START_ADDR, RadarInterface
from opendbc.car.hyundai import spas
from opendbc.car.hyundai.values import (
  CAMERA_SCC_CAR,
  CAR,
  DBC,
  Buttons,
  CarControllerParams,
  HyundaiExFlags,
  HyundaiFlags,
  HyundaiSafetyFlags,
)
from opendbc.car.interfaces import CarInterfaceBase
from openpilot.common.numpy_fast import interp
from openpilot.common.params import Params
from openpilot.selfdrive.controls.neokii.cruise_state_manager import is_radar_disabler

ButtonType = structs.CarState.ButtonEvent.Type
Ecu = structs.CarParams.Ecu

ENABLE_BUTTONS = (ButtonType.accelCruise, ButtonType.decelCruise, ButtonType.cancel, ButtonType.mainCruise)


def _bus_msgs(fp, bus_idx: int):
  if not fp:
    return {}
  return fp.get(bus_idx, {}) or {}


def detect_hyundai_scc_bus(
  flags: int,
  candidate,
  fingerprint,
  *,
  scc_bus_mode: int = 0,
  scc_on_bus2_legacy: bool = False,
  docs: bool = False,
) -> tuple[int, bool, str]:
  """Detect Hyundai/Kia/Genesis SCC CAN bus (0 vs 2) with 3-mode override.

  Returns: (scc_bus, camera_scc_canfd, reason)
  """
  is_canfd = bool(flags & HyundaiFlags.CANFD)
  mode = int(scc_bus_mode) if scc_bus_mode in (0, 1, 2) else 0
  if mode == 1:
    return (0, False, "forced_scc0")
  if mode == 2:
    return (2, is_canfd, "forced_scc2")

  if is_canfd:
    base_bus = CanBus(None, fingerprint)
    bus_p0 = _bus_msgs(fingerprint, base_bus.offset)
    bus_p1 = _bus_msgs(fingerprint, base_bus.offset + 1)
    bus_cam = _bus_msgs(fingerprint, base_bus.CAM)
    has_live = bool(bus_p0 or bus_p1 or bus_cam)
    has_1a0_cam = 0x1A0 in bus_cam
    has_1a0_ecan = (0x1A0 in bus_p0) or (0x1A0 in bus_p1)
    has_pt_bus0 = any(a in bus_p0 for a in (0x35, 0x100, 0x105, 0xEA))
    if has_live:
      if has_1a0_cam and has_pt_bus0:
        return (2, True, "canfd_auto_scc2_0x1a0_cam")
      if has_1a0_cam and not has_1a0_ecan:
        return (2, True, "canfd_auto_scc2_0x1a0_cam_only")
      if has_1a0_ecan and not has_1a0_cam:
        return (0, False, "canfd_auto_scc0_0x1a0_ecan")
    if (not docs) and scc_on_bus2_legacy:
      return (2, True, "legacy_param_scc2")
    if bool(flags & HyundaiFlags.CANFD_CAMERA_SCC):
      return (2, True, "canfd_model_default_scc2")
    return (0, False, "canfd_model_default_scc0")

  bus0 = _bus_msgs(fingerprint, 0)
  bus2 = _bus_msgs(fingerprint, 2)
  has_live = bool(bus0 or bus2)
  scc_bus2 = (0x420 in bus2) or (0x421 in bus2)
  scc_bus0 = (0x420 in bus0) or (0x421 in bus0)
  if has_live:
    if scc_bus2 and not scc_bus0:
      return (2, False, "can_auto_scc2_0x420_bus2")
    if scc_bus0 and not scc_bus2:
      return (0, False, "can_auto_scc0_0x420_bus0")
  if (not docs) and scc_on_bus2_legacy:
    return (2, False, "legacy_param_scc2")
  if (candidate in CAMERA_SCC_CAR) or bool(flags & HyundaiFlags.CAMERA_SCC):
    return (2, False, "can_model_default_scc2")
  return (0, False, "can_model_default_scc0")


class CarInterface(CarInterfaceBase):
  CarState = CarState
  CarController = CarController
  RadarInterface = RadarInterface

  DRIVABLE_GEARS = (structs.CarState.GearShifter.sport, structs.CarState.GearShifter.manumatic)

  @staticmethod
  def get_pid_accel_limits(CP, current_speed, cruise_speed):
    v_current_kph = current_speed * CV.MS_TO_KPH
    gas_max_bp = [0., 10., 30., 70., 130., 150.]
    gas_max_v = [1.8, 1.4, 1.0, 0.5, 0.15, 0.1]
    return CarControllerParams.ACCEL_MIN, interp(v_current_kph, gas_max_bp, gas_max_v)

  @staticmethod
  def _get_params(ret: structs.CarParams, candidate, fingerprint, car_fw, alpha_long, is_release, docs) -> structs.CarParams:
    ret.brand = "hyundai"
    params = Params()
    scc_on_bus2 = False if docs else params.get_bool('SccOnBus2')
    canfd_hda2 = False if docs else params.get_bool('CanFdHda2')
    cruise_state_control = False if docs else params.get_bool('CruiseStateControl')

    scc_bus_mode = 0
    if not docs:
      try:
        from openpilot.selfdrive.controls.ntune import ntune_scc_get
        raw_mode = int(round(float(ntune_scc_get("sccBusMode"))))
        if raw_mode in (0, 1, 2):
          scc_bus_mode = raw_mode
      except Exception:
        scc_bus_mode = 0

    detected_scc_bus, camera_scc_canfd, scc_reason = detect_hyundai_scc_bus(
      int(ret.flags),
      candidate,
      fingerprint,
      scc_bus_mode=scc_bus_mode,
      scc_on_bus2_legacy=scc_on_bus2,
      docs=docs,
    )
    ret.sccBus = detected_scc_bus
    if not docs:
      carlog.info(
        f"hyundai SCC bus resolved: candidate={candidate} mode={scc_bus_mode} "
        f"sccBus={detected_scc_bus} camera_scc_canfd={camera_scc_canfd} reason={scc_reason}"
      )

    if ret.flags & HyundaiFlags.CANFD:
      base_bus = CanBus(None, fingerprint)
      if camera_scc_canfd:
        ret.flags |= HyundaiFlags.CANFD_CAMERA_SCC.value
        ret.sccBus = 2
      else:
        ret.flags &= ~HyundaiFlags.CANFD_CAMERA_SCC.value
        ret.sccBus = 0

      is_ev4 = candidate == CAR.KIA_EV4
      lka_bus = (1 + base_bus.offset) if camera_scc_canfd else base_bus.CAM
      lka_steering = 0x50 in fingerprint[lka_bus] or 0x110 in fingerprint[lka_bus] or canfd_hda2 or is_ev4
      CAN = CanBus(None, fingerprint, lka_steering, camera_scc=camera_scc_canfd)

      ret.alphaLongitudinalAvailable = not (ret.flags & HyundaiFlags.CANFD_NO_RADAR_DISABLE) or camera_scc_canfd
      if lka_steering and not camera_scc_canfd and Ecu.adas not in [fw.ecu for fw in car_fw] and not canfd_hda2:
        ret.alphaLongitudinalAvailable = False

      if is_ev4 or 0x1ba in fingerprint[CAN.ECAN] or 0x1ba in fingerprint[CAN.CAM]:
        ret.flags |= HyundaiFlags.HAS_BSM.value

      if 0xFA in fingerprint[CAN.ECAN] or 0x105 in fingerprint[CAN.ECAN]:
        ret.flags |= HyundaiFlags.HYBRID.value

      if candidate != CAR.HYUNDAI_TUCSON_4TH_GEN and (is_ev4 or 0xCB in fingerprint[CAN.CAM]):
        ret.flags |= HyundaiFlags.ANGLE_CONTROL.value

      if lka_steering:
        ret.flags |= HyundaiFlags.CANFD_LKA_STEER_MSG.value
        if is_ev4 or 0x110 in fingerprint[lka_bus]:
          ret.flags |= HyundaiFlags.CANFD_LKA_STEER_MSG_ALT.value
      else:
        if (not (ret.flags & HyundaiFlags.CANFD_RADAR_SCC)) and scc_bus_mode != 1 and scc_reason != "canfd_auto_scc0_0x1a0_ecan":
          ret.flags |= HyundaiFlags.CANFD_CAMERA_SCC.value

      if is_ev4 or 0x1cf not in fingerprint[CAN.ECAN]:
        ret.flags |= HyundaiFlags.CANFD_ALT_BUTTONS.value

      if not is_ev4 and 0x130 not in fingerprint[CAN.ECAN]:
        if 0x40 not in fingerprint[CAN.ECAN]:
          ret.flags |= HyundaiFlags.CANFD_ALT_GEARS_2.value
        else:
          ret.flags |= HyundaiFlags.CANFD_ALT_GEARS.value

      cfgs = [get_safety_config(structs.CarParams.SafetyModel.hyundaiCanfd)]
      if CAN.ECAN >= 4:
        cfgs.insert(0, get_safety_config(structs.CarParams.SafetyModel.noOutput))
      ret.safetyConfigs = cfgs

      if ret.flags & HyundaiFlags.CANFD_LKA_STEER_MSG:
        ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.CANFD_LKA_STEER_MSG.value
        if ret.flags & HyundaiFlags.CANFD_LKA_STEER_MSG_ALT:
          ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.CANFD_LKA_STEER_MSG_ALT.value
      if ret.flags & HyundaiFlags.CANFD_ALT_BUTTONS:
        ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.CANFD_ALT_BUTTONS.value
      if ret.flags & HyundaiFlags.CANFD_CAMERA_SCC:
        ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.CAMERA_SCC.value
        if (not docs) and (
          spas.kick_compatible(fingerprint, CAN.ECAN, camera_scc_canfd)
          or (is_ev4 and (CAN.ECAN % 4 == 0))
        ):
          ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.CANFD_BLINKER_KICK.value

      if is_ev4 or 0x60 in fingerprint[CAN.ECAN]:
        ret.exFlags |= HyundaiExFlags.AUTOHOLD.value
      if is_ev4 or 0x3a0 in fingerprint[CAN.ECAN]:
        ret.exFlags |= HyundaiExFlags.TPMS.value
      if is_ev4 or 0x364 in fingerprint[CAN.ECAN]:
        ret.exFlags |= HyundaiExFlags.NAVI.value

    else:
      ret.alphaLongitudinalAvailable = not (ret.flags & HyundaiFlags.UNSUPPORTED_LONGITUDINAL)
      if 0x58b in fingerprint[0]:
        ret.flags |= HyundaiFlags.HAS_BSM.value

      if 0x485 in fingerprint[2]:
        ret.flags |= HyundaiFlags.SEND_LFA.value

      if 0x38d in fingerprint[0] or 0x38d in fingerprint[2]:
        ret.flags |= HyundaiFlags.USE_FCA.value

      if ret.flags & HyundaiFlags.LEGACY:
        ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.hyundaiLegacy)]
      else:
        ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.hyundai, 0)]

      if ret.sccBus == 0 and (scc_bus_mode == 1 or scc_reason == "can_auto_scc0_0x420_bus0"):
        ret.flags &= ~HyundaiFlags.CAMERA_SCC.value

      if ret.flags & HyundaiFlags.CAMERA_SCC:
        ret.safetyConfigs[0].safetyParam |= HyundaiSafetyFlags.CAMERA_SCC.value

      if 0x391 in fingerprint[0]:
        ret.flags |= HyundaiFlags.HAS_LDA_BUTTON.value

      if 1151 in fingerprint[0]:
        ret.exFlags |= HyundaiExFlags.AUTOHOLD.value
      if 1427 in fingerprint[0]:
        ret.exFlags |= HyundaiExFlags.TPMS.value
      if 1348 in fingerprint[0]:
        ret.exFlags |= HyundaiExFlags.NAVI.value

      if ret.sccBus == 2:
        if 1290 in fingerprint[0] or 1290 in fingerprint[2]:
          ret.exFlags |= HyundaiExFlags.SCC13.value
        if 905 in fingerprint[0] or 905 in fingerprint[2]:
          ret.exFlags |= HyundaiExFlags.SCC14.value
        ret.safetyConfigs[0].safetyParam |= HyundaiSafetyFlags.CAMERA_SCC.value

    ret.centerToFront = ret.wheelbase * (0.46 if candidate == CAR.KIA_EV4 else 0.4)
    if ret.flags & HyundaiFlags.ANGLE_CONTROL:
      ret.steerControlType = structs.CarParams.SteerControlType.angle
      ret.steerActuatorDelay = 0.1
      ret.steerLimitTimer = 0.4
    else:
      ret.steerActuatorDelay = 0.2
      ret.steerLimitTimer = 2.0
      CarInterfaceBase.configure_torque_tune(candidate, ret.lateralTuning)

    if ret.flags & HyundaiFlags.ALT_LIMITS:
      ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.ALT_LIMITS.value

    if ret.flags & HyundaiFlags.ALT_LIMITS_2:
      ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.ALT_LIMITS_2.value
      ret.dashcamOnly = True

    ret.radarUnavailable = RADAR_START_ADDR not in fingerprint[1] or Bus.radar not in DBC[ret.carFingerprint]
    ret.openpilotLongitudinalControl = (alpha_long and ret.alphaLongitudinalAvailable) or (ret.sccBus == 2 and not docs)
    if ret.sccBus == 2 and not docs:
      ret.radarUnavailable = False
    elif not ret.openpilotLongitudinalControl and not (ret.flags & HyundaiFlags.CANFD):
      ret.radarUnavailable = False

    if ret.openpilotLongitudinalControl and (ret.sccBus == 0 or bool(ret.flags & HyundaiFlags.CANFD)) and not cruise_state_control:
      ret.pcmCruise = False
    else:
      ret.pcmCruise = True

    ret.longitudinalActuatorDelay = 0.35 if candidate == CAR.KIA_EV4 else 0.5

    if ret.openpilotLongitudinalControl:
      ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.LONG.value
    if ret.flags & HyundaiFlags.HYBRID:
      ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.HYBRID_GAS.value
    elif ret.flags & HyundaiFlags.EV:
      ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.EV_GAS.value
    elif ret.flags & HyundaiFlags.FCEV:
      ret.safetyConfigs[-1].safetyParam |= HyundaiSafetyFlags.FCEV_GAS.value

    if candidate in (CAR.KIA_OPTIMA_H,):
      ret.dashcamOnly = True

    return ret

  @staticmethod
  def init(CP, can_recv, can_send, communication_control=None):
    if communication_control is None:
      communication_control = bytes([uds.SERVICE_TYPE.COMMUNICATION_CONTROL, 0x80 | uds.CONTROL_TYPE.DISABLE_RX_DISABLE_TX, uds.MESSAGE_TYPE.NORMAL])

    if is_radar_disabler(CP) and not (CP.flags & (HyundaiFlags.CANFD_CAMERA_SCC | HyundaiFlags.CAMERA_SCC)):
      addr, bus = 0x7d0, CanBus(CP).ECAN if CP.flags & HyundaiFlags.CANFD else 0
      if CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG.value:
        addr, bus = 0x730, CanBus(CP).ECAN
      disable_ecu(can_recv, can_send, bus=bus, addr=addr, com_cont_req=communication_control)

    if CP.flags & HyundaiFlags.CANFD_ENABLE_BLINKERS:
      disable_ecu(can_recv, can_send, bus=CanBus(CP).ECAN, addr=0x7B1, com_cont_req=communication_control)

  @staticmethod
  def deinit(CP, can_recv, can_send):
    communication_control = bytes([uds.SERVICE_TYPE.COMMUNICATION_CONTROL, 0x80 | uds.CONTROL_TYPE.ENABLE_RX_ENABLE_TX, uds.MESSAGE_TYPE.NORMAL])
    CarInterface.init(CP, can_recv, can_send, communication_control)

  @staticmethod
  def get_params_adjust_set_speed(CP):
    if CP.flags & HyundaiFlags.CANFD:
      return [16], [20]
    return [16, 20], [12, 14, 16, 18]

  def get_buttons_dict(self):
    return BUTTONS_DICT

  def create_buttons(self, button):
    if self.CP.flags & HyundaiFlags.CANFD:
      if self.CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS:
        return self.create_buttons_can_fd_alt(button)
      return self.create_buttons_can_fd(button)
    return self.create_buttons_can(button)

  def create_buttons_can(self, button):
    if self.CS.clu11 is None:
      return None
    values = copy.copy(self.CS.clu11)
    values["CF_Clu_CruiseSwState"] = button
    values["CF_Clu_AliveCnt1"] = (values["CF_Clu_AliveCnt1"] + 1) % 0x10
    return self.CC.packer.make_can_msg("CLU11", self.CP.sccBus, values)

  def create_buttons_can_fd(self, button):
    values = {
      "COUNTER": (self.CS.buttons_counter + 1) % 16,
      "SET_ME_1": 1,
      "CRUISE_BUTTONS": button,
    }
    bus = self.CC.CAN.ECAN if (self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG and not (self.CP.flags & HyundaiFlags.CANFD_CAMERA_SCC)) else self.CC.CAN.CAM
    return self.CC.packer.make_can_msg("CRUISE_BUTTONS", bus, values)

  def create_buttons_can_fd_alt(self, button):
    if self.CS.cruise_buttons_alt2 is not None:
      if button not in (Buttons.NONE, Buttons.SET_DECEL):
        return None
      addr, data, bus = self.CC.packer.make_can_msg(
        "CRUISE_BUTTONS_ALT2", self.CC.CAN.CAM,
        {"LFA_BTN": 0, "CRUISE_BUTTONS": button},
      )
      data = bytearray(data)
      data[:2] = hkg_can_fd_checksum(addr, None, data).to_bytes(2, "little")
      return addr, bytes(data), bus

    if self.CS.canfd_buttons is None:
      return None
    bus = self.CC.CAN.ECAN if (self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG and not (self.CP.flags & HyundaiFlags.CANFD_CAMERA_SCC)) else self.CC.CAN.CAM
    return pack_from_rx_template(self.CC.packer, "CRUISE_BUTTONS_ALT", bus, self.CS.canfd_buttons_raw, {"CRUISE_BUTTONS": button})
