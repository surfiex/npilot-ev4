import binascii
import copy
import math
import time
from collections.abc import Mapping
from typing import Any
import numpy as np

from opendbc.car import CanBusBase, DT_CTRL, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.hyundai.values import CAR, HyundaiFlags

ACC_CONTROL_DT = 1.0 / 50.0
EMERGENCY_STEERING_ALERTS = (11, 12, 13, 14, 15, 21, 22, 23, 24, 25, 26)
BLINK_HOLD_CROSS_NEAR_M = 1.0
BLINK_HOLD_CROSS_JUMP_M = 1.5
BLINK_HOLD_RELEASE_PROGRESS = 0.6
HAZARD_REQUEST_BIT_1EA = 104  # ADRV_0x1ea byte 13 bit 0 (ccNC / EV4 exterior hazard request)


def _set_canfd_raw_bit(msg: tuple[int, bytes, int], bit: int, value: int) -> tuple[int, bytes, int]:
  addr, raw, bus = msg
  byte_idx = bit >> 3
  if len(raw) <= byte_idx or len(raw) < 3:
    return msg
  dat = bytearray(raw)
  mask = 1 << (bit & 7)
  if value:
    dat[byte_idx] |= mask
  else:
    dat[byte_idx] &= (~mask & 0xFF)
  crc = hkg_can_fd_checksum(addr, None, dat)
  dat[0] = crc & 0xFF
  dat[1] = (crc >> 8) & 0xFF
  return addr, bytes(dat), bus


def _set_canfd_raw_byte(msg: tuple[int, bytes, int], byte_idx: int, value: int) -> tuple[int, bytes, int]:
  addr, raw, bus = msg
  if len(raw) <= byte_idx or len(raw) < 3:
    return msg
  dat = bytearray(raw)
  dat[byte_idx] = value & 0xFF
  crc = hkg_can_fd_checksum(addr, None, dat)
  dat[0] = crc & 0xFF
  dat[1] = (crc >> 8) & 0xFF
  return addr, bytes(dat), bus


def longitudinal_interlock_active(CS) -> bool:
  return bool(CS.out.brakeHoldActive or CS.out.parkingBrake)


class CanBus(CanBusBase):
  def __init__(self, CP, fingerprint=None, lka_steering=None, camera_scc=None) -> None:
    super().__init__(CP, fingerprint)

    if lka_steering is None:
      lka_steering = bool(CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG.value) if CP is not None else False

    if camera_scc is None:
      if CP is not None:
        camera_scc = bool(CP.flags & HyundaiFlags.CANFD_CAMERA_SCC.value) or getattr(CP, "sccBus", 0) == 2
      elif fingerprint is not None:
        camera_scc = (0x1a0 in fingerprint.get(2 + self.offset, {}) and
                      any(a in fingerprint.get(0 + self.offset, {}) for a in (0x35, 0x100, 0x105, 0xea)))
      else:
        camera_scc = False

    # On Camera-SCC (SCC2) harnesses, powertrain/ECAN is always on bus 0 even on HDA2 cars.
    self._a, self._e = 1, 0
    if lka_steering and not camera_scc:
      self._a, self._e = 0, 1

    self._a += self.offset
    self._e += self.offset
    self._cam = 2 + self.offset

  @property
  def ECAN(self):
    return self._e

  @property
  def ACAN(self):
    return self._a

  @property
  def CAM(self):
    return self._cam


_TEMPLATE_META_CACHE: dict[tuple[int, int | str], tuple[Any, list[Any], list[Any], bool]] = {}
_set_value_fn = None


def _get_set_value():
  global _set_value_fn
  if _set_value_fn is None:
    from opendbc.can.packer import set_value
    _set_value_fn = set_value
  return _set_value_fn


def _get_template_meta(dbc, name_or_addr):
  key = (id(dbc), name_or_addr)
  cached = _TEMPLATE_META_CACHE.get(key)
  if cached is not None:
    return cached
  msg = dbc.addr_to_msg.get(name_or_addr) if isinstance(name_or_addr, int) else dbc.name_to_msg.get(name_or_addr)
  if msg is None:
    return None
  counter_sigs = [s for s in msg.sigs.values() if s.type == 1 or s.name == "COUNTER"]
  checksum_sigs = [s for s in msg.sigs.values() if s.calc_checksum]
  has_named_checksum = "CHECKSUM" in msg.sigs
  meta = (msg, counter_sigs, checksum_sigs, has_named_checksum)
  _TEMPLATE_META_CACHE[key] = meta
  return meta


def pack_from_rx_template(packer, name_or_addr, bus: int, raw_dat: bytes | bytearray | None, updates: Mapping[str, float]):
  """Pack updates onto a validated RX frame buffer so all unnamed OEM bits remain intact."""
  set_value = _get_set_value()
  meta = _get_template_meta(packer.dbc, name_or_addr)
  if meta is None:
    return 0, b'', bus
  msg, counter_sigs, checksum_sigs, has_named_checksum = meta
  if raw_dat is None or len(raw_dat) != msg.size:
    return packer.make_can_msg(name_or_addr, bus, updates)

  dat = bytearray(raw_dat)
  counter_set = False
  for name, value in updates.items():
    sig = msg.sigs.get(name)
    if sig is None:
      continue
    ival = int(math.floor((value - sig.offset) / sig.factor + 0.5))
    if ival < 0:
      ival = (1 << sig.size) + ival
    set_value(dat, sig, ival)
    if sig.type == 1 or sig.name == "COUNTER":
      counter_set = True

  if counter_set:
    packer.counters[msg.address] = sum(s.get_raw_value(dat) << s.counter_shift for s in counter_sigs)
  elif counter_sigs:
    if msg.address not in packer.counters:
      rx_cnt = sum(s.get_raw_value(dat) << s.counter_shift for s in counter_sigs)
      counter = rx_cnt
    else:
      counter = packer.counters[msg.address]
    for sig in counter_sigs:
      set_value(dat, sig, counter >> sig.counter_shift)
    packer.counters[msg.address] = (counter + 1) % (counter_sigs[0].max_counter + 1)

  checksum_updated = False
  for sig in checksum_sigs:
    set_value(dat, sig, sig.calc_checksum(msg.address, sig, dat))
    checksum_updated = True
  if not checksum_updated and has_named_checksum:
    set_value(dat, msg.sigs["CHECKSUM"], hkg_can_fd_checksum(msg.address, None, dat))

  return msg.address, bytes(dat), bus


def create_steering_messages_camera_scc(frame, packer, CP, CAN, CC, apply_steer_req, apply_torque, CS,
                                        apply_angle=0.0, max_torque=0, angle_control=False):
  emergency_steering = CS.ccnc_0x161 is not None and CS.ccnc_0x161.get("ALERTS_1", 0) in EMERGENCY_STEERING_ALERTS

  ret = []
  if CS.mdps is not None:
    mdps_updates = {}
    if angle_control:
      if CS.lfa_alt is not None:
        mdps_updates["MDPS_ADASAciActvSta_Lv2"] = CS.lfa_alt["ADAS_ActvACILvl2Sta"]
    else:
      if CS.lfa is not None:
        mdps_updates["MDPS_LkaToiActvSta"] = 1 if CS.lfa["ActToiSta"] == 1 else 0

    if frame % 1000 < 40:
      mdps_updates["MDPS_StrTqSnsrVal"] = CS.mdps["MDPS_StrTqSnsrVal"] + 220
    ret.append(pack_from_rx_template(packer, "MDPS", CAN.CAM, CS.mdps_raw, mdps_updates))

  if angle_control:
    if CS.lfa_alt is not None:
      lfa_alt_updates = {}
      if not emergency_steering:
        lfa_alt_updates["ADAS_ActvACILvl2Sta"] = 2 if apply_steer_req else 1
        lfa_alt_updates["ADAS_StrAnglReqVal"] = float(apply_angle)
        lfa_alt_updates["ADAS_ACIAnglTqRedcGainVal"] = (float(max_torque) * 0.004) if apply_steer_req else 0.0
      ret.append(pack_from_rx_template(packer, "LFA_ALT", CAN.ECAN, CS.lfa_alt_raw, lfa_alt_updates))

    if CS.lfa is not None:
      lfa_updates = {}
      clean_ev4_lfa_fault = False
      if not emergency_steering:
        lfa_updates = {
          "LKA_OptUsmSta": 0,
          "LKA_RcgSta": 3 if CC.latActive else 0,
          "LKA_SysIndReq": 2 if CC.latActive else 1,
          "StrTqReqVal": -1024,
          "ActToiSta": 0,
          "LKA_SysWrn": 0,
          "LKA_UsmMod": 0,
        }
        # On EV4 angle-control, FR_CMR latches C2239-86 (LKA_SysIndReq=4, LKA_SysWrn=15) and shifts
        # residual bytes 9/10/12 (0x82/0x04/0x04 -> 0x83/0x10/0x10); restore clean standby values.
        if (CP.carFingerprint == CAR.KIA_EV4
            and not bool(CS.out.steerFaultPermanent)
            and (int(CS.lfa.get("LKA_SysIndReq", 0)) == 4 or int(CS.lfa.get("LKA_SysWrn", 0)) == 15)):
          lfa_updates["LKA_OnOffEquip2Sta"] = 2
          lfa_updates["Info_PedtrnDst"] = 1
          clean_ev4_lfa_fault = True
      msg_lfa = pack_from_rx_template(packer, "LFA", CAN.ECAN, CS.lfa_raw, lfa_updates)
      if clean_ev4_lfa_fault and len(msg_lfa[1]) > 12 and msg_lfa[1][12] == 0x10:
        msg_lfa = _set_canfd_raw_byte(msg_lfa, 12, 0x04)
      ret.append(msg_lfa)
  elif CS.lfa is not None:
    lfa_updates = {
      "LKA_OptUsmSta": 2,
      "LKA_SysIndReq": 2 if apply_steer_req else 1,
      "StrTqReqVal": apply_torque,
      "ActToiSta": 1 if apply_steer_req else 0,
      "LKA_SysWrn": 0,
      "LKA_UsmMod": 0,
      "LKA_RcgSta": 0,
      "Damping_Gain": 0 if apply_steer_req else 100,
    }
    ret.append(pack_from_rx_template(packer, "LFA", CAN.ECAN, CS.lfa_raw, lfa_updates))

  return ret


def create_steering_messages(packer, CP, CAN, enabled, lat_active, apply_torque,
                             apply_angle=0.0, max_torque=0, angle_control=False):
  if angle_control:
    values = {
      "LKA_OptUsmSta": 0,
      "LKA_SysIndReq": 2 if enabled else 1,
      "StrTqReqVal": 0,
      "LKA_SysWrn": 0,
      "ActToiSta": 0,
      "LKA_UsmMod": 0,
      "LKA_RcgSta": 3 if lat_active else 0,
      "Damping_Gain": 9,
      "LKAS_ANGLE_ACTIVE": 2 if lat_active else 1,
      "ADAS_StrAnglReqVal": float(apply_angle),
      "ADAS_ACIAnglTqRedcGainVal": (float(max_torque) * 0.004) if lat_active else 0.0,
    }
  else:
    values = {
      "LKA_OptUsmSta": 2,
      "LKA_SysIndReq": 2 if enabled else 1,
      "StrTqReqVal": apply_torque,
      "LKA_SysWrn": 0,
      "ActToiSta": 1 if lat_active else 0,
      "LKA_UsmMod": 0,  # hide LKAS settings
      "LKA_RcgSta": 0,
      "Damping_Gain": 100,
    }

  ret = []
  if CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG:
    lkas_msg = "LKAS_ALT" if CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG_ALT else "LKAS"
    if CP.openpilotLongitudinalControl:
      lfa_values = {k: v for k, v in values.items() if k not in ("LKAS_ANGLE_ACTIVE", "ADAS_StrAnglReqVal", "ADAS_ACIAnglTqRedcGainVal")}
      ret.append(packer.make_can_msg("LFA", CAN.ECAN, lfa_values))
    if not (CP.flags & HyundaiFlags.CANFD_CAMERA_SCC):
      ret.append(packer.make_can_msg(lkas_msg, CAN.ACAN, values))
  else:
    lfa_values = {k: v for k, v in values.items() if k not in ("LKAS_ANGLE_ACTIVE", "ADAS_StrAnglReqVal", "ADAS_ACIAnglTqRedcGainVal")}
    ret.append(packer.make_can_msg("LFA", CAN.ECAN, lfa_values))

  return ret


def create_suppress_lfa(packer, CAN, lfa_block_msg, lka_steering_alt):
  if lfa_block_msg is None:
    return None
  suppress_msg = "CAM_0x362" if lka_steering_alt else "CAM_0x2a4"
  msg_bytes = 32 if lka_steering_alt else 24

  values = {f"BYTE{i}": lfa_block_msg[f"BYTE{i}"] for i in range(3, msg_bytes) if i != 7}
  values["COUNTER"] = lfa_block_msg["COUNTER"]
  values["SET_ME_0"] = 0
  values["SET_ME_0_2"] = 0
  values["LEFT_LANE_LINE"] = 0
  values["RIGHT_LANE_LINE"] = 0
  return packer.make_can_msg(suppress_msg, CAN.ACAN, values)


def create_buttons(packer, CP, CAN, cnt, btn):
  values = {
    "COUNTER": cnt,
    "SET_ME_1": 1,
    "CRUISE_BUTTONS": btn,
  }

  bus = CAN.ECAN if (CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG and not (CP.flags & HyundaiFlags.CANFD_CAMERA_SCC)) else CAN.CAM
  return packer.make_can_msg("CRUISE_BUTTONS", bus, values)


def create_acc_cancel(packer, CP, CAN, cruise_info_copy, raw_dat=None):
  if not cruise_info_copy:
    return None
  updates = {
    "ACCMode": 4,
    "aReqRaw": 0.0,
    "aReqValue": 0.0,
  }
  if raw_dat is not None:
    return pack_from_rx_template(packer, "SCC_CONTROL", CAN.ECAN, raw_dat, updates)
  values = copy.copy(cruise_info_copy)
  values.update(updates)
  return packer.make_can_msg("SCC_CONTROL", CAN.ECAN, values)


def create_lfahda_cluster(packer, CAN, enabled, CS=None, lat_active=None):
  if lat_active is None:
    lat_active = enabled
  updates = {
    "HDA_CntrlModSta": 2 if enabled else 0,
    "HDA_LFA_SymSta": 2 if lat_active else 0,
    # Suppress stock camera LFA/HDA hands-off popups & chimes (e.g. HDA_InfoPUDis=6, HDA_LFA_WrnSnd=1)
    "HDA_InfoPUDis": 0,
    "HDA_InfoPUDis1": 0,
    "HDA_LFA_WrnSnd": 0,
    "HDA_TDMRMDclReq": 0,
  }
  if CS is not None:
    if CS.lfahda_cluster is not None:
      return pack_from_rx_template(packer, "LFAHDA_CLUSTER", CAN.ECAN, CS.lfahda_cluster_raw, updates)
    if CS.CP.flags & HyundaiFlags.CANFD_CAMERA_SCC:
      return None

  updates["HDA_OptUsmSta"] = 2
  updates["LFA_OptUsmSta"] = 2
  return packer.make_can_msg("LFAHDA_CLUSTER", CAN.ECAN, updates)


def _display_lead(radar_state):
  if radar_state is None:
    return None
  leads = (getattr(radar_state, name, None) for name in ("leadOne", "leadTwo"))
  return min(
    (lead for lead in leads
     if lead is not None and getattr(lead, "present", getattr(lead, "status", False)) and lead.dRel > 0
     and all(math.isfinite(v) for v in (lead.dRel, lead.yRel, lead.vRel))),
    key=lambda lead: lead.dRel,
    default=None,
  )


def _display_lead_lateral(lead, model_v2):
  lateral = -lead.yRel
  position = getattr(model_v2, "position", None) if model_v2 is not None else None
  if position is not None:
    x, y = position.x, position.y
    if (len(x) >= 2 and len(x) == len(y)
        and all(math.isfinite(v) for v in x) and all(math.isfinite(v) for v in y)
        and all(x[i] > x[i - 1] for i in range(1, len(x)))):
      lateral -= float(np.interp(lead.dRel, x, y))
  return lateral


def _stock_auto_regen_pass_enabled() -> bool:
  try:
    from openpilot.selfdrive.controls.ntune import ntune_scc_get
    return bool(float(ntune_scc_get('stockAutoRegenPass')) >= 0.5)
  except Exception:
    return True


def _ev4_cluster_visual_enabled() -> bool:
  try:
    from openpilot.selfdrive.controls.ntune import ntune_common_get
    return bool(float(ntune_common_get('ev4ClusterVisual')) >= 0.5)
  except Exception:
    return True


_USE_LANELINES_CACHE = {"ts": 0.0, "val": False}


def _use_lanelines_cached() -> bool:
  now = time.monotonic()
  if now - _USE_LANELINES_CACHE["ts"] >= 1.0:
    _USE_LANELINES_CACHE["ts"] = now
    try:
      from openpilot.common.params import Params
      _USE_LANELINES_CACHE["val"] = bool(Params().get_bool("UseLanelines"))
    except Exception:
      _USE_LANELINES_CACHE["val"] = False
  return _USE_LANELINES_CACHE["val"]


def create_acc_control_scc2(packer, CAN, enabled, accel_value_last, accel, stopping, gas_override, set_speed, hud_control, CS, decel_assist=False):
  if CS.scc_control is None:
    return None, accel_value_last

  interlock = longitudinal_interlock_active(CS)
  paddle_blocked = bool(getattr(CS, "paddle_button", 0) > 0 or getattr(CS, "paddle_hold_frames", 0) > 0)
  decel_assist_active = bool(
    decel_assist and not enabled and CS.out.cruiseState.available and not interlock and not paddle_blocked
    and CS.out.canValid and CS.out.gearShifter == structs.CarState.GearShifter.drive
    and not CS.out.gasPressed and not CS.out.brakePressed and not CS.out.regenBraking
  )
  acc_enabled = bool((enabled or decel_assist_active) and CS.out.cruiseState.available and not interlock and not paddle_blocked)
  if not acc_enabled and _stock_auto_regen_pass_enabled():
    updates = {
      "ACCMode": 0,
      "MainMode_ACC": 0,
      "StopReq": 0,
      "aReqValue": 0.0,
      "aReqRaw": 0.0,
      "AccelLimitBandUpper": 0.0,
      "AccelLimitBandLower": 0.0,
    }
    return pack_from_rx_template(packer, "SCC_CONTROL", CAN.ECAN, CS.scc_control_raw, updates), 0.0

  if decel_assist_active:
    gas_override = False
  acc_mode = 0 if not acc_enabled else (2 if gas_override else 1)

  jerk_u = 2.0 if stopping else 3.0
  jerk_l = float(np.clip(max(1.2, -accel * 1.2), 1.0, 5.0)) if accel < 0 else 1.2

  if not acc_enabled or gas_override:
    a_val, a_raw = 0.0, 0.0
  elif decel_assist_active:
    a_raw = min(0.0, float(accel))
    a_val = min(0.0, float(np.clip(a_raw, accel_value_last - jerk_l * ACC_CONTROL_DT, accel_value_last + jerk_u * ACC_CONTROL_DT)))
  else:
    a_raw = float(accel)
    a_val = float(np.clip(a_raw, accel_value_last - jerk_l * ACC_CONTROL_DT, accel_value_last + jerk_u * ACC_CONTROL_DT))

  blocked = (not CS.out.canValid or CS.out.brakePressed or CS.out.gasPressed or
             CS.out.gearShifter != structs.CarState.GearShifter.drive or interlock)
  ev4_rollback = bool(getattr(CS, "ev4_rollback_confirmed", False))
  if acc_mode == 1 and not blocked and stopping and not (CS.canfd_scc_hold or CS.out.standstill):
    if CS.out.vEgo >= 0.15:
      # Maintain a firm low-speed stopping deceleration floor so EV4 IEB never creeps past the stop point
      a_raw = min(a_raw, -0.60)
      a_val = min(0.0, float(np.clip(a_raw, accel_value_last - jerk_l * ACC_CONTROL_DT, accel_value_last + jerk_u * ACC_CONTROL_DT)))
    elif CS.out.vEgo > 0.05:
      # Gentle -0.15 m/s^2 final stop taper right before standstill so IEB settles without jolt or creep
      a_raw = min(a_raw, -0.15)
      a_val = min(0.0, float(np.clip(a_raw, accel_value_last - jerk_l * ACC_CONTROL_DT, accel_value_last + jerk_u * ACC_CONTROL_DT)))
  stop_req = 1 if (acc_mode == 1 and not blocked and stopping and CS.out.vEgo < 0.65 and a_raw <= 0.0) else 0
  if blocked or acc_mode != 1:
    stop_req = 0
    if not acc_enabled or gas_override:
      a_raw, a_val = 0.0, 0.0
  elif stop_req == 1 and ev4_rollback:
    # EV4 confirmed 2-sample reverse wheel rollback on a grade: reinforce braking smoothly instead of zeroing aReq
    a_raw = min(a_raw, -0.50)
    a_val = min(0.0, float(np.clip(a_raw, accel_value_last - jerk_l * ACC_CONTROL_DT, accel_value_last + min(jerk_u, 0.5) * ACC_CONTROL_DT)))
  elif stop_req == 1 and (CS.canfd_scc_hold or CS.out.standstill):
    a_raw, a_val = 0.0, 0.0
    jerk_u = min(jerk_u, 1.0)

  lead = _display_lead(getattr(CS, "radar_state", None))
  model_v2 = getattr(CS, "model_v2", None)
  obj_dist, obj_lat, obj_rel_spd, obj_sta = 204.6, 0.0, 239.4, 0
  if lead is not None:
    obj_dist = float(np.clip(lead.dRel, 0.1, 204.5))
    obj_lat = float(np.clip(_display_lead_lateral(lead, model_v2), -45.6, 5.5))
    obj_rel_spd = float(np.clip(lead.vRel, -170.0, 239.3))
    obj_sta = 1 if lead.vRel > 0.3 else 2
  elif (
    acc_mode == 1
    and not decel_assist_active
    and stop_req == 1
    and not blocked
    and not getattr(CS.out, "brakeHoldActive", False)
    and not getattr(CS.out, "parkingBrake", False)
  ):
    # CAN-FD Camera-SCC virtual signal-stop object (strictly outgoing CAN fields; never creates synthetic radar/MPC tracks):
    # when stopping cleanly at a red light / empty stop point (<=0.7 m/s, all wheels <=0.7 m/s, no lead),
    # advertise a stationary 3.0 m controllable object so stock IEB/SCC holds firmly without creeping.
    whls = getattr(CS.out, "wheelSpeeds", None)
    speed_vals = [float(CS.out.vEgo), float(getattr(CS.out, "vEgoRaw", CS.out.vEgo))]
    if whls is not None:
      speed_vals.extend(float(getattr(whls, w, 0.0)) for w in ("fl", "fr", "rl", "rr"))
    if all(math.isfinite(s) for s in speed_vals) and max(abs(s) for s in speed_vals) <= 0.7:
      obj_dist = 3.0
      obj_lat = 0.0
      obj_rel_spd = -max(0.0, float(CS.out.vEgo))
      obj_sta = 2
  if stop_req == 1 and acc_mode == 1 and obj_sta in (0, 1):
    obj_sta = 2

  info_display = CS.scc_control.get("InfoDisplay", 0)
  if info_display != 5:
    info_display = 4 if (not interlock and stopping and CS.out.standstill) else 0

  if decel_assist_active:
    v_set_dis = CS.out.vEgoCluster * (CV.MS_TO_KPH if CS.is_metric else CV.MS_TO_MPH)
  else:
    v_set_dis = set_speed

  updates = {
    "ACCMode": acc_mode,
    "MainMode_ACC": 1,
    "StopReq": stop_req,
    "aReqValue": a_val,
    "aReqRaw": a_raw,
    "VSetDis": float(np.clip(round(v_set_dis), 0, 255)),
    "JerkLowerLimit": jerk_l if acc_enabled else 1.0,
    "JerkUpperLimit": jerk_u,
    "DISTANCE_SETTING": int(np.clip(hud_control.leadDistanceBars, 1, 4)),
    "DriveMode": 0,
    "ACC_ObjDist": obj_dist,
    "ACC_ObjLatPos": obj_lat,
    "ACC_ObjRelSpd": obj_rel_spd,
    "SCC_ObjSta": obj_sta,
    "DriverAlert": 0,
    "TARGET_DISTANCE": float(np.clip((CS.out.vEgo + 4.0) if math.isfinite(CS.out.vEgo) else 4.0, 0.1, 204.5)),
    "InfoDisplay": info_display,
    "TakeOverReq": 0,
    "SysFailState": 0,
    "AccelLimitBandUpper": 0.0,
    "AccelLimitBandLower": 0.20 if acc_mode == 1 else 0.0,
    "ZEROS_7": 0,
  }

  return pack_from_rx_template(packer, "SCC_CONTROL", CAN.ECAN, CS.scc_control_raw, updates), a_val


def create_acc_control(packer, CAN, enabled, accel_last, accel, stopping, gas_override, set_speed, hud_control):
  jerk = 5
  jn = jerk / 50
  if not enabled or gas_override:
    a_val, a_raw = 0, 0
  else:
    a_raw = accel
    a_val = np.clip(accel, accel_last - jn, accel_last + jn)

  values = {
    "ACCMode": 0 if not enabled else (2 if gas_override else 1),
    "MainMode_ACC": 1,
    "StopReq": 1 if stopping else 0,
    "aReqValue": a_val,
    "aReqRaw": a_raw,
    "VSetDis": set_speed,
    "JerkLowerLimit": jerk if enabled else 1,
    "JerkUpperLimit": 3.0,
    "ACC_ObjDist": 1,
    "NSCCOper": 0,
    "NSCCOnOff": 2,
    "DriveMode": 0,
    "ACC_ObjLatPos": -10.0,
    "DISTANCE_SETTING": int(np.clip(hud_control.leadDistanceBars, 1, 4)),
    "InfoDisplay": 4 if stopping else 0,
    "ZEROS_7": 0,
  }

  return packer.make_can_msg("SCC_CONTROL", CAN.ECAN, values)


def create_tcs_messages(packer, CAN, CS):
  if CS.tcs is None:
    return []
  updates = {
    "DriverBraking": 0,
    "NEW_SIGNAL_20": 0,
    "NEW_SIGNAL_11": 0,
    "DriverBrakingLowSens": 0,
    "NEW_SIGNAL_1": 0 if CS.tcs["ACC_REQ"] == 1 else 1,
  }
  return [pack_from_rx_template(packer, "TCS", CAN.CAM, CS.tcs_raw, updates)]


def create_alt2_adas_button_request(packer, CAN, frame, CC, CS, stopping, keep_stock_scc_main=False, long_engaged=None):
  source = CS.cruise_buttons_alt2
  lfa_button = 0
  cruise_button = 0
  cruise_active = bool(CC.enabled) if long_engaged is None else bool(long_engaged)
  driver_pressed = source["LFA_BTN"] != 0 or source["CRUISE_BUTTONS"] != 0
  if not driver_pressed:
    lfa_off = CS.lfahda_cluster is not None and CS.lfahda_cluster["HDA_LFA_SymSta"] == 0
    if lfa_off and 0 < frame % 200 < 12:
      lfa_button = 1

    if (cruise_active or keep_stock_scc_main) and not longitudinal_interlock_active(CS) and not lfa_button:
      scc_pulse = 20 < frame % 200 <= 26 and CS.out.vEgo > 3.0
      if not CS.MainMode_ACC:
        cruise_button = 8 if scc_pulse else 0
      elif cruise_active and CS.ACCMode in (0, 4):
        cruise_button = 2 if scc_pulse else 0
      elif cruise_active and CS.scc_control is not None and CS.scc_control["InfoDisplay"] == 4 and not stopping:
        cruise_button = 2 if 10 < frame % 30 <= 16 else 0

  address, data, bus = packer.make_can_msg(
    "CRUISE_BUTTONS_ALT2", CAN.CAM,
    {"LFA_BTN": lfa_button, "CRUISE_BUTTONS": cruise_button},
  )
  data = bytearray(data)
  data[:2] = hkg_can_fd_checksum(address, None, data).to_bytes(2, "little")
  return address, bytes(data), bus


def _get_desire(md):
  if md is not None and hasattr(md, "meta") and hasattr(md.meta, "desire"):
    return int(md.meta.desire.raw)
  return 0


def _blink_hold_change(md, desire, state):
  if desire not in (3, 4):
    state.update(crossed=False, released=False, y_min=None)
    return 0
  if state.get("released"):
    return 0
  lines = getattr(md, "laneLines", None) if md is not None else None
  if lines is not None and len(lines) >= 3 and len(lines[1].y) and len(lines[2].y):
    target, other = (1, 2) if desire == 3 else (2, 1)
    y_target, y_other = float(lines[target].y[0]), float(lines[other].y[0])
    y_min = abs(y_target) if state.get("y_min") is None else min(state["y_min"], abs(y_target))
    state["y_min"] = y_min
    if not state.get("crossed") and y_min < BLINK_HOLD_CROSS_NEAR_M and abs(y_target) - y_min > BLINK_HOLD_CROSS_JUMP_M:
      state["crossed"] = True
    lane_width = abs(y_target) + abs(y_other)
    if state.get("crossed") and abs(y_other) >= (BLINK_HOLD_RELEASE_PROGRESS - 0.5) * lane_width:
      state["released"] = True
      return 0
  return desire


def _encode_ccnc_0x161_curvature(steering_angle_deg: float, lat_active: bool, desire: int) -> int:
  """Encode 5-bit signed LANELINE_CURVATURE (factor=1, offset=15) so raw=(dir<<4)|curv_4bit."""
  if desire == 1:
    return 30  # raw = 15 (left turn max)
  if desire == 2:
    return 14  # raw = 31 (dir=1, curv=15)
  if not lat_active:
    return 15  # raw = 0 (straight / inactive)
  curvature = int(round(steering_angle_deg / 3.0))
  if curvature == 0:
    return 15  # raw = 0
  if curvature > 0:
    return 15 + min(curvature, 15)  # raw = 1..15
  mag = min(abs(curvature), 15)
  return mag - 2  # raw = 16..30 -> (1 << 4) | (mag - 1)


def _fresh_cluster_template(
  CS,
  addr: int,
  template: Mapping[str, Any] | None,
  raw: bytes | None,
  mono: float,
  now_mono: float,
  *,
  cam_bus: int | None = None,
  max_age_s: float = 0.12,
) -> bool:
  if template is None or raw is None or len(raw) != 32 or mono <= 0.0 or not (0.0 <= (now_mono - mono) <= max_age_s):
    return False
  cp_cam = getattr(CS, "cp_cam", None)
  if cp_cam is not None:
    if cam_bus is not None and hasattr(cp_cam, "bus") and cp_cam.bus != cam_bus:
      return False
    if getattr(cp_cam, "bus_timeout", False):
      return False
    vl = getattr(cp_cam, "vl", None)
    if isinstance(vl, dict) and addr in vl and template is not vl[addr]:
      return False
    msg_states = getattr(cp_cam, "message_states", None)
    if isinstance(msg_states, dict):
      st = msg_states.get(addr)
      if st is None or getattr(st, "ignore_checksum", False) or getattr(st, "ignore_counter", False):
        return False
      ts = getattr(st, "timestamps", None)
      if ts is not None:
        if not ts:
          return False
        stamp = ts[-1]
        last_upd = getattr(cp_cam, "_last_update_nanos", stamp)
        if stamp <= 0 or last_upd < stamp or stamp != max(ts) or ts.count(stamp) != 1:
          return False
  return True


def _ev4_cluster_corner_leads(
  CP,
  CS,
  display_lead,
  model_v2=None,
  *,
  cam_bus: int | None = None,
  now_mono: float | None = None,
) -> dict[str, tuple[float, float]]:
  """Read-only display helper: fill empty EV4 ccNC 0x162/0x1EA LF/RF slots from verified Bus-1 0x235..0x248 corner radar."""
  if (
    getattr(CP, "carFingerprint", None) != CAR.KIA_EV4
    or not getattr(CP, "openpilotLongitudinalControl", False)
    or getattr(CP, "notCar", False)
    or not bool(getattr(CS.out, "canValid", False))
    or getattr(CS.out, "gearShifter", None) != structs.CarState.GearShifter.drive
  ):
    return {}
  if CS.ccnc_0x162 is None or CS.adrv_0x1ea is None:
    return {}
  mgr = getattr(CS, "_ev4_adas_navi", None)
  multi = getattr(mgr, "multi_radar", None) if mgr is not None else None
  if multi is None or not hasattr(multi, "get_cluster_front_side_corners"):
    return {}

  radar = getattr(CS, "radar_state", None)
  if radar is not None:
    errs = getattr(radar, "radarErrors", None)
    if errs is not None and (
      getattr(errs, "canError", False)
      or getattr(errs, "radarFault", False)
      or getattr(errs, "wrongConfig", False)
      or getattr(errs, "radarUnavailableTemporary", False)
    ):
      return {}

  now = time.monotonic() if now_mono is None else float(now_mono)
  if not (
    _fresh_cluster_template(
      CS, 0x162, CS.ccnc_0x162, getattr(CS, "ccnc_0x162_raw", None),
      float(getattr(CS, "ccnc_0x162_mono", 0.0) or 0.0), now, cam_bus=cam_bus,
    )
    and _fresh_cluster_template(
      CS, 0x1EA, CS.adrv_0x1ea, getattr(CS, "adrv_0x1ea_raw", None),
      float(getattr(CS, "adrv_0x1ea_mono", 0.0) or 0.0), now, cam_bus=cam_bus,
    )
  ):
    return {}

  chassis = getattr(mgr, "chassis", None)
  yaw_dps = 0.0
  if chassis is not None:
    ts_04a = float(getattr(chassis, "_ts_04a", 0.0) or 0.0)
    if ts_04a > 0.0 and 0.0 <= (now - ts_04a) <= 1.0:
      raw_yaw = float(getattr(chassis, "yaw_rate_dps", 0.0) or 0.0)
      if math.isfinite(raw_yaw):
        yaw_dps = raw_yaw
  front_d = float(display_lead.dRel) if (display_lead is not None and math.isfinite(display_lead.dRel)) else None
  # Ev4MultiRadarTracker y_rel and radarState lead.yRel share the +LEFT/-RIGHT body frame
  # (unlike _display_lead_lateral which negates yRel to Hyundai +RIGHT display sign).
  front_y = float(display_lead.yRel) if (display_lead is not None and math.isfinite(display_lead.yRel)) else None
  candidates = multi.get_cluster_front_side_corners(
    now,
    v_ego_ms=float(getattr(CS.out, "vEgo", 0.0) or 0.0),
    yaw_rate_dps=yaw_dps,
    front_lead_d_m=front_d,
    front_lead_y_m=front_y,
  )
  if not candidates:
    return {}

  stock_162 = CS.ccnc_0x162
  stock_1ea = CS.adrv_0x1ea
  filled: dict[str, tuple[float, float]] = {}
  for side, k162_st, k162_d, k162_lat in (
    ("LF", "LEAD_LEFT", "LEAD_LEFT_DISTANCE", "LEAD_LEFT_LATERAL"),
    ("RF", "LEAD_RIGHT", "LEAD_RIGHT_DISTANCE", "LEAD_RIGHT_LATERAL"),
  ):
    cand = candidates.get(side)
    if cand is None:
      continue
    # Require the side slot to be completely empty in BOTH paired stock templates (never overwrite stock tracks)
    if (
      stock_162.get(k162_st, 0) or stock_162.get(k162_d, 0) or stock_162.get(k162_lat, 0)
      or stock_1ea.get(f"{side}_DETECT", 0) or stock_1ea.get(f"{side}_DETECT_DISTANCE", 0) or stock_1ea.get(f"{side}_DETECT_LATERAL", 0)
    ):
      continue
    filled[side] = cand
  return filled


_LANE_VIS_STATE = {"left": True, "right": True}
_ATC_BLOCK_CACHE = {"t": 0.0, "left": False, "right": False}


def _lane_vis_hyst(side: str, model_v2) -> bool:
  """0.5 show / 0.4 hide hysteresis to stop cluster lane line flicker."""
  probs = getattr(model_v2, "laneLineProbs", None) if model_v2 is not None else None
  if probs is None or len(probs) < 3:
    _LANE_VIS_STATE[side] = True
    return True
  try:
    p = float(probs[1] if side == "left" else probs[2])
  except Exception:
    return True
  prev = _LANE_VIS_STATE.get(side, True)
  if prev and p < 0.4:
    prev = False
  elif not prev and p >= 0.5:
    prev = True
  _LANE_VIS_STATE[side] = prev
  return prev


def _is_lane_change_starting(model_v2) -> bool:
  """Illuminate cluster green target lane only during active laneChangeStarting."""
  if model_v2 is None:
    return True
  meta = getattr(model_v2, "meta", None)
  if meta is None or not hasattr(meta, "laneChangeState"):
    return True
  raw = meta.laneChangeState
  st = str(raw)
  if st in ("laneChangeStarting", "2"):
    return True
  if st in ("off", "preLaneChange", "laneChangeFinishing", "0", "1", "3"):
    return False
  try:
    return int(raw) == 2
  except (TypeError, ValueError):
    return False


def _atc_side_blocked_cached(side: str, CS=None) -> bool:
  import time as _t
  now = _t.monotonic()
  if (now - _ATC_BLOCK_CACHE["t"]) >= 0.2:
    _ATC_BLOCK_CACHE["t"] = now
    left_blk = False
    right_blk = False
    try:
      from opendbc.car.hyundai.spas import read_ev4_atc_status_shm
      st = read_ev4_atc_status_shm(max_age_s=0.6)
      if isinstance(st, dict):
        manual_reason = str(st.get("manual_blocked_reason") or "")
        atc_reason = str(st.get("blocked_reason") or "")
        if manual_reason:
          # Attribute manual lane-change block strictly to the driver's blinker side (never ATC's opposite side)
          if CS is not None and hasattr(CS, "out") and (bool(getattr(CS.out, "leftBlinker", False)) or bool(getattr(CS.out, "rightBlinker", False))):
            left_blk = bool(getattr(CS.out, "leftBlinker", False))
            right_blk = bool(getattr(CS.out, "rightBlinker", False))
          else:
            br = str(st.get("blinker_req") or "")
            if br == "left":
              left_blk = True
            elif br == "right":
              right_blk = True
            else:
              left_blk = any(tok in manual_reason for tok in ("좌측", "좌차로", "좌회전", "(좌)"))
              right_blk = any(tok in manual_reason for tok in ("우측", "우차로", "우회전", "(우)"))
        elif atc_reason:
          side_hint = ""
          for key in ("action", "overtake_stage"):
            val = str(st.get(key) or "")
            if val.endswith("_left"):
              side_hint = "left"
              break
            if val.endswith("_right") or (key == "overtake_stage" and val in ("returning_backoff", "manual_return")):
              side_hint = "right"
              break
          if not side_hint:
            br = str(st.get("blinker_req") or "")
            if br in ("left", "right"):
              side_hint = br
          if side_hint == "left":
            left_blk = True
          elif side_hint == "right":
            right_blk = True
          else:
            left_blk = any(tok in atc_reason for tok in ("좌측", "좌차로", "좌회전", "(좌)"))
            right_blk = any(tok in atc_reason for tok in ("우측", "우차로", "우회전", "(우)"))
    except Exception:
      pass
    _ATC_BLOCK_CACHE["left"] = left_blk
    _ATC_BLOCK_CACHE["right"] = right_blk
  return bool(_ATC_BLOCK_CACHE.get(side, False))


def create_ccnc_messages(CP, packer, CAN, frame, CC, CS, hud_control, left_lane_warning, right_lane_warning, stopping,
                         long_engaged=None, reverse_hazard: bool = False):
  ret = []
  if not (CP.flags & HyundaiFlags.CANFD_CAMERA_SCC):
    return ret
  try:
    from openpilot.selfdrive.controls.neokii.navi_controller import SpeedLimiter
    speed_limiter = SpeedLimiter.instance()
  except ImportError:
    speed_limiter = None

  cruise_enabled = bool(CC.enabled) if long_engaged is None else bool(long_engaged)
  mad_mode = bool(CP.pcmCruise and CP.openpilotLongitudinalControl)
  interlock = longitudinal_interlock_active(CS)
  radar_state = getattr(CS, "radar_state", None)
  model_v2 = getattr(CS, "model_v2", None)
  display_lead = _display_lead(radar_state)
  lead_visible = display_lead is not None or bool(hud_control.leadVisible)
  lead_distance = float(np.clip(display_lead.dRel, 0.1, 204.5)) if display_lead is not None else 0.0
  desire = _get_desire(model_v2)

  keep_stock_scc_main = (
    bool(CP.openpilotLongitudinalControl)
    and (cruise_enabled or not mad_mode)
    and CS.scc_control is not None and CS.lfahda_cluster is not None
    and CS.out.canValid and CS.out.gearShifter == structs.CarState.GearShifter.drive
    and math.isfinite(CS.out.vEgo) and CS.out.vEgo > 3.0 and not CS.out.brakePressed and not interlock
  )

  hda_cntrl_mod = CS.lfahda_cluster["HDA_CntrlModSta"] if CS.lfahda_cluster is not None else 0
  hda_lfa_sym = CS.lfahda_cluster["HDA_LFA_SymSta"] if CS.lfahda_cluster is not None else 0

  if frame % 2 == 0 and CS.out.canValid:
    if CS.cruise_buttons_alt2 is not None:
      ret.append(create_alt2_adas_button_request(
        packer, CAN, frame, CC, CS, stopping, keep_stock_scc_main=keep_stock_scc_main, long_engaged=cruise_enabled,
      ))
    elif frame >= 10 and CS.canfd_buttons is not None and (CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS):
      btn_updates = {"NORMAL_CRUISE_MAIN_BTN": 0}
      driver_pressed = (CS.canfd_buttons.get("LDA_BTN", 0) != 0 or
                        CS.canfd_buttons.get("CRUISE_BUTTONS", 0) != 0 or
                        CS.canfd_buttons.get("ADAPTIVE_CRUISE_MAIN_BTN", 0) != 0 or
                        CS.canfd_buttons.get("NORMAL_CRUISE_MAIN_BTN", 0) != 0)
      if not driver_pressed:
        if hda_lfa_sym == 0 and 0 < frame % 200 < 12:
          btn_updates["LDA_BTN"] = 1
        elif cruise_enabled and not interlock:
          if not CS.MainMode_ACC and 10 < frame % 200 <= 16 and CS.out.vEgo > 3.0:
            btn_updates["ADAPTIVE_CRUISE_MAIN_BTN"] = 1
          elif CS.ACCMode in (0, 4) and 10 < frame % 200 <= 16 and CS.out.vEgo > 3.0:
            btn_updates["CRUISE_BUTTONS"] = 2
          elif CS.scc_control is not None and CS.scc_control["InfoDisplay"] == 4 and 10 < frame % 30 <= 16 and not stopping:
            btn_updates["CRUISE_BUTTONS"] = 2
      ret.append(pack_from_rx_template(packer, "CRUISE_BUTTONS_ALT", CAN.CAM, CS.canfd_buttons_raw, btn_updates))

  if frame % 5 == 0:
    lat_active = bool(CC.latActive)
    main_enabled = bool(CS.out.cruiseState.available)
    show_cruise_standby = main_enabled and not mad_mode
    lat_icon = lat_active or (
      bool(CC.enabled)
      and not bool(getattr(CS.out, "steerFaultTemporary", False))
      and not bool(getattr(CS.out, "steerFaultPermanent", False))
    )
    nav_active = bool((speed_limiter is not None and speed_limiter.get_active()) or CS.out.exState.navSpeedLimit > 0)

    stock_162_pre = CS.ccnc_0x162 if isinstance(getattr(CS, "ccnc_0x162", None), dict) else {}
    real_sensor_or_aeb_fault = any(
      stock_162_pre.get(k, 0) != 0 for k in ("FAULT_FSS", "FAULT_FCA", "FAULT_SCC", "FAULT_ESS")
    )
    scc_ctrl_pre = getattr(CS, "scc_control", None)
    scc_fail_pre = (scc_ctrl_pre.get("SysFailState", 0) != 0) if isinstance(scc_ctrl_pre, dict) else False
    # On EV4 angle-control, stock camera latches harmless FAULT_LSS=1 + LKA_ICON=1 (orange) 0.7s after engage
    # while MDPS/SCC/sensors report zero faults. Mask both FAULT_LSS=1 (0x162) and its paired orange LKA_ICON=1
    # (0x161) under the exact same strict hardware-healthy guard; preserve FAULT_LSS>=2 and all real faults.
    ev4_mask_false_lss = (
      CP.carFingerprint == CAR.KIA_EV4
      and stock_162_pre.get("FAULT_LSS", 0) == 1
      and not (real_sensor_or_aeb_fault or scc_fail_pre or bool(CS.out.steerFaultPermanent))
    )

    if CS.ccnc_0x161 is not None and CS.ccnc_0x161.get("ALERTS_1", 0) not in EMERGENCY_STEERING_ALERTS:
      stock_161 = CS.ccnc_0x161
      set_speed_units = hud_control.setSpeed * (CV.MS_TO_KPH if CS.is_metric else CV.MS_TO_MPH)
      u161 = {
        "SETSPEED": 3 if cruise_enabled else (1 if show_cruise_standby else 0),
        "SETSPEED_HUD": 3 if cruise_enabled else (1 if show_cruise_standby else 0),
        "SETSPEED_SPEED": int(np.clip(round(set_speed_units), 0, 255)) if (cruise_enabled or show_cruise_standby) else 0,
        "DISTANCE": int(np.clip(hud_control.leadDistanceBars, 1, 4)),
        "DISTANCE_LEAD": 2 if (cruise_enabled and lead_visible) else (1 if (show_cruise_standby and lead_visible) else 0),
        "DISTANCE_CAR": 2 if cruise_enabled else (1 if show_cruise_standby else 0),
        "DISTANCE_SPACING": 1 if cruise_enabled else 0,
        "TARGET": 1 if (lead_visible and cruise_enabled) else 0,
        "TARGET_DISTANCE": lead_distance,
        "BACKGROUND": 6 if (lat_active and desire in (1, 2)) else (1 if (cruise_enabled or lat_icon) else 7),
        "CENTERLINE": 1 if hda_cntrl_mod > 0 else 0,
        "CAR_CIRCLE": 1 if cruise_enabled else 0,
        "NAV_ICON": 2 if (nav_active and cruise_enabled) else (1 if (show_cruise_standby and nav_active) else 0),
        "HDA_ICON": 2 if cruise_enabled else (1 if show_cruise_standby else 0),
        "LFA_ICON": 2 if lat_icon else (1 if main_enabled else 0),
        "LKA_ICON": (
          1
          if (stock_161.get("LKA_ICON", 0) == 1 and not ev4_mask_false_lss)
          else (4 if lat_icon else (3 if main_enabled else 0))
        ),
        "FCA_ALT_ICON": 0,
        "LANELINE_CURVATURE": _encode_ccnc_0x161_curvature(CS.out.steeringAngleDeg, lat_active, desire),
        "LCA_LEFT_ARROW": 2 if CS.out.leftBlinker else 0,
        "LCA_RIGHT_ARROW": 2 if CS.out.rightBlinker else 0,
        "LCA_LEFT_ICON": (
          1 if (CS.out.leftBlindspot or _atc_side_blocked_cached("left", CS)) else 2
        ) if lat_icon else 0,
        "LCA_RIGHT_ICON": (
          1 if (CS.out.rightBlindspot or _atc_side_blocked_cached("right", CS)) else 2
        ) if lat_icon else 0,
        "LANE_LEFT": 1 if (desire == 1 or (desire == 3 and _is_lane_change_starting(model_v2))) else 0,
        "LANE_RIGHT": 1 if (desire == 2 or (desire == 4 and _is_lane_change_starting(model_v2))) else 0,
      }

      # Lane lines (orange on blindspot/depart, green when lane change available, white when visible)
      ev4_visual = (CP.carFingerprint == CAR.KIA_EV4) and _ev4_cluster_visual_enabled()
      if ev4_visual:
        left_color = 4 if CS.out.leftBlindspot else (6 if lat_icon else 2)
        right_color = 4 if CS.out.rightBlindspot else (6 if lat_icon else 2)
        if getattr(CS, "left_lane_dashed", False):
          left_color = {2: 8, 6: 10}.get(left_color, left_color)
        if getattr(CS, "right_lane_dashed", False):
          right_color = {2: 8, 6: 10}.get(right_color, right_color)
      else:
        left_color = 4 if CS.out.leftBlindspot else 2
        right_color = 4 if CS.out.rightBlindspot else 2

      if hud_control.leftLaneDepart:
        u161["LANELINE_LEFT"] = 4 if (frame // 50) % 2 == 0 else 1
      else:
        u161["LANELINE_LEFT"] = left_color if (hud_control.leftLaneVisible and _lane_vis_hyst("left", model_v2)) else 0

      if hud_control.rightLaneDepart:
        u161["LANELINE_RIGHT"] = 4 if (frame // 50) % 2 == 0 else 1
      else:
        u161["LANELINE_RIGHT"] = right_color if (hud_control.rightLaneVisible and _lane_vis_hyst("right", model_v2)) else 0

      if ev4_visual:
        if CS.out.steerFaultTemporary and CC.enabled:
          u161["LANE_HIGHLIGHT"] = 4
        elif not lat_icon:
          u161["LANE_HIGHLIGHT"] = 0
        else:
          u161["LANE_HIGHLIGHT"] = 3 if _use_lanelines_cached() else 1
        u161["LANE_HIGHLIGHT_DISTANCE"] = 50.0 if u161["LANE_HIGHLIGHT"] > 0 else 0.0

      # Suppress false camera alerts/chimes caused by openpilot replacing stock SCC/LFA
      if stock_161.get("ALERTS_2", 0) in (1, 2, 5, 6, 10, 21, 22):
        u161["ALERTS_2"] = 0
        u161["DAW_ICON"] = 0
      if stock_161.get("ALERTS_1", 0) == 0:
        u161["SOUNDS_1"] = 0
        u161["SOUNDS_2"] = 0
        u161["SOUNDS_4"] = 0
      if stock_161.get("ALERTS_3", 0) in (3, 4, 7, 8, 9, 10, 11, 12, 13, 14, 17, 19, 20, 26, 27, 28):
        u161["ALERTS_3"] = 0
        u161["SOUNDS_3"] = 0
      if stock_161.get("ALERTS_5", 0) in (1, 2, 3, 4, 5, 6, 11):
        u161["ALERTS_5"] = 0

      if getattr(CC, "driverMonitoringEscalation", False) and u161.get("ALERTS_2", stock_161.get("ALERTS_2", 0)) == 0:
        u161["ALERTS_2"] = 2

      ret.append(pack_from_rx_template(packer, "CCNC_0x161", CAN.ECAN, CS.ccnc_0x161_raw, u161))

    if CS.adrv_0x200 is not None:
      u200 = {"TauGapSet": int(np.clip(hud_control.leadDistanceBars, 1, 4))}
      ret.append(pack_from_rx_template(packer, "ADRV_0x200", CAN.ECAN, CS.adrv_0x200_raw, u200))

    ev4_corner_fills = _ev4_cluster_corner_leads(CP, CS, display_lead, model_v2, cam_bus=CAN.CAM)

    if CS.adrv_0x1ea is not None:
      stock_1ea = CS.adrv_0x1ea
      hold = _blink_hold_change(model_v2, desire, create_ccnc_messages.__dict__.setdefault("_blink_hold", {}))
      curv = int(round(CS.out.steeringAngleDeg / 3.0))
      mag = min(abs(curv), 15)
      u1ea = {
        "LEFT_BLINK_HOLD": 1 if hold == 3 else 0,
        "RIGHT_BLINK_HOLD": 1 if hold == 4 else 0,
        "LANELINE_CURVATURE": (mag + (-1 if curv < 0 else 0)) if lat_active else 0,
        "LANELINE_CURVATURE_DIRECTION": 1 if (curv < 0 and lat_active) else 0,
      }
      if desire in (1, 2, 3, 4):
        u1ea["LANE_CHANGING"] = desire
        if desire in (1, 2):
          u1ea["LANELINE_CURVATURE"] = 15
          u1ea["LANELINE_CURVATURE_DIRECTION"] = 0 if desire == 1 else 1
      for side in ("LF", "RF", "LR", "RR"):
        if stock_1ea.get(f"{side}_DETECT_DISTANCE", 0) != 0 and stock_1ea.get(f"{side}_DETECT", 0) >= 4:
          u1ea[f"{side}_DETECT"] = 1
      for side, (dist_m, lat_m) in ev4_corner_fills.items():
        u1ea[f"{side}_DETECT"] = 1
        u1ea[f"{side}_DETECT_DISTANCE"] = float(np.clip(dist_m, 0.1, 204.5))
        u1ea[f"{side}_DETECT_LATERAL"] = float(np.clip(lat_m, 0.0, 12.6))
      msg_1ea = pack_from_rx_template(packer, "ADRV_0x1ea", CAN.ECAN, CS.adrv_0x1ea_raw, u1ea)
      if reverse_hazard:
        msg_1ea = _set_canfd_raw_bit(msg_1ea, HAZARD_REQUEST_BIT_1EA, 1)
      ret.append(msg_1ea)

    if CS.ccnc_0x162 is not None:
      stock_162 = CS.ccnc_0x162
      u162 = {}
      # Normalize corner objects on 0x162
      for status_k, dist_k in (
        ("LEAD_LEFT", "LEAD_LEFT_DISTANCE"),
        ("LEAD_RIGHT", "LEAD_RIGHT_DISTANCE"),
        ("LEAD_LEFT_REAR_STATUS", "LEAD_LEFT_REAR_DISTANCE"),
        ("LEAD_RIGHT_REAR_STATUS", "LEAD_RIGHT_REAR_DISTANCE"),
      ):
        if stock_162.get(dist_k, 0) != 0 or stock_162.get(status_k, 0) in (1, 2):
          u162[status_k] = 3
      for side, st_k, d_k, lat_k in (
        ("LF", "LEAD_LEFT", "LEAD_LEFT_DISTANCE", "LEAD_LEFT_LATERAL"),
        ("RF", "LEAD_RIGHT", "LEAD_RIGHT_DISTANCE", "LEAD_RIGHT_LATERAL"),
      ):
        fill = ev4_corner_fills.get(side)
        if fill is not None:
          u162[st_k] = 3
          u162[d_k] = float(np.clip(fill[0], 0.1, 204.5))
          u162[lat_k] = float(np.clip(fill[1], 0.0, 12.6))

      # Front lead object on 0x162
      if display_lead is None:
        u162.update(LEAD=0, LEAD_DISTANCE=204.6, LEAD_LATERAL=0.0)
      else:
        stock_lat = stock_162.get("LEAD_LATERAL", 0.0)
        if stock_lat >= 6.4:
          stock_lat -= 12.8
        lat = _display_lead_lateral(display_lead, model_v2)
        same_obj = (stock_162.get("LEAD", 0) != 0 and
                    abs(stock_162.get("LEAD_DISTANCE", 204.6) - display_lead.dRel) <= 3.0 and
                    abs(stock_lat - lat) <= 1.0)
        if not same_obj:
          u162["LEAD"] = 4 if cruise_enabled else 3
        elif stock_162.get("LEAD", 0) in (1, 2):
          u162["LEAD"] = stock_162["LEAD"] + 2
        u162["LEAD_DISTANCE"] = float(np.clip(display_lead.dRel, 0.1, 204.5))
        u162["LEAD_LATERAL"] = float(np.clip(lat, -6.4, 6.3))

      if ((left_lane_warning and not CS.out.leftBlinker) or
          (right_lane_warning and not CS.out.rightBlinker) or
          (speed_limiter is not None and speed_limiter.get_cam_alert())):
        u162["VIBRATE"] = 1

      # Hide replaced ADAS LCA/HDA service warnings while keeping genuine sensor/AEB faults
      service_hidden = False
      for fault in ("FAULT_LCA", "FAULT_HDA"):
        if stock_162.get(fault, 0) == 1:
          u162[fault] = 0
          service_hidden = True
      if ev4_mask_false_lss:
        u162["FAULT_LSS"] = 0
        service_hidden = True
      if service_hidden and stock_162.get("FAULT_DAS", 0) == 1 and not real_sensor_or_aeb_fault:
        u162["FAULT_DAS"] = 0

      # EV4 ccNC mirrors stock hands-off alerts in 0x162 byte[23] (ZEROS_9):
      # 0x50 = stage-1 yellow wheel (HDA_InfoPUDis=5 / ALERTS_2=1),
      # 0x60 = stage-2 red wheel    (HDA_InfoPUDis=6 / ALERTS_2=2).
      # Suppress unless openpilot itself is escalating driver monitoring.
      if not getattr(CC, "driverMonitoringEscalation", False):
        raw_162 = getattr(CS, "ccnc_0x162_raw", None)
        b23 = int(raw_162[23]) if (raw_162 is not None and len(raw_162) > 23) else int(stock_162.get("ZEROS_9", 0))
        if (b23 & 0xF0) in (0x50, 0x60):
          u162["ZEROS_9"] = b23 & 0x0F

      ret.append(pack_from_rx_template(packer, "CCNC_0x162", CAN.ECAN, CS.ccnc_0x162_raw, u162))

  if hda_cntrl_mod == 0 and CP.carFingerprint != CAR.KIA_EV4 and CS.out.canValid:
    if frame % 500 in (10, 20, 30):
      ret.append(packer.make_can_msg("NEW_MSG_4B9", CAN.CAM, {
        "BYTE_1": 0x00, "BYTE_2": 0x00, "BYTE_3": 0x80, "BYTE_4": 0x8A,
        "BYTE_5": 0x32, "BYTE_6": 0x30, "BYTE_7": 0x01, "BYTE_8": 0x00,
      }))
    elif frame % 500 in (40, 50, 60):
      ret.append(packer.make_can_msg("NEW_MSG_4B9", CAN.CAM, {
        f"BYTE_{i}": 0xFF for i in range(1, 9)
      }))

  return ret


def create_spas_messages(packer, CAN, left_blink, right_blink):
  ret = []
  ret.append(packer.make_can_msg("SPAS1", CAN.ECAN, {}))

  blink = 0
  if left_blink:
    blink = 3
  elif right_blink:
    blink = 4
  ret.append(packer.make_can_msg("SPAS2", CAN.ECAN, {"BLINKER_CONTROL": blink}))
  return ret


def create_fca_warning_light(packer, CAN, frame, CP=None):
  if CP is not None and (CP.flags & HyundaiFlags.CANFD_CAMERA_SCC):
    return []

  ret = []
  if frame % 2 == 0:
    values = {
      'AEB_SETTING': 0x1,  # show AEB disabled icon
      'SET_ME_2': 0x2,
      'SET_ME_FF': 0xff,
      'SET_ME_FC': 0xfc,
      'SET_ME_9': 0x9,
    }
    ret.append(packer.make_can_msg("ADRV_0x160", CAN.ECAN, values))
  return ret


def create_adrv_messages(packer, CAN, frame, CP=None):
  # messages needed to keep car happy after disabling the ADAS Driving ECU for longitudinal control
  if CP is not None and (CP.flags & HyundaiFlags.CANFD_CAMERA_SCC):
    return []

  ret = []
  ret.append(packer.make_can_msg("ADRV_0x51", CAN.ACAN, {}))
  ret.extend(create_fca_warning_light(packer, CAN, frame, CP=CP))

  if frame % 5 == 0:
    values = {
      'NEW_SIGNAL_1': 1,
      'NEW_SIGNAL_2': 1,
      'NEW_SIGNAL_3': 1,
      'SET_ME_FF': 0xff,
      'SET_ME_TMP_F': 0xf,
      'SET_ME_TMP_F_2': 0xf,
    }
    ret.append(packer.make_can_msg("ADRV_0x1ea", CAN.ECAN, values))

    values = {
      'SET_ME_E1': 0xe1,
      'TauGapSet': 2,
      'NEW_SIGNAL_2': 3,
      'NEW_SIGNAL_1': 1,
    }
    ret.append(packer.make_can_msg("ADRV_0x200", CAN.ECAN, values))

  if frame % 20 == 0:
    ret.append(packer.make_can_msg("ADRV_0x345", CAN.ECAN, {'SET_ME_15': 0x15}))

  if frame % 100 == 0:
    ret.append(packer.make_can_msg("ADRV_0x1da", CAN.ECAN, {'SET_ME_22': 0x22, 'SET_ME_41': 0x41}))

  return ret


_HKG_CANFD_CRC_XOR = {8: 0x5F29, 16: 0x041D, 24: 0x819D, 32: 0x9F5B}


def hkg_can_fd_checksum(address: int, sig, d: bytes | bytearray) -> int:
  # XMODEM (poly 0x1021, init 0) over payload[2:] followed by 16-bit little-endian address
  crc = binascii.crc_hqx(d[2:], 0)
  crc = binascii.crc_hqx((address & 0xFFFF).to_bytes(2, "little"), crc)
  xor_val = _HKG_CANFD_CRC_XOR.get(len(d))
  if xor_val is not None:
    crc ^= xor_val
  return crc


hkg_can_fd_checksum._readonly = True  # type: ignore[attr-defined]
