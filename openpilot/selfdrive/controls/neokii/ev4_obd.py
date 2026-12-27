"""EV4 Dual-Transport Read-Only OBD-II Engine:
1) Offroad / P-gear Harness-Direct OBD-II (`comma power v3` / `CAN_MODE_OBD_CAN2`)
2) Independent Wired USB-Serial ELM327/STN OBD-II (e.g. `OBDLink EX/SX`, FTDI/CP210x/PL2303/CH340)

Architecture & Safety Invariants:
- Stock AGNOS OS 100% untouched: all Bluetooth (BLE/SPP/rfcomm) and Wi-Fi/TCP bridges remain removed.
- Driving-time Bus 1 ACAN (52-track radar, Korean lane markings, section speed cameras) is 100% untouched:
  * Harness OBD acquires a short-lived TTL lease (`/dev/shm/ev4_harness_obd_lease`, max 15s) ONLY while offroad
    (or P-gear temporary offroad pause) and reverts immediately on release/expiry/onroad.
  * Wired USB-Serial OBD runs on an independent USB serial port (`/dev/ttyUSB*` or `/dev/ttyACM*`) via an OBD
    Y-splitter and NEVER acquires `/dev/shm/ev4_harness_obd_lease` or `/dev/shm/ev4_obd_park_pause_lease`.
- USB port safety filter strictly allows known ELM327/STN USB-UART bridge VID/PIDs and explicitly blocks
  Quectel/Qualcomm LTE modems, TURZX HUD, comma panda, and u-blox GNSS even if specified manually.
- READ-ONLY WHITELIST (enforced before any frame is sent on BOTH transports):
  Only UDS Service 0x22 ReadDataByIdentifier requests targeting 0x700..0x7F7 are allowed, and USB-Serial
  AT commands are restricted to a strict whitelist (`_SAFE_AT_RE`). Any write (0x2E), clear-DTC (0x14),
  ECU reset (0x11), security access (0x27), or routine control (0x31) raises `ValueError` unconditionally.
"""
from __future__ import annotations

from contextlib import suppress
from datetime import datetime
import glob
import gzip
import json
import os
import re
import threading
import time
from typing import Any, Callable

from openpilot.selfdrive.controls.neokii.ev4_battery import (
  EV4_BMS_UDS_CACHE_PATH,
  EV4_BMS_UDS_TX_ADDR,
  EV4_HVAC_UDS_DID,
  EV4_HVAC_UDS_ECU,
  EV4_TPMS_UDS_DID,
  EV4_TPMS_UDS_ECU,
  Ev4BatteryDecoder,
  Ev4BmsIsoTpReassembler,
)

HARNESS_OBD_LEASE_PATH = "/dev/shm/ev4_harness_obd_lease"
HARNESS_OBD_PARK_PAUSE_PATH = "/dev/shm/ev4_obd_park_pause_lease"
HARNESS_OBD_PARK_PAUSE_TTL_S = 15.0
HARNESS_OBD_BUS = 1
CAN_RETURNED_BUS_OFFSET = 0x80
CAN_REJECTED_BUS_OFFSET = 0xC0
UDS_NRC_RESPONSE_PENDING = 0x78
HARNESS_OBD_LEASE_TTL_S = 15.0
HARNESS_OBD_FC_FRAME = b"\x30\x00\x19\x00\x00\x00\x00\x00"
HARNESS_OBD_DEVICE_NAME = "comma power v3"
HARNESS_OBD_ELM_VERSION = "comma-harness-obd"

EV4_OBD_CONFIG_DEFAULTS: dict[str, Any] = {
  "enabled": True,                 # Enable comma power v3 offroad harness OBD auto-snapshots
  "post_drive_scan": True,         # Auto 1-shot snapshot right after onroad -> offroad transition
  "charging_poll_enabled": False,  # Optional periodic offroad/charging logging
  "poll_interval_s": 15.0,         # Periodic offroad interval (5.0 .. 120.0s)
  "min_voltage_v": 12.0,           # 12V battery protection cutoff for periodic offroad logging (11.8 .. 13.5V)
  "logging_enabled": True,         # Record raw HEX + decoded JSONL.GZ in /data/community/obd_logs
  "usb_enabled": True,             # Enable independent wired USB-Serial ELM327/STN adapter (stock AGNOS)
  "usb_onroad_poll": True,         # Real-time onroad TPMS/HVAC temp + BMS polling over wired USB OBD
  "usb_port": "",                  # Explicit /dev/ttyUSB* or /dev/ttyACM* ("" = auto-detect)
  "usb_baudrate": 0,               # 0 = auto-probe (115200 -> 38400 -> 500000)
  "usb_live_interval_s": 5.0,      # Onroad USB live TPMS/HVAC polling interval (2.0 .. 60.0s)
}

USB_OBD_DEFAULT_BAUDRATES: tuple[int, ...] = (115200, 38400, 500000)
USB_OBD_ALLOWED_BAUDRATES: frozenset[int] = frozenset({
  0, 9600, 38400, 57600, 115200, 230400, 500000, 1000000, 2000000,
})
ELM_INIT_CMDS: tuple[str, ...] = ("ATZ", "ATE0", "ATL0", "ATS0", "ATH0", "ATAL", "ATSP6", "ATCAF1")
_SAFE_AT_RE = re.compile(
  r"^(ATZ|ATE0|ATL0|ATS0|ATH0|ATAL|ATSP6|ATCAF1|ATI|ATRV|STI|ATSH7[0-9A-F]{2}|ATCRA7[0-9A-F]{2}|ATST[0-9A-F]{2})$"
)
_READ_REQ_RE = re.compile(r"^22[0-9A-F]{4}$")
_OBD_SERIAL_ALLOWED_VIDS: frozenset[str] = frozenset({"0403", "10c4", "067b"})
_OBD_SERIAL_ALLOWED_VID_PIDS: frozenset[tuple[str, str]] = frozenset({
  ("1a86", "7523"),  # WCH CH340
  ("1a86", "5523"),  # WCH CH341
  ("1a86", "55d4"),  # WCH CH9102
})
_BLOCKED_USB_VIDS: frozenset[str] = frozenset({
  "2c7c",  # Quectel LTE modem
  "05c6",  # Qualcomm cellular modem / EDL
  "1cbe",  # TURZX USB HUD
  "bbaa",  # comma panda
  "3801",  # comma panda (modern VID)
  "1546",  # u-blox GNSS
})
_BLOCKED_USB_VID_PIDS: frozenset[tuple[str, str]] = frozenset({
  ("1a86", "5722"),  # Legacy TURZX serial display
})
_USB_CHIP_LABELS: dict[str, str] = {
  "0403": "FTDI (OBDLink EX/SX)",
  "10c4": "Silicon Labs CP210x",
  "067b": "Prolific PL2303",
}
_USB_VID_PID_LABELS: dict[tuple[str, str], str] = {
  ("1a86", "7523"): "WCH CH340",
  ("1a86", "5523"): "WCH CH341",
  ("1a86", "55d4"): "WCH CH9102",
}
EV4_OBD_LIVE_ONROAD_QUERIES: tuple[tuple[int, int], ...] = (
  (EV4_TPMS_UDS_ECU, EV4_TPMS_UDS_DID),  # 4-wheel TPMS PSI + temp (°C)
  (EV4_HVAC_UDS_ECU, EV4_HVAC_UDS_DID),  # Cabin indoor / outdoor temp (°C)
)
_USB_PORT_PATH_RE = re.compile(r"^/dev/tty(?:USB|ACM)[0-9]+$")

EV4_OBD_LOG_DIR = "/data/community/obd_logs"
OBD_LOG_MAX_SESSIONS = 60
OBD_DUMP_MAX_FILES = 20
OBD_LOG_MAX_TOTAL_BYTES = 50 * 1024 * 1024
OBD_LOG_CHECKPOINT_S = 30.0
OBD_LOG_IDLE_ROTATE_S = 300.0
_OBD_LOG_NAME_RE = re.compile(r"^(obd|ecu_dump)_[0-9]{8}_[0-9]{6}(?:_[0-9]{2})?\.(jsonl\.gz|json)$")

# Curated Kia EV4 / Hyundai-Kia ccNC / E-GMP Read-Only (UDS 0x22) ECU discovery table.
# Every request passes through validate_uds_read_request() which strictly enforces 0x700..0x7F7 & 0x22 read-only!
EV4_ECU_DISCOVERY_PROFILES: tuple[dict[str, Any], ...] = (
  {
    "ecu": 0x7E4, "name": "BMS (고전압 배터리)",
    "dids": (
      0x0101, 0x0105, 0x0102, 0x0103, 0x0104, 0x0106, 0x010A, 0x010B, 0x010C,
      0x010D, 0x010E, 0x0110, 0x0111, 0x0112, 0x0135, 0x0136,
      0xF187, 0xF190, 0xF191, 0xF195,
    ),
  },
  {
    "ecu": 0x7E5, "name": "ICCU / OBC (통합충전제어)",
    "dids": (0x0100, 0x0101, 0x0102, 0x0103, 0x0104, 0x0105, 0xE001, 0xE002, 0xE003, 0xE004, 0xF187, 0xF191, 0xF195),
  },
  {
    "ecu": 0x7E6, "name": "ICCU / LDC 보조",
    "dids": (0x0100, 0x0101, 0x0102, 0xE001, 0xE002, 0xF187, 0xF195),
  },
  {
    "ecu": 0x744, "name": "OBC / 충전모듈 (0x744)",
    "dids": (0x0100, 0x0101, 0x0102, 0xE001, 0xF187, 0xF195),
  },
  {
    "ecu": 0x7E2, "name": "VCU (차량통합제어)",
    "dids": (0x0100, 0x0101, 0x0102, 0x0103, 0xE001, 0xE002, 0xE003, 0xF187, 0xF191, 0xF195),
  },
  {
    "ecu": 0x7E0, "name": "MCU / 인버터 (전륜 구동)",
    "dids": (0x0100, 0x0101, 0x0102, 0x0103, 0xE001, 0xE002, 0xF187, 0xF195),
  },
  {
    "ecu": 0x7E3, "name": "MCU2 / 인버터 (보조)",
    "dids": (0x0100, 0x0101, 0xE001, 0xF187, 0xF195),
  },
  {
    "ecu": 0x7A0, "name": "TPMS (타이어 공기압)",
    "dids": (0xC00B, 0xC00C, 0xC00D, 0x0100, 0xF187, 0xF195),
  },
  {
    "ecu": 0x7B3, "name": "HVAC (공조 · 히트펌프)",
    "dids": (0x0100, 0x0101, 0x0102, 0x0103, 0x0104, 0x0105, 0xF187, 0xF195),
  },
  {
    "ecu": 0x7C6, "name": "CLU (계기판)",
    "dids": (0xB001, 0xB002, 0x0100, 0xF187, 0xF195),
  },
  {
    "ecu": 0x7D1, "name": "IEB / ABS (브레이크)",
    "dids": (0x0100, 0x0101, 0xC001, 0xF187, 0xF195),
  },
  {
    "ecu": 0x770, "name": "BCM / IBU (바디제어)",
    "dids": (0x0100, 0xB001, 0xB002, 0xF187, 0xF195),
  },
  {
    "ecu": 0x7D4, "name": "MDPS (전동 조향)",
    "dids": (0x0100, 0x0101, 0xF187, 0xF195),
  },
  {
    "ecu": 0x7C4, "name": "ADAS / 전방센서",
    "dids": (0x0100, 0x0101, 0xF187, 0xF195),
  },
)

# EV4 ccNC / E-GMP read-only poll tiers: (ecu, did)
EV4_OBD_FAST_QUERIES: tuple[tuple[int, int], ...] = (
  (EV4_BMS_UDS_TX_ADDR, 0x0101),  # SOC, Pack V/A, temps, CEC/CED/Ah, op-time, isolation
  (EV4_BMS_UDS_TX_ADDR, 0x0105),  # SOH, remaining kWh, avail chg/dischg kW, heater temp, disp SOC
)
EV4_OBD_MED_QUERIES: tuple[tuple[int, int], ...] = (
  (EV4_BMS_UDS_TX_ADDR, 0x0111),  # DC quick / AC normal charge counts
  (EV4_TPMS_UDS_ECU, EV4_TPMS_UDS_DID),  # 4-wheel TPMS PSI + temp
  (EV4_HVAC_UDS_ECU, EV4_HVAC_UDS_DID),  # Cabin indoor / outdoor temp
)
EV4_OBD_SLOW_QUERIES: tuple[tuple[int, int], ...] = (
  (EV4_BMS_UDS_TX_ADDR, 0x0102),  # Cells 1..32 (20mV)
  (EV4_BMS_UDS_TX_ADDR, 0x0103),  # Cells 33..64 (20mV)
  (EV4_BMS_UDS_TX_ADDR, 0x0104),  # Cells 65..93 (20mV) -> full 93/93 EV4 cells!
  (EV4_BMS_UDS_TX_ADDR, 0x0135),  # Module deterioration 1..16
  (EV4_BMS_UDS_TX_ADDR, 0x0136),  # Module deterioration 17..32
)


def boot_clock_s() -> float:
  """Return seconds since boot matching pandad's CLOCK_BOOTTIME (`seconds_since_boot()`)."""
  if hasattr(time, "CLOCK_BOOTTIME"):
    with suppress(OSError):
      return float(time.clock_gettime(time.CLOCK_BOOTTIME))
  return float(time.monotonic())


def validate_uds_read_request(ecu: int, service: int, did: int) -> None:
  """Strictly enforce read-only UDS Service 0x22 targeting standard 11-bit OBD ECUs (0x700..0x7F7)."""
  ecu_i = int(ecu)
  svc_i = int(service)
  did_i = int(did)
  if not (0x700 <= ecu_i <= 0x7F7):
    raise ValueError(f"Disallowed ECU address for read-only OBD: 0x{ecu_i:X} (allowed: 0x700..0x7F7)")
  if svc_i != 0x22:
    raise ValueError(f"Disallowed UDS service: 0x{svc_i:02X} (only read-only 0x22 ReadDataByIdentifier permitted)")
  if not (0x0000 <= did_i <= 0xFFFF):
    raise ValueError(f"Invalid UDS DID: 0x{did_i:X}")


def build_uds_read_frame(did: int) -> bytes:
  """Build an 8-byte ISO 15765-4 UDS 0x22 ReadDataByIdentifier single-frame payload."""
  did_i = int(did)
  validate_uds_read_request(EV4_BMS_UDS_TX_ADDR, 0x22, did_i)
  hi = (did_i >> 8) & 0xFF
  lo = did_i & 0xFF
  return bytes((0x03, 0x22, hi, lo, 0x00, 0x00, 0x00, 0x00))


def get_obd_config_path(conf_path: str | None = None) -> str:
  if conf_path:
    base = os.path.dirname(os.path.abspath(conf_path))
    return os.path.join(base, "ev4_obd.json")
  return "/data/ntune/ev4_obd.json"


def normalize_obd_config(updates: dict[str, Any] | None, base: dict[str, Any] | None = None) -> dict[str, Any]:
  out = dict(EV4_OBD_CONFIG_DEFAULTS)
  if isinstance(base, dict):
    out.update({k: base[k] for k in EV4_OBD_CONFIG_DEFAULTS if k in base})
  if isinstance(updates, dict):
    for bk in ("enabled", "post_drive_scan", "charging_poll_enabled", "logging_enabled", "usb_enabled", "usb_onroad_poll"):
      if bk in updates:
        out[bk] = bool(updates[bk])
    if "poll_interval_s" in updates:
      with suppress(Exception):
        pi = float(updates["poll_interval_s"])
        out["poll_interval_s"] = round(max(5.0, min(120.0, pi)), 1)
    if "min_voltage_v" in updates:
      with suppress(Exception):
        mv = float(updates["min_voltage_v"])
        out["min_voltage_v"] = round(max(11.8, min(13.5, mv)), 1)
    if "usb_port" in updates:
      raw_p = str(updates["usb_port"] or "").strip()
      out["usb_port"] = raw_p if _USB_PORT_PATH_RE.fullmatch(raw_p) else ""
    if "usb_baudrate" in updates:
      with suppress(Exception):
        br = int(updates["usb_baudrate"])
        out["usb_baudrate"] = br if br in USB_OBD_ALLOWED_BAUDRATES else 0
    if "usb_live_interval_s" in updates:
      with suppress(Exception):
        li = float(updates["usb_live_interval_s"])
        out["usb_live_interval_s"] = round(max(2.0, min(60.0, li)), 1)
  return out


def load_obd_config(conf_path: str | None = None) -> dict[str, Any]:
  p = get_obd_config_path(conf_path)
  if os.path.isfile(p):
    try:
      with open(p, "r", encoding="utf-8") as f:
        loaded = json.load(f)
      return normalize_obd_config(loaded)
    except Exception:
      pass
  return dict(EV4_OBD_CONFIG_DEFAULTS)


def _fsync_dir(path: str) -> None:
  dir_path = os.path.dirname(os.path.abspath(path))
  if not dir_path:
    return
  with suppress(OSError, AttributeError):
    fd = os.open(dir_path, os.O_RDONLY)
    try:
      os.fsync(fd)
    finally:
      os.close(fd)


def save_obd_config(updates: dict[str, Any], conf_path: str | None = None) -> dict[str, Any]:
  cur = load_obd_config(conf_path)
  nxt = normalize_obd_config(updates, cur)
  p = get_obd_config_path(conf_path)
  parent = os.path.dirname(p)
  if parent:
    os.makedirs(parent, exist_ok=True)
  tmp = f"{p}.tmp.{os.getpid()}"
  with open(tmp, "w", encoding="utf-8") as f:
    json.dump(nxt, f, indent=2)
    f.flush()
    with suppress(OSError):
      os.fsync(f.fileno())
  os.replace(tmp, p)
  _fsync_dir(p)
  return nxt


class HarnessObdLease:
  """Atomic TTL lease file read by `pandad` to enable offroad-only `SAFETY_ELM327 (CAN_MODE_OBD_CAN2)`."""

  def __init__(self, path: str = HARNESS_OBD_LEASE_PATH, ttl_s: float = HARNESS_OBD_LEASE_TTL_S) -> None:
    self.path = path
    self.ttl_s = max(2.0, min(25.0, float(ttl_s)))

  def refresh(self) -> float:
    expiry = boot_clock_s() + self.ttl_s
    parent = os.path.dirname(self.path)
    if parent:
      os.makedirs(parent, exist_ok=True)
    tmp = f"{self.path}.tmp.{os.getpid()}.{threading.get_ident()}"
    try:
      with open(tmp, "w", encoding="utf-8") as f:
        f.write(f"{expiry:.3f}\n")
      os.replace(tmp, self.path)
    except Exception:
      with suppress(OSError):
        if os.path.exists(tmp):
          os.unlink(tmp)
      raise
    return expiry

  def release(self) -> None:
    with suppress(FileNotFoundError, OSError):
      os.unlink(self.path)

  def is_active(self) -> bool:
    try:
      with open(self.path, "r", encoding="utf-8") as f:
        expiry = float(f.read().strip())
      now = boot_clock_s()
      return expiry > now and (expiry - now) <= 30.0
    except Exception:
      return False


try:
  from opendbc.car import structs as _car_structs
  _GEAR_SHIFTER_PARK = _car_structs.CarState.GearShifter.park
except Exception:
  _GEAR_SHIFTER_PARK = None


def _is_gear_park(gear_shifter: Any) -> bool:
  if gear_shifter is None:
    return False
  if _GEAR_SHIFTER_PARK is not None:
    try:
      if gear_shifter == _GEAR_SHIFTER_PARK:
        return True
    except Exception:
      pass
  return str(gear_shifter).lower() == "park"


def _safety_model_is_elm327(safety_model: Any) -> bool:
  if safety_model is None:
    return False
  s = str(safety_model).lower()
  if "elm327" in s:
    return True
  raw = getattr(safety_model, "raw", None)
  return raw == 3  # CarParams.SafetyModel.elm327 == 3 (19 is noOutput!)


class CerealHarnessCanIo:
  """Live comma 4 cereal/msgq CAN I/O adapter for offroad harness-direct OBD-II."""

  def __init__(self) -> None:
    from openpilot.cereal import log, messaging
    from openpilot.selfdrive.pandad import can_list_to_can_capnp

    self._log = log
    self._messaging = messaging
    self._can_list_to_can_capnp = can_list_to_can_capnp
    self._state_sm = messaging.SubMaster(["pandaStates", "deviceState", "carState", "selfdriveState"])
    self._can_sock = messaging.sub_sock("can", conflate=False)
    self._sendcan_pm: Any | None = None

  def read_state(self) -> dict[str, Any]:
    self._state_sm.update(0)
    is_onroad = False
    if self._state_sm.alive["deviceState"]:
      is_onroad = bool(self._state_sm["deviceState"].started)
    harness_connected = False
    car_voltage_v: float | None = None
    ignition_line = False
    safety_elm327 = False
    safety_model_name = "unknown"
    safety_param = 0
    power_save = False
    harness_status = "unknown"
    safety_tx_blocked = 0
    can1_tx_cnt: int | None = None
    can1_rx_cnt: int | None = None
    can1_err_cnt: int | None = None
    can1_tx_lost_cnt: int | None = None
    can1_tec: int | None = None
    can1_rec: int | None = None
    can1_last_err = "unknown"
    can1_fd = False
    can1_brs = False
    if self._state_sm.alive["pandaStates"]:
      pss = self._state_sm["pandaStates"]
      if len(pss) > 0:
        ps0 = pss[0]
        car_voltage_v = round(float(ps0.voltage) / 1000.0, 2)
        ignition_line = bool(ps0.ignitionLine)
        harness_status = str(ps0.harnessStatus)
        harness_connected = ps0.harnessStatus != self._log.PandaState.HarnessStatus.notConnected
        safety_model_name = str(ps0.safetyModel)
        safety_param = int(getattr(ps0, "safetyParam", 0) or 0)
        safety_tx_blocked = int(getattr(ps0, "safetyTxBlocked", 0) or 0)
        power_save = bool(getattr(ps0, "powerSaveEnabled", False))
        safety_elm327 = _safety_model_is_elm327(ps0.safetyModel) and (safety_param == 0) and (not power_save)
        cs1 = getattr(ps0, "canState1", None)
        if cs1 is not None:
          can1_tx_cnt = int(getattr(cs1, "totalTxCnt", 0) or 0)
          can1_rx_cnt = int(getattr(cs1, "totalRxCnt", 0) or 0)
          can1_err_cnt = int(getattr(cs1, "totalErrorCnt", 0) or 0)
          can1_tx_lost_cnt = int(getattr(cs1, "totalTxLostCnt", 0) or 0)
          can1_tec = int(getattr(cs1, "transmitErrorCnt", 0) or 0)
          can1_rec = int(getattr(cs1, "receiveErrorCnt", 0) or 0)
          can1_last_err = str(getattr(cs1, "lastStoredError", "unknown"))
          can1_fd = bool(getattr(cs1, "canfdEnabled", False))
          can1_brs = bool(getattr(cs1, "brsEnabled", False))
    gear_park = False
    standstill = False
    engaged = False
    car_state_valid = bool(is_onroad and self._state_sm.alive["carState"] and self._state_sm.valid["carState"])
    if car_state_valid:
      try:
        cs = self._state_sm["carState"]
        gear_park = _is_gear_park(cs.gearShifter)
        standstill = bool(cs.standstill) and abs(float(cs.vEgo)) < 0.1
      except Exception:
        gear_park = False
        standstill = False
    if is_onroad and self._state_sm.alive["selfdriveState"]:
      try:
        engaged = bool(self._state_sm["selfdriveState"].enabled)
      except Exception:
        engaged = False
    park_diag_ready = bool(
      is_onroad
      and harness_connected
      and gear_park
      and standstill
      and (not engaged)
      and (car_voltage_v is None or car_voltage_v >= 9.0)
    )
    return {
      "is_onroad": is_onroad,
      "harness_connected": harness_connected,
      "harness_status": harness_status,
      "car_voltage_v": car_voltage_v,
      "ignition_line": ignition_line,
      "safety_elm327": safety_elm327,
      "safety_model": safety_model_name,
      "safety_param": safety_param,
      "safety_tx_blocked": safety_tx_blocked,
      "power_save": power_save,
      "can1_tx_cnt": can1_tx_cnt,
      "can1_rx_cnt": can1_rx_cnt,
      "can1_err_cnt": can1_err_cnt,
      "can1_tx_lost_cnt": can1_tx_lost_cnt,
      "can1_tec": can1_tec,
      "can1_rec": can1_rec,
      "can1_last_err": can1_last_err,
      "can1_fd": can1_fd,
      "can1_brs": can1_brs,
      "car_state_valid": car_state_valid,
      "gear_park": gear_park,
      "standstill": standstill,
      "engaged": engaged,
      "park_diag_ready": park_diag_ready,
    }

  def drain_can_rx(self) -> None:
    self._messaging.drain_sock(self._can_sock)

  def recv_can_frames(self, timeout_s: float = 0.05) -> list[tuple[int, bytes, int]]:
    out: list[tuple[int, bytes, int]] = []
    msgs = self._messaging.drain_sock(self._can_sock)
    if not msgs and timeout_s > 0.0:
      time.sleep(min(timeout_s, 0.02))
      msgs = self._messaging.drain_sock(self._can_sock)
    for evt in msgs:
      for frame in evt.can:
        out.append((int(frame.address), bytes(frame.dat), int(frame.src)))
    return out

  def open_sendcan(self, wait_reader_s: float = 0.5) -> bool:
    if self._sendcan_pm is not None:
      return True
    self._sendcan_pm = self._messaging.PubMaster(["sendcan"])
    if hasattr(self._sendcan_pm, "all_readers_updated"):
      deadline = time.monotonic() + max(0.0, float(wait_reader_s))
      while time.monotonic() < deadline:
        try:
          if self._sendcan_pm.all_readers_updated("sendcan"):
            return True
        except Exception:
          break
        time.sleep(0.01)
      return False
    time.sleep(min(0.15, max(0.0, float(wait_reader_s))))
    return True

  def close_sendcan(self) -> None:
    pm = self._sendcan_pm
    self._sendcan_pm = None
    if pm is not None:
      with suppress(Exception):
        del pm

  def _build_sendcan_msg(self, addr: int, dat: bytes, bus: int) -> bytes:
    if getattr(self, "_log", None) is not None:
      evt = self._log.Event.new_message(valid=True, logMonoTime=int(boot_clock_s() * 1e9))
      sc = evt.init("sendcan", 1)
      sc[0].address = int(addr)
      sc[0].dat = bytes(dat)
      sc[0].src = int(bus)
      return evt.to_bytes()
    return self._can_list_to_can_capnp([(int(addr), bytes(dat), int(bus))], msgtype="sendcan", valid=True)

  def send_can_frame(self, addr: int, dat: bytes, bus: int) -> None:
    msg = self._build_sendcan_msg(addr, dat, bus)
    self.open_sendcan()
    try:
      self._sendcan_pm.send("sendcan", msg)
    except Exception as exc:
      ename = type(exc).__name__
      etext = str(exc)
      if ("Address already in use" in etext) or ("EADDRINUSE" in etext) or ("MultiplePublishersError" in ename):
        st = self.read_state()
        if st.get("is_onroad"):
          raise
        self.close_sendcan()
        time.sleep(0.1)
        self.open_sendcan(wait_reader_s=0.5)
        self._sendcan_pm.send("sendcan", msg)
      else:
        raise

  def close(self) -> None:
    self.close_sendcan()
    with suppress(Exception):
      del self._can_sock


class HarnessObdClient:
  """Read-only ISO-TP UDS 0x22 client communicating directly over comma power v3 (Bus 1 OBD-II)."""

  def __init__(
    self,
    can_io: Any,
    *,
    lease_path: str = HARNESS_OBD_LEASE_PATH,
    bus: int = HARNESS_OBD_BUS,
    ttl_s: float = HARNESS_OBD_LEASE_TTL_S,
    on_keepalive: Callable[[], Any] | None = None,
  ) -> None:
    self.can_io = can_io
    self.lease = HarnessObdLease(path=lease_path, ttl_s=ttl_s)
    self._on_keepalive = on_keepalive
    self.bus = int(bus)
    self.elm_version = HARNESS_OBD_ELM_VERSION
    self.name = HARNESS_OBD_DEVICE_NAME
    self.transport_used = "harness"
    self._opened = False
    self.sendcan_reader_ready = False
    self.tx_attempts = 0
    self.tx_echo_cnt = 0
    self.tx_reject_cnt = 0
    self.last_nrc: int | None = None
    self.nrc_seen: dict[str, int] = {}
    self.bus1_other_rx: dict[int, int] = {}
    self._open_state: dict[str, Any] = {}
    self._last_state: dict[str, Any] = {}

  def _refresh_leases(self) -> None:
    self.lease.refresh()
    if self._on_keepalive is not None:
      self._on_keepalive()

  def open(
    self,
    wait_elm_s: float = 2.5,
    *,
    on_trace: Callable[[str, str], None] | None = None,
  ) -> None:
    st = self.can_io.read_state()
    if st.get("is_onroad"):
      raise RuntimeError("주행 중(Onroad)에는 하네스 OBD를 켤 수 없습니다")
    if on_trace is not None:
      on_trace("1단계: pandad 오프로드 OBD 리스 발급 → SAFETY_ELM327(OBD_CAN2) 전환 대기...", "info")
    self._refresh_leases()
    self._opened = True
    deadline = time.monotonic() + max(0.1, float(wait_elm_s))
    last_sm = st.get("safety_model", "?")
    last_sp = st.get("safety_param", "?")
    last_ps = st.get("power_save", "?")
    try:
      while time.monotonic() < deadline:
        st = self.can_io.read_state()
        last_sm = st.get("safety_model", last_sm)
        last_sp = st.get("safety_param", last_sp)
        last_ps = st.get("power_save", last_ps)
        if st.get("is_onroad"):
          raise RuntimeError("주행 중(Onroad) 전환 감지 — 하네스 OBD 즉시 중단")
        if st.get("safety_elm327"):
          self._open_state = dict(st)
          self._last_state = dict(st)
          reader_ok = True
          if hasattr(self.can_io, "open_sendcan"):
            reader_ok = bool(self.can_io.open_sendcan())
          self.sendcan_reader_ready = reader_ok
          if on_trace is not None:
            v_str = f"{float(st['car_voltage_v']):.2f}V" if st.get("car_voltage_v") is not None else "--V"
            h_str = st.get("harness_status", "?")
            sc_str = "OK" if reader_ok else "WAIT-TIMEOUT"
            on_trace(f"2단계: pandad ELM327(OBD_CAN2) 전환 완료 (전압 {v_str}, harness={h_str}, sendcan={sc_str})", "ok")
          self.can_io.drain_can_rx()
          return
        self._refresh_leases()
        time.sleep(0.05)
      raise TimeoutError(
        f"pandad ELM327(OBD_CAN2) 모드 전환 시간 초과 (현재 safety={last_sm}, param={last_sp}, powerSave={last_ps})"
      )
    except Exception:
      self.close()
      raise

  def close(self) -> None:
    self._opened = False
    if hasattr(self.can_io, "close_sendcan"):
      with suppress(Exception):
        self.can_io.close_sendcan()
    self.lease.release()

  def read_did(
    self,
    ecu: int,
    did: int,
    wait_s: float = 1.2,
    *,
    service: int = 0x22,
    retries: int = 0,
  ) -> bytes:
    """Send a strictly read-only 8-byte UDS 0x22 request and reassemble ISO-TP reply on Bus 1."""
    validate_uds_read_request(ecu, service, did)
    ecu_i = int(ecu)
    did_i = int(did)
    rx_addr = ecu_i + 8
    did_hi = (did_i >> 8) & 0xFF
    did_lo = did_i & 0xFF
    req_frame = build_uds_read_frame(did_i)
    self.last_nrc = None

    attempts = max(1, int(retries) + 1)
    for attempt in range(attempts):
      st = self.can_io.read_state()
      self._last_state = dict(st)
      if st.get("is_onroad"):
        raise RuntimeError("주행 중(Onroad) 전환 감지 — 하네스 OBD 즉시 중단")
      self._refresh_leases()
      self.can_io.drain_can_rx()
      self.tx_attempts += 1
      self.can_io.send_can_frame(ecu_i, req_frame, self.bus)

      reasm = Ev4BmsIsoTpReassembler()
      now0 = time.monotonic()
      deadline = now0 + max(0.1, float(wait_s))
      max_deadline = deadline + 4.0
      got_nrc = False
      while time.monotonic() < deadline:
        st = self.can_io.read_state()
        self._last_state = dict(st)
        if st.get("is_onroad"):
          raise RuntimeError("주행 중(Onroad) 전환 감지 — 하네스 OBD 즉시 중단")
        frames = self.can_io.recv_can_frames(timeout_s=0.05)
        for addr, dat, src in frames:
          if src == self.bus + CAN_RETURNED_BUS_OFFSET and addr == ecu_i:
            self.tx_echo_cnt += 1
            continue
          if src == self.bus + CAN_REJECTED_BUS_OFFSET and addr == ecu_i:
            self.tx_reject_cnt += 1
            continue
          if src != self.bus:
            continue
          if addr != rx_addr:
            if len(self.bus1_other_rx) < 32 or addr in self.bus1_other_rx:
              self.bus1_other_rx[addr] = self.bus1_other_rx.get(addr, 0) + 1
            continue
          payload = reasm.feed(dat, time.monotonic())
          if reasm.needs_fc:
            reasm.needs_fc = False
            self.can_io.send_can_frame(ecu_i, HARNESS_OBD_FC_FRAME, self.bus)
          if payload is None:
            continue
          # Negative Response (0x7F): wait on 0x78 Response Pending; fast-skip on other NRCs
          if len(payload) >= 1 and payload[0] == 0x7F:
            nrc = int(payload[2]) if len(payload) >= 3 else -1
            if nrc == UDS_NRC_RESPONSE_PENDING:
              deadline = min(max_deadline, max(deadline, time.monotonic() + 2.0))
              reasm.reset()
              continue
            self.last_nrc = nrc
            key = f"0x{ecu_i:03X}:0x{did_i:04X}->0x{nrc:02X}"
            self.nrc_seen[key] = self.nrc_seen.get(key, 0) + 1
            got_nrc = True
            break
          if len(payload) >= 3 and payload[0] == 0x62 and payload[1] == did_hi and payload[2] == did_lo:
            return payload
        if got_nrc:
          break
      if got_nrc or attempt + 1 >= attempts:
        return b""
    return b""

  def get_hw_diag_summary(self) -> dict[str, Any]:
    try:
      st_now = self.can_io.read_state()
      self._last_state = dict(st_now)
    except Exception:
      st_now = dict(self._last_state)

    def _delta(key: str) -> int | None:
      a = self._open_state.get(key)
      b = st_now.get(key)
      if a is None or b is None:
        return None
      return max(0, int(b) - int(a))

    other_addrs = [f"0x{a:03X}" for a in sorted(self.bus1_other_rx.keys())[:12]]
    return {
      "harness_status": st_now.get("harness_status", self._open_state.get("harness_status", "unknown")),
      "sendcan_reader_ready": bool(self.sendcan_reader_ready),
      "tx_attempts": int(self.tx_attempts),
      "tx_delta": _delta("can1_tx_cnt"),
      "tx_echo_cnt": int(self.tx_echo_cnt),
      "tx_reject_cnt": int(self.tx_reject_cnt),
      "rx_delta": _delta("can1_rx_cnt"),
      "err_delta": _delta("can1_err_cnt"),
      "blk_delta": _delta("safety_tx_blocked"),
      "last_err": st_now.get("can1_last_err", "unknown"),
      "tec": st_now.get("can1_tec"),
      "rec": st_now.get("can1_rec"),
      "can1_fd": bool(st_now.get("can1_fd", False)),
      "nrc_seen": dict(self.nrc_seen),
      "bus1_other_addrs": other_addrs,
    }


def _usb_vid_pid_for_tty(dev_path: str, sys_tty_root: str = "/sys/class/tty") -> tuple[str, str]:
  """Walk sysfs parent chain from `/sys/class/tty/<name>/device` to read lowercase USB (vid, pid)."""
  name = os.path.basename(str(dev_path or ""))
  if not name:
    return "", ""
  sys_dev = os.path.join(sys_tty_root, name, "device")
  if not os.path.exists(sys_dev):
    return "", ""
  cur = os.path.realpath(sys_dev)
  for _ in range(6):
    vp = os.path.join(cur, "idVendor")
    pp = os.path.join(cur, "idProduct")
    if os.path.isfile(vp) and os.path.isfile(pp):
      try:
        with open(vp, "r", encoding="utf-8") as fv, open(pp, "r", encoding="utf-8") as fp:
          return fv.read().strip().lower(), fp.read().strip().lower()
      except OSError:
        return "", ""
    parent = os.path.dirname(cur)
    if parent == cur:
      break
    cur = parent
  return "", ""


def _usb_chip_label(vid: str, pid: str) -> str:
  v = str(vid or "").lower()
  p = str(pid or "").lower()
  if (v, p) in _USB_VID_PID_LABELS:
    return _USB_VID_PID_LABELS[(v, p)]
  return _USB_CHIP_LABELS.get(v, f"USB {v}:{p}" if v else "unknown")


def is_obd_usb_serial_port(dev_path: str, *, sys_tty_root: str = "/sys/class/tty") -> bool:
  """Return True only for whitelisted wired USB-Serial ELM327/STN bridges (never BT, modem, HUD, panda, GNSS)."""
  name = os.path.basename(str(dev_path or ""))
  if not (name.startswith("ttyUSB") or name.startswith("ttyACM")):
    return False
  vid, pid = _usb_vid_pid_for_tty(dev_path, sys_tty_root=sys_tty_root)
  if not vid or vid in _BLOCKED_USB_VIDS or (vid, pid) in _BLOCKED_USB_VID_PIDS:
    return False
  return (vid in _OBD_SERIAL_ALLOWED_VIDS) or ((vid, pid) in _OBD_SERIAL_ALLOWED_VID_PIDS)


def list_usb_obd_ports(
  *,
  dev_patterns: tuple[str, ...] = ("/dev/ttyUSB*", "/dev/ttyACM*"),
  sys_tty_root: str = "/sys/class/tty",
) -> list[dict[str, str]]:
  """Return sorted list of safe wired USB-Serial ELM327/STN adapter ports."""
  found: list[dict[str, str]] = []
  seen: set[str] = set()
  for pat in dev_patterns:
    for p in sorted(glob.glob(pat)):
      if p in seen:
        continue
      seen.add(p)
      if not is_obd_usb_serial_port(p, sys_tty_root=sys_tty_root):
        continue
      vid, pid = _usb_vid_pid_for_tty(p, sys_tty_root=sys_tty_root)
      found.append({
        "port": p,
        "vid": vid,
        "pid": pid,
        "chip": _usb_chip_label(vid, pid),
      })
  found.sort(key=lambda d: d["port"])
  return found


def _has_pyserial() -> bool:
  try:
    import serial  # noqa: F401
    return True
  except Exception:
    return False


def parse_elm327_uds_reply(resp: str, did: int) -> tuple[bytes, int | None]:
  """Parse ELM327/STN ASCII response -> `(full_62_payload_bytes, nrc_or_none)`.

  Handles single-frame replies, ISO-TP multi-frame (`01A\\n0:62C00B...\\n1:...`), leading
  `SEARCHING...` / `BUS INIT...` noise lines, and UDS negative responses (`7F 22 <nrc>`).
  """
  if not resp:
    return b"", None
  raw_s = str(resp).replace("\r", "\n").replace(">", "\n")
  clean_lines: list[str] = []
  for ln in raw_s.splitlines():
    st = ln.strip()
    if not st:
      continue
    up = st.upper()
    if up.startswith(("SEARCHING", "BUS INIT")):
      continue
    clean_lines.append(st)
  if not clean_lines:
    return b"", None

  joined = "\n".join(clean_lines)
  upper = joined.upper()
  echo = f"62{int(did) & 0xFFFF:04X}"
  if echo not in upper.replace(" ", "").replace("\n", ""):
    if any(tok in upper for tok in ("NO DATA", "UNABLE TO CONNECT", "STOPPED", "CAN ERROR")):
      return b"", None
    # Detect UDS Negative Response 7F 22 <nrc>
    compact_lines = [re.sub(r"^[0-9A-F]+:", "", ln.strip(), flags=re.I) for ln in clean_lines]
    hx_err = "".join(re.findall(r"[0-9A-Fa-f]{2}", "".join(compact_lines).replace(" ", ""))).upper()
    m_nrc = re.search(r"7F22([0-9A-F]{2})", hx_err)
    if m_nrc:
      return b"", int(m_nrc.group(1), 16)
    if "ERROR" in upper:
      return b"", None
    return b"", None

  total: int | None = None
  first_idx = 0
  if re.fullmatch(r"[0-9A-Fa-f]{3}", clean_lines[0]):
    total = int(clean_lines[0], 16)
    first_idx = 1
  else:
    m_hdr = re.match(r"^([0-9A-Fa-f]{3})\s+", clean_lines[0])
    if m_hdr:
      total = int(m_hdr.group(1), 16)
      clean_lines[0] = clean_lines[0][m_hdr.end():]

  body_parts: list[str] = []
  for ln in clean_lines[first_idx:]:
    stripped_ln = re.sub(r"^[0-9A-F]+:\s*", "", ln.strip(), flags=re.I)
    body_parts.append(stripped_ln)
  hx = "".join(re.findall(r"[0-9A-Fa-f]{2}", "".join(body_parts).replace(" ", ""))).upper()
  idx = hx.find(echo)
  if idx < 0:
    return b"", None
  hx_data = hx[idx + len(echo):]
  raw_body = bytes.fromhex(hx_data[:len(hx_data) - (len(hx_data) % 2)])
  if total is not None and total >= 3:
    raw_body = raw_body[:total - 3]
  if not raw_body:
    return b"", None
  return bytes((0x62, (int(did) >> 8) & 0xFF, int(did) & 0xFF)) + raw_body, None


class SerialElmLink:
  """Wired USB-Serial ELM327/STN link via pyserial with strict VID/PID safety guard & baud auto-probe."""

  def __init__(
    self,
    port: str = "",
    baudrate: int = 0,
    *,
    sys_tty_root: str = "/sys/class/tty",
    dev_patterns: tuple[str, ...] = ("/dev/ttyUSB*", "/dev/ttyACM*"),
  ) -> None:
    self.port = str(port or "").strip()
    self.baudrate = int(baudrate or 0)
    self.sys_tty_root = sys_tty_root
    self.dev_patterns = dev_patterns
    self.ser: Any = None
    self.active_baudrate: int = self.baudrate
    self.name = f"usb://{self.port or 'auto'}"

  def _validate_port_safety(self, port_path: str) -> None:
    base = os.path.basename(str(port_path or ""))
    if not (base.startswith("ttyUSB") or base.startswith("ttyACM")):
      raise ValueError(f"Disallowed USB OBD serial port: {port_path!r} (only /dev/ttyUSB* or /dev/ttyACM*)")
    vid, pid = _usb_vid_pid_for_tty(port_path, sys_tty_root=self.sys_tty_root)
    if vid in _BLOCKED_USB_VIDS or (vid, pid) in _BLOCKED_USB_VID_PIDS:
      raise ValueError(f"Blocked non-OBD USB device on {port_path} (VID:PID {vid}:{pid})")

  def open(self) -> None:
    import serial

    target = self.port
    if not target:
      ports = list_usb_obd_ports(dev_patterns=self.dev_patterns, sys_tty_root=self.sys_tty_root)
      if not ports:
        raise FileNotFoundError("유선 USB OBD-II 어댑터(/dev/ttyUSB*, /dev/ttyACM*)를 찾을 수 없습니다")
      target = ports[0]["port"]
    self._validate_port_safety(target)

    bauds = (self.baudrate,) if self.baudrate > 0 else USB_OBD_DEFAULT_BAUDRATES
    last_exc: Exception | None = None
    fallback_baud = bauds[0]
    for br in bauds:
      ser = None
      try:
        ser = serial.Serial(target, baudrate=int(br), timeout=0.1, write_timeout=1.5)
        if len(bauds) == 1:
          ser.reset_input_buffer()
          self.ser = ser
          self.port = target
          self.active_baudrate = int(br)
          self.name = f"usb://{target}@{int(br)}"
          return
        # Auto-probe baudrate with read-only ATI
        ser.reset_input_buffer()
        ser.write(b"ATI\r")
        ser.flush()
        buf = b""
        end = time.monotonic() + 0.8
        while b">" not in buf and time.monotonic() < end:
          chunk = ser.read(256)
          if chunk:
            buf += chunk
        txt = buf.decode("ascii", errors="ignore").upper()
        if any(tok in txt for tok in ("ELM", "STN", "OBD", "OK")):
          self.ser = ser
          self.port = target
          self.active_baudrate = int(br)
          self.name = f"usb://{target}@{int(br)}"
          return
        ser.close()
      except Exception as exc:
        last_exc = exc
        if ser is not None:
          with suppress(Exception):
            ser.close()

    # Fallback: open first configured baudrate cleanly if device didn't echo ATI in time
    if self.ser is None:
      try:
        ser = serial.Serial(target, baudrate=int(fallback_baud), timeout=0.1, write_timeout=1.5)
        ser.reset_input_buffer()
        self.ser = ser
        self.port = target
        self.active_baudrate = int(fallback_baud)
        self.name = f"usb://{target}@{int(fallback_baud)}"
      except Exception as exc:
        raise ConnectionError(f"USB OBD 포트 열기 실패 ({target}): {last_exc or exc}") from exc

  def cmd(self, text: str, wait_s: float = 2.0) -> str:
    if self.ser is None:
      raise ConnectionError("USB-Serial ELM327 link not open")
    self.ser.reset_input_buffer()
    self.ser.write((str(text) + "\r").encode("ascii"))
    self.ser.flush()
    buf = b""
    end = time.monotonic() + max(0.1, float(wait_s))
    while b">" not in buf and time.monotonic() < end:
      chunk = self.ser.read(256)
      if chunk:
        buf += chunk
    return buf.decode("ascii", errors="ignore")

  def close(self) -> None:
    ser = self.ser
    self.ser = None
    if ser is not None:
      with suppress(Exception):
        ser.close()


class UsbSerialObdClient:
  """Strict read-only ELM327/STN UDS 0x22 client over an independent wired USB-Serial adapter."""

  def __init__(
    self,
    link: Any | None = None,
    *,
    port: str = "",
    baudrate: int = 0,
    sys_tty_root: str = "/sys/class/tty",
  ) -> None:
    self.link = link if link is not None else SerialElmLink(port=port, baudrate=baudrate, sys_tty_root=sys_tty_root)
    self.port = str(port or getattr(self.link, "port", "") or "")
    self.baudrate = int(baudrate or getattr(self.link, "baudrate", 0) or 0)
    self.elm_version = ""
    self.name = getattr(self.link, "name", "USB-Serial OBD")
    self.transport_used = "usb_serial"
    self.header: int | None = None
    self.is_open = False
    self.tx_attempts = 0
    self.rx_ok_cnt = 0
    self.err_cnt = 0
    self.last_nrc: int | None = None
    self.nrc_seen: dict[str, int] = {}

  def _send_at(self, cmd: str, wait_s: float = 1.5) -> str:
    c = str(cmd or "").strip().upper()
    if not _SAFE_AT_RE.fullmatch(c):
      raise ValueError(f"Disallowed AT command for read-only USB OBD: {c!r}")
    return str(self.link.cmd(c, wait_s) or "")

  def open(
    self,
    *,
    on_trace: Callable[[str, str], None] | None = None,
  ) -> None:
    if on_trace is not None:
      on_trace(f"USB OBD 연결 시도 ({self.port or '자동 감지'})...", "info")
    self.link.open()
    self.port = str(getattr(self.link, "port", self.port) or self.port)
    self.baudrate = int(getattr(self.link, "active_baudrate", getattr(self.link, "baudrate", self.baudrate)) or self.baudrate)
    self.name = str(getattr(self.link, "name", f"usb://{self.port}") or f"usb://{self.port}")
    try:
      sp6_ok = False
      caf1_ok = False
      for c in ELM_INIT_CMDS:
        reply = self._send_at(c, 3.0 if c == "ATZ" else 1.2)
        up = reply.upper()
        if c == "ATZ":
          ver = re.sub(r"[\r\n>]+", " ", reply).strip()
          if ver and ("ELM" in up or "STN" in up or "OBD" in up):
            self.elm_version = ver[:48]
        elif c == "ATAL":
          # Older ELM327 clones may answer '?' for ATAL; tolerate gracefully.
          continue
        elif c == "ATSP6":
          sp6_ok = "OK" in up
        elif c == "ATCAF1":
          caf1_ok = "OK" in up
      if not self.elm_version:
        with suppress(Exception):
          ati = self._send_at("ATI", 1.0)
          ver = re.sub(r"[\r\n>]+", " ", ati).strip()
          if ver:
            self.elm_version = ver[:48]
      if not (sp6_ok and caf1_ok):
        raise ConnectionError(f"ELM327 초기화 실패 (ATSP6={sp6_ok}, ATCAF1={caf1_ok})")
      self.header = None
      self.is_open = True
      if on_trace is not None:
        v_tag = self.elm_version or "ELM327/STN"
        on_trace(f"USB OBD 연결 완료: {self.port}@{self.baudrate} ({v_tag})", "ok")
    except Exception:
      self.close()
      raise

  def close(self) -> None:
    self.is_open = False
    self.header = None
    with suppress(Exception):
      self.link.close()

  def read_did(
    self,
    ecu: int,
    did: int,
    wait_s: float = 1.2,
    *,
    service: int = 0x22,
    retries: int = 0,
  ) -> bytes:
    """Send a strictly read-only UDS 0x22 request over USB-Serial ELM327/STN."""
    validate_uds_read_request(ecu, service, did)
    ecu_i = int(ecu)
    did_i = int(did)
    req = f"22{did_i & 0xFFFF:04X}"
    if not _READ_REQ_RE.fullmatch(req):
      raise ValueError(f"Disallowed non-0x22 UDS command: {req!r}")
    self.last_nrc = None

    attempts = max(1, int(retries) + 1)
    pending_retried = False
    attempt = 0
    while attempt < attempts:
      if ecu_i != self.header:
        self._send_at(f"ATSH{ecu_i:03X}", 0.8)
        self._send_at(f"ATCRA{ecu_i + 8:03X}", 0.8)
        self.header = ecu_i
      self.tx_attempts += 1
      reply = str(self.link.cmd(req, wait_s) or "")
      if "CANERROR" in reply.replace(" ", "").upper():
        self.err_cnt += 1
        reply = str(self.link.cmd(req, wait_s) or "")
      payload, nrc = parse_elm327_uds_reply(reply, did_i)
      if payload:
        self.rx_ok_cnt += 1
        return payload
      if nrc is not None:
        if nrc == UDS_NRC_RESPONSE_PENDING and not pending_retried:
          pending_retried = True
          time.sleep(0.15)
          continue
        self.last_nrc = nrc
        key = f"0x{ecu_i:03X}:0x{did_i:04X}->0x{nrc:02X}"
        self.nrc_seen[key] = self.nrc_seen.get(key, 0) + 1
        return b""
      attempt += 1
    return b""

  def get_hw_diag_summary(self) -> dict[str, Any]:
    return {
      "transport": "usb_serial",
      "port": self.port,
      "baudrate": int(self.baudrate),
      "elm_version": self.elm_version,
      "tx_attempts": int(self.tx_attempts),
      "rx_ok_cnt": int(self.rx_ok_cnt),
      "err_cnt": int(self.err_cnt),
      "nrc_seen": dict(self.nrc_seen),
    }


def get_obd_log_dir(uds_cache_path: str | None = None) -> str:
  if uds_cache_path and os.path.abspath(uds_cache_path) != os.path.abspath(EV4_BMS_UDS_CACHE_PATH):
    return os.path.join(os.path.dirname(os.path.abspath(uds_cache_path)), "obd_logs")
  return EV4_OBD_LOG_DIR


def validate_obd_log_name(name: str) -> str:
  s = str(name or "").strip()
  if not _OBD_LOG_NAME_RE.fullmatch(s):
    raise ValueError(f"Invalid OBD log filename: {s!r}")
  return s


def _unique_obd_filename(log_dir: str, prefix: str, ext: str, now_wall: float | None = None) -> str:
  ts_str = datetime.fromtimestamp(time.time() if now_wall is None else now_wall).strftime("%Y%m%d_%H%M%S")
  cand = f"{prefix}_{ts_str}.{ext}"
  if not os.path.exists(os.path.join(log_dir, cand)):
    return cand
  for idx in range(1, 100):
    c2 = f"{prefix}_{ts_str}_{idx:02d}.{ext}"
    if not os.path.exists(os.path.join(log_dir, c2)):
      return c2
  return cand


def _try_decode_ascii(raw_body: bytes) -> str:
  if not raw_body:
    return ""
  printable = [b for b in raw_body if 32 <= b <= 126]
  if len(printable) >= max(4, int(len(raw_body) * 0.7)):
    txt = bytes(b if 32 <= b <= 126 else 32 for b in raw_body).decode("ascii", errors="ignore").strip()
    txt = re.sub(r"\s{2,}", " ", txt)
    return txt[:80]
  return ""


def prune_obd_logs(log_dir: str, *, active_name: str = "") -> int:
  """Enforce file count and 50 MB total size cap on OBD logs, never removing the active file."""
  if not log_dir or not os.path.isdir(log_dir):
    return 0
  sessions: list[tuple[float, int, str]] = []
  dumps: list[tuple[float, int, str]] = []
  for fn in os.listdir(log_dir):
    if not _OBD_LOG_NAME_RE.fullmatch(fn):
      continue
    fp = os.path.join(log_dir, fn)
    try:
      st = os.stat(fp)
    except OSError:
      continue
    item = (st.st_mtime, st.st_size, fn)
    if fn.startswith("obd_") and fn.endswith(".jsonl.gz"):
      sessions.append(item)
    elif fn.startswith("ecu_dump_") and fn.endswith(".json"):
      dumps.append(item)

  sessions.sort(key=lambda x: (x[0], x[2]), reverse=True)
  dumps.sort(key=lambda x: (x[0], x[2]), reverse=True)
  removed = 0

  def _unlink(fn: str) -> bool:
    if fn == active_name:
      return False
    try:
      os.unlink(os.path.join(log_dir, fn))
      return True
    except OSError:
      return False

  kept_sessions: list[tuple[float, int, str]] = []
  for idx, it in enumerate(sessions):
    if idx >= OBD_LOG_MAX_SESSIONS and _unlink(it[2]):
      removed += 1
    else:
      kept_sessions.append(it)

  kept_dumps: list[tuple[float, int, str]] = []
  for idx, it in enumerate(dumps):
    if idx >= OBD_DUMP_MAX_FILES and _unlink(it[2]):
      removed += 1
    else:
      kept_dumps.append(it)

  total_bytes = sum(x[1] for x in kept_sessions) + sum(x[1] for x in kept_dumps)
  for it in reversed(kept_sessions):
    if total_bytes <= OBD_LOG_MAX_TOTAL_BYTES:
      break
    if _unlink(it[2]):
      total_bytes -= it[1]
      removed += 1
  return removed


def list_obd_logs(log_dir: str, *, active_name: str = "") -> dict[str, Any]:
  sessions: list[dict[str, Any]] = []
  dumps: list[dict[str, Any]] = []
  total_bytes = 0
  if log_dir and os.path.isdir(log_dir):
    for fn in os.listdir(log_dir):
      if not _OBD_LOG_NAME_RE.fullmatch(fn):
        continue
      fp = os.path.join(log_dir, fn)
      try:
        st = os.stat(fp)
      except OSError:
        continue
      total_bytes += st.st_size
      entry = {
        "name": fn,
        "kind": "dump" if fn.startswith("ecu_dump_") else "session",
        "size_bytes": int(st.st_size),
        "mtime": round(st.st_mtime, 1),
        "modified_at": datetime.fromtimestamp(st.st_mtime).isoformat(timespec="seconds"),
        "active": fn == active_name,
      }
      if entry["kind"] == "dump":
        with suppress(Exception):
          with open(fp, "r", encoding="utf-8") as f:
            dj = json.load(f)
          entry["ecus_found"] = int(dj.get("ecus_found", 0))
          entry["dids_found"] = int(dj.get("dids_found", 0))
          entry["device"] = str(dj.get("device") or "")
        dumps.append(entry)
      else:
        sessions.append(entry)
  sessions.sort(key=lambda x: (x["mtime"], x["name"]), reverse=True)
  dumps.sort(key=lambda x: (x["mtime"], x["name"]), reverse=True)
  return {
    "log_dir": log_dir,
    "sessions": sessions,
    "dumps": dumps,
    "total_bytes": total_bytes,
    "max_sessions": OBD_LOG_MAX_SESSIONS,
    "max_dumps": OBD_DUMP_MAX_FILES,
    "max_total_mb": int(OBD_LOG_MAX_TOTAL_BYTES // (1024 * 1024)),
  }


def read_obd_log_bytes(log_dir: str, name: str) -> tuple[bytes, str]:
  valid = validate_obd_log_name(name)
  fp = os.path.join(log_dir, valid)
  if not os.path.isfile(fp):
    raise FileNotFoundError(valid)
  with open(fp, "rb") as f:
    data = f.read()
  ctype = "application/gzip" if valid.endswith(".gz") else "application/json; charset=utf-8"
  return data, ctype


def delete_obd_log(log_dir: str, name: str, *, active_name: str = "") -> bool:
  valid = validate_obd_log_name(name)
  if active_name and valid == active_name:
    raise ValueError("현재 녹화 중인 OBD 세션 파일은 삭제할 수 없습니다.")
  fp = os.path.join(log_dir, valid)
  if not os.path.isfile(fp):
    return False
  os.unlink(fp)
  return True


def inspect_obd_log(log_dir: str, name: str) -> dict[str, Any]:
  valid = validate_obd_log_name(name)
  fp = os.path.join(log_dir, valid)
  if not os.path.isfile(fp):
    raise FileNotFoundError(valid)
  if valid.endswith(".json"):
    with open(fp, "r", encoding="utf-8") as f:
      data = json.load(f)
    return {"kind": "dump", "name": valid, "size_bytes": os.path.getsize(fp), "dump": data}

  header: dict[str, Any] = {}
  footer: dict[str, Any] = {}
  records = 0
  raw_frame_count = 0
  dids_seen: set[str] = set()
  first_dec: dict[str, Any] = {}
  last_dec: dict[str, Any] = {}
  first_wall: float | None = None
  last_wall: float | None = None
  max_cell_diff_mv = 0
  temp_min: float | None = None
  temp_max: float | None = None
  with gzip.open(fp, "rt", encoding="utf-8", errors="replace") as gf:
    for line in gf:
      s = line.strip()
      if not s:
        continue
      try:
        obj = json.loads(s)
      except Exception:
        continue
      tp = obj.get("type")
      if tp == "header":
        header = obj
      elif tp == "footer":
        footer = obj
      elif tp == "frame":
        records += 1
        w = obj.get("wall")
        if isinstance(w, (int, float)):
          if first_wall is None:
            first_wall = float(w)
          last_wall = float(w)
        raw_d = obj.get("raw")
        if isinstance(raw_d, dict):
          raw_frame_count += len(raw_d)
          dids_seen.update(str(k) for k in raw_d.keys())
        dec = obj.get("dec")
        if isinstance(dec, dict):
          if not first_dec:
            first_dec = dict(dec)
          last_dec = dict(dec)
          cd = dec.get("cell_diff_mv")
          if isinstance(cd, (int, float)) and int(cd) > max_cell_diff_mv:
            max_cell_diff_mv = int(cd)
          tmin = dec.get("temp_min_c")
          if isinstance(tmin, (int, float)) and (temp_min is None or float(tmin) < temp_min):
            temp_min = float(tmin)
          tmax = dec.get("temp_max_c")
          if isinstance(tmax, (int, float)) and (temp_max is None or float(tmax) > temp_max):
            temp_max = float(tmax)
  dur_s = round(max(0.0, (last_wall - first_wall)), 1) if (first_wall is not None and last_wall is not None) else float(footer.get("duration_s", 0.0) or 0.0)
  return {
    "kind": "session",
    "name": valid,
    "size_bytes": os.path.getsize(fp),
    "header": header,
    "footer": footer,
    "records": records,
    "raw_frames": raw_frame_count,
    "duration_s": dur_s,
    "dids_seen": sorted(dids_seen),
    "start": {k: first_dec.get(k) for k in ("soc_pct", "soh_pct", "remaining_kwh", "pack_v", "cell_diff_mv", "tpms") if first_dec.get(k) is not None},
    "end": {k: last_dec.get(k) for k in ("soc_pct", "soh_pct", "remaining_kwh", "pack_v", "cell_diff_mv", "cells_populated", "op_time_hr", "cum_chg_kwh", "cum_dischg_kwh", "quick_charge_count", "normal_charge_count", "isolation_kohm", "tpms", "hvac_indoor_c", "hvac_outdoor_c") if last_dec.get(k) is not None},
    "max_cell_diff_mv": max_cell_diff_mv,
    "temp_min_c": temp_min,
    "temp_max_c": temp_max,
  }


def _compact_decoded_for_log(snap: dict[str, Any], *, full: bool = False) -> dict[str, Any]:
  keys = (
    "soc_pct", "bms_soc_pct", "pack_v", "current_a", "power_kw",
    "soh_pct", "remaining_kwh", "avail_chg_kw", "avail_dischg_kw",
    "temp_min_c", "temp_max_c", "batt_heater_temp_c", "isolation_kohm",
    "cell_min_mv", "cell_max_mv", "cell_diff_mv", "cells_populated",
    "aux_12v", "op_time_hr", "cum_chg_kwh", "cum_dischg_kwh",
    "quick_charge_count", "normal_charge_count",
    "obd_tpms", "obd_hvac_indoor_c", "obd_hvac_outdoor_c",
  )
  out: dict[str, Any] = {}
  for k in keys:
    v = snap.get(k)
    if v is not None and v != [] and v != 0:
      out_k = "tpms" if k == "obd_tpms" else ("hvac_indoor_c" if k == "obd_hvac_indoor_c" else ("hvac_outdoor_c" if k == "obd_hvac_outdoor_c" else k))
      out[out_k] = v
    elif k == "cell_diff_mv" and snap.get("cell_max_mv"):
      out[k] = int(v or 0)
  if full:
    cells = snap.get("cells_mv")
    if isinstance(cells, list) and any(cells):
      out["cells_mv"] = list(cells)
    mdet = snap.get("module_det_pct")
    if isinstance(mdet, list) and mdet:
      out["module_det_pct"] = list(mdet)
  return out


class Ev4ObdSessionLogger:
  """Crash-safe gzip JSONL session logger storing BOTH raw UDS hex frames and decoded EV4 telemetry."""

  def __init__(self, log_dir: str = EV4_OBD_LOG_DIR) -> None:
    self.log_dir = log_dir
    self._lock = threading.Lock()
    self._raw_f: Any = None
    self._gz_f: gzip.GzipFile | None = None
    self._filename: str = ""
    self._filepath: str = ""
    self._started_wall: float = 0.0
    self._last_wall: float = 0.0
    self._last_checkpoint_wall: float = 0.0
    self._last_flush_wall: float = 0.0
    self._records: int = 0
    self._raw_frame_total: int = 0
    self._last_raw_hex: dict[str, str] = {}
    self._source: str = ""
    self._device: str = ""

  def _open_new_locked(self, now_wall: float, source: str, device: str, elm_version: str) -> None:
    os.makedirs(self.log_dir, exist_ok=True)
    fn = _unique_obd_filename(self.log_dir, "obd", "jsonl.gz", now_wall)
    fp = os.path.join(self.log_dir, fn)
    raw_f = open(fp, "wb")
    gz_f = gzip.GzipFile(filename="", mode="wb", fileobj=raw_f, compresslevel=6)
    self._raw_f = raw_f
    self._gz_f = gz_f
    self._filename = fn
    self._filepath = fp
    self._started_wall = now_wall
    self._last_wall = now_wall
    self._last_checkpoint_wall = 0.0
    self._last_flush_wall = now_wall
    self._records = 0
    self._raw_frame_total = 0
    self._last_raw_hex = {}
    self._source = source
    self._device = device
    hdr = {
      "type": "header",
      "schema": 1,
      "started_at": datetime.fromtimestamp(now_wall).isoformat(timespec="seconds"),
      "started_wall": round(now_wall, 3),
      "source": source,
      "device": device,
      "elm": elm_version,
    }
    self._write_line_locked(hdr, flush=True)

  def _write_line_locked(self, obj: dict[str, Any], *, flush: bool = False) -> None:
    if self._gz_f is None:
      return
    line = (json.dumps(obj, ensure_ascii=False, separators=(",", ":")) + "\n").encode("utf-8")
    self._gz_f.write(line)
    if flush:
      self._gz_f.flush()
      if self._raw_f is not None:
        self._raw_f.flush()

  def record(
    self,
    raw_frames: dict[str, str],
    decoded_snap: dict[str, Any],
    *,
    source: str,
    device: str = "",
    elm_version: str = "",
    now_wall: float | None = None,
  ) -> bool:
    wall = time.time() if now_wall is None else float(now_wall)
    with self._lock:
      if self._gz_f is not None and (wall - self._last_wall) > OBD_LOG_IDLE_ROTATE_S:
        self._close_locked(wall)
      if self._gz_f is None:
        try:
          self._open_new_locked(wall, source, device, elm_version)
        except Exception:
          return False

      is_checkpoint = (self._records == 0) or ((wall - self._last_checkpoint_wall) >= OBD_LOG_CHECKPOINT_S)
      changed_raw: dict[str, str] = {}
      for k, hx in raw_frames.items():
        if hx and (is_checkpoint or self._last_raw_hex.get(k) != hx):
          changed_raw[k] = hx
        if hx:
          self._last_raw_hex[k] = hx

      if not changed_raw and not is_checkpoint:
        return False

      rec = {
        "type": "frame",
        "t": round(max(0.0, wall - self._started_wall), 2),
        "wall": round(wall, 3),
        "src": source,
        "full": is_checkpoint,
        "raw": dict(self._last_raw_hex) if is_checkpoint else changed_raw,
        "dec": _compact_decoded_for_log(decoded_snap, full=is_checkpoint),
      }
      self._records += 1
      self._raw_frame_total += len(rec["raw"])
      self._last_wall = wall
      if is_checkpoint:
        self._last_checkpoint_wall = wall
      need_flush = is_checkpoint or (self._records % 5 == 0) or ((wall - self._last_flush_wall) >= 10.0)
      try:
        self._write_line_locked(rec, flush=need_flush)
        if need_flush:
          self._last_flush_wall = wall
        return True
      except Exception:
        return False

  def _close_locked(self, now_wall: float | None = None) -> None:
    if self._gz_f is None and self._raw_f is None:
      return
    wall = time.time() if now_wall is None else float(now_wall)
    with suppress(Exception):
      if self._gz_f is not None:
        self._write_line_locked({
          "type": "footer",
          "ended_at": datetime.fromtimestamp(wall).isoformat(timespec="seconds"),
          "ended_wall": round(wall, 3),
          "duration_s": round(max(0.0, wall - self._started_wall), 1),
          "records": self._records,
          "raw_frames": self._raw_frame_total,
        }, flush=True)
        self._gz_f.close()
    with suppress(Exception):
      if self._raw_f is not None:
        self._raw_f.close()
    self._gz_f = None
    self._raw_f = None
    self._filename = ""
    self._filepath = ""
    self._last_raw_hex = {}
    with suppress(Exception):
      prune_obd_logs(self.log_dir)

  def close(self) -> None:
    with self._lock:
      self._close_locked()

  def get_active_filename(self) -> str:
    with self._lock:
      return self._filename

  def get_state(self) -> dict[str, Any]:
    with self._lock:
      size_b = 0
      if self._filepath and os.path.isfile(self._filepath):
        with suppress(OSError):
          size_b = int(os.path.getsize(self._filepath))
      return {
        "recording": self._gz_f is not None,
        "filename": self._filename,
        "records": self._records,
        "raw_frames": self._raw_frame_total,
        "size_bytes": size_b,
        "started_wall": round(self._started_wall, 1) if self._started_wall else 0.0,
        "last_wall": round(self._last_wall, 1) if self._last_wall else 0.0,
        "log_dir": self.log_dir,
      }


def run_ecu_discovery_scan(
  client: Any,
  *,
  log_dir: str = EV4_OBD_LOG_DIR,
  source: str = "harness",
  device: str = HARNESS_OBD_DEVICE_NAME,
  profiles: tuple[dict[str, Any], ...] = EV4_ECU_DISCOVERY_PROFILES,
  cancel_ev: threading.Event | None = None,
  on_progress: Callable[[dict[str, Any]], None] | None = None,
  on_trace: Callable[[str, str], None] | None = None,
) -> dict[str, Any]:
  """Run a 100% read-only (UDS 0x22) EV4 ECU discovery sweep and persist raw HEX dump JSON."""
  started_wall = time.time()
  total_ecus = len(profiles)
  ecus_out: list[dict[str, Any]] = []
  probed_total = 0
  found_total = 0
  cancelled = False

  if on_trace is not None:
    on_trace(f"3단계: 총 {total_ecus}개 ECU 읽기전용(UDS 0x22) 스캔 시작", "info")

  for idx, prof in enumerate(profiles):
    if cancel_ev is not None and cancel_ev.is_set():
      cancelled = True
      if on_trace is not None:
        on_trace("사용자 요청으로 스캔 중지됨", "warn")
      break
    ecu = int(prof["ecu"])
    name = str(prof.get("name") or f"0x{ecu:03X}")
    dids = [int(d) for d in prof.get("dids", ())]
    if not dids:
      continue

    def _emit_prog(cur_did: int = 0) -> None:
      if on_progress is not None:
        on_progress({
          "running": True,
          "progress_pct": int(round((idx / max(1, total_ecus)) * 100)),
          "current_ecu": f"0x{ecu:03X} {name}",
          "current_did": f"0x{cur_did:04X}" if cur_did else "",
          "ecu_index": idx + 1,
          "ecu_total": total_ecus,
          "probed": probed_total,
          "found": found_total,
        })

    _emit_prog(dids[0])
    probe_order: list[int] = [dids[0]]
    if 0xF187 in dids and 0xF187 != dids[0]:
      probe_order.append(0xF187)

    hits: list[dict[str, Any]] = []
    seen_dids: set[int] = set()
    alive = False
    for pdid in probe_order:
      if cancel_ev is not None and cancel_ev.is_set():
        cancelled = True
        break
      seen_dids.add(pdid)
      probed_total += 1
      _emit_prog(pdid)
      raw = client.read_did(ecu, pdid, wait_s=0.9)
      if raw:
        alive = True
        found_total += 1
        body = raw[3:] if len(raw) > 3 else b""
        asc = _try_decode_ascii(body)
        hits.append({
          "did": f"0x{pdid:04X}",
          "len": len(raw),
          "hex": raw.hex(),
          "ascii": asc,
        })
        if on_trace is not None:
          asc_tag = f" [{asc}]" if asc else ""
          on_trace(f"✓ 0x{ecu:03X} {name} · DID 0x{pdid:04X} ({len(raw)}B){asc_tag}", "ok")

    if cancelled:
      break

    if alive:
      for did in dids:
        if did in seen_dids:
          continue
        if cancel_ev is not None and cancel_ev.is_set():
          cancelled = True
          break
        seen_dids.add(did)
        probed_total += 1
        _emit_prog(did)
        raw = client.read_did(ecu, did, wait_s=1.2)
        if raw:
          found_total += 1
          body = raw[3:] if len(raw) > 3 else b""
          asc = _try_decode_ascii(body)
          hits.append({
            "did": f"0x{did:04X}",
            "len": len(raw),
            "hex": raw.hex(),
            "ascii": asc,
          })
          if on_trace is not None:
            asc_tag = f" [{asc}]" if asc else ""
            on_trace(f"✓ 0x{ecu:03X} {name} · DID 0x{did:04X} ({len(raw)}B){asc_tag}", "ok")
      if hits:
        hits.sort(key=lambda h: h["did"])
        ecus_out.append({
          "ecu": f"0x{ecu:03X}",
          "rx": f"0x{ecu + 8:03X}",
          "name": name,
          "dids_found": len(hits),
          "dids": hits,
        })
    elif on_trace is not None:
      on_trace(f"· 0x{ecu:03X} {name} 응답 없음 (건너뜀)", "info")

  ended_wall = time.time()
  dump = {
    "schema": 1,
    "readonly_only": True,
    "started_at": datetime.fromtimestamp(started_wall).isoformat(timespec="seconds"),
    "ended_at": datetime.fromtimestamp(ended_wall).isoformat(timespec="seconds"),
    "duration_s": round(max(0.0, ended_wall - started_wall), 1),
    "cancelled": cancelled,
    "source": source,
    "device": device,
    "elm": getattr(client, "elm_version", HARNESS_OBD_ELM_VERSION),
    "ecus_probed": total_ecus,
    "dids_probed": probed_total,
    "ecus_found": len(ecus_out),
    "dids_found": found_total,
    "ecus": ecus_out,
  }
  os.makedirs(log_dir, exist_ok=True)
  fn = _unique_obd_filename(log_dir, "ecu_dump", "json", ended_wall)
  fp = os.path.join(log_dir, fn)
  tmp = f"{fp}.tmp.{os.getpid()}"
  with open(tmp, "w", encoding="utf-8") as f:
    json.dump(dump, f, ensure_ascii=False, indent=2)
  os.replace(tmp, fp)
  prune_obd_logs(log_dir)
  if on_trace is not None:
    lvl = "ok" if found_total > 0 else "warn"
    on_trace(
      f"스캔 {'중지' if cancelled else '완료'}: ECU {len(ecus_out)}종 · DID {found_total}개 → {fn}",
      lvl,
    )
  return {"filename": fn, "filepath": fp, "dump": dump}


class Ev4ObdController:
  """Dual-transport read-only EV4 OBD-II controller: offroad harness (`comma power v3`) + wired USB-Serial ELM327/STN."""

  def __init__(
    self,
    *,
    conf_path: str | None = None,
    uds_cache_path: str = EV4_BMS_UDS_CACHE_PATH,
    log_dir: str | None = None,
    on_update: Callable[[dict[str, Any]], None] | None = None,
    can_io_factory: Callable[[], Any] | None = None,
    lease_path: str = HARNESS_OBD_LEASE_PATH,
    park_pause_lease_path: str = HARNESS_OBD_PARK_PAUSE_PATH,
    usb_port_lister: Callable[[], list[dict[str, str]]] | None = None,
    usb_client_factory: Callable[[str, int], Any] | None = None,
  ) -> None:
    self.conf_path = conf_path
    self.uds_cache_path = uds_cache_path
    self.log_dir = log_dir or get_obd_log_dir(uds_cache_path)
    self.on_update = on_update
    self._can_io_factory = can_io_factory
    self.lease_path = lease_path
    self.park_pause_lease_path = park_pause_lease_path
    self._park_pause_lease = HarnessObdLease(path=self.park_pause_lease_path, ttl_s=HARNESS_OBD_PARK_PAUSE_TTL_S)
    self._usb_port_lister = usb_port_lister
    self._usb_client_factory = usb_client_factory
    self._lock = threading.Lock()
    self._config: dict[str, Any] = load_obd_config(conf_path)
    self._stop_ev = threading.Event()
    self._wake_ev = threading.Event()
    self._manual_poll_req_ev = threading.Event()
    self._ecu_scan_req_ev = threading.Event()
    self._ecu_scan_cancel_ev = threading.Event()
    self._thread: threading.Thread | None = None
    self._decoder = Ev4BatteryDecoder(uds_cache_path=uds_cache_path, snapshot_path=None)
    self._logger = Ev4ObdSessionLogger(log_dir=self.log_dir)

    self._state: str = "idle"
    self._active_transport: str = "harness"
    self._device_name: str = HARNESS_OBD_DEVICE_NAME
    self._last_error: str = ""
    self._last_poll_wall: float = 0.0
    self._poll_ok_count: int = 0
    self._poll_err_count: int = 0
    self._is_onroad: bool = False
    self._harness_connected: bool = False
    self._car_voltage_v: float | None = None
    self._ignition_line: bool = False
    self._safety_model: str = "unknown"
    self._safety_elm327: bool = False
    self._gear_park: bool = False
    self._standstill: bool = False
    self._engaged: bool = False
    self._park_diag_ready: bool = False
    self._park_pause_active: bool = False
    self._last_hw_diag: dict[str, Any] = {}
    self._state_seen: bool = False
    self._usb_client: Any = None
    self._usb_ports: list[dict[str, str]] = []
    self._usb_last_port_scan_mono: float = 0.0
    self._usb_connected: bool = False
    self._usb_port_active: str = ""
    self._usb_baudrate: int = 0
    self._usb_elm_version: str = ""
    self._usb_live_active: bool = False
    self._usb_backoff_until: float = 0.0
    self._usb_fail_streak: int = 0
    self._usb_last_live_mono: float = 0.0
    self._usb_last_fast_mono: float = 0.0
    self._usb_last_slow_mono: float = 0.0
    self._trace: list[dict[str, Any]] = []
    self._poll_progress: dict[str, Any] = {
      "running": False,
      "step": "",
      "done": 0,
      "total": 0,
      "got": 0,
    }
    self._ecu_scan_status: dict[str, Any] = {
      "running": False,
      "progress_pct": 0,
      "current_ecu": "",
      "current_did": "",
      "ecu_index": 0,
      "ecu_total": len(EV4_ECU_DISCOVERY_PROFILES),
      "probed": 0,
      "found": 0,
      "last_file": "",
      "last_ecus_found": 0,
      "last_dids_found": 0,
      "error": "",
    }

  def _push_trace(self, msg: str, level: str = "info") -> None:
    entry = {
      "t": datetime.now().strftime("%H:%M:%S"),
      "level": level if level in ("info", "ok", "warn", "err") else "info",
      "msg": str(msg)[:220],
    }
    with self._lock:
      self._trace.append(entry)
      if len(self._trace) > 40:
        del self._trace[:-40]

  def _make_can_io(self) -> Any:
    if self._can_io_factory is not None:
      return self._can_io_factory()
    return CerealHarnessCanIo()

  def _refresh_usb_ports(self, *, force: bool = False) -> list[dict[str, str]]:
    now = time.monotonic()
    with self._lock:
      if not force and self._usb_last_port_scan_mono > 0.0 and (now - self._usb_last_port_scan_mono) < 2.0:
        return list(self._usb_ports)
    try:
      ports = self._usb_port_lister() if self._usb_port_lister is not None else list_usb_obd_ports()
    except Exception:
      ports = []
    with self._lock:
      self._usb_ports = list(ports)
      self._usb_last_port_scan_mono = now
    return list(ports)

  def _make_usb_client(self, port: str, baudrate: int) -> Any:
    if self._usb_client_factory is not None:
      return self._usb_client_factory(port, baudrate)
    return UsbSerialObdClient(port=port, baudrate=baudrate)

  def _usb_available_locked(self, cfg: dict[str, Any] | None = None) -> bool:
    c = self._config if cfg is None else cfg
    if not c.get("usb_enabled", True):
      return False
    return bool(self._usb_connected or self._usb_ports)

  def _close_usb_client(self) -> None:
    cli = self._usb_client
    self._usb_client = None
    if cli is not None:
      with suppress(Exception):
        cli.close()
    with self._lock:
      self._usb_connected = False
      self._usb_live_active = False
      self._usb_port_active = ""
      self._usb_baudrate = 0
      self._usb_elm_version = ""
      if self._active_transport == "usb_serial":
        self._active_transport = "harness"
        self._device_name = HARNESS_OBD_DEVICE_NAME

  def _ensure_usb_client(self, cfg: dict[str, Any]) -> Any | None:
    if not cfg.get("usb_enabled", True):
      if self._usb_client is not None:
        self._close_usb_client()
      return None
    if self._usb_client is not None and getattr(self._usb_client, "is_open", True):
      return self._usb_client
    now = time.monotonic()
    if now < self._usb_backoff_until:
      return None
    req_port = str(cfg.get("usb_port") or "").strip()
    ports = self._refresh_usb_ports(force=False)
    target_port = req_port if req_port else (ports[0]["port"] if ports else "")
    if not target_port:
      return None
    req_baud = int(cfg.get("usb_baudrate") or 0)
    cli = self._make_usb_client(target_port, req_baud)
    try:
      cli.open(on_trace=self._push_trace)
    except Exception as exc:
      with suppress(Exception):
        cli.close()
      self._usb_fail_streak += 1
      backoff_s = (3.0, 10.0, 30.0)[min(2, self._usb_fail_streak - 1)]
      self._usb_backoff_until = time.monotonic() + backoff_s
      self._push_trace(f"USB OBD 연결 실패 ({backoff_s:.0f}초 후 재시도): {str(exc)[:140]}", "warn")
      with self._lock:
        self._usb_connected = False
        self._usb_live_active = False
        self._last_error = f"USB OBD 연결 실패: {str(exc)[:140]}"
      return None
    self._usb_client = cli
    self._usb_fail_streak = 0
    self._usb_backoff_until = 0.0
    self._usb_last_live_mono = 0.0
    self._usb_last_fast_mono = 0.0
    self._usb_last_slow_mono = 0.0
    active_p = str(getattr(cli, "port", target_port) or target_port)
    active_br = int(getattr(cli, "baudrate", req_baud) or req_baud)
    elm_v = str(getattr(cli, "elm_version", "") or "")
    with self._lock:
      self._usb_connected = True
      self._usb_port_active = active_p
      self._usb_baudrate = active_br
      self._usb_elm_version = elm_v
      self._active_transport = "usb_serial"
      self._device_name = f"USB OBD ({active_p})"
      self._last_error = ""
    return cli

  def _update_vehicle_state(self, st: dict[str, Any]) -> None:
    with self._lock:
      self._state_seen = True
      self._is_onroad = bool(st.get("is_onroad", False))
      self._harness_connected = bool(st.get("harness_connected", False))
      v = st.get("car_voltage_v")
      self._car_voltage_v = float(v) if v is not None else None
      self._ignition_line = bool(st.get("ignition_line", False))
      self._safety_model = str(st.get("safety_model") or "unknown")
      self._safety_elm327 = bool(st.get("safety_elm327", False))
      self._gear_park = bool(st.get("gear_park", False))
      self._standstill = bool(st.get("standstill", False))
      self._engaged = bool(st.get("engaged", False))
      self._park_diag_ready = bool(st.get("park_diag_ready", False))

  def _comma_power_detected_locked(self) -> bool:
    if not self._harness_connected or self._car_voltage_v is None or self._car_voltage_v < 9.0:
      return False
    return (
      (not self._ignition_line)
      or (self._poll_ok_count > 0)
      or (self._decoder.obd_source == "harness")
    )

  def start(self) -> None:
    with self._lock:
      if self._thread is not None and self._thread.is_alive():
        return
      self._stop_ev.clear()
      self._wake_ev.clear()
      self._thread = threading.Thread(target=self._run_loop, name="ev4_obd", daemon=True)
      self._thread.start()

  def stop(self) -> None:
    self._stop_ev.set()
    self._ecu_scan_cancel_ev.set()
    self._wake_ev.set()
    t = self._thread
    if t is not None and t.is_alive():
      t.join(timeout=3.0)
    self._thread = None
    self._close_usb_client()
    HarnessObdLease(path=self.lease_path).release()
    self._park_pause_lease.release()
    self._logger.close()

  def get_config(self) -> dict[str, Any]:
    with self._lock:
      return dict(self._config)

  def update_config(self, updates: dict[str, Any]) -> dict[str, Any]:
    nxt = save_obd_config(updates, self.conf_path)
    with self._lock:
      prev_usb = (self._config.get("usb_port"), self._config.get("usb_baudrate"), self._config.get("usb_enabled"))
      self._config = dict(nxt)
      self._last_error = ""
    if not nxt.get("logging_enabled", True):
      self._logger.close()
    new_usb = (nxt.get("usb_port"), nxt.get("usb_baudrate"), nxt.get("usb_enabled"))
    if new_usb != prev_usb:
      self._usb_backoff_until = 0.0
      self._usb_fail_streak = 0
      self._close_usb_client()
    self._wake_ev.set()
    return nxt

  def request_manual_poll(self) -> dict[str, Any]:
    park_pause = False
    usb_mode = False
    self._refresh_usb_ports(force=False)
    with self._lock:
      if self._usb_available_locked():
        usb_mode = True
        self._last_error = ""
        err_out = False
      elif self._is_onroad:
        if self._park_diag_ready:
          park_pause = True
          self._last_error = ""
          err_out = False
        else:
          msg = "주행 중에는 OBD 진단을 실행할 수 없습니다 (기어 P단 정차 + 오픈파일럿 해제 또는 시동 OFF에서 실행하세요)"
          self._last_error = msg
          err_out = True
      elif self._state_seen and (not self._harness_connected or (self._car_voltage_v is not None and self._car_voltage_v < 9.0)):
        v_txt = f"{self._car_voltage_v:.1f}V" if self._car_voltage_v is not None else "--V"
        msg = f"차량 하네스 미연결 (현재 {v_txt} · 차량에 콤마 파워 v3 연결 후 오프로드에서 실행하세요)"
        self._last_error = msg
        err_out = True
      else:
        self._last_error = ""
        err_out = False
    if err_out:
      self._push_trace(msg, "err")
      return {"ok": False, "error": msg}
    if usb_mode:
      self._push_trace("USB OBD 정밀 진단(1회) 요청 접수 — Bus 1 무간섭 실행", "info")
    elif park_pause:
      self._push_trace("0단계: P단 정차(시동 ON) 확인 — 일시 오프로드 전환 후 OBD 진단 대기열 진입", "info")
    else:
      self._push_trace("정밀 진단(1회) 요청 접수 — 하네스 OBD 대기열 진입", "info")
    self._manual_poll_req_ev.set()
    self._wake_ev.set()
    self.start()
    out: dict[str, Any] = {"ok": True, "queued": True, "park_pause": park_pause}
    if usb_mode:
      out["usb_serial"] = True
    return out

  def request_ecu_dump(self) -> dict[str, Any]:
    park_pause = False
    usb_mode = False
    self._refresh_usb_ports(force=False)
    with self._lock:
      if self._usb_available_locked():
        usb_mode = True
        err_out = False
      elif self._is_onroad:
        if self._park_diag_ready:
          park_pause = True
          err_out = False
        else:
          msg = "주행 중에는 OBD 진단을 실행할 수 없습니다 (기어 P단 정차 + 오픈파일럿 해제 또는 시동 OFF에서 실행하세요)"
          self._ecu_scan_status.update({"running": False, "error": msg})
          err_out = True
      elif self._state_seen and (not self._harness_connected or (self._car_voltage_v is not None and self._car_voltage_v < 9.0)):
        v_txt = f"{self._car_voltage_v:.1f}V" if self._car_voltage_v is not None else "--V"
        msg = f"차량 하네스 미연결 (현재 {v_txt} · 차량에 콤마 파워 v3 연결 후 오프로드에서 실행하세요)"
        self._ecu_scan_status.update({"running": False, "current_ecu": "하네스 미연결", "current_did": "", "error": msg})
        err_out = True
      else:
        err_out = False
    if err_out:
      self._push_trace(msg, "err")
      return self.get_ecu_scan_status()
    with self._lock:
      if self._ecu_scan_status.get("running"):
        return {**self._ecu_scan_status, "trace": list(self._trace)}
      self._ecu_scan_status.update({
        "running": True,
        "progress_pct": 0,
        "current_ecu": (
          "USB OBD 연결 준비중..." if usb_mode
          else ("P단 일시 오프로드 전환 준비중..." if park_pause else "하네스 OBD 연결 준비중...")
        ),
        "current_did": "",
        "ecu_index": 0,
        "ecu_total": len(EV4_ECU_DISCOVERY_PROFILES),
        "probed": 0,
        "found": 0,
        "error": "",
      })
    if usb_mode:
      self._push_trace("USB OBD 14개 ECU 전체 읽기전용 스캔 요청 접수", "info")
    elif park_pause:
      self._push_trace("0단계: P단 정차(시동 ON) 확인 — 일시 오프로드 전환 후 OBD 진단 대기열 진입", "info")
    else:
      self._push_trace("14개 ECU 전체 읽기전용 스캔 요청 접수", "info")
    self._ecu_scan_cancel_ev.clear()
    self._ecu_scan_req_ev.set()
    self._wake_ev.set()
    self.start()
    return self.get_ecu_scan_status()

  def cancel_ecu_dump(self) -> dict[str, Any]:
    self._ecu_scan_cancel_ev.set()
    self._ecu_scan_req_ev.clear()
    self._push_trace("스캔 중지 요청됨", "warn")
    return self.get_ecu_scan_status()

  def get_ecu_scan_status(self) -> dict[str, Any]:
    with self._lock:
      return {**self._ecu_scan_status, "trace": list(self._trace)}

  def list_logs(self) -> dict[str, Any]:
    active_fn = self._logger.get_active_filename()
    info = list_obd_logs(self.log_dir, active_name=active_fn)
    info["logger"] = self._logger.get_state()
    info["ecu_scan"] = self.get_ecu_scan_status()
    return info

  def read_log_bytes(self, name: str) -> tuple[bytes, str]:
    return read_obd_log_bytes(self.log_dir, name)

  def inspect_log(self, name: str) -> dict[str, Any]:
    return inspect_obd_log(self.log_dir, name)

  def delete_log(self, name: str) -> bool:
    return delete_obd_log(self.log_dir, name, active_name=self._logger.get_active_filename())

  def get_status(self) -> dict[str, Any]:
    self._refresh_usb_ports(force=False)
    with self._lock:
      cfg = dict(self._config)
      self._decoder.load_uds_cache(only_if_newer=True)
      cp_det = self._comma_power_detected_locked()
      usb_conn = bool(self._usb_connected)
      active_tr = "usb_serial" if usb_conn else "harness"
      eff_state = self._state if (cfg.get("enabled") or cfg.get("usb_enabled") or self._state in ("polling", "scanning", "usb_live", "error")) else "off"
      return {
        "config": cfg,
        "state": eff_state,
        "connected": bool(cp_det or usb_conn),
        "active_transport": active_tr,
        "device_name": self._device_name,
        "usb_connected": usb_conn,
        "usb_live_active": bool(self._usb_live_active),
        "usb_port_active": self._usb_port_active,
        "usb_baudrate": int(self._usb_baudrate),
        "usb_elm_version": self._usb_elm_version,
        "usb_ports": list(self._usb_ports),
        "pyserial_ok": _has_pyserial(),
        "is_onroad": self._is_onroad,
        "harness_connected": self._harness_connected,
        "car_voltage_v": self._car_voltage_v,
        "ignition_line": self._ignition_line,
        "safety_model": self._safety_model,
        "safety_elm327": self._safety_elm327,
        "gear_park": self._gear_park,
        "standstill": self._standstill,
        "engaged": self._engaged,
        "park_diag_ready": self._park_diag_ready,
        "park_pause_active": self._park_pause_active,
        "comma_power_detected": cp_det,
        "last_error": self._last_error,
        "last_poll_wall": self._last_poll_wall,
        "poll_ok_count": self._poll_ok_count,
        "poll_err_count": self._poll_err_count,
        "dids_seen": sorted(self._decoder.uds_raw_dids.keys()),
        "soh_pct": self._decoder.soh_pct,
        "remaining_kwh": self._decoder.remaining_kwh,
        "cells_populated": sum(1 for v in self._decoder.cells_mv if v > 0),
        "tpms": list(self._decoder.obd_tpms),
        "hvac_indoor_c": self._decoder.obd_hvac_indoor_c,
        "hvac_outdoor_c": self._decoder.obd_hvac_outdoor_c,
        "logger": self._logger.get_state(),
        "poll_progress": dict(self._poll_progress),
        "ecu_scan": dict(self._ecu_scan_status),
        "last_hw_diag": dict(self._last_hw_diag),
        "trace": list(self._trace),
      }

  def poll_usb_live_cycle(
    self,
    client: Any,
    *,
    include_fast: bool = False,
    include_slow: bool = False,
    source: str = "usb_serial",
  ) -> int:
    """Poll real-time TPMS/HVAC temperatures (+ optional BMS fast/slow) over wired USB-Serial OBD."""
    queries: list[tuple[int, int]] = list(EV4_OBD_LIVE_ONROAD_QUERIES)
    if include_fast:
      queries.extend(EV4_OBD_FAST_QUERIES)
    if include_slow:
      queries.extend(EV4_OBD_SLOW_QUERIES)
    got = 0
    raw_frames: dict[str, str] = {}
    with self._lock:
      log_on = bool(self._config.get("logging_enabled", True))
      dev_name = str(getattr(client, "name", "") or self._device_name or "USB-Serial OBD")
      self._decoder.load_uds_cache(only_if_newer=True)
    for ecu, did in queries:
      if self._stop_ev.is_set():
        break
      raw = client.read_did(ecu, did, wait_s=1.0, retries=0)
      if raw:
        raw_frames[f"{ecu:03x}:{did:04x}"] = raw.hex()
        with self._lock:
          if self._decoder.ingest_uds_reply(ecu, did, raw, source=source, save=False):
            got += 1
    self._capture_hw_diag(client)
    if got > 0:
      with self._lock:
        self._decoder.save_uds_cache()
        self._last_poll_wall = time.time()
        self._poll_ok_count += 1
        snap = self._decoder.to_dict()
      if log_on:
        self._logger.record(
          raw_frames,
          snap,
          source=source,
          device=dev_name,
          elm_version=getattr(client, "elm_version", "usb-elm327"),
        )
      if self.on_update is not None:
        with suppress(Exception):
          self.on_update(snap)
    return got

  def poll_once(
    self,
    client: Any,
    source: str = "harness",
    *,
    include_med: bool = True,
    include_slow: bool = True,
  ) -> int:
    queries: list[tuple[int, int]] = list(EV4_OBD_FAST_QUERIES)
    if include_med:
      queries.extend(EV4_OBD_MED_QUERIES)
    if include_slow:
      queries.extend(EV4_OBD_SLOW_QUERIES)
    total_q = len(queries)
    got = 0
    raw_frames: dict[str, str] = {}
    with self._lock:
      log_on = bool(self._config.get("logging_enabled", True))
      dev_name = self._device_name or HARNESS_OBD_DEVICE_NAME
      self._decoder.load_uds_cache(only_if_newer=True)
      self._poll_progress = {"running": True, "step": "시작", "done": 0, "total": total_q, "got": 0}
    self._push_trace(f"3단계: 정밀 진단 시작 (총 {total_q}개 DID 조회)", "info")
    try:
      for idx, (ecu, did) in enumerate(queries):
        if self._stop_ev.is_set():
          break
        step_lbl = f"0x{ecu:03X}:0x{did:04X}"
        with self._lock:
          self._poll_progress = {"running": True, "step": step_lbl, "done": idx, "total": total_q, "got": got}
        retries = 1 if (ecu, did) in EV4_OBD_FAST_QUERIES else 0
        raw = client.read_did(ecu, did, wait_s=1.2, retries=retries)
        if raw:
          raw_frames[f"{ecu:03x}:{did:04x}"] = raw.hex()
          with self._lock:
            if self._decoder.ingest_uds_reply(ecu, did, raw, source=source, save=False):
              got += 1
          self._push_trace(f"✓ 응답 수신 {step_lbl} ({len(raw)}B)", "ok")
        else:
          nrc = getattr(client, "last_nrc", None)
          if nrc is not None:
            self._push_trace(f"· NRC 0x{int(nrc):02X} 거부 {step_lbl}", "warn")
          else:
            self._push_trace(f"· 무응답 {step_lbl}", "info")
        with self._lock:
          self._poll_progress = {"running": True, "step": step_lbl, "done": idx + 1, "total": total_q, "got": got}
      self._capture_hw_diag(client)
      if got > 0:
        with self._lock:
          self._decoder.save_uds_cache()
          self._last_poll_wall = time.time()
          self._poll_ok_count += 1
          snap = self._decoder.to_dict()
        if log_on:
          self._logger.record(
            raw_frames,
            snap,
            source=source,
            device=dev_name,
            elm_version=getattr(client, "elm_version", HARNESS_OBD_ELM_VERSION),
          )
        if self.on_update is not None:
          with suppress(Exception):
            self.on_update(snap)
        self._push_trace(f"정밀 진단 완료: {got}/{total_q}개 DID 수신 및 저장됨", "ok")
      else:
        self._push_trace(
          "응답 없음 (차량 ECU 슬립 상태 — 시동 OFF 직후 1~2분 내 또는 충전 중 재시도)",
          "warn",
        )
      return got
    finally:
      with self._lock:
        self._poll_progress["running"] = False

  def _run_with_lease(
    self,
    can_io: Any,
    fn: Callable[[HarnessObdClient], None],
    *,
    mode_state: str,
    on_keepalive: Callable[[], Any] | None = None,
  ) -> None:
    st0 = can_io.read_state()
    if not st0.get("harness_connected", True) or (st0.get("car_voltage_v") is not None and float(st0["car_voltage_v"]) < 9.0):
      msg = f"차량 하네스 미연결 (현재 {st0.get('car_voltage_v')}V · 차량 연결 후 오프로드에서 실행)"
      self._push_trace(msg, "err")
      with self._lock:
        self._state = "error"
        self._last_error = msg[:180]
        self._poll_err_count += 1
      raise RuntimeError(msg)
    client = HarnessObdClient(can_io, lease_path=self.lease_path, on_keepalive=on_keepalive)
    with self._lock:
      self._state = mode_state
      self._last_error = ""
    try:
      client.open(wait_elm_s=2.5, on_trace=self._push_trace)
      fn(client)
      with self._lock:
        self._state = "idle"
    except Exception as exc:
      self._push_trace(f"오류: {str(exc)[:180]}", "err")
      with self._lock:
        self._state = "error"
        self._last_error = str(exc)[:180]
        self._poll_err_count += 1
      raise
    finally:
      client.close()

  def _run_with_optional_park_pause(
    self,
    can_io: Any,
    fn: Callable[[HarnessObdClient], None],
    *,
    mode_state: str,
    cancel_ev: threading.Event | None = None,
  ) -> bool:
    st0 = can_io.read_state()
    self._update_vehicle_state(st0)
    if not st0.get("is_onroad"):
      self._run_with_lease(can_io, fn, mode_state=mode_state)
      return False

    if not st0.get("park_diag_ready"):
      msg = "기어 P단 정차 · 미주행 상태에서만 시동 ON OBD 진단이 가능합니다"
      self._push_trace(msg, "err")
      with self._lock:
        self._state = "error"
        self._last_error = msg
        self._poll_err_count += 1
      raise RuntimeError(msg)

    with self._lock:
      self._park_pause_active = True
      self._state = mode_state
      self._last_error = ""
    self._push_trace("0단계: P단 정차 확인 → 일시 오프로드 전환 대기 (시동 ON 유지 · 릴레이 순정 직결)...", "info")
    try:
      self._park_pause_lease.refresh()
      deadline = time.monotonic() + 10.0
      entered_offroad = False
      while time.monotonic() < deadline:
        if self._stop_ev.is_set() or (cancel_ev is not None and cancel_ev.is_set()):
          raise RuntimeError("사용자에 의해 P단 OBD 진단이 중단되었습니다")
        self._park_pause_lease.refresh()
        st = can_io.read_state()
        self._update_vehicle_state(st)
        if not st.get("is_onroad"):
          entered_offroad = True
          break
        if st.get("car_state_valid", True) and not st.get("park_diag_ready"):
          raise RuntimeError("기어/정차 상태 변경 감지 — 안전을 위해 P단 OBD 진단을 중단했습니다")
        time.sleep(0.1)
      if not entered_offroad:
        raise TimeoutError("일시 오프로드 전환 시간 초과 (콤마4 재부팅 후 다시 시도하세요)")
      self._push_trace("0단계 완료: 일시 오프로드 전환 완료 (시동 ON · EV4 CGW 활성)", "ok")
      settle_deadline = time.monotonic() + 1.5
      while time.monotonic() < settle_deadline:
        if self._stop_ev.is_set() or (cancel_ev is not None and cancel_ev.is_set()):
          raise RuntimeError("사용자에 의해 P단 OBD 진단이 중단되었습니다")
        self._park_pause_lease.refresh()
        time.sleep(0.1)
      self._run_with_lease(
        can_io,
        fn,
        mode_state=mode_state,
        on_keepalive=self._park_pause_lease.refresh,
      )
      return True
    except Exception as exc:
      self._push_trace(f"P단 진단 중단/오류: {str(exc)[:180]}", "err")
      with self._lock:
        self._state = "error"
        self._last_error = str(exc)[:180]
        self._poll_err_count += 1
      raise
    finally:
      self._park_pause_lease.release()
      with self._lock:
        self._park_pause_active = False
      self._push_trace("종료: P단 일시 오프로드 해제 → 정상 주행 대기(Onroad) 자동 복귀", "info")

  def _capture_hw_diag(self, client: Any) -> None:
    if not hasattr(client, "get_hw_diag_summary"):
      return
    try:
      hw = client.get_hw_diag_summary()
    except Exception:
      return
    with self._lock:
      self._last_hw_diag = dict(hw)
    msg = (
      f"하드웨어 확인: TX +{hw.get('tx_delta')}(echo {hw.get('tx_echo_cnt', 0)}, 차단 {hw.get('blk_delta')}) · "
      f"RX +{hw.get('rx_delta')} · ERR +{hw.get('err_delta')}({hw.get('last_err')}) · "
      f"harness={hw.get('harness_status')}"
    )
    if hw.get("nrc_seen"):
      msg += f" · NRC={hw['nrc_seen']}"
    if hw.get("bus1_other_addrs"):
      msg += f" · Bus1기타={hw['bus1_other_addrs']}"
    self._push_trace(msg, "info")

  def _execute_ecu_dump_on_client(
    self,
    client: Any,
    *,
    source: str = "harness",
    device: str = HARNESS_OBD_DEVICE_NAME,
  ) -> None:
    def _cb(prog: dict[str, Any]) -> None:
      with self._lock:
        self._ecu_scan_status.update(prog)

    try:
      res = run_ecu_discovery_scan(
        client,
        log_dir=self.log_dir,
        source=source,
        device=device,
        cancel_ev=self._ecu_scan_cancel_ev,
        on_progress=_cb,
        on_trace=self._push_trace,
      )
      self._capture_hw_diag(client)
      dump = res["dump"]
      with self._lock:
        self._ecu_scan_status.update({
          "running": False,
          "progress_pct": 100,
          "current_ecu": "완료" if not dump.get("cancelled") else "중지됨",
          "current_did": "",
          "probed": int(dump.get("dids_probed", 0)),
          "found": int(dump.get("dids_found", 0)),
          "last_file": res["filename"],
          "last_ecus_found": int(dump.get("ecus_found", 0)),
          "last_dids_found": int(dump.get("dids_found", 0)),
          "error": "",
        })
    except Exception as exc:
      self._push_trace(f"ECU 스캔 오류: {str(exc)[:180]}", "err")
      with self._lock:
        self._ecu_scan_status.update({
          "running": False,
          "current_ecu": "오류",
          "current_did": "",
          "error": str(exc)[:180],
        })

  def _run_post_drive_snapshot(self, can_io: Any) -> bool:
    """Run post-drive UDS snapshot promptly before EV4 BMS sleeps, with 1 retry and explicit diagnostic logging."""
    for attempt in (1, 2):
      if self._stop_ev.is_set():
        return False
      try:
        got_ref = [0]
        def _do_poll(c: HarnessObdClient) -> None:
          got_ref[0] = self.poll_once(c, "harness", include_med=True, include_slow=True)
        self._run_with_lease(can_io, _do_poll, mode_state="polling")
        if got_ref[0] > 0:
          return True
        msg = f"오프로드 OBD 응답 없음 (attempt {attempt}/2, car_v={self._car_voltage_v})"
        with self._lock:
          self._last_error = msg
        self._record_diag_event("no_reply", msg, attempt=attempt)
      except Exception as exc:
        msg = f"오프로드 OBD 실패 (attempt {attempt}/2): {str(exc)[:140]}"
        with self._lock:
          self._last_error = msg
        self._record_diag_event("error", msg, attempt=attempt)
      if attempt == 1:
        time.sleep(1.5)
    return False

  def _record_diag_event(self, status: str, detail: str, *, attempt: int = 1) -> None:
    """Persist non-silent OBD attempt diagnostics when logging is enabled."""
    with suppress(Exception):
      from openpilot.common.swaglog import cloudlog
      cloudlog.warning(f"ev4_obd {status}: {detail}")
    with self._lock:
      log_on = bool(self._config.get("logging_enabled", True))
      car_v = self._car_voltage_v
      ign = self._ignition_line
      hw_diag = dict(self._last_hw_diag)
    if not log_on:
      return
    with suppress(Exception):
      os.makedirs(self.log_dir, exist_ok=True)
      diag_path = os.path.join(self.log_dir, "ev4_obd_diag.jsonl")
      rec = {
        "at": datetime.now().isoformat(timespec="seconds"),
        "wall": round(time.time(), 3),
        "status": status,
        "attempt": attempt,
        "car_voltage_v": car_v,
        "ignition_line": ign,
        "detail": detail[:200],
      }
      if hw_diag:
        rec["hw"] = hw_diag
      with open(diag_path, "a", encoding="utf-8") as fp:
        fp.write(json.dumps(rec, ensure_ascii=False) + "\n")

  def _run_loop(self) -> None:
    can_io: Any = None
    prev_onroad = False
    post_drive_due_mono: float | None = None
    offroad_since_mono: float | None = None
    suppress_post_drive_until = 0.0
    last_periodic_mono = 0.0
    last_ldc_wake_wall = 0.0

    try:
      while not self._stop_ev.is_set():
        if can_io is None:
          try:
            can_io = self._make_can_io()
          except Exception as exc:
            with self._lock:
              self._state = "error"
              self._last_error = f"CAN 인터페이스 대기중: {str(exc)[:140]}"
            self._wake_ev.wait(timeout=5.0)
            self._wake_ev.clear()
            continue

        try:
          st = can_io.read_state()
        except Exception:
          st = {
            "is_onroad": prev_onroad,
            "harness_connected": False,
            "car_voltage_v": None,
            "ignition_line": False,
          }

        self._update_vehicle_state(st)
        is_onroad = bool(st.get("is_onroad", False))
        car_v = st.get("car_voltage_v")
        cfg = self.get_config()

        # Detect onroad -> offroad transition and schedule a 1-shot post-drive snapshot (2.0s settle so card releases sendcan)
        if (
          prev_onroad
          and not is_onroad
          and cfg.get("enabled")
          and cfg.get("post_drive_scan", True)
          and time.monotonic() >= suppress_post_drive_until
          and not self._park_pause_lease.is_active()
        ):
          post_drive_due_mono = time.monotonic() + 2.0
        if is_onroad:
          post_drive_due_mono = None
          offroad_since_mono = None
          usb_ports = self._refresh_usb_ports(force=False)
          usb_want = bool(cfg.get("usb_enabled", True)) and (
            self._usb_client is not None or bool(usb_ports) or bool(cfg.get("usb_port"))
          )
          usb_cli = self._ensure_usb_client(cfg) if usb_want else None
          if usb_cli is not None:
            now_m = time.monotonic()
            if self._ecu_scan_req_ev.is_set():
              self._ecu_scan_req_ev.clear()
              with self._lock:
                self._state = "scanning"
                self._usb_live_active = False
              try:
                self._execute_ecu_dump_on_client(usb_cli, source="usb_serial", device=getattr(usb_cli, "name", "USB OBD"))
              except (ConnectionError, OSError) as exc:
                self._usb_fail_streak += 1
                self._usb_backoff_until = time.monotonic() + (3.0, 10.0, 30.0)[min(2, self._usb_fail_streak - 1)]
                self._close_usb_client()
                self._push_trace(f"USB OBD 스캔 연결 끊김: {str(exc)[:140]}", "warn")
              prev_onroad = True
              continue
            if self._manual_poll_req_ev.is_set():
              self._manual_poll_req_ev.clear()
              with self._lock:
                self._state = "polling"
                self._usb_live_active = False
              try:
                self.poll_once(usb_cli, "usb_serial", include_med=True, include_slow=True)
                self._usb_last_live_mono = time.monotonic()
                self._usb_last_fast_mono = self._usb_last_live_mono
                self._usb_last_slow_mono = self._usb_last_live_mono
              except (ConnectionError, OSError) as exc:
                self._usb_fail_streak += 1
                self._usb_backoff_until = time.monotonic() + (3.0, 10.0, 30.0)[min(2, self._usb_fail_streak - 1)]
                self._close_usb_client()
                self._push_trace(f"USB OBD 연결 끊김: {str(exc)[:140]}", "warn")
              prev_onroad = True
              continue
            if cfg.get("usb_onroad_poll", True):
              live_iv = max(2.0, float(cfg.get("usb_live_interval_s", 5.0)))
              fast_iv = max(15.0, live_iv * 3.0)
              slow_iv = 60.0
              if self._usb_last_live_mono <= 0.0 or (now_m - self._usb_last_live_mono) >= live_iv:
                do_fast = (self._usb_last_fast_mono <= 0.0) or ((now_m - self._usb_last_fast_mono) >= fast_iv)
                do_slow = (self._usb_last_slow_mono <= 0.0) or ((now_m - self._usb_last_slow_mono) >= slow_iv)
                with self._lock:
                  self._state = "usb_live"
                  self._usb_live_active = True
                try:
                  self.poll_usb_live_cycle(usb_cli, include_fast=do_fast, include_slow=do_slow)
                  t_done = time.monotonic()
                  self._usb_last_live_mono = t_done
                  if do_fast:
                    self._usb_last_fast_mono = t_done
                  if do_slow:
                    self._usb_last_slow_mono = t_done
                except (ConnectionError, OSError) as exc:
                  self._usb_fail_streak += 1
                  self._usb_backoff_until = time.monotonic() + (3.0, 10.0, 30.0)[min(2, self._usb_fail_streak - 1)]
                  self._close_usb_client()
                  self._push_trace(f"USB OBD 실시간 폴링 끊김: {str(exc)[:140]}", "warn")
            else:
              with self._lock:
                self._usb_live_active = False
                self._state = "idle"
            prev_onroad = True
            self._wake_ev.wait(timeout=1.0)
            self._wake_ev.clear()
            continue

          with self._lock:
            self._usb_live_active = False
          self._logger.close()
          if self._ecu_scan_req_ev.is_set():
            self._ecu_scan_req_ev.clear()
            if st.get("park_diag_ready"):
              try:
                self._run_with_optional_park_pause(
                  can_io,
                  self._execute_ecu_dump_on_client,
                  mode_state="scanning",
                  cancel_ev=self._ecu_scan_cancel_ev,
                )
              except Exception as exc:
                with self._lock:
                  self._ecu_scan_status.update({
                    "running": False,
                    "current_ecu": "P단 스캔 실패",
                    "error": str(exc)[:180],
                  })
              suppress_post_drive_until = time.monotonic() + 5.0
              prev_onroad = False
              continue
            else:
              msg = "주행 중에는 14개 ECU 스캔을 실행할 수 없습니다 (기어 P단 정차 + 오픈파일럿 해제 또는 시동 OFF에서 실행하세요)"
              self._push_trace(msg, "err")
              with self._lock:
                self._ecu_scan_status.update({
                  "running": False,
                  "current_ecu": "주행 중 차단",
                  "error": msg,
                })
          if self._manual_poll_req_ev.is_set():
            self._manual_poll_req_ev.clear()
            if st.get("park_diag_ready"):
              with suppress(Exception):
                self._run_with_optional_park_pause(
                  can_io,
                  lambda c: self.poll_once(c, "harness", include_med=True, include_slow=True),
                  mode_state="polling",
                )
              last_periodic_mono = time.monotonic()
              suppress_post_drive_until = time.monotonic() + 5.0
              prev_onroad = False
              continue
            else:
              msg = "주행 중에는 OBD 진단을 실행할 수 없습니다 (기어 P단 정차 + 오픈파일럿 해제 또는 시동 OFF에서 실행하세요)"
              self._push_trace(msg, "err")
              with self._lock:
                self._last_error = msg
          with self._lock:
            self._state = "onroad_locked"
          prev_onroad = True
          self._wake_ev.wait(timeout=1.0)
          self._wake_ev.clear()
          continue

        prev_onroad = False
        with self._lock:
          self._usb_live_active = False
        now = time.monotonic()
        if offroad_since_mono is None:
          offroad_since_mono = now

        # Check optional wired USB-Serial adapter first when offroad (no Bus 1 mux needed!)
        usb_ports_off = self._refresh_usb_ports(force=False)
        usb_cli_off = None
        if cfg.get("usb_enabled", True) and (self._usb_client is not None or bool(usb_ports_off) or bool(cfg.get("usb_port"))):
          usb_cli_off = self._ensure_usb_client(cfg)

        # 1) Manual 14-ECU discovery dump
        if self._ecu_scan_req_ev.is_set():
          self._ecu_scan_req_ev.clear()
          if usb_cli_off is not None:
            with self._lock:
              self._state = "scanning"
            try:
              self._execute_ecu_dump_on_client(usb_cli_off, source="usb_serial", device=getattr(usb_cli_off, "name", "USB OBD"))
              with self._lock:
                self._state = "idle"
            except Exception as exc:
              with self._lock:
                self._ecu_scan_status.update({"running": False, "current_ecu": "연결 실패", "error": str(exc)[:180]})
              self._close_usb_client()
            continue
          try:
            self._run_with_lease(can_io, self._execute_ecu_dump_on_client, mode_state="scanning")
          except Exception as exc:
            with self._lock:
              self._ecu_scan_status.update({
                "running": False,
                "current_ecu": "연결 실패",
                "error": str(exc)[:180],
              })
          continue

        # 2) Manual 1-shot precision poll
        if self._manual_poll_req_ev.is_set():
          self._manual_poll_req_ev.clear()
          if usb_cli_off is not None:
            with self._lock:
              self._state = "polling"
            try:
              self.poll_once(usb_cli_off, "usb_serial", include_med=True, include_slow=True)
              with self._lock:
                self._state = "idle"
            except Exception as exc:
              self._push_trace(f"USB OBD 오류: {str(exc)[:160]}", "err")
              self._close_usb_client()
            last_periodic_mono = time.monotonic()
            continue
          with suppress(Exception):
            self._run_with_lease(
              can_io,
              lambda c: self.poll_once(c, "harness", include_med=True, include_slow=True),
              mode_state="polling",
            )
          last_periodic_mono = time.monotonic()
          continue

        # 3) Post-drive auto 1-shot snapshot (with 1 retry & non-silent diagnostic logging)
        if post_drive_due_mono is not None and now >= post_drive_due_mono:
          post_drive_due_mono = None
          if cfg.get("enabled") and cfg.get("post_drive_scan", True):
            if usb_cli_off is not None:
              with suppress(Exception):
                self.poll_once(usb_cli_off, "usb_serial", include_med=True, include_slow=True)
            else:
              self._run_post_drive_snapshot(can_io)
            last_periodic_mono = time.monotonic()
            continue

        # 3.5) 12V LDC / Charging Wake 1-shot auto-poll (safe for 12V battery & avoids premature boot-time firing)
        if cfg.get("enabled") and cfg.get("post_drive_scan", True) and not cfg.get("charging_poll_enabled", False):
          now_wall = time.time()
          last_ok_wall = max(self._last_poll_wall, last_ldc_wake_wall)
          stable_offroad_req_s = 60.0 if st.get("ignition_line", False) else 15.0
          if (
            st.get("harness_connected", False)
            and offroad_since_mono is not None
            and (now - offroad_since_mono) >= stable_offroad_req_s
            and car_v is not None
            and float(car_v) >= 13.5
            and (now_wall - last_ok_wall) >= 1800.0
          ):
            last_ldc_wake_wall = now_wall
            if usb_cli_off is not None:
              with suppress(Exception):
                self.poll_once(usb_cli_off, "usb_serial", include_med=True, include_slow=True)
            else:
              self._run_post_drive_snapshot(can_io)
            last_periodic_mono = time.monotonic()
            continue

        # 4) Optional periodic offroad / charging logging (protected by min_voltage_v)
        if cfg.get("enabled") and cfg.get("charging_poll_enabled", False):
          min_v = float(cfg.get("min_voltage_v", 12.0))
          interval_s = max(5.0, float(cfg.get("poll_interval_s", 15.0)))
          voltage_ok = (car_v is None) or (float(car_v) >= min_v)
          if voltage_ok and ((last_periodic_mono <= 0.0) or ((now - last_periodic_mono) >= interval_s)):
            if usb_cli_off is not None:
              with suppress(Exception):
                self.poll_once(usb_cli_off, "usb_serial", include_med=True, include_slow=True)
            else:
              with suppress(Exception):
                self._run_with_lease(
                  can_io,
                  lambda c: self.poll_once(c, "harness", include_med=True, include_slow=True),
                  mode_state="polling",
                )
            last_periodic_mono = time.monotonic()
            continue

        with self._lock:
          if self._state in ("onroad_locked", "usb_live"):
            self._state = "idle"
        self._wake_ev.wait(timeout=1.0)
        self._wake_ev.clear()
    finally:
      self._close_usb_client()
      HarnessObdLease(path=self.lease_path).release()
      self._park_pause_lease.release()
      self._logger.close()
      if can_io is not None:
        with suppress(Exception):
          can_io.close()
