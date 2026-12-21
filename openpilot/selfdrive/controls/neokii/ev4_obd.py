"""EV4 Unified Read-Only OBD-II (ELM327) Poller: Bluetooth BLE/SPP, Wi-Fi/TCP Bridge, USB-Serial, & HTTP Ingest.

Security invariant (enforced before any byte leaves the link):
- ONLY ELM327 AT configuration commands (init/header/filter) and UDS Service 0x22
  ReadDataByIdentifier (`22XXXX` on 0x700..0x7F7) are permitted.
- Any write, clear-DTC (0x14), ECU reset (0x11), security access (0x27), or routine
  control (0x31) command raises `ValueError` unconditionally.

Hardware note for comma 4 (AGNOS 20.8):
- Native Bluetooth BLE GATT (FFF0/FFF1/FFF2, FFE0/FFE1) & Classic SPP RFCOMM work
  automatically when BlueZ + kernel CONFIG_BT are present (e.g. Carrot-AGNOS).
- On stock AGNOS 20.8 (no kernel CONFIG_BT), Wi-Fi/TCP ELM327 (`host:port`, including
  an Android phone Bluetooth-to-TCP ELM327 bridge), USB-Serial ELM327 (`/dev/ttyUSB*`),
  and direct HTTP ingest (`POST /api/battery/obd_ingest`) work immediately with zero
  OS modification!
"""
from __future__ import annotations

from contextlib import suppress
from datetime import datetime
import glob
import gzip
import json
import os
import re
import select
import socket
import subprocess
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
)

# ELM327 BLE GATT UUID pairs:
# 1) Standard FFF0 (Vgate iCar Pro BLE 4.0, Infocar, Veepeak, OBDLink CX)
# 2) HM-10 FFE0 clones
# 3) Nordic UART Service (NUS) used by select BLE ELM327/OBDLink adapters
BLE_UUID_PAIRS: tuple[tuple[str, str], ...] = (
  ("0000fff2-0000-1000-8000-00805f9b34fb", "0000fff1-0000-1000-8000-00805f9b34fb"),
  ("0000ffe1-0000-1000-8000-00805f9b34fb", "0000ffe1-0000-1000-8000-00805f9b34fb"),
  ("6e400002-b5a3-f393-e0a9-e50e24dcca9e", "6e400003-b5a3-f393-e0a9-e50e24dcca9e"),
)
SPP_UUID = "00001101-0000-1000-8000-00805f9b34fb"
BLUEZ_DEVICE = "org.bluez.Device1"
BLUEZ_ADAPTER = "org.bluez.Adapter1"
BLUEZ_GATT = "org.bluez.GattCharacteristic1"
CARROT_BT_ENABLED_FLAG = "/data/bluetooth/ENABLED"
CARROT_BT_SERVICE_PATHS = (
  "/usr/lib/systemd/system/carrot-bluetooth-radio.service",
  "/lib/systemd/system/carrot-bluetooth-radio.service",
  "/etc/systemd/system/carrot-bluetooth-radio.service",
)
_OBD_NAME_HINTS = ("vgate", "icar", "obd", "elm", "vlink", "veepeak", "infocar", "konnwei", "carista", "ios-vlink", "android-vlink")

ELM_INIT_CMDS: tuple[str, ...] = ("ATZ", "ATE0", "ATL0", "ATS0", "ATH0", "ATSP6", "ATCAF1")
_READ_REQ_RE = re.compile(r"^22[0-9A-F]{4}$")
_SAFE_AT_RE = re.compile(r"^(ATZ|ATE0|ATL0|ATS0|ATH0|ATSP6|ATCAF1|ATI|ATRV|ATSH7[0-9A-F]{2}|ATCRA7[0-9A-F]{2}|ATST[0-9A-F]{2})$")
_MAC_RE = re.compile(r"^[0-9A-Fa-f]{2}(:[0-9A-Fa-f]{2}){5}$")
_BACKOFF_S: tuple[float, ...] = (5.0, 10.0, 20.0, 40.0, 60.0)

EV4_OBD_CONFIG_DEFAULTS: dict[str, Any] = {
  "enabled": False,
  "transport": "auto",   # "auto" | "ble" | "tcp" | "serial"
  "ble_mac": "",
  "tcp_host": "192.168.0.10",
  "tcp_port": 35000,
  "serial_port": "",
  "serial_baud": 38400,
  "poll_interval_s": 2.0,
  "logging_enabled": True,
}

EV4_OBD_LOG_DIR = "/data/community/obd_logs"
OBD_LOG_MAX_SESSIONS = 60
OBD_DUMP_MAX_FILES = 20
OBD_LOG_MAX_TOTAL_BYTES = 50 * 1024 * 1024
OBD_LOG_CHECKPOINT_S = 30.0
OBD_LOG_IDLE_ROTATE_S = 300.0
_OBD_LOG_NAME_RE = re.compile(r"^(obd|ecu_dump)_[0-9]{8}_[0-9]{6}(?:_[0-9]{2})?\.(jsonl\.gz|json)$")

# Curated Kia EV4 / Hyundai-Kia ccNC / E-GMP Read-Only (UDS 0x22) ECU discovery table.
# Every request passes through Elm327Protocol.read_did() which strictly enforces 0x700..0x7F7 & 0x22 read-only!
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
    if "enabled" in updates:
      out["enabled"] = bool(updates["enabled"])
    if "transport" in updates:
      tr = str(updates["transport"] or "auto").strip().lower()
      out["transport"] = tr if tr in ("auto", "ble", "tcp", "serial") else "auto"
    if "ble_mac" in updates:
      mac = str(updates["ble_mac"] or "").strip().upper()
      out["ble_mac"] = mac if (mac == "" or _MAC_RE.fullmatch(mac)) else out["ble_mac"]
    if "tcp_host" in updates:
      host = str(updates["tcp_host"] or "").strip()
      if len(host) <= 128:
        out["tcp_host"] = host
    if "tcp_port" in updates:
      try:
        p = int(updates["tcp_port"])
        if 1 <= p <= 65535:
          out["tcp_port"] = p
      except Exception:
        pass
    if "serial_port" in updates:
      sp = str(updates["serial_port"] or "").strip()
      if len(sp) <= 128:
        out["serial_port"] = sp
    if "serial_baud" in updates:
      try:
        b = int(updates["serial_baud"])
        if b in (9600, 19200, 38400, 57600, 115200, 230400, 500000):
          out["serial_baud"] = b
      except Exception:
        pass
    if "poll_interval_s" in updates:
      try:
        pi = float(updates["poll_interval_s"])
        out["poll_interval_s"] = round(max(1.0, min(30.0, pi)), 1)
      except Exception:
        pass
    if "logging_enabled" in updates:
      out["logging_enabled"] = bool(updates["logging_enabled"])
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
  os.replace(tmp, p)
  return nxt


# Known USB-Serial ELM327 bridge chipsets (FTDI, Silicon Labs CP210x, Prolific PL2303, WCH CH340/CH341).
# Explicitly excludes comma 4's Quectel LTE modem (2c7c:*) and TURZX USB HUD (1a86:5722 / 0483:*).
_OBD_SERIAL_ALLOWED_VIDS: frozenset[str] = frozenset({"0403", "10c4", "067b"})
_OBD_SERIAL_ALLOWED_VID_PIDS: frozenset[tuple[str, str]] = frozenset({
  ("1a86", "7523"),  # WCH CH340
  ("1a86", "5523"),  # WCH CH341
  ("1a86", "55d4"),  # WCH CH9102
})
_BLOCKED_MODEM_VIDS: frozenset[str] = frozenset({"2c7c", "05c6"})  # Quectel / Qualcomm cellular modems


def _usb_vid_pid_for_tty(dev_path: str) -> tuple[str, str]:
  name = os.path.basename(str(dev_path))
  sys_dev = os.path.join("/sys/class/tty", name, "device")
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
    cur = os.path.dirname(cur)
  return "", ""


def is_obd_serial_port(dev_path: str) -> bool:
  """Return True if dev_path is an RFCOMM TTY or whitelisted USB-Serial ELM327 bridge (never LTE modem)."""
  name = os.path.basename(str(dev_path))
  if name.startswith("rfcomm"):
    return True
  vid, pid = _usb_vid_pid_for_tty(dev_path)
  if not vid or vid in _BLOCKED_MODEM_VIDS:
    return False
  return (vid in _OBD_SERIAL_ALLOWED_VIDS) or ((vid, pid) in _OBD_SERIAL_ALLOWED_VID_PIDS)


def list_serial_ports() -> list[str]:
  ports: list[str] = []
  for pat in ("/dev/rfcomm*", "/dev/ttyUSB*", "/dev/ttyACM*"):
    for p in sorted(glob.glob(pat)):
      if is_obd_serial_port(p):
        ports.append(p)
  return ports


def _sudo_run(*args: str, timeout: float = 12.0) -> subprocess.CompletedProcess:
  return subprocess.run(("sudo", "-n", *args), capture_output=True, text=True, timeout=timeout, check=False)


def has_carrot_bt_service() -> bool:
  return any(os.path.isfile(p) for p in CARROT_BT_SERVICE_PATHS)


def is_bt_radio_enabled() -> bool:
  if has_carrot_bt_service():
    with suppress(Exception):
      return _sudo_run("test", "-f", CARROT_BT_ENABLED_FLAG, timeout=3.0).returncode == 0
  return False


def set_bluetooth_radio(enable: bool) -> dict[str, Any]:
  """Start or stop AGNOS 20.8-carrot-bt1 Bluetooth radio service cleanly."""
  if not has_carrot_bt_service():
    return {"ok": False, "error": "carrot-bluetooth-radio service not present on this OS"}
  if enable:
    for cmd in (
      ("mkdir", "-p", "/data/bluetooth"),
      ("touch", CARROT_BT_ENABLED_FLAG),
      ("systemctl", "start", "carrot-bluetooth-radio"),
    ):
      r = _sudo_run(*cmd, timeout=20.0)
      if r.returncode != 0:
        return {"ok": False, "error": (r.stderr or r.stdout or "radio start failed").strip()[:120]}
    # Wait up to 8s for BlueZ adapter hci0 to attach
    end = time.monotonic() + 8.0
    while time.monotonic() < end:
      st = probe_bluetooth_support()
      if st.get("bluez_available"):
        return {"ok": True, "radio_enabled": True, "adapters": st.get("bt_adapters", [])}
      time.sleep(0.4)
    return {"ok": True, "radio_enabled": True, "adapters": []}
  for cmd in (
    ("rm", "-f", CARROT_BT_ENABLED_FLAG),
    ("systemctl", "stop", "carrot-bluetooth-radio"),
    ("systemctl", "stop", "bluetooth"),
  ):
    with suppress(Exception):
      _sudo_run(*cmd, timeout=6.0)
  return {"ok": True, "radio_enabled": False}


def _set_adapter_bredr(adapter_path: str, enable: bool) -> bool:
  """Toggle BR/EDR on hciN via btmgmt (off for dual-mode BLE like Vgate iCar Pro, on for Classic SPP like OBDLink)."""
  if "hci" not in adapter_path:
    return False
  idx = adapter_path.rsplit("hci", 1)[-1]
  with suppress(Exception):
    info = _sudo_run("btmgmt", "--index", idx, "info", timeout=4.0).stdout
    cur = next((ln.split(":", 1)[1].split() for ln in info.splitlines() if "current settings" in ln), [])
    want_on = bool(enable)
    is_on = "br/edr" in cur
    if want_on == is_on and "powered" in cur:
      return False
    _sudo_run("btmgmt", "--index", idx, "power", "off", timeout=4.0)
    _sudo_run("btmgmt", "--index", idx, "bredr", "on" if want_on else "off", timeout=4.0)
    _sudo_run("btmgmt", "--index", idx, "power", "on", timeout=4.0)
    return True
  return False


def probe_bluetooth_support() -> dict[str, Any]:
  """Detect kernel CONFIG_BT, BlueZ D-Bus service, carrot-bluetooth-radio, BT adapters, and pyserial."""
  kernel_bt_ok = False
  kernel_bt_err = ""
  if hasattr(socket, "AF_BLUETOOTH") and hasattr(socket, "BTPROTO_RFCOMM"):
    try:
      s = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM)
      s.close()
      kernel_bt_ok = True
    except OSError as exc:
      kernel_bt_err = f"errno {exc.errno}: {exc.strerror}"
  else:
    kernel_bt_err = "AF_BLUETOOTH unavailable in Python build"

  agnos_version = ""
  if os.path.isfile("/VERSION"):
    with suppress(OSError):
      with open("/VERSION", "r", encoding="utf-8") as vf:
        agnos_version = vf.read().strip()

  carrot_bt_svc = has_carrot_bt_service()
  radio_on = is_bt_radio_enabled() if carrot_bt_svc else False

  bluez_dbus_ok = False
  adapters: list[str] = []
  try:
    from jeepney import DBusAddress, new_method_call
    from jeepney.io.blocking import open_dbus_connection
    from jeepney.wrappers import unwrap_msg
    with open_dbus_connection(bus="SYSTEM") as conn:
      msg = new_method_call(DBusAddress("/", bus_name="org.bluez", interface="org.freedesktop.DBus.ObjectManager"), "GetManagedObjects")
      objs = unwrap_msg(conn.send_and_get_reply(msg, timeout=2.0))[0]
      bluez_dbus_ok = True
      adapters = sorted(p for p, v in objs.items() if BLUEZ_ADAPTER in v)
      if adapters and not carrot_bt_svc:
        radio_on = True
  except Exception:
    bluez_dbus_ok = False

  pyserial_ok = False
  try:
    import serial  # noqa: F401
    pyserial_ok = True
  except Exception:
    pyserial_ok = False

  return {
    "agnos_version": agnos_version,
    "kernel_bt_ok": kernel_bt_ok,
    "kernel_bt_err": kernel_bt_err,
    "carrot_bt_service": carrot_bt_svc,
    "radio_enabled": radio_on,
    "os_bt_capable": bool(kernel_bt_ok and (bluez_dbus_ok or carrot_bt_svc)),
    "bluez_dbus_ok": bluez_dbus_ok,
    "bluez_available": bool(kernel_bt_ok and bluez_dbus_ok and adapters),
    "bt_adapters": adapters,
    "pyserial_ok": pyserial_ok,
    "serial_ports": list_serial_ports(),
  }


def scan_bluetooth_devices(timeout_s: float = 6.0, *, ensure_radio: bool = True) -> list[dict[str, Any]]:
  """Return known + newly discovered BlueZ devices (auto-starts carrot-bluetooth-radio when present)."""
  if ensure_radio and has_carrot_bt_service():
    st = probe_bluetooth_support()
    if not st.get("bluez_available"):
      set_bluetooth_radio(True)
  try:
    from jeepney import DBusAddress, new_method_call
    from jeepney.io.blocking import open_dbus_connection
    from jeepney.wrappers import unwrap_msg
  except Exception:
    return []
  devices: dict[str, dict[str, Any]] = {}
  try:
    with open_dbus_connection(bus="SYSTEM") as conn:
      def _call(path: str, iface: str, method: str, sig=None, body=(), tmo=5.0):
        m = new_method_call(DBusAddress(path, bus_name="org.bluez", interface=iface), method, sig, body)
        return unwrap_msg(conn.send_and_get_reply(m, timeout=tmo))

      objs = _call("/", "org.freedesktop.DBus.ObjectManager", "GetManagedObjects")[0]
      adapters = sorted(p for p, v in objs.items() if BLUEZ_ADAPTER in v)
      if adapters:
        # Ensure BR/EDR is enabled during discovery so both BLE (Vgate) and Classic (OBDLink) are visible
        _set_adapter_bredr(adapters[0], True)
        with suppress(Exception):
          _call(adapters[0], BLUEZ_ADAPTER, "SetDiscoveryFilter", "a{sv}", ({},), tmo=3.0)
        with suppress(Exception):
          _call(adapters[0], BLUEZ_ADAPTER, "StartDiscovery", tmo=3.0)
          time.sleep(max(1.0, min(10.0, float(timeout_s))))
          _call(adapters[0], BLUEZ_ADAPTER, "StopDiscovery", tmo=3.0)
        objs = _call("/", "org.freedesktop.DBus.ObjectManager", "GetManagedObjects")[0]
      for _path, ifaces in objs.items():
        props = ifaces.get(BLUEZ_DEVICE)
        if not props:
          continue
        mac = str(props.get("Address", ("s", ""))[1]).upper()
        if not mac:
          continue
        name = str(props.get("Alias", ("s", ""))[1] or props.get("Name", ("s", ""))[1] or mac)
        uuids = [str(u).lower() for u in props.get("UUIDs", ("as", []))[1]]
        rssi = props.get("RSSI", ("n", None))[1]
        lname = name.lower()
        is_obd = any(h in lname for h in _OBD_NAME_HINTS) or (SPP_UUID in uuids)
        devices[mac] = {
          "mac": mac,
          "name": name,
          "paired": bool(props.get("Paired", ("b", False))[1]),
          "trusted": bool(props.get("Trusted", ("b", False))[1]),
          "connected": bool(props.get("Connected", ("b", False))[1]),
          "has_spp": SPP_UUID in uuids,
          "is_obd_likely": is_obd,
          "rssi": int(rssi) if rssi is not None else None,
        }
  except Exception:
    return []
  return sorted(
    devices.values(),
    key=lambda x: (not x["is_obd_likely"], not x["paired"], -(x["rssi"] if x["rssi"] is not None else -999), x["name"]),
  )


def pair_bluetooth_device(mac: str, pin: str = "1234", timeout_s: float = 25.0) -> dict[str, Any]:
  """Pair & trust a Classic Bluetooth SPP OBD dongle (e.g. OBDLink LX/MX+) via bluetoothctl."""
  m = str(mac or "").strip().upper()
  if not _MAC_RE.fullmatch(m):
    return {"ok": False, "error": "Invalid MAC address"}
  pin_s = re.sub(r"[^0-9A-Za-z]", "", str(pin or "1234"))[:16] or "1234"
  if has_carrot_bt_service():
    st = probe_bluetooth_support()
    if not st.get("bluez_available"):
      set_bluetooth_radio(True)
    if st.get("bt_adapters"):
      _set_adapter_bredr(st["bt_adapters"][0], True)
  try:
    proc = subprocess.Popen(
      ["bluetoothctl"],
      stdin=subprocess.PIPE,
      stdout=subprocess.PIPE,
      stderr=subprocess.STDOUT,
      text=True,
    )
    script = f"agent KeyboardDisplay\ndefault-agent\npairable on\nscan on\n"
    assert proc.stdin is not None
    proc.stdin.write(script)
    proc.stdin.flush()
    time.sleep(2.5)
    proc.stdin.write(f"pair {m}\n")
    proc.stdin.flush()
    # Feed yes + PIN responses in case JustWorks confirmation or PIN is requested
    for _ in range(3):
      time.sleep(1.5)
      with suppress(Exception):
        proc.stdin.write(f"yes\n{pin_s}\n")
        proc.stdin.flush()
    time.sleep(2.0)
    proc.stdin.write(f"trust {m}\nscan off\nquit\n")
    proc.stdin.flush()
    out, _ = proc.communicate(timeout=max(5.0, float(timeout_s)))
    # Verify via BlueZ D-Bus whether device is now Paired
    paired = False
    has_spp = False
    with suppress(Exception):
      from jeepney import DBusAddress, new_method_call
      from jeepney.io.blocking import open_dbus_connection
      from jeepney.wrappers import unwrap_msg
      with open_dbus_connection(bus="SYSTEM") as conn:
        msg = new_method_call(DBusAddress("/", bus_name="org.bluez", interface="org.freedesktop.DBus.ObjectManager"), "GetManagedObjects")
        objs = unwrap_msg(conn.send_and_get_reply(msg, timeout=4.0))[0]
        for _p, ifaces in objs.items():
          pr = ifaces.get(BLUEZ_DEVICE)
          if pr and str(pr.get("Address", ("s", ""))[1]).upper() == m:
            paired = bool(pr.get("Paired", ("b", False))[1])
            has_spp = SPP_UUID in [str(u).lower() for u in pr.get("UUIDs", ("as", []))[1]]
            break
    return {"ok": paired, "mac": m, "paired": paired, "has_spp": has_spp, "log": out[-300:].strip()}
  except Exception as exc:
    return {"ok": False, "mac": m, "error": str(exc)[:160]}


def parse_elm327_uds_reply(resp: str, did: int) -> bytes:
  """Parse ELM327 ASCII response (single or ISO-TP multi-frame) -> full UDS `62 <hi> <lo> ...` bytes.

  Verified against carrot/openpilot/selfdrive/carrot/obd/elm327.py payload().
  Returns b'' on NO DATA, ERROR, CAN ERROR, or negative response (7F 22).
  """
  if not resp:
    return b""
  s = resp.replace("\r", "\n").replace(">", " ").strip()
  upper = s.upper()
  if "NO DATA" in upper or "UNABLE TO CONNECT" in upper or "BUS INIT" in upper or "STOPPED" in upper:
    return b""
  echo = f"62{int(did) & 0xFFFF:04X}"
  m = re.match(r"^([0-9A-Fa-f]{3})\s", s)
  total = int(m.group(1), 16) if m else None
  body = re.sub(r"(^|\s)[0-9A-F]+:", " ", s[(m.end() if m else 0):], flags=re.I)
  hx = "".join(re.findall(r"[0-9A-Fa-f]{2}", body.replace(" ", "").replace("\n", ""))).upper()
  idx = hx.find(echo)
  if idx < 0:
    return b""
  hx_data = hx[idx + len(echo):]
  raw_body = bytes.fromhex(hx_data[:len(hx_data) - (len(hx_data) % 2)])
  if total is not None and total >= 3:
    raw_body = raw_body[:total - 3]
  if not raw_body:
    return b""
  return bytes((0x62, (int(did) >> 8) & 0xFF, int(did) & 0xFF)) + raw_body


class Elm327Protocol:
  """Strict read-only ELM327 UDS Service 0x22 client over any link exposing `cmd(text, wait_s) -> str`."""

  def __init__(self, link: Any) -> None:
    self.link = link
    self.header: int | None = None
    self.elm_version: str = ""

  def _send_at(self, cmd: str, wait_s: float = 2.0) -> str:
    c = str(cmd).strip().upper()
    if not _SAFE_AT_RE.fullmatch(c):
      raise ValueError(f"blocked non-whitelisted AT command: {c!r}")
    return str(self.link.cmd(c, wait_s) or "")

  def init(self) -> None:
    reply = ""
    for c in ELM_INIT_CMDS:
      reply = self._send_at(c, 3.0 if c == "ATZ" else 1.5)
      if c == "ATZ" and "ELM" in reply.upper():
        self.elm_version = reply.strip()[:48]
    if "OK" not in reply.upper():
      raise ConnectionError(f"ELM327 init failed: {reply!r}")
    self.header = None

  def read_did(self, ecu: int, did: int, wait_s: float = 2.0) -> bytes:
    """Send read-only UDS `22 <did>` to `ecu` (0x700..0x7F7) -> full `62 <did> ...` bytes or b''."""
    ecu_i = int(ecu)
    did_i = int(did)
    if not (0x700 <= ecu_i <= 0x7F7):
      raise ValueError(f"ECU out of diagnostic read range: {ecu_i:#x}")
    req = f"22{did_i & 0xFFFF:04X}"
    if not _READ_REQ_RE.fullmatch(req):
      raise ValueError(f"blocked non-0x22 request: {req!r}")
    return parse_elm327_uds_reply(self._send_uds(ecu_i, req, wait_s), did_i)

  def _send_uds(self, ecu: int, req: str, wait_s: float) -> str:
    if not _READ_REQ_RE.fullmatch(req):
      raise ValueError(f"blocked non-0x22 UDS command: {req!r}")
    if ecu != self.header:
      self._send_at(f"ATSH{ecu:03X}", 0.8)
      self._send_at(f"ATCRA{ecu + 8:03X}", 0.8)
      self.header = ecu
    reply = str(self.link.cmd(req, wait_s) or "")
    if "CANERROR" in reply.replace(" ", "").upper():
      reply = str(self.link.cmd(req, wait_s) or "")
    return reply


class TcpElmLink:
  """Wi-Fi / TCP ELM327 link (192.168.0.10:35000 or Android phone BT-to-TCP bridge)."""

  def __init__(self, host: str, port: int = 35000, connect_timeout_s: float = 5.0) -> None:
    self.host = str(host).strip()
    self.port = int(port)
    self.connect_timeout_s = float(connect_timeout_s)
    self.sock: socket.socket | None = None
    self.name = f"tcp://{self.host}:{self.port}"

  def open(self) -> None:
    if not self.host:
      raise ValueError("TCP host is empty")
    s = socket.create_connection((self.host, self.port), timeout=self.connect_timeout_s)
    with suppress(OSError):
      s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    s.setblocking(False)
    self.sock = s

  def cmd(self, text: str, wait_s: float = 2.0) -> str:
    if self.sock is None:
      raise ConnectionError("TCP ELM327 link not open")
    # Drain stale buffered bytes
    while select.select([self.sock], [], [], 0.0)[0]:
      data = self.sock.recv(1024)
      if not data:
        raise ConnectionError("TCP ELM327 disconnected")
    self.sock.sendall((text + "\r").encode("ascii"))
    buf = b""
    end = time.monotonic() + float(wait_s)
    while b">" not in buf:
      left = end - time.monotonic()
      if left <= 0.0:
        break
      ready, _, _ = select.select([self.sock], [], [], left)
      if not ready:
        break
      chunk = self.sock.recv(1024)
      if not chunk:
        raise ConnectionError("TCP ELM327 disconnected")
      buf += chunk
    return buf.decode("ascii", errors="replace").replace("\r", " ").replace(">", "").strip()

  def close(self) -> None:
    if self.sock is not None:
      with suppress(OSError):
        self.sock.close()
      self.sock = None


class SerialElmLink:
  """USB-Serial / RFCOMM-TTY ELM327 link via pyserial."""

  def __init__(self, port: str, baudrate: int = 38400) -> None:
    self.port = str(port).strip()
    self.baudrate = int(baudrate)
    self.ser: Any = None
    self.name = f"serial://{self.port}@{self.baudrate}"

  def open(self) -> None:
    import serial
    if not self.port:
      ports = list_serial_ports()
      if not ports:
        raise FileNotFoundError("No USB-Serial / RFCOMM ELM327 port found")
      self.port = ports[0]
      self.name = f"serial://{self.port}@{self.baudrate}"
    else:
      vid, _pid = _usb_vid_pid_for_tty(self.port)
      if vid in _BLOCKED_MODEM_VIDS:
        raise ValueError(f"Refusing to open cellular modem port {self.port} (VID {vid})")
    self.ser = serial.Serial(self.port, baudrate=self.baudrate, timeout=0.1, write_timeout=1.5)
    self.ser.reset_input_buffer()

  def cmd(self, text: str, wait_s: float = 2.0) -> str:
    if self.ser is None:
      raise ConnectionError("Serial ELM327 link not open")
    self.ser.reset_input_buffer()
    self.ser.write((text + "\r").encode("ascii"))
    self.ser.flush()
    buf = b""
    end = time.monotonic() + float(wait_s)
    while b">" not in buf and time.monotonic() < end:
      chunk = self.ser.read(256)
      if chunk:
        buf += chunk
    return buf.decode("ascii", errors="replace").replace("\r", " ").replace(">", "").strip()

  def close(self) -> None:
    if self.ser is not None:
      with suppress(Exception):
        self.ser.close()
      self.ser = None


class BluezElmLink:
  """Native BlueZ ELM327 link supporting both BLE GATT (FFF0/FFE0/NUS) and Classic SPP RFCOMM."""

  def __init__(self, mac: str) -> None:
    self.mac = str(mac or "").strip().upper()
    self.conn: Any = None
    self.dev_path: str | None = None
    self.write_path: str | None = None
    self.fd: int = -1
    self.sock: socket.socket | None = None
    self.name = f"ble://{self.mac}"
    self.transport_used = "ble"
    self._bredr_disabled_adapter: str | None = None

  def _call(self, path: str, iface: str, method: str, sig=None, body=(), timeout: float = 10.0):
    from jeepney import DBusAddress, new_method_call
    from jeepney.wrappers import unwrap_msg
    msg = new_method_call(DBusAddress(path, bus_name="org.bluez", interface=iface), method, sig, body)
    return unwrap_msg(self.conn.send_and_get_reply(msg, timeout=timeout))

  def _prop(self, path: str, iface: str, name: str):
    return self._call(path, "org.freedesktop.DBus.Properties", "Get", "ss", (iface, name))[0][1]

  def _objects(self):
    return self._call("/", "org.freedesktop.DBus.ObjectManager", "GetManagedObjects")[0]

  @staticmethod
  def _spp_channel(mac: str) -> int:
    with suppress(Exception):
      out = subprocess.run(("sdptool", "search", "--bdaddr", mac, "SP"), capture_output=True, text=True, timeout=8.0, check=False).stdout
      m = re.search(r"Channel:\s*(\d+)", out)
      if m:
        return int(m.group(1))
    return 1

  def open(self) -> None:
    if not _MAC_RE.fullmatch(self.mac):
      raise ValueError("Invalid Bluetooth MAC address (format AA:BB:CC:DD:EE:FF)")
    info = probe_bluetooth_support()
    if not info["kernel_bt_ok"]:
      raise OSError(f"AGNOS kernel has no Bluetooth driver ({info['kernel_bt_err']}); install 20.8-carrot-bt1 or use TCP/USB")
    if not info["bluez_available"] and info.get("carrot_bt_service"):
      res = set_bluetooth_radio(True)
      if not res.get("ok"):
        raise OSError(f"Bluetooth radio failed: {res.get('error')}")
      info = probe_bluetooth_support()
    if not info["bluez_dbus_ok"]:
      raise OSError("BlueZ daemon (org.bluez) not running")

    from jeepney.io.blocking import open_dbus_connection
    self.conn = open_dbus_connection(bus="SYSTEM", enable_fds=True)
    end = time.monotonic() + 8.0
    adapter = None
    objs = {}
    while time.monotonic() < end:
      objs = self._objects()
      adapters = sorted(p for p, v in objs.items() if BLUEZ_ADAPTER in v)
      if adapters:
        adapter = adapters[0]
        break
      time.sleep(0.4)
    if not adapter:
      raise LookupError("No Bluetooth adapter found")

    # 1) Classic paired SPP dongle (e.g. OBDLink LX/MX+) -> RFCOMM socket
    dev_entry = next(
      ((p, i[BLUEZ_DEVICE]) for p, i in objs.items() if BLUEZ_DEVICE in i and str(i[BLUEZ_DEVICE].get("Address", ("s", ""))[1]).upper() == self.mac),
      None,
    )
    if dev_entry is not None:
      _p, props = dev_entry
      uuids = [str(u).lower() for u in props.get("UUIDs", ("as", []))[1]]
      if props.get("Paired", ("b", False))[1] and SPP_UUID in uuids:
        _set_adapter_bredr(adapter, True)
        sock = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM)
        try:
          sock.settimeout(12.0)
          sock.connect((self.mac, self._spp_channel(self.mac)))
          sock.settimeout(None)
        except OSError:
          sock.close()
          raise
        self.sock = sock
        self.fd = sock.fileno()
        self.transport_used = "spp"
        self.name = str(props.get("Alias", ("s", self.mac))[1])
        return

    # 2) BLE GATT dongle (Vgate iCar Pro BLE 4.0 / OBDLink CX / Infocar):
    # Switch adapter to LE-only so BlueZ 5.72 doesn't try BR/EDR on dual-mode dongles!
    if _set_adapter_bredr(adapter, False):
      self._bredr_disabled_adapter = adapter
    dev_path = None
    if dev_entry is not None and dev_entry[1].get("Connected", ("b", False))[1]:
      dev_path = dev_entry[0]
    else:
      # Forget any stale non-paired cached BR/EDR entry before LE scan
      if dev_entry is not None and not dev_entry[1].get("Paired", ("b", False))[1]:
        with suppress(Exception):
          self._call(adapter, BLUEZ_ADAPTER, "RemoveDevice", "o", (dev_entry[0],), timeout=3.0)
      with suppress(Exception):
        self._call(adapter, BLUEZ_ADAPTER, "SetDiscoveryFilter", "a{sv}", ({"Transport": ("s", "le")},), timeout=3.0)
      self._call(adapter, BLUEZ_ADAPTER, "StartDiscovery", timeout=5.0)
      try:
        end = time.monotonic() + 14.0
        while time.monotonic() < end:
          for p, i in self._objects().items():
            pr = i.get(BLUEZ_DEVICE)
            if pr and str(pr.get("Address", ("s", ""))[1]).upper() == self.mac and "RSSI" in pr:
              dev_path = p
              break
          if dev_path:
            break
          time.sleep(0.25)
      finally:
        with suppress(Exception):
          self._call(adapter, BLUEZ_ADAPTER, "StopDiscovery", timeout=3.0)

    if not dev_path:
      raise LookupError(f"BLE dongle {self.mac} not advertising (check car ignition/OBD power)")
    self.dev_path = dev_path
    with suppress(Exception):
      self.name = str(self._prop(dev_path, BLUEZ_DEVICE, "Alias"))
    if not self._prop(dev_path, BLUEZ_DEVICE, "Connected"):
      self._call(dev_path, BLUEZ_DEVICE, "Connect", timeout=20.0)
    end = time.monotonic() + 10.0
    while not self._prop(dev_path, BLUEZ_DEVICE, "ServicesResolved"):
      if time.monotonic() > end:
        raise TimeoutError("BLE GATT services not resolved")
      time.sleep(0.1)

    chars = {
      str(v[BLUEZ_GATT]["UUID"][1]).lower(): p
      for p, v in self._objects().items()
      if p.startswith(dev_path + "/") and BLUEZ_GATT in v
    }
    matched = next(((chars[w], chars[n]) for w, n in BLE_UUID_PAIRS if w in chars and n in chars), None)
    if matched is None:
      raise LookupError("BLE device has no FFF0/FFE0/NUS ELM327 GATT service")
    self.write_path, notify_path = matched
    fd_obj, _mtu = self._call(notify_path, BLUEZ_GATT, "AcquireNotify", "a{sv}", ({},), timeout=5.0)
    self.fd = fd_obj.to_raw_fd()
    self.transport_used = "ble"

  def _read(self) -> bytes:
    return self.sock.recv(1024) if self.sock is not None else os.read(self.fd, 1024)

  def cmd(self, text: str, wait_s: float = 2.0) -> str:
    if self.fd < 0:
      raise ConnectionError("Bluetooth ELM327 link not open")
    while select.select([self.fd], [], [], 0.0)[0]:
      if not self._read():
        raise ConnectionError("Bluetooth dongle disconnected")
    if self.sock is not None:
      self.sock.sendall((text + "\r").encode("ascii"))
    else:
      self._call(self.write_path, BLUEZ_GATT, "WriteValue", "aya{sv}", ((text + "\r").encode("ascii"), {"type": ("s", "command")}), timeout=3.0)
    buf = b""
    end = time.monotonic() + float(wait_s)
    while b">" not in buf:
      left = end - time.monotonic()
      if left <= 0.0 or not select.select([self.fd], [], [], left)[0]:
        break
      chunk = self._read()
      if not chunk:
        raise ConnectionError("Bluetooth dongle disconnected")
      buf += chunk
    return buf.decode("ascii", errors="replace").replace("\r", " ").replace(">", "").strip()

  def close(self) -> None:
    if self.sock is not None:
      with suppress(OSError):
        self.sock.close()
      self.sock = None
      self.fd = -1
    if self.fd >= 0:
      with suppress(OSError):
        os.close(self.fd)
      self.fd = -1
    dev = self.dev_path
    self.dev_path = None
    self.write_path = None
    if self.conn is not None:
      with suppress(Exception):
        self.conn.close()
      self.conn = None
    if dev:
      with suppress(Exception):
        from jeepney import DBusAddress, new_method_call
        from jeepney.io.blocking import open_dbus_connection
        with open_dbus_connection(bus="SYSTEM") as c:
          c.send_and_get_reply(new_method_call(DBusAddress(dev, bus_name="org.bluez", interface=BLUEZ_DEVICE), "Disconnect"), timeout=3.0)
    if self._bredr_disabled_adapter:
      _set_adapter_bredr(self._bredr_disabled_adapter, True)
      self._bredr_disabled_adapter = None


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
  elm: Elm327Protocol,
  *,
  log_dir: str = EV4_OBD_LOG_DIR,
  source: str = "obd",
  device: str = "",
  profiles: tuple[dict[str, Any], ...] = EV4_ECU_DISCOVERY_PROFILES,
  cancel_ev: threading.Event | None = None,
  on_progress: Callable[[dict[str, Any]], None] | None = None,
) -> dict[str, Any]:
  """Run a 100% read-only (UDS 0x22) EV4 ECU discovery sweep and persist raw HEX dump JSON."""
  started_wall = time.time()
  total_ecus = len(profiles)
  ecus_out: list[dict[str, Any]] = []
  probed_total = 0
  found_total = 0
  cancelled = False

  for idx, prof in enumerate(profiles):
    if cancel_ev is not None and cancel_ev.is_set():
      cancelled = True
      break
    ecu = int(prof["ecu"])
    name = str(prof.get("name") or f"0x{ecu:03X}")
    dids = [int(d) for d in prof.get("dids", ())]
    if not dids:
      continue

    if on_progress is not None:
      on_progress({
        "running": True,
        "progress_pct": int(round((idx / max(1, total_ecus)) * 100)),
        "current_ecu": f"0x{ecu:03X} {name}",
        "ecu_index": idx + 1,
        "ecu_total": total_ecus,
        "probed": probed_total,
        "found": found_total,
      })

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
      raw = elm.read_did(ecu, pdid, wait_s=1.0)
      if raw:
        alive = True
        found_total += 1
        body = raw[3:] if len(raw) > 3 else b""
        hits.append({
          "did": f"0x{pdid:04X}",
          "len": len(raw),
          "hex": raw.hex(),
          "ascii": _try_decode_ascii(body),
        })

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
        raw = elm.read_did(ecu, did, wait_s=1.4)
        if raw:
          found_total += 1
          body = raw[3:] if len(raw) > 3 else b""
          hits.append({
            "did": f"0x{did:04X}",
            "len": len(raw),
            "hex": raw.hex(),
            "ascii": _try_decode_ascii(body),
          })
      if hits:
        hits.sort(key=lambda h: h["did"])
        ecus_out.append({
          "ecu": f"0x{ecu:03X}",
          "rx": f"0x{ecu + 8:03X}",
          "name": name,
          "dids_found": len(hits),
          "dids": hits,
        })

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
    "elm": elm.elm_version,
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
  return {"filename": fn, "filepath": fp, "dump": dump}


class Ev4ObdController:
  """Background read-only EV4 ELM327 OBD-II polling, session logging, and ECU discovery controller."""

  def __init__(
    self,
    *,
    conf_path: str | None = None,
    uds_cache_path: str = EV4_BMS_UDS_CACHE_PATH,
    log_dir: str | None = None,
    on_update: Callable[[dict[str, Any]], None] | None = None,
  ) -> None:
    self.conf_path = conf_path
    self.uds_cache_path = uds_cache_path
    self.log_dir = log_dir or get_obd_log_dir(uds_cache_path)
    self.on_update = on_update
    self._lock = threading.Lock()
    self._config: dict[str, Any] = load_obd_config(conf_path)
    self._stop_ev = threading.Event()
    self._wake_ev = threading.Event()
    self._ecu_scan_req_ev = threading.Event()
    self._ecu_scan_cancel_ev = threading.Event()
    self._thread: threading.Thread | None = None
    self._decoder = Ev4BatteryDecoder(uds_cache_path=uds_cache_path, snapshot_path=None)
    self._logger = Ev4ObdSessionLogger(log_dir=self.log_dir)

    self._state: str = "off"
    self._active_transport: str = ""
    self._device_name: str = ""
    self._elm_version: str = ""
    self._last_error: str = ""
    self._last_poll_wall: float = 0.0
    self._poll_ok_count: int = 0
    self._poll_err_count: int = 0
    self._last_probe_mono: float = 0.0
    self._probe_cache: dict[str, Any] = {}
    self._ecu_scan_status: dict[str, Any] = {
      "running": False,
      "progress_pct": 0,
      "current_ecu": "",
      "ecu_index": 0,
      "ecu_total": len(EV4_ECU_DISCOVERY_PROFILES),
      "probed": 0,
      "found": 0,
      "last_file": "",
      "last_ecus_found": 0,
      "last_dids_found": 0,
      "error": "",
    }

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
    self._logger.close()

  def get_config(self) -> dict[str, Any]:
    with self._lock:
      return dict(self._config)

  def update_config(self, updates: dict[str, Any]) -> dict[str, Any]:
    nxt = save_obd_config(updates, self.conf_path)
    with self._lock:
      self._config = dict(nxt)
      self._last_error = ""
    if not nxt.get("logging_enabled", True):
      self._logger.close()
    self._wake_ev.set()
    if nxt.get("enabled"):
      self.start()
    return nxt

  def trigger_reconnect(self) -> None:
    with self._lock:
      self._last_error = ""
    self._wake_ev.set()
    if self.get_config().get("enabled"):
      self.start()

  def request_ecu_dump(self) -> dict[str, Any]:
    with self._lock:
      if self._ecu_scan_status.get("running"):
        return dict(self._ecu_scan_status)
      self._ecu_scan_status.update({
        "running": True,
        "progress_pct": 0,
        "current_ecu": "연결 준비중...",
        "ecu_index": 0,
        "ecu_total": len(EV4_ECU_DISCOVERY_PROFILES),
        "probed": 0,
        "found": 0,
        "error": "",
      })
    self._ecu_scan_cancel_ev.clear()
    self._ecu_scan_req_ev.set()
    self._wake_ev.set()
    self.start()
    return self.get_ecu_scan_status()

  def cancel_ecu_dump(self) -> dict[str, Any]:
    self._ecu_scan_cancel_ev.set()
    self._ecu_scan_req_ev.clear()
    return self.get_ecu_scan_status()

  def get_ecu_scan_status(self) -> dict[str, Any]:
    with self._lock:
      return dict(self._ecu_scan_status)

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

  def ingest_http(self, data: dict[str, Any]) -> dict[str, Any]:
    src = str(data.get("source") or "http")
    raw_frames: dict[str, str] = {}
    frames = data.get("frames") if isinstance(data, dict) else None
    if isinstance(frames, list):
      for fr in frames:
        if isinstance(fr, dict) and fr.get("hex"):
          with suppress(Exception):
            ecu_v = fr.get("ecu", EV4_BMS_UDS_TX_ADDR)
            ecu = int(str(ecu_v), 16) if isinstance(ecu_v, str) else int(ecu_v)
            did_v = fr.get("did", 0)
            did = int(str(did_v), 16) if isinstance(did_v, str) else int(did_v)
            hx = str(fr.get("hex") or "").replace(" ", "").replace("\n", "").strip().lower()
            if hx:
              raw_frames[f"{ecu:03x}:{did:04x}"] = hx
    with self._lock:
      log_on = bool(self._config.get("logging_enabled", True))
      self._decoder.load_uds_cache(only_if_newer=True)
      res = self._decoder.ingest_obd_payload(data, source=src)
      if res.get("ingested", 0) > 0:
        self._last_poll_wall = time.time()
        self._poll_ok_count += 1
        snap = self._decoder.to_dict()
      else:
        snap = None
    if snap is not None:
      if log_on:
        self._logger.record(raw_frames or {"http:direct": "decoded"}, snap, source=src, device="http_ingest")
      if self.on_update is not None:
        with suppress(Exception):
          self.on_update(snap)
    return res

  def _get_probe(self, force: bool = False) -> dict[str, Any]:
    now = time.monotonic()
    if force or not self._probe_cache or (now - self._last_probe_mono) > 15.0:
      self._probe_cache = probe_bluetooth_support()
      self._last_probe_mono = now
    return dict(self._probe_cache)

  def get_status(self, *, refresh_probe: bool = False) -> dict[str, Any]:
    probe = self._get_probe(force=refresh_probe)
    with self._lock:
      cfg = dict(self._config)
      self._decoder.load_uds_cache(only_if_newer=True)
      return {
        "config": cfg,
        "state": self._state if cfg.get("enabled") else "off",
        "connected": self._state == "connected",
        "active_transport": self._active_transport,
        "device_name": self._device_name,
        "elm_version": self._elm_version,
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
        "ecu_scan": dict(self._ecu_scan_status),
        **probe,
      }

  def _build_link(self, cfg: dict[str, Any]) -> tuple[Any, str]:
    tr = str(cfg.get("transport") or "auto")
    probe = self._get_probe()
    if tr == "ble":
      return BluezElmLink(cfg.get("ble_mac", "")), "ble"
    if tr == "tcp":
      return TcpElmLink(cfg.get("tcp_host", ""), int(cfg.get("tcp_port", 35000))), "tcp"
    if tr == "serial":
      return SerialElmLink(cfg.get("serial_port", ""), int(cfg.get("serial_baud", 38400))), "serial"
    # Auto-select priority: native BlueZ (if OS has BT & MAC set) -> USB-Serial -> Wi-Fi/TCP bridge
    if cfg.get("ble_mac") and probe.get("os_bt_capable"):
      return BluezElmLink(cfg["ble_mac"]), "ble"
    if cfg.get("serial_port") or probe.get("serial_ports"):
      return SerialElmLink(cfg.get("serial_port") or probe["serial_ports"][0], int(cfg.get("serial_baud", 38400))), "serial"
    if cfg.get("tcp_host"):
      return TcpElmLink(cfg["tcp_host"], int(cfg.get("tcp_port", 35000))), "tcp"
    raise LookupError("OBD transport not configured (set TCP host, USB serial port, or BLE MAC)")

  def poll_once(self, elm: Elm327Protocol, source: str, *, include_med: bool = True, include_slow: bool = True) -> int:
    queries: list[tuple[int, int]] = list(EV4_OBD_FAST_QUERIES)
    if include_med:
      queries.extend(EV4_OBD_MED_QUERIES)
    if include_slow:
      queries.extend(EV4_OBD_SLOW_QUERIES)
    got = 0
    raw_frames: dict[str, str] = {}
    with self._lock:
      log_on = bool(self._config.get("logging_enabled", True))
      dev_name = self._device_name or source
      self._decoder.load_uds_cache(only_if_newer=True)
    for ecu, did in queries:
      if self._stop_ev.is_set():
        break
      raw = elm.read_did(ecu, did, wait_s=2.0)
      if raw:
        raw_frames[f"{ecu:03x}:{did:04x}"] = raw.hex()
        with self._lock:
          if self._decoder.ingest_uds_reply(ecu, did, raw, source=source, save=False):
            got += 1
    if got > 0:
      with self._lock:
        self._decoder.save_uds_cache()
        self._last_poll_wall = time.time()
        self._poll_ok_count += 1
        snap = self._decoder.to_dict()
      if log_on:
        self._logger.record(raw_frames, snap, source=source, device=dev_name, elm_version=elm.elm_version)
      if self.on_update is not None:
        with suppress(Exception):
          self.on_update(snap)
    return got

  def _execute_ecu_dump_on_link(self, elm: Elm327Protocol, source: str, device: str) -> None:
    self._ecu_scan_req_ev.clear()
    def _cb(prog: dict[str, Any]) -> None:
      with self._lock:
        self._ecu_scan_status.update(prog)
    try:
      res = run_ecu_discovery_scan(
        elm,
        log_dir=self.log_dir,
        source=source,
        device=device,
        cancel_ev=self._ecu_scan_cancel_ev,
        on_progress=_cb,
      )
      dump = res["dump"]
      with self._lock:
        self._ecu_scan_status.update({
          "running": False,
          "progress_pct": 100,
          "current_ecu": "완료" if not dump.get("cancelled") else "중지됨",
          "probed": int(dump.get("dids_probed", 0)),
          "found": int(dump.get("dids_found", 0)),
          "last_file": res["filename"],
          "last_ecus_found": int(dump.get("ecus_found", 0)),
          "last_dids_found": int(dump.get("dids_found", 0)),
          "error": "",
        })
    except Exception as exc:
      with self._lock:
        self._ecu_scan_status.update({
          "running": False,
          "current_ecu": "오류",
          "error": str(exc)[:180],
        })

  def _run_loop(self) -> None:
    attempt = 0
    while not self._stop_ev.is_set():
      cfg = self.get_config()
      want_dump = self._ecu_scan_req_ev.is_set()
      if not cfg.get("enabled") and not want_dump:
        self._logger.close()
        with self._lock:
          self._state = "off"
          self._active_transport = ""
        self._wake_ev.wait(timeout=2.0)
        self._wake_ev.clear()
        attempt = 0
        continue

      link = None
      try:
        with self._lock:
          self._state = "connecting"
        link, tr_name = self._build_link(cfg)
        link.open()
        elm = Elm327Protocol(link)
        elm.init()
        actual_tr = getattr(link, "transport_used", tr_name)
        dev_name = str(getattr(link, "name", actual_tr))
        with self._lock:
          self._state = "connected"
          self._active_transport = actual_tr
          self._device_name = dev_name
          self._elm_version = elm.elm_version
          self._last_error = ""
        attempt = 0

        if not cfg.get("enabled") and self._ecu_scan_req_ev.is_set():
          self._execute_ecu_dump_on_link(elm, actual_tr, dev_name)
          continue

        last_med = 0.0
        last_slow = 0.0
        while not self._stop_ev.is_set():
          if self._ecu_scan_req_ev.is_set():
            self._execute_ecu_dump_on_link(elm, actual_tr, dev_name)
            self._wake_ev.clear()
            continue
          cur_cfg = self.get_config()
          if not cur_cfg.get("enabled") or self._wake_ev.is_set():
            self._wake_ev.clear()
            if self._ecu_scan_req_ev.is_set():
              continue
            break
          now = time.monotonic()
          do_med = (last_med <= 0.0) or ((now - last_med) >= 10.0)
          do_slow = (last_slow <= 0.0) or ((now - last_slow) >= 20.0)
          self.poll_once(elm, actual_tr, include_med=do_med, include_slow=do_slow)
          if do_med:
            last_med = now
          if do_slow:
            last_slow = now
          wait_s = max(1.0, float(cur_cfg.get("poll_interval_s", 2.0)))
          if self._wake_ev.wait(timeout=wait_s):
            self._wake_ev.clear()
            if self._ecu_scan_req_ev.is_set():
              continue
            break
      except Exception as exc:
        if self._ecu_scan_req_ev.is_set():
          self._ecu_scan_req_ev.clear()
          with self._lock:
            self._ecu_scan_status.update({
              "running": False,
              "current_ecu": "연결 실패",
              "error": str(exc)[:180],
            })
        with self._lock:
          self._state = "error"
          self._last_error = str(exc)[:180]
          self._poll_err_count += 1
        delay = _BACKOFF_S[min(attempt, len(_BACKOFF_S) - 1)]
        attempt += 1
        self._wake_ev.wait(timeout=delay)
        self._wake_ev.clear()
      finally:
        if link is not None:
          with suppress(Exception):
            link.close()
        self._logger.close()
        with self._lock:
          if self._state == "connected":
            self._state = "disconnected" if self._config.get("enabled") else "off"
