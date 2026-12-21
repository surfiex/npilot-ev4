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
import glob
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
}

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


class Ev4ObdController:
  """Background read-only EV4 ELM327 OBD-II polling controller (BLE/SPP, TCP, USB-Serial)."""

  def __init__(
    self,
    *,
    conf_path: str | None = None,
    uds_cache_path: str = EV4_BMS_UDS_CACHE_PATH,
    on_update: Callable[[dict[str, Any]], None] | None = None,
  ) -> None:
    self.conf_path = conf_path
    self.uds_cache_path = uds_cache_path
    self.on_update = on_update
    self._lock = threading.Lock()
    self._config: dict[str, Any] = load_obd_config(conf_path)
    self._stop_ev = threading.Event()
    self._wake_ev = threading.Event()
    self._thread: threading.Thread | None = None
    self._decoder = Ev4BatteryDecoder(uds_cache_path=uds_cache_path, snapshot_path=None)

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
    self._wake_ev.set()
    t = self._thread
    if t is not None and t.is_alive():
      t.join(timeout=3.0)
    self._thread = None

  def get_config(self) -> dict[str, Any]:
    with self._lock:
      return dict(self._config)

  def update_config(self, updates: dict[str, Any]) -> dict[str, Any]:
    nxt = save_obd_config(updates, self.conf_path)
    with self._lock:
      self._config = dict(nxt)
      self._last_error = ""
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

  def ingest_http(self, data: dict[str, Any]) -> dict[str, Any]:
    with self._lock:
      self._decoder.load_uds_cache(only_if_newer=True)
      res = self._decoder.ingest_obd_payload(data, source=str(data.get("source") or "http"))
      if res.get("ingested", 0) > 0:
        self._last_poll_wall = time.time()
        self._poll_ok_count += 1
        snap = self._decoder.to_dict()
      else:
        snap = None
    if snap is not None and self.on_update is not None:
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
    with self._lock:
      self._decoder.load_uds_cache(only_if_newer=True)
    for ecu, did in queries:
      if self._stop_ev.is_set():
        break
      raw = elm.read_did(ecu, did, wait_s=2.0)
      if raw:
        with self._lock:
          if self._decoder.ingest_uds_reply(ecu, did, raw, source=source, save=False):
            got += 1
    if got > 0:
      with self._lock:
        self._decoder.save_uds_cache()
        self._last_poll_wall = time.time()
        self._poll_ok_count += 1
        snap = self._decoder.to_dict()
      if self.on_update is not None:
        with suppress(Exception):
          self.on_update(snap)
    return got

  def _run_loop(self) -> None:
    attempt = 0
    while not self._stop_ev.is_set():
      cfg = self.get_config()
      if not cfg.get("enabled"):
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
        with self._lock:
          self._state = "connected"
          self._active_transport = actual_tr
          self._device_name = str(getattr(link, "name", actual_tr))
          self._elm_version = elm.elm_version
          self._last_error = ""
        attempt = 0

        last_med = 0.0
        last_slow = 0.0
        while not self._stop_ev.is_set():
          cur_cfg = self.get_config()
          if not cur_cfg.get("enabled") or self._wake_ev.is_set():
            self._wake_ev.clear()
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
            break
      except Exception as exc:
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
        with self._lock:
          if self._state == "connected":
            self._state = "disconnected"
