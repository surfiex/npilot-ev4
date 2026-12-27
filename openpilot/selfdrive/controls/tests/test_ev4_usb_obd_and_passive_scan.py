from __future__ import annotations

import ast
import json
import os
from pathlib import Path
import re
import struct
import tempfile
import unittest
from unittest.mock import patch

from openpilot.selfdrive.controls.neokii.ev4_battery import EV4_CELL_COUNT
from openpilot.selfdrive.controls.neokii.ev4_obd import (
  ELM_INIT_CMDS,
  Ev4ObdController,
  SerialElmLink,
  UsbSerialObdClient,
  inspect_obd_log,
  is_obd_usb_serial_port,
  list_usb_obd_ports,
  normalize_obd_config,
  parse_elm327_uds_reply,
  validate_uds_read_request,
)
from openpilot.selfdrive.controls.neokii.ev4_passive_temp_scan import (
  analyze_tpms_3a0_samples,
  format_report_ko,
  scan_bus0_temp_candidates,
)


def _sample_220101() -> bytes:
  d = bytearray(60)
  d[4] = int(72.5 * 2)
  struct.pack_into(">h", d, 10, 125)
  struct.pack_into(">H", d, 12, 3684)
  d[14] = 24
  d[15] = 22
  d[16:20] = bytes((23, 24, 24, 22))
  d[23] = 198
  d[24] = 12
  d[25] = 197
  d[26] = 41
  d[29] = 132
  struct.pack_into(">I", d, 30, 12345)
  struct.pack_into(">I", d, 34, 11982)
  struct.pack_into(">I", d, 38, 24806)
  struct.pack_into(">I", d, 42, 23104)
  struct.pack_into(">I", d, 46, 1_485_000)
  struct.pack_into(">H", d, 57, 1000)
  return b"\x62\x01\x01" + bytes(d)


def _sample_220105() -> bytes:
  d = bytearray(44)
  struct.pack_into(">H", d, 16, 12500)
  struct.pack_into(">H", d, 18, 21050)
  d[23] = 26
  struct.pack_into(">H", d, 25, 994)  # 99.4% SOH
  d[27] = 41
  struct.pack_into(">H", d, 28, 30250)  # 60.50 kWh
  d[30] = 12
  d[31] = int(75.0 * 2)
  return b"\x62\x01\x05" + bytes(d)


def _sample_tpms(temps: tuple[int, int, int, int] = (24, 25, 23, 24)) -> bytes:
  d = bytearray(24)
  psis = (36.0, 36.4, 35.8, 36.2)
  for i, (psi, tc) in enumerate(zip(psis, temps)):
    d[4 + 5 * i] = int(round(psi * 5.0))
    d[5 + 5 * i] = tc + 50
  return b"\x62\xC0\x0B" + bytes(d)


def _sample_hvac(indoor: float = 22.5, outdoor: float = 11.0) -> bytes:
  d = bytearray(10)
  d[5] = int((indoor + 40.0) * 2.0)
  d[6] = int((outdoor + 40.0) * 2.0)
  return b"\x62\x01\x00" + bytes(d)


def _format_elm_multiframe(payload: bytes, *, prefix: str = "SEARCHING...\r") -> str:
  hx = payload.hex().upper()
  total_hex = f"{len(payload):03X}"
  lines = [total_hex]
  chunk_size = 14  # 7 bytes per line
  for seq, pos in enumerate(range(0, len(hx), chunk_size)):
    lines.append(f"{seq:X}:{hx[pos:pos + chunk_size]}")
  return prefix + "\r".join(lines) + "\r>"


def _make_fake_sysfs_tty(root: Path, tty_name: str, vid: str, pid: str) -> Path:
  usb_dir = root / "usb_devices" / f"{tty_name}_dev"
  iface_dir = usb_dir / "1-1_1.0"
  iface_dir.mkdir(parents=True, exist_ok=True)
  (usb_dir / "idVendor").write_text(vid + "\n", encoding="utf-8")
  (usb_dir / "idProduct").write_text(pid + "\n", encoding="utf-8")
  tty_dir = root / "tty" / tty_name
  tty_dir.mkdir(parents=True, exist_ok=True)
  # Use symlink when permitted; fall back to direct files on restricted Windows setups
  try:
    os.symlink(iface_dir, tty_dir / "device")
  except OSError:
    dev_dir = tty_dir / "device"
    dev_dir.mkdir(parents=True, exist_ok=True)
    (dev_dir / "idVendor").write_text(vid + "\n", encoding="utf-8")
    (dev_dir / "idProduct").write_text(pid + "\n", encoding="utf-8")
  return Path(f"/dev/{tty_name}")


class _MockElmLink:
  def __init__(self, responses: dict[tuple[int, int], str | bytes], *, atal_question: bool = False):
    self.responses = dict(responses)
    self.atal_question = atal_question
    self.port = "/dev/ttyUSB0"
    self.active_baudrate = 115200
    self.name = "usb:///dev/ttyUSB0@115200"
    self.cmds: list[str] = []
    self.closed = False
    self._cur_header: int | None = None
    self._pending_count: dict[tuple[int, int], int] = {}

  def open(self) -> None:
    self.closed = False

  def close(self) -> None:
    self.closed = True

  def cmd(self, text: str, wait_s: float = 1.5) -> str:
    t = text.strip().upper()
    self.cmds.append(t)
    if t == "ATZ":
      return "ELM327 v2.3 / STN2255\r>"
    if t == "ATI":
      return "STN2255 v5.6\r>"
    if t == "ATAL":
      return "?\r>" if self.atal_question else "OK\r>"
    if t.startswith("ATSH"):
      self._cur_header = int(t[4:], 16)
      return "OK\r>"
    if t.startswith("AT"):
      return "OK\r>"
    if t.startswith("22") and len(t) == 6 and self._cur_header is not None:
      did = int(t[2:], 16)
      key = (self._cur_header, did)
      val = self.responses.get(key)
      if val is None:
        return "NO DATA\r>"
      if isinstance(val, list):
        idx = self._pending_count.get(key, 0)
        self._pending_count[key] = idx + 1
        val = val[min(idx, len(val) - 1)]
      if isinstance(val, bytes):
        if len(val) <= 7:
          return " ".join(f"{b:02X}" for b in val) + "\r>"
        return _format_elm_multiframe(val)
      return str(val)
    return "?\r>"


class TestUsbPortSafetyFilter(unittest.TestCase):
  def test_whitelist_and_explicit_blocklist(self):
    with tempfile.TemporaryDirectory() as td:
      sys_root = Path(td)
      tty_root = sys_root / "tty"
      allowed = [
        ("ttyUSB0", "0403", "6001"),  # FTDI (OBDLink EX/SX)
        ("ttyUSB1", "10c4", "ea60"),  # Silicon Labs CP210x
        ("ttyUSB2", "067b", "2303"),  # Prolific PL2303
        ("ttyACM0", "1a86", "7523"),  # WCH CH340
        ("ttyUSB3", "1a86", "55d4"),  # WCH CH9102
      ]
      blocked = [
        ("ttyUSB4", "2c7c", "0125"),  # Quectel LTE modem
        ("ttyUSB5", "05c6", "9008"),  # Qualcomm cellular / EDL
        ("ttyACM1", "1cbe", "0092"),  # TURZX USB HUD
        ("ttyUSB6", "1a86", "5722"),  # Legacy TURZX serial
        ("ttyACM2", "bbaa", "ddcc"),  # comma panda
        ("ttyACM3", "3801", "ddcc"),  # comma panda modern VID
        ("ttyACM4", "1546", "01a8"),  # u-blox GNSS
        ("rfcomm0", "0403", "6001"),  # Bluetooth RFCOMM must NEVER be accepted
      ]
      for name, vid, pid in allowed:
        p = _make_fake_sysfs_tty(sys_root, name, vid, pid)
        self.assertTrue(is_obd_usb_serial_port(str(p), sys_tty_root=str(tty_root)), f"should allow {name} {vid}:{pid}")
      for name, vid, pid in blocked:
        p = _make_fake_sysfs_tty(sys_root, name, vid, pid)
        self.assertFalse(is_obd_usb_serial_port(str(p), sys_tty_root=str(tty_root)), f"should block {name} {vid}:{pid}")

      # SerialElmLink MUST reject blocked devices even when port is explicitly passed
      link_modem = SerialElmLink(port="/dev/ttyUSB4", baudrate=115200, sys_tty_root=str(tty_root))
      with self.assertRaises(ValueError):
        link_modem._validate_port_safety("/dev/ttyUSB4")
      link_rfcomm = SerialElmLink(port="/dev/rfcomm0", baudrate=115200, sys_tty_root=str(tty_root))
      with self.assertRaises(ValueError):
        link_rfcomm._validate_port_safety("/dev/rfcomm0")

      # list_usb_obd_ports returns chip labels cleanly
      with patch("openpilot.selfdrive.controls.neokii.ev4_obd.glob.glob") as mock_glob:
        mock_glob.side_effect = lambda pat: ["/dev/ttyUSB0", "/dev/ttyUSB4"] if "ttyUSB" in pat else ["/dev/ttyACM0"]
        ports = list_usb_obd_ports(sys_tty_root=str(tty_root))
      self.assertEqual([p["port"] for p in ports], ["/dev/ttyACM0", "/dev/ttyUSB0"])
      self.assertIn("FTDI", ports[1]["chip"])


class TestElm327ParserAndUsbClient(unittest.TestCase):
  def test_parse_single_multiframe_errors_and_nrc(self):
    # Single frame
    hv = _sample_hvac(23.0, 10.5)
    raw, nrc = parse_elm327_uds_reply(" ".join(f"{b:02X}" for b in hv) + "\r>", 0x0100)
    self.assertEqual(raw, hv)
    self.assertIsNone(nrc)

    # Multi-frame ISO-TP with SEARCHING... prefix
    tp = _sample_tpms((28, 29, 26, 27))
    mf = _format_elm_multiframe(tp, prefix="SEARCHING...\rBUS INIT: OK\r")
    raw2, nrc2 = parse_elm327_uds_reply(mf, 0xC00B)
    self.assertEqual(raw2, tp)
    self.assertIsNone(nrc2)

    # Errors
    self.assertEqual(parse_elm327_uds_reply("NO DATA\r>", 0x0101), (b"", None))
    self.assertEqual(parse_elm327_uds_reply("CAN ERROR\r>", 0x0101), (b"", None))
    self.assertEqual(parse_elm327_uds_reply("UNABLE TO CONNECT\r>", 0x0101), (b"", None))

    # UDS Negative Responses
    self.assertEqual(parse_elm327_uds_reply("03 7F 22 31\r>", 0x0101), (b"", 0x31))
    self.assertEqual(parse_elm327_uds_reply("7F2278\r>", 0x0101), (b"", 0x78))

  def test_usb_client_init_readonly_guard_and_nrc(self):
    resp = {
      (0x7A0, 0xC00B): _sample_tpms((29, 30, 27, 28)),
      (0x7B3, 0x0100): _sample_hvac(22.5, 11.0),
      (0x7E4, 0x0101): ["03 7F 22 78\r>", _format_elm_multiframe(_sample_220101())],
      (0x7E4, 0x0105): _sample_220105(),
      (0x7E4, 0x0199): "03 7F 22 31\r>",
    }
    link = _MockElmLink(resp, atal_question=True)
    cli = UsbSerialObdClient(link=link)
    traces: list[tuple[str, str]] = []
    cli.open(on_trace=lambda m, l: traces.append((l, m)))
    try:
      self.assertTrue(cli.is_open)
      self.assertEqual(link.cmds[:len(ELM_INIT_CMDS)], list(ELM_INIT_CMDS))
      self.assertIn("ELM327", cli.elm_version)

      # Strict read-only guard on AT & UDS commands
      for bad_at in ("ATWS", "ATMA", "ATSP0", "ATSH600", "ATSH800"):
        with self.assertRaises(ValueError):
          cli._send_at(bad_at)
      for bad_svc in (0x2E, 0x14, 0x11, 0x27, 0x31):
        with self.assertRaises(ValueError):
          validate_uds_read_request(0x7E4, bad_svc, 0x0101)
        with self.assertRaises(ValueError):
          cli.read_did(0x7E4, 0x0101, service=bad_svc)
      for bad_ecu in (0x6FF, 0x7F8, 0x7FF, 0x100):
        with self.assertRaises(ValueError):
          cli.read_did(bad_ecu, 0x0101)

      # Read TPMS, HVAC, BMS (including NRC 0x78 retry!)
      self.assertEqual(cli.read_did(0x7A0, 0xC00B), _sample_tpms((29, 30, 27, 28)))
      self.assertEqual(cli.read_did(0x7B3, 0x0100), _sample_hvac(22.5, 11.0))
      with patch("openpilot.selfdrive.controls.neokii.ev4_obd.time.sleep"):
        self.assertEqual(cli.read_did(0x7E4, 0x0101), _sample_220101())
      self.assertEqual(cli.read_did(0x7E4, 0x0105), _sample_220105())

      # Non-0x78 NRC fast-skips & records
      self.assertEqual(cli.read_did(0x7E4, 0x0199), b"")
      self.assertEqual(cli.last_nrc, 0x31)
      self.assertEqual(cli.nrc_seen, {"0x7E4:0x0199->0x31": 1})
      hw = cli.get_hw_diag_summary()
      self.assertEqual(hw["transport"], "usb_serial")
      self.assertEqual(hw["rx_ok_cnt"], 4)
    finally:
      cli.close()
    self.assertTrue(link.closed)


class TestDualTransportController(unittest.TestCase):
  def test_config_normalization_and_no_usb_preserves_harness_behavior(self):
    cfg = normalize_obd_config({
      "usb_enabled": True,
      "usb_onroad_poll": True,
      "usb_live_interval_s": 0.5,  # clamped -> 2.0
      "usb_port": "/dev/rfcomm0",  # rejected -> ""
      "usb_baudrate": 99999,       # rejected -> 0
    })
    self.assertEqual(cfg["usb_live_interval_s"], 2.0)
    self.assertEqual(cfg["usb_port"], "")
    self.assertEqual(cfg["usb_baudrate"], 0)
    cfg2 = normalize_obd_config({"usb_port": "/dev/ttyUSB0", "usb_baudrate": 500000, "usb_live_interval_s": 120.0})
    self.assertEqual(cfg2["usb_port"], "/dev/ttyUSB0")
    self.assertEqual(cfg2["usb_baudrate"], 500000)
    self.assertEqual(cfg2["usb_live_interval_s"], 60.0)

    with tempfile.TemporaryDirectory() as td:
      ctrl = Ev4ObdController(
        conf_path=os.path.join(td, "obd.json"),
        uds_cache_path=os.path.join(td, "uds.json"),
        log_dir=os.path.join(td, "obd_logs"),
        lease_path=os.path.join(td, "lease"),
        park_pause_lease_path=os.path.join(td, "park_lease"),
        usb_port_lister=lambda: [],
      )
      st = ctrl.get_status()
      self.assertEqual(st["active_transport"], "harness")
      self.assertNotIn("kernel_bt_ok", st)
      self.assertFalse(st["usb_connected"])
      # Onroad without USB port or park_diag_ready MUST block manual poll & ECU scan
      ctrl._update_vehicle_state({"is_onroad": True, "harness_connected": True, "car_voltage_v": 14.3, "park_diag_ready": False})
      self.assertFalse(ctrl.request_manual_poll()["ok"])
      self.assertFalse(ctrl.request_ecu_dump()["running"])

  def test_onroad_usb_live_cycle_never_touches_harness_leases(self):
    resp = {
      (0x7A0, 0xC00B): _sample_tpms((31, 32, 29, 30)),
      (0x7B3, 0x0100): _sample_hvac(23.5, 9.5),
      (0x7E4, 0x0101): _sample_220101(),
      (0x7E4, 0x0105): _sample_220105(),
    }
    with tempfile.TemporaryDirectory() as td:
      lease_p = os.path.join(td, "harness_lease")
      park_p = os.path.join(td, "park_pause_lease")
      uds_p = os.path.join(td, "uds.json")
      log_d = os.path.join(td, "obd_logs")
      fake_ports = [{"port": "/dev/ttyUSB0", "vid": "0403", "pid": "6001", "chip": "FTDI (OBDLink EX/SX)"}]

      def _make_cli(port: str, baud: int):
        link = _MockElmLink(resp)
        link.port = port
        link.active_baudrate = baud or 115200
        return UsbSerialObdClient(link=link)

      ctrl = Ev4ObdController(
        conf_path=os.path.join(td, "obd.json"),
        uds_cache_path=uds_p,
        log_dir=log_d,
        lease_path=lease_p,
        park_pause_lease_path=park_p,
        usb_port_lister=lambda: fake_ports,
        usb_client_factory=_make_cli,
      )
      ctrl._update_vehicle_state({"is_onroad": True, "harness_connected": True, "car_voltage_v": 14.3, "park_diag_ready": False})
      with patch.object(ctrl, "start"):
        pr = ctrl.request_manual_poll()
        self.assertTrue(pr["ok"])
        self.assertTrue(pr.get("usb_serial"))
        self.assertFalse(pr.get("park_pause"))
        sr = ctrl.request_ecu_dump()
        self.assertTrue(sr["running"])
        self.assertFalse(sr["error"])

      cli = ctrl._ensure_usb_client(ctrl.get_config())
      self.assertIsNotNone(cli)
      try:
        got = ctrl.poll_usb_live_cycle(cli, include_fast=True, include_slow=False)
        self.assertEqual(got, 4)
        st = ctrl.get_status()
        self.assertTrue(st["usb_connected"])
        self.assertEqual(st["active_transport"], "usb_serial")
        self.assertTrue(st["connected"])
        self.assertAlmostEqual(st["soh_pct"], 99.4, places=1)
        self.assertEqual([w["temp_c"] for w in st["tpms"]], [31, 32, 29, 30])
        self.assertAlmostEqual(st["hvac_indoor_c"], 23.5, places=1)
        self.assertAlmostEqual(st["hvac_outdoor_c"], 9.5, places=1)
        self.assertFalse(os.path.exists(lease_p))
        self.assertFalse(os.path.exists(park_p))
        self.assertTrue(os.path.isfile(uds_p))

        ctrl._logger.close()
        logs = ctrl.list_logs()
        self.assertEqual(len(logs["sessions"]), 1)
        insp = inspect_obd_log(log_d, logs["sessions"][0]["name"])
        self.assertEqual(insp["header"]["source"], "usb_serial")
        self.assertIn("7a0:c00b", insp["dids_seen"])
        self.assertIn("7b3:0100", insp["dids_seen"])
      finally:
        ctrl._close_usb_client()


class TestPassiveBus0TempScanner(unittest.TestCase):
  def test_analyze_tpms_3a0_sentinel_noisy_and_warmup(self):
    # 1) All sentinel FF FF FF 3F -> insufficient_data
    sent = [(i * 0.2, bytes.fromhex("A64C23002727272801000000FFFFFF3F")) for i in range(10)]
    r_sent = analyze_tpms_3a0_samples(sent)
    self.assertEqual(r_sent["sentinel_frames"], 10)
    self.assertEqual(r_sent["verdict"], "insufficient_data")

    # 2) Noisy / high-variance non-temp bytes
    noisy_words = [bytes.fromhex("2B3C9A14"), bytes.fromhex("F102E47B"), bytes.fromhex("5A9904D2"), bytes.fromhex("80E34109")] * 5
    noisy = [(i * 0.2, bytes.fromhex("E90C25002727272801000000") + w) for i, w in enumerate(noisy_words)]
    r_noisy = analyze_tpms_3a0_samples(noisy)
    self.assertEqual(r_noisy["verdict"], "not_simple_temp")

    # 3) Monotonic tire warmup in bytes[12:16] (b - 50 -> 20..30 C)
    warmup = []
    for i in range(22):
      tc = 20 + (i // 2)
      tail = bytes((tc + 50, tc + 51, tc + 49, tc + 50))
      warmup.append((i * 1.0, bytes.fromhex("E90C25002727272801000000") + tail))
    r_warm = analyze_tpms_3a0_samples(warmup)
    self.assertEqual(r_warm["verdict"], "temp_candidate")
    self.assertIn("temp_candidate", format_report_ko({"tpms_3a0": r_warm, "bus0_temp_candidates": []}))

  def test_scan_bus0_temp_candidates_finds_hvac_and_warmup_ignores_counters(self):
    frames: dict[int, list[tuple[float, bytes]]] = {}
    # 0x4B0 @ 2Hz: byte[5] = hvac_half_c rising 20.0 -> 24.5 C, byte[6] = offset_50 rising 18 -> 26 C, byte[7] = rolling counter
    samples_4b0 = []
    for i in range(20):
      t = i * 0.5
      b = bytearray(8)
      b[5] = int((20.0 + min(4.5, i * 0.25) + 40.0) * 2.0)  # hvac_half_c
      b[6] = 18 + (i // 2) + 50                             # offset_50 warmup
      b[7] = (i * 5) & 0xFF                                 # noisy/wrapping counter
      samples_4b0.append((t, bytes(b)))
    frames[0x4B0] = samples_4b0

    cands = scan_bus0_temp_candidates(frames)
    self.assertGreaterEqual(len(cands), 2)
    top_addrs = {(c["addr"], c["byte"], c["encoding"]) for c in cands}
    self.assertIn(("0x4B0", 5, "hvac_half_c"), top_addrs)
    self.assertIn(("0x4B0", 6, "offset_50"), top_addrs)
    self.assertFalse(any(c["byte"] == 7 for c in cands))


class TestWebUiAndHudStaticRegressions(unittest.TestCase):
  def test_ntune_web_markers_and_no_forbidden_bt_code(self):
    repo_root = Path(__file__).resolve().parents[4]
    web_src = (repo_root / "openpilot/selfdrive/controls/neokii/ntune_web.py").read_text(encoding="utf-8")
    ast.parse(web_src)
    for marker in (
      "v-menu-search",
      "mobile-back-bar",
      "const NAV_GROUPS",
      'id:"obd_diag"',
      'id:"sound_ui"',
      'id:"base_backup"',
      "function renderObdTab(",
      "function renderBaseBackupTab(",
      "agy-seg-bar",
      "agy-md-tbl",
      "pollFailCount",
      "comma power",
      "/api/obd/poll",
      "/api/obd/logs",
      "/api/obd/ecu_scan",
      "obd-ecu-scan-card",
      "obd-logs-card",
      "obd-usb-enabled",
      "obd-usb-onroad",
      "obd-usb-interval",
      "obd-usb-port",
      "obd-usb-baud",
      "usb_live",
      "OBDLink EX/SX",
    ):
      self.assertIn(marker, web_src, f"missing marker: {marker}")
    for dead_marker in ("/api/obd/radio", "/api/obd/pair", "/api/obd/scan", "obd-ble-mac", "obd-tcp-host"):
      self.assertNotIn(dead_marker, web_src, f"forbidden dead marker found: {dead_marker}")
    self.assertEqual(re.findall(r"(?<![A-Za-z0-9_])toast\s*\(", web_src), [])
    self.assertEqual(re.findall(r"api\([^\n]*\{\s*method\s*:", web_src), [])

  def test_turzx_hud_ast_and_tpms_hvac_cache_keys(self):
    repo_root = Path(__file__).resolve().parents[4]
    hud_src = (repo_root / "openpilot/selfdrive/controls/neokii/turzx_hud.py").read_text(encoding="utf-8")
    ast.parse(hud_src)
    for needle in (
      "self.batt_obd_hvac_indoor_c",
      "self.batt_obd_hvac_outdoor_c",
      "st.batt_obd_hvac_indoor_c = getattr(d, \"obd_hvac_indoor_c\", None)",
      "st.batt_obd_hvac_outdoor_c = getattr(d, \"obd_hvac_outdoor_c\", None)",
      "fl_t, fr_t, rl_t, rr_t,",
      'f"PSI {w_temp_c}°C"',
      'f"실내 {int(round(hvac_in))}°"',
      'f"외기 {int(round(hvac_out))}°"',
    ):
      self.assertIn(needle, hud_src, f"missing HUD snippet: {needle}")
    self.assertEqual(EV4_CELL_COUNT, 93)


if __name__ == "__main__":
  unittest.main()
