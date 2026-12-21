from __future__ import annotations

import ast
import json
import os
import socket
import struct
import tempfile
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
from urllib.request import Request, urlopen

from opendbc.car.hyundai.pass_recovery import PassRecovery
from openpilot.selfdrive.controls.neokii.atc_controller import (
  ATC_MODE_OFF,
  AutoOvertakeConfig,
  Ev4AtcController,
  OVERTAKE_LEFT_CLEAR_CONFIRM_S,
)
from openpilot.selfdrive.controls.neokii.ev4_battery import (
  EV4_CELL_COUNT,
  Ev4BatteryDecoder,
  parse_hkmc_bms_uds_220101,
  parse_hkmc_bms_uds_220105,
  parse_hkmc_bms_uds_cells,
  parse_hkmc_bms_uds_det,
  parse_hkmc_hvac_0100,
  parse_hkmc_tpms_c00b,
)
from openpilot.selfdrive.controls.neokii.ev4_obd import (
  Elm327Protocol,
  Ev4ObdController,
  Ev4ObdSessionLogger,
  TcpElmLink,
  inspect_obd_log,
  is_obd_serial_port,
  list_obd_logs,
  parse_elm327_uds_reply,
  probe_bluetooth_support,
  run_ecu_discovery_scan,
)


def _format_isotp_elm(payload: bytes) -> str:
  """Format a full `62 <hi> <lo> ...` payload as ELM327 multi-frame ASCII reply with prompt."""
  n = len(payload)
  if n <= 7:
    return payload.hex().upper() + "\r\r>"
  lines = [f"{n:03X}"]
  idx = 0
  pos = 0
  while pos < n:
    chunk = payload[pos:pos + 7]
    if len(chunk) < 7:
      chunk += b"\xAA" * (7 - len(chunk))
    lines.append(f"{idx:X}:{chunk.hex().upper()}")
    pos += 7
    idx = (idx + 1) & 0xF
  return "\r".join(lines) + "\r\r>"


def _sample_220101() -> bytes:
  d = bytearray(60)
  d[4] = int(72.5 * 2)  # BMS SOC 72.5%
  struct.pack_into(">h", d, 10, 125)  # +12.5 A
  struct.pack_into(">H", d, 12, 3684)  # 368.4 V
  d[14] = 24  # max 24 C
  d[15] = 22  # min 22 C
  d[16:20] = bytes((23, 24, 24, 22))
  d[23] = 198  # 3.96 V max
  d[24] = 12
  d[25] = 197  # 3.94 V min
  d[26] = 41
  d[29] = 132  # 13.2 V aux
  struct.pack_into(">I", d, 30, 12345)  # 1234.5 Ah
  struct.pack_into(">I", d, 34, 11982)  # 1198.2 Ah
  struct.pack_into(">I", d, 38, 24806)  # 2480.6 kWh
  struct.pack_into(">I", d, 42, 23104)  # 2310.4 kWh
  struct.pack_into(">I", d, 46, 1_485_000)  # 412.5 h
  struct.pack_into(">H", d, 57, 1000)  # 1000 kOhm isolation
  return b"\x62\x01\x01" + bytes(d)


def _sample_220105() -> bytes:
  d = bytearray(44)
  struct.pack_into(">H", d, 16, 12500)  # 125.00 kW avail chg
  struct.pack_into(">H", d, 18, 21050)  # 210.50 kW avail dischg
  d[23] = 26  # heater 26 C
  struct.pack_into(">H", d, 25, 994)  # 99.4% SOH
  d[27] = 41  # max det cell #41
  struct.pack_into(">H", d, 28, 30250)  # 30250 * 2 Wh = 60.50 kWh remaining!
  d[30] = 12  # min det cell #12
  d[31] = int(75.0 * 2)  # display SOC 75.0%
  return b"\x62\x01\x05" + bytes(d)


def _sample_220111() -> bytes:
  d = bytearray(12)
  d[0:4] = b"\xff\xff\xff\xff"
  struct.pack_into(">H", d, 4, 48)  # AC 48
  struct.pack_into(">H", d, 6, 12)  # DC 12
  return b"\x62\x01\x11" + bytes(d)


def _sample_cells(did: int, base_byte: int = 197) -> bytes:
  d = bytearray(36)
  for i in range(32):
    d[4 + i] = base_byte + (i % 2)
  return bytes((0x62, (did >> 8) & 0xFF, did & 0xFF)) + bytes(d)


def _sample_det(did: int) -> bytes:
  d = bytearray(68)
  for i in range(16):
    struct.pack_into(">H", d, 4 + 4 * i, 1000)
    struct.pack_into(">H", d, 6 + 4 * i, 995 - (i % 4))  # 99.5..99.2%
  return bytes((0x62, (did >> 8) & 0xFF, did & 0xFF)) + bytes(d)


def _sample_tpms() -> bytes:
  d = bytearray(24)
  vals = ((36.0, 24), (36.4, 25), (35.8, 23), (36.2, 24))
  for i, (psi, tc) in enumerate(vals):
    d[4 + 5 * i] = int(round(psi * 5.0))
    d[5 + 5 * i] = tc + 50
  return b"\x62\xC0\x0B" + bytes(d)


def _sample_hvac() -> bytes:
  d = bytearray(10)
  d[5] = int((22.5 + 40.0) * 2.0)
  d[6] = int((11.0 + 40.0) * 2.0)
  return b"\x62\x01\x00" + bytes(d)


class TestPassRecovery(unittest.TestCase):
  def test_early_cancel_and_driver_countersteer_priority(self):
    for side, sign in (("left", 1), ("right", -1)):
      g = PassRecovery()
      cs = NS(steeringTorque=0.0, steeringPressed=False, steeringAngleDeg=0.0)
      meta = NS(laneChangeState="laneChangeStarting", laneChangeDirection=side, autoOvertakeDirection=side)
      target = 4.0 * sign
      self.assertEqual(g.update(0, True, meta, cs, target), (target, 250.0))
      meta.laneChangeState = "off"
      # Cancelled side suppressed for 1.0s
      self.assertEqual(g.update(50_000_000, True, meta, cs, target), (0.0, 250.0))
      # Opposite side allowed untouched
      self.assertEqual(g.update(60_000_000, True, meta, cs, -target), (-target, 250.0))
      # Driver counter-steer against cancelled side lowers authority cap to 25 and restarts 1s hold + 1s fade
      cs.steeringPressed, cs.steeringTorque = True, -400.0 * sign
      cs.steeringAngleDeg = -target
      self.assertEqual(g.update(1_000_000_000, True, meta, cs, target), (-target, 25.0))
      cs.steeringPressed = False
      self.assertEqual(g.update(1_800_000_000, True, meta, cs, target), (-target, 25.0))
      ang_mid, cap_mid = g.update(2_500_000_000, True, meta, cs, target)
      self.assertAlmostEqual(ang_mid, 0.0, places=5)
      self.assertAlmostEqual(cap_mid, 137.5, places=5)
      self.assertEqual(g.update(3_000_000_000, True, meta, cs, target), (target, 250.0))

  def test_auto_side_param_and_no_spurious_trigger(self):
    # Works via nPilot ATC auto_side without meta.autoOvertakeDirection
    g = PassRecovery()
    cs = NS(steeringTorque=0.0, steeringPressed=False, steeringAngleDeg=0.0)
    meta = NS(laneChangeState="laneChangeStarting", laneChangeDirection="left")
    self.assertEqual(g.update(100, True, meta, cs, 3.0, auto_side="left"), (3.0, 250.0))
    meta.laneChangeState = "off"
    self.assertEqual(g.update(50_000_100, True, meta, cs, 3.0), (0.0, 250.0))

    # Manual / completed / inactive / stale must NOT arm suppression
    for case in ("manual", "completed", "inactive", "stale"):
      g2 = PassRecovery()
      m2 = NS(laneChangeState="laneChangeStarting", laneChangeDirection="left")
      g2.update(0, True, m2, cs, 3.0, auto_side="" if case == "manual" else "left")
      if case == "completed":
        m2.laneChangeState = "laneChangeFinishing"
        g2.update(10, True, m2, cs, 3.0)
      elif case == "inactive":
        g2.update(10, False, None, cs, 3.0)
      m2.laneChangeState = "off"
      now_ns = 200_000_000 if case == "stale" else 20
      self.assertEqual(g2.update(now_ns, True, m2, cs, 3.0), (3.0, 250.0))


class TestAtcLeftClearAndRearSaturation(unittest.TestCase):
  @staticmethod
  def _cs(v_kph: float = 98.0):
    return NS(
      vEgo=v_kph / 3.6,
      canValid=True,
      gearShifter="drive",
      steeringPressed=False,
      brakePressed=False,
      gasPressed=False,
      steerFaultTemporary=False,
      steerFaultPermanent=False,
      steeringAngleDeg=0.0,
      leftBlindspot=False,
      rightBlindspot=False,
      leftBlinker=False,
      rightBlinker=False,
      leadDistanceBars=3,
    )

  @staticmethod
  def _ev4(left_rear: dict, right_rear: dict | None = None, cur_lane: int = 2):
    return {
      "available": True,
      "tbt": {"active": False, "direction": "none", "dist_m": 0.0, "label": ""},
      "adasis": {"link_class": 1, "road_class": 1, "tunnel_active": False, "stub_dist_m": 0.0},
      "lane_cam": {
        "available": True, "left_style": "dashed", "right_style": "dashed",
        "left_solid": False, "right_solid": False, "left_blue": False, "right_blue": False,
        "lane_pos_valid": True, "current_lane": cur_lane, "lane_count": 3,
      },
      "rear_radar": {
        "available": True,
        "left": left_rear,
        "right": right_rear or {"dist_m": 0.0, "far_approach": False, "receding": False, "oem_bsd": False},
      },
      "chassis": {"slip_active": False, "tcs_state": 0},
    }

  def test_ev4_left_clear_requires_continuous_0_8s_after_block_clears(self):
    atc = Ev4AtcController()
    cfg = AutoOvertakeConfig(
      enabled=True, min_speed_kph=60.0, speed_drop_pct=10.0, max_drop_pct=30.0,
      fast_speed_diff_kph=20.0, slow_time_s=10.0, cooldown_s=20.0, return_right=True, far_bsd_guard=True,
    )
    lead = {"leadOne": {"present": True, "radar": True, "dRel": 55.0, "vLead": 72.0 / 3.6, "vLeadK": 72.0 / 3.6}}
    ev4_blk = self._ev4({"dist_m": 15.0, "far_approach": False, "receding": False, "oem_bsd": False})
    ev4_clr = self._ev4({"dist_m": 0.0, "far_approach": False, "receding": False, "oem_bsd": False})
    cs = self._cs(98.0)

    # First 2.0s: fast overtake timer matures while left lane is blocked
    t = 100.0
    for _ in range(10):
      t += 0.2
      d = atc.update(cs, True, now=t, ev4_shm=ev4_blk, nda_shm={}, cits_shm={},
                     radar_state=lead, v_cruise_kph=100.0, cruise_enabled=True,
                     atc_mode=ATC_MODE_OFF, overtake_cfg=cfg, publish_shm=False)
      self.assertFalse(d.gates_clear)

    # Next 0.6s (3 ticks * 0.2s < 0.8s): must STILL wait for continuous 0.8s left-clear!
    for _ in range(3):
      t += 0.2
      d = atc.update(cs, True, now=t, ev4_shm=ev4_clr, nda_shm={}, cits_shm={},
                     radar_state=lead, v_cruise_kph=100.0, cruise_enabled=True,
                     atc_mode=ATC_MODE_OFF, overtake_cfg=cfg, publish_shm=False)
      self.assertFalse(d.active)
      self.assertEqual(d.blocked_reason, "좌측안전 확인중")

    # 4th clear tick (0.8s >= OVERTAKE_LEFT_CLEAR_CONFIRM_S): latches overtake_left!
    t += 0.2
    self.assertAlmostEqual(OVERTAKE_LEFT_CLEAR_CONFIRM_S, 0.8, places=3)
    d_go = atc.update(cs, True, now=t, ev4_shm=ev4_clr, nda_shm={}, cits_shm={},
                      radar_state=lead, v_cruise_kph=100.0, cruise_enabled=True,
                      atc_mode=ATC_MODE_OFF, overtake_cfg=cfg, publish_shm=False)
    self.assertTrue(d_go.active)
    self.assertEqual(d_go.action, "overtake_left")

  def test_ev4_rear_saturation_blocks_non_receding_overtake_and_return(self):
    atc = Ev4AtcController()
    # Even with far_bsd_guard=False, saturated non-receding rear radar (>=24.9m) MUST block!
    cfg = AutoOvertakeConfig(
      enabled=True, min_speed_kph=60.0, speed_drop_pct=10.0, max_drop_pct=30.0,
      fast_speed_diff_kph=20.0, slow_time_s=4.0, cooldown_s=20.0, return_right=True, far_bsd_guard=False,
    )
    lead = {"leadOne": {"present": True, "radar": True, "dRel": 55.0, "vLead": 72.0 / 3.6, "vLeadK": 72.0 / 3.6}}
    ev4_sat = self._ev4({"dist_m": 25.0, "far_approach": False, "receding": False, "oem_bsd": False})
    cs = self._cs(98.0)
    t = 200.0
    dec = None
    for _ in range(10):
      t += 0.2
      dec = atc.update(cs, True, now=t, ev4_shm=ev4_sat, nda_shm={}, cits_shm={},
                       radar_state=lead, v_cruise_kph=100.0, cruise_enabled=True,
                       atc_mode=ATC_MODE_OFF, overtake_cfg=cfg, publish_shm=False)
    self.assertFalse(dec.gates_clear)
    self.assertIn("후방포화", dec.blocked_reason)

    # Right-return guard: non-receding 25.0m blocks; receding 25.0m does NOT block
    blk_sat, reason_sat = Ev4AtcController._right_return_bsd_blocking(
      cs, False, {"right": {"dist_m": 25.0, "far_approach": False, "receding": False, "oem_bsd": False}}, None, False,
    )
    self.assertTrue(blk_sat)
    self.assertIn("후방포화", reason_sat)
    blk_rec, _ = Ev4AtcController._right_return_bsd_blocking(
      cs, False, {"right": {"dist_m": 25.0, "far_approach": False, "receding": True, "oem_bsd": False}}, None, False,
    )
    self.assertFalse(blk_rec)


class TestHardwaredNetworkMeteredReconcile(unittest.TestCase):
  def test_hardwared_reconciles_network_metered_on_samples(self):
    root = Path(__file__).resolve().parents[4]
    src = (root / "openpilot/system/hardware/hardwared.py").read_text(encoding="utf-8")
    ast.parse(src)
    self.assertIn("check_metered = True", src)
    self.assertIn('if params.get("NetworkMetered") != msg.deviceState.networkMetered:', src)
    self.assertIn('params.put_bool("NetworkMetered", msg.deviceState.networkMetered)', src)
    self.assertNotIn("network_metered_prev", src)


class TestEv4BatteryCcncAndObdEngine(unittest.TestCase):
  def test_ccnc_uds_decoders_and_full_93_cell_merge(self):
    r1 = parse_hkmc_bms_uds_220101(_sample_220101())
    self.assertEqual(r1["isolation_kohm"], 1000)
    self.assertAlmostEqual(r1["cum_chg_kwh"], 2480.6, places=1)
    self.assertAlmostEqual(r1["uds_pack_v"], 368.4, places=1)

    r5 = parse_hkmc_bms_uds_220105(_sample_220105(), live_disp_soc=75.0)
    self.assertAlmostEqual(r5["soh_pct"], 99.4, places=1)
    self.assertAlmostEqual(r5["remaining_kwh"], 60.50, places=2)
    self.assertAlmostEqual(r5["avail_chg_kw"], 125.0, places=2)
    self.assertAlmostEqual(r5["avail_dischg_kw"], 210.5, places=2)
    self.assertAlmostEqual(r5["batt_heater_temp_c"], 26.0, places=1)
    self.assertAlmostEqual(r5["uds_disp_soc_pct"], 75.0, places=1)

    c1 = parse_hkmc_bms_uds_cells(0x0102, _sample_cells(0x0102))
    c2 = parse_hkmc_bms_uds_cells(0x0103, _sample_cells(0x0103))
    c3 = parse_hkmc_bms_uds_cells(0x0104, _sample_cells(0x0104))
    self.assertEqual(len(c1), 32)
    self.assertEqual(len(c2), 32)
    self.assertEqual(len(c3), 29)  # 32 + 32 + 29 = 93 EV4 cells!

    det = parse_hkmc_bms_uds_det(0x0135, _sample_det(0x0135))
    self.assertEqual(len(det), 16)
    self.assertAlmostEqual(det[0], 99.5, places=1)

    tpms = parse_hkmc_tpms_c00b(_sample_tpms())
    self.assertEqual(len(tpms), 4)
    self.assertEqual(tpms[0]["pos"], "FL")
    self.assertAlmostEqual(tpms[0]["psi"], 36.0, places=1)
    self.assertEqual(tpms[0]["temp_c"], 24)

    hvac = parse_hkmc_hvac_0100(_sample_hvac())
    self.assertAlmostEqual(hvac["obd_hvac_indoor_c"], 22.5, places=1)
    self.assertAlmostEqual(hvac["obd_hvac_outdoor_c"], 11.0, places=1)

    # Full merge into Ev4BatteryDecoder preserves 1mV Bus 0 passive cell & never downgrades uds_status="ok"
    with tempfile.TemporaryDirectory() as td:
      cache_p = os.path.join(td, "uds.json")
      dec = Ev4BatteryDecoder(uds_cache_path=cache_p, snapshot_path=None)
      dec.cells_mv[0] = 3951  # 1 mV Bus 0 passive sample
      for did in (0x0102, 0x0103, 0x0104):
        self.assertTrue(dec.ingest_uds_reply(0x7E4, did, _sample_cells(did), source="tcp", save=False))
      self.assertEqual(dec.cells_mv[0], 3951)  # Bus 0 1mV preserved!
      self.assertEqual(sum(1 for v in dec.cells_mv if v > 0), EV4_CELL_COUNT)
      dec._apply_uds_dict({"uds_status": "no_reply"})
      self.assertEqual(dec.uds_status, "ok")

  def test_elm327_readonly_guard_and_multiframe_parser(self):
    class _DummyLink:
      def __init__(self):
        self.sent: list[str] = []
        self.fail_once = True

      def cmd(self, text: str, _wait: float) -> str:
        self.sent.append(text)
        if text == "220105" and self.fail_once:
          self.fail_once = False
          return "CAN ERROR"
        if text == "220105":
          return _format_isotp_elm(_sample_220105())
        return "OK"

    link = _DummyLink()
    elm = Elm327Protocol(link)
    elm.init()
    # Non-0x22 write / clear / reset commands MUST raise before reaching link!
    with self.assertRaises(ValueError):
      elm._send_uds(0x7E4, "2E0105", 1.0)
    with self.assertRaises(ValueError):
      elm._send_uds(0x7E4, "14FFFFFF", 1.0)
    with self.assertRaises(ValueError):
      elm._send_uds(0x7E4, "1101", 1.0)
    with self.assertRaises(ValueError):
      elm.read_did(0x6FF, 0x0101)
    with self.assertRaises(ValueError):
      elm._send_at("ATWS")

    # Valid read retries once on CAN ERROR and parses multi-frame ISO-TP cleanly
    raw = elm.read_did(0x7E4, 0x0105)
    self.assertEqual(raw, _sample_220105())
    self.assertEqual(parse_elm327_uds_reply("NO DATA", 0x0105), b"")

  def test_tcp_loopback_end_to_end_obd_poll_and_web_api(self):
    responses = {
      (0x7E4, "220101"): _format_isotp_elm(_sample_220101()),
      (0x7E4, "220105"): _format_isotp_elm(_sample_220105()),
      (0x7E4, "220111"): _format_isotp_elm(_sample_220111()),
      (0x7E4, "220102"): _format_isotp_elm(_sample_cells(0x0102)),
      (0x7E4, "220103"): _format_isotp_elm(_sample_cells(0x0103)),
      (0x7E4, "220104"): _format_isotp_elm(_sample_cells(0x0104)),
      (0x7E4, "220135"): _format_isotp_elm(_sample_det(0x0135)),
      (0x7A0, "22C00B"): _format_isotp_elm(_sample_tpms()),
      (0x7B3, "220100"): _format_isotp_elm(_sample_hvac()),
    }

    srv_sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv_sock.bind(("127.0.0.1", 0))
    port = srv_sock.getsockname()[1]
    srv_sock.listen(1)
    stop_srv = threading.Event()

    def _mock_elm_server():
      srv_sock.settimeout(0.5)
      try:
        while not stop_srv.is_set():
          try:
            conn, _ = srv_sock.accept()
          except socket.timeout:
            continue
          with conn:
            conn.settimeout(2.0)
            ecu = 0x7E4
            buf = b""
            while not stop_srv.is_set():
              try:
                chunk = conn.recv(256)
              except socket.timeout:
                break
              if not chunk:
                break
              buf += chunk
              while b"\r" in buf:
                line, buf = buf.split(b"\r", 1)
                cmd = line.decode("ascii", errors="ignore").strip().upper()
                if cmd == "ATZ":
                  conn.sendall(b"ELM327 v1.5\r\r>")
                elif cmd.startswith("ATSH"):
                  ecu = int(cmd[4:], 16)
                  conn.sendall(b"OK\r\r>")
                elif cmd.startswith("AT"):
                  conn.sendall(b"OK\r\r>")
                else:
                  rep = responses.get((ecu, cmd), "NO DATA\r\r>")
                  conn.sendall(rep.encode("ascii"))
      finally:
        srv_sock.close()

    t = threading.Thread(target=_mock_elm_server, daemon=True)
    t.start()

    try:
      with tempfile.TemporaryDirectory() as td:
        conf_p = os.path.join(td, "ntune.json")
        uds_p = os.path.join(td, "ev4_bms_uds_cache.json")
        ctrl = Ev4ObdController(conf_path=conf_p, uds_cache_path=uds_p)
        link = TcpElmLink("127.0.0.1", port)
        link.open()
        try:
          elm = Elm327Protocol(link)
          elm.init()
          got = ctrl.poll_once(elm, "tcp", include_med=True, include_slow=True)
        finally:
          link.close()
        ctrl._logger.close()

        self.assertGreaterEqual(got, 9)
        st = ctrl.get_status()
        self.assertAlmostEqual(st["soh_pct"], 99.4, places=1)
        self.assertAlmostEqual(st["remaining_kwh"], 60.50, places=2)
        self.assertEqual(st["cells_populated"], EV4_CELL_COUNT)
        self.assertEqual(len(st["tpms"]), 4)
        self.assertAlmostEqual(st["hvac_indoor_c"], 22.5, places=1)
        self.assertTrue(os.path.isfile(uds_p))

        # Verify probe_bluetooth_support never throws and never exposes Quectel LTE modem ports
        probe = probe_bluetooth_support()
        self.assertIn("kernel_bt_ok", probe)
        self.assertIn("bluez_available", probe)
        self.assertIn("os_bt_capable", probe)
        self.assertIn("agnos_version", probe)
        self.assertTrue(is_obd_serial_port("/dev/rfcomm0"))
        for sp in probe["serial_ports"]:
          self.assertTrue(is_obd_serial_port(sp))

        # Verify launch_chffrplus.sh accepts 20.8-carrot-bt1 and agnos-bt.json is valid
        repo_root = Path(__file__).resolve().parents[4]
        lsh = (repo_root / "launch_chffrplus.sh").read_text(encoding="utf-8")
        self.assertIn("-carrot-bt1", lsh)
        bt_manifest = json.loads((repo_root / "openpilot/system/hardware/comma/agnos-bt.json").read_text(encoding="utf-8"))
        self.assertEqual([p["name"] for p in bt_manifest], ["xbl", "xbl_config", "abl", "aop", "devcfg", "boot", "system"])
        self.assertIn("agnos-20.8-carrot-bt1", bt_manifest[-1]["url"])

        # Verify TURZX HUD Page 5 & Page 6 render cleanly with OBD 93-cell + remaining_kwh
        from openpilot.selfdrive.controls.neokii.turzx_hud import HudTelemetryState, TurzxHudRenderer
        dec2 = Ev4BatteryDecoder(uds_cache_path=uds_p, snapshot_path=None)
        hs = HudTelemetryState()
        hs.batt_soc_pct = 75.0
        hs.batt_pack_v = 368.4
        hs.batt_soh_pct = dec2.soh_pct
        hs.batt_remaining_kwh = dec2.remaining_kwh
        hs.batt_obd_source = dec2.obd_source
        hs.batt_cells_mv = list(dec2.cells_mv)
        hs.batt_cell_min_mv = dec2.effective_cell_min_mv
        hs.batt_cell_max_mv = dec2.effective_cell_max_mv
        hs.batt_cell_diff_mv = dec2.cell_diff_mv
        rend = TurzxHudRenderer()
        im5 = rend.render(hs, {"page": 5, "theme": "dark"}, {}, None)
        im6 = rend.render(hs, {"page": 6, "theme": "dark"}, {}, None)
        self.assertEqual(im5.size, (1920, 462))
        self.assertEqual(im6.size, (1920, 462))

        # Verify NTuneWebServer OBD APIs + HTTP ingest end-to-end
        from openpilot.selfdrive.controls.neokii.ntune_web import create_server
        srv = create_server("127.0.0.1", 0, conf_path=conf_p, start_collector=False)
        w_thr = threading.Thread(target=srv.serve_forever, daemon=True)
        w_thr.start()
        try:
          base = f"http://127.0.0.1:{srv.bind_port}"
          with urlopen(f"{base}/api/obd/status", timeout=3.0) as r:
            js = json.loads(r.read().decode("utf-8"))
          self.assertTrue(js["ok"])
          self.assertIn("kernel_bt_ok", js)

          req = Request(
            f"{base}/api/battery/obd_ingest",
            data=json.dumps({
              "source": "http",
              "frames": [
                {"ecu": "7E4", "did": "0105", "hex": _sample_220105().hex()},
                {"ecu": "7A0", "did": "C00B", "hex": _sample_tpms().hex()},
              ],
            }).encode("utf-8"),
            headers={"Content-Type": "application/json"},
            method="POST",
          )
          with urlopen(req, timeout=3.0) as r:
            ing = json.loads(r.read().decode("utf-8"))
          self.assertTrue(ing["ok"])
          self.assertEqual(ing["ingested"], 2)
          self.assertAlmostEqual(ing["soh_pct"], 99.4, places=1)

          req_cfg = Request(
            f"{base}/api/obd/config",
            data=json.dumps({"enabled": False, "transport": "tcp", "tcp_host": "192.168.77.1", "tcp_port": 35000}).encode("utf-8"),
            headers={"Content-Type": "application/json"},
            method="POST",
          )
          with urlopen(req_cfg, timeout=3.0) as r:
            cfg_res = json.loads(r.read().decode("utf-8"))
          self.assertTrue(cfg_res["ok"])
          self.assertEqual(cfg_res["config"]["tcp_host"], "192.168.77.1")

          # Verify redesigned vertical-base Web UI shell, OBD tab separation, AGY chat/MD/retry & zero bad API/toast calls
          with urlopen(f"{base}/", timeout=3.0) as r:
            html = r.read().decode("utf-8")
          for marker in (
            "v-menu-search",
            "mobile-back-bar",
            "const NAV_GROUPS",
            'id:"obd_bt"',
            'id:"sound_ui"',
            'id:"base_backup"',
            "function renderObdTab(",
            "function renderBaseBackupTab(",
            "agy-seg-bar",
            "agy-md-tbl",
            "pollFailCount",
            "/api/obd/radio",
            "/api/obd/logs",
            "/api/obd/ecu_scan",
            "obd-ecu-scan-card",
            "obd-logs-card",
          ):
            self.assertIn(marker, html)
          import re
          self.assertEqual(re.findall(r"(?<![A-Za-z0-9_])toast\s*\(", html), [])
          self.assertEqual(re.findall(r"api\([^\n]*\{\s*method\s*:", html), [])

          # Verify OBD session logger & ECU dump APIs end-to-end
          with urlopen(f"{base}/api/obd/logs", timeout=3.0) as r:
            logs_js = json.loads(r.read().decode("utf-8"))
          self.assertTrue(logs_js["ok"])
          self.assertGreaterEqual(len(logs_js["sessions"]), 1)
          active_sess = logs_js["sessions"][0]["name"]

          # Close active logger before download/inspect/delete checks
          srv.obd_controller._logger.close()
          with urlopen(f"{base}/api/obd/logs/inspect?name={active_sess}", timeout=3.0) as r:
            insp = json.loads(r.read().decode("utf-8"))
          self.assertTrue(insp["ok"])
          self.assertEqual(insp["kind"], "session")
          self.assertGreaterEqual(insp["records"], 1)
          self.assertIn("7e4:0105", insp["dids_seen"])
          self.assertAlmostEqual(insp["end"]["soh_pct"], 99.4, places=1)

          with urlopen(f"{base}/api/obd/logs/download?name={active_sess}", timeout=3.0) as r:
            gz_bytes = r.read()
          self.assertEqual(gz_bytes[:2], b"\x1f\x8b")  # Valid gzip magic header!

          req_del = Request(
            f"{base}/api/obd/logs/delete",
            data=json.dumps({"name": active_sess}).encode("utf-8"),
            headers={"Content-Type": "application/json"},
            method="POST",
          )
          with urlopen(req_del, timeout=3.0) as r:
            del_res = json.loads(r.read().decode("utf-8"))
          self.assertTrue(del_res["ok"])
          self.assertEqual(del_res["deleted"], active_sess)
        finally:
          srv.shutdown()
          srv.obd_controller.stop()
          srv.server_close()

        # Verify read-only EV4 Full ECU Discovery Scanner (ICCU 0x7E5 + BMS 0x7E4 + TPMS + HVAC + fast-skip dead ECUs)
        iccu_part = b"\x62\xF1\x87" + b"36400-1X000-EV4"
        responses[(0x7E5, "22F187")] = _format_isotp_elm(iccu_part)
        responses[(0x7E5, "220100")] = _format_isotp_elm(b"\x62\x01\x00\x11\x22\x33\x44")
        link2 = TcpElmLink("127.0.0.1", port)
        link2.open()
        try:
          elm2 = Elm327Protocol(link2)
          elm2.init()
          scan_res = run_ecu_discovery_scan(
            elm2,
            log_dir=ctrl.log_dir,
            source="tcp",
            device="mock-ev4",
          )
        finally:
          link2.close()
        dump = scan_res["dump"]
        self.assertTrue(dump["readonly_only"])
        self.assertEqual(dump["ecus_found"], 4)  # BMS 7E4, ICCU 7E5, TPMS 7A0, HVAC 7B3
        ecu_ids = {e["ecu"] for e in dump["ecus"]}
        self.assertEqual(ecu_ids, {"0x7E4", "0x7E5", "0x7A0", "0x7B3"})
        iccu_rec = next(e for e in dump["ecus"] if e["ecu"] == "0x7E5")
        f187_hit = next(d for d in iccu_rec["dids"] if d["did"] == "0xF187")
        self.assertEqual(f187_hit["ascii"], "36400-1X000-EV4")
        dump_insp = inspect_obd_log(ctrl.log_dir, scan_res["filename"])
        self.assertEqual(dump_insp["kind"], "dump")
        self.assertEqual(dump_insp["dump"]["ecus_found"], 4)

        # Verify DriveSession records OBD SOH, remaining kWh, TPMS, HVAC & charge counts cleanly
        from openpilot.selfdrive.controls.neokii.drive_summary import DriveSession
        sess = DriveSession(car_name="KIA_EV4", git_info={"branch": "hkg_mici", "commit": "test"}, ntune_snapshot={})
        cs_stub = NS(
          vEgo=15.0, steeringAngleDeg=0.0, steeringTorque=0.0, steeringPressed=False,
          brakePressed=False, gasPressed=False, standStill=False, aEgo=0.0,
          steerFaultTemporary=False, steerFaultPermanent=False,
        )
        batt_sample = {
          "available": True, "soc_pct": 75.0, "bms_soc_pct": 72.5, "pack_v": 368.4,
          "temp_min_c": 22.0, "temp_max_c": 24.0, "cell_diff_mv": 14, "cells_populated": 93,
          "soh_pct": 99.4, "remaining_kwh": 60.5, "op_time_hr": 412.5,
          "cum_chg_kwh": 2480.6, "cum_dischg_kwh": 2310.4,
          "quick_charge_count": 12, "normal_charge_count": 48,
          "isolation_kohm": 1000, "batt_heater_temp_c": 26.0, "obd_source": "ble",
          "obd_tpms": [{"pos": "FL", "psi": 36.0, "temp_c": 24}],
          "obd_hvac_indoor_c": 22.5, "obd_hvac_outdoor_c": 11.0,
        }
        sess.update(0.1, car_state=cs_stub, batt_data=batt_sample)
        batt_sample2 = dict(batt_sample, soc_pct=74.0, remaining_kwh=59.7, obd_tpms=[{"pos": "FL", "psi": 36.6, "temp_c": 27}])
        sess.update(0.1, car_state=cs_stub, batt_data=batt_sample2)
        ds_out = sess.to_dict(live=False)
        bo = ds_out["battery"]
        self.assertAlmostEqual(bo["soh_pct"], 99.4, places=1)
        self.assertAlmostEqual(bo["start_remaining_kwh"], 60.5, places=2)
        self.assertAlmostEqual(bo["end_remaining_kwh"], 59.7, places=2)
        self.assertAlmostEqual(bo["used_remaining_kwh"], 0.8, places=2)
        self.assertEqual(bo["quick_charge_count"], 12)
        self.assertEqual(bo["normal_charge_count"], 48)
        self.assertEqual(bo["cells_populated"], 93)
        self.assertEqual(bo["obd_source"], "ble")
        self.assertEqual(bo["tpms_start"][0]["psi"], 36.0)
        self.assertEqual(bo["tpms_end"][0]["psi"], 36.6)
        self.assertAlmostEqual(bo["hvac_indoor_c"], 22.5, places=1)
    finally:
      stop_srv.set()
      t.join(timeout=2.0)


if __name__ == "__main__":
  unittest.main()
