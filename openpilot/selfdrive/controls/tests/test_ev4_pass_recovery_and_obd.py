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
from urllib.error import HTTPError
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
  HARNESS_OBD_BUS,
  HARNESS_OBD_FC_FRAME,
  Ev4ObdController,
  Ev4ObdSessionLogger,
  HarnessObdClient,
  HarnessObdLease,
  build_uds_read_frame,
  inspect_obd_log,
  list_obd_logs,
  run_ecu_discovery_scan,
  validate_uds_read_request,
)


def _format_isotp_can_frames(payload: bytes) -> list[bytes]:
  """Split a full `62 <hi> <lo> ...` payload into classic 8-byte ISO-TP CAN frames (SF or FF+CF)."""
  n = len(payload)
  if n <= 7:
    fr = bytes((n,)) + payload
    return [fr + b"\xAA" * (8 - len(fr))]
  ff = bytes((0x10 | ((n >> 8) & 0x0F), n & 0xFF)) + payload[:6]
  frames = [ff]
  pos = 6
  seq = 1
  while pos < n:
    chunk = payload[pos:pos + 7]
    cf = bytes((0x20 | (seq & 0x0F),)) + chunk
    if len(cf) < 8:
      cf += b"\xAA" * (8 - len(cf))
    frames.append(cf)
    pos += 7
    seq = (seq + 1) & 0x0F
  return frames


class _MockHarnessCanIo:
  """In-memory mock CAN I/O adapter simulating pandad offroad ELM327 + ISO-TP ECU responses."""

  def __init__(self, responses: dict[tuple[int, int], bytes], *, is_onroad: bool = False, voltage_v: float = 12.6, ignition_line: bool = False):
    self.responses = dict(responses)
    self.is_onroad = is_onroad
    self.harness_connected = True
    self.car_voltage_v = voltage_v
    self.ignition_line = ignition_line
    self.safety_elm327 = True
    self.sent: list[tuple[int, bytes, int]] = []
    self._rx_queue: list[tuple[int, bytes, int]] = []
    self._pending_cf: tuple[int, list[bytes]] | None = None
    self.onroad_after_send: int | None = None
    self._send_count = 0

  def read_state(self):
    return {
      "is_onroad": self.is_onroad,
      "harness_connected": self.harness_connected,
      "car_voltage_v": self.car_voltage_v,
      "ignition_line": self.ignition_line,
      "safety_elm327": self.safety_elm327,
    }

  def drain_can_rx(self):
    self._rx_queue.clear()
    self._pending_cf = None

  def recv_can_frames(self, timeout_s: float = 0.05):
    out = list(self._rx_queue)
    self._rx_queue.clear()
    return out

  def send_can_frame(self, addr: int, dat: bytes, bus: int):
    self.sent.append((addr, dat, bus))
    self._send_count += 1
    if self.onroad_after_send is not None and self._send_count >= self.onroad_after_send:
      self.is_onroad = True
    # Flow control frame -> release remaining consecutive frames
    if dat[0] == 0x30 and self._pending_cf is not None and self._pending_cf[0] == addr:
      rx_addr = addr + 8
      _, cfs = self._pending_cf
      self._pending_cf = None
      for cf in cfs:
        self._rx_queue.append((rx_addr, cf, bus))
      return
    # UDS 0x22 ReadDataByIdentifier single frame
    if len(dat) == 8 and dat[0] == 0x03 and dat[1] == 0x22:
      did = (dat[2] << 8) | dat[3]
      rx_addr = addr + 8
      payload = self.responses.get((addr, did))
      if payload is None:
        return
      # Raw negative response override (e.g. b"\x7F\x22\x31")
      iso = _format_isotp_can_frames(payload)
      self._rx_queue.append((rx_addr, iso[0], bus))
      if len(iso) > 1:
        self._pending_cf = (addr, iso[1:])

  def close(self):
    pass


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
    self.assertIn("params_cache.enqueue_network_metered(msg.deviceState.networkMetered)", src)
    self.assertIn('if self._params.get("NetworkMetered") != desired_metered:', src)
    self.assertIn('self._params.put_bool("NetworkMetered", desired_metered, block=True)', src)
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
        self.assertTrue(dec.ingest_uds_reply(0x7E4, did, _sample_cells(did), source="harness", save=False))
      self.assertEqual(dec.cells_mv[0], 3951)  # Bus 0 1mV preserved!
      self.assertEqual(sum(1 for v in dec.cells_mv if v > 0), EV4_CELL_COUNT)
      dec._apply_uds_dict({"uds_status": "no_reply"})
      self.assertEqual(dec.uds_status, "ok")

  def test_harness_readonly_guard_and_isotp_multiframe(self):
    responses = {
      (0x7E4, 0x0105): _sample_220105(),
      (0x7E4, 0x0199): b"\x7F\x22\x31",  # Negative Response -> instant fast-skip
      (0x7E5, 0x0100): b"\x62\x01\x00\xAA\xBB",  # Single-frame reply
    }
    with tempfile.TemporaryDirectory() as td:
      lease_p = os.path.join(td, "obd_lease")
      io = _MockHarnessCanIo(responses)
      client = HarnessObdClient(io, lease_path=lease_p)
      client.open()
      try:
        # Strict read-only guard: reject non-0x22 services & out-of-range ECUs unconditionally
        for bad_svc in (0x2E, 0x14, 0x11, 0x27, 0x31):
          with self.assertRaises(ValueError):
            validate_uds_read_request(0x7E4, bad_svc, 0x0105)
          with self.assertRaises(ValueError):
            client.read_did(0x7E4, 0x0105, service=bad_svc)
        for bad_ecu in (0x6FF, 0x7F8, 0x100):
          with self.assertRaises(ValueError):
            client.read_did(bad_ecu, 0x0101)
        self.assertEqual(len(build_uds_read_frame(0x0105)), 8)
        self.assertEqual(build_uds_read_frame(0x0105), b"\x03\x22\x01\x05\x00\x00\x00\x00")

        # Multi-frame ISO-TP triggers Flow Control on Bus 1 and reassembles cleanly
        raw = client.read_did(0x7E4, 0x0105)
        self.assertEqual(raw, _sample_220105())
        fc_sent = [fr for fr in io.sent if fr[0] == 0x7E4 and fr[1] == HARNESS_OBD_FC_FRAME and fr[2] == HARNESS_OBD_BUS]
        self.assertEqual(len(fc_sent), 1)

        # Single-frame positive reply
        self.assertEqual(client.read_did(0x7E5, 0x0100), b"\x62\x01\x00\xAA\xBB")

        # Negative response (0x7F) returns empty immediately without waiting full timeout
        t0 = os.times().elapsed
        self.assertEqual(client.read_did(0x7E4, 0x0199, wait_s=2.0), b"")
        self.assertLess(os.times().elapsed - t0, 0.8)
      finally:
        client.close()
      self.assertFalse(os.path.exists(lease_p))

  def test_harness_lease_lifecycle_and_onroad_guard(self):
    with tempfile.TemporaryDirectory() as td:
      lease_p = os.path.join(td, "obd_lease")
      io_onroad = _MockHarnessCanIo({}, is_onroad=True)
      c_on = HarnessObdClient(io_onroad, lease_path=lease_p)
      with self.assertRaises(RuntimeError):
        c_on.open()
      self.assertFalse(os.path.exists(lease_p))

      # If vehicle enters onroad mid-read, abort immediately and release lease
      io_switch = _MockHarnessCanIo({(0x7E4, 0x0105): _sample_220105()})
      io_switch.onroad_after_send = 1
      c_sw = HarnessObdClient(io_switch, lease_path=lease_p)
      c_sw.open()
      self.assertTrue(os.path.exists(lease_p))
      self.assertTrue(HarnessObdLease(path=lease_p).is_active())
      try:
        with self.assertRaises(RuntimeError):
          c_sw.read_did(0x7E4, 0x0105)
      finally:
        c_sw.close()
      self.assertFalse(os.path.exists(lease_p))

      # Controller refuses manual poll / ECU scan while onroad
      conf_p = os.path.join(td, "ntune.json")
      uds_p = os.path.join(td, "ev4_bms_uds_cache.json")
      ctrl = Ev4ObdController(conf_path=conf_p, uds_cache_path=uds_p, lease_path=lease_p)
      ctrl._update_vehicle_state({"is_onroad": True, "harness_connected": True, "car_voltage_v": 14.3, "ignition_line": True})
      self.assertFalse(ctrl.request_manual_poll()["ok"])
      self.assertFalse(ctrl.request_ecu_dump()["running"])

  def test_harness_end_to_end_poll_discovery_web_api_and_icons(self):
    responses = {
      (0x7E4, 0x0101): _sample_220101(),
      (0x7E4, 0x0105): _sample_220105(),
      (0x7E4, 0x0111): _sample_220111(),
      (0x7E4, 0x0102): _sample_cells(0x0102),
      (0x7E4, 0x0103): _sample_cells(0x0103),
      (0x7E4, 0x0104): _sample_cells(0x0104),
      (0x7E4, 0x0135): _sample_det(0x0135),
      (0x7A0, 0xC00B): _sample_tpms(),
      (0x7B3, 0x0100): _sample_hvac(),
    }

    with tempfile.TemporaryDirectory() as td:
      conf_p = os.path.join(td, "ntune.json")
      uds_p = os.path.join(td, "ev4_bms_uds_cache.json")
      lease_p = os.path.join(td, "obd_lease")
      io = _MockHarnessCanIo(responses, is_onroad=False, voltage_v=12.6, ignition_line=False)
      ctrl = Ev4ObdController(
        conf_path=conf_p,
        uds_cache_path=uds_p,
        lease_path=lease_p,
        can_io_factory=lambda: io,
      )
      client = HarnessObdClient(io, lease_path=lease_p)
      client.open()
      try:
        got = ctrl.poll_once(client, "harness", include_med=True, include_slow=True)
      finally:
        client.close()
      ctrl._update_vehicle_state(io.read_state())
      ctrl._logger.close()

      self.assertGreaterEqual(got, 9)
      self.assertFalse(os.path.exists(lease_p))
      st = ctrl.get_status()
      self.assertTrue(st["comma_power_detected"])
      self.assertAlmostEqual(st["car_voltage_v"], 12.6, places=1)
      self.assertAlmostEqual(st["soh_pct"], 99.4, places=1)
      self.assertAlmostEqual(st["remaining_kwh"], 60.50, places=2)
      self.assertEqual(st["cells_populated"], EV4_CELL_COUNT)
      self.assertEqual(len(st["tpms"]), 4)
      self.assertAlmostEqual(st["hvac_indoor_c"], 22.5, places=1)
      self.assertTrue(os.path.isfile(uds_p))

      # Verify stock AGNOS manifest is used and carrot-bt1/agnos-bt.json remnants are removed
      repo_root = Path(__file__).resolve().parents[4]
      lsh = (repo_root / "launch_chffrplus.sh").read_text(encoding="utf-8")
      self.assertNotIn("-carrot-bt1", lsh)
      self.assertFalse((repo_root / "openpilot/system/hardware/comma/agnos-bt.json").exists())
      stock_manifest = json.loads((repo_root / "openpilot/system/hardware/comma/agnos.json").read_text(encoding="utf-8"))
      self.assertIn("commadist.azureedge.net", stock_manifest[-1]["url"])

      # Verify comma power PNG icons exist with valid 56x40 RGBA dimensions
      from PIL import Image
      icons_dir = repo_root / "openpilot/selfdrive/assets/icons_mici"
      for fn in ("comma_power_green.png", "comma_power.png", "comma_power_orange.png"):
        p = icons_dir / fn
        self.assertTrue(p.is_file(), f"missing icon: {p}")
        with Image.open(p) as im:
          self.assertEqual(im.size, (56, 40))
          self.assertEqual(im.mode, "RGBA")

      # Verify TURZX HUD Page 5 & Page 6 render cleanly with harness OBD 93-cell + remaining_kwh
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

      # Verify NTuneWebServer harness OBD APIs + removed Bluetooth endpoints return 404
      from openpilot.selfdrive.controls.neokii.ntune_web import create_server
      srv = create_server("127.0.0.1", 0, conf_path=conf_p, start_collector=False)
      srv.obd_controller._can_io_factory = lambda: io
      srv.obd_controller.lease_path = lease_p
      w_thr = threading.Thread(target=srv.serve_forever, daemon=True)
      w_thr.start()
      try:
        base = f"http://127.0.0.1:{srv.bind_port}"
        with urlopen(f"{base}/api/obd/status", timeout=3.0) as r:
          js = json.loads(r.read().decode("utf-8"))
        self.assertTrue(js["ok"])
        self.assertEqual(js["active_transport"], "harness")
        self.assertNotIn("kernel_bt_ok", js)

        # Removed Bluetooth/ingest endpoints must return 404
        for dead_ep in ("/api/obd/radio", "/api/obd/pair", "/api/obd/scan", "/api/battery/obd_ingest", "/api/obd/reconnect"):
          req_dead = Request(f"{base}{dead_ep}", data=b"{}", headers={"Content-Type": "application/json"}, method="POST")
          with self.assertRaises(HTTPError) as ctx:
            urlopen(req_dead, timeout=3.0)
          self.assertEqual(ctx.exception.code, 404, f"{dead_ep} should return 404")

        req_cfg = Request(
          f"{base}/api/obd/config",
          data=json.dumps({"enabled": True, "post_drive_scan": True, "charging_poll_enabled": True, "poll_interval_s": 20.0, "min_voltage_v": 12.2}).encode("utf-8"),
          headers={"Content-Type": "application/json"},
          method="POST",
        )
        with urlopen(req_cfg, timeout=3.0) as r:
          cfg_res = json.loads(r.read().decode("utf-8"))
        self.assertTrue(cfg_res["ok"])
        self.assertEqual(cfg_res["config"]["poll_interval_s"], 20.0)
        self.assertEqual(cfg_res["config"]["min_voltage_v"], 12.2)

        req_poll = Request(f"{base}/api/obd/poll", data=b"{}", headers={"Content-Type": "application/json"}, method="POST")
        with urlopen(req_poll, timeout=3.0) as r:
          poll_res = json.loads(r.read().decode("utf-8"))
        self.assertTrue(poll_res["ok"])

        # Verify modularized Web UI HTML + JS contains harness OBD markers & NO stale BT endpoints
        with urlopen(f"{base}/", timeout=3.0) as r:
          html = r.read().decode("utf-8")
        self.assertIn("/static/js/app.js", html)
        with urlopen(f"{base}/static/js/app.js", timeout=3.0) as r:
          app_js = r.read().decode("utf-8")
        with urlopen(f"{base}/static/js/ui.js", timeout=3.0) as r:
          ui_js = r.read().decode("utf-8")
        bundle = html + "\n" + app_js + "\n" + ui_js
        for marker in (
          "const NAV_TABS",
          "function renderSystemObd(",
          "function renderSystemBackup(",
          "function renderDriveBattery(",
          "/api/obd/poll",
          "/api/obd/status",
          "/api/battery/uds_refresh",
          "EV4 OBD 진단",
        ):
          self.assertIn(marker, bundle)
        for dead_marker in ("/api/obd/radio", "/api/obd/pair", "/api/obd/scan", "obd-ble-mac", "obd-tcp-host"):
          self.assertNotIn(dead_marker, bundle)
        import re
        self.assertEqual(re.findall(r"(?<![A-Za-z0-9_])toast\s*\(", bundle), [])
        self.assertEqual(re.findall(r"api\([^\n]*\{\s*method\s*:", bundle), [])

        # Verify OBD session logger & ECU dump APIs end-to-end
        with urlopen(f"{base}/api/obd/logs", timeout=3.0) as r:
          logs_js = json.loads(r.read().decode("utf-8"))
        self.assertTrue(logs_js["ok"])
        self.assertGreaterEqual(len(logs_js["sessions"]), 1)
        active_sess = logs_js["sessions"][0]["name"]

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
        self.assertEqual(gz_bytes[:2], b"\x1f\x8b")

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

      # Verify read-only EV4 Full ECU Discovery Scanner over HarnessObdClient
      iccu_part = b"\x62\xF1\x87" + b"36400-1X000-EV4"
      responses[(0x7E5, 0xF187)] = iccu_part
      responses[(0x7E5, 0x0100)] = b"\x62\x01\x00\x11\x22\x33\x44"
      io2 = _MockHarnessCanIo(responses)
      client2 = HarnessObdClient(io2, lease_path=lease_p)
      client2.open()
      try:
        scan_res = run_ecu_discovery_scan(
          client2,
          log_dir=ctrl.log_dir,
          source="harness",
          device="comma_power_v3",
        )
      finally:
        client2.close()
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

      # Verify DriveSessionAccumulator records OBD SOH, remaining kWh, TPMS, HVAC & charge counts cleanly
      from openpilot.selfdrive.controls.neokii.drive_summary import DriveSessionAccumulator
      sess = DriveSessionAccumulator(car="KIA_EV4", git_commit="test", ntune_snapshot={})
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
        "isolation_kohm": 1000, "batt_heater_temp_c": 26.0, "obd_source": "harness",
        "obd_tpms": [{"pos": "FL", "psi": 36.0, "temp_c": 24}],
        "obd_hvac_indoor_c": 22.5, "obd_hvac_outdoor_c": 11.0,
      }
      sess.feed(0.1, car_state=cs_stub, batt_data=batt_sample)
      batt_sample2 = dict(batt_sample, soc_pct=74.0, remaining_kwh=59.7, obd_tpms=[{"pos": "FL", "psi": 36.6, "temp_c": 27}])
      sess.feed(0.1, car_state=cs_stub, batt_data=batt_sample2)
      ds_out = sess.to_dict(live=False)
      bo = ds_out["battery"]
      self.assertAlmostEqual(bo["soh_pct"], 99.4, places=1)
      self.assertAlmostEqual(bo["start_remaining_kwh"], 60.5, places=2)
      self.assertAlmostEqual(bo["end_remaining_kwh"], 59.7, places=2)
      self.assertAlmostEqual(bo["used_remaining_kwh"], 0.8, places=2)
      self.assertEqual(bo["quick_charge_count"], 12)
      self.assertEqual(bo["normal_charge_count"], 48)
      self.assertEqual(bo["cells_populated"], 93)
      self.assertEqual(bo["obd_source"], "harness")
      self.assertEqual(bo["tpms_start"][0]["psi"], 36.0)
      self.assertEqual(bo["tpms_end"][0]["psi"], 36.6)
      self.assertAlmostEqual(bo["hvac_indoor_c"], 22.5, places=1)

  def test_post_drive_retry_and_diag_log_on_no_reply(self):
    with tempfile.TemporaryDirectory() as td:
      uds_p = os.path.join(td, "uds.json")
      conf_p = os.path.join(td, "obd.json")
      lease_p = os.path.join(td, "lease")
      log_d = os.path.join(td, "obd_logs")
      io_empty = _MockHarnessCanIo({}, is_onroad=False, voltage_v=12.8)
      ctrl = Ev4ObdController(
        conf_path=conf_p,
        uds_cache_path=uds_p,
        log_dir=log_d,
        can_io_factory=lambda: io_empty,
        lease_path=lease_p,
      )
      from unittest.mock import patch
      with patch("openpilot.selfdrive.controls.neokii.ev4_obd.time.sleep"):
        ok = ctrl._run_post_drive_snapshot(io_empty)
      self.assertFalse(ok)
      self.assertIn("응답 없음", ctrl.get_status()["last_error"])
      diag_file = os.path.join(log_d, "ev4_obd_diag.jsonl")
      self.assertTrue(os.path.isfile(diag_file))
      with open(diag_file, "r", encoding="utf-8") as fp:
        rows = [json.loads(ln) for ln in fp if ln.strip()]
      self.assertEqual(len(rows), 2)
      self.assertEqual(rows[0]["status"], "no_reply")
      self.assertEqual(rows[0]["attempt"], 1)
      self.assertEqual(rows[1]["attempt"], 2)

  def test_safety_model_elm327_enum_and_disconnected_scan_trace(self):
    from openpilot.selfdrive.controls.neokii.ev4_obd import _safety_model_is_elm327
    # Crucial regression: SafetyModel.noOutput == 19 MUST be False, SafetyModel.elm327 == 3 MUST be True!
    self.assertTrue(_safety_model_is_elm327(NS(raw=3)))
    self.assertTrue(_safety_model_is_elm327("elm327"))
    self.assertFalse(_safety_model_is_elm327(NS(raw=19)))
    self.assertFalse(_safety_model_is_elm327("noOutput"))

    with tempfile.TemporaryDirectory() as td:
      ctrl = Ev4ObdController(
        conf_path=os.path.join(td, "obd.json"),
        uds_cache_path=os.path.join(td, "uds.json"),
        log_dir=os.path.join(td, "obd_logs"),
        can_io_factory=lambda: _MockHarnessCanIo({}, is_onroad=False, voltage_v=4.8),
        lease_path=os.path.join(td, "lease"),
      )
      ctrl._update_vehicle_state({"is_onroad": False, "harness_connected": False, "car_voltage_v": 4.8, "ignition_line": False, "safety_model": "noOutput", "safety_elm327": False})
      st_scan = ctrl.request_ecu_dump()
      self.assertFalse(st_scan["running"])
      self.assertIn("하네스 미연결", st_scan["error"])
      self.assertTrue(any("미연결" in t["msg"] for t in st_scan["trace"]))
      p_res = ctrl.request_manual_poll()
      self.assertFalse(p_res["ok"])
      self.assertIn("하네스 미연결", p_res["error"])

      # Connected mock: verify per-DID progress & live trace entries during scan
      resp = {(0x7E4, 0x0101): b"\x62\x01\x01" + b"\x00" * 16}
      io_ok = _MockHarnessCanIo(resp, is_onroad=False, voltage_v=12.7)
      cli = HarnessObdClient(io_ok, lease_path=os.path.join(td, "lease2"))
      traces = []
      progs = []
      cli.open(on_trace=lambda m, l: traces.append((l, m)))
      try:
        run_ecu_discovery_scan(
          cli,
          log_dir=os.path.join(td, "obd_logs"),
          profiles=({"ecu": 0x7E4, "name": "BMS", "dids": (0x0101,)},),
          on_progress=lambda p: progs.append(dict(p)),
          on_trace=lambda m, l: traces.append((l, m)),
        )
      finally:
        cli.close()
      self.assertTrue(any(p.get("current_did") == "0x0101" for p in progs))
      self.assertTrue(any("ELM327(OBD_CAN2) 전환 완료" in m for _, m in traces))
      self.assertTrue(any("DID 0x0101" in m for _, m in traces))

  def test_park_onroad_temporary_offroad_obd_poll_and_scan(self):
    from unittest.mock import patch

    class _ParkPauseMockCanIo(_MockHarnessCanIo):
      def __init__(self, responses, park_lease_path, *, park_ready=True, drop_park_after=None):
        super().__init__(responses, is_onroad=True, voltage_v=14.4)
        self._park_lease_path = park_lease_path
        self._park_ready = park_ready
        self._drop_park_after = drop_park_after
        self._reads = 0
        self.saw_park_lease_active = False

      def read_state(self):
        self._reads += 1
        pause_active = HarnessObdLease(path=self._park_lease_path).is_active()
        if pause_active:
          self.saw_park_lease_active = True
        if self._drop_park_after is not None and self._reads >= self._drop_park_after:
          self._park_ready = False
        if pause_active and self._park_ready and self._reads >= 2:
          self.is_onroad = False
        elif not pause_active:
          self.is_onroad = True
        return {
          "is_onroad": self.is_onroad,
          "harness_connected": True,
          "car_voltage_v": self.car_voltage_v,
          "ignition_line": True,
          "safety_elm327": (not self.is_onroad),
          "safety_model": "elm327" if not self.is_onroad else "hyundaiCanfd",
          "safety_param": 0,
          "power_save": False,
          "gear_park": self._park_ready,
          "standstill": self._park_ready,
          "engaged": not self._park_ready,
          "park_diag_ready": self.is_onroad and self._park_ready,
        }

    with tempfile.TemporaryDirectory() as td:
      conf_p = os.path.join(td, "obd.json")
      uds_p = os.path.join(td, "uds.json")
      log_d = os.path.join(td, "obd_logs")
      lease_p = os.path.join(td, "obd_lease")
      park_lp = os.path.join(td, "park_pause_lease")
      resp = {(0x7E4, 0x0101): _sample_220101(), (0x7E4, 0x0105): _sample_220105()}

      # 1) Driving / non-Park rejected cleanly
      ctrl_blk = Ev4ObdController(conf_path=conf_p, uds_cache_path=uds_p, log_dir=log_d, lease_path=lease_p, park_pause_lease_path=park_lp)
      ctrl_blk._update_vehicle_state({"is_onroad": True, "harness_connected": True, "car_voltage_v": 14.4, "park_diag_ready": False})
      self.assertFalse(ctrl_blk.request_manual_poll()["ok"])
      self.assertFalse(ctrl_blk.request_ecu_dump()["running"])

      # 2) Park + IG-ON poll succeeds and releases both leases
      io_poll = _ParkPauseMockCanIo(resp, park_lp, park_ready=True)
      ctrl = Ev4ObdController(conf_path=conf_p, uds_cache_path=uds_p, log_dir=log_d, lease_path=lease_p, park_pause_lease_path=park_lp, can_io_factory=lambda: io_poll)
      ctrl._update_vehicle_state({"is_onroad": True, "harness_connected": True, "car_voltage_v": 14.4, "park_diag_ready": True})
      with patch.object(ctrl, "start"):
        self.assertTrue(ctrl.request_manual_poll()["park_pause"])
        ctrl._manual_poll_req_ev.clear()
      with patch("openpilot.selfdrive.controls.neokii.ev4_obd.time.sleep"):
        used_pause = ctrl._run_with_optional_park_pause(
          io_poll,
          lambda c: ctrl.poll_once(c, "harness", include_med=False, include_slow=False),
          mode_state="polling",
        )
      self.assertTrue(used_pause)
      self.assertTrue(io_poll.saw_park_lease_active)
      self.assertFalse(os.path.exists(lease_p))
      self.assertFalse(os.path.exists(park_lp))
      self.assertEqual(ctrl.get_status()["poll_ok_count"], 1)
      self.assertFalse(ctrl.get_status()["park_pause_active"])

      # 3) Mid-wait gear shift out of Park aborts cleanly and releases park_pause_lease
      io_abort = _ParkPauseMockCanIo(resp, park_lp, park_ready=True, drop_park_after=3)
      def _read_wait_only():
        io_abort._reads += 1
        if io_abort._reads >= 3:
          io_abort._park_ready = False
        return {
          "is_onroad": True,
          "harness_connected": True,
          "car_voltage_v": 14.4,
          "ignition_line": True,
          "safety_elm327": False,
          "safety_model": "hyundaiCanfd",
          "safety_param": 0,
          "power_save": False,
          "gear_park": io_abort._park_ready,
          "standstill": io_abort._park_ready,
          "engaged": False,
          "park_diag_ready": io_abort._park_ready,
        }
      io_abort.read_state = _read_wait_only
      with patch("openpilot.selfdrive.controls.neokii.ev4_obd.time.sleep"):
        with self.assertRaises(RuntimeError):
          ctrl._run_with_optional_park_pause(io_abort, lambda c: None, mode_state="polling")
      self.assertFalse(os.path.exists(park_lp))
      self.assertFalse(os.path.exists(lease_p))

  def test_is_gear_park_real_cereal_and_no_log_carstate_regression(self):
    from opendbc.car import structs
    from openpilot.cereal import messaging
    from openpilot.selfdrive.controls.neokii.ev4_obd import _is_gear_park

    m_park = messaging.new_message("carState")
    m_park.carState.gearShifter = structs.CarState.GearShifter.park
    self.assertTrue(_is_gear_park(m_park.carState.gearShifter))

    m_drive = messaging.new_message("carState")
    m_drive.carState.gearShifter = structs.CarState.GearShifter.drive
    self.assertFalse(_is_gear_park(m_drive.carState.gearShifter))
    self.assertTrue(_is_gear_park("park"))
    self.assertFalse(_is_gear_park(None))

    repo_root = Path(__file__).resolve().parents[4]
    for rel in (
      "openpilot/system/hardware/hardwared.py",
      "openpilot/selfdrive/controls/neokii/ev4_obd.py",
    ):
      src = (repo_root / rel).read_text(encoding="utf-8")
      self.assertNotIn("log.CarState", src, f"{rel} must not reference nonexistent log.CarState")

  def test_obd_nrc_0x78_waits_and_non_0x78_records_nrc(self):
    full_220101 = _sample_220101()
    iso_220101 = _format_isotp_can_frames(full_220101)

    class _NrcCanIo(_MockHarnessCanIo):
      def __init__(self, mode: str):
        super().__init__({}, is_onroad=False, voltage_v=12.6)
        self.mode = mode
        self._step = 0

      def send_can_frame(self, addr: int, dat: bytes, bus: int):
        self.sent.append((addr, dat, bus))
        if dat[0] == 0x30 and self._pending_cf is not None:
          rx_addr, cfs = self._pending_cf
          self._pending_cf = None
          for cf in cfs:
            self._rx_queue.append((rx_addr, cf, bus))
          return
        rx_addr = addr + 8
        if self.mode == "pending_then_ok":
          # First queue NRC 0x78 Response Pending, then multi-frame 62 01 01 response
          self._rx_queue.append((rx_addr, b"\x03\x7F\x22\x78\x00\x00\x00\x00", bus))
          self._step = 1
        elif self.mode == "denied_33":
          self._rx_queue.append((rx_addr, b"\x03\x7F\x22\x33\x00\x00\x00\x00", bus))

      def recv_can_frames(self, timeout_s: float = 0.05):
        if self.mode == "pending_then_ok" and self._step == 1 and not self._rx_queue:
          self._step = 2
          self._rx_queue.append((0x7EC, iso_220101[0], HARNESS_OBD_BUS))
          self._pending_cf = (0x7EC, iso_220101[1:])
        return super().recv_can_frames(timeout_s)

    with tempfile.TemporaryDirectory() as td:
      # 1) NRC 0x78 must NOT abort early and must return the subsequent full multi-frame reply
      cli_ok = HarnessObdClient(_NrcCanIo("pending_then_ok"), lease_path=os.path.join(td, "lease1"))
      cli_ok.open()
      try:
        res = cli_ok.read_did(0x7E4, 0x0101, wait_s=0.3)
        self.assertEqual(res, full_220101)
        self.assertIsNone(cli_ok.last_nrc)
        self.assertEqual(cli_ok.nrc_seen, {})
      finally:
        cli_ok.close()

      # 2) Non-0x78 NRC (0x33) fast-exits with b"" and records last_nrc + nrc_seen
      cli_nrc = HarnessObdClient(_NrcCanIo("denied_33"), lease_path=os.path.join(td, "lease2"))
      cli_nrc.open()
      try:
        res = cli_nrc.read_did(0x7E4, 0x0101, wait_s=1.0)
        self.assertEqual(res, b"")
        self.assertEqual(cli_nrc.last_nrc, 0x33)
        self.assertEqual(cli_nrc.nrc_seen, {"0x7E4:0x0101->0x33": 1})
      finally:
        cli_nrc.close()

  def test_open_sendcan_waits_for_reader_and_retries_after_eaddrinuse(self):
    from unittest.mock import patch
    from openpilot.selfdrive.controls.neokii.ev4_obd import CerealHarnessCanIo

    events: list[str] = []

    class _FakePubMaster:
      def __init__(self, services):
        assert services == ["sendcan"]
        self.checks = 0
        self.fail_once = False
        events.append("open_pm")

      def all_readers_updated(self, svc):
        assert svc == "sendcan"
        self.checks += 1
        events.append(f"check_{self.checks}")
        return self.checks >= 3

      def send(self, svc, msg):
        assert svc == "sendcan"
        if self.fail_once:
          self.fail_once = False
          events.append("send_fail_eaddrinuse")
          raise RuntimeError("Messaging failure : Address already in use")
        events.append("send_ok")

    created: list[_FakePubMaster] = []

    def _make_pm(services):
      pm = _FakePubMaster(services)
      if len(created) == 0:
        pm.fail_once = True
      created.append(pm)
      return pm

    io = object.__new__(CerealHarnessCanIo)
    io._log = None
    io._messaging = NS(PubMaster=_make_pm)
    io._can_list_to_can_capnp = lambda msgs, msgtype="sendcan", valid=True: b"FRAME"
    io._sendcan_pm = None
    io.read_state = lambda: {"is_onroad": False}

    with patch("openpilot.selfdrive.controls.neokii.ev4_obd.time.sleep"):
      ready = io.open_sendcan(wait_reader_s=0.5)
      self.assertTrue(ready)
      self.assertEqual(created[0].checks, 3)

      # send_can_frame triggers EADDRINUSE once -> closes, reopens, waits for reader, then sends
      io.send_can_frame(0x7E4, b"\x03\x22\x01\x01\x00\x00\x00\x00", HARNESS_OBD_BUS)

    self.assertEqual(len(created), 2)
    self.assertEqual(created[1].checks, 3)
    self.assertEqual(
      events,
      [
        "open_pm", "check_1", "check_2", "check_3",
        "send_fail_eaddrinuse",
        "open_pm", "check_1", "check_2", "check_3",
        "send_ok",
      ],
    )

  def test_park_pause_tolerates_carstate_teardown_and_aborts_on_valid_change(self):
    from unittest.mock import patch

    class _TeardownMockCanIo(_MockHarnessCanIo):
      def __init__(self, states):
        super().__init__({}, is_onroad=True, voltage_v=14.4)
        self._states = list(states)
        self._idx = 0

      def read_state(self):
        st = self._states[min(self._idx, len(self._states) - 1)]
        self._idx += 1
        return dict(st)

    with tempfile.TemporaryDirectory() as td:
      conf_p = os.path.join(td, "obd.json")
      uds_p = os.path.join(td, "uds.json")
      log_d = os.path.join(td, "obd_logs")
      lease_p = os.path.join(td, "obd_lease")
      park_lp = os.path.join(td, "park_pause_lease")
      ctrl = Ev4ObdController(conf_path=conf_p, uds_cache_path=uds_p, log_dir=log_d, lease_path=lease_p, park_pause_lease_path=park_lp)

      # 1) card stops (car_state_valid=False, park_diag_ready=False) right before is_onroad flips False -> MUST NOT abort!
      io_teardown = _TeardownMockCanIo([
        {"is_onroad": True, "harness_connected": True, "car_voltage_v": 14.4, "car_state_valid": True, "park_diag_ready": True, "safety_elm327": False},
        {"is_onroad": True, "harness_connected": True, "car_voltage_v": 14.4, "car_state_valid": False, "park_diag_ready": False, "safety_elm327": False},
        {"is_onroad": False, "harness_connected": True, "car_voltage_v": 14.4, "car_state_valid": False, "park_diag_ready": False, "safety_elm327": True},
        {"is_onroad": False, "harness_connected": True, "car_voltage_v": 14.4, "car_state_valid": False, "park_diag_ready": False, "safety_elm327": True},
      ])
      ran = []
      with patch("openpilot.selfdrive.controls.neokii.ev4_obd.time.sleep"):
        used = ctrl._run_with_optional_park_pause(io_teardown, lambda c: ran.append(True), mode_state="polling")
      self.assertTrue(used)
      self.assertEqual(ran, [True])

      # 2) Valid carState reporting NOT park_diag_ready MUST still abort immediately
      io_shift = _TeardownMockCanIo([
        {"is_onroad": True, "harness_connected": True, "car_voltage_v": 14.4, "car_state_valid": True, "park_diag_ready": True, "safety_elm327": False},
        {"is_onroad": True, "harness_connected": True, "car_voltage_v": 14.4, "car_state_valid": True, "park_diag_ready": False, "safety_elm327": False},
      ])
      with patch("openpilot.selfdrive.controls.neokii.ev4_obd.time.sleep"):
        with self.assertRaises(RuntimeError):
          ctrl._run_with_optional_park_pause(io_shift, lambda c: None, mode_state="polling")

  def test_hw_diag_summary_tracks_echo_reject_other_addrs_and_deltas(self):
    class _DiagCanIo(_MockHarnessCanIo):
      def __init__(self):
        super().__init__({}, is_onroad=False, voltage_v=12.6)
        self.tx_cnt = 10
        self.rx_cnt = 20
        self.err_cnt = 1
        self.blk_cnt = 2

      def read_state(self):
        return {
          "is_onroad": False,
          "harness_connected": True,
          "harness_status": "flipped",
          "car_voltage_v": 12.6,
          "ignition_line": False,
          "safety_elm327": True,
          "safety_model": "elm327",
          "safety_param": 0,
          "safety_tx_blocked": self.blk_cnt,
          "power_save": False,
          "can1_tx_cnt": self.tx_cnt,
          "can1_rx_cnt": self.rx_cnt,
          "can1_err_cnt": self.err_cnt,
          "can1_tx_lost_cnt": 0,
          "can1_tec": 3,
          "can1_rec": 0,
          "can1_last_err": "ackError",
          "can1_fd": True,
          "can1_brs": True,
        }

      def open_sendcan(self, wait_reader_s: float = 0.5) -> bool:
        return True

      def send_can_frame(self, addr: int, dat: bytes, bus: int):
        self.sent.append((addr, dat, bus))
        self.tx_cnt += 1
        self.rx_cnt += 3
        self.err_cnt += 1
        self.blk_cnt += 1
        # Simulate returned echo (129), rejected (193), other bus1 traffic (0x123), and valid reply (0x7EC)
        self._rx_queue.extend([
          (addr, dat, bus + 0x80),
          (addr, dat, bus + 0xC0),
          (0x123, b"\x01\x02\x03\x04\x05\x06\x07\x08", bus),
          (0x7EC, b"\x03\x7F\x22\x31\x00\x00\x00\x00", bus),
        ])

    with tempfile.TemporaryDirectory() as td:
      io = _DiagCanIo()
      cli = HarnessObdClient(io, lease_path=os.path.join(td, "lease"))
      traces: list[tuple[str, str]] = []
      cli.open(on_trace=lambda m, l: traces.append((l, m)))
      try:
        self.assertTrue(cli.sendcan_reader_ready)
        self.assertTrue(any("harness=flipped" in m and "sendcan=OK" in m for _, m in traces))
        res = cli.read_did(0x7E4, 0x0101, wait_s=0.3)
        self.assertEqual(res, b"")
        hw = cli.get_hw_diag_summary()
      finally:
        cli.close()

      self.assertEqual(hw["harness_status"], "flipped")
      self.assertTrue(hw["sendcan_reader_ready"])
      self.assertEqual(hw["tx_attempts"], 1)
      self.assertEqual(hw["tx_delta"], 1)
      self.assertEqual(hw["tx_echo_cnt"], 1)
      self.assertEqual(hw["tx_reject_cnt"], 1)
      self.assertEqual(hw["rx_delta"], 3)
      self.assertEqual(hw["err_delta"], 1)
      self.assertEqual(hw["blk_delta"], 1)
      self.assertEqual(hw["last_err"], "ackError")
      self.assertEqual(hw["tec"], 3)
      self.assertTrue(hw["can1_fd"])
      self.assertEqual(hw["bus1_other_addrs"], ["0x123"])
      self.assertEqual(hw["nrc_seen"], {"0x7E4:0x0101->0x31": 1})


if __name__ == "__main__":
  unittest.main()
