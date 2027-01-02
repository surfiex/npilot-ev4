from __future__ import annotations

import os
import struct
import tempfile
import time
import types
import unittest

from opendbc.car import structs
from opendbc.car.hyundai.carcontroller import CarController
from openpilot.selfdrive.controls.neokii.ev4_battery import (
  EV4_BMS_UDS_DIDS,
  EV4_BMS_UDS_FC_FRAME,
  EV4_BMS_UDS_RX_ADDR,
  EV4_BMS_UDS_TX_ADDR,
  Ev4BatteryDecoder,
  Ev4BmsIsoTpReassembler,
  build_bms_uds_read_frame,
  parse_hkmc_bms_uds_220101,
  parse_hkmc_bms_uds_220105,
  parse_hkmc_bms_uds_charge_counts,
  read_ev4_battery_snapshot,
  read_ev4_battery_with_fallback,
  read_ev4_bms_uds_refresh_req,
  request_ev4_bms_uds_refresh,
)


def _split_isotp_8b(payload: bytes) -> list[bytes]:
  """Split a UDS payload into classic 8-byte ISO-TP FF + CF frames."""
  n = len(payload)
  if n <= 7:
    return [bytes([n]) + payload + b"\x00" * (7 - n)]
  frames: list[bytes] = []
  ff_hdr = bytes([0x10 | ((n >> 8) & 0x0F), n & 0xFF])
  frames.append(ff_hdr + payload[:6])
  rem = payload[6:]
  seq = 1
  while rem:
    chunk = rem[:7]
    rem = rem[7:]
    pad = b"\x00" * (7 - len(chunk))
    frames.append(bytes([0x20 | (seq & 0x0F)]) + chunk + pad)
    seq = (seq + 1) & 0x0F
  return frames


def _build_220101_payload(
  *,
  shift: int = 0,
  bms_soc: float = 72.5,
  pack_v: float = 368.4,
  mod_temps: tuple[int, int, int, int] = (23, 24, 24, 22),
  ccc_ah: float = 1234.5,
  cdc_ah: float = 1198.2,
  cec_kwh: float = 2480.6,
  ced_kwh: float = 2310.4,
  op_sec: int = 1_485_000,  # 412.5 hours
) -> bytes:
  d = bytearray(56 + max(0, shift))
  sh = shift
  d[4 + sh] = int(round(bms_soc * 2.0))
  struct.pack_into(">H", d, 12 + sh, int(round(pack_v * 10.0)))
  for i, t in enumerate(mod_temps):
    struct.pack_into("<b", d, 16 + sh + i, t)
  struct.pack_into(">I", d, 30 + sh, int(round(ccc_ah * 10.0)))
  struct.pack_into(">I", d, 34 + sh, int(round(cdc_ah * 10.0)))
  struct.pack_into(">I", d, 38 + sh, int(round(cec_kwh * 10.0)))
  struct.pack_into(">I", d, 42 + sh, int(round(ced_kwh * 10.0)))
  struct.pack_into(">I", d, 46 + sh, int(op_sec))
  return b"\x62\x01\x01" + bytes(d)


def _build_220105_payload(
  *,
  shift: int = 0,
  soh_pct: float = 99.4,
  max_det_cell: int = 41,
  min_det_pct: float = 99.8,
  min_det_cell: int = 12,
  disp_soc: float = 75.0,
) -> bytes:
  d = bytearray(36 + max(0, shift))
  sh = shift
  struct.pack_into(">H", d, 25 + sh, int(round(soh_pct * 10.0)))
  d[27 + sh] = max_det_cell
  struct.pack_into(">H", d, 28 + sh, int(round(min_det_pct * 10.0)))
  d[30 + sh] = min_det_cell
  d[31 + sh] = int(round(disp_soc * 2.0))
  return b"\x62\x01\x05" + bytes(d)


def _build_220111_payload(*, normal_ac: int = 48, quick_dc: int = 12) -> bytes:
  d = bytearray(16)
  d[0:4] = b"\xff\xff\xff\xff"
  struct.pack_into(">H", d, 4, normal_ac)
  struct.pack_into(">H", d, 6, quick_dc)
  return b"\x62\x01\x11" + bytes(d)


class TestEv4BmsIsoTpAndParsers(unittest.TestCase):
  def test_build_read_frame(self):
    self.assertEqual(build_bms_uds_read_frame(0x0101), b"\x03\x22\x01\x01\x00\x00\x00\x00")
    self.assertEqual(build_bms_uds_read_frame(0x0105), b"\x03\x22\x01\x05\x00\x00\x00\x00")
    self.assertEqual(build_bms_uds_read_frame(0x0111), b"\x03\x22\x01\x11\x00\x00\x00\x00")

  def test_isotp_classic_multiframe_reassembly_and_fc(self):
    payload = _build_220101_payload()
    frames = _split_isotp_8b(payload)
    self.assertGreater(len(frames), 5)

    rx = Ev4BmsIsoTpReassembler()
    t = 10.0
    out = rx.feed(frames[0], t)
    self.assertIsNone(out)
    self.assertTrue(rx.needs_fc)
    rx.needs_fc = False

    assembled = None
    for idx, fr in enumerate(frames[1:], start=1):
      assembled = rx.feed(fr, t + idx * 0.025)
      if idx < len(frames) - 1:
        self.assertIsNone(assembled)
    self.assertEqual(assembled, payload)

  def test_isotp_canfd_extended_single_frame(self):
    payload = _build_220105_payload()
    self.assertLessEqual(len(payload), 60)
    canfd_sf = bytes([0x00, len(payload)]) + payload + b"\x00\x00"
    rx = Ev4BmsIsoTpReassembler()
    assembled = rx.feed(canfd_sf, 1.0)
    self.assertEqual(assembled, payload)
    self.assertFalse(rx.needs_fc)

  def test_isotp_sequence_error_resets_cleanly(self):
    payload = _build_220101_payload()
    frames = _split_isotp_8b(payload)
    rx = Ev4BmsIsoTpReassembler()
    rx.feed(frames[0], 1.0)
    # Skip CF #1 and send CF #2 directly -> should reset cleanly without crashing
    self.assertIsNone(rx.feed(frames[2], 1.02))
    self.assertIsNone(rx.feed(frames[3], 1.04))

  def test_parse_220101_standard_and_auto_shift(self):
    p0 = _build_220101_payload(shift=0, pack_v=368.4, bms_soc=72.5, cec_kwh=2480.6, ced_kwh=2310.4, op_sec=1_485_000)
    r0 = parse_hkmc_bms_uds_220101(p0, live_pack_v=368.2, live_bms_soc=72.5)
    self.assertEqual(r0["shift"], 0)
    self.assertAlmostEqual(r0["cum_chg_kwh"], 2480.6, places=1)
    self.assertAlmostEqual(r0["cum_dischg_kwh"], 2310.4, places=1)
    self.assertAlmostEqual(r0["cum_chg_ah"], 1234.5, places=1)
    self.assertAlmostEqual(r0["cum_dischg_ah"], 1198.2, places=1)
    self.assertEqual(r0["op_time_sec"], 1_485_000)
    self.assertAlmostEqual(r0["op_time_hr"], 412.5, places=1)
    self.assertEqual(r0["uds_module_temps_c"], [23, 24, 24, 22])

    # Auto-align +1 byte shifted E-GMP / ccNC variant using live Bus 0 Pack V & BMS SOC
    p1 = _build_220101_payload(shift=1, pack_v=368.4, bms_soc=72.5, cec_kwh=3100.2, ced_kwh=2950.8, op_sec=1_800_000)
    r1 = parse_hkmc_bms_uds_220101(p1, live_pack_v=368.4, live_bms_soc=72.5)
    self.assertEqual(r1["shift"], 1)
    self.assertAlmostEqual(r1["cum_chg_kwh"], 3100.2, places=1)
    self.assertAlmostEqual(r1["cum_dischg_kwh"], 2950.8, places=1)
    self.assertAlmostEqual(r1["op_time_hr"], 500.0, places=1)

  def test_parse_220105_soh_and_auto_shift(self):
    p0 = _build_220105_payload(shift=0, soh_pct=99.4, max_det_cell=41, min_det_pct=99.8, min_det_cell=12, disp_soc=75.0)
    r0 = parse_hkmc_bms_uds_220105(p0, live_disp_soc=75.0)
    self.assertEqual(r0["shift"], 0)
    self.assertAlmostEqual(r0["soh_pct"], 99.4, places=1)
    self.assertEqual(r0["soh_max_det_cell"], 41)
    self.assertEqual(r0["soh_min_det_cell"], 12)

    p1 = _build_220105_payload(shift=1, soh_pct=97.6, max_det_cell=77, disp_soc=75.0)
    r1 = parse_hkmc_bms_uds_220105(p1, live_disp_soc=75.0)
    self.assertEqual(r1["shift"], 1)
    self.assertAlmostEqual(r1["soh_pct"], 97.6, places=1)
    self.assertEqual(r1["soh_max_det_cell"], 77)

  def test_parse_charge_counts_220111(self):
    p = _build_220111_payload(normal_ac=48, quick_dc=12)
    r = parse_hkmc_bms_uds_charge_counts(0x0111, p)
    self.assertEqual(r["normal_charge_count"], 48)
    self.assertEqual(r["quick_charge_count"], 12)


class TestEv4BatteryDecoderUdsAndCache(unittest.TestCase):
  def test_decoder_full_uds_flow_cache_and_offroad_sync(self):
    with tempfile.TemporaryDirectory() as td:
      cache_path = os.path.join(td, "ev4_bms_uds_cache.json")
      dec = Ev4BatteryDecoder(uds_cache_path=cache_path)

      # Feed live passive Bus 0 frames first (Pack V, BMS SOC, Disp SOC)
      f235 = bytearray(16)
      f235[10] = int(72.5 * 2)
      struct.pack_into("<H", f235, 13, int(368.4 * 10))
      dec.feed_frame(0, 0x235, bytes(f235), now=1.0)

      f2fa = bytearray(16)
      struct.pack_into("<h", f2fa, 8, 120)
      struct.pack_into("<b", f2fa, 10, 22)
      struct.pack_into("<b", f2fa, 11, 24)
      f2fa[15] = int(75.0 * 2)
      dec.feed_frame(0, 0x2FA, bytes(f2fa), now=1.0)

      # Feed classic 8-byte ISO-TP multi-frame 0x0101, 0x0105, and 0x0111 via 0x7EC
      t = 2.0
      for payload in (_build_220101_payload(), _build_220105_payload(), _build_220111_payload(normal_ac=48, quick_dc=12)):
        frames = _split_isotp_8b(payload)
        self.assertFalse(dec.feed_frame(0, EV4_BMS_UDS_RX_ADDR, frames[0], now=t))
        self.assertTrue(dec.pop_pending_fc())
        self.assertFalse(dec.pop_pending_fc())
        for idx, fr in enumerate(frames[1:], start=1):
          res = dec.feed_frame(0, EV4_BMS_UDS_RX_ADDR, fr, now=t + idx * 0.025)
          if idx == len(frames) - 1:
            self.assertTrue(res)
          else:
            self.assertFalse(res)
        t += 1.0

      # Feed an NRC (7F 22 31) for an unsupported DID -> should not overwrite status
      nrc = b"\x03\x7f\x22\x31\x00\x00\x00\x00"
      self.assertFalse(dec.feed_uds_rx(nrc, now=t))
      self.assertEqual(dec._uds_last_rx_did, -1)
      self.assertEqual(dec.uds_status, "ok")

      d = dec.to_dict(now=t)
      self.assertAlmostEqual(d["soh_pct"], 99.4, places=1)
      self.assertAlmostEqual(d["op_time_hr"], 412.5, places=1)
      self.assertAlmostEqual(d["cum_chg_kwh"], 2480.6, places=1)
      self.assertAlmostEqual(d["cum_dischg_kwh"], 2310.4, places=1)
      self.assertEqual(d["quick_charge_count"], 12)
      self.assertEqual(d["normal_charge_count"], 48)
      self.assertEqual(d["uds_dids_seen"], ["0101", "0105", "0111"])

      # Verify reboot persistence from cache JSON
      dec2 = Ev4BatteryDecoder(uds_cache_path=cache_path)
      self.assertAlmostEqual(dec2.soh_pct, 99.4, places=1)
      self.assertAlmostEqual(dec2.op_time_hr, 412.5, places=1)
      self.assertEqual(dec2.quick_charge_count, 12)
      self.assertEqual(dec2.normal_charge_count, 48)
      self.assertEqual(dec2.uds_status, "ok")

      # Verify sync_from_dict carries UDS fields even when offroad (available=False)
      offroad_payload = dec2.to_dict()
      self.assertFalse(offroad_payload["available"])
      dec3 = Ev4BatteryDecoder(uds_cache_path=None)
      self.assertTrue(dec3.sync_from_dict(offroad_payload))
      self.assertAlmostEqual(dec3.soh_pct, 99.4, places=1)
      self.assertEqual(dec3.quick_charge_count, 12)

  def test_refresh_request_shm_roundtrip(self):
    with tempfile.TemporaryDirectory() as td:
      p = os.path.join(td, "ev4_bms_uds_req.json")
      self.assertEqual(read_ev4_bms_uds_refresh_req(p), 0.0)
      self.assertTrue(request_ev4_bms_uds_refresh(p))
      ts = read_ev4_bms_uds_refresh_req(p)
      self.assertGreater(ts, 0.0)

  def test_passive_snapshot_persists_soc_for_offroad_parked_fallback(self):
    with tempfile.TemporaryDirectory() as td:
      shm_path = os.path.join(td, "ev4_battery.json")
      snap_path = os.path.join(td, "ev4_battery_snapshot.json")
      uds_path = os.path.join(td, "ev4_bms_uds_cache.json")

      dec = Ev4BatteryDecoder(uds_cache_path=uds_path, snapshot_path=snap_path)
      f235 = bytearray(16)
      f235[10] = int(82.0 * 2)
      struct.pack_into("<H", f235, 13, int(379.8 * 10))
      dec.feed_frame(0, 0x235, bytes(f235), now=10.0)
      f2fa = bytearray(16)
      struct.pack_into("<h", f2fa, 8, -45)
      struct.pack_into("<b", f2fa, 10, 10)
      struct.pack_into("<b", f2fa, 11, 12)
      f2fa[15] = int(84.0 * 2)
      dec.feed_frame(0, 0x2FA, bytes(f2fa), now=10.0)
      f2b5 = bytearray(16)
      struct.pack_into("<H", f2b5, 8, 483)
      dec.feed_frame(0, 0x2B5, bytes(f2b5), now=10.0)
      dec.mark_uds_no_reply()

      self.assertTrue(dec.maybe_write_shm(now=10.5, min_interval=0.0, path=shm_path))
      self.assertTrue(os.path.isfile(snap_path))

      # Live SHM available -> returns live=True, cached=False
      live = read_ev4_battery_with_fallback(shm_path=shm_path, max_age_s=15.0, snapshot_path=snap_path, uds_cache_path=uds_path)
      self.assertIsNotNone(live)
      self.assertTrue(live["available"])
      self.assertTrue(live["live"])
      self.assertFalse(live["cached"])
      self.assertAlmostEqual(live["soc_pct"], 84.0, places=1)

      # Simulate parked ignition OFF (SHM removed) -> falls back to persisted snapshot
      os.unlink(shm_path)
      cached = read_ev4_battery_with_fallback(shm_path=shm_path, max_age_s=15.0, snapshot_path=snap_path, uds_cache_path=uds_path)
      self.assertIsNotNone(cached)
      self.assertTrue(cached["available"])
      self.assertFalse(cached["live"])
      self.assertTrue(cached["cached"])
      self.assertAlmostEqual(cached["soc_pct"], 84.0, places=1)
      self.assertEqual(cached["dte_km"], 483)
      self.assertAlmostEqual(cached["pack_v"], 379.8, places=1)
      self.assertIsNone(cached["power_kw"])
      self.assertEqual(cached["uds_status"], "no_reply")
      self.assertIsNotNone(read_ev4_battery_snapshot(path=snap_path, uds_cache_path=uds_path))

  def test_async_disk_writer_never_blocks_card_loop(self):
    import time
    from openpilot.selfdrive.controls.neokii.ev4_battery import _ASYNC_DISK_WRITER
    with tempfile.TemporaryDirectory() as td:
      shm_path = os.path.join(td, "ev4_battery.json")
      snap_path = os.path.join(td, "nested", "ev4_battery_snapshot.json")
      uds_path = os.path.join(td, "nested", "ev4_bms_uds_cache.json")
      dec = Ev4BatteryDecoder(uds_cache_path=uds_path, snapshot_path=snap_path, async_disk=True)
      f235 = bytearray(16)
      f235[10] = int(73.0 * 2)
      struct.pack_into("<H", f235, 13, int(370.0 * 10))
      dec.feed_frame(0, 0x235, bytes(f235), now=10.0)
      f2fa = bytearray(16)
      f2fa[15] = int(75.0 * 2)
      dec.feed_frame(0, 0x2FA, bytes(f2fa), now=10.0)
      t0 = time.monotonic()
      self.assertTrue(dec.maybe_write_shm(now=10.5, min_interval=0.0, path=shm_path))
      self.assertTrue(dec.save_uds_cache())
      elapsed_ms = (time.monotonic() - t0) * 1000.0
      self.assertLess(elapsed_ms, 50.0)
      self.assertTrue(_ASYNC_DISK_WRITER.flush(timeout_s=2.0))
      self.assertTrue(os.path.isfile(snap_path))
      self.assertTrue(os.path.isfile(uds_path))
      snap = read_ev4_battery_snapshot(path=snap_path, uds_cache_path=uds_path)
      self.assertIsNotNone(snap)
      self.assertAlmostEqual(snap["soc_pct"], 75.0, places=1)


class TestCarControllerParkedBmsUds(unittest.TestCase):
  def _make_controller(self):
    cc = object.__new__(CarController)
    cc.CAN = types.SimpleNamespace(ECAN=0, ACAN=1, CAM=2)
    cc.frame = 0
    cc.ev4_park_dtc_start_frame = None
    cc.ev4_bms_uds_enabled = True
    cc._ev4_bms_uds_done = False
    cc._ev4_bms_uds_idx = 0
    cc._ev4_bms_uds_bus_idx = 0
    cc._ev4_bms_uds_sent_frame = None
    cc._ev4_bms_uds_last_rx_mono = 0.0
    cc._ev4_bms_uds_got_any = False
    cc._ev4_bms_uds_req_wall = 0.0
    cc._ev4_bms_uds_park_frames = 0
    return cc

  def _make_cc_cs(self, *, park=True, standstill=True, enabled=False, lat_active=False, batt=None):
    CC = types.SimpleNamespace(enabled=enabled, latActive=lat_active)
    CS = types.SimpleNamespace(
      out=structs.CarState(
        gearShifter=structs.CarState.GearShifter.park if park else structs.CarState.GearShifter.drive,
        standstill=standstill,
      ),
      _ev4_batt=batt if batt is not None else Ev4BatteryDecoder(uds_cache_path=None),
    )
    return CC, CS

  def test_blocked_when_driving_or_engaged_or_dtc_clear_active(self):
    cc = self._make_controller()
    for kwargs in (
      {"park": False, "standstill": True},
      {"park": True, "standstill": False},
      {"park": True, "standstill": True, "enabled": True},
      {"park": True, "standstill": True, "lat_active": True},
    ):
      CC, CS = self._make_cc_cs(**kwargs)
      cc._ev4_bms_uds_park_frames = 200
      self.assertEqual(cc._ev4_park_bms_uds_msgs(CC, CS), [])

    # Also blocked while ClearDTC sequence is running
    cc.ev4_park_dtc_start_frame = 10
    CC, CS = self._make_cc_cs()
    cc._ev4_bms_uds_park_frames = 200
    self.assertEqual(cc._ev4_park_bms_uds_msgs(CC, CS), [])

  def test_parked_sweep_sends_read_answers_fc_and_completes(self):
    cc = self._make_controller()
    batt = Ev4BatteryDecoder(uds_cache_path=None)
    CC, CS = self._make_cc_cs(batt=batt)

    # First 149 parked frames wait for BMS wake
    for f in range(1, 150):
      cc.frame = f
      self.assertEqual(cc._ev4_park_bms_uds_msgs(CC, CS), [])

    # Frame 150 emits DID 0x0101 request on Bus 1 (ACAN) first
    cc.frame = 150
    msgs = cc._ev4_park_bms_uds_msgs(CC, CS)
    self.assertEqual(len(msgs), 1)
    self.assertEqual(msgs[0].address, EV4_BMS_UDS_TX_ADDR)
    self.assertEqual(msgs[0].src, 1)
    self.assertEqual(msgs[0].dat, build_bms_uds_read_frame(EV4_BMS_UDS_DIDS[0]))

    # BMS answers with First Frame on Bus 1 -> next tick immediately replies with Flow Control on Bus 1
    p0101 = _build_220101_payload()
    frames = _split_isotp_8b(p0101)
    batt.feed_uds_rx(frames[0], now=5.0, bus=1)
    cc.frame = 151
    fc_msgs = cc._ev4_park_bms_uds_msgs(CC, CS)
    self.assertEqual(len(fc_msgs), 1)
    self.assertEqual(fc_msgs[0].address, EV4_BMS_UDS_TX_ADDR)
    self.assertEqual(fc_msgs[0].src, 1)
    self.assertEqual(fc_msgs[0].dat, EV4_BMS_UDS_FC_FRAME)

    # Remaining CFs arrive on Bus 1 -> reply decoded -> after 3 frames advances to DID 0x0105 on Bus 1
    for idx, fr in enumerate(frames[1:], start=1):
      batt.feed_uds_rx(fr, now=5.0 + idx * 0.025, bus=1)
    self.assertEqual(batt.uds_bus, 1)
    self.assertTrue(batt.uds_bus1_tried)
    cc.frame = 154
    msgs2 = cc._ev4_park_bms_uds_msgs(CC, CS)
    self.assertEqual(len(msgs2), 1)
    self.assertEqual(msgs2[0].src, 1)
    self.assertEqual(msgs2[0].dat, build_bms_uds_read_frame(EV4_BMS_UDS_DIDS[1]))
    self.assertTrue(cc._ev4_bms_uds_got_any)

  def test_no_reply_probes_bus1_then_falls_back_to_bus0_and_marks_tried(self):
    cc = self._make_controller()
    batt = Ev4BatteryDecoder(uds_cache_path=None, snapshot_path=None)
    CC, CS = self._make_cc_cs(batt=batt)
    cc._ev4_bms_uds_park_frames = 149
    sent = []
    for f in range(150, 150 + len(EV4_BMS_UDS_DIDS) * 40 * 2 + 20):
      cc.frame = f
      msgs = cc._ev4_park_bms_uds_msgs(CC, CS)
      if msgs:
        sent.append((msgs[0].src, msgs[0].dat))
    self.assertEqual(len(sent), len(EV4_BMS_UDS_DIDS) * 2)
    self.assertEqual([b for b, _ in sent[:len(EV4_BMS_UDS_DIDS)]], [1] * len(EV4_BMS_UDS_DIDS))
    self.assertEqual([b for b, _ in sent[len(EV4_BMS_UDS_DIDS):]], [0] * len(EV4_BMS_UDS_DIDS))
    self.assertTrue(cc._ev4_bms_uds_done)
    self.assertEqual(batt.uds_status, "no_reply")
    self.assertTrue(batt.uds_bus1_tried)

  def test_skips_auto_boot_sweep_only_when_both_bus0_and_bus1_no_reply_cached(self):
    # Legacy cache (no_reply from Bus 0 only, uds_bus1_tried=False) MUST still run one Bus 1 probe
    cc_legacy = self._make_controller()
    batt_legacy = Ev4BatteryDecoder(uds_cache_path=None, snapshot_path=None)
    batt_legacy.uds_status = "no_reply"
    batt_legacy.uds_bus1_tried = False
    CC, CS = self._make_cc_cs(batt=batt_legacy)
    cc_legacy._ev4_bms_uds_park_frames = 149
    cc_legacy.frame = 150
    msgs = cc_legacy._ev4_park_bms_uds_msgs(CC, CS)
    self.assertEqual(len(msgs), 1)
    self.assertEqual(msgs[0].src, 1)

    # Once Bus 1 also tried with no_reply -> skips automatic boot sweep cleanly
    cc = self._make_controller()
    batt = Ev4BatteryDecoder(uds_cache_path=None, snapshot_path=None)
    batt.uds_status = "no_reply"
    batt.uds_bus1_tried = True
    CC, CS = self._make_cc_cs(batt=batt)
    cc._ev4_bms_uds_park_frames = 200
    cc.frame = 201
    self.assertEqual(cc._ev4_park_bms_uds_msgs(CC, CS), [])
    self.assertTrue(cc._ev4_bms_uds_done)

  def test_decode_0x215_13ch_precision_ntc_temperatures(self):
    # Real captured EV4 Bus 0 0x215 (b3=2, b4=1) from 2026-12-21 000000b6--46
    raw = bytes.fromhex("6a071b0201ba04c4046a047404b004a604ce04ba04e204d804ba04d804ce0400")
    dec = Ev4BatteryDecoder(uds_cache_path=None, snapshot_path=None)
    self.assertTrue(dec.feed_frame(0, 0x215, raw, now=1.0))
    self.assertEqual(len(dec.cell_temps_c), 13)
    self.assertAlmostEqual(dec.temp_min_c, 11.3, places=2)
    self.assertAlmostEqual(dec.temp_max_c, 12.5, places=2)
    d = dec.to_dict(now=1.0)
    self.assertAlmostEqual(d["temp_spread_c"], 1.2, places=2)
    self.assertEqual(d["cell_sample_count"], 52)
    dec2 = Ev4BatteryDecoder(uds_cache_path=None, snapshot_path=None)
    self.assertTrue(dec2.sync_from_dict(d))
    self.assertEqual(dec2.cell_temps_c, dec.cell_temps_c)

  def test_speed_controller_lead_floor_never_drops_below_30kph(self):
    from openpilot.selfdrive.controls.neokii.speed_controller import SpeedController
    sc = object.__new__(SpeedController)
    sc.long_control = True
    sc.speed_conv_to_clu = 3.6
    sc.min_set_speed_stock = 30
    sc.min_set_speed_clu = 8
    sc.max_speed_clu = 60.0
    sc.limited_lead = False
    sc.get_lead = lambda _sm: types.SimpleNamespace(dRel=8.0, vRel=-3.0)
    lead_spd = sc._get_long_lead_speed(4.6, {})
    self.assertGreaterEqual(lead_spd, 30.0)
    # Upward recovery uses kp=0.03 instead of sluggish 0.01
    sc.max_speed_clu = 30.0
    sc._update_max_speed(80.0, False)
    self.assertAlmostEqual(sc.max_speed_clu, 31.5, places=2)


class TestTurzxHudAndWebBatteryUds(unittest.TestCase):
  def test_turzx_page5_and_page6_render_with_uds(self):
    try:
      from openpilot.selfdrive.controls.neokii.turzx_hud import HudTelemetryState, TurzxHudRenderer
    except Exception as exc:
      self.skipTest(f"Pillow/HUD unavailable in this env: {exc}")

    r = TurzxHudRenderer()
    st = HudTelemetryState()
    st.onroad = True
    st.batt_soc_pct = 78.5
    st.batt_bms_soc_pct = 76.0
    st.batt_dte_km = 412
    st.batt_pack_v = 368.4
    st.batt_current_a = 42.6
    st.batt_power_kw = 15.7
    st.batt_motor_rpm = 3820
    st.batt_peak_motor_rpm = 7240
    st.batt_temp_min_c = 22.0
    st.batt_temp_max_c = 25.0
    st.batt_temp_c = 23.5
    st.batt_module_temps_c = [22, 24, 25, 23]
    st.batt_cell_max_mv = 3968
    st.batt_cell_min_mv = 3956
    st.batt_cell_diff_mv = 12
    st.batt_cells_mv = [3956 + (i % 13) for i in range(93)]
    st.batt_est_eff_km_per_kwh = 6.45
    st.batt_soh_pct = 99.4
    st.batt_soh_max_det_cell = 41
    st.batt_soh_min_det_cell = 12
    st.batt_op_time_hr = 412.5
    st.batt_cum_chg_kwh = 2480.6
    st.batt_cum_dischg_kwh = 2310.4
    st.batt_quick_charge_count = 12
    st.batt_normal_charge_count = 48
    st.batt_uds_status = "ok"
    st.aux_12v = 14.32
    for v in (4.2, 8.5, 18.2, 24.0, 15.7, -12.4, -22.1, -6.0, 9.8, 15.7):
      st.trace_batt_kw.append(v)

    for theme in ("dark", "light"):
      for page in (5, 6):
        im = r.render(st, {"theme": theme, "page": page, "compact_top": False}, {})
        self.assertEqual(im.size, (1920, 462))

    # Pending UDS fallback state must also render cleanly
    st.batt_soh_pct = None
    st.batt_op_time_hr = None
    st.batt_cum_chg_kwh = None
    st.batt_cum_dischg_kwh = None
    st.batt_quick_charge_count = None
    st.batt_normal_charge_count = None
    st.batt_uds_status = "pending"
    im_pending = r.render(st, {"theme": "dark", "page": 5, "compact_top": False}, {})
    self.assertEqual(im_pending.size, (1920, 462))

  def test_ntune_web_contains_uds_endpoint_and_ui_card(self):
    neokii_dir = os.path.join(
      os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
      "neokii",
    )
    web_path = os.path.join(neokii_dir, "ntune_web.py")
    app_js_path = os.path.join(neokii_dir, "web_static", "js", "app.js")
    with open(web_path, "r", encoding="utf-8") as f:
      src = f.read()
    with open(app_js_path, "r", encoding="utf-8") as f:
      js_src = f.read()
    self.assertIn("/api/battery/uds_refresh", src)
    self.assertIn("/api/battery/uds_refresh", js_src)
    self.assertIn("EV4 93S 고전압 배터리 (BMS)", js_src)
    self.assertIn("건강도 (SOH)", js_src)
    self.assertIn("충전 횟수 (급속 · 완속)", js_src)
    self.assertIn("실시간 전비 · 누적 전력량", js_src)
    self.assertIn("실시간 충전 · 실내 조도", js_src)


if __name__ == "__main__":
  unittest.main()
