from __future__ import annotations

import json
import os
import tempfile
import unittest

from openpilot.selfdrive.controls.neokii.ev4_can_catalog import (
  CAN_CATEGORIES,
  Ev4CanLabController,
  classify_stream,
  crc16_hkg_raw,
  detect_hkg_crc16_xor,
  detect_rolling_counter,
)


def _make_crc_frame(addr: int, xor_const: int, length: int, counter: int, byte_vals: dict[int, int]) -> bytes:
  buf = bytearray(length)
  buf[2] = counter & 0xFF
  for idx, val in byte_vals.items():
    buf[idx] = val & 0xFF
  crc = (crc16_hkg_raw(addr, buf) ^ xor_const) & 0xFFFF
  buf[0] = crc & 0xFF
  buf[1] = (crc >> 8) & 0xFF
  return bytes(buf)


class TestEv4CanCatalogAndDiff(unittest.TestCase):
  def test_detect_hkg_crc16_xor_spas2_and_reject_static(self) -> None:
    samples = [
      _make_crc_frame(0x16A, 0x9F5B, 32, cnt, {16: 0x00 if cnt % 2 == 0 else 0x60})
      for cnt in range(12)
    ]
    self.assertEqual(detect_hkg_crc16_xor(0x16A, samples), 0x9F5B)

    # Static identical frames must NOT falsely claim CRC-16
    static_samples = [samples[0]] * 10
    self.assertIsNone(detect_hkg_crc16_xor(0x16A, static_samples))

    # Corrupted CRC byte breaks constant-XOR proof
    bad = list(samples)
    b0 = bytearray(bad[3])
    b0[0] ^= 0xFF
    bad[3] = bytes(b0)
    self.assertIsNone(detect_hkg_crc16_xor(0x16A, bad))

  def test_detect_rolling_counter_stride_1_and_2(self) -> None:
    s1 = [bytes([0, 0, i & 0xFF, 0x10, 0, 0, 0, 0]) for i in range(15)]
    c1 = detect_rolling_counter(s1)
    self.assertIsNotNone(c1)
    assert c1 is not None
    self.assertEqual(c1["byte"], 2)
    self.assertEqual(c1["stride"], 1)

    # EV4 0x035 ACCELERATOR +2 counter stride
    s2 = [bytes([0, 0, (i * 2) & 0xFF, 0, 0, 0, 0, 0]) for i in range(15)]
    c2 = detect_rolling_counter(s2)
    self.assertIsNotNone(c2)
    assert c2 is not None
    self.assertEqual(c2["byte"], 2)
    self.assertEqual(c2["stride"], 2)

  def test_multibus_collision_classification(self) -> None:
    bms_235 = classify_stream(0, 0x235, 32, 5.0, 10, "", [])
    rad_235 = classify_stream(1, 0x235, 32, 33.4, 30, "", [])
    self.assertEqual(bms_235["category"], "bms")
    self.assertEqual(rad_235["category"], "adas")

    adasis_363 = classify_stream(0, 0x363, 16, 10.0, 9, "", [])
    cam_363 = classify_stream(1, 0x363, 32, 20.0, 23, "", [])
    self.assertEqual(adasis_363["category"], "navi")
    self.assertEqual(cam_363["category"], "adas")

    tpms_3a0 = classify_stream(0, 0x3A0, 16, 5.0, 12, "TPMS", [])
    rad_3a0 = classify_stream(1, 0x3A0, 32, 20.0, 29, "TPMS", [])
    self.assertEqual(tpms_3a0["category"], "chassis")
    self.assertEqual(rad_3a0["category"], "adas")

    # Correlation auto-classification for unknown Bus 0 ID
    unk = classify_stream(
      0, 0x199, 32, 20.0, 14, "",
      [{"byte": 8, "dtype": "int16_le", "gt": "batt_kw", "gt_label": "배터리 전력", "r": 0.96}],
    )
    self.assertEqual(unk["category"], "bms")
    self.assertEqual(unk["status"], "correlated")
    self.assertEqual(len(CAN_CATEGORIES), 7)

  def test_bit_diff_noise_masking_and_new_event_id_and_persistence(self) -> None:
    with tempfile.TemporaryDirectory() as td:
      conf_path = os.path.join(td, "ntune.json")
      cat_dir = os.path.join(td, "docs")
      os.makedirs(cat_dir, exist_ok=True)
      # Write minimal catalog with CRC/counter metadata for 0x401
      with open(os.path.join(cat_dir, "EV4_CAN_CATALOG.json"), "w", encoding="utf-8") as f:
        json.dump({
          "version": 1,
          "entries": [{
            "bus": 0, "addr": 0x401, "addr_hex": "0x401", "length": 16, "hz": 5.0,
            "changing_bytes": 4, "has_crc16": True, "crc16_xor": "0x0000",
            "counter": {"byte": 2, "bits": "0..7", "stride": 1},
            "name": "ECAN_UNK_0x401", "category": "body", "status": "undecoded",
            "desc": "바디 후보", "is_bus2_mirror": False, "correlations": [],
          }],
        }, f)

      ctrl = Ev4CanLabController(repo_path=td, conf_path=conf_path)

      # Baseline: 0x401 has changing CRC(0..1), changing counter(2), noisy clock(3), stable door byte(7)=0x00
      # Also mirror on Bus 2 (must be ignored!)
      baseline = []
      for i in range(10):
        f401 = _make_crc_frame(0x401, 0x0000, 16, i, {3: (i * 17) & 0xFF, 7: 0x00})
        baseline.append((0, 0x401, f401))
        baseline.append((2, 0x401, f401))

      # Action: 0x401 byte 7 bit 2 flips 0x00 -> 0x04 (door opens and stays open!)
      # AND 0x478 (DRIVE_MODE) appears as a brand-new event-only frame!
      action = []
      for i in range(10, 20):
        door_val = 0x04 if i >= 13 else 0x00
        f401 = _make_crc_frame(0x401, 0x0000, 16, i, {3: (i * 17) & 0xFF, 7: door_val})
        action.append((0, 0x401, f401))
        action.append((2, 0x401, f401))
      action.append((0, 0x478, bytes([0x12, 0x34, 0x00, 0x20, 0, 0, 0, 0])))

      hits = ctrl.feed_synthetic_diff_for_test(baseline, action, preset_id="driver_door", label="운전석 도어")
      # Must find BOTH 0x478 (new event ID) and 0x401 (exact byte 7 bit 2), and NOT Bus 2 mirror!
      addrs = [(h["bus"], h["addr"]) for h in hits]
      self.assertEqual(addrs[0], (0, 0x478))
      self.assertTrue(hits[0]["is_new_event_id"])
      self.assertIn((0, 0x401), addrs)
      self.assertNotIn((2, 0x401), addrs)

      h401 = next(h for h in hits if h["addr"] == 0x401)
      # Noisy byte 3, CRC bytes 0..1, and counter byte 2 must ALL be filtered out!
      self.assertEqual(len(h401["changes"]), 1)
      ch = h401["changes"][0]
      self.assertEqual(ch["byte"], 7)
      self.assertEqual(ch["bits"], [2])
      self.assertEqual(ch["mask_hex"], "0x04")
      self.assertEqual(ch["before_hex"], "0x00")
      self.assertEqual(ch["after_hex"], "0x04")
      self.assertFalse(ch["returned"])

      # Test persistent save + catalog merge + delete
      saved = ctrl.save_discovery({
        "bus": 0, "addr": 0x401, "label": "운전석 도어 열림",
        "category": "body", "byte": 7, "bits": [2], "mask_hex": "0x04",
        "before_hex": "0x00", "after_hex": "0x04", "notes": "열림=0x04",
      })
      cat_payload = ctrl.get_catalog_payload()
      self.assertEqual(len(cat_payload["discoveries"]), 1)
      e401 = next(e for e in cat_payload["entries"] if e["addr"] == 0x401)
      self.assertEqual(e401["user_discoveries"][0]["label"], "운전석 도어 열림")
      self.assertTrue(ctrl.delete_discovery(saved["id"]))
      self.assertEqual(len(ctrl.load_discoveries()), 0)

  def test_ev4_motor_rpm_0x120_decoder_and_catalog(self) -> None:
    import struct
    from openpilot.selfdrive.controls.neokii.ev4_battery import EV4_BATT_CAN_ADDRS, Ev4BatteryDecoder

    self.assertIn(0x120, EV4_BATT_CAN_ADDRS)
    meta = classify_stream(0, 0x120, 32, 50.2, 27, "", [])
    self.assertEqual(meta["name"], "EV4_MOTOR_RPM")
    self.assertEqual(meta["status"], "decoded")
    self.assertEqual(meta["category"], "powertrain")

    dec = Ev4BatteryDecoder()
    # Forward highway: 9,124 RPM (100 km/h)
    f_fwd = bytearray(32)
    struct.pack_into("<h", f_fwd, 3, 9124)
    self.assertTrue(dec.feed_frame(0, 0x120, bytes(f_fwd), now=10.0))
    self.assertEqual(dec.motor_rpm, 9124)
    self.assertEqual(dec.peak_motor_rpm, 9124)

    # Reverse: -615 RPM (peak stays 9124)
    f_rev = bytearray(32)
    struct.pack_into("<h", f_rev, 3, -615)
    self.assertTrue(dec.feed_frame(0, 0x120, bytes(f_rev), now=10.5))
    self.assertEqual(dec.motor_rpm, -615)
    self.assertEqual(dec.peak_motor_rpm, 9124)

    # Out-of-range sentinel (30000) rejected
    f_bad = bytearray(32)
    struct.pack_into("<h", f_bad, 3, 30000)
    self.assertFalse(dec.feed_frame(0, 0x120, bytes(f_bad), now=11.0))
    self.assertEqual(dec.motor_rpm, -615)

    # SHM dict sync round-trip
    d_out = dec.to_dict(now=11.0)
    self.assertEqual(d_out["motor_rpm"], -615)
    self.assertEqual(d_out["peak_motor_rpm"], 9124)
    dec2 = Ev4BatteryDecoder()
    self.assertTrue(dec2.sync_from_dict(d_out))
    self.assertEqual(dec2.motor_rpm, -615)
    self.assertEqual(dec2.peak_motor_rpm, 9124)

  def test_ev4_20261220_nine_stimulus_signals_in_catalog_and_json(self) -> None:
    expected = {
      0x3E2: ("EV4_DRIVER_DOOR", "decoded", "body"),
      0x3E0: ("EV4_SEATBELT_STATUS", "decoded", "body"),
      0x20A: ("EV4_SRS_SEATBELT_10HZ", "decoded", "body"),
      0x3E1: ("EV4_HAZARD_DOOR_STATUS", "decoded", "body"),
      0x389: ("EV4_DRIVE_MODE_BTN", "decoded", "body"),
      0x205: ("EV4_DRIVE_MODE_STATE", "decoded", "body"),
      0x404: ("EV4_STALK_WIPER_HIGHBEAM", "decoded", "body"),
      0x3D7: ("EV4_WIPER_MOTOR_STATUS", "decoded", "body"),
      0x35A: ("EV4_HEADLAMP_LEFT", "decoded", "body"),
      0x35B: ("EV4_HEADLAMP_RIGHT", "decoded", "body"),
      0x170: ("EV4_DOOR_INTERLOCK_50HZ", "partial", "body"),
      0x3D3: ("EV4_SEATBELT_WARN_3D3", "partial", "body"),
    }
    for addr, (name, status, cat) in expected.items():
      meta = classify_stream(0, addr, 16, 5.0, 0 if addr == 0x389 else 4, "", [])
      self.assertEqual((meta["name"], meta["status"], meta["category"]), (name, status, cat))

    # Verify docs/EV4_CAN_CATALOG.json is synchronized
    repo_root = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "..", ".."))
    cat_path = os.path.join(repo_root, "docs", "EV4_CAN_CATALOG.json")
    with open(cat_path, "r", encoding="utf-8") as f:
      cat_doc = json.load(f)
    by_b0 = {int(e["addr"]): e for e in cat_doc["entries"] if int(e["bus"]) == 0}
    for addr, (name, status, cat) in expected.items():
      self.assertIn(addr, by_b0)
      self.assertEqual(by_b0[addr]["name"], name)
      self.assertEqual(by_b0[addr]["status"], status)
      self.assertEqual(by_b0[addr]["category"], cat)

  def test_ev4_door_0x3e2_and_seatbelt_0x3e0_real_payload_decoding(self) -> None:
    # Real Kia EV4 Bus 0 frames from 2026-12-20 000000ab (parked stimulus) & 00000053 (104.4 km/h highway)
    door_closed = bytes.fromhex("58380300000000000054010001000000")
    door_open = bytes.fromhex("823f0400000000000154010001000000")
    door_hwy = bytes.fromhex("30d60e00000000000000000001000000")
    self.assertFalse(bool(door_closed[8] & 0x01))
    self.assertTrue(bool(door_open[8] & 0x01))
    self.assertFalse(bool(door_hwy[8] & 0x01))

    belt_unbuckled = bytes.fromhex("a8e00808a086010084040000b8060000000000000a020000")
    belt_buckled = bytes.fromhex("79ff0909a086010084040002b8060000000000000a020000")
    belt_hwy = bytes.fromhex("e5e02009a086010084040002b8060000000000000a020000")
    is_unlatched = lambda raw: ((raw[3] & 0x01) == 0) and ((raw[11] & 0x02) == 0)
    self.assertTrue(is_unlatched(belt_unbuckled))
    self.assertFalse(is_unlatched(belt_buckled))
    self.assertFalse(is_unlatched(belt_hwy))


if __name__ == "__main__":
  unittest.main()
