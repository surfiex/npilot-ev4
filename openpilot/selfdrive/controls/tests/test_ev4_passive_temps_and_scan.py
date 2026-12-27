from __future__ import annotations

import ast
import json
from pathlib import Path
import re
import tempfile
import unittest

from openpilot.selfdrive.controls.neokii.ev4_battery import (
  EV4_BATT_CAN_ADDRS,
  Ev4BatteryDecoder,
  parse_hkmc_bms_uds_charge_counts,
  read_ev4_battery_snapshot,
)
from openpilot.selfdrive.controls.neokii.ev4_passive_temp_scan import (
  analyze_tpms_3a0_samples,
  format_report_ko,
  scan_bus0_temp_candidates,
)


class TestEv4Bus0PassiveHvacTemps(unittest.TestCase):
  def test_0x2b0_and_0x31a_real_ev4_frames_decode_live_indoor_outdoor_temps(self):
    self.assertIn(0x2B0, EV4_BATT_CAN_ADDRS)
    self.assertIn(0x31A, EV4_BATT_CAN_ADDRS)

    with tempfile.TemporaryDirectory() as td:
      dec = Ev4BatteryDecoder(uds_cache_path=f"{td}/uds.json", snapshot_path=None)

      # Real EV4 Dec 25 08:58 cold start (000000ed--d97414a02c--0): outdoor 0.0C, indoor 8.0C
      f_2b0_cold = bytes.fromhex("ccbf850000000000514050480001000000000000000000000000000000000000")
      f_31a_cold = bytes.fromhex("27c14d01faffff035060ff0000527d08cf03cf03910155550000000000000000")
      self.assertTrue(dec.feed_frame(0, 0x2B0, f_2b0_cold, now=1.0))
      self.assertAlmostEqual(dec.hvac_outdoor_c, 0.0, places=1)
      self.assertEqual(dec.hvac_source, "bus0")
      self.assertTrue(dec.feed_frame(0, 0x31A, f_31a_cold, now=1.1))
      self.assertAlmostEqual(dec.hvac_outdoor_c, 0.0, places=1)
      self.assertAlmostEqual(dec.hvac_indoor_c, 8.0, places=1)

      # Real EV4 Dec 25 09:17 after 20-min heater (000000ed--d97414a02c--20): outdoor 0.5C, indoor 19.5C
      f_31a_warm = bytes.fromhex("af70d601faffff035177ff0000576001fd05fa05910355550000000000000000")
      self.assertTrue(dec.feed_frame(0, 0x31A, f_31a_warm, now=2.0))
      self.assertAlmostEqual(dec.hvac_outdoor_c, 0.5, places=1)
      self.assertAlmostEqual(dec.hvac_indoor_c, 19.5, places=1)

      # Live Bus 0 temps take priority over stale parked OBD temps in to_dict() & sync_from_dict()
      dec.obd_hvac_indoor_c = 12.5
      dec.obd_hvac_outdoor_c = 11.5
      d = dec.to_dict(now=2.1)
      self.assertAlmostEqual(d["hvac_indoor_c"], 19.5, places=1)
      self.assertAlmostEqual(d["hvac_outdoor_c"], 0.5, places=1)
      self.assertEqual(d["hvac_source"], "bus0")
      self.assertAlmostEqual(d["obd_hvac_indoor_c"], 12.5, places=1)

      dec2 = Ev4BatteryDecoder(uds_cache_path=f"{td}/uds2.json", snapshot_path=None)
      dec2.obd_hvac_indoor_c = 12.5
      dec2.obd_hvac_outdoor_c = 11.5
      self.assertTrue(dec2.sync_from_dict(d))
      self.assertAlmostEqual(dec2.hvac_indoor_c, 19.5, places=1)
      self.assertAlmostEqual(dec2.hvac_outdoor_c, 0.5, places=1)
      self.assertEqual(dec2.hvac_source, "bus0")

      # Invalid sentinel bytes (0x00, 0xFF) must be ignored
      bad_31a = bytearray(32)
      bad_31a[8] = 0xFF
      bad_31a[9] = 0x00
      self.assertFalse(dec.feed_frame(0, 0x31A, bytes(bad_31a), now=3.0))
      self.assertAlmostEqual(dec.hvac_indoor_c, 19.5, places=1)
      self.assertAlmostEqual(dec.hvac_outdoor_c, 0.5, places=1)

      # Fallback to OBD HVAC when Bus 0 has not arrived yet
      dec_obd_only = Ev4BatteryDecoder(uds_cache_path=f"{td}/uds3.json", snapshot_path=None)
      dec_obd_only.obd_hvac_indoor_c = 15.5
      dec_obd_only.obd_hvac_outdoor_c = 11.5
      d_obd = dec_obd_only.to_dict(now=1.0)
      self.assertAlmostEqual(d_obd["hvac_indoor_c"], 15.5, places=1)
      self.assertAlmostEqual(d_obd["hvac_outdoor_c"], 11.5, places=1)
      self.assertEqual(d_obd["hvac_source"], "obd")

  def test_ev4_ccnc_0x0111_charge_counts_and_cache_backfill(self):
    # Exact verified real Kia EV4 2026-12-25 0x7E4 22 01 11 response (AC normal=95, DC quick=23)
    raw_0111_hex = (
      "620111fbff00010000005f00000017000011180000018e861f00000000"
      "06060606050000000000000000000000000000000000000000000000"
    )
    parsed = parse_hkmc_bms_uds_charge_counts(0x0111, bytes.fromhex(raw_0111_hex))
    self.assertEqual(parsed, {"normal_charge_count": 95, "quick_charge_count": 23})

    # Existing cached uds json with null charge counts + raw 0111 must auto-backfill on load & snapshot read
    with tempfile.TemporaryDirectory() as td:
      uds_p = Path(td) / "uds.json"
      snap_p = Path(td) / "snap.json"
      uds_p.write_text(json.dumps({
        "soh_pct": 96.8,
        "quick_charge_count": None,
        "normal_charge_count": None,
        "uds_status": "ok",
        "uds_raw_dids": {"0111": raw_0111_hex},
      }), encoding="utf-8")
      snap_p.write_text(json.dumps({"soc_pct": 93.0, "updated_wall": 1798205964.0}), encoding="utf-8")

      dec = Ev4BatteryDecoder(uds_cache_path=str(uds_p), snapshot_path=None)
      self.assertEqual(dec.normal_charge_count, 95)
      self.assertEqual(dec.quick_charge_count, 23)

      snap = read_ev4_battery_snapshot(path=str(snap_p), uds_cache_path=str(uds_p))
      self.assertIsNotNone(snap)
      self.assertEqual(snap["normal_charge_count"], 95)
      self.assertEqual(snap["quick_charge_count"], 23)


class TestPassiveTempScannerAndPureHarnessRegressions(unittest.TestCase):
  def test_analyze_tpms_3a0_sentinel_rssi_and_warmup(self):
    sent = [(i * 0.2, bytes.fromhex("A64C23002727272801000000FFFFFF3F")) for i in range(10)]
    self.assertEqual(analyze_tpms_3a0_samples(sent)["verdict"], "insufficient_data")

    # Real EV4 0x3A0 RSSI tail words must NOT be misclassified as simple tire temperature
    real_tails = ["2babae15", "aa8ba215", "d31ba215", "ad8caa16", "aacba115", "eacba115", "ab8ba215"] * 3
    real_frames = [(i * 1.0, bytes.fromhex("E90C25002627272701000000") + bytes.fromhex(t)) for i, t in enumerate(real_tails)]
    self.assertEqual(analyze_tpms_3a0_samples(real_frames)["verdict"], "not_simple_temp")

    # Synthetic warmup
    warmup = [(i * 1.0, bytes.fromhex("E90C25002727272801000000") + bytes((70 + i // 2,) * 4)) for i in range(20)]
    res = analyze_tpms_3a0_samples(warmup)
    self.assertEqual(res["verdict"], "temp_candidate")
    self.assertIn("temp_candidate", format_report_ko({"tpms_3a0": res, "bus0_temp_candidates": []}))

  def test_scan_bus0_temp_candidates(self):
    frames = {
      0x4B0: [
        (i * 0.5, bytes((0, 0, i, 0, 0, int((20.0 + min(4.5, i * 0.25) + 40.0) * 2.0), 68 + i // 2, (i * 5) & 0xFF)))
        for i in range(20)
      ]
    }
    cands = scan_bus0_temp_candidates(frames)
    hits = {(c["addr"], c["byte"], c["encoding"]) for c in cands}
    self.assertIn(("0x4B0", 5, "hvac_half_c"), hits)
    self.assertIn(("0x4B0", 6, "offset_50"), hits)
    self.assertFalse(any(c["byte"] == 7 for c in cands))

  def test_pure_comma_power_web_and_hud_static_checks(self):
    repo_root = Path(__file__).resolve().parents[4]
    web_src = (repo_root / "openpilot/selfdrive/controls/neokii/ntune_web.py").read_text(encoding="utf-8")
    app_js = (repo_root / "openpilot/selfdrive/controls/neokii/web_static/js/app.js").read_text(encoding="utf-8")
    ui_js = (repo_root / "openpilot/selfdrive/controls/neokii/web_static/js/ui.js").read_text(encoding="utf-8")
    hud_src = (repo_root / "openpilot/selfdrive/controls/neokii/turzx_hud.py").read_text(encoding="utf-8")
    obd_src = (repo_root / "openpilot/selfdrive/controls/neokii/ev4_obd.py").read_text(encoding="utf-8")
    ast.parse(web_src)
    ast.parse(hud_src)
    ast.parse(obd_src)

    # Pure comma power v3: NO USB OBD or BT code in ev4_obd.py, ntune_web.py, or web_static/
    self.assertNotIn("UsbSerialObdClient", obd_src)
    self.assertNotIn("obd-usb-enabled", web_src)
    self.assertNotIn("obd-usb-enabled", app_js)
    self.assertIn("실내 / 외기 온도 (0x31A·0x2B0 / OBD)", app_js)
    for src in (web_src, app_js, ui_js):
      self.assertEqual(re.findall(r"(?<![A-Za-z0-9_])toast\s*\(", src), [])
      self.assertEqual(re.findall(r"api\([^\n]*\{\s*method\s*:", src), [])

    # HUD renders live Bus 0 indoor/outdoor temp and OBD TPMS tire temp
    self.assertIn("getattr(d, \"hvac_indoor_c\", None)", hud_src)
    self.assertIn('f"PSI {w_temp_c}°C"', hud_src)
    self.assertIn('f"실내 {int(round(hvac_in))}°"', hud_src)
    self.assertIn('f"외기 {int(round(hvac_out))}°"', hud_src)


if __name__ == "__main__":
  unittest.main()
