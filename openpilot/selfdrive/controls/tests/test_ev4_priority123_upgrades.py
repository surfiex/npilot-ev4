from __future__ import annotations

import random
import unittest
from types import SimpleNamespace
from unittest.mock import patch


def _with_crc16(addr: int, buf: bytearray) -> bytes:
  from opendbc.car.hyundai.hyundaicanfd import hkg_can_fd_checksum
  crc = hkg_can_fd_checksum(addr, None, buf)
  buf[0] = crc & 0xFF
  buf[1] = (crc >> 8) & 0xFF
  return bytes(buf)


class TestEv4Priority123Upgrades(unittest.TestCase):
  def test_hkg_can_fd_checksum_matches_xmodem_table(self) -> None:
    try:
      from opendbc.car.crc import CRC16_XMODEM
      from opendbc.car.hyundai.hyundaicanfd import hkg_can_fd_checksum
    except Exception as exc:
      self.skipTest(f"opendbc unavailable: {exc}")

    rng = random.Random(42)
    xor_out = {8: 0x5F29, 16: 0x041D, 24: 0x819D, 32: 0x9F5B}
    for size in range(2, 65):
      for addr in (0, 0x161, 0x1EA, 0x360, 0x7FF, 0x1FFFFFFF, rng.getrandbits(29)):
        payload = rng.randbytes(size)
        crc = 0
        for byte in (*payload[2:], addr & 0xFF, (addr >> 8) & 0xFF):
          crc = ((crc << 8) ^ CRC16_XMODEM[(crc >> 8) ^ byte]) & 0xFFFF
        expected = crc ^ xor_out.get(size, 0)
        self.assertEqual(hkg_can_fd_checksum(addr, None, payload), expected)

  def test_ccnc_0x161_skips_override_on_emergency_alerts(self) -> None:
    try:
      from opendbc.car.hyundai.hyundaicanfd import EMERGENCY_STEERING_ALERTS, create_ccnc_messages
      from opendbc.car.hyundai.values import CAR, HyundaiFlags
    except Exception as exc:
      self.skipTest(f"opendbc unavailable: {exc}")

    cp = SimpleNamespace(
      flags=HyundaiFlags.CANFD | HyundaiFlags.CANFD_CAMERA_SCC,
      carFingerprint=CAR.KIA_EV4,
      pcmCruise=False,
      openpilotLongitudinalControl=True,
    )
    can = SimpleNamespace(ECAN=0, ACAN=1, CAM=2)
    cc = SimpleNamespace(enabled=True, latActive=True, cruiseControl=SimpleNamespace(override=False))
    hud = SimpleNamespace(
      setSpeed=20.0,
      leadDistanceBars=2,
      leadVisible=False,
      leftLaneVisible=True,
      rightLaneVisible=True,
      leftLaneDepart=False,
      rightLaneDepart=False,
    )
    packed_calls: list[str] = []

    class _FakePacker:
      def make_can_msg(self, name, bus, vals):
        packed_calls.append(name)
        return (0x161, b"\x00" * 32, bus)

    cs_base = dict(
      is_metric=True,
      out=SimpleNamespace(
        cruiseState=SimpleNamespace(enabled=True, available=True),
        brakeHoldActive=False,
        parkingBrake=False,
        steerFaultTemporary=False,
        steerFaultPermanent=False,
        canValid=False,
        gearShifter=None,
        brakePressed=False,
        steeringAngleDeg=0.0,
        leftBlinker=False,
        rightBlinker=False,
        leftBlindspot=False,
        rightBlindspot=False,
        vEgo=15.0,
        exState=SimpleNamespace(navSpeedLimit=0),
      ),
      lfahda_cluster=None,
      ccnc_0x162={},
      ccnc_0x162_raw=b"\x00" * 32,
      ccnc_0x161_raw=b"\x00" * 32,
      adrv_0x200=None,
      adrv_0x200_raw=None,
      adrv_0x1ea=None,
      adrv_0x1ea_raw=None,
      model_v2=None,
      scc_control=None,
    )

    # When ALERTS_1 is in EMERGENCY_STEERING_ALERTS (e.g. 11, 21, 26), do NOT overwrite CCNC_0x161
    for alert_code in (EMERGENCY_STEERING_ALERTS[0], 21, EMERGENCY_STEERING_ALERTS[-1]):
      packed_calls.clear()
      cs = SimpleNamespace(ccnc_0x161={"ALERTS_1": alert_code, "LKA_ICON": 0}, **cs_base)
      with patch("opendbc.car.hyundai.hyundaicanfd.pack_from_rx_template", side_effect=lambda *a, **k: (packed_calls.append(a[1]), (0x161, b"\x00" * 32, 0))[1]):
        create_ccnc_messages(cp, _FakePacker(), can, 10, cc, cs, hud, False, False, False, long_engaged=True)
      self.assertNotIn("CCNC_0x161", packed_calls, f"CCNC_0x161 must pass through on ALERTS_1={alert_code}")

    # Normal frame (ALERTS_1 == 0) continues to update CCNC_0x161
    packed_calls.clear()
    cs_ok = SimpleNamespace(ccnc_0x161={"ALERTS_1": 0, "LKA_ICON": 0}, **cs_base)
    with patch("opendbc.car.hyundai.hyundaicanfd.pack_from_rx_template", side_effect=lambda *a, **k: (packed_calls.append(a[1]), (0x161, b"\x00" * 32, 0))[1]):
      create_ccnc_messages(cp, _FakePacker(), can, 10, cc, cs_ok, hud, False, False, False, long_engaged=True)
    self.assertIn("CCNC_0x161", packed_calls)

  def test_ev4_stock_lane_geom_receiver_bus1(self) -> None:
    from openpilot.selfdrive.controls.neokii.ev4_adas_navi import (
      EV4_NAVI_BUS1_ADDRS,
      LANE_HEADING_UNAVAILABLE,
      Ev4AdasNaviManager,
      Ev4StockLaneGeomReceiver,
    )

    for addr in (0x360, 0x361, 0x362, 0x363, 0x364):
      self.assertIn(addr, EV4_NAVI_BUS1_ADDRS)

    rx = Ev4StockLaneGeomReceiver()
    now = 100.0

    # 0x360 ego lane: left=+1.75m (raw 3175), right=-1.75m (raw 2825), valid headings != 4094
    b360 = bytearray(32)
    b360[3:5] = (3175).to_bytes(2, "little")
    b360[5:7] = (2825).to_bytes(2, "little")
    b360[8:10] = (2047).to_bytes(2, "little")
    b360[12:14] = (2047).to_bytes(2, "little")
    b360[16:20] = (128000).to_bytes(4, "little")
    b360[20:24] = (128000).to_bytes(4, "little")
    # Bad CRC rejected
    self.assertFalse(rx.feed_frame(1, 0x360, bytes(b360), now=now))
    # Wrong bus rejected
    self.assertFalse(rx.feed_frame(0, 0x360, _with_crc16(0x360, bytearray(b360)), now=now))
    # Valid Bus 1 frame accepted
    self.assertTrue(rx.feed_frame(1, 0x360, _with_crc16(0x360, bytearray(b360)), now=now))

    # Sentinel heading=4094 on both sides rejected
    b_unavail = bytearray(32)
    b_unavail[8:10] = LANE_HEADING_UNAVAILABLE.to_bytes(2, "little")
    b_unavail[12:14] = LANE_HEADING_UNAVAILABLE.to_bytes(2, "little")
    self.assertFalse(rx.feed_frame(1, 0x360, _with_crc16(0x360, b_unavail), now=now))

    # 0x361 outer boundaries
    b361 = bytearray(32)
    b361[3:5] = (3525).to_bytes(2, "little")  # +5.25m
    b361[5:7] = (2475).to_bytes(2, "little")  # -5.25m
    b361[8:10] = (2047).to_bytes(2, "little")
    b361[12:14] = (2047).to_bytes(2, "little")
    self.assertTrue(rx.feed_frame(1, 0x361, _with_crc16(0x361, b361), now=now))

    # 0x362 ranges: left 2.0..45.0m, right 2.0..50.0m
    b362 = bytearray(32)
    b362[10:12] = (450).to_bytes(2, "little")
    b362[12:14] = (500).to_bytes(2, "little")
    b362[14:16] = (20).to_bytes(2, "little")
    b362[16:18] = (20).to_bytes(2, "little")
    self.assertTrue(rx.feed_frame(1, 0x362, _with_crc16(0x362, b362), now=now))

    # 0x363 left road edge & 0x364 right road edge
    b363 = bytearray(32)
    b363[7] = 1
    b363[10:12] = (200).to_bytes(2, "little")   # 1.0m
    b363[12:14] = (4000).to_bytes(2, "little")  # 20.0m
    b363[24:26] = (2047).to_bytes(2, "little")
    b363[28:30] = (3250).to_bytes(2, "little")  # +2.5m
    self.assertTrue(rx.feed_frame(1, 0x363, _with_crc16(0x363, b363), now=now))

    b364 = bytearray(32)
    b364[7] = 2
    b364[10:12] = (200).to_bytes(2, "little")
    b364[12:14] = (5000).to_bytes(2, "little")  # 25.0m
    b364[24:26] = (2047).to_bytes(2, "little")
    b364[28:30] = (2750).to_bytes(2, "little")  # -2.5m
    self.assertTrue(rx.feed_frame(1, 0x364, _with_crc16(0x364, b364), now=now))

    snap = rx.to_dict(now)
    self.assertTrue(snap["active"])
    self.assertAlmostEqual(snap["ego"]["lane_width_m"], 3.5, places=3)
    self.assertAlmostEqual(snap["outer"]["left_offset_m"], 5.25, places=3)
    self.assertAlmostEqual(snap["ranges"]["right_end_m"], 50.0, places=1)
    self.assertAlmostEqual(snap["left_road_edge"]["offset_m"], 2.5, places=3)
    self.assertAlmostEqual(snap["right_road_edge"]["offset_m"], -2.5, places=3)

    # Expired after 0.6s
    self.assertFalse(rx.to_dict(now + 1.0)["active"])

    # Manager exposes stock_lane_geom
    mgr = Ev4AdasNaviManager()
    self.assertTrue(mgr.feed_frame(1, 0x360, _with_crc16(0x360, bytearray(b360)), now=now))
    d = mgr.to_dict(now)
    self.assertIn("stock_lane_geom", d)
    self.assertTrue(d["stock_lane_geom"]["active"])


if __name__ == "__main__":
  unittest.main()
