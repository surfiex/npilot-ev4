#!/usr/bin/env python3
from __future__ import annotations

import unittest

from openpilot.selfdrive.controls.neokii.ev4_adas_navi import Ev4MultiRadarTracker
from openpilot.selfdrive.controls.neokii.turzx_hud import Ev4SideRadarTracker


def _with_crc16(addr: int, buf: bytearray) -> bytes:
  from opendbc.car.hyundai.hyundaicanfd import hkg_can_fd_checksum
  crc = hkg_can_fd_checksum(addr, None, bytes(buf))
  buf[0] = crc & 0xFF
  buf[1] = (crc >> 8) & 0xFF
  return bytes(buf)


def _make_235(d_rel: float, y_rel: float, v_rel: float, *, qual: int = 60, age: int = 10, track_id: int = 7) -> bytes:
  buf = bytearray(32)
  buf[3] = qual & 0x7F
  buf[4] = age & 0xFF
  buf[5] = track_id & 0xFF
  px_raw = int(round(d_rel / 0.05)) & 0x1FFF
  py_raw = int(round((y_rel + 102.4) / 0.05)) & 0xFFF
  vx_raw = int(round((v_rel + 100.0) / 0.05)) & 0xFFF
  w = px_raw | (py_raw << 14) | (vx_raw << 27)
  buf[8:13] = w.to_bytes(5, "little")
  return bytes(buf)


def _make_3a5(d_rel: float, y_rel: float, v_rel: float, *, vcnt: int = 25, valid2: int = 2) -> bytes:
  buf = bytearray(24)
  buf[3] = (valid2 & 3) << 3
  buf[5] = vcnt & 0xFF
  d_raw = int(round(d_rel / 0.05)) & 0x1FFF
  y_raw = int(round(y_rel / 0.05)) & 0xFFF
  v_raw = int(round(v_rel / 0.01)) & 0x3FFF
  w = (d_raw << 7) | (y_raw << 20) | (v_raw << 32)
  buf[7:13] = w.to_bytes(6, "little")
  return bytes(buf)


class TestEv4SignalsAndMpc(unittest.TestCase):
  def test_ev4_corner_and_front_radar_ghost_filters(self) -> None:
    # 1) Corner radar 0x235: TRACK_ID==0 must be rejected; TRACK_ID==255 must be accepted
    hud_tr = Ev4SideRadarTracker()
    navi_tr = Ev4MultiRadarTracker()

    empty_235 = _make_235(18.0, 3.2, 4.0, qual=60, age=10, track_id=0)
    valid_255 = _make_235(18.0, 3.2, 4.0, qual=60, age=10, track_id=255)
    hud_tr.feed_frame(1, 0x235, empty_235, 10.0)
    self.assertNotIn(0x235, hud_tr._slots_235)
    self.assertFalse(navi_tr.feed_frame(1, 0x235, empty_235, 10.0))

    hud_tr.feed_frame(1, 0x235, valid_255, 10.1)
    self.assertIn(0x235, hud_tr._slots_235)
    self.assertTrue(navi_tr.feed_frame(1, 0x235, valid_255, 10.1))

    # 2) Front radar 0x3A5: VALID2==0 must be rejected even if vcnt>12; VALID2 in (1, 2) accepted
    ghost_3a5 = _make_3a5(25.0, -3.4, -1.5, vcnt=30, valid2=0)
    ok_v1 = _make_3a5(25.0, -3.4, -1.5, vcnt=30, valid2=1)
    ok_v2 = _make_3a5(25.0, -3.4, -1.5, vcnt=30, valid2=2)

    hud_tr.feed_frame(1, 0x3A5, ghost_3a5, 10.2)
    self.assertNotIn(0x3A5, hud_tr._slots_3a5)
    self.assertFalse(navi_tr.feed_frame(1, 0x3A5, ghost_3a5, 10.2))

    hud_tr.feed_frame(1, 0x3A5, ok_v1, 10.3)
    self.assertIn(0x3A5, hud_tr._slots_3a5)
    self.assertTrue(navi_tr.feed_frame(1, 0x3A5, ok_v1, 10.3))

    hud_tr.feed_frame(1, 0x3A5, ok_v2, 10.4)
    self.assertIn(0x3A5, hud_tr._slots_3a5)
    self.assertTrue(navi_tr.feed_frame(1, 0x3A5, ok_v2, 10.4))

    # Ghost clears previously accepted slot immediately
    hud_tr.feed_frame(1, 0x3A5, ghost_3a5, 10.5)
    self.assertNotIn(0x3A5, hud_tr._slots_3a5)
    self.assertFalse(navi_tr.feed_frame(1, 0x3A5, ghost_3a5, 10.5))

  def test_ev4_carstate_virtual_gear_esp_and_epb_helpers(self) -> None:
    try:
      from opendbc.car.hyundai.carstate import (
        ev4_epb_engaged_from_1f0,
        ev4_esp_disabled_from_060,
        ev4_virtual_gear_override,
      )
    except Exception as exc:
      self.skipTest(f"opendbc carstate unavailable in this env: {exc}")

    # 1) Virtual gear override (0x035)
    normal_d = bytearray(32)
    normal_d[4] = 5
    normal_d[24] = 5
    self.assertEqual(ev4_virtual_gear_override(bytes(normal_d), 5), (5, 0))

    vgs_3 = bytearray(32)
    vgs_3[4] = 5
    vgs_3[24] = 12
    vgs_3[31] = 3
    self.assertEqual(ev4_virtual_gear_override(bytes(vgs_3), 4), (5, 3))

    park_init = bytearray(32)
    park_init[4] = 0
    park_init[24] = 9
    park_init[31] = 0
    self.assertEqual(ev4_virtual_gear_override(bytes(park_init), 1), (0, 0))

    # 2) ESC OFF (0x060) requires all 3 indicators + valid CRC16
    esc_on = bytearray(32)
    esc_on[9] = 2  # normal driving
    self.assertFalse(ev4_esp_disabled_from_060(_with_crc16(0x060, esc_on)))

    esc_off = bytearray(32)
    esc_off[5] = (1 << 2) | (1 << 5)  # tsc=1, off_flag=1
    esc_off[9] = 1  # off_status=1
    valid_off = _with_crc16(0x060, esc_off)
    self.assertTrue(ev4_esp_disabled_from_060(valid_off))
    bad_crc_off = bytearray(valid_off)
    bad_crc_off[0] ^= 0xFF
    self.assertFalse(ev4_esp_disabled_from_060(bytes(bad_crc_off)))

    # 3) EPB (0x1F0) requires valid CRC16 + state==3 or (state==2 & applied==1)
    epb_rel = bytearray(16)
    epb_rel[6] = 1 << 2
    self.assertFalse(ev4_epb_engaged_from_1f0(_with_crc16(0x1F0, epb_rel)))

    epb_app = bytearray(16)
    epb_app[3] = 1
    epb_app[6] = 2 << 2
    valid_epb = _with_crc16(0x1F0, epb_app)
    self.assertTrue(ev4_epb_engaged_from_1f0(valid_epb))
    bad_crc_epb = bytearray(valid_epb)
    bad_crc_epb[1] ^= 0x55
    self.assertFalse(ev4_epb_engaged_from_1f0(bytes(bad_crc_epb)))

    epb_applying = bytearray(16)
    epb_applying[6] = 3 << 2
    self.assertTrue(ev4_epb_engaged_from_1f0(_with_crc16(0x1F0, epb_applying)))

  def test_moving_lead_danger_factors(self) -> None:
    try:
      import numpy as np
      from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import (
        LEAD_DANGER_FACTOR,
        MOVING_LEAD_DANGER_MAX,
        get_safe_obstacle_distance,
        moving_lead_danger_factors,
      )
    except Exception as exc:
      self.skipTest(f"long_mpc unavailable in this env: {exc}")

    v_ego = np.full(13, 28.0)  # ~100 km/h
    safe_d = get_safe_obstacle_distance(v_ego, 1.45)

    # Opening gap -> stays at base factor
    f_open = moving_lead_danger_factors(np.full(13, 25.0), safe_d, v_rel=+0.5)
    self.assertTrue(np.allclose(f_open, LEAD_DANGER_FACTOR))

    # Stationary lead -> stays at base factor
    f_stop = moving_lead_danger_factors(np.zeros(13), safe_d, v_rel=-5.0)
    self.assertTrue(np.allclose(f_stop, LEAD_DANGER_FACTOR))

    # Fast closing on moving highway lead -> raises factor smoothly up to <= 0.90
    f_close = moving_lead_danger_factors(np.full(13, 25.0), safe_d, v_rel=-3.0)
    self.assertTrue(np.all(f_close > LEAD_DANGER_FACTOR + 0.05))
    self.assertTrue(np.all(f_close <= MOVING_LEAD_DANGER_MAX + 1e-9))

    # Gentle closing (0.45 m/s) -> half fade-in between base and full closing
    f_mid = moving_lead_danger_factors(np.full(13, 25.0), safe_d, v_rel=-0.45)
    self.assertTrue(np.all((f_mid > LEAD_DANGER_FACTOR) & (f_mid < f_close)))


if __name__ == "__main__":
  unittest.main()
