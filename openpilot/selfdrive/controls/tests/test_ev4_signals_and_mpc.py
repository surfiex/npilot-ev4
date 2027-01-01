#!/usr/bin/env python3
from __future__ import annotations

from types import SimpleNamespace
import unittest

from openpilot.selfdrive.controls.neokii.ev4_adas_navi import Ev4AdasisDecoder, Ev4MultiRadarTracker
from openpilot.selfdrive.controls.neokii.ev4_battery import Ev4BatteryDecoder, _hkg_can_fd_checksum
from openpilot.selfdrive.controls.neokii.turzx_hud import Ev4SideRadarTracker, HudTelemetryState, TurzxHudRenderer


def _with_crc16(addr: int, buf: bytearray) -> bytes:
  if _hkg_can_fd_checksum is not None:
    crc = _hkg_can_fd_checksum(addr, None, bytes(buf))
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

  def test_ev4_battery_new_can_signals(self) -> None:
    dec = Ev4BatteryDecoder()

    # 0x41C: cabin illumination sensor (night 68 vs day 466)
    b41c_night = bytearray(16)
    b41c_night[14:16] = (68 << 6).to_bytes(2, "little")
    dec.feed_frame(0, 0x41C, _with_crc16(0x41C, b41c_night), now=10.0)
    self.assertEqual(dec.to_dict(now=10.1)["illumination_raw"], 68)

    b41c_day = bytearray(16)
    b41c_day[14:16] = (466 << 6).to_bytes(2, "little")
    dec.feed_frame(0, 0x41C, _with_crc16(0x41C, b41c_day), now=10.2)
    self.assertEqual(dec.to_dict(now=10.3)["illumination_raw"], 466)

    # 0x357: 1mV 12V supply voltage (14.807V)
    b357 = bytearray(32)
    b357[16:18] = (14807).to_bytes(2, "little")
    dec.feed_frame(0, 0x357, _with_crc16(0x357, b357), now=10.4)
    d = dec.to_dict(now=10.5)
    self.assertAlmostEqual(d["aux_12v_fine_v"], 14.807, places=3)
    self.assertAlmostEqual(d["aux_12v"], 14.81, places=2)

    # 0x2B5: consumption B27 (18.0 kWh/100km) & efficiency B28 (6.4 km/kWh)
    b2b5 = bytearray(32)
    b2b5[8:10] = (420).to_bytes(2, "little")
    b2b5[27] = 36
    b2b5[28] = 64
    dec.feed_frame(0, 0x2B5, _with_crc16(0x2B5, b2b5), now=10.6)
    d = dec.to_dict(now=10.7)
    self.assertAlmostEqual(d["cluster_cons_kwh100"], 18.0, places=1)
    self.assertAlmostEqual(d["cluster_eff_km_kwh"], 6.4, places=1)

    # 0x4FA: cumulative pack throughput (12,040 kWh)
    b4fa = bytearray(32)
    b4fa[3:5] = (1204).to_bytes(2, "little")
    dec.feed_frame(0, 0x4FA, _with_crc16(0x4FA, b4fa), now=10.8)
    self.assertAlmostEqual(dec.to_dict(now=10.9)["pack_throughput_kwh"], 12040.0, places=1)

    # 0x33A & 0x1F5: real-time charging metrics & remaining time
    b33a = bytearray(32)
    b33a[5:7] = (320).to_bytes(2, "little")
    b33a[8:10] = (4000).to_bytes(2, "little")
    b33a[10:12] = (280).to_bytes(2, "little")
    b33a[21:24] = (1 | (11 << 7)).to_bytes(3, "little")
    dec.feed_frame(0, 0x33A, _with_crc16(0x33A, b33a), now=11.0)
    b1f5 = bytearray(32)
    b1f5[21:23] = (45).to_bytes(2, "little")
    dec.feed_frame(0, 0x1F5, _with_crc16(0x1F5, b1f5), now=11.1)
    d = dec.to_dict(now=11.2)
    self.assertEqual(d["chg_state"], 1)
    self.assertAlmostEqual(d["chg_power_kw"], 11.0, places=1)
    self.assertAlmostEqual(d["chg_voltage_v"], 400.0, places=1)
    self.assertAlmostEqual(d["chg_current_a"], 28.0, places=1)
    self.assertAlmostEqual(d["chg_current_limit_a"], 32.0, places=1)
    self.assertEqual(d["chg_remain_min"], 45)

    # Bad CRC16 rejected when opendbc checksum helper is loaded
    if _hkg_can_fd_checksum is not None:
      bad_41c = bytearray(b41c_night)
      bad_41c[0] ^= 0xFF
      dec.feed_frame(0, 0x41C, bytes(bad_41c), now=11.3)
      self.assertEqual(dec.to_dict(now=11.4)["illumination_raw"], 466)

  def test_turzx_hud_illum_auto_dim_and_theme(self) -> None:
    st = HudTelemetryState()
    rnd = TurzxHudRenderer()
    cfg = {"brightness": 100, "auto_dim": True}

    # Night illumination (68) dims display significantly and selects dark theme
    st.ev4_illum_raw = 68
    br_night = rnd.compute_auto_brightness(st, cfg)
    self.assertLessEqual(br_night, 55)
    self.assertEqual(TurzxHudRenderer.resolve_theme("auto", st), "dark")

    # Hysteresis band (200) holds dark theme without flickering
    st.ev4_illum_raw = 200
    self.assertEqual(TurzxHudRenderer.resolve_theme("auto", st), "dark")

    # Bright daylight illumination (466) brightens display cleanly and switches to light after 1.2s debounce
    st.ev4_illum_raw = 466
    rnd._auto_dim_ema = None
    br_day = rnd.compute_auto_brightness(st, cfg)
    self.assertGreaterEqual(br_day, 95)
    TurzxHudRenderer.resolve_theme("auto", st)
    st._illum_dark_since -= 1.5
    self.assertEqual(TurzxHudRenderer.resolve_theme("auto", st), "light")

  def test_adasis_box_speedcam_and_363_speed_limit_fallback(self) -> None:
    dec = Ev4AdasisDecoder()

    def _make_364(spd: int, link_class: int, map_source: int) -> bytes:
      b = bytearray(16)
      v = (link_class & 7) | ((spd & 0xFF) << 8) | ((map_source & 7) << 27)
      b[8:16] = v.to_bytes(8, "little")
      return bytes(b)

    def _make_363(pidx: int, off: int, avg: int, frc: int, fow: int, lanes: int, spc: int) -> bytes:
      b = bytearray(16)
      v = (
        (off & 0x1FFF)
        | ((pidx & 0x1F) << 13)
        | ((avg & 0x1FF) << 21)
        | ((frc & 7) << 43)
        | ((fow & 0xF) << 46)
        | ((lanes & 0xF) << 50)
        | ((spc & 0x1F) << 54)
      )
      b[8:16] = v.to_bytes(8, "little")
      return bytes(b)

    # 1) Expressway MapSource==1 suppresses distant (>600m) unconfirmed box speedcam (kind==2)
    dec.feed_frame(0, 0x364, _make_364(100, link_class=1, map_source=1), now=10.0)
    dec._add_event("camera", 100, 2, 1200.0)
    out_far = dec.to_dict(now=10.1)
    self.assertEqual(out_far["cam_speed_kph"], 0)

    # Within <=600m box camera becomes visible
    dec.total_dist_m = 650.0  # remaining 550m
    out_near = dec.to_dict(now=10.2)
    self.assertEqual(out_near["cam_speed_kph"], 100)
    self.assertEqual(out_near["cam_kind"], 2)

    # Fixed speedcam (kind==0) is NEVER suppressed even at 1200m
    dec2 = Ev4AdasisDecoder()
    dec2.feed_frame(0, 0x364, _make_364(100, link_class=1, map_source=1), now=10.0)
    dec2._add_event("camera", 100, 0, 1200.0)
    self.assertEqual(dec2.to_dict(now=10.1)["cam_speed_kph"], 100)

    # MapSource==2 active warning confirms distant box camera immediately
    dec3 = Ev4AdasisDecoder()
    dec3.feed_frame(0, 0x364, _make_364(100, link_class=1, map_source=2), now=10.0)
    dec3._add_event("camera", 100, 2, 1200.0)
    self.assertEqual(dec3.to_dict(now=10.1)["cam_speed_kph"], 100)

    # 2) 0x363 map road speed limit fallback when 0x364 speed==0 (spc=21 -> 100 kph)
    dec4 = Ev4AdasisDecoder()
    dec4.feed_frame(0, 0x364, _make_364(0, link_class=1, map_source=1), now=20.0)
    dec4.feed_frame(0, 0x363, _make_363(pidx=8, off=100, avg=95, frc=1, fow=2, lanes=3, spc=21), now=20.0)
    out4 = dec4.to_dict(now=20.1)
    self.assertEqual(out4["speed_limit_kph"], 100)
    self.assertEqual(out4["pos_map_speed_limit_kph"], 100)
    self.assertEqual(out4["pos_map_frc"], 1)
    self.assertEqual(out4["pos_map_fow"], 2)

    # Boot sentinel pos_avg==510 must NOT leak speed limit
    dec4.feed_frame(0, 0x363, _make_363(pidx=8, off=100, avg=510, frc=1, fow=2, lanes=3, spc=21), now=20.2)
    self.assertEqual(dec4.to_dict(now=20.3)["speed_limit_kph"], 0)

  def test_atc_prefer_lane2_and_zero_tollgate_decel(self) -> None:
    try:
      from openpilot.selfdrive.controls.neokii.atc_controller import (
        ATC_MODE_FULL,
        AutoOvertakeConfig,
        Ev4AtcController,
      )
    except Exception as exc:
      self.skipTest(f"atc_controller unavailable in this env: {exc}")
    cs = SimpleNamespace(
      vEgo=28.0,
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
      cruiseState=SimpleNamespace(enabled=True, speed=100.0 / 3.6),
      leadDistanceBars=3,
    )
    lane_cam = {
      "available": True,
      "left_style": "dashed",
      "right_style": "dashed",
      "lane_pos_valid": True,
      "current_lane": 3,
      "lane_count": 3,
    }
    adasis_hwy = {"available": True, "link_class": 1, "road_class": 1, "speed_limit_kph": 100, "map_lane_count": 3}
    radar_empty = {"leadOne": {"present": False}}

    # 1) prefer_lane2=False (default) -> stays in Lane 3
    atc_off = Ev4AtcController()
    cfg_off = AutoOvertakeConfig(enabled=True, prefer_lane2=False, min_speed_kph=60.0)
    dec_off = None
    for i in range(65):
      dec_off = atc_off.update(
        cs, True, atc_mode=ATC_MODE_FULL,
        ev4_shm={"lane_cam": lane_cam, "adasis": adasis_hwy, "rear_radar": {}, "chassis": {}},
        radar_state=radar_empty, overtake_cfg=cfg_off, now=10.0 + i * 0.25, publish_shm=False,
      )
    self.assertEqual(dec_off.action, "none")

    # 2) prefer_lane2=True -> shifts from Lane 3 to Lane 2 after hold
    atc_on = Ev4AtcController()
    cfg_on = AutoOvertakeConfig(enabled=True, prefer_lane2=True, min_speed_kph=60.0)
    dec_on = None
    for i in range(65):
      dec_on = atc_on.update(
        cs, True, atc_mode=ATC_MODE_FULL,
        ev4_shm={"lane_cam": lane_cam, "adasis": adasis_hwy, "rear_radar": {}, "chassis": {}},
        radar_state=radar_empty, overtake_cfg=cfg_on, now=10.0 + i * 0.25, publish_shm=False,
      )
      if dec_on.action == "prefer_lane2_left":
        break
    self.assertEqual(dec_on.action, "prefer_lane2_left")
    self.assertEqual(dec_on.side, "left")
    self.assertEqual(dec_on.hud_badge, "2차로 이동 ←")

    # 3) After overtaking from Lane 3 into Lane 2, prefer_lane2=True suppresses right-return to Lane 3
    atc_on._ot_return_pending = True
    atc_on._ot_completed_mono = 50.0
    atc_on._ot_passed_receding_seen = True
    lane_cam_l2 = dict(lane_cam, current_lane=2)
    dec_l2 = atc_on.update(
      cs, True, atc_mode=ATC_MODE_FULL,
      ev4_shm={"lane_cam": lane_cam_l2, "adasis": adasis_hwy, "rear_radar": {}, "chassis": {}},
      radar_state=radar_empty, overtake_cfg=cfg_on, now=58.0, publish_shm=False,
    )
    self.assertNotEqual(dec_l2.action, "overtake_return_right")
    self.assertFalse(atc_on._ot_return_pending)

    # 4) Tollgate never commands automatic deceleration
    atc_toll = Ev4AtcController()
    adasis_toll = dict(adasis_hwy, toll_active=True, toll_exist=1)
    dec_toll = atc_toll.update(
      cs, True, atc_mode=ATC_MODE_FULL,
      ev4_shm={"lane_cam": lane_cam_l2, "adasis": adasis_toll, "rear_radar": {}, "chassis": {}},
      radar_state=radar_empty, overtake_cfg=cfg_on, now=100.0, publish_shm=False,
    )
    self.assertEqual(dec_toll.target_speed_kph, 0.0)

  def test_build_time_and_clock_sync_offline_floor(self) -> None:
    import os
    from pathlib import Path
    import tempfile
    import time
    from openpilot.common import build_time

    with tempfile.TemporaryDirectory() as td:
      orig_sync = build_time.LAST_SYNC
      orig_net = build_time.NETWORK_SYNC
      orig_a21 = build_time.AGNOS21_TIMESYNC_SUPERVISE
      orig_cg = build_time.AGNOS21_TIMESYNC_CGROUP_PROCS
      orig_cache = build_time._AGNOS21_CONFIRMED_MTIME_NS
      try:
        build_time.LAST_SYNC = Path(td) / "last_synced_epoch"
        build_time.NETWORK_SYNC = Path(td) / "nonexistent_sync"
        build_time.AGNOS21_TIMESYNC_SUPERVISE = Path(td) / "supervise"
        build_time.AGNOS21_TIMESYNC_CGROUP_PROCS = Path(td) / "cgroup.procs"
        build_time._AGNOS21_CONFIRMED_MTIME_NS = 0
        self.assertEqual(build_time.saved_epoch(), 0)
        build_time.remember_epoch(1798774152)
        self.assertEqual(build_time.saved_epoch(), 1798774152)
        # Invalid out-of-range epoch ignored
        build_time.remember_epoch(100)
        self.assertEqual(build_time.saved_epoch(), 1798774152)

        # AGNOS 21 runit detection: running cgroup -> 0; empty cgroup but <2s settle -> 0; settled >=2s -> mtime_ns
        build_time.AGNOS21_TIMESYNC_SUPERVISE.mkdir()
        settled_s = time.time() - 5.0
        if 1767225600 <= settled_s < 2051222400:
          os.utime(build_time.AGNOS21_TIMESYNC_SUPERVISE, (settled_s, settled_s))
          build_time.AGNOS21_TIMESYNC_CGROUP_PROCS.write_text("1234\n")
          self.assertEqual(build_time.network_sync_marker_ns(), 0)
          build_time.AGNOS21_TIMESYNC_CGROUP_PROCS.write_text("")
          self.assertGreater(build_time.network_sync_marker_ns(), 0)
          fresh_s = time.time() - 0.5
          os.utime(build_time.AGNOS21_TIMESYNC_SUPERVISE, (fresh_s, fresh_s))
          self.assertEqual(build_time.network_sync_marker_ns(), 0)

        # Reset AGNOS 21 mock to nonexistent before testing offline ClockSync
        build_time.AGNOS21_TIMESYNC_SUPERVISE = Path(td) / "nonexistent_a21"
        build_time._AGNOS21_CONFIRMED_MTIME_NS = 0

        try:
          from openpilot.system.timed import ClockSync
        except Exception as exc:
          self.skipTest(f"timed unavailable in this env: {exc}")

        cs = ClockSync()
        # Offline boot with no network marker and no GPS -> not confirmed synced
        self.assertFalse(cs.update(1798774200.0, 20.0, None))
        # GPS fix confirms clock and persists epoch
        self.assertTrue(cs.update(1798774500.0, 30.0, 1798774501.0))
        self.assertEqual(build_time.saved_epoch(), 1798774500)
        # Subsequent tick within 10s drift stays synced
        self.assertTrue(cs.update(1798774505.0, 35.0, None))
        # Unexplained >10s clock jump invalidates until resynced
        self.assertFalse(cs.update(1798774600.0, 40.0, None))
      finally:
        build_time.LAST_SYNC = orig_sync
        build_time.NETWORK_SYNC = orig_net
        build_time.AGNOS21_TIMESYNC_SUPERVISE = orig_a21
        build_time.AGNOS21_TIMESYNC_CGROUP_PROCS = orig_cg
        build_time._AGNOS21_CONFIRMED_MTIME_NS = orig_cache

  def test_ev4_ccnc_cluster_corner_radar_slot_fill(self) -> None:
    # 1) Multi-radar corner track eligibility (moving adjacent vehicle, streak>=3, 5<d<=60, 2<=|y|<=5)
    tr = Ev4MultiRadarTracker()
    lf_pkt = _make_235(24.0, +3.1, +1.0, qual=65, age=12, track_id=9)
    rf_pkt = _make_235(18.5, -2.9, -2.0, qual=65, age=12, track_id=10)
    static_pkt = _make_235(15.0, +3.0, -25.0, qual=65, age=12, track_id=11)  # v_abs == 0 -> clutter
    for i in range(4):
      t = 100.0 + i * 0.05
      tr.feed_frame(1, 0x235, lf_pkt, now=t)
      tr.feed_frame(1, 0x236, rf_pkt, now=t)
      tr.feed_frame(1, 0x237, static_pkt, now=t)

    corners = tr.get_cluster_front_side_corners(100.20, v_ego_ms=25.0)
    self.assertEqual(corners, {"LF": (24.0, 3.1), "RF": (18.5, 2.9)})

    # Sharp curve (curv > 0.0045 -> yaw ~8 deg/s at 25 m/s) skips corner fill instead of zeroing curve comp
    self.assertEqual(tr.get_cluster_front_side_corners(100.20, v_ego_ms=25.0, yaw_rate_dps=8.0), {})

    # Same-side front lead deduplication uses +LEFT yRel sign (dedups LF at +3.1, preserves RF at -2.9)
    dedup = tr.get_cluster_front_side_corners(100.20, v_ego_ms=25.0, front_lead_d_m=23.5, front_lead_y_m=+2.0)
    self.assertEqual(dedup, {"RF": (18.5, 2.9)})

    # Stale (>200ms) returns empty
    self.assertEqual(tr.get_cluster_front_side_corners(100.50, v_ego_ms=25.0), {})

    # 2) Paired stock 0x162 + 0x1EA guard in hyundaicanfd._ev4_cluster_corner_leads
    try:
      from opendbc.car import structs
      from opendbc.car.hyundai.hyundaicanfd import _ev4_cluster_corner_leads
      from opendbc.car.hyundai.values import CAR
    except Exception as exc:
      self.skipTest(f"opendbc hyundaicanfd unavailable in this env: {exc}")

    cp = SimpleNamespace(carFingerprint=CAR.KIA_EV4, openpilotLongitudinalControl=True, notCar=False)
    empty_162 = {
      "LEAD_LEFT": 0, "LEAD_LEFT_DISTANCE": 0.0, "LEAD_LEFT_LATERAL": 0.0,
      "LEAD_RIGHT": 0, "LEAD_RIGHT_DISTANCE": 0.0, "LEAD_RIGHT_LATERAL": 0.0,
    }
    empty_1ea = {
      "LF_DETECT": 0, "LF_DETECT_DISTANCE": 0.0, "LF_DETECT_LATERAL": 0.0,
      "RF_DETECT": 0, "RF_DETECT_DISTANCE": 0.0, "RF_DETECT_LATERAL": 0.0,
    }
    cs = SimpleNamespace(
      out=SimpleNamespace(canValid=True, gearShifter=structs.CarState.GearShifter.drive, vEgo=25.0),
      ccnc_0x162=dict(empty_162),
      ccnc_0x162_raw=bytes(32),
      ccnc_0x162_mono=100.18,
      adrv_0x1ea=dict(empty_1ea),
      adrv_0x1ea_raw=bytes(32),
      adrv_0x1ea_mono=100.18,
      cp_cam=None,
      radar_state=None,
      _ev4_adas_navi=SimpleNamespace(multi_radar=tr, chassis=SimpleNamespace(yaw_rate_dps=0.0, _ts_04a=100.19)),
    )
    # Both LF and RF empty -> both filled
    filled = _ev4_cluster_corner_leads(cp, cs, None, None, now_mono=100.20)
    self.assertEqual(filled, {"LF": (24.0, 3.1), "RF": (18.5, 2.9)})

    # Live chassis.yaw_rate_dps (not _yaw_rate_dps) suppresses corner fill on sharp curve
    cs._ev4_adas_navi.chassis.yaw_rate_dps = 8.0
    self.assertEqual(_ev4_cluster_corner_leads(cp, cs, None, None, now_mono=100.20), {})
    cs._ev4_adas_navi.chassis.yaw_rate_dps = 0.0

    # Front lead at (+2.0m left, 23.5m) deduplicates LF (+3.1m) without suppressing RF (-2.9m)
    lead_left = SimpleNamespace(dRel=23.5, yRel=+2.0, vRel=0.0, present=True)
    self.assertEqual(_ev4_cluster_corner_leads(cp, cs, lead_left, None, now_mono=100.20), {"RF": (18.5, 2.9)})

    # If stock 0x1EA already has LF, never overwrite LF (only RF filled)
    cs.adrv_0x1ea["LF_DETECT"] = 1
    filled_rf = _ev4_cluster_corner_leads(cp, cs, None, None, now_mono=100.20)
    self.assertEqual(filled_rf, {"RF": (18.5, 2.9)})

    # Stale 0x162 (>120ms) -> fill nothing
    cs.ccnc_0x162_mono = 99.90
    self.assertEqual(_ev4_cluster_corner_leads(cp, cs, None, None, now_mono=100.20), {})


if __name__ == "__main__":
  unittest.main()
