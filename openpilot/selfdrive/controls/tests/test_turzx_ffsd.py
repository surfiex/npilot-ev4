#!/usr/bin/env python3
"""Unit tests for the FFSD Pure-Black 3-Column TURZX 9.2" External HUD renderer."""
from __future__ import annotations

import unittest

from openpilot.selfdrive.controls.neokii import turzx_hud
from openpilot.selfdrive.controls.neokii.turzx_hud import (
  HUD_CONFIG_DEFAULTS,
  HUD_H,
  HUD_W,
  HudTelemetryState,
  TurzxHudRenderer,
  normalize_hud_config,
)


class TestTurzxFfsdHud(unittest.TestCase):
  def test_hud_style_config_defaults_and_validation(self) -> None:
    self.assertEqual(HUD_CONFIG_DEFAULTS["hud_style"], "ffsd")
    self.assertEqual(normalize_hud_config({"hud_style": "classic"})["hud_style"], "classic")
    self.assertEqual(normalize_hud_config({"hud_style": "ffsd"})["hud_style"], "ffsd")
    self.assertEqual(normalize_hud_config({"hud_style": "legacy"}, strict=False)["hud_style"], "classic")
    self.assertEqual(normalize_hud_config({"hud_style": "tesla"}, strict=False)["hud_style"], "ffsd")
    with self.assertRaises(ValueError):
      normalize_hud_config({"hud_style": "invalid_style"}, strict=True)

  def test_apply_navi_tbt_route_preview_and_model_road_edges(self) -> None:
    st = HudTelemetryState(car_name="KIA EV4")
    st.apply_navi_tbt({
      "route_curve": {"active": True, "target_speed_kph": 52.0},
      "route_preview": {
        "active": True,
        "remain_dist_m": 2300,
        "remain_time_s": 420,
        "coords": [[37.495, 126.582], [37.496, 126.583], [37.497, 126.585]],
      },
      "tbt": {
        "active": True,
        "dir": "left",
        "dist_m": 1300,
        "label": "구읍뱃터 · 좌회전",
        "next_dir": "right",
        "next_dist_m": 980,
        "source": "carrotnavi_v2",
      },
    })
    self.assertAlmostEqual(st.route_curve_kph, 52.0)
    self.assertEqual(st.route_remain_dist_m, 2300)
    self.assertEqual(st.route_remain_time_s, 420)
    self.assertEqual(len(st.route_coords), 3)
    self.assertEqual(st.tbt_next_dir, "right")
    self.assertEqual(st.tbt_next_dist_m, 980)

  def test_ffsd_live_modelv2_projection_and_zone_keys(self) -> None:
    renderer = TurzxHudRenderer()
    st = HudTelemetryState(car_name="KIA EV4")
    st.onroad = True
    st.v_kph = 35.0
    st.set_kph = 110.0
    st.route_curve_kph = 52.0
    st.enabled = True
    st.lat_active = True
    st.long_active = True
    st.gap_bars = 2
    st.batt_soc_pct = 53.0
    st.batt_obd_hvac_outdoor_c = -4.0
    st.lane_left_yellow = True
    st.lane_right_yellow = True
    st.mv_l1_prob = 0.98
    st.mv_r1_prob = 0.98
    st.mv_r2_prob = 0.90
    xs = [float(i * 4.0) for i in range(18)]
    st.ar_lanes_xyz = [
      (xs, [-5.2] * len(xs), [0.0] * len(xs)),
      (xs, [-1.72] * len(xs), [0.0] * len(xs)),
      (xs, [1.72] * len(xs), [0.0] * len(xs)),
      (xs, [5.15] * len(xs), [0.0] * len(xs)),
    ]
    st.ar_road_edges_xyz = [
      (xs, [-2.5] * len(xs), [0.0] * len(xs)),
      (xs, [7.8] * len(xs), [0.0] * len(xs)),
    ]
    st.ar_pos_xyz = (xs, [0.0] * len(xs), [0.0] * len(xs))
    st.gps_valid = True
    st.gps_lat = 37.495
    st.gps_lon = 126.582
    st.gps_heading_deg = 12.0
    st.route_coords = [(37.495 + i * 0.0004, 126.582 + i * 0.0001) for i in range(12)]
    st.tbt_active = True
    st.tbt_dir = "left"
    st.tbt_dist_m = 1300
    st.tbt_label = "구읍뱃터 · 좌회전"
    st.tbt_next_dir = "right"
    st.tbt_next_dist_m = 980
    st.route_remain_dist_m = 2300
    st.route_remain_time_s = 420

    # 1) Pure Black FFSD dark render
    im_ffsd = renderer.render(st, {"page": 1, "theme": "dark", "hud_style": "ffsd", "center_mode": "bev"})
    self.assertEqual(im_ffsd.size, (HUD_W, HUD_H))
    self.assertIsNotNone(renderer.last_p1_zone_keys)
    # Zero false red TPMS alert when tpms_* == 0.0 unreceived (check no crimson fill in top-left!)
    r_px, g_px, b_px = im_ffsd.getpixel((10, 10))
    self.assertEqual((r_px, g_px, b_px), (0, 0, 0))
    r_al, g_al, _ = im_ffsd.getpixel((420, 31))
    self.assertLess(r_al - g_al, 40)

    # 2) Manual mode suppresses blue driving path ribbon cleanly
    st.enabled = False
    st.lat_active = False
    im_manual = renderer.render(st, {"page": 1, "theme": "dark", "hud_style": "ffsd", "center_mode": "bev"})
    self.assertEqual(im_manual.size, (HUD_W, HUD_H))

    # 3) Classic style fallback remains intact
    im_classic = renderer.render(st, {"page": 1, "theme": "dark", "hud_style": "classic", "center_mode": "bev"})
    self.assertEqual(im_classic.size, (HUD_W, HUD_H))
    self.assertIsNotNone(renderer.last_p1_zone_keys)

    # 4) Light theme + BSD ambient glow + C-ITS red stop toast
    st.enabled = True
    st.lat_active = True
    st.left_blindspot = True
    st.right_blindspot = True
    st.left_blinker = True
    st.cits_stop_active = True
    st.ts_red = True
    st.cits_stop_dist_m = 24.0
    im_light = renderer.render(st, {"page": 1, "theme": "light", "hud_style": "ffsd", "center_mode": "bev"})
    self.assertEqual(im_light.size, (HUD_W, HUD_H))

  def test_pedestrians_crosswalk_markings_and_ground_backprojection(self) -> None:
    from openpilot.selfdrive.controls.neokii.turzx_ffsd import (
      apply_ffsd_perception_to_state,
      project_bbox_foot_to_ground,
    )

    # Back-projection of a pedestrian bbox foot near lower-center road must yield valid forward meters
    pt = project_bbox_foot_to_ground(672.0, 480.0, 1344, 760)
    self.assertIsNotNone(pt)
    assert pt is not None
    self.assertGreater(pt[0], 5.0)
    self.assertLess(pt[0], 40.0)
    self.assertLess(abs(pt[1]), 2.0)

    renderer = TurzxHudRenderer()
    st = HudTelemetryState(car_name="KIA EV4")
    st.onroad = True
    st.v_kph = 0.0
    st.standstill = True
    st.tbt_active = True
    st.tbt_dir = "right"
    st.tbt_dist_m = 30
    st.tbt_label = "영종진광장로 · 우회전"
    st.tbt_next_dir = "dest"
    st.tbt_next_dist_m = 370
    st.ts_red = True
    st.ts_red_s = 18
    st.cits_stop_active = True
    st.cits_stop_dist_m = 9.5
    apply_ffsd_perception_to_state(st, {
      "double_yellow_left": True,
      "yellow_hatch": {"y_inner": -6.8, "y_outer": -9.0, "x_start": -1.5, "x_end": 50.0},
      "crosswalks": [{"x": 11.0, "len_m": 4.4, "y_min": -6.0, "y_max": 6.0}],
      "road_arrows": [{"x": 4.2, "y": 0.0, "dir": "straight"}, {"x": 4.2, "y": 3.45, "dir": "straight_right"}],
      "objects": [
        {"kind": "person", "x": 13.0, "y": -1.4, "facing": "right", "phase": 1, "alert": True},
        {"kind": "bicycle", "x": 15.0, "y": 3.6, "alert": False},
        {"kind": "cross_car", "x": 22.0, "y": 3.2, "facing": "left"},
      ],
    })
    im = renderer.render(st, {"page": 1, "theme": "dark", "hud_style": "ffsd", "center_mode": "bev"})
    self.assertEqual(im.size, (HUD_W, HUD_H))

  def test_real_carrotnavi_lane_arrows_osm_db_and_vision_tracker(self) -> None:
    import tempfile
    from pathlib import Path
    from openpilot.selfdrive.controls.neokii.ffsd_osm_map import FfsdOsmMapReader, write_osm_db
    from openpilot.selfdrive.controls.neokii.ffsd_perceptiond import (
      HIGHWAY_RESUME_KPH,
      HIGHWAY_SLEEP_KPH,
      ObjectTrackPool,
      THERMAL_PAUSE_C,
      THERMAL_RESUME_C,
    )
    from openpilot.selfdrive.controls.neokii.turzx_ffsd import _build_real_navi_road_arrows

    # 1) Safety guard hysteresis invariants
    self.assertGreater(THERMAL_PAUSE_C, THERMAL_RESUME_C)
    self.assertEqual(THERMAL_PAUSE_C, 68.0)
    self.assertGreater(HIGHWAY_SLEEP_KPH, HIGHWAY_RESUME_KPH)

    # 2) CarrotNavi v2 TMAP turn_info bitmask -> real 3D pavement arrows
    st = HudTelemetryState(car_name="KIA EV4")
    st.apply_navi_tbt({
      "lane_guidance": {
        "active": True,
        "count": 3,
        "recommended_lanes": [2, 3],
        "turn_info": [0x02, 0x08, 0x08 | 0x20],  # L, Straight, Straight+Right
        "direction_lanes": {"left": [1], "straight": [2, 3], "right": [3]},
      },
    })
    arrows = _build_real_navi_road_arrows(st, ego_cur=2, ego_tot=3)
    dirs_by_y = {round(a["y"], 1): a["dir"] for a in arrows}
    self.assertEqual(dirs_by_y.get(-3.5), "left")
    self.assertEqual(dirs_by_y.get(0.0), "straight")
    self.assertEqual(dirs_by_y.get(3.5), "straight_right")

    # 3) Offline Korea OSM SQLite roundtrip, spatial query, heading rotation & crosswalk extraction
    with tempfile.TemporaryDirectory() as td:
      db_p = str(Path(td) / "test_korea_roads.sqlite")
      # Real Yeongjongdo Gu-eup coordinates (~37.495, 126.582)
      roads = [
        (2, [(37.4940, 126.5820), (37.4965, 126.5820)]),            # N-S arterial
        (3, [(37.4955, 126.5800), (37.4955, 126.5840)]),            # E-W crossroad
        (1, [(37.4945, 126.5820), (37.4952, 126.5830), (37.4955, 126.5838)]),  # IC ramp
      ]
      cws = [(37.4952, 126.5820, 0)]  # ~22m north of ego (37.4950, 126.5820)
      stats = write_osm_db(db_p, roads, cws, meta={"region": "test_kr"})
      self.assertEqual(stats["roads"], 3)
      self.assertEqual(stats["crosswalks"], 1)

      reader = FfsdOsmMapReader(db_path=db_p)
      try:
        self.assertTrue(reader.is_loaded)
        q = reader.query_local(37.4950, 126.5820, heading_deg=0.0)
        self.assertTrue(q["loaded"])
        self.assertEqual(len(q["roads"]), 3)
        self.assertEqual(len(q["crosswalks"]), 1)
        self.assertGreater(q["crosswalks"][0]["x"], 15.0)
        self.assertLess(q["crosswalks"][0]["x"], 30.0)

        # Render full HUD using REAL OSM roads + REAL crosswalk + REAL TMAP arrows + Tracked pedestrian!
        st.onroad = True
        st.v_kph = 32.0
        st.set_kph = 60.0
        st.enabled = True
        st.lat_active = True
        st.long_active = True
        st.gps_valid = True
        st.gps_lat = 37.4950
        st.gps_lon = 126.5820
        st.gps_heading_deg = 0.0
        st.osm_map_loaded = True
        st.osm_roads = q["roads"]
        st.osm_crosswalks = q["crosswalks"]
        st.route_coords = [(37.4948, 126.5820), (37.4955, 126.5820), (37.4955, 126.5835)]

        tracker = ObjectTrackPool()
        tracker.update([{"kind": "person", "x": 20.5, "y": -2.2}], now_mono=10.0)
        tracked = tracker.update([{"kind": "person", "x": 20.4, "y": -1.6}], now_mono=10.25)
        self.assertEqual(len(tracked), 1)
        self.assertEqual(tracked[0]["facing"], "right")
        self.assertTrue(tracked[0]["alert"])
        st.ffsd_objects = tracked

        # Verify config flags normalize cleanly
        cfg = normalize_hud_config({"hud_style": "ffsd", "ffsd_osm_map": True, "ffsd_vision": True})
        self.assertTrue(cfg["ffsd_osm_map"])
        self.assertTrue(cfg["ffsd_vision"])

        im = TurzxHudRenderer().render(st, cfg)
        self.assertEqual(im.size, (HUD_W, HUD_H))
      finally:
        reader.close()

  def test_oncoming_radar_filtering_vision_promotion_and_render(self) -> None:
    from openpilot.selfdrive.controls.neokii.ffsd_perceptiond import ObjectTrackPool
    from openpilot.selfdrive.controls.neokii.turzx_hud import Ev4SideRadarTracker

    # 1) EV4 radar oncoming extraction rejects stationary poles (v_abs ~ 0) and accepts true oncoming (v_abs <= -2.8)
    trk = Ev4SideRadarTracker()
    now = 100.0
    # Ego 15 m/s (54 km/h):
    # - slot 0x3A5: stationary guardrail at d=25m, y=+3.5m -> v_rel = -15.0 (v_abs = 0.0 -> REJECT!)
    # - slot 0x3A6: oncoming car at d=32m, y=+3.6m (left) -> v_rel = -30.0 (v_abs = -15.0 -> ACCEPT!)
    # - slot 0x3A7: oncoming car in far opposite lane d=18m, y=+7.0m -> v_rel = -26.0 (v_abs = -11.0 -> ACCEPT!)
    trk._slots_3a5[0x3A5] = (25.0, 3.5, -15.0, 10, now)
    trk._slots_3a5[0x3A6] = (32.0, 3.6, -30.0, 10, now)
    trk._slots_3a5[0x3A7] = (18.0, 7.0, -26.0, 10, now)
    onc = trk.get_oncoming_vehicles(v_ego_ms=15.0, curvature=0.0, now_mono=now)
    self.assertEqual(len(onc), 2)
    self.assertAlmostEqual(onc[0]["d_rel"], 18.0)
    self.assertLess(onc[0]["y_right"], -6.0)
    self.assertAlmostEqual(onc[1]["d_rel"], 32.0)

    # 2) Vision tracker promotes fast-approaching left-side sedan/truck to oncoming_car/oncoming_truck
    pool = ObjectTrackPool()
    pool.update([{"kind": "truck", "x": 38.0, "y": -3.5}], now_mono=10.0, v_ego_ms=12.0)
    tr_out = pool.update([{"kind": "truck", "x": 31.5, "y": -3.5}], now_mono=10.25, v_ego_ms=12.0)
    self.assertEqual(len(tr_out), 1)
    self.assertEqual(tr_out[0]["kind"], "oncoming_truck")

    # 3) Full FFSD render with opposite lanes + oncoming front-facing car & truck
    st = HudTelemetryState(car_name="KIA EV4")
    st.onroad = True
    st.enabled = True
    st.lat_active = True
    st.long_active = True
    st.v_kph = 54.0
    st.set_kph = 60.0
    st.lane_left_yellow = True
    st.lane_current = 1
    st.lane_count = 2
    st.oncoming_vehicles = onc
    st.ffsd_objects = tr_out
    im = TurzxHudRenderer().render(st, {"page": 1, "theme": "dark", "hud_style": "ffsd", "center_mode": "bev"})
    self.assertEqual(im.size, (HUD_W, HUD_H))

  def test_lane_change_turn_arc_gap_and_full_detail_osm_lod(self) -> None:
    import tempfile
    from pathlib import Path
    from openpilot.selfdrive.controls.neokii.ffsd_osm_map import FfsdOsmMapReader, write_osm_db

    # 1) 0.005-deg full-detail DB + speed-adaptive LOD (alleys cls 6/7 shown at 30 km/h, hidden at 95 km/h)
    with tempfile.TemporaryDirectory() as td:
      db_p = str(Path(td) / "full_detail.sqlite")
      roads = [
        (1, [(37.4970, 127.0276), (37.4990, 127.0276)]),  # motorway
        (6, [(37.4978, 127.0270), (37.4978, 127.0282)]),  # residential alley
        (7, [(37.4981, 127.0271), (37.4981, 127.0280)]),  # living_street
      ]
      write_osm_db(db_p, roads, [], meta={"detail": "full"}, cell_deg=0.005)
      reader = FfsdOsmMapReader(db_path=db_p)
      try:
        q_city = reader.query_local(37.4979, 127.0276, 0.0, v_kph=30.0)
        q_hwy = reader.query_local(37.4979, 127.0276, 0.0, v_kph=95.0)
        self.assertEqual(len(q_city["roads"]), 3)
        self.assertEqual(len(q_hwy["roads"]), 1)
      finally:
        reader.close()

    # 2) Lane change S-curve + Gap seek yield/advance + Turn arcs (left/right/uturn) + Forward time gap
    renderer = TurzxHudRenderer()
    for mode in ("lc_left_open", "lc_right_yield", "turn_left", "turn_right", "turn_uturn"):
      st = HudTelemetryState(car_name="KIA EV4")
      st.onroad = True
      st.enabled = True
      st.lat_active = True
      st.long_active = True
      st.v_kph = 58.0
      st.set_kph = 80.0
      st.gap_bars = 2
      st.lead_present = True
      st.lead_d_rel = 26.0
      st.time_gap_s = 1.6
      st.lane_current = 2
      st.lane_count = 3
      if mode == "lc_left_open":
        st.lane_change_state = "laneChangeStarting"
        st.lane_change_dir = -1
        st.left_blinker = True
      elif mode == "lc_right_yield":
        st.lane_change_state = "preLaneChange"
        st.lane_change_dir = 1
        st.right_blinker = True
        st.right_blindspot = True
        st.atc_active = True
        st.atc_gap_seek_mode = "yield"
        st.side_vehicles = [{"side": 1, "d_rel": 8.0, "y_lane": -3.45, "v_kph": 62.0, "kind": "sedan"}]
      elif mode == "turn_left":
        st.tbt_active, st.tbt_dir, st.tbt_dist_m, st.tbt_label = True, "left", 55, "강남역 · 좌회전"
      elif mode == "turn_right":
        st.tbt_active, st.tbt_dir, st.tbt_dist_m, st.tbt_label = True, "right", 45, "영종진광장로 · 우회전"
      else:
        st.tbt_active, st.tbt_dir, st.tbt_dist_m, st.tbt_label = True, "uturn", 50, "유턴"
      im = renderer.render(st, {"page": 1, "theme": "dark", "hud_style": "ffsd", "center_mode": "bev"})
      self.assertEqual(im.size, (HUD_W, HUD_H))

  def test_classic_ports_infrastructure_safety_and_dirty_keys(self) -> None:
    renderer = TurzxHudRenderer()
    cfg_dark = {"page": 1, "theme": "dark", "hud_style": "ffsd", "center_mode": "bev"}

    # 1) Dirty-zone left_key must change when time_gap_s or batt_power_kw changes
    st = HudTelemetryState(car_name="KIA EV4")
    st.onroad = True
    st.enabled = True
    st.lat_active = True
    st.long_active = True
    st.gear = "D"
    st.v_kph = 70.0
    st.set_kph = 80.0
    st.lead_present = True
    st.lead_d_rel = 30.0
    st.time_gap_s = 1.6
    st.batt_power_kw = 12.0
    st.batt_dte_km = 340
    renderer.render(st, cfg_dark)
    lk1, rk1 = renderer.last_p1_zone_keys
    st.time_gap_s = 1.2
    renderer.render(st, cfg_dark)
    lk2, _ = renderer.last_p1_zone_keys
    self.assertNotEqual(lk1, lk2)
    st.batt_power_kw = -18.0
    renderer.render(st, cfg_dark)
    lk3, _ = renderer.last_p1_zone_keys
    self.assertNotEqual(lk2, lk3)
    st.batt_dte_km = 325
    renderer.render(st, cfg_dark)
    _, rk2 = renderer.last_p1_zone_keys
    self.assertNotEqual(rk1, rk2)

    # 2) Roundabout rotary_9 + IC fork + 3D tunnel + Hi-Pass tollgate + speed bump + EV4 CAN safety warnings
    for case in ("rotary", "fork", "toll_tunnel_bump", "can_fc", "can_solid", "can_slip"):
      s = HudTelemetryState(car_name="KIA EV4")
      s.onroad = True
      s.enabled = True
      s.lat_active = True
      s.long_active = True
      s.gear = "D"
      s.v_kph = 50.0
      s.set_kph = 70.0
      s.batt_power_kw = -10.5
      if case == "rotary":
        s.tbt_active, s.tbt_dir, s.tbt_dist_m, s.tbt_label = True, "rotary_9", 52, "회전교차로 · 9시 방향"
      elif case == "fork":
        s.tbt_active, s.tbt_dir, s.tbt_dist_m, s.tbt_label = True, "fork_right", 160, "판교IC · 우측 분기"
      elif case == "toll_tunnel_bump":
        s.adasis_tunnel_active = True
        s.adasis_toll_active = True
        s.adasis_bump_dist_m = 22
      elif case == "can_fc":
        s.right_blinker = True
        s.front_right_blocking = True
        s.front_right_dist_m = 3.2
      elif case == "can_solid":
        s.left_blinker = True
        s.lane_left_solid = True
        s.lane_left_yellow = True
      else:
        s.chassis_slip_active = True
        s.tsr_sensor_blocked = True
        s.cam_type = 75
        s.cam_limit_kph = 60
        s.cam_dist_m = 55
        s.cam_rear_passed = True
      im = renderer.render(s, cfg_dark)
      self.assertEqual(im.size, (HUD_W, HUD_H))

  def test_osm_map_matching_snap_and_corridor_tracer(self) -> None:
    import tempfile
    from pathlib import Path
    from openpilot.selfdrive.controls.neokii.ffsd_osm_map import FfsdOsmMapReader, write_osm_db

    with tempfile.TemporaryDirectory() as td:
      db_p = str(Path(td) / "snap_test.sqlite")
      # Split N-S arterial + E-W cross street at (37.4980, 127.0276)
      roads = [
        (2, [(37.4965, 127.0276), (37.4980, 127.0276)]),
        (2, [(37.4980, 127.0276), (37.4998, 127.0276)]),
        (3, [(37.4980, 127.0255), (37.4980, 127.0276), (37.4980, 127.0298)]),
      ]
      write_osm_db(db_p, roads, [], meta={"detail": "full"}, cell_deg=0.005)
      reader = FfsdOsmMapReader(db_path=db_p)
      try:
        # 6m east GPS drift + 12 deg heading drift -> must snap cleanly back onto lon=127.0276 & align near 0 deg
        drifted_lon = 127.0276 + 6.0 / (111320.0 * 0.7934)
        q = reader.query_local(37.4972, drifted_lon, heading_deg=12.0, v_kph=50.0, snap=True)
        self.assertTrue(q["snapped"])
        self.assertAlmostEqual(q["snap_lon"], 127.0276, places=5)
        self.assertLess(abs(q["snap_hdg"]), 3.5)

        # Trace straight corridor across split way boundary & trace left turn onto E-W cross street
        corr_s = reader.trace_road_corridor(37.4972, drifted_lon, 5.0, forward_m=240.0, backward_m=60.0)
        self.assertGreaterEqual(len(corr_s), 3)
        self.assertGreater(corr_s[-1][0], 37.4985)

        corr_l = reader.trace_road_corridor(37.4972, drifted_lon, 5.0, forward_m=240.0, backward_m=60.0, turn_dir="left", turn_at_m=40.0)
        self.assertGreaterEqual(len(corr_l), 3)
        self.assertLess(corr_l[-1][1], 127.0270)
      finally:
        reader.close()


  def test_ffsd_nda_stock_navi_prnd_tpms_and_c4_dock(self) -> None:
    cfg_dock = normalize_hud_config({"hud_style": "ffsd", "ffsd_telemetry_dock": True})
    self.assertTrue(cfg_dock["ffsd_telemetry_dock"])
    renderer = TurzxHudRenderer()
    st = HudTelemetryState(car_name="KIA EV4")
    st.onroad = True
    st.enabled = True
    st.lat_active = True
    st.long_active = True
    st.gear = "D"
    st.v_kph = 86.0
    st.set_kph = 100.0
    st.navi_active = 1
    st.is_nda2 = True
    st.adasis_available = True
    st.tpms_enabled = True
    st.tpms_fl = st.tpms_fr = 36.0
    st.tpms_rl = st.tpms_rr = 35.0
    st.cpu_pct = 29.0
    st.mem_pct = 44.0
    st.max_temp_c = 54.0
    st.aux_12v = 14.3
    im1 = renderer.render(st, cfg_dock)
    self.assertEqual(im1.size, (HUD_W, HUD_H))
    _, rk_hw1 = renderer.last_p1_zone_keys
    st.cpu_pct = 78.0
    st.max_temp_c = 74.0
    im2 = renderer.render(st, cfg_dock)
    self.assertEqual(im2.size, (HUD_W, HUD_H))
    _, rk_hw2 = renderer.last_p1_zone_keys
    self.assertNotEqual(rk_hw1, rk_hw2)
    # Also verify dock-off mode renders cleanly
    im_off = renderer.render(st, {**cfg_dock, "ffsd_telemetry_dock": False})
    self.assertEqual(im_off.size, (HUD_W, HUD_H))

  def test_osm_schema_v2_rich_oneway_buildings_bridges_and_2x_ssaa_render(self) -> None:
    import tempfile
    from pathlib import Path
    from openpilot.selfdrive.controls.neokii.ffsd_osm_map import (
      FfsdOsmMapReader,
      LABEL_IC,
      LABEL_STATION,
      POLY_BUILDING,
      POLY_PARK,
      POLY_RIVER_LINE,
      POLY_WATER,
      pack_road_flags,
      write_osm_db,
    )

    with tempfile.TemporaryDirectory() as td:
      db_p = str(Path(td) / "rich_v2.sqlite")
      # Dual carriageway: NB oneway=1 on lon=127.0280, SB oneway=1 on lon=127.0277 (only 26m apart!)
      f_nb = pack_road_flags(oneway=1, lanes=4, bridge=False, tunnel=False)
      f_sb = pack_road_flags(oneway=1, lanes=4, bridge=False, tunnel=False)
      f_br = pack_road_flags(oneway=0, lanes=2, bridge=True, tunnel=False)
      roads = [
        (1, f_nb, 0, "경부고속도로", [(37.4960, 127.0280), (37.5005, 127.0280)]),
        (1, f_sb, 0, "경부고속도로", [(37.5005, 127.0277), (37.4960, 127.0277)]),  # North->South!
        (2, f_br, 1, "테헤란로", [(37.4982, 127.0260), (37.4982, 127.0300)]),      # Elevated bridge!
      ]
      polygons = [
        (POLY_PARK, 0, [(37.4983, 127.0284), (37.4983, 127.0292), (37.4991, 127.0292), (37.4991, 127.0284)]),
        (POLY_WATER, 0, [(37.4988, 127.0264), (37.4988, 127.0273), (37.4995, 127.0273), (37.4995, 127.0264)]),
        (POLY_RIVER_LINE, 18, [(37.4994, 127.0255), (37.4994, 127.0305)]),
        (POLY_BUILDING, 28, [(37.4976, 127.0283), (37.4976, 127.0287), (37.4980, 127.0287), (37.4980, 127.0283)]),
      ]
      labels = [
        (LABEL_IC, 37.4982, 127.0280, "양재IC"),
        (LABEL_STATION, 37.4979, 127.0286, "강남역"),
      ]
      write_osm_db(db_p, roads, [], polygons=polygons, labels=labels, meta={"detail": "rich"}, cell_deg=0.005)
      reader = FfsdOsmMapReader(db_path=db_p)
      try:
        # Heading NORTH (0 deg) slightly closer to SB carriageway (127.02775) MUST reject SB oneway and snap to NB (127.0280)!
        # Wait: dist from 127.02782 to NB(127.0280) is ~15.8m (<18m), to SB(127.0277) is ~10.6m
        q = reader.query_local(37.4972, 127.02782, heading_deg=2.0, v_kph=45.0, snap=True)
        self.assertTrue(q["snapped"])
        self.assertAlmostEqual(q["snap_lon"], 127.0280, places=4)
        self.assertGreaterEqual(len(q["roads"]), 3)
        self.assertTrue(any(r.get("bridge") and r.get("layer") == 1 for r in q["roads"]))
        self.assertEqual(len(q["parks"]), 1)
        self.assertEqual(len(q["water"]), 2)
        self.assertEqual(len(q["buildings"]), 1)
        self.assertEqual(q["buildings"][0]["h_m"], 28)
        self.assertGreaterEqual(len(q["labels"]), 2)

        # Render both Dark & Light themes at 2x SSAA with all rich layers populated
        renderer = TurzxHudRenderer()
        st = HudTelemetryState(car_name="KIA EV4")
        st.onroad = True
        st.enabled = True
        st.lat_active = True
        st.long_active = True
        st.v_kph = 45.0
        st.set_kph = 60.0
        st.gps_valid = True
        st.gps_lat = 37.4972
        st.gps_lon = 127.02782
        st.gps_heading_deg = 2.0
        st.osm_map_loaded = True
        st.osm_roads = q["roads"]
        st.osm_water = q["water"]
        st.osm_parks = q["parks"]
        st.osm_buildings = q["buildings"]
        st.osm_labels = q["labels"]
        st.osm_snap_pose = (q["snap_lat"], q["snap_lon"], q["snap_hdg"])
        st.route_coords = [(37.4962, 127.0280), (37.4982, 127.0280), (37.5002, 127.0280)]

        for th in ("dark", "light"):
          cfg = normalize_hud_config({"hud_style": "ffsd", "theme": th, "ffsd_telemetry_dock": True})
          im = renderer.render(st, cfg)
          self.assertEqual(im.size, (HUD_W, HUD_H))
      finally:
        reader.close()

  def test_qa_no_wrong_way_or_offroad_side_vehicles_and_close_lead_clearance(self) -> None:
    """Strict QA regression test:
    1) Rear-facing side=-1 cars MUST be rejected when ego is in Lane 1 or next to yellow centerline (no wrong-way!).
    2) Stray side=+1 cars MUST be rejected when ego is in rightmost lane (no sidewalk driving!).
    3) Stopped bumper-to-bumper lead car (4.5m) + tunnel chip + Hi-Pass + 4-lamp LED signal render cleanly.
    """
    from PIL import ImageChops
    renderer = TurzxHudRenderer()
    cfg = normalize_hud_config({"hud_style": "ffsd", "theme": "dark", "ffsd_telemetry_dock": True})

    # Case 1: Lane 1/3 with double yellow centerline on left -> injecting a stray side=-1 car MUST produce IDENTICAL image to no left car!
    st_clean = HudTelemetryState(car_name="KIA EV4")
    st_clean.onroad = st_clean.enabled = st_clean.lat_active = st_clean.long_active = True
    st_clean.v_kph = 45.0
    st_clean.set_kph = 60.0
    st_clean.lane_current = 1
    st_clean.lane_count = 3
    st_clean.lane_left_yellow = True
    st_clean.ffsd_double_yellow_left = True
    st_clean.side_vehicles = [{"side": 1, "d_rel": 18.0, "y_lane": -3.45, "v_kph": 42.0, "kind": "sedan"}]
    im_clean = renderer.render(st_clean, cfg)

    st_wrongway = HudTelemetryState(car_name="KIA EV4")
    st_wrongway.onroad = st_wrongway.enabled = st_wrongway.lat_active = st_wrongway.long_active = True
    st_wrongway.v_kph = 45.0
    st_wrongway.set_kph = 60.0
    st_wrongway.lane_current = 1
    st_wrongway.lane_count = 3
    st_wrongway.lane_left_yellow = True
    st_wrongway.ffsd_double_yellow_left = True
    st_wrongway.side_vehicles = [
      {"side": -1, "d_rel": 16.0, "y_lane": 3.45, "v_kph": 50.0, "kind": "sedan"},  # MUST be rejected!
      {"side": 1, "d_rel": 18.0, "y_lane": -3.45, "v_kph": 42.0, "kind": "sedan"},
    ]
    im_wrongway = renderer.render(st_wrongway, cfg)
    diff_ww = ImageChops.difference(im_clean, im_wrongway).getbbox()
    self.assertIsNone(diff_ww, "Stray side=-1 rear-facing car rendered across yellow centerline (wrong-way)!")

    # Case 2: Rightmost Lane 3/3 -> injecting a stray side=+1 car off the right road edge MUST be rejected!
    st_r_clean = HudTelemetryState(car_name="KIA EV4")
    st_r_clean.onroad = st_r_clean.enabled = st_r_clean.lat_active = st_r_clean.long_active = True
    st_r_clean.v_kph = 50.0
    st_r_clean.set_kph = 60.0
    st_r_clean.lane_current = 3
    st_r_clean.lane_count = 3
    st_r_clean.side_vehicles = [{"side": -1, "d_rel": 18.0, "y_lane": 3.45, "v_kph": 52.0, "kind": "sedan"}]
    im_r_clean = renderer.render(st_r_clean, cfg)

    st_r_offroad = HudTelemetryState(car_name="KIA EV4")
    st_r_offroad.onroad = st_r_offroad.enabled = st_r_offroad.lat_active = st_r_offroad.long_active = True
    st_r_offroad.v_kph = 50.0
    st_r_offroad.set_kph = 60.0
    st_r_offroad.lane_current = 3
    st_r_offroad.lane_count = 3
    st_r_offroad.side_vehicles = [
      {"side": -1, "d_rel": 18.0, "y_lane": 3.45, "v_kph": 52.0, "kind": "sedan"},
      {"side": 1, "d_rel": 16.0, "y_lane": -3.45, "v_kph": 48.0, "kind": "sedan"},  # MUST be rejected!
    ]
    im_r_offroad = renderer.render(st_r_offroad, cfg)
    diff_off = ImageChops.difference(im_r_clean, im_r_offroad).getbbox()
    self.assertIsNone(diff_off, "Stray side=+1 car rendered off-road beyond rightmost Lane 3/3!")

    # Case 3: Genuine oncoming front-facing car left of yellow centerline IS rendered!
    st_onc = HudTelemetryState(car_name="KIA EV4")
    st_onc.onroad = st_onc.enabled = st_onc.lat_active = st_onc.long_active = True
    st_onc.v_kph = 45.0
    st_onc.set_kph = 60.0
    st_onc.lane_current = 1
    st_onc.lane_count = 3
    st_onc.lane_left_yellow = True
    st_onc.ffsd_double_yellow_left = True
    st_onc.side_vehicles = [{"side": 1, "d_rel": 18.0, "y_lane": -3.45, "v_kph": 42.0, "kind": "sedan"}]
    st_onc.oncoming_vehicles = [{"d_rel": 20.0, "y_right": -3.55, "v_kph": 52.0, "kind": "oncoming_car"}]
    im_onc = renderer.render(st_onc, cfg)
    self.assertIsNotNone(ImageChops.difference(im_clean, im_onc).getbbox())

    # Case 4: Close stopped lead car (4.5m) + tunnel chip + Hi-Pass + 4-lamp LED signal + TPMS/12V low
    st_combo = HudTelemetryState(car_name="KIA EV4")
    st_combo.onroad = st_combo.enabled = st_combo.lat_active = st_combo.long_active = True
    st_combo.standstill = True
    st_combo.v_kph = 0.0
    st_combo.set_kph = 60.0
    st_combo.lead_present = True
    st_combo.lead_d_rel = 4.5
    st_combo.adasis_tunnel_active = True
    st_combo.adasis_toll_active = True
    st_combo.ts_red = True
    st_combo.ts_left = True
    st_combo.ts_red_s = 12
    st_combo.ts_distance = 12
    st_combo.tpms_enabled = True
    st_combo.tpms_rr = 28.0
    st_combo.aux_12v = 11.4
    im_combo = renderer.render(st_combo, cfg)
    self.assertEqual(im_combo.size, (HUD_W, HUD_H))

  def test_real_car_5stage_map_matcher_failover_freeze_dr_sticky_and_adasis(self) -> None:
    """Verify all 5 stages of RealCarMapMatcher:
    1) EV4 CAN -> comma 4 u-blox failover + 55m multipath spike rejection
    2) Standstill (<0.8 km/h) heading freeze against noisy GPS bearings
    3) 100% GPS blackout tunnel dead-reckoning using wheel speed + curvature
    4) Sticky Road Lock + ADASIS highway/tunnel layer weighting + TMAP route prior
    5) HudTelemetryState.update_from_messages(gps_ext=...) ingestion
    """
    import tempfile
    from pathlib import Path
    from types import SimpleNamespace
    from openpilot.selfdrive.controls.neokii.ffsd_osm_map import (
      FfsdOsmMapReader,
      RealCarMapMatcher,
      pack_road_flags,
      write_osm_db,
    )

    with tempfile.TemporaryDirectory() as td:
      db_p = str(Path(td) / "matcher_5stage.sqlite")
      f_hw = pack_road_flags(oneway=1, lanes=4, bridge=False, tunnel=False)
      f_local = pack_road_flags(oneway=0, lanes=1, bridge=False, tunnel=False)
      f_tun = pack_road_flags(oneway=1, lanes=2, bridge=False, tunnel=True)
      f_br = pack_road_flags(oneway=1, lanes=4, bridge=True, tunnel=False)
      # Parallel corridor:
      #  - Expressway NB at lon=127.0280 (cls=1, surface)
      #  - Underground tunnel NB directly underneath at lon=127.0280 (cls=2, layer=-1, tunnel=True)
      #  - Local frontage street 10m east at lon=127.028113 (cls=6)
      #  - Overpass bridge at lat 37.5000..37.5040 (cls=1, layer=1, bridge=True)
      roads = [
        (1, f_hw, 0, "경부고속도로", [(37.4950, 127.0280), (37.5000, 127.0280)]),
        (2, f_tun, -1, "서초지하차도", [(37.4950, 127.0280), (37.5020, 127.0280)]),
        (6, f_local, 0, "측도", [(37.4950, 127.028113), (37.5000, 127.028113)]),
        (1, f_br, 1, "경부고가", [(37.5000, 127.0280), (37.5040, 127.0280)]),
      ]
      write_osm_db(db_p, roads, [], meta={"detail": "rich"}, cell_deg=0.005)
      reader = FfsdOsmMapReader(db_path=db_p)
      try:
        matcher = RealCarMapMatcher(reader)
        # Stage 1 & 4: Lock onto surface expressway (not underground tunnel, not frontage road!)
        r1 = matcher.update(
          now_mono=10.0, v_kph=80.0, curvature=0.0,
          ev4_gps_valid=True, ev4_lat=37.4960, ev4_lon=127.0280, ev4_hdg_deg=0.0,
          adasis_road_type="고속도로", adasis_tunnel_active=False,
        )
        self.assertTrue(r1["matched"])
        self.assertEqual(r1["source"], "ev4_can")
        self.assertEqual(r1["road_name"], "경부고속도로")

        # Stage 1 failover: EV4 CAN freezes -> falls over cleanly to comma 4 gpsLocationExternal!
        # Even when u-blox drifts 7m east (closer to local frontage road), Sticky Lock + ADASIS keep it on 경부고속도로!
        r2 = matcher.update(
          now_mono=10.2, v_kph=80.0, curvature=0.0,
          ev4_gps_valid=True, ev4_gps_frozen=True, ev4_lat=37.4960, ev4_lon=127.0280, ev4_hdg_deg=0.0,
          ext_gps_valid=True, ext_lat=37.49604, ext_lon=127.02809, ext_hdg_deg=3.0, ext_accuracy_m=14.0,
          adasis_road_type="고속도로", adasis_tunnel_active=False,
        )
        self.assertTrue(r2["matched"])
        self.assertEqual(r2["source"], "ublox_ext")
        self.assertEqual(r2["road_name"], "경부고속도로")

        # Stage 1 multipath spike: single-frame 55m jump east MUST be rejected!
        r_spike = matcher.update(
          now_mono=10.4, v_kph=80.0, curvature=0.0,
          ev4_gps_valid=False,
          ext_gps_valid=True, ext_lat=37.49608, ext_lon=127.02870, ext_hdg_deg=0.0, ext_accuracy_m=12.0,
          adasis_road_type="고속도로", adasis_tunnel_active=False,
        )
        self.assertLess(abs(r_spike["lon"] - 127.0280), 0.00015)

        # Stage 2: Standstill heading freeze (v_kph=0.0, wild 140 deg GPS bearing jitter -> stays near 0 deg!)
        r_stop = matcher.update(
          now_mono=11.0, v_kph=0.0, curvature=0.0,
          ev4_gps_valid=True, ev4_lat=r2["lat"], ev4_lon=127.0280, ev4_hdg_deg=142.0,
          adasis_road_type="고속도로", adasis_tunnel_active=False,
        )
        self.assertLess(abs(((r_stop["hdg_deg"] + 180.0) % 360.0) - 180.0), 4.0)

        # Stage 3 + Stage 4 Tunnel DR: enter tunnel, cut 100% GPS, drive 3s at 72 km/h (20 m/s -> 60m north)!
        start_lat = r_stop["lat"]
        t_cur = 11.0
        r_dr = r_stop
        for _ in range(30):
          t_cur += 0.1
          r_dr = matcher.update(
            now_mono=t_cur, v_kph=72.0, curvature=0.0,
            ev4_gps_valid=False, ext_gps_valid=False,
            adasis_road_type="고속도로", adasis_tunnel_active=True,
          )
        self.assertEqual(r_dr["mode"], "dr_tunnel")
        self.assertEqual(r_dr["source"], "dr")
        self.assertGreater(r_dr["dr_m"], 55.0)
        moved_m = (r_dr["lat"] - start_lat) * 110540.0
        self.assertGreater(moved_m, 50.0)
        self.assertLess(moved_m, 70.0)

        # Stage 4 Tunnel vs Surface layer selection when ADASIS reports tunnel_active=True on fresh fix
        matcher.reset()
        r_tun = matcher.update(
          now_mono=20.0, v_kph=60.0, curvature=0.0,
          ev4_gps_valid=True, ev4_lat=37.4970, ev4_lon=127.0280, ev4_hdg_deg=0.0,
          adasis_road_type="간선도로", adasis_tunnel_active=True,
        )
        self.assertEqual(r_tun["road_name"], "서초지하차도")
        self.assertTrue(r_tun["in_tunnel"])

        # Stage 5: Verify HudTelemetryState.update_from_messages(gps_ext=...) ingests u-blox fix
        st_u = HudTelemetryState(car_name="KIA EV4")
        fake_gps = SimpleNamespace(
          latitude=37.4979, longitude=127.0276, bearingDeg=339.0,
          horizontalAccuracy=4.2, hasFix=True, flags=1,
        )
        st_u.update_from_messages(onroad=True, gps_ext=fake_gps, now_mono=100.0)
        self.assertTrue(st_u.ext_gps_valid)
        self.assertAlmostEqual(st_u.ext_gps_lat, 37.4979, places=4)
        self.assertAlmostEqual(st_u.ext_gps_accuracy_m, 4.2, places=1)
      finally:
        reader.close()

  def test_polish_2x_ssaa_korean_signs_sprites_zoom_and_dashboard_status(self) -> None:
    """Verify A-1..A-5 graphic polish + B-1 dynamic junction zoom + B-2 web status block."""
    from openpilot.selfdrive.controls.neokii.turzx_ffsd import (
      _make_cross_car_sprite,
      _make_cyclist_sprite,
      _make_korean_safety_sign,
      _make_pedestrian_sprite,
    )
    from openpilot.selfdrive.controls.neokii.turzx_hud import TurzxHudController

    renderer = TurzxHudRenderer()
    # 1) All 4 dedicated Korean road-safety signs generate valid transparent 82x82 RGBA icons
    for kind in ("bump", "icy", "fog", "school"):
      icon = _make_korean_safety_sign(renderer, kind, size=82)
      self.assertEqual(icon.size, (82, 82))
      self.assertEqual(icon.mode, "RGBA")
      # Ensure non-empty center pixels and transparent corners
      self.assertGreater(icon.getpixel((41, 41))[3], 180)
      self.assertEqual(icon.getpixel((0, 0))[3], 0)

    # 2) Sculpted 3D VRU & crossing-car sprites render cleanly in Dark & Light
    for th in ("dark", "light"):
      self.assertEqual(_make_pedestrian_sprite("right", 0, False, th).mode, "RGBA")
      self.assertEqual(_make_pedestrian_sprite("left", 1, True, th).mode, "RGBA")
      self.assertEqual(_make_cyclist_sprite(False, th).mode, "RGBA")
      self.assertEqual(_make_cyclist_sprite(True, th).mode, "RGBA")
      c_r = _make_cross_car_sprite("right", th)
      c_l = _make_cross_car_sprite("left", th)
      self.assertEqual(c_r.mode, "RGBA")
      self.assertEqual(c_l.mode, "RGBA")
      self.assertNotEqual(c_r.tobytes(), c_l.tobytes())

    # 3) Full 2x SSAA stage + dynamic TBT junction zoom + Light-mode card elevation + school/icy/fog/bump signs
    for theme, warn_cfg in (
      ("dark", {"speed_bump_active": True, "tbt_dist_m": 45, "tbt_dir": "left"}),
      ("light", {"school_zone_active": True, "tbt_dist_m": 55, "tbt_dir": "rotary_9"}),
      ("dark", {"slip_warning": True, "tbt_dist_m": 120, "tbt_dir": "fork_right"}),
      ("light", {"fog_warning": True, "tbt_dist_m": 320, "tbt_dir": "straight"}),
    ):
      st = HudTelemetryState(car_name="KIA EV4")
      st.onroad = True
      st.enabled = True
      st.lat_active = True
      st.long_active = True
      st.gear = "D"
      st.v_kph = 48.0
      st.set_kph = 60.0
      st.lead_present = True
      st.lead_radar = True
      st.lead_d_rel = 18.0
      st.time_gap_s = 1.1
      st.tbt_active = True
      st.tbt_dir = warn_cfg["tbt_dir"]
      st.tbt_dist_m = warn_cfg["tbt_dist_m"]
      st.tbt_label = "강남역 사거리"
      if warn_cfg.get("speed_bump_active"):
        st.adasis_bump_dist_m = 65.0
      if warn_cfg.get("school_zone_active"):
        st.tsr_school_zone = True
        st.road_limit_kph = 30
      if warn_cfg.get("slip_warning"):
        st.tsr_icy_warn = True
      if warn_cfg.get("fog_warning"):
        st.tsr_weather_label = "안개주의"
      st.ffsd_objects = [
        {"kind": "pedestrian", "x": 20.0, "y": -2.1, "facing": "right"},
        {"kind": "bicycle", "x": 24.0, "y": 2.4},
        {"kind": "cross_car", "x": 30.0, "y": 1.2, "facing": "left"},
      ]
      im = renderer.render(st, {"page": 1, "theme": theme, "hud_style": "ffsd", "center_mode": "bev"})
      self.assertEqual(im.size, (HUD_W, HUD_H))

    # 4) Comma 4 web dashboard get_status()["ffsd"] diagnostic block
    import tempfile

    class _DummyParams:
      def __init__(self) -> None:
        self._d: dict[str, Any] = {}
      def get(self, k: str, encoding: str | None = None) -> Any:
        return self._d.get(k)
      def get_bool(self, k: str) -> bool:
        return bool(self._d.get(k, False))
      def put(self, k: str, v: Any) -> None:
        self._d[k] = v

    with tempfile.TemporaryDirectory() as td:
      ctrl = TurzxHudController(conf_path=td, params=_DummyParams())
      try:
        ctrl.telemetry.osm_match_mode = "gps_lock"
        ctrl.telemetry.osm_match_source = "ev4_can"
        ctrl.telemetry.osm_match_road_name = "강남대로"
        ctrl.telemetry.osm_match_dist_m = 0.6
        ctrl.telemetry.ffsd_vision_state = "active"
        ctrl.telemetry.lead_present = True
        ctrl.telemetry.lead_radar = True
        st_dict = ctrl.get_status()
        self.assertIn("ffsd", st_dict)
        ff = st_dict["ffsd"]
        self.assertEqual(ff["gps_match_mode"], "gps_lock")
        self.assertEqual(ff["gps_match_source"], "ev4_can")
        self.assertEqual(ff["gps_match_road"], "강남대로")
        self.assertEqual(ff["lead_source"], "R")
        self.assertEqual(ff["vision_state"], "active")
      finally:
        if getattr(ctrl, "_osm_reader", None) is not None:
          ctrl._osm_reader.close()

  def test_3source_hipass_lane_camera_tmap_can_fusion_and_render(self) -> None:
    """Verify all 3 Hi-Pass lane sources (Camera Blue Carpet + TMAP etc_info + EV4 CAN 0x362) & 4 HUD states."""
    from PIL import Image, ImageDraw
    from openpilot.selfdrive.controls.neokii.carrot_navi_v2 import extract_v2_lane_guidance
    from openpilot.selfdrive.controls.neokii.ffsd_perceptiond import (
      HiPassBlueLaneTracker,
      detect_hipass_blue_lanes,
    )
    from openpilot.selfdrive.controls.neokii.turzx_ffsd import (
      apply_ffsd_perception_to_state,
      project_bbox_foot_to_ground,
      project_ground_to_camera_px,
      resolve_hipass_lane_status,
    )

    # 1) Exact inverse round-trip: ground (x, y) -> camera (u, v) -> ground (x, y)
    for gx, gy in ((10.0, 0.0), (16.5, -3.45), (22.0, 3.45)):
      uv = project_ground_to_camera_px(gx, gy, 1344, 760)
      self.assertIsNotNone(uv)
      back = project_bbox_foot_to_ground(uv[0], uv[1], 1344, 760)
      self.assertIsNotNone(back)
      self.assertAlmostEqual(back[0], gx, places=2)
      self.assertAlmostEqual(back[1], gy, places=2)

    # Helper: synthesize a 1344x760 forward road camera image with grey asphalt & blue Hi-Pass carpet in chosen lane
    def _synth_road_cam(blue_lane_y: float | None) -> Image.Image:
      img = Image.new("RGB", (1344, 760), (74, 78, 84))
      dr = ImageDraw.Draw(img)
      if blue_lane_y is not None:
        poly = []
        for xm in (6.5, 10.0, 16.0, 27.0):
          p = project_ground_to_camera_px(xm, blue_lane_y - 1.15, 1344, 760)
          if p:
            poly.append(p)
        for xm in (27.0, 16.0, 10.0, 6.5):
          p = project_ground_to_camera_px(xm, blue_lane_y + 1.15, 1344, 760)
          if p:
            poly.append(p)
        if len(poly) >= 4:
          dr.polygon(poly, fill=(24, 118, 226))
      return img

    # 2) Source 1: Forward camera blue carpet detection on ego, left, right, and plain asphalt
    raw_ego = detect_hipass_blue_lanes(_synth_road_cam(0.0))
    self.assertTrue(raw_ego["active"])
    self.assertGreater(raw_ego["ego_score"], 0.65)
    self.assertLess(raw_ego["left_score"], 0.05)
    self.assertLess(raw_ego["right_score"], 0.05)

    raw_left = detect_hipass_blue_lanes(_synth_road_cam(-3.45))
    self.assertGreater(raw_left["left_score"], 0.65)
    self.assertLess(raw_left["ego_score"], 0.05)

    raw_right = detect_hipass_blue_lanes(_synth_road_cam(3.45))
    self.assertGreater(raw_right["right_score"], 0.65)
    self.assertLess(raw_right["ego_score"], 0.05)

    raw_none = detect_hipass_blue_lanes(_synth_road_cam(None))
    self.assertEqual(raw_none["ego_score"], 0.0)
    self.assertEqual(raw_none["left_score"], 0.0)
    self.assertEqual(raw_none["right_score"], 0.0)

    hp_trk = HiPassBlueLaneTracker()
    sm_ego = hp_trk.update(raw_ego, 10.0)
    self.assertTrue(sm_ego["ego"])
    self.assertFalse(sm_ego["left"])

    # 3) Source 2: CarrotNavi v2 TMAP etc_info Hi-Pass bit parsing -> HudTelemetryState.apply_navi_tbt
    lg = extract_v2_lane_guidance({
      "count": 4,
      "current_lane": 3,
      "turn_info": [0x08, 0x08, 0x08, 0x08],
      "available": [0x08, 0x08, 0x08, 0x08],
      "etc_info": [0x84, 0x84, 0x00, 0x00],  # lanes 1 & 2 have Hi-Pass + recommended bits
    })
    self.assertEqual(lg["hipass_lanes"], [1, 2])
    self.assertEqual(lg["recommended_lanes"], [1, 2])

    # 4) Strict tollgate gate: outside tollgate, blue bus lane MUST NOT trigger Hi-Pass!
    st = HudTelemetryState(car_name="KIA EV4")
    st.onroad = True
    st.enabled = True
    st.lat_active = True
    st.long_active = True
    st.gear = "D"
    st.v_kph = 75.0
    st.lane_current = 1
    st.lane_count = 4
    st.lane_left_blue = True
    st.lane_right_blue = True
    st.adasis_toll_active = False
    self.assertFalse(resolve_hipass_lane_status(st)["active"])

    # 5) Inside tollgate with ALL 3 sources fused:
    #    (a) Night/rain TMAP-only: ego in lane 3, Hi-Pass in lanes [1, 2] -> state == "left"
    st.adasis_toll_active = True
    st.v_kph = 45.0
    st.lane_current = 3
    st.lane_count = 4
    st.lane_left_blue = False
    st.lane_right_blue = False
    st.apply_navi_tbt({"lane_guidance": lg})
    res_tmap_left = resolve_hipass_lane_status(st)
    self.assertEqual(res_tmap_left["state"], "left")
    self.assertEqual(res_tmap_left["carpet_offsets"], (-1,))
    self.assertIn("TMAP", res_tmap_left["sources"])

    #    (b) Toll plaza camera override: even if TMAP says left, camera blue carpet in ego wins (3.0 > 2.0)!
    apply_ffsd_perception_to_state(st, {"hipass_cam": sm_ego})
    res_cam_ego = resolve_hipass_lane_status(st)
    self.assertEqual(res_cam_ego["state"], "ego")
    self.assertIn("CAM", res_cam_ego["sources"])

    #    (c) All 3 sources agreeing (CAM + TMAP + CAN)
    st.lane_current = 2
    st.lane_left_blue = True
    st.lane_right_blue = True
    res_all3 = resolve_hipass_lane_status(st)
    self.assertEqual(res_all3["state"], "ego")
    self.assertEqual(set(res_all3["sources"]), {"CAM", "TMAP", "CAN"})

    #    (d) Unconfirmed approach (tollgate active, no source confirmed yet -> honest "approach", no carpet!)
    st_app = HudTelemetryState(car_name="KIA EV4")
    st_app.onroad = True
    st_app.enabled = True
    st_app.lat_active = True
    st_app.adasis_toll_active = True
    st_app.v_kph = 42.0
    st_app.lane_current = 2
    st_app.lane_count = 3
    res_app = resolve_hipass_lane_status(st_app)
    self.assertTrue(res_app["active"])
    self.assertEqual(res_app["state"], "approach")
    self.assertEqual(res_app["carpet_offsets"], ())

    #    (e) Render all 4 Hi-Pass states cleanly in Dark & Light modes
    renderer = TurzxHudRenderer()
    for mode_s in ("approach", "ego", "left", "right"):
      st_r = HudTelemetryState(car_name="KIA EV4")
      st_r.onroad = True
      st_r.enabled = True
      st_r.lat_active = True
      st_r.long_active = True
      st_r.gear = "D"
      st_r.v_kph = 48.0
      st_r.set_kph = 60.0
      st_r.lane_current = 2
      st_r.lane_count = 3
      st_r.adasis_toll_active = True
      if mode_s == "ego":
        st_r.ffsd_hipass_cam = {"active": True, "ego": True, "left": False, "right": False}
      elif mode_s == "left":
        st_r.ffsd_hipass_cam = {"active": True, "ego": False, "left": True, "right": False}
      elif mode_s == "right":
        st_r.ffsd_hipass_cam = {"active": True, "ego": False, "left": False, "right": True}
      for th in ("dark", "light"):
        im = renderer.render(st_r, {"page": 1, "theme": th, "hud_style": "ffsd", "center_mode": "bev"})
        self.assertEqual(im.size, (HUD_W, HUD_H))

  def test_final_master_icons_fcw_buslane_and_blackbox_logger(self) -> None:
    """Verify D-1..D-5 polish, F-1 bus-only lane chip/toast, and F-2 event-only blackbox logger."""
    import tempfile
    from pathlib import Path
    from openpilot.selfdrive.controls.neokii.turzx_ffsd import (
      FfsdBlackboxLogger,
      _make_control_icon,
    )

    # 1) D-1: Authentic 2x-SSAA Steering Wheel (active/override/off) & SCC Cruise Dial icons
    for th in ("dark", "light"):
      ic_st_on = _make_control_icon("steer", True, th, override=False)
      ic_st_ovr = _make_control_icon("steer", True, th, override=True)
      ic_st_off = _make_control_icon("steer", False, th, override=False)
      ic_acc_on = _make_control_icon("acc", True, th)
      for ic in (ic_st_on, ic_st_ovr, ic_st_off, ic_acc_on):
        self.assertEqual(ic.size, (32, 32))
        self.assertEqual(ic.mode, "RGBA")
      self.assertNotEqual(ic_st_on.tobytes(), ic_st_ovr.tobytes())
      self.assertNotEqual(ic_st_on.tobytes(), ic_acc_on.tobytes())

    # 2) F-1: Highway Bus-Only Lane render (non-tollgate!) + FCW crimson render + manual-stop HOLD check
    renderer = TurzxHudRenderer()
    st_bus = HudTelemetryState(car_name="KIA EV4")
    st_bus.onroad = True
    st_bus.enabled = True
    st_bus.lat_active = True
    st_bus.long_active = True
    st_bus.gear = "D"
    st_bus.v_kph = 92.0
    st_bus.set_kph = 100.0
    st_bus.lane_current = 1
    st_bus.lane_count = 4
    st_bus.bus_lane_zone = True
    st_bus.lane_left_blue = True
    st_bus.lane_right_blue = True
    im_bus = renderer.render(st_bus, {"page": 1, "theme": "dark", "hud_style": "ffsd", "center_mode": "bev"})
    self.assertEqual(im_bus.size, (HUD_W, HUD_H))

    # 3) F-2: Event-only FfsdBlackboxLogger (zero writes on steady cruise; logs GPS mode switch, spike, Hi-Pass etc_hex, bus lane)
    with tempfile.TemporaryDirectory() as td:
      log_p = str(Path(td) / "diag.jsonl")
      bb = FfsdBlackboxLogger(log_path=log_p, max_lines=60)
      st_bb = HudTelemetryState(car_name="KIA EV4")
      st_bb.osm_match_mode = "gps_lock"
      st_bb.osm_match_source = "ev4_can"
      st_bb.osm_match_road_name = "경부고속도로"
      st_bb.osm_match_dist_m = 0.8
      # Initial baseline + steady cruise -> 0 events written!
      bb.observe(st_bb, 10.0)
      bb.observe(st_bb, 11.0)
      self.assertEqual(len(bb.recent(10)), 0)
      self.assertFalse(Path(log_p).exists())

      # Tunnel DR transition -> 1 event
      st_bb.osm_match_mode = "dr_tunnel"
      st_bb.osm_match_source = "dr"
      st_bb.osm_match_dr_m = 120.0
      bb.observe(st_bb, 12.0)
      # Back to gps_lock with 12.5m spike -> mode event + spike event
      st_bb.osm_match_mode = "gps_lock"
      st_bb.osm_match_source = "ublox_ext"
      st_bb.osm_match_dist_m = 12.5
      bb.observe(st_bb, 14.0)
      # Hi-Pass tollgate pass with raw TMAP etc_info -> hipass_toll event capturing hex bits!
      st_bb.adasis_toll_active = True
      st_bb.lane_current = 2
      st_bb.lane_count = 3
      st_bb.tmap_etc_info = [0x84, 0x84, 0x00]
      st_bb.tmap_hipass_lanes = [1, 2]
      bb.observe(st_bb, 15.0)
      # Exit tollgate & enter bus-only lane -> bus_lane event
      st_bb.adasis_toll_active = False
      st_bb.bus_lane_zone = True
      bb.observe(st_bb, 16.0)

      evs = bb.recent(10)
      kinds = [e["kind"] for e in evs]
      self.assertIn("gps_mode", kinds)
      self.assertIn("gps_spike", kinds)
      self.assertIn("hipass_toll", kinds)
      self.assertIn("bus_lane", kinds)
      hp_ev = next(e for e in evs if e["kind"] == "hipass_toll")
      self.assertEqual(hp_ev["data"]["tmap_etc_hex"], ["0x84", "0x84", "0x00"])
      self.assertTrue(Path(log_p).is_file())

    # 4) Strict comma 4 driving-control core isolation & 68C early thermal guard checks
    from openpilot.selfdrive.controls.neokii import ffsd_perceptiond as fpd
    protected_cores = {1, 2, 3, 4, 6, 7}
    self.assertTrue(set(fpd.SAFE_CORES_ONROAD).isdisjoint(protected_cores))
    self.assertTrue(set(fpd.SAFE_CORES_FALLBACK).isdisjoint(protected_cores))
    self.assertLessEqual(fpd.THERMAL_PAUSE_C, 68.0)
    self.assertLessEqual(fpd.TARGET_HZ, 2.0)
    self.assertLessEqual(fpd.STANDSTILL_HZ, 1.5)
    self.assertGreaterEqual(fpd.TRACK_HOLD_S, 0.75)


if __name__ == "__main__":
  unittest.main()
