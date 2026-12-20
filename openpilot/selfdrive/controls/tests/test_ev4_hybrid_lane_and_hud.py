import math
import sys
import types
import unittest
from unittest.mock import patch

import numpy as np

from openpilot.selfdrive.controls.neokii.ev4_adas_navi import Ev4MultiRadarTracker
from openpilot.selfdrive.controls.neokii.lane_estimator import (
  HybridLaneEstimator,
  extract_model_lane_geometry,
  extract_radar_max_lat,
)
from openpilot.selfdrive.controls.neokii.atc_controller import (
  ATC_MODE_FULL,
  ATC_MODE_OFF,
  Ev4AtcController,
)


def _make_fake_modeldata(
  *,
  lane_w: float = 3.45,
  left_edge_m: float = 1.75,
  right_edge_m: float = 8.65,
  left_edge_std: float = 0.25,
  right_edge_std: float = 0.25,
  outer_left_prob: float = 0.0,
  outer_right_prob: float = 0.85,
  inner_prob: float = 0.90,
):
  n = 33
  hw = 0.5 * lane_w
  ll0 = types.SimpleNamespace(y=[-(hw + lane_w)] * n)
  ll1 = types.SimpleNamespace(y=[-hw] * n)
  ll2 = types.SimpleNamespace(y=[+hw] * n)
  ll3 = types.SimpleNamespace(y=[+(hw + lane_w)] * n)
  re0 = types.SimpleNamespace(y=[-left_edge_m] * n)
  re1 = types.SimpleNamespace(y=[+right_edge_m] * n)
  return types.SimpleNamespace(
    laneLines=[ll0, ll1, ll2, ll3],
    laneLineProbs=[outer_left_prob, inner_prob, inner_prob, outer_right_prob],
    roadEdges=[re0, re1],
    roadEdgeStds=[left_edge_std, right_edge_std],
  )


def _make_fake_cs(*, v_ego: float = 22.0, left_blinker: bool = False, right_blinker: bool = False):
  return types.SimpleNamespace(
    vEgo=v_ego,
    leftBlinker=left_blinker,
    rightBlinker=right_blinker,
    leftBlindspot=False,
    rightBlindspot=False,
    steeringPressed=False,
    steeringTorque=0.0,
    steeringAngleDeg=0.0,
    canValid=True,
    gearShifter="drive",
    steerFaultTemporary=False,
    steerFaultPermanent=False,
    buttonEvents=(),
  )


class TestHybridLaneEstimator(unittest.TestCase):
  def test_priority1_oem_1ea_anchors_and_holds_through_tunnel(self):
    est = HybridLaneEstimator(hysteresis_frames=3)
    res = est.update(
      navi_current_lane=2,
      navi_lane_count=4,
      mapped_lane_count=4,
      lane_width_m=3.45,
    )
    self.assertEqual((res.current_lane, res.total_lanes), (2, 4))
    self.assertEqual((res.lanes_left, res.lanes_right), (1, 2))
    self.assertEqual(res.source, "navi")
    self.assertAlmostEqual(res.confidence, 1.0)

    # Enter tunnel: 0x1EA drops to 0xFF and tunnel walls look narrow (1.8m)
    res_tun = est.update(
      navi_current_lane=0,
      navi_lane_count=0,
      mapped_lane_count=4,
      left_road_edge_m=1.8,
      right_road_edge_m=1.8,
      tunnel_active=True,
    )
    self.assertEqual((res_tun.current_lane, res_tun.total_lanes), (2, 4))
    self.assertGreaterEqual(res_tun.confidence, 0.70)

  def test_priority2_city_yellow_centerline_and_edges(self):
    est = HybridLaneEstimator(hysteresis_frames=2)
    # 0x1EA=0xFF, yellow centerline on left, 2 lanes open to right (2.5 * 3.45 = 8.625m)
    res = est.update(
      left_road_edge_m=1.8,
      right_road_edge_m=8.65,
      left_lane_available=False,
      right_lane_available=True,
      left_line_yellow=True,
    )
    self.assertEqual((res.current_lane, res.total_lanes), (1, 3))
    self.assertEqual((res.lanes_left, res.lanes_right), (0, 2))
    self.assertEqual(res.source, "sensor")
    self.assertGreaterEqual(res.confidence, 0.75)

  def test_priority2_korean_bus_lane_and_five_six_lane_roads(self):
    est = HybridLaneEstimator(hysteresis_frames=1)
    # Korean expressway bus lane (blue) on left => ego is Lane 2; 3 lanes to right => 2/5
    res5 = est.update(
      left_road_edge_m=5.2,
      right_road_edge_m=12.1,
      left_lane_available=True,
      right_lane_available=True,
      left_line_blue=True,
      right_radar_max_lat_m=10.2,
    )
    self.assertEqual((res5.current_lane, res5.total_lanes), (2, 5))
    self.assertTrue(res5.left_blue)
    self.assertGreaterEqual(res5.confidence, 0.80)

    # 6-lane boulevard via roadEdges + radar on both sides (NO 4-lane cap bug!)
    est6 = HybridLaneEstimator(hysteresis_frames=1)
    res6 = est6.update(
      left_road_edge_m=8.65,   # 2 lanes left
      right_road_edge_m=12.1,  # 3 lanes right
      left_lane_available=True,
      right_lane_available=True,
      left_radar_max_lat_m=6.9,
      right_radar_max_lat_m=10.3,
    )
    self.assertEqual((res6.current_lane, res6.total_lanes), (3, 6))
    self.assertEqual((res6.lanes_left, res6.lanes_right), (2, 3))

  def test_adasis_map_lane_count_single_and_multi(self):
    est = HybridLaneEstimator(hysteresis_frames=2)
    # 1-lane road confirmed when edges show 0 left and 0 right
    r1 = est.update(
      mapped_lane_count=1,
      left_road_edge_m=1.75,
      right_road_edge_m=1.75,
      left_lane_available=False,
      right_lane_available=False,
    )
    self.assertEqual((r1.current_lane, r1.total_lanes), (1, 1))
    self.assertEqual(r1.source, "edge_map")

    # Stale city map=1 must NOT override clear 3-lane vision + radar!
    est_wide = HybridLaneEstimator(hysteresis_frames=1)
    r3 = est_wide.update(
      mapped_lane_count=1,
      left_road_edge_m=5.2,
      right_road_edge_m=5.2,
      left_lane_available=True,
      right_lane_available=True,
      left_radar_max_lat_m=3.5,
      right_radar_max_lat_m=3.5,
    )
    self.assertEqual((r3.current_lane, r3.total_lanes), (2, 3))
    self.assertEqual(r3.source, "sensor")

    # ADASIS 4-lane road + road edges -> exact 2/4
    est4 = HybridLaneEstimator(hysteresis_frames=1)
    r4 = est4.update(
      mapped_lane_count=4,
      left_road_edge_m=5.15,
      right_road_edge_m=8.65,
      left_lane_available=True,
      right_lane_available=True,
    )
    self.assertEqual((r4.current_lane, r4.total_lanes), (2, 4))
    self.assertEqual(r4.source, "edge_map")
    self.assertGreaterEqual(r4.confidence, 0.88)

  def test_lane_change_completed_immediate_shift_and_hysteresis(self):
    est = HybridLaneEstimator(hysteresis_frames=4)
    est.update(navi_current_lane=2, navi_lane_count=4, mapped_lane_count=4)
    # Immediate shift right -> 3/4 with zero lag even when 0x1EA drops
    est.notify_lane_change_completed("right", lane_w=3.45)
    r = est.update(
      mapped_lane_count=4,
      left_road_edge_m=8.6,
      right_road_edge_m=5.2,
      left_lane_available=True,
      right_lane_available=True,
    )
    self.assertEqual((r.current_lane, r.total_lanes), (3, 4))

    # Single-frame edge glitch should NOT flicker from 3/4 due to hysteresis
    glitch = est.update(
      mapped_lane_count=4,
      left_road_edge_m=5.0,
      right_road_edge_m=8.8,
      left_lane_available=True,
      right_lane_available=True,
    )
    self.assertEqual((glitch.current_lane, glitch.total_lanes), (3, 4))

  def test_extract_model_geometry_and_radar_lat(self):
    md = _make_fake_modeldata(lane_w=3.5, left_edge_m=1.75, right_edge_m=8.75, outer_left_prob=0.05, outer_right_prob=0.8)
    g = extract_model_lane_geometry(md)
    self.assertAlmostEqual(g["lane_width_m"], 3.5, places=2)
    self.assertAlmostEqual(g["left_road_edge_m"], 1.75, places=2)
    self.assertAlmostEqual(g["right_road_edge_m"], 8.75, places=2)
    self.assertFalse(g["left_lane_available"])
    self.assertTrue(g["right_lane_available"])

    mr = {"available": True, "max_left_lat_m": 6.8, "max_right_lat_m": 3.5}
    rad_l, rad_r = extract_radar_max_lat(multi_radar=mr)
    self.assertAlmostEqual(rad_l, 6.8)
    self.assertAlmostEqual(rad_r, 3.5)


class TestMultiRadarLateralSpan(unittest.TestCase):
  def test_same_direction_vs_oncoming_traffic(self):
    tr = Ev4MultiRadarTracker()
    # Feed 6 frames: left car same direction (v_ego=20, v_rel=-2 -> v_abs=18 >= 3.5, y=+6.9m)
    # and right car oncoming/stationary (v_ego=20, v_rel=-22 -> v_abs=-2 < 3.5, y=-3.6m)
    for i in range(6):
      now = 10.0 + i * 0.05
      tr._tracks[0x235] = [30.0, +6.9, -2.0, 80, 0.0, 6, now, "front", 6.9, 0]
      tr._tracks[0x236] = [25.0, -3.6, -22.0, 80, 0.0, 6, now, "front", 3.6, 0]
      tr._last_rx_mono = now
    d = tr.evaluate(10.30, v_ego_ms=20.0, steer_deg=0.0, yaw_rate_dps=0.0, left_blinker=False, right_blinker=False)
    self.assertAlmostEqual(d["max_left_lat_m"], 6.9, places=1)
    self.assertEqual(d["max_right_lat_m"], 0.0)


class TestAtcAndDesireIntegration(unittest.TestCase):
  def test_atc_controller_adopts_hybrid_lane_and_publishes_shm(self):
    ctrl = Ev4AtcController()
    est = HybridLaneEstimator(hysteresis_frames=1).update(
      left_road_edge_m=1.75,
      right_road_edge_m=8.65,
      left_lane_available=False,
      right_lane_available=True,
      left_line_yellow=True,
    )
    cs = _make_fake_cs(v_ego=22.0)
    ev4_shm = {
      "lane_cam": {"available": True, "left_style": "solid_yellow", "right_style": "dashed", "left_yellow": True, "lane_pos_valid": False},
      "adasis": {"available": True, "map_lane_count": 3},
      "multi_radar": {"available": False},
      "rear_radar": {},
      "chassis": {},
      "tsr": {},
      "section": {},
    }
    captured = {}
    with patch("openpilot.selfdrive.controls.neokii.atc_controller.write_ev4_atc_status_shm", side_effect=lambda p: captured.update(p)):
      dec = ctrl.update(
        cs, True, now=100.0, ev4_shm=ev4_shm, nda_shm={}, cits_shm={},
        atc_mode=ATC_MODE_OFF, lane_est=est, publish_shm=True,
      )
    self.assertEqual((dec.current_lane, dec.lane_count), (1, 3))
    self.assertEqual(dec.lane_est_source, "sensor")
    self.assertEqual(captured["current_lane"], 1)
    self.assertEqual(captured["lane_count"], 3)
    self.assertEqual(captured["lane_est_source"], "sensor")
    self.assertGreaterEqual(captured["lane_est_conf"], 0.75)

  def test_desire_helper_runs_hybrid_estimator_with_modeldata(self):
    from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
    dh = DesireHelper(enable_atc=True)
    md = _make_fake_modeldata(lane_w=3.45, left_edge_m=5.2, right_edge_m=8.65, outer_left_prob=0.8, outer_right_prob=0.8)
    cs = _make_fake_cs(v_ego=25.0)
    ev4_shm = {
      "lane_cam": {"available": True, "left_style": "blue_solid", "right_style": "dashed", "left_blue": True, "lane_pos_valid": False},
      "adasis": {"available": True, "map_lane_count": 4},
      "multi_radar": {"available": True, "max_left_lat_m": 3.4, "max_right_lat_m": 6.9},
      "rear_radar": {},
      "chassis": {},
      "tsr": {},
      "section": {},
    }
    captured = {}
    with patch("openpilot.selfdrive.controls.neokii.atc_controller.write_ev4_atc_status_shm", side_effect=lambda p: captured.update(p)):
      dh.update(
        cs, True, 0.0, modeldata=md, now=200.0,
        ev4_shm=ev4_shm, nda_shm={}, cits_shm={}, blinker_shm={},
        atc_mode=ATC_MODE_FULL, publish_atc_shm=True,
      )
    self.assertIsNotNone(dh.last_lane_estimate)
    self.assertEqual((dh.last_lane_estimate.current_lane, dh.last_lane_estimate.total_lanes), (2, 4))
    self.assertEqual(captured["current_lane"], 2)
    self.assertEqual(captured["lane_count"], 4)
    self.assertEqual(captured["lane_est_source"], "edge_map")


class TestMiciUiHelpers(unittest.TestCase):
  def test_split_dashed_polygon_and_style_resolver(self):
    try:
      from openpilot.selfdrive.ui.mici.onroad.model_renderer import resolve_oem_lane_style, split_dashed_polygon
      from openpilot.selfdrive.ui.mici.onroad.hud_renderer import extract_mici_lane_badge
      import raylib_nb as rl
    except Exception as exc:
      self.skipTest(f"mici raylib UI unavailable: {exc}")

    base = rl.Color(0, 255, 64, 200)
    c_y, d_y = resolve_oem_lane_style("solid_yellow", 0.9, 1.0, base)
    self.assertEqual((c_y.r, c_y.g, c_y.b), (250, 204, 21))
    self.assertFalse(d_y)

    c_dy, d_dy = resolve_oem_lane_style("dashed_yellow", 0.9, 1.0, base)
    self.assertEqual((c_dy.r, c_dy.g, c_dy.b), (250, 204, 21))
    self.assertTrue(d_dy)

    c_b, d_b = resolve_oem_lane_style("blue_dashed", 0.9, 1.0, base)
    self.assertEqual((c_b.r, c_b.g, c_b.b), (59, 130, 246))
    self.assertTrue(d_b)

    c_w, d_w = resolve_oem_lane_style("solid_white", 0.9, 1.0, base)
    self.assertEqual((c_w.r, c_w.g, c_w.b), (245, 248, 255))
    self.assertFalse(d_w)

    c_d, d_d = resolve_oem_lane_style("dashed", 0.9, 1.0, base)
    self.assertEqual((c_d.r, c_d.g, c_d.b), (0, 255, 64))
    self.assertTrue(d_d)

    # High-torque orange warning overrides OEM color while keeping dashed pattern
    orange = rl.Color(255, 115, 0, 200)
    c_ht, d_ht = resolve_oem_lane_style("blue_dashed", 0.9, 1.0, orange, high_torque_side=True)
    self.assertEqual((c_ht.r, c_ht.g, c_ht.b), (255, 115, 0))
    self.assertTrue(d_ht)

    # 20-point left + 20-point right ribbon -> multiple dash polygons
    m = 20
    left = np.column_stack((np.linspace(100, 250, m), np.linspace(230, 110, m)))
    right = np.column_stack((np.linspace(108, 254, m), np.linspace(230, 110, m)))
    poly = np.vstack((left, right[::-1])).astype(np.float32)
    segs = split_dashed_polygon(poly)
    self.assertGreaterEqual(len(segs), 5)
    for seg in segs:
      self.assertGreaterEqual(seg.shape[0], 4)

    # HUD lane badge extraction priorities
    ev4_1ea = {"lane_cam": {"lane_pos_valid": True, "current_lane": 2, "lane_count": 4, "left_blue": True}}
    self.assertEqual(extract_mici_lane_badge(None, ev4_1ea), (2, 4, "navi", False, True, False))

    atc_s = {"current_lane": 1, "lane_count": 3, "lane_est_source": "sensor", "lane_est_conf": 0.80}
    ev4_ff = {"lane_cam": {"lane_pos_valid": False, "left_yellow": True}}
    self.assertEqual(extract_mici_lane_badge(atc_s, ev4_ff), (1, 3, "sensor", True, False, False))


class TestTurzxHudMultiLane(unittest.TestCase):
  def test_resolve_lane_layout_priorities_and_five_six_lanes(self):
    from openpilot.selfdrive.controls.neokii.turzx_hud import HUD_H, HUD_W, HudTelemetryState, TurzxHudRenderer

    # 1) OEM 0x1EA
    st1 = HudTelemetryState()
    st1.lane_current, st1.lane_count = 2, 4
    self.assertEqual(st1.resolve_lane_layout(), (2, 4, 1, 2, "can_1ea"))

    # 2) modeld HybridLaneEstimator SHM when 0x1EA=0xFF (5-lane road!)
    st2 = HudTelemetryState()
    st2.apply_ev4_atc_status({
      "current_lane": 3,
      "lane_count": 5,
      "lane_est_left": 2,
      "lane_est_right": 2,
      "lane_est_conf": 0.85,
      "lane_est_source": "edge_map",
      "lane_est_label": "3/5",
    })
    self.assertEqual(st2.resolve_lane_layout(), (3, 5, 2, 2, "edge_map"))

    # 3) Local standalone fallback: 5-lane road with bus lane & radar (NO old <=4 drop bug!)
    st3 = HudTelemetryState()
    st3.road_edge_left_m, st3.road_edge_left_std = 5.2, 0.25
    st3.road_edge_right_m, st3.road_edge_right_std = 12.1, 0.25
    st3.lane_left_blue = True
    st3.lane_left_style = "blue_solid"
    st3.mr_max_right_lat_m = 10.2
    cur3, tot3, l3, r3, src3 = st3.resolve_lane_layout()
    self.assertEqual((cur3, tot3, l3, r3), (2, 5, 1, 3))
    self.assertEqual(src3, "sensor")

    # 4) 1-lane road
    st4 = HudTelemetryState()
    st4.adasis_map_lane_count = 1
    st4.road_edge_left_m, st4.road_edge_left_std = 1.75, 0.25
    st4.road_edge_right_m, st4.road_edge_right_std = 1.75, 0.25
    self.assertEqual(st4.resolve_lane_layout(), (1, 1, 0, 0, "edge_map"))

    # 5) Render full Page 1 in both dark & light themes across 1/3/4/5/6-lane scenarios
    rnd = TurzxHudRenderer()
    scenarios = [
      (st1, "dark"),
      (st2, "dark"),
      (st3, "dark"),
      (st3, "light"),
      (st4, "dark"),
    ]
    st3.v_kph = 96.0
    st3.set_kph = 100.0
    st3.enabled = True
    st3.lat_active = True
    st3.long_active = True
    st3.lane_change_state = "laneChangeStarting"
    st3.lane_change_dir = 1
    for st_s, th in scenarios:
      img = rnd.render(st_s, {"page": 1, "theme": th})
      self.assertEqual(img.size, (HUD_W, HUD_H))


if __name__ == "__main__":
  unittest.main()
