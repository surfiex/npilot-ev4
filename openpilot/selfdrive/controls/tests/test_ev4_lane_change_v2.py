from types import SimpleNamespace
import unittest
from unittest.mock import patch

from opendbc.car import structs
from opendbc.car.hyundai import spas
from opendbc.car.hyundai.carcontroller import Ev4BlinkerKickController
from opendbc.car.hyundai.values import HyundaiSafetyFlags
from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.controlsd import LaneChangeAbortCurvatureGuard, LaneChangeCurvatureSmoother
from openpilot.selfdrive.controls.neokii.lane_planner import CornerLaneCenterGuard
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper, LaneCrossingDetector
from openpilot.selfdrive.controls.lib.longitudinal_planner import compute_target_lane_obstacle
from openpilot.selfdrive.controls.neokii.atc_controller import (
  ATC_MODE_FULL,
  ATC_MODE_HIGHWAY,
  ATC_MODE_OFF,
  AutoOvertakeConfig,
  Ev4AtcController,
)
from openpilot.selfdrive.controls.neokii.ev4_adas_navi import (
  Ev4LaneCamDecoder,
  Ev4MultiRadarTracker,
  _SideRearState,
)
from openpilot.selfdrive.controls.neokii.navi_controller import extract_korea_law_zones
from openpilot.selfdrive.controls.ntune import GroupType, ntune_defaults

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection


def _cs(
  *,
  v_ego: float = 27.8,
  left_blinker: bool = False,
  right_blinker: bool = False,
  left_bsd: bool = False,
  right_bsd: bool = False,
  steering_pressed: bool = False,
  steering_torque: float = 0.0,
  steering_angle_deg: float = 0.0,
  gear: str = "drive",
  can_valid: bool = True,
  button_events=(),
):
  return SimpleNamespace(
    vEgo=v_ego,
    leftBlinker=left_blinker,
    rightBlinker=right_blinker,
    leftBlindspot=left_bsd,
    rightBlindspot=right_bsd,
    steeringPressed=steering_pressed,
    steeringTorque=steering_torque,
    steeringAngleDeg=steering_angle_deg,
    steerFaultTemporary=False,
    steerFaultPermanent=False,
    gearShifter=gear,
    canValid=can_valid,
    buttonEvents=list(button_events),
  )


def _model_geom(*, left_y0: float = -1.8, right_y0: float = 1.8, left_open: bool = True, right_open: bool = True):
  n = 33
  cur_l = [left_y0] * n
  cur_r = [right_y0] * n
  outer_l = [left_y0 - (3.6 if left_open else 0.5)] * n
  outer_r = [right_y0 + (3.6 if right_open else 0.5)] * n
  edge_l = [left_y0 - (3.8 if left_open else 0.4)] * n
  edge_r = [right_y0 + (3.8 if right_open else 0.4)] * n
  return SimpleNamespace(
    laneLines=[
      SimpleNamespace(y=outer_l),
      SimpleNamespace(y=cur_l),
      SimpleNamespace(y=cur_r),
      SimpleNamespace(y=outer_r),
    ],
    roadEdges=[
      SimpleNamespace(y=edge_l),
      SimpleNamespace(y=edge_r),
    ],
    laneLineProbs=[0.8 if left_open else 0.0, 0.9, 0.9, 0.8 if right_open else 0.0],
  )


def _ev4_shm(
  *,
  left_style: str = "dashed",
  right_style: str = "dashed",
  left_blue: bool = False,
  right_blue: bool = False,
  current_lane: int = 2,
  lane_count: int = 4,
  link_class: int = 1,
  tunnel_active: bool = False,
  cam_active: bool = False,
  tsr_aux: int = 0,
  stub_dist_m: float = 0.0,
  stub_exit_side: int = 0,
  tbt_active: bool = False,
  tbt_dir: str = "none",
  tbt_dist_m: float = 0.0,
  rear_left: dict | None = None,
  rear_right: dict | None = None,
  front_left_blk: bool = False,
  front_right_blk: bool = False,
  multi_radar: dict | None = None,
):
  l_solid = left_style in ("solid_white", "solid_yellow", "blue_solid")
  r_solid = right_style in ("solid_white", "solid_yellow", "blue_solid")
  return {
    "tbt": {"active": tbt_active, "direction": tbt_dir, "dist_m": tbt_dist_m, "label": "", "mode": "stock"},
    "adasis": {
      "available": True,
      "link_class": link_class,
      "road_class": 1 if link_class in (1, 2) else 4,
      "tunnel_active": tunnel_active,
      "cam_active": cam_active,
      "stub_dist_m": stub_dist_m,
      "stub_exit_side": stub_exit_side,
    },
    "tsr": {"aux_sign_code": tsr_aux, "section_alert": False},
    "section": {"active": False, "limit_kph": 0.0},
    "lane_cam": {
      "available": True,
      "left_style": left_style,
      "right_style": right_style,
      "left_solid": l_solid,
      "right_solid": r_solid,
      "left_blue": left_blue or left_style in ("blue_solid", "blue_dashed"),
      "right_blue": right_blue or right_style in ("blue_solid", "blue_dashed"),
      "left_undecided": left_style == "undecided",
      "right_undecided": right_style == "undecided",
      "lane_pos_valid": 1 <= current_lane <= lane_count < 15,
      "current_lane": current_lane,
      "lane_count": lane_count,
    },
    "rear_radar": {
      "left": rear_left or {"dist_m": 0.0, "closing_ms": 0.0, "rear_ttc_s": 99.0, "receding": False, "far_approach": False, "oem_bsd": False},
      "right": rear_right or {"dist_m": 0.0, "closing_ms": 0.0, "rear_ttc_s": 99.0, "receding": False, "far_approach": False, "oem_bsd": False},
      "front_left": {"blocking": front_left_blk},
      "front_right": {"blocking": front_right_blk},
    },
    "multi_radar": multi_radar or {},
  }


def _lead(present=True, radar=True, d_rel=45.0, v_kph=75.0):
  return {"leadOne": {"present": present, "radar": radar, "dRel": d_rel, "vLead": v_kph / 3.6, "vLeadK": v_kph / 3.6}}


class TestEv4LaneChangeAndSmartOvertakeV2(unittest.TestCase):
  def test_0x362_lane_cam_decoder_bus_lane_solid_undecided_and_yellow(self):
    dec = Ev4LaneCamDecoder()
    # EV4 Bus 1 CAM_0x362: b5 = lt|(rt<<4), b6 = lc|(rc<<4), b7 = lconf|(rconf<<4)
    def _pkt(lt, lc, rt, rc, lconf=3, rconf=3):
      b = bytearray(8)
      b[5] = (lt & 0x0F) | ((rt & 0x0F) << 4)
      b[6] = (lc & 0x0F) | ((rc & 0x0F) << 4)
      b[7] = (lconf & 0x03) | ((rconf & 0x03) << 4)
      return bytes(b)

    # 1) Blue dashed (type=0, color=3) on left -> blue_dashed & left_blue=True!
    dec.feed_frame(1, 0x362, _pkt(0, 3, 0, 1), 10.0)
    d = dec.to_dict(10.0)
    self.assertEqual(d["left_style"], "blue_dashed")
    self.assertTrue(d["left_blue"])
    self.assertEqual(d["right_style"], "dashed")
    self.assertFalse(d["right_blue"])

    # 2) Blue solid (type=1, color=3) on left, undecided (type=2, color=1) on right
    dec.feed_frame(1, 0x362, _pkt(1, 3, 2, 1), 10.1)
    d2 = dec.to_dict(10.1)
    self.assertEqual(d2["left_style"], "blue_solid")
    self.assertTrue(d2["left_blue"])
    self.assertTrue(d2["left_solid"])
    self.assertEqual(d2["right_style"], "undecided")
    self.assertTrue(d2["right_undecided"])

    # 3) Yellow dashed (sodium lamp tint) vs Yellow solid
    dec.feed_frame(1, 0x362, _pkt(0, 2, 1, 2), 10.2)
    d3 = dec.to_dict(10.2)
    self.assertEqual(d3["left_style"], "dashed_yellow")
    self.assertFalse(d3["left_solid"])
    self.assertEqual(d3["right_style"], "solid_yellow")
    self.assertTrue(d3["right_solid"])

  def test_side_rear_closing_speed_receding_and_multi_radar_velocity_aware(self):
    st = _SideRearState()
    # Approaching rear car: 20m -> 16m over 0.5s (+8 m/s closing -> rear_ttc < 3.0s)
    t = 100.0
    for i in range(6):
      st.update(20.0 - i * 0.8, t + i * 0.1)
    d = st.to_dict(t + 0.5)
    self.assertGreater(d["closing_ms"], 3.0)
    self.assertLess(d["rear_ttc_s"], 3.0)
    self.assertFalse(d["receding"])

    # Receding passed car: 10m -> 15m over 1.0s (-5 m/s -> receding=True)
    st2 = _SideRearState()
    for i in range(11):
      st2.update(10.0 + i * 0.5, t + i * 0.1)
    d2 = st2.to_dict(t + 1.0)
    self.assertLess(d2["closing_ms"], -1.5)
    self.assertTrue(d2["receding"])

    # Multi-radar velocity-aware close_blocking & Carrot TTC (+y_rel = left lane)
    tr = Ev4MultiRadarTracker()
    tr._last_rx_mono = t
    # Car at 12m in left lane pulling away rapidly (+4.0 m/s) -> NOT close_blocking!
    tr._tracks[0x235] = [12.0, 3.2, 4.0, 80, 0.0, 5, t, "corner", 3.2]
    ev_pull = tr.evaluate(t, v_ego_ms=25.0, steer_deg=0.0, yaw_rate_dps=0.0, left_blinker=False, right_blinker=False)
    self.assertFalse(ev_pull["left_lane"]["close_blocking"])
    self.assertFalse(ev_pull["left_lane"]["front_ttc_unsafe"])
    # Car at 12m in left lane closing (-4.0 m/s -> TTC=3.0s) -> close_blocking & front_ttc_unsafe!
    tr._tracks[0x235] = [12.0, 3.2, -4.0, 80, 0.0, 5, t, "corner", 3.2]
    ev_slow = tr.evaluate(t, v_ego_ms=25.0, steer_deg=0.0, yaw_rate_dps=0.0, left_blinker=False, right_blinker=False)
    self.assertTrue(ev_slow["left_lane"]["close_blocking"])
    self.assertTrue(ev_slow["left_lane"]["front_ttc_unsafe"])

  def test_korea_law_zones_bus_lane_solid_centerline_and_manual_shield(self):
    # 1) NDA SDI law zone extraction
    z_bus = extract_korea_law_zones({"sdiType": 9, "sdiDist": 200})
    self.assertTrue(z_bus["bus_lane_zone"])
    z_tun = extract_korea_law_zones({"sdiType": 65, "sdiDist": 150})
    self.assertTrue(z_tun["tunnel_no_lc_zone"])
    z_brg = extract_korea_law_zones({"sdiType": 58, "sdiDist": 100})
    self.assertTrue(z_brg["bridge_zone"])

    # 2) Manual blinker shield enforces bus-only lane (blue dashed AND NDA sdiType=9 Lane-1!),
    #    yellow centerline on non-highway, but allows sodium-tinted dashed_yellow on highway middle lane!
    atc = Ev4AtcController()
    t = 50.0
    ev_blue_dash = _ev4_shm(left_style="blue_dashed", current_lane=2, lane_count=4, link_class=1)
    ok, reason, hard = atc.check_manual_side_shield(
      side="left", bsd_active=False, bsd_hold_active=False, geom_available=True,
      curvature=0.0, now=t, ev4_shm=ev_blue_dash, nda_shm={}, cits_shm={},
    )
    self.assertFalse(ok)
    self.assertEqual(reason, "버스전용차로 대기")
    self.assertFalse(hard)

    # NDA highway bus lane zone blocks entering Lane 1 (cur_lane == 2 -> left) even if camera sees white dashed
    ev_hwy = _ev4_shm(left_style="dashed", current_lane=2, lane_count=4, link_class=1)
    ok2, r2, _ = atc.check_manual_side_shield(
      side="left", bsd_active=False, bsd_hold_active=False, geom_available=True,
      curvature=0.0, now=t, ev4_shm=ev_hwy, nda_shm={"law_zones": {"bus_lane_zone": True}}, cits_shm={},
    )
    self.assertFalse(ok2)
    self.assertEqual(r2, "버스전용차로 대기")

    # Sodium-tinted dashed_yellow on highway lane 3->2 is NOT a yellow centerline -> allowed!
    ev_sodium = _ev4_shm(left_style="dashed_yellow", current_lane=3, lane_count=4, link_class=1)
    ok3, r3, _ = atc.check_manual_side_shield(
      side="left", bsd_active=False, bsd_hold_active=False, geom_available=True,
      curvature=0.0, now=t, ev4_shm=ev_sodium, nda_shm={}, cits_shm={},
    )
    self.assertTrue(ok3, f"expected sodium dashed_yellow middle highway lane allowed, got {r3}")

    # Yellow dashed centerline on 2-lane arterial (non-highway) -> BLOCKED!
    ev_center = _ev4_shm(left_style="dashed_yellow", current_lane=1, lane_count=2, link_class=4)
    ok4, r4, _ = atc.check_manual_side_shield(
      side="left", bsd_active=False, bsd_hold_active=False, geom_available=True,
      curvature=0.0, now=t, ev4_shm=ev_center, nda_shm={}, cits_shm={},
    )
    self.assertFalse(ok4)
    self.assertEqual(r4, "중앙선 차단")

    # Fast closing rear radar (closing >= 2.5 m/s) -> HARD safety block!
    ev_fast_rear = _ev4_shm(
      left_style="dashed",
      rear_left={"dist_m": 15.0, "closing_ms": 6.0, "rear_ttc_s": 2.5, "receding": False, "far_approach": False, "oem_bsd": False},
    )
    ok5, r5, hard5 = atc.check_manual_side_shield(
      side="left", bsd_active=False, bsd_hold_active=False, geom_available=True,
      curvature=0.0, now=t, ev4_shm=ev_fast_rear, nda_shm={}, cits_shm={},
    )
    self.assertFalse(ok5)
    self.assertEqual(r5, "후측방 고속접근")
    self.assertTrue(hard5)

  def test_smart_overtake_v2_passing_boost_cam_zero_cap_physical_pass_and_anti_pingpong(self):
    atc = Ev4AtcController()
    ot_cfg = AutoOvertakeConfig(
      enabled=True, min_speed_kph=60.0, speed_drop_pct=10.0, max_drop_pct=30.0,
      fast_speed_diff_kph=0.0, slow_time_s=3.0, cooldown_s=20.0, return_right=True,
      far_bsd_guard=True, multi_radar_guard=True, boost_kph=10.0,
    )
    ev_l2 = _ev4_shm(left_style="dashed", right_style="dashed", current_lane=2, lane_count=3, link_class=1)
    cs_slow = _cs(v_ego=86.0 / 3.6)
    t = 100.0
    for _ in range(18):
      t += 0.2
      dec = atc.update(
        cs_slow, True, now=t, ev4_shm=ev_l2, nda_shm={}, cits_shm={},
        radar_state=_lead(True, True, 45.0, 82.0), v_cruise_kph=100.0, cruise_enabled=True,
        atc_mode=ATC_MODE_OFF, overtake_cfg=ot_cfg, publish_shm=False,
      )
    self.assertTrue(dec.active)
    self.assertEqual(dec.action, "overtake_left")
    self.assertEqual(dec.overtake_stage, "changing_left")
    self.assertAlmostEqual(dec.overtake_boost_kph, 5.0, places=1)

    # Enter left lane -> Phase C passing boost +10 km/h!
    atc.notify_lane_change_completed("overtake_left", t)
    ev_l1 = _ev4_shm(left_style="solid_white", right_style="dashed", current_lane=1, lane_count=3, link_class=1)
    cs_pass = _cs(v_ego=102.0 / 3.6)
    # After 9.0s WITHOUT passing target (no right radar sighting, dist integrated = 9*(102-82)/3.6 = 50m < 45+18=63m):
    # MUST NOT return prematurely (fixes 00000018--8!) AND keeps passing boost +10 km/h!
    for _ in range(45):
      t += 0.2
      d_mid = atc.update(
        cs_pass, True, now=t, ev4_shm=ev_l1, nda_shm={}, cits_shm={},
        radar_state=_lead(False), v_cruise_kph=100.0, cruise_enabled=True,
        atc_mode=ATC_MODE_OFF, overtake_cfg=ot_cfg, publish_shm=False,
      )
    self.assertFalse(d_mid.active)
    self.assertEqual(d_mid.overtake_stage, "passing")
    self.assertAlmostEqual(d_mid.overtake_boost_kph, 10.0, places=1)

    # Speed camera active -> boost MUST drop immediately to 0.0!
    ev_cam = _ev4_shm(left_style="solid_white", right_style="dashed", current_lane=1, lane_count=3, link_class=1, cam_active=True)
    t += 0.2
    d_cam = atc.update(
      cs_pass, True, now=t, ev4_shm=ev_cam, nda_shm={}, cits_shm={},
      radar_state=_lead(False), v_cruise_kph=100.0, cruise_enabled=True,
      atc_mode=ATC_MODE_OFF, overtake_cfg=ot_cfg, publish_shm=False,
    )
    self.assertEqual(d_cam.overtake_boost_kph, 0.0)

    # Now pass exceeds 45+18=63m, BUT another slow truck is 50m ahead in right lane -> anti-ping-pong keeps left lane!
    ev_slow_right = _ev4_shm(
      left_style="solid_white", right_style="dashed", current_lane=1, lane_count=3, link_class=1,
      multi_radar={"right_lane": {"close_blocking": False, "front_ttc_unsafe": False, "front_slow_dist_m": 50.0, "front_slow_v_kph": 78.0}},
    )
    for _ in range(25):
      t += 0.2
      d_hold_r = atc.update(
        cs_pass, True, now=t, ev4_shm=ev_slow_right, nda_shm={}, cits_shm={},
        radar_state=_lead(False), v_cruise_kph=100.0, cruise_enabled=True,
        atc_mode=ATC_MODE_OFF, overtake_cfg=ot_cfg, publish_shm=False,
      )
    self.assertFalse(d_hold_r.active)
    self.assertIn("우차로저속", d_hold_r.hud_badge)

    # Right lane clears -> triggers overtake_return_right cleanly with boost=0.0!
    for _ in range(15):
      t += 0.2
      d_ret = atc.update(
        cs_pass, True, now=t, ev4_shm=ev_l1, nda_shm={}, cits_shm={},
        radar_state=_lead(False), v_cruise_kph=100.0, cruise_enabled=True,
        atc_mode=ATC_MODE_OFF, overtake_cfg=ot_cfg, publish_shm=False,
      )
    self.assertTrue(d_ret.active)
    self.assertEqual(d_ret.action, "overtake_return_right")
    self.assertEqual(d_ret.overtake_stage, "returning_right")
    self.assertEqual(d_ret.overtake_boost_kph, 0.0)

  def test_zombie_e2e_abort_guard_dynamic_bsd_abort_and_curvature_clamp(self):
    dh = DesireHelper(enable_atc=True)
    md_uncrossed = _model_geom(left_y0=-1.8, right_y0=1.4, left_open=True, right_open=True)
    ev_clear = _ev4_shm(left_style="dashed", right_style="dashed", current_lane=2, lane_count=4)
    t = 200.0

    with patch("openpilot.selfdrive.controls.lib.desire_helper.ntune_common_enabled", side_effect=lambda k: k == "autoLaneChange"), \
         patch("openpilot.selfdrive.controls.lib.desire_helper.ntune_common_get", return_value=0.0):
      # Start manual RIGHT lane change
      dh.update(_cs(v_ego=25.0), True, 0.0, modeldata=md_uncrossed, now=t, ev4_shm=ev_clear, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
      t += DT_MDL
      dh.update(_cs(v_ego=25.0, right_blinker=True), True, 0.0, modeldata=md_uncrossed, now=t, ev4_shm=ev_clear, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
      t += DT_MDL
      dh.update(_cs(v_ego=25.0, right_blinker=True), True, 0.0, modeldata=md_uncrossed, now=t, ev4_shm=ev_clear, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
      self.assertEqual(dh.lane_change_state, LaneChangeState.laneChangeStarting)

      # Advance 0.9s (> old 0.5s window!) while STILL uncrossed (y_right = 1.1m > 0.75m)
      md_still_in = _model_geom(left_y0=-2.1, right_y0=1.1, left_open=True, right_open=True)
      for _ in range(18):
        t += DT_MDL
        dh.update(_cs(v_ego=25.0, right_blinker=True), True, 0.9, modeldata=md_still_in, now=t, ev4_shm=ev_clear, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
      self.assertEqual(dh.lane_change_state, LaneChangeState.laneChangeStarting)

      # Now right BSD triggers at 0.95s -> dynamic abort fires AND emits keepLeft counter-pulse!
      t += DT_MDL
      dh.update(_cs(v_ego=25.0, right_blinker=True, right_bsd=True), True, 0.95, modeldata=md_still_in, now=t, ev4_shm=ev_clear, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
      self.assertEqual(dh.lane_change_state, LaneChangeState.preLaneChange)
      self.assertEqual(dh.abort_guard_dir, "right")
      self.assertEqual(dh.desire, log.Desire.keepLeft)

    # Layer-2 controlsd Abort Curvature Guard blocks positive (RIGHT) zombie curvature!
    guard = LaneChangeAbortCurvatureGuard(dt=0.01)
    ds_zombie = [0.0] * 10
    ds_zombie[int(log.Desire.laneChangeRight)] = 0.98
    md_zombie = SimpleNamespace(meta=SimpleNamespace(desireState=ds_zombie))
    # Pre-LC straight road (curv=0.0)
    for _ in range(30):
      guard.update(lat_active=True, lc_state=LaneChangeState.preLaneChange, lc_dir=LaneChangeDirection.right, e2e_curv=0.0, model_v2=md_zombie)
    # Enter laneChangeStarting, then abort to preLaneChange
    guard.update(lat_active=True, lc_state=LaneChangeState.laneChangeStarting, lc_dir=LaneChangeDirection.right, e2e_curv=0.0025, model_v2=md_zombie)
    active, clamped = guard.update(lat_active=True, lc_state=LaneChangeState.preLaneChange, lc_dir=LaneChangeDirection.right, e2e_curv=0.0038, model_v2=md_zombie, shm_abort_dir="right")
    self.assertTrue(active)
    self.assertLessEqual(clamped, 0.00045)  # Zombie RIGHT steer blocked!
    # Recovery LEFT steer (negative curvature) is NOT blocked!
    active2, clamped_left = guard.update(lat_active=True, lc_state=LaneChangeState.preLaneChange, lc_dir=LaneChangeDirection.right, e2e_curv=-0.0018, model_v2=md_zombie, shm_abort_dir="right")
    self.assertTrue(active2)
    self.assertAlmostEqual(clamped_left, -0.0018, places=5)

  def test_manual_opp_torque_debounce_2lane_queue_low_speed_turn_and_onetouch_hold(self):
    dh = DesireHelper(enable_atc=True)
    md = _model_geom(left_open=True, right_open=True)
    ev = _ev4_shm(left_style="dashed", right_style="dashed", current_lane=3, lane_count=4)
    t = 300.0

    with patch("openpilot.selfdrive.controls.lib.desire_helper.ntune_common_enabled", side_effect=lambda k: k in ("autoLaneChange", "manualLowSpeedTurn", "autoLaneChangeOneTouchHold", "ev4AutoBlinkerKick")), \
         patch("openpilot.selfdrive.controls.lib.desire_helper.ntune_common_get", return_value=0.0):
      # 1) Start manual LEFT LC
      dh.update(_cs(v_ego=25.0), True, 0.0, modeldata=md, now=t, ev4_shm=ev, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
      t += DT_MDL
      dh.update(_cs(v_ego=25.0, left_blinker=True), True, 0.0, modeldata=md, now=t, ev4_shm=ev, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
      t += DT_MDL
      dh.update(_cs(v_ego=25.0, left_blinker=True), True, 0.0, modeldata=md, now=t, ev4_shm=ev, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
      self.assertEqual(dh.lane_change_state, LaneChangeState.laneChangeStarting)

      # Single 50ms light opposite hand-rest bump (-120) MUST NOT cancel manual LC (fixes 0000001d--56!)
      t += DT_MDL
      dh.update(_cs(v_ego=25.0, left_blinker=True, steering_pressed=True, steering_torque=-120.0), True, 0.8, modeldata=md, now=t, ev4_shm=ev, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
      self.assertEqual(dh.lane_change_state, LaneChangeState.laneChangeStarting)

      # 2) Complete lane crossing + tap physical LEFT stalk -> queues 2nd lane change automatically!
      for _ in range(18):
        t += DT_MDL
        dh.update(_cs(v_ego=25.0, left_blinker=True), True, 0.8, modeldata=md, now=t, ev4_shm=ev, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
      # Tap physical left stalk after 0.8s
      t += DT_MDL
      bshm_tap = {"mono": t, "stalk_valid": True, "left_stalk": True, "right_stalk": False, "driver_dir": "left", "kick_dir": "none", "kick_hold_until": 0.0, "spas_ready": True}
      dh.update(_cs(v_ego=25.0, left_blinker=True), True, 0.0, modeldata=md, now=t, ev4_shm=ev, nda_shm={}, blinker_shm=bshm_tap, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
      self.assertEqual(dh.queued_dir, LaneChangeDirection.left)
      self.assertEqual(dh.lane_change_state, LaneChangeState.laneChangeFinishing)
      # Finish lane #1 while stalk blink continues -> automatically enters lane #2 without torque!
      seen_lane2_pre = False
      seen_lane2_start = False
      for _ in range(25):
        t += DT_MDL
        dh.update(_cs(v_ego=25.0, left_blinker=True), True, 0.0, modeldata=md, now=t, ev4_shm=ev, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
        if dh.lane_change_state == LaneChangeState.preLaneChange:
          seen_lane2_pre = True
          self.assertFalse(dh.next_lane_change)
        elif seen_lane2_pre and dh.lane_change_state == LaneChangeState.laneChangeStarting:
          seen_lane2_start = True
          break
      self.assertTrue(seen_lane2_pre)
      self.assertTrue(seen_lane2_start)
      self.assertEqual(dh.lane_change_direction, LaneChangeDirection.left)

      # 3) Low-speed (<25 kph) manual blinker -> turnLeft desire
      dh_turn = DesireHelper(enable_atc=True)
      dh_turn.update(_cs(v_ego=15.0 / 3.6, left_blinker=True), True, 0.0, modeldata=md, now=t, ev4_shm=ev, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
      self.assertEqual(dh_turn.desire, log.Desire.turnLeft)

    # 4) One-Touch manual_hold allowed by Ev4BlinkerKickController when driver_dir == req_dir & stalk released
    CP = SimpleNamespace(safetyConfigs=[SimpleNamespace(safetyParam=HyundaiSafetyFlags.CANFD_BLINKER_KICK.value)], flags=0)
    ctrl = Ev4BlinkerKickController(CP, SimpleNamespace(ECAN=0))
    ctrl.enabled_cached = True
    ctrl._last_opt_mono = t
    mon = spas.StockMonitor(bus=0)
    for i in range(12):
      mon.observe(0x165, 0, spas.frame(0x165, i, None, 0).dat, t + i * 0.02)
      mon.observe(0x16A, 0, spas.frame(0x16A, i, None, 0).dat, t + i * 0.02)
    t_now = t + 0.22
    CS = SimpleNamespace(
      spas_monitor=mon, ev4_left_stalk=False, ev4_right_stalk=False,
      ev4_driver_blinker_dir="left", ev4_kick_dir="none", ev4_kick_hold_until=0.0,
      out=SimpleNamespace(canValid=True, gearShifter=structs.CarState.GearShifter.drive, leftBlinker=True, rightBlinker=False),
    )
    CC = SimpleNamespace(enabled=True, latActive=True, leftBlinker=True, rightBlinker=False)
    sends = ctrl.update(0, CC, CS, now=t_now, atc_status={"mono": t_now, "action": "manual_hold", "blinker_req": "left", "blinker_req_id": 9001})
    self.assertEqual(len(sends), 2)
    self.assertEqual(sends[1].dat[16], 0x60)

  def test_target_lane_speed_matching_obstacle_and_ntune_defaults(self):
    # Target lane has slow car 25m ahead closing at -6 m/s (TTC = 4.17s <= 4.5s) -> generates MPC obstacle!
    mr = {"right_lane": {"front_slow_dist_m": 25.0, "front_slow_v_kph": 68.4, "front_slow_v_rel_ms": -6.0}}
    obs = compute_target_lane_obstacle(
      lc_state=LaneChangeState.laneChangeStarting,
      lc_dir=LaneChangeDirection.right,
      v_ego=25.0,
      multi_radar=mr,
      lead_one=SimpleNamespace(present=False, dRel=0.0),
      comfort_brake=2.6,
    )
    self.assertIsNotNone(obs)
    # Not starting LC -> None
    obs_off = compute_target_lane_obstacle(
      lc_state=LaneChangeState.off,
      lc_dir=LaneChangeDirection.none,
      v_ego=25.0,
      multi_radar=mr,
      lead_one=SimpleNamespace(present=False, dRel=0.0),
    )
    self.assertIsNone(obs_off)
    # 2-lanes-over slow truck (y=-5.1m, 000000b2--30 0x3a8) MUST NOT trigger phantom target-lane emergency braking!
    mr_2lane = {"right_lane": {"front_slow_dist_m": 15.0, "front_slow_v_kph": 64.0, "front_slow_v_rel_ms": -9.4, "front_slow_abs_y_m": 5.1}}
    obs_2lane = compute_target_lane_obstacle(
      lc_state=LaneChangeState.laneChangeStarting,
      lc_dir=LaneChangeDirection.right,
      v_ego=27.2,
      multi_radar=mr_2lane,
      lead_one=SimpleNamespace(present=False, dRel=0.0),
    )
    self.assertIsNone(obs_2lane)
    tr_2l = Ev4MultiRadarTracker()
    tr_2l._last_rx_mono = 500.0
    tr_2l._tracks[0x3A8] = [15.0, -5.1, -9.4, 255, 0.0, 20, 500.0, "front", 5.1]
    ev_2l = tr_2l.evaluate(500.0, v_ego_ms=27.2, steer_deg=0.0, yaw_rate_dps=0.0, left_blinker=False, right_blinker=False)
    self.assertEqual(ev_2l["right_lane"]["front_slow_dist_m"], 0.0)

    # New nTune defaults present
    defs = ntune_defaults(GroupType.COMMON)
    self.assertEqual(defs["ev4BusLaneBlock"], 1.0)
    self.assertEqual(defs["ev4KoreaLawGuard"], 1.0)
    self.assertEqual(defs["autoOvertakeBoostKph"], 10.0)
    self.assertEqual(defs["autoLaneChangeOneTouchHold"], 1.0)
    self.assertEqual(defs["manualLowSpeedTurn"], 1.0)

  def test_soundd_pre_blink_typo_fixed(self):
    from openpilot.selfdrive.ui.soundd import Soundd
    s = Soundd()
    s.nav_sound_mode = 2
    s.user_volume_scale = 1.0

    class _FakeSM:
      alive = {"selfdriveState": True, "naviData": False}
      def __getitem__(self, _k):
        return SimpleNamespace(enabled=True, active=True)

    with patch("openpilot.selfdrive.ui.soundd.read_ev4_atc_status_shm", return_value={"active": True, "action": "overtake_left", "phase": "pre_blink"}), \
         patch("openpilot.selfdrive.ui.soundd.read_cits_stop_status_shm", return_value=None):
      s.poll_nav_cues(_FakeSM(), now=100.0)
    self.assertEqual(s._cue_sound_key, "voice_overtake_start")

  def test_lc_abort_no_auto_relaunch_post_cross_finish_and_center_guard_filter(self):
    with patch("openpilot.selfdrive.controls.lib.desire_helper.ntune_common_enabled", return_value=True), \
         patch("openpilot.selfdrive.controls.lib.desire_helper.ntune_common_get", return_value=0.0):
      # Regression 1: Mid-LC dynamic_threat abort must NEVER silently auto-relaunch laneChangeStarting when threat clears!
      dh = DesireHelper(enable_atc=True)
      md_in = _model_geom(left_y0=-1.8, right_y0=1.5, left_open=True, right_open=True)
      ev_clr = _ev4_shm(left_style="dashed", right_style="dashed", current_lane=2, lane_count=4)
      t = 500.0
      dh.update(_cs(v_ego=25.0), True, 0.0, modeldata=md_in, now=t, ev4_shm=ev_clr, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
      t += DT_MDL
      dh.update(_cs(v_ego=25.0, right_blinker=True), True, 0.0, modeldata=md_in, now=t, ev4_shm=ev_clr, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
      t += DT_MDL
      dh.update(_cs(v_ego=25.0, right_blinker=True), True, 0.0, modeldata=md_in, now=t, ev4_shm=ev_clr, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
      self.assertEqual(dh.lane_change_state, LaneChangeState.laneChangeStarting)
      # Advance 0.5s then trigger right BSD -> aborts to preLaneChange with next_lane_change=True
      for _ in range(10):
        t += DT_MDL
        dh.update(_cs(v_ego=25.0, right_blinker=True), True, 0.8, modeldata=md_in, now=t, ev4_shm=ev_clr, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
      t += DT_MDL
      dh.update(_cs(v_ego=25.0, right_blinker=True, right_bsd=True), True, 0.8, modeldata=md_in, now=t, ev4_shm=ev_clr, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
      self.assertEqual(dh.lane_change_state, LaneChangeState.preLaneChange)
      self.assertTrue(dh.next_lane_change)
      # Even after BSD clears for 2.0s with blinker still on, it must NOT silently auto-relaunch a 2nd lane change!
      for _ in range(40):
        t += DT_MDL
        dh.update(_cs(v_ego=25.0, right_blinker=True, right_bsd=False), True, 0.0, modeldata=md_in, now=t, ev4_shm=ev_clr, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
        self.assertEqual(dh.lane_change_state, LaneChangeState.preLaneChange)

      # Regression 2: Physical lane crossing finishes laneChangeStarting cleanly without hanging 6s
      dh2 = DesireHelper(enable_atc=True)
      t = 600.0
      dh2.update(_cs(v_ego=25.0), True, 0.0, modeldata=md_in, now=t, ev4_shm=ev_clr, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
      t += DT_MDL
      dh2.update(_cs(v_ego=25.0, right_blinker=True), True, 0.0, modeldata=md_in, now=t, ev4_shm=ev_clr, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
      t += DT_MDL
      dh2.update(_cs(v_ego=25.0, right_blinker=True), True, 0.0, modeldata=md_in, now=t, ev4_shm=ev_clr, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
      # Approach line then cross into new lane (right_y0 jumps 0.3 -> 3.1)
      md_near = _model_geom(left_y0=-3.0, right_y0=0.3, left_open=True, right_open=True)
      md_crossed = _model_geom(left_y0=-0.2, right_y0=3.1, left_open=True, right_open=True)
      for _ in range(20):
        t += DT_MDL
        dh2.update(_cs(v_ego=25.0, right_blinker=True), True, 0.25, modeldata=md_near, now=t, ev4_shm=ev_clr, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
      # Now cross and settle 0.5s with lc_prob=0.20 (previously hung until lc_prob < 0.02!)
      for _ in range(12):
        t += DT_MDL
        dh2.update(_cs(v_ego=25.0, right_blinker=True), True, 0.20, modeldata=md_crossed, now=t, ev4_shm=ev_clr, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
      self.assertEqual(dh2.lane_change_state, LaneChangeState.laneChangeFinishing)

    # Regression 3: Abort guard blocks CornerLaneCenterGuard from slamming into aborted direction,
    # and releases cleanly (crossed_after_abort=True) if vehicle already crossed the lane line!
    guard = LaneChangeAbortCurvatureGuard(dt=0.01)
    ds_z = [0.0] * 10
    ds_z[int(log.Desire.laneChangeLeft)] = 0.95
    md_before = SimpleNamespace(meta=SimpleNamespace(desireState=ds_z), laneLines=[SimpleNamespace(y=[-5.0]), SimpleNamespace(y=[-0.9]), SimpleNamespace(y=[2.5])])
    md_after_cross = SimpleNamespace(meta=SimpleNamespace(desireState=ds_z), laneLines=[SimpleNamespace(y=[-6.5]), SimpleNamespace(y=[-3.1]), SimpleNamespace(y=[0.4])])
    guard.update(lat_active=True, lc_state=LaneChangeState.laneChangeStarting, lc_dir=LaneChangeDirection.left, e2e_curv=-0.001, model_v2=md_before)
    active, _ = guard.update(lat_active=True, lc_state=LaneChangeState.preLaneChange, lc_dir=LaneChangeDirection.left, e2e_curv=-0.001, model_v2=md_before, shm_abort_dir="left")
    self.assertTrue(active)
    # Center guard trying to slam -0.0012 LEFT while left abort is active MUST be blocked to 0.0!
    self.assertEqual(guard.filter_center_guard_delta(-0.0012), 0.0)
    # Center guard nudging RIGHT (+0.0010) is capped to gentle +0.0005!
    self.assertAlmostEqual(guard.filter_center_guard_delta(0.0010), 0.0005, places=6)
    # Once vehicle physically crosses into new left lane (y jumps 0.9 -> 3.1), abort guard releases!
    active_post, _ = guard.update(lat_active=True, lc_state=LaneChangeState.off, lc_dir=LaneChangeDirection.none, e2e_curv=0.0003, model_v2=md_after_cross, shm_abort_dir="left")
    self.assertFalse(active_post)
    self.assertTrue(guard.crossed_after_abort)

  def test_smooth_lc_entry_post_lc_pingpong_guard_false_abort_and_manual_blinker_priority(self):
    # 1) LaneChangeCurvatureSmoother: prevents abrupt 10+ deg entry snap at 37 km/h while yielding on abort/driver steer
    sm = LaneChangeCurvatureSmoother(dt=0.01)
    prev = 0.0
    max_step = 0.0
    for _ in range(50):  # first 0.50s of sudden E2E step 0.0 -> -0.0046 (~10.5 deg)
      curv, active = sm.update(
        lat_active=True, lc_state=LaneChangeState.laneChangeStarting,
        v_ego=37.0 / 3.6, target_curv=-0.0046, prev_curv=prev, normal_tau=0.03,
      )
      self.assertTrue(active)
      max_step = max(max_step, abs(curv - prev))
      prev = curv
    # Bounded rate <= 0.0078 (1/m)/s and smooth ramp (not jumped to -0.0045 in 0.5s!)
    self.assertLessEqual(max_step, 0.000085)
    self.assertGreater(prev, -0.0036)
    # Emergency abort or driver override bypasses smoother immediately
    c_ab, act_ab = sm.update(
      lat_active=True, lc_state=LaneChangeState.laneChangeStarting,
      v_ego=20.0, target_curv=0.0030, prev_curv=-0.0020, normal_tau=0.03,
      abort_guard_active=True,
    )
    self.assertFalse(act_ab)
    self.assertAlmostEqual(c_ab, 0.0030, places=6)

    # 2) CornerLaneCenterGuard post-LC ping-pong fix (exact 000000b2--34 #20: 84 km/h, e2e=+0.00161 right, r_y0=+0.15m, no curb)
    clg = CornerLaneCenterGuard(dt=0.01)
    md_post_20 = SimpleNamespace(
      laneLines=[
        SimpleNamespace(y=[-6.8] * 33),
        SimpleNamespace(y=[-3.25] * 33, x=[float(i) for i in range(33)]),
        SimpleNamespace(y=[0.15] * 33, x=[float(i) for i in range(33)]),
        SimpleNamespace(y=[3.55] * 33),
      ],
      laneLineProbs=[0.8, 0.95, 0.95, 0.8],
      laneLineStds=[0.2, 0.12, 0.12, 0.2],
      roadEdges=[SimpleNamespace(y=[-5.5] * 33), SimpleNamespace(y=[4.5] * 33)],
      roadEdgeStds=[0.2, 0.2],
      position=None,
    )
    for _ in range(30):
      clg.update(True, 84.0 / 3.6, -0.0010, md_post_20, lane_changing=True, camera_offset=0.0, center_gain=1.0, straight_deadzone=0.15)
    worst_delta = 0.0
    for _ in range(150):  # 1.5s post-LC settle
      d = clg.update(True, 84.0 / 3.6, 0.00161, md_post_20, lane_changing=False, camera_offset=0.0, center_gain=1.0, straight_deadzone=0.15)
      if abs(d) > abs(worst_delta):
        worst_delta = d
      # Previously slammed -0.00440 (+10.1 deg left) reversing E2E! Now calm and NEVER reverses E2E sign!
      self.assertGreater(0.00161 + d, 0.0)
    self.assertLess(abs(worst_delta), 0.00055)

    # 2b) Unannounced lane-index swap (L:-0.84->-3.26, R:+2.45->+0.45 at 83 km/h after early blinker-off) resets post-LC ramp!
    clg_swap = CornerLaneCenterGuard(dt=0.01)
    md_before_swap = SimpleNamespace(
      laneLines=[
        SimpleNamespace(y=[-4.4] * 33),
        SimpleNamespace(y=[-0.84] * 33, x=[float(i) for i in range(33)]),
        SimpleNamespace(y=[2.45] * 33, x=[float(i) for i in range(33)]),
        SimpleNamespace(y=[5.8] * 33),
      ],
      laneLineProbs=[0.8, 0.95, 0.95, 0.8],
      laneLineStds=[0.2, 0.12, 0.12, 0.2],
      roadEdges=[SimpleNamespace(y=[-7.9] * 33), SimpleNamespace(y=[6.9] * 33)],
      roadEdgeStds=[0.2, 0.2],
      position=None,
    )
    for _ in range(5):
      clg_swap.update(True, 83.0 / 3.6, 0.0010, md_before_swap, lane_changing=False, camera_offset=0.0, center_gain=1.0, straight_deadzone=0.15)
    self.assertAlmostEqual(clg_swap._lc_ramp, 1.0, places=5)
    d_swap = clg_swap.update(True, 83.0 / 3.6, 0.0010, md_post_20, lane_changing=False, camera_offset=0.0, center_gain=1.0, straight_deadzone=0.15)
    self.assertLess(clg_swap._lc_ramp, 0.05)
    # Decays previous positive trim smoothly toward 0 without EVER slamming left (negative) after lane-index swap!
    self.assertGreater(d_swap, -0.0001)
    for _ in range(40):
      d_swap = clg_swap.update(True, 83.0 / 3.6, 0.0010, md_post_20, lane_changing=False, camera_offset=0.0, center_gain=1.0, straight_deadzone=0.15)
    self.assertLess(abs(d_swap), 0.0002)

    # 3) mutual_merge suppressed during ego yaw/steering AND never aborts mid-LC; 14m close_blocking never aborts mid-LC
    tr = Ev4MultiRadarTracker()
    t = 700.0
    tr._last_rx_mono = t
    tr._tracks[0x237] = [25.0, 6.2, 0.0, 80, -0.9, 6, t, "corner", 7.1]
    ev_yaw = tr.evaluate(t, v_ego_ms=25.0, steer_deg=-4.5, yaw_rate_dps=-2.4, left_blinker=True, right_blinker=False)
    self.assertFalse(ev_yaw["left_lane"]["mutual_merge"])

    dh_mid = DesireHelper(enable_atc=True)
    md_mid = _model_geom(left_y0=-1.8, right_y0=1.6, left_open=True, right_open=True)
    ev_clr = _ev4_shm(left_style="dashed", right_style="dashed", current_lane=2, lane_count=4)
    with patch("openpilot.selfdrive.controls.lib.desire_helper.ntune_common_enabled", side_effect=lambda k: k in ("autoLaneChange", "ev4ManualBlinkerPriority")), \
         patch("openpilot.selfdrive.controls.lib.desire_helper.ntune_common_get", return_value=0.0):
      dh_mid.update(_cs(v_ego=25.0), True, 0.0, modeldata=md_mid, now=t, ev4_shm=ev_clr, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
      t += DT_MDL
      dh_mid.update(_cs(v_ego=25.0, right_blinker=True), True, 0.0, modeldata=md_mid, now=t, ev4_shm=ev_clr, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
      t += DT_MDL
      dh_mid.update(_cs(v_ego=25.0, right_blinker=True), True, 0.0, modeldata=md_mid, now=t, ev4_shm=ev_clr, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
      self.assertEqual(dh_mid.lane_change_state, LaneChangeState.laneChangeStarting)
      # Mid-LC mutual_merge + 14m close_blocking MUST NOT falsely abort!
      ev_false_ab = _ev4_shm(
        right_style="dashed",
        multi_radar={"right_lane": {"mutual_merge": True, "close_blocking": True, "front_closest_d_m": 14.0}},
      )
      t += DT_MDL
      dh_mid.update(_cs(v_ego=25.0, right_blinker=True), True, 0.8, modeldata=md_mid, now=t, ev4_shm=ev_false_ab, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
      self.assertEqual(dh_mid.lane_change_state, LaneChangeState.laneChangeStarting)
      # Real side-by-side (d=4.5m) STILL aborts immediately!
      ev_real_ab = _ev4_shm(
        right_style="dashed",
        multi_radar={"right_lane": {"mutual_merge": False, "close_blocking": True, "front_closest_d_m": 4.5}},
      )
      t += DT_MDL
      dh_mid.update(_cs(v_ego=25.0, right_blinker=True), True, 0.8, modeldata=md_mid, now=t, ev4_shm=ev_real_ab, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
      self.assertEqual(dh_mid.lane_change_state, LaneChangeState.preLaneChange)

    # 4) Manual blinker priority (ev4ManualBlinkerPriority=True): executes across solid/centerline/14m/27kph,
    #    while STILL pausing on live OEM BSD and launching immediately once BSD clears!
    dh_man = DesireHelper(enable_atc=True)
    ev_yellow_14m = _ev4_shm(
      left_style="dashed_yellow", current_lane=1, lane_count=2, link_class=4,
      multi_radar={"left_lane": {"close_blocking": True, "front_closest_d_m": 14.0, "front_ttc_unsafe": True, "mutual_merge": True}},
    )
    t = 800.0
    with patch("openpilot.selfdrive.controls.lib.desire_helper.ntune_common_enabled", side_effect=lambda k: k in ("autoLaneChange", "ev4ManualBlinkerPriority", "ev4SolidLineBlock", "ev4KoreaLawGuard")), \
         patch("openpilot.selfdrive.controls.lib.desire_helper.ntune_common_get", return_value=0.0):
      # Live OEM BSD still blocks manual blinker safely
      dh_man.update(_cs(v_ego=27.0 / 3.6), True, 0.0, modeldata=md_mid, now=t, ev4_shm=ev_yellow_14m, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
      t += DT_MDL
      dh_man.update(_cs(v_ego=27.0 / 3.6, left_blinker=True, left_bsd=True), True, 0.0, modeldata=md_mid, now=t, ev4_shm=ev_yellow_14m, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
      t += DT_MDL
      dh_man.update(_cs(v_ego=27.0 / 3.6, left_blinker=True, left_bsd=True), True, 0.0, modeldata=md_mid, now=t, ev4_shm=ev_yellow_14m, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
      self.assertEqual(dh_man.lane_change_state, LaneChangeState.preLaneChange)
      # Moment OEM BSD clears -> immediately launches lane change even across dashed_yellow & 14m front car & 27 km/h!
      t += DT_MDL
      dh_man.update(_cs(v_ego=27.0 / 3.6, left_blinker=True, left_bsd=False), True, 0.0, modeldata=md_mid, now=t, ev4_shm=ev_yellow_14m, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
      self.assertEqual(dh_man.lane_change_state, LaneChangeState.laneChangeStarting)
      self.assertEqual(dh_man.desire, log.Desire.laneChangeLeft)
    self.assertEqual(ntune_defaults(GroupType.COMMON)["ev4ManualBlinkerPriority"], 1.0)

  def test_manual_blinker_priority_enforces_min_safety_solid_bus_tunnel_space_curve(self):
    md_open = _model_geom(left_y0=-1.8, right_y0=1.6, left_open=True, right_open=True)
    md_closed = _model_geom(left_y0=-1.8, right_y0=1.6, left_open=True, right_open=False)
    on_keys = ("autoLaneChange", "ev4ManualBlinkerPriority", "ev4SolidLineBlock", "ev4BusLaneBlock", "ev4KoreaLawGuard")

    cases = [
      ("solid_white", _ev4_shm(right_style="solid_white", current_lane=2, lane_count=3), md_open, 0.0, "실선 대기"),
      ("blue_solid", _ev4_shm(right_style="blue_solid", current_lane=2, lane_count=3), md_open, 0.0, "버스전용차로 대기"),
      ("blue_dashed", _ev4_shm(right_style="blue_dashed", current_lane=2, lane_count=3), md_open, 0.0, "버스전용차로 대기"),
      ("tunnel_active", _ev4_shm(right_style="dashed", current_lane=2, lane_count=3, tunnel_active=True), md_open, 0.0, "터널 대기"),
      ("no_space", _ev4_shm(right_style="dashed", current_lane=2, lane_count=3), md_closed, 0.0, "차로 공간 대기"),
      ("sharp_curve", _ev4_shm(right_style="dashed", current_lane=2, lane_count=3), md_open, 0.005, "급커브 대기"),
    ]
    with patch("openpilot.selfdrive.controls.lib.desire_helper.ntune_common_enabled", side_effect=lambda k: k in on_keys), \
         patch("openpilot.selfdrive.controls.neokii.atc_controller.ntune_common_enabled", side_effect=lambda k: k in on_keys), \
         patch("openpilot.selfdrive.controls.lib.desire_helper.ntune_common_get", return_value=0.0):
      for name, ev, md, curv, expected_reason in cases:
        with self.subTest(case=name):
          dh = DesireHelper(enable_atc=True)
          t = 900.0
          dh.update(_cs(v_ego=22.0), True, 0.0, modeldata=md, now=t, ev4_shm=ev, nda_shm={}, blinker_shm={}, curvature=curv, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
          for _ in range(3):
            t += DT_MDL
            dh.update(_cs(v_ego=22.0, right_blinker=True), True, 0.0, modeldata=md, now=t, ev4_shm=ev, nda_shm={}, blinker_shm={}, curvature=curv, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
          self.assertEqual(dh.lane_change_state, LaneChangeState.preLaneChange)
          self.assertEqual(dh.manual_blocked_reason, expected_reason)

      # Intentional driver steering torque overrides solid_white immediately when BSD is clear...
      dh_ovr = DesireHelper(enable_atc=True)
      ev_solid = _ev4_shm(right_style="solid_white", current_lane=2, lane_count=3)
      t = 950.0
      dh_ovr.update(_cs(v_ego=22.0), True, 0.0, modeldata=md_open, now=t, ev4_shm=ev_solid, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
      t += DT_MDL
      dh_ovr.update(_cs(v_ego=22.0, right_blinker=True, steering_pressed=True, steering_torque=-5.0), True, 0.0, modeldata=md_open, now=t, ev4_shm=ev_solid, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
      t += DT_MDL
      dh_ovr.update(_cs(v_ego=22.0, right_blinker=True, steering_pressed=True, steering_torque=-5.0), True, 0.0, modeldata=md_open, now=t, ev4_shm=ev_solid, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
      self.assertEqual(dh_ovr.lane_change_state, LaneChangeState.laneChangeStarting)

      # ...but live OEM BSD STILL blocks even with driver steering torque!
      dh_bsd = DesireHelper(enable_atc=True)
      t = 970.0
      dh_bsd.update(_cs(v_ego=22.0), True, 0.0, modeldata=md_open, now=t, ev4_shm=ev_solid, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
      t += DT_MDL
      dh_bsd.update(_cs(v_ego=22.0, right_blinker=True, right_bsd=True, steering_pressed=True, steering_torque=-5.0), True, 0.0, modeldata=md_open, now=t, ev4_shm=ev_solid, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
      t += DT_MDL
      dh_bsd.update(_cs(v_ego=22.0, right_blinker=True, right_bsd=True, steering_pressed=True, steering_torque=-5.0), True, 0.0, modeldata=md_open, now=t, ev4_shm=ev_solid, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
      self.assertEqual(dh_bsd.lane_change_state, LaneChangeState.preLaneChange)

      # Solid-line 1.2s hysteresis hold: clearing solid_white -> dashed holds <1.2s, then launches >=1.2s
      dh_hold = DesireHelper(enable_atc=True)
      ev_dashed = _ev4_shm(right_style="dashed", current_lane=2, lane_count=3)
      t = 1000.0
      dh_hold.update(_cs(v_ego=22.0), True, 0.0, modeldata=md_open, now=t, ev4_shm=ev_solid, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
      t += DT_MDL
      dh_hold.update(_cs(v_ego=22.0, right_blinker=True), True, 0.0, modeldata=md_open, now=t, ev4_shm=ev_solid, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
      self.assertEqual(dh_hold.lane_change_state, LaneChangeState.preLaneChange)
      # Switch to dashed: still inside 1.2s solid hold at t+0.5s
      t += 0.5
      dh_hold.update(_cs(v_ego=22.0, right_blinker=True), True, 0.0, modeldata=md_open, now=t, ev4_shm=ev_dashed, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
      self.assertEqual(dh_hold.lane_change_state, LaneChangeState.preLaneChange)
      self.assertEqual(dh_hold.manual_blocked_reason, "실선 대기")
      # After >1.2s since solid was last seen -> launches smoothly!
      t += 0.9
      dh_hold.update(_cs(v_ego=22.0, right_blinker=True), True, 0.0, modeldata=md_open, now=t, ev4_shm=ev_dashed, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
      self.assertEqual(dh_hold.lane_change_state, LaneChangeState.laneChangeStarting)


if __name__ == "__main__":
  unittest.main()
