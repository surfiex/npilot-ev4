import math
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.hyundai.carcontroller import (
  SPAS_ASSIST_RATE_DEG_PER_TICK,
  apply_steer_angle_limits_physics,
)
from opendbc.car.structs import CarParams
from openpilot.cereal import log
from openpilot.common.realtime import DT_CTRL, DT_MDL
from openpilot.selfdrive.controls.lib.desire_helper import (
  DesireHelper,
  MANUAL_LOW_SPEED_TURN_MIN_MS,
)
from openpilot.selfdrive.controls.lib.longcontrol import (
  BRAKE_COMP_MAX,
  LongControl,
  LongCtrlState,
  SLOPE_COMP_MAX,
  long_control_state_trans,
)
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import (
  LEAD_DANGER_FACTOR,
  STOP_DISTANCE,
)
from openpilot.selfdrive.controls.neokii.atc_controller import (
  ATC_CITY_TURN_TARGET_KPH,
  ATC_MODE_FULL,
  ATC_MODE_OFF,
  Ev4AtcController,
)
from openpilot.selfdrive.controls.neokii.lane_planner import CornerLaneCenterGuard


def _make_ev4_cp(brand="hyundai", ki_v=0.0):
  cp = CarParams.new_message()
  cp.brand = brand
  cp.stopAccel = -2.0
  cp.longitudinalTuning.kiBP = [0.0]
  cp.longitudinalTuning.kiV = [ki_v]
  return cp


def _make_cs(*, v_ego=5.0, a_ego=0.0, brake_pressed=False, standstill=False,
             left_blinker=False, right_blinker=False, left_bsd=False, right_bsd=False,
             steering_angle_deg=0.0, steering_pressed=False, steering_torque=0.0):
  return SimpleNamespace(
    vEgo=v_ego,
    vEgoRaw=v_ego,
    aEgo=a_ego,
    brakePressed=brake_pressed,
    gasPressed=False,
    standstill=standstill,
    leftBlinker=left_blinker,
    rightBlinker=right_blinker,
    leftBlindspot=left_bsd,
    rightBlindspot=right_bsd,
    steeringAngleDeg=steering_angle_deg,
    steeringPressed=steering_pressed,
    steeringTorque=steering_torque,
    gearShifter="drive",
    canValid=True,
    cruiseState=SimpleNamespace(standstill=standstill, enabled=True, available=True),
  )


def _make_lead(*, present=True, d_rel=5.0, v_lead=0.0, v_lead_k=0.0, radar=True):
  return SimpleNamespace(
    present=present,
    dRel=d_rel,
    vLead=v_lead,
    vLeadK=v_lead_k,
    aLeadK=0.0,
    aLeadTau=1.0,
    modelProb=0.95,
    radar=radar,
  )


def _make_wide_md(*, l_y0=-1.7, r_y0=1.7, l_p=0.9, r_p=0.9, l_std=0.2, r_std=0.2,
                  re_l0=-5.5, re_r0=5.5, re_l_std=0.3, re_r_std=0.3,
                  outer_l_y0=-5.1, outer_r_y0=5.1, outer_l_p=0.8, outer_r_p=0.8):
  n = 33
  return SimpleNamespace(
    laneLines=[
      SimpleNamespace(y=[outer_l_y0] * n),
      SimpleNamespace(y=[l_y0] * n),
      SimpleNamespace(y=[r_y0] * n),
      SimpleNamespace(y=[outer_r_y0] * n),
    ],
    laneLineProbs=[outer_l_p, l_p, r_p, outer_r_p],
    laneLineStds=[0.3, l_std, r_std, 0.3],
    roadEdges=[
      SimpleNamespace(y=[re_l0] * n),
      SimpleNamespace(y=[re_r0] * n),
    ],
    roadEdgeStds=[re_l_std, re_r_std],
    position=SimpleNamespace(yStd=[0.2] * n),
  )


def _make_ev4_shm(*, left_style="dashed", left_yellow=False, left_solid=False,
                  current_lane=2, lane_count=3, lane_pos_valid=True,
                  tbt_active=False, tbt_dir="none", tbt_dist_m=0.0, link_class=4):
  return {
    "lane_cam": {
      "available": True,
      "left_style": left_style,
      "right_style": "dashed",
      "left_yellow": left_yellow,
      "left_solid": left_solid,
      "right_solid": False,
      "left_blue": False,
      "right_blue": False,
      "left_undecided": False,
      "right_undecided": False,
      "current_lane": current_lane,
      "lane_count": lane_count,
      "lane_pos_valid": lane_pos_valid,
    },
    "tbt": {
      "active": tbt_active,
      "direction": tbt_dir,
      "dist_m": tbt_dist_m,
      "label": "좌회전" if tbt_dir == "left" else "",
      "mode": "stock",
    },
    "adasis": {
      "available": True,
      "link_class": link_class,
      "road_class": 4,
      "tunnel_active": False,
    },
    "rear_radar": {},
    "multi_radar": {},
    "tsr": {},
  }


class TestNPilotItems1To6(unittest.TestCase):
  def test_item1_brake_comp_integrates_caps_decays_and_resets(self):
    lc = LongControl(_make_ev4_cp(brand="hyundai", ki_v=0.0))
    self.assertTrue(lc.brake_comp_enabled)
    # Disabled when kiV is non-zero or non-hyundai
    self.assertFalse(LongControl(_make_ev4_cp(brand="hyundai", ki_v=0.1)).brake_comp_enabled)
    self.assertFalse(LongControl(_make_ev4_cp(brand="toyota", ki_v=0.0)).brake_comp_enabled)

    with patch("openpilot.selfdrive.controls.lib.longcontrol.ntune_scc_get", side_effect=lambda k: 0.35 if k == "longActuatorDelay" else 1.0):
      # Request -1.5 m/s^2, car only delivers -1.0 m/s^2 (0.5 m/s^2 shortfall)
      cs_short = _make_cs(v_ego=5.0, a_ego=-1.0)
      for _ in range(300):  # 3.0 s at 100 Hz
        bc = lc.update_brake_comp(cs_short, -1.5)
      self.assertAlmostEqual(bc, BRAKE_COMP_MAX, places=3)

      # Decays smoothly when not braking
      cs_free = _make_cs(v_ego=5.0, a_ego=0.2)
      for _ in range(25):  # 0.25 s at 1.0/s -> -0.25
        bc_dec = lc.update_brake_comp(cs_free, 0.2)
      self.assertLess(bc_dec, BRAKE_COMP_MAX - 0.2)

      # Resets cleanly in stopping
      lc.update(True, cs_short, -1.0, True, (-3.5, 2.0))
      self.assertEqual(lc.brake_comp, 0.0)
      self.assertEqual(lc.a_target_hist, [])

  def test_item2_close_stop_constant_and_logic(self):
    from openpilot.selfdrive.controls.lib import longitudinal_planner as lp
    self.assertEqual(lp.CLOSE_STOP_DIST, 3.0)
    self.assertEqual(lp.CLOSE_STOP_V_EGO, 0.6)
    self.assertEqual(lp.CLOSE_STOP_V_LEAD, 0.5)
    # Verify exact condition wired in LongitudinalPlanner.update
    import inspect
    src = inspect.getsource(lp.LongitudinalPlanner.update)
    self.assertIn("CLOSE_STOP_DIST", src)
    self.assertIn("CLOSE_STOP_V_EGO", src)
    self.assertIn("CLOSE_STOP_V_LEAD", src)

  def test_item3_close_lead_vleadk_launch_guard(self):
    stopped_close = _make_lead(present=True, d_rel=5.0, v_lead=0.05, v_lead_k=0.05)
    moving_close = _make_lead(present=True, d_rel=5.0, v_lead=0.35, v_lead_k=0.35)
    stopped_far = _make_lead(present=True, d_rel=15.0, v_lead=0.0, v_lead_k=0.0)

    # Close stopped lead holds stopping
    self.assertEqual(
      long_control_state_trans(True, LongCtrlState.stopping, False, False, False, lead=stopped_close),
      LongCtrlState.stopping,
    )
    # Close moving lead releases to pid
    self.assertEqual(
      long_control_state_trans(True, LongCtrlState.stopping, False, False, False, lead=moving_close),
      LongCtrlState.pid,
    )
    # Far lead (>=10 m) does NOT block launch
    self.assertEqual(
      long_control_state_trans(True, LongCtrlState.stopping, False, False, False, lead=stopped_far),
      LongCtrlState.pid,
    )

  def test_item4_lead_danger_factor_close_range_ramp(self):
    # Verify exact formula matches nPilotOS ramp inside PARAM_DIM=6 without ACADOS rebuild
    import inspect
    from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib import long_mpc
    self.assertEqual(long_mpc.PARAM_DIM, 6)
    src = inspect.getsource(long_mpc.LongitudinalMpc.update)
    self.assertIn("[STOP_DISTANCE, 10.], [0.85, LEAD_DANGER_FACTOR]", src)
    self.assertIn("danger_factors = np.full(N + 1, lead_danger_factor", src)
    self.assertIn("self.params[:,5] = danger_factors", src)
    self.assertAlmostEqual(float(np.interp(STOP_DISTANCE, [STOP_DISTANCE, 10.0], [0.85, LEAD_DANGER_FACTOR])), 0.85, places=4)
    self.assertAlmostEqual(float(np.interp(10.0, [STOP_DISTANCE, 10.0], [0.85, LEAD_DANGER_FACTOR])), LEAD_DANGER_FACTOR, places=4)
    self.assertAlmostEqual(float(np.interp(15.0, [STOP_DISTANCE, 10.0], [0.85, LEAD_DANGER_FACTOR])), LEAD_DANGER_FACTOR, places=4)

  def test_item5_modeld_action_lat_smooth_tapers_on_turns(self):
    import openpilot.selfdrive.modeld.modeld as modeld_mod
    prev = log.ModelDataV2.Action(desiredCurvature=0.0, desiredAcceleration=0.0, shouldStop=False)
    # Straight low-speed (4 m/s, curv = 0.005): damped strongly by ~0.16 s tau
    out_straight = {'action': np.array([[0.005 * 16.0, 0.0]], dtype=np.float32)}
    act_s = modeld_mod.get_action_from_model(out_straight, prev, 0.3, 0.5, 4.0)
    self.assertLess(act_s.desiredCurvature, 0.0025)
    # High speed (10 m/s): no extra lag
    out_fast = {'action': np.array([[0.005 * 100.0, 0.0]], dtype=np.float32)}
    act_f = modeld_mod.get_action_from_model(out_fast, prev, 0.3, 0.5, 10.0)
    self.assertAlmostEqual(act_f.desiredCurvature, 0.005, places=5)
    # Sharp 4-way intersection left turn at 4 m/s (curv = -0.06): zero extra lag!
    out_turn = {'action': np.array([[-0.06 * 16.0, 0.0]], dtype=np.float32)}
    act_t = modeld_mod.get_action_from_model(out_turn, prev, 0.3, 0.5, 4.0)
    self.assertAlmostEqual(act_t.desiredCurvature, -0.06, places=5)

  def test_item6_slope_comp_downhill_vs_flat_uphill(self):
    lc = LongControl(_make_ev4_cp(brand="hyundai", ki_v=0.0))
    # Downhill -0.08 rad (~ -4.6 deg)
    for _ in range(500):
      lc.update_slope_est(-0.08)
    self.assertLess(lc.slope_accel, -0.5)
    comp_low = lc.get_slope_comp(-0.8, 8.0)
    self.assertGreater(comp_low, 0.15)
    self.assertLessEqual(comp_low, SLOPE_COMP_MAX)
    # High speed (>= 20 m/s) tapers to 0
    self.assertAlmostEqual(lc.get_slope_comp(-0.8, 22.0), 0.0, places=5)
    # Positive accel target -> 0
    self.assertAlmostEqual(lc.get_slope_comp(0.2, 8.0), 0.0, places=5)
    # Flat/uphill -> 0
    lc_up = LongControl(_make_ev4_cp(brand="hyundai", ki_v=0.0))
    for _ in range(500):
      lc_up.update_slope_est(0.08)
    self.assertAlmostEqual(lc_up.get_slope_comp(-0.8, 8.0), 0.0, places=5)


class TestFourWayIntersectionLeftTurn(unittest.TestCase):
  def test_left_blinker_27kph_solid_yellow_blocks_lc_and_emits_turn_left(self):
    dh = DesireHelper(enable_atc=True)
    md = _make_wide_md()
    ev = _make_ev4_shm(left_style="solid_yellow", left_yellow=True, left_solid=True, current_lane=1, lane_count=3)
    with patch("openpilot.selfdrive.controls.lib.desire_helper.ntune_common_enabled",
               side_effect=lambda k: k in ("autoLaneChange", "manualLowSpeedTurn", "ev4ManualBlinkerPriority")), \
         patch("openpilot.selfdrive.controls.lib.desire_helper.ntune_common_get",
               side_effect=lambda k: 25.0 if k == "ev4SpasSteerMaxKph" else 0.0):
      t = 100.0
      dh.update(_make_cs(v_ego=27.0 * CV.KPH_TO_MS), True, 0.0, modeldata=md, now=t, ev4_shm=ev, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
      t += DT_MDL
      dh.update(_make_cs(v_ego=27.0 * CV.KPH_TO_MS, left_blinker=True), True, 0.0, modeldata=md, now=t, ev4_shm=ev, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
      self.assertEqual(dh.lane_change_state, log.LaneChangeState.off)
      self.assertEqual(dh.desire, log.Desire.turnLeft)
      # Direct shield check even with manual_priority=True
      ok, reason, hard = dh.atc.check_manual_side_shield(
        side="left", bsd_active=False, bsd_hold_active=False, geom_available=True,
        curvature=0.0, now=t, ev4_shm=ev, manual_priority=True,
      )
      self.assertFalse(ok)
      self.assertTrue(hard)
      self.assertIn("중앙선", reason)

  def test_wide_intersection_22kph_latch_spas_hold_and_no_exit_double_pulse(self):
    dh = DesireHelper(enable_atc=True)
    md = _make_wide_md()  # geom_avail_turn = True
    ev = _make_ev4_shm(left_style="dashed", current_lane=2, lane_count=3)
    with patch("openpilot.selfdrive.controls.lib.desire_helper.ntune_common_enabled",
               side_effect=lambda k: k in ("autoLaneChange", "manualLowSpeedTurn", "ev4ManualBlinkerPriority")), \
         patch("openpilot.selfdrive.controls.lib.desire_helper.ntune_common_get",
               side_effect=lambda k: 25.0 if k == "ev4SpasSteerMaxKph" else 0.0):
      t = 200.0
      # Red light standstill (< MANUAL_LOW_SPEED_TURN_MIN_MS) does NOT fire prematurely
      dh.update(_make_cs(v_ego=0.2, left_blinker=True), True, 0.0, modeldata=md, now=t, ev4_shm=ev, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
      self.assertEqual(dh.desire, log.Desire.none)

      # Rolling off at 22 km/h across wide intersection fires turnLeft and latches
      t += DT_MDL
      dh.update(_make_cs(v_ego=22.0 * CV.KPH_TO_MS, left_blinker=True, steering_angle_deg=10.0), True, 0.0, modeldata=md, now=t, ev4_shm=ev, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
      self.assertEqual(dh.desire, log.Desire.turnLeft)
      self.assertGreaterEqual(MANUAL_LOW_SPEED_TURN_MIN_MS, 0.8)

      # Deep into turn past 155 deg (e.g. 240 deg) while SPAS enabled -> stays latched!
      t += DT_MDL
      dh.update(_make_cs(v_ego=18.0 * CV.KPH_TO_MS, left_blinker=True, steering_angle_deg=240.0), True, 0.0, modeldata=md, now=t, ev4_shm=ev, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
      self.assertEqual(dh.desire, log.Desire.turnLeft)

      # Unwind back below 55 deg -> completes cleanly & suppresses exit double-pulse!
      t += DT_MDL
      dh.update(_make_cs(v_ego=22.0 * CV.KPH_TO_MS, left_blinker=True, steering_angle_deg=40.0), True, 0.0, modeldata=md, now=t, ev4_shm=ev, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
      self.assertEqual(dh.desire, log.Desire.none)
      t += DT_MDL
      dh.update(_make_cs(v_ego=23.0 * CV.KPH_TO_MS, left_blinker=True, steering_angle_deg=25.0), True, 0.0, modeldata=md, now=t, ev4_shm=ev, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_OFF, publish_atc_shm=False)
      self.assertEqual(dh.desire, log.Desire.none)

  def test_corner_lane_guard_does_not_fight_left_turn_painted_lines_but_keeps_curb(self):
    g = CornerLaneCenterGuard(DT_CTRL)
    # Painted guide line right next to car left side (-0.5 m), wide physical road edge (-5.0 m)
    md_guide = _make_wide_md(l_y0=-0.5, r_y0=2.5, l_p=0.95, r_p=0.5, l_std=0.2, r_std=0.4, re_l0=-5.0, re_r0=5.0)
    delta = 0.0
    for _ in range(40):
      delta = g.update(True, 6.0, -0.07, md_guide, inside_curb_only_side="left", turn_desire_active=True)
    self.assertAlmostEqual(delta, 0.0, places=4)

    # Genuine close physical left curb (-0.9 m, std=0.3) STILL pushes right
    g2 = CornerLaneCenterGuard(DT_CTRL)
    md_curb = _make_wide_md(l_y0=-0.5, r_y0=2.5, l_p=0.95, r_p=0.5, l_std=0.2, r_std=0.4,
                            re_l0=-0.9, re_r0=5.0, re_l_std=0.3, re_r_std=0.3)
    delta_curb = 0.0
    for _ in range(40):
      delta_curb = g2.update(True, 6.0, -0.07, md_curb, inside_curb_only_side="left", turn_desire_active=True)
    self.assertGreater(delta_curb, 0.002)

  def test_steer_angle_limits_crisp_intersection_turn_with_high_y_std_and_low_scale(self):
    md_uncert = SimpleNamespace(position=SimpleNamespace(yStd=[0.5] * 20))
    cmd = apply_steer_angle_limits_physics(
      170.0, 70.0, 18.0 * CV.KPH_TO_MS, 70.0, True, 2.82, 14.1, 176.7,
      model_v2=md_uncert, angle_rate_scale=0.84,
    )
    self.assertGreaterEqual(cmd - 70.0, 2.5)
    self.assertLessEqual(SPAS_ASSIST_RATE_DEG_PER_TICK, 3.5)
    self.assertAlmostEqual(SPAS_ASSIST_RATE_DEG_PER_TICK, 1.8, places=3)

  def test_atc_branch2_city_left_turn_decel_and_spas_ceiling(self):
    atc = Ev4AtcController()
    ev = _make_ev4_shm(tbt_active=True, tbt_dir="left", tbt_dist_m=30.0, current_lane=1, lane_count=3)
    with patch("openpilot.selfdrive.controls.neokii.atc_controller.ntune_common_get",
               side_effect=lambda k: 25.0 if k == "ev4SpasSteerMaxKph" else 0.0):
      dec = atc.update(
        _make_cs(v_ego=20.0 * CV.KPH_TO_MS, steering_angle_deg=165.0),
        True,
        now=300.0,
        ev4_shm=ev,
        nda_shm={},
        atc_mode=ATC_MODE_FULL,
        publish_shm=False,
      )
    self.assertTrue(dec.active)
    self.assertEqual(dec.action, "turn_left")
    self.assertTrue(dec.gates_clear)  # Not dropped at 155 deg when SPAS1 enabled!
    self.assertGreater(dec.target_speed_kph, 0.0)
    self.assertLessEqual(dec.target_speed_kph, 35.0)
    self.assertEqual(ATC_CITY_TURN_TARGET_KPH, 21.0)


if __name__ == "__main__":
  unittest.main()
