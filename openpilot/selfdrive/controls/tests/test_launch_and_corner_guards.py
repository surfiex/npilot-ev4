import math
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from opendbc.car import Bus
from opendbc.car.hyundai.carcontroller import CarController, apply_steer_angle_limits_physics
from opendbc.car.hyundai.values import CAR, HyundaiFlags
from opendbc.car.structs import CarParams
from openpilot.cereal import log
from openpilot.common.realtime import DT_CTRL, DT_MDL
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.selfdrive.controls.lib.drive_helpers import laneless_curvature_smooth_tau
from openpilot.selfdrive.controls.lib.longcontrol import LongControl, LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_planner import StandstillLeadLaunchGuard
from openpilot.selfdrive.controls.neokii.lane_planner import CornerLaneCenterGuard
from openpilot.selfdrive.selfdrived.events import Events, ET, EventName, AudibleAlert, TEMP_STEER_WARNING_DELAY_FRAMES


def _make_model_v2(l_y0=-1.7, r_y0=1.7, l_p=0.9, r_p=0.9, l_std=0.15, r_std=0.15,
                   re_l0=-5.0, re_r0=5.0, re_l_std=0.3, re_r_std=0.3):
  return SimpleNamespace(
    laneLines=[
      SimpleNamespace(y=[-5.0]),
      SimpleNamespace(y=[l_y0]),
      SimpleNamespace(y=[r_y0]),
      SimpleNamespace(y=[5.0]),
    ],
    laneLineProbs=[0.0, l_p, r_p, 0.0],
    laneLineStds=[1.0, l_std, r_std, 1.0],
    roadEdges=[
      SimpleNamespace(y=[re_l0]),
      SimpleNamespace(y=[re_r0]),
    ],
    roadEdgeStds=[re_l_std, re_r_std],
    position=SimpleNamespace(yStd=[0.1] * 15),
  )


def _make_lead(present=True, radar=True, d_rel=4.5, v_lead=0.0):
  return SimpleNamespace(present=present, radar=radar, dRel=d_rel, vLead=v_lead)


class TestStandstillLeadLaunchGuard(unittest.TestCase):
  def test_no_false_launch_at_red_light_or_stationary_noise(self):
    g = StandstillLeadLaunchGuard()
    # No lead at red light
    for _ in range(10):
      self.assertFalse(g.update(False, 0.0, True, _make_lead(present=False), 1.0, False, -0.06, False, 15.0, False, DT_MDL))
    # Vision-only lead (radar=False) must NOT override E2E
    for _ in range(10):
      self.assertFalse(g.update(False, 0.0, True, _make_lead(present=True, radar=False, d_rel=6.0, v_lead=2.0), 1.0, False, -0.06, False, 15.0, False, DT_MDL))
    # Stationary radar noise (+-0.15 m, vLead < 0.15) must NOT trigger
    for d in (4.3, 4.4, 4.35, 4.45, 4.3, 4.42):
      self.assertFalse(g.update(False, 0.0, True, _make_lead(d_rel=d, v_lead=0.1), 0.5, False, -0.06, False, 15.0, False, DT_MDL))

  def test_releases_e2e_hold_when_radar_lead_departs(self):
    g = StandstillLeadLaunchGuard()
    # Arm while stopped behind radar lead at 4.3 m (s13 / s16 scenario)
    for _ in range(5):
      self.assertFalse(g.update(False, 0.0, True, _make_lead(d_rel=4.3, v_lead=0.0), -0.05, True, -0.06, False, 15.0, False, DT_MDL))
    # Lead pulls away (d=4.9 m, vLead=1.2 m/s), MPC says go (+0.6), E2E still stuck at -0.06
    res = [g.update(False, 0.0, True, _make_lead(d_rel=4.9 + 0.1 * i, v_lead=1.2), 0.6, False, -0.06, False, 15.0, False, DT_MDL)
           for i in range(4)]
    self.assertFalse(res[0])
    self.assertFalse(res[1])
    self.assertTrue(res[2])
    self.assertTrue(res[3])
    # Immediately cancels if radar lead disappears (e.g. intersection red light behind departing lead)
    self.assertFalse(g.update(False, 0.2, False, _make_lead(present=False), 0.8, False, -0.06, False, 15.0, False, DT_MDL))

  def test_never_overrides_active_e2e_braking(self):
    g = StandstillLeadLaunchGuard()
    for _ in range(3):
      g.update(False, 0.0, True, _make_lead(d_rel=4.5, v_lead=0.0), -0.05, True, -0.05, False, 15.0, False, DT_MDL)
    for _ in range(6):
      self.assertFalse(g.update(False, 0.0, True, _make_lead(d_rel=6.0, v_lead=1.5), 0.8, False, -0.60, False, 15.0, False, DT_MDL))


class TestLongControlLaunchBoost(unittest.TestCase):
  def _make_lc(self):
    CP = CarParams.new_message()
    CP.stopAccel = -2.0
    CP.longitudinalTuning.kiBP = [0.0]
    CP.longitudinalTuning.kiV = [0.1]
    return LongControl(CP)

  def test_breakout_boost_ramps_and_fades_cleanly(self):
    lc = self._make_lc()
    cs_stop = SimpleNamespace(vEgo=0.0, aEgo=0.0, brakePressed=False, cruiseState=SimpleNamespace(standstill=False))
    # Enter stopping first
    lc.update(True, cs_stop, -0.1, True, (-3.5, 2.0))
    self.assertEqual(lc.long_control_state, LongCtrlState.stopping)
    # Transition to pid with weak a_target=+0.16 (typical E2E start)
    out = 0.0
    for _ in range(25):  # 0.25 s at 100 Hz
      out = lc.update(True, cs_stop, 0.16, False, (-3.5, 2.0))
    self.assertEqual(lc.long_control_state, LongCtrlState.pid)
    self.assertGreaterEqual(out, 0.54)
    # As speed rises past 0.8 m/s, boost disarms and returns normal low accel
    cs_roll = SimpleNamespace(vEgo=0.85, aEgo=0.16, brakePressed=False, cruiseState=SimpleNamespace(standstill=False))
    out_roll = lc.update(True, cs_roll, 0.16, False, (-3.5, 2.0))
    self.assertLess(out_roll, 0.25)

  def test_breakout_boost_respects_decel_assist_zero_upper_limit(self):
    lc = self._make_lc()
    cs_stop = SimpleNamespace(vEgo=0.0, aEgo=0.0, brakePressed=False, cruiseState=SimpleNamespace(standstill=False))
    lc.update(True, cs_stop, -0.1, True, (-2.2, 0.0))
    out = lc.update(True, cs_stop, 0.0, False, (-2.2, 0.0))
    self.assertLessEqual(out, 0.0)

  def test_stopping_decel_never_stalls_at_minus_0_6_and_honors_urgent_target(self):
    lc = self._make_lc()
    cs_creep = SimpleNamespace(vEgo=0.55, aEgo=-0.2, brakePressed=False, cruiseState=SimpleNamespace(standstill=False))
    # Enter stopping from -0.3 m/s^2; must ramp past -0.6 cleanly within 1.2s (no 0.05 m/s^3 stall)
    lc.last_output_accel = -0.3
    out = -0.3
    for _ in range(120):  # 1.2s at 100 Hz
      out = lc.update(True, cs_creep, -0.3, True, (-3.5, 2.0))
    self.assertEqual(lc.long_control_state, LongCtrlState.stopping)
    self.assertLess(out, -1.0)
    # Urgent planner braking target (-1.8 m/s^2) while moving must pull stopping decel down promptly
    lc2 = self._make_lc()
    lc2.last_output_accel = -0.2
    for _ in range(60):  # 0.6s
      out2 = lc2.update(True, cs_creep, -1.8, True, (-3.5, 2.0))
    self.assertLess(out2, -1.0)


class TestCornerLaneCenterGuard(unittest.TestCase):
  def test_zero_on_straight_and_lane_change(self):
    g = CornerLaneCenterGuard(DT_CTRL)
    md = _make_model_v2(l_y0=-1.55, r_y0=1.85)  # +0.15 m offset on straight (< 0.35 m deadzone)
    for _ in range(30):
      delta = g.update(True, 15.0, 0.001, md, lane_changing=False, camera_offset=0.0,
                       center_gain=1.0, straight_deadzone=0.15)
    self.assertAlmostEqual(delta, 0.0, places=5)
    # Lane change decays to 0 even with large offset
    md_off = _make_model_v2(l_y0=-2.8, r_y0=0.6)
    for _ in range(80):
      delta = g.update(True, 15.0, 0.015, md_off, lane_changing=True, camera_offset=0.0)
    self.assertAlmostEqual(delta, 0.0, places=4)

  def test_right_curve_inside_cutting_steers_left(self):
    g = CornerLaneCenterGuard(DT_CTRL)
    # s38 scenario: right curve (e2eC=+0.015), car pushed right (L=-3.16, R=+0.44 -> off=-1.36 m)
    md = _make_model_v2(l_y0=-3.16, r_y0=0.44, l_p=0.86, r_p=0.97, l_std=0.30, r_std=0.17)
    delta = 0.0
    for _ in range(50):
      delta = g.update(True, 14.0, 0.015, md, lane_changing=False, camera_offset=0.0,
                       center_gain=1.0, straight_deadzone=0.15)
    # Must steer strongly LEFT (negative delta_curv reduces positive right curvature) and stay bounded
    self.assertLess(delta, -0.0045)
    self.assertGreaterEqual(delta, -0.0085)

  def test_left_curve_inside_cutting_steers_right(self):
    g = CornerLaneCenterGuard(DT_CTRL)
    # s25 left curve (e2eC=-0.020), car pushed left (L=-0.45, R=+2.55 -> off=+1.05 m)
    md = _make_model_v2(l_y0=-0.45, r_y0=2.55, l_p=0.75, r_p=0.85, l_std=0.25, r_std=0.25)
    delta = 0.0
    for _ in range(50):
      delta = g.update(True, 10.0, -0.020, md, lane_changing=False, camera_offset=0.0,
                       center_gain=1.0, straight_deadzone=0.15)
    # Must steer strongly RIGHT (positive delta_curv reduces negative left curvature)
    self.assertGreater(delta, 0.0055)
    self.assertLessEqual(delta, 0.0105)

  def test_single_inside_line_and_road_edge_guard(self):
    g = CornerLaneCenterGuard(DT_CTRL)
    # Outer left line faded (P=0.15), inside right line strong (P=0.92, R=+0.60 m)
    md_single = _make_model_v2(l_y0=-2.8, r_y0=0.60, l_p=0.15, r_p=0.92, l_std=0.9, r_std=0.15)
    delta = 0.0
    for _ in range(50):
      delta = g.update(True, 11.0, 0.018, md_single, lane_changing=False, camera_offset=0.0)
    self.assertLess(delta, -0.0020)

    # Both lane lines gone, right wall at +1.10 m (< 1.55 m margin)
    g2 = CornerLaneCenterGuard(DT_CTRL)
    md_wall = _make_model_v2(l_y0=-2.0, r_y0=2.0, l_p=0.05, r_p=0.05, l_std=1.5, r_std=1.5,
                             re_l0=-4.5, re_r0=1.10, re_l_std=0.5, re_r_std=0.4)
    delta2 = 0.0
    for _ in range(50):
      delta2 = g2.update(True, 10.0, 0.025, md_wall, lane_changing=False, camera_offset=0.0)
    self.assertLess(delta2, -0.0010)
    self.assertTrue(math.isfinite(delta2))

  def test_rapid_lane_recovery_jump_never_kicks_back_into_wall(self):
    g = CornerLaneCenterGuard(DT_CTRL)
    # Car hugging right wall (off = -1.2 m), then lane estimate jumps rapidly toward center (-0.2 m)
    md_far = _make_model_v2(l_y0=-2.9, r_y0=0.5, l_p=0.9, r_p=0.95)
    for _ in range(40):
      g.update(True, 10.0, 0.018, md_far, lane_changing=False, camera_offset=0.0)
    md_near = _make_model_v2(l_y0=-1.9, r_y0=1.5, l_p=0.9, r_p=0.95)
    for _ in range(40):
      delta = g.update(True, 10.0, 0.018, md_near, lane_changing=False, camera_offset=0.0)
      # Must NEVER flip positive (which would steer back into the right wall!)
      self.assertLessEqual(delta, 1e-6)

  def test_low_speed_city_turn_curb_guard_active(self):
    g = CornerLaneCenterGuard(DT_CTRL)
    # 00000540--109 scenario: 16.2 km/h (4.5 m/s) right turn with rY=+0.67 m (curb cutting)
    md = _make_model_v2(l_y0=-1.93, r_y0=0.67, l_p=0.85, r_p=0.92, l_std=0.2, r_std=0.18)
    delta = 0.0
    for _ in range(40):
      delta = g.update(True, 4.5, 0.017, md, lane_changing=False, camera_offset=0.0)
    self.assertLess(delta, -0.0030)

  def test_proactive_lookahead_detects_inside_cutting_before_x0_hits_curb(self):
    class _CapnpLikeList:
      """Mimics capnp._DynamicListReader: integer indexing only, rejects slices."""
      def __init__(self, vals):
        self._vals = list(vals)
      def __len__(self):
        return len(self._vals)
      def __getitem__(self, idx):
        if not isinstance(idx, int):
          raise TypeError("an integer is required")
        return self._vals[idx]

    g = CornerLaneCenterGuard(DT_CTRL)
    xs = _CapnpLikeList([float(i) for i in range(15)])
    # Car currently centered at x=0 (lY=-1.7, rY=+1.7), straight lane ahead, but E2E path cuts +0.8 m right at x=5m
    md = SimpleNamespace(
      laneLines=[
        SimpleNamespace(x=xs, y=_CapnpLikeList([-5.0] * 15)),
        SimpleNamespace(x=xs, y=_CapnpLikeList([-1.7] * 15)),
        SimpleNamespace(x=xs, y=_CapnpLikeList([1.7] * 15)),
        SimpleNamespace(x=xs, y=_CapnpLikeList([5.0] * 15)),
      ],
      laneLineProbs=_CapnpLikeList([0.0, 0.9, 0.9, 0.0]),
      laneLineStds=_CapnpLikeList([1.0, 0.15, 0.15, 1.0]),
      roadEdges=[SimpleNamespace(y=_CapnpLikeList([-5.0])), SimpleNamespace(y=_CapnpLikeList([5.0]))],
      roadEdgeStds=_CapnpLikeList([0.3, 0.3]),
      position=SimpleNamespace(x=xs, y=_CapnpLikeList([0.16 * i for i in range(15)]), yStd=_CapnpLikeList([0.1] * 15)),
    )
    delta = 0.0
    for _ in range(30):
      delta = g.update(True, 11.0, 0.012, md, lane_changing=False, camera_offset=0.0)
    # Proactive lookahead sees path cutting right -> must steer LEFT (negative delta_curv)
    self.assertLess(delta, -0.0008)

  def test_post_lane_change_soft_ramp_prevents_immediate_bounce(self):
    g = CornerLaneCenterGuard(DT_CTRL)
    md_off = _make_model_v2(l_y0=-2.6, r_y0=0.8, l_p=0.9, r_p=0.95)
    for _ in range(20):
      g.update(True, 15.0, 0.008, md_off, lane_changing=True, camera_offset=0.0)
    # Immediately after lane change finishes, guard must ramp softly from ~0 rather than kicking hard
    first_delta = g.update(True, 15.0, 0.008, md_off, lane_changing=False, camera_offset=0.0)
    self.assertGreater(first_delta, -0.0003)
    for _ in range(180):
      late_delta = g.update(True, 15.0, 0.008, md_off, lane_changing=False, camera_offset=0.0)
    self.assertLess(late_delta, -0.0020)

  def test_straight_drift_beyond_deadzone_gently_centers(self):
    g = CornerLaneCenterGuard(DT_CTRL)
    # Car drifted 28 cm left on straight highway (v=25 m/s): L=-1.42, R=+1.98 -> err=+0.28 m
    md_drift = _make_model_v2(l_y0=-1.42, r_y0=1.98, l_p=0.9, r_p=0.9)
    delta = 0.0
    for _ in range(60):
      delta = g.update(True, 25.0, 0.0005, md_drift, lane_changing=False,
                       camera_offset=0.0, center_gain=1.0, straight_deadzone=0.15)
    # Must gently steer RIGHT (> 0) and remain softly bounded (<= straight cap ~0.0011 1/m)
    self.assertGreater(delta, 0.00008)
    self.assertLessEqual(delta, 0.0012)

    # Raising straight_deadzone to 0.30 m leaves +0.28 m drift untouched (pure E2E)
    g2 = CornerLaneCenterGuard(DT_CTRL)
    for _ in range(60):
      delta2 = g2.update(True, 25.0, 0.0005, md_drift, lane_changing=False,
                         camera_offset=0.0, center_gain=1.0, straight_deadzone=0.30)
    self.assertAlmostEqual(delta2, 0.0, places=5)

  def test_center_gain_zero_disables_guard_for_pure_e2e(self):
    g = CornerLaneCenterGuard(DT_CTRL)
    md = _make_model_v2(l_y0=-3.16, r_y0=0.44, l_p=0.9, r_p=0.95)
    delta = 0.0
    for _ in range(50):
      delta = g.update(True, 14.0, 0.015, md, lane_changing=False,
                       camera_offset=0.0, center_gain=0.0, straight_deadzone=0.15)
    self.assertAlmostEqual(delta, 0.0, places=6)

  def test_camera_offset_shifts_target_without_weakening_physical_barrier(self):
    # Centered car with camera_offset=+0.22 m (exceeds 0.10 m deadzone) steers smoothly right
    g = CornerLaneCenterGuard(DT_CTRL)
    md_center = _make_model_v2(l_y0=-1.70, r_y0=1.70, l_p=0.9, r_p=0.9)
    delta_off = 0.0
    for _ in range(60):
      delta_off = g.update(True, 20.0, 0.0002, md_center, lane_changing=False,
                           camera_offset=0.22, center_gain=1.0, straight_deadzone=0.10)
    self.assertGreater(delta_off, 0.00015)

    # Physical right-line proximity (raw r_y0=0.75 m < 1.12 m barrier) still steers LEFT even if user offset is +0.25 m
    g_safe = CornerLaneCenterGuard(DT_CTRL)
    md_close_right = _make_model_v2(l_y0=-2.65, r_y0=0.75, l_p=0.9, r_p=0.95)
    delta_safe = 0.0
    for _ in range(60):
      delta_safe = g_safe.update(True, 15.0, 0.005, md_close_right, lane_changing=False,
                                 camera_offset=0.25, center_gain=1.0, straight_deadzone=0.15)
    self.assertLess(delta_safe, -0.0015)

  def test_today_ping_pong_scenarios_suppressed_even_at_max_gain_and_tight_deadzone(self):
    # 1. 00000558--2 straight/mild bend (45.6 kph, e2e=+4.5 deg -> -0.0020 1/m, lErr=+0.24 m, gain=1.3, dz=0.05)
    g1 = CornerLaneCenterGuard(DT_CTRL)
    md_s2 = _make_model_v2(l_y0=-1.46, r_y0=1.94, l_p=0.95, r_p=0.85, l_std=0.15, r_std=0.15)
    e2e_s2 = -0.0020
    deltas_s2 = [
      g1.update(True, 12.7, e2e_s2, md_s2, lane_changing=False, camera_offset=0.0,
                center_gain=1.3, straight_deadzone=0.05)
      for _ in range(100)
    ]
    # Must stay gentle (< 2.5 deg) and NEVER reverse e2e's turn sign across zero
    self.assertLess(max(abs(d) for d in deltas_s2), 0.0012)
    self.assertTrue(all((e2e_s2 + d) < 0.0 for d in deltas_s2))

    # 2. 00000558--8 narrow 3.0 m Korean city lane (20.2 kph, e2e=+10.5 deg -> -0.0046 1/m, lErr=+0.18 m, gain=1.3, dz=0.05)
    g2 = CornerLaneCenterGuard(DT_CTRL)
    md_s8 = _make_model_v2(l_y0=-1.32, r_y0=1.68, l_p=0.79, r_p=0.81, l_std=0.18, r_std=0.18,
                           re_l0=-1.40, re_r0=1.75, re_l_std=0.4, re_r_std=0.4)
    e2e_s8 = -0.0046
    deltas_s8 = [
      g2.update(True, 5.6, e2e_s8, md_s8, lane_changing=False, camera_offset=0.0,
                center_gain=1.3, straight_deadzone=0.05)
      for _ in range(100)
    ]
    # Previously exploded to +0.0095 (~-21.7 deg) and flipped steering to -11.7 deg; now calm & never reverses E2E!
    self.assertLess(max(abs(d) for d in deltas_s8), 0.0026)
    self.assertTrue(all((e2e_s8 + d) < 0.0 for d in deltas_s8))

    # 3. High-frequency +/-9 cm vision lane-line jitter at dz=0.05 m, gain=1.3x -> virtually zero chatter (< 0.5 deg)
    g3 = CornerLaneCenterGuard(DT_CTRL)
    jitter_out = []
    for i in range(200):
      off = 0.09 if ((i // 10) % 2 == 0) else -0.09
      md_j = _make_model_v2(l_y0=-1.7 + off, r_y0=1.7 + off, l_p=0.9, r_p=0.9)
      jitter_out.append(g3.update(True, 15.0, 0.0, md_j, lane_changing=False,
                                  camera_offset=0.0, center_gain=1.3, straight_deadzone=0.05))
    self.assertLess(max(abs(d) for d in jitter_out), 0.00025)

  def test_real_ev4_inside_cutting_corners_and_blinker_curb_guard(self):
    # 1. Real 00000053--9 right corner (62.9 kph = 17.5 m/s, e2e=+0.0094, L=-2.74, R=+0.75 p=0.99, 6m cut +1.02m)
    g1 = CornerLaneCenterGuard(DT_CTRL)
    md_53 = _make_model_v2(l_y0=-2.74, r_y0=0.75, l_p=0.87, r_p=0.99, l_std=0.15, r_std=0.09,
                           re_l0=-5.52, re_r0=3.03, re_l_std=0.4, re_r_std=0.39)
    d53 = 0.0
    for _ in range(80):
      d53 = g1.update(True, 17.5, 0.0094, md_53, lane_changing=False, camera_offset=0.0,
                      center_gain=1.0, straight_deadzone=0.15)
    # Previously saturated at -0.0025; now provides strong outward relief while keeping right-turn sign
    self.assertLess(d53, -0.0045)
    self.assertGreater(0.0094 + d53, 0.0)

    # 2. Real 00000051--14 left corner (35.1 kph = 9.75 m/s, e2e=-0.0152, L=-0.70 p=0.62 std=0.28, R=+1.83)
    g2 = CornerLaneCenterGuard(DT_CTRL)
    md_51 = _make_model_v2(l_y0=-0.70, r_y0=1.83, l_p=0.62, r_p=0.51, l_std=0.28, r_std=0.35)
    d51 = 0.0
    for _ in range(80):
      d51 = g2.update(True, 9.75, -0.0152, md_51, lane_changing=False, camera_offset=0.0,
                      center_gain=1.0, straight_deadzone=0.15)
    self.assertGreater(d51, 0.0060)
    self.assertLess(-0.0152 + d51, 0.0)

    # 3. Curb-adjacent right turn with blinker ON (24.9 kph = 6.9 m/s, R=+0.26 p=0.85 std=0.74, curb re_r=+1.35)
    g3 = CornerLaneCenterGuard(DT_CTRL)
    md_curb_r = _make_model_v2(l_y0=-1.96, r_y0=0.26, l_p=0.77, r_p=0.85, l_std=0.40, r_std=0.74,
                               re_l0=-3.50, re_r0=1.35, re_l_std=0.40, re_r_std=0.50)
    d_curb_r = 0.0
    for _ in range(60):
      d_curb_r = g3.update(True, 6.9, 0.0042, md_curb_r, lane_changing=False, camera_offset=0.0,
                           center_gain=1.0, straight_deadzone=0.15, inside_curb_only_side="right")
    self.assertLess(d_curb_r, -0.0040)

    # 4. inside_curb_only_side="right" must NEVER push car RIGHT when left line is close and right is clear
    g4 = CornerLaneCenterGuard(DT_CTRL)
    md_clear_r = _make_model_v2(l_y0=-0.50, r_y0=2.30, l_p=0.90, r_p=0.90, l_std=0.15, r_std=0.15,
                                re_l0=-0.80, re_r0=3.50, re_l_std=0.3, re_r_std=0.3)
    for _ in range(50):
      d_clr = g4.update(True, 6.9, 0.010, md_clear_r, lane_changing=False, camera_offset=0.0,
                        center_gain=1.0, straight_deadzone=0.15, inside_curb_only_side="right")
    self.assertAlmostEqual(d_clr, 0.0, places=5)

    # 5. Real 0000004c--11 low-speed left lane change (16.1 kph, blk=left, L=-0.32, re_l=-8.35 -> adjacent lane exists):
    #    must NEVER push right against driver crossing dashed lane line into an adjacent lane!
    g5 = CornerLaneCenterGuard(DT_CTRL)
    md_low_lc = _make_model_v2(l_y0=-0.32, r_y0=2.11, l_p=0.41, r_p=0.39, l_std=0.39, r_std=0.39,
                               re_l0=-8.35, re_r0=4.08, re_l_std=0.40, re_r_std=0.40)
    for _ in range(50):
      d_lc = g5.update(True, 4.47, 0.0005, md_low_lc, lane_changing=False, camera_offset=0.0,
                       center_gain=1.0, straight_deadzone=0.15, inside_curb_only_side="left")
    self.assertAlmostEqual(d_lc, 0.0, places=5)

  def test_dec22_23_highway_curve_centering_integrator_and_std_continuity(self):
    def _make_curve_md(c0: float, psi: float, k_lane: float, width: float = 3.4,
                       l_p: float = 0.96, r_p: float = 0.99, l_std: float = 0.08, r_std: float = 0.05,
                       path_cut_slope: float = 0.0):
      xs = [float(i * 2) for i in range(15)]  # 0..28 m
      ly, ry, py = [], [], []
      for x in xs:
        cx = c0 + psi * x + 0.5 * k_lane * x * x
        ly.append(cx - 0.5 * width)
        ry.append(cx + 0.5 * width)
        py.append(path_cut_slope * x + 0.5 * (k_lane * 1.15) * x * x)
      return SimpleNamespace(
        laneLines=[
          SimpleNamespace(x=xs, y=[y - width for y in ly]),
          SimpleNamespace(x=xs, y=ly),
          SimpleNamespace(x=xs, y=ry),
          SimpleNamespace(x=xs, y=[y + width for y in ry]),
        ],
        laneLineProbs=[0.0, l_p, r_p, 0.0],
        laneLineStds=[1.0, l_std, r_std, 1.0],
        roadEdges=[SimpleNamespace(y=[-4.5]), SimpleNamespace(y=[4.5])],
        roadEdgeStds=[0.4, 0.4],
        position=SimpleNamespace(x=xs, y=py, yStd=[0.1] * 15),
      )

    # 1) Real 000000b8--4 78.5 km/h highway right bend (v=21.8 m/s, e2e=+0.0038, kLane=+0.0034, c0=-0.42m):
    #    Previously stuck at -0.42m with tiny grd=-0.00038; now a_lat curve_blend + leaky I strongly centers outward!
    g_hw = CornerLaneCenterGuard(DT_CTRL)
    md_hw = _make_curve_md(c0=-0.42, psi=-0.015, k_lane=0.0034)
    d_early = 0.0
    for i in range(150):  # 1.5s sustained right highway bend
      d = g_hw.update(True, 21.8, 0.0038, md_hw, lane_changing=False, camera_offset=0.0,
                      center_gain=1.0, straight_deadzone=0.15)
      if i == 25:
        d_early = d
    self.assertLess(d_early, -0.0006)
    self.assertLess(d, -0.0012)
    self.assertGreater(0.0038 + d, 0.0)  # never reverses right-turn sign

    # S-curve transition (right -> left) immediately zeroes negative integrator so it NEVER pushes into new left inside!
    md_s_left = _make_curve_md(c0=0.05, psi=0.0, k_lane=-0.0030)
    g_hw.update(True, 21.0, -0.0030, md_s_left, lane_changing=False, camera_offset=0.0,
                center_gain=1.0, straight_deadzone=0.15)
    self.assertGreaterEqual(g_hw._i_lat_accel, 0.0)

    # 2) Real 000000b7--11 75 km/h highway left bend entry (v=21.2 m/s, e2e=-0.0023, kLane=-0.0028, c0=+0.35m, psi=+1.7deg):
    #    Previously asleep (<0.0030) until c0=+0.84m; now responds immediately via lateral-accel blend + heading lead!
    g_l = CornerLaneCenterGuard(DT_CTRL)
    md_l_entry = _make_curve_md(c0=0.35, psi=0.030, k_lane=-0.0028)
    for _ in range(40):
      d_l = g_l.update(True, 21.2, -0.0023, md_l_entry, lane_changing=False, camera_offset=0.0,
                       center_gain=1.0, straight_deadzone=0.15)
    self.assertGreater(d_l, 0.0007)

    # 3) Real 000000b8--5 K_D zero-collapse fix: recovering from c0=-0.64m to -0.49m in 0.5s must NOT drop guard to 0!
    g_d = CornerLaneCenterGuard(DT_CTRL)
    md_64 = _make_curve_md(c0=-0.64, psi=0.0, k_lane=0.0125, l_p=0.55, r_p=0.95, l_std=0.25, r_std=0.12)
    for _ in range(60):
      g_d.update(True, 12.5, 0.0135, md_64, lane_changing=False, camera_offset=0.0,
                 center_gain=1.0, straight_deadzone=0.15)
    min_mag_during_recov = 1.0
    for step in range(50):
      c_now = -0.64 + (0.15 * step / 50.0)  # moving smoothly outward -0.64 -> -0.49m
      md_step = _make_curve_md(c0=c_now, psi=0.0, k_lane=0.0125, l_p=0.55, r_p=0.95, l_std=0.25, r_std=0.12)
      d_rec = g_d.update(True, 12.5, 0.0135, md_step, lane_changing=False, camera_offset=0.0,
                         center_gain=1.0, straight_deadzone=0.15)
      min_mag_during_recov = min(min_mag_during_recov, -d_rec)
    self.assertGreater(min_mag_during_recov, 0.0020)

    # 4) Real 000000b8--7 sharp-curve high-std continuity (v=11.6 m/s, e2e=+0.024, l_p=0.42, r_p=0.47, l_std=0.43, r_std=0.28):
    #    Previously dropped lane_conf to 0.0 causing c0=-1.51m departure; now keeps strong outward guard active!
    g_std = CornerLaneCenterGuard(DT_CTRL)
    md_std = _make_curve_md(c0=-0.38, psi=-0.01, k_lane=0.0137, l_p=0.42, r_p=0.47, l_std=0.43, r_std=0.28)
    for _ in range(50):
      d_std = g_std.update(True, 11.6, 0.024, md_std, lane_changing=False, camera_offset=0.0,
                           center_gain=1.0, straight_deadzone=0.15)
    self.assertLess(d_std, -0.0025)


class TestHyundaiAngleAuthorityCornerFixes(unittest.TestCase):
  def _make_cc(self):
    CP = CarParams.new_message()
    CP.carFingerprint = CAR.KIA_EV4
    CP.flags = int(HyundaiFlags.CANFD | HyundaiFlags.EV | HyundaiFlags.CANFD_CAMERA_SCC | HyundaiFlags.ANGLE_CONTROL)
    cc = CarController({Bus.pt: "hyundai_canfd_generated"}, CP)
    cc.lkas_max_torque = 250.0
    return cc

  def _step(self, cc, desired_angle, actual_angle, driver_torque, steering_pressed, lat_active=True,
            left_blinker=False, right_blinker=False, v_ego_raw=None, steer_fault_temp=False):
    CC_msg = SimpleNamespace(
      latActive=lat_active,
      leftBlinker=left_blinker,
      rightBlinker=right_blinker,
      actuators=SimpleNamespace(steeringAngleDeg=desired_angle),
    )
    cs_out = SimpleNamespace(
      steeringTorque=driver_torque,
      steeringAngleDeg=actual_angle,
      steeringPressed=steering_pressed,
      steerFaultTemporary=steer_fault_temp,
      leftBlinker=left_blinker,
      rightBlinker=right_blinker,
    )
    if v_ego_raw is not None:
      cs_out.vEgoRaw = v_ego_raw
    CS_msg = SimpleNamespace(
      out=cs_out,
      model_v2=_make_model_v2(),
    )
    return cc._update_angle_authority(CC_msg, CS_msg)

  def test_single_frame_mdps_spike_does_not_drop_to_zero(self):
    cc = self._make_cc()
    # Normal right cornering at -56 deg
    for _ in range(10):
      tq = self._step(cc, -56.0, -56.0, 80.0, False)
      self.assertEqual(tq, 250)
    # 1-frame MDPS torsion-bar spike (+680, opposite sign to -56 deg) as in 9164 s24 / d15d s15
    tq_spike = self._step(cc, -56.0, -56.0, 680.0, True)
    self.assertGreater(tq_spike, 0)
    # Next frame settles back
    tq_after = self._step(cc, -56.0, -56.0, 50.0, False)
    self.assertGreater(tq_after, 0)

  def test_sustained_opposite_yank_still_yields_to_zero(self):
    cc = self._make_cc()
    tq = 250
    for _ in range(4):
      tq = self._step(cc, -56.0, -56.0, 720.0, True)
    self.assertEqual(tq, 0)

  def test_same_direction_corner_assist_never_deadlocks_at_zero(self):
    cc = self._make_cc()
    # s38 / s15 scenario: right curve des=-80, SA=-55, driver helps pulling right (-680)
    for _ in range(30):
      tq = self._step(cc, -80.0, -55.0, -680.0, True)
      self.assertGreater(tq, 0)
    self.assertLessEqual(tq, 90)
    # Below COOP_HELP_MAX_ANGLE_DEG (178.0, commit 2d31f422e), stays smoothly capped at <= 90 (not ramping to 150)
    for _ in range(30):
      tq_tight = self._step(cc, 175.0, 150.0, 520.0, True)
    self.assertLessEqual(tq_tight, 90)
    # Above 178.0 deg manual steering yields cleanly to min torque (<= 50)
    for _ in range(30):
      tq_over = self._step(cc, 185.0, 180.0, 520.0, True)
    self.assertLessEqual(tq_over, 50)

  def test_hands_free_corner_never_starves_at_min_torque(self):
    cc = self._make_cc()
    # Touch briefly to latch override, then release hands with EV4 MDPS opposite reaction torque (+210)
    for _ in range(15):
      self._step(cc, -55.0, -15.0, 290.0, True)
    tq = 0
    for _ in range(60):  # 0.6s hands-free
      tq = self._step(cc, -55.0, -15.0, 210.0, False)
    self.assertGreater(tq, 150)

  def test_lane_change_same_dir_nudge_never_drops_to_zero(self):
    cc = self._make_cc()
    # 00000540--85 scenario: right blinker + nudge right (dtq=-500) while des=-0.5 deg
    for _ in range(15):
      tq = self._step(cc, -0.5, -1.0, -500.0, True, right_blinker=True)
      self.assertGreater(tq, 0)

  def test_ev4_176_7_deg_hard_angle_cap(self):
    # Even at low speed (12 km/h) or re-engaging from 240 deg manual wheel, never exceed +-176.7 deg
    cmd_high = apply_steer_angle_limits_physics(250.0, 175.0, 3.3, 175.0, True, 2.82, 14.1, 176.7)
    self.assertAlmostEqual(cmd_high, 176.7, places=2)
    cmd_reengage = apply_steer_angle_limits_physics(190.0, 240.0, 5.0, 240.0, False, 2.82, 14.1, 176.7)
    self.assertAlmostEqual(cmd_reengage, 176.7, places=2)
    cmd_neg = apply_steer_angle_limits_physics(-220.0, -176.0, 4.0, -210.0, True, 2.82, 14.1, 176.7)
    self.assertAlmostEqual(cmd_neg, -176.7, places=2)
    # Low-speed curvature smoothing opens promptly on turn-in
    self.assertLessEqual(laneless_curvature_smooth_tau(5.0, 0.012, 0.010), 0.035)

  def test_ev4_steer_threshold_300_and_straight_hand_rest_recovery(self):
    from opendbc.car.hyundai.values import CarControllerParams
    cc = self._make_cc()
    self.assertEqual(cc.params.STEER_THRESHOLD, 300)
    # Non-EV4 CAN-FD retains default 250 threshold
    cp_other = CarParams.new_message()
    cp_other.carFingerprint = CAR.KIA_EV6
    cp_other.flags = int(HyundaiFlags.CANFD | HyundaiFlags.EV)
    self.assertEqual(CarControllerParams(cp_other).STEER_THRESHOLD, 250)

    # Brief highway override (340 torque, steeringPressed=True), then relax to light hand-rest (230, steeringPressed=False):
    # authority must unlatch and recover above 200 instead of staying starved at angleMinTorque=30.
    for _ in range(15):
      self._step(cc, -1.0, -1.0, 340.0, True)
    tq = 0
    for _ in range(80):
      tq = self._step(cc, -1.0, -1.0, 230.0, False)
    self.assertFalse(cc.override_latched)
    self.assertGreater(tq, 200)

  def test_crawl_speed_manual_steer_yields_below_300_threshold_and_recovers(self):
    # Exact 0000004c--15 scenario: v=2.8 km/h (0.78 m/s), driver turns with tq=-295 (< EV4 threshold 300).
    # Must yield to 0 within 3 frames to prevent MDPS_ADAS_AciFltSig_Lv2=2 / C2239-86, then recover on release.
    cc = self._make_cc()
    tq = 250
    for _ in range(3):
      tq = self._step(cc, 2.0, -15.9, -295.0, False, v_ego_raw=2.8 / 3.6)
    self.assertEqual(tq, 0)
    self.assertTrue(cc.override_latched)
    # Releasing wheel below crawl unlatch threshold restores smooth authority
    for _ in range(60):
      tq = self._step(cc, 0.0, 0.0, -40.0, False, v_ego_raw=2.8 / 3.6)
    self.assertFalse(cc.override_latched)
    self.assertGreater(tq, 150)

  def test_highway_hand_rest_295_not_cut_by_crawl_yield(self):
    # Above 10 km/h (e.g. 80 km/h), EV4 STEER_THRESHOLD=300 hand-rest protection must stay untouched.
    cc = self._make_cc()
    for _ in range(10):
      tq = self._step(cc, -1.0, -1.0, -295.0, False, v_ego_raw=80.0 / 3.6)
      self.assertGreater(tq, 200)
    self.assertFalse(cc.angle_override_yield)

  def test_steer_fault_temporary_yields_even_without_override_latch(self):
    cc = self._make_cc()
    tq_flt = self._step(cc, 0.0, -15.9, -150.0, False, v_ego_raw=3.5 / 3.6, steer_fault_temp=True)
    self.assertEqual(tq_flt, 0)
    self.assertTrue(cc.angle_override_yield)
    # Once temporary fault clears without driver latch, authority resumes cleanly from 0 upward
    tq_after = self._step(cc, 0.0, -10.0, -50.0, False, v_ego_raw=4.0 / 3.6, steer_fault_temp=False)
    self.assertGreater(tq_after, 0)
    self.assertFalse(cc.angle_override_yield)

  def test_ev4_panda_fallback_0x162_0x161_masking_bit_layout(self):
    from opendbc.car.hyundai.hyundaicanfd import hkg_can_fd_checksum

    def _mask_162(raw_hex: str) -> bytes:
      b = bytearray.fromhex(raw_hex)
      fault_fss = (b[26] >> 5) & 0x7
      fault_fca = b[27] & 0x7
      fault_lss = (b[27] >> 3) & 0x7
      fault_scc = ((b[28] >> 7) & 0x1) | ((b[29] & 0x3) << 1)
      fault_hda = (b[29] >> 5) & 0x7
      fault_lca = b[30] & 0x7
      fault_das = ((b[30] >> 6) & 0x3) | ((b[31] & 0x1) << 2)
      fault_ess = (b[31] >> 1) & 0x7
      real_fault = any((fault_fss, fault_fca, fault_scc, fault_ess)) or (fault_lss >= 2)
      if not real_fault:
        hidden = False
        if fault_hda == 1:
          b[29] &= ~(0x7 << 5)
          hidden = True
        if fault_lca == 1:
          b[30] &= ~0x7
          hidden = True
        if fault_lss == 1:
          b[27] &= ~(0x7 << 3)
          hidden = True
        if hidden and fault_das == 1:
          b[30] &= ~(0x3 << 6)
          b[31] &= ~0x1
        b[0] = 0
        b[1] = 0
        crc = hkg_can_fd_checksum(0x162, None, b)
        b[0] = crc & 0xFF
        b[1] = (crc >> 8) & 0xFF
      return bytes(b)

    # Real EV4 cold-start fault frame from 00000051--0 / 00000053--0 must become exact clean 00000047--0 frame
    fault_51 = "7db6002100000000000000c0ff3f000000000000000000000000000800004000"
    clean_47 = "4c4b002100000000000000c0ff3f000000000000000000000000000000000000"
    self.assertEqual(_mask_162(fault_51).hex(), clean_47)

    # Camera blockage (FAULT_LSS=2 -> byte 27 = 0x10) must NEVER be masked
    blk = bytearray.fromhex(clean_47)
    blk[27] = 0x10
    blk[30] = 0x40
    self.assertEqual(_mask_162(blk.hex())[27], 0x10)
    self.assertEqual(_mask_162(blk.hex())[30], 0x40)

    # Genuine FCA/AEB fault (FAULT_FCA=1 -> byte 27 |= 0x01) must NEVER be masked
    fca = bytearray.fromhex(fault_51)
    fca[27] |= 0x01
    self.assertEqual(_mask_162(fca.hex())[27], 0x09)
    self.assertEqual(_mask_162(fca.hex())[30], 0x40)

  def test_ev4_cluster_red_yellow_wheel_0x162_b23_0x12a_and_visual_unification(self):
    from opendbc.can import CANPacker, CANParser
    from opendbc.car import structs
    from opendbc.car.hyundai import hyundaicanfd
    from opendbc.car.hyundai.values import CAR, HyundaiFlags

    packer = CANPacker("hyundai_canfd_generated")
    CAN = SimpleNamespace(ECAN=0, ACAN=1, CAM=2)
    CP = SimpleNamespace(
      carFingerprint=CAR.KIA_EV4,
      flags=HyundaiFlags.CANFD_CAMERA_SCC,
      pcmCruise=True,
      openpilotLongitudinalControl=True,
    )

    # 1. Real EV4 0x12A fault frame from 000000b2--3 (b9=83, b10=10, b12=10) -> clean standby bytes 82 04 04 04
    raw_12a = bytes.fromhex("97f32600000108f00083100410640000")
    cp_12a = CANParser("hyundai_canfd_generated", [("LFA", 0)], bus=2)
    cp_12a.update([(0, [(0x12A, raw_12a, 2)])])
    cs_steer = SimpleNamespace(
      out=SimpleNamespace(steerFaultPermanent=False),
      ccnc_0x161={"ALERTS_1": 0},
      mdps=None,
      lfa_alt=None,
      lfa=dict(cp_12a.vl["LFA"]),
      lfa_raw=raw_12a,
    )
    cc_lat = SimpleNamespace(latActive=True)
    msgs_steer = hyundaicanfd.create_steering_messages_camera_scc(
      10, packer, CP, CAN, cc_lat, True, 0, cs_steer, apply_angle=2.5, max_torque=200, angle_control=True,
    )
    lfa_msg = [m for m in msgs_steer if m[0] == 0x12A][0]
    self.assertEqual(lfa_msg[1][9:13].hex(), "82040404")
    cp_out_12a = CANParser("hyundai_canfd_generated", [("LFA", 0)], bus=0)
    cp_out_12a.update([(0, [lfa_msg])])
    self.assertEqual(int(cp_out_12a.vl["LFA"]["LKA_SysIndReq"]), 2)
    self.assertEqual(int(cp_out_12a.vl["LFA"]["LKA_SysWrn"]), 0)

    # 2. Real EV4 0x162 red-wheel (b23=0x60) & yellow-wheel (b23=0x50) frames + 0x161 MAD blue/green unification
    raw_161 = bytes.fromhex("edc8d340000000004c21f0c00300004080000000300040403331030003000000")
    raw_162_red = bytes.fromhex("d7ccd32132000000000000c0ff3f000000000000000000600000000800000000")
    raw_162_yel = bytearray(raw_162_red)
    raw_162_yel[23] = 0x50
    raw_162_yel = bytes(raw_162_yel)

    cp_ccnc = CANParser("hyundai_canfd_generated", [("CCNC_0x161", 0), ("CCNC_0x162", 0)], bus=2)
    cp_ccnc.update([(0, [(0x161, raw_161, 2), (0x162, raw_162_red, 2)])])

    def _run_ccnc(raw_162: bytes, *, dm_esc: bool = False):
      cs_out = SimpleNamespace(
        canValid=True,
        vEgo=15.0,
        gearShifter=structs.CarState.GearShifter.drive,
        brakePressed=False,
        brakeHoldActive=False,
        parkingBrake=False,
        standstill=False,
        steeringAngleDeg=0.0,
        steeringPressed=True,
        steerFaultTemporary=False,
        steerFaultPermanent=False,
        leftBlinker=False,
        rightBlinker=False,
        leftBlindspot=False,
        rightBlindspot=False,
        cruiseState=SimpleNamespace(available=True, enabled=False),
        exState=SimpleNamespace(navSpeedLimit=0),
      )
      cs_obj = SimpleNamespace(
        out=cs_out,
        is_metric=True,
        radar_state=None,
        model_v2=None,
        scc_control={"SysFailState": 0},
        lfahda_cluster={"HDA_CntrlModSta": 0, "HDA_LFA_SymSta": 2},
        cruise_buttons_alt2=None,
        canfd_buttons=None,
        ccnc_0x161=dict(cp_ccnc.vl["CCNC_0x161"]),
        ccnc_0x161_raw=raw_161,
        adrv_0x200=None,
        adrv_0x1ea=None,
        ccnc_0x162=dict(cp_ccnc.vl["CCNC_0x162"]),
        ccnc_0x162_raw=raw_162,
      )
      cc_obj = SimpleNamespace(enabled=False, latActive=True, driverMonitoringEscalation=dm_esc)
      hud = SimpleNamespace(
        setSpeed=15.0, leadDistanceBars=2, leadVisible=False,
        leftLaneVisible=True, rightLaneVisible=True,
        leftLaneDepart=False, rightLaneDepart=False,
      )
      with patch("opendbc.car.hyundai.hyundaicanfd._ev4_cluster_visual_enabled", return_value=True), \
           patch("opendbc.car.hyundai.hyundaicanfd._use_lanelines_cached", return_value=False):
        return hyundaicanfd.create_ccnc_messages(
          CP, packer, CAN, 5, cc_obj, cs_obj, hud, False, False, False, long_engaged=False,
        )

    msgs_red = _run_ccnc(raw_162_red, dm_esc=False)
    m161 = [m for m in msgs_red if m[0] == 0x161][0]
    m162_red = [m for m in msgs_red if m[0] == 0x162][0]
    self.assertEqual(m162_red[1][23], 0x00)
    self.assertEqual(m162_red[1][27], 0x00)

    cp_out = CANParser("hyundai_canfd_generated", [("CCNC_0x161", 0), ("CCNC_0x162", 0)], bus=0)
    cp_out.update([(0, [m161, m162_red])])
    # Item 4: MAD lat-only BACKGROUND=1 (BLUE, not 3 ORANGE) & steeringPressed LANE_HIGHLIGHT=1 (GREEN, not 4 ORANGE)
    self.assertEqual(int(cp_out.vl["CCNC_0x161"]["BACKGROUND"]), 1)
    self.assertEqual(int(cp_out.vl["CCNC_0x161"]["LANE_HIGHLIGHT"]), 1)
    self.assertEqual(int(cp_out.vl["CCNC_0x161"]["ALERTS_2"]), 0)
    self.assertEqual(int(cp_out.vl["CCNC_0x162"]["ZEROS_9"]), 0)
    self.assertEqual(int(cp_out.vl["CCNC_0x162"]["FAULT_LSS"]), 0)

    # Yellow wheel (0x50) is also masked
    msgs_yel = _run_ccnc(raw_162_yel, dm_esc=False)
    m162_yel = [m for m in msgs_yel if m[0] == 0x162][0]
    self.assertEqual(m162_yel[1][23], 0x00)

    # Openpilot DM escalation preserves 0x162 byte[23]
    msgs_dm = _run_ccnc(raw_162_red, dm_esc=True)
    m162_dm = [m for m in msgs_dm if m[0] == 0x162][0]
    self.assertEqual(m162_dm[1][23], 0x60)

  def test_ev4_panda_safety_and_fallback_headers_cover_mad_dtc_and_hands_off(self):
    from pathlib import Path
    repo = Path(__file__).resolve().parents[4]
    safety_src = (repo / "opendbc_repo" / "opendbc" / "safety" / "modes" / "hyundai_canfd.h").read_text(encoding="utf-8")
    fwd_src = (repo / "panda" / "board" / "canfd_hyundai_fwd.h").read_text(encoding="utf-8")
    # Parked ClearDTC must gate on !safety.cruise_engaged_prev (MAD-compatible, not !safety.controls_allowed)
    self.assertIn("!safety.vehicle_moving && !safety.cruise_engaged_prev &&\n                               is_clear_dtc_cmd", safety_src)
    # Fallback cluster masking must cover 0x162 byte[23] (0x50/0x60), 0x161 ALERTS_2, 0x1E0, and 0x12A LFA
    self.assertIn("hod_nibble == 0x50U", fwd_src)
    self.assertIn("hod_nibble == 0x60U", fwd_src)
    self.assertIn("canfd_hyundai_mask_fallback_lfa", fwd_src)
    self.assertIn("pkt->addr == 0x1E0U", fwd_src)



class TestLaneChangeFinishingAndSteerFaultDebounce(unittest.TestCase):
  def test_desire_helper_enters_lane_change_finishing_before_off(self):
    dh = DesireHelper()
    cs_off = SimpleNamespace(vEgo=18.0, leftBlinker=False, rightBlinker=False,
                             leftBlindspot=False, rightBlindspot=False,
                             steeringPressed=False, steeringTorque=0.0)
    cs_right = SimpleNamespace(vEgo=18.0, leftBlinker=False, rightBlinker=True,
                               leftBlindspot=False, rightBlindspot=False,
                               steeringPressed=False, steeringTorque=0.0)
    with patch("openpilot.selfdrive.controls.lib.desire_helper.ntune_common_enabled", side_effect=lambda k: k == "autoLaneChange"), \
         patch("openpilot.selfdrive.controls.lib.desire_helper.ntune_common_get", return_value=0.0):
      dh.update(cs_off, True, 0.0)
      dh.update(cs_right, True, 0.0)
      self.assertEqual(dh.lane_change_state, log.LaneChangeState.preLaneChange)
      # Auto lane change transitions to laneChangeStarting
      dh.update(cs_right, True, 0.0)
      self.assertEqual(dh.lane_change_state, log.LaneChangeState.laneChangeStarting)
      # Run 0.6s active lane change with lc_prob high, then drop lc_prob to 0
      for _ in range(12):
        dh.update(cs_right, True, 0.8)
      dh.update(cs_off, True, 0.0)
      self.assertEqual(dh.lane_change_state, log.LaneChangeState.laneChangeFinishing)
      self.assertEqual(dh.desire, log.Desire.none)
      # Must stay in laneChangeFinishing for ~1.0s before returning to off
      for _ in range(15):
        dh.update(cs_off, True, 0.0)
        self.assertEqual(dh.lane_change_state, log.LaneChangeState.laneChangeFinishing)
      for _ in range(10):
        dh.update(cs_off, True, 0.0)
      self.assertEqual(dh.lane_change_state, log.LaneChangeState.off)

  def test_transient_steer_fault_warning_debounced_and_silent(self):
    ev = Events()
    # First TEMP_STEER_WARNING_DELAY_FRAMES frames (<0.12s): suppressed
    for _ in range(TEMP_STEER_WARNING_DELAY_FRAMES):
      ev.add(EventName.steerTempUnavailableSilent)
      alerts = ev.create_alerts([ET.WARNING])
      self.assertEqual(alerts, [])
      ev.clear()
    # Once sustained >= 0.12s: displays silently (AudibleAlert.none)
    ev.add(EventName.steerTempUnavailableSilent)
    alerts = ev.create_alerts([ET.WARNING])
    self.assertEqual(len(alerts), 1)
    self.assertEqual(alerts[0].audible_alert, AudibleAlert.none)


class TestAutospeedAndCcncClusterStability(unittest.TestCase):
  def test_autospeed_schema_default_web_ui_and_planner_gating(self):
    from pathlib import Path
    from openpilot.selfdrive.controls.lib import longitudinal_planner as lp_mod
    from openpilot.selfdrive.controls.ntune import GroupType, NTUNE_SCHEMA, ntune_defaults

    self.assertEqual(ntune_defaults(GroupType.SCC)["autospeed"], 1.0)
    scc_keys = {item["key"] for item in NTUNE_SCHEMA[GroupType.SCC]}
    for k in ("autospeed", "citsTrafficLightStop", "ev4MultiRadarCutin", "openRoadCruiseBoost"):
      self.assertIn(k, scc_keys)
    repo = Path(__file__).resolve().parents[4]
    app_js = (repo / "openpilot" / "selfdrive" / "controls" / "neokii" / "web_static" / "js" / "app.js").read_text(encoding="utf-8")
    self.assertIn("function collectAllSettings()", app_js)
    self.assertIn("classifySettingCategory", app_js)

    # Verify Autospeed ON includes E2E (-1.2 m/s^2) while OFF excludes E2E and stays on MPC/cruise (+0.6 m/s^2)
    lp_src = (repo / "openpilot" / "selfdrive" / "controls" / "lib" / "longitudinal_planner.py").read_text(encoding="utf-8")
    self.assertIn("autospeed_enabled = float(ntune_scc_get('autospeed')) >= 0.5", lp_src)
    self.assertIn("enabled=(autospeed_enabled and open_road_enabled and cutin_obs is None and target_lane_obs is None)", lp_src)
    self.assertIn("if not autospeed_enabled or lead_launch_override:", lp_src)
    cand_start = lp_src.index("    if not autospeed_enabled or lead_launch_override:")
    cand_end = lp_src.index("    output_a_target, self.mpc.source, _ = min(candidates, key=lambda c: c[0])") + len("    output_a_target, self.mpc.source, _ = min(candidates, key=lambda c: c[0])")
    block = "\n".join(line[4:] for line in lp_src[cand_start:cand_end].splitlines())
    block += "\noutput_should_stop = any(should_stop for _, _, should_stop in candidates)\n"

    base_ns = {
      "output_a_target_mpc": 0.6, "output_should_stop_mpc": False, "a_cruise": 0.8, "cruise_should_stop": False,
      "output_a_target_e2e": -1.2, "output_should_stop_e2e": True, "open_road_alpha": 0.0,
      "lead_launch_override": False, "LongitudinalPlanSource": log.LongitudinalPlan.LongitudinalPlanSource,
    }
    ns_on = dict(base_ns, autospeed_enabled=True, self=SimpleNamespace(mpc=SimpleNamespace(source=log.LongitudinalPlan.LongitudinalPlanSource.lead0), a_cruise=0.8))
    ns_off = dict(base_ns, autospeed_enabled=False, self=SimpleNamespace(mpc=SimpleNamespace(source=log.LongitudinalPlan.LongitudinalPlanSource.lead0), a_cruise=0.8))
    exec(block, ns_on)
    exec(block, ns_off)
    self.assertAlmostEqual(ns_on["output_a_target"], -1.2)
    self.assertTrue(ns_on["output_should_stop"])
    self.assertEqual(ns_on["self"].mpc.source, log.LongitudinalPlan.LongitudinalPlanSource.e2e)
    self.assertAlmostEqual(ns_off["output_a_target"], 0.6)
    self.assertFalse(ns_off["output_should_stop"])
    self.assertEqual(ns_off["self"].mpc.source, log.LongitudinalPlan.LongitudinalPlanSource.lead0)
    self.assertIsNotNone(lp_mod)

  def test_ccnc_0x161_crawl_steady_and_fault_icon_preservation(self):
    from opendbc.can import CANPacker, CANParser
    from opendbc.car import structs
    from opendbc.car.hyundai import hyundaicanfd
    from opendbc.car.hyundai.hyundaicanfd import CanBus

    CP = structs.CarParams(carFingerprint=CAR.KIA_EV4, flags=int(HyundaiFlags.CANFD | HyundaiFlags.CANFD_CAMERA_SCC))
    packer = CANPacker("hyundai_canfd_generated")
    CAN = CanBus(CP)
    raw_161 = bytes.fromhex("edc8d340000000004c21f0c00300004080000000300040403331030003000000")
    cp_ccnc = CANParser("hyundai_canfd_generated", [("CCNC_0x161", 0)], bus=2)
    cp_ccnc.update([(0, [(0x161, raw_161, 2)])])

    def _run(
      *,
      enabled: bool,
      lat_active: bool,
      steer_fault: bool,
      stock_lka_icon: int,
      stock_162: dict | None = None,
      steer_fault_perm: bool = False,
      scc_fail: int = 0,
    ):
      s161 = dict(cp_ccnc.vl["CCNC_0x161"])
      s161["LKA_ICON"] = stock_lka_icon
      cs_out = SimpleNamespace(
        canValid=True, vEgo=1.0, gearShifter=structs.CarState.GearShifter.drive,
        brakePressed=False, brakeHoldActive=False, parkingBrake=False, standstill=False,
        steeringAngleDeg=0.0, steeringPressed=False,
        steerFaultTemporary=steer_fault, steerFaultPermanent=steer_fault_perm,
        leftBlinker=False, rightBlinker=False, leftBlindspot=False, rightBlindspot=False,
        cruiseState=SimpleNamespace(available=True, enabled=enabled),
        exState=SimpleNamespace(navSpeedLimit=0),
      )
      cs_obj = SimpleNamespace(
        out=cs_out, is_metric=True, radar_state=None, model_v2=None,
        scc_control={"SysFailState": scc_fail}, lfahda_cluster={"HDA_CntrlModSta": 0, "HDA_LFA_SymSta": 2},
        cruise_buttons_alt2=None, canfd_buttons=None,
        ccnc_0x161=s161, ccnc_0x161_raw=raw_161,
        adrv_0x200=None, adrv_0x1ea=None, ccnc_0x162=stock_162, ccnc_0x162_raw=None,
      )
      cc_obj = SimpleNamespace(enabled=enabled, latActive=lat_active, driverMonitoringEscalation=False)
      hud = SimpleNamespace(
        setSpeed=15.0, leadDistanceBars=2, leadVisible=False,
        leftLaneVisible=True, rightLaneVisible=True, leftLaneDepart=False, rightLaneDepart=False,
      )
      with patch("opendbc.car.hyundai.hyundaicanfd._ev4_cluster_visual_enabled", return_value=True), \
           patch("opendbc.car.hyundai.hyundaicanfd._use_lanelines_cached", return_value=False):
        msgs = hyundaicanfd.create_ccnc_messages(CP, packer, CAN, 5, cc_obj, cs_obj, hud, False, False, False, long_engaged=enabled)
      m161 = [m for m in msgs if m[0] == 0x161][0]
      cp_out = CANParser("hyundai_canfd_generated", [("CCNC_0x161", 0)], bus=m161[2])
      cp_out.update([(0, [m161])])
      v = cp_out.vl["CCNC_0x161"]
      return (
        int(v["LFA_ICON"]),
        int(v["LKA_ICON"]),
        int(v["LANELINE_LEFT"]),
        int(v["LANELINE_RIGHT"]),
        int(v["LANE_HIGHLIGHT"]),
        int(v["BACKGROUND"]),
      )

    # Low-speed crawl pause (enabled=True, latActive=False, standstill=False, no steerFault) stays steady!
    self.assertEqual(_run(enabled=True, lat_active=False, steer_fault=False, stock_lka_icon=0), (2, 4, 6, 6, 1, 1))
    # Active steer fault drops icons & lanes to standby while showing orange LANE_HIGHLIGHT=4
    self.assertEqual(_run(enabled=True, lat_active=False, steer_fault=True, stock_lka_icon=0), (1, 3, 2, 2, 4, 1))
    # Genuine orange LKA fault icon (1) without masked FAULT_LSS=1 is preserved
    self.assertEqual(_run(enabled=True, lat_active=True, steer_fault=False, stock_lka_icon=1), (2, 1, 6, 6, 1, 1))
    # EV4 harmless angle-control latch (FAULT_LSS=1, healthy sensors/MDPS/SCC) stays GREEN (4) when engaged & WHITE (3) in standby!
    self.assertEqual(
      _run(enabled=True, lat_active=True, steer_fault=False, stock_lka_icon=1, stock_162={"FAULT_LSS": 1, "FAULT_DAS": 1}),
      (2, 4, 6, 6, 1, 1),
    )
    self.assertEqual(
      _run(enabled=False, lat_active=False, steer_fault=False, stock_lka_icon=1, stock_162={"FAULT_LSS": 1, "FAULT_DAS": 1}),
      (1, 3, 2, 2, 0, 7),
    )
    # Camera blockage (FAULT_LSS=2) or genuine sensor/AEB/SCC/MDPS fault STILL shows orange LKA_ICON=1!
    self.assertEqual(
      _run(enabled=True, lat_active=True, steer_fault=False, stock_lka_icon=1, stock_162={"FAULT_LSS": 2}),
      (2, 1, 6, 6, 1, 1),
    )
    self.assertEqual(
      _run(enabled=True, lat_active=True, steer_fault=False, stock_lka_icon=1, stock_162={"FAULT_LSS": 1, "FAULT_FCA": 1}),
      (2, 1, 6, 6, 1, 1),
    )
    self.assertEqual(
      _run(enabled=True, lat_active=True, steer_fault=False, stock_lka_icon=1, stock_162={"FAULT_LSS": 1}, scc_fail=1),
      (2, 1, 6, 6, 1, 1),
    )
    self.assertEqual(
      _run(enabled=True, lat_active=True, steer_fault=False, stock_lka_icon=1, stock_162={"FAULT_LSS": 1}, steer_fault_perm=True),
      (2, 1, 6, 6, 1, 1),
    )

  def test_carstate_standstill_lane_dashed_latch(self):
    # Reproduces standstill flicker protection from npilot e4a3c43:
    # slice & execute the real production block from carstate.py.
    from pathlib import Path
    from opendbc.car.hyundai.carstate import CarState
    repo = Path(__file__).resolve().parents[4]
    cs_src = (repo / "opendbc_repo" / "opendbc" / "car" / "hyundai" / "carstate.py").read_text(encoding="utf-8")
    start_tok = "    if lane_raw is not None and len(lane_raw) >= 7:\n      left_type = lane_raw[5] & 0x0F"
    end_tok = "      self._lane_dashed_initialized = False"
    s_idx = cs_src.index(start_tok)
    e_idx = cs_src.index(end_tok, s_idx) + len(end_tok)
    block = "\n".join(line[4:] for line in cs_src[s_idx:e_idx].splitlines())

    cs = CarState.__new__(CarState)
    cs.left_lane_dashed = False
    cs.right_lane_dashed = False
    cs._lane_dashed_initialized = False
    cs.ccnc_0x161 = None

    def _apply(lane_raw, standstill: bool, c161=None):
      cs.ccnc_0x161 = c161
      ns = {"self": cs, "lane_raw": lane_raw, "ret": SimpleNamespace(standstill=standstill)}
      exec(block, ns)

    dashed_raw = bytes((0, 0, 0, 0, 0, 0x00, 0x11))
    solid_raw = bytes((0, 0, 0, 0, 0, 0x11, 0x11))
    _apply(dashed_raw, standstill=False)
    self.assertEqual((cs.left_lane_dashed, cs.right_lane_dashed), (True, True))
    # Standstill flicker to solid or missing keeps previous dashed latch
    _apply(solid_raw, standstill=True)
    self.assertEqual((cs.left_lane_dashed, cs.right_lane_dashed), (True, True))
    _apply(None, standstill=True)
    self.assertEqual((cs.left_lane_dashed, cs.right_lane_dashed), (True, True))
    # Moving again updates cleanly to solid
    _apply(solid_raw, standstill=False)
    self.assertEqual((cs.left_lane_dashed, cs.right_lane_dashed), (False, False))


if __name__ == "__main__":
  unittest.main()
