import math
from types import SimpleNamespace
import unittest

from opendbc.car import Bus
from opendbc.car.hyundai.carcontroller import CarController
from opendbc.car.hyundai.values import CAR, HyundaiFlags
from opendbc.car.structs import CarParams
from openpilot.common.realtime import DT_CTRL, DT_MDL
from openpilot.selfdrive.controls.lib.longcontrol import LongControl, LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_planner import StandstillLeadLaunchGuard
from openpilot.selfdrive.controls.neokii.lane_planner import CornerLaneCenterGuard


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


class TestCornerLaneCenterGuard(unittest.TestCase):
  def test_zero_on_straight_and_lane_change(self):
    g = CornerLaneCenterGuard(DT_CTRL)
    md = _make_model_v2(l_y0=-1.55, r_y0=1.85)  # +0.15 m offset on straight (< 0.35 m deadzone)
    for _ in range(30):
      delta = g.update(True, 15.0, 0.001, md, lane_changing=False, camera_offset=0.0)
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
      delta = g.update(True, 14.0, 0.015, md, lane_changing=False, camera_offset=0.0)
    # Must steer LEFT (negative delta_curv reduces positive right curvature) and stay bounded
    self.assertLess(delta, -0.0025)
    self.assertGreaterEqual(delta, -0.0050)

  def test_left_curve_inside_cutting_steers_right(self):
    g = CornerLaneCenterGuard(DT_CTRL)
    # s25 left curve (e2eC=-0.020), car pushed left (L=-0.45, R=+2.55 -> off=+1.05 m)
    md = _make_model_v2(l_y0=-0.45, r_y0=2.55, l_p=0.75, r_p=0.85, l_std=0.25, r_std=0.25)
    delta = 0.0
    for _ in range(50):
      delta = g.update(True, 10.0, -0.020, md, lane_changing=False, camera_offset=0.0)
    # Must steer RIGHT (positive delta_curv reduces negative left curvature)
    self.assertGreater(delta, 0.0030)
    self.assertLessEqual(delta, 0.0060)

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


class TestHyundaiAngleAuthorityCornerFixes(unittest.TestCase):
  def _make_cc(self):
    CP = CarParams.new_message()
    CP.carFingerprint = CAR.KIA_EV4
    CP.flags = int(HyundaiFlags.CANFD | HyundaiFlags.EV | HyundaiFlags.CANFD_CAMERA_SCC | HyundaiFlags.ANGLE_CONTROL)
    cc = CarController({Bus.pt: "hyundai_canfd_generated"}, CP)
    cc.lkas_max_torque = 250.0
    return cc

  def _step(self, cc, desired_angle, actual_angle, driver_torque, steering_pressed, lat_active=True):
    CC_msg = SimpleNamespace(latActive=lat_active, actuators=SimpleNamespace(steeringAngleDeg=desired_angle))
    CS_msg = SimpleNamespace(
      out=SimpleNamespace(
        steeringTorque=driver_torque,
        steeringAngleDeg=actual_angle,
        steeringPressed=steering_pressed,
        steerFaultTemporary=False,
      ),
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
      self.assertGreater(tq, 50)


if __name__ == "__main__":
  unittest.main()
