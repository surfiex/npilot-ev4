import math
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest

from opendbc.car import DT_CTRL, structs
from opendbc.car.hyundai import hyundaicanfd
from opendbc.car.hyundai.carcontroller import CarController
from opendbc.car.hyundai.shudder_damping import AngleStepSmoother, ShudderDamper
from opendbc.car.hyundai.values import CAR, HyundaiFlags
from openpilot.common.display_scheduling import DisplayScheduler
from openpilot.selfdrive.controls.neokii.atc_controller import (
  ATC_MODE_HIGHWAY,
  Ev4AtcController,
  compute_atc_prep_start_dist_m,
)
from openpilot.selfdrive.controls.neokii.ev4_adas_navi import Ev4AdasisDecoder
from openpilot.selfdrive.controls.neokii.lane_planner import CornerLaneCenterGuard
from openpilot.system.proclog_smaps import SmapsSampler


def _make_model_v2(l_y0: float, r_y0: float, l_p: float = 0.9, r_p: float = 0.9,
                   l_std: float = 0.1, r_std: float = 0.1,
                   re_l0: float = -3.5, re_r0: float = 3.5,
                   path_y0: float = 0.0, frame_id: int | None = None):
  xs = [float(i) * 2.0 for i in range(18)]
  return SimpleNamespace(
    frameId=frame_id,
    laneLines=[
      SimpleNamespace(x=xs, y=[l_y0 - 3.4] * 18),
      SimpleNamespace(x=xs, y=[l_y0] * 18),
      SimpleNamespace(x=xs, y=[r_y0] * 18),
      SimpleNamespace(x=xs, y=[r_y0 + 3.4] * 18),
    ],
    laneLineProbs=[0.5, l_p, r_p, 0.5],
    laneLineStds=[0.2, l_std, r_std, 0.2],
    roadEdges=[
      SimpleNamespace(x=xs, y=[re_l0] * 18),
      SimpleNamespace(x=xs, y=[re_r0] * 18),
    ],
    roadEdgeStds=[0.2, 0.2],
    position=SimpleNamespace(x=xs, y=[path_y0] * 18),
  )


class TestSsikssikTop7Upgrades(unittest.TestCase):
  # --- Item 1: EV4 Shudder Damping ---
  def test_item1_angle_step_smoother_and_shudder_damper(self):
    sm = AngleStepSmoother()
    # At 20 km/h (5.56 m/s), a sudden +10 deg staircase step is smoothed
    self.assertAlmostEqual(sm.update(0.0, 5.56, True), 0.0, places=5)
    step1 = sm.update(10.0, 5.56, True)
    self.assertGreater(step1, 2.0)
    self.assertLess(step1, 6.0)
    # Above 50 km/h (15.0 m/s), passes straight through with zero lag
    self.assertAlmostEqual(sm.update(12.0, 15.0, True), 12.0, places=5)

    # ShudderDamper: steady driver torque never damps
    sd = ShudderDamper(250.0)
    for _ in range(80):
      cap = sd.update(45.0, 8.3, True)
    self.assertFalse(sd.active)
    self.assertAlmostEqual(cap, 250.0, places=5)

    # Sustained 10 Hz +/-75 column torque oscillation triggers damping toward 150 at 30 km/h
    min_cap = 250.0
    for i in range(60):
      tq = 75.0 * math.sin(2.0 * math.pi * 10.0 * i * DT_CTRL)
      cap = sd.update(tq, 8.3, True)
      min_cap = min(min_cap, cap)
    self.assertTrue(sd.active)
    self.assertLess(min_cap, 180.0)

    # Once ringing stops, cap ramps cleanly back up to full 250 authority
    for _ in range(100):
      cap = sd.update(5.0, 8.3, True)
    self.assertFalse(sd.active)
    self.assertAlmostEqual(cap, 250.0, places=5)

    # At highway speed (>=60 km/h = 16.7 m/s), shudder damper stays completely off (full 250 authority)
    for i in range(60):
      tq = 75.0 * math.sin(2.0 * math.pi * 10.0 * i * DT_CTRL)
      cap = sd.update(tq, 22.0, True)
    self.assertFalse(sd.active)
    self.assertAlmostEqual(cap, 250.0, places=5)

  # --- Item 2 & Item 4: EV4 Rollback, Virtual Signal Stop Object & Parked ClearDTC ---
  def test_item2_and_item4_scc2_rollback_and_virtual_signal_stop_object(self):
    captured = {}

    class _DummyPacker:
      def make_can_msg(self, name, bus, values):
        captured["values"] = dict(values)
        return (name, bus, values)

    orig_pack = hyundaicanfd.pack_from_rx_template
    orig_regen = hyundaicanfd._stock_auto_regen_pass_enabled
    try:
      hyundaicanfd.pack_from_rx_template = lambda packer, name, bus, raw, updates: (name, bus, dict(updates))
      hyundaicanfd._stock_auto_regen_pass_enabled = lambda: True

      def _make_cs(*, v_ego=0.2, standstill=False, rollback=False, has_lead=False):
        out = SimpleNamespace(
          vEgo=v_ego,
          vEgoRaw=v_ego,
          vEgoCluster=v_ego,
          standstill=standstill,
          canValid=True,
          gearShifter=structs.CarState.GearShifter.drive,
          gasPressed=False,
          brakePressed=False,
          regenBraking=False,
          brakeHoldActive=False,
          parkingBrake=False,
          wheelSpeeds=SimpleNamespace(fl=v_ego, fr=v_ego, rl=v_ego, rr=v_ego),
          cruiseState=SimpleNamespace(available=True, enabled=True),
        )
        radar = SimpleNamespace(
          leadOne=SimpleNamespace(present=has_lead, dRel=12.0, yRel=0.0, vRel=-1.0),
          leadTwo=SimpleNamespace(present=False, dRel=0.0, yRel=0.0, vRel=0.0),
        )
        return SimpleNamespace(
          out=out,
          is_metric=True,
          scc_control={"InfoDisplay": 0},
          scc_control_raw=bytes(32),
          canfd_scc_hold=False,
          paddle_button=0,
          paddle_hold_frames=0,
          ev4_rollback_confirmed=rollback,
          radar_state=radar,
          model_v2=None,
        )

      can = SimpleNamespace(ECAN=0)
      hud = SimpleNamespace(leadDistanceBars=2)

      # Item 4: Red-light empty stop at v=0.25 m/s -> injects 3.0 m stationary object (SCC_ObjSta=2)
      msg, _ = hyundaicanfd.create_acc_control_scc2(
        _DummyPacker(), can, True, -0.3, -0.4, True, False, 60.0, hud, _make_cs(v_ego=0.25, has_lead=False),
      )
      vals = msg[2]
      self.assertEqual(vals["StopReq"], 1)
      self.assertAlmostEqual(vals["ACC_ObjDist"], 3.0, places=3)
      self.assertAlmostEqual(vals["ACC_ObjRelSpd"], -0.25, places=3)
      self.assertEqual(vals["SCC_ObjSta"], 2)

      # With real radar lead -> preserves real lead distance (12.0 m), never overwrites with 3.0 m
      msg_lead, _ = hyundaicanfd.create_acc_control_scc2(
        _DummyPacker(), can, True, -0.3, -0.4, True, False, 60.0, hud, _make_cs(v_ego=0.25, has_lead=True),
      )
      self.assertAlmostEqual(msg_lead[2]["ACC_ObjDist"], 12.0, places=3)

      # Item 2: Confirmed EV4 hill rollback during standstill -> reinforces braking (-0.50) instead of zeroing aReq
      msg_rb, a_rb = hyundaicanfd.create_acc_control_scc2(
        _DummyPacker(), can, True, -0.4, -0.1, True, False, 60.0, hud, _make_cs(v_ego=0.05, standstill=True, rollback=True),
      )
      self.assertEqual(msg_rb[2]["StopReq"], 1)
      self.assertLessEqual(msg_rb[2]["aReqRaw"], -0.50)
      self.assertLess(a_rb, -0.35)
    finally:
      hyundaicanfd.pack_from_rx_template = orig_pack
      hyundaicanfd._stock_auto_regen_pass_enabled = orig_regen

  def test_item2_ev4_parked_dtc_clear_sequence_and_interlocks(self):
    cc_inst = CarController.__new__(CarController)
    cc_inst.CAN = SimpleNamespace(ECAN=0, CAM=2)
    cc_inst.ev4_park_dtc_clear_enabled = True
    cc_inst.ev4_park_dtc_dirty = False
    cc_inst.ev4_park_dtc_start_frame = None
    cc_inst.frame = 100

    cs_drive = SimpleNamespace(out=SimpleNamespace(gearShifter=structs.CarState.GearShifter.drive, standstill=False))
    cs_park = SimpleNamespace(out=SimpleNamespace(gearShifter=structs.CarState.GearShifter.park, standstill=True))
    cc_active = SimpleNamespace(enabled=True, latActive=True)
    cc_off = SimpleNamespace(enabled=False, latActive=False)

    # Not dirty yet -> emits nothing in park
    self.assertEqual(cc_inst._ev4_park_dtc_clear_msgs(cc_off, cs_park), [])
    # Driving with latActive arms dirty flag and emits nothing
    self.assertEqual(cc_inst._ev4_park_dtc_clear_msgs(cc_active, cs_drive), [])
    self.assertTrue(cc_inst.ev4_park_dtc_dirty)

    # Enter park & disengaged -> emits exact 4-step schedule to 0x7C4 (bus 0) & 0x730 (bus 2)
    emitted = []
    for f in range(200, 235):
      cc_inst.frame = f
      emitted.extend(cc_inst._ev4_park_dtc_clear_msgs(cc_off, cs_park))
    self.assertEqual(len(emitted), 8)  # 4 steps x 2 ECUs
    self.assertEqual([m.address for m in emitted], [0x7C4, 0x730] * 4)
    self.assertEqual([m.src for m in emitted], [0, 2] * 4)
    self.assertEqual(emitted[0].dat, b"\x04\x14\xFF\xFF\xFF\x00\x00\x00")
    self.assertEqual(emitted[2].dat, b"\x02\x10\x03\x00\x00\x00\x00\x00")
    self.assertEqual(emitted[4].dat, b"\x04\x14\xFF\xFF\xFF\x00\x00\x00")
    self.assertEqual(emitted[6].dat, b"\x02\x10\x01\x00\x00\x00\x00\x00")
    self.assertFalse(cc_inst.ev4_park_dtc_dirty)

  # --- Item 3: EV4 2500 m Fork Prep & Speed/Lane-Count Adaptive ATC Prep ---
  def test_item3_ev4_fork_2500m_and_adaptive_atc_prep_distance(self):
    # Speed & remaining-change scaling
    d_slow_1 = compute_atc_prep_start_dist_m(15.0, 1, is_freeway=True, max_dist_m=2500.0)
    d_fast_1 = compute_atc_prep_start_dist_m(28.0, 1, is_freeway=True, max_dist_m=2500.0)
    d_fast_3 = compute_atc_prep_start_dist_m(28.0, 3, is_freeway=True, max_dist_m=2500.0)
    self.assertLess(d_slow_1, d_fast_1)
    self.assertGreater(d_fast_3, 1800.0)
    self.assertLessEqual(d_fast_3, 2500.0)

    # Decode EV4 0x363/0x364/0x099/0x09A(0xA9+0x49) for a left 2-of-4 mainline split at 1500 m
    dec = Ev4AdasisDecoder()
    # 0x363: map_lane_count = 4 (bits 50..53 in chunk[8:16])
    raw_363 = bytearray(16)
    raw_363[8:16] = ((100) | (4 << 50)).to_bytes(8, "little")
    dec.feed_frame(0, 0x363, bytes(raw_363), now=10.0)
    # 0x364: link_class = 1 (freeway)
    raw_364 = bytearray(16)
    raw_364[8:16] = (1).to_bytes(8, "little")
    dec.feed_frame(0, 0x364, bytes(raw_364), now=10.0)
    # 0x099: offset=1500, pidx=8, rstate=1, seg_fow=3, seg_lanes=2
    raw_099 = bytearray(24)
    raw_099[8:16] = (1500 | (8 << 13) | (1 << 22) | (1 << 24) | (3 << 32) | (2 << 36)).to_bytes(8, "little")
    dec.feed_frame(0, 0x099, bytes(raw_099), now=10.0)
    # 0x09A primary (0xA9): offset=1500, pidx=8, branch=0xA9, route=1, angle=-10 (246), fow=3, lanes=2
    raw_09a_p = bytearray(24)
    raw_09a_p[8:16] = (1500 | (8 << 13) | (0xA9 << 24) | (1 << 35) | (246 << 40) | (3 << 48) | (2 << 52)).to_bytes(8, "little")
    dec.feed_frame(0, 0x09A, bytes(raw_09a_p), now=10.05)
    # 0x09A branch (0x49): offset=1500, pidx=8, branch=0x49, route=1, angle=+15, fow=3, lanes=2
    raw_09a_b = bytearray(24)
    raw_09a_b[8:16] = (1500 | (8 << 13) | (0x49 << 24) | (1 << 35) | (15 << 40) | (3 << 48) | (2 << 52)).to_bytes(8, "little")
    dec.feed_frame(0, 0x09A, bytes(raw_09a_b), now=10.10)

    # First call latches lane_since; 0.30 s later lane is stable -> fork_prep_lane=2 (stay in lane 2, no need to go to lane 1!)
    dec.resolve_fork_lane(turn_info=3, remaining_m=1500.0, cur_lane=2, lane_cnt=4, now=10.15)
    res = dec.resolve_fork_lane(turn_info=3, remaining_m=1500.0, cur_lane=2, lane_cnt=4, now=10.50)
    self.assertEqual(res["fork_prep_lane"], 2)

  # --- Item 5: Content-Hashed Panda Firmware Version ---
  def test_item5_panda_firmware_source_version_deterministic(self):
    from panda.firmware_version import firmware_source_version
    repo = Path(__file__).resolve().parents[4]
    h1 = firmware_source_version(repo / "panda", repo / "opendbc_repo" / "opendbc" / "safety")
    h2 = firmware_source_version(repo / "panda", repo / "opendbc_repo" / "opendbc" / "safety")
    self.assertEqual(h1, h2)
    self.assertEqual(len(h1), 12)
    int(h1, 16)  # valid hex

  # --- Item 6: ej Boundary-Jump 320 ms Guard & Obstacle Avoidance Preservation ---
  def test_item6_ej_boundary_jump_suppression_and_obstacle_avoidance(self):
    g = CornerLaneCenterGuard(DT_CTRL)
    # Steady centered lane for 20 ticks
    md_ok = _make_model_v2(l_y0=-1.70, r_y0=1.70, l_p=0.95, r_p=0.95)
    for _ in range(20):
      g.update(True, 22.0, 0.0002, md_ok, camera_offset=0.0, center_gain=1.0, straight_deadzone=0.15)
    self.assertFalse(g.geom_suppressed)

    # Sudden vision boundary jump (width 3.4 -> 3.95 m, center jumps +0.28 m while path stays 0.0) -> suppresses centering!
    md_jump = _make_model_v2(l_y0=-1.70, r_y0=2.25, l_p=0.90, r_p=0.90)
    out_jump = g.update(True, 22.0, 0.0002, md_jump, camera_offset=0.0, center_gain=1.0, straight_deadzone=0.15)
    self.assertTrue(g.geom_suppressed)
    self.assertAlmostEqual(out_jump, 0.0, places=5)

    # After 1.0 s hold + 0.25 s stable geometry -> recovers cleanly
    md_stable = _make_model_v2(l_y0=-1.70, r_y0=1.70, l_p=0.95, r_p=0.95)
    for _ in range(135):
      g.update(True, 22.0, 0.0002, md_stable, camera_offset=0.0, center_gain=1.0, straight_deadzone=0.15)
    self.assertFalse(g.geom_suppressed)

    # In a genuine curve (e2e_curv=0.015), perspective lane-width breathing must NOT toggle geom_suppressed
    g_curv = CornerLaneCenterGuard(DT_CTRL)
    for i in range(40):
      md_c = _make_model_v2(l_y0=-2.30, r_y0=1.40 + (0.35 if (i // 10) % 2 else 0.0), l_p=0.75, r_p=0.80)
      g_curv.update(True, 10.0, 0.015, md_c, camera_offset=0.0, center_gain=1.0, straight_deadzone=0.15)
      self.assertFalse(g_curv.geom_suppressed)

    # Obstacle avoidance preservation: obstacle on right (+1), E2E shifts 0.30 m left (raw center = +0.30)
    g2 = CornerLaneCenterGuard(DT_CTRL)
    md_avoid = _make_model_v2(l_y0=-1.40, r_y0=2.00, l_p=0.95, r_p=0.95)
    for _ in range(60):
      d_avoid = g2.update(True, 16.0, 0.0002, md_avoid, camera_offset=0.0, center_gain=1.0,
                          straight_deadzone=0.15, avoidance_side=1)
    self.assertTrue(g2.avoidance_active)
    self.assertAlmostEqual(d_avoid, 0.0, places=5)

  # --- Item 7: SmapsSampler & DisplayScheduler ---
  def test_item7_smaps_sampler_and_display_scheduler(self):
    with tempfile.TemporaryDirectory() as td:
      root = Path(td)
      pdir = root / "1234"
      pdir.mkdir()
      # stat fields after ')': field 3..22 -> index 19 is starttime=999
      stat_fields = ["S"] + ["0"] * 18 + ["999"] + ["0"] * 30
      (pdir / "stat").write_text(f"1234 (test_proc) {' '.join(stat_fields)}\n", encoding="utf-8")
      (pdir / "smaps_rollup").write_text(
        "Rss: 20480 kB\nPss: 15360 kB\nPss_Anon: 10240 kB\nPss_Shmem: 1024 kB\nPrivate_Dirty: 8192 kB\n",
        encoding="utf-8",
      )
      sampler = SmapsSampler(root=root)
      sampler.update({1234: 999})
      # Step 1 opens & reads chunk, Step 2 reads EOF & commits cache
      sampler.next_step = 0.0
      sampler.step()
      sampler.next_step = 0.0
      sampler.step()
      sample = sampler.get(1234, 999, now=sampler.cache[1234].mono_time + 1.0)
      self.assertEqual(sample.pss, 15360 * 1024)
      self.assertEqual(sample.pss_anon, 10240 * 1024)
      self.assertEqual(sample.pss_shmem, 1024 * 1024)
      self.assertEqual(sample.private_dirty, 8192 * 1024)
      # PID reuse protection: wrong starttime returns empty sample
      self.assertEqual(sampler.get(1234, 1000, now=sample.mono_time + 1.0).pss, 0)

    # DisplayScheduler safe instantiation/update on non-Linux or disabled
    sched = DisplayScheduler(onroad_core=6, enabled=False, include_little=True)
    sched.update(onroad=True, force=True)


if __name__ == "__main__":
  unittest.main()
