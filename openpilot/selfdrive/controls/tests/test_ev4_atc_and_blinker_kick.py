import os
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import openpilot.selfdrive.controls.neokii.ev4_feature_diag as _diag_mod

_DIAG_TMP = None
_DIAG_ENV = None


def setUpModule() -> None:
  global _DIAG_TMP, _DIAG_ENV
  _DIAG_TMP = tempfile.TemporaryDirectory()
  _DIAG_ENV = patch.dict(os.environ, {"EV4_FEATURE_DIAG_DIR": _DIAG_TMP.name})
  _DIAG_ENV.start()
  _diag_mod._last_emit.clear()
  _diag_mod._ensured_dir = None


def tearDownModule() -> None:
  global _DIAG_TMP, _DIAG_ENV
  _diag_mod._last_emit.clear()
  _diag_mod._ensured_dir = None
  if _DIAG_ENV is not None:
    _DIAG_ENV.stop()
    _DIAG_ENV = None
  if _DIAG_TMP is not None:
    _DIAG_TMP.cleanup()
    _DIAG_TMP = None

from opendbc.car import structs
from opendbc.car.hyundai import spas
from opendbc.car.hyundai.carcontroller import Ev4BlinkerKickController
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR, HyundaiSafetyFlags
from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.selfdrive.controls.neokii.atc_controller import (
  ATC_MODE_FULL,
  ATC_MODE_GUIDE_ONLY,
  ATC_MODE_HIGHWAY,
  ATC_MODE_OFF,
  Ev4AtcController,
  classify_blinker_inputs,
)

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection


def _make_cs(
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


def _make_ev4_shm(
  *,
  tbt_active: bool = True,
  tbt_dir: str = "fork_right",
  tbt_dist_m: float = 1200.0,
  tbt_label: str = "동탄JC",
  link_class: int = 1,
  tunnel_active: bool = False,
  stub_dist_m: float = 0.0,
  current_lane: int = 2,
  lane_count: int = 4,
  left_style: str = "dashed",
  right_style: str = "dashed",
  front_left_blk: bool = False,
  front_right_blk: bool = False,
):
  return {
    "tbt": {
      "active": tbt_active,
      "direction": tbt_dir,
      "dist_m": tbt_dist_m,
      "label": tbt_label,
      "mode": "stock",
    },
    "adasis": {
      "available": True,
      "link_class": link_class,
      "road_class": 1 if link_class in (1, 2) else 4,
      "tunnel_active": tunnel_active,
      "stub_dist_m": stub_dist_m,
    },
    "lane_cam": {
      "available": True,
      "left_style": left_style,
      "right_style": right_style,
      "left_solid": left_style in ("solid_white", "solid_yellow"),
      "right_solid": right_style in ("solid_white", "solid_yellow"),
      "lane_pos_valid": 1 <= current_lane <= lane_count < 15,
      "current_lane": current_lane,
      "lane_count": lane_count,
    },
    "rear_radar": {
      "left": {"far_approach": False},
      "right": {"far_approach": False},
      "front_left": {"blocking": front_left_blk},
      "front_right": {"blocking": front_right_blk},
    },
  }


def _make_model_geom(*, left_open: bool = True, right_open: bool = True):
  n = 33
  cur_l = [-1.8] * n
  cur_r = [1.8] * n
  outer_l = [-5.4 if left_open else -2.3] * n
  outer_r = [5.4 if right_open else 2.3] * n
  edge_l = [-5.6 if left_open else -2.2] * n
  edge_r = [5.6 if right_open else 2.2] * n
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
    laneLineProbs=[
      0.8 if left_open else 0.0,
      0.9,
      0.9,
      0.8 if right_open else 0.0,
    ],
  )


class TestSpasAndBlinkerKick(unittest.TestCase):
  def test_spas_frame_crc_and_payload_invariants(self):
    f165 = spas.frame(0x165, 42, None, 0)
    self.assertEqual(f165.address, 0x165)
    self.assertEqual(f165.src, 0)
    self.assertEqual(len(f165.dat), 24)
    self.assertEqual(f165.dat[2], 42)
    self.assertEqual(f165.dat[3:], b"\x00" * 21)
    self.assertEqual(int.from_bytes(f165.dat[:2], "little"), spas.checksum(0x165, f165.dat))

    for direction, expected_b16 in ((None, 0x00), ("left", 0x60), ("right", 0x80)):
      f16a = spas.frame(0x16A, 255, direction, 0)
      self.assertEqual(len(f16a.dat), 32)
      self.assertEqual(f16a.dat[2], 255)
      self.assertEqual(f16a.dat[16], expected_b16)
      for idx in range(3, 32):
        if idx != 16:
          self.assertEqual(f16a.dat[idx], 0)
      self.assertEqual(int.from_bytes(f16a.dat[:2], "little"), spas.checksum(0x16A, f16a.dat))

  def test_spas_kick_compatibility_and_stock_monitor(self):
    ev4_fp = {0: {0x165: 24, 0x16A: 32, 0x3E3: 16}, 1: {0x165: 16}}
    self.assertTrue(spas.kick_compatible(ev4_fp, 0, True))
    self.assertFalse(spas.kick_compatible(ev4_fp, 1, True))   # ACAN bus 1 has 16B 0x165 -> rejected
    self.assertFalse(spas.kick_compatible(ev4_fp, 0, False))  # non camera-SCC -> rejected
    self.assertFalse(spas.kick_compatible({0: {0x165: 24, 0x16A: 32}}, 0, True))  # no stalk msg

    mon = spas.StockMonitor(bus=0)
    t = 100.0
    for i in range(10):
      f165 = spas.frame(0x165, i, None, 0)
      f16a = spas.frame(0x16A, i, None, 0)
      mon.observe(0x165, 0, f165.dat, t)
      mon.observe(0x16A, 0, f16a.dat, t)
      if i < 9:
        self.assertFalse(mon.stock_ready(t))
      t += 0.02
    self.assertTrue(mon.stock_ready(t - 0.02))
    self.assertFalse(mon.stock_ready(t + 0.2))  # timeout > 0.1s

    # Corrupted CRC resets readiness immediately
    bad = bytearray(spas.frame(0x16A, 10, None, 0).dat)
    bad[0] ^= 0xFF
    mon.observe(0x16A, 0, bytes(bad), t)
    self.assertFalse(mon.stock_ready(t))

  def test_ev4_interface_sets_canfd_blinker_kick_safety_flag(self):
    fp = {
      0: {0x35: 32, 0xEA: 24, 0x165: 24, 0x16A: 32, 0x3E3: 16, 0x1AA: 16, 0x175: 24, 0xA0: 24},
      1: {0x110: 32, 0x165: 16},
      2: {0x1A0: 32, 0xCB: 24, 0x1BA: 24},
    }
    cp = CarInterface.get_params(CAR.KIA_EV4, fp, [], True, False, False)
    self.assertTrue(bool(cp.safetyConfigs[-1].safetyParam & HyundaiSafetyFlags.CANFD_BLINKER_KICK.value))
    self.assertTrue(bool(cp.safetyConfigs[-1].safetyParam & HyundaiSafetyFlags.CAMERA_SCC.value))

  def test_blinker_classification_isolates_self_kick_and_prioritizes_driver_stalk(self):
    now = 50.0
    # 1. Own SPAS2 right kick lamp echo with zero physical stalk -> masked!
    cs_echo = _make_cs(right_blinker=True)
    bshm = {
      "mono": now, "stalk_valid": True, "left_stalk": False, "right_stalk": False,
      "driver_dir": "none", "kick_dir": "right", "kick_hold_until": now + 1.8, "spas_ready": True,
    }
    bc = classify_blinker_inputs(cs_echo, bshm, now)
    self.assertEqual(bc.driver_dir, "none")
    self.assertTrue(bc.self_kick_masked)

    # 2. Driver touches physical LEFT stalk during our right kick -> driver wins immediately!
    bshm_stalk = dict(bshm, left_stalk=True)
    bc_stalk = classify_blinker_inputs(cs_echo, bshm_stalk, now)
    self.assertEqual(bc_stalk.driver_dir, "left")
    self.assertTrue(bc_stalk.driver_confirmed)

    # 3. Zero-latency ButtonEvent physical stalk press also wins immediately!
    cs_evt = _make_cs(right_blinker=True, button_events=[SimpleNamespace(pressed=True, type="rightBlinker")])
    bc_evt = classify_blinker_inputs(cs_evt, bshm, now)
    self.assertEqual(bc_evt.driver_dir, "right")
    self.assertTrue(bc_evt.driver_confirmed)

    # 4. Opposite lamp during kick -> treated as driver override!
    cs_opp = _make_cs(left_blinker=True)
    bc_opp = classify_blinker_inputs(cs_opp, bshm, now)
    self.assertEqual(bc_opp.driver_dir, "left")
    self.assertTrue(bc_opp.driver_confirmed)

    # 5. Hazard lights -> cancels everything
    cs_haz = _make_cs(left_blinker=True, right_blinker=True)
    bc_haz = classify_blinker_inputs(cs_haz, bshm, now)
    self.assertEqual(bc_haz.driver_dir, "hazard")

  def test_ev4_blinker_kick_controller_nine_interlocks_and_off_tail(self):
    CP = SimpleNamespace(
      safetyConfigs=[SimpleNamespace(safetyParam=HyundaiSafetyFlags.CANFD_BLINKER_KICK.value)],
      flags=0,
    )
    CAN = SimpleNamespace(ECAN=0)
    ctrl = Ev4BlinkerKickController(CP, CAN)
    ctrl.enabled_cached = True
    ctrl._last_opt_mono = 100.0

    mon = spas.StockMonitor(bus=0)
    t = 100.0
    for i in range(12):
      mon.observe(0x165, 0, spas.frame(0x165, i, None, 0).dat, t)
      mon.observe(0x16A, 0, spas.frame(0x16A, i, None, 0).dat, t)
      t += 0.02

    CS = SimpleNamespace(
      spas_monitor=mon,
      ev4_left_stalk=False,
      ev4_right_stalk=False,
      ev4_driver_blinker_dir="none",
      ev4_kick_dir="none",
      ev4_kick_hold_until=0.0,
      out=SimpleNamespace(
        canValid=True,
        gearShifter=structs.CarState.GearShifter.drive,
        leftBlinker=False,
        rightBlinker=False,
      ),
    )
    CC = SimpleNamespace(enabled=True, latActive=True, leftBlinker=False, rightBlinker=True)
    atc_ok = {"mono": t, "blinker_req": "right", "blinker_req_id": 1}

    # Mismatched CC blinker -> blocked!
    CC_mismatch = SimpleNamespace(enabled=True, latActive=True, leftBlinker=True, rightBlinker=False)
    self.assertEqual(ctrl.update(0, CC_mismatch, CS, now=t, atc_status=atc_ok), [])

    # All 9 interlocks satisfied -> emits 0x165 + 0x16A (0x80 = right)
    sends = ctrl.update(0, CC, CS, now=t, atc_status=atc_ok)
    self.assertEqual(len(sends), 2)
    self.assertEqual(sends[0].address, 0x165)
    self.assertEqual(sends[1].address, 0x16A)
    self.assertEqual(sends[1].dat[16], 0x80)
    self.assertEqual(CS.ev4_kick_dir, "right")
    self.assertGreater(CS.ev4_kick_hold_until, t)

    # Driver presses physical stalk -> IMMEDIATELY emits clean-off (0x16A byte 16 == 0x00)
    CS.ev4_left_stalk = True
    off_sends = ctrl.update(1, CC, CS, now=t + 0.01, atc_status=atc_ok)
    self.assertEqual(len(off_sends), 2)
    self.assertEqual(off_sends[1].dat[16], 0x00)
    self.assertEqual(CS.ev4_kick_dir, "none")

    # Timeout cap (> 12s) stops kick automatically
    CS.ev4_left_stalk = False
    ctrl.off_tail_frames = 0
    atc_long = {"mono": t + 0.02, "blinker_req": "right", "blinker_req_id": 2}
    s_start = ctrl.update(2, CC, CS, now=t + 0.02, atc_status=atc_long)
    self.assertEqual(s_start[1].dat[16], 0x80)
    # Refresh stock monitor at t + 13.0s
    t2 = t + 13.0
    for i in range(12):
      mon.observe(0x165, 0, spas.frame(0x165, i, None, 0).dat, t2 + i * 0.02)
      mon.observe(0x16A, 0, spas.frame(0x16A, i, None, 0).dat, t2 + i * 0.02)
    t_over = t2 + 11 * 0.02
    s_over = ctrl.update(4, CC, CS, now=t_over, atc_status={"mono": t_over, "blinker_req": "right", "blinker_req_id": 2})
    self.assertEqual(s_over[1].dat[16], 0x00)
    self.assertEqual(CS.ev4_kick_dir, "none")


class TestEv4AtcControllerAndDesireHelper(unittest.TestCase):
  def test_tbt_priority_external_over_stock(self):
    atc = Ev4AtcController()
    cs = _make_cs(v_ego=28.0)
    ev4 = _make_ev4_shm(tbt_dir="fork_right", tbt_dist_m=1000.0, current_lane=2, lane_count=4)
    nda = {"is_highway": True, "tbt": {"active": True, "dir": "fork_left", "dist_m": 900, "label": "판교JC", "source": "carrotlink"}}
    # Warm up dashed confirm (>= 0.20s)
    t = 10.0
    for _ in range(6):
      dec = atc.update(cs, True, now=t, ev4_shm=ev4, nda_shm=nda, atc_mode=ATC_MODE_HIGHWAY, pre_lane_enabled=True, blinker_kick_enabled=True, publish_shm=False)
      t += 0.05
    self.assertEqual(dec.tbt_source, "carrotlink")
    self.assertEqual(dec.action, "pre_lane_left")
    self.assertEqual(dec.blinker_req, "left")

    # External inactive -> falls back to EV4 stock 0x2A3
    dec_fb = atc.update(cs, True, now=t, ev4_shm=ev4, nda_shm={"tbt": {"active": False}}, atc_mode=ATC_MODE_HIGHWAY, pre_lane_enabled=True, blinker_kick_enabled=True, publish_shm=False)
    self.assertEqual(dec_fb.tbt_source, "stock")
    self.assertEqual(dec_fb.action, "pre_lane_right")

  def test_highway_multi_lane_pre_change_then_ic_fork_exit_sequence(self):
    dh = DesireHelper(enable_atc=True)
    md = _make_model_geom(left_open=True, right_open=True)
    t = 100.0

    # Phase 1: Lane 2/4, fork_right 1300m -> dashed confirm (0.2s) -> pre-blink (1.2s) -> laneChangeRight
    ev4_l2 = _make_ev4_shm(tbt_dir="fork_right", tbt_dist_m=1300.0, current_lane=2, lane_count=4)
    for _ in range(6):
      cs = _make_cs(v_ego=27.8)
      dh.update(cs, True, 0.0, modeldata=md, now=t, ev4_shm=ev4_l2, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_HIGHWAY, pre_lane_enabled=True, blinker_kick_enabled=True, publish_atc_shm=False)
      t += DT_MDL
    self.assertEqual(dh.lane_change_state, LaneChangeState.preLaneChange)
    self.assertEqual(dh.lane_change_direction, LaneChangeDirection.right)
    self.assertTrue(dh.atc_active_lc)

    # Simulate EV4 lamp echoing rightBlinker=True during 1.2s pre-blink (NO physical stalk!)
    for _ in range(25):
      cs_echo = _make_cs(v_ego=27.8, right_blinker=True)
      bshm = {"mono": t, "stalk_valid": True, "left_stalk": False, "right_stalk": False, "driver_dir": "none", "kick_dir": "right", "kick_hold_until": t + 1.8}
      dh.update(cs_echo, True, 0.0, modeldata=md, now=t, ev4_shm=ev4_l2, nda_shm={}, blinker_shm=bshm, atc_mode=ATC_MODE_HIGHWAY, pre_lane_enabled=True, blinker_kick_enabled=True, publish_atc_shm=False)
      t += DT_MDL
    self.assertEqual(dh.lane_change_state, LaneChangeState.laneChangeStarting)
    self.assertEqual(dh.desire, log.Desire.laneChangeRight)

    # Complete lane crossing -> laneChangeFinishing -> off (with 3.5s cooldown)
    for _ in range(12):
      cs_echo = _make_cs(v_ego=27.8, right_blinker=True)
      dh.update(cs_echo, True, 0.0, modeldata=md, now=t, ev4_shm=ev4_l2, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_HIGHWAY, pre_lane_enabled=True, blinker_kick_enabled=True, publish_atc_shm=False)
      t += DT_MDL
    self.assertEqual(dh.lane_change_state, LaneChangeState.laneChangeFinishing)
    self.assertEqual(dh.last_atc_decision.blinker_req, "none")  # blinker turns off cleanly on finishing!

    for _ in range(22):
      # Residual lamp tail after kick stopped MUST NOT trigger a manual lane change!
      cs_tail = _make_cs(v_ego=27.8, right_blinker=True)
      dh.update(cs_tail, True, 0.0, modeldata=md, now=t, ev4_shm=ev4_l2, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_HIGHWAY, pre_lane_enabled=True, blinker_kick_enabled=True, publish_atc_shm=False)
      t += DT_MDL
    self.assertEqual(dh.lane_change_state, LaneChangeState.off)

    # Phase 2: Already in rightmost lane 4/4 at 900m -> NO pre-lane change!
    t += 4.0
    ev4_l4 = _make_ev4_shm(tbt_dir="fork_right", tbt_dist_m=900.0, current_lane=4, lane_count=4)
    dh.update(_make_cs(v_ego=27.8), True, 0.0, modeldata=md, now=t, ev4_shm=ev4_l4, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_HIGHWAY, pre_lane_enabled=True, blinker_kick_enabled=True, publish_atc_shm=False)
    self.assertEqual(dh.lane_change_state, LaneChangeState.off)
    self.assertIn("끝차로", dh.last_atc_decision.hud_badge)

    # Phase 3: Within fork trigger distance (230m at 100 km/h) -> 0.8s pre-blink -> fork_right laneChangeRight!
    ev4_fork = _make_ev4_shm(tbt_dir="fork_right", tbt_dist_m=230.0, current_lane=4, lane_count=4)
    for _ in range(20):
      dh.update(_make_cs(v_ego=27.8), True, 0.0, modeldata=md, now=t, ev4_shm=ev4_fork, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_HIGHWAY, pre_lane_enabled=True, blinker_kick_enabled=True, publish_atc_shm=False)
      t += DT_MDL
    self.assertEqual(dh.lane_change_state, LaneChangeState.laneChangeStarting)
    self.assertEqual(dh.desire, log.Desire.laneChangeRight)

    # Finish fork exit -> fork_done latched so it NEVER double-shifts onto shoulder!
    for _ in range(36):
      dh.update(_make_cs(v_ego=27.8), True, 0.0, modeldata=md, now=t, ev4_shm=ev4_fork, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_HIGHWAY, pre_lane_enabled=True, blinker_kick_enabled=True, publish_atc_shm=False)
      t += DT_MDL
    self.assertEqual(dh.lane_change_state, LaneChangeState.off)
    t += 4.0
    dh.update(_make_cs(v_ego=27.8), True, 0.0, modeldata=md, now=t, ev4_shm=ev4_fork, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_HIGHWAY, pre_lane_enabled=True, blinker_kick_enabled=True, publish_atc_shm=False)
    self.assertEqual(dh.lane_change_state, LaneChangeState.off)
    self.assertIn("진출완료", dh.last_atc_decision.hud_badge)

  def test_safety_guards_solid_hold_bsd_front_corner_tunnel_earlier_exit_and_driver_cancel(self):
    atc = Ev4AtcController()
    cs = _make_cs(v_ego=27.8)
    t = 200.0

    # 1. Solid line blocks + 1.0s solid-clear hold blocks transient dashed flicker
    ev4_solid = _make_ev4_shm(tbt_dir="fork_right", tbt_dist_m=1000.0, current_lane=2, lane_count=4, right_style="solid_white")
    d1 = atc.update(cs, True, now=t, ev4_shm=ev4_solid, nda_shm={}, atc_mode=ATC_MODE_HIGHWAY, pre_lane_enabled=True, blinker_kick_enabled=True, publish_shm=False)
    self.assertFalse(d1.gates_clear)
    self.assertEqual(d1.blocked_reason, "실선 대기")

    ev4_dash = _make_ev4_shm(tbt_dir="fork_right", tbt_dist_m=990.0, current_lane=2, lane_count=4, right_style="dashed")
    d2 = atc.update(cs, True, now=t + 0.5, ev4_shm=ev4_dash, nda_shm={}, atc_mode=ATC_MODE_HIGHWAY, pre_lane_enabled=True, blinker_kick_enabled=True, publish_shm=False)
    self.assertFalse(d2.gates_clear)  # still within 1.0s solid hold!

    # After 1.0s solid hold + 0.2s dashed sustain -> clear!
    t_clear = t + 1.1
    for _ in range(6):
      d3 = atc.update(cs, True, now=t_clear, ev4_shm=ev4_dash, nda_shm={}, atc_mode=ATC_MODE_HIGHWAY, pre_lane_enabled=True, blinker_kick_enabled=True, publish_shm=False)
      t_clear += 0.05
    self.assertTrue(d3.gates_clear)

    # 2. Tunnel blocks
    ev4_tun = _make_ev4_shm(tbt_dir="fork_right", tbt_dist_m=900.0, current_lane=2, lane_count=4, tunnel_active=True)
    d_tun = atc.update(cs, True, now=t_clear, ev4_shm=ev4_tun, nda_shm={}, atc_mode=ATC_MODE_HIGHWAY, pre_lane_enabled=True, blinker_kick_enabled=True, publish_shm=False)
    self.assertFalse(d_tun.gates_clear)
    self.assertEqual(d_tun.blocked_reason, "터널 대기")

    # 3. Front-corner vehicle blocks
    ev4_fc = _make_ev4_shm(tbt_dir="fork_right", tbt_dist_m=900.0, current_lane=2, lane_count=4, front_right_blk=True)
    d_fc = atc.update(cs, True, now=t_clear + 0.05, ev4_shm=ev4_fc, nda_shm={}, atc_mode=ATC_MODE_HIGHWAY, pre_lane_enabled=True, blinker_kick_enabled=True, publish_shm=False)
    self.assertFalse(d_fc.gates_clear)
    self.assertEqual(d_fc.blocked_reason, "측방차량 대기")

    # 4. BSD blocks
    cs_bsd = _make_cs(v_ego=27.8, right_bsd=True)
    d_bsd = atc.update(cs_bsd, True, now=t_clear + 0.1, ev4_shm=ev4_dash, nda_shm={}, atc_mode=ATC_MODE_HIGHWAY, pre_lane_enabled=True, blinker_kick_enabled=True, publish_shm=False)
    self.assertFalse(d_bsd.gates_clear)
    self.assertEqual(d_bsd.blocked_reason, "후측방 대기")

    # 5. Earlier exit stub prevents entering outermost lane prematurely
    ev4_early = _make_ev4_shm(tbt_dir="fork_right", tbt_dist_m=800.0, stub_dist_m=200.0, current_lane=3, lane_count=4)
    d_early = atc.update(cs, True, now=t_clear + 0.15, ev4_shm=ev4_early, nda_shm={}, atc_mode=ATC_MODE_HIGHWAY, pre_lane_enabled=True, blinker_kick_enabled=True, publish_shm=False)
    self.assertFalse(d_early.gates_clear)
    self.assertEqual(d_early.blocked_reason, "앞선 분기 대기")

    # 6. Guide-only mode never executes or requests blinker
    d_guide = atc.update(cs, True, now=t_clear + 0.2, ev4_shm=ev4_dash, nda_shm={}, atc_mode=ATC_MODE_GUIDE_ONLY, pre_lane_enabled=True, blinker_kick_enabled=True, publish_shm=False)
    self.assertFalse(d_guide.should_execute)
    self.assertEqual(d_guide.blinker_req, "none")
    self.assertTrue(bool(d_guide.hud_badge))

    # 7. Opposite steering torque cancels ATC immediately and latches suppression
    dh = DesireHelper(enable_atc=True)
    md = _make_model_geom(left_open=True, right_open=True)
    t_c = 300.0
    for _ in range(6):
      dh.update(_make_cs(v_ego=27.8), True, 0.0, modeldata=md, now=t_c, ev4_shm=ev4_dash, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_HIGHWAY, pre_lane_enabled=True, blinker_kick_enabled=True, publish_atc_shm=False)
      t_c += DT_MDL
    self.assertEqual(dh.lane_change_state, LaneChangeState.preLaneChange)
    # Driver steers LEFT (positive torque) against RIGHT ATC -> instant cancel + suppressed!
    dh.update(_make_cs(v_ego=27.8, steering_pressed=True, steering_torque=120.0), True, 0.0, modeldata=md, now=t_c, ev4_shm=ev4_dash, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_HIGHWAY, pre_lane_enabled=True, blinker_kick_enabled=True, publish_atc_shm=False)
    self.assertEqual(dh.lane_change_state, LaneChangeState.off)
    t_c += DT_MDL
    dh.update(_make_cs(v_ego=27.8), True, 0.0, modeldata=md, now=t_c, ev4_shm=ev4_dash, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_HIGHWAY, pre_lane_enabled=True, blinker_kick_enabled=True, publish_atc_shm=False)
    self.assertEqual(dh.lane_change_state, LaneChangeState.off)
    self.assertEqual(dh.last_atc_decision.blocked_reason, "운전자 취소")

  def test_full_mode_urban_turn_desire_and_angle_cap(self):
    dh = DesireHelper(enable_atc=True)
    ev4_pre = _make_ev4_shm(tbt_dir="left", tbt_dist_m=60.0, link_class=4, current_lane=1, lane_count=3)
    ev4_city = _make_ev4_shm(tbt_dir="left", tbt_dist_m=38.0, link_class=4, current_lane=1, lane_count=3)
    # Mode 2 (Highway only) ignores city turn
    dh.update(_make_cs(v_ego=10.0), True, 0.0, now=400.0, ev4_shm=ev4_city, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_HIGHWAY, pre_lane_enabled=True, blinker_kick_enabled=True, publish_atc_shm=False)
    self.assertEqual(dh.desire, log.Desire.none)

    # Mode 3 (Full) pre-blinks at 60m before entering turn desire zone
    dh.update(_make_cs(v_ego=10.0), True, 0.0, now=400.05, ev4_shm=ev4_pre, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_FULL, pre_lane_enabled=True, blinker_kick_enabled=True, publish_atc_shm=False)
    self.assertEqual(dh.desire, log.Desire.none)
    self.assertEqual(dh.last_atc_decision.blinker_req, "left")

    # Mode 3 (Full) activates turnLeft desire + auto blinker inside turn zone (38m) below 60 km/h
    dh.update(_make_cs(v_ego=10.0), True, 0.0, now=400.1, ev4_shm=ev4_city, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_FULL, pre_lane_enabled=True, blinker_kick_enabled=True, publish_atc_shm=False)
    self.assertEqual(dh.desire, log.Desire.turnLeft)
    self.assertEqual(dh.last_atc_decision.blinker_req, "left")

    # Near EV4 176.7 deg cap (>155 deg) -> backs off safely
    dh.update(_make_cs(v_ego=8.0, steering_angle_deg=162.0), True, 0.0, now=400.2, ev4_shm=ev4_city, nda_shm={}, blinker_shm={}, atc_mode=ATC_MODE_FULL, pre_lane_enabled=True, blinker_kick_enabled=True, publish_atc_shm=False)
    self.assertEqual(dh.desire, log.Desire.none)
    self.assertEqual(dh.last_atc_decision.blocked_reason, "조향각 한계")

  def test_mode_off_is_completely_inert(self):
    atc = Ev4AtcController()
    ev4 = _make_ev4_shm(tbt_dir="fork_right", tbt_dist_m=220.0, current_lane=4, lane_count=4)
    dec = atc.update(_make_cs(v_ego=27.8), True, now=500.0, ev4_shm=ev4, nda_shm={}, atc_mode=ATC_MODE_OFF, publish_shm=False)
    self.assertFalse(dec.active)
    self.assertEqual(dec.blinker_req, "none")

  def test_ev4_adasis_ramp_curve_decel_arms_on_tbt_fork_exit(self):
    from openpilot.selfdrive.controls.neokii.ev4_adas_navi import Ev4AdasisDecoder
    dec = Ev4AdasisDecoder()
    now = 100.0
    dec.last_364_mono = now
    dec.link_class = 1
    dec.frw_info = 2
    dec.route_state = 1
    dec._add_curve(dec.ramp_curves, 120.0, 80.0, 511 + 12, is_ramp=True)  # R=52.8m tight ramp
    # Without blinker and without TBT fork -> ramp curve stays unarmed
    spd0, _, ramp0 = dec.compute_curve_preview(left_blinker=False, right_blinker=False, fork_exit_armed=False, now=now)
    self.assertEqual(spd0, 0.0)
    self.assertFalse(ramp0)
    # With TBT fork armed -> ramp curve pre-decelerates smoothly even before blinker lights!
    spd1, dist1, ramp1 = dec.compute_curve_preview(left_blinker=False, right_blinker=False, fork_exit_armed=True, now=now)
    self.assertTrue(ramp1)
    self.assertGreater(spd1, 30.0)
    self.assertLess(spd1, 95.0)
    self.assertAlmostEqual(dist1, 120.0, delta=1.0)

  def test_turzx_hud_renders_all_atc_phases_cleanly(self):
    from openpilot.selfdrive.controls.neokii.turzx_hud import HudTelemetryState, TurzxHudRenderer
    renderer = TurzxHudRenderer()
    for theme in ("dark", "light"):
      for phase, action, blinker_req, badge, blocked in (
        ("pre_blink", "pre_lane_right", "right", "ATC 우측 깜빡이", ""),
        ("lane_change", "pre_lane_right", "right", "ATC 우측 차로이동", ""),
        ("waiting", "pre_lane_right", "none", "ATC 실선 대기", "실선 대기"),
        ("turn", "turn_left", "left", "ATC 좌측 회전", ""),
        ("idle", "none", "none", "ATC 우측 끝차로 대기", ""),
      ):
        st = HudTelemetryState("KIA EV4")
        st.onroad = True
        st.enabled = True
        st.lat_active = True
        st.long_active = True
        st.v_kph = 96.0
        st.set_kph = 100.0
        st.gear = "D"
        st.tbt_active = True
        st.tbt_dir = "left" if phase == "turn" else "fork_right"
        st.tbt_dist_m = 45 if phase == "turn" else 920
        st.tbt_label = "판교역 사거리" if phase == "turn" else "동탄JC"
        st.lane_current = 2
        st.lane_count = 4
        st.lane_change_state = "laneChangeStarting" if phase == "lane_change" else ("preLaneChange" if phase == "pre_blink" else "off")
        st.lane_change_dir = 1 if action.endswith("_right") else (-1 if action.endswith("_left") else 0)
        st.apply_ev4_atc_status({
          "active": phase != "idle",
          "mode": 3 if phase == "turn" else 2,
          "phase": phase,
          "action": action,
          "blinker_req": blinker_req,
          "blocked_reason": blocked,
          "hud_badge": badge,
        })
        im = renderer.render(st, {"page": 1, "theme": theme})
        self.assertEqual(im.size, (1920, 462))

  def test_special_maneuvers_roundabout_uturn_and_tollgate(self):
    from openpilot.selfdrive.controls.neokii.turzx_hud import HudTelemetryState, TurzxHudRenderer
    atc = Ev4AtcController()

    # 1. Roundabout: smooth kinematic pre-deceleration without blind steering; right exit blinker ONLY on explicit exit
    ev4_rb = _make_ev4_shm(tbt_dir="roundabout", tbt_dist_m=60.0, current_lane=1, lane_count=2, link_class=4)
    d_rb = atc.update(_make_cs(v_ego=13.9), True, now=600.0, ev4_shm=ev4_rb, nda_shm={}, atc_mode=ATC_MODE_FULL, publish_shm=False)
    self.assertTrue(d_rb.active)
    self.assertEqual(d_rb.action, "roundabout")
    self.assertEqual(d_rb.desire_type, "none")
    self.assertEqual(d_rb.blinker_req, "none")
    self.assertGreater(d_rb.target_speed_kph, 27.0)
    self.assertLess(d_rb.target_speed_kph, 50.0)

    ev4_rb_exit = _make_ev4_shm(tbt_dir="roundabout", tbt_dist_m=22.0, current_lane=1, lane_count=2, link_class=6)
    ev4_rb_exit["tbt"]["roundabout_exiting"] = True
    d_rb_ex = atc.update(_make_cs(v_ego=7.5), True, now=602.0, ev4_shm=ev4_rb_exit, nda_shm={}, atc_mode=ATC_MODE_FULL, publish_shm=False)
    self.assertEqual(d_rb_ex.action, "roundabout")
    self.assertEqual(d_rb_ex.blinker_req, "right")
    self.assertIn("탈출", d_rb_ex.hud_badge)

    # 2. U-Turn: auto pre-lane move to Lane 1 at 320m (FULL mode), then smooth 20kph decel + left blinker + driver steer <=60m
    ev4_ut_pre = _make_ev4_shm(tbt_dir="uturn", tbt_dist_m=320.0, current_lane=2, lane_count=3, left_style="dashed", link_class=4)
    for step in range(4):
      d_ut_pre = atc.update(_make_cs(v_ego=13.9), True, now=610.0 + step * 0.1, ev4_shm=ev4_ut_pre, nda_shm={}, atc_mode=ATC_MODE_FULL, publish_shm=False)
    self.assertTrue(d_ut_pre.active)
    self.assertEqual(d_ut_pre.action, "pre_lane_left")
    self.assertEqual(d_ut_pre.desire_type, "lane_change")
    self.assertEqual(d_ut_pre.blinker_req, "left")

    ev4_ut_near = _make_ev4_shm(tbt_dir="uturn", tbt_dist_m=45.0, current_lane=1, lane_count=3, left_style="solid_yellow", link_class=4)
    d_ut_near = atc.update(_make_cs(v_ego=9.0), True, now=615.0, ev4_shm=ev4_ut_near, nda_shm={}, atc_mode=ATC_MODE_FULL, publish_shm=False)
    self.assertTrue(d_ut_near.active)
    self.assertEqual(d_ut_near.action, "uturn")
    self.assertEqual(d_ut_near.desire_type, "none")
    self.assertEqual(d_ut_near.blinker_req, "left")
    self.assertGreater(d_ut_near.target_speed_kph, 19.0)
    self.assertLess(d_ut_near.target_speed_kph, 42.0)

    # 3. Tollgate: visual awareness & overtake guard ONLY — zero automatic speed reduction regardless of lane count
    ev4_toll = _make_ev4_shm(tbt_dir="toll", tbt_dist_m=150.0, current_lane=1, lane_count=2, link_class=1)
    d_toll = atc.update(_make_cs(v_ego=27.8), True, now=620.0, ev4_shm=ev4_toll, nda_shm={}, atc_mode=ATC_MODE_HIGHWAY, publish_shm=False)
    self.assertTrue(d_toll.active)
    self.assertEqual(d_toll.action, "toll")
    self.assertEqual(d_toll.target_speed_kph, 0.0)

    ev4_adasis_toll = _make_ev4_shm(tbt_dir="none", tbt_dist_m=0.0, current_lane=1, lane_count=2, link_class=1)
    ev4_adasis_toll["tbt"]["active"] = False
    ev4_adasis_toll["adasis"]["toll_active"] = True
    d_ad_toll = atc.update(_make_cs(v_ego=25.0), True, now=622.0, ev4_shm=ev4_adasis_toll, nda_shm={}, atc_mode=ATC_MODE_HIGHWAY, publish_shm=False)
    self.assertTrue(d_ad_toll.active)
    self.assertEqual(d_ad_toll.action, "toll")
    self.assertEqual(d_ad_toll.target_speed_kph, 0.0)

    # 3b. Highway 4-lane multi-lane Hi-Pass (000000b2--23/24): MUST NOT decelerate!
    ev4_hipass = _make_ev4_shm(tbt_dir="none", tbt_dist_m=0.0, current_lane=2, lane_count=4, link_class=1)
    ev4_hipass["tbt"]["active"] = False
    ev4_hipass["adasis"]["toll_active"] = True
    ev4_hipass["adasis"]["map_lane_count"] = 4
    ev4_hipass["adasis"]["speed_limit_kph"] = 100
    d_hp = atc.update(_make_cs(v_ego=27.8), True, now=624.0, ev4_shm=ev4_hipass, nda_shm={}, atc_mode=ATC_MODE_HIGHWAY, publish_shm=False)
    self.assertEqual(d_hp.target_speed_kph, 0.0)
    ev4_hipass_tbt = _make_ev4_shm(tbt_dir="toll", tbt_dist_m=150.0, current_lane=2, lane_count=4, link_class=1)
    ev4_hipass_tbt["adasis"]["map_lane_count"] = 4
    ev4_hipass_tbt["adasis"]["speed_limit_kph"] = 100
    d_hp_tbt = atc.update(_make_cs(v_ego=27.8), True, now=626.0, ev4_shm=ev4_hipass_tbt, nda_shm={}, atc_mode=ATC_MODE_HIGHWAY, publish_shm=False)
    self.assertEqual(d_hp_tbt.target_speed_kph, 0.0)

    # 4. TURZX HUD renders 3D Roundabout, 3D U-Turn, and Tollgate pass-through cleanly in dark & light themes
    renderer = TurzxHudRenderer()
    for theme in ("dark", "light"):
      for tdir, action, dist_m, lbl, spd, blk, badge in (
        ("roundabout", "roundabout", 65, "회전교차로", 28.0, "none", "ATC 회전교차로 감속"),
        ("roundabout", "roundabout", 20, "회전교차로", 28.0, "right", "ATC 회전교차로 탈출"),
        ("uturn", "uturn", 45, "유턴", 20.0, "left", "ATC 유턴 직접 조향"),
        ("toll", "toll", 160, "서울톨게이트", 0.0, "none", "톨게이트 통과"),
      ):
        st = HudTelemetryState("KIA EV4")
        st.onroad = True
        st.enabled = True
        st.lat_active = True
        st.long_active = True
        st.v_kph = 50.0
        st.set_kph = 80.0
        st.gear = "D"
        st.lane_current = 1 if tdir == "uturn" else 2
        st.lane_count = 3
        st.tbt_active = True
        st.tbt_dir = tdir
        st.tbt_dist_m = dist_m
        st.tbt_label = lbl
        st.adasis_toll_active = (tdir == "toll")
        st.apply_ev4_atc_status({
          "active": True, "mode": 3, "phase": "ready" if tdir == "toll" else "waiting",
          "action": action, "blinker_req": blk, "target_speed_kph": spd, "hud_badge": badge,
        })
        im = renderer.render(st, {"page": 1, "theme": theme})
        self.assertEqual(im.size, (1920, 462))

  def test_roundabout_all_12_clock_directions_atc_and_hud(self):
    from openpilot.selfdrive.controls.neokii.atc_controller import parse_roundabout_clock
    from openpilot.selfdrive.controls.neokii.navi_controller import CARROT_TBT_TURN_MAP
    from openpilot.selfdrive.controls.neokii.turzx_hud import HudTelemetryState, TurzxHudRenderer

    # 1. All 12 Carrot/TMAP roundabout turn codes (131..142 -> rotary_1..rotary_12) preserved!
    for code, hr in zip(range(131, 143), range(1, 13)):
      tdir, tlbl = CARROT_TBT_TURN_MAP[code]
      self.assertEqual(tdir, f"rotary_{hr}")
      self.assertEqual(parse_roundabout_clock(tdir, tlbl), hr)

    # 2. CarPlay / Korean label fallback parsing ((우)->3, (직)->12, (좌)->9, 회차->6)
    self.assertEqual(parse_roundabout_clock("roundabout", "회전교차로(우)"), 3)
    self.assertEqual(parse_roundabout_clock("roundabout", "회전교차로(직)"), 12)
    self.assertEqual(parse_roundabout_clock("roundabout", "회전교차로(좌)"), 9)
    self.assertEqual(parse_roundabout_clock("roundabout", "6시 방향 회차"), 6)

    # 3. ATC recognizes all 12 clock directions, displays exact clock badge, and assists right blinker on near 2~5시 exit
    atc = Ev4AtcController()
    for hr, expected_tag in ((3, "3시"), (12, "12시 직진"), (9, "9시"), (2, "2시"), (10, "10시"), (6, "6시 회차")):
      ev4_rb = _make_ev4_shm(tbt_dir=f"rotary_{hr}", tbt_dist_m=65.0, current_lane=1, lane_count=2, link_class=4)
      d_rb = atc.update(_make_cs(v_ego=12.5), True, now=700.0 + hr, ev4_shm=ev4_rb, nda_shm={}, atc_mode=ATC_MODE_FULL, publish_shm=False)
      self.assertTrue(d_rb.active)
      self.assertEqual(d_rb.action, "roundabout")
      self.assertIn(expected_tag, d_rb.hud_badge)

    ev4_rb3_near = _make_ev4_shm(tbt_dir="rotary_3", tbt_dist_m=24.0, current_lane=2, lane_count=2, link_class=4)
    d_rb3_ex = atc.update(_make_cs(v_ego=7.5), True, now=720.0, ev4_shm=ev4_rb3_near, nda_shm={}, atc_mode=ATC_MODE_FULL, publish_shm=False)
    self.assertEqual(d_rb3_ex.blinker_req, "right")
    self.assertIn("3시 탈출", d_rb3_ex.hud_badge)

    # 4. TURZX HUD renders ALL 12 roundabout clock directions (4-way + 5-way/6-way diagonal + 6시 회차) cleanly!
    renderer = TurzxHudRenderer()
    for hr in range(1, 13):
      st = HudTelemetryState("KIA EV4")
      st.onroad = True
      st.enabled = True
      st.lat_active = True
      st.long_active = True
      st.v_kph = 28.0
      st.set_kph = 50.0
      st.gear = "D"
      st.lane_current = 1
      st.lane_count = 2
      st.tbt_active = True
      st.tbt_dir = f"rotary_{hr}"
      st.tbt_dist_m = 55
      st.tbt_label = f"{hr}시 방향 회전교차로"
      st.apply_ev4_atc_status({
        "active": True, "mode": 3, "phase": "waiting",
        "action": "roundabout", "blinker_req": "right" if hr == 3 else "none",
        "target_speed_kph": 28.0, "hud_badge": f"ATC 회전교차로 {hr}시 감속",
      })
      im = renderer.render(st, {"page": 1, "theme": "dark" if (hr % 2 == 1) else "light"})
      self.assertEqual(im.size, (1920, 462))

  def test_hud_split_zone_portrait_parity_and_thermal_pacing(self):
    from io import BytesIO
    from PIL import Image
    from openpilot.selfdrive.controls.neokii.turzx_hud import HudTelemetryState, TurzxHudController, TurzxHudRenderer
    from openpilot.selfdrive.controls.neokii.turzx_usb import encode_portrait_jpeg

    renderer = TurzxHudRenderer()
    st = HudTelemetryState("KIA EV4")
    st.onroad = True
    st.enabled = True
    st.lat_active = True
    st.long_active = True
    st.v_kph = 78.0
    st.set_kph = 100.0
    st.gear = "D"
    st.navi_active = 1
    st.is_e2e = True
    st.scc_bus = 2
    st.lane_current = 2
    st.lane_count = 3
    st.lead_present = True
    st.lead_radar = True
    st.lead_d_rel = 40.0
    st.lead_v_kph = 76.0
    st.batt_soc_pct = 78.0
    st.batt_power_kw = -12.5

    # 1. Verify split-zone rotated portrait JPEG is BIT-FOR-BIT identical to full-frame transpose (both orientations!)
    for rot180 in (False, True):
      pad_split = Image.new("RGB", (464, 1920), (0, 0, 0))
      pad_full = Image.new("RGB", (464, 1920), (0, 0, 0))
      zcache: dict = {}
      steps = [
        ("dark", 78.0, 0, 0),
        ("dark", 78.0, 0, 0),     # steady hit on both left & right rotated tiles
        ("dark", 83.0, 0, 0),     # left dirty only (hero speed change)
        ("dark", 83.0, 80, 250),  # top_amber_glow enabled -> both sides invalidated
        ("light", 83.0, 0, 0),    # theme switch -> both sides invalidated
      ]
      for theme, v_kph, cam_kph, cam_dist in steps:
        st.v_kph = v_kph
        st.cam_limit_kph = cam_kph
        st.cam_dist_m = cam_dist
        im = renderer.render(st, {"page": 1, "theme": theme})
        self.assertIsNotNone(renderer.last_p1_zone_keys)
        jpg_split = encode_portrait_jpeg(
          im, portrait_size=(464, 1920), quality=84, subsampling=2, rotate_180=rot180,
          buf=BytesIO(), pad_canvas=pad_split, zone_keys=renderer.last_p1_zone_keys, zone_cache=zcache,
        )
        jpg_full = encode_portrait_jpeg(
          im, portrait_size=(464, 1920), quality=84, subsampling=2, rotate_180=rot180,
          buf=BytesIO(), pad_canvas=pad_full,
        )
        self.assertEqual(jpg_split, jpg_full, f"Split-zone portrait mismatch for rot180={rot180} theme={theme} v={v_kph} cam={cam_kph}")

      # Non-Page-1 page clears last_p1_zone_keys & resets zone_cache safely
      im_p2 = renderer.render(st, {"page": 2, "theme": "dark"})
      self.assertIsNone(renderer.last_p1_zone_keys)
      jpg_p2_s = encode_portrait_jpeg(
        im_p2, portrait_size=(464, 1920), quality=84, subsampling=2, rotate_180=rot180,
        buf=BytesIO(), pad_canvas=pad_split, zone_keys=renderer.last_p1_zone_keys, zone_cache=zcache,
      )
      jpg_p2_f = encode_portrait_jpeg(
        im_p2, portrait_size=(464, 1920), quality=84, subsampling=2, rotate_180=rot180,
        buf=BytesIO(), pad_canvas=pad_full,
      )
      self.assertEqual(jpg_p2_s, jpg_p2_f)
      self.assertEqual(zcache, {})

    # 2. Verify smart 24 FPS auto cap (18 FPS Camera AR) and stepped thermal throttling in _compute_pacing
    class _DummyParams:
      def get(self, *_a, **_k): return None
      def get_bool(self, *_a, **_k): return False
    ctrl = TurzxHudController(params=_DummyParams(), usb_device=None)
    ctrl.telemetry.onroad = True
    ctrl.telemetry.standstill = False
    ctrl.telemetry.v_kph = 80.0
    cfg_auto = {"page": 1, "fps": 0}
    ctrl.telemetry.max_temp_c = 52.0
    iv0, m0 = ctrl._compute_pacing(cfg_auto, in_park_grace=False, show_park=False)
    self.assertAlmostEqual(iv0, 1.0 / 24.0, places=4)
    self.assertIn("24FPS", m0)

    iv0_ar, m0_ar = ctrl._compute_pacing(cfg_auto, in_park_grace=False, show_park=False, camera_ar_active=True)
    self.assertAlmostEqual(iv0_ar, 1.0 / 18.0, places=4)
    self.assertIn("18FPS", m0_ar)

    ctrl.telemetry.max_temp_c = 69.0
    iv1, m1 = ctrl._compute_pacing(cfg_auto, in_park_grace=False, show_park=False)
    self.assertAlmostEqual(iv1, 1.0 / 12.0, places=4)
    self.assertIn("12FPS", m1)

    ctrl.telemetry.max_temp_c = 76.0
    iv2, m2 = ctrl._compute_pacing(cfg_auto, in_park_grace=False, show_park=False)
    self.assertAlmostEqual(iv2, 1.0 / 8.0, places=4)
    self.assertIn("8FPS", m2)

    ctrl.telemetry.max_temp_c = 83.0
    iv3, m3 = ctrl._compute_pacing(cfg_auto, in_park_grace=False, show_park=False)
    self.assertAlmostEqual(iv3, 1.0 / 5.0, places=4)
    self.assertIn("5FPS", m3)

  def test_auto_overtake_slow_lead_preemptive_fast_and_return_right(self):
    from openpilot.selfdrive.controls.neokii.atc_controller import (
      ATC_MODE_OFF,
      AutoOvertakeConfig,
    )

    def _lead(present=True, radar=True, d_rel=45.0, v_kph=75.0):
      return {"leadOne": {"present": present, "radar": radar, "dRel": d_rel, "vLead": v_kph / 3.6, "vLeadK": v_kph / 3.6}}

    # 1. Slow-lead normal Auto Overtake works even with atc_mode=OFF!
    atc = Ev4AtcController()
    ot_cfg = AutoOvertakeConfig(
      enabled=True, min_speed_kph=60.0, speed_drop_pct=10.0, max_drop_pct=30.0,
      fast_speed_diff_kph=0.0, slow_time_s=4.0, cooldown_s=20.0, return_right=True, far_bsd_guard=True,
    )
    ev4_l2 = _make_ev4_shm(tbt_dir="none", tbt_dist_m=0.0, current_lane=2, lane_count=3, left_style="dashed", right_style="dashed", link_class=1)
    cs_slow = _make_cs(v_ego=86.0 / 3.6)  # 14% drop below 100 km/h cruise
    t = 100.0
    # Warmup dashed sustain + accumulate 4.0s slow timer (dt=0.2s * 22 = 4.4s)
    dec = None
    for _ in range(22):
      t += 0.2
      dec = atc.update(
        cs_slow, True, now=t, ev4_shm=ev4_l2, nda_shm={}, cits_shm={},
        radar_state=_lead(True, True, 42.0, 85.0), v_cruise_kph=100.0, cruise_enabled=True,
        atc_mode=ATC_MODE_OFF, overtake_cfg=ot_cfg, publish_shm=False,
      )
    self.assertIsNotNone(dec)
    self.assertTrue(dec.active)
    self.assertEqual(dec.action, "overtake_left")
    self.assertEqual(dec.side, "left")
    self.assertTrue(dec.gates_clear)
    self.assertEqual(dec.blinker_req, "left")
    self.assertIn("자동 추월", dec.hud_badge)

    # 2. Complete overtake -> right-lane auto-return after receding vehicle + clear confirmation
    atc.notify_lane_change_completed("overtake_left", t)
    ev4_l1_rec = _make_ev4_shm(tbt_dir="none", tbt_dist_m=0.0, current_lane=1, lane_count=3, left_style="solid", right_style="dashed", link_class=1)
    ev4_l1_rec["rear_radar"]["right"] = {"dist_m": 0.0, "far_approach": False, "receding": True, "oem_bsd": False}
    cs_pass = _make_cs(v_ego=100.0 / 3.6)
    # First 4.6s (< 5.0s receding hold) must NOT trigger return yet
    for _ in range(23):
      t += 0.2
      d_hold = atc.update(
        cs_pass, True, now=t, ev4_shm=ev4_l1_rec, nda_shm={}, cits_shm={},
        radar_state=_lead(False), v_cruise_kph=100.0, cruise_enabled=True,
        atc_mode=ATC_MODE_OFF, overtake_cfg=ot_cfg, publish_shm=False,
      )
      self.assertFalse(d_hold.active)
    # After 5.0s hold + 2.5s clear confirmation -> triggers overtake_return_right!
    ev4_l1_clear = _make_ev4_shm(tbt_dir="none", tbt_dist_m=0.0, current_lane=1, lane_count=3, left_style="solid", right_style="dashed", link_class=1)
    d_ret = None
    for _ in range(18):
      t += 0.2
      d_ret = atc.update(
        cs_pass, True, now=t, ev4_shm=ev4_l1_clear, nda_shm={}, cits_shm={},
        radar_state=_lead(False), v_cruise_kph=100.0, cruise_enabled=True,
        atc_mode=ATC_MODE_OFF, overtake_cfg=ot_cfg, publish_shm=False,
      )
    self.assertIsNotNone(d_ret)
    self.assertTrue(d_ret.active)
    self.assertEqual(d_ret.action, "overtake_return_right")
    self.assertEqual(d_ret.side, "right")
    self.assertEqual(d_ret.blinker_req, "right")
    self.assertIn("우측 복귀", d_ret.hud_badge)

    # Complete return -> cooldown suppresses immediate re-overtake
    atc.notify_lane_change_completed("overtake_return_right", t)
    for _ in range(25):
      t += 0.2
      d_cd = atc.update(
        cs_slow, True, now=t, ev4_shm=ev4_l2, nda_shm={}, cits_shm={},
        radar_state=_lead(True, True, 40.0, 84.0), v_cruise_kph=100.0, cruise_enabled=True,
        atc_mode=ATC_MODE_OFF, overtake_cfg=ot_cfg, publish_shm=False,
      )
      self.assertFalse(d_cd.active)

    # 3. Congestion guard (drop >= max_drop_pct=30%) suppresses overtake
    atc_cong = Ev4AtcController()
    cs_jam = _make_cs(v_ego=65.0 / 3.6)  # 35% drop >= 30%
    t2 = 300.0
    for _ in range(30):
      t2 += 0.2
      d_j = atc_cong.update(
        cs_jam, True, now=t2, ev4_shm=ev4_l2, nda_shm={}, cits_shm={},
        radar_state=_lead(True, True, 30.0, 64.0), v_cruise_kph=100.0, cruise_enabled=True,
        atc_mode=ATC_MODE_OFF, overtake_cfg=ot_cfg, publish_shm=False,
      )
      self.assertFalse(d_j.active)

    # 4. Preemptive Fast Highway Overtake (25..100m radar lead >= 20 km/h slower -> triggers in 1.5s BEFORE slowing down!)
    atc_fast = Ev4AtcController()
    ot_fast = AutoOvertakeConfig(
      enabled=True, min_speed_kph=60.0, speed_drop_pct=10.0, max_drop_pct=30.0,
      fast_speed_diff_kph=20.0, slow_time_s=15.0, cooldown_s=30.0, return_right=True, far_bsd_guard=True,
    )
    cs_full = _make_cs(v_ego=99.0 / 3.6)  # Still at full cruise speed (only 1% drop!)
    # Non-highway (link_class=5) MUST NOT preemptively overtake
    ev4_city = _make_ev4_shm(tbt_dir="none", tbt_dist_m=0.0, current_lane=2, lane_count=3, left_style="dashed", link_class=5)
    t3 = 400.0
    for _ in range(12):
      t3 += 0.2
      d_nf = atc_fast.update(
        cs_full, True, now=t3, ev4_shm=ev4_city, nda_shm={}, cits_shm={},
        radar_state=_lead(True, True, 60.0, 74.0), v_cruise_kph=100.0, cruise_enabled=True,
        atc_mode=ATC_MODE_OFF, overtake_cfg=ot_fast, publish_shm=False,
      )
      self.assertFalse(d_nf.active)
    # Controlled-access highway (link_class=1): triggers after 1.5s confirm!
    d_pf = None
    for _ in range(9):
      t3 += 0.2
      d_pf = atc_fast.update(
        cs_full, True, now=t3, ev4_shm=ev4_l2, nda_shm={}, cits_shm={},
        radar_state=_lead(True, True, 60.0, 74.0), v_cruise_kph=100.0, cruise_enabled=True,
        atc_mode=ATC_MODE_OFF, overtake_cfg=ot_fast, publish_shm=False,
      )
    self.assertIsNotNone(d_pf)
    self.assertTrue(d_pf.active)
    self.assertEqual(d_pf.action, "overtake_left")
    self.assertIn("선제 추월", d_pf.hud_badge)

  def test_auto_overtake_safety_guards_driver_cancel_and_hud(self):
    from openpilot.selfdrive.controls.neokii.atc_controller import (
      ATC_MODE_HIGHWAY,
      ATC_MODE_OFF,
      AutoOvertakeConfig,
    )
    from openpilot.selfdrive.controls.neokii.turzx_hud import HudTelemetryState, TurzxHudRenderer

    lead_fast = {"leadOne": {"present": True, "radar": True, "dRel": 55.0, "vLead": 72.0 / 3.6, "vLeadK": 72.0 / 3.6}}
    ot_cfg = AutoOvertakeConfig(
      enabled=True, min_speed_kph=60.0, speed_drop_pct=10.0, max_drop_pct=30.0,
      fast_speed_diff_kph=20.0, slow_time_s=4.0, cooldown_s=20.0, return_right=True, far_bsd_guard=True,
    )
    cs_ok = _make_cs(v_ego=98.0 / 3.6)

    def _run_10(ev4_d, *, curv=0.0, cits=None, cruise_on=True, atc_mode=ATC_MODE_OFF):
      a = Ev4AtcController()
      t = 500.0
      out = None
      for _ in range(10):
        t += 0.2
        out = a.update(
          cs_ok, True, now=t, ev4_shm=ev4_d, nda_shm={}, cits_shm=(cits or {}),
          radar_state=lead_fast, v_cruise_kph=100.0, cruise_enabled=cruise_on, curvature=curv,
          atc_mode=atc_mode, overtake_cfg=ot_cfg, publish_shm=False,
        )
      return out

    # 1. Lane 1 (leftmost) -> NEVER overtakes left
    ev4_l1 = _make_ev4_shm(tbt_dir="none", tbt_dist_m=0.0, current_lane=1, lane_count=3, left_style="dashed", link_class=1)
    self.assertFalse(_run_10(ev4_l1).active)

    # 2. Far-rear fast approaching car in left lane (25~88m) -> blocked!
    ev4_far = _make_ev4_shm(tbt_dir="none", tbt_dist_m=0.0, current_lane=2, lane_count=3, left_style="dashed", link_class=1)
    ev4_far["rear_radar"]["left"] = {"dist_m": 25.0, "far_approach": True, "receding": False, "oem_bsd": False}
    d_far = _run_10(ev4_far)
    self.assertFalse(d_far.gates_clear)
    self.assertIn("후방접근", d_far.blocked_reason)

    # 3. Close rear car (14m) in left lane -> blocked!
    ev4_near = _make_ev4_shm(tbt_dir="none", tbt_dist_m=0.0, current_lane=2, lane_count=3, left_style="dashed", link_class=1)
    ev4_near["rear_radar"]["left"] = {"dist_m": 14.0, "far_approach": False, "receding": False, "oem_bsd": False}
    d_near = _run_10(ev4_near)
    self.assertFalse(d_near.gates_clear)
    self.assertIn("근접", d_near.blocked_reason)

    # 4. Left solid line -> blocked!
    ev4_sol = _make_ev4_shm(tbt_dir="none", tbt_dist_m=0.0, current_lane=2, lane_count=3, left_style="solid_white", link_class=1)
    d_sol = _run_10(ev4_sol)
    self.assertFalse(d_sol.gates_clear)
    self.assertIn("실선", d_sol.blocked_reason)

    # 5. Sharp curve, tunnel, school zone, 4-wheel slip, C-ITS red light, MADS (cruise OFF), near TBT -> ALL blocked!
    ev4_base = _make_ev4_shm(tbt_dir="none", tbt_dist_m=0.0, current_lane=2, lane_count=3, left_style="dashed", link_class=1)
    self.assertFalse(_run_10(ev4_base, curv=0.004).active)
    self.assertFalse(_run_10(ev4_base, cruise_on=False).active)
    self.assertFalse(_run_10(ev4_base, cits={"active": True}).active)

    ev4_tun = _make_ev4_shm(tbt_dir="none", tbt_dist_m=0.0, current_lane=2, lane_count=3, left_style="dashed", link_class=1, tunnel_active=True)
    self.assertFalse(_run_10(ev4_tun).active)

    ev4_slip = _make_ev4_shm(tbt_dir="none", tbt_dist_m=0.0, current_lane=2, lane_count=3, left_style="dashed", link_class=1)
    ev4_slip["chassis"] = {"slip_active": True}
    self.assertFalse(_run_10(ev4_slip).active)

    ev4_tbt_near = _make_ev4_shm(tbt_dir="fork_right", tbt_dist_m=800.0, current_lane=2, lane_count=3, left_style="dashed", right_style="dashed", link_class=1)
    d_tbt = _run_10(ev4_tbt_near, atc_mode=ATC_MODE_HIGHWAY)
    self.assertNotEqual(d_tbt.action, "overtake_left")

    # 6. Driver cancel immediately cancels active overtake & clears pending right return
    atc_c = Ev4AtcController()
    t = 600.0
    for _ in range(10):
      t += 0.2
      atc_c.update(
        cs_ok, True, now=t, ev4_shm=ev4_base, nda_shm={}, cits_shm={},
        radar_state=lead_fast, v_cruise_kph=100.0, cruise_enabled=True,
        atc_mode=ATC_MODE_OFF, overtake_cfg=ot_cfg, publish_shm=False,
      )
    atc_c.notify_driver_cancel(t)
    d_after_cancel = atc_c.update(
      cs_ok, True, now=t + 0.2, ev4_shm=ev4_base, nda_shm={}, cits_shm={},
      radar_state=lead_fast, v_cruise_kph=100.0, cruise_enabled=True,
      atc_mode=ATC_MODE_OFF, overtake_cfg=ot_cfg, publish_shm=False,
    )
    self.assertFalse(d_after_cancel.active)

    # 7. TURZX HUD renders overtake_left and overtake_return_right cleanly in Dark & Light themes!
    renderer = TurzxHudRenderer()
    for action, side, badge, theme in (
      ("overtake_left", "left", "선제 추월 좌측", "dark"),
      ("overtake_return_right", "right", "추월 후 우측 복귀", "light"),
    ):
      st = HudTelemetryState("KIA EV4")
      st.onroad = True
      st.enabled = True
      st.lat_active = True
      st.long_active = True
      st.v_kph = 96.0
      st.set_kph = 100.0
      st.gear = "D"
      st.lane_current = 2 if side == "left" else 1
      st.lane_count = 3
      st.lead_present = (side == "left")
      st.lead_radar = True
      st.lead_d_rel = 52.0
      st.lead_v_kph = 74.0
      st.apply_ev4_atc_status({
        "active": True, "mode": 2, "phase": "lane_change",
        "action": action, "blinker_req": side, "hud_badge": badge,
      })
      im = renderer.render(st, {"page": 1, "theme": theme})
      self.assertEqual(im.size, (1920, 462))

  def test_atc_full_urban_turn_continuity_through_intersection_and_unwind_done(self):
    atc = Ev4AtcController()
    t = 700.0

    def _ev4_turn(dist_m: float, raw_dist_m: float, in_inter: bool, direction: str = "left"):
      d = _make_ev4_shm(
        tbt_active=True,
        tbt_dir=direction,
        tbt_dist_m=dist_m,
        tbt_label="좌회전(경로)" if direction == "left" else "우회전(경로)",
        link_class=4,
        current_lane=1,
        lane_count=3,
        left_style="dashed",
        right_style="dashed",
      )
      d["tbt"]["mode"] = "adasis"
      d["tbt"]["turn_source"] = 2
      d["tbt"]["raw_dist_m"] = raw_dist_m
      d["tbt"]["in_intersection"] = in_inter
      return d

    # 1. At dist_m=4.0m (previously dropped below 8.0m) -> turn + blinker remain active!
    d4 = atc.update(
      _make_cs(v_ego=20.0 / 3.6, steering_angle_deg=15.0), True,
      now=t, ev4_shm=_ev4_turn(4.0, 4.0, False, "left"), nda_shm={}, cits_shm={},
      atc_mode=ATC_MODE_FULL, publish_shm=False,
    )
    self.assertTrue(d4.active)
    self.assertEqual(d4.action, "turn_left")
    self.assertEqual(d4.desire_type, "turn")
    self.assertTrue(d4.should_execute)
    self.assertTrue(d4.gates_clear)
    self.assertEqual(d4.blinker_req, "left")

    # 2. Inside intersection (dist_m=0.0, raw_dist_m=-8.0, in_intersection=True) -> stays active & steering peaks 95 deg
    t += 0.2
    d0 = atc.update(
      _make_cs(v_ego=18.0 / 3.6, steering_angle_deg=95.0), True,
      now=t, ev4_shm=_ev4_turn(0.0, -8.0, True, "left"), nda_shm={}, cits_shm={},
      atc_mode=ATC_MODE_FULL, publish_shm=False,
    )
    self.assertTrue(d0.active)
    self.assertEqual(d0.action, "turn_left")
    self.assertEqual(d0.desire_type, "turn")
    self.assertTrue(d0.gates_clear)
    self.assertEqual(d0.blinker_req, "left")

    # 3. Straightening out after peak >= 60 deg (unwinds to 30 deg < 45 deg) -> marks done & releases blinker
    t += 0.2
    d_done = atc.update(
      _make_cs(v_ego=22.0 / 3.6, steering_angle_deg=30.0), True,
      now=t, ev4_shm=_ev4_turn(0.0, -12.0, True, "left"), nda_shm={}, cits_shm={},
      atc_mode=ATC_MODE_FULL, publish_shm=False,
    )
    self.assertFalse(d_done.active)
    self.assertEqual(d_done.blinker_req, "none")
    self.assertIn("회전완료", d_done.hud_badge)

    # 4. Stays done for the same maneuver until a new maneuver/reset occurs
    t += 0.2
    d_stay_done = atc.update(
      _make_cs(v_ego=24.0 / 3.6, steering_angle_deg=5.0), True,
      now=t, ev4_shm=_ev4_turn(0.0, -14.0, True, "left"), nda_shm={}, cits_shm={},
      atc_mode=ATC_MODE_FULL, publish_shm=False,
    )
    self.assertFalse(d_stay_done.active)
    self.assertEqual(d_stay_done.blinker_req, "none")

  def test_atc_turn_red_light_rearm_blinker_and_in_intersection_protection(self):
    atc = Ev4AtcController()
    t = 800.0
    ev_in_inter = _make_ev4_shm(
      tbt_active=True, tbt_dir="left", tbt_dist_m=0.0, tbt_label="좌회전(경로)",
      link_class=4, current_lane=1, lane_count=3, left_style="dashed", right_style="dashed",
    )
    ev_in_inter["tbt"]["mode"] = "adasis"
    ev_in_inter["tbt"]["turn_source"] = 2
    ev_in_inter["tbt"]["raw_dist_m"] = -5.0
    ev_in_inter["tbt"]["in_intersection"] = True

    # Stopped at red light >= 2.0s: initial blinker req_id recorded
    d_stop0 = atc.update(
      _make_cs(v_ego=0.0), True,
      now=t, ev4_shm=ev_in_inter, nda_shm={}, cits_shm={},
      atc_mode=ATC_MODE_FULL, publish_shm=False,
    )
    init_req_id = d_stop0.blinker_req_id
    self.assertGreater(init_req_id, 0)
    self.assertEqual(d_stop0.blinker_req, "left")
    for _ in range(12):  # 12 * 0.2s = 2.4s stopped
      t += 0.2
      d_stop = atc.update(
        _make_cs(v_ego=0.0), True,
        now=t, ev4_shm=ev_in_inter, nda_shm={}, cits_shm={},
        atc_mode=ATC_MODE_FULL, publish_shm=False,
      )
      self.assertEqual(d_stop.blinker_req_id, init_req_id)

    # Launch on green light (v_ego >= 0.5 m/s) -> issues a fresh req_id once so 12s kick resumes
    t += 0.2
    d_go1 = atc.update(
      _make_cs(v_ego=2.0), True,
      now=t, ev4_shm=ev_in_inter, nda_shm={}, cits_shm={},
      atc_mode=ATC_MODE_FULL, publish_shm=False,
    )
    self.assertEqual(d_go1.blinker_req, "left")
    self.assertNotEqual(d_go1.blinker_req_id, init_req_id)
    go_req_id = d_go1.blinker_req_id
    t += 0.2
    d_go2 = atc.update(
      _make_cs(v_ego=3.0), True,
      now=t, ev4_shm=ev_in_inter, nda_shm={}, cits_shm={},
      atc_mode=ATC_MODE_FULL, publish_shm=False,
    )
    self.assertEqual(d_go2.blinker_req_id, go_req_id)

    # Stop-and-go creep inside intersection queue must NOT flip-flop req_id or re-arm infinitely
    for _ in range(12):
      t += 0.2
      d_creep_stop = atc.update(
        _make_cs(v_ego=0.0), True,
        now=t, ev4_shm=ev_in_inter, nda_shm={}, cits_shm={},
        atc_mode=ATC_MODE_FULL, publish_shm=False,
      )
      self.assertEqual(d_creep_stop.blinker_req_id, go_req_id)
    t += 0.2
    d_creep_go = atc.update(
      _make_cs(v_ego=2.0), True,
      now=t, ev4_shm=ev_in_inter, nda_shm={}, cits_shm={},
      atc_mode=ATC_MODE_FULL, publish_shm=False,
    )
    self.assertEqual(d_creep_go.blinker_req_id, go_req_id)

    # In-intersection (dist_m=0.0, in_intersection=True) keeps left-turn protection active
    ok, reason, hard = atc.check_manual_side_shield(
      side="left", bsd_active=False, bsd_hold_active=False, geom_available=True,
      curvature=0.0, now=t, ev4_shm=ev_in_inter, nda_shm={}, cits_shm={}, manual_priority=True,
    )
    self.assertFalse(ok)
    self.assertTrue(hard)
    self.assertIn("좌회전", reason)

    dh = DesireHelper(enable_atc=False)
    self.assertTrue(dh._is_intersection_turn_context(
      LaneChangeDirection.left, 8.5, True, 0.0, ev_in_inter, d_go2,
    ))
    self.assertTrue(dh._is_intersection_turn_context(
      LaneChangeDirection.left, 8.5, True, 0.0, ev_in_inter, None,
    ))
    self.assertTrue(dh._is_intersection_turn_context(
      LaneChangeDirection.left, 8.5, True, 0.0, {}, d_go2,
    ))

  def test_consecutive_same_dir_urban_turn_after_zero_dist(self):
    # Turn 1 completes at dist_m=0.0 (in_intersection=True), immediately followed by Turn 2
    # in the same direction ("left") at dist_m=250.0 with no intermediate tbt_active=False tick.
    atc = Ev4AtcController()
    t = 700.0
    ev_in_inter = _make_ev4_shm(tbt_dir="left", tbt_dist_m=0.0, current_lane=1, lane_count=2, link_class=5)
    ev_in_inter["tbt"]["in_intersection"] = True
    ev_in_inter["tbt"]["turn_source"] = 2

    # Enter Turn 1 in-intersection and complete via peak steering -> straightened
    t += 0.2
    d1 = atc.update(_make_cs(v_ego=4.0, steering_angle_deg=110.0), True, now=t, ev4_shm=ev_in_inter, nda_shm={}, cits_shm={},
                    atc_mode=ATC_MODE_FULL, publish_shm=False)
    self.assertTrue(d1.active)
    self.assertEqual(d1.action, "turn_left")
    t += 0.2
    d_done = atc.update(_make_cs(v_ego=5.0, steering_angle_deg=5.0), True, now=t, ev4_shm=ev_in_inter, nda_shm={}, cits_shm={},
                        atc_mode=ATC_MODE_FULL, publish_shm=False)
    self.assertFalse(d_done.active)
    self.assertIn("회전완료", d_done.hud_badge)
    ep1 = atc._tbt_epoch

    # Immediately transition to Turn 2 (same direction "left", dist_m=250.0) without tbt_active=False gap
    t += 0.2
    ev_turn2_far = _make_ev4_shm(tbt_dir="left", tbt_dist_m=250.0, current_lane=1, lane_count=2, link_class=5)
    atc.update(_make_cs(v_ego=8.0, steering_angle_deg=0.0), True, now=t, ev4_shm=ev_turn2_far, nda_shm={}, cits_shm={},
               atc_mode=ATC_MODE_FULL, publish_shm=False)
    self.assertGreater(atc._tbt_epoch, ep1)
    self.assertIsNone(atc._atc_turn_done_key)

    # Approach Turn 2 at dist_m=35.0 -> MUST activate Turn 2 cleanly (not stuck on Turn 1 done key)
    t += 0.2
    ev_turn2_near = _make_ev4_shm(tbt_dir="left", tbt_dist_m=35.0, current_lane=1, lane_count=2, link_class=5)
    d2 = atc.update(_make_cs(v_ego=6.0, steering_angle_deg=0.0), True, now=t, ev4_shm=ev_turn2_near, nda_shm={}, cits_shm={},
                    atc_mode=ATC_MODE_FULL, publish_shm=False)
    self.assertTrue(d2.active)
    self.assertEqual(d2.action, "turn_left")
    self.assertEqual(d2.blinker_req, "left")


if __name__ == "__main__":
  unittest.main()
