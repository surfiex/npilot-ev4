"""Comprehensive unit tests for EV4 kovapilot-ported Phase 1-6 upgrades & diag logger."""
from __future__ import annotations

import json
import os
import tempfile
import time
import types
import unittest
from unittest.mock import patch

import numpy as np

import openpilot.selfdrive.controls.neokii.ev4_feature_diag as _diag_mod
from openpilot.selfdrive.controls.neokii.ev4_feature_diag import log_feature_event
from openpilot.selfdrive.controls.neokii.analyze_ev4_diag import format_report_ko, summarize_diag_logs
from openpilot.selfdrive.controls.neokii.quiet_sub import make_quiet_submaster
from openpilot.selfdrive.controls.neokii.ev4_section_avg import Ev4FusedSectionAverage
from openpilot.selfdrive.controls.neokii.ev4_long_enhancements import (
  FollowBoost,
  FreeRoadRaise,
  LaunchEnhancer,
  SpeedRamp,
  curve_over_steer_limit,
)
from openpilot.selfdrive.controls.neokii.front_green_detect import (
  BLINKER_HELD,
  GO,
  BlinkerGate,
  GreenStart,
)
from openpilot.selfdrive.controls.neokii.front_green import FrontGreenController
from openpilot.selfdrive.controls.neokii.ev4_safety_guards import (
  AngleCommandFilter,
  DriverConditionPolicy,
  PandaFastCutTracker,
  SoftFaultWindow,
  SteerStopWarning,
  is_angle_held_at_limit,
)
from openpilot.selfdrive.controls.neokii.cross_traffic import CrossTrafficEstimator
from openpilot.selfdrive.controls.neokii.lane_planner import turn_back_end
from openpilot.selfdrive.controls.ntune import (
  GroupType,
  NTUNE_SCHEMA,
  apply_pending_reboot_params,
  cancel_pending_reboot_param,
  put_verified,
  queue_pending_reboot_param,
  read_pending_reboot_params,
)


def _pack_363(pos_offset: int = 120, range_avg: int = 0, map_lanes: int = 4) -> bytes:
  val = (pos_offset & 0x1FFF) | ((range_avg & 0x1FF) << 21) | ((map_lanes & 0xF) << 50)
  return b"\x00" * 8 + val.to_bytes(8, "little")


def _pack_364(link_class: int = 1, speed_limit: int = 100) -> bytes:
  b = bytearray(16)
  b[8] = link_class & 0x7
  b[9] = speed_limit & 0xFF
  return bytes(b)


class _FakeParams:
  def __init__(self, fail_keys: set[str] | None = None, types_map: dict[str, str] | None = None) -> None:
    self._store: dict[str, object] = {}
    self._fail_keys = fail_keys or set()
    self._types_map = types_map or {}

  def get_type(self, k: str) -> str:
    return self._types_map.get(k, "STRING")

  def put(self, k: str, v, block: bool = False) -> None:
    if k in self._fail_keys:
      return
    raw_t = self.get_type(k)
    t = getattr(raw_t, "name", str(raw_t)).upper()
    if t == "INT":
      if isinstance(v, bool) or not isinstance(v, int):
        raise TypeError(f"INT param {k} requires int, got {type(v)}")
      self._store[k] = int(v)
    elif t == "STRING":
      self._store[k] = None if v == "" else str(v)
    else:
      self._store[k] = str(v)

  def get(self, k: str):
    return self._store.get(k)

  def put_bool(self, k: str, v: bool, block: bool = False) -> None:
    if k in self._fail_keys:
      return
    self._store[k] = "1" if v else "0"

  def get_bool(self, k: str) -> bool:
    return self._store.get(k) == "1"


class TestEv4KovapilotUpgrades(unittest.TestCase):
  def setUp(self) -> None:
    self._diag_tmp = tempfile.TemporaryDirectory()
    self._diag_env = patch.dict(os.environ, {"EV4_FEATURE_DIAG_DIR": self._diag_tmp.name})
    self._diag_env.start()
    _diag_mod._last_emit.clear()
    _diag_mod._ensured_dir = None

  def tearDown(self) -> None:
    _diag_mod._last_emit.clear()
    _diag_mod._ensured_dir = None
    self._diag_env.stop()
    self._diag_tmp.cleanup()

  def test_put_verified_int_and_empty_string_and_screen_mode_sync(self) -> None:
    from enum import IntEnum
    from openpilot.selfdrive.controls.ntune import ntune_read_group, ntune_write_group
    class _FakeType(IntEnum):
      BOOL = 1
      INT = 2
      STRING = 0
    class _IntEnumParams(_FakeParams):
      def get_type(self, k: str):
        return _FakeType[self._types_map.get(k, "STRING")]
    fp = _IntEnumParams(types_map={"InitialCruiseSpeedKph": "INT", "SelectedCar_v2": "STRING"})
    # Verify auto-detection when spec_type=None and IntEnum.__str__ returns "2" (Python 3.12+)
    self.assertTrue(put_verified(fp, "InitialCruiseSpeedKph", 80))
    self.assertEqual(fp.get("InitialCruiseSpeedKph"), 80)
    self.assertTrue(put_verified(fp, "SelectedCar_v2", "", spec_type="string"))
    self.assertIsNone(fp.get("SelectedCar_v2"))
    with tempfile.TemporaryDirectory() as tmp:
      qpath = os.path.join(tmp, "pending.json")
      queue_pending_reboot_param("SelectedCar_v2", "", spec_type="string", path=qpath)
      res = apply_pending_reboot_params(fp, path=qpath)
      self.assertEqual(res, {"SelectedCar_v2": True})
      self.assertFalse(os.path.exists(qpath))
      # Bidirectional screenMode <-> screenOffOnroad sync
      ntune_write_group(GroupType.COMMON, {"screenMode": 2.0}, conf_path=tmp)
      self.assertEqual(ntune_read_group(GroupType.COMMON, conf_path=tmp)["screenOffOnroad"], 1.0)
      ntune_write_group(GroupType.COMMON, {"screenOffOnroad": 0.0}, conf_path=tmp)
      self.assertEqual(ntune_read_group(GroupType.COMMON, conf_path=tmp)["screenMode"], 0.0)
      ntune_write_group(GroupType.COMMON, {"screenOffOnroad": 1.0}, conf_path=tmp)
      self.assertEqual(ntune_read_group(GroupType.COMMON, conf_path=tmp)["screenMode"], 2.0)

  def test_cross_traffic_60fps_and_launch_enabled_gate(self) -> None:
    ct = CrossTrafficEstimator()
    late_hits = []
    # 60 FPS (dt = 16.7ms < MIN_DT_S=20ms) sustains confirmed hits on EVERY frame (no 30 Hz flicker!)
    for i in range(16):
      hits = ct.update(now_s=1.0 + i * (1.0 / 60.0), v_ego=0.0, yaw_rate_rad_s=0.0, steer_angle_deg=0.0,
                       tracks=[{"id": 9, "d_rel": 12.0, "y_rel": 3.0 - i * 0.1}])
      if i >= 10:
        late_hits.append(len(hits))
    self.assertEqual(late_hits, [1] * len(late_hits))
    # LaunchEnhancer updates _model_go_ok & release_confirmed even when enabled=False
    le = LaunchEnhancer()
    le.update(dt=0.3, stopped=False, v_ego=10.0, lead_present=False, lead_radar=False,
              lead_d_rel=999.0, lead_v_lead=0.0, model_end_v_ms=10.0, base_lead_launch=False,
              front_green_go=False, a_e2e=0.5, enabled=True)
    self.assertTrue(le._model_go_ok)
    # Sitting at red light with enabled=False and model_end_v_ms=0.0 must clear _model_go_ok!
    for _ in range(5):
      info = le.update(dt=0.3, stopped=True, v_ego=0.0, lead_present=True, lead_radar=True,
                       lead_d_rel=22.0, lead_v_lead=0.5, model_end_v_ms=0.0, base_lead_launch=False,
                       front_green_go=False, a_e2e=0.2, enabled=False)
    self.assertFalse(le._model_go_ok)
    self.assertFalse(info["allow_lead_launch"])
    self.assertFalse(info["rolling_30m_go"])
    self.assertTrue(info["release_confirmed"])

    # SoftFaultWindow trips at 20 Hz (dt_s=0.05s) in 0.5s
    sfw_slow = SoftFaultWindow(hold_s=0.5, window_s=1.0)
    tripped = False
    for k in range(12):
      tripped = sfw_slow.update(now_s=1.0 + k * 0.05, dt_s=0.05, soft_names=["selfdrivedLagging"], has_critical=False)
    self.assertTrue(tripped)

    # Ev4FusedSectionAverage: car_avg_raw=0 + car_rem=1500 must NOT create premature/ghost zone
    sa = Ev4FusedSectionAverage()
    st_pre = sa.update(now_ns=10_000_000_000, odo_m=100.0, set_speed_kph=100.0,
                       car_avg_raw=0, car_limit_kph=100, car_rem_m=1500.0, app_present=False)
    self.assertFalse(st_pre["active"])

  def test_clock_view_uses_raylib_nb_and_measure_text_cached(self) -> None:
    src_path = os.path.join(os.path.dirname(__file__), "../../ui/mici/onroad/clock_view.py")
    with open(src_path, encoding="utf-8") as f:
      src = f.read()
    self.assertIn("import raylib_nb as rl", src)
    self.assertNotIn("import pyray", src)
    self.assertIn("measure_text_cached", src)

  def test_pass1_rollout_ts_legacy_upgrade_and_bridge(self) -> None:
    from openpilot.selfdrive.controls.ntune import ntune_read_group
    # 1) FrontGreenController rollout hold across 0.1 -> 2.1 m/s, release at 2.3 m/s or e2e brake
    with tempfile.TemporaryDirectory() as tmp:
      shm = os.path.join(tmp, "fg.json")
      nb = 100_000_000_000
      with open(shm, "w", encoding="utf-8") as f:
        json.dump({
          "enabled": True, "go": True, "state": GO, "blinker_held": False,
          "frame_timestamp_sof_ns": nb - 40_000_000, "lag_ms": 40.0,
        }, f)
      ctrl = FrontGreenController(shm_path=shm)
      rs = types.SimpleNamespace(leadOne=types.SimpleNamespace(status=False, dRel=999.0),
                                 leadTwo=types.SimpleNamespace(status=False, dRel=999.0))
      mdl = types.SimpleNamespace(big=False, position=types.SimpleNamespace(x=[0.0, 35.0]))
      ctrl.update(enabled=True, dt=0.05, stopped=True, cits_active=False, radar_state=rs, model_v2=mdl,
                  now_mono=10.0, now_wall=time.time(), now_boot_ns=nb)
      self.assertTrue(ctrl.update(enabled=True, dt=0.05, stopped=True, cits_active=False, radar_state=rs, model_v2=mdl,
                                  now_mono=10.6, now_wall=time.time(), now_boot_ns=nb))
      # Car begins rolling (>0.1 m/s) -> front_greend stops decoding -> rollout hold keeps True below 2.2 m/s
      self.assertTrue(ctrl.update(enabled=True, dt=0.05, stopped=False, cits_active=False, radar_state=rs, model_v2=mdl,
                                  v_ego=0.8, a_e2e=0.0, now_mono=10.8, now_wall=time.time(), now_boot_ns=nb))
      self.assertTrue(ctrl.update(enabled=True, dt=0.05, stopped=False, cits_active=False, radar_state=rs, model_v2=mdl,
                                  v_ego=2.1, a_e2e=0.0, now_mono=11.5, now_wall=time.time(), now_boot_ns=nb))
      # Release cleanly at v_ego >= 2.2 m/s
      self.assertFalse(ctrl.update(enabled=True, dt=0.05, stopped=False, cits_active=False, radar_state=rs, model_v2=mdl,
                                   v_ego=2.3, a_e2e=0.0, now_mono=11.6, now_wall=time.time(), now_boot_ns=nb))

    # 2) CrossTrafficEstimator with cached duplicate "ts" does not break confirmation and expires stale slots
    ct = CrossTrafficEstimator()
    hits_seq = []
    for i in range(4):
      t_can = 1.0 + i * 0.05
      # Duplicate cached frame right after each fresh CAN sample
      hits_seq.append(len(ct.update(now_s=t_can, v_ego=0.0, yaw_rate_rad_s=0.0, steer_angle_deg=0.0,
                                    tracks=[{"id": 5, "d_rel": 12.0, "y_rel": 3.0 - i * 0.3, "ts": t_can}])))
      hits_seq.append(len(ct.update(now_s=t_can + 0.02, v_ego=0.0, yaw_rate_rad_s=0.0, steer_angle_deg=0.0,
                                    tracks=[{"id": 5, "d_rel": 12.0, "y_rel": 3.0 - i * 0.3, "ts": t_can}])))
    self.assertEqual(hits_seq[-2:], [1, 1])
    # Stale cached sample (> MAX_DT_S=0.25s) rejected
    self.assertEqual(ct.update(now_s=2.0, v_ego=0.0, yaw_rate_rad_s=0.0, steer_angle_deg=0.0,
                               tracks=[{"id": 5, "d_rel": 12.0, "y_rel": 2.0, "ts": 1.15}]), [])

    # 3) ntune_read_group legacy upgrade: {"screenOffOnroad": 1.0} without screenMode reads screenMode == 2.0
    with tempfile.TemporaryDirectory() as tmp:
      with open(os.path.join(tmp, "common.json"), "w", encoding="utf-8") as f:
        json.dump({"screenOffOnroad": 1.0}, f)
      self.assertEqual(ntune_read_group(GroupType.COMMON, conf_path=tmp)["screenMode"], 2.0)

    # 4) Ev4FusedSectionAverage ignores irrelevant car_rem when car_avg_raw == 0 during tunnel bridge
    sa = Ev4FusedSectionAverage()
    t0 = 10_000_000_000
    sa.update(now_ns=t0, odo_m=0.0, set_speed_kph=110.0,
              app_limit_kph=100, app_rem_m=2000.0, app_report_ns=t0, app_present=True)
    st_bridge = sa.update(now_ns=t0 + 5_000_000_000, odo_m=150.0, set_speed_kph=110.0,
                          car_avg_raw=0, car_limit_kph=100, car_rem_m=5000.0, app_present=False)
    self.assertTrue(st_bridge["active"])

  def test_diag_logger_and_analyzer(self) -> None:
    with tempfile.TemporaryDirectory() as tmp:
      with patch.dict(os.environ, {"EV4_FEATURE_DIAG_DIR": tmp}):
        self.assertTrue(log_feature_event("front_green", "lag_lockout", lag_ms=612.3))
        self.assertTrue(log_feature_event("front_green", "launch_start", end_m=42.0))
        self.assertTrue(log_feature_event("safety_guard", "panda_fast_cut", consecutive=5))
        self.assertTrue(log_feature_event("section_avg", "cannot_meet", limit_kph=100, avg_kph=118))
        self.assertTrue(log_feature_event("desire_turn", "memory_clear", elapsed_ms=0.12, verified_zero=True))
        # Throttling check
        self.assertTrue(log_feature_event("navi", "cross_traffic_detect", throttle_key="ct_1", min_interval_s=5.0))
        self.assertFalse(log_feature_event("navi", "cross_traffic_detect", throttle_key="ct_1", min_interval_s=5.0))
        summary = summarize_diag_logs(diag_dir=tmp, days=3)
        self.assertEqual(summary["total_records"], 6)
        self.assertEqual(summary["metrics"]["front_green"]["lag_lockouts"], 1)
        self.assertEqual(summary["metrics"]["safety_guard"]["panda_fast_cuts"], 1)
        self.assertEqual(summary["metrics"]["section_avg"]["cannot_meet"], 1)
        self.assertTrue(any("front_green" in w for w in summary["warnings"]))
        rep = format_report_ko(summary)
        self.assertIn("EV4 기능 진단 리포트", rep)

  def test_quiet_sub_fallback_and_proxy(self) -> None:
    class _FakeSM:
      def __init__(self, services, **kwargs):
        self.services = list(services)
        self.alive = {s: True for s in services}
        self.updates = 0

      def update(self, timeout=0):
        self.updates += 1

      def __getitem__(self, s):
        return {"svc": s}

    fake_mod = types.SimpleNamespace(SubMaster=_FakeSM)
    sm = make_quiet_submaster(fake_mod, ["carState", "radarState"])
    sm.update(0)
    self.assertTrue(sm.alive["carState"])
    self.assertEqual(sm["carState"]["svc"], "carState")

  def test_ntune_schema_and_pending_reboot_params(self) -> None:
    scc_keys = {i["key"] for i in NTUNE_SCHEMA[GroupType.SCC]}
    common_keys = {i["key"] for i in NTUNE_SCHEMA[GroupType.COMMON]}
    for k in ("frontGreenGo", "cityFreeRoadBoost", "followLeadBoost", "curveSteerDecel", "scurveCameraDecel", "sectionActiveControl", "mobileCameraDecel"):
      self.assertIn(k, scc_keys)
    for k in ("ev4SafetyGuards", "dmAlwaysOnSleep", "screenMode", "autoDarkBrightness", "screenOffOnroad"):
      self.assertIn(k, common_keys)

    p = _FakeParams(fail_keys={"BrokenKey"})
    self.assertTrue(put_verified(p, "SccOnBus2", True, is_bool=True))
    self.assertFalse(put_verified(p, "BrokenKey", "1", is_bool=False))

    with tempfile.TemporaryDirectory() as tmp:
      qpath = os.path.join(tmp, "pending.json")
      queue_pending_reboot_param("SccOnBus2", True, "bool", path=qpath)
      queue_pending_reboot_param("SelectedCar_v2", "KIA_EV4", "string", path=qpath)
      self.assertEqual(len(read_pending_reboot_params(qpath)), 2)
      cancel_pending_reboot_param("SelectedCar_v2", path=qpath)
      self.assertNotIn("SelectedCar_v2", read_pending_reboot_params(qpath))
      res = apply_pending_reboot_params(p, path=qpath)
      self.assertEqual(res, {"SccOnBus2": True})
      self.assertTrue(p.get_bool("SccOnBus2"))
      self.assertEqual(read_pending_reboot_params(qpath), {})

  def test_0x363_uses_0x364_limit_not_avg(self) -> None:
    from openpilot.selfdrive.controls.neokii.ev4_adas_navi import Ev4AdasNaviManager
    mgr = Ev4AdasNaviManager()
    t = 50.0
    mgr.feed_frame(0, 0x364, _pack_364(link_class=1, speed_limit=100), now=t)
    mgr.feed_frame(0, 0x363, _pack_363(pos_offset=200, range_avg=118, map_lanes=4), now=t)
    ad = mgr.to_dict(t)["adasis"]
    self.assertEqual(ad["pos_range_avg_speed_kph"], 118)
    self.assertEqual(ad["section_speed_kph"], 100)  # MUST be 0x364 limit (100), NOT avg (118)!
    self.assertAlmostEqual(ad["car_section_avg_kph"], round(118 / 1.03, 1), places=1)

  def test_fused_section_average_tunnel_and_cannot_meet(self) -> None:
    sa = Ev4FusedSectionAverage()
    t0 = 100_000_000_000
    # Mark out before enter
    sa.update(now_ns=t0, odo_m=0.0, car_avg_raw=0, app_present=True)
    # Enter 100 km/h zone, 2000 m remaining
    st = sa.update(now_ns=t0 + 1_000_000_000, odo_m=20.0, set_speed_kph=110.0,
                   app_limit_kph=100, app_rem_m=2000.0, app_report_ns=t0 + 1_000_000_000, app_present=True)
    self.assertTrue(st["active"])
    self.assertEqual(st["limit_kph"], 100)
    # Tunnel dropout for 30s -> should bridge cleanly
    st_gap = sa.update(now_ns=t0 + 31_000_000_000, odo_m=800.0, set_speed_kph=110.0, app_present=False)
    self.assertTrue(st_gap["active"])
    self.assertTrue(st_gap["tunnel_gap"])
    # High average (car reports 135 raw -> ~131 actual) near end -> cannotMeet
    st_fast = sa.update(now_ns=t0 + 50_000_000_000, odo_m=1700.0, set_speed_kph=110.0,
                        car_avg_raw=135, car_limit_kph=100,
                        app_limit_kph=100, app_rem_m=300.0, app_report_ns=t0 + 50_000_000_000, app_present=True)
    self.assertTrue(st_fast["cannot_meet"])
    self.assertEqual(st_fast["average_source"], "car")

  def test_turn_back_end_truncation(self) -> None:
    # Straight -> sharp right turn > 90 deg where x turns backwards at k=3
    px = np.array([0.0, 4.0, 6.0, 6.3, 5.9, 5.2])
    py = np.array([0.0, 0.2, 1.0, 3.0, 5.0, 7.0])
    self.assertEqual(turn_back_end(px, py), 3)
    px_ok = np.array([0.0, 5.0, 10.0, 15.0, 20.0])
    py_ok = np.array([0.0, 0.1, 0.3, 0.6, 1.0])
    self.assertIsNone(turn_back_end(px_ok, py_ok))

  def test_front_green_detector_and_controller_gates(self) -> None:
    gs = GreenStart()
    gate = BlinkerGate(pre=1.0)
    red_row = np.array([[0, 0, 100.0, 80.0, 9.0, 4.0, 4.0, 0.0, 200.0, 220.0, 200.0, 220.0, 40.0, 0.8]])
    grn_row = np.array([[0, 2, 112.0, 80.0, 9.0, 4.0, 4.0, 80.0, 200.0, 220.0, 200.0, 220.0, 40.0, 0.8]])
    t = 0.0
    for _ in range(25):
      gs.step(t, True, red_row)
      gate.record(t, False, False)
      t += 0.05
    self.assertGreaterEqual(gs.established(), 1)
    st = 0
    for _ in range(8):
      st = gs.step(t, True, grn_row)
      gate.record(t, False, False)
      t += 0.05
    self.assertEqual(st, GO)
    self.assertTrue(gate.step(t, st, gs.events[-1]))
    # Blinker held blocks GO (use fresh BlinkerGate so record timestamps are in order)
    gate_blk = BlinkerGate(pre=1.0)
    gate_blk.record(gs.events[-1][0] - 0.5, True, False)
    gate_blk.record(t, False, False)
    self.assertFalse(gate_blk.step(t, st, gs.events[-1]))

    # Controller gate tests (C-ITS yield, lead veto, model path >25m 0.5s, lag lockout)
    with tempfile.TemporaryDirectory() as tmp:
      shm = os.path.join(tmp, "fg.json")
      now_boot = 100_000_000_000
      with open(shm, "w", encoding="utf-8") as f:
        json.dump({
          "enabled": True, "go": True, "state": GO, "blinker_held": False,
          "frame_timestamp_sof_ns": now_boot - 50_000_000, "lag_ms": 50.0,
        }, f)
      ctrl = FrontGreenController(shm_path=shm)
      rs_clear = types.SimpleNamespace(leadOne=types.SimpleNamespace(status=False, dRel=999.0),
                                       leadTwo=types.SimpleNamespace(status=False, dRel=999.0))
      mdl_go = types.SimpleNamespace(big=False, position=types.SimpleNamespace(x=[0.0, 35.0]))
      self.assertFalse(ctrl.update(enabled=True, dt=0.05, stopped=True, cits_active=False, radar_state=rs_clear,
                                   model_v2=mdl_go, now_mono=10.0, now_wall=time.time(), now_boot_ns=now_boot))
      # After 0.55s sustained path >25m -> GO
      self.assertTrue(ctrl.update(enabled=True, dt=0.05, stopped=True, cits_active=False, radar_state=rs_clear,
                                  model_v2=mdl_go, now_mono=10.6, now_wall=time.time(), now_boot_ns=now_boot))
      # C-ITS active MUST yield
      self.assertFalse(ctrl.update(enabled=True, dt=0.05, stopped=True, cits_active=True, radar_state=rs_clear,
                                   model_v2=mdl_go, now_mono=10.7, now_wall=time.time(), now_boot_ns=now_boot))
      # Lead within 25m MUST veto
      rs_lead = types.SimpleNamespace(leadOne=types.SimpleNamespace(status=True, dRel=12.0),
                                      leadTwo=types.SimpleNamespace(status=False, dRel=999.0))
      self.assertFalse(ctrl.update(enabled=True, dt=0.05, stopped=True, cits_active=False, radar_state=rs_lead,
                                   model_v2=mdl_go, now_mono=10.8, now_wall=time.time(), now_boot_ns=now_boot))
      # Lag > 500ms locks out
      with open(shm, "w", encoding="utf-8") as f:
        json.dump({
          "enabled": True, "go": True, "state": GO, "blinker_held": False,
          "frame_timestamp_sof_ns": now_boot - 50_000_000, "lag_ms": 650.0,
        }, f)
      os.utime(shm, (time.time() + 1.0, time.time() + 1.0))
      self.assertFalse(ctrl.update(enabled=True, dt=0.05, stopped=True, cits_active=False, radar_state=rs_clear,
                                   model_v2=mdl_go, now_mono=10.9, now_wall=time.time(), now_boot_ns=now_boot))

  def test_long_enhancements(self) -> None:
    sr = SpeedRamp()
    v_lim = sr.speed_at_distance(50.0, 16.67, 27.78)
    self.assertTrue(16.67 <= v_lim <= 27.78)

    fr = FreeRoadRaise()
    # Blocked by C-ITS
    self.assertIsNone(fr.update(enabled=True, dt=4.0, v_ego=8.0, v_cruise=15.0, a_e2e=0.0, should_stop_e2e=False,
                                gap_bar=1, has_lead=False, cap_active=False, curve_offset=0.0, cits_active=True))
    # Clear road after >3s raises
    self.assertIsNone(fr.update(enabled=True, dt=1.0, v_ego=8.0, v_cruise=15.0, a_e2e=0.0, should_stop_e2e=False,
                                gap_bar=1, has_lead=False, cap_active=False, curve_offset=0.0, cits_active=False))
    a_r = fr.update(enabled=True, dt=2.5, v_ego=8.0, v_cruise=15.0, a_e2e=0.0, should_stop_e2e=False,
                    gap_bar=1, has_lead=False, cap_active=False, curve_offset=0.0, cits_active=False)
    self.assertIsNotNone(a_r)
    self.assertGreater(a_r, 0.0)

    fb = FollowBoost()
    b1 = fb.update(enabled=True, dt=0.1, v_ego=10.0, gap_bar=1, a_e2e=0.1, has_radar_lead=True,
                   lead_model_prob=0.9, v_rel=1.0, a_lead=0.5, cits_active=False, cap_active=False, should_stop=False)
    self.assertGreater(b1, 0.0)
    # Hard exit zeros immediately
    b0 = fb.update(enabled=True, dt=0.1, v_ego=10.0, gap_bar=1, a_e2e=-0.5, has_radar_lead=True,
                   lead_model_prob=0.9, v_rel=1.0, a_lead=0.5, cits_active=False, cap_active=False, should_stop=False)
    self.assertEqual(b0, 0.0)

    mdl_sharp = types.SimpleNamespace(
      velocity=types.SimpleNamespace(x=[15.0] * 10),
      orientationRate=types.SimpleNamespace(z=[0.25] * 10),
    )
    self.assertTrue(curve_over_steer_limit(mdl_sharp, v_ego=15.0, roll=0.0))

    le = LaunchEnhancer()
    # 30m rolling lead moves from 22m -> 24.5m @ 1.5 m/s with model_end_v > 3.0
    le.update(dt=0.3, stopped=True, v_ego=0.0, lead_present=True, lead_radar=True,
              lead_d_rel=22.0, lead_v_lead=0.5, model_end_v_ms=5.0, base_lead_launch=False, front_green_go=False, a_e2e=0.0)
    info = le.update(dt=0.3, stopped=True, v_ego=0.0, lead_present=True, lead_radar=True,
                     lead_d_rel=24.5, lead_v_lead=1.5, model_end_v_ms=5.0, base_lead_launch=False, front_green_go=False, a_e2e=0.0)
    self.assertTrue(info["rolling_30m_go"])
    self.assertTrue(info["allow_lead_launch"])

  def test_safety_guards(self) -> None:
    pfc = PandaFastCutTracker(required_steps=5)
    ps_bad = [types.SimpleNamespace(safetyModel=1, controlsAllowed=False)]
    ps_ok = [types.SimpleNamespace(safetyModel=1, controlsAllowed=True)]
    # Engage at 100ms
    self.assertFalse(pfc.update(enabled=True, now_mono_ns=100_000_000, panda_states=ps_bad, panda_log_mono_ns=50_000_000, ignored_safety_modes=set()))
    # Stale packet (< engaged_mono_ns) ignored
    self.assertFalse(pfc.update(enabled=True, now_mono_ns=110_000_000, panda_states=ps_bad, panda_log_mono_ns=90_000_000, ignored_safety_modes=set()))
    # 4 fresh bad then 1 good resets counter
    for i in range(4):
      self.assertFalse(pfc.update(enabled=True, now_mono_ns=200_000_000 + i * 10_000_000, panda_states=ps_bad, panda_log_mono_ns=120_000_000 + i * 10_000_000, ignored_safety_modes=set()))
    self.assertFalse(pfc.update(enabled=True, now_mono_ns=250_000_000, panda_states=ps_ok, panda_log_mono_ns=170_000_000, ignored_safety_modes=set()))
    # 5 consecutive fresh bad triggers fast cut
    triggered = False
    for i in range(5):
      triggered = pfc.update(enabled=True, now_mono_ns=300_000_000 + i * 10_000_000, panda_states=ps_bad, panda_log_mono_ns=200_000_000 + i * 10_000_000, ignored_safety_modes=set())
    self.assertTrue(triggered)

    # Engage rising edge captures max(now_mono_ns, panda_log_mono_ns) so pre-engage packet with jitter is ignored
    pfc_jit = PandaFastCutTracker(required_steps=1)
    self.assertFalse(pfc_jit.update(enabled=True, now_mono_ns=100_000_000, panda_states=ps_bad, panda_log_mono_ns=150_000_000, ignored_safety_modes=set()))
    self.assertFalse(pfc_jit.update(enabled=True, now_mono_ns=160_000_000, panda_states=ps_bad, panda_log_mono_ns=150_000_000, ignored_safety_modes=set()))
    self.assertTrue(pfc_jit.update(enabled=True, now_mono_ns=170_000_000, panda_states=ps_bad, panda_log_mono_ns=160_000_000, ignored_safety_modes=set()))

    sfw = SoftFaultWindow(hold_s=0.5, window_s=1.0)
    self.assertFalse(sfw.update(now_s=1.0, dt_s=0.1, soft_names=["locationdTemporaryError"], has_critical=False))
    self.assertFalse(sfw.update(now_s=1.2, dt_s=0.35, soft_names=["locationdTemporaryError"], has_critical=False))
    self.assertTrue(sfw.update(now_s=1.3, dt_s=0.1, soft_names=["locationdTemporaryError"], has_critical=False))
    # Critical and non-allowlisted faults bypass window immediately
    sfw.reset()
    self.assertTrue(sfw.update(now_s=2.0, dt_s=0.01, soft_names=["relayMalfunction"], has_critical=False))
    sfw.reset()
    self.assertTrue(sfw.update(now_s=3.0, dt_s=0.01, soft_names=["wrongGear"], has_critical=False))
    sfw.reset()
    self.assertTrue(sfw.update(now_s=4.0, dt_s=0.01, soft_names=["steerTempUnavailable"], has_critical=False))

    self.assertTrue(DriverConditionPolicy.should_suppress_soft_disable("park", 0.0, "doorOpen"))
    self.assertFalse(DriverConditionPolicy.should_suppress_soft_disable("drive", 15.0, "doorOpen"))

    ssw = SteerStopWarning()
    self.assertFalse(ssw.update(lat_active=True, intentional_stop=False, alert_already_high=False))
    self.assertTrue(ssw.update(lat_active=False, intentional_stop=False, alert_already_high=False))

    acf = AngleCommandFilter()
    s1 = acf.update(10.0, v_ego=5.0, dt=0.01, active=True)
    s2 = acf.update(20.0, v_ego=5.0, dt=0.01, active=True)
    self.assertTrue(10.0 < s2 < 20.0)
    self.assertTrue(is_angle_held_at_limit(180.0, spas_wide_zone=False))
    self.assertFalse(is_angle_held_at_limit(180.0, spas_wide_zone=True))

  def test_cross_traffic_estimator(self) -> None:
    ct = CrossTrafficEstimator()
    # Curve guard when yawRate == 0
    self.assertEqual(ct.update(now_s=1.0, v_ego=10.0, yaw_rate_rad_s=0.0, steer_angle_deg=15.0,
                               tracks=[{"id": 1, "d_rel": 15.0, "y_rel": 2.0}]), [])
    # Stationary ego, car crossing left -> right at -6 m/s laterally
    hits = []
    for i in range(4):
      hits = ct.update(now_s=2.0 + i * 0.05, v_ego=0.0, yaw_rate_rad_s=0.0, steer_angle_deg=0.0,
                       tracks=[{"id": 7, "d_rel": 12.0, "y_rel": 3.0 - i * 0.3}])
    self.assertEqual(len(hits), 1)
    self.assertEqual(hits[0]["kind"], "cross_car")
    self.assertEqual(hits[0]["facing"], "right")

  def test_carrot_navi_v2_heartbeat_and_lan_guard(self) -> None:
    from openpilot.selfdrive.controls.neokii.carrot_navi_v2 import _default_stream_params, is_lan_peer
    self.assertEqual(_default_stream_params("json", "speed")["delivery_mode"], "on_change_with_heartbeat")
    self.assertTrue(is_lan_peer("192.168.1.25"))
    self.assertTrue(is_lan_peer("127.0.0.1"))
    self.assertFalse(is_lan_peer("100.115.94.1"))  # Tailscale CGNAT rejected
    self.assertFalse(is_lan_peer("8.8.8.8"))

  def test_hyundaicanfd_0x161_helpers(self) -> None:
    from opendbc.car.hyundai.hyundaicanfd import _is_lane_change_starting, _lane_vis_hyst
    m_pre = types.SimpleNamespace(meta=types.SimpleNamespace(laneChangeState="preLaneChange"))
    m_start = types.SimpleNamespace(meta=types.SimpleNamespace(laneChangeState="laneChangeStarting"))
    self.assertFalse(_is_lane_change_starting(m_pre))
    self.assertTrue(_is_lane_change_starting(m_start))
    # Hysteresis: 0.5 show / 0.4 hide
    self.assertTrue(_lane_vis_hyst("left", types.SimpleNamespace(laneLineProbs=[0.0, 0.45, 0.45])))
    self.assertFalse(_lane_vis_hyst("left", types.SimpleNamespace(laneLineProbs=[0.0, 0.35, 0.45])))
    self.assertFalse(_lane_vis_hyst("left", types.SimpleNamespace(laneLineProbs=[0.0, 0.45, 0.45])))
    self.assertTrue(_lane_vis_hyst("left", types.SimpleNamespace(laneLineProbs=[0.0, 0.55, 0.45])))

  def test_pass1_round4_regressions(self) -> None:
    # 1) LaunchEnhancer holds rolling_30m_go across stopped=False (0.5..2.0 m/s) and >30m lead breakout,
    #    releases cleanly at v_ego >= 2.2, timeout 3.0s, or lead stopped dead <0.3 m/s inside 30m,
    #    and gates allow_lead_launch on _model_go_ok even when not stopped.
    le = LaunchEnhancer()
    for _ in range(4):
      info = le.update(dt=0.1, stopped=True, v_ego=0.0, lead_present=True, lead_radar=True,
                       lead_d_rel=22.0, lead_v_lead=0.5, model_end_v_ms=10.0, base_lead_launch=False,
                       front_green_go=False, a_e2e=0.0, enabled=True)
    for _ in range(4):
      info = le.update(dt=0.1, stopped=True, v_ego=0.0, lead_present=True, lead_radar=True,
                       lead_d_rel=24.5, lead_v_lead=1.5, model_end_v_ms=10.0, base_lead_launch=False,
                       front_green_go=False, a_e2e=0.0, enabled=True)
    self.assertTrue(info["rolling_30m_go"])
    self.assertTrue(info["allow_lead_launch"])
    self.assertTrue(le.rolling_active)
    # Lead crosses > 30m while still stopped -> latched rollout hold keeps True
    info_gt30 = le.update(dt=0.1, stopped=True, v_ego=0.2, lead_present=True, lead_radar=True,
                          lead_d_rel=31.5, lead_v_lead=2.5, model_end_v_ms=10.0, base_lead_launch=False,
                          front_green_go=False, a_e2e=0.0, enabled=True)
    self.assertTrue(info_gt30["rolling_30m_go"])
    self.assertTrue(info_gt30["allow_lead_launch"])
    # Ego crosses 0.4 m/s (stopped=False) -> stays latched below 2.2 m/s
    info_roll = le.update(dt=0.1, stopped=False, v_ego=0.8, lead_present=True, lead_radar=True,
                          lead_d_rel=33.0, lead_v_lead=3.0, model_end_v_ms=10.0, base_lead_launch=False,
                          front_green_go=False, a_e2e=0.0, enabled=True)
    self.assertTrue(info_roll["rolling_30m_go"])
    self.assertTrue(info_roll["allow_lead_launch"])
    # Release cleanly at v_ego >= 2.2 m/s
    info_rel = le.update(dt=0.1, stopped=False, v_ego=2.3, lead_present=True, lead_radar=True,
                         lead_d_rel=35.0, lead_v_lead=3.5, model_end_v_ms=10.0, base_lead_launch=False,
                         front_green_go=False, a_e2e=0.0, enabled=True)
    self.assertFalse(info_rel["rolling_30m_go"])
    self.assertFalse(le.rolling_active)

    # Timeout release at 3.0s
    le_to = LaunchEnhancer()
    le_to.update(dt=0.3, stopped=True, v_ego=0.0, lead_present=True, lead_radar=True,
                 lead_d_rel=20.0, lead_v_lead=0.5, model_end_v_ms=10.0, base_lead_launch=False,
                 front_green_go=False, a_e2e=0.0, enabled=True)
    le_to.update(dt=0.3, stopped=True, v_ego=0.0, lead_present=True, lead_radar=True,
                 lead_d_rel=22.0, lead_v_lead=1.5, model_end_v_ms=10.0, base_lead_launch=False,
                 front_green_go=False, a_e2e=0.0, enabled=True)
    self.assertTrue(le_to.rolling_active)
    info_to = {}
    for _ in range(31):
      info_to = le_to.update(dt=0.1, stopped=False, v_ego=0.9, lead_present=True, lead_radar=True,
                             lead_d_rel=28.0, lead_v_lead=2.0, model_end_v_ms=10.0, base_lead_launch=False,
                             front_green_go=False, a_e2e=0.0, enabled=True)
    self.assertFalse(info_to["rolling_30m_go"])
    self.assertFalse(le_to.rolling_active)

    # Lead stops again (<0.3 m/s inside 30m) while ego still stopped -> immediate release
    le_stop = LaunchEnhancer()
    le_stop.update(dt=0.3, stopped=True, v_ego=0.0, lead_present=True, lead_radar=True,
                   lead_d_rel=20.0, lead_v_lead=0.5, model_end_v_ms=10.0, base_lead_launch=False,
                   front_green_go=False, a_e2e=0.0, enabled=True)
    le_stop.update(dt=0.3, stopped=True, v_ego=0.0, lead_present=True, lead_radar=True,
                   lead_d_rel=22.0, lead_v_lead=1.5, model_end_v_ms=10.0, base_lead_launch=False,
                   front_green_go=False, a_e2e=0.0, enabled=True)
    self.assertTrue(le_stop.rolling_active)
    info_stopped = le_stop.update(dt=0.1, stopped=True, v_ego=0.0, lead_present=True, lead_radar=True,
                                  lead_d_rel=22.5, lead_v_lead=0.1, model_end_v_ms=10.0, base_lead_launch=False,
                                  front_green_go=False, a_e2e=0.0, enabled=True)
    self.assertFalse(info_stopped["rolling_30m_go"])
    self.assertFalse(le_stop.rolling_active)

    # Not-stopped allow_lead_launch respects _model_go_ok=False
    le_veto = LaunchEnhancer()
    info_veto = le_veto.update(dt=0.1, stopped=False, v_ego=0.8, lead_present=True, lead_radar=True,
                               lead_d_rel=8.0, lead_v_lead=2.0, model_end_v_ms=0.0, base_lead_launch=True,
                               front_green_go=False, a_e2e=0.0, enabled=True)
    self.assertFalse(info_veto["allow_lead_launch"])

    # 2) FrontGreenController async SHM race: standing=False preserves rollout hold; standing=True clears signal
    with tempfile.TemporaryDirectory() as tmp:
      shm = os.path.join(tmp, "fg_race.json")
      nb = 200_000_000_000
      with open(shm, "w", encoding="utf-8") as f:
        json.dump({
          "enabled": True, "go": True, "state": GO, "blinker_held": False,
          "standing": True, "frame_timestamp_sof_ns": nb - 30_000_000, "lag_ms": 30.0,
        }, f)
      ctrl = FrontGreenController(shm_path=shm)
      rs = types.SimpleNamespace(leadOne=types.SimpleNamespace(status=False, dRel=999.0),
                                 leadTwo=types.SimpleNamespace(status=False, dRel=999.0))
      mdl = types.SimpleNamespace(big=False, position=types.SimpleNamespace(x=[0.0, 35.0]))
      ctrl.update(enabled=True, dt=0.05, stopped=True, cits_active=False, radar_state=rs, model_v2=mdl,
                  now_mono=20.0, now_wall=time.time(), now_boot_ns=nb)
      self.assertTrue(ctrl.update(enabled=True, dt=0.05, stopped=True, cits_active=False, radar_state=rs, model_v2=mdl,
                                  now_mono=20.6, now_wall=time.time(), now_boot_ns=nb))
      # front_greend already saw rollout (standing=False) before plannerd tick sees stopped=False
      with open(shm, "w", encoding="utf-8") as f:
        json.dump({
          "enabled": True, "go": False, "state": 0, "blinker_held": False,
          "standing": False, "frame_timestamp_sof_ns": 0, "lag_ms": 30.0,
        }, f)
      ctrl._last_sig = None  # force re-read across coarse fs mtime tick
      self.assertTrue(ctrl.update(enabled=True, dt=0.05, stopped=True, cits_active=False, radar_state=rs, model_v2=mdl,
                                  v_ego=0.09, a_e2e=0.0, now_mono=20.65, now_wall=time.time(), now_boot_ns=nb))
      # When standing=True and go=False, signal_cleared must still release immediately
      with open(shm, "w", encoding="utf-8") as f:
        json.dump({
          "enabled": True, "go": False, "state": 0, "blinker_held": False,
          "standing": True, "frame_timestamp_sof_ns": 0, "lag_ms": 30.0,
        }, f)
      ctrl._last_sig = None
      self.assertFalse(ctrl.update(enabled=True, dt=0.05, stopped=True, cits_active=False, radar_state=rs, model_v2=mdl,
                                   v_ego=0.0, a_e2e=0.0, now_mono=20.70, now_wall=time.time(), now_boot_ns=nb))

    # 3) Ev4FusedSectionAverage: open zone + car_in=True + car_limit_kph=None stays active (no gap) and exits on car_avg_raw=0
    sa = Ev4FusedSectionAverage()
    t0 = 10_000_000_000
    sa.update(now_ns=t0, odo_m=0.0, car_avg_raw=0, app_present=False)
    st_open = sa.update(now_ns=t0 + 1_000_000_000, odo_m=20.0, set_speed_kph=100.0,
                        car_avg_raw=100, car_limit_kph=100, app_present=False)
    self.assertTrue(st_open["active"])
    st_nolim = sa.update(now_ns=t0 + 6_000_000_000, odo_m=150.0, set_speed_kph=100.0,
                         car_avg_raw=102, car_limit_kph=None, app_present=False)
    self.assertTrue(st_nolim["active"])
    self.assertFalse(st_nolim["tunnel_gap"])
    st_exit = sa.update(now_ns=t0 + 7_000_000_000, odo_m=175.0, set_speed_kph=100.0,
                        car_avg_raw=0, car_limit_kph=None, app_present=False)
    self.assertFalse(st_exit["active"])

    # 4) CameraEventTracker: clear_active() prevents rear resurrection & lost hold expires after 5.0s
    from openpilot.selfdrive.controls.neokii.navi_controller import CameraEventTracker
    cet = CameraEventTracker()
    self.assertEqual(cet.update(75, 60, 1.0, 0.0, 10.0), (75, 60, 1.0))
    cet.clear_active()
    self.assertEqual(cet.update(0, 0, 0.0, 0.0, 12.0), (0, 0, 0.0))
    self.assertEqual(cet.update(1, 80, 20.0, 0.0, 20.0), (1, 80, 20.0))
    self.assertEqual(cet.update(0, 0, 0.0, 0.0, 22.0)[0], 1)
    self.assertEqual(cet.update(0, 0, 0.0, 0.0, 25.1), (0, 0, 0.0))

    # 5) HudTelemetryState.apply_navi_tbt updates and clears fused section backfill cleanly
    from openpilot.selfdrive.controls.neokii.turzx_hud import HudTelemetryState
    st_hud = HudTelemetryState()
    st_hud.apply_navi_tbt({"section_avg": {"active": True, "limit_kph": 100, "remaining_m": 1500, "average_kph": 95, "target_kph": 98.0, "cannot_meet": False}})
    self.assertEqual((st_hud.section_limit_kph, st_hud.section_dist_m, st_hud.section_avg_kph), (100, 1500, 95))
    st_hud.apply_navi_tbt({"section_avg": {"active": True, "limit_kph": 100, "remaining_m": 1200, "average_kph": 97, "target_kph": 99.0, "cannot_meet": False}})
    self.assertEqual((st_hud.section_limit_kph, st_hud.section_dist_m, st_hud.section_avg_kph), (100, 1200, 97))
    st_hud.apply_navi_tbt({"section_avg": {"active": False}})
    self.assertEqual((st_hud.section_limit_kph, st_hud.section_dist_m, st_hud.section_avg_kph, st_hud.section_target_kph), (0, 0, 0, 0.0))
    st_hud.apply_navi_tbt({"section_avg": {"active": True, "limit_kph": 80, "remaining_m": 900, "average_kph": 82, "target_kph": 78.0, "cannot_meet": True}})
    st_hud.apply_navi_tbt(None)
    self.assertEqual((st_hud.section_limit_kph, st_hud.section_dist_m, st_hud.section_avg_kph, st_hud.section_cannot_meet), (0, 0, 0, False))

  def test_pass1_round5_regressions(self) -> None:
    # 1) FrontGreenController standing path enforces LAUNCH_E2E_BRAKE_GUARD (-0.30)
    with tempfile.TemporaryDirectory() as tmp:
      shm = os.path.join(tmp, "fg_brake.json")
      nb = 300_000_000_000
      with open(shm, "w", encoding="utf-8") as f:
        json.dump({
          "enabled": True, "go": True, "state": GO, "blinker_held": False,
          "standing": True, "frame_timestamp_sof_ns": nb - 30_000_000, "lag_ms": 30.0,
        }, f)
      ctrl = FrontGreenController(shm_path=shm)
      rs = types.SimpleNamespace(leadOne=types.SimpleNamespace(status=False, dRel=999.0),
                                 leadTwo=types.SimpleNamespace(status=False, dRel=999.0))
      mdl = types.SimpleNamespace(big=False, position=types.SimpleNamespace(x=[0.0, 35.0]))
      ctrl.update(enabled=True, dt=0.05, stopped=True, cits_active=False, radar_state=rs, model_v2=mdl,
                  v_ego=0.0, a_e2e=0.0, now_mono=30.0, now_wall=time.time(), now_boot_ns=nb)
      self.assertFalse(ctrl.update(enabled=True, dt=0.05, stopped=True, cits_active=False, radar_state=rs, model_v2=mdl,
                                   v_ego=0.0, a_e2e=-0.60, now_mono=30.6, now_wall=time.time(), now_boot_ns=nb))
      self.assertFalse(ctrl._prev_go)

    # 2) LaunchEnhancer: lead_d_rel == 0.0 triggers close_lead_block & cancels rolling_active
    le = LaunchEnhancer()
    le.update(dt=0.3, stopped=True, v_ego=0.0, lead_present=True, lead_radar=True,
              lead_d_rel=22.0, lead_v_lead=0.5, model_end_v_ms=10.0, base_lead_launch=False,
              front_green_go=False, a_e2e=0.0, enabled=True)
    le.update(dt=0.3, stopped=True, v_ego=0.0, lead_present=True, lead_radar=True,
              lead_d_rel=24.0, lead_v_lead=1.5, model_end_v_ms=10.0, base_lead_launch=False,
              front_green_go=False, a_e2e=0.0, enabled=True)
    self.assertTrue(le.rolling_active)
    info_zero = le.update(dt=0.1, stopped=False, v_ego=0.8, lead_present=True, lead_radar=True,
                          lead_d_rel=0.0, lead_v_lead=0.0, model_end_v_ms=10.0, base_lead_launch=False,
                          front_green_go=False, a_e2e=0.0, enabled=True)
    self.assertFalse(info_zero["rolling_30m_go"])
    self.assertFalse(le.rolling_active)

    # 3) LaunchEnhancer LeadDepartedAlert SHM survives ROLLING_HOLD_MAX_S timeout while still stopped & safe
    writes = []
    with patch("openpilot.selfdrive.controls.neokii.ev4_long_enhancements._write_lead_departed_shm",
               side_effect=lambda active, seq, wait_s: writes.append(bool(active))):
      le_sh = LaunchEnhancer()
      # Trigger rolling_go at 29.95m (dt=0.25 -> _model_go_ok=True and rolling_confirm_s=0.0)
      le_sh.update(dt=0.3, stopped=True, v_ego=0.0, lead_present=True, lead_radar=True,
                   lead_d_rel=28.0, lead_v_lead=0.5, model_end_v_ms=10.0, base_lead_launch=False,
                   front_green_go=False, a_e2e=0.0, enabled=True)
      le_sh.update(dt=0.3, stopped=True, v_ego=0.0, lead_present=True, lead_radar=True,
                   lead_d_rel=29.9, lead_v_lead=1.5, model_end_v_ms=10.0, base_lead_launch=False,
                   front_green_go=False, a_e2e=0.0, enabled=True)
      self.assertTrue(le_sh.rolling_active)
      # Lead crosses > 30m on subsequent ticks; run 62 ticks (3.1s) while stopped at v_ego=0.0
      for _ in range(62):
        le_sh.update(dt=0.05, stopped=True, v_ego=0.0, lead_present=True, lead_radar=True,
                     lead_d_rel=32.0, lead_v_lead=2.5, model_end_v_ms=10.0, base_lead_launch=False,
                     front_green_go=False, a_e2e=0.0, enabled=True)
      self.assertEqual(writes, [True])  # NOT immediately cleared on ROLLING_HOLD_MAX_S timeout!
      # Moving or stopping-again clears SHM immediately
      le_sh.update(dt=0.05, stopped=False, v_ego=0.5, lead_present=True, lead_radar=True,
                   lead_d_rel=33.0, lead_v_lead=3.0, model_end_v_ms=10.0, base_lead_launch=False,
                   front_green_go=False, a_e2e=0.0, enabled=True)
      self.assertEqual(writes, [True, False])

    # 4) Ev4FusedSectionAverage car_early_exit closes 0x363 and 0x094-only zones, preserves app_in=True
    sa = Ev4FusedSectionAverage()
    t0 = 10_000_000_000
    sa.update(now_ns=t0, odo_m=0.0, car_avg_raw=0, app_present=False)
    self.assertTrue(sa.update(now_ns=t0 + 1_000_000_000, odo_m=20.0, set_speed_kph=100.0,
                              car_avg_raw=78, car_limit_kph=80, app_present=False)["active"])
    st_ee1 = sa.update(now_ns=t0 + 2_000_000_000, odo_m=40.0, set_speed_kph=100.0,
                       car_avg_raw=78, car_limit_kph=80, app_present=False, car_early_exit=True)
    self.assertFalse(st_ee1["active"])
    # 0x094-only zone (car_avg_raw=None)
    sa2 = Ev4FusedSectionAverage()
    self.assertTrue(sa2.update(now_ns=t0, odo_m=0.0, set_speed_kph=100.0,
                               car_avg_raw=None, car_limit_kph=80, car_rem_m=1500.0, app_present=False)["active"])
    st_ee2 = sa2.update(now_ns=t0 + 1_000_000_000, odo_m=20.0, set_speed_kph=100.0,
                        car_avg_raw=None, car_limit_kph=0, car_rem_m=0.0, app_present=False, car_early_exit=True)
    self.assertFalse(st_ee2["active"])
    # External app section preserved even when stock car_early_exit=True
    sa3 = Ev4FusedSectionAverage()
    self.assertTrue(sa3.update(now_ns=t0, odo_m=0.0, set_speed_kph=100.0,
                               app_limit_kph=100, app_rem_m=2000.0, app_report_ns=t0, app_present=True, car_early_exit=True)["active"])

  def test_pass1_round6_regressions(self) -> None:
    # 1) CameraEventTracker: consecutive camera crossing 60m & brief dropout after >60m acquire NOT suppressed;
    #    genuine passed ghost freshly appearing <=60m IS suppressed; speed bumps (22) NEVER suppressed.
    from openpilot.selfdrive.controls.neokii.navi_controller import CameraEventTracker
    cet = CameraEventTracker()
    self.assertEqual(cet.update(2, 60, 10.0, 16.7, 0.0), (2, 60, 10.0))
    self.assertEqual(cet.update(2, 60, 0.0, 16.7, 1.0), (0, 0, 0.0))  # passed -> appended to _passed
    # Fresh ghost at 25m within 2s -> suppressed
    self.assertEqual(cet.update(2, 60, 25.0, 16.7, 2.5), (0, 0, 0.0))
    # Legitimate next camera acquired at 160m -> prunes _passed entry
    self.assertEqual(cet.update(2, 60, 160.0, 16.7, 3.0), (2, 60, 160.0))
    # Crossing 60m at t=6.5s (<= 8s since pass) -> NOT suppressed
    self.assertEqual(cet.update(2, 60, 60.0, 16.7, 6.5), (2, 60, 60.0))
    # Brief dropout and re-acquire at 55m within 8s -> still NOT suppressed
    cet.update(0, 0, 0.0, 16.7, 6.6)
    self.assertEqual(cet.update(2, 60, 55.0, 16.7, 6.8), (2, 60, 55.0))
    # Consecutive speed bumps (cam_type=22, limit=30)
    self.assertEqual(cet.update(22, 30, 5.0, 8.3, 10.0), (22, 30, 5.0))
    self.assertEqual(cet.update(22, 30, 0.0, 8.3, 11.0), (0, 0, 0.0))
    self.assertEqual(cet.update(22, 30, 40.0, 8.3, 13.0), (22, 30, 40.0))

    # 2) app.js PRESETS & SOUND_PREVIEWS contract checks
    import re
    from openpilot.selfdrive.controls.neokii import ntune_web
    app_js_path = os.path.join(os.path.dirname(__file__), "../neokii/web_static/js/app.js")
    with open(app_js_path, encoding="utf-8") as f:
      app_js = f.read()
    scc_map = {it["key"]: it for it in NTUNE_SCHEMA[GroupType.SCC]}
    m_presets = re.search(r"const PRESETS = \[(.*?)\];", app_js, re.S)
    self.assertIsNotNone(m_presets)
    for key_m in re.finditer(r"scc_v3:\s*\{([^}]+)\}", m_presets.group(1)):
      for pair in key_m.group(1).split(","):
        k_s, v_s = pair.split(":")
        k = k_s.strip()
        v = float(v_s.strip())
        self.assertIn(k, scc_map)
        self.assertGreaterEqual(v, float(scc_map[k]["min"]))
        self.assertLessEqual(v, float(scc_map[k]["max"]))
    m_snd = re.search(r"const SOUND_PREVIEWS = \[(.*?)\];", app_js, re.S)
    self.assertIsNotNone(m_snd)
    snd_ids = re.findall(r"id:\s*'([^']+)'", m_snd.group(1))
    self.assertGreaterEqual(len(snd_ids), 1)
    for sid in snd_ids:
      self.assertIn(sid, ntune_web._ALLOWED_PREVIEW_WAVS)
    self.assertIn("apiPost('/api/sound/preview', { keys: [b.dataset.snd] })", app_js)

    # 3) ntune_web._handle_params_update cancels pending entry instead of queuing phantom onroad unchanged value
    with tempfile.TemporaryDirectory() as tmp:
      qpath = os.path.join(tmp, "pending_reboot_params.json")
      queue_pending_reboot_param("RecordAudio", True, spec_type="bool", path=qpath)
      sent_resp = {}

      class _FakeServer:
        conf_path = os.path.join(tmp, "scc_v3.conf")
        write_lock = __import__("threading").Lock()
        params = _FakeParams(types_map={"RecordAudio": "BOOL", "IsOffroad": "BOOL"})

      srv = _FakeServer()
      srv.params.put_bool("RecordAudio", False)
      srv.params.put_bool("IsOffroad", False)

      handler = ntune_web.NTuneWebHandler.__new__(ntune_web.NTuneWebHandler)
      handler.server = srv
      handler._send_json = lambda code, obj: sent_resp.update({"code": code, "obj": obj})
      with patch.object(ntune_web, "_is_onroad", return_value=True), \
           patch.object(ntune_web, "_pending_params_path", return_value=qpath):
        handler._handle_params_update({"key": "RecordAudio", "value": False})
      self.assertEqual(sent_resp["code"], 200)
      self.assertFalse(sent_resp["obj"]["queued"])
      self.assertTrue(sent_resp["obj"]["unchanged"])
      self.assertTrue(sent_resp["obj"]["cancelled"])
      self.assertEqual(sent_resp["obj"]["pending_reboot_params"], {})
      self.assertEqual(read_pending_reboot_params(qpath), {})

  def test_pass1_round7_regressions(self) -> None:
    # 1) CameraEventTracker stale gap does NOT append bogus _passed or suppress subsequent real camera
    from openpilot.selfdrive.controls.neokii.navi_controller import CameraEventTracker
    cet = CameraEventTracker()
    self.assertEqual(cet.update(2, 60, 200.0, 16.7, 100.0), (2, 60, 200.0))
    # 30s gap (e.g. external nav inactive) then reconnect with (0, 0, 0)
    self.assertEqual(cet.update(0, 0, 0.0, 16.7, 130.0), (0, 0, 0.0))
    # Real camera at 30m 1s later MUST NOT be suppressed
    self.assertEqual(cet.update(2, 60, 30.0, 16.7, 131.0), (2, 60, 30.0))

    # 2) policy.DriverMonitoring: live dmAlwaysOnSleep 1 -> 0 clears sleep-only 15-count lockout,
    #    while preserving genuine alert_3_cnt >= _MAX_ALERT_3 lockout.
    from openpilot.selfdrive.monitoring.policy import DriverMonitoring
    dm = DriverMonitoring()
    dm.lockout_active = True
    dm.sleep_alert_1_cnt = dm.settings._EXCESSIVE_SLEEP_ALERT_LOCKOUT_COUNT
    dm.alert_3_cnt = 0
    dm.no_response_cnt = 0
    dm.lockout_time_elapsed = 0
    with patch.object(dm, "_always_on_sleep_enabled", return_value=False):
      dm._update_events(driver_engaged=False, op_engaged=False, lowspeed=False, wrong_gear=False)
    self.assertFalse(dm.lockout_active)
    self.assertEqual(dm.sleep_alert_1_cnt, 0)

    dm2 = DriverMonitoring()
    dm2.lockout_active = True
    dm2.sleep_alert_1_cnt = 0
    dm2.alert_3_cnt = dm2.settings._MAX_ALERT_3
    dm2.no_response_cnt = 0
    dm2.lockout_time_elapsed = 0
    with patch.object(dm2, "_always_on_sleep_enabled", return_value=False), \
         patch("openpilot.selfdrive.monitoring.policy.Params"):
      dm2._update_events(driver_engaged=False, op_engaged=False, lowspeed=False, wrong_gear=False)
    self.assertTrue(dm2.lockout_active)

    # 3) app.js API-schema alignment checks
    app_js_path = os.path.join(os.path.dirname(__file__), "../neokii/web_static/js/app.js")
    with open(app_js_path, encoding="utf-8") as f:
      app_js = f.read()
    for needle in (
      "auto_pull",
      "gu.status?.behind",
      "r.recommended ?? r.suggested",
      "health.cpu_temp_c",
      "health.mem?.used_pct",
      "it.gb ?? it.size_gb",
      "t.engaged_ratio",
    ):
      self.assertIn(needle, app_js)

  def test_pass1_round8_regressions(self) -> None:
    # 1) SpeedLimiter._get_max_speed_from_adasis: mobileCameraDecel=0 must NOT shadow nearby speed bump (22)
    from openpilot.selfdrive.controls.neokii.navi_controller import SpeedLimiter
    sl = SpeedLimiter.__new__(SpeedLimiter)
    sl.slowing_down = False
    adasis = {
      "link_class": 5, "cam_speed_kph": 50, "cam_dist_m": 160.0,
      "cam_kind": 3, "cam_is_rear": False, "bump_dist_m": 150.0,
      "section_speed_kph": 0, "section_dist_m": 0.0, "section_active": False, "section_allowance_kph": 0.0,
    }
    with patch("openpilot.selfdrive.controls.neokii.navi_controller.ntune_scc_get", return_value=0.0):
      _max_spd, lim_kph, dist_m, _first, cam_type, _log = sl._get_max_speed_from_adasis(adasis, 60.0, True)
    self.assertEqual(cam_type, 22)
    self.assertEqual(lim_kph, 30)
    self.assertAlmostEqual(dist_m, 150.0, places=1)

    # 2) Contract checks for navi_controller v2 empty heartbeat fallback, selfdrived 1-frame phase alignment,
    #    ntune_web OBD refresh, and app.js terminal seq / OBD / AGY / Ctrl+K filter reset.
    base = os.path.dirname(__file__)
    with open(os.path.join(base, "../neokii/navi_controller.py"), encoding="utf-8") as f:
      nc_src = f.read()
    self.assertIn("v2_last_valid_eff = 0.0 if v2_stale_now else v2_last_valid_raw", nc_src)
    with open(os.path.join(base, "../../selfdrived/selfdrived.py"), encoding="utf-8") as f:
      sd_src = f.read()
    self.assertIn("_prev_steer_stop_intentional", sd_src)
    self.assertIn("_prev_steer_stop_high", sd_src)
    with open(os.path.join(base, "../neokii/ntune_web.py"), encoding="utf-8") as f:
      nw_src = f.read()
    self.assertIn("request_manual_poll", nw_src)
    with open(os.path.join(base, "../neokii/web_static/js/app.js"), encoding="utf-8") as f:
      app_js = f.read()
    for needle in ("termLastSeq", "poll_result?.ok === false", "res?.ok === false", "row-agy-en", "S.settingsFilter = 'all';"):
      self.assertIn(needle, app_js)

  def test_pass1_round9_regressions(self) -> None:
    # 1) FrontGreenController: negative producer lag_ms triggers lockout even when age_ns >= 0
    with tempfile.TemporaryDirectory() as tmp:
      shm = os.path.join(tmp, "fg_neg.json")
      nb = 400_000_000_000
      with open(shm, "w", encoding="utf-8") as f:
        json.dump({
          "enabled": True, "go": False, "state": 0, "blinker_held": False,
          "standing": True, "frame_timestamp_sof_ns": nb - 15_000_000, "lag_ms": -10.0,
        }, f)
      ctrl = FrontGreenController(shm_path=shm)
      rs = types.SimpleNamespace(leadOne=types.SimpleNamespace(status=False, dRel=999.0),
                                 leadTwo=types.SimpleNamespace(status=False, dRel=999.0))
      mdl = types.SimpleNamespace(big=False, position=types.SimpleNamespace(x=[0.0, 35.0]))
      self.assertFalse(ctrl.update(enabled=True, dt=0.05, stopped=True, cits_active=False, radar_state=rs, model_v2=mdl,
                                   v_ego=0.0, a_e2e=0.0, now_mono=40.0, now_wall=time.time(), now_boot_ns=nb))
      self.assertTrue(ctrl._late_locked)
      self.assertEqual(ctrl._late_recover_s, 0.0)

    # 2) Contract checks for front_greend & app.js Round 9 fixes
    base = os.path.dirname(__file__)
    with open(os.path.join(base, "../neokii/front_greend.py"), encoding="utf-8") as f:
      fgd_src = f.read()
    for needle in ("last_lag_ms is not None", "batch_lockout", "min(-0.1,"):
      self.assertIn(needle, fgd_src)
    with open(os.path.join(base, "../neokii/web_static/js/app.js"), encoding="utf-8") as f:
      app_js = f.read()
    for needle in ("btn.setChecked(!next)", "S.tab === 'system' && S.systemView === 'update'"):
      self.assertIn(needle, app_js)

  def test_pass1_round10_regressions(self) -> None:
    from opendbc.car.hyundai import hyundaicanfd
    orig_cache = dict(hyundaicanfd._ATC_BLOCK_CACHE)
    try:
      cases = [
        (
          {
            "overtake_stage": "returning_backoff",
            "blocked_reason": "측방차량 대기",
            "action": "none",
            "blinker_req": "none",
            "queued_dir": "none",
            "abort_guard_dir": "none",
          },
          False,
          True,
        ),
        (
          {
            "overtake_stage": "manual_return",
            "blocked_reason": "후방접근 대기",
            "action": "none",
            "blinker_req": "none",
            "queued_dir": "none",
            "abort_guard_dir": "none",
          },
          False,
          True,
        ),
        (
          {
            "overtake_stage": "manual_return",
            "blocked_reason": "",
            "action": "none",
            "blinker_req": "none",
          },
          False,
          False,
        ),
      ]
      for shm_payload, expect_left, expect_right in cases:
        hyundaicanfd._ATC_BLOCK_CACHE["t"] = 0.0
        with patch("opendbc.car.hyundai.spas.read_ev4_atc_status_shm", return_value=shm_payload):
          self.assertIs(hyundaicanfd._atc_side_blocked_cached("right"), expect_right)
          self.assertIs(hyundaicanfd._atc_side_blocked_cached("left"), expect_left)
    finally:
      hyundaicanfd._ATC_BLOCK_CACHE.clear()
      hyundaicanfd._ATC_BLOCK_CACHE.update(orig_cache)

  def test_pass1_round11_regressions(self) -> None:
    # 1) Ev4AdasNaviManager + Ev4FusedSectionAverage: early_exit does NOT synthesize 0 or poison _car_out_ns
    from openpilot.selfdrive.controls.neokii.ev4_adas_navi import Ev4AdasNaviManager
    from openpilot.selfdrive.controls.tests.test_ev4_stock_navi import (
      _pack_094_section,
      _pack_099,
      _pack_2a3,
      _pack_363,
      _pack_364,
    )
    mgr = Ev4AdasNaviManager()
    t = 500.0
    mgr.feed_frame(0, 0x364, _pack_364(link_class=1, speed_limit=100), now=t)
    mgr.feed_frame(0, 0x363, _pack_363(pos_offset=100, range_avg=124, map_lanes=3), now=t)
    mgr.feed_frame(0, 0x099, _pack_099(path_idx=8, route_state=1), now=t)
    mgr.feed_frame(0, 0x094, _pack_094_section(offset=10, path_idx=8, length_m=2000, speed_kph=100), now=t)
    mgr.feed_frame(0, 0x2A3, _pack_2a3(display_type=0x42, side_street=0x0000, dist_u16=300), now=t)
    ad = mgr.to_dict(t)["adasis"]
    self.assertTrue(ad["section_early_exit"])
    self.assertFalse(ad["section_active"])
    self.assertEqual(ad["car_section_avg_raw"], 124)

    # Path A: mid-section over-limit (124 -> 120.4 km/h) closes on early_exit, then re-opens 2s later as startUnknown (brakes)
    fsa = Ev4FusedSectionAverage()
    t0 = 100_000_000_000
    s1 = fsa.update(now_ns=t0, odo_m=2000.0, set_speed_kph=100.0,
                    car_avg_raw=124, car_limit_kph=100, car_rem_m=2010.0,
                    app_present=False, car_early_exit=False)
    self.assertTrue(s1["active"])
    self.assertEqual(s1["state"], "startUnknown")
    self.assertLess(s1["target_kph"], 96)

    s2 = fsa.update(now_ns=t0 + 1_000_000_000, odo_m=2030.0, set_speed_kph=100.0,
                    car_avg_raw=124, car_limit_kph=0, car_rem_m=0.0,
                    app_present=False, car_early_exit=True)
    self.assertFalse(s2["active"])
    self.assertEqual(fsa._car_out_ns, 0)

    # Even if a caller passes synthetic 0 with car_early_exit=True, _car_out_ns stays untouched
    s2b = fsa.update(now_ns=t0 + 1_500_000_000, odo_m=2045.0, set_speed_kph=100.0,
                     car_avg_raw=0, car_limit_kph=0, car_rem_m=0.0,
                     app_present=False, car_early_exit=True)
    self.assertFalse(s2b["active"])
    self.assertEqual(fsa._car_out_ns, 0)

    s3 = fsa.update(now_ns=t0 + 2_500_000_000, odo_m=2075.0, set_speed_kph=100.0,
                    car_avg_raw=124, car_limit_kph=100, car_rem_m=1935.0,
                    app_present=False, car_early_exit=False)
    self.assertTrue(s3["active"])
    self.assertEqual(s3["state"], "startUnknown")
    self.assertLess(s3["target_kph"], 96)

    # Path B: app_in=True keeps mainline section AND retains real 0x363 car avg when stock early_exit=True
    fsa_b = Ev4FusedSectionAverage()
    sb = fsa_b.update(now_ns=t0, odo_m=2000.0, set_speed_kph=100.0,
                      car_avg_raw=124, car_limit_kph=0, car_rem_m=0.0,
                      app_limit_kph=100, app_rem_m=2000.0, app_report_ns=t0,
                      app_present=True, car_early_exit=True)
    self.assertTrue(sb["active"])
    self.assertEqual(sb["average_source"], "car")
    self.assertEqual(fsa_b._car_out_ns, 0)

    # 2) hyundaicanfd._atc_side_blocked_cached: queued_dir/abort_guard_dir do not invert ATC direction or fire on non-directional reasons
    from opendbc.car.hyundai import hyundaicanfd
    orig_cache = dict(hyundaicanfd._ATC_BLOCK_CACHE)
    try:
      r11_cases = [
        (
          {
            "action": "pre_lane_right",
            "overtake_stage": "none",
            "blinker_req": "none",
            "queued_dir": "left",
            "abort_guard_dir": "left",
            "blocked_reason": "측방차량 대기",
          },
          False,
          True,
        ),
        (
          {
            "action": "none",
            "overtake_stage": "none",
            "blinker_req": "none",
            "queued_dir": "none",
            "abort_guard_dir": "left",
            "blocked_reason": "운전자 취소",
          },
          False,
          False,
        ),
        (
          {
            "action": "none",
            "overtake_stage": "none",
            "blinker_req": "none",
            "queued_dir": "right",
            "abort_guard_dir": "right",
            "blocked_reason": "전방급감속 제동우선",
          },
          False,
          False,
        ),
      ]
      for shm_payload, expect_left, expect_right in r11_cases:
        hyundaicanfd._ATC_BLOCK_CACHE["t"] = 0.0
        with patch("opendbc.car.hyundai.spas.read_ev4_atc_status_shm", return_value=shm_payload):
          self.assertIs(hyundaicanfd._atc_side_blocked_cached("right"), expect_right)
          self.assertIs(hyundaicanfd._atc_side_blocked_cached("left"), expect_left)
    finally:
      hyundaicanfd._ATC_BLOCK_CACHE.clear()
      hyundaicanfd._ATC_BLOCK_CACHE.update(orig_cache)

    # 3) app.js Round 11/12 contract checks (swAuto/#sel-auto-reboot rollback, updateTopbarStatus, OBD/preset stale-view guards)
    base = os.path.dirname(__file__)
    with open(os.path.join(base, "../neokii/web_static/js/app.js"), encoding="utf-8") as f:
      app_js = f.read()
    for needle in (
      "if (S.tab === 'settings')",
      "r?.git_updater",
      "sel.value = prevVal",
      "S.tab === 'system' && S.systemView === 'obd'",
      "updateTopbarStatus()",
    ):
      self.assertIn(needle, app_js)
    self.assertNotIn("renderTopbar(", app_js)

  def test_pass1_round12_regressions(self) -> None:
    t0 = 200_000_000_000
    # Path A: car_early_exit=True + transient 1s app_in dropout with live 0x363 over-limit (124 -> 120.4 km/h)
    # must NOT poison _app_out_ns or fabricate app_start=True on reconnect
    fsa_a = Ev4FusedSectionAverage()
    s1 = fsa_a.update(now_ns=t0, odo_m=2000.0, set_speed_kph=100.0,
                      car_avg_raw=124, car_limit_kph=0, car_rem_m=0.0,
                      app_limit_kph=100, app_rem_m=2000.0, app_report_ns=t0,
                      app_present=True, car_early_exit=True)
    self.assertTrue(s1["active"])
    self.assertEqual(s1["state"], "startUnknown")
    self.assertLess(s1["target_kph"], 96)

    s2 = fsa_a.update(now_ns=t0 + 1_000_000_000, odo_m=2030.0, set_speed_kph=100.0,
                      car_avg_raw=124, car_limit_kph=0, car_rem_m=0.0,
                      app_limit_kph=0, app_rem_m=0.0, app_report_ns=t0 + 1_000_000_000,
                      app_present=True, car_early_exit=True)
    self.assertFalse(s2["active"])
    self.assertEqual(fsa_a._app_out_ns, 0)

    s3 = fsa_a.update(now_ns=t0 + 2_000_000_000, odo_m=2060.0, set_speed_kph=100.0,
                      car_avg_raw=124, car_limit_kph=0, car_rem_m=0.0,
                      app_limit_kph=100, app_rem_m=1940.0, app_report_ns=t0 + 2_000_000_000,
                      app_present=True, car_early_exit=True)
    self.assertTrue(s3["active"])
    self.assertEqual(s3["state"], "startUnknown")
    self.assertLess(s3["target_kph"], 96)

    # Path B: mid-section app warmup -> lock-on while 0x363=124 (car_limit_kph=0) keeps startUnknown
    fsa_b = Ev4FusedSectionAverage()
    fsa_b.update(now_ns=t0, odo_m=2000.0, set_speed_kph=100.0,
                 car_avg_raw=124, car_limit_kph=0, car_rem_m=0.0,
                 app_limit_kph=0, app_rem_m=0.0, app_report_ns=t0,
                 app_present=True, car_early_exit=False)
    self.assertEqual(fsa_b._app_out_ns, 0)
    sb = fsa_b.update(now_ns=t0 + 1_000_000_000, odo_m=2030.0, set_speed_kph=100.0,
                      car_avg_raw=124, car_limit_kph=0, car_rem_m=0.0,
                      app_limit_kph=100, app_rem_m=1940.0, app_report_ns=t0 + 1_000_000_000,
                      app_present=True, car_early_exit=False)
    self.assertTrue(sb["active"])
    self.assertEqual(sb["state"], "startUnknown")
    self.assertLess(sb["target_kph"], 96)

    # Genuine start preservation: app-only 0 -> active still records start_seen (state == "ok")
    fsa_c = Ev4FusedSectionAverage()
    fsa_c.update(now_ns=t0, odo_m=1000.0, set_speed_kph=100.0,
                 car_avg_raw=None, car_limit_kph=0, car_rem_m=0.0,
                 app_limit_kph=0, app_rem_m=0.0, app_report_ns=t0,
                 app_present=True, car_early_exit=False)
    sc = fsa_c.update(now_ns=t0 + 1_000_000_000, odo_m=1025.0, set_speed_kph=100.0,
                      car_avg_raw=None, car_limit_kph=0, car_rem_m=0.0,
                      app_limit_kph=100, app_rem_m=3000.0, app_report_ns=t0 + 1_000_000_000,
                      app_present=True, car_early_exit=False)
    self.assertTrue(sc["active"])
    self.assertEqual(sc["state"], "ok")

    # Genuine combined car+app start: 0x363 0 -> 95 then app_in 100ms later still marks start_seen
    fsa_d = Ev4FusedSectionAverage()
    fsa_d.update(now_ns=t0, odo_m=1000.0, set_speed_kph=100.0,
                 car_avg_raw=0, car_limit_kph=0, car_rem_m=0.0,
                 app_limit_kph=0, app_rem_m=0.0, app_report_ns=t0,
                 app_present=True, car_early_exit=False)
    sd = fsa_d.update(now_ns=t0 + 200_000_000, odo_m=1005.0, set_speed_kph=100.0,
                      car_avg_raw=95, car_limit_kph=0, car_rem_m=0.0,
                      app_limit_kph=100, app_rem_m=3000.0, app_report_ns=t0 + 200_000_000,
                      app_present=True, car_early_exit=False)
    self.assertTrue(sd["active"])
    self.assertEqual(sd["state"], "ok")

  def test_pass1_round13_regressions(self) -> None:
    t0 = 300_000_000_000
    # Path A: 3s CAR_GAP_NS dropout (car_avg_raw=None) mid-section -> app recovers before 0x363
    # must NOT stamp _app_out_ns or fabricate start_seen=True; when 0x363=124 resumes it must brake.
    fsa_a = Ev4FusedSectionAverage()
    s0 = fsa_a.update(now_ns=t0, odo_m=2000.0, set_speed_kph=100.0,
                      car_avg_raw=124, car_limit_kph=100, car_rem_m=0.0,
                      app_present=True, car_early_exit=False)
    self.assertTrue(s0["active"])
    self.assertEqual(s0["state"], "startUnknown")
    # 0x363 goes stale (None) -> gap bridge -> gap_timeout at +3.5s
    fsa_a.update(now_ns=t0 + 2_000_000_000, odo_m=2060.0, set_speed_kph=100.0,
                 car_avg_raw=None, car_limit_kph=0, car_rem_m=0.0,
                 app_present=True, car_early_exit=False)
    s_to = fsa_a.update(now_ns=t0 + 3_500_000_000, odo_m=2105.0, set_speed_kph=100.0,
                        car_avg_raw=None, car_limit_kph=0, car_rem_m=0.0,
                        app_present=True, car_early_exit=False)
    self.assertFalse(s_to["active"])
    self.assertEqual(fsa_a._app_out_ns, 0)
    # 0.3s later another dropout tick must STILL not stamp _app_out_ns (within post-timeout block window)
    fsa_a.update(now_ns=t0 + 3_800_000_000, odo_m=2114.0, set_speed_kph=100.0,
                 car_avg_raw=None, car_limit_kph=0, car_rem_m=0.0,
                 app_present=True, car_early_exit=False)
    self.assertEqual(fsa_a._app_out_ns, 0)
    # App recovers before 0x363 -> must open without fabricated start_seen (state="unknown" until 0x363 returns)
    s_app = fsa_a.update(now_ns=t0 + 4_000_000_000, odo_m=2120.0, set_speed_kph=100.0,
                         car_avg_raw=None, car_limit_kph=0, car_rem_m=0.0,
                         app_limit_kph=100, app_rem_m=2000.0, app_report_ns=t0 + 4_000_000_000,
                         app_present=True, car_early_exit=False)
    self.assertTrue(s_app["active"])
    self.assertIsNone(fsa_a._zone.start_ns)
    self.assertEqual(s_app["state"], "unknown")
    # 0x363=124 resumes -> on next 1Hz recompute (+1.1s), brakes properly (< 96 km/h)
    s_car = fsa_a.update(now_ns=t0 + 5_100_000_000, odo_m=2153.0, set_speed_kph=100.0,
                         car_avg_raw=124, car_limit_kph=100, car_rem_m=0.0,
                         app_limit_kph=100, app_rem_m=1967.0, app_report_ns=t0 + 5_100_000_000,
                         app_present=True, car_early_exit=False)
    self.assertEqual(s_car["state"], "startUnknown")
    self.assertLess(s_car["target_kph"], 96)

    # Path B: car_rem_only zone + car_early_exit -> app_in within 5s must NOT fabricate app_start
    fsa_b = Ev4FusedSectionAverage()
    sb0 = fsa_b.update(now_ns=t0, odo_m=2000.0, set_speed_kph=100.0,
                       car_avg_raw=None, car_limit_kph=100, car_rem_m=2000.0,
                       app_present=True, car_early_exit=False)
    self.assertTrue(sb0["active"])
    self.assertEqual(fsa_b._app_out_ns, 0)
    sb1 = fsa_b.update(now_ns=t0 + 1_000_000_000, odo_m=2030.0, set_speed_kph=100.0,
                       car_avg_raw=None, car_limit_kph=0, car_rem_m=0.0,
                       app_present=True, car_early_exit=True)
    self.assertFalse(sb1["active"])
    self.assertEqual(fsa_b._app_out_ns, 0)
    sb2 = fsa_b.update(now_ns=t0 + 2_000_000_000, odo_m=2060.0, set_speed_kph=100.0,
                       car_avg_raw=None, car_limit_kph=0, car_rem_m=0.0,
                       app_limit_kph=100, app_rem_m=1940.0, app_report_ns=t0 + 2_000_000_000,
                       app_present=True, car_early_exit=False)
    self.assertTrue(sb2["active"])
    self.assertIsNone(fsa_b._zone.start_ns)
    self.assertEqual(sb2["state"], "unknown")

    # Path C: 600s GAP_MAX_NS tunnel timeout -> app_in 1s later must NOT fabricate app_start
    fsa_c = Ev4FusedSectionAverage()
    fsa_c.update(now_ns=t0, odo_m=1000.0, set_speed_kph=100.0,
                 car_avg_raw=None, car_limit_kph=0, car_rem_m=0.0,
                 app_present=True, car_early_exit=False)
    sc0 = fsa_c.update(now_ns=t0 + 1_000_000_000, odo_m=1025.0, set_speed_kph=100.0,
                       car_avg_raw=None, car_limit_kph=0, car_rem_m=0.0,
                       app_limit_kph=100, app_rem_m=15000.0, app_report_ns=t0 + 1_000_000_000,
                       app_present=True, car_early_exit=False)
    self.assertTrue(sc0["active"])
    self.assertEqual(sc0["state"], "ok")
    # Drive slowly inside long tunnel until >600s gap_timeout (still >150m remaining)
    sc_mid = fsa_c.update(now_ns=t0 + 300_000_000_000, odo_m=4000.0, set_speed_kph=100.0,
                          car_avg_raw=None, car_limit_kph=0, car_rem_m=0.0,
                          app_present=True, car_early_exit=False)
    self.assertTrue(sc_mid["active"])
    self.assertTrue(sc_mid["tunnel_gap"])
    sc_to = fsa_c.update(now_ns=t0 + 602_000_000_000, odo_m=7000.0, set_speed_kph=100.0,
                         car_avg_raw=None, car_limit_kph=0, car_rem_m=0.0,
                         app_present=True, car_early_exit=False)
    self.assertFalse(sc_to["active"])
    self.assertEqual(fsa_c._app_out_ns, 0)
    sc_rec = fsa_c.update(now_ns=t0 + 603_000_000_000, odo_m=7030.0, set_speed_kph=100.0,
                          car_avg_raw=None, car_limit_kph=0, car_rem_m=0.0,
                          app_limit_kph=100, app_rem_m=8000.0, app_report_ns=t0 + 603_000_000_000,
                          app_present=True, car_early_exit=False)
    self.assertTrue(sc_rec["active"])
    self.assertIsNone(fsa_c._zone.start_ns)
    self.assertEqual(sc_rec["state"], "unknown")

    # Confirmed physical exit (car_avg_raw == 0) immediately clears post-timeout block so next genuine zone gets start_seen
    fsa_d = Ev4FusedSectionAverage()
    fsa_d.update(now_ns=t0, odo_m=2000.0, set_speed_kph=100.0,
                 car_avg_raw=124, car_limit_kph=100, car_rem_m=0.0,
                 app_present=True, car_early_exit=False)
    fsa_d.update(now_ns=t0 + 4_000_000_000, odo_m=2120.0, set_speed_kph=100.0,
                 car_avg_raw=None, car_limit_kph=0, car_rem_m=0.0,
                 app_present=True, car_early_exit=False)  # gap_timeout
    fsa_d.update(now_ns=t0 + 4_500_000_000, odo_m=2135.0, set_speed_kph=100.0,
                 car_avg_raw=0, car_limit_kph=0, car_rem_m=0.0,
                 app_present=True, car_early_exit=False)  # confirmed outside
    sd_new = fsa_d.update(now_ns=t0 + 5_000_000_000, odo_m=2150.0, set_speed_kph=100.0,
                          car_avg_raw=None, car_limit_kph=0, car_rem_m=0.0,
                          app_limit_kph=100, app_rem_m=3000.0, app_report_ns=t0 + 5_000_000_000,
                          app_present=True, car_early_exit=False)
    self.assertTrue(sd_new["active"])
    self.assertEqual(sd_new["state"], "ok")

  def test_pass1_round14_regressions(self) -> None:
    # 1) EV4 baseline 0x363 == 0 must NOT unblock _app_out_block_until_ns when closed zone had car_seen == False
    t0 = 400_000_000_000
    fsa = Ev4FusedSectionAverage()
    fsa.update(now_ns=t0, odo_m=1000.0, set_speed_kph=100.0,
               car_avg_raw=0, car_limit_kph=0, car_rem_m=0.0,
               app_present=True, car_early_exit=False)
    s0 = fsa.update(now_ns=t0 + 1_000_000_000, odo_m=1025.0, set_speed_kph=100.0,
                    car_avg_raw=0, car_limit_kph=0, car_rem_m=0.0,
                    app_limit_kph=100, app_rem_m=15000.0, app_report_ns=t0 + 1_000_000_000,
                    app_present=True, car_early_exit=False)
    self.assertTrue(s0["active"])
    self.assertEqual(s0["state"], "ok")
    self.assertFalse(fsa._zone.car_seen)
    # 600s tunnel gap_timeout while 0x363 keeps emitting baseline 0
    s_to = fsa.update(now_ns=t0 + 602_000_000_000, odo_m=7000.0, set_speed_kph=100.0,
                      car_avg_raw=0, car_limit_kph=0, car_rem_m=0.0,
                      app_present=True, car_early_exit=False)
    self.assertFalse(s_to["active"])
    self.assertEqual(fsa._app_out_ns, 0)
    # Next 3Hz tick (0.33s later) with baseline car_avg_raw=0 MUST keep _app_out_ns == 0
    fsa.update(now_ns=t0 + 602_330_000_000, odo_m=7010.0, set_speed_kph=100.0,
               car_avg_raw=0, car_limit_kph=0, car_rem_m=0.0,
               app_present=True, car_early_exit=False)
    self.assertEqual(fsa._app_out_ns, 0)
    # App recovers 1s later mid-section -> must NOT fabricate start_seen
    s_rec = fsa.update(now_ns=t0 + 603_000_000_000, odo_m=7030.0, set_speed_kph=100.0,
                       car_avg_raw=0, car_limit_kph=0, car_rem_m=0.0,
                       app_limit_kph=100, app_rem_m=8000.0, app_report_ns=t0 + 603_000_000_000,
                       app_present=True, car_early_exit=False)
    self.assertTrue(s_rec["active"])
    self.assertIsNone(fsa._zone.start_ns)
    self.assertEqual(s_rec["state"], "unknown")

    # 2) navi_controller.py publish_thread safely parses external NDA section fields via _safe_int/_safe_float
    from openpilot.selfdrive.controls.neokii.navi_controller import _safe_float, _safe_int
    self.assertEqual(_safe_int("80.0", 0), 80)
    self.assertEqual(_safe_int("null", 0), 0)
    self.assertEqual(_safe_int(float("nan"), 0), 0)
    self.assertEqual(_safe_float("null", 0.0), 0.0)
    base = os.path.dirname(__file__)
    with open(os.path.join(base, "../neokii/navi_controller.py"), encoding="utf-8") as f:
      nc_src = f.read()
    self.assertIn('_safe_int(rl_diag_now.get("section_limit_speed", 0), 0)', nc_src)
    self.assertIn('_safe_float(rl_diag_now.get("section_left_dist", 0.0), 0.0)', nc_src)
    self.assertIn('car_avg_parsed = _safe_int(raw_car_avg, -1)', nc_src)

  def test_pass2_round15_regressions(self) -> None:
    import threading
    # 1) Cross-process/thread lock on pending_reboot_params.json prevents lost updates during concurrent RMW
    with tempfile.TemporaryDirectory() as tmp:
      qpath = os.path.join(tmp, "pending_reboot_params.json")
      queue_pending_reboot_param("OpenpilotEnabledToggle", False, "bool", path=qpath)
      errs: list[Exception] = []

      def _worker_queue() -> None:
        try:
          for i in range(25):
            queue_pending_reboot_param(f"SelectedCar_v2", f"EV4_{i}", "string", path=qpath)
        except Exception as exc:
          errs.append(exc)

      def _worker_cancel() -> None:
        try:
          for _ in range(25):
            cancel_pending_reboot_param("OpenpilotEnabledToggle", path=qpath)
        except Exception as exc:
          errs.append(exc)

      t1 = threading.Thread(target=_worker_queue)
      t2 = threading.Thread(target=_worker_cancel)
      t1.start()
      t2.start()
      t1.join(timeout=5.0)
      t2.join(timeout=5.0)
      self.assertEqual(errs, [])
      final_pending = read_pending_reboot_params(qpath)
      self.assertNotIn("OpenpilotEnabledToggle", final_pending)
      self.assertIn("SelectedCar_v2", final_pending)
      self.assertEqual(final_pending["SelectedCar_v2"]["value"], "EV4_24")

    # 2) CarrotNaviV2State.try_start_session atomic busy check + stale session touch_control guard
    from openpilot.selfdrive.controls.neokii.carrot_navi_v2 import CarrotNaviV2State
    st = CarrotNaviV2State()
    class _DummySock:
      def __init__(self) -> None:
        self.closed = False
      def close(self) -> None:
        self.closed = True
    s_a, s_b, s_a2 = _DummySock(), _DummySock(), _DummySock()
    barrier = threading.Barrier(2)
    results: list[tuple[str, tuple[str, int] | None]] = []
    res_lock = threading.Lock()

    def _race(tag: str, sock, ip: str) -> None:
      barrier.wait()
      got = st.try_start_session(sock, "1.0", ip)
      with res_lock:
        results.append((tag, got))

    ta = threading.Thread(target=_race, args=("A", s_a, "192.168.1.10"))
    tb = threading.Thread(target=_race, args=("B", s_b, "192.168.1.20"))
    ta.start()
    tb.start()
    ta.join(timeout=5.0)
    tb.join(timeout=5.0)
    winners = [r for r in results if r[1] is not None]
    losers = [r for r in results if r[1] is None]
    self.assertEqual(len(winners), 1)
    self.assertEqual(len(losers), 1)
    winner_ip = "192.168.1.10" if winners[0][0] == "A" else "192.168.1.20"
    winner_sock = s_a if winners[0][0] == "A" else s_b
    loser_ip = "192.168.1.20" if winners[0][0] == "A" else "192.168.1.10"
    self.assertFalse(winner_sock.closed)
    # Stale session_id touch_control cannot overwrite active owner's remote_ip
    st.touch_control(loser_ip, session_id="stale_dead_sid")
    self.assertEqual(st.remote_ip, winner_ip)
    # Same-IP reconnect succeeds and closes previous socket
    reconn = st.try_start_session(s_a2, "1.1", winner_ip)
    self.assertIsNotNone(reconn)
    self.assertTrue(winner_sock.closed)

    # 3) navi_controller.py sectionActiveControl=0 gate & app.js Pass 2 concurrency/stale-callback contracts
    from openpilot.selfdrive.controls.neokii import navi_controller as nc_mod
    with patch.object(nc_mod, "ntune_scc_get", return_value=0.0):
      self.assertFalse(nc_mod._is_section_active_control_enabled())
    with patch.object(nc_mod, "ntune_scc_get", return_value=1.0):
      self.assertTrue(nc_mod._is_section_active_control_enabled())

    base = os.path.dirname(__file__)
    with open(os.path.join(base, "../neokii/navi_controller.py"), encoding="utf-8") as f:
      nc_src = f.read()
    self.assertIn("if _is_section_active_control_enabled():", nc_src)
    self.assertIn("fused_section.reset()", nc_src)

    with open(os.path.join(base, "../neokii/web_static/js/app.js"), encoding="utf-8") as f:
      app_js = f.read()
    for needle in (
      "stateEpoch: 0,",
      "pendingSaveCounts: new Map(),",
      "pendingOriginals: new Map(),",
      "function _enqueueSave(",
      "if (S.tab !== 'settings' || !inp.isConnected) return;",
      "S.tab === 'system' && S.systemView === 'update' && btn.isConnected",
      "S.tab === 'system' && S.systemView === 'obd' && host.isConnected",
      "if (S.stateEpoch !== epoch || hasPendingStateSave()) return;",
      "function hasPendingStateSave()",
      "hudBrightnessDragging: false,",
    ):
      self.assertIn(needle, app_js)
    self.assertNotIn("S.pendingSaves.add('hud:brightness')", app_js)

  def test_pass1_round16_regressions(self) -> None:
    # 1) dmonitoringd warmstart blocking deadline & phase-locked keepalive stays in 16..24 Hz
    #    under alternating 48/52ms frame jitter across all 50 start phases (zero conflation stall)
    from openpilot.selfdrive.monitoring import dmonitoringd
    from openpilot.cereal import messaging
    from openpilot.cereal.services import SERVICE_LIST

    freq = SERVICE_LIST["driverStateV2"].frequency
    for phase_ms in range(0, 50):
      ft = messaging.FrequencyTracker(freq, freq, True)
      t_pub = 10.0
      last_pub = t_pub
      next_pub = t_pub + 0.05
      pub_times = [t_pub]
      t_frame = 10.0 + (phase_ms / 1000.0)
      exited_frame = None
      for i in range(15):
        # Model loading timeout before first frame? Simulate blocking wait up to next_pub or t_frame
        while t_frame > next_pub:
          w_ms = dmonitoringd._warmstart_wait_ms(last_pub, next_pub)
          self.assertGreaterEqual(w_ms, 1)
          self.assertLessEqual(w_ms, 58)
          should, last_pub, next_pub = dmonitoringd._warmstart_update_pub(next_pub, last_pub, next_pub, False)
          self.assertTrue(should)
          pub_times.append(last_pub)
        # Blocking sm.update(wait_ms) wakes 1:1 on frame arrival
        ft.record_recv_time(t_frame)
        if ft.valid and ft.recent_avg_dt.count >= 10:
          pub_times.append(t_frame)
          exited_frame = i
          break
        should, last_pub, next_pub = dmonitoringd._warmstart_update_pub(t_frame, last_pub, next_pub, True)
        if should:
          pub_times.append(last_pub)
        t_frame += 0.048 if (i % 2 == 0) else 0.052
      self.assertIsNotNone(exited_frame, f"phase {phase_ms}ms failed to warm-exit")
      self.assertLessEqual(exited_frame, 11)
      # Keepalive + handoff publish rate stays cleanly inside 16..24 Hz
      dts = [pub_times[k + 1] - pub_times[k] for k in range(len(pub_times) - 1)]
      avg_hz = 1.0 / (sum(dts) / len(dts))
      self.assertGreaterEqual(avg_hz, 16.5)
      self.assertLessEqual(avg_hz, 23.5)

    # 2) Model stall mid-warmstart falls back cleanly to 20 Hz timeout publishing
    should_skip, lp, np_t = dmonitoringd._warmstart_update_pub(10.012, 10.000, 10.050, True)
    self.assertFalse(should_skip)
    self.assertAlmostEqual(np_t, 10.0575, places=4)
    should_to, lp2, np2 = dmonitoringd._warmstart_update_pub(10.0575, lp, np_t, False)
    self.assertTrue(should_to)
    self.assertAlmostEqual(lp2, 10.0575, places=4)
    self.assertAlmostEqual(np2, 10.1075, places=4)

  def test_pass1_round17_regressions(self) -> None:
    # 1) Ev4FusedSectionAverage: cached (app_rem_m, app_report_ns) driven >500m must NOT trigger false next_section_jump
    t0 = 500_000_000_000
    fsa = Ev4FusedSectionAverage()
    fsa.update(now_ns=t0, odo_m=1000.0, set_speed_kph=100.0,
               app_limit_kph=100, app_rem_m=3000.0, app_report_ns=t0, app_present=True)
    orig_start = fsa._zone.start_ns
    for i in range(1, 7):
      snap = fsa.update(now_ns=t0 + i * 3_000_000_000, odo_m=1000.0 + i * 100.0, set_speed_kph=100.0,
                        app_limit_kph=100, app_rem_m=3000.0, app_report_ns=t0, app_present=True)
      self.assertTrue(snap["active"])
      self.assertEqual(fsa._zone.start_ns, orig_start)
    self.assertLess(snap["remaining_m"], 2450.0)
    # Fresh app_report_ns with jumped remaining distance DOES trigger next_section_jump
    snap_new = fsa.update(now_ns=t0 + 20_000_000_000, odo_m=1650.0, set_speed_kph=100.0,
                          app_limit_kph=100, app_rem_m=3500.0, app_report_ns=t0 + 20_000_000_000, app_present=True)
    self.assertTrue(snap_new["active"])
    self.assertEqual(fsa._zone.start_ns, t0 + 20_000_000_000)
    self.assertAlmostEqual(snap_new["remaining_m"], 3500.0, places=1)

    # 2) navi_controller.py gates external section inputs on rl_fresh (with isinstance(road_limit, dict) and first-lock snapshots)
    base = os.path.dirname(__file__)
    with open(os.path.join(base, "../neokii/navi_controller.py"), encoding="utf-8") as f:
      nc_src = f.read()
    self.assertIn("and isinstance(road_limit, dict)", nc_src)
    self.assertIn("nda_last_rl_updated = float(server.last_rl_updated)", nc_src)
    self.assertIn("carrot_last_rl_updated = float(server.carrot_last_rl_updated)", nc_src)
    self.assertIn("app_present=rl_fresh,", nc_src)

    # 3) dmonitoringd._warmstart_update_pub keeps fast (38ms) & slow (64ms) streams inside [16, 24] Hz
    from openpilot.selfdrive.monitoring import dmonitoringd
    from openpilot.cereal import messaging
    from openpilot.cereal.services import SERVICE_LIST

    for frame_dt in (0.038, 0.064):
      last_pub = 10.0
      next_pub = 10.05
      pub_times = [last_pub]
      t_frame = 10.0 + frame_dt
      while t_frame < 14.0:
        while t_frame > next_pub:
          should, last_pub, next_pub = dmonitoringd._warmstart_update_pub(next_pub, last_pub, next_pub, False)
          if should:
            pub_times.append(last_pub)
        should, last_pub, next_pub = dmonitoringd._warmstart_update_pub(t_frame, last_pub, next_pub, True)
        if should:
          pub_times.append(last_pub)
        t_frame += frame_dt
      dts = [pub_times[k + 1] - pub_times[k] for k in range(len(pub_times) - 1)]
      hzs = [1.0 / dt for dt in dts]
      self.assertGreaterEqual(min(hzs), 16.0, f"frame_dt={frame_dt} min_hz={min(hzs)}")
      self.assertLessEqual(max(hzs), 24.0, f"frame_dt={frame_dt} max_hz={max(hzs)}")

    # 4) dmonitoringd._warmstart_poll isolates non-polled 100 Hz services (carState, selfdriveState) from >24 Hz pollution
    class _FakeMsg:
      def __init__(self, which_name: str) -> None:
        self._w = which_name
      def which(self) -> str:
        return self._w

    class _FakePoller:
      def __init__(self, owner) -> None:
        self._owner = owner
      def poll(self, timeout_ms: int):
        deadline = self._owner.now + (timeout_ms / 1000.0)
        if self._owner.next_frame <= deadline:
          self._owner.now = self._owner.next_frame
          self._owner.next_frame += self._owner.frame_dts.pop(0) if self._owner.frame_dts else 0.05
          return ["ds_sock"]
        self._owner.now = deadline
        return []

    class _FakeSM:
      def __init__(self, frame_dts: list[float]) -> None:
        self.now = 10.0
        self.frame_dts = list(frame_dts)
        self.next_frame = 10.0 + self.frame_dts.pop(0)
        self.poller = _FakePoller(self)
        self.non_polled_services = ["carState", "selfdriveState"]
        self.sock = {"carState": "cs_sock", "selfdriveState": "sd_sock"}
        self.services = ["driverStateV2", "carState", "selfdriveState"]
        self.freq_tracker = {
          "driverStateV2": messaging.FrequencyTracker(SERVICE_LIST["driverStateV2"].frequency, 20.0, True),
          "carState": messaging.FrequencyTracker(SERVICE_LIST["carState"].frequency, 20.0, False),
          "selfdriveState": messaging.FrequencyTracker(SERVICE_LIST["selfdriveState"].frequency, 20.0, False),
        }
        self.updated = {s: False for s in self.services}
        self.alive = {s: True for s in self.services}
        self.freq_ok = {s: False for s in self.services}
        # Pre-warm carState & selfdriveState from 20 Hz bypass
        for k in range(20):
          t_b = 9.0 + k * 0.05
          self.freq_tracker["carState"].record_recv_time(t_b)
          self.freq_tracker["selfdriveState"].record_recv_time(t_b)
        self.freq_ok["carState"] = self.freq_tracker["carState"].valid
        self.freq_ok["selfdriveState"] = self.freq_tracker["selfdriveState"].valid
      def update_msgs(self, cur_time: float, msgs) -> None:
        self.updated = {s: False for s in self.services}
        for m in msgs:
          if m is None:
            continue
          w = m.which()
          self.updated[w] = True
          self.freq_tracker[w].record_recv_time(cur_time)
          self.freq_ok[w] = self.freq_tracker[w].valid
      def all_checks(self) -> bool:
        return all(self.alive[s] and self.freq_ok[s] for s in self.services)

    def _fake_recv(sock):
      if sock == "ds_sock":
        return _FakeMsg("driverStateV2")
      if sock == "cs_sock":
        return _FakeMsg("carState")
      if sock == "sd_sock":
        return _FakeMsg("selfdriveState")
      return None

    for label, dts in (
      ("slow_then_20hz", [0.065] * 40 + [0.050] * 30),
      ("steady_53ms", [0.053] * 30),
    ):
      sm_mock = _FakeSM(dts)
      lp, np_t = 10.0, 10.05
      reached_ready = False
      with patch.object(dmonitoringd.messaging, "recv_one_or_none", side_effect=_fake_recv):
        for _ in range(120):
          w_ms = dmonitoringd._warmstart_wait_ms(sm_mock.now, np_t)
          _got, _pub, lp, np_t, ready = dmonitoringd._warmstart_poll(
            sm_mock, w_ms, lp, np_t, now_fn=lambda: sm_mock.now
          )
          self.assertTrue(sm_mock.freq_tracker["carState"].valid, f"{label} carState freq invalidated")
          self.assertTrue(sm_mock.freq_tracker["selfdriveState"].valid, f"{label} selfdriveState freq invalidated")
          if ready:
            self.assertTrue(sm_mock.all_checks(), f"{label} all_checks failed at handoff")
            reached_ready = True
            break
      self.assertTrue(reached_ready, f"{label} did not reach ready")

  def test_pass1_round18_regressions(self) -> None:
    # 1) CarrotNaviV2State: last_speed_updated_mono only updates when speed dict is present (not vehicle-only or tombstone)
    from openpilot.selfdrive.controls.neokii.carrot_navi_v2 import (
      CATALOG_HANDLE_BY_KEY,
      PROTOCOL_VERSION,
      CarrotNaviV2State,
    )
    st = CarrotNaviV2State()
    class _DummySock:
      def close(self) -> None:
        pass
    sid, _ = st.try_start_session(_DummySock(), "1.0", "192.168.1.50")
    self.assertTrue(st.ingest_item_update(
      path_kind="json", path_session_id=sid, path_name="vehicle", client_ip="192.168.1.50",
      msg={
        "type": "item_update", "protocol_version": PROTOCOL_VERSION, "kind": "json", "name": "vehicle",
        "session_id": sid, "stream_handle": CATALOG_HANDLE_BY_KEY[("json", "vehicle")],
        "sequence": 1, "present": True, "value": {"road_name": "경부고속도로"},
      },
    ))
    snap_veh = st.snapshot()
    self.assertIsNotNone(snap_veh["road_limit"])
    self.assertEqual(snap_veh["last_speed_updated_mono"], 0.0)

    self.assertTrue(st.ingest_item_update(
      path_kind="json", path_session_id=sid, path_name="speed", client_ip="192.168.1.50",
      msg={
        "type": "item_update", "protocol_version": PROTOCOL_VERSION, "kind": "json", "name": "speed",
        "session_id": sid, "stream_handle": CATALOG_HANDLE_BY_KEY[("json", "speed")],
        "sequence": 1, "present": True, "value": {"section_limit_speed": 100, "section_left_dist": 1500},
      },
    ))
    self.assertGreater(st.snapshot()["last_speed_updated_mono"], 0.0)

    # Speed tombstone while vehicle stays present MUST clear last_speed_updated_mono to 0.0
    self.assertTrue(st.ingest_item_update(
      path_kind="json", path_session_id=sid, path_name="speed", client_ip="192.168.1.50",
      msg={
        "type": "item_update", "protocol_version": PROTOCOL_VERSION, "kind": "json", "name": "speed",
        "session_id": sid, "stream_handle": CATALOG_HANDLE_BY_KEY[("json", "speed")],
        "sequence": 2, "present": False, "value": None,
      },
    ))
    self.assertEqual(st.snapshot()["last_speed_updated_mono"], 0.0)

    # 2) NaviServer: _ingest_nda_json(active=0) and check() timeout clear last_rl_updated / carrot_last_rl_updated
    import threading
    from openpilot.selfdrive.controls.neokii import navi_controller as nc_mod
    srv = nc_mod.NaviServer.__new__(nc_mod.NaviServer)
    srv.lock = threading.Lock()
    srv.active = 1
    srv.remote_addr = None
    srv.rx_packets = 0
    srv.nda_empty_packets = 0
    srv.last_rx_mono = 0.0
    srv.last_remote_ip = ""
    srv.last_error_msg = ""
    srv.last_raw_keys = []
    srv.last_raw_preview = ""
    srv.last_raw_active = None
    srv.last_updated_active = 0.0
    srv.last_valid_data_mono = 0.0
    srv.json_road_limit = {"section_limit_speed": 100, "section_left_dist": 1200}
    srv.json_traffic_signal = None
    srv.last_rl_updated = 123.0
    srv.last_ts_updated = 0.0
    srv.last_updated = 123.0
    srv.carrot_active = 1
    srv.carrot_remote_addr = None
    srv.carrot_last_updated_active = 0.0
    srv.carrot_last_valid_data_mono = 0.0
    srv.carrot_json_road_limit = None
    srv.carrot_json_traffic_signal = None
    srv.carrot_last_rl_updated = 0.0
    srv.carrot_last_ts_updated = 0.0
    srv.carrot_last_updated = 0.0
    srv.carrot_tbt = None
    srv.carrot_tbt_updated = 0.0
    srv._unknown_nda_logged = set()
    srv._cits_rx_log_state = {}
    srv.nmirror_tbt = None
    srv.nmirror_tbt_updated = 0.0
    srv._ingest_nda_json({"active": 0}, ("192.168.1.60", 3843), sock=None)
    self.assertIsNone(srv.json_road_limit)
    self.assertEqual(srv.last_rl_updated, 0.0)

    old_t = time.monotonic() - (nc_mod.NDA_TIMEOUT_S + 2.0)
    srv.json_road_limit = {"section_limit_speed": 100}
    srv.last_updated = old_t
    srv.last_rl_updated = old_t
    srv.carrot_json_road_limit = {"section_limit_speed": 80}
    srv.carrot_last_updated = old_t
    srv.carrot_last_rl_updated = old_t
    srv.check()
    self.assertIsNone(srv.json_road_limit)
    self.assertEqual(srv.last_rl_updated, 0.0)
    self.assertIsNone(srv.carrot_json_road_limit)
    self.assertEqual(srv.carrot_last_rl_updated, 0.0)

  def test_pass1_round19_regressions(self) -> None:
    import threading
    from openpilot.selfdrive.controls.neokii import front_green as fg_mod
    from openpilot.selfdrive.controls.neokii.carrot_navi_v2 import (
      CATALOG_HANDLE_BY_KEY,
      PROTOCOL_VERSION,
      CarrotNaviV2State,
    )
    from openpilot.selfdrive.controls.neokii import navi_controller as nc_mod

    # 1) FrontGreenController: _late_recover_s resets on data=None, stopped=False, enabled=False
    fg = fg_mod.FrontGreenController()
    def _mk_shm(lag_ms: float, ts_ns: int):
      return {
        "enabled": True, "go": False, "state": 0, "standing": True,
        "lag_ms": lag_ms, "frame_timestamp_sof_ns": ts_ns,
      }
    # Trigger lag lockout
    with patch.object(fg, "_load_shm", return_value=_mk_shm(650.0, 10_000_000_000)):
      fg.update(enabled=True, dt=0.05, stopped=True, v_ego=0.0, a_e2e=0.0, cits_active=False,
                blinker_active=False, radar_state=None, model_v2=None,
                now_wall=10.0, now_mono=10.0, now_boot_ns=10_050_000_000)
    self.assertTrue(fg._late_locked)
    self.assertEqual(fg._late_recover_s, 0.0)

    def _advance_recovery(start_t: float, ticks: int):
      t = start_t
      with patch.object(fg, "_load_shm", side_effect=lambda *_: _mk_shm(40.0, int((t - 0.04) * 1e9))):
        for _ in range(ticks):
          t += 0.05
          fg.update(enabled=True, dt=0.05, stopped=True, v_ego=0.0, a_e2e=0.0, cits_active=False,
                    blinker_active=False, radar_state=None, model_v2=None,
                    now_wall=t, now_mono=t, now_boot_ns=int(t * 1e9))
      return t

    # a) SHM blackout (data=None) resets _late_recover_s
    t_now = _advance_recovery(10.0, 90)  # 4.5s
    self.assertTrue(fg._late_locked)
    self.assertGreater(fg._late_recover_s, 4.0)
    with patch.object(fg, "_load_shm", return_value=None):
      fg.update(enabled=True, dt=0.05, stopped=True, v_ego=0.0, a_e2e=0.0, cits_active=False,
                blinker_active=False, radar_state=None, model_v2=None,
                now_wall=t_now + 0.05, now_mono=t_now + 0.05, now_boot_ns=int((t_now + 0.05) * 1e9))
    self.assertTrue(fg._late_locked)
    self.assertEqual(fg._late_recover_s, 0.0)

    # b) Driving away (stopped=False) resets _late_recover_s
    t_now = _advance_recovery(t_now + 0.1, 80)  # 4.0s
    self.assertGreater(fg._late_recover_s, 3.5)
    fg.update(enabled=True, dt=0.05, stopped=False, v_ego=2.0, a_e2e=0.0, cits_active=False,
              blinker_active=False, radar_state=None, model_v2=None,
              now_wall=t_now + 0.05, now_mono=t_now + 0.05, now_boot_ns=int((t_now + 0.05) * 1e9))
    self.assertTrue(fg._late_locked)
    self.assertEqual(fg._late_recover_s, 0.0)

    # c) Disabling (enabled=False) resets _late_recover_s
    t_now = _advance_recovery(t_now + 0.1, 80)  # 4.0s
    self.assertGreater(fg._late_recover_s, 3.5)
    fg.update(enabled=False, dt=0.05, stopped=True, v_ego=0.0, a_e2e=0.0, cits_active=False,
              blinker_active=False, radar_state=None, model_v2=None,
              now_wall=t_now + 0.05, now_mono=t_now + 0.05, now_boot_ns=int((t_now + 0.05) * 1e9))
    self.assertTrue(fg._late_locked)
    self.assertEqual(fg._late_recover_s, 0.0)

    # d) Full continuous 5.0s recovery unlocks
    t_now = _advance_recovery(t_now + 0.1, 102)
    self.assertFalse(fg._late_locked)

    # 2) LaunchEnhancer: 30m rolling_active cancels when lead stops again while stopped=False (v_ego=0.5)
    le = LaunchEnhancer()
    for i in range(10):
      out = le.update(
        enabled=True, dt=0.05, stopped=True, v_ego=0.0, base_lead_launch=False,
        lead_present=True, lead_radar=True, lead_d_rel=18.0 + (0.3 * i), lead_v_lead=1.5,
        model_end_v_ms=5.0, front_green_go=False, a_e2e=-0.20,
      )
    self.assertTrue(out["rolling_30m_go"])
    self.assertTrue(out["allow_lead_launch"])
    # Still moving lead with stopped=False keeps rollout active
    out_move = le.update(
      enabled=True, dt=0.05, stopped=False, v_ego=0.5, base_lead_launch=False,
      lead_present=True, lead_radar=True, lead_d_rel=21.0, lead_v_lead=1.5,
      model_end_v_ms=5.0, front_green_go=False, a_e2e=-0.20,
    )
    self.assertTrue(out_move["rolling_30m_go"])
    # Lead stops again at d_rel=20.5m while ego is at 0.5 m/s (stopped=False) -> MUST cancel immediately
    out_stop = le.update(
      enabled=True, dt=0.05, stopped=False, v_ego=0.5, base_lead_launch=False,
      lead_present=True, lead_radar=True, lead_d_rel=20.5, lead_v_lead=0.0,
      model_end_v_ms=5.0, front_green_go=False, a_e2e=-0.20,
    )
    self.assertFalse(out_stop["rolling_30m_go"])
    self.assertFalse(out_stop["allow_lead_launch"])
    self.assertFalse(le._rolling_active)

    # 3) CarrotNaviV2State: per-item socket disconnect ownership & independent staleness expiry
    class _DummySock:
      def close(self) -> None:
        pass
    st = CarrotNaviV2State()
    sid, _ = st.try_start_session(_DummySock(), "1.0", "192.168.1.50")
    s1, s2 = _DummySock(), _DummySock()
    self.assertTrue(st.register_item_socket(sid, "traffic_signal", s1))
    self.assertTrue(st.ingest_item_update(
      path_kind="json", path_session_id=sid, path_name="traffic_signal", client_ip="192.168.1.50",
      msg={
        "type": "item_update", "protocol_version": PROTOCOL_VERSION, "kind": "json", "name": "traffic_signal",
        "session_id": sid, "stream_handle": CATALOG_HANDLE_BY_KEY[("json", "traffic_signal")],
        "sequence": 1, "present": True,
        "value": {"visible": True, "distance_m": 50, "lights": {"red": {"on": True, "remain_sec": 15}}},
      },
    ))
    self.assertIsNotNone(st.snapshot()["traffic_signal"])
    # Replace socket with s2 -> closing old s1 MUST NOT drop live item
    self.assertTrue(st.register_item_socket(sid, "traffic_signal", s2))
    st.on_item_closed(sid, "traffic_signal", s1)
    self.assertIsNotNone(st.snapshot()["traffic_signal"])
    # Closing active s2 clears item & seq immediately
    st.on_item_closed(sid, "traffic_signal", s2)
    self.assertIsNone(st.snapshot()["traffic_signal"])

    # Per-item staleness expiration while vehicle stays fresh
    self.assertTrue(st.ingest_item_update(
      path_kind="json", path_session_id=sid, path_name="vehicle", client_ip="192.168.1.50",
      msg={
        "type": "item_update", "protocol_version": PROTOCOL_VERSION, "kind": "json", "name": "vehicle",
        "session_id": sid, "stream_handle": CATALOG_HANDLE_BY_KEY[("json", "vehicle")],
        "sequence": 1, "present": True, "value": {"road_name": "경부고속도로"},
      },
    ))
    self.assertTrue(st.ingest_item_update(
      path_kind="json", path_session_id=sid, path_name="speed", client_ip="192.168.1.50",
      msg={
        "type": "item_update", "protocol_version": PROTOCOL_VERSION, "kind": "json", "name": "speed",
        "session_id": sid, "stream_handle": CATALOG_HANDLE_BY_KEY[("json", "speed")],
        "sequence": 1, "present": True, "value": {"road_limit_kph": 100, "section_limit_speed": 100, "section_left_dist": 1200},
      },
    ))
    self.assertTrue(st.ingest_item_update(
      path_kind="json", path_session_id=sid, path_name="traffic_signal", client_ip="192.168.1.50",
      msg={
        "type": "item_update", "protocol_version": PROTOCOL_VERSION, "kind": "json", "name": "traffic_signal",
        "session_id": sid, "stream_handle": CATALOG_HANDLE_BY_KEY[("json", "traffic_signal")],
        "sequence": 1, "present": True,
        "value": {"visible": True, "distance_m": 60, "lights": {"red": {"on": True, "remain_sec": 20}}},
      },
    ))
    t_base = st.snapshot()["last_ts_updated_mono"]
    lv_base = st.snapshot()["last_valid_mono"]
    # +4.0s: traffic_signal expires (>3.5s) while speed stays alive and last_valid_mono does NOT advance
    snap_4 = st.snapshot(now=t_base + 4.0)
    self.assertIsNone(snap_4["traffic_signal"])
    self.assertIsNotNone(snap_4["road_limit"])
    self.assertEqual(snap_4["road_limit"]["road_limit_speed"], 100)
    self.assertEqual(snap_4["last_valid_mono"], lv_base)
    # +10.5s: speed expires (>10.0s), while historical last_valid_mono is preserved so v2_stale_now stays reachable
    snap_11 = st.snapshot(now=t_base + 10.5)
    self.assertEqual(snap_11["last_speed_updated_mono"], 0.0)
    self.assertIsNone(snap_11["road_limit"])
    self.assertEqual(snap_11["last_valid_mono"], lv_base)

    # 4) NaviServer: independent road_limit timeout & bare __new__ lazy init
    srv = nc_mod.NaviServer.__new__(nc_mod.NaviServer)
    srv.lock = threading.Lock()
    srv.active = 0
    srv.remote_addr = None
    srv.rx_packets = 0
    srv.nda_empty_packets = 0
    srv.last_rx_mono = 0.0
    srv.last_remote_ip = ""
    srv.last_error_msg = ""
    srv.last_raw_keys = []
    srv.last_raw_preview = ""
    srv.last_raw_active = None
    srv.last_updated_active = 0.0
    srv.last_valid_data_mono = 0.0
    srv.json_road_limit = None
    srv.json_traffic_signal = None
    srv.last_rl_updated = 0.0
    srv.last_ts_updated = 0.0
    srv.last_updated = 0.0
    srv.carrot_active = 1
    srv.carrot_remote_addr = None
    srv.carrot_last_updated_active = time.monotonic()
    srv.carrot_last_valid_data_mono = 0.0
    srv.carrot_json_road_limit = {"road_limit_speed": 80}
    srv.carrot_json_traffic_signal = None
    srv.carrot_last_rl_updated = time.monotonic() - (nc_mod.NDA_TIMEOUT_S + 1.0)
    srv.carrot_last_ts_updated = 0.0
    srv.carrot_last_updated = time.monotonic()  # refreshed by TBT/TS only
    srv.carrot_tbt = {"active": True, "dir": "left", "dist_m": 100}
    srv.carrot_tbt_updated = time.monotonic()
    # Notice: NO _unknown_nda_logged, NO _cits_rx_log_state, NO nmirror_tbt pre-set!
    self.assertTrue(srv._ingest_nda_json(
      {"active": 1, "traffic_signal": {"isRedLightOn": True, "redLightRemainTime": 10, "distance": 50}, "custom_foo": 1},
      ("192.168.1.60", 3843), sock=None,
    ))
    srv.json_road_limit = {"road_limit_speed": 60}
    srv.last_rl_updated = time.monotonic() - (nc_mod.NDA_TIMEOUT_S + 1.0)
    srv.last_updated = time.monotonic()  # refreshed by traffic_signal
    srv.check()
    self.assertIsNone(srv.json_road_limit)
    self.assertEqual(srv.last_rl_updated, 0.0)
    self.assertIsNone(srv.carrot_json_road_limit)
    self.assertEqual(srv.carrot_last_rl_updated, 0.0)
    self.assertIsNotNone(srv.json_traffic_signal)
    self.assertIsNotNone(srv.carrot_tbt)

    # 5) app.js key guards for Round 19
    base = os.path.dirname(__file__)
    with open(os.path.join(base, "../neokii/web_static/js/app.js"), encoding="utf-8") as f:
      app_js = f.read()
    for token in (
      "hudEpoch: 0",
      "function hasPendingHudSave()",
      "function hasOtherPendingStateSave(",
      "async function _refreshStateGuarded()",
      "if (hasPendingHudSave()) return;",
      "const wasBootOffline = !S.state;",
      "poll._setOnline(true)",
    ):
      self.assertIn(token, app_js)

  def test_pass1_round20_regressions(self) -> None:
    from openpilot.selfdrive.controls.neokii.carrot_navi_v2 import (
      CATALOG_HANDLE_BY_KEY,
      PROTOCOL_VERSION,
      CarrotNaviV2State,
    )

    class _DummySock:
      def close(self) -> None:
        pass

    # 1) snapshot() expiry notifies listeners (clears navRoute) and preserves last_valid_mono for v2_stale_now
    notified: list[list[dict]] = []
    def _on_upd(s: CarrotNaviV2State) -> None:
      notified.append(s.snapshot(notify_on_expire=False)["route_coords"])

    st = CarrotNaviV2State(on_update=_on_upd)
    sid, _ = st.try_start_session(_DummySock(), "1.0", "192.168.1.50")
    self.assertTrue(st.ingest_item_update(
      path_kind="json", path_session_id=sid, path_name="route", client_ip="192.168.1.50",
      msg={
        "type": "item_update", "protocol_version": PROTOCOL_VERSION, "kind": "json", "name": "route",
        "session_id": sid, "stream_handle": CATALOG_HANDLE_BY_KEY[("json", "route")],
        "sequence": 1, "present": True,
        "value": {"polyline": [{"lat": 37.5, "lon": 127.0}, {"lat": 37.501, "lon": 127.001}]},
      },
    ))
    self.assertTrue(len(notified[-1]) == 2)
    lv_before = st.snapshot()["last_valid_mono"]
    self.assertGreater(lv_before, 0.0)
    notify_count_before = len(notified)

    t_exp = lv_before + 10.5
    snap_exp = st.snapshot(now=t_exp)
    self.assertEqual(snap_exp["route_coords"], [])
    self.assertEqual(snap_exp["last_valid_mono"], lv_before)
    self.assertGreater(len(notified), notify_count_before)
    self.assertEqual(notified[-1], [])
    # Verify navi_controller's v2_stale_now formula is reachable!
    v2_last_item_raw = float(snap_exp["last_item_rx_mono"])
    v2_fresh = bool(snap_exp["connected"]) and (v2_last_item_raw > 0.0) and ((t_exp - v2_last_item_raw) <= 10.0)
    v2_stale_now = bool(snap_exp["connected"]) and (snap_exp["last_valid_mono"] > 0.0) and (not v2_fresh)
    self.assertTrue(v2_stale_now)

    # 2) navigation_status & guidance_next 1Hz heartbeats MUST NOT overwrite last_tbt_updated_mono
    st2 = CarrotNaviV2State()
    sid2, _ = st2.try_start_session(_DummySock(), "1.0", "192.168.1.50")
    self.assertTrue(st2.ingest_item_update(
      path_kind="json", path_session_id=sid2, path_name="guidance_current", client_ip="192.168.1.50",
      msg={
        "type": "item_update", "protocol_version": PROTOCOL_VERSION, "kind": "json", "name": "guidance_current",
        "session_id": sid2, "stream_handle": CATALOG_HANDLE_BY_KEY[("json", "guidance_current")],
        "sequence": 1, "present": True, "value": {"turn_type": 12, "distance_m": 500},
      },
    ))
    t_gcur = st2.snapshot()["last_tbt_updated_mono"]
    self.assertGreater(t_gcur, 0.0)
    time.sleep(0.03)
    self.assertTrue(st2.ingest_item_update(
      path_kind="json", path_session_id=sid2, path_name="guidance_next", client_ip="192.168.1.50",
      msg={
        "type": "item_update", "protocol_version": PROTOCOL_VERSION, "kind": "json", "name": "guidance_next",
        "session_id": sid2, "stream_handle": CATALOG_HANDLE_BY_KEY[("json", "guidance_next")],
        "sequence": 1, "present": True, "value": {"turn_type": 13, "distance_m": 250},
      },
    ))
    self.assertTrue(st2.ingest_item_update(
      path_kind="json", path_session_id=sid2, path_name="navigation_status", client_ip="192.168.1.50",
      msg={
        "type": "item_update", "protocol_version": PROTOCOL_VERSION, "kind": "json", "name": "navigation_status",
        "session_id": sid2, "stream_handle": CATALOG_HANDLE_BY_KEY[("json", "navigation_status")],
        "sequence": 1, "present": True, "value": {"guidance_active": True, "off_route": True},
      },
    ))
    self.assertIsNone(st2.snapshot()["tbt"])
    self.assertEqual(st2.snapshot()["last_tbt_updated_mono"], 0.0)
    self.assertTrue(st2.ingest_item_update(
      path_kind="json", path_session_id=sid2, path_name="navigation_status", client_ip="192.168.1.50",
      msg={
        "type": "item_update", "protocol_version": PROTOCOL_VERSION, "kind": "json", "name": "navigation_status",
        "session_id": sid2, "stream_handle": CATALOG_HANDLE_BY_KEY[("json", "navigation_status")],
        "sequence": 2, "present": True, "value": {"guidance_active": True, "off_route": False},
      },
    ))
    self.assertIsNotNone(st2.snapshot()["tbt"])
    self.assertEqual(st2.snapshot()["last_tbt_updated_mono"], t_gcur)

    # 3) app.js key guards for Round 20
    base = os.path.dirname(__file__)
    with open(os.path.join(base, "../neokii/web_static/js/app.js"), encoding="utf-8") as f:
      app_js = f.read()
    for token in (
      "function hasPendingSettingSave()",
      "function _mergePendingRebootParams(",
      "const stillBootOffline = !S.state;",
      "const hudEp = S.hudEpoch;",
      "data-hud-key",
      "let _advisorReqSeq = 0;",
      "const partner = key === 'screenMode' ? 'screenOffOnroad' : 'screenMode';",
      "() => _refreshSettingsView(root)",
    ):
      self.assertIn(token, app_js)


if __name__ == "__main__":
  unittest.main()
