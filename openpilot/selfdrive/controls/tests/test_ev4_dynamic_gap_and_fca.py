#!/usr/bin/env python3
from __future__ import annotations

import json
import os
import sys
import tempfile
import threading
import types
import unittest
from pathlib import Path
from types import SimpleNamespace
from typing import Any
from urllib.request import urlopen

try:
  import openpilot.common.params  # noqa: F401
except OSError:
  _stub = types.ModuleType("openpilot.common.params")

  class _StubParams:
    def get(self, *_args: Any, **_kwargs: Any) -> Any:
      return None

    def get_bool(self, *_args: Any, **_kwargs: Any) -> bool:
      return True

  _stub.Params = _StubParams  # type: ignore[attr-defined]
  sys.modules["openpilot.common.params"] = _stub

from openpilot.selfdrive.controls.neokii.drive_compare import DriveCompareAccumulator, aggregate_compare_logs
from openpilot.selfdrive.controls.neokii.drive_summary import DriveSessionAccumulator, build_tuning_advisor
from openpilot.selfdrive.controls.neokii.ev4_adas_navi import Ev4AdasNaviManager, Ev4ChassisMonitor
from openpilot.selfdrive.controls.neokii.ntune_web import NTuneWebHandler, NTuneWebServer
from openpilot.selfdrive.controls.ntune import NTUNE_SCHEMA


def _default_ntune() -> dict[str, dict[str, float]]:
  return {
    gid: {item["key"]: float(item["default"]) for item in specs}
    for gid, specs in NTUNE_SCHEMA.items()
  }


def _mk_lead(present: bool = False, d_rel: float = 30.0, v_lead: float = 15.0, v_rel: float = 0.0, a_lead: float = 0.0,
             model_prob: float = 0.9, radar: bool = True, a_lead_tau: float = 1.5) -> SimpleNamespace:
  return SimpleNamespace(
    present=present,
    dRel=d_rel,
    vLead=v_lead,
    vRel=v_rel,
    aLeadK=a_lead,
    aLeadTau=a_lead_tau,
    modelProb=model_prob,
    radar=radar,
  )


def _mk_cs(
  *,
  v_ego: float = 15.0,
  a_ego: float = 0.0,
  bars: int = 2,
  brake: bool = False,
  gas: bool = False,
  standstill: bool = False,
  stock_fcw: bool = False,
  stock_aeb: bool = False,
  set_speed_ms: float = 22.2,
  gear: str = "drive",
) -> SimpleNamespace:
  return SimpleNamespace(
    vEgo=v_ego,
    aEgo=a_ego,
    canValid=True,
    steeringAngleDeg=0.0,
    steeringRateDeg=0.0,
    steeringTorque=0.0,
    steeringPressed=False,
    brakePressed=brake,
    gasPressed=gas,
    leftBlinker=False,
    rightBlinker=False,
    standstill=standstill,
    brakeHoldActive=standstill,
    steerFaultTemporary=False,
    steerFaultPermanent=False,
    stockFcw=stock_fcw,
    stockAeb=stock_aeb,
    gearShifter=gear,
    cruiseState=SimpleNamespace(leadDistanceBars=bars, speed=set_speed_ms, enabled=True),
    exState=SimpleNamespace(
      autoHold=1 if standstill else 0,
      navSpeedLimit=0,
      slowingDownAlert=False,
      cruiseMaxSpeed=80.0,
      applyMaxSpeed=80.0,
    ),
  )


class _FakeParams:
  def __init__(self) -> None:
    self._store: dict[str, Any] = {
      "IsOffroad": True,
      "SelectedCar_v2": "Kia EV4 2025",
    }

  def get(self, key: str, return_default: bool = False) -> Any:
    return self._store.get(key)

  def get_bool(self, key: str) -> bool:
    return bool(self._store.get(key, False))

  def put(self, key: str, val: Any) -> None:
    self._store[key] = val

  def put_bool(self, key: str, val: bool) -> None:
    self._store[key] = bool(val)


class TestEv4DynamicGapAndFca(unittest.TestCase):
  def test_ntune_schema_has_dynamic_auto_gap_and_safe_stop_min(self) -> None:
    scc = {item["key"]: item for item in NTUNE_SCHEMA["scc_v3"]}
    self.assertIn("dynamicAutoGap", scc)
    self.assertEqual(scc["dynamicAutoGap"]["default"], 1.0)
    self.assertEqual(scc["dynamicAutoGap"]["kind"], "bool")
    self.assertEqual(scc["stopDistance"]["min"], 3.5)
    self.assertEqual(scc["stopDistance"]["default"], 5.0)

  def test_ev4_fca_alerts_from_161(self) -> None:
    try:
      from opendbc.car.hyundai.carstate import ev4_fca_alerts_from_161
    except Exception as exc:
      self.skipTest(f"opendbc carstate unavailable: {exc}")

    self.assertEqual(ev4_fca_alerts_from_161(None), (False, False))
    self.assertEqual(ev4_fca_alerts_from_161(0), (False, False))
    for code in (1, 2, 3, 4, 5):
      self.assertEqual(ev4_fca_alerts_from_161(code), (True, False))
    for code in (11, 12, 13, 14, 15, 21, 22, 23, 24, 25, 26):
      self.assertEqual(ev4_fca_alerts_from_161(code), (False, True))
    self.assertEqual(ev4_fca_alerts_from_161(33), (False, False))
    # Mask upper bits (only bits 0..5)
    self.assertEqual(ev4_fca_alerts_from_161(0xC0 | 11), (False, True))

  def test_ev4_wiper_0x3d7_decoding_and_hold(self) -> None:
    ch = Ev4ChassisMonitor()
    # All-zero buffer must be rejected
    self.assertFalse(ch.feed_frame(0, 0x3D7, bytes(8), now=10.0))
    self.assertFalse(ch.to_dict(10.1)["wiper_available"])

    # Sweeping: dat[4] bit 2 == 0, non-zero byte present, stage=2
    sweep = bytearray(8)
    sweep[4] = 0x00
    sweep[5] = 2
    self.assertTrue(ch.feed_frame(0, 0x3D7, bytes(sweep), now=10.0))
    d1 = ch.to_dict(10.5)
    self.assertTrue(d1["wiper_available"])
    self.assertTrue(d1["wiper_active"])
    self.assertTrue(d1["wiper_wet_road"])
    self.assertEqual(d1["wiper_stage"], 2)

    # Parked: dat[4] bit 2 == 1 -> wiper_active False, wiper_wet_road stays True for 20s
    parked = bytearray(8)
    parked[4] = 0x04
    parked[5] = 0
    self.assertTrue(ch.feed_frame(0, 0x3D7, bytes(parked), now=15.0))
    d2 = ch.to_dict(15.5)
    self.assertFalse(d2["wiper_active"])
    self.assertTrue(d2["wiper_wet_road"])

    # Feed refresh after 20s hold expiry -> wiper_wet_road clears
    self.assertTrue(ch.feed_frame(0, 0x3D7, bytes(parked), now=31.0))
    d3 = ch.to_dict(31.2)
    self.assertFalse(d3["wiper_active"])
    self.assertFalse(d3["wiper_wet_road"])

    # Manager routing
    mgr = Ev4AdasNaviManager()
    self.assertTrue(mgr.feed_frame(0, 0x3D7, bytes(sweep), now=50.0))
    self.assertTrue(mgr.to_dict(50.1)["chassis"]["wiper_active"])

  def test_dynamic_gap_curves_legacy_and_overrides(self) -> None:
    try:
      import numpy as np
      from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import (
        CRUISE_GAP_BP,
        CRUISE_GAP_V,
        DYN_GAP_STOP_DIST,
        DYN_GAP_T_FOLLOW,
        DYN_GAP_V_BP,
        DynamicGapController,
        LongitudinalMpc,
        PARAM_DIM,
        STOP_DISTANCE,
        compute_dynamic_gap_target,
        read_ev4_dynamic_gap_shm,
      )
    except Exception as exc:
      self.skipTest(f"long_mpc unavailable: {exc}")

    # 1) Legacy fallback matches exact CRUISE_GAP_V * followDistanceFactor and raw stopDistance
    for gap in (1, 2, 3, 4):
      res = compute_dynamic_gap_target(
        v_ego=25.0,
        cruise_gap=gap,
        dynamic_enabled=False,
        follow_factor=1.1,
        stop_distance_setting=5.4,
      )
      exp_t = float(np.clip(float(np.interp(float(gap), CRUISE_GAP_BP, CRUISE_GAP_V)) * 1.1, 0.8, 3.0))
      self.assertFalse(res["enabled"])
      self.assertAlmostEqual(res["eff_t_follow"], exp_t, places=3)
      self.assertAlmostEqual(res["eff_stop_dist"], 5.4, places=2)

    # 2) Dynamic curves monotonic across speed & GAP 1..4, exact stop targets at stopDistance=5.0
    for gap in (1, 2, 3, 4):
      vals = [compute_dynamic_gap_target(v, gap, True, stop_distance_setting=5.0)["eff_t_follow"] for v in DYN_GAP_V_BP]
      self.assertEqual(vals, sorted(vals))
      self.assertAlmostEqual(vals[0], DYN_GAP_T_FOLLOW[gap][0], places=3)
      self.assertAlmostEqual(vals[-1], DYN_GAP_T_FOLLOW[gap][-1], places=3)
      s_stop = compute_dynamic_gap_target(0.0, gap, True, stop_distance_setting=5.0)["eff_stop_dist"]
      self.assertAlmostEqual(s_stop, DYN_GAP_STOP_DIST[gap], places=2)
      # User slider offset shifts base stop distance cleanly (+0.4m)
      s_off = compute_dynamic_gap_target(0.0, gap, True, stop_distance_setting=5.4)["eff_stop_dist"]
      self.assertAlmostEqual(s_off, DYN_GAP_STOP_DIST[gap] + 0.4, places=2)

    # 3) Emergency boost: lead1 hard braking + lead2 anticipatory decel capped <= 0.45s
    l1_hard = _mk_lead(present=True, d_rel=30.0, v_lead=20.0, v_rel=-5.0, a_lead=-3.5)
    l2_hard = _mk_lead(present=True, d_rel=55.0, v_lead=18.0, v_rel=-6.0, a_lead=-3.8)
    em = compute_dynamic_gap_target(25.0, 2, True, lead_one=l1_hard, lead_two=l2_hard)
    self.assertGreater(em["lead1_boost_s"], 0.25)
    self.assertGreater(em["lead2_boost_s"], 0.15)
    self.assertAlmostEqual(em["emergency_boost_s"], 0.45, places=3)
    self.assertGreater(em["approach_pad_m"], 0.65)
    self.assertLessEqual(em["approach_pad_m"], 0.80)

    # Approach pad fades cleanly to 0 below 2.0 m/s
    em_slow = compute_dynamic_gap_target(1.5, 2, True, lead_one=l1_hard)
    self.assertEqual(em_slow["approach_pad_m"], 0.0)

    # 4) Weather/wiper (+0.25s) & icy/slip (+0.35s)
    w_rain = compute_dynamic_gap_target(20.0, 2, True, ev4_shm={"chassis": {"wiper_wet_road": True}})
    self.assertEqual(w_rain["weather_reason"], "rain_wiper")
    self.assertAlmostEqual(w_rain["weather_boost_s"], 0.25, places=3)

    w_icy = compute_dynamic_gap_target(20.0, 2, True, ev4_shm={"chassis": {"slip_active": True, "wiper_active": True}})
    self.assertEqual(w_icy["weather_reason"], "icy_slip")
    self.assertAlmostEqual(w_icy["weather_boost_s"], 0.35, places=3)

    # 5) Asymmetric slew rate & instant GAP snap + SHM round-trip
    ctrl = DynamicGapController()
    s0 = ctrl.update(v_ego=20.0, cruise_gap=2, dynamic_enabled=True, dt=0.05, reset=True)
    # Emergency rise rate = 0.60 s/s -> 0.03s per 50ms tick
    s1 = ctrl.update(v_ego=20.0, cruise_gap=2, dynamic_enabled=True, lead_one=l1_hard, dt=0.05)
    self.assertAlmostEqual(s1["eff_t_follow"] - s0["eff_t_follow"], 0.03, places=3)
    # Instant snap on explicit GAP button change (2 -> 1)
    s2 = ctrl.update(v_ego=20.0, cruise_gap=1, dynamic_enabled=True, dt=0.05)
    self.assertAlmostEqual(s2["eff_t_follow"], s2["target_t_follow"], places=3)
    with tempfile.TemporaryDirectory() as td:
      shm_p = os.path.join(td, "ev4_dynamic_gap.json")
      self.assertTrue(ctrl.maybe_write_shm(now=100.0, min_interval=0.2, shm_path=shm_p))
      self.assertFalse(ctrl.maybe_write_shm(now=100.1, min_interval=0.2, shm_path=shm_p))
      # Normal fresh read
      loaded = read_ev4_dynamic_gap_shm(max_age_s=2.0, shm_path=shm_p, now_mono=100.2)
      self.assertIsNotNone(loaded)
      self.assertEqual(loaded["gap"], 1)  # type: ignore[index]
      # 1ms round-up negative-age tolerance accepted
      self.assertIsNotNone(read_ev4_dynamic_gap_shm(max_age_s=2.0, shm_path=shm_p, now_mono=99.999))
      # Stale mono MUST return None even when wall timestamp is fresh (no NTP resurrection)
      self.assertIsNone(read_ev4_dynamic_gap_shm(max_age_s=2.0, shm_path=shm_p, now_mono=110.0))

    # 6) LongitudinalMpc honors t_follow_override & stop_distance_override with PARAM_DIM == 6
    self.assertEqual(PARAM_DIM, 6)
    mpc = LongitudinalMpc()
    mpc.set_cur_state(10.0, 0.0)
    rs = SimpleNamespace(leadOne=_mk_lead(present=True, d_rel=20.0, v_lead=10.0, v_rel=0.0), leadTwo=_mk_lead(present=False))
    cs = _mk_cs(v_ego=10.0, bars=2)
    mpc.update(None, rs, carstate=cs, t_follow_override=1.85, stop_distance_override=4.2)
    self.assertTrue(np.allclose(mpc.params[:, 4], 1.85))
    obs_42 = float(mpc.params[0, 2])
    mpc.update(None, rs, carstate=cs, t_follow_override=0.90, stop_distance_override=5.2)
    self.assertTrue(np.allclose(mpc.params[:, 4], 0.90))
    obs_52 = float(mpc.params[0, 2])
    # Obstacle shifts by -(5.2 - 4.2) = -1.0m
    self.assertAlmostEqual(obs_42 - obs_52, 1.0, places=3)
    self.assertAlmostEqual(STOP_DISTANCE, 6.0, places=2)

  def test_drive_summary_gap_feedback_fca_and_advisor(self) -> None:
    acc = DriveSessionAccumulator(started_ts=1798780000.0, car="Kia EV4 2025")
    cc = SimpleNamespace(enabled=True, latActive=True, longActive=True, actuators=SimpleNamespace(accel=0.0))
    rs_close = SimpleNamespace(leadOne=SimpleNamespace(present=True, dRel=16.0, vRel=-1.0, radar=True))
    rs_stop_1 = SimpleNamespace(leadOne=SimpleNamespace(present=True, dRel=3.8, vRel=0.0, radar=True))
    rs_stop_2 = SimpleNamespace(leadOne=SimpleNamespace(present=True, dRel=4.4, vRel=0.0, radar=True))

    # GAP 1: 40s city driving + 2 clean stops at 3.8m + 1 stockFcw -> verdict "too_close"
    for i in range(400):
      acc.feed(
        0.1,
        car_state=_mk_cs(v_ego=12.0, bars=1, stock_fcw=(i == 200)),
        car_control=cc,
        radar_state=rs_close,
        dynamic_gap_status={"enabled": True, "gap": 1, "eff_t_follow": 0.95, "eff_stop_dist": 3.8, "emergency_boost_s": 0.0, "weather_boost_s": 0.0},
      )
    for _ in range(2):
      acc.feed(0.1, car_state=_mk_cs(v_ego=4.0, bars=1), car_control=cc, radar_state=rs_stop_1)
      acc.feed(0.1, car_state=_mk_cs(v_ego=0.0, bars=1, standstill=True), car_control=cc, radar_state=rs_stop_1)

    # GAP 2: 40s highway driving + 2 clean stops at 4.4m -> verdict "good"
    for _ in range(400):
      acc.feed(
        0.1,
        car_state=_mk_cs(v_ego=25.0, bars=2),
        car_control=cc,
        radar_state=SimpleNamespace(leadOne=SimpleNamespace(present=True, dRel=45.0, vRel=0.0, radar=True)),
        dynamic_gap_status={"enabled": True, "gap": 2, "eff_t_follow": 1.65, "eff_stop_dist": 4.4, "emergency_boost_s": 0.0, "weather_boost_s": 0.0},
      )
    for _ in range(2):
      acc.feed(0.1, car_state=_mk_cs(v_ego=4.0, bars=2), car_control=cc, radar_state=rs_stop_2)
      acc.feed(0.1, car_state=_mk_cs(v_ego=0.0, bars=2, standstill=True), car_control=cc, radar_state=rs_stop_2)

    # GAP 3: 40s city driving with 2 gas overrides behind lead -> verdict "too_far"
    for i in range(400):
      gas_now = i in (50, 200)
      acc.feed(
        0.1,
        car_state=_mk_cs(v_ego=10.0, bars=3, gas=gas_now),
        car_control=cc,
        radar_state=rs_close,
        dynamic_gap_status={"enabled": True, "gap": 3, "eff_t_follow": 1.25, "eff_stop_dist": 5.0, "emergency_boost_s": 0.0, "weather_boost_s": 0.0},
      )

    rep = acc.to_dict(live=False)
    gf = rep["gap_feedback"]
    self.assertTrue(gf["dynamic_auto_gap_active"])
    self.assertEqual(gf["by_gap"]["1"]["verdict"], "too_close")
    self.assertEqual(gf["by_gap"]["1"]["stop_count"], 2)
    self.assertAlmostEqual(gf["by_gap"]["1"]["stop_d_median_m"], 3.8, places=2)
    self.assertEqual(gf["by_gap"]["2"]["verdict"], "good")
    self.assertAlmostEqual(gf["by_gap"]["2"]["stop_d_median_m"], 4.4, places=2)
    self.assertEqual(gf["by_gap"]["3"]["verdict"], "too_far")
    self.assertEqual(rep["fca_aeb"]["stock_fcw_count"], 1)
    self.assertEqual(rep["fca_aeb"]["stock_fcw_engaged_count"], 1)

    # Advisor with dynamicAutoGap ON does NOT bloat stopDistance when clean stops are 3.8m / 4.4m
    ntune = _default_ntune()
    clean_rep = json.loads(json.dumps(rep))
    clean_rep["fca_aeb"]["stock_fcw_count"] = 0
    clean_rep["fca_aeb"]["stock_fcw_engaged_count"] = 0
    clean_rep["gap_feedback"]["by_gap"]["1"]["stock_fcw_count"] = 0
    adv_clean = build_tuning_advisor([clean_rep], ntune)
    self.assertNotIn("scc_v3:stopDistance", {r["id"] for r in adv_clean["recommendations"]})

    # Advisor DOES recommend followDistanceFactor bump on engaged stockAeb
    aeb_rep = json.loads(json.dumps(clean_rep))
    aeb_rep["fca_aeb"]["stock_aeb_count"] = 1
    aeb_rep["fca_aeb"]["stock_aeb_engaged_count"] = 1
    adv_aeb = build_tuning_advisor([aeb_rep], ntune)
    by_id = {r["id"]: r for r in adv_aeb["recommendations"]}
    self.assertIn("scc_v3:followDistanceFactor", by_id)
    self.assertEqual(by_id["scc_v3:followDistanceFactor"]["recommended"], 1.05)

  def test_rr_pass1_fixes_telemetry_edge_cases(self) -> None:
    from unittest.mock import patch

    # 1) Stale SHM expiry clears _dyn_gap_last; gas filters exclude launch/blinker & include highway >45m
    acc = DriveSessionAccumulator(started_ts=1798782000.0, car="Kia EV4 2025")
    cc_on = SimpleNamespace(enabled=True, latActive=True, longActive=True, actuators=SimpleNamespace(accel=0.0))
    cc_off = SimpleNamespace(enabled=False, latActive=False, longActive=False, actuators=SimpleNamespace(accel=0.0))

    acc.feed(
      0.1,
      car_state=_mk_cs(v_ego=15.0, bars=2),
      car_control=cc_on,
      dynamic_gap_status={"enabled": True, "gap": 2, "eff_t_follow": 1.1, "eff_stop_dist": 4.4, "emergency_boost_s": 0.0, "weather_boost_s": 0.0},
    )
    self.assertIsNotNone(acc._dyn_gap_last)
    with patch("openpilot.selfdrive.controls.neokii.drive_summary.read_ev4_dynamic_gap_shm", return_value=None):
      for _ in range(4):
        acc.feed(0.1, car_state=_mk_cs(v_ego=15.0, bars=2), car_control=cc_on)
    self.assertIsNone(acc._dyn_gap_last)

    # Red-light launch (<10 kph) gas press -> NOT counted as gas_lead_override
    cs_launch = _mk_cs(v_ego=1.5, bars=4, gas=True, set_speed_ms=27.8)
    acc.feed(0.1, car_state=cs_launch, car_control=cc_on, radar_state=SimpleNamespace(leadOne=SimpleNamespace(present=True, dRel=10.0, vRel=0.0, radar=True)))
    acc.feed(0.1, car_state=_mk_cs(v_ego=5.0, bars=4, gas=False, set_speed_ms=27.8), car_control=cc_on)

    # Blinker overtake gas press -> NOT counted as gas_lead_override
    cs_blink = _mk_cs(v_ego=20.0, bars=4, gas=True, set_speed_ms=27.8)
    cs_blink.leftBlinker = True
    acc.feed(0.1, car_state=cs_blink, car_control=cc_on, radar_state=SimpleNamespace(leadOne=SimpleNamespace(present=True, dRel=25.0, vRel=-1.0, radar=True)))
    acc.feed(0.1, car_state=_mk_cs(v_ego=20.0, bars=4, gas=False, set_speed_ms=27.8), car_control=cc_on)

    # Highway 100 kph (27.8 m/s) gas press with lead at 60m -> COUNTED (max(45, 27.8*3=83.4m))
    acc.feed(0.1, car_state=_mk_cs(v_ego=27.8, bars=4, gas=True, set_speed_ms=30.6), car_control=cc_on,
             radar_state=SimpleNamespace(leadOne=SimpleNamespace(present=True, dRel=60.0, vRel=-0.5, radar=True)))
    acc.feed(0.1, car_state=_mk_cs(v_ego=28.0, bars=4, gas=False, set_speed_ms=30.6), car_control=cc_on)

    self.assertEqual(acc.gap_buckets[4].bands["all"].gas_override_count, 3)
    self.assertEqual(acc.gap_buckets[4].bands["all"].gas_lead_override_count, 1)

    # 2) Manual i-Pedal/regen stop (longActive=False, brake=False, brakeHoldActive=True) -> driver_brake_stops, NOT auto stop
    acc.feed(0.1, car_state=_mk_cs(v_ego=4.0, bars=1, brake=False, standstill=False), car_control=cc_off,
             radar_state=SimpleNamespace(leadOne=SimpleNamespace(present=True, dRel=2.2, vRel=0.0, radar=True)))
    cs_ipedal_stop = _mk_cs(v_ego=0.0, bars=1, brake=False, standstill=True)
    acc.feed(0.1, car_state=cs_ipedal_stop, car_control=cc_off,
             radar_state=SimpleNamespace(leadOne=SimpleNamespace(present=True, dRel=2.2, vRel=0.0, radar=True)))
    self.assertEqual(acc.auto_stop_count, 0)
    self.assertEqual(acc.driver_brake_stop_count, 1)
    self.assertEqual(len(acc.gap_buckets[1].auto_stop_dists), 0)
    self.assertEqual(len(acc.gap_buckets[1].driver_brake_stop_dists), 1)

    # 3) build_diagnostics threshold uses auto_stop_dist_min (3.6m OK under dyn_gap, <3.4m warns)
    acc.auto_stop_dist_min = 3.6
    self.assertFalse(any("자동정차 거리 가까움" in h for h in acc.build_diagnostics()))
    acc.auto_stop_dist_min = 3.2
    self.assertTrue(any("자동정차 거리 가까움" in h for h in acc.build_diagnostics()))

    # 4) thw_s exported and used for exact multi-drive weighting in build_tuning_advisor
    rep1 = acc.to_dict(live=False)
    self.assertIn("thw_s", rep1["gap_feedback"]["by_gap"]["2"])
    t_a = {
      "schema_version": 1, "id": "t1", "filename": "drive_20270102_010000.json",
      "meta": {"duration_s": 120.0, "distance_km": 2.0, "engaged_s": 100.0},
      "gap_feedback": {"by_gap": {"2": {"active_s": 100.0, "lead_s": 100.0, "thw_s": 10.0, "thw_avg_s": 2.0}}},
    }
    t_b = {
      "schema_version": 1, "id": "t2", "filename": "drive_20270102_020000.json",
      "meta": {"duration_s": 120.0, "distance_km": 2.0, "engaged_s": 100.0},
      "gap_feedback": {"by_gap": {"2": {"active_s": 100.0, "lead_s": 10.0, "thw_s": 10.0, "thw_avg_s": 1.0}}},
    }
    adv_thw = build_tuning_advisor([t_a, t_b], _default_ntune())
    self.assertAlmostEqual(adv_thw["gap_feedback"]["2"]["thw_avg_s"], 1.5, places=2)

    # 5) DriveCompareAccumulator ignores reverse-gear stops and attributes pre-stop braked stop to manual_shadow
    cmp_acc = DriveCompareAccumulator(started_ts=1798783000.0, car="KIA_EV4")
    rs_obs = SimpleNamespace(leadOne=SimpleNamespace(present=True, dRel=3.0, vRel=0.0))
    cmp_acc.feed(0.1, car_state=_mk_cs(v_ego=3.0, bars=1, gear="reverse"), car_control=SimpleNamespace(latActive=False, longActive=False), radar_state=rs_obs)
    cmp_acc.feed(0.1, car_state=_mk_cs(v_ego=0.0, bars=1, gear="reverse", standstill=True), car_control=SimpleNamespace(latActive=False, longActive=False), radar_state=rs_obs)
    # Forward moving -> pre-stop brake pressed -> brake released at standstill while longActive=True -> manual_shadow!
    cmp_acc.feed(0.1, car_state=_mk_cs(v_ego=5.0, bars=1, gear="drive"), car_control=SimpleNamespace(latActive=True, longActive=True), radar_state=rs_obs)
    cmp_acc.feed(0.1, car_state=_mk_cs(v_ego=2.5, bars=1, gear="drive", brake=True), car_control=SimpleNamespace(latActive=True, longActive=True), radar_state=rs_obs)
    cmp_acc.feed(0.1, car_state=_mk_cs(v_ego=0.0, bars=1, gear="drive", brake=False, standstill=True), car_control=SimpleNamespace(latActive=True, longActive=True), radar_state=rs_obs)
    cmp_rep = cmp_acc.to_dict(ended_ts=1798783020.0, live=False)
    self.assertEqual(cmp_rep["gap_compare"]["gap_1"]["stop_dist_m"]["samples"], 0)
    self.assertEqual(cmp_rep["gap_compare"]["manual_shadow"]["stop_dist_m"]["samples"], 1)
    self.assertAlmostEqual(cmp_rep["gap_compare"]["manual_shadow"]["stop_dist_m"]["mean"], 3.0, places=2)

  def test_drive_compare_gap_and_fca_and_web_api(self) -> None:
    acc = DriveCompareAccumulator(started_ts=1798781000.0, car="KIA_EV4")
    rs_move = SimpleNamespace(leadOne=SimpleNamespace(present=True, dRel=30.0, vRel=-1.0))
    rs_stop_m = SimpleNamespace(leadOne=SimpleNamespace(present=True, dRel=4.4, vRel=0.0))
    rs_stop_1 = SimpleNamespace(leadOne=SimpleNamespace(present=True, dRel=3.8, vRel=0.0))

    # Manual shadow headway + 2 stops at 4.4m (>=15s total so aggregate_compare_logs includes the trip)
    for _ in range(100):
      acc.feed(0.1, car_state=_mk_cs(v_ego=15.0, bars=2), car_control=SimpleNamespace(latActive=False, longActive=False), radar_state=rs_move)
    for _ in range(2):
      acc.feed(0.1, car_state=_mk_cs(v_ego=4.0, bars=2), car_control=SimpleNamespace(latActive=False, longActive=False), radar_state=rs_stop_m)
      acc.feed(0.1, car_state=_mk_cs(v_ego=0.0, bars=2, standstill=True), car_control=SimpleNamespace(latActive=False, longActive=False), radar_state=rs_stop_m)

    # GAP 1 engaged headway + 1 stop at 3.8m + 1 stock_aeb
    for i in range(80):
      acc.feed(0.1, car_state=_mk_cs(v_ego=15.0, bars=1, stock_aeb=(i == 10)), car_control=SimpleNamespace(latActive=True, longActive=True), radar_state=rs_move)
    acc.feed(0.1, car_state=_mk_cs(v_ego=4.0, bars=1), car_control=SimpleNamespace(latActive=True, longActive=True), radar_state=rs_stop_1)
    acc.feed(0.1, car_state=_mk_cs(v_ego=0.0, bars=1, standstill=True), car_control=SimpleNamespace(latActive=True, longActive=True), radar_state=rs_stop_1)

    rep = acc.to_dict(ended_ts=1798781020.0, live=False)
    self.assertEqual(rep["event_counts"]["stock_aeb"], 1)
    self.assertAlmostEqual(rep["gap_compare"]["manual_shadow"]["stop_dist_m"]["mean"], 4.4, places=2)
    self.assertAlmostEqual(rep["gap_compare"]["gap_1"]["stop_dist_m"]["mean"], 3.8, places=2)
    self.assertTrue(any("FCA/AEB" in s for s in rep["dev_insights"]))
    self.assertTrue(any("정차거리 비교" in s for s in rep["dev_insights"]))

    agg = aggregate_compare_logs([rep])
    self.assertAlmostEqual(agg["gap_compare"]["manual_shadow"]["stop_dist_m"]["mean"], 4.4, places=2)
    self.assertAlmostEqual(agg["gap_compare"]["gap_1"]["stop_dist_m"]["mean"], 3.8, places=2)

    with tempfile.TemporaryDirectory() as td:
      conf_dir = Path(td) / "ntune"
      sdir = conf_dir / "drive_summaries"
      sdir.mkdir(parents=True, exist_ok=True)
      sample = {
        "schema_version": 1,
        "id": "drive_20270102_090000",
        "filename": "drive_20270102_090000.json",
        "meta": {"duration_s": 120.0, "distance_km": 2.0, "car": "Kia EV4 2025"},
        "gap_feedback": {"dynamic_auto_gap_active": True, "by_gap": {"1": {"verdict": "good"}}},
        "fca_aeb": {"stock_fcw_count": 0, "stock_aeb_count": 0, "events": []},
      }
      (sdir / "drive_20270102_090000.json").write_text(json.dumps(sample), encoding="utf-8")

      server = NTuneWebServer(
        ("127.0.0.1", 0),
        NTuneWebHandler,
        conf_path=str(conf_dir),
        params=_FakeParams(),
        repo_path=str(td),
        start_collector=False,
      )
      th = threading.Thread(target=server.serve_forever, daemon=True)
      th.start()
      try:
        port = server.server_address[1]
        with urlopen(f"http://127.0.0.1:{port}/api/dynamic_gap", timeout=5) as resp:
          self.assertEqual(resp.status, 200)
          data = json.loads(resp.read().decode("utf-8"))
        self.assertTrue(data["ok"])
        self.assertEqual(data["latest_summary_name"], "drive_20270102_090000.json")
        self.assertEqual(data["latest_gap_feedback"]["by_gap"]["1"]["verdict"], "good")
      finally:
        server.shutdown()
        server.server_close()


if __name__ == "__main__":
  unittest.main()
