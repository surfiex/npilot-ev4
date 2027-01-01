from __future__ import annotations

import json
import os
import sys
import tempfile
import threading
import types
import unittest
from types import SimpleNamespace
from typing import Any
from urllib.request import Request, urlopen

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

from openpilot.selfdrive.controls.neokii.drive_compare import (
  DriveCompareAccumulator,
  aggregate_compare_logs,
  atomic_write_compare_log,
  delete_compare_log,
  get_compare_dir,
  list_compare_logs,
  prune_compare_logs,
  read_compare_log,
  validate_compare_name,
)
from openpilot.selfdrive.controls.neokii.drive_summary import DriveSessionAccumulator, DriveSummaryCollector
from openpilot.selfdrive.controls.neokii.ntune_web import NTuneWebHandler, NTuneWebServer


def _mk_cs(
  *,
  v_ego: float = 20.0,
  a_ego: float = 0.0,
  steer_deg: float = 0.0,
  steer_rate: float = 0.0,
  steer_tq: float = 10.0,
  steer_pressed: bool = False,
  gas_pressed: bool = False,
  brake_pressed: bool = False,
  left_blink: bool = False,
  right_blink: bool = False,
  gear: str = "drive",
) -> SimpleNamespace:
  return SimpleNamespace(
    vEgo=v_ego,
    aEgo=a_ego,
    steeringAngleDeg=steer_deg,
    steeringRateDeg=steer_rate,
    steeringTorque=steer_tq,
    steeringPressed=steer_pressed,
    gasPressed=gas_pressed,
    brakePressed=brake_pressed,
    leftBlinker=left_blink,
    rightBlinker=right_blink,
    gearShifter=gear,
  )


def _mk_model(
  *,
  curv: float = 0.0,
  accel: float = 0.0,
  lane_shift_cm: float = 0.0,  # +cm = car right of center -> ly + ry = -lane_shift_cm / 50
  desire: str = "none",
) -> SimpleNamespace:
  # Width 3.4m => ly = -1.7 - shift_m, ry = +1.7 - shift_m => -(ly + ry) * 50 = lane_shift_cm
  shift_m = lane_shift_cm / 100.0
  ll = [
    SimpleNamespace(y=[-5.1]),
    SimpleNamespace(y=[-1.7 - shift_m]),
    SimpleNamespace(y=[+1.7 - shift_m]),
    SimpleNamespace(y=[+5.1]),
  ]
  return SimpleNamespace(
    action=SimpleNamespace(desiredCurvature=curv, desiredAcceleration=accel),
    laneLines=ll,
    laneLineProbs=[0.9, 0.9, 0.9, 0.9],
    meta=SimpleNamespace(desire=desire),
  )


def _mk_ctrl(*, curv: float = 0.0, desired_curv: float = 0.0, desired_steer_deg: float = 0.0) -> SimpleNamespace:
  return SimpleNamespace(
    curvature=curv,
    desiredCurvature=desired_curv,
    lateralControlState=SimpleNamespace(
      angleState=SimpleNamespace(steeringAngleDesiredDeg=desired_steer_deg),
    ),
  )


def _mk_radar(*, present: bool = False, d_rel: float = 30.0, v_rel: float = 0.0) -> SimpleNamespace:
  return SimpleNamespace(
    leadOne=SimpleNamespace(status=present, present=present, dRel=d_rel, vRel=v_rel),
  )


class TestEv4DriveCompare(unittest.TestCase):
  def test_three_way_regimes_shadow_metrics_and_events(self) -> None:
    acc = DriveCompareAccumulator(started_ts=1798780000.0, car="KIA_EV4", git_commit="26455a856")

    # 1) 4.0s engaged_ai: straight centered (-2 cm), steady lead at 36 m (headway 1.8s)
    for _ in range(40):
      acc.feed(
        0.1,
        car_state=_mk_cs(v_ego=20.0, a_ego=0.0, steer_deg=0.4),
        controls_state=_mk_ctrl(curv=0.0002, desired_curv=0.0002, desired_steer_deg=0.0),
        car_control=SimpleNamespace(latActive=True, longActive=True),
        model_v2=_mk_model(curv=0.0002, accel=0.0, lane_shift_cm=-2.0),
        long_plan=SimpleNamespace(aTarget=0.0),
        radar_state=_mk_radar(present=True, d_rel=36.0, v_rel=0.0),
      )

    # 2) 1.0s steer_override + gas_override while engaged
    for _ in range(10):
      acc.feed(
        0.1,
        car_state=_mk_cs(v_ego=20.0, a_ego=1.2, steer_deg=8.0, steer_tq=260.0, steer_pressed=True, gas_pressed=True),
        controls_state=_mk_ctrl(curv=0.0040, desired_curv=0.0010, desired_steer_deg=2.0),
        car_control=SimpleNamespace(latActive=True, longActive=True),
        model_v2=_mk_model(curv=0.0010, accel=0.1, lane_shift_cm=+6.0),
        long_plan=SimpleNamespace(aTarget=0.1),
        radar_state=_mk_radar(present=True, d_rel=32.0, v_rel=-1.0),
      )

    # 3) brake_disengage immediately after longActive
    acc.feed(
      0.1,
      car_state=_mk_cs(v_ego=20.0, a_ego=-1.8, brake_pressed=True),
      controls_state=_mk_ctrl(curv=0.0, desired_curv=0.0),
      car_control=SimpleNamespace(latActive=True, longActive=False),
      model_v2=_mk_model(curv=0.0, accel=-0.2, lane_shift_cm=0.0),
      long_plan=SimpleNamespace(aTarget=-1.8),  # reset value ignored in manual_shadow!
      radar_state=_mk_radar(present=True, d_rel=24.0, v_rel=-6.0),
    )

    # 4) 3.0s pure manual_shadow straight shifted +14 cm right, tighter headway (1.2s), no brake
    for _ in range(30):
      acc.feed(
        0.1,
        car_state=_mk_cs(v_ego=20.0, a_ego=0.0, steer_deg=0.5),
        controls_state=_mk_ctrl(curv=0.0001, desired_curv=0.0001),
        car_control=SimpleNamespace(latActive=False, longActive=False),
        model_v2=_mk_model(curv=0.0001, accel=0.0, lane_shift_cm=+14.0),
        long_plan=SimpleNamespace(aTarget=0.0),
        radar_state=_mk_radar(present=True, d_rel=24.0, v_rel=0.0),
      )

    # 5) 1.0s manual_shadow curve divergence (driver curves tighter than shadow AI -> lat_a_diff = 1.6 m/s^2)
    for _ in range(10):
      acc.feed(
        0.1,
        car_state=_mk_cs(v_ego=20.0, a_ego=-1.6, steer_deg=25.0, brake_pressed=True),
        controls_state=_mk_ctrl(curv=0.0060, desired_curv=0.0060),  # desired_curv reset when inactive!
        car_control=SimpleNamespace(latActive=False, longActive=False),
        model_v2=_mk_model(curv=0.0020, accel=-0.1, lane_shift_cm=+12.0),  # pure shadow AI disagrees!
        long_plan=SimpleNamespace(aTarget=-1.6),  # reset value must NOT mask manual_brake_div!
        radar_state=_mk_radar(present=True, d_rel=20.0, v_rel=-5.0),
      )

    # 6) 1.0s manual_shadow low-speed intersection turn divergence
    for _ in range(10):
      acc.feed(
        0.1,
        car_state=_mk_cs(v_ego=6.0, a_ego=1.1, steer_deg=110.0, gas_pressed=True),
        controls_state=_mk_ctrl(curv=0.030, desired_curv=0.030),
        car_control=SimpleNamespace(latActive=False, longActive=False),
        model_v2=_mk_model(curv=0.010, accel=-0.8, desire="turnLeft"),
        long_plan=SimpleNamespace(aTarget=1.1),
      )

    rep = acc.to_dict(ended_ts=1798780010.1, live=False)
    self.assertEqual(rep["schema_version"], 1)
    self.assertAlmostEqual(rep["summary"]["moving_s"], 10.1, places=1)
    self.assertGreater(rep["summary"]["lat_ai_pct"], 35.0)
    self.assertGreater(rep["summary"]["lat_override_pct"], 5.0)
    self.assertGreater(rep["summary"]["lat_manual_pct"], 45.0)

    # Lane center sign & separation: AI ~ -2.0 cm vs Manual ~ +14.0 cm
    ai_lc = rep["lateral_compare"]["engaged_ai"]["lane_center_cm"]
    man_lc = rep["lateral_compare"]["manual_shadow"]["lane_center_cm"]
    self.assertAlmostEqual(ai_lc["mean"], -2.0, places=1)
    self.assertAlmostEqual(man_lc["mean"], +14.0, places=1)

    # Curve tightness positive when driver turns tighter than shadow AI
    man_tight = rep["lateral_compare"]["manual_shadow"]["curve_tightness_rad_m"]
    self.assertGreater(man_tight["mean"], 0.003)

    # Headway: AI 1.8s vs Manual ~1.2s
    self.assertAlmostEqual(rep["longitudinal_compare"]["engaged_ai"]["headway_s"]["mean"], 1.8, places=1)
    self.assertLess(rep["longitudinal_compare"]["manual_shadow"]["headway_s"]["mean"], 1.3)

    # Verify all episode kinds fired cleanly (proving manual_shadow used modelV2, NOT reset long_plan!)
    evc = rep["event_counts"]
    self.assertEqual(evc["steer_override"], 1)
    self.assertEqual(evc["gas_override"], 1)
    self.assertEqual(evc["brake_disengage"], 1)
    self.assertGreaterEqual(evc["manual_lat_div"], 1)
    self.assertGreaterEqual(evc["manual_brake_div"], 1)
    self.assertGreaterEqual(evc["manual_turn_div"], 1)
    self.assertGreaterEqual(evc["manual_accel_div"], 1)
    self.assertTrue(any("직진 차로 위치" in s for s in rep["dev_insights"]))
    self.assertTrue(any("앞차 차간시간" in s for s in rep["dev_insights"]))

  def test_hard_brake_transition_not_double_counted_and_resets_at_standstill(self) -> None:
    acc = DriveCompareAccumulator(started_ts=1798781000.0, car="KIA_EV4")
    # Hard brake starts in engaged_ai, then driver presses brake -> transitions to manual_shadow while still < -2.5
    acc.feed(
      0.1,
      car_state=_mk_cs(v_ego=15.0, a_ego=-3.0, brake_pressed=False),
      car_control=SimpleNamespace(latActive=True, longActive=True),
    )
    acc.feed(
      0.1,
      car_state=_mk_cs(v_ego=14.0, a_ego=-3.1, brake_pressed=True),
      car_control=SimpleNamespace(latActive=True, longActive=False),
    )
    # Come to standstill (resets _prev_hard_brake), then a fresh hard brake later in manual_shadow counts once
    acc.feed(
      0.1,
      car_state=_mk_cs(v_ego=0.0, a_ego=-3.0, brake_pressed=True),
      car_control=SimpleNamespace(latActive=False, longActive=False),
    )
    acc.feed(
      0.1,
      car_state=_mk_cs(v_ego=10.0, a_ego=-2.9, brake_pressed=True),
      car_control=SimpleNamespace(latActive=False, longActive=False),
    )
    rep = acc.to_dict(ended_ts=1798781001.0, live=False)
    self.assertEqual(rep["longitudinal_compare"]["engaged_ai"]["hard_brake_count"], 1)
    self.assertEqual(rep["longitudinal_compare"]["manual_shadow"]["hard_brake_count"], 1)

  def test_storage_validation_pruning_aggregation_and_web_api(self) -> None:
    with tempfile.TemporaryDirectory() as td:
      cdir = get_compare_dir(td)
      # Path traversal rejected
      with self.assertRaises(ValueError):
        validate_compare_name("../evil.json")
      with self.assertRaises(ValueError):
        validate_compare_name("drive_20270101_120000.json")

      # Write 4 compare logs and prune to 3
      logs: list[dict[str, Any]] = []
      for i in range(4):
        acc = DriveCompareAccumulator(started_ts=1798780000.0 + i * 300.0, car="KIA_EV4")
        for _ in range(200):
          acc.feed(
            0.1,
            car_state=_mk_cs(v_ego=20.0),
            controls_state=_mk_ctrl(curv=0.0),
            car_control=SimpleNamespace(latActive=(i % 2 == 0), longActive=(i % 2 == 0)),
            model_v2=_mk_model(curv=0.0, accel=0.0, lane_shift_cm=-1.0 if (i % 2 == 0) else +11.0),
            radar_state=_mk_radar(present=True, d_rel=36.0 if (i % 2 == 0) else 24.0),
          )
        rep = acc.to_dict(ended_ts=1798780020.0 + i * 300.0, live=False)
        atomic_write_compare_log(os.path.join(cdir, rep["filename"]), rep)
        logs.append(rep)

      removed = prune_compare_logs(cdir, max_keep=3)
      self.assertEqual(removed, 1)
      listed = list_compare_logs(cdir)
      self.assertEqual(len(listed), 3)
      loaded = [read_compare_log(cdir, x["name"]) for x in listed]
      agg = aggregate_compare_logs(loaded, max_trips=10)
      self.assertEqual(agg["trips_analyzed"], 3)
      self.assertAlmostEqual(agg["summary"]["moving_s"], 60.0, places=1)
      self.assertAlmostEqual(agg["lateral_compare"]["engaged_ai"]["lane_center_cm"]["mean"], -1.0, places=1)
      self.assertAlmostEqual(agg["lateral_compare"]["manual_shadow"]["lane_center_cm"]["mean"], +11.0, places=1)

      # Test paired flush in DriveSummaryCollector + all /api/drive_compare* HTTP routes
      srv = NTuneWebServer(("127.0.0.1", 0), NTuneWebHandler, conf_path=td, start_collector=False)
      th = threading.Thread(target=srv.serve_forever, daemon=True)
      th.start()
      base = f"http://127.0.0.1:{srv.bind_port}"
      try:
        # Attach live summary & compare sessions and verify paired snapshot
        live_s = DriveSessionAccumulator(started_ts=1798785000.0, car="KIA_EV4")
        live_s.duration_s = 25.0
        live_c = DriveCompareAccumulator(started_ts=1798785000.0, car="KIA_EV4")
        for _ in range(25):
          live_c.feed(
            1.0,
            car_state=_mk_cs(v_ego=15.0),
            controls_state=_mk_ctrl(),
            car_control=SimpleNamespace(latActive=True, longActive=True),
            model_v2=_mk_model(lane_shift_cm=0.5),
          )
        srv.summary_collector.attach_session_for_test(live_s)
        srv.summary_collector.attach_compare_for_test(live_c)

        with urlopen(f"{base}/api/drive_compare") as r:
          d_list = json.loads(r.read().decode())
        self.assertTrue(d_list["ok"])
        self.assertTrue(d_list["live_active"])
        self.assertEqual(len(d_list["logs"]), 3)

        req_snap = Request(f"{base}/api/drive_compare/snapshot", data=b"{}", headers={"Content-Type": "application/json"}, method="POST")
        with urlopen(req_snap) as r:
          d_snap = json.loads(r.read().decode())
        self.assertTrue(d_snap["ok"])
        snap_name = d_snap["name"]

        with urlopen(f"{base}/api/drive_compare/latest") as r:
          d_latest = json.loads(r.read().decode())
        self.assertEqual(d_latest["filename"], snap_name)

        with urlopen(f"{base}/api/drive_compare/item?name={snap_name}") as r:
          d_item = json.loads(r.read().decode())
        self.assertEqual(d_item["filename"], snap_name)

        with urlopen(f"{base}/api/drive_compare/aggregate?max_trips=10") as r:
          d_agg = json.loads(r.read().decode())
        self.assertTrue(d_agg["ok"])
        self.assertEqual(d_agg["trips_analyzed"], 4)

        req_del = Request(
          f"{base}/api/drive_compare/delete",
          data=json.dumps({"name": snap_name}).encode(),
          headers={"Content-Type": "application/json"},
          method="POST",
        )
        with urlopen(req_del) as r:
          d_del = json.loads(r.read().decode())
        self.assertTrue(d_del["ok"])
        self.assertFalse(delete_compare_log(cdir, snap_name))
      finally:
        srv.shutdown()
        srv.server_close()


if __name__ == "__main__":
  unittest.main()
