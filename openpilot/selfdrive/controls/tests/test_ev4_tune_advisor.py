from __future__ import annotations

import json
import sys
import threading
import types
import urllib.request
from pathlib import Path
from typing import Any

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

from openpilot.selfdrive.controls.neokii.drive_summary import (
  DriveSessionAccumulator,
  DriveSummaryCollector,
  build_tuning_advisor,
)
from openpilot.selfdrive.controls.neokii.ntune_web import NTuneWebHandler, NTuneWebServer
from openpilot.selfdrive.controls.ntune import NTUNE_SCHEMA


def _default_ntune() -> dict[str, dict[str, float]]:
  return {
    gid: {item["key"]: float(item["default"]) for item in specs}
    for gid, specs in NTUNE_SCHEMA.items()
  }


def _make_summary(
  *,
  filename: str = "drive_20261216_100000.json",
  duration_s: float = 600.0,
  distance_km: float = 6.0,
  engaged_s: float = 420.0,
  lat_active_s: float = 420.0,
  long_active_s: float = 420.0,
  low_time_s: float = 80.0,
  low_osc: float = 6.0,
  mid_time_s: float = 140.0,
  mid_osc: float = 8.0,
  high_time_s: float = 200.0,
  high_osc: float = 5.0,
  high_rms: float = 0.6,
  high_mean: float = 0.1,
  sat_pct: float = 2.0,
  straight_bias_deg: float = 0.15,
  steer_overrides: int = 1,
  override_avg_torque: float = 90.0,
  stop_count: int = 4,
  lead_stops: int = 3,
  avg_stop_dist_m: float | None = 5.0,
  min_stop_dist_m: float | None = 4.6,
  avg_pre_stop_jerk: float = 1.2,
  max_pre_stop_jerk: float = 1.8,
  hard_brake_count: int = 0,
  driver_brake_interventions: int = 0,
  decel_err_rms: float = 0.2,
  peak_lat_g: float = 0.18,
  slip_events: int = 0,
  max_slip_pct: float = 0.0,
) -> dict[str, Any]:
  return {
    "schema_version": 1,
    "id": filename.replace(".json", ""),
    "filename": filename,
    "live": False,
    "meta": {
      "duration_s": duration_s,
      "distance_km": distance_km,
      "engaged_s": engaged_s,
      "lat_active_s": lat_active_s,
      "long_active_s": long_active_s,
      "car": "Kia EV4 2025",
      "fault_count": 0,
    },
    "lateral": {
      "bands": {
        "low_0_30": {
          "time_s": low_time_s,
          "angle_err_rms_deg": 0.8,
          "angle_err_mean_deg": 0.0,
          "osc_per_min": low_osc,
          "saturated_pct": sat_pct,
        },
        "mid_30_60": {
          "time_s": mid_time_s,
          "angle_err_rms_deg": 0.7,
          "angle_err_mean_deg": 0.0,
          "osc_per_min": mid_osc,
          "saturated_pct": sat_pct,
        },
        "high_60_plus": {
          "time_s": high_time_s,
          "angle_err_rms_deg": high_rms,
          "angle_err_mean_deg": high_mean,
          "osc_per_min": high_osc,
          "saturated_pct": sat_pct,
        },
      },
      "straight_bias_deg": straight_bias_deg,
      "driver_steer_overrides": steer_overrides,
      "override_avg_torque": override_avg_torque,
      "live_steer_ratio": 14.2,
    },
    "longitudinal": {
      "accel_err_rms": 0.18,
      "decel_err_rms": decel_err_rms,
      "hard_brake_count": hard_brake_count,
      "jerk_spike_count": hard_brake_count,
      "driver_brake_interventions": driver_brake_interventions,
      "driver_gas_interventions": 0,
      "stops": {
        "count": stop_count,
        "lead_stops": lead_stops,
        "avg_stop_dist_m": avg_stop_dist_m,
        "min_stop_dist_m": min_stop_dist_m,
        "avg_pre_stop_jerk": avg_pre_stop_jerk,
        "max_pre_stop_jerk": max_pre_stop_jerk,
      },
    },
    "chassis": {
      "available": True,
      "peak_lat_g": peak_lat_g,
      "slip_events": slip_events,
      "max_slip_pct": max_slip_pct,
    },
  }


def test_advisor_empty_state() -> None:
  res = build_tuning_advisor([], _default_ntune())
  assert res["trips_analyzed"] == 0
  assert res["readiness"]["level"] == "empty"
  assert res["readiness"]["pct"] == 0
  assert res["recommendations"] == []


def test_advisor_healthy_drive_no_recommendations() -> None:
  rep = _make_summary()
  res = build_tuning_advisor([rep], _default_ntune())
  assert res["readiness"]["level"] == "ready"
  assert res["readiness"]["pct"] == 100
  assert res["recommendations"] == []
  assert len(res["checks_ok"]) >= 3


def test_advisor_detects_lateral_and_stop_and_safety_issues() -> None:
  ntune = _default_ntune()
  ntune["common"]["angleMaxTorque"] = 220.0
  ntune["scc_v3"]["ev4SlipCurveGuard"] = 0.0
  ntune["scc_v3"]["comportBrake"] = 2.55

  rep = _make_summary(
    mid_osc=27.5,
    straight_bias_deg=2.4,
    sat_pct=26.0,
    steer_overrides=6,
    override_avg_torque=165.0,
    stop_count=4,
    lead_stops=3,
    avg_stop_dist_m=3.7,
    min_stop_dist_m=3.2,
    avg_pre_stop_jerk=3.0,
    max_pre_stop_jerk=4.4,
    hard_brake_count=4,
    driver_brake_interventions=2,
    decel_err_rms=0.52,
    slip_events=2,
    max_slip_pct=11.5,
  )
  res = build_tuning_advisor([rep], ntune)
  by_id = {r["id"]: r for r in res["recommendations"]}

  assert by_id["common:angleRateScale"]["recommended"] == 0.9
  assert by_id["common:cameraYawTrimDeg"]["recommended"] == 0.1
  assert by_id["scc_v3:curveSpeedFactor"]["recommended"] == 1.15
  assert by_id["common:angleMaxTorque"]["recommended"] == 230.0
  assert by_id["common:angleMinTorque"]["recommended"] == 20.0
  assert by_id["scc_v3:stoppingDecelRate"]["recommended"] == 0.65
  assert by_id["scc_v3:stopDistance"]["recommended"] == 5.5
  assert by_id["scc_v3:comportBrake"]["recommended"] == 2.6
  assert by_id["scc_v3:followDistanceFactor"]["recommended"] == 1.05
  assert by_id["scc_v3:decelTargetFactor"]["recommended"] == 0.96
  assert by_id["scc_v3:ev4SlipCurveGuard"]["recommended"] == 1.0


def test_advisor_respects_clamps_and_suppresses_noop() -> None:
  ntune = _default_ntune()
  ntune["common"]["angleRateScale"] = 0.70  # already at conservative floor
  ntune["scc_v3"]["stoppingDecelRate"] = 0.40  # already at floor
  rep = _make_summary(mid_osc=28.0, avg_pre_stop_jerk=3.1, max_pre_stop_jerk=4.0)
  res = build_tuning_advisor([rep], ntune)
  ids = {r["id"] for r in res["recommendations"]}
  assert "common:angleRateScale" not in ids
  assert "scc_v3:stoppingDecelRate" not in ids


def test_advisor_scope_live_and_dedup() -> None:
  saved = _make_summary(filename="drive_20261216_090000.json", distance_km=4.0, avg_pre_stop_jerk=1.1)
  live = _make_summary(filename="drive_20261216_090000.json", distance_km=1.2, engaged_s=90.0, stop_count=2, avg_pre_stop_jerk=2.6)
  live["live"] = True

  live_only = build_tuning_advisor([saved], _default_ntune(), live_summary=live, scope="live")
  assert live_only["scope"] == "live"
  assert live_only["trips_analyzed"] == 1
  assert live_only["live_included"] is True
  assert live_only["readiness"]["distance_km"] == 1.2
  assert any(r["id"] == "scc_v3:stoppingDecelRate" for r in live_only["recommendations"])

  multi_dedup = build_tuning_advisor([saved], _default_ntune(), live_summary=live, scope="multi")
  assert multi_dedup["trips_analyzed"] == 1  # deduped same filename checkpoint
  assert multi_dedup["live_included"] is True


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


def test_ntune_web_tune_advisor_endpoint(tmp_path: Path) -> None:
  conf_dir = tmp_path / "ntune"
  summary_dir = conf_dir / "drive_summaries"
  summary_dir.mkdir(parents=True, exist_ok=True)
  sample = _make_summary(filename="drive_20261216_120000.json", avg_pre_stop_jerk=2.9, max_pre_stop_jerk=3.8)
  (summary_dir / "drive_20261216_120000.json").write_text(json.dumps(sample), encoding="utf-8")

  server = NTuneWebServer(
    ("127.0.0.1", 0),
    NTuneWebHandler,
    conf_path=str(conf_dir),
    params=_FakeParams(),
    repo_path=str(tmp_path),
    start_collector=False,
  )
  th = threading.Thread(target=server.serve_forever, daemon=True)
  th.start()
  try:
    port = server.server_address[1]
    with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/tune_advisor?scope=multi&max_trips=5", timeout=5) as resp:
      assert resp.status == 200
      data = json.loads(resp.read().decode("utf-8"))
    assert data["ok"] is True
    assert data["trips_analyzed"] == 1
    assert any(r["id"] == "scc_v3:stoppingDecelRate" for r in data["recommendations"])

    with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/tune_advisor?scope=live", timeout=5) as resp:
      assert resp.status == 200
      live_data = json.loads(resp.read().decode("utf-8"))
    assert live_data["ok"] is True
    assert live_data["scope"] == "live"
    assert live_data["trips_analyzed"] == 0
  finally:
    server.shutdown()
    server.server_close()


def test_accumulator_classifies_brake_gas_steer_interventions_and_auto_stops() -> None:
  acc = DriveSessionAccumulator(started_ts=1700000000.0, car="Kia EV4 2025")

  def _step(
    dt: float = 0.1,
    *,
    v_ego: float = 15.0,
    a_ego: float = 0.0,
    brake: bool = False,
    gas: bool = False,
    steer_pressed: bool = False,
    steer_tq: float = 0.0,
    left_blinker: bool = False,
    standstill: bool = False,
    set_speed_ms: float = 22.2,
    lead_present: bool = False,
    lead_d_rel: float = 50.0,
    lead_v_rel: float = 0.0,
    a_target: float = 0.0,
    curv: float = 0.0,
  ) -> None:
    cs = types.SimpleNamespace(
      vEgo=v_ego,
      aEgo=a_ego,
      canValid=True,
      steeringAngleDeg=0.0,
      steeringRateDeg=0.0,
      steeringTorque=steer_tq,
      steeringPressed=steer_pressed,
      brakePressed=brake,
      gasPressed=gas,
      leftBlinker=left_blinker,
      rightBlinker=False,
      standstill=standstill,
      brakeHoldActive=standstill,
      steerFaultTemporary=False,
      steerFaultPermanent=False,
      cruiseState=types.SimpleNamespace(leadDistanceBars=2, speed=set_speed_ms),
      exState=types.SimpleNamespace(autoHold=1 if standstill else 0, navSpeedLimit=0, slowingDownAlert=False, cruiseMaxSpeed=80.0, applyMaxSpeed=80.0),
    )
    cc = types.SimpleNamespace(enabled=True, latActive=True, longActive=True, actuators=types.SimpleNamespace(accel=a_target))
    lp = types.SimpleNamespace(aTarget=a_target)
    rs = types.SimpleNamespace(leadOne=types.SimpleNamespace(present=lead_present, dRel=lead_d_rel, vRel=lead_v_rel, radar=True))
    ctrl = types.SimpleNamespace(curvature=curv, desiredCurvature=curv, lateralControlState=None)
    acc.feed(dt, car_state=cs, controls_state=ctrl, long_plan=lp, radar_state=rs, car_control=cc)

  # 1. Baseline cruising
  for _ in range(5):
    _step(v_ego=15.0)

  # 2. Light hand rest (0.2s, torque 80) -> light_rest (NOT meaningful)
  _step(steer_pressed=True, steer_tq=80.0)
  _step(steer_pressed=True, steer_tq=90.0)
  _step(steer_pressed=False)

  # 3. Blinker lane change steer (0.8s, blinker ON) -> blinker_or_turn (NOT meaningful)
  for _ in range(8):
    _step(steer_pressed=True, steer_tq=180.0, left_blinker=True)
  _step(steer_pressed=False, left_blinker=False)

  # 4. Real straight lane correction (0.8s, torque 190, no blinker) -> lane_correct (meaningful!)
  for _ in range(8):
    _step(steer_pressed=True, steer_tq=190.0, curv=0.0002)
  _step(steer_pressed=False)

  # 5. Routine brake (no lead) -> routine_stop (excluded) + driver-braked stop
  _step(v_ego=2.5, brake=True, lead_present=False)
  _step(v_ego=0.0, brake=True, standstill=True, lead_present=False)
  _step(v_ego=15.0, brake=False, standstill=False)

  # 6. Lead late-decel brake (lead 14m, weak a_target=-0.3) -> lead_late_decel (relevant!)
  _step(v_ego=14.0, brake=True, lead_present=True, lead_d_rel=14.0, lead_v_rel=-3.0, a_target=-0.3)
  _step(v_ego=12.0, brake=False)

  # 7. Slow accel gas press (v=45kph < set=80kph, no lead, a_target=0.1) -> slow_accel (relevant!)
  _step(v_ego=12.5, gas=True, lead_present=False, set_speed_ms=22.2, a_target=0.1)
  _step(v_ego=14.0, gas=False)

  # 8. Pure comma 4 auto-stop behind lead at 4.8m (no driver brake!)
  _step(v_ego=2.5, brake=False, lead_present=True, lead_d_rel=6.0)
  _step(v_ego=0.0, brake=False, standstill=True, lead_present=True, lead_d_rel=4.8)

  rep = acc.to_dict(live=False)
  causes = rep["intervention_causes"]
  assert causes.get("light_rest") == 1
  assert causes.get("blinker_or_turn") == 1
  assert causes.get("lane_correct") == 1
  assert causes.get("routine_stop") == 1
  assert causes.get("lead_late_decel") == 1
  assert causes.get("slow_accel") == 1

  assert rep["lateral"]["driver_steer_overrides"] == 3
  assert rep["lateral"]["steer_meaningful_overrides"] == 1

  st = rep["longitudinal"]["stops"]
  assert st["count"] == 2
  assert st["auto_count"] == 1
  assert st["driver_brake_stops"] == 1
  assert st["auto_lead_stops"] == 1
  assert st["auto_avg_stop_dist_m"] == 4.8


def test_advisor_excludes_routine_interventions_and_driver_braked_stops() -> None:
  ntune = _default_ntune()
  ntune["scc_v3"]["comportBrake"] = 2.50
  rep = _make_summary(
    distance_km=5.0,
    steer_overrides=25,  # raw hand rests
    driver_brake_interventions=6,  # all routine stops
    hard_brake_count=0,
    stop_count=4,
    lead_stops=4,
    avg_stop_dist_m=3.2,
    min_stop_dist_m=2.9,
    avg_pre_stop_jerk=3.5,
    max_pre_stop_jerk=4.2,
  )
  # Mark all steer overrides as light rests, all brakes as routine stops, and all stops as driver-braked
  rep["lateral"]["steer_meaningful_overrides"] = 0
  rep["lateral"]["steer_meaningful_avg_torque"] = 0.0
  rep["longitudinal"]["stops"]["auto_count"] = 0
  rep["longitudinal"]["stops"]["auto_lead_stops"] = 0
  rep["longitudinal"]["stops"]["driver_brake_stops"] = 4
  rep["intervention_causes"] = {"light_rest": 25, "routine_stop": 6}

  res = build_tuning_advisor([rep], ntune)
  ids = {r["id"] for r in res["recommendations"]}
  assert "common:angleMinTorque" not in ids
  assert "scc_v3:comportBrake" not in ids
  assert "scc_v3:stopDistance" not in ids
  assert "scc_v3:stoppingDecelRate" not in ids
  assert res["intervention_summary"]["tuning_relevant_total"] == 0
  assert res["intervention_summary"]["routine_excluded_total"] == 35  # 25 + 6 + 4 driver-braked stops


def test_advisor_recommends_accel_target_on_slow_accel_gas() -> None:
  ntune = _default_ntune()
  rep = _make_summary(distance_km=5.0)
  rep["intervention_causes"] = {"slow_accel": 4}
  res = build_tuning_advisor([rep], ntune)
  by_id = {r["id"]: r for r in res["recommendations"]}
  assert by_id["scc_v3:accelTargetFactor"]["recommended"] == 1.04


def test_advisor_prevents_duplicate_stacking_and_enforces_safe_bounds() -> None:
  # 1) Snapshot had curveSpeedFactor=0.95 & angleRateScale=1.05; user already moved to 1.05 & 0.95 -> no duplicate stacking!
  rep = _make_summary(distance_km=10.0, mid_osc=28.0, sat_pct=20.0)
  rep["config_snapshot"] = {
    "ntune": {
      "common": {"angleRateScale": 1.05},
      "scc_v3": {"curveSpeedFactor": 0.95},
    }
  }
  ntune_moved = _default_ntune()
  ntune_moved["common"]["angleRateScale"] = 0.95
  ntune_moved["scc_v3"]["curveSpeedFactor"] = 1.05
  res = build_tuning_advisor([rep], ntune_moved)
  ids = {r["id"] for r in res["recommendations"]}
  assert "common:angleRateScale" not in ids
  assert "scc_v3:curveSpeedFactor" not in ids

  # 2) angleRateScale never drops below 0.90; engaged_peak_lat_g ignores manual-only peak_lat_g
  rep2 = _make_summary(distance_km=10.0, mid_osc=28.0, sat_pct=0.0, peak_lat_g=0.41)
  rep2["chassis"]["engaged_peak_lat_g"] = 0.25
  ntune_floor = _default_ntune()
  ntune_floor["common"]["angleRateScale"] = 0.90
  res2 = build_tuning_advisor([rep2], ntune_floor)
  ids2 = {r["id"] for r in res2["recommendations"]}
  assert "common:angleRateScale" not in ids2
  assert "scc_v3:curveSpeedFactor" not in ids2

  # 3) Parked 0 kph non-engaged boot/shutdown transient events do NOT increment fault_count
  from types import SimpleNamespace
  acc = DriveSessionAccumulator(started_ts=1700000000.0, car="Kia EV4 2025")
  cs_parked = SimpleNamespace(
    vEgo=0.0, aEgo=0.0, steeringAngleDeg=0.0, steeringTorque=0.0,
    steeringPressed=False, brakePressed=False, gasPressed=False,
    standstill=True, leftBlinker=False, rightBlinker=False,
    cruiseState=SimpleNamespace(enabled=False, speed=0.0, leadDistanceBars=2),
    exState=SimpleNamespace(autoHold=0, navSpeedLimit=0, slowingDownAlert=False, cruiseMaxSpeed=0.0, applyMaxSpeed=0.0),
  )
  ev_boot = [SimpleNamespace(name="controlsMismatch", noEntry=True, warning=False, softDisable=False, immediateDisable=False, userDisable=False),
             SimpleNamespace(name="locationdTemporaryError", noEntry=True, warning=False, softDisable=False, immediateDisable=False, userDisable=False)]
  acc.feed(0.1, car_state=cs_parked, car_control=SimpleNamespace(enabled=False, latActive=False, longActive=False), onroad_events=ev_boot)
  assert acc.fault_count == 0
  # Moving engaged fault DOES increment fault_count
  cs_moving = SimpleNamespace(**{**cs_parked.__dict__, "vEgo": 20.0, "standstill": False})
  acc.feed(0.1, car_state=cs_moving, car_control=SimpleNamespace(enabled=True, latActive=True, longActive=True),
           onroad_events=[SimpleNamespace(name="canError", noEntry=False, warning=True, softDisable=False, immediateDisable=True, userDisable=False)])
  assert acc.fault_count == 1


