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
