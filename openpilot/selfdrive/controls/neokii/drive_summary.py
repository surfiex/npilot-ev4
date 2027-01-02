#!/usr/bin/env python3
from __future__ import annotations

from datetime import datetime
import json
import math
import os
import re
import tempfile
import threading
import time
from typing import Any

from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.ntune import CONF_PATH, NTUNE_GROUPS, NTUNE_SCHEMA, ntune_read_group
from openpilot.selfdrive.controls.neokii.drive_compare import (
  DriveCompareAccumulator,
  MAX_SAVED_COMPARES,
  _safe_compare_path,
  atomic_write_compare_log,
  get_compare_dir,
  prune_compare_logs,
)

try:
  from openpilot.selfdrive.controls.neokii.ev4_battery import read_ev4_battery_shm, read_ev4_battery_with_fallback
except Exception:
  def read_ev4_battery_shm(*_args: Any, **_kwargs: Any) -> dict[str, Any] | None:  # type: ignore[misc]
    return None
  def read_ev4_battery_with_fallback(*_args: Any, **_kwargs: Any) -> dict[str, Any] | None:  # type: ignore[misc]
    return None

try:
  from openpilot.selfdrive.controls.neokii.ev4_adas_navi import read_ev4_adas_navi_shm
except Exception:
  def read_ev4_adas_navi_shm(*_args: Any, **_kwargs: Any) -> dict[str, Any] | None:  # type: ignore[misc]
    return None

try:
  from openpilot.selfdrive.controls.neokii.navi_controller import read_navi_nda_status_shm
except Exception:
  def read_navi_nda_status_shm(*_args: Any, **_kwargs: Any) -> dict[str, Any] | None:  # type: ignore[misc]
    return None

try:
  from openpilot.selfdrive.controls.neokii.cits_traffic_light import read_cits_stop_status_shm
except Exception:
  def read_cits_stop_status_shm(*_args: Any, **_kwargs: Any) -> dict[str, Any] | None:  # type: ignore[misc]
    return None

try:
  from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import read_ev4_dynamic_gap_shm
except Exception:
  def read_ev4_dynamic_gap_shm(*_args: Any, **_kwargs: Any) -> dict[str, Any] | None:  # type: ignore[misc]
    return None

SCHEMA_VERSION = 1
MAX_SAVED_SUMMARIES = 20
MIN_SAVE_DURATION_S = 15.0
CHECKPOINT_INTERVAL_S = 300.0
MAX_STOP_EVENTS = 25
MAX_INTERVENTIONS = 25
MAX_EVENTS = 25

INTERVENTION_CAUSE_LABELS: dict[str, str] = {
  # Brake
  "lead_late_decel": "앞차 감속 지연",
  "curve_fast": "커브 진입 속도 과다",
  "cits_or_cam": "신호·단속 감속 보완",
  "routine_stop": "일상 제동 (신호·보행자·주차)",
  # Gas
  "slow_accel": "가속 답답함 보완",
  "start_assist": "정차 출발 보조",
  "pass_or_overtake": "가속 통과·추월",
  # Steer
  "lane_correct": "직진 차선 교정",
  "curve_assist": "커브 조향 보정",
  "light_rest": "단순 손 얹힘",
  "blinker_or_turn": "깜빡이·저속 회전",
}

_TUNING_RELEVANT_CAUSES = frozenset({
  "lead_late_decel",
  "curve_fast",
  "slow_accel",
  "lane_correct",
  "curve_assist",
})

SUMMARY_FILENAME_RE = re.compile(r"^drive_[0-9]{8}_[0-9]{6}(?:_[0-9]{2})?\.json$")

COLLECTOR_SERVICES = [
  "carState",
  "controlsState",
  "selfdriveState",
  "longitudinalPlan",
  "radarState",
  "carControl",
  "carOutput",
  "modelV2",
  "onroadEvents",
  "vehicleParameters",
  "deviceState",
  "peripheralState",
  "naviData",
]

_BOOT_SHUTDOWN_TRANSIENT_EVENTS = frozenset({
  "canError",
  "controlsMismatch",
  "locationdTemporaryError",
  "commIssue",
  "steerTempUnavailableSilent",
})

_NON_FAULT_EVENTS = frozenset({
  "steerOverride",
  "gasPressedOverride",
  "buttonCancel",
  "buttonEnable",
  "pedalPressed",
  "preEnableStandstill",
  "pcmDisable",
  "pcmEnable",
  "brakeHold",
  "parkBrake",
  "speedTooLow",
  "belowSteerSpeed",
  "belowEngageSpeed",
  "resumeRequired",
  "laneChange",
  "preLaneChangeLeft",
  "preLaneChangeRight",
  "laneChangeBlocked",
  "wrongGear",
  "wrongCarMode",
  "reverseGear",
  "selfdriveInitializing",
  "slowingDownSpeed",
  "noTarget",
  "doorOpen",
  "seatbeltNotLatched",
  "stockAeb",
  "stockFcw",
})

_FAULT_NAME_KEYWORDS = (
  "error",
  "fault",
  "unavailable",
  "mismatch",
  "disengage",
  "overheat",
  "outofspace",
  "invalid",
  "timeout",
  "calibration",
)


def _finite(val: Any, default: float = 0.0) -> float:
  try:
    f = float(val)
    return f if math.isfinite(f) else default
  except (TypeError, ValueError):
    return default


def _finite_or_none(val: Any) -> float | None:
  try:
    if val is None:
      return None
    f = float(val)
    return f if math.isfinite(f) else None
  except (TypeError, ValueError):
    return None


def _r(val: Any, digits: int = 2, default: float = 0.0) -> float:
  return round(_finite(val, default), digits)


def _decode_text(val: Any) -> str:
  if val is None:
    return ""
  if isinstance(val, bytes):
    return val.decode("utf-8", errors="ignore").strip()
  return str(val).strip()


def get_summary_dir(conf_path: str | None = None) -> str:
  base = conf_path if conf_path is not None else CONF_PATH
  return os.path.join(base, "drive_summaries")


def validate_summary_name(name: str) -> str:
  if not isinstance(name, str) or not SUMMARY_FILENAME_RE.match(name):
    raise ValueError(f"Invalid summary filename: {name!r}")
  return name


def _safe_summary_path(summary_dir: str, name: str) -> str:
  valid = validate_summary_name(name)
  real_dir = os.path.realpath(summary_dir)
  real_target = os.path.realpath(os.path.join(real_dir, valid))
  if not real_target.startswith(real_dir + os.sep):
    raise ValueError(f"Invalid summary path traversal: {name!r}")
  return real_target


def _atomic_write_summary(path: str, payload: dict[str, Any]) -> None:
  parent = os.path.dirname(os.path.abspath(path))
  os.makedirs(parent, exist_ok=True)
  tmp_path: str | None = None
  try:
    with tempfile.NamedTemporaryFile(
      mode="w",
      dir=parent,
      prefix=".summary_",
      suffix=".tmp",
      delete=False,
      encoding="utf-8",
    ) as f:
      tmp_path = f.name
      json.dump(payload, f, indent=2, ensure_ascii=False, allow_nan=False)
      f.flush()
      os.fsync(f.fileno())
    os.chmod(tmp_path, 0o666)
    os.replace(tmp_path, path)
    tmp_path = None
  finally:
    if tmp_path is not None and os.path.exists(tmp_path):
      try:
        os.unlink(tmp_path)
      except OSError:
        pass


def prune_summaries(summary_dir: str, max_keep: int = MAX_SAVED_SUMMARIES) -> int:
  if max_keep < 0 or not os.path.isdir(summary_dir):
    return 0
  try:
    names = sorted(
      [n for n in os.listdir(summary_dir) if SUMMARY_FILENAME_RE.match(n)],
      reverse=True,
    )
  except OSError:
    return 0

  removed = 0
  for old_name in names[max_keep:]:
    try:
      os.unlink(_safe_summary_path(summary_dir, old_name))
      removed += 1
    except Exception:
      pass
  return removed


def list_summaries(summary_dir: str) -> list[dict[str, Any]]:
  if not os.path.isdir(summary_dir):
    return []
  try:
    names = sorted(
      [n for n in os.listdir(summary_dir) if SUMMARY_FILENAME_RE.match(n)],
      reverse=True,
    )
  except OSError:
    return []

  items: list[dict[str, Any]] = []
  for name in names:
    try:
      path = _safe_summary_path(summary_dir, name)
      size_bytes = int(os.path.getsize(path))
      with open(path, "r", encoding="utf-8") as f:
        data = json.load(f)
      if not isinstance(data, dict):
        continue
      meta = data.get("meta") if isinstance(data.get("meta"), dict) else {}
      lat = data.get("lateral") if isinstance(data.get("lateral"), dict) else {}
      lon = data.get("longitudinal") if isinstance(data.get("longitudinal"), dict) else {}
      diags = data.get("diagnostics") if isinstance(data.get("diagnostics"), list) else []
      stops_obj = lon.get("stops") if isinstance(lon.get("stops"), dict) else {}
      faults = (
        int(lat.get("steer_fault_temp", 0) or 0)
        + int(lat.get("steer_fault_perm", 0) or 0)
        + int(meta.get("fault_count", 0) or 0)
      )
      overrides = (
        int(lat.get("driver_steer_overrides", 0) or 0)
        + int(lon.get("driver_brake_interventions", 0) or 0)
        + int(lon.get("driver_gas_interventions", 0) or 0)
      )
      items.append({
        "name": name,
        "started_at": data.get("started_at", ""),
        "duration_s": _r(meta.get("duration_s", 0.0), 1),
        "distance_km": _r(meta.get("distance_km", 0.0), 2),
        "engaged_ratio": _r(meta.get("engaged_ratio", 0.0), 3),
        "car": meta.get("car", ""),
        "stops": int(stops_obj.get("count", len(data.get("stops") or [])) or 0),
        "faults": faults,
        "overrides": overrides,
        "diagnostics_count": len(diags),
        "size_bytes": size_bytes,
      })
    except Exception:
      continue
  return items


def read_summary(summary_dir: str, name: str) -> dict[str, Any]:
  path = _safe_summary_path(summary_dir, name)
  if not os.path.isfile(path):
    raise FileNotFoundError(f"Summary not found: {name}")
  with open(path, "r", encoding="utf-8") as f:
    data = json.load(f)
  if not isinstance(data, dict):
    raise ValueError(f"Malformed summary object: {name}")
  return data


def delete_summary(summary_dir: str, name: str) -> bool:
  path = _safe_summary_path(summary_dir, name)
  if not os.path.isfile(path):
    return False
  os.unlink(path)
  return True


def _extract_lat_state(controls_state: Any) -> tuple[str | None, float | None, bool]:
  """Return (kind, angle_err_deg, saturated) from LateralControlState union or mock."""
  if controls_state is None:
    return None, None, False
  lat = getattr(controls_state, "lateralControlState", None)
  if lat is None:
    return None, None, False

  which: str | None = None
  if callable(getattr(lat, "which", None)):
    try:
      which = str(lat.which())
    except Exception:
      which = None
  else:
    for candidate in ("angleState", "torqueState", "pidState", "curvatureState", "debugState"):
      if getattr(lat, candidate, None) is not None:
        which = candidate
        break

  if which == "angleState":
    st = getattr(lat, "angleState", None)
    if st is not None:
      des = _finite_or_none(getattr(st, "steeringAngleDesiredDeg", None))
      act = _finite_or_none(getattr(st, "steeringAngleDeg", None))
      err = (des - act) if (des is not None and act is not None) else None
      return "angleState", err, bool(getattr(st, "saturated", False))
  elif which == "pidState":
    st = getattr(lat, "pidState", None)
    if st is not None:
      err = _finite_or_none(getattr(st, "angleError", None))
      if err is None:
        des = _finite_or_none(getattr(st, "steeringAngleDesiredDeg", None))
        act = _finite_or_none(getattr(st, "steeringAngleDeg", None))
        if des is not None and act is not None:
          err = des - act
      return "pidState", err, bool(getattr(st, "saturated", False))
  elif which:
    st = getattr(lat, which, None)
    if st is not None:
      err = _finite_or_none(getattr(st, "error", None))
      return which, err, bool(getattr(st, "saturated", False))

  return None, None, False


class _LatBandStats:
  def __init__(self) -> None:
    self.time_s = 0.0
    self.samples = 0
    self.err_samples = 0
    self.err_sum = 0.0
    self.err_sq_sum = 0.0
    self.err_abs_max = 0.0
    self.curv_samples = 0
    self.curv_err_sq_sum = 0.0
    self.saturated_s = 0.0
    self.max_steer_rate_deg_s = 0.0
    self.last_rate_sign = 0
    self.oscillations = 0

  def update(
    self,
    dt: float,
    angle_err_deg: float | None,
    curv_err: float | None,
    steer_rate_deg_s: float,
    saturated: bool,
  ) -> None:
    self.time_s += dt
    self.samples += 1
    if angle_err_deg is not None and math.isfinite(angle_err_deg):
      self.err_samples += 1
      self.err_sum += angle_err_deg
      self.err_sq_sum += angle_err_deg * angle_err_deg
      self.err_abs_max = max(self.err_abs_max, abs(angle_err_deg))
    if curv_err is not None and math.isfinite(curv_err):
      self.curv_samples += 1
      self.curv_err_sq_sum += curv_err * curv_err
    if saturated:
      self.saturated_s += dt
    abs_rate = abs(steer_rate_deg_s)
    if abs_rate > self.max_steer_rate_deg_s:
      self.max_steer_rate_deg_s = abs_rate
    if abs_rate > 3.0:
      sign = 1 if steer_rate_deg_s > 0.0 else -1
      if self.last_rate_sign != 0 and sign != self.last_rate_sign:
        self.oscillations += 1
      self.last_rate_sign = sign

  def osc_per_min(self) -> float:
    if self.time_s < 5.0:
      return 0.0
    return self.oscillations / (self.time_s / 60.0)

  def to_dict(self) -> dict[str, Any]:
    err_rms = math.sqrt(self.err_sq_sum / self.err_samples) if self.err_samples > 0 else 0.0
    err_mean = (self.err_sum / self.err_samples) if self.err_samples > 0 else 0.0
    curv_rms = math.sqrt(self.curv_err_sq_sum / self.curv_samples) if self.curv_samples > 0 else 0.0
    sat_pct = (self.saturated_s / self.time_s) * 100.0 if self.time_s > 0.0 else 0.0
    return {
      "time_s": _r(self.time_s, 1),
      "angle_err_rms_deg": _r(err_rms, 2),
      "angle_err_mean_deg": _r(err_mean, 2),
      "angle_err_max_deg": _r(self.err_abs_max, 2),
      "osc_per_min": _r(self.osc_per_min(), 1),
      "saturated_pct": _r(sat_pct, 1),
      "max_steer_rate_deg_s": _r(self.max_steer_rate_deg_s, 1),
      "curv_err_rms": _r(curv_rms, 5),
    }


class _GapBandStats:
  """Per-GAP × speed-band time-weighted following/override/safety accumulator."""

  __slots__ = (
    "active_s",
    "lead_s",
    "d_rel_sum_w",
    "d_rel_min",
    "thw_sum_w",
    "thw_w",
    "thw_min",
    "t_follow_sum_w",
    "t_follow_w",
    "t_follow_min",
    "t_follow_max",
    "stop_target_sum_w",
    "stop_target_w",
    "emerg_boost_s",
    "weather_boost_s",
    "gas_override_count",
    "gas_lead_override_count",
    "brake_override_count",
    "brake_lead_override_count",
    "hard_decel_count",
    "stock_fcw_count",
    "stock_aeb_count",
    "cutin_count",
  )

  def __init__(self) -> None:
    self.active_s = 0.0
    self.lead_s = 0.0
    self.d_rel_sum_w = 0.0
    self.d_rel_min: float | None = None
    self.thw_sum_w = 0.0
    self.thw_w = 0.0
    self.thw_min: float | None = None
    self.t_follow_sum_w = 0.0
    self.t_follow_w = 0.0
    self.t_follow_min: float | None = None
    self.t_follow_max: float | None = None
    self.stop_target_sum_w = 0.0
    self.stop_target_w = 0.0
    self.emerg_boost_s = 0.0
    self.weather_boost_s = 0.0
    self.gas_override_count = 0
    self.gas_lead_override_count = 0
    self.brake_override_count = 0
    self.brake_lead_override_count = 0
    self.hard_decel_count = 0
    self.stock_fcw_count = 0
    self.stock_aeb_count = 0
    self.cutin_count = 0

  def add_sample(
    self,
    dt: float,
    *,
    v_ego: float,
    lead_present: bool,
    lead_d_rel: float | None,
    t_follow: float | None = None,
    stop_target: float | None = None,
    emerg_boost: float = 0.0,
    weather_boost: float = 0.0,
  ) -> None:
    self.active_s += dt
    if lead_present and lead_d_rel is not None and lead_d_rel > 0.0:
      self.lead_s += dt
      self.d_rel_sum_w += lead_d_rel * dt
      if self.d_rel_min is None or lead_d_rel < self.d_rel_min:
        self.d_rel_min = lead_d_rel
      if v_ego > 3.0:
        thw = lead_d_rel / v_ego
        if 0.05 <= thw <= 10.0:
          self.thw_sum_w += thw * dt
          self.thw_w += dt
          if self.thw_min is None or thw < self.thw_min:
            self.thw_min = thw
    if t_follow is not None and math.isfinite(t_follow):
      self.t_follow_sum_w += t_follow * dt
      self.t_follow_w += dt
      if self.t_follow_min is None or t_follow < self.t_follow_min:
        self.t_follow_min = t_follow
      if self.t_follow_max is None or t_follow > self.t_follow_max:
        self.t_follow_max = t_follow
    if stop_target is not None and math.isfinite(stop_target):
      self.stop_target_sum_w += stop_target * dt
      self.stop_target_w += dt
    if emerg_boost >= 0.05:
      self.emerg_boost_s += dt
    if weather_boost >= 0.05:
      self.weather_boost_s += dt

  def to_dict(self) -> dict[str, Any]:
    mins = self.active_s / 600.0  # units of 10 min
    gas_lead_rate = (self.gas_lead_override_count / mins) if mins >= 0.05 else 0.0
    brk_lead_rate = (self.brake_lead_override_count / mins) if mins >= 0.05 else 0.0
    return {
      "active_s": _r(self.active_s, 1),
      "lead_s": _r(self.lead_s, 1),
      "d_rel_avg_m": _r(self.d_rel_sum_w / self.lead_s, 2) if self.lead_s > 0.0 else None,
      "d_rel_min_m": _r(self.d_rel_min, 2) if self.d_rel_min is not None else None,
      "thw_s": _r(self.thw_w, 1),
      "thw_avg_s": _r(self.thw_sum_w / self.thw_w, 2) if self.thw_w > 0.0 else None,
      "thw_min_s": _r(self.thw_min, 2) if self.thw_min is not None else None,
      "t_follow_avg_s": _r(self.t_follow_sum_w / self.t_follow_w, 3) if self.t_follow_w > 0.0 else None,
      "t_follow_min_s": _r(self.t_follow_min, 3) if self.t_follow_min is not None else None,
      "t_follow_max_s": _r(self.t_follow_max, 3) if self.t_follow_max is not None else None,
      "stop_dist_target_avg_m": _r(self.stop_target_sum_w / self.stop_target_w, 2) if self.stop_target_w > 0.0 else None,
      "emerg_boost_s": _r(self.emerg_boost_s, 1),
      "weather_boost_s": _r(self.weather_boost_s, 1),
      "gas_override_count": int(self.gas_override_count),
      "gas_lead_override_count": int(self.gas_lead_override_count),
      "gas_override_per_10m": _r(gas_lead_rate, 1),
      "brake_override_count": int(self.brake_override_count),
      "brake_lead_override_count": int(self.brake_lead_override_count),
      "brake_override_per_10m": _r(brk_lead_rate, 1),
      "hard_decel_count": int(self.hard_decel_count),
      "stock_fcw_count": int(self.stock_fcw_count),
      "stock_aeb_count": int(self.stock_aeb_count),
      "cutin_count": int(self.cutin_count),
    }


def _median_or_none(vals: list[float]) -> float | None:
  if not vals:
    return None
  s = sorted(vals)
  n = len(s)
  mid = n // 2
  if n % 2 == 1:
    return s[mid]
  return 0.5 * (s[mid - 1] + s[mid])


class _GapFeedbackBucket:
  """Per-GAP (1..4) telemetry container with low/city/high bands + stop distance distribution."""

  def __init__(self, gap: int) -> None:
    self.gap = int(gap)
    self.bands: dict[str, _GapBandStats] = {
      "low": _GapBandStats(),
      "city": _GapBandStats(),
      "high": _GapBandStats(),
      "all": _GapBandStats(),
    }
    self.auto_stop_dists: list[float] = []
    self.driver_brake_stop_dists: list[float] = []

  def add_sample(self, band_key: str, dt: float, **kwargs: Any) -> None:
    self.bands[band_key].add_sample(dt, **kwargs)
    self.bands["all"].add_sample(dt, **kwargs)

  def bump(self, band_key: str, attr: str, delta: int = 1) -> None:
    setattr(self.bands[band_key], attr, getattr(self.bands[band_key], attr) + delta)
    setattr(self.bands["all"], attr, getattr(self.bands["all"], attr) + delta)

  def add_stop(self, stop_dist_m: float, *, driver_braked: bool) -> None:
    if not (math.isfinite(stop_dist_m) and 0.3 <= stop_dist_m <= 15.0):
      return
    lst = self.driver_brake_stop_dists if driver_braked else self.auto_stop_dists
    if len(lst) < 100:
      lst.append(float(stop_dist_m))

  def evaluate_verdict(self) -> tuple[str, str, str]:
    all_b = self.bands["all"]
    auto_n = len(self.auto_stop_dists)
    if all_b.active_s < 30.0 and auto_n < 2:
      return "insufficient_data", "데이터 부족", f"GAP {self.gap}단 주행 {all_b.active_s:.0f}초 · 자동정차 {auto_n}회"
    mins = max(all_b.active_s / 600.0, 0.05)
    gas_lead_rate = (all_b.gas_lead_override_count / mins) if all_b.active_s >= 30.0 else 0.0
    brk_lead_rate = (all_b.brake_lead_override_count / mins) if all_b.active_s >= 30.0 else 0.0
    auto_min = min(self.auto_stop_dists) if self.auto_stop_dists else None
    auto_med = _median_or_none(self.auto_stop_dists)
    if (all_b.stock_fcw_count + all_b.stock_aeb_count) > 0:
      return "too_close", "너무 가까움", f"순정 FCA/AEB 감지 (경고 {all_b.stock_fcw_count} · 제동 {all_b.stock_aeb_count})"
    if brk_lead_rate >= 4.0:
      return "too_close", "너무 가까움", f"앞차 브레이크 개입 10분당 {brk_lead_rate:.1f}회"
    if auto_min is not None and auto_min < 3.0:
      return "too_close", "너무 가까움", f"자동정차 최소 {auto_min:.2f}m (FCA 경계 근접)"
    if gas_lead_rate >= 6.0:
      return "too_far", "너무 멂", f"앞차 추종 중 가속 보완 개입 10분당 {gas_lead_rate:.1f}회"
    if auto_med is not None and auto_med > 5.8 and self.gap <= 2:
      return "too_far", "너무 멂", f"자동정차 중앙값 {auto_med:.2f}m (기준 초과)"
    return "good", "적정", "거리·개입 빈도·FCA 안전 기준 충족"

  def to_dict(self) -> dict[str, Any]:
    all_d = self.bands["all"].to_dict()
    auto_avg = (sum(self.auto_stop_dists) / len(self.auto_stop_dists)) if self.auto_stop_dists else None
    auto_min = min(self.auto_stop_dists) if self.auto_stop_dists else None
    auto_max = max(self.auto_stop_dists) if self.auto_stop_dists else None
    auto_med = _median_or_none(self.auto_stop_dists)
    brk_avg = (sum(self.driver_brake_stop_dists) / len(self.driver_brake_stop_dists)) if self.driver_brake_stop_dists else None
    v_code, v_label, v_reason = self.evaluate_verdict()
    out = dict(all_d)
    out.update({
      "gap": self.gap,
      "stop_count": len(self.auto_stop_dists),
      "stop_d_avg_m": _r(auto_avg, 2) if auto_avg is not None else None,
      "stop_d_min_m": _r(auto_min, 2) if auto_min is not None else None,
      "stop_d_max_m": _r(auto_max, 2) if auto_max is not None else None,
      "stop_d_median_m": _r(auto_med, 2) if auto_med is not None else None,
      "driver_brake_stop_count": len(self.driver_brake_stop_dists),
      "driver_brake_stop_avg_m": _r(brk_avg, 2) if brk_avg is not None else None,
      "verdict": v_code,
      "verdict_label": v_label,
      "verdict_reason": v_reason,
      "bands": {k: self.bands[k].to_dict() for k in ("low", "city", "high")},
    })
    return out


class DriveSessionAccumulator:
  """O(1)-memory driving telemetry accumulator producing a 3-8 KB AI-tunable JSON summary."""

  def __init__(
    self,
    *,
    started_ts: float | None = None,
    car: str = "",
    git_commit: str = "",
    ntune_snapshot: dict[str, Any] | None = None,
    params_snapshot: dict[str, Any] | None = None,
    filename: str | None = None,
  ) -> None:
    ts = started_ts if started_ts is not None else time.time()
    self.started_ts = float(ts)
    started_dt = datetime.fromtimestamp(self.started_ts)
    self.id = started_dt.strftime("drive_%Y%m%d_%H%M%S")
    self.filename = validate_summary_name(filename) if filename else f"{self.id}.json"

    self.car = car
    self.git_commit = git_commit
    self.ntune_snapshot = ntune_snapshot if isinstance(ntune_snapshot, dict) else {}
    self.params_snapshot = params_snapshot if isinstance(params_snapshot, dict) else {}

    # Session totals
    self.duration_s = 0.0
    self.distance_m = 0.0
    self.max_speed_kph = 0.0
    self.engaged_s = 0.0
    self.lat_active_s = 0.0
    self.long_active_s = 0.0
    self.personality_last: str | None = None
    self.lat_mode: str | None = None

    # Lateral
    self.bands = {
      "low_0_30": _LatBandStats(),
      "mid_30_60": _LatBandStats(),
      "high_60_plus": _LatBandStats(),
    }
    self.straight_samples = 0
    self.straight_angle_sum = 0.0
    self.driver_steer_overrides = 0
    self.override_torque_sum = 0.0
    self.steer_meaningful_overrides = 0
    self.steer_meaningful_torque_sum = 0.0
    self.steer_fault_temp = 0
    self.steer_fault_perm = 0
    self.max_torque_output_can = 0.0
    self.max_lat_accel_ms2 = 0.0
    self.live_steer_ratio: float | None = None
    self.angle_offset_deg: float | None = None
    self.angle_offset_avg_deg: float | None = None
    self.stiffness_factor: float | None = None
    self.roll_rad: float | None = None

    # Longitudinal
    self.accel_err_n = 0
    self.accel_err_sum = 0.0
    self.accel_err_sq_sum = 0.0
    self.pos_accel_err_n = 0
    self.pos_accel_err_sq_sum = 0.0
    self.decel_err_n = 0
    self.decel_err_sq_sum = 0.0
    self.max_accel_ms2 = 0.0
    self.max_decel_ms2 = 0.0
    self.hard_brake_count = 0
    self.jerk_spike_count = 0
    self.max_abs_jerk_ms3 = 0.0
    self.curve_limit_active_s = 0.0
    self.curve_min_target_kph: float | None = None
    self.navi_cam_limit_s = 0.0
    self.navi_nda_s = 0.0
    self.navi_stock_s = 0.0
    self.navi_nda_rx_packets = 0
    self.navi_carrot_rx_packets = 0
    self.navi_protocol = "none"
    self.navi_remote_ip = ""

    # C-ITS real-time traffic light stop-line tracking
    self.cits_rx_s = 0.0
    self.cits_stop_s = 0.0
    self.cits_stop_count = 0
    self.cits_pre_red_count = 0
    self.cits_override_count = 0
    self.cits_dilemma_count = 0
    self.cits_events: list[dict[str, Any]] = []
    self._cits_poll_accum_s = 0.25
    self._cits_prev_state = "idle"
    self._cits_last_active = False
    self._cits_active_event: dict[str, Any] | None = None
    self._cits_active_start_t = 0.0

    # Lead / radar
    self.lead_present_s = 0.0
    self.lead_radar_s = 0.0
    self.lead_gap_samples = 0
    self.lead_gap_sum_s = 0.0
    self.lead_gap_min_s: float | None = None
    self.lead_distance_bars_last: int | None = None

    # Interventions & stops
    self.driver_brake_interventions = 0
    self.driver_gas_interventions = 0
    self.intervention_causes: dict[str, int] = {}
    self.interventions: list[dict[str, Any]] = []

    # Active steer-override episode tracker (filters light hand rests & turns)
    self._steer_ovr_active = False
    self._steer_ovr_start_t = 0.0
    self._steer_ovr_dur_s = 0.0
    self._steer_ovr_peak_tq = 0.0
    self._steer_ovr_blinker = False
    self._steer_ovr_v_kph = 0.0
    self._steer_ovr_max_curv = 0.0
    self._steer_ovr_max_err = 0.0

    self.stop_total_count = 0
    self.lead_stop_count = 0
    self.stop_dist_sum = 0.0
    self.stop_dist_min: float | None = None
    self.pre_stop_jerk_sum = 0.0
    self.pre_stop_jerk_max = 0.0
    # Pure comma 4 auto-stop stats (excludes driver-braked stops)
    self.auto_stop_count = 0
    self.auto_lead_stop_count = 0
    self.driver_brake_stop_count = 0
    self.auto_stop_dist_sum = 0.0
    self.auto_stop_dist_min: float | None = None
    self.auto_pre_stop_jerk_sum = 0.0
    self.auto_pre_stop_jerk_max = 0.0
    self.stops: list[dict[str, Any]] = []

    # Rolling pre-stop state
    self._was_moving = False
    self._pre_stop_max_jerk = 0.0
    self._pre_stop_min_accel = 0.0
    self._pre_stop_brake_pressed = False

    # Events
    self.event_counts: dict[str, int] = {}
    self.fault_count = 0
    self.events: list[dict[str, Any]] = []

    # Hardware
    self.max_temp_c = 0.0
    self._cpu_samples = 0
    self._cpu_sum = 0.0
    self.max_mem_pct = 0.0

    # EV4 HV battery & OBD-II telemetry
    self.batt_start_soc_pct: float | None = None
    self.batt_end_soc_pct: float | None = None
    self.batt_bms_soc_pct: float | None = None
    self.batt_start_dte_km: int | None = None
    self.batt_end_dte_km: int | None = None
    self.batt_pack_v_last: float | None = None
    self.batt_temp_min_c: float | None = None
    self.batt_temp_max_c: float | None = None
    self.batt_max_cell_diff_mv: int = 0
    self.batt_peak_discharge_kw: float | None = None
    self.batt_peak_regen_kw: float | None = None
    self.batt_aux_12v_min: float | None = None
    self.batt_soh_pct: float | None = None
    self.batt_start_remaining_kwh: float | None = None
    self.batt_end_remaining_kwh: float | None = None
    self.batt_op_time_hr: float | None = None
    self.batt_cum_chg_kwh: float | None = None
    self.batt_cum_dischg_kwh: float | None = None
    self.batt_quick_charge_count: int | None = None
    self.batt_normal_charge_count: int | None = None
    self.batt_isolation_kohm: int | None = None
    self.batt_heater_temp_c: float | None = None
    self.batt_cells_populated: int = 0
    self.batt_obd_source: str = ""
    self.batt_tpms_start: list[dict[str, Any]] = []
    self.batt_tpms_end: list[dict[str, Any]] = []
    self.batt_hvac_indoor_c: float | None = None
    self.batt_hvac_outdoor_c: float | None = None
    self._batt_poll_accum_s = 0.5

    # Rising-edge trackers
    self._prev_a_ego: float | None = None
    self._a_ego_lpf: float | None = None
    self._prev_a_ego_lpf: float | None = None
    self._prev_steer_pressed = False
    self._prev_steer_fault_temp = False
    self._prev_steer_fault_perm = False
    self._prev_brake_pressed = False
    self._prev_gas_pressed = False
    self._prev_standstill = False
    self._prev_hard_brake = False
    self._prev_jerk_spike = False
    self._prev_long_active = False
    self._prev_event_names: set[str] = set()

    # EV4 Chassis CAN telemetry peaks (0x04A IMU G-force, 0x060 Brake Pressure, 0x0A0 4W Slip)
    self._chassis_poll_accum_s = 0.0
    self.chassis_available = False
    self.chassis_peak_lat_g = 0.0
    self.chassis_engaged_peak_lat_g = 0.0
    self.chassis_peak_brake_g = 0.0
    self.chassis_peak_accel_g = 0.0
    self.chassis_peak_brake_bar = 0.0
    self.chassis_max_slip_pct = 0.0
    self.chassis_slip_events = 0
    self._prev_chassis_slip = False

    # EV4 Cut-in detection telemetry (Bus 1 multi-radar + 0x1EA front-corner fusion)
    self.cutin_events = 0
    self.cutin_left_count = 0
    self.cutin_right_count = 0
    self.cutin_alert_events = 0
    self.cutin_1ea_events = 0
    self.cutin_min_dist_m: float | None = None
    self.cutin_max_decel_ms2 = 0.0
    self._prev_cutin_active = False
    self._last_cutin_ev_s = -1e9

    # Per-GAP (1..4) dynamic auto-gap feedback & EV4 stock FCA/AEB (0x161 ALERTS_1) tracking
    self.gap_buckets: dict[int, _GapFeedbackBucket] = {g: _GapFeedbackBucket(g) for g in (1, 2, 3, 4)}
    self._dyn_gap_poll_accum_s = 0.25
    self._dyn_gap_last: dict[str, Any] | None = None
    self._dyn_gap_seen_enabled = False
    self.stock_fcw_count = 0
    self.stock_aeb_count = 0
    self.stock_fcw_engaged_count = 0
    self.stock_aeb_engaged_count = 0
    self.fca_aeb_events: list[dict[str, Any]] = []
    self._prev_stock_fcw = False
    self._prev_stock_aeb = False
    self._prev_gap_hard_decel = False

  def _classify_steer_episode(self) -> tuple[str, bool]:
    if self._steer_ovr_blinker or self._steer_ovr_v_kph < 20.0:
      return "blinker_or_turn", False
    if self._steer_ovr_dur_s < 0.5 and self._steer_ovr_peak_tq < 160.0:
      return "light_rest", False
    if self._steer_ovr_max_curv >= 0.0025:
      return "curve_assist", True
    return "lane_correct", True

  def _finalize_steer_override(self) -> None:
    if not self._steer_ovr_active:
      return
    cause, relevant = self._classify_steer_episode()
    self.intervention_causes[cause] = self.intervention_causes.get(cause, 0) + 1
    if relevant:
      self.steer_meaningful_overrides += 1
      self.steer_meaningful_torque_sum += self._steer_ovr_peak_tq
      if len(self.interventions) < MAX_INTERVENTIONS:
        self.interventions.append({
          "t_s": _r(self._steer_ovr_start_t, 1),
          "kind": "steer",
          "cause": cause,
          "cause_label": INTERVENTION_CAUSE_LABELS[cause],
          "tuning_relevant": True,
          "v_kph": _r(self._steer_ovr_v_kph, 1),
          "dur_s": _r(self._steer_ovr_dur_s, 1),
          "peak_tq": _r(self._steer_ovr_peak_tq, 0),
        })
    self._steer_ovr_active = False

  def feed(
    self,
    dt: float,
    *,
    car_state: Any = None,
    controls_state: Any = None,
    selfdrive_state: Any = None,
    long_plan: Any = None,
    radar_state: Any = None,
    car_control: Any = None,
    car_output: Any = None,
    onroad_events: Any = None,
    vehicle_params: Any = None,
    device_state: Any = None,
    peripheral_state: Any = None,
    batt_data: dict[str, Any] | None = None,
    navi_data: Any = None,
    nda_status: dict[str, Any] | None = None,
    cits_status: dict[str, Any] | None = None,
    dynamic_gap_status: dict[str, Any] | None = None,
  ) -> None:
    if not math.isfinite(dt) or dt <= 0.0 or dt > 1.0:
      dt = 0.1

    v_ego = max(0.0, _finite(getattr(car_state, "vEgo", 0.0), 0.0))
    a_ego = _finite(getattr(car_state, "aEgo", 0.0), 0.0)
    enabled = (
      bool(getattr(car_control, "enabled", False))
      if car_control is not None
      else bool(getattr(selfdrive_state, "enabled", False))
    )
    can_valid = bool(getattr(car_state, "canValid", True)) if car_state is not None else True

    # Ignore parked/charging CAN-sleep frames (e.g. EV4 ghost ignition before offroad) so metrics stay accurate.
    if not can_valid and v_ego < 0.3 and not enabled:
      if peripheral_state is not None:
        v12 = _finite(getattr(peripheral_state, "voltage", 0.0), 0.0) / 1000.0
        if 5.0 <= v12 <= 18.0:
          if self.batt_aux_12v_min is None or v12 < self.batt_aux_12v_min:
            self.batt_aux_12v_min = v12
      return

    self.duration_s += dt
    v_kph = v_ego * 3.6
    self.distance_m += v_ego * dt
    if v_kph > self.max_speed_kph:
      self.max_speed_kph = v_kph

    if selfdrive_state is not None:
      pers = getattr(selfdrive_state, "personality", None)
      if pers is not None:
        self.personality_last = str(pers)

    lat_active = (
      bool(getattr(car_control, "latActive", False))
      if car_control is not None
      else enabled
    )
    long_active = (
      bool(getattr(car_control, "longActive", False))
      if car_control is not None
      else enabled
    )

    if enabled:
      self.engaged_s += dt
    if lat_active:
      self.lat_active_s += dt
    if long_active:
      self.long_active_s += dt

    # --- Vehicle Parameters ---
    if vehicle_params is not None and bool(getattr(vehicle_params, "valid", False)):
      sr = _finite_or_none(getattr(vehicle_params, "steerRatio", None))
      if sr is not None and sr > 0.0:
        self.live_steer_ratio = sr
      ao = _finite_or_none(getattr(vehicle_params, "angleOffsetDeg", None))
      if ao is not None:
        self.angle_offset_deg = ao
      aoa = _finite_or_none(getattr(vehicle_params, "angleOffsetAverageDeg", None))
      if aoa is not None:
        self.angle_offset_avg_deg = aoa
      sf = _finite_or_none(getattr(vehicle_params, "stiffnessFactor", None))
      if sf is not None:
        self.stiffness_factor = sf
      rl = _finite_or_none(getattr(vehicle_params, "roll", None))
      if rl is not None:
        self.roll_rad = rl

    # --- CarState flags ---
    steering_angle = _finite(getattr(car_state, "steeringAngleDeg", 0.0), 0.0)
    steer_rate = _finite(getattr(car_state, "steeringRateDeg", 0.0), 0.0)
    steer_torque = _finite(getattr(car_state, "steeringTorque", 0.0), 0.0)
    steer_pressed = bool(getattr(car_state, "steeringPressed", False))
    brake_pressed = bool(getattr(car_state, "brakePressed", False))
    gas_pressed = bool(getattr(car_state, "gasPressed", False))
    left_blinker = bool(getattr(car_state, "leftBlinker", False))
    right_blinker = bool(getattr(car_state, "rightBlinker", False))
    blinker_on = left_blinker or right_blinker
    standstill = bool(getattr(car_state, "standstill", False))
    brake_hold_active = bool(getattr(car_state, "brakeHoldActive", False))
    fault_temp = bool(getattr(car_state, "steerFaultTemporary", False))
    fault_perm = bool(getattr(car_state, "steerFaultPermanent", False))

    cruise_state = getattr(car_state, "cruiseState", None)
    set_speed_kph: float | None = None
    if cruise_state is not None:
      bars = int(_finite(getattr(cruise_state, "leadDistanceBars", 0), 0))
      if bars > 0:
        self.lead_distance_bars_last = bars
      spd_raw = _finite_or_none(getattr(cruise_state, "speed", None))
      if spd_raw is not None and 1.0 < spd_raw < 80.0:
        set_speed_kph = spd_raw * 3.6

    ex_state = getattr(car_state, "exState", None)
    auto_hold = int(_finite(getattr(ex_state, "autoHold", 0), 0)) > 0 if ex_state is not None else False
    nav_limit = int(_finite(getattr(ex_state, "navSpeedLimit", 0), 0)) if ex_state is not None else 0
    slowing_down_alert = bool(getattr(ex_state, "slowingDownAlert", False)) if ex_state is not None else False
    cruise_max = _finite_or_none(getattr(ex_state, "cruiseMaxSpeed", None)) if ex_state is not None else None
    apply_max = _finite_or_none(getattr(ex_state, "applyMaxSpeed", None)) if ex_state is not None else None

    navi_active = int(_finite(getattr(navi_data, "active", 0), 0)) if navi_data is not None else 0
    navi_cam_active = False
    if navi_data is not None and navi_active > 0:
      if navi_active in (1, 2):
        self.navi_nda_s += dt
      elif navi_active == 3:
        self.navi_stock_s += dt
      cam_spd = int(_finite(getattr(navi_data, "camLimitSpeed", 0), 0))
      cam_dist = int(_finite(getattr(navi_data, "camLimitSpeedLeftDist", 0), 0))
      cam_type = int(_finite(getattr(navi_data, "camType", 0), 0))
      sec_spd = int(_finite(getattr(navi_data, "sectionLimitSpeed", 0), 0))
      sec_dist = int(_finite(getattr(navi_data, "sectionLeftDist", 0), 0))
      navi_cam_active = bool((cam_spd > 0 and cam_dist > 0) or (cam_type == 22 and cam_dist > 0) or (sec_spd > 0 and sec_dist > 0))
      ts = getattr(navi_data, "ts", None)
      if ts is not None:
        ts_has_lamp = bool(
          getattr(ts, "isRedLightOn", False)
          or getattr(ts, "isGreenLightOn", False)
          or getattr(ts, "isLeftLightOn", False)
        )
        ts_dist = int(_finite(getattr(ts, "distance", 0), 0))
        if ts_has_lamp or ts_dist > 0:
          self.cits_rx_s += dt
    if isinstance(nda_status, dict):
      rx_p = int(_finite(nda_status.get("rx_packets", 0), 0))
      if rx_p > self.navi_nda_rx_packets:
        self.navi_nda_rx_packets = rx_p
      c_rx = int(_finite(nda_status.get("carrot_rx_packets", 0), 0))
      if c_rx > self.navi_carrot_rx_packets:
        self.navi_carrot_rx_packets = c_rx
      proto = str(nda_status.get("protocol") or "").strip()
      if proto in ("nda", "carrotlink"):
        if self.navi_protocol in ("none", proto):
          self.navi_protocol = proto
        elif self.navi_protocol != "both":
          self.navi_protocol = "both"
      rip = str(nda_status.get("remote_ip") or "").strip()
      if rip:
        self.navi_remote_ip = rip

    self._cits_poll_accum_s += dt
    polled_cits = False
    cits_now = cits_status
    if cits_now is not None:
      self._cits_poll_accum_s = 0.0
      polled_cits = True
    elif self._cits_poll_accum_s >= 0.25:
      self._cits_poll_accum_s = 0.0
      cits_now = read_cits_stop_status_shm()
      polled_cits = True

    if polled_cits:
      if isinstance(cits_now, dict):
        c_state = str(cits_now.get("state") or "idle")
        self._cits_last_active = bool(cits_now.get("active", False))
        c_dist = _finite(cits_now.get("dist_m", 0.0), 0.0)
        c_rem = int(_finite(cits_now.get("remain_s", 0), 0))

        prev_c = self._cits_prev_state
        if c_state in ("stop", "pre_red"):
          if prev_c not in ("stop", "pre_red"):
            if c_state == "stop":
              self.cits_stop_count += 1
            else:
              self.cits_pre_red_count += 1
            ev = {
              "t_s": _r(self.duration_s, 1),
              "state": c_state,
              "start_dist_m": _r(c_dist, 1),
              "min_dist_m": _r(c_dist, 1),
              "start_v_kph": _r(v_kph, 1),
              "min_v_kph": _r(v_kph, 1),
              "remain_s": c_rem,
              "duration_s": 0.0,
              "end_reason": "active",
            }
            self._cits_active_event = ev
            self._cits_active_start_t = self.duration_s
            if len(self.cits_events) < MAX_EVENTS:
              self.cits_events.append(ev)
          else:
            if prev_c == "pre_red" and c_state == "stop":
              self.cits_stop_count += 1
              if self._cits_active_event is not None:
                self._cits_active_event["state"] = "pre_red->stop"
            if self._cits_active_event is not None:
              if c_dist < self._cits_active_event["min_dist_m"]:
                self._cits_active_event["min_dist_m"] = _r(c_dist, 1)
              if v_kph < self._cits_active_event["min_v_kph"]:
                self._cits_active_event["min_v_kph"] = _r(v_kph, 1)
              self._cits_active_event["duration_s"] = _r(max(0.0, self.duration_s - self._cits_active_start_t), 1)
        else:
          if prev_c in ("stop", "pre_red") and self._cits_active_event is not None:
            self._cits_active_event["duration_s"] = _r(max(0.0, self.duration_s - self._cits_active_start_t), 1)
            self._cits_active_event["end_reason"] = c_state
            self._cits_active_event = None
          if c_state == "override" and prev_c != "override":
            self.cits_override_count += 1
          elif c_state == "dilemma" and prev_c != "dilemma":
            self.cits_dilemma_count += 1
            if len(self.cits_events) < MAX_EVENTS:
              self.cits_events.append({
                "t_s": _r(self.duration_s, 1),
                "state": "dilemma",
                "start_dist_m": _r(c_dist, 1),
                "min_dist_m": _r(c_dist, 1),
                "start_v_kph": _r(v_kph, 1),
                "min_v_kph": _r(v_kph, 1),
                "remain_s": c_rem,
                "duration_s": 0.0,
                "end_reason": "pass",
              })
        self._cits_prev_state = c_state
      else:
        self._cits_last_active = False
        if self._cits_prev_state in ("stop", "pre_red") and self._cits_active_event is not None:
          self._cits_active_event["duration_s"] = _r(max(0.0, self.duration_s - self._cits_active_start_t), 1)
          self._cits_active_event["end_reason"] = "timeout"
          self._cits_active_event = None
        self._cits_prev_state = "idle"

    if self._cits_last_active:
      self.cits_stop_s += dt

    # --- Lateral ---
    lat_kind, angle_err_deg, saturated = _extract_lat_state(controls_state)
    if lat_kind is not None:
      self.lat_mode = lat_kind

    curv = _finite_or_none(getattr(controls_state, "curvature", None))
    des_curv = _finite_or_none(getattr(controls_state, "desiredCurvature", None))
    curv_err = (des_curv - curv) if (des_curv is not None and curv is not None) else None

    if lat_active and not steer_pressed:
      if v_kph < 30.0:
        band = self.bands["low_0_30"]
      elif v_kph < 60.0:
        band = self.bands["mid_30_60"]
      else:
        band = self.bands["high_60_plus"]
      band.update(dt, angle_err_deg, curv_err, steer_rate, saturated)

      if curv is not None:
        lat_acc = v_ego * v_ego * abs(curv)
        if lat_acc > self.max_lat_accel_ms2:
          self.max_lat_accel_ms2 = lat_acc

      if v_ego > 10.0 and des_curv is not None and abs(des_curv) < 0.0005:
        offset_ref = self.angle_offset_avg_deg if self.angle_offset_avg_deg is not None else 0.0
        self.straight_samples += 1
        self.straight_angle_sum += steering_angle - offset_ref

    if steer_pressed and lat_active:
      if not self._prev_steer_pressed or not self._steer_ovr_active:
        self.driver_steer_overrides += 1
        self.override_torque_sum += abs(steer_torque)
        self._steer_ovr_active = True
        self._steer_ovr_start_t = self.duration_s
        self._steer_ovr_dur_s = dt
        self._steer_ovr_peak_tq = abs(steer_torque)
        self._steer_ovr_blinker = blinker_on
        self._steer_ovr_v_kph = v_kph
        self._steer_ovr_max_curv = abs(curv) if curv is not None else 0.0
        self._steer_ovr_max_err = abs(angle_err_deg) if angle_err_deg is not None else 0.0
      else:
        self._steer_ovr_dur_s += dt
        self._steer_ovr_peak_tq = max(self._steer_ovr_peak_tq, abs(steer_torque))
        if blinker_on:
          self._steer_ovr_blinker = True
        if curv is not None:
          self._steer_ovr_max_curv = max(self._steer_ovr_max_curv, abs(curv))
        if angle_err_deg is not None:
          self._steer_ovr_max_err = max(self._steer_ovr_max_err, abs(angle_err_deg))
    elif self._steer_ovr_active:
      self._finalize_steer_override()

    if fault_temp and not self._prev_steer_fault_temp:
      self.steer_fault_temp += 1
    if fault_perm and not self._prev_steer_fault_perm:
      self.steer_fault_perm += 1

    if car_output is not None:
      act_out = getattr(car_output, "actuatorsOutput", None)
      if act_out is not None:
        tq_out = abs(_finite(getattr(act_out, "torqueOutputCan", 0.0), 0.0))
        if tq_out > self.max_torque_output_can:
          self.max_torque_output_can = tq_out

    # --- Longitudinal & Jerk (LPF a_ego to reject 10ms CAN quantization spikes) ---
    da_dt = 0.0
    if self._a_ego_lpf is None:
      self._a_ego_lpf = a_ego
      self._prev_a_ego_lpf = a_ego
    else:
      alpha_a = dt / (0.25 + dt)
      self._a_ego_lpf += alpha_a * (a_ego - self._a_ego_lpf)
      if self._prev_a_ego_lpf is not None and dt >= 0.02:
        da_dt = (self._a_ego_lpf - self._prev_a_ego_lpf) / dt
      self._prev_a_ego_lpf = self._a_ego_lpf
    self._prev_a_ego = a_ego

    if v_ego > 3.5:
      self._was_moving = True
      self._pre_stop_max_jerk = 0.0
      self._pre_stop_min_accel = 0.0
      self._pre_stop_brake_pressed = False
    elif v_ego > 2.0:
      self._was_moving = True

    if 0.1 < v_ego <= 3.5 and (long_active or self._prev_long_active):
      self._pre_stop_max_jerk = max(self._pre_stop_max_jerk, abs(da_dt))
      self._pre_stop_min_accel = min(self._pre_stop_min_accel, a_ego)
      if brake_pressed:
        self._pre_stop_brake_pressed = True

    a_target: float | None = None
    if long_plan is not None:
      a_target = _finite_or_none(getattr(long_plan, "aTarget", None))
    if a_target is None and car_control is not None:
      act = getattr(car_control, "actuators", None)
      if act is not None:
        a_target = _finite_or_none(getattr(act, "accel", None))

    if long_active:
      if a_ego > self.max_accel_ms2:
        self.max_accel_ms2 = a_ego
      if a_ego < self.max_decel_ms2:
        self.max_decel_ms2 = a_ego
      if abs(da_dt) > self.max_abs_jerk_ms3:
        self.max_abs_jerk_ms3 = abs(da_dt)

      hard_brake = a_ego < -2.0
      if hard_brake and not self._prev_hard_brake:
        self.hard_brake_count += 1
      self._prev_hard_brake = hard_brake

      jerk_spike = abs(da_dt) > 2.5
      if jerk_spike and not self._prev_jerk_spike:
        self.jerk_spike_count += 1
      self._prev_jerk_spike = jerk_spike

      if a_target is not None:
        err = a_target - a_ego
        self.accel_err_n += 1
        self.accel_err_sum += err
        self.accel_err_sq_sum += err * err
        if a_target > 0.1:
          self.pos_accel_err_n += 1
          self.pos_accel_err_sq_sum += err * err
        elif a_target < -0.1:
          self.decel_err_n += 1
          self.decel_err_sq_sum += err * err

      speed_limited = (
        cruise_max is not None
        and apply_max is not None
        and 0.0 < cruise_max < 250.0
        and 0.0 < apply_max < 250.0
        and apply_max < cruise_max - 1.5
      )
      if (navi_cam_active or slowing_down_alert) and speed_limited:
        self.navi_cam_limit_s += dt
      elif speed_limited:
        self.curve_limit_active_s += dt
        if self.curve_min_target_kph is None or apply_max < self.curve_min_target_kph:
          self.curve_min_target_kph = apply_max
    else:
      self._prev_hard_brake = False
      self._prev_jerk_spike = False

    # --- Lead / Radar ---
    lead_one = getattr(radar_state, "leadOne", None) if radar_state is not None else None
    lead_present = bool(getattr(lead_one, "present", False)) if lead_one is not None else False
    lead_d_rel = _finite_or_none(getattr(lead_one, "dRel", None)) if lead_present else None
    lead_v_rel = _finite_or_none(getattr(lead_one, "vRel", None)) if lead_present else None
    if lead_present:
      self.lead_present_s += dt
      if bool(getattr(lead_one, "radar", False)):
        self.lead_radar_s += dt
      if long_active and v_ego > 5.0 and lead_d_rel is not None and lead_d_rel > 0.0:
        t_gap = lead_d_rel / v_ego
        self.lead_gap_samples += 1
        self.lead_gap_sum_s += t_gap
        if self.lead_gap_min_s is None or t_gap < self.lead_gap_min_s:
          self.lead_gap_min_s = t_gap

    # --- Per-GAP Dynamic Auto-Gap telemetry & FCA/AEB tracking ---
    if dynamic_gap_status is not None:
      self._dyn_gap_poll_accum_s = 0.0
      if isinstance(dynamic_gap_status, dict):
        self._dyn_gap_last = dynamic_gap_status
        if bool(dynamic_gap_status.get("enabled")):
          self._dyn_gap_seen_enabled = True
      else:
        self._dyn_gap_last = None
    else:
      self._dyn_gap_poll_accum_s += dt
      if self._dyn_gap_poll_accum_s >= 0.25:
        self._dyn_gap_poll_accum_s = 0.0
        dg_shm = read_ev4_dynamic_gap_shm()
        if isinstance(dg_shm, dict):
          self._dyn_gap_last = dg_shm
          if bool(dg_shm.get("enabled")):
            self._dyn_gap_seen_enabled = True
        else:
          self._dyn_gap_last = None

    bars_now = int(_finite(getattr(cruise_state, "leadDistanceBars", 0), 0)) if cruise_state is not None else 0
    if 1 <= bars_now <= 4:
      active_gap = bars_now
    elif isinstance(self._dyn_gap_last, dict) and 1 <= int(_finite(self._dyn_gap_last.get("gap"), 0)) <= 4:
      active_gap = int(_finite(self._dyn_gap_last.get("gap"), 2))
    elif self.lead_distance_bars_last is not None and 1 <= self.lead_distance_bars_last <= 4:
      active_gap = int(self.lead_distance_bars_last)
    else:
      active_gap = 2
    gap_band = "low" if v_kph < 30.0 else ("city" if v_kph < 70.0 else "high")
    gap_bucket = self.gap_buckets[active_gap]
    dyn_tf_now: float | None = None
    dyn_sd_now: float | None = None
    dyn_eb_now = 0.0
    dyn_wb_now = 0.0
    if isinstance(self._dyn_gap_last, dict):
      dyn_tf_now = _finite_or_none(self._dyn_gap_last.get("eff_t_follow"))
      dyn_sd_now = _finite_or_none(self._dyn_gap_last.get("eff_stop_dist"))
      dyn_eb_now = _finite(self._dyn_gap_last.get("emergency_boost_s"), 0.0)
      dyn_wb_now = _finite(self._dyn_gap_last.get("weather_boost_s"), 0.0)

    if long_active:
      gap_bucket.add_sample(
        gap_band,
        dt,
        v_ego=v_ego,
        lead_present=lead_present,
        lead_d_rel=lead_d_rel,
        t_follow=dyn_tf_now,
        stop_target=dyn_sd_now,
        emerg_boost=dyn_eb_now,
        weather_boost=dyn_wb_now,
      )
    if long_active and a_ego < -2.0 and not self._prev_gap_hard_decel:
      gap_bucket.bump(gap_band, "hard_decel_count", 1)
    self._prev_gap_hard_decel = bool(long_active and a_ego < -2.0)

    stock_fcw_now = bool(getattr(car_state, "stockFcw", False))
    stock_aeb_now = bool(getattr(car_state, "stockAeb", False))
    long_context = long_active or self._prev_long_active
    if stock_fcw_now and not self._prev_stock_fcw:
      self.stock_fcw_count += 1
      if long_context:
        self.stock_fcw_engaged_count += 1
        gap_bucket.bump(gap_band, "stock_fcw_count", 1)
      if len(self.fca_aeb_events) < MAX_EVENTS:
        self.fca_aeb_events.append({
          "t_s": _r(self.duration_s, 1),
          "kind": "fcw",
          "engaged": bool(long_context),
          "gap_bars": active_gap,
          "v_kph": _r(v_kph, 1),
          "a_ego": _r(a_ego, 2),
          "lead_m": _r(lead_d_rel, 1) if lead_d_rel is not None else None,
          "lead_v_rel": _r(lead_v_rel, 2) if lead_v_rel is not None else None,
          "brake_pressed": bool(brake_pressed),
        })
    if stock_aeb_now and not self._prev_stock_aeb:
      self.stock_aeb_count += 1
      if long_context:
        self.stock_aeb_engaged_count += 1
        gap_bucket.bump(gap_band, "stock_aeb_count", 1)
      if len(self.fca_aeb_events) < MAX_EVENTS:
        self.fca_aeb_events.append({
          "t_s": _r(self.duration_s, 1),
          "kind": "aeb",
          "engaged": bool(long_context),
          "gap_bars": active_gap,
          "v_kph": _r(v_kph, 1),
          "a_ego": _r(a_ego, 2),
          "lead_m": _r(lead_d_rel, 1) if lead_d_rel is not None else None,
          "lead_v_rel": _r(lead_v_rel, 2) if lead_v_rel is not None else None,
          "brake_pressed": bool(brake_pressed),
        })
    self._prev_stock_fcw = stock_fcw_now
    self._prev_stock_aeb = stock_aeb_now

    # --- Driver longitudinal interventions (context-classified) ---
    if long_context and brake_pressed and not self._prev_brake_pressed:
      self.driver_brake_interventions += 1
      gap_bucket.bump(gap_band, "brake_override_count", 1)
      if lead_present and lead_d_rel is not None and lead_d_rel <= 35.0:
        gap_bucket.bump(gap_band, "brake_lead_override_count", 1)
      t_gap_now = (lead_d_rel / v_ego) if (lead_present and lead_d_rel is not None and v_ego > 3.0) else None
      lead_close = bool(lead_present and lead_d_rel is not None and (lead_d_rel < 25.0 or (t_gap_now is not None and t_gap_now < 1.6)))
      decel_weak = bool(a_target is None or a_target > -1.2 or (lead_v_rel is not None and lead_v_rel < -2.0))
      lat_acc_now = (v_ego * v_ego * abs(curv)) if curv is not None else 0.0
      if lead_close and decel_weak:
        b_cause, b_rel = "lead_late_decel", True
      elif self._cits_last_active or self._cits_prev_state in ("stop", "pre_red", "dilemma") or navi_cam_active:
        b_cause, b_rel = "cits_or_cam", False
      elif not lead_present and lat_acc_now >= 1.8 and v_kph >= 30.0:
        b_cause, b_rel = "curve_fast", True
      else:
        b_cause, b_rel = "routine_stop", False
      self.intervention_causes[b_cause] = self.intervention_causes.get(b_cause, 0) + 1
      if len(self.interventions) < MAX_INTERVENTIONS:
        self.interventions.append({
          "t_s": _r(self.duration_s, 1),
          "kind": "brake",
          "cause": b_cause,
          "cause_label": INTERVENTION_CAUSE_LABELS[b_cause],
          "tuning_relevant": b_rel,
          "gap_bars": active_gap,
          "v_kph": _r(v_kph, 1),
          "lead_m": _r(lead_d_rel, 1) if lead_d_rel is not None else None,
          "lead_v_rel": _r(lead_v_rel, 1) if lead_v_rel is not None else None,
          "a_target": _r(a_target, 2) if a_target is not None else None,
        })
    if long_context and gas_pressed and not self._prev_gas_pressed:
      self.driver_gas_interventions += 1
      gap_bucket.bump(gap_band, "gas_override_count", 1)
      gap_gas_lead_dist = max(45.0, v_ego * 3.0)
      below_set_gap = bool(set_speed_kph is None or v_kph < set_speed_kph - 2.0)
      if (
        v_kph >= 10.0
        and not blinker_on
        and below_set_gap
        and lead_present
        and lead_d_rel is not None
        and lead_d_rel <= gap_gas_lead_dist
      ):
        gap_bucket.bump(gap_band, "gas_lead_override_count", 1)
      lead_clear = bool(not lead_present or (lead_d_rel is not None and lead_d_rel > 22.0))
      below_set = bool(set_speed_kph is None or v_kph < set_speed_kph - 4.0)
      if v_kph < 10.0:
        g_cause, g_rel = "start_assist", False
      elif blinker_on or self._cits_prev_state == "dilemma" or (set_speed_kph is not None and v_kph >= set_speed_kph - 2.0):
        g_cause, g_rel = "pass_or_overtake", False
      elif lead_clear and below_set and (a_target is not None and a_target < 0.35):
        g_cause, g_rel = "slow_accel", True
      else:
        g_cause, g_rel = "pass_or_overtake", False
      self.intervention_causes[g_cause] = self.intervention_causes.get(g_cause, 0) + 1
      if len(self.interventions) < MAX_INTERVENTIONS:
        self.interventions.append({
          "t_s": _r(self.duration_s, 1),
          "kind": "gas",
          "cause": g_cause,
          "cause_label": INTERVENTION_CAUSE_LABELS[g_cause],
          "tuning_relevant": g_rel,
          "gap_bars": active_gap,
          "v_kph": _r(v_kph, 1),
          "set_kph": _r(set_speed_kph, 0) if set_speed_kph is not None else None,
          "lead_m": _r(lead_d_rel, 1) if lead_d_rel is not None else None,
          "a_target": _r(a_target, 2) if a_target is not None else None,
        })

    # --- Stop events (split pure comma 4 auto-stop vs driver-braked stop) ---
    if standstill and not self._prev_standstill and self._was_moving:
      if long_context or brake_hold_active or auto_hold:
        driver_braked_stop = bool((not long_context) or brake_pressed or self._pre_stop_brake_pressed)
        self.stop_total_count += 1
        stop_dist = _r(lead_d_rel, 2) if (lead_present and lead_d_rel is not None) else None
        if stop_dist is not None:
          self.lead_stop_count += 1
          self.stop_dist_sum += stop_dist
          if self.stop_dist_min is None or stop_dist < self.stop_dist_min:
            self.stop_dist_min = stop_dist
          gap_bucket.add_stop(stop_dist, driver_braked=driver_braked_stop)
        self.pre_stop_jerk_sum += self._pre_stop_max_jerk
        if self._pre_stop_max_jerk > self.pre_stop_jerk_max:
          self.pre_stop_jerk_max = self._pre_stop_max_jerk

        if driver_braked_stop:
          self.driver_brake_stop_count += 1
        else:
          self.auto_stop_count += 1
          if stop_dist is not None:
            self.auto_lead_stop_count += 1
            self.auto_stop_dist_sum += stop_dist
            if self.auto_stop_dist_min is None or stop_dist < self.auto_stop_dist_min:
              self.auto_stop_dist_min = stop_dist
          self.auto_pre_stop_jerk_sum += self._pre_stop_max_jerk
          if self._pre_stop_max_jerk > self.auto_pre_stop_jerk_max:
            self.auto_pre_stop_jerk_max = self._pre_stop_max_jerk

        if len(self.stops) < MAX_STOP_EVENTS:
          self.stops.append({
            "t_s": _r(self.duration_s, 1),
            "lead": lead_present,
            "stop_dist_m": stop_dist,
            "gap_bars": active_gap,
            "dyn_stop_target_m": _r(dyn_sd_now, 2) if dyn_sd_now is not None else None,
            "pre_stop_max_jerk": _r(self._pre_stop_max_jerk, 2),
            "pre_stop_min_accel": _r(self._pre_stop_min_accel, 2),
            "auto_hold": auto_hold or brake_hold_active,
            "brake_pressed": brake_pressed,
            "driver_braked": driver_braked_stop,
          })
      self._was_moving = False
      self._pre_stop_brake_pressed = False

    # --- Onroad events ---
    if onroad_events is not None:
      current_events: set[str] = set()
      for ev in onroad_events:
        ev_name = str(getattr(ev, "name", "") or "").strip()
        if not ev_name:
          continue
        is_warn_or_disable = any(
          bool(getattr(ev, flag, False))
          for flag in ("noEntry", "warning", "softDisable", "immediateDisable", "userDisable")
        )
        low_name = ev_name.lower()
        has_kw = any(k in low_name for k in _FAULT_NAME_KEYWORDS)
        if not (is_warn_or_disable or has_kw):
          continue
        current_events.add(ev_name)
        if ev_name not in self._prev_event_names:
          self.event_counts[ev_name] = self.event_counts.get(ev_name, 0) + 1
          is_parked_transient = (
            (not enabled)
            and (v_kph < 1.0)
            and (ev_name in _BOOT_SHUTDOWN_TRANSIENT_EVENTS)
          )
          if ev_name not in _NON_FAULT_EVENTS and not is_parked_transient:
            self.fault_count += 1
          if len(self.events) < MAX_EVENTS:
            self.events.append({
              "t_s": _r(self.duration_s, 1),
              "event": ev_name,
              "v_kph": _r(v_kph, 1),
              "brake": brake_pressed,
              "auto_hold": auto_hold or brake_hold_active,
              "lat": lat_active,
              "long": long_active,
            })
      self._prev_event_names = current_events

    # --- Hardware health ---
    if device_state is not None:
      temp_c = _finite(getattr(device_state, "maxTempC", 0.0), 0.0)
      if temp_c > self.max_temp_c:
        self.max_temp_c = temp_c
      mem_pct = _finite(getattr(device_state, "memoryUsagePercent", 0.0), 0.0)
      if mem_pct > self.max_mem_pct:
        self.max_mem_pct = mem_pct
      cpu_raw = getattr(device_state, "cpuUsagePercent", None)
      if cpu_raw is not None:
        if isinstance(cpu_raw, (int, float)):
          cpu_val = _finite_or_none(cpu_raw)
          if cpu_val is not None:
            self._cpu_samples += 1
            self._cpu_sum += cpu_val
        else:
          try:
            vals = [_finite(v, -1.0) for v in cpu_raw]
            vals = [v for v in vals if v >= 0.0]
            if vals:
              self._cpu_samples += 1
              self._cpu_sum += sum(vals) / len(vals)
          except TypeError:
            pass

    self._prev_steer_pressed = steer_pressed
    self._prev_steer_fault_temp = fault_temp
    self._prev_steer_fault_perm = fault_perm
    self._prev_brake_pressed = brake_pressed
    self._prev_gas_pressed = gas_pressed
    self._prev_standstill = standstill
    self._prev_long_active = long_active

    # --- EV4 Battery Stats ---
    if peripheral_state is not None:
      v12 = _finite(getattr(peripheral_state, "voltage", 0.0), 0.0) / 1000.0
      if 5.0 <= v12 <= 18.0:
        if self.batt_aux_12v_min is None or v12 < self.batt_aux_12v_min:
          self.batt_aux_12v_min = v12

    if batt_data is None:
      self._batt_poll_accum_s += dt
      if self._batt_poll_accum_s >= 0.5:
        self._batt_poll_accum_s = 0.0
        batt_data = read_ev4_battery_with_fallback()

    if isinstance(batt_data, dict) and batt_data.get("available"):
      is_cached_batt = bool(batt_data.get("cached"))
      if not is_cached_batt:
        soc = _finite_or_none(batt_data.get("soc_pct"))
        if soc is not None:
          if self.batt_start_soc_pct is None:
            self.batt_start_soc_pct = soc
          self.batt_end_soc_pct = soc
        bms_soc = _finite_or_none(batt_data.get("bms_soc_pct"))
        if bms_soc is not None:
          self.batt_bms_soc_pct = bms_soc
        dte_raw = _finite_or_none(batt_data.get("dte_km"))
        if dte_raw is not None:
          dte_int = int(round(dte_raw))
          if self.batt_start_dte_km is None and dte_int > 0:
            self.batt_start_dte_km = dte_int
          self.batt_end_dte_km = dte_int
        pv = _finite_or_none(batt_data.get("pack_v"))
        if pv is not None:
          self.batt_pack_v_last = pv
        tmin = _finite_or_none(batt_data.get("temp_min_c"))
        if tmin is not None and (self.batt_temp_min_c is None or tmin < self.batt_temp_min_c):
          self.batt_temp_min_c = tmin
        tmax = _finite_or_none(batt_data.get("temp_max_c"))
        if tmax is not None and (self.batt_temp_max_c is None or tmax > self.batt_temp_max_c):
          self.batt_temp_max_c = tmax
        cdiff = _finite_or_none(batt_data.get("cell_diff_mv"))
        if cdiff is not None and int(round(cdiff)) > self.batt_max_cell_diff_mv:
          self.batt_max_cell_diff_mv = int(round(cdiff))
        pk_d = _finite_or_none(batt_data.get("peak_discharge_kw"))
        if pk_d is not None and (self.batt_peak_discharge_kw is None or pk_d > self.batt_peak_discharge_kw):
          self.batt_peak_discharge_kw = pk_d
        pk_r = _finite_or_none(batt_data.get("peak_regen_kw"))
        if pk_r is not None and (self.batt_peak_regen_kw is None or pk_r > self.batt_peak_regen_kw):
          self.batt_peak_regen_kw = pk_r
        kw_now = _finite_or_none(batt_data.get("power_kw"))
        if kw_now is not None:
          if kw_now >= 0.0:
            if self.batt_peak_discharge_kw is None or kw_now > self.batt_peak_discharge_kw:
              self.batt_peak_discharge_kw = kw_now
          else:
            r_mag = -kw_now
            if self.batt_peak_regen_kw is None or r_mag > self.batt_peak_regen_kw:
              self.batt_peak_regen_kw = r_mag
        v12_shm = _finite_or_none(batt_data.get("aux_12v"))
        if v12_shm is not None and 5.0 <= v12_shm <= 18.0:
          if self.batt_aux_12v_min is None or v12_shm < self.batt_aux_12v_min:
            self.batt_aux_12v_min = v12_shm
      # OBD-II / UDS lifetime & TPMS/HVAC telemetry (merged automatically from ev4_bms_uds_cache.json)
      soh_v = _finite_or_none(batt_data.get("soh_pct"))
      if soh_v is not None:
        self.batt_soh_pct = soh_v
      rem_kwh = _finite_or_none(batt_data.get("remaining_kwh"))
      if rem_kwh is not None:
        if self.batt_start_remaining_kwh is None:
          self.batt_start_remaining_kwh = rem_kwh
        self.batt_end_remaining_kwh = rem_kwh
      op_hr = _finite_or_none(batt_data.get("op_time_hr"))
      if op_hr is not None:
        self.batt_op_time_hr = op_hr
      c_chg = _finite_or_none(batt_data.get("cum_chg_kwh"))
      if c_chg is not None:
        self.batt_cum_chg_kwh = c_chg
      c_dis = _finite_or_none(batt_data.get("cum_dischg_kwh"))
      if c_dis is not None:
        self.batt_cum_dischg_kwh = c_dis
      qc = _finite_or_none(batt_data.get("quick_charge_count"))
      if qc is not None:
        self.batt_quick_charge_count = int(round(qc))
      nc = _finite_or_none(batt_data.get("normal_charge_count"))
      if nc is not None:
        self.batt_normal_charge_count = int(round(nc))
      iso_k = _finite_or_none(batt_data.get("isolation_kohm"))
      if iso_k is not None:
        self.batt_isolation_kohm = int(round(iso_k))
      htr = _finite_or_none(batt_data.get("batt_heater_temp_c"))
      if htr is not None:
        self.batt_heater_temp_c = htr
      cpop = _finite_or_none(batt_data.get("cells_populated"))
      if cpop is not None and int(round(cpop)) > self.batt_cells_populated:
        self.batt_cells_populated = int(round(cpop))
      osrc = batt_data.get("obd_source")
      if isinstance(osrc, str) and osrc:
        self.batt_obd_source = osrc
      tpms_list = batt_data.get("obd_tpms")
      if isinstance(tpms_list, list) and tpms_list:
        clean_tpms = [dict(w) for w in tpms_list if isinstance(w, dict)]
        if clean_tpms:
          if not self.batt_tpms_start:
            self.batt_tpms_start = clean_tpms
          self.batt_tpms_end = clean_tpms
      hv_in = _finite_or_none(batt_data.get("obd_hvac_indoor_c"))
      if hv_in is not None:
        self.batt_hvac_indoor_c = hv_in
      hv_out = _finite_or_none(batt_data.get("obd_hvac_outdoor_c"))
      if hv_out is not None:
        self.batt_hvac_outdoor_c = hv_out

    self._chassis_poll_accum_s += dt
    if self._chassis_poll_accum_s >= 0.25:
      self._chassis_poll_accum_s = 0.0
      ev4_shm = read_ev4_adas_navi_shm()
      ch = ev4_shm.get("chassis") if isinstance(ev4_shm, dict) and isinstance(ev4_shm.get("chassis"), dict) else None
      if isinstance(ch, dict) and ch.get("available"):
        self.chassis_available = True
        lat_g = abs(_finite(ch.get("lat_g", 0.0), 0.0))
        long_g = _finite(ch.get("long_g", 0.0), 0.0)
        brk_bar = max(0.0, _finite(ch.get("brake_bar", 0.0), 0.0))
        slip_pct = max(0.0, _finite(ch.get("axle_slip_pct", 0.0), 0.0))
        slip_now = bool(ch.get("slip_active", False))
        if lat_g > self.chassis_peak_lat_g:
          self.chassis_peak_lat_g = lat_g
        if lat_active and v_kph >= 25.0 and lat_g > self.chassis_engaged_peak_lat_g:
          self.chassis_engaged_peak_lat_g = lat_g
        if long_g < 0.0 and (-long_g) > self.chassis_peak_brake_g:
          self.chassis_peak_brake_g = -long_g
        if long_g > self.chassis_peak_accel_g:
          self.chassis_peak_accel_g = long_g
        if brk_bar > self.chassis_peak_brake_bar:
          self.chassis_peak_brake_bar = brk_bar
        if slip_pct > self.chassis_max_slip_pct:
          self.chassis_max_slip_pct = slip_pct
        if slip_now and not self._prev_chassis_slip:
          self.chassis_slip_events += 1
        self._prev_chassis_slip = slip_now

      mr = ev4_shm.get("multi_radar") if isinstance(ev4_shm, dict) and isinstance(ev4_shm.get("multi_radar"), dict) else None
      ci = mr.get("cutin") if isinstance(mr, dict) and isinstance(mr.get("cutin"), dict) else None
      ci_now = bool(ci.get("active", False)) if isinstance(ci, dict) else False
      if ci_now and isinstance(ci, dict):
        d_ci = _finite(ci.get("dist_m", 0.0), 0.0)
        if d_ci > 0.0 and (self.cutin_min_dist_m is None or d_ci < self.cutin_min_dist_m):
          self.cutin_min_dist_m = d_ci
        if a_ego < 0.0 and (-a_ego) > self.cutin_max_decel_ms2:
          self.cutin_max_decel_ms2 = -a_ego
        if (not self._prev_cutin_active) and (self.duration_s - self._last_cutin_ev_s) >= 3.0:
          self.cutin_events += 1
          self._last_cutin_ev_s = self.duration_s
          sd = str(ci.get("side") or "")
          if sd == "left":
            self.cutin_left_count += 1
          elif sd == "right":
            self.cutin_right_count += 1
          if bool(ci.get("alert", True)):
            self.cutin_alert_events += 1
          if str(ci.get("source") or "") == "front_corner_1ea":
            self.cutin_1ea_events += 1
          if long_active:
            gap_bucket.bump(gap_band, "cutin_count", 1)
      self._prev_cutin_active = ci_now

  def build_diagnostics(self) -> list[str]:
    hints: list[str] = []
    low = self.bands["low_0_30"]
    mid = self.bands["mid_30_60"]
    high = self.bands["high_60_plus"]

    if (low.time_s >= 10.0 and low.osc_per_min() >= 18.0) or (mid.time_s >= 10.0 and mid.osc_per_min() >= 18.0):
      hints.append("저·중속 조향 진동 높음 -> common.angleRateScale 0.05~0.10 하향 권장")

    straight_bias = (self.straight_angle_sum / self.straight_samples) if self.straight_samples >= 20 else 0.0
    high_err_mean = (high.err_sum / high.err_samples) if high.err_samples >= 20 else 0.0
    if abs(straight_bias) >= 1.2 or abs(high_err_mean) >= 0.8:
      hints.append("직진 조향 편향 감지 -> common.cameraYawTrimDeg(카메라 앵글) 또는 cameraOffset(E2E 차선 오프셋) 미세 보정 검토")

    if any(b.time_s >= 10.0 and (b.saturated_s / b.time_s) * 100.0 >= 15.0 for b in self.bands.values()):
      hints.append("조향 포화율 높음 -> common.angleMaxTorque 및 커브 감속(scc_v3.curveSpeedFactor) 점검")

    if self.driver_steer_overrides >= 4:
      hints.append("운전자 조향 개입 잦음 -> common.angleMinTorque 하향(40~45) 또는 pathFactor 조정 검토")

    if self.chassis_slip_events >= 1:
      hints.append(f"4륜 노면 슬립 {self.chassis_slip_events}회 감지 (최대 편차 {self.chassis_max_slip_pct:.1f}%) -> 빗길·결빙 노면 주의 및 커브 감속 유지")

    if self.cutin_events >= 1:
      md_s = f" · 최근접 {self.cutin_min_dist_m:.1f}m" if self.cutin_min_dist_m is not None else ""
      hints.append(f"끼어들기 차량 {self.cutin_events}회 감지 (좌 {self.cutin_left_count} · 우 {self.cutin_right_count}{md_s} · 최대 감속 {self.cutin_max_decel_ms2:.2f} m/s²)")

    avg_pre_stop_jerk = (self.pre_stop_jerk_sum / self.stop_total_count) if self.stop_total_count > 0 else 0.0
    if self.pre_stop_jerk_max >= 3.0 or avg_pre_stop_jerk >= 2.2:
      hints.append("정차 직전 저크 높음 -> scc_v3.stoppingDecelRate 0.1~0.2 하향 권장")

    min_stop_thr = 3.4 if self._dyn_gap_seen_enabled else 3.8
    if self.auto_stop_dist_min is not None and self.auto_stop_dist_min < min_stop_thr:
      hints.append("선행차 자동정차 거리 가까움 -> scc_v3.stopDistance 0.3~0.5m 상향 권장")

    if self.hard_brake_count >= 3 or self.driver_brake_interventions >= 3:
      hints.append("급감속/브레이크 개입 감지 -> scc_v3.comportBrake, decelTargetFactor, followDistanceFactor 조정 검토")

    if self.stock_aeb_count > 0:
      hints.append(f"EV4 순정 FCA/AEB 긴급제동 {self.stock_aeb_count}회 감지 (제어중 {self.stock_aeb_engaged_count}회) -> 차간거리 여유 확대 검토")
    elif self.stock_fcw_count > 0:
      hints.append(f"EV4 순정 FCA 전방충돌 경고 {self.stock_fcw_count}회 감지 (제어중 {self.stock_fcw_engaged_count}회) -> 1~4단별 피드백 확인 권장")

    for g in (1, 2, 3, 4):
      vc, vl, vr = self.gap_buckets[g].evaluate_verdict()
      if vc in ("too_close", "too_far"):
        hints.append(f"GAP {g}단 판정 [{vl}]: {vr}")

    if self.fault_count > 0 or self.steer_fault_temp > 0 or self.steer_fault_perm > 0:
      hints.append("주행 중 경고/오류 이벤트 발생 -> events 타임라인 확인 필요")

    return hints

  def to_dict(self, *, ended_ts: float | None = None, live: bool = False) -> dict[str, Any]:
    end_ts = ended_ts if ended_ts is not None else (self.started_ts + self.duration_s)
    dur = max(self.duration_s, 0.0)
    engaged_ratio = (self.engaged_s / dur) if dur > 0.0 else 0.0
    lat_ratio = (self.lat_active_s / dur) if dur > 0.0 else 0.0
    long_ratio = (self.long_active_s / dur) if dur > 0.0 else 0.0

    accel_rms = math.sqrt(self.accel_err_sq_sum / self.accel_err_n) if self.accel_err_n > 0 else 0.0
    accel_bias = (self.accel_err_sum / self.accel_err_n) if self.accel_err_n > 0 else 0.0
    pos_accel_rms = math.sqrt(self.pos_accel_err_sq_sum / self.pos_accel_err_n) if self.pos_accel_err_n > 0 else 0.0
    decel_rms = math.sqrt(self.decel_err_sq_sum / self.decel_err_n) if self.decel_err_n > 0 else 0.0

    radar_ratio = (self.lead_radar_s / self.lead_present_s) if self.lead_present_s > 0.0 else 0.0
    gap_avg = (self.lead_gap_sum_s / self.lead_gap_samples) if self.lead_gap_samples > 0 else None
    straight_bias = (self.straight_angle_sum / self.straight_samples) if self.straight_samples > 0 else 0.0
    override_avg_tq = (self.override_torque_sum / self.driver_steer_overrides) if self.driver_steer_overrides > 0 else 0.0
    meaningful_ovr = int(self.steer_meaningful_overrides)
    meaningful_tq_sum = float(self.steer_meaningful_torque_sum)
    causes_out = dict(self.intervention_causes)
    interventions_out = list(self.interventions)
    if self._steer_ovr_active:
      if not live:
        self._finalize_steer_override()
        meaningful_ovr = int(self.steer_meaningful_overrides)
        meaningful_tq_sum = float(self.steer_meaningful_torque_sum)
        causes_out = dict(self.intervention_causes)
        interventions_out = list(self.interventions)
      else:
        c_now, rel_now = self._classify_steer_episode()
        causes_out[c_now] = causes_out.get(c_now, 0) + 1
        if rel_now:
          meaningful_ovr += 1
          meaningful_tq_sum += self._steer_ovr_peak_tq
    meaningful_avg_tq = (meaningful_tq_sum / meaningful_ovr) if meaningful_ovr > 0 else 0.0

    avg_stop_dist = (self.stop_dist_sum / self.lead_stop_count) if self.lead_stop_count > 0 else None
    avg_stop_jerk = (self.pre_stop_jerk_sum / self.stop_total_count) if self.stop_total_count > 0 else 0.0
    auto_avg_stop_dist = (self.auto_stop_dist_sum / self.auto_lead_stop_count) if self.auto_lead_stop_count > 0 else None
    auto_avg_stop_jerk = (self.auto_pre_stop_jerk_sum / self.auto_stop_count) if self.auto_stop_count > 0 else 0.0
    avg_cpu = (self._cpu_sum / self._cpu_samples) if self._cpu_samples > 0 else 0.0
    batt_used_soc = (
      _r(self.batt_start_soc_pct - self.batt_end_soc_pct, 1)
      if (self.batt_start_soc_pct is not None and self.batt_end_soc_pct is not None)
      else None
    )
    batt_used_rem_kwh = (
      _r(self.batt_start_remaining_kwh - self.batt_end_remaining_kwh, 2)
      if (self.batt_start_remaining_kwh is not None and self.batt_end_remaining_kwh is not None)
      else None
    )
    batt_obj: dict[str, Any] | None = None
    if (
      self.batt_end_soc_pct is not None
      or self.batt_pack_v_last is not None
      or self.batt_aux_12v_min is not None
      or self.batt_soh_pct is not None
      or self.batt_tpms_end
    ):
      batt_obj = {
        "start_soc_pct": _r(self.batt_start_soc_pct, 1) if self.batt_start_soc_pct is not None else None,
        "end_soc_pct": _r(self.batt_end_soc_pct, 1) if self.batt_end_soc_pct is not None else None,
        "used_soc_pct": batt_used_soc,
        "bms_soc_pct": _r(self.batt_bms_soc_pct, 1) if self.batt_bms_soc_pct is not None else None,
        "start_dte_km": self.batt_start_dte_km,
        "end_dte_km": self.batt_end_dte_km,
        "pack_v_last": _r(self.batt_pack_v_last, 1) if self.batt_pack_v_last is not None else None,
        "temp_min_c": _r(self.batt_temp_min_c, 1) if self.batt_temp_min_c is not None else None,
        "temp_max_c": _r(self.batt_temp_max_c, 1) if self.batt_temp_max_c is not None else None,
        "max_cell_diff_mv": int(self.batt_max_cell_diff_mv),
        "peak_discharge_kw": _r(self.batt_peak_discharge_kw, 2) if self.batt_peak_discharge_kw is not None else None,
        "peak_regen_kw": _r(self.batt_peak_regen_kw, 2) if self.batt_peak_regen_kw is not None else None,
        "aux_12v_min": _r(self.batt_aux_12v_min, 2) if self.batt_aux_12v_min is not None else None,
      }
      # Attach OBD-II lifetime/TPMS/HVAC fields when available
      if self.batt_soh_pct is not None:
        batt_obj["soh_pct"] = _r(self.batt_soh_pct, 1)
      if self.batt_end_remaining_kwh is not None:
        batt_obj["start_remaining_kwh"] = _r(self.batt_start_remaining_kwh, 2) if self.batt_start_remaining_kwh is not None else None
        batt_obj["end_remaining_kwh"] = _r(self.batt_end_remaining_kwh, 2)
        batt_obj["used_remaining_kwh"] = batt_used_rem_kwh
      if self.batt_op_time_hr is not None:
        batt_obj["op_time_hr"] = _r(self.batt_op_time_hr, 1)
      if self.batt_cum_chg_kwh is not None:
        batt_obj["cum_chg_kwh"] = _r(self.batt_cum_chg_kwh, 1)
      if self.batt_cum_dischg_kwh is not None:
        batt_obj["cum_dischg_kwh"] = _r(self.batt_cum_dischg_kwh, 1)
      if self.batt_quick_charge_count is not None:
        batt_obj["quick_charge_count"] = int(self.batt_quick_charge_count)
      if self.batt_normal_charge_count is not None:
        batt_obj["normal_charge_count"] = int(self.batt_normal_charge_count)
      if self.batt_isolation_kohm is not None:
        batt_obj["isolation_kohm"] = int(self.batt_isolation_kohm)
      if self.batt_heater_temp_c is not None:
        batt_obj["batt_heater_temp_c"] = _r(self.batt_heater_temp_c, 1)
      if self.batt_cells_populated > 0:
        batt_obj["cells_populated"] = int(self.batt_cells_populated)
      if self.batt_obd_source:
        batt_obj["obd_source"] = self.batt_obd_source
      if self.batt_tpms_end:
        batt_obj["tpms_start"] = self.batt_tpms_start
        batt_obj["tpms_end"] = self.batt_tpms_end
      if self.batt_hvac_indoor_c is not None:
        batt_obj["hvac_indoor_c"] = _r(self.batt_hvac_indoor_c, 1)
      if self.batt_hvac_outdoor_c is not None:
        batt_obj["hvac_outdoor_c"] = _r(self.batt_hvac_outdoor_c, 1)

    return {
      "schema_version": SCHEMA_VERSION,
      "id": self.id,
      "filename": self.filename,
      "live": bool(live),
      "started_at": datetime.fromtimestamp(self.started_ts).isoformat(timespec="seconds"),
      "ended_at": datetime.fromtimestamp(end_ts).isoformat(timespec="seconds"),
      "meta": {
        "duration_s": _r(dur, 1),
        "distance_km": _r(self.distance_m / 1000.0, 2),
        "max_speed_kph": _r(self.max_speed_kph, 1),
        "engaged_s": _r(self.engaged_s, 1),
        "engaged_ratio": _r(engaged_ratio, 3),
        "lat_active_s": _r(self.lat_active_s, 1),
        "lat_active_ratio": _r(lat_ratio, 3),
        "long_active_s": _r(self.long_active_s, 1),
        "long_active_ratio": _r(long_ratio, 3),
        "car": self.car,
        "git_commit": self.git_commit,
        "lat_mode": self.lat_mode or "",
        "personality_last": self.personality_last or "",
        "fault_count": int(self.fault_count),
      },
      "config_snapshot": {
        "ntune": self.ntune_snapshot,
        "params": self.params_snapshot,
      },
      "lateral": {
        "bands": {k: b.to_dict() for k, b in self.bands.items()},
        "straight_bias_deg": _r(straight_bias, 2),
        "driver_steer_overrides": int(self.driver_steer_overrides),
        "override_avg_torque": _r(override_avg_tq, 1),
        "steer_meaningful_overrides": meaningful_ovr,
        "steer_meaningful_avg_torque": _r(meaningful_avg_tq, 1),
        "steer_fault_temp": int(self.steer_fault_temp),
        "steer_fault_perm": int(self.steer_fault_perm),
        "max_torque_output_can": _r(self.max_torque_output_can, 1),
        "max_lat_accel_ms2": _r(self.max_lat_accel_ms2, 2),
        "live_steer_ratio": _r(self.live_steer_ratio, 2) if self.live_steer_ratio is not None else None,
        "angle_offset_deg": _r(self.angle_offset_deg, 2) if self.angle_offset_deg is not None else None,
        "angle_offset_avg_deg": _r(self.angle_offset_avg_deg, 2) if self.angle_offset_avg_deg is not None else None,
        "stiffness_factor": _r(self.stiffness_factor, 3) if self.stiffness_factor is not None else None,
        "roll_deg": _r(math.degrees(self.roll_rad), 2) if self.roll_rad is not None else None,
      },
      "longitudinal": {
        "accel_err_rms": _r(accel_rms, 3),
        "accel_err_bias": _r(accel_bias, 3),
        "pos_accel_err_rms": _r(pos_accel_rms, 3),
        "decel_err_rms": _r(decel_rms, 3),
        "max_accel_ms2": _r(self.max_accel_ms2, 2),
        "max_decel_ms2": _r(self.max_decel_ms2, 2),
        "hard_brake_count": int(self.hard_brake_count),
        "jerk_spike_count": int(self.jerk_spike_count),
        "max_abs_jerk_ms3": _r(self.max_abs_jerk_ms3, 2),
        "curve_limit_active_s": _r(self.curve_limit_active_s, 1),
        "curve_min_target_kph": _r(self.curve_min_target_kph, 1) if self.curve_min_target_kph is not None else None,
        "navi_cam_limit_s": _r(self.navi_cam_limit_s, 1),
        "navi_nda_s": _r(self.navi_nda_s, 1),
        "navi_stock_s": _r(self.navi_stock_s, 1),
        "navi_nda_rx_packets": int(self.navi_nda_rx_packets),
        "navi_carrot_rx_packets": int(self.navi_carrot_rx_packets),
        "navi_protocol": self.navi_protocol,
        "navi_remote_ip": self.navi_remote_ip,
        "lead_present_s": _r(self.lead_present_s, 1),
        "lead_radar_ratio": _r(radar_ratio, 3),
        "lead_time_gap_avg_s": _r(gap_avg, 2) if gap_avg is not None else None,
        "lead_time_gap_min_s": _r(self.lead_gap_min_s, 2) if self.lead_gap_min_s is not None else None,
        "lead_distance_bars_last": self.lead_distance_bars_last,
        "driver_brake_interventions": int(self.driver_brake_interventions),
        "driver_gas_interventions": int(self.driver_gas_interventions),
        "stops": {
          "count": int(self.stop_total_count),
          "lead_stops": int(self.lead_stop_count),
          "avg_stop_dist_m": _r(avg_stop_dist, 2) if avg_stop_dist is not None else None,
          "min_stop_dist_m": _r(self.stop_dist_min, 2) if self.stop_dist_min is not None else None,
          "avg_pre_stop_jerk": _r(avg_stop_jerk, 2),
          "max_pre_stop_jerk": _r(self.pre_stop_jerk_max, 2),
          "auto_count": int(self.auto_stop_count),
          "auto_lead_stops": int(self.auto_lead_stop_count),
          "driver_brake_stops": int(self.driver_brake_stop_count),
          "auto_avg_stop_dist_m": _r(auto_avg_stop_dist, 2) if auto_avg_stop_dist is not None else None,
          "auto_min_stop_dist_m": _r(self.auto_stop_dist_min, 2) if self.auto_stop_dist_min is not None else None,
          "auto_avg_pre_stop_jerk": _r(auto_avg_stop_jerk, 2),
          "auto_max_pre_stop_jerk": _r(self.auto_pre_stop_jerk_max, 2),
        },
      },
      "stops": list(self.stops),
      "interventions": interventions_out,
      "intervention_causes": causes_out,
      "events": list(self.events),
      "event_counts": dict(self.event_counts),
      "hardware": {
        "max_temp_c": _r(self.max_temp_c, 1),
        "avg_cpu_pct": _r(avg_cpu, 1),
        "max_mem_pct": _r(self.max_mem_pct, 1),
      },
      "battery": batt_obj,
      "chassis": {
        "available": bool(self.chassis_available),
        "peak_lat_g": _r(self.chassis_peak_lat_g, 2),
        "engaged_peak_lat_g": _r(self.chassis_engaged_peak_lat_g, 2),
        "peak_brake_g": _r(self.chassis_peak_brake_g, 2),
        "peak_accel_g": _r(self.chassis_peak_accel_g, 2),
        "peak_brake_bar": _r(self.chassis_peak_brake_bar, 1),
        "max_slip_pct": _r(self.chassis_max_slip_pct, 2),
        "slip_events": int(self.chassis_slip_events),
      },
      "cutin": {
        "events": int(self.cutin_events),
        "left": int(self.cutin_left_count),
        "right": int(self.cutin_right_count),
        "alert_events": int(self.cutin_alert_events),
        "front_corner_1ea_events": int(self.cutin_1ea_events),
        "min_dist_m": _r(self.cutin_min_dist_m, 1) if self.cutin_min_dist_m is not None else None,
        "max_decel_ms2": _r(self.cutin_max_decel_ms2, 2),
      },
      "cits": {
        "rx_s": _r(self.cits_rx_s, 1),
        "stop_s": _r(self.cits_stop_s, 1),
        "stop_count": int(self.cits_stop_count),
        "pre_red_count": int(self.cits_pre_red_count),
        "override_count": int(self.cits_override_count),
        "dilemma_count": int(self.cits_dilemma_count),
        "events": list(self.cits_events),
      },
      "gap_feedback": {
        "dynamic_auto_gap_active": bool(self._dyn_gap_seen_enabled),
        "by_gap": {str(g): self.gap_buckets[g].to_dict() for g in (1, 2, 3, 4)},
      },
      "fca_aeb": {
        "stock_fcw_count": int(self.stock_fcw_count),
        "stock_aeb_count": int(self.stock_aeb_count),
        "stock_fcw_engaged_count": int(self.stock_fcw_engaged_count),
        "stock_aeb_engaged_count": int(self.stock_aeb_engaged_count),
        "events": list(self.fca_aeb_events),
      },
      "diagnostics": self.build_diagnostics(),
    }


_GEAR_MAP = {
  "unknown": "-",
  "park": "P",
  "drive": "D",
  "neutral": "N",
  "reverse": "R",
  "sport": "S",
  "low": "L",
  "brake": "B",
  "eco": "E",
  "manumatic": "M",
  "0": "-",
  "1": "P",
  "2": "D",
  "3": "N",
  "4": "R",
  "5": "S",
  "6": "L",
}


def _map_gear(gear_val: Any) -> str:
  if gear_val is None:
    return "-"
  key = str(gear_val).strip().lower()
  if "." in key:
    key = key.rsplit(".", 1)[-1]
  return _GEAR_MAP.get(key, "-")


class DriveSummaryCollector:
  """Background collector thread hosted inside ntune_web with zero CPU overhead offroad."""

  def __init__(
    self,
    *,
    conf_path: str | None = None,
    params: Any | None = None,
    repo_path: str | None = None,
    git_info_fn: Any | None = None,
  ) -> None:
    self.conf_path = conf_path
    self.summary_dir = get_summary_dir(conf_path)
    self.compare_dir = get_compare_dir(conf_path)
    self.params = params if params is not None else Params()
    self.repo_path = repo_path or ""
    self.git_info_fn = git_info_fn

    self._lock = threading.Lock()
    self._stop_event = threading.Event()
    self._thread: threading.Thread | None = None
    self._session: DriveSessionAccumulator | None = None
    self._compare_session: DriveCompareAccumulator | None = None
    self._last_checkpoint_mono = 0.0
    self._live_vehicle: dict[str, Any] = {
      "onroad": False,
      "car_alive": False,
      "gear": "",
      "v_ego": 0.0,
      "standstill": True,
      "engaged": False,
      "updated_mono": 0.0,
    }

  def start(self) -> None:
    with self._lock:
      if self._thread is not None and self._thread.is_alive():
        return
      self._stop_event.clear()
      self._thread = threading.Thread(
        target=self._run_loop,
        name="drive_summary_collector",
        daemon=True,
      )
      self._thread.start()

  def stop(self) -> None:
    self._stop_event.set()
    th = self._thread
    if th is not None and th.is_alive():
      th.join(timeout=2.0)
    self._flush_session(clear=True, min_duration_s=MIN_SAVE_DURATION_S)

  def _unique_filename(self, started_ts: float) -> str:
    stem = datetime.fromtimestamp(started_ts).strftime("drive_%Y%m%d_%H%M%S")
    base_name = f"{stem}.json"
    if not os.path.exists(os.path.join(self.summary_dir, base_name)):
      return base_name
    for idx in range(1, 100):
      cand = f"{stem}_{idx:02d}.json"
      if not os.path.exists(os.path.join(self.summary_dir, cand)):
        return cand
    return base_name

  def _unique_compare_filename(self, started_ts: float) -> str:
    stem = datetime.fromtimestamp(started_ts).strftime("compare_%Y%m%d_%H%M%S")
    base_name = f"{stem}.json"
    if not os.path.exists(os.path.join(self.compare_dir, base_name)):
      return base_name
    for idx in range(1, 100):
      cand = f"{stem}_{idx:02d}.json"
      if not os.path.exists(os.path.join(self.compare_dir, cand)):
        return cand
    return base_name

  def _new_compare_session(self, *, started_ts: float, car: str, git_commit: str) -> DriveCompareAccumulator:
    return DriveCompareAccumulator(
      started_ts=started_ts,
      car=car,
      git_commit=git_commit,
      filename=self._unique_compare_filename(started_ts),
    )

  def _read_param_int(self, key: str, default: int) -> int:
    try:
      raw = self.params.get(key, return_default=True)
      return int(raw) if raw is not None else default
    except Exception:
      return default

  def _read_param_bool(self, key: str, default: bool) -> bool:
    try:
      return bool(self.params.get_bool(key))
    except Exception:
      return default

  def _new_session(self) -> DriveSessionAccumulator:
    now_ts = time.time()
    car = ""
    try:
      car = _decode_text(self.params.get("SelectedCar_v2"))
    except Exception:
      car = ""

    git_commit = ""
    if callable(self.git_info_fn) and self.repo_path:
      try:
        git_commit = str((self.git_info_fn(self.repo_path) or {}).get("commit", ""))
      except Exception:
        git_commit = ""

    ntune_snap: dict[str, Any] = {}
    for g in NTUNE_GROUPS:
      gid = g["id"]
      if gid in ("scc_v3", "common"):
        try:
          ntune_snap[gid] = ntune_read_group(gid, self.conf_path)
        except Exception:
          pass

    params_snap = {
      "LongitudinalPersonality": self._read_param_int("LongitudinalPersonality", 1),
      "UseLanelines": self._read_param_bool("UseLanelines", False),
      "UseExternalNaviRoutes": self._read_param_bool("UseExternalNaviRoutes", True),
      "CruiseStateControl": self._read_param_bool("CruiseStateControl", False),
      "InitialCruiseSpeedKph": self._read_param_int("InitialCruiseSpeedKph", 40),
      "MaxTimeOffroadMin": self._read_param_int("MaxTimeOffroadMin", 180),
    }
    filename = self._unique_filename(now_ts)
    return DriveSessionAccumulator(
      started_ts=now_ts,
      car=car,
      git_commit=git_commit,
      ntune_snapshot=ntune_snap,
      params_snapshot=params_snap,
      filename=filename,
    )

  def _flush_session(self, *, clear: bool, min_duration_s: float) -> tuple[str, dict[str, Any]] | None:
    old_path_to_unlink: str | None = None
    result: tuple[str, dict[str, Any]] | None = None
    try:
      with self._lock:
        sess = self._session
        if sess is None or sess.duration_s < min_duration_s:
          if clear:
            self._session = None
          return None
        now_ts = time.time()
        if now_ts > 1_700_000_000 and (now_ts - sess.started_ts) > max(sess.duration_s + 3600.0, 7200.0):
          old_name = sess.filename
          sess.started_ts = max(0.0, now_ts - sess.duration_s)
          new_name = self._unique_filename(sess.started_ts)
          if new_name != old_name:
            old_path_to_unlink = _safe_summary_path(self.summary_dir, old_name)
            sess.filename = new_name
            sess.id = os.path.splitext(new_name)[0]
        payload = sess.to_dict(ended_ts=now_ts, live=not clear)
        name = sess.filename
        path = _safe_summary_path(self.summary_dir, name)
        if clear:
          self._session = None

      _atomic_write_summary(path, payload)
      if old_path_to_unlink is not None and old_path_to_unlink != path and os.path.isfile(old_path_to_unlink):
        try:
          os.unlink(old_path_to_unlink)
        except OSError:
          pass
      prune_summaries(self.summary_dir, MAX_SAVED_SUMMARIES)
      result = (name, payload)
    finally:
      try:
        self._flush_compare_session(clear=clear, min_duration_s=min_duration_s)
      except Exception:
        cloudlog.exception("drive_compare flush error")
    return result

  def _flush_compare_session(self, *, clear: bool, min_duration_s: float) -> tuple[str, dict[str, Any]] | None:
    old_path_to_unlink: str | None = None
    with self._lock:
      comp = self._compare_session
      if comp is None or comp.duration_s < min_duration_s:
        if clear:
          self._compare_session = None
        return None
      now_ts = time.time()
      if now_ts > 1_700_000_000 and (now_ts - comp.started_ts) > max(comp.duration_s + 3600.0, 7200.0):
        old_name = comp.filename
        comp.started_ts = max(0.0, now_ts - comp.duration_s)
        new_name = self._unique_compare_filename(comp.started_ts)
        if new_name != old_name:
          old_path_to_unlink = _safe_compare_path(self.compare_dir, old_name)
          comp.filename = new_name
          comp.id = os.path.splitext(new_name)[0]
      payload = comp.to_dict(ended_ts=now_ts, live=not clear)
      name = comp.filename
      path = _safe_compare_path(self.compare_dir, name)
      if clear:
        self._compare_session = None

    atomic_write_compare_log(path, payload)
    if old_path_to_unlink is not None and old_path_to_unlink != path and os.path.isfile(old_path_to_unlink):
      try:
        os.unlink(old_path_to_unlink)
      except OSError:
        pass
    prune_compare_logs(self.compare_dir, MAX_SAVED_COMPARES)
    return name, payload

  def get_live_summary(self) -> dict[str, Any] | None:
    with self._lock:
      if self._session is None:
        return None
      return self._session.to_dict(ended_ts=time.time(), live=True)

  def get_live_compare(self) -> dict[str, Any] | None:
    with self._lock:
      if self._compare_session is None:
        return None
      return self._compare_session.to_dict(ended_ts=time.time(), live=True)

  def save_current_snapshot(self, min_duration_s: float = 1.0) -> tuple[str, dict[str, Any]] | None:
    return self._flush_session(clear=False, min_duration_s=min_duration_s)

  def save_current_compare_snapshot(self, min_duration_s: float = 1.0) -> tuple[str, dict[str, Any]] | None:
    return self._flush_compare_session(clear=False, min_duration_s=min_duration_s)

  def attach_session_for_test(self, session: DriveSessionAccumulator | None) -> None:
    with self._lock:
      self._session = session

  def attach_compare_for_test(self, compare_session: DriveCompareAccumulator | None) -> None:
    with self._lock:
      self._compare_session = compare_session

  def get_live_vehicle_state(self) -> dict[str, Any]:
    with self._lock:
      return dict(self._live_vehicle)

  def set_live_vehicle_state_for_test(
    self,
    *,
    onroad: bool = True,
    car_alive: bool = True,
    gear: str = "P",
    v_ego: float = 0.0,
    standstill: bool = True,
    engaged: bool = False,
    updated_mono: float | None = None,
  ) -> None:
    with self._lock:
      self._live_vehicle = {
        "onroad": bool(onroad),
        "car_alive": bool(car_alive),
        "gear": str(gear),
        "v_ego": float(v_ego),
        "standstill": bool(standstill),
        "engaged": bool(engaged),
        "updated_mono": time.monotonic() if updated_mono is None else float(updated_mono),
      }

  def _is_offroad(self) -> bool:
    try:
      return bool(self.params.get_bool("IsOffroad"))
    except Exception:
      return True

  def _run_loop(self) -> None:
    sm = None
    messaging_mod = None
    last_mono = time.monotonic()

    while not self._stop_event.is_set():
      try:
        if self._is_offroad():
          if self._session is not None or self._compare_session is not None:
            self._flush_session(clear=True, min_duration_s=MIN_SAVE_DURATION_S)
          with self._lock:
            self._live_vehicle = {
              "onroad": False,
              "car_alive": False,
              "gear": "",
              "v_ego": 0.0,
              "standstill": True,
              "engaged": False,
              "updated_mono": time.monotonic(),
            }
          sm = None
          self._stop_event.wait(1.0)
          continue

        if sm is None:
          if messaging_mod is None:
            import openpilot.cereal.messaging as messaging_mod
          from openpilot.selfdrive.controls.neokii.quiet_sub import make_quiet_submaster
          sm = make_quiet_submaster(messaging_mod, COLLECTOR_SERVICES)
          last_mono = time.monotonic()

        if self._session is None:
          new_sess = self._new_session()
          new_comp = self._new_compare_session(
            started_ts=new_sess.started_ts,
            car=new_sess.car,
            git_commit=new_sess.git_commit,
          )
          with self._lock:
            self._session = new_sess
            self._compare_session = new_comp
          last_mono = time.monotonic()
          self._last_checkpoint_mono = last_mono

        sm.update(0)
        now = time.monotonic()
        dt = now - last_mono
        last_mono = now

        if sm.updated["carState"] or sm.alive["carState"]:
          cs = sm["carState"] if sm.alive["carState"] else None
          sd = sm["selfdriveState"] if sm.alive["selfdriveState"] else None
          cc = sm["carControl"] if sm.alive["carControl"] else None
          v_ego_live = max(0.0, _finite(getattr(cs, "vEgo", 0.0), 0.0)) if cs is not None else 0.0
          gear_live = _map_gear(getattr(cs, "gearShifter", None)) if cs is not None else "-"
          standstill_live = bool(getattr(cs, "standstill", v_ego_live < 0.1)) if cs is not None else True
          cruise_en = bool(getattr(getattr(cs, "cruiseState", None), "enabled", False)) if cs is not None else False
          ctrl_en = bool(getattr(cc, "enabled", False)) if cc is not None else bool(getattr(sd, "enabled", False))
          with self._lock:
            self._live_vehicle = {
              "onroad": True,
              "car_alive": cs is not None,
              "gear": gear_live,
              "v_ego": v_ego_live,
              "standstill": standstill_live,
              "engaged": bool(ctrl_en or cruise_en),
              "updated_mono": now,
            }
            if self._session is not None:
              self._session.feed(
                dt,
                car_state=cs,
                controls_state=sm["controlsState"] if sm.alive["controlsState"] else None,
                selfdrive_state=sd,
                long_plan=sm["longitudinalPlan"] if sm.alive["longitudinalPlan"] else None,
                radar_state=sm["radarState"] if sm.alive["radarState"] else None,
                car_control=cc,
                car_output=sm["carOutput"] if sm.alive["carOutput"] else None,
                onroad_events=sm["onroadEvents"] if sm.updated["onroadEvents"] else None,
                vehicle_params=sm["vehicleParameters"] if sm.alive["vehicleParameters"] else None,
                device_state=sm["deviceState"] if sm.alive["deviceState"] else None,
                peripheral_state=sm["peripheralState"] if sm.alive["peripheralState"] else None,
                navi_data=sm["naviData"] if sm.alive["naviData"] else None,
                nda_status=read_navi_nda_status_shm(),
              )
            if self._compare_session is not None:
              self._compare_session.feed(
                dt,
                car_state=cs,
                controls_state=sm["controlsState"] if sm.alive["controlsState"] else None,
                car_control=cc,
                model_v2=sm["modelV2"] if sm.alive["modelV2"] else None,
                long_plan=sm["longitudinalPlan"] if sm.alive["longitudinalPlan"] else None,
                radar_state=sm["radarState"] if sm.alive["radarState"] else None,
                navi_data=sm["naviData"] if sm.alive["naviData"] else None,
              )
        else:
          with self._lock:
            self._live_vehicle["onroad"] = True
            self._live_vehicle["car_alive"] = False

        if now - self._last_checkpoint_mono >= CHECKPOINT_INTERVAL_S:
          self._flush_session(clear=False, min_duration_s=MIN_SAVE_DURATION_S)
          self._last_checkpoint_mono = now

        self._stop_event.wait(0.1)
      except Exception:
        cloudlog.exception("drive_summary collector error")
        self._stop_event.wait(1.0)


# ---------------------------------------------------------------------------
# Real-time & Multi-drive Auto-Tune Advisor
# ---------------------------------------------------------------------------

_ADVISOR_SCHEMA_MAP: dict[tuple[str, str], dict[str, Any]] = {
  (gid, item["key"]): item
  for gid, items in NTUNE_SCHEMA.items()
  for item in items
}


def _snap_ntune(group: str, key: str, value: float, *, hard_min: float | None = None, hard_max: float | None = None) -> float:
  spec = _ADVISOR_SCHEMA_MAP.get((group, key), {})
  lo = float(spec.get("min", value))
  hi = float(spec.get("max", value))
  if hard_min is not None:
    lo = max(lo, hard_min)
  if hard_max is not None:
    hi = min(hi, hard_max)
  step = float(spec.get("step", 0.05))
  clamped = max(lo, min(hi, float(value)))
  if step > 0.0:
    snapped = round(round(clamped / step) * step, 4)
    clamped = max(lo, min(hi, snapped))
  return round(clamped, 4)


def _cur_ntune(current_ntune: dict[str, dict[str, Any]], group: str, key: str) -> float:
  grp = current_ntune.get(group) if isinstance(current_ntune, dict) else None
  if isinstance(grp, dict) and key in grp and grp[key] is not None:
    return _finite(grp[key], 0.0)
  spec = _ADVISOR_SCHEMA_MAP.get((group, key), {})
  return _finite(spec.get("default", 0.0), 0.0)


def _confidence_label(score: float) -> str:
  if score >= 0.75:
    return "high"
  if score >= 0.40:
    return "medium"
  return "low"


def build_tuning_advisor(
  summaries: list[dict[str, Any]],
  current_ntune: dict[str, dict[str, Any]],
  *,
  live_summary: dict[str, Any] | None = None,
  scope: str = "multi",
  max_trips: int = 5,
) -> dict[str, Any]:
  """Compute conservative, evidence-backed nTune recommendations from live and/or recent drive summaries."""
  scope_norm = "live" if str(scope).strip().lower() == "live" else "multi"
  max_n = max(1, min(20, int(max_trips)))

  selected: list[dict[str, Any]] = []
  live_included = False
  live_filename = ""

  if isinstance(live_summary, dict) and _finite((live_summary.get("meta") or {}).get("duration_s"), 0.0) > 0.0:
    if scope_norm == "live" or _finite((live_summary.get("meta") or {}).get("duration_s"), 0.0) >= 15.0:
      selected.append(live_summary)
      live_included = True
      live_filename = str(live_summary.get("filename") or "")

  if scope_norm == "multi":
    for rep in summaries:
      if len(selected) >= max_n + (1 if live_included else 0):
        break
      if not isinstance(rep, dict):
        continue
      fname = str(rep.get("filename") or "")
      if live_filename and fname == live_filename:
        continue
      if _finite((rep.get("meta") or {}).get("duration_s"), 0.0) < 15.0:
        continue
      selected.append(rep)
    if len(selected) > max_n:
      selected = selected[:max_n]

  total_duration_s = 0.0
  total_distance_km = 0.0
  total_engaged_s = 0.0
  total_lat_s = 0.0
  total_long_s = 0.0

  band_keys = ("low_0_30", "mid_30_60", "high_60_plus")
  band_time = {k: 0.0 for k in band_keys}
  band_rms_sq = {k: 0.0 for k in band_keys}
  band_mean_sum = {k: 0.0 for k in band_keys}
  band_osc_sum = {k: 0.0 for k in band_keys}
  band_sat_sum = {k: 0.0 for k in band_keys}

  straight_bias_wsum = 0.0
  straight_bias_w = 0.0
  driver_steer_overrides = 0
  override_tq_wsum = 0.0
  override_tq_w = 0
  steer_meaningful_overrides = 0
  steer_meaningful_tq_wsum = 0.0
  steer_meaningful_tq_w = 0
  has_classified_steer = False
  live_steer_ratio: float | None = None

  stop_total_count = 0
  lead_stop_count = 0
  auto_stop_count = 0
  auto_lead_stop_count = 0
  driver_brake_stop_count = 0
  stop_dist_wsum = 0.0
  stop_dist_min: float | None = None
  pre_stop_jerk_wsum = 0.0
  pre_stop_jerk_max = 0.0

  hard_brake_count = 0
  jerk_spike_count = 0
  driver_brake_interventions = 0
  driver_gas_interventions = 0
  has_classified_long_int = False
  causes_agg: dict[str, int] = {}
  accel_err_sq_w = 0.0
  decel_err_sq_w = 0.0
  long_err_w = 0.0

  peak_lat_g = 0.0
  engaged_peak_lat_g = 0.0
  has_engaged_lat_g = False
  chassis_slip_events = 0
  cutin_events = 0
  max_slip_pct = 0.0
  fault_count = 0
  stock_fcw_total = 0
  stock_aeb_total = 0
  stock_fcw_engaged_total = 0
  stock_aeb_engaged_total = 0
  gap_agg: dict[str, dict[str, Any]] = {
    str(g): {
      "gap": g,
      "active_s": 0.0,
      "lead_s": 0.0,
      "thw_sum_w": 0.0,
      "thw_w": 0.0,
      "thw_min_s": None,
      "stop_count": 0,
      "stop_d_sum": 0.0,
      "stop_d_min_m": None,
      "gas_lead_override_count": 0,
      "brake_lead_override_count": 0,
      "hard_decel_count": 0,
      "stock_fcw_count": 0,
      "stock_aeb_count": 0,
      "cutin_count": 0,
    }
    for g in (1, 2, 3, 4)
  }
  latest_snap_ntune: dict[str, Any] = {}
  if selected and isinstance(selected[0], dict):
    cfg0 = selected[0].get("config_snapshot")
    if isinstance(cfg0, dict) and isinstance(cfg0.get("ntune"), dict):
      latest_snap_ntune = cfg0["ntune"]

  for rep in selected:
    meta = rep.get("meta") or {}
    lat = rep.get("lateral") or {}
    lon = rep.get("longitudinal") or {}
    stops = lon.get("stops") or {}
    chassis = rep.get("chassis") or {}

    dur = max(0.0, _finite(meta.get("duration_s"), 0.0))
    dist = max(0.0, _finite(meta.get("distance_km"), 0.0))
    eng = max(0.0, _finite(meta.get("engaged_s"), 0.0))
    lat_s = max(0.0, _finite(meta.get("lat_active_s"), 0.0))
    lon_s = max(0.0, _finite(meta.get("long_active_s"), 0.0))

    total_duration_s += dur
    total_distance_km += dist
    total_engaged_s += eng
    total_lat_s += lat_s
    total_long_s += lon_s
    fault_count += int(_finite(meta.get("fault_count"), 0))

    bands = lat.get("bands") or {}
    for bk in band_keys:
      b = bands.get(bk) or {}
      bt = max(0.0, _finite(b.get("time_s"), 0.0))
      if bt > 0.0:
        band_time[bk] += bt
        rms = _finite(b.get("angle_err_rms_deg"), 0.0)
        band_rms_sq[bk] += (rms * rms) * bt
        band_mean_sum[bk] += _finite(b.get("angle_err_mean_deg"), 0.0) * bt
        band_osc_sum[bk] += _finite(b.get("osc_per_min"), 0.0) * bt
        band_sat_sum[bk] += _finite(b.get("saturated_pct"), 0.0) * bt

    sb = _finite(lat.get("straight_bias_deg"), 0.0)
    high_t = max(0.0, _finite((bands.get("high_60_plus") or {}).get("time_s"), 0.0))
    mid_t = max(0.0, _finite((bands.get("mid_30_60") or {}).get("time_s"), 0.0))
    bias_w = high_t + 0.5 * mid_t
    if bias_w > 0.0 and (abs(sb) > 1e-4 or bias_w >= 15.0):
      straight_bias_wsum += sb * bias_w
      straight_bias_w += bias_w

    ovr = int(_finite(lat.get("driver_steer_overrides"), 0))
    driver_steer_overrides += ovr
    if ovr > 0:
      avg_tq = _finite(lat.get("override_avg_torque"), 0.0)
      if avg_tq > 0.0:
        override_tq_wsum += avg_tq * ovr
        override_tq_w += ovr
    if "steer_meaningful_overrides" in lat:
      has_classified_steer = True
      m_ovr = int(_finite(lat.get("steer_meaningful_overrides"), 0))
      steer_meaningful_overrides += m_ovr
      if m_ovr > 0:
        m_tq = _finite(lat.get("steer_meaningful_avg_torque"), 0.0)
        if m_tq > 0.0:
          steer_meaningful_tq_wsum += m_tq * m_ovr
          steer_meaningful_tq_w += m_ovr

    if live_steer_ratio is None:
      sr = _finite_or_none(lat.get("live_steer_ratio"))
      if sr is not None and sr > 0.0:
        live_steer_ratio = sr

    # Pure comma 4 auto-stop stats (prefer explicit auto_* fields; else filter rep["stops"] for non-braked stops)
    st_cnt = int(_finite(stops.get("count"), 0))
    ld_cnt = int(_finite(stops.get("lead_stops"), 0))
    stop_total_count += st_cnt
    lead_stop_count += ld_cnt

    if "auto_count" in stops:
      a_cnt = int(_finite(stops.get("auto_count"), 0))
      a_ld = int(_finite(stops.get("auto_lead_stops"), 0))
      d_brk = int(_finite(stops.get("driver_brake_stops"), 0))
      auto_stop_count += a_cnt
      auto_lead_stop_count += a_ld
      driver_brake_stop_count += d_brk
      if a_ld > 0:
        avg_sd = _finite_or_none(stops.get("auto_avg_stop_dist_m"))
        if avg_sd is not None:
          stop_dist_wsum += avg_sd * a_ld
        min_sd = _finite_or_none(stops.get("auto_min_stop_dist_m"))
        if min_sd is not None:
          stop_dist_min = min_sd if stop_dist_min is None else min(stop_dist_min, min_sd)
      if a_cnt > 0:
        pre_stop_jerk_wsum += _finite(stops.get("auto_avg_pre_stop_jerk"), 0.0) * a_cnt
        pre_stop_jerk_max = max(pre_stop_jerk_max, _finite(stops.get("auto_max_pre_stop_jerk"), 0.0))
    elif isinstance(rep.get("stops"), list) and rep["stops"]:
      for s_ev in rep["stops"]:
        if not isinstance(s_ev, dict):
          continue
        if bool(s_ev.get("driver_braked") or s_ev.get("brake_pressed")):
          driver_brake_stop_count += 1
          continue
        auto_stop_count += 1
        sd = _finite_or_none(s_ev.get("stop_dist_m"))
        if sd is not None:
          auto_lead_stop_count += 1
          stop_dist_wsum += sd
          stop_dist_min = sd if stop_dist_min is None else min(stop_dist_min, sd)
        pj = _finite(s_ev.get("pre_stop_max_jerk"), 0.0)
        pre_stop_jerk_wsum += pj
        pre_stop_jerk_max = max(pre_stop_jerk_max, pj)
    else:
      # Legacy fallback when individual stop events are absent
      auto_stop_count += st_cnt
      auto_lead_stop_count += ld_cnt
      if ld_cnt > 0:
        avg_sd = _finite_or_none(stops.get("avg_stop_dist_m"))
        if avg_sd is not None:
          stop_dist_wsum += avg_sd * ld_cnt
        min_sd = _finite_or_none(stops.get("min_stop_dist_m"))
        if min_sd is not None:
          stop_dist_min = min_sd if stop_dist_min is None else min(stop_dist_min, min_sd)
      if st_cnt > 0:
        pre_stop_jerk_wsum += _finite(stops.get("avg_pre_stop_jerk"), 0.0) * st_cnt
        pre_stop_jerk_max = max(pre_stop_jerk_max, _finite(stops.get("max_pre_stop_jerk"), 0.0))

    hard_brake_count += int(_finite(lon.get("hard_brake_count"), 0))
    jerk_spike_count += int(_finite(lon.get("jerk_spike_count"), 0))
    driver_brake_interventions += int(_finite(lon.get("driver_brake_interventions"), 0))
    driver_gas_interventions += int(_finite(lon.get("driver_gas_interventions"), 0))

    # Aggregate intervention causes (or infer from legacy interventions list)
    rep_causes = rep.get("intervention_causes")
    if isinstance(rep_causes, dict) and rep_causes:
      has_classified_long_int = True
      for ck, cv in rep_causes.items():
        causes_agg[str(ck)] = causes_agg.get(str(ck), 0) + int(_finite(cv, 0))
    elif isinstance(rep.get("interventions"), list) and rep["interventions"]:
      has_classified_long_int = True
      for iv in rep["interventions"]:
        if not isinstance(iv, dict):
          continue
        c_key = str(iv.get("cause") or "")
        if not c_key:
          k = str(iv.get("kind") or "")
          lm = _finite_or_none(iv.get("lead_m"))
          vk = _finite(iv.get("v_kph"), 0.0)
          at = _finite_or_none(iv.get("a_target"))
          if k == "brake":
            if lm is not None and lm < 25.0 and (at is None or at > -1.2):
              c_key = "lead_late_decel"
            else:
              c_key = "routine_stop"
          elif k == "gas":
            if vk < 10.0:
              c_key = "start_assist"
            elif (lm is None or lm > 22.0) and at is not None and at < 0.35:
              c_key = "slow_accel"
            else:
              c_key = "pass_or_overtake"
        if c_key:
          causes_agg[c_key] = causes_agg.get(c_key, 0) + 1

    if lon_s > 0.0:
      a_rms = _finite(lon.get("accel_err_rms"), 0.0)
      d_rms = _finite(lon.get("decel_err_rms"), 0.0)
      accel_err_sq_w += (a_rms * a_rms) * lon_s
      decel_err_sq_w += (d_rms * d_rms) * lon_s
      long_err_w += lon_s

    peak_lat_g = max(peak_lat_g, _finite(chassis.get("peak_lat_g"), 0.0))
    if "engaged_peak_lat_g" in chassis:
      has_engaged_lat_g = True
      engaged_peak_lat_g = max(engaged_peak_lat_g, _finite(chassis.get("engaged_peak_lat_g"), 0.0))
    chassis_slip_events += int(_finite(chassis.get("slip_events"), 0))
    max_slip_pct = max(max_slip_pct, _finite(chassis.get("max_slip_pct"), 0.0))
    cutin_obj = rep.get("cutin") if isinstance(rep.get("cutin"), dict) else {}
    cutin_events += int(_finite(cutin_obj.get("events"), 0))
    fca_obj = rep.get("fca_aeb") if isinstance(rep.get("fca_aeb"), dict) else {}
    stock_fcw_total += int(_finite(fca_obj.get("stock_fcw_count"), 0))
    stock_aeb_total += int(_finite(fca_obj.get("stock_aeb_count"), 0))
    stock_fcw_engaged_total += int(_finite(fca_obj.get("stock_fcw_engaged_count"), 0))
    stock_aeb_engaged_total += int(_finite(fca_obj.get("stock_aeb_engaged_count"), 0))
    gf_obj = rep.get("gap_feedback") if isinstance(rep.get("gap_feedback"), dict) else {}
    by_gap = gf_obj.get("by_gap") if isinstance(gf_obj.get("by_gap"), dict) else {}
    for g in (1, 2, 3, 4):
      gk = str(g)
      gd = by_gap.get(gk)
      if not isinstance(gd, dict):
        continue
      ga = gap_agg[gk]
      act_s = max(0.0, _finite(gd.get("active_s"), 0.0))
      ld_s = max(0.0, _finite(gd.get("lead_s"), 0.0))
      ga["active_s"] += act_s
      ga["lead_s"] += ld_s
      thw_w_trip = max(0.0, _finite(gd.get("thw_s"), ld_s)) if ("thw_s" in gd) else ld_s
      thw_avg = _finite_or_none(gd.get("thw_avg_s"))
      if thw_avg is not None and thw_w_trip > 0.0:
        ga["thw_sum_w"] += thw_avg * thw_w_trip
        ga["thw_w"] += thw_w_trip
      thw_mn = _finite_or_none(gd.get("thw_min_s"))
      if thw_mn is not None and (ga["thw_min_s"] is None or thw_mn < ga["thw_min_s"]):
        ga["thw_min_s"] = thw_mn
      sc = int(_finite(gd.get("stop_count"), 0))
      ga["stop_count"] += sc
      s_avg = _finite_or_none(gd.get("stop_d_avg_m"))
      if s_avg is not None and sc > 0:
        ga["stop_d_sum"] += s_avg * sc
      s_mn = _finite_or_none(gd.get("stop_d_min_m"))
      if s_mn is not None and (ga["stop_d_min_m"] is None or s_mn < ga["stop_d_min_m"]):
        ga["stop_d_min_m"] = s_mn
      ga["gas_lead_override_count"] += int(_finite(gd.get("gas_lead_override_count"), 0))
      ga["brake_lead_override_count"] += int(_finite(gd.get("brake_lead_override_count"), 0))
      ga["hard_decel_count"] += int(_finite(gd.get("hard_decel_count"), 0))
      ga["stock_fcw_count"] += int(_finite(gd.get("stock_fcw_count"), 0))
      ga["stock_aeb_count"] += int(_finite(gd.get("stock_aeb_count"), 0))
      ga["cutin_count"] += int(_finite(gd.get("cutin_count"), 0))

  # Derived aggregate metrics
  bands_agg: dict[str, dict[str, float]] = {}
  for bk in band_keys:
    t = band_time[bk]
    bands_agg[bk] = {
      "time_s": _r(t, 1),
      "angle_err_rms_deg": _r(math.sqrt(band_rms_sq[bk] / t), 2) if t > 0.0 else 0.0,
      "angle_err_mean_deg": _r(band_mean_sum[bk] / t, 2) if t > 0.0 else 0.0,
      "osc_per_min": _r(band_osc_sum[bk] / t, 1) if t > 0.0 else 0.0,
      "saturated_pct": _r(band_sat_sum[bk] / t, 1) if t > 0.0 else 0.0,
    }

  straight_bias_deg = (straight_bias_wsum / straight_bias_w) if straight_bias_w > 0.0 else 0.0
  override_avg_tq = (
    (steer_meaningful_tq_wsum / steer_meaningful_tq_w)
    if steer_meaningful_tq_w > 0
    else ((override_tq_wsum / override_tq_w) if override_tq_w > 0 else 0.0)
  )
  avg_stop_dist_m = (stop_dist_wsum / auto_lead_stop_count) if (auto_lead_stop_count > 0 and stop_dist_wsum > 0.0) else None
  avg_pre_stop_jerk = (pre_stop_jerk_wsum / auto_stop_count) if auto_stop_count > 0 else 0.0
  accel_err_rms = math.sqrt(accel_err_sq_w / long_err_w) if long_err_w > 0.0 else 0.0
  decel_err_rms = math.sqrt(decel_err_sq_w / long_err_w) if long_err_w > 0.0 else 0.0

  brake_lead_late = causes_agg.get("lead_late_decel", 0)
  brake_curve_fast = causes_agg.get("curve_fast", 0)
  gas_slow_accel = causes_agg.get("slow_accel", 0)
  effective_brake_int = (brake_lead_late + brake_curve_fast) if has_classified_long_int else driver_brake_interventions
  effective_steer_ovr = steer_meaningful_overrides if has_classified_steer else driver_steer_overrides

  tuning_relevant_total = sum(v for k, v in causes_agg.items() if k in _TUNING_RELEVANT_CAUSES)
  routine_excluded_total = sum(v for k, v in causes_agg.items() if k not in _TUNING_RELEVANT_CAUSES) + driver_brake_stop_count

  dist_norm = max(total_distance_km, 0.1)
  steer_overrides_per_10km = (effective_steer_ovr / dist_norm) * 10.0 if total_distance_km >= 0.5 else 0.0
  hard_brakes_per_10km = (hard_brake_count / dist_norm) * 10.0 if total_distance_km >= 0.5 else 0.0
  brake_int_per_10km = (effective_brake_int / dist_norm) * 10.0 if total_distance_km >= 0.5 else 0.0
  gas_slow_per_10km = (gas_slow_accel / dist_norm) * 10.0 if total_distance_km >= 0.5 else 0.0

  # Readiness model (5 km, 300s engaged, 3 pure auto stops)
  dist_prog = min(1.0, total_distance_km / 5.0)
  eng_prog = min(1.0, total_engaged_s / 300.0)
  stop_prog = min(1.0, auto_stop_count / 3.0)
  if not selected:
    readiness_pct = 0
    readiness_level = "empty"
    readiness_label = "수집된 주행 데이터 없음"
  else:
    readiness_pct = int(round((0.45 * dist_prog + 0.40 * eng_prog + 0.15 * stop_prog) * 100.0))
    if readiness_pct >= 80:
      readiness_level = "ready"
      readiness_label = "충분한 데이터 확보 · 적용 권장"
    elif readiness_pct >= 40:
      readiness_level = "partial"
      readiness_label = "부분 수집 완료 · 수치 검토 후 적용"
    else:
      readiness_level = "collecting"
      readiness_label = "초기 수집 중 · 주행 누적 필요"

  recommendations: list[dict[str, Any]] = []
  checks_ok: list[str] = []
  emitted_keys: set[tuple[str, str]] = set()

  def add_rec(
    group: str,
    key: str,
    target_val: float,
    *,
    category: str,
    severity: str,
    confidence_score: float,
    title: str,
    reason: str,
    hard_min: float | None = None,
    hard_max: float | None = None,
  ) -> None:
    if (group, key) in emitted_keys:
      return
    spec = _ADVISOR_SCHEMA_MAP.get((group, key))
    if not spec:
      return
    cur = _cur_ntune(current_ntune, group, key)
    rec = _snap_ntune(group, key, target_val, hard_min=hard_min, hard_max=hard_max)
    step = float(spec.get("step", 0.05))
    delta = rec - cur
    if abs(delta) < max(step * 0.4, 1e-6):
      return
    # Prevent duplicate stacking when user already applied an adjustment in the same direction
    # relative to the newest analyzed trip's config snapshot (must drive with new setting first).
    snap_grp = latest_snap_ntune.get(group) if isinstance(latest_snap_ntune, dict) else None
    if isinstance(snap_grp, dict) and key in snap_grp:
      snap_val = _finite_or_none(snap_grp.get(key))
      if snap_val is not None:
        already_moved = cur - snap_val
        if (delta > 0.0 and already_moved >= step * 0.5) or (delta < 0.0 and already_moved <= -step * 0.5):
          return
    emitted_keys.add((group, key))
    recommendations.append({
      "id": f"{group}:{key}",
      "group": group,
      "key": key,
      "label": spec.get("label", key),
      "unit": spec.get("unit", ""),
      "kind": spec.get("kind", "float"),
      "step": step,
      "current": round(cur, 4),
      "recommended": round(rec, 4),
      "delta": round(rec - cur, 4),
      "category": category,
      "severity": severity,
      "confidence": _confidence_label(confidence_score),
      "title": title,
      "reason": reason,
    })

  low_b = bands_agg["low_0_30"]
  mid_b = bands_agg["mid_30_60"]
  high_b = bands_agg["high_60_plus"]
  lm_time = low_b["time_s"] + mid_b["time_s"]

  # 1. Mid-speed steering oscillation -> angleRateScale down (never below 0.90; low-speed <30kph turns are naturally noisy)
  osc_worst = 0.0
  if mid_b["time_s"] >= 15.0:
    osc_worst = max(osc_worst, mid_b["osc_per_min"])
  if low_b["time_s"] >= 60.0 and low_b["osc_per_min"] >= 38.0:
    osc_worst = max(osc_worst, low_b["osc_per_min"])
  if lm_time >= 20.0:
    cur_ars = _cur_ntune(current_ntune, "common", "angleRateScale")
    if osc_worst >= 18.0:
      if cur_ars > 0.90 + 1e-6:
        drop = 0.10 if osc_worst >= 26.0 else 0.05
        add_rec(
          "common",
          "angleRateScale",
          cur_ars - drop,
          category="조향",
          severity="high" if osc_worst >= 26.0 else "medium",
          confidence_score=min(1.0, lm_time / 120.0),
          title="중속 핸들 진동 완화",
          reason=f"중속 조향 진동 최대 {osc_worst:.1f}회/분(기준 18 미만) 감지 → 핸들 반응 속도를 {drop:.2f} 낮춰 흔들림을 줄입니다 (안전 하한 0.90).",
          hard_min=0.90,
        )
    elif high_b["time_s"] >= 30.0 and cur_ars < 0.99 and (
      (high_b["angle_err_rms_deg"] >= 1.8 and high_b["osc_per_min"] < 12.0)
      or (cur_ars <= 0.85 + 1e-6 and high_b["angle_err_rms_deg"] >= 0.35)
    ):
      add_rec(
        "common",
        "angleRateScale",
        max(0.95, cur_ars + 0.05) if cur_ars < 0.85 else cur_ars + 0.05,
        category="조향",
        severity="medium" if cur_ars < 0.85 else "low",
        confidence_score=min(1.0, high_b["time_s"] / 120.0),
        title="고속 조향 추종 응답 복원",
        reason=f"고속 각도 오차 RMS {high_b['angle_err_rms_deg']:.2f}°(현재 배율 {cur_ars:.2f}x) → 핸들 반응 속도를 올려 고속 추종 지연을 해소합니다.",
        hard_max=1.05,
      )
    else:
      checks_ok.append(f"저·중속 조향 안정 (진동 최대 {osc_worst:.1f}회/분)")

  # 2. Straight steering bias -> cameraYawTrimDeg conservative trim
  if straight_bias_w >= 30.0 or high_b["time_s"] >= 30.0:
    high_mean = high_b["angle_err_mean_deg"]
    if abs(straight_bias_deg) >= 1.2 or (high_b["time_s"] >= 30.0 and abs(high_mean) >= 0.8):
      cur_yaw = _cur_ntune(current_ntune, "common", "cameraYawTrimDeg")
      ref_bias = straight_bias_deg if abs(straight_bias_deg) >= 1.2 else high_mean
      step_yaw = 0.10 if abs(ref_bias) >= 2.2 else 0.05
      direction = 1.0 if ref_bias > 0.0 else -1.0
      side_txt = "좌측" if ref_bias > 0.0 else "우측"
      adj_txt = "우측(+)" if direction > 0.0 else "좌측(-)"
      add_rec(
        "common",
        "cameraYawTrimDeg",
        cur_yaw + direction * step_yaw,
        category="조향",
        severity="medium",
        confidence_score=min(1.0, max(straight_bias_w, high_b["time_s"]) / 180.0),
        title=f"직진 {side_txt} 편향 미세 보정",
        reason=f"직진 평균 편향 {straight_bias_deg:+.2f}°(고속 평균오차 {high_mean:+.2f}°) → 장착 각도 보정을 {adj_txt} {step_yaw:.2f}° 미세 조정합니다.",
        hard_min=-0.50,
        hard_max=0.50,
      )
    else:
      checks_ok.append(f"직진 조향 편향 양호 ({straight_bias_deg:+.2f}°)")

  # 3. Steering saturation / high engaged curve lateral G / curve brake interventions -> curveSpeedFactor & angleMaxTorque
  sat_worst = max(
    (b["saturated_pct"] for b in bands_agg.values() if b["time_s"] >= 15.0),
    default=0.0,
  )
  eff_lat_g = engaged_peak_lat_g if has_engaged_lat_g else peak_lat_g
  lat_g_thresh = 0.34 if has_engaged_lat_g else 0.42
  over_slowing = gas_slow_per_10km >= 0.4
  if (sat_worst >= 15.0 or eff_lat_g >= lat_g_thresh or brake_curve_fast >= 2) and not over_slowing:
    cur_csf = _cur_ntune(current_ntune, "scc_v3", "curveSpeedFactor")
    inc = 0.15 if (sat_worst >= 25.0 or eff_lat_g >= (lat_g_thresh + 0.06) or brake_curve_fast >= 3) else 0.10
    if sat_worst >= 15.0:
      detail = f"조향 포화율 최대 {sat_worst:.1f}%"
    elif brake_curve_fast >= 2:
      detail = f"커브 진입 중 운전자 감속 개입 {brake_curve_fast}회"
    else:
      detail = f"인게이지 최대 횡가속 {eff_lat_g:.2f}G"
    if cur_csf < 1.15 - 1e-6:
      add_rec(
        "scc_v3",
        "curveSpeedFactor",
        cur_csf + inc,
        category="안전",
        severity="high" if sat_worst >= 25.0 else "medium",
        confidence_score=min(1.0, max(total_lat_s / 180.0, brake_curve_fast / 3.0)),
        title="커브 진입 감속 여유 확대",
        reason=f"{detail} 감지 → 커브 자동 감속 민감도를 +{inc:.2f} 높여 급커브에서 조향 여유를 확보합니다 (상한 1.15).",
        hard_max=1.15,
      )
    cur_max_tq = _cur_ntune(current_ntune, "common", "angleMaxTorque")
    if sat_worst >= 15.0 and cur_max_tq < 245.0:
      add_rec(
        "common",
        "angleMaxTorque",
        cur_max_tq + 10.0,
        category="조향",
        severity="medium",
        confidence_score=min(1.0, total_lat_s / 180.0),
        title="곡선 최대 조향 힘 보강",
        reason=f"조향 포화율 {sat_worst:.1f}% 발생 중 현재 상한({cur_max_tq:.0f})이 기본치(250)보다 낮습니다 → +10 상향 권장.",
        hard_max=250.0,
      )

  # 4. Frequent meaningful driver steering corrections (excludes light hand rests & blinker turns)
  if total_distance_km >= 2.0 and effective_steer_ovr >= 3 and steer_overrides_per_10km >= 4.0:
    cur_min_tq = _cur_ntune(current_ntune, "common", "angleMinTorque")
    if cur_min_tq > 15.0:
      drop_tq = 10.0 if override_avg_tq >= 150.0 else 5.0
      ovr_tag = "실제 조향 교정 개입(손 얹힘·깜빡이 제외)" if has_classified_steer else "핸들 개입"
      add_rec(
        "common",
        "angleMinTorque",
        cur_min_tq - drop_tq,
        category="조향",
        severity="low",
        confidence_score=min(1.0, total_distance_km / 10.0),
        title="수동 핸들 개입 감각 가볍게",
        reason=f"10km당 {ovr_tag} {steer_overrides_per_10km:.1f}회(총 {effective_steer_ovr}회, 평균 토크 {override_avg_tq:.0f}) → 개입 저항을 -{drop_tq:.0f} 낮춰 부드럽게 수정할 수 있게 합니다.",
        hard_min=15.0,
      )

  # 5. Pre-stop jerk -> stoppingDecelRate (pure comma 4 auto-stops only)
  if auto_stop_count >= 2:
    if avg_pre_stop_jerk >= 2.2 or pre_stop_jerk_max >= 3.2:
      cur_sdr = _cur_ntune(current_ntune, "scc_v3", "stoppingDecelRate")
      drop_sdr = 0.15 if (avg_pre_stop_jerk >= 2.8 or pre_stop_jerk_max >= 4.2) else 0.10
      add_rec(
        "scc_v3",
        "stoppingDecelRate",
        cur_sdr - drop_sdr,
        category="정차",
        severity="high" if avg_pre_stop_jerk >= 2.8 else "medium",
        confidence_score=min(1.0, auto_stop_count / 5.0),
        title="정차 직전 울컥거림(저크) 완화",
        reason=f"순수 자동정차 {auto_stop_count}회 평균 저크 {avg_pre_stop_jerk:.2f} m/s³(최대 {pre_stop_jerk_max:.2f}) → 정차 직전 감속 기울기를 -{drop_sdr:.2f} 낮춰 부드럽게 정지합니다.",
        hard_min=0.40,
      )
    elif auto_stop_count >= 3 and avg_pre_stop_jerk <= 0.9 and pre_stop_jerk_max <= 1.5:
      cur_sdr = _cur_ntune(current_ntune, "scc_v3", "stoppingDecelRate")
      if cur_sdr < 0.70:
        add_rec(
          "scc_v3",
          "stoppingDecelRate",
          cur_sdr + 0.05,
          category="정차",
          severity="low",
          confidence_score=min(1.0, auto_stop_count / 5.0),
          title="정차 마무리 응답 소폭 개선",
          reason=f"순수 자동정차 저크가 매우 안정적(평균 {avg_pre_stop_jerk:.2f} m/s³) → stoppingDecelRate를 +0.05 복원해 정지선 밀림을 줄입니다.",
          hard_max=0.80,
        )
      else:
        checks_ok.append(f"자동정차 저크 부드러움 (평균 {avg_pre_stop_jerk:.2f} m/s³)")
    else:
      checks_ok.append(f"자동정차 저크 양호 (평균 {avg_pre_stop_jerk:.2f} m/s³)")

  # 6. Lead stop distance -> stopDistance (pure comma 4 auto-stops only; dynamic-gap aware)
  dyn_gap_on = _cur_ntune(current_ntune, "scc_v3", "dynamicAutoGap") >= 0.5
  if auto_lead_stop_count >= 2 and avg_stop_dist_m is not None:
    low_min_thr = 3.4 if dyn_gap_on else 3.9
    low_avg_thr = 3.7 if dyn_gap_on else 4.3
    sd_hard_max = 5.6 if dyn_gap_on else 6.0
    high_avg_thr = 5.6 if dyn_gap_on else 6.2
    high_min_thr = 4.6 if dyn_gap_on else 5.0
    sd_hard_min = 4.5 if dyn_gap_on else 4.8
    if (stop_dist_min is not None and stop_dist_min < low_min_thr) or avg_stop_dist_m < low_avg_thr:
      cur_sd = _cur_ntune(current_ntune, "scc_v3", "stopDistance")
      inc_sd = 0.5 if (stop_dist_min is not None and stop_dist_min < 3.4) else 0.3
      min_txt = f", 최소 {stop_dist_min:.1f}m" if stop_dist_min is not None else ""
      add_rec(
        "scc_v3",
        "stopDistance",
        cur_sd + inc_sd,
        category="정차",
        severity="high" if (stop_dist_min is not None and stop_dist_min < 3.4) else "medium",
        confidence_score=min(1.0, auto_lead_stop_count / 4.0),
        title="선행차 정차 거리 여유 확보",
        reason=f"순수 자동정차 {auto_lead_stop_count}회 평균 {avg_stop_dist_m:.1f}m{min_txt}로 가까움 → 앞차 정차 거리를 +{inc_sd:.1f}m 늘립니다.",
        hard_max=sd_hard_max,
      )
    elif auto_lead_stop_count >= 3 and avg_stop_dist_m > high_avg_thr and (stop_dist_min is None or stop_dist_min > high_min_thr):
      cur_sd = _cur_ntune(current_ntune, "scc_v3", "stopDistance")
      if cur_sd > 5.05:
        add_rec(
          "scc_v3",
          "stopDistance",
          cur_sd - 0.3,
          category="정차",
          severity="low",
          confidence_score=min(1.0, auto_lead_stop_count / 4.0),
          title="선행차 정차 거리 적정화",
          reason=f"순수 자동정차 평균 {avg_stop_dist_m:.1f}m로 다소 멂 → 앞차 정차 거리를 -0.3m 줄여 끼어들기를 방지합니다.",
          hard_min=sd_hard_min,
        )
      else:
        checks_ok.append(f"자동정차 거리 적정 (평균 {avg_stop_dist_m:.1f}m)")
    else:
      checks_ok.append(f"자동정차 거리 적정 (평균 {avg_stop_dist_m:.1f}m)")

  # 7. Hard braking / context-filtered brake interventions -> comportBrake & followDistanceFactor & decelTargetFactor
  total_brk_ev = hard_brake_count + effective_brake_int
  if total_distance_km >= 2.0 and total_brk_ev >= 3 and (hard_brakes_per_10km >= 3.0 or brake_int_per_10km >= 3.0):
    cur_cb = _cur_ntune(current_ntune, "scc_v3", "comportBrake")
    if cur_cb < 2.68:
      brk_lbl = "앞차 감속지연 개입" if has_classified_long_int else "브레이크 개입"
      add_rec(
        "scc_v3",
        "comportBrake",
        cur_cb + 0.05,
        category="가감속",
        severity="medium",
        confidence_score=min(1.0, total_distance_km / 10.0),
        title="감속 시작 시점 여유롭게 조정",
        reason=f"급감속 {hard_brake_count}회 · {brk_lbl} {effective_brake_int}회 (10km당 {max(hard_brakes_per_10km, brake_int_per_10km):.1f}회) → 감속 부드러움을 +0.05 높여 미리 감속합니다.",
        hard_max=2.70,
      )
    if (hard_brakes_per_10km + brake_int_per_10km) >= 5.0:
      cur_fdf = _cur_ntune(current_ntune, "scc_v3", "followDistanceFactor")
      if cur_fdf < 1.18:
        add_rec(
          "scc_v3",
          "followDistanceFactor",
          cur_fdf + 0.05,
          category="가감속",
          severity="medium",
          confidence_score=min(1.0, total_distance_km / 10.0),
          title="주행 차간거리 여유 확대",
          reason=f"빈번한 급감속/감속지연 개입 감지(총 {total_brk_ev}회) → 차간거리 배율을 +0.05 늘려 제동 여유를 확보합니다.",
          hard_max=1.20,
        )
  elif total_distance_km >= 2.0:
    checks_ok.append(f"감속·브레이크 안정 (10km당 급감속 {hard_brakes_per_10km:.1f}회, 감속개입 {brake_int_per_10km:.1f}회)")

  if total_long_s >= 60.0 and decel_err_rms >= 0.45 and hard_brake_count >= 2:
    cur_dtf = _cur_ntune(current_ntune, "scc_v3", "decelTargetFactor")
    if cur_dtf > 0.90:
      add_rec(
        "scc_v3",
        "decelTargetFactor",
        cur_dtf - 0.04,
        category="가감속",
        severity="low",
        confidence_score=min(1.0, total_long_s / 180.0),
        title="감속 반응 과민도 완화",
        reason=f"감속 추종 오차 RMS {decel_err_rms:.2f} m/s² + 급감속 {hard_brake_count}회 → 감속 반응 배율을 -0.04 낮춰 부드럽게 추종합니다.",
        hard_min=0.86,
      )

  # 8. Repeated slow-accel gas interventions -> accelTargetFactor
  if total_distance_km >= 2.0 and gas_slow_accel >= 3 and gas_slow_per_10km >= 3.0:
    cur_atf = _cur_ntune(current_ntune, "scc_v3", "accelTargetFactor")
    if cur_atf < 1.14:
      add_rec(
        "scc_v3",
        "accelTargetFactor",
        cur_atf + 0.04,
        category="가감속",
        severity="low",
        confidence_score=min(1.0, total_distance_km / 10.0),
        title="가속 답답함 해소 (반응 소폭 상향)",
        reason=f"앞차 여유 구간에서 가속 보완 개입 {gas_slow_accel}회(10km당 {gas_slow_per_10km:.1f}회) 감지 → 가속 반응 배율을 +0.04 올려 경쾌하게 추종합니다.",
        hard_max=1.16,
      )

  # 9. Road slip detected while slip guard OFF -> enable ev4SlipCurveGuard
  if chassis_slip_events >= 1 and _cur_ntune(current_ntune, "scc_v3", "ev4SlipCurveGuard") < 0.5:
    add_rec(
      "scc_v3",
      "ev4SlipCurveGuard",
      1.0,
      category="안전",
      severity="high",
      confidence_score=0.9,
      title="미끄러운 노면 커브 안전 감속 활성화",
      reason=f"4륜 슬립 {chassis_slip_events}회(최대 편차 {max_slip_pct:.1f}%)가 감지되었습니다 → 노면 슬립 시 커브 감속 보호를 켜는 것을 강력 권장합니다.",
    )

  # 10. EV4 stock FCA/AEB firing during openpilot longitudinal control -> raise followDistanceFactor
  if stock_aeb_engaged_total >= 1 or stock_fcw_engaged_total >= 2:
    cur_fdf = _cur_ntune(current_ntune, "scc_v3", "followDistanceFactor")
    if cur_fdf < 1.18:
      add_rec(
        "scc_v3",
        "followDistanceFactor",
        cur_fdf + 0.05,
        category="안전",
        severity="high",
        confidence_score=0.95,
        title="순정 FCA/AEB 개입 감지 — 차간거리 확대",
        reason=f"제어 중 EV4 순정 전방충돌 경고 {stock_fcw_engaged_total}회 · 긴급제동 {stock_aeb_engaged_total}회 감지 → 차간거리 배율을 +0.05 상향 권장합니다.",
        hard_max=1.20,
      )

  gap_feedback_out: dict[str, Any] = {}
  for g in (1, 2, 3, 4):
    ga = gap_agg[str(g)]
    act_s = ga["active_s"]
    sc = ga["stop_count"]
    mins = max(act_s / 600.0, 0.05)
    gas_r = (ga["gas_lead_override_count"] / mins) if act_s >= 30.0 else 0.0
    brk_r = (ga["brake_lead_override_count"] / mins) if act_s >= 30.0 else 0.0
    s_avg = (ga["stop_d_sum"] / sc) if sc > 0 else None
    s_min = ga["stop_d_min_m"]
    if act_s < 30.0 and sc < 2:
      v_code, v_lbl = "insufficient_data", "데이터 부족"
    elif (ga["stock_fcw_count"] + ga["stock_aeb_count"]) > 0 or brk_r >= 4.0 or (s_min is not None and s_min < 3.0):
      v_code, v_lbl = "too_close", "너무 가까움"
    elif gas_r >= 6.0 or (s_avg is not None and s_avg > 5.8 and g <= 2):
      v_code, v_lbl = "too_far", "너무 멂"
    else:
      v_code, v_lbl = "good", "적정"
    gap_feedback_out[str(g)] = {
      "gap": g,
      "active_s": _r(act_s, 1),
      "lead_s": _r(ga["lead_s"], 1),
      "thw_avg_s": _r(ga["thw_sum_w"] / ga["thw_w"], 2) if ga["thw_w"] > 0.0 else None,
      "thw_min_s": _r(ga["thw_min_s"], 2) if ga["thw_min_s"] is not None else None,
      "stop_count": sc,
      "stop_d_avg_m": _r(s_avg, 2) if s_avg is not None else None,
      "stop_d_min_m": _r(s_min, 2) if s_min is not None else None,
      "gas_override_per_10m": _r(gas_r, 1),
      "brake_override_per_10m": _r(brk_r, 1),
      "hard_decel_count": ga["hard_decel_count"],
      "stock_fcw_count": ga["stock_fcw_count"],
      "stock_aeb_count": ga["stock_aeb_count"],
      "cutin_count": ga["cutin_count"],
      "verdict": v_code,
      "verdict_label": v_lbl,
    }

  sev_rank = {"high": 0, "medium": 1, "low": 2}
  recommendations.sort(key=lambda r: (sev_rank.get(r["severity"], 3), r["category"], r["key"]))

  return {
    "scope": scope_norm,
    "live_included": live_included,
    "trips_analyzed": len(selected),
    "max_trips": max_n,
    "readiness": {
      "pct": readiness_pct,
      "level": readiness_level,
      "label": readiness_label,
      "distance_km": _r(total_distance_km, 2),
      "target_distance_km": 5.0,
      "engaged_s": _r(total_engaged_s, 1),
      "target_engaged_s": 300.0,
      "stops": int(auto_stop_count),
      "total_stops": int(stop_total_count),
      "driver_brake_stops": int(driver_brake_stop_count),
      "target_stops": 3,
      "duration_s": _r(total_duration_s, 1),
    },
    "intervention_summary": {
      "tuning_relevant_total": int(tuning_relevant_total),
      "routine_excluded_total": int(routine_excluded_total),
      "auto_stops": int(auto_stop_count),
      "driver_brake_stops": int(driver_brake_stop_count),
      "causes": causes_agg,
      "cause_labels": INTERVENTION_CAUSE_LABELS,
    },
    "metrics": {
      "straight_bias_deg": _r(straight_bias_deg, 2),
      "low_mid_osc_max": _r(osc_worst, 1),
      "saturated_pct_max": _r(sat_worst, 1),
      "steer_overrides": int(driver_steer_overrides),
      "steer_meaningful_overrides": int(effective_steer_ovr),
      "steer_overrides_per_10km": _r(steer_overrides_per_10km, 1),
      "avg_pre_stop_jerk": _r(avg_pre_stop_jerk, 2),
      "max_pre_stop_jerk": _r(pre_stop_jerk_max, 2),
      "avg_stop_dist_m": _r(avg_stop_dist_m, 2) if avg_stop_dist_m is not None else None,
      "min_stop_dist_m": _r(stop_dist_min, 2) if stop_dist_min is not None else None,
      "hard_brake_count": int(hard_brake_count),
      "driver_brake_interventions": int(driver_brake_interventions),
      "effective_brake_interventions": int(effective_brake_int),
      "gas_slow_accel_interventions": int(gas_slow_accel),
      "accel_err_rms": _r(accel_err_rms, 3),
      "decel_err_rms": _r(decel_err_rms, 3),
      "peak_lat_g": _r(peak_lat_g, 2),
      "chassis_slip_events": int(chassis_slip_events),
      "cutin_events": int(cutin_events),
      "live_steer_ratio": _r(live_steer_ratio, 2) if live_steer_ratio is not None else None,
      "fault_count": int(fault_count),
      "stock_fcw_count": int(stock_fcw_total),
      "stock_aeb_count": int(stock_aeb_total),
    },
    "gap_feedback": gap_feedback_out,
    "recommendations": recommendations,
    "checks_ok": checks_ok,
  }
