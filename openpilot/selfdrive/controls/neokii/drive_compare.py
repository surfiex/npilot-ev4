#!/usr/bin/env python3
"""3-Way Drive Compare (Shadow Mode) Logger for EV4 development & tuning.

Records separate lightweight per-drive comparison logs under `/data/ntune/drive_compare/`
splitting driving into three regimes:
  1. `engaged_ai`    : comma 4 actively controlling lateral / longitudinal without driver override
  2. `override`      : driver actively overriding steer / gas / brake while engaged
  3. `manual_shadow` : comma 4 NOT controlling; compares actual driver actions against live shadow
                       AI predictions (`modelV2.action.desiredCurvature`, `desiredAcceleration`,
                       `modelV2.laneLines`) at the exact same instant.
"""
from __future__ import annotations

from collections import deque
from datetime import datetime
import glob
import json
import math
import os
import re
import tempfile
from typing import Any

from openpilot.selfdrive.controls.ntune import CONF_PATH

COMPARE_SCHEMA_VERSION = 1
MAX_SAVED_COMPARES = 100
MAX_COMPARE_EVENTS = 60
COMPARE_FILENAME_RE = re.compile(r"^compare_[0-9]{8}_[0-9]{6}(?:_[0-9]{2})?\.json$")

_DRIVE_GEARS = frozenset({"drive", "sport", "low", "brake", "eco", "manumatic", "d", "s", "l", "b", "e", "m"})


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


def _is_forward_gear(gear_val: Any) -> bool:
  if gear_val is None:
    return True
  key = str(gear_val).strip().lower()
  if "." in key:
    key = key.rsplit(".", 1)[-1]
  if key in ("unknown", "-", "", "0"):
    return True
  return key in _DRIVE_GEARS


def _desire_name(model_v2: Any) -> str:
  if model_v2 is None:
    return "none"
  meta = getattr(model_v2, "meta", None)
  des = getattr(meta, "desire", None) if meta is not None else None
  if des is None:
    return "none"
  raw = str(des)
  if "." in raw:
    raw = raw.rsplit(".", 1)[-1]
  return raw or "none"


def _lane_center_cm(model_v2: Any) -> float | None:
  """Return car lateral offset from lane center in cm (+cm = car shifted RIGHT, -cm = shifted LEFT)."""
  if model_v2 is None:
    return None
  ll = getattr(model_v2, "laneLines", None)
  lp = getattr(model_v2, "laneLineProbs", None)
  if ll is None or lp is None or len(ll) < 3 or len(lp) < 3:
    return None
  if _finite(lp[1], 0.0) <= 0.5 or _finite(lp[2], 0.0) <= 0.5:
    return None
  ly_arr = getattr(ll[1], "y", None)
  ry_arr = getattr(ll[2], "y", None)
  if not ly_arr or not ry_arr:
    return None
  ly = _finite_or_none(ly_arr[0])
  ry = _finite_or_none(ry_arr[0])
  if ly is None or ry is None:
    return None
  width = ry - ly
  if not (2.2 <= width <= 5.5):
    return None
  # In modelV2, +y is RIGHT (left lane y < 0, right lane y > 0).
  # Midpoint > 0 means lane center is to the right -> car is shifted left (-cm).
  offset_cm = -(ly + ry) * 50.0
  if abs(offset_cm) > 150.0:
    return None
  return offset_cm


def _extract_lead(radar_state: Any) -> tuple[bool, float | None, float | None]:
  if radar_state is None:
    return False, None, None
  lead = getattr(radar_state, "leadOne", None)
  if lead is None:
    return False, None, None
  present = bool(getattr(lead, "status", getattr(lead, "present", False)))
  if not present:
    return False, None, None
  d_rel = _finite_or_none(getattr(lead, "dRel", None))
  v_rel = _finite_or_none(getattr(lead, "vRel", None))
  if d_rel is None or d_rel <= 0.0 or d_rel > 200.0:
    return False, None, None
  return True, d_rel, v_rel


class _WeightedStats:
  """O(1)-memory time-weighted streaming statistics."""

  __slots__ = ("count", "weight_s", "sum_w", "sum_abs_w", "sum_sq_w", "min_v", "max_v")

  def __init__(self) -> None:
    self.count: int = 0
    self.weight_s: float = 0.0
    self.sum_w: float = 0.0
    self.sum_abs_w: float = 0.0
    self.sum_sq_w: float = 0.0
    self.min_v: float | None = None
    self.max_v: float | None = None

  def add(self, val: float, weight: float = 1.0) -> None:
    if not (math.isfinite(val) and math.isfinite(weight) and weight > 0.0):
      return
    self.count += 1
    self.weight_s += weight
    self.sum_w += val * weight
    self.sum_abs_w += abs(val) * weight
    self.sum_sq_w += val * val * weight
    if self.min_v is None or val < self.min_v:
      self.min_v = val
    if self.max_v is None or val > self.max_v:
      self.max_v = val

  def to_dict(self, digits: int = 2) -> dict[str, Any]:
    if self.count == 0 or self.weight_s <= 0.0:
      return {
        "samples": 0,
        "time_s": 0.0,
        "mean": None,
        "abs_mean": None,
        "rms": None,
        "std": None,
        "min": None,
        "max": None,
      }
    mean = self.sum_w / self.weight_s
    abs_mean = self.sum_abs_w / self.weight_s
    ms = self.sum_sq_w / self.weight_s
    rms = math.sqrt(max(0.0, ms))
    var = max(0.0, ms - mean * mean)
    std = math.sqrt(var)
    return {
      "samples": int(self.count),
      "time_s": _r(self.weight_s, 1),
      "mean": _r(mean, digits),
      "abs_mean": _r(abs_mean, digits),
      "rms": _r(rms, digits),
      "std": _r(std, digits),
      "min": _r(self.min_v, digits) if self.min_v is not None else None,
      "max": _r(self.max_v, digits) if self.max_v is not None else None,
    }


class _LateralBucket:
  def __init__(self) -> None:
    self.time_s: float = 0.0
    self.distance_m: float = 0.0
    self.lane_center_cm = _WeightedStats()
    self.lane_center_city_cm = _WeightedStats()
    self.lane_center_hwy_cm = _WeightedStats()
    self.curv_err_straight = _WeightedStats()
    self.curv_err_gentle = _WeightedStats()
    self.curv_err_sharp = _WeightedStats()
    self.lat_a_diff_all = _WeightedStats()
    self.lat_a_diff_curve = _WeightedStats()
    self.curve_tightness_diff = _WeightedStats()  # |actual_curv| - |ai_curv| in curves (+ = tighter than AI)
    self.lat_accel_actual = _WeightedStats()
    self.steer_rate_abs = _WeightedStats()
    self.steer_torque_abs = _WeightedStats()
    self.steer_err_deg = _WeightedStats()  # active mode: actual - desired deg

  def to_dict(self) -> dict[str, Any]:
    return {
      "time_s": _r(self.time_s, 1),
      "distance_km": _r(self.distance_m / 1000.0, 3),
      "lane_center_cm": self.lane_center_cm.to_dict(1),
      "lane_center_city_cm": self.lane_center_city_cm.to_dict(1),
      "lane_center_hwy_cm": self.lane_center_hwy_cm.to_dict(1),
      "curv_err_straight_rad_m": self.curv_err_straight.to_dict(5),
      "curv_err_gentle_rad_m": self.curv_err_gentle.to_dict(5),
      "curv_err_sharp_rad_m": self.curv_err_sharp.to_dict(5),
      "lat_accel_diff_ms2": self.lat_a_diff_all.to_dict(3),
      "lat_accel_diff_curve_ms2": self.lat_a_diff_curve.to_dict(3),
      "curve_tightness_rad_m": self.curve_tightness_diff.to_dict(5),
      "lat_accel_actual_ms2": self.lat_accel_actual.to_dict(2),
      "steer_rate_abs_dps": self.steer_rate_abs.to_dict(1),
      "steer_torque_abs": self.steer_torque_abs.to_dict(1),
      "steer_err_deg": self.steer_err_deg.to_dict(2),
    }


class _LongitudinalBucket:
  def __init__(self) -> None:
    self.time_s: float = 0.0
    self.distance_m: float = 0.0
    self.accel_diff_all = _WeightedStats()     # a_ego - ai_accel
    self.accel_diff_accel = _WeightedStats()   # when ai_accel > 0.2
    self.accel_diff_cruise = _WeightedStats()  # when -0.2 <= ai_accel <= 0.2
    self.accel_diff_decel = _WeightedStats()   # when ai_accel < -0.2
    self.accel_diff_lead_closing = _WeightedStats()
    self.a_ego_stats = _WeightedStats()
    self.headway_s = _WeightedStats()          # dRel / vEgo when v >= 5 m/s
    self.brake_init_ttc_s = _WeightedStats()   # TTC at closing-lead brake initiation
    self.brake_init_dist_m = _WeightedStats()  # dRel at closing-lead brake initiation
    self.hard_brake_count: int = 0

  def to_dict(self) -> dict[str, Any]:
    return {
      "time_s": _r(self.time_s, 1),
      "distance_km": _r(self.distance_m / 1000.0, 3),
      "accel_diff_ms2": self.accel_diff_all.to_dict(3),
      "accel_diff_when_ai_accel_ms2": self.accel_diff_accel.to_dict(3),
      "accel_diff_when_ai_cruise_ms2": self.accel_diff_cruise.to_dict(3),
      "accel_diff_when_ai_decel_ms2": self.accel_diff_decel.to_dict(3),
      "accel_diff_lead_closing_ms2": self.accel_diff_lead_closing.to_dict(3),
      "a_ego_ms2": self.a_ego_stats.to_dict(2),
      "headway_s": self.headway_s.to_dict(2),
      "brake_init_ttc_s": self.brake_init_ttc_s.to_dict(2),
      "brake_init_dist_m": self.brake_init_dist_m.to_dict(1),
      "hard_brake_count": int(self.hard_brake_count),
    }


class _GapCompareBucket:
  """Manual vs comma GAP 1~4 headway & stop distance comparison bucket."""

  def __init__(self) -> None:
    self.time_s: float = 0.0
    self.headway_s = _WeightedStats()
    self.low_headway_s = _WeightedStats()
    self.city_headway_s = _WeightedStats()
    self.high_headway_s = _WeightedStats()
    self.stop_dist_m = _WeightedStats()

  def to_dict(self) -> dict[str, Any]:
    return {
      "time_s": _r(self.time_s, 1),
      "headway_s": self.headway_s.to_dict(2),
      "low_headway_s": self.low_headway_s.to_dict(2),
      "city_headway_s": self.city_headway_s.to_dict(2),
      "high_headway_s": self.high_headway_s.to_dict(2),
      "stop_dist_m": self.stop_dist_m.to_dict(2),
    }


def get_compare_dir(conf_path: str | None = None) -> str:
  base = conf_path if conf_path is not None else CONF_PATH
  return os.path.join(base, "drive_compare")


def validate_compare_name(name: str) -> str:
  if not isinstance(name, str) or not COMPARE_FILENAME_RE.match(name):
    raise ValueError(f"Invalid compare log filename: {name!r}")
  return name


def _safe_compare_path(compare_dir: str, name: str) -> str:
  valid = validate_compare_name(name)
  real_dir = os.path.realpath(compare_dir)
  real_target = os.path.realpath(os.path.join(real_dir, valid))
  if not real_target.startswith(real_dir + os.sep):
    raise ValueError(f"Invalid compare path traversal: {name!r}")
  return real_target


def atomic_write_compare_log(path: str, payload: dict[str, Any]) -> None:
  parent = os.path.dirname(os.path.abspath(path))
  os.makedirs(parent, exist_ok=True)
  tmp_path: str | None = None
  try:
    with tempfile.NamedTemporaryFile(
      mode="w",
      dir=parent,
      prefix=".compare_",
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


def prune_compare_logs(compare_dir: str, max_keep: int = MAX_SAVED_COMPARES) -> int:
  if max_keep < 0 or not os.path.isdir(compare_dir):
    return 0
  try:
    names = sorted(
      [n for n in os.listdir(compare_dir) if COMPARE_FILENAME_RE.match(n)],
      reverse=True,
    )
  except OSError:
    return 0
  removed = 0
  for old_name in names[max_keep:]:
    try:
      os.unlink(_safe_compare_path(compare_dir, old_name))
      removed += 1
    except Exception:
      pass
  return removed


def read_compare_log(compare_dir: str, name: str) -> dict[str, Any]:
  path = _safe_compare_path(compare_dir, name)
  if not os.path.isfile(path):
    raise FileNotFoundError(name)
  with open(path, "r", encoding="utf-8") as f:
    data = json.load(f)
  if isinstance(data, dict):
    data.setdefault("filename", name)
  return data


def delete_compare_log(compare_dir: str, name: str) -> bool:
  path = _safe_compare_path(compare_dir, name)
  if not os.path.isfile(path):
    return False
  os.unlink(path)
  return True


def list_compare_logs(compare_dir: str) -> list[dict[str, Any]]:
  if not os.path.isdir(compare_dir):
    return []
  try:
    names = sorted(
      [n for n in os.listdir(compare_dir) if COMPARE_FILENAME_RE.match(n)],
      reverse=True,
    )
  except OSError:
    return []
  items: list[dict[str, Any]] = []
  for name in names:
    try:
      data = read_compare_log(compare_dir, name)
      meta = data.get("meta") if isinstance(data.get("meta"), dict) else {}
      summ = data.get("summary") if isinstance(data.get("summary"), dict) else {}
      lat = data.get("lateral_compare") if isinstance(data.get("lateral_compare"), dict) else {}
      ev_counts = data.get("event_counts") if isinstance(data.get("event_counts"), dict) else {}
      items.append({
        "name": name,
        "id": str(data.get("id") or os.path.splitext(name)[0]),
        "started_at": meta.get("started_at"),
        "ended_at": meta.get("ended_at"),
        "duration_s": _r(meta.get("duration_s"), 1),
        "moving_s": _r(summ.get("moving_s"), 1),
        "distance_km": _r(summ.get("distance_km"), 2),
        "car": str(meta.get("car") or ""),
        "git_commit": str(meta.get("git_commit") or ""),
        "lat_ai_pct": _r(summ.get("lat_ai_pct"), 1),
        "lat_override_pct": _r(summ.get("lat_override_pct"), 1),
        "lat_manual_pct": _r(summ.get("lat_manual_pct"), 1),
        "long_ai_pct": _r(summ.get("long_ai_pct"), 1),
        "long_manual_pct": _r(summ.get("long_manual_pct"), 1),
        "ai_center_cm": ((lat.get("engaged_ai") or {}).get("lane_center_cm") or {}).get("mean"),
        "manual_center_cm": ((lat.get("manual_shadow") or {}).get("lane_center_cm") or {}).get("mean"),
        "event_total": int(sum(int(v or 0) for v in ev_counts.values())),
        "event_counts": ev_counts,
      })
    except Exception:
      continue
  return items


def build_dev_insights(payload: dict[str, Any]) -> list[str]:
  """Produce concise, strictly evidence-based Korean developer takeaways from a compare payload."""
  insights: list[str] = []
  lat = payload.get("lateral_compare") or {}
  lng = payload.get("longitudinal_compare") or {}
  evc = payload.get("event_counts") or {}

  ai_lc = ((lat.get("engaged_ai") or {}).get("lane_center_cm") or {})
  man_lc = ((lat.get("manual_shadow") or {}).get("lane_center_cm") or {})
  if (ai_lc.get("samples") or 0) >= 20 and (man_lc.get("samples") or 0) >= 20:
    ai_m = float(ai_lc["mean"])
    man_m = float(man_lc["mean"])
    diff = man_m - ai_m
    side = "우측" if diff >= 0 else "좌측"
    insights.append(
      f"직진 차로 위치: AI 평균 {ai_m:+.1f}cm(±{ai_lc.get('std', 0):.1f}) vs 수동 평균 {man_m:+.1f}cm(±{man_lc.get('std', 0):.1f}) "
      f"→ 수동이 {abs(diff):.1f}cm {side} 선호"
    )

  man_tight = ((lat.get("manual_shadow") or {}).get("curve_tightness_rad_m") or {})
  if (man_tight.get("samples") or 0) >= 15 and man_tight.get("mean") is not None:
    t_mean = float(man_tight["mean"])
    if abs(t_mean) >= 0.0005:
      verb = "더 안쪽(타이트)으로" if t_mean > 0 else "더 완만하게"
      insights.append(
        f"수동 커브 섀도우 비교: 운전자가 AI 목표 곡률보다 평균 {abs(t_mean):.4f} rad/m {verb} 선회"
      )

  ai_hw = ((lng.get("engaged_ai") or {}).get("headway_s") or {})
  man_hw = ((lng.get("manual_shadow") or {}).get("headway_s") or {})
  if (ai_hw.get("samples") or 0) >= 20 and (man_hw.get("samples") or 0) >= 20:
    insights.append(
      f"앞차 차간시간: AI 평균 {ai_hw['mean']:.2f}s(최소 {ai_hw.get('min', 0):.2f}s) vs 수동 평균 {man_hw['mean']:.2f}s(최소 {man_hw.get('min', 0):.2f}s)"
    )

  man_lc_acc = ((lng.get("manual_shadow") or {}).get("accel_diff_lead_closing_ms2") or {})
  if (man_lc_acc.get("samples") or 0) >= 10 and man_lc_acc.get("mean") is not None:
    ad = float(man_lc_acc["mean"])
    if abs(ad) >= 0.25:
      tone = "더 강하게 먼저 감속" if ad < 0 else "더 완만하게 감속"
      insights.append(f"앞차 접근 감속(수동 섀도우): 운전자가 AI 예측보다 평균 {abs(ad):.2f} m/s² {tone}")

  ovr_lat = int(evc.get("steer_override", 0) or 0)
  ovr_brk = int(evc.get("brake_disengage", 0) or 0)
  ovr_gas = int(evc.get("gas_override", 0) or 0)
  man_div = sum(int(evc.get(k, 0) or 0) for k in ("manual_lat_div", "manual_turn_div", "manual_brake_div", "manual_accel_div"))
  if ovr_lat or ovr_brk or ovr_gas or man_div:
    insights.append(
      f"핵심 이벤트: 조향개입 {ovr_lat}회 · 브레이크해제 {ovr_brk}회 · 가속개입 {ovr_gas}회 · 수동 AI괴리 {man_div}회"
    )
  fcw_n = int(evc.get("stock_fcw", 0) or 0)
  aeb_n = int(evc.get("stock_aeb", 0) or 0)
  if fcw_n or aeb_n:
    insights.append(f"EV4 순정 FCA/AEB 감지: 전방충돌 경고 {fcw_n}회 · 긴급제동 {aeb_n}회")

  gc = payload.get("gap_compare") or {}
  man_stop = ((gc.get("manual_shadow") or {}).get("stop_dist_m") or {})
  if (man_stop.get("samples") or 0) >= 2 and man_stop.get("mean") is not None:
    parts = [f"수동 평균 {man_stop['mean']:.2f}m"]
    for g in (1, 2, 3, 4):
      gs = ((gc.get(f"gap_{g}") or {}).get("stop_dist_m") or {})
      if (gs.get("samples") or 0) >= 1 and gs.get("mean") is not None:
        parts.append(f"{g}단 {gs['mean']:.2f}m")
    if len(parts) > 1:
      insights.append("앞차 정차거리 비교: " + " vs ".join(parts))
  return insights


class DriveCompareAccumulator:
  """Real-time 10 Hz accumulator comparing engaged_ai vs override vs manual_shadow."""

  def __init__(
    self,
    *,
    started_ts: float,
    car: str = "",
    git_commit: str = "",
    filename: str = "",
  ) -> None:
    self.started_ts = float(started_ts)
    self.car = str(car or "")
    self.git_commit = str(git_commit or "")
    self.filename = filename or datetime.fromtimestamp(self.started_ts).strftime("compare_%Y%m%d_%H%M%S.json")
    self.id = os.path.splitext(self.filename)[0]

    self.duration_s: float = 0.0
    self.moving_s: float = 0.0
    self.distance_m: float = 0.0

    # Combined 4-way time/distance buckets (moving forward > 1.0 m/s)
    self.full_ai_s: float = 0.0
    self.lat_only_s: float = 0.0
    self.any_override_s: float = 0.0
    self.full_manual_s: float = 0.0

    self.lat_buckets: dict[str, _LateralBucket] = {
      "engaged_ai": _LateralBucket(),
      "override": _LateralBucket(),
      "manual_shadow": _LateralBucket(),
    }
    self.long_buckets: dict[str, _LongitudinalBucket] = {
      "engaged_ai": _LongitudinalBucket(),
      "override": _LongitudinalBucket(),
      "manual_shadow": _LongitudinalBucket(),
    }
    self.gap_compare: dict[str, _GapCompareBucket] = {
      k: _GapCompareBucket() for k in ("manual_shadow", "gap_1", "gap_2", "gap_3", "gap_4")
    }

    self.events: list[dict[str, Any]] = []
    self.event_counts: dict[str, int] = {
      "steer_override": 0,
      "brake_disengage": 0,
      "gas_override": 0,
      "manual_lat_div": 0,
      "manual_turn_div": 0,
      "manual_brake_div": 0,
      "manual_accel_div": 0,
      "stock_fcw": 0,
      "stock_aeb": 0,
    }

    # Pre-event 1.2s rolling context buffer (12 ticks at 10 Hz)
    self._pre_buf: deque[dict[str, Any]] = deque(maxlen=15)

    # Episode trackers
    self._steer_ovr: dict[str, Any] | None = None
    self._gas_ovr: dict[str, Any] | None = None
    self._prev_brake: bool = False
    self._prev_hard_brake: bool = False
    self._prev_ai_decel_lead: bool = False
    self._prev_stock_fcw: bool = False
    self._prev_stock_aeb: bool = False
    self._was_moving_stop: bool = False
    self._pre_stop_brake: bool = False
    self._prev_standstill: bool = False
    self._last_long_active_t: float = -99.0
    self._last_brake_disengage_t: float = -99.0

    # Manual-shadow sustained divergence trackers & cooldowns
    self._div_accum: dict[str, float] = {
      "manual_lat_div": 0.0,
      "manual_turn_div": 0.0,
      "manual_brake_div": 0.0,
      "manual_accel_div": 0.0,
    }
    self._div_last_emit: dict[str, float] = {
      "manual_lat_div": -99.0,
      "manual_turn_div": -99.0,
      "manual_brake_div": -99.0,
      "manual_accel_div": -99.0,
    }

  def _record_event(self, kind: str, data: dict[str, Any]) -> None:
    self.event_counts[kind] = int(self.event_counts.get(kind, 0)) + 1
    if len(self.events) >= MAX_COMPARE_EVENTS:
      return
    ev = {"t_s": _r(self.duration_s, 1), "kind": kind}
    ev.update(data)
    self.events.append(ev)

  def _pre_context(self) -> dict[str, Any]:
    if not self._pre_buf:
      return {}
    # Pick snapshot ~1.0s earlier (oldest in 15-tick ~1.5s deque)
    snap = self._pre_buf[0]
    return dict(snap)

  def _finalize_steer_override(self) -> None:
    ep = self._steer_ovr
    if ep is None:
      return
    self._steer_ovr = None
    # Ignore fleeting <0.2s light hand rest with tiny torque and tiny angle delta
    if ep["dur_s"] < 0.2 and ep["max_torque"] < 140.0 and ep["max_deg_diff"] < 2.0:
      return
    self._record_event("steer_override", {
      "dur_s": _r(ep["dur_s"], 2),
      "v_kph": _r(ep["v_kph"], 1),
      "context": ep["context"],
      "max_torque": _r(ep["max_torque"], 1),
      "max_steer_deg": _r(ep["max_steer_deg"], 1),
      "max_deg_diff": _r(ep["max_deg_diff"], 2),
      "max_lat_a_diff": _r(ep["max_lat_a_diff"], 2),
      "blinker": bool(ep["blinker"]),
      "desire": ep["desire"],
      "pre_1s": ep["pre_1s"],
    })

  def _finalize_gas_override(self) -> None:
    ep = self._gas_ovr
    if ep is None:
      return
    self._gas_ovr = None
    if ep["dur_s"] < 0.5:
      return
    self._record_event("gas_override", {
      "dur_s": _r(ep["dur_s"], 2),
      "v_kph": _r(ep["v_kph"], 1),
      "max_a_ego": _r(ep["max_a_ego"], 2),
      "ai_accel": _r(ep["ai_accel"], 2),
      "lead_d_m": _r(ep["lead_d_m"], 1) if ep["lead_d_m"] is not None else None,
      "pre_1s": ep["pre_1s"],
    })

  def feed(
    self,
    dt: float,
    *,
    car_state: Any = None,
    controls_state: Any = None,
    car_control: Any = None,
    model_v2: Any = None,
    long_plan: Any = None,
    radar_state: Any = None,
    navi_data: Any = None,
  ) -> None:
    if not (math.isfinite(dt) and 0.0 < dt <= 2.0):
      return
    self.duration_s += dt
    if car_state is None:
      return

    v_ego = max(0.0, _finite(getattr(car_state, "vEgo", 0.0), 0.0))
    a_ego = _finite(getattr(car_state, "aEgo", 0.0), 0.0)
    steer_deg = _finite(getattr(car_state, "steeringAngleDeg", 0.0), 0.0)
    steer_rate = _finite(getattr(car_state, "steeringRateDeg", 0.0), 0.0)
    steer_torque = abs(_finite(getattr(car_state, "steeringTorque", 0.0), 0.0))
    steer_pressed = bool(getattr(car_state, "steeringPressed", False))
    gas_pressed = bool(getattr(car_state, "gasPressed", False))
    brake_pressed = bool(getattr(car_state, "brakePressed", False))
    left_blink = bool(getattr(car_state, "leftBlinker", False))
    right_blink = bool(getattr(car_state, "rightBlinker", False))
    blinker = left_blink or right_blink
    forward_gear = _is_forward_gear(getattr(car_state, "gearShifter", None))

    lat_active = bool(getattr(car_control, "latActive", False)) if car_control is not None else False
    long_active = bool(getattr(car_control, "longActive", False)) if car_control is not None else False
    if long_active:
      self._last_long_active_t = self.duration_s

    # Actual curvature (rad/m)
    actual_curv = _finite_or_none(getattr(controls_state, "curvature", None)) if controls_state is not None else None
    if actual_curv is None and car_control is not None:
      actual_curv = _finite_or_none(getattr(car_control, "currentCurvature", None))

    # AI shadow predictions (modelV2 never resets when inactive!)
    action = getattr(model_v2, "action", None) if model_v2 is not None else None
    model_curv = _finite_or_none(getattr(action, "desiredCurvature", None)) if action is not None else None
    model_accel = _finite_or_none(getattr(action, "desiredAcceleration", None)) if action is not None else None
    lane_cm = _lane_center_cm(model_v2)
    desire = _desire_name(model_v2)

    # Active controller targets (for engaged_ai / override comparison)
    ctrl_desired_curv = (
      _finite_or_none(getattr(controls_state, "desiredCurvature", None))
      if (controls_state is not None and lat_active) else None
    )
    ai_curv = ctrl_desired_curv if (lat_active and ctrl_desired_curv is not None) else model_curv

    desired_steer_deg: float | None = None
    if controls_state is not None and lat_active:
      lat_st = getattr(controls_state, "lateralControlState", None)
      ang_st = getattr(lat_st, "angleState", None) if lat_st is not None else None
      if ang_st is not None:
        desired_steer_deg = _finite_or_none(getattr(ang_st, "steeringAngleDesiredDeg", None))

    plan_accel = (
      _finite_or_none(getattr(long_plan, "aTarget", None))
      if (long_plan is not None and long_active) else None
    )
    # In manual_shadow, longitudinalPlan resets to carState -> ALWAYS use pure modelV2 shadow accel!
    ai_accel = plan_accel if (long_active and plan_accel is not None) else model_accel

    lead_present, lead_d, lead_v_rel = _extract_lead(radar_state)
    lead_ttc = (lead_d / (-lead_v_rel)) if (lead_present and lead_d is not None and lead_v_rel is not None and lead_v_rel < -0.5) else None
    standstill = bool(getattr(car_state, "standstill", v_ego < 0.1))
    bars_now = int(_finite(getattr(getattr(car_state, "cruiseState", None), "leadDistanceBars", 0), 0))
    stock_fcw = bool(getattr(car_state, "stockFcw", False))
    stock_aeb = bool(getattr(car_state, "stockAeb", False))

    if not forward_gear:
      self._was_moving_stop = False
      self._pre_stop_brake = False
    else:
      if v_ego > 3.5:
        self._was_moving_stop = True
        self._pre_stop_brake = False
      elif v_ego > 2.0:
        self._was_moving_stop = True
      if 0.1 < v_ego <= 3.5 and brake_pressed:
        self._pre_stop_brake = True

    if stock_fcw and not self._prev_stock_fcw:
      self._record_event("stock_fcw", {
        "v_kph": _r(v_ego * 3.6, 1),
        "a_ego": _r(a_ego, 2),
        "lead_d_m": _r(lead_d, 1) if lead_d is not None else None,
        "lead_v_rel": _r(lead_v_rel, 2) if lead_v_rel is not None else None,
        "gap_bars": bars_now if 1 <= bars_now <= 4 else None,
        "long_active": bool(long_active),
        "brake_pressed": bool(brake_pressed),
        "pre_1s": self._pre_context(),
      })
    if stock_aeb and not self._prev_stock_aeb:
      self._record_event("stock_aeb", {
        "v_kph": _r(v_ego * 3.6, 1),
        "a_ego": _r(a_ego, 2),
        "lead_d_m": _r(lead_d, 1) if lead_d is not None else None,
        "lead_v_rel": _r(lead_v_rel, 2) if lead_v_rel is not None else None,
        "gap_bars": bars_now if 1 <= bars_now <= 4 else None,
        "long_active": bool(long_active),
        "brake_pressed": bool(brake_pressed),
        "pre_1s": self._pre_context(),
      })
    self._prev_stock_fcw = stock_fcw
    self._prev_stock_aeb = stock_aeb

    if standstill and not self._prev_standstill and self._was_moving_stop:
      if forward_gear and lead_present and lead_d is not None and 0.5 <= lead_d <= 15.0:
        if (not long_active) or brake_pressed or self._pre_stop_brake:
          self.gap_compare["manual_shadow"].stop_dist_m.add(lead_d, 1.0)
        elif 1 <= bars_now <= 4:
          self.gap_compare[f"gap_{bars_now}"].stop_dist_m.add(lead_d, 1.0)
      self._was_moving_stop = False
      self._pre_stop_brake = False
    self._prev_standstill = standstill

    dist_step = v_ego * dt
    self.distance_m += dist_step

    # Determine regimes when moving forward (> 1.0 m/s)
    moving = forward_gear and v_ego > 1.0
    if moving:
      self.moving_s += dt
      lat_mode = ("override" if steer_pressed else "engaged_ai") if lat_active else "manual_shadow"
      if long_active:
        long_mode = "override" if (gas_pressed or brake_pressed) else "engaged_ai"
      else:
        long_mode = "manual_shadow"

      if lat_mode == "override" or long_mode == "override":
        self.any_override_s += dt
      elif lat_mode == "engaged_ai" and long_mode == "engaged_ai":
        self.full_ai_s += dt
      elif lat_mode == "engaged_ai" and long_mode == "manual_shadow":
        self.lat_only_s += dt
      else:
        self.full_manual_s += dt

      # --- Lateral comparison metrics ---
      lb = self.lat_buckets[lat_mode]
      lb.time_s += dt
      lb.distance_m += dist_step
      lb.steer_rate_abs.add(abs(steer_rate), dt)
      lb.steer_torque_abs.add(steer_torque, dt)

      if lane_cm is not None and v_ego >= 5.0 and abs(steer_deg) < 15.0 and not blinker:
        lb.lane_center_cm.add(lane_cm, dt)
        if v_ego * 3.6 < 60.0:
          lb.lane_center_city_cm.add(lane_cm, dt)
        else:
          lb.lane_center_hwy_cm.add(lane_cm, dt)

      if desired_steer_deg is not None and v_ego >= 5.0:
        lb.steer_err_deg.add(steer_deg - desired_steer_deg, dt)

      lat_a_diff: float | None = None
      if actual_curv is not None:
        lb.lat_accel_actual.add(abs(actual_curv) * v_ego * v_ego, dt)
      if actual_curv is not None and ai_curv is not None and v_ego >= 3.0 and not blinker:
        c_err = actual_curv - ai_curv
        lat_a_diff = c_err * v_ego * v_ego
        lb.lat_a_diff_all.add(lat_a_diff, dt)
        ref_abs = max(abs(actual_curv), abs(ai_curv))
        if ref_abs < 0.002:
          lb.curv_err_straight.add(c_err, dt)
        elif ref_abs < 0.008:
          lb.curv_err_gentle.add(c_err, dt)
          lb.lat_a_diff_curve.add(lat_a_diff, dt)
          lb.curve_tightness_diff.add(abs(actual_curv) - abs(ai_curv), dt)
        else:
          lb.curv_err_sharp.add(c_err, dt)
          lb.lat_a_diff_curve.add(lat_a_diff, dt)
          lb.curve_tightness_diff.add(abs(actual_curv) - abs(ai_curv), dt)

      # --- Longitudinal comparison metrics ---
      gb = self.long_buckets[long_mode]
      gb.time_s += dt
      gb.distance_m += dist_step
      gb.a_ego_stats.add(a_ego, dt)

      is_hard_brk = a_ego < -2.5
      if is_hard_brk and not self._prev_hard_brake:
        gb.hard_brake_count += 1
      self._prev_hard_brake = is_hard_brk

      if ai_accel is not None:
        a_diff = a_ego - ai_accel
        gb.accel_diff_all.add(a_diff, dt)
        if ai_accel > 0.2:
          gb.accel_diff_accel.add(a_diff, dt)
        elif ai_accel < -0.2:
          gb.accel_diff_decel.add(a_diff, dt)
        else:
          gb.accel_diff_cruise.add(a_diff, dt)
        if lead_present and lead_v_rel is not None and lead_v_rel < -0.5 and lead_d is not None and lead_d <= 80.0:
          gb.accel_diff_lead_closing.add(a_diff, dt)

      if lead_present and lead_d is not None and v_ego >= 5.0:
        hw = lead_d / v_ego
        if 0.1 <= hw <= 10.0:
          gb.headway_s.add(hw, dt)

      gc_key: str | None = None
      if long_mode == "manual_shadow":
        gc_key = "manual_shadow"
      elif long_mode == "engaged_ai" and 1 <= bars_now <= 4:
        gc_key = f"gap_{bars_now}"
      if gc_key is not None:
        gcb = self.gap_compare[gc_key]
        gcb.time_s += dt
        if lead_present and lead_d is not None and v_ego >= 3.0:
          hw_g = lead_d / v_ego
          if 0.1 <= hw_g <= 10.0:
            gcb.headway_s.add(hw_g, dt)
            vk = v_ego * 3.6
            if vk < 30.0:
              gcb.low_headway_s.add(hw_g, dt)
            elif vk < 70.0:
              gcb.city_headway_s.add(hw_g, dt)
            else:
              gcb.high_headway_s.add(hw_g, dt)

      # Track closing-lead brake initiation TTC/dist in manual_shadow & engaged_ai
      if lead_present and lead_d is not None and lead_ttc is not None and lead_ttc <= 15.0:
        if long_mode == "manual_shadow" and brake_pressed and not self._prev_brake:
          gb.brake_init_ttc_s.add(lead_ttc, 1.0)
          gb.brake_init_dist_m.add(lead_d, 1.0)
        elif long_mode == "engaged_ai":
          ai_decel_now = a_ego <= -0.6
          if ai_decel_now and not self._prev_ai_decel_lead:
            gb.brake_init_ttc_s.add(lead_ttc, 1.0)
            gb.brake_init_dist_m.add(lead_d, 1.0)
          self._prev_ai_decel_lead = ai_decel_now
        else:
          self._prev_ai_decel_lead = False
      else:
        self._prev_ai_decel_lead = False

      # --- Episode Detection ---
      # 1) Steer override during latActive
      if lat_active and steer_pressed:
        deg_diff = abs(steer_deg - desired_steer_deg) if desired_steer_deg is not None else 0.0
        la_d = abs(lat_a_diff) if lat_a_diff is not None else 0.0
        if self._steer_ovr is None:
          ctx = "blinker" if blinker else (
            "turn" if (v_ego * 3.6 < 35.0 and abs(steer_deg) >= 35.0) else (
              "curve" if (actual_curv is not None and abs(actual_curv) >= 0.003) else "straight"
            )
          )
          self._steer_ovr = {
            "dur_s": dt,
            "v_kph": v_ego * 3.6,
            "context": ctx,
            "max_torque": steer_torque,
            "max_steer_deg": abs(steer_deg),
            "max_deg_diff": deg_diff,
            "max_lat_a_diff": la_d,
            "blinker": blinker,
            "desire": desire,
            "pre_1s": self._pre_context(),
          }
        else:
          ep = self._steer_ovr
          ep["dur_s"] += dt
          ep["max_torque"] = max(ep["max_torque"], steer_torque)
          ep["max_steer_deg"] = max(ep["max_steer_deg"], abs(steer_deg))
          ep["max_deg_diff"] = max(ep["max_deg_diff"], deg_diff)
          ep["max_lat_a_diff"] = max(ep["max_lat_a_diff"], la_d)
          ep["blinker"] = ep["blinker"] or blinker
      else:
        self._finalize_steer_override()

      # 2) Gas override during longActive
      if long_active and gas_pressed:
        if self._gas_ovr is None:
          self._gas_ovr = {
            "dur_s": dt,
            "v_kph": v_ego * 3.6,
            "max_a_ego": a_ego,
            "ai_accel": ai_accel if ai_accel is not None else 0.0,
            "lead_d_m": lead_d,
            "pre_1s": self._pre_context(),
          }
        else:
          self._gas_ovr["dur_s"] += dt
          self._gas_ovr["max_a_ego"] = max(self._gas_ovr["max_a_ego"], a_ego)
      else:
        self._finalize_gas_override()

      # 3) Brake disengage (pressed while longActive or within 0.5s after longActive dropped)
      if brake_pressed and not self._prev_brake:
        if (long_active or (self.duration_s - self._last_long_active_t) <= 0.5) and (self.duration_s - self._last_brake_disengage_t) >= 2.0:
          self._last_brake_disengage_t = self.duration_s
          if lead_present and lead_d is not None and lead_ttc is not None and lead_ttc <= 15.0:
            self.long_buckets["override"].brake_init_ttc_s.add(lead_ttc, 1.0)
            self.long_buckets["override"].brake_init_dist_m.add(lead_d, 1.0)
          self._record_event("brake_disengage", {
            "v_kph": _r(v_ego * 3.6, 1),
            "a_ego": _r(a_ego, 2),
            "ai_accel": _r(ai_accel, 2) if ai_accel is not None else None,
            "lead_d_m": _r(lead_d, 1) if lead_d is not None else None,
            "lead_v_rel": _r(lead_v_rel, 2) if lead_v_rel is not None else None,
            "ttc_s": _r(lead_ttc, 2) if lead_ttc is not None else None,
            "curv": _r(actual_curv, 5) if actual_curv is not None else None,
            "desire": desire,
            "pre_1s": self._pre_context(),
          })

      # 4) Manual-Shadow AI Disagreement Events (pure manual driving where driver & AI disagree >=0.5s)
      def _check_div(kind: str, cond: bool, payload: dict[str, Any], min_dur: float = 0.5, cooldown: float = 4.0) -> None:
        if cond:
          self._div_accum[kind] += dt
          if self._div_accum[kind] >= min_dur and (self.duration_s - self._div_last_emit[kind]) >= cooldown:
            self._div_last_emit[kind] = self.duration_s
            self._div_accum[kind] = 0.0
            self._record_event(kind, payload)
        else:
          self._div_accum[kind] = 0.0

      lat_div_cond = (
        lat_mode == "manual_shadow"
        and not blinker
        and v_ego >= 5.0
        and lat_a_diff is not None
        and abs(lat_a_diff) >= 0.85
      )
      _check_div("manual_lat_div", lat_div_cond, {
        "v_kph": _r(v_ego * 3.6, 1),
        "actual_curv": _r(actual_curv, 5) if actual_curv is not None else None,
        "ai_curv": _r(ai_curv, 5) if ai_curv is not None else None,
        "lat_a_diff": _r(lat_a_diff, 2) if lat_a_diff is not None else None,
        "lane_cm": _r(lane_cm, 1) if lane_cm is not None else None,
        "steer_deg": _r(steer_deg, 1),
      })

      turn_div_cond = (
        lat_mode == "manual_shadow"
        and 3.5 <= v_ego <= 10.0
        and abs(steer_deg) <= 220.0
        and actual_curv is not None
        and ai_curv is not None
        and max(abs(actual_curv), abs(ai_curv)) >= 0.015
        and abs(actual_curv - ai_curv) >= 0.012
      )
      _check_div("manual_turn_div", turn_div_cond, {
        "v_kph": _r(v_ego * 3.6, 1),
        "actual_curv": _r(actual_curv, 5) if actual_curv is not None else None,
        "ai_curv": _r(ai_curv, 5) if ai_curv is not None else None,
        "steer_deg": _r(steer_deg, 1),
        "blinker": blinker,
        "desire": desire,
      })

      brk_div_cond = (
        long_mode == "manual_shadow"
        and brake_pressed
        and a_ego <= -1.2
        and ai_accel is not None
        and ai_accel >= -0.3
      )
      _check_div("manual_brake_div", brk_div_cond, {
        "v_kph": _r(v_ego * 3.6, 1),
        "a_ego": _r(a_ego, 2),
        "ai_accel": _r(ai_accel, 2) if ai_accel is not None else None,
        "lead_d_m": _r(lead_d, 1) if lead_d is not None else None,
        "ttc_s": _r(lead_ttc, 2) if lead_ttc is not None else None,
      })

      acc_div_cond = (
        long_mode == "manual_shadow"
        and gas_pressed
        and a_ego >= 0.8
        and ai_accel is not None
        and ai_accel <= -0.5
      )
      _check_div("manual_accel_div", acc_div_cond, {
        "v_kph": _r(v_ego * 3.6, 1),
        "a_ego": _r(a_ego, 2),
        "ai_accel": _r(ai_accel, 2) if ai_accel is not None else None,
        "lead_d_m": _r(lead_d, 1) if lead_d is not None else None,
      })
    else:
      self._finalize_steer_override()
      self._finalize_gas_override()
      self._prev_hard_brake = False
      self._prev_ai_decel_lead = False
      for k in self._div_accum:
        self._div_accum[k] = 0.0

    self._prev_brake = brake_pressed

    # Update rolling pre-1s context snapshot
    self._pre_buf.append({
      "v_kph": _r(v_ego * 3.6, 1),
      "steer_deg": _r(steer_deg, 1),
      "ai_curv": _r(ai_curv, 5) if ai_curv is not None else None,
      "actual_curv": _r(actual_curv, 5) if actual_curv is not None else None,
      "a_ego": _r(a_ego, 2),
      "ai_accel": _r(ai_accel, 2) if ai_accel is not None else None,
      "lane_cm": _r(lane_cm, 1) if lane_cm is not None else None,
      "lead_d_m": _r(lead_d, 1) if lead_d is not None else None,
    })

  def to_dict(self, *, ended_ts: float, live: bool = False) -> dict[str, Any]:
    if not live:
      self._finalize_steer_override()
      self._finalize_gas_override()

    m_s = max(self.moving_s, 1e-6)
    lat_ai_s = self.lat_buckets["engaged_ai"].time_s
    lat_ov_s = self.lat_buckets["override"].time_s
    lat_mn_s = self.lat_buckets["manual_shadow"].time_s
    lng_ai_s = self.long_buckets["engaged_ai"].time_s
    lng_ov_s = self.long_buckets["override"].time_s
    lng_mn_s = self.long_buckets["manual_shadow"].time_s

    payload: dict[str, Any] = {
      "schema_version": COMPARE_SCHEMA_VERSION,
      "id": self.id,
      "filename": self.filename,
      "live": bool(live),
      "meta": {
        "started_ts": _r(self.started_ts, 3),
        "ended_ts": _r(ended_ts, 3),
        "started_at": datetime.fromtimestamp(self.started_ts).isoformat(timespec="seconds"),
        "ended_at": datetime.fromtimestamp(ended_ts).isoformat(timespec="seconds"),
        "duration_s": _r(self.duration_s, 1),
        "car": self.car,
        "git_commit": self.git_commit,
      },
      "summary": {
        "moving_s": _r(self.moving_s, 1),
        "distance_km": _r(self.distance_m / 1000.0, 3),
        "lat_ai_pct": _r((lat_ai_s / m_s) * 100.0, 1) if self.moving_s > 0 else 0.0,
        "lat_override_pct": _r((lat_ov_s / m_s) * 100.0, 1) if self.moving_s > 0 else 0.0,
        "lat_manual_pct": _r((lat_mn_s / m_s) * 100.0, 1) if self.moving_s > 0 else 0.0,
        "long_ai_pct": _r((lng_ai_s / m_s) * 100.0, 1) if self.moving_s > 0 else 0.0,
        "long_override_pct": _r((lng_ov_s / m_s) * 100.0, 1) if self.moving_s > 0 else 0.0,
        "long_manual_pct": _r((lng_mn_s / m_s) * 100.0, 1) if self.moving_s > 0 else 0.0,
        "combined_pct": {
          "full_ai": _r((self.full_ai_s / m_s) * 100.0, 1) if self.moving_s > 0 else 0.0,
          "lat_only": _r((self.lat_only_s / m_s) * 100.0, 1) if self.moving_s > 0 else 0.0,
          "override": _r((self.any_override_s / m_s) * 100.0, 1) if self.moving_s > 0 else 0.0,
          "full_manual": _r((self.full_manual_s / m_s) * 100.0, 1) if self.moving_s > 0 else 0.0,
        },
      },
      "lateral_compare": {k: b.to_dict() for k, b in self.lat_buckets.items()},
      "longitudinal_compare": {k: b.to_dict() for k, b in self.long_buckets.items()},
      "gap_compare": {k: b.to_dict() for k, b in self.gap_compare.items()},
      "event_counts": dict(self.event_counts),
      "events": list(self.events),
    }
    payload["dev_insights"] = build_dev_insights(payload)
    return payload


def _merge_stat_dicts(items: list[dict[str, Any]], digits: int = 2) -> dict[str, Any]:
  tot_samples = 0
  tot_w = 0.0
  sum_w = 0.0
  sum_abs_w = 0.0
  sum_sq_w = 0.0
  min_v: float | None = None
  max_v: float | None = None
  for st in items:
    if not isinstance(st, dict):
      continue
    w = _finite(st.get("time_s"), 0.0)
    n = int(st.get("samples") or 0)
    mean = _finite_or_none(st.get("mean"))
    abs_m = _finite_or_none(st.get("abs_mean"))
    rms = _finite_or_none(st.get("rms"))
    if n <= 0 or w <= 0.0 or mean is None:
      continue
    tot_samples += n
    tot_w += w
    sum_w += mean * w
    sum_abs_w += (abs_m if abs_m is not None else abs(mean)) * w
    sum_sq_w += ((rms * rms) if rms is not None else (mean * mean)) * w
    mn = _finite_or_none(st.get("min"))
    mx = _finite_or_none(st.get("max"))
    if mn is not None and (min_v is None or mn < min_v):
      min_v = mn
    if mx is not None and (max_v is None or mx > max_v):
      max_v = mx
  if tot_samples == 0 or tot_w <= 0.0:
    return {"samples": 0, "time_s": 0.0, "mean": None, "abs_mean": None, "rms": None, "std": None, "min": None, "max": None}
  mean_all = sum_w / tot_w
  ms_all = sum_sq_w / tot_w
  return {
    "samples": tot_samples,
    "time_s": _r(tot_w, 1),
    "mean": _r(mean_all, digits),
    "abs_mean": _r(sum_abs_w / tot_w, digits),
    "rms": _r(math.sqrt(max(0.0, ms_all)), digits),
    "std": _r(math.sqrt(max(0.0, ms_all - mean_all * mean_all)), digits),
    "min": _r(min_v, digits) if min_v is not None else None,
    "max": _r(max_v, digits) if max_v is not None else None,
  }


def aggregate_compare_logs(
  logs: list[dict[str, Any]],
  *,
  live_log: dict[str, Any] | None = None,
  max_trips: int = 10,
) -> dict[str, Any]:
  """Aggregate up to `max_trips` compare logs into a multi-drive 3-way development report."""
  max_n = max(1, min(100, int(max_trips)))
  selected: list[dict[str, Any]] = []
  live_name = ""
  if isinstance(live_log, dict) and _finite((live_log.get("meta") or {}).get("duration_s"), 0.0) >= 15.0:
    selected.append(live_log)
    live_name = str(live_log.get("filename") or "")
  for rep in logs:
    if len(selected) >= max_n:
      break
    if not isinstance(rep, dict):
      continue
    if live_name and str(rep.get("filename") or "") == live_name:
      continue
    if _finite((rep.get("meta") or {}).get("duration_s"), 0.0) < 15.0:
      continue
    selected.append(rep)

  moving_s = sum(_finite((r.get("summary") or {}).get("moving_s"), 0.0) for r in selected)
  dist_km = sum(_finite((r.get("summary") or {}).get("distance_km"), 0.0) for r in selected)
  regimes = ("engaged_ai", "override", "manual_shadow")

  lat_agg: dict[str, Any] = {}
  long_agg: dict[str, Any] = {}
  for reg in regimes:
    lat_items = [(r.get("lateral_compare") or {}).get(reg) or {} for r in selected]
    lat_agg[reg] = {
      "time_s": _r(sum(_finite(x.get("time_s"), 0.0) for x in lat_items), 1),
      "distance_km": _r(sum(_finite(x.get("distance_km"), 0.0) for x in lat_items), 3),
      "lane_center_cm": _merge_stat_dicts([x.get("lane_center_cm") or {} for x in lat_items], 1),
      "lane_center_city_cm": _merge_stat_dicts([x.get("lane_center_city_cm") or {} for x in lat_items], 1),
      "lane_center_hwy_cm": _merge_stat_dicts([x.get("lane_center_hwy_cm") or {} for x in lat_items], 1),
      "lat_accel_diff_ms2": _merge_stat_dicts([x.get("lat_accel_diff_ms2") or {} for x in lat_items], 3),
      "lat_accel_diff_curve_ms2": _merge_stat_dicts([x.get("lat_accel_diff_curve_ms2") or {} for x in lat_items], 3),
      "curve_tightness_rad_m": _merge_stat_dicts([x.get("curve_tightness_rad_m") or {} for x in lat_items], 5),
      "steer_err_deg": _merge_stat_dicts([x.get("steer_err_deg") or {} for x in lat_items], 2),
    }
    lng_items = [(r.get("longitudinal_compare") or {}).get(reg) or {} for r in selected]
    long_agg[reg] = {
      "time_s": _r(sum(_finite(x.get("time_s"), 0.0) for x in lng_items), 1),
      "distance_km": _r(sum(_finite(x.get("distance_km"), 0.0) for x in lng_items), 3),
      "accel_diff_ms2": _merge_stat_dicts([x.get("accel_diff_ms2") or {} for x in lng_items], 3),
      "accel_diff_lead_closing_ms2": _merge_stat_dicts([x.get("accel_diff_lead_closing_ms2") or {} for x in lng_items], 3),
      "headway_s": _merge_stat_dicts([x.get("headway_s") or {} for x in lng_items], 2),
      "brake_init_ttc_s": _merge_stat_dicts([x.get("brake_init_ttc_s") or {} for x in lng_items], 2),
      "brake_init_dist_m": _merge_stat_dicts([x.get("brake_init_dist_m") or {} for x in lng_items], 1),
      "hard_brake_count": int(sum(int(x.get("hard_brake_count") or 0) for x in lng_items)),
    }

  gap_keys = ("manual_shadow", "gap_1", "gap_2", "gap_3", "gap_4")
  gap_agg: dict[str, Any] = {}
  for gk in gap_keys:
    g_items = [(r.get("gap_compare") or {}).get(gk) or {} for r in selected]
    gap_agg[gk] = {
      "time_s": _r(sum(_finite(x.get("time_s"), 0.0) for x in g_items), 1),
      "headway_s": _merge_stat_dicts([x.get("headway_s") or {} for x in g_items], 2),
      "low_headway_s": _merge_stat_dicts([x.get("low_headway_s") or {} for x in g_items], 2),
      "city_headway_s": _merge_stat_dicts([x.get("city_headway_s") or {} for x in g_items], 2),
      "high_headway_s": _merge_stat_dicts([x.get("high_headway_s") or {} for x in g_items], 2),
      "stop_dist_m": _merge_stat_dicts([x.get("stop_dist_m") or {} for x in g_items], 2),
    }

  ev_counts: dict[str, int] = {}
  for r in selected:
    for k, v in (r.get("event_counts") or {}).items():
      ev_counts[k] = ev_counts.get(k, 0) + int(v or 0)

  m_s = max(moving_s, 1e-6)
  result: dict[str, Any] = {
    "trips_analyzed": len(selected),
    "max_trips": max_n,
    "summary": {
      "moving_s": _r(moving_s, 1),
      "distance_km": _r(dist_km, 2),
      "lat_ai_pct": _r((lat_agg["engaged_ai"]["time_s"] / m_s) * 100.0, 1) if moving_s > 0 else 0.0,
      "lat_override_pct": _r((lat_agg["override"]["time_s"] / m_s) * 100.0, 1) if moving_s > 0 else 0.0,
      "lat_manual_pct": _r((lat_agg["manual_shadow"]["time_s"] / m_s) * 100.0, 1) if moving_s > 0 else 0.0,
      "long_ai_pct": _r((long_agg["engaged_ai"]["time_s"] / m_s) * 100.0, 1) if moving_s > 0 else 0.0,
      "long_override_pct": _r((long_agg["override"]["time_s"] / m_s) * 100.0, 1) if moving_s > 0 else 0.0,
      "long_manual_pct": _r((long_agg["manual_shadow"]["time_s"] / m_s) * 100.0, 1) if moving_s > 0 else 0.0,
    },
    "lateral_compare": lat_agg,
    "longitudinal_compare": long_agg,
    "gap_compare": gap_agg,
    "event_counts": ev_counts,
  }
  result["dev_insights"] = build_dev_insights(result)
  return result


def replay_route_to_compare(route_glob: str, *, car: str = "", git_commit: str = "") -> dict[str, Any]:
  """Offline replay helper: build a 3-way compare report from realdata `rlog.zst` segments."""
  from openpilot.tools.lib.logreader import LogReader

  def _seg_sort_key(p: str) -> tuple[int, str]:
    try:
      return (int(p.split("--")[-1].split(os.sep)[0]), p) if "--" in p else (0, p)
    except ValueError:
      return (0, p)

  if os.path.isdir(route_glob):
    segs = sorted(glob.glob(os.path.join(route_glob, "rlog.zst")))
  else:
    segs = sorted(glob.glob(route_glob), key=_seg_sort_key)
  if not segs:
    raise FileNotFoundError(f"No rlog.zst files found for {route_glob!r}")

  started_ts = os.path.getmtime(segs[0])
  acc = DriveCompareAccumulator(started_ts=started_ts, car=car, git_commit=git_commit)
  latest: dict[str, Any] = {
    "controlsState": None,
    "carControl": None,
    "modelV2": None,
    "longitudinalPlan": None,
    "radarState": None,
    "naviData": None,
  }
  prev_t: float | None = None
  last_sample_t: float | None = None
  first_mono_s: float | None = None
  clocks_start_ts: float | None = None
  for seg in segs:
    for msg in LogReader(seg):
      w = msg.which()
      if w == "initData" and not acc.git_commit:
        acc.git_commit = str(getattr(msg.initData, "gitCommit", "") or "")[:12]
      elif w == "clocks" and getattr(msg, "valid", False):
        wall_s = _finite(getattr(msg.clocks, "wallTimeNanos", 0), 0.0) / 1e9
        mono_s = msg.logMonoTime / 1e9
        if 1704067200.0 <= wall_s < 2051222400.0:
          ref_mono = first_mono_s if first_mono_s is not None else mono_s
          clocks_start_ts = max(0.0, wall_s - max(0.0, mono_s - ref_mono))
      elif w in latest:
        latest[w] = getattr(msg, w)
      elif w == "carState":
        t = msg.logMonoTime / 1e9
        if first_mono_s is None:
          first_mono_s = t
        if last_sample_t is not None and (t - last_sample_t) < 0.095:
          continue
        dt = (t - prev_t) if prev_t is not None else 0.1
        prev_t = t
        last_sample_t = t
        if 0.0 < dt <= 2.0:
          acc.feed(
            dt,
            car_state=msg.carState,
            controls_state=latest["controlsState"],
            car_control=latest["carControl"],
            model_v2=latest["modelV2"],
            long_plan=latest["longitudinalPlan"],
            radar_state=latest["radarState"],
            navi_data=latest["naviData"],
          )
  if clocks_start_ts is not None:
    started_ts = clocks_start_ts
  elif len(segs) > 1:
    end_mtime = os.path.getmtime(segs[-1])
    if end_mtime - started_ts > max(acc.duration_s + 3600.0, 7200.0):
      started_ts = max(0.0, end_mtime - acc.duration_s)
  acc.started_ts = started_ts
  acc.filename = datetime.fromtimestamp(started_ts).strftime("compare_%Y%m%d_%H%M%S.json")
  acc.id = os.path.splitext(acc.filename)[0]
  return acc.to_dict(ended_ts=started_ts + acc.duration_s, live=False)


if __name__ == "__main__":
  import argparse
  parser = argparse.ArgumentParser(description="Replay openpilot rlog route into 3-way compare report")
  parser.add_argument("--replay", required=True, help="Glob or directory containing rlog.zst segments")
  parser.add_argument("--save", action="store_true", help="Save generated compare JSON to drive_compare dir")
  parser.add_argument("--conf-path", default=None, help="Override ntune conf directory")
  args = parser.parse_args()
  rep = replay_route_to_compare(args.replay)
  if args.save:
    cdir = get_compare_dir(args.conf_path)
    out_path = _safe_compare_path(cdir, rep["filename"])
    atomic_write_compare_log(out_path, rep)
    prune_compare_logs(cdir, MAX_SAVED_COMPARES)
    print(f"Saved: {out_path}")
  print(json.dumps({
    "filename": rep["filename"],
    "summary": rep["summary"],
    "event_counts": rep["event_counts"],
    "dev_insights": rep["dev_insights"],
  }, ensure_ascii=False, indent=2))
