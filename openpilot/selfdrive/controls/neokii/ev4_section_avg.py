"""Fused EV4 section speed-camera average & bidirectional target speed engine.

Combines EV4 OEM CAN (0x363 POS_RANGE_AVG_SPEED + 0x364/0x093/0x380 limit/length)
with external app reports (nMirrorOS / CarrotNavi v2, up to 50 km) and bridges
expressway tunnel dropouts up to 600 s using calibrated wheel odometry.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

from openpilot.selfdrive.controls.neokii.ev4_feature_diag import log_feature_event

ACTUAL_PER_VEGO = 1.011
CAR_PER_ACTUAL = 1.03
MARGIN_KPH = 2.0
OVER_LIMIT_KPH = 20.0
LOWER_RATIO = 0.8
FEEDBACK_KPH = 5.0
CAR_ZONE_MAX = 509
SECTION_REPORT_MAX_M = 50_000.0

START_WINDOW_NS = 5_000_000_000
END_NEAR_M = 150.0
NEXT_SECTION_M = 500.0
GAP_MAX_NS = 600_000_000_000  # 10 min tunnel bridge when app remaining_m known
CAR_GAP_NS = 3_000_000_000
RECOMPUTE_NS = 1_000_000_000
STEP_NS = 2_000_000_000
MIN_COUNT_S = 5.0


@dataclass
class _Zone:
  limit_kph: int
  start_ns: int | None
  start_odo_m: float | None
  car_seen: bool = False
  app_anchor: tuple[int, float, float] | None = None  # (report_ns, rem_m, odo_m)
  last_app_report_ns: int | None = None
  last_seen_ns: int = 0
  gap: bool = False
  fallback: bool = False
  target_kph: int | None = None
  desired_kph: int | None = None
  state: str = "unknown"
  recompute_ns: int = 0
  step_ns: int = 0


class Ev4FusedSectionAverage:
  """Stateful fused section-average tracker. Thread-safe if owned by a single publish thread."""

  def __init__(self) -> None:
    self._zone: _Zone | None = None
    self._car_out_ns: int = 0
    self._app_out_ns: int = 0
    self._app_out_block_until_ns: int = 0
    self._app_out_block_allow_car_zero: bool = False
    self._last_state: str = ""
    self._last_gap: bool = False
    self._last_source: str = ""

  def reset(self) -> None:
    self._zone = None
    self._car_out_ns = 0
    self._app_out_ns = 0
    self._app_out_block_until_ns = 0
    self._app_out_block_allow_car_zero = False
    self._last_state = ""
    self._last_gap = False
    self._last_source = ""

  @staticmethod
  def _remaining_from_anchor(anchor: tuple[int, float, float] | None, odo_m: float) -> float | None:
    if anchor is None:
      return None
    _, anchor_rem_m, anchor_odo_m = anchor
    return max(0.0, anchor_rem_m - max(0.0, odo_m - anchor_odo_m) * ACTUAL_PER_VEGO)

  def _close_zone(self, reason: str, now_ns: int, odo_m: float) -> None:
    z = self._zone
    if z is not None:
      log_feature_event(
        "section_avg",
        "zone_exit",
        reason=reason,
        limit_kph=z.limit_kph,
        target_kph=z.target_kph,
        state=z.state,
        gap=z.gap,
      )
    was_car_seen = bool(z is not None and z.car_seen)
    self._zone = None
    self._last_state = ""
    self._last_gap = False
    if reason in ("gap_timeout", "odo_reset", "car_early_exit"):
      self._app_out_ns = 0
      self._app_out_block_until_ns = now_ns + START_WINDOW_NS
      self._app_out_block_allow_car_zero = was_car_seen

  def update(
    self,
    *,
    now_ns: int,
    odo_m: float,
    set_speed_kph: float | None = None,
    car_avg_raw: int | None = None,
    car_limit_kph: int | None = None,
    car_rem_m: float | None = None,
    app_limit_kph: int | None = None,
    app_rem_m: float | None = None,
    app_report_ns: int | None = None,
    app_present: bool = False,
    car_early_exit: bool = False,
  ) -> dict[str, Any]:
    car_raw_i = int(car_avg_raw) if car_avg_raw is not None else 0
    car_raw_in = 0 < car_raw_i <= CAR_ZONE_MAX
    car_in = car_raw_in
    car_lim = int(round(car_limit_kph)) if (car_limit_kph is not None and 30 < car_limit_kph <= 200) else None
    car_rem = float(car_rem_m) if (car_rem_m is not None and 0.0 < car_rem_m <= SECTION_REPORT_MAX_M) else None

    app_lim = int(round(app_limit_kph)) if (app_limit_kph is not None and 30 < app_limit_kph <= 200) else None
    app_rem = float(app_rem_m) if (app_rem_m is not None and 0.0 < app_rem_m <= SECTION_REPORT_MAX_M) else None
    app_in = (app_lim is not None and app_rem is not None)
    if car_early_exit and not app_in:
      car_in = False
      car_lim = None
      car_rem = None

    # Choose authoritative limit (app preferred when reporting a valid section, else car)
    # Never activate solely on car_rem when 0x363 is alive and explicitly reports 0 (outside section)
    car_rem_only = (car_avg_raw is None and car_lim is not None and car_rem is not None)
    active_report = app_in or (car_in and car_lim is not None) or car_rem_only
    limit = app_lim if app_in else (car_lim if (car_in or car_rem_only) else None)
    rep_rem = app_rem if app_in else (car_rem if (car_in or car_rem_only) else None)
    rep_ns = int(app_report_ns) if (app_in and app_report_ns is not None) else now_ns

    if car_avg_raw == 0 and not car_early_exit:
      self._car_out_ns = now_ns
      if self._app_out_block_allow_car_zero:
        self._app_out_block_until_ns = 0
        self._app_out_block_allow_car_zero = False
    if (
      self._zone is None
      and app_present
      and not active_report
      and not car_raw_in
      and not car_early_exit
      and now_ns >= self._app_out_block_until_ns
    ):
      self._app_out_ns = now_ns

    z = self._zone

    if z is not None and car_early_exit and not app_in:
      self._close_zone("car_early_exit", now_ns, odo_m)
      z = None

    # Explicit car exit after car was observed in zone
    if z is not None and z.car_seen and car_avg_raw == 0 and not app_in:
      self._close_zone("car_exit", now_ns, odo_m)
      z = None

    # Next-section jump (> 500 m ahead of tracked remaining distance)
    is_new_app = app_in and (z is not None and (z.last_app_report_ns is None or rep_ns != z.last_app_report_ns))
    if z is not None and rep_rem is not None and ((not app_in) or is_new_app):
      prev_rem = self._remaining_from_anchor(z.app_anchor, odo_m)
      if prev_rem is not None and rep_rem > (prev_rem + NEXT_SECTION_M):
        self._close_zone("next_section_jump", now_ns, odo_m)
        z = None
        next_seen = True
      else:
        next_seen = False
    else:
      next_seen = False

    if z is None:
      if active_report and limit is not None:
        car_start = (car_in and self._car_out_ns > 0 and (now_ns - self._car_out_ns) <= START_WINDOW_NS)
        app_start = (
          app_in
          and self._app_out_ns > 0
          and (now_ns - self._app_out_ns) <= START_WINDOW_NS
          and (not car_in or car_start)
        )
        start_seen = next_seen or car_start or app_start
        anchor = (rep_ns, rep_rem, odo_m) if rep_rem is not None else None
        z = _Zone(
          limit_kph=int(limit),
          start_ns=now_ns if start_seen else None,
          start_odo_m=odo_m if start_seen else None,
          car_seen=car_in,
          app_anchor=anchor,
          last_app_report_ns=rep_ns if app_in else None,
          last_seen_ns=now_ns,
        )
        self._zone = z
        log_feature_event(
          "section_avg",
          "zone_enter",
          limit_kph=z.limit_kph,
          start_seen=start_seen,
          car_in=car_in,
          app_in=app_in,
          remaining_m=round(rep_rem, 1) if rep_rem is not None else None,
        )
    elif app_in or car_in or car_rem_only:
      if limit is not None and int(limit) != z.limit_kph:
        z.fallback = True
      z.car_seen = z.car_seen or car_in
      z.last_seen_ns = now_ns
      if z.gap:
        z.gap = False
      if app_in:
        if z.last_app_report_ns is None or rep_ns != z.last_app_report_ns or z.app_anchor is None:
          z.app_anchor = (rep_ns, rep_rem, odo_m)
          z.last_app_report_ns = rep_ns
      elif car_rem is not None and car_rem > END_NEAR_M and z.app_anchor is None:
        z.app_anchor = (now_ns, car_rem, odo_m)
      elif car_in and z.app_anchor is not None:
        est_rem = self._remaining_from_anchor(z.app_anchor, odo_m)
        if est_rem is not None and est_rem <= END_NEAR_M:
          # App stopped reporting near end while car still confirms zone
          z.app_anchor = None
    else:
      est_rem = self._remaining_from_anchor(z.app_anchor, odo_m)
      max_gap = GAP_MAX_NS if z.app_anchor is not None else CAR_GAP_NS
      if est_rem is not None and est_rem <= END_NEAR_M:
        self._close_zone("end_near", now_ns, odo_m)
        z = None
      elif (now_ns - z.last_seen_ns) > max_gap:
        self._close_zone("gap_timeout", now_ns, odo_m)
        z = None
      else:
        if not z.gap:
          z.gap = True
          log_feature_event(
            "section_avg",
            "tunnel_bridge",
            limit_kph=z.limit_kph,
            remaining_m=round(est_rem, 1) if est_rem is not None else None,
            max_gap_s=round(max_gap / 1e9, 1),
          )

    if z is None:
      return self._empty_snapshot()

    if z.start_odo_m is not None and odo_m < (z.start_odo_m - 1.0):
      self._close_zone("odo_reset", now_ns, odo_m)
      return self._empty_snapshot()

    elapsed_s = max(0.0, (now_ns - z.start_ns) / 1e9) if z.start_ns is not None else None
    traveled_m = max(0.0, (odo_m - z.start_odo_m) * ACTUAL_PER_VEGO) if z.start_odo_m is not None else None
    remaining_m = self._remaining_from_anchor(z.app_anchor, odo_m)

    if car_in:
      avg_kph: float | None = car_raw_i / CAR_PER_ACTUAL
      avg_src = "car"
    elif elapsed_s is not None and elapsed_s >= MIN_COUNT_S and traveled_m is not None:
      avg_kph = (traveled_m / elapsed_s) * 3.6
      avg_src = "comma"
    else:
      avg_kph = None
      avg_src = "none"

    if avg_src != self._last_source and avg_src != "none":
      log_feature_event("section_avg", "source_switch", source=avg_src, avg_kph=round(avg_kph, 1) if avg_kph else None)
      self._last_source = avg_src

    if z.recompute_ns == 0 or (now_ns - z.recompute_ns) >= RECOMPUTE_NS:
      z.recompute_ns = now_ns
      desired, state = self._compute_desired(z, set_speed_kph, elapsed_s, traveled_m, remaining_m, avg_kph)
      z.desired_kph = desired
      z.state = state

    if z.desired_kph is not None:
      if z.target_kph is None:
        z.target_kph = z.desired_kph
        z.step_ns = now_ns
      elif (now_ns - z.step_ns) >= STEP_NS:
        if z.target_kph < z.desired_kph:
          z.target_kph += 1
          z.step_ns = now_ns
          log_feature_event("section_avg", "target_step", target_kph=z.target_kph, desired_kph=z.desired_kph)
        elif z.target_kph > z.desired_kph:
          z.target_kph -= 1
          z.step_ns = now_ns
          log_feature_event("section_avg", "target_step", target_kph=z.target_kph, desired_kph=z.desired_kph)
    else:
      z.target_kph = None

    if z.state != self._last_state:
      if z.state == "cannotMeet":
        log_feature_event(
          "section_avg",
          "cannot_meet",
          limit_kph=z.limit_kph,
          avg_kph=round(avg_kph, 1) if avg_kph is not None else None,
          remaining_m=round(remaining_m, 1) if remaining_m is not None else None,
          target_kph=z.target_kph,
        )
      self._last_state = z.state

    return {
      "active": True,
      "limit_kph": z.limit_kph,
      "target_kph": z.target_kph,
      "average_kph": round(avg_kph, 1) if avg_kph is not None else None,
      "average_source": avg_src,
      "remaining_m": round(remaining_m, 1) if remaining_m is not None else None,
      "elapsed_s": round(elapsed_s, 1) if elapsed_s is not None else None,
      "traveled_m": round(traveled_m, 1) if traveled_m is not None else None,
      "state": z.state,
      "cannot_meet": z.state == "cannotMeet",
      "tunnel_gap": z.gap,
    }

  @staticmethod
  def _compute_desired(
    z: _Zone,
    set_speed_kph: float | None,
    elapsed_s: float | None,
    traveled_m: float | None,
    remaining_m: float | None,
    avg_kph: float | None,
  ) -> tuple[int | None, str]:
    if z.fallback:
      return None, "unknown"
    limit = float(z.limit_kph)
    goal = limit - MARGIN_KPH
    lower = limit * LOWER_RATIO
    upper = (limit + OVER_LIMIT_KPH) if (set_speed_kph is None or set_speed_kph <= 0) else min(float(set_speed_kph), limit + OVER_LIMIT_KPH)
    upper = max(lower, upper)

    if elapsed_s is not None and traveled_m is not None and remaining_m is not None and remaining_m > END_NEAR_M:
      left_s = (traveled_m + remaining_m) / (goal / 3.6) - elapsed_s
      speed = (remaining_m / left_s) * 3.6 if left_s > 0.0 else math.inf
      state = "ok" if speed >= lower else "cannotMeet"
    elif avg_kph is not None:
      speed = max(lower, goal - FEEDBACK_KPH) if avg_kph > goal else limit
      state = "ok" if elapsed_s is not None else "startUnknown"
    else:
      return None, "unknown"

    clamped = min(upper, max(lower, speed))
    return int(math.floor(clamped + 1e-6)), state

  @staticmethod
  def _empty_snapshot() -> dict[str, Any]:
    return {
      "active": False,
      "limit_kph": 0,
      "target_kph": None,
      "average_kph": None,
      "average_source": "none",
      "remaining_m": None,
      "elapsed_s": None,
      "traveled_m": None,
      "state": "inactive",
      "cannot_meet": False,
      "tunnel_gap": False,
    }
