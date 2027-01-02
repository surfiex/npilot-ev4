"""Pure radar ego-motion-compensated cross-traffic estimator (0 vision CPU).

Ported from kovapilot `gateway/cross_traffic.py`. Tracks radar objects `(track_id, d_rel, y_rel)`
across frames, compensates for ego translation and yaw rotation, applies a strict `yawRate == 0`
curve false-positive guard, and confirms crossing motion after 3 consistent frames.
"""
from __future__ import annotations

import math
from typing import Any

from openpilot.selfdrive.controls.neokii.ev4_feature_diag import log_feature_event

MIN_DT_S = 0.02
MAX_DT_S = 0.25
MIN_LAT_SPEED_MPS = 2.0
MAX_LAT_SPEED_MPS = 25.0
LAT_FWD_RATIO = 2.5
CONFIRM_HITS = 3
MAX_D_REL_M = 40.0
MAX_ABS_Y_M = 18.0


class CrossTrafficEstimator:
  """Tracks radar objects and emits confirmed lateral cross-traffic detections."""

  def __init__(self) -> None:
    self._prev: dict[int, tuple[float, float, float, float, float]] = {}  # id -> (t, x, y, v_ego, yaw_rate)
    self._hits: dict[int, tuple[int, int, float, float]] = {}             # id -> (sign, count, v_fwd, v_lat)

  def reset(self) -> None:
    self._prev.clear()
    self._hits.clear()

  def update(
    self,
    *,
    now_s: float,
    v_ego: float,
    yaw_rate_rad_s: float,
    steer_angle_deg: float,
    tracks: list[dict[str, Any]],
  ) -> list[dict[str, Any]]:
    # Reject ghost crossing on curves when yaw rate sensor reports exactly 0
    if yaw_rate_rad_s == 0.0 and abs(steer_angle_deg) > 5.0 and abs(v_ego) > 1.0:
      self._hits.clear()
      return []
    if not (math.isfinite(v_ego) and math.isfinite(yaw_rate_rad_s)):
      return []

    seen: set[int] = set()
    confirmed: list[dict[str, Any]] = []

    for tr in tracks:
      tid = int(tr.get("id", -1))
      if tid < 0:
        continue
      x = float(tr.get("d_rel", 999.0))
      y = float(tr.get("y_rel", 999.0))  # left-positive
      raw_ts = tr.get("ts")
      sample_t = float(raw_ts) if raw_ts is not None else now_s
      if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(sample_t)):
        continue
      if (now_s - sample_t) > MAX_DT_S or (sample_t - now_s) > MAX_DT_S:
        continue
      if not (0.0 <= x <= MAX_D_REL_M and abs(y) <= MAX_ABS_Y_M):
        continue
      seen.add(tid)

      prev = self._prev.get(tid)
      if prev is None:
        self._prev[tid] = (sample_t, x, y, v_ego, yaw_rate_rad_s)
        continue

      pt, px, py, pv, pyaw = prev
      dt = sample_t - pt
      if dt < 0.0:
        self._prev[tid] = (sample_t, x, y, v_ego, yaw_rate_rad_s)
        self._hits.pop(tid, None)
        continue
      if dt < MIN_DT_S:
        # Keep anchor & streak on high-FPS / cached duplicate samples and sustain already-confirmed hits
        h_cur = self._hits.get(tid)
        if h_cur is not None and h_cur[1] >= CONFIRM_HITS:
          ef_c, el_c = h_cur[2], h_cur[3]
          confirmed.append({
            "id": tid,
            "d_rel": round(x, 2),
            "y_rel": round(y, 2),
            "v_fwd": round(ef_c, 2),
            "v_lat": round(el_c, 2),
            "speed_ms": round(math.hypot(ef_c, el_c), 2),
            "heading_rad": round(math.atan2(el_c, ef_c), 3),
            "facing": "left" if el_c > 0.0 else "right",
            "kind": "cross_car",
            "src": "radar",
          })
        continue
      self._prev[tid] = (sample_t, x, y, v_ego, yaw_rate_rad_s)
      if dt > MAX_DT_S:
        self._hits.pop(tid, None)
        continue

      theta = 0.5 * (pyaw + yaw_rate_rad_s) * dt
      dist = 0.5 * (pv + v_ego) * dt
      ct, st = math.cos(theta), math.sin(theta)
      x_old = px * ct + py * st - dist * math.cos(0.5 * theta)
      y_old = -px * st + py * ct + dist * math.sin(0.5 * theta)
      v_fwd = (x - x_old) / dt
      v_lat = (y - y_old) / dt

      if not (MIN_LAT_SPEED_MPS <= abs(v_lat) <= MAX_LAT_SPEED_MPS and abs(v_lat) >= LAT_FWD_RATIO * abs(v_fwd)):
        self._hits.pop(tid, None)
        continue

      sign = 1 if v_lat > 0.0 else -1
      h = self._hits.get(tid)
      if h is not None and h[0] == sign:
        cnt = h[1] + 1
        ef = 0.5 * h[2] + 0.5 * v_fwd
        el = 0.5 * h[3] + 0.5 * v_lat
      else:
        cnt = 1
        ef, el = v_fwd, v_lat
      self._hits[tid] = (sign, cnt, ef, el)

      if cnt >= CONFIRM_HITS:
        spd = math.hypot(ef, el)
        heading = math.atan2(el, ef)
        facing = "left" if el > 0.0 else "right"
        confirmed.append({
          "id": tid,
          "d_rel": round(x, 2),
          "y_rel": round(y, 2),
          "v_fwd": round(ef, 2),
          "v_lat": round(el, 2),
          "speed_ms": round(spd, 2),
          "heading_rad": round(heading, 3),
          "facing": facing,
          "kind": "cross_car",
          "src": "radar",
        })
        log_feature_event(
          "navi", "cross_traffic_detect",
          id=tid, d_rel=round(x, 1), y_rel=round(y, 1),
          v_lat=round(el, 2), v_fwd=round(ef, 2), yaw_rate=round(yaw_rate_rad_s, 3),
          throttle_key=f"ct_{tid}", min_interval_s=1.0,
        )

    for tid in list(self._prev.keys()):
      if tid not in seen and (now_s - self._prev[tid][0]) > MAX_DT_S:
        self._prev.pop(tid, None)
        self._hits.pop(tid, None)

    return confirmed
