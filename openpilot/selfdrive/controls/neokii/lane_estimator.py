"""Hybrid Multi-Sensor Lane Position & Total-Lane Estimator for Kia EV4 / nPilot.

Priority:
1. EV4 OEM 0x1EA camera+HD-map lane index (`current_lane / lane_count`, 1 <= cur <= tot <= 10).
   Anchors the background EMA so temporary dropouts (tunnels, city/non-HDA roads, junctions)
   continue seamlessly without jumping.
2. Multi-sensor + ADASIS map fusion when 0x1EA is unavailable (0xFF on city/national roads):
   - Comma vision modelV2 roadEdges (+ roadEdgeStds) & laneLines width / adjacent availability
   - EV4 OEM camera 0x362 / 0x161 lane markings:
       * yellow centerline (`left_yellow`) -> Lane 1 (`lanes_left = 0`)
       * Korean blue bus-only lane (`left_blue`) -> Lane 2 (`lanes_left = 1`)
       * right solid + no right lane -> rightmost lane (`lanes_right = 0`)
   - EV4 Bus 1 multi-radar (`max_left_lat_m` / `max_right_lat_m`) & radarState same-direction
     adjacent-lane vehicle lateral distribution
   - EV4 ADASIS map/segment lane count (`0x363` / `0x099`) cross-checked against live sensors
   - Immediate lane-change completion odometry shift (`notify_lane_change_completed`)
   - Tunnel EMA lock (preserves pre-tunnel lane count instead of collapsing on tunnel walls)
   - Lightweight hysteresis filter to prevent single-frame lane count flicker on HUD/UI.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Iterable, Optional

DEFAULT_LANE_W = 3.45
MAX_SENSOR_LANES = 6
MAX_TOTAL_LANES = 10
ROAD_EDGE_MAX_STD = 1.35
ROAD_EDGE_SOFT_MAX_STD = 2.40
HYSTERESIS_FRAMES = 4


@dataclass(frozen=True)
class LanePositionEstimate:
  current_lane: int = 0       # 1 = leftmost lane .. total_lanes = rightmost lane (0 = unknown)
  total_lanes: int = 0        # estimated one-way lane count (0 = unknown)
  lanes_left: int = 0
  lanes_right: int = 0
  confidence: float = 0.0     # 0.0 .. 1.0
  source: str = "none"        # "navi" | "edge_map" | "sensor" | "map_only" | "none"
  label: str = ""             # e.g. "2/4" or "1/1"
  left_yellow: bool = False
  left_blue: bool = False
  right_blue: bool = False
  right_solid: bool = False

  @property
  def valid(self) -> bool:
    return 1 <= self.current_lane <= self.total_lanes <= MAX_TOTAL_LANES


def extract_model_lane_geometry(modeldata: Any) -> dict[str, Any]:
  """Extract lane width, left/right road-edge distances, and adjacent lane availability from modelV2."""
  out: dict[str, Any] = {
    "lane_width_m": DEFAULT_LANE_W,
    "left_road_edge_m": 0.0,
    "right_road_edge_m": 0.0,
    "left_edge_std": 99.0,
    "right_edge_std": 99.0,
    "left_lane_available": None,
    "right_lane_available": None,
  }
  if modeldata is None:
    return out

  lane_lines = getattr(modeldata, "laneLines", None)
  lane_probs = getattr(modeldata, "laneLineProbs", None)
  road_edges = getattr(modeldata, "roadEdges", None)
  edge_stds = getattr(modeldata, "roadEdgeStds", None)

  def _first_y(obj: Any, idx: int = 0) -> Optional[float]:
    ys = getattr(obj, "y", None)
    if ys is None or len(ys) <= idx:
      return None
    v = float(ys[idx])
    return v if math.isfinite(v) else None

  # 1) Actual ego lane width from inner laneLines[1] (left, negative y) & laneLines[2] (right, positive y)
  l_inner_y: Optional[float] = None
  r_inner_y: Optional[float] = None
  l_inner_p = 0.0
  r_inner_p = 0.0
  l_outer_p = 0.0
  r_outer_p = 0.0
  l_outer_y: Optional[float] = None
  r_outer_y: Optional[float] = None

  if lane_lines and len(lane_lines) >= 4:
    l_outer_y = _first_y(lane_lines[0], 0)
    l_inner_y = _first_y(lane_lines[1], 0)
    r_inner_y = _first_y(lane_lines[2], 0)
    r_outer_y = _first_y(lane_lines[3], 0)
    if lane_probs and len(lane_probs) >= 4:
      l_outer_p = float(lane_probs[0]) if math.isfinite(float(lane_probs[0])) else 0.0
      l_inner_p = float(lane_probs[1]) if math.isfinite(float(lane_probs[1])) else 0.0
      r_inner_p = float(lane_probs[2]) if math.isfinite(float(lane_probs[2])) else 0.0
      r_outer_p = float(lane_probs[3]) if math.isfinite(float(lane_probs[3])) else 0.0
    if l_inner_y is not None and r_inner_y is not None and l_inner_p >= 0.35 and r_inner_p >= 0.35:
      w_meas = r_inner_y - l_inner_y
      if 2.7 <= w_meas <= 4.5:
        out["lane_width_m"] = w_meas

  # 2) Road edges (openpilot convention: left is negative y, right is positive y)
  # Blend near (idx 0) and ~1s ahead (idx 10 if 33-pt) to reject single-point curb noise
  if road_edges and len(road_edges) >= 2:
    le0 = _first_y(road_edges[0], 0)
    re0 = _first_y(road_edges[1], 0)
    le_std = float(edge_stds[0]) if (edge_stds is not None and len(edge_stds) >= 2 and math.isfinite(float(edge_stds[0]))) else 0.5
    re_std = float(edge_stds[1]) if (edge_stds is not None and len(edge_stds) >= 2 and math.isfinite(float(edge_stds[1]))) else 0.5
    out["left_edge_std"] = le_std
    out["right_edge_std"] = re_std

    if le0 is not None and le_std < ROAD_EDGE_SOFT_MAX_STD:
      le10 = _first_y(road_edges[0], 10)
      l_dist = -le0 if le10 is None else (0.65 * (-le0) + 0.35 * (-le10))
      if 0.5 <= l_dist <= 24.0:
        out["left_road_edge_m"] = l_dist
    if re0 is not None and re_std < ROAD_EDGE_SOFT_MAX_STD:
      re10 = _first_y(road_edges[1], 10)
      r_dist = re0 if re10 is None else (0.65 * re0 + 0.35 * re10)
      if 0.5 <= r_dist <= 24.0:
        out["right_road_edge_m"] = r_dist

    # 3) Adjacent lane availability from outer lane line + road edge clearance
    w = float(out["lane_width_m"])
    half_w = 0.5 * w
    if out["left_road_edge_m"] > 0.0 or l_outer_p >= 0.35:
      l_edge_clear = (out["left_road_edge_m"] - (abs(l_inner_y) if (l_inner_y is not None and l_inner_p >= 0.30) else half_w)) if out["left_road_edge_m"] > 0.0 else 0.0
      l_outer_clear = ((l_inner_y - l_outer_y) if (l_inner_y is not None and l_outer_y is not None) else 0.0)
      out["left_lane_available"] = bool(
        (l_outer_p >= 0.35 and l_outer_clear >= 2.2)
        or (out["left_road_edge_m"] > 0.0 and l_edge_clear >= 2.1)
      )
    if out["right_road_edge_m"] > 0.0 or r_outer_p >= 0.35:
      r_edge_clear = (out["right_road_edge_m"] - (abs(r_inner_y) if (r_inner_y is not None and r_inner_p >= 0.30) else half_w)) if out["right_road_edge_m"] > 0.0 else 0.0
      r_outer_clear = ((r_outer_y - r_inner_y) if (r_inner_y is not None and r_outer_y is not None) else 0.0)
      out["right_lane_available"] = bool(
        (r_outer_p >= 0.35 and r_outer_clear >= 2.2)
        or (out["right_road_edge_m"] > 0.0 and r_edge_clear >= 2.1)
      )

  return out


def extract_radar_max_lat(
  radar_state: Any = None,
  multi_radar: Optional[dict[str, Any]] = None,
  side_vehicles: Optional[Iterable[dict[str, Any]]] = None,
) -> tuple[float, float]:
  """Return (max_left_lat_m, max_right_lat_m) of confirmed same-direction adjacent vehicles."""
  max_l = 0.0
  max_r = 0.0

  # 1) EV4 Bus 1 Multi-Radar SHM (0x235~0x248 + 0x3A5~0x3C4)
  if isinstance(multi_radar, dict) and multi_radar.get("available"):
    try:
      ml = float(multi_radar.get("max_left_lat_m", 0.0) or 0.0)
      if math.isfinite(ml) and 1.8 <= ml <= 14.0:
        max_l = max(max_l, ml)
    except (TypeError, ValueError):
      pass
    try:
      mr = float(multi_radar.get("max_right_lat_m", 0.0) or 0.0)
      if math.isfinite(mr) and 1.8 <= mr <= 14.0:
        max_r = max(max_r, mr)
    except (TypeError, ValueError):
      pass
    ll_d = multi_radar.get("left_lane")
    if isinstance(ll_d, dict) and int(ll_d.get("density", 0) or 0) > 0:
      max_l = max(max_l, 3.4)
    rl_d = multi_radar.get("right_lane")
    if isinstance(rl_d, dict) and int(rl_d.get("density", 0) or 0) > 0:
      max_r = max(max_r, 3.4)
    mm_d = multi_radar.get("mutual_merge")
    if isinstance(mm_d, dict):
      if bool(mm_d.get("left", False)):
        max_l = max(max_l, 6.8)
      if bool(mm_d.get("right", False)):
        max_r = max(max_r, 6.8)

  # 2) Cereal radarState leads (supports stock leadOne/leadTwo AND Carrot/ssikssik leadsLeft/leadsRight if present)
  if radar_state is not None:
    for attr_name in ("leadsLeft", "leadsLeft2", "leadsRight", "leadsRight2"):
      seq = getattr(radar_state, attr_name, None)
      if not seq:
        continue
      is_left = "Left" in attr_name
      sign = 1.0 if is_left else -1.0
      for obj in seq:
        if obj is None or not bool(getattr(obj, "status", getattr(obj, "present", False))):
          continue
        try:
          d_rel = float(getattr(obj, "dRel", 0.0))
          y_rel = float(getattr(obj, "yRel", 0.0))
        except (TypeError, ValueError):
          continue
        if not (math.isfinite(d_rel) and math.isfinite(y_rel)):
          continue
        lat = y_rel * sign
        if -60.0 <= d_rel <= 120.0 and 1.8 <= lat <= 14.0:
          if is_left:
            max_l = max(max_l, lat)
          else:
            max_r = max(max_r, lat)

  # 3) HUD side_vehicles list (used by turzx_hud.py standalone/simulator fallback)
  if side_vehicles:
    for sv in side_vehicles:
      if not isinstance(sv, dict):
        continue
      try:
        side = int(sv.get("side", 0) or 0)
        d_rel = float(sv.get("d_rel", 0.0) or 0.0)
        y_lat = abs(float(sv.get("y_lat", 0.0) or 0.0))
      except (TypeError, ValueError):
        continue
      if not (math.isfinite(d_rel) and math.isfinite(y_lat)):
        continue
      if -30.0 <= d_rel <= 95.0:
        eff_lat = y_lat if 1.8 <= y_lat <= 14.0 else 3.4
        if side < 0:
          max_l = max(max_l, eff_lat)
        elif side > 0:
          max_r = max(max_r, eff_lat)

  return max_l, max_r


class HybridLaneEstimator:
  DEFAULT_LANE_W = DEFAULT_LANE_W
  MAX_TOTAL_LANES = MAX_SENSOR_LANES

  def __init__(self, hysteresis_frames: int = HYSTERESIS_FRAMES) -> None:
    self._ema_left_m: Optional[float] = None
    self._ema_right_m: Optional[float] = None
    self._last_est = LanePositionEstimate()
    self._hysteresis_frames = max(1, int(hysteresis_frames))
    self._stable_pair: tuple[int, int] = (0, 0)
    self._pending_pair: tuple[int, int] = (0, 0)
    self._pending_count: int = 0
    self._snap_next: bool = False

  @property
  def estimate(self) -> LanePositionEstimate:
    return self._last_est

  def reset(self) -> None:
    self._ema_left_m = None
    self._ema_right_m = None
    self._last_est = LanePositionEstimate()
    self._stable_pair = (0, 0)
    self._pending_pair = (0, 0)
    self._pending_count = 0
    self._snap_next = False

  def notify_lane_change_completed(self, direction: str, lane_w: float = DEFAULT_LANE_W) -> None:
    """Shift background EMA and stabilized ego lane index immediately upon completing a lane change."""
    w = max(2.8, min(4.2, float(lane_w)))
    if direction == "left":
      if self._ema_left_m is not None:
        self._ema_left_m = max(0.5 * w, self._ema_left_m - w)
      if self._ema_right_m is not None:
        self._ema_right_m += w
      if self._stable_pair[1] >= 2 and self._stable_pair[0] > 1:
        self._stable_pair = (self._stable_pair[0] - 1, self._stable_pair[1])
      self._pending_pair = self._stable_pair
      self._pending_count = 0
      self._snap_next = True
    elif direction == "right":
      if self._ema_right_m is not None:
        self._ema_right_m = max(0.5 * w, self._ema_right_m - w)
      if self._ema_left_m is not None:
        self._ema_left_m += w
      if self._stable_pair[1] >= 2 and self._stable_pair[0] < self._stable_pair[1]:
        self._stable_pair = (self._stable_pair[0] + 1, self._stable_pair[1])
      self._pending_pair = self._stable_pair
      self._pending_count = 0
      self._snap_next = True

  @staticmethod
  def _lat_to_min_lanes(max_lat_m: float, lane_w: float) -> int:
    if not math.isfinite(max_lat_m) or max_lat_m < 1.8:
      return 0
    return min(3, max(1, int(round(max_lat_m / max(2.7, lane_w)))))

  def _stabilize(self, cur: int, tot: int, *, immediate: bool = False) -> tuple[int, int]:
    pair = (cur, tot)
    if cur <= 0 or tot <= 0:
      return pair
    if immediate or self._snap_next or self._stable_pair[1] <= 0 or self._hysteresis_frames <= 1:
      self._stable_pair = pair
      self._pending_pair = pair
      self._pending_count = 0
      self._snap_next = False
      return pair
    if pair == self._stable_pair:
      self._pending_pair = pair
      self._pending_count = 0
      return self._stable_pair
    if pair == self._pending_pair:
      self._pending_count += 1
    else:
      self._pending_pair = pair
      self._pending_count = 1
    if self._pending_count >= self._hysteresis_frames:
      self._stable_pair = pair
      self._pending_count = 0
    return self._stable_pair

  def update(
    self,
    *,
    navi_current_lane: int = 0,
    navi_lane_count: int = 0,
    mapped_lane_count: int = 0,
    segment_lane_count: int = 0,
    lane_width_m: float = DEFAULT_LANE_W,
    left_road_edge_m: float = 0.0,
    right_road_edge_m: float = 0.0,
    left_edge_std: float = 0.5,
    right_edge_std: float = 0.5,
    left_lane_available: Optional[bool] = None,
    right_lane_available: Optional[bool] = None,
    left_line_yellow: bool = False,
    left_line_blue: bool = False,
    right_line_blue: bool = False,
    right_line_solid: bool = False,
    left_radar_max_lat_m: float = 0.0,
    right_radar_max_lat_m: float = 0.0,
    tunnel_active: bool = False,
  ) -> LanePositionEstimate:
    w = float(lane_width_m) if (math.isfinite(lane_width_m) and 2.7 <= lane_width_m <= 4.5) else self.DEFAULT_LANE_W
    map_tot = mapped_lane_count if (1 <= mapped_lane_count <= MAX_TOTAL_LANES) else (
      segment_lane_count if (1 <= segment_lane_count <= MAX_TOTAL_LANES) else 0
    )

    # 1. Priority 1: EV4 OEM 0x1EA live lane position (1 <= cur <= tot <= 10)
    if 1 <= navi_current_lane <= navi_lane_count <= MAX_TOTAL_LANES:
      n_left = navi_current_lane - 1
      n_right = navi_lane_count - navi_current_lane
      # Anchor background EMA so subsequent 0x1EA dropouts (tunnels / city / exits) transition smoothly
      self._ema_left_m = (n_left + 0.5) * w
      self._ema_right_m = (n_right + 0.5) * w
      self._stabilize(navi_current_lane, navi_lane_count, immediate=True)
      map_agrees = (map_tot == 0) or (navi_lane_count in (map_tot, map_tot + 1))
      conf = 1.0 if map_agrees else 0.90
      self._last_est = LanePositionEstimate(
        current_lane=navi_current_lane,
        total_lanes=navi_lane_count,
        lanes_left=n_left,
        lanes_right=n_right,
        confidence=conf,
        source="navi",
        label=f"{navi_current_lane}/{navi_lane_count}",
        left_yellow=bool(left_line_yellow),
        left_blue=bool(left_line_blue),
        right_blue=bool(right_line_blue),
        right_solid=bool(right_line_solid),
      )
      return self._last_est

    # 2. Priority 2: Multi-sensor + ADASIS map fusion (when 0x1EA is 0xFF / unavailable)
    left_edge_valid = math.isfinite(left_road_edge_m) and 1.0 <= left_road_edge_m <= 24.0
    right_edge_valid = math.isfinite(right_road_edge_m) and 1.0 <= right_road_edge_m <= 24.0

    r_left = 0 if left_line_yellow else self._lat_to_min_lanes(left_radar_max_lat_m, w)
    r_right = self._lat_to_min_lanes(right_radar_max_lat_m, w)

    has_any_sensor = bool(
      left_edge_valid
      or right_edge_valid
      or left_line_yellow
      or left_line_blue
      or right_line_blue
      or r_left > 0
      or r_right > 0
      or (self._ema_left_m is not None and self._ema_right_m is not None)
    )
    if not has_any_sensor:
      if map_tot >= 2:
        self._last_est = LanePositionEstimate(
          current_lane=0,
          total_lanes=map_tot,
          lanes_left=1,
          lanes_right=1,
          confidence=0.40,
          source="map_only",
          label=f"?/{map_tot}",
        )
        return self._last_est
      if map_tot == 1:
        self._last_est = LanePositionEstimate(
          current_lane=1,
          total_lanes=1,
          lanes_left=0,
          lanes_right=0,
          confidence=0.65,
          source="edge_map",
          label="1/1",
        )
        return self._last_est
      self._last_est = LanePositionEstimate()
      return self._last_est

    # Update background EMA (freeze in tunnels when pre-anchored unless hard yellow/blue boundary seen)
    freeze_tunnel = bool(tunnel_active and self._ema_left_m is not None and self._ema_right_m is not None)

    if not freeze_tunnel or left_line_yellow or left_line_blue:
      raw_left_m: Optional[float]
      if left_line_yellow:
        raw_left_m = 0.5 * w
      elif left_edge_valid:
        raw_left_m = float(left_road_edge_m)
      elif left_lane_available is False:
        raw_left_m = 0.5 * w
      elif left_lane_available is True:
        raw_left_m = max(1.5 * w, self._ema_left_m) if self._ema_left_m is not None else 1.5 * w
      elif r_left > 0:
        raw_left_m = (r_left + 0.5) * w
      else:
        raw_left_m = None

      if raw_left_m is not None and left_line_blue:
        # Korean expressway bus-only lane is Lane 1 -> ego is Lane 2 (1 lane to left)
        raw_left_m = min(max(raw_left_m, 1.35 * w), 1.65 * w)

      if raw_left_m is not None:
        if left_line_yellow or left_line_blue or left_lane_available is False:
          alpha_l = 0.45
        elif left_edge_valid and left_edge_std > ROAD_EDGE_MAX_STD:
          alpha_l = 0.08
        else:
          alpha_l = 0.20
        self._ema_left_m = raw_left_m if self._ema_left_m is None else (alpha_l * raw_left_m + (1.0 - alpha_l) * self._ema_left_m)

    if not freeze_tunnel or (right_lane_available is False and right_line_solid):
      raw_right_m: Optional[float]
      if right_edge_valid:
        raw_right_m = float(right_road_edge_m)
      elif right_lane_available is False:
        raw_right_m = 0.5 * w
      elif right_lane_available is True:
        raw_right_m = max(1.5 * w, self._ema_right_m) if self._ema_right_m is not None else 1.5 * w
      elif r_right > 0:
        raw_right_m = (r_right + 0.5) * w
      else:
        raw_right_m = None

      if raw_right_m is not None and right_lane_available is False and right_line_solid:
        raw_right_m = min(raw_right_m, 0.6 * w)

      if raw_right_m is not None:
        if right_lane_available is False:
          alpha_r = 0.45
        elif right_edge_valid and right_edge_std > ROAD_EDGE_MAX_STD:
          alpha_r = 0.08
        else:
          alpha_r = 0.20
        self._ema_right_m = raw_right_m if self._ema_right_m is None else (alpha_r * raw_right_m + (1.0 - alpha_r) * self._ema_right_m)

    n_left = max(0, int(round((self._ema_left_m - 0.5 * w) / w))) if self._ema_left_m is not None else 0
    n_right = max(0, int(round((self._ema_right_m - 0.5 * w) / w))) if self._ema_right_m is not None else 0

    # Apply hard physical/legal anchors + outer-lane (L2/R2) & same-direction radar lower bounds
    if left_line_yellow:
      n_left = 0
    elif left_line_blue:
      n_left = 1
    elif left_lane_available is False and (not left_edge_valid or (self._ema_left_m is not None and self._ema_left_m < 0.90 * w)):
      n_left = 0
    elif left_lane_available is not False:
      if left_lane_available is True:
        n_left = max(1, n_left)
      n_left = max(n_left, r_left)

    if right_lane_available is False and (right_line_solid or not right_edge_valid or (self._ema_right_m is not None and self._ema_right_m < 0.90 * w)):
      n_right = 0
    else:
      if right_line_blue or right_lane_available is True:
        n_right = max(1, n_right)
      if right_lane_available is not False:
        n_right = max(n_right, r_right)

    # Fuse ADASIS map lane count with sensor counts
    sensor_tot = max(1, min(self.MAX_TOTAL_LANES, n_left + 1 + n_right))
    if map_tot == 1 and n_left == 0 and n_right == 0 and r_left == 0 and r_right == 0:
      cur_raw, tot_raw = 1, 1
      source = "edge_map"
      conf = 0.85
    elif 2 <= map_tot <= MAX_TOTAL_LANES:
      tot_raw = map_tot
      source = "edge_map"
      if left_line_yellow or (left_edge_valid and n_left == 0):
        cur_raw = 1
        conf = 0.88
      elif left_line_blue:
        cur_raw = min(2, map_tot)
        conf = 0.88
      elif (right_edge_valid and n_right == 0) or (right_lane_available is False and right_line_solid):
        cur_raw = map_tot
        conf = 0.86
      elif left_edge_valid and right_edge_valid:
        if (n_left + 1 + n_right) == map_tot:
          cur_raw = n_left + 1
          conf = 0.90
        elif (self._ema_left_m or 99.0) <= (self._ema_right_m or 99.0):
          cur_raw = max(1, min(map_tot, n_left + 1))
          conf = 0.82 if abs((n_left + 1 + n_right) - map_tot) <= 1 else 0.74
        else:
          cur_raw = max(1, min(map_tot, map_tot - n_right))
          conf = 0.82 if abs((n_left + 1 + n_right) - map_tot) <= 1 else 0.74
      elif left_edge_valid or self._ema_left_m is not None:
        cur_raw = max(1, min(map_tot, n_left + 1))
        conf = 0.76 if left_edge_valid else 0.70
      elif right_edge_valid or self._ema_right_m is not None:
        cur_raw = max(1, min(map_tot, map_tot - n_right))
        conf = 0.76 if right_edge_valid else 0.70
      else:
        cur_raw = 0
        source = "map_only"
        conf = 0.40
    else:
      tot_raw = sensor_tot
      cur_raw = max(1, min(tot_raw, n_left + 1))
      source = "sensor"
      conf = 0.35
      if left_edge_valid and right_edge_valid:
        conf += 0.30
      elif left_edge_valid or right_edge_valid or freeze_tunnel:
        conf += 0.20
      if (
        left_line_yellow
        or left_line_blue
        or right_line_blue
        or left_lane_available is False
        or right_lane_available is False
      ):
        conf += 0.15
      if r_left > 0 or r_right > 0:
        conf += 0.10
      conf = round(min(0.85, conf), 2)

    immediate_snap = bool(left_line_yellow or left_line_blue or (self._stable_pair[1] == 0))
    cur_lane, total = self._stabilize(cur_raw, tot_raw, immediate=immediate_snap)
    eff_left = max(0, cur_lane - 1) if cur_lane > 0 else n_left
    eff_right = max(0, total - cur_lane) if (cur_lane > 0 and total >= cur_lane) else n_right

    self._last_est = LanePositionEstimate(
      current_lane=cur_lane,
      total_lanes=total,
      lanes_left=eff_left,
      lanes_right=eff_right,
      confidence=round(conf, 2),
      source=source,
      label=f"{cur_lane}/{total}" if (cur_lane > 0 and total > 0) else (f"?/{total}" if total > 0 else ""),
      left_yellow=bool(left_line_yellow),
      left_blue=bool(left_line_blue),
      right_blue=bool(right_line_blue),
      right_solid=bool(right_line_solid),
    )
    return self._last_est
