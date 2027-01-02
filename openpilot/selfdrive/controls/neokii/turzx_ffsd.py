#!/usr/bin/env python3
"""FFSD Pure-Black Borderless 3-Column External HUD Renderer for TURZX 9.2" (1920x462).

Inspired by Tesla FSD / FFSD wide cluster HUD:
  - Left   (0..528):    Hero digital speed, steer/cruise icons, set speed + orange ROUTE pill,
                        0-200 linear speed gauge with set-speed marker tick, 4-segment gap bars,
                        and contextual safety/camera warning slot (hidden when clear).
  - Center (528..1392): Pure-black live 3D perspective road directly projecting modelV2
                        laneLines, roadEdges, and position ribbon (with yellow/solid/dashed/blue
                        styles, distance fog fade, CAN headlights/brake/blinker lamps, real-coord
                        lead & side radar vehicles, C-ITS 3D traffic light + stop line),
                        plus slim primary/secondary TBT pills, lane bar, and ETA/traffic bar.
  - Right  (1392..1920): Single-line minimal status bar (SOC% | Outdoor temp | Clock)
                        and 2.5D dark vector minimap with radial black fade mask & ego cursor.
  - Global Ambient:     Bottom emerald glow when auto-driving, symmetric Left/Right orange/red
                        edge glow for BSD/side proximity, and crimson border on critical FCW.
"""
from __future__ import annotations

from datetime import datetime, timedelta
import json
import math
import os
import time
from typing import Any

from PIL import Image, ImageChops, ImageDraw, ImageFilter

FFSD_PERCEPTION_SHM_PATH = "/dev/shm/ffsd_perception.json"

HUD_W = 1920
HUD_H = 462
LEFT_W = 528
CENTER_X0 = 528
CENTER_X1 = 1392
CENTER_W = CENTER_X1 - CENTER_X0  # 864
RIGHT_X0 = 1392
RIGHT_W = HUD_W - RIGHT_X0  # 528

# Virtual 3D chase-camera parameters for Center FSD stage (x_fwd, y_right, z_up in meters)
_CAM_X = -6.2
_CAM_Z = 2.85
_FX = 710.0
_FY = 710.0
_VP_X = 960.0
_VP_Y = 90.0
_MAX_ROAD_X = 76.0


def _f(val: Any, default: float = 0.0) -> float:
  try:
    v = float(val)
    return v if math.isfinite(v) else default
  except Exception:
    return default


def _clamp(v: float, lo: float, hi: float) -> float:
  return lo if v < lo else (hi if v > hi else v)


def _lerp_rgb(c0: tuple[int, int, int], c1: tuple[int, int, int], t: float) -> tuple[int, int, int]:
  t = _clamp(t, 0.0, 1.0)
  return (
    int(round(c0[0] + (c1[0] - c0[0]) * t)),
    int(round(c0[1] + (c1[1] - c0[1]) * t)),
    int(round(c0[2] + (c1[2] - c0[2]) * t)),
  )


def _project_3d(x_fwd: float, y_right: float, z_up: float = 0.0) -> tuple[float, float, float] | None:
  """Project vehicle-frame 3D point (x=forward, y=right, z=up) to HUD pixel coords + depth."""
  depth = x_fwd - _CAM_X
  if depth <= 1.4:
    return None
  sx = _VP_X + _FX * (y_right / depth)
  sy = _VP_Y + _FY * ((_CAM_Z - z_up) / depth)
  return sx, sy, depth


def read_ffsd_perception_shm(path: str = FFSD_PERCEPTION_SHM_PATH, *, max_age_s: float = 1.45) -> dict[str, Any] | None:
  """Read optional lightweight vision/HD-map perception SHM for 3D pedestrians, crosswalks & markings."""
  if not path or not os.path.exists(path):
    return None
  try:
    with open(path, "r", encoding="utf-8") as f:
      data = json.load(f)
    if not isinstance(data, dict):
      return None
    ts = _f(data.get("updated_wall", 0.0), 0.0)
    if ts > 0.0 and (time.time() - ts) > max_age_s:
      return None
    return data
  except Exception:
    return None


def apply_ffsd_perception_to_state(st: Any, data: dict[str, Any] | None) -> None:
  """Populate HudTelemetryState 3D perception fields from SHM payload."""
  if not isinstance(data, dict):
    return
  objs = data.get("objects")
  st.ffsd_objects = [o for o in objs if isinstance(o, dict)] if isinstance(objs, list) else []
  cws = data.get("crosswalks")
  st.ffsd_crosswalks = [c for c in cws if isinstance(c, dict)] if isinstance(cws, list) else []
  arrs = data.get("road_arrows")
  st.ffsd_road_arrows = [a for a in arrs if isinstance(a, dict)] if isinstance(arrs, list) else []
  yh = data.get("yellow_hatch")
  st.ffsd_yellow_hatch = yh if isinstance(yh, dict) else None
  hp = data.get("hipass_cam")
  st.ffsd_hipass_cam = dict(hp) if isinstance(hp, dict) else {}
  if "double_yellow_left" in data:
    st.ffsd_double_yellow_left = bool(data.get("double_yellow_left", False))


def project_ground_to_camera_px(
  x_fwd: float,
  y_right: float,
  cam_w: int = 1344,
  cam_h: int = 760,
  *,
  focal_px: float = 910.0,
  rpy_calib: tuple[float, float, float] = (0.0, -0.039, 0.009),
  cam_height_m: float = 1.22,
) -> tuple[float, float] | None:
  """Exact inverse of `project_bbox_foot_to_ground`: project ground (x_fwd, y_right, z=0) -> camera (u, v)."""
  if cam_w <= 0 or cam_h <= 0 or focal_px <= 1.0 or x_fwd <= 0.5:
    return None
  _roll, pitch, yaw = rpy_calib
  cp, sp = math.cos(pitch), math.sin(pitch)
  cyaw, syaw = math.cos(yaw), math.sin(yaw)
  v_down = cam_height_m
  v_fwd_0 = x_fwd * cyaw + y_right * syaw
  rx_u = -x_fwd * syaw + y_right * cyaw
  ry_u = v_down * cp + v_fwd_0 * sp
  rz_u = -v_down * sp + v_fwd_0 * cp
  if rz_u <= 0.1:
    return None
  u = cam_w * 0.5 + focal_px * (rx_u / rz_u)
  v = cam_h * 0.5 + focal_px * (ry_u / rz_u)
  return (u, v)


def resolve_hipass_lane_status(st: Any) -> dict[str, Any]:
  """3-Source Real-Car Hi-Pass Lane Fusion Engine (Camera Blue Carpet + TMAP etc_info + EV4 CAN 0x362).

  Strictly gated to actual tollgate zones (`adasis_toll_active` or TBT `toll` <= 450 m) so regular
  highways & bus-only lanes NEVER trigger false Hi-Pass overlays.

  Returns:
    active: bool
    state: "none" | "approach" | "ego" | "left" | "right"
    carpet_offsets: tuple[int, ...]   # lane offsets (-1=left, 0=ego, +1=right) that genuinely have Hi-Pass paint
    sources: list[str]                # contributing evidence tags: "CAM", "TMAP", "CAN"
    source_text: str                  # compact Korean badge e.g. "CAM·TMAP·CAN"
  """
  tbt_toll = bool(
    getattr(st, "tbt_active", False)
    and str(getattr(st, "tbt_dir", "") or "") == "toll"
    and 0 < int(getattr(st, "tbt_dist_m", 0) or 0) <= 450
  )
  adasis_toll = bool(getattr(st, "adasis_toll_active", False))
  if not (adasis_toll or tbt_toll):
    return {"active": False, "state": "none", "carpet_offsets": (), "sources": [], "source_text": ""}

  votes: dict[str, float] = {"ego": 0.0, "left": 0.0, "right": 0.0}
  src_by_dir: dict[str, list[str]] = {"ego": [], "left": [], "right": []}
  carpet_set: set[int] = set()

  def _add_vote(direction: str, weight: float, tag: str) -> None:
    votes[direction] += weight
    if tag not in src_by_dir[direction]:
      src_by_dir[direction].append(tag)

  # 1) Source 1: Comma 4 Forward Camera Blue Floor Carpet (highest spatial authority in toll plazas!)
  hp_cam = getattr(st, "ffsd_hipass_cam", None)
  cam_valid = isinstance(hp_cam, dict) and bool(hp_cam.get("active", False))
  if cam_valid:
    c_ego = bool(hp_cam.get("ego", False))
    c_left = bool(hp_cam.get("left", False))
    c_right = bool(hp_cam.get("right", False))
    if c_ego:
      _add_vote("ego", 3.0, "CAM")
      carpet_set.add(0)
      if c_left:
        carpet_set.add(-1)
      if c_right:
        carpet_set.add(1)
    else:
      if c_left:
        _add_vote("left", 3.0, "CAM")
        carpet_set.add(-1)
      if c_right:
        _add_vote("right", 3.0, "CAM")
        carpet_set.add(1)

  # 2) Source 2: CarrotNavi v2 / TMAP (explicit etc_info Hi-Pass bits or toll-TBT recommended lanes)
  lane_cur = int(getattr(st, "lane_current", 0) or 0)
  lane_cnt = int(getattr(st, "lane_count", 0) or 0)
  tmap_cnt = int(getattr(st, "tmap_lane_count", 0) or 0)
  tmap_cur = int(getattr(st, "tmap_current_lane", 0) or 0)
  eff_cur = lane_cur if lane_cur > 0 else tmap_cur
  hp_lanes_raw = list(getattr(st, "tmap_hipass_lanes", None) or ())
  if not hp_lanes_raw and (tbt_toll or adasis_toll):
    hp_lanes_raw = list(getattr(st, "tmap_rec_lanes", None) or ())
  hp_lanes = sorted({int(x) for x in hp_lanes_raw if int(x) > 0})
  plaza_mismatch = bool(lane_cnt > 0 and tmap_cnt > 0 and abs(tmap_cnt - lane_cnt) > 2)
  if hp_lanes and eff_cur > 0 and not plaza_mismatch:
    if eff_cur in hp_lanes:
      _add_vote("ego", 2.0, "TMAP")
      carpet_set.add(0)
      if (eff_cur - 1) in hp_lanes:
        carpet_set.add(-1)
      if (eff_cur + 1) in hp_lanes:
        carpet_set.add(1)
    else:
      nearest = min(hp_lanes, key=lambda l_: abs(l_ - eff_cur))
      if nearest < eff_cur:
        _add_vote("left", 2.0, "TMAP")
        carpet_set.add(-1)
      else:
        _add_vote("right", 2.0, "TMAP")
        carpet_set.add(1)

  # 3) Source 3: EV4 Stock Camera CAN 0x362 Blue Lane Lines + Mainline Multi-Lane Expressway Hi-Pass
  bus_zone = bool(getattr(st, "bus_lane_zone", False))
  left_blue = bool(getattr(st, "lane_left_blue", False) or str(getattr(st, "lane_left_style", "") or "") in ("blue_solid", "blue_dashed"))
  right_blue = bool(getattr(st, "lane_right_blue", False) or str(getattr(st, "lane_right_style", "") or "") in ("blue_solid", "blue_dashed"))
  if not bus_zone and (left_blue or right_blue):
    if left_blue and right_blue:
      _add_vote("ego", 1.5, "CAN")
      carpet_set.add(0)
    elif left_blue:
      if lane_cur == 1:
        _add_vote("ego", 1.1, "CAN")
        carpet_set.add(0)
      else:
        _add_vote("left", 1.1, "CAN")
        carpet_set.add(-1)
    elif right_blue:
      if lane_cnt > 0 and lane_cur >= lane_cnt:
        _add_vote("ego", 1.1, "CAN")
        carpet_set.add(0)
      else:
        _add_vote("right", 1.1, "CAN")
        carpet_set.add(1)

  eff_lanes = max(lane_cnt, int(getattr(st, "adasis_map_lane_count", 0) or 0))
  v_kph = _f(getattr(st, "v_kph", 0.0))
  # Mainline multi-lane expressway Hi-Pass (3+ lanes, >=55 km/h, lanes 1-2): gentle boost only if CAM/TMAP didn't point elsewhere
  if adasis_toll and eff_lanes >= 3 and v_kph >= 55.0 and eff_cur in (1, 2):
    if votes["left"] < 1.5 and votes["right"] < 1.5:
      _add_vote("ego", 1.0, "CAN")
      carpet_set.add(0)

  best_dir = max(("ego", "left", "right"), key=lambda k: (votes[k], 1 if k == "ego" else 0))
  best_score = votes[best_dir]
  if best_score < 1.0:
    return {"active": True, "state": "approach", "carpet_offsets": (), "sources": [], "source_text": ""}

  # Keep only offsets consistent with winning state (never falsely paint ego lane when state is left/right!)
  if best_dir == "ego":
    offsets = tuple(sorted(o for o in (carpet_set or {0}) if o in (-1, 0, 1)))
  elif best_dir == "left":
    offsets = (-1,)
  else:
    offsets = (1,)
  srcs = src_by_dir[best_dir]
  return {
    "active": True,
    "state": best_dir,
    "carpet_offsets": offsets,
    "sources": srcs,
    "source_text": "·".join(srcs),
  }


def project_bbox_foot_to_ground(
  u_px: float,
  v_bottom_px: float,
  cam_w: int = 1344,
  cam_h: int = 760,
  *,
  focal_px: float = 910.0,
  rpy_calib: tuple[float, float, float] = (0.0, -0.039, 0.009),
  cam_height_m: float = 1.22,
) -> tuple[float, float] | None:
  """Back-project a camera detection bbox bottom-center (u, v) onto the ground plane (z=0).

  Returns (x_fwd_m, y_right_m) in vehicle coordinates for direct 3D placement in FFSD HUD.
  """
  if cam_w <= 0 or cam_h <= 0 or focal_px <= 1.0 or cam_height_m <= 0.2:
    return None
  cx, cy = cam_w * 0.5, cam_h * 0.5
  # Normalized ray in camera frame (x=right, y=down, z=forward)
  rx = (u_px - cx) / focal_px
  ry = (v_bottom_px - cy) / focal_px
  rz = 1.0
  # Apply pitch & yaw extrinsics calibration from camera -> vehicle frame
  _roll, pitch, yaw = rpy_calib
  cp, sp = math.cos(pitch), math.sin(pitch)
  cyaw, syaw = math.cos(yaw), math.sin(yaw)
  # Ray in vehicle frame: fwd, right, down
  v_down = ry * cp - rz * sp
  v_fwd_0 = ry * sp + rz * cp
  v_fwd = v_fwd_0 * cyaw - rx * syaw
  v_right = v_fwd_0 * syaw + rx * cyaw
  if v_down <= 1e-3 or v_fwd <= 0.05:
    return None
  scale = cam_height_m / v_down
  x_fwd = v_fwd * scale
  y_right = v_right * scale
  if not (1.2 <= x_fwd <= 90.0 and abs(y_right) <= 22.0):
    return None
  return (x_fwd, y_right)


def _sample_poly_y(xs: list[float], ys: list[float], x_q: float) -> float:
  """Linearly interpolate (or extrapolate at ends) y(x_q) from monotone x polyline."""
  n = min(len(xs), len(ys))
  if n == 0:
    return 0.0
  if n == 1:
    return ys[0]
  if x_q <= xs[0]:
    dx = xs[1] - xs[0]
    if abs(dx) < 1e-4:
      return ys[0]
    slope = _clamp((ys[1] - ys[0]) / dx, -0.45, 0.45)
    return ys[0] + slope * (x_q - xs[0])
  if x_q >= xs[n - 1]:
    dx = xs[n - 1] - xs[n - 2]
    if abs(dx) < 1e-4:
      return ys[n - 1]
    slope = _clamp((ys[n - 1] - ys[n - 2]) / dx, -0.45, 0.45)
    return ys[n - 1] + slope * (x_q - xs[n - 1])
  lo = 0
  hi = n - 1
  while hi - lo > 1:
    mid = (lo + hi) >> 1
    if xs[mid] <= x_q:
      lo = mid
    else:
      hi = mid
  dx = xs[hi] - xs[lo]
  if abs(dx) < 1e-6:
    return ys[lo]
  t = (x_q - xs[lo]) / dx
  return ys[lo] + (ys[hi] - ys[lo]) * t


def _fmt_dist(dist_m: int | float) -> tuple[str, str]:
  d = max(0.0, float(dist_m))
  if d >= 1000.0:
    return f"{d / 1000.0:.1f}", "km"
  if d >= 100.0:
    return f"{int(round(d / 10.0) * 10)}", "m"
  return f"{int(round(d))}", "m"


def _is_roundabout_dir(tbt_dir: str) -> bool:
  d = str(tbt_dir or "").strip().lower()
  return d in ("roundabout", "rotary") or d.startswith("rotary_") or d.startswith("roundabout_")


def _parse_roundabout_clock(tbt_dir: str, label: str = "") -> int:
  d = str(tbt_dir or "").strip().lower()
  for pref in ("rotary_", "roundabout_"):
    if d.startswith(pref):
      tail = d[len(pref):].rstrip("h")
      if tail.isdigit():
        v = int(tail)
        if 1 <= v <= 12:
          return v
  for ch_hr in range(12, 0, -1):
    if f"{ch_hr}시" in (label or ""):
      return ch_hr
  return 9


def _tbt_korean_sub(tbt_dir: str, label: str) -> tuple[str, str]:
  """Split TBT label into (primary road/place name, concise direction subtitle)."""
  if _is_roundabout_dir(tbt_dir):
    clk = _parse_roundabout_clock(tbt_dir, label)
    dir_ko = f"회전교차로 {clk}시"
  else:
    dir_ko = {
      "left": "좌회전",
      "right": "우회전",
      "uturn": "유턴",
      "fork_left": "좌측 분기",
      "fork_right": "우측 분기",
      "straight": "직진",
      "roundabout": "회전교차로",
      "dest": "목적지 도착",
    }.get(tbt_dir, "")
  lbl = (label or "").strip()
  if not lbl:
    return (dir_ko or "안내"), ""
  # Split patterns like "구읍뱃터 · 좌회전" or "좌회전 · 판교역 방면"
  for sep in (" · ", "·", " / ", "/"):
    if sep in lbl:
      parts = [p.strip() for p in lbl.split(sep) if p.strip()]
      if len(parts) >= 2:
        if parts[0] in ("좌회전", "우회전", "직진", "유턴", "우측 출구", "좌측 출구"):
          return parts[1][:14], parts[0]
        return parts[0][:14], parts[1][:12]
  if lbl == dir_ko:
    return lbl, ""
  if dir_ko and lbl.endswith(dir_ko):
    stripped = lbl[: -len(dir_ko)].strip(" ·-/")
    if stripped:
      return stripped[:14], dir_ko
    return lbl[:14], ""
  return lbl[:14], dir_ko


class _FfsdAssetCache:
  """Per-renderer lazy cache for soft glows, vignettes, icons, and feathered masks."""

  def __init__(self) -> None:
    self._cache: dict[tuple[Any, ...], Image.Image] = {}

  def get(self, key: tuple[Any, ...], builder: Any) -> Image.Image:
    im = self._cache.get(key)
    if im is None:
      im = builder()
      self._cache[key] = im
    return im


def _get_cache(renderer: Any) -> _FfsdAssetCache:
  c = getattr(renderer, "_ffsd_cache", None)
  if c is None:
    c = _FfsdAssetCache()
    renderer._ffsd_cache = c
  return c


def _make_bottom_glow(width: int, height: int, rgb: tuple[int, int, int], peak_a: int) -> Image.Image:
  im = Image.new("RGBA", (width, height), (0, 0, 0, 0))
  d = ImageDraw.Draw(im)
  r, g, b = rgb
  for y in range(height):
    t = y / max(1, height - 1)
    a = int(peak_a * (t ** 2.25))
    if a > 0:
      d.line((0, y, width, y), fill=(r, g, b, a))
  return im


def _make_side_edge_glow(side: int, width: int, height: int, rgb: tuple[int, int, int], peak_a: int) -> Image.Image:
  """Soft elliptical ambient BSD glow emanating from the left (side=-1) or right (side=+1) bezel."""
  im = Image.new("RGBA", (width, height), (0, 0, 0, 0))
  d = ImageDraw.Draw(im)
  r, g, b = rgb
  cy = height * 0.50
  ry = height * 0.58
  for x in range(width):
    nx = (x / max(1, width - 1)) if side < 0 else ((width - 1 - x) / max(1, width - 1))
    ax = (1.0 - nx) ** 2.1
    if ax <= 0.01:
      continue
    # Vertical soft profile via 12 bands for crisp speed
    for band in range(18):
      y0 = int(band * height / 18)
      y1 = int((band + 1) * height / 18)
      ym = 0.5 * (y0 + y1)
      vy = max(0.0, 1.0 - ((ym - cy) / ry) ** 2)
      a = int(peak_a * ax * (vy ** 0.75))
      if a > 0:
        d.line((x, y0, x, y1), fill=(r, g, b, a))
  return im.filter(ImageFilter.GaussianBlur(12))


def _make_minimap_radial_mask(w: int, h: int, bg_rgb: tuple[int, int, int]) -> Image.Image:
  """Radial fade vignette overlay so minimap melts seamlessly into HUD background."""
  # Build at 1/2 resolution and upscale bilinearly (super smooth & instant)
  sw, sh = max(4, w // 2), max(4, h // 2)
  mask = Image.new("L", (sw, sh), 255)
  px = mask.load()
  cx = sw * 0.50
  cy = sh * 0.52
  rx = sw * 0.50
  ry = sh * 0.50
  for y in range(sh):
    dy2 = ((y - cy) / ry) ** 2
    for x in range(sw):
      dist = math.sqrt(((x - cx) / rx) ** 2 + dy2)
      if dist <= 0.66:
        a = 0
      elif dist >= 1.01:
        a = 255
      else:
        u = (dist - 0.66) / 0.35
        a = int(255 * (u * u * (3.0 - 2.0 * u)))
      px[x, y] = a
  mask = mask.resize((w, h), Image.Resampling.BILINEAR)
  ov = Image.new("RGBA", (w, h), (*bg_rgb, 255))
  ov.putalpha(mask)
  return ov


def _make_control_icon(kind: str, active: bool, theme: str, *, override: bool = False) -> Image.Image:
  """2x-SSAA authentic EV4 Steering Wheel & SCC Cruise Dial icons for left HUD panel."""
  sz = 64
  im = Image.new("RGBA", (sz, sz), (0, 0, 0, 0))
  d = ImageDraw.Draw(im)
  cx, cy = sz // 2, sz // 2
  is_light = (theme == "light")
  if kind == "steer":
    if override and active:
      rim_col = (125, 211, 252, 255) if not is_light else (2, 132, 199, 255)
      bg_col = (18, 46, 68, 225) if not is_light else (224, 242, 254, 245)
    elif active:
      rim_col = (52, 211, 153, 255) if not is_light else (5, 150, 105, 255)
      bg_col = (10, 44, 34, 225) if not is_light else (209, 250, 229, 245)
    else:
      rim_col = (100, 116, 139, 190) if not is_light else (148, 163, 184, 200)
      bg_col = (24, 30, 39, 180) if not is_light else (226, 232, 240, 175)
    # Soft circular badge backing + crisp 3-spoke steering wheel
    d.ellipse((4, 4, sz - 4, sz - 4), fill=bg_col)
    d.ellipse((11, 11, sz - 11, sz - 11), outline=rim_col, width=5)
    # Center airbag hub
    d.ellipse((cx - 7, cy - 7, cx + 7, cy + 7), fill=rim_col)
    # 3 sculpted spokes (left, right, lower-center)
    d.line((15, cy - 2, cx - 5, cy), fill=rim_col, width=5)
    d.line((sz - 15, cy - 2, cx + 5, cy), fill=rim_col, width=5)
    d.line((cx, cy + 5, cx, sz - 15), fill=rim_col, width=5)
  else:
    # Authentic SCC Cruise Speedometer Dial icon
    if active:
      fg = (56, 189, 248, 255) if not is_light else (2, 132, 199, 255)
      dial_col = (236, 246, 255, 248) if not is_light else (15, 23, 42, 240)
      bg_col = (12, 34, 54, 225) if not is_light else (224, 242, 254, 245)
    else:
      fg = (100, 116, 139, 190) if not is_light else (148, 163, 184, 200)
      dial_col = fg
      bg_col = (24, 30, 39, 180) if not is_light else (226, 232, 240, 175)
    d.ellipse((4, 4, sz - 4, sz - 4), fill=bg_col)
    # Speedometer open-bottom arc (135 deg -> 405 deg)
    d.arc((11, 11, sz - 11, sz - 11), start=140, end=40, fill=dial_col, width=5)
    # Subtle radial ticks (left, top, right)
    for ang_deg in (180, 225, 270, 315, 0):
      a = math.radians(ang_deg)
      d.line((cx + math.cos(a) * 14, cy + math.sin(a) * 14, cx + math.cos(a) * 19, cy + math.sin(a) * 19), fill=dial_col, width=3)
    # Cruise set-speed indicator tick at upper-right (~315 deg) + needle
    d.line((cx, cy + 2, cx + 11, cy - 11), fill=fg, width=5)
    d.ellipse((cx - 5, cy - 3, cx + 5, cy + 7), fill=fg)
    # Small green/cyan active cruise marker dot at bottom
    d.rounded_rectangle((cx - 8, sz - 17, cx + 8, sz - 12), radius=2, fill=fg)
  return im.resize((32, 32), Image.Resampling.LANCZOS)


def _make_warn_triangle_sign(size: int = 80) -> Image.Image:
  """Korean road warning triangle (red border, amber-yellow fill, bold black '!')."""
  s2 = size * 2
  im = Image.new("RGBA", (s2, s2), (0, 0, 0, 0))
  d = ImageDraw.Draw(im)
  pad = 12
  p_top = (s2 * 0.5, pad)
  p_bl = (pad, s2 - pad - 6)
  p_br = (s2 - pad, s2 - pad - 6)
  # Thick red outer triangle with rounded joins
  d.polygon([p_top, p_br, p_bl], fill=(248, 198, 24, 255), outline=(228, 44, 44, 255))
  d.line([p_top, p_br, p_bl, p_top], fill=(228, 44, 44, 255), width=14, joint="curve")
  # Exclamation mark
  cx = s2 // 2
  d.rounded_rectangle((cx - 7, int(s2 * 0.34), cx + 7, int(s2 * 0.65)), radius=5, fill=(18, 20, 24, 255))
  d.ellipse((cx - 8, int(s2 * 0.71), cx + 8, int(s2 * 0.71) + 16), fill=(18, 20, 24, 255))
  return im.resize((size, size), Image.Resampling.LANCZOS)


def _make_korean_safety_sign(renderer: Any, kind: str, size: int = 82) -> Image.Image:
  """Authentic 2x-SSAA Korean road-safety signs: bump, icy/slip, fog, and school-zone 30."""
  s2 = size * 2
  im = Image.new("RGBA", (s2, s2), (0, 0, 0, 0))
  d = ImageDraw.Draw(im)
  cx = s2 // 2

  if kind == "school":
    # Authentic Korean yellow fluorescent School Zone 30 shield board
    pad = 10
    d.rounded_rectangle((pad, pad, s2 - pad, s2 - pad), radius=24, fill=(250, 204, 21, 255), outline=(180, 83, 9, 255), width=4)
    # Top crimson accent strip
    d.rounded_rectangle((pad + 6, pad + 6, s2 - pad - 6, int(s2 * 0.30)), radius=14, fill=(220, 38, 38, 255))
    fo_hdr = renderer._font(max(12, int(round(s2 * 0.125))), bold=True, kind="kr")
    d.text((cx, int(s2 * 0.19)), "보호구역", fill=(255, 255, 255, 255), font=fo_hdr, anchor="mm")
    # Crisp Korean 30 speed-limit circle below
    cy_c = int(s2 * 0.63)
    rc = int(s2 * 0.27)
    d.ellipse((cx - rc, cy_c - rc, cx + rc, cy_c + rc), fill=(255, 255, 255, 255), outline=(220, 38, 38, 255), width=9)
    fo_30 = renderer._font(max(16, int(round(s2 * 0.27))), bold=True, kind="num")
    d.text((cx, cy_c + 1), "30", fill=(15, 23, 42, 255), font=fo_30, anchor="mm")
    return im.resize((size, size), Image.Resampling.LANCZOS)

  # Standard Korean triangular warning sign frame (red border, warm yellow fill)
  pad = 12
  p_top = (s2 * 0.5, pad)
  p_bl = (pad, s2 - pad - 6)
  p_br = (s2 - pad, s2 - pad - 6)
  d.polygon([p_top, p_br, p_bl], fill=(250, 204, 24, 255), outline=(225, 38, 38, 255))
  d.line([p_top, p_br, p_bl, p_top], fill=(225, 38, 38, 255), width=14, joint="curve")
  for pt in (p_top, p_bl, p_br):
    d.ellipse((pt[0] - 7, pt[1] - 7, pt[0] + 7, pt[1] + 7), fill=(225, 38, 38, 255))

  ink = (18, 22, 30, 255)
  if kind == "bump":
    # Sculpted Korean convex speed-bump hump on road baseline
    by = int(s2 * 0.75)
    d.rounded_rectangle((int(s2 * 0.24), by - 4, int(s2 * 0.76), by + 6), radius=3, fill=ink)
    d.pieslice((int(s2 * 0.30), int(s2 * 0.52), int(s2 * 0.70), by + 20), start=180, end=360, fill=ink)
    # Subtle highlight stripe across bump crest
    d.arc((int(s2 * 0.35), int(s2 * 0.56), int(s2 * 0.65), by + 12), start=205, end=335, fill=(250, 204, 24, 255), width=4)
  elif kind == "icy":
    # Crisp 6-spoke ice crystal snowflake
    sy = int(s2 * 0.61)
    r_sp = int(s2 * 0.18)
    ice_col = (14, 116, 144, 255)
    for k in range(6):
      ang = math.radians(k * 60.0 + 30.0)
      x1 = cx + math.cos(ang) * r_sp
      y1 = sy + math.sin(ang) * r_sp
      d.line((cx, sy, x1, y1), fill=ice_col, width=5)
      # Little crystal branches
      mx = cx + math.cos(ang) * (r_sp * 0.62)
      my = sy + math.sin(ang) * (r_sp * 0.62)
      for sgn in (-1, 1):
        ba = ang + sgn * 0.65
        d.line((mx, my, mx + math.cos(ba) * 9, my + math.sin(ba) * 9), fill=ice_col, width=3)
    d.ellipse((cx - 5, sy - 5, cx + 5, sy + 5), fill=ice_col)
  elif kind == "fog":
    # Layered wavy fog-mist ribbons inside Korean triangle
    for row_i, (ry, half_w) in enumerate(((0.53, 0.16), (0.63, 0.22), (0.73, 0.26))):
      yy = int(s2 * ry)
      pts_w = []
      for k in range(9):
        u = k / 8.0
        wx = cx - s2 * half_w + u * (s2 * half_w * 2.0)
        wy = yy + math.sin(u * math.pi * 2.0 + row_i) * 4.0
        pts_w.append((wx, wy))
      d.line(pts_w, fill=ink, width=6, joint="curve")
  else:
    d.rounded_rectangle((cx - 7, int(s2 * 0.34), cx + 7, int(s2 * 0.65)), radius=5, fill=ink)
    d.ellipse((cx - 8, int(s2 * 0.71), cx + 8, int(s2 * 0.71) + 16), fill=ink)
  return im.resize((size, size), Image.Resampling.LANCZOS)


def _make_hipass_badge(renderer: Any, size: int = 82) -> Image.Image:
  """Authentic 2x-SSAA Korean Expressway Hi-Pass blue highway shield with RF wave arcs."""
  s2 = size * 2
  im = Image.new("RGBA", (s2, s2), (0, 0, 0, 0))
  d = ImageDraw.Draw(im)
  pad = max(4, int(round(s2 * 0.045)))
  rad = max(12, int(round(s2 * 0.22)))

  # Rich 2-tone Korea Expressway cobalt-blue shield body (strictly opaque alpha=255!)
  d.rounded_rectangle((pad, pad, s2 - pad, s2 - pad), radius=rad, fill=(4, 108, 204, 255))
  # Subtle upper sheen band (opaque lighter cobalt — never overwrite alpha < 255!)
  d.rounded_rectangle(
    (pad + 5, pad + 5, s2 - pad - 5, int(s2 * 0.44)),
    radius=max(6, rad - 4),
    fill=(14, 128, 224, 255),
  )
  # Deeper lower half band for tactile enamel road-sign feel
  mid_y = int(s2 * 0.54)
  d.rounded_rectangle((pad, mid_y, s2 - pad, s2 - pad), radius=rad, fill=(2, 74, 158, 255))
  d.rectangle((pad, mid_y, s2 - pad, mid_y + rad), fill=(2, 74, 158, 255))
  # Crisp white Korean highway sign inner rim
  bw = max(3, int(round(s2 * 0.032)))
  d.rounded_rectangle((pad + bw, pad + bw, s2 - pad - bw, s2 - pad - bw), radius=max(8, rad - bw), outline=(238, 248, 255, 255), width=bw)

  cx = s2 // 2
  # Top wireless RF wave arcs (Hi-Pass OBU radio signal emblem)
  arc_cy = int(s2 * 0.35)
  aw = max(3, int(round(s2 * 0.028)))
  for r_frac, col_a in ((0.105, (236, 250, 255, 255)), (0.17, (156, 222, 255, 255))):
    rr = int(round(s2 * r_frac))
    d.arc((cx - rr, arc_cy - rr, cx + rr, arc_cy + rr), start=220, end=320, fill=col_a, width=aw)
  dot_r = max(3, int(round(s2 * 0.028)))
  d.ellipse((cx - dot_r, arc_cy - dot_r + 2, cx + dot_r, arc_cy + dot_r + 2), fill=(255, 255, 255, 255))

  # Bold 'hi-pass' + 'ETC' Korean highway typography cleanly fitted inside inner rim!
  if size >= 52:
    fo_hi = renderer._font(max(14, int(round(s2 * 0.195))), bold=True, kind="num")
    fo_ps = renderer._font(max(11, int(round(s2 * 0.135))), bold=True, kind="num")
    d.text((cx, int(s2 * 0.56)), "hi-pass", fill=(255, 255, 255, 255), font=fo_hi, anchor="mm")
    ul_w = int(s2 * 0.27)
    ul_y = int(s2 * 0.70)
    d.rounded_rectangle((cx - ul_w, ul_y - 2, cx + ul_w, ul_y + 2), radius=2, fill=(125, 211, 252, 255))
    d.text((cx, int(s2 * 0.81)), "ETC", fill=(186, 230, 253, 255), font=fo_ps, anchor="mm")
  else:
    fo_sm = renderer._font(max(14, int(round(s2 * 0.32))), bold=True, kind="num")
    d.text((cx, int(s2 * 0.66)), "Hi", fill=(255, 255, 255, 255), font=fo_sm, anchor="mm")

  return im.resize((size, size), Image.Resampling.LANCZOS)


def _make_tunnel_mini_icon(size: int = 16, is_dark: bool = True) -> Image.Image:
  """Crisp 2x-SSAA miniature tunnel portal glyph for the top-left '터널' status chip."""
  s2 = size * 2
  im = Image.new("RGBA", (s2, s2), (0, 0, 0, 0))
  d = ImageDraw.Draw(im)
  fg = (251, 191, 36, 250) if is_dark else (217, 119, 6, 250)
  inner = (251, 191, 36, 75) if is_dark else (217, 119, 6, 65)
  # Horseshoe tunnel portal arch + perspective road stripes inside
  d.pieslice((4, 4, s2 - 4, s2 - 2), start=180, end=360, fill=inner, outline=fg, width=3)
  d.rectangle((4, s2 // 2, s2 - 4, s2 - 4), fill=inner)
  d.line((4, s2 // 2, 4, s2 - 4), fill=fg, width=3)
  d.line((s2 - 4, s2 // 2, s2 - 4, s2 - 4), fill=fg, width=3)
  d.line((2, s2 - 4, s2 - 2, s2 - 4), fill=fg, width=3)
  cx = s2 // 2
  d.line((cx, s2 // 2 + 2, cx, s2 - 7), fill=fg, width=2)
  return im.resize((size, size), Image.Resampling.LANCZOS)


def _make_traffic_light_widget(
  renderer: Any,
  *,
  is_red: bool,
  is_yellow: bool,
  is_left: bool,
  is_green: bool,
  rem_s: int,
  theme: str,
) -> Image.Image:
  """2x-SSAA Korean 4-lamp horizontal LED traffic signal (적·황·←·녹) with integrated countdown."""
  is_dark = (theme != "light")
  has_timer = (rem_s > 0)
  w_1x = 186 if has_timer else 136
  h_1x = 46
  ss = 2
  pad = 12  # Outer padding for LED bloom & light-mode drop shadow
  w2, h2 = (w_1x + pad * 2) * ss, (h_1x + pad * 2) * ss
  p2 = pad * ss
  bx0, by0, bx1, by1 = p2, p2, w2 - p2, h2 - p2
  bh = by1 - by0
  cy = (by0 + by1) // 2

  im = Image.new("RGBA", (w2, h2), (0, 0, 0, 0))
  # Subtle outer drop shadow in light mode (gives sleek automotive bezel elevation)
  if not is_dark:
    sh = Image.new("RGBA", (w2, h2), (0, 0, 0, 0))
    ImageDraw.Draw(sh).rounded_rectangle((bx0 + 2, by0 + 6, bx1 + 2, by1 + 6), radius=24, fill=(15, 23, 42, 72))
    sh = sh.filter(ImageFilter.GaussianBlur(7))
    im.alpha_composite(sh)

  d = ImageDraw.Draw(im)
  # Brushed anodized dark-gunmetal housing (strictly opaque colors — never reduce pixel alpha!)
  body_fill = (16, 20, 29, 252) if is_dark else (22, 28, 40, 252)
  body_rim = (72, 86, 106, 255) if is_dark else (54, 66, 86, 255)
  d.rounded_rectangle((bx0, by0, bx1, by1), radius=24, fill=body_fill, outline=body_rim, width=2)
  # Sleek metallic top bevel highlight (pre-blended opaque color)
  d.line((bx0 + 24, by0 + 3, bx1 - 24, by0 + 3), fill=(58, 68, 86, 255), width=2)

  # 4 Korean standard horizontal lamps: [Red, Yellow, Left-Arrow, Green]
  pitch = 58
  first_x = bx0 + 44
  r_well = 22
  r_lens = 18

  red_on = bool(is_red and not is_green)
  yel_on = bool(is_yellow and not is_green and not red_on)
  left_on = bool(is_left)
  grn_on = bool(is_green)

  lamp_specs = [
    ("red", first_x + 0 * pitch, red_on, (245, 42, 52), (255, 132, 136), (255, 52, 62, 178), (48, 18, 22)),
    ("yel", first_x + 1 * pitch, yel_on, (250, 180, 14), (255, 228, 118), (255, 182, 18, 168), (50, 40, 16)),
    ("left", first_x + 2 * pitch, left_on, (18, 214, 138), (196, 255, 232), (24, 222, 146, 168), (18, 42, 36)),
    ("grn", first_x + 3 * pitch, grn_on, (18, 214, 132), (146, 252, 206), (22, 222, 138, 172), (18, 44, 34)),
  ]

  # Separate bloom layer so LED glow radiates realistically over housing bezel!
  bloom = Image.new("RGBA", (w2, h2), (0, 0, 0, 0))
  bd = ImageDraw.Draw(bloom)

  for lkind, lx, lit, core_rgb, hi_rgb, glow_rgba, off_rgb in lamp_specs:
    # Recessed black socket well + upper curved sun-visor hood
    d.ellipse((lx - r_well, cy - r_well, lx + r_well, cy + r_well), fill=(7, 9, 14, 255), outline=(44, 52, 68, 255), width=2)
    d.arc((lx - r_well - 1, cy - r_well - 2, lx + r_well + 1, cy + r_well), start=200, end=340, fill=(92, 106, 128, 255), width=3)

    if lit:
      # Rich LED radial bloom
      bd.ellipse((lx - 32, cy - 32, lx + 32, cy + 32), fill=glow_rgba)
      if lkind == "left":
        # Rich emerald backing + blazing crisp mint-white LEFT ARROW glyph!
        d.ellipse((lx - r_lens, cy - r_lens, lx + r_lens, cy + r_lens), fill=(8, 108, 72, 255), outline=(56, 240, 170, 255), width=2)
        arr = [
          (lx - 12, cy),
          (lx - 1, cy - 10),
          (lx - 1, cy - 4),
          (lx + 11, cy - 4),
          (lx + 11, cy + 4),
          (lx - 1, cy + 4),
          (lx - 1, cy + 10),
        ]
        d.polygon(arr, fill=(240, 255, 248, 255))
      else:
        # Deep luminous saturated LED dome with opaque warm-bright inner core & glass highlight!
        outer_rim = _lerp_rgb(core_rgb, (0, 0, 0), 0.18)
        d.ellipse((lx - r_lens, cy - r_lens, lx + r_lens, cy + r_lens), fill=(*outer_rim, 255))
        d.ellipse((lx - r_lens + 2, cy - r_lens + 2, lx + r_lens - 2, cy + r_lens - 2), fill=(*core_rgb, 255))
        d.ellipse((lx - 10, cy - 10, lx + 10, cy + 10), fill=(*hi_rgb, 255))
        d.ellipse((lx - 5, cy - 5, lx + 5, cy + 5), fill=(*_lerp_rgb(hi_rgb, (255, 255, 255), 0.55), 255))
        d.arc((lx - 13, cy - 13, lx + 11, cy + 11), start=205, end=275, fill=(255, 255, 255, 255), width=3)
    else:
      # Dark tinted unlit LED reflector glass + subtle specular dot (opaque!)
      d.ellipse((lx - r_lens, cy - r_lens, lx + r_lens, cy + r_lens), fill=(*off_rgb, 255))
      if lkind == "left":
        arr_dim = [
          (lx - 10, cy), (lx - 1, cy - 8), (lx - 1, cy - 3),
          (lx + 9, cy - 3), (lx + 9, cy + 3), (lx - 1, cy + 3), (lx - 1, cy + 8),
        ]
        d.polygon(arr_dim, fill=(46, 76, 68, 255))
      else:
        spec_dim = _lerp_rgb(off_rgb, (180, 196, 214), 0.22)
        d.arc((lx - 12, cy - 12, lx + 10, cy + 10), start=210, end=270, fill=(*spec_dim, 255), width=2)

  bloom = bloom.filter(ImageFilter.GaussianBlur(11))
  im.alpha_composite(bloom)

  # Re-stamp crisp opaque lit cores over bloom so arrow & specular stay razor-sharp!
  d2 = ImageDraw.Draw(im)
  for lkind, lx, lit, core_rgb, hi_rgb, _gl, _off in lamp_specs:
    if not lit:
      continue
    if lkind == "left":
      arr = [
        (lx - 12, cy), (lx - 1, cy - 10), (lx - 1, cy - 4),
        (lx + 11, cy - 4), (lx + 11, cy + 4), (lx - 1, cy + 4), (lx - 1, cy + 10),
      ]
      d2.polygon(arr, fill=(246, 255, 250, 255))
    else:
      d2.ellipse((lx - 10, cy - 10, lx + 10, cy + 10), fill=(*hi_rgb, 255))
      d2.ellipse((lx - 5, cy - 5, lx + 5, cy + 5), fill=(*_lerp_rgb(hi_rgb, (255, 255, 255), 0.62), 255))
      d2.arc((lx - 13, cy - 13, lx + 11, cy + 11), start=205, end=275, fill=(255, 255, 255, 255), width=3)

  # Sleek bottom phase accent bar aligned along the bottom bezel
  phase_rgb = (255, 68, 76) if red_on else ((255, 194, 28) if yel_on else (34, 218, 146))
  d2.rounded_rectangle((bx0 + 28, by1 - 5, bx1 - 28, by1 - 1), radius=2, fill=(*phase_rgb, 255))

  # Integrated Countdown Compartment (right side inside the same anodized housing!)
  if has_timer:
    div_x = first_x + 3 * pitch + 34
    d2.line((div_x, by0 + 18, div_x, by1 - 18), fill=(72, 84, 104, 255), width=2)
    tx_c = (div_x + bx1 - 4) // 2
    t_col = (255, 108, 114, 255) if red_on else ((253, 212, 72, 255) if yel_on else (68, 236, 168, 255))
    fo_t = renderer._font(34, bold=True, kind="num")
    d2.text((tx_c, cy - 1), f"{rem_s}s", fill=t_col, font=fo_t, anchor="mm")

  return im.resize((w_1x + pad * 2, h_1x + pad * 2), Image.Resampling.LANCZOS)


def _make_blinker_circle(side: int, size: int = 44) -> Image.Image:
  """FFSD floating green circular turn-signal arrow beside ego vehicle."""
  s2 = size * 2
  im = Image.new("RGBA", (s2, s2), (0, 0, 0, 0))
  d = ImageDraw.Draw(im)
  d.ellipse((6, 6, s2 - 6, s2 - 6), fill=(16, 185, 129, 48), outline=(52, 211, 153, 240), width=5)
  cx, cy = s2 // 2, s2 // 2
  if side < 0:
    pts = [(cx - 20, cy), (cx + 2, cy - 17), (cx + 2, cy - 7), (cx + 20, cy - 7),
           (cx + 20, cy + 7), (cx + 2, cy + 7), (cx + 2, cy + 17)]
  else:
    pts = [(cx + 20, cy), (cx - 2, cy - 17), (cx - 2, cy - 7), (cx - 20, cy - 7),
           (cx - 20, cy + 7), (cx - 2, cy + 7), (cx - 2, cy + 17)]
  d.polygon(pts, fill=(52, 211, 153, 255))
  return im.resize((size, size), Image.Resampling.LANCZOS)


def _make_headlight_cone(w: int = 240, h: int = 136) -> Image.Image:
  """Soft dual-beam headlight projection on dark road surface ahead of EV4."""
  im = Image.new("RGBA", (w, h), (0, 0, 0, 0))
  d = ImageDraw.Draw(im)
  # Left & right beams fanning forward
  d.polygon([(w * 0.34, h), (w * 0.04, 10), (w * 0.44, 10), (w * 0.46, h)], fill=(210, 232, 255, 42))
  d.polygon([(w * 0.54, h), (w * 0.56, 10), (w * 0.96, 10), (w * 0.66, h)], fill=(210, 232, 255, 42))
  im = im.filter(ImageFilter.GaussianBlur(14))
  # Fade top cleanly to zero
  grad = Image.new("L", (1, h), 0)
  gp = grad.load()
  for y in range(h):
    t = y / max(1, h - 1)
    gp[0, y] = int(255 * (t ** 1.35))
  grad = grad.resize((w, h))
  a_ch = ImageChops.multiply(im.getchannel("A"), grad)
  im.putalpha(a_ch)
  return im


def _make_minimap_cursor(size: int = 76) -> Image.Image:
  """FFSD 2x-SSAA crisp white ego chevron with soft blue halo for the right 2.5D minimap."""
  s2 = size * 2
  im = Image.new("RGBA", (s2, s2), (0, 0, 0, 0))
  glow = Image.new("RGBA", (s2, s2), (0, 0, 0, 0))
  gd = ImageDraw.Draw(glow)
  cx, cy = s2 // 2, s2 // 2
  gd.ellipse((cx - 42, cy - 42, cx + 42, cy + 42), fill=(56, 148, 255, 165))
  glow = glow.filter(ImageFilter.GaussianBlur(20))
  im.alpha_composite(glow)
  d = ImageDraw.Draw(im)
  # Subtle dark shadow ring underneath arrow so it pops on BOTH dark and light maps
  d.polygon([
    (cx, cy - 33),
    (cx + 27, cy + 27),
    (cx, cy + 15),
    (cx - 27, cy + 27),
  ], fill=(15, 45, 96, 185))
  d.polygon([
    (cx, cy - 29),
    (cx + 23, cy + 23),
    (cx, cy + 11),
    (cx - 23, cy + 23),
  ], fill=(250, 253, 255, 255))
  return im.resize((size, size), Image.Resampling.LANCZOS)


def _make_mini_status_icon(kind: str, theme: str, soc_pct: float = 50.0) -> Image.Image:
  """Tiny crisp battery / thermometer icons for the top-right single-line status bar."""
  im = Image.new("RGBA", (44, 44), (0, 0, 0, 0))
  d = ImageDraw.Draw(im)
  fg = (30, 41, 59, 225) if theme == "light" else (164, 174, 190, 225)
  if kind == "batt":
    # Rounded battery glyph with fill bar
    d.rounded_rectangle((6, 12, 34, 32), radius=5, outline=fg, width=3)
    d.rectangle((35, 18, 39, 26), fill=fg)
    fill_w = max(2, int(round(20 * _clamp(soc_pct / 100.0, 0.0, 1.0))))
    col = (34, 197, 94, 240) if soc_pct > 25.0 else ((245, 158, 11, 240) if soc_pct > 15.0 else (239, 68, 68, 240))
    d.rounded_rectangle((10, 16, 10 + fill_w, 28), radius=2, fill=col)
  else:
    # Thermometer glyph
    d.rounded_rectangle((18, 6, 26, 28), radius=4, outline=fg, width=3)
    d.ellipse((14, 24, 30, 40), fill=fg)
    d.line((22, 16, 22, 30), fill=(96, 165, 250, 245), width=3)
  return im.resize((22, 22), Image.Resampling.LANCZOS)


def _make_pedestrian_sprite(
  facing: str = "right",
  step_phase: int = 0,
  alert: bool = False,
  theme: str = "dark",
) -> Image.Image:
  """Sculpted 2x-grade 3D-shaded Tesla/FFSD metallic pedestrian mannequin with smooth limb joints."""
  w, h = 124, 212
  im = Image.new("RGBA", (w, h), (0, 0, 0, 0))
  d = ImageDraw.Draw(im)
  cx = w // 2
  if alert:
    c_rim = (255, 244, 214, 255)
    c_hi = (252, 202, 108, 255)
    c_mid = (232, 152, 46, 255)
    c_lo = (164, 88, 18, 255)
    c_shoe = (124, 62, 12, 255)
  elif theme == "light":
    c_rim = (118, 134, 156, 255)
    c_hi = (76, 92, 114, 255)
    c_mid = (46, 58, 78, 255)
    c_lo = (26, 35, 50, 255)
    c_shoe = (15, 23, 36, 255)
  else:
    c_rim = (250, 253, 255, 255)
    c_hi = (218, 226, 238, 255)
    c_mid = (164, 176, 194, 255)
    c_lo = (104, 116, 136, 255)
    c_shoe = (74, 84, 100, 255)

  def _limb(pts: list[tuple[float, float]], width: int, col: tuple[int, int, int, int]) -> None:
    d.line(pts, fill=col, width=width, joint="curve")
    r = width * 0.48
    for px, py in pts:
      d.ellipse((px - r, py - r, px + r, py + r), fill=col)

  stride = (-1, 0, 1)[step_phase % 3]
  if facing in ("left", "right"):
    sgn = 1 if facing == "right" else -1
    hip_x, hip_y = cx - sgn * 2, 114
    sh_x, sh_y = cx + sgn * 3, 64
    b_knee = (hip_x - sgn * (4 + stride * 3), 152)
    b_foot = (hip_x - sgn * (17 + stride * 9), 193)
    f_knee = (hip_x + sgn * (11 + stride * 4), 150)
    f_foot = (hip_x + sgn * (18 + stride * 9), 193)

    # Back arm & back leg (cool shadow depth)
    _limb([(sh_x - sgn * 2, sh_y + 5), (sh_x - sgn * (10 + stride * 3), 89), (sh_x - sgn * (16 + stride * 7), 110)], 11, c_lo)
    _limb([(hip_x - sgn * 2, hip_y), b_knee, b_foot], 15, c_lo)
    d.rounded_rectangle((b_foot[0] - 9, b_foot[1] - 4, b_foot[0] + 13 * sgn if sgn > 0 else b_foot[0] + 9, b_foot[1] + 9), radius=5, fill=c_shoe)

    # Sculpted jacket torso with slight natural forward walking lean + rim light
    torso = [
      (sh_x - sgn * 14, sh_y - 5),
      (sh_x + sgn * 15, sh_y - 3),
      (hip_x + sgn * 13, hip_y + 8),
      (hip_x - sgn * 13, hip_y + 8),
    ]
    d.polygon(torso, fill=c_mid)
    d.ellipse((sh_x - 14, sh_y - 11, sh_x + 14, sh_y + 11), fill=c_mid)
    # Lit chest / facing rim plane
    d.polygon([
      (sh_x - sgn * 4, sh_y - 4),
      (sh_x + sgn * 14, sh_y - 2),
      (hip_x + sgn * 11, hip_y + 2),
      (hip_x - sgn * 2, hip_y - 4),
    ], fill=c_hi)
    d.line([(sh_x + sgn * 14, sh_y - 2), (hip_x + sgn * 11, hip_y + 2)], fill=c_rim, width=3)

    # Front leg (lit silver-metallic) + sculpted shoe
    _limb([(hip_x + sgn * 3, hip_y), f_knee, f_foot], 16, c_hi)
    d.line([(hip_x + sgn * 6, hip_y + 2), (f_knee[0] + sgn * 3, f_knee[1]), (f_foot[0] + sgn * 3, f_foot[1])], fill=c_rim, width=3)
    sx0, sx1 = (f_foot[0] - 8, f_foot[0] + 15) if sgn > 0 else (f_foot[0] - 15, f_foot[0] + 8)
    d.rounded_rectangle((sx0, f_foot[1] - 4, sx1, f_foot[1] + 9), radius=5, fill=c_lo)

    # Front swinging arm
    f_elb = (sh_x + sgn * (9 - stride * 2), 92)
    f_hand = (sh_x + sgn * (17 - stride * 7), 112)
    _limb([(sh_x + sgn * 2, sh_y + 5), f_elb, f_hand], 12, c_hi)

    # Neck + 3D spherical head with crown highlight
    hx, hy = cx + sgn * 6, 35
    d.rounded_rectangle((hx - 5, 45, hx + 5, 62), radius=4, fill=c_mid)
    d.ellipse((hx - 16, hy - 16, hx + 16, hy + 16), fill=c_mid)
    d.ellipse((hx - 12, hy - 14, hx + 13, hy + 8), fill=c_hi)
    d.arc((hx - 13, hy - 14, hx + 13, hy + 12), start=210, end=330, fill=c_rim, width=3)
  else:
    _limb([(cx - 10, 114), (cx - 12, 154), (cx - 14, 193)], 16, c_mid)
    _limb([(cx + 10, 114), (cx + 12, 154), (cx + 14, 193)], 16, c_hi)
    d.rounded_rectangle((cx - 21, 58, cx + 21, 120), radius=14, fill=c_mid)
    d.rounded_rectangle((cx - 16, 60, cx + 16, 98), radius=11, fill=c_hi)
    _limb([(cx - 23, 66), (cx - 27, 112)], 12, c_mid)
    _limb([(cx + 23, 66), (cx + 27, 112)], 12, c_hi)
    d.ellipse((cx - 16, 18, cx + 16, 50), fill=c_mid)
    d.ellipse((cx - 12, 20, cx + 12, 40), fill=c_hi)
  return im


def _make_cyclist_sprite(alert: bool = False, theme: str = "dark") -> Image.Image:
  """Sculpted 3D rear-three-quarter cyclist with frame, tire, glowing LED tail lamp & helmet."""
  w, h = 124, 206
  im = Image.new("RGBA", (w, h), (0, 0, 0, 0))
  d = ImageDraw.Draw(im)
  cx = w // 2
  if alert:
    c_rim, c_hi, c_mid, c_lo = (255, 242, 206, 255), (252, 202, 108, 255), (232, 150, 44, 255), (156, 84, 18, 255)
  elif theme == "light":
    c_rim, c_hi, c_mid, c_lo = (118, 134, 156, 255), (72, 86, 108, 255), (42, 54, 72, 255), (22, 30, 44, 255)
  else:
    c_rim, c_hi, c_mid, c_lo = (248, 252, 255, 255), (218, 228, 240, 255), (160, 174, 194, 255), (96, 110, 130, 255)

  # Rear tire + mudguard + lower frame fork
  d.rounded_rectangle((cx - 9, 120, cx + 9, 196), radius=7, fill=(24, 30, 40, 255), outline=(74, 86, 106, 255), width=2)
  d.rounded_rectangle((cx - 5, 124, cx + 5, 192), radius=4, fill=(44, 52, 66, 255))
  d.line([(cx - 12, 116), (cx - 6, 158)], fill=c_lo, width=5)
  d.line([(cx + 12, 116), (cx + 6, 158)], fill=c_mid, width=5)

  # Handlebars with grip ends
  d.line([(cx - 32, 74), (cx + 32, 74)], fill=c_lo, width=6)
  d.rounded_rectangle((cx - 36, 70, cx - 24, 78), radius=3, fill=(32, 38, 48, 255))
  d.rounded_rectangle((cx + 24, 70, cx + 36, 78), radius=3, fill=(32, 38, 48, 255))

  # Rider pedaling legs (offset stride for realistic motion!)
  d.line([(cx - 13, 106), (cx - 16, 146), (cx - 12, 166)], fill=c_lo, width=12, joint="curve")
  d.line([(cx + 13, 106), (cx + 17, 138), (cx + 13, 154)], fill=c_hi, width=12, joint="curve")
  # Rider crouched jacket torso + lit shoulders
  d.rounded_rectangle((cx - 22, 56, cx + 22, 112), radius=16, fill=c_mid)
  d.rounded_rectangle((cx - 18, 57, cx + 18, 92), radius=13, fill=c_hi)
  d.arc((cx - 19, 57, cx + 19, 86), start=200, end=340, fill=c_rim, width=3)
  # Arms reaching to bars
  d.line([(cx - 20, 68), (cx - 27, 74)], fill=c_mid, width=10)
  d.line([(cx + 20, 68), (cx + 27, 74)], fill=c_hi, width=10)

  # Aero bicycle helmet with glossy crown highlight
  d.ellipse((cx - 17, 22, cx + 17, 54), fill=c_mid)
  d.pieslice((cx - 17, 20, cx + 17, 50), start=180, end=360, fill=c_hi)
  d.arc((cx - 13, 23, cx + 13, 44), start=205, end=335, fill=c_rim, width=3)

  # Glowing red LED rear bike taillight
  glow = Image.new("RGBA", (w, h), (0, 0, 0, 0))
  ImageDraw.Draw(glow).ellipse((cx - 14, 114, cx + 14, 142), fill=(255, 58, 66, 155))
  glow = glow.filter(ImageFilter.GaussianBlur(5))
  im.alpha_composite(glow)
  ImageDraw.Draw(im).ellipse((cx - 5, 123, cx + 5, 133), fill=(255, 86, 92, 255))
  return im


def _make_cross_car_sprite(facing: str = "right", theme: str = "dark") -> Image.Image:
  """Sculpted 3D side-profile crossing SUV/fastback with glass reflections, alloy wheels & LEDs."""
  w, h = 280, 120
  im = Image.new("RGBA", (w, h), (0, 0, 0, 0))
  d = ImageDraw.Draw(im)
  if theme == "light":
    body_lo = (60, 74, 94, 255)
    body_hi = (98, 114, 138, 255)
    roof_hi = (132, 148, 170, 255)
    trim_col = (34, 44, 58, 255)
  else:
    body_lo = (128, 138, 154, 255)
    body_hi = (196, 206, 220, 255)
    roof_hi = (232, 238, 248, 255)
    trim_col = (62, 72, 88, 255)
  glass = (18, 26, 38, 255)
  glass_hi = (52, 70, 94, 255)

  # Lower body silhouette (modern sculpted crossover facing right)
  body_poly = [
    (18, 86), (14, 62), (24, 50), (62, 46), (102, 18), (186, 18),
    (228, 46), (262, 52), (268, 66), (264, 88), (236, 92), (42, 92),
  ]
  d.polygon(body_poly, fill=body_lo)
  # Upper lit metallic shoulder & hood
  d.polygon([(24, 52), (64, 46), (102, 18), (186, 18), (228, 46), (260, 52), (264, 66), (20, 66)], fill=body_hi)
  # Roofline crown specular highlight
  d.line([(104, 19), (184, 19), (224, 45)], fill=roof_hi, width=4)
  # Sleek character crease along doors
  d.line([(34, 66), (254, 64)], fill=roof_hi, width=2)
  # Dark lower rocker trim
  d.rounded_rectangle((46, 84, 232, 93), radius=4, fill=trim_col)

  # Tinted panoramic side greenhouse with pillar & diagonal reflection streak
  d.polygon([(74, 47), (106, 23), (182, 23), (214, 47)], fill=glass)
  d.polygon([(114, 24), (132, 24), (118, 46), (100, 46)], fill=glass_hi)
  d.polygon([(156, 24), (168, 24), (154, 46), (142, 46)], fill=glass_hi)
  d.line((144, 23, 141, 47), fill=body_hi, width=5)

  # Glowing LED headlight (right) & red taillight (left)
  glow = Image.new("RGBA", (w, h), (0, 0, 0, 0))
  gd = ImageDraw.Draw(glow)
  gd.ellipse((244, 48, 278, 76), fill=(214, 238, 255, 165))
  gd.ellipse((4, 48, 34, 74), fill=(255, 58, 66, 145))
  glow = glow.filter(ImageFilter.GaussianBlur(6))
  im.alpha_composite(glow)
  d2 = ImageDraw.Draw(im)
  d2.rounded_rectangle((250, 56, 267, 66), radius=3, fill=(248, 253, 255, 255))
  d2.rounded_rectangle((14, 56, 27, 66), radius=3, fill=(248, 68, 72, 255))

  # Sculpted wheel arches + 5-spoke alloy wheels
  for wx in (74, 208):
    d2.ellipse((wx - 26, 66, wx + 26, 118), fill=(10, 14, 20, 255))
    d2.ellipse((wx - 22, 70, wx + 22, 114), fill=(24, 30, 40, 255), outline=(64, 74, 90, 255), width=3)
    d2.ellipse((wx - 13, 79, wx + 13, 105), fill=(138, 150, 168, 255))
    for k in range(5):
      a = math.radians(k * 72.0)
      d2.line((wx, 92, wx + math.cos(a) * 11, 92 + math.sin(a) * 11), fill=(48, 56, 70, 255), width=2)
    d2.ellipse((wx - 4, 88, wx + 4, 96), fill=(208, 218, 232, 255))

  if facing == "left":
    im = im.transpose(Image.Transpose.FLIP_LEFT_RIGHT)
  return im


def _make_oncoming_car_sprite(theme: str = "dark", *, headlights: bool = True) -> Image.Image:
  """Front-facing 3D-shaded oncoming sedan/SUV with crisp white LED headlights facing ego."""
  w, h = 180, 144
  im = Image.new("RGBA", (w, h), (0, 0, 0, 0))
  d = ImageDraw.Draw(im)
  cx = w // 2
  if theme == "light":
    body_lo = (76, 88, 106, 255)
    body_hi = (120, 134, 152, 255)
    hood_hi = (146, 160, 178, 255)
  else:
    body_lo = (118, 128, 144, 255)
    body_hi = (176, 186, 202, 255)
    hood_hi = (212, 220, 232, 255)
  glass = (22, 30, 42, 255)
  grille = (26, 31, 38, 255)
  tire = (18, 21, 26, 255)

  # Front tires
  d.rounded_rectangle((24, 96, 48, 136), radius=6, fill=tire)
  d.rounded_rectangle((w - 48, 96, w - 24, 136), radius=6, fill=tire)
  # Side mirrors
  d.rounded_rectangle((16, 48, 34, 60), radius=5, fill=body_lo)
  d.rounded_rectangle((w - 34, 48, w - 16, 60), radius=5, fill=body_lo)
  # Cabin & roof
  d.polygon([(40, 56), (54, 18), (w - 54, 18), (w - 40, 56)], fill=body_hi)
  # Front windshield (angled toward viewer)
  d.polygon([(46, 54), (58, 24), (w - 58, 24), (w - 46, 54)], fill=glass)
  # Subtle windshield specular reflection
  d.polygon([(58, 27), (82, 27), (68, 50), (50, 50)], fill=(54, 68, 88, 150))
  # Hood & main front fascia
  d.rounded_rectangle((22, 54, w - 22, 118), radius=16, fill=body_lo)
  d.polygon([(34, 54), (w - 34, 54), (w - 28, 76), (28, 76)], fill=hood_hi)
  # Front grille & lower air intake
  d.rounded_rectangle((cx - 34, 78, cx + 34, 98), radius=8, fill=grille, outline=(62, 70, 84, 255), width=2)
  d.rounded_rectangle((cx - 24, 102, cx + 24, 112), radius=4, fill=(22, 26, 32, 255))
  # License plate hint
  d.rounded_rectangle((cx - 16, 94, cx + 16, 104), radius=2, fill=(224, 230, 238, 230))

  # Crisp white LED headlights + soft forward bloom (instant oncoming cue!)
  if headlights:
    glow = Image.new("RGBA", (w, h), (0, 0, 0, 0))
    gd = ImageDraw.Draw(glow)
    gd.ellipse((16, 62, 66, 106), fill=(210, 236, 255, 165))
    gd.ellipse((w - 66, 62, w - 16, 106), fill=(210, 236, 255, 165))
    glow = glow.filter(ImageFilter.GaussianBlur(10))
    im.alpha_composite(glow)
    d = ImageDraw.Draw(im)
  hl_col = (248, 252, 255, 255) if headlights else (196, 206, 220, 255)
  d.rounded_rectangle((28, 78, 54, 90), radius=4, fill=hl_col)
  d.rounded_rectangle((w - 54, 78, w - 28, 90), radius=4, fill=hl_col)
  return im


def _make_oncoming_truck_sprite(theme: str = "dark", *, headlights: bool = True) -> Image.Image:
  """Front-facing 3D-shaded oncoming box truck / bus with tall cab, roof markers & headlights."""
  w, h = 210, 226
  im = Image.new("RGBA", (w, h), (0, 0, 0, 0))
  d = ImageDraw.Draw(im)
  cx = w // 2
  box_col = (148, 158, 174, 255) if theme != "light" else (100, 116, 139, 255)
  cab_hi = (196, 204, 218, 255) if theme != "light" else (126, 140, 160, 255)
  cab_lo = (128, 138, 154, 255) if theme != "light" else (82, 96, 114, 255)
  glass = (22, 30, 42, 255)
  tire = (18, 21, 26, 255)

  # Tall cargo box peeking above cab
  d.rounded_rectangle((22, 10, w - 22, 96), radius=10, fill=box_col, outline=(96, 106, 122, 255), width=2)
  # Roof amber clearance markers
  d.ellipse((34, 18, 44, 28), fill=(251, 191, 36, 240))
  d.ellipse((w - 44, 18, w - 34, 28), fill=(251, 191, 36, 240))
  # Front tires
  d.rounded_rectangle((28, 176, 56, 220), radius=6, fill=tire)
  d.rounded_rectangle((w - 56, 176, w - 28, 220), radius=6, fill=tire)
  # Cab mirrors
  d.rounded_rectangle((12, 88, 24, 126), radius=4, fill=cab_lo)
  d.rounded_rectangle((w - 24, 88, w - 12, 126), radius=4, fill=cab_lo)
  # Main cab front
  d.rounded_rectangle((26, 62, w - 26, 194), radius=14, fill=cab_lo)
  d.rounded_rectangle((30, 66, w - 30, 134), radius=10, fill=cab_hi)
  # Large front truck windshield
  d.rounded_rectangle((38, 76, w - 38, 128), radius=8, fill=glass)
  # Wide front grille
  d.rounded_rectangle((46, 140, w - 46, 172), radius=6, fill=(28, 34, 42, 255))
  for gy in (148, 156, 164):
    d.line((54, gy, w - 54, gy), fill=(62, 72, 86, 220), width=2)
  # Heavy bumper
  d.rounded_rectangle((24, 176, w - 24, 198), radius=6, fill=(72, 80, 94, 255))

  if headlights:
    glow = Image.new("RGBA", (w, h), (0, 0, 0, 0))
    gd = ImageDraw.Draw(glow)
    gd.ellipse((18, 152, 70, 198), fill=(214, 238, 255, 170))
    gd.ellipse((w - 70, 152, w - 18, 198), fill=(214, 238, 255, 170))
    glow = glow.filter(ImageFilter.GaussianBlur(10))
    im.alpha_composite(glow)
    d = ImageDraw.Draw(im)
  hl_col = (248, 252, 255, 255) if headlights else (196, 206, 220, 255)
  d.rounded_rectangle((32, 166, 60, 180), radius=4, fill=hl_col)
  d.rounded_rectangle((w - 60, 166, w - 32, 180), radius=4, fill=hl_col)
  return im


def _draw_3d_crosswalk(
  d: Any,
  x_start: float,
  len_m: float,
  y_min: float,
  y_max: float,
  path_pts: list[tuple[float, float]],
  is_dark: bool,
  bg_rgb: tuple[int, int, int],
) -> None:
  """Project 3D zebra crosswalk stripes across the roadway with smooth distance fog."""
  x0 = max(1.0, x_start)
  x1 = min(_MAX_ROAD_X - 2.0, x_start + max(2.2, len_m))
  if x1 <= x0 + 0.5:
    return
  xs_p = [p[0] for p in path_pts]
  ys_p = [p[1] for p in path_pts]
  yc0 = _sample_poly_y(xs_p, ys_p, x0)
  yc1 = _sample_poly_y(xs_p, ys_p, x1)
  xm = 0.5 * (x0 + x1)
  fog = _clamp((xm - 22.0) / (_MAX_ROAD_X - 22.0), 0.0, 1.0)
  vis = (1.0 - fog) ** 1.35
  if vis <= 0.05:
    return
  base_rgb = (218, 224, 234) if is_dark else (72, 84, 102)
  col = _lerp_rgb(bg_rgb, base_rgb, vis * 0.92)
  stripe_w = 0.52
  stripe_pitch = 1.04
  cur_y = y_min
  while cur_y + stripe_w <= y_max + 0.05:
    p0l = _project_3d(x0, yc0 + cur_y)
    p0r = _project_3d(x0, yc0 + cur_y + stripe_w)
    p1r = _project_3d(x1, yc1 + cur_y + stripe_w)
    p1l = _project_3d(x1, yc1 + cur_y)
    if p0l and p0r and p1r and p1l:
      d.polygon([(p0l[0], p0l[1]), (p0r[0], p0r[1]), (p1r[0], p1r[1]), (p1l[0], p1l[1])], fill=col)
    cur_y += stripe_pitch


def _draw_3d_yellow_hatch(
  d: Any,
  hatch: dict[str, Any],
  path_pts: list[tuple[float, float]],
  bg_rgb: tuple[int, int, int],
) -> None:
  """Project 3D Korean yellow diagonal median/safety hatched island (00:12-00:19 in video!)."""
  x_s = max(-1.5, _f(hatch.get("x_start", -1.5), -1.5))
  x_e = min(_MAX_ROAD_X - 4.0, _f(hatch.get("x_end", 58.0), 58.0))
  y_in = _f(hatch.get("y_inner", -5.2), -5.2)
  y_out = _f(hatch.get("y_outer", -7.2), -7.2)
  if y_in > y_out:
    y_lo, y_hi = y_out, y_in
  else:
    y_lo, y_hi = y_in, y_out
  if x_e <= x_s + 2.0 or (y_hi - y_lo) < 0.6:
    return
  xs_p = [p[0] for p in path_pts]
  ys_p = [p[1] for p in path_pts]
  yel = (232, 160, 28)
  # Diagonal hatched bars every 2.8m
  cur_x = x_s
  while cur_x < x_e - 1.5:
    fog = _clamp((cur_x - 22.0) / (_MAX_ROAD_X - 22.0), 0.0, 1.0)
    vis = (1.0 - fog) ** 1.4
    if vis > 0.05:
      col = _lerp_rgb(bg_rgb, yel, vis * 0.85)
      yc0 = _sample_poly_y(xs_p, ys_p, cur_x)
      yc1 = _sample_poly_y(xs_p, ys_p, cur_x + 1.55)
      p0 = _project_3d(cur_x, yc0 + y_lo + 0.12)
      p1 = _project_3d(cur_x + 0.45, yc0 + y_lo + 0.12)
      p2 = _project_3d(cur_x + 1.95, yc1 + y_hi - 0.12)
      p3 = _project_3d(cur_x + 1.50, yc1 + y_hi - 0.12)
      if p0 and p1 and p2 and p3:
        d.polygon([(p0[0], p0[1]), (p1[0], p1[1]), (p2[0], p2[1]), (p3[0], p3[1])], fill=col)
    cur_x += 2.75
  # Outer yellow border strips framing the hatched zone
  x_samples = [x_s + (x_e - x_s) * (k / 14.0) for k in range(15)]
  b1 = [(xv, _sample_poly_y(xs_p, ys_p, xv) + y_lo) for xv in x_samples]
  b2 = [(xv, _sample_poly_y(xs_p, ys_p, xv) + y_hi) for xv in x_samples]
  _draw_3d_ribbon_strip(d, b1, 0.065, yel, bg_rgb, dashed=False)
  _draw_3d_ribbon_strip(d, b2, 0.065, yel, bg_rgb, dashed=False)


def _draw_3d_road_arrows(
  d: Any,
  arrows: list[dict[str, Any]],
  path_pts: list[tuple[float, float]],
  is_dark: bool,
  bg_rgb: tuple[int, int, int],
) -> None:
  """Project 3D painted lane-direction pavement arrows (straight/left/right/combo)."""
  if not arrows:
    return
  xs_p = [p[0] for p in path_pts]
  ys_p = [p[1] for p in path_pts]
  base_rgb = (186, 196, 212) if is_dark else (86, 98, 118)

  def _poly_m(pts_m: list[tuple[float, float]], x_base: float, y_base: float, col: tuple[int, int, int]) -> None:
    scr = []
    for dx, dy in pts_m:
      x_w = x_base + dx
      y_w = _sample_poly_y(xs_p, ys_p, x_w) + y_base + dy
      p = _project_3d(x_w, y_w)
      if p is None:
        return
      scr.append((p[0], p[1]))
    if len(scr) >= 3:
      d.polygon(scr, fill=col)

  for arr in arrows:
    x_a = _f(arr.get("x", 0.0))
    y_a = _f(arr.get("y", 0.0))
    adir = str(arr.get("dir", "straight") or "straight").lower()
    if not (2.5 <= x_a <= 54.0):
      continue
    fog = _clamp((x_a - 18.0) / 40.0, 0.0, 1.0)
    vis = (1.0 - fog) ** 1.35
    if vis <= 0.06:
      continue
    col = _lerp_rgb(bg_rgb, base_rgb, vis * 0.78)
    # Main stem (common to all directions)
    _poly_m([(0.0, -0.14), (0.0, 0.14), (2.7, 0.14), (2.7, -0.14)], x_a, y_a, col)
    if adir in ("straight", "straight_left", "straight_right"):
      _poly_m([(2.4, -0.52), (4.2, 0.0), (2.4, 0.52)], x_a, y_a, col)
    if adir in ("left", "straight_left"):
      _poly_m([(1.6, -0.10), (1.6, -0.82), (2.25, -0.82), (2.25, -0.10)], x_a, y_a, col)
      _poly_m([(1.15, -0.78), (2.70, -0.78), (1.92, -1.36)], x_a, y_a, col)
    if adir in ("right", "straight_right"):
      _poly_m([(1.6, 0.10), (1.6, 0.82), (2.25, 0.82), (2.25, 0.10)], x_a, y_a, col)
      _poly_m([(1.15, 0.78), (2.70, 0.78), (1.92, 1.36)], x_a, y_a, col)


def _extract_live_road_geometry(st: Any) -> dict[str, Any]:
  """Build unified real-time 3D road geometry (lanes, road edges, path) in vehicle meters.

  Priority 1: Direct live `modelV2` 3D polylines (`ar_lanes_xyz`, `ar_road_edges_xyz`, `ar_pos_xyz`)
              so curves, lane width changes, splits, and merges render immediately as seen.
  Priority 2: Smooth parametric synthesis from `path_y_coeffs` / `desired_curvature` + lane layout
              when running on bench simulator or before first modelV2 packet.
  """
  # Dense sampling x-grid from behind rear bumper (-1.8m) to horizon fog (_MAX_ROAD_X)
  x_grid = [
    -1.8, -0.5, 0.8, 2.2, 4.0, 6.2, 8.8, 11.8, 15.2, 19.0,
    23.5, 28.5, 34.0, 40.0, 47.0, 55.0, 64.0, 74.0,
  ]

  ar_lanes = getattr(st, "ar_lanes_xyz", None) or []
  has_live_lanes = (
    len(ar_lanes) >= 4
    and len(ar_lanes[1][0]) >= 4
    and len(ar_lanes[2][0]) >= 4
    and max(_f(getattr(st, "mv_l1_prob", 0.0)), _f(getattr(st, "mv_r1_prob", 0.0))) >= 0.25
  )

  # Path polyline y(x) in right-positive meters
  ar_pos = getattr(st, "ar_pos_xyz", None)
  has_live_pos = bool(ar_pos and len(ar_pos[0]) >= 4)

  yc = getattr(st, "path_y_coeffs", None) or []
  des_curv = _f(getattr(st, "desired_curvature", 0.0))
  curv = des_curv if abs(des_curv) > 1e-5 else _f(getattr(st, "curvature", 0.0))
  # openpilot curvature > 0 = left turn -> right-positive y bends negative (-0.5 * k * x^2)
  # Check path_y_coeffs (openpilot drivingModelData.path.yCoefficients: c0*x^3 + c1*x^2 + c2*x + c3, left-positive or right-positive)
  # In turzx_hud.py: curv < 0 bends right (+), curv > 0 bends left (-).
  def _synth_center_y(x: float) -> float:
    xf = max(0.0, x)
    # Smooth quadratic curvature curve matching real highway/city bend
    return -0.5 * curv * (xf * xf) * 1.15

  if has_live_pos:
    px_raw, py_raw = ar_pos[0], ar_pos[1]
    path_pts = [(x, _sample_poly_y(px_raw, py_raw, x)) for x in x_grid]
  else:
    path_pts = [(x, _synth_center_y(x)) for x in x_grid]

  # Resolve lane styles (yellow / blue / solid / dashed)
  l_yellow = bool(getattr(st, "lane_left_yellow", False))
  r_yellow = bool(getattr(st, "lane_right_yellow", False))
  l_blue = bool(getattr(st, "lane_left_blue", False))
  r_blue = bool(getattr(st, "lane_right_blue", False))
  l_solid = bool(getattr(st, "lane_left_solid", False))
  r_solid = bool(getattr(st, "lane_right_solid", False))

  ego_lane_cur = int(getattr(st, "atc_lane_cur", 0) or getattr(st, "lane_current", 0) or 0)
  ego_lane_tot = int(getattr(st, "atc_lane_tot", 0) or getattr(st, "lane_count", 0) or 0)
  if ego_lane_tot <= 0:
    ego_lane_tot = int(getattr(st, "tmap_lane_count", 0) or getattr(st, "adasis_map_lane_count", 0) or 0)
  if ego_lane_tot >= 2 and 1 <= ego_lane_cur <= ego_lane_tot:
    lanes_left = ego_lane_cur - 1
    lanes_right = ego_lane_tot - ego_lane_cur
  else:
    lanes_left = 1
    lanes_right = 1

  lanes_out: list[dict[str, Any]] = []
  edges_out: list[list[tuple[float, float]]] = []

  if has_live_lanes:
    probs = [
      _f(getattr(st, "mv_l2_prob", 0.0)),
      _f(getattr(st, "mv_l1_prob", 0.0)),
      _f(getattr(st, "mv_r1_prob", 0.0)),
      _f(getattr(st, "mv_r2_prob", 0.0)),
    ]
    roles = ["L2", "L1", "R1", "R2"]
    for idx in range(4):
      prob = probs[idx]
      lx_raw, ly_raw = ar_lanes[idx][0], ar_lanes[idx][1]
      if prob < 0.18 or len(lx_raw) < 3:
        continue
      pts = [(x, _sample_poly_y(lx_raw, ly_raw, x)) for x in x_grid]
      role = roles[idx]
      if role == "L1":
        style = "yellow" if l_yellow else ("blue" if l_blue else ("solid" if l_solid else "dashed"))
      elif role == "R1":
        style = "yellow" if r_yellow else ("blue" if r_blue else ("solid" if r_solid else "dashed"))
      elif role == "L2":
        style = "yellow" if (lanes_left == 1 and l_yellow) else "dashed"
      else:
        style = "solid" if lanes_right <= 1 else "dashed"
      lanes_out.append({"role": role, "pts": pts, "style": style, "prob": prob})

    ar_edges = getattr(st, "ar_road_edges_xyz", None) or []
    for idx_e in range(min(2, len(ar_edges))):
      ex_raw, ey_raw = ar_edges[idx_e][0], ar_edges[idx_e][1]
      if len(ex_raw) >= 3:
        edges_out.append([(x, _sample_poly_y(ex_raw, ey_raw, x)) for x in x_grid])
  else:
    # Synthetic real-time 3D multi-lane geometry driven by curvature, lane_left_y/right_y & TBT
    lane_w = 3.45
    l1_y0 = _clamp(_f(getattr(st, "lane_left_y", -1.72), -1.72), -2.4, -1.2)
    r1_y0 = _clamp(_f(getattr(st, "lane_right_y", 1.72), 1.72), 1.2, 2.4)
    if r1_y0 - l1_y0 >= 2.6:
      lane_w = r1_y0 - l1_y0
    smooth_shift = _clamp(_f(getattr(st, "_smooth_lane_center_m", 0.0)), -1.2, 1.2)

    # Left lanes: L1 (inner), L2, ... plus outer boundary of leftmost lane (vis_l=0 when ego is in lane 1!)
    vis_l = min(max(0, lanes_left), 3)
    vis_r = min(max(0, lanes_right), 3)
    for k in range(vis_l + 1, 0, -1):
      y_off = l1_y0 - (k - 1) * lane_w - smooth_shift
      pts = [(x, _synth_center_y(x) + y_off) for x in x_grid]
      is_inner = (k == 1)
      is_outer = (k == vis_l + 1)
      if is_inner and l_yellow:
        style = "yellow"
      elif is_outer and (lanes_left <= 1 or l_yellow):
        style = "yellow"
      elif is_inner and l_blue:
        style = "blue"
      elif is_outer or (is_inner and l_solid):
        style = "solid"
      else:
        style = "dashed"
      lanes_out.append({"role": "L1" if is_inner else f"L{k}", "pts": pts, "style": style, "prob": 0.95})

    for k in range(1, vis_r + 2):
      y_off = r1_y0 + (k - 1) * lane_w - smooth_shift
      pts = [(x, _synth_center_y(x) + y_off) for x in x_grid]
      is_inner = (k == 1)
      is_outer = (k == vis_r + 1)
      if is_inner and r_yellow:
        style = "yellow"
      elif is_inner and r_blue:
        style = "blue"
      elif is_outer or (is_inner and r_solid):
        style = "solid"
      else:
        style = "dashed"
      lanes_out.append({"role": "R1" if is_inner else f"R{k}", "pts": pts, "style": style, "prob": 0.95})

    # Optional highway exit / fork branch line when TBT is fork_right / fork_left
    tbt_dir = str(getattr(st, "tbt_dir", "none") or "none")
    tbt_active = bool(getattr(st, "tbt_active", False))
    if tbt_active and tbt_dir in ("fork_right", "fork_left"):
      sgn = 1.0 if tbt_dir == "fork_right" else -1.0
      base_off = (r1_y0 + vis_r * lane_w) if sgn > 0 else (l1_y0 - vis_l * lane_w)
      fork_pts = []
      for x in x_grid:
        flare = max(0.0, (x - 14.0) / 48.0) ** 1.45 * 5.8 * sgn
        fork_pts.append((x, _synth_center_y(x) + base_off + flare))
      lanes_out.append({"role": "FORK", "pts": fork_pts, "style": "solid", "prob": 0.85})

    # Subtle road edges outside outermost lanes (skip left road edge when opposite lanes are drawn beyond yellow median!)
    e_l_off = l1_y0 - vis_l * lane_w - 0.85 - smooth_shift
    e_r_off = r1_y0 + vis_r * lane_w + 0.85 - smooth_shift
    has_opp_hint = bool(
      l_yellow
      and (
        bool(getattr(st, "ffsd_double_yellow_left", False))
        or bool(getattr(st, "oncoming_vehicles", None))
        or any(isinstance(o, dict) and str(o.get("kind", "")).startswith("oncoming_") for o in (getattr(st, "ffsd_objects", None) or []))
      )
    )
    if not has_opp_hint:
      edges_out.append([(x, _synth_center_y(x) + e_l_off) for x in x_grid])
    edges_out.append([(x, _synth_center_y(x) + e_r_off) for x in x_grid])

  return {
    "x_grid": x_grid,
    "lanes": lanes_out,
    "edges": edges_out,
    "path": path_pts,
    "ego_lane_cur": ego_lane_cur,
    "ego_lane_tot": ego_lane_tot,
  }


def _draw_3d_ribbon_strip(
  d: ImageDraw.ImageDraw,
  pts: list[tuple[float, float]],
  half_w_m: float,
  base_rgb: tuple[int, int, int],
  bg_rgb: tuple[int, int, int],
  *,
  dashed: bool = False,
  phase_m: float = 0.0,
  dash_len: float = 5.2,
  gap_len: float = 4.6,
  glow_rgb: tuple[int, int, int] | None = None,
) -> None:
  """Render a perspective-tapered 3D lane/edge strip with smooth distance black-fog fade."""
  if len(pts) < 2:
    return
  cycle = dash_len + gap_len
  for i in range(len(pts) - 1):
    x0, y0 = pts[i]
    x1, y1 = pts[i + 1]
    if x1 <= -2.0 or x0 >= _MAX_ROAD_X:
      continue
    xm = 0.5 * (x0 + x1)
    # Distance fog fade into pure black beyond 26m
    fog = _clamp((xm - 24.0) / (_MAX_ROAD_X - 24.0), 0.0, 1.0)
    vis = (1.0 - fog) ** 1.45
    if vis <= 0.03:
      continue
    col = _lerp_rgb(bg_rgb, base_rgb, vis)

    if dashed:
      # Subdivide segment along world-fixed dash pattern scrolled by road_phase_m
      seg_dx = max(1e-4, x1 - x0)
      cur_x = x0
      while cur_x < x1 - 0.05:
        u = (cur_x + phase_m) % cycle
        if u < dash_len:
          sub_end = min(x1, cur_x + (dash_len - u))
          t0 = (cur_x - x0) / seg_dx
          t1 = (sub_end - x0) / seg_dx
          sy0 = y0 + (y1 - y0) * t0
          sy1 = y0 + (y1 - y0) * t1
          p0l = _project_3d(cur_x, sy0 - half_w_m)
          p0r = _project_3d(cur_x, sy0 + half_w_m)
          p1r = _project_3d(sub_end, sy1 + half_w_m)
          p1l = _project_3d(sub_end, sy1 - half_w_m)
          if p0l and p0r and p1r and p1l:
            d.polygon([(p0l[0], p0l[1]), (p0r[0], p0r[1]), (p1r[0], p1r[1]), (p1l[0], p1l[1])], fill=col)
          cur_x = sub_end + 0.02
        else:
          cur_x += (cycle - u) + 0.02
    else:
      if glow_rgb is not None:
        g_col = _lerp_rgb(bg_rgb, glow_rgb, vis * 0.55)
        ghw = half_w_m * 2.9
        g0l = _project_3d(x0, y0 - ghw)
        g0r = _project_3d(x0, y0 + ghw)
        g1r = _project_3d(x1, y1 + ghw)
        g1l = _project_3d(x1, y1 - ghw)
        if g0l and g0r and g1r and g1l:
          d.polygon([(g0l[0], g0l[1]), (g0r[0], g0r[1]), (g1r[0], g1r[1]), (g1l[0], g1l[1])], fill=g_col)
      p0l = _project_3d(x0, y0 - half_w_m)
      p0r = _project_3d(x0, y0 + half_w_m)
      p1r = _project_3d(x1, y1 + half_w_m)
      p1l = _project_3d(x1, y1 - half_w_m)
      if p0l and p0r and p1r and p1l:
        d.polygon([(p0l[0], p0l[1]), (p0r[0], p0r[1]), (p1r[0], p1r[1]), (p1l[0], p1l[1])], fill=col)


def _smoothstep(t: float) -> float:
  t = _clamp(t, 0.0, 1.0)
  return t * t * (3.0 - 2.0 * t)


def _draw_3d_lane_change_and_gap(
  d: Any,
  path_pts: list[tuple[float, float]],
  *,
  lc_dir: int,
  lc_changing: bool,
  gap_blocked: bool,
  gap_seek_mode: str,
  phase_m: float,
  bg_rgb: tuple[int, int, int],
) -> None:
  """Render 2x-SSAA 3D target-lane gap landing window + lateral steering chevrons directly in stage."""
  if lc_dir not in (-1, 1):
    return
  xs_p = [p[0] for p in path_pts]
  ys_p = [p[1] for p in path_pts]
  target_y_off = lc_dir * 3.45
  is_dark = (bg_rgb[0] < 120)

  if gap_seek_mode == "yield":
    gx0, gx1 = 4.5, 15.0
  elif gap_seek_mode == "advance":
    gx0, gx1 = 17.5, 31.0
  else:
    gx0, gx1 = 7.0, 22.5

  if gap_blocked and gap_seek_mode == "none":
    edge_rgb = (248, 84, 72)
    fill_t = 0.22 if is_dark else 0.16
  elif gap_seek_mode in ("yield", "advance"):
    edge_rgb = (251, 191, 36)
    fill_t = 0.24 if is_dark else 0.17
  else:
    edge_rgb = (34, 211, 153) if lc_changing else (56, 189, 248)
    fill_t = (0.24 if lc_changing else 0.20) if is_dark else 0.16

  fill_rgb = _lerp_rgb(bg_rgb, edge_rgb, fill_t)
  tick_rgb = _lerp_rgb(bg_rgb, edge_rgb, 0.45)

  steps = 8
  left_pts: list[tuple[float, float]] = []
  right_pts: list[tuple[float, float]] = []
  hw_slot = 1.28
  for i in range(steps + 1):
    xv = gx0 + (gx1 - gx0) * (i / steps)
    yc = _sample_poly_y(xs_p, ys_p, xv) + target_y_off
    pl = _project_3d(xv, yc - hw_slot)
    pr = _project_3d(xv, yc + hw_slot)
    if pl and pr:
      left_pts.append((pl[0], pl[1]))
      right_pts.append((pr[0], pr[1]))

  if len(left_pts) >= 2 and len(right_pts) >= 2:
    poly = left_pts + list(reversed(right_pts))
    d.polygon(poly, fill=fill_rgb)
    # Internal longitudinal tick bars inside target landing pad
    for frac in (0.33, 0.66):
      xm = gx0 + (gx1 - gx0) * frac
      ym = _sample_poly_y(xs_p, ys_p, xm) + target_y_off
      pa = _project_3d(xm, ym - hw_slot * 0.74)
      pb = _project_3d(xm, ym + hw_slot * 0.74)
      if pa and pb:
        d.line([(pa[0], pa[1]), (pb[0], pb[1])], fill=tick_rgb, width=1)
    # Crisp 2x-SSAA glowing border around target gap window
    d.line(poly + [poly[0]], fill=edge_rgb, width=2)

  # Animated lateral chevrons sweeping from ego lane toward target lane (<<< or >>>)
  anim_shift = (phase_m * 0.14) % 1.0
  for k in range(3):
    u = ((k / 3.0) + anim_shift) % 1.0
    x_c = 7.5 + u * 8.5
    y_c = _sample_poly_y(xs_p, ys_p, x_c) + lc_dir * (0.9 + u * 2.15)
    alpha_k = math.sin(u * math.pi)
    if alpha_k <= 0.15:
      continue
    col = _lerp_rgb(bg_rgb, edge_rgb, 0.35 + 0.65 * alpha_k)
    pt_tip = _project_3d(x_c + 0.65, y_c + lc_dir * 0.55)
    pt_a = _project_3d(x_c - 0.55, y_c - lc_dir * 0.15)
    pt_b = _project_3d(x_c + 1.85, y_c - lc_dir * 0.15)
    if pt_tip and pt_a and pt_b:
      d.line([(pt_a[0], pt_a[1]), (pt_tip[0], pt_tip[1]), (pt_b[0], pt_b[1])], fill=col, width=3)


def _draw_3d_speed_bump(
  d: Any,
  bump_dist_m: float,
  path_pts: list[tuple[float, float]],
  bg_rgb: tuple[int, int, int],
) -> None:
  """Project subtle FFSD-style 3D yellow/black speed bump + white approach triangles on ego lane."""
  if not (2.0 <= bump_dist_m <= 58.0):
    return
  xs_p = [p[0] for p in path_pts]
  ys_p = [p[1] for p in path_pts]
  x0 = max(2.0, bump_dist_m)
  x1 = min(_MAX_ROAD_X - 2.0, x0 + 1.55)
  yc0 = _sample_poly_y(xs_p, ys_p, x0)
  yc1 = _sample_poly_y(xs_p, ys_p, x1)
  fog = _clamp((x0 - 20.0) / 42.0, 0.0, 1.0)
  vis = (1.0 - fog) ** 1.3
  if vis <= 0.06:
    return

  # 3 painted white approach triangles right before the bump
  xt = x0 - 2.3
  if xt >= 1.5:
    yct = _sample_poly_y(xs_p, ys_p, xt)
    tri_col = _lerp_rgb(bg_rgb, (215, 224, 236), vis * 0.85)
    for dy_t in (-0.95, 0.0, 0.95):
      pt_tip = _project_3d(xt + 0.95, yct + dy_t)
      pt_l = _project_3d(xt, yct + dy_t - 0.30)
      pt_r = _project_3d(xt, yct + dy_t + 0.30)
      if pt_tip and pt_l and pt_r:
        d.polygon([(pt_tip[0], pt_tip[1]), (pt_l[0], pt_l[1]), (pt_r[0], pt_r[1])], fill=tri_col)

  # Alternating yellow & dark-charcoal convex hazard blocks across lane width
  yel = _lerp_rgb(bg_rgb, (248, 196, 26), vis * 0.96)
  blk = _lerp_rgb(bg_rgb, (24, 30, 40), vis * 0.96)
  n_seg = 8
  w_tot = 3.20
  for i in range(n_seg):
    yl = -w_tot * 0.5 + (w_tot * i) / n_seg
    yr = -w_tot * 0.5 + (w_tot * (i + 1)) / n_seg
    p0l = _project_3d(x0, yc0 + yl, 0.04)
    p0r = _project_3d(x0, yc0 + yr, 0.04)
    p1r = _project_3d(x1, yc1 + yr, 0.14)
    p1l = _project_3d(x1, yc1 + yl, 0.14)
    if p0l and p0r and p1r and p1l:
      d.polygon([(p0l[0], p0l[1]), (p0r[0], p0r[1]), (p1r[0], p1r[1]), (p1l[0], p1l[1])], fill=(yel if i % 2 == 0 else blk))


def _draw_3d_tunnel_ribs(
  d: Any,
  path_pts: list[tuple[float, float]],
  phase_m: float,
  is_dark: bool,
  bg_rgb: tuple[int, int, int],
) -> None:
  """Render subtle 3D tunnel overhead horseshoe ribs scrolling along the road."""
  xs_p = [p[0] for p in path_pts]
  ys_p = [p[1] for p in path_pts]
  spacing = 14.0
  offset = spacing - (phase_m % spacing)
  rib_rgb = (68, 82, 102) if is_dark else (120, 134, 152)
  lamp_rgb = (251, 191, 36)
  x_cur = 5.5 + offset * 0.65
  while x_cur < 56.0:
    fog = _clamp((x_cur - 16.0) / 42.0, 0.0, 1.0)
    vis = (1.0 - fog) ** 1.35
    if vis > 0.08:
      yc = _sample_poly_y(xs_p, ys_p, x_cur)
      col = _lerp_rgb(bg_rgb, rib_rgb, vis * 0.78)
      arch_pts = []
      for k in range(13):
        ang = math.pi * (k / 12.0)
        ry = yc - math.cos(ang) * 6.4
        rz = 0.2 + math.sin(ang) * 5.2
        p = _project_3d(x_cur, ry, rz)
        if p is not None:
          arch_pts.append((p[0], p[1]))
      if len(arch_pts) >= 4:
        w_px = max(1, int(round(3.0 * vis)))
        d.line(arch_pts, fill=col, width=w_px)
        # Subtle warm ceiling tunnel light bar at crown
        p_la = _project_3d(x_cur, yc - 0.75, 5.25)
        p_lb = _project_3d(x_cur, yc + 0.75, 5.25)
        if p_la and p_lb:
          d.line([(p_la[0], p_la[1]), (p_lb[0], p_lb[1])], fill=_lerp_rgb(bg_rgb, lamp_rgb, vis * 0.75), width=max(2, w_px))
    x_cur += spacing


def _draw_3d_tollgate(
  d: Any,
  path_pts: list[tuple[float, float]],
  phase_m: float,
  is_dark: bool,
  bg_rgb: tuple[int, int, int],
  *,
  lane_offsets: tuple[int, ...] = (0,),
  lane_width_m: float = 3.45,
) -> None:
  """Render authentic Korean Expressway Blue Hi-Pass lane guidance carpet ONLY in verified Hi-Pass lane(s)."""
  if not lane_offsets:
    return
  xs_p = [p[0] for p in path_pts]
  ys_p = [p[1] for p in path_pts]
  x_start = -1.8
  x_end = 54.0
  hp_fill = (16, 112, 224) if is_dark else (37, 99, 235)
  hp_edge = (56, 189, 248) if is_dark else (14, 165, 233)
  chev_rgb = (186, 236, 255) if is_dark else (255, 255, 255)
  steps = 20
  x_samples = [x_start + (x_end - x_start) * (k / 20.0) for k in range(21)]

  for loff in lane_offsets:
    y_shift = float(loff) * lane_width_m
    is_adj = (loff != 0)
    fill_gain = (0.36 if is_dark else 0.25) if is_adj else (0.32 if is_dark else 0.22)
    # 1) Smooth continuous Korean Hi-Pass Blue lane paint extending cleanly to horizon fog
    for i in range(steps):
      xa = x_start + (x_end - x_start) * (i / steps)
      xb = x_start + (x_end - x_start) * ((i + 1) / steps)
      xm = 0.5 * (xa + xb)
      fog = _clamp((xm - 18.0) / (x_end - 18.0), 0.0, 1.0)
      vis = ((1.0 - fog) ** 1.35) * fill_gain
      if vis <= 0.02:
        continue
      ya = _sample_poly_y(xs_p, ys_p, xa) + y_shift
      yb = _sample_poly_y(xs_p, ys_p, xb) + y_shift
      col = _lerp_rgb(bg_rgb, hp_fill, vis)
      p0l = _project_3d(xa, ya - 1.34)
      p0r = _project_3d(xa, ya + 1.34)
      p1r = _project_3d(xb, yb + 1.34)
      p1l = _project_3d(xb, yb - 1.34)
      if p0l and p0r and p1r and p1l:
        d.polygon([(p0l[0], p0l[1]), (p0r[0], p0r[1]), (p1r[0], p1r[1]), (p1l[0], p1l[1])], fill=col)

    # 2) Crisp twin glowing cyan Hi-Pass lane guidance edge lines
    left_rail = [(xv, _sample_poly_y(xs_p, ys_p, xv) + y_shift - 1.32) for xv in x_samples]
    right_rail = [(xv, _sample_poly_y(xs_p, ys_p, xv) + y_shift + 1.32) for xv in x_samples]
    _draw_3d_ribbon_strip(d, left_rail, 0.062, hp_edge, bg_rgb, dashed=False, glow_rgb=(56, 189, 248))
    _draw_3d_ribbon_strip(d, right_rail, 0.062, hp_edge, bg_rgb, dashed=False, glow_rgb=(56, 189, 248))

    # 3) Animated cyan/white forward Hi-Pass lane chevrons
    spacing = 9.0
    off = (phase_m * 0.70) % spacing
    xc = 6.5 + off
    while xc < 44.0:
      fog = _clamp((xc - 16.0) / 30.0, 0.0, 1.0)
      vis = (1.0 - fog) ** 1.3
      if vis > 0.12:
        yc0 = _sample_poly_y(xs_p, ys_p, xc) + y_shift
        yc1 = _sample_poly_y(xs_p, ys_p, xc + 1.65) + y_shift
        c_col = _lerp_rgb(bg_rgb, chev_rgb, vis * 0.85)
        pl = _project_3d(xc, yc0 - 0.88)
        pt = _project_3d(xc + 1.65, yc1)
        pr = _project_3d(xc, yc0 + 0.88)
        if pl and pt and pr:
          d.line([(pl[0], pl[1]), (pt[0], pt[1]), (pr[0], pr[1])], fill=c_col, width=max(1, int(round(3.0 * vis))))
      xc += spacing


def _draw_3d_turn_arc(
  d: Any,
  path_pts: list[tuple[float, float]],
  *,
  tbt_dir: str,
  tbt_dist_m: float,
  tbt_label: str = "",
  bg_rgb: tuple[int, int, int],
  near_rgb: tuple[int, int, int],
  far_rgb: tuple[int, int, int],
) -> None:
  """Render 3D intersection crossroad / roundabout / IC fork + sweeping blue trajectory arc."""
  is_rb = _is_roundabout_dir(tbt_dir)
  is_fork = tbt_dir in ("fork_left", "fork_right")
  max_dist = 240.0 if is_fork else 130.0
  if (tbt_dir not in ("left", "right", "uturn") and not is_rb and not is_fork) or tbt_dist_m <= 0.0 or tbt_dist_m > max_dist:
    return
  xs_p = [p[0] for p in path_pts]
  ys_p = [p[1] for p in path_pts]
  x_turn = _clamp(tbt_dist_m * (0.16 if is_fork else 0.26) + 9.5, 12.5, 28.0 if is_fork else 24.0)
  yc = _sample_poly_y(xs_p, ys_p, x_turn)

  # Subtle horizontal crossroad kerb lines OR 3D roundabout ring framing the upcoming maneuver
  kerb_col = _lerp_rgb(bg_rgb, (94, 108, 128), _clamp(1.0 - (x_turn - 14.0) / 42.0, 0.30, 0.88))
  if is_rb:
    r_outer, r_inner = 5.6, 2.4
    xc_rb = x_turn + 4.8
    yc_rb = _sample_poly_y(xs_p, ys_p, xc_rb)
    for rad_r, w_r in ((r_outer, 2), (r_inner, 2)):
      ring_scr = []
      for k in range(25):
        ang = (k / 24.0) * 2.0 * math.pi
        p = _project_3d(xc_rb + math.cos(ang) * rad_r, yc_rb + math.sin(ang) * rad_r)
        if p is not None:
          ring_scr.append((p[0], p[1]))
      if len(ring_scr) >= 6:
        d.line(ring_scr, fill=kerb_col, width=w_r)
  elif not is_fork:
    # Soft outer-fading crossroad kerb lines (blends smoothly into side fog instead of harsh ruler edges!)
    k_base = (94, 108, 128)
    k_vis_x = _clamp(1.0 - (x_turn - 14.0) / 42.0, 0.30, 0.85)
    n_kseg = 12
    for dx_k in (-3.6, 5.2):
      xk = x_turn + dx_k
      for s_i in range(n_kseg):
        ya = -14.0 + 28.0 * (s_i / n_kseg)
        yb = -14.0 + 28.0 * ((s_i + 1) / n_kseg)
        ym_norm = abs(0.5 * (ya + yb)) / 14.0
        edge_fade = max(0.0, 1.0 - max(0.0, (ym_norm - 0.42) / 0.58) ** 1.6)
        if edge_fade <= 0.05:
          continue
        pa = _project_3d(xk, yc + ya)
        pb = _project_3d(xk, yc + yb)
        if pa and pb:
          d.line([(pa[0], pa[1]), (pb[0], pb[1])], fill=_lerp_rgb(bg_rgb, k_base, k_vis_x * edge_fade), width=2)

  # Sweeping 3D turn arc polyline from ego approach into turning/roundabout/exit direction
  arc_pts: list[tuple[float, float]] = []
  steps = 18
  if tbt_dir in ("left", "right"):
    sgn = -1.0 if tbt_dir == "left" else 1.0
    x_in = max(4.5, x_turn - 4.8)
    for i in range(steps + 1):
      t = i / steps
      omt = 1.0 - t
      ax = omt * omt * x_in + 2.0 * omt * t * (x_turn + 1.4) + t * t * (x_turn + 1.4)
      ay = omt * omt * yc + 2.0 * omt * t * yc + t * t * (yc + sgn * 10.5)
      arc_pts.append((ax, ay))
  elif is_fork:
    sgn = 1.0 if tbt_dir == "fork_right" else -1.0
    x_in = max(5.5, x_turn - 4.5)
    for i in range(steps + 1):
      t = i / steps
      ax = x_in + t * 24.0
      ay = _sample_poly_y(xs_p, ys_p, ax) + sgn * (t ** 1.65) * 8.2
      arc_pts.append((ax, ay))
  elif is_rb:
    clk = _parse_roundabout_clock(tbt_dir, tbt_label)
    xc_rb = x_turn + 4.8
    yc_rb = _sample_poly_y(xs_p, ys_p, xc_rb)
    r_mid = 4.0
    # Counter-clockwise around Korean roundabout from 6 o'clock (pi) toward clock exit!
    clk_to_sweep = {3: 0.5, 2: 0.68, 1: 0.84, 12: 1.0, 11: 1.18, 10: 1.34, 9: 1.5, 8: 1.68, 7: 1.82, 6: 1.95}
    sweep = math.pi * clk_to_sweep.get(clk, 1.5)
    for i in range(steps + 1):
      t = i / steps
      ang = math.pi - t * sweep
      ax = xc_rb + math.cos(ang) * r_mid
      ay = yc_rb + math.sin(ang) * r_mid
      arc_pts.append((ax, ay))
    # Radially outward exit leg from the roundabout ring toward the clock direction!
    ex_ang = math.pi - sweep
    rx_e, ry_e = math.cos(ex_ang), math.sin(ex_ang)
    arc_pts.append((arc_pts[-1][0] + rx_e * 3.6, arc_pts[-1][1] + ry_e * 3.6))
  else:
    r_u = 3.2
    x_in = max(6.5, x_turn - 2.6)
    for i in range(steps + 1):
      a = (i / steps) * math.pi
      ax = x_in + math.sin(a) * r_u * 1.4
      ay = yc - (1.0 - math.cos(a)) * r_u
      arc_pts.append((ax, ay))

  # Draw bold, unmistakable 3D ribbon segments along the turn arc
  half_w = 0.96
  for i in range(len(arc_pts) - 1):
    x0, y0 = arc_pts[i]
    x1, y1 = arc_pts[i + 1]
    dx, dy = x1 - x0, y1 - y0
    ln = math.hypot(dx, dy)
    if ln < 1e-4:
      continue
    nx, ny = -dy / ln, dx / ln
    tm = (i + 0.5) / max(1, len(arc_pts) - 1)
    col = _lerp_rgb(near_rgb, (56, 189, 248), tm * 0.65)
    fog = _clamp((0.5 * (x0 + x1) - 24.0) / (_MAX_ROAD_X - 24.0), 0.0, 1.0)
    col = _lerp_rgb(bg_rgb, col, (1.0 - fog) ** 1.15 * (1.0 - 0.15 * tm))
    p0l = _project_3d(x0 + nx * half_w, y0 + ny * half_w)
    p0r = _project_3d(x0 - nx * half_w, y0 - ny * half_w)
    p1r = _project_3d(x1 - nx * half_w, y1 - ny * half_w)
    p1l = _project_3d(x1 + nx * half_w, y1 + ny * half_w)
    if p0l and p0r and p1r and p1l:
      d.polygon([(p0l[0], p0l[1]), (p0r[0], p0r[1]), (p1r[0], p1r[1]), (p1l[0], p1l[1])], fill=col)

  # Crisp 3D arrowhead at the tip of the turn arc
  if len(arc_pts) >= 2:
    x0, y0 = arc_pts[-2]
    x1, y1 = arc_pts[-1]
    dx, dy = x1 - x0, y1 - y0
    ln = max(1e-4, math.hypot(dx, dy))
    ux, uy = dx / ln, dy / ln
    nx, ny = -uy, ux
    tip = _project_3d(x1 + ux * 2.1, y1 + uy * 2.1)
    wl = _project_3d(x1 - ux * 0.5 + nx * 1.95, y1 - uy * 0.5 + ny * 1.95)
    wr = _project_3d(x1 - ux * 0.5 - nx * 1.95, y1 - uy * 0.5 - ny * 1.95)
    if tip and wl and wr:
      arr_col = _lerp_rgb(near_rgb, (186, 234, 255), 0.65)
      d.polygon([(tip[0], tip[1]), (wl[0], wl[1]), (wr[0], wr[1])], fill=arr_col)


def _draw_3d_path_ribbon(
  d: ImageDraw.ImageDraw,
  path_pts: list[tuple[float, float]],
  *,
  x_start: float,
  x_end: float,
  bg_rgb: tuple[int, int, int],
  near_rgb: tuple[int, int, int],
  far_rgb: tuple[int, int, int],
  phase_m: float = 0.0,
  show_chevrons: bool = True,
) -> None:
  """Render the vivid Tesla/FFSD blue path ribbon with subtle forward chevron pulses."""
  xs_p = [p[0] for p in path_pts]
  ys_p = [p[1] for p in path_pts]
  if x_end <= x_start + 1.0:
    return
  steps = 22
  half_w = 0.66
  span = max(1.0, x_end - x_start)
  for i in range(steps):
    t0 = i / steps
    t1 = (i + 1) / steps
    # Quadratic x spacing: denser near ego, longer strides far away
    x0 = x_start + span * (t0 ** 1.35)
    x1 = x_start + span * (t1 ** 1.35)
    y0 = _sample_poly_y(xs_p, ys_p, x0)
    y1 = _sample_poly_y(xs_p, ys_p, x1)
    tm = 0.5 * (t0 + t1)
    base = _lerp_rgb(near_rgb, far_rgb, tm)
    fog = _clamp((0.5 * (x0 + x1) - 24.0) / (_MAX_ROAD_X - 24.0), 0.0, 1.0)
    fade_end = _clamp((tm - 0.78) / 0.22, 0.0, 1.0)
    vis = ((1.0 - fog) ** 1.35) * (1.0 - 0.75 * fade_end)
    if vis <= 0.03:
      continue
    col = _lerp_rgb(bg_rgb, base, vis)
    # Taper ribbon slightly near far tip for sleek arrow-like termination
    hw0 = half_w * (1.0 - 0.12 * t0)
    hw1 = half_w * (1.0 - 0.12 * t1)
    p0l = _project_3d(x0, y0 - hw0)
    p0r = _project_3d(x0, y0 + hw0)
    p1r = _project_3d(x1, y1 + hw1)
    p1l = _project_3d(x1, y1 - hw1)
    if p0l and p0r and p1r and p1l:
      d.polygon([(p0l[0], p0l[1]), (p0r[0], p0r[1]), (p1r[0], p1r[1]), (p1l[0], p1l[1])], fill=col)

  # Subtle bright forward chevrons gliding along the path ribbon
  if show_chevrons and span >= 8.0:
    spacing = 8.5
    offset = (phase_m * 0.65) % spacing
    cx = x_start + 3.5 + offset
    chev_col_base = _lerp_rgb(near_rgb, (210, 236, 255), 0.55)
    while cx < min(x_end - 2.5, 42.0):
      yc = _sample_poly_y(xs_p, ys_p, cx)
      yf = _sample_poly_y(xs_p, ys_p, cx + 1.35)
      fog = _clamp((cx - 18.0) / 30.0, 0.0, 1.0)
      c_col = _lerp_rgb(near_rgb, chev_col_base, (1.0 - fog) * 0.75)
      pl = _project_3d(cx, yc - 0.36)
      pt = _project_3d(cx + 1.35, yf)
      pr = _project_3d(cx, yc + 0.36)
      if pl and pt and pr:
        w_px = max(1, int(round(3.0 * (1.0 - fog * 0.6))))
        d.line([(pl[0], pl[1]), (pt[0], pt[1]), (pr[0], pr[1])], fill=c_col, width=w_px)
      cx += spacing


def _make_dest_pin_icon(theme: str, size: int = 24) -> Image.Image:
  """Crisp destination pin icon for secondary TBT ('다음 ⌖ 370 m')."""
  s2 = size * 2
  im = Image.new("RGBA", (s2, s2), (0, 0, 0, 0))
  d = ImageDraw.Draw(im)
  fg = (226, 232, 240, 245) if theme != "light" else (30, 41, 59, 245)
  cx = s2 // 2
  d.ellipse((cx - 13, 6, cx + 13, 32), fill=fg)
  d.polygon([(cx - 11, 24), (cx + 11, 24), (cx, 44)], fill=fg)
  d.ellipse((cx - 5, 14, cx + 5, 24), fill=(12, 16, 22, 255) if theme != "light" else (255, 255, 255, 255))
  return im.resize((size, size), Image.Resampling.LANCZOS)


def _draw_3d_traffic_light(
  im: Image.Image,
  d: ImageDraw.ImageDraw,
  renderer: Any,
  st: Any,
  dist_m: float,
  path_pts: list[tuple[float, float]],
  *,
  dock_top_right: bool = False,
  theme: str = "dark",
) -> None:
  """Render glowing 3D ground stop line + 2x-SSAA Korean 4-lamp LED traffic signal module."""
  xs_p = [p[0] for p in path_pts]
  ys_p = [p[1] for p in path_pts]
  x_sig = _clamp(dist_m, 7.0, 62.0)
  yc = _sample_poly_y(xs_p, ys_p, x_sig)

  is_red = bool(getattr(st, "ts_red", False) or getattr(st, "cits_stop_active", False))
  is_green = bool(getattr(st, "ts_green", False))
  is_left = bool(getattr(st, "ts_left", False))
  cits_st = str(getattr(st, "cits_stop_state", "") or "").lower()
  is_yellow = bool(getattr(st, "ts_yellow", False) or (cits_st == "pre_red" and not is_red))

  # 1) Glowing 3D ground stop line across ego lane
  is_dark = (theme != "light")
  bg_rgb = (0, 0, 0) if is_dark else (238, 242, 247)
  if is_red and not is_green:
    stop_core, stop_glow = (255, 76, 82), (255, 64, 68)
  elif is_yellow and not is_green:
    stop_core, stop_glow = (251, 191, 36), (245, 158, 11)
  else:
    stop_core, stop_glow = (52, 211, 153), (16, 185, 129)
  # Soft wider glow apron + crisp inner stop bar
  for half_dx, col_s in ((0.62, _lerp_rgb(bg_rgb, stop_glow, 0.42)), (0.28, stop_core)):
    p0l = _project_3d(x_sig - half_dx, yc - 1.78)
    p0r = _project_3d(x_sig - half_dx, yc + 1.78)
    p1r = _project_3d(x_sig + half_dx, yc + 1.78)
    p1l = _project_3d(x_sig + half_dx, yc - 1.78)
    if p0l and p0r and p1r and p1l:
      d.polygon([(p0l[0], p0l[1]), (p0r[0], p0r[1]), (p1r[0], p1r[1]), (p1l[0], p1l[1])], fill=col_s)

  # 2) Cached 2x-SSAA Korean 4-lamp LED housing + integrated countdown
  rem_s = int(
    getattr(st, "ts_red_s", 0) if (is_red and not is_green)
    else (getattr(st, "ts_left_s", 0) if is_left else getattr(st, "ts_green_s", 0))
  )
  cache = _get_cache(renderer)
  sig_key = ("tl_4lamp_v2", is_red and not is_green, is_yellow, is_left, is_green, rem_s, theme)
  spr = cache.get(
    sig_key,
    lambda: _make_traffic_light_widget(
      renderer,
      is_red=is_red,
      is_yellow=is_yellow,
      is_left=is_left,
      is_green=is_green,
      rem_s=rem_s,
      theme=theme,
    ),
  )

  if dock_top_right:
    # Align cleanly inside the 224px gap between top TBT/Toast (x1=1180) and right zone (x0=1404)
    cx_t = 1286
    cy_t = 52
    im.paste(spr, (cx_t - spr.width // 2, cy_t - spr.height // 2), spr)
  else:
    pt_top = _project_3d(x_sig, yc, 4.35)
    if pt_top is None:
      return
    sx, sy, depth = pt_top
    sy = max(46.0, min(118.0, sy))
    scale = _clamp(28.0 / depth, 0.72, 1.0)
    if scale < 0.96:
      sw = max(40, int(round(spr.width * scale)))
      sh = max(18, int(round(spr.height * scale)))
      spr_draw = spr.resize((sw, sh), Image.Resampling.LANCZOS)
    else:
      spr_draw = spr
    # Slim sleek anodized mounting stem above housing
    d.line((int(sx), max(8, int(sy - spr_draw.height // 2) - 10), int(sx), int(sy - spr_draw.height // 2) + 12), fill=(64, 74, 90), width=2)
    im.paste(spr_draw, (int(sx - spr_draw.width // 2), int(sy - spr_draw.height // 2)), spr_draw)


def _build_real_navi_road_arrows(
  st: Any,
  ego_cur: int,
  ego_tot: int,
  *,
  lane_w: float = 3.45,
) -> list[dict[str, Any]]:
  """Convert live CarrotNavi v2 TMAP `turn_info` / `direction_lanes` into real 3D pavement arrows."""
  turn_info = getattr(st, "tmap_turn_info", None) or []
  dir_lanes = getattr(st, "tmap_direction_lanes", None) or {}
  lane_cnt = max(len(turn_info), int(getattr(st, "tmap_lane_count", 0) or 0), ego_tot)
  if lane_cnt <= 0 or (not turn_info and not dir_lanes):
    return []
  cur = ego_cur if (1 <= ego_cur <= lane_cnt) else max(1, (lane_cnt + 1) // 2)

  # Resolve per-lane direction string from TMAP bitmasks (0x01=U, 0x02=L, 0x04=FL, 0x08=S, 0x10=FR, 0x20=R)
  lane_dirs: dict[int, str] = {}
  if turn_info:
    for idx, bits in enumerate(turn_info[:lane_cnt]):
      b = int(bits)
      has_l = bool(b & (0x01 | 0x02 | 0x04))
      has_s = bool(b & 0x08)
      has_r = bool(b & (0x10 | 0x20))
      if has_s and has_l and not has_r:
        lane_dirs[idx + 1] = "straight_left"
      elif has_s and has_r and not has_l:
        lane_dirs[idx + 1] = "straight_right"
      elif has_l and not has_s and not has_r:
        lane_dirs[idx + 1] = "left"
      elif has_r and not has_s and not has_l:
        lane_dirs[idx + 1] = "right"
      elif has_s:
        lane_dirs[idx + 1] = "straight"
  else:
    per_lane_flags: dict[int, set[str]] = {}
    for dkey, llist in dir_lanes.items():
      dk = "left" if dkey in ("uturn", "left", "fork_left") else ("right" if dkey in ("right", "fork_right") else "straight")
      for ln_1b in llist:
        per_lane_flags.setdefault(int(ln_1b), set()).add(dk)
    for ln_1b, fl in per_lane_flags.items():
      if "straight" in fl and "left" in fl and "right" not in fl:
        lane_dirs[ln_1b] = "straight_left"
      elif "straight" in fl and "right" in fl and "left" not in fl:
        lane_dirs[ln_1b] = "straight_right"
      elif "left" in fl and "straight" not in fl:
        lane_dirs[ln_1b] = "left"
      elif "right" in fl and "straight" not in fl:
        lane_dirs[ln_1b] = "right"
      else:
        lane_dirs[ln_1b] = "straight"

  out: list[dict[str, Any]] = []
  for ln_1b, adir in sorted(lane_dirs.items()):
    rel = ln_1b - cur
    if abs(rel) > 2:
      continue
    y_m = rel * lane_w
    out.append({"x": 11.5, "y": y_m, "dir": adir})
    out.append({"x": 31.0, "y": y_m, "dir": adir})
  return out


def _clip_polyline_fwd(
  pts: list[tuple[float, float]], f_min: float = -132.0
) -> list[list[tuple[float, float]]]:
  """Clip a polyline cleanly against the camera near plane (fwd >= f_min) so roads never pop."""
  if len(pts) < 2:
    return []
  chains: list[list[tuple[float, float]]] = []
  cur: list[tuple[float, float]] = []
  for i in range(len(pts) - 1):
    f0, r0 = pts[i]
    f1, r1 = pts[i + 1]
    in0 = (f0 >= f_min)
    in1 = (f1 >= f_min)
    if in0 and in1:
      if not cur:
        cur.append((f0, r0))
      cur.append((f1, r1))
    elif in0 and not in1:
      u = (f_min - f0) / (f1 - f0) if abs(f1 - f0) > 1e-6 else 0.0
      pi = (f_min, r0 + u * (r1 - r0))
      if not cur:
        cur.append((f0, r0))
      cur.append(pi)
      if len(cur) >= 2:
        chains.append(cur)
      cur = []
    elif not in0 and in1:
      u = (f_min - f0) / (f1 - f0) if abs(f1 - f0) > 1e-6 else 0.0
      pi = (f_min, r0 + u * (r1 - r0))
      cur = [pi, (f1, r1)]
  if len(cur) >= 2:
    chains.append(cur)
  return chains


def _clip_polygon_fwd(pts: list[tuple[float, float]], f_min: float = -132.0) -> list[tuple[float, float]]:
  """Sutherland-Hodgman 1-plane clip (fwd >= f_min) so water/parks crossing behind ego stay intact."""
  if len(pts) < 3:
    return []
  out: list[tuple[float, float]] = []
  n = len(pts)
  for i in range(n):
    f0, r0 = pts[i]
    f1, r1 = pts[(i + 1) % n]
    in0 = (f0 >= f_min)
    in1 = (f1 >= f_min)
    if in0 and in1:
      out.append((f1, r1))
    elif in0 and not in1:
      u = (f_min - f0) / (f1 - f0) if abs(f1 - f0) > 1e-6 else 0.0
      out.append((f_min, r0 + u * (r1 - r0)))
    elif not in0 and in1:
      u = (f_min - f0) / (f1 - f0) if abs(f1 - f0) > 1e-6 else 0.0
      out.append((f_min, r0 + u * (r1 - r0)))
      out.append((f1, r1))
  return out


def _draw_minimap_25d(
  im: Image.Image,
  renderer: Any,
  st: Any,
  theme: str,
  bg_rgb: tuple[int, int, int],
  *,
  compact_bottom: bool = False,
) -> None:
  """Render right-panel 2.5D vector minimap at 2x SSAA (0% GPU) with seamless junctions,
  parks, water/rivers, 2.5D extruded buildings, stacked bridges, glowing route & Korean labels."""
  mx0, my0, mw, mh = 1404, 62 if compact_bottom else 68, 504, 330 if compact_bottom else 384
  ss = 2
  sw, sh = mw * ss, mh * ss
  is_dark = (theme != "light")

  # Subtle cool map-base tint in light mode so pure-white roads pop (vignette still fades to bg_rgb!)
  canvas_bg = bg_rgb if is_dark else (230, 236, 243)
  mm_hi = Image.new("RGB", (sw, sh), canvas_bg)
  md = ImageDraw.Draw(mm_hi)

  ego_sx = sw * 0.50
  ego_sy = sh * (0.76 if compact_bottom else 0.78)
  v_now = max(0.0, _f(getattr(st, "v_kph", 0.0)))
  zoom_mul = 1.24 if v_now <= 40.0 else (0.86 if v_now >= 80.0 else (1.24 - 0.38 * ((v_now - 40.0) / 40.0)))
  # Dynamic Junction Zoom: gently zoom in up to +28% when approaching a turn/roundabout/IC fork within 160m!
  tbt_a_mm = bool(getattr(st, "tbt_active", False))
  tbt_d_mm = str(getattr(st, "tbt_dir", "none") or "none")
  tbt_m_mm = _f(getattr(st, "tbt_dist_m", 0.0))
  if tbt_a_mm and 0.0 < tbt_m_mm <= 160.0 and (tbt_d_mm in ("left", "right", "uturn", "fork_left", "fork_right") or _is_roundabout_dir(tbt_d_mm)):
    zoom_mul *= (1.0 + 0.28 * _clamp((160.0 - tbt_m_mm) / 130.0, 0.0, 1.0))

  def _proj_3(fwd_m: float, right_m: float, z_m: float = 0.0) -> tuple[float, float, float] | None:
    z_eff = 175.0 + fwd_m
    if z_eff <= 28.0:
      return None
    sc_base = (275.0 * zoom_mul) / z_eff
    px = ego_sx + right_m * 1.55 * sc_base * ss
    py = ego_sy - fwd_m * 1.38 * sc_base * ss - z_m * 1.45 * sc_base * ss
    depth_sc = _clamp(215.0 / z_eff, 0.36, 1.24)
    return px, py, depth_sc

  # Curated Apple Maps / Tesla FSD palette (Dark pure-black fusion & Light crisp daytime map)
  if is_dark:
    park_fill, park_rim = (10, 30, 23), (16, 46, 35)
    water_fill, water_rim = (10, 32, 58), (24, 62, 102)
    bldg_lit, bldg_shd = (28, 36, 48), (16, 21, 30)
    bldg_roof_base, bldg_edge = (38, 48, 64), (66, 82, 106)
    cas_hw, fill_hw = (124, 140, 166), (36, 45, 60)
    cas_art, fill_art = (100, 114, 136), (26, 33, 45)
    cas_sec, fill_sec = (74, 86, 104), (19, 24, 34)
    cas_res, fill_res = (50, 58, 72), (14, 18, 25)
    alley_col = (44, 52, 66)
    tun_cas, tun_fill = (52, 60, 74), (12, 16, 22)
    br_cas, br_fill = (152, 172, 200), (44, 54, 72)
    br_shd_rgb, br_shd_a = (0, 0, 0), 175
    hw_div_col = (78, 94, 118)
    rt_glow_rgb, rt_glow_a = (36, 138, 255), 78
    rt_cas, rt_fill, rt_core = (28, 104, 230), (74, 172, 255), (218, 240, 255)
    rt_chev = (242, 250, 255)
  else:
    park_fill, park_rim = (196, 228, 204), (162, 206, 174)
    water_fill, water_rim = (162, 208, 248), (126, 182, 234)
    bldg_lit, bldg_shd = (210, 220, 234), (182, 194, 212)
    bldg_roof_base, bldg_edge = (246, 249, 253), (154, 168, 190)
    cas_hw, fill_hw = (204, 152, 78), (254, 236, 190)
    cas_art, fill_art = (118, 134, 158), (255, 255, 255)
    cas_sec, fill_sec = (138, 152, 174), (252, 254, 255)
    cas_res, fill_res = (158, 170, 190), (247, 250, 254)
    alley_col = (166, 178, 196)
    tun_cas, tun_fill = (164, 176, 194), (222, 228, 238)
    br_cas, br_fill = (98, 116, 142), (255, 255, 255)
    br_shd_rgb, br_shd_a = (72, 90, 118), 108
    hw_div_col = (218, 172, 102)
    rt_glow_rgb, rt_glow_a = (29, 110, 242), 56
    rt_cas, rt_fill, rt_core = (18, 84, 206), (38, 126, 252), (188, 222, 255)
    rt_chev = (255, 255, 255)

  def _stroke_persp_chain(
    draw_tgt: ImageDraw.ImageDraw,
    pts_w: list[tuple[float, float]],
    half_w_base: float,
    fill: Any,
    *,
    z_m: float = 0.0,
    shift_x: float = 0.0,
    shift_y: float = 0.0,
  ) -> None:
    """Draw a perspective-tapered trapezoid polyline with round joints (zero miter glitches!)."""
    for chain in _clip_polyline_fwd(pts_w, -132.0):
      proj: list[tuple[float, float, float]] = []
      for fm, rm in chain:
        p = _proj_3(fm, rm, z_m)
        if p is not None:
          proj.append((p[0] + shift_x, p[1] + shift_y, p[2]))
      n_p = len(proj)
      if n_p < 2:
        continue
      last_drawn_end: tuple[float, float, float] | None = None
      for i in range(n_p - 1):
        x0, y0, s0 = proj[i]
        x1, y1, s1 = proj[i + 1]
        if (
          max(x0, x1) < -64.0
          or min(x0, x1) > sw + 64.0
          or max(y0, y1) < -64.0
          or min(y0, y1) > sh + 64.0
        ):
          continue
        dx = x1 - x0
        dy = y1 - y0
        seg_l = math.hypot(dx, dy)
        if seg_l < 0.35:
          continue
        nx = -dy / seg_l
        ny = dx / seg_l
        hw0 = max(1.0, half_w_base * s0)
        hw1 = max(1.0, half_w_base * s1)
        draw_tgt.polygon(
          [
            (x0 + nx * hw0, y0 + ny * hw0),
            (x0 - nx * hw0, y0 - ny * hw0),
            (x1 - nx * hw1, y1 - ny * hw1),
            (x1 + nx * hw1, y1 + ny * hw1),
          ],
          fill=fill,
        )
        if hw0 >= 1.8:
          draw_tgt.ellipse((x0 - hw0, y0 - hw0, x0 + hw0, y0 + hw0), fill=fill)
        last_drawn_end = (x1, y1, hw1)
      if last_drawn_end is not None and last_drawn_end[2] >= 1.8:
        xe, ye, hwe = last_drawn_end
        draw_tgt.ellipse((xe - hwe, ye - hwe, xe + hwe, ye + hwe), fill=fill)

  def _road_half_w(rcls: int, lanes: int) -> float:
    base = {1: 14.2, 2: 12.2, 3: 10.6, 4: 8.8, 5: 7.0, 6: 4.8, 7: 2.6}.get(rcls, 6.4)
    if lanes > 0 and rcls <= 4:
      base += _clamp((lanes - 2) * 1.1, -1.4, 5.2)
    return base

  def _road_colors(rcls: int, is_bridge: bool, is_tunnel: bool) -> tuple[tuple[int, int, int], tuple[int, int, int] | None, float]:
    if is_bridge:
      if (not is_dark) and rcls == 1:
        return (196, 148, 80), fill_hw, 3.2
      return br_cas, br_fill, 3.2 if rcls <= 3 else 2.5
    if is_tunnel:
      return tun_cas, tun_fill, 2.4
    if rcls == 1:
      return cas_hw, fill_hw, 3.2
    if rcls in (2, 3):
      return cas_art, fill_art, 3.0
    if rcls in (4, 5):
      return cas_sec, fill_sec, 2.4
    if rcls == 6:
      return cas_res, fill_res, 1.8
    return alley_col, None, 0.0

  def _draw_road_batch_2pass(road_items: list[dict[str, Any]], *, z_m: float = 0.0, with_shadow: bool = False) -> None:
    if not road_items:
      return
    # Sort minor -> major so expressways cleanly dominate intersections
    ordered = sorted(road_items, key=lambda item: int(item.get("cls", 4)), reverse=True)
    # Optional uniform drop shadow on elevated bridges (single L-mask = zero joint double-blending!)
    if with_shadow:
      shd_mask = Image.new("L", (sw, sh), 0)
      sd_m = ImageDraw.Draw(shd_mask)
      for r in ordered:
        rpts = r.get("pts") or []
        if len(rpts) < 2:
          continue
        hw = _road_half_w(int(r.get("cls", 4)), int(r.get("lanes", 0) or 0))
        _stroke_persp_chain(sd_m, rpts, hw + 2.4, br_shd_a, z_m=0.0, shift_x=5.0, shift_y=7.0)
      mm_hi.paste(br_shd_rgb, (0, 0), shd_mask)

    # Pass A: ALL outer casings + round vertex joints
    for r in ordered:
      rpts = r.get("pts") or []
      if len(rpts) < 2:
        continue
      rcls = int(r.get("cls", 4))
      lanes = int(r.get("lanes", 0) or 0)
      is_br = bool(r.get("bridge", False)) or int(r.get("layer", 0) or 0) > 0
      is_tun = bool(r.get("tunnel", False)) or int(r.get("layer", 0) or 0) < 0
      hw = _road_half_w(rcls, lanes)
      c_cas, _c_fill, _bd = _road_colors(rcls, is_br, is_tun)
      _stroke_persp_chain(md, rpts, hw, c_cas, z_m=z_m)

    # Pass B: ALL inner asphalt fills + round joints -> 100% seamless merged junctions!
    for r in ordered:
      rpts = r.get("pts") or []
      if len(rpts) < 2:
        continue
      rcls = int(r.get("cls", 4))
      lanes = int(r.get("lanes", 0) or 0)
      is_br = bool(r.get("bridge", False)) or int(r.get("layer", 0) or 0) > 0
      is_tun = bool(r.get("tunnel", False)) or int(r.get("layer", 0) or 0) < 0
      hw = _road_half_w(rcls, lanes)
      _c_cas, c_fill, bd = _road_colors(rcls, is_br, is_tun)
      if c_fill is not None and hw - bd >= 1.4:
        _stroke_persp_chain(md, rpts, hw - bd, c_fill, z_m=z_m)
        # Subtle center divider line on major expressways / multi-lane arterials
        if rcls == 1 and not is_tun and hw >= 13.0:
          _stroke_persp_chain(md, rpts, 1.15, hw_div_col, z_m=z_m)

  def _draw_route_ribbon(route_pts: list[tuple[float, float]], half_w: float = 5.4) -> None:
    if len(route_pts) < 2:
      return
    # 1) Uniform translucent soft glow via L-mask (zero dark spots at joints!)
    gl_mask = Image.new("L", (sw, sh), 0)
    gd_m = ImageDraw.Draw(gl_mask)
    _stroke_persp_chain(gd_m, route_pts, half_w + 5.8, rt_glow_a, z_m=0.4)
    mm_hi.paste(rt_glow_rgb, (0, 0), gl_mask)
    # 2) Crisp cobalt casing + vivid fill + bright sky center core
    _stroke_persp_chain(md, route_pts, half_w + 1.5, rt_cas, z_m=0.4)
    _stroke_persp_chain(md, route_pts, half_w, rt_fill, z_m=0.4)
    _stroke_persp_chain(md, route_pts, max(1.4, half_w * 0.28), rt_core, z_m=0.4)
    # 3) Directional forward white chevrons spaced smoothly ahead of ego
    accum = 0.0
    next_chev = 26.0
    chev_drawn = 0
    for chain in _clip_polyline_fwd(route_pts, 4.0):
      for i in range(len(chain) - 1):
        f0, r0 = chain[i]
        f1, r1 = chain[i + 1]
        if f1 < 6.0 or f0 > 240.0:
          continue
        seg_m = math.hypot(f1 - f0, r1 - r0)
        if seg_m < 0.5:
          continue
        while accum + seg_m >= next_chev and chev_drawn < 5:
          u = _clamp((next_chev - accum) / seg_m, 0.0, 1.0)
          fc = f0 + u * (f1 - f0)
          rc = r0 + u * (r1 - r0)
          df = (f1 - f0) / seg_m
          dr = (r1 - r0) / seg_m
          p0 = _proj_3(fc, rc, 0.4)
          p1 = _proj_3(fc + df * 4.0, rc + dr * 4.0, 0.4)
          if p0 is not None and p1 is not None:
            sx, sy, sc = p0
            tx, ty = p1[0] - sx, p1[1] - sy
            tl = math.hypot(tx, ty)
            if tl > 1.0 and 24.0 <= sx <= sw - 24.0 and 24.0 <= sy <= sh - 24.0:
              tx /= tl
              ty /= tl
              nx, ny = -ty, tx
              sz_c = max(3.5, 5.2 * sc)
              tip = (sx + tx * sz_c * 0.85, sy + ty * sz_c * 0.85)
              wl = (sx - tx * sz_c * 0.65 + nx * sz_c * 0.95, sy - ty * sz_c * 0.65 + ny * sz_c * 0.95)
              wr = (sx - tx * sz_c * 0.65 - nx * sz_c * 0.95, sy - ty * sz_c * 0.65 - ny * sz_c * 0.95)
              md.line([wl, tip, wr], fill=rt_chev, width=max(2, int(round(2.4 * sc))), joint="curve")
              chev_drawn += 1
          next_chev += 42.0
        accum += seg_m

  # ======================================================================
  # LAYER 1: PARKS & GREEN SPACES
  # ======================================================================
  for pk in (getattr(st, "osm_parks", None) or []):
    clipped = _clip_polygon_fwd(pk.get("pts") or [], -132.0)
    if len(clipped) < 3:
      continue
    scr_p = []
    for fm, rm in clipped:
      p = _proj_3(fm, rm, 0.0)
      if p is not None:
        scr_p.append((p[0], p[1]))
    if len(scr_p) >= 3:
      md.polygon(scr_p, fill=park_fill, outline=park_rim)

  # ======================================================================
  # LAYER 2: WATER BODIES & RIVERS
  # ======================================================================
  for wt in (getattr(st, "osm_water", None) or []):
    wpts = wt.get("pts") or []
    wkind = int(wt.get("kind", 1))
    if wkind == 4:  # Linear river / canal
      rw_hw = _clamp(_f(wt.get("w_m", 14.0), 14.0) * 0.72, 7.0, 26.0)
      _stroke_persp_chain(md, wpts, rw_hw + 2.0, water_rim, z_m=0.0)
      _stroke_persp_chain(md, wpts, rw_hw, water_fill, z_m=0.0)
    else:
      clipped = _clip_polygon_fwd(wpts, -132.0)
      if len(clipped) < 3:
        continue
      scr_w = []
      for fm, rm in clipped:
        p = _proj_3(fm, rm, 0.0)
        if p is not None:
          scr_w.append((p[0], p[1]))
      if len(scr_w) >= 3:
        md.polygon(scr_w, fill=water_fill, outline=water_rim)

  # Extract live CarrotNavi v2 route polyline using the EXACT same snapped pose as osm_roads!
  route_coords = getattr(st, "route_coords", None) or []
  snap_pose = getattr(st, "osm_snap_pose", None)
  gps_ok = bool(getattr(st, "gps_valid", False)) and abs(_f(getattr(st, "gps_lat", 0.0))) > 1.0
  route_local: list[tuple[float, float]] = []
  if (gps_ok or snap_pose is not None) and len(route_coords) >= 2:
    if isinstance(snap_pose, (tuple, list)) and len(snap_pose) >= 3:
      lat0, lon0, hdg0 = _f(snap_pose[0]), _f(snap_pose[1]), _f(snap_pose[2])
    else:
      lat0 = _f(getattr(st, "gps_lat", 0.0))
      lon0 = _f(getattr(st, "gps_lon", 0.0))
      hdg0 = _f(getattr(st, "gps_heading_deg", 0.0))
    hdg_rad = math.radians(hdg0)
    cos_lat = math.cos(math.radians(lat0))
    sin_h, cos_h = math.sin(hdg_rad), math.cos(hdg_rad)
    all_rl: list[tuple[float, float]] = []
    for lat, lon in route_coords:
      de = (lon - lon0) * 111320.0 * cos_lat
      dn = (lat - lat0) * 110540.0
      fwd = dn * cos_h + de * sin_h
      right = -dn * sin_h + de * cos_h
      all_rl.append((fwd, right))
    for idx_r, (f_m, r_m) in enumerate(all_rl):
      in_v = (-140.0 <= f_m <= 520.0 and -380.0 <= r_m <= 380.0)
      if in_v:
        if not route_local and idx_r > 0:
          route_local.append(all_rl[idx_r - 1])
        route_local.append((f_m, r_m))
      elif route_local:
        route_local.append((f_m, r_m))
        break

  # ======================================================================
  # LAYER 3..5: ROADS (2-PASS GROUND) -> 2.5D BUILDINGS -> ELEVATED BRIDGES -> ROUTE
  # ======================================================================
  osm_roads = getattr(st, "osm_roads", None) or []
  osm_buildings = getattr(st, "osm_buildings", None) or []

  def _point_in_poly_2d(px: float, py: float, poly: list[tuple[float, float]]) -> bool:
    inside = False
    n = len(poly)
    j = n - 1
    for i in range(n):
      xi, yi = poly[i]
      xj, yj = poly[j]
      if ((yi > py) != (yj > py)) and (px < (xj - xi) * (py - yi) / ((yj - yi) or 1e-9) + xi):
        inside = not inside
      j = i
    return inside

  def _draw_buildings_25d() -> None:
    if not osm_buildings:
      return
    # Road/corridor probe points: any "building" polygon enclosing our road is an underground
    # subway station / underground shopping mall (e.g. Gangnam Station mall) and must be skipped!
    road_probes: list[tuple[float, float]] = [(0.0, 0.0), (18.0, 0.0), (42.0, 0.0), (75.0, 0.0), (115.0, 0.0)]
    if len(route_local) >= 2:
      step_rp = max(1, len(route_local) // 10)
      for rf, rr in route_local[::step_rp]:
        if -40.0 <= rf <= 210.0 and abs(rr) <= 180.0:
          road_probes.append((rf, rr))
    for b in osm_buildings:
      bpts = b.get("pts") or []
      if len(bpts) < 3:
        continue
      # Fast world bbox reject for underground mega-malls / canopies straddling the ego road
      wf_min = min(p[0] for p in bpts)
      wf_max = max(p[0] for p in bpts)
      wr_min = min(p[1] for p in bpts)
      wr_max = max(p[1] for p in bpts)
      if any(wf_min <= pf <= wf_max and wr_min <= pr <= wr_max and _point_in_poly_2d(pf, pr, bpts) for pf, pr in road_probes):
        continue
      clipped = _clip_polygon_fwd(bpts, -110.0)
      if len(clipped) < 3:
        continue
      h_m = _clamp(_f(b.get("h_m", 10.0), 10.0), 4.0, 46.0)
      z_top = h_m * 0.34
      base_scr: list[tuple[float, float]] = []
      roof_scr: list[tuple[float, float]] = []
      min_x, max_x, min_y, max_y = 1e9, -1e9, 1e9, -1e9
      ok = True
      for fm, rm in clipped:
        pb = _proj_3(fm, rm, 0.0)
        pr = _proj_3(fm, rm, z_top)
        if pb is None or pr is None:
          ok = False
          break
        base_scr.append((pb[0], pb[1]))
        roof_scr.append((pr[0], pr[1]))
        if pb[0] < min_x:
          min_x = pb[0]
        if pb[0] > max_x:
          max_x = pb[0]
        if pb[1] < min_y:
          min_y = pb[1]
        if pb[1] > max_y:
          max_y = pb[1]
      if not ok or len(base_scr) < 3:
        continue
      if max_x < -20.0 or min_x > sw + 20.0 or max_y < -20.0 or min_y > sh + 20.0:
        continue
      if (max_x - min_x) < 7.0 and (max_y - min_y) < 7.0:
        continue

      # Compute signed area in screen space to orient CW so outward edge normals are exact
      area2 = 0.0
      nv = len(base_scr)
      for i in range(nv):
        x0, y0 = base_scr[i]
        x1, y1 = base_scr[(i + 1) % nv]
        area2 += (x0 * y1 - x1 * y0)
      if area2 < 0.0:
        base_scr.reverse()
        roof_scr.reverse()

      # Subtle ground shadow in light mode
      if not is_dark:
        sh_pts = [(x + 4.0, y + 3.0) for x, y in base_scr]
        md.polygon(sh_pts, fill=(208, 216, 228))

      # Extruded front-facing side walls (sun upper-left lighting!)
      for i in range(nv):
        j = (i + 1) % nv
        bx0, by0 = base_scr[i]
        bx1, by1 = base_scr[j]
        dx = bx1 - bx0
        dy = by1 - by0
        elen = math.hypot(dx, dy)
        if elen < 0.8:
          continue
        # Outward normal for CW polygon in screen coords (+y down) is (dy, -dx)
        onx = dy / elen
        ony = -dx / elen
        if ony < -0.25:
          continue  # Back-facing wall hidden behind roof
        w_col = bldg_lit if onx < 0.2 else bldg_shd
        md.polygon(
          [base_scr[i], base_scr[j], roof_scr[j], roof_scr[i]],
          fill=w_col,
          outline=bldg_shd,
        )

      # Roof surface (slightly brighter on taller landmarks for subtle vertical hierarchy)
      ht_boost = int(round(_clamp((h_m - 8.0) * 0.35, 0.0, 10.0)))
      if is_dark:
        rf_col = (
          min(255, bldg_roof_base[0] + ht_boost),
          min(255, bldg_roof_base[1] + ht_boost),
          min(255, bldg_roof_base[2] + int(ht_boost * 1.2)),
        )
      else:
        rf_col = (
          min(255, bldg_roof_base[0] + (ht_boost // 2)),
          min(255, bldg_roof_base[1] + (ht_boost // 2)),
          min(255, bldg_roof_base[2] + (ht_boost // 3)),
        )
      md.polygon(roof_scr, fill=rf_col, outline=bldg_edge)

  if osm_roads:
    tunnels: list[dict[str, Any]] = []
    ground: list[dict[str, Any]] = []
    bridges_by_layer: dict[int, list[dict[str, Any]]] = {}
    for r in osm_roads:
      ly = int(r.get("layer", 0) or 0)
      is_br = bool(r.get("bridge", False)) or ly > 0
      is_tun = bool(r.get("tunnel", False)) or ly < 0
      if is_br:
        br_lvl = max(1, min(3, ly if ly > 0 else 1))
        bridges_by_layer.setdefault(br_lvl, []).append(r)
      elif is_tun:
        tunnels.append(r)
      else:
        ground.append(r)
    _draw_road_batch_2pass(tunnels, z_m=0.0, with_shadow=False)
    _draw_road_batch_2pass(ground, z_m=0.0, with_shadow=False)
    _draw_buildings_25d()
    for br_lvl in sorted(bridges_by_layer.keys()):
      _draw_road_batch_2pass(bridges_by_layer[br_lvl], z_m=2.6 * br_lvl, with_shadow=True)
    if len(route_local) >= 2:
      _draw_route_ribbon(route_local, half_w=5.2)
  elif len(route_local) >= 2:
    synth_r: list[dict[str, Any]] = []
    for idx in range(1, len(route_local) - 1):
      f0, r0 = route_local[idx - 1]
      f1, r1 = route_local[idx]
      f2, r2 = route_local[idx + 1]
      a1 = math.atan2(r1 - r0, f1 - f0)
      a2 = math.atan2(r2 - r1, f2 - f1)
      da = abs((a2 - a1 + math.pi) % (2.0 * math.pi) - math.pi)
      if da > 0.55 and 10.0 <= f1 <= 260.0:
        synth_r.append({"cls": 2, "pts": [(f1, r1), (f1 + math.cos(a1) * 130.0, r1 + math.sin(a1) * 130.0)]})
        synth_r.append({"cls": 2, "pts": [(f1 - math.cos(a2) * 105.0, r1 - math.sin(a2) * 105.0), (f1, r1)]})
    _draw_road_batch_2pass(synth_r, z_m=0.0, with_shadow=False)
    _draw_route_ribbon(route_local, half_w=5.8)
  else:
    # Synthetic fallback rendered through the exact same 2x SSAA 2-Pass seamless pipeline!
    curv = _f(getattr(st, "desired_curvature", 0.0))
    if abs(curv) < 1e-5:
      curv = _f(getattr(st, "curvature", 0.0))
    tbt_active = bool(getattr(st, "tbt_active", False))
    tbt_dir = str(getattr(st, "tbt_dir", "none") or "none")
    tbt_dist = _clamp(_f(getattr(st, "tbt_dist_m", 160.0), 160.0), 35.0, 260.0)
    turn_f = _clamp(tbt_dist * 0.68, 72.0, 165.0) if tbt_active else 140.0

    def _bend_r(f_m: float) -> float:
      return _clamp(-0.5 * curv * (f_m * f_m) * 0.24, -150.0, 150.0)

    main_line = [(float(f_m), _bend_r(f_m)) for f_m in range(-85, 360, 14)]
    s_ground: list[dict[str, Any]] = [{"cls": 1, "lanes": 4, "pts": main_line}]
    s_bridges: list[dict[str, Any]] = []
    route_pts: list[tuple[float, float]] = []

    if tbt_active and tbt_dir in ("left", "right"):
      sgn = -1.0 if tbt_dir == "left" else 1.0
      tr = _bend_r(turn_f)
      s_ground.append({"cls": 2, "pts": [(turn_f + (k * 0.04), tr + k) for k in range(-220, 230, 18)]})
      s_ground.append({"cls": 4, "pts": [(turn_f + 86.0, tr - 180.0), (turn_f + 92.0, tr + 180.0)]})
      s_ground.append({"cls": 4, "pts": [
        (turn_f - 62.0 + (k / 8.0) * 62.0, tr - sgn * ((k / 8.0) ** 1.6) * 95.0) for k in range(9)
      ]})
      route_pts = [(float(f_m), _bend_r(f_m)) for f_m in range(-75, int(turn_f) - 10, 14)]
      route_pts.extend([(turn_f - 3.0, tr + sgn * 8.0), (turn_f, tr + sgn * 24.0)])
      route_pts.extend([(turn_f + k * 0.04, tr + sgn * k) for k in range(44, 215, 20)])
    elif tbt_active and tbt_dir in ("fork_right", "fork_left"):
      sgn = 1.0 if tbt_dir == "fork_right" else -1.0
      tr = _bend_r(turn_f)
      s_bridges.append({"cls": 2, "bridge": True, "layer": 1, "pts": [(turn_f - 28.0, tr - 190.0), (turn_f + 16.0, tr), (turn_f + 24.0, tr + 210.0)]})
      s_ground.append({"cls": 3, "pts": [
        (turn_f + 32.0 + math.sin(-math.pi * 0.55 + (i / 14.0) * math.pi * 1.25) * 76.0,
         tr - sgn * (64.0 - math.cos(-math.pi * 0.55 + (i / 14.0) * math.pi * 1.25) * 64.0))
        for i in range(15)
      ]})
      s_ground.append({"cls": 3, "pts": [(turn_f - 70.0, tr + sgn * 96.0), (turn_f + 18.0, tr + sgn * 48.0), (turn_f + 22.0, tr + sgn * 185.0)]})
      route_pts = [(float(f_m), _bend_r(f_m)) for f_m in range(-75, int(turn_f) - 24, 14)]
      route_pts.extend([(turn_f - 24.0 + (k / 11.0) * 210.0, tr + sgn * ((k / 11.0) ** 1.55) * 185.0) for k in range(1, 12)])
    elif tbt_active and _is_roundabout_dir(tbt_dir):
      tr = _bend_r(turn_f)
      rad = 56.0
      s_ground.append({"cls": 2, "pts": [(turn_f + math.cos(i * math.pi / 14.0) * rad, tr + math.sin(i * math.pi / 14.0) * rad) for i in range(29)]})
      s_ground.append({"cls": 3, "pts": [(turn_f, tr - 210.0), (turn_f, tr - rad)]})
      s_ground.append({"cls": 3, "pts": [(turn_f, tr + rad), (turn_f, tr + 210.0)]})
      route_pts = [(float(f_m), _bend_r(f_m)) for f_m in range(-75, int(turn_f - rad), 14)]
      for i in range(9):
        a = math.pi - (i / 8.0) * (math.pi * 0.5)
        route_pts.append((turn_f + math.cos(a) * rad, tr - math.sin(a) * rad))
      route_pts.append((turn_f, tr - 195.0))
    else:
      f_ov = 132.0
      r_ov = _bend_r(f_ov)
      s_bridges.append({"cls": 2, "bridge": True, "layer": 1, "pts": [(f_ov - 16.0, r_ov - 220.0), (f_ov + 6.0, r_ov), (f_ov + 14.0, r_ov + 220.0)]})
      s_ground.append({"cls": 3, "pts": [
        (f_ov + 8.0 + math.sin(-math.pi * 0.5 + (k / 12.0) * math.pi * 1.15) * 68.0,
         r_ov - 56.0 + math.cos(-math.pi * 0.5 + (k / 12.0) * math.pi * 1.15) * 56.0)
        for k in range(13)
      ]})
      s_ground.append({"cls": 3, "pts": [
        (f_ov - 68.0 + (k / 9.0) * 165.0, _bend_r(f_ov - 68.0) + ((k / 9.0) ** 1.45) * 145.0)
        for k in range(10)
      ]})
      route_pts = [(float(f_m), _bend_r(f_m)) for f_m in range(-75, 340, 14)]

    _draw_road_batch_2pass(s_ground, z_m=0.0, with_shadow=False)
    _draw_road_batch_2pass(s_bridges, z_m=2.8, with_shadow=True)
    if len(route_pts) >= 2:
      _draw_route_ribbon(route_pts, half_w=5.8)

  # ======================================================================
  # DOWNSCALE 2x SSAA -> 1x (exact 2x2 BOX average: 3x faster than Lanczos, zero ringing, 0% GPU!)
  # ======================================================================
  mm = mm_hi.resize((mw, mh), Image.Resampling.BOX)

  cache = _get_cache(renderer)
  mask_ov = cache.get(("mm_mask_v2", mw, mh, bg_rgb), lambda: _make_minimap_radial_mask(mw, mh, bg_rgb))
  mm.paste(mask_ov, (0, 0), mask_ov)

  # ======================================================================
  # LAYER 6: ALWAYS-UPRIGHT CRISP KOREAN LABELS (IC/JC, Stations, Roads)
  # ======================================================================
  ego_1x = ego_sx / ss
  ego_1y = ego_sy / ss
  osm_labels = getattr(st, "osm_labels", None) or []
  if osm_labels:
    d_mm = ImageDraw.Draw(mm)
    # Pre-seed exclusion box around ego arrow so labels never overlap ego chevron
    placed_boxes: list[tuple[int, int, int, int]] = [
      (int(ego_1x - 40), int(ego_1y - 36), int(ego_1x + 40), int(ego_1y + 36))
    ]
    labels_drawn = 0
    for lbl in osm_labels:
      if labels_drawn >= 5:
        break
      lkind = int(lbl.get("kind", 4))
      lname = str(lbl.get("name", "") or "").strip()
      if not lname:
        continue
      if lkind == 1 and not any(tok in lname.upper() for tok in ("IC", "JC", "TG", "분기점", "나들목", "톨게이트")):
        lname = f"{lname}IC"
      elif lkind == 2 and not lname.endswith("역"):
        lname = f"{lname}역"
      if len(lname) > 8:
        lname = lname[:8]
      p = _proj_3(_f(lbl.get("fwd", 0.0)), _f(lbl.get("right", 0.0)), 0.0)
      if p is None:
        continue
      lx = int(round(p[0] / ss))
      ly = int(round(p[1] / ss))
      if not (54 <= lx <= mw - 54 and 24 <= ly <= mh - 46):
        continue
      f_sz = 12 if lkind in (1, 2) else 11
      fo, _ = renderer._smart_font(lname, f_sz, bold=(lkind <= 2))
      try:
        bb = d_mm.textbbox((0, 0), lname, font=fo)
        tw = max(12, bb[2] - bb[0])
        th = max(10, bb[3] - bb[1])
      except Exception:
        tw, th = len(lname) * f_sz, f_sz
      pad_x = 8 if lkind == 1 else (9 if lkind == 2 else 3)
      pad_y = 4 if lkind <= 2 else 2
      x0_b = lx - (tw // 2) - pad_x
      y0_b = ly - (th // 2) - pad_y
      x1_b = lx + (tw // 2) + pad_x
      y1_b = ly + (th // 2) + pad_y
      if x0_b < 24 or x1_b > mw - 24 or y0_b < 14 or y1_b > mh - 28:
        continue
      # Reject overlaps with previously placed higher-priority labels or ego chevron
      if any(not (x1_b + 6 < bx0 or x0_b - 6 > bx1 or y1_b + 5 < by0 or y0_b - 5 > by1) for bx0, by0, bx1, by1 in placed_boxes):
        continue
      placed_boxes.append((x0_b, y0_b, x1_b, y1_b))
      labels_drawn += 1

      if lkind == 1:
        # Highway IC / JC compact cyan shield pill
        p_fill = (10, 44, 68, 224) if is_dark else (2, 132, 199, 232)
        p_out = (56, 189, 248, 225) if is_dark else (12, 74, 110, 175)
        _draw_alpha_pill(mm, (x0_b, y0_b, x1_b, y1_b), radius=6, fill=p_fill, outline=p_out)
        d_mm.text((lx, ly), lname, fill="#E0F2FE" if is_dark else "#FFFFFF", font=fo, anchor="mm")
      elif lkind == 2:
        # Subway / Rail Station rounded chip
        p_fill = (18, 24, 36, 218) if is_dark else (255, 255, 255, 234)
        p_out = (96, 114, 138, 200) if is_dark else (148, 163, 184, 215)
        _draw_alpha_pill(mm, (x0_b, y0_b, x1_b, y1_b), radius=7, fill=p_fill, outline=p_out)
        d_mm.text((lx, ly), lname, fill="#E2E8F0" if is_dark else "#0F172A", font=fo, anchor="mm")
      else:
        # Place / Named arterial road: crisp halo-stroked upright floating text
        txt_col = "#CBD5E1" if is_dark else "#334155"
        halo_col = "#000000" if is_dark else "#EEF2F7"
        d_mm.text((lx, ly), lname, fill=txt_col, font=fo, anchor="mm", stroke_width=2, stroke_fill=halo_col)

  cursor = cache.get(("mm_cursor_v2",), lambda: _make_minimap_cursor(76))
  mm.paste(cursor, (int(ego_1x - 38), int(ego_1y - 38)), cursor)

  im.paste(mm, (mx0, my0))


def _resolve_safety_warning(st: Any, stock_backup_enabled: bool, camera_tsr_enabled: bool) -> dict[str, Any] | None:
  """Select single highest-priority contextual safety/camera warning for left-edge slot."""
  # 1) Section speed camera (includes fused section_avg target/cannotMeet + adasis fallback)
  sec_lim = int(getattr(st, "section_limit_kph", 0) or (getattr(st, "adasis_section_kph", 0) if stock_backup_enabled else 0))
  sec_dist = int(getattr(st, "section_dist_m", 0) or (getattr(st, "adasis_section_dist_m", 0) if stock_backup_enabled else 0))
  sec_active = bool(sec_lim > 0 and (
    sec_dist > 0
    or (stock_backup_enabled and getattr(st, "adasis_section_active", False))
    or _f(getattr(st, "section_target_kph", 0.0)) > 0.0
    or bool(getattr(st, "section_cannot_meet", False))
  ))
  if sec_active:
    avg_kph = int(round(_f(getattr(st, "section_avg_kph", 0.0) or (getattr(st, "adasis_section_avg_kph", 0.0) if stock_backup_enabled else 0.0))))
    sec_tgt = int(round(_f(getattr(st, "section_target_kph", 0.0))))
    cannot_meet = bool(getattr(st, "section_cannot_meet", False))
    if cannot_meet:
      sub = f"초과불가·목표 {sec_tgt}" if sec_tgt > 0 else "초과불가"
      wcol = "#EF4444"
    elif avg_kph > 0 and sec_tgt > 0:
      sub = f"평균 {avg_kph}·목표 {sec_tgt}"
      wcol = "#EF4444" if avg_kph > sec_lim else "#F59E0B"
    elif avg_kph > 0:
      sub = f"평균 {avg_kph}"
      wcol = "#EF4444" if avg_kph > sec_lim else "#F59E0B"
    else:
      sub = "구간단속"
      wcol = "#F59E0B"
    return {
      "kind": "cam",
      "limit": sec_lim,
      "dist_m": max(0, sec_dist),
      "sub": sub,
      "warn_col": wcol,
      "frac": _clamp(1.0 - sec_dist / 3000.0, 0.08, 0.96) if sec_dist > 0 else 0.5,
    }

  # 2) Point / rear speed camera (including rear-passed red hold & cam_type==22 speed bump)
  cam_type_v = int(getattr(st, "cam_type", 0) or 0)
  cam_lim = int(getattr(st, "cam_limit_kph", 0) or (getattr(st, "adasis_cam_kph", 0) if stock_backup_enabled else 0))
  cam_dist = int(getattr(st, "cam_dist_m", 0) or (getattr(st, "adasis_cam_dist_m", 0) if stock_backup_enabled else 0))
  if cam_type_v == 22 and cam_dist > 0:
    return {"kind": "bump", "dist_m": cam_dist, "sub": "과속방지턱", "warn_col": "#F59E0B", "frac": _clamp(1.0 - cam_dist / 200.0, 0.1, 0.95)}
  if cam_lim > 0 and cam_dist > 0:
    is_rear = bool(cam_type_v in (75, 76) or getattr(st, "adasis_cam_is_rear", False))
    rear_passed = bool(is_rear and getattr(st, "cam_rear_passed", False))
    sub = "후면통과" if rear_passed else ("후면단속" if is_rear else "고정단속")
    over_v = _f(getattr(st, "v_kph", 0.0)) > cam_lim + 3.0
    return {
      "kind": "cam",
      "limit": cam_lim,
      "dist_m": cam_dist,
      "sub": sub,
      "warn_col": "#EF4444" if (rear_passed or over_v) else "#F59E0B",
      "frac": _clamp(1.0 - cam_dist / 600.0, 0.08, 0.96),
    }

  # 3) Chassis 4-wheel slip / Icy / fog / weather / sensor-blocked hazards
  if bool(getattr(st, "chassis_slip_active", False)):
    return {"kind": "icy", "dist_m": 0, "sub": "노면슬립", "warn_col": "#EF4444", "frac": 0.75}
  if camera_tsr_enabled and bool(getattr(st, "tsr_icy_warn", False)):
    return {"kind": "icy", "dist_m": 0, "sub": "결빙주의", "warn_col": "#38BDF8", "frac": 0.6}
  if camera_tsr_enabled and bool(getattr(st, "tsr_sensor_blocked", False)):
    return {"kind": "tri", "dist_m": 0, "sub": "센서가림", "warn_col": "#F59E0B", "frac": 0.65}
  w_lbl = str(getattr(st, "tsr_weather_label", "") or "").strip() if camera_tsr_enabled else ""
  if w_lbl:
    w_kind = "fog" if ("안개" in w_lbl) else ("icy" if ("결빙" in w_lbl or "눈" in w_lbl) else "tri")
    return {"kind": w_kind, "dist_m": 0, "sub": w_lbl[:6], "warn_col": "#F59E0B", "frac": 0.55}

  # 4) School zone (authentic Korean yellow School Zone 30 board!)
  if camera_tsr_enabled and bool(getattr(st, "tsr_school_zone", False)):
    return {"kind": "school", "limit": 30, "dist_m": 0, "sub": "어린이보호", "warn_col": "#F59E0B", "frac": 0.65}

  # 5) Speed bump / Hi-Pass tollgate
  bump_d = int(getattr(st, "adasis_bump_dist_m", 0) or 0) if stock_backup_enabled else 0
  if bump_d > 0:
    return {"kind": "bump", "dist_m": bump_d, "sub": "방지턱", "warn_col": "#F59E0B", "frac": _clamp(1.0 - bump_d / 200.0, 0.1, 0.95)}
  if stock_backup_enabled and bool(getattr(st, "adasis_toll_active", False)):
    hp_st = resolve_hipass_lane_status(st)
    hp_state = str(hp_st.get("state", "approach"))
    if hp_state == "ego":
      return {"kind": "hipass", "dist_m": 0, "sub": "하이패스 차로", "warn_col": "#38BDF8", "frac": 0.85}
    if hp_state == "left":
      return {"kind": "hipass", "dist_m": 0, "sub": "좌측 하이패스", "warn_col": "#F59E0B", "frac": 0.75}
    if hp_state == "right":
      return {"kind": "hipass", "dist_m": 0, "sub": "우측 하이패스", "warn_col": "#F59E0B", "frac": 0.75}
    return {"kind": "hipass", "dist_m": 0, "sub": "하이패스 접근", "warn_col": "#38BDF8", "frac": 0.55}

  return None


def render_page1_ffsd(
  renderer: Any,
  st: Any,
  pal: dict[str, str],
  theme: str,
  *,
  stock_backup_enabled: bool = True,
  camera_tsr_enabled: bool = True,
  show_telemetry_dock: bool = True,
  tpms_always: bool = True,
) -> Image.Image:
  """Render the FFSD Pure-Black Borderless 3-Column HUD at native 1920x462."""
  _ = pal
  is_dark = (theme != "light")
  bg_rgb = (0, 0, 0) if is_dark else (238, 242, 247)
  fg_main = "#FFFFFF" if is_dark else "#0F172A"
  fg_sub = "#CBD5E1" if is_dark else "#334155"
  fg_muted = "#64748B" if is_dark else "#64748B"
  pill_bg = (10, 13, 18, 224) if is_dark else (255, 255, 255, 232)
  pill_border = (38, 45, 56, 230) if is_dark else (203, 213, 225, 240)

  im = Image.new("RGB", (HUD_W, HUD_H), bg_rgb)
  d = ImageDraw.Draw(im)
  cache = _get_cache(renderer)

  v_kph = max(0.0, _f(getattr(st, "v_kph", 0.0)))
  set_kph = max(0.0, _f(getattr(st, "set_kph", 0.0)))
  enabled = bool(getattr(st, "enabled", False))
  lat_active = bool(getattr(st, "lat_active", False))
  long_active = bool(getattr(st, "long_active", False))
  steer_ovr = bool(getattr(st, "steer_pressed", False) and lat_active)
  autohold = bool((getattr(st, "auto_hold", False) or (getattr(st, "standstill", False) and long_active)) and v_kph < 0.8)
  gap_bars = int(_clamp(int(getattr(st, "gap_bars", 2) or 2), 1, 4))

  # Effective ROUTE target speed (orange ROUTE badge when lower than cruise set speed)
  route_candidates = [
    _f(getattr(st, "route_curve_kph", 0.0)),
    _f(getattr(st, "adasis_curve_kph", 0.0)),
    _f(getattr(st, "curve_kph", 0.0)),
  ]
  route_pos = [v for v in route_candidates if 10.0 <= v < max(set_kph, 30.0) - 1.5]
  eff_route_kph = min(route_pos) if route_pos else 0.0

  # Blinker / BSD / Alert state
  left_blk = bool(getattr(st, "left_blinker", False) or getattr(st, "atc_blinker_req", "none") == "left")
  right_blk = bool(getattr(st, "right_blinker", False) or getattr(st, "atc_blinker_req", "none") == "right")
  blink_on = (int(time.monotonic() * 2.4) % 2) == 0

  cutin_active = bool(getattr(st, "cutin_active", False))
  cutin_side = str(getattr(st, "cutin_side", "") or "").lower()
  bsd_l_flag = bool(
    getattr(st, "left_blindspot", False)
    or getattr(st, "left_far_rear", False)
    or getattr(st, "front_left_blocking", False)
    or (cutin_active and cutin_side == "left")
  )
  bsd_r_flag = bool(
    getattr(st, "right_blindspot", False)
    or getattr(st, "right_far_rear", False)
    or getattr(st, "front_right_blocking", False)
    or (cutin_active and cutin_side == "right")
  )
  bsd_l_sev = 2 if (bsd_l_flag and left_blk) else (1 if bsd_l_flag else 0)
  bsd_r_sev = 2 if (bsd_r_flag and right_blk) else (1 if bsd_r_flag else 0)

  alert_size = int(getattr(st, "alert_size", 0) or 0)
  alert_status = int(getattr(st, "alert_status", 0) or 0)
  critical_alert = (alert_size >= 3 or alert_status >= 2)

  # Lane change / ATC / Gap-seek state
  lc_state = str(getattr(st, "lane_change_state", "off") or "off")
  lc_dir_raw = int(getattr(st, "lane_change_dir", 0) or 0)
  atc_blk_req = str(getattr(st, "atc_blinker_req", "none") or "none")
  atc_action = str(getattr(st, "atc_action", "none") or "none")
  atc_gap_seek = str(getattr(st, "atc_gap_seek_mode", "none") or "none")
  atc_blocked = str(getattr(st, "atc_blocked_reason", "") or getattr(st, "atc_manual_blocked_reason", "") or "").strip()
  atc_badge = str(getattr(st, "atc_hud_badge", "") or "").strip()
  if lc_dir_raw in (-1, 1):
    lc_dir = lc_dir_raw
  elif atc_blk_req == "left" or atc_action.endswith("_left"):
    lc_dir = -1
  elif atc_blk_req == "right" or atc_action.endswith("_right"):
    lc_dir = 1
  else:
    lc_dir = 0
  lc_changing = bool(lc_dir in (-1, 1) and lc_state in ("laneChangeStarting", "laneChangeFinishing"))
  lc_active_visual = bool(lc_dir in (-1, 1) and (lc_state != "off" or atc_gap_seek in ("yield", "advance") or bool(atc_blocked) or bool(getattr(st, "atc_active", False))))
  lc_gap_blocked = bool(
    (lc_dir < 0 and bsd_l_sev > 0)
    or (lc_dir > 0 and bsd_r_sev > 0)
    or bool(atc_blocked)
    or atc_gap_seek in ("yield", "advance")
  )

  # ------------------------------------------------------------------
  # 1. BACKGROUND LAYERS FIRST (Center 3D Road + Right 2.5D Minimap)
  #    Ambient edge glows composite seamlessly across ALL 3 zones right after!
  # ------------------------------------------------------------------
  _draw_minimap_25d(im, renderer, st, theme, bg_rgb, compact_bottom=show_telemetry_dock)

  # ------------------------------------------------------------------
  # 2. CENTER 3D FSD ROAD STAGE (x = 528 .. 1392) — Live modelV2 3D Projection!
  # ------------------------------------------------------------------
  geo = _extract_live_road_geometry(st)
  path_pts = geo["path"]
  road_phase = _f(getattr(st, "road_phase_m", 0.0))

  # Render Center 3D road stage at 2x SSAA (1728x924 -> exact 2x2 BOX average = silky anti-aliased 3D lanes, 0% GPU!)
  stage_ss = 2
  stage_hi = Image.new("RGB", (CENTER_W * stage_ss, HUD_H * stage_ss), bg_rgb)
  sd = ImageDraw.Draw(stage_hi)

  # Localize projection into 2x stage coordinates (shift x by -CENTER_X0 and scale by 2x)
  def _draw_stage_lanes() -> None:
    class _StageDrawProxy:
      __slots__ = ("_d",)
      def __init__(self, inner: ImageDraw.ImageDraw) -> None:
        self._d = inner
      def polygon(self, xy: list[tuple[float, float]], **kw: Any) -> None:
        self._d.polygon([((p[0] - CENTER_X0) * stage_ss, p[1] * stage_ss) for p in xy], **kw)
      def line(self, xy: Any, **kw: Any) -> None:
        if "width" in kw and kw["width"] is not None:
          kw = dict(kw)
          kw["width"] = max(2, int(round(kw["width"] * stage_ss)))
        if isinstance(xy, tuple) and len(xy) == 4 and isinstance(xy[0], (int, float)):
          self._d.line(
            ((xy[0] - CENTER_X0) * stage_ss, xy[1] * stage_ss, (xy[2] - CENTER_X0) * stage_ss, xy[3] * stage_ss),
            **kw,
          )
        else:
          self._d.line([((p[0] - CENTER_X0) * stage_ss, p[1] * stage_ss) for p in xy], **kw)

    proxy = _StageDrawProxy(sd)

    # 2a) Real-sensor 3D road infrastructure (3-source fused Hi-Pass lane guidance & ADASIS speed bump)
    # Note: Unverified guessed yellow-hatch zones & fixed tunnel hoops are intentionally omitted!
    in_tunnel_3d = bool(getattr(st, "adasis_tunnel_active", False))
    hp_status = resolve_hipass_lane_status(st)
    if hp_status["active"] and hp_status["carpet_offsets"]:
      # Topology guard: never draw an adjacent Hi-Pass carpet across a yellow median or off the rightmost road edge!
      valid_offs: list[int] = []
      for o_i in hp_status["carpet_offsets"]:
        if o_i == -1 and (geo["ego_lane_cur"] == 1 or bool(getattr(st, "lane_left_yellow", False))):
          continue
        if o_i == 1 and geo["ego_lane_tot"] >= 2 and geo["ego_lane_cur"] >= geo["ego_lane_tot"]:
          continue
        valid_offs.append(o_i)
      if valid_offs:
        _draw_3d_tollgate(proxy, path_pts, road_phase, is_dark, bg_rgb, lane_offsets=tuple(valid_offs))
    bump_d_3d = _f(getattr(st, "adasis_bump_dist_m", 0.0))
    if bump_d_3d <= 0.5 and int(getattr(st, "cam_type", 0) or 0) == 22:
      bump_d_3d = _f(getattr(st, "cam_dist_m", 0.0))
    if 2.0 <= bump_d_3d <= 58.0:
      _draw_3d_speed_bump(proxy, bump_d_3d, path_pts, bg_rgb)

    # 2b) Outer road edges (modelV2.roadEdges — subtle warm tunnel-wall tone when in real tunnel)
    if in_tunnel_3d:
      edge_rgb = (138, 122, 92) if is_dark else (120, 114, 102)
      for e_pts in geo["edges"]:
        _draw_3d_ribbon_strip(proxy, e_pts, 0.078, edge_rgb, bg_rgb, dashed=False, glow_rgb=(180, 140, 72) if is_dark else None)
    else:
      edge_rgb = (78, 88, 104) if is_dark else (148, 163, 184)
      for e_pts in geo["edges"]:
        _draw_3d_ribbon_strip(proxy, e_pts, 0.055, edge_rgb, bg_rgb, dashed=False)

    # 2c) Painted 3D lane-direction pavement arrows (explicit override OR live CarrotNavi v2 TMAP lane bitmasks!)
    road_arrows = list(getattr(st, "ffsd_road_arrows", None) or [])
    if not road_arrows:
      road_arrows = _build_real_navi_road_arrows(st, geo["ego_lane_cur"], geo["ego_lane_tot"])
    if road_arrows:
      _draw_3d_road_arrows(proxy, road_arrows, path_pts, is_dark, bg_rgb)

    # Crosswalks priority: 1) explicit / vision, 2) real offline Korea OSM GPS crosswalks, 3) C-ITS fallback when OSM DB absent
    crosswalks = list(getattr(st, "ffsd_crosswalks", None) or [])
    osm_cws = list(getattr(st, "osm_crosswalks", None) or [])
    if osm_cws:
      crosswalks.extend(osm_cws)
    elif not crosswalks and not bool(getattr(st, "osm_map_loaded", False)) and bool(
      getattr(st, "ts_red", False) or getattr(st, "ts_green", False) or getattr(st, "cits_stop_active", False)
    ):
      d_cw = _f(getattr(st, "cits_stop_dist_m", 0.0))
      if d_cw <= 0.5:
        d_cw = _f(getattr(st, "ts_distance", 0.0))
      if 6.0 <= d_cw <= 52.0:
        crosswalks.append({"x": d_cw + 1.3, "len_m": 4.2, "y_min": -5.6, "y_max": 5.6})
    for cw in crosswalks:
      if isinstance(cw, dict):
        cw_x = _f(cw.get("x", 14.0), 14.0)
        if not (4.0 <= cw_x <= 34.0):
          continue
        _draw_3d_crosswalk(
          proxy,
          cw_x,
          _f(cw.get("len_m", 4.2), 4.2),
          _f(cw.get("y_min", -5.6), -5.6),
          _f(cw.get("y_max", 5.6), 5.6),
          path_pts,
          is_dark,
          bg_rgb,
        )

    # 2d) Real-time 3D lanes (modelV2.laneLines with double-yellow/yellow/blue/solid/dashed & BSD red neon!)
    white_lane = (232, 238, 246) if is_dark else (30, 41, 59)
    opp_lane_col = (106, 116, 134) if is_dark else (140, 154, 174)
    yellow_lane = (245, 168, 26)
    blue_lane = (48, 134, 255)
    bsd_red = (255, 58, 54)
    has_oncoming_any = bool(
      (getattr(st, "oncoming_vehicles", None) or [])
      or any(
        isinstance(o, dict) and str(o.get("kind", "")).startswith("oncoming_")
        for o in (getattr(st, "ffsd_objects", None) or [])
      )
    )
    dbl_yel_l = bool(getattr(st, "ffsd_double_yellow_left", False) or (bool(getattr(st, "lane_left_yellow", False)) and has_oncoming_any))

    # Draw subtle opposite-direction lanes to the left of the yellow centerline when oncoming traffic or median exists
    leftmost_yel_pts: list[tuple[float, float]] | None = None
    for ln in geo["lanes"]:
      if ln["style"] == "yellow" and str(ln["role"]).startswith("L"):
        leftmost_yel_pts = ln["pts"]
    if leftmost_yel_pts is not None and (has_oncoming_any or dbl_yel_l):
      # 2 opposite-direction lanes (muted slate-silver so ego lanes stay visually dominant!)
      opp_dash = [(x, y - 3.45) for x, y in leftmost_yel_pts]
      opp_edge = [(x, y - 6.90) for x, y in leftmost_yel_pts]
      _draw_3d_ribbon_strip(proxy, opp_dash, 0.056, opp_lane_col, bg_rgb, dashed=True, phase_m=road_phase)
      _draw_3d_ribbon_strip(proxy, opp_edge, 0.052, opp_lane_col, bg_rgb, dashed=False)

    for ln in geo["lanes"]:
      role = ln["role"]
      style = ln["style"]
      pts = ln["pts"]
      if role == "L1" and bsd_l_sev > 0:
        _draw_3d_ribbon_strip(proxy, pts, 0.09, bsd_red, bg_rgb, dashed=False, glow_rgb=(255, 76, 56))
      elif role == "R1" and bsd_r_sev > 0:
        _draw_3d_ribbon_strip(proxy, pts, 0.09, bsd_red, bg_rgb, dashed=False, glow_rgb=(255, 76, 56))
      elif style == "yellow":
        if dbl_yel_l and role in ("L1", "L2"):
          pts_a = [(x, y - 0.11) for x, y in pts]
          pts_b = [(x, y + 0.11) for x, y in pts]
          _draw_3d_ribbon_strip(proxy, pts_a, 0.058, yellow_lane, bg_rgb, dashed=False)
          _draw_3d_ribbon_strip(proxy, pts_b, 0.058, yellow_lane, bg_rgb, dashed=False)
        else:
          _draw_3d_ribbon_strip(proxy, pts, 0.075, yellow_lane, bg_rgb, dashed=False)
      elif style == "blue":
        _draw_3d_ribbon_strip(proxy, pts, 0.075, blue_lane, bg_rgb, dashed=False)
      elif style == "solid":
        _draw_3d_ribbon_strip(proxy, pts, 0.068, white_lane, bg_rgb, dashed=False)
      else:
        _draw_3d_ribbon_strip(proxy, pts, 0.068, white_lane, bg_rgb, dashed=True, phase_m=road_phase)

    # 2d.5) 2x-SSAA Target-Lane Gap Landing Window & Lateral Chevrons (rendered cleanly BELOW blue ribbon & vehicles!)
    lc_into_yellow = bool(lc_dir < 0 and (geo["ego_lane_cur"] == 1 or bool(getattr(st, "lane_left_yellow", False))))
    lc_off_right = bool(lc_dir > 0 and geo["ego_lane_tot"] >= 2 and geo["ego_lane_cur"] >= geo["ego_lane_tot"])
    if lc_active_visual and (enabled or lat_active) and not lc_into_yellow and not lc_off_right:
      _draw_3d_lane_change_and_gap(
        proxy,
        path_pts,
        lc_dir=lc_dir,
        lc_changing=lc_changing,
        gap_blocked=lc_gap_blocked,
        gap_seek_mode=atc_gap_seek,
        phase_m=road_phase,
        bg_rgb=bg_rgb,
      )

    # 2d.6) 3D Crimson Braking Hazard Zone during FCW / Critical Close Lead (<0.85s)
    lead_p_fcw = bool(getattr(st, "lead_present", False))
    lead_d_fcw = _f(getattr(st, "lead_d_rel", 0.0))
    tg_fcw_raw = getattr(st, "time_gap_s", None)
    tg_fcw = _f(tg_fcw_raw, -1.0) if tg_fcw_raw is not None else ((lead_d_fcw / max(1.0, v_kph / 3.6)) if (lead_p_fcw and v_kph > 12.0) else -1.0)
    if lead_p_fcw and lead_d_fcw > 3.5 and (critical_alert or (0.0 < tg_fcw < 0.85)):
      xs_fcw = [p[0] for p in path_pts]
      ys_fcw = [p[1] for p in path_pts]
      x_f0, x_f1 = 2.8, max(5.2, min(26.0, max(10.8, lead_d_fcw) - 1.4))
      n_fcw = 10
      for fi in range(n_fcw):
        fa = x_f0 + (x_f1 - x_f0) * (fi / n_fcw)
        fb = x_f0 + (x_f1 - x_f0) * ((fi + 1) / n_fcw)
        fm = (fi + 0.5) / n_fcw
        vis_r = (0.16 + 0.34 * fm) if is_dark else (0.14 + 0.24 * fm)
        ya_f = _sample_poly_y(xs_fcw, ys_fcw, fa)
        yb_f = _sample_poly_y(xs_fcw, ys_fcw, fb)
        hw_f = 0.86 + 0.24 * fm
        p0l = _project_3d(fa, ya_f - hw_f)
        p0r = _project_3d(fa, ya_f + hw_f)
        p1r = _project_3d(fb, yb_f + hw_f)
        p1l = _project_3d(fb, yb_f - hw_f)
        if p0l and p0r and p1r and p1l:
          proxy.polygon([(p0l[0], p0l[1]), (p0r[0], p0r[1]), (p1r[0], p1r[1]), (p1l[0], p1l[1])], fill=_lerp_rgb(bg_rgb, (239, 54, 62), vis_r))

    # 2e) Vivid blue driving path ribbon (S-curves into target lane during lane change; turns/roundabout/fork!)
    if enabled or lat_active:
      lead_p = bool(getattr(st, "lead_present", False))
      lead_d = _f(getattr(st, "lead_d_rel", 0.0))
      tbt_a_p = bool(getattr(st, "tbt_active", False))
      tbt_d_p = str(getattr(st, "tbt_dir", "none") or "none")
      tbt_m_p = _f(getattr(st, "tbt_dist_m", 0.0))
      tbt_l_p = str(getattr(st, "tbt_label", "") or "")
      is_fork_p = tbt_d_p in ("fork_left", "fork_right")
      is_rb_p = _is_roundabout_dir(tbt_d_p)
      max_arc_d = 240.0 if is_fork_p else 130.0
      show_turn_arc = bool(
        tbt_a_p
        and (tbt_d_p in ("left", "right", "uturn") or is_rb_p or is_fork_p)
        and 0.0 < tbt_m_p <= max_arc_d
        and not lc_changing
      )

      x_end = min(62.0, max(5.5, lead_d - 2.4)) if (lead_p and lead_d > 5.0) else 62.0
      if show_turn_arc:
        x_end = min(x_end, _clamp(tbt_m_p * (0.16 if is_fork_p else 0.26) + 9.5, 12.5, 28.0 if is_fork_p else 24.0) - 2.0)
      if steer_ovr:
        near_c, far_c = (152, 206, 228), (44, 88, 118)
      elif lc_changing:
        near_c, far_c = (24, 188, 255), (16, 112, 232)
      else:
        near_c, far_c = (26, 132, 255), (12, 74, 198)

      eff_path_pts = path_pts
      if lc_changing and lc_dir in (-1, 1):
        # Smooth 3D S-curve bending into the target lane!
        eff_path_pts = [
          (xv, yv + lc_dir * 3.45 * _smoothstep((xv - 3.5) / 22.0))
          for xv, yv in path_pts
        ]
      _draw_3d_path_ribbon(
        proxy,
        eff_path_pts,
        x_start=2.5,
        x_end=x_end,
        bg_rgb=bg_rgb,
        near_rgb=near_c,
        far_rgb=far_c,
        phase_m=road_phase,
        show_chevrons=(v_kph > 3.0),
      )
      if show_turn_arc:
        _draw_3d_turn_arc(
          proxy,
          path_pts,
          tbt_dir=tbt_d_p,
          tbt_dist_m=tbt_m_p,
          tbt_label=tbt_l_p,
          bg_rgb=bg_rgb,
          near_rgb=near_c,
          far_rgb=far_c,
        )

  _draw_stage_lanes()
  stage = stage_hi.resize((CENTER_W, HUD_H), Image.Resampling.BOX)

  # Soft left/right 42px edge feather on stage so distant lanes melt cleanly into side panels
  def _feather_stage() -> None:
    fw = 42
    ov = cache.get(("stage_feather", fw, bg_rgb), lambda: _build_stage_feather(fw, HUD_H, bg_rgb))
    stage.paste(ov[0], (0, 0), ov[0])
    stage.paste(ov[1], (CENTER_W - fw, 0), ov[1])

  _feather_stage()
  im.paste(stage, (CENTER_X0, 0))

  # 2.5) SEAMLESS GLOBAL AMBIENT EDGE GLOWS (composited AFTER stage & minimap -> ZERO seam!)
  if critical_alert:
    bot_glow = cache.get(("bot_glow", "crit"), lambda: _make_bottom_glow(HUD_W, 84, (239, 56, 68), 112))
    im.paste(bot_glow, (0, HUD_H - 84), bot_glow)
  elif enabled or lat_active:
    if steer_ovr:
      bot_glow = cache.get(("bot_glow", "ovr"), lambda: _make_bottom_glow(HUD_W, 74, (148, 210, 235), 54))
    else:
      bot_glow = cache.get(("bot_glow", "auto"), lambda: _make_bottom_glow(HUD_W, 78, (24, 174, 82), 68))
    im.paste(bot_glow, (0, HUD_H - 78), bot_glow)

  if bsd_l_sev > 0:
    rgb_l = (255, 52, 58) if bsd_l_sev >= 2 else (255, 134, 28)
    pa_l = 135 if bsd_l_sev >= 2 else 108
    lg = cache.get(("side_glow", -1, bsd_l_sev), lambda: _make_side_edge_glow(-1, 270, HUD_H, rgb_l, pa_l))
    im.paste(lg, (0, 0), lg)
  if bsd_r_sev > 0:
    rgb_r = (255, 52, 58) if bsd_r_sev >= 2 else (255, 134, 28)
    pa_r = 135 if bsd_r_sev >= 2 else 108
    rg = cache.get(("side_glow", 1, bsd_r_sev), lambda: _make_side_edge_glow(1, 270, HUD_H, rgb_r, pa_r))
    im.paste(rg, (HUD_W - 270, 0), rg)

  # Pre-compute TBT & toast layout bounds so 3D signal & lead labels NEVER collide with UI pills!
  tbt_active = bool(getattr(st, "tbt_active", False))
  tbt_dir = str(getattr(st, "tbt_dir", "none") or "none")
  tbt_dist = int(getattr(st, "tbt_dist_m", 0) or 0)
  tbt_label = str(getattr(st, "tbt_label", "") or "")
  tbt_next_dir = str(getattr(st, "tbt_next_dir", "none") or "none")
  tbt_next_dist = int(getattr(st, "tbt_next_dist_m", 0) or 0)
  has_tbt_pill = bool(tbt_active and tbt_dir != "none")
  has_next_pill = bool(has_tbt_pill and tbt_next_dir and tbt_next_dir != "none" and tbt_next_dist > 0)

  # 2d) C-ITS 3D Stop Line & Overhead Traffic Light
  has_sig = bool(
    getattr(st, "ts_red", False)
    or getattr(st, "ts_green", False)
    or getattr(st, "ts_left", False)
    or getattr(st, "cits_stop_active", False)
  )
  will_show_top_toast = bool(
    (not has_tbt_pill)
    and (
      (alert_size >= 1 and (getattr(st, "alert_text1", "") or getattr(st, "alert_text2", "")))
      or cutin_active
      or bool(left_blk and not right_blk and (getattr(st, "front_left_blocking", False) or getattr(st, "lane_left_solid", False)))
      or bool(right_blk and not left_blk and (getattr(st, "front_right_blocking", False) or getattr(st, "lane_right_solid", False)))
      or bool(getattr(st, "chassis_slip_active", False))
      or (camera_tsr_enabled and bool(getattr(st, "tsr_sensor_blocked", False)))
      or bool(getattr(st, "adasis_toll_active", False))
      or (lc_active_visual and (enabled or lat_active))
      or (bool(getattr(st, "cits_stop_active", False)) and (getattr(st, "ts_red", False) or getattr(st, "cits_stop_state", "") in ("stop", "red_stop", "pre_red")))
    )
  )
  if has_sig:
    d_sig = _f(getattr(st, "cits_stop_dist_m", 0.0))
    if d_sig <= 0.5:
      d_sig = _f(getattr(st, "ts_distance", 45.0), 45.0)
    if d_sig > 0.5:
      _draw_3d_traffic_light(im, d, renderer, st, d_sig, path_pts, dock_top_right=(has_tbt_pill or will_show_top_toast), theme=theme)

  # 2e) Real-coordinate surrounding objects (vehicles + pedestrians + cyclists + crossing cars, sorted far -> near!)
  # Tuple: (d_rel, y_right, kind, is_lead, v_kph, is_alert, extra_dict)
  objects_3d: list[tuple[float, float, str, bool, float, bool, dict[str, Any]]] = []
  xs_p = [p[0] for p in path_pts]
  ys_p = [p[1] for p in path_pts]

  if bool(getattr(st, "lead_two_present", False)) and _f(getattr(st, "lead_two_d_rel", 0.0)) > 6.0:
    d2 = _f(getattr(st, "lead_two_d_rel", 0.0))
    objects_3d.append((d2, _sample_poly_y(xs_p, ys_p, d2), "lead2", False, _f(getattr(st, "lead_two_v_kph", 0.0)), False, {}))

  if bool(getattr(st, "lead_present", False)) and _f(getattr(st, "lead_d_rel", 0.0)) > 2.5:
    d1 = _f(getattr(st, "lead_d_rel", 0.0))
    y1 = _sample_poly_y(xs_p, ys_p, d1) - _clamp(_f(getattr(st, "lead_y_rel", 0.0)), -3.5, 3.5)
    objects_3d.append((d1, y1, "lead", True, _f(getattr(st, "lead_v_kph", 0.0)), False, {}))

  # Exact physical carriageway lateral boundaries for strict QA topology guards:
  #  - Left of yellow centerline (or left of Lane 1) is OPPOSITE-DIRECTION / MEDIAN -> NEVER draw rear-facing side cars!
  #  - Right of outermost lane line (when in rightmost lane) is SHOULDER / SIDEWALK -> NEVER draw stray off-road cars!
  yel_left_pts: list[tuple[float, float]] | None = None
  rightmost_lane_pts: list[tuple[float, float]] | None = None
  max_r_y0 = -1e9
  for ln in geo["lanes"]:
    role_s = str(ln.get("role", ""))
    pts_l = ln.get("pts") or []
    if not pts_l:
      continue
    if ln.get("style") == "yellow" and role_s.startswith("L"):
      yel_left_pts = pts_l
    if role_s.startswith("R"):
      y_near = pts_l[min(3, len(pts_l) - 1)][1]
      if y_near > max_r_y0:
        max_r_y0 = y_near
        rightmost_lane_pts = pts_l
  yel_xs = [p[0] for p in yel_left_pts] if yel_left_pts else []
  yel_ys = [p[1] for p in yel_left_pts] if yel_left_pts else []
  rm_xs = [p[0] for p in rightmost_lane_pts] if rightmost_lane_pts else []
  rm_ys = [p[1] for p in rightmost_lane_pts] if rightmost_lane_pts else []
  ego_l_cur = int(geo.get("ego_lane_cur", 0) or 0)
  ego_l_tot = int(geo.get("ego_lane_tot", 0) or 0)
  left_is_median = bool(ego_l_cur == 1 or bool(getattr(st, "lane_left_yellow", False)))
  right_is_edge = bool(ego_l_tot >= 2 and ego_l_cur >= ego_l_tot)

  # Real oncoming vehicles from EV4 Bus 1 radars (opposite-direction v_abs <= -2.8 m/s)
  radar_oncoming_xy: list[tuple[float, float]] = []
  for ov in (getattr(st, "oncoming_vehicles", None) or []):
    if not isinstance(ov, dict):
      continue
    od_m = _f(ov.get("d_rel", 0.0))
    if not (2.5 <= od_m <= 68.0):
      continue
    oy_r = _f(ov.get("y_right", -5.2), -5.2)
    okind = str(ov.get("kind", "oncoming_car") or "oncoming_car").lower()
    if okind not in ("oncoming_car", "oncoming_truck"):
      okind = "oncoming_car"
    y_r = _sample_poly_y(xs_p, ys_p, od_m) + oy_r
    # Oncoming traffic must stay strictly left of yellow centerline (never inside ego's own carriageway!)
    if yel_xs and y_r > _sample_poly_y(yel_xs, yel_ys, od_m) - 0.55:
      continue
    radar_oncoming_xy.append((od_m, oy_r))
    objects_3d.append((od_m, y_r, okind, False, _f(ov.get("v_kph", 0.0)), False, ov))

  for sv in (getattr(st, "side_vehicles", None) or []):
    if not isinstance(sv, dict):
      continue
    sd_m = _f(sv.get("d_rel", 0.0))
    if not (-3.0 <= sd_m <= 64.0):
      continue
    side_i = -1 if int(sv.get("side", 0) or 0) < 0 else 1
    y_lane = _f(sv.get("y_lane", 0.0))
    y_rel_ego = (-y_lane) if abs(y_lane) > 0.5 else (side_i * 3.45)
    y_r = _sample_poly_y(xs_p, ys_p, max(0.0, sd_m)) + y_rel_ego
    # Strict Guard 1: Never draw a rear-facing same-direction car across the yellow centerline / left of Lane 1!
    if side_i < 0:
      if left_is_median:
        continue
      if yel_xs and y_r < _sample_poly_y(yel_xs, yel_ys, max(0.0, sd_m)) + 0.35:
        continue
    # Strict Guard 2: Never draw a stray car off-road / on the sidewalk beyond the rightmost lane boundary!
    if side_i > 0:
      is_right_cutin = bool(cutin_active and cutin_side == "right" and abs(y_rel_ego) < 2.9)
      if right_is_edge and not is_right_cutin:
        continue
      if rm_xs and not is_right_cutin and y_r > _sample_poly_y(rm_xs, rm_ys, max(0.0, sd_m)) + 0.55:
        continue
    # Strict Guard 3: Never overlap an oncoming front-facing vehicle!
    if any(math.hypot(sd_m - rx, y_rel_ego - ry) < 5.0 for rx, ry in radar_oncoming_xy):
      continue
    v_kind = str(sv.get("kind", "sedan") or "sedan").lower()
    if v_kind not in ("truck", "sedan"):
      v_kind = "sedan"
    is_alert = bool((side_i < 0 and bsd_l_sev > 0 and sd_m < 14.0) or (side_i > 0 and bsd_r_sev > 0 and sd_m < 14.0))
    objects_3d.append((sd_m, y_r, v_kind, False, _f(sv.get("v_kph", 0.0)), is_alert, sv))

  ped_alert_active = False
  ped_alert_dist_m = 999.0
  lead_d_chk = _f(getattr(st, "lead_d_rel", 0.0)) if bool(getattr(st, "lead_present", False)) else -99.0
  lead_y_chk = -_clamp(_f(getattr(st, "lead_y_rel", 0.0)), -3.5, 3.5) if lead_d_chk > 0.0 else 0.0
  for obj in (getattr(st, "ffsd_objects", None) or []):
    if not isinstance(obj, dict):
      continue
    ox = _f(obj.get("x", 0.0))
    oy = _f(obj.get("y", 0.0))
    if not (1.5 <= ox <= 68.0):
      continue
    okind = str(obj.get("kind", "person") or "person").lower()
    # Deduplicate vision sedan overlapping radar leadOne or vision oncoming overlapping radar oncoming
    if okind == "sedan" and lead_d_chk > 0.0 and math.hypot(ox - lead_d_chk, oy - lead_y_chk) < 4.2:
      continue
    if okind in ("oncoming_car", "oncoming_truck") and any(math.hypot(ox - rx, oy - ry) < 4.5 for rx, ry in radar_oncoming_xy):
      continue
    oalert = bool(obj.get("alert", False))
    y_r = _sample_poly_y(xs_p, ys_p, ox) + oy
    if okind in ("person", "pedestrian", "bicycle", "moto") and oalert and ox < ped_alert_dist_m:
      ped_alert_active = True
      ped_alert_dist_m = ox
    objects_3d.append((ox, y_r, okind, False, 0.0, oalert, obj))

  objects_3d.sort(key=lambda item: item[0], reverse=True)
  vehicle_tags: list[dict[str, Any]] = []
  car_body_boxes: list[tuple[int, int, int, int]] = []
  _VEHICLE_TAG_KINDS = ("lead", "lead2", "sedan", "truck", "oncoming_car", "oncoming_truck", "cross_car")
  for d_m, y_r, kind, is_lead, _vk, is_alert, extra in objects_3d:
    d_proj = max(10.8, d_m) if is_lead else max(1.5, d_m)
    proj = _project_3d(d_proj, y_r, 0.0)
    if proj is None:
      continue
    sx, sy, depth = proj
    if sx < CENTER_X0 + 24 or sx > CENTER_X1 - 24 or sy < 100 or sy > 440:
      continue
    fade = _clamp(1.0 - max(0.0, (d_m - 46.0) / 26.0), 0.20, 1.0)

    if kind in ("person", "pedestrian"):
      facing = str(extra.get("facing", "right") or "right").lower()
      step_ph = int(extra.get("phase", 0) or 0) % 3
      spr = cache.get(("ped", facing, step_ph, is_alert, theme), lambda f=facing, p=step_ph, a=is_alert: _make_pedestrian_sprite(f, p, a, theme))
      # Human height ~1.72m projected cleanly by focal length
      h_px = int(_clamp(_FY * (1.72 / depth), 20, 118))
      w_px = max(12, int(round(spr.width * (h_px / max(1, spr.height)))))
    elif kind in ("bicycle", "moto"):
      spr = cache.get(("cyc", is_alert, theme), lambda a=is_alert: _make_cyclist_sprite(a, theme))
      h_px = int(_clamp(_FY * (1.68 / depth), 22, 116))
      w_px = max(14, int(round(spr.width * (h_px / max(1, spr.height)))))
    elif kind == "cross_car":
      facing = str(extra.get("facing", "right") or "right").lower()
      spr = cache.get(("xcar", facing, theme), lambda f=facing: _make_cross_car_sprite(f, theme))
      w_px = int(_clamp(_FX * (4.35 / depth), 42, 175))
      h_px = max(18, int(round(spr.height * (w_px / max(1, spr.width)))))
    elif kind == "oncoming_car":
      hl_on = bool(is_dark or getattr(st, "ambient_dark_active", False))
      spr = cache.get(("onc_car", theme, hl_on), lambda h_=hl_on: _make_oncoming_car_sprite(theme, headlights=h_))
      w_px = int(_clamp(_FX * (2.05 / depth), 24, 148))
      h_px = max(16, int(round(spr.height * (w_px / max(1, spr.width)))))
    elif kind == "oncoming_truck":
      hl_on = bool(is_dark or getattr(st, "ambient_dark_active", False))
      spr = cache.get(("onc_trk", theme, hl_on), lambda h_=hl_on: _make_oncoming_truck_sprite(theme, headlights=h_))
      w_px = int(_clamp(_FX * (2.65 / depth), 28, 176))
      h_px = max(24, int(round(spr.height * (w_px / max(1, spr.width)))))
    elif kind in ("lead", "lead2"):
      spr = renderer._make_rear_car_sprite(theme, braking=(is_lead and v_kph > 5.0 and _f(getattr(st, "lead_v_kph", v_kph)) < v_kph - 12.0))
      w_px = int(_clamp(_FX * (2.05 / depth), 24, 146))
      h_px = max(14, int(round(spr.height * (w_px / max(1, spr.width)))))
    else:
      spr = renderer._make_side_car_sprite(theme, "danger" if is_alert else "normal", kind=("truck" if kind == "truck" else "sedan"))
      real_w_m = 2.65 if kind == "truck" else 1.88
      w_px = int(_clamp(_FX * (real_w_m / depth), 24, 172))
      h_px = max(14, int(round(spr.height * (w_px / max(1, spr.width)))))

    spr_s = spr.resize((w_px, h_px), Image.Resampling.LANCZOS)
    if fade < 0.99:
      a_ch = spr_s.getchannel("A").point(lambda v, f=fade: int(v * f))
      spr_s.putalpha(a_ch)

    if is_alert:
      aw = int(max(w_px * 1.65, 36))
      ah = max(14, int(h_px * 0.34))
      pad = 16
      aura = Image.new("RGBA", (aw + pad * 2, ah + pad * 2), (0, 0, 0, 0))
      ImageDraw.Draw(aura).ellipse((pad, pad, pad + aw, pad + ah), fill=(255, 136, 30, 152))
      aura = aura.filter(ImageFilter.GaussianBlur(7))
      im.paste(aura, (int(sx - (aw // 2) - pad), int(sy - (ah // 2) - pad)), aura)
    else:
      sw_s = int(max(w_px * 1.15, 18))
      sh_s = max(7, int(h_px * 0.20))
      shd = Image.new("RGBA", (sw_s, sh_s), (0, 0, 0, 0))
      ImageDraw.Draw(shd).ellipse((2, 2, sw_s - 2, sh_s - 2), fill=(0, 0, 0, int(155 * fade)))
      im.paste(shd, (int(sx - sw_s // 2), int(sy - sh_s // 2)), shd)

    anchor_frac = 0.94 if kind in ("person", "pedestrian", "bicycle", "moto") else 0.90
    car_top_y = int(sy - h_px * anchor_frac)
    im.paste(spr_s, (int(sx - w_px // 2), car_top_y), spr_s)
    # Record EVERY rendered 3D object with +4px safety margin so tags NEVER kiss vehicle corners or VRUs!
    car_body_boxes.append((int(sx - w_px // 2) - 4, car_top_y - 4, int(sx + w_px // 2) + 4, int(car_top_y + h_px) + 4))

    if is_lead:
      # 3D Forward Gap Target Bracket right behind the lead vehicle (cyan=safe, amber=tight, red=close)
      tg_s = getattr(st, "time_gap_s", None)
      tg_v = _f(tg_s, -1.0) if tg_s is not None else ((d_m / max(1.0, v_kph / 3.6)) if v_kph > 12.0 else -1.0)
      gap_brk_col = (239, 68, 68) if (critical_alert or (0.0 < tg_v < 1.05)) else ((245, 158, 11) if (0.0 < tg_v < 1.45) else (56, 189, 248))
      br_x = max(5.2, d_proj - 1.3)
      p_bl = _project_3d(br_x, y_r - 1.05)
      p_br = _project_3d(br_x, y_r + 1.05)
      p_bl2 = _project_3d(br_x + 0.7, y_r - 1.05)
      p_br2 = _project_3d(br_x + 0.7, y_r + 1.05)
      if p_bl and p_br and p_bl2 and p_br2:
        d.line([(p_bl2[0], p_bl2[1]), (p_bl[0], p_bl[1]), (p_br[0], p_br[1]), (p_br2[0], p_br2[1])], fill=gap_brk_col, width=3)

      lead_is_r = bool(getattr(st, "lead_radar", False))
      lead_crit = bool(critical_alert or (0.0 < tg_v < 0.85))
      lead_tight = bool(0.0 < tg_v < 1.25)
      d_txt = f"{d_m:.1f}m · {tg_v:.1f}s" if (0.2 <= tg_v <= 9.9) else f"{d_m:.1f}m"
      vehicle_tags.append({
        "prio": 0, "d_m": d_m, "sx": sx, "top_y": car_top_y, "bot_y": int(sy), "h_px": h_px,
        "sensor": "R" if lead_is_r else "V", "text": d_txt, "is_lead": True, "is_lead2": False,
        "is_alert": lead_tight, "is_critical": lead_crit,
      })
    elif kind in _VEHICLE_TAG_KINDS and d_m >= 1.5:
      # Resolve true sensor source for every non-lead vehicle (Radar 'R' vs Vision 'V')
      if kind == "lead2":
        src_c = "R" if bool(getattr(st, "lead_two_radar", getattr(st, "lead_radar", False))) else "V"
      elif kind == "cross_car":
        src_s = str(extra.get("source", "vision") or "vision").lower()
        src_c = "R" if src_s in ("radar", "corner", "front") else "V"
      else:
        src_s = str(extra.get("source", "") or "").lower()
        if src_s == "vision":
          src_c = "V"
        elif src_s in ("radar", "corner", "front"):
          src_c = "R"
        else:
          # Side & radar oncoming default to Radar; ffsd_objects entries carry 'id' from YOLO tracker -> Vision
          src_c = "V" if ("id" in extra and "side" not in extra) else "R"
      d_short = f"{int(round(d_m))}m"
      vehicle_tags.append({
        "prio": 1 if is_alert else (3 if kind == "lead2" else 2),
        "d_m": d_m, "sx": sx, "top_y": car_top_y, "bot_y": int(sy), "h_px": h_px,
        "sensor": src_c, "text": d_short, "is_lead": False, "is_lead2": (kind == "lead2"),
        "is_alert": is_alert, "is_critical": False,
      })

  # Draw unified Radar(R)/Vision(V) + Distance micro-capsules on top of ALL vehicles with collision avoidance!
  if vehicle_tags:
    placed_vtags: list[tuple[int, int, int, int]] = []
    if has_tbt_pill:
      placed_vtags.append((762, 10, 1158, 92))
    if has_next_pill:
      placed_vtags.append((842, 86, 1078, 126))
    if will_show_top_toast:
      placed_vtags.append((734, 10, 1186, 94))

    vehicle_tags.sort(key=lambda item: (item["prio"], item["d_m"]))
    for vt in vehicle_tags:
      is_ld = bool(vt["is_lead"])
      is_ld2 = bool(vt.get("is_lead2", False))
      src_c = str(vt["sensor"])
      txt_s = str(vt["text"])
      f_sz = 14 if is_ld else 12
      chip_sz = 16 if is_ld else 14
      pill_h = 22 if is_ld else 19
      fo_vt, _ = renderer._smart_font(txt_s, f_sz, bold=True)
      try:
        tw_vt = int(math.ceil(d.textlength(txt_s, font=fo_vt)))
      except Exception:
        tw_vt = len(txt_s) * int(f_sz * 0.62)
      pill_w = 5 + chip_sz + 5 + tw_vt + 7
      cx_des = int(round(_clamp(vt["sx"], CENTER_X0 + 26 + pill_w // 2, CENTER_X1 - 26 - pill_w // 2)))
      y_base = int(vt["top_y"]) - pill_h - 6

      # Candidate positions: check against BOTH UI/tags AND all vehicle bodies (never clips car roofs/windshields!)
      side_sign = -1 if vt["sx"] < 960.0 else 1
      y_beside = max(128 if has_next_pill else 96, int(vt["top_y"]) + 2)
      y_below = min(344 - pill_h, int(vt["bot_y"]) + 6)
      if is_ld:
        cands_xy = [
          (cx_des, y_base),
          (cx_des, y_below),
          (cx_des, y_base - pill_h - 4),
          (cx_des + 64, y_base),
          (cx_des - 64, y_base),
        ]
      elif is_ld2:
        # Distant lead2: strictly stay ABOVE lead2/lead (never drop down into neighboring lanes!)
        cands_xy = [
          (cx_des, y_base),
          (cx_des, y_base - pill_h - 4),
          (cx_des - 44, y_base - pill_h - 4),
          (cx_des + 44, y_base - pill_h - 4),
        ]
      else:
        cands_xy = [
          (cx_des, y_base),
          (cx_des, y_base - pill_h - 4),
          (cx_des + side_sign * 42, y_base),
          (cx_des + side_sign * 68, y_base + 2),
          (cx_des + side_sign * 76, y_beside),
          (cx_des - side_sign * 42, y_base),
          (cx_des, y_below),
          (cx_des + side_sign * 46, y_below),
        ]
      # First pass: strict zero overlap with UI pills, placed tags, AND every vehicle/VRU body!
      chosen_box: tuple[int, int, int, int] | None = None
      passes = (True,) if is_ld2 else (True, False)
      for avoid_cars in passes:
        if chosen_box is not None:
          break
        for cand_cx, cand_y0 in cands_xy:
          bx0 = int(_clamp(cand_cx - pill_w // 2, CENTER_X0 + 24, CENTER_X1 - 24 - pill_w))
          by0 = int(_clamp(cand_y0, 14, 344 - pill_h))
          bx1 = bx0 + pill_w
          by1 = by0 + pill_h
          if any(not (bx1 + 3 < px0 or bx0 - 3 > px1 or by1 + 2 < py0 or by0 - 2 > py1) for px0, py0, px1, py1 in placed_vtags):
            continue
          if avoid_cars and any(not (bx1 + 1 < cx0_b or bx0 - 1 > cx1_b or by1 + 1 < cy0_b or by0 - 1 > cy1_b) for cx0_b, cy0_b, cx1_b, cy1_b in car_body_boxes):
            continue
          chosen_box = (bx0, by0, bx1, by1)
          break
      # Always show primary lead badge even in tight spaces (tuck right below top UI if needed)
      if chosen_box is None and is_ld:
        by0 = max(128 if has_next_pill else (96 if (has_tbt_pill or will_show_top_toast) else 20), y_base)
        bx0 = int(_clamp(cx_des - pill_w // 2, CENTER_X0 + 24, CENTER_X1 - 24 - pill_w))
        chosen_box = (bx0, by0, bx0 + pill_w, by0 + pill_h)
      if chosen_box is None:
        continue
      placed_vtags.append(chosen_box)
      bx0, by0, bx1, by1 = chosen_box
      cy_m = (by0 + by1) // 2

      # Sensor color coding: Radar 'R' = crisp cyan (#0EA5E9), Vision 'V' = vivid violet (#9333EA)
      is_r = (src_c == "R")
      chip_rgb = (239, 68, 68) if vt.get("is_critical") else ((14, 165, 233) if is_r else (147, 51, 234))
      if vt.get("is_critical"):
        bd_rgba = (239, 68, 68, 248)
        bg_rgba = (56, 12, 16, 236) if is_dark else (254, 242, 242, 246)
      elif vt["is_alert"]:
        bd_rgba = (245, 158, 11, 238)
        bg_rgba = (42, 22, 8, 226) if is_dark else (255, 247, 237, 242)
      else:
        bd_rgba = ((34, 134, 184, 215) if is_r else (132, 76, 206, 215)) if is_dark else ((56, 189, 248, 230) if is_r else (168, 85, 247, 230))
        bg_rgba = (10, 14, 22, 218) if is_dark else (255, 255, 255, 236)
      _draw_alpha_pill(im, (bx0, by0, bx1, by1), radius=6, fill=bg_rgba, outline=bd_rgba)

      # Left miniature [R] or [V] rounded chip
      cx0 = bx0 + 4
      cy0 = cy_m - chip_sz // 2
      d.rounded_rectangle((cx0, cy0, cx0 + chip_sz, cy0 + chip_sz), radius=4, fill=chip_rgb)
      renderer._text(d, (cx0 + chip_sz // 2, cy_m), src_c, fill="#FFFFFF", size=(11 if is_ld else 10), bold=True, anchor="mm")
      # Distance (+ time-gap for lead) readout
      renderer._text(d, (cx0 + chip_sz + 5, cy_m), txt_s, fill=fg_main, size=f_sz, bold=True, anchor="lm")

  # 2f) Ego EV4 3D Vehicle + Headlight Beam + Brake Light + Floating Green Blinker Arrow
  ego_cx = 960
  ego_base_y = 370
  ego_w = 158
  # Headlight beam projected onto road when night/tunnel auto-light active (00:09 in ffsd_touch.mp4!)
  headlight_on = is_dark and bool(
    getattr(st, "ambient_dark_active", False)
    or getattr(st, "adasis_tunnel_active", False)
    or int(getattr(st, "hba_icon", 0) or 0) > 0
  )
  if headlight_on:
    cone = cache.get(("hl_cone",), lambda: _make_headlight_cone(236, 134))
    im.paste(cone, (ego_cx - 118, ego_base_y - 210), cone)

  braking = bool(
    getattr(st, "chassis_brake_light", False)
    or getattr(st, "brake_pressed", False)
    or _f(getattr(st, "a_ego", 0.0)) < -1.1
    or autohold
  )
  ego_spr = renderer._make_ev4_rear_sprite(theme, braking=braking)
  ego_h = max(40, int(round(ego_spr.height * (ego_w / max(1, ego_spr.width)))))
  ego_key = ("ego_ev4_ffsd", theme, braking, ego_w, ego_h)
  ego_scaled = cache.get(ego_key, lambda: ego_spr.resize((ego_w, ego_h), Image.Resampling.LANCZOS))

  # Soft ground drop shadow under EV4
  shd_ego = cache.get(("ego_shd", ego_w), lambda: _build_ego_shadow(ego_w + 34, 38))
  im.paste(shd_ego, (ego_cx - (ego_w + 34) // 2, ego_base_y - 22), shd_ego)
  im.paste(ego_scaled, (ego_cx - ego_w // 2, ego_base_y - ego_h + 4), ego_scaled)

  # Subtle rear blinker lamp + FFSD floating green circle arrow beside ego car
  if left_blk and blink_on:
    arr_l = cache.get(("blk_circ", -1), lambda: _make_blinker_circle(-1, 44))
    im.paste(arr_l, (ego_cx - ego_w // 2 - 60, ego_base_y - ego_h // 2 - 22), arr_l)
  if right_blk and blink_on:
    arr_r = cache.get(("blk_circ", 1), lambda: _make_blinker_circle(1, 44))
    im.paste(arr_r, (ego_cx + ego_w // 2 + 16, ego_base_y - ego_h // 2 - 22), arr_r)

  # 2g) Top Primary + Secondary TBT Glass Pill (matches reference screenshot top-center!)
  if has_tbt_pill:
    px0, py0, px1, py1 = 768, 12, 1152, 92
    _draw_alpha_pill(im, (px0, py0, px1, py1), radius=18, fill=pill_bg, outline=pill_border)
    arrow_spr = renderer._make_tbt_arrow_sprite(tbt_dir, theme, size=48)
    im.paste(arrow_spr, (px0 + 18, py0 + 14), arrow_spr)

    d_num, d_unit = _fmt_dist(tbt_dist)
    renderer._text(d, (px0 + 76, py0 + 42), d_num, fill=fg_main, size=38, bold=True, anchor="lm")
    fo_dn, _ = renderer._smart_font(d_num, 38, bold=True)
    try:
      dn_w = int(math.ceil(d.textlength(d_num, font=fo_dn)))
    except Exception:
      dn_w = int(len(d_num) * 22)
    u_x = px0 + 76 + dn_w + 5
    renderer._text(d, (u_x, py0 + 48), d_unit, fill=fg_sub, size=18, bold=False, anchor="lm")

    road_main, dir_sub = _tbt_korean_sub(tbt_dir, tbt_label)
    tx_name = max(u_x + 36, px0 + 210)
    if dir_sub:
      renderer._text(d, (tx_name, py0 + 30), road_main, fill=fg_main, size=21, bold=True, anchor="lm")
      renderer._text(d, (tx_name, py0 + 56), dir_sub, fill=fg_muted, size=15, bold=False, anchor="lm")
    else:
      renderer._text(d, (tx_name, py0 + 42), road_main, fill=fg_main, size=22, bold=True, anchor="lm")

    # Subtle approach progress line at bottom edge of TBT pill
    prog_t = _clamp(1.0 - tbt_dist / 1500.0, 0.05, 0.98)
    d.line((px0 + 22, py1 - 6, px1 - 22, py1 - 6), fill=(36, 42, 52) if is_dark else (203, 213, 225), width=2)
    d.line((px0 + 22, py1 - 6, int(px0 + 22 + (px1 - px0 - 44) * prog_t), py1 - 6), fill=(226, 232, 240) if is_dark else (37, 99, 235), width=2)

    # Secondary ("다음") TBT attached pill right beneath primary pill
    if has_next_pill:
      nx0, ny0, nx1, ny1 = 846, 92, 1074, 126
      _draw_alpha_pill(im, (nx0, ny0, nx1, ny1), radius=12, fill=pill_bg, outline=pill_border)
      renderer._text(d, (nx0 + 18, ny0 + 17), "다음", fill=fg_muted, size=15, bold=False, anchor="lm")
      if tbt_next_dir == "dest":
        na_spr = cache.get(("dest_pin", theme), lambda: _make_dest_pin_icon(theme, 24))
      else:
        na_spr = renderer._make_tbt_arrow_sprite(tbt_next_dir, theme, size=24)
      im.paste(na_spr, (nx0 + 58, ny0 + 5), na_spr)
      nd_num, nd_unit = _fmt_dist(tbt_next_dist)
      renderer._text(d, (nx0 + 92, ny0 + 17), f"{nd_num} {nd_unit}", fill=fg_main, size=21, bold=True, anchor="lm")

  # 2h) Contextual Toast Alert — uses bottom dock swap when TBT occupies top (keeps crosswalk/pedestrians 100% clear!)
  fc_blk_l = bool(left_blk and not right_blk and getattr(st, "front_left_blocking", False))
  fc_blk_r = bool(right_blk and not left_blk and getattr(st, "front_right_blocking", False))
  sol_blk_l = bool(left_blk and not right_blk and getattr(st, "lane_left_solid", False))
  sol_blk_r = bool(right_blk and not left_blk and getattr(st, "lane_right_solid", False))
  toast_title = ""
  toast_sub = ""
  toast_accent = (37, 134, 255)
  if alert_size >= 1 and (getattr(st, "alert_text1", "") or getattr(st, "alert_text2", "")):
    toast_title = str(getattr(st, "alert_text1", "") or "")[:24]
    toast_sub = str(getattr(st, "alert_text2", "") or "")[:30]
    toast_accent = (239, 68, 68) if critical_alert else ((245, 158, 11) if alert_status == 1 else (37, 134, 255))
  elif ped_alert_active:
    toast_title = "보행자 주의"
    toast_sub = f"전방 횡단보도 보행자 감지 · {int(round(ped_alert_dist_m))} m"
    toast_accent = (245, 158, 11)
  elif cutin_active:
    side_ko = "좌측" if cutin_side == "left" else ("우측" if cutin_side == "right" else "전방")
    toast_title = f"{side_ko} 끼어들기 주의"
    ci_d = _f(getattr(st, "cutin_dist_m", 0.0))
    toast_sub = f"근접 차량 감지 ({ci_d:.0f} m)" if ci_d > 0.5 else "속도를 자동으로 조절합니다."
    toast_accent = (245, 158, 11)
  elif fc_blk_l or fc_blk_r:
    fc_side = "좌측" if fc_blk_l else "우측"
    fc_d = _f(getattr(st, "front_left_dist_m" if fc_blk_l else "front_right_dist_m", 0.0))
    toast_title = f"{fc_side} 전측방 차량 감지"
    toast_sub = f"{fc_d:.1f} m · 자동 차선변경 보류 (0x1EA)" if fc_d > 0.2 else "자동 차선변경을 보류합니다"
    toast_accent = (239, 68, 68)
  elif sol_blk_l or sol_blk_r:
    sol_side = "좌측" if sol_blk_l else "우측"
    sol_yel = bool(getattr(st, "lane_left_yellow" if sol_blk_l else "lane_right_yellow", False))
    toast_title = f"{sol_side} {'황색 ' if sol_yel else ''}실선 구간"
    toast_sub = "자동 차선변경이 차단됩니다 (0x161)"
    toast_accent = (245, 158, 11)
  elif bool(getattr(st, "chassis_slip_active", False)):
    toast_title = "노면 슬립 주의"
    toast_sub = "결빙·저마찰 감지 · 커브 감속 보수화"
    toast_accent = (239, 68, 68)
  elif camera_tsr_enabled and bool(getattr(st, "tsr_sensor_blocked", False)):
    toast_title = "전방 센서 가림 주의"
    toast_sub = "전방 카메라·레이더 시야를 확인하세요"
    toast_accent = (245, 158, 11)
  elif bool(getattr(st, "cits_stop_active", False)) and (getattr(st, "ts_red", False) or getattr(st, "cits_stop_state", "") in ("stop", "red_stop", "pre_red")):
    toast_title = "정지합니다"
    d_c = _f(getattr(st, "cits_stop_dist_m", 0.0))
    toast_sub = f"전방 신호 감지됨 · {int(round(d_c))} m" if d_c > 0.5 else "전방 신호 감지됨."
    toast_accent = (37, 134, 255)
  elif lc_active_visual and (enabled or lat_active):
    dir_txt = "좌측" if lc_dir < 0 else "우측"
    if atc_gap_seek == "yield":
      toast_title = f"{dir_txt} 갭 정렬 · 감속 대기"
      toast_sub = atc_badge or "옆 차로 안전 공간 확보 중"
      toast_accent = (245, 158, 11)
    elif atc_gap_seek == "advance":
      toast_title = f"{dir_txt} 갭 정렬 · 가속 진입"
      toast_sub = atc_badge or "전방 안전 갭으로 속도 조절 중"
      toast_accent = (245, 158, 11)
    elif lc_gap_blocked:
      toast_title = f"{dir_txt} 차선변경 대기"
      toast_sub = atc_blocked or atc_badge or "측방 차량 통과 후 진입합니다"
      toast_accent = (245, 158, 11)
    elif lc_changing:
      toast_title = f"{dir_txt} 차선변경 중"
      toast_sub = atc_badge or "안전 갭 확인됨 · 자동 차로 이동"
      toast_accent = (16, 185, 129)
    elif atc_badge:
      toast_title = atc_badge[:22]
      toast_sub = f"{dir_txt} 차로 이동 준비"
      toast_accent = (37, 134, 255)
  elif resolve_hipass_lane_status(st)["active"]:
    hp_t = resolve_hipass_lane_status(st)
    hp_st_s = str(hp_t["state"])
    hp_src_s = str(hp_t["source_text"])
    if hp_st_s == "ego":
      toast_title = "하이패스 차로"
      toast_sub = f"파란 유도선 확인 ({hp_src_s}) · 감속 주의" if hp_src_s else "파란 유도선 진입 · 30 km/h 감속 주의"
      toast_accent = (14, 165, 233)
    elif hp_st_s == "left":
      toast_title = "일반 차로 · 좌측 하이패스"
      toast_sub = f"← 좌측 파란 유도선 진입 권장 ({hp_src_s})" if hp_src_s else "← 좌측 하이패스 차로로 이동 권장"
      toast_accent = (245, 158, 11)
    elif hp_st_s == "right":
      toast_title = "일반 차로 · 우측 하이패스"
      toast_sub = f"우측 파란 유도선 진입 권장 → ({hp_src_s})" if hp_src_s else "우측 하이패스 차로로 이동 권장 →"
      toast_accent = (245, 158, 11)
    else:
      toast_title = "하이패스 톨게이트 접근"
      toast_sub = "파란 유도선 확인 후 진입 · 감속 주의"
      toast_accent = (14, 165, 233)
  elif (
    not resolve_hipass_lane_status(st)["active"]
    and bool(getattr(st, "bus_lane_zone", False))
    and geo["ego_lane_cur"] == 1
    and (bool(getattr(st, "lane_left_blue", False)) or bool(getattr(st, "lane_right_blue", False)))
  ):
    toast_title = "버스전용차로 주의"
    toast_sub = "1차로 버스전용차로 · 우측 일반차로 주행 권장"
    toast_accent = (37, 99, 235)

  toast_replaces_bottom = bool(toast_title and has_tbt_pill and not critical_alert)
  is_hipass_toast = ("하이패스" in toast_title)
  if toast_title:
    if toast_replaces_bottom:
      tx0, tx1, ty0, ty1 = 748, 1172, 396, 456
    else:
      ty0 = 102 if has_tbt_pill else 16
      tx0, tx1, ty1 = 740, 1180, ty0 + (72 if toast_sub else 52)
    t_bg = (12, 16, 23, 240) if is_dark else (255, 255, 255, 244)
    t_bd = (*toast_accent, 215)
    _draw_alpha_pill(im, (tx0, ty0, tx1, ty1), radius=16, fill=t_bg, outline=t_bd)
    icx, icy = tx0 + 34, (ty0 + ty1) // 2
    if is_hipass_toast:
      hp_ic = cache.get(("hipass_toast", 38), lambda: _make_hipass_badge(renderer, 38))
      im.paste(hp_ic, (icx - 19, icy - 19), hp_ic)
    else:
      d.ellipse((icx - 14, icy - 14, icx + 14, icy + 14), fill=toast_accent)
      if toast_accent == (16, 185, 129):
        glyph = "←" if lc_dir < 0 else "→"
      elif toast_accent == (37, 134, 255):
        glyph = "i"
      else:
        glyph = "!"
      renderer._text(d, (icx, icy), glyph, fill="#FFFFFF", size=19, bold=True, anchor="mm")
    txt_x0 = tx0 + (66 if is_hipass_toast else 60)
    if toast_sub:
      renderer._text(d, (txt_x0, ty0 + (21 if toast_replaces_bottom else 24)), toast_title, fill=fg_main, size=21, bold=True, anchor="lm")
      renderer._text(d, (txt_x0, ty0 + (44 if toast_replaces_bottom else 50)), toast_sub, fill=fg_muted, size=14, bold=False, anchor="lm")
    else:
      renderer._text(d, (txt_x0, (ty0 + ty1) // 2), toast_title, fill=fg_main, size=22, bold=True, anchor="lm")

  # 2i) Slim Lane Indicator Bar right above ETA pill (hidden only if bottom toast takes its slot)
  ego_cur = geo["ego_lane_cur"]
  ego_tot = geo["ego_lane_tot"]
  rec_lanes = set(getattr(st, "tmap_rec_lanes", None) or ())
  if not toast_replaces_bottom and ego_tot >= 2 and 1 <= ego_cur <= ego_tot:
    seg_cnt = min(ego_tot, 6)
    seg_w, seg_gap = 18, 4
    bar_w = seg_cnt * seg_w + (seg_cnt - 1) * seg_gap
    lbl_s = f"{ego_cur}차로 / {ego_tot}"
    total_w = bar_w + 12 + len(lbl_s) * 10
    lx0 = int(960 - total_w * 0.5)
    ly_m = 393
    for idx_l in range(1, seg_cnt + 1):
      sx0 = lx0 + (idx_l - 1) * (seg_w + seg_gap)
      is_me = (idx_l == ego_cur)
      is_rec = (idx_l in rec_lanes)
      c_seg = (42, 146, 255) if is_me else ((52, 211, 153) if is_rec else ((48, 56, 68) if is_dark else (186, 198, 214)))
      d.rounded_rectangle((sx0, ly_m - 4, sx0 + seg_w, ly_m + 4), radius=3, fill=c_seg)
    renderer._text(d, (lx0 + bar_w + 10, ly_m), lbl_s, fill=fg_sub, size=14, bold=True, anchor="lm")

  # 2j) Bottom ETA & Multi-color Traffic Progress Pill (yields cleanly to alert toast when TBT is on top!)
  rem_dist_m = int(getattr(st, "route_remain_dist_m", 0) or 0)
  rem_time_s = int(getattr(st, "route_remain_time_s", 0) or 0)
  if rem_dist_m <= 0 and tbt_active and tbt_dist > 0:
    rem_dist_m = max(tbt_dist + max(0, tbt_next_dist), tbt_dist)
    rem_time_s = max(60, int(round(rem_dist_m / max(7.0, v_kph / 3.6 if v_kph > 20.0 else 11.0))))

  if rem_dist_m > 0 and not toast_replaces_bottom:
    ex0, ey0, ex1, ey1 = 766, 406, 1154, 456
    _draw_alpha_pill(im, (ex0, ey0, ex1, ey1), radius=15, fill=pill_bg, outline=pill_border)
    eta_dt = datetime.now() + timedelta(seconds=max(60, rem_time_s))
    eta_str = eta_dt.strftime("%H:%M")
    rem_min = max(1, int(round(rem_time_s / 60.0)))
    rd_num, rd_unit = _fmt_dist(rem_dist_m)
    renderer._text(d, (ex0 + 24, ey0 + 20), "도착", fill=fg_muted, size=15, bold=False, anchor="lm")
    renderer._text(d, (ex0 + 62, ey0 + 19), eta_str, fill=fg_main, size=22, bold=True, anchor="lm")
    renderer._text(d, (ex0 + 132, ey0 + 20), f"({rem_min}분)", fill=fg_muted, size=15, bold=False, anchor="lm")
    d.line((ex0 + 216, ey0 + 11, ex0 + 216, ey0 + 28), fill=(52, 60, 72), width=1)
    renderer._text(d, (ex0 + 234, ey0 + 19), f"{rd_num} {rd_unit}", fill=fg_main, size=21, bold=True, anchor="lm")

    # Multi-color traffic progress bar (white cursor + amber/emerald/red traffic segments!)
    bx0, bx1, by_m = ex0 + 22, ex1 - 22, ey1 - 11
    bw = bx1 - bx0
    segs = getattr(st, "route_traffic_segments", None) or [(0.62, "amber"), (0.24, "green"), (0.14, "red")]
    cur_x = bx0 + 8
    col_map = {"green": (34, 197, 94), "amber": (245, 158, 11), "red": (239, 68, 68), "blue": (59, 130, 246)}
    for frac, cname in segs:
      sw = max(6, int(round((bw - 8) * _clamp(frac, 0.0, 1.0))))
      nx = min(bx1, cur_x + sw)
      d.rounded_rectangle((cur_x, by_m - 3, nx, by_m + 3), radius=3, fill=col_map.get(cname, (245, 158, 11)))
      cur_x = nx
    d.ellipse((bx0 - 1, by_m - 5, bx0 + 9, by_m + 5), fill=(255, 255, 255))
  elif not toast_replaces_bottom:
    # Quiet minimal road-name footer when no destination is set (never overlaps bottom toast!)
    rname = str(getattr(st, "road_name", "") or "").strip()
    if rname:
      renderer._text(d, (960, 434), rname[:20], fill=fg_muted, size=17, bold=False, anchor="mm")

  # ------------------------------------------------------------------
  # 3. LEFT ZONE (x = 0 .. 528) — Speed, Controls, ROUTE, 0-200 Gauge, 4-Bar Gap, Contextual Safety
  # ------------------------------------------------------------------
  safety_warn = _resolve_safety_warning(st, stock_backup_enabled, camera_tsr_enabled)
  has_warn_slot = safety_warn is not None
  left_cx = 198 if has_warn_slot else 234
  bar_x0 = 30 if has_warn_slot else 44
  bar_x1 = 368 if has_warn_slot else 420
  bar_w = bar_x1 - bar_x0

  # Hero Speed (crisp modern white numerals matching "35" in reference image) + Framed Vertical P R N D Strip
  v_int = int(round(v_kph))
  gear_str = str(getattr(st, "gear", "") or "").upper()

  # Row 0 (Top-Left y=16..44): Sleek Smoked-Glass NDA / 순정내비 / E2E Micro-Chips
  navi_act_i = int(getattr(st, "navi_active", 0) or 0)
  is_nda2_f = bool(getattr(st, "is_nda2", False))
  stock_navi_on = bool(
    stock_backup_enabled
    and (
      bool(getattr(st, "adasis_available", False))
      or int(getattr(st, "car_nav_limit_kph", 0) or 0) > 0
      or navi_act_i == 3
    )
  )
  tsr_on = bool(camera_tsr_enabled and bool(getattr(st, "tsr_available", False)))
  is_e2e_f = bool(getattr(st, "is_e2e", False))
  prof_i = int(getattr(st, "atc_profile", 1) or 1)
  prof_ko = "여유" if prof_i == 0 else ("빠름" if prof_i >= 2 else "표준")

  def _draw_micro_chip(cx: int, cy: int, text: str, dot_rgb: tuple[int, int, int] | None, bd_rgba: tuple[int, int, int, int], active_txt: bool) -> int:
    fo_mc, _ = renderer._smart_font(text, 14, bold=True)
    try:
      tw_mc = int(math.ceil(d.textlength(text, font=fo_mc)))
    except Exception:
      tw_mc = len(text) * 10
    dot_pad = 14 if dot_rgb is not None else 0
    w_mc = tw_mc + 18 + dot_pad
    h_mc = 26
    bg_mc = (14, 18, 26, 224) if is_dark else (255, 255, 255, 236)
    _draw_alpha_pill(im, (cx, cy, cx + w_mc, cy + h_mc), radius=8, fill=bg_mc, outline=bd_rgba)
    tx_mc = cx + 9
    if dot_rgb is not None:
      d.ellipse((cx + 8, cy + h_mc // 2 - 3, cx + 14, cy + h_mc // 2 + 3), fill=dot_rgb)
      tx_mc += 13
    renderer._text(d, (tx_mc, cy + h_mc // 2), text, fill=(fg_main if active_txt else fg_muted), size=14, bold=True, anchor="lm")
    return w_mc

  chip_x = bar_x0
  if navi_act_i == 1:
    nda_lbl = "NDA2" if is_nda2_f else "NDA"
    chip_x += _draw_micro_chip(chip_x, 18, nda_lbl, (129, 140, 248), (74, 88, 152, 220) if is_dark else (165, 180, 252, 240), True) + 6
  elif navi_act_i == 2:
    nda_lbl = "HDA2" if is_nda2_f else "HDA"
    chip_x += _draw_micro_chip(chip_x, 18, nda_lbl, (129, 140, 248), (74, 88, 152, 220) if is_dark else (165, 180, 252, 240), True) + 6

  if stock_navi_on:
    chip_x += _draw_micro_chip(chip_x, 18, "순정내비", (56, 189, 248), (34, 98, 134, 220) if is_dark else (125, 211, 252, 240), True) + 6
  elif tsr_on and navi_act_i not in (1, 2):
    chip_x += _draw_micro_chip(chip_x, 18, "TSR", (45, 212, 191), (30, 96, 94, 220) if is_dark else (153, 246, 228, 240), True) + 6
  elif navi_act_i not in (1, 2):
    chip_x += _draw_micro_chip(chip_x, 18, "NAVI", None, pill_border, False) + 6

  e2e_lbl = f"{'E2E' if is_e2e_f else '차선'} · {prof_ko}"
  chip_x += _draw_micro_chip(chip_x, 18, e2e_lbl, (34, 197, 94) if is_e2e_f else (148, 163, 184), (28, 84, 64, 220) if is_dark else (134, 239, 172, 240), True) + 6

  # Clean real-sensor '터널' status badge (EV4 ADASIS 0x364 tunnel_exist) — replaces fake 3D hoops!
  in_tunnel_chip = bool(getattr(st, "adasis_tunnel_active", False))
  if in_tunnel_chip:
    tun_txt = "터널"
    fo_tn, _ = renderer._smart_font(tun_txt, 14, bold=True)
    try:
      tw_tn = int(math.ceil(d.textlength(tun_txt, font=fo_tn)))
    except Exception:
      tw_tn = 28
    w_tn = tw_tn + 34
    h_tn = 26
    tun_bg = (42, 28, 8, 230) if is_dark else (255, 251, 235, 244)
    tun_bd = (245, 158, 11, 230) if is_dark else (217, 119, 6, 235)
    _draw_alpha_pill(im, (chip_x, 18, chip_x + w_tn, 18 + h_tn), radius=8, fill=tun_bg, outline=tun_bd)
    ic_tun = cache.get(("ic_tun_chip", is_dark), lambda: _make_tunnel_mini_icon(15, is_dark))
    im.paste(ic_tun, (chip_x + 7, 18 + (h_tn - 15) // 2), ic_tun)
    renderer._text(d, (chip_x + 25, 18 + h_tn // 2), tun_txt, fill=("#FBBF24" if is_dark else "#B45309"), size=14, bold=True, anchor="lm")
    chip_x += w_tn + 6

  # Dedicated highway Bus-Only Lane chip (strictly separate from Hi-Pass tollgates!)
  bus_lane_chip = bool(
    not resolve_hipass_lane_status(st)["active"]
    and (
      bool(getattr(st, "bus_lane_zone", False))
      or (geo["ego_lane_cur"] == 1 and (bool(getattr(st, "lane_left_blue", False)) or bool(getattr(st, "lane_right_blue", False))))
    )
  )
  if bus_lane_chip and chip_x <= 390:
    chip_x += _draw_micro_chip(
      chip_x, 18, "버스전용",
      (59, 130, 246),
      (37, 99, 235, 225) if is_dark else (96, 165, 250, 240),
      True,
    ) + 6

  if gear_str in ("P", "R", "N", "D"):
    gx_prnd = bar_x0 + 13
    for g_idx, g_ch in enumerate(("P", "R", "N", "D")):
      gy_ch = 84 + g_idx * 28
      is_g_cur = (g_ch == gear_str)
      if is_g_cur:
        g_fg = "#22C55E" if g_ch == "D" else ("#F59E0B" if g_ch in ("P", "R") else fg_main)
        g_fill = ((10, 42, 30, 230) if g_ch == "D" else ((48, 32, 8, 230) if g_ch in ("P", "R") else (28, 34, 46, 230))) if is_dark else (255, 255, 255, 242)
        g_bd = (34, 197, 94, 230) if g_ch == "D" else ((245, 158, 11, 230) if g_ch in ("P", "R") else (148, 163, 184, 220))
        _draw_alpha_pill(im, (gx_prnd - 13, gy_ch - 12, gx_prnd + 13, gy_ch + 12), radius=6, fill=g_fill, outline=g_bd)
        renderer._text(d, (gx_prnd, gy_ch), g_ch, fill=g_fg, size=17, bold=True, anchor="mm")
      else:
        renderer._text(d, (gx_prnd, gy_ch), g_ch, fill=("#3B4758" if is_dark else "#CBD5E1"), size=13, bold=False, anchor="mm")

  renderer._text(d, (left_cx, 132), f"{v_int}", fill=fg_main, size=146, bold=False, anchor="mm")
  if autohold:
    renderer._text(d, (left_cx + 84, 190), "HOLD", fill="#22C55E", size=20, bold=True, anchor="lm")

  # Resolve 4-wheel TPMS (CAN + OBD fallback) & 12V aux status
  obd_tpms_map: dict[str, dict[str, Any]] = {}
  for w_entry in (getattr(st, "batt_obd_tpms", None) or ()):
    if isinstance(w_entry, dict):
      pk = str(w_entry.get("pos") or "").upper()
      if pk in ("FL", "FR", "RL", "RR"):
        obd_tpms_map[pk] = w_entry

  def _tpms_val(attr: str, pos_k: str) -> float:
    v = _f(getattr(st, attr, 0.0), 0.0)
    if v > 0.5:
      return v
    e = obd_tpms_map.get(pos_k)
    if e:
      pv = _f(e.get("psi", 0.0), 0.0)
      if 0.5 < pv <= 80.0:
        return pv
    return 0.0

  tp_fl = _tpms_val("tpms_fl", "FL")
  tp_fr = _tpms_val("tpms_fr", "FR")
  tp_rl = _tpms_val("tpms_rl", "RL")
  tp_rr = _tpms_val("tpms_rr", "RR")
  tpms_any = bool(getattr(st, "tpms_enabled", False) or any(v > 0.5 for v in (tp_fl, tp_fr, tp_rl, tp_rr)))
  tpms_valid_low = [v for v in (tp_fl, tp_fr, tp_rl, tp_rr) if 1.0 <= v < 31.0]
  tpms_low = bool(tpms_valid_low)
  aux_12v = getattr(st, "aux_12v", None)
  aux_12v_f = _f(aux_12v, 0.0) if aux_12v is not None else 0.0
  low_12v = (1.0 <= aux_12v_f < 12.2)
  if (tpms_low or low_12v) and (not show_telemetry_dock or chip_x <= 340):
    warn_parts = []
    if tpms_low:
      warn_parts.append(f"TPMS {int(round(min(tpms_valid_low)))}")
    if low_12v:
      warn_parts.append(f"12V {aux_12v_f:.1f}V")
    wx0 = max(chip_x + 2, bar_x0) if show_telemetry_dock else bar_x0
    warn_str = " · ".join(warn_parts)
    fo_wp, _ = renderer._smart_font(warn_str, 13, bold=True)
    try:
      tw_wp = int(math.ceil(d.textlength(warn_str, font=fo_wp)))
    except Exception:
      tw_wp = len(warn_str) * 8
    avail_w = 516 - wx0
    if avail_w >= 86:
      if tw_wp + 18 > avail_w:
        warn_str = "TPMS/12V" if (tpms_low and low_12v) else warn_parts[0]
        tw_wp = min(avail_w - 14, len(warn_str) * 8)
      wx1 = min(516, wx0 + max(86, tw_wp + 18))
      _draw_alpha_pill(im, (wx0, 18, wx1, 44), radius=8, fill=(127, 29, 29, 226), outline=(239, 68, 68, 235))
      renderer._text(d, ((wx0 + wx1) // 2, 31), warn_str, fill="#FEE2E2", size=13, bold=True, anchor="mm")

  # Row 2: [EV4 Steering Wheel Icon] [SCC Cruise Dial Icon] [Set Speed 110] [Optional Orange ROUTE 52]
  ctrl_y = 248
  ic_steer = cache.get(("ic_ctrl", "steer", lat_active, steer_ovr, theme), lambda: _make_control_icon("steer", lat_active, theme, override=steer_ovr))
  ic_acc = cache.get(("ic_ctrl", "acc", long_active, theme), lambda: _make_control_icon("acc", long_active, theme))
  has_route = eff_route_kph >= 10.0
  row_x = bar_x0 + (6 if has_route else 26)
  im.paste(ic_steer, (row_x, ctrl_y - 16), ic_steer)
  im.paste(ic_acc, (row_x + 42, ctrl_y - 16), ic_acc)

  set_txt = f"{int(round(set_kph))}" if set_kph > 0.5 else "--"
  set_col = ("#F1F5F9" if is_dark else "#0F172A") if (enabled or long_active) else fg_muted
  renderer._text(d, (row_x + 94, ctrl_y), set_txt, fill=set_col, size=50, bold=False, anchor="lm")

  if has_route:
    rx_c = bar_x1 - 36
    renderer._text(d, (rx_c, ctrl_y - 14), f"{int(round(eff_route_kph))}", fill=fg_main, size=36, bold=False, anchor="mm")
    d.rounded_rectangle((rx_c - 30, ctrl_y + 8, rx_c + 30, ctrl_y + 28), radius=6, fill=(245, 158, 11))
    renderer._text(d, (rx_c, ctrl_y + 18), "ROUTE", fill="#09090B", size=12, bold=True, anchor="mm")

  # Row 3: 0-200 Linear Speed Bar + Set-Speed Vertical Marker Tick (OLED specular tip polish!)
  gy = 304
  track_col = (34, 40, 50) if is_dark else (203, 213, 225)
  track_rim = (52, 60, 74) if is_dark else (182, 194, 210)
  fill_col = (241, 245, 249) if is_dark else (15, 23, 42)
  d.rounded_rectangle((bar_x0, gy - 3, bar_x1, gy + 3), radius=3, fill=track_col, outline=track_rim, width=1)
  v_px = int(round(bar_w * _clamp(v_kph / 200.0, 0.0, 1.0)))
  if v_px >= 4:
    d.rounded_rectangle((bar_x0, gy - 3, bar_x0 + v_px, gy + 3), radius=3, fill=fill_col)
    if is_dark:
      d.ellipse((bar_x0 + v_px - 3, gy - 3, bar_x0 + v_px + 3, gy + 3), fill=(255, 255, 255))
  # Crisp vertical white set-speed marker tick on the 0-200 bar
  if set_kph > 0.5:
    sx_tick = bar_x0 + int(round(bar_w * _clamp(set_kph / 200.0, 0.0, 1.0)))
    d.rounded_rectangle((sx_tick - 2, gy - 11, sx_tick + 2, gy + 11), radius=2, fill=fill_col)
  if has_route:
    rx_tick = bar_x0 + int(round(bar_w * _clamp(eff_route_kph / 200.0, 0.0, 1.0)))
    d.ellipse((rx_tick - 4, gy - 4, rx_tick + 4, gy + 4), fill=(245, 158, 11))

  for spd_mark in (0, 50, 100, 150, 200):
    mx = bar_x0 + int(round(bar_w * (spd_mark / 200.0)))
    anc = "lm" if spd_mark == 0 else ("rm" if spd_mark == 200 else "mm")
    renderer._text(d, (mx, gy + 17), str(spd_mark), fill=fg_muted, size=13, bold=False, anchor=anc)

  # Row 4: 4-Segment Gap Distance Pill Bars + crisp GAP stage & live time-gap readout
  gap_y = 356
  gap_sp = 10
  seg_w = (bar_w - 3 * gap_sp) // 4
  gap_on_col = (241, 245, 249) if (enabled or long_active) else (100, 116, 139)
  if not is_dark and (enabled or long_active):
    gap_on_col = (15, 23, 42)
  gap_off_col = (34, 40, 50) if is_dark else (203, 213, 225)
  for gi in range(4):
    gx0 = bar_x0 + gi * (seg_w + gap_sp)
    d.rounded_rectangle((gx0, gap_y - 6, gx0 + seg_w, gap_y + 6), radius=5, fill=gap_on_col if gi < gap_bars else gap_off_col)

  tg_left = getattr(st, "time_gap_s", None)
  tg_left_v = _f(tg_left, -1.0) if tg_left is not None else ((_f(getattr(st, "lead_d_rel", 0.0)) / max(1.0, v_kph / 3.6)) if (bool(getattr(st, "lead_present", False)) and v_kph > 12.0) else -1.0)
  gap_lbl_l = f"차간 {gap_bars}단계"
  renderer._text(d, (bar_x0, gap_y + 19), gap_lbl_l, fill=fg_muted, size=14, bold=False, anchor="lm")
  if 0.2 <= tg_left_v <= 9.9:
    tg_col = "#EF4444" if tg_left_v < 1.05 else ("#F59E0B" if tg_left_v < 1.45 else ("#38BDF8" if is_dark else "#0284C7"))
    renderer._text(d, (bar_x1, gap_y + 19), f"GAP {tg_left_v:.1f}s", fill=tg_col, size=15, bold=True, anchor="rm")
  elif atc_gap_seek in ("yield", "advance"):
    gs_txt = "GAP 감속 대기" if atc_gap_seek == "yield" else "GAP 가속 진입"
    renderer._text(d, (bar_x1, gap_y + 19), gs_txt, fill="#F59E0B", size=14, bold=True, anchor="rm")

  # Row 5: Ultra-slim Tesla-style 4px EV4 REGEN <-> POWER Hairline Bar + quiet Mode/kW micro-footer
  py_bar = 412
  p_mid = (bar_x0 + bar_x1) // 2
  p_half = bar_w // 2
  kw_raw = getattr(st, "batt_power_kw", None)
  kw_valid = (kw_raw is not None and math.isfinite(_f(kw_raw, float("nan"))))
  kw_val = _f(kw_raw, 0.0) if kw_valid else 0.0
  if kw_valid:
    pwr_norm = _clamp((kw_val / 115.0) if kw_val >= 0.0 else (kw_val / 70.0), -1.0, 1.0)
  else:
    pwr_norm = _clamp(_f(getattr(st, "a_ego", 0.0)) / 2.6, -1.0, 1.0)
  d.rounded_rectangle((bar_x0, py_bar - 2, bar_x1, py_bar + 2), radius=2, fill=track_col)
  p_fill_px = int(round(abs(pwr_norm) * (p_half - 2)))
  if p_fill_px >= 3:
    if pwr_norm < 0.0:
      d.rounded_rectangle((p_mid - p_fill_px, py_bar - 2, p_mid, py_bar + 2), radius=2, fill=(24, 220, 150) if is_dark else (5, 150, 105))
    else:
      p_col = ((245, 158, 11) if pwr_norm > 0.72 else (56, 189, 248)) if is_dark else ((217, 119, 6) if pwr_norm > 0.72 else (29, 99, 237))
      d.rounded_rectangle((p_mid, py_bar - 2, p_mid + p_fill_px, py_bar + 2), radius=2, fill=p_col)
  d.line((p_mid, py_bar - 4, p_mid, py_bar + 4), fill=(100, 116, 139), width=1)

  # Subtle single-line EV4 power & SCC readout beneath hairline bar (NDA/순정내비/E2E are now crisp top-left chips!)
  scc_bus_i = int(getattr(st, "scc_bus", 0) or 0)
  scc_tag = f"SCC{scc_bus_i}" if scc_bus_i > 0 else "SCC"
  renderer._text(d, (bar_x0, 430), f"REGEN · {scc_tag}", fill=fg_muted, size=12, bold=False, anchor="lm")
  if kw_valid and abs(kw_val) >= 0.3:
    kw_txt = f"회생 {kw_val:.1f} kW" if kw_val < 0.0 else f"+{kw_val:.1f} kW"
    kw_col = ("#18DC96" if is_dark else "#059669") if kw_val < 0.0 else (("#38BDF8" if is_dark else "#0284C7") if pwr_norm <= 0.72 else "#F59E0B")
    renderer._text(d, (bar_x1, 430), kw_txt, fill=kw_col, size=13, bold=True, anchor="rm")
  else:
    renderer._text(d, (bar_x1, 430), "POWER", fill=fg_muted, size=12, bold=False, anchor="rm")

  # Contextual Safety / Speed Camera Slot (x = 384 .. 518 — hidden completely when clear!)
  if safety_warn is not None:
    wcx = 452
    wk = safety_warn["kind"]
    if wk == "cam":
      sign = renderer._make_speed_cam_sign(int(safety_warn["limit"]), size=82)
    elif wk == "hipass":
      sign = cache.get(("hipass_sign", 82), lambda: _make_hipass_badge(renderer, 82))
    elif wk in ("bump", "icy", "fog", "school"):
      sign = cache.get(("kr_sign", wk, 82), lambda k_=wk: _make_korean_safety_sign(renderer, k_, 82))
    else:
      sign = cache.get(("warn_tri", 82), lambda: _make_warn_triangle_sign(82))
    im.paste(sign, (wcx - 41, 132), sign)
    wd = int(safety_warn.get("dist_m", 0) or 0)
    if wd > 0:
      dn, du = _fmt_dist(wd)
      renderer._text(d, (wcx, 242), f"{dn}{du}", fill=fg_main, size=26, bold=True, anchor="mm")
    renderer._text(d, (wcx, 272 if wd > 0 else 246), str(safety_warn["sub"]), fill=safety_warn["warn_col"], size=16, bold=True, anchor="mm")
    # Compact countdown bar
    wbx0, wbx1, wby = wcx - 46, wcx + 46, 298 if wd > 0 else 272
    d.rounded_rectangle((wbx0, wby - 3, wbx1, wby + 3), radius=3, fill=track_col)
    wf = max(6, int(round((wbx1 - wbx0) * float(safety_warn.get("frac", 0.5)))))
    wrgb = (239, 68, 68) if safety_warn["warn_col"] == "#EF4444" else ((56, 189, 248) if safety_warn["warn_col"] == "#38BDF8" else (245, 158, 11))
    d.rounded_rectangle((wbx0, wby - 3, wbx0 + wf, wby + 3), radius=3, fill=wrgb)

  # ------------------------------------------------------------------
  # 4. RIGHT ZONE TOP STATUS BAR (minimap already rendered seamlessly below ambient glow!)
  # ------------------------------------------------------------------
  sy_top = 36
  soc = getattr(st, "batt_soc_pct", None)
  soc_val = _f(soc, -1.0) if soc is not None else -1.0
  out_c = getattr(st, "batt_obd_hvac_outdoor_c", None)
  now_hm = datetime.now().strftime("%H:%M")

  # Exact textlength-measured right-aligned status bar: [Batt 78%] | [Temp -4.0°C] | [11:51]
  def _tw(txt: str, sz: int) -> int:
    fo, _ = renderer._smart_font(txt, sz, bold=False)
    try:
      return int(math.ceil(d.textlength(txt, font=fo)))
    except Exception:
      return len(txt) * int(sz * 0.58)

  sep_col = (52, 60, 72) if is_dark else (186, 198, 214)
  rx_cur = 1888
  renderer._text(d, (rx_cur, sy_top), now_hm, fill=fg_main, size=27, bold=False, anchor="rm")
  rx_cur -= (_tw(now_hm, 27) + 18)
  d.line((rx_cur, sy_top - 10, rx_cur, sy_top + 10), fill=sep_col, width=1)
  rx_cur -= 18

  if out_c is not None and math.isfinite(_f(out_c, float("nan"))):
    t_str = f"{_f(out_c):.1f}°C"
  else:
    t_str = f"{int(round(_f(getattr(st, 'max_temp_c', 0.0))))}°C" if _f(getattr(st, "max_temp_c", 0.0)) > 1.0 else "--°C"
  renderer._text(d, (rx_cur, sy_top), t_str, fill=fg_sub, size=25, bold=False, anchor="rm")
  rx_cur -= (_tw(t_str, 25) + 28)
  ic_tmp = cache.get(("st_tmp", theme), lambda: _make_mini_status_icon("temp", theme))
  im.paste(ic_tmp, (rx_cur, sy_top - 11), ic_tmp)
  rx_cur -= 16
  d.line((rx_cur, sy_top - 10, rx_cur, sy_top + 10), fill=sep_col, width=1)
  rx_cur -= 18

  dte_km = int(round(_f(getattr(st, "batt_dte_km", 0.0))))
  if dte_km > 0:
    dte_str = f"{dte_km}km"
    renderer._text(d, (rx_cur, sy_top + 1), dte_str, fill=fg_muted, size=19, bold=False, anchor="rm")
    rx_cur -= (_tw(dte_str, 19) + 10)

  soc_str = f"{int(round(soc_val))}%" if soc_val >= 0.0 else "--%"
  renderer._text(d, (rx_cur, sy_top), soc_str, fill=fg_main, size=25, bold=False, anchor="rm")
  rx_cur -= (_tw(soc_str, 25) + 28)
  ic_bat = cache.get(("st_bat", theme, int(round(max(0.0, soc_val) / 5.0))), lambda: _make_mini_status_icon("batt", theme, max(0.0, soc_val)))
  im.paste(ic_bat, (rx_cur, sy_top - 11), ic_bat)

  # 4b. RIGHT ZONE BOTTOM TELEMETRY DOCK (y = 394 .. 450): 4-Wheel EV4 TPMS + Comma 4 CPU / Temp / RAM / 12V!
  c4_temp = _f(getattr(st, "max_temp_c", 0.0), 0.0)
  c4_cpu = _f(getattr(st, "cpu_pct", 0.0), 0.0)
  c4_mem = _f(getattr(st, "mem_pct", 0.0), 0.0)
  if show_telemetry_dock:
    dk_y0, dk_y1 = 394, 450
    dk_bg = (10, 14, 20, 224) if is_dark else (255, 255, 255, 236)
    dk_bd = (36, 44, 58, 225) if is_dark else (203, 213, 225, 240)

    # Capsule 1: Compact 4-Wheel EV4 TPMS (x = 1404 .. 1648)
    tx0, tx1 = 1404, 1648
    tp_bd = (239, 68, 68, 235) if tpms_low else dk_bd
    tp_bg = ((56, 14, 18, 232) if is_dark else (254, 242, 242, 244)) if tpms_low else dk_bg
    _draw_alpha_pill(im, (tx0, dk_y0, tx1, dk_y1), radius=12, fill=tp_bg, outline=tp_bd)

    # Mini 4-wheel EV4 chassis glyph right in center of TPMS capsule
    gcx, gcy = (tx0 + tx1) // 2, (dk_y0 + dk_y1) // 2
    ch_col = (72, 84, 102) if is_dark else (148, 163, 184)
    d.rounded_rectangle((gcx - 8, gcy - 16, gcx + 8, gcy + 16), radius=5, outline=ch_col, width=1)
    wheel_specs = (
      (gcx - 11, gcy - 11, tp_fl, "FL", gcx - 22, dk_y0 + 16, "rm"),
      (gcx + 11, gcy - 11, tp_fr, "FR", gcx + 22, dk_y0 + 16, "lm"),
      (gcx - 11, gcy + 11, tp_rl, "RL", gcx - 22, dk_y0 + 40, "rm"),
      (gcx + 11, gcy + 11, tp_rr, "RR", gcx + 22, dk_y0 + 40, "lm"),
    )
    show_tp_nums = bool(tpms_always or tpms_low)
    for wx, wy, psi_v, wlbl, lx_w, ly_w, anc_w in wheel_specs:
      is_w_low = (1.0 <= psi_v < 31.0)
      w_rgb = (239, 68, 68) if is_w_low else ((34, 197, 94) if (tpms_any and psi_v > 0.5) else (82, 94, 112))
      d.rounded_rectangle((wx - 2, wy - 5, wx + 2, wy + 5), radius=1, fill=w_rgb)
      if show_tp_nums:
        p_txt = f"{int(round(psi_v))}" if (tpms_any and psi_v > 0.5) else "--"
        p_col = "#F87171" if (is_w_low and is_dark) else ("#DC2626" if is_w_low else (fg_main if psi_v > 0.5 else fg_muted))
        if anc_w == "rm":
          renderer._text(d, (lx_w, ly_w), p_txt, fill=p_col, size=17, bold=True, anchor="rm")
          renderer._text(d, (tx0 + 14, ly_w), wlbl, fill=fg_muted, size=12, bold=True, anchor="lm")
        else:
          renderer._text(d, (lx_w, ly_w), p_txt, fill=p_col, size=17, bold=True, anchor="lm")
          renderer._text(d, (tx1 - 14, ly_w), wlbl, fill=fg_muted, size=12, bold=True, anchor="rm")
      else:
        if anc_w == "rm":
          renderer._text(d, (tx0 + 26, ly_w), f"{wlbl} OK" if tpms_any else f"{wlbl} --", fill=fg_muted, size=12, bold=True, anchor="lm")
        else:
          renderer._text(d, (tx1 - 26, ly_w), f"{wlbl} OK" if tpms_any else f"{wlbl} --", fill=fg_muted, size=12, bold=True, anchor="rm")

    # Capsule 2: Comma 4 Hardware Telemetry — CPU · Temp · RAM · 12V (x = 1658 .. 1904)
    hx0, hx1 = 1658, 1904
    c4_hot_red = (c4_temp >= 78.0)
    c4_hot_amb = (68.0 <= c4_temp < 78.0)
    hw_bd = (239, 68, 68, 235) if (c4_hot_red or low_12v) else ((245, 158, 11, 225) if c4_hot_amb else dk_bd)
    hw_bg = ((56, 14, 18, 232) if is_dark else (254, 242, 242, 244)) if (c4_hot_red or low_12v) else dk_bg
    _draw_alpha_pill(im, (hx0, dk_y0, hx1, dk_y1), radius=12, fill=hw_bg, outline=hw_bd)

    h_mid = (hx0 + hx1) // 2
    d.line((h_mid, dk_y0 + 10, h_mid, dk_y1 - 10), fill=sep_col, width=1)
    r1_y, r2_y = dk_y0 + 16, dk_y0 + 40

    # Top-Left: CPU %
    cpu_str = f"{int(round(c4_cpu))}%" if c4_cpu > 0.5 else "--%"
    cpu_col = "#EF4444" if c4_cpu >= 90.0 else ("#F59E0B" if c4_cpu >= 75.0 else fg_main)
    renderer._text(d, (hx0 + 12, r1_y), "CPU", fill=fg_muted, size=11, bold=True, anchor="lm")
    renderer._text(d, (h_mid - 10, r1_y), cpu_str, fill=cpu_col, size=16, bold=True, anchor="rm")

    # Top-Right: Comma 4 Temp °C
    tmp_str = f"{int(round(c4_temp))}°C" if c4_temp > 1.0 else "--°C"
    tmp_col = "#EF4444" if c4_hot_red else ("#F59E0B" if c4_hot_amb else ("#38BDF8" if is_dark else "#0284C7"))
    renderer._text(d, (h_mid + 10, r1_y), "C4", fill=fg_muted, size=11, bold=True, anchor="lm")
    renderer._text(d, (hx1 - 12, r1_y), tmp_str, fill=tmp_col, size=16, bold=True, anchor="rm")

    # Bot-Left: RAM %
    mem_str = f"{int(round(c4_mem))}%" if c4_mem > 0.5 else "--%"
    mem_col = "#F59E0B" if c4_mem >= 82.0 else fg_sub
    renderer._text(d, (hx0 + 12, r2_y), "RAM", fill=fg_muted, size=11, bold=True, anchor="lm")
    renderer._text(d, (h_mid - 10, r2_y), mem_str, fill=mem_col, size=15, bold=True, anchor="rm")

    # Bot-Right: 12V Aux Battery
    v12_str = f"{aux_12v_f:.1f}V" if aux_12v_f > 5.0 else "--V"
    v12_col = "#EF4444" if low_12v else ("#F59E0B" if (5.0 < aux_12v_f < 12.6) else ("#34D399" if (aux_12v_f >= 12.6 and is_dark) else fg_sub))
    renderer._text(d, (h_mid + 10, r2_y), "12V", fill=fg_muted, size=11, bold=True, anchor="lm")
    renderer._text(d, (hx1 - 12, r2_y), v12_str, fill=v12_col, size=15, bold=True, anchor="rm")

  # ------------------------------------------------------------------
  # 5. Dirty-zone keys for TURZX USB 62% fast partial portrait rotation!
  # ------------------------------------------------------------------
  left_key = (
    "ffsd", theme, v_int, int(round(set_kph)), int(round(eff_route_kph)),
    gear_str, enabled, lat_active, long_active, steer_ovr, autohold, gap_bars,
    round(tg_left_v, 1) if 0.2 <= tg_left_v <= 9.9 else -1.0,
    atc_gap_seek, int(round(kw_val)) if kw_valid else None,
    navi_act_i, is_nda2_f, stock_navi_on, tsr_on, is_e2e_f, prof_i, scc_bus_i, in_tunnel_chip, bus_lane_chip,
    bsd_l_sev, critical_alert, tpms_low, low_12v, show_telemetry_dock,
    (safety_warn["kind"], safety_warn.get("limit"), safety_warn.get("dist_m"), safety_warn.get("sub"), safety_warn.get("warn_col")) if safety_warn else None,
  )
  right_key = (
    "ffsd", theme, v_int, round(_f(getattr(st, "road_phase_m", 0.0)), 1),
    int(round(soc_val)), dte_km, t_str, now_hm,
    show_telemetry_dock, tpms_always,
    int(round(tp_fl)), int(round(tp_fr)), int(round(tp_rl)), int(round(tp_rr)),
    int(round(c4_cpu)), int(round(c4_temp)), int(round(c4_mem)), round(aux_12v_f, 1),
    bsd_r_sev, critical_alert, enabled, lat_active, steer_ovr,
    tbt_active, tbt_dir, int(round(tbt_dist / 10.0)),
    round(_f(getattr(st, "desired_curvature", 0.0)), 3),
    int(round(_f(getattr(st, "gps_lat", 0.0)) * 20000.0)) if gps_ok_flag(st) else 0,
    int(round(_f(getattr(st, "gps_lon", 0.0)) * 20000.0)) if gps_ok_flag(st) else 0,
    round(_f(getattr(st, "gps_heading_deg", 0.0)) / 3.0) if gps_ok_flag(st) else 0,
    len(getattr(st, "route_coords", None) or ()),
    len(getattr(st, "osm_roads", None) or ()),
    len(getattr(st, "osm_buildings", None) or ()),
    len(getattr(st, "osm_labels", None) or ()),
  )
  renderer.last_p1_zone_keys = (left_key, right_key)
  return im


def gps_ok_flag(st: Any) -> bool:
  return bool(getattr(st, "gps_valid", False)) and abs(_f(getattr(st, "gps_lat", 0.0))) > 1.0


def _draw_alpha_pill(
  im: Image.Image,
  box: tuple[int, int, int, int],
  *,
  radius: int,
  fill: tuple[int, int, int, int],
  outline: tuple[int, int, int, int],
) -> None:
  x0, y0, x1, y1 = box
  w, h = max(2, x1 - x0), max(2, y1 - y0)
  # Automatic subtle 4px elevation shadow on bright daylight cards (Apple CarPlay / Genesis day feel!)
  is_light_card = (fill[0] >= 220 and fill[1] >= 220 and fill[2] >= 220 and w >= 72 and h >= 28)
  if is_light_card:
    pad = 8
    sh = Image.new("RGBA", (w + pad * 2, h + pad * 2), (0, 0, 0, 0))
    ImageDraw.Draw(sh).rounded_rectangle(
      (pad, pad + 3, pad + w - 1, pad + h + 2),
      radius=radius,
      fill=(15, 23, 42, 34),
    )
    sh = sh.filter(ImageFilter.GaussianBlur(4))
    im.paste(sh, (x0 - pad, y0 - pad), sh)
  ov = Image.new("RGBA", (w, h), (0, 0, 0, 0))
  ImageDraw.Draw(ov).rounded_rectangle((0, 0, w - 1, h - 1), radius=radius, fill=fill, outline=outline, width=1)
  im.paste(ov, (x0, y0), ov)


def _build_stage_feather(fw: int, h: int, bg_rgb: tuple[int, int, int]) -> tuple[Image.Image, Image.Image]:
  left_f = Image.new("RGBA", (fw, h), (0, 0, 0, 0))
  right_f = Image.new("RGBA", (fw, h), (0, 0, 0, 0))
  ld, rd = ImageDraw.Draw(left_f), ImageDraw.Draw(right_f)
  r, g, b = bg_rgb
  for x in range(fw):
    u = 1.0 - (x / max(1, fw - 1))
    a = int(255 * (u ** 1.65))
    ld.line((x, 0, x, h), fill=(r, g, b, a))
    rd.line((fw - 1 - x, 0, fw - 1 - x, h), fill=(r, g, b, a))
  return left_f, right_f


def _build_ego_shadow(w: int, h: int) -> Image.Image:
  im = Image.new("RGBA", (w, h), (0, 0, 0, 0))
  ImageDraw.Draw(im).ellipse((6, 6, w - 6, h - 6), fill=(0, 0, 0, 175))
  return im.filter(ImageFilter.GaussianBlur(7))


FFSD_DIAG_LOG_PATH = "/data/media/0/ffsd_diag_log.jsonl"


class FfsdBlackboxLogger:
  """Ultra-lightweight event-only 500-line ring-buffer diagnostic logger for real-car comma 4 drives.

  Zero disk I/O during steady cruising: logs ONLY on state transitions or diagnostic events
  (GPS lock <-> tunnel DR transitions, snap spikes >= 10 m, Hi-Pass tollgate passes with raw
  TMAP `etc_info` hex bits, and highway bus-only lane entries).
  """

  def __init__(self, log_path: str | None = None, *, max_lines: int = 500, mem_cap: int = 25) -> None:
    self.log_path = log_path if log_path is not None else FFSD_DIAG_LOG_PATH
    self._max_lines = max(50, int(max_lines))
    self._mem_cap = max(5, int(mem_cap))
    self._mem: list[dict[str, Any]] = []
    self._write_count = 0
    self._last_gps_mode = ""
    self._last_hp_key = ""
    self._last_bus_on = False
    self._last_spike_mono = -999.0
    self._disk_enabled = bool(self.log_path and (os.path.isdir(os.path.dirname(self.log_path) or ".")))

  def _emit(self, kind: str, msg: str, data: dict[str, Any]) -> None:
    entry = {
      "ts": datetime.now().strftime("%H:%M:%S"),
      "wall": round(time.time(), 1),
      "kind": kind,
      "msg": msg,
      "data": data,
    }
    self._mem.append(entry)
    if len(self._mem) > self._mem_cap:
      del self._mem[:-self._mem_cap]
    if not self._disk_enabled:
      return
    try:
      with open(self.log_path, "a", encoding="utf-8") as f:
        f.write(json.dumps(entry, ensure_ascii=False, separators=(",", ":")) + "\n")
      self._write_count += 1
      # Periodically trim to keep ring buffer strictly <= max_lines
      if self._write_count % 50 == 0:
        self._trim_file()
    except Exception:
      pass

  def _trim_file(self) -> None:
    try:
      with open(self.log_path, "r", encoding="utf-8") as f:
        lines = f.readlines()
      if len(lines) > self._max_lines:
        tmp = f"{self.log_path}.tmp"
        with open(tmp, "w", encoding="utf-8") as f:
          f.writelines(lines[-self._max_lines:])
        os.replace(tmp, self.log_path)
    except Exception:
      pass

  def observe(self, st: Any, now_mono: float) -> None:
    # 1) 5-Stage GPS Matcher mode transitions (e.g. gps_lock <-> dr_tunnel <-> dr_interp)
    g_mode = str(getattr(st, "osm_match_mode", "idle") or "idle")
    g_src = str(getattr(st, "osm_match_source", "none") or "none")
    g_road = str(getattr(st, "osm_match_road_name", "") or getattr(st, "road_name", "") or "")
    g_dist = round(_f(getattr(st, "osm_match_dist_m", 0.0)), 1)
    g_dr = round(_f(getattr(st, "osm_match_dr_m", 0.0)), 0)
    if g_mode != self._last_gps_mode:
      if self._last_gps_mode and not (self._last_gps_mode in ("idle", "disabled") and g_mode in ("idle", "disabled")):
        self._emit(
          "gps_mode",
          f"GPS {self._last_gps_mode}→{g_mode} ({g_src}) {g_road} · 오차 {g_dist}m / DR {int(g_dr)}m",
          {"prev": self._last_gps_mode, "mode": g_mode, "src": g_src, "road": g_road, "dist_m": g_dist, "dr_m": g_dr},
        )
      self._last_gps_mode = g_mode

    # 2) GPS lateral snap spike (>= 10 m, rate-limited once per 15 s)
    if g_mode == "gps_lock" and g_dist >= 10.0 and (now_mono - self._last_spike_mono) >= 15.0:
      self._last_spike_mono = now_mono
      self._emit(
        "gps_spike",
        f"GPS 오차 스파이크 {g_dist}m ({g_src}) · {g_road}",
        {"src": g_src, "road": g_road, "dist_m": g_dist, "v_kph": round(_f(getattr(st, "v_kph", 0.0)), 1)},
      )

    # 3) 3-Source Hi-Pass Tollgate state & raw TMAP `etc_info` capture (for real-car bit verification!)
    hp = resolve_hipass_lane_status(st)
    etc_raw = [int(v) for v in (getattr(st, "tmap_etc_info", None) or ())[:10]]
    etc_hex = [f"0x{v:02X}" for v in etc_raw]
    hp_key = f"{hp['state']}|{hp['source_text']}|{','.join(etc_hex)}" if hp["active"] else ""
    if hp_key and hp_key != self._last_hp_key:
      self._emit(
        "hipass_toll",
        f"하이패스 [{hp['state']}] ({hp['source_text'] or '대기'}) · {getattr(st, 'lane_current', 0)}/{getattr(st, 'lane_count', 0)}차로 · etc={etc_hex}",
        {
          "state": hp["state"],
          "sources": hp["sources"],
          "lane_cur": int(getattr(st, "lane_current", 0) or 0),
          "lane_cnt": int(getattr(st, "lane_count", 0) or 0),
          "tmap_etc_hex": etc_hex,
          "cam": dict(getattr(st, "ffsd_hipass_cam", None) or {}),
          "can_blue": [bool(getattr(st, "lane_left_blue", False)), bool(getattr(st, "lane_right_blue", False))],
        },
      )
    self._last_hp_key = hp_key

    # 4) Highway Bus-Only Lane entry
    bus_on = bool(not hp["active"] and getattr(st, "bus_lane_zone", False))
    if bus_on and not self._last_bus_on:
      self._emit(
        "bus_lane",
        f"버스전용차로 구간 진입 · {getattr(st, 'lane_current', 0)}/{getattr(st, 'lane_count', 0)}차로",
        {"lane_cur": int(getattr(st, "lane_current", 0) or 0), "lane_cnt": int(getattr(st, "lane_count", 0) or 0)},
      )
    self._last_bus_on = bus_on

  def recent(self, limit: int = 12) -> list[dict[str, Any]]:
    return list(self._mem[-max(1, int(limit)):])
