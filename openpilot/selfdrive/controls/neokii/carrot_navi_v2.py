#!/usr/bin/env python3
"""Lightweight pure-Python CarrotNavi WebSocket v2 (TCP 7714) receiver & telemetry fusion helpers.

Designed specifically for npilot-ev4 (`npilot_mici`):
  - Zero third-party dependencies (stdlib RFC 6455 WebSocket over ThreadingTCPServer),
    so it runs identically on comma four AGNOS and desktop unit tests.
  - Subscribes strictly to the 9 lightweight JSON telemetry streams (disabling all 14 PNG
    image streams and H.264/JPEG map rendering) to eliminate phone/comma CPU & bandwidth load.
  - Exposes all 6 core navigation signals cleanly:
      1. Current & next TBT (`guidance_current`, `guidance_next`)
      2. Per-lane recommendation & road category (`lane_current`, `lane_ahead`, TMAP bitmask)
      3. Speed limits, dual SDI cameras/rear hold, section speed & speed bumps (`speed`)
         with atomic `lane_current.road_category` fusion (immune to 7714 bump-gate ordering bugs)
      4. C-ITS real-time traffic lights (`traffic_signal`, lights + movements + ui_counter)
      5. Route polyline curvature speed preview & `navRoute` coordinates (`route` + `vehicle`)
      6. Instant off-route & disconnect suppression (`navigation_status`)
"""
from __future__ import annotations

import base64
import hashlib
import json
import math
import re
import secrets
import socket
import socketserver
import struct
import threading
import time
from typing import Any, Callable


CARROT_NAVI_V2_PORT = 7714
PROTOCOL_VERSION = 2
CATALOG_REVISION = 1
WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
MAX_HANDSHAKE_BYTES = 65_536
MAX_WS_FRAME_BYTES = 8 * 1024 * 1024
CONTROL_SOCKET_TIMEOUT_S = 5.0
CONTROL_PING_INTERVAL_S = 15.0
CONTROL_IDLE_TIMEOUT_S = 35.0
ITEM_SOCKET_TIMEOUT_S = 10.0
JSON_ITEM_STALE_TIMEOUT_S = 10.0
TRAFFIC_SIGNAL_STALE_TIMEOUT_S = 3.5

JSON_NAMES: tuple[str, ...] = (
  "vehicle",
  "guidance_current",
  "guidance_next",
  "lane_current",
  "lane_ahead",
  "speed",
  "traffic_signal",
  "crossroad",
  "route",
  "navigation_status",
  "app_status",
  "camera_state",
  "composition_state",
)
IMAGE_NAMES: tuple[str, ...] = (
  "tbt_current_compact",
  "tbt_current_full",
  "tbt_next",
  "traffic_signal",
  "lane_top",
  "lane_bottom",
  "safety_primary",
  "safety_secondary",
  "safety_section",
  "crossroad_minimized",
  "crossroad_expanded",
  "center_tbt_icon",
  "center_tbt_text",
  "center_tbt_fee",
)
RENDER_NAMES: tuple[str, ...] = ("map_main",)

CATALOG: tuple[tuple[str, str], ...] = tuple(
  [("json", n) for n in JSON_NAMES]
  + [("image", n) for n in IMAGE_NAMES]
  + [("render", n) for n in RENDER_NAMES]
)
CATALOG_SET = frozenset(CATALOG)
CATALOG_HANDLE_BY_KEY: dict[tuple[str, str], int] = {
  item: idx for idx, item in enumerate(CATALOG, start=1)
}

DEFAULT_ENABLED_JSON_NAMES: frozenset[str] = frozenset({
  "vehicle",
  "guidance_current",
  "guidance_next",
  "lane_current",
  "lane_ahead",
  "speed",
  "traffic_signal",
  "route",
  "navigation_status",
})

JSON_ARRAY_NAMES: frozenset[str] = frozenset({"lane_ahead"})

CONTROL_PATH_RE = re.compile(r"^/api/navi/ws/v2/control(?:/([^/?#]*))?(?:\?.*)?$")
ITEM_PATH_RE = re.compile(r"^/api/navi/ws/v2/(json|image|render)/([A-Za-z0-9_-]{8,64})/([A-Za-z0-9_-]{1,64})(?:\?.*)?$")

# TMAP RGData_laneInfo bitmasks (verified against TMAP EDC SDK & carrot hud_renderer.py):
#   0x01: U-turn, 0x02: Left, 0x04: Fork/Toward Left,
#   0x08: Straight, 0x10: Fork/Toward Right, 0x20: Right
TMAP_LANE_BIT_UTURN = 0x01
TMAP_LANE_BIT_LEFT = 0x02
TMAP_LANE_BIT_FORK_LEFT = 0x04
TMAP_LANE_BIT_STRAIGHT = 0x08
TMAP_LANE_BIT_FORK_RIGHT = 0x10
TMAP_LANE_BIT_RIGHT = 0x20
TMAP_LANE_ALL_BITS = 0x3F
TMAP_LANE_ETC_RECOMMENDED_BIT = 0x80
# TMAP RGData laneEtcInfo special lane flags (bit 0x04 / 0x08 / 0x10 / 0x20: Hi-Pass / Toll / Bus):
# CarrotNavi v2 also passes raw `etc_info` ints + optional explicit `hipass_lanes` list when present.
TMAP_LANE_ETC_HIPASS_BITS = 0x04 | 0x08

POINT_CAM_TYPES = frozenset({0, 1, 2, 7, 8, 75, 76, 86, 87, 88, 89})
REAR_CAMERA_TYPES = frozenset({75, 76, 86, 87, 88, 89})
DEFAULT_CAMERA_SPEED_FACTOR = 1.05
DEFAULT_REAR_CAMERA_HOLD_M = 100.0

TMAP_TBT_TURN_MAP: dict[int, tuple[str, str]] = {
  12: ("left", "좌회전"),
  16: ("left", "급좌회전"),
  13: ("right", "우회전"),
  19: ("right", "급우회전"),
  7: ("fork_left", "좌측 분기"),
  17: ("fork_left", "좌측 분기"),
  44: ("fork_left", "좌측 분기"),
  75: ("fork_left", "좌측 분기"),
  76: ("fork_left", "좌측 분기"),
  102: ("fork_left", "좌측 진출"),
  105: ("fork_left", "좌측 진출"),
  112: ("fork_left", "좌측 진출"),
  115: ("fork_left", "좌측 진출"),
  118: ("fork_left", "좌측 분기"),
  1000: ("fork_left", "좌측 방향"),
  1002: ("fork_left", "좌측 분기"),
  1006: ("fork_left", "좌측 진출"),
  6: ("fork_right", "우측 분기"),
  43: ("fork_right", "우측 분기"),
  73: ("fork_right", "우측 분기"),
  74: ("fork_right", "우측 분기"),
  101: ("fork_right", "우측 진출"),
  104: ("fork_right", "우측 진출"),
  111: ("fork_right", "우측 진출"),
  114: ("fork_right", "우측 진출"),
  117: ("fork_right", "우측 분기"),
  123: ("fork_right", "우측 분기"),
  124: ("fork_right", "우측 분기"),
  1001: ("fork_right", "우측 방향"),
  1003: ("fork_right", "우측 분기"),
  1007: ("fork_right", "우측 진출"),
  14: ("uturn", "유턴"),
  201: ("dest", "목적지 도착"),
  153: ("toll", "톨게이트"),
  154: ("toll", "톨게이트"),
  249: ("toll", "톨게이트"),
  11: ("straight", "직진"),
  51: ("straight", "직진"),
  52: ("straight", "직진"),
  53: ("straight", "직진"),
  54: ("straight", "직진"),
  55: ("straight", "직진"),
  131: ("rotary_1", "1시 방향 회전교차로"),
  132: ("rotary_2", "2시 방향 회전교차로"),
  133: ("rotary_3", "3시 방향 회전교차로"),
  134: ("rotary_4", "4시 방향 회전교차로"),
  135: ("rotary_5", "5시 방향 회전교차로"),
  136: ("rotary_6", "6시 방향 회차"),
  137: ("rotary_7", "7시 방향 회전교차로"),
  138: ("rotary_8", "8시 방향 회전교차로"),
  139: ("rotary_9", "9시 방향 회전교차로"),
  140: ("rotary_10", "10시 방향 회전교차로"),
  141: ("rotary_11", "11시 방향 회전교차로"),
  142: ("rotary_12", "12시 방향 회전교차로"),
}


def _safe_int(val: Any, default: int = 0) -> int:
  try:
    if isinstance(val, bool):
      return default
    v = float(val)
    return int(round(v)) if math.isfinite(v) else default
  except (TypeError, ValueError, OverflowError):
    return default


def _safe_float(val: Any, default: float = 0.0) -> float:
  try:
    if isinstance(val, bool):
      return default
    v = float(val)
    return v if math.isfinite(v) else default
  except (TypeError, ValueError, OverflowError):
    return default


def _clean_str(val: Any) -> str:
  s = str(val or "").strip()
  return "" if s.lower() in ("null", "none") else s


def _map_cam_type(sdi_type: int) -> int:
  if sdi_type == 0:
    return 2
  if sdi_type in (3, 4):
    return 4
  return int(sdi_type)


def _select_cam_or_bump(cam_speed: int, cam_dist: float, bump_dist: float, is_highway: bool) -> str:
  cam_active = cam_speed > 0 and cam_dist > 0.0
  bump_active = (not is_highway) and bump_dist > 0.0
  if cam_active and bump_active:
    if bump_dist <= 300.0 and cam_dist > (bump_dist + 30.0) and not (cam_speed <= 30 and cam_dist <= (bump_dist + 80.0)):
      return "bump"
    return "cam"
  if cam_active:
    return "cam"
  if bump_active:
    return "bump"
  return "none"


# ---------------------------------------------------------------------------
# 1. Manifest builder (exact 28-item CarrotV2Protocol catalog)
# ---------------------------------------------------------------------------
import ipaddress


_CGNAT_NET = ipaddress.ip_network("100.64.0.0/10")


def is_lan_peer(host: str) -> bool:
  """Allow RFC1918 private LAN and loopback (for tests); block public IPs, 0.0.0.0, and Tailscale 100.64.0.0/10."""
  try:
    addr = ipaddress.ip_address(str(host).split("%", 1)[0])
  except ValueError:
    return False
  if isinstance(addr, ipaddress.IPv6Address) and addr.ipv4_mapped is not None:
    addr = addr.ipv4_mapped
  if addr.is_unspecified:
    return False
  if addr.is_loopback:
    return True
  if isinstance(addr, ipaddress.IPv6Address):
    return addr.is_private
  if addr in _CGNAT_NET:
    return False
  return addr.is_private


def _default_stream_params(kind: str, name: str) -> dict[str, Any]:
  if kind == "json":
    return {
      "delivery_mode": "on_change_with_heartbeat",
      "interval_ms": 1000,
      "stale_timeout_ms": 10000,
    }
  if kind == "image":
    params: dict[str, Any] = {
      "format": "png",
      "max_fps": 5,
      "stale_timeout_ms": 15000,
    }
    if name.startswith("crossroad_"):
      params["theme"] = "auto"
    return params
  return {
    "composition": "map_route_vehicle",
    "width": 640,
    "height": 360,
    "dpi": 320,
    "fps": 5,
    "jpeg_quality": 75,
    "codec": "h264",
    "h264_bitrate_kbps": 1500,
    "h264_keyframe_interval_sec": 2,
    "camera_mode": "app_sync",
    "map_theme": "auto",
    "map_type": "normal",
    "zoom": 11.0,
    "tilt": 50.0,
    "bearing": 0.0,
    "follow_vehicle_bearing": True,
    "fov": 40.0,
    "screen_center_y_ratio": 0.8,
    "follow_vehicle": True,
    "center_latitude": None,
    "center_longitude": None,
    "stale_timeout_ms": 5000,
  }


def build_v2_manifest(
  session_id: str,
  revision: int = 1,
  enabled_json_names: frozenset[str] = DEFAULT_ENABLED_JSON_NAMES,
  metrics_enabled: bool = False,
) -> dict[str, Any]:
  """Build a full 28-item CarrotNavi v2 subscription_manifest enabling only selected JSON streams."""
  streams: list[dict[str, Any]] = []
  for handle, (kind, name) in enumerate(CATALOG, start=1):
    enabled = (kind == "json") and (name in enabled_json_names)
    streams.append({
      "kind": kind,
      "name": name,
      "schema_version": 1,
      "stream_handle": handle,
      "enabled": enabled,
      "params": _default_stream_params(kind, name),
    })
  return {
    "type": "subscription_manifest",
    "protocol_version": PROTOCOL_VERSION,
    "session_id": str(session_id),
    "revision": max(1, int(revision)),
    "metrics_enabled": bool(metrics_enabled),
    "streams": streams,
  }


# ---------------------------------------------------------------------------
# 2. Six core telemetry converters (TBT, Lane, Speed/SDI/Section/Bump, C-ITS, Route)
# ---------------------------------------------------------------------------
def extract_v2_tbt(
  guidance_current: dict[str, Any] | None,
  guidance_next: dict[str, Any] | None = None,
  nav_status: dict[str, Any] | None = None,
  turn_map: dict[int, tuple[str, str]] | None = None,
) -> dict[str, Any]:
  """Convert CarrotNavi v2 `guidance_current` + `guidance_next` into npilot_mici's TBT dict."""
  tmap = turn_map if turn_map is not None else TMAP_TBT_TURN_MAP
  off_route = isinstance(nav_status, dict) and bool(nav_status.get("off_route", False))
  if off_route or not isinstance(guidance_current, dict):
    return {
      "active": False,
      "dir": "none",
      "dist_m": 0,
      "label": "",
      "next_dir": "none",
      "next_dist_m": 0,
      "source": "carrotnavi_v2",
    }

  turn_type = _safe_int(guidance_current.get("turn_type"), -1)
  dist_m = max(0, _safe_int(guidance_current.get("distance_m"), 0))
  mapped = tmap.get(turn_type)
  if mapped is None or dist_m <= 0:
    return {
      "active": False,
      "dir": "none",
      "dist_m": 0,
      "label": "",
      "next_dir": "none",
      "next_dist_m": 0,
      "source": "carrotnavi_v2",
    }

  tbt_dir, default_lbl = mapped
  near_txt = _clean_str(guidance_current.get("near_direction"))
  mid_txt = _clean_str(guidance_current.get("mid_direction"))
  far_txt = _clean_str(guidance_current.get("far_direction"))
  main_txt = _clean_str(guidance_current.get("main_text"))
  road_txt = _clean_str(guidance_current.get("road_name"))

  if near_txt and far_txt and far_txt != near_txt:
    label = f"{near_txt} ({far_txt})"
  else:
    label = near_txt or main_txt or far_txt or mid_txt or road_txt or default_lbl

  next_dir = "none"
  next_dist = 0
  next_turn_type = -1
  if isinstance(guidance_next, dict):
    nt = _safe_int(guidance_next.get("turn_type"), -1)
    nd = max(0, _safe_int(guidance_next.get("distance_m"), 0))
    nm = tmap.get(nt)
    if nm is not None and nd > 0:
      next_dir = nm[0]
      next_dist = nd
      next_turn_type = nt

  pt = guidance_current.get("point") if isinstance(guidance_current.get("point"), dict) else None
  out: dict[str, Any] = {
    "active": True,
    "dir": tbt_dir,
    "dist_m": int(dist_m),
    "label": label[:44],
    "next_dir": next_dir,
    "next_dist_m": int(next_dist),
    "source": "carrotnavi_v2",
    "turn_type": int(turn_type),
    "next_turn_type": int(next_turn_type),
    "road_name": road_txt[:48],
  }
  if pt is not None and pt.get("lat") is not None and pt.get("lon") is not None:
    lat = _safe_float(pt.get("lat"), 0.0)
    lon = _safe_float(pt.get("lon"), 0.0)
    if (-90.0 <= lat <= 90.0) and (-180.0 <= lon <= 180.0) and (abs(lat) > 0.01 or abs(lon) > 0.01):
      out["point"] = {"lat": lat, "lon": lon}
  return out


def extract_v2_lane_guidance(
  lane_current: dict[str, Any] | None,
  lane_ahead: list[dict[str, Any]] | None = None,
  nav_status: dict[str, Any] | None = None,
) -> dict[str, Any]:
  """Parse TMAP `lane_current` / `lane_ahead` bitmasks into 1-based recommended & available lane indices.

  Preserves `road_category` as `int | None` (never defaulting missing values to `0`),
  eliminating the 7714 speed-bump gate bug.
  """
  off_route = isinstance(nav_status, dict) and bool(nav_status.get("off_route", False))

  # Extract road_category independently even if lane arrows are not currently visible
  road_category: int | None = None
  if isinstance(lane_current, dict) and lane_current.get("road_category") is not None:
    rc = _safe_int(lane_current.get("road_category"), -1)
    if 0 <= rc <= 12:
      road_category = rc
  elif isinstance(lane_ahead, list):
    for grp in lane_ahead:
      if isinstance(grp, dict) and grp.get("road_category") is not None:
        rc = _safe_int(grp.get("road_category"), -1)
        if 0 <= rc <= 12:
          road_category = rc
          break

  is_highway: bool | None = None
  if road_category is not None:
    is_highway = road_category in (0, 1)

  empty: dict[str, Any] = {
    "active": False,
    "count": 0,
    "distance_m": 0,
    "road_category": road_category,
    "is_highway": is_highway,
    "tmap_current_lane": 0,
    "recommended_lanes": [],
    "available_lanes": [],
    "hipass_lanes": [],
    "direction_lanes": {},
    "turn_info": [],
    "etc_info": [],
    "available": [],
    "source": "carrotnavi_v2",
  }
  if off_route:
    return empty

  selected: dict[str, Any] | None = None
  lane_origin = "lane_current"
  if isinstance(lane_current, dict) and _safe_int(lane_current.get("count"), 0) > 0:
    if lane_current.get("visible", True) is not False:
      selected = lane_current
  if selected is None and isinstance(lane_ahead, list):
    for grp in lane_ahead:
      if isinstance(grp, dict) and _safe_int(grp.get("count"), 0) > 0:
        selected = grp
        lane_origin = "lane_ahead"
        break

  if selected is None:
    return empty

  count = max(0, min(16, _safe_int(selected.get("count"), 0)))
  if count <= 0:
    return empty

  raw_turn = selected.get("turn_info") if isinstance(selected.get("turn_info"), list) else []
  raw_etc = selected.get("etc_info") if isinstance(selected.get("etc_info"), list) else []
  raw_avail = selected.get("available") if isinstance(selected.get("available"), list) else []

  turn_info = [_safe_int(v, 0) for v in raw_turn[:count]]
  etc_info = [_safe_int(v, 0) for v in raw_etc[:count]]
  available = [_safe_int(v, 0) for v in raw_avail[:count]]

  recommended_lanes: list[int] = []
  available_lanes: list[int] = []
  hipass_lanes: list[int] = []
  raw_hp_explicit = selected.get("hipass_lanes") if isinstance(selected.get("hipass_lanes"), list) else []
  for h_idx in raw_hp_explicit:
    hi = _safe_int(h_idx, 0)
    if 1 <= hi <= count and hi not in hipass_lanes:
      hipass_lanes.append(hi)
  dir_lanes: dict[str, list[int]] = {
    "uturn": [],
    "left": [],
    "fork_left": [],
    "straight": [],
    "fork_right": [],
    "right": [],
  }
  bit_to_dir = (
    (TMAP_LANE_BIT_UTURN, "uturn"),
    (TMAP_LANE_BIT_LEFT, "left"),
    (TMAP_LANE_BIT_FORK_LEFT, "fork_left"),
    (TMAP_LANE_BIT_STRAIGHT, "straight"),
    (TMAP_LANE_BIT_FORK_RIGHT, "fork_right"),
    (TMAP_LANE_BIT_RIGHT, "right"),
  )

  for idx in range(count):
    lane_1b = idx + 1
    t_val = turn_info[idx] if idx < len(turn_info) else 0
    a_val = available[idx] if idx < len(available) else 0
    e_val = etc_info[idx] if idx < len(etc_info) else 0

    is_avail = (
      (0 < t_val <= TMAP_LANE_ALL_BITS)
      and (0 < a_val <= TMAP_LANE_ALL_BITS)
      and ((a_val & ~t_val) == 0)
    )
    if is_avail:
      available_lanes.append(lane_1b)
      if 0 <= e_val <= 0xFF and (e_val & TMAP_LANE_ETC_RECOMMENDED_BIT):
        recommended_lanes.append(lane_1b)
      for bit, dname in bit_to_dir:
        if a_val & bit:
          dir_lanes[dname].append(lane_1b)
    if 0 < e_val <= 0xFF and (e_val & TMAP_LANE_ETC_HIPASS_BITS) and lane_1b not in hipass_lanes:
      hipass_lanes.append(lane_1b)

  # Compact non-empty direction sets only
  dir_lanes_compact = {k: v for k, v in dir_lanes.items() if v}

  return {
    "active": bool(available_lanes or recommended_lanes or hipass_lanes),
    "count": count,
    "distance_m": max(0, _safe_int(selected.get("distance_m"), 0)),
    "road_category": road_category,
    "is_highway": is_highway,
    "tmap_current_lane": max(0, min(count, _safe_int(selected.get("current_lane"), 0))),
    "recommended_lanes": recommended_lanes,
    "available_lanes": available_lanes,
    "hipass_lanes": hipass_lanes,
    "direction_lanes": dir_lanes_compact,
    "turn_info": turn_info,
    "etc_info": etc_info,
    "available": available,
    "origin": lane_origin,
    "source": "carrotnavi_v2",
  }


def convert_v2_speed_to_nda(
  speed: dict[str, Any] | None,
  lane_guidance: dict[str, Any] | None = None,
  vehicle: dict[str, Any] | None = None,
  nav_status: dict[str, Any] | None = None,
  *,
  rear_hold_dist_m: float = DEFAULT_REAR_CAMERA_HOLD_M,
) -> dict[str, Any] | None:
  """Convert CarrotNavi v2 `speed` + `lane_guidance` + `vehicle` into npilot_mici NDA road_limit dict.

  Always evaluates from the combined snapshot so speed-bump gating never suffers from
  `speed` arriving before `lane_current.road_category`.
  """
  if not isinstance(speed, dict) and not isinstance(vehicle, dict):
    return None

  sp = speed if isinstance(speed, dict) else {}
  lg = lane_guidance if isinstance(lane_guidance, dict) else {}
  veh = vehicle if isinstance(vehicle, dict) else {}
  off_route = isinstance(nav_status, dict) and bool(nav_status.get("off_route", False))

  raw_lim = _safe_int(sp.get("road_limit_kph"), 0)
  if raw_lim > 200 and ((raw_lim - 20) % 10 == 0):
    raw_lim = (raw_lim - 20) // 10
  road_limit_speed = raw_lim if (10 <= raw_lim <= 200) else 0

  is_highway = bool(lg.get("is_highway")) if lg.get("is_highway") is not None else False
  road_name = _clean_str(veh.get("road_name"))

  if off_route:
    return {
      "road_limit_speed": road_limit_speed,
      "is_highway": is_highway,
      "cam_type": 0,
      "cam_limit_speed": 0,
      "cam_limit_speed_left_dist": 0.0,
      "raw_sdi_type": -1,
      "raw_sdi_dist": 0.0,
      "raw_sdi_plus_type": -1,
      "raw_sdi_plus_dist": 0.0,
      "section_limit_speed": 0,
      "section_left_dist": 0,
      "section_avg_speed": 0,
      "section_left_time": 0,
      "section_adjust_speed": False,
      "cam_speed_factor": DEFAULT_CAMERA_SPEED_FACTOR,
      "current_road_name": road_name,
      "is_nda2": True,
    }

  sdi = sp.get("sdi") if isinstance(sp.get("sdi"), dict) else {}
  sdi2 = sp.get("sdi_secondary") if isinstance(sp.get("sdi_secondary"), dict) else {}
  sec = sp.get("section") if isinstance(sp.get("section"), dict) else {}

  sdi_type = _safe_int(sdi.get("type"), -1) if sdi.get("type") is not None else -1
  sdi_speed = max(0, _safe_int(sdi.get("speed_limit_kph"), 0))
  sdi_dist = max(0.0, _safe_float(sdi.get("distance_m"), 0.0))
  sdi_btype = _safe_int(sdi.get("block_type"), -1) if sdi.get("block_type") is not None else -1
  sdi_bspeed = max(0, _safe_int(sdi.get("block_speed_kph"), 0))
  sdi_bdist = max(0, _safe_int(sdi.get("block_distance_m"), 0))
  sdi_bavg = max(0, _safe_int(sdi.get("block_average_kph"), 0))
  sdi_btime = max(0, _safe_int(sdi.get("block_time_sec"), 0))

  sdi2_type = _safe_int(sdi2.get("type"), -1) if sdi2.get("type") is not None else -1
  sdi2_speed = max(0, _safe_int(sdi2.get("speed_limit_kph"), 0))
  sdi2_dist = max(0.0, _safe_float(sdi2.get("distance_m"), 0.0))
  sdi2_btype = _safe_int(sdi2.get("block_type"), -1) if sdi2.get("block_type") is not None else -1
  sdi2_bspeed = max(0, _safe_int(sdi2.get("block_speed_kph"), 0))
  sdi2_bdist = max(0, _safe_int(sdi2.get("block_distance_m"), 0))

  # 1) Section speed (prefer explicit v2 `section` object, fall back to SDI block fields)
  sec_speed = 0
  sec_dist = 0
  sec_avg = 0
  sec_time = 0
  sec_adjust = False

  if (
    bool(sec.get("active", False))
    and not bool(sec.get("suspended", False))
    and not bool(sec.get("off_route", False))
  ):
    ex_lim = max(0, _safe_int(sec.get("speed_limit_kph"), 0))
    ex_dist = max(0, _safe_int(sec.get("remaining_distance_m"), 0))
    if ex_lim > 0 and ex_dist > 0:
      sec_speed = ex_lim
      sec_dist = ex_dist
      avg_kph = _safe_float(sec.get("average_kph"), 0.0)
      if avg_kph <= 0.0:
        avg_kph = _safe_float(sec.get("overall_average_kph"), 0.0)
      sec_avg = max(0, _safe_int(round(avg_kph), 0))
      sec_time = max(0, _safe_int(sec.get("remaining_time_sec"), 0))
      sec_adjust = bool(sec_avg > 0)
  elif sdi_btype in (1, 2, 3) and sdi_bdist > 0:
    sec_speed = sdi_speed if sdi_speed > 0 else sdi_bspeed
    sec_dist = sdi_bdist
    sec_avg = sdi_bavg
    sec_time = sdi_btime
    sec_adjust = bool(sec_avg > 0)
  elif sdi2_btype in (1, 2, 3) and sdi2_bdist > 0:
    sec_speed = sdi2_speed if sdi2_speed > 0 else sdi2_bspeed
    sec_dist = sdi2_bdist
  elif sdi_type in (3, 4) and sdi_speed > 0 and sdi_dist > 0.0:
    sec_speed = sdi_speed
    sec_dist = int(round(sdi_dist))

  # 2) Point camera & speed bump arbitration across primary + secondary SDI
  point_cands: list[tuple[float, int, int, dict[str, Any]]] = []
  for raw_t, raw_s, raw_d, raw_obj in (
    (sdi_type, sdi_speed, sdi_dist, sdi),
    (sdi2_type, sdi2_speed, sdi2_dist, sdi2),
  ):
    if raw_t in POINT_CAM_TYPES and raw_s > 0 and raw_d > 0.0:
      point_cands.append((raw_d, raw_t, raw_s, raw_obj))
  point_cands.sort(key=lambda item: item[0])

  bump_dists: list[float] = []
  if not is_highway:
    if sdi_type == 22 and sdi_dist > 0.0:
      bump_dists.append(sdi_dist)
    if sdi2_type == 22 and sdi2_dist > 0.0:
      bump_dists.append(sdi2_dist)
  best_bump_dist = min(bump_dists) if bump_dists else 0.0

  best_cam_dist = point_cands[0][0] if point_cands else 0.0
  best_cam_raw_type = point_cands[0][1] if point_cands else -1
  best_cam_speed = point_cands[0][2] if point_cands else 0
  best_cam_obj = point_cands[0][3] if point_cands else {}

  hazard = _select_cam_or_bump(best_cam_speed, best_cam_dist, best_bump_dist, is_highway)

  cam_type = 0
  cam_speed = 0
  cam_dist = 0.0
  rear_hold: float | None = None
  cam_dist_id: str | None = None

  if hazard == "cam":
    cam_type = _map_cam_type(best_cam_raw_type)
    cam_speed = best_cam_speed
    cam_dist = best_cam_dist
    if cam_type in REAR_CAMERA_TYPES and rear_hold_dist_m > 0.0:
      rear_hold = float(rear_hold_dist_m)
      pt = best_cam_obj.get("point") if isinstance(best_cam_obj.get("point"), dict) else None
      if pt is not None and pt.get("lat") is not None and pt.get("lon") is not None:
        cam_dist_id = f"v2:{cam_type}:{round(_safe_float(pt.get('lat')), 5)}:{round(_safe_float(pt.get('lon')), 5)}"
  elif hazard == "bump":
    cam_type = 22
    cam_speed = 30
    cam_dist = best_bump_dist
  elif sec_speed > 0 and sec_dist > 0:
    cam_type = 4

  out: dict[str, Any] = {
    "road_limit_speed": road_limit_speed,
    "is_highway": is_highway,
    "cam_type": cam_type,
    "cam_limit_speed": cam_speed,
    "cam_limit_speed_left_dist": cam_dist,
    "raw_sdi_type": sdi_type,
    "raw_sdi_dist": sdi_dist,
    "raw_sdi_plus_type": sdi2_type,
    "raw_sdi_plus_dist": sdi2_dist,
    "section_limit_speed": sec_speed if (sec_speed > 0 and sec_dist > 0) else 0,
    "section_left_dist": sec_dist if (sec_speed > 0 and sec_dist > 0) else 0,
    "section_avg_speed": sec_avg if (sec_speed > 0 and sec_dist > 0) else 0,
    "section_left_time": sec_time if (sec_speed > 0 and sec_dist > 0) else 0,
    "section_adjust_speed": bool(sec_adjust and sec_speed > 0 and sec_dist > 0),
    "cam_speed_factor": DEFAULT_CAMERA_SPEED_FACTOR,
    "current_road_name": road_name,
    "is_nda2": True,
  }
  if rear_hold is not None:
    out["cam_rear_hold_dist"] = rear_hold
  if cam_dist_id is not None:
    out["cam_distance_id"] = cam_dist_id
  return out


def _movement_lamp(movements: dict[str, Any], key: str) -> tuple[str, int]:
  mv = movements.get(key)
  if not isinstance(mv, dict):
    return "", 0
  state = str(mv.get("state") or "").upper()
  rem = max(0, _safe_int(mv.get("remain_sec"), 0))
  return state, rem


def convert_v2_traffic_signal_to_nda(traffic_signal: dict[str, Any] | None) -> dict[str, Any] | None:
  """Convert CarrotNavi v2 `traffic_signal` into npilot_mici C-ITS dict."""
  if not isinstance(traffic_signal, dict):
    return None
  if traffic_signal.get("visible") is False:
    return None

  lights = traffic_signal.get("lights") if isinstance(traffic_signal.get("lights"), dict) else {}
  movements = traffic_signal.get("movements") if isinstance(traffic_signal.get("movements"), dict) else {}
  ui_counter = traffic_signal.get("ui_counter") if isinstance(traffic_signal.get("ui_counter"), dict) else {}

  def _light(key: str) -> tuple[bool, bool, int]:
    obj = lights.get(key)
    if not isinstance(obj, dict):
      return False, False, 0
    return True, bool(obj.get("on", False)), max(0, _safe_int(obj.get("remain_sec"), 0))

  r_has, red_on, red_s = _light("red")
  g_has, green_on, green_s = _light("green")
  l_has, left_on, left_s = _light("left")

  # Fallback to C-ITS 7-movement states when `lights` block is omitted
  if not (r_has or g_has or l_has) and movements:
    st_state, st_rem = _movement_lamp(movements, "straight")
    lf_state, lf_rem = _movement_lamp(movements, "left")
    if "RED" in st_state or "YELLOW" in st_state:
      red_on = True
      red_s = st_rem
    elif "GREEN" in st_state:
      green_on = True
      green_s = st_rem
    if "GREEN" in lf_state:
      left_on = True
      left_s = lf_rem

  # Fill missing remain_sec from ui_counter when a single primary lamp is active
  ui_rem = max(0, _safe_int(ui_counter.get("remain_sec"), 0))
  if ui_rem > 0:
    if red_on and red_s <= 0 and not green_on and not left_on:
      red_s = ui_rem
    elif green_on and green_s <= 0 and not red_on:
      green_s = ui_rem
    elif left_on and left_s <= 0 and not green_on:
      left_s = ui_rem

  dist = max(0, _safe_int(traffic_signal.get("distance_m"), 0))
  if not (red_on or green_on or left_on):
    return None

  return {
    "isGreenLightOn": bool(green_on),
    "isLeftLightOn": bool(left_on),
    "isRedLightOn": bool(red_on),
    "greenLightRemainTime": int(green_s),
    "leftLightRemainTime": int(left_s),
    "redLightRemainTime": int(red_s),
    "distance": int(dist),
  }


def compute_v2_route_curve_preview(
  route: dict[str, Any] | None,
  vehicle: dict[str, Any] | None = None,
  nav_status: dict[str, Any] | None = None,
  *,
  max_lookahead_m: float = 360.0,
  lat_accel_ms2: float = 2.0,
  decel_ms2: float = 1.2,
  min_speed_kph: float = 20.0,
) -> tuple[dict[str, Any], list[dict[str, float]]]:
  """Compute forward route curvature preview speed & navRoute coordinate list from CarrotNavi v2 `route`.

  Uses local ENU projection + progressive ego-leg projection + dual-span circumcircle curvature
  (40 m compact turns & 80 m sustained bends) with single-vertex kink rejection and backward
  braking distance envelope.
  """
  off_route = isinstance(nav_status, dict) and bool(nav_status.get("off_route", False))
  empty_preview: dict[str, Any] = {
    "active": False,
    "target_speed_kph": 0.0,
    "min_radius_m": 0.0,
    "dist_m": 0.0,
    "points_count": 0,
    "remain_dist_m": 0,
    "remain_time_s": 0,
    "source": "carrotnavi_v2",
  }
  if off_route or not isinstance(route, dict):
    return empty_preview, []

  remain_dist_m = max(0, _safe_int(route.get("remain_distance_m"), 0))
  remain_time_s = max(0, _safe_int(route.get("remain_time_sec"), 0))
  raw_poly = route.get("polyline") if isinstance(route.get("polyline"), list) else []

  pts_ll: list[tuple[float, float]] = []
  nav_coords: list[dict[str, float]] = []
  for item in raw_poly[:256]:
    if not isinstance(item, dict):
      continue
    lat = _safe_float(item.get("lat", item.get("latitude")), float("nan"))
    lon = _safe_float(item.get("lon", item.get("longitude")), float("nan"))
    if not (math.isfinite(lat) and math.isfinite(lon)):
      continue
    if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
      continue
    if abs(lat) < 0.01 and abs(lon) < 0.01:
      continue
    if pts_ll and abs(lat - pts_ll[-1][0]) < 1e-7 and abs(lon - pts_ll[-1][1]) < 1e-7:
      continue
    pts_ll.append((lat, lon))
    nav_coords.append({"latitude": float(lat), "longitude": float(lon)})

  empty_preview["points_count"] = len(pts_ll)
  empty_preview["remain_dist_m"] = remain_dist_m
  empty_preview["remain_time_s"] = remain_time_s

  if len(pts_ll) < 3:
    return empty_preview, nav_coords

  # Project to local ENU meters centered on vehicle (or polyline start)
  veh_lat = _safe_float((vehicle or {}).get("lat"), float("nan")) if isinstance(vehicle, dict) else float("nan")
  veh_lon = _safe_float((vehicle or {}).get("lon"), float("nan")) if isinstance(vehicle, dict) else float("nan")
  veh_hdg = _safe_float((vehicle or {}).get("heading_deg"), float("nan")) if isinstance(vehicle, dict) else float("nan")
  has_veh = math.isfinite(veh_lat) and math.isfinite(veh_lon) and (abs(veh_lat) > 0.01 or abs(veh_lon) > 0.01)

  lat0 = veh_lat if has_veh else pts_ll[0][0]
  lon0 = veh_lon if has_veh else pts_ll[0][1]
  m_per_deg_lat = 111_132.92
  m_per_deg_lon = 111_412.84 * max(0.1, math.cos(math.radians(lat0)))

  xy: list[tuple[float, float]] = [
    ((lon - lon0) * m_per_deg_lon, (lat - lat0) * m_per_deg_lat)
    for lat, lon in pts_ll
  ]

  # Snap ego onto closest forward leg (avoiding behind-ego segments when vehicle GPS is present)
  start_idx = 0
  start_pt = xy[0]
  if has_veh:
    best_score = float("inf")
    best_i = 0
    best_proj = xy[0]
    hdg_rad = math.radians(veh_hdg) if math.isfinite(veh_hdg) else None
    hx = math.sin(hdg_rad) if hdg_rad is not None else 0.0
    hy = math.cos(hdg_rad) if hdg_rad is not None else 0.0
    for i in range(len(xy) - 1):
      x1, y1 = xy[i]
      x2, y2 = xy[i + 1]
      dx, dy = x2 - x1, y2 - y1
      seg_l2 = dx * dx + dy * dy
      if seg_l2 < 1e-6:
        continue
      t_proj = max(0.0, min(1.0, (-(x1 * dx + y1 * dy)) / seg_l2))
      px = x1 + t_proj * dx
      py = y1 + t_proj * dy
      dist = math.hypot(px, py)
      penalty = 0.0
      if hdg_rad is not None:
        seg_l = math.sqrt(seg_l2)
        dot = (dx / seg_l) * hx + (dy / seg_l) * hy
        if dot < -0.2:
          penalty = 60.0
      score = dist + penalty
      if score < best_score:
        best_score = score
        best_i = i
        best_proj = (px, py)
    if best_score <= 80.0:
      start_idx = best_i + 1
      start_pt = best_proj

  # Build cumulative forward arc length starting at start_pt
  fwd_pts: list[tuple[float, float]] = [start_pt]
  fwd_s: list[float] = [0.0]
  acc = 0.0
  for i in range(start_idx, len(xy)):
    px, py = xy[i]
    d = math.hypot(px - fwd_pts[-1][0], py - fwd_pts[-1][1])
    if d < 1.0:
      continue
    acc += d
    fwd_pts.append((px, py))
    fwd_s.append(acc)
    if acc >= max_lookahead_m + 60.0:
      break

  if len(fwd_pts) < 3 or fwd_s[-1] < 25.0:
    return empty_preview, nav_coords

  def _sample_at(target_s: float) -> tuple[float, float] | None:
    if target_s < 0.0 or target_s > fwd_s[-1]:
      return None
    lo, hi = 0, len(fwd_s) - 1
    while lo + 1 < hi:
      mid = (lo + hi) // 2
      if fwd_s[mid] <= target_s:
        lo = mid
      else:
        hi = mid
    s0, s1 = fwd_s[lo], fwd_s[hi]
    if s1 <= s0:
      return fwd_pts[lo]
    alpha = (target_s - s0) / (s1 - s0)
    x0, y0 = fwd_pts[lo]
    x1, y1 = fwd_pts[hi]
    return (x0 + alpha * (x1 - x0), y0 + alpha * (y1 - y0))

  def _circumcircle_curv(p1: tuple[float, float], p2: tuple[float, float], p3: tuple[float, float]) -> tuple[float, float]:
    ax, ay = p2[0] - p1[0], p2[1] - p1[1]
    bx, by = p3[0] - p2[0], p3[1] - p2[1]
    cx, cy = p3[0] - p1[0], p3[1] - p1[1]
    la = math.hypot(ax, ay)
    lb = math.hypot(bx, by)
    lc = math.hypot(cx, cy)
    if la < 3.0 or lb < 3.0 or lc < 3.0:
      return 0.0, 0.0
    cross = abs(ax * by - ay * bx)
    dot = max(-1.0, min(1.0, (ax * bx + ay * by) / (la * lb)))
    angle_deg = math.degrees(math.acos(dot))
    kappa = (2.0 * cross) / (la * lb * lc)
    return kappa, angle_deg

  best_target_kph = 200.0
  best_radius_m = 0.0
  best_dist_m = 0.0

  # Sample every 10 m along forward route up to max_lookahead_m
  s_end = min(max_lookahead_m, fwd_s[-1])
  s_cur = 10.0
  while s_cur <= s_end:
    # Evaluate compact (half=20m -> 40m chord) and sustained (half=40m -> 80m chord) windows
    k_eff = 0.0
    for half_span, min_angle in ((20.0, 18.0), (40.0, 10.0)):
      p1 = _sample_at(max(0.0, s_cur - half_span))
      p2 = _sample_at(s_cur)
      p3 = _sample_at(min(fwd_s[-1], s_cur + half_span))
      if p1 is None or p2 is None or p3 is None:
        continue
      kappa, ang_deg = _circumcircle_curv(p1, p2, p3)
      if ang_deg < min_angle or kappa <= 1e-4:
        continue
      # Smooth fade on gentle kinks for compact 40m window (18..35 deg)
      if half_span <= 20.0 and ang_deg < 35.0:
        fade = (ang_deg - 18.0) / 17.0
        kappa *= max(0.0, min(1.0, fade))
      if kappa > k_eff:
        k_eff = kappa

    if k_eff > 1e-4:
      v_turn_ms = math.sqrt(max(0.5, lat_accel_ms2) / k_eff)
      v_turn_kph = max(min_speed_kph, v_turn_ms * 3.6)
      brake_d = max(0.0, s_cur - 15.0)
      v_app_ms = math.sqrt((v_turn_kph / 3.6) ** 2 + 2.0 * max(0.5, decel_ms2) * brake_d)
      v_app_kph = max(min_speed_kph, v_app_ms * 3.6)
      if v_app_kph < best_target_kph:
        best_target_kph = v_app_kph
        best_radius_m = 1.0 / k_eff
        best_dist_m = s_cur
    s_cur += 10.0

  if best_target_kph < 160.0:
    return {
      "active": True,
      "target_speed_kph": round(best_target_kph, 1),
      "min_radius_m": round(best_radius_m, 1),
      "dist_m": round(best_dist_m, 1),
      "points_count": len(pts_ll),
      "remain_dist_m": remain_dist_m,
      "remain_time_s": remain_time_s,
      "source": "carrotnavi_v2",
    }, nav_coords

  return empty_preview, nav_coords


# ---------------------------------------------------------------------------
# 3. Session state holder
# ---------------------------------------------------------------------------
class CarrotNaviV2State:
  """Thread-safe container for the active CarrotNavi v2 (TCP 7714) session & derived telemetry."""

  def __init__(self, on_update: Callable[[CarrotNaviV2State], None] | None = None) -> None:
    self.lock = threading.Lock()
    self._on_update = on_update
    self.listening: bool = False
    self.connected: bool = False
    self.session_id: str = ""
    self.manifest_revision: int = 0
    self.app_version: str = ""
    self.remote_ip: str = ""
    self.rx_packets: int = 0
    self.rx_errors: int = 0
    self.last_rx_mono: float = 0.0
    self.last_item_rx_mono: float = 0.0
    self.last_valid_mono: float = 0.0
    self.last_error: str = ""
    self.last_raw_keys: list[str] = []
    self.last_raw_preview: str = ""
    self.last_speed_updated_mono: float = 0.0
    self.last_ts_updated_mono: float = 0.0
    self.last_tbt_updated_mono: float = 0.0

    self._control_sock: socket.socket | None = None
    self._item_socks: dict[str, socket.socket] = {}
    self._items: dict[str, dict[str, Any]] = {}
    self._item_seq: dict[tuple[str, str], int] = {}

    # Derived outputs consumed by NaviServer / ATC / TURZX HUD
    self.road_limit: dict[str, Any] | None = None
    self.traffic_signal: dict[str, Any] | None = None
    self.tbt: dict[str, Any] | None = None
    self.lane_guidance: dict[str, Any] = extract_v2_lane_guidance(None)
    self.route_curve: dict[str, Any] = compute_v2_route_curve_preview(None)[0]
    self.route_coords: list[dict[str, float]] = []
    self.off_route: bool = False
    self.guidance_active: bool = False

  def is_session_busy(self, requester_ip: str = "", busy_timeout_s: float = 25.0) -> bool:
    """Return True if a different active control client has communicated recently."""
    now = time.monotonic()
    with self.lock:
      if not self.connected or self._control_sock is None:
        return False
      if (now - self.last_rx_mono) > busy_timeout_s:
        return False
      if requester_ip and self.remote_ip and str(requester_ip) == str(self.remote_ip):
        return False
      return True

  def try_start_session(
    self,
    control_sock: socket.socket,
    app_version: str,
    client_ip: str,
    *,
    busy_timeout_s: float = 25.0,
  ) -> tuple[str, int] | None:
    """Atomically check busy ownership and install a new control session under one lock."""
    now = time.monotonic()
    old_sock: socket.socket | None = None
    with self.lock:
      if (
        self.connected
        and self._control_sock is not None
        and self._control_sock is not control_sock
        and (now - self.last_rx_mono) <= busy_timeout_s
        and not (client_ip and self.remote_ip and str(client_ip) == str(self.remote_ip))
      ):
        return None
      old_sock = self._control_sock
      self._control_sock = control_sock
      self.session_id = secrets.token_hex(8)
      self.manifest_revision = 1
      self.connected = True
      self.app_version = str(app_version or "")[:48]
      if client_ip:
        self.remote_ip = str(client_ip)
      self.last_rx_mono = now
      self.last_item_rx_mono = 0.0
      self.last_valid_mono = 0.0
      self.last_error = ""
      self._item_socks.clear()
      self._items.clear()
      self._item_seq.clear()
      self._recompute_locked(now, updated_item="")
      sid, rev = self.session_id, self.manifest_revision
    if old_sock is not None and old_sock is not control_sock:
      try:
        old_sock.close()
      except OSError:
        pass
    self._notify()
    return sid, rev

  def start_session(self, control_sock: socket.socket, app_version: str, client_ip: str) -> tuple[str, int]:
    now = time.monotonic()
    old_sock: socket.socket | None = None
    with self.lock:
      old_sock = self._control_sock
      self._control_sock = control_sock
      self.session_id = secrets.token_hex(8)
      self.manifest_revision = 1
      self.connected = True
      self.app_version = str(app_version or "")[:48]
      if client_ip:
        self.remote_ip = str(client_ip)
      self.last_rx_mono = now
      self.last_item_rx_mono = 0.0
      self.last_valid_mono = 0.0
      self.last_error = ""
      self._item_socks.clear()
      self._items.clear()
      self._item_seq.clear()
      self._recompute_locked(now, updated_item="")
      sid, rev = self.session_id, self.manifest_revision
    if old_sock is not None and old_sock is not control_sock:
      try:
        old_sock.close()
      except OSError:
        pass
    self._notify()
    return sid, rev

  def register_item_socket(self, session_id: str, name: str, item_sock: socket.socket) -> bool:
    with self.lock:
      if not self.connected or self.session_id != session_id:
        return False
      self._item_socks[name] = item_sock
      return True

  def on_item_closed(self, session_id: str, name: str, item_sock: socket.socket) -> None:
    changed = False
    with self.lock:
      if self.connected and self.session_id == session_id and self._item_socks.get(name) is item_sock:
        self._item_socks.pop(name, None)
        had_item = self._items.pop(name, None) is not None
        self._item_seq.pop(("json", name), None)
        if had_item:
          self._recompute_locked(time.monotonic(), updated_item=name, refresh_valid=False)
          changed = True
    if changed:
      self._notify()

  def touch_control(self, client_ip: str = "", session_id: str = "") -> None:
    with self.lock:
      if session_id and self.session_id != session_id:
        return
      self.last_rx_mono = time.monotonic()
      if client_ip:
        self.remote_ip = str(client_ip)

  def on_control_closed(self, session_id: str, control_sock: socket.socket | None = None) -> None:
    changed = False
    with self.lock:
      if session_id and self.session_id == session_id and (control_sock is None or self._control_sock is control_sock):
        self.connected = False
        self._control_sock = None
        self.session_id = ""
        self.manifest_revision = 0
        self.last_item_rx_mono = 0.0
        self.last_valid_mono = 0.0
        self._item_socks.clear()
        self._items.clear()
        self._item_seq.clear()
        self._recompute_locked(time.monotonic(), updated_item="")
        changed = True
    if changed:
      self._notify()

  def record_error(self, msg: str) -> None:
    with self.lock:
      self.rx_errors += 1
      self.last_error = str(msg or "")[:120]

  def ingest_item_update(
    self,
    *,
    path_kind: str,
    path_session_id: str,
    path_name: str,
    msg: dict[str, Any],
    client_ip: str = "",
  ) -> bool:
    if msg.get("type") != "item_update":
      return False
    if _safe_int(msg.get("protocol_version"), 0) != PROTOCOL_VERSION:
      return False

    kind = str(msg.get("kind") or "")
    name = str(msg.get("name") or "")
    sid = str(msg.get("session_id") or "")
    handle = _safe_int(msg.get("stream_handle"), 0)
    seq = _safe_int(msg.get("sequence"), 0)
    present = bool(msg.get("present", False))
    value = msg.get("value")

    if kind != path_kind or name != path_name or sid != path_session_id:
      return False
    if CATALOG_HANDLE_BY_KEY.get((kind, name)) != handle:
      return False
    if seq <= 0:
      return False

    if present:
      if name in JSON_ARRAY_NAMES:
        if not isinstance(value, list):
          return False
      elif not isinstance(value, dict):
        return False

    now = time.monotonic()
    with self.lock:
      if not self.connected or self.session_id != sid:
        return False
      seq_key = (kind, name)
      prev_seq = self._item_seq.get(seq_key, 0)
      # Allow monotonic increase, OR clean worker restart at seq == 1
      if seq <= prev_seq and seq != 1:
        return False
      self._item_seq[seq_key] = seq

      if present:
        self._items[name] = {
          "present": True,
          "sequence": seq,
          "value": value,
          "updated_mono": now,
        }
      else:
        self._items.pop(name, None)

      self.rx_packets += 1
      self.last_rx_mono = now
      self.last_item_rx_mono = now
      if client_ip:
        self.remote_ip = str(client_ip)
      self.last_error = ""
      self.last_raw_keys = sorted(self._items.keys())[:12]
      self.last_raw_preview = f"v2:{name} seq={seq} present={present}"
      self._expire_stale_locked(now)
      self._recompute_locked(now, updated_item=name)

    self._notify()
    return True

  def _expire_stale_locked(self, now: float) -> bool:
    expired: list[str] = []
    for name, rec in list(self._items.items()):
      if not isinstance(rec, dict):
        continue
      upd = float(rec.get("updated_mono", 0.0) or 0.0)
      max_age = TRAFFIC_SIGNAL_STALE_TIMEOUT_S if name == "traffic_signal" else JSON_ITEM_STALE_TIMEOUT_S
      if upd > 0.0 and (now - upd) > max_age:
        self._items.pop(name, None)
        expired.append(name)
    if expired:
      self._recompute_locked(now, updated_item="", refresh_valid=False)
      return True
    return False

  def expire_stale_items(self, now: float | None = None) -> bool:
    now_t = time.monotonic() if now is None else float(now)
    with self.lock:
      expired = self._expire_stale_locked(now_t)
    if expired:
      self._notify()
    return expired

  def _item_val(self, name: str) -> Any:
    rec = self._items.get(name)
    if not isinstance(rec, dict) or not rec.get("present"):
      return None
    return rec.get("value")

  def _recompute_locked(self, now: float, updated_item: str, *, refresh_valid: bool = True) -> None:
    nav_status = self._item_val("navigation_status")
    vehicle = self._item_val("vehicle")
    g_cur = self._item_val("guidance_current")
    g_next = self._item_val("guidance_next")
    lane_cur = self._item_val("lane_current")
    lane_ahead = self._item_val("lane_ahead")
    speed = self._item_val("speed")
    ts = self._item_val("traffic_signal")
    route = self._item_val("route")

    self.off_route = isinstance(nav_status, dict) and bool(nav_status.get("off_route", False))
    self.guidance_active = isinstance(nav_status, dict) and bool(nav_status.get("guidance_active", False))

    self.lane_guidance = extract_v2_lane_guidance(lane_cur, lane_ahead, nav_status)
    self.road_limit = convert_v2_speed_to_nda(speed, self.lane_guidance, vehicle, nav_status)
    if isinstance(speed, dict):
      spd_rec = self._items.get("speed")
      spd_upd = float(spd_rec.get("updated_mono", 0.0) or 0.0) if isinstance(spd_rec, dict) else 0.0
      self.last_speed_updated_mono = spd_upd if spd_upd > 0.0 else now
    else:
      self.last_speed_updated_mono = 0.0
    new_ts = convert_v2_traffic_signal_to_nda(ts)
    if new_ts is not None:
      ts_rec = self._items.get("traffic_signal")
      ts_upd = float(ts_rec.get("updated_mono", 0.0) or 0.0) if isinstance(ts_rec, dict) else 0.0
      self.last_ts_updated_mono = ts_upd if ts_upd > 0.0 else now
      self.traffic_signal = new_ts
    else:
      self.traffic_signal = None
      self.last_ts_updated_mono = 0.0

    tbt = extract_v2_tbt(g_cur, g_next, nav_status)
    if tbt.get("active"):
      self.tbt = tbt
      g_cur_rec = self._items.get("guidance_current")
      g_cur_upd = float(g_cur_rec.get("updated_mono", 0.0) or 0.0) if isinstance(g_cur_rec, dict) else 0.0
      self.last_tbt_updated_mono = g_cur_upd if g_cur_upd > 0.0 else now
    else:
      self.tbt = None
      self.last_tbt_updated_mono = 0.0

    self.route_curve, self.route_coords = compute_v2_route_curve_preview(route, vehicle, nav_status)

    has_meaningful = (
      (isinstance(self.road_limit, dict) and (
        self.road_limit.get("road_limit_speed", 0) > 0
        or (self.road_limit.get("cam_limit_speed", 0) > 0 and self.road_limit.get("cam_limit_speed_left_dist", 0) > 0)
        or (self.road_limit.get("cam_type") == 22 and self.road_limit.get("cam_limit_speed_left_dist", 0) > 0)
        or (self.road_limit.get("section_limit_speed", 0) > 0 and self.road_limit.get("section_left_dist", 0) > 0)
        or bool(self.road_limit.get("current_road_name"))
      ))
      or (self.traffic_signal is not None)
      or (self.tbt is not None)
      or bool(self.lane_guidance.get("active"))
      or bool(self.route_coords)
    )
    if has_meaningful and refresh_valid:
      self.last_valid_mono = now

  def snapshot(self, now: float | None = None, *, notify_on_expire: bool = True) -> dict[str, Any]:
    now_t = time.monotonic() if now is None else float(now)
    with self.lock:
      expired = self._expire_stale_locked(now_t)
      snap = {
        "listening": self.listening,
        "connected": self.connected,
        "session_id": self.session_id,
        "manifest_revision": self.manifest_revision,
        "app_version": self.app_version,
        "remote_ip": self.remote_ip,
        "rx_packets": self.rx_packets,
        "rx_errors": self.rx_errors,
        "last_rx_mono": self.last_rx_mono,
        "last_item_rx_mono": self.last_item_rx_mono,
        "last_valid_mono": self.last_valid_mono,
        "last_speed_updated_mono": self.last_speed_updated_mono,
        "last_ts_updated_mono": self.last_ts_updated_mono,
        "last_tbt_updated_mono": self.last_tbt_updated_mono,
        "last_error": self.last_error,
        "last_raw_keys": list(self.last_raw_keys),
        "last_raw_preview": self.last_raw_preview,
        "off_route": self.off_route,
        "guidance_active": self.guidance_active,
        "streams": sorted(self._items.keys()),
        "road_limit": dict(self.road_limit) if isinstance(self.road_limit, dict) else None,
        "traffic_signal": dict(self.traffic_signal) if isinstance(self.traffic_signal, dict) else None,
        "tbt": dict(self.tbt) if isinstance(self.tbt, dict) else None,
        "lane_guidance": dict(self.lane_guidance),
        "route_curve": dict(self.route_curve),
        "route_coords": list(self.route_coords),
      }
    if expired and notify_on_expire:
      self._notify()
    return snap

  def _notify(self) -> None:
    if self._on_update is not None:
      try:
        self._on_update(self)
      except Exception:
        pass


# ---------------------------------------------------------------------------
# 4. Minimal RFC 6455 WebSocket framing (pure stdlib)
# ---------------------------------------------------------------------------
def ws_accept_key(sec_ws_key: str) -> str:
  digest = hashlib.sha1((sec_ws_key.strip() + WS_GUID).encode("ascii")).digest()
  return base64.b64encode(digest).decode("ascii")


def ws_encode_frame(opcode: int, payload: bytes = b"") -> bytes:
  """Encode an unmasked server-to-client RFC 6455 frame."""
  n = len(payload)
  b0 = 0x80 | (opcode & 0x0F)
  if n <= 125:
    header = struct.pack("!BB", b0, n)
  elif n <= 65535:
    header = struct.pack("!BBH", b0, 126, n)
  else:
    header = struct.pack("!BBQ", b0, 127, n)
  return header + payload


def _recv_exact(sock: socket.socket, n: int) -> bytes:
  chunks: list[bytes] = []
  got = 0
  while got < n:
    chunk = sock.recv(min(65536, n - got))
    if not chunk:
      raise EOFError("socket closed")
    chunks.append(chunk)
    got += len(chunk)
  return b"".join(chunks)


def ws_read_handshake(sock: socket.socket) -> tuple[str, dict[str, str]]:
  buf = bytearray()
  while len(buf) < MAX_HANDSHAKE_BYTES:
    ch = sock.recv(4096)
    if not ch:
      raise EOFError("EOF during WebSocket handshake")
    buf.extend(ch)
    end = buf.find(b"\r\n\r\n")
    if end != -1:
      head = bytes(buf[:end]).decode("latin-1", errors="replace")
      lines = head.split("\r\n")
      if not lines:
        raise ValueError("empty HTTP request")
      parts = lines[0].split()
      if len(parts) < 2 or parts[0].upper() != "GET":
        raise ValueError("not a GET request")
      path = parts[1]
      headers: dict[str, str] = {}
      for line in lines[1:]:
        if ":" in line:
          k, v = line.split(":", 1)
          headers[k.strip().lower()] = v.strip()
      return path, headers
  raise ValueError("WebSocket handshake headers too large")


def ws_read_message(sock: socket.socket) -> tuple[int, bytes]:
  """Read one complete RFC 6455 message (reassembling fragmented frames)."""
  frag_opcode: int | None = None
  frag_buf = bytearray()

  while True:
    hdr = _recv_exact(sock, 2)
    b0, b1 = hdr[0], hdr[1]
    fin = bool(b0 & 0x80)
    opcode = b0 & 0x0F
    masked = bool(b1 & 0x80)
    length = b1 & 0x7F
    if length == 126:
      length = struct.unpack("!H", _recv_exact(sock, 2))[0]
    elif length == 127:
      length = struct.unpack("!Q", _recv_exact(sock, 8))[0]
    if length > MAX_WS_FRAME_BYTES:
      raise ValueError(f"WebSocket frame too large: {length}")

    mask_key = _recv_exact(sock, 4) if masked else None
    payload = bytearray(_recv_exact(sock, length)) if length > 0 else bytearray()
    if mask_key is not None and payload:
      m0, m1, m2, m3 = mask_key
      # Unrolled slice XOR is ~20x faster than byte-by-byte loop in CPython
      for off, mk in ((0, m0), (1, m1), (2, m2), (3, m3)):
        if mk:
          payload[off::4] = bytes(b ^ mk for b in payload[off::4])

    # Control frames (close=8, ping=9, pong=10) can appear mid-fragment and are never fragmented
    if opcode >= 0x08:
      return opcode, bytes(payload)

    if opcode == 0x00:
      if frag_opcode is None:
        raise ValueError("unexpected continuation frame")
      if len(frag_buf) + len(payload) > MAX_WS_FRAME_BYTES:
        raise ValueError("fragmented message too large")
      frag_buf.extend(payload)
      if fin:
        return frag_opcode, bytes(frag_buf)
    else:
      if fin:
        return opcode, bytes(payload)
      frag_opcode = opcode
      frag_buf = payload


# ---------------------------------------------------------------------------
# 5. Threaded TCP 7714 Server
# ---------------------------------------------------------------------------
class CarrotNaviV2Server(socketserver.ThreadingTCPServer):
  """Non-blocking threaded TCP 7714 WebSocket v2 server for CarrotNavi APK."""
  allow_reuse_address = True
  daemon_threads = True
  request_queue_size = 64

  def __init__(
    self,
    server_address: tuple[str, int],
    state: CarrotNaviV2State,
    stop_event: threading.Event | None = None,
    enabled_json_names: frozenset[str] = DEFAULT_ENABLED_JSON_NAMES,
  ) -> None:
    self.v2_state = state
    self.stop_event = stop_event or threading.Event()
    self.enabled_json_names = enabled_json_names
    super().__init__(server_address, CarrotNaviV2Handler)


class CarrotNaviV2Handler(socketserver.BaseRequestHandler):
  def _send_http_error(self, code: int, reason: str) -> None:
    try:
      resp = f"HTTP/1.1 {code} {reason}\r\nConnection: close\r\nContent-Length: 0\r\n\r\n"
      self.request.sendall(resp.encode("ascii"))
    except OSError:
      pass

  def _send_ws(self, opcode: int, payload: bytes = b"") -> bool:
    try:
      self.request.sendall(ws_encode_frame(opcode, payload))
      return True
    except OSError:
      return False

  def _send_ws_json(self, obj: dict[str, Any]) -> bool:
    raw = json.dumps(obj, separators=(",", ":"), ensure_ascii=False).encode("utf-8")
    return self._send_ws(0x01, raw)

  def handle(self) -> None:
    srv: CarrotNaviV2Server = self.server  # type: ignore[assignment]
    state = srv.v2_state
    client_ip = str(self.client_address[0]) if self.client_address else ""

    try:
      self.request.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    except OSError:
      pass

    try:
      self.request.settimeout(5.0)
      path, headers = ws_read_handshake(self.request)
    except Exception:
      return

    if not is_lan_peer(client_ip):
      self._send_http_error(403, "Forbidden: LAN peer required")
      return

    ws_key = headers.get("sec-websocket-key")
    if not ws_key or headers.get("upgrade", "").lower() != "websocket":
      self._send_http_error(400, "Bad Request")
      return

    m_ctrl = CONTROL_PATH_RE.match(path)
    m_item = ITEM_PATH_RE.match(path) if m_ctrl is None else None
    if m_ctrl is None and m_item is None:
      self._send_http_error(404, "Not Found")
      return

    if m_item is not None:
      path_kind, path_sid, path_name = m_item.group(1), m_item.group(2), m_item.group(3)
      if (path_kind, path_name) not in CATALOG_SET:
        self._send_http_error(404, "Unknown Stream")
        return
      with state.lock:
        valid_sid = state.connected and state.session_id == path_sid
      if not valid_sid:
        self._send_http_error(409, "Invalid Session")
        return

    accept = ws_accept_key(ws_key)
    handshake_resp = (
      "HTTP/1.1 101 Switching Protocols\r\n"
      "Upgrade: websocket\r\n"
      "Connection: Upgrade\r\n"
      f"Sec-WebSocket-Accept: {accept}\r\n\r\n"
    )
    try:
      self.request.sendall(handshake_resp.encode("ascii"))
    except OSError:
      return

    if m_ctrl is not None:
      app_ver = m_ctrl.group(1) or ""
      self._handle_control(srv, state, app_ver, client_ip)
    elif m_item is not None:
      self._handle_item(srv, state, m_item.group(1), m_item.group(2), m_item.group(3), client_ip)

  def _handle_control(
    self,
    srv: CarrotNaviV2Server,
    state: CarrotNaviV2State,
    app_version: str,
    client_ip: str,
  ) -> None:
    self.request.settimeout(CONTROL_SOCKET_TIMEOUT_S)
    session_id = ""
    last_activity = time.monotonic()
    next_ping = last_activity + CONTROL_PING_INTERVAL_S
    try:
      while not srv.stop_event.is_set():
        try:
          opcode, payload = ws_read_message(self.request)
        except socket.timeout:
          now = time.monotonic()
          if (now - last_activity) > CONTROL_IDLE_TIMEOUT_S:
            break
          if now >= next_ping:
            if not self._send_ws(0x09, b"npilot"):
              break
            next_ping = now + CONTROL_PING_INTERVAL_S
          continue

        last_activity = time.monotonic()
        if opcode == 0x08:  # Close
          self._send_ws(0x08, b"")
          break
        if opcode == 0x09:  # Ping -> Pong
          self._send_ws(0x0A, payload[:125])
          if session_id:
            state.touch_control(client_ip, session_id)
          continue
        if opcode == 0x0A:  # Pong
          if session_id:
            state.touch_control(client_ip, session_id)
          continue
        if opcode != 0x01:
          continue

        try:
          msg = json.loads(payload.decode("utf-8", errors="replace"))
        except Exception as exc:
          state.record_error(f"ctrl_json:{exc}")
          continue
        if not isinstance(msg, dict):
          continue

        mtype = str(msg.get("type") or "")
        if mtype == "requirements_query":
          if _safe_int(msg.get("protocol_version"), 0) != PROTOCOL_VERSION:
            state.record_error("unsupported_protocol_version")
            continue
          if _safe_int(msg.get("catalog_revision"), 0) != CATALOG_REVISION:
            state.record_error("unsupported_catalog_revision")
            continue
          ver = str(msg.get("app_version") or app_version or "")
          started = state.try_start_session(self.request, ver, client_ip)
          if started is None:
            state.record_error("receiver_busy")
            # WS Close frame code 1013 (Try Again Later)
            self._send_ws(0x08, (1013).to_bytes(2, "big") + b"receiver_busy")
            break
          session_id, rev = started
          manifest = build_v2_manifest(
            session_id=session_id,
            revision=rev,
            enabled_json_names=srv.enabled_json_names,
            metrics_enabled=False,
          )
          if not self._send_ws_json(manifest):
            break
        elif mtype == "manifest_rejected":
          state.record_error(f"manifest_rejected:{msg.get('error', '')}")
        elif mtype == "protocol_error":
          state.record_error(f"proto_err:{msg.get('code', '')}:{msg.get('message', '')}")
        else:
          if session_id:
            state.touch_control(client_ip, session_id)
    except (EOFError, OSError):
      pass
    except Exception as exc:
      state.record_error(f"ctrl:{exc}")
    finally:
      if session_id:
        state.on_control_closed(session_id, self.request)

  def _handle_item(
    self,
    srv: CarrotNaviV2Server,
    state: CarrotNaviV2State,
    path_kind: str,
    path_sid: str,
    path_name: str,
    client_ip: str,
  ) -> None:
    self.request.settimeout(ITEM_SOCKET_TIMEOUT_S)
    last_item_activity = time.monotonic()
    if path_kind == "json":
      if not state.register_item_socket(path_sid, path_name, self.request):
        return
    try:
      while not srv.stop_event.is_set():
        with state.lock:
          still_valid = state.connected and state.session_id == path_sid
        if not still_valid:
          break
        try:
          opcode, payload = ws_read_message(self.request)
        except socket.timeout:
          if (time.monotonic() - last_item_activity) > CONTROL_IDLE_TIMEOUT_S:
            break
          continue

        last_item_activity = time.monotonic()

        if opcode == 0x08:  # Close
          self._send_ws(0x08, b"")
          break
        if opcode == 0x09:  # Ping -> Pong
          self._send_ws(0x0A, payload[:125])
          continue
        if opcode == 0x0A:
          continue
        if opcode != 0x01 or path_kind != "json":
          continue

        try:
          msg = json.loads(payload.decode("utf-8", errors="replace"))
        except Exception as exc:
          state.record_error(f"item_json:{path_name}:{exc}")
          continue
        if not isinstance(msg, dict):
          continue

        state.ingest_item_update(
          path_kind=path_kind,
          path_session_id=path_sid,
          path_name=path_name,
          msg=msg,
          client_ip=client_ip,
        )
    except (EOFError, OSError):
      pass
    except Exception as exc:
      state.record_error(f"item:{path_name}:{exc}")
    finally:
      if path_kind == "json":
        state.on_item_closed(path_sid, path_name, self.request)


def start_carrot_navi_v2_server(
  state: CarrotNaviV2State,
  *,
  host: str = "0.0.0.0",
  port: int = CARROT_NAVI_V2_PORT,
  stop_event: threading.Event | None = None,
  enabled_json_names: frozenset[str] = DEFAULT_ENABLED_JSON_NAMES,
) -> CarrotNaviV2Server | None:
  try:
    srv = CarrotNaviV2Server(
      (host, int(port)),
      state=state,
      stop_event=stop_event,
      enabled_json_names=enabled_json_names,
    )
    with state.lock:
      state.listening = True
      state.last_error = ""
    th = threading.Thread(
      target=srv.serve_forever,
      kwargs={"poll_interval": 0.5},
      name="carrot_navi_v2_7714",
      daemon=True,
    )
    th.start()
    return srv
  except Exception as exc:
    with state.lock:
      state.listening = False
      state.last_error = f"bind{port}:{exc}"[:120]
    return None
