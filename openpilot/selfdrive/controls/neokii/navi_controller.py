#!/usr/bin/env python3
import json
import math
import os
import select
import signal
import socket
import socketserver
import struct
import subprocess
import sys
import threading
import time
from collections import deque
from threading import Thread

import numpy as np
import openpilot.cereal.messaging as messaging
from openpilot.common.constants import CV
from openpilot.common.numpy_fast import clip, interp, mean
from openpilot.common.params import Params
from openpilot.common.realtime import Ratekeeper, set_core_affinity

try:
  import fcntl
except ImportError:
  fcntl = None

try:
  from openpilot.selfdrive.controls.neokii.ev4_adas_navi import read_ev4_adas_navi_shm
except Exception:
  def read_ev4_adas_navi_shm(*_args, **_kwargs):
    return None

try:
  from openpilot.selfdrive.controls.ntune import ntune_scc_get
except Exception:
  def ntune_scc_get(_key):
    return 1.0

try:
  from openpilot.common.npilot_error_log import append_cits_diag_record
except Exception:
  def append_cits_diag_record(_record, max_bytes=0):
    return None

from openpilot.selfdrive.controls.neokii.carrot_navi_v2 import (
  CARROT_NAVI_V2_PORT,
  CarrotNaviV2State,
  start_carrot_navi_v2_server,
)
from openpilot.selfdrive.controls.neokii.ev4_feature_diag import log_feature_event
from openpilot.selfdrive.controls.neokii.ev4_long_enhancements import SpeedRamp
from openpilot.selfdrive.controls.neokii.ev4_section_avg import Ev4FusedSectionAverage

CAMERA_SPEED_FACTOR = 1.05
ROAD_LIMIT_SERVICE = b'EON:ROAD_LIMIT_SERVICE:v2'
REAR_CAMERA_TYPES = {75, 76, 86, 87, 88, 89}
NAVI_ACTIVE_NONE = 0
NAVI_ACTIVE_EXTERNAL_NDA = 1
NAVI_ACTIVE_EXTERNAL_HDA = 2
NAVI_ACTIVE_STOCK_ADASIS = 3
NDA_TIMEOUT_S = 6.0
NDA_EMPTY_GRACE_S = 10.0
NMIRROR_TBT_TIMEOUT_S = 18.0
NAVI_NDA_STATUS_SHM_PATH = "/dev/shm/navi_nda_status.json"
FLAT_NDA_ROAD_KEYS = (
  "road_limit_speed",
  "cam_limit_speed",
  "cam_limit_speed_left_dist",
  "cam_type",
  "section_limit_speed",
  "section_left_dist",
  "current_road_name",
  "is_highway",
  "is_nda2",
)
CAMEL_NDA_KEY_ALIASES = {
  "roadLimitSpeed": "road_limit_speed",
  "camLimitSpeed": "cam_limit_speed",
  "camLimitSpeedLeftDist": "cam_limit_speed_left_dist",
  "camType": "cam_type",
  "sectionLimitSpeed": "section_limit_speed",
  "sectionLeftDist": "section_left_dist",
  "sectionAvgSpeed": "section_avg_speed",
  "sectionLeftTime": "section_left_time",
  "sectionAdjustSpeed": "section_adjust_speed",
  "camSpeedFactor": "cam_speed_factor",
  "currentRoadName": "current_road_name",
  "isHighway": "is_highway",
  "isNda2": "is_nda2",
}
CARROT_ROAD_KEYS = (
  "nRoadLimitSpeed",
  "nSdiType",
  "nSdiSpeedLimit",
  "nSdiDist",
  "nSdiBlockType",
  "nSdiBlockSpeed",
  "nSdiBlockDist",
  "nSdiPlusType",
  "nSdiPlusSpeedLimit",
  "nSdiPlusDist",
  "szPosRoadName",
  "roadcate",
)
CARROT_LINK_KEYS = CARROT_ROAD_KEYS + (
  "carrotIndex",
  "carrotCmd",
  "goalPosX",
  "vpPosPointLat",
  "nTBTTurnType",
  "nTBTDist",
  "latitude",
)
CARROT_POINT_CAM_TYPES = frozenset({0, 1, 2, 7, 8, 75, 76, 86, 87, 88, 89})
CARROT_TBT_TURN_MAP = {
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
terminate_flag = threading.Event()
_NDA_SHM_CACHE_MTIME = None
_NDA_SHM_CACHE_DATA = None


def _safe_int(val, default=0):
  try:
    v = float(val)
    return int(round(v)) if math.isfinite(v) else default
  except (TypeError, ValueError, OverflowError):
    return default


def _safe_float(val, default=0.0):
  try:
    v = float(val)
    return v if math.isfinite(v) else default
  except (TypeError, ValueError):
    return default


def _normalize_nda_road_dict(raw: dict) -> dict:
  if not any(k in raw for k in CAMEL_NDA_KEY_ALIASES):
    return raw
  out = dict(raw)
  for camel_k, snake_k in CAMEL_NDA_KEY_ALIASES.items():
    if camel_k in raw and snake_k not in out:
      out[snake_k] = raw[camel_k]
  return out


def _summarize_raw_packet(json_obj: dict) -> tuple[list[str], str]:
  """Return compact key summary and sanitized preview string (<=180 chars) for live NDA/Naver diagnostics."""
  keys: list[str] = []
  for k in json_obj.keys():
    ks = str(k)
    if ks not in keys:
      keys.append(ks)
    if len(keys) >= 12:
      break
  rl = json_obj.get("road_limit")
  if isinstance(rl, dict):
    for k in rl.keys():
      ks = f"rl.{k}"
      if ks not in keys:
        keys.append(ks)
      if len(keys) >= 18:
        break
  try:
    preview = json.dumps(json_obj, separators=(",", ":"), ensure_ascii=False)
  except Exception:
    preview = str(keys)
  if len(preview) > 180:
    preview = preview[:177] + "..."
  return keys, preview


def extract_road_limit_dict(json_obj):
  """Extract road_limit payload from nested {'road_limit': {...}} or flat/CamelCase NDA JSON."""
  if not isinstance(json_obj, dict):
    return None
  rl = json_obj.get("road_limit")
  if isinstance(rl, dict):
    return _normalize_nda_road_dict(rl)
  rl_camel = json_obj.get("roadLimit")
  if isinstance(rl_camel, dict):
    return _normalize_nda_road_dict(rl_camel)
  if any(k in json_obj for k in FLAT_NDA_ROAD_KEYS) or any(k in json_obj for k in CAMEL_NDA_KEY_ALIASES):
    return _normalize_nda_road_dict(json_obj)
  return None


def extract_traffic_signal_dict(json_obj):
  """Extract normalized Neokii traffic_signal dict from NDA or CarrotLink JSON."""
  if not isinstance(json_obj, dict):
    return None
  raw = json_obj.get("traffic_signal")
  if not isinstance(raw, dict):
    raw = json_obj.get("trafficLight")
  if not isinstance(raw, dict):
    if any(k in json_obj for k in ("isRedLightOn", "isLeftLightOn", "isGreenLightOn",
                                   "redLightOn", "leftLightOn", "greenLightOn")):
      raw = json_obj
    else:
      return None
  return {
    "isGreenLightOn": bool(raw.get("isGreenLightOn", raw.get("greenLightOn", False))),
    "isLeftLightOn": bool(raw.get("isLeftLightOn", raw.get("leftLightOn", False))),
    "isRedLightOn": bool(raw.get("isRedLightOn", raw.get("redLightOn", False))),
    "greenLightRemainTime": max(0, _safe_int(raw.get("greenLightRemainTime", 0))),
    "leftLightRemainTime": max(0, _safe_int(raw.get("leftLightRemainTime", 0))),
    "redLightRemainTime": max(0, _safe_int(raw.get("redLightRemainTime", 0))),
    "distance": max(0, _safe_int(raw.get("distance", raw.get("tsDistance", raw.get("signalDistance", 0))))),
  }


def _clean_tbt_str(val) -> str:
  s = str(val or "").strip()
  return "" if s.lower() in ("null", "none") else s


def extract_carrotlink_tbt(json_obj) -> dict | None:
  """Extract structured TBT (turn direction, distance, destination text) from CarrotLink UDP 7706 JSON."""
  if not isinstance(json_obj, dict):
    return None
  if not any(k in json_obj for k in ("nTBTTurnType", "nTBTDist", "szTBTMainText", "szNearDirName", "szFarDirName")):
    return None
  turn_type = _safe_int(json_obj.get("nTBTTurnType"), -1)
  dist_m = max(0, _safe_int(json_obj.get("nTBTDist"), 0))
  mapped = CARROT_TBT_TURN_MAP.get(turn_type)
  if mapped is None or dist_m <= 0:
    return {"active": False, "dir": "none", "dist_m": 0, "label": "", "next_dir": "none", "next_dist_m": 0, "source": "carrotlink"}
  tbt_dir, default_lbl = mapped
  near_txt = _clean_tbt_str(json_obj.get("szNearDirName"))
  far_txt = _clean_tbt_str(json_obj.get("szFarDirName"))
  main_txt = _clean_tbt_str(json_obj.get("szTBTMainText"))
  if near_txt and far_txt and far_txt != near_txt:
    label = f"{near_txt} ({far_txt})"
  else:
    label = near_txt or main_txt or far_txt or default_lbl
  next_turn = _safe_int(json_obj.get("nTBTTurnTypeNext"), -1)
  next_dist = max(0, _safe_int(json_obj.get("nTBTDistNext"), 0))
  next_mapped = CARROT_TBT_TURN_MAP.get(next_turn)
  next_dir = next_mapped[0] if (next_mapped is not None and next_dist > 0) else "none"
  return {
    "active": True,
    "dir": tbt_dir,
    "dist_m": dist_m,
    "label": label[:44],
    "next_dir": next_dir,
    "next_dist_m": next_dist if next_dir != "none" else 0,
    "source": "carrotlink",
  }


def _map_nmirror_maneuver_dir(raw_type, raw_modifier=None, text_hint: str = "") -> tuple[str, str]:
  """Map nMirrorOS / Android Auto / Mapbox maneuver (type, modifier, Korean text) -> (canonical_dir, default_label)."""
  # 1) Numeric Tmap / Kakao turn code (same table as CarrotLink)
  if isinstance(raw_type, (int, float)) and not isinstance(raw_type, bool):
    ti = _safe_int(raw_type, -1)
    if ti in CARROT_TBT_TURN_MAP:
      return CARROT_TBT_TURN_MAP[ti]
  elif isinstance(raw_type, str) and raw_type.strip().isdigit():
    ti = int(raw_type.strip())
    if ti in CARROT_TBT_TURN_MAP:
      return CARROT_TBT_TURN_MAP[ti]

  t_s = str(raw_type or "").strip().lower().replace("_", " ").replace("-", " ")
  m_s = str(raw_modifier or "").strip().lower().replace("_", " ").replace("-", " ")
  hint = str(text_hint or "").strip()

  # 2) Roundabout / rotary (with optional Korean clock exit "9시" -> rotary_9)
  if any(k in t_s for k in ("roundabout", "rotary")) or ("회전교차로" in hint or "로터리" in hint):
    for clk in range(12, 0, -1):
      if f"{clk}시" in hint:
        return (f"rotary_{clk}", f"{clk}시 방향 회전교차로")
    return ("roundabout", "회전교차로")

  if "uturn" in t_s or "u turn" in t_s or "uturn" in m_s or "u turn" in m_s or "유턴" in hint:
    return ("uturn", "유턴")
  if "toll" in t_s or "요금소" in hint or "톨게이트" in hint:
    return ("toll", "톨게이트")
  if t_s in ("arrive", "destination", "dest") or "목적지" in hint or "도착" in hint:
    return ("dest", "목적지 도착")

  is_fork_type = any(k in t_s for k in ("fork", "off ramp", "on ramp", "ramp", "exit", "merge"))
  if m_s in ("slight left", "sharp left", "left"):
    if is_fork_type or m_s == "slight left":
      return ("fork_left", "좌측 분기" if is_fork_type else "좌측 방향")
    return ("left", "급좌회전" if m_s == "sharp left" else "좌회전")
  if m_s in ("slight right", "sharp right", "right"):
    if is_fork_type or m_s == "slight right":
      return ("fork_right", "우측 분기" if is_fork_type else "우측 방향")
    return ("right", "급우회전" if m_s == "sharp right" else "우회전")
  if t_s == "left":
    return ("left", "좌회전")
  if t_s == "right":
    return ("right", "우회전")
  if is_fork_type:
    if "좌" in hint or "left" in t_s:
      return ("fork_left", "좌측 출구")
    if "우" in hint or "right" in t_s:
      return ("fork_right", "우측 출구")
  if m_s == "straight" or t_s in ("continue", "straight", "depart", "new name"):
    return ("straight", "직진")

  # 3) Korean primary/secondary text fallback
  if "좌회전" in hint:
    return ("left", "좌회전")
  if "우회전" in hint:
    return ("right", "우회전")
  if any(k in hint for k in ("좌측 출구", "좌측 분기", "좌측 진출", "좌측 방향", "왼쪽")):
    return ("fork_left", "좌측 분기")
  if any(k in hint for k in ("우측 출구", "우측 분기", "우측 진출", "우측 방향", "오른쪽", "IC", "JC", "분기점")):
    return ("fork_right", "우측 분기")
  if "직진" in hint:
    return ("straight", "직진")
  return ("none", "")


def extract_nmirror_route_tbt(json_obj) -> dict | None:
  """Extract structured TBT from nMirrorOS / NDA TCP 2845 navInstruction JSON (or inline NDA TBT dict)."""
  if not isinstance(json_obj, dict):
    return None
  src = json_obj
  for wrap_k in ("instruction", "navInstruction", "tbt"):
    if isinstance(json_obj.get(wrap_k), dict):
      src = json_obj[wrap_k]
      break

  if not any(k in src for k in (
    "maneuverDistance", "maneuverPrimaryText", "maneuverSecondaryText",
    "maneuvers", "allManeuvers", "maneuverType", "maneuverModifier", "type", "modifier",
  )):
    return None

  primary_txt = _clean_tbt_str(src.get("maneuverPrimaryText") or src.get("primaryText") or src.get("label"))
  secondary_txt = _clean_tbt_str(src.get("maneuverSecondaryText") or src.get("secondaryText"))
  combined_hint = f"{primary_txt} {secondary_txt}".strip()

  dist_m = max(0, _safe_int(src.get("maneuverDistance", src.get("dist_m", src.get("distance", 0))), 0))
  raw_maneuvers = src.get("maneuvers") if isinstance(src.get("maneuvers"), list) else (
    src.get("allManeuvers") if isinstance(src.get("allManeuvers"), list) else []
  )
  m0 = raw_maneuvers[0] if (raw_maneuvers and isinstance(raw_maneuvers[0], dict)) else {}

  raw_type = src.get("type")
  if raw_type is None:
    raw_type = src.get("maneuverType")
  if raw_type is None:
    raw_type = m0.get("type")
  raw_mod = src.get("modifier")
  if raw_mod is None:
    raw_mod = src.get("maneuverModifier")
  if raw_mod is None:
    raw_mod = m0.get("modifier")

  tbt_dir, default_lbl = _map_nmirror_maneuver_dir(raw_type, raw_mod, combined_hint)
  if tbt_dir == "none" and m0:
    tbt_dir, default_lbl = _map_nmirror_maneuver_dir(m0.get("type"), m0.get("modifier"), combined_hint)
  if dist_m <= 0 and m0:
    dist_m = max(0, _safe_int(m0.get("distance", 0), 0))

  if tbt_dir == "none" or dist_m <= 0:
    return {
      "active": False,
      "dir": "none",
      "dist_m": 0,
      "label": "",
      "next_dir": "none",
      "next_dist_m": 0,
      "source": "nmirror",
    }

  if primary_txt and default_lbl and default_lbl not in primary_txt and len(primary_txt) <= 16:
    label = f"{primary_txt} · {default_lbl}" if tbt_dir in ("left", "right", "fork_left", "fork_right", "uturn") else primary_txt
  else:
    label = primary_txt or secondary_txt or default_lbl

  next_dir = "none"
  next_dist = 0
  if len(raw_maneuvers) >= 2 and isinstance(raw_maneuvers[1], dict):
    m_nx = raw_maneuvers[1]
    nx_d, _ = _map_nmirror_maneuver_dir(m_nx.get("type"), m_nx.get("modifier"), "")
    nx_dist = max(0, _safe_int(m_nx.get("distance", 0), 0))
    if nx_d != "none" and nx_dist > 0:
      next_dir = nx_d
      next_dist = nx_dist

  return {
    "active": True,
    "dir": tbt_dir,
    "dist_m": int(dist_m),
    "label": label[:32],
    "next_dir": next_dir,
    "next_dist_m": int(next_dist),
    "source": "nmirror",
    "primary_text": primary_txt[:40],
    "secondary_text": secondary_txt[:40],
    "distance_remaining_m": max(0, _safe_int(src.get("distanceRemaining", 0), 0)),
    "time_remaining_s": max(0, _safe_int(src.get("timeRemaining", 0), 0)),
  }


def _map_carrot_cam_type(sdi_type: int) -> int:
  """Map CarrotLink/Tmap nSdiType codes to openpilot naviData.camType."""
  if sdi_type == 0:
    return 2  # 신호과속
  if sdi_type in (3, 4):
    return 4  # 구간단속
  return int(sdi_type)


# Korean Road Traffic Act SDI hazard/enforcement zone codes (Tmap / Naver Map / CarrotLink)
KOREA_LAW_SDI_ZONE_MAP: dict[int, str] = {
  9: "bus_lane_zone",
  10: "variable_lane_zone",
  11: "shoulder_cam_zone",
  12: "no_cutin_zone",
  19: "railroad_zone",
  20: "school_zone",
  24: "tunnel_zone",
  53: "underpass_zone",
  58: "bridge_zone",
  65: "tunnel_no_lc_zone",
}
KOREA_LAW_ZONE_MAX_DIST_M = 280.0


def extract_korea_law_zones(road_limit: dict | None) -> dict[str, bool]:
  """Extract active Korean Road Traffic Act lane-change restriction zones from NDA / CarrotLink road_limit."""
  zones: dict[str, bool] = {
    "bus_lane_zone": False,
    "variable_lane_zone": False,
    "shoulder_cam_zone": False,
    "no_cutin_zone": False,
    "railroad_zone": False,
    "school_zone": False,
    "tunnel_zone": False,
    "underpass_zone": False,
    "bridge_zone": False,
    "tunnel_no_lc_zone": False,
  }
  if not isinstance(road_limit, dict):
    return zones
  raw_zones = road_limit.get("law_zones")
  if isinstance(raw_zones, dict):
    for k in zones:
      if raw_zones.get(k):
        zones[k] = True
  # Also inspect primary NDA cam_type + distance directly (NDA passes Tmap sdiType in cam_type)
  pairs: list[tuple[int, float]] = [
    (_safe_int(road_limit.get("cam_type"), -1), _safe_float(road_limit.get("cam_limit_speed_left_dist"), 0.0)),
    (_safe_int(road_limit.get("raw_sdi_type"), -1), _safe_float(road_limit.get("raw_sdi_dist"), 0.0)),
    (_safe_int(road_limit.get("raw_sdi_plus_type"), -1), _safe_float(road_limit.get("raw_sdi_plus_dist"), 0.0)),
    (_safe_int(road_limit.get("sdiType"), -1), _safe_float(road_limit.get("sdiDist"), 0.0)),
  ]
  for code, dist in pairs:
    zkey = KOREA_LAW_SDI_ZONE_MAP.get(code)
    if zkey is None:
      continue
    # Active inside zone (dist <= 0 when code is live) OR approaching within 280 m
    if dist <= KOREA_LAW_ZONE_MAX_DIST_M:
      zones[zkey] = True
      if zkey == "tunnel_no_lc_zone":
        zones["tunnel_zone"] = True
        zones["no_cutin_zone"] = True
  return zones


def convert_carrotlink_to_nda(json_obj):
  """Convert a CarrotLink UDP 7706 JSON packet into (road_limit_dict, traffic_signal_dict, is_carrot_packet).

  Heartbeat/GPS-only CarrotLink packets (e.g. carrotIndex/latitude without SDI keys)
  return (None, traffic_signal, True) so callers refresh liveness without clearing
  previously received road/camera state.
  """
  if not isinstance(json_obj, dict):
    return None, None, False

  has_road_keys = any(k in json_obj for k in CARROT_ROAD_KEYS)
  ts_dict = extract_traffic_signal_dict(json_obj)
  is_carrot = has_road_keys or any(k in json_obj for k in CARROT_LINK_KEYS)
  if not is_carrot:
    return None, ts_dict, False
  if not has_road_keys:
    return None, ts_dict, True

  raw_lim = _safe_int(json_obj.get("nRoadLimitSpeed"), 0)
  if raw_lim > 200:
    raw_lim = _safe_int((raw_lim - 20) / 10.0, 0)
  road_limit_speed = raw_lim if (10 <= raw_lim <= 150) else 0

  roadcate_raw = json_obj.get("roadcate")
  roadcate = _safe_int(roadcate_raw, -1) if roadcate_raw is not None else -1
  is_highway = roadcate in (0, 1)

  road_name = str(json_obj.get("szPosRoadName") or "").strip()
  if road_name.lower() in ("null", "none"):
    road_name = ""

  sdi_type = _safe_int(json_obj.get("nSdiType"), -1)
  sdi_speed = max(0, _safe_int(json_obj.get("nSdiSpeedLimit"), 0))
  sdi_dist = max(0.0, _safe_float(json_obj.get("nSdiDist"), 0.0))
  block_type = _safe_int(json_obj.get("nSdiBlockType"), -1)
  block_speed = max(0, _safe_int(json_obj.get("nSdiBlockSpeed"), 0))
  block_dist = max(0, _safe_int(json_obj.get("nSdiBlockDist"), 0))

  plus_type = _safe_int(json_obj.get("nSdiPlusType"), -1)
  plus_speed = max(0, _safe_int(json_obj.get("nSdiPlusSpeedLimit"), 0))
  plus_dist = max(0.0, _safe_float(json_obj.get("nSdiPlusDist"), 0.0))
  plus_block_type = _safe_int(json_obj.get("nSdiPlusBlockType"), -1)
  plus_block_speed = max(0, _safe_int(json_obj.get("nSdiPlusBlockSpeed"), 0))
  plus_block_dist = max(0, _safe_int(json_obj.get("nSdiPlusBlockDist"), 0))

  sec_speed = 0
  sec_dist = 0
  if block_type in (1, 2, 3) and block_dist > 0:
    sec_speed = block_speed if block_speed > 0 else sdi_speed
    sec_dist = block_dist
  elif plus_block_type in (1, 2, 3) and plus_block_dist > 0:
    sec_speed = plus_block_speed if plus_block_speed > 0 else plus_speed
    sec_dist = plus_block_dist
  elif sdi_type in (3, 4) and sdi_speed > 0 and sdi_dist > 0.0:
    sec_speed = sdi_speed
    sec_dist = int(round(sdi_dist))

  cam_type = 0
  cam_speed = 0
  cam_dist = 0.0
  if sdi_type in CARROT_POINT_CAM_TYPES and sdi_speed > 0 and sdi_dist > 0.0:
    cam_type = _map_carrot_cam_type(sdi_type)
    cam_speed = sdi_speed
    cam_dist = sdi_dist
  elif block_type in (2, 3) or sdi_type in (3, 4):
    if sec_speed > 0 and sec_dist > 0:
      cam_type = 4
  elif plus_type in CARROT_POINT_CAM_TYPES and plus_speed > 0 and plus_dist > 0.0:
    cam_type = _map_carrot_cam_type(plus_type)
    cam_speed = plus_speed
    cam_dist = plus_dist
  elif (sdi_type == 22 or plus_type == 22) and not is_highway:
    bump_dist = sdi_dist if (sdi_type == 22 and sdi_dist > 0.0) else (
      plus_dist if (plus_type == 22 and plus_dist > 0.0) else 0.0
    )
    if bump_dist > 0.0:
      cam_type = 22
      cam_speed = 30
      cam_dist = bump_dist

  road_limit = {
    "road_limit_speed": road_limit_speed,
    "is_highway": is_highway,
    "cam_type": cam_type,
    "cam_limit_speed": cam_speed,
    "cam_limit_speed_left_dist": cam_dist,
    "raw_sdi_type": sdi_type,
    "raw_sdi_dist": sdi_dist,
    "raw_sdi_plus_type": plus_type,
    "raw_sdi_plus_dist": plus_dist,
    "section_limit_speed": sec_speed if (sec_speed > 0 and sec_dist > 0) else 0,
    "section_left_dist": sec_dist if (sec_speed > 0 and sec_dist > 0) else 0,
    "section_avg_speed": 0,
    "section_left_time": 0,
    "section_adjust_speed": False,
    "cam_speed_factor": CAMERA_SPEED_FACTOR,
    "current_road_name": road_name,
    "is_nda2": False,
  }
  road_limit["law_zones"] = extract_korea_law_zones(road_limit)
  return road_limit, ts_dict, True


def resolve_external_protocol(
  nda_active: int,
  nda_road_limit,
  nda_traffic_signal,
  nda_last_updated: float,
  nda_last_valid_mono: float,
  carrot_active: int,
  carrot_road_limit,
  carrot_traffic_signal,
  carrot_last_updated: float,
  carrot_last_valid_mono: float,
  now: float,
  empty_grace_s: float = NDA_EMPTY_GRACE_S,
  *,
  v2_connected: bool = False,
  v2_road_limit=None,
  v2_traffic_signal=None,
  v2_last_updated: float = 0.0,
  v2_last_valid_mono: float = 0.0,
):
  """Select active external protocol: live CarrotNavi v2 > live NDA > live CarrotLink > standby v2 > standby NDA > standby CarrotLink."""
  grace = max(float(empty_grace_s), NDA_TIMEOUT_S)
  v2_on = bool(v2_connected)
  v2_live = v2_on and (
    has_external_navi_data(v2_road_limit, v2_traffic_signal) or
    (v2_last_valid_mono > 0.0 and (now - v2_last_valid_mono) <= grace)
  )
  nda_code = _safe_int(nda_active, 0)
  nda_on = nda_code in (NAVI_ACTIVE_EXTERNAL_NDA, NAVI_ACTIVE_EXTERNAL_HDA)
  nda_live = nda_on and (
    has_external_navi_data(nda_road_limit, nda_traffic_signal) or
    (nda_last_valid_mono > 0.0 and (now - nda_last_valid_mono) <= grace)
  )
  carrot_code = _safe_int(carrot_active, 0)
  carrot_on = carrot_code in (NAVI_ACTIVE_EXTERNAL_NDA, NAVI_ACTIVE_EXTERNAL_HDA)
  carrot_live = carrot_on and (
    has_external_navi_data(carrot_road_limit, carrot_traffic_signal) or
    (carrot_last_valid_mono > 0.0 and (now - carrot_last_valid_mono) <= grace)
  )

  if v2_live:
    return "carrotnavi_v2", NAVI_ACTIVE_EXTERNAL_NDA, v2_road_limit, v2_traffic_signal, v2_last_updated, v2_last_valid_mono
  if nda_live:
    return "nda", nda_code, nda_road_limit, nda_traffic_signal, nda_last_updated, nda_last_valid_mono
  if carrot_live:
    return "carrotlink", carrot_code, carrot_road_limit, carrot_traffic_signal, carrot_last_updated, carrot_last_valid_mono
  if v2_on:
    return "carrotnavi_v2", NAVI_ACTIVE_EXTERNAL_NDA, v2_road_limit, v2_traffic_signal, v2_last_updated, v2_last_valid_mono
  if nda_on:
    return "nda", nda_code, nda_road_limit, nda_traffic_signal, nda_last_updated, nda_last_valid_mono
  if carrot_on:
    return "carrotlink", carrot_code, carrot_road_limit, carrot_traffic_signal, carrot_last_updated, carrot_last_valid_mono
  return "none", NAVI_ACTIVE_NONE, None, None, 0.0, 0.0


def _select_local_ip_for_target(target_ip: str, ifaces: list[dict]) -> str:
  if not ifaces:
    return "0.0.0.0"
  try:
    tgt_i = struct.unpack("!I", socket.inet_aton(target_ip))[0]
    for info in ifaces:
      ip_i = struct.unpack("!I", socket.inet_aton(info["ip"]))[0]
      mask_i = struct.unpack("!I", socket.inet_aton(info.get("mask", "255.255.255.0")))[0]
      if (ip_i & mask_i) == (tgt_i & mask_i):
        return str(info["ip"])
  except Exception:
    pass
  for info in ifaces:
    if info.get("iface") == "wlan0":
      return str(info["ip"])
  return str(ifaces[0]["ip"])


def build_carrot_discovery_payload(
  local_ip: str,
  version: str = "0.11.3",
  is_onroad: bool = False,
  v_ego_kph: int = 0,
  v_cruise_kph: float = 0.0,
  car_cruise_kph: float = 0.0,
  controls_active: bool = False,
  sdi_dist: int = 0,
) -> bytes:
  """Build CarrotMan-compatible UDP 7705 discovery/status JSON for CarrotLink."""
  payload = {
    "Carrot2": str(version or "0.11.3"),
    "IsOnroad": bool(is_onroad),
    "CarrotRouteActive": False,
    "ip": str(local_ip or "0.0.0.0"),
    "port": Port.CARROT_RECEIVE_PORT,
    "navi_debug": 0,
    "navi_http_port": Port.CARROT_NAVI_HTTP_PORT,
    "log_carrot": "",
    "v_cruise_kph": float(v_cruise_kph),
    "carcruiseSpeed": float(car_cruise_kph),
    "v_ego_kph": int(v_ego_kph),
    "tbt_dist": 0,
    "sdi_dist": int(sdi_dist),
    "active": bool(controls_active),
    "xState": 0,
    "trafficState": 0,
  }
  return json.dumps(payload, separators=(",", ":")).encode("utf-8")


def has_external_navi_data(road_limit, traffic_signal=None) -> bool:
  """Return True when external NDA (Tmap / Naver Map) carries live visible road/camera/signal data."""
  if isinstance(road_limit, dict):
    if _safe_int(road_limit.get("road_limit_speed", 0)) > 0:
      return True
    cam_type = _safe_int(road_limit.get("cam_type", 0))
    cam_spd = _safe_int(road_limit.get("cam_limit_speed", 0))
    cam_dist = _safe_float(road_limit.get("cam_limit_speed_left_dist", 0.0), 0.0)
    if cam_spd > 0 and cam_dist > 0.0:
      return True
    if cam_type == 22 and cam_dist > 0.0:
      return True
    if cam_type in REAR_CAMERA_TYPES and cam_spd > 0:
      hold_dist = _safe_float(road_limit.get("cam_rear_hold_dist", 0.0), 0.0)
      if hold_dist > 0.0 and cam_dist > -hold_dist:
        return True
    if _safe_int(road_limit.get("section_limit_speed", 0)) > 0 and _safe_int(road_limit.get("section_left_dist", 0)) > 0:
      return True
    if str(road_limit.get("current_road_name", "") or "").strip():
      return True
  if isinstance(traffic_signal, dict) and _safe_int(traffic_signal.get("distance", 0)) > 0:
    if (traffic_signal.get("isRedLightOn") or traffic_signal.get("isLeftLightOn") or
        traffic_signal.get("isGreenLightOn")):
      return True
  return False


def _adasis_has_meaningful_data(adasis, car_nav_speed_limit=0) -> bool:
  if _safe_int(car_nav_speed_limit) > 0:
    return True
  if not isinstance(adasis, dict) or not adasis.get("available"):
    return False
  if _safe_int(adasis.get("speed_limit_kph", 0)) > 0:
    return True
  if _safe_int(adasis.get("cam_speed_kph", 0)) > 0 and _safe_float(adasis.get("cam_dist_m", 0.0)) > 0.0:
    return True
  if _safe_float(adasis.get("bump_dist_m", 0.0)) > 0.0:
    return True
  if _safe_int(adasis.get("section_speed_kph", 0)) > 0 and _safe_float(adasis.get("section_dist_m", 0.0)) > 0.0:
    return True
  return False


def resolve_navi_source(
  ext_active: int,
  road_limit,
  traffic_signal,
  last_valid_data_mono: float,
  now: float,
  adasis,
  car_nav_speed_limit: int = 0,
  stock_backup_enabled: bool = True,
  empty_grace_s: float = NDA_EMPTY_GRACE_S,
) -> tuple[str, int]:
  """Resolve navigation priority:
  1. External NDA (Tmap / Naver Map) when active and delivering fresh non-empty data
  2. Stock EV4 Navi (ccNC ADASIS + 0x364) when NDA is unavailable or not visible/empty
  3. External NDA standby (connected without road data while stock navi is also empty) or none
  """
  ext_code = _safe_int(ext_active, 0)
  ext_on = ext_code in (NAVI_ACTIVE_EXTERNAL_NDA, NAVI_ACTIVE_EXTERNAL_HDA)
  ext_has_data = ext_on and (
    has_external_navi_data(road_limit, traffic_signal) or
    (last_valid_data_mono > 0.0 and (now - last_valid_data_mono) <= max(float(empty_grace_s), NDA_TIMEOUT_S))
  )
  if ext_has_data:
    return "external", ext_code

  if stock_backup_enabled:
    adasis_ok = isinstance(adasis, dict) and bool(adasis.get("available"))
    adasis_val = _adasis_has_meaningful_data(adasis, car_nav_speed_limit)
    if (not ext_on and (adasis_ok or _safe_int(car_nav_speed_limit) > 0)) or (ext_on and adasis_val):
      return "stock_adasis", NAVI_ACTIVE_STOCK_ADASIS

  if ext_on:
    return "external_standby", ext_code
  return "none", NAVI_ACTIVE_NONE


def _read_proc_gateways(path: str = "/proc/net/route") -> list[str]:
  gateways: list[str] = []
  try:
    with open(path, "r", encoding="utf-8", errors="ignore") as f:
      lines = f.readlines()[1:]
    for line in lines:
      parts = line.strip().split()
      if len(parts) < 4:
        continue
      gw_hex = parts[2]
      flags = int(parts[3], 16)
      if not (flags & 0x2) or gw_hex == "00000000":
        continue
      ip_str = socket.inet_ntoa(struct.pack("<I", int(gw_hex, 16)))
      if not ip_str.startswith("127.") and ip_str not in gateways:
        gateways.append(ip_str)
  except Exception:
    pass
  return gateways


def _read_proc_arp_neighbors(path: str = "/proc/net/arp") -> list[str]:
  neighbors: list[str] = []
  try:
    with open(path, "r", encoding="utf-8", errors="ignore") as f:
      lines = f.readlines()[1:]
    for line in lines:
      parts = line.strip().split()
      if len(parts) < 4:
        continue
      ip_str, _hw_type, flags_hex, mac = parts[0], parts[1], parts[2], parts[3]
      try:
        flags = int(flags_hex, 16)
      except ValueError:
        flags = 0
      if flags == 0 or mac == "00:00:00:00:00:00" or ip_str.startswith("127."):
        continue
      if ip_str not in neighbors:
        neighbors.append(ip_str)
  except Exception:
    pass
  return neighbors


def discover_network_targets() -> dict:
  """Discover all active non-loopback IPv4 interfaces, subnet broadcasts, gateways, and live ARP peers."""
  ifaces = []
  broadcasts: list[str] = []
  local_ips: set[str] = set()

  iface_names: list[str] = []
  try:
    if os.path.isdir("/sys/class/net"):
      iface_names = sorted(n for n in os.listdir("/sys/class/net") if n != "lo")
  except Exception:
    iface_names = []
  if not iface_names:
    iface_names = ["wlan0", "wlan1", "ap0", "usb0", "rndis0", "eth0", "br0"]

  if fcntl is not None:
    try:
      with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        for iface in iface_names:
          try:
            req = struct.pack('256s', iface[:15].encode('utf-8'))
            ip = socket.inet_ntoa(fcntl.ioctl(s.fileno(), 0x8915, req)[20:24])
            if ip.startswith("127.") or ip == "0.0.0.0":
              continue
            local_ips.add(ip)
            try:
              mask = socket.inet_ntoa(fcntl.ioctl(s.fileno(), 0x891b, req)[20:24])
            except Exception:
              mask = "255.255.255.0"
            try:
              brd = socket.inet_ntoa(fcntl.ioctl(s.fileno(), 0x8919, req)[20:24])
            except Exception:
              ip_i = struct.unpack("!I", socket.inet_aton(ip))[0]
              mask_i = struct.unpack("!I", socket.inet_aton(mask))[0]
              brd = socket.inet_ntoa(struct.pack("!I", ip_i | (~mask_i & 0xFFFFFFFF)))
            ifaces.append({"iface": iface, "ip": ip, "mask": mask, "brd": brd})
            if brd and brd != "0.0.0.0" and brd not in broadcasts:
              broadcasts.append(brd)
          except Exception:
            continue
    except Exception:
      pass

  if broadcasts and "255.255.255.255" not in broadcasts:
    broadcasts.append("255.255.255.255")

  gateways = [ip for ip in _read_proc_gateways() if ip not in local_ips]
  neighbors = [ip for ip in _read_proc_arp_neighbors() if ip not in local_ips and ip not in gateways]
  return {
    "ifaces": ifaces,
    "broadcasts": broadcasts,
    "gateways": gateways,
    "neighbors": neighbors,
    "local_ips": sorted(local_ips),
  }


def write_navi_nda_status_shm(payload: dict, path: str = NAVI_NDA_STATUS_SHM_PATH) -> bool:
  parent = os.path.dirname(path)
  if not parent or not os.path.isdir(parent):
    return False
  tmp_path = f"{path}.tmp.{os.getpid()}"
  try:
    with open(tmp_path, "w", encoding="utf-8") as f:
      f.write(json.dumps(payload, separators=(",", ":"), ensure_ascii=False))
    os.replace(tmp_path, path)
    return True
  except Exception:
    try:
      if os.path.exists(tmp_path):
        os.unlink(tmp_path)
    except Exception:
      pass
    return False


def read_navi_nda_status_shm(path: str = NAVI_NDA_STATUS_SHM_PATH, max_age_s: float = 6.0) -> dict | None:
  global _NDA_SHM_CACHE_MTIME, _NDA_SHM_CACHE_DATA
  try:
    st = os.stat(path)
  except OSError:
    return None
  if max_age_s > 0.0 and (time.time() - st.st_mtime) > max_age_s:
    return None
  if _NDA_SHM_CACHE_MTIME == st.st_mtime and _NDA_SHM_CACHE_DATA is not None:
    return _NDA_SHM_CACHE_DATA
  try:
    with open(path, "r", encoding="utf-8") as f:
      data = json.load(f)
    if isinstance(data, dict):
      _NDA_SHM_CACHE_MTIME = st.st_mtime
      _NDA_SHM_CACHE_DATA = data
      return data
  except Exception:
    return None
  return None


def _is_stock_adasis_enabled() -> bool:
  try:
    return float(ntune_scc_get("ev4StockAdasisLimit")) >= 0.5
  except Exception:
    return True


def _is_camera_tsr_enabled() -> bool:
  try:
    return float(ntune_scc_get("ev4CameraTsrLimit")) >= 0.5
  except Exception:
    return True


def _is_section_active_control_enabled() -> bool:
  try:
    return float(ntune_scc_get("sectionActiveControl")) >= 0.5
  except Exception:
    return True


def _select_adasis_cam_or_bump(
  cam_speed: int,
  cam_dist: float,
  bump_dist: float,
  is_highway: bool,
) -> str:
  """Pick closer actionable ADASIS hazard: never let a distant camera (e.g. 1935 m) hide a close 120 m speed bump."""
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


def _adasis_cam_type(cam_kind: int, is_rear: bool = False) -> int:
  """Map EV4 ADASIS camera kind/rear flag to openpilot naviData.camType."""
  if is_rear:
    return 76 if cam_kind == 1 else 75
  if cam_kind == 1:
    return 2
  if cam_kind == 3:
    return 7
  return 1


def camera_distance(cam_type, distance, hold_distance, travel, source_age=0., v_ego=0.):
  """Normalize v2 signed camera distance for existing positive-distance consumers."""
  if cam_type in REAR_CAMERA_TYPES and hold_distance is not None:
    try:
      distance, hold_distance, source_age = float(distance), float(hold_distance), float(source_age)
      if not all(math.isfinite(v) for v in (distance, hold_distance, source_age, travel, v_ego)) or \
         hold_distance <= 0 or source_age < 0:
        return 0, False
      current = distance - (max(travel, 0.) + source_age * max(v_ego, 0.))
      if current < -hold_distance:
        return 0, False
      passed = current <= 0.
      remaining = hold_distance + current if passed else current
      return min(max(math.ceil(remaining), 1), 32767), passed
    except (TypeError, ValueError, OverflowError):
      return 0, False
  # Legacy senders retain their existing positive-distance contract.
  return int(max(distance - travel, 0)) if distance > 0 else 0, False


class RearCameraMotion:
  """One publisher-owned source sample; heartbeats never restart its travel."""
  def __init__(self):
    self.key = None
    self.last_time = 0.
    self.last_speed = 0.
    self.travel = 0.

  def update(self, cam_type, distance, hold, source_id, received_at, now, age, speed):
    if cam_type not in REAR_CAMERA_TYPES or hold is None:
      self.key = None
      return camera_distance(cam_type, distance, hold, max(now - received_at, 0.) * speed)
    try:
      distance, hold, age, speed = float(distance), float(hold), float(age), float(speed)
      if not all(math.isfinite(v) for v in (distance, hold, age, speed, received_at, now)) or hold <= 0 or age < 0:
        raise ValueError('Invalid rear sample')
      speed = max(speed, 0.)
      key = (source_id if source_id is not None else received_at, cam_type, distance, hold)
      if key != self.key:
        self.travel = (max(now - received_at, 0.) + age) * speed
        self.key = key
      else:
        self.travel += max(now - self.last_time, 0.) * (self.last_speed + speed) / 2.
      self.last_time, self.last_speed = now, speed
      return camera_distance(cam_type, distance, hold, self.travel)
    except (TypeError, ValueError, OverflowError):
      self.key = None
      return 0, False


class Port:
  BROADCAST_PORT = 2899
  RECEIVE_PORT = 3843
  ROUTE_RECEIVE_PORT = 2845
  LOCATION_PORT = BROADCAST_PORT
  CARROT_BROADCAST_PORT = 7705
  CARROT_RECEIVE_PORT = 7706
  CARROT_NAVI_HTTP_PORT = 7713
  CARROT_NAVI_V2_PORT = CARROT_NAVI_V2_PORT


class NaviServer:
  def __init__(self):
    self.sm = messaging.SubMaster(['gpsLocationExternal', 'carState'])

    # nPilot NDA (UDP 2899 / 3843) state
    self.json_road_limit = None
    self.json_traffic_signal = None
    self.active = 0
    self.last_updated = 0.0
    self.last_rl_updated = 0.0
    self.last_ts_updated = 0.0
    self.last_updated_active = 0.0
    self.last_valid_data_mono = 0.0
    self.last_exception = None
    self.lock = threading.Lock()
    self.remote_addr = None

    # CarrotLink (UDP 7705 / 7706) state
    self.carrot_json_road_limit = None
    self.carrot_json_traffic_signal = None
    self.carrot_tbt = None
    self.carrot_tbt_updated = 0.0
    self.carrot_active = 0
    self.carrot_last_updated = 0.0
    self.carrot_last_rl_updated = 0.0
    self.carrot_last_ts_updated = 0.0
    self.carrot_last_updated_active = 0.0
    self.carrot_last_valid_data_mono = 0.0
    self.carrot_remote_addr = None
    self.carrot_rx_packets = 0
    self.carrot_rx_errors = 0
    self.carrot_last_rx_mono = 0.0
    self.carrot_last_remote_ip = ""
    self.carrot_last_error_msg = ""
    self.carrot_broadcast_count = 0

    # nMirrorOS / NDA Route & TBT (TCP 2845) state
    self.nmirror_tbt = None
    self.nmirror_tbt_updated = 0.0
    self.route_listening = False
    self.route_rx_packets = 0
    self.route_rx_errors = 0
    self.route_remote_ip = ""
    self.route_last_rx_mono = 0.0
    self.route_last_raw_keys: list[str] = []
    self.route_last_raw_preview = ""
    self.route_last_error_msg = ""
    self.route_coords_count = 0
    self._route_pm = None

    # CarrotNavi WebSocket v2 (TCP 7714) state
    self.carrot_v2_state = CarrotNaviV2State(on_update=self._on_carrot_v2_update)
    self._last_v2_route_sig: tuple | None = None

    self.remote_gps_addr = None
    self.last_time_location = 0
    self.nobsd_running = False
    self.v_ego = 0.0
    self.v_cruise_kph = 0.0
    self.set_speed_kph = 0.0
    self.car_cruise_kph = 0.0
    self.controls_active = False
    self.is_onroad = False
    self.pub_cam_dist_m = 0
    self.car_nav_speed_limit = 0
    self._cits_rx_log_state = {}
    self._unknown_nda_logged: set[str] = set()
    self.location = None
    try:
      ver = Params().get("Version")
      if isinstance(ver, bytes):
        ver = ver.decode("utf-8", errors="ignore").strip()
      self.version_str = str(ver or "0.11.3").strip() or "0.11.3"
    except Exception:
      self.version_str = "0.11.3"

    # NDA live reception & discovery diagnostics
    self.rx_packets = 0
    self.rx_errors = 0
    self.nda_empty_packets = 0
    self.last_rx_mono = 0.0
    self.last_remote_ip = ""
    self.last_error_msg = ""
    self.last_raw_keys: list[str] = []
    self.last_raw_preview = ""
    self.last_raw_active: int | None = None
    self.broadcast_count = 0
    self.broadcast_ifaces: list[str] = []
    self.broadcast_gateways: list[str] = []
    self.broadcast_addrs: list[str] = []

    broadcast = Thread(target=self.broadcast_thread, daemon=True)
    broadcast.start()

    base_dir = os.path.dirname(os.path.abspath(__file__))
    for daemon_name in ('ngpsd', 'nobsd'):
      daemon_path = os.path.join(base_dir, daemon_name)
      try:
        proc = subprocess.Popen([daemon_path])
        if daemon_name == 'nobsd':
          self.nobsd_running = proc.poll() is None
      except OSError:
        pass

    update = Thread(target=self.update_thread, args=[self.sm], daemon=True)
    update.start()

    self.gps_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    gps_thread = Thread(target=self.gps_thread, daemon=True)
    gps_thread.start()

  def gps_thread(self):
    rk = Ratekeeper(3.0, print_delay_threshold=None)
    while not terminate_flag.is_set():
      self.gps_timer()
      rk.keep_time()

  def gps_timer(self):
    try:
      if self.remote_gps_addr is not None:
        with self.lock:
          location = self.location

        if location is not None:
          json_location = json.dumps({"location": [
            location.latitude,
            location.longitude,
            location.altitude,
            location.speed,
            location.bearingDeg,
            location.horizontalAccuracy,
            location.unixTimestampMillis,
            location.verticalAccuracy,
            location.bearingAccuracyDeg,
            location.speedAccuracy,
          ]})

          address = (self.remote_gps_addr[0], Port.LOCATION_PORT)
          self.gps_socket.sendto(json_location.encode(), address)
    except Exception:
      self.remote_gps_addr = None

  def get_broadcast_address(self):
    targets = discover_network_targets()
    if targets["broadcasts"]:
      return targets["broadcasts"][0]
    return None

  def broadcast_thread(self):
    targets = None
    frame = 0
    scan_half = 0

    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
      try:
        try:
          sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        except Exception:
          pass

        while not terminate_flag.is_set():
          try:
            with self.lock:
              nda_linked = self.active in (NAVI_ACTIVE_EXTERNAL_NDA, NAVI_ACTIVE_EXTERNAL_HDA) and self.remote_addr is not None
              carrot_linked = self.carrot_active in (NAVI_ACTIVE_EXTERNAL_NDA, NAVI_ACTIVE_EXTERNAL_HDA) and self.carrot_remote_addr is not None
              carrot_remote_ip = self.carrot_remote_addr[0] if self.carrot_remote_addr is not None else ""
              is_onroad = self.is_onroad
              v_ego_kph = int(round(max(self.v_ego, 0.0) * 3.6))
              v_cruise_kph = self.v_cruise_kph
              car_cruise_kph = self.car_cruise_kph
              controls_active = self.controls_active
              sdi_dist = self.pub_cam_dist_m
              version_str = self.version_str

            if targets is None or frame % 5 == 0:
              targets = discover_network_targets()
              with self.lock:
                self.broadcast_ifaces = [f"{i['iface']}:{i['ip']}" for i in targets["ifaces"]]
                self.broadcast_gateways = list(targets["gateways"])
                self.broadcast_addrs = list(targets["broadcasts"])

            # --- 1) nPilot NDA discovery (UDP 2899) every 2s when unlinked ---
            if (not nda_linked) and (frame % 2 == 0):
              msg = ROAD_LIMIT_SERVICE
              sent_any = False
              for ip in targets["gateways"]:
                try:
                  sock.sendto(msg, (ip, Port.BROADCAST_PORT))
                  sent_any = True
                except OSError:
                  pass
              for brd in targets["broadcasts"]:
                try:
                  sock.sendto(msg, (brd, Port.BROADCAST_PORT))
                  sent_any = True
                except OSError:
                  pass
              for ip in targets["neighbors"]:
                try:
                  sock.sendto(msg, (ip, Port.BROADCAST_PORT))
                  sent_any = True
                except OSError:
                  pass
              # Paced periodic fallback scan: only after 10s unlinked, 5 hosts/loop through .1..254, >=60s between sweeps
              carrot_v2_conn = bool(self.carrot_v2_state.snapshot().get("connected", False))
              now_scan_m = time.monotonic()
              if (not carrot_v2_conn) and frame >= 10:
                next_sw = float(getattr(self, "_nmirror_next_sweep_mono", 0.0) or 0.0)
                scan_idx = int(getattr(self, "_nmirror_scan_idx", 1) or 1)
                if scan_idx > 254:
                  if now_scan_m >= next_sw:
                    scan_idx = 1
                    self._nmirror_scan_idx = 1
                    self._nmirror_scan_half = scan_half
                    scan_half += 1
                if 1 <= scan_idx <= 254:
                  if not hasattr(self, "_nmirror_scan_half"):
                    self._nmirror_scan_half = scan_half
                    scan_half += 1
                  local_set = set(targets["local_ips"])
                  already = set(targets["gateways"]) | set(targets["neighbors"]) | local_set
                  end_idx = min(255, scan_idx + 5)
                  for info in targets["ifaces"]:
                    try:
                      ip_bytes = bytearray(socket.inet_aton(info["ip"]))
                    except OSError:
                      continue
                    if info.get("mask") == "255.255.254.0" and (getattr(self, "_nmirror_scan_half", 0) % 2 == 1):
                      ip_bytes[2] ^= 1
                    prefix = bytes(ip_bytes[:-1])
                    for host_i in range(scan_idx, end_idx):
                      if terminate_flag.is_set():
                        break
                      cand = socket.inet_ntoa(prefix + bytes([host_i]))
                      if cand in already:
                        continue
                      try:
                        sock.sendto(msg, (cand, Port.BROADCAST_PORT))
                      except OSError:
                        pass
                  self._nmirror_scan_idx = end_idx
                  if end_idx > 254:
                    self._nmirror_next_sweep_mono = now_scan_m + 60.0
              if sent_any:
                with self.lock:
                  self.broadcast_count += 1

            # --- 2) CarrotLink discovery / status keepalive (UDP 7705) every 1s ---
            ifaces = targets["ifaces"]
            if ifaces:
              sent_carrot = False
              if carrot_linked and carrot_remote_ip:
                lip = _select_local_ip_for_target(carrot_remote_ip, ifaces)
                cmsg = build_carrot_discovery_payload(
                  local_ip=lip, version=version_str, is_onroad=is_onroad,
                  v_ego_kph=v_ego_kph, v_cruise_kph=v_cruise_kph,
                  car_cruise_kph=car_cruise_kph, controls_active=controls_active,
                  sdi_dist=sdi_dist,
                )
                try:
                  sock.sendto(cmsg, (carrot_remote_ip, Port.CARROT_BROADCAST_PORT))
                  sent_carrot = True
                except OSError:
                  pass
              else:
                # Broadcast per active interface with that interface's own IP, plus gateways & live ARP peers
                payload_cache: dict[str, bytes] = {}
                def _cmsg_for(lip_str: str) -> bytes:
                  if lip_str not in payload_cache:
                    payload_cache[lip_str] = build_carrot_discovery_payload(
                      local_ip=lip_str, version=version_str, is_onroad=is_onroad,
                      v_ego_kph=v_ego_kph, v_cruise_kph=v_cruise_kph,
                      car_cruise_kph=car_cruise_kph, controls_active=controls_active,
                      sdi_dist=sdi_dist,
                    )
                  return payload_cache[lip_str]

                sent_dsts: set[str] = set()
                for info in ifaces:
                  brd = info.get("brd")
                  if brd and brd != "0.0.0.0" and brd not in sent_dsts:
                    try:
                      sock.sendto(_cmsg_for(info["ip"]), (brd, Port.CARROT_BROADCAST_PORT))
                      sent_dsts.add(brd)
                      sent_carrot = True
                    except OSError:
                      pass
                primary_ip = _select_local_ip_for_target(targets["gateways"][0] if targets["gateways"] else ifaces[0]["ip"], ifaces)
                if "255.255.255.255" not in sent_dsts:
                  try:
                    sock.sendto(_cmsg_for(primary_ip), ("255.255.255.255", Port.CARROT_BROADCAST_PORT))
                    sent_dsts.add("255.255.255.255")
                    sent_carrot = True
                  except OSError:
                    pass
                for ip in targets["gateways"]:
                  if ip not in sent_dsts:
                    try:
                      sock.sendto(_cmsg_for(_select_local_ip_for_target(ip, ifaces)), (ip, Port.CARROT_BROADCAST_PORT))
                      sent_dsts.add(ip)
                      sent_carrot = True
                    except OSError:
                      pass
                if frame % 2 == 0:
                  for ip in targets["neighbors"]:
                    if ip not in sent_dsts:
                      try:
                        sock.sendto(_cmsg_for(_select_local_ip_for_target(ip, ifaces)), (ip, Port.CARROT_BROADCAST_PORT))
                        sent_dsts.add(ip)
                        sent_carrot = True
                      except OSError:
                        pass
              if sent_carrot:
                with self.lock:
                  self.carrot_broadcast_count += 1
          except Exception:
            pass

          time.sleep(1.0)
          frame += 1
      except Exception:
        pass

  def update_thread(self, sm):
    rk = Ratekeeper(10, print_delay_threshold=None)

    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
      while not terminate_flag.is_set():
        sm.update(0)

        if sm.updated['gpsLocationExternal']:
          loc = sm['gpsLocationExternal']
          with self.lock:
            self.location = loc

        if sm.updated['carState']:
          cs = sm['carState']
          v_ego = float(cs.vEgo)
          nav_lim = _safe_int(getattr(getattr(cs, 'exState', None), 'navSpeedLimit', 0), 0)
          cs_cruise = getattr(cs, 'cruiseState', None)
          car_cruise_kph = float(getattr(cs_cruise, 'speed', 0.0) or 0.0) * 3.6 if cs_cruise is not None else 0.0
          v_cruise_kph = float(getattr(cs, 'vCruise', 0.0) or 0.0)
          if v_cruise_kph <= 0.0:
            v_cruise_kph = car_cruise_kph
          # Uncapped driver set speed (excludes SpeedLimiter/curve/lead caps so section avg never ratchets downward)
          ctrl_active = bool(getattr(cs_cruise, 'enabled', False)) if cs_cruise is not None else False
          raw_max_kph = float(getattr(getattr(cs, 'exState', None), 'cruiseMaxSpeed', 0.0) or 0.0)
          raw_clu_kph = float(getattr(cs, 'vCruiseCluster', 0.0) or 0.0)
          if 0.0 < raw_max_kph < 250.0:
            set_speed_kph = raw_max_kph
          elif 0.0 < raw_clu_kph < 250.0:
            set_speed_kph = raw_clu_kph
          elif ctrl_active and 0.0 < car_cruise_kph < 250.0:
            set_speed_kph = car_cruise_kph
          else:
            set_speed_kph = 0.0
          with self.lock:
            self.v_ego = v_ego
            self.v_cruise_kph = v_cruise_kph
            self.set_speed_kph = set_speed_kph
            self.car_cruise_kph = car_cruise_kph
            self.controls_active = ctrl_active
            self.car_nav_speed_limit = max(0, nav_lim)
          try:
            data_in_bytes = struct.pack('!f', v_ego)
            sock.sendto(data_in_bytes, ('127.0.0.1', 3847))
          except Exception:
            pass

        rk.keep_time()

  def send_sdp(self, sock):
    try:
      with self.lock:
        addr = self.remote_addr
      if addr is not None:
        sock.sendto(ROAD_LIMIT_SERVICE, (addr[0], Port.BROADCAST_PORT))
    except Exception:
      pass

  def _ingest_nda_json(self, json_obj: dict, sender_addr, sock=None) -> bool:
    ret = True
    if 'request_gps' in json_obj:
      try:
        if _safe_int(json_obj['request_gps'], 0) == 1:
          self.remote_gps_addr = sender_addr
        else:
          self.remote_gps_addr = None
        ret = False
      except Exception:
        pass

    if 'echo' in json_obj:
      try:
        if sock is not None:
          echo = json.dumps(json_obj["echo"])
          sock.sendto(echo.encode(), (sender_addr[0], Port.BROADCAST_PORT))
        ret = False
      except Exception:
        pass

    road_limit_in = extract_road_limit_dict(json_obj)
    traffic_signal_in = extract_traffic_signal_dict(json_obj)
    has_active_key = 'active' in json_obj
    is_nda_pkt = has_active_key or (road_limit_in is not None) or (traffic_signal_in is not None)
    raw_keys, raw_preview = _summarize_raw_packet(json_obj)

    now_mono = time.monotonic()
    with self.lock:
      self.last_raw_keys = raw_keys
      self.last_raw_preview = raw_preview
      if is_nda_pkt:
        self.remote_addr = sender_addr
        self.rx_packets += 1
        self.last_rx_mono = now_mono
        self.last_remote_ip = str(sender_addr[0])
        self.last_error_msg = ""

      explicit_inactive = False
      if has_active_key:
        try:
          act_raw = _safe_int(json_obj['active'], 0)
          self.last_raw_active = act_raw
          if act_raw <= 0:
            self.active = 0
            self.last_updated_active = now_mono
            explicit_inactive = True
            self.json_road_limit = None
            self.json_traffic_signal = None
            self.last_rl_updated = 0.0
            self.last_ts_updated = 0.0
            self.last_valid_data_mono = 0.0
          else:
            # Normalize any positive external active (>=1) into NDA(1) or HDA(2) so non-standard app codes (e.g. 3/4) are never dropped.
            self.active = NAVI_ACTIVE_EXTERNAL_HDA if act_raw == NAVI_ACTIVE_EXTERNAL_HDA else NAVI_ACTIVE_EXTERNAL_NDA
            self.last_updated_active = now_mono
        except Exception:
          pass

      if road_limit_in is not None and not explicit_inactive:
        self.json_road_limit = road_limit_in
        self.last_updated = now_mono
        self.last_rl_updated = now_mono
        self.last_updated_active = now_mono

      if traffic_signal_in is not None and not explicit_inactive:
        self.json_traffic_signal = traffic_signal_in
        self.last_updated = now_mono
        self.last_ts_updated = now_mono
        self.last_updated_active = now_mono

      # Log unseen nMirrorOS JSON key names (never values, capped at 64 keys) once per boot
      unknown_logged = getattr(self, "_unknown_nda_logged", None)
      if unknown_logged is None:
        unknown_logged = set()
        self._unknown_nda_logged = unknown_logged
      if is_nda_pkt and isinstance(json_obj, dict) and len(unknown_logged) < 64:
        known = {
          "active", "road_limit", "roadLimit", "traffic_signal", "trafficSignal",
          "request_gps", "echo", "road_limit_speed", "cam_limit_speed",
          "cam_limit_speed_left_dist", "cam_type", "section_limit_speed",
          "section_left_dist", "section_avg_speed", "section_left_time",
          "section_adjust_speed", "is_highway", "is_nda2", "current_road_name",
          "cam_speed_factor", "tbt", "direction", "distance", "turn_type",
        }
        new_keys = [str(k)[:40] for k in json_obj.keys() if str(k) not in known and str(k) not in unknown_logged]
        if new_keys:
          for k in new_keys[:64 - len(unknown_logged)]:
            unknown_logged.add(k)
          log_feature_event("navi", "nmirror_unknown_keys", keys=new_keys[:16])

      if not explicit_inactive and has_external_navi_data(self.json_road_limit, self.json_traffic_signal):
        if self.active <= 0:
          self.active = NAVI_ACTIVE_EXTERNAL_NDA
          self.last_updated_active = now_mono
        if self.active in (NAVI_ACTIVE_EXTERNAL_NDA, NAVI_ACTIVE_EXTERNAL_HDA):
          self.last_valid_data_mono = now_mono
      elif is_nda_pkt and not explicit_inactive:
        self.nda_empty_packets += 1

      # Also capture inline TBT if nMirrorOS / NDA embeds turn fields directly in UDP 3843 JSON
      inline_tbt = extract_nmirror_route_tbt(json_obj) or extract_carrotlink_tbt(json_obj)
      if inline_tbt is not None:
        if explicit_inactive or not inline_tbt.get("active"):
          self.nmirror_tbt = None
          self.nmirror_tbt_updated = 0.0
        else:
          inline_tbt["source"] = "nmirror"
          self.nmirror_tbt = inline_tbt
          self.nmirror_tbt_updated = now_mono
      nda_hwy = bool(self.json_road_limit.get("is_highway", False)) if isinstance(self.json_road_limit, dict) else False
    if explicit_inactive or traffic_signal_in is not None:
      self._maybe_log_cits_rx(
        "rx_nda",
        str(sender_addr[0]),
        None if explicit_inactive else traffic_signal_in,
        nda_hwy,
        now_mono,
      )
    return ret

  def _maybe_log_cits_rx(self, src: str, ip: str, ts_dict, is_highway: bool, now_mono: float) -> None:
    log_state = getattr(self, "_cits_rx_log_state", None)
    if log_state is None:
      log_state = {}
      self._cits_rx_log_state = log_state
    prev = log_state.get(src)
    has_sig = isinstance(ts_dict, dict) and (
      bool(ts_dict.get("isRedLightOn"))
      or bool(ts_dict.get("isGreenLightOn"))
      or bool(ts_dict.get("isLeftLightOn"))
      or _safe_int(ts_dict.get("distance", 0)) > 0
    )
    if not has_sig:
      if prev is not None and prev[1] != (False, False, False):
        log_state[src] = (now_mono, (False, False, False), 0)
        append_cits_diag_record({"src": src, "ev": "clear", "ip": ip})
      return

    lamps = (
      bool(ts_dict.get("isRedLightOn")),
      bool(ts_dict.get("isGreenLightOn")),
      bool(ts_dict.get("isLeftLightOn")),
    )
    dist = max(0, _safe_int(ts_dict.get("distance", 0)))
    if prev is not None:
      prev_t, prev_lamps, prev_dist = prev
      dist_jump = dist > (prev_dist + 20)
      if lamps == prev_lamps and not dist_jump and (now_mono - prev_t) < 1.0:
        return
    log_state[src] = (now_mono, lamps, dist)
    append_cits_diag_record({
      "src": src,
      "ip": ip,
      "r": lamps[0],
      "g": lamps[1],
      "l": lamps[2],
      "rs": max(0, _safe_int(ts_dict.get("redLightRemainTime", 0))),
      "gs": max(0, _safe_int(ts_dict.get("greenLightRemainTime", 0))),
      "ls": max(0, _safe_int(ts_dict.get("leftLightRemainTime", 0))),
      "dist": dist,
      "hwy": bool(is_highway),
    })

  def _ingest_carrot_json(self, json_obj: dict, sender_addr) -> bool:
    road_limit_in, traffic_signal_in, is_carrot_pkt = convert_carrotlink_to_nda(json_obj)
    tbt_in = extract_carrotlink_tbt(json_obj)
    if not is_carrot_pkt and tbt_in is None:
      # Fallback: if an app sends standard Neokii NDA JSON to port 7706, accept it cleanly too.
      if extract_road_limit_dict(json_obj) is not None or 'active' in json_obj:
        return self._ingest_nda_json(json_obj, sender_addr, sock=None)
      return False

    now_mono = time.monotonic()
    raw_keys, raw_preview = _summarize_raw_packet(json_obj)
    with self.lock:
      self.last_raw_keys = raw_keys
      self.last_raw_preview = raw_preview
      self.carrot_remote_addr = sender_addr
      self.carrot_rx_packets += 1
      self.carrot_last_rx_mono = now_mono
      self.carrot_last_remote_ip = str(sender_addr[0])
      self.carrot_last_error_msg = ""
      self.carrot_active = NAVI_ACTIVE_EXTERNAL_NDA
      self.carrot_last_updated_active = now_mono

      if road_limit_in is not None:
        self.carrot_json_road_limit = road_limit_in
        self.carrot_last_updated = now_mono
        self.carrot_last_rl_updated = now_mono
      if traffic_signal_in is not None:
        self.carrot_json_traffic_signal = traffic_signal_in
        self.carrot_last_updated = now_mono
        self.carrot_last_ts_updated = now_mono
      if tbt_in is not None:
        self.carrot_tbt = tbt_in if tbt_in.get("active") else None
        self.carrot_tbt_updated = now_mono if tbt_in.get("active") else 0.0
        self.carrot_last_updated = now_mono

      if has_external_navi_data(self.carrot_json_road_limit, self.carrot_json_traffic_signal):
        self.carrot_last_valid_data_mono = now_mono
      carrot_hwy = bool(self.carrot_json_road_limit.get("is_highway", False)) if isinstance(self.carrot_json_road_limit, dict) else False
    if traffic_signal_in is not None:
      self._maybe_log_cits_rx(
        "rx_carrot",
        str(sender_addr[0]),
        traffic_signal_in,
        carrot_hwy,
        now_mono,
      )
    return True

  def udp_recv(self, sock):
    return self.udp_recv_nda(sock)

  def udp_recv_nda(self, sock, wait_timeout: float = 1.0):
    ret = False
    try:
      if wait_timeout is not None:
        ready = select.select([sock], [], [], wait_timeout)
        ret = bool(ready[0])
      else:
        ret = True
      if ret:
        data, sender_addr = sock.recvfrom(8192)
        json_obj = json.loads(data.decode("utf-8", errors="ignore"))
        if not isinstance(json_obj, dict):
          raise ValueError("non-dict NDA packet")
        # Auto-detect CarrotLink JSON even if sent to port 3843
        if ('road_limit' not in json_obj and 'active' not in json_obj and
            extract_road_limit_dict(json_obj) is None and
            any(k in json_obj for k in CARROT_LINK_KEYS)):
          ret = self._ingest_carrot_json(json_obj, sender_addr)
        else:
          ret = self._ingest_nda_json(json_obj, sender_addr, sock=sock)
    except Exception as e:
      with self.lock:
        self.rx_errors += 1
        self.last_error_msg = str(e)[:120]

    return ret

  def udp_recv_carrot(self, sock, wait_timeout: float = 0.0):
    ret = False
    try:
      if wait_timeout is not None:
        ready = select.select([sock], [], [], wait_timeout)
        ret = bool(ready[0])
      else:
        ret = True
      if ret:
        data, sender_addr = sock.recvfrom(8192)
        json_obj = json.loads(data.decode("utf-8", errors="ignore"))
        if not isinstance(json_obj, dict):
          raise ValueError("non-dict CarrotLink packet")
        ret = self._ingest_carrot_json(json_obj, sender_addr)
    except Exception as e:
      with self.lock:
        self.carrot_rx_errors += 1
        self.carrot_last_error_msg = str(e)[:120]

    return ret

  def check(self):
    now = time.monotonic()
    with self.lock:
      rl_upd = float(getattr(self, "last_rl_updated", self.last_updated) or 0.0)
      if self.json_road_limit is not None and (now - rl_upd) > NDA_TIMEOUT_S:
        self.json_road_limit = None
        self.last_rl_updated = 0.0

      ts_upd = float(getattr(self, "last_ts_updated", 0.0) or 0.0)
      if self.json_traffic_signal is not None and (now - ts_upd) > 3.5:
        self.json_traffic_signal = None
        self.last_ts_updated = 0.0

      if now - self.last_updated_active > NDA_TIMEOUT_S:
        self.active = 0
        self.remote_addr = None
        self.last_valid_data_mono = 0.0

      c_rl_upd = float(getattr(self, "carrot_last_rl_updated", self.carrot_last_updated) or 0.0)
      if self.carrot_json_road_limit is not None and (now - c_rl_upd) > NDA_TIMEOUT_S:
        self.carrot_json_road_limit = None
        self.carrot_last_rl_updated = 0.0

      c_ts_upd = float(getattr(self, "carrot_last_ts_updated", 0.0) or 0.0)
      if self.carrot_json_traffic_signal is not None and (now - c_ts_upd) > 3.5:
        self.carrot_json_traffic_signal = None
        self.carrot_last_ts_updated = 0.0

      c_tbt_upd = float(getattr(self, "carrot_tbt_updated", 0.0) or 0.0)
      if getattr(self, "carrot_tbt", None) is not None and (now - c_tbt_upd) > NDA_TIMEOUT_S:
        self.carrot_tbt = None
        self.carrot_tbt_updated = 0.0

      if now - self.carrot_last_updated_active > NDA_TIMEOUT_S:
        self.carrot_active = 0
        self.carrot_remote_addr = None
        self.carrot_last_valid_data_mono = 0.0
        self.carrot_tbt = None
        self.carrot_tbt_updated = 0.0

      n_tbt = getattr(self, "nmirror_tbt", None)
      n_tbt_upd = float(getattr(self, "nmirror_tbt_updated", 0.0) or 0.0)
      if n_tbt is not None and (now - n_tbt_upd) > NMIRROR_TBT_TIMEOUT_S:
        self.nmirror_tbt = None
        self.nmirror_tbt_updated = 0.0

  def _ensure_route_pm(self):
    if self._route_pm is None:
      try:
        self._route_pm = messaging.PubMaster(['navInstruction', 'navRoute'])
      except Exception:
        self._route_pm = False
    return self._route_pm if self._route_pm is not False else None

  def ingest_route_coords(self, coords: list[dict], client_ip: str = "") -> None:
    now_mono = time.monotonic()
    with self.lock:
      self.route_rx_packets += 1
      self.route_last_rx_mono = now_mono
      if client_ip:
        self.route_remote_ip = str(client_ip)
      self.route_coords_count = len(coords)
      self.route_last_raw_keys = [f"route_coords({len(coords)})"]
      self.route_last_raw_preview = f"route coords={len(coords)}"
      if len(coords) == 0:
        self.nmirror_tbt = None
        self.nmirror_tbt_updated = 0.0
    pm = self._ensure_route_pm()
    if pm is not None:
      try:
        msg = messaging.new_message('navRoute', valid=True)
        if coords:
          msg.navRoute.coordinates = coords
        pm.send('navRoute', msg)
        if not coords:
          pm.send('navInstruction', messaging.new_message('navInstruction', valid=True))
      except Exception:
        pass

  def _on_carrot_v2_update(self, v2_state: CarrotNaviV2State) -> None:
    """Bridge CarrotNavi v2 (TCP 7714) updates into C-ITS diagnostics and cereal navRoute."""
    snap = v2_state.snapshot(notify_on_expire=False)
    now_mono = time.monotonic()
    rl = snap.get("road_limit")
    ts = snap.get("traffic_signal")
    is_hwy = bool(rl.get("is_highway", False)) if isinstance(rl, dict) else False
    self._maybe_log_cits_rx("rx_v2", str(snap.get("remote_ip") or ""), ts, is_hwy, now_mono)

    coords = snap.get("route_coords") or []
    sig = (
      len(coords),
      round(coords[0]["latitude"], 5) if coords else 0.0,
      round(coords[0]["longitude"], 5) if coords else 0.0,
      round(coords[-1]["latitude"], 5) if coords else 0.0,
      round(coords[-1]["longitude"], 5) if coords else 0.0,
    )
    if sig != self._last_v2_route_sig:
      self._last_v2_route_sig = sig
      pm = self._ensure_route_pm()
      if pm is not None:
        try:
          msg = messaging.new_message('navRoute', valid=True)
          if coords:
            msg.navRoute.coordinates = coords
          pm.send('navRoute', msg)
        except Exception:
          pass

  def ingest_route_instruction(self, json_obj: dict, client_ip: str = "") -> dict | None:
    now_mono = time.monotonic()
    raw_keys, raw_preview = _summarize_raw_packet(json_obj)
    tbt_in = extract_nmirror_route_tbt(json_obj)
    with self.lock:
      self.route_rx_packets += 1
      self.route_last_rx_mono = now_mono
      if client_ip:
        self.route_remote_ip = str(client_ip)
      self.route_last_raw_keys = raw_keys
      self.route_last_raw_preview = raw_preview
      self.route_last_error_msg = ""
      if tbt_in is not None and tbt_in.get("active"):
        self.nmirror_tbt = tbt_in
        self.nmirror_tbt_updated = now_mono
      else:
        self.nmirror_tbt = None
        self.nmirror_tbt_updated = 0.0

    # Publish standard cereal navInstruction for openpilot consumers
    pm = self._ensure_route_pm()
    if pm is not None:
      try:
        msg = messaging.new_message('navInstruction', valid=True)
        ins = msg.navInstruction
        if 'maneuverDistance' in json_obj:
          ins.maneuverDistance = float(_safe_float(json_obj.get('maneuverDistance'), 0.0))
        if 'distanceRemaining' in json_obj:
          ins.distanceRemaining = float(_safe_float(json_obj.get('distanceRemaining'), 0.0))
        if 'timeRemaining' in json_obj:
          ins.timeRemaining = float(_safe_float(json_obj.get('timeRemaining'), 0.0))
        if 'timeRemainingTypical' in json_obj:
          ins.timeRemainingTypical = float(_safe_float(json_obj.get('timeRemainingTypical'), 0.0))
        if 'speedLimit' in json_obj:
          ins.speedLimit = float(_safe_float(json_obj.get('speedLimit'), 0.0))
        if 'maneuverPrimaryText' in json_obj:
          ins.maneuverPrimaryText = str(json_obj.get('maneuverPrimaryText') or "")
        if 'maneuverSecondaryText' in json_obj:
          ins.maneuverSecondaryText = str(json_obj.get('maneuverSecondaryText') or "")
        if 'maneuverType' in json_obj or 'type' in json_obj:
          ins.maneuverType = str(json_obj.get('maneuverType', json_obj.get('type', '')) or "")
        if 'maneuverModifier' in json_obj or 'modifier' in json_obj:
          ins.maneuverModifier = str(json_obj.get('maneuverModifier', json_obj.get('modifier', '')) or "")
        maneuvers_in = json_obj.get('maneuvers') if isinstance(json_obj.get('maneuvers'), list) else []
        if maneuvers_in:
          m_out = []
          for m in maneuvers_in[:16]:
            if isinstance(m, dict):
              m_out.append({
                'distance': float(_safe_float(m.get('distance', 0.0), 0.0)),
                'type': str(m.get('type', '') or ''),
                'modifier': str(m.get('modifier', '') or ''),
              })
          ins.allManeuvers = m_out
        pm.send('navInstruction', msg)
      except Exception:
        pass
    return tbt_in

  def get_limit_val(self, key, default=None):
    return self.get_json_val(self.json_road_limit, key, default)

  def get_ts_val(self, key, default=None):
    return self.get_json_val(self.json_traffic_signal, key, default)

  def get_json_val(self, json_dict, key, default=None):
    try:
      if json_dict is not None and key in json_dict:
        return json_dict[key]
    except Exception:
      pass
    return default


def navi_gps_thread():
  naviGps = messaging.pub_sock('naviGps')
  with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
    sock.bind(('0.0.0.0', 3931))
    while not terminate_flag.is_set():
      try:
        data, _ = sock.recvfrom(16)
        floats = struct.unpack('ffff', data)
        dat = messaging.new_message('naviGps', valid=True)
        dat.naviGps.latitude = floats[0]
        dat.naviGps.longitude = floats[1]
        dat.naviGps.heading = floats[2]
        dat.naviGps.speed = floats[3]
        naviGps.send(dat.to_bytes())
      except Exception:
        pass


def navi_obstacles_thread():
  naviObstacles = messaging.pub_sock('naviObstacles')
  with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
    sock.bind(('0.0.0.0', 3932))
    while not terminate_flag.is_set():
      try:
        data, _ = sock.recvfrom(13 * 4 + 1)
        dat = messaging.new_message('naviObstacles', valid=True)
        if data[0] == 1:
          floats = struct.unpack('13f', data[1:])
          obstacle = {'valid': True, 'type': 0, 'obstacle': list(floats)}
          dat.naviObstacles.obstacles = [obstacle]
        else:
          dat.naviObstacles.obstacles = []
        naviObstacles.send(dat.to_bytes())
      except Exception:
        pass


def compute_fallback_obstacle(cam_type: int, distance: float, speed_ms: float) -> bytes:
  """Pure-Python 13-step MPC obstacle trajectory fallback when native nobsd is unavailable."""
  if cam_type == 22 and 0.0 < distance < 150.0 and speed_ms > 0.0:
    t_idxs = np.array([10.0 * ((i / 12.0) ** 2) for i in range(13)], dtype=np.float32)
    stop_margin = (speed_ms ** 2) / 5.0
    obs = distance + stop_margin + speed_ms * t_idxs
    return b'\x01' + struct.pack('13f', *obs.tolist())
  return b'\x00' + (b'\x00' * 52)


NOBSD_CLEAR_DIST = 99999.0


def send_obstacle(cam_type, distance, speed, v_ego, s, nobsd_running=True):
  with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
    if nobsd_running:
      data_in_bytes = struct.pack('!iffff', int(cam_type), float(distance), float(speed), float(v_ego), float(s))
      sock.sendto(data_in_bytes, ('127.0.0.1', 3946))
    else:
      pkt = compute_fallback_obstacle(int(cam_type), float(distance), float(speed))
      sock.sendto(pkt, ('127.0.0.1', 3932))


def publish_thread(server):
  naviData = messaging.pub_sock('naviData')
  rk = Ratekeeper(3.0, print_delay_threshold=None)
  v_ego_q = deque(maxlen=3)
  rear_motion = RearCameraMotion()
  fused_section = Ev4FusedSectionAverage()
  odo_m = 0.0
  last_odo_mono = time.monotonic()
  prev_v2_stale = False
  params = Params()
  last_param_mono = 0.0
  use_navi_auto_decel = True
  stock_bump_last_dist = 0
  stock_bump_last_mono = 0.0
  last_status_shm_mono = 0.0
  last_status_sig = None

  while not terminate_flag.is_set():
    server.check()
    now = time.monotonic()
    if (now - last_param_mono) >= 1.0:
      last_param_mono = now
      try:
        use_navi_auto_decel = params.get_bool("UseExternalNaviRoutes")
      except Exception:
        use_navi_auto_decel = True
      try:
        is_onroad_now = not bool(params.get_bool("IsOffroad"))
      except Exception:
        is_onroad_now = False
      with server.lock:
        server.is_onroad = is_onroad_now

    with server.lock:
      nda_road_limit = dict(server.json_road_limit) if isinstance(server.json_road_limit, dict) else None
      nda_traffic_signal = dict(server.json_traffic_signal) if isinstance(server.json_traffic_signal, dict) else None
      nda_ext_active = int(server.active)
      nda_last_updated = float(server.last_updated)
      nda_last_ts_updated = float(server.last_ts_updated)
      nda_last_rl_updated = float(server.last_rl_updated)
      nda_last_valid_mono = float(server.last_valid_data_mono)
      nda_rx_packets = int(server.rx_packets)
      nda_rx_errors = int(server.rx_errors)
      nda_empty_packets = int(server.nda_empty_packets)
      nda_last_rx_mono = float(server.last_rx_mono)
      nda_last_remote_ip = str(server.last_remote_ip)
      nda_last_error_msg = str(server.last_error_msg)
      last_raw_keys = list(server.last_raw_keys)
      last_raw_preview = str(server.last_raw_preview)
      last_raw_active = server.last_raw_active

      carrot_road_limit = dict(server.carrot_json_road_limit) if isinstance(server.carrot_json_road_limit, dict) else None
      carrot_traffic_signal = dict(server.carrot_json_traffic_signal) if isinstance(server.carrot_json_traffic_signal, dict) else None
      carrot_tbt = dict(server.carrot_tbt) if isinstance(server.carrot_tbt, dict) else None
      carrot_tbt_updated = float(server.carrot_tbt_updated)
      nmirror_tbt = dict(server.nmirror_tbt) if isinstance(server.nmirror_tbt, dict) else None
      nmirror_tbt_updated = float(server.nmirror_tbt_updated)
      route_listening = bool(server.route_listening)
      route_rx_packets = int(server.route_rx_packets)
      route_rx_errors = int(server.route_rx_errors)
      route_remote_ip = str(server.route_remote_ip)
      route_last_rx_mono = float(server.route_last_rx_mono)
      route_last_raw_keys = list(server.route_last_raw_keys)
      route_last_raw_preview = str(server.route_last_raw_preview)
      route_last_error_msg = str(server.route_last_error_msg)
      route_coords_count = int(server.route_coords_count)
      carrot_ext_active = int(server.carrot_active)
      carrot_last_updated = float(server.carrot_last_updated)
      carrot_last_ts_updated = float(server.carrot_last_ts_updated)
      carrot_last_rl_updated = float(server.carrot_last_rl_updated)
      carrot_last_valid_mono = float(server.carrot_last_valid_data_mono)
      carrot_rx_packets = int(server.carrot_rx_packets)
      carrot_rx_errors = int(server.carrot_rx_errors)
      carrot_last_rx_mono = float(server.carrot_last_rx_mono)
      carrot_last_remote_ip = str(server.carrot_last_remote_ip)
      carrot_last_error_msg = str(server.carrot_last_error_msg)
      carrot_broadcast_count = int(server.carrot_broadcast_count)

      v_ego_now = float(server.v_ego)
      set_speed_snap = float(getattr(server, "set_speed_kph", 0.0) or 0.0)
      car_nav_limit = int(server.car_nav_speed_limit)
      broadcast_count = int(server.broadcast_count)
      broadcast_ifaces = list(server.broadcast_ifaces)
      broadcast_gateways = list(server.broadcast_gateways)
      broadcast_addrs = list(server.broadcast_addrs)

    v2_snap = server.carrot_v2_state.snapshot(now=now)
    v2_connected = bool(v2_snap.get("connected", False))
    v2_road_limit = v2_snap.get("road_limit")
    v2_traffic_signal = v2_snap.get("traffic_signal")
    v2_tbt = v2_snap.get("tbt")
    v2_lane_guidance = v2_snap.get("lane_guidance") or {}
    v2_route_curve = v2_snap.get("route_curve") or {}
    v2_route_coords = v2_snap.get("route_coords") or []
    v2_last_speed_upd = float(v2_snap.get("last_speed_updated_mono", 0.0) or 0.0)
    v2_last_ts_upd = float(v2_snap.get("last_ts_updated_mono", 0.0) or 0.0)
    v2_last_tbt_upd = float(v2_snap.get("last_tbt_updated_mono", 0.0) or 0.0)
    if v2_traffic_signal is not None and (v2_last_ts_upd <= 0.0 or (now - v2_last_ts_upd) > 3.5):
      v2_traffic_signal = None
    v2_last_valid_raw = float(v2_snap.get("last_valid_mono", 0.0) or 0.0)
    # With heartbeat delivery_mode, require fresh item telemetry within 10s so silent app stalls fall back to stock ADASIS
    v2_last_item_raw = float(v2_snap.get("last_item_rx_mono", 0.0) or v2_snap.get("last_rx_mono", 0.0) or 0.0)
    v2_fresh = v2_connected and (v2_last_item_raw > 0.0) and ((now - v2_last_item_raw) <= 10.0)
    v2_stale_now = v2_connected and (v2_last_valid_raw > 0.0) and (not v2_fresh)
    if v2_stale_now and not prev_v2_stale:
      log_feature_event("navi", "carrot_v2_stale", last_rx_age_s=round(now - v2_last_item_raw, 2))
    prev_v2_stale = v2_stale_now
    v2_last_valid_eff = 0.0 if v2_stale_now else v2_last_valid_raw

    ext_protocol, ext_active, road_limit, traffic_signal, last_updated, last_valid_data_mono = resolve_external_protocol(
      nda_active=nda_ext_active,
      nda_road_limit=nda_road_limit,
      nda_traffic_signal=nda_traffic_signal,
      nda_last_updated=nda_last_rl_updated,
      nda_last_valid_mono=nda_last_valid_mono,
      carrot_active=carrot_ext_active,
      carrot_road_limit=carrot_road_limit,
      carrot_traffic_signal=carrot_traffic_signal,
      carrot_last_updated=carrot_last_rl_updated,
      carrot_last_valid_mono=carrot_last_valid_mono,
      now=now,
      v2_connected=False if v2_stale_now else v2_connected,
      v2_road_limit=None if v2_stale_now else v2_road_limit,
      v2_traffic_signal=None if v2_stale_now else v2_traffic_signal,
      v2_last_updated=0.0 if v2_stale_now else v2_last_speed_upd,
      v2_last_valid_mono=v2_last_valid_eff,
    )

    v_ego_q.append(v_ego_now)
    v_ego = mean(v_ego_q) if len(v_ego_q) > 0 else 0.0

    stock_backup_enabled = _is_stock_adasis_enabled()
    camera_tsr_enabled = _is_camera_tsr_enabled()
    shm = read_ev4_adas_navi_shm() if (stock_backup_enabled or camera_tsr_enabled) else None
    adasis = shm.get("adasis") if (stock_backup_enabled and isinstance(shm, dict) and isinstance(shm.get("adasis"), dict)) else None
    tsr = shm.get("tsr") if (camera_tsr_enabled and isinstance(shm, dict) and isinstance(shm.get("tsr"), dict)) else None
    tsr_lim = max(0, _safe_int((tsr or {}).get("speed_limit_kph", 0))) if (tsr and tsr.get("available")) else 0
    tsr_school = bool((tsr or {}).get("school_zone", False)) if (tsr and tsr.get("available")) else False
    tsr_sec_alert = bool((tsr or {}).get("section_alert", False)) if tsr else False
    tsr_sec_lim = max(0, _safe_int((tsr or {}).get("section_limit_380", 0))) if tsr else 0

    source, eff_active = resolve_navi_source(
      ext_active=ext_active,
      road_limit=road_limit,
      traffic_signal=traffic_signal,
      last_valid_data_mono=last_valid_data_mono,
      now=now,
      adasis=adasis,
      car_nav_speed_limit=car_nav_limit,
      stock_backup_enabled=stock_backup_enabled,
    )

    dat = messaging.new_message('naviData', valid=True)
    navi = dat.naviData
    navi.active = eff_active

    if source == "stock_adasis":
      adasis_d = adasis or {}
      adasis_lim = max(0, _safe_int(adasis_d.get("speed_limit_kph", 0)))
      is_highway = _safe_int(adasis_d.get("link_class", 0)) in (1, 2, 3)
      cam_speed = max(0, _safe_int(adasis_d.get("cam_speed_kph", 0)))
      cam_dist = max(0, min(32767, _safe_int(adasis_d.get("cam_dist_m", 0))))
      cam_kind = _safe_int(adasis_d.get("cam_kind", 0))
      cam_is_rear = bool(adasis_d.get("cam_is_rear", False))
      bump_dist = max(0, min(32767, _safe_int(adasis_d.get("bump_dist_m", 0))))
      sec_speed = max(0, _safe_int(adasis_d.get("section_speed_kph", 0)))
      sec_dist = max(0, min(32767, _safe_int(adasis_d.get("section_dist_m", 0))))
      sec_active = bool(adasis_d.get("section_active", False))
      sec_avg = max(0, _safe_int(round(float(adasis_d.get("section_avg_kph", 0.0) or 0.0))))
      sec_allow = float(adasis_d.get("section_allowance_kph", 0.0) or 0.0)
      school_380 = bool(adasis_d.get("school_zone_380", False))

      road_lim_eff = adasis_lim if adasis_lim > 0 else max(0, car_nav_limit)
      if not is_highway and school_380:
        road_lim_eff = 30
      if camera_tsr_enabled and tsr_lim > 0:
        if road_lim_eff <= 0:
          road_lim_eff = tsr_lim
        elif tsr_school and tsr_lim <= 30 and not is_highway:
          road_lim_eff = tsr_lim
      navi.roadLimitSpeed = road_lim_eff
      navi.isHighway = is_highway
      hazard_kind = _select_adasis_cam_or_bump(cam_speed, float(cam_dist), float(bump_dist), is_highway)
      if hazard_kind == "cam":
        navi.camType = _adasis_cam_type(cam_kind, cam_is_rear)
        navi.camLimitSpeed = cam_speed
        navi.camLimitSpeedLeftDist = cam_dist
      elif hazard_kind == "bump":
        navi.camType = 22
        navi.camLimitSpeed = 30
        navi.camLimitSpeedLeftDist = bump_dist
      else:
        navi.camType = 0
        navi.camLimitSpeed = 0
        navi.camLimitSpeedLeftDist = 0

      if sec_speed <= 0 and tsr_sec_alert and tsr_sec_lim > 0:
        sec_speed = tsr_sec_lim
      sec_on = bool(sec_speed > 0 and (sec_dist > 0 or sec_active or tsr_sec_alert))
      navi.sectionLimitSpeed = sec_speed if sec_on else 0
      navi.sectionLeftDist = sec_dist if (sec_on and sec_dist > 0) else 0
      navi.sectionAvgSpeed = sec_avg if (sec_on and sec_avg > 0) else 0
      navi.sectionLeftTime = 0
      navi.sectionAdjustSpeed = bool(sec_on and sec_allow > (sec_speed * CAMERA_SPEED_FACTOR + 0.5))
      navi.camSpeedFactor = CAMERA_SPEED_FACTOR
      navi.currentRoadName = ""
      navi.isNda2 = False
      navi.camRearPassed = False
      navi.ts = {
        'isGreenLightOn': False,
        'isLeftLightOn': False,
        'isRedLightOn': False,
        'greenLightRemainTime': 0,
        'leftLightRemainTime': 0,
        'redLightRemainTime': 0,
        'distance': 0,
      }
      rear_motion.key = None
      if navi.camType == 22 and navi.camLimitSpeedLeftDist > 0:
        if navi.camLimitSpeedLeftDist != stock_bump_last_dist or stock_bump_last_mono <= 0.0:
          stock_bump_last_dist = int(navi.camLimitSpeedLeftDist)
          stock_bump_last_mono = now
          s_obs = 0.0
        else:
          s_obs = max((now - stock_bump_last_mono) * max(v_ego, 0.0), 0.0)
      else:
        stock_bump_last_dist = 0
        stock_bump_last_mono = 0.0
        # Flush any latched speed-bump obstacle inside native nobsd immediately.
        s_obs = NOBSD_CLEAR_DIST
    else:
      stock_bump_last_dist = 0
      stock_bump_last_mono = 0.0
      rl_d = road_limit or {}
      ts_d = traffic_signal or {}
      navi.roadLimitSpeed = _safe_int(rl_d.get("road_limit_speed", 0))
      if navi.roadLimitSpeed <= 0:
        adasis_lim_fb = max(0, _safe_int((adasis or {}).get("speed_limit_kph", 0))) if stock_backup_enabled else 0
        if adasis_lim_fb > 0:
          navi.roadLimitSpeed = adasis_lim_fb
        elif (eff_active == NAVI_ACTIVE_NONE or stock_backup_enabled) and car_nav_limit > 0:
          navi.roadLimitSpeed = int(car_nav_limit)
        elif camera_tsr_enabled and tsr_lim > 0:
          navi.roadLimitSpeed = tsr_lim
      elif source != "external" and camera_tsr_enabled and tsr_school and 0 < tsr_lim <= 30 and not bool(rl_d.get("is_highway", False)):
        navi.roadLimitSpeed = tsr_lim
      navi.isHighway = bool(rl_d.get("is_highway", False))
      navi.camType = _safe_int(rl_d.get("cam_type", 0))
      navi.camLimitSpeed = _safe_int(rl_d.get("cam_limit_speed", 0))
      navi.sectionLimitSpeed = _safe_int(rl_d.get("section_limit_speed", 0))
      raw_sec_dist = max(0, _safe_int(rl_d.get("section_left_dist", 0)))
      navi.sectionAvgSpeed = _safe_int(rl_d.get("section_avg_speed", 0))
      navi.sectionLeftTime = min(32767, max(0, _safe_int(rl_d.get("section_left_time", 0))))
      navi.sectionAdjustSpeed = bool(rl_d.get("section_adjust_speed", False))
      navi.camSpeedFactor = _safe_float(rl_d.get("cam_speed_factor", CAMERA_SPEED_FACTOR), CAMERA_SPEED_FACTOR)
      navi.currentRoadName = str(rl_d.get("current_road_name", "") or "")
      navi.isNda2 = bool(rl_d.get("is_nda2", False))

      if ext_protocol == "carrotnavi_v2":
        ts_last_upd = v2_last_ts_upd
      elif ext_protocol == "carrotlink":
        ts_last_upd = carrot_last_ts_updated
      else:
        ts_last_upd = nda_last_ts_updated
      ts_age = min(3.5, max(0.0, now - ts_last_upd)) if ts_last_upd > 0.0 else 0.0
      raw_ts_dist = _safe_int(ts_d.get("distance", 0))
      adj_ts_dist = max(0, int(round(raw_ts_dist - ts_age * max(v_ego, 0.0)))) if raw_ts_dist > 0 else 0
      ts_age_s = int(ts_age)
      raw_g_s = _safe_int(ts_d.get("greenLightRemainTime", 0))
      raw_l_s = _safe_int(ts_d.get("leftLightRemainTime", 0))
      raw_r_s = _safe_int(ts_d.get("redLightRemainTime", 0))
      navi.ts = {
        'isGreenLightOn': bool(ts_d.get("isGreenLightOn", False)),
        'isLeftLightOn': bool(ts_d.get("isLeftLightOn", False)),
        'isRedLightOn': bool(ts_d.get("isRedLightOn", False)),
        'greenLightRemainTime': max(0, raw_g_s - ts_age_s) if raw_g_s > 0 else 0,
        'leftLightRemainTime': max(0, raw_l_s - ts_age_s) if raw_l_s > 0 else 0,
        'redLightRemainTime': max(0, raw_r_s - ts_age_s) if raw_r_s > 0 else 0,
        'distance': adj_ts_dist,
      }

      t = max(now - last_updated, 0.0) if last_updated > 0.0 else 0.0
      s = t * max(v_ego, 0.0)
      cam_dist_raw, navi.camRearPassed = rear_motion.update(
        navi.camType, rl_d.get("cam_limit_speed_left_dist", 0),
        rl_d.get("cam_rear_hold_dist"), rl_d.get("cam_distance_id"),
        last_updated, now, rl_d.get("cam_distance_age", 0.), v_ego)
      navi.camLimitSpeedLeftDist = min(32767, max(0, _safe_int(cam_dist_raw, 0)))
      # Cap'n Proto Int16 max is 32767 m; subtract elapsed travel BEFORE clamping
      navi.sectionLeftDist = min(32767, max(0, int(raw_sec_dist - s))) if raw_sec_dist > 0 else 0
      s_obs = s if (source == "external" and navi.camType == 22 and navi.camLimitSpeedLeftDist > 0) else (
        s if (source == "external" and s > 0.0) else NOBSD_CLEAR_DIST
      )

    if use_navi_auto_decel:
      if navi.camType == 22 and navi.camLimitSpeedLeftDist > 0:
        send_obstacle(navi.camType, navi.camLimitSpeedLeftDist, navi.camLimitSpeed / 3.6, v_ego, s_obs, server.nobsd_running)
      else:
        send_obstacle(0, 0, 0.0, v_ego, NOBSD_CLEAR_DIST, server.nobsd_running)
    else:
      send_obstacle(0, 0, 0.0, v_ego, NOBSD_CLEAR_DIST, server.nobsd_running)

    naviData.send(dat.to_bytes())
    with server.lock:
      server.pub_cam_dist_m = int(navi.camLimitSpeedLeftDist)

    nda_connected_live = nda_ext_active in (NAVI_ACTIVE_EXTERNAL_NDA, NAVI_ACTIVE_EXTERNAL_HDA)
    carrot_connected_live = carrot_ext_active in (NAVI_ACTIVE_EXTERNAL_NDA, NAVI_ACTIVE_EXTERNAL_HDA)
    v2_rx_packets = int(v2_snap.get("rx_packets", 0) or 0)
    v2_rx_errors = int(v2_snap.get("rx_errors", 0) or 0)
    v2_remote_ip = str(v2_snap.get("remote_ip") or "")
    v2_last_rx_mono = float(v2_snap.get("last_rx_mono", 0.0) or 0.0)
    v2_last_error = str(v2_snap.get("last_error") or "")
    any_ext_linked = ext_active in (NAVI_ACTIVE_EXTERNAL_NDA, NAVI_ACTIVE_EXTERNAL_HDA)
    if ext_protocol == "carrotnavi_v2":
      last_remote_ip = v2_remote_ip or carrot_last_remote_ip or nda_last_remote_ip
      last_rx_mono = v2_last_rx_mono
      last_error_msg = v2_last_error or carrot_last_error_msg or nda_last_error_msg
      if v2_snap.get("last_raw_keys"):
        last_raw_keys = list(v2_snap.get("last_raw_keys") or [])
        last_raw_preview = str(v2_snap.get("last_raw_preview") or "")
    elif ext_protocol == "carrotlink":
      last_remote_ip = carrot_last_remote_ip or nda_last_remote_ip
      last_rx_mono = carrot_last_rx_mono
      last_error_msg = carrot_last_error_msg or nda_last_error_msg
    elif ext_protocol == "nda":
      last_remote_ip = nda_last_remote_ip or carrot_last_remote_ip
      last_rx_mono = nda_last_rx_mono
      last_error_msg = nda_last_error_msg or carrot_last_error_msg
    else:
      last_remote_ip = nda_last_remote_ip if nda_last_rx_mono >= carrot_last_rx_mono else carrot_last_remote_ip
      last_rx_mono = max(nda_last_rx_mono, carrot_last_rx_mono, v2_last_rx_mono)
      last_error_msg = v2_last_error or nda_last_error_msg or carrot_last_error_msg
    rx_packets = nda_rx_packets + carrot_rx_packets + v2_rx_packets
    rx_errors = nda_rx_errors + carrot_rx_errors + v2_rx_errors

    if source == "external":
      fb_reason = "ok"
    elif source == "external_standby":
      fb_reason = f"{ext_protocol}_connected_empty_data" if ext_protocol != "none" else "nda_connected_empty_data"
    elif source == "stock_adasis":
      fb_reason = "ext_empty_fallback_stock" if any_ext_linked else "ext_no_udp_fallback_stock"
    else:
      fb_reason = "waiting_udp_and_stock"
    # Resolve active Priority-1 external TBT (CarrotNavi v2 TCP 7714 > freshest between nMirrorOS TCP 2845 and CarrotLink UDP 7706)
    v2_active_ok = v2_connected and (not v2_stale_now)
    active_tbt: dict | None = None
    active_tbt_ts = 0.0
    v2_tbt_ok = v2_active_ok and isinstance(v2_tbt, dict) and bool(v2_tbt.get("active"))
    c_ok = isinstance(carrot_tbt, dict) and bool(carrot_tbt.get("active"))
    n_ok = isinstance(nmirror_tbt, dict) and bool(nmirror_tbt.get("active"))
    if v2_tbt_ok:
      active_tbt = dict(v2_tbt)
      active_tbt_ts = v2_last_tbt_upd
    elif n_ok and (not c_ok or nmirror_tbt_updated >= carrot_tbt_updated):
      active_tbt = dict(nmirror_tbt)
      active_tbt_ts = nmirror_tbt_updated
    elif c_ok:
      active_tbt = dict(carrot_tbt)
      active_tbt_ts = carrot_tbt_updated
    if active_tbt is not None and active_tbt_ts > 0.0 and v_ego > 0.5:
      tbt_age = min(10.0, max(0.0, now - active_tbt_ts))
      raw_d = _safe_int(active_tbt.get("dist_m", 0), 0)
      if raw_d > 0:
        active_tbt["dist_m"] = max(0, int(round(raw_d - tbt_age * v_ego)))

    eff_route_coords_count = len(v2_route_coords) if (v2_active_ok and v2_route_coords) else route_coords_count
    v2_rec_lanes = tuple(v2_lane_guidance.get("recommended_lanes") or ()) if v2_active_ok else ()
    v2_crv_kph = int(round(float(v2_route_curve.get("target_speed_kph", 0.0) or 0.0))) if (v2_active_ok and v2_route_curve.get("active")) else 0

    dt_odo = max(0.0, min(2.0, now - last_odo_mono))
    last_odo_mono = now
    odo_m += max(0.0, v_ego_now) * dt_odo

    if ext_protocol == "carrotnavi_v2":
      rl_upd_mono = v2_last_speed_upd
    elif ext_protocol == "carrotlink":
      rl_upd_mono = carrot_last_rl_updated
    else:
      rl_upd_mono = nda_last_rl_updated
    if _is_section_active_control_enabled():
      raw_car_avg = (adasis or {}).get("car_section_avg_raw") if stock_backup_enabled else None
      car_avg_parsed = _safe_int(raw_car_avg, -1) if raw_car_avg is not None else -1
      car_avg_arg = car_avg_parsed if car_avg_parsed >= 0 else None
      ext_app_active = (source == "external")
      rl_fresh = bool(
        ext_app_active
        and isinstance(road_limit, dict)
        and rl_upd_mono > 0.0
        and (now - rl_upd_mono) <= max(float(NDA_EMPTY_GRACE_S), 10.0)
      )
      rl_diag_now = road_limit or {}
      section_avg_snap = fused_section.update(
        now_ns=int(now * 1e9),
        odo_m=odo_m,
        set_speed_kph=set_speed_snap if set_speed_snap > 0 else None,
        car_avg_raw=car_avg_arg,
        car_limit_kph=(_safe_int((adasis or {}).get("section_speed_kph", 0), 0) or _safe_int((adasis or {}).get("speed_limit_kph", 0), 0)) if stock_backup_enabled else None,
        car_rem_m=_safe_float((adasis or {}).get("section_dist_m", 0.0), 0.0) if stock_backup_enabled else None,
        app_limit_kph=_safe_int(rl_diag_now.get("section_limit_speed", 0), 0) if rl_fresh else None,
        app_rem_m=_safe_float(rl_diag_now.get("section_left_dist", 0.0), 0.0) if rl_fresh else None,
        app_report_ns=int(rl_upd_mono * 1e9) if rl_fresh else None,
        app_present=rl_fresh,
        car_early_exit=bool((adasis or {}).get("section_early_exit", False)) if stock_backup_enabled else False,
      )
    else:
      fused_section.reset()
      section_avg_snap = Ev4FusedSectionAverage._empty_snapshot()

    status_sig = (
      source, ext_protocol, eff_active, fb_reason, last_remote_ip,
      int(navi.roadLimitSpeed), int(navi.camLimitSpeed),
      route_listening, route_rx_packets,
      bool(v2_snap.get("listening", False)), v2_connected, v2_rx_packets, v2_rec_lanes, v2_crv_kph,
      (active_tbt.get("source"), active_tbt.get("dir"), int(active_tbt.get("dist_m", 0) // 5)) if isinstance(active_tbt, dict) else None,
      bool(section_avg_snap.get("active")), section_avg_snap.get("target_kph"), bool(section_avg_snap.get("cannot_meet")),
    )
    shm_interval = 0.35 if ((isinstance(active_tbt, dict) and active_tbt.get("active")) or v2_connected or section_avg_snap.get("active")) else 1.0
    if (now - last_status_shm_mono) >= shm_interval or status_sig != last_status_sig:
      last_status_shm_mono = now
      last_status_sig = status_sig
      rl_diag = road_limit or {}
      write_navi_nda_status_shm({
        "updated_wall": time.time(),
        "source": source,
        "protocol": ext_protocol,
        "active": int(eff_active),
        "ext_active": int(ext_active),
        "nda_connected": bool(any_ext_linked),
        "nda_connected_live": bool(nda_connected_live),
        "carrot_connected": bool(carrot_connected_live),
        "carrot_v2_listening": bool(v2_snap.get("listening", False)),
        "carrot_v2_connected": bool(v2_connected),
        "carrot_v2_session_id": str(v2_snap.get("session_id") or ""),
        "carrot_v2_app_version": str(v2_snap.get("app_version") or ""),
        "carrot_v2_remote_ip": v2_remote_ip,
        "carrot_v2_rx_packets": v2_rx_packets,
        "carrot_v2_rx_errors": v2_rx_errors,
        "carrot_v2_last_rx_age_s": round(max(0.0, now - v2_last_rx_mono), 1) if v2_last_rx_mono > 0.0 else None,
        "carrot_v2_last_error": v2_last_error,
        "carrot_v2_off_route": bool(v2_snap.get("off_route", False)),
        "carrot_v2_streams": list(v2_snap.get("streams") or []),
        "fallback_reason": fb_reason,
        "remote_ip": last_remote_ip,
        "rx_packets": rx_packets,
        "rx_errors": rx_errors,
        "nda_rx_packets": nda_rx_packets,
        "nda_rx_errors": nda_rx_errors,
        "nda_empty_packets": nda_empty_packets,
        "nda_remote_ip": nda_last_remote_ip,
        "last_raw_keys": last_raw_keys,
        "last_raw_preview": last_raw_preview,
        "last_raw_active": last_raw_active,
        "nda_last_rx_age_s": round(max(0.0, now - nda_last_rx_mono), 1) if nda_last_rx_mono > 0.0 else None,
        "carrot_rx_packets": carrot_rx_packets,
        "carrot_rx_errors": carrot_rx_errors,
        "carrot_remote_ip": carrot_last_remote_ip,
        "carrot_last_rx_age_s": round(max(0.0, now - carrot_last_rx_mono), 1) if carrot_last_rx_mono > 0.0 else None,
        "carrot_broadcast_count": carrot_broadcast_count,
        "route_listening": route_listening,
        "route_rx_packets": route_rx_packets,
        "route_rx_errors": route_rx_errors,
        "route_remote_ip": route_remote_ip,
        "route_last_rx_age_s": round(max(0.0, now - route_last_rx_mono), 1) if route_last_rx_mono > 0.0 else None,
        "route_last_raw_keys": route_last_raw_keys,
        "route_last_raw_preview": route_last_raw_preview,
        "route_last_error": route_last_error_msg,
        "route_coords_count": eff_route_coords_count,
        "last_rx_age_s": round(max(0.0, now - last_rx_mono), 1) if last_rx_mono > 0.0 else None,
        "last_valid_age_s": round(max(0.0, now - last_valid_data_mono), 1) if last_valid_data_mono > 0.0 else None,
        "last_error": last_error_msg,
        "broadcast_count": broadcast_count,
        "broadcast_ifaces": broadcast_ifaces,
        "broadcast_gateways": broadcast_gateways,
        "broadcast_addrs": broadcast_addrs,
        "ext_road_limit_kph": _safe_int(rl_diag.get("road_limit_speed", 0)),
        "ext_cam_kph": _safe_int(rl_diag.get("cam_limit_speed", 0)),
        "ext_cam_dist_m": _safe_int(rl_diag.get("cam_limit_speed_left_dist", 0)),
        "ext_cam_type": _safe_int(rl_diag.get("cam_type", 0)),
        "ext_road_name": str(rl_diag.get("current_road_name", "") or ""),
        "ext_is_nda2": bool(rl_diag.get("is_nda2", False)),
        "pub_road_limit_kph": int(navi.roadLimitSpeed),
        "pub_cam_kph": int(navi.camLimitSpeed),
        "pub_cam_dist_m": int(navi.camLimitSpeedLeftDist),
        "pub_cam_type": int(navi.camType),
        "is_highway": bool(navi.isHighway),
        "law_zones": extract_korea_law_zones(rl_diag),
        "lane_guidance": v2_lane_guidance if v2_active_ok else {"active": False, "count": 0, "recommended_lanes": [], "available_lanes": []},
        "route_curve": v2_route_curve if v2_active_ok else {"active": False, "target_speed_kph": 0.0, "points_count": 0},
        "route_preview": {
          "active": bool(v2_active_ok and (v2_route_coords or int(v2_route_curve.get("remain_dist_m", 0) or 0) > 0)),
          "remain_dist_m": int(v2_route_curve.get("remain_dist_m", 0) or 0) if v2_active_ok else 0,
          "remain_time_s": int(v2_route_curve.get("remain_time_s", 0) or 0) if v2_active_ok else 0,
          "coords": [
            [round(float(pt["latitude"]), 6), round(float(pt["longitude"]), 6)]
            for pt in (v2_route_coords[:48] if v2_active_ok else ())
            if isinstance(pt, dict) and "latitude" in pt and "longitude" in pt
          ],
        },
        "tbt": active_tbt if isinstance(active_tbt, dict) else {"active": False, "dir": "none", "dist_m": 0, "label": ""},
        "section_avg": section_avg_snap,
      })

    rk.keep_time()


class RouteTCPServer(socketserver.ThreadingTCPServer):
  """Non-blocking threaded TCP 2845 receiver for nMirrorOS / NDA route coordinates & TBT instructions."""
  allow_reuse_address = True
  daemon_threads = True

  def __init__(self, server_address, handler_cls, navi_server: NaviServer):
    self.navi_server = navi_server
    super().__init__(server_address, handler_cls)


class RouteTCPHandler(socketserver.BaseRequestHandler):
  def _recv_exact(self, length: int) -> bytes:
    chunks: list[bytes] = []
    got = 0
    while got < length:
      chunk = self.request.recv(min(65536, length - got))
      if not chunk:
        break
      chunks.append(chunk)
      got += len(chunk)
    return b"".join(chunks)

  def handle(self) -> None:
    self.request.settimeout(3.0)
    client_ip = str(self.client_address[0]) if self.client_address else ""
    handled = 0
    try:
      while not terminate_flag.is_set():
        try:
          len_bytes = self._recv_exact(4)
        except socket.timeout:
          if handled > 0:
            return
          raise
        if len(len_bytes) == 0:
          return
        if len(len_bytes) != 4:
          raise ValueError("short route header")
        length = struct.unpack(">I", len_bytes)[0]
        if length < 4 or length > 10 * 1024 * 1024:
          raise ValueError(f"invalid route frame len={length}")
        type_bytes = self._recv_exact(4)
        if len(type_bytes) != 4:
          raise ValueError("short route type")
        msg_type = struct.unpack(">I", type_bytes)[0]
        payload_len = length - 4
        data = self._recv_exact(payload_len) if payload_len > 0 else b""
        if len(data) != payload_len:
          raise ValueError("truncated route payload")

        if msg_type == 0:  # Route coordinates (pairs of big-endian float32 lat, lon)
          count = len(data) // 8
          coords: list[dict[str, float]] = []
          for i in range(count):
            off = i * 8
            lat, lon = struct.unpack(">ff", data[off:off + 8])
            if math.isfinite(lat) and math.isfinite(lon):
              coords.append({"latitude": float(lat), "longitude": float(lon)})
          self.server.navi_server.ingest_route_coords(coords, client_ip=client_ip)
          handled += 1
        elif msg_type == 1:  # TBT instruction JSON
          json_obj = json.loads(data.decode("utf-8", errors="ignore"))
          if not isinstance(json_obj, dict):
            raise ValueError("non-dict route instruction")
          self.server.navi_server.ingest_route_instruction(json_obj, client_ip=client_ip)
          handled += 1
    except Exception as exc:
      with self.server.navi_server.lock:
        self.server.navi_server.route_rx_errors += 1
        self.server.navi_server.route_last_error_msg = str(exc)[:120]


def start_route_tcp_server(server: NaviServer, host: str = "0.0.0.0", port: int = Port.ROUTE_RECEIVE_PORT) -> RouteTCPServer | None:
  try:
    tcp_srv = RouteTCPServer((host, int(port)), RouteTCPHandler, server)
    with server.lock:
      server.route_listening = True
      server.route_last_error_msg = ""
    th = Thread(target=tcp_srv.serve_forever, kwargs={"poll_interval": 0.5}, daemon=True)
    th.start()
    return tcp_srv
  except Exception as exc:
    with server.lock:
      server.route_listening = False
      server.route_last_error_msg = f"bind{port}:{exc}"[:120]
    return None


def main():
  try:
    set_core_affinity([0, 2])
  except Exception:
    pass

  server = NaviServer()
  route_tcp = start_route_tcp_server(server, "0.0.0.0", Port.ROUTE_RECEIVE_PORT)
  carrot_v2_tcp = start_carrot_navi_v2_server(
    server.carrot_v2_state,
    host="0.0.0.0",
    port=Port.CARROT_NAVI_V2_PORT,
    stop_event=terminate_flag,
  )

  navi_gps = Thread(target=navi_gps_thread, daemon=True)
  navi_gps.start()

  navi_obstacles = Thread(target=navi_obstacles_thread, daemon=True)
  navi_obstacles.start()

  navi_data = Thread(target=publish_thread, args=[server], daemon=True)
  navi_data.start()

  sock_nda = None
  sock_carrot = None
  try:
    sock_nda = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock_nda.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock_nda.bind(('0.0.0.0', Port.RECEIVE_PORT))
    sock_nda.setblocking(False)

    try:
      sock_carrot = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
      sock_carrot.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
      sock_carrot.bind(('0.0.0.0', Port.CARROT_RECEIVE_PORT))
      sock_carrot.setblocking(False)
    except Exception as e:
      with server.lock:
        server.carrot_last_error_msg = f"bind7706:{e}"[:120]
      if sock_carrot is not None:
        try:
          sock_carrot.close()
        except Exception:
          pass
      sock_carrot = None

    watch_socks = [s for s in (sock_nda, sock_carrot) if s is not None]
    last_sdp_mono = 0.0
    while not terminate_flag.is_set():
      ready, _, _ = select.select(watch_socks, [], [], 1.0)
      nda_got_pkt = False
      for s in ready:
        if s is sock_nda:
          if server.udp_recv_nda(sock_nda, wait_timeout=None):
            nda_got_pkt = True
        elif s is sock_carrot:
          server.udp_recv_carrot(sock_carrot, wait_timeout=None)
      now_m = time.monotonic()
      if nda_got_pkt or (now_m - last_sdp_mono) >= 1.0:
        server.send_sdp(sock_nda)
        last_sdp_mono = now_m
  except Exception as e:
    server.last_exception = e
  finally:
    if carrot_v2_tcp is not None:
      try:
        carrot_v2_tcp.shutdown()
        carrot_v2_tcp.server_close()
      except Exception:
        pass
    if route_tcp is not None:
      try:
        route_tcp.shutdown()
        route_tcp.server_close()
      except Exception:
        pass
    for s in (sock_nda, sock_carrot):
      if s is not None:
        try:
          s.close()
        except Exception:
          pass


class CameraEventTracker:
  """Tracks cameras across updates, holds within 50m on transient loss, and suppresses passed ghost re-braking for 30s."""
  LOST_HOLD_M = 50.0
  LOST_HOLD_MAX_S = 5.0
  PASSED_TTL_S = 30.0

  def __init__(self) -> None:
    self._active: tuple[int, int, float, float] | None = None
    self._lost_since: float | None = None
    self._passed: list[tuple[int, int, float]] = []

  def reset(self) -> None:
    self._active = None
    self._lost_since = None
    self._passed.clear()

  def clear_active(self) -> None:
    self._active = None
    self._lost_since = None

  def update(self, cam_type: int, limit: int, dist_m: float, v_ego_ms: float, now_mono: float) -> tuple[int, int, float]:
    self._passed = [p for p in self._passed if (now_mono - p[2]) <= self.PASSED_TTL_S]
    if limit > 0 and dist_m > 0:
      already_tracking = (self._active is not None and self._active[0] == cam_type and self._active[1] == limit)
      if cam_type != 22 and not already_tracking:
        for pt, pl, p_t in self._passed:
          if pt == cam_type and pl == limit and dist_m <= 60.0 and (now_mono - p_t) <= 8.0:
            log_feature_event(
              "navi", "passed_cam_suppressed", cam_type=cam_type, limit=limit, dist_m=round(dist_m, 1),
              throttle_key=f"passed_{cam_type}_{limit}", min_interval_s=2.0,
            )
            return 0, 0, 0.0
      if dist_m > 60.0 and self._passed:
        self._passed = [p for p in self._passed if not (p[0] == cam_type and p[1] == limit)]
      self._active = (cam_type, limit, dist_m, now_mono)
      self._lost_since = None
      return cam_type, limit, dist_m

    if self._active is not None:
      at, al, ad, am = self._active
      if self._lost_since is None:
        self._lost_since = am
      est = ad - max(0.0, v_ego_ms) * max(0.0, now_mono - am)
      if ad <= self.LOST_HOLD_M and est > 0.0 and (now_mono - self._lost_since) <= self.LOST_HOLD_MAX_S:
        self._active = (at, al, est, now_mono)
        return at, al, est
      if ad <= self.LOST_HOLD_M and est <= 0.0 and (now_mono - self._lost_since) <= self.LOST_HOLD_MAX_S and at != 22:
        self._passed.append((at, al, now_mono))
      self._active = None
      self._lost_since = None
    return 0, 0, 0.0


class SpeedLimiter:
  __instance = None

  @classmethod
  def __getInstance(cls):
    return cls.__instance

  @classmethod
  def instance(cls):
    cls.__instance = cls()
    cls.instance = cls.__getInstance
    return cls.__instance

  def __init__(self):
    self.slowing_down = False
    self.started_dist = 0
    self.last_limit_speed_left_dist = 0
    self.rear_passed = False

    self.sock = messaging.sub_sock("naviData", conflate=True)
    self.naviData = None
    self.logMonoTime = 0

    self._params = Params()
    self.haptic_feedback_speed_camera = self._params.get_bool('HapticFeedbackWhenSpeedCamera')
    self._last_haptic_param_mono = time.monotonic()
    self.prev_active_cam = False
    self.active_cam = False
    self.active_cam_time = time.monotonic()
    self.active_cam_end_time = 0
    self._cam_tracker = CameraEventTracker()
    self._speed_ramp = SpeedRamp(accel_mps2=1.2, jerk_mps3=0.8, recovery_accel_mps2=0.55)

  def reset_decel(self):
    self.slowing_down = False
    self.started_dist = 0
    self.last_limit_speed_left_dist = 0
    self.rear_passed = False
    self._cam_tracker.reset()

  def recv(self):
    try:
      dat = messaging.recv_sock(self.sock, wait=False)
      if dat is not None:
        self.logMonoTime = dat.logMonoTime * 1e-9
        self.naviData = dat.naviData
    except Exception:
      pass
    if self.naviData is not None and time.monotonic() - self.logMonoTime > 3.:
      self.naviData = None
      self.reset_decel()
      self.active_cam = self.prev_active_cam = False
      self.active_cam_end_time = 0

  def _is_external_active(self):
    if self.naviData is None:
      return False
    return _safe_int(getattr(self.naviData, "active", 0), 0) in (NAVI_ACTIVE_EXTERNAL_NDA, NAVI_ACTIVE_EXTERNAL_HDA)

  def _get_stock_adasis(self):
    if self._is_external_active():
      return None
    if not _is_stock_adasis_enabled():
      return None
    shm = read_ev4_adas_navi_shm()
    if not isinstance(shm, dict):
      return None
    adasis = shm.get("adasis")
    if isinstance(adasis, dict) and adasis.get("available"):
      return adasis
    return None

  def get_active(self):
    self.recv()
    if self.naviData is not None:
      act = _safe_int(getattr(self.naviData, "active", 0), 0)
      if act > 0:
        return act
    if self._get_stock_adasis() is not None:
      return NAVI_ACTIVE_STOCK_ADASIS
    return 0

  def get_cam_active(self):
    self.recv()
    if self._is_external_active():
      return bool(self.naviData.camLimitSpeedLeftDist > 0 or self.naviData.sectionLeftDist > 0)
    adasis = self._get_stock_adasis()
    if adasis is not None:
      return bool(
        (adasis.get("cam_speed_kph", 0) > 0 and adasis.get("cam_dist_m", 0) > 0) or
        adasis.get("bump_dist_m", 0) > 0 or
        (adasis.get("section_speed_kph", 0) > 0 and adasis.get("section_dist_m", 0) > 0)
      )
    if self.naviData is not None and _is_stock_adasis_enabled() and _safe_int(getattr(self.naviData, "active", 0), 0) == NAVI_ACTIVE_STOCK_ADASIS:
      return bool(self.naviData.camLimitSpeedLeftDist > 0 or self.naviData.sectionLeftDist > 0)
    return False

  def get_cam_alert(self):
    self.recv()
    now = time.monotonic()
    if (now - self._last_haptic_param_mono) >= 1.0:
      self._last_haptic_param_mono = now
      try:
        self.haptic_feedback_speed_camera = self._params.get_bool('HapticFeedbackWhenSpeedCamera')
      except Exception:
        pass

    cam_detected = False
    if self._is_external_active():
      cam_detected = bool(self.naviData.camLimitSpeed > 0 and self.naviData.camLimitSpeedLeftDist > 0)
    else:
      adasis = self._get_stock_adasis()
      if adasis is not None:
        is_highway = _safe_int(adasis.get("link_class", 0)) in (1, 2, 3)
        cam_detected = bool(
          (_safe_int(adasis.get("cam_speed_kph", 0)) > 0 and _safe_float(adasis.get("cam_dist_m", 0.0)) > 0.0) or
          (_safe_float(adasis.get("bump_dist_m", 0.0)) > 0.0 and not is_highway)
        )
      elif self.naviData is not None and _is_stock_adasis_enabled() and _safe_int(getattr(self.naviData, "active", 0), 0) == NAVI_ACTIVE_STOCK_ADASIS:
        cam_detected = bool(self.naviData.camLimitSpeed > 0 and self.naviData.camLimitSpeedLeftDist > 0)

    self.active_cam = cam_detected
    if self.haptic_feedback_speed_camera:
      if self.prev_active_cam != self.active_cam:
        self.prev_active_cam = self.active_cam
        if self.active_cam and now - self.active_cam_time > 10.0:
          self.active_cam_end_time = now + 1.5
          self.active_cam_time = now

      if self.active_cam_end_time - now > 0:
        return True
    else:
      self.prev_active_cam = self.active_cam
      self.active_cam_end_time = 0

    return False

  def get_road_limit_speed(self):
    self.recv()
    if self._is_external_active() and self.naviData.roadLimitSpeed > 0:
      return int(self.naviData.roadLimitSpeed)
    adasis = self._get_stock_adasis()
    if adasis is not None:
      is_hw = int(adasis.get("link_class") or 0) in (1, 2, 3)
      if not is_hw and bool(adasis.get("school_zone_380", False)):
        return 30
      lim = _safe_int(adasis.get("speed_limit_kph", 0))
      if lim > 0:
        return lim
    if self.naviData is not None and self.naviData.roadLimitSpeed > 0:
      return int(self.naviData.roadLimitSpeed)
    return 0

  def _get_max_speed_from_adasis(self, adasis, cluster_speed, is_metric):
    is_highway = int(adasis.get("link_class") or 0) in (1, 2, 3)
    cam_speed = int(adasis.get("cam_speed_kph") or 0)
    cam_dist = float(adasis.get("cam_dist_m") or 0.0)
    cam_kind = _safe_int(adasis.get("cam_kind", 0))
    cam_is_rear = bool(adasis.get("cam_is_rear", False))
    bump_dist = float(adasis.get("bump_dist_m") or 0.0)
    sec_speed = int(adasis.get("section_speed_kph") or 0)
    sec_dist = float(adasis.get("section_dist_m") or 0.0)
    sec_active = bool(adasis.get("section_active", False))
    sec_allow = float(adasis.get("section_allowance_kph") or 0.0)

    eff_cam_speed = cam_speed
    eff_cam_dist = cam_dist
    if eff_cam_speed > 0 and eff_cam_dist > 0:
      raw_cam_type = _adasis_cam_type(cam_kind, cam_is_rear)
      if raw_cam_type in (7, 8):
        try:
          if float(ntune_scc_get("mobileCameraDecel")) < 0.5:
            eff_cam_speed = 0
            eff_cam_dist = 0.0
        except Exception:
          pass

    cam_type = 0
    hazard_kind = _select_adasis_cam_or_bump(eff_cam_speed, eff_cam_dist, bump_dist, is_highway)
    if hazard_kind == "cam":
      cam_type = _adasis_cam_type(cam_kind, cam_is_rear)
      limit_kph = eff_cam_speed
      left_dist = eff_cam_dist
      factor = CAMERA_SPEED_FACTOR
    elif hazard_kind == "bump":
      cam_type = 22
      limit_kph = 30
      left_dist = bump_dist
      factor = 1.0
    elif sec_speed > 0 and (sec_dist > 0 or sec_active):
      cam_type = 4
      if not self.slowing_down:
        self.slowing_down = True
        first_started = True
      else:
        first_started = False
      use_fused = True
      try:
        use_fused = float(ntune_scc_get("sectionActiveControl")) >= 0.5
      except Exception:
        pass
      if use_fused:
        nda_st = read_navi_nda_status_shm(max_age_s=3.0)
        sec_avg = nda_st.get("section_avg") if isinstance(nda_st, dict) else None
        if isinstance(sec_avg, dict) and sec_avg.get("active") and sec_avg.get("target_kph") is not None:
          tgt_kph = float(sec_avg["target_kph"])
          lim_clu = sec_speed if is_metric else sec_speed * CV.KPH_TO_MPH
          tgt_clu = tgt_kph if is_metric else tgt_kph * CV.KPH_TO_MPH
          return tgt_clu, lim_clu, sec_dist, first_started, cam_type, "ADASIS_SEC"
      base_kph = sec_speed * CAMERA_SPEED_FACTOR
      target_kph = max(base_kph, sec_allow) if sec_allow > 0.0 else base_kph
      lim_clu = sec_speed if is_metric else sec_speed * CV.KPH_TO_MPH
      target_clu = target_kph if is_metric else target_kph * CV.KPH_TO_MPH
      return target_clu, lim_clu, sec_dist, first_started, cam_type, "ADASIS_SEC"
    else:
      bridge = self._get_fused_bridge_speed(is_metric)
      if bridge is not None:
        return bridge
      self.slowing_down = False
      return 0, 0, 0, False, 0, ""

    limit_clu = limit_kph if is_metric else limit_kph * CV.KPH_TO_MPH
    v_ego = cluster_speed * (CV.KPH_TO_MS if is_metric else CV.MPH_TO_MS)
    diff_speed = cluster_speed - (limit_clu * factor)
    safe_dist = v_ego * (4.0 if cam_type == 22 else 7.0)
    starting_dist = v_ego * (8.0 if cam_type == 22 else 25.0)

    if self.slowing_down and self.last_limit_speed_left_dist - left_dist < -(v_ego * 5.0):
      self.slowing_down = False

    if self.slowing_down or left_dist < starting_dist:
      if not self.slowing_down:
        self.started_dist = left_dist
        self.slowing_down = True
        first_started = True
      else:
        first_started = False
      td = self.started_dist - safe_dist
      d = left_dist - safe_dist
      pp = ((d / td) ** 0.6) if (d > 0.0 and td > 0.0 and diff_speed > 0.0) else 0.0
      self.last_limit_speed_left_dist = left_dist
      return limit_clu * factor + int(pp * diff_speed), limit_clu, left_dist, first_started, cam_type, "ADASIS"

    self.slowing_down = False
    return 0, limit_clu, left_dist, False, cam_type, "ADASIS"

  def _get_fused_bridge_speed(self, is_metric):
    use_fused = True
    try:
      use_fused = float(ntune_scc_get("sectionActiveControl")) >= 0.5
    except Exception:
      pass
    if not use_fused:
      return None
    nda_st = read_navi_nda_status_shm(max_age_s=3.0)
    sec_avg = nda_st.get("section_avg") if isinstance(nda_st, dict) else None
    if isinstance(sec_avg, dict) and sec_avg.get("active") and sec_avg.get("target_kph") is not None and sec_avg.get("limit_kph"):
      lim_kph = float(sec_avg["limit_kph"])
      tgt_kph = float(sec_avg["target_kph"])
      lim_clu = lim_kph if is_metric else lim_kph * CV.KPH_TO_MPH
      tgt_clu = tgt_kph if is_metric else tgt_kph * CV.KPH_TO_MPH
      rem_m = float(sec_avg.get("remaining_m") or 0.0)
      first_started = not self.slowing_down
      self.slowing_down = True
      return tgt_clu, lim_clu, rem_m, first_started, 4, "FUSED_BRIDGE"
    return None

  def get_max_speed(self, cluster_speed, is_metric):
    log = ""
    self.recv()

    if not self._is_external_active():
      self._cam_tracker.clear_active()
      self.rear_passed = False
      adasis = self._get_stock_adasis()
      if adasis is not None:
        return self._get_max_speed_from_adasis(adasis, cluster_speed, is_metric)
      if self.naviData is None or not _is_stock_adasis_enabled() or _safe_int(getattr(self.naviData, "active", 0), 0) != NAVI_ACTIVE_STOCK_ADASIS:
        bridge = self._get_fused_bridge_speed(is_metric)
        if bridge is not None:
          return bridge
        self.slowing_down = False
        return 0, 0, 0, False, 0, ""

    try:
      is_highway = self.naviData.isHighway
      cam_type = int(self.naviData.camType)
      cam_limit_speed_left_dist = self.naviData.camLimitSpeedLeftDist
      cam_limit_speed = self.naviData.camLimitSpeed
      rear_passed = self.naviData.camRearPassed
      if self.rear_passed and not rear_passed:
        self.slowing_down = False
      self.rear_passed = rear_passed
      if rear_passed:
        self._cam_tracker.clear_active()

      section_limit_speed = self.naviData.sectionLimitSpeed
      section_left_dist = self.naviData.sectionLeftDist
      section_avg_speed = self.naviData.sectionAvgSpeed
      section_adjust_speed = self.naviData.sectionAdjustSpeed

      camSpeedFactor = clip(self.naviData.camSpeedFactor, 1.0, 1.1)

      if is_highway is not None:
        if is_highway:
          MIN_LIMIT = 40
          MAX_LIMIT = 120
        else:
          MIN_LIMIT = 20
          MAX_LIMIT = 100
      else:
        MIN_LIMIT = 20
        MAX_LIMIT = 120

      if cam_type == 22:  # speed bump
        MIN_LIMIT = 10
        if cam_limit_speed is None or cam_limit_speed <= 0:
          cam_limit_speed = 30

      if cam_type in (7, 8):
        try:
          if float(ntune_scc_get("mobileCameraDecel")) < 0.5:
            cam_limit_speed = 0
            cam_limit_speed_left_dist = 0
        except Exception:
          pass

      now_m = time.monotonic()
      v_ego_est = cluster_speed * (CV.KPH_TO_MS if is_metric else CV.MPH_TO_MS)
      if (not rear_passed) and cam_limit_speed is not None and cam_limit_speed_left_dist is not None:
        t_ct, t_lim, t_dist = self._cam_tracker.update(int(cam_type or 0), int(cam_limit_speed or 0), float(cam_limit_speed_left_dist or 0.0), v_ego_est, now_m)
        if t_lim > 0 or t_dist > 0 or not (section_left_dist and section_left_dist > 0):
          cam_type, cam_limit_speed, cam_limit_speed_left_dist = t_ct, t_lim, t_dist
        else:
          cam_limit_speed, cam_limit_speed_left_dist = 0, 0

      if cam_limit_speed_left_dist is not None and cam_limit_speed is not None and cam_limit_speed_left_dist > 0:
        if rear_passed and MIN_LIMIT <= cam_limit_speed <= MAX_LIMIT:
          first_started = not self.slowing_down
          self.slowing_down = True
          self.last_limit_speed_left_dist = cam_limit_speed_left_dist
          return cam_limit_speed * camSpeedFactor, cam_limit_speed, cam_limit_speed_left_dist, \
                 first_started, cam_type, log

        v_ego = v_ego_est
        diff_speed = cluster_speed - (cam_limit_speed * camSpeedFactor)

        if cam_type == 22:
          safe_dist = v_ego * 4.
          starting_dist = v_ego * 8.
        else:
          safe_dist = v_ego * 7.
          starting_dist = v_ego * 30.

        if self.slowing_down and self.last_limit_speed_left_dist - cam_limit_speed_left_dist < -(v_ego * 5):
          self.slowing_down = False

        if MIN_LIMIT <= cam_limit_speed <= MAX_LIMIT and (self.slowing_down or cam_limit_speed_left_dist < starting_dist):
          if not self.slowing_down:
            self.started_dist = cam_limit_speed_left_dist
            self.slowing_down = True
            first_started = True
          else:
            first_started = False

          td = self.started_dist - safe_dist
          d = cam_limit_speed_left_dist - safe_dist

          use_scurve = True
          try:
            use_scurve = float(ntune_scc_get("scurveCameraDecel")) >= 0.5
          except Exception:
            pass

          self.last_limit_speed_left_dist = cam_limit_speed_left_dist
          if use_scurve and d > 0. and diff_speed > 0. and (section_left_dist is None or section_left_dist < 10 or cam_type in (2, 86, 88)):
            conv = CV.KPH_TO_MS if is_metric else CV.MPH_TO_MS
            v_tgt_ms = max(0.0, cam_limit_speed * camSpeedFactor * conv)
            v_out_ms = self._speed_ramp.speed_at_distance(float(d), v_tgt_ms, max(v_ego, v_tgt_ms))
            out_clu = v_out_ms / conv
            return out_clu, cam_limit_speed, cam_limit_speed_left_dist, first_started, cam_type, log

          if d > 0. and td > 0. and diff_speed > 0. and (section_left_dist is None or section_left_dist < 10 or cam_type in (2, 86, 88)):
            pp = (d / td) ** 0.6
          else:
            pp = 0

          return cam_limit_speed * camSpeedFactor + int(pp * diff_speed), \
                 cam_limit_speed, cam_limit_speed_left_dist, first_started, cam_type, log

        self.slowing_down = False
        return 0, cam_limit_speed, cam_limit_speed_left_dist, False, cam_type, log

      elif section_left_dist is not None and section_limit_speed is not None and section_left_dist > 0:
        if MIN_LIMIT <= section_limit_speed <= MAX_LIMIT:
          if not self.slowing_down:
            self.slowing_down = True
            first_started = True
          else:
            first_started = False

          use_fused = True
          try:
            use_fused = float(ntune_scc_get("sectionActiveControl")) >= 0.5
          except Exception:
            pass
          if use_fused:
            nda_st = read_navi_nda_status_shm(max_age_s=3.0)
            sec_avg = nda_st.get("section_avg") if isinstance(nda_st, dict) else None
            if isinstance(sec_avg, dict) and sec_avg.get("active") and sec_avg.get("target_kph") is not None:
              tgt_kph = float(sec_avg["target_kph"])
              tgt_clu = tgt_kph if is_metric else tgt_kph * CV.KPH_TO_MPH
              return tgt_clu, section_limit_speed, section_left_dist, first_started, cam_type, log

          speed_diff = 0.0
          if section_adjust_speed and section_avg_speed and section_avg_speed > 0:
            speed_diff = (section_limit_speed - section_avg_speed) / 2.0
            speed_diff *= interp(section_left_dist, [150, 1000], [0.5, 1.0])
            speed_diff = max(-section_limit_speed * 0.2, min(20.0, speed_diff))

          return section_limit_speed * camSpeedFactor + speed_diff, section_limit_speed, section_left_dist, first_started, cam_type, log

        self.slowing_down = False
        return 0, section_limit_speed, section_left_dist, False, cam_type, log
      else:
        # 600s tunnel-bridge fallback: keep fused section speed control active when app drops section_left_dist to 0
        bridge = self._get_fused_bridge_speed(is_metric)
        if bridge is not None:
          return bridge

    except Exception as e:
      log = "Ex: " + str(e)

    self.slowing_down = False
    return 0, 0, 0, False, 0, log


def signal_handler(sig, frame):
  terminate_flag.set()
  sys.exit(0)


if __name__ == "__main__":
  signal.signal(signal.SIGINT, signal_handler)
  main()
