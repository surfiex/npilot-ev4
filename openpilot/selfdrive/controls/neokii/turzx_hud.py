#!/usr/bin/env python3
from __future__ import annotations

from collections import OrderedDict, deque
from datetime import datetime
from io import BytesIO
import json
import math
import os
import re
import socket
import struct
import tempfile
import threading
import time
from typing import Any

from PIL import Image, ImageChops, ImageDraw, ImageFilter, ImageFont

try:
  import numpy as np
except Exception:
  np = None  # type: ignore[assignment]

try:
  from openpilot.common.basedir import BASEDIR
except Exception:
  BASEDIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "..", ".."))

try:
  from openpilot.common.params import Params
except Exception:
  Params = None  # type: ignore[assignment]

try:
  from openpilot.common.swaglog import cloudlog
except Exception:
  class _FallbackCloudlog:
    @staticmethod
    def warning(msg: str) -> None:
      pass
  cloudlog = _FallbackCloudlog()  # type: ignore[assignment]

try:
  from openpilot.selfdrive.controls.neokii.drive_summary import list_summaries, read_summary
except Exception:
  def list_summaries(_sdir: str) -> list[dict[str, Any]]:  # type: ignore[misc]
    return []

  def read_summary(_sdir: str, _name: str) -> dict[str, Any] | None:  # type: ignore[misc]
    return None

try:
  from openpilot.selfdrive.controls.neokii.ev4_battery import (
    EV4_BATT_CAN_ADDRS,
    EV4_CELL_COUNT,
    Ev4BatteryDecoder,
    read_ev4_battery_shm,
    read_ev4_battery_snapshot,
  )
except Exception:
  EV4_BATT_CAN_ADDRS = (
    0x055, 0x120, 0x150, 0x1F5, 0x215, 0x21A, 0x225, 0x235,
    0x255, 0x2B0, 0x2B5, 0x2FA, 0x31A, 0x320, 0x33A, 0x357, 0x41C, 0x4FA,
  )
  EV4_CELL_COUNT = 93
  Ev4BatteryDecoder = None  # type: ignore[assignment]

  def read_ev4_battery_shm(*_args: Any, **_kwargs: Any) -> dict[str, Any] | None:  # type: ignore[misc]
    return None

  def read_ev4_battery_snapshot(*_args: Any, **_kwargs: Any) -> dict[str, Any] | None:  # type: ignore[misc]
    return None

try:
  from openpilot.selfdrive.controls.neokii.ev4_adas_navi import read_ev4_adas_navi_shm
except Exception:
  def read_ev4_adas_navi_shm(*_args: Any, **_kwargs: Any) -> dict[str, Any] | None:  # type: ignore[misc]
    return None

try:
  from openpilot.selfdrive.controls.neokii.lane_estimator import (
    HybridLaneEstimator,
    extract_radar_max_lat,
  )
except Exception:
  HybridLaneEstimator = None  # type: ignore[assignment]
  extract_radar_max_lat = None  # type: ignore[assignment]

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
  from opendbc.car.hyundai.spas import read_ev4_atc_status_shm
except Exception:
  def read_ev4_atc_status_shm(*_args: Any, **_kwargs: Any) -> dict[str, Any] | None:  # type: ignore[misc]
    return None

try:
  from openpilot.selfdrive.controls.neokii.turzx_usb import TurzxUsbDevice, encode_portrait_jpeg
except Exception:
  class TurzxUsbDevice:  # type: ignore[no-redef]
    is_connected = False
    product_name = ""
    firmware = ""
    last_error = ""
    portrait_size = (464, 1920)
    def open(self, **_kwargs: Any) -> bool: return False
    def set_brightness(self, _pct: int) -> None: pass
    def set_fps(self, _fps: int) -> None: pass
    def send_jpeg(self, _jpg: bytes) -> None: raise RuntimeError("TURZX USB driver unavailable")
    def sleep_screen(self) -> None: pass
    def close(self) -> None: pass

  def encode_portrait_jpeg(*_args: Any, **_kwargs: Any) -> bytes:  # type: ignore[misc]
    raise RuntimeError("TURZX USB driver unavailable")

try:
  from openpilot.selfdrive.controls.ntune import CONF_PATH, NTUNE_GROUPS, ntune_read_group
except Exception:
  CONF_PATH = "/data/ntune/"
  NTUNE_GROUPS: list[dict[str, Any]] = []  # type: ignore[no-redef]

  def ntune_read_group(_gid: str, _conf_path: str | None = None) -> dict[str, float]:  # type: ignore[misc]
    return {}

HUD_W = 1920
HUD_H = 462

HUD_CONFIG_DEFAULTS: dict[str, Any] = {
  "enabled": False,
  "page": 1,
  "theme": "auto",
  "brightness": 80,
  "fps": 15,
  "rotate_180": False,
  "auto_park_summary": True,
  "offroad_output": False,
  "tpms_always": True,
  "auto_dim": True,
  "center_mode": "bev",
  "hud_style": "ffsd",
  "ffsd_osm_map": True,
  "ffsd_vision": True,
  "ffsd_telemetry_dock": True,
}

HUD_SERVICES = [
  "carState",
  "controlsState",
  "selfdriveState",
  "longitudinalPlan",
  "radarState",
  "carControl",
  "carOutput",
  "vehicleParameters",
  "deviceState",
  "peripheralState",
  "naviData",
  "drivingModelData",
  "modelV2",
  "extrinsicsCalibration",
  "gpsLocationExternal",
  "gpsLocation",
]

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


def _decode_str(val: Any) -> str:
  if val is None:
    return ""
  if isinstance(val, bytes):
    return val.decode("utf-8", errors="ignore").strip()
  return str(val).strip()


def _parse_bool(raw: Any) -> bool:
  if isinstance(raw, bool):
    return raw
  if isinstance(raw, int) and raw in (0, 1):
    return bool(raw)
  if isinstance(raw, str):
    low = raw.strip().lower()
    if low in ("1", "true"):
      return True
    if low in ("0", "false"):
      return False
  raise ValueError(f"Invalid boolean value: {raw!r}")


def get_hud_config_path(conf_path: str | None = None) -> str:
  base = conf_path if conf_path is not None else CONF_PATH
  return os.path.join(base, "hud_turzx.json")


def normalize_hud_config(raw: dict[str, Any], base: dict[str, Any] | None = None, *, strict: bool = True) -> dict[str, Any]:
  if not isinstance(raw, dict):
    raise ValueError("HUD config must be a JSON object")
  out = dict(base if base is not None else HUD_CONFIG_DEFAULTS)

  if "enabled" in raw:
    try:
      out["enabled"] = _parse_bool(raw["enabled"])
    except ValueError:
      if strict:
        raise
  if "page" in raw:
    try:
      if isinstance(raw["page"], bool):
        raise ValueError("Invalid page number")
      try:
        page = int(raw["page"])
      except (TypeError, ValueError) as exc:
        raise ValueError("Invalid page number") from exc
      if page not in (1, 2, 3, 4, 5, 6):
        raise ValueError("page must be 1, 2, 3, 4, 5, or 6")
      out["page"] = page
    except ValueError:
      if strict:
        raise
  if "theme" in raw:
    theme = str(raw["theme"]).strip().lower()
    if theme in ("dark", "light", "auto"):
      out["theme"] = theme
    elif strict:
      raise ValueError("theme must be 'dark', 'light', or 'auto'")
  if "brightness" in raw:
    try:
      if isinstance(raw["brightness"], bool):
        raise ValueError("Invalid brightness")
      try:
        bright = int(raw["brightness"])
      except (TypeError, ValueError) as exc:
        raise ValueError("Invalid brightness") from exc
      out["brightness"] = max(10, min(100, bright))
    except ValueError:
      if strict:
        raise
  if "fps" in raw:
    try:
      if isinstance(raw["fps"], bool):
        raise ValueError("Invalid fps")
      try:
        fps = int(raw["fps"])
      except (TypeError, ValueError) as exc:
        raise ValueError("Invalid fps") from exc
      if fps == 12:
        fps = 15
      elif fps not in (0, 10, 15, 20):
        if strict:
          raise ValueError("fps must be 0 (realtime max), 10, 15, or 20")
        fps = min((10, 15, 20), key=lambda c: (abs(c - fps), -c)) if fps > 0 else 0
      out["fps"] = fps
    except ValueError:
      if strict:
        raise
  if "rotate_180" in raw:
    try:
      out["rotate_180"] = _parse_bool(raw["rotate_180"])
    except ValueError:
      if strict:
        raise
  if "auto_park_summary" in raw:
    try:
      out["auto_park_summary"] = _parse_bool(raw["auto_park_summary"])
    except ValueError:
      if strict:
        raise
  if "offroad_output" in raw:
    try:
      out["offroad_output"] = _parse_bool(raw["offroad_output"])
    except ValueError:
      if strict:
        raise
  if "tpms_always" in raw:
    try:
      out["tpms_always"] = _parse_bool(raw["tpms_always"])
    except ValueError:
      if strict:
        raise
  if "auto_dim" in raw:
    try:
      out["auto_dim"] = _parse_bool(raw["auto_dim"])
    except ValueError:
      if strict:
        raise
  if "center_mode" in raw:
    cm = str(raw["center_mode"]).strip().lower()
    if cm in ("bev", "camera_ar"):
      out["center_mode"] = cm
    elif not strict and cm in ("ar", "camera", "live_ar", "live"):
      out["center_mode"] = "camera_ar"
    elif not strict:
      out["center_mode"] = "bev"
    else:
      raise ValueError("center_mode must be 'bev' or 'camera_ar'")
  if "hud_style" in raw:
    hs = str(raw["hud_style"]).strip().lower()
    if hs in ("ffsd", "classic"):
      out["hud_style"] = hs
    elif not strict and hs in ("minimal", "tesla", "modern", "new"):
      out["hud_style"] = "ffsd"
    elif not strict and hs in ("legacy", "ev4", "old"):
      out["hud_style"] = "classic"
    elif not strict:
      out["hud_style"] = "ffsd"
    else:
      raise ValueError("hud_style must be 'ffsd' or 'classic'")
  if "ffsd_osm_map" in raw:
    try:
      out["ffsd_osm_map"] = _parse_bool(raw["ffsd_osm_map"])
    except ValueError:
      if strict:
        raise
  if "ffsd_vision" in raw:
    try:
      out["ffsd_vision"] = _parse_bool(raw["ffsd_vision"])
    except ValueError:
      if strict:
        raise
  if "ffsd_telemetry_dock" in raw:
    try:
      out["ffsd_telemetry_dock"] = _parse_bool(raw["ffsd_telemetry_dock"])
    except ValueError:
      if strict:
        raise
  return out


AR_CAM_WIN_X0 = 540
AR_CAM_WIN_Y0 = 0
AR_CAM_WIN_W = 840
AR_CAM_WIN_H = 462
AR_CAM_CROP_Y0_FRAC = 20.0 / 760.0
AR_RADAR_TO_CAM_X_M = 1.9
AR_THERMAL_FALLBACK_ON_C = 75.0
AR_THERMAL_FALLBACK_OFF_C = 70.0


def _ar_view_from_calib_matrix(roll: float, pitch: float, yaw: float) -> tuple[tuple[float, float, float], ...]:
  """Pure-math 3x3 view_frame_from_device_frame @ rot_from_euler([roll, pitch, yaw])."""
  cr, sr = math.cos(roll), math.sin(roll)
  cp, sp = math.cos(pitch), math.sin(pitch)
  cy, sy = math.cos(yaw), math.sin(yaw)
  # Rz(yaw) @ Ry(pitch) @ Rx(roll) = device_from_calib
  r00 = cy * cp
  r01 = cy * sp * sr - sy * cr
  r02 = cy * sp * cr + sy * sr
  r10 = sy * cp
  r11 = sy * sp * sr + cy * cr
  r12 = sy * sp * cr - cy * sr
  r20 = -sp
  r21 = cp * sr
  r22 = cp * cr
  # view_frame_from_device_frame = [[0, 1, 0], [0, 0, 1], [1, 0, 0]]
  return (
    (r10, r11, r12),
    (r20, r21, r22),
    (r00, r01, r02),
  )


def _ar_catmull_rom_resample(
  xs: list[float],
  ys: list[float],
  zs: list[float],
  *,
  spacing_m: float = 1.25,
  max_pts: int = 44,
) -> tuple[list[float], list[float], list[float]]:
  """Smoothly densify a coarse 3D modelV2 polyline using centripetal-like Catmull-Rom interpolation."""
  n = min(len(xs), len(ys), len(zs))
  if n < 2:
    return list(xs[:n]), list(ys[:n]), list(zs[:n])
  # Filter consecutive duplicate points to keep tangents finite
  px: list[float] = [float(xs[0])]
  py: list[float] = [float(ys[0])]
  pz: list[float] = [float(zs[0])]
  for i in range(1, n):
    dx = float(xs[i]) - px[-1]
    dy = float(ys[i]) - py[-1]
    if dx * dx + dy * dy >= 0.04:
      px.append(float(xs[i]))
      py.append(float(ys[i]))
      pz.append(float(zs[i]))
  m = len(px)
  if m < 2:
    return px, py, pz
  if m == 2:
    seg_len = math.hypot(px[1] - px[0], py[1] - py[0])
    steps = max(2, min(max_pts, int(round(seg_len / max(0.4, spacing_m))) + 1))
    ox = [px[0] + (px[1] - px[0]) * (k / float(steps - 1)) for k in range(steps)]
    oy = [py[0] + (py[1] - py[0]) * (k / float(steps - 1)) for k in range(steps)]
    oz = [pz[0] + (pz[1] - pz[0]) * (k / float(steps - 1)) for k in range(steps)]
    return ox, oy, oz

  ox: list[float] = []
  oy: list[float] = []
  oz: list[float] = []
  for i in range(m - 1):
    i0 = max(0, i - 1)
    i1 = i
    i2 = i + 1
    i3 = min(m - 1, i + 2)
    seg_len = math.hypot(px[i2] - px[i1], py[i2] - py[i1])
    sub = max(1, min(8, int(round(seg_len / max(0.4, spacing_m)))))
    for s in range(sub):
      t = s / float(sub)
      t2 = t * t
      t3 = t2 * t
      # Standard uniform Catmull-Rom basis
      b0 = -0.5 * t3 + t2 - 0.5 * t
      b1 = 1.5 * t3 - 2.5 * t2 + 1.0
      b2 = -1.5 * t3 + 2.0 * t2 + 0.5 * t
      b3 = 0.5 * t3 - 0.5 * t2
      ox.append(b0 * px[i0] + b1 * px[i1] + b2 * px[i2] + b3 * px[i3])
      oy.append(b0 * py[i0] + b1 * py[i1] + b2 * py[i2] + b3 * py[i3])
      oz.append(b0 * pz[i0] + b1 * pz[i1] + b2 * pz[i2] + b3 * pz[i3])
      if len(ox) >= max_pts - 1:
        break
    if len(ox) >= max_pts - 1:
      break
  ox.append(px[-1])
  oy.append(py[-1])
  oz.append(pz[-1])
  return ox, oy, oz


def nv12_planes_to_hud_rgb(
  y_plane: Any,
  u_plane: Any,
  v_plane: Any,
  *,
  out_w: int = AR_CAM_WIN_W,
  out_h: int = AR_CAM_WIN_H,
  crop_y0: int | None = None,
  lut_cache: dict[Any, Any] | None = None,
) -> Image.Image:
  """Fast half-res vectorized BT.601 limited-range NV12 -> RGB + C BILINEAR upscale (3x faster on comma 4)."""
  if np is None:
    raise RuntimeError("numpy is required for NV12 conversion")
  src_h, src_w = int(y_plane.shape[0]), int(y_plane.shape[1])
  cy0 = int(round(src_h * AR_CAM_CROP_Y0_FRAC)) if crop_y0 is None else max(0, min(src_h - 2, int(crop_y0)))
  # Fast path: single-pass native C/NEON BT.601 kernel (~2-3ms at full 840x462 on comma 4 SD845)
  try:
    from openpilot.selfdrive.controls.neokii.turzx_accel import nv12_planes_to_rgb_native
    native_im = nv12_planes_to_rgb_native(y_plane, u_plane, v_plane, out_w=out_w, out_h=out_h, cy0=cy0)
    if native_im is not None:
      return native_im
  except Exception:
    pass
  # Fallback path (PC / non-clang): half-res vectorized BT.601 + Pillow C BILINEAR upscale
  work_w = max(2, out_w // 2) if out_w >= 400 else out_w
  work_h = max(2, out_h // 2) if out_h >= 200 else out_h
  cache_key = (src_w, src_h, cy0, out_w, out_h)
  lut = lut_cache.get(cache_key) if lut_cache is not None else None
  if lut is None:
    row_idx = np.linspace(cy0, src_h - 1, work_h).astype(np.int32)
    col_idx = np.linspace(0, src_w - 1, work_w).astype(np.int32)
    uv_h = max(1, int(u_plane.shape[0]))
    uv_w = max(1, int(u_plane.shape[1]))
    uv_row = np.clip(row_idx >> 1, 0, uv_h - 1)
    uv_col = np.clip(col_idx >> 1, 0, uv_w - 1)
    lut = (row_idx[:, None], col_idx, uv_row[:, None], uv_col)
    if lut_cache is not None:
      if len(lut_cache) > 8:
        lut_cache.clear()
      lut_cache[cache_key] = lut
  r_i, c_i, ur_i, uc_i = lut
  y_s = y_plane[r_i, c_i].astype(np.int32) - 16
  u_s = u_plane[ur_i, uc_i].astype(np.int32) - 128
  v_s = v_plane[ur_i, uc_i].astype(np.int32) - 128
  y298 = 298 * y_s + 128
  r = np.clip((y298 + 409 * v_s) >> 8, 0, 255).astype(np.uint8)
  g = np.clip((y298 - 100 * u_s - 208 * v_s) >> 8, 0, 255).astype(np.uint8)
  b = np.clip((y298 + 516 * u_s) >> 8, 0, 255).astype(np.uint8)
  im = Image.fromarray(np.dstack((r, g, b)), mode="RGB")
  if (work_w, work_h) != (out_w, out_h):
    im = im.resize((out_w, out_h), Image.Resampling.BILINEAR)
  return im


class VisionIpcCameraReader:
  """Persistent, non-blocking VisionIPC narrow-road camera reader for TURZX Camera AR.

  Reuses a single VisionIpcClient instance across offroad/onroad transitions so msgq
  reader slots are never leaked (matching selfdrive/ui/onroad/cameraview.py).
  """

  def __init__(self, *, hold_s: float = 0.45, retry_interval_s: float = 0.5) -> None:
    self._client: Any = None
    self._import_failed: bool = False
    self._last_connect_mono: float = 0.0
    self._retry_interval_s: float = float(retry_interval_s)
    self._hold_s: float = float(hold_s)
    self._lut_cache: dict[Any, Any] = {}
    self._last_frame: Image.Image | None = None
    self._last_frame_mono: float = 0.0
    self._last_src_size: tuple[int, int] = (1344, 760)
    self._last_error: str = ""

  @property
  def last_src_size(self) -> tuple[int, int]:
    return self._last_src_size

  @property
  def last_error(self) -> str:
    return self._last_error

  def reset_frame(self) -> None:
    """Clear held frame and drain stale queue on offroad/mode transitions without recreating client."""
    self._last_frame = None
    self._last_frame_mono = 0.0
    if self._client is not None:
      try:
        self._client.recv(timeout_ms=0)
      except Exception:
        pass

  def _ensure_client(self, now_mono: float) -> Any | None:
    if self._import_failed or np is None:
      return None
    if self._client is None:
      try:
        from openpilot.cereal.visionipc import VisionStreamType
        from msgq.visionipc import VisionIpcClient
        stream_type = getattr(
          VisionStreamType,
          "VISION_STREAM_NARROW_ROAD",
          getattr(VisionStreamType, "VISION_STREAM_ROAD", None),
        )
        if stream_type is None:
          self._import_failed = True
          self._last_error = "VisionStreamType unavailable"
          return None
        self._client = VisionIpcClient("camerad", stream_type, True)
      except Exception as exc:
        self._import_failed = True
        self._last_error = f"visionipc init failed: {exc}"
        return None
    try:
      if not self._client.is_connected():
        if (now_mono - self._last_connect_mono) < self._retry_interval_s:
          return None
        self._last_connect_mono = now_mono
        if not self._client.connect(False):
          return None
    except Exception as exc:
      self._last_error = f"visionipc connect failed: {exc}"
      return None
    return self._client

  def read_frame(self, now_mono: float | None = None) -> Image.Image | None:
    now = now_mono if now_mono is not None else time.monotonic()
    client = self._ensure_client(now)
    if client is None:
      if self._last_frame is not None and (now - self._last_frame_mono) <= self._hold_s:
        return self._last_frame
      self._last_frame = None
      return None
    try:
      buf = client.recv(timeout_ms=0)
      if buf is not None and getattr(buf, "width", 0) > 0 and getattr(buf, "height", 0) > 0:
        w = int(buf.width)
        h = int(buf.height)
        stride = int(buf.stride)
        uv_off = int(buf.uv_offset)
        uv_h = ((h // 2) + 15) // 16 * 16
        raw_u8 = np.frombuffer(memoryview(buf.data), dtype=np.uint8)
        y_plane = raw_u8[:uv_off].reshape((-1, stride))[:h, :w]
        uv_raw = raw_u8[uv_off : uv_off + stride * uv_h]
        uv_2d = uv_raw.reshape((-1, stride))[: h // 2, :w]
        u_plane = uv_2d[:, 0::2]
        v_plane = uv_2d[:, 1::2]
        im = nv12_planes_to_hud_rgb(
          y_plane,
          u_plane,
          v_plane,
          out_w=AR_CAM_WIN_W,
          out_h=AR_CAM_WIN_H,
          lut_cache=self._lut_cache,
        )
        self._last_src_size = (w, h)
        self._last_frame = im
        self._last_frame_mono = now
        self._last_error = ""
        return im
      if not client.is_connected():
        self._last_frame = None
        return None
    except Exception as exc:
      self._last_error = str(exc)[:140]
    if self._last_frame is not None and (now - self._last_frame_mono) <= self._hold_s:
      return self._last_frame
    self._last_frame = None
    return None


def _atomic_write_json(path: str, payload: dict[str, Any]) -> None:
  parent = os.path.dirname(os.path.abspath(path))
  os.makedirs(parent, exist_ok=True)
  tmp_path: str | None = None
  try:
    with tempfile.NamedTemporaryFile(
      mode="w",
      dir=parent,
      prefix=".hud_",
      suffix=".tmp",
      delete=False,
      encoding="utf-8",
    ) as f:
      tmp_path = f.name
      json.dump(payload, f, indent=2, ensure_ascii=False)
      f.flush()
      os.fsync(f.fileno())
    os.chmod(tmp_path, 0o666)
    os.replace(tmp_path, path)
    tmp_path = None
    try:
      dir_fd = os.open(parent, os.O_RDONLY)
      try:
        os.fsync(dir_fd)
      finally:
        os.close(dir_fd)
    except (OSError, AttributeError):
      pass
  finally:
    if tmp_path is not None and os.path.exists(tmp_path):
      try:
        os.unlink(tmp_path)
      except OSError:
        pass


def load_hud_config(conf_path: str | None = None) -> dict[str, Any]:
  path = get_hud_config_path(conf_path)
  if os.path.isfile(path) and os.path.getsize(path) > 0:
    try:
      with open(path, "r", encoding="utf-8") as f:
        loaded = json.load(f)
      if isinstance(loaded, dict):
        return normalize_hud_config(loaded, strict=False)
    except Exception:
      pass
  return dict(HUD_CONFIG_DEFAULTS)


def save_hud_config(updates: dict[str, Any], conf_path: str | None = None) -> dict[str, Any]:
  current = load_hud_config(conf_path)
  updated = normalize_hud_config(updates, current)
  _atomic_write_json(get_hud_config_path(conf_path), updated)
  return updated


_HUD_RB_CLOCK_RE = re.compile(r"(?:^|[^0-9])(1[0-2]|[1-9])\s*시")


def _is_roundabout_dir(tbt_dir: str) -> bool:
  d = str(tbt_dir or "").strip().lower()
  return d in ("roundabout", "rotary") or d.startswith("rotary_") or d.startswith("roundabout_")


def _parse_roundabout_clock(tbt_dir: str, tbt_label: str = "") -> int:
  """Parse roundabout exit clock hour 1..12 from TBT direction or Korean label (0 if unspecified)."""
  d = str(tbt_dir or "").strip().lower()
  for pref in ("rotary_", "roundabout_"):
    if d.startswith(pref):
      suf = d[len(pref):]
      if suf.isdigit():
        hr = int(suf)
        if 1 <= hr <= 12:
          return hr
      if suf in ("right", "east"):
        return 3
      if suf in ("straight", "north", "thru"):
        return 12
      if suf in ("left", "west"):
        return 9
      if suf in ("uturn", "south", "back"):
        return 6
  lbl = str(tbt_label or "")
  m = _HUD_RB_CLOCK_RE.search(lbl)
  if m:
    hr = int(m.group(1))
    if 1 <= hr <= 12:
      return hr
  if "(우)" in lbl or "우측" in lbl or "우회전" in lbl:
    return 3
  if "(좌)" in lbl or "좌측" in lbl or "좌회전" in lbl:
    return 9
  if "(직)" in lbl or "직진" in lbl or "통과" in lbl:
    return 12
  if "회차" in lbl or "유턴" in lbl:
    return 6
  return 0


def _clock_to_ccw_angle_deg(hr: int) -> float:
  """Map roundabout clock hour 1..12 to screen angle deg (6시=+90, 3시=0, 12시=-90, 9시=-180, 6시회차=-270)."""
  ccw_steps = (6 - int(hr)) % 12
  if ccw_steps == 0:
    ccw_steps = 12
  return 90.0 - 30.0 * ccw_steps


def _extract_lat_angles(controls_state: Any) -> tuple[float | None, float | None, bool]:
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
    for cand in ("angleState", "torqueState", "pidState", "curvatureState"):
      if getattr(lat, cand, None) is not None:
        which = cand
        break

  if which == "angleState":
    st = getattr(lat, "angleState", None)
    if st is not None:
      return (
        _finite_or_none(getattr(st, "steeringAngleDesiredDeg", None)),
        _finite_or_none(getattr(st, "steeringAngleDeg", None)),
        bool(getattr(st, "saturated", False)),
      )
  elif which == "pidState":
    st = getattr(lat, "pidState", None)
    if st is not None:
      des = _finite_or_none(getattr(st, "steeringAngleDesiredDeg", None))
      act = _finite_or_none(getattr(st, "steeringAngleDeg", None))
      return des, act, bool(getattr(st, "saturated", False))
  elif which:
    st = getattr(lat, which, None)
    if st is not None:
      return None, None, bool(getattr(st, "saturated", False))
  return None, None, False


class Ev4SideRadarTracker:
  """Ultra-lightweight display-only Kia EV4 Bus 1 multi-radar side-vehicle tracker.

  Decodes Hyundai/Kia CAN-FD Bus 1 corner radar objects (0x235..0x248, 33 Hz)
  and front radar multi-object tracks (0x3A5..0x3C4, 20 Hz) strictly for HUD
  visualization without touching card/radard/longitudinal safety logic.
  """

  def __init__(self) -> None:
    # addr -> (d_rel, y_rel, v_rel, qual, ts_mono)
    self._slots_235: dict[int, tuple[float, float, float, int, float]] = {}
    self._slots_3a5: dict[int, tuple[float, float, float, int, float]] = {}
    # Smoothed display tracks per side (-1=left, +1=right): list of [d_rel, y_lane, v_kph, source, last_seen]
    self._smooth: dict[int, list[list[Any]]] = {-1: [], 1: []}

  def reset(self) -> None:
    self._slots_235.clear()
    self._slots_3a5.clear()
    self._smooth[-1].clear()
    self._smooth[1].clear()

  def feed_frame(self, bus: int, addr: int, dat: bytes, now_mono: float) -> None:
    if bus != 1 or len(dat) < 16:
      return
    if 0x235 <= addr <= 0x248:
      val = int.from_bytes(dat[:16], "little")
      qual = (val >> 24) & 0x7F
      age = (val >> 32) & 0xFF
      track_id = dat[5]
      px = ((val >> 64) & 0x1FFF) * 0.05
      py = ((val >> 78) & 0xFFF) * 0.05 - 102.4
      vx = ((val >> 91) & 0xFFF) * 0.05 - 100.0
      if track_id != 0 and qual >= 30 and age >= 4 and vx > -99.0 and 0.0 <= px <= 80.0 and abs(py) < 14.0:
        self._slots_235[addr] = (px, py, vx, qual, now_mono)
      else:
        self._slots_235.pop(addr, None)
    elif 0x3A5 <= addr <= 0x3C4:
      vcnt = dat[5]
      valid2 = (dat[3] >> 3) & 3
      if vcnt > 12 and valid2 != 0:
        val = int.from_bytes(dat[:16], "little")
        ld = ((val >> 63) & 0x1FFF) * 0.05
        lr = (val >> 76) & 0xFFF
        if lr & 0x800:
          lr -= 0x1000
        lat = lr * 0.05
        vr = (val >> 88) & 0x3FFF
        if vr & 0x2000:
          vr -= 0x4000
        vrel = vr * 0.01
        if 1.0 <= ld <= 80.0 and abs(lat) < 14.0:
          self._slots_3a5[addr] = (ld, lat, vrel, vcnt, now_mono)
        else:
          self._slots_3a5.pop(addr, None)
      else:
        self._slots_3a5.pop(addr, None)

  def feed_cereal_can_bytes(self, raw_packets: list[bytes], log_from_bytes_fn: Any, now_mono: float) -> None:
    for raw in raw_packets:
      try:
        evt = log_from_bytes_fn(raw)
        for msg in evt.can:
          if msg.src == 1:
            addr = msg.address
            if (0x235 <= addr <= 0x248) or (0x3A5 <= addr <= 0x3C4):
              self.feed_frame(1, addr, bytes(msg.dat), now_mono)
      except Exception:
        continue

  def get_side_vehicles(
    self,
    *,
    v_ego_ms: float,
    curvature: float,
    lead_present: bool,
    lead_d_rel: float,
    lead_v_ms: float,
    now_mono: float,
  ) -> list[dict[str, Any]]:
    # Prune stale slots (>0.45s)
    stale_cut = now_mono - 0.45
    for store in (self._slots_235, self._slots_3a5):
      dead = [k for k, v in store.items() if v[4] < stale_cut]
      for k in dead:
        del store[k]

    lead_v_rel = lead_v_ms - v_ego_ms
    # Merge primary corner235 + non-overlapping front 0x3A5 tracks
    raw_cands: list[tuple[int, float, float, float, str]] = []

    def _accept(d_rel: float, y_rel: float, v_rel: float, qual: int, src: str) -> None:
      v_abs = v_ego_ms + v_rel
      # Reject stationary guardrails/curbs while keeping moving vehicles & stopped neighbor cars at traffic lights
      if not (v_abs >= 2.2 or (v_ego_ms < 3.0 and abs(v_rel) < 1.5 and qual >= 45)):
        return
      # Curvature-compensated lateral offset relative to our curving ego lane centerline (+ = left, - = right)
      y_path = 0.5 * curvature * d_rel * d_rel
      y_lane = y_rel - y_path
      # Deduplicate against center SCC/Vision primary Lead Car
      if lead_present and abs(d_rel - lead_d_rel) < 5.0 and abs(v_rel - lead_v_rel) < 3.0 and abs(y_lane) < 2.6:
        return
      if 1.85 <= y_lane <= 5.8:
        side = -1  # Left adjacent lane
      elif -5.8 <= y_lane <= -1.85:
        side = 1   # Right adjacent lane
      else:
        return
      # Deduplicate against already accepted candidate (prefer corner235 over 0x3A5)
      for prev_side, prev_d, prev_y, _pv, _ps in raw_cands:
        if prev_side == side and abs(d_rel - prev_d) < 5.5 and abs(y_lane - prev_y) < 2.0:
          return
      raw_cands.append((side, d_rel, y_lane, max(0.0, v_abs * 3.6), src))

    for d_rel, y_rel, v_rel, qual, _ts in self._slots_235.values():
      _accept(d_rel, y_rel, v_rel, qual, "corner")
    for d_rel, y_rel, v_rel, vcnt, _ts in self._slots_3a5.values():
      _accept(d_rel, y_rel, v_rel, vcnt, "front")

    # Select up to 2 well-spaced vehicles per side + apply light EMA smoothing & 0.35s hold
    out: list[dict[str, Any]] = []
    for side in (-1, 1):
      side_cands = sorted([c for c in raw_cands if c[0] == side], key=lambda item: item[1])
      picked: list[tuple[int, float, float, float, str]] = []
      for cand in side_cands:
        if any(abs(cand[1] - p[1]) < 7.5 for p in picked):
          continue
        picked.append(cand)
        if len(picked) >= 2:
          break

      prev_list = self._smooth[side]
      used_prev: set[int] = set()
      new_list: list[list[Any]] = []
      for _s, d_rel, y_lane, v_kph, src in picked:
        # Match nearest previous smoothed track within 8m
        best_idx = -1
        best_err = 8.0
        for idx_p, pt in enumerate(prev_list):
          if idx_p in used_prev:
            continue
          err = abs(pt[0] - d_rel)
          if err < best_err:
            best_err = err
            best_idx = idx_p
        if best_idx >= 0:
          used_prev.add(best_idx)
          pt = prev_list[best_idx]
          d_sm = pt[0] * 0.55 + d_rel * 0.45
          y_sm = pt[1] * 0.55 + y_lane * 0.45
          v_sm = pt[2] * 0.60 + v_kph * 0.40
          new_list.append([d_sm, y_sm, v_sm, src, now_mono])
        else:
          new_list.append([d_rel, y_lane, v_kph, src, now_mono])

      # Hold recently seen tracks up to 0.35s to prevent single-frame dropouts
      for idx_p, pt in enumerate(prev_list):
        if idx_p not in used_prev and (now_mono - pt[4]) <= 0.35 and len(new_list) < 2:
          if not any(abs(pt[0] - nl[0]) < 7.5 for nl in new_list):
            new_list.append(pt)

      new_list.sort(key=lambda item: item[0])
      self._smooth[side] = new_list
      for d_sm, y_sm, v_sm, src, _ts in new_list:
        out.append({
          "side": side,
          "d_rel": float(d_sm),
          "y_lane": float(y_sm),
          "v_kph": float(v_sm),
          "source": str(src),
        })
    return out

  def get_raw_tracks(self, now_mono: float, max_age_s: float = 0.45) -> list[dict[str, Any]]:
    """Return fresh ego-frame Bus 1 radar slots with stable integer IDs for cross-traffic estimation."""
    stale_cut = now_mono - max_age_s
    tracks: list[dict[str, Any]] = []
    for addr, rec in list(self._slots_235.items()):
      if rec[4] < stale_cut:
        continue
      tracks.append({"id": int(addr), "d_rel": float(rec[0]), "y_rel": float(rec[1]), "ts": float(rec[4])})
    for addr, rec in list(self._slots_3a5.items()):
      if rec[4] < stale_cut:
        continue
      tracks.append({"id": int(addr) + 0x1000, "d_rel": float(rec[0]), "y_rel": float(rec[1]), "ts": float(rec[4])})
    return tracks

  def get_oncoming_vehicles(
    self,
    *,
    v_ego_ms: float,
    curvature: float,
    now_mono: float,
    max_count: int = 4,
  ) -> list[dict[str, Any]]:
    """Extract genuine opposite-direction oncoming vehicles from Bus 1 radars (0% stationary false positives)."""
    stale_cut = now_mono - 0.45
    cands: list[tuple[float, float, float, str]] = []

    def _check(d_rel: float, y_rel: float, v_rel: float, qual: int, src: str) -> None:
      if not (3.0 <= d_rel <= 68.0):
        return
      v_abs = v_ego_ms + v_rel
      # Strictly opposite direction (<= -2.8 m/s ~ -10 km/h) -> completely ignores stationary guardrails/poles (v_abs ~ 0)!
      if v_abs > -2.8:
        return
      if src == "corner" and qual < 30:
        return
      y_path = 0.5 * curvature * d_rel * d_rel
      y_lane = y_rel - y_path  # + = left (oncoming corridor in Korea right-hand traffic)
      if not (1.9 <= y_lane <= 12.5):
        return
      for prev_d, prev_y, _pv, _ps in cands:
        if abs(d_rel - prev_d) < 5.5 and abs(y_lane - prev_y) < 2.2:
          return
      cands.append((d_rel, y_lane, abs(v_abs) * 3.6, src))

    for d_rel, y_rel, v_rel, qual, ts in self._slots_235.values():
      if ts >= stale_cut:
        _check(d_rel, y_rel, v_rel, qual, "corner")
    for d_rel, y_rel, v_rel, vcnt, ts in self._slots_3a5.values():
      if ts >= stale_cut:
        _check(d_rel, y_rel, v_rel, vcnt, "front")

    cands.sort(key=lambda item: item[0])
    out: list[dict[str, Any]] = []
    for d_rel, y_lane, v_kph, src in cands[:max_count]:
      out.append({
        "d_rel": round(d_rel, 2),
        "y_right": round(-y_lane, 2),
        "v_kph": round(v_kph, 1),
        "kind": "oncoming_car",
        "source": src,
      })
    return out


class Ev4BatteryMonitor:
  """Bridge between Ev4BatteryDecoder (CAN-FD + /dev/shm IPC) and TURZX HUD telemetry."""

  def __init__(self) -> None:
    self.decoder = Ev4BatteryDecoder() if Ev4BatteryDecoder is not None else None
    self._last_shm_sync_mono: float = 0.0

  def reset_trip(self) -> None:
    if self.decoder is None:
      return
    self.decoder.soc_pct = None
    self.decoder.soc_source = None
    self.decoder.start_soc_pct = None
    self.decoder.peak_discharge_kw = None
    self.decoder.peak_regen_kw = None
    self.decoder.motor_rpm = None
    self.decoder.peak_motor_rpm = 0
    self.decoder.kwh_discharged = 0.0
    self.decoder.kwh_regen = 0.0

  def feed_frame(self, bus: int, addr: int, dat: bytes, now_mono: float) -> None:
    if self.decoder is not None:
      self.decoder.feed_frame(bus, addr, dat, now_mono)

  def sync_from_shm(self, now_mono: float | None = None, *, min_interval: float = 0.2) -> bool:
    if self.decoder is None:
      return False
    now = time.monotonic() if now_mono is None else float(now_mono)
    if (now - self._last_shm_sync_mono) < min_interval:
      return False
    self._last_shm_sync_mono = now
    uds_updated = self.decoder.load_uds_cache(only_if_newer=True)
    data = read_ev4_battery_shm()
    if data is None:
      return bool(uds_updated)
    return bool(self.decoder.sync_from_dict(data) or uds_updated)

  def apply_to_telemetry(self, st: HudTelemetryState) -> None:
    d = self.decoder
    if d is None:
      return
    st.batt_soc_pct = d.soc_pct
    st.batt_bms_soc_pct = d.bms_soc_pct
    st.batt_start_soc_pct = d.start_soc_pct
    st.batt_dte_km = d.dte_km
    st.batt_pack_v = d.pack_v
    st.batt_current_a = d.current_a
    st.batt_power_kw = d.power_kw
    st.batt_motor_rpm = d.motor_rpm
    st.batt_peak_motor_rpm = d.peak_motor_rpm
    st.batt_temp_c = d.temp_c
    st.batt_temp_min_c = d.temp_min_c
    st.batt_temp_max_c = d.temp_max_c
    st.batt_module_temps_c = list(d.module_temps_c)
    st.batt_cell_temps_c = list(getattr(d, "cell_temps_c", ()))
    st.batt_cell_min_mv = d.effective_cell_min_mv
    st.batt_cell_max_mv = d.effective_cell_max_mv
    st.batt_cell_diff_mv = d.cell_diff_mv
    st.batt_cells_mv = list(d.cells_mv)
    st.batt_est_eff_km_per_kwh = d.est_eff_km_per_kwh
    st.batt_peak_discharge_kw = d.peak_discharge_kw
    st.batt_peak_regen_kw = d.peak_regen_kw
    st.batt_kwh_discharged = d.kwh_discharged
    st.batt_kwh_regen = d.kwh_regen
    st.batt_soh_pct = d.soh_pct
    st.batt_soh_max_det_cell = d.soh_max_det_cell
    st.batt_soh_min_det_cell = d.soh_min_det_cell
    st.batt_op_time_hr = d.op_time_hr
    st.batt_cum_chg_kwh = d.cum_chg_kwh
    st.batt_cum_dischg_kwh = d.cum_dischg_kwh
    st.batt_cum_chg_ah = d.cum_chg_ah
    st.batt_cum_dischg_ah = d.cum_dischg_ah
    st.batt_quick_charge_count = d.quick_charge_count
    st.batt_normal_charge_count = d.normal_charge_count
    st.batt_uds_status = d.uds_status
    st.batt_remaining_kwh = getattr(d, "remaining_kwh", None)
    st.batt_avail_dischg_kw = getattr(d, "avail_dischg_kw", None)
    st.batt_heater_temp_c = getattr(d, "batt_heater_temp_c", None)
    st.batt_obd_source = str(getattr(d, "obd_source", "") or "")
    st.batt_obd_tpms = list(getattr(d, "obd_tpms", ()) or ())
    h_in = getattr(d, "hvac_indoor_c", None)
    h_out = getattr(d, "hvac_outdoor_c", None)
    st.batt_obd_hvac_indoor_c = h_in if h_in is not None else getattr(d, "obd_hvac_indoor_c", None)
    st.batt_obd_hvac_outdoor_c = h_out if h_out is not None else getattr(d, "obd_hvac_outdoor_c", None)
    st.ev4_illum_raw = getattr(d, "illumination_raw", None)
    st.batt_aux_12v_fine_v = getattr(d, "aux_12v_fine_v", None)
    st.batt_cluster_cons_kwh100 = getattr(d, "cluster_cons_kwh100", None)
    st.batt_cluster_eff_km_kwh = getattr(d, "cluster_eff_km_kwh", None)
    st.batt_pack_throughput_kwh = getattr(d, "pack_throughput_kwh", None)
    st.batt_chg_state = int(getattr(d, "chg_state", 0) or 0)
    st.batt_chg_voltage_v = getattr(d, "chg_voltage_v", None)
    st.batt_chg_current_a = getattr(d, "chg_current_a", None)
    st.batt_chg_power_kw = getattr(d, "chg_power_kw", None)
    st.batt_chg_remain_min = getattr(d, "chg_remain_min", None)
    if st.batt_aux_12v_fine_v is not None and 6.0 <= st.batt_aux_12v_fine_v <= 18.0:
      st.aux_12v = st.batt_aux_12v_fine_v
    if not st.trace_batt_kw and d.kw_history:
      for _, kw in d.kw_history:
        st.trace_batt_kw.append(kw)
    if st.aux_12v is not None and st.batt_aux_12v_fine_v is None:
      d.set_aux_12v(st.aux_12v)

  def get_battery_payload(self, aux_12v: float | None = None) -> dict[str, Any]:
    if self.decoder is None:
      return {"available": False, "live": False, "cached": False, "cell_count": EV4_CELL_COUNT, "cells_mv": [0] * EV4_CELL_COUNT}
    if aux_12v is not None:
      self.decoder.set_aux_12v(aux_12v)
    self.decoder.load_uds_cache(only_if_newer=True)
    live_shm = read_ev4_battery_shm()
    if live_shm is not None:
      self.decoder.sync_from_dict(live_shm)
    payload = self.decoder.to_dict()
    age_s = payload.get("age_s")
    is_live = bool(live_shm is not None or (payload.get("available") and age_s is not None and float(age_s) <= 15.0))
    if is_live:
      payload["live"] = True
      payload["cached"] = False
      payload["cache_age_s"] = 0.0
    else:
      snap = read_ev4_battery_snapshot()
      if snap is not None and (
        payload.get("soc_pct") is None
        or float(snap.get("updated_wall") or 0.0) >= float(payload.get("updated_wall") or 0.0)
      ):
        payload = snap
        if aux_12v is not None and 5.0 <= float(aux_12v) <= 18.0:
          payload["aux_12v"] = round(float(aux_12v), 2)
      elif payload.get("soc_pct") is not None:
        updated_wall = float(payload.get("updated_wall") or 0.0)
        cache_age_s = round(max(0.0, time.time() - updated_wall), 1) if updated_wall > 0.0 else age_s
        payload["available"] = True
        payload["live"] = False
        payload["cached"] = True
        payload["cache_age_s"] = cache_age_s
        payload["current_a"] = None
        payload["power_kw"] = None
        payload["motor_rpm"] = None
        payload["kw_history"] = []
      else:
        payload["live"] = False
        payload["cached"] = False
        payload["cache_age_s"] = None
    used = None
    if payload.get("start_soc_pct") is not None and payload.get("soc_pct") is not None:
      used = round(float(payload["start_soc_pct"]) - float(payload["soc_pct"]), 1)
    payload["used_soc_pct"] = used
    return payload

  def get_debug_dict(self, aux_12v: float | None = None) -> dict[str, Any]:
    payload = self.get_battery_payload(aux_12v)
    return {
      "soc_pct": payload.get("soc_pct"),
      "bms_soc_pct": payload.get("bms_soc_pct"),
      "start_soc_pct": payload.get("start_soc_pct"),
      "used_soc_pct": payload.get("used_soc_pct"),
      "dte_km": payload.get("dte_km"),
      "pack_v": payload.get("pack_v"),
      "current_a": payload.get("current_a"),
      "power_kw": payload.get("power_kw"),
      "motor_rpm": payload.get("motor_rpm"),
      "peak_motor_rpm": payload.get("peak_motor_rpm", 0),
      "temp_c": payload.get("temp_c"),
      "aux_12v": payload.get("aux_12v"),
      "cell_min_mv": payload.get("cell_min_mv", 0),
      "cell_max_mv": payload.get("cell_max_mv", 0),
      "cell_diff_mv": payload.get("cell_diff_mv", 0),
    }


class HudTelemetryState:
  """Compact O(1)-memory live telemetry & 10-second rolling waveform buffers."""

  def __init__(self, car_name: str = "") -> None:
    self.car_name = car_name or "KIA EV4"
    self.onroad = False
    self.v_kph = 0.0
    self.set_kph = 0.0
    self.curve_kph = 0.0
    self.gear = "P"
    self.enabled = False
    self.lat_active = False
    self.long_active = False
    self.is_e2e = True
    self.auto_hold = False
    self.brake_pressed = False
    self.gas_pressed = False
    self.standstill = False

    self.navi_active = 0
    self.is_nda2 = False
    self.cam_type = 0
    self.cam_rear_passed = False
    self.cam_limit_kph = 0
    self.cam_dist_m = 0
    self.section_limit_kph = 0
    self.section_dist_m = 0
    self.section_avg_kph = 0
    self.section_target_kph = 0.0
    self.section_cannot_meet = False
    self._section_fused_limit = False
    self._section_fused_dist = False
    self._section_fused_avg = False
    self.yaw_rate_rad_s = 0.0
    self.section_left_s = 0
    self.road_limit_kph = 0
    self.car_nav_limit_kph = 0
    self.road_name = ""

    self.ts_distance = 0
    self.ts_red = False
    self.ts_left = False
    self.ts_green = False
    self.ts_red_s = 0
    self.ts_left_s = 0
    self.ts_green_s = 0
    self.cits_stop_active = False
    self.cits_stop_state = "idle"
    self.cits_stop_dist_m = 0.0
    self.cutin_active = False
    self.cutin_alert = False
    self.cutin_stage = ""
    self.cutin_side = ""
    self.cutin_dist_m = 0.0
    self.cutin_v_kph = 0.0
    self.cutin_v_inward = 0.0
    self.cutin_ttc_s = 99.0
    self.mr_left_convoy_active = False
    self.mr_left_convoy_count = 0
    self.mr_right_convoy_active = False
    self.mr_right_convoy_count = 0
    self.mr_left_slot: dict[str, Any] = {}
    self.mr_right_slot: dict[str, Any] = {}
    self.mr_mutual_left = False
    self.mr_mutual_left_dist_m = 0.0
    self.mr_mutual_right = False
    self.mr_mutual_right_dist_m = 0.0
    self.long_plan_source = ""
    self.fsd_stats: dict[str, int] = {}

    self.lead_present = False
    self.lead_radar = False
    self.lead_d_rel = 0.0
    self.lead_v_kph = 0.0
    self.gap_bars = 3
    self.time_gap_s: float | None = None

    # Option 1 (BSD/BCW from carState) + Option 2 (Bus 1 multi-radar side-lane vehicles)
    self.left_blindspot = False
    self.right_blindspot = False
    self.left_blinker = False
    self.right_blinker = False
    self._bsd_left_until = 0.0
    self._bsd_right_until = 0.0
    self.side_vehicles: list[dict[str, Any]] = []
    self.oncoming_vehicles: list[dict[str, Any]] = []

    self.des_angle_deg = 0.0
    self.act_angle_deg = 0.0
    self.angle_err_deg = 0.0
    self.steer_rate_deg_s = 0.0
    self.driver_torque = 0.0
    self.torque_output_can = 0.0
    self.steer_pressed = False
    self.steer_fault = False
    self.live_steer_ratio: float | None = None
    self.angle_offset_avg_deg = 0.0
    self.curvature = 0.0
    self.desired_curvature = 0.0

    self.path_y_coeffs: list[float] = []
    self.lane_left_y = -1.75
    self.lane_right_y = 1.75
    self.lane_left_prob = 0.7
    self.lane_right_prob = 0.7
    self.lane_change_state: str = "off"
    self.lane_change_dir: int = 0
    self.lane_slide_lanes: float = 0.0
    self.road_phase_m = 0.0

    self.a_ego = 0.0
    self.a_target = 0.0
    self.jerk_ms3 = 0.0
    self.fcw = False
    self.last_stop_dist_m: float | None = None
    self.pre_stop_jerk = 0.0

    self.tpms_enabled = False
    self.tpms_fl = 0.0
    self.tpms_fr = 0.0
    self.tpms_rl = 0.0
    self.tpms_rr = 0.0
    self.max_temp_c = 0.0
    self.cpu_pct = 0.0
    self.mem_pct = 0.0
    self.gpu_pct = 0.0
    self.device_ip = ""
    self.scc_bus: int = 0

    # EV4 HV battery (passive Bus 0 BMS) & 12V aux voltage (peripheralState)
    self.batt_soc_pct: float | None = None
    self.batt_bms_soc_pct: float | None = None
    self.batt_start_soc_pct: float | None = None
    self.batt_dte_km: int | None = None
    self.batt_pack_v: float | None = None
    self.batt_current_a: float | None = None
    self.batt_power_kw: float | None = None
    self.batt_motor_rpm: int | None = None
    self.batt_peak_motor_rpm: int = 0
    self.batt_temp_c: float | None = None
    self.batt_temp_min_c: float | None = None
    self.batt_temp_max_c: float | None = None
    self.batt_module_temps_c: list[int] = []
    self.batt_cell_temps_c: list[float] = []
    self.batt_cell_min_mv: int = 0
    self.batt_cell_max_mv: int = 0
    self.batt_cell_diff_mv: int = 0
    self.batt_cells_mv: list[int] = [0] * EV4_CELL_COUNT
    self.batt_est_eff_km_per_kwh: float | None = None
    self.batt_peak_discharge_kw: float | None = None
    self.batt_peak_regen_kw: float | None = None
    self.batt_kwh_discharged: float = 0.0
    self.batt_kwh_regen: float = 0.0
    self.batt_soh_pct: float | None = None
    self.batt_soh_max_det_cell: int | None = None
    self.batt_soh_min_det_cell: int | None = None
    self.batt_op_time_hr: float | None = None
    self.batt_cum_chg_kwh: float | None = None
    self.batt_cum_dischg_kwh: float | None = None
    self.batt_cum_chg_ah: float | None = None
    self.batt_cum_dischg_ah: float | None = None
    self.batt_quick_charge_count: int | None = None
    self.batt_normal_charge_count: int | None = None
    self.batt_uds_status: str = "pending"
    self.batt_remaining_kwh: float | None = None
    self.batt_avail_dischg_kw: float | None = None
    self.batt_heater_temp_c: float | None = None
    self.batt_obd_source: str = ""
    self.batt_obd_tpms: list[dict[str, Any]] = []
    self.batt_obd_hvac_indoor_c: float | None = None
    self.batt_obd_hvac_outdoor_c: float | None = None
    self.trace_batt_kw: deque[float] = deque(maxlen=300)
    self.aux_12v: float | None = None

    # EV4 Rear Corner Long-Range (25~88m) + Stock ADASIS + 0x2A3 TBT
    self.left_far_rear: bool = False
    self.right_far_rear: bool = False
    self.left_rear_dist_m: float = 0.0
    self.right_rear_dist_m: float = 0.0
    self.left_rear_closing_ms: float = 0.0
    self.right_rear_closing_ms: float = 0.0
    self.left_rear_ttc_s: float = 99.0
    self.right_rear_ttc_s: float = 99.0
    self.left_rear_receding: bool = False
    self.right_rear_receding: bool = False
    self.left_rear_saturated: bool = False
    self.right_rear_saturated: bool = False
    self.adasis_available: bool = False
    self.adasis_speed_limit_kph: int = 0
    self.adasis_cam_kph: int = 0
    self.adasis_cam_dist_m: int = 0
    self.adasis_cam_kind: int = 0
    self.adasis_cam_is_rear: bool = False
    self.adasis_bump_dist_m: int = 0
    self.adasis_section_kph: int = 0
    self.adasis_section_dist_m: int = 0
    self.adasis_section_active: bool = False
    self.adasis_section_avg_kph: int = 0
    self.adasis_section_bank_s: float = 0.0
    self.adasis_section_allowance_kph: float = 0.0
    self.adasis_map_lane_count: int = 0
    self.adasis_segment_lane_count: int = 0
    self.adasis_curve_kph: float = 0.0
    self.adasis_curve_is_ramp: bool = False
    self.adasis_frw_info: int = 0
    self.adasis_highway_exit: bool = False
    self.adasis_stub_dist_m: int = 0
    self.adasis_tunnel_active: bool = False
    self.adasis_toll_active: bool = False
    self.adasis_road_type: str = ""

    # EV4 CAN Upgrades (#1 Lane Cam + 0x1EA Lane Pos, #2 TSR + 0x380, #3 Ambient/Tunnel Dark, #4 Front-Corner Radar, #5 Chassis)
    self.lane_left_style: str = "none"
    self.lane_right_style: str = "none"
    self.lane_left_solid: bool = False
    self.lane_right_solid: bool = False
    self.lane_left_yellow: bool = False
    self.lane_right_yellow: bool = False
    self.lane_left_blue: bool = False
    self.lane_right_blue: bool = False
    self.lane_current: int = 0
    self.lane_count: int = 0
    self.lane_pos_label: str = ""
    self.hba_icon: int = 0
    self._lane_pos_hold_cur: int = 0
    self._lane_pos_hold_cnt: int = 0
    self._lane_pos_hold_until: float = 0.0
    self.road_edge_left_m: float = 0.0
    self.road_edge_right_m: float = 0.0
    self.road_edge_left_std: float = 9.9
    self.road_edge_right_std: float = 9.9
    self.mv_l2_prob: float = 0.0
    self.mv_l1_prob: float = 0.0
    self.mv_r1_prob: float = 0.0
    self.mv_r2_prob: float = 0.0
    self.mv_l2_y: float = 0.0
    self.mv_l1_y: float = 0.0
    self.mv_r1_y: float = 0.0
    self.mv_r2_y: float = 0.0
    self._smooth_lane_center_m: float = 0.0
    self.mr_max_left_lat_m: float = 0.0
    self.mr_max_right_lat_m: float = 0.0
    self.atc_lane_cur: int = 0
    self.atc_lane_tot: int = 0
    self.atc_lane_left: int = 0
    self.atc_lane_right: int = 0
    self.atc_lane_conf: float = 0.0
    self.atc_lane_source: str = "none"
    self.atc_lane_label: str = ""
    self._lane_estimator = HybridLaneEstimator(hysteresis_frames=4) if HybridLaneEstimator is not None else None
    self._prev_hud_lc_state: str = "off"
    self._prev_hud_lc_dir: int = 0

    self.tsr_available: bool = False
    self.tsr_speed_limit_kph: int = 0
    self.tsr_aux_label: str = ""
    self.tsr_school_zone: bool = False
    self.tsr_weather_label: str = ""
    self.tsr_overspeed_flash: bool = False
    self.tsr_icy_warn: bool = False
    self.tsr_fault_das: int = 0
    self.tsr_sensor_blocked: bool = False
    self.tsr_section_alert: bool = False
    self.tsr_section_limit_kph: int = 0
    self._bus1_380_until: float = 0.0
    self._bus1_380_section: bool = False
    self._bus1_380_limit: int = 0

    self.front_left_blocking: bool = False
    self.front_left_dist_m: float = 0.0
    self.front_right_blocking: bool = False
    self.front_right_dist_m: float = 0.0

    self.chassis_available: bool = False
    self.chassis_imu_available: bool = False
    self.chassis_lat_g: float = 0.0
    self.chassis_long_g: float = 0.0
    self.chassis_brake_bar: float = 0.0
    self.chassis_tcs_available: bool = False
    self.chassis_brake_light: bool = False
    self.chassis_epb_active: bool = False
    self.ambient_dark_available: bool = False
    self.ambient_dark_active: bool = False
    self.ev4_illum_raw: int | None = None
    self._illum_dark_latched: bool | None = None
    self._illum_dark_since: float = 0.0
    self.batt_aux_12v_fine_v: float | None = None
    self.batt_cluster_cons_kwh100: float | None = None
    self.batt_cluster_eff_km_kwh: float | None = None
    self.batt_pack_throughput_kwh: float | None = None
    self.batt_chg_state: int = 0
    self.batt_chg_voltage_v: float | None = None
    self.batt_chg_current_a: float | None = None
    self.batt_chg_power_kw: float | None = None
    self.batt_chg_remain_min: int | None = None
    self.chassis_axle_slip_pct: float = 0.0
    self.chassis_slip_active: bool = False

    self.screen_brightness_pct: int | None = None
    self._auto_dark_latched: bool = False
    self._tunnel_since: float = 0.0
    self._tunnel_off_since: float = 0.0
    self._tunnel_latched: bool = False
    self._amb_dark_since: float = 0.0
    self._amb_dark_latched: bool | None = None

    # Openpilot official alert fields (selfdriveState) + Second Lead (leadTwo) + temporal stability
    self.alert_text1: str = ""
    self.alert_text2: str = ""
    self.alert_status: int = 0   # 0=normal/info, 1=userPrompt/caution, 2=critical/danger
    self.alert_size: int = 0     # 0=none, 1=small, 2=mid, 3=full
    self.lead_two_present: bool = False
    self.lead_two_radar: bool = False
    self.lead_two_d_rel: float = 0.0
    self.lead_two_v_kph: float = 0.0
    self.lead_y_rel: float = 0.0
    self._lead_hold_until: float = 0.0
    self._lead_last_d_rel: float = 0.0
    self._lead_last_y_rel: float = 0.0
    self._lead_last_v_rel: float = 0.0
    self._lead_last_v_kph: float = 0.0
    self._lead_last_radar: bool = False
    self._lane_left_steady_on: bool = True
    self._lane_right_steady_on: bool = True

    # Camera AR calibrated 3D->2D projection telemetry (populated from extrinsicsCalibration + modelV2)
    self.ar_rpy_calib: tuple[float, float, float] = (0.0, -0.039, 0.009)
    self.ar_cam_height_m: float = 1.22
    self.ar_cam_src_size: tuple[int, int] = (1344, 760)
    self.ar_pos_xyz: tuple[list[float], list[float], list[float]] | None = None
    self.ar_lanes_xyz: list[tuple[list[float], list[float], list[float]]] = []
    self.ar_road_edges_xyz: list[tuple[list[float], list[float], list[float]]] = []
    self.route_remain_dist_m: int = 0
    self.route_remain_time_s: int = 0
    self.route_coords: list[tuple[float, float]] = []
    self.route_traffic_segments: list[tuple[float, str]] = []
    # Rich 3D perception & road-marking objects (fed by /dev/shm/ffsd_perception.json or C-ITS/Navi fusion)
    self.ffsd_objects: list[dict[str, Any]] = []
    self.ffsd_crosswalks: list[dict[str, Any]] = []
    self.ffsd_road_arrows: list[dict[str, Any]] = []
    self.ffsd_yellow_hatch: dict[str, Any] | None = None
    self.ffsd_double_yellow_left: bool = False
    self.tmap_turn_info: list[int] = []
    self.tmap_direction_lanes: dict[str, list[int]] = {}
    self.osm_roads: list[dict[str, Any]] = []
    self.osm_water: list[dict[str, Any]] = []
    self.osm_parks: list[dict[str, Any]] = []
    self.osm_buildings: list[dict[str, Any]] = []
    self.osm_labels: list[dict[str, Any]] = []
    self.osm_crosswalks: list[dict[str, Any]] = []
    self.osm_map_loaded: bool = False
    self.osm_snap_pose: tuple[float, float, float] | None = None
    self.osm_match_mode: str = "idle"
    self.osm_match_source: str = "none"
    self.osm_match_road_name: str = ""
    self.osm_match_dist_m: float = 0.0
    self.osm_match_dr_m: float = 0.0
    self.ffsd_vision_state: str = "idle"
    self.ffsd_hipass_cam: dict[str, Any] = {}
    self.tmap_etc_info: list[int] = []
    self.tmap_current_lane: int = 0
    self.tmap_hipass_lanes: list[int] = []
    self.bus_lane_zone: bool = False

    self.tbt_active: bool = False
    self.tbt_label: str = ""
    self.tbt_dir: str = "none"
    self.tbt_mode: str = ""
    self.tbt_dist_m: int = 0
    self.tbt_next_dir: str = "none"
    self.tbt_next_dist_m: int = 0
    self.tbt_turn_source: int = 0
    self.tbt_source: str = ""
    self.atc_active: bool = False
    self.atc_mode: int = 0
    self.atc_phase: str = "off"
    self.atc_action: str = "none"
    self.atc_hud_badge: str = ""
    self.atc_blinker_req: str = "none"
    self.atc_blocked_reason: str = ""
    self.atc_target_speed_kph: float = 0.0
    self.atc_overtake_stage: str = "none"
    self.atc_overtake_boost_kph: float = 0.0
    self.atc_manual_blocked_reason: str = ""
    self.atc_queued_dir: str = "none"
    self.atc_manual_return_alert: bool = False
    self.atc_gap_seek_mode: str = "none"
    self.atc_odd_degraded_reason: str = ""
    self.atc_return_retry_count: int = 0
    self.atc_return_retry_max: int = 2
    self.atc_profile: int = 1
    self.atc_overtake_accel_cap: float = 0.0
    self.atc_gap_seek_offset_kph: float = 0.0
    self.atc_pass_through_active: bool = False
    self.atc_shyness_offset_m: float = 0.0
    self.atc_target_lane: int = 0
    self.gps_valid: bool = False
    self.gps_frozen: bool = False
    self.gps_lat: float = 0.0
    self.gps_lon: float = 0.0
    self.gps_heading_deg: float = 0.0
    self.ext_gps_valid: bool = False
    self.ext_gps_lat: float = 0.0
    self.ext_gps_lon: float = 0.0
    self.ext_gps_heading_deg: float | None = None
    self.ext_gps_accuracy_m: float = 99.0
    self.ext_gps_source: str = "ublox_ext"
    self._ext_gps_mono: float = 0.0

    # 10s rolling buffers (sampled ~10 Hz -> 100 pts)
    self.trace_des_angle: deque[float] = deque(maxlen=100)
    self.trace_act_angle: deque[float] = deque(maxlen=100)
    self.trace_steer_ovr: deque[bool] = deque(maxlen=100)
    self.trace_a_target: deque[float] = deque(maxlen=100)
    self.trace_a_ego: deque[float] = deque(maxlen=100)
    self.trace_steer_rate: deque[float] = deque(maxlen=100)
    self.trace_straight_err: deque[float] = deque(maxlen=100)

    # 3s driver override snapshot hold
    self.hold_until_mono = 0.0
    self.hold_kind = ""
    self.hold_driver_tq = 0.0
    self.hold_angle_err = 0.0
    self.hold_jerk = 0.0

    # 6s web param change banner
    self.recent_change_text = ""
    self.recent_change_until_mono = 0.0

    self._prev_a_ego: float | None = None
    self._prev_ts_mono = 0.0
    self._prev_standstill = False
    self._pre_stop_max_jerk = 0.0
    self._last_trace_mono = 0.0

  def apply_ev4_adas_navi(self, data: dict[str, Any] | None) -> None:
    if not isinstance(data, dict):
      self.left_far_rear = False
      self.right_far_rear = False
      self.left_rear_dist_m = 0.0
      self.right_rear_dist_m = 0.0
      self.left_rear_closing_ms = 0.0
      self.right_rear_closing_ms = 0.0
      self.left_rear_ttc_s = 99.0
      self.right_rear_ttc_s = 99.0
      self.left_rear_receding = False
      self.right_rear_receding = False
      self.left_rear_saturated = False
      self.right_rear_saturated = False
      self.adasis_available = False
      self.adasis_speed_limit_kph = 0
      self.adasis_cam_kph = 0
      self.adasis_cam_dist_m = 0
      self.adasis_cam_kind = 0
      self.adasis_cam_is_rear = False
      self.adasis_bump_dist_m = 0
      self.adasis_section_kph = 0
      self.adasis_section_dist_m = 0
      self.adasis_section_active = False
      self.adasis_section_avg_kph = 0
      self.adasis_section_bank_s = 0.0
      self.adasis_section_allowance_kph = 0.0
      self.adasis_map_lane_count = 0
      self.adasis_segment_lane_count = 0
      self.adasis_curve_kph = 0.0
      self.adasis_curve_is_ramp = False
      self.adasis_frw_info = 0
      self.adasis_highway_exit = False
      self.adasis_stub_dist_m = 0
      self.adasis_tunnel_active = False
      self.adasis_toll_active = False
      self.adasis_road_type = ""
      self.lane_left_style = "none"
      self.lane_right_style = "none"
      self.lane_left_solid = False
      self.lane_right_solid = False
      self.lane_left_yellow = False
      self.lane_right_yellow = False
      self.lane_left_blue = False
      self.lane_right_blue = False
      self.lane_current = 0
      self.lane_count = 0
      self.lane_pos_label = ""
      self.hba_icon = 0
      self.tsr_available = False
      self.tsr_speed_limit_kph = 0
      self.tsr_aux_label = ""
      self.tsr_school_zone = False
      self.tsr_weather_label = ""
      self.tsr_overspeed_flash = False
      self.tsr_icy_warn = False
      self.tsr_fault_das = 0
      self.tsr_sensor_blocked = False
      self.tsr_section_alert = False
      self.tsr_section_limit_kph = 0
      self.front_left_blocking = False
      self.front_left_dist_m = 0.0
      self.front_right_blocking = False
      self.front_right_dist_m = 0.0
      self.chassis_available = False
      self.chassis_imu_available = False
      self.yaw_rate_rad_s = 0.0
      self.chassis_lat_g = 0.0
      self.chassis_long_g = 0.0
      self.chassis_brake_bar = 0.0
      self.chassis_tcs_available = False
      self.chassis_brake_light = False
      self.chassis_epb_active = False
      self.ambient_dark_available = False
      self.ambient_dark_active = False
      self.chassis_axle_slip_pct = 0.0
      self.chassis_slip_active = False
      self.tbt_active = False
      self.tbt_label = ""
      self.tbt_dir = "none"
      self.tbt_mode = ""
      self.tbt_dist_m = 0
      self.tbt_next_dir = "none"
      self.tbt_next_dist_m = 0
      self.tbt_turn_source = 0
      self.tbt_source = ""
      self.tmap_rec_lanes: list[int] = []
      self.tmap_lane_count = 0
      self.route_curve_kph = 0.0
      self.gps_valid = False
      self.gps_lat = 0.0
      self.gps_lon = 0.0
      self.gps_heading_deg = 0.0
      self.cutin_active = False
      self.cutin_alert = False
      self.cutin_stage = ""
      self.cutin_side = ""
      self.cutin_dist_m = 0.0
      self.cutin_v_kph = 0.0
      self.cutin_v_inward = 0.0
      self.cutin_ttc_s = 99.0
      self.mr_left_convoy_active = False
      self.mr_left_convoy_count = 0
      self.mr_right_convoy_active = False
      self.mr_right_convoy_count = 0
      self.mr_left_slot = {}
      self.mr_right_slot = {}
      self.mr_mutual_left = False
      self.mr_mutual_left_dist_m = 0.0
      self.mr_mutual_right = False
      self.mr_mutual_right_dist_m = 0.0
      return

    rr = data.get("rear_radar") if isinstance(data.get("rear_radar"), dict) else {}
    left_rr = rr.get("left") if isinstance(rr.get("left"), dict) else {}
    right_rr = rr.get("right") if isinstance(rr.get("right"), dict) else {}
    fl_rr = rr.get("front_left") if isinstance(rr.get("front_left"), dict) else {}
    fr_rr = rr.get("front_right") if isinstance(rr.get("front_right"), dict) else {}
    self.left_far_rear = bool(left_rr.get("far_approach", False))
    self.right_far_rear = bool(right_rr.get("far_approach", False))
    self.left_rear_dist_m = _finite(left_rr.get("dist_m", 0.0), 0.0)
    self.right_rear_dist_m = _finite(right_rr.get("dist_m", 0.0), 0.0)
    self.left_rear_closing_ms = _finite(left_rr.get("closing_ms", 0.0), 0.0)
    self.right_rear_closing_ms = _finite(right_rr.get("closing_ms", 0.0), 0.0)
    self.left_rear_ttc_s = _finite(left_rr.get("rear_ttc_s", 99.0), 99.0)
    self.right_rear_ttc_s = _finite(right_rr.get("rear_ttc_s", 99.0), 99.0)
    self.left_rear_receding = bool(left_rr.get("receding", False))
    self.right_rear_receding = bool(right_rr.get("receding", False))
    self.left_rear_saturated = bool(left_rr.get("saturated", False))
    self.right_rear_saturated = bool(right_rr.get("saturated", False))
    self.front_left_blocking = bool(fl_rr.get("blocking", False))
    self.front_left_dist_m = _finite(fl_rr.get("dist_m", 0.0), 0.0)
    self.front_right_blocking = bool(fr_rr.get("blocking", False))
    self.front_right_dist_m = _finite(fr_rr.get("dist_m", 0.0), 0.0)

    ad = data.get("adasis") if isinstance(data.get("adasis"), dict) else {}
    self.adasis_available = bool(ad.get("available", False))
    self.adasis_speed_limit_kph = max(0, int(_finite(ad.get("speed_limit_kph", 0), 0)))
    self.adasis_cam_kph = max(0, int(_finite(ad.get("cam_speed_kph", 0), 0)))
    self.adasis_cam_dist_m = max(0, int(round(_finite(ad.get("cam_dist_m", 0.0), 0.0))))
    self.adasis_cam_kind = max(0, int(_finite(ad.get("cam_kind", 0), 0)))
    self.adasis_cam_is_rear = bool(ad.get("cam_is_rear", False))
    self.adasis_bump_dist_m = max(0, int(round(_finite(ad.get("bump_dist_m", 0.0), 0.0))))
    self.adasis_section_kph = max(0, int(_finite(ad.get("section_speed_kph", 0), 0)))
    self.adasis_section_dist_m = max(0, int(round(_finite(ad.get("section_dist_m", 0.0), 0.0))))
    self.adasis_section_active = bool(ad.get("section_active", False))
    self.adasis_section_avg_kph = max(0, int(round(_finite(ad.get("section_avg_kph", 0.0), 0.0))))
    self.adasis_section_bank_s = _finite(ad.get("section_bank_s", 0.0), 0.0)
    self.adasis_section_allowance_kph = max(0.0, _finite(ad.get("section_allowance_kph", 0.0), 0.0))
    self.adasis_map_lane_count = max(0, int(_finite(ad.get("map_lane_count", 0), 0)))
    self.adasis_segment_lane_count = max(0, int(_finite(ad.get("segment_lane_count", 0), 0)))
    self.adasis_curve_kph = max(0.0, _finite(ad.get("curve_preview_kph", 0.0), 0.0))
    self.adasis_curve_is_ramp = bool(ad.get("curve_is_ramp", False))
    self.adasis_frw_info = max(0, int(_finite(ad.get("frw_info", 0), 0)))
    self.adasis_highway_exit = bool(ad.get("highway_exit_active", False))
    self.adasis_stub_dist_m = max(0, int(round(_finite(ad.get("stub_dist_m", 0.0), 0.0))))
    self.adasis_tunnel_active = bool(ad.get("tunnel_active", False))
    self.adasis_toll_active = bool(ad.get("toll_active", False))
    self.adasis_road_type = str(ad.get("road_type_label") or "")

    lc = data.get("lane_cam") if isinstance(data.get("lane_cam"), dict) else {}
    if lc.get("available"):
      self.lane_left_style = str(lc.get("left_style") or "none")
      self.lane_right_style = str(lc.get("right_style") or "none")
      self.lane_left_solid = bool(lc.get("left_solid", False))
      self.lane_right_solid = bool(lc.get("right_solid", False))
      self.lane_left_yellow = bool(lc.get("left_yellow", False))
      self.lane_right_yellow = bool(lc.get("right_yellow", False))
      self.lane_left_blue = bool(lc.get("left_blue", False)) or self.lane_left_style in ("blue_solid", "blue_dashed")
      self.lane_right_blue = bool(lc.get("right_blue", False)) or self.lane_right_style in ("blue_solid", "blue_dashed")
      raw_cur = max(0, int(_finite(lc.get("current_lane", 0), 0)))
      raw_cnt = max(0, int(_finite(lc.get("lane_count", 0), 0)))
      now_l = time.monotonic()
      if 1 <= raw_cur <= raw_cnt < 15:
        self.lane_current = raw_cur
        self.lane_count = raw_cnt
        self.lane_pos_label = str(lc.get("lane_pos_label") or f"{raw_cur}/{raw_cnt}차로")
        self._lane_pos_hold_cur = raw_cur
        self._lane_pos_hold_cnt = raw_cnt
        self._lane_pos_hold_until = now_l + 2.2
      elif self._lane_pos_hold_cur > 0 and now_l < self._lane_pos_hold_until:
        self.lane_current = self._lane_pos_hold_cur
        self.lane_count = self._lane_pos_hold_cnt
        self.lane_pos_label = f"{self._lane_pos_hold_cur}/{self._lane_pos_hold_cnt}차로"
      else:
        self.lane_current = 0
        self.lane_count = 0
        self.lane_pos_label = ""
      self.hba_icon = max(0, int(_finite(lc.get("hba_icon", 0), 0)))
    else:
      self.lane_left_style = "none"
      self.lane_right_style = "none"
      self.lane_left_solid = False
      self.lane_right_solid = False
      self.lane_left_yellow = False
      self.lane_right_yellow = False
      self.lane_left_blue = False
      self.lane_right_blue = False
      self.lane_current = 0
      self.lane_count = 0
      self.lane_pos_label = ""
      self.hba_icon = 0

    tsr = data.get("tsr") if isinstance(data.get("tsr"), dict) else {}
    self.tsr_available = bool(tsr.get("available", False))
    self.tsr_speed_limit_kph = max(0, int(_finite(tsr.get("speed_limit_kph", 0), 0)))
    self.tsr_aux_label = str(tsr.get("aux_sign_label") or "")
    self.tsr_school_zone = bool(tsr.get("school_zone", False))
    self.tsr_weather_label = str(tsr.get("weather_label") or "")
    self.tsr_overspeed_flash = bool(tsr.get("overspeed_flash", False))
    self.tsr_icy_warn = bool(tsr.get("icy_warn", False))
    self.tsr_fault_das = max(0, int(_finite(tsr.get("fault_das", 0), 0)))
    self.tsr_sensor_blocked = bool(tsr.get("sensor_blocked", self.tsr_fault_das in (2, 3, 4)))
    now_m = time.monotonic()
    b1_380_fresh = now_m < self._bus1_380_until
    self.tsr_section_alert = bool(tsr.get("section_alert", False)) or (b1_380_fresh and self._bus1_380_section)
    lim_380_shm = max(0, int(_finite(tsr.get("section_limit_380", 0), 0)))
    self.tsr_section_limit_kph = lim_380_shm if lim_380_shm > 0 else (self._bus1_380_limit if b1_380_fresh else 0)

    ch = data.get("chassis") if isinstance(data.get("chassis"), dict) else {}
    self.chassis_available = bool(ch.get("available", False))
    self.chassis_imu_available = bool(ch.get("imu_available", False))
    self.yaw_rate_rad_s = math.radians(_finite(ch.get("yaw_rate_dps", 0.0), 0.0)) if self.chassis_imu_available else 0.0
    self.chassis_lat_g = _finite(ch.get("lat_g", 0.0), 0.0)
    self.chassis_long_g = _finite(ch.get("long_g", 0.0), 0.0)
    self.chassis_brake_bar = max(0.0, _finite(ch.get("brake_bar", 0.0), 0.0))
    self.chassis_tcs_available = bool(ch.get("tcs_available", False))
    self.chassis_brake_light = bool(ch.get("brake_light", False))
    self.chassis_epb_active = bool(ch.get("epb_active", False))
    self.ambient_dark_available = bool(ch.get("ambient_dark_available", False))
    self.ambient_dark_active = bool(ch.get("ambient_dark", False))
    self.chassis_axle_slip_pct = max(0.0, _finite(ch.get("axle_slip_pct", 0.0), 0.0))
    self.chassis_slip_active = bool(ch.get("slip_active", False))

    mr = data.get("multi_radar") if isinstance(data.get("multi_radar"), dict) else {}
    self.mr_max_left_lat_m = max(0.0, _finite(mr.get("max_left_lat_m", 0.0), 0.0))
    self.mr_max_right_lat_m = max(0.0, _finite(mr.get("max_right_lat_m", 0.0), 0.0))
    ci = mr.get("cutin") if isinstance(mr.get("cutin"), dict) else {}
    self.cutin_active = bool(ci.get("active", False))
    self.cutin_alert = bool(ci.get("alert", self.cutin_active))
    self.cutin_stage = str(ci.get("stage") or "")
    self.cutin_side = str(ci.get("side") or "")
    self.cutin_dist_m = max(0.0, _finite(ci.get("dist_m", 0.0), 0.0))
    self.cutin_v_kph = max(0.0, _finite(ci.get("v_kph", 0.0), 0.0))
    self.cutin_v_inward = max(0.0, _finite(ci.get("v_inward_ms", 0.0), 0.0))
    self.cutin_ttc_s = max(0.0, _finite(ci.get("ttc_s", 99.0), 99.0))
    ll_mr = mr.get("left_lane") if isinstance(mr.get("left_lane"), dict) else {}
    rl_mr = mr.get("right_lane") if isinstance(mr.get("right_lane"), dict) else {}
    self.mr_left_convoy_active = bool(ll_mr.get("convoy_active", False))
    self.mr_left_convoy_count = max(0, int(_finite(ll_mr.get("convoy_count", 0), 0)))
    self.mr_right_convoy_active = bool(rl_mr.get("convoy_active", False))
    self.mr_right_convoy_count = max(0, int(_finite(rl_mr.get("convoy_count", 0), 0)))
    self.mr_left_slot = dict(ll_mr.get("best_slot")) if isinstance(ll_mr.get("best_slot"), dict) else {}
    self.mr_right_slot = dict(rl_mr.get("best_slot")) if isinstance(rl_mr.get("best_slot"), dict) else {}
    mm_mr = mr.get("mutual_merge") if isinstance(mr.get("mutual_merge"), dict) else {}
    self.mr_mutual_left = bool(mm_mr.get("left", False))
    self.mr_mutual_left_dist_m = max(0.0, _finite(mm_mr.get("left_dist_m", 0.0), 0.0))
    self.mr_mutual_right = bool(mm_mr.get("right", False))
    self.mr_mutual_right_dist_m = max(0.0, _finite(mm_mr.get("right_dist_m", 0.0), 0.0))

    tbt = data.get("tbt") if isinstance(data.get("tbt"), dict) else {}
    self.tbt_active = bool(tbt.get("active", False))
    self.tbt_label = str(tbt.get("label") or "")
    self.tbt_dir = str(tbt.get("direction") or "none")
    self.tbt_mode = str(tbt.get("mode") or "")
    self.tbt_dist_m = max(0, int(round(_finite(tbt.get("dist_m", 0.0), 0.0))))
    self.tbt_next_dir = "none"
    self.tbt_next_dist_m = max(0, int(round(_finite(tbt.get("next_dist_m", 0.0), 0.0))))
    self.tbt_turn_source = max(0, int(_finite(tbt.get("turn_source", 0), 0)))
    self.tbt_source = self.tbt_mode if self.tbt_active else ""

    gps = data.get("gps") if isinstance(data.get("gps"), dict) else {}
    self.gps_valid = bool(gps.get("valid", False))
    self.gps_frozen = bool(gps.get("frozen", False))
    self.gps_lat = _finite(gps.get("lat", 0.0), 0.0)
    self.gps_lon = _finite(gps.get("lon", 0.0), 0.0)
    raw_gh = gps.get("heading_deg")
    self.gps_heading_deg = _finite(raw_gh, self.gps_heading_deg) if raw_gh is not None else self.gps_heading_deg

  def _clear_fused_section_backfill(self) -> None:
    self.section_target_kph = 0.0
    self.section_cannot_meet = False
    if self._section_fused_avg:
      self.section_avg_kph = 0
      self._section_fused_avg = False
    if self._section_fused_limit:
      self.section_limit_kph = 0
      self._section_fused_limit = False
    if self._section_fused_dist:
      self.section_dist_m = 0
      self._section_fused_dist = False

  def apply_navi_tbt(self, nda_status: dict[str, Any] | None) -> None:
    """Apply 1st-priority external TBT (CarrotNavi v2 TCP 7714, nMirrorOS TCP 2845, or CarrotLink UDP 7706) over stock 0x2A3 TBT."""
    if not isinstance(nda_status, dict):
      self._clear_fused_section_backfill()
      return
    lg = nda_status.get("lane_guidance")
    if isinstance(lg, dict) and bool(lg.get("active", False)):
      self.tmap_lane_count = max(0, int(_finite(lg.get("count", 0), 0)))
      self.tmap_current_lane = max(0, int(_finite(lg.get("tmap_current_lane", 0), 0)))
      self.tmap_rec_lanes = [int(x) for x in (lg.get("recommended_lanes") or ()) if int(x) > 0]
      self.tmap_hipass_lanes = [int(x) for x in (lg.get("hipass_lanes") or ()) if int(x) > 0]
      raw_ti = lg.get("turn_info")
      self.tmap_turn_info = [int(_finite(x, 0)) for x in raw_ti[:16]] if isinstance(raw_ti, list) else []
      raw_ei = lg.get("etc_info")
      self.tmap_etc_info = [int(_finite(x, 0)) for x in raw_ei[:16]] if isinstance(raw_ei, list) else []
      raw_dl = lg.get("direction_lanes")
      self.tmap_direction_lanes = (
        {str(k): [int(i) for i in v if int(i) > 0] for k, v in raw_dl.items() if isinstance(v, list)}
        if isinstance(raw_dl, dict) else {}
      )
    else:
      self.tmap_lane_count = 0
      self.tmap_current_lane = 0
      self.tmap_rec_lanes = []
      self.tmap_hipass_lanes = []
      self.tmap_turn_info = []
      self.tmap_etc_info = []
      self.tmap_direction_lanes = {}
    lz = nda_status.get("law_zones")
    self.bus_lane_zone = bool(isinstance(lz, dict) and lz.get("bus_lane_zone", False))
    sa = nda_status.get("section_avg")
    if isinstance(sa, dict) and bool(sa.get("active", False)):
      self.section_target_kph = float(_finite(sa.get("target_kph", 0.0) or 0.0, 0.0))
      self.section_cannot_meet = bool(sa.get("cannot_meet", False))
      if self.section_avg_kph <= 0 or self._section_fused_avg:
        if sa.get("average_kph"):
          self.section_avg_kph = max(0, int(round(_finite(sa.get("average_kph", 0.0), 0.0))))
          self._section_fused_avg = True
        elif self._section_fused_avg:
          self.section_avg_kph = 0
          self._section_fused_avg = False
      if self.section_limit_kph <= 0 or self._section_fused_limit:
        if sa.get("limit_kph"):
          self.section_limit_kph = max(0, int(round(_finite(sa.get("limit_kph", 0), 0.0))))
          self._section_fused_limit = True
        elif self._section_fused_limit:
          self.section_limit_kph = 0
          self._section_fused_limit = False
      if self.section_dist_m <= 0 or self._section_fused_dist:
        if sa.get("remaining_m"):
          self.section_dist_m = max(0, int(round(_finite(sa.get("remaining_m", 0), 0.0))))
          self._section_fused_dist = True
        elif self._section_fused_dist:
          self.section_dist_m = 0
          self._section_fused_dist = False
    else:
      self._clear_fused_section_backfill()
    rc = nda_status.get("route_curve")
    if isinstance(rc, dict) and bool(rc.get("active", False)):
      self.route_curve_kph = max(0.0, _finite(rc.get("target_speed_kph", 0.0), 0.0))
    else:
      self.route_curve_kph = 0.0
    rp = nda_status.get("route_preview")
    if isinstance(rp, dict) and bool(rp.get("active", False)):
      self.route_remain_dist_m = max(0, int(_finite(rp.get("remain_dist_m", 0), 0)))
      self.route_remain_time_s = max(0, int(_finite(rp.get("remain_time_s", 0), 0)))
      raw_pts = rp.get("coords")
      parsed_pts: list[tuple[float, float]] = []
      if isinstance(raw_pts, list):
        for pt in raw_pts[:48]:
          if isinstance(pt, (list, tuple)) and len(pt) >= 2:
            parsed_pts.append((_finite(pt[0], 0.0), _finite(pt[1], 0.0)))
          elif isinstance(pt, dict) and "latitude" in pt and "longitude" in pt:
            parsed_pts.append((_finite(pt["latitude"], 0.0), _finite(pt["longitude"], 0.0)))
      self.route_coords = parsed_pts
    elif isinstance(rc, dict):
      rem_d = max(0, int(_finite(rc.get("remain_dist_m", 0), 0)))
      rem_t = max(0, int(_finite(rc.get("remain_time_s", 0), 0)))
      if rem_d > 0 or rem_t > 0:
        self.route_remain_dist_m = rem_d
        self.route_remain_time_s = rem_t

    tbt = nda_status.get("tbt")
    if isinstance(tbt, dict) and bool(tbt.get("active", False)):
      tdir = str(tbt.get("dir") or "none")
      if tdir and tdir != "none":
        tbt_src = str(tbt.get("source") or "carrotlink").strip().lower()
        if tbt_src not in ("carrotnavi_v2", "nmirror", "carrotlink", "nda"):
          tbt_src = "carrotlink"
        self.tbt_active = True
        self.tbt_dir = tdir
        self.tbt_dist_m = max(0, int(_finite(tbt.get("dist_m", 0), 0)))
        self.tbt_label = str(tbt.get("label") or "")
        self.tbt_next_dir = str(tbt.get("next_dir") or "none")
        self.tbt_next_dist_m = max(0, int(_finite(tbt.get("next_dist_m", 0), 0)))
        self.tbt_mode = tbt_src
        self.tbt_source = tbt_src

  def apply_cits_stop_status(self, cits: dict[str, Any] | None) -> None:
    if not isinstance(cits, dict):
      self.cits_stop_active = False
      self.cits_stop_state = "idle"
      self.cits_stop_dist_m = 0.0
      return
    self.cits_stop_active = bool(cits.get("active", False))
    self.cits_stop_state = str(cits.get("state") or "idle")
    self.cits_stop_dist_m = max(0.0, _finite(cits.get("dist_m", 0.0), 0.0))

  def apply_ev4_atc_status(self, atc: dict[str, Any] | None) -> None:
    if not isinstance(atc, dict):
      self.atc_active = False
      self.atc_mode = 0
      self.atc_phase = "off"
      self.atc_action = "none"
      self.atc_hud_badge = ""
      self.atc_blinker_req = "none"
      self.atc_blocked_reason = ""
      self.atc_target_speed_kph = 0.0
      self.atc_overtake_stage = "none"
      self.atc_overtake_boost_kph = 0.0
      self.atc_manual_blocked_reason = ""
      self.atc_queued_dir = "none"
      self.atc_manual_return_alert = False
      self.atc_gap_seek_mode = "none"
      self.atc_odd_degraded_reason = ""
      self.atc_return_retry_count = 0
      self.atc_return_retry_max = 2
      self.atc_profile = 1
      self.atc_overtake_accel_cap = 0.0
      self.atc_gap_seek_offset_kph = 0.0
      self.atc_pass_through_active = False
      self.atc_shyness_offset_m = 0.0
      self.atc_target_lane = 0
      self.atc_lane_cur = 0
      self.atc_lane_tot = 0
      self.atc_lane_left = 0
      self.atc_lane_right = 0
      self.atc_lane_conf = 0.0
      self.atc_lane_source = "none"
      self.atc_lane_label = ""
      return
    self.atc_active = bool(atc.get("active", False))
    self.atc_mode = max(0, int(_finite(atc.get("mode", 0), 0)))
    self.atc_phase = str(atc.get("phase") or "off")
    self.atc_action = str(atc.get("action") or "none")
    self.atc_hud_badge = str(atc.get("hud_badge") or "")
    self.atc_blinker_req = str(atc.get("blinker_req") or "none")
    self.atc_blocked_reason = str(atc.get("blocked_reason") or "")
    self.atc_target_speed_kph = max(0.0, _finite(atc.get("target_speed_kph", 0.0), 0.0))
    self.atc_overtake_stage = str(atc.get("overtake_stage") or "none")
    self.atc_overtake_boost_kph = max(0.0, _finite(atc.get("overtake_boost_kph", 0.0), 0.0))
    self.atc_manual_blocked_reason = str(atc.get("manual_blocked_reason") or "")
    self.atc_queued_dir = str(atc.get("queued_dir") or "none")
    self.atc_manual_return_alert = bool(atc.get("manual_return_alert", False)) or self.atc_phase == "manual_return"
    self.atc_gap_seek_mode = str(atc.get("gap_seek_mode") or "none")
    self.atc_odd_degraded_reason = str(atc.get("odd_degraded_reason") or "")
    self.atc_return_retry_count = max(0, int(_finite(atc.get("return_retry_count", 0), 0)))
    self.atc_return_retry_max = max(0, int(_finite(atc.get("return_retry_max", 2), 2)))
    self.atc_profile = max(0, min(2, int(_finite(atc.get("profile", 1), 1))))
    self.atc_overtake_accel_cap = max(0.0, _finite(atc.get("overtake_accel_cap", 0.0), 0.0))
    self.atc_gap_seek_offset_kph = _finite(atc.get("gap_seek_offset_kph", 0.0), 0.0)
    self.atc_pass_through_active = bool(atc.get("pass_through_active", False))
    self.atc_shyness_offset_m = max(-0.35, min(0.35, _finite(atc.get("shyness_offset_m", 0.0), 0.0)))
    self.atc_target_lane = max(0, int(_finite(atc.get("target_lane", 0), 0)))
    self.atc_lane_cur = max(0, int(_finite(atc.get("current_lane", 0), 0)))
    self.atc_lane_tot = max(0, int(_finite(atc.get("lane_count", 0), 0)))
    self.atc_lane_left = max(0, int(_finite(atc.get("lane_est_left", 0), 0)))
    self.atc_lane_right = max(0, int(_finite(atc.get("lane_est_right", 0), 0)))
    self.atc_lane_conf = max(0.0, min(1.0, _finite(atc.get("lane_est_conf", 0.0), 0.0)))
    self.atc_lane_source = str(atc.get("lane_est_source") or "none")
    self.atc_lane_label = str(atc.get("lane_est_label") or "")
    if not self.atc_hud_badge:
      if self.atc_manual_return_alert:
        self.atc_hud_badge = "우측 직접 복귀"
        self.atc_phase = "manual_return"
      elif self.atc_overtake_stage == "returning_backoff":
        self.atc_hud_badge = f"우측 복귀 재시도 ({self.atc_return_retry_count}/{self.atc_return_retry_max})"
        self.atc_phase = "waiting"
      elif self.atc_gap_seek_mode in ("yield", "advance"):
        self.atc_hud_badge = "갭 정렬 감속" if self.atc_gap_seek_mode == "yield" else "갭 정렬 가속"
        self.atc_phase = "waiting"
      elif self.atc_queued_dir in ("left", "right"):
        arrow = "←" if self.atc_queued_dir == "left" else "→"
        self.atc_hud_badge = f"연속 2차선 변경 {arrow} 예약"
        self.atc_phase = "ready"
      elif self.atc_manual_blocked_reason:
        self.atc_hud_badge = f"차선변경 대기 · {self.atc_manual_blocked_reason}"
        self.atc_phase = "waiting"
      elif self.atc_overtake_stage == "passing":
        self.atc_hud_badge = (
          f"추월 가속 +{int(round(self.atc_overtake_boost_kph))}"
          if self.atc_overtake_boost_kph >= 1.0 else "추월 통과중"
        )
        self.atc_phase = "passing"
      elif self.atc_odd_degraded_reason and not self.atc_active:
        self.atc_hud_badge = self.atc_odd_degraded_reason
        self.atc_phase = "waiting"

  def notify_param_change(self, group: str, key: str, old_val: float, new_val: float) -> None:
    if abs(float(old_val) - float(new_val)) < 1e-6:
      return
    self.recent_change_text = f"최근 웹 변경: {key} {old_val:.2g} -> {new_val:.2g} (즉시 반영)"
    self.recent_change_until_mono = time.monotonic() + 6.0

  def update_from_messages(
    self,
    *,
    onroad: bool,
    car_name: str = "",
    is_e2e: bool = True,
    device_ip: str | None = None,
    scc_bus: int | None = None,
    car_state: Any = None,
    controls_state: Any = None,
    selfdrive_state: Any = None,
    long_plan: Any = None,
    radar_state: Any = None,
    car_control: Any = None,
    car_output: Any = None,
    vehicle_params: Any = None,
    device_state: Any = None,
    peripheral_state: Any = None,
    navi_data: Any = None,
    driving_model: Any = None,
    model_v2: Any = None,
    extrinsics_calib: Any = None,
    gps_ext: Any = None,
    gps_int: Any = None,
    now_mono: float | None = None,
  ) -> None:
    now = now_mono if now_mono is not None else time.monotonic()
    dt = (now - self._prev_ts_mono) if self._prev_ts_mono > 0.0 else 0.1
    if dt <= 0.0 or dt > 1.0:
      dt = 0.1
    self._prev_ts_mono = now

    self.onroad = bool(onroad)
    if car_name:
      self.car_name = car_name
    self.is_e2e = bool(is_e2e)
    if device_ip is not None:
      self.device_ip = device_ip
    if scc_bus is not None:
      self.scc_bus = int(scc_bus)

    if car_control is not None:
      self.enabled = bool(getattr(car_control, "enabled", False))
      self.lat_active = bool(getattr(car_control, "latActive", False))
      self.long_active = bool(getattr(car_control, "longActive", False))
    elif selfdrive_state is not None:
      self.enabled = bool(getattr(selfdrive_state, "enabled", False))
      self.lat_active = self.enabled
      self.long_active = self.enabled

    if selfdrive_state is not None:
      self.alert_text1 = _decode_str(getattr(selfdrive_state, "alertText1", ""))
      self.alert_text2 = _decode_str(getattr(selfdrive_state, "alertText2", ""))
      raw_st = str(getattr(selfdrive_state, "alertStatus", "") or "").lower()
      self.alert_status = 2 if "critical" in raw_st else (1 if ("prompt" in raw_st or "user" in raw_st) else 0)
      raw_sz = str(getattr(selfdrive_state, "alertSize", "") or "").lower()
      if "full" in raw_sz:
        self.alert_size = 3
      elif "mid" in raw_sz:
        self.alert_size = 2
      elif "small" in raw_sz:
        self.alert_size = 1
      else:
        self.alert_size = 0
    else:
      self.alert_text1 = ""
      self.alert_text2 = ""
      self.alert_status = 0
      self.alert_size = 0

    if car_state is not None:
      v_ego = max(0.0, _finite(getattr(car_state, "vEgo", 0.0), 0.0))
      v_clu = _finite(getattr(car_state, "vEgoCluster", 0.0), 0.0)
      self.v_kph = (v_clu if v_clu > 0.1 else v_ego) * 3.6
      if dt > 0.0 and self.v_kph > 0.5:
        self.road_phase_m = (self.road_phase_m + (self.v_kph / 3.6) * dt) % 10000.0
      a_ego = _finite(getattr(car_state, "aEgo", 0.0), 0.0)
      if self._prev_a_ego is not None:
        self.jerk_ms3 = (a_ego - self._prev_a_ego) / dt
      self._prev_a_ego = a_ego
      self.a_ego = a_ego

      raw_gear = str(getattr(car_state, "gearShifter", "") or "").strip().lower()
      self.gear = _GEAR_MAP.get(raw_gear, "-")

      self.act_angle_deg = _finite(getattr(car_state, "steeringAngleDeg", 0.0), 0.0)
      self.steer_rate_deg_s = _finite(getattr(car_state, "steeringRateDeg", 0.0), 0.0)
      self.driver_torque = _finite(getattr(car_state, "steeringTorque", 0.0), 0.0)
      self.steer_pressed = bool(getattr(car_state, "steeringPressed", False))
      self.brake_pressed = bool(getattr(car_state, "brakePressed", False))
      self.gas_pressed = bool(getattr(car_state, "gasPressed", False))
      self.standstill = bool(getattr(car_state, "standstill", False))
      self.steer_fault = bool(
        getattr(car_state, "steerFaultTemporary", False) or getattr(car_state, "steerFaultPermanent", False)
      )
      self.left_blinker = bool(getattr(car_state, "leftBlinker", False))
      self.right_blinker = bool(getattr(car_state, "rightBlinker", False))
      if bool(getattr(car_state, "leftBlindspot", False)):
        self._bsd_left_until = now + 0.35
      if bool(getattr(car_state, "rightBlindspot", False)):
        self._bsd_right_until = now + 0.35
      self.left_blindspot = now < self._bsd_left_until
      self.right_blindspot = now < self._bsd_right_until

      cs = getattr(car_state, "cruiseState", None)
      if cs is not None:
        bars = int(_finite(getattr(cs, "leadDistanceBars", 0), 0))
        if bars > 0:
          self.gap_bars = bars

      ex = getattr(car_state, "exState", None)
      if ex is not None:
        c_max = _finite(getattr(ex, "cruiseMaxSpeed", 0.0), 0.0)
        a_max = _finite(getattr(ex, "applyMaxSpeed", 0.0), 0.0)
        v_cr = _finite(getattr(ex, "vCruiseKph", 0.0), 0.0)
        if 0.0 < c_max < 250.0:
          self.set_kph = c_max
        elif 0.0 < v_cr < 250.0:
          self.set_kph = v_cr
        elif cs is not None:
          sp = _finite(getattr(cs, "speed", 0.0), 0.0) * 3.6
          self.set_kph = sp if 0.0 < sp < 250.0 else 0.0
        self.curve_kph = a_max if (0.0 < a_max < 250.0 and self.set_kph > 0.0 and a_max < self.set_kph - 1.5) else 0.0
        self.auto_hold = int(_finite(getattr(ex, "autoHold", 0), 0)) > 0 or bool(
          getattr(car_state, "brakeHoldActive", False)
        )
        nav_lim = int(_finite(getattr(ex, "navSpeedLimit", 0), 0))
        self.car_nav_limit_kph = max(0, nav_lim) if 0 < nav_lim < 255 else 0

        tpms = getattr(ex, "tpms", None)
        if tpms is not None:
          self.tpms_enabled = bool(getattr(tpms, "enabled", False))
          self.tpms_fl = _finite(getattr(tpms, "fl", 0.0), 0.0)
          self.tpms_fr = _finite(getattr(tpms, "fr", 0.0), 0.0)
          self.tpms_rl = _finite(getattr(tpms, "rl", 0.0), 0.0)
          self.tpms_rr = _finite(getattr(tpms, "rr", 0.0), 0.0)

      if 0.1 < v_ego <= 3.5 and self.long_active:
        self._pre_stop_max_jerk = max(self._pre_stop_max_jerk, abs(self.jerk_ms3))
      elif v_ego > 3.5:
        self._pre_stop_max_jerk = 0.0

    if navi_data is not None:
      active_n = int(_finite(getattr(navi_data, "active", 0), 0))
      self.navi_active = max(0, active_n)
      self.is_nda2 = bool(getattr(navi_data, "isNda2", False))
      if active_n > 0:
        cam_lim = int(_finite(getattr(navi_data, "camLimitSpeed", 0), 0))
        cam_dist = int(_finite(getattr(navi_data, "camLimitSpeedLeftDist", 0), 0))
        self.cam_type = int(_finite(getattr(navi_data, "camType", 0), 0))
        self.cam_rear_passed = bool(getattr(navi_data, "camRearPassed", False))
        self.cam_limit_kph = max(0, cam_lim)
        self.cam_dist_m = max(0, cam_dist)
        self.section_limit_kph = max(0, int(_finite(getattr(navi_data, "sectionLimitSpeed", 0), 0)))
        self.section_dist_m = max(0, int(_finite(getattr(navi_data, "sectionLeftDist", 0), 0)))
        self.section_avg_kph = max(0, int(_finite(getattr(navi_data, "sectionAvgSpeed", 0), 0)))
        self._section_fused_limit = False
        self._section_fused_dist = False
        self._section_fused_avg = False
        self.section_left_s = max(0, int(_finite(getattr(navi_data, "sectionLeftTime", 0), 0)))
        self.road_limit_kph = max(0, int(_finite(getattr(navi_data, "roadLimitSpeed", 0), 0)))
        self.road_name = _decode_str(getattr(navi_data, "currentRoadName", ""))
      else:
        self.cam_type = 0
        self.cam_rear_passed = False
        self.cam_limit_kph = 0
        self.cam_dist_m = 0
        self.section_limit_kph = 0
        self.section_dist_m = 0
        self.section_avg_kph = 0
        self.section_target_kph = 0.0
        self.section_cannot_meet = False
        self._section_fused_limit = False
        self._section_fused_dist = False
        self._section_fused_avg = False
        self.section_left_s = 0
        self.road_limit_kph = max(0, int(_finite(getattr(navi_data, "roadLimitSpeed", 0), 0)))
        self.road_name = ""
      ts = getattr(navi_data, "ts", None)
      if ts is not None:
        self.ts_distance = max(0, int(_finite(getattr(ts, "distance", 0), 0)))
        self.ts_red = bool(getattr(ts, "isRedLightOn", False))
        self.ts_left = bool(getattr(ts, "isLeftLightOn", False))
        self.ts_green = bool(getattr(ts, "isGreenLightOn", False))
        self.ts_red_s = max(0, int(_finite(getattr(ts, "redLightRemainTime", 0), 0)))
        self.ts_left_s = max(0, int(_finite(getattr(ts, "leftLightRemainTime", 0), 0)))
        self.ts_green_s = max(0, int(_finite(getattr(ts, "greenLightRemainTime", 0), 0)))
      else:
        self.ts_distance = 0
        self.ts_red = False
        self.ts_left = False
        self.ts_green = False
    else:
      self.navi_active = 0
      self.is_nda2 = False
      self.cam_type = 0
      self.cam_rear_passed = False
      self.cam_limit_kph = 0
      self.cam_dist_m = 0
      self.section_limit_kph = 0
      self.section_dist_m = 0
      self.section_avg_kph = 0
      self.section_target_kph = 0.0
      self.section_cannot_meet = False
      self._section_fused_limit = False
      self._section_fused_dist = False
      self._section_fused_avg = False
      self.section_left_s = 0
      self.road_limit_kph = 0
      self.road_name = ""
      self.ts_distance = 0
      self.ts_red = False
      self.ts_left = False
      self.ts_green = False

    if controls_state is not None:
      self.curvature = _finite(getattr(controls_state, "curvature", 0.0), 0.0)
      self.desired_curvature = _finite(getattr(controls_state, "desiredCurvature", 0.0), 0.0)
      des_a, act_a, _sat = _extract_lat_angles(controls_state)
      if des_a is not None:
        self.des_angle_deg = des_a
      if act_a is not None:
        self.act_angle_deg = act_a
      self.angle_err_deg = self.des_angle_deg - self.act_angle_deg

    if long_plan is not None:
      self.a_target = _finite(getattr(long_plan, "aTarget", 0.0), 0.0)
      self.fcw = bool(getattr(long_plan, "fcw", False))
      lp_src_raw = getattr(long_plan, "longitudinalPlanSource", "")
      self.long_plan_source = str(lp_src_raw or "").lower()
    elif car_control is not None:
      act = getattr(car_control, "actuators", None)
      if act is not None:
        self.a_target = _finite(getattr(act, "accel", 0.0), 0.0)

    if car_output is not None:
      act_out = getattr(car_output, "actuatorsOutput", None)
      if act_out is not None:
        self.torque_output_can = abs(_finite(getattr(act_out, "torqueOutputCan", 0.0), 0.0))

    if vehicle_params is not None and bool(getattr(vehicle_params, "valid", False)):
      sr = _finite_or_none(getattr(vehicle_params, "steerRatio", None))
      if sr is not None and sr > 0.0:
        self.live_steer_ratio = sr
      self.angle_offset_avg_deg = _finite(getattr(vehicle_params, "angleOffsetAverageDeg", 0.0), 0.0)

    if device_state is not None:
      self.max_temp_c = _finite(getattr(device_state, "maxTempC", 0.0), 0.0)
      mp = _finite(getattr(device_state, "memoryUsagePercent", -1.0), -1.0)
      if 0.0 <= mp <= 100.0:
        self.mem_pct = mp
      gp = _finite(getattr(device_state, "gpuUsagePercent", -1.0), -1.0)
      if 0.0 <= gp <= 100.0:
        self.gpu_pct = gp
      cpu_raw = getattr(device_state, "cpuUsagePercent", None)
      if isinstance(cpu_raw, (int, float)):
        cv = _finite(cpu_raw, -1.0)
        if 0.0 <= cv <= 100.0:
          self.cpu_pct = cv
      elif cpu_raw is not None:
        try:
          vals = [_finite(v, -1.0) for v in cpu_raw]
          vals = [v for v in vals if 0.0 <= v <= 100.0]
          if vals:
            self.cpu_pct = sum(vals) / len(vals)
        except TypeError:
          pass
      sb = _finite_or_none(getattr(device_state, "screenBrightnessPercent", None))
      if sb is not None and 0.0 <= sb <= 100.0:
        self.screen_brightness_pct = int(round(sb))
        if self.screen_brightness_pct <= 35:
          self._auto_dark_latched = True
        elif self.screen_brightness_pct >= 52:
          self._auto_dark_latched = False

    if peripheral_state is not None:
      v_mv = _finite(getattr(peripheral_state, "voltage", 0.0), 0.0)
      if 4000.0 < v_mv < 18000.0:
        self.aux_12v = v_mv / 1000.0

    if driving_model is not None:
      path = getattr(driving_model, "path", None)
      if path is not None:
        yc = getattr(path, "yCoefficients", None)
        if yc is not None:
          try:
            raw_yc = [_finite(v, 0.0) for v in list(yc)[:4]]
            while len(raw_yc) < 4:
              raw_yc.append(0.0)
            # Smooth 20 Hz model trajectory into silky 25~30 FPS HUD motion (tau ~ 55ms)
            prev_yc = self.path_y_coeffs if (isinstance(self.path_y_coeffs, list) and len(self.path_y_coeffs) == 4) else None
            if prev_yc is not None and 0.0 < dt < 0.25:
              alpha_c = min(1.0, dt / (0.055 + dt))
              self.path_y_coeffs = [prev_yc[i] + (raw_yc[i] - prev_yc[i]) * alpha_c for i in range(4)]
            else:
              self.path_y_coeffs = raw_yc
          except Exception:
            pass
      lm = getattr(driving_model, "laneLineMeta", None)
      if lm is not None:
        self.lane_left_y = _finite(getattr(lm, "leftY", -1.75), -1.75)
        self.lane_right_y = _finite(getattr(lm, "rightY", 1.75), 1.75)
        self.lane_left_prob = max(0.0, min(1.0, _finite(getattr(lm, "leftProb", 0.7), 0.7)))
        self.lane_right_prob = max(0.0, min(1.0, _finite(getattr(lm, "rightProb", 0.7), 0.7)))
      dm_meta = getattr(driving_model, "meta", None)
      if dm_meta is not None:
        raw_lcs = str(getattr(dm_meta, "laneChangeState", "off") or "off").strip()
        self.lane_change_state = raw_lcs if raw_lcs in ("off", "preLaneChange", "laneChangeStarting", "laneChangeFinishing") else "off"
        raw_lcd = str(getattr(dm_meta, "laneChangeDirection", "none") or "none").strip().lower()
        self.lane_change_dir = -1 if raw_lcd == "left" else (1 if raw_lcd == "right" else 0)
      else:
        self.lane_change_state = "off"
        self.lane_change_dir = 0
      # Shift local fallback lane estimator immediately when laneChangeFinishing completes
      if self._prev_hud_lc_state == "laneChangeFinishing" and self.lane_change_state == "off":
        if self._lane_estimator is not None and self._prev_hud_lc_dir in (-1, 1):
          w_lc = (self.lane_right_y - self.lane_left_y) if (self.lane_left_prob >= 0.35 and self.lane_right_prob >= 0.35) else 3.45
          self._lane_estimator.notify_lane_change_completed("left" if self._prev_hud_lc_dir < 0 else "right", lane_w=w_lc)
      self._prev_hud_lc_state = self.lane_change_state
      if self.lane_change_dir in (-1, 1):
        self._prev_hud_lc_dir = self.lane_change_dir

    if model_v2 is not None:
      try:
        lls = getattr(model_v2, "laneLines", None)
        llp = getattr(model_v2, "laneLineProbs", None)
        if lls is not None and len(lls) >= 4 and llp is not None and len(llp) >= 4:
          self.mv_l2_prob = max(0.0, min(1.0, _finite(llp[0], 0.0)))
          self.mv_l1_prob = max(0.0, min(1.0, _finite(llp[1], 0.0)))
          self.mv_r1_prob = max(0.0, min(1.0, _finite(llp[2], 0.0)))
          self.mv_r2_prob = max(0.0, min(1.0, _finite(llp[3], 0.0)))
          def _ll_y0(idx: int) -> float:
            ys = getattr(lls[idx], "y", None)
            return _finite(ys[0], 0.0) if (ys is not None and len(ys) > 0) else 0.0
          self.mv_l2_y = _ll_y0(0)
          self.mv_l1_y = _ll_y0(1)
          self.mv_r1_y = _ll_y0(2)
          self.mv_r2_y = _ll_y0(3)
          # Capture downsampled 3D lane poly curves for Camera AR projection
          ar_lanes: list[tuple[list[float], list[float], list[float]]] = []
          for idx_ll in range(4):
            xs_ll = list(getattr(lls[idx_ll], "x", ()) or ())[::2]
            ys_ll = list(getattr(lls[idx_ll], "y", ()) or ())[::2]
            zs_ll = list(getattr(lls[idx_ll], "z", ()) or ())[::2]
            ar_lanes.append(([_finite(v, 0.0) for v in xs_ll], [_finite(v, 0.0) for v in ys_ll], [_finite(v, 0.0) for v in zs_ll]))
          self.ar_lanes_xyz = ar_lanes
        pos_m = getattr(model_v2, "position", None)
        if pos_m is not None:
          px_l = list(getattr(pos_m, "x", ()) or ())[::2]
          py_l = list(getattr(pos_m, "y", ()) or ())[::2]
          pz_l = list(getattr(pos_m, "z", ()) or ())[::2]
          if len(px_l) >= 4 and len(py_l) == len(px_l) and len(pz_l) == len(px_l):
            self.ar_pos_xyz = (
              [_finite(v, 0.0) for v in px_l],
              [_finite(v, 0.0) for v in py_l],
              [_finite(v, 0.0) for v in pz_l],
            )
        re = getattr(model_v2, "roadEdges", None)
        re_stds = getattr(model_v2, "roadEdgeStds", None)
        if re is not None and len(re) >= 2 and re_stds is not None and len(re_stds) >= 2:
          ly = getattr(re[0], "y", None)
          ry = getattr(re[1], "y", None)
          if ly is not None and len(ly) > 0 and ry is not None and len(ry) > 0:
            raw_l = abs(_finite(ly[0], 0.0))
            if len(ly) > 10:
              raw_l = 0.65 * raw_l + 0.35 * abs(_finite(ly[10], raw_l))
            raw_r = abs(_finite(ry[0], 0.0))
            if len(ry) > 10:
              raw_r = 0.65 * raw_r + 0.35 * abs(_finite(ry[10], raw_r))
            std_l = max(0.0, _finite(re_stds[0], 9.9))
            std_r = max(0.0, _finite(re_stds[1], 9.9))
            if std_l < 2.40:
              tau_l = 0.45 if std_l > 1.35 else 0.18
              alpha_l = min(1.0, dt / (tau_l + dt)) if 0.0 < dt < 0.5 else 1.0
              self.road_edge_left_m = raw_l if self.road_edge_left_m <= 0.1 else (self.road_edge_left_m + (raw_l - self.road_edge_left_m) * alpha_l)
            if std_r < 2.40:
              tau_r = 0.45 if std_r > 1.35 else 0.18
              alpha_r = min(1.0, dt / (tau_r + dt)) if 0.0 < dt < 0.5 else 1.0
              self.road_edge_right_m = raw_r if self.road_edge_right_m <= 0.1 else (self.road_edge_right_m + (raw_r - self.road_edge_right_m) * alpha_r)
            self.road_edge_left_std = std_l
            self.road_edge_right_std = std_r
          ar_edges: list[tuple[list[float], list[float], list[float]]] = []
          for idx_re in range(2):
            xs_re = list(getattr(re[idx_re], "x", ()) or ())[::2]
            ys_re = list(getattr(re[idx_re], "y", ()) or ())[::2]
            zs_re = list(getattr(re[idx_re], "z", ()) or ())[::2]
            ar_edges.append(([_finite(v, 0.0) for v in xs_re], [_finite(v, 0.0) for v in ys_re], [_finite(v, 0.0) for v in zs_re]))
          self.ar_road_edges_xyz = ar_edges
      except Exception:
        pass

    # Smooth real-time ego lateral offset + steadyLane probability hysteresis (0.32 on / 0.15 off)
    l1_p = self.lane_left_prob if self.lane_left_prob > 0.0 else self.mv_l1_prob
    r1_p = self.lane_right_prob if self.lane_right_prob > 0.0 else self.mv_r1_prob
    if l1_p >= 0.32:
      self._lane_left_steady_on = True
    elif l1_p < 0.15:
      self._lane_left_steady_on = False
    if r1_p >= 0.32:
      self._lane_right_steady_on = True
    elif r1_p < 0.15:
      self._lane_right_steady_on = False
    if self.mv_l1_prob >= 0.45 and self.mv_r1_prob >= 0.45 and 2.5 <= abs(self.mv_r1_y - self.mv_l1_y) <= 4.6:
      raw_center_m = max(-1.6, min(1.6, 0.5 * (self.mv_l1_y + self.mv_r1_y)))
    elif l1_p >= 0.45 and r1_p >= 0.45 and 2.5 <= abs(self.lane_right_y - self.lane_left_y) <= 4.6:
      raw_center_m = max(-1.6, min(1.6, 0.5 * (self.lane_left_y + self.lane_right_y)))
    else:
      raw_center_m = 0.0
    alpha_lc = min(1.0, dt / (0.22 + dt)) if 0.0 < dt < 0.5 else 0.25
    self._smooth_lane_center_m += (raw_center_m - self._smooth_lane_center_m) * alpha_lc

    if extrinsics_calib is not None:
      try:
        rpy = list(getattr(extrinsics_calib, "rpyCalib", ()) or ())
        if len(rpy) == 3:
          r0, r1, r2 = _finite(rpy[0], 0.0), _finite(rpy[1], -0.039), _finite(rpy[2], 0.009)
          if abs(r0) < 0.5 and abs(r1) < 0.5 and abs(r2) < 0.5:
            self.ar_rpy_calib = (r0, r1, r2)
        hs = list(getattr(extrinsics_calib, "height", ()) or ())
        if hs:
          hv = _finite(hs[0], 1.22)
          if 0.6 <= hv <= 2.8:
            self.ar_cam_height_m = hv
      except Exception:
        pass

    # Stage 1 GNSS fallback: comma 4 u-blox gpsLocationExternal (10 Hz) -> gpsLocation (1 Hz)
    g_src_obj = None
    g_src_tag = "ublox_ext"
    if gps_ext is not None:
      g_src_obj = gps_ext
      g_src_tag = "ublox_ext"
    elif gps_int is not None:
      g_src_obj = gps_int
      g_src_tag = "ublox"
    if g_src_obj is not None:
      try:
        g_lat = _finite(getattr(g_src_obj, "latitude", 0.0), 0.0)
        g_lon = _finite(getattr(g_src_obj, "longitude", 0.0), 0.0)
        g_acc = _finite(getattr(g_src_obj, "horizontalAccuracy", 99.0), 99.0)
        g_flags = int(_finite(getattr(g_src_obj, "flags", 0), 0))
        g_fix = bool(getattr(g_src_obj, "hasFix", False) or (g_flags % 2 == 1))
        if g_fix and abs(g_lat) > 1.0 and -85.0 <= g_lat <= 85.0 and -180.0 <= g_lon <= 180.0:
          self.ext_gps_valid = True
          self.ext_gps_lat = g_lat
          self.ext_gps_lon = g_lon
          g_brg = _finite_or_none(getattr(g_src_obj, "bearingDeg", None))
          self.ext_gps_heading_deg = (g_brg % 360.0) if g_brg is not None else None
          self.ext_gps_accuracy_m = max(1.0, g_acc) if g_acc > 0.0 else 12.0
          self.ext_gps_source = g_src_tag
          self._ext_gps_mono = now
        elif (now - self._ext_gps_mono) > 2.5:
          self.ext_gps_valid = False
      except Exception:
        pass
    elif self._ext_gps_mono > 0.0 and (now - self._ext_gps_mono) > 2.5:
      self.ext_gps_valid = False

    if radar_state is not None:
      l1 = getattr(radar_state, "leadOne", None)
      if l1 is not None and bool(getattr(l1, "present", False)):
        self.lead_present = True
        self.lead_radar = bool(getattr(l1, "radar", False))
        self.lead_d_rel = max(0.0, _finite(getattr(l1, "dRel", 0.0), 0.0))
        self.lead_y_rel = _finite(getattr(l1, "yRel", 0.0), 0.0)
        self.lead_v_kph = max(0.0, _finite(getattr(l1, "vLead", 0.0), 0.0) * 3.6)
        self._lead_hold_until = now + 0.40
        self._lead_last_d_rel = self.lead_d_rel
        self._lead_last_y_rel = self.lead_y_rel
        self._lead_last_v_rel = _finite(getattr(l1, "vRel", 0.0), 0.0)
        self._lead_last_v_kph = self.lead_v_kph
        self._lead_last_radar = self.lead_radar
        v_ms = self.v_kph / 3.6
        self.time_gap_s = (self.lead_d_rel / v_ms) if v_ms > 5.0 else None
      elif now < self._lead_hold_until and self._lead_last_d_rel > 0.5:
        # steadyLead: smooth 0.40s extrapolated hold during brief radar dropout
        dt_hold = max(0.0, 0.40 - (self._lead_hold_until - now))
        self.lead_present = True
        self.lead_radar = self._lead_last_radar
        self.lead_d_rel = max(1.0, self._lead_last_d_rel + self._lead_last_v_rel * dt_hold)
        self.lead_y_rel = self._lead_last_y_rel
        self.lead_v_kph = self._lead_last_v_kph
        v_ms = self.v_kph / 3.6
        self.time_gap_s = (self.lead_d_rel / v_ms) if v_ms > 5.0 else None
      else:
        self.lead_present = False
        self.lead_radar = False
        self.lead_d_rel = 0.0
        self.lead_y_rel = 0.0
        self.lead_v_kph = 0.0
        self.time_gap_s = None

      l2 = getattr(radar_state, "leadTwo", None)
      if l2 is not None and bool(getattr(l2, "present", False)):
        self.lead_two_present = True
        self.lead_two_radar = bool(getattr(l2, "radar", False))
        self.lead_two_d_rel = max(0.0, _finite(getattr(l2, "dRel", 0.0), 0.0))
        self.lead_two_v_kph = max(0.0, _finite(getattr(l2, "vLead", 0.0), 0.0) * 3.6)
      else:
        self.lead_two_present = False
        self.lead_two_radar = False
        self.lead_two_d_rel = 0.0
        self.lead_two_v_kph = 0.0

    if self.standstill and not self._prev_standstill and self.lead_present:
      self.last_stop_dist_m = self.lead_d_rel
      self.pre_stop_jerk = self._pre_stop_max_jerk
    self._prev_standstill = self.standstill

    # 3s driver override peak hold
    if (self.steer_pressed and self.lat_active) or (self.brake_pressed and self.long_active):
      self.hold_until_mono = now + 3.0
      self.hold_kind = "steer" if self.steer_pressed else "brake"
      self.hold_driver_tq = abs(self.driver_torque)
      self.hold_angle_err = self.angle_err_deg
      self.hold_jerk = abs(self.jerk_ms3)

    # Downsample rolling trace to ~10 Hz (0.09s min spacing)
    if (now - self._last_trace_mono) >= 0.09:
      self._last_trace_mono = now
      self.trace_des_angle.append(self.des_angle_deg)
      self.trace_act_angle.append(self.act_angle_deg)
      self.trace_steer_ovr.append(self.steer_pressed)
      self.trace_a_target.append(self.a_target)
      self.trace_a_ego.append(self.a_ego)
      self.trace_steer_rate.append(self.steer_rate_deg_s if (self.lat_active and not self.steer_pressed) else 0.0)
      if self.batt_power_kw is not None:
        self.trace_batt_kw.append(self.batt_power_kw)
      if self.lat_active and not self.steer_pressed and self.v_kph > 36.0 and abs(self.desired_curvature) < 0.0005:
        self.trace_straight_err.append(self.act_angle_deg - self.angle_offset_avg_deg)

  def resolve_lane_layout(self) -> tuple[int, int, int, int, str]:
    """Resolve (ego_lane_1based, total_lanes, lanes_left, lanes_right, source).

    Priority:
    1) EV4 OEM ADRV_0x1ea real-time lane index (1 <= cur <= tot <= 10)
    2) Authoritative HybridLaneEstimator output published by modeld via ev4_atc_status SHM
    3) Local HybridLaneEstimator multi-sensor fallback (vision roadEdges + 0x362 yellow/blue
       + Bus 1 multi-radar / side_vehicles + ADASIS map lane count), supporting 1..8 lanes.
    """
    lane_w = 3.45
    if self.lane_left_prob >= 0.35 and self.lane_right_prob >= 0.35:
      w_c = float(self.lane_right_y - self.lane_left_y)
      if 2.7 <= w_c <= 4.5:
        lane_w = w_c

    # 1) Primary: EV4 OEM ADRV_0x1ea real-time lane index & total road lanes (1 <= cur <= tot <= 10)
    if 1 <= self.lane_current <= self.lane_count <= 10:
      cur = int(self.lane_current)
      tot = int(self.lane_count)
      if self._lane_estimator is not None:
        self._lane_estimator.update(
          navi_current_lane=cur,
          navi_lane_count=tot,
          mapped_lane_count=self.adasis_map_lane_count,
          segment_lane_count=self.adasis_segment_lane_count,
          lane_width_m=lane_w,
        )
      return (cur, tot, cur - 1, tot - cur, "can_1ea")

    # 2) Secondary: Authoritative HybridLaneEstimator from modeld (ev4_atc_status.json SHM)
    if 1 <= self.atc_lane_cur <= self.atc_lane_tot <= 10 and (self.atc_lane_source == "navi" or self.atc_lane_conf >= 0.50):
      cur = int(self.atc_lane_cur)
      tot = int(self.atc_lane_tot)
      src_tag = (
        "can_1ea" if self.atc_lane_source == "navi" else (
          "edge_map" if self.atc_lane_source == "edge_map" else "sensor"
        )
      )
      if self._lane_estimator is not None:
        self._lane_estimator.update(
          navi_current_lane=cur,
          navi_lane_count=tot,
          mapped_lane_count=self.adasis_map_lane_count,
          segment_lane_count=self.adasis_segment_lane_count,
          lane_width_m=lane_w,
        )
      return (cur, tot, max(0, cur - 1), max(0, tot - cur), src_tag)

    # 3) Local HybridLaneEstimator fallback (standalone HUD / simulator / pre-modeld)
    valid_l = (0.5 < self.road_edge_left_m < 24.0) and (self.road_edge_left_std < 2.40)
    valid_r = (0.5 < self.road_edge_right_m < 24.0) and (self.road_edge_right_std < 2.40)
    left_blue = bool(self.lane_left_blue or self.lane_left_style in ("blue_solid", "blue_dashed"))
    right_blue = bool(self.lane_right_blue or self.lane_right_style in ("blue_solid", "blue_dashed"))

    rad_l, rad_r = self.mr_max_left_lat_m, self.mr_max_right_lat_m
    if extract_radar_max_lat is not None and self.side_vehicles:
      sv_l, sv_r = extract_radar_max_lat(side_vehicles=self.side_vehicles)
      rad_l = max(rad_l, sv_l)
      rad_r = max(rad_r, sv_r)

    if self._lane_estimator is not None:
      l2_ok = bool(self.mv_l2_prob >= 0.35 and abs(self.mv_l1_y - self.mv_l2_y) >= 2.2)
      r2_ok = bool(self.mv_r2_prob >= 0.35 and abs(self.mv_r2_y - self.mv_r1_y) >= 2.2)
      left_avail: bool | None = True if l2_ok else ((self.road_edge_left_m >= 2.85) if valid_l else None)
      right_avail: bool | None = True if r2_ok else ((self.road_edge_right_m >= 2.85) if valid_r else None)
      est = self._lane_estimator.update(
        navi_current_lane=0,
        navi_lane_count=0,
        mapped_lane_count=self.adasis_map_lane_count,
        segment_lane_count=self.adasis_segment_lane_count,
        lane_width_m=lane_w,
        left_road_edge_m=self.road_edge_left_m if valid_l else 0.0,
        right_road_edge_m=self.road_edge_right_m if valid_r else 0.0,
        left_edge_std=self.road_edge_left_std,
        right_edge_std=self.road_edge_right_std,
        left_lane_available=left_avail,
        right_lane_available=right_avail,
        left_line_yellow=bool(self.lane_left_yellow or self.lane_left_style in ("solid_yellow", "dashed_yellow")),
        left_line_blue=left_blue,
        right_line_blue=right_blue,
        right_line_solid=bool(self.lane_right_solid or self.lane_right_style in ("solid_white", "solid_yellow", "blue_solid")),
        left_radar_max_lat_m=rad_l,
        right_radar_max_lat_m=rad_r,
        tunnel_active=bool(self.adasis_tunnel_active),
      )
      if est.valid:
        return (est.current_lane, est.total_lanes, est.lanes_left, est.lanes_right, est.source)
      if est.total_lanes >= 2:
        return (0, est.total_lanes, 1, 1, "map_only")

    return (0, 0, 1, 1, "default")

  def lat_match_pct(self) -> int:
    if not self.trace_des_angle:
      return 100
    sq = sum((d - a) ** 2 for d, a in zip(self.trace_des_angle, self.trace_act_angle))
    rms = math.sqrt(sq / len(self.trace_des_angle))
    return max(0, min(100, int(round(100.0 - rms * 8.0))))

  def long_match_pct(self) -> int:
    if not self.trace_a_target:
      return 100
    sq = sum((t - a) ** 2 for t, a in zip(self.trace_a_target, self.trace_a_ego))
    rms = math.sqrt(sq / len(self.trace_a_target))
    return max(0, min(100, int(round(100.0 - rms * 22.0))))

  def osc_per_min(self) -> float:
    rates = list(self.trace_steer_rate)
    if len(rates) < 10:
      return 0.0
    osc = 0
    last_s = 0
    for r in rates:
      if abs(r) > 3.0:
        s = 1 if r > 0.0 else -1
        if last_s != 0 and s != last_s:
          osc += 1
        last_s = s
    dur_s = len(rates) * 0.1
    return round(osc / (dur_s / 60.0), 1) if dur_s >= 1.0 else 0.0

  def straight_bias_deg(self) -> float:
    if len(self.trace_straight_err) < 5:
      return 0.0
    return round(sum(self.trace_straight_err) / len(self.trace_straight_err), 2)


_REAR_CAMERA_TYPES = frozenset({75, 76, 86, 87, 88, 89})


def _camera_type_title(cam_type: int, is_section: bool, rear_passed: bool) -> str:
  if is_section:
    return "구간단속"
  if cam_type == 4:
    return "구간단속 시작"
  if cam_type == 22:
    return "과속방지턱"
  if cam_type in _REAR_CAMERA_TYPES:
    return "후방단속 통과중" if rear_passed else "전방 후방단속"
  if cam_type in (2, 3):
    return "신호 · 과속단속"
  if cam_type in (7, 8):
    return "이동식 단속"
  return "전방 단속카메라"


def _fmt_cam_dist(dist_m: int) -> str:
  if dist_m <= 0:
    return "감시 구간"
  return f"{dist_m}m" if dist_m < 1000 else f"{dist_m / 1000.0:.1f}km"


def _fmt_sec_time(sec: int) -> str:
  if sec <= 0:
    return ""
  if sec >= 60:
    return f"{sec // 60}분 {sec % 60:02d}초"
  return f"{sec}초"


def _hex_rgb(color: str) -> tuple[int, int, int]:
  c = color.lstrip("#")
  return (int(c[0:2], 16), int(c[2:4], 16), int(c[4:6], 16))


def _lerp_rgb(c1: tuple[int, int, int], c2: tuple[int, int, int], t: float) -> tuple[int, int, int]:
  t = max(0.0, min(1.0, t))
  return (
    int(c1[0] + (c2[0] - c1[0]) * t),
    int(c1[1] + (c2[1] - c1[1]) * t),
    int(c1[2] + (c2[2] - c1[2]) * t),
  )


def _has_kr(text: str) -> bool:
  for ch in text:
    o = ord(ch)
    if 0xAC00 <= o <= 0xD7A3 or 0x3131 <= o <= 0x318E:
      return True
  return False


class _SSAA2Draw:
  """2x supersampled RGBA drawing wrapper with tight-bbox .reduce(2) anti-aliased flush."""

  __slots__ = ("_target", "_buf", "_draw", "_x0", "_y0", "_w", "_h", "_dirty", "_min_x", "_min_y", "_max_x", "_max_y")

  def __init__(self, target_im: Image.Image, buf_2x: Image.Image, x0: int, y0: int, w: int, h: int) -> None:
    self._target = target_im
    self._buf = buf_2x
    self._draw = ImageDraw.Draw(buf_2x, "RGBA")
    self._x0 = int(x0)
    self._y0 = int(y0)
    self._w = int(w)
    self._h = int(h)
    self._dirty = False
    self._min_x = self._w
    self._min_y = self._h
    self._max_x = 0
    self._max_y = 0

  def _scale_xy(self, xy: Any, pad: float = 3.0) -> Any:
    x0, y0 = self._x0, self._y0
    if not xy:
      return xy
    first = xy[0]
    if isinstance(first, (int, float)):
      # Flat sequence [x0, y0, x1, y1, ...]
      out: list[float] = []
      n = len(xy)
      for i in range(0, n - 1, 2):
        lx = float(xy[i]) - x0
        ly = float(xy[i + 1]) - y0
        if lx - pad < self._min_x:
          self._min_x = lx - pad
        if lx + pad > self._max_x:
          self._max_x = lx + pad
        if ly - pad < self._min_y:
          self._min_y = ly - pad
        if ly + pad > self._max_y:
          self._max_y = ly + pad
        out.append(lx * 2.0)
        out.append(ly * 2.0)
      self._dirty = True
      return out
    out_pts: list[tuple[float, float]] = []
    for pt in xy:
      lx = float(pt[0]) - x0
      ly = float(pt[1]) - y0
      if lx - pad < self._min_x:
        self._min_x = lx - pad
      if lx + pad > self._max_x:
        self._max_x = lx + pad
      if ly - pad < self._min_y:
        self._min_y = ly - pad
      if ly + pad > self._max_y:
        self._max_y = ly + pad
      out_pts.append((lx * 2.0, ly * 2.0))
    self._dirty = True
    return out_pts

  def line(self, xy: Any, fill: Any = None, width: int = 1, joint: str | None = None) -> None:
    w = max(1, int(width))
    sxy = self._scale_xy(xy, pad=w * 0.75 + 2.5)
    if joint is not None:
      self._draw.line(sxy, fill=fill, width=w * 2, joint=joint)
    else:
      self._draw.line(sxy, fill=fill, width=w * 2)

  def polygon(self, xy: Any, fill: Any = None, outline: Any = None, width: int = 1) -> None:
    w = max(1, int(width))
    sxy = self._scale_xy(xy, pad=w + 2.5)
    self._draw.polygon(sxy, fill=fill, outline=outline, width=w * 2)

  def ellipse(self, xy: Any, fill: Any = None, outline: Any = None, width: int = 1) -> None:
    w = max(1, int(width))
    sxy = self._scale_xy(xy, pad=w + 2.5)
    self._draw.ellipse(sxy, fill=fill, outline=outline, width=w * 2)

  def rectangle(self, xy: Any, fill: Any = None, outline: Any = None, width: int = 1) -> None:
    w = max(1, int(width))
    sxy = self._scale_xy(xy, pad=w + 2.5)
    self._draw.rectangle(sxy, fill=fill, outline=outline, width=w * 2)

  def rounded_rectangle(self, xy: Any, radius: float = 0, fill: Any = None, outline: Any = None, width: int = 1, corners: Any = None) -> None:
    w = max(1, int(width))
    sxy = self._scale_xy(xy, pad=w + 2.5)
    if corners is not None:
      self._draw.rounded_rectangle(sxy, radius=float(radius) * 2.0, fill=fill, outline=outline, width=w * 2, corners=corners)
    else:
      self._draw.rounded_rectangle(sxy, radius=float(radius) * 2.0, fill=fill, outline=outline, width=w * 2)

  def arc(self, xy: Any, start: float, end: float, fill: Any = None, width: int = 1) -> None:
    w = max(1, int(width))
    sxy = self._scale_xy(xy, pad=w + 2.5)
    self._draw.arc(sxy, start=start, end=end, fill=fill, width=w * 2)

  def pieslice(self, xy: Any, start: float, end: float, fill: Any = None, outline: Any = None, width: int = 1) -> None:
    w = max(1, int(width))
    sxy = self._scale_xy(xy, pad=w + 2.5)
    self._draw.pieslice(sxy, start=start, end=end, fill=fill, outline=outline, width=w * 2)

  def flush(self) -> None:
    if not self._dirty:
      return
    bx0 = max(0, int(math.floor(self._min_x)))
    by0 = max(0, int(math.floor(self._min_y)))
    bx1 = min(self._w, int(math.ceil(self._max_x)))
    by1 = min(self._h, int(math.ceil(self._max_y)))
    self._dirty = False
    self._min_x = self._w
    self._min_y = self._h
    self._max_x = 0
    self._max_y = 0
    if bx1 - bx0 <= 0 or by1 - by0 <= 0:
      return
    box2 = (bx0 * 2, by0 * 2, bx1 * 2, by1 * 2)
    # Crop tight bbox BEFORE reduce(2) so Pillow only premultiplies the tiny dirty rect (10x faster on small banners/bars!)
    aa = self._buf.crop(box2).reduce(2)
    self._target.paste(aa, (self._x0 + bx0, self._y0 + by0), aa)
    self._buf.paste((0, 0, 0, 0), box2)


class _Stage2xDraw:
  """Unified RGB 3D stage canvas supporting both 2x SSAA and fast 1x native mode — draws
  vectors, gradients, and sprites with zero intermediate flushes and a single commit."""

  __slots__ = ("_stage2", "_draw", "_x0", "_x0_2", "_w", "_h", "_min_y", "_max_y", "_scale")

  def __init__(self, stage_rgb_2x: Image.Image | None, x0: int, w: int, h: int, *, min_y: float = 104.0, scale: int = 2) -> None:
    self._scale = 1 if int(scale) <= 1 else 2
    self._stage2 = stage_rgb_2x
    self._draw = ImageDraw.Draw(stage_rgb_2x, "RGBA") if stage_rgb_2x is not None else None
    self._x0 = int(x0)
    self._x0_2 = float(x0) * float(self._scale)
    self._w = int(w)
    self._h = int(h)
    self._min_y = float(min_y)
    self._max_y = float(h)

  def replace_canvas(self, new_rgb_2x: Image.Image, *, min_y: float = 0.0) -> None:
    self._stage2 = new_rgb_2x
    self._draw = ImageDraw.Draw(new_rgb_2x, "RGBA")
    self._min_y = float(min_y)
    self._max_y = float(self._h)

  def _touch_y(self, y0: float, y1: float) -> None:
    if y0 < self._min_y:
      self._min_y = y0
    if y1 > self._max_y:
      self._max_y = y1

  def _scale_xy(self, xy: Any) -> Any:
    x0_s = self._x0_2
    s = self._scale
    if not xy:
      return xy
    first = xy[0]
    if s == 1:
      if type(first) is tuple:
        return [(p[0] - x0_s, p[1]) for p in xy]
      if isinstance(first, (int, float)):
        if len(xy) == 4:
          return (xy[0] - x0_s, xy[1], xy[2] - x0_s, xy[3])
        n = len(xy)
        out = [0.0] * n
        for i in range(0, n - 1, 2):
          out[i] = xy[i] - x0_s
          out[i + 1] = xy[i + 1]
        return out
      return [(p[0] - x0_s, p[1]) for p in xy]
    if type(first) is tuple:
      return [(p[0] * 2.0 - x0_s, p[1] * 2.0) for p in xy]
    if isinstance(first, (int, float)):
      if len(xy) == 4:
        return (xy[0] * 2.0 - x0_s, xy[1] * 2.0, xy[2] * 2.0 - x0_s, xy[3] * 2.0)
      n = len(xy)
      out = [0.0] * n
      for i in range(0, n - 1, 2):
        out[i] = xy[i] * 2.0 - x0_s
        out[i + 1] = xy[i + 1] * 2.0
      return out
    return [(p[0] * 2.0 - x0_s, p[1] * 2.0) for p in xy]

  def line(self, xy: Any, fill: Any = None, width: int = 1, joint: str | None = None) -> None:
    w = width if width > 1 else 1
    sxy = self._scale_xy(xy)
    if joint is not None:
      self._draw.line(sxy, fill=fill, width=w * self._scale, joint=joint)
    else:
      self._draw.line(sxy, fill=fill, width=w * self._scale)

  def polygon(self, xy: Any, fill: Any = None, outline: Any = None, width: int = 1) -> None:
    w = width if width > 1 else 1
    self._draw.polygon(self._scale_xy(xy), fill=fill, outline=outline, width=w * self._scale)

  def ellipse(self, xy: Any, fill: Any = None, outline: Any = None, width: int = 1) -> None:
    w = width if width > 1 else 1
    self._draw.ellipse(self._scale_xy(xy), fill=fill, outline=outline, width=w * self._scale)

  def rectangle(self, xy: Any, fill: Any = None, outline: Any = None, width: int = 1) -> None:
    w = width if width > 1 else 1
    self._draw.rectangle(self._scale_xy(xy), fill=fill, outline=outline, width=w * self._scale)

  def rounded_rectangle(self, xy: Any, radius: float = 0, fill: Any = None, outline: Any = None, width: int = 1, corners: Any = None) -> None:
    w = width if width > 1 else 1
    sxy = self._scale_xy(xy)
    r_s = float(radius) * float(self._scale)
    if corners is not None:
      self._draw.rounded_rectangle(sxy, radius=r_s, fill=fill, outline=outline, width=w * self._scale, corners=corners)
    else:
      self._draw.rounded_rectangle(sxy, radius=r_s, fill=fill, outline=outline, width=w * self._scale)

  def arc(self, xy: Any, start: float, end: float, fill: Any = None, width: int = 1) -> None:
    w = width if width > 1 else 1
    self._draw.arc(self._scale_xy(xy), start=start, end=end, fill=fill, width=w * self._scale)

  def pieslice(self, xy: Any, start: float, end: float, fill: Any = None, outline: Any = None, width: int = 1) -> None:
    w = width if width > 1 else 1
    self._draw.pieslice(self._scale_xy(xy), start=start, end=end, fill=fill, outline=outline, width=w * self._scale)

  def paste_rgba_2x(self, spr_2x: Image.Image, x_1x: float, y_1x: float) -> None:
    s = self._scale
    px = int(round((x_1x - self._x0) * s))
    py = int(round(y_1x * s))
    if y_1x - 1.0 < self._min_y:
      self._min_y = y_1x - 1.0
    self._stage2.paste(spr_2x, (px, py), spr_2x)

  def flush(self) -> None:
    pass

  def commit(self, target_im: Image.Image) -> None:
    if self._stage2 is None:
      return
    by0 = max(0, int(math.floor(self._min_y)))
    by1 = min(self._h, int(math.ceil(self._max_y)))
    if by1 - by0 <= 0:
      return
    if self._scale == 1:
      target_im.paste(self._stage2.crop((0, by0, self._w, by1)), (self._x0, by0))
    else:
      aa = self._stage2.reduce(2, box=(0, by0 * 2, self._w * 2, by1 * 2))
      target_im.paste(aa, (self._x0, by0))


class TurzxHudRenderer:
  """Ultra-lightweight 1920x462 automotive-grade vector + cached-sprite renderer for TURZX 9.2" HUD."""

  def __init__(self) -> None:
    self._font_paths = self._discover_fonts()
    self._fonts: dict[tuple[str, int], ImageFont.FreeTypeFont | ImageFont.ImageFont] = {}
    self._bg_cache: dict[tuple[str, str], Image.Image] = {}
    self._sprite_cache: OrderedDict[tuple[Any, ...], Image.Image] = OrderedDict()
    self._hq_raw_assets: dict[str, Image.Image | None] = {}
    self._steer_rot_cache: dict[tuple[str, int], Image.Image] = {}
    self._p1_left_cache: tuple[Any, Image.Image] | None = None
    self._p1_right_cache: tuple[Any, Image.Image] | None = None
    self._p1_tbt_cache: tuple[Any, tuple[int, int], Image.Image] | None = None
    self._p1_dock_cache: dict[tuple[Any, ...], Image.Image] = {}
    self._p1_pwr_bar_cache: tuple[Any, Image.Image] | None = None
    self._p1_deck_stage_cache: tuple[Any, Image.Image] | None = None
    self._p1_atc_badge_cache: tuple[Any, Image.Image] | None = None
    self.last_p1_zone_keys: tuple[Any, Any] | None = None
    self._p1_frame_buf: dict[str, Image.Image] = {}
    self._p6_frame_cache: tuple[Any, Image.Image] | None = None
    self._preview_buf = BytesIO()
    self._ssaa_stage_buf = Image.new("RGBA", (864 * 2, HUD_H * 2), (0, 0, 0, 0))
    self._ssaa_side_buf = Image.new("RGBA", (528 * 2, HUD_H * 2), (0, 0, 0, 0))
    self._lc_prev_lane: tuple[int, int] = (0, 0)
    self._lc_snap_slide: float = 0.0
    self._lc_prev_total_slide: float = 0.0
    self._lc_slide_mono: float = 0.0
    self._auto_dim_ema: float | None = None
    self._auto_dim_ts: float = 0.0
    self._auto_dim_last_out: int = -1
    self._lead_digit_val: float = 0.0
    self._lead_digit_ts: float = 0.0
    self._ar_vignette_cache: dict[tuple[bool, bool], Image.Image] = {}
    self._ar_proj_cache: tuple[Any, tuple[tuple[float, float, float], ...]] | None = None
    self._ar_tbt_card_cache: tuple[Any, tuple[int, int], Image.Image] | None = None
    self._ar_cits_card_cache: tuple[Any, tuple[int, int], Image.Image] | None = None
    self._ar_cap_base_cache: tuple[Any, Image.Image] | None = None

  def _discover_fonts(self) -> dict[str, str | None]:
    fonts_dir = os.path.join(BASEDIR, "openpilot", "selfdrive", "assets", "fonts")

    def _pick(*cands: str) -> str | None:
      return next((p for p in cands if p and os.path.isfile(p)), None)

    pret_sb = os.path.join(fonts_dir, "Pretendard-SemiBold.ttf")
    pret_m = os.path.join(fonts_dir, "Pretendard-Medium.ttf")
    kr_custom = os.path.join(fonts_dir, "NotoSansKR-Custom.ttf")
    kr_cjk = os.path.join(fonts_dir, "NotoSansCJKkr-Regular.otf")
    inter_eb = os.path.join(fonts_dir, "Inter-ExtraBold.ttf")
    inter_b = os.path.join(fonts_dir, "Inter-Bold.ttf")
    inter_sb = os.path.join(fonts_dir, "Inter-SemiBold.ttf")
    inter_m = os.path.join(fonts_dir, "Inter-Medium.ttf")
    inter_r = os.path.join(fonts_dir, "Inter-Regular.ttf")
    jb_mono = os.path.join(fonts_dir, "JetBrainsMono-Medium.ttf")
    dejavu_b = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
    dejavu_r = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"

    kr_main = _pick(pret_m, r"C:\Windows\Fonts\malgun.ttf", kr_custom, kr_cjk, inter_r, dejavu_r)
    kr_bold = _pick(pret_sb, r"C:\Windows\Fonts\malgunbd.ttf", pret_m, kr_custom, kr_cjk, inter_b, dejavu_b)
    return {
      "eb": _pick(inter_eb, inter_b, pret_sb, dejavu_b, kr_bold),
      "b": _pick(inter_b, inter_sb, pret_sb, dejavu_b, kr_bold),
      "sb": _pick(inter_sb, pret_sb, inter_m, inter_b, kr_main),
      "m": _pick(inter_m, pret_m, inter_r, dejavu_r, kr_main),
      "mono": _pick(jb_mono, inter_sb, dejavu_r, kr_main),
      "kr": kr_main,
      "kr_b": kr_bold,
    }

  def _font(self, size: int, bold: bool = False, kind: str = "kr"):
    if kind == "kr":
      slot = "kr_b" if bold else "kr"
    elif kind == "num":
      slot = "eb" if (bold and size >= 34) else ("b" if bold else "sb")
    elif kind == "mono":
      slot = "mono"
    else:
      slot = kind if kind in self._font_paths else ("b" if bold else "m")
    key = (slot, int(size))
    cached = self._fonts.get(key)
    if cached is not None:
      return cached
    path = self._font_paths.get(slot) or self._font_paths.get("kr")
    if path:
      try:
        fo = ImageFont.truetype(path, int(size))
        self._fonts[key] = fo
        return fo
      except Exception:
        pass
    fo = ImageFont.load_default()
    self._fonts[key] = fo
    return fo

  def _smart_font(self, text: str, size: int, bold: bool = False, prefer_mono: bool = False):
    if _has_kr(text):
      kr_b_path = self._font_paths.get("kr_b") or ""
      has_real_bold = ("SemiBold" in kr_b_path) or ("Bold" in kr_b_path) or ("malgunbd" in kr_b_path.lower())
      sw = 0 if has_real_bold else (1 if (bold and size >= 20) else 0)
      return self._font(size, bold=bold, kind="kr"), sw
    if prefer_mono:
      return self._font(size, bold=bold, kind="mono"), 0
    return self._font(size, bold=bold, kind="num"), 0

  def _text(
    self,
    d: ImageDraw.ImageDraw,
    xy: tuple[float, float],
    text: str,
    *,
    fill: str | tuple[int, int, int],
    size: int,
    bold: bool = False,
    anchor: str | None = None,
    prefer_mono: bool = False,
    force_stroke: int | None = None,
  ) -> None:
    fo, sw = self._smart_font(text, size, bold=bold, prefer_mono=prefer_mono)
    if force_stroke is not None:
      sw = force_stroke
    kwargs: dict[str, Any] = {"fill": fill, "font": fo}
    if anchor is not None:
      kwargs["anchor"] = anchor
    if sw > 0:
      kwargs["stroke_width"] = sw
      kwargs["stroke_fill"] = fill
    d.text(xy, text, **kwargs)

  def compute_auto_brightness(self, st: HudTelemetryState, cfg: dict[str, Any]) -> int:
    """Compute smooth auto-dimmed USB panel brightness (2s EMA + 4% deadband) from tunnel/ambient/screen."""
    base_br = max(10, min(100, int(cfg.get("brightness", 80))))
    if not bool(cfg.get("auto_dim", True)):
      return base_br
    dark_f = 0.0
    illum_v = getattr(st, "ev4_illum_raw", None)
    if bool(getattr(st, "adasis_tunnel_active", False)):
      dark_f = 0.85
    elif illum_v is not None and 50 <= int(illum_v) <= 1000:
      # Priority 2: EV4 OEM cabin illumination sensor (0x41C: night 50..100 -> 0.88 dark, day >=420 -> 0.0 bright)
      il = float(illum_v)
      dark_f = max(0.0, min(0.88, (420.0 - il) / 340.0 * 0.88))
    elif bool(getattr(st, "ambient_dark_available", False)):
      dark_f = 0.85 if bool(getattr(st, "ambient_dark_active", False)) else 0.0
    elif getattr(st, "screen_brightness_pct", None) is not None:
      sb = max(0.0, min(100.0, float(st.screen_brightness_pct)))
      dark_f = max(0.0, min(1.0, (80.0 - sb) / 70.0))
    else:
      hour = datetime.now().hour
      dark_f = 0.0 if 7 <= hour < 19 else 0.80
    target = max(18.0, base_br * (1.0 - 0.62 * dark_f))
    now = time.monotonic()
    if self._auto_dim_ema is None or (now - self._auto_dim_ts) > 5.0:
      self._auto_dim_ema = target
    else:
      dt = max(0.01, min(1.0, now - self._auto_dim_ts))
      step = 1.0 - math.exp(-dt / 2.0)
      self._auto_dim_ema += (target - self._auto_dim_ema) * step
    self._auto_dim_ts = now
    out = max(10, min(100, int(round(self._auto_dim_ema))))
    if self._auto_dim_last_out < 0 or abs(out - self._auto_dim_last_out) >= 4:
      self._auto_dim_last_out = out
    return self._auto_dim_last_out

  def _hold_lead_dist(self, raw_d: float) -> float:
    """Throttle lead distance digits every 250ms unless jump >= 1.5m to prevent rapid digit flicker."""
    now = time.monotonic()
    if (now - self._lead_digit_ts) >= 0.25 or abs(raw_d - self._lead_digit_val) >= 1.5 or self._lead_digit_ts <= 0.0:
      self._lead_digit_val = raw_d
      self._lead_digit_ts = now
    return self._lead_digit_val

  @staticmethod
  def resolve_theme(theme_cfg: str, st: HudTelemetryState | None = None) -> str:
    if theme_cfg in ("dark", "light"):
      return theme_cfg
    if st is not None:
      now = time.monotonic()
      # Priority 1: EV4 0x364 TunnelExist with hysteresis (0.35s on / 1.2s off)
      tun_raw = bool(getattr(st, "adasis_tunnel_active", False))
      if tun_raw:
        st._tunnel_off_since = 0.0
        if st._tunnel_since <= 0.0:
          st._tunnel_since = now
        if st._tunnel_latched or (now - st._tunnel_since) >= 0.35 or st.road_phase_m < 0.5:
          st._tunnel_latched = True
      else:
        st._tunnel_since = 0.0
        if st._tunnel_latched:
          if st._tunnel_off_since <= 0.0:
            st._tunnel_off_since = now
          if (now - st._tunnel_off_since) >= 1.20:
            st._tunnel_latched = False
      if st._tunnel_latched:
        return "dark"
      # Priority 2: EV4 OEM continuous cabin illumination sensor (0x41C: <=140 dark, >=260 light, 1.2s debounce)
      illum_v = getattr(st, "ev4_illum_raw", None)
      if illum_v is not None and 50 <= int(illum_v) <= 1000:
        il = int(illum_v)
        if st._illum_dark_latched is None:
          st._illum_dark_latched = (il <= 180)
          st._illum_dark_since = 0.0
        else:
          want_dark = True if il <= 140 else (False if il >= 260 else st._illum_dark_latched)
          if want_dark != st._illum_dark_latched:
            if st._illum_dark_since <= 0.0:
              st._illum_dark_since = now
            elif (now - st._illum_dark_since) >= 1.20:
              st._illum_dark_latched = want_dark
              st._illum_dark_since = 0.0
          else:
            st._illum_dark_since = 0.0
        return "dark" if st._illum_dark_latched else "light"
      # Priority 3: EV4 0x2BA binary ambient dark flag with 1.2s debounce
      if bool(getattr(st, "ambient_dark_available", False)):
        amb_raw = bool(getattr(st, "ambient_dark_active", False))
        if st._amb_dark_latched is None:
          st._amb_dark_latched = amb_raw
        elif amb_raw != st._amb_dark_latched:
          if st._amb_dark_since <= 0.0:
            st._amb_dark_since = now
          elif (now - st._amb_dark_since) >= 1.20:
            st._amb_dark_latched = amb_raw
            st._amb_dark_since = 0.0
        else:
          st._amb_dark_since = 0.0
        return "dark" if st._amb_dark_latched else "light"
      # Priority 3: comma 4 ambient light sensor hysteresis fallback
      if getattr(st, "screen_brightness_pct", None) is not None and bool(getattr(st, "_auto_dark_latched", False)):
        return "dark"
    hour = datetime.now().hour
    return "light" if 7 <= hour < 19 else "dark"

  @staticmethod
  def _palette(theme: str) -> dict[str, str]:
    if theme == "light":
      return {
        "bg": "#F8FAFC",
        "bg_edge": "#F4F7FB",
        "card": "#FFFFFF",
        "card2": "#F1F5F9",
        "card_hi": "#E2E8F0",
        "border": "#D8E1EC",
        "divider": "#E2E8F0",
        "text": "#0B1220",
        "sub": "#475569",
        "muted": "#64748B",
        "accent": "#1D63ED",
        "accent_bright": "#2563EB",
        "accent_soft": "#EBF3FF",
        "green": "#059669",
        "green_bright": "#10B981",
        "green_soft": "#E7F9F1",
        "amber": "#D97706",
        "amber_soft": "#FEF6E4",
        "red": "#DC2626",
        "red_soft": "#FEECEC",
        "road_top": "#DCE3EC",
        "road_bot": "#EEF2F7",
        "lane": "#2B3442",
        "lane_dim": "#64748B",
        "track": "#DDE4EE",
        "dock": "#FFFFFF",
        "dock_border": "#CFD9E6",
      }
    return {
      "bg": "#07090F",
      "bg_edge": "#06080D",
      "card": "#0E141F",
      "card2": "#131B2A",
      "card_hi": "#1B2538",
      "border": "#222E42",
      "divider": "#1A2436",
      "text": "#F8FAFC",
      "sub": "#9AA8BE",
      "muted": "#5E6E87",
      "accent": "#38D9F5",
      "accent_bright": "#67E8F9",
      "accent_soft": "#0C2433",
      "green": "#18DC96",
      "green_bright": "#34EAA8",
      "green_soft": "#0B2922",
      "amber": "#F5A623",
      "amber_soft": "#2E210C",
      "red": "#F44366",
      "red_soft": "#34101A",
      "road_top": "#070A11",
      "road_bot": "#0E131E",
      "lane": "#E2E8F0",
      "lane_dim": "#38455C",
      "track": "#1A2334",
      "dock": "#0C121D",
      "dock_border": "#253349",
    }

  # ------------------------------------------------------------------
  # Cached 2x-supersampled automotive sprites & smooth gradient assets
  # ------------------------------------------------------------------
  def _sprite(self, key: tuple[Any, ...], builder: Any) -> Image.Image:
    im = self._sprite_cache.get(key)
    if im is not None:
      self._sprite_cache.move_to_end(key)
      return im
    im = builder()
    self._sprite_cache[key] = im
    while len(self._sprite_cache) > 256:
      self._sprite_cache.popitem(last=False)
    return im

  def _load_hq_asset(self, filename: str) -> Image.Image | None:
    if filename in self._hq_raw_assets:
      return self._hq_raw_assets[filename]
    p = os.path.join(os.path.dirname(os.path.abspath(__file__)), "hud_assets", filename)
    im: Image.Image | None = None
    if os.path.isfile(p):
      try:
        im = Image.open(p).convert("RGBA")
      except Exception:
        im = None
    self._hq_raw_assets[filename] = im
    return im

  def _make_p1_backdrop(self, theme: str, pal: dict[str, str]) -> Image.Image:
    gw, gh = 240, 58
    im_small = Image.new("RGB", (gw, gh))
    px = []
    if theme == "light":
      edge_top = (252, 253, 255)
      edge_bot = (244, 247, 251)
      sky_top = (238, 243, 249)
      sky_hor = (224, 232, 242)
      road_hor = (228, 234, 243)
      road_bot = (242, 246, 250)
      hor_y = 0.25
      for y in range(gh):
        fy = y / (gh - 1)
        e_col = _lerp_rgb(edge_top, edge_bot, fy)
        if fy < hor_y:
          r_col = _lerp_rgb(sky_top, sky_hor, fy / hor_y)
        else:
          r_col = _lerp_rgb(road_hor, road_bot, (fy - hor_y) / (1.0 - hor_y))
        for x in range(gw):
          fx = x / (gw - 1)
          # Wide silky feather across x in [0.25, 0.75] -> zero hard vertical seam!
          if 0.25 <= fx <= 0.75:
            edge_dist = min(fx - 0.25, 0.75 - fx) / 0.085
            blend = max(0.0, min(1.0, edge_dist))
            blend = blend * blend * (3.0 - 2.0 * blend)
            px.append(_lerp_rgb(e_col, r_col, blend))
          else:
            px.append(e_col)
    else:
      # Luxury Obsidian-Graphite panoramic backdrop (Genesis G90 / Tesla Highland aesthetic)
      edge_top = (8, 10, 16)
      edge_bot = (5, 7, 12)
      stage_top = (7, 10, 16)
      stage_hor = (14, 20, 32)
      stage_bot = (10, 14, 22)
      hor_y = 0.25
      for y in range(gh):
        fy = y / (gh - 1)
        e_col = _lerp_rgb(edge_top, edge_bot, fy)
        if fy < hor_y:
          r_col = _lerp_rgb(stage_top, stage_hor, fy / hor_y)
        else:
          r_col = _lerp_rgb(stage_hor, stage_bot, (fy - hor_y) / (1.0 - hor_y))
        for x in range(gw):
          fx = x / (gw - 1)
          # Silky volumetric twilight aurora centered on vanishing horizon
          dx = (fx - 0.50) / 0.26
          dy = (fy - 0.25) / 0.34
          radial = max(0.0, 1.0 - (dx * dx + dy * dy))
          if 0.24 <= fx <= 0.76:
            edge_dist = min(fx - 0.24, 0.76 - fx) / 0.09
            blend = max(0.0, min(1.0, edge_dist))
            blend = blend * blend * (3.0 - 2.0 * blend)
            base = _lerp_rgb(e_col, r_col, blend)
          else:
            base = e_col
          if radial > 0.0:
            glow_t = (radial ** 2.2) * 0.30
            base = _lerp_rgb(base, (26, 56, 78), glow_t)
          px.append(base)
    im_small.putdata(px)
    bg = im_small.resize((HUD_W, HUD_H), Image.Resampling.BILINEAR)
    # Ultra-fine Genesis G90 top panoramic ambient hairline accent across upper bezel
    dbg = ImageDraw.Draw(bg, "RGBA")
    if theme == "dark":
      for seg in range(40):
        u0, u1 = seg / 40.0, (seg + 1) / 40.0
        um = 0.5 * (u0 + u1)
        al_top = int(round(76 * (math.sin(um * math.pi) ** 1.6)))
        if al_top > 4:
          dbg.line((int(u0 * HUD_W), 1, int(u1 * HUD_W), 1), fill=(110, 215, 245, al_top), width=2)
    else:
      for seg in range(40):
        u0, u1 = seg / 40.0, (seg + 1) / 40.0
        um = 0.5 * (u0 + u1)
        al_top = int(round(56 * (math.sin(um * math.pi) ** 1.6)))
        if al_top > 4:
          dbg.line((int(u0 * HUD_W), 1, int(u1 * HUD_W), 1), fill=(59, 130, 246, al_top), width=2)
    return bg

  def _get_stage_vgrad(
    self,
    key: tuple[Any, ...],
    stage_w: int,
    stage_h: int,
    stage_y0: float,
    horizon_y: float,
    bot_y: float,
    c_bot: tuple[int, int, int],
    c_mid: tuple[int, int, int],
    c_top: tuple[int, int, int],
    a_bot: int,
    mid_t: float = 0.52,
    fade_start: float = 0.70,
    fade_pow: float = 1.45,
    h_feather: int = 0,
  ) -> tuple[Image.Image, Image.Image]:
    """Cached 1px-resolution smooth vertical RGB gradient + horizon-fading (and optional side-feathered) L alpha mask."""
    def _build() -> tuple[Image.Image, Image.Image]:
      col_rgb = Image.new("RGB", (1, stage_h))
      col_a = Image.new("L", (1, stage_h))
      px_rgb = []
      px_a = []
      span = max(1.0, bot_y - horizon_y)
      for ry in range(stage_h):
        y = stage_y0 + ry
        if y < horizon_y - 2.0:
          px_rgb.append(c_top)
          px_a.append(0)
          continue
        t = max(0.0, min(1.0, (bot_y - y) / span))
        if t < mid_t:
          c = _lerp_rgb(c_bot, c_mid, t / max(1e-6, mid_t))
        else:
          c = _lerp_rgb(c_mid, c_top, (t - mid_t) / max(1e-6, 1.0 - mid_t))
        if t <= fade_start:
          fade = 1.0
        else:
          u_f = min(1.0, (t - fade_start) / max(1e-6, 1.0 - fade_start))
          fade = max(0.0, 1.0 - (u_f ** fade_pow))
        # Extra 4px soft mist feather right at horizon_y
        if y < horizon_y + 4.0:
          fade *= max(0.0, (y - (horizon_y - 2.0)) / 6.0)
        px_rgb.append(c)
        px_a.append(max(0, min(255, int(round(a_bot * fade)))))
      col_rgb.putdata(px_rgb)
      col_a.putdata(px_a)
      rgb_full = col_rgb.resize((stage_w, stage_h), Image.Resampling.NEAREST)
      a_full = col_a.resize((stage_w, stage_h), Image.Resampling.NEAREST)
      if h_feather > 0:
        fw = min(h_feather, stage_w // 4)
        row_f = Image.new("L", (stage_w, 1), 255)
        fpx = [255] * stage_w
        for fi in range(fw):
          uf = fi / float(fw)
          va = int(round(255.0 * (uf * uf * (3.0 - 2.0 * uf))))
          fpx[fi] = va
          fpx[stage_w - 1 - fi] = va
        row_f.putdata(fpx)
        a_full = ImageChops.multiply(a_full, row_f.resize((stage_w, stage_h), Image.Resampling.NEAREST))
      return (rgb_full, a_full)
    return self._sprite(("vgrad", key, stage_w, stage_h, h_feather), _build)

  def _get_stage_vgrad_2x(
    self,
    key: tuple[Any, ...],
    stage_w: int,
    stage_h: int,
    stage_y0: float,
    horizon_y: float,
    bot_y: float,
    c_bot: tuple[int, int, int],
    c_mid: tuple[int, int, int],
    c_top: tuple[int, int, int],
    a_bot: int,
    mid_t: float = 0.52,
    fade_start: float = 0.70,
    fade_pow: float = 1.45,
    bake_bg_col: list[tuple[int, int, int]] | None = None,
    scale: int = 2,
  ) -> tuple[Image.Image, Image.Image | None]:
    """Cached smooth vertical RGB gradient + optional L alpha mask for unified RGB stage (1x or 2x)."""
    sc = 1 if int(scale) <= 1 else 2
    baked = bake_bg_col is not None
    def _build() -> tuple[Image.Image, Image.Image | None]:
      w2, h2 = stage_w * sc, stage_h * sc
      inv_sc = 1.0 / float(sc)
      col_rgb = Image.new("RGB", (1, h2))
      col_a = None if baked else Image.new("L", (1, h2))
      px_rgb: list[tuple[int, int, int]] = []
      px_a: list[int] = []
      span = max(1.0, bot_y - horizon_y)
      for ry2 in range(h2):
        y = stage_y0 + ry2 * inv_sc
        if y < horizon_y - 2.0:
          if baked and bake_bg_col is not None:
            px_rgb.append(bake_bg_col[ry2])
          else:
            px_rgb.append(c_top)
            px_a.append(0)
          continue
        t = max(0.0, min(1.0, (bot_y - y) / span))
        if t < mid_t:
          c = _lerp_rgb(c_bot, c_mid, t / max(1e-6, mid_t))
        else:
          c = _lerp_rgb(c_mid, c_top, (t - mid_t) / max(1e-6, 1.0 - mid_t))
        if t <= fade_start:
          fade = 1.0
        else:
          u_f = min(1.0, (t - fade_start) / max(1e-6, 1.0 - fade_start))
          fade = max(0.0, 1.0 - (u_f ** fade_pow))
        if y < horizon_y + 4.0:
          fade *= max(0.0, (y - (horizon_y - 2.0)) / 6.0)
        if baked and bake_bg_col is not None:
          bg_c = bake_bg_col[ry2]
          px_rgb.append(_lerp_rgb(bg_c, c, fade))
        else:
          px_rgb.append(c)
          px_a.append(max(0, min(255, int(round(a_bot * fade)))))
      col_rgb.putdata(px_rgb)
      rgb_full = col_rgb.resize((w2, h2), Image.Resampling.NEAREST)
      if col_a is not None:
        col_a.putdata(px_a)
        a_full: Image.Image | None = col_a.resize((w2, h2), Image.Resampling.NEAREST)
      else:
        a_full = None
      return (rgb_full, a_full)
    return self._sprite(("vgrad_sc", sc, key, stage_w, stage_h, baked), _build)

  def _get_stage_wing_feathers(self, theme: str, base_ro: Image.Image, stage_x0: int, stage_w: int, fw: int = 56) -> tuple[Image.Image, Image.Image]:
    """Cached 56px S-curve RGBA wing-fade overlays blending 3D stage edges seamlessly into left/right wings (0.6ms!)."""
    def _build() -> tuple[Image.Image, Image.Image]:
      a_l = Image.new("L", (fw, 1), 0)
      a_r = Image.new("L", (fw, 1), 0)
      px_l: list[int] = []
      px_r: list[int] = []
      for i in range(fw):
        u = i / float(fw)
        s = u * u * (3.0 - 2.0 * u)
        px_l.append(int(round(255.0 * (1.0 - s))))
        px_r.append(int(round(255.0 * s)))
      a_l.putdata(px_l)
      a_r.putdata(px_r)
      left_f = base_ro.crop((stage_x0, 0, stage_x0 + fw, HUD_H)).convert("RGBA")
      left_f.putalpha(a_l.resize((fw, HUD_H), Image.Resampling.NEAREST))
      right_f = base_ro.crop((stage_x0 + stage_w - fw, 0, stage_x0 + stage_w, HUD_H)).convert("RGBA")
      right_f.putalpha(a_r.resize((fw, HUD_H), Image.Resampling.NEAREST))
      return (left_f, right_f)
    return self._sprite(("stage_wing_feathers", theme, stage_x0, stage_w, fw), _build)

  def _make_panel_backdrop(self, theme: str) -> Image.Image:
    gh = 64
    im_s = Image.new("RGB", (1, gh))
    top_c = (242, 246, 252) if theme == "light" else (11, 17, 29)
    bot_c = (235, 241, 248) if theme == "light" else (7, 11, 19)
    im_s.putdata([_lerp_rgb(top_c, bot_c, y / (gh - 1)) for y in range(gh)])
    return im_s.resize((HUD_W, HUD_H), Image.Resampling.BILINEAR)

  def _make_ev4_topdown_sprite(self, theme: str) -> Image.Image:
    hq = self._load_hq_asset("ev4_topdown_hq.png")
    if hq is not None:
      th = 214
      tw = max(1, int(round(hq.width * th / hq.height)))
      car = hq.resize((tw, th), Image.Resampling.LANCZOS)
      cw, ch = 156, 252
      out = Image.new("RGBA", (cw, ch), (0, 0, 0, 0))
      px = (cw - tw) // 2
      py = (ch - th) // 2
      # Pre-baked soft ambient drop shadow (0ms per-frame!)
      sh = Image.new("RGBA", (cw, ch), (0, 0, 0, 0))
      sh_a = car.getchannel("A").point(lambda v: int(v * (0.68 if theme == "dark" else 0.34)))
      sh_fill = Image.new("RGBA", (tw, th), (0, 0, 0, 255))
      sh_fill.putalpha(sh_a)
      sh.paste(sh_fill, (px, py + 4), sh_fill)
      sh = sh.filter(ImageFilter.GaussianBlur(7))
      out.alpha_composite(sh)
      out.alpha_composite(car, (px, py))
      return out
    # 2x supersampled sculpted Kia EV4 fastback top-down silhouette -> 160x316 final
    S = 2
    W, H = 160 * S, 316 * S
    im = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    cx = W // 2

    # Soft ambient shadow beneath car
    sh = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    sd = ImageDraw.Draw(sh)
    sd.rounded_rectangle(
      (cx - 58 * S, 24 * S, cx + 58 * S, 294 * S),
      radius=44 * S,
      fill=(0, 0, 0, 125 if theme == "dark" else 65),
    )
    sh = sh.filter(ImageFilter.GaussianBlur(10 * S))
    im.alpha_composite(sh)

    # Sculpted outer body polygon (sleek Kia EV4 fastback sedan proportions)
    body_half = [
      (25, 22), (37, 28), (44, 44), (47, 72), (49, 112),
      (48, 158), (50, 206), (48, 248), (42, 276), (32, 290), (18, 294),
    ]
    body_pts = [(cx + dx * S, y * S) for dx, y in body_half] + [(cx - dx * S, y * S) for dx, y in reversed(body_half)]

    # Metallic horizontal shading mask for body
    mask = Image.new("L", (W, H), 0)
    ImageDraw.Draw(mask).polygon(body_pts, fill=255)
    body_grad = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    gd = ImageDraw.Draw(body_grad)
    if theme == "dark":
      c_edge, c_mid, c_hi = (42, 54, 74), (78, 94, 118), (112, 130, 156)
    else:
      c_edge, c_mid, c_hi = (164, 176, 194), (218, 226, 236), (244, 248, 252)
    x0, x1 = cx - 50 * S, cx + 50 * S
    span = max(1, x1 - x0)
    for x in range(x0, x1 + 1):
      u = (x - x0) / span
      if u < 0.35:
        col = _lerp_rgb(c_edge, c_hi, u / 0.35)
      elif u < 0.65:
        col = _lerp_rgb(c_hi, c_mid, (u - 0.35) / 0.30)
      else:
        col = _lerp_rgb(c_mid, c_edge, (u - 0.65) / 0.35)
      gd.line((x, 20 * S, x, 296 * S), fill=(*col, 255))
    im.paste(body_grad, (0, 0), mask)

    d = ImageDraw.Draw(im)

    # Side mirrors (aerodynamic EV4 blades)
    mir_fill = (86, 102, 126, 255) if theme == "dark" else (188, 198, 212, 255)
    mir_out = (176, 194, 216, 220) if theme == "dark" else (96, 110, 130, 220)
    for side in (-1, 1):
      pts = [
        (cx + side * 46 * S, 96 * S),
        (cx + side * 61 * S, 106 * S),
        (cx + side * 59 * S, 118 * S),
        (cx + side * 46 * S, 113 * S),
      ]
      d.polygon(pts, fill=mir_fill, outline=mir_out)

    # Hood V-character creases
    crease_col = (140, 162, 188, 130) if theme == "dark" else (130, 146, 168, 130)
    for side in (-1, 1):
      d.line(
        [(cx + side * 30 * S, 94 * S), (cx + side * 23 * S, 48 * S), (cx + side * 16 * S, 28 * S)],
        fill=crease_col, width=S + 1,
      )

    # Panoramic glasshouse (front windshield + tinted glass roof + sloped fastback rear glass)
    ws_pts = [
      (cx - 34 * S, 94 * S), (cx + 34 * S, 94 * S),
      (cx + 37 * S, 132 * S), (cx - 37 * S, 132 * S),
    ]
    roof_pts = [
      (cx - 35 * S, 132 * S), (cx + 35 * S, 132 * S),
      (cx + 33 * S, 214 * S), (cx - 33 * S, 214 * S),
    ]
    rear_pts = [
      (cx - 33 * S, 214 * S), (cx + 33 * S, 214 * S),
      (cx + 28 * S, 260 * S), (cx - 28 * S, 260 * S),
    ]
    if theme == "dark":
      d.polygon(ws_pts, fill=(14, 24, 42, 248))
      d.polygon(roof_pts, fill=(22, 34, 54, 245))
      d.polygon(rear_pts, fill=(12, 20, 36, 248))
      # Glass reflections
      d.polygon(
        [(cx - 30 * S, 99 * S), (cx - 8 * S, 99 * S), (cx - 18 * S, 128 * S), (cx - 36 * S, 128 * S)],
        fill=(140, 195, 240, 46),
      )
      d.polygon(
        [(cx - 32 * S, 138 * S), (cx + 12 * S, 138 * S), (cx + 2 * S, 206 * S), (cx - 32 * S, 206 * S)],
        fill=(130, 175, 220, 26),
      )
      glass_outline = (130, 158, 194, 180)
    else:
      d.polygon(ws_pts, fill=(36, 48, 68, 245))
      d.polygon(roof_pts, fill=(64, 78, 100, 235))
      d.polygon(rear_pts, fill=(32, 44, 64, 245))
      d.polygon(
        [(cx - 30 * S, 99 * S), (cx - 6 * S, 99 * S), (cx - 16 * S, 128 * S), (cx - 36 * S, 128 * S)],
        fill=(210, 230, 252, 62),
      )
      glass_outline = (110, 126, 150, 180)

    d.line(ws_pts + [ws_pts[0]], fill=glass_outline, width=S)
    d.line(roof_pts + [roof_pts[0]], fill=glass_outline, width=S)
    d.line(rear_pts + [rear_pts[0]], fill=glass_outline, width=S)

    # Crisp Kia EV4 Star Map DRL front accents, twin roof spoiler winglets & vertical outer tail lamps
    drl_col = (190, 242, 255, 225) if theme == "dark" else (59, 130, 246, 215)
    wing_col = (20, 28, 42, 245) if theme == "dark" else (52, 64, 84, 235)
    for side in (-1, 1):
      # Vertical outer EV4 Star Map front DRLs
      d.line(
        [(cx + side * 41 * S, 48 * S), (cx + side * 35 * S, 29 * S), (cx + side * 23 * S, 24 * S)],
        fill=drl_col, width=2 * S,
      )
      # Signature EV4 twin rear roof spoiler winglets
      d.polygon([
        (cx + side * 32 * S, 206 * S), (cx + side * 19 * S, 210 * S),
        (cx + side * 21 * S, 222 * S), (cx + side * 34 * S, 220 * S),
      ], fill=wing_col)
      # Signature EV4 outer vertical crimson Star Map tail lamps
      d.line(
        [(cx + side * 40 * S, 266 * S), (cx + side * 36 * S, 284 * S), (cx + side * 25 * S, 289 * S)],
        fill=(244, 63, 94, 240), width=2 * S + 1,
      )

    # Crisp outer automotive rim line
    rim_col = (210, 226, 246, 215) if theme == "dark" else (92, 108, 132, 220)
    d.line(body_pts + [body_pts[0]], fill=rim_col, width=S + 1)

    return im.resize((124, 244), Image.Resampling.LANCZOS)

  def _make_wheel_sprite(self, state: str, theme: str) -> Image.Image:
    # state: "ok", "low", "off" -> 52x80 RGBA with soft glow halo
    S = 2
    W, H = 52 * S, 80 * S
    im = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    if state == "low":
      glow_c = (244, 63, 94, 255)
      fill_c = (239, 68, 68, 255)
      rim_c = (254, 215, 215, 255)
      blur_r = 10 * S
    elif state == "ok":
      glow_c = (24, 216, 255, 165) if theme == "dark" else (37, 99, 235, 110)
      fill_c = (56, 220, 255, 235) if theme == "dark" else (59, 130, 246, 230)
      rim_c = (205, 248, 255, 240) if theme == "dark" else (191, 219, 254, 245)
      blur_r = 7 * S
    else:
      glow_c = (0, 0, 0, 0)
      fill_c = (78, 92, 116, 220) if theme == "dark" else (160, 174, 192, 220)
      rim_c = (120, 136, 160, 220) if theme == "dark" else (120, 134, 154, 220)
      blur_r = 0

    if glow_c[3] > 0:
      g = Image.new("RGBA", (W, H), (0, 0, 0, 0))
      ImageDraw.Draw(g).rounded_rectangle(
        (16 * S, 16 * S, 36 * S, 64 * S), radius=8 * S, fill=glow_c
      )
      g = g.filter(ImageFilter.GaussianBlur(blur_r))
      im.alpha_composite(g)
      if state == "low":
        im.alpha_composite(g)

    d = ImageDraw.Draw(im)
    d.rounded_rectangle(
      (18 * S, 18 * S, 34 * S, 62 * S), radius=6 * S, fill=fill_c, outline=rim_c, width=S
    )
    return im.resize((42, 64), Image.Resampling.LANCZOS)

  def _make_radar_waves_sprite(self, theme: str) -> Image.Image:
    # 2x supersampled glowing concentric stop-distance arcs -> 240x88 RGBA
    S = 2
    W, H = 240 * S, 88 * S
    im = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    cx = W // 2
    c1 = (24, 216, 255) if theme == "dark" else (29, 99, 237)
    c2 = (16, 224, 146) if theme == "dark" else (5, 150, 105)
    specs = (
      (98, 28, c1, 5, 220),
      (74, 44, c2, 4, 200),
      (50, 58, c1, 3, 170),
    )
    glow = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    gd = ImageDraw.Draw(glow)
    for rx, ry, col, aw, alpha in specs:
      gd.arc((cx - rx * S, (ry - 20) * S, cx + rx * S, (ry + 44) * S), start=205, end=335, fill=(*col, alpha), width=(aw + 4) * S)
    glow = glow.filter(ImageFilter.GaussianBlur(4 * S))
    im.alpha_composite(glow)

    d = ImageDraw.Draw(im)
    for rx, ry, col, aw, _alpha in specs:
      d.arc((cx - rx * S, (ry - 20) * S, cx + rx * S, (ry + 44) * S), start=205, end=335, fill=(*col, 255), width=aw * S)
    return im.resize((240, 88), Image.Resampling.LANCZOS)

  def _make_ev4_rear_sprite(self, theme: str, *, braking: bool = False) -> Image.Image:
    hq = self._load_hq_asset("ev4_rear_hq.png")
    if hq is not None:
      mw, mh = 224, max(1, int(round(224 * hq.height / hq.width)))
      cw, ch = 244, mh + 22
      car = hq.resize((mw, mh), Image.Resampling.LANCZOS)
      out = Image.new("RGBA", (cw, ch), (0, 0, 0, 0))
      ox, oy = (cw - mw) // 2, 4
      if theme == "dark":
        # Subtle pre-baked wet-road dual crimson tail-lamp reflection (0ms per-frame!)
        ref = Image.new("RGBA", (cw, ch), (0, 0, 0, 0))
        rd = ImageDraw.Draw(ref)
        ra = 122 if braking else 72
        for sx in (int(cw * 0.28), int(cw * 0.72)):
          rd.ellipse((sx - 38, oy + mh - 18, sx + 38, oy + mh + 16), fill=(244, 52, 82, ra))
        out.alpha_composite(ref.filter(ImageFilter.GaussianBlur(7)))
      out.alpha_composite(car, (ox, oy))
      if braking:
        gl = Image.new("RGBA", (cw, ch), (0, 0, 0, 0))
        gd = ImageDraw.Draw(gl)
        for lx_f in (0.19, 0.81):
          lx = int(ox + mw * lx_f)
          ly = int(oy + mh * 0.56)
          gd.ellipse((lx - 26, ly - 24, lx + 26, ly + 24), fill=(255, 42, 72, 165))
          gd.rounded_rectangle((lx - 6, ly - 15, lx + 6, ly + 15), radius=4, fill=(255, 196, 204, 240))
        # Center HMSL brake bar
        hx = cw // 2
        hy = int(oy + mh * 0.34)
        gd.rounded_rectangle((hx - 28, hy - 7, hx + 28, hy + 7), radius=4, fill=(255, 38, 66, 155))
        gd.rounded_rectangle((hx - 20, hy - 3, hx + 20, hy + 3), radius=2, fill=(255, 224, 228, 235))
        out.alpha_composite(gl.filter(ImageFilter.GaussianBlur(5)))
      return out
    # 2x supersampled authentic Kia EV4 Fastback rear view -> 168x118 RGBA (realistic 1.38:1 stance)
    S = 2
    W, H = 168 * S, 118 * S
    im = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    cx = W // 2

    # Ground contact shadow
    sh = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    ImageDraw.Draw(sh).ellipse(
      (16 * S, 88 * S, 152 * S, 112 * S),
      fill=(0, 0, 0, 195 if theme == "dark" else 105),
    )
    sh = sh.filter(ImageFilter.GaussianBlur(6 * S))
    im.alpha_composite(sh)

    d = ImageDraw.Draw(im)

    # Rear tires
    tire_c = (16, 20, 28, 255)
    for tx0, tx1 in ((22 * S, 42 * S), (126 * S, 146 * S)):
      d.rounded_rectangle((tx0, 72 * S, tx1, 104 * S), radius=5 * S, fill=tire_c, outline=(56, 68, 86, 220), width=S)

    # Glossy black aerodynamic lower bumper & rear diffuser
    diff_c = (22, 28, 40, 255) if theme == "dark" else (40, 48, 62, 255)
    d.polygon([
      (24 * S, 76 * S), (144 * S, 76 * S),
      (139 * S, 97 * S), (29 * S, 97 * S),
    ], fill=diff_c)
    d.line((48 * S, 94 * S, 120 * S, 94 * S), fill=(96, 112, 136, 185), width=2 * S)
    for rx0, rx1 in ((32 * S, 45 * S), (123 * S, 136 * S)):
      d.rounded_rectangle((rx0, 82 * S, rx1, 86 * S), radius=2 * S, fill=(220, 46, 68, 200))

    # Sculpted EV4 fastback rear body
    if theme == "dark":
      body_top = (158, 174, 198)
      body_mid = (116, 132, 156)
      body_bot = (72, 86, 108)
      roof_c = (122, 138, 162)
      edge_c = (218, 232, 248, 225)
    else:
      body_top = (242, 246, 252)
      body_mid = (214, 222, 234)
      body_bot = (176, 188, 204)
      roof_c = (224, 232, 244)
      edge_c = (78, 92, 114, 225)

    body_pts = [
      (30 * S, 48 * S), (138 * S, 48 * S),
      (148 * S, 64 * S), (145 * S, 83 * S),
      (23 * S, 83 * S), (20 * S, 64 * S),
    ]
    bmask = Image.new("L", (W, H), 0)
    ImageDraw.Draw(bmask).polygon(body_pts, fill=255)
    bgrad = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    bgd = ImageDraw.Draw(bgrad)
    for y in range(48 * S, 84 * S):
      t = (y - 48 * S) / max(1, 35 * S)
      col = _lerp_rgb(body_top, body_mid, t / 0.5) if t < 0.5 else _lerp_rgb(body_mid, body_bot, (t - 0.5) / 0.5)
      bgd.line((20 * S, y, 148 * S, y), fill=(*col, 255))
    im.paste(bgrad, (0, 0), bmask)

    d = ImageDraw.Draw(im)
    d.line((34 * S, 51 * S, 134 * S, 51 * S), fill=(255, 255, 255, 135 if theme == "dark" else 200), width=S + 1)
    d.polygon([
      (48 * S, 54 * S), (120 * S, 54 * S),
      (116 * S, 77 * S), (52 * S, 77 * S),
    ], fill=(*_lerp_rgb(body_mid, body_bot, 0.35), 255))

    # Sloped fastback upper greenhouse
    cabin_pts = [
      (46 * S, 18 * S), (122 * S, 18 * S),
      (138 * S, 48 * S), (30 * S, 48 * S),
    ]
    d.polygon(cabin_pts, fill=(*roof_c, 255))

    # Gloss black C-pillar floating-roof side trims
    for pts in (
      [(46 * S, 18 * S), (54 * S, 18 * S), (40 * S, 48 * S), (30 * S, 48 * S)],
      [(114 * S, 18 * S), (122 * S, 18 * S), (138 * S, 48 * S), (128 * S, 48 * S)],
    ):
      d.polygon(pts, fill=(20, 26, 38, 250))

    # Steeply raked fastback rear glass with reflection
    glass_pts = [
      (54 * S, 21 * S), (114 * S, 21 * S),
      (126 * S, 46 * S), (42 * S, 46 * S),
    ]
    d.polygon(glass_pts, fill=(14, 22, 38, 252))
    d.polygon(
      [(58 * S, 23 * S), (84 * S, 23 * S), (69 * S, 44 * S), (48 * S, 44 * S)],
      fill=(165, 215, 255, 62),
    )

    # Signature Kia EV4 Twin Split Roof Spoiler Winglets
    wing_c = (24, 32, 46, 255)
    wing_hi = (160, 180, 206, 180)
    for pts in (
      [(44 * S, 14 * S), (69 * S, 16 * S), (67 * S, 21 * S), (45 * S, 21 * S)],
      [(124 * S, 14 * S), (99 * S, 16 * S), (101 * S, 21 * S), (123 * S, 21 * S)],
    ):
      d.polygon(pts, fill=wing_c, outline=wing_hi)
    if braking:
      d.rounded_rectangle((72 * S, 18 * S, 96 * S, 22 * S), radius=2 * S, fill=(255, 56, 76, 255))

    # Side mirrors
    for mx0, mx1 in ((18 * S, 32 * S), (136 * S, 150 * S)):
      d.rounded_rectangle((mx0, 40 * S, mx1, 48 * S), radius=3 * S, fill=(*body_mid, 255), outline=edge_c, width=S)

    # License plate + KIA emblem
    d.rounded_rectangle((68 * S, 79 * S, 100 * S, 91 * S), radius=3 * S, fill=(238, 244, 252, 235))
    fo_k = self._font(9 * S, bold=True, kind="eb")
    d.text((cx, 62 * S), "KIA", fill=(238, 244, 255, 220) if theme == "dark" else (36, 46, 64, 225), font=fo_k, anchor="mm")

    # Signature Kia EV4 Vertical Outer Star Map LED Tail Lamps + Dynamic Brake Bloom
    glow_layer = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    gld = ImageDraw.Draw(glow_layer)
    a_glow = 250 if braking else 175
    w_glow = 6 * S if braking else 4 * S
    for side in (-1, 1):
      x_out = cx + side * 59 * S
      x_mid = cx + side * 56 * S
      x_in = cx + side * 36 * S
      pts_lamp = [(x_in, 54 * S), (x_mid, 53 * S), (x_out, 62 * S), (x_mid, 78 * S)]
      gld.line(pts_lamp, fill=(255, 36, 64, a_glow), width=w_glow, joint="curve")
    if braking:
      gld.line([(69 * S, 20 * S), (99 * S, 20 * S)], fill=(255, 40, 68, 230), width=5 * S)
    glow_layer = glow_layer.filter(ImageFilter.GaussianBlur((6 if braking else 3) * S))
    im.alpha_composite(glow_layer)

    d = ImageDraw.Draw(im)
    lamp_core = (255, 76, 94, 255) if braking else (244, 48, 74, 255)
    lamp_hi = (255, 205, 212, 235) if braking else (255, 148, 162, 200)
    for side in (-1, 1):
      x_out = cx + side * 59 * S
      x_mid = cx + side * 56 * S
      x_in = cx + side * 36 * S
      pts_lamp = [(x_in, 54 * S), (x_mid, 53 * S), (x_out, 62 * S), (x_mid, 78 * S)]
      d.line(pts_lamp, fill=lamp_core, width=3 * S + 1, joint="curve")
      d.line(pts_lamp[:3], fill=lamp_hi, width=S + 1)

    d.line(cabin_pts + [cabin_pts[0]], fill=edge_c, width=S)
    d.line(body_pts + [body_pts[0]], fill=edge_c, width=S)

    return im.resize((168, 118), Image.Resampling.LANCZOS)

  def _make_rear_car_sprite(self, theme: str, *, braking: bool = False, is_ego: bool = False) -> Image.Image:
    hq = self._load_hq_asset("lead_suv_hq.png")
    if hq is not None and not is_ego:
      mw, mh = 224, max(1, int(round(224 * hq.height / hq.width)))
      cw, ch = 244, mh + 22
      car = hq.resize((mw, mh), Image.Resampling.LANCZOS)
      out = Image.new("RGBA", (cw, ch), (0, 0, 0, 0))
      ox, oy = (cw - mw) // 2, 4
      if theme == "dark":
        ref = Image.new("RGBA", (cw, ch), (0, 0, 0, 0))
        rd = ImageDraw.Draw(ref)
        ra = 112 if braking else 62
        for sx in (int(cw * 0.29), int(cw * 0.71)):
          rd.ellipse((sx - 34, oy + mh - 16, sx + 34, oy + mh + 14), fill=(244, 52, 82, ra))
        out.alpha_composite(ref.filter(ImageFilter.GaussianBlur(6)))
      out.alpha_composite(car, (ox, oy))
      if braking:
        gl = Image.new("RGBA", (cw, ch), (0, 0, 0, 0))
        gd = ImageDraw.Draw(gl)
        for lx_f in (0.20, 0.80):
          lx = int(ox + mw * lx_f)
          ly = int(oy + mh * 0.54)
          gd.ellipse((lx - 24, ly - 18, lx + 24, ly + 18), fill=(255, 42, 72, 160))
          gd.rounded_rectangle((lx - 11, ly - 5, lx + 11, ly + 5), radius=3, fill=(255, 200, 208, 240))
        out.alpha_composite(gl.filter(ImageFilter.GaussianBlur(4)))
      return out
    # 2x supersampled modern EV4 / SUV rear view -> 184x126 RGBA
    S = 2
    W, H = 184 * S, 126 * S
    im = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    cx = W // 2

    # Soft ground contact shadow
    sh = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    ImageDraw.Draw(sh).ellipse(
      (20 * S, 92 * S, 164 * S, 118 * S),
      fill=(0, 0, 0, 180 if theme == "dark" else 95),
    )
    sh = sh.filter(ImageFilter.GaussianBlur(6 * S))
    im.alpha_composite(sh)

    d = ImageDraw.Draw(im)

    # Rear tires
    tire_c = (18, 22, 30, 255)
    for tx0, tx1 in ((26 * S, 48 * S), (136 * S, 158 * S)):
      d.rounded_rectangle((tx0, 74 * S, tx1, 108 * S), radius=5 * S, fill=tire_c, outline=(52, 62, 78, 220), width=S)

    # Lower bumper / diffuser
    diff_c = (28, 36, 50, 255) if (theme == "dark" or is_ego) else (54, 64, 80, 255)
    d.rounded_rectangle((28 * S, 76 * S, 156 * S, 99 * S), radius=10 * S, fill=diff_c)

    # Main sculpted rear body (trapezoid shoulders + crisp shading)
    if is_ego and theme == "dark":
      body_top = (68, 80, 102)
      body_bot = (36, 44, 60)
      roof_c = (48, 58, 76)
      edge_c = (150, 174, 206, 210)
    elif theme == "light":
      body_top = (242, 246, 252)
      body_bot = (196, 206, 220)
      roof_c = (224, 232, 242)
      edge_c = (94, 108, 128, 215)
    else:
      body_top = (226, 234, 246)
      body_bot = (138, 154, 178)
      roof_c = (202, 212, 228)
      edge_c = (242, 248, 255, 220)

    body_pts = [
      (34 * S, 52 * S), (150 * S, 52 * S),
      (160 * S, 70 * S), (156 * S, 92 * S),
      (28 * S, 92 * S), (24 * S, 70 * S),
    ]
    bmask = Image.new("L", (W, H), 0)
    ImageDraw.Draw(bmask).polygon(body_pts, fill=255)
    bgrad = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    bgd = ImageDraw.Draw(bgrad)
    for y in range(52 * S, 93 * S):
      t = (y - 52 * S) / max(1, 40 * S)
      col = _lerp_rgb(body_top, body_bot, t)
      bgd.line((24 * S, y, 160 * S, y), fill=(*col, 255))
    im.paste(bgrad, (0, 0), bmask)

    # Upper cabin / greenhouse
    cabin_pts = [
      (48 * S, 20 * S), (136 * S, 20 * S),
      (150 * S, 52 * S), (34 * S, 52 * S),
    ]
    d.polygon(cabin_pts, fill=(*roof_c, 255))

    # Rear glass window with subtle diagonal sheen
    glass_pts = [
      (53 * S, 25 * S), (131 * S, 25 * S),
      (142 * S, 49 * S), (42 * S, 49 * S),
    ]
    d.polygon(glass_pts, fill=(18, 28, 46, 250))
    d.polygon(
      [(57 * S, 27 * S), (86 * S, 27 * S), (72 * S, 47 * S), (48 * S, 47 * S)],
      fill=(150, 200, 245, 58),
    )

    # Roof spoiler accent
    d.rounded_rectangle((46 * S, 18 * S, 138 * S, 24 * S), radius=3 * S, fill=(24, 32, 46, 255))

    # Side mirrors
    for mx0, mx1 in ((22 * S, 36 * S), (148 * S, 162 * S)):
      d.rounded_rectangle((mx0, 44 * S, mx1, 52 * S), radius=3 * S, fill=(*body_bot, 255), outline=edge_c, width=S)

    # License plate recess & silver trim
    d.rounded_rectangle((74 * S, 74 * S, 110 * S, 86 * S), radius=3 * S, fill=(22, 30, 44, 210) if is_ego else (240, 244, 250, 230))
    d.line((44 * S, 92 * S, 140 * S, 92 * S), fill=(110, 128, 152, 160), width=S)

    # Kia Star Map LED Tail Lamps + glow
    glow_layer = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    gld = ImageDraw.Draw(glow_layer)
    tail_glow_a = 240 if braking else 165
    tail_fill = (255, 52, 72, 255) if braking else (238, 42, 66, 255)
    # Left & right signature Star Map L-bars + full-width thin light bar
    for side in (-1, 1):
      lx_out = cx + side * 62 * S
      lx_in = cx + side * 26 * S
      gld.line([(lx_in, 57 * S), (lx_out, 57 * S), (lx_out, 71 * S)], fill=(255, 40, 68, tail_glow_a), width=5 * S)
    gld.line([(cx - 56 * S, 57 * S), (cx + 56 * S, 57 * S)], fill=(255, 60, 82, 140 if braking else 85), width=3 * S)
    glow_layer = glow_layer.filter(ImageFilter.GaussianBlur((5 if braking else 3) * S))
    im.alpha_composite(glow_layer)

    d = ImageDraw.Draw(im)
    for side in (-1, 1):
      lx_out = cx + side * 62 * S
      lx_in = cx + side * 26 * S
      d.line([(lx_in, 57 * S), (lx_out, 57 * S), (lx_out, 71 * S)], fill=tail_fill, width=3 * S)
    d.line([(cx - 58 * S, 57 * S), (cx + 58 * S, 57 * S)], fill=(255, 130, 148, 220), width=S + 1)

    # Crisp outer contour
    d.line(cabin_pts + [cabin_pts[0]], fill=edge_c, width=S)
    d.line(body_pts + [body_pts[0]], fill=edge_c, width=S)

    return im.resize((184, 126), Image.Resampling.LANCZOS)

  def _make_side_car_sprite(self, theme: str, alert: str = "normal", *, kind: str = "sedan") -> Image.Image:
    hq = self._load_hq_asset("side_truck_hq.png" if kind == "truck" else "side_sedan_hq.png")
    if hq is not None:
      mw = 208
      mh = max(1, int(round(mw * hq.height / hq.width)))
      cw, ch = mw + 24, mh + 24
      car = hq.resize((mw, mh), Image.Resampling.LANCZOS)
      out = Image.new("RGBA", (cw, ch), (0, 0, 0, 0))
      ox, oy = 12, 4
      if alert in ("red", "amber"):
        glow_c = (244, 63, 94, 175) if alert == "red" else (245, 158, 11, 165)
        sh = Image.new("RGBA", (cw, ch), (0, 0, 0, 0))
        sd = ImageDraw.Draw(sh)
        sd.ellipse((6, oy + mh - 24, cw - 6, oy + mh + 16), fill=glow_c)
        out.alpha_composite(sh.filter(ImageFilter.GaussianBlur(7)))
      elif theme == "dark":
        ref = Image.new("RGBA", (cw, ch), (0, 0, 0, 0))
        rd = ImageDraw.Draw(ref)
        for sx in (int(cw * 0.29), int(cw * 0.71)):
          rd.ellipse((sx - 24, oy + mh - 14, sx + 24, oy + mh + 12), fill=(238, 48, 76, 52))
        out.alpha_composite(ref.filter(ImageFilter.GaussianBlur(5)))
      out.alpha_composite(car, (ox, oy))
      if alert == "red":
        gl = Image.new("RGBA", (cw, ch), (0, 0, 0, 0))
        gd = ImageDraw.Draw(gl)
        for lx_f in (0.20, 0.80):
          lx = int(ox + mw * lx_f)
          ly = int(oy + mh * (0.76 if kind == "truck" else 0.56))
          gd.ellipse((lx - 20, ly - 14, lx + 20, ly + 14), fill=(255, 42, 72, 155))
        out.alpha_composite(gl.filter(ImageFilter.GaussianBlur(4)))
      return out
    # 2x supersampled sleek adjacent-lane vehicle rear silhouette -> 164x114 RGBA
    # Visually distinct from center SCC Lead Car; supports normal / amber (BSD) / red (BSD+blinker)
    S = 2
    W, H = 164 * S, 114 * S
    im = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    cx = W // 2

    # Ground contact shadow / alert underglow
    sh = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    if alert == "red":
      sh_col = (244, 63, 94, 210)
    elif alert == "amber":
      sh_col = (245, 158, 11, 195)
    else:
      sh_col = (0, 0, 0, 145 if theme == "dark" else 75)
    ImageDraw.Draw(sh).ellipse((18 * S, 82 * S, 146 * S, 108 * S), fill=sh_col)
    sh = sh.filter(ImageFilter.GaussianBlur(6 * S))
    im.alpha_composite(sh)

    d = ImageDraw.Draw(im)

    # Rear tires
    tire_c = (18, 22, 30, 235)
    for tx0, tx1 in ((24 * S, 42 * S), (122 * S, 140 * S)):
      d.rounded_rectangle((tx0, 68 * S, tx1, 98 * S), radius=4 * S, fill=tire_c)

    # Palette by alert level & theme
    if alert == "red":
      body_top = (165, 68, 86) if theme == "dark" else (244, 128, 142)
      body_bot = (92, 32, 46) if theme == "dark" else (196, 62, 82)
      roof_c = (132, 54, 70) if theme == "dark" else (228, 108, 124)
      edge_c = (255, 130, 150, 250) if theme == "dark" else (225, 29, 72, 245)
      body_a = 242
    elif alert == "amber":
      body_top = (168, 120, 52) if theme == "dark" else (245, 190, 96)
      body_bot = (98, 66, 26) if theme == "dark" else (202, 134, 34)
      roof_c = (138, 98, 42) if theme == "dark" else (232, 170, 74)
      edge_c = (253, 211, 96, 250) if theme == "dark" else (217, 119, 6, 245)
      body_a = 240
    elif theme == "dark":
      body_top = (108, 130, 162)
      body_bot = (54, 68, 92)
      roof_c = (86, 106, 136)
      edge_c = (164, 194, 232, 215)
      body_a = 224
    else:
      body_top = (154, 170, 192)
      body_bot = (100, 116, 140)
      roof_c = (134, 150, 174)
      edge_c = (62, 78, 102, 225)
      body_a = 228

    body_pts = [
      (30 * S, 46 * S), (134 * S, 46 * S),
      (143 * S, 64 * S), (139 * S, 85 * S),
      (25 * S, 85 * S), (21 * S, 64 * S),
    ]
    bmask = Image.new("L", (W, H), 0)
    ImageDraw.Draw(bmask).polygon(body_pts, fill=body_a)
    bgrad = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    bgd = ImageDraw.Draw(bgrad)
    for y in range(46 * S, 86 * S):
      t = (y - 46 * S) / max(1, 39 * S)
      col = _lerp_rgb(body_top, body_bot, t)
      bgd.line((21 * S, y, 143 * S, y), fill=(*col, 255))
    im.paste(bgrad, (0, 0), bmask)

    cabin_pts = [
      (43 * S, 18 * S), (121 * S, 18 * S),
      (134 * S, 46 * S), (30 * S, 46 * S),
    ]
    d.polygon(cabin_pts, fill=(*roof_c, body_a))
    glass_pts = [
      (48 * S, 22 * S), (116 * S, 22 * S),
      (125 * S, 43 * S), (39 * S, 43 * S),
    ]
    d.polygon(glass_pts, fill=(14, 22, 38, 235))

    # Compact tail lamps
    lamp_c = (255, 86, 104, 245) if alert != "normal" else (228, 62, 86, 210)
    for side in (-1, 1):
      lx0 = cx + side * 26 * S
      lx1 = cx + side * 54 * S
      d.line([(lx0, 54 * S), (lx1, 54 * S), (lx1, 64 * S)], fill=lamp_c, width=3 * S)

    # Alert glow rim
    if alert != "normal":
      gl = Image.new("RGBA", (W, H), (0, 0, 0, 0))
      gld = ImageDraw.Draw(gl)
      gc = (244, 63, 94, 220) if alert == "red" else (245, 158, 11, 210)
      gld.line(body_pts + [body_pts[0]], fill=gc, width=4 * S)
      gld.line(cabin_pts + [cabin_pts[0]], fill=gc, width=3 * S)
      gl = gl.filter(ImageFilter.GaussianBlur(4 * S))
      im.alpha_composite(gl)
      d = ImageDraw.Draw(im)

    d.line(cabin_pts + [cabin_pts[0]], fill=edge_c, width=S + (1 if alert != "normal" else 0))
    d.line(body_pts + [body_pts[0]], fill=edge_c, width=S + (1 if alert != "normal" else 0))
    return im.resize((164, 114), Image.Resampling.LANCZOS)

  def _make_bsd_wave_sprite(self, side: int, level: str, theme: str) -> Image.Image:
    # 2x supersampled glowing blindspot radar arcs radiating outward from ego EV4 flank -> 96x108 RGBA
    S = 2
    W, H = 96 * S, 108 * S
    im = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    if level == "red":
      c1 = (244, 63, 94)
      c2 = (254, 146, 164)
    else:
      c1 = (245, 158, 11) if theme == "dark" else (217, 119, 6)
      c2 = (253, 211, 96) if theme == "dark" else (245, 158, 11)

    # Origin sits near the ego-facing edge so arcs open outward into the blindspot lane
    ox = (W - 14 * S) if side < 0 else (14 * S)
    oy = H // 2
    ang0, ang1 = (132, 228) if side < 0 else (312, 48)
    radii = ((26, c2, 4, 240), (46, c1, 4, 220), (66, c1, 3, 185))

    glow = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    gd = ImageDraw.Draw(glow)
    for r, col, aw, alpha in radii:
      gd.arc((ox - r * S, oy - r * S, ox + r * S, oy + r * S), start=ang0, end=ang1, fill=(*col, alpha), width=(aw + 4) * S)
    glow = glow.filter(ImageFilter.GaussianBlur(4 * S))
    im.alpha_composite(glow)

    d = ImageDraw.Draw(im)
    for r, col, aw, _alpha in radii:
      d.arc((ox - r * S, oy - r * S, ox + r * S, oy + r * S), start=ang0, end=ang1, fill=(*col, 255), width=aw * S)
    return im.resize((96, 108), Image.Resampling.LANCZOS)

  def _make_steer_icon(self, color: str) -> Image.Image:
    # 2x supersampled crisp steering wheel icon -> 34x34 RGBA
    S = 2
    sz = 34 * S
    im = Image.new("RGBA", (sz, sz), (0, 0, 0, 0))
    d = ImageDraw.Draw(im)
    rgb = _hex_rgb(color)
    c = (*rgb, 255)
    pad = 4 * S
    d.ellipse((pad, pad, sz - pad, sz - pad), outline=c, width=3 * S)
    mid = sz // 2
    d.ellipse((mid - 4 * S, mid - 4 * S, mid + 4 * S, mid + 4 * S), fill=c)
    # 3 spokes
    d.line((pad + 3 * S, mid - 1 * S, sz - pad - 3 * S, mid - 1 * S), fill=c, width=3 * S)
    d.line((mid, mid + 2 * S, mid, sz - pad - 2 * S), fill=c, width=3 * S)
    return im.resize((34, 34), Image.Resampling.LANCZOS)

  def _make_speed_cam_sign(self, limit_kph: int, size: int = 76) -> Image.Image:
    # 2x supersampled Korean speed limit sign with top-right camera glyph
    S = 2
    W, H = (size + 18) * S, (size + 8) * S
    im = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    d = ImageDraw.Draw(im)
    ox, oy = 4 * S, 6 * S
    rad = size * S
    d.ellipse((ox, oy, ox + rad, oy + rad), fill=(255, 255, 255, 255), outline=(220, 38, 38, 255), width=8 * S)
    ltxt = str(int(limit_kph))
    fsize = int((34 if len(ltxt) <= 2 else 26) * S)
    fo = self._font(fsize, bold=True, kind="eb")
    d.text((ox + rad // 2, oy + rad // 2), ltxt, fill=(15, 23, 42, 255), font=fo, anchor="mm")

    # Mini speed camera badge on top-right corner
    bx, by = ox + rad - 18 * S, oy - 2 * S
    d.rounded_rectangle((bx, by, bx + 28 * S, by + 20 * S), radius=5 * S, fill=(15, 23, 42, 255), outline=(255, 255, 255, 255), width=2 * S)
    d.ellipse((bx + 6 * S, by + 5 * S, bx + 16 * S, by + 15 * S), fill=(255, 255, 255, 255))
    d.polygon([(bx + 21 * S, by + 7 * S), (bx + 26 * S, by + 4 * S), (bx + 26 * S, by + 16 * S), (bx + 21 * S, by + 13 * S)], fill=(255, 255, 255, 255))
    return im.resize((size + 18, size + 8), Image.Resampling.LANCZOS)

  def _make_speed_bump_sign(self, size: int = 84) -> Image.Image:
    # 2x supersampled Korean yellow diamond speed-bump warning sign
    S = 2
    W, H = (size + 16) * S, (size + 12) * S
    im = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    cx, cy = W // 2, H // 2
    r = int(size * 0.48 * S)

    # Subtle outer amber glow
    g = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    gd = ImageDraw.Draw(g)
    gd.polygon([(cx, cy - r - 2 * S), (cx + r + 2 * S, cy), (cx, cy + r + 2 * S), (cx - r - 2 * S, cy)], fill=(250, 204, 21, 130))
    g = g.filter(ImageFilter.GaussianBlur(3 * S))
    im.alpha_composite(g)

    d = ImageDraw.Draw(im)
    # Outer yellow diamond + dark road-sign border + inner bright yellow fill
    outer_pts = [(cx, cy - r), (cx + r, cy), (cx, cy + r), (cx - r, cy)]
    d.polygon(outer_pts, fill=(250, 204, 21, 255))
    r_bd = r - 3 * S
    bd_pts = [(cx, cy - r_bd), (cx + r_bd, cy), (cx, cy + r_bd), (cx - r_bd, cy)]
    d.polygon(bd_pts, fill=(15, 23, 42, 255))
    r_in = r - 7 * S
    in_pts = [(cx, cy - r_in), (cx + r_in, cy), (cx, cy + r_in), (cx - r_in, cy)]
    d.polygon(in_pts, fill=(253, 224, 71, 255))

    # Crisp black speed-bump hump icon inside diamond
    base_y = cy + int(11 * S)
    hw_road = int(26 * S)
    d.rounded_rectangle((cx - hw_road, base_y - 3 * S, cx + hw_road, base_y + 4 * S), radius=2 * S, fill=(15, 23, 42, 255))
    hump_w = int(17 * S)
    hump_h = int(16 * S)
    d.pieslice((cx - hump_w, base_y - hump_h, cx + hump_w, base_y + hump_h), start=180, end=360, fill=(15, 23, 42, 255))
    # Subtle yellow accent stripe on hump + warning dot above
    d.pieslice((cx - hump_w + 5 * S, base_y - hump_h + 5 * S, cx + hump_w - 5 * S, base_y + hump_h - 5 * S), start=210, end=330, fill=(250, 204, 21, 190))
    d.polygon([(cx, cy - 23 * S), (cx + 4 * S, cy - 15 * S), (cx - 4 * S, cy - 15 * S)], fill=(180, 83, 9, 255))
    return im.resize((size + 16, size + 12), Image.Resampling.LANCZOS)

  def _make_tbt_arrow_sprite(self, tbt_dir: str, theme: str, size: int = 58, rb_clock: int = 0) -> Image.Image:
    # 2x supersampled glowing ccNC-style 3D cyan turn/fork/12-clock roundabout arrow
    S = 2
    W, H = size * S, size * S
    im = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    fg = (72, 245, 255, 255) if theme == "dark" else (2, 132, 199, 255)
    hi = (204, 253, 255, 220) if theme == "dark" else (186, 230, 253, 210)
    dim = (100, 116, 139, 145) if theme == "dark" else (148, 163, 184, 175)
    glow_c = (34, 211, 238, 180) if theme == "dark" else (14, 165, 233, 90)
    eff_rb_clock = rb_clock if (1 <= rb_clock <= 12) else _parse_roundabout_clock(tbt_dir)

    def _draw_shape(target_im: Image.Image, col: tuple[int, int, int, int], with_aux: bool = True) -> None:
      dd = ImageDraw.Draw(target_im)
      cx, cy = W // 2, H // 2
      if tbt_dir in ("fork_right", "fork_left"):
        sgn = 1 if tbt_dir == "fork_right" else -1
        # Faint straight stem for highway main line
        if with_aux:
          sx = cx - sgn * 8 * S
          dd.rounded_rectangle((sx - 3 * S, 11 * S, sx + 3 * S, H - 8 * S), radius=2 * S, fill=dim)
        # Bold sweeping cyan fork stem + curved ramp + arrowhead (matches ccNC HUD!)
        pts = []
        for i in range(13):
          u = i / 12.0
          px = (cx - sgn * 8 * S) + sgn * (22 * S) * (u ** 1.45)
          py = (H - 9 * S) - (H - 25 * S) * u
          pts.append((px, py))
        for i in range(len(pts) - 1):
          dd.line((pts[i], pts[i + 1]), fill=col, width=9 * S)
          dd.ellipse((pts[i][0] - 4.5 * S, pts[i][1] - 4.5 * S, pts[i][0] + 4.5 * S, pts[i][1] + 4.5 * S), fill=col)
        tx, ty = pts[-1]
        tip = (tx + sgn * 6 * S, ty - 6 * S)
        w1 = (tx - sgn * 10 * S, ty - 4 * S)
        w2 = (tx + sgn * 4 * S, ty + 10 * S)
        dd.polygon([tip, w1, w2], fill=col)
      elif tbt_dir in ("right", "left"):
        sgn = 1 if tbt_dir == "right" else -1
        sx = cx - sgn * 9 * S
        ey = cy - 4 * S
        dd.line((sx, H - 8 * S, sx, ey + 6 * S), fill=col, width=9 * S)
        dd.ellipse((sx - 4.5 * S, ey + 1.5 * S, sx + 4.5 * S, ey + 10.5 * S), fill=col)
        dd.line((sx, ey + 4 * S, cx + sgn * 9 * S, ey + 4 * S), fill=col, width=9 * S)
        tip = (cx + sgn * 20 * S, ey + 4 * S)
        w1 = (cx + sgn * 6 * S, ey - 8 * S)
        w2 = (cx + sgn * 6 * S, ey + 16 * S)
        dd.polygon([tip, w1, w2], fill=col)
      elif tbt_dir == "uturn":
        dd.arc((cx - 14 * S, 10 * S, cx + 14 * S, 36 * S), start=180, end=360, fill=col, width=8 * S)
        dd.line((cx + 10 * S, 23 * S, cx + 10 * S, H - 8 * S), fill=col, width=8 * S)
        dd.line((cx - 10 * S, 23 * S, cx - 10 * S, H - 18 * S), fill=col, width=8 * S)
        dd.polygon([(cx - 10 * S, H - 6 * S), (cx - 20 * S, H - 20 * S), (cx, H - 20 * S)], fill=col)
      elif _is_roundabout_dir(tbt_dir):
        rcx, rcy, rr = float(cx), float(cy + 1 * S), 11.5 * S
        if with_aux:
          dd.ellipse((rcx - rr, rcy - rr, rcx + rr, rcy + rr), outline=dim, width=4 * S)
          # Subtle dimmed cardinal stubs (3/12/9) so user instantly reads the exit clock!
          for stub_hr in (3, 12, 9):
            sa = math.radians(_clock_to_ccw_angle_deg(stub_hr))
            dd.line((rcx + math.cos(sa) * (rr + 1 * S), rcy + math.sin(sa) * (rr + 1 * S), rcx + math.cos(sa) * (rr + 8.5 * S), rcy + math.sin(sa) * (rr + 8.5 * S)), fill=dim, width=4 * S)
        # Bright South entry stem
        dd.line((rcx, H - 4 * S, rcx, rcy + rr), fill=col, width=6 * S)
        if 1 <= eff_rb_clock <= 12:
          end_deg = _clock_to_ccw_angle_deg(eff_rb_clock)
          n_seg = max(8, int(abs(end_deg - 90.0) / 12.0))
          arc_pts = [
            (rcx + rr * math.cos(math.radians(90.0 + (end_deg - 90.0) * (k / n_seg))),
             rcy + rr * math.sin(math.radians(90.0 + (end_deg - 90.0) * (k / n_seg))))
            for k in range(n_seg + 1)
          ]
          for k in range(len(arc_pts) - 1):
            dd.line((arc_pts[k], arc_pts[k + 1]), fill=col, width=6 * S)
            dd.ellipse((arc_pts[k][0] - 3 * S, arc_pts[k][1] - 3 * S, arc_pts[k][0] + 3 * S, arc_pts[k][1] + 3 * S), fill=col)
          ea = math.radians(end_deg)
          ux, uy = math.cos(ea), math.sin(ea)
          px, py = -uy, ux
          sx_e, sy_e = rcx + ux * rr, rcy + uy * rr
          ex_e, ey_e = rcx + ux * (rr + 8.5 * S), rcy + uy * (rr + 8.5 * S)
          dd.line((sx_e, sy_e, ex_e, ey_e), fill=col, width=6 * S)
          tip = (rcx + ux * (rr + 14.5 * S), rcy + uy * (rr + 14.5 * S))
          w1 = (rcx + ux * (rr + 5.5 * S) + px * 7.5 * S, rcy + uy * (rr + 5.5 * S) + py * 7.5 * S)
          w2 = (rcx + ux * (rr + 5.5 * S) - px * 7.5 * S, rcy + uy * (rr + 5.5 * S) - py * 7.5 * S)
          dd.polygon([tip, w1, w2], fill=col)
        else:
          dd.ellipse((rcx - rr, rcy - rr, rcx + rr, rcy + rr), outline=col, width=6 * S)
          dd.polygon([(rcx + 15 * S, rcy - 14 * S), (rcx + 3 * S, rcy - 12 * S), (rcx + 12 * S, rcy - 1 * S)], fill=col)
      elif tbt_dir == "toll":
        dd.rounded_rectangle((8 * S, 12 * S, W - 8 * S, H - 12 * S), radius=8 * S, outline=col, width=4 * S)
        fo = self._font(20 * S, bold=True, kind="eb")
        dd.text((cx, cy), "TG", fill=col, font=fo, anchor="mm")
      elif tbt_dir == "dest":
        dd.ellipse((cx - 13 * S, 10 * S, cx + 13 * S, 36 * S), fill=col)
        dd.polygon([(cx - 11 * S, 27 * S), (cx + 11 * S, 27 * S), (cx, H - 8 * S)], fill=col)
        dd.ellipse((cx - 5 * S, 18 * S, cx + 5 * S, 28 * S), fill=(15, 23, 42, 255))
      else:
        dd.line((cx, H - 8 * S, cx, 18 * S), fill=col, width=9 * S)
        dd.polygon([(cx, 7 * S), (cx - 13 * S, 22 * S), (cx + 13 * S, 22 * S)], fill=col)

    g = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    _draw_shape(g, glow_c, with_aux=False)
    g = g.filter(ImageFilter.GaussianBlur(4 * S))
    im.alpha_composite(g)
    _draw_shape(im, fg, with_aux=True)
    # Subtle top rim sheen
    if tbt_dir in ("fork_right", "fork_left"):
      sgn = 1 if tbt_dir == "fork_right" else -1
      ImageDraw.Draw(im).line((W // 2 - sgn * 2 * S, H // 2, W // 2 + sgn * 10 * S, 18 * S), fill=hi, width=2 * S)
    return im.resize((size, size), Image.Resampling.LANCZOS)

  def _make_headlight_beam_2x(self, tunnel: bool) -> Image.Image:
    """Cached 2x soft Gaussian-feathered volumetric dual LED headlight projector beam (ZERO hard polygon edges!)."""
    w2, h2 = 640, 320  # 320x160 in 1x stage space
    raw = Image.new("RGBA", (w2, h2), (0, 0, 0, 0))
    dr = ImageDraw.Draw(raw, "RGBA")
    cx = w2 // 2
    y_org = h2 - 28
    # Multi-layered soft volumetric cones fading organically upward well before top edge
    a_out = 46 if tunnel else 30
    a_mid = 54 if tunnel else 36
    a_core = 64 if tunnel else 42
    for side in (-1, 1):
      ox = cx + side * 72
      dr.polygon([(ox - 16, y_org), (ox + 16, y_org), (cx + side * 255, 52), (cx + side * 12, 52)], fill=(158, 214, 255, a_out))
      dr.polygon([(ox - 12, y_org), (ox + 12, y_org), (cx + side * 190, 88), (cx + side * 24, 88)], fill=(204, 236, 255, a_mid))
      dr.polygon([(ox - 8, y_org), (ox + 8, y_org), (cx + side * 132, 134), (cx + side * 38, 134)], fill=(240, 250, 255, a_core))
    blurred = raw.filter(ImageFilter.GaussianBlur(24))
    # Smooth vertical distance falloff so top & bottom fade effortlessly to alpha=0
    vm = Image.new("L", (1, h2), 0)
    vpx = []
    for y in range(h2):
      u = max(0.0, min(1.0, (y - 16.0) / float(h2 - 44.0)))
      top_fade = u ** 1.65
      bot_fade = max(0.0, min(1.0, (h2 - y) / 26.0))
      vpx.append(int(round(255.0 * top_fade * bot_fade)))
    vm.putdata(vpx)
    r_c, g_c, b_c, a_c = blurred.split()
    a_final = ImageChops.multiply(a_c, vm.resize((w2, h2), Image.Resampling.NEAREST))
    return Image.merge("RGBA", (r_c, g_c, b_c, a_final))

  def _make_car_shadow_2x(self, w2: int, h2: int, theme: str) -> Image.Image:
    """Cached soft Gaussian-blurred ambient-occlusion ground contact shadow beneath 3D vehicles."""
    sh = Image.new("RGBA", (w2, h2), (0, 0, 0, 0))
    ds = ImageDraw.Draw(sh, "RGBA")
    pad_x = max(2, min(w2 // 8, max(2, w2 // 2 - 2)))
    pad_y = max(1, min(h2 // 5, max(1, h2 // 2 - 2)))
    al = 210 if theme == "dark" else 118
    ds.ellipse((pad_x, pad_y, max(pad_x + 1, w2 - pad_x), max(pad_y + 1, h2 - pad_y)), fill=(4, 8, 16, al))
    return sh.filter(ImageFilter.GaussianBlur(max(2, h2 // 5)))

  def _make_top_amber_glow(self) -> Image.Image:
    # Subtle glowing amber top bar (1920x20 RGBA) for active camera alert
    gw, gh = 240, 20
    im_s = Image.new("RGBA", (gw, gh), (0, 0, 0, 0))
    px = []
    for y in range(gh):
      vy = (1.0 - y / (gh - 1)) ** 2.2
      for x in range(gw):
        fx = abs((x / (gw - 1)) * 2.0 - 1.0)
        hx = max(0.0, 1.0 - fx * fx * 0.85)
        a = int(min(255, (230 if y <= 2 else 145) * vy * hx))
        c = _lerp_rgb((245, 158, 11), (254, 215, 110), 1.0 if y <= 2 else vy)
        px.append((*c, a))
    im_s.putdata(px)
    return im_s.resize((HUD_W, gh), Image.Resampling.BILINEAR)

  def _make_ts_lamp_sprite(self, kind: str, on: bool) -> Image.Image:
    # 2x supersampled glowing traffic signal lamp (red / left / green) -> 42x42 RGBA
    S = 2
    W, H = 42 * S, 42 * S
    im = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    cx, cy = W // 2, H // 2
    r = 12 * S

    if kind == "red":
      glow_c = (255, 56, 76, 235)
      fill_c = (255, 62, 78, 255) if on else (68, 24, 30, 220)
      rim_c = (255, 190, 198, 240) if on else (96, 36, 44, 180)
    else:
      glow_c = (22, 235, 138, 235)
      fill_c = (24, 232, 134, 255) if on else (22, 54, 42, 220)
      rim_c = (196, 255, 228, 240) if on else (36, 78, 62, 180)

    if on:
      g = Image.new("RGBA", (W, H), (0, 0, 0, 0))
      ImageDraw.Draw(g).ellipse((cx - r, cy - r, cx + r, cy + r), fill=glow_c)
      g = g.filter(ImageFilter.GaussianBlur(5 * S))
      im.alpha_composite(g)

    d = ImageDraw.Draw(im)
    if kind == "left":
      # Dark circular lens with crisp glowing left-turn arrow inside
      lens_bg = (14, 52, 38, 255) if on else (20, 32, 42, 235)
      d.ellipse((cx - r, cy - r, cx + r, cy + r), fill=lens_bg, outline=rim_c if on else (52, 68, 86, 180), width=S + 1)
      ac = (46, 255, 162, 255) if on else (62, 92, 82, 200)
      # Crisp left arrow
      d.line((cx + 6 * S, cy, cx - 5 * S, cy), fill=ac, width=3 * S)
      d.polygon([(cx - 8 * S, cy), (cx - 1 * S, cy - 6 * S), (cx - 1 * S, cy + 6 * S)], fill=ac)
    else:
      d.ellipse((cx - r, cy - r, cx + r, cy + r), fill=fill_c, outline=rim_c, width=S)
      if on:
        d.ellipse((cx - 5 * S, cy - 7 * S, cx + 1 * S, cy - 2 * S), fill=(255, 255, 255, 110))
    return im.resize((42, 42), Image.Resampling.LANCZOS)

  def _make_park_p_glow(self, theme: str) -> Image.Image:
    W, H = 190, 220
    im = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    fo = self._font(154, bold=True, kind="eb")
    if theme == "dark":
      g = Image.new("RGBA", (W, H), (0, 0, 0, 0))
      ImageDraw.Draw(g).text((W // 2, H // 2), "P", fill=(245, 158, 11, 200), font=fo, anchor="mm")
      g = g.filter(ImageFilter.GaussianBlur(14))
      im.alpha_composite(g)
      ImageDraw.Draw(im).text((W // 2, H // 2), "P", fill=(253, 186, 62, 255), font=fo, anchor="mm")
    else:
      ImageDraw.Draw(im).text((W // 2, H // 2), "P", fill=(217, 119, 6, 255), font=fo, anchor="mm")
    return im

  # ------------------------------------------------------------------
  # Drawing helpers
  # ------------------------------------------------------------------
  def _pill(
    self,
    d: ImageDraw.ImageDraw,
    x: int,
    y: int,
    text: str,
    bg: str,
    fg: str,
    border: str | None = None,
    size: int = 16,
    pad_x: int = 13,
    pad_y: int = 5,
    bold: bool = True,
    radius: int | None = None,
    border_w: int = 1,
    min_h: int = 0,
  ) -> int:
    fo, sw = self._smart_font(text, size, bold=bold)
    bb = d.textbbox((0, 0), text, font=fo)
    tw = bb[2] - bb[0]
    th = bb[3] - bb[1]
    rw = tw + pad_x * 2
    rh = max(min_h, th + pad_y * 2 + 2)
    rad = radius if radius is not None else rh // 2
    rw_i, rh_i = int(round(rw)), int(round(rh))
    tgt_im = getattr(d, "_image", None)
    if tgt_im is not None and rw_i > 2 and rh_i > 2:
      bw_i = int(border_w) if border else 0
      p_key = ("aa_pill", rw_i, rh_i, int(round(rad)), str(bg), str(border), bw_i)
      def _build_pill() -> Image.Image:
        p2 = Image.new("RGBA", ((rw_i + 2) * 2, (rh_i + 2) * 2), (0, 0, 0, 0))
        dp2 = ImageDraw.Draw(p2, "RGBA")
        dp2.rounded_rectangle(
          (2, 2, (rw_i + 1) * 2, (rh_i + 1) * 2),
          radius=float(rad) * 2.0,
          fill=bg,
          outline=border if bw_i else None,
          width=bw_i * 2,
        )
        return p2.reduce(2)
      p_spr = self._sprite(p_key, _build_pill)
      tgt_im.paste(p_spr, (int(round(x)) - 1, int(round(y)) - 1), p_spr)
    else:
      d.rounded_rectangle((x, y, x + rw, y + rh), radius=rad, fill=bg, outline=border, width=border_w if border else 0)
    cx = x + rw / 2.0
    cy = y + rh / 2.0
    kwargs: dict[str, Any] = {"fill": fg, "font": fo, "anchor": "mm"}
    if sw > 0:
      kwargs["stroke_width"] = sw
      kwargs["stroke_fill"] = fg
    d.text((cx, cy), text, **kwargs)
    return rw

  def _draw_center_zero_bar(
    self,
    d: ImageDraw.ImageDraw,
    x: int,
    y: int,
    w: int,
    val_deg: float,
    max_deg: float,
    fill_c: str,
    val_c: str,
    pal: dict[str, str],
    *,
    bar_off: int = 29,
    bar_h: int = 14,
    val_size: int = 23,
  ) -> None:
    self._text(d, (x + w, y - 3), f"{val_deg:+.1f}°", fill=val_c, size=val_size, bold=True, anchor="ra", prefer_mono=True)
    by = y + bar_off
    mid = x + w // 2
    frac = max(-1.0, min(1.0, val_deg / max(1.0, max_deg)))
    half_w = (w // 2) - 2
    end_x = int(mid + frac * half_w)
    if abs(end_x - mid) < 7:
      end_x = mid + (7 if val_deg >= 0 else -7)
    fx0, fx1 = min(mid, end_x), max(mid, end_x)
    d.rounded_rectangle((fx0, by, fx1, by + bar_h), radius=bar_h // 2, fill=fill_c)
    d.line((mid, by - 3, mid, by + bar_h + 3), fill=pal["sub"], width=2)

  def _bar(
    self,
    d: ImageDraw.ImageDraw,
    x: int,
    y: int,
    w: int,
    val_text: str,
    frac: float,
    fill_c: str,
    val_c: str,
    *,
    bar_off: int = 29,
    bar_h: int = 14,
    val_size: int = 22,
  ) -> None:
    self._text(d, (x + w, y - 3), val_text, fill=val_c, size=val_size, bold=True, anchor="ra", prefer_mono=True)
    by = y + bar_off
    fw = max(12, int(w * max(0.0, min(1.0, frac))))
    d.rounded_rectangle((x, by, x + fw, by + bar_h), radius=bar_h // 2, fill=fill_c)

  def _cached_base(self, key: str, theme: str, builder: Any) -> Image.Image:
    cache_key = (key, theme)
    cached = self._bg_cache.get(cache_key)
    if cached is not None:
      return cached.copy()
    pal = self._palette(theme)
    im = builder(pal, theme)
    self._bg_cache[cache_key] = im
    return im.copy()

  # ------------------------------------------------------------------
  # Base layout builders (cached 1x per theme/variant)
  # ------------------------------------------------------------------
  def _build_p1_base(self, pal: dict[str, str], theme: str) -> Image.Image:
    im = self._make_p1_backdrop(theme, pal)
    # Architectural showroom pedestal glow rings behind the top-down EV4 chassis (2x SSAA, 0ms per-frame!)
    ped_w, ped_h = 200, 280
    ped_2x = Image.new("RGBA", (ped_w * 2, ped_h * 2), (0, 0, 0, 0))
    db = ImageDraw.Draw(ped_2x, "RGBA")
    cx_p, cy_p = ped_w, ped_h
    if theme == "dark":
      db.ellipse((cx_p - 172, cy_p - 252, cx_p + 172, cy_p + 252), fill=(24, 38, 60, 44), outline=(56, 189, 248, 34), width=2)
      db.ellipse((cx_p - 128, cy_p - 204, cx_p + 128, cy_p + 204), fill=(36, 56, 84, 38), outline=(148, 163, 184, 26), width=2)
    else:
      db.ellipse((cx_p - 172, cy_p - 252, cx_p + 172, cy_p + 252), fill=(219, 230, 245, 76), outline=(148, 163, 184, 58), width=2)
      db.ellipse((cx_p - 128, cy_p - 204, cx_p + 128, cy_p + 204), fill=(235, 242, 250, 96), outline=(148, 163, 184, 42), width=2)
    ped_aa = ped_2x.reduce(2)
    im.paste(ped_aa, (1562 - ped_w // 2, 160 - ped_h // 2), ped_aa)
    ev4_top = self._sprite(("ev4_top", theme), lambda: self._make_ev4_topdown_sprite(theme))
    im.paste(ev4_top, (1562 - ev4_top.width // 2, 158 - ev4_top.height // 2), ev4_top)
    return im

  def _build_p2_steer_base(self, pal: dict[str, str], theme: str, *, compact: bool = False) -> Image.Image:
    im = self._make_panel_backdrop(theme)
    d = ImageDraw.Draw(im)
    top = 60 if compact else 10
    bot = 454
    for box in ((14, top, 846, bot), (860, top, 1906, bot)):
      d.rounded_rectangle(box, radius=16, fill=pal["card"], outline=pal["border"], width=2)

    # Left panel: Dedicated Lateral / Steering Tuning
    self._text(d, (32, top + (8 if compact else 12)), "조향 튜닝 (횡방향)", fill=pal["text"], size=28 if compact else 31, bold=True)
    y_des = top + (48 if compact else 60)
    y_act = top + (98 if compact else 118)
    y_drv = top + (152 if compact else 178)
    y_out = top + (236 if compact else 274)
    y_chip = top + (298 if compact else 348)
    bar_off = 28 if compact else 32
    bar_h = 14 if compact else 16
    drv_off = 32 if compact else 36
    drv_h = 22 if compact else 24
    chip_h = 84 if compact else 92
    lbl_sz = 21 if compact else 24

    for sy, slbl in ((y_des, "목표 조향각 (desired)"), (y_act, "실제 조향각 (actual)"), (y_out, "조향 출력 / 최대 권한")):
      self._text(d, (32, sy - 2), slbl, fill=pal["sub"], size=lbl_sz, bold=True)
      d.rounded_rectangle((32, sy + bar_off, 828, sy + bar_off + bar_h), radius=bar_h // 2, fill=pal["track"])
    self._text(d, (32, y_drv - 2), "운전자 개입 토크 (직접 조향 여유)", fill=pal["sub"], size=lbl_sz, bold=True)
    d.rounded_rectangle((32, y_drv + drv_off, 828, y_drv + drv_off + drv_h), radius=drv_h // 2, fill=pal["track"])

    for idx, klbl in enumerate(("중앙보정", "경로강도", "학습 조향비", "회피 / 직진")):
      cx = 32 + idx * 201
      d.rounded_rectangle((cx, y_chip, cx + 193, y_chip + chip_h), radius=12, fill=pal["card2"], outline=pal["border"], width=1)
      self._text(d, (cx + 96, y_chip + (20 if compact else 22)), klbl, fill=pal["sub"], size=18 if compact else 20, bold=True, anchor="mm")

    # Right panel: Giant Full-Height 10s Steering Waveform
    self._text(d, (880, top + (8 if compact else 12)), "조향 추종 파형 (10초)", fill=pal["text"], size=27 if compact else 30, bold=True)
    c_y0 = top + (50 if compact else 60)
    c_y1 = bot - 66
    d.rounded_rectangle((880, c_y0, 1886, c_y1), radius=14, fill=pal["card2"], outline=pal["border"], width=1)
    for k in (0.24, 0.54, 0.84):
      gy = int(c_y0 + (c_y1 - c_y0) * k)
      d.line((948, gy, 1872, gy), fill=pal["sub"] if k == 0.54 else pal["border"], width=2 if k == 0.54 else 1)
    d.rounded_rectangle((880, bot - 54, 1886, bot - 10), radius=11, fill=pal["card2"], outline=pal["border"], width=1)
    return im

  def _build_p3_accel_base(self, pal: dict[str, str], theme: str, *, compact: bool = False) -> Image.Image:
    im = self._make_panel_backdrop(theme)
    d = ImageDraw.Draw(im)
    top = 60 if compact else 10
    bot = 454
    for box in ((14, top, 886, bot), (900, top, 1906, bot)):
      d.rounded_rectangle(box, radius=16, fill=pal["card"], outline=pal["border"], width=2)

    # Left panel: Dedicated Longitudinal (SCC) Settings vs Actual
    self._text(d, (32, top + (8 if compact else 12)), "가감속 튜닝 (SCC)", fill=pal["text"], size=28 if compact else 31, bold=True)
    scc_labels = ("정차 거리", "차간 거리", "정차 감속률", "커브 감속", "응답지연 / 제동")
    row_y0 = top + (50 if compact else 60)
    row_step = 56 if compact else 65
    row_h = 50 if compact else 58
    for idx, slbl in enumerate(scc_labels):
      ry = row_y0 + idx * row_step
      d.rounded_rectangle((32, ry, 868, ry + row_h), radius=12, fill=pal["card2"], outline=pal["border"], width=1)
      self._text(d, (48, ry + row_h // 2), slbl, fill=pal["sub"], size=21 if compact else 24, bold=True, anchor="lm")

    # Right panel: Giant Full-Height 10s Accel/Decel Waveform
    self._text(d, (920, top + (8 if compact else 12)), "가감속 파형 (10초)", fill=pal["text"], size=27 if compact else 30, bold=True)
    c_y0 = top + (50 if compact else 60)
    c_y1 = bot - 66
    d.rounded_rectangle((920, c_y0, 1886, c_y1), radius=14, fill=pal["card2"], outline=pal["border"], width=1)
    for k in (0.24, 0.54, 0.84):
      gy = int(c_y0 + (c_y1 - c_y0) * k)
      d.line((992, gy, 1872, gy), fill=pal["sub"] if k == 0.54 else pal["border"], width=2 if k == 0.54 else 1)
    d.rounded_rectangle((920, bot - 54, 1886, bot - 10), radius=11, fill=pal["card2"], outline=pal["border"], width=1)
    return im

  def _build_p4_report_base(self, pal: dict[str, str], theme: str, *, compact: bool = False) -> Image.Image:
    im = self._make_panel_backdrop(theme)
    d = ImageDraw.Draw(im)
    top = 60 if compact else 10
    bot = 454
    for box in ((14, top, 574, bot), (588, top, 1274, bot), (1288, top, 1906, bot)):
      d.rounded_rectangle(box, radius=16, fill=pal["card"], outline=pal["border"], width=2)

    self._text(d, (32, top + 10), "주행 리포트", fill=pal["text"], size=26 if compact else 28, bold=True)
    kpi_y0 = top + (74 if compact else 82)
    kpi_h = 144 if compact else 166
    kpi_gap = 12 if compact else 16
    for idx, klbl in enumerate(("주행 시간", "주행 거리", "오토파일럿", "운전자 개입")):
      kx = 30 + (idx % 2) * 268
      ky = kpi_y0 + (idx // 2) * (kpi_h + kpi_gap)
      d.rounded_rectangle((kx, ky, kx + 256, ky + kpi_h), radius=12, fill=pal["card2"], outline=pal["border"], width=1)
      self._text(d, (kx + 16, ky + 12), klbl, fill=pal["sub"], size=19 if compact else 21, bold=True)

    self._text(d, (606, top + 10), "속도대별 조향 품질 & 종방향", fill=pal["text"], size=25 if compact else 27, bold=True)
    hdr_y = top + (58 if compact else 64)
    self._text(d, (620, hdr_y), "구간", fill=pal["muted"], size=18, bold=True, anchor="lm")
    self._text(d, (774, hdr_y), "시간", fill=pal["muted"], size=18, bold=True, anchor="lm")
    self._text(d, (926, hdr_y), "각도오차", fill=pal["muted"], size=18, bold=True, anchor="mm")
    self._text(d, (1046, hdr_y), "직진편향", fill=pal["muted"], size=18, bold=True, anchor="mm")
    self._text(d, (1182, hdr_y), "진동/분", fill=pal["muted"], size=18, bold=True, anchor="mm")
    d.line((606, hdr_y + 18, 1256, hdr_y + 18), fill=pal["border"], width=1)

    hw_y0 = bot - (86 if compact else 92)
    d.rounded_rectangle((606, hw_y0, 1256, bot - 12), radius=11, fill=pal["card2"], outline=pal["border"], width=1)

    self._text(d, (1306, top + 10), "AI 튜닝 진단 힌트", fill=pal["text"], size=25 if compact else 27, bold=True)
    d.rounded_rectangle((1304, bot - 54, 1890, bot - 12), radius=10, fill=pal["accent_soft"], outline=pal["accent"], width=1)
    self._text(d, (1320, bot - 33), "시동 OFF 시 3.5KB 요약 JSON 자동 저장", fill=pal["accent"], size=19, bold=True, anchor="lm")
    return im

  def _build_p5_battery_base(self, pal: dict[str, str], theme: str, *, compact: bool = False) -> Image.Image:
    im = self._make_panel_backdrop(theme)
    d = ImageDraw.Draw(im)
    top = 60 if compact else 10
    bot = 454
    for box in ((14, top, 616, bot), (630, top, 1360, bot), (1374, top, 1906, bot)):
      d.rounded_rectangle(box, radius=16, fill=pal["card"], outline=pal["border"], width=2)

    # Left panel: EV4 HV SOC, voltage/current, efficiency, temps & 12V
    self._text(d, (32, top + 8), "EV4 고전압 배터리", fill=pal["text"], size=27 if compact else 30, bold=True)
    tile_y0 = top + (194 if compact else 224)
    tile_h = (bot - 14 - tile_y0 - 12) // 2
    tile_w = 274
    for idx, tlbl in enumerate(("팩 전압 · 전류 · 모터", "총 동작시간 · 충전횟수", "모듈별 온도", "누적 충·방전 · 12V")):
      tx = 32 + (idx % 2) * (tile_w + 16)
      ty = tile_y0 + (idx // 2) * (tile_h + 12)
      d.rounded_rectangle((tx, ty, tx + tile_w, ty + tile_h), radius=12, fill=pal["card2"], outline=pal["border"], width=1)
      self._text(d, (tx + 14, ty + 8), tlbl, fill=pal["muted"], size=16 if compact else 18, bold=True)

    # Middle panel: Live power kW & 30s waveform
    self._text(d, (650, top + 8), "실시간 입출력 전력 (kW)", fill=pal["text"], size=27 if compact else 30, bold=True)
    c_y0 = top + (98 if compact else 112)
    c_y1 = bot - 58
    d.rounded_rectangle((650, c_y0, 1340, c_y1), radius=14, fill=pal["card2"], outline=pal["border"], width=1)
    for k in (0.20, 0.50, 0.80):
      gy = int(c_y0 + (c_y1 - c_y0) * k)
      d.line((714, gy, 1326, gy), fill=pal["sub"] if k == 0.50 else pal["border"], width=2 if k == 0.50 else 1)
    d.rounded_rectangle((650, bot - 48, 1340, bot - 12), radius=10, fill=pal["card2"], outline=pal["border"], width=1)

    # Right panel: 93-cell voltage balance & delta mV
    self._text(d, (1394, top + 8), "셀 전압 밸런스 (93S)", fill=pal["text"], size=26 if compact else 28, bold=True)
    d.rounded_rectangle((1394, top + (116 if compact else 128), 1886, bot - 58), radius=14, fill=pal["card2"], outline=pal["border"], width=1)
    d.rounded_rectangle((1394, bot - 48, 1886, bot - 12), radius=10, fill=pal["card2"], outline=pal["border"], width=1)
    return im

  def _build_p6_cells_base(
    self,
    pal: dict[str, str],
    theme: str,
    *,
    compact: bool = False,
    grid_mode: str = "52",
  ) -> Image.Image:
    im = self._make_panel_backdrop(theme)
    d = ImageDraw.Draw(im)
    top = 60 if compact else 10
    bot = 454
    for box in ((14, top, 446, bot), (460, top, 1906, bot)):
      d.rounded_rectangle(box, radius=16, fill=pal["card"], outline=pal["border"], width=2)

    # Left panel: Diagnostic Summary & 4-Module Bank Table
    self._text(d, (30, top + (7 if compact else 9)), "EV4 셀 상세 진단", fill=pal["text"], size=26 if compact else 29, bold=True)

    kpi_y0 = top + (60 if compact else 68)
    kpi_h = 68 if compact else 82
    kpi_w = 128
    for idx, klbl in enumerate(("최고 MAX", "최저 MIN", "편차 ΔV")):
      kx = 30 + idx * (kpi_w + 8)
      d.rounded_rectangle((kx, kpi_y0, kx + kpi_w, kpi_y0 + kpi_h), radius=11, fill=pal["card2"], outline=pal["border"], width=1)
      self._text(d, (kx + kpi_w // 2, kpi_y0 + (12 if compact else 14)), klbl, fill=pal["muted"], size=15 if compact else 16, bold=True, anchor="mm")

    tbl_y0 = kpi_y0 + kpi_h + (8 if compact else 10)
    tbl_y1 = bot - (48 if compact else 52)
    d.rounded_rectangle((30, tbl_y0, 430, tbl_y1), radius=12, fill=pal["card2"], outline=pal["border"], width=1)
    hdr_y = tbl_y0 + (15 if compact else 17)
    self._text(d, (42, hdr_y), "모듈", fill=pal["muted"], size=15, bold=True, anchor="lm")
    self._text(d, (106, hdr_y), "셀 구간", fill=pal["muted"], size=15, bold=True, anchor="lm")
    self._text(d, (238, hdr_y), "평균", fill=pal["muted"], size=15, bold=True, anchor="mm")
    self._text(d, (324, hdr_y), "편차", fill=pal["muted"], size=15, bold=True, anchor="mm")
    self._text(d, (418, hdr_y), "온도", fill=pal["muted"], size=15, bold=True, anchor="rm")
    d.line((38, tbl_y0 + (28 if compact else 32), 422, tbl_y0 + (28 if compact else 32)), fill=pal["border"], width=1)

    d.rounded_rectangle((30, bot - (42 if compact else 44), 430, bot - 10), radius=10, fill=pal["card2"], outline=pal["border"], width=1)

    # Right panel: Title + color legend (right-aligned)
    r_title = (
      "개별 셀 전압 매트릭스 · 4모듈 52셀 (V · 평균대비 mV)"
      if grid_mode != "93"
      else f"개별 셀 전압 매트릭스 · {EV4_CELL_COUNT}S 전체 (V · 평균대비 mV)"
    )
    self._text(d, (478, top + (8 if compact else 9)), r_title, fill=pal["text"], size=24 if compact else 27, bold=True)

    leg_y = top + (24 if compact else 26)
    legends = (
      ("주의 >20mV", pal["red"]),
      ("최저", pal["amber"]),
      ("정상", pal["green"]),
      ("최고", pal["accent"]),
    )
    lx = 1888
    for ltxt, lcol in legends:
      fo_l, _ = self._smart_font(ltxt, 18, bold=True)
      tw = d.textbbox((0, 0), ltxt, font=fo_l)[2]
      self._text(d, (lx, leg_y), ltxt, fill=pal["sub"], size=18, bold=True, anchor="rm")
      dx = lx - tw - 10
      d.ellipse((dx - 5, leg_y - 5, dx + 5, leg_y + 5), fill=lcol)
      lx = dx - 22

    # Pre-bake neutral cell card frames, #ID labels, and level-bar tracks once per theme/mode
    if grid_mode == "52":
      passive_banks = (("M1", 0, 13), ("M2", 26, 39), ("M3", 52, 65), ("M4", 78, 91))
      grid_x0 = 532
      grid_y0 = top + (48 if compact else 54)
      grid_y1 = bot - 12
      gap_x = 6
      gap_y = 6 if compact else 8
      cw = 99
      ch = (grid_y1 - grid_y0 - 3 * gap_y) // 4
      id_sz = 14 if compact else 16
      bar_h = 5 if compact else 6
      fo_id = self._font(id_sz, bold=True, kind="mono")
      for r_idx, (b_name, s_i, e_i) in enumerate(passive_banks):
        ry0 = grid_y0 + r_idx * (ch + gap_y)
        ry1 = ry0 + ch
        d.rounded_rectangle((474, ry0, 524, ry1), radius=10, fill=pal["card2"], outline=pal["border"], width=1)
        self._text(d, (499, ry0 + int(ch * 0.35)), b_name, fill=pal["accent"], size=20 if compact else 22, bold=True, anchor="mm")
        self._text(d, (499, ry0 + int(ch * 0.70)), f"{s_i + 1:02d}-{e_i:02d}", fill=pal["muted"], size=13 if compact else 14, bold=True, anchor="mm", prefer_mono=True)
        by1 = ry1 - (7 if compact else 8)
        by0 = by1 - bar_h
        for c_idx in range(13):
          cell_i = s_i + c_idx
          cx0 = grid_x0 + c_idx * (cw + gap_x)
          cx1 = cx0 + cw
          d.rounded_rectangle((cx0, ry0, cx1, ry1), radius=10, fill=pal["card2"], outline=pal["border"], width=1)
          d.text((cx0 + 6, ry0 + (12 if compact else 14)), f"#{cell_i + 1:02d}", fill=pal["sub"], font=fo_id, anchor="lm")
          d.rounded_rectangle((cx0 + 8, by0, cx1 - 8, by1), radius=bar_h // 2, fill=pal["track"])
    elif grid_mode == "93":
      cols, rows = 16, 6
      grid_x0 = 481
      grid_y0 = top + (46 if compact else 52)
      grid_y1 = bot - 12
      gap_x = 5
      gap_y = 4 if compact else 5
      cw = 83
      ch = (grid_y1 - grid_y0 - (rows - 1) * gap_y) // rows
      id_sz = 12 if compact else 13
      bar_h = 4
      fo_id = self._font(id_sz, bold=True, kind="mono")
      for cell_i in range(EV4_CELL_COUNT):
        r_idx, c_idx = divmod(cell_i, cols)
        cx0 = grid_x0 + c_idx * (cw + gap_x)
        ry0 = grid_y0 + r_idx * (ch + gap_y)
        cx1 = cx0 + cw
        ry1 = ry0 + ch
        by1 = ry1 - 4
        by0 = by1 - bar_h
        d.rounded_rectangle((cx0, ry0, cx1, ry1), radius=7, fill=pal["card2"], outline=pal["border"], width=1)
        d.text((cx0 + 5, ry0 + (9 if compact else 10)), f"#{cell_i + 1:02d}", fill=pal["sub"], font=fo_id, anchor="lm")
        d.rounded_rectangle((cx0 + 6, by0, cx1 - 6, by1), radius=2, fill=pal["track"])
    return im

  def _build_park_base(self, pal: dict[str, str], theme: str) -> Image.Image:
    im = self._make_panel_backdrop(theme)
    # Soft ambient amber radial wash behind the giant P on dark theme
    p_glow = self._sprite(("park_p_glow", theme), lambda: self._make_park_p_glow(theme))
    im.paste(p_glow, (100 - p_glow.width // 2, 228 - p_glow.height // 2), p_glow)

    d = ImageDraw.Draw(im)
    d.line((184, 102, 184, 360), fill=pal["border"], width=2)
    self._text(d, (208, 128), "주행 요약", fill=pal["text"], size=38, bold=True)
    self._text(d, (210, 182), "TRIP SUMMARY", fill=pal["sub"], size=19, bold=True)

    for idx, (lbl, en_lbl) in enumerate((
      ("주행 시간", "TIME"),
      ("주행 거리", "DIST"),
      ("오토파일럿", "AUTO"),
      ("정차 횟수", "STOPS"),
    )):
      tx = 406 + idx * 182
      d.rounded_rectangle((tx, 98, tx + 168, 364), radius=18, fill=pal["card"], outline=pal["border"], width=2)
      d.line((tx + 20, 100, tx + 148, 100), fill=pal["card_hi"], width=2)
      self._text(d, (tx + 84, 134), en_lbl, fill=pal["muted"], size=15, bold=True, anchor="mm")
      self._text(d, (tx + 84, 160), lbl, fill=pal["sub"], size=18, bold=True, anchor="mm")

    # Hero EV4 Battery Usage Card (x: 1134 .. 1546)
    d.rounded_rectangle((1134, 98, 1546, 364), radius=18, fill=pal["card"], outline=pal["border"], width=2)
    d.line((1158, 100, 1522, 100), fill=pal["card_hi"], width=2)
    self._text(d, (1160, 126), "EV4 BATTERY", fill=pal["muted"], size=15, bold=True, anchor="lm")
    self._text(d, (1160, 152), "배터리 사용 요약", fill=pal["sub"], size=19, bold=True, anchor="lm")

    # Right Health Summary Card (x: 1560 .. 1892)
    d.rounded_rectangle((1560, 98, 1892, 364), radius=18, fill=pal["card"], outline=pal["border"], width=2)
    d.line((1584, 100, 1868, 100), fill=pal["card_hi"], width=2)
    return im

  # ------------------------------------------------------------------
  # Main render entrypoint
  # ------------------------------------------------------------------
  def render(
    self,
    st: HudTelemetryState,
    config: dict[str, Any],
    ntune_all: dict[str, dict[str, float]] | None = None,
    summary_data: dict[str, Any] | None = None,
    *,
    show_park_summary: bool = False,
    camera_frame: Image.Image | None = None,
  ) -> Image.Image:
    self.last_p1_zone_keys = None
    theme_cfg = str(config.get("theme", "auto"))
    theme = self.resolve_theme(theme_cfg, st)
    pal = self._palette(theme)

    if show_park_summary and bool(config.get("auto_park_summary", True)):
      return self._render_park_summary(st, pal, theme, summary_data)

    page = int(config.get("page", 1))
    if page == 2:
      return self._render_page2_steer(st, pal, theme, ntune_all or {})
    if page == 3:
      return self._render_page3_accel(st, pal, theme, ntune_all or {})
    if page == 4:
      return self._render_page4_report(st, pal, theme, summary_data)
    if page == 5:
      return self._render_page5_battery(st, pal, theme)
    if page == 6:
      return self._render_page6_cells(st, pal, theme)

    scc_nt = (ntune_all or {}).get("scc_v3", {})
    com_nt = (ntune_all or {}).get("common", {})
    stock_backup_enabled = float(scc_nt.get("ev4StockAdasisLimit", 1.0)) >= 0.5
    camera_tsr_enabled = float(scc_nt.get("ev4CameraTsrLimit", 1.0)) >= 0.5
    solid_block_enabled = float(com_nt.get("ev4SolidLineBlock", 1.0)) >= 0.5
    auto_theme_mode = theme_cfg not in ("dark", "light")
    tpms_always = bool(config.get("tpms_always", True))
    center_mode = str(config.get("center_mode", "bev")).strip().lower()
    hud_style = str(config.get("hud_style", "ffsd")).strip().lower()
    use_cam_frame = camera_frame if (center_mode == "camera_ar" and camera_frame is not None) else None
    if hud_style == "ffsd" and use_cam_frame is None:
      from openpilot.selfdrive.controls.neokii.turzx_ffsd import render_page1_ffsd
      return render_page1_ffsd(
        self,
        st,
        pal,
        theme,
        stock_backup_enabled=stock_backup_enabled,
        camera_tsr_enabled=camera_tsr_enabled,
        show_telemetry_dock=bool(config.get("ffsd_telemetry_dock", True)),
        tpms_always=tpms_always,
      )
    return self._render_page1(
      st, pal, theme,
      stock_backup_enabled=stock_backup_enabled,
      camera_tsr_enabled=camera_tsr_enabled,
      solid_block_enabled=solid_block_enabled,
      auto_theme_mode=auto_theme_mode,
      tpms_always=tpms_always,
      camera_frame=use_cam_frame,
    )

  def _get_ar_vignette(self, *, tall_top: bool, has_cutin: bool) -> Image.Image:
    key = (bool(tall_top), bool(has_cutin))
    cached = self._ar_vignette_cache.get(key)
    if cached is not None:
      return cached
    ov = Image.new("RGBA", (AR_CAM_WIN_W, AR_CAM_WIN_H), (0, 0, 0, 0))
    od = ImageDraw.Draw(ov)
    for dx in range(26):
      a = int(215 * ((1.0 - dx / 26.0) ** 1.7))
      od.line((dx, 0, dx, AR_CAM_WIN_H), fill=(8, 12, 20, a))
      od.line((AR_CAM_WIN_W - 1 - dx, 0, AR_CAM_WIN_W - 1 - dx, AR_CAM_WIN_H), fill=(8, 12, 20, a))
    top_h = 98 if (tall_top or has_cutin) else 56
    top_a = 185 if (tall_top or has_cutin) else 150
    for dy in range(top_h):
      a = int(top_a * ((1.0 - dy / float(top_h)) ** 1.5))
      od.line((0, dy, AR_CAM_WIN_W, dy), fill=(6, 10, 18, a))
    for dy in range(74):
      a = int(185 * ((1.0 - dy / 74.0) ** 1.5))
      od.line((0, AR_CAM_WIN_H - 1 - dy, AR_CAM_WIN_W, AR_CAM_WIN_H - 1 - dy), fill=(6, 10, 18, a))
    self._ar_vignette_cache[key] = ov
    return ov

  def _make_ar_glass_pill_sprite(
    self,
    w: int,
    h: int,
    radius: int,
    fill_rgba: tuple[int, int, int, int],
    border_rgba: tuple[int, int, int, int],
    border_w: int = 2,
  ) -> Image.Image:
    """2x supersampled anti-aliased frosted-glass pill with subtle top highlight."""
    s = 2
    im = Image.new("RGBA", (w * s, h * s), (0, 0, 0, 0))
    d = ImageDraw.Draw(im)
    bw = max(1, int(border_w)) * s
    r = min(radius * s, (min(w, h) * s) // 2)
    d.rounded_rectangle((bw // 2, bw // 2, w * s - 1 - bw // 2, h * s - 1 - bw // 2),
                        radius=r, fill=fill_rgba, outline=border_rgba, width=bw)
    # Subtle inner specular sheen along top edge
    if h >= 32 and w >= 80:
      ins = max(r // 2, 16)
      d.line((ins, bw + 2, w * s - ins, bw + 2), fill=(255, 255, 255, 42), width=2)
    return im.resize((w, h), Image.Resampling.LANCZOS)

  def _make_ar_turn_chevrons_sprite(self, mode: int) -> Image.Image:
    """2x supersampled neon-glow floating 3D AR directional turn chevron sprite (zero aliasing)."""
    if mode == 3:
      # Roundabout smooth glowing arc + arrowhead
      w, h = 136, 76
      s = 2
      glow = Image.new("RGBA", (w * s, h * s), (0, 0, 0, 0))
      gd = ImageDraw.Draw(glow)
      gd.arc((24, 18, w * s - 24, h * s - 14), start=150, end=382, fill=(56, 189, 248, 220), width=18)
      gd.polygon([(20, 62), (56, 36), (48, 82)], fill=(125, 211, 252, 230))
      glow = glow.filter(ImageFilter.GaussianBlur(radius=6))
      fg = Image.new("RGBA", (w * s, h * s), (0, 0, 0, 0))
      fd = ImageDraw.Draw(fg)
      fd.arc((24, 18, w * s - 24, h * s - 14), start=150, end=382, fill=(125, 211, 252, 240), width=11)
      fd.arc((24, 18, w * s - 24, h * s - 14), start=158, end=374, fill=(224, 242, 254, 210), width=4)
      fd.polygon([(20, 62), (56, 36), (48, 82)], fill=(224, 242, 254, 248))
      return Image.alpha_composite(glow, fg).resize((w, h), Image.Resampling.LANCZOS)

    w, h = 148, 72
    s = 2
    glow = Image.new("RGBA", (w * s, h * s), (0, 0, 0, 0))
    fg = Image.new("RGBA", (w * s, h * s), (0, 0, 0, 0))
    gd = ImageDraw.Draw(glow)
    fd = ImageDraw.Draw(fg)
    is_left = mode in (-1, -2)
    is_fork = mode in (-2, 2)
    # 3 progressively scaled chevrons with smooth alpha falloff
    for k in range(3):
      al_main = 242 - k * 42
      al_core = 230 - k * 45
      al_glow = 155 - k * 35
      sc = 1.0 - k * 0.08
      if is_fork:
        cx = (w * s - 56 - k * 54) if is_left else (56 + k * 54)
        cy = int(h * s * 0.62 - k * 20)
        ang = math.radians(-152 if is_left else -28)
      else:
        cx = (w * s - 56 - k * 56) if is_left else (56 + k * 56)
        cy = int(h * s * 0.50 - k * 4)
        ang = math.radians(180 if is_left else 0)
      ca, sa = math.cos(ang), math.sin(ang)

      def _rot(pts_local: list[tuple[float, float]]) -> list[tuple[float, float]]:
        return [(cx + (px * ca - py * sa) * sc, cy + (px * sa + py * ca) * sc) for px, py in pts_local]

      # Sleek aerodynamic chevron silhouette (thick outer bevel + bright inner spine)
      outer = _rot([(28.0, 0.0), (-14.0, -32.0), (-26.0, -24.0), (4.0, 0.0), (-26.0, 24.0), (-14.0, 32.0)])
      inner = _rot([(20.0, 0.0), (-13.0, -24.0), (-18.0, -20.0), (7.0, 0.0), (-18.0, 20.0), (-13.0, 24.0)])
      gd.polygon(outer, fill=(236, 72, 153, al_glow))
      fd.polygon(outer, fill=(244, 114, 182, al_main))
      fd.polygon(inner, fill=(255, 241, 248, al_core))
    glow = glow.filter(ImageFilter.GaussianBlur(radius=6))
    return Image.alpha_composite(glow, fg).resize((w, h), Image.Resampling.LANCZOS)

  def _render_page1_camera_ar_center(
    self,
    im: Image.Image,
    st: HudTelemetryState,
    pal: dict[str, str],
    theme: str,
    camera_frame: Image.Image,
    *,
    lane_badge: str,
    eff_left_blinker: bool,
    eff_right_blinker: bool,
  ) -> None:
    """Render real-time narrow road camera + calibrated 3D->2D AR overlays into Page 1 center stage (x: 540..1380)."""
    cw, ch = AR_CAM_WIN_W, AR_CAM_WIN_H
    if camera_frame.size != (cw, ch):
      base_cam = camera_frame.resize((cw, ch), Image.Resampling.BILINEAR)
    else:
      base_cam = camera_frame
    if base_cam.mode != "RGB":
      base_cam = base_cam.convert("RGB")
    # Blit opaque camera frame directly onto target RGB im (avoids RGB->RGBA->alpha_composite->RGB roundtrip!)
    im.paste(base_cam, (AR_CAM_WIN_X0, AR_CAM_WIN_Y0))

    ts_visible = st.ts_distance > 0 and (st.ts_red or st.ts_left or st.ts_green)
    tbt_show = bool(st.tbt_active and (st.tbt_label or (st.tbt_dir and st.tbt_dir != "none")))
    has_cutin = bool(st.cutin_active and st.cutin_dist_m > 0.0)
    tall_top = bool(tbt_show or ts_visible or bool(st.atc_hud_badge))

    # Start overlay from cached feathered vignette; UI sprites pasted directly onto opaque im at end
    overlay = self._get_ar_vignette(tall_top=tall_top, has_cutin=has_cutin).copy()
    od = ImageDraw.Draw(overlay)
    ui_overlays: list[tuple[Image.Image, int, int]] = []

    # Calibrated 3D->2D projection matrix (cached per rpy)
    rpy = st.ar_rpy_calib if (isinstance(st.ar_rpy_calib, tuple) and len(st.ar_rpy_calib) == 3) else (0.0, -0.039, 0.009)
    rpy_key = (round(rpy[0], 4), round(rpy[1], 4), round(rpy[2], 4))
    if self._ar_proj_cache is not None and self._ar_proj_cache[0] == rpy_key:
      vfc = self._ar_proj_cache[1]
    else:
      vfc = _ar_view_from_calib_matrix(rpy[0], rpy[1], rpy[2])
      self._ar_proj_cache = (rpy_key, vfc)

    src_w, src_h = st.ar_cam_src_size if (isinstance(st.ar_cam_src_size, tuple) and len(st.ar_cam_src_size) == 2 and st.ar_cam_src_size[0] > 0) else (1344, 760)
    focal = 1141.5 if src_w <= 1400 else (2648.0 * (src_w / 1928.0))
    crop_y0 = src_h * AR_CAM_CROP_Y0_FRAC
    crop_h = max(1.0, src_h - crop_y0)
    cx_src, cy_src = src_w * 0.5, src_h * 0.5
    h_cam = _finite(st.ar_cam_height_m, 1.22)
    r00, r01, r02 = vfc[0]
    r10, r11, r12 = vfc[1]
    r20, r21, r22 = vfc[2]

    def _proj(xs: list[float], ys: list[float], zs: list[float], z_bias: float = 0.0) -> list[tuple[float, float]]:
      out_pts: list[tuple[float, float]] = []
      for x, y, z in zip(xs, ys, zs):
        if x < 1.5 or x > 92.0:
          continue
        zz = z + z_bias
        pz = r20 * x + r21 * y + r22 * zz
        if pz <= 0.8:
          continue
        px = r00 * x + r01 * y + r02 * zz
        py = r10 * x + r11 * y + r12 * zz
        ux = ((cx_src + focal * (px / pz)) / src_w) * cw
        vy = (((cy_src + focal * (py / pz)) - crop_y0) / crop_h) * ch
        if -180.0 <= ux <= cw + 180.0 and -100.0 <= vy <= ch + 100.0:
          out_pts.append((ux, vy))
      return out_pts

    # Tight-bbox 1x road-AR layer with multi-pass soft outer glow (avoids ~35-40ms RGBA BILINEAR resize on SD845)
    aa_cmds: list[tuple[Any, ...]] = []
    bb_x0, bb_y0, bb_x1, bb_y1 = float(cw), float(ch), 0.0, 0.0

    def _track_pts(pts: list[tuple[float, float]]) -> None:
      nonlocal bb_x0, bb_y0, bb_x1, bb_y1
      for px, py in pts:
        if px < bb_x0:
          bb_x0 = px
        if px > bb_x1:
          bb_x1 = px
        if py < bb_y0:
          bb_y0 = py
        if py > bb_y1:
          bb_y1 = py

    # 1) AR lane lines from live modelV2 (Catmull-Rom smoothed + soft glow)
    lane_probs = (st.mv_l2_prob, st.mv_l1_prob, st.mv_r1_prob, st.mv_r2_prob)
    if st.ar_lanes_xyz:
      for li, lcol in ((1, (255, 255, 255)), (2, (255, 255, 255)), (0, (203, 213, 225)), (3, (203, 213, 225))):
        if li >= len(st.ar_lanes_xyz):
          continue
        prob = _finite(lane_probs[li], 0.0)
        if prob < 0.18:
          continue
        lx, ly, lz = st.ar_lanes_xyz[li]
        slx, sly, slz = _ar_catmull_rom_resample(lx, ly, lz, spacing_m=2.0, max_pts=28)
        z_b = h_cam if (slz and abs(slz[0]) < 0.5) else 0.0
        pts = _proj(slx, sly, slz, z_bias=z_b)
        if len(pts) >= 2:
          al = int(min(220, max(55, prob * 220)))
          _track_pts(pts)
          if li in (1, 2):
            aa_cmds.append(("line", pts, (lcol[0], lcol[1], lcol[2], max(30, al // 3)), 6))
            aa_cmds.append(("line", pts, (lcol[0], lcol[1], lcol[2], al), 3))
          else:
            aa_cmds.append(("line", pts, (lcol[0], lcol[1], lcol[2], al), 2))

    # Determine TBT visual guidance mode (left=-1, right=+1, fork_right=2, fork_left=-2, roundabout=3)
    rb_clock = _parse_roundabout_clock(st.tbt_dir, st.tbt_label)
    tbt_turn_mode = 0
    if tbt_show and (st.tbt_dist_m == 0 or st.tbt_dist_m <= 800):
      if st.tbt_dir == "left":
        tbt_turn_mode = -1
      elif st.tbt_dir == "right":
        tbt_turn_mode = 1
      elif st.tbt_dir == "fork_right":
        tbt_turn_mode = 2
      elif st.tbt_dir == "fork_left":
        tbt_turn_mode = -2
      elif _is_roundabout_dir(st.tbt_dir):
        tbt_turn_mode = 3

    # 2) AR Driving Path Carpet (Catmull-Rom smooth + true path-normal width + tangent-aligned chevrons)
    max_x = min(st.lead_d_rel - 1.2, 46.0) if (st.lead_present and 4.0 < st.lead_d_rel < 55.0) else 40.0
    if st.ar_pos_xyz is not None and len(st.ar_pos_xyz[0]) >= 4:
      px_a, py_a, pz_a = st.ar_pos_xyz
      raw_x = [x for x in px_a if 1.6 <= x <= max_x]
      raw_y = [y for x, y in zip(px_a, py_a) if 1.6 <= x <= max_x]
      raw_z = [z for x, z in zip(px_a, pz_a) if 1.6 <= x <= max_x]
    else:
      steps = 12
      raw_x = [2.6 + (max_x - 2.6) * (i / float(steps - 1)) for i in range(steps)]
      curv_c = _finite(st.curvature if abs(st.curvature) > 1e-5 else st.desired_curvature, 0.0)
      raw_y = [-0.5 * curv_c * x * x for x in raw_x]
      raw_z = [0.0] * steps

    if tbt_turn_mode == 2:
      raw_y = [y + (0.0 if x < 16.0 else ((x - 16.0) / 26.0) ** 1.6 * 2.6) for x, y in zip(raw_x, raw_y)]
    elif tbt_turn_mode == -2:
      raw_y = [y - (0.0 if x < 16.0 else ((x - 16.0) / 26.0) ** 1.6 * 2.6) for x, y in zip(raw_x, raw_y)]

    use_x, use_y, use_z = _ar_catmull_rom_resample(raw_x, raw_y, raw_z, spacing_m=1.25, max_pts=36)

    if has_cutin:
      r_rgb, e_rgb, ch_rgb = (244, 67, 102), (252, 165, 165), (254, 226, 226)
      base_al, edge_al = 82, 225
    elif tbt_turn_mode in (-2, -1, 1, 2):
      r_rgb, e_rgb, ch_rgb = (236, 72, 153), (249, 168, 212), (255, 241, 248)
      base_al, edge_al = 84, 232
    elif tbt_turn_mode == 3:
      r_rgb, e_rgb, ch_rgb = (56, 189, 248), (125, 211, 252), (224, 242, 254)
      base_al, edge_al = 84, 230
    elif st.lat_active:
      r_rgb, e_rgb, ch_rgb = (24, 220, 150), (56, 240, 195), (209, 250, 229)
      base_al, edge_al = 84, 220
    else:
      r_rgb, e_rgb, ch_rgb = (148, 163, 184), (203, 213, 225), (226, 232, 240)
      base_al, edge_al = 52, 130

    m_p = len(use_x)
    if m_p >= 2:
      s_arc: list[float] = [0.0]
      for i in range(1, m_p):
        s_arc.append(s_arc[-1] + math.hypot(use_x[i] - use_x[i - 1], use_y[i] - use_y[i - 1]))
      total_s = max(1e-3, s_arc[-1])

      tans: list[tuple[float, float]] = []
      norms: list[tuple[float, float]] = []
      lx_3: list[float] = []
      ly_3: list[float] = []
      rx_3: list[float] = []
      ry_3: list[float] = []
      for i in range(m_p):
        i0 = max(0, i - 1)
        i1 = min(m_p - 1, i + 1)
        dx = use_x[i1] - use_x[i0]
        dy = use_y[i1] - use_y[i0]
        mag = math.hypot(dx, dy)
        tx, ty = (dx / mag, dy / mag) if mag > 1e-4 else (1.0, 0.0)
        nx, ny = -ty, tx
        tans.append((tx, ty))
        norms.append((nx, ny))
        frac = s_arc[i] / total_s
        hw_m = 0.78 - 0.14 * (frac * frac)
        lx_3.append(use_x[i] - nx * hw_m)
        ly_3.append(use_y[i] - ny * hw_m)
        rx_3.append(use_x[i] + nx * hw_m)
        ry_3.append(use_y[i] + ny * hw_m)

      pair_l: list[tuple[float, float]] = []
      pair_r: list[tuple[float, float]] = []
      for i in range(m_p):
        pl = _proj([lx_3[i]], [ly_3[i]], [use_z[i]], z_bias=h_cam)
        pr = _proj([rx_3[i]], [ry_3[i]], [use_z[i]], z_bias=h_cam)
        if pl and pr:
          pair_l.append(pl[0])
          pair_r.append(pr[0])

      if len(pair_l) >= 2:
        _track_pts(pair_l)
        _track_pts(pair_r)
        n_q = len(pair_l) - 1
        # Batch uniform-alpha near ribbon edges (f_q < 0.60) into single polylines instead of ~60 2-pt line() calls
        solid_end = 0
        for qi in range(n_q):
          f_q = qi / float(max(1, n_q))
          if f_q < 0.60:
            solid_end = qi + 1
            qa = base_al
          else:
            fade = max(0.18, 1.0 - ((f_q - 0.60) / 0.40) * 0.82)
            qa = int(round(base_al * fade))
          aa_cmds.append(("poly", [pair_l[qi], pair_l[qi + 1], pair_r[qi + 1], pair_r[qi]], (r_rgb[0], r_rgb[1], r_rgb[2], qa)))
        if solid_end >= 1:
          pl_s = pair_l[: solid_end + 1]
          pr_s = pair_r[: solid_end + 1]
          aa_cmds.append(("line", pl_s, (e_rgb[0], e_rgb[1], e_rgb[2], max(16, edge_al // 3)), 6))
          aa_cmds.append(("line", pr_s, (e_rgb[0], e_rgb[1], e_rgb[2], max(16, edge_al // 3)), 6))
          aa_cmds.append(("line", pl_s, (e_rgb[0], e_rgb[1], e_rgb[2], edge_al), 3))
          aa_cmds.append(("line", pr_s, (e_rgb[0], e_rgb[1], e_rgb[2], edge_al), 3))
        for qi in range(solid_end, n_q):
          f_q = qi / float(max(1, n_q))
          fade = max(0.18, 1.0 - ((f_q - 0.60) / 0.40) * 0.82)
          ea = int(round(edge_al * fade))
          aa_cmds.append(("line", [pair_l[qi], pair_l[qi + 1]], (e_rgb[0], e_rgb[1], e_rgb[2], max(16, ea // 3)), 6))
          aa_cmds.append(("line", [pair_r[qi], pair_r[qi + 1]], (e_rgb[0], e_rgb[1], e_rgb[2], max(16, ea // 3)), 6))
          aa_cmds.append(("line", [pair_l[qi], pair_l[qi + 1]], (e_rgb[0], e_rgb[1], e_rgb[2], ea), 3))
          aa_cmds.append(("line", [pair_r[qi], pair_r[qi + 1]], (e_rgb[0], e_rgb[1], e_rgb[2], ea), 3))

        # Tangent-aligned filled asphalt chevrons (strictly inside ribbon with tip clearance margin)
        if tbt_turn_mode != 0 and total_s >= 8.5:
          for ci, s_ch in enumerate((5.8, 10.6, 15.8)):
            if s_ch + 2.8 > total_s:
              continue
            best_i = min(range(m_p), key=lambda ii: abs(s_arc[ii] - s_ch))
            bx_c, by_c, bz_c = use_x[best_i], use_y[best_i], use_z[best_i]
            tx, ty = tans[best_i]
            nx, ny = norms[best_i]
            w_ch = 0.44
            c_pts_3d = [
              (bx_c + tx * 1.40, by_c + ty * 1.40, bz_c),
              (bx_c - tx * 0.10 - nx * w_ch, by_c - ty * 0.10 - ny * w_ch, bz_c),
              (bx_c - tx * 0.60 - nx * w_ch, by_c - ty * 0.60 - ny * w_ch, bz_c),
              (bx_c + tx * 0.65, by_c + ty * 0.65, bz_c),
              (bx_c - tx * 0.60 + nx * w_ch, by_c - ty * 0.60 + ny * w_ch, bz_c),
              (bx_c - tx * 0.10 + nx * w_ch, by_c - ty * 0.10 + ny * w_ch, bz_c),
            ]
            c_proj = _proj([p[0] for p in c_pts_3d], [p[1] for p in c_pts_3d], [p[2] for p in c_pts_3d], z_bias=h_cam)
            if len(c_proj) == 6:
              _track_pts(c_proj)
              al_ch = 215 - ci * 38
              aa_cmds.append(("poly", c_proj, (ch_rgb[0], ch_rgb[1], ch_rgb[2], al_ch)))

    # Draw road-AR primitives directly onto overlay at 1x (zero extra RGBA alloc, zero alpha_composite, zero resize!)
    for cmd in aa_cmds:
      if cmd[0] == "poly":
        od.polygon(cmd[1], fill=cmd[2])
      else:
        pts_l = cmd[1]
        if len(pts_l) >= 3:
          od.line(pts_l, fill=cmd[2], width=cmd[3], joint="curve")
        else:
          od.line(pts_l, fill=cmd[2], width=cmd[3])

    # 2b) Cached 2x Supersampled Neon-Glow Floating 3D AR Directional Turn Chevrons
    if tbt_turn_mode in (-2, -1, 1, 2, 3):
      chev_spr = self._sprite(
        ("ar_turn_chev", tbt_turn_mode),
        lambda tm=tbt_turn_mode: self._make_ar_turn_chevrons_sprite(tm),
      )
      if tbt_turn_mode in (-1, -2):
        cx_sp, cy_sp = 218, 256 if tbt_turn_mode == -1 else 238
      elif tbt_turn_mode in (1, 2):
        cx_sp, cy_sp = cw - 218 - chev_spr.width, 256 if tbt_turn_mode == 1 else 238
      else:
        cx_sp, cy_sp = (cw - chev_spr.width) // 2, 248
      overlay.alpha_composite(chev_spr, (cx_sp, cy_sp))

    # Non-overlap pill placer (reserves top header cleanly)
    top_guard_y = 118 if (tall_top or has_cutin) else 46
    placed_pills: list[tuple[int, int, int, int]] = [(0, 0, cw, top_guard_y)]

    def _place_pill(cx_p: float, y_top: float, pw: int, ph: int) -> tuple[int, int]:
      px0 = int(max(24, min(cw - pw - 24, cx_p - pw / 2.0)))
      py0 = int(max(top_guard_y + 4, min(ch - 92, y_top)))
      for _ in range(6):
        coll = False
        for ox0, oy0, ox1, oy1 in placed_pills:
          if not (px0 + pw + 6 < ox0 or px0 - 6 > ox1 or py0 + ph + 5 < oy0 or py0 - 5 > oy1):
            py0 = max(top_guard_y + 4, oy1 + 6) if oy0 <= top_guard_y else max(top_guard_y + 4, oy0 - ph - 6)
            coll = True
            break
        if not coll:
          break
      placed_pills.append((px0, py0, px0 + pw, py0 + ph))
      return px0, py0

    # 3) Real Adjacent / Passing Side Vehicles (Bus 1 Corner + Front Multi-Radar)
    sv_list = list(st.side_vehicles or ())
    closest_by_side: dict[int, dict[str, Any] | None] = {-1: None, 1: None}
    for sv in sv_list:
      sd = int(sv.get("side", 0))
      if sd in (-1, 1):
        d_sv = _finite(sv.get("d_rel", 0.0), 0.0)
        if closest_by_side[sd] is None or d_sv < _finite(closest_by_side[sd].get("d_rel", 999.0), 999.0):  # type: ignore[union-attr]
          closest_by_side[sd] = sv

    cutin_side_num = -1 if (has_cutin and st.cutin_side == "left") else (1 if (has_cutin and st.cutin_side == "right") else 0)
    for sv in sorted(sv_list, key=lambda item: -_finite(item.get("d_rel", 0.0), 0.0)):
      d_m = _finite(sv.get("d_rel", 0.0), 0.0)
      y_lane = _finite(sv.get("y_lane", 0.0), 0.0)
      v_sv = _finite(sv.get("v_kph", 0.0), 0.0)
      side = int(sv.get("side", 0))
      if side not in (-1, 1) or d_m < 2.2 or d_m > 58.0:
        continue
      x_cam = d_m + AR_RADAR_TO_CAM_X_M
      y_cal = -y_lane
      lp_b = _proj([x_cam], [y_cal], [0.0], z_bias=h_cam)
      lp_t = _proj([x_cam], [y_cal], [-1.62], z_bias=h_cam)
      if not (lp_b and lp_t):
        continue
      bx, by = lp_b[0]
      _tx, ty = lp_t[0]
      if bx < -45.0 or bx > cw + 45.0:
        continue
      lp_l = _proj([x_cam], [y_cal - 0.95], [-0.5], z_bias=h_cam)
      lp_r = _proj([x_cam], [y_cal + 0.95], [-0.5], z_bias=h_cam)
      hw = max(20.0, min(145.0, abs(lp_r[0][0] - lp_l[0][0]) * 0.5)) if (lp_l and lp_r) else 44.0

      is_ci_car = bool(cutin_side_num == side and abs(d_m - st.cutin_dist_m) <= 8.0)
      is_close_fast = (d_m <= 11.0) or (d_m <= 16.0 and v_sv > st.v_kph + 12.0)
      if is_ci_car:
        col_sv, bg_sv, tag_p = (244, 67, 102, 245), (76, 12, 26, 232), "⚠ R"
      elif is_close_fast:
        col_sv, bg_sv, tag_p = (245, 166, 35, 242), (44, 28, 8, 222), "R"
      else:
        col_sv, bg_sv, tag_p = (147, 197, 253, 215), (12, 20, 36, 205), "R"

      x0, x1 = max(12, int(bx - hw)), min(cw - 12, int(bx + hw))
      y0, y1 = max(top_guard_y + 4, int(ty)), min(ch - 64, int(by))
      if x1 - x0 < 16 or y1 - y0 < 14:
        continue
      cl = max(8, min(26, int((x1 - x0) * 0.28)))
      bw = 3 if (is_ci_car or is_close_fast) else 2
      if is_ci_car:
        od.rounded_rectangle((x0, y0, x1, y1), radius=8, fill=(244, 67, 102, 42), outline=col_sv, width=3)
      else:
        for ax, ay, ex1, ey1, ex2, ey2 in (
          (x0, y0, x0 + cl, y0, x0, y0 + cl), (x1, y0, x1 - cl, y0, x1, y0 + cl),
          (x0, y1, x0 + cl, y1, x0, y1 - cl), (x1, y1, x1 - cl, y1, x1, y1 - cl),
        ):
          od.line((ex1, ey1, ax, ay, ex2, ey2), fill=col_sv, width=bw)

      sv_txt = f"{'◀ ' if side < 0 else ''}{tag_p} {d_m:.0f}m · {v_sv:.0f}{' ▶' if side > 0 else ''}"
      f_sv, _ = self._smart_font(sv_txt, 16 if d_m < 28.0 else 14, bold=True)
      tb = od.textbbox((0, 0), sv_txt, font=f_sv)
      pw, ph = (tb[2] - tb[0]) + 28, (27 if d_m < 28.0 else 24)
      px0, py0 = _place_pill((x0 + x1) * 0.5, y0 - ph - 8, pw, ph)
      od.rounded_rectangle((px0, py0, px0 + pw, py0 + ph), radius=10, fill=bg_sv, outline=col_sv, width=2 if (is_ci_car or is_close_fast) else 1)
      od.text((px0 + pw // 2, py0 + ph // 2), sv_txt, fill=(248, 250, 252, 255), font=f_sv, anchor="mm")

      if is_ci_car:
        ax_s = (x1 + 4) if side < 0 else (x0 - 4)
        ay_m = (y0 + y1) // 2 + 12
        ax_e = (cw // 2 - 26) if side < 0 else (cw // 2 + 26)
        od.line((ax_s, ay_m, ax_e, ay_m + 24), fill=(244, 67, 102, 235), width=6)
        dir_x = 1 if side < 0 else -1
        for k in range(3):
          t_a = 0.25 + k * 0.28
          cx_a = int(ax_s + (ax_e - ax_s) * t_a)
          cy_a = int(ay_m + 24 * t_a)
          od.polygon([
            (cx_a + dir_x * 14, cy_a),
            (cx_a - dir_x * 6, cy_a - 12),
            (cx_a - dir_x * 2, cy_a),
            (cx_a - dir_x * 6, cy_a + 12),
          ], fill=(254, 202, 202, 245), outline=(220, 38, 38, 255))

    # 4) Primary Lead Vehicle (Radar R / Vision V)
    if st.lead_present and 3.0 < st.lead_d_rel < 85.0:
      d_m = st.lead_d_rel
      x_cam = d_m + AR_RADAR_TO_CAM_X_M
      y_m = -_finite(st.lead_y_rel, 0.0)
      lp_b = _proj([x_cam], [y_m], [0.0], z_bias=h_cam)
      lp_t = _proj([x_cam], [y_m], [-1.55], z_bias=h_cam)
      if lp_b and lp_t:
        bx, by = lp_b[0]
        _tx, ty = lp_t[0]
        lp_l = _proj([x_cam], [y_m - 0.92], [-0.4], z_bias=h_cam)
        lp_r = _proj([x_cam], [y_m + 0.92], [-0.4], z_bias=h_cam)
        hw = max(22.0, min(115.0, abs(lp_r[0][0] - lp_l[0][0]) * 0.5)) if (lp_l and lp_r) else 44.0
        t_gap = st.time_gap_s if (st.time_gap_s is not None and st.time_gap_s > 0.0) else (d_m / max(st.v_kph / 3.6, 1.0))
        col_l = (244, 67, 102, 240) if t_gap < 0.9 else ((245, 166, 35, 240) if t_gap < 1.4 else (56, 189, 248, 240))
        x0, y0, x1, y1 = int(bx - hw), int(ty), int(bx + hw), int(by)
        cl = max(10, int(hw * 0.32))
        for ax, ay, ex1, ey1, ex2, ey2 in (
          (x0, y0, x0 + cl, y0, x0, y0 + cl), (x1, y0, x1 - cl, y0, x1, y0 + cl),
          (x0, y1, x0 + cl, y1, x0, y1 - cl), (x1, y1, x1 - cl, y1, x1, y1 - cl),
        ):
          od.line((ex1, ey1, ax, ay, ex2, ey2), fill=col_l, width=3)
        src_ch = "R" if st.lead_radar else "V"
        p_txt = f"{src_ch}  {d_m:.0f}m · {st.lead_v_kph:.0f} ({t_gap:.1f}s)" if st.v_kph >= 15.0 else f"{src_ch}  {d_m:.0f}m · {st.lead_v_kph:.0f}"
        f_p, _ = self._smart_font(p_txt, 19, bold=True)
        tb = od.textbbox((0, 0), p_txt, font=f_p)
        pw, ph = (tb[2] - tb[0]) + 28, 32
        px0, py0 = _place_pill(bx, y0 - ph - 10, pw, ph)
        od.rounded_rectangle((px0, py0, px0 + pw, py0 + ph), radius=12, fill=(10, 16, 28, 225), outline=col_l, width=2)
        od.text((px0 + pw // 2, py0 + ph // 2), p_txt, fill=(248, 250, 252, 255), font=f_p, anchor="mm")

    # 5) Left / Right Edge BSD Warning Curtains (cached gradient sprites) + Pills
    bsd_top_y = 96 if (tall_top or has_cutin) else 52
    for side, b_on, blk_on in ((-1, st.left_blindspot, eff_left_blinker), (1, st.right_blindspot, eff_right_blinker)):
      if not b_on:
        continue
      urgent = bool(blk_on or (cutin_side_num == side))
      rgb_b = (244, 67, 102) if urgent else (245, 166, 35)
      bw_g = 40 if urgent else 30
      curt_h = max(20, (ch - 62) - bsd_top_y)
      def _mk_bsd_curtain(_side=side, _urg=urgent, _rgb=rgb_b, _bw=bw_g, _ch=curt_h) -> Image.Image:
        c_im = Image.new("RGBA", (_bw, _ch), (0, 0, 0, 0))
        cd = ImageDraw.Draw(c_im)
        for dx in range(_bw):
          a = int((175 if _urg else 125) * ((1.0 - dx / float(_bw)) ** 1.8))
          x_ln = dx if _side < 0 else (_bw - 1 - dx)
          cd.line((x_ln, 0, x_ln, _ch - 1), fill=(_rgb[0], _rgb[1], _rgb[2], a))
        bx_bar = 0 if _side < 0 else (_bw - 5)
        cd.rectangle((bx_bar, 10, bx_bar + 5, max(12, _ch - 22)), fill=(_rgb[0], _rgb[1], _rgb[2], 245))
        return c_im
      curt_spr = self._sprite(("ar_bsd_curtain", side, urgent, bsd_top_y, curt_h), _mk_bsd_curtain)
      im.paste(curt_spr, (AR_CAM_WIN_X0 + (0 if side < 0 else (cw - bw_g)), AR_CAM_WIN_Y0 + bsd_top_y), curt_spr)
      near_sv = closest_by_side[side]
      near_d = _finite(near_sv.get("d_rel", 0.0), 0.0) if near_sv is not None else 0.0
      if near_sv is not None and 2.0 <= near_d <= 9.5:
        b_txt = f"◀ BSD {near_d:.0f}m" if side < 0 else f"BSD {near_d:.0f}m ▶"
      else:
        b_txt = "◀ BSD 사각지대" if side < 0 else "BSD 사각지대 ▶"
      f_b, _ = self._smart_font(b_txt, 15, bold=True)
      tb_b = od.textbbox((0, 0), b_txt, font=f_b)
      bwp, bhp = (tb_b[2] - tb_b[0]) + 22, 28
      bxp = 12 if side < 0 else (cw - bwp - 12)
      byp = bsd_top_y + 16
      od.rounded_rectangle(
        (bxp, byp, bxp + bwp, byp + bhp), radius=10,
        fill=(82, 14, 28, 228) if urgent else (56, 32, 8, 222),
        outline=(rgb_b[0], rgb_b[1], rgb_b[2], 245), width=2,
      )
      od.text((bxp + bwp // 2, byp + bhp // 2), b_txt, fill=(255, 245, 235, 255), font=f_b, anchor="mm")

    # 6) Top Priority Header: Cut-in Alert > Overhead Navi TBT + C-ITS Traffic Light + ATC Sub-Pill
    if has_cutin:
      ci_urgent = (st.cutin_dist_m <= 12.0) or (st.cutin_stage == "entering") or (0.0 < st.cutin_ttc_s <= 2.5)
      ci_act = "감속" if st.long_active else "주의"
      ci_d = int(round(st.cutin_dist_m))
      if st.cutin_side == "left":
        ci_txt = f"◀◀ 좌측 끼어들기 {ci_d}m · {ci_act}"
      elif st.cutin_side == "right":
        ci_txt = f"우측 끼어들기 {ci_d}m · {ci_act} ▶▶"
      else:
        ci_txt = f"끼어들기 {ci_d}m · {ci_act}"
      f_ci, _ = self._smart_font(ci_txt, 21, bold=True)
      tb_ci = od.textbbox((0, 0), ci_txt, font=f_ci)
      cw_ci = (tb_ci[2] - tb_ci[0]) + 36
      cx_ci = (cw - cw_ci) // 2
      od.rounded_rectangle(
        (cx_ci, 16, cx_ci + cw_ci, 56), radius=15,
        fill=(220, 38, 38, 238) if ci_urgent else (180, 83, 9, 235),
        outline=(254, 202, 202, 255) if ci_urgent else (253, 230, 138, 255), width=2,
      )
      od.text((cw // 2, 36), ci_txt, fill=(255, 255, 255, 255), font=f_ci, anchor="mm")
    else:
      if tbt_show:
        dist_s = f"{st.tbt_dist_m}m" if (0 < st.tbt_dist_m < 1000) else (f"{st.tbt_dist_m / 1000.0:.1f}km" if st.tbt_dist_m >= 1000 else "")
        lbl_s = (st.tbt_label or "")[: (13 if ts_visible else 18)]
        next_s = ""
        if st.tbt_next_dist_m > 0 and st.tbt_next_dir and st.tbt_next_dir != "none":
          nd_map = {"left": "좌회전", "right": "우회전", "fork_left": "좌측 분기", "fork_right": "우측 분기", "uturn": "유턴", "toll": "요금소"}
          nd_lbl = nd_map.get(st.tbt_next_dir, st.tbt_next_dir)
          next_s = f"다음 안내: {st.tbt_next_dist_m}m 후 {nd_lbl}"
        tbt_rb_clk = rb_clock if _is_roundabout_dir(st.tbt_dir) else 0
        tbt_key = (st.tbt_dir, tbt_rb_clk, dist_s, lbl_s, next_s, ts_visible, tbt_turn_mode in (-2, -1, 1, 2))
        if self._ar_tbt_card_cache is not None and self._ar_tbt_card_cache[0] == tbt_key:
          (tbt_x0, tbt_y0), tbt_card = self._ar_tbt_card_cache[1], self._ar_tbt_card_cache[2]
        else:
          f_dist, _ = self._smart_font(dist_s or "0m", 28 if ts_visible else 31, bold=True)
          f_lbl, _ = self._smart_font(lbl_s or "안내", 20 if ts_visible else 22, bold=True)
          f_nx, _ = self._smart_font(next_s or "다음", 14, bold=True)
          dist_w = od.textbbox((0, 0), dist_s, font=f_dist)[2] if dist_s else 0
          row1_w = (dist_w + 12 if dist_s else 0) + (od.textbbox((0, 0), lbl_s, font=f_lbl)[2] if lbl_s else 0)
          row2_w = od.textbbox((0, 0), next_s, font=f_nx)[2] if next_s else 0
          if ts_visible:
            tbt_w = 456
            tbt_x0 = 18
          else:
            raw_w = max(296, min(460, 78 + max(row1_w, row2_w) + 32))
            tbt_w = ((raw_w + 15) // 16) * 16
            tbt_x0 = (cw - tbt_w) // 2
          tbt_y0, tbt_h = 12, 66
          tbt_ac = (244, 114, 182, 200) if tbt_turn_mode in (-2, -1, 1, 2) else (56, 189, 248, 200)
          tbt_bg = self._sprite(
            ("ar_pill", tbt_w, tbt_h, 20, (9, 15, 28, 224), tbt_ac, 2),
            lambda _w=tbt_w, _h=tbt_h, _ac=tbt_ac: self._make_ar_glass_pill_sprite(_w, _h, 20, (9, 15, 28, 224), _ac, 2),
          )
          tbt_card = tbt_bg.copy()
          arr_spr = self._sprite(
            ("tbt_arr_rgba", st.tbt_dir, tbt_rb_clk, "dark", 48),
            lambda td=st.tbt_dir, rc=tbt_rb_clk: self._make_tbt_arrow_sprite(td, "dark", 48, rb_clock=rc).convert("RGBA"),
          )
          tbt_card.alpha_composite(arr_spr, (14, (tbt_h - arr_spr.height) // 2))
          tdr = ImageDraw.Draw(tbt_card)
          tx_cur = 74
          tcy = tbt_h // 2
          if dist_s:
            tdr.text((tx_cur, tcy - (9 if next_s else 0)), dist_s, fill=(56, 240, 195, 255), font=f_dist, anchor="lm")
            tx_cur += dist_w + 12
          if lbl_s:
            tdr.text((tx_cur, tcy - (9 if next_s else 0)), lbl_s, fill=(248, 250, 252, 255), font=f_lbl, anchor="lm")
          if next_s:
            tdr.text((74, tbt_h - 15), next_s, fill=(148, 163, 184, 255), font=f_nx, anchor="lm")
          self._ar_tbt_card_cache = (tbt_key, (tbt_x0, tbt_y0), tbt_card)
        ui_overlays.append((tbt_card, tbt_x0, tbt_y0))

      if ts_visible:
        ts_w, ts_h = 336, 66
        ts_x0, ts_y0 = (486, 12) if tbt_show else ((cw - ts_w) // 2, 12)
        rem_s = max(st.ts_green_s if st.ts_green else 0, st.ts_left_s if st.ts_left else 0, st.ts_red_s if st.ts_red else 0)
        cits_key = (bool(st.ts_red), bool(st.ts_left), bool(st.ts_green), int(rem_s), int(st.ts_distance), bool(tbt_show))
        if self._ar_cits_card_cache is not None and self._ar_cits_card_cache[0] == cits_key:
          (ts_x0, ts_y0), ts_card = self._ar_cits_card_cache[1], self._ar_cits_card_cache[2]
        else:
          ts_bd = (24, 220, 150, 200) if (st.ts_left or st.ts_green) else (244, 67, 102, 200)
          ts_bg = self._sprite(
            ("ar_pill", ts_w, ts_h, 20, (9, 15, 28, 224), ts_bd, 2),
            lambda _w=ts_w, _h=ts_h, _bd=ts_bd: self._make_ar_glass_pill_sprite(_w, _h, 20, (9, 15, 28, 224), _bd, 2),
          )
          ts_card = ts_bg.copy()
          lamp_key = ("ar_cits_lamps", bool(st.ts_red), bool(st.ts_left), bool(st.ts_green))
          def _mk_lamps(_r=bool(st.ts_red), _l=bool(st.ts_left), _g=bool(st.ts_green)) -> Image.Image:
            lw, lh, sc = 122, 40, 2
            gl = Image.new("RGBA", (lw * sc, lh * sc), (0, 0, 0, 0))
            fg = Image.new("RGBA", (lw * sc, lh * sc), (0, 0, 0, 0))
            gdr, fdr = ImageDraw.Draw(gl), ImageDraw.Draw(fg)
            cy2 = lh
            for cx1, on_b, c_on, c_off, is_arr in (
              (20, _r, (244, 67, 102, 255), (45, 20, 28, 220), False),
              (61, _l, (24, 220, 150, 255), (20, 42, 36, 220), True),
              (102, _g, (24, 220, 150, 255), (20, 42, 36, 220), False),
            ):
              cx2 = cx1 * sc
              if on_b:
                gdr.ellipse((cx2 - 34, cy2 - 34, cx2 + 34, cy2 + 34), fill=(c_on[0], c_on[1], c_on[2], 140))
              fdr.ellipse((cx2 - 28, cy2 - 28, cx2 + 28, cy2 + 28), fill=c_on if on_b else c_off, outline=(90, 108, 134, 180), width=2)
              if is_arr:
                ac = (6, 16, 20, 255) if on_b else (100, 116, 139, 195)
                fdr.polygon([(cx2 - 16, cy2), (cx2 - 2, cy2 - 13), (cx2 - 2, cy2 - 5), (cx2 + 15, cy2 - 5),
                             (cx2 + 15, cy2 + 5), (cx2 - 2, cy2 + 5), (cx2 - 2, cy2 + 13)], fill=ac)
            gl = gl.filter(ImageFilter.GaussianBlur(radius=6))
            return Image.alpha_composite(gl, fg).resize((lw, lh), Image.Resampling.LANCZOS)
          lamps_spr = self._sprite(lamp_key, _mk_lamps)
          ts_card.alpha_composite(lamps_spr, (10, (ts_h - lamps_spr.height) // 2))
          cdr = ImageDraw.Draw(ts_card)
          cy_l = ts_h // 2
          ts_title = (f"좌회전 {rem_s}초" if st.ts_left else (f"직진 {rem_s}초" if st.ts_green else f"정지 {rem_s}초")) if rem_s > 0 else ("좌회전" if st.ts_left else ("직진" if st.ts_green else "적색 신호"))
          ts_sub = f"{st.ts_distance}m 앞 교차로"
          f_ts1, _ = self._smart_font(ts_title, 19, bold=True)
          f_ts2, _ = self._smart_font(ts_sub, 14, bold=True)
          cdr.text((140, cy_l - 10), ts_title, fill=(248, 250, 252, 255), font=f_ts1, anchor="lm")
          cdr.text((140, cy_l + 13), ts_sub, fill=(134, 239, 172, 255) if (st.ts_left or st.ts_green) else (252, 165, 165, 255), font=f_ts2, anchor="lm")
          self._ar_cits_card_cache = (cits_key, (ts_x0, ts_y0), ts_card)
        ui_overlays.append((ts_card, ts_x0, ts_y0))

      if st.atc_hud_badge:
        atc_txt = str(st.atc_hud_badge)[:34]
        atc_col = (245, 166, 35) if st.atc_phase == "waiting" else ((244, 114, 182) if tbt_turn_mode in (-2, -1, 1, 2) else (56, 189, 248))
        f_atc, _ = self._smart_font(atc_txt, 15, bold=True)
        tb_a = od.textbbox((0, 0), atc_txt, font=f_atc)
        aw = ((tb_a[2] - tb_a[0]) + 32) // 4 * 4
        ah = 28
        ax0 = (cw - aw) // 2
        ay0 = 84 if (tbt_show or ts_visible) else 14
        atc_bd = (atc_col[0], atc_col[1], atc_col[2], 195)
        atc_bg = self._sprite(
          ("ar_pill", aw, ah, 14, (10, 18, 34, 218), atc_bd, 1),
          lambda _w=aw, _h=ah, _bd=atc_bd: self._make_ar_glass_pill_sprite(_w, _h, 14, (10, 18, 34, 218), _bd, 1),
        )
        overlay.alpha_composite(atc_bg, (ax0, ay0))
        od.text((cw // 2, ay0 + ah // 2), atc_txt, fill=(241, 245, 249, 255), font=f_atc, anchor="mm")
      elif not tbt_show and not ts_visible:
        live_tag = f"LIVE AR · 주변 {len(sv_list)}대" if sv_list else "LIVE 카메라 AR"
        f_lt, _ = self._smart_font(live_tag, 15, bold=True)
        tb_l = od.textbbox((0, 0), live_tag, font=f_lt)
        tw_l = ((tb_l[2] - tb_l[0]) + 36) // 4 * 4
        tx0 = (cw - tw_l) // 2
        lt_bg = self._sprite(
          ("ar_pill", tw_l, 26, 13, (8, 13, 24, 205), (56, 189, 248, 155), 1),
          lambda _w=tw_l: self._make_ar_glass_pill_sprite(_w, 26, 13, (8, 13, 24, 205), (56, 189, 248, 155), 1),
        )
        overlay.alpha_composite(lt_bg, (tx0, 10))
        od.ellipse((tx0 + 11, 18, tx0 + 21, 28), fill=(244, 67, 102, 255))
        od.text((tx0 + 27, 23), live_tag, fill=(224, 242, 254, 255), font=f_lt, anchor="lm")

    # 7) Bottom Floating Glass GAP / Lane / Steer Capsule (cached static base + live steer angle)
    cap_x0, cap_y0, cap_w, cap_h = 76, ch - 56, cw - 152, 46
    cap_x1 = cap_x0 + cap_w
    tbt_src_lbl = (
      "Carrot v2 TBT" if st.tbt_source == "carrotnavi_v2"
      else ("nMirror TBT" if st.tbt_source == "nmirror"
      else ("외부네비 TBT" if st.tbt_source == "carrotlink" else "순정내비 TBT"))
    )
    mid_s = (f"{lane_badge} · {tbt_src_lbl}" if (lane_badge and tbt_show) else (f"{lane_badge} · 카메라 AR" if lane_badge else "실차 카메라 AR"))
    is_tbt_pink = tbt_turn_mode in (-2, -1, 1, 2)
    cap_key = (int(st.gap_bars), mid_s, is_tbt_pink)
    f_cap, _ = self._smart_font("GAP 2 · 차로", 18, bold=True)
    if self._ar_cap_base_cache is not None and self._ar_cap_base_cache[0] == cap_key:
      cap_base = self._ar_cap_base_cache[1]
    else:
      cap_bg = self._sprite(
        ("ar_pill", cap_w, cap_h, 23, (9, 14, 24, 218), (58, 78, 110, 185), 1),
        lambda _w=cap_w, _h=cap_h: self._make_ar_glass_pill_sprite(_w, _h, 23, (9, 14, 24, 218), (58, 78, 110, 185), 1),
      )
      cap_base = cap_bg.copy()
      bdr = ImageDraw.Draw(cap_base)
      bcy = cap_h // 2
      bdr.text((22, bcy), f"GAP {st.gap_bars}", fill=(203, 213, 225, 255), font=f_cap, anchor="lm")
      for gi in range(4):
        gx = 92 + gi * 28
        bdr.rounded_rectangle((gx, bcy - 4, gx + 22, bcy + 4), radius=4, fill=(56, 189, 248, 255) if gi < st.gap_bars else (51, 65, 85, 190))
      mid_col = (249, 168, 212, 255) if is_tbt_pink else (134, 239, 172, 255)
      bdr.text((cap_w // 2, bcy), mid_s, fill=mid_col, font=f_cap, anchor="mm")
      self._ar_cap_base_cache = (cap_key, cap_base)

    # Composite overlay + cached UI cards directly onto opaque RGB target im (zero extra RGBA conversions!)
    im.paste(overlay, (AR_CAM_WIN_X0, AR_CAM_WIN_Y0), overlay)
    for spr_u, ux_u, uy_u in ui_overlays:
      im.paste(spr_u, (AR_CAM_WIN_X0 + ux_u, AR_CAM_WIN_Y0 + uy_u), spr_u)
    im.paste(cap_base, (AR_CAM_WIN_X0 + cap_x0, AR_CAM_WIN_Y0 + cap_y0), cap_base)
    act_ang_s = _finite(st.act_angle_deg, 0.0)
    im_dr = ImageDraw.Draw(im)
    im_dr.text(
      (AR_CAM_WIN_X0 + cap_x1 - 24, AR_CAM_WIN_Y0 + cap_y0 + cap_h // 2),
      f"{act_ang_s:+.1f}°",
      fill=(245, 166, 35) if st.steer_pressed else (241, 245, 249),
      font=f_cap,
      anchor="rm",
    )

  # ------------------------------------------------------------------
  # PAGE 1: Real-time Driving HUD (Borderless 3-Zone Kia EV4 Cluster)
  # ------------------------------------------------------------------
  def _render_page1(
    self,
    st: HudTelemetryState,
    pal: dict[str, str],
    theme: str,
    *,
    stock_backup_enabled: bool = True,
    camera_tsr_enabled: bool = True,
    solid_block_enabled: bool = True,
    auto_theme_mode: bool = False,
    tpms_always: bool = True,
    camera_frame: Image.Image | None = None,
  ) -> Image.Image:
    # Reuse per-theme frame buffer (left_tile + center stage + right_tile overwrite 99.7% -> saves 3.5ms full-frame copy!)
    im = self._p1_frame_buf.get(theme)
    if im is None:
      im = self._cached_base("p1", theme, self._build_p1_base)
      self._p1_frame_buf[theme] = im
    else:
      # Ensure _bg_cache is populated for base_ro lookup below
      if ("p1", theme) not in self._bg_cache:
        self._cached_base("p1", theme, self._build_p1_base)

    # Priority 1: External NDA/HDA (navi_active in 1, 2)
    # Priority 2: Stock EV4 Navi (navi_active == 3, or fallback when NDA is inactive and stock backup is enabled)
    ext_active = st.navi_active in (1, 2)
    use_adasis_backup = (
      st.navi_active == 3 or
      (not ext_active and stock_backup_enabled and (st.adasis_available or st.car_nav_limit_kph > 0))
    )
    if ext_active:
      eff_cam_kph = st.cam_limit_kph
      eff_cam_dist = st.cam_dist_m
      eff_cam_type = st.cam_type
      eff_sec_kph = st.section_limit_kph
      eff_sec_dist = st.section_dist_m
      eff_road_lim = (
        st.road_limit_kph if st.road_limit_kph > 0
        else (
          (st.adasis_speed_limit_kph if st.adasis_speed_limit_kph > 0 else st.car_nav_limit_kph)
          if stock_backup_enabled else 0
        )
      )
    elif use_adasis_backup:
      if st.adasis_cam_kph > 0 and st.adasis_cam_dist_m > 0:
        eff_cam_kph = st.adasis_cam_kph
        eff_cam_dist = st.adasis_cam_dist_m
        if st.adasis_cam_is_rear:
          eff_cam_type = 76 if st.adasis_cam_kind == 1 else 75
        elif st.adasis_cam_kind == 1:
          eff_cam_type = 2
        elif st.adasis_cam_kind == 3:
          eff_cam_type = 7
        else:
          eff_cam_type = 1
      elif st.adasis_bump_dist_m > 0:
        eff_cam_kph = 30
        eff_cam_dist = st.adasis_bump_dist_m
        eff_cam_type = 22
      elif st.cam_limit_kph > 0 and st.cam_dist_m > 0:
        eff_cam_kph = st.cam_limit_kph
        eff_cam_dist = st.cam_dist_m
        eff_cam_type = st.cam_type
      else:
        eff_cam_kph = 0
        eff_cam_dist = 0
        eff_cam_type = 0

      if st.adasis_section_kph > 0 and (st.adasis_section_dist_m > 0 or st.adasis_section_active):
        eff_sec_kph = st.adasis_section_kph
        eff_sec_dist = st.adasis_section_dist_m if st.adasis_section_dist_m > 0 else st.section_dist_m
      else:
        eff_sec_kph = st.section_limit_kph
        eff_sec_dist = st.section_dist_m

      eff_road_lim = (
        st.adasis_speed_limit_kph if st.adasis_speed_limit_kph > 0
        else (st.road_limit_kph if st.road_limit_kph > 0 else st.car_nav_limit_kph)
      )
    else:
      eff_cam_kph = 0
      eff_cam_dist = 0
      eff_cam_type = 0
      eff_sec_kph = st.section_limit_kph
      eff_sec_dist = st.section_dist_m
      eff_road_lim = st.road_limit_kph if st.road_limit_kph > 0 else st.car_nav_limit_kph

    # Priority 3: EV4 Front Camera TSR (0x1FA / 0x162) fallback & school-zone override
    use_tsr_backup = False
    tsr_lim = int(st.tsr_speed_limit_kph) if (camera_tsr_enabled and st.tsr_available) else 0
    if tsr_lim > 0:
      if eff_road_lim <= 0:
        eff_road_lim = tsr_lim
        use_tsr_backup = True
      elif not ext_active and st.tsr_school_zone and tsr_lim <= 30:
        eff_road_lim = tsr_lim
        use_tsr_backup = True
    tsr_aux_tag = st.tsr_aux_label or st.tsr_weather_label if (camera_tsr_enabled and st.tsr_available) else ""
    has_point_cam = (eff_cam_dist > 0) and (eff_cam_kph > 0 or eff_cam_type == 22)
    has_section_cam = eff_sec_kph > 0 and (
      eff_sec_dist > 0
      or (use_adasis_backup and st.adasis_section_active)
      or st.section_target_kph > 0.0
      or st.section_cannot_meet
    )
    eff_sec_avg = st.section_avg_kph if st.section_avg_kph > 0 else st.adasis_section_avg_kph
    ego_lane_cur, ego_lane_tot, real_lanes_l, real_lanes_r, lane_layout_src = st.resolve_lane_layout()
    lane_badge = (
      f"{ego_lane_cur}/{ego_lane_tot}차로" if (ego_lane_tot >= 1 and 1 <= ego_lane_cur <= ego_lane_tot)
      else (st.lane_pos_label or (f"{st.adasis_map_lane_count}차로" if st.adasis_map_lane_count > 0 else ""))
    )

    d = ImageDraw.Draw(im)
    base_ro = self._bg_cache[("p1", theme)]

    # --- LEFT ZONE (x: 0 ~ 526): Dirty-cached tile (mode pills, SET/CURVE, camera/road) + live speed ---
    v_kph_safe = _finite(st.v_kph, 0.0)
    set_kph_safe = _finite(st.set_kph, 0.0)
    spd_int = max(0, int(round(v_kph_safe)))
    is_stop_hold = bool(st.standstill and st.auto_hold)
    is_3digit = spd_int >= 100
    spd_x = 266 if is_3digit else 262
    crv_kph_s = _finite(st.curve_kph, 0.0)
    ad_crv_s = _finite(st.adasis_curve_kph, 0.0)
    atc_crv_s = _finite(st.atc_target_speed_kph, 0.0)
    disp_crv_kph = crv_kph_s if crv_kph_s > 0 else (ad_crv_s if ad_crv_s > 0 else (atc_crv_s if atc_crv_s > 0 else 0.0))
    fsd_punch_on = bool(st.atc_overtake_accel_cap >= 0.5 and st.atc_overtake_stage in ("changing_left", "passing"))
    fsd_gap_on = bool(st.atc_gap_seek_mode in ("yield", "advance") and abs(st.atc_gap_seek_offset_kph) >= 1.0)
    fsd_pass_on = bool(st.atc_pass_through_active)
    fsd_rain_on = ("우천" in (st.atc_odd_degraded_reason or ""))
    fsd_prof_idx = 0 if fsd_rain_on else max(0, min(2, int(st.atc_profile)))
    fsd_prof_lbl = "우천여유" if fsd_rain_on else ("여유" if fsd_prof_idx == 0 else ("빠름" if fsd_prof_idx == 2 else "표준"))
    if fsd_punch_on:
      crv_lbl = "PUNCH"
      cap2_val = f"{st.atc_overtake_accel_cap:.2f}"
      cap2_mode = "punch"
    elif fsd_gap_on:
      crv_lbl = "GAP"
      off_i = int(round(st.atc_gap_seek_offset_kph))
      cap2_val = f"{off_i:+d}"
      cap2_mode = "gap"
    elif fsd_pass_on:
      crv_lbl = "LAUNCH"
      cap2_val = "0.35s"
      cap2_mode = "launch"
    else:
      if crv_kph_s <= 0 and ad_crv_s > 0 and st.adasis_curve_is_ramp:
        crv_lbl = "RAMP"
      elif st.atc_action == "roundabout" and atc_crv_s > 0:
        crv_lbl = "ROTARY"
      elif st.atc_action == "uturn" and atc_crv_s > 0:
        crv_lbl = "UTURN"
      elif st.atc_action == "toll" and atc_crv_s > 0:
        crv_lbl = "TOLL"
      else:
        crv_lbl = "CURVE"
      cap2_val = f"{int(round(disp_crv_kph))}" if disp_crv_kph > 0 else "--"
      cap2_mode = "curve" if disp_crv_kph > 0 else "off"
    cam_dist_txt = _fmt_cam_dist(int(_finite(eff_cam_dist, 0.0))) if has_point_cam else ""
    sec_dist_txt = (_fmt_cam_dist(int(_finite(eff_sec_dist, 0.0))) if eff_sec_dist > 0 else "단속중") if has_section_cam else ""
    sec_t_txt = _fmt_sec_time(int(_finite(st.section_left_s, 0.0))) if has_section_cam else ""
    road_name_s = str(st.road_name or "")
    left_key = (
      theme, st.navi_active, st.is_nda2, use_adasis_backup, use_tsr_backup, tsr_aux_tag, st.tsr_school_zone,
      st.adasis_road_type, st.adasis_toll_active, lane_badge,
      st.is_e2e, int(st.scc_bus), fsd_prof_lbl,
      st.gear or "-", is_3digit, is_stop_hold, st.enabled,
      int(round(set_kph_safe)) if set_kph_safe > 0 else 0,
      cap2_mode, crv_lbl, cap2_val,
      has_point_cam, has_section_cam, int(eff_cam_type), int(eff_cam_kph), cam_dist_txt,
      bool(st.cam_rear_passed), int(eff_sec_kph), sec_dist_txt, int(eff_sec_avg),
      sec_t_txt, int(eff_road_lim), road_name_s[:14],
    )
    if self._p1_left_cache is not None and self._p1_left_cache[0] == left_key:
      left_tile = self._p1_left_cache[1]
    else:
      left_tile = base_ro.crop((0, 0, 528, HUD_H))
      dl = ImageDraw.Draw(left_tile)
      dla = _SSAA2Draw(left_tile, self._ssaa_side_buf, 0, 0, 528, HUD_H)
      # Genesis / Kia EV9 Luxury Smoked-Glass Mode Micro-Badges (2x SSAA jewel LED dot + hairline rim)
      def _lux_chip(cx: int, cy: int, text: str, dot_col: str | None, active_fg: str, rim_col: str) -> int:
        fo_c, _ = self._smart_font(text, 21, bold=True)
        tw_c = dl.textbbox((0, 0), text, font=fo_c)[2]
        dot_pad = 20 if dot_col else 0
        w_c = tw_c + 26 + dot_pad
        h_c = 42
        bg_c = pal["card"] if theme == "dark" else "#FFFFFF"
        dla.rounded_rectangle((cx, cy, cx + w_c, cy + h_c), radius=12, fill=bg_c, outline=rim_col, width=1)
        if theme == "dark":
          dla.line((cx + 12, cy + 1, cx + w_c - 12, cy + 1), fill="#2E3D56", width=1)
        tx_c = cx + 13
        if dot_col:
          dla.ellipse((cx + 12, cy + h_c // 2 - 4, cx + 20, cy + h_c // 2 + 4), fill=dot_col)
          tx_c += 18
        dla.flush()
        self._text(dl, (tx_c, cy + h_c // 2), text, fill=active_fg, size=21, bold=True, anchor="lm")
        return w_c

      x = 34
      if st.navi_active == 1:
        nda_txt = "NDA2" if st.is_nda2 else "NDA"
        nda_dot, nda_fg, nda_bd = "#818CF8", pal["text"], ("#394572" if theme == "dark" else "#C7D2FE")
      elif st.navi_active == 2:
        nda_txt = "HDA2" if st.is_nda2 else "HDA"
        nda_dot, nda_fg, nda_bd = "#818CF8", pal["text"], ("#394572" if theme == "dark" else "#C7D2FE")
      elif use_tsr_backup and not use_adasis_backup:
        nda_txt = "TSR"
        nda_dot, nda_fg, nda_bd = "#2DD4BF", pal["text"], ("#1F4E52" if theme == "dark" else "#99F6E4")
      elif use_adasis_backup:
        nda_txt = "순정내비"
        nda_dot, nda_fg, nda_bd = "#38BDF8", pal["text"], ("#1F4766" if theme == "dark" else "#BAE6FD")
      else:
        nda_txt = "NAVI"
        nda_dot, nda_fg, nda_bd = None, pal["muted"], pal["border"]
      x += _lux_chip(x, 28, nda_txt, nda_dot, nda_fg, nda_bd) + 7

      e2e_dot = pal["green"]
      e2e_bd = "#1B4B3E" if theme == "dark" else "#A7F3D0"
      x += _lux_chip(x, 28, "E2E" if st.is_e2e else "차선인식", e2e_dot, pal["text"], e2e_bd) + 7

      is_scc2 = int(st.scc_bus) == 2
      scc_txt = "SCC2" if is_scc2 else (f"SCC{int(st.scc_bus)}" if int(st.scc_bus) >= 0 else "SCC")
      scc_dot = pal["amber"] if is_scc2 else pal["accent"]
      scc_bd = ("#4F3A1A" if theme == "dark" else "#FDE68A") if is_scc2 else ("#1D4559" if theme == "dark" else "#BAE6FD")
      x += _lux_chip(x, 28, scc_txt, scc_dot, pal["text"], scc_bd) + 7

      # FSD v3 Profile Micro-Chip (여유 / 표준 / 빠름 / 우천여유)
      pf_dot = "#38BDF8" if fsd_prof_idx == 0 else (pal["amber"] if fsd_prof_idx == 2 else pal["green"])
      pf_bd = ("#1F4E66" if theme == "dark" else "#BAE6FD") if fsd_prof_idx == 0 else (("#4F3A1A" if theme == "dark" else "#FDE68A") if fsd_prof_idx == 2 else ("#1B4B3E" if theme == "dark" else "#A7F3D0"))
      if x + 130 <= 516:
        x += _lux_chip(x, 28, fsd_prof_lbl, pf_dot, pal["text"], pf_bd) + 8
      else:
        x += 4

      gear_str = st.gear or "-"
      g_col = pal["green"] if gear_str == "D" else (pal["amber"] if gear_str == "P" else pal["text"])
      if theme == "light":
        dla.rounded_rectangle((x, 28, x + 44, 70), radius=12, fill="#0F172A")
        dla.flush()
        self._text(dl, (x + 22, 49), gear_str, fill="#FFFFFF", size=26, bold=True, anchor="mm")
      else:
        dla.rounded_rectangle((x, 28, x + 44, 70), radius=12, fill=pal["card"], outline="#2A3A54", width=1)
        dla.flush()
        self._text(dl, (x + 22, 49), gear_str, fill=g_col, size=29, bold=True, anchor="mm")

      self._text(dl, (spd_x, 270), "km/h", fill=pal["muted"], size=25, bold=True, anchor="rm")

      if is_stop_hold:
        self._pill(
          dl, 282, 150, "AUTO HOLD",
          pal["green_soft"], pal["green"], pal["green"],
          size=25, pad_x=22, pad_y=9, border_w=2, min_h=54,
        )
        set_txt = f"SET {int(round(set_kph_safe))}" if set_kph_safe > 0 else "대기 중"
        self._text(dl, (286, 228), f"출발 시 자동 재개 · {set_txt}", fill=pal["sub"], size=20, bold=True)
      else:
        cx0, cw = 282, 228
        # Genesis Smoked-Glass SET Capsule with subtle left accent bar & hairline sheen (2x SSAA!)
        set_bd = ("#1F5B48" if theme == "dark" else "#86EFAC") if st.enabled else pal["border"]
        set_bg = ("#0D191A" if theme == "dark" else "#FFFFFF") if st.enabled else pal["card"]
        dla.rounded_rectangle((cx0, 118, cx0 + cw, 184), radius=18, fill=set_bg, outline=set_bd, width=1)
        if theme == "dark":
          dla.line((cx0 + 16, 119, cx0 + cw - 16, 119), fill="#2B4646" if st.enabled else "#263348", width=1)
        if st.enabled:
          dla.rounded_rectangle((cx0 + 1, 132, cx0 + 6, 170), radius=3, fill=pal["green"])

        crv_on = cap2_mode != "off"
        if cap2_mode == "punch":
          crv_accent = pal["amber"]
          crv_bd = pal["amber"]
          crv_bg = "#24160A" if theme == "dark" else "#FFFBEB"
          crv_sheen = "#5A3818"
        elif cap2_mode == "launch":
          crv_accent = pal["green"]
          crv_bd = pal["green"]
          crv_bg = "#0A2920" if theme == "dark" else "#ECFDF5"
          crv_sheen = "#1F5B48"
        elif cap2_mode in ("gap", "curve"):
          crv_accent = pal["accent"]
          crv_bd = "#1F4E66" if theme == "dark" else "#93C5FD"
          crv_bg = "#0D1824" if theme == "dark" else "#FFFFFF"
          crv_sheen = "#2B495E"
        else:
          crv_accent = pal["muted"]
          crv_bd = pal["border"]
          crv_bg = pal["card"] if theme == "dark" else "#F8FAFC"
          crv_sheen = "#222E42"
        dla.rounded_rectangle((cx0, 198, cx0 + cw, 264), radius=18, fill=crv_bg, outline=crv_bd, width=2 if cap2_mode in ("punch", "gap", "launch") else 1)
        if theme == "dark":
          dla.line((cx0 + 16, 199, cx0 + cw - 16, 199), fill=crv_sheen, width=1)
        if crv_on:
          dla.rounded_rectangle((cx0 + 1, 212, cx0 + 6, 250), radius=3, fill=crv_accent)
        dla.flush()

        self._text(dl, (cx0 + 20, 151), "SET", fill=pal["green"] if st.enabled else pal["muted"], size=22, bold=True, anchor="lm")
        set_val = f"{int(round(set_kph_safe))}" if set_kph_safe > 0 else "--"
        self._text(dl, (cx0 + cw - 20, 151), set_val, fill=pal["text"], size=42, bold=True, anchor="rm")
        self._text(dl, (cx0 + 20, 231), crv_lbl, fill=crv_accent if crv_on else pal["muted"], size=21, bold=True, anchor="lm")
        cap2_sz = 32 if cap2_mode in ("punch", "launch") else 40
        self._text(dl, (cx0 + cw - 20, 231), cap2_val, fill=pal["text"] if crv_on else pal["muted"], size=cap2_sz, bold=True, anchor="rm", prefer_mono=(cap2_mode in ("punch", "launch")))

      is_sec_only_cam = bool(has_section_cam and (not has_point_cam or eff_cam_type == 4))
      if has_point_cam and not is_sec_only_cam:
        if eff_cam_type == 22:
          sign = self._sprite(("bump_sign", 84), lambda: self._make_speed_bump_sign(84))
        else:
          sign = self._sprite(("cam_sign", int(eff_cam_kph), 84), lambda: self._make_speed_cam_sign(int(eff_cam_kph), 84))
        left_tile.paste(sign, (36, 334), sign)
        cam_lbl = _camera_type_title(eff_cam_type, False, st.cam_rear_passed)
        arrow_x = 150
        ac = pal["red"] if (eff_cam_type in _REAR_CAMERA_TYPES and st.cam_rear_passed) else pal["amber"]
        dla.line((arrow_x, 412, arrow_x + 22, 390), fill=ac, width=5)
        dla.line((arrow_x + 8, 390, arrow_x + 22, 390), fill=ac, width=5)
        dla.line((arrow_x + 22, 390, arrow_x + 22, 404), fill=ac, width=5)
        dla.flush()
        self._text(dl, (arrow_x + 34, 402), cam_dist_txt, fill=ac, size=50, bold=True, anchor="lm")
        lbl_x = arrow_x
        if eff_cam_type == 4 or eff_cam_type in _REAR_CAMERA_TYPES:
          pw = self._pill(dl, lbl_x, 332, cam_lbl, pal["red_soft"] if st.cam_rear_passed else pal["amber_soft"], ac, ac, size=20, pad_x=11, pad_y=3, radius=8, min_h=34)
          lbl_x += pw + 10
        else:
          self._text(dl, (lbl_x, 350), cam_lbl, fill=pal["sub"], size=21, bold=True, anchor="lm")
          lbl_x += 164
        if has_section_cam and eff_sec_avg > 0:
          avg_c = pal["red"] if eff_sec_avg > eff_sec_kph + 5 else (pal["amber"] if eff_sec_avg > eff_sec_kph else pal["green"])
          self._text(dl, (lbl_x, 350), f"구간 평균 {eff_sec_avg}", fill=avg_c, size=21, bold=True, anchor="lm")
      elif has_section_cam:
        # Dedicated Luxury Smoked-Glass 구간단속 Card (2x SSAA Limit Sign + Status + Gauge!)
        sc_x0, sc_y0, sc_x1, sc_y1 = 36, 326, 512, 444
        is_sec_entering = bool(eff_cam_type == 4 and has_point_cam and eff_sec_avg <= 0 and eff_cam_dist > 0)
        if eff_sec_avg > 0:
          over = eff_sec_avg - eff_sec_kph
          sec_col = pal["red"] if over > 5 else (pal["amber"] if over > 0 else pal["green"])
          sec_status = "평균 초과" if over > 5 else ("주의 근접" if over > 0 else "구간단속 중")
        elif is_sec_entering:
          sec_col = pal["amber"]
          sec_status = "구간 진입 예정"
        else:
          sec_col = pal["amber"]
          sec_status = "구간단속 중"
        sc_bg = pal["card"] if theme == "dark" else "#FFFFFF"
        dla.rounded_rectangle((sc_x0, sc_y0, sc_x1, sc_y1), radius=16, fill=sc_bg, outline=sec_col if (eff_sec_avg > eff_sec_kph) else pal["border"], width=1)
        if theme == "dark":
          dla.line((sc_x0 + 16, sc_y0 + 1, sc_x1 - 16, sc_y0 + 1), fill="#2B3A52", width=1)
        # Left glowing status accent bar (Genesis style)
        dla.rounded_rectangle((sc_x0 + 1, sc_y0 + 16, sc_x0 + 6, sc_y1 - 16), radius=3, fill=sec_col)

        # Compact speed limit sign with "구간" header badge on left of card
        sx_c, sy_c, sr_c = sc_x0 + 52, sc_y0 + 62, 34
        dla.ellipse((sx_c - sr_c, sy_c - sr_c, sx_c + sr_c, sy_c + sr_c), fill="#FFFFFF", outline="#DC2626", width=6)

        # Row 1 dot & Row 2 Live Average-Speed vs Limit Precision Gauge Bar
        ix0, ix1 = sc_x0 + 100, sc_x1 - 16
        dla.ellipse((ix0, sc_y0 + 21, ix0 + 8, sc_y0 + 29), fill=sec_col)
        gx0, gx1, gy0, gy1 = ix0, ix1, sc_y0 + 52, sc_y0 + 60
        gw_s = gx1 - gx0
        lim_pos_frac = 0.78
        lim_x = gx0 + int(round(gw_s * lim_pos_frac))
        dla.rounded_rectangle((gx0, gy0, gx1, gy1), radius=4, fill=pal["track"])
        if eff_sec_avg > 0 and eff_sec_kph > 0:
          ratio_g = min(1.0, max(0.06, (eff_sec_avg / float(eff_sec_kph)) * lim_pos_frac))
          fill_gx = gx0 + max(8, int(round(gw_s * ratio_g)))
          dla.rounded_rectangle((gx0, gy0, fill_gx, gy1), radius=4, fill=sec_col)
        elif is_sec_entering:
          dla.rounded_rectangle((gx0, gy0, gx0 + int(gw_s * 0.28), gy1), radius=4, fill=pal["amber"])
        dla.line((lim_x, gy0 - 3, lim_x, gy1 + 3), fill="#F8FAFC" if theme == "dark" else "#0F172A", width=2)
        dla.flush()

        self._text(dl, (sx_c, sy_c - 4), f"{int(eff_sec_kph)}", fill="#0F172A", size=26 if eff_sec_kph >= 100 else 30, bold=True, anchor="mm")
        self._text(dl, (sx_c, sy_c + 17), "구간", fill="#DC2626", size=12, bold=True, anchor="mm")
        self._text(dl, (ix0 + 14, sc_y0 + 25), sec_status, fill=sec_col, size=19, bold=True, anchor="lm")
        if eff_sec_avg > 0:
          self._text(dl, (ix1, sc_y0 + 25), f"평균 {int(eff_sec_avg)} km/h", fill=sec_col, size=23, bold=True, anchor="rm")
        else:
          self._text(dl, (ix1, sc_y0 + 25), f"제한 {int(eff_sec_kph)} km/h", fill=pal["sub"], size=21, bold=True, anchor="rm")

        # Row 3: Remaining Distance + Remaining Time + Endpoint tag
        dist_disp = cam_dist_txt if is_sec_entering else sec_dist_txt
        self._text(dl, (ix0, sc_y0 + 91), dist_disp, fill=pal["text"], size=36, bold=True, anchor="lm")
        fo_sd, _ = self._smart_font(dist_disp, 36, bold=True)
        sd_w = dl.textbbox((0, 0), dist_disp, font=fo_sd)[2]
        if sec_t_txt and not is_sec_entering:
          self._text(dl, (ix0 + sd_w + 10, sc_y0 + 93), f"· {sec_t_txt}", fill=pal["sub"], size=21, bold=True, anchor="lm")
        end_lbl = "시점까지" if is_sec_entering else "종점까지"
        self._text(dl, (ix1, sc_y0 + 93), end_lbl, fill=pal["muted"], size=16, bold=True, anchor="rm")
      elif eff_cam_kph > 0:
        sign = self._sprite(("cam_sign", int(eff_cam_kph), 84), lambda: self._make_speed_cam_sign(int(eff_cam_kph), 84))
        left_tile.paste(sign, (36, 336), sign)
        self._text(dl, (150, 354), "도로 제한속도", fill=pal["muted"], size=21, bold=True, anchor="lm")
        self._text(dl, (150, 398), f"{eff_cam_kph} km/h", fill=pal["amber"], size=38, bold=True, anchor="lm")
      else:
        if eff_road_lim > 0 and (use_tsr_backup or tsr_aux_tag):
          # Front Camera TSR Sign + Yellow Auxiliary Sub-Sign (2x SSAA!)
          sx, sy, sr = 78, 366, 38
          dla.ellipse((sx - sr, sy - sr, sx + sr, sy + sr), fill="#DC2626")
          dla.ellipse((sx - sr + 8, sy - sr + 8, sx + sr - 8, sy + sr - 8), fill="#FFFFFF")
          if tsr_aux_tag:
            dla.rounded_rectangle((34, 408, 122, 436), radius=6, fill="#FACC15", outline="#CA8A04", width=2)
          dla.flush()
          self._text(dl, (sx, sy - 4), str(eff_road_lim), fill="#0F172A", size=30, bold=True, anchor="mm")
          self._text(dl, (sx, sy + 16), "km/h", fill="#64748B", size=11, bold=True, anchor="mm")
          if tsr_aux_tag:
            self._text(dl, (78, 422), tsr_aux_tag[:5], fill="#0F172A", size=15, bold=True, anchor="mm")
          tx = 136
          if use_tsr_backup:
            self._pill(dl, tx, 330, "전방카메라 TSR", "#0D9488", "#FFFFFF", None, size=17, pad_x=10, pad_y=2, radius=8, min_h=28)
            sub_msg = f"스쿨존 {eff_road_lim} km/h" if st.tsr_school_zone else f"제한속도 {eff_road_lim} km/h"
            self._text(dl, (tx, 382), sub_msg, fill=pal["amber"] if st.tsr_school_zone else pal["text"], size=28, bold=True, anchor="lm")
            if tsr_aux_tag:
              self._text(dl, (tx, 418), f"보조표지: {tsr_aux_tag}", fill=pal["sub"], size=18, bold=True, anchor="lm")
          else:
            rd_type_s = f" · {st.adasis_road_type}" if st.adasis_road_type else ""
            lane_s = f" · {lane_badge}" if lane_badge else ""
            rd_title = (f"도로 제한속도{lane_s}" if road_name_s else ("톨게이트 구간" if st.adasis_toll_active else (f"순정 내비{rd_type_s}{lane_s}" if use_adasis_backup else f"카메라 표지판{lane_s}")))
            rd_txt = road_name_s[:13] if road_name_s else ("오토홀드 정차 중" if is_stop_hold else ("오토파일럿 활성" if st.enabled else "주행 보조 대기"))
            self._text(dl, (tx, 354), rd_title, fill=pal["amber"] if st.adasis_toll_active else pal["muted"], size=19, bold=True, anchor="lm")
            self._text(dl, (tx, 396), rd_txt, fill=pal["green"] if (is_stop_hold or st.enabled) else pal["sub"], size=28, bold=True, anchor="lm")
        else:
          # Unified Smoked-Glass Current Road & Legal Speed-Limit Card (2x SSAA!)
          rc_x0, rc_y0, rc_x1, rc_y1 = 36, 332, 512, 438
          dla.rounded_rectangle((rc_x0, rc_y0, rc_x1, rc_y1), radius=16, fill=pal["card"] if theme == "dark" else "#FFFFFF", outline=pal["border"], width=1)
          if theme == "dark":
            dla.line((rc_x0 + 16, rc_y0 + 1, rc_x1 - 16, rc_y0 + 1), fill="#263348", width=1)
          if eff_road_lim > 0:
            sx_r, sy_r, sr_r = rc_x0 + 50, (rc_y0 + rc_y1) // 2, 34
            dla.ellipse((sx_r - sr_r, sy_r - sr_r, sx_r + sr_r, sy_r + sr_r), fill="#FFFFFF", outline="#DC2626", width=6)
            dla.flush()
            self._text(dl, (sx_r, sy_r - 4), str(eff_road_lim), fill="#0F172A", size=26 if eff_road_lim >= 100 else 30, bold=True, anchor="mm")
            self._text(dl, (sx_r, sy_r + 17), "km/h", fill="#64748B", size=11, bold=True, anchor="mm")
            tx = rc_x0 + 100
          else:
            dla.flush()
            tx = rc_x0 + 20
          rd_type_s = f" · {st.adasis_road_type}" if st.adasis_road_type else ""
          lane_s = f" · {lane_badge}" if lane_badge else ""
          lim_hdr = f"제한속도 {eff_road_lim}" if eff_road_lim > 0 else "현재 도로"
          rd_title = (
            f"{lim_hdr}{lane_s}" if road_name_s
            else ("톨게이트 구간" if st.adasis_toll_active
                  else (f"순정 내비 {lim_hdr}{rd_type_s}{lane_s}" if (use_adasis_backup and (eff_road_lim > 0 or st.adasis_road_type))
                        else (f"{st.adasis_road_type}{lane_s}" if st.adasis_road_type else f"주행 상태{lane_s}")))
          )
          rd_txt = road_name_s[:13] if road_name_s else ("오토홀드 정차 중" if is_stop_hold else ("오토파일럿 활성" if st.enabled else "주행 보조 대기"))
          self._text(dl, (tx, rc_y0 + 30), rd_title, fill=pal["amber"] if st.adasis_toll_active else pal["muted"], size=18, bold=True, anchor="lm")
          self._text(dl, (tx, rc_y0 + 70), rd_txt, fill=pal["text"] if road_name_s else (pal["green"] if (is_stop_hold or st.enabled) else pal["sub"]), size=28, bold=True, anchor="lm")
      self._p1_left_cache = (left_key, left_tile)

    im.paste(left_tile, (0, 0))
    # Live Hero Speed Readout (cached RGBA digit sprite per integer km/h -> 0.15ms vs 4.5ms FreeType render!)
    spd_size = 132 if is_3digit else 156
    spd_txt = f"{spd_int}"
    def _build_spd_spr() -> Image.Image:
      fo_s, sw_s = self._smart_font(spd_txt, spd_size, bold=True)
      bb = d.textbbox((0, 0), spd_txt, font=fo_s, anchor="rm", stroke_width=sw_s)
      pad_s = 6
      w_s = max(1, int(bb[2] - bb[0]) + pad_s * 2)
      h_s = max(1, int(bb[3] - bb[1]) + pad_s * 2)
      sp = Image.new("RGBA", (w_s, h_s), (0, 0, 0, 0))
      dsp = ImageDraw.Draw(sp)
      kw_s: dict[str, Any] = {"fill": pal["text"], "font": fo_s, "anchor": "rm"}
      if sw_s > 0:
        kw_s["stroke_width"] = sw_s
        kw_s["stroke_fill"] = pal["text"]
      dsp.text((w_s - pad_s, -bb[1] + pad_s), spd_txt, **kw_s)
      return (sp, int(bb[1]) - pad_s, pad_s)
    spd_spr, spd_dy, spd_pad = self._sprite(("spd_hero_v1", spd_int, theme, spd_size), _build_spd_spr)
    im.paste(spd_spr, (spd_x - spd_spr.width + spd_pad, 178 + spd_dy), spd_spr)

    # Tesla Highland / EV9 Ultra-Slim 6px Precision Power & Regen Meter Bar (dirty-cached RGBA strip -> 0.06ms steady!)
    bar_x0, bar_x1, bar_y0, bar_y1 = 42, 506, 297, 303
    bar_mid = (bar_x0 + bar_x1) // 2
    bar_half = (bar_x1 - bar_x0) // 2
    kw_live = _finite_or_none(st.batt_power_kw)
    if kw_live is not None:
      pwr_norm = max(-1.0, min(1.0, (kw_live / 130.0) if kw_live >= 0.0 else (kw_live / 85.0)))
    else:
      pwr_norm = max(-1.0, min(1.0, _finite(st.a_ego, 0.0) / 2.6))
    fill_px = max(4, int(round(abs(pwr_norm) * (bar_half - 2)))) if abs(pwr_norm) >= 0.02 else 0
    pwr_sign = (-1 if pwr_norm < 0.0 else 1) if fill_px > 0 else 0
    pwr_hi = bool(pwr_norm > 0.72)
    regen_lit = bool(pwr_norm < -0.05)
    power_lit = bool(pwr_norm > 0.05)
    rpm_live = st.batt_motor_rpm
    rpm_q = (int(round(rpm_live / 10.0)) * 10) if (rpm_live is not None and abs(rpm_live) >= 100) else rpm_live
    pwr_bar_key = (theme, pwr_sign, fill_px, pwr_hi, regen_lit, power_lit, rpm_q)
    pbar_ox, pbar_oy = 38, 274
    if self._p1_pwr_bar_cache is not None and self._p1_pwr_bar_cache[0] == pwr_bar_key:
      pbar_spr = self._p1_pwr_bar_cache[1]
    else:
      pbar_w, pbar_h = 474, 52
      pbar_2x = Image.new("RGBA", (pbar_w * 2, pbar_h * 2), (0, 0, 0, 0))
      dp2 = ImageDraw.Draw(pbar_2x, "RGBA")
      lx0, lx1 = (bar_x0 - pbar_ox) * 2, (bar_x1 - pbar_ox) * 2
      ly0, ly1 = (bar_y0 - pbar_oy) * 2, (bar_y1 - pbar_oy) * 2
      lmid = (bar_mid - pbar_ox) * 2
      track_col = "#151D2B" if theme == "dark" else "#DCE4F0"
      dp2.rounded_rectangle((lx0, ly0, lx1, ly1), radius=6, fill=track_col)
      for qx in (bar_x0 + bar_half // 2, bar_mid + bar_half // 2):
        lqx = (qx - pbar_ox) * 2
        dp2.line((lqx, ly0, lqx, ly1), fill="#263248" if theme == "dark" else "#CBD5E1", width=2)
      if pwr_sign < 0:
        reg_c = "#18DC96" if theme == "dark" else "#059669"
        dp2.rounded_rectangle((lmid - fill_px * 2, ly0, lmid, ly1), radius=6, fill=reg_c)
        dp2.ellipse((lmid - fill_px * 2 - 4, ly0 - 2, lmid - fill_px * 2 + 8, ly1 + 2), fill="#A7F3D0" if theme == "dark" else "#10B981")
      elif pwr_sign > 0:
        pwr_c = ("#F5A623" if pwr_hi else "#38D9F5") if theme == "dark" else ("#D97706" if pwr_hi else "#1D63ED")
        dp2.rounded_rectangle((lmid, ly0, lmid + fill_px * 2, ly1), radius=6, fill=pwr_c)
        dp2.ellipse((lmid + fill_px * 2 - 8, ly0 - 2, lmid + fill_px * 2 + 4, ly1 + 2), fill="#BAE6FD" if theme == "dark" else "#2563EB")
      dp2.line((lmid, ly0 - 6, lmid, ly1 + 6), fill="#94A3B8" if theme == "dark" else "#64748B", width=4)
      pbar_spr = pbar_2x.reduce(2)
      dp1 = ImageDraw.Draw(pbar_spr)
      lbl_col_pr = pal["muted"]
      self._text(dp1, (bar_x0 + 2 - pbar_ox, bar_y0 - 6 - pbar_oy), "REGEN", fill="#18DC96" if regen_lit else lbl_col_pr, size=11, bold=True, anchor="lb")
      self._text(dp1, (bar_x1 - 2 - pbar_ox, bar_y0 - 6 - pbar_oy), "POWER", fill="#38D9F5" if power_lit else lbl_col_pr, size=11, bold=True, anchor="rb")
      if rpm_q is not None:
        if rpm_q < -15:
          rpm_txt = f"R {rpm_q:,} RPM"
          rpm_col = "#F5A623" if theme == "dark" else "#D97706"
        elif rpm_q > 15:
          rpm_txt = f"{rpm_q:,} RPM"
          if regen_lit:
            rpm_col = "#18DC96" if theme == "dark" else "#059669"
          elif rpm_q >= 10000:
            rpm_col = "#F5A623" if theme == "dark" else "#D97706"
          else:
            rpm_col = "#7DD3FC" if theme == "dark" else "#1D4ED8"
        else:
          rpm_txt = "0 RPM"
          rpm_col = lbl_col_pr
        self._text(dp1, (bar_mid - pbar_ox, bar_y1 + 13 - pbar_oy), rpm_txt, fill=rpm_col, size=14, bold=True, anchor="mm", prefer_mono=True)
      self._p1_pwr_bar_cache = (pwr_bar_key, pbar_spr)
    im.paste(pbar_spr, (pbar_ox, pbar_oy), pbar_spr)

    # --- RIGHT ZONE (x: 1392 ~ 1920): Dirty-cached tile (EV4 TPMS, Control Stack, Battery, Metadata) ---
    right_x0 = 1392
    obd_tpms_map: dict[str, dict[str, Any]] = {}
    for w_entry in (getattr(st, "batt_obd_tpms", None) or ()):
      if isinstance(w_entry, dict):
        pos_k = str(w_entry.get("pos") or "").upper()
        if pos_k in ("FL", "FR", "RL", "RR"):
          obd_tpms_map[pos_k] = w_entry

    def _wheel_obd_temp(pos_k: str) -> int | None:
      e = obd_tpms_map.get(pos_k)
      if not e:
        return None
      tv = _finite_or_none(e.get("temp_c"))
      return int(round(tv)) if (tv is not None and -40.0 <= tv <= 120.0) else None

    def _wheel_obd_psi(pos_k: str) -> float:
      e = obd_tpms_map.get(pos_k)
      if not e:
        return 0.0
      pv = _finite_or_none(e.get("psi"))
      return float(pv) if (pv is not None and 0.0 < pv <= 80.0) else 0.0

    tp_fl, tp_fr = _finite(st.tpms_fl, 0.0), _finite(st.tpms_fr, 0.0)
    tp_rl, tp_rr = _finite(st.tpms_rl, 0.0), _finite(st.tpms_rr, 0.0)
    if tp_fl <= 0.0:
      tp_fl = _wheel_obd_psi("FL")
    if tp_fr <= 0.0:
      tp_fr = _wheel_obd_psi("FR")
    if tp_rl <= 0.0:
      tp_rl = _wheel_obd_psi("RL")
    if tp_rr <= 0.0:
      tp_rr = _wheel_obd_psi("RR")
    fl_t, fr_t, rl_t, rr_t = (
      _wheel_obd_temp("FL"),
      _wheel_obd_temp("FR"),
      _wheel_obd_temp("RL"),
      _wheel_obd_temp("RR"),
    )
    tpms_any_enabled = bool(st.tpms_enabled or tp_fl > 0.0 or tp_fr > 0.0 or tp_rl > 0.0 or tp_rr > 0.0)
    tpms_abnormal = bool(
      tpms_any_enabled and (
        any(0.0 < p < 31.0 for p in (tp_fl, tp_fr, tp_rl, tp_rr))
        or any((t is not None and t >= 45) for t in (fl_t, fr_t, rl_t, rr_t))
      )
    )
    show_tpms_readouts = bool(tpms_always or tpms_abnormal)
    hvac_in = _finite_or_none(getattr(st, "batt_obd_hvac_indoor_c", None))
    hvac_out = _finite_or_none(getattr(st, "batt_obd_hvac_outdoor_c", None))
    soc_safe = _finite_or_none(st.batt_soc_pct)
    dte_safe = _finite_or_none(st.batt_dte_km)
    kw_safe = _finite_or_none(st.batt_power_kw)
    temp_safe = _finite(st.max_temp_c, 0.0)
    aux_safe = _finite_or_none(st.aux_12v)
    car_name_s = str(st.car_name or "")
    ip_s = str(st.device_ip or "")
    show_fsd_tile = bool(not st.chassis_epb_active and not st.auto_hold and v_kph_safe >= 3.0 and st.enabled)
    aux_low_lvl = 2 if (aux_safe is not None and 5.0 < aux_safe <= 11.0) else (1 if (aux_safe is not None and 5.0 < aux_safe <= 11.5) else 0)
    right_key = (
      theme, tpms_any_enabled, show_tpms_readouts,
      (int(round(tp_fl)), 0.0 < tp_fl < 31.0) if (tpms_any_enabled and tp_fl > 0) else (0, False),
      (int(round(tp_fr)), 0.0 < tp_fr < 31.0) if (tpms_any_enabled and tp_fr > 0) else (0, False),
      (int(round(tp_rl)), 0.0 < tp_rl < 31.0) if (tpms_any_enabled and tp_rl > 0) else (0, False),
      (int(round(tp_rr)), 0.0 < tp_rr < 31.0) if (tpms_any_enabled and tp_rr > 0) else (0, False),
      fl_t, fr_t, rl_t, rr_t,
      round(hvac_in, 1) if hvac_in is not None else None,
      round(hvac_out, 1) if hvac_out is not None else None,
      bool(st.left_blindspot), bool(st.left_blinker),
      bool(st.right_blindspot), bool(st.right_blinker),
      bool(st.lat_active), bool(st.long_active), bool(st.auto_hold), bool(st.chassis_epb_active),
      show_fsd_tile, fsd_prof_lbl,
      (int(round(soc_safe)), soc_safe <= 15.0, soc_safe < 30.0) if soc_safe is not None else None,
      int(dte_safe) if (dte_safe is not None and dte_safe > 0) else None,
      round(kw_safe, 1) if kw_safe is not None else None,
      ip_s, (int(round(temp_safe)), temp_safe >= 75.0, temp_safe >= 85.0),
      round(aux_safe, 1) if (aux_safe is not None and aux_safe > 5.0) else None, aux_low_lvl,
      car_name_s,
    )
    if self._p1_right_cache is not None and self._p1_right_cache[0] == right_key:
      right_tile = self._p1_right_cache[1]
    else:
      right_tile = base_ro.crop((right_x0, 0, HUD_W, HUD_H))
      dr = ImageDraw.Draw(right_tile)
      dra = _SSAA2Draw(right_tile, self._ssaa_side_buf, 0, 0, HUD_W - right_x0, HUD_H)
      car_cx, car_cy = 1562 - right_x0, 158
      wheels = (
        (car_cx - 47, car_cy - 64, car_cx - 76, tp_fl, fl_t, "rm"),
        (car_cx + 47, car_cy - 64, car_cx + 76, tp_fr, fr_t, "lm"),
        (car_cx - 47, car_cy + 48, car_cx - 76, tp_rl, rl_t, "rm"),
        (car_cx + 47, car_cy + 48, car_cx + 76, tp_rr, rr_t, "lm"),
      )
      for wx, wy, tx, psi, w_temp_c, anc in wheels:
        low = tpms_any_enabled and 0.0 < psi < 31.0
        w_state = "low" if low else ("ok" if tpms_any_enabled else "off")
        wspr = self._sprite(("wheel", w_state, theme), lambda ws=w_state: self._make_wheel_sprite(ws, theme))
        right_tile.paste(wspr, (wx - wspr.width // 2, wy - wspr.height // 2), wspr)
        if not show_tpms_readouts:
          continue
        psi_str = f"{psi:.0f}" if (tpms_any_enabled and psi > 0.0) else "--"
        p_col = pal["red"] if low else pal["text"]
        self._text(dr, (tx, wy - 12), psi_str, fill=p_col, size=42, bold=True, anchor=anc)
        if w_temp_c is not None:
          if low or w_temp_c >= 55:
            t_col = pal["red"]
          elif w_temp_c >= 45:
            t_col = pal["amber"]
          elif w_temp_c <= 5:
            t_col = "#38BDF8"
          else:
            t_col = pal["sub"]
          self._text(dr, (tx, wy + 22), f"PSI {w_temp_c}°C", fill=t_col, size=16, bold=True, anchor=anc)
        else:
          self._text(dr, (tx, wy + 22), "PSI", fill=pal["red"] if low else pal["muted"], size=18, bold=True, anchor=anc)

      for side, b_on, b_blk in ((-1, st.left_blindspot, st.left_blinker), (1, st.right_blindspot, st.right_blinker)):
        if not b_on:
          continue
        b_lvl = "red" if b_blk else "amber"
        mini_wave = self._sprite(
          ("bsd_wave_mini_sm", side, b_lvl, theme),
          lambda s=side, lv=b_lvl: self._make_bsd_wave_sprite(s, lv, theme).resize((44, 50), Image.Resampling.LANCZOS),
        )
        right_tile.paste(mini_wave, (car_cx + side * 62 - mini_wave.width // 2, car_cy + 96 - mini_wave.height // 2), mini_wave)

      tx0, tw, th = 1764 - right_x0, 130, 74
      if st.chassis_epb_active:
        tile3 = ("EPB", "ON", True, pal["red"], "#36121C")
      elif show_fsd_tile:
        fsd_t_col = "#38BDF8" if fsd_prof_idx == 0 else (pal["amber"] if fsd_prof_idx == 2 else pal["accent"])
        fsd_t_bg = "#0C2433" if fsd_prof_idx != 2 else "#2B1B0A"
        tile3 = ("FSD v3", fsd_prof_lbl, True, fsd_t_col, fsd_t_bg)
      else:
        tile3 = ("AUTO", "HOLD", st.auto_hold, pal["accent"], "#0C2433")
      tiles = (
        ("LAT", "ON" if st.lat_active else "OFF", st.lat_active, pal["green"], "#0D2420"),
        ("LONG", "ON" if st.long_active else "OFF", st.long_active, pal["green"], "#0D2420"),
        tile3,
      )
      tile_txt_items: list[tuple[int, str, str, str, str]] = []
      for idx, (t1, t2, active, act_col, act_bg_dark) in enumerate(tiles):
        ty = 30 + idx * 82
        if active:
          t_bg = act_bg_dark if theme == "dark" else "#FFFFFF"
          t_bd = act_col
          t_fg1 = pal["text"] if theme == "dark" else "#0F172A"
          t_fg2 = act_col
        else:
          t_bg = pal["card"] if theme == "dark" else "#F8FAFC"
          t_bd = pal["border"]
          t_fg1 = pal["muted"]
          t_fg2 = pal["muted"]
        dra.rounded_rectangle((tx0, ty, tx0 + tw, ty + th), radius=15, fill=t_bg, outline=t_bd, width=1)
        if theme == "dark":
          dra.line((tx0 + 14, ty + 1, tx0 + tw - 14, ty + 1), fill="#2C4448" if active else "#222D40", width=1)
        if active:
          # Genesis signature vertical glowing indicator bar along left bezel!
          dra.rounded_rectangle((tx0 + 2, ty + 14, tx0 + 7, ty + th - 14), radius=3, fill=act_col)
        tile_txt_items.append((ty, t1, t2, t_fg1, t_fg2))

      # Unified Luxury Smoked-Glass EV Battery & Power Telemetry Tray (2x SSAA, y=298..354)
      tray_x0, tray_y0, tray_x1, tray_y1 = 1418 - right_x0, 298, 1894 - right_x0, 354
      dra.rounded_rectangle((tray_x0, tray_y0, tray_x1, tray_y1), radius=15, fill=pal["card"], outline=pal["border"], width=1)
      if theme == "dark":
        dra.line((tray_x0 + 16, tray_y0 + 1, tray_x1 - 16, tray_y0 + 1), fill="#263348", width=1)
      by_b = (tray_y0 + tray_y1) // 2
      batt_draw_info: tuple[float, str, int, int, str | None, int, str] | None = None
      if soc_safe is not None:
        soc = max(0.0, min(100.0, soc_safe))
        b_col = pal["red"] if soc <= 15.0 else (pal["amber"] if soc < 30.0 else pal["green"])
        rx_cur = tray_x1 - 16
        dte_str: str | None = None
        dte_rx = rx_cur
        if dte_safe is not None and dte_safe > 0:
          dte_str = f"{int(dte_safe)}km"
          fo_dte, _ = self._smart_font(dte_str, 24, bold=True)
          w_dte = dr.textbbox((0, 0), dte_str, font=fo_dte)[2]
          rx_cur -= w_dte + 12
        soc_str = f"{soc:.0f}%"
        fo_soc, _ = self._smart_font(soc_str, 30, bold=True)
        w_soc = dr.textbbox((0, 0), soc_str, font=fo_soc)[2]
        soc_rx = rx_cur
        rx_cur -= w_soc + 10
        bx1 = rx_cur - 4
        bx0 = bx1 - 38
        dra.rounded_rectangle((bx0, by_b - 9, bx1, by_b + 9), radius=4, fill=pal["card2"], outline=b_col, width=2)
        dra.rounded_rectangle((bx1, by_b - 4, bx1 + 4, by_b + 4), radius=1, fill=b_col)
        fill_w = max(2, int(round(30.0 * soc / 100.0)))
        dra.rounded_rectangle((bx0 + 4, by_b - 5, bx0 + 4 + fill_w, by_b + 5), radius=2, fill=b_col)
        batt_draw_info = (soc, b_col, dte_rx, soc_rx, dte_str, bx0, soc_str)
      dra.flush()

      for ty, t1, t2, t_fg1, t_fg2 in tile_txt_items:
        self._text(dr, (tx0 + tw // 2 + 2, ty + 24), t1, fill=t_fg1, size=21, bold=True, anchor="mm")
        self._text(dr, (tx0 + tw // 2 + 2, ty + 51), t2, fill=t_fg2, size=23, bold=True, anchor="mm")

      if batt_draw_info is not None:
        _soc, _b_col, dte_rx, soc_rx, dte_str, _bx0, soc_str = batt_draw_info
        if dte_str is not None:
          self._text(dr, (dte_rx, by_b + 1), dte_str, fill=pal["sub"], size=24, bold=True, anchor="rm")
        self._text(dr, (soc_rx, by_b), soc_str, fill=pal["text"], size=30, bold=True, anchor="rm")
        if kw_safe is not None:
          kw = kw_safe
          kw_txt = f"{kw:+.1f} kW"
          kw_col = pal["green"] if kw < -0.5 else (pal["amber"] if kw >= 40.0 else pal["accent"])
          self._text(dr, (tray_x0 + 16, by_b), kw_txt, fill=kw_col, size=22, bold=True, anchor="lm", prefer_mono=True)
      else:
        self._text(dr, ((tray_x0 + tray_x1) // 2, by_b), "EV4 BATTERY READY", fill=pal["muted"], size=18, bold=True, anchor="mm")

      # Understated Platinum-Slate Device & Vehicle Metadata Footer (with 12V low-voltage warning when <= 11.5V!)
      if hvac_in is not None or hvac_out is not None:
        hvac_parts: list[str] = []
        if hvac_in is not None:
          hvac_parts.append(f"실내 {int(round(hvac_in))}°")
        if hvac_out is not None:
          hvac_parts.append(f"외기 {int(round(hvac_out))}°")
        self._text(dr, (1418 - right_x0, 382), " · ".join(hvac_parts), fill=pal["sub"], size=19, bold=True, anchor="lm")
      ip_txt = ip_s if (ip_s and ip_s != "127.0.0.1") else "Wi-Fi 미연결"
      self._text(dr, (1894 - right_x0, 382), f"IP  {ip_txt}", fill=pal["muted"], size=21, bold=True, anchor="rm", prefer_mono=True)
      temp_col = pal["red"] if temp_safe >= 85 else (pal["amber"] if temp_safe >= 75 else pal["sub"])
      car_short = re.sub(r"^(?:kia|hyundai|genesis)\s+", "", car_name_s, flags=re.IGNORECASE).strip()[:12] or "EV4"
      if aux_low_lvl > 0 and aux_safe is not None:
        v12_col = pal["red"] if aux_low_lvl >= 2 else pal["amber"]
        v12_bg = pal["red_soft"] if aux_low_lvl >= 2 else pal["amber_soft"]
        v12_txt = f"12V {aux_safe:.1f}V 주의"
        fo_v12, _ = self._smart_font(v12_txt, 19, bold=True)
        w_v12 = dr.textbbox((0, 0), v12_txt, font=fo_v12)[2] + 24
        px_v12 = (1894 - right_x0) - w_v12
        self._pill(dr, px_v12, 401, v12_txt, v12_bg, v12_col, v12_col, size=19, pad_x=12, pad_y=3, radius=10, min_h=34)
        self._text(dr, (px_v12 - 12, 418), f"{temp_safe:.0f}°C · {car_short}", fill=temp_col, size=20, bold=True, anchor="rm")
      else:
        v12_seg = f" · {aux_safe:.1f}V" if (aux_safe is not None and aux_safe > 5.0) else ""
        self._text(dr, (1894 - right_x0, 418), f"{temp_safe:.0f}°C{v12_seg} · {car_short}", fill=temp_col, size=22, bold=True, anchor="rm")
      self._p1_right_cache = (right_key, right_tile)

    im.paste(right_tile, (right_x0, 0))

    # --- OPTIONAL LIVE CAMERA AR CENTER STAGE (x: 540 ~ 1380) ---
    if camera_frame is not None:
      # Clear the two 14px gutters between side panels and 840px camera stage so BEV->AR toggles leave zero ghost pixels
      im.paste(base_ro.crop((526, 0, AR_CAM_WIN_X0, HUD_H)), (526, 0))
      im.paste(base_ro.crop((AR_CAM_WIN_X0 + AR_CAM_WIN_W, 0, right_x0, HUD_H)), (AR_CAM_WIN_X0 + AR_CAM_WIN_W, 0))
      eff_left_blinker = bool(st.left_blinker or (st.atc_blinker_req == "left"))
      eff_right_blinker = bool(st.right_blinker or (st.atc_blinker_req == "right"))
      self._render_page1_camera_ar_center(
        im, st, pal, theme, camera_frame,
        lane_badge=lane_badge,
        eff_left_blinker=eff_left_blinker,
        eff_right_blinker=eff_right_blinker,
      )

      def _make_h_edge_glow_ar(rgb: tuple[int, int, int], max_a: int, top_side: bool, h_px: int = 24) -> Image.Image:
        strip = Image.new("RGBA", (1, h_px), (0, 0, 0, 0))
        px_s = [(*rgb, int(round(max_a * (((1.0 - yi / max(1, h_px - 1)) if top_side else (yi / max(1, h_px - 1))) ** 1.8)))) for yi in range(h_px)]
        strip.putdata(px_s)
        return strip.resize((HUD_W, h_px), Image.Resampling.NEAREST)

      def _make_v_edge_glow_ar(rgb: tuple[int, int, int], max_a: int, left_side: bool, w_px: int = 38) -> Image.Image:
        strip = Image.new("RGBA", (w_px, 1), (0, 0, 0, 0))
        px_s = [(*rgb, int(round(max_a * (((1.0 - xi / max(1, w_px - 1)) if left_side else (xi / max(1, w_px - 1))) ** 1.75)))) for xi in range(w_px)]
        strip.putdata(px_s)
        return strip.resize((w_px, HUD_H), Image.Resampling.NEAREST)

      is_full_alert = bool(st.alert_size >= 3 or st.fcw or st.steer_fault)
      is_mid_alert = bool((not is_full_alert) and st.alert_size == 2 and bool(st.alert_text1))
      is_small_alert = bool((not is_full_alert) and (not is_mid_alert) and st.alert_size == 1 and bool(st.alert_text1))
      has_op_alert = bool(is_full_alert or is_mid_alert or is_small_alert)

      blk_breath_q = int(round((0.45 + 0.55 * (0.5 + 0.5 * math.sin(time.monotonic() * 2.0 * math.pi * 1.5))) * 5.0))
      l_edge_kind = "none"
      r_edge_kind = "none"
      if not is_full_alert:
        for is_l, bsd_s, blk_s, r_cl in (
          (True, st.left_blindspot, eff_left_blinker, st.left_rear_closing_ms),
          (False, st.right_blindspot, eff_right_blinker, st.right_rear_closing_ms),
        ):
          if bsd_s and (blk_s or r_cl >= 1.5):
            ek, ergb, ea = "bsd_crit", (244, 63, 94), 175
          elif bsd_s:
            ek, ergb, ea = "bsd_warn", (245, 166, 35), 130
          elif blk_s:
            ek, ergb, ea = f"blk_{blk_breath_q}", (24, 220, 150), int(round(120 * (blk_breath_q / 5.0)))
          else:
            continue
          if is_l:
            l_edge_kind = ek
          else:
            r_edge_kind = ek
          eg_im = self._sprite(("edge_side", is_l, ek), lambda c=ergb, a=ea, lf=is_l: _make_v_edge_glow_ar(c, a, lf, 38))
          im.paste(eg_im, (0 if is_l else (HUD_W - 38), 0), eg_im)

      if has_op_alert:
        a_t1 = (st.alert_text1 or "").strip()
        a_t2 = (st.alert_text2 or "").strip()
        if is_full_alert:
          if not a_t1:
            a_t1 = "전방 충돌 경고 · 브레이크 주의" if st.fcw else "조향 장치 이상 · 즉시 핸들을 잡으세요"
          for is_t in (True, False):
            fg_h = self._sprite(("crit_h", is_t), lambda t=is_t: _make_h_edge_glow_ar((220, 38, 60), 185, t, 28))
            im.paste(fg_h, (0, 0 if is_t else HUD_H - 28), fg_h)
          for is_l in (True, False):
            fg_v = self._sprite(("crit_v", is_l), lambda lf=is_l: _make_v_edge_glow_ar((220, 38, 60), 185, lf, 32))
            im.paste(fg_v, (0 if is_l else HUD_W - 32, 0), fg_v)
          d.rectangle((0, 0, HUD_W - 1, HUD_H - 1), outline="#DC2626", width=10)
          ax0, ay0, ax1, ay1 = 536, 18, 1384, 130 if a_t2 else 104
          d.rounded_rectangle((ax0, ay0, ax1, ay1), radius=20, fill="#C9253B", outline="#FFFFFF", width=3)
          if a_t2:
            self._text(d, (960, ay0 + 42), a_t1[:28], fill="#FFFFFF", size=34, bold=True, anchor="mm")
            self._text(d, (960, ay0 + 84), a_t2[:38], fill="#FFE4E8", size=22, bold=True, anchor="mm")
          else:
            self._text(d, (960, (ay0 + ay1) // 2), a_t1[:28], fill="#FFFFFF", size=34, bold=True, anchor="mm")
        elif is_mid_alert:
          a_bg = "#C9253B" if st.alert_status >= 2 else ("#9A5300" if st.alert_status == 1 else "#0F172A")
          a_bd = "#FECACA" if st.alert_status >= 2 else ("#FDE68A" if st.alert_status == 1 else "#38D9F5")
          ax0, ay0, ax1, ay1 = 584, 16, 1336, 110 if a_t2 else 84
          d.rounded_rectangle((ax0, ay0, ax1, ay1), radius=18, fill=a_bg, outline=a_bd, width=2)
          if a_t2:
            self._text(d, (960, ay0 + 34), a_t1[:28], fill="#FFFFFF", size=28, bold=True, anchor="mm")
            self._text(d, (960, ay0 + 72), a_t2[:38], fill="#E2E8F0", size=20, bold=True, anchor="mm")
          else:
            self._text(d, (960, (ay0 + ay1) // 2), a_t1[:28], fill="#FFFFFF", size=28, bold=True, anchor="mm")
        elif is_small_alert:
          a_bg = "#C9253B" if st.alert_status >= 2 else ("#9A5300" if st.alert_status == 1 else "#0F172A")
          a_bd = "#FECACA" if st.alert_status >= 2 else ("#FDE68A" if st.alert_status == 1 else "#38D9F5")
          fo_sa, _ = self._smart_font(a_t1[:32], 23, bold=True)
          w_sa = max(320, min(760, d.textbbox((0, 0), a_t1[:32], font=fo_sa)[2] + 48))
          ax0 = 960 - w_sa // 2
          d.rounded_rectangle((ax0, 16, ax0 + w_sa, 72), radius=28, fill=a_bg, outline=a_bd, width=2)
          self._text(d, (960, 44), a_t1[:32], fill="#FFFFFF", size=23, bold=True, anchor="mm")

      has_cam_glow = bool(has_point_cam or has_section_cam)
      self.last_p1_zone_keys = (
        (theme, left_key, spd_int, pwr_bar_key, has_cam_glow, l_edge_kind, is_full_alert),
        (theme, right_key, has_cam_glow, r_edge_kind, is_full_alert),
      )
      return im

    # --- CENTER ZONE (x: 540 ~ 1380): Overhead TBT / Traffic Signal, 2.5D Road, Curves, Bifurcation, Bump, Vehicles ---
    cx_mid = 960.0
    horizon_y = 114.0
    bot_y = 458.0

    ts_visible = st.ts_distance > 0 and (st.ts_red or st.ts_left or st.ts_green)
    tbt_show = bool(st.tbt_active and (st.tbt_label or (st.tbt_dir and st.tbt_dir != "none")))
    # Note: Overhead C-ITS capsule, Cut-In banner & 3-level Priority Alerts render post-commit so sky_top_1x never erases them.

    # Progressive + Sharp + S-Curve 2.5D Road Geometry:
    # Uses live drivingModelData.path.yCoefficients (0~4.2s lookahead trajectory) blended with
    # instantaneous curvature so approaching corners grow progressively and sharp IC/S-curves sweep vividly!
    des_curv_s = _finite(st.desired_curvature, 0.0)
    curv_s = _finite(st.curvature, 0.0)
    c_val = des_curv_s if abs(des_curv_s) > 1e-5 else curv_s
    yc = st.path_y_coeffs if isinstance(st.path_y_coeffs, list) else []
    c1_p = _finite(yc[1], 0.0) if len(yc) > 1 else 0.0
    c2_p = _finite(yc[2], 0.0) if len(yc) > 2 else 0.0
    c3_p = _finite(yc[3], 0.0) if len(yc) > 3 else 0.0
    has_model_path = (abs(c1_p) > 0.02) or (abs(c2_p) > 0.004) or (abs(c3_p) > 0.0008)

    ego_tire_y = 384.0
    y_bend = 362.0
    ego_lane_hw = 188.0
    road_lat_shift_w = 0.0

    def _road_t(y: float) -> float:
      return max(0.0, min(1.0, (bot_y - y) / (bot_y - horizon_y)))

    # Precompute 1D road perspective & centerline LUT once per frame (~17ms -> <1.5ms)
    _span_bh = max(1e-6, bot_y - horizon_y)
    _span_yb = max(1e-6, y_bend - horizon_y)
    _persp_lut: list[float] = []
    _cx_lut: list[float] = []
    for _yi in range(HUD_H + 1):
      _tv = (_bot := bot_y - _yi) / _span_bh
      if _tv < 0.0:
        _tv = 0.0
      elif _tv > 1.0:
        _tv = 1.0
      _persp_lut.append(0.20 + 0.80 * (((1.0 - _tv) ** 1.18) * 0.78 + (1.0 - _tv) * 0.22))
      if _yi >= y_bend:
        _cx_lut.append(cx_mid)
      else:
        _u = (y_bend - _yi) / _span_yb
        if _u < 0.0:
          _u = 0.0
        elif _u > 1.0:
          _u = 1.0
        _px_c = -c_val * 24000.0 * (_u ** 1.62)
        if has_model_path:
          _ta = _u * 4.2
          _ya = c1_p * _ta + c2_p * (_ta * _ta) + c3_p * (_ta * _ta * _ta)
          _raw = 0.78 * (_ya * 16.5) + 0.22 * _px_c
        else:
          _raw = _px_c
        _cx_lut.append(cx_mid + 315.0 * math.tanh(_raw / 315.0))

    def _road_persp(y: float) -> float:
      yi = 0 if y <= 0.0 else (HUD_H if y >= HUD_H else int(y))
      return _persp_lut[yi]

    def _road_center_x(y: float) -> float:
      yi = 0 if y <= 0.0 else (HUD_H if y >= HUD_H else int(y))
      return _cx_lut[yi]

    def _lane_x(lane_offset_w: float, y: float) -> float:
      yi = 0 if y <= 0.0 else (HUD_H if y >= HUD_H else int(y))
      return _cx_lut[yi] + (lane_offset_w + road_lat_shift_w) * _persp_lut[yi]

    far_shift = _road_center_x(horizon_y + 10.0) - cx_mid
    mid_shift = _road_center_x(230.0) - cx_mid
    curve_mag = max(abs(far_shift), abs(mid_shift) * 1.45)
    disp_crv_kph = st.curve_kph if st.curve_kph > 0 else (st.adasis_curve_kph if st.adasis_curve_kph > 0 else (st.atc_target_speed_kph if st.atc_target_speed_kph > 0 else 0.0))
    is_sharp_curve = (curve_mag >= 145.0) or (disp_crv_kph > 0.0)
    phase_m = _finite(getattr(st, "road_phase_m", 0.0), 0.0) % 10000.0

    def _y_to_z_m(y: float) -> float:
      """Perspective world distance (meters ahead) at screen y for realistic 1/z road scrolling."""
      denom = max(0.055, (y - horizon_y + 22.0) / (bot_y - horizon_y + 22.0))
      return 12.0 / denom

    def _z_m_to_y(z_m: float) -> float:
      if z_m <= 0.1:
        return bot_y
      frac = 12.0 / max(12.0, z_m)
      return horizon_y - 22.0 + frac * (bot_y - horizon_y + 22.0)

    adasis_exit_active = bool((not tbt_show) and st.adasis_highway_exit and not is_stop_hold)
    adasis_exit_side = -1 if (st.left_blinker and not st.right_blinker) else 1
    adasis_exit_pink = bool(
      adasis_exit_active and (
        (adasis_exit_side > 0 and st.right_blinker) or
        (adasis_exit_side < 0 and st.left_blinker) or
        st.adasis_curve_is_ramp
      )
    )
    if tbt_show:
      tbt_branch_side = 1 if st.tbt_dir in ("fork_right", "right") else (-1 if st.tbt_dir in ("fork_left", "left") else 0)
      tbt_branch_active = bool(tbt_branch_side != 0 and (st.tbt_dist_m == 0 or st.tbt_dist_m <= 1200) and not is_stop_hold)
      branch_dist_m = st.tbt_dist_m
    elif adasis_exit_active:
      tbt_branch_side = adasis_exit_side
      tbt_branch_active = True
      branch_dist_m = st.adasis_stub_dist_m
    else:
      tbt_branch_side = 0
      tbt_branch_active = False
      branch_dist_m = 0
    atc_pre_or_turn_visual = bool(
      st.atc_active
      and st.atc_phase in ("pre_blink", "lane_change", "turn", "waiting")
      and (st.atc_action.startswith("pre_lane_") or st.atc_action.startswith("turn_") or st.atc_action.startswith("overtake_"))
    )
    toll_arch_active = bool((st.adasis_toll_active or (tbt_show and st.tbt_dir == "toll")) and not is_stop_hold)
    rb_clock = _parse_roundabout_clock(st.tbt_dir, st.tbt_label)
    if rb_clock == 0 and st.atc_blinker_req == "right" and _is_roundabout_dir(st.tbt_dir):
      rb_clock = 3
    roundabout_3d_active = bool(
      tbt_show
      and _is_roundabout_dir(st.tbt_dir)
      and (st.tbt_dist_m == 0 or st.tbt_dist_m <= 220)
      and not is_stop_hold
      and not toll_arch_active
      and not st.adasis_tunnel_active
    )
    uturn_3d_active = bool(
      tbt_show
      and st.tbt_dir == "uturn"
      and (st.tbt_dist_m == 0 or st.tbt_dist_m <= 160)
      and not is_stop_hold
      and not toll_arch_active
      and not st.adasis_tunnel_active
      and not (st.atc_active and st.atc_action.startswith("pre_lane_"))
    )
    city_xroad_3d_active = bool(
      tbt_show
      and st.tbt_dir in ("left", "right")
      and (st.tbt_dist_m == 0 or st.tbt_dist_m <= 140)
      and not is_stop_hold
      and not toll_arch_active
      and not st.adasis_tunnel_active
      and not (st.atc_active and st.atc_action.startswith("pre_lane_"))
    )
    is_urban_special = bool(roundabout_3d_active or uturn_3d_active or city_xroad_3d_active)
    if atc_pre_or_turn_visual or is_urban_special:
      # Keep real road topology (multi-lane / roundabout / U-turn / crossroad) instead of highway Y-fork
      tbt_branch_active = False
    pink_ribbon_active = bool(((tbt_show and tbt_branch_active) or adasis_exit_pink) and not (atc_pre_or_turn_visual or is_urban_special))

    # --- REAL EGO LANE POSITION 3D LAYOUT (EV4 0x1EA + ADASIS + modelV2.roadEdges!) ---
    use_dyn_lanes = bool(
      lane_layout_src != "default"
      and not is_stop_hold
      and not toll_arch_active
      and not st.adasis_tunnel_active
    )
    if use_dyn_lanes:
      if tbt_branch_active:
        vis_l = 1 if tbt_branch_side < 0 else min(real_lanes_l, 3)
        vis_r = 1 if tbt_branch_side > 0 else min(real_lanes_r, 3)
        ego_lane_hw = 188.0
        adj_w = 217.0
      else:
        vis_l = min(real_lanes_l, 4)
        vis_r = min(real_lanes_r, 4)
        if vis_l >= 3 or vis_r >= 3:
          ego_lane_hw = 158.0
          adj_w = 166.0
        elif vis_l >= 2 or vis_r >= 2:
          ego_lane_hw = 172.0
          adj_w = 188.0
        else:
          ego_lane_hw = 188.0
          adj_w = 217.0
      true_left_edge = (real_lanes_l <= 4) and not (tbt_branch_active and tbt_branch_side < 0)
      true_right_edge = (real_lanes_r <= 4) and not (tbt_branch_active and tbt_branch_side > 0)
    else:
      vis_l, vis_r = 1, 1
      ego_lane_hw = 188.0
      adj_w = 217.0
      true_left_edge = not (tbt_branch_active and tbt_branch_side < 0)
      true_right_edge = not (tbt_branch_active and tbt_branch_side > 0)
    road_l_off = -(ego_lane_hw + vis_l * adj_w)
    road_r_off = +(ego_lane_hw + vis_r * adj_w)

    # --- BUTTER-SMOOTH 3D AUTO LANE-CHANGE SLIDE PHYSICS (Zero-Jump Continuity!) ---
    eff_left_blinker = bool(st.left_blinker or (st.atc_blinker_req == "left"))
    eff_right_blinker = bool(st.right_blinker or (st.atc_blinker_req == "right"))
    blk_lane_dir = -1 if (eff_left_blinker and not eff_right_blinker) else (1 if (eff_right_blinker and not eff_left_blinker) else 0)
    atc_action_dir = -1 if st.atc_action.endswith("_left") else (1 if st.atc_action.endswith("_right") else 0)
    atc_exit_edge_dir = (
      -1 if (tbt_branch_side < 0 or st.tbt_dir == "uturn" or (st.tbt_dir in ("fork_left", "left") and st.atc_mode >= 2))
      else (1 if (tbt_branch_side > 0 or (st.tbt_dir in ("fork_right", "right") and st.atc_mode >= 2)) else 0)
    ) if (tbt_show and st.tbt_dir in ("fork_left", "fork_right", "left", "right", "uturn")) else 0
    lc_state = str(getattr(st, "lane_change_state", "off") or "off")
    lc_dir_raw = int(getattr(st, "lane_change_dir", 0) or 0)
    lc_dir = lc_dir_raw if lc_dir_raw in (-1, 1) else (blk_lane_dir if lc_state != "off" else 0)
    lc_is_active = bool(lc_state in ("laneChangeStarting", "laneChangeFinishing") and lc_dir in (-1, 1))
    lc_is_pre = bool(lc_state == "preLaneChange" and lc_dir in (-1, 1))

    now_lc = time.monotonic()
    dt_lc = max(0.005, min(0.25, now_lc - self._lc_slide_mono)) if self._lc_slide_mono > 0.0 else 0.06
    self._lc_slide_mono = now_lc
    explicit_slide = _finite(getattr(st, "lane_slide_lanes", 0.0), 0.0)
    model_slide_lanes = 0.0
    if use_dyn_lanes and not tbt_branch_active:
      if abs(explicit_slide) > 1e-4:
        model_slide_lanes = max(-0.95, min(0.95, explicit_slide))
      elif lc_is_active and st.lane_left_prob > 0.35 and st.lane_right_prob > 0.35:
        center_m = 0.5 * (_finite(st.lane_left_y, -1.75) + _finite(st.lane_right_y, 1.75))
        if abs(center_m) > 0.14:
          model_slide_lanes = max(-0.58, min(0.58, center_m / 3.45))
      elif abs(st._smooth_lane_center_m) > 0.08:
        # Reflect real-time in-lane lateral position smoothly even during normal lane-keeping driving
        model_slide_lanes = max(-0.26, min(0.26, st._smooth_lane_center_m / 3.45))

    cur_pair = (ego_lane_cur, ego_lane_tot) if (use_dyn_lanes and ego_lane_tot >= 2 and 1 <= ego_lane_cur <= ego_lane_tot) else (0, 0)
    if abs(explicit_slide) > 1e-4:
      self._lc_snap_slide = 0.0
      self._lc_prev_lane = cur_pair
    else:
      if cur_pair[1] >= 2 and self._lc_prev_lane[1] == cur_pair[1] and cur_pair[0] != self._lc_prev_lane[0]:
        delta_l = cur_pair[0] - self._lc_prev_lane[0]
        if abs(delta_l) == 1:
          # Continuity compensation: road lines pass smoothly under EV4 with ZERO frame jump!
          self._lc_snap_slide = max(-1.05, min(1.05, (self._lc_prev_total_slide + float(delta_l)) - model_slide_lanes))
      elif cur_pair[1] != self._lc_prev_lane[1]:
        self._lc_snap_slide = 0.0
      self._lc_prev_lane = cur_pair
      if abs(self._lc_snap_slide) > 0.002:
        self._lc_snap_slide *= math.exp(-dt_lc / 0.21)
      else:
        self._lc_snap_slide = 0.0

    total_slide_lanes = max(-1.0, min(1.0, self._lc_snap_slide + model_slide_lanes)) if (use_dyn_lanes and not tbt_branch_active) else 0.0
    self._lc_prev_total_slide = total_slide_lanes
    lane_pitch_w = ego_lane_hw + 0.5 * adj_w
    road_lat_shift_w = total_slide_lanes * lane_pitch_w

    # --- UNIFIED SINGLE-PASS 1x NATIVE RGB 3D STAGE COMPOSITOR (ZERO .reduce(2), 4x faster fills!) ---
    stage_x0, stage_y0, stage_w, stage_h = 528, 106, 864, 356
    def _build_stage_base_1x() -> Image.Image:
      sb = base_ro.crop((stage_x0, 0, stage_x0 + stage_w, HUD_H))
      # Bake subtle atmospheric horizon depth glow directly into cached 1x stage base (0.00ms per-frame, zero dark-fringe!)
      if theme == "dark":
        hb = Image.new("RGBA", (stage_w, 130), (10, 15, 24, 0))
        dhb = ImageDraw.Draw(hb, "RGBA")
        dhb.ellipse((stage_w // 2 - 320, 28, stage_w // 2 + 320, 105), fill=(30, 68, 104, 46))
        dhb.ellipse((stage_w // 2 - 180, 42, stage_w // 2 + 180, 92), fill=(56, 132, 182, 40))
        hb = hb.filter(ImageFilter.GaussianBlur(17))
        sb.paste(hb, (0, int(horizon_y) - 67), hb)
      else:
        hb = Image.new("RGBA", (stage_w, 130), (242, 247, 253, 0))
        dhb = ImageDraw.Draw(hb, "RGBA")
        dhb.ellipse((stage_w // 2 - 310, 33, stage_w // 2 + 310, 103), fill=(255, 255, 255, 135))
        dhb.ellipse((stage_w // 2 - 170, 46, stage_w // 2 + 170, 91), fill=(236, 247, 255, 115))
        hb = hb.filter(ImageFilter.GaussianBlur(16))
        sb.paste(hb, (0, int(horizon_y) - 67), hb)
      return sb
    stage_base_2x = self._sprite(("stage_base_1x_v3", theme), _build_stage_base_1x)
    in_tunnel_3d = bool(st.adasis_tunnel_active and not is_stop_hold)
    da: Any = _Stage2xDraw(None, stage_x0, stage_w, HUD_H, min_y=104.0, scale=1)
    stage_post_ui: list[Any] = []
    car_boxes: list[tuple[float, float, float, float]] = []
    reserved_ui_rects: list[tuple[float, float, float, float]] = []
    side_badge_queue: list[dict[str, Any]] = []
    lead_pill_rect: tuple[float, float, float, float] | None = None
    is_school_zone_3d = bool(
      not in_tunnel_3d
      and not is_urban_special
      and (st.tsr_school_zone or (eff_cam_type == 22 and 0 < eff_road_lim <= 30))
    )
    # 2-Axle physical speed-bump suspension heave (0ms trig, active strictly during crossing <= 14m!)
    ego_heave_px = 0.0
    lead_heave_px = 0.0
    if eff_cam_type == 22 and 0 < eff_cam_dist <= 14 and not is_stop_hold:
      _db = float(eff_cam_dist)
      ego_heave_px = -11.0 * math.exp(-((_db - 2.6) / 1.8) ** 2) - 5.5 * math.exp(-((_db - 6.2) / 1.8) ** 2)
    if eff_cam_type == 22 and 0 < eff_cam_dist <= 65 and st.lead_present and abs(float(eff_cam_dist) - float(st.lead_d_rel)) < 3.5:
      lead_heave_px = -8.0 * math.exp(-((float(eff_cam_dist) - float(st.lead_d_rel)) / 1.6) ** 2)

    def _draw_3d_urban_block(x0: float, y0: float, x1: float, y1: float, h_px: float, inner_left: bool) -> None:
      bx0, bx1 = max(532.0, min(x0, x1)), min(1388.0, max(x0, x1))
      by0, by1 = max(horizon_y + 4.0, min(y0, y1)), min(HUD_H - 12.0, max(y0, y1))
      if bx1 - bx0 < 12.0 or by1 - by0 < 8.0:
        return
      h = max(6.0, h_px)
      da._touch_y(by0 - h - 2.0, by1 + 2.0)
      w_col = (18, 28, 44, 215) if theme == "dark" else (186, 199, 217, 218)
      r_col = (30, 44, 66, 220) if theme == "dark" else (216, 226, 238, 224)
      rim_c = (78, 96, 122, 165) if theme == "dark" else (148, 163, 184, 175)
      # Front wall
      da.polygon([(bx0, by1), (bx1, by1), (bx1, by1 - h), (bx0, by1 - h)], fill=w_col)
      # Side wall facing road
      if inner_left:
        da.polygon([(bx1, by0), (bx1, by1), (bx1, by1 - h), (bx1, by0 - h)], fill=w_col)
      else:
        da.polygon([(bx0, by0), (bx0, by1), (bx0, by1 - h), (bx0, by0 - h)], fill=w_col)
      # Roof slab
      da.polygon([(bx0, by0 - h), (bx1, by0 - h), (bx1, by1 - h), (bx0, by1 - h)], fill=r_col, outline=rim_c, width=1)

    def _draw_road_dir_arrow(cx_a: float, y_a: float, p_a: float, kind: str, alpha: int = 195) -> None:
      if cx_a < 556.0 or cx_a > 1364.0 or y_a < horizon_y + 24.0 or y_a > ego_tire_y - 36.0:
        return
      c_rgb = (226, 232, 240) if theme == "dark" else (255, 255, 255)
      ac = (*c_rgb, alpha)
      hw = max(1.8, 4.2 * p_a)
      if kind in ("straight", "straight_left", "straight_right"):
        da.line((cx_a, y_a + 14 * p_a, cx_a, y_a - 10 * p_a), fill=ac, width=max(2, int(hw * 2)))
        da.polygon([(cx_a, y_a - 20 * p_a), (cx_a - 9 * p_a, y_a - 6 * p_a), (cx_a + 9 * p_a, y_a - 6 * p_a)], fill=ac)
      if kind in ("left", "straight_left"):
        sx_o = cx_a + (0.0 if kind == "straight_left" else 4 * p_a)
        if kind == "left":
          da.line((sx_o, y_a + 14 * p_a, sx_o, y_a - 4 * p_a), fill=ac, width=max(2, int(hw * 2)))
        da.line((sx_o, y_a - 4 * p_a, sx_o - 11 * p_a, y_a - 4 * p_a), fill=ac, width=max(2, int(hw * 2)))
        da.polygon([(sx_o - 20 * p_a, y_a - 4 * p_a), (sx_o - 8 * p_a, y_a - 11 * p_a), (sx_o - 8 * p_a, y_a + 3 * p_a)], fill=ac)
      if kind in ("right", "straight_right"):
        sx_o = cx_a - (0.0 if kind == "straight_right" else 4 * p_a)
        if kind == "right":
          da.line((sx_o, y_a + 14 * p_a, sx_o, y_a - 4 * p_a), fill=ac, width=max(2, int(hw * 2)))
        da.line((sx_o, y_a - 4 * p_a, sx_o + 11 * p_a, y_a - 4 * p_a), fill=ac, width=max(2, int(hw * 2)))
        da.polygon([(sx_o + 20 * p_a, y_a - 4 * p_a), (sx_o + 8 * p_a, y_a - 11 * p_a), (sx_o + 8 * p_a, y_a + 3 * p_a)], fill=ac)
      if kind == "uturn":
        r_u = max(5.0, 9.0 * p_a)
        da.line((cx_a + r_u, y_a + 14 * p_a, cx_a + r_u, y_a - 2 * p_a), fill=ac, width=max(2, int(hw * 1.8)))
        da.arc((cx_a - r_u, y_a - 2 * p_a - r_u * 0.9, cx_a + r_u, y_a - 2 * p_a + r_u * 0.9), start=180, end=360, fill=ac, width=max(2, int(hw * 1.8)))
        da.line((cx_a - r_u, y_a - 2 * p_a, cx_a - r_u, y_a + 6 * p_a), fill=ac, width=max(2, int(hw * 1.8)))
        da.polygon([(cx_a - r_u, y_a + 15 * p_a), (cx_a - r_u - 7 * p_a, y_a + 4 * p_a), (cx_a - r_u + 7 * p_a, y_a + 4 * p_a)], fill=ac)

    def _paste_vgrad_layers(
      layers: list[tuple[list[tuple[float, float]], int]],
      vgrad_key: tuple[Any, ...],
      c_bot: tuple[int, int, int],
      c_mid: tuple[int, int, int],
      c_top: tuple[int, int, int],
      a_bot: int,
      mid_t: float = 0.52,
      fade_start: float = 0.70,
      fade_pow: float = 1.45,
      h_feather: int = 0,
    ) -> None:
      """Composite one or more (polygon, weight_0_255) layers directly onto the 2x RGB stage (ZERO intermediate reduce!)."""
      if not layers:
        return
      min_x, min_y = float(stage_w), float(stage_h)
      max_x, max_y = 0.0, 0.0
      use_mult = False
      local_layers: list[tuple[list[tuple[float, float]], int]] = []
      for pts, wt in layers:
        if len(pts) < 3 or wt <= 0:
          continue
        if wt < 255:
          use_mult = True
        lpts: list[tuple[float, float]] = []
        for x, y in pts:
          lx = x - stage_x0
          ly = y - stage_y0
          if lx < min_x:
            min_x = lx
          if lx > max_x:
            max_x = lx
          if ly < min_y:
            min_y = ly
          if ly > max_y:
            max_y = ly
          lpts.append((lx, ly))
        local_layers.append((lpts, wt))
      if not local_layers:
        return
      bx0 = max(0, int(math.floor(min_x)) - 1)
      by0 = max(0, int(math.floor(min_y)) - 1)
      bx1 = min(stage_w, int(math.ceil(max_x)) + 2)
      by1 = min(stage_h, int(math.ceil(max_y)) + 2)
      bw = bx1 - bx0
      bh = by1 - by0
      if bw <= 1 or bh <= 1:
        return
      da._touch_y(stage_y0 + by0, stage_y0 + by1)
      bake_sky = bool(h_feather > 0)
      bg_col: list[tuple[int, int, int]] | None = None
      if bake_sky:
        def _extract_sky_col() -> list[tuple[int, int, int]]:
          col_im = stage_base_2x.crop((stage_w // 2, stage_y0, stage_w // 2 + 1, stage_y0 + stage_h))
          fn_flat = getattr(col_im, "get_flattened_data", None)
          return list(fn_flat() if fn_flat is not None else col_im.getdata())
        bg_col = self._sprite(("stage_sky_col_1x", theme), _extract_sky_col)
      grad_rgb2, grad_a2 = self._get_stage_vgrad_2x(
        vgrad_key, stage_w, stage_h, stage_y0, horizon_y, bot_y,
        c_bot, c_mid, c_top, a_bot, mid_t=mid_t, fade_start=fade_start, fade_pow=fade_pow,
        bake_bg_col=bg_col, scale=1,
      )
      m2 = Image.new("L", (bw, bh), 0)
      dm = ImageDraw.Draw(m2)
      box2 = (bx0, by0, bx1, by1)
      full_box2 = (0, 0, stage_w, stage_h)
      is_full = (box2 == full_box2)
      if bake_sky:
        for lpts, wt in local_layers:
          w_eff = max(1, min(255, int(round(wt * a_bot / 255.0))))
          dm.polygon([(lx - bx0, ly - by0) for (lx, ly) in lpts], fill=w_eff)
        cm2 = m2
      else:
        for lpts, wt in local_layers:
          dm.polygon([(lx - bx0, ly - by0) for (lx, ly) in lpts], fill=wt)
        ga_crop2 = (grad_a2 if is_full else grad_a2.crop(box2)) if grad_a2 is not None else m2
        cm2 = ImageChops.multiply(m2, ga_crop2) if use_mult else ImageChops.darker(m2, ga_crop2)
      rgb_src2 = grad_rgb2 if is_full else grad_rgb2.crop(box2)
      da._stage2.paste(rgb_src2, (bx0, stage_y0 + by0), cm2)

    def _paste_vgrad_polys(
      polys: list[list[tuple[float, float]]],
      vgrad_key: tuple[Any, ...],
      c_bot: tuple[int, int, int],
      c_mid: tuple[int, int, int],
      c_top: tuple[int, int, int],
      a_bot: int,
      mid_t: float = 0.52,
      fade_start: float = 0.70,
      fade_pow: float = 1.45,
    ) -> None:
      _paste_vgrad_layers(
        [(p, 255) for p in polys if len(p) >= 3],
        vgrad_key, c_bot, c_mid, c_top, a_bot,
        mid_t=mid_t, fade_start=fade_start, fade_pow=fade_pow,
      )

    # --- PRECOMPUTE ccNC 3D Y-SPLIT EXIT RAMP GEOMETRY (when TBT bifurcation is active) ---
    tbt_ramp_state: dict[str, Any] = {}
    if tbt_branch_active:
      sgn = tbt_branch_side
      is_90 = bool(tbt_show and st.tbt_dir in ("right", "left"))
      if branch_dist_m > 0:
        t_app = max(0.0, min(1.0, (branch_dist_m - 40.0) / 860.0))
        y_nose = 290.0 - (290.0 - (horizon_y + 74.0)) * (t_app ** 0.72)
      else:
        y_nose = 228.0
      y_ramp_end = max(horizon_y + 14.0, min(y_nose - 76.0, horizon_y + 34.0))
      ramp_span = max(48.0, y_nose - y_ramp_end)
      ramp_steps = 44
      ramp_inner_pts: list[tuple[float, float]] = []
      ramp_outer_pts: list[tuple[float, float]] = []
      ramp_mid_pts: list[tuple[float, float]] = []
      ramp_main_pts: list[tuple[float, float]] = []
      sweep_max = min(275.0, max(195.0, ramp_span * (2.25 if is_90 else 2.05)))
      base_lane_w = 405.0 - ego_lane_hw

      for rk in range(ramp_steps + 1):
        u = rk / ramp_steps
        yr = bot_y - (bot_y - y_ramp_end) * u
        p_r = _road_persp(yr)
        x_main_e = _lane_x(sgn * ego_lane_hw, yr)
        ramp_main_pts.append((x_main_e, yr))
        if yr >= y_nose:
          cx_inner = x_main_e
          ramp_w = base_lane_w * p_r
        else:
          # Smooth peel (peel**1.78 opens naturally right past y_nose without flat vertical lag!)
          peel = max(0.0, min(1.0, (y_nose - yr) / ramp_span))
          dx_in = sweep_max * (peel ** 1.78)
          cx_inner = max(542.0, min(1378.0, x_main_e + sgn * dx_in))
          # True 1-lane perspective width (gently eases for foreshortened turn angle, never balloons!)
          ramp_w = base_lane_w * p_r * (1.0 + 0.12 * (peel ** 1.4))
        cx_outer = max(542.0, min(1378.0, cx_inner + sgn * ramp_w))
        ramp_inner_pts.append((cx_inner, yr))
        ramp_outer_pts.append((cx_outer, yr))
        ramp_mid_pts.append((0.5 * (cx_inner + cx_outer), yr))

      # Light 4-pass binomial smooth on outer border right around the y_nose transition for glass-smooth C2 sweep!
      for _ in range(4):
        sm_out = [ramp_outer_pts[0]]
        for rk in range(1, ramp_steps):
          xo = 0.25 * ramp_outer_pts[rk - 1][0] + 0.50 * ramp_outer_pts[rk][0] + 0.25 * ramp_outer_pts[rk + 1][0]
          sm_out.append((xo, ramp_outer_pts[rk][1]))
        sm_out.append(ramp_outer_pts[-1])
        ramp_outer_pts = sm_out
      ramp_mid_pts = [(0.5 * (ramp_inner_pts[rk][0] + ramp_outer_pts[rk][0]), ramp_inner_pts[rk][1]) for rk in range(ramp_steps + 1)]

      tbt_ramp_state = {
        "sgn": sgn,
        "y_nose": y_nose,
        "y_end": y_ramp_end,
        "steps": ramp_steps,
        "inner": ramp_inner_pts,
        "outer": ramp_outer_pts,
        "mid": ramp_mid_pts,
        "main": ramp_main_pts,
      }

    # --- PRECOMPUTE REAL 3D URBAN INTERSECTION GEOMETRY (Roundabout / 2-Way U-Turn / 4-Way Crossroad) ---
    rb_g: dict[str, float] = {}
    ut_g: dict[str, float] = {}
    xr_g: dict[str, float] = {}
    road_cut_y: tuple[float, float] | None = None
    median_cut_y: tuple[float, float] | None = None
    opp_l_off = road_l_off

    if roundabout_3d_active:
      rb_dist = float(st.tbt_dist_m) if st.tbt_dist_m > 0 else 75.0
      t_rb = max(0.0, min(1.0, (rb_dist - 15.0) / 185.0))
      yc_rb = 242.0 - (242.0 - (horizon_y + 84.0)) * (t_rb ** 0.72)
      xc_rb = _road_center_x(yc_rb)
      sc_rb = max(0.54, min(1.10, _road_persp(yc_rb) * 1.38))
      rx_out = 282.0 * sc_rb
      ry_out = 74.0 * sc_rb
      rx_mid = 198.0 * sc_rb
      ry_mid = 52.0 * sc_rb
      rx_in = 112.0 * sc_rb
      ry_in = 30.0 * sc_rb
      arm_top = yc_rb - ry_out * 0.48
      arm_bot = yc_rb + ry_out * 0.56
      y_sf = min(bot_y - 16.0, yc_rb + ry_out * 1.18)
      y_nf = max(horizon_y + 10.0, yc_rb - ry_out * 1.14)
      rb_g = {
        "xc": xc_rb, "yc": yc_rb, "sc": sc_rb,
        "rx_out": rx_out, "ry_out": ry_out,
        "rx_mid": rx_mid, "ry_mid": ry_mid,
        "rx_in": rx_in, "ry_in": ry_in,
        "arm_top": arm_top, "arm_bot": arm_bot,
        "y_sf": y_sf, "y_nf": y_nf,
      }
      road_cut_y = (y_nf, y_sf)
    elif uturn_3d_active:
      ut_dist = float(st.tbt_dist_m) if st.tbt_dist_m > 0 else 65.0
      t_ut = max(0.0, min(1.0, (ut_dist - 12.0) / 148.0))
      y_apex = 216.0 - (216.0 - (horizon_y + 56.0)) * (t_ut ** 0.72)
      sc_ut = max(0.48, min(0.96, _road_persp(y_apex) * 1.12))
      y_open_top = max(horizon_y + 18.0, y_apex - 12.0 * sc_ut)
      y_open_bot = min(ego_tire_y - 44.0, y_apex + 58.0 * sc_ut)
      opp_l_off = road_l_off - 2.0 * adj_w
      ut_g = {
        "y_apex": y_apex, "sc": sc_ut,
        "y_open_top": y_open_top, "y_open_bot": y_open_bot,
        "opp_l_off": opp_l_off,
      }
      median_cut_y = (y_open_top, y_open_bot)
    elif city_xroad_3d_active:
      xr_dist = float(st.tbt_dist_m) if st.tbt_dist_m > 0 else 45.0
      t_xr = max(0.0, min(1.0, (xr_dist - 10.0) / 130.0))
      y_xr_bot = 266.0 - (266.0 - (horizon_y + 84.0)) * (t_xr ** 0.72)
      sc_xr = _road_persp(y_xr_bot)
      y_xr_top = max(horizon_y + 22.0, y_xr_bot - 90.0 * sc_xr)
      xr_g = {
        "y_top": y_xr_top, "y_bot": y_xr_bot,
        "y_mid": 0.5 * (y_xr_top + y_xr_bot), "sc": sc_xr,
      }
      road_cut_y = (y_xr_top - 4.0, y_xr_bot + 16.0)

    # --- LAYER 0: Unified Seamless 3D Shaded Graphite-Obsidian Asphalt + Shoulders + Real Intersections ---
    if theme == "dark":
      deck_near, deck_mid, deck_far = (28, 34, 46), (18, 23, 33), (9, 12, 19)
    else:
      deck_near, deck_mid, deck_far = (168, 176, 188), (200, 208, 220), (235, 240, 246)

    deck_n = 26
    deck_ys = [bot_y - (bot_y - horizon_y) * (k / deck_n) for k in range(deck_n + 1)]
    deck_layers: list[tuple[list[tuple[float, float]], int]] = []
    # Outer shoulders drawn into the SAME single mask at softer weight (respects real road edges!)
    shld_wt = 128 if theme == "dark" else 168
    if not is_urban_special:
      if true_left_edge:
        s_in_pts = [(_lane_x(road_l_off, y), y) for y in deck_ys]
        s_out_pts = [(_lane_x(road_l_off - 42.0, y), y) for y in deck_ys]
        deck_layers.append((s_in_pts + list(reversed(s_out_pts)), shld_wt))
      if true_right_edge:
        s_in_pts = [(_lane_x(road_r_off, y), y) for y in deck_ys]
        s_out_pts = [(_lane_x(road_r_off + 52.0, y), y) for y in deck_ys]
        deck_layers.append((s_in_pts + list(reversed(s_out_pts)), shld_wt))

    if roundabout_3d_active:
      xc_rb, yc_rb, sc_rb = rb_g["xc"], rb_g["yc"], rb_g["sc"]
      rx_out, ry_out = rb_g["rx_out"], rb_g["ry_out"]
      arm_top, arm_bot = rb_g["arm_top"], rb_g["arm_bot"]
      # 1) South approach road (ego -> roundabout entrance; widen left opposing lane when 6시 회차!)
      y_s_top = yc_rb + ry_out * 0.20
      s_ys = [bot_y - (bot_y - y_s_top) * (k / 14.0) for k in range(15)]
      rb_s_l_off = (road_l_off - adj_w) if rb_clock == 6 else road_l_off
      rb_g["s_l_off"] = rb_s_l_off
      deck_layers.append(([(_lane_x(rb_s_l_off, y), y) for y in s_ys] + list(reversed([(_lane_x(road_r_off, y), y) for y in s_ys])), 255))
      # 2) North straight exit arm (roundabout -> horizon)
      y_n_bot = yc_rb - ry_out * 0.20
      if y_n_bot > horizon_y + 4.0:
        n_ys = [y_n_bot - (y_n_bot - horizon_y) * (k / 10.0) for k in range(11)]
        n_hw = 0.5 * (road_r_off - road_l_off)
        n_c = 0.5 * (road_l_off + road_r_off)
        deck_layers.append(([(_lane_x(n_c - n_hw, y), y) for y in n_ys] + list(reversed([(_lane_x(n_c + n_hw, y), y) for y in n_ys])), 255))
      # 3) Wide West & East horizontal exit road arms extending seamlessly to stage edges (true 1-point perspective horizontal!)
      deck_layers.append(([(530.0, arm_top), (xc_rb - rx_out * 0.45, arm_top), (xc_rb - rx_out * 0.45, arm_bot), (530.0, arm_bot)], 255))
      deck_layers.append(([(xc_rb + rx_out * 0.45, arm_top), (1390.0, arm_top), (1390.0, arm_bot), (xc_rb + rx_out * 0.45, arm_bot)], 255))
      # 3.5) Dynamic Diagonal Exit Arm for 5-way / 6-way / Multi-Arm Roundabouts (1시, 2시, 4시, 5시, 7시, 8시, 10시, 11시!)
      diag_arm_info: dict[str, Any] | None = None
      if rb_clock in (1, 2, 4, 5, 7, 8, 10, 11):
        # Perspective-elevated visual angles so 5-way/6-way diagonal arms open boldly with clean separation from East/West arms!
        _diag_vis_deg = {1: -62.0, 2: -44.0, 4: 38.0, 5: 56.0, 7: -236.0, 8: -218.0, 10: -136.0, 11: -118.0}
        d_ang = math.radians(_diag_vis_deg[rb_clock])
        ca_d, sa_d = math.cos(d_ang), math.sin(d_ang)
        # Mouth anchored right on the roundabout outer ring ellipse; ray rises cleanly in perspective space
        x_m = xc_rb + rx_out * ca_d
        y_m = yc_rb + ry_out * sa_d
        # Boost vertical slope so diagonal arm clearly separates from horizontal East/West arm
        vx_d = rx_out * ca_d * 0.92
        vy_d = ry_out * sa_d * (1.72 if sa_d < 0 else 1.55)
        scale_ext = 2.25
        if vy_d < -1.0:
          scale_ext = min(scale_ext, max(0.85, (y_m - (horizon_y + 12.0)) / (-vy_d)))
        elif vy_d > 1.0:
          scale_ext = min(scale_ext, max(0.85, (bot_y - 10.0 - y_m) / vy_d))
        if vx_d > 1.0:
          scale_ext = min(scale_ext, max(0.75, (1384.0 - x_m) / vx_d))
        elif vx_d < -1.0:
          scale_ext = min(scale_ext, max(0.75, (x_m - 536.0) / (-vx_d)))
        x_d0, y_d0 = xc_rb + rx_out * 0.86 * ca_d, yc_rb + ry_out * 0.86 * sa_d
        x_d1, y_d1 = x_m + vx_d * scale_ext, y_m + vy_d * scale_ext
        ddx, ddy = x_d1 - x_d0, y_d1 - y_d0
        dmg = math.hypot(ddx, ddy) or 1.0
        pnx, pny = -ddy / dmg, ddx / dmg
        hw_d0 = max(24.0, 42.0 * sc_rb)
        hw_d1 = max(13.0, hw_d0 * max(0.40, _road_persp(y_d1) / max(0.18, _road_persp(y_d0))))
        y_sc_d = 0.56 + 0.44 * abs(ca_d)
        # Curbs start cleanly outside the ring ellipse (r=1.02) so they NEVER stab into the roundabout plaza!
        x_c0, y_c0 = xc_rb + rx_out * 1.02 * ca_d, yc_rb + ry_out * 1.02 * sa_d
        p_l0 = (x_d0 + pnx * hw_d0, y_d0 + pny * hw_d0 * y_sc_d)
        p_r0 = (x_d0 - pnx * hw_d0, y_d0 - pny * hw_d0 * y_sc_d)
        c_l0 = (x_c0 + pnx * hw_d0 * 0.92, y_c0 + pny * hw_d0 * 0.92 * y_sc_d)
        c_r0 = (x_c0 - pnx * hw_d0 * 0.92, y_c0 - pny * hw_d0 * 0.92 * y_sc_d)
        p_l1 = (x_d1 + pnx * hw_d1, y_d1 + pny * hw_d1 * y_sc_d)
        p_r1 = (x_d1 - pnx * hw_d1, y_d1 - pny * hw_d1 * y_sc_d)
        deck_layers.append(([p_l0, p_l1, p_r1, p_r0], 255))
        diag_quad = (
          "ne" if rb_clock in (1, 2)
          else ("se" if rb_clock in (4, 5)
                else ("sw" if rb_clock in (7, 8) else "nw"))
        )
        diag_arm_info = {
          "quad": diag_quad,
          "p0": (x_c0, y_c0), "p1": (x_d1, y_d1),
          "l0": c_l0, "l1": p_l1, "r0": c_r0, "r1": p_r1,
          "pnx": pnx, "pny": pny, "y_sc": y_sc_d, "hw0": hw_d0, "hw1": hw_d1,
        }
      rb_g["diag_arm"] = diag_arm_info  # type: ignore[assignment]
      # 4) C1 Tangent-Continuous Concave Corner Flare Fillets (SW, SE, NW, NE) merging all 4 arms naturally into the ring!
      def _qbez_pts(p0: tuple[float, float], p1: tuple[float, float], p2: tuple[float, float], n: int = 12) -> list[tuple[float, float]]:
        return [
          ((1 - k / n) ** 2 * p0[0] + 2 * (1 - k / n) * (k / n) * p1[0] + (k / n) ** 2 * p2[0],
           (1 - k / n) ** 2 * p0[1] + 2 * (1 - k / n) * (k / n) * p1[1] + (k / n) ** 2 * p2[1])
          for k in range(n + 1)
        ]
      y_sf = rb_g["y_sf"]
      y_nf = rb_g["y_nf"]
      xl_s, xr_s = _lane_x(rb_s_l_off, y_sf), _lane_x(road_r_off, y_sf)
      xl_n, xr_n = _lane_x(road_l_off, y_nf), _lane_x(road_r_off, y_nf)
      # Exact projective tangent intersections of diagonal road curbs with horizontal arm curbs -> 100% C1 smooth!
      xl_s_arm, xr_s_arm = _lane_x(rb_s_l_off, arm_bot), _lane_x(road_r_off, arm_bot)
      xl_n_arm, xr_n_arm = _lane_x(road_l_off, arm_top), _lane_x(road_r_off, arm_top)
      x_wf = max(540.0, min(xc_rb - rx_out * 1.16, min(xl_s_arm, xl_n_arm) - 48.0 * sc_rb))
      x_ef = min(1380.0, max(xc_rb + rx_out * 1.16, max(xr_s_arm, xr_n_arm) + 48.0 * sc_rb))
      rb_fl_sw = _qbez_pts((xl_s, y_sf), (xl_s_arm, arm_bot), (x_wf, arm_bot))
      rb_fl_se = _qbez_pts((xr_s, y_sf), (xr_s_arm, arm_bot), (x_ef, arm_bot))
      rb_fl_nw = _qbez_pts((xl_n, y_nf), (xl_n_arm, arm_top), (x_wf, arm_top))
      rb_fl_ne = _qbez_pts((xr_n, y_nf), (xr_n_arm, arm_top), (x_ef, arm_top))
      rb_g["fl_sw"] = rb_fl_sw  # type: ignore[assignment]
      rb_g["fl_se"] = rb_fl_se  # type: ignore[assignment]
      rb_g["fl_nw"] = rb_fl_nw  # type: ignore[assignment]
      rb_g["fl_ne"] = rb_fl_ne  # type: ignore[assignment]
      rb_g["x_wf"] = x_wf
      rb_g["x_ef"] = x_ef
      for fl_c in (rb_fl_sw, rb_fl_se, rb_fl_nw, rb_fl_ne):
        deck_layers.append((fl_c + [(xc_rb, yc_rb)], 255))
      # 5) Large 3D circular roundabout asphalt plaza
      ring_poly = [(xc_rb + rx_out * math.cos(2.0 * math.pi * k / 40.0), yc_rb + ry_out * math.sin(2.0 * math.pi * k / 40.0)) for k in range(40)]
      deck_layers.append((ring_poly, 255))
    elif uturn_3d_active:
      # True 2-way urban boulevard: 2 opposing traffic lanes on the left + our lanes on the right!
      main_l_pts = [(_lane_x(opp_l_off, y), y) for y in deck_ys]
      main_r_pts = [(_lane_x(road_r_off, y), y) for y in deck_ys]
      deck_layers.append((main_l_pts + list(reversed(main_r_pts)), 255))
    elif city_xroad_3d_active:
      # True 4-way urban crossroad: main avenue + full horizontal cross-street merged in one pass!
      main_l_pts = [(_lane_x(road_l_off, y), y) for y in deck_ys]
      main_r_pts = [(_lane_x(road_r_off, y), y) for y in deck_ys]
      deck_layers.append((main_l_pts + list(reversed(main_r_pts)), 255))
      yt_x, yb_x = xr_g["y_top"], xr_g["y_bot"]
      deck_layers.append(([(530.0, yt_x + 4.0), (1390.0, yt_x + 4.0), (1390.0, yb_x + 8.0), (530.0, yb_x + 8.0)], 255))
    else:
      # Main highway deck + Y-branch ramp composited together in ONE single tight-cropped feathered pass!
      main_l_pts: list[tuple[float, float]] = []
      main_r_pts: list[tuple[float, float]] = []
      y_nose_cut = float(tbt_ramp_state.get("y_nose", -999.0))
      for y in deck_ys:
        if tbt_branch_active and y < y_nose_cut:
          l_off = -ego_lane_hw if tbt_branch_side < 0 else road_l_off
          r_off = ego_lane_hw if tbt_branch_side > 0 else road_r_off
        else:
          l_off, r_off = road_l_off, road_r_off
        main_l_pts.append((_lane_x(l_off, y), y))
        main_r_pts.append((_lane_x(r_off, y), y))
      deck_layers.append((main_l_pts + list(reversed(main_r_pts)), 255))
      if tbt_branch_active:
        deck_layers.append((tbt_ramp_state["inner"] + list(reversed(tbt_ramp_state["outer"])), 255))
    if not in_tunnel_3d:
      if roundabout_3d_active:
        _dk_mode: Any = ("rb", rb_clock, round(rb_g["yc"], 1), round(rb_g["sc"], 3), round(rb_g["xc"], 1))
      elif uturn_3d_active:
        _dk_mode = ("ut", round(opp_l_off, 1))
      elif city_xroad_3d_active:
        _dk_mode = ("xr", round(xr_g["y_top"], 1), round(xr_g["y_bot"], 1))
      elif tbt_branch_active:
        _dk_mode = (
          "br", tbt_branch_side, bool(tbt_show and st.tbt_dir in ("right", "left")),
          round(float(tbt_ramp_state.get("y_nose", 0.0)), 1),
          round(float(tbt_ramp_state.get("y_end", 0.0)), 1),
        )
      else:
        _dk_mode = ("hwy",)
      deck_cache_key = (
        theme,
        round(c_val, 3),
        (round(c1_p, 2), round(c2_p, 3), round(c3_p, 4)) if has_model_path else None,
        round(road_lat_shift_w / 4.0) * 4.0,
        round(road_l_off, 0),
        round(road_r_off, 0),
        round(ego_lane_hw, 0),
        _dk_mode,
      )
      if self._p1_deck_stage_cache is not None and self._p1_deck_stage_cache[0] == deck_cache_key:
        da.replace_canvas(self._p1_deck_stage_cache[1].copy(), min_y=104.0)
      else:
        da.replace_canvas(stage_base_2x.copy(), min_y=104.0)
        _paste_vgrad_layers(
          deck_layers, ("deck", theme),
          deck_near, deck_mid, deck_far,
          244 if theme == "dark" else 238, mid_t=0.52, fade_start=0.72, fade_pow=1.45,
          h_feather=56,
        )
        self._p1_deck_stage_cache = (deck_cache_key, da._stage2.copy())

    # --- LAYER 1: Crisp ccNC V-Nose Gore Safety Triangle & Solid Ramp Borders ---
    if tbt_branch_active and not in_tunnel_3d:
      r_in = tbt_ramp_state["inner"]
      r_out = tbt_ramp_state["outer"]
      r_main = tbt_ramp_state["main"]
      r_steps = tbt_ramp_state["steps"]
      y_nose = tbt_ramp_state["y_nose"]

      # Compact V-Nose painted safety gore strictly inside the split apex (separation 6..52px)
      gore_l: list[tuple[float, float]] = []
      gore_r: list[tuple[float, float]] = []
      for rk in range(r_steps + 1):
        xm, ym = r_main[rk]
        xi, _ = r_in[rk]
        sep = abs(xi - xm)
        if ym < y_nose and 5.0 <= sep <= 52.0:
          gore_l.append((xm, ym))
          gore_r.append((xi, ym))
      if len(gore_l) >= 2:
        gore_fill = (18, 26, 42, 220) if theme == "dark" else (148, 162, 182, 210)
        gore_stripe = (226, 232, 240, 165) if theme == "dark" else (255, 255, 255, 215)
        da.polygon(gore_l + list(reversed(gore_r)), fill=gore_fill)
        for gi in range(1, len(gore_l), 2):
          da.line((gore_l[gi], gore_r[max(0, gi - 1)]), fill=gore_stripe, width=max(2, int(3.0 * _road_persp(gore_l[gi][1]))))

      # Scrolling dashed white lane line separating ego lane from exit deceleration lane strictly BELOW y_nose
      stride_b = 14.0
      dash_b = 6.2
      z_b = 12.0 - (phase_m % stride_b)
      dash_rgb = (241, 245, 249) if theme == "dark" else (255, 255, 255)
      while z_b < 165.0:
        za = max(12.0, z_b)
        zb = min(165.0, z_b + dash_b)
        if zb > za + 0.4:
          y0 = _z_m_to_y(za)
          y1 = _z_m_to_y(zb)
          if y0 > y_nose + 4.0 and y1 < bot_y:
            y0c = min(bot_y, max(y_nose + 3.0, y0))
            y1c = min(bot_y, max(y_nose + 3.0, y1))
            if y0c - y1c > 1.5:
              t0, t1 = _road_t(y0c), _road_t(y1c)
              x0 = _lane_x(tbt_branch_side * ego_lane_hw, y0c)
              x1 = _lane_x(tbt_branch_side * ego_lane_hw, y1c)
              hw0 = (6.4 * (1.0 - t0) + 1.8 * t0) * 0.5
              hw1 = (6.4 * (1.0 - t1) + 1.8 * t1) * 0.5
              da.polygon([(x0 - hw0, y0c), (x0 + hw0, y0c), (x1 + hw1, y1c), (x1 - hw1, y1c)], fill=(*dash_rgb, 215))
        z_b += stride_b

      # Crisp white solid borders: outer ramp border (full length) + inner V-split arms above y_nose!
      edge_rgb = (242, 246, 252) if theme == "dark" else (255, 255, 255)
      for rk in range(r_steps):
        yr_m = 0.5 * (r_out[rk][1] + r_out[rk + 1][1])
        t_rm = _road_t(yr_m)
        al_e = int(round(234 * (1.0 - max(0.0, (t_rm - 0.72) / 0.28) ** 1.3)))
        if al_e <= 12:
          continue
        w_b = max(2, int(5.0 * _road_persp(yr_m)))
        # Continuous outer edge of branching exit ramp
        da.line((r_out[rk], r_out[rk + 1]), fill=(*edge_rgb, al_e), width=w_b)
        # Inner V-nose ramp edge + main highway continuation edge strictly AT/ABOVE y_nose
        if yr_m <= y_nose + 2.0:
          da.line((r_in[rk], r_in[rk + 1]), fill=(*edge_rgb, al_e), width=w_b)
          da.line((r_main[rk], r_main[rk + 1]), fill=(*edge_rgb, al_e), width=w_b)
      # Extend main highway continuation solid white edge from y_ramp_end up to horizon_y
      y_re = tbt_ramp_state["y_end"]
      if y_re > horizon_y + 2.0:
        for ek in range(8):
          ye0 = y_re - (y_re - horizon_y) * (ek / 8.0)
          ye1 = y_re - (y_re - horizon_y) * ((ek + 1) / 8.0)
          t_em = _road_t(0.5 * (ye0 + ye1))
          al_em = int(round(220 * (1.0 - max(0.0, (t_em - 0.65) / 0.35) ** 1.3)))
          if al_em > 12:
            da.line(
              ((_lane_x(tbt_branch_side * ego_lane_hw, ye0), ye0), (_lane_x(tbt_branch_side * ego_lane_hw, ye1), ye1)),
              fill=(*edge_rgb, al_em),
              width=max(2, int(4.4 * _road_persp(ye0))),
            )

    def _stage_x_fade(xm: float) -> float:
      if xm <= 536.0 or xm >= 1384.0:
        return 0.0
      if xm < 584.0:
        u = (xm - 536.0) / 48.0
        return u * u * (3.0 - 2.0 * u)
      if xm > 1336.0:
        u = (1384.0 - xm) / 48.0
        return u * u * (3.0 - 2.0 * u)
      return 1.0

    def _draw_tapered_lane(
      lane_offset_w: float,
      col: str,
      w_near: float,
      w_far: float,
      dashed: bool = False,
      scrolling: bool = False,
      cut_y: tuple[float, float] | None = None,
    ) -> None:
      rgb_l = _hex_rgb(col)
      eff_cut = cut_y if cut_y is not None else road_cut_y
      if dashed and scrolling:
        # True 1/z perspective speed-synced scrolling highway lane dashes (stage-feathered for multi-lane!)
        stride = 14.0
        dash_len = 6.2
        z_start = 12.0 - (phase_m % stride)
        z = z_start
        while z < 165.0:
          za = max(12.0, z)
          zb = min(165.0, z + dash_len)
          if zb > za + 0.4:
            y0 = _z_m_to_y(za)
            y1 = _z_m_to_y(zb)
            if y0 > horizon_y + 2.0 and y1 < bot_y:
              y0c = min(bot_y, max(horizon_y, y0))
              y1c = min(bot_y, max(horizon_y, y1))
              ym_d = 0.5 * (y0c + y1c)
              if eff_cut is not None and eff_cut[0] <= ym_d <= eff_cut[1]:
                z += stride
                continue
              t0 = _road_t(y0c)
              t1 = _road_t(y1c)
              x0 = _lane_x(lane_offset_w, y0c)
              x1 = _lane_x(lane_offset_w, y1c)
              sf = _stage_x_fade(0.5 * (x0 + x1))
              if sf > 0.05:
                hw0 = (w_near * (1.0 - t0) + w_far * t0) * 0.5
                hw1 = (w_near * (1.0 - t1) + w_far * t1) * 0.5
                al = int(round(238 * sf * (1.0 - max(0.0, (t1 - 0.70) / 0.30) ** 1.35)))
                if al > 14:
                  x0c = max(536.0, min(1384.0, x0))
                  x1c = max(536.0, min(1384.0, x1))
                  da.polygon([(x0c - hw0, y0c), (x0c + hw0, y0c), (x1c + hw1, y1c), (x1c - hw1, y1c)], fill=(*rgb_l, al))
          z += stride
        return

      steps = 14
      pts_l: list[tuple[float, float]] = []
      pts_r: list[tuple[float, float]] = []
      xs_m: list[float] = []
      ys_m: list[float] = []
      for k in range(steps + 1):
        tk = k / steps
        yk = bot_y - (bot_y - horizon_y) * tk
        xk = _lane_x(lane_offset_w, yk)
        xs_m.append(xk)
        ys_m.append(yk)
        hwk = (w_near * (1.0 - tk) + w_far * tk) * 0.5
        xkc = max(536.0, min(1384.0, xk))
        pts_l.append((xkc - hwk, yk))
        pts_r.append((xkc + hwk, yk))
      if not dashed:
        base_a = 232 if theme == "dark" else 242
        # Batch consecutive full-opacity non-cut segments into ONE single polygon (huge draw speedup!)
        run_l: list[tuple[float, float]] = []
        run_r: list[tuple[float, float]] = []
        def _flush_run() -> None:
          if len(run_l) >= 2:
            da.polygon(run_l + list(reversed(run_r)), fill=(*rgb_l, base_a))
          run_l.clear()
          run_r.clear()
        for k in range(steps):
          ym = 0.5 * (ys_m[k] + ys_m[k + 1])
          if eff_cut is not None and eff_cut[0] <= ym <= eff_cut[1]:
            _flush_run()
            continue
          tm = (k + 0.5) / steps
          xm = 0.5 * (xs_m[k] + xs_m[k + 1])
          sf = _stage_x_fade(xm)
          if sf <= 0.05:
            _flush_run()
            continue
          h_fade = 1.0 if tm <= 0.68 else (1.0 - max(0.0, (tm - 0.68) / 0.32) ** 1.35)
          al = int(round(base_a * sf * h_fade))
          if al == base_a:
            if not run_l:
              run_l.append(pts_l[k])
              run_r.append(pts_r[k])
            run_l.append(pts_l[k + 1])
            run_r.append(pts_r[k + 1])
          else:
            _flush_run()
            if al > 12:
              da.polygon([pts_l[k], pts_r[k], pts_r[k + 1], pts_l[k + 1]], fill=(*rgb_l, al))
        _flush_run()
      else:
        for k in range(0, steps, 2):
          ym = 0.5 * (ys_m[k] + ys_m[k + 1])
          if eff_cut is not None and eff_cut[0] <= ym <= eff_cut[1]:
            continue
          tm = (k + 0.5) / steps
          sf = _stage_x_fade(0.5 * (xs_m[k] + xs_m[k + 1]))
          if sf <= 0.05:
            continue
          al = int(round(230 * sf * (1.0 - max(0.0, (tm - 0.70) / 0.30))))
          if al > 14:
            da.polygon([pts_l[k], pts_r[k], pts_r[k + 1], pts_l[k + 1]], fill=(*rgb_l, al))

    # Dynamic Multi-Lane Dividers + True Outer Road Borders (high contrast in light mode too!)
    outer_col = "#647DA6" if theme == "dark" else "#475569"
    mid_dash_col = "#CBD5E1" if theme == "dark" else "#FFFFFF"
    hwy_median_col = "#EAB308" if theme == "dark" else "#F59E0B"
    if not in_tunnel_3d:
      # Draw extra intermediate multi-lane dashed dividers beyond ego lane (for 4/5/6-lane expressways!)
      for lk in range(1, vis_l):
        _draw_tapered_lane(-(ego_lane_hw + lk * adj_w), mid_dash_col, 5.4, 1.5, dashed=True, scrolling=True)
      for rk in range(1, vis_r):
        _draw_tapered_lane(+(ego_lane_hw + rk * adj_w), mid_dash_col, 5.4, 1.5, dashed=True, scrolling=True)
      # True outer left & right highway shoulder/median boundary lines (only where actual road ends!)
      if vis_l >= 1 and true_left_edge and not uturn_3d_active:
        _draw_tapered_lane(road_l_off, hwy_median_col if use_dyn_lanes else outer_col, 5.6, 1.6)
      if vis_r >= 1 and true_right_edge:
        _draw_tapered_lane(road_r_off, outer_col, 5.6, 1.6)

    # --- REAL 3D URBAN ROAD MARKINGS (Roundabout Curbs/Yield / 2-Way U-Turn Open Median / 4-Way Crossroad!) ---
    if roundabout_3d_active:
      xc_rb, yc_rb, sc_rb = rb_g["xc"], rb_g["yc"], rb_g["sc"]
      rx_out, ry_out = rb_g["rx_out"], rb_g["ry_out"]
      rx_mid, ry_mid = rb_g["rx_mid"], rb_g["ry_mid"]
      arm_top, arm_bot = rb_g["arm_top"], rb_g["arm_bot"]
      x_wf, x_ef = rb_g["x_wf"], rb_g["x_ef"]
      w_edge = (226, 232, 240, 205) if theme == "dark" else (255, 255, 255, 242)
      y_ctr_c = (234, 179, 8, 210) if theme == "dark" else (245, 158, 11, 225)
      y_arm_mid = 0.5 * (arm_top + arm_bot)
      def _draw_h_feathered_line(x0: float, y0: float, x1: float, y1: float, rgba: tuple[int, int, int, int], width: int) -> None:
        # Fast-path interior segments (sf==1.0) into 1 polyline; subdivide only inside 48px stage edge feather!
        n_seg = 12
        run_pts: list[tuple[float, float]] = []
        run_al = -1
        for si in range(n_seg):
          u0, u1 = si / n_seg, (si + 1) / n_seg
          sx0, sy0 = x0 + (x1 - x0) * u0, y0 + (y1 - y0) * u0
          sx1, sy1 = x0 + (x1 - x0) * u1, y0 + (y1 - y0) * u1
          sf = _stage_x_fade(0.5 * (sx0 + sx1))
          al_s = int(round(rgba[3] * sf))
          if al_s <= 12:
            if len(run_pts) >= 2:
              da.line(run_pts, fill=(rgba[0], rgba[1], rgba[2], run_al), width=width)
            run_pts = []
            run_al = -1
            continue
          if al_s == run_al and run_pts:
            run_pts.append((sx1, sy1))
          else:
            if len(run_pts) >= 2:
              da.line(run_pts, fill=(rgba[0], rgba[1], rgba[2], run_al), width=width)
            run_pts = [(sx0, sy0), (sx1, sy1)]
            run_al = al_s
        if len(run_pts) >= 2:
          da.line(run_pts, fill=(rgba[0], rgba[1], rgba[2], run_al), width=width)
      # 1) Smooth feathered West & East arm curbs starting right at the C1 Bezier fillets + double yellow centerline!
      if x_wf > 542.0:
        _draw_h_feathered_line(536.0, arm_top, x_wf, arm_top, w_edge, max(2, int(3.0 * sc_rb)))
        _draw_h_feathered_line(536.0, arm_bot, x_wf, arm_bot, w_edge, max(2, int(3.6 * sc_rb)))
        x_wy = min(x_wf, xc_rb - rx_out * 0.96)
        _draw_h_feathered_line(536.0, y_arm_mid - 2.0, x_wy, y_arm_mid - 2.0, y_ctr_c, max(2, int(2.2 * sc_rb)))
        _draw_h_feathered_line(536.0, y_arm_mid + 2.5, x_wy, y_arm_mid + 2.5, y_ctr_c, max(2, int(2.2 * sc_rb)))
      if x_ef < 1378.0:
        _draw_h_feathered_line(x_ef, arm_top, 1384.0, arm_top, w_edge, max(2, int(3.0 * sc_rb)))
        _draw_h_feathered_line(x_ef, arm_bot, 1384.0, arm_bot, w_edge, max(2, int(3.6 * sc_rb)))
        x_ey = max(x_ef, xc_rb + rx_out * 0.96)
        _draw_h_feathered_line(x_ey, y_arm_mid - 2.0, 1384.0, y_arm_mid - 2.0, y_ctr_c, max(2, int(2.2 * sc_rb)))
        _draw_h_feathered_line(x_ey, y_arm_mid + 2.5, 1384.0, y_arm_mid + 2.5, y_ctr_c, max(2, int(2.2 * sc_rb)))
      # 2) Glass-smooth continuous Bezier corner flare curbs (SW, SE, NW, NE) — batched polylines, skips 5-way/6-way quad!
      diag_arm: Any = rb_g.get("diag_arm")
      skip_q = diag_arm["quad"] if isinstance(diag_arm, dict) else ""
      for fl_key, q_name, w_fl in (("fl_sw", "sw", 3.6), ("fl_se", "se", 3.6), ("fl_nw", "nw", 2.8), ("fl_ne", "ne", 2.8)):
        if q_name == skip_q:
          continue
        fl_pts: Any = rb_g.get(fl_key)
        if fl_pts and len(fl_pts) >= 2:
          w_fi = max(2, int(w_fl * sc_rb))
          if all(584.0 <= pt[0] <= 1336.0 for pt in fl_pts):
            da.line(fl_pts, fill=w_edge, width=w_fi)
          else:
            for fk in range(len(fl_pts) - 1):
              xm_f = 0.5 * (fl_pts[fk][0] + fl_pts[fk + 1][0])
              sf_f = _stage_x_fade(xm_f)
              al_f = int(round(w_edge[3] * sf_f))
              if al_f > 14:
                da.line((fl_pts[fk], fl_pts[fk + 1]), fill=(w_edge[0], w_edge[1], w_edge[2], al_f), width=w_fi)
      # 2.5) Crisp feathered curbs & double-yellow centerline for dynamic 5-way / 6-way diagonal roundabout arm (horizon-faded!)
      if isinstance(diag_arm, dict):
        def _draw_diag_faded(x0: float, y0: float, x1: float, y1: float, rgba: tuple[int, int, int, int], width: int) -> None:
          n_seg = 12
          for si in range(n_seg):
            u0, u1 = si / n_seg, (si + 1) / n_seg
            sx0, sy0 = x0 + (x1 - x0) * u0, y0 + (y1 - y0) * u0
            sx1, sy1 = x0 + (x1 - x0) * u1, y0 + (y1 - y0) * u1
            um = 0.5 * (u0 + u1)
            sf = _stage_x_fade(0.5 * (sx0 + sx1))
            df = 1.0 if um <= 0.45 else max(0.0, 1.0 - ((um - 0.45) / 0.55) ** 1.45)
            al_s = int(round(rgba[3] * sf * df))
            if al_s > 12:
              da.line((sx0, sy0, sx1, sy1), fill=(rgba[0], rgba[1], rgba[2], al_s), width=width)
        _draw_diag_faded(diag_arm["l0"][0], diag_arm["l0"][1], diag_arm["l1"][0], diag_arm["l1"][1], w_edge, max(2, int(2.8 * sc_rb)))
        _draw_diag_faded(diag_arm["r0"][0], diag_arm["r0"][1], diag_arm["r1"][0], diag_arm["r1"][1], w_edge, max(2, int(2.8 * sc_rb)))
        px_d, py_d, ysc_d = diag_arm["pnx"], diag_arm["pny"], diag_arm["y_sc"]
        for s_off in (-2.2, 2.2):
          _draw_diag_faded(
            diag_arm["p0"][0] + px_d * s_off, diag_arm["p0"][1] + py_d * s_off * ysc_d,
            diag_arm["p1"][0] + px_d * s_off * 0.65, diag_arm["p1"][1] + py_d * s_off * ysc_d * 0.65,
            y_ctr_c, max(1, int(2.0 * sc_rb)),
          )
      if rb_clock == 6:
        # 6시 회차: opposing South return outer curb + double yellow divider strictly on South approach (cut above y_sf!)
        s_cut_only = (horizon_y - 20.0, rb_g["y_sf"])
        _draw_tapered_lane(rb_g["s_l_off"], outer_col, 5.4, 1.5, dashed=False, cut_y=s_cut_only)
        _draw_tapered_lane(road_l_off - 4.0, hwy_median_col, 3.8, 1.2, dashed=False, cut_y=s_cut_only)
        _draw_tapered_lane(road_l_off + 4.0, hwy_median_col, 3.8, 1.2, dashed=False, cut_y=s_cut_only)
      # 3) Subtle crisp circulating white dashed 2-lane ring inside the wide roundabout plaza
      for di in range(20):
        a0 = di * (2.0 * math.pi / 20.0)
        a1 = a0 + (2.0 * math.pi / 44.0)
        da.line([
          (xc_rb + rx_mid * math.cos(a0), yc_rb + ry_mid * math.sin(a0)),
          (xc_rb + rx_mid * math.cos(a1), yc_rb + ry_mid * math.sin(a1)),
        ], fill=(241, 245, 249, 150) if theme == "dark" else (255, 255, 255, 210), width=max(2, int(2.6 * sc_rb)))
      # 4) Crisp Korean painted white triangular Yield Teeth (양보선 ▽▽▽) cleanly across our South entry lane!
      y_yld = yc_rb + ry_out * 0.98
      if y_yld < ego_tire_y - 42.0:
        xl_y = _lane_x(road_l_off + 16.0, y_yld)
        xr_y = _lane_x(road_r_off - 16.0, y_yld)
        n_teeth = max(4, min(8, int((xr_y - xl_y) / max(18.0, 28.0 * sc_rb))))
        tw_y = (xr_y - xl_y) / n_teeth
        th_y = max(6.0, 11.0 * sc_rb)
        for ti in range(n_teeth):
          tx0 = xl_y + ti * tw_y + tw_y * 0.18
          tx1 = xl_y + (ti + 1) * tw_y - tw_y * 0.18
          txm = 0.5 * (tx0 + tx1)
          da.polygon([(tx0, y_yld), (tx1, y_yld), (txm, y_yld + th_y)], fill=(248, 250, 252, 220) if theme == "dark" else (255, 255, 255, 242))
      # 5) 4-Corner 3D Architectural Urban Building Blocks, E/W Crosswalks & Upper-Right Roundabout Sign!
      if x_wf > 560.0:
        _draw_3d_urban_block(542.0, arm_top - 48.0 * sc_rb, x_wf - 34.0 * sc_rb, arm_top - 10.0 * sc_rb, 18.0 * sc_rb, True)
        _draw_3d_urban_block(542.0, arm_bot + 16.0 * sc_rb, x_wf - 42.0 * sc_rb, min(ego_tire_y - 38.0, arm_bot + 54.0 * sc_rb), 14.0 * sc_rb, True)
        zc_rb = (226, 232, 240, 165) if theme == "dark" else (255, 255, 255, 220)
        for bi in range(5):
          by0 = arm_top + (arm_bot - arm_top) * ((bi + 0.16) / 5.0)
          by1 = arm_top + (arm_bot - arm_top) * ((bi + 0.68) / 5.0)
          da.polygon([(x_wf - 26 * sc_rb, by0), (x_wf - 4 * sc_rb, by0), (x_wf - 4 * sc_rb, by1), (x_wf - 26 * sc_rb, by1)], fill=zc_rb)
      if x_ef < 1360.0:
        _draw_3d_urban_block(x_ef + 34.0 * sc_rb, arm_top - 48.0 * sc_rb, 1378.0, arm_top - 10.0 * sc_rb, 18.0 * sc_rb, False)
        _draw_3d_urban_block(x_ef + 42.0 * sc_rb, arm_bot + 16.0 * sc_rb, 1378.0, min(ego_tire_y - 38.0, arm_bot + 54.0 * sc_rb), 14.0 * sc_rb, False)
        zc_rb = (226, 232, 240, 165) if theme == "dark" else (255, 255, 255, 220)
        for bi in range(5):
          by0 = arm_top + (arm_bot - arm_top) * ((bi + 0.16) / 5.0)
          by1 = arm_top + (arm_bot - arm_top) * ((bi + 0.68) / 5.0)
          da.polygon([(x_ef + 4 * sc_rb, by0), (x_ef + 26 * sc_rb, by0), (x_ef + 26 * sc_rb, by1), (x_ef + 4 * sc_rb, by1)], fill=zc_rb)
      if not (st.ts_red or st.ts_green or st.ts_left or st.cits_stop_active):
        rb_sx, rb_sy, rb_sw, rb_sh = 1142, 46, 214, 52
        reserved_ui_rects.append((rb_sx - 6, rb_sy - 6, rb_sw + 12, rb_sh + 12))
        def _draw_rb_sign_pill(_x=rb_sx, _y=rb_sy, _w=rb_sw, _h=rb_sh) -> None:
          sbg = "#09111E" if theme == "dark" else "#FFFFFF"
          sbd = "#38BDF8" if theme == "dark" else "#0284C7"
          d.rounded_rectangle((_x, _y, _x + _w, _y + _h), radius=12, fill=sbg, outline=sbd, width=2)
          scx_r, scy_r = _x + 26, _y + _h // 2
          d.ellipse((scx_r - 16, scy_r - 16, scx_r + 16, scy_r + 16), fill="#0284C7", outline="#FFFFFF", width=2)
          d.arc((scx_r - 9, scy_r - 9, scx_r + 9, scy_r + 9), start=25, end=315, fill="#FFFFFF", width=2)
          self._text(d, (_x + 52, _y + 18), "회전교차로 서행", fill="#F8FAFC" if theme == "dark" else "#0F172A", size=14, bold=True, anchor="lm")
          self._text(d, (_x + 52, _y + 36), "회전차량 우선 · 반시계 진입", fill="#38BDF8" if theme == "dark" else "#0369A1", size=11, bold=True, anchor="lm")
        stage_post_ui.append(_draw_rb_sign_pill)
    elif uturn_3d_active:
      # 1) Opposing left-side dashed divider + outer curb on real 2-way urban boulevard
      _draw_tapered_lane(road_l_off - adj_w, mid_dash_col, 5.4, 1.5, dashed=True, scrolling=True, cut_y=None)
      _draw_tapered_lane(opp_l_off, outer_col, 5.8, 1.6, dashed=False, cut_y=None)
      # 2) Real Korean Double Yellow Center Line (══) physically BROKEN OPEN at the U-turn pocket!
      _draw_tapered_lane(road_l_off - 7.5, hwy_median_col, 4.4, 1.3, dashed=False, cut_y=median_cut_y)
      _draw_tapered_lane(road_l_off + 7.5, hwy_median_col, 4.4, 1.3, dashed=False, cut_y=median_cut_y)
      # 2.5) 3D Raised Stone + Planted Emerald Bullnose Median Islands flanking the U-turn pocket!
      yo_top, yo_bot = ut_g["y_open_top"], ut_g["y_open_bot"]
      for y_m0, y_m1, nose_bot in ((horizon_y + 18.0, yo_top - 4.0, True), (yo_bot + 4.0, min(ego_tire_y - 16.0, bot_y - 12.0), False)):
        if y_m1 - y_m0 < 14.0:
          continue
        x0_m, x1_m = _lane_x(road_l_off, y_m0), _lane_x(road_l_off, y_m1)
        p0_m, p1_m = _road_persp(y_m0), _road_persp(y_m1)
        mw0, mw1 = max(4.0, 14.0 * p0_m), max(5.0, 16.0 * p1_m)
        da.polygon([(x0_m - mw0, y_m0), (x0_m + mw0, y_m0), (x1_m + mw1, y_m1), (x1_m - mw1, y_m1)], fill=(51, 65, 85, 238) if theme == "dark" else (148, 163, 184, 240), outline=(245, 158, 11, 210), width=1)
        da.polygon([(x0_m - mw0 * 0.52, y_m0 + 3), (x0_m + mw0 * 0.52, y_m0 + 3), (x1_m + mw1 * 0.52, y_m1 - 3), (x1_m - mw1 * 0.52, y_m1 - 3)], fill=(6, 95, 70, 235) if theme == "dark" else (22, 163, 74, 225))
        yn, xn, mwn = (y_m1, x1_m, mw1) if nose_bot else (y_m0, x0_m, mw0)
        da.ellipse((xn - mwn, yn - mwn * 0.6, xn + mwn, yn + mwn * 0.6), fill=(51, 65, 85, 245) if theme == "dark" else (148, 163, 184, 245), outline=(245, 158, 11, 225), width=1)
      # Flanking 3D Urban Building Blocks
      xl_ut = _lane_x(opp_l_off, 240.0)
      xr_ut = _lane_x(road_r_off, 240.0)
      _draw_3d_urban_block(542.0, 168.0, xl_ut - 26.0, 252.0, 18.0, True)
      _draw_3d_urban_block(xr_ut + 26.0, 168.0, 1378.0, 252.0, 18.0, False)
      # 3) Real Korean White Dashed U-Turn Permitted Zone inside the open median break!
      n_utd = 5
      for ui in range(n_utd):
        ya0 = yo_bot - (yo_bot - yo_top) * ((ui + 0.10) / n_utd)
        ya1 = yo_bot - (yo_bot - yo_top) * ((ui + 0.66) / n_utd)
        x0_u = _lane_x(road_l_off, ya0)
        x1_u = _lane_x(road_l_off, ya1)
        da.line((x0_u, ya0, x1_u, ya1), fill=(248, 250, 252, 235) if theme == "dark" else (255, 255, 255, 248), width=max(3, int(6.0 * _road_persp(ya0))))
      # 4) Subtle painted opposing-direction white arrow (↓) + Lane 1 U-turn arrow (↺)
      y_opp_a = min(334.0, max(horizon_y + 44.0, yo_bot + 36.0))
      p_oa = _road_persp(y_opp_a)
      x_oa = _lane_x(road_l_off - 1.48 * adj_w, y_opp_a)
      if 558.0 <= x_oa <= 1362.0:
        arr_c = (203, 213, 225, 115) if theme == "dark" else (255, 255, 255, 185)
        da.line((x_oa, y_opp_a - 16.0 * p_oa, x_oa, y_opp_a + 14.0 * p_oa), fill=arr_c, width=max(2, int(5.0 * p_oa)))
        da.polygon([(x_oa, y_opp_a + 24.0 * p_oa), (x_oa - 11.0 * p_oa, y_opp_a + 8.0 * p_oa), (x_oa + 11.0 * p_oa, y_opp_a + 8.0 * p_oa)], fill=arr_c)
      y_ua = min(336.0, max(horizon_y + 62.0, yo_bot + 42.0))
      _draw_road_dir_arrow(_road_center_x(y_ua), y_ua, _road_persp(y_ua), "uturn", alpha=210)
    elif city_xroad_3d_active:
      yt_x, yb_x, ym_x, sc_x = xr_g["y_top"], xr_g["y_bot"], xr_g["y_mid"], xr_g["sc"]
      xl_in = _lane_x(road_l_off, yb_x)
      xr_in = _lane_x(road_r_off, yb_x)
      xl_tp = _lane_x(road_l_off, yt_x)
      xr_tp = _lane_x(road_r_off, yt_x)
      # 0) 4-Corner 3D Architectural Urban Building Blocks framing the crossroad!
      if xl_tp > 578.0:
        _draw_3d_urban_block(542.0, max(horizon_y + 24.0, yt_x - 46.0 * sc_x), xl_tp - 24.0 * sc_x, yt_x - 8.0 * sc_x, 20.0 * sc_x, True)
        _draw_3d_urban_block(542.0, yb_x + 14.0 * sc_x, xl_in - 26.0 * sc_x, min(ego_tire_y - 38.0, yb_x + 56.0 * sc_x), 15.0 * sc_x, True)
      if xr_tp < 1342.0:
        _draw_3d_urban_block(xr_tp + 24.0 * sc_x, max(horizon_y + 24.0, yt_x - 46.0 * sc_x), 1378.0, yt_x - 8.0 * sc_x, 20.0 * sc_x, False)
        _draw_3d_urban_block(xr_in + 26.0 * sc_x, yb_x + 14.0 * sc_x, 1378.0, min(ego_tire_y - 38.0, yb_x + 56.0 * sc_x), 15.0 * sc_x, False)
      w_curb = (226, 232, 240, 220) if theme == "dark" else (255, 255, 255, 244)
      y_cstr = (234, 179, 8, 220) if theme == "dark" else (245, 158, 11, 230)
      # 1) Cross-street white curb borders & horizontal double yellow centerline + E/W Zebra Crosswalks!
      def _draw_xr_hline(x0: float, y0: float, x1: float, y1: float, rgba: tuple[int, int, int, int], width: int) -> None:
        n_seg = 12
        for si in range(n_seg):
          u0, u1 = si / n_seg, (si + 1) / n_seg
          sx0, sy0 = x0 + (x1 - x0) * u0, y0 + (y1 - y0) * u0
          sx1, sy1 = x0 + (x1 - x0) * u1, y0 + (y1 - y0) * u1
          sf = _stage_x_fade(0.5 * (sx0 + sx1))
          al_s = int(round(rgba[3] * sf))
          if al_s > 12:
            da.line((sx0, sy0, sx1, sy1), fill=(rgba[0], rgba[1], rgba[2], al_s), width=width)
      zc_ew = (226, 232, 240, 175) if theme == "dark" else (255, 255, 255, 226)
      if xl_tp > 544.0:
        _draw_xr_hline(536.0, yt_x + 4.0, xl_tp, yt_x, w_curb, max(2, int(3.5 * sc_x)))
        _draw_xr_hline(536.0, yb_x + 8.0, xl_in, yb_x, w_curb, max(2, int(4.2 * sc_x)))
        _draw_xr_hline(536.0, ym_x + 3.0, 0.5 * (xl_tp + xl_in), ym_x - 2.0, y_cstr, max(2, int(2.6 * sc_x)))
        _draw_xr_hline(536.0, ym_x + 7.0, 0.5 * (xl_tp + xl_in), ym_x + 2.0, y_cstr, max(2, int(2.6 * sc_x)))
        for bi in range(6):
          by0 = yt_x + (yb_x - yt_x) * ((bi + 0.14) / 6.0)
          by1 = yt_x + (yb_x - yt_x) * ((bi + 0.64) / 6.0)
          da.polygon([(xl_tp - 24 * sc_x, by0), (xl_tp - 3 * sc_x, by0), (xl_in - 3 * sc_x, by1), (xl_in - 24 * sc_x, by1)], fill=zc_ew)
      if xr_tp < 1376.0:
        _draw_xr_hline(xr_tp, yt_x, 1384.0, yt_x + 4.0, w_curb, max(2, int(3.5 * sc_x)))
        _draw_xr_hline(xr_in, yb_x, 1384.0, yb_x + 8.0, w_curb, max(2, int(4.2 * sc_x)))
        _draw_xr_hline(0.5 * (xr_tp + xr_in), ym_x - 2.0, 1384.0, ym_x + 3.0, y_cstr, max(2, int(2.6 * sc_x)))
        _draw_xr_hline(0.5 * (xr_tp + xr_in), ym_x + 2.0, 1384.0, ym_x + 7.0, y_cstr, max(2, int(2.6 * sc_x)))
        for bi in range(6):
          by0 = yt_x + (yb_x - yt_x) * ((bi + 0.14) / 6.0)
          by1 = yt_x + (yb_x - yt_x) * ((bi + 0.64) / 6.0)
          da.polygon([(xr_tp + 3 * sc_x, by0), (xr_tp + 24 * sc_x, by0), (xr_in + 24 * sc_x, by1), (xr_in + 3 * sc_x, by1)], fill=zc_ew)
      # 2) Crisp Korean White Zebra Crosswalk & Stop Bar on our approach side + far exit crosswalk!
      zc_fill = (241, 245, 249, 210) if theme == "dark" else (255, 255, 255, 238)
      y_cw0 = yb_x + 2.0
      y_cw1 = min(ego_tire_y - 40.0, yb_x + max(10.0, 20.0 * sc_x))
      if y_cw1 - y_cw0 >= 6.0:
        xl_c = max(548.0, _lane_x(road_l_off + 10.0, y_cw1))
        xr_c = min(1372.0, _lane_x(road_r_off - 10.0, y_cw1))
        n_st = max(5, min(11, int((xr_c - xl_c) / max(18.0, 32.0 * sc_x))))
        sw_c = (xr_c - xl_c) / n_st
        for ci in range(n_st):
          sx0 = xl_c + ci * sw_c + sw_c * 0.18
          sx1 = xl_c + (ci + 1) * sw_c - sw_c * 0.18
          da.polygon([(sx0, y_cw0), (sx1, y_cw0), (sx1, y_cw1), (sx0, y_cw1)], fill=zc_fill)
        # Solid white Stop Bar just before crosswalk + painted Korean lane-direction arrows!
        y_sb = min(ego_tire_y - 34.0, y_cw1 + max(4.0, 7.0 * sc_x))
        da.line((xl_c, y_sb, xr_c, y_sb), fill=(248, 250, 252, 230) if theme == "dark" else (255, 255, 255, 248), width=max(3, int(5.0 * sc_x)))
        y_arr_x = min(ego_tire_y - 42.0, y_sb + max(24.0, 38.0 * sc_x))
        p_ax = _road_persp(y_arr_x)
        if y_arr_x > y_sb + 14.0:
          _draw_road_dir_arrow(_road_center_x(y_arr_x), y_arr_x, p_ax, "left" if st.tbt_dir == "left" else ("right" if st.tbt_dir == "right" else "straight"), alpha=215)
          if vis_l >= 1:
            _draw_road_dir_arrow(_lane_x(-adj_w, y_arr_x), y_arr_x, p_ax, "straight_left", alpha=165)
          if vis_r >= 1:
            _draw_road_dir_arrow(_lane_x(adj_w, y_arr_x), y_arr_x, p_ax, "straight_right", alpha=165)
      if yt_x > horizon_y + 18.0:
        y_fc0 = max(horizon_y + 12.0, yt_x - max(6.0, 12.0 * sc_x))
        y_fc1 = yt_x - 2.0
        xl_f = max(548.0, _lane_x(road_l_off + 10.0, y_fc1))
        xr_f = min(1372.0, _lane_x(road_r_off - 10.0, y_fc1))
        n_sf = max(4, min(9, int((xr_f - xl_f) / max(18.0, 28.0 * sc_x))))
        sw_f = (xr_f - xl_f) / n_sf
        for ci in range(n_sf):
          sx0 = xl_f + ci * sw_f + sw_f * 0.20
          sx1 = xl_f + (ci + 1) * sw_f - sw_f * 0.20
          da.polygon([(sx0, y_fc0), (sx1, y_fc0), (sx1, y_fc1), (sx0, y_fc1)], fill=(*zc_fill[:3], int(zc_fill[3] * 0.78)))

    # 3D Concrete Expressway Median Barrier (중앙분리대) & Metallic W-Beam Guardrail (가드레일) — highway only!
    if use_dyn_lanes and not is_urban_special and not in_tunnel_3d:
      # 1) Left True Road Edge -> 3D Raised Concrete Jersey Median Barrier + Glowing Amber Top Delineators
      if true_left_edge:
        mb_steps = 12
        mb_ys = [bot_y - (bot_y - horizon_y) * (k / mb_steps) for k in range(mb_steps + 1)]
        mb_base_in: list[tuple[float, float]] = []
        mb_top_in: list[tuple[float, float]] = []
        mb_top_out: list[tuple[float, float]] = []
        mb_vis: list[float] = []
        for ym in mb_ys:
          pm = _road_persp(ym)
          x_bi = _lane_x(road_l_off - 14.0, ym)
          x_ti = _lane_x(road_l_off - 24.0, ym)
          x_to = _lane_x(road_l_off - 42.0, ym)
          bh_m = 26.0 * pm
          mb_base_in.append((max(534.0, min(1386.0, x_bi)), ym))
          mb_top_in.append((max(534.0, min(1386.0, x_ti)), ym - bh_m))
          mb_top_out.append((max(534.0, min(1386.0, x_to)), ym - bh_m * 0.96))
          mb_vis.append(_stage_x_fade(0.5 * (x_bi + x_to)))
        c_face = (58, 69, 86) if theme == "dark" else (142, 154, 170)
        c_cap = (108, 122, 144) if theme == "dark" else (206, 216, 228)
        c_rim = (176, 192, 214) if theme == "dark" else (244, 248, 252)
        for mk in range(mb_steps):
          tm = (mk + 0.5) / mb_steps
          sf = 0.5 * (mb_vis[mk] + mb_vis[mk + 1])
          if sf <= 0.05:
            continue
          h_f = 1.0 if tm <= 0.65 else (1.0 - max(0.0, (tm - 0.65) / 0.35) ** 1.35)
          al_m = int(round(238 * sf * h_f))
          if al_m <= 14:
            continue
          da.polygon([mb_base_in[mk], mb_top_in[mk], mb_top_in[mk + 1], mb_base_in[mk + 1]], fill=(*c_face, al_m))
          da.polygon([mb_top_in[mk], mb_top_out[mk], mb_top_out[mk + 1], mb_top_in[mk + 1]], fill=(*c_cap, al_m))
          da.line((mb_top_in[mk], mb_top_in[mk + 1]), fill=(*c_rim, int(al_m * 0.85)), width=max(1, int(2.2 * (1.0 - 0.6 * tm))))
        # Speed-synced amber median barrier reflector markers along crest!
        m_stride = 16.0
        z_m = 14.0 - (phase_m % m_stride)
        while z_m < 130.0:
          ym = _z_m_to_y(z_m)
          if horizon_y + 14.0 <= ym <= bot_y - 6.0:
            pm = _road_persp(ym)
            xm = _lane_x(road_l_off - 28.0, ym)
            sf = _stage_x_fade(xm)
            if sf > 0.12:
              tm = _road_t(ym)
              al_r = int(round(235 * sf * (1.0 - max(0.0, (tm - 0.65) / 0.35) ** 1.3)))
              if al_r > 18:
                ry_m = ym - 28.5 * pm
                rw_m = max(1.6, 3.8 * pm)
                rh_m = max(3.0, 8.5 * pm)
                da.ellipse((xm - rw_m * 2.2, ry_m - rh_m * 0.9, xm + rw_m * 2.2, ry_m + rh_m * 0.9), fill=(250, 204, 21, int(al_r * 0.32)))
                da.rounded_rectangle((xm - rw_m, ry_m - rh_m * 0.5, xm + rw_m, ry_m + rh_m * 0.5), radius=1, fill=(250, 204, 21, al_r))
          z_m += m_stride

      # 2) Right True Road Edge -> 3D Metallic Highway W-Beam Guardrail + Steel Posts!
      if true_right_edge:
        gr_steps_r = 12
        gr_ys_r = [bot_y - (bot_y - horizon_y) * (k / gr_steps_r) for k in range(gr_steps_r + 1)]
        gr_top_r: list[tuple[float, float]] = []
        gr_bot_r: list[tuple[float, float]] = []
        gr_vis_r: list[float] = []
        for yg in gr_ys_r:
          pg = _road_persp(yg)
          xg = _lane_x(road_r_off + 38.0, yg)
          gr_top_r.append((max(534.0, min(1386.0, xg)), yg - 21.0 * pg))
          gr_bot_r.append((max(534.0, min(1386.0, xg)), yg - 11.5 * pg))
          gr_vis_r.append(_stage_x_fade(xg))
        # Speed-synced vertical galvanized steel guardrail posts FIRST (behind W-beam rail)
        gp_stride = 14.0
        z_gp = 14.0 - (phase_m % gp_stride)
        post_c = (78, 92, 114) if theme == "dark" else (112, 126, 146)
        while z_gp < 130.0:
          yg = _z_m_to_y(z_gp)
          if horizon_y + 14.0 <= yg <= bot_y - 4.0:
            pg = _road_persp(yg)
            xg = _lane_x(road_r_off + 38.0, yg)
            sf = _stage_x_fade(xg)
            if sf > 0.12:
              tg = _road_t(yg)
              al_p = int(round(215 * sf * (1.0 - max(0.0, (tg - 0.65) / 0.35) ** 1.3)))
              if al_p > 16:
                da.line((xg, yg, xg, yg - 22.0 * pg), fill=(*post_c, al_p), width=max(1, int(3.4 * pg)))
                rr = max(1.2, 2.4 * pg)
                da.ellipse((xg - rr, yg - 23.0 * pg - rr, xg + rr, yg - 23.0 * pg + rr), fill=(241, 245, 249, min(255, al_p + 25)))
          z_gp += gp_stride
        # Metallic W-beam rail face + crisp top specular highlight
        rail_c = (108, 124, 148) if theme == "dark" else (154, 168, 186)
        rail_hi = (206, 220, 238) if theme == "dark" else (248, 250, 252)
        for gk in range(gr_steps_r):
          tg = (gk + 0.5) / gr_steps_r
          sf = 0.5 * (gr_vis_r[gk] + gr_vis_r[gk + 1])
          if sf <= 0.05:
            continue
          h_f = 1.0 if tg <= 0.65 else (1.0 - max(0.0, (tg - 0.65) / 0.35) ** 1.35)
          al_g = int(round(230 * sf * h_f))
          if al_g <= 14:
            continue
          da.polygon([gr_top_r[gk], gr_top_r[gk + 1], gr_bot_r[gk + 1], gr_bot_r[gk]], fill=(*rail_c, al_g))
          da.line((gr_top_r[gk], gr_top_r[gk + 1]), fill=(*rail_hi, min(255, int(al_g * 0.92))), width=max(1, int(2.2 * (1.0 - 0.55 * tg))))
        # Sleek Translucent 3D Acoustic Glass Sound-Barrier Panels on Wide Expressways (>= 5 lanes)!
        if (vis_l + vis_r + 1) >= 5 and not is_school_zone_3d:
          sb_top_r = [(x + 8.0 * _road_persp(yg + 21.0 * _road_persp(yg)), yg - 36.0 * _road_persp(yg)) for (x, yg) in zip([p[0] for p in gr_top_r], gr_ys_r)]
          sb_fill = (56, 189, 248, 34) if theme == "dark" else (148, 163, 184, 58)
          sb_rim = (125, 211, 252, 118) if theme == "dark" else (100, 116, 139, 132)
          for gk in range(gr_steps_r):
            sf = 0.5 * (gr_vis_r[gk] + gr_vis_r[gk + 1])
            if sf <= 0.10:
              continue
            da.polygon([sb_top_r[gk], sb_top_r[gk + 1], gr_top_r[gk + 1], gr_top_r[gk]], fill=(*sb_fill[:3], int(sb_fill[3] * sf)))
            da.line((sb_top_r[gk], sb_top_r[gk + 1]), fill=(*sb_rim[:3], int(sb_rim[3] * sf)), width=1)
          z_sm = 14.0 - (phase_m % 16.0)
          while z_sm < 120.0:
            ys_m = _z_m_to_y(z_sm)
            if horizon_y + 18.0 <= ys_m <= bot_y - 4.0:
              pm = _road_persp(ys_m)
              xm = _lane_x(road_r_off + 38.0, ys_m)
              if _stage_x_fade(xm) > 0.14:
                da.line((xm, ys_m - 21.0 * pm, xm + 8.0 * pm, ys_m - 57.0 * pm), fill=(148, 163, 184, 145) if theme == "dark" else (71, 85, 105, 155), width=max(1, int(2.4 * pm)))
            z_sm += 16.0

    # --- 3D KOREAN SCHOOL-ZONE STREETSCAPE (Anti-Skid Terracotta + Yellow Safety Fences + Trees + 30 Sign!) ---
    if is_school_zone_3d:
      sz_ys = [bot_y - (bot_y - horizon_y) * (k / 14.0) for k in range(15)]
      sz_l = [(_lane_x(road_l_off, y), y) for y in sz_ys]
      sz_r = [(_lane_x(road_r_off, y), y) for y in sz_ys]
      da.polygon(sz_l + list(reversed(sz_r)), fill=(185, 56, 44, 52) if theme == "dark" else (217, 102, 86, 56))
      y_curb_c = (250, 204, 21, 225)
      y_rail_c = (234, 179, 8, 210)
      for s_sgn, pts_e in ((-1, sz_l), (1, sz_r)):
        da.line([(x + s_sgn * 6.0 * _road_persp(y), y) for (x, y) in pts_e], fill=y_curb_c, width=6)
        da.line([(x + s_sgn * 14.0 * _road_persp(y), y - 16.0 * _road_persp(y)) for (x, y) in pts_e], fill=y_rail_c, width=3)
      z_sf = 12.0 - (phase_m % 14.0)
      while z_sf < 96.0:
        ys_f = _z_m_to_y(z_sf)
        if horizon_y + 18.0 <= ys_f <= bot_y - 6.0:
          pf = _road_persp(ys_f)
          for s_sgn, roff in ((-1, road_l_off), (1, road_r_off)):
            xf = _lane_x(roff, ys_f) + s_sgn * 14.0 * pf
            if 544.0 <= xf <= 1376.0:
              da.line((xf, ys_f, xf, ys_f - 18.0 * pf), fill=y_curb_c, width=max(1, int(3.0 * pf)))
              idx_t = int((phase_m + z_sf) / 14.0)
              if idx_t % 2 == 0 and 16.0 <= z_sf <= 68.0:
                tx = xf + s_sgn * 34.0 * pf
                tr = max(6.0, 20.0 * pf)
                da.line((tx, ys_f, tx, ys_f - 30.0 * pf), fill=(120, 53, 15, 210), width=max(2, int(4.5 * pf)))
                tc = (52, 211, 153, 210) if theme == "dark" else (34, 197, 94, 225)
                da.ellipse((tx - tr, ys_f - 38.0 * pf - tr, tx + tr, ys_f - 38.0 * pf + tr), fill=tc)
        z_sf += 14.0
      y_30 = _z_m_to_y(16.0)
      if horizon_y + 42.0 <= y_30 <= ego_tire_y - 52.0:
        p30 = _road_persp(y_30)
        cx30 = _road_center_x(y_30)
        rx30, ry30 = max(18.0, 40.0 * p30), max(8.0, 17.0 * p30)
        da.ellipse((cx30 - rx30, y_30 - ry30, cx30 + rx30, y_30 + ry30), outline=(255, 255, 255, 195), width=max(2, int(4 * p30)))
        stage_post_ui.append(lambda _x=cx30, _y=y_30, _sz=max(14, int(28 * p30)): self._text(d, (_x, _y), "30", fill="#FFFFFF", size=_sz, bold=True, anchor="mm"))
      if not (st.ts_red or st.ts_green or st.ts_left or st.cits_stop_active):
        sz_sx, sz_sy, sz_sw, sz_sh = 1134, 44, 226, 54
        reserved_ui_rects.append((sz_sx - 6, sz_sy - 6, sz_sw + 12, sz_sh + 12))
        def _draw_sz_pill(_x=sz_sx, _y=sz_sy, _w=sz_sw, _h=sz_sh) -> None:
          d.rounded_rectangle((_x, _y, _x + _w, _y + _h), radius=12, fill="#09111E" if theme == "dark" else "#FFFFFF", outline="#F59E0B", width=2)
          scx_s, scy_s = _x + 28, _y + _h // 2
          d.polygon([(scx_s, scy_s - 18), (scx_s - 19, scy_s + 14), (scx_s + 19, scy_s + 14)], fill="#FACC15", outline="#EF4444", width=3)
          self._text(d, (scx_s, scy_s + 4), "30", fill="#0F172A", size=13, bold=True, anchor="mm")
          self._text(d, (_x + 56, _y + 19), "어린이보호구역", fill="#F8FAFC" if theme == "dark" else "#0F172A", size=14, bold=True, anchor="lm")
          self._text(d, (_x + 56, _y + 37), "30 km/h 서행 · 방지턱 주의", fill="#FDE047" if theme == "dark" else "#B45309", size=11, bold=True, anchor="lm")
        stage_post_ui.append(_draw_sz_pill)

    # --- LAYER 1.5: Tesla-Style 3D Curved Tunnel Arches & Highway Light Poles (seamless backdrop horizon!) ---
    s_bend_mag = abs(far_shift - mid_shift * 1.6)
    has_curve_posts = (curve_mag >= 105.0 or s_bend_mag >= 110.0) and not is_stop_hold

    if st.adasis_tunnel_active and not is_stop_hold:
      # --- REALISTIC KOREAN 3-LANE NATM 3D TUNNEL TUBE (RGB-Blended Zero-Artifact Vault, Ceramic Tile Dado, Cached <0.6ms!) ---
      # Unified wide NATM highway tunnel cross-section relative to horizon eye-level:
      #   curb toe: wx=±406, wy=-344 | curb top: wx=±414..±452, wy=-322 | glazed tile dado: wx=±452, wy=-322..-178
      #   NATM elliptical concrete vault: wx=452*cos(th), wy=-178 + 360*sin(th) (th in [0, pi])
      def _tun_cx(base_cx: float, p_a: float, vx_off: float) -> float:
        y_fl = horizon_y + 344.0 * p_a
        if y_fl >= y_bend:
          return base_cx
        u_t = max(0.0, min(1.0, (y_bend - y_fl) / (y_bend - horizon_y)))
        return base_cx + vx_off * (u_t ** 1.62)

      def _tun_vault_pt(cx_a: float, p_a: float, theta: float) -> tuple[float, float]:
        wx_a = 452.0 * math.cos(theta)
        wy_a = -178.0 + 360.0 * math.sin(theta)
        return (cx_a + wx_a * p_a, horizon_y - wy_a * p_a)

      def _tun_full_arch(cx_a: float, p_a: float, n_arch: int = 24) -> list[tuple[float, float]]:
        y_curb = horizon_y + 322.0 * p_a
        pts_r: list[tuple[float, float]] = [(cx_a - 452.0 * p_a, y_curb)]
        for ak in range(n_arch + 1):
          th = math.pi * (1.0 - ak / n_arch)
          pts_r.append(_tun_vault_pt(cx_a, p_a, th))
        pts_r.append((cx_a + 452.0 * p_a, y_curb))
        return pts_r

      vx_t = _road_center_x(horizon_y + 10.0)
      vx_q = int(round((vx_t - cx_mid) / 16.0) * 16)
      tun_x0, tun_tw = stage_x0, stage_w  # locked 1:1 to unified 2x RGB stage (x=528..1392)!

      def _build_tunnel_tube_2x_rgb() -> Image.Image:
        tw, th_img = tun_tw, HUD_H
        cx_base = cx_mid - float(tun_x0)
        # Build directly at 2x RGB -> composite onto stage_base_2x with 88px feather ONCE -> cached 1.8ms copy per frame!
        if theme == "dark":
          c_near, c_mid, c_far = (11, 15, 23), (24, 31, 44), (72, 86, 108)
          c_portal_edge, c_portal_mid, c_portal_core = (146, 174, 206), (206, 224, 242), (242, 248, 255)
          tile_near, tile_mid, tile_far = (74, 84, 100), (54, 65, 82), (118, 134, 156)
          curb_face, curb_top, curb_hi = (40, 48, 62), (62, 74, 92), (156, 174, 198)
          lamp_tint = (255, 208, 132)
        else:
          c_near, c_mid, c_far = (26, 33, 45), (46, 56, 72), (108, 122, 142)
          c_portal_edge, c_portal_mid, c_portal_core = (176, 198, 224), (224, 236, 248), (250, 253, 255)
          tile_near, tile_mid, tile_far = (164, 174, 188), (124, 136, 152), (178, 192, 210)
          curb_face, curb_top, curb_hi = (78, 88, 104), (114, 126, 144), (218, 228, 240)
          lamp_tint = (255, 218, 152)

        tube_rgb2 = Image.new("RGB", (tw, th_img), c_near)
        dt2 = ImageDraw.Draw(tube_rgb2, "RGBA")

        def _s2(pts: Any) -> Any:
          return pts

        # 22 smooth geometric depth slices from close foreground (p=1.42) to distant arched exit portal (p=0.135)
        n_slices = 22
        p_near_s, p_far_s = 1.42, 0.135
        p_slices = [p_near_s * ((p_far_s / p_near_s) ** (i / float(n_slices - 1))) for i in range(n_slices)]
        n_arch = 24
        vault_rings: list[list[tuple[float, float]]] = []
        for pv in p_slices:
          cx_p = _tun_cx(cx_base, pv, float(vx_q))
          vault_rings.append([_tun_vault_pt(cx_p, pv, math.pi * (1.0 - ak / n_arch)) for ak in range(n_arch + 1)])

        # 1) Smooth cylindrically-lit NATM concrete vault panels (2x SSAA per-quad depth + lamp + crown shadow + bloom!)
        for si in range(n_slices - 1):
          frac = si / max(1.0, float(n_slices - 2))
          if frac < 0.56:
            base_c = _lerp_rgb(c_near, c_mid, frac / 0.56)
          else:
            base_c = _lerp_rgb(c_mid, c_far, (frac - 0.56) / 0.44)
          exit_boost = (frac ** 2.45) * 0.42
          r_out = vault_rings[si]
          r_in = vault_rings[si + 1]
          for ak in range(n_arch):
            deg = 180.0 * (1.0 - (ak + 0.5) / n_arch)
            lamp_w = math.exp(-((deg - 130.0) / 18.0) ** 2) + math.exp(-((deg - 50.0) / 18.0) ** 2)
            crown_dim = 1.0 - 0.20 * math.exp(-((deg - 90.0) / 19.0) ** 2)
            tile_bounce = 0.12 * (math.exp(-((deg - 172.0) / 16.0) ** 2) + math.exp(-((deg - 8.0) / 16.0) ** 2))
            br = crown_dim + tile_bounce * (1.0 - 0.4 * frac)
            qr = min(255, int(base_c[0] * br + lamp_tint[0] * 0.13 * lamp_w * (1.0 - 0.35 * frac) + c_portal_mid[0] * exit_boost))
            qg = min(255, int(base_c[1] * br + lamp_tint[1] * 0.12 * lamp_w * (1.0 - 0.35 * frac) + c_portal_mid[1] * exit_boost))
            qb = min(255, int(base_c[2] * br + lamp_tint[2] * 0.09 * lamp_w * (1.0 - 0.35 * frac) + c_portal_mid[2] * exit_boost))
            dt2.polygon(_s2([r_out[ak], r_out[ak + 1], r_in[ak + 1], r_in[ak]]), fill=(qr, qg, qb))

        # 2) Iconic Korean Lower Glazed Ceramic Tile Side Walls (타일 내벽) + Raised 3D Concrete Emergency Curbs (보도/연석)!
        for t_side in (-1, 1):
          for si in range(n_slices - 1):
            p0, p1 = p_slices[si], p_slices[si + 1]
            cx0, cx1 = _tun_cx(cx_base, p0, float(vx_q)), _tun_cx(cx_base, p1, float(vx_q))
            frac = si / max(1.0, float(n_slices - 2))
            if frac < 0.55:
              tc = _lerp_rgb(tile_near, tile_mid, frac / 0.55)
            else:
              tc = _lerp_rgb(tile_mid, tile_far, (frac - 0.55) / 0.45)
            cf = _lerp_rgb(curb_face, c_far, frac * 0.65)
            ct = _lerp_rgb(curb_top, c_portal_edge, frac * 0.55)
            y_bot0, y_bot1 = horizon_y + 322.0 * p0, horizon_y + 322.0 * p1
            y_top0, y_top1 = horizon_y + 178.0 * p0, horizon_y + 178.0 * p1
            x_w0, x_w1 = cx0 + t_side * 452.0 * p0, cx1 + t_side * 452.0 * p1
            y_mid0, y_mid1 = 0.5 * (y_bot0 + y_top0), 0.5 * (y_bot1 + y_top1)
            tc_hi = tuple(min(255, int(v * 1.12)) for v in tc)
            tc_lo = tuple(max(0, int(v * 0.86)) for v in tc)
            dt2.polygon(_s2([(x_w0, y_top0), (x_w1, y_top1), (x_w1, y_mid1), (x_w0, y_mid0)]), fill=tc_hi)
            dt2.polygon(_s2([(x_w0, y_mid0), (x_w1, y_mid1), (x_w1, y_bot1), (x_w0, y_bot0)]), fill=tc_lo)
            x_ct0, x_ct1 = cx0 + t_side * 414.0 * p0, cx1 + t_side * 414.0 * p1
            x_fl0, x_fl1 = cx0 + t_side * 406.0 * p0, cx1 + t_side * 406.0 * p1
            y_ct0, y_ct1 = horizon_y + 324.0 * p0, horizon_y + 324.0 * p1
            y_fl0, y_fl1 = horizon_y + 344.0 * p0, horizon_y + 344.0 * p1
            dt2.polygon(_s2([(x_w0, y_bot0), (x_w1, y_bot1), (x_ct1, y_ct1), (x_ct0, y_ct0)]), fill=ct)
            dt2.polygon(_s2([(x_ct0, y_ct0), (x_ct1, y_ct1), (x_fl1, y_fl1), (x_fl0, y_fl0)]), fill=cf)
          dado_cap = [(_tun_cx(cx_base, pv, float(vx_q)) + t_side * 452.0 * pv, horizon_y + 178.0 * pv) for pv in p_slices]
          dado_mid = [(_tun_cx(cx_base, pv, float(vx_q)) + t_side * 452.0 * pv, horizon_y + 250.0 * pv) for pv in p_slices]
          curb_lip = [(_tun_cx(cx_base, pv, float(vx_q)) + t_side * 414.0 * pv, horizon_y + 324.0 * pv) for pv in p_slices]
          dt2.line(_s2(dado_cap), fill=(14, 20, 30, 170), width=3)
          dt2.line(_s2(dado_mid), fill=(*curb_hi, 75), width=1)
          dt2.line(_s2(curb_lip), fill=(*curb_hi, 225), width=2)

        # 3) Distant Sunlit Arched Horseshoe Exit Portal + Multi-Ring Daylight Atmospheric Bloom!
        cx_end = _tun_cx(cx_base, p_far_s, float(vx_q))
        portal_outer = _tun_full_arch(cx_end, p_far_s * 1.18, n_arch=24)
        portal_main = _tun_full_arch(cx_end, p_far_s, n_arch=24)
        portal_inner = _tun_full_arch(cx_end, p_far_s * 0.72, n_arch=20)
        dt2.polygon(_s2(portal_outer), fill=(*c_portal_edge, 78))
        dt2.polygon(_s2(portal_main), fill=(*c_portal_mid, 240))
        dt2.polygon(_s2(portal_inner), fill=(*c_portal_core, 248))
        ex_r = 78.0
        dt2.ellipse(_s2((cx_end - ex_r, horizon_y - 24, cx_end + ex_r, horizon_y + 44)), fill=(*c_portal_mid, 42))

        # 4) Continuous Perspective Ceiling Light Channels & Warm LED Rail Glows (2x SSAA!)
        for th_l in (math.radians(130.0), math.radians(50.0)):
          r_pts = _s2([_tun_vault_pt(_tun_cx(cx_base, pv, float(vx_q)), pv, th_l) for pv in p_slices])
          dt2.line(r_pts, fill=(*lamp_tint, 44), width=14)
          dt2.line(r_pts, fill=(18, 24, 34, 155), width=5)
          dt2.line(r_pts, fill=(*lamp_tint, 138), width=3)
          dt2.line(r_pts, fill=(255, 248, 232, 165), width=1)

        # 5) Bake crisp dark tunnel asphalt directly onto tube_rgb2 BEFORE horizontal edge feathering!
        tun_fl_l = [(_tun_cx(cx_base, pv, float(vx_q)) - 406.0 * pv, horizon_y + 344.0 * pv) for pv in p_slices]
        tun_fl_r = [(_tun_cx(cx_base, pv, float(vx_q)) + 406.0 * pv, horizon_y + 344.0 * pv) for pv in p_slices]
        fl_poly = tun_fl_l + list(reversed(tun_fl_r))
        grad_rgb2, grad_a2 = self._get_stage_vgrad_2x(
          ("deck_tun_v5", theme), stage_w, stage_h, stage_y0, horizon_y, bot_y,
          (24, 29, 39) if theme == "dark" else (48, 56, 68),
          (17, 22, 31) if theme == "dark" else (38, 46, 58),
          (12, 17, 26) if theme == "dark" else (34, 42, 54),
          250, mid_t=0.52, fade_start=0.82, fade_pow=1.55, scale=1,
        )
        m2_t = Image.new("L", (stage_w, stage_h), 0)
        ImageDraw.Draw(m2_t).polygon([(x, y - stage_y0) for (x, y) in fl_poly], fill=255)
        cm2_t = ImageChops.darker(m2_t, grad_a2) if grad_a2 is not None else m2_t
        tube_rgb2.paste(grad_rgb2, (0, stage_y0), cm2_t)

        # 6) Bake 88px horizontal S-curve feather straight onto stage_base_2x -> cached RGB
        feather_w2 = 88
        tw2 = tw
        f_mask = Image.new("L", (tw2, 1), 255)
        fpx = [255] * tw2
        for fx_i in range(feather_w2):
          u_f = fx_i / float(feather_w2)
          v_a = int(round(255.0 * (u_f * u_f * (3.0 - 2.0 * u_f))))
          fpx[fx_i] = v_a
          fpx[tw2 - 1 - fx_i] = v_a
        f_mask.putdata(fpx)
        out_2x = stage_base_2x.copy()
        out_2x.paste(tube_rgb2, (0, 0), f_mask.resize((tw2, th_img), Image.Resampling.NEAREST))
        return out_2x

      tun_tube_2x = self._sprite(("tun_tube_1x_v1", theme, vx_q), _build_tunnel_tube_2x_rgb)
      da.replace_canvas(tun_tube_2x.copy())

      # 6) Speed-Synced Architectural Vault Lining Joints + Ceramic Tile Seams + Bright LED Ceiling Bars + Cat's-Eyes + 비상!
      tun_stride = 18.0
      z_tuns: list[tuple[int, float]] = []
      base_slot = int(math.floor(phase_m / tun_stride))
      slot_idx = base_slot
      while True:
        z_t = 12.2 + (slot_idx * tun_stride - phase_m)
        if z_t >= 156.0:
          break
        if z_t >= 11.0:
          z_tuns.append((slot_idx, z_t))
        slot_idx += 1
      for ring_id, zt in reversed(z_tuns):
        yt = horizon_y - 22.0 + (12.0 / max(10.5, zt)) * (bot_y - horizon_y + 22.0)
        if not (horizon_y + 6.0 <= yt <= bot_y + 44.0):
          continue
        yt_c = min(bot_y, yt)
        pt = (yt - horizon_y) / max(1.0, (bot_y - horizon_y))
        pt = 0.16 + 0.84 * (max(0.0, pt) ** 1.08)
        tt = _road_t(yt_c)
        al_t = int(round(235 * (1.0 - max(0.0, (tt - 0.74) / 0.26) ** 1.35)))
        if al_t <= 14:
          continue
        cx_r = _tun_cx(cx_mid, pt, float(vx_q))
        if 904.0 * pt < 108.0:
          continue
        # Refined architectural concrete lining joint (subtle recessed shadow + soft rim — sleek, never heavy cartoon hoop!)
        rib_raw = _tun_full_arch(cx_r, pt, n_arch=14)
        rib_pts = [(max(562.0, min(1358.0, x)), min(bot_y, y)) for (x, y) in rib_raw]
        rib_w = max(1, int(4.6 * pt))
        off_y = max(1.0, 1.8 * pt)
        da.line([(x, y - off_y) for (x, y) in rib_pts], fill=(6, 9, 15, int(al_t * 0.52)), width=rib_w + 1)
        da.line(rib_pts, fill=(32, 40, 54, int(al_t * 0.56)) if theme == "dark" else (48, 58, 74, int(al_t * 0.54)), width=rib_w)
        da.line([(x, y + off_y) for (x, y) in rib_pts], fill=(158, 178, 204, int(al_t * 0.34)), width=1)

        # Crisp vertical ceramic tile panel seam lines along both lower tiled walls (strong real-speed depth cue!)
        y_dt0 = horizon_y + 178.0 * pt
        y_dt1 = min(bot_y, horizon_y + 322.0 * pt)
        if y_dt1 - y_dt0 >= 8.0:
          for t_side in (-1, 1):
            xw_t = cx_r + t_side * 452.0 * pt
            if 570.0 <= xw_t <= 1350.0:
              da.line((xw_t, y_dt0, xw_t, y_dt1), fill=(20, 28, 40, int(al_t * 0.44)), width=max(1, int(2.2 * pt)))

        # Dual Recessed Warm-White/Golden LED Tunnel Ceiling Light Fixtures rushing smoothly along 130° & 50° rails!
        for th_a, th_b in ((math.radians(135.0), math.radians(125.0)), (math.radians(55.0), math.radians(45.0))):
          p0 = _tun_vault_pt(cx_r, pt, th_a)
          p1 = _tun_vault_pt(cx_r, pt, th_b)
          mx_l, my_l = 0.5 * (p0[0] + p1[0]), 0.5 * (p0[1] + p1[1])
          if 574.0 <= mx_l <= 1346.0 and 4.0 <= my_l <= bot_y - 24.0:
            hr_w, hr_h = max(10.0, 36.0 * pt), max(6.0, 20.0 * pt)
            da.ellipse((mx_l - hr_w, my_l - hr_h, mx_l + hr_w, my_l + hr_h), fill=(255, 208, 124, int(al_t * 0.30)))
            da.line((p0, p1), fill=(255, 214, 134, int(al_t * 0.88)), width=max(3, int(9.5 * pt)))
            da.line((p0, p1), fill=(255, 252, 240, min(255, int(al_t * 0.99))), width=max(2, int(4.2 * pt)))

        # Crisp reflective yellow (left) & white (right) cat's-eye curb studs (표지병) seated squarely on curb lip!
        y_st = horizon_y + 324.0 * pt
        if horizon_y + 12.0 <= y_st <= bot_y - 4.0:
          for w_s in (-1, 1):
            wx_b = cx_r + w_s * 414.0 * pt
            if 568.0 <= wx_b <= 1352.0:
              stud_r = max(1.6, 3.6 * pt)
              stud_c = (250, 204, 21, min(255, al_t)) if w_s < 0 else (248, 250, 252, min(255, al_t))
              if w_s < 0:
                da.ellipse((wx_b - stud_r * 2.4, y_st - stud_r * 1.6, wx_b + stud_r * 2.4, y_st + stud_r * 1.6), fill=(250, 204, 21, int(al_t * 0.28)))
              da.ellipse((wx_b - stud_r * 1.4, y_st - stud_r, wx_b + stud_r * 1.4, y_st + stud_r), fill=stud_c)

        # Backlit Korean "비상" Green Emergency Exit Wall Sign locked physically to every 2nd wall panel on right tile dado!
        xr_w = cx_r + 448.0 * pt
        ey_s = horizon_y + 248.0 * pt
        if (ring_id % 2 == 1) and 0.34 <= pt <= 0.80 and ey_s <= bot_y - 20.0 and xr_w < 1346.0:
          ew_s = max(22.0, 46.0 * pt)
          eh_s = max(13.0, 24.0 * pt)
          ex_s = xr_w - ew_s * 0.28
          da.ellipse((ex_s - ew_s * 0.95, ey_s - eh_s * 1.2, ex_s + ew_s * 0.95, ey_s + eh_s * 1.2), fill=(16, 224, 148, int(al_t * 0.30)))
          da.rounded_rectangle((ex_s - ew_s * 0.5, ey_s - eh_s * 0.5, ex_s + ew_s * 0.5, ey_s + eh_s * 0.5), radius=3, fill=(5, 148, 94, int(al_t * 0.98)), outline=(167, 243, 208, min(255, al_t)), width=1)
          if pt >= 0.42:
            stage_post_ui.append(lambda _x=ex_s, _y=ey_s, _sz=max(10, int(14 * pt)): self._text(d, (_x, _y), "비상", fill="#ECFDF5", size=_sz, bold=True, anchor="mm"))
    elif not is_stop_hold and not toll_arch_active and not is_urban_special and st.v_kph >= 25.0:
      # Ultra-lightweight Tesla-Style 3D Minimalist Roadside Highway Light Poles + Delineator Reflector Posts!
      pole_stride = 34.0
      z_poles: list[float] = []
      z_lp = 24.0 - (phase_m % pole_stride)
      while z_lp < 142.0:
        if z_lp >= 20.0:
          z_poles.append(z_lp)
        z_lp += pole_stride
      mast_rgb = (78, 96, 124) if theme == "dark" else (112, 128, 150)
      lamp_rgb = (255, 232, 184) if theme == "dark" else (248, 250, 252)
      for zp in reversed(z_poles):
        yp = _z_m_to_y(zp)
        if not (horizon_y + 14.0 <= yp <= 348.0):
          continue
        pp = _road_persp(yp)
        tp = _road_t(yp)
        al_p = int(round(205 * (1.0 - max(0.0, (tp - 0.65) / 0.35) ** 1.3)))
        if al_p <= 16:
          continue
        pole_h = max(24.0, 122.0 * pp)
        arm_l = max(8.0, 32.0 * pp)
        mw = max(1, int(3.8 * pp))
        for p_side in (-1, 1):
          if tbt_branch_active and tbt_branch_side == p_side:
            continue
          if p_side < 0 and not true_left_edge:
            continue
          if p_side > 0 and not true_right_edge:
            continue
          pole_off = (road_l_off - 36.0) if p_side < 0 else (road_r_off + 46.0)
          xp = _lane_x(pole_off, yp)
          if not (544.0 <= xp <= 1376.0):
            continue
          y_top = max(86.0, yp - pole_h)
          x_tip = xp - p_side * arm_l
          da._touch_y(y_top - 12.0, yp + 6.0)
          da.ellipse((xp - 6 * pp, yp - 2, xp + 6 * pp, yp + 3), fill=(0, 0, 0, int(al_p * 0.42)))
          da.line((xp, yp, xp, y_top + 6 * pp), fill=(*mast_rgb, al_p), width=mw)
          da.line([(xp, y_top + 6 * pp), (xp - p_side * arm_l * 0.35, y_top), (x_tip, y_top + 2 * pp)], fill=(*mast_rgb, al_p), width=max(1, mw - 1))
          if theme == "dark":
            hr = max(3.0, 9.5 * pp)
            da.ellipse((x_tip - hr, y_top + 2 * pp - hr * 0.7, x_tip + hr, y_top + 2 * pp + hr * 0.7), fill=(255, 214, 140, int(al_p * 0.30)))
          lr = max(1.5, 3.2 * pp)
          da.ellipse((x_tip - lr, y_top + 2 * pp - lr * 0.7, x_tip + lr, y_top + 2 * pp + lr * 0.7), fill=(*lamp_rgb, min(255, al_p + 25)))
      # Compact glowing roadside delineator reflector posts midway between streetlamps on highways
      if st.v_kph >= 55.0 and not has_curve_posts and not use_dyn_lanes:
        del_stride = 17.0
        z_d = 18.0 - (phase_m % del_stride)
        while z_d < 120.0:
          yd = _z_m_to_y(z_d)
          if horizon_y + 18.0 <= yd <= 350.0:
            pd = _road_persp(yd)
            td = _road_t(yd)
            al_d = int(round(190 * (1.0 - max(0.0, (td - 0.60) / 0.40) ** 1.3)))
            if al_d > 18:
              dh = max(6.0, 20.0 * pd)
              for d_side in (-1, 1):
                if tbt_branch_active and tbt_branch_side == d_side:
                  continue
                xd = _lane_x(d_side * 424.0, yd)
                if 540.0 <= xd <= 1380.0:
                  da.line((xd, yd, xd, yd - dh), fill=(116, 134, 160, al_d), width=max(1, int(2.6 * pd)))
                  ref_c = (250, 204, 21, min(255, al_d + 40)) if d_side < 0 else (241, 245, 249, min(255, al_d + 40))
                  rr = max(1.2, 2.4 * pd)
                  da.ellipse((xd - rr, yd - dh - rr * 0.5, xd + rr, yd - dh + rr * 1.5), fill=ref_c)
          z_d += del_stride

    # Subtle 3D Road-Surface Painted Perspective Lane Arrows (↑ / ↗ / ↖) on Expressways & IC Approaches!
    if tbt_branch_active and not is_stop_hold:
      arr_stride = 38.0
      z_a = 24.0 - (phase_m % arr_stride)
      arr_rgb = (226, 236, 248) if theme == "dark" else (255, 255, 255)
      while z_a < 105.0:
        ya = _z_m_to_y(z_a)
        if horizon_y + 38.0 <= ya <= 340.0:
          pa = _road_persp(ya)
          al_a = int(round((112 if theme == "dark" else 165) * (1.0 - max(0.0, (_road_t(ya) - 0.55) / 0.45))))
          if al_a > 16:
            # Straight-ahead painted arrow in opposite adjacent lane (shows straight vs exit bifurcation clearly!)
            opp_s = -tbt_branch_side
            xa_s = _lane_x(opp_s * 296.0, ya)
            if 560.0 <= xa_s <= 1360.0:
              aw = max(6.0, 22.0 * pa)
              ah = max(10.0, 34.0 * pa)
              da.line((xa_s, ya + ah * 0.45, xa_s, ya - ah * 0.25), fill=(*arr_rgb, al_a), width=max(2, int(5.5 * pa)))
              da.polygon([(xa_s, ya - ah * 0.58), (xa_s - aw * 0.55, ya - ah * 0.14), (xa_s + aw * 0.55, ya - ah * 0.14)], fill=(*arr_rgb, al_a))
        z_a += arr_stride

    # --- LAYER 2: 3D Perspective Outer Guardrail + Roadside Curve Chevron Posts (IC & S-Curves!) ---
    if has_curve_posts:
      dom_turn_sgn = 1 if (far_shift if abs(far_shift) >= abs(mid_shift) else mid_shift) >= 0 else -1
      # Sleek metallic 3D outer guardrail rail along strong sharp bends!
      if curve_mag >= 140.0:
        gr_off = -dom_turn_sgn * 432.0
        gr_col = (148, 163, 184) if theme == "dark" else (100, 116, 139)
        gr_hi = (226, 232, 240) if theme == "dark" else (248, 250, 252)
        gr_steps = 20
        gr_pts: list[tuple[float, float]] = []
        for gk in range(gr_steps + 1):
          yg = 358.0 - (358.0 - (horizon_y + 18.0)) * (gk / gr_steps)
          pg = _road_persp(yg)
          xg = _lane_x(gr_off, yg)
          gr_pts.append((xg, yg - 12.0 * pg))
        for gk in range(gr_steps):
          xm0, ym0 = gr_pts[gk]
          xm1, ym1 = gr_pts[gk + 1]
          if not (542.0 <= xm0 <= 1378.0 and 542.0 <= xm1 <= 1378.0):
            continue
          pg = _road_persp(ym0)
          t_g = _road_t(ym0)
          al_g = int(round(195 * (1.0 - max(0.0, (t_g - 0.65) / 0.35) ** 1.3)))
          if al_g > 15:
            da.line((gr_pts[gk], gr_pts[gk + 1]), fill=(*gr_col, al_g), width=max(2, int(6.0 * pg)))
            da.line(((xm0, ym0 - 1.5 * pg), (xm1, ym1 - 1.5 * pg)), fill=(*gr_hi, int(al_g * 0.72)), width=max(1, int(1.8 * pg)))

      chev_col = (251, 113, 133, 255) if curve_mag >= 205.0 else ((250, 204, 21, 255) if is_sharp_curve else (56, 189, 248, 255))
      board_bg = (13, 20, 34, 248) if theme == "dark" else (15, 23, 42, 244)
      pole_col = (120, 138, 162, 225)
      stride_c = 17.5
      z_posts: list[float] = []
      z_p = 19.0 - (phase_m % stride_c)
      while z_p < 132.0:
        if z_p >= 17.5:
          z_posts.append(z_p)
        z_p += stride_c
      # Draw far-to-near for true 3D depth sorting
      for zp in reversed(z_posts):
        yc_g = _z_m_to_y(zp)
        if not (horizon_y + 18.0 <= yc_g <= 346.0):
          continue
        # Detect local curve bend direction at yc_g (handles S-curves dynamically!)
        local_dx = _road_center_x(max(horizon_y, yc_g - 32.0)) - _road_center_x(min(bot_y, yc_g + 16.0))
        local_sgn = (1 if local_dx >= 0 else -1) if abs(local_dx) >= 14.0 else dom_turn_sgn
        if tbt_branch_active and (-local_sgn == tbt_branch_side):
          continue
        persp_c = _road_persp(yc_g)
        cx_c = _lane_x(-local_sgn * 436.0, yc_g)
        if not (548.0 <= cx_c <= 1372.0):
          continue
        pw_s = max(18.0, 50.0 * persp_c)
        ph_s = max(14.0, 35.0 * persp_c)
        pole_h = max(9.0, 24.0 * persp_c)
        # Soft ground shadow under pole
        da.ellipse((cx_c - pw_s * 0.45, yc_g - 3, cx_c + pw_s * 0.45, yc_g + 4), fill=(0, 0, 0, 120))
        # Vertical metallic pole
        da.line((cx_c, yc_g, cx_c, yc_g - pole_h), fill=pole_col, width=max(2, int(3.8 * persp_c)))
        # Subtle colored aura behind reflective board
        by_mid = yc_g - pole_h - ph_s * 0.48
        da.rounded_rectangle(
          (cx_c - pw_s * 0.62, by_mid - ph_s * 0.60, cx_c + pw_s * 0.62, by_mid + ph_s * 0.60),
          radius=max(4, int(6 * persp_c)),
          fill=(chev_col[0], chev_col[1], chev_col[2], 38),
        )
        # High-contrast reflective chevron plaque mounted on top of pole
        da.rounded_rectangle(
          (cx_c - pw_s * 0.56, by_mid - ph_s * 0.52, cx_c + pw_s * 0.56, by_mid + ph_s * 0.52),
          radius=max(3, int(5 * persp_c)),
          fill=board_bg, outline=chev_col, width=max(1, int(2.8 * persp_c)),
        )
        # Bold double reflective chevron (>>) on sharp corners, single (>) on medium curves
        offs = (-0.19, 0.17) if (curve_mag >= 155.0 or s_bend_mag >= 130.0) else (0.0,)
        for ox_f in offs:
          ox = cx_c + local_sgn * pw_s * ox_f
          da.line([
            (ox - local_sgn * pw_s * 0.17, by_mid - ph_s * 0.30),
            (ox + local_sgn * pw_s * 0.16, by_mid),
            (ox - local_sgn * pw_s * 0.17, by_mid + ph_s * 0.30),
          ], fill=chev_col, width=max(2, int(5.0 * persp_c)))

    # --- LAYER 4 HELPER: Sleek Single-Line Genesis/ccNC Coral-Pink Guidance Ribbon ---
    def _draw_tbt_pink_ribbon() -> None:
      if not pink_ribbon_active or "mid" not in tbt_ramp_state:
        return
      r_mid = tbt_ramp_state["mid"]
      r_in = tbt_ramp_state["inner"]
      r_out = tbt_ramp_state["outer"]
      r_steps = tbt_ramp_state["steps"]
      y_nose_r = float(tbt_ramp_state["y_nose"])
      y_ramp_end = float(tbt_ramp_state["y_end"])
      sgn = int(tbt_ramp_state["sgn"])

      def _sample_pts(pts: list[tuple[float, float]], yr: float) -> float:
        u_r = max(0.0, min(1.0, (bot_y - yr) / max(1.0, (bot_y - y_ramp_end))))
        idx_f = u_r * r_steps
        i0 = min(r_steps - 1, int(idx_f))
        frac = idx_f - i0
        return pts[i0][0] * (1.0 - frac) + pts[i0 + 1][0] * frac

      # Start cleanly beneath the EV4 chassis (never leaking below the GAP 3 bottom pill!)
      y_start = 390.0
      x_start = _road_center_x(y_start)
      x_mid_nose = _sample_pts(r_mid, y_nose_r)
      # Match actual ramp tangent right at y_nose (prevents any jog between entry arc and ramp centerline!)
      y_probe = max(y_ramp_end, y_nose_r - 20.0)
      raw_slope_per_px = (_sample_pts(r_mid, y_probe) - x_mid_nose) / max(1.0, (y_nose_r - y_probe))
      dx_total = x_mid_nose - x_start
      dy_entry = max(24.0, y_start - y_nose_r)
      if abs(dx_total) > 1.0:
        m_end_raw = raw_slope_per_px * dy_entry
        k_slope = max(0.20, min(1.45, m_end_raw / dx_total)) if (m_end_raw * dx_total > 0.0) else 0.35
        m_end = k_slope * dx_total
      else:
        m_end = 0.0

      rib_steps = 44
      rib_c: list[tuple[float, float, float]] = []

      for rk in range(rib_steps + 1):
        u = rk / rib_steps
        yr = y_start - (y_start - y_ramp_end) * u
        p_r = _road_persp(yr)
        x_in_r = _sample_pts(r_in, yr)
        x_mid_r = _sample_pts(r_mid, yr)
        x_out_r = _sample_pts(r_out, yr)
        lane_hw_r = 0.5 * abs(x_out_r - x_in_r)

        if yr >= y_nose_r:
          # Strictly monotonic C1 cubic Hermite arc from EV4 center smoothly into exit ramp center!
          s = max(0.0, min(1.0, (y_start - yr) / dy_entry))
          x_rib = x_start + dx_total * (3.0 * (s ** 2) - 2.0 * (s ** 3)) + m_end * ((s ** 3) - (s ** 2))
          hw = max(8.0, min(46.0 * p_r, lane_hw_r * 0.52) * (0.86 + 0.14 * s))
        else:
          # Rides dead-center inside the single 1-lane exit ramp with clean equal dark-asphalt margins on both sides!
          peel_r = max(0.0, min(1.0, (y_nose_r - yr) / max(1.0, y_nose_r - y_ramp_end)))
          x_rib = x_mid_r
          hw = max(5.5, min(44.0 * p_r, lane_hw_r * 0.56) * (1.0 - 0.30 * peel_r))

        x_rib = max(544.0, min(1376.0, x_rib))
        rib_c.append((x_rib, yr, hw))

      # 6-pass binomial smoothing on ribbon centerline across y_nose -> 100% seamless single liquid arc (zero jog!)
      for _ in range(6):
        sm_c = [rib_c[0]]
        for rk in range(1, rib_steps):
          xr = 0.25 * rib_c[rk - 1][0] + 0.50 * rib_c[rk][0] + 0.25 * rib_c[rk + 1][0]
          yr_k = rib_c[rk][1]
          if yr_k <= y_nose_r:
            xi_k = _sample_pts(r_in, yr_k)
            xo_k = _sample_pts(r_out, yr_k)
            lo_x, hi_x = min(xi_k, xo_k), max(xi_k, xo_k)
            pad_x = 0.24 * (hi_x - lo_x)
            xr = max(lo_x + pad_x, min(hi_x - pad_x, xr))
          sm_c.append((xr, yr_k, rib_c[rk][2]))
        sm_c.append(rib_c[-1])
        rib_c = sm_c

      def _build_ribbon_poly(centers: list[tuple[float, float, float]], w_scale: float = 1.0) -> list[tuple[float, float]]:
        lp: list[tuple[float, float]] = []
        rp: list[tuple[float, float]] = []
        n_c = len(centers)
        for ci, (xc, yc, hw) in enumerate(centers):
          x_prev, y_prev, _ = centers[max(0, ci - 1)]
          x_next, y_next, _ = centers[min(n_c - 1, ci + 1)]
          dx_t, dy_t = x_next - x_prev, y_next - y_prev
          slope_boost = min(1.32, math.hypot(dx_t, dy_t) / max(1.0, abs(dy_t)))
          hw_eff = hw * w_scale * (0.78 + 0.22 * slope_boost)
          # Clamp gently inside ramp borders once past y_nose so ribbon NEVER pokes outside white road edges
          if yc <= y_nose_r:
            x_in_c = _sample_pts(r_in, yc)
            x_out_c = _sample_pts(r_out, yc)
            max_hw = max(4.0, 0.44 * abs(x_out_c - x_in_c)) * (1.16 if w_scale > 1.05 else 1.0)
            hw_eff = min(hw_eff, max_hw)
          lp.append((xc - hw_eff, yc))
          rp.append((xc + hw_eff, yc))
        return lp + list(reversed(rp))

      # 1) Single merged tight-cropped pass: soft coral bloom + sleek single hero ribbon
      _paste_vgrad_layers(
        [
          (_build_ribbon_poly(rib_c, 1.32), 78 if theme == "dark" else 56),
          (_build_ribbon_poly(rib_c, 1.00), 255),
        ],
        ("pink_single", theme),
        (255, 124, 156), (250, 76, 122), (218, 46, 96),
        234 if theme == "dark" else 224, mid_t=0.52, fade_start=0.68, fade_pow=1.45,
      )
      # 2) Subtle bright specular center sheen strip along the single ribbon
      sheen_end = int(rib_steps * 0.80)
      sheen_pts = _build_ribbon_poly(rib_c[: sheen_end + 1], 0.20)
      da.polygon(sheen_pts, fill=(255, 228, 238, 114 if theme == "dark" else 108))

      # 3) Animated flowing crisp white directional chevrons gliding smoothly along the single arc!
      flow_shift = (phase_m * 0.52) % 8.5
      for base_k in (4.0, 12.5, 21.0, 29.5):
        kf = base_k + flow_shift
        if kf < 5.0 or kf > rib_steps - 6.0:
          continue
        ki = int(kf)
        fr = kf - ki
        xc = rib_c[ki][0] * (1.0 - fr) + rib_c[ki + 1][0] * fr
        yc_r = rib_c[ki][1] * (1.0 - fr) + rib_c[ki + 1][1] * fr
        hw = rib_c[ki][2] * (1.0 - fr) + rib_c[ki + 1][2] * fr
        xn, yn_r, _ = rib_c[min(rib_steps, ki + 2)]
        dx_r, dy_r = xn - xc, yn_r - yc_r
        mag = math.hypot(dx_r, dy_r) or 1.0
        ux, uy = dx_r / mag, dy_r / mag
        px_n, py_n = -uy, ux
        t_ch = _road_t(yc_r)
        al_ch = int(round(240 * (1.0 - max(0.0, (t_ch - 0.64) / 0.36) ** 1.35)))
        if al_ch <= 24:
          continue
        c_sz = min(hw, 26.0)
        tip = (xc + ux * c_sz * 0.48, yc_r + uy * c_sz * 0.48)
        lpt = (xc - ux * c_sz * 0.22 + px_n * c_sz * 0.52, yc_r - uy * c_sz * 0.22 + py_n * c_sz * 0.52)
        rpt = (xc - ux * c_sz * 0.22 - px_n * c_sz * 0.52, yc_r - uy * c_sz * 0.22 - py_n * c_sz * 0.52)
        da.line([lpt, tip, rpt], fill=(255, 255, 255, al_ch), width=max(2, int(c_sz * 0.14)))

    # --- LAYER 5 HELPER: True 3D Embossed Convex Speed Bump + Korean Road Approach Triangles (▲ ▲ ▲) ---
    def _draw_road_speed_bump() -> None:
      if eff_cam_type != 22 or eff_cam_dist <= 0 or eff_cam_dist > 150 or is_stop_hold:
        return
      t_b = min(1.0, max(0.0, (eff_cam_dist / 145.0) ** 0.62))
      by = 326.0 - (326.0 - (horizon_y + 34.0)) * t_b
      persp_b = _road_persp(by)
      cx_b = _road_center_x(by)
      hw_b = ego_lane_hw * 0.90 * persp_b
      h_b = max(9.0, 28.0 * persp_b)

      # 1) Korean road-surface painted white approach triangles (▲ ▲ ▲) just before the speed bump!
      tri_y = by + h_b * 1.45
      if tri_y < 360.0:
        p_t = _road_persp(tri_y)
        cx_t = _road_center_x(tri_y)
        tri_w = max(7.0, 22.0 * p_t)
        tri_h = max(8.0, 22.0 * p_t)
        tri_col = (241, 245, 249, 185) if theme == "dark" else (255, 255, 255, 232)
        for t_off in (-0.54, 0.0, 0.54):
          tx = cx_t + t_off * (ego_lane_hw * 0.90 * p_t)
          da.polygon([(tx, tri_y - tri_h), (tx - tri_w * 0.55, tri_y), (tx + tri_w * 0.55, tri_y)], fill=tri_col)

      # 2) Subtle amber warning halo when close (<55m)
      if eff_cam_dist <= 55:
        da.ellipse((cx_b - hw_b * 1.12, by - h_b * 1.15, cx_b + hw_b * 1.12, by + h_b * 1.15), fill=(250, 204, 21, 38))

      # 3) Soft ambient occlusion ground shadow under & behind bump
      da.ellipse((cx_b - hw_b * 1.03, by - h_b * 0.15, cx_b + hw_b * 1.03, by + h_b * 0.92), fill=(0, 0, 0, 145 if theme == "dark" else 105))

      # 4) True 3D Convex Arched Hump Silhouette — perspective-tapered flush inside exact road lane bounds!
      arch_n = 14
      top_pts: list[tuple[float, float]] = []
      bot_pts: list[tuple[float, float]] = []
      crest_pts: list[tuple[float, float]] = []
      y_top_e = by - h_b * 0.42
      y_bot_e = by + h_b * 0.42
      if is_school_zone_3d:
        xl_top = _lane_x(road_l_off + 14.0, y_top_e)
        xr_top = _lane_x(road_r_off - 14.0, y_top_e)
        xl_bot = _lane_x(road_l_off + 14.0, y_bot_e)
        xr_bot = _lane_x(road_r_off - 14.0, y_bot_e)
      else:
        hw_top = ego_lane_hw * 0.90 * _road_persp(y_top_e)
        hw_bot = ego_lane_hw * 0.90 * _road_persp(y_bot_e)
        xl_top, xr_top = _road_center_x(y_top_e) - hw_top, _road_center_x(y_top_e) + hw_top
        xl_bot, xr_bot = _road_center_x(y_bot_e) - hw_bot, _road_center_x(y_bot_e) + hw_bot
      for ai in range(arch_n + 1):
        u = ai / arch_n
        ax_t = xl_top + (xr_top - xl_top) * u
        ax_b = xl_bot + (xr_bot - xl_bot) * u
        crown = math.sin(u * math.pi) ** 0.45
        y_top = by - h_b * (0.42 + 0.34 * crown)
        y_bot = by + h_b * (0.42 + 0.08 * crown)
        top_pts.append((ax_t, y_top))
        bot_pts.append((ax_b, y_bot))
        crest_pts.append((ax_t, y_top + h_b * 0.20))

      # Dark shaded lower front lip (gives unmistakable 3D height!)
      lip_pts = [(x, y - h_b * 0.24) for (x, y) in bot_pts]
      da.polygon(lip_pts + list(reversed(bot_pts)), fill=(161, 98, 7, 248))
      # Vibrant golden-yellow 3D arched hump deck
      y_main = (250, 204, 21, 250) if theme == "dark" else (245, 190, 11, 250)
      da.polygon(top_pts + list(reversed(lip_pts)), fill=y_main)

      # Perspective-foreshortened black diagonal hazard wedges curving over the 3D hump!
      n_stripes = 7
      for si in range(n_stripes):
        u0 = (si + 0.16) / n_stripes
        u1 = (si + 0.62) / n_stripes
        u0_top = min(0.98, u0 + 0.045)
        u1_top = min(0.98, u1 + 0.045)
        def _interp_arch(pts_list: list[tuple[float, float]], uu: float) -> tuple[float, float]:
          ff = max(0.0, min(1.0, uu)) * arch_n
          ii = min(arch_n - 1, int(ff))
          fr = ff - ii
          return (pts_list[ii][0] * (1.0 - fr) + pts_list[ii + 1][0] * fr,
                  pts_list[ii][1] * (1.0 - fr) + pts_list[ii + 1][1] * fr)
        da.polygon([
          _interp_arch(top_pts, u0_top), _interp_arch(top_pts, u1_top),
          _interp_arch(bot_pts, u1), _interp_arch(bot_pts, u0),
        ], fill=(15, 23, 42, 238))

      # Bright specular highlight along the arched top ridge + crisp charcoal outline
      for ai in range(arch_n):
        da.line((crest_pts[ai], crest_pts[ai + 1]), fill=(254, 249, 195, 195), width=max(1, int(2.6 * persp_b)))
        da.line((top_pts[ai], top_pts[ai + 1]), fill=(15, 23, 42, 210), width=max(1, int(1.8 * persp_b)))
        da.line((bot_pts[ai], bot_pts[ai + 1]), fill=(15, 23, 42, 230), width=max(1, int(2.0 * persp_b)))

      # Floating distance badge beside bump
      if eff_cam_dist >= 12:
        b_tag = f"방지턱 {int(eff_cam_dist)}m"
        fo_bt, _ = self._smart_font(b_tag, 19, bold=True)
        btw = d.textbbox((0, 0), b_tag, font=fo_bt)[2] + 20
        tx_b = int(min(1360 - btw, cx_b + hw_b + 14))
        ty_b = int(max(92, min(318, by - 16)))
        stage_post_ui.append(lambda _x=tx_b, _y=ty_b, _t=b_tag: self._pill(d, _x, _y, _t, pal["amber_soft"], pal["amber"], pal["amber"], size=19, pad_x=10, pad_y=3, radius=9, border_w=2, min_h=32))

    def _draw_road_tollgate_arch() -> None:
      """3D Perspective Korean Expressway Hi-Pass Tollgate Gantry Arch across 2.5D highway."""
      if not toll_arch_active:
        return
      toll_has_atc_pill = bool(tbt_show and st.atc_hud_badge)
      y_base = 224.0 if toll_has_atc_pill else 196.0
      p_g = _road_persp(y_base)
      x_left = max(558.0, _lane_x(-428.0, y_base))
      x_right = min(1362.0, _lane_x(428.0, y_base))
      if x_right - x_left < 200.0:
        return

      # 1) Blue Korean Hi-Pass lane guide carpet + perspective Hi-Pass road stencil on ego lane
      hp_steps = 12
      hp_l: list[tuple[float, float]] = []
      hp_r: list[tuple[float, float]] = []
      for hk in range(hp_steps + 1):
        yh = 374.0 - (374.0 - y_base) * (hk / hp_steps)
        xh = _road_center_x(yh)
        hwh = 78.0 * _road_persp(yh)
        hp_l.append((xh - hwh, yh))
        hp_r.append((xh + hwh, yh))
      da.polygon(hp_l + list(reversed(hp_r)), fill=(14, 165, 233, 68 if theme == "dark" else 54))
      da.line(hp_l, fill=(56, 189, 248, 220), width=3)
      da.line(hp_r, fill=(56, 189, 248, 220), width=3)
      y_hps = min(296.0, max(y_base + 38.0, 268.0))
      if y_hps > y_base + 24.0:
        stage_post_ui.append(lambda _x=_road_center_x(y_hps), _y=y_hps, _sz=max(13, int(21 * _road_persp(y_hps))): self._text(d, (_x, _y), "Hi-Pass", fill="#E0F2FE" if theme == "dark" else "#FFFFFF", size=_sz, bold=True, anchor="mm"))

      # 2) Elevated Canopy Roof + Grounded 3D Toll Booth Kiosks & Structural Steel Columns (clears top banner & Lead Pill!)
      y_beam_bot = 132.0 if toll_has_atc_pill else 122.0
      y_beam_top = 92.0 if toll_has_atc_pill else 84.0
      da._touch_y(min(50.0, y_beam_top - 6.0), bot_y)
      reserved_ui_rects.append((x_left - 28.0, y_beam_top - 4.0, (x_right - x_left) + 56.0, (y_beam_bot - y_beam_top) + 14.0))
      pil_w = max(12.0, 22.0 * p_g)
      pil_fill = (30, 41, 59, 242) if theme == "dark" else (51, 65, 85, 238)
      pil_hi = (100, 116, 139, 220) if theme == "dark" else (148, 163, 184, 220)
      for px in (x_left, x_right):
        da.ellipse((px - pil_w * 0.9, y_base - 5, px + pil_w * 0.9, y_base + 7), fill=(0, 0, 0, 120))
        da.rectangle((px - pil_w * 0.5, y_beam_bot - 4, px + pil_w * 0.5, y_base), fill=pil_fill)
        da.line((px - pil_w * 0.25, y_beam_bot, px - pil_w * 0.25, y_base - 2), fill=pil_hi, width=2)
        da.rectangle((px - pil_w * 0.62, y_base - 18, px + pil_w * 0.62, y_base), fill=(245, 158, 11, 240))
        da.rectangle((px - pil_w * 0.62, y_base - 10, px + pil_w * 0.62, y_base - 4), fill=(15, 23, 42, 230))

      # 3D Silver/Glass Toll Booth Kiosks + Columns connecting straight up to Canopy Underside
      for off_i in (-ego_lane_hw, ego_lane_hw):
        ix = _lane_x(off_i, y_base)
        bw_k = max(12.0, 20.0 * p_g)
        bh_k = max(18.0, 32.0 * p_g)
        da.line((ix, y_beam_bot, ix, y_base - bh_k), fill=(100, 116, 139, 210), width=max(3, int(4.5 * p_g)))
        da.rounded_rectangle((ix - bw_k * 0.45, y_base - bh_k, ix + bw_k * 0.45, y_base - 10), radius=3, fill=(51, 65, 85, 240) if theme == "dark" else (226, 232, 240, 242), outline=(148, 163, 184, 220), width=1)
        da.rounded_rectangle((ix - bw_k * 0.30, y_base - bh_k + 4, ix + bw_k * 0.30, y_base - bh_k * 0.52), radius=2, fill=(125, 211, 252, 165))
        da.rounded_rectangle((ix - bw_k * 0.55, y_base - 14, ix + bw_k * 0.55, y_base + 2), radius=3, fill=(245, 158, 11, 245), outline=(15, 23, 42, 230), width=1)

      # 3) Sweeping Hi-Pass Overhead Canopy Beam across all 3 lanes (y=86..122, clear of both overhead pill & lead bubble!)
      bx0, bx1 = x_left - 24.0, x_right + 24.0
      da.rectangle((bx0 + 8, y_beam_bot, bx1 - 8, y_beam_bot + 7), fill=(14, 165, 233, 62))
      da.rounded_rectangle((bx0, y_beam_top, bx1, y_beam_bot), radius=8, fill=(15, 23, 42, 246), outline=(56, 189, 248, 235), width=2)
      da.rectangle((bx0 + 3, y_beam_top + 6, bx1 - 3, y_beam_bot - 5), fill=(2, 132, 199, 242))
      da.line((bx0 + 4, y_beam_bot - 4, bx1 - 4, y_beam_bot - 4), fill=(125, 211, 252, 255), width=3)

      # 4) 3 Overhead Lane Portal Signs (Left / Center Ego Hi-Pass / Right)
      cy_sign = int((y_beam_top + y_beam_bot) * 0.5)
      portals = (
        (_lane_x(-296.0, y_base), "hi-pass", True),
        (_road_center_x(y_base), "hi-pass", True),
        (_lane_x(296.0, y_base), "일반", False),
      )
      for scx, slbl, is_hp in portals:
        if not (bx0 + 46 <= scx <= bx1 - 46):
          continue
        sw_p = 94 if is_hp else 62
        p_bg = (3, 105, 161, 255) if is_hp else (180, 83, 9, 255)
        p_bd = (186, 230, 253, 255) if is_hp else (253, 224, 71, 255)
        da.rounded_rectangle((scx - sw_p * 0.5, y_beam_top + 5, scx + sw_p * 0.5, y_beam_bot - 5), radius=6, fill=p_bg, outline=p_bd, width=2)
        if is_hp and abs(scx - _road_center_x(y_base)) < 40:
          da.polygon([(scx - 7, y_beam_bot + 1), (scx + 7, y_beam_bot + 1), (scx, y_beam_bot + 9)], fill=(56, 239, 175, 255))
      for scx, slbl, is_hp in portals:
        if not (bx0 + 46 <= scx <= bx1 - 46):
          continue
        stage_post_ui.append(lambda _x=scx, _y=cy_sign - 1, _s=slbl, _sz=(16 if is_hp else 15): self._text(d, (_x, _y), _s, fill="#FFFFFF", size=_sz, bold=True, anchor="mm"))

    # --- LAYER 5.6 HELPER: 3D Tesla/ccNC C-ITS Traffic Light Mast + Ground Stop Line & Zebra Crosswalk ---
    def _draw_road_3d_cits_signal() -> None:
      has_sig = bool(st.ts_red or st.ts_green or st.ts_left or st.ts_distance > 0 or st.cits_stop_active)
      if not has_sig or toll_arch_active:
        return
      d_sig = st.cits_stop_dist_m if (st.cits_stop_active and st.cits_stop_dist_m > 0.0) else float(st.ts_distance)
      if d_sig <= 0.0:
        d_sig = 10.0
      if d_sig > 165.0:
        return
      da._touch_y(56.0, bot_y)
      t_sig = min(1.0, max(0.0, (d_sig / 135.0) ** 0.60))
      y_stop = 318.0 - (318.0 - (horizon_y + 42.0)) * t_sig
      if is_stop_hold and st.lead_present:
        # Tuck stop line cleanly beyond the stopped lead vehicle when holding behind a car
        y_stop = min(y_stop, 168.0)
      p_s = _road_persp(y_stop)
      cx_s = _road_center_x(y_stop)
      xl_s = _lane_x(-ego_lane_hw * 1.08, y_stop)
      xr_s = _lane_x(ego_lane_hw * 1.08, y_stop)

      # 1) Perspective 3D Zebra Crosswalk Stripes just ahead of stop line
      y_z0 = y_stop - max(4.0, 8.0 * p_s)
      y_z1 = max(horizon_y + 6.0, y_z0 - max(8.0, 22.0 * p_s))
      if y_z0 - y_z1 >= 3.0:
        z_col = (226, 232, 240, 145) if theme == "dark" else (255, 255, 255, 215)
        n_bars = 6
        for bi in range(n_bars):
          f0 = -1.0 + (2.0 * bi + 0.25) / n_bars
          f1 = -1.0 + (2.0 * bi + 0.78) / n_bars
          b_lx0 = _lane_x(f0 * ego_lane_hw * 1.12, y_z0)
          b_rx0 = _lane_x(f1 * ego_lane_hw * 1.12, y_z0)
          b_lx1 = _lane_x(f0 * ego_lane_hw * 1.12, y_z1)
          b_rx1 = _lane_x(f1 * ego_lane_hw * 1.12, y_z1)
          da.polygon([(b_lx0, y_z0), (b_rx0, y_z0), (b_rx1, y_z1), (b_lx1, y_z1)], fill=z_col)

      # 2) Crisp White Ground Stop Line + Tesla FSD Holographic Red/Amber Stop Energy Bar + Asphalt STOP Marking
      bar_h = max(3.0, 8.0 * p_s)
      da.line((xl_s, y_stop, xr_s, y_stop), fill=(248, 250, 252, 235), width=max(3, int(bar_h)))
      is_red_wall = bool(st.cits_stop_state == "stop" or (st.ts_red and not st.ts_green))
      is_pre_wall = bool(st.cits_stop_state == "pre_red")
      if is_red_wall or is_pre_wall:
        w_rgb = (244, 63, 94) if is_red_wall else (245, 158, 11)
        wall_h = max(10.0, 28.0 * p_s)
        # Soft ground crimson aura ahead of stop bar + rising translucent holographic energy barrier!
        da.ellipse((xl_s - 6, y_stop - 5 * p_s, xr_s + 6, y_stop + 9 * p_s), fill=(*w_rgb, 48 if st.cits_stop_active else 30))
        da.polygon(
          [(xl_s, y_stop), (xr_s, y_stop), (xr_s - 4 * p_s, y_stop - wall_h), (xl_s + 4 * p_s, y_stop - wall_h)],
          fill=(*w_rgb, 78 if st.cits_stop_active else 52),
        )
        da.line((xl_s, y_stop, xr_s, y_stop), fill=(*w_rgb, 252), width=max(3, int(bar_h * 0.90)))
        da.line((xl_s + 4 * p_s, y_stop - wall_h, xr_s - 4 * p_s, y_stop - wall_h), fill=(255, 165, 180, 175) if is_red_wall else (254, 240, 138, 175), width=max(1, int(2.2 * p_s)))
        # Subtle painted STOP marking on asphalt just before stop bar (respects current da._scale 1x/2x!)
        y_sm = y_stop + max(12.0, 22.0 * p_s)
        if y_sm < 340.0 and p_s >= 0.30:
          sc_sm = float(getattr(da, "_scale", 1))
          self._text(da._draw, ((_road_center_x(y_sm) - stage_x0) * sc_sm, y_sm * sc_sm), "STOP", fill="#FCA5A5" if theme == "dark" else "#B91C1C", size=max(16, int(round(24 * p_s * sc_sm))), bold=True, anchor="mm")
      elif st.ts_green or st.ts_left:
        da.ellipse((xl_s - 4, y_stop - 4 * p_s, xr_s + 4, y_stop + 7 * p_s), fill=(16, 224, 150, 42))
        da.line((xl_s, y_stop, xr_s, y_stop), fill=(16, 224, 150, 235), width=max(3, int(bar_h * 0.80)))

      # Compact roadside intersection bollards framing the crosswalk
      for b_side in (-1, 1):
        xb_c = _lane_x(b_side * (ego_lane_hw * 1.18), y_stop)
        if 545.0 <= xb_c <= 1375.0:
          bh_b = max(6.0, 16.0 * p_s)
          da.line((xb_c, y_stop + 2, xb_c, y_stop - bh_b), fill=(244, 63, 94, 210) if is_red_wall else (148, 163, 184, 200), width=max(2, int(3.8 * p_s)))
          da.ellipse((xb_c - 2.5 * p_s, y_stop - bh_b - 2, xb_c + 2.5 * p_s, y_stop - bh_b + 2), fill=(255, 255, 255, 230))

      # Floating stop-line distance chip cleanly on LEFT edge of stop line (zero overlap with right-curb signal mast!)
      if d_sig >= 2.0 and y_stop > 145.0:
        sl_txt = f"정지선 {int(round(d_sig))}m" if (is_red_wall or is_pre_wall) else f"신호 {int(round(d_sig))}m"
        sl_fg = "#FDA4AF" if is_red_wall else ("#FDE047" if is_pre_wall else "#6EE7B7")
        sl_bg = "#3B0D18" if is_red_wall else ("#3B2606" if is_pre_wall else "#062E22")
        sl_bd = "#F43F5E" if is_red_wall else ("#F59E0B" if is_pre_wall else "#10B981")
        fo_sl, _ = self._smart_font(sl_txt, 17, bold=True)
        sl_w = d.textbbox((0, 0), sl_txt, font=fo_sl)[2] + 18
        sl_x = int(max(548, xl_s - sl_w - 12))
        stage_post_ui.append(lambda _x=sl_x, _y=int(y_stop - 16), _t=sl_txt, _bg=sl_bg, _fg=sl_fg, _bd=sl_bd: self._pill(d, _x, _y, _t, _bg, _fg, _bd, size=17, pad_x=9, pad_y=2, radius=8, border_w=1, min_h=26))

      # 3) Large Crystal-Clear Korean 4-Bulb Overhead Cantilever Signal (shifted cleanly right of overhead capsules!)
      x_mast = 1368.0
      y_arm = 74.0
      bw_h = 152.0
      bh_h = 40.0
      x_box_c = 1236.0
      bx0_h, by0_h = x_box_c - bw_h * 0.5, y_arm - bh_h * 0.5
      bx1_h, by1_h = x_box_c + bw_h * 0.5, y_arm + bh_h * 0.5
      da._touch_y(44.0, max(y_stop + 12.0, 260.0))
      reserved_ui_rects.append((bx0_h - 10.0, by0_h - 8.0, 232.0, 82.0))
      steel_c = (100, 116, 139, 240) if theme == "dark" else (71, 85, 105, 235)
      steel_hi = (176, 194, 218, 220)
      da.line((x_mast, min(260.0, max(y_stop, 220.0)), x_mast, y_arm), fill=steel_c, width=6)
      da.line((x_mast - 1, min(256.0, max(y_stop, 216.0)), x_mast - 1, y_arm + 2), fill=steel_hi, width=2)
      da.line((x_mast, y_arm, bx0_h - 10.0, y_arm), fill=steel_c, width=5)
      da.line((x_mast, y_arm + 22.0, x_mast - 22.0, y_arm), fill=steel_c, width=3)
      # Sun visor hood lip + obsidian housing
      da.rounded_rectangle((bx0_h + 3, by0_h - 4, bx1_h - 3, by0_h + 2), radius=3, fill=(30, 41, 59, 248))
      da.rounded_rectangle((bx0_h, by0_h, bx1_h, by1_h), radius=10, fill=(11, 18, 32, 252), outline=(148, 163, 184, 235) if theme == "dark" else (51, 65, 85, 240), width=2)
      bulbs = (
        (bool(st.ts_red), (255, 51, 75), (58, 20, 28), False),
        (bool(is_pre_wall and not st.ts_red), (251, 191, 36), (58, 45, 16), False),
        (bool(st.ts_left), (16, 240, 168), (15, 47, 40), True),
        (bool(st.ts_green), (0, 229, 160), (14, 48, 38), False),
      )
      br = 13.5
      for bi, (lit, on_c, off_c, is_left_arr) in enumerate(bulbs):
        bcx = bx0_h + 20.0 + bi * 37.2
        bcy = y_arm
        da.ellipse((bcx - br - 1.5, bcy - br - 1.5, bcx + br + 1.5, bcy + br + 1.5), fill=(5, 9, 17, 255))
        if is_left_arr:
          da.ellipse((bcx - br, bcy - br, bcx + br, bcy + br), fill=(4, 38, 28, 255) if lit else (9, 24, 21, 255))
          if lit:
            da.ellipse((bcx - br * 1.75, bcy - br * 1.75, bcx + br * 1.75, bcy + br * 1.75), fill=(*on_c, 78))
          arr_col = (52, 255, 184, 255) if lit else (24, 75, 62, 230)
          da.polygon([
            (bcx - 10.0, bcy), (bcx - 1.5, bcy - 7.5), (bcx - 1.5, bcy - 2.8),
            (bcx + 9.0, bcy - 2.8), (bcx + 9.0, bcy + 2.8), (bcx - 1.5, bcy + 2.8), (bcx - 1.5, bcy + 7.5),
          ], fill=arr_col, outline=(255, 255, 255, 220) if lit else None)
        elif lit:
          da.ellipse((bcx - br * 1.9, bcy - br * 1.9, bcx + br * 1.9, bcy + br * 1.9), fill=(*on_c, 88))
          da.ellipse((bcx - br + 0.5, bcy - br + 0.5, bcx + br - 0.5, bcy + br - 0.5), fill=(*on_c, 255))
          da.ellipse((bcx - br * 0.45, bcy - br * 0.50, bcx + br * 0.25, bcy + br * 0.15), fill=(255, 255, 255, 185))
        else:
          da.ellipse((bcx - br + 1, bcy - br + 1, bcx + br - 1, bcy + br - 1), fill=(*off_c, 235))
      # Attached LED Countdown Timer Box (safe getattr fallback, crisp legible font)
      _cits_rem_fb = int(getattr(st, "cits_stop_remain_s", 0) or 0)
      rem_live = int(st.ts_red_s if st.ts_red else (st.ts_green_s if st.ts_green else (st.ts_left_s if st.ts_left else _cits_rem_fb)))
      cd_col = "#FB7185" if st.ts_red else ("#FDE047" if is_pre_wall else "#34FFB8")
      cd_bd = "#F43F5E" if st.ts_red else ("#F59E0B" if is_pre_wall else "#10B981")
      if rem_live > 0:
        cd_x0 = bx1_h + 5.0
        cd_w = 48.0
        da.rounded_rectangle((cd_x0, by0_h, cd_x0 + cd_w, by1_h), radius=9, fill=(11, 18, 32, 252), outline=cd_bd, width=2)
        stage_post_ui.append(lambda _x=cd_x0 + cd_w * 0.5, _y=y_arm, _t=f"{rem_live}s", _c=cd_col: (
          self._text(d, (_x, _y), _t, fill=_c, size=20, bold=True, anchor="mm", prefer_mono=True),
        ))
      # Compact Korean Phase Caption Pill right under 4-bulb box
      phase_txt = "적색 정지" if st.ts_red else ("황색 주의" if is_pre_wall else ("직좌 동시" if (st.ts_green and st.ts_left) else ("좌회전 ←" if st.ts_left else "직진 파란불")))
      cap_fg = "#FDA4AF" if (st.ts_red and theme == "dark") else ("#BE123C" if st.ts_red else ("#FDE047" if (is_pre_wall and theme == "dark") else ("#B45309" if is_pre_wall else ("#6EE7B7" if theme == "dark" else "#047857"))))
      stage_post_ui.append(lambda _x=int(x_box_c - 56), _y=int(by1_h + 4), _t=phase_txt, _fg=cap_fg, _bd=cd_bd: self._pill(d, _x, _y, _t, "#09101D" if theme == "dark" else "#FFFFFF", _fg, _bd, size=15, pad_x=10, pad_y=2, radius=10, border_w=1, min_h=24))

    # --- LAYER 5.7 HELPER: 3D Korean Expressway Cantilevered Exit Sign (편지식 초록/파랑 이정표) ---
    def _draw_road_3d_overhead_sign() -> None:
      if not (tbt_show and tbt_branch_active) or toll_arch_active or is_stop_hold:
        return
      if branch_dist_m <= 35 or branch_dist_m > 950 or "outer" not in tbt_ramp_state:
        return
      sgn = tbt_branch_side
      y_nose_g = float(tbt_ramp_state["y_nose"])
      y_end_g = float(tbt_ramp_state["y_end"])
      r_out_g = tbt_ramp_state["outer"]
      r_st_g = int(tbt_ramp_state["steps"])
      # Anchor pole strictly along the outer curb right near the bifurcation split (NEVER inside the pink ramp!)
      y_gn = max(y_end_g + 26.0, min(290.0, y_nose_g + 16.0))
      p_g = _road_persp(y_gn)
      if not (0.24 <= p_g <= 0.88):
        return
      u_og = max(0.0, min(1.0, (bot_y - y_gn) / max(1.0, (bot_y - y_end_g))))
      idx_og = u_og * r_st_g
      i_og = min(r_st_g - 1, int(idx_og))
      fr_og = idx_og - i_og
      x_outer_g = r_out_g[i_og][0] * (1.0 - fr_og) + r_out_g[i_og + 1][0] * fr_og
      x_pole = min(1366.0, max(554.0, x_outer_g + sgn * max(18.0, 28.0 * p_g)))
      y_beam = max(118.0, y_gn - max(58.0, 126.0 * p_g))

      # Compute Korean Expressway Green (highway/NDA2) or National Road Blue plaque geometry FIRST
      is_hwy_sign = bool(st.is_nda2 or st.road_limit_kph >= 80 or st.v_kph >= 75.0)
      bg_sign = (5, 118, 72, 250) if is_hwy_sign else (2, 98, 174, 250)
      bd_sign = (232, 250, 240, 248) if is_hwy_sign else (224, 242, 254, 248)
      short_lbl = (st.tbt_label or "분기").split(",")[0].split("(")[0].strip()[:6] or "분기"
      arr_sym = "↗" if sgn > 0 else "↖"
      sign_txt = f"{short_lbl} {arr_sym}" if sgn > 0 else f"{arr_sym} {short_lbl}"
      dist_sub = _fmt_cam_dist(int(branch_dist_m))
      f_sz = max(15, min(21, int(round(27.0 * max(0.56, p_g)))))
      fo_sg, _ = self._smart_font(sign_txt, f_sz, bold=True)
      tw_sg = d.textbbox((0, 0), sign_txt, font=fo_sg)[2]
      sw_sg = max(92, tw_sg + 28)
      sh_sg = max(42, int(round(56.0 * max(0.72, p_g))))
      # Position cantilevered plaque cleanly on the exit side (clear of center lead car bubble!)
      if sgn > 0:
        sx0 = int(max(cx_mid + 126, min(1372 - sw_sg, x_pole - sw_sg * 0.72)))
        sx1 = int(min(1374, sx0 + sw_sg))
      else:
        sx1 = int(min(cx_mid - 126, max(548 + sw_sg, x_pole + sw_sg * 0.72)))
        sx0 = int(max(546, sx1 - sw_sg))
      if sx1 - sx0 < 66:
        return
      sy0 = int(y_beam - sh_sg * 0.56)
      sy1 = sy0 + sh_sg
      da._touch_y(sy0 - 6.0, y_gn + 8.0)

      # Draw brushed steel pillar + yellow safety collar + horizontal arm + gusset + 3D extruded sign plaque
      p_w = max(4, int(7.8 * p_g))
      da.ellipse((x_pole - 10 * p_g, y_gn - 3, x_pole + 10 * p_g, y_gn + 5), fill=(0, 0, 0, 130))
      da.line((x_pole, y_gn, x_pole, y_beam), fill=(96, 114, 140, 240), width=p_w)
      da.line((x_pole - sgn * 1, y_gn - 2, x_pole - sgn * 1, y_beam + 2), fill=(192, 206, 224, 215), width=max(1, p_w // 3))
      da.rectangle((x_pole - p_w * 0.8, y_gn - max(7, int(15 * p_g)), x_pole + p_w * 0.8, y_gn), fill=(245, 158, 11, 240))
      arm_target = sx0 if sgn > 0 else sx1
      da.line((x_pole, y_beam, arm_target, y_beam), fill=(104, 122, 148, 235), width=max(3, int(5.0 * p_g)))
      da.line((x_pole, y_beam + max(10.0, 18.0 * p_g), x_pole - sgn * max(12.0, 20.0 * p_g), y_beam), fill=(96, 114, 140, 225), width=max(2, int(3.0 * p_g)))
      # 3D drop depth shadow + crisp sign plaque + top overhead sign floodlight accent + distance sub-label
      rad_s = max(5, int(7 * max(0.7, p_g)))
      da.rounded_rectangle((sx0 + sgn * 3, sy0 + 4, sx1 + sgn * 3, sy1 + 4), radius=rad_s, fill=(4, 10, 20, 155))
      da.rounded_rectangle((sx0, sy0, sx1, sy1), radius=rad_s, fill=bg_sign, outline=bd_sign, width=2)
      # Subtle top white overhead floodlight highlight strip on sign board
      da.line((sx0 + 10, sy0 + 3, sx1 - 10, sy0 + 3), fill=(255, 255, 255, 125), width=2)
      scx_sg = (sx0 + sx1) // 2
      stage_post_ui.append(lambda _x=scx_sg, _y1=sy0 + int(sh_sg * 0.36), _y2=sy0 + int(sh_sg * 0.76), _t1=sign_txt, _t2=dist_sub, _fsz=f_sz, _c2=("#A7F3D0" if is_hwy_sign else "#BAE6FD"): (
        self._text(d, (_x, _y1), _t1, fill="#FFFFFF", size=_fsz, bold=True, anchor="mm"),
        self._text(d, (_x, _y2), _t2, fill=_c2, size=max(11, _fsz - 5), bold=True, anchor="mm", prefer_mono=True),
      ))

    # --- LAYER 5.8 HELPER: 3D Expressway Fixed & 구간단속 Camera Gate Arch (approaching <= 350m!) ---
    def _draw_road_3d_section_gate() -> None:
      if toll_arch_active or is_stop_hold or st.adasis_tunnel_active:
        return
      is_start_gate = bool(eff_cam_type == 4 and has_point_cam and 15 <= eff_cam_dist <= 350 and eff_sec_avg <= 0)
      is_end_gate = bool(has_section_cam and not is_start_gate and 15 <= eff_sec_dist <= 350)
      is_fixed_cam = bool(has_point_cam and not is_start_gate and not is_end_gate and eff_cam_type in (1, 2, 3, 5) and 15 <= eff_cam_dist <= 180)
      if not (is_start_gate or is_end_gate or is_fixed_cam):
        return
      g_dist = float(eff_cam_dist if (is_start_gate or is_fixed_cam) else eff_sec_dist)
      max_gd = 180.0 if is_fixed_cam else 335.0
      t_sg = min(1.0, max(0.0, ((g_dist - 15.0) / max_gd) ** 0.60))
      y_gb = 305.0 - (305.0 - (horizon_y + 42.0)) * t_sg
      p_gb = _road_persp(y_gb)
      xl_g = max(550.0, _lane_x(-426.0, y_gb))
      xr_g = min(1370.0, _lane_x(426.0, y_gb))
      if xr_g - xl_g < 180.0:
        return
      y_truss = max(66.0, y_gb - max(92.0, 206.0 * p_gb))
      da._touch_y(y_truss - 34.0, y_gb + 24.0)
      # Amber radar detection sweep cone on road beneath fixed/section camera!
      cx_cn = _road_center_x(y_gb)
      da.polygon([(cx_cn - 12 * p_gb, y_truss + 8), (cx_cn + 12 * p_gb, y_truss + 8), (cx_cn + 74 * p_gb, y_gb + 12), (cx_cn - 74 * p_gb, y_gb + 12)], fill=(245, 158, 11, 38))
      # Painted white sensor loop lines + speed limit oval stencil on asphalt ahead of gate
      y_lp = min(ego_tire_y - 46.0, y_gb + max(18.0, 34.0 * p_gb))
      lim_num = int(eff_cam_kph if is_fixed_cam else eff_sec_kph)
      if y_lp < ego_tire_y - 44.0 and lim_num > 0:
        plp = _road_persp(y_lp)
        cxlp = _road_center_x(y_lp)
        da.line((cxlp - 58 * plp, y_lp - 8 * plp, cxlp + 58 * plp, y_lp - 8 * plp), fill=(241, 245, 249, 145), width=2)
        da.ellipse((cxlp - 34 * plp, y_lp - 14 * plp, cxlp + 34 * plp, y_lp + 14 * plp), outline=(255, 255, 255, 185), width=max(2, int(3.5 * plp)))
        stage_post_ui.append(lambda _x=cxlp, _y=y_lp, _t=f"{lim_num}", _sz=max(12, int(22 * plp)): self._text(d, (_x, _y), _t, fill="#FFFFFF", size=_sz, bold=True, anchor="mm"))
      pw_g = max(4, int(9.0 * p_gb))
      for px_g in (xl_g, xr_g):
        da.ellipse((px_g - 10 * p_gb, y_gb - 3, px_g + 10 * p_gb, y_gb + 5), fill=(0, 0, 0, 130))
        da.line((px_g, y_gb, px_g, y_truss), fill=(86, 102, 128, 240), width=pw_g)
        da.rectangle((px_g - pw_g * 0.75, y_gb - max(7, int(16 * p_gb)), px_g + pw_g * 0.75, y_gb), fill=(245, 158, 11, 235))
      da.line((xl_g - 6, y_truss, xr_g + 6, y_truss), fill=(72, 88, 114, 242), width=max(4, int(8.5 * p_gb)))
      da.line((xl_g - 6, y_truss + max(4, int(8 * p_gb)), xr_g + 6, y_truss + max(4, int(8 * p_gb))), fill=(120, 138, 166, 190), width=max(2, int(3.0 * p_gb)))

      gate_accent = (244, 63, 94) if (is_fixed_cam or eff_sec_avg > eff_sec_kph + 5) else ((245, 158, 11) if is_start_gate else (56, 217, 245))
      for cam_off in (-160.0, 160.0):
        cx_cam = _lane_x(cam_off, y_gb)
        if xl_g + 28 <= cx_cam <= xr_g - 28:
          cw_p, ch_p = max(14.0, 26.0 * p_gb), max(10.0, 18.0 * p_gb)
          da.rounded_rectangle((cx_cam - cw_p * 0.5, y_truss - ch_p * 0.4, cx_cam + cw_p * 0.5, y_truss + ch_p * 0.8), radius=3, fill=(14, 20, 32, 248), outline=(148, 163, 184, 225), width=1)
          lr_c = max(2.5, 4.8 * p_gb)
          da.ellipse((cx_cam - lr_c * 2.0, y_truss + ch_p * 0.2 - lr_c * 2.0, cx_cam + lr_c * 2.0, y_truss + ch_p * 0.2 + lr_c * 2.0), fill=(*gate_accent, 78))
          da.ellipse((cx_cam - lr_c, y_truss + ch_p * 0.2 - lr_c, cx_cam + lr_c, y_truss + ch_p * 0.2 + lr_c), fill=(*gate_accent, 255))

      # Glowing Korean Red-Ring LED Speed Limit Sign mounted cleanly ABOVE right side of gantry crossbar (clears Lead SUV!)
      if lim_num > 0:
        r_sn = max(14.0, 20.0 * p_gb)
        sx_sn = min(xr_g - r_sn - 12.0, cx_cn + 78.0 * p_gb) if st.lead_present else cx_cn
        da.ellipse((sx_sn - r_sn, y_truss - r_sn - 6, sx_sn + r_sn, y_truss + r_sn - 6), fill=(255, 255, 255, 255), outline=(239, 68, 68, 255), width=max(3, int(4.5 * p_gb)))
        stage_post_ui.append(lambda _x=sx_sn, _y=y_truss - 6, _t=f"{lim_num}", _sz=max(11, int(16 * p_gb)): self._text(d, (_x, _y), _t, fill="#0F172A", size=_sz, bold=True, anchor="mm"))
      # Upper-right compact Camera Alert Pill (fixed speed camera)
      if is_fixed_cam and not (st.ts_red or st.ts_green or st.ts_left or st.cits_stop_active):
        cm_x, cm_y, cm_w, cm_h = 1134, 44, 226, 54
        reserved_ui_rects.append((cm_x - 6, cm_y - 6, cm_w + 12, cm_h + 12))
        def _draw_cam_pill(_x=cm_x, _y=cm_y, _w=cm_w, _h=cm_h, _lim=lim_num, _dm=int(round(g_dist))) -> None:
          d.rounded_rectangle((_x, _y, _x + _w, _y + _h), radius=12, fill="#09111E" if theme == "dark" else "#FFFFFF", outline="#EF4444", width=2)
          scx_c, scy_c = _x + 28, _y + _h // 2
          d.ellipse((scx_c - 18, scy_c - 18, scx_c + 18, scy_c + 18), fill="#FFFFFF", outline="#EF4444", width=3)
          self._text(d, (scx_c, scy_c), f"{_lim}" if _lim > 0 else "!", fill="#0F172A", size=14, bold=True, anchor="mm")
          self._text(d, (_x + 56, _y + 19), "고정식 단속카메라", fill="#F8FAFC" if theme == "dark" else "#0F172A", size=14, bold=True, anchor="lm")
          self._text(d, (_x + 56, _y + 37), f"전방 {_dm}m · 제한 {_lim} km/h", fill="#FB7185", size=11, bold=True, anchor="lm")
        stage_post_ui.append(_draw_cam_pill)
      else:
        g_lbl = f"구간 시점 {int(eff_sec_kph)}" if is_start_gate else f"구간 종점 {int(eff_sec_kph)}"
        gx_c = max(xl_g + 64, min(xr_g - 64, _lane_x(195.0, y_gb) if st.lead_present else cx_cn))
        fo_gt, _ = self._smart_font(g_lbl, max(13, int(18 * max(0.7, p_gb))), bold=True)
        gt_w = d.textbbox((0, 0), g_lbl, font=fo_gt)[2] + 20
        gt_h = max(22, int(30 * max(0.7, p_gb)))
        da.rounded_rectangle((gx_c - gt_w * 0.5, y_truss - gt_h * 0.55, gx_c + gt_w * 0.5, y_truss + gt_h * 0.45), radius=6, fill=(12, 18, 30, 248), outline=(*gate_accent, 235), width=2)
        stage_post_ui.append(lambda _x=gx_c, _y=y_truss - gt_h * 0.05, _t=g_lbl, _sz=max(13, int(18 * max(0.7, p_gb))): self._text(d, (_x, _y), _t, fill="#FFFFFF", size=_sz, bold=True, anchor="mm"))

    # Option 1 (BSD/BCW): Smooth 1px-gradient adjacent-lane warning glow when blindspot is occupied
    if st.left_blindspot or st.right_blindspot:
      for b_side, b_on, b_blk in ((-1, st.left_blindspot, st.left_blinker), (1, st.right_blindspot, st.right_blinker)):
        if not b_on:
          continue
        rgb_w = (244, 63, 94) if b_blk else (245, 158, 11)
        a_max = (76 if theme == "dark" else 54) if b_blk else (58 if theme == "dark" else 42)
        b_ys = [bot_y - (bot_y - horizon_y) * (bi / 20.0) for bi in range(21)]
        b_in = [(_lane_x(b_side * ego_lane_hw, y), y) for y in b_ys]
        b_out = [(_lane_x(b_side * (ego_lane_hw + adj_w), y), y) for y in b_ys]
        _paste_vgrad_polys(
          [b_in + list(reversed(b_out))],
          ("bsd_glow2", b_blk, theme),
          rgb_w, rgb_w, rgb_w, a_max, mid_t=0.30, fade_start=0.05, fade_pow=2.1,
        )

    # Tesla/Genesis-Style Refined 3D Target-Lane Luminous Bay (clean floor glow without conflicting overlay arrows!)
    lc_bay_dir = lc_dir if (lc_is_active or lc_is_pre) else (atc_action_dir if (st.atc_active and st.atc_phase in ("pre_blink", "lane_change") and atc_action_dir in (-1, 1)) else 0)
    lc_bay_active = bool((lc_is_active or (st.atc_active and st.atc_phase == "lane_change")) and lc_bay_dir in (-1, 1))
    lc_bay_pre = bool((not lc_bay_active) and (lc_is_pre or (st.atc_active and st.atc_phase == "pre_blink")) and lc_bay_dir in (-1, 1))
    if (lc_bay_active or lc_bay_pre) and not is_stop_hold and not tbt_branch_active and not is_urban_special:
      lc_has_target_lane = (vis_l >= 1) if lc_bay_dir < 0 else (vis_r >= 1)
      lc_blocked = (st.left_blindspot or st.front_left_blocking or (solid_block_enabled and st.lane_left_solid)) if lc_bay_dir < 0 else (
        st.right_blindspot or st.front_right_blocking or (solid_block_enabled and st.lane_right_solid)
      )
      if lc_has_target_lane and not lc_blocked:
        # Inset slightly from the lane dividers so crisp white lane lines stay razor-sharp!
        if lc_state == "laneChangeFinishing":
          t_in_off, t_out_off = -(ego_lane_hw - 10.0), +(ego_lane_hw - 10.0)
        else:
          t_in_off = lc_bay_dir * (ego_lane_hw + 10.0)
          t_out_off = lc_bay_dir * (ego_lane_hw + adj_w - 10.0)
        lc_ys = [bot_y - (bot_y - horizon_y) * (bi / 20.0) for bi in range(21)]
        lc_in_pts = [(_lane_x(t_in_off, y), y) for y in lc_ys]
        lc_out_pts = [(_lane_x(t_out_off, y), y) for y in lc_ys]
        if lc_bay_active:
          lc_rgb = (16, 224, 178) if theme == "dark" else (14, 165, 233)
          lc_a = 48 if theme == "dark" else 34
        else:
          lc_rgb = (56, 189, 248) if theme == "dark" else (14, 165, 233)
          lc_a = 34 if theme == "dark" else 26
        _paste_vgrad_polys(
          [lc_in_pts + list(reversed(lc_out_pts))],
          ("lc_carpet_v2", lc_bay_active, theme),
          lc_rgb, lc_rgb, lc_rgb, lc_a, mid_t=0.45, fade_start=0.58, fade_pow=1.55,
        )
        # Subtle glowing pulse strip along the crossing lane divider to highlight active lane entry!
        if lc_bay_active and lc_state != "laneChangeFinishing":
          div_off = lc_bay_dir * ego_lane_hw
          pulse_a = int(round(115 + 55 * math.sin(phase_m * 0.55)))
          div_pts = [(_lane_x(div_off, y), y) for y in lc_ys[1:15]]
          da.line(div_pts, fill=(*lc_rgb, pulse_a), width=6)

    # Primary left & right ego lanes: reflect true EV4 0x161 lane types + 1차로 median / 끝차로 shoulder solid lines!
    ego_lane_white = "#F1F5F9" if theme == "dark" else "#FFFFFF"
    yellow_lane_col = "#F59E0B"
    bus_lane_col = "#3B82F6" if theme == "dark" else "#2563EB"
    if st.left_blindspot:
      left_c = pal["red"] if st.left_blinker else pal["amber"]
      _draw_tapered_lane(-ego_lane_hw, left_c, 8.5, 2.2, dashed=False)
    elif not (tbt_branch_active and tbt_branch_side < 0):
      if st.lane_left_style in ("blue_dashed", "blue_solid"):
        _draw_tapered_lane(-ego_lane_hw, bus_lane_col, 8.2, 2.3, dashed=(st.lane_left_style == "blue_dashed"), scrolling=(st.lane_left_style == "blue_dashed"))
        if solid_block_enabled and st.left_blinker:
          _draw_tapered_lane(-ego_lane_hw + 14.0, "#EF4444", 5.5, 1.4, dashed=False)
        stage_post_ui.append(lambda: self._pill(d, 566, 206, "버스전용차로", "#1D4ED8", "#FFFFFF", "#93C5FD", size=16, pad_x=10, pad_y=3, radius=9, min_h=28))
      elif st.lane_left_style == "solid_yellow":
        _draw_tapered_lane(-ego_lane_hw - 7.0, yellow_lane_col, 4.6, 1.4, dashed=False)
        _draw_tapered_lane(-ego_lane_hw + 7.0, yellow_lane_col, 4.6, 1.4, dashed=False)
        if solid_block_enabled and st.left_blinker:
          _draw_tapered_lane(-ego_lane_hw + 18.0, "#EF4444", 6.0, 1.5, dashed=False)
      elif st.lane_left_style == "dashed_yellow":
        _draw_tapered_lane(-ego_lane_hw, yellow_lane_col, 7.2, 2.0, dashed=True, scrolling=True)
      elif use_dyn_lanes and vis_l == 0:
        # Ego is in Lane 1 (1차로): solid amber-yellow median line (skip duplicate when U-turn draws open double yellow!)
        if not uturn_3d_active:
          _draw_tapered_lane(-ego_lane_hw, hwy_median_col, 7.6, 2.1, dashed=False)
          if solid_block_enabled and st.left_blinker:
            _draw_tapered_lane(-ego_lane_hw + 14.0, "#EF4444", 5.5, 1.4, dashed=False)
      elif st.lane_left_style == "solid_white":
        _draw_tapered_lane(-ego_lane_hw, ego_lane_white, 7.2, 2.0, dashed=False)
        if solid_block_enabled and st.left_blinker:
          _draw_tapered_lane(-ego_lane_hw + 14.0, "#F59E0B", 5.5, 1.4, dashed=False)
      else:
        left_c = ego_lane_white if (st._lane_left_steady_on or st.lane_left_prob > 0.32) else pal["lane_dim"]
        _draw_tapered_lane(-ego_lane_hw, left_c, 6.8, 1.8, dashed=True, scrolling=True)

    if st.right_blindspot:
      right_c = pal["red"] if st.right_blinker else pal["amber"]
      _draw_tapered_lane(ego_lane_hw, right_c, 8.5, 2.2, dashed=False)
    elif not (tbt_branch_active and tbt_branch_side > 0):
      if st.lane_right_style in ("blue_dashed", "blue_solid"):
        _draw_tapered_lane(ego_lane_hw, bus_lane_col, 8.2, 2.3, dashed=(st.lane_right_style == "blue_dashed"), scrolling=(st.lane_right_style == "blue_dashed"))
        if solid_block_enabled and st.right_blinker:
          _draw_tapered_lane(ego_lane_hw - 14.0, "#EF4444", 5.5, 1.4, dashed=False)
      elif st.lane_right_style == "solid_yellow":
        _draw_tapered_lane(ego_lane_hw - 7.0, yellow_lane_col, 4.6, 1.4, dashed=False)
        _draw_tapered_lane(ego_lane_hw + 7.0, yellow_lane_col, 4.6, 1.4, dashed=False)
        if solid_block_enabled and st.right_blinker:
          _draw_tapered_lane(ego_lane_hw - 18.0, "#EF4444", 6.0, 1.5, dashed=False)
      elif st.lane_right_style == "dashed_yellow":
        _draw_tapered_lane(ego_lane_hw, yellow_lane_col, 7.2, 2.0, dashed=True, scrolling=True)
      elif (use_dyn_lanes and vis_r == 0) or st.lane_right_style == "solid_white":
        # Ego is in rightmost lane (끝차로) or solid white border: crisp solid white shoulder line!
        _draw_tapered_lane(ego_lane_hw, ego_lane_white, 7.4, 2.0, dashed=False)
        if solid_block_enabled and st.right_blinker:
          _draw_tapered_lane(ego_lane_hw - 14.0, "#F59E0B", 5.5, 1.4, dashed=False)
      else:
        right_c = ego_lane_white if (st._lane_right_steady_on or st.lane_right_prob > 0.32) else pal["lane_dim"]
        _draw_tapered_lane(ego_lane_hw, right_c, 6.8, 1.8, dashed=True, scrolling=True)

    # Option 2 (Bus 1 Multi-Radar) + Option 1 (BSD) helper to draw adjacent-lane vehicles cleanly
    adj_lane_mid_offset = ego_lane_hw + adj_w * 0.5
    adj_lane_full_w = adj_w

    def _dist_to_sv_y(d_m: float) -> float:
      d_cl = max(0.0, min(80.0, float(d_m)))
      if d_cl <= 10.0:
        return 374.0 - (374.0 - 266.0) * (d_cl / 10.0)
      return 278.0 - (278.0 - (horizon_y + 46.0)) * min(1.0, (d_cl / 95.0) ** 0.65)

    # Precompute active FSD v3 Gap-Seeking Open Docking Slot so BOTH docking bay AND waiting curve share exact coordinates!
    gap_slot_info: dict[str, Any] | None = None
    _gap_show_side = 0
    if st.atc_gap_seek_mode in ("yield", "advance") or st.atc_overtake_stage in ("returning", "returning_backoff"):
      _gap_show_side = -1 if st.atc_blinker_req == "left" else 1
    elif st.atc_blinker_req in ("left", "right") and st.atc_phase == "waiting":
      _gap_show_side = -1 if st.atc_blinker_req == "left" else 1
    if _gap_show_side != 0 and not is_stop_hold:
      _slot_d = st.mr_left_slot if _gap_show_side < 0 else st.mr_right_slot
      if isinstance(_slot_d, dict) and bool(_slot_d.get("available", False)):
        _s0_m = max(4.0, _finite(_slot_d.get("slot_start_m", 0.0), 0.0))
        _s1_m = min(68.0, _finite(_slot_d.get("slot_end_m", 0.0), 0.0))
        _s_len = max(0.0, _finite(_slot_d.get("slot_len_m", _s1_m - _s0_m), 0.0))
        if _s1_m > _s0_m + 6.0 and _s_len >= 14.0:
          _y_near = _dist_to_sv_y(_s0_m)
          _y_far = _dist_to_sv_y(_s1_m)
          if _y_near > _y_far + 14.0:
            _lane_c = _gap_show_side * adj_lane_mid_offset
            _ym_s = _y_far + (_y_near - _y_far) * 0.42
            gap_slot_info = {
              "side": _gap_show_side, "lane_c": _lane_c,
              "y_near": _y_near, "y_far": _y_far,
              "ym_s": _ym_s, "xm_s": _lane_x(_lane_c, _ym_s),
              "s_len": _s_len,
            }

    def _draw_side_vehicles_and_bsd() -> None:
      # FSD v3: Luxury Perspective AR Docking Bay for Gap-Seeking Open Slot (drawn beneath side vehicles!)
      if gap_slot_info is not None:
        g_side = int(gap_slot_info["side"])
        lane_c = float(gap_slot_info["lane_c"])
        y_near = float(gap_slot_info["y_near"])
        y_far = float(gap_slot_info["y_far"])
        ym_s = float(gap_slot_info["ym_s"])
        xm_s = float(gap_slot_info["xm_s"])
        s_len = float(gap_slot_info["s_len"])
        hw_s = adj_lane_full_w * 0.31
        p_fl = (_lane_x(lane_c - hw_s, y_far), y_far)
        p_fr = (_lane_x(lane_c + hw_s, y_far), y_far)
        p_nr = (_lane_x(lane_c + hw_s, y_near), y_near)
        p_nl = (_lane_x(lane_c - hw_s, y_near), y_near)
        slot_pulse = 0.5 + 0.5 * math.sin(phase_m * 0.48)
        # 1) Soft translucent emerald docking floor carpet + delicate inner rim
        da.polygon([p_fl, p_fr, p_nr, p_nl], fill=(16, 224, 156, int(round((38 if theme == "dark" else 30) + 14 * slot_pulse))))
        da.line([p_fl, p_fr, p_nr, p_nl, p_fl], fill=(52, 238, 178, int(round(92 + 38 * slot_pulse))), width=2)
        # 2) Crisp Tesla/Genesis illuminated corner L-brackets at all 4 perspective corners!
        brk_c = (110, 255, 210, 240) if theme == "dark" else (5, 150, 105, 240)
        dy_b = max(6.0, min(14.0, (y_near - y_far) * 0.24))
        for (cx_f, cy_f, s_x, s_y) in (
          (p_fl[0], p_fl[1], +1, +1), (p_fr[0], p_fr[1], -1, +1),
          (p_nl[0], p_nl[1], +1, -1), (p_nr[0], p_nr[1], -1, -1),
        ):
          pb = _road_persp(cy_f)
          dx_b = max(6.0, 18.0 * pb)
          y_adj = cy_f + s_y * dy_b
          x_vert = _lane_x(lane_c + (-hw_s if s_x > 0 else hw_s), y_adj)
          da.line([(cx_f + s_x * dx_b, cy_f), (cx_f, cy_f), (x_vert, y_adj)], fill=brk_c, width=3)
        # 3) Subtle glowing docking tick centered on the ego-facing entry edge
        y_e0 = ym_s - (y_near - y_far) * 0.18
        y_e1 = ym_s + (y_near - y_far) * 0.18
        entry_off = lane_c - g_side * hw_s
        da.line([(_lane_x(entry_off, y_e0), y_e0), (_lane_x(entry_off, y_e1), y_e1)], fill=(125, 255, 224, int(round(165 + 75 * slot_pulse))), width=4)
        # 4) Compact emerald slot pill cleanly offset on the outer side of the docking bay (ZERO overlap with adjacent car labels!)
        if 566.0 <= xm_s <= 1354.0:
          sl_txt = f"슬롯 {int(round(s_len))}m"
          fo_sl, _ = self._smart_font(sl_txt, 15, bold=True)
          w_sl = d.textbbox((0, 0), sl_txt, font=fo_sl)[2] + 18
          outer_edge_x = _lane_x(lane_c + g_side * hw_s, ym_s)
          if g_side > 0:
            x_pill_s = int(round(min(1358.0 - w_sl, max(outer_edge_x + 12.0, xm_s + 26.0))))
            pin_x0, pin_x1 = outer_edge_x + 2.0, float(x_pill_s)
          else:
            x_pill_s = int(round(max(562.0, min(outer_edge_x - 12.0 - w_sl, xm_s - 26.0 - w_sl))))
            pin_x0, pin_x1 = float(x_pill_s + w_sl), outer_edge_x - 2.0
          y_pill_s = int(round(max(horizon_y + 38.0, min(312.0, ym_s - 13.0))))
          # Subtle luminous leader tick connecting the pill to the outer edge of the emerald docking bay
          if abs(pin_x1 - pin_x0) >= 4.0:
            da.line([(pin_x0, y_pill_s + 12.5), (pin_x1, y_pill_s + 12.5)], fill=(52, 238, 178, 185), width=2)
          stage_post_ui.append(lambda _x=x_pill_s, _y=y_pill_s, _t=sl_txt: self._pill(d, _x, _y, _t, "#064E3B" if theme == "dark" else "#DCFCE7", "#6EE7B7" if theme == "dark" else "#047857", "#10B981", size=15, pad_x=9, pad_y=2, radius=8, min_h=25))

      # FSD v3: Realistic Dual-Arrow Mutual Merge Collision Warning ("옆차 동시진입")
      # Clearly shows: (1) Subtle crimson danger glow in contested middle lane,
      # (2) 3D red vehicle cleanly INSIDE Lane ±2 with blinking inner turn signal + "옆차 동시진입" callout bubble,
      # (3) Forward-curving crimson 3D merge arrow from Lane ±2 car into the shared convergence point in Lane ±1,
      # (4) Pulsing concentric collision-warning ring + '!' badge right where BOTH cars' paths converge!
      for m_side, m_on, m_dist in (
        (-1, st.mr_mutual_left, st.mr_mutual_left_dist_m),
        (1, st.mr_mutual_right, st.mr_mutual_right_dist_m),
      ):
        if not m_on:
          continue
        d_mut = max(9.0, min(36.0, m_dist if m_dist > 0 else 17.0))
        y_m_tire = _dist_to_sv_y(d_mut)
        p_m_car = _road_persp(y_m_tire)
        m_pulse = 0.5 + 0.5 * math.sin(phase_m * 0.72)

        # World offsets: contested middle lane (Lane ±1) & 2-lanes-over origin lane (Lane ±2)
        mid_lane_c = m_side * (ego_lane_hw + adj_lane_full_w * 0.50)
        outer_lane_c = m_side * (ego_lane_hw + adj_lane_full_w * 1.50)

        # Shared convergence point in the contested middle lane where BOTH cars' arrows meet!
        ym_meet = max(horizon_y + 56.0, min(ego_tire_y - 98.0, y_m_tire - 44.0))
        xm_meet = _lane_x(mid_lane_c, ym_meet)

        # 1) Soft vertical crimson warning wash inside contested middle lane (no harsh rigid box!)
        y_mw0 = max(horizon_y + 34.0, ym_meet - 32.0)
        y_mw1 = min(ego_tire_y - 38.0, y_m_tire + 16.0)
        hw_mw = adj_lane_full_w * 0.40
        da.polygon([
          (_lane_x(mid_lane_c - hw_mw, y_mw0), y_mw0),
          (_lane_x(mid_lane_c + hw_mw, y_mw0), y_mw0),
          (_lane_x(mid_lane_c + hw_mw, y_mw1), y_mw1),
          (_lane_x(mid_lane_c - hw_mw, y_mw1), y_mw1),
        ], fill=(244, 63, 94, int(round((26 if theme == "dark" else 20) + 16 * m_pulse))))

        # 2) Forward-Curving 3D Crimson Merge Arrow (Lane ±2 red car hood -> shared convergence point in Lane ±1!)
        y_arc0 = max(horizon_y + 58.0, y_m_tire - max(10.0, 16.0 * p_m_car))
        y_arc1 = max(horizon_y + 46.0, min(y_arc0 - 26.0, ym_meet + 6.0))
        n_ma = 20
        ma_pts: list[tuple[float, float, float]] = []
        for ai_m in range(n_ma + 1):
          u_m = ai_m / n_ma
          ya_m = y_arc0 + (y_arc1 - y_arc0) * u_m
          pa_m = _road_persp(ya_m)
          u_ml = max(0.0, min(1.0, (u_m - 0.04) / 0.88))
          s_ml = u_ml * u_ml * u_ml * (10.0 + u_ml * (-15.0 + 6.0 * u_ml))
          x0_at_y = max(584.0, min(1336.0, _lane_x(outer_lane_c, ya_m)))
          # Stop tip cleanly on the outer rim of the central collision '!' ring!
          x1_at_y = _lane_x(mid_lane_c, ya_m) + m_side * 12.0
          xa_m = x0_at_y + (x1_at_y - x0_at_y) * s_ml
          hwa_m = max(6.0, (24.0 * (1.0 - 0.34 * u_m)) * pa_m)
          ma_pts.append((xa_m, ya_m, hwa_m))
        nk_m = n_ma - 3
        tx_m, ty_m, thw_m = ma_pts[-1]
        nx_m0, ny_m0, nhw_m0 = ma_pts[nk_m]
        adx_m, ady_m = tx_m - nx_m0, ty_m - ny_m0
        amg_m = math.hypot(adx_m, ady_m) or 1.0
        aux_m, auy_m = adx_m / amg_m, ady_m / amg_m
        anx_m, any_m = -auy_m, aux_m
        whw_m = max(nhw_m0 * 1.90, 12.0)
        p_tip_m = (tx_m + aux_m * 6.0, ty_m + auy_m * 6.0)
        wl_m = (nx_m0 - aux_m * 3.0 + anx_m * whw_m, ny_m0 - auy_m * 3.0 + any_m * whw_m * 0.50)
        wr_m = (nx_m0 - aux_m * 3.0 - anx_m * whw_m, ny_m0 - auy_m * 3.0 - any_m * whw_m * 0.50)
        ml_l: list[tuple[float, float]] = []
        ml_r: list[tuple[float, float]] = []
        mg_l: list[tuple[float, float]] = []
        mg_r: list[tuple[float, float]] = []
        for idx_m in range(nk_m + 1):
          xm_p, ym_p, hwm_p = ma_pts[idx_m]
          pp_m = ma_pts[max(0, idx_m - 1)]
          pn_m = ma_pts[min(n_ma, idx_m + 1)]
          dx_mp, dy_mp = pn_m[0] - pp_m[0], pn_m[1] - pp_m[1]
          mg_mp = math.hypot(dx_mp, dy_mp) or 1.0
          nx_mp, ny_mp = -dy_mp / mg_mp, dx_mp / mg_mp
          ml_l.append((xm_p + nx_mp * hwm_p, ym_p + ny_mp * hwm_p * 0.46))
          ml_r.append((xm_p - nx_mp * hwm_p, ym_p - ny_mp * hwm_p * 0.46))
          ghw_m = hwm_p * 1.50
          mg_l.append((xm_p + nx_mp * ghw_m, ym_p + ny_mp * ghw_m * 0.46))
          mg_r.append((xm_p - nx_mp * ghw_m, ym_p - ny_mp * ghw_m * 0.46))
        da.polygon(mg_l + [wl_m, p_tip_m, wr_m] + list(reversed(mg_r)), fill=(244, 63, 94, int(round(54 + 26 * m_pulse))))
        da.polygon(ml_l + [wl_m, p_tip_m, wr_m] + list(reversed(ml_r)), fill=(244, 63, 94, 192 if theme == "dark" else 180))
        da.line(ml_l + [wl_m, p_tip_m, wr_m] + list(reversed(ml_r)), fill=(253, 164, 175, 240) if theme == "dark" else (190, 18, 60, 235), width=2)
        m_flow = (phase_m * 0.55) % 6.0
        for bk_m in (2.0, 8.0, 14.0):
          kf_m = bk_m + m_flow
          ki_m = int(kf_m)
          if 1 <= ki_m < nk_m - 1:
            fr_m = kf_m - ki_m
            cx_m = ma_pts[ki_m][0] * (1.0 - fr_m) + ma_pts[ki_m + 1][0] * fr_m
            cy_m = ma_pts[ki_m][1] * (1.0 - fr_m) + ma_pts[ki_m + 1][1] * fr_m
            hw_mc = ma_pts[ki_m][2] * (1.0 - fr_m) + ma_pts[ki_m + 1][2] * fr_m
            xn_m, yn_m, _ = ma_pts[min(n_ma, ki_m + 2)]
            mg_m = math.hypot(xn_m - cx_m, yn_m - cy_m) or 1.0
            ux_m, uy_m = (xn_m - cx_m) / mg_m, (yn_m - cy_m) / mg_m
            px_m, py_m = -uy_m, ux_m
            csz_m = max(6.0, min(hw_mc * 0.90, 13.0))
            da.line([
              (cx_m - ux_m * csz_m * 0.25 + px_m * csz_m * 0.58, cy_m - uy_m * csz_m * 0.25 + py_m * csz_m * 0.58 * 0.52),
              (cx_m + ux_m * csz_m * 0.50, cy_m + uy_m * csz_m * 0.50),
              (cx_m - ux_m * csz_m * 0.25 - px_m * csz_m * 0.58, cy_m - uy_m * csz_m * 0.25 - py_m * csz_m * 0.58 * 0.52),
            ], fill=(255, 241, 245, 242), width=2)

        # 3) Pulsing Concentric Collision-Warning Ring + Crisp '!' Badge right where BOTH arrows converge in Lane ±1!
        r_imp = 14.0 + 3.5 * m_pulse
        da.ellipse((xm_meet - r_imp * 1.55, ym_meet - r_imp * 0.82, xm_meet + r_imp * 1.55, ym_meet + r_imp * 0.82), fill=(244, 63, 94, int(round(46 + 24 * m_pulse))), outline=(251, 113, 133, int(round(135 + 65 * m_pulse))), width=2)
        da.ellipse((xm_meet - 11.5, ym_meet - 11.5, xm_meet + 11.5, ym_meet + 11.5), fill=(136, 19, 55, 246) if theme == "dark" else (225, 29, 72, 248), outline=(254, 205, 211, 248), width=2)
        da.line([(xm_meet, ym_meet - 5.5), (xm_meet, ym_meet + 1.5)], fill=(255, 255, 255, 252), width=3)
        da.ellipse((xm_meet - 1.6, ym_meet + 4.0, xm_meet + 1.6, ym_meet + 7.2), fill=(255, 255, 255, 252))

        # 4) Actual 3D Red-Alert Vehicle cleanly INSIDE Lane ±2 (compact width so it never overlaps the yellow median!)
        adj_w_m_px = adj_lane_full_w * p_m_car
        sw_m = max(46, min(84, int(round((adj_w_m_px * 0.62) / 4.0) * 4)))
        m_base = self._sprite(("side_car", theme, "red"), lambda: self._make_side_car_sprite(theme, alert="red"))
        sh_m = max(32, int(m_base.height * sw_m / m_base.width))
        m_tilt = -5.5 if m_side < 0 else 5.5
        m_spr2 = self._sprite(
          ("side_car_mut1x", theme, sw_m, m_tilt),
          lambda b=m_base, w=sw_m, h=sh_m, ang=m_tilt: b.resize((w, h), Image.Resampling.LANCZOS).rotate(ang, resample=Image.Resampling.BICUBIC, expand=True),
        )
        m_car_x = max(596.0, min(1324.0, _lane_x(outer_lane_c, y_m_tire - sh_m * 0.28)))
        m_car_y0 = int(round(y_m_tire - sh_m * 0.86))
        rx_mh, ry_mh = sw_m * 0.52, max(7.0, sh_m * 0.23)
        da.ellipse((m_car_x - rx_mh, y_m_tire - ry_mh, m_car_x + rx_mh, y_m_tire + ry_mh * 0.65), fill=(244, 63, 94, int(round(44 + 24 * m_pulse))), outline=(251, 113, 133, int(round(165 + 65 * m_pulse))), width=2)
        da.paste_rgba_2x(m_spr2, m_car_x - m_spr2.width * 0.5, m_car_y0 - (m_spr2.height - sh_m) * 0.5)
        if int(phase_m * 0.42) % 2 == 0 or (m_pulse > 0.35):
          bx_sig = m_car_x + (-m_side) * (sw_m * 0.36)
          by_sig = y_m_tire - sh_m * 0.34
          da.ellipse((bx_sig - 10.0, by_sig - 7.5, bx_sig + 10.0, by_sig + 7.5), fill=(251, 191, 36, 125))
          da.ellipse((bx_sig - 4.0, by_sig - 3.2, bx_sig + 4.0, by_sig + 3.2), fill=(254, 240, 138, 252))

        # 5) Unambiguous Crimson Callout Bubble Directly Above the Lane ±2 Merging Car ("옆차 동시진입")
        m_txt = "옆차 동시진입"
        fo_m, _ = self._smart_font(m_txt, 16, bold=True)
        mw = d.textbbox((0, 0), m_txt, font=fo_m)[2] + 22
        mx0 = int(round(max(556.0, min(1364.0 - mw, m_car_x - mw * 0.5))))
        my0 = int(round(max(122.0, m_car_y0 - 40.0)))
        tip_mx = int(round(max(mx0 + 14, min(mx0 + mw - 14, m_car_x))))
        da.polygon([(tip_mx - 6, my0 + 28), (tip_mx + 6, my0 + 28), (tip_mx, my0 + 35)], fill=(244, 63, 94, 245))
        stage_post_ui.append(lambda _x=mx0, _y=my0, _t=m_txt: self._pill(d, _x, _y, _t, "#4C0519" if theme == "dark" else "#FFE4E6", "#FDA4AF" if theme == "dark" else "#BE123C", "#F43F5E", size=16, pad_x=11, pad_y=2, radius=9, border_w=2, min_h=29))

      da.flush()
      # Active lane-change / blinker / ATC target direction for enhanced 360-deg target-lane radar telemetry!
      lc_radar_side = 0
      if not is_stop_hold and not in_tunnel_3d and not roundabout_3d_active and not uturn_3d_active:
        if lc_is_active or lc_is_pre:
          lc_radar_side = lc_dir
        elif st.atc_active and atc_action_dir in (-1, 1) and st.atc_phase in ("pre_blink", "lane_change", "waiting", "manual_return"):
          lc_radar_side = atc_action_dir
        elif blk_lane_dir in (-1, 1):
          lc_radar_side = blk_lane_dir

      cutin_side_num = -1 if (st.cutin_active and st.cutin_side == "left") else (1 if (st.cutin_active and st.cutin_side == "right") else 0)
      cutin_car_drawn = False
      has_close_radar: dict[int, bool] = {-1: False, 1: False}
      def _sv_speed_and_vrel(sv_item: dict[str, Any]) -> tuple[int, float]:
        """Resolve adjacent vehicle absolute speed (km/h) & relative speed (m/s) from either v_kph or v_rel."""
        if sv_item.get("v_kph") is not None:
          vk = _finite(sv_item.get("v_kph", -1.0), -1.0)
          if vk >= 0.0:
            return int(round(vk)), (vk - st.v_kph) / 3.6
        if sv_item.get("v_rel") is not None:
          vr = _finite(sv_item.get("v_rel", 0.0), 0.0)
          vk = max(0, int(round(st.v_kph + vr * 3.6))) if st.v_kph >= 5.0 else -1
          return vk, vr
        return -1, 0.0

      # Render multi-radar adjacent vehicles back-to-front (farther first) with live distance + speed!
      sv_list = sorted(st.side_vehicles or [], key=lambda item: -_finite(item.get("d_rel", 0.0), 0.0))
      for sv in sv_list:
        side = -1 if int(_finite(sv.get("side", -1), -1)) < 0 else 1
        d_sv = max(0.0, min(80.0, _finite(sv.get("d_rel", 0.0), 0.0)))
        v_sv_kph, v_rel_sv = _sv_speed_and_vrel(sv)
        if d_sv < 10.5:
          has_close_radar[side] = True
        bsd_on = st.left_blindspot if side < 0 else st.right_blindspot
        blk_on = st.left_blinker if side < 0 else st.right_blinker
        is_cutin_sv = bool(cutin_side_num == side and st.cutin_dist_m > 0.0 and abs(d_sv - st.cutin_dist_m) <= 6.5)
        if is_cutin_sv:
          alert_lvl = "red"
          cutin_car_drawn = True
        elif bsd_on and d_sv < 13.0:
          alert_lvl = "red" if blk_on else "amber"
        else:
          alert_lvl = "normal"

        if d_sv <= 10.0:
          sv_tire_y = 374.0 - (374.0 - 266.0) * (d_sv / 10.0)
        else:
          t_sv = min(1.0, (d_sv / 95.0) ** 0.65)
          sv_tire_y = 278.0 - (278.0 - (horizon_y + 46.0)) * t_sv

        adj_w_px = adj_lane_full_w * _road_persp(sv_tire_y)
        sv_kind = "truck" if (d_sv >= 22.0 and 0 < v_sv_kph <= 82 and side > 0) else "sedan"
        sv_base = self._sprite(("side_car", theme, alert_lvl, sv_kind), lambda al=alert_lvl, kd=sv_kind: self._make_side_car_sprite(theme, alert=al, kind=kd))
        sw_c = int(round((adj_w_px * 0.58) / 4.0) * 4)
        sw_c = max(46, min(98, sw_c))
        sh_c = max(32, int(sv_base.height * sw_c / sv_base.width))
        sv_spr2 = self._sprite(
          ("side_car_sc1x", theme, alert_lvl, sv_kind, sw_c),
          lambda b=sv_base, w=sw_c, h=sh_c: b.resize((w, h), Image.Resampling.LANCZOS),
        )
        sx_c = _lane_x(side * adj_lane_mid_offset, sv_tire_y - sh_c * 0.28)
        if 545.0 <= sx_c <= 1375.0:
          car_y0 = int(round(sv_tire_y - sh_c * 0.91))
          da.paste_rgba_2x(sv_spr2, sx_c - sw_c / 2.0, car_y0)
          car_boxes.append((sx_c - sw_c * 0.5, float(car_y0), float(sw_c), float(sh_c)))
          if is_cutin_sv and car_y0 > 96:
            in_dir = -side
            ax0 = sx_c + in_dir * (sw_c * 0.45)
            ax1 = _road_center_x(sv_tire_y) - in_dir * 26.0
            ay = sv_tire_y - sh_c * 0.35
            if (in_dir > 0 and ax1 > ax0 + 18.0) or (in_dir < 0 and ax1 < ax0 - 18.0):
              a_col = (239, 68, 68, 240)
              da.line([(ax0, ay), (ax1, ay)], fill=a_col, width=5)
              da.polygon([(ax1 + in_dir * 14.0, ay), (ax1 - in_dir * 4.0, ay - 10.0), (ax1 - in_dir * 4.0, ay + 10.0)], fill=a_col)
            side_badge_queue.append({"x": sx_c, "y": car_y0 - 4.0, "side": side, "d": d_sv, "alert": "cutin", "text": f"끼어들기 {d_sv:.0f}m"})
          elif d_sv >= 3.0 and car_y0 > 96:
            sv_txt = f"{d_sv:.0f}m · {v_sv_kph}" if v_sv_kph >= 0 else f"{d_sv:.0f}m"
            side_badge_queue.append({"x": sx_c, "y": car_y0 - 4.0, "side": side, "d": d_sv, "alert": alert_lvl, "text": sv_txt})

      # If cut-in vehicle already entered inner handover zone (no longer in outer side_vehicles), still render directional inward arrow!
      if cutin_side_num in (-1, 1) and not cutin_car_drawn and st.cutin_dist_m > 0.0:
        d_ci_v = max(2.5, min(40.0, st.cutin_dist_m))
        ci_y = (374.0 - (374.0 - 266.0) * (d_ci_v / 10.0)) if d_ci_v <= 10.0 else (278.0 - (278.0 - (horizon_y + 46.0)) * min(1.0, (d_ci_v / 95.0) ** 0.65))
        in_dir = -cutin_side_num
        ax0 = _lane_x(cutin_side_num * 0.85, ci_y)
        ax1 = _road_center_x(ci_y) - in_dir * 18.0
        a_col = (239, 68, 68, 240)
        da.line([(ax0, ci_y - 16.0), (ax1, ci_y - 16.0)], fill=a_col, width=5)
        da.polygon([
          (ax1 + in_dir * 14.0, ci_y - 16.0),
          (ax1 - in_dir * 4.0, ci_y - 26.0),
          (ax1 - in_dir * 4.0, ci_y - 6.0),
        ], fill=a_col)

      # Option 1 (BSD/BCW) + Rear-Corner Radar Distance & Closing Speed!
      ex_ref = _road_center_x(ego_tire_y)
      for side, b_on, b_blk, rr_d, rr_cl, rr_rec in (
        (-1, st.left_blindspot, st.left_blinker, st.left_rear_dist_m, st.left_rear_closing_ms, st.left_rear_receding),
        (1, st.right_blindspot, st.right_blinker, st.right_rear_dist_m, st.right_rear_closing_ms, st.right_rear_receding),
      ):
        if not b_on:
          continue
        b_lvl = "red" if b_blk else "amber"
        if not has_close_radar[side]:
          sv_base = self._sprite(("side_car", theme, b_lvl, "sedan"), lambda al=b_lvl: self._make_side_car_sprite(theme, alert=al, kind="sedan"))
          sw_b = 94
          sh_b = int(sv_base.height * sw_b / sv_base.width)
          sv_spr2 = self._sprite(("side_car_sc1x", theme, b_lvl, "sedan", sw_b), lambda b=sv_base, w=sw_b, h=sh_b: b.resize((w, h), Image.Resampling.LANCZOS))
          bsd_tire_y = 372.0
          sx_b = _lane_x(side * adj_lane_mid_offset, bsd_tire_y - sh_b * 0.28)
          car_y0 = int(round(bsd_tire_y - sh_b * 0.91))
          da.paste_rgba_2x(sv_spr2, sx_b - sw_b / 2.0, car_y0)
          car_boxes.append((sx_b - sw_b * 0.5, float(car_y0), float(sw_b), float(sh_b)))
          if 0.5 <= rr_d < 24.9:
            v_rr = max(0, int(round(st.v_kph + rr_cl * 3.6))) if (st.v_kph >= 5.0 and abs(rr_cl) >= 0.3) else -1
            bsd_lbl = f"후측 {rr_d:.0f}m·{v_rr}" if v_rr >= 0 else f"사각 {rr_d:.0f}m"
          else:
            bsd_lbl = "사각지대"
          side_badge_queue.append({"x": sx_b, "y": car_y0 - 4.0, "side": side, "d": max(2.0, rr_d if rr_d > 0 else 4.0), "alert": b_lvl, "text": bsd_lbl})

        wave_spr2 = self._sprite(("bsd_wave1x", side, b_lvl, theme), lambda s=side, lv=b_lvl: self._make_bsd_wave_sprite(s, lv, theme))
        wx_b = ex_ref + side * 100 - wave_spr2.width * 0.5
        wy_b = 344.0 - wave_spr2.height * 0.5
        da.paste_rgba_2x(wave_spr2, wx_b, wy_b)

      # FSD v3: Adjacent-lane Convoy Badge (e.g. "군집 2대")
      for c_side, c_on, c_cnt in (
        (-1, st.mr_left_convoy_active, st.mr_left_convoy_count),
        (1, st.mr_right_convoy_active, st.mr_right_convoy_count),
      ):
        if not c_on or c_cnt < 2:
          continue
        c_txt = f"군집 {c_cnt}대"
        fo_c2, _ = self._smart_font(c_txt, 17, bold=True)
        cw2 = d.textbbox((0, 0), c_txt, font=fo_c2)[2] + 22
        cx2 = 562 if c_side < 0 else (1358 - cw2)
        stage_post_ui.append(lambda _x=cx2, _t=c_txt: self._pill(d, _x, 266, _t, pal["amber_soft"], pal["amber"], pal["amber"], size=17, pad_x=11, pad_y=3, radius=10, min_h=32))

      # Target-Side 3-Zone Lane-Change Radar Summary Card (전방 · 측방 · 후방 실시간 거리·속도!)
      if lc_radar_side in (-1, 1):
        rs = lc_radar_side
        # 1) Front-Side (Bus 1 Multi-Radar, nearest vehicle ahead >= 9m in target lane)
        front_svs = [sv for sv in sv_list if ((-1 if int(_finite(sv.get("side", 0), 0)) < 0 else 1) == rs) and _finite(sv.get("d_rel", 0.0), 0.0) >= 9.0]
        if front_svs:
          nf = min(front_svs, key=lambda x: _finite(x.get("d_rel", 99.0), 99.0))
          fd = _finite(nf.get("d_rel", 0.0), 0.0)
          fv_k, fv_rel = _sv_speed_and_vrel(nf)
          r1_val = f"{fd:.0f}m·{fv_k}" if fv_k > 0 else f"{fd:.0f}m"
          r1_col = pal["red"] if (fd < 14.0 and fv_rel < -1.0) else (pal["amber"] if (fd < 22.0 or fv_rel < -3.0) else ("#38E8FF" if theme == "dark" else "#0284C7"))
        else:
          r1_val, r1_col = "여유", pal["green_bright"] if theme == "dark" else pal["green"]

        # 2) Side / Front-Corner (0x1EA LF/RF + BSD + Multi-Radar < 9m)
        close_svs = [sv for sv in sv_list if ((-1 if int(_finite(sv.get("side", 0), 0)) < 0 else 1) == rs) and _finite(sv.get("d_rel", 99.0), 99.0) < 9.0]
        fc_blk = st.front_left_blocking if rs < 0 else st.front_right_blocking
        fc_d = st.front_left_dist_m if rs < 0 else st.front_right_dist_m
        s_bsd = st.left_blindspot if rs < 0 else st.right_blindspot
        if close_svs:
          nc = min(close_svs, key=lambda x: abs(_finite(x.get("d_rel", 99.0), 99.0)))
          cd = _finite(nc.get("d_rel", 0.0), 0.0)
          cv_k, cv_rel = _sv_speed_and_vrel(nc)
          rear_fast = (cd < 0.0 and cv_rel >= 1.5)
          r2_val = f"{cd:.0f}m·{cv_k}" + ("▲" if rear_fast else "") if cv_k > 0 else f"{cd:.0f}m"
          r2_col = pal["red"] if (s_bsd or abs(cd) < 6.0 or rear_fast) else pal["amber"]
        elif fc_blk and fc_d > 0.5:
          r2_val, r2_col = f"{fc_d:.1f}m 주의", pal["red"]
        elif s_bsd:
          r2_val, r2_col = "사각지대", pal["red"]
        else:
          r2_val, r2_col = "안전", pal["green_bright"] if theme == "dark" else pal["green"]

        # 3) Rear-Corner Radar (0x1EA / 0x162: 0.1~24.8m measured dist + closing speed, or 25m+ far approach)
        rr_d = st.left_rear_dist_m if rs < 0 else st.right_rear_dist_m
        rr_cl = st.left_rear_closing_ms if rs < 0 else st.right_rear_closing_ms
        rr_far = st.left_far_rear if rs < 0 else st.right_far_rear
        rr_rec = st.left_rear_receding if rs < 0 else st.right_rear_receding
        if 0.5 <= rr_d < 24.9:
          rv_k = max(0, int(round(st.v_kph + rr_cl * 3.6))) if (st.v_kph >= 5.0 and abs(rr_cl) >= 0.3) else 0
          arr_cl = "▲" if rr_cl >= 1.2 else ("▼" if rr_rec else "")
          r3_val = f"{rr_d:.0f}m·{rv_k}{arr_cl}" if rv_k > 0 else f"{rr_d:.0f}m{arr_cl}"
          r3_col = pal["red"] if (rr_cl >= 1.5 or rr_d < 10.0) else (pal["amber"] if rr_cl > 0.2 else ("#38E8FF" if theme == "dark" else "#0284C7"))
        elif rr_far:
          r3_val, r3_col = "25m+ 접근", pal["amber"]
        else:
          r3_val, r3_col = "안전", pal["green_bright"] if theme == "dark" else pal["green"]

        card_w, card_h = 152, 92
        cx_rc = 552 if rs < 0 else (1368 - card_w)
        # Auto-position cleanly in the wide-open outer upper wing (drop below 240px only if crowded on top)
        cy_rc = 114
        rc_bg = "#0B1422" if theme == "dark" else "#FFFFFF"
        rc_bd = pal["red"] if (r2_col == pal["red"] or r3_col == pal["red"]) else ("#25405E" if theme == "dark" else "#CBD5E1")
        rc_hdr = "◀ 좌측 레이더" if rs < 0 else "우측 레이더 ▶"
        rc_hdr_c = "#38E8FF" if theme == "dark" else "#0284C7"
        rc_rows = [("전방", r1_val, r1_col), ("측방", r2_val, r2_col), ("후방", r3_val, r3_col)]
        def _draw_lc_radar_card(_x=cx_rc, _y=cy_rc, _w=card_w, _h=card_h, _bg=rc_bg, _bd=rc_bd, _hdr=rc_hdr, _hc=rc_hdr_c, _rows=rc_rows) -> None:
          d.rounded_rectangle((_x, _y, _x + _w, _y + _h), radius=11, fill=_bg, outline=_bd, width=2 if _bd == pal["red"] else 1)
          self._text(d, (_x + _w // 2, _y + 13), _hdr, fill=_hc, size=13, bold=True, anchor="mm")
          d.line((_x + 10, _y + 24, _x + _w - 10, _y + 24), fill="#1E2F47" if theme == "dark" else "#E2E8F0", width=1)
          for ri, (rk, rv, rc) in enumerate(_rows):
            ry = _y + 36 + ri * 21
            self._text(d, (_x + 11, ry), rk, fill=pal["sub"], size=13, bold=True, anchor="lm")
            self._text(d, (_x + _w - 10, ry), rv, fill=rc, size=14, bold=True, anchor="rm", prefer_mono=True)
        stage_post_ui.append(_draw_lc_radar_card)

      # Far-Rear Approaching Vehicle Early Warning (skip duplicate if 3-zone radar card is already on this side!)
      for side, far_on, b_on, b_blk in (
        (-1, st.left_far_rear, st.left_blindspot, st.left_blinker),
        (1, st.right_far_rear, st.right_blindspot, st.right_blinker),
      ):
        if not far_on or b_on or (lc_radar_side == side):
          continue
        f_txt = "◀ 후방접근 25m+" if side < 0 else "후방접근 25m+ ▶"
        f_col = pal["red"] if b_blk else pal["amber"]
        f_bg = pal["red_soft"] if b_blk else pal["amber_soft"]
        fo_f, _ = self._smart_font(f_txt, 18, bold=True)
        fw = d.textbbox((0, 0), f_txt, font=fo_f)[2] + 24
        fx0 = 562 if side < 0 else (1358 - fw)
        stage_post_ui.append(lambda _x=fx0, _t=f_txt, _bg=f_bg, _c=f_col: self._pill(d, _x, 326, _t, _bg, _c, _c, size=18, pad_x=12, pad_y=4, radius=10, border_w=2, min_h=36))

    if is_stop_hold and st.lead_present:
      # Auto-Hold Stop View: 3D C-ITS Signal (if active) + Ego EV4 + Lead car dead-center + radar arcs
      _draw_road_3d_cits_signal()
      _draw_side_vehicles_and_bsd()
      lead_tire_y = 222.0
      lane_w_lead = 2.0 * ego_lane_hw * _road_persp(lead_tire_y)
      lead_spr = self._sprite(("lead_car", theme, True, False), lambda: self._make_rear_car_sprite(theme, braking=True, is_ego=False))
      lw = int(round((lane_w_lead * 0.58) / 4.0) * 4)
      lw = max(68, min(102, lw))
      lh = int(lead_spr.height * lw / lead_spr.width)
      lead_scaled2 = self._sprite(("lead_scaled1x", theme, True, lw), lambda: lead_spr.resize((lw, lh), Image.Resampling.LANCZOS))
      lx = _road_center_x(lead_tire_y)
      da.paste_rgba_2x(lead_scaled2, lx - lw / 2.0, lead_tire_y - lh * 0.91)

      # Glowing concentric cyan/emerald stop-distance arcs centered between ego EV4 and lead
      waves2 = self._sprite(("radar_waves1x", theme), lambda: self._make_radar_waves_sprite(theme))
      wx_mid = _road_center_x(254.0)
      da.paste_rgba_2x(waves2, wx_mid - waves2.width * 0.5, 220.0)

      # Ego Kia EV4 Fastback rear sprite dead-center in foreground (braking lights ON, 80% studio scale!)
      ego_spr = self._sprite(("ev4_rear", theme, True), lambda: self._make_ev4_rear_sprite(theme, braking=True))
      ew = 112
      eh = int(ego_spr.height * ew / ego_spr.width)
      ego_scaled2 = self._sprite(("ev4_rear_sc1x", theme, True, ew), lambda: ego_spr.resize((ew, eh), Image.Resampling.LANCZOS))
      ex = _road_center_x(ego_tire_y)
      da.paste_rgba_2x(ego_scaled2, ex - ew / 2.0, ego_tire_y - eh * 0.91)

      # Vibrant STOP 5.0m callout pill beside ego/lead gap
      sx, sy = int(round(wx_mid + 114)), 248
      da.polygon([(sx - 10, sy + 25), (sx + 2, sy + 17), (sx + 2, sy + 33)], fill=pal["green"])
      stage_post_ui.append(lambda _x=sx, _y=sy, _t=f"STOP  {st.lead_d_rel:.1f}m": self._pill(d, _x, _y, _t, pal["green"], "#041F15" if theme == "dark" else "#FFFFFF", None, size=25, pad_x=18, pad_y=8, radius=14, min_h=50))
    else:
      # Dynamic Driving View: 1px-Smooth Single-Mask Gradient Curved Path Ribbon (ZERO horizontal stripes!)
      if st.steer_pressed:
        p_mode = "ovr"
        p_near, p_mid, p_far = _hex_rgb("#F59E0B"), _hex_rgb("#FBBF24"), _hex_rgb(pal["road_top"])
        edge_near, edge_far = _hex_rgb("#FDE68A"), _hex_rgb(pal["road_top"])
      elif st.lat_active:
        if st.cits_stop_active:
          p_mode = "cits_stop"
          if theme == "dark":
            p_near, p_mid, p_far = (16, 212, 168), (244, 63, 94), (136, 19, 55)
            edge_near, edge_far = (125, 255, 224), (251, 113, 133)
          else:
            p_near, p_mid, p_far = (20, 196, 148), (244, 63, 94), (225, 29, 72)
            edge_near, edge_far = (12, 168, 108), (225, 29, 72)
        elif fsd_punch_on:
          p_mode = "punch"
          if theme == "dark":
            p_near, p_mid, p_far = (16, 232, 162), (245, 166, 35), (217, 119, 6)
            edge_near, edge_far = (142, 255, 218), (253, 224, 71)
          else:
            p_near, p_mid, p_far = (16, 204, 138), (245, 158, 11), (217, 119, 6)
            edge_near, edge_far = (12, 168, 108), (217, 119, 6)
        elif is_sharp_curve:
          p_mode = "sharp"
          if theme == "dark":
            p_near, p_mid, p_far = (16, 224, 146), (245, 158, 11), (185, 56, 36)
            edge_near, edge_far = (130, 255, 214), (251, 146, 60)
          else:
            p_near, p_mid, p_far = (20, 204, 132), (245, 158, 11), (249, 115, 22)
            edge_near, edge_far = (12, 168, 108), (217, 119, 6)
        elif theme == "dark":
          p_mode = "lat"
          p_near, p_mid, p_far = (16, 228, 152), (14, 198, 226), (14, 96, 134)
          edge_near, edge_far = (138, 255, 218), (56, 189, 248)
        else:
          p_mode = "lat"
          p_near, p_mid, p_far = (20, 204, 132), (26, 152, 236), (96, 165, 250)
          edge_near, edge_far = (12, 168, 108), (59, 130, 246)
      else:
        p_mode = "idle"
        p_near = (52, 68, 92) if theme == "dark" else (164, 178, 198)
        p_mid = (36, 48, 68) if theme == "dark" else (186, 198, 214)
        p_far = _hex_rgb(pal["road_top"])
        edge_near, edge_far = (88, 108, 138), p_far

      steps = 34
      path_top_y = horizon_y + 6.0
      lc_tgt_ok_p = ((vis_l >= 1) if lc_dir < 0 else (vis_r >= 1)) if lc_dir in (-1, 1) else False
      lc_blk_p = (st.left_blindspot or st.front_left_blocking or (solid_block_enabled and st.lane_left_solid)) if lc_dir < 0 else (
        st.right_blindspot or st.front_right_blocking or (solid_block_enabled and st.lane_right_solid)
      )
      lc_path_shift_w = 0.0
      if use_dyn_lanes and not tbt_branch_active:
        if lc_state == "laneChangeStarting" and lc_tgt_ok_p and not lc_blk_p:
          lc_path_shift_w = lc_dir * lane_pitch_w + road_lat_shift_w
        elif lc_state == "laneChangeFinishing" and abs(road_lat_shift_w) > 2.0:
          lc_path_shift_w = road_lat_shift_w

      def _ego_path_cx(yy: float) -> float:
        base_x = _road_center_x(yy)
        if abs(lc_path_shift_w) <= 1.0:
          return base_x
        t_p = _road_t(yy)
        u_p = max(0.0, min(1.0, (t_p - 0.12) / 0.62))
        # C2 quintic smootherstep: zero lateral jerk/kink leaving EV4 hood and settling into target lane!
        u_s = u_p * u_p * u_p * (10.0 + u_p * (-15.0 + 6.0 * u_p))
        return base_x + lc_path_shift_w * u_s * _road_persp(yy)

      left_edge_pts: list[tuple[float, float]] = []
      right_edge_pts: list[tuple[float, float]] = []
      for k in range(steps + 1):
        tk = k / steps
        yk = bot_y - (bot_y - path_top_y) * tk
        cxk = _ego_path_cx(yk)
        hwk = 96.0 * _road_persp(yk)
        left_edge_pts.append((cxk - hwk, yk))
        right_edge_pts.append((cxk + hwk, yk))

      # Unified Tesla/Genesis 3D Filled-Polygon Luminous Gradient Ribbon Helper (Sculpted 3D Arrowhead + Neon Under-Glow + Glossy Spine!)
      def _draw_luxury_3d_ribbon(
        pts_xyhw: list[tuple[float, float, float]],
        vgrad_tag: tuple[Any, ...],
        c_near: tuple[int, int, int],
        c_mid: tuple[int, int, int],
        c_far: tuple[int, int, int],
        rail_rgb: tuple[int, int, int],
        *,
        alpha: int | None = None,
        chev_stride: int = 8,
        y_normal_scale: float = 0.42,
        end_arrow: bool = True,
        flow_speed: float = 0.45,
      ) -> None:
        n_p = len(pts_xyhw)
        if n_p < 5:
          return
        # Determine arrowhead neck index cleanly back from final tip when sculpted 3D arrowhead is enabled
        neck_idx = n_p - 1
        arrow_geom: tuple[tuple[float, float], tuple[float, float], tuple[float, float]] | None = None
        if end_arrow:
          tip_x, tip_y, tip_hw = pts_xyhw[-1]
          target_arr_len = max(18.0, min(36.0, tip_hw * 1.95))
          acc_d = 0.0
          k_back = n_p - 1
          while k_back > 3 and acc_d < target_arr_len:
            acc_d += math.hypot(pts_xyhw[k_back][0] - pts_xyhw[k_back - 1][0], pts_xyhw[k_back][1] - pts_xyhw[k_back - 1][1])
            k_back -= 1
          neck_idx = max(3, min(n_p - 2, k_back))
          nk_x, nk_y, nk_hw = pts_xyhw[neck_idx]
          adx, ady = tip_x - nk_x, tip_y - nk_y
          amg = math.hypot(adx, ady) or 1.0
          aux, auy = adx / amg, ady / amg
          anx, any_ = -auy, aux
          # Perspective-scaled swept arrow wings + sharp pointed apex!
          wing_hw = max(nk_hw * 1.88, 17.0)
          wing_back = min(8.0, amg * 0.24)
          tip_ext = min(11.0, max(5.0, amg * 0.26))
          p_tip = (tip_x + aux * tip_ext, tip_y + auy * tip_ext)
          wing_l = (nk_x - aux * wing_back + anx * wing_hw, nk_y - auy * wing_back + any_ * wing_hw * y_normal_scale)
          wing_r = (nk_x - aux * wing_back - anx * wing_hw, nk_y - auy * wing_back - any_ * wing_hw * y_normal_scale)
          arrow_geom = (wing_l, p_tip, wing_r)

        shaft_n = neck_idx + 1
        left_r: list[tuple[float, float]] = []
        right_r: list[tuple[float, float]] = []
        glow_l: list[tuple[float, float]] = []
        glow_r: list[tuple[float, float]] = []
        for idx_r in range(shaft_n):
          xr, yr, hwr = pts_xyhw[idx_r]
          p_pr = pts_xyhw[max(0, idx_r - 1)]
          p_nx = pts_xyhw[min(n_p - 1, idx_r + 1)]
          dx_r, dy_r = p_nx[0] - p_pr[0], p_nx[1] - p_pr[1]
          mg_r = math.hypot(dx_r, dy_r) or 1.0
          nx_r, ny_r = -dy_r / mg_r, dx_r / mg_r
          left_r.append((xr + nx_r * hwr, yr + ny_r * hwr * y_normal_scale))
          right_r.append((xr - nx_r * hwr, yr - ny_r * hwr * y_normal_scale))
          ghw = hwr * 1.46
          glow_l.append((xr + nx_r * ghw, yr + ny_r * ghw * y_normal_scale))
          glow_r.append((xr - nx_r * ghw, yr - ny_r * ghw * y_normal_scale))

        if arrow_geom is not None:
          wing_l, p_tip, wing_r = arrow_geom
          # Outer soft neon asphalt under-glow aura (makes AR guidance visibly illuminate the dark road!)
          g_tip = (p_tip[0] + (p_tip[0] - pts_xyhw[neck_idx][0]) * 0.24, p_tip[1] + (p_tip[1] - pts_xyhw[neck_idx][1]) * 0.24)
          g_wl = (wing_l[0] + (wing_l[0] - pts_xyhw[neck_idx][0]) * 0.28, wing_l[1] + (wing_l[1] - pts_xyhw[neck_idx][1]) * 0.28)
          g_wr = (wing_r[0] + (wing_r[0] - pts_xyhw[neck_idx][0]) * 0.28, wing_r[1] + (wing_r[1] - pts_xyhw[neck_idx][1]) * 0.28)
          da.polygon(glow_l + [g_wl, g_tip, g_wr] + list(reversed(glow_r)), fill=(*c_mid, 42 if theme == "dark" else 28))
          body_poly = left_r + [wing_l, p_tip, wing_r] + list(reversed(right_r))
        else:
          da.polygon(glow_l + list(reversed(glow_r)), fill=(*c_mid, 38 if theme == "dark" else 24))
          body_poly = left_r + list(reversed(right_r))

        _paste_vgrad_polys(
          [body_poly],
          vgrad_tag,
          c_near, c_mid, c_far,
          alpha if alpha is not None else (212 if theme == "dark" else 198),
          mid_t=0.50, fade_start=0.82 if arrow_geom is not None else 0.76, fade_pow=1.35,
        )
        # Subtle glossy center spine highlight inside the 3D ribbon for acrylic/glass AR depth!
        if shaft_n >= 4:
          spine_pts = [(pts_xyhw[k][0], pts_xyhw[k][1]) for k in range(1, shaft_n)]
          if arrow_geom is not None:
            spine_pts.append((0.45 * pts_xyhw[neck_idx][0] + 0.55 * arrow_geom[1][0], 0.45 * pts_xyhw[neck_idx][1] + 0.55 * arrow_geom[1][1]))
          da.line(spine_pts, fill=(235, 255, 255, 58 if theme == "dark" else 76), width=3)

        # Continuous luminous glowing outer border rails wrapping smoothly around shaft AND arrowhead wings/tip!
        for rail_pts in (left_r, right_r):
          run_pts: list[tuple[float, float]] = []
          run_key: tuple[int, int] | None = None
          for rk_i in range(shaft_n - 1):
            u_r = rk_i / max(1, shaft_n - 1)
            sf_r = _stage_x_fade(0.5 * (pts_xyhw[rk_i][0] + pts_xyhw[rk_i + 1][0]))
            fade_r = 1.0 if arrow_geom is not None else (1.0 - max(0.0, (u_r - 0.72) / 0.28) ** 1.3)
            al_r = int(round(235 * sf_r * fade_r))
            if al_r <= 14:
              if run_key is not None and len(run_pts) >= 2:
                da.line(run_pts, fill=(*rail_rgb, run_key[0]), width=run_key[1])
              run_pts = []
              run_key = None
              continue
            al_q = al_r if al_r >= 225 else (al_r & ~3)
            w_rl = 3 if u_r < 0.48 else 2
            cur_k = (al_q, w_rl)
            if cur_k == run_key and run_pts:
              run_pts.append(rail_pts[rk_i + 1])
            else:
              if run_key is not None and len(run_pts) >= 2:
                da.line(run_pts, fill=(*rail_rgb, run_key[0]), width=run_key[1])
              run_pts = [rail_pts[rk_i], rail_pts[rk_i + 1]]
              run_key = cur_k
          if run_key is not None and len(run_pts) >= 2:
            da.line(run_pts, fill=(*rail_rgb, run_key[0]), width=run_key[1])
        if arrow_geom is not None:
          wing_l, p_tip, wing_r = arrow_geom
          sf_t = _stage_x_fade(p_tip[0])
          al_t = int(round(248 * max(0.45, sf_t)))
          da.line([left_r[-1], wing_l, p_tip, wing_r, right_r[-1]], fill=(*rail_rgb, al_t), width=2)
          da.line([wing_l, p_tip, wing_r], fill=(245, 255, 255, int(al_t * 0.88)), width=2)

        # Crisp well-spaced flowing white directional chevrons gliding along shaft (stop cleanly before arrowhead neck!)
        c_flow = (phase_m * flow_speed) % float(chev_stride)
        bk = 2.0
        max_bk = float(shaft_n - 3) if arrow_geom is not None else float(n_p - 3)
        while bk < max_bk:
          kf = bk + c_flow
          ki = int(kf)
          if 1 <= ki < shaft_n - 2:
            fr = kf - ki
            xca = pts_xyhw[ki][0] * (1.0 - fr) + pts_xyhw[ki + 1][0] * fr
            yca = pts_xyhw[ki][1] * (1.0 - fr) + pts_xyhw[ki + 1][1] * fr
            hwa_c = pts_xyhw[ki][2] * (1.0 - fr) + pts_xyhw[ki + 1][2] * fr
            xna, yna, _ = pts_xyhw[min(n_p - 1, ki + 2)]
            mga = math.hypot(xna - xca, yna - yca) or 1.0
            uxa, uya = (xna - xca) / mga, (yna - yca) / mga
            pxa, pya = -uya, uxa
            csz = max(8.0, min(hwa_c * 0.88, 21.0))
            sf_c = _stage_x_fade(xca)
            al_c = int(round(238 * sf_c))
            if al_c > 24:
              da.line([
                (xca - uxa * csz * 0.24 + pxa * csz * 0.54, yca - uya * csz * 0.24 + pya * csz * 0.54 * y_normal_scale),
                (xca + uxa * csz * 0.50, yca + uya * csz * 0.50),
                (xca - uxa * csz * 0.24 - pxa * csz * 0.54, yca - uya * csz * 0.24 - pya * csz * 0.54 * y_normal_scale),
              ], fill=(255, 255, 255, al_c), width=max(2, int(csz * 0.16)))
          bk += float(chev_stride)

      # Unified Luxury 3D Lane-Change Hero Flag (fires for BOTH ATC/FSD v3 auto lane changes AND manual blinker lane changes!)
      atc_sweep_hero = bool(
        (not pink_ribbon_active)
        and (not is_stop_hold)
        and (not roundabout_3d_active)
        and (not uturn_3d_active)
        and st.atc_active
        and atc_action_dir in (-1, 1)
        and st.atc_phase in ("pre_blink", "lane_change", "turn")
      )
      manual_lc_hero = bool(
        (not atc_sweep_hero)
        and (not pink_ribbon_active)
        and (not is_stop_hold)
        and (not roundabout_3d_active)
        and (not uturn_3d_active)
        and use_dyn_lanes
        and (not tbt_branch_active)
        and lc_state == "laneChangeStarting"
        and lc_tgt_ok_p
        and (not lc_blk_p)
      )
      lc_sweep_hero = bool(atc_sweep_hero or manual_lc_hero)
      if not (pink_ribbon_active or lc_sweep_hero or roundabout_3d_active or uturn_3d_active):
        path_alpha = 166 if theme == "dark" else 164
        _paste_vgrad_polys(
          [left_edge_pts + list(reversed(right_edge_pts))],
          ("ego_path", p_mode, theme, False),
          p_near, p_mid, p_far, path_alpha, mid_t=0.50, fade_start=0.68, fade_pow=1.45,
        )
        for k in range(steps):
          tm = (k + 0.5) / steps
          ec = _lerp_rgb(edge_near, edge_far, tm)
          al_e = int(round(235 * (1.0 - max(0.0, (tm - 0.68) / 0.32) ** 1.35)))
          if al_e > 12:
            w_e = 3 if k < steps // 2 else 2
            da.line((left_edge_pts[k], left_edge_pts[k + 1]), fill=(*ec, al_e), width=w_e)
            da.line((right_edge_pts[k], right_edge_pts[k + 1]), fill=(*ec, al_e), width=w_e)
      elif not (roundabout_3d_active or uturn_3d_active):
        # Subtle muted straight-continuation hint ONLY on highway Y-fork / lane-change (never muddy straight bar behind U-turn/Roundabout!)
        _paste_vgrad_polys(
          [left_edge_pts + list(reversed(right_edge_pts))],
          ("ego_path", p_mode, theme, True),
          p_near, p_mid, p_far, 44 if theme == "dark" else 36, mid_t=0.50, fade_start=0.58, fade_pow=1.55,
        )

      # Animated speed-synced glowing forward chevrons gliding inside the 3D driving path ribbon!
      if st.lat_active and not (pink_ribbon_active or lc_sweep_hero or roundabout_3d_active or uturn_3d_active):
        chev_stride = 14.0 if fsd_punch_on else 16.0
        chev_phase = (phase_m * (1.45 if fsd_punch_on else 1.0)) % chev_stride
        z_c = 15.0 + chev_phase
        while z_c < 98.0:
          yc_f = _z_m_to_y(z_c)
          if path_top_y + 18.0 < yc_f < 352.0:
            pc = _road_persp(yc_f)
            xc0 = _ego_path_cx(yc_f)
            xc1 = _ego_path_cx(yc_f - 14.0 * pc)
            hw_c = 54.0 * pc
            al_c = int(round((195 if fsd_punch_on else 160) * (1.0 - _road_t(yc_f) * 0.65)))
            c_ch = (255, 245, 200, al_c) if (is_sharp_curve or fsd_punch_on) else (232, 255, 250, al_c)
            da.line([
              (xc0 - hw_c, yc_f),
              (xc1, yc_f - 14.0 * pc),
              (xc0 + hw_c, yc_f),
            ], fill=c_ch, width=max(2, int(4.6 * pc)))
          z_c += chev_stride

      # ccNC Glowing Pink/Coral Guidance Ribbon drawn cleanly OVER ego path & UNDER vehicles!
      _draw_tbt_pink_ribbon()

      # 3D Animated Luxury Lane-Change / Turn / Gap-Seeking Guidance Ribbon!
      atc_wait_active = bool(
        (not pink_ribbon_active)
        and (not is_stop_hold)
        and (not roundabout_3d_active)
        and (not uturn_3d_active)
        and st.atc_active
        and atc_action_dir in (-1, 1)
        and st.atc_phase == "waiting"
      )
      if lc_sweep_hero or atc_wait_active:
        eff_sw_dir = atc_action_dir if (atc_sweep_hero or atc_wait_active) else lc_dir
        atc_steps = 30
        atc_y0 = ego_tire_y - 24.0
        atc_is_wait = bool(atc_wait_active and not lc_sweep_hero)
        atc_is_turn = bool(atc_sweep_hero and st.atc_phase == "turn")
        atc_is_pre = bool(atc_sweep_hero and st.atc_phase == "pre_blink")
        arc_pts: list[tuple[float, float, float]] = []
        if atc_is_turn and city_xroad_3d_active:
          # Follow the REAL 4-way crossroad: cross stop bar straight -> smooth 90-deg corner -> center of real cross-street lane!
          yt_x, yb_x, ym_x, sc_x = xr_g["y_top"], xr_g["y_bot"], xr_g["y_mid"], xr_g["sc"]
          y_tgt_cross = (0.5 * (yt_x + ym_x) + 1.0) if eff_sw_dir < 0 else (0.5 * (ym_x + yb_x) + 4.0)
          x_ego_0 = _road_center_x(atc_y0)
          x_ego_ent = _road_center_x(yb_x)
          y_ent_knee = min(atc_y0 - 12.0, yb_x + 6.0)
          x_arm_join = _lane_x(road_l_off if eff_sw_dir < 0 else road_r_off, y_tgt_cross) + eff_sw_dir * 42.0
          x_turn_exit = 556.0 if eff_sw_dir < 0 else 1364.0
          for ai in range(atc_steps + 1):
            u = ai / atc_steps
            if u < 0.28:
              lu = u / 0.28
              xa = x_ego_0 + (x_ego_ent - x_ego_0) * lu
              ya = atc_y0 + (y_ent_knee - atc_y0) * lu
            elif u < 0.72:
              bu = (u - 0.28) / 0.44
              inv = 1.0 - bu
              xa = inv * inv * x_ego_ent + 2.0 * inv * bu * x_ego_ent + bu * bu * x_arm_join
              ya = inv * inv * y_ent_knee + 2.0 * inv * bu * y_tgt_cross + bu * bu * y_tgt_cross
            else:
              su = (u - 0.72) / 0.28
              xa = x_arm_join + (x_turn_exit - x_arm_join) * su
              ya = y_tgt_cross + (4.0 if eff_sw_dir < 0 else 5.0) * su
            pa = _road_persp(ya)
            hwa = max(11.0, (42.0 * (1.0 - 0.54 * u)) * pa)
            arc_pts.append((max(548.0, min(1372.0, xa)), ya, hwa))
        elif atc_is_wait:
          # Smart Waiting / Gap-Seeking Preview Curve:
          # Case A: Open emerald gap slot exists -> curve gracefully straight into the open slot center (NEVER hits adjacent cars!)
          # Case B: Blocked (solid line / BSD / 2-lane mutual merge) -> respectful short amber/crimson ghost arc pausing cleanly at divider!
          has_target_slot = bool(gap_slot_info is not None and int(gap_slot_info["side"]) == eff_sw_dir)
          if has_target_slot and gap_slot_info is not None:
            y_end_w = max(horizon_y + 58.0, min(atc_y0 - 52.0, float(gap_slot_info["y_far"]) + (float(gap_slot_info["y_near"]) - float(gap_slot_info["y_far"])) * 0.44))
            delta_target_w = eff_sw_dir * lane_pitch_w + road_lat_shift_w
            w_steps = 26
            for ai in range(w_steps + 1):
              u = ai / w_steps
              ya = atc_y0 + (y_end_w - atc_y0) * u
              pa = _road_persp(ya)
              u_l = max(0.0, min(1.0, (u - 0.12) / 0.78))
              s_u = u_l * u_l * u_l * (10.0 + u_l * (-15.0 + 6.0 * u_l))
              xa = max(552.0, min(1368.0, _road_center_x(ya) + delta_target_w * s_u * pa))
              hwa = max(10.0, (32.0 * (1.0 - 0.28 * u)) * pa)
              arc_pts.append((xa, ya, hwa))
            _draw_luxury_3d_ribbon(
              arc_pts, ("atc_wait_slot", theme),
              (34, 211, 238), (16, 224, 168), (52, 238, 178),
              (125, 255, 224) if theme == "dark" else (5, 150, 105),
              alpha=132 if theme == "dark" else 120,
              chev_stride=7, y_normal_scale=0.38, end_arrow=True, flow_speed=0.52,
            )
          else:
            # Blocked / holding preview:
            div_off_b = eff_sw_dir * ego_lane_hw
            hold_is_mutual = bool((eff_sw_dir < 0 and st.mr_mutual_left) or (eff_sw_dir > 0 and st.mr_mutual_right))
            hold_is_danger = bool(
              hold_is_mutual
              or (eff_sw_dir < 0 and st.left_blindspot)
              or (eff_sw_dir > 0 and st.right_blindspot)
            )
            h_pulse = 0.55 + 0.45 * math.sin(phase_m * 0.68)
            if hold_is_mutual:
              # Mutual merge cancel: show BOTH EV4's cancelled ghost trajectory aiming at the SAME contested Lane ±1 spot
              # AND the glowing crimson barrier shield + 'X' cancel badge on the blocked divider!
              d_mut_h = st.mr_mutual_left_dist_m if eff_sw_dir < 0 else st.mr_mutual_right_dist_m
              y_mt_h = _dist_to_sv_y(max(9.0, min(36.0, d_mut_h if d_mut_h > 0 else 17.0)))
              ym_meet_h = max(horizon_y + 56.0, min(ego_tire_y - 98.0, y_mt_h - 44.0))
              # 1) EV4's cancelled ghost dashed S-curve heading from EV4 hood -> contested middle lane convergence spot!
              delta_mut_w = eff_sw_dir * lane_pitch_w + road_lat_shift_w
              ev_pts: list[tuple[float, float]] = []
              n_ev = 20
              y_ev1 = min(atc_y0 - 48.0, ym_meet_h + 14.0)
              for ei_m in range(n_ev + 1):
                eu = ei_m / n_ev
                ey = atc_y0 + (y_ev1 - atc_y0) * eu
                ep = _road_persp(ey)
                eu_l = max(0.0, min(1.0, (eu - 0.06) / 0.86))
                es = eu_l * eu_l * eu_l * (10.0 + eu_l * (-15.0 + 6.0 * eu_l))
                # Stop cleanly on EV4's side of the central '!' impact ring!
                ex_m = _road_center_x(ey) + delta_mut_w * es * ep - eff_sw_dir * 12.0 * (eu ** 2)
                ev_pts.append((max(552.0, min(1368.0, ex_m)), ey))
              for si_e in range(0, n_ev - 1, 2):
                p0_e, p1_e = ev_pts[si_e], ev_pts[si_e + 1]
                al_e = int(round((145 if theme == "dark" else 165) * (1.0 - 0.22 * (si_e / n_ev))))
                w_e = max(3, int(6.5 * _road_persp(p0_e[1])))
                da.line([p0_e, p1_e], fill=(244, 63, 94, int(al_e * 0.45)), width=w_e + 5)
                da.line([p0_e, p1_e], fill=(253, 164, 175, al_e) if theme == "dark" else (225, 29, 72, al_e), width=w_e)
              # Small ghost arrowhead pointing toward the '!' collision spot
              xt_e, yt_e = ev_pts[-1]
              xp_e, yp_e = ev_pts[-3]
              mg_e = math.hypot(xt_e - xp_e, yt_e - yp_e) or 1.0
              ux_e, uy_e = (xt_e - xp_e) / mg_e, (yt_e - yp_e) / mg_e
              px_e, py_e = -uy_e, ux_e
              da.polygon([
                (xt_e + ux_e * 9.0, yt_e + uy_e * 9.0),
                (xt_e - ux_e * 5.0 + px_e * 8.0, yt_e - uy_e * 5.0 + py_e * 8.0),
                (xt_e - ux_e * 5.0 - px_e * 8.0, yt_e - uy_e * 5.0 - py_e * 8.0),
              ], fill=(253, 164, 175, 210) if theme == "dark" else (225, 29, 72, 220))
              # 2) Pulsing crimson barrier shield + circular 'X' cancel emblem right on the blocked lane divider!
              yb0, yb1 = max(horizon_y + 72.0, 210.0), min(atc_y0 - 22.0, 326.0)
              shield_pts = [(_lane_x(div_off_b, yb0), yb0), (_lane_x(div_off_b, yb1), yb1)]
              da.line(shield_pts, fill=(244, 63, 94, int(round(95 * h_pulse))), width=13)
              da.line(shield_pts, fill=(251, 113, 133, int(round(232 * h_pulse))), width=4)
              ym_x = 0.5 * (yb0 + yb1) + 12.0
              xm_x = _lane_x(div_off_b, ym_x)
              r_x = 11.5
              da.ellipse((xm_x - r_x - 3, ym_x - r_x - 3, xm_x + r_x + 3, ym_x + r_x + 3), fill=(244, 63, 94, int(round(75 * h_pulse))))
              da.ellipse((xm_x - r_x, ym_x - r_x, xm_x + r_x, ym_x + r_x), fill=(76, 5, 25, 245) if theme == "dark" else (255, 228, 230, 248), outline=(251, 113, 133, 245) if theme == "dark" else (225, 29, 72, 245), width=2)
              xr_c = (255, 241, 245, 248) if theme == "dark" else (190, 18, 60, 248)
              da.line([(xm_x - 4.8, ym_x - 4.8), (xm_x + 4.8, ym_x + 4.8)], fill=xr_c, width=3)
              da.line([(xm_x + 4.8, ym_x - 4.8), (xm_x - 4.8, ym_x + 4.8)], fill=xr_c, width=3)
            else:
              # Solid line / BSD hold preview: sleek compact translucent amber/crimson arc pausing at perspective-aligned divider shield!
              y_end_b = max(horizon_y + 96.0, min(atc_y0 - 54.0, 266.0))
              delta_hold_w = eff_sw_dir * (ego_lane_hw * 0.96) + road_lat_shift_w
              b_steps = 22
              for ai in range(b_steps + 1):
                u = ai / b_steps
                ya = atc_y0 + (y_end_b - atc_y0) * u
                pa = _road_persp(ya)
                u_l = max(0.0, min(1.0, (u - 0.04) / 0.80))
                s_u = u_l * u_l * u_l * (10.0 + u_l * (-15.0 + 6.0 * u_l))
                xa = max(552.0, min(1368.0, _road_center_x(ya) + delta_hold_w * s_u * pa))
                hwa = max(8.5, (24.0 * (1.0 - 0.30 * u)) * pa)
                arc_pts.append((xa, ya, hwa))
              if hold_is_danger:
                hc_n, hc_m, hc_f = (244, 63, 94), (251, 113, 133), (245, 158, 11)
                hr_c = (253, 164, 175) if theme == "dark" else (225, 29, 72)
              else:
                hc_n, hc_m, hc_f = (245, 158, 11), (251, 191, 36), (217, 119, 6)
                hr_c = (253, 224, 71) if theme == "dark" else (217, 119, 6)
              _draw_luxury_3d_ribbon(
                arc_pts, ("atc_wait_hold", hold_is_danger, theme),
                hc_n, hc_m, hc_f, hr_c,
                alpha=122 if theme == "dark" else 112,
                chev_stride=6, y_normal_scale=0.38, end_arrow=False, flow_speed=0.38,
              )
              yt_b = arc_pts[-1][1]
              yb0, yb1 = max(horizon_y + 28.0, yt_b - 22.0), min(atc_y0 - 18.0, yt_b + 20.0)
              shield_pts = [(_lane_x(div_off_b, yb0), yb0), (_lane_x(div_off_b, yb1), yb1)]
              da.line(shield_pts, fill=(*hc_m, int(round(125 * h_pulse))), width=11)
              da.line(shield_pts, fill=(*hr_c, int(round(242 * h_pulse))), width=4)
        else:
          # Active Lane Change / Pre-Blink / Turn: rooted dead-center on EV4's front hood (_road_center_x),
          # C2 quintic smootherstep S-curve landing DEAD-CENTER in target lane (ZERO detachment during road_lat_shift_w!)
          # Detect Consecutive 2-Lane Change ("먼저 ① 1단계 차로 -> 그다음 ② 최종 목표 차로") automatically!
          multi_step2_lane = 0
          if (not atc_is_turn) and (lc_state != "laneChangeFinishing") and use_dyn_lanes and ego_lane_tot >= 3 and 1 <= ego_lane_cur <= ego_lane_tot:
            vis_side_m = vis_r if eff_sw_dir > 0 else vis_l
            if vis_side_m >= 2:
              inferred_tgt_l = 0
              if 1 <= st.atc_target_lane <= ego_lane_tot:
                inferred_tgt_l = st.atc_target_lane
              elif st.atc_queued_dir == ("left" if eff_sw_dir < 0 else "right"):
                inferred_tgt_l = max(1, min(ego_lane_tot, ego_lane_cur + 2 * eff_sw_dir))
              elif st.atc_action in ("pre_lane_right", "fork_right") or (tbt_show and st.tbt_dir in ("fork_right", "right") and eff_sw_dir > 0):
                inferred_tgt_l = ego_lane_tot
              elif st.atc_action in ("pre_lane_left", "fork_left") or (tbt_show and st.tbt_dir in ("fork_left", "left", "uturn") and eff_sw_dir < 0):
                inferred_tgt_l = 1
              if inferred_tgt_l > 0 and (inferred_tgt_l - ego_lane_cur) * eff_sw_dir >= 2:
                multi_step2_lane = inferred_tgt_l

          atc_y1 = horizon_y + (72.0 if atc_is_turn else (146.0 if multi_step2_lane > 0 else 46.0))
          # If a vehicle is ahead in the Step-1 target lane, end Step-1 arrowhead cleanly BEHIND its rear bumper (ZERO overlap!)
          if (not atc_is_turn) and (lc_state != "laneChangeFinishing"):
            tgt_min_d = 999.0
            for _sv in (st.side_vehicles or []):
              _sv_side = -1 if int(_finite(_sv.get("side", 0), 0)) < 0 else 1
              _sv_d = _finite(_sv.get("d_rel", 0.0), 0.0)
              if _sv_side == eff_sw_dir and 14.0 <= _sv_d < tgt_min_d:
                tgt_min_d = _sv_d
            if tgt_min_d < 70.0:
              y_car_rear = _dist_to_sv_y(tgt_min_d) + 12.0
              atc_y1 = max(atc_y1, min(atc_y0 - 68.0, y_car_rear))
          if atc_is_turn:
            delta_target_w = eff_sw_dir * 2.15 * lane_pitch_w + road_lat_shift_w
          elif lc_state == "laneChangeFinishing":
            delta_target_w = road_lat_shift_w
          else:
            delta_target_w = eff_sw_dir * lane_pitch_w + road_lat_shift_w
          for ai in range(atc_steps + 1):
            u = ai / atc_steps
            ya = atc_y0 + (atc_y1 - atc_y0) * u
            pa = _road_persp(ya)
            if atc_is_turn:
              lat_w = delta_target_w * (u ** 1.75)
            else:
              u_l = max(0.0, min(1.0, (u - 0.06) / 0.70))
              s_u = u_l * u_l * u_l * (10.0 + u_l * (-15.0 + 6.0 * u_l))
              lat_w = delta_target_w * s_u
            xa = max(552.0, min(1368.0, _road_center_x(ya) + lat_w * pa))
            base_hw = 46.0 if multi_step2_lane > 0 else 54.0
            hwa = max(10.0, (base_hw * (1.0 - (0.42 if multi_step2_lane > 0 else 0.34) * u)) * pa)
            arc_pts.append((xa, ya, hwa))

          # STEP 2 CONTINUATION RIBBON & FINAL DESTINATION BAY (for consecutive 2-lane change: ① 먼저 여기 -> ② 최종 목표!)
          if multi_step2_lane > 0:
            step1_lane_num = ego_lane_cur + eff_sw_dir
            step2_lane_off = eff_sw_dir * (lane_pitch_w + adj_w)
            delta_step2_w = step2_lane_off + road_lat_shift_w
            # Clean 20px breathing gap ahead of Step-1 arrowhead so both steps read crisply with ZERO seam zigzag!
            y_s2_start = max(horizon_y + 82.0, atc_y1 - 20.0)
            y_s2_end = max(horizon_y + 42.0, min(y_s2_start - 54.0, horizon_y + 48.0))

            # 1) Final Target Lane (Step 2) Illuminated 4-Corner Sky-Cyan Destination Bay!
            bay2_y_far = max(horizon_y + 34.0, y_s2_end - 10.0)
            bay2_y_near = min(y_s2_start - 6.0, y_s2_end + 36.0)
            if bay2_y_near > bay2_y_far + 14.0:
              hw_b2 = adj_lane_full_w * 0.32
              b2_fl = (_lane_x(step2_lane_off - hw_b2, bay2_y_far), bay2_y_far)
              b2_fr = (_lane_x(step2_lane_off + hw_b2, bay2_y_far), bay2_y_far)
              b2_nr = (_lane_x(step2_lane_off + hw_b2, bay2_y_near), bay2_y_near)
              b2_nl = (_lane_x(step2_lane_off - hw_b2, bay2_y_near), bay2_y_near)
              s2_pulse = 0.5 + 0.5 * math.sin(phase_m * 0.52)
              da.polygon([b2_fl, b2_fr, b2_nr, b2_nl], fill=(56, 189, 248, int(round((36 if theme == "dark" else 28) + 16 * s2_pulse))))
              da.line([b2_fl, b2_fr, b2_nr, b2_nl, b2_fl], fill=(125, 211, 252, int(round(105 + 45 * s2_pulse))), width=2)
              brk2_c = (186, 230, 253, 242) if theme == "dark" else (2, 132, 199, 242)
              dy_b2 = max(5.0, min(11.0, (bay2_y_near - bay2_y_far) * 0.28))
              for (cx_2, cy_2, sx_2, sy_2) in (
                (b2_fl[0], b2_fl[1], +1, +1), (b2_fr[0], b2_fr[1], -1, +1),
                (b2_nl[0], b2_nl[1], +1, -1), (b2_nr[0], b2_nr[1], -1, -1),
              ):
                p2_b = _road_persp(cy_2)
                dx_b2 = max(5.0, 14.0 * p2_b)
                y_a2 = cy_2 + sy_2 * dy_b2
                x_v2 = _lane_x(step2_lane_off + (-hw_b2 if sx_2 > 0 else hw_b2), y_a2)
                da.line([(cx_2 + sx_2 * dx_b2, cy_2), (cx_2, cy_2), (x_v2, y_a2)], fill=brk2_c, width=3)

            # 2) Step 2 Continuation Luxury 3D S-Curve Ribbon (Step-1 lane center -> Final Target Lane center!)
            s2_steps = 22
            s2_pts: list[tuple[float, float, float]] = []
            for ai2 in range(s2_steps + 1):
              u2 = ai2 / s2_steps
              y2 = y_s2_start + (y_s2_end - y_s2_start) * u2
              p2 = _road_persp(y2)
              u2_l = max(0.0, min(1.0, (u2 - 0.04) / 0.78))
              s2_u = u2_l * u2_l * u2_l * (10.0 + u2_l * (-15.0 + 6.0 * u2_l))
              lat2_w = delta_target_w + (delta_step2_w - delta_target_w) * s2_u
              x2 = max(552.0, min(1368.0, _road_center_x(y2) + lat2_w * p2))
              hw2 = max(8.5, (30.0 * (1.0 - 0.28 * u2)) * p2)
              s2_pts.append((x2, y2, hw2))
            _draw_luxury_3d_ribbon(
              s2_pts, ("atc_step2_preview", theme),
              (56, 189, 248), (14, 165, 233), (99, 102, 241),
              (186, 230, 253) if theme == "dark" else (3, 105, 161),
              alpha=152 if theme == "dark" else 140,
              chev_stride=7, y_normal_scale=0.40, end_arrow=True, flow_speed=0.46,
            )

            # 3) Clean Step-1 ("1단계 N차로") & Step-2 ("최종 M차로 ↗") Floating Callout Pills with Aligned Leader Ticks!
            x_s1_tip, y_s1_tip = arc_pts[-1][0], arc_pts[-1][1]
            s1_txt = f"1단계 {step1_lane_num}차로"
            fo_s1, _ = self._smart_font(s1_txt, 15, bold=True)
            w_s1 = d.textbbox((0, 0), s1_txt, font=fo_s1)[2] + 18
            y_p1 = int(round(max(horizon_y + 100.0, min(312.0, y_s1_tip - 2.0))))
            if eff_sw_dir > 0:
              x_p1 = int(round(min(1358.0 - w_s1, max(x_s1_tip + 38.0, _lane_x(eff_sw_dir * (ego_lane_hw + adj_w), y_p1 + 12.5) + 12.0))))
              da.line([(x_s1_tip + 22.0, y_p1 + 12.5), (float(x_p1), y_p1 + 12.5)], fill=(52, 238, 178, 185), width=2)
            else:
              x_p1 = int(round(max(562.0, min(x_s1_tip - 38.0 - w_s1, _lane_x(eff_sw_dir * (ego_lane_hw + adj_w), y_p1 + 12.5) - 12.0 - w_s1))))
              da.line([(float(x_p1 + w_s1), y_p1 + 12.5), (x_s1_tip - 22.0, y_p1 + 12.5)], fill=(52, 238, 178, 185), width=2)
            stage_post_ui.append(lambda _x=x_p1, _y=y_p1, _t=s1_txt: self._pill(d, _x, _y, _t, "#064E3B" if theme == "dark" else "#DCFCE7", "#6EE7B7" if theme == "dark" else "#047857", "#10B981", size=15, pad_x=9, pad_y=2, radius=8, min_h=25))

            x_s2_tip, y_s2_tip = s2_pts[-1][0], s2_pts[-1][1]
            arr_s2 = " ↗" if eff_sw_dir > 0 else " ↖"
            s2_txt = f"최종 {multi_step2_lane}차로{arr_s2}"
            fo_s2, _ = self._smart_font(s2_txt, 15, bold=True)
            w_s2 = d.textbbox((0, 0), s2_txt, font=fo_s2)[2] + 18
            y_p2 = int(round(max(horizon_y + 30.0, min(y_p1 - 36.0, y_s2_tip - 10.0))))
            if eff_sw_dir > 0:
              x_p2 = int(round(min(1358.0 - w_s2, x_s2_tip + 30.0)))
              da.line([(x_s2_tip + 14.0, y_p2 + 12.5), (float(x_p2), y_p2 + 12.5)], fill=(125, 211, 252, 200), width=2)
            else:
              x_p2 = int(round(max(562.0, x_s2_tip - 30.0 - w_s2)))
              da.line([(float(x_p2 + w_s2), y_p2 + 12.5), (x_s2_tip - 14.0, y_p2 + 12.5)], fill=(125, 211, 252, 200), width=2)
            stage_post_ui.append(lambda _x=x_p2, _y=y_p2, _t=s2_txt: self._pill(d, _x, _y, _t, "#0C4A6E" if theme == "dark" else "#E0F2FE", "#BAE6FD" if theme == "dark" else "#0369A1", "#38BDF8", size=15, pad_x=9, pad_y=2, radius=8, min_h=25))

        if lc_sweep_hero and len(arc_pts) >= 5:
          # Binomial 2-pass micro-smoothing for glass-smooth curvature across perspective!
          for _ in range(2):
            sm_a = [arc_pts[0]]
            for si_a in range(1, len(arc_pts) - 1):
              sm_a.append((
                0.25 * arc_pts[si_a - 1][0] + 0.50 * arc_pts[si_a][0] + 0.25 * arc_pts[si_a + 1][0],
                0.25 * arc_pts[si_a - 1][1] + 0.50 * arc_pts[si_a][1] + 0.25 * arc_pts[si_a + 1][1],
                0.25 * arc_pts[si_a - 1][2] + 0.50 * arc_pts[si_a][2] + 0.25 * arc_pts[si_a + 1][2],
              ))
            sm_a.append(arc_pts[-1])
            arc_pts = sm_a
          is_pt_launch = bool(st.atc_pass_through_active and not atc_is_turn)
          if atc_is_turn:
            c_near_s, c_mid_s, c_far_s = (56, 232, 255), (14, 198, 226), (16, 185, 129)
            rail_s = (125, 248, 255) if theme == "dark" else (2, 132, 199)
            sw_alpha = 205 if theme == "dark" else 192
          elif is_pt_launch:
            c_near_s, c_mid_s, c_far_s = (52, 248, 184), (34, 218, 248), (56, 189, 248)
            rail_s = (165, 255, 232) if theme == "dark" else (2, 132, 199)
            sw_alpha = 216 if theme == "dark" else 200
          elif atc_is_pre:
            c_near_s, c_mid_s, c_far_s = (56, 212, 248), (14, 192, 232), (16, 185, 148)
            rail_s = (142, 245, 255) if theme == "dark" else (2, 132, 199)
            sw_alpha = 165 if theme == "dark" else 156
          else:
            c_near_s, c_mid_s, c_far_s = (52, 238, 178), (16, 214, 154), (14, 175, 238)
            rail_s = (128, 255, 214) if theme == "dark" else (5, 150, 105)
            sw_alpha = 208 if theme == "dark" else 194
          _draw_luxury_3d_ribbon(
            arc_pts, ("atc_sweep_v2", atc_is_turn, is_pt_launch, atc_is_pre, theme),
            c_near_s, c_mid_s, c_far_s, rail_s,
            alpha=sw_alpha,
            chev_stride=7 if is_pt_launch else 8,
            y_normal_scale=0.42,
            end_arrow=True,
            flow_speed=0.78 if is_pt_launch else 0.52,
          )

      # 3D Roundabout (회전교차로) — True 12-Clock Dynamic Exit Trajectories (1시~12시, 4지·5지·6지·회차!) + Sleek Center Island
      if roundabout_3d_active:
        xc_rb, yc_rb, sc_rb = rb_g["xc"], rb_g["yc"], rb_g["sc"]
        rx_mid, ry_mid = rb_g["rx_mid"], rb_g["ry_mid"]
        rx_in, ry_in = rb_g["rx_in"], rb_g["ry_in"]
        arm_top, arm_bot = rb_g["arm_top"], rb_g["arm_bot"]
        is_rb_exit = (st.atc_blinker_req == "right")
        rb_rib: list[tuple[float, float, float]] = []
        # Leg 1: C1 tangent-matched entry curve from EV4 front gliding seamlessly into the 5:30 roundabout ring!
        y_ent0 = ego_tire_y - 36.0
        x_ent0 = _road_center_x(y_ent0)
        th_ent = math.radians(76.0)
        x_ent1 = xc_rb + rx_mid * math.cos(th_ent)
        y_ent1 = yc_rb + ry_mid * math.sin(th_ent)
        cx_ent = x_ent0 + (x_ent1 - x_ent0) * 0.28
        cy_ent = y_ent1 + 10.0 * sc_rb
        for ei in range(11):
          eu = ei / 11.0
          omu = 1.0 - eu
          xr = omu * omu * x_ent0 + 2.0 * omu * eu * cx_ent + eu * eu * x_ent1
          yr = omu * omu * y_ent0 + 2.0 * omu * eu * cy_ent + eu * eu * y_ent1
          pr = _road_persp(yr)
          rb_rib.append((xr, yr, max(14.0, 38.0 * pr * (1.0 - 0.18 * eu))))

        # Leg 2: Silky counter-clockwise circular sweep along the real circular ring to the EXACT exit clock (1시~12시)!
        if 1 <= rb_clock <= 12:
          exit_deg = _clock_to_ccw_angle_deg(rb_clock)
          # Peel off the circulating ring smoothly before the exit mouth (for 6시 회차, peel at -208° SW shoulder so tangent glides down-left!)
          peel_lead = 62.0 if rb_clock == 6 else (22.0 if rb_clock in (1, 2, 10, 11) else 20.0)
          arc_end_deg = min(62.0, exit_deg + peel_lead)
          span_deg = max(16.0, 76.0 - arc_end_deg)
          n_arc_rb = max(10, min(36, int(round(span_deg / 8.5))))
        else:
          exit_deg = -90.0
          arc_end_deg = -90.0
          n_arc_rb = 22
        for ai in range(n_arc_rb + 1):
          au = ai / n_arc_rb
          ang_deg = 76.0 + (arc_end_deg - 76.0) * au
          ang = math.radians(ang_deg)
          xr = xc_rb + rx_mid * math.cos(ang)
          yr = yc_rb + ry_mid * math.sin(ang)
          pr = _road_persp(yr)
          rb_rib.append((xr, yr, max(12.0, min(25.0 * sc_rb, 32.0 * pr * (1.0 - 0.12 * au)))))

        # Leg 3: Smooth C2 exit peel-out down the EXACT target exit arm (3시 / 12시 / 9시 / 6시 회차 / 5지·6지 대각!)
        if 1 <= rb_clock <= 12:
          lx_e, ly_e, lhw_e = rb_rib[-1]
          y_arm_mid_rb = 0.5 * (arm_top + arm_bot)
          if rb_clock == 3:
            # 3시 (East right exit): peel into East lower (right-hand) lane
            y_tgt = 0.5 * (y_arm_mid_rb + arm_bot) + 2.0
            x_tgt = min(1338.0, xc_rb + rb_g["rx_out"] * 1.65)
            p1x, p1y = lx_e + (x_tgt - lx_e) * 0.32, y_tgt
          elif rb_clock == 9:
            # 9시 (West left exit): peel into West upper (right-hand westbound) lane
            y_tgt = 0.5 * (arm_top + y_arm_mid_rb) - 1.0
            x_tgt = max(582.0, xc_rb - rb_g["rx_out"] * 1.65)
            p1x, p1y = lx_e + (x_tgt - lx_e) * 0.32, y_tgt
          elif rb_clock == 12:
            # 12시 (North straight exit): peel cleanly up North right lane toward horizon
            y_tgt = max(horizon_y + 26.0, yc_rb - rb_g["ry_out"] * 1.90)
            x_tgt = _lane_x(0.5 * (road_l_off + road_r_off) + 0.18 * (road_r_off - road_l_off), y_tgt)
            p1x, p1y = x_tgt + 4.0 * sc_rb, ly_e + (y_tgt - ly_e) * 0.45
          elif rb_clock == 6:
            # 6시 (Full 360° 회차): smooth C2 sweep from SW ring (-208°) straight down the South opposing return lane!
            y_tgt = min(ego_tire_y - 36.0, yc_rb + rb_g["ry_out"] * 2.05)
            x_tgt = max(576.0, _lane_x(road_l_off - 0.50 * adj_w, y_tgt))
            x_mid_ret = max(576.0, _lane_x(road_l_off - 0.50 * adj_w, yc_rb + rb_g["ry_out"] * 1.05))
            p1x, p1y = x_mid_ret, yc_rb + rb_g["ry_out"] * 0.92
          else:
            # 1시, 2시, 4시, 5시, 7시, 8시, 10시, 11시 (5지·6지 대각 회전교차로 출구!)
            diag_arm_r: Any = rb_g.get("diag_arm")
            if isinstance(diag_arm_r, dict):
              x_d0, y_d0 = diag_arm_r["p0"]
              x_d1, y_d1 = diag_arm_r["p1"]
              x_tgt = x_d0 + (x_d1 - x_d0) * 0.72
              y_tgt = y_d0 + (y_d1 - y_d0) * 0.72
              p1x = 0.45 * lx_e + 0.55 * x_d0
              p1y = 0.45 * ly_e + 0.55 * y_d0
            else:
              ea_r = math.radians(exit_deg)
              x_tgt = max(576.0, min(1344.0, xc_rb + rb_g["rx_out"] * 1.55 * math.cos(ea_r)))
              y_tgt = max(horizon_y + 24.0, min(ego_tire_y - 42.0, yc_rb + rb_g["ry_out"] * 1.55 * math.sin(ea_r)))
              p1x, p1y = 0.5 * (lx_e + x_tgt), 0.5 * (ly_e + y_tgt)
          for xi in range(1, 13):
            xu = xi / 12.0
            inv_x = 1.0 - xu
            xr = max(558.0, min(1362.0, inv_x * inv_x * lx_e + 2.0 * inv_x * xu * p1x + xu * xu * x_tgt))
            yr = max(horizon_y + 18.0, min(ego_tire_y - 36.0, inv_x * inv_x * ly_e + 2.0 * inv_x * xu * p1y + xu * xu * y_tgt))
            rb_rib.append((xr, yr, max(10.5, lhw_e * (1.0 - 0.16 * xu))))

        # 3-pass binomial C2 smoothing so entry -> ring -> exit arm has ZERO elbow kinks!
        for _ in range(3):
          sm_rb = [rb_rib[0]]
          for ri_s in range(1, len(rb_rib) - 1):
            sm_rb.append((
              0.25 * rb_rib[ri_s - 1][0] + 0.50 * rb_rib[ri_s][0] + 0.25 * rb_rib[ri_s + 1][0],
              0.25 * rb_rib[ri_s - 1][1] + 0.50 * rb_rib[ri_s][1] + 0.25 * rb_rib[ri_s + 1][1],
              0.25 * rb_rib[ri_s - 1][2] + 0.50 * rb_rib[ri_s][2] + 0.25 * rb_rib[ri_s + 1][2],
            ))
          sm_rb.append(rb_rib[-1])
          rb_rib = sm_rb
        if is_rb_exit:
          c_rb_n, c_rb_m, c_rb_f = (52, 238, 178), (16, 214, 154), (14, 175, 238)
          rail_rb = (128, 255, 214) if theme == "dark" else (5, 150, 105)
        else:
          c_rb_n, c_rb_m, c_rb_f = (56, 232, 255), (14, 204, 232), (16, 192, 142)
          rail_rb = (142, 250, 255) if theme == "dark" else (2, 132, 199)
        _draw_luxury_3d_ribbon(
          rb_rib, ("atc_rb_rib", is_rb_exit, theme),
          c_rb_n, c_rb_m, c_rb_f, rail_rb,
          chev_stride=10, y_normal_scale=0.44, end_arrow=True,
        )
        # Sleek Minimalist Architectural 3D Center Island (Truck Apron + Raised Curb + Matte Dome — ZERO cartoon sign!)
        curb_h = max(6.0, 11.0 * sc_rb)
        da.ellipse((xc_rb - rx_in * 1.12, yc_rb - ry_in * 0.92 + curb_h * 0.5, xc_rb + rx_in * 1.12, yc_rb + ry_in * 1.12 + curb_h * 1.2), fill=(6, 10, 18, 130 if theme == "dark" else 65))
        apron_c = (48, 59, 76, 246) if theme == "dark" else (148, 160, 176, 246)
        apron_rim = (128, 146, 172, 220) if theme == "dark" else (238, 244, 250, 240)
        da.ellipse((xc_rb - rx_in * 1.06, yc_rb - ry_in * 1.02 + curb_h * 0.25, xc_rb + rx_in * 1.06, yc_rb + ry_in * 1.04 + curb_h * 0.65), fill=apron_c, outline=apron_rim, width=2)
        isl_bg = (14, 58, 48, 252) if theme == "dark" else (30, 138, 96, 246)
        isl_rim = (52, 211, 153, 185) if theme == "dark" else (248, 250, 252, 235)
        da.ellipse((xc_rb - rx_in * 0.88, yc_rb - ry_in * 0.88, xc_rb + rx_in * 0.88, yc_rb + ry_in * 0.88), fill=isl_bg, outline=isl_rim, width=2)
        isl_in = (20, 82, 66, 235) if theme == "dark" else (46, 164, 114, 230)
        da.ellipse((xc_rb - rx_in * 0.54, yc_rb - ry_in * 0.54 - 1.5, xc_rb + rx_in * 0.54, yc_rb + ry_in * 0.54 - 1.5), fill=isl_in, outline=(110, 231, 183, 110) if theme == "dark" else (255, 255, 255, 165), width=1)
        # Minimalist 3D park tree canopies on central roundabout island
        for ox_t, oy_t, rr_t in ((-0.36, 0.08, 12.0), (0.34, 0.04, 11.0), (0.0, -0.22, 14.0)):
          tcx_r, tcy_r = xc_rb + rx_in * ox_t, yc_rb + ry_in * oy_t - 4.0 * sc_rb
          tr_r = max(5.0, rr_t * sc_rb)
          da.ellipse((tcx_r - tr_r, tcy_r - tr_r, tcx_r + tr_r, tcy_r + tr_r), fill=(16, 185, 129, 235) if theme == "dark" else (22, 163, 74, 240))
          da.ellipse((tcx_r - tr_r * 0.55, tcy_r - tr_r * 0.65, tcx_r + tr_r * 0.25, tcy_r + tr_r * 0.15), fill=(110, 231, 183, 165) if theme == "dark" else (74, 222, 128, 195))

      # 3D U-Turn (유턴) Luxury Filled-Polygon 180-Degree Ribbon with Sculpted 3D Pointed Arrowhead Tip!
      if uturn_3d_active:
        sc_ut = ut_g["sc"]
        yo_top, yo_bot = ut_g["y_open_top"], ut_g["y_open_bot"]
        yc_u = 0.5 * (yo_top + yo_bot)
        x_start = _road_center_x(ego_tire_y - 36.0)
        x_turn_r = _lane_x(0.0, yc_u)
        x_turn_l = max(562.0, _lane_x(road_l_off - 0.5 * adj_w, yc_u))
        xc_u = 0.5 * (x_turn_r + x_turn_l)
        rx_u = max(44.0, 0.5 * (x_turn_r - x_turn_l))
        ry_u = max(24.0, 0.5 * (yo_bot - yo_top) * 0.94)
        max_arc_hw = min(24.0, rx_u * 0.42)
        ut_rib: list[tuple[float, float, float]] = []
        # Leg 1: Straight full-width ribbon up Lane 1 to the open white-dashed median break
        y0_u = ego_tire_y - 36.0
        for li in range(10):
          lu = li / 10.0
          xr = x_start + (x_turn_r - x_start) * lu
          yr = y0_u + (yc_u - y0_u) * lu
          pr = _road_persp(yr)
          hw_l = max(14.0, min(38.0 * pr * (1.0 - 0.25 * lu), max_arc_hw + (38.0 * pr - max_arc_hw) * (1.0 - lu)))
          ut_rib.append((xr, yr, hw_l))
        # Leg 2: Silky 22-point 180-degree hairpin curve cleanly through the open median gap
        for ai in range(23):
          au = ai / 22.0
          ang = math.radians(-180.0 * au)
          xr = xc_u + rx_u * math.cos(ang)
          yr = yc_u + ry_u * math.sin(ang)
          pr = _road_persp(yr)
          ut_rib.append((xr, yr, max(12.0, min(max_arc_hw, 26.0 * pr))))
        # Leg 3: Clean elongated return leg down opposing Lane 1 terminating in a sleek sculpted 3D arrowhead!
        y_ret_end = min(ego_tire_y - 26.0, yc_u + 104.0 * sc_ut)
        for ri in range(1, 13):
          ru = ri / 12.0
          yr_i = yc_u + (y_ret_end - yc_u) * ru
          xr_i = max(558.0, _lane_x(road_l_off - 0.5 * adj_w, yr_i))
          pr = _road_persp(yr_i)
          ut_rib.append((xr_i, yr_i, max(11.5, min(max_arc_hw, 28.0 * pr) * (1.0 - 0.14 * ru))))
        # 3-pass binomial smoothing so straight -> 180-deg hairpin -> opposing lane is glass-smooth!
        for _ in range(3):
          sm_ut = [ut_rib[0]]
          for ui_s in range(1, len(ut_rib) - 1):
            sm_ut.append((
              0.25 * ut_rib[ui_s - 1][0] + 0.50 * ut_rib[ui_s][0] + 0.25 * ut_rib[ui_s + 1][0],
              0.25 * ut_rib[ui_s - 1][1] + 0.50 * ut_rib[ui_s][1] + 0.25 * ut_rib[ui_s + 1][1],
              0.25 * ut_rib[ui_s - 1][2] + 0.50 * ut_rib[ui_s][2] + 0.25 * ut_rib[ui_s + 1][2],
            ))
          sm_ut.append(ut_rib[-1])
          ut_rib = sm_ut
        _draw_luxury_3d_ribbon(
          ut_rib, ("atc_uturn_rib", theme),
          (56, 232, 255), (14, 204, 232), (16, 192, 142),
          (142, 250, 255) if theme == "dark" else (2, 132, 199),
          chev_stride=11, y_normal_scale=0.46, end_arrow=True,
        )

      # 3D approaching speed bump bar on road surface (drawn over path ribbon, under vehicles)
      _draw_road_speed_bump()

      # 3D C-ITS Overhead Traffic Light Mast + Ground Stop Line & Zebra Crosswalk (drawn under vehicles)
      _draw_road_3d_cits_signal()

      # 3D Korean Expressway Hi-Pass Tollgate Gantry Arch, Cantilevered Exit Sign & Section Speed Camera Gate
      _draw_road_tollgate_arch()
      _draw_road_3d_overhead_sign()
      _draw_road_3d_section_gate()

      # Perspective GAP 1~4 Step Bars strictly between EV4 hood and Lead Car (real CRUISE_GAP physics!)
      if st.v_kph >= 10.0 and not is_urban_special and not is_school_zone_3d and 1 <= st.gap_bars <= 4:
        _gap_t = (0.0, 1.0, 1.2, 1.5, 1.8)
        _lead_d_lim = (float(st.lead_d_rel) - 4.0) if st.lead_present else 82.0
        _lead_y_lim = (270.0 - (270.0 - (horizon_y + 44.0)) * min(1.0, max(0.0, (st.lead_d_rel / 95.0) ** 0.65))) if st.lead_present else (horizon_y + 44.0)
        for g_step in range(1, 5):
          d_step = (st.v_kph / 3.6) * _gap_t[g_step] + 6.0
          if d_step > _lead_d_lim:
            continue
          gy_g = 270.0 - (270.0 - (horizon_y + 44.0)) * min(1.0, max(0.0, (d_step / 95.0) ** 0.65))
          if gy_g > ego_tire_y - 54.0 or gy_g < max(horizon_y + 46.0, _lead_y_lim + 16.0):
            continue
          pg_g = _road_persp(gy_g)
          cx_g = _road_center_x(gy_g)
          is_tgt_g = (g_step == st.gap_bars)
          hw_g = (112.0 if is_tgt_g else 86.0) * pg_g
          if is_tgt_g:
            ratio_g = (float(st.lead_d_rel) / max(8.0, d_step)) if st.lead_present else 1.5
            gc = (244, 63, 94, 240) if ratio_g < 0.68 else ((245, 158, 11, 240) if ratio_g < 0.90 else ((52, 211, 153, 240) if ratio_g <= 1.15 else ((103, 232, 249, 235) if theme == "dark" else (2, 132, 199, 230))))
            da.line((cx_g - hw_g, gy_g, cx_g + hw_g, gy_g), fill=gc, width=max(2, int(4.5 * pg_g)))
            if (gy_g - _lead_y_lim) > 28.0 and gy_g < ego_tire_y - 68.0:
              g_txt = f"GAP{st.gap_bars} · {int(round(d_step))}m"
              g_fg = "#FDA4AF" if ratio_g < 0.68 else ("#FCD34D" if ratio_g < 0.90 else ("#A5F3FC" if theme == "dark" else "#0369A1"))
              stage_post_ui.append(lambda _x=int(cx_g - 34), _y=int(gy_g + 4), _t=g_txt, _fg=g_fg: self._pill(d, _x, _y, _t, "#070E1A" if theme == "dark" else "#FFFFFF", _fg, _fg, size=11, pad_x=6, pad_y=1, radius=8, min_h=17))
          elif g_step < st.gap_bars:
            da.line((cx_g - hw_g, gy_g, cx_g + hw_g, gy_g), fill=(165, 243, 252, 128) if theme == "dark" else (14, 165, 233, 128), width=max(2, int(2.8 * pg_g)))
          else:
            for s_x in (-0.82, -0.35, 0.12, 0.59):
              da.line((cx_g + s_x * hw_g, gy_g, cx_g + (s_x + 0.24) * hw_g, gy_g), fill=(148, 163, 184, 92), width=max(1, int(2.0 * pg_g)))

      # Adjacent-lane multi-radar vehicles + BSD blindspot waves & cars
      _draw_side_vehicles_and_bsd()

      # Secondary Lead Vehicle (leadTwo): subtle translucent far-ahead silhouette when present
      if st.lead_two_present and st.lead_two_d_rel > (st.lead_d_rel + 4.0 if st.lead_present else 6.0):
        d2 = max(6.0, min(125.0, float(st.lead_two_d_rel)))
        t_d2 = min(1.0, max(0.0, (d2 / 105.0) ** 0.65))
        y2_tire = 270.0 - (270.0 - (horizon_y + 32.0)) * t_d2
        lw2 = max(32, min(70, int(round((2.0 * ego_lane_hw * _road_persp(y2_tire) * 0.50) / 2.0) * 2)))
        lh2 = max(22, int(round(lw2 * 0.66)))
        x2_c = _lane_x(0.0, y2_tire - lh2 * 0.25)
        y2_top = y2_tire - lh2 * 0.88
        da.rounded_rectangle(
          (x2_c - lw2 * 0.5, y2_top, x2_c + lw2 * 0.5, y2_tire),
          radius=max(4, int(lw2 * 0.14)),
          fill=(110, 128, 152, 54) if theme == "dark" else (100, 112, 128, 48),
          outline=(176, 192, 212, 138) if theme == "dark" else (71, 85, 105, 128),
          width=1,
        )

      # Lead Vehicle Sprite + 3D Radar/Vision Ground Lock Ring + Floating Callout Bubble
      if st.lead_present:
        dist = max(2.0, min(110.0, st.lead_d_rel))
        disp_lead_d = self._hold_lead_dist(dist)
        t_dist = min(1.0, max(0.0, (dist / 95.0) ** 0.65))
        # Ground-contact Y of lead car's rear tires (cleanly above foreground Ego EV4)
        lead_tire_y = 270.0 - (270.0 - (horizon_y + 44.0)) * t_dist
        lane_w_lead = 2.0 * ego_lane_hw * _road_persp(lead_tire_y)
        braking = (st.a_target < -1.1) or (st.lead_v_kph < 8.0)
        lead_base = self._sprite(
          ("lead_car", theme, braking, False),
          lambda: self._make_rear_car_sprite(theme, braking=braking, is_ego=False),
        )
        # Scale proportionally to actual lane width at lead_tire_y (80% athletic studio proportion!)
        scale_w = int(round((lane_w_lead * 0.58) / 4.0) * 4)
        scale_w = max(50, min(106, scale_w))
        scale_h = max(36, int(lead_base.height * scale_w / lead_base.width))
        lead_spr2 = self._sprite(
          ("lead_scaled1x", theme, braking, scale_w),
          lambda: lead_base.resize((scale_w, scale_h), Image.Resampling.LANCZOS),
        )
        # Anchor horizontal center to the lane centerline (tracks smooth road slide so lead car never straddles a lane line!)
        lx = _lane_x(0.0, lead_tire_y - scale_h * 0.28)
        car_top = int(round(lead_tire_y - scale_h * 0.91 + lead_heave_px))
        car_boxes.append((lx - scale_w * 0.5, float(car_top), float(scale_w), float(scale_h)))
        # Tesla-Style 3D Ground Sensor Lock Ring + Corner Target Brackets beneath Lead Car (Cyan = RADAR, Violet = VISION!)
        ring_rx = scale_w * 0.56
        ring_ry = max(6.5, scale_h * 0.145)
        ring_rgb = (56, 232, 255) if st.lead_radar else (192, 132, 252)
        # Subtle animated radar scan pulse arc traveling from EV4 toward locked RADAR lead car!
        if st.lead_radar and not is_stop_hold and lead_tire_y < ego_tire_y - 68.0:
          pulse_u = (phase_m * 0.085) % 1.0
          py_scan = (ego_tire_y - 62.0) - ((ego_tire_y - 62.0) - (lead_tire_y + 8.0)) * pulse_u
          ps_sc = _road_persp(py_scan)
          px_sc = _road_center_x(py_scan)
          pw_sc = max(24.0, 74.0 * ps_sc)
          ph_sc = max(5.0, 14.0 * ps_sc)
          al_sc = int(round(125 * math.sin(pulse_u * math.pi)))
          if al_sc > 14:
            da.arc((px_sc - pw_sc, py_scan - ph_sc, px_sc + pw_sc, py_scan + ph_sc), start=200, end=340, fill=(56, 232, 255, al_sc), width=max(2, int(3.0 * ps_sc)))
        da.ellipse(
          (lx - ring_rx, lead_tire_y - ring_ry * 0.9, lx + ring_rx, lead_tire_y + ring_ry * 1.1),
          fill=(*ring_rgb, 36 if theme == "dark" else 28),
          outline=(*ring_rgb, 210 if theme == "dark" else 180),
          width=max(2, int(scale_w * 0.025)),
        )
        # Crisp 3D corner target-lock brackets flanking the lead car ground ring
        bk_w = max(5.0, scale_w * 0.10)
        for bk_s in (-1, 1):
          bx_o = lx + bk_s * (ring_rx + 5.0)
          da.line([(bx_o - bk_s * bk_w, lead_tire_y - ring_ry * 0.85), (bx_o, lead_tire_y - ring_ry * 0.35), (bx_o, lead_tire_y + ring_ry * 0.65), (bx_o - bk_s * bk_w, lead_tire_y + ring_ry * 1.05)], fill=(*ring_rgb, 225), width=2)
        if braking and theme == "dark":
          da.ellipse(
            (lx - scale_w * 0.38, lead_tire_y - 3, lx + scale_w * 0.38, lead_tire_y + max(9, scale_h * 0.20)),
            fill=(244, 63, 94, 58),
          )
        # Soft ambient-occlusion ground contact shadow directly under Lead Vehicle tires!
        lsh_w2, lsh_h2 = max(16, int(round(scale_w * 1.075))), max(11, int(round(scale_h * 0.21)))
        lead_sh2 = self._sprite(("car_sh1x", lsh_w2, lsh_h2, theme), lambda w=lsh_w2, h=lsh_h2: self._make_car_shadow_2x(w, h, theme))
        da.paste_rgba_2x(lead_sh2, lx - lsh_w2 * 0.5, lead_tire_y - lsh_h2 * 0.56)
        da.paste_rgba_2x(lead_spr2, lx - scale_w / 2.0, car_top)

        # Luxury Smoked-Glass Floating Callout Pill above Lead Vehicle (2x SSAA Genesis / Tesla Highland finish!)
        _has_stacked_top = bool(
          (ts_visible and (st.cutin_active or st.cits_stop_active))
          or st.alert_size >= 2 or st.fcw or st.steer_fault
        )
        min_by = 144 if (st.alert_size >= 3 or st.fcw or st.steer_fault) else (
          132 if toll_arch_active else (
            124 if (_has_stacked_top or (tbt_show and st.atc_hud_badge)) else (88 if (ts_visible or tbt_show) else 24)
          )
        )
        if st.standstill:
          b_txt = f"정차  {disp_lead_d:.1f}m"
          b_bg = "#0C211C" if theme == "dark" else "#FFFFFF"
          b_bd = pal["green"]
          b_fg = pal["green_bright"] if theme == "dark" else pal["green"]
          fo_b, _ = self._smart_font(b_txt, 24, bold=True)
          bw = (d.textbbox((0, 0), b_txt, font=fo_b)[2]) + 36
          bx = int(max(570, min(1350 - bw, lx - bw // 2)))
          by_box = max(min_by, car_top - 52)
          da._touch_y(by_box - 4.0, by_box + 54.0)
          px_tip = int(max(bx + 18, min(bx + bw - 18, lx)))
          da.rounded_rectangle((bx, by_box, bx + bw, by_box + 44), radius=15, fill=b_bg, outline=b_bd, width=2)
          da.polygon([(px_tip - 7, by_box + 43), (px_tip + 7, by_box + 43), (px_tip, by_box + 51)], fill=b_bd)
          stage_post_ui.append(lambda _x=bx + bw // 2, _y=by_box + 22, _t=b_txt, _c=b_fg: self._text(d, (_x, _y), _t, fill=_c, size=24, bold=True, anchor="mm"))
        else:
          b_txt = f"{disp_lead_d:.0f}m · {st.lead_v_kph:.0f}"
          is_close_warn = dist < 10.0 and st.v_kph > 25.0
          if is_close_warn:
            b_bg = "#2B1B08" if theme == "dark" else "#FFFBEB"
            b_bd = pal["amber"]
            b_fg = "#FDE68A" if theme == "dark" else "#92400E"
          elif theme == "dark":
            b_bg = "#0B111E"
            b_bd = "#38D9F5" if st.lead_radar else "#A855F7"
            b_fg = "#F8FAFC"
          else:
            b_bg = "#FFFFFF"
            b_bd = "#0EA5E9" if st.lead_radar else "#7C3AED"
            b_fg = "#0F172A"
          fo_b, _ = self._smart_font(b_txt, 24, bold=True)
          tw_main = d.textbbox((0, 0), b_txt, font=fo_b)[2]
          tag_w = 30
          bw = 10 + tag_w + 10 + tw_main + 18
          bx = int(max(570, min(1350 - bw, lx - bw // 2)))
          by_box = max(min_by, car_top - 52)
          da._touch_y(by_box - 4.0, by_box + 54.0)
          lead_pill_rect = (float(bx), float(by_box), float(bw), 52.0)
          px_tip = int(max(bx + 18, min(bx + bw - 18, lx)))
          rv_ch = "R" if st.lead_radar else "V"
          rv_bg = ("#0B3042" if theme == "dark" else "#E0F2FE") if st.lead_radar else ("#2E184A" if theme == "dark" else "#F3E8FF")
          rv_fg = ("#38E8FF" if theme == "dark" else "#0284C7") if st.lead_radar else ("#D8B4FE" if theme == "dark" else "#7C3AED")
          da.rounded_rectangle((bx, by_box, bx + bw, by_box + 44), radius=14, fill=b_bg, outline=b_bd, width=2)
          if theme == "dark":
            da.line((bx + 12, by_box + 1, bx + bw - 12, by_box + 1), fill="#334966", width=1)
          da.rounded_rectangle((bx + 8, by_box + 7, bx + 8 + tag_w, by_box + 37), radius=8, fill=rv_bg)
          da.polygon([(px_tip - 7, by_box + 43), (px_tip + 7, by_box + 43), (px_tip, by_box + 51)], fill=b_bd)
          stage_post_ui.append(lambda _bx=bx, _by=by_box, _tw=tag_w, _rc=rv_ch, _rfg=rv_fg, _bt=b_txt, _bfg=b_fg: (
            self._text(d, (_bx + 8 + _tw // 2, _by + 22), _rc, fill=_rfg, size=18, bold=True, anchor="mm"),
            self._text(d, (_bx + 8 + _tw + 10, _by + 22), _bt, fill=_bfg, size=24, bold=True, anchor="lm"),
          ))

      # Foreground Ego Vehicle: My Kia EV4 Fastback (80% studio scale + 2-axle bump heave + blinkers!)
      ego_braking = bool(st.chassis_brake_light) if st.chassis_tcs_available else bool(st.brake_pressed or st.standstill or st.a_ego < -0.55)
      ego_base = self._sprite(("ev4_rear", theme, ego_braking), lambda: self._make_ev4_rear_sprite(theme, braking=ego_braking))
      ew = 108
      eh = int(ego_base.height * ew / ego_base.width)
      # Subtle dynamic steering lateral micro-shift, FSD v3 Adjacent Vehicle Shyness & body yaw tilt (quantized to 0.5 deg -> cached 0ms!)
      steer_shift = max(-9.0, min(9.0, -_finite(st.act_angle_deg, 0.0) * 0.18))
      if st.left_blinker and not st.right_blinker:
        steer_shift -= 4.0
      elif st.right_blinker and not st.left_blinker:
        steer_shift += 4.0
      shy_m = _finite(st.atc_shyness_offset_m, 0.0)
      shy_shift_px = max(-22.0, min(22.0, shy_m * 110.0)) if abs(shy_m) >= 0.04 else 0.0
      tilt_deg = round(max(-3.5, min(3.5, -_finite(st.act_angle_deg, 0.0) * 0.065)) * 2.0) / 2.0
      if abs(tilt_deg) >= 0.5:
        ego_spr2 = self._sprite(
          ("ev4_rear_rot1x", theme, ego_braking, ew, tilt_deg),
          lambda: ego_base.resize((ew, eh), Image.Resampling.LANCZOS).rotate(-tilt_deg, resample=Image.Resampling.BICUBIC, expand=True),
        )
      else:
        ego_spr2 = self._sprite(("ev4_rear_sc1x", theme, ego_braking, ew), lambda: ego_base.resize((ew, eh), Image.Resampling.LANCZOS))
      ex = _road_center_x(ego_tire_y) + steer_shift + shy_shift_px
      if abs(shy_m) >= 0.05:
        shy_cm = int(round(abs(shy_m) * 100.0))
        shy_txt = f"◀ 회피 {shy_cm}cm" if shy_m < 0.0 else f"회피 {shy_cm}cm ▶"
        fo_sh, _ = self._smart_font(shy_txt, 16, bold=True)
        w_sh = d.textbbox((0, 0), shy_txt, font=fo_sh)[2] + 20
        sx_sh = int(round(ex - 84 - w_sh)) if shy_m < 0.0 else int(round(ex + 84))
        sx_sh = max(556, min(1364 - w_sh, sx_sh))
        stage_post_ui.append(lambda _x=sx_sh, _t=shy_txt: self._pill(d, _x, 336, _t, pal["accent_soft"], pal["accent"], pal["accent"], size=16, pad_x=10, pad_y=3, radius=9, min_h=28))

      # 1) Volumetric Soft Gaussian-Feathered EV4 LED Headlight Projector Beams (cached 0.4ms — ZERO sharp flat triangles!)
      if theme == "dark":
        hl_y0 = ego_tire_y - eh * 0.36
        beam_base2 = self._sprite(("hl_beam_1x", bool(st.adasis_tunnel_active)), lambda: self._make_headlight_beam_2x(bool(st.adasis_tunnel_active)).resize((320, 160), Image.Resampling.LANCZOS))
        # Subtle AFLS adaptive corner-bending swivel along road curve (quantized to 3 deg -> cached 0.00ms!)
        swivel_deg = int(round(max(-12.0, min(12.0, mid_shift * 0.08)) / 3.0) * 3)
        if swivel_deg != 0:
          beam_spr2 = self._sprite(
            ("hl_beam_1x_rot", bool(st.adasis_tunnel_active), swivel_deg),
            lambda b=beam_base2, ang=swivel_deg: b.rotate(-ang, resample=Image.Resampling.BICUBIC, expand=False),
          )
        else:
          beam_spr2 = beam_base2
        da.paste_rgba_2x(beam_spr2, ex - beam_spr2.width * 0.5, hl_y0 - beam_spr2.height + 14.0)
      # 2) Tesla-Style EV4 Ground Autopilot Halo Ring + Deep Ambient-Occlusion Contact Shadow!
      if ego_braking:
        ego_ring_rgb = (244, 63, 94)
      elif st.steer_pressed:
        ego_ring_rgb = (245, 158, 11)
      elif st.lat_active:
        ego_ring_rgb = (16, 230, 168) if st.long_active else (56, 189, 248)
      else:
        ego_ring_rgb = (100, 116, 139)
      da.ellipse(
        (ex - 78, ego_tire_y - 17, ex + 78, ego_tire_y + 13),
        fill=(*ego_ring_rgb, 34 if theme == "dark" else 22),
        outline=(*ego_ring_rgb, 165 if theme == "dark" else 135),
        width=2,
      )
      if ego_braking and theme == "dark":
        da.ellipse((ex - 56, ego_tire_y - 9, ex + 56, ego_tire_y + 13), fill=(244, 63, 94, 58))
      ego_sh2 = self._sprite(("car_sh1x_ego", theme), lambda: self._make_car_shadow_2x(158, 24, theme))
      da.paste_rgba_2x(ego_sh2, ex - ego_sh2.width * 0.5, ego_tire_y - 13.0)

      ey0 = ego_tire_y - ego_spr2.height * 0.91 + ego_heave_px
      da.paste_rgba_2x(ego_spr2, ex - ego_spr2.width * 0.5, ey0)
      car_boxes.append((ex - ew * 0.5, float(ey0), float(ew), float(eh)))

      # 3) Active Amber LED Rear Turn Signal Blinkers on EV4 tail corners (manual OR ATC auto-blinker)!
      if eff_left_blinker or eff_right_blinker:
        blink_on = (int(time.monotonic() * 2.6) % 2 == 0) or (phase_m < 0.01)
        if blink_on:
          by_tail = ego_tire_y + ego_heave_px - eh * 0.35
          for blk_side, blk_active in ((-1, eff_left_blinker), (1, eff_right_blinker)):
            if not blk_active:
              continue
            bx_tail = ex + blk_side * (ew * 0.36)
            da.ellipse((bx_tail - 20, by_tail - 13, bx_tail + 20, by_tail + 13), fill=(245, 158, 11, 108))
            da.rounded_rectangle((bx_tail - 10, by_tail - 3.5, bx_tail + 10, by_tail + 3.5), radius=2, fill=(254, 240, 138, 255))

    # --- SINGLE FAST 3-CHANNEL RGB 2x SSAA COMMIT + WING FEATHER + CRISP 1x VECTOR TEXT OVERLAYS ---
    # Clear upper sky strip (0..124px) before commit so prior-frame TBT/tunnel banners never ghost in reused frame buffer!
    sky_top_1x = self._sprite(("stage_sky_top_1x", theme), lambda: base_ro.crop((stage_x0, 0, stage_x0 + stage_w, 124)))
    im.paste(sky_top_1x, (stage_x0, 0))
    da.commit(im)
    wing_l, wing_r = self._get_stage_wing_feathers(theme, base_ro, stage_x0, stage_w, 56)
    im.paste(wing_l, (stage_x0, 0), wing_l)
    im.paste(wing_r, (stage_x0 + stage_w - 56, 0), wing_r)
    if has_point_cam or has_section_cam:
      glow = self._sprite(("top_amber_glow",), self._make_top_amber_glow)
      im.paste(glow, (0, 0), glow)
    # --- PRIORITY-SORTED ANTI-OVERLAP SMOKED-GLASS ADJACENT BADGE SOLVER ---
    if side_badge_queue:
      placed_rects: list[tuple[float, float, float, float]] = list(reserved_ui_rects)
      if lead_pill_rect is not None:
        placed_rects.append(lead_pill_rect)
      placed_rects.extend(car_boxes)
      if tbt_show:
        placed_rects.append((540.0, 12.0, 440.0, 74.0))
      _prio_map = {"cutin": 0, "red": 1, "amber": 2, "normal": 3}
      side_badge_queue.sort(key=lambda b: (_prio_map.get(str(b["alert"]), 3), float(b["d"])))
      min_by_sb = 86.0 if (in_tunnel_3d or tbt_show or ts_visible) else 28.0
      for lb in side_badge_queue:
        al = str(lb["alert"])
        txt = str(lb["text"])
        is_cut = (al == "cutin")
        sz = 14 if is_cut else 13
        fo_lb, _ = self._smart_font(txt, sz, bold=True)
        pw = float(d.textbbox((0, 0), txt, font=fo_lb)[2] + (18 if is_cut else 14))
        ph = 24.0 if is_cut else 21.0
        px = max(544.0, min(1376.0 - pw, float(lb["x"]) - pw * 0.5))
        py = max(min_by_sb, min(366.0 - ph, float(lb["y"]) - ph))
        orig_px = px
        for it in range(8):
          hit = None
          for rx, ry, rw, rh in placed_rects:
            if px < rx + rw + 5.0 and px + pw + 5.0 > rx and py < ry + rh + 4.0 and py + ph + 4.0 > ry:
              hit = (rx, ry, rw, rh)
              break
          if hit is None:
            break
          shift_out = (hit[0] - pw - 6.0) if int(lb["side"]) < 0 else (hit[0] + hit[2] + 6.0)
          if it < 2 and 542.0 <= shift_out and shift_out + pw <= 1378.0 and abs(shift_out - orig_px) <= 44.0:
            px = shift_out
          else:
            try_up = hit[1] - ph - 5.0
            py = try_up if try_up >= min_by_sb else min(366.0 - ph, hit[1] + hit[3] + 5.0)
        placed_rects.append((px, py, pw, ph))
        if is_cut:
          bg_c, fg_c, bd_c, bw_c = "#991B1B", "#FFFFFF", "#FCA5A5", 2
        elif al == "red":
          bg_c, fg_c, bd_c, bw_c = "#7F1D1D", "#FECACA", "#F87171", 1
        elif al == "amber":
          bg_c, fg_c, bd_c, bw_c = ("#451A03" if theme == "dark" else "#FEF3C7"), ("#FCD34D" if theme == "dark" else "#B45309"), "#F59E0B", 1
        else:
          bg_c, fg_c, bd_c, bw_c = ("#0B1220" if theme == "dark" else "#FFFFFF"), ("#E2E8F0" if theme == "dark" else "#0F172A"), ("#475569" if theme == "dark" else "#94A3B8"), 1
        stage_post_ui.append(lambda _x=int(round(px)), _y=int(round(py)), _t=txt, _bg=bg_c, _fg=fg_c, _bd=bd_c, _sz=sz, _bw=bw_c, _ph=int(ph): self._pill(d, _x, _y, _t, _bg, _fg, _bd, size=_sz, pad_x=7, pad_y=1, radius=7, border_w=_bw, min_h=_ph))

    for _ui_fn in stage_post_ui:
      _ui_fn()
    # Switch to lightweight RGBA SSAA overlay only for any top warning/tunnel/tollgate banners drawn after TBT/Dock
    da = _SSAA2Draw(im, self._ssaa_stage_buf, stage_x0, 0, stage_w, HUD_H)

    # Pre-evaluate safety banner & official openpilot alert priority so routine TBT yields cleanly!
    is_full_alert = bool(st.alert_size >= 3 or st.fcw or st.steer_fault)
    is_mid_alert = bool((not is_full_alert) and st.alert_size == 2 and st.alert_text1)
    is_small_alert = bool((not is_full_alert) and (not is_mid_alert) and st.alert_size == 1 and st.alert_text1)
    has_op_alert = bool(is_full_alert or is_mid_alert or is_small_alert)
    _pre_blk_fc = bool(solid_block_enabled and ((st.left_blinker and not st.right_blinker and st.front_left_blocking) or (st.right_blinker and not st.left_blinker and st.front_right_blocking)))
    _pre_blk_solid = bool(solid_block_enabled and ((st.left_blinker and not st.right_blinker and st.lane_left_solid) or (st.right_blinker and not st.left_blinker and st.lane_right_solid)))
    _pre_has_safety = bool(
      (st.cutin_active and st.cutin_dist_m > 0.0)
      or _pre_blk_fc or _pre_blk_solid
      or st.chassis_slip_active or st.tsr_icy_warn or st.tsr_overspeed_flash or st.tsr_sensor_blocked
    )

    # Overhead ccNC AR Style TBT Banner (Dirty-cached RGBA sprite — yields cleanly when safety/critical alert is active!)
    if tbt_show and not _pre_has_safety and not has_op_alert:
      dist_part = _fmt_cam_dist(int(st.tbt_dist_m)) if st.tbt_dist_m > 0 else ""
      lbl_part = (st.tbt_label or "")[:24]
      tbt_rb_clk = rb_clock if _is_roundabout_dir(st.tbt_dir) else 0
      tbt_key = (theme, ts_visible, st.tbt_dir, tbt_rb_clk, dist_part, lbl_part, tbt_branch_side)
      if self._p1_tbt_cache is not None and self._p1_tbt_cache[0] == tbt_key:
        (bx0, by0), tbt_spr = self._p1_tbt_cache[1], self._p1_tbt_cache[2]
      else:
        arr_spr = self._sprite(("tbt_arr", st.tbt_dir, tbt_rb_clk, theme, 54), lambda td=st.tbt_dir, rc=tbt_rb_clk, th=theme: self._make_tbt_arrow_sprite(td, th, 54, rb_clock=rc))
        if ts_visible:
          bx0, by0, bx1, by1 = 548, 16, 974, 80
        else:
          fo_d, _ = self._smart_font(dist_part or "600m", 32, bold=True)
          fo_l, _ = self._smart_font(lbl_part or "분기 안내", 27, bold=True)
          w_d = (d.textbbox((0, 0), dist_part, font=fo_d)[2] + 22) if dist_part else 0
          w_l = (d.textbbox((0, 0), lbl_part, font=fo_l)[2] + 18) if lbl_part else 0
          lane_w = 104 if tbt_branch_side != 0 else 0
          total_w = max(310, min(790, 74 + w_d + w_l + lane_w + 20))
          bx0 = int(round(cx_mid - total_w / 2.0))
          bx1 = bx0 + total_w
          by0, by1 = 16, 82
        bw_t = bx1 - bx0 + 2
        bh_t = by1 - by0 + 2
        tbt_2x = Image.new("RGBA", (bw_t * 2, bh_t * 2), (0, 0, 0, 0))
        dt_2 = ImageDraw.Draw(tbt_2x, "RGBA")
        tbt_bg = "#0A101C" if theme == "dark" else "#FFFFFF"
        tbt_bd = "#2B4662" if theme == "dark" else "#CBD5E1"
        dt_2.rounded_rectangle((0, 0, (bx1 - bx0) * 2, (by1 - by0) * 2), radius=36, fill=tbt_bg, outline=tbt_bd, width=2)
        if theme == "dark":
          dt_2.line((36, 2, (bx1 - bx0 - 18) * 2, 2), fill="#42678C", width=2)
        bcy_l = (by1 - by0) // 2
        if (not ts_visible) and tbt_branch_side != 0 and (bx1 - bx0) >= 340:
          chips = [("↖", True), ("↑", False), ("↑", False)] if tbt_branch_side < 0 else [("↑", False), ("↑", False), ("↗", True)]
          cx_chip = (bx1 - bx0) - 102
          for ci, (_ch, hi_c) in enumerate(chips):
            x_c = cx_chip + ci * 30
            c_bg = "#BE123C" if hi_c else ("#162030" if theme == "dark" else "#F1F5F9")
            dt_2.rounded_rectangle((x_c * 2, (bcy_l - 15) * 2, (x_c + 26) * 2, (bcy_l + 15) * 2), radius=12, fill=c_bg, outline="#FB7185" if hi_c else ("#2A3950" if theme == "dark" else "#CBD5E1"), width=2)
        tbt_spr = tbt_2x.reduce(2)
        dt_b = ImageDraw.Draw(tbt_spr)
        tbt_spr.paste(arr_spr, (10, bcy_l - arr_spr.height // 2), arr_spr)
        tx_cur = 72
        if dist_part:
          fo_d, _ = self._smart_font(dist_part, 30 if ts_visible else 34, bold=True)
          d_col = "#38E8FF" if theme == "dark" else "#0284C7"
          self._text(dt_b, (tx_cur, bcy_l), dist_part, fill=d_col, size=30 if ts_visible else 34, bold=True, anchor="lm")
          tx_cur += dt_b.textbbox((0, 0), dist_part, font=fo_d)[2] + 12
          if lbl_part:
            dt_b.line((tx_cur, 16, tx_cur, (by1 - by0) - 16), fill="#2E3D56" if theme == "dark" else "#CBD5E1", width=1)
            tx_cur += 12
        if lbl_part:
          max_lbl = lbl_part[:13] if ts_visible else lbl_part[:22]
          self._text(dt_b, (tx_cur, bcy_l), max_lbl, fill="#F8FAFC" if theme == "dark" else "#0F172A", size=24 if ts_visible else 28, bold=True, anchor="lm")
        if (not ts_visible) and tbt_branch_side != 0 and (bx1 - bx0) >= 340:
          chips = [("↖", True), ("↑", False), ("↑", False)] if tbt_branch_side < 0 else [("↑", False), ("↑", False), ("↗", True)]
          cx_chip = (bx1 - bx0) - 102
          for ci, (ch, hi_c) in enumerate(chips):
            x_c = cx_chip + ci * 30
            c_fg = "#FFFFFF" if hi_c else ("#64748B" if theme == "dark" else "#94A3B8")
            self._text(dt_b, (x_c + 13, bcy_l), ch, fill=c_fg, size=17, bold=True, anchor="mm")
        self._p1_tbt_cache = (tbt_key, (bx0, by0), tbt_spr)
      im.paste(tbt_spr, (bx0, by0), tbt_spr)
      if st.atc_hud_badge:
        atc_alert = bool(st.atc_manual_return_alert or st.atc_phase == "manual_return" or "동시변경" in st.atc_hud_badge or "추월제한" in st.atc_hud_badge)
        atc_exec = st.atc_phase in ("pre_blink", "lane_change", "turn", "passing")
        atc_wait = st.atc_phase in ("waiting", "manual_hold")
        atc_b_key = (theme, st.atc_phase, st.atc_hud_badge, True, atc_alert)
        if self._p1_atc_badge_cache is not None and self._p1_atc_badge_cache[0] == atc_b_key:
          atc_spr = self._p1_atc_badge_cache[1]
        else:
          if atc_alert:
            atc_bg = "#431407" if theme == "dark" else "#FFEDD5"
            atc_fg = "#FB923C" if theme == "dark" else "#C2410C"
            atc_bd = "#F97316" if theme == "dark" else "#EA580C"
            badge_txt = f"▲ {st.atc_hud_badge}"
          elif atc_exec:
            atc_bg = "#0A3A2C" if theme == "dark" else "#DCFCE7"
            atc_fg = "#34D399" if theme == "dark" else "#047857"
            atc_bd = "#10B981" if theme == "dark" else "#4ADE80"
            badge_txt = f"● {st.atc_hud_badge}"
          elif atc_wait:
            atc_bg = "#352108" if theme == "dark" else "#FEF3C7"
            atc_fg = "#FBBF24" if theme == "dark" else "#B45309"
            atc_bd = "#F59E0B"
            badge_txt = f"◆ {st.atc_hud_badge}"
          else:
            atc_bg = "#12263A" if theme == "dark" else "#E0F2FE"
            atc_fg = "#38E8FF" if theme == "dark" else "#0369A1"
            atc_bd = "#38BDF8" if theme == "dark" else "#7DD3FC"
            badge_txt = f"● {st.atc_hud_badge}"
          fo_a, _ = self._smart_font(badge_txt, 17, bold=True)
          tw_a = d.textbbox((0, 0), badge_txt, font=fo_a)[2] + 32
          atc_spr = Image.new("RGBA", (tw_a, 34), (0, 0, 0, 0))
          da_b = ImageDraw.Draw(atc_spr, "RGBA")
          pw_a = self._pill(da_b, 0, 0, badge_txt, atc_bg, atc_fg, border=atc_bd, size=17, pad_x=14, pad_y=4)
          atc_spr = atc_spr.crop((0, 0, min(tw_a, pw_a + 2), 34))
          self._p1_atc_badge_cache = (atc_b_key, atc_spr)
        ax_p = int(round((bx0 + (bx0 + tbt_spr.width)) / 2.0 - atc_spr.width / 2.0))
        im.paste(atc_spr, (ax_p, by0 + tbt_spr.height + 4), atc_spr)
    elif st.atc_hud_badge:
      atc_alert = bool(st.atc_manual_return_alert or st.atc_phase == "manual_return" or "동시변경" in st.atc_hud_badge or "추월제한" in st.atc_hud_badge)
      atc_exec = st.atc_phase in ("pre_blink", "lane_change", "turn", "passing")
      atc_wait = st.atc_phase in ("waiting", "manual_hold")
      atc_b_key = (theme, st.atc_phase, st.atc_hud_badge, False, atc_alert)
      if self._p1_atc_badge_cache is not None and self._p1_atc_badge_cache[0] == atc_b_key:
        atc_spr = self._p1_atc_badge_cache[1]
      else:
        if atc_alert:
          atc_bg = "#431407" if theme == "dark" else "#FFEDD5"
          atc_fg = "#FB923C" if theme == "dark" else "#C2410C"
          atc_bd = "#F97316" if theme == "dark" else "#EA580C"
          badge_txt = f"▲ {st.atc_hud_badge}"
        else:
          atc_bg = ("#0A3A2C" if atc_exec else ("#352108" if atc_wait else "#12263A")) if theme == "dark" else ("#DCFCE7" if atc_exec else ("#FEF3C7" if atc_wait else "#E0F2FE"))
          atc_fg = ("#34D399" if atc_exec else ("#FBBF24" if atc_wait else "#38E8FF")) if theme == "dark" else ("#047857" if atc_exec else ("#B45309" if atc_wait else "#0369A1"))
          atc_bd = "#10B981" if atc_exec else ("#F59E0B" if atc_wait else "#38BDF8")
          badge_txt = ("● " if atc_exec else ("◆ " if atc_wait else "● ")) + st.atc_hud_badge
        fo_a, _ = self._smart_font(badge_txt, 18, bold=True)
        tw_a = d.textbbox((0, 0), badge_txt, font=fo_a)[2] + 32
        atc_spr = Image.new("RGBA", (tw_a, 36), (0, 0, 0, 0))
        da_b = ImageDraw.Draw(atc_spr, "RGBA")
        pw_a = self._pill(da_b, 0, 0, badge_txt, atc_bg, atc_fg, border=atc_bd, size=18, pad_x=14, pad_y=5)
        atc_spr = atc_spr.crop((0, 0, min(tw_a, pw_a + 2), 36))
        self._p1_atc_badge_cache = (atc_b_key, atc_spr)
      ax_p = int(round(cx_mid - atc_spr.width / 2.0))
      im.paste(atc_spr, (ax_p, 84 if ts_visible else 22), atc_spr)

    # Bottom Center Floating Telemetry Dock (Cached shell + GAP bars + Real Multi-Lane Strip + Quantized Steer Icon!)
    has_lane_strip = bool(ego_lane_tot >= 1 and 1 <= ego_lane_cur <= ego_lane_tot)
    dock_left_blue = bool(st.lane_left_blue or st.lane_left_style in ("blue_solid", "blue_dashed"))
    dock_right_blue = bool(st.lane_right_blue or st.lane_right_style in ("blue_solid", "blue_dashed"))
    dock_left_yellow = bool(st.lane_left_yellow or st.lane_left_style in ("solid_yellow", "dashed_yellow"))
    dock_src_tier = (
      "oem" if lane_layout_src in ("can_1ea", "navi") else (
        "map" if lane_layout_src == "edge_map" else "sensor"
      )
    )
    dock_lc_mode = 2 if (lc_state == "laneChangeStarting" and lc_dir in (-1, 1)) else (
      3 if (lc_state == "laneChangeFinishing" and lc_dir in (-1, 1)) else (1 if blk_lane_dir != 0 else 0)
    )
    dock_lc_dir = lc_dir if dock_lc_mode >= 2 else blk_lane_dir
    if has_lane_strip:
      dock_x0, dock_y0, dock_x1, dock_y1 = 548, 390, 1372, 448
      steer_ic_x = 1166
      steer_tx_x = 1208
      steer_ovr_x = 1300
      steer_tx_sz = 26
    else:
      dock_x0, dock_y0, dock_x1, dock_y1 = 646, 390, 1274, 448
      steer_ic_x = 992
      steer_tx_x = 1038
      steer_ovr_x = 1180
      steer_tx_sz = 30
    dock_step2_lane = 0
    if has_lane_strip and dock_lc_mode == 2 and dock_lc_dir in (-1, 1) and ego_lane_tot >= 3:
      _d_tgt = 0
      if 1 <= st.atc_target_lane <= ego_lane_tot:
        _d_tgt = st.atc_target_lane
      elif st.atc_queued_dir == ("left" if dock_lc_dir < 0 else "right"):
        _d_tgt = max(1, min(ego_lane_tot, ego_lane_cur + 2 * dock_lc_dir))
      elif atc_exit_edge_dir == dock_lc_dir:
        _d_tgt = 1 if dock_lc_dir < 0 else ego_lane_tot
      if _d_tgt > 0 and (_d_tgt - ego_lane_cur) * dock_lc_dir >= 2:
        dock_step2_lane = _d_tgt
    dock_cy = (dock_y0 + dock_y1) // 2
    dock_key = (
      theme, int(st.gap_bars),
      ego_lane_cur if has_lane_strip else 0,
      ego_lane_tot if has_lane_strip else 0,
      dock_lc_dir if has_lane_strip else 0,
      dock_lc_mode if has_lane_strip else 0,
      atc_exit_edge_dir if has_lane_strip else 0,
      dock_step2_lane if has_lane_strip else 0,
      dock_src_tier if has_lane_strip else "",
      dock_left_blue if has_lane_strip else False,
      dock_right_blue if has_lane_strip else False,
      dock_left_yellow if has_lane_strip else False,
    )
    dock_spr = self._p1_dock_cache.get(dock_key)
    if dock_spr is None:
      dw_s = dock_x1 - dock_x0 + 2
      dh_s = dock_y1 - dock_y0 + 2
      dock_spr = Image.new("RGBA", (dw_s, dh_s), (0, 0, 0, 0))
      dock_2x = Image.new("RGBA", (dw_s * 2, dh_s * 2), (0, 0, 0, 0))
      dd_aa = _SSAA2Draw(dock_spr, dock_2x, 0, 0, dw_s, dh_s)
      dd = ImageDraw.Draw(dock_spr)
      dd_aa.rounded_rectangle((0, 0, dock_x1 - dock_x0, dock_y1 - dock_y0), radius=29, fill=pal["dock"], outline=pal["dock_border"], width=1)
      if theme == "dark":
        dd_aa.line((28, 1, (dock_x1 - dock_x0) - 28, 1), fill="#334560", width=1)
      dcy_l = (dock_y1 - dock_y0) // 2
      if has_lane_strip:
        # Left zone: compact GAP indicator
        for b_idx in range(4):
          bx = 104 + b_idx * 36
          bar_c = pal["accent"] if (b_idx < st.gap_bars) else pal["track"]
          dd_aa.rounded_rectangle((bx, dcy_l - 4, bx + 28, dcy_l + 5), radius=4, fill=bar_c)
        dd_aa.line((258, 14, 258, (dock_y1 - dock_y0) - 14), fill=pal["border"], width=1)

        # Center zone (x=266..598): Luxury Genesis/ccIC Multi-Lane Real Position Bay Strip!
        n_disp = min(ego_lane_tot, 8)
        cur_disp = max(1, min(n_disp, ego_lane_cur))
        tgt_slot = (cur_disp + dock_lc_dir) if (dock_lc_mode in (1, 2) and dock_lc_dir != 0 and 1 <= cur_disp + dock_lc_dir <= n_disp) else 0
        slot_w = min(40, max(23, int(196 // max(1, n_disp))))
        bays_w = n_disp * slot_w
        step2_slot = dock_step2_lane if (1 <= dock_step2_lane <= n_disp) else 0
        bus_slot = (cur_disp - 1) if (dock_left_blue and cur_disp >= 2) else ((cur_disp + 1) if (dock_right_blue and cur_disp < n_disp) else 0)
        if dock_lc_mode == 2 and tgt_slot > 0 and step2_slot > 0:
          lbl_main = f"{ego_lane_cur}→{ego_lane_cur + dock_lc_dir}→{dock_step2_lane}"
          lbl_suf = "차로"
        elif dock_lc_mode == 2 and tgt_slot > 0:
          lbl_main = f"{ego_lane_cur}→{ego_lane_cur + dock_lc_dir}"
          lbl_suf = "차로"
        else:
          lbl_main = str(ego_lane_cur)
          lbl_suf = f"/{ego_lane_tot}차로"
        src_lbl = "순정차로" if dock_src_tier == "oem" else ("맵·센서" if dock_src_tier == "map" else "센서추정")
        src_dot_c = "#10E69E" if dock_src_tier == "oem" else ("#38E8FF" if dock_src_tier == "map" else "#60A5FA")
        lc_main_sz = 18 if step2_slot > 0 else (20 if dock_lc_mode == 2 else 22)
        lc_suf_sz = 16 if step2_slot > 0 else 17
        fo_lc, _ = self._smart_font(lbl_main, lc_main_sz, bold=True)
        fo_ls, _ = self._smart_font(lbl_suf, lc_suf_sz, bold=True)
        fo_sr, _ = self._smart_font(src_lbl, 12, bold=True)
        w_lc = dd.textbbox((0, 0), lbl_main, font=fo_lc)[2]
        w_ls = dd.textbbox((0, 0), lbl_suf, font=fo_ls)[2]
        w_sr = dd.textbbox((0, 0), src_lbl, font=fo_sr)[2] + 10
        txt_col_w = max(w_lc + 1 + w_ls, w_sr)
        grp_w = bays_w + 13 + txt_col_w
        gx0 = 266 + max(0, (332 - grp_w) // 2)
        by0_l, by1_l = 9, 49
        # Inset dark/cool road tray behind lane bays
        tray_bg = "#0B1322" if theme == "dark" else "#E2E8F0"
        tray_bd = "#26364D" if theme == "dark" else "#CBD5E1"
        dd_aa.rounded_rectangle((gx0 - 4, by0_l - 1, gx0 + bays_w + 4, by1_l + 1), radius=9, fill=tray_bg, outline=tray_bd, width=1)
        # Left amber-yellow median edge & right white/slate outer shoulder edge
        med_c = "#FACC15" if dock_left_yellow else "#F59E0B"
        dd_aa.line((gx0 - 1, by0_l + 4, gx0 - 1, by1_l - 4), fill=med_c, width=2)
        dd_aa.line((gx0 + bays_w + 1, by0_l + 4, gx0 + bays_w + 1, by1_l - 4), fill="#CBD5E1" if theme == "dark" else "#64748B", width=2)
        exit_edge_slot = (1 if atc_exit_edge_dir < 0 else (n_disp if atc_exit_edge_dir > 0 else 0))
        bay_texts: list[tuple[int, int, str, str, int]] = []
        for li in range(1, n_disp + 1):
          sx0_l = gx0 + (li - 1) * slot_w
          sx1_l = sx0_l + slot_w
          scx_l = (sx0_l + sx1_l) // 2
          if li > 1:
            is_bus_div = (bus_slot > 0) and ((li == bus_slot + 1 and dock_left_blue) or (li == bus_slot and dock_right_blue))
            div_c = "#3B82F6" if is_bus_div else ("#334763" if theme == "dark" else "#94A3B8")
            for dy_t in (by0_l + 5, by0_l + 16, by0_l + 27):
              dd_aa.line((sx0_l, dy_t, sx0_l, dy_t + 6), fill=div_c, width=2 if is_bus_div else 1)
          if li == cur_disp:
            hi_fill = "#0D3B56" if theme == "dark" else "#0284C7"
            hi_rim = "#10E69E" if (dock_lc_mode == 3 and theme == "dark") else ("#38E8FF" if theme == "dark" else "#0369A1")
            dd_aa.rounded_rectangle((sx0_l + 3, by0_l + 3, sx1_l - 3, by1_l - 3), radius=6, fill=hi_fill, outline=hi_rim, width=2)
            # Sleek EV4 directional chevron centered in upper half + crisp ego lane number below
            dd_aa.polygon([(scx_l, by0_l + 7), (scx_l - 6, by0_l + 19), (scx_l, by0_l + 16), (scx_l + 6, by0_l + 19)], fill="#FFFFFF" if theme == "light" else "#5CF2FF")
            bay_texts.append((scx_l, by1_l - 11, str(li), "#FFFFFF" if theme == "light" else "#E0F9FF", 12))
          elif li == tgt_slot:
            if dock_lc_mode == 2:
              dd_aa.rounded_rectangle((sx0_l + 3, by0_l + 3, sx1_l - 3, by1_l - 3), radius=6, fill="#084738" if theme == "dark" else "#0EA5E9", outline="#34D399" if theme == "dark" else "#0284C7", width=2)
              dd_aa.polygon([(scx_l, by0_l + 8), (scx_l - 5, by0_l + 19), (scx_l, by0_l + 16), (scx_l + 5, by0_l + 19)], fill="#6EE7B7" if theme == "dark" else "#FFFFFF")
              bay_texts.append((scx_l, by1_l - 11, str(li), "#A7F3D0" if theme == "dark" else "#FFFFFF", 12))
            else:
              dd_aa.rounded_rectangle((sx0_l + 3, by0_l + 4, sx1_l - 3, by1_l - 4), radius=6, fill="#3D2607" if theme == "dark" else "#FEF3C7", outline="#F59E0B", width=1)
              bay_texts.append((scx_l, dcy_l, str(li), "#FBBF24" if theme == "dark" else "#B45309", 15))
          elif li == exit_edge_slot:
            dd_aa.rounded_rectangle((sx0_l + 3, by0_l + 4, sx1_l - 3, by1_l - 4), radius=6, fill="#4C0D26" if theme == "dark" else "#FFE4E6", outline="#FB7185" if theme == "dark" else "#E11D48", width=1)
            bay_texts.append((scx_l, dcy_l, "↖" if atc_exit_edge_dir < 0 else "↗", "#FDA4AF" if theme == "dark" else "#BE123C", 15))
          elif li == step2_slot:
            dd_aa.rounded_rectangle((sx0_l + 3, by0_l + 4, sx1_l - 3, by1_l - 4), radius=6, fill="#0C3B5E" if theme == "dark" else "#E0F2FE", outline="#38BDF8" if theme == "dark" else "#0284C7", width=1)
            bay_texts.append((scx_l, dcy_l, str(li), "#7DD3FC" if theme == "dark" else "#0369A1", 15))
          elif li == bus_slot:
            dd_aa.rounded_rectangle((sx0_l + 3, by0_l + 4, sx1_l - 3, by1_l - 4), radius=6, fill="#1E3A8A" if theme == "dark" else "#DBEAFE", outline="#3B82F6", width=1)
            bay_texts.append((scx_l, dcy_l, "B", "#93C5FD" if theme == "dark" else "#1D4ED8", 14))
          else:
            bay_texts.append((scx_l, dcy_l, str(li), "#64748B" if theme == "dark" else "#64748B", 15 if slot_w >= 26 else 13))
        if dock_lc_mode == 2 and tgt_slot > 0:
          div_x = gx0 + (max(cur_disp, tgt_slot) - 1) * slot_w
          ar_c = "#34D399" if theme == "dark" else "#0284C7"
          if dock_lc_dir > 0:
            dd_aa.polygon([(div_x - 3, dcy_l - 6), (div_x + 5, dcy_l), (div_x - 3, dcy_l + 6)], fill=ar_c)
          else:
            dd_aa.polygon([(div_x + 3, dcy_l - 6), (div_x - 5, dcy_l), (div_x + 3, dcy_l + 6)], fill=ar_c)
          if step2_slot > 0 and 1 <= tgt_slot + dock_lc_dir <= n_disp:
            div_x2 = gx0 + (max(tgt_slot, tgt_slot + dock_lc_dir) - 1) * slot_w
            ar_c2 = "#38BDF8" if theme == "dark" else "#0369A1"
            if dock_lc_dir > 0:
              dd_aa.polygon([(div_x2 - 3, dcy_l - 5), (div_x2 + 4, dcy_l), (div_x2 - 3, dcy_l + 5)], fill=ar_c2)
            else:
              dd_aa.polygon([(div_x2 + 3, dcy_l - 5), (div_x2 - 4, dcy_l), (div_x2 + 3, dcy_l + 5)], fill=ar_c2)
        tx_l = gx0 + bays_w + 13
        # Jewel source dot next to Row 2 source tag
        dd_aa.ellipse((tx_l, 39, tx_l + 6, 45), fill=src_dot_c)
        dd_aa.line((602, 14, 602, (dock_y1 - dock_y0) - 14), fill=pal["border"], width=1)
        dd_aa.flush()
        self._text(dd, (22, dcy_l), f"GAP {st.gap_bars}", fill=pal["sub"], size=21, bold=True, anchor="lm")
        for bx_t, by_t, bt_s, bt_c, bt_sz in bay_texts:
          self._text(dd, (bx_t, by_t), bt_s, fill=bt_c, size=bt_sz, bold=True, anchor="mm")
        cur_col = "#34D399" if (dock_lc_mode >= 2 and theme == "dark") else ("#38E8FF" if theme == "dark" else "#0284C7")
        self._text(dd, (tx_l, 20), lbl_main, fill=cur_col, size=lc_main_sz, bold=True, anchor="lm")
        self._text(dd, (tx_l + w_lc + 1, 21), lbl_suf, fill=pal["sub"], size=lc_suf_sz, bold=True, anchor="lm")
        self._text(dd, (tx_l + 10, 42), src_lbl, fill=pal["muted"], size=12, bold=True, anchor="lm")
      else:
        for b_idx in range(4):
          bx = 128 + b_idx * 42
          bar_c = pal["accent"] if (b_idx < st.gap_bars) else pal["track"]
          dd_aa.rounded_rectangle((bx, dcy_l - 5, bx + 34, dcy_l + 5), radius=4, fill=bar_c)
        dd_aa.line((972 - dock_x0, 14, 972 - dock_x0, (dock_y1 - dock_y0) - 14), fill=pal["border"], width=1)
        dd_aa.flush()
        self._text(dd, (26, dcy_l), f"GAP {st.gap_bars}", fill=pal["sub"], size=23, bold=True, anchor="lm")
      if len(self._p1_dock_cache) > 64:
        self._p1_dock_cache.clear()
      self._p1_dock_cache[dock_key] = dock_spr
    im.paste(dock_spr, (dock_x0, dock_y0), dock_spr)

    # Steering wheel icon (quantized 2° sprite cache — zero per-frame BICUBIC rotate!) + live angle
    steer_col = pal["amber"] if st.steer_pressed else (pal["green"] if st.lat_active else pal["muted"])
    act_ang_s = _finite(st.act_angle_deg, 0.0)
    rot_deg = max(-90.0, min(90.0, act_ang_s))
    q_deg = int(round(rot_deg / 2.0) * 2) if abs(rot_deg) > 1.5 else 0
    srot_key = (steer_col, q_deg)
    wheel_ic = self._steer_rot_cache.get(srot_key)
    if wheel_ic is None:
      base_ic = self._sprite(("steer_icon", steer_col), lambda: self._make_steer_icon(steer_col))
      wheel_ic = base_ic.rotate(q_deg, resample=Image.Resampling.BICUBIC) if q_deg != 0 else base_ic
      if len(self._steer_rot_cache) > 256:
        self._steer_rot_cache.clear()
      self._steer_rot_cache[srot_key] = wheel_ic
    im.paste(wheel_ic, (steer_ic_x, dock_cy - wheel_ic.height // 2), wheel_ic)
    steer_lbl = f"{act_ang_s:+.1f}°"
    self._text(d, (steer_tx_x, dock_cy), steer_lbl, fill=steer_col if st.steer_pressed else pal["text"], size=steer_tx_sz, bold=True, anchor="lm")
    if st.steer_pressed:
      self._pill(d, steer_ovr_x, dock_cy - 15, "개입", pal["amber_soft"], pal["amber"], pal["amber"], size=17 if has_lane_strip else 19, pad_x=9 if has_lane_strip else 11, pad_y=2, min_h=30 if has_lane_strip else 32)

    # --- EV4 CAN Overhead Status / Safety Capsule (strictly when overhead sky is free of TBT & C-ITS signals) ---
    blk_left_fc = solid_block_enabled and st.left_blinker and not st.right_blinker and st.front_left_blocking
    blk_right_fc = solid_block_enabled and st.right_blinker and not st.left_blinker and st.front_right_blocking
    blk_left_solid = solid_block_enabled and st.left_blinker and not st.right_blinker and st.lane_left_solid
    blk_right_solid = solid_block_enabled and st.right_blinker and not st.left_blinker and st.lane_right_solid

    if blk_left_fc or blk_right_fc:
      fc_is_l = blk_left_fc
      fc_d = int(round(st.front_left_dist_m if fc_is_l else st.front_right_dist_m))
      bx0 = 556 if fc_is_l else 1138
      bx1 = bx0 + 226
      da.rounded_rectangle((bx0, 232, bx1, 314), radius=14, fill=(105, 20, 28, 236), outline=(248, 113, 113, 255), width=2)
      da.flush()
      self._text(d, ((bx0 + bx1) // 2, 258), f"{'좌측' if fc_is_l else '우측'} 전측방 {fc_d}m", fill="#FEE2E2", size=21, bold=True, anchor="mm")
      self._text(d, ((bx0 + bx1) // 2, 290), "자동 변경 보류 (0x1EA)", fill="#FCA5A5", size=16, bold=True, anchor="mm")

    # --- PRIORITY OVERHEAD LAYER (Post-commit: Safety ALWAYS overrides TBT/C-ITS!) ---
    has_cutin_banner = bool(st.cutin_active and st.cutin_dist_m > 0.0)
    has_safety_banner = bool(
      has_cutin_banner
      or blk_left_fc or blk_right_fc
      or blk_left_solid or blk_right_solid
      or st.chassis_slip_active or st.tsr_icy_warn or st.tsr_overspeed_flash or st.tsr_sensor_blocked
    )

    if has_safety_banner and not has_op_alert:
      if has_cutin_banner:
        ci_urgent = (st.cutin_dist_m <= 12.0) or (st.cutin_stage == "entering") or (0.0 < st.cutin_ttc_s <= 2.5)
        ci_act_lbl = "감속" if st.long_active else "주의"
        ci_d_int = int(round(st.cutin_dist_m))
        if st.cutin_side == "left":
          ci_tag = f"◀ 좌측 끼어들기 {ci_d_int}m · {ci_act_lbl}"
        elif st.cutin_side == "right":
          ci_tag = f"우측 끼어들기 {ci_d_int}m · {ci_act_lbl} ▶"
        else:
          ci_tag = f"끼어들기 {ci_d_int}m · {ci_act_lbl}"
        ci_bg = "#C9253B" if ci_urgent else "#B45309"
        ci_bd = "#FECACA" if ci_urgent else "#FDE68A"
        fo_ci, _ = self._smart_font(ci_tag, 24, bold=True)
        cw_ci = max(350, d.textbbox((0, 0), ci_tag, font=fo_ci)[2] + 44)
        ci_ctr = 890 if ts_visible else 960
        cx_ci = max(552, min((1144 - cw_ci) if ts_visible else (1368 - cw_ci), ci_ctr - cw_ci // 2))
        da.rounded_rectangle((cx_ci, 16, cx_ci + cw_ci, 74), radius=29, fill=ci_bg, outline=ci_bd, width=2)
        da.flush()
        self._text(d, (cx_ci + cw_ci // 2, 45), ci_tag, fill="#FFFFFF", size=24, bold=True, anchor="mm")
      elif blk_left_fc or blk_right_fc:
        fc_side_txt = "좌측" if blk_left_fc else "우측"
        fc_d = int(round(st.front_left_dist_m if blk_left_fc else st.front_right_dist_m))
        cx0, cy0, cx1, cy1 = 626, 18, 1294, 76
        da.rounded_rectangle((cx0, cy0, cx1, cy1), radius=29, fill=(28, 16, 26, 244), outline=(248, 113, 113, 255), width=3)
        da.flush()
        self._pill(d, cx0 + 14, cy0 + 12, "전측방 감지", "#E11D48", "#FFFFFF", None, size=19, pad_x=12, pad_y=3, radius=14, min_h=34)
        self._text(d, (cx0 + 150, (cy0 + cy1) // 2), f"{fc_side_txt} {fc_d}m 차량 · 자동 차선변경 보류", fill="#FFE4E6", size=24, bold=True, anchor="lm")
      elif blk_left_solid or blk_right_solid:
        sl_is_l = blk_left_solid
        sl_yellow = st.lane_left_yellow if sl_is_l else st.lane_right_yellow
        sl_txt = f"{'좌측' if sl_is_l else '우측'} {'황색' if sl_yellow else '흰'} 실선 · 자동 차선변경 차단"
        cx0, cy0, cx1, cy1 = 636, 18, 1284, 76
        da.rounded_rectangle((cx0, cy0, cx1, cy1), radius=29, fill=(15, 23, 42, 244), outline=(245, 158, 11, 255), width=3)
        da.ellipse((cx0 + 14, cy0 + 11, cx0 + 50, cy0 + 47), fill=(245, 158, 11, 255))
        da.rounded_rectangle((cx1 - 102, cy0 + 13, cx1 - 14, cy0 + 45), radius=15, fill=(120, 53, 15, 255), outline=(251, 191, 36, 255), width=1)
        da.flush()
        self._text(d, (cx0 + 32, cy0 + 29), "!", fill="#0F172A", size=26, bold=True, anchor="mm")
        self._text(d, (cx0 + 64, (cy0 + cy1) // 2), sl_txt, fill="#FEF3C7", size=25, bold=True, anchor="lm")
        self._text(d, (cx1 - 58, (cy0 + cy1) // 2), "0x161", fill="#FDE68A", size=17, bold=True, anchor="mm", prefer_mono=True)
      elif st.chassis_slip_active or st.tsr_icy_warn or st.tsr_overspeed_flash or st.tsr_sensor_blocked:
        cx0, cy0, cx1, cy1 = 588, 18, 1332, 76
        is_slip = st.chassis_slip_active or st.tsr_icy_warn
        bd_col = (244, 63, 94, 255) if is_slip else (245, 158, 11, 255)
        da.rounded_rectangle((cx0, cy0, cx1, cy1), radius=29, fill=(24, 16, 28, 244), outline=bd_col, width=2)
        if is_slip and st.tsr_overspeed_flash:
          da.rounded_rectangle((cx1 - 178, cy0 + 12, cx1 - 14, cy0 + 46), radius=15, fill=(69, 26, 3, 255), outline=(245, 158, 11, 255), width=2)
        da.flush()
        tx_cur = cx0 + 14
        if is_slip:
          pw = self._pill(d, tx_cur, cy0 + 12, "노면 슬립 주의", "#E11D48", "#FFFFFF", None, size=19, pad_x=12, pad_y=3, radius=14, min_h=34)
          tx_cur += pw + 12
          msg_s = "결빙 주의 · 커브 감속 보수화" if st.tsr_icy_warn else f"4륜 편차 {st.chassis_axle_slip_pct:.1f}% · 커브 보수 감속"
          self._text(d, (tx_cur, (cy0 + cy1) // 2), msg_s, fill="#FFE4E6", size=21, bold=True, anchor="lm")
        elif st.tsr_sensor_blocked:
          pw = self._pill(d, tx_cur, cy0 + 12, "전방센서 가림", "#D97706", "#FFFFFF", None, size=19, pad_x=12, pad_y=3, radius=14, min_h=34)
          tx_cur += pw + 12
          f_msg = "전방 카메라 가림 주의" if st.tsr_fault_das == 2 else ("전방 레이더 가림 주의" if st.tsr_fault_das == 3 else "카메라·레이더 가림 (0x162)")
          self._text(d, (tx_cur, (cy0 + cy1) // 2), f_msg, fill="#FEF3C7", size=22, bold=True, anchor="lm")
        else:
          pw = self._pill(d, tx_cur, cy0 + 12, "과속 주의 점멸", "#D97706", "#FFFFFF", None, size=19, pad_x=12, pad_y=3, radius=14, min_h=34)
          tx_cur += pw + 12
          lim_s = f"제한 {st.tsr_speed_limit_kph} km/h 초과 감지" if st.tsr_speed_limit_kph > 0 else "순정 제한속도 초과 경고"
          self._text(d, (tx_cur, (cy0 + cy1) // 2), lim_s, fill="#FEF3C7", size=22, bold=True, anchor="lm")
        if is_slip and st.tsr_overspeed_flash:
          self._text(d, (cx1 - 96, (cy0 + cy1) // 2), "과속 점멸", fill="#FDE68A", size=18, bold=True, anchor="mm")
      if ts_visible:
        rem_s = max(st.ts_green_s if st.ts_green else 0, st.ts_left_s if st.ts_left else 0, st.ts_red_s if st.ts_red else 0)
        ts_sub = ("적신호 " if st.ts_red else ("좌회전 " if st.ts_left else "초록 ")) + (f"{rem_s}s · " if rem_s > 0 else "") + f"{st.ts_distance}m"
        ts_bg2 = "#7F1D1D" if st.ts_red else "#064E3B"
        fo_ts2, _ = self._smart_font(ts_sub, 18, bold=True)
        tw_ts2 = d.textbbox((0, 0), ts_sub, font=fo_ts2)[2] + 24
        self._pill(d, 960 - tw_ts2 // 2, 82, ts_sub, ts_bg2, "#FFFFFF", "#FCA5A5" if st.ts_red else "#6EE7B7", size=18, pad_x=12, pad_y=2, radius=12, border_w=1, min_h=28)
    elif ts_visible and not has_op_alert:
      # Overhead C-ITS Traffic Light Capsule cleanly on top (post-commit & clear of right-side 3D mast!)
      ts_x0, ts_y0, ts_x1, ts_y1 = (786, 16, 1140, 76) if tbt_show else (732, 16, 1092, 76)
      ts_off = ts_x0 - 780
      ts_bg = "#0A101C" if theme == "dark" else "#FFFFFF"
      if st.cits_stop_state in ("stop", "red_stop"):
        ts_bd = "#F44366"
      elif st.cits_stop_state == "pre_red":
        ts_bd = "#F5A623"
      elif st.cits_stop_state == "override":
        ts_bd = "#18DC96"
      else:
        ts_bd = "#26354C" if theme == "dark" else "#CBD5E1"
      da.rounded_rectangle((ts_x0, ts_y0, ts_x1, ts_y1), radius=30, fill=ts_bg, outline=ts_bd, width=2 if st.cits_stop_active else 1)
      da.flush()
      ts_cy = (ts_y0 + ts_y1) // 2
      for l_kind, l_on, l_cx in (("red", st.ts_red, 816 + ts_off), ("left", st.ts_left, 860 + ts_off), ("green", st.ts_green, 904 + ts_off)):
        lspr = self._sprite(("ts_lamp", l_kind, l_on), lambda k=l_kind, o=l_on: self._make_ts_lamp_sprite(k, o))
        im.paste(lspr, (l_cx - lspr.width // 2, ts_cy - lspr.height // 2), lspr)
      d.line((938 + ts_off, ts_y0 + 14, 938 + ts_off, ts_y1 - 14), fill="#263348" if theme == "dark" else "#CBD5E1", width=1)
      rem_s = max(st.ts_green_s if st.ts_green else 0, st.ts_left_s if st.ts_left else 0, st.ts_red_s if st.ts_red else 0)
      red_only = st.ts_red and not st.ts_green and not st.ts_left
      t_col = "#FF5A6E" if red_only else ("#22E89B" if theme == "dark" else "#059669")
      if rem_s > 0:
        self._text(d, (956 + ts_off, ts_cy), f"{rem_s}s", fill=t_col, size=30, bold=True, anchor="lm", prefer_mono=True)
        self._text(d, (1120 + ts_off, ts_cy), f"{st.ts_distance}m", fill="#CBD5E1" if theme == "dark" else "#475569", size=24, bold=True, anchor="rm", prefer_mono=True)
      else:
        self._text(d, (1038 + ts_off, ts_cy), f"{st.ts_distance}m", fill=t_col, size=28, bold=True, anchor="mm", prefer_mono=True)
      cits_tag = ""
      cits_bg, cits_fg = "#DC2626", "#FFFFFF"
      if st.cits_stop_state in ("stop", "red_stop"):
        cits_tag = "신호 정지" if (st.v_kph < 3.0 or st.cits_stop_dist_m <= 3.0) else f"정지선 감속 {int(round(st.cits_stop_dist_m))}m"
      elif st.cits_stop_state == "pre_red":
        cits_tag = f"곧 빨간불 감속 {int(round(st.cits_stop_dist_m))}m"
        cits_bg = "#D97706"
      elif st.cits_stop_state == "override":
        cits_tag = "엑셀 통과"
        cits_bg = "#059669"
      elif st.cits_stop_state == "dilemma":
        cits_tag = "교차로 통과"
        cits_bg = "#475569"
      if cits_tag:
        fo_ct, _ = self._smart_font(cits_tag, 18, bold=True)
        cw_ct = d.textbbox((0, 0), cits_tag, font=fo_ct)[2] + 22
        cx_ct = (ts_x0 + ts_x1 - cw_ct) // 2
        self._pill(d, cx_ct, 80, cits_tag, cits_bg, cits_fg, None, size=18, pad_x=11, pad_y=2, radius=10, min_h=26)

    if not ts_visible and not tbt_show and not has_safety_banner and not has_op_alert:
      if st.adasis_tunnel_active:
        tx0, ty0, tx1, ty1 = 648, 18, 1272, 76
        def _build_tun_banner() -> Image.Image:
          bw_tb, bh_tb = tx1 - tx0 + 2, ty1 - ty0 + 2
          tb_2x = Image.new("RGBA", (bw_tb * 2, bh_tb * 2), (0, 0, 0, 0))
          dt_2 = ImageDraw.Draw(tb_2x, "RGBA")
          w2, h2 = (tx1 - tx0) * 2, (ty1 - ty0) * 2
          dt_2.rounded_rectangle((0, 0, w2, h2), radius=58, fill=(10, 16, 28, 240), outline=(56, 189, 248, 130), width=2)
          dt_2.line((56, 2, w2 - 56, 2), fill=(96, 165, 250, 95), width=2)
          ax_l, ay_l = 36 * 2, 44 * 2
          dt_2.pieslice((ax_l - 32, ay_l - 56, ax_l + 32, ay_l + 8), 180, 360, fill=(245, 158, 11, 255))
          dt_2.rectangle((ax_l - 32, ay_l - 24, ax_l + 32, ay_l), fill=(245, 158, 11, 255))
          dt_2.pieslice((ax_l - 18, ay_l - 40, ax_l + 18, ay_l + 4), 180, 360, fill=(14, 23, 41, 255))
          dt_2.rectangle((ax_l - 18, ay_l - 18, ax_l + 18, ay_l), fill=(14, 23, 41, 255))
          dt_2.rounded_rectangle((w2 - 268, 26, w2 - 28, 90), radius=28, fill=(13, 46, 38, 255), outline=(52, 211, 153, 255), width=2)
          tb_1x = tb_2x.reduce(2)
          dt_1 = ImageDraw.Draw(tb_1x)
          cy_tb = (ty1 - ty0) // 2
          t_lbl = "터널 진입 · 자동 다크모드" if auto_theme_mode else "터널 주행 구간"
          self._text(dt_1, (64, cy_tb), t_lbl, fill="#F8FAFC", size=24, bold=True, anchor="lm")
          self._text(dt_1, ((tx1 - tx0) - 74, cy_tb), "AUTO DARK" if auto_theme_mode else "TUNNEL", fill="#34D399", size=16, bold=True, anchor="mm", prefer_mono=True)
          return tb_1x
        tun_b_spr = self._sprite(("tun_banner_v1", theme, auto_theme_mode), _build_tun_banner)
        im.paste(tun_b_spr, (tx0, ty0), tun_b_spr)
      elif st.adasis_toll_active:
        tx0, ty0, tx1, ty1 = 684, 18, 1236, 74
        da.rounded_rectangle((tx0, ty0, tx1, ty1), radius=28, fill=(11, 24, 46, 242), outline=(56, 189, 248, 255), width=2)
        da.flush()
        self._pill(d, tx0 + 14, ty0 + 11, "hi-pass 톨게이트", "#0284C7", "#FFFFFF", None, size=19, pad_x=12, pad_y=3, radius=14, min_h=34)
        self._text(d, (tx0 + 188, (ty0 + ty1) // 2), "요금소 진입 · 감속 주의", fill="#E0F2FE", size=22, bold=True, anchor="lm")
      elif has_section_cam:
        # Luxury Overhead Smoked-Glass 구간단속 Live Status Capsule (when sky is free of TBT/C-ITS/tunnel!)
        sx0, sy0, sx1, sy1 = 598, 18, 1322, 74
        over_o = (eff_sec_avg - eff_sec_kph) if eff_sec_avg > 0 else 0
        s_accent = (244, 67, 102) if over_o > 5 else ((245, 166, 35) if over_o > 0 else (24, 220, 150))
        da.rounded_rectangle((sx0, sy0, sx1, sy1), radius=28, fill=(10, 16, 28, 242) if theme == "dark" else (255, 255, 255, 244), outline=(*s_accent, 185), width=1)
        if theme == "dark":
          da.line((sx0 + 26, sy0 + 1, sx1 - 26, sy0 + 1), fill=(*s_accent, 110), width=1)
        cy_sc = (sy0 + sy1) // 2
        da.ellipse((sx0 + 20, cy_sc - 5, sx0 + 30, cy_sc + 5), fill=(*s_accent, 255))
        da.flush()
        s_tag = "구간단속 초과" if over_o > 5 else ("구간단속 주의" if over_o > 0 else "구간단속 측정 중")
        s_hex = pal["red"] if over_o > 5 else (pal["amber"] if over_o > 0 else pal["green"])
        self._text(d, (sx0 + 40, cy_sc), s_tag, fill=s_hex, size=21, bold=True, anchor="lm")
        avg_seg = f"평균 {int(eff_sec_avg)} / 제한 {int(eff_sec_kph)} km/h" if eff_sec_avg > 0 else f"제한 {int(eff_sec_kph)} km/h"
        self._text(d, ((sx0 + sx1) // 2 + 12, cy_sc), avg_seg, fill=pal["text"], size=22, bold=True, anchor="mm")
        rem_seg = f"{sec_dist_txt}" + (f" · {sec_t_txt}" if sec_t_txt else "")
        self._text(d, (sx1 - 22, cy_sc), rem_seg, fill=pal["sub"], size=20, bold=True, anchor="rm")
      elif adasis_exit_active:
        ex0, ey0, ex1, ey1 = 640, 18, 1280, 74
        is_ex_pink = bool(pink_ribbon_active)
        e_bd = (244, 63, 94, 255) if is_ex_pink else (56, 189, 248, 255)
        e_pill_bg = "#BE123C" if is_ex_pink else "#0284C7"
        da.rounded_rectangle((ex0, ey0, ex1, ey1), radius=28, fill=(14, 23, 41, 242), outline=e_bd, width=2)
        chips_e = [("↖", True), ("↑", False), ("↑", False)] if adasis_exit_side < 0 else [("↑", False), ("↑", False), ("↗", True)]
        cx_ce = ex1 - 106
        ecy = (ey0 + ey1) // 2
        for ci, (_ch_e, hi_e) in enumerate(chips_e):
          xc_e = cx_ce + ci * 30
          c_bg = ("#BE123C" if is_ex_pink else "#0284C7") if hi_e else "#1E293B"
          c_bd = ("#FB7185" if is_ex_pink else "#38BDF8") if hi_e else "#334155"
          da.rounded_rectangle((xc_e, ecy - 16, xc_e + 26, ecy + 16), radius=6, fill=c_bg, outline=c_bd, width=1)
        da.flush()
        e_badge = "IC·JC 진출" if is_ex_pink else "IC·JC 분기"
        pw_e = self._pill(d, ex0 + 14, ey0 + 11, e_badge, e_pill_bg, "#FFFFFF", None, size=19, pad_x=12, pad_y=3, radius=14, min_h=34)
        dist_e_s = f"{st.adasis_stub_dist_m}m · " if st.adasis_stub_dist_m > 0 else ""
        dir_e_s = "좌측 진출 램프" if adasis_exit_side < 0 else "우측 진출 램프"
        self._text(d, (ex0 + 26 + pw_e, ecy), f"{dist_e_s}{dir_e_s}", fill="#F8FAFC", size=23, bold=True, anchor="lm")
        for ci, (ch_e, hi_e) in enumerate(chips_e):
          xc_e = cx_ce + ci * 30
          c_fg = "#FFFFFF" if hi_e else "#64748B"
          self._text(d, (xc_e + 13, ecy), ch_e, fill=c_fg, size=18, bold=True, anchor="mm")
      elif st.tsr_section_alert and (has_section_cam or st.tsr_section_limit_kph > 0):
        sx0, sy0, sx1, sy1 = 668, 18, 1252, 74
        da.rounded_rectangle((sx0, sy0, sx1, sy1), radius=28, fill=(15, 23, 42, 238), outline=(56, 189, 248, 255), width=2)
        da.rounded_rectangle((sx1 - 98, sy0 + 12, sx1 - 14, sy0 + 44), radius=14, fill=(12, 45, 72, 255), outline=(56, 189, 248, 240), width=1)
        da.flush()
        self._pill(d, sx0 + 14, sy0 + 11, "구간단속 확인", "#0284C7", "#FFFFFF", None, size=19, pad_x=12, pad_y=3, radius=14, min_h=34)
        eff_avg_pill = st.section_avg_kph if st.section_avg_kph > 0 else getattr(st, "adasis_section_avg_kph", 0)
        eff_lim_pill = eff_sec_kph or st.tsr_section_limit_kph
        if eff_avg_pill > 0 and sec_dist_txt:
          s_txt = f"평균 {eff_avg_pill} km/h · 잔여 {sec_dist_txt}"
        elif eff_avg_pill > 0:
          s_txt = f"평균 {eff_avg_pill} / 제한 {eff_lim_pill} km/h"
        elif sec_dist_txt:
          s_txt = f"제한 {eff_lim_pill} km/h · {sec_dist_txt}"
        else:
          s_txt = f"제한 {eff_lim_pill} km/h 구간 주행"
        self._text(d, (sx0 + 160, (sy0 + sy1) // 2), s_txt, fill="#E0F2FE", size=22, bold=True, anchor="lm")
        self._text(d, (sx1 - 56, (sy0 + sy1) // 2), "0x380", fill="#7DD3FC", size=17, bold=True, anchor="mm", prefer_mono=True)

    da.flush()

    # --- SUBTLE LEFT/RIGHT PERIPHERAL BSD/BLINKER EDGE GLOWS (BSD overrides blinker on same side) ---
    def _make_h_edge_glow(rgb: tuple[int, int, int], max_a: int, top_side: bool, h_px: int = 24) -> Image.Image:
      strip = Image.new("RGBA", (1, h_px), (0, 0, 0, 0))
      px_s = [(*rgb, int(round(max_a * (((1.0 - yi / max(1, h_px - 1)) if top_side else (yi / max(1, h_px - 1))) ** 1.8)))) for yi in range(h_px)]
      strip.putdata(px_s)
      return strip.resize((HUD_W, h_px), Image.Resampling.NEAREST)

    def _make_v_edge_glow(rgb: tuple[int, int, int], max_a: int, left_side: bool, w_px: int = 38) -> Image.Image:
      strip = Image.new("RGBA", (w_px, 1), (0, 0, 0, 0))
      px_s = [(*rgb, int(round(max_a * (((1.0 - xi / max(1, w_px - 1)) if left_side else (xi / max(1, w_px - 1))) ** 1.75)))) for xi in range(w_px)]
      strip.putdata(px_s)
      return strip.resize((w_px, HUD_H), Image.Resampling.NEAREST)

    blk_breath_q = int(round((0.45 + 0.55 * (0.5 + 0.5 * math.sin(time.monotonic() * 2.0 * math.pi * 1.5))) * 5.0))
    l_edge_kind = "none"
    r_edge_kind = "none"
    if not is_full_alert:
      for is_l, bsd_s, blk_s, r_cl in (
        (True, st.left_blindspot, eff_left_blinker, st.left_rear_closing_ms),
        (False, st.right_blindspot, eff_right_blinker, st.right_rear_closing_ms),
      ):
        if bsd_s and (blk_s or r_cl >= 1.5):
          ek, ergb, ea = "bsd_crit", (244, 63, 94), 175
        elif bsd_s:
          ek, ergb, ea = "bsd_warn", (245, 166, 35), 130
        elif blk_s:
          ek, ergb, ea = f"blk_{blk_breath_q}", (24, 220, 150), int(round(120 * (blk_breath_q / 5.0)))
        else:
          continue
        if is_l:
          l_edge_kind = ek
        else:
          r_edge_kind = ek
        eg_im = self._sprite(("edge_side", is_l, ek), lambda c=ergb, a=ea, lf=is_l: _make_v_edge_glow(c, a, lf, 38))
        im.paste(eg_im, (0 if is_l else (HUD_W - 38), 0), eg_im)

    # --- OPENPILOT 3-LEVEL OFFICIAL PRIORITY ALERTS (size 1 / 2 / 3) ---
    if has_op_alert:
      a_t1 = (st.alert_text1 or "").strip()
      a_t2 = (st.alert_text2 or "").strip()
      if is_full_alert:
        if not a_t1:
          a_t1 = "전방 충돌 경고 · 브레이크 주의" if st.fcw else "조향 장치 이상 · 즉시 핸들을 잡으세요"
        for is_t in (True, False):
          fg_h = self._sprite(("crit_h", is_t), lambda t=is_t: _make_h_edge_glow((220, 38, 60), 185, t, 28))
          im.paste(fg_h, (0, 0 if is_t else HUD_H - 28), fg_h)
        for is_l in (True, False):
          fg_v = self._sprite(("crit_v", is_l), lambda lf=is_l: _make_v_edge_glow((220, 38, 60), 185, lf, 32))
          im.paste(fg_v, (0 if is_l else HUD_W - 32, 0), fg_v)
        d.rectangle((0, 0, HUD_W - 1, HUD_H - 1), outline="#DC2626", width=10)
        ax0, ay0, ax1, ay1 = 536, 18, 1384, 130 if a_t2 else 104
        d.rounded_rectangle((ax0, ay0, ax1, ay1), radius=20, fill="#C9253B", outline="#FFFFFF", width=3)
        if a_t2:
          self._text(d, (960, ay0 + 42), a_t1[:28], fill="#FFFFFF", size=34, bold=True, anchor="mm")
          self._text(d, (960, ay0 + 84), a_t2[:38], fill="#FFE4E8", size=22, bold=True, anchor="mm")
        else:
          self._text(d, (960, (ay0 + ay1) // 2), a_t1[:28], fill="#FFFFFF", size=34, bold=True, anchor="mm")
      elif is_mid_alert:
        a_bg = "#C9253B" if st.alert_status >= 2 else ("#9A5300" if st.alert_status == 1 else "#0F172A")
        a_bd = "#FECACA" if st.alert_status >= 2 else ("#FDE68A" if st.alert_status == 1 else "#38D9F5")
        ax0, ay0, ax1, ay1 = 584, 16, 1336, 110 if a_t2 else 84
        d.rounded_rectangle((ax0, ay0, ax1, ay1), radius=18, fill=a_bg, outline=a_bd, width=2)
        if a_t2:
          self._text(d, (960, ay0 + 34), a_t1[:28], fill="#FFFFFF", size=28, bold=True, anchor="mm")
          self._text(d, (960, ay0 + 72), a_t2[:38], fill="#E2E8F0", size=20, bold=True, anchor="mm")
        else:
          self._text(d, (960, (ay0 + ay1) // 2), a_t1[:28], fill="#FFFFFF", size=28, bold=True, anchor="mm")
      elif is_small_alert:
        a_bg = "#C9253B" if st.alert_status >= 2 else ("#9A5300" if st.alert_status == 1 else "#0F172A")
        a_bd = "#FECACA" if st.alert_status >= 2 else ("#FDE68A" if st.alert_status == 1 else "#38D9F5")
        fo_sa, _ = self._smart_font(a_t1[:32], 23, bold=True)
        w_sa = max(320, min(760, d.textbbox((0, 0), a_t1[:32], font=fo_sa)[2] + 48))
        ax0 = 960 - w_sa // 2
        d.rounded_rectangle((ax0, 16, ax0 + w_sa, 72), radius=28, fill=a_bg, outline=a_bd, width=2)
        self._text(d, (960, 44), a_t1[:32], fill="#FFFFFF", size=23, bold=True, anchor="mm")

    has_cam_glow = bool(has_point_cam or has_section_cam)
    self.last_p1_zone_keys = (
      (theme, left_key, spd_int, pwr_bar_key, has_cam_glow, l_edge_kind, is_full_alert),
      (theme, right_key, has_cam_glow, r_edge_kind, is_full_alert),
    )
    return im

  # ------------------------------------------------------------------
  # PAGE 2: Dedicated Lateral (Steering) Tuning + Giant 10s Waveform
  # ------------------------------------------------------------------
  def _render_page2_steer(
    self,
    st: HudTelemetryState,
    pal: dict[str, str],
    theme: str,
    ntune_all: dict[str, dict[str, float]],
    *,
    compact: bool = False,
  ) -> Image.Image:
    im = self._cached_base("p2s_c" if compact else "p2s", theme, lambda p, th: self._build_p2_steer_base(p, th, compact=compact))
    d = ImageDraw.Draw(im)

    top = 60 if compact else 10
    bot = 454
    y_des = top + (48 if compact else 60)
    y_act = top + (98 if compact else 118)
    y_drv = top + (152 if compact else 178)
    y_out = top + (236 if compact else 274)
    y_chip = top + (298 if compact else 348)
    bar_off = 28 if compact else 32
    bar_h = 14 if compact else 16
    drv_off = 32 if compact else 36
    drv_h = 22 if compact else 24
    chip_h = 84 if compact else 92
    val_sz = 25 if compact else 30

    common = ntune_all.get("common", {})
    min_tq = float(common.get("angleMinTorque", 30.0))
    max_tq = max(100.0, float(common.get("angleMaxTorque", 250.0)))
    e2e_gain = float(common.get("e2eLaneCenterGain", 1.0))
    path_factor = float(common.get("pathFactor", 1.0))
    yaw_trim = float(common.get("cameraYawTrimDeg", 0.0))
    live_sr = st.live_steer_ratio if st.live_steer_ratio is not None else float(common.get("steerRatio", 14.1))

    now = time.monotonic()
    holding = now < st.hold_until_mono
    err_show = st.hold_angle_err if holding else st.angle_err_deg
    drv_tq_show = st.hold_driver_tq if holding else abs(st.driver_torque)

    # Left panel header: Scarab E2E mode pill + error pill
    m_tag = "Scarab E2E" if st.is_e2e else "차선인식"
    self._pill(
      d, 316 if compact else 340, top + (8 if compact else 11), m_tag,
      pal["green_soft"] if st.is_e2e else pal["card2"],
      pal["green"] if st.is_e2e else pal["sub"],
      pal["green"] if st.is_e2e else pal["border"],
      size=17 if compact else 19, pad_x=12, pad_y=3, min_h=34 if compact else 36,
    )
    err_bad = abs(err_show) > 2.0
    err_txt = f"오차 {err_show:+.1f}°"
    er_sz = 22 if compact else 24
    fo_er, _ = self._smart_font(err_txt, er_sz, bold=True)
    er_w = d.textbbox((0, 0), err_txt, font=fo_er)[2] + 30
    self._pill(
      d, 828 - er_w, top + (7 if compact else 9), err_txt,
      pal["amber_soft"] if err_bad else pal["green_soft"],
      pal["amber"] if err_bad else pal["green"],
      pal["amber"] if err_bad else pal["green"],
      size=er_sz, pad_x=15, pad_y=4, min_h=38 if compact else 42,
    )

    self._draw_center_zero_bar(
      d, 32, y_des, 796, st.des_angle_deg, 30.0, pal["accent"], pal["accent"], pal,
      bar_off=bar_off, bar_h=bar_h, val_size=val_sz,
    )
    self._draw_center_zero_bar(
      d, 32, y_act, 796, st.act_angle_deg, 30.0, pal["green"], pal["green"], pal,
      bar_off=bar_off, bar_h=bar_h, val_size=val_sz,
    )

    margin = min_tq - drv_tq_show
    hold_tag = f"개입 홀드 ({drv_tq_show:.0f})" if holding else (f"여유 +{margin:.0f} · 3초 홀드" if margin >= 0 else f"개입 초과 {margin:.0f}")
    ht_sz = 20 if compact else 22
    fo_ht, _ = self._smart_font(hold_tag, ht_sz, bold=True)
    ht_w = d.textbbox((0, 0), hold_tag, font=fo_ht)[2] + 28
    self._pill(d, 828 - ht_w, y_drv - 5, hold_tag, pal["amber_soft"], pal["amber"], pal["amber"], size=ht_sz, pad_x=14, pad_y=3, min_h=34 if compact else 37)

    gx, gy, gw, gh = 32, y_drv + drv_off, 796, drv_h
    tq_scale = max(80.0, min_tq * 1.6)
    fill_w = max(12, min(gw, int(gw * (drv_tq_show / tq_scale))))
    d.rounded_rectangle((gx, gy, gx + fill_w, gy + gh), radius=gh // 2, fill=pal["amber"] if drv_tq_show >= min_tq else pal["accent"])
    thresh_x = gx + max(12, min(gw - 12, int(gw * (min_tq / tq_scale))))
    d.line((thresh_x, gy - 6, thresh_x, gy + gh + 6), fill=pal["amber"], width=4)
    sub_tq_sz = 20 if compact else 23
    self._text(d, (gx, gy + gh + 4), f"현재 {drv_tq_show:.0f}", fill=pal["text"], size=sub_tq_sz, bold=True)
    self._text(d, (max(gx + 130, min(gx + gw - 140, thresh_x)), gy + gh + 4), f"임계 MIN {min_tq:.0f}", fill=pal["amber"], size=sub_tq_sz, bold=True, anchor="ma")
    self._text(d, (gx + gw, gy + gh + 5), f"MAX {tq_scale:.0f}", fill=pal["muted"], size=18 if compact else 20, bold=True, anchor="ra")

    self._bar(
      d, 32, y_out, 796, f"{st.torque_output_can:.0f} / {max_tq:.0f}", st.torque_output_can / max_tq, pal["green"], pal["text"],
      bar_off=bar_off, bar_h=bar_h, val_size=val_sz - 2,
    )

    shy_chip = (
      f"{'◀' if st.atc_shyness_offset_m < 0 else '▶'}{abs(st.atc_shyness_offset_m)*100:.0f}cm"
      if abs(st.atc_shyness_offset_m) >= 0.03 else f"{yaw_trim:+.2f}°"
    )
    for idx, val_s in enumerate((f"{e2e_gain:.1f}x", f"{path_factor:.2f}x", f"{live_sr:.1f}", shy_chip)):
      cx = 32 + idx * 201
      c_col = pal["accent"] if (idx == 3 and abs(st.atc_shyness_offset_m) >= 0.03) else pal["text"]
      self._text(d, (cx + 96, y_chip + chip_h - (26 if compact else 30)), val_s, fill=c_col, size=26 if compact else 30, bold=True, anchor="mm", prefer_mono=(idx != 3 or abs(st.atc_shyness_offset_m) < 0.03))

    # Right panel header badges
    b_sz = 20 if compact else 23
    b_h = 38 if compact else 42
    pills_r = [
      (f"편향 {st.straight_bias_deg():+.2f}°", pal["card2"], pal["sub"], pal["border"]),
      (f"진동 {st.osc_per_min():.0f}회/분", pal["accent_soft"], pal["accent"], pal["accent"]),
      (f"추종 {st.lat_match_pct()}%", pal["green_soft"], pal["green"], pal["green"]),
    ]
    rx_cur = 1886
    for ptxt, pbg, pfg, pbd in pills_r:
      fo_p, _ = self._smart_font(ptxt, b_sz, bold=True)
      pw = d.textbbox((0, 0), ptxt, font=fo_p)[2] + 28
      rx_cur -= pw
      self._pill(d, rx_cur, top + (7 if compact else 9), ptxt, pbg, pfg, pbd, size=b_sz, pad_x=14, pad_y=4, min_h=b_h)
      rx_cur -= 10

    # Giant Full-Height Steering Waveform
    c_y0 = top + (50 if compact else 60)
    c_y1 = bot - 66
    self._draw_big_trace_chart(
      d, (880, c_y0, 1886, c_y1),
      list(st.trace_des_angle), list(st.trace_act_angle), list(st.trace_steer_ovr),
      pal, scale_min=15.0, unit="°",
      legend_des="목표 조향각 (desired)", legend_act="실제 조향각 (actual)",
      show_override_legend=True,
    )

    # Bottom footer strip
    foot_cy = bot - 32
    has_recent = now < st.recent_change_until_mono and st.recent_change_text
    if has_recent:
      foot_txt = st.recent_change_text.replace("최근 웹 변경: ", "웹 변경: ").replace(" (즉시 반영)", "")
      foot_col = pal["accent"]
    else:
      foot_txt = f"2/6 · 조향(횡방향) 튜닝 · EV4 {st.max_temp_c:.0f}°C · 웹 제어 센터 동기화"
      foot_col = pal["sub"]
    self._text(d, (898, foot_cy), foot_txt[:48], fill=foot_col, size=19 if compact else 21, bold=True, anchor="lm")
    return im

  # ------------------------------------------------------------------
  # PAGE 3: Dedicated Longitudinal (Accel / SCC) Tuning + Giant 10s Waveform
  # ------------------------------------------------------------------
  def _render_page3_accel(
    self,
    st: HudTelemetryState,
    pal: dict[str, str],
    theme: str,
    ntune_all: dict[str, dict[str, float]],
    *,
    compact: bool = False,
  ) -> Image.Image:
    im = self._cached_base("p3a_c" if compact else "p3a", theme, lambda p, th: self._build_p3_accel_base(p, th, compact=compact))
    d = ImageDraw.Draw(im)

    top = 60 if compact else 10
    bot = 454
    scc = ntune_all.get("scc_v3", {})
    now = time.monotonic()
    holding = now < st.hold_until_mono

    # Left panel header quick telemetry pill
    lead_s = f"선행 {st.lead_d_rel:.0f}m" if st.lead_present else "선행 없음"
    hdr_pill = f"{st.v_kph:.0f} km/h · {lead_s}"
    hp_sz = 20 if compact else 23
    fo_hp, _ = self._smart_font(hdr_pill, hp_sz, bold=True)
    hp_w = d.textbbox((0, 0), hdr_pill, font=fo_hp)[2] + 28
    self._pill(d, 868 - hp_w, top + (7 if compact else 9), hdr_pill, pal["accent_soft"], pal["accent"], pal["accent"], size=hp_sz, pad_x=14, pad_y=4, min_h=38 if compact else 42)

    # 5 Big SCC Setting vs Actual rows
    stop_act = f"실제 {st.last_stop_dist_m:.1f}m" if st.last_stop_dist_m is not None else "정차 대기"
    gap_act = f"실제 {st.time_gap_s:.1f}s" if st.time_gap_s is not None else f"{st.gap_bars}단 대기"
    crv_act = f"목표 {st.curve_kph:.0f} km/h" if st.curve_kph > 0 else "직진/대기"
    rows = (
      (f"설정 {scc.get('stopDistance', 5.0):.1f}m", stop_act, pal["green"], pal["green_soft"]),
      (f"배율 {scc.get('followDistanceFactor', 1.0):.2f}x", gap_act, pal["green"], pal["green_soft"]),
      (f"{scc.get('stoppingDecelRate', 0.8):.2f} m/s³", f"직전저크 {st.pre_stop_jerk:.1f}", pal["green"], pal["green_soft"]),
      (f"민감도 {scc.get('curveSpeedFactor', 1.0):.2f}x", crv_act, pal["accent"], pal["accent_soft"]),
      (f"{scc.get('longActuatorDelay', 0.35):.2f}s / {scc.get('comportBrake', 2.6):.2f}", f"오차 {abs(st.a_target - st.a_ego):.2f}", pal["green"], pal["green_soft"]),
    )
    row_y0 = top + (50 if compact else 60)
    row_step = 56 if compact else 65
    row_h = 50 if compact else 58
    sv_sz = 24 if compact else 28
    av_sz = 21 if compact else 24
    p_h = 38 if compact else 44
    for idx, (sv, av, ac, abg) in enumerate(rows):
      ry = row_y0 + idx * row_step
      cy = ry + row_h // 2
      self._text(d, (268, cy), sv, fill=pal["text"], size=sv_sz, bold=True, anchor="lm")
      fo_av, _ = self._smart_font(av, av_sz, bold=True)
      av_w = d.textbbox((0, 0), av, font=fo_av)[2] + 32
      self._pill(d, 854 - av_w, cy - p_h // 2, av, abg, ac, ac, size=av_sz, pad_x=16, pad_y=4, min_h=p_h)

    # Bottom web change / FSD v3 Punch & Gap-Seek strip on Left Panel
    has_recent = now < st.recent_change_until_mono and st.recent_change_text
    p3_punch = bool(st.atc_overtake_accel_cap >= 0.5 and st.atc_overtake_stage in ("changing_left", "passing"))
    p3_gap = bool(st.atc_gap_seek_mode in ("yield", "advance") and abs(st.atc_gap_seek_offset_kph) >= 1.0)
    if has_recent:
      chg_txt = st.recent_change_text.replace("최근 웹 변경: ", "웹 변경: ").replace(" (즉시 반영)", "")
      b_bg, b_bd, b_fg = pal["accent_soft"], pal["accent"], pal["accent"]
    elif p3_punch:
      chg_txt = f"추월 펀치 상한 {st.atc_overtake_accel_cap:.2f} m/s² 활성 · 즉시 응답"
      b_bg, b_bd, b_fg = pal["amber_soft"], pal["amber"], pal["amber"]
    elif p3_gap:
      chg_txt = f"갭 시킹 {int(round(st.atc_gap_seek_offset_kph)):+d} km/h 정렬 중"
      b_bg, b_bd, b_fg = pal["accent_soft"], pal["accent"], pal["accent"]
    else:
      chg_txt = "웹 슬라이더 조절 시 6초간 변경값 하이라이트 · 즉시 응답"
      b_bg, b_bd, b_fg = pal["card2"], pal["border"], pal["sub"]
    b_y0 = bot - 54
    d.rounded_rectangle((32, b_y0, 868, bot - 10), radius=11, fill=b_bg, outline=b_bd, width=1)
    self._text(d, (48, (b_y0 + bot - 10) // 2), chg_txt[:46], fill=b_fg, size=19 if compact else 21, bold=True, anchor="lm")

    # Right panel header badges (+ live planSource pill!)
    b_sz = 20 if compact else 23
    b_h = 38 if compact else 42
    jerk_val = abs(st.hold_jerk if holding else st.jerk_ms3)
    if p3_punch:
      src_pill = ("소스 PUNCH", pal["amber_soft"], pal["amber"], pal["amber"])
    elif st.cutin_active:
      src_pill = ("소스 CUT-IN", pal["amber_soft"], pal["amber"], pal["amber"])
    elif st.long_plan_source:
      src_u = st.long_plan_source.upper()[:6]
      src_c = pal["green"] if src_u == "E2E" else pal["accent"]
      src_bg = pal["green_soft"] if src_u == "E2E" else pal["accent_soft"]
      src_pill = (f"소스 {src_u}", src_bg, src_c, src_c)
    else:
      src_pill = (f"EV4 · {st.max_temp_c:.0f}°C", pal["card2"], pal["sub"], pal["border"])
    pills_r = [
      src_pill,
      (f"저크 {jerk_val:.1f} m/s³", pal["accent_soft"], pal["accent"], pal["accent"]),
      (f"추종 {st.long_match_pct()}%", pal["green_soft"], pal["green"], pal["green"]),
    ]
    rx_cur = 1886
    for ptxt, pbg, pfg, pbd in pills_r:
      fo_p, _ = self._smart_font(ptxt, b_sz, bold=True)
      pw = d.textbbox((0, 0), ptxt, font=fo_p)[2] + 28
      rx_cur -= pw
      self._pill(d, rx_cur, top + (7 if compact else 9), ptxt, pbg, pfg, pbd, size=b_sz, pad_x=14, pad_y=4, min_h=b_h)
      rx_cur -= 10

    # Giant Full-Height Accel/Decel Waveform (splits cleanly beside EV4 Chassis CAN Telemetry dock when live!)
    c_y0 = top + (50 if compact else 60)
    c_y1 = bot - 66
    show_chassis = bool(st.chassis_available)
    chart_x1 = 1434 if show_chassis else 1886
    self._draw_big_trace_chart(
      d, (920, c_y0, chart_x1, c_y1),
      list(st.trace_a_target), list(st.trace_a_ego), None,
      pal, scale_min=2.0, unit=" m/s²",
      legend_des=f"목표 ({st.a_target:+.2f})" if show_chassis else f"목표 aTarget ({st.a_target:+.2f})",
      legend_act=f"실제 ({st.a_ego:+.2f})" if show_chassis else f"실제 aEgo ({st.a_ego:+.2f})",
      top_tag="가속 (+)", bot_tag="감속 (-)",
    )
    if show_chassis:
      px0, py0, px1, py1 = 1446, c_y0 + 18, 1882, c_y1 - 4
      card_bg = "#0A1222" if theme == "dark" else "#F8FAFC"
      card_bd = "#38BDF8" if theme == "dark" else "#0284C7"
      d.rounded_rectangle((px0, py0, px1, py1), radius=16, fill=card_bg, outline=card_bd, width=2)
      self._text(d, (px0 + 18, py0 + 25), "EV4 섀시 실측 (CAN)", fill=pal["accent"], size=19, bold=True, anchor="lm")
      hz_bg = "#0C2D48" if theme == "dark" else "#E0F2FE"
      d.rounded_rectangle((px1 - 92, py0 + 11, px1 - 14, py0 + 39), radius=10, fill=hz_bg, outline=card_bd, width=1)
      self._text(d, (px1 - 53, py0 + 25), "100 Hz", fill=pal["accent"], size=15, bold=True, anchor="mm", prefer_mono=True)

      # 1) 2D G-Force Ball (0x04A IMU_01)
      gcx, gcy, gr = px0 + 84, py0 + 128, 58
      g_ring_bg = "#0F172A" if theme == "dark" else "#FFFFFF"
      g_ring_bd = "#334155" if theme == "dark" else "#CBD5E1"
      d.ellipse((gcx - gr, gcy - gr, gcx + gr, gcy + gr), fill=g_ring_bg, outline=g_ring_bd, width=2)
      d.ellipse((gcx - gr // 2, gcy - gr // 2, gcx + gr // 2, gcy + gr // 2), outline=pal["border"], width=1)
      d.line((gcx - gr, gcy, gcx + gr, gcy), fill=g_ring_bd, width=1)
      d.line((gcx, gcy - gr, gcx, gcy + gr), fill=g_ring_bd, width=1)
      lat_g_c = max(-0.6, min(0.6, _finite(st.chassis_lat_g, 0.0)))
      lng_g_c = max(-0.6, min(0.6, _finite(st.chassis_long_g, 0.0)))
      gx = gcx + int((lat_g_c / 0.6) * (gr - 8))
      gy = gcy - int((lng_g_c / 0.6) * (gr - 8))
      d.line((gcx, gcy, gx, gy), fill=pal["accent"], width=3)
      d.ellipse((gx - 8, gy - 8, gx + 8, gy + 8), fill=pal["green"], outline="#FFFFFF", width=2)
      self._text(d, (gcx, gcy + gr + 18), "0x04A G-포스", fill=pal["sub"], size=15, bold=True, anchor="mm")

      # 2) Right column: Lat/Long G + Brake Pressure (0x060) + 4-Wheel Axle Slip (0x0A0)
      rx = px0 + 164
      self._text(d, (rx, py0 + 68), f"횡G {st.chassis_lat_g:+.2f} · 종G {st.chassis_long_g:+.2f}", fill=pal["text"], size=18, bold=True, anchor="lm")

      brk_bar = max(0.0, _finite(st.chassis_brake_bar, 0.0))
      self._text(d, (rx, py0 + 104), "브레이크 (0x060)", fill=pal["sub"], size=15, bold=True, anchor="lm")
      self._text(d, (px1 - 16, py0 + 104), f"{brk_bar:.1f} bar", fill=pal["red"] if brk_bar >= 5.0 else pal["text"], size=19, bold=True, anchor="rm")
      bx0, by0, bx1, by1 = rx, py0 + 123, px1 - 16, py0 + 141
      d.rounded_rectangle((bx0, by0, bx1, by1), radius=9, fill=pal["track"])
      fill_w = int((bx1 - bx0) * max(0.0, min(1.0, brk_bar / 50.0)))
      if fill_w > 4:
        d.rounded_rectangle((bx0, by0, bx0 + fill_w, by1), radius=9, fill=pal["red"])

      slip_on = bool(st.chassis_slip_active)
      s_bg = ("#3F1219" if theme == "dark" else "#FEE2E2") if slip_on else ("#0D2E26" if theme == "dark" else "#D1FAE5")
      s_bd = pal["red"] if slip_on else pal["green"]
      s_fg = "#FDA4AF" if (slip_on and theme == "dark") else (pal["red"] if slip_on else ("#34D399" if theme == "dark" else pal["green"]))
      d.rounded_rectangle((rx, py0 + 160, px1 - 16, py0 + 218), radius=12, fill=s_bg, outline=s_bd, width=1)
      self._text(d, (rx + 12, py0 + 178), "4륜 슬립 (0x0A0)", fill=pal["sub"], size=14, bold=True, anchor="lm")
      s_txt = f"슬립 주의! ({st.chassis_axle_slip_pct:.1f}%)" if slip_on else f"편차 {st.chassis_axle_slip_pct:.1f}% · 정상"
      self._text(d, (rx + 12, py0 + 202), s_txt, fill=s_fg, size=17, bold=True, anchor="lm")

      self._text(d, (px0 + 18, py1 - 17), "피크 G·제동압·슬립 주행리포트 자동기록", fill=pal["muted"], size=14, bold=False, anchor="lm")

    # Bottom footer strip on Right Panel
    foot_cy = bot - 32
    lead_v = f"선행 {st.lead_v_kph:.0f} km/h" if st.lead_present else "전방 여유"
    self._text(d, (938, foot_cy), f"3/6 · 종방향(SCC) · GAP {st.gap_bars}단 · {lead_v}", fill=pal["sub"], size=19 if compact else 21, bold=True, anchor="lm")
    return im

  def _draw_big_trace_chart(
    self,
    d: ImageDraw.ImageDraw,
    box: tuple[int, int, int, int],
    des_vals: list[float],
    act_vals: list[float],
    ovr_flags: list[bool] | None,
    pal: dict[str, str],
    *,
    scale_min: float,
    unit: str,
    legend_des: str,
    legend_act: str,
    show_override_legend: bool = False,
    top_tag: str = "",
    bot_tag: str = "",
  ) -> None:
    x0, y0, x1, y1 = box
    # Top inline legend inside giant chart
    ly = y0 + 22
    lx = x0 + 22
    d.ellipse((lx, ly - 6, lx + 12, ly + 6), fill=pal["accent"])
    self._text(d, (lx + 20, ly), legend_des, fill=pal["accent"], size=21, bold=True, anchor="lm")
    fo_ld, _ = self._smart_font(legend_des, 21, bold=True)
    lx2 = lx + 20 + d.textbbox((0, 0), legend_des, font=fo_ld)[2] + 24
    d.ellipse((lx2, ly - 6, lx2 + 12, ly + 6), fill=pal["green"])
    self._text(d, (lx2 + 20, ly), legend_act, fill=pal["green"], size=21, bold=True, anchor="lm")
    if show_override_legend:
      fo_la, _ = self._smart_font(legend_act, 21, bold=True)
      lx3 = lx2 + 20 + d.textbbox((0, 0), legend_act, font=fo_la)[2] + 24
      d.rounded_rectangle((lx3, ly - 7, lx3 + 14, ly + 7), radius=3, fill=pal["amber_soft"], outline=pal["amber"], width=2)
      self._text(d, (lx3 + 22, ly), "핸들 개입", fill=pal["amber"], size=20, bold=True, anchor="lm")

    if top_tag:
      self._text(d, (x1 - 18, ly), top_tag, fill=pal["green"], size=19, bold=True, anchor="rm")
    if bot_tag:
      self._text(d, (x1 - 18, y1 - 20), bot_tag, fill=pal["amber"], size=19, bold=True, anchor="rm")

    n = min(len(des_vals), len(act_vals))
    span = max([scale_min] + [abs(v) for v in des_vals] + [abs(v) for v in act_vals])
    # Nice rounded axis tick value
    if scale_min >= 10.0:
      span = max(scale_min, math.ceil(span / 5.0) * 5.0)
      fmt_pos, fmt_zero, fmt_neg = f"+{span:.0f}{unit}", f"0{unit}", f"-{span:.0f}{unit}"
    else:
      span = max(scale_min, math.ceil(span * 2.0) / 2.0)
      fmt_pos, fmt_zero, fmt_neg = f"+{span:.1f}", "0.0", f"-{span:.1f}"

    plot_x0 = x0 + 82
    plot_x1 = x1 - 18
    y_top = y0 + (y1 - y0) * 0.24
    mid_y = y0 + (y1 - y0) * 0.54
    y_bot = y0 + (y1 - y0) * 0.84
    amp = (y_bot - y_top) * 0.5

    # Y-axis scale labels
    self._text(d, (plot_x0 - 10, y_top), fmt_pos, fill=pal["muted"], size=18, bold=True, anchor="rm", prefer_mono=True)
    self._text(d, (plot_x0 - 10, mid_y), fmt_zero, fill=pal["sub"], size=18, bold=True, anchor="rm", prefer_mono=True)
    self._text(d, (plot_x0 - 10, y_bot), fmt_neg, fill=pal["muted"], size=18, bold=True, anchor="rm", prefer_mono=True)

    if n < 2:
      self._text(d, ((plot_x0 + plot_x1) // 2, int(mid_y)), "주행 데이터 수신 대기 중...", fill=pal["muted"], size=25, bold=True, anchor="mm")
      return

    # Contiguous driver override amber band
    if ovr_flags:
      in_seg = False
      seg_start = 0
      for i in range(n + 1):
        flag = (i < n and i < len(ovr_flags) and ovr_flags[i])
        if flag and not in_seg:
          in_seg = True
          seg_start = i
        elif not flag and in_seg:
          in_seg = False
          sx0 = plot_x0 + (plot_x1 - plot_x0) * seg_start / (n - 1)
          sx1 = plot_x0 + (plot_x1 - plot_x0) * (i - 1) / (n - 1)
          sx1 = max(sx1, sx0 + 44)
          d.rounded_rectangle((sx0, y0 + 46, sx1, y1 - 12), radius=8, fill=pal["amber_soft"], outline=pal["amber"], width=2)
          if (sx1 - sx0) >= 64:
            self._text(d, ((sx0 + sx1) / 2.0, y0 + 68), "핸들 개입", fill=pal["amber"], size=20, bold=True, anchor="mm")

    pts_d, pts_a = [], []
    for i in range(n):
      px = plot_x0 + (plot_x1 - plot_x0) * i / (n - 1)
      pts_d.append((px, mid_y - (des_vals[i] / span) * amp))
      pts_a.append((px, mid_y - (act_vals[i] / span) * amp))
    d.line(pts_d, fill=pal["accent"], width=5, joint="curve")
    d.line(pts_a, fill=pal["green"], width=5, joint="curve")

  # ------------------------------------------------------------------
  # PAGE 4: Live Drive Report & AI Tuning Diagnostics (Large Font)
  # ------------------------------------------------------------------
  def _render_page4_report(
    self,
    st: HudTelemetryState,
    pal: dict[str, str],
    theme: str,
    summary_data: dict[str, Any] | None,
    *,
    compact: bool = False,
  ) -> Image.Image:
    im = self._cached_base("p4_c" if compact else "p4", theme, lambda p, th: self._build_p4_report_base(p, th, compact=compact))
    d = ImageDraw.Draw(im)

    top = 60 if compact else 10
    bot = 454

    rep = summary_data or {}
    meta = rep.get("meta") if isinstance(rep.get("meta"), dict) else {}
    lat = rep.get("lateral") if isinstance(rep.get("lateral"), dict) else {}
    lon = rep.get("longitudinal") if isinstance(rep.get("longitudinal"), dict) else {}
    hw = rep.get("hardware") if isinstance(rep.get("hardware"), dict) else {}
    stops_obj = lon.get("stops") if isinstance(lon.get("stops"), dict) else {}
    bands = lat.get("bands") if isinstance(lat.get("bands"), dict) else {}
    diags = rep.get("diagnostics") if isinstance(rep.get("diagnostics"), list) else []

    dur_s = int(round(_finite(meta.get("duration_s", 0.0), 0.0)))
    dur_str = f"{dur_s // 60}분 {dur_s % 60:02d}초" if dur_s >= 60 else f"{dur_s}초"
    dist_km = _finite(meta.get("distance_km", 0.0), 0.0)
    eng_pct = int(round(_finite(meta.get("engaged_ratio", 0.0), 0.0) * 100.0))
    ovr_cnt = (
      int(lat.get("driver_steer_overrides", 0) or 0)
      + int(lon.get("driver_brake_interventions", 0) or 0)
      + int(lon.get("driver_gas_interventions", 0) or 0)
    )

    self._text(
      d, (32, top + 45),
      f"{meta.get('car') or st.car_name} · {'주행 중 누적' if rep.get('live') else '최근 저장 요약'}",
      fill=pal["sub"], size=18, bold=True,
    )

    kpis = (
      (dur_str, f"최고 {_finite(meta.get('max_speed_kph', st.v_kph)):.0f} km/h", pal["text"]),
      (f"{dist_km:.1f} km", f"정차 {int(stops_obj.get('count', 0) or 0)}회", pal["accent"]),
      (f"{eng_pct}%", f"조향 {int(round(_finite(meta.get('lat_active_ratio', 0))*100))}%", pal["green"]),
      (f"{ovr_cnt}회", f"핸들 {int(lat.get('driver_steer_overrides', 0) or 0)} · 브레이크 {int(lon.get('driver_brake_interventions', 0) or 0)}", pal["amber"]),
    )
    kpi_y0 = top + (74 if compact else 82)
    kpi_h = 144 if compact else 166
    kpi_gap = 12 if compact else 16
    for idx, (v, sub, col) in enumerate(kpis):
      kx = 30 + (idx % 2) * 268
      ky = kpi_y0 + (idx // 2) * (kpi_h + kpi_gap)
      self._text(d, (kx + 16, ky + int(kpi_h * 0.52)), v, fill=col, size=36 if compact else 42, bold=True, anchor="lm")
      self._text(d, (kx + 16, ky + kpi_h - 22), sub, fill=pal["muted"], size=16 if compact else 18, bold=True, anchor="lm")

    # Speed band table (larger dashboard-readable text)
    tbl_y0 = top + (88 if compact else 98)
    row_step = 66 if compact else 78
    row_h = 56 if compact else 64
    for idx, (bk, lbl) in enumerate((("low_0_30", "저속 (0~30)"), ("mid_30_60", "중속 (30~60)"), ("high_60_plus", "고속 (60+)"))):
      b = bands.get(bk) if isinstance(bands.get(bk), dict) else {}
      ry = tbl_y0 + idx * row_step
      cy = ry + row_h // 2
      osc = _finite(b.get("osc_per_min", 0.0), 0.0)
      t_sec = int(round(_finite(b.get("time_s", 0.0), 0.0)))
      t_txt = f"{t_sec // 60}분 {t_sec % 60:02d}초" if t_sec >= 60 else f"{t_sec}초"
      warn = osc >= 18.0 and t_sec >= 10
      d.rounded_rectangle((606, ry, 1256, ry + row_h), radius=12, fill=pal["amber_soft"] if warn else pal["card2"], outline=pal["amber"] if warn else pal["border"], width=1)
      self._text(d, (620, cy), lbl, fill=pal["text"], size=19 if compact else 21, bold=True, anchor="lm")
      self._text(d, (774, cy), t_txt, fill=pal["sub"], size=18 if compact else 19, bold=True, anchor="lm")
      self._text(d, (926, cy), f"{_finite(b.get('angle_err_rms_deg', 0.0)):.2f}°", fill=pal["text"], size=19 if compact else 21, bold=True, anchor="mm", prefer_mono=True)
      self._text(d, (1046, cy), f"{_finite(b.get('angle_err_mean_deg', 0.0)):+.2f}°", fill=pal["text"], size=19 if compact else 21, bold=True, anchor="mm", prefer_mono=True)
      self._pill(
        d, 1130, cy - 18, f"{osc:.0f}/분",
        pal["amber"] if warn else pal["green_soft"],
        "#0B101A" if warn else pal["green"],
        None if warn else pal["green"], size=17 if compact else 19, pad_x=14, pad_y=3, min_h=36,
      )

    # Bottom radar, FSD v3 lane-change telemetry & hardware strip
    hw_y0 = bot - (86 if compact else 92)
    radar_pct = int(round(_finite(lon.get("lead_radar_ratio", 0.0), 0.0) * 100.0))
    fsd_s = rep.get("fsd_lc") if isinstance(rep.get("fsd_lc"), dict) else (st.fsd_stats if isinstance(st.fsd_stats, dict) else {})
    if fsd_s and any(int(fsd_s.get(k, 0) or 0) > 0 for k in ("completed", "aborted", "pass_through", "manual_return")):
      lc_comp = int(fsd_s.get("completed", 0) or 0)
      lc_abrt = int(fsd_s.get("aborted", 0) or 0)
      lc_pt = int(fsd_s.get("pass_through", 0) or 0)
      lc_mr = int(fsd_s.get("manual_return", 0) or 0)
      self._text(
        d, (622, hw_y0 + 22),
        f"FSD v3 자동변경: 완료 {lc_comp} · 취소 {lc_abrt} · 패스스루 {lc_pt} · 수동복귀 {lc_mr}",
        fill=pal["green"] if lc_mr == 0 else pal["amber"], size=18 if compact else 20, bold=True, anchor="lm",
      )
      self._text(
        d, (622, hw_y0 + 55),
        f"레이더 {radar_pct}% · 콤마4 {_finite(hw.get('max_temp_c', st.max_temp_c)):.0f}°C · CPU {_finite(hw.get('avg_cpu_pct', 0.0)):.0f}% · 메모리 {_finite(hw.get('max_mem_pct', 0.0)):.0f}%",
        fill=pal["sub"], size=16 if compact else 18, bold=True, anchor="lm",
      )
    else:
      self._text(
        d, (622, hw_y0 + 22),
        f"레이더 매칭 {radar_pct}% · 급감속 {int(lon.get('hard_brake_count', 0) or 0)}회 · 경고 {int(meta.get('fault_count', 0) or 0)}건",
        fill=pal["accent"], size=19 if compact else 21, bold=True, anchor="lm",
      )
      self._text(
        d, (622, hw_y0 + 55),
        f"콤마4 {_finite(hw.get('max_temp_c', st.max_temp_c)):.0f}°C · CPU {_finite(hw.get('avg_cpu_pct', 0.0)):.0f}% · 메모리 {_finite(hw.get('max_mem_pct', 0.0)):.0f}%",
        fill=pal["sub"], size=17 if compact else 18, bold=True, anchor="lm",
      )

    # Right column: AI Diagnostics (large readable cards)
    cards: list[tuple[str, str, str]] = []
    for hint in diags[:3]:
      parts = str(hint).split("->", 1)
      t1 = parts[0].strip()[:30]
      t2 = ("→ " + parts[1].strip()[:32]) if len(parts) > 1 else ""
      cards.append(("warn", t1, t2))
    if len(cards) < 3:
      bias = st.straight_bias_deg()
      if abs(bias) < 0.5:
        cards.append(("ok", f"직진 조향 편향 안정 ({bias:+.2f}°)", "→ cameraYawTrimDeg 현재값 유지"))
    if len(cards) < 3:
      pj = st.pre_stop_jerk
      if pj < 2.2:
        cards.append(("ok", f"정차 저크 안정 ({pj:.1f} m/s³)", "→ stoppingDecelRate 유지"))
    if not cards:
      cards.append(("ok", "주행 품질 양호 (이상 없음)", "→ 진동·편향·정차 저크 모두 안정"))

    card_y0 = top + (54 if compact else 60)
    card_step = 90 if compact else 104
    card_h = 80 if compact else 92
    for idx, (kind, t1, t2) in enumerate(cards[:3]):
      hy = card_y0 + idx * card_step
      is_w = kind == "warn"
      c_bg = pal["amber_soft"] if is_w else pal["green_soft"]
      c_bd = pal["amber"] if is_w else pal["green"]
      d.rounded_rectangle((1304, hy, 1890, hy + card_h), radius=12, fill=c_bg, outline=c_bd, width=1)
      self._text(d, (1320, hy + (26 if t2 else card_h // 2)), t1, fill=c_bd, size=20 if compact else 22, bold=True, anchor="lm")
      if t2:
        self._text(d, (1320, hy + card_h - 24), t2, fill=pal["text"], size=18 if compact else 19, bold=True, anchor="lm")
    return im

  # ------------------------------------------------------------------
  # PAGE 5: Dedicated Kia EV4 HV Battery BMS + 93-Cell + 30s kW Page
  # ------------------------------------------------------------------
  def _render_page5_battery(
    self,
    st: HudTelemetryState,
    pal: dict[str, str],
    theme: str,
    *,
    compact: bool = False,
  ) -> Image.Image:
    im = self._cached_base("p5b_c" if compact else "p5b", theme, lambda p, th: self._build_p5_battery_base(p, th, compact=compact))
    d = ImageDraw.Draw(im)
    top = 60 if compact else 10
    bot = 454

    # SOH Health Pill Badge in Left Panel Top-Right (x <= 602)
    if st.batt_soh_pct is not None:
      soh_v = float(st.batt_soh_pct)
      soh_col = pal["green"] if soh_v >= 95.0 else (pal["amber"] if soh_v >= 85.0 else pal["red"])
      soh_bg = pal["green_soft"] if soh_v >= 95.0 else (pal["amber_soft"] if soh_v >= 85.0 else pal["red_soft"])
      soh_txt = f"SOH {soh_v:.1f}%"
    else:
      soh_col, soh_bg = pal["muted"], pal["card2"]
      soh_txt = "SOH 주차조회" if st.batt_uds_status != "no_reply" else "SOH OBD대기"
    fo_soh, _ = self._smart_font(soh_txt, 20 if compact else 21, bold=True)
    soh_w = d.textbbox((0, 0), soh_txt, font=fo_soh)[2] + 22
    self._pill(d, 600 - soh_w, top + 8, soh_txt, soh_bg, soh_col, soh_col, size=20 if compact else 21, pad_x=11, pad_y=3, min_h=36)

    soc = st.batt_soc_pct
    if soc is not None:
      soc_c = max(0.0, min(100.0, float(soc)))
      s_col = pal["red"] if soc_c <= 15.0 else (pal["amber"] if soc_c < 30.0 else pal["green"])
      self._text(d, (32, top + (48 if compact else 50)), f"{soc_c:.1f}%", fill=s_col, size=56 if compact else 68, bold=True, prefer_mono=True)
      dte_txt = f"주행가능 {int(st.batt_dte_km)} km" if (st.batt_dte_km is not None and st.batt_dte_km > 0) else "주행거리 수신중"
      self._text(d, (336, top + (54 if compact else 58)), dte_txt, fill=pal["text"], size=25 if compact else 28, bold=True)
      sub_soc_parts = []
      if st.batt_chg_state == 1 and (st.batt_chg_power_kw is not None or st.batt_chg_remain_min is not None):
        chg_p = f"충전 {st.batt_chg_power_kw:.0f}kW" if st.batt_chg_power_kw is not None else "충전중"
        if st.batt_chg_remain_min is not None and st.batt_chg_remain_min > 0:
          chg_p += f" · 잔여 {int(st.batt_chg_remain_min)}분"
        sub_soc_parts.append(chg_p)
      else:
        if st.batt_bms_soc_pct is not None:
          sub_soc_parts.append(f"BMS {st.batt_bms_soc_pct:.1f}%")
        eff_live = st.batt_cluster_eff_km_kwh if (st.batt_cluster_eff_km_kwh is not None and st.batt_cluster_eff_km_kwh > 0.0) else st.batt_est_eff_km_per_kwh
        if eff_live is not None:
          sub_soc_parts.append(f"{eff_live:.1f} km/kWh")
      if sub_soc_parts:
        self._text(d, (336, top + (88 if compact else 98)), " · ".join(sub_soc_parts), fill=pal["green"] if st.batt_chg_state == 1 else pal["sub"], size=18 if compact else 19, bold=True, prefer_mono=True)

      bar_x0, bar_y0, bar_w, bar_h = 32, top + (126 if compact else 144), 564, 16
      d.rounded_rectangle((bar_x0, bar_y0, bar_x0 + bar_w, bar_y0 + bar_h), radius=8, fill=pal["track"])
      if st.batt_start_soc_pct is not None and st.batt_start_soc_pct > soc_c + 0.1:
        sw = max(8, int(round(bar_w * min(100.0, st.batt_start_soc_pct) / 100.0)))
        d.rounded_rectangle((bar_x0, bar_y0, bar_x0 + sw, bar_y0 + bar_h), radius=8, fill=pal["amber"])
      cw = max(8, int(round(bar_w * soc_c / 100.0)))
      d.rounded_rectangle((bar_x0, bar_y0, bar_x0 + cw, bar_y0 + bar_h), radius=8, fill=s_col)

      if st.batt_start_soc_pct is not None:
        dsoc = soc_c - st.batt_start_soc_pct
        rem_tag = f" · 잔여 {st.batt_remaining_kwh:.1f}kWh" if st.batt_remaining_kwh is not None else ""
        trip_s = f"주행 시작 {st.batt_start_soc_pct:.1f}% → {soc_c:.1f}% ({dsoc:+.1f}%){rem_tag}"
      elif st.batt_remaining_kwh is not None:
        trip_s = f"표시 SOC {soc_c:.1f}% · 잔여 {st.batt_remaining_kwh:.1f} / 81.4 kWh"
      else:
        trip_s = f"표시 SOC {soc_c:.1f}% · 가용 81.4 kWh"
      self._text(d, (32, bar_y0 + 25), trip_s, fill=pal["sub"], size=18 if compact else 21, bold=True)
    else:
      self._text(d, (315, top + (116 if compact else 130)), "EV4 BMS 데이터 수신 대기 중", fill=pal["muted"], size=26, bold=True, anchor="mm")

    tile_y0 = top + (194 if compact else 224)
    tile_h = (bot - 14 - tile_y0 - 12) // 2
    tile_w = 274
    v_str = f"{st.batt_pack_v:.1f}V" if st.batt_pack_v is not None else "--.-V"
    a_str = f"{st.batt_current_a:+.1f}A" if st.batt_current_a is not None else "--.-A"
    eff_val = st.batt_cluster_eff_km_kwh if (st.batt_cluster_eff_km_kwh is not None and st.batt_cluster_eff_km_kwh > 0.0) else st.batt_est_eff_km_per_kwh
    eff_str = f"{eff_val:.1f} km/kWh" if eff_val is not None else "--.- km/kWh"
    if st.batt_cell_temps_c:
      t0_f, t1_f = min(st.batt_cell_temps_c), max(st.batt_cell_temps_c)
      t_str = f"{t0_f:.1f}°C" if abs(t1_f - t0_f) < 0.05 else f"{t0_f:.1f}~{t1_f:.1f}°C"
    elif st.batt_temp_min_c is not None and st.batt_temp_max_c is not None:
      t0_i, t1_i = int(round(st.batt_temp_min_c)), int(round(st.batt_temp_max_c))
      t_str = f"{t0_i}°C" if t0_i == t1_i else f"{t0_i}~{t1_i}°C"
    elif st.batt_temp_c is not None:
      t_str = f"{st.batt_temp_c:.0f}°C"
    else:
      t_str = "--°C"
    mod_str = " ".join(f"{t}°" for t in st.batt_module_temps_c[:4]) if st.batt_module_temps_c else "모듈 대기"
    v12_str = f"{st.aux_12v:.2f}V" if (st.aux_12v is not None and st.aux_12v > 5.0) else "--.-V"
    v12_col = pal["green"] if (st.aux_12v is not None and st.aux_12v >= 12.6) else (pal["amber"] if st.aux_12v is not None else pal["muted"])

    if st.batt_motor_rpm is not None:
      rpm_v = int(st.batt_motor_rpm)
      pk_rpm = int(st.batt_peak_motor_rpm or 0)
      rpm_sub = f"모터 {rpm_v:,} RPM" + (f" (최고 {pk_rpm:,})" if pk_rpm > 0 else "")
    else:
      rpm_sub = "모터 RPM 대기"

    if st.batt_op_time_hr is not None:
      op_hr = float(st.batt_op_time_hr)
      op_days = int(op_hr // 24.0)
      op_val_s = f"{op_hr:,.1f}h ({op_days}일)" if op_days >= 1 else f"{op_hr:,.1f} 시간"
      op_col = pal["accent"]
    else:
      op_val_s = "주차 조회대기"
      op_col = pal["muted"]
    qc_s = f"{int(st.batt_quick_charge_count)}" if st.batt_quick_charge_count is not None else "--"
    nc_s = f"{int(st.batt_normal_charge_count)}" if st.batt_normal_charge_count is not None else "--"
    chg_cnt_sub = f"급속 {qc_s}회 · 완속 {nc_s}회"

    if st.batt_cum_chg_kwh is not None or st.batt_cum_dischg_kwh is not None:
      c_kwh = f"{int(round(st.batt_cum_chg_kwh)):,}" if st.batt_cum_chg_kwh is not None else "--"
      d_kwh = f"{int(round(st.batt_cum_dischg_kwh)):,}" if st.batt_cum_dischg_kwh is not None else "--"
      cum_val_s = f"충{c_kwh}/방{d_kwh}kWh"
      cum_col = pal["text"]
      cum_sub = f"12V {v12_str}" + (f" · {eff_str}" if eff_val is not None else "")
    elif st.batt_pack_throughput_kwh is not None:
      cum_val_s = f"12V {v12_str}"
      cum_col = v12_col
      cum_sub = f"누적 {int(round(st.batt_pack_throughput_kwh)):,}kWh" + (f" · {eff_str}" if eff_val is not None else "")
    else:
      cum_val_s = f"12V {v12_str}"
      cum_col = v12_col
      cum_sub = "누적 충·방전 주차조회대기"

    tile_vals = (
      (f"{v_str} · {a_str}", pal["text"], rpm_sub),
      (op_val_s, op_col, chg_cnt_sub),
      (t_str, pal["amber"] if (st.batt_temp_max_c or 0) >= 42 else pal["text"], f"M1~4: {mod_str}" if st.batt_module_temps_c else "모듈 대기"),
      (cum_val_s, cum_col, cum_sub),
    )
    for idx, (val_s, v_col, sub_s) in enumerate(tile_vals):
      tx = 32 + (idx % 2) * (tile_w + 16)
      ty = tile_y0 + (idx // 2) * (tile_h + 12)
      vsz = (
        ((18 if compact else 19) if len(val_s) >= 17 else (20 if compact else 22))
        if idx in (1, 3) else ((24 if compact else 26) if idx == 0 else (25 if compact else 28))
      )
      self._text(d, (tx + 14, ty + int(tile_h * 0.56)), val_s, fill=v_col, size=vsz, bold=True, anchor="lm", prefer_mono=(idx != 1 or st.batt_op_time_hr is not None))
      if sub_s:
        sub_sz = (14 if compact else 15) if idx in (0, 2, 3) else (15 if compact else 16)
        self._text(d, (tx + 14, ty + tile_h - 14), sub_s, fill=pal["accent"] if (idx == 0 and st.batt_motor_rpm is not None) else pal["sub"], size=sub_sz, anchor="lm", prefer_mono=(idx == 0))

    # Middle panel: Live kW + 30s waveform
    if st.batt_power_kw is not None:
      kw = float(st.batt_power_kw)
      is_regen = kw < -0.5
      p_col = pal["green"] if is_regen else (pal["amber"] if kw >= 40.0 else pal["accent"])
      p_bg = pal["green_soft"] if is_regen else (pal["amber_soft"] if kw >= 40.0 else pal["accent_soft"])
      p_txt = f"{kw:+.1f} kW {'회생' if is_regen else '방전'}"
    else:
      p_col, p_bg, p_txt = pal["muted"], pal["card2"], "--.- kW"
    fo_p, _ = self._smart_font(p_txt, 25, bold=True)
    pw = d.textbbox((0, 0), p_txt, font=fo_p)[2] + 28
    self._pill(d, 1340 - pw, top + 8, p_txt, p_bg, p_col, p_col, size=25, pad_x=14, pad_y=4, min_h=42)

    pk_d = f"+{st.batt_peak_discharge_kw:.1f}" if st.batt_peak_discharge_kw is not None else "--"
    pk_r = f"-{st.batt_peak_regen_kw:.1f}" if st.batt_peak_regen_kw is not None else "--"
    self._text(
      d, (650, top + (60 if compact else 68)),
      f"최대 방전 {pk_d} kW  ·  최대 회생 {pk_r} kW",
      fill=pal["sub"], size=19 if compact else 22, bold=True, prefer_mono=True,
    )

    c_y0 = top + (98 if compact else 112)
    c_y1 = bot - 58
    plot_x0, plot_x1 = 720, 1326
    y_top = c_y0 + (c_y1 - c_y0) * 0.20
    mid_y = c_y0 + (c_y1 - c_y0) * 0.50
    y_bot = c_y0 + (c_y1 - c_y0) * 0.80
    amp = (y_bot - y_top) * 0.5
    vals = list(st.trace_batt_kw)
    span = max([30.0] + [abs(v) for v in vals])
    span = max(30.0, math.ceil(span / 10.0) * 10.0)
    self._text(d, (plot_x0 - 8, y_top), f"+{span:.0f}", fill=pal["muted"], size=17, bold=True, anchor="rm", prefer_mono=True)
    self._text(d, (plot_x0 - 8, mid_y), "0kW", fill=pal["sub"], size=17, bold=True, anchor="rm", prefer_mono=True)
    self._text(d, (plot_x0 - 8, y_bot), f"-{span:.0f}", fill=pal["muted"], size=17, bold=True, anchor="rm", prefer_mono=True)
    if len(vals) >= 2:
      n_pts = len(vals)
      pts = [
        (
          plot_x0 + (plot_x1 - plot_x0) * i / (n_pts - 1),
          mid_y - max(-1.05, min(1.05, v / span)) * amp,
          v,
        )
        for i, v in enumerate(vals)
      ]
      for i in range(1, n_pts):
        x_a, y_a, v_a = pts[i - 1]
        x_b, y_b, v_b = pts[i]
        v_mid = (v_a + v_b) * 0.5
        seg_col = pal["green"] if v_mid < -0.5 else (pal["amber"] if v_mid >= 40.0 else pal["accent"])
        d.line((x_a, y_a, x_b, y_b), fill=seg_col, width=4)
    else:
      self._text(d, ((plot_x0 + plot_x1) // 2, int(mid_y)), "전력 파형 수집 중...", fill=pal["muted"], size=22, bold=True, anchor="mm")

    self._text(
      d, (666, bot - 30),
      f"누적 방전 {st.batt_kwh_discharged:.2f} kWh · 회생 {st.batt_kwh_regen:.2f} kWh",
      fill=pal["sub"], size=19 if compact else 21, bold=True, anchor="lm", prefer_mono=True,
    )

    # Right panel: 93-cell voltage balance & delta mV
    c_min, c_max, c_diff = st.batt_cell_min_mv, st.batt_cell_max_mv, st.batt_cell_diff_mv
    diff_col = pal["green"] if c_diff < 20 else (pal["amber"] if c_diff <= 40 else pal["red"])
    diff_bg = pal["green_soft"] if c_diff < 20 else (pal["amber_soft"] if c_diff <= 40 else pal["red_soft"])
    diff_txt = f"편차 {c_diff} mV" if (c_max > 0 and c_min > 0) else "편차 대기"
    fo_df, _ = self._smart_font(diff_txt, 22, bold=True)
    dw = d.textbbox((0, 0), diff_txt, font=fo_df)[2] + 24
    self._pill(d, 1886 - dw, top + 8, diff_txt, diff_bg, diff_col, diff_col, size=22, pad_x=12, pad_y=3, min_h=38)

    if c_max > 0 and c_min > 0:
      self._text(
        d, (1394, top + (64 if compact else 72)),
        f"최고 {c_max / 1000.0:.3f}V  ·  최저 {c_min / 1000.0:.3f}V",
        fill=pal["text"], size=23 if compact else 26, bold=True, prefer_mono=True,
      )
    else:
      self._text(d, (1394, top + (64 if compact else 72)), "최고/최저 셀 전압 대기중", fill=pal["muted"], size=23, bold=True)

    cb_y0 = top + (116 if compact else 128)
    cb_y1 = bot - 58
    cells = [int(v) for v in st.batt_cells_mv[:EV4_CELL_COUNT]]
    pop_vals = [v for v in cells if v > 0]
    if pop_vals:
      v_lo = min(pop_vals)
      v_hi = max(pop_vals)
      base_mv = max(2500, v_lo - 25)
      span_mv = max(50, (v_hi - base_mv) + 15)
      gx0, gy1 = 1408, cb_y1 - 14
      gh = max(40, cb_y1 - cb_y0 - 28)
      for idx, mv in enumerate(cells):
        bx0 = gx0 + idx * 5
        if mv <= 0:
          d.rectangle((bx0, gy1 - 3, bx0 + 3, gy1), fill=pal["track"])
          continue
        frac = max(0.06, min(1.0, (mv - base_mv) / span_mv))
        bh = int(round(gh * frac))
        bcol = pal["accent"] if mv == v_hi else (pal["amber"] if mv == v_lo else pal["green"])
        d.rectangle((bx0, gy1 - bh, bx0 + 3, gy1), fill=bcol)
      cell_lbl = f"샘플 {len(pop_vals)}/{EV4_CELL_COUNT}셀 (0x215)" if len(pop_vals) == 52 else f"수신 {len(pop_vals)}/{EV4_CELL_COUNT}셀"
      self._text(d, (1408, cb_y0 + 12), cell_lbl, fill=pal["sub"], size=18, bold=True)
    else:
      self._text(d, (1640, (cb_y0 + cb_y1) // 2), "93셀 개별 전압 프레임(0x215) 수신 대기 중", fill=pal["muted"], size=21, bold=True, anchor="mm")

    obd_tag = f" · OBD({st.batt_obd_source.upper()})" if st.batt_obd_source else ""
    p5_foot = (
      f"5/6 · EV4 BMS{obd_tag} · SOH {st.batt_soh_pct:.1f}%"
      if st.batt_soh_pct is not None else f"5/6 · EV4 BMS{obd_tag}"
    )
    self._text(d, (1410, bot - 30), p5_foot, fill=pal["sub"], size=19 if compact else 21, bold=True, anchor="lm")
    return im

  # ------------------------------------------------------------------
  # PAGE 6: Detailed Per-Cell Voltage Matrix & 4-Module Bank Diagnostics
  # ------------------------------------------------------------------
  def _render_page6_cells(
    self,
    st: HudTelemetryState,
    pal: dict[str, str],
    theme: str,
    *,
    compact: bool = False,
  ) -> Image.Image:
    cells_t = tuple(int(v) for v in st.batt_cells_mv[:EV4_CELL_COUNT])
    if len(cells_t) < EV4_CELL_COUNT:
      cells_t = cells_t + (0,) * (EV4_CELL_COUNT - len(cells_t))
    mod_temps_t = tuple(int(round(t)) for t in st.batt_module_temps_c[:4])
    pack_v_k = round(float(st.batt_pack_v), 1) if st.batt_pack_v is not None else None
    soc_k = round(float(st.batt_soc_pct), 1) if st.batt_soc_pct is not None else None
    soh_k = round(float(st.batt_soh_pct), 1) if st.batt_soh_pct is not None else None
    cache_key = (
      theme,
      compact,
      cells_t,
      int(st.batt_cell_min_mv),
      int(st.batt_cell_max_mv),
      int(st.batt_cell_diff_mv),
      pack_v_k,
      soc_k,
      soh_k,
      mod_temps_t,
    )
    if self._p6_frame_cache is not None and self._p6_frame_cache[0] == cache_key:
      return self._p6_frame_cache[1].copy()

    passive_banks = (("M1", 0, 13), ("M2", 26, 39), ("M3", 52, 65), ("M4", 78, 91))
    full_banks = (("M1", 0, 24), ("M2", 24, 48), ("M3", 48, 72), ("M4", 72, 93))
    passive_idx = {i for _, s, e in passive_banks for i in range(s, e)}

    pop_pairs = [(i, mv) for i, mv in enumerate(cells_t) if mv > 0]
    use_4bank = (not pop_pairs) or all(i in passive_idx for i, _ in pop_pairs)
    banks = passive_banks if use_4bank else full_banks
    grid_mode = "wait" if not pop_pairs else ("52" if use_4bank else "93")
    base_key = f"p6_{grid_mode}_{'c' if compact else 'n'}"

    im = self._cached_base(base_key, theme, lambda p, th: self._build_p6_cells_base(p, th, compact=compact, grid_mode=grid_mode))
    d = ImageDraw.Draw(im)
    top = 60 if compact else 10
    bot = 454

    if pop_pairs:
      pop_vals = [mv for _, mv in pop_pairs]
      vis_lo = min(pop_vals)
      vis_hi = max(pop_vals)
      lo_idx = next(i for i, mv in pop_pairs if mv == vis_lo) + 1
      hi_idx = next(i for i, mv in pop_pairs if mv == vis_hi) + 1
      hi_cnt = sum(1 for mv in pop_vals if mv == vis_hi)
      lo_cnt = sum(1 for mv in pop_vals if mv == vis_lo)
      avg_mv = sum(pop_vals) / float(len(pop_vals))
      global_diff = int(st.batt_cell_diff_mv) if (st.batt_cell_max_mv > 0 and st.batt_cell_min_mv > 0) else 0
      eff_diff = max(global_diff, vis_hi - vis_lo)
    else:
      vis_lo = int(st.batt_cell_min_mv)
      vis_hi = int(st.batt_cell_max_mv)
      lo_idx = 0
      hi_idx = 0
      hi_cnt = 0
      lo_cnt = 0
      avg_mv = (vis_lo + vis_hi) * 0.5 if (vis_lo > 0 and vis_hi > 0) else 0.0
      eff_diff = int(st.batt_cell_diff_mv) if (vis_lo > 0 and vis_hi > 0) else 0

    # Left panel header health badge & subtitle
    if pop_pairs or (vis_hi > 0 and vis_lo > 0):
      if eff_diff < 20:
        h_txt, h_col, h_bg = "밸런스 정상", pal["green"], pal["green_soft"]
      elif eff_diff <= 40:
        h_txt, h_col, h_bg = "편차 주의", pal["amber"], pal["amber_soft"]
      else:
        h_txt, h_col, h_bg = "셀 점검 필요", pal["red"], pal["red_soft"]
    else:
      h_txt, h_col, h_bg = "수신 대기", pal["muted"], pal["card2"]
    fo_h, _ = self._smart_font(h_txt, 19, bold=True)
    hw_px = d.textbbox((0, 0), h_txt, font=fo_h)[2] + 22
    self._pill(d, 430 - hw_px, top + (8 if compact else 9), h_txt, h_bg, h_col, h_col, size=19, pad_x=11, pad_y=3, min_h=34)

    sub_parts = [f"수신 {len(pop_pairs)}/{EV4_CELL_COUNT}셀"]
    if pack_v_k is not None:
      sub_parts.append(f"팩 {pack_v_k:.1f}V")
    if soc_k is not None:
      sub_parts.append(f"SOC {soc_k:.1f}%")
    if soh_k is not None:
      sub_parts.append(f"SOH {soh_k:.1f}%")
    self._text(d, (30, top + (42 if compact else 45)), " · ".join(sub_parts), fill=pal["sub"], size=15 if compact else 16, bold=True, prefer_mono=True)

    # Top 3 KPI tiles: MAX / MIN / ΔV
    kpi_y0 = top + (60 if compact else 68)
    kpi_h = 68 if compact else 82
    kpi_w = 128
    val_y = kpi_y0 + (36 if compact else 43)
    sub_y = kpi_y0 + (56 if compact else 67)
    val_sz = 22 if compact else 25
    sub_sz = 14 if compact else 15
    if vis_hi > 0 and vis_lo > 0:
      hi_d = int(round(vis_hi - avg_mv)) if avg_mv > 0 else 0
      lo_d = int(round(vis_lo - avg_mv)) if avg_mv > 0 else 0
      hi_sub = f"#{hi_idx:02d} ({hi_d:+d}mV)" if hi_idx > 0 else "BMS 최고"
      lo_sub = f"#{lo_idx:02d} ({lo_d:+d}mV)" if lo_idx > 0 else "BMS 최저"
      avg_sub = f"평균 {avg_mv / 1000.0:.3f}V" if avg_mv > 0 else "93S 편차"
      kpi_rows = (
        (f"{vis_hi / 1000.0:.3f}V", hi_sub, pal["accent"]),
        (f"{vis_lo / 1000.0:.3f}V", lo_sub, pal["amber"]),
        (f"{eff_diff} mV", avg_sub, h_col),
      )
    else:
      kpi_rows = (
        ("--.---V", "대기", pal["muted"]),
        ("--.---V", "대기", pal["muted"]),
        ("-- mV", "평균 대기", pal["muted"]),
      )
    for idx, (v_txt, s_txt, v_col) in enumerate(kpi_rows):
      kx = 30 + idx * (kpi_w + 8)
      self._text(d, (kx + kpi_w // 2, val_y), v_txt, fill=v_col, size=val_sz, bold=True, anchor="mm", prefer_mono=True)
      self._text(d, (kx + kpi_w // 2, sub_y), s_txt, fill=pal["sub"], size=sub_sz, bold=True, anchor="mm", prefer_mono=True)

    # 4-Module Bank Health Table (M1 .. M4)
    tbl_y0 = kpi_y0 + kpi_h + (8 if compact else 10)
    tbl_y1 = bot - (48 if compact else 52)
    rows_y0 = tbl_y0 + (30 if compact else 34)
    row_h = (tbl_y1 - rows_y0 - 4) / 4.0
    for b_idx, (b_name, s_i, e_i) in enumerate(banks):
      ry = rows_y0 + int(round((b_idx + 0.5) * row_h))
      if b_idx > 0:
        ly = rows_y0 + int(round(b_idx * row_h))
        d.line((40, ly, 420, ly), fill=pal["divider"], width=1)
      b_vals = [cells_t[i] for i in range(s_i, e_i) if cells_t[i] > 0]
      if b_vals:
        b_avg = sum(b_vals) / float(len(b_vals))
        b_diff = max(b_vals) - min(b_vals)
        has_out = any((avg_mv - v) >= 20.0 for v in b_vals)
        has_max = vis_hi > vis_lo and ((max(b_vals) == vis_hi and hi_cnt <= 10) or (s_i <= (hi_idx - 1) < e_i))
        has_min = vis_hi > vis_lo and ((min(b_vals) == vis_lo and lo_cnt <= 10) or (s_i <= (lo_idx - 1) < e_i))
        if has_out or b_diff > 40:
          pill_bg, pill_fg = pal["red_soft"], pal["red"]
        elif has_min or b_diff >= 20:
          pill_bg, pill_fg = pal["amber_soft"], pal["amber"]
        elif has_max:
          pill_bg, pill_fg = pal["accent_soft"], pal["accent"]
        else:
          pill_bg, pill_fg = pal["green_soft"], pal["green"]
        avg_s = f"{b_avg / 1000.0:.3f}V"
        diff_s = f"{b_diff}mV"
        diff_c = pal["green"] if b_diff < 20 else (pal["amber"] if b_diff <= 40 else pal["red"])
      else:
        pill_bg, pill_fg = pal["card"], pal["muted"]
        avg_s, diff_s, diff_c = "--.---V", "--", pal["muted"]

      self._pill(d, 38, ry - 14, b_name, pill_bg, pill_fg, pill_fg if b_vals else pal["border"], size=15, pad_x=9, pad_y=2, min_h=28)
      self._text(d, (106, ry), f"#{s_i + 1:02d}~{e_i:02d}", fill=pal["sub"], size=16 if compact else 17, bold=True, anchor="lm", prefer_mono=True)
      self._text(d, (238, ry), avg_s, fill=pal["text"] if b_vals else pal["muted"], size=18 if compact else 20, bold=True, anchor="mm", prefer_mono=True)
      self._text(d, (324, ry), diff_s, fill=diff_c, size=16 if compact else 18, bold=True, anchor="mm", prefer_mono=True)
      if b_idx < len(mod_temps_t):
        mt = mod_temps_t[b_idx]
        mt_c = pal["red"] if mt >= 50 else (pal["amber"] if mt >= 42 else pal["text"])
        self._text(d, (418, ry), f"{mt}°C", fill=mt_c, size=18 if compact else 20, bold=True, anchor="rm", prefer_mono=True)
      else:
        self._text(d, (418, ry), "--°C", fill=pal["muted"], size=16, anchor="rm", prefer_mono=True)

    # Left panel footer
    foot_cy = bot - (26 if compact else 27)
    self._text(d, (42, foot_cy), "6/6 · 0x215 BMS", fill=pal["sub"], size=16 if compact else 18, bold=True, anchor="lm")

    # Right panel waiting state
    if not pop_pairs:
      d.rounded_rectangle((476, top + (52 if compact else 56), 1890, bot - 12), radius=14, fill=pal["card2"], outline=pal["border"], width=1)
      cx_w, cy_w = (476 + 1890) // 2, (top + 56 + bot - 12) // 2
      self._text(d, (cx_w, cy_w - 16), "EV4 개별 셀 전압 프레임(0x215) 수신 대기 중", fill=pal["sub"], size=24, bold=True, anchor="mm")
      self._text(d, (cx_w, cy_w + 22), "차량 시동 ON(Ready) 상태에서 Bus 0 CAN-FD 멀티플렉스 셀 전압이 자동 표시됩니다", fill=pal["muted"], size=16, anchor="mm")
      self._p6_frame_cache = (cache_key, im.copy())
      return im

    bar_lo = min(vis_lo - 6, int(round(avg_mv)) - 14)
    bar_hi = max(vis_hi + 2, int(round(avg_mv)) + 8)
    bar_span = max(16.0, float(bar_hi - bar_lo))

    def _cell_style(cell_idx: int, mv: int) -> tuple[str, str, int, str, str]:
      delta_v = mv - avg_mv
      is_outlier = (delta_v <= -20.0) or ((vis_hi - mv) >= 35)
      is_max = (vis_hi > vis_lo) and (mv == vis_hi) and (hi_cnt <= 10 or (cell_idx + 1) == hi_idx)
      is_min = (vis_hi > vis_lo) and (mv == vis_lo) and (lo_cnt <= 10 or (cell_idx + 1) == lo_idx) and not is_outlier
      if is_outlier:
        return pal["red_soft"], pal["red"], 2, pal["red"], pal["red"]
      if is_max:
        return pal["accent_soft"], pal["accent"], 2, pal["accent"], pal["accent"]
      if is_min:
        return pal["amber_soft"], pal["amber"], 2, pal["amber"], pal["amber"]
      return pal["card2"], pal["border"], 1, pal["green"], pal["text"]

    if use_4bank:
      # Mode A: Real Kia EV4 Bus 0 4-bank × 13-cell spacious layout (52 cells, neutral frames pre-baked)
      grid_x0 = 532
      grid_y0 = top + (48 if compact else 54)
      grid_y1 = bot - 12
      gap_x = 6
      gap_y = 6 if compact else 8
      cw = 99
      ch = (grid_y1 - grid_y0 - 3 * gap_y) // 4
      v_font_sz = 24 if compact else 27
      id_sz = 14 if compact else 16
      bar_h = 5 if compact else 6
      fo_val = self._font(v_font_sz, bold=True, kind="mono")
      fo_id = self._font(id_sz, bold=True, kind="mono")
      fo_dash = self._font(20, bold=True, kind="mono")
      id_off_y = 12 if compact else 14
      val_off_y = int(ch * 0.55)
      bar_pad_b = 7 if compact else 8

      for r_idx, (_, s_i, _) in enumerate(passive_banks):
        ry0 = grid_y0 + r_idx * (ch + gap_y)
        ry1 = ry0 + ch
        by1 = ry1 - bar_pad_b
        by0 = by1 - bar_h
        for c_idx in range(13):
          cell_i = s_i + c_idx
          mv = cells_t[cell_i]
          cx0 = grid_x0 + c_idx * (cw + gap_x)
          cx1 = cx0 + cw
          if mv <= 0:
            d.text((cx0 + cw // 2, ry0 + val_off_y), "--", fill=pal["muted"], font=fo_dash, anchor="mm")
            continue

          bg_c, bd_c, bd_w, bar_c, val_c = _cell_style(cell_i, mv)
          delta_i = int(round(mv - avg_mv))
          d_txt = f"{delta_i:+d}" if delta_i != 0 else "0"
          d_col = bar_c if bd_w > 1 else (pal["sub"] if abs(delta_i) <= 3 else (pal["accent"] if delta_i > 0 else pal["amber"]))

          if bd_w > 1:
            d.rounded_rectangle((cx0, ry0, cx1, ry1), radius=10, fill=bg_c, outline=bd_c, width=bd_w)
            d.text((cx0 + 6, ry0 + id_off_y), f"#{cell_i + 1:02d}", fill=bar_c, font=fo_id, anchor="lm")
            d.rectangle((cx0 + 8, by0, cx1 - 8, by1), fill=pal["track"])
          d.text((cx1 - 6, ry0 + id_off_y), d_txt, fill=d_col, font=fo_id, anchor="rm")
          d.text((cx0 + cw // 2, ry0 + val_off_y), f"{mv / 1000.0:.3f}", fill=val_c, font=fo_val, anchor="mm")

          bx0, bx1 = cx0 + 8, cx1 - 8
          frac = max(0.08, min(1.0, (mv - bar_lo) / bar_span))
          fw = max(6, int(round((bx1 - bx0) * frac)))
          d.rectangle((bx0, by0, bx0 + fw, by1), fill=bar_c)
    else:
      # Mode B: Full 93-cell 6×16 dense matrix (neutral frames pre-baked)
      cols, rows = 16, 6
      grid_x0 = 481
      grid_y0 = top + (46 if compact else 52)
      grid_y1 = bot - 12
      gap_x = 5
      gap_y = 4 if compact else 5
      cw = 83
      ch = (grid_y1 - grid_y0 - (rows - 1) * gap_y) // rows
      v_font_sz = 19 if compact else 21
      id_sz = 12 if compact else 13
      bar_h = 4
      fo_val = self._font(v_font_sz, bold=True, kind="mono")
      fo_id = self._font(id_sz, bold=True, kind="mono")
      fo_dash = self._font(15, bold=False, kind="mono")
      id_off_y = 9 if compact else 10
      val_off_y = int(ch * 0.56)

      for cell_i in range(EV4_CELL_COUNT):
        r_idx, c_idx = divmod(cell_i, cols)
        cx0 = grid_x0 + c_idx * (cw + gap_x)
        ry0 = grid_y0 + r_idx * (ch + gap_y)
        cx1 = cx0 + cw
        ry1 = ry0 + ch
        by1 = ry1 - 4
        by0 = by1 - bar_h
        mv = cells_t[cell_i]
        if mv <= 0:
          d.text((cx0 + cw // 2, ry0 + val_off_y), "--", fill=pal["muted"], font=fo_dash, anchor="mm")
          continue

        bg_c, bd_c, bd_w, bar_c, val_c = _cell_style(cell_i, mv)
        delta_i = int(round(mv - avg_mv))
        d_txt = f"{delta_i:+d}" if delta_i != 0 else "0"
        d_col = bar_c if bd_w > 1 else (pal["sub"] if abs(delta_i) <= 3 else (pal["accent"] if delta_i > 0 else pal["amber"]))

        if bd_w > 1:
          d.rounded_rectangle((cx0, ry0, cx1, ry1), radius=7, fill=bg_c, outline=bd_c, width=bd_w)
          d.text((cx0 + 5, ry0 + id_off_y), f"#{cell_i + 1:02d}", fill=bar_c, font=fo_id, anchor="lm")
          d.rectangle((cx0 + 6, by0, cx1 - 6, by1), fill=pal["track"])
        d.text((cx1 - 5, ry0 + id_off_y), d_txt, fill=d_col, font=fo_id, anchor="rm")
        d.text((cx0 + cw // 2, ry0 + val_off_y), f"{mv / 1000.0:.3f}", fill=val_c, font=fo_val, anchor="mm")

        bx0, bx1 = cx0 + 6, cx1 - 6
        frac = max(0.08, min(1.0, (mv - bar_lo) / bar_span))
        fw = max(5, int(round((bx1 - bx0) * frac)))
        d.rectangle((bx0, by0, bx0 + fw, by1), fill=bar_c)

      # Fill trailing 3 slots (#94..#96) with a clean pack status card
      sx0 = grid_x0 + 13 * (cw + gap_x)
      sx1 = grid_x0 + 16 * cw + 15 * gap_x
      sy0 = grid_y0 + 5 * (ch + gap_y)
      sy1 = sy0 + ch
      d.rounded_rectangle((sx0, sy0, sx1, sy1), radius=8, fill=h_bg, outline=h_col, width=1)
      self._text(d, ((sx0 + sx1) // 2, sy0 + int(ch * 0.34)), f"93S 전체 {len(pop_pairs)}셀 · {h_txt}", fill=h_col, size=16 if compact else 18, bold=True, anchor="mm")
      self._text(d, ((sx0 + sx1) // 2, sy0 + int(ch * 0.72)), f"평균 {avg_mv / 1000.0:.3f}V · Δ{eff_diff}mV", fill=pal["text"], size=15 if compact else 16, bold=True, anchor="mm", prefer_mono=True)

    self._p6_frame_cache = (cache_key, im.copy())
    return im

  # ------------------------------------------------------------------
  # GEAR P: Auto Trip Summary Screen
  # ------------------------------------------------------------------
  def _render_park_summary(
    self,
    st: HudTelemetryState,
    pal: dict[str, str],
    theme: str,
    summary_data: dict[str, Any] | None,
  ) -> Image.Image:
    im = self._cached_base("park", theme, self._build_park_base)
    d = ImageDraw.Draw(im)

    rep = summary_data or {}
    meta = rep.get("meta") if isinstance(rep.get("meta"), dict) else {}
    lon = rep.get("longitudinal") if isinstance(rep.get("longitudinal"), dict) else {}
    hw = rep.get("hardware") if isinstance(rep.get("hardware"), dict) else {}
    stops_obj = lon.get("stops") if isinstance(lon.get("stops"), dict) else {}

    dur_s = int(round(_finite(meta.get("duration_s", 0.0), 0.0)))
    dur_str = f"{dur_s // 60}m" if dur_s >= 60 else f"{dur_s}s"
    dur_sub = f"{dur_s // 60}분 {dur_s % 60:02d}초" if dur_s >= 60 else f"{dur_s}초"
    dist_km = _finite(meta.get("distance_km", 0.0), 0.0)
    eng_pct = int(round(_finite(meta.get("engaged_ratio", 0.0), 0.0) * 100.0))
    stop_cnt = int(stops_obj.get("count", 0) or 0)
    fault_cnt = int(meta.get("fault_count", 0) or 0)
    temp_c = _finite(hw.get("max_temp_c", st.max_temp_c), st.max_temp_c)

    self._text(d, (210, 222), meta.get("car") or st.car_name, fill=pal["muted"], size=23, bold=True)
    if st.aux_12v is not None and st.aux_12v > 5.0:
      v12_low = st.aux_12v < 12.1
      v12_c = pal["red"] if v12_low else pal["accent"]
      v12_bg = pal["red_soft"] if v12_low else pal["accent_soft"]
      self._pill(d, 208, 260, f"12V  {st.aux_12v:.1f}V", v12_bg, v12_c, v12_c, size=20, pad_x=14, pad_y=4, radius=10, min_h=38)

    metrics = (
      (dur_str, dur_sub, pal["text"]),
      (f"{dist_km:.1f}", "km", pal["accent"]),
      (f"{eng_pct}%", "인게이지", pal["green"]),
      (f"{stop_cnt}", "회 정차", pal["text"]),
    )
    for idx, (val, sub, col) in enumerate(metrics):
      tx = 406 + idx * 182
      self._text(d, (tx + 84, 246), val, fill=col, size=54, bold=True, anchor="mm")
      self._text(d, (tx + 84, 314), sub, fill=pal["muted"], size=21, bold=True, anchor="mm")

    # Hero EV4 Battery Usage Card (x: 1134 .. 1546)
    bx = 1160
    if st.batt_temp_c is not None:
      t_txt = f"배터리 {st.batt_temp_c:.0f}°C"
      fo_bt, _ = self._smart_font(t_txt, 18, bold=True)
      w_bt = d.textbbox((0, 0), t_txt, font=fo_bt)[2] + 22
      self._pill(d, 1522 - w_bt, 118, t_txt, pal["card2"], pal["sub"], pal["border"], size=18, pad_x=11, pad_y=3, radius=9, min_h=32)

    if st.batt_soc_pct is not None:
      end_soc = max(0.0, min(100.0, float(st.batt_soc_pct)))
      start_soc = max(0.0, min(100.0, float(st.batt_start_soc_pct))) if st.batt_start_soc_pct is not None else end_soc
      used_soc = start_soc - end_soc
      end_col = pal["red"] if end_soc <= 15.0 else (pal["amber"] if end_soc < 30.0 else pal["green"])

      if st.batt_start_soc_pct is not None:
        # Start% -> End% transition + usage badge
        s_txt = f"{start_soc:.0f}%"
        e_txt = f"{end_soc:.0f}%"
        fo_s, _ = self._smart_font(s_txt, 38, bold=True)
        w_s = d.textbbox((0, 0), s_txt, font=fo_s)[2]
        self._text(d, (bx, 206), s_txt, fill=pal["sub"], size=38, bold=True, anchor="lm")
        self._text(d, (bx + w_s + 8, 206), "→", fill=pal["muted"], size=30, bold=True, anchor="lm")
        self._text(d, (bx + w_s + 42, 204), e_txt, fill=end_col, size=48, bold=True, anchor="lm")

        if used_soc > 0.05:
          u_txt = f"-{used_soc:.1f}%" if abs(used_soc - round(used_soc)) >= 0.05 else f"-{used_soc:.0f}%"
          u_bg, u_fg, u_bd = pal["amber_soft"], pal["amber"], pal["amber"]
        elif used_soc < -0.05:
          gain = abs(used_soc)
          u_txt = f"+{gain:.1f}%" if abs(gain - round(gain)) >= 0.05 else f"+{gain:.0f}%"
          u_bg, u_fg, u_bd = pal["green_soft"], pal["green"], pal["green"]
        else:
          u_txt = "0% 사용"
          u_bg, u_fg, u_bd = pal["card2"], pal["sub"], pal["border"]
        fo_u, _ = self._smart_font(u_txt, 23, bold=True)
        w_u = d.textbbox((0, 0), u_txt, font=fo_u)[2] + 24
        self._pill(d, 1522 - w_u, 184, u_txt, u_bg, u_fg, u_bd, size=23, pad_x=12, pad_y=4, radius=11, border_w=2, min_h=40)
      else:
        self._text(d, (bx, 204), f"{end_soc:.0f}%", fill=end_col, size=52, bold=True, anchor="lm")
        self._text(d, (1522, 208), "현재 잔량", fill=pal["muted"], size=20, bold=True, anchor="rm")

      # Dual-layer visual battery bar (remaining in green/amber/red + trip-consumed slice in amber!)
      bar_x0, bar_y0, bar_w, bar_h = 1160, 250, 362, 20
      d.rounded_rectangle((bar_x0, bar_y0, bar_x0 + bar_w, bar_y0 + bar_h), radius=10, fill=pal["track"])
      if used_soc > 0.2:
        start_w = max(8, int(round(bar_w * start_soc / 100.0)))
        d.rounded_rectangle((bar_x0, bar_y0, bar_x0 + start_w, bar_y0 + bar_h), radius=10, fill=pal["amber"])
      end_w = max(8, int(round(bar_w * end_soc / 100.0)))
      d.rounded_rectangle((bar_x0, bar_y0, bar_x0 + end_w, bar_y0 + bar_h), radius=10, fill=end_col)

      # Footer: remaining range + trip efficiency (km per 1%)
      dte_txt = f"잔여 {int(st.batt_dte_km)} km" if (st.batt_dte_km is not None and st.batt_dte_km > 0) else "잔여거리 수신중"
      self._text(d, (1160, 316), dte_txt, fill=pal["accent"], size=27, bold=True, anchor="lm")
      if used_soc >= 0.5 and dist_km >= 0.5:
        eff_txt = f"{dist_km / used_soc:.1f} km/%"
        self._text(d, (1522, 316), eff_txt, fill=pal["sub"], size=24, bold=True, anchor="rm", prefer_mono=True)
      elif st.batt_cell_min_mv > 0:
        self._text(d, (1522, 316), f"셀 {st.batt_cell_min_mv / 1000.0:.2f}V", fill=pal["muted"], size=21, bold=True, anchor="rm", prefer_mono=True)
    else:
      self._text(d, (1340, 232), "BMS 데이터 대기 중", fill=pal["muted"], size=26, bold=True, anchor="mm")
      self._text(d, (1340, 274), "EV4 주행 시 시작·종료 % 자동 기록", fill=pal["sub"], size=19, anchor="mm")

    # Right health summary card (x: 1560 .. 1892)
    rx = 1560
    self._text(d, (rx + 28, 142), "MAX TEMP", fill=pal["muted"], size=17, bold=True)
    self._text(d, (rx + 28, 198), f"{temp_c:.0f}°C", fill=pal["amber"] if temp_c >= 75 else pal["text"], size=46, bold=True, anchor="lm")

    self._text(d, (rx + 194, 142), "FAULTS", fill=pal["muted"], size=17, bold=True)
    self._text(d, (rx + 194, 198), f"{fault_cnt}", fill=pal["green"] if fault_cnt == 0 else pal["amber"], size=46, bold=True, anchor="lm")

    ok = fault_cnt == 0
    w_ok = self._pill(
      d, rx + 20, 274,
      "상태 양호" if ok else "이벤트 확인",
      pal["green"] if ok else pal["amber"],
      "#041E14" if theme == "dark" else "#FFFFFF",
      None, size=19, pad_x=15, pad_y=6, min_h=44,
    )
    self._pill(
      d, rx + 20 + w_ok + 10, 274,
      "JSON 저장됨",
      pal["accent_soft"], pal["accent"], pal["accent"],
      size=19, pad_x=14, pad_y=6, min_h=44,
    )
    return im

  @staticmethod
  def encode_preview_jpeg_to_buf(
    img: Image.Image,
    *,
    buf: BytesIO,
    quality: int = 80,
    subsampling: int = 2,
    max_width: int = 0,
  ) -> bytes:
    buf.seek(0)
    buf.truncate(0)
    rgb = img.convert("RGB") if img.mode != "RGB" else img
    mw = int(max_width or 0)
    if 320 <= mw < rgb.width:
      if mw <= rgb.width // 2:
        # Fast C integer box-reduction (1920x462 -> 960x231) cuts JPEG payload 4-6x for Tailscale/Wi-Fi streaming
        rgb = rgb.reduce(2)
      else:
        nh = max(2, int(round(rgb.height * (mw / float(rgb.width)))))
        rgb = rgb.resize((mw, nh), Image.Resampling.BILINEAR)
    rgb.save(buf, format="JPEG", quality=quality, optimize=False, progressive=False, subsampling=subsampling)
    return buf.getvalue()

  def encode_preview_jpeg(
    self,
    img: Image.Image,
    quality: int = 80,
    subsampling: int = 2,
    max_width: int = 0,
    buf: BytesIO | None = None,
  ) -> bytes:
    return self.encode_preview_jpeg_to_buf(
      img,
      buf=buf if buf is not None else self._preview_buf,
      quality=quality,
      subsampling=subsampling,
      max_width=max_width,
    )


class TurzxHudController:
  """Background worker feeding TURZX 9.2" USB display + on-demand web preview."""

  def __init__(
    self,
    *,
    conf_path: str | None = None,
    params: Any | None = None,
    summary_collector: Any | None = None,
    usb_device: TurzxUsbDevice | None = None,
  ) -> None:
    self.conf_path = conf_path
    self.params = params if params is not None else Params()
    self.summary_collector = summary_collector
    self.usb = usb_device if usb_device is not None else TurzxUsbDevice()
    self.telemetry = HudTelemetryState(car_name=self._read_car_name())
    self.telemetry.device_ip = self._read_device_ip()
    self.telemetry.scc_bus = self._read_scc_bus()
    self._side_tracker = Ev4SideRadarTracker()
    self._batt_monitor = Ev4BatteryMonitor()
    self._cam_reader = VisionIpcCameraReader()
    self._ar_thermal_fallback: bool = False
    self._camera_ar_active: bool = False
    self._camera_ar_fallback_reason: str = ""

    self._lock = threading.RLock()
    self._stop_event = threading.Event()
    self._wake_event = threading.Event()
    self._thread: threading.Thread | None = None
    self._usb_thread: threading.Thread | None = None
    self._usb_slot_lock = threading.Lock()
    self._usb_pending_job: tuple[Image.Image, tuple[int, int], int, int, bool, Any] | None = None
    self._usb_has_frame = threading.Event()
    self._usb_ready_for_next = threading.Event()
    self._usb_ready_for_next.set()
    self._web_thread: threading.Thread | None = None
    self._web_slot_lock = threading.Lock()
    self._web_pending_job: tuple[Image.Image, int, int, float] | None = None
    self._web_has_frame = threading.Event()
    self._web_enc_buf = BytesIO()
    self._config = load_hud_config(conf_path)
    self._renderer: TurzxHudRenderer | None = None
    self._portrait_buf = BytesIO()
    self._pad_canvas: Image.Image | None = None
    self._portrait_zone_cache: dict[str, Any] = {}

    self._preview_jpeg: bytes | None = None
    self._preview_ts = 0.0
    self._last_preview_req_mono = 0.0
    self._stream_lock = threading.Lock()
    self._stream_clients: int = 0
    self._stream_jpeg: bytes | None = None
    self._stream_ts: float = 0.0
    self._stream_seq: int = 0
    self._stream_quality: int = 72
    self._stream_fps_cap: int = 10
    self._stream_max_width: int = 960
    self._stream_cond = threading.Condition(self._stream_lock)
    self._render_ms = 0.0
    self._usb_ms = 0.0
    self._live_fps = 0.0
    self._last_send_done_mono = 0.0
    self._pacing_mode = "대기"
    self._frames_sent = 0
    self._last_error = ""
    self._last_onroad_mono = 0.0
    self._display_sched = None
    try:
      from openpilot.common.display_scheduling import DisplayScheduler
      from openpilot.common.hardware import COMMA_HARDWARE
      # Place nice-19 HUD renderer on spacious Gold core 5 (not 99%-saturated Core 4) so Camera AR & live stream stay smooth.
      self._display_sched = DisplayScheduler(onroad_core=5, enabled=COMMA_HARDWARE, include_little=True)
    except Exception:
      self._display_sched = None
    self._osm_reader = None
    self._map_matcher = None
    self._ffsd_blackbox = None
    try:
      from openpilot.selfdrive.controls.neokii.ffsd_osm_map import FfsdOsmMapReader, RealCarMapMatcher
      self._osm_reader = FfsdOsmMapReader()
      self._map_matcher = RealCarMapMatcher(self._osm_reader)
    except Exception:
      self._osm_reader = None
      self._map_matcher = None
    try:
      from openpilot.selfdrive.controls.neokii.turzx_ffsd import FfsdBlackboxLogger
      self._ffsd_blackbox = FfsdBlackboxLogger()
    except Exception:
      self._ffsd_blackbox = None

  def _update_osm_map_matched(self, cfg: dict[str, Any], now_mono: float) -> None:
    """Run 5-stage real-car GPS road matching (EV4 CAN -> u-blox -> Tunnel DR) and query OSM v2 layers."""
    if self._osm_reader is None or not bool(cfg.get("ffsd_osm_map", True)):
      self.telemetry.osm_roads = []
      self.telemetry.osm_water = []
      self.telemetry.osm_parks = []
      self.telemetry.osm_buildings = []
      self.telemetry.osm_labels = []
      self.telemetry.osm_crosswalks = []
      self.telemetry.osm_snap_pose = None
      self.telemetry.osm_match_mode = "disabled"
      return
    try:
      curv_live = self.telemetry.curvature if abs(self.telemetry.curvature) > 1e-5 else self.telemetry.desired_curvature
      if self._map_matcher is not None:
        m = self._map_matcher.update(
          now_mono=now_mono,
          v_kph=self.telemetry.v_kph,
          curvature=curv_live,
          ev4_gps_valid=self.telemetry.gps_valid,
          ev4_gps_frozen=self.telemetry.gps_frozen,
          ev4_lat=self.telemetry.gps_lat,
          ev4_lon=self.telemetry.gps_lon,
          ev4_hdg_deg=self.telemetry.gps_heading_deg,
          ext_gps_valid=self.telemetry.ext_gps_valid,
          ext_lat=self.telemetry.ext_gps_lat,
          ext_lon=self.telemetry.ext_gps_lon,
          ext_hdg_deg=self.telemetry.ext_gps_heading_deg,
          ext_accuracy_m=self.telemetry.ext_gps_accuracy_m,
          ext_source=self.telemetry.ext_gps_source,
          route_coords=self.telemetry.route_coords,
          adasis_road_type=self.telemetry.adasis_road_type,
          adasis_tunnel_active=self.telemetry.adasis_tunnel_active,
        )
        self.telemetry.osm_match_mode = str(m.get("mode", "idle"))
        self.telemetry.osm_match_source = str(m.get("source", "none"))
        self.telemetry.osm_match_road_name = str(m.get("road_name", ""))
        self.telemetry.osm_match_dist_m = float(m.get("dist_m", 0.0))
        self.telemetry.osm_match_dr_m = float(m.get("dr_m", 0.0))
        if m.get("mode") in ("idle", "lost"):
          self.telemetry.osm_roads = []
          self.telemetry.osm_water = []
          self.telemetry.osm_parks = []
          self.telemetry.osm_buildings = []
          self.telemetry.osm_labels = []
          self.telemetry.osm_crosswalks = []
          self.telemetry.osm_snap_pose = None
          return
        q_lat, q_lon, q_hdg = float(m["lat"]), float(m["lon"]), float(m["hdg_deg"])
        _osm = self._osm_reader.query_local(q_lat, q_lon, q_hdg, v_kph=self.telemetry.v_kph, snap=False)
        self.telemetry.osm_map_loaded = bool(_osm.get("loaded", False))
        self.telemetry.osm_roads = _osm.get("roads") or []
        self.telemetry.osm_water = _osm.get("water") or []
        self.telemetry.osm_parks = _osm.get("parks") or []
        self.telemetry.osm_buildings = _osm.get("buildings") or []
        self.telemetry.osm_labels = _osm.get("labels") or []
        self.telemetry.osm_crosswalks = _osm.get("crosswalks") or []
        self.telemetry.osm_snap_pose = (q_lat, q_lon, q_hdg)
        # Keep GPS valid True during active DR so minimap & route polyline continue smoothly in tunnels!
        if not self.telemetry.gps_valid:
          self.telemetry.gps_lat = q_lat
          self.telemetry.gps_lon = q_lon
          self.telemetry.gps_heading_deg = q_hdg
        # Fallback Korean road name when no active navigation supplies one
        if not str(self.telemetry.road_name or "").strip() and self.telemetry.osm_match_road_name:
          self.telemetry.road_name = self.telemetry.osm_match_road_name
        if self._ffsd_blackbox is not None:
          self._ffsd_blackbox.observe(self.telemetry, now_mono)
      elif self.telemetry.gps_valid:
        _osm = self._osm_reader.query_local(
          self.telemetry.gps_lat, self.telemetry.gps_lon, self.telemetry.gps_heading_deg,
          v_kph=self.telemetry.v_kph,
        )
        self.telemetry.osm_map_loaded = bool(_osm.get("loaded", False))
        self.telemetry.osm_roads = _osm.get("roads") or []
        self.telemetry.osm_water = _osm.get("water") or []
        self.telemetry.osm_parks = _osm.get("parks") or []
        self.telemetry.osm_buildings = _osm.get("buildings") or []
        self.telemetry.osm_labels = _osm.get("labels") or []
        self.telemetry.osm_crosswalks = _osm.get("crosswalks") or []
        self.telemetry.osm_snap_pose = (
          (float(_osm["snap_lat"]), float(_osm["snap_lon"]), float(_osm["snap_hdg"]))
          if _osm.get("snapped") else None
        )
    except Exception:
      self.telemetry.osm_roads = []
      self.telemetry.osm_water = []
      self.telemetry.osm_parks = []
      self.telemetry.osm_buildings = []
      self.telemetry.osm_labels = []
      self.telemetry.osm_crosswalks = []
      self.telemetry.osm_snap_pose = None

  def _read_car_name(self) -> str:
    try:
      return _decode_str(self.params.get("SelectedCar_v2")) or "KIA EV4"
    except Exception:
      return "KIA EV4"

  def _read_device_ip(self) -> str:
    """Detect local comma 4 Wi-Fi/hotspot IP offline without transmitting packets."""
    try:
      import fcntl
      for ifname in ("wlan0", "ap0", "eth0", "usb0", "en0"):
        try:
          with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            res = fcntl.ioctl(
              sock.fileno(),
              0x8915,  # SIOCGIFADDR
              struct.pack("256s", ifname[:15].encode("ascii")),
            )
            ip = socket.inet_ntoa(res[20:24])
            if ip and not ip.startswith("127."):
              return ip
        except OSError:
          continue
    except Exception:
      pass
    try:
      with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.connect(("192.0.2.1", 80))
        ip = sock.getsockname()[0]
        if ip and not ip.startswith("127."):
          return ip
    except OSError:
      pass
    return ""

  def _read_scc_bus(self) -> int:
    """Return active SCC CAN bus (0=SCC0, 2=SCC2) from live CarParams, sccBusMode, or SccOnBus2."""
    try:
      raw_cp = self.params.get("CarParams") or self.params.get("CarParamsPersistent")
      if raw_cp:
        from opendbc.car import structs
        with structs.CarParams.from_bytes(raw_cp) as cp:
          return int(cp.sccBus)
    except Exception:
      pass
    try:
      mode = int(round(float(ntune_read_group("scc_v3", self.conf_path).get("sccBusMode", 0.0))))
      if mode == 2:
        return 2
      if mode == 1:
        return 0
    except Exception:
      pass
    try:
      return 2 if bool(self.params.get_bool("SccOnBus2")) else 0
    except Exception:
      return 0

  def _get_renderer(self) -> TurzxHudRenderer:
    if self._renderer is None:
      self._renderer = TurzxHudRenderer()
    return self._renderer

  def _read_ntune_all(self) -> dict[str, dict[str, float]]:
    out: dict[str, dict[str, float]] = {}
    for g in NTUNE_GROUPS:
      gid = g["id"]
      if gid in ("scc_v3", "common"):
        try:
          out[gid] = ntune_read_group(gid, self.conf_path)
        except Exception:
          out[gid] = {}
    return out

  def _current_summary_data(self) -> dict[str, Any] | None:
    rep: dict[str, Any] | None = None
    if self.summary_collector is not None:
      try:
        live = self.summary_collector.get_live_summary()
        if live is not None:
          rep = dict(live)
        else:
          sdir = getattr(self.summary_collector, "summary_dir", None)
          if sdir:
            items = list_summaries(sdir)
            if items:
              loaded = read_summary(sdir, items[0]["name"])
              if isinstance(loaded, dict):
                rep = dict(loaded)
      except Exception:
        pass
    try:
      now_m = time.monotonic()
      if (now_m - getattr(self, "_fsd_stats_ts", 0.0)) >= 5.0:
        from openpilot.selfdrive.controls.neokii.fsd_telemetry import summarize_telemetry
        fsd_sum = summarize_telemetry()
        self._fsd_stats_cache = {
          "completed": int(fsd_sum.get("completions", 0) or 0),
          "aborted": int(fsd_sum.get("aborts", 0) or 0),
          "pass_through": int((fsd_sum.get("by_action") or {}).get("overtake_left", 0) or 0),
          "manual_return": int(fsd_sum.get("manual_handovers", 0) or 0),
        }
        self._fsd_stats_ts = now_m
      fsd_c = getattr(self, "_fsd_stats_cache", None)
      if isinstance(fsd_c, dict) and any(v > 0 for v in fsd_c.values()):
        if rep is None:
          rep = {}
        rep["fsd_lc"] = fsd_c
    except Exception:
      pass
    return rep

  def notify_param_change(self, group: str, key: str, old_val: float, new_val: float) -> None:
    with self._lock:
      self.telemetry.notify_param_change(group, key, old_val, new_val)
      self._preview_jpeg = None

  def get_config(self) -> dict[str, Any]:
    with self._lock:
      return dict(self._config)

  def update_config(self, updates: dict[str, Any]) -> dict[str, Any]:
    with self._lock:
      merged = normalize_hud_config(updates, self._config)
      _atomic_write_json(get_hud_config_path(self.conf_path), merged)
      prev_bright = self._config["brightness"]
      prev_fps = self._config["fps"]
      self._config = merged
      self._preview_jpeg = None

    if self.usb.is_connected:
      try:
        if merged["brightness"] != prev_bright:
          self.usb.set_brightness(merged["brightness"])
        if merged["fps"] != prev_fps:
          hw_fps = 60 if int(merged["fps"]) == 0 else int(merged["fps"])
          self.usb.set_fps(hw_fps)
      except Exception:
        pass
    self._wake_event.set()
    self._usb_ready_for_next.set()
    return dict(merged)

  def get_adas_navi_payload(self) -> dict[str, Any]:
    data = read_ev4_adas_navi_shm()
    if isinstance(data, dict):
      return data
    return {
      "rear_radar": {"available": False, "left": {}, "right": {}},
      "adasis": {"available": False, "speed_limit_kph": 0},
      "tbt": {"received": False, "active": False, "rx_count": 0},
    }

  def _build_navi_source_status(self, adas_data: dict[str, Any]) -> dict[str, Any]:
    st = self.telemetry
    ntune_all = self._read_ntune_all()
    stock_backup = float(ntune_all.get("scc_v3", {}).get("ev4StockAdasisLimit", 1.0)) >= 0.5
    auto_decel = True
    try:
      if self.params is not None:
        auto_decel = bool(self.params.get_bool("UseExternalNaviRoutes"))
    except Exception:
      auto_decel = True

    adasis = adas_data.get("adasis") if isinstance(adas_data.get("adasis"), dict) else {}
    adasis_avail = bool(adasis.get("available")) or st.car_nav_limit_kph > 0
    nda_diag = read_navi_nda_status_shm() or {}
    diag_active = int(_finite(nda_diag.get("active", 0), 0))
    diag_proto = str(nda_diag.get("protocol") or "none")
    eff_active = int(st.navi_active) if int(st.navi_active) > 0 else diag_active
    eff_is_nda2 = bool(st.is_nda2 or nda_diag.get("ext_is_nda2", False))
    diag_road_lim = int(_finite(nda_diag.get("pub_road_limit_kph", 0), 0))

    if eff_active == 1:
      if diag_proto == "carrotnavi_v2":
        src = "carrotnavi_v2"
        lbl = "1순위 CarrotNavi v2 (TCP 7714)"
      elif diag_proto == "carrotlink":
        src = "carrotlink"
        lbl = "1순위 CarrotLink (외부 내비)"
      else:
        src = "nda"
        lbl = "1순위 NDA2 (티맵·네이버)" if eff_is_nda2 else "1순위 NDA (티맵·네이버)"
      road_lim = st.road_limit_kph or diag_road_lim
    elif eff_active == 2:
      src = "hda"
      lbl = "1순위 HDA2 (외부 내비)" if eff_is_nda2 else "1순위 HDA (외부 내비)"
      road_lim = st.road_limit_kph or diag_road_lim
    elif eff_active == 3 or (stock_backup and adasis_avail):
      src = "stock"
      lbl = "2순위 EV4 순정내비 (ADASIS)"
      road_lim = int(adasis.get("speed_limit_kph") or 0) or st.road_limit_kph or diag_road_lim or st.car_nav_limit_kph
    else:
      src = "none"
      lbl = "미수신 (NDA·CarrotLink·순정내비 대기)"
      road_lim = st.road_limit_kph or diag_road_lim or st.car_nav_limit_kph

    return {
      "source": src,
      "protocol": diag_proto,
      "active": int(eff_active),
      "label": lbl,
      "road_limit_kph": int(road_lim),
      "auto_decel_enabled": auto_decel,
      "stock_backup_enabled": stock_backup,
      "nda_connected": bool(nda_diag.get("nda_connected", False)),
      "nda_connected_live": bool(nda_diag.get("nda_connected_live", False)),
      "carrot_connected": bool(nda_diag.get("carrot_connected", False)),
      "remote_ip": str(nda_diag.get("remote_ip") or ""),
      "rx_packets": int(_finite(nda_diag.get("rx_packets", 0), 0)),
      "rx_errors": int(_finite(nda_diag.get("rx_errors", 0), 0)),
      "nda_rx_packets": int(_finite(nda_diag.get("nda_rx_packets", 0), 0)),
      "nda_empty_packets": int(_finite(nda_diag.get("nda_empty_packets", 0), 0)),
      "nda_remote_ip": str(nda_diag.get("nda_remote_ip") or ""),
      "last_raw_keys": list(nda_diag.get("last_raw_keys") or []),
      "last_raw_preview": str(nda_diag.get("last_raw_preview") or ""),
      "last_raw_active": nda_diag.get("last_raw_active"),
      "carrot_rx_packets": int(_finite(nda_diag.get("carrot_rx_packets", 0), 0)),
      "carrot_remote_ip": str(nda_diag.get("carrot_remote_ip") or ""),
      "carrot_broadcast_count": int(_finite(nda_diag.get("carrot_broadcast_count", 0), 0)),
      "carrot_v2_listening": bool(nda_diag.get("carrot_v2_listening", False)),
      "carrot_v2_connected": bool(nda_diag.get("carrot_v2_connected", False)),
      "carrot_v2_app_version": str(nda_diag.get("carrot_v2_app_version") or ""),
      "carrot_v2_remote_ip": str(nda_diag.get("carrot_v2_remote_ip") or ""),
      "carrot_v2_rx_packets": int(_finite(nda_diag.get("carrot_v2_rx_packets", 0), 0)),
      "carrot_v2_rx_errors": int(_finite(nda_diag.get("carrot_v2_rx_errors", 0), 0)),
      "carrot_v2_last_rx_age_s": nda_diag.get("carrot_v2_last_rx_age_s"),
      "carrot_v2_last_error": str(nda_diag.get("carrot_v2_last_error") or ""),
      "carrot_v2_off_route": bool(nda_diag.get("carrot_v2_off_route", False)),
      "carrot_v2_streams": list(nda_diag.get("carrot_v2_streams") or []),
      "lane_guidance": nda_diag.get("lane_guidance") if isinstance(nda_diag.get("lane_guidance"), dict) else {"active": False, "count": 0, "recommended_lanes": []},
      "route_curve": nda_diag.get("route_curve") if isinstance(nda_diag.get("route_curve"), dict) else {"active": False, "target_speed_kph": 0.0, "points_count": 0},
      "route_listening": bool(nda_diag.get("route_listening", False)),
      "route_rx_packets": int(_finite(nda_diag.get("route_rx_packets", 0), 0)),
      "route_rx_errors": int(_finite(nda_diag.get("route_rx_errors", 0), 0)),
      "route_remote_ip": str(nda_diag.get("route_remote_ip") or ""),
      "route_last_rx_age_s": nda_diag.get("route_last_rx_age_s"),
      "route_last_raw_keys": list(nda_diag.get("route_last_raw_keys") or []),
      "route_last_raw_preview": str(nda_diag.get("route_last_raw_preview") or ""),
      "route_last_error": str(nda_diag.get("route_last_error") or ""),
      "route_coords_count": int(_finite(nda_diag.get("route_coords_count", 0), 0)),
      "tbt": {
        "active": bool(st.tbt_active),
        "source": str(st.tbt_source or ""),
        "dir": str(st.tbt_dir or "none"),
        "dist_m": int(st.tbt_dist_m or 0),
        "label": str(st.tbt_label or ""),
        "next_dir": str(st.tbt_next_dir or "none"),
        "next_dist_m": int(st.tbt_next_dist_m or 0),
      },
      "last_rx_age_s": nda_diag.get("last_rx_age_s"),
      "fallback_reason": str(nda_diag.get("fallback_reason") or ""),
      "broadcast_count": int(_finite(nda_diag.get("broadcast_count", 0), 0)),
      "broadcast_ifaces": list(nda_diag.get("broadcast_ifaces") or []),
      "broadcast_gateways": list(nda_diag.get("broadcast_gateways") or []),
      "ext_road_name": str(nda_diag.get("ext_road_name") or st.road_name or ""),
    }

  def _build_ffsd_status(self) -> dict[str, Any]:
    st = self.telemetry
    cfg = self._config
    reader = getattr(self, "_osm_reader", None)
    osm_loaded = bool(reader is not None and reader.is_loaded)
    db_p = str(reader.db_path or "") if osm_loaded else ""
    db_mb = 0.0
    if db_p:
      cached = getattr(self, "_osm_db_size_cache", None)
      if cached is not None and cached[0] == db_p:
        db_mb = float(cached[1])
      else:
        try:
          db_mb = round(os.path.getsize(db_p) / (1024.0 * 1024.0), 1)
        except Exception:
          db_mb = 0.0
        self._osm_db_size_cache = (db_p, db_mb)
    hp_diag: dict[str, Any] = {"active": False, "state": "none", "sources": [], "tmap_etc_hex": []}
    try:
      from openpilot.selfdrive.controls.neokii.turzx_ffsd import resolve_hipass_lane_status
      hp_res = resolve_hipass_lane_status(st)
      hp_diag = {
        "active": bool(hp_res.get("active", False)),
        "state": str(hp_res.get("state", "none")),
        "sources": list(hp_res.get("sources") or ()),
        "carpet_offsets": list(hp_res.get("carpet_offsets") or ()),
        "tmap_etc_hex": [f"0x{int(v):02X}" for v in (st.tmap_etc_info or ())[:10]],
      }
    except Exception:
      pass
    return {
      "hud_style": str(cfg.get("hud_style", "ffsd") or "ffsd"),
      "osm_enabled": bool(cfg.get("ffsd_osm_map", True)),
      "osm_loaded": osm_loaded,
      "osm_db_name": os.path.basename(db_p) if db_p else "",
      "osm_db_mb": db_mb,
      "osm_schema": str((reader.meta or {}).get("schema") or "") if osm_loaded else "",
      "osm_roads_cnt": len(st.osm_roads or ()),
      "osm_buildings_cnt": len(st.osm_buildings or ()),
      "osm_labels_cnt": len(st.osm_labels or ()),
      "gps_match_mode": str(st.osm_match_mode or "idle"),
      "gps_match_source": str(st.osm_match_source or "none"),
      "gps_match_road": str(st.osm_match_road_name or st.road_name or ""),
      "gps_match_dist_m": round(float(st.osm_match_dist_m or 0.0), 1),
      "gps_match_dr_m": round(float(st.osm_match_dr_m or 0.0), 0),
      "vision_enabled": bool(cfg.get("ffsd_vision", True)),
      "vision_state": str(st.ffsd_vision_state or "idle"),
      "vision_objects_cnt": len(st.ffsd_objects or ()),
      "lead_source": ("R" if st.lead_radar else "V") if st.lead_present else "",
      "hipass": hp_diag,
      "diag_events": self._ffsd_blackbox.recent(12) if self._ffsd_blackbox is not None else [],
      "diag_log_path": str(getattr(self._ffsd_blackbox, "log_path", "") or ""),
    }

  def get_status(self) -> dict[str, Any]:
    with self._lock:
      self._batt_monitor.sync_from_shm(min_interval=0.4)
      self._batt_monitor.apply_to_telemetry(self.telemetry)
      adas_data = self.get_adas_navi_payload()
      self.telemetry.apply_ev4_adas_navi(adas_data)
      self.telemetry.apply_navi_tbt(read_navi_nda_status_shm())
      usb_err = str(getattr(self.usb, "last_error", "") or "")
      with self._stream_lock:
        sc = self._stream_clients
      return {
        "connected": self.usb.is_connected,
        "product": self.usb.product_name or "TURZX 9.2 (미연결)",
        "firmware": str(getattr(self.usb, "firmware", "") or ""),
        "render_ms": round(self._render_ms, 1),
        "usb_ms": round(self._usb_ms, 1),
        "live_fps": round(self._live_fps, 1),
        "pacing_mode": self._pacing_mode,
        "frames_sent": int(self._frames_sent),
        "last_error": self._last_error or usb_err,
        "ev4_batt": self._batt_monitor.get_debug_dict(self.telemetry.aux_12v),
        "ev4_adas": adas_data,
        "navi_source": self._build_navi_source_status(adas_data),
        "ffsd": self._build_ffsd_status(),
        "stream_clients": sc,
        "camera_ar_active": bool(self._camera_ar_active),
        "camera_ar_fallback_reason": str(self._camera_ar_fallback_reason or ""),
      }

  def notify_obd_update(self) -> None:
    with self._lock:
      if self._batt_monitor.decoder is not None:
        self._batt_monitor.decoder.load_uds_cache(only_if_newer=True)
        self._batt_monitor.apply_to_telemetry(self.telemetry)

  def get_battery_payload(self) -> dict[str, Any]:
    with self._lock:
      self._batt_monitor.sync_from_shm(min_interval=0.2)
      self._batt_monitor.apply_to_telemetry(self.telemetry)
      payload = self._batt_monitor.get_battery_payload(self.telemetry.aux_12v)
      payload["hud_connected"] = self.usb.is_connected
      return payload

  def get_preview_jpeg(self, *, force: bool = True, max_width: int = 960, quality: int = 78) -> bytes:
    now = time.monotonic()
    # Reuse fresh background stream frame lock-free from main render lock so HTTP preview never contends.
    if not force:
      with self._stream_lock:
        if self._stream_jpeg is not None and (now - self._stream_ts) < 0.6:
          return self._stream_jpeg
    with self._lock:
      now = time.monotonic()
      self._last_preview_req_mono = now
      if not force and self._preview_jpeg is not None and (now - self._preview_ts) < 0.25:
        return self._preview_jpeg
      cfg = dict(self._config)
      self._batt_monitor.sync_from_shm(now, min_interval=0.2)
      self._batt_monitor.apply_to_telemetry(self.telemetry)
      self.telemetry.apply_ev4_adas_navi(read_ev4_adas_navi_shm())
      self.telemetry.apply_navi_tbt(read_navi_nda_status_shm())
      self.telemetry.apply_cits_stop_status(read_cits_stop_status_shm())
      self.telemetry.apply_ev4_atc_status(read_ev4_atc_status_shm())
      try:
        from openpilot.selfdrive.controls.neokii.turzx_ffsd import apply_ffsd_perception_to_state, read_ffsd_perception_shm
        if bool(cfg.get("ffsd_vision", True)):
          _fp = read_ffsd_perception_shm()
          if _fp is not None:
            apply_ffsd_perception_to_state(self.telemetry, _fp)
            self.telemetry.ffsd_vision_state = str(_fp.get("state") or "active")
          else:
            self.telemetry.ffsd_objects = []
            self.telemetry.ffsd_vision_state = "idle"
        else:
          self.telemetry.ffsd_objects = []
          self.telemetry.ffsd_vision_state = "disabled"
      except Exception:
        pass
      self._update_osm_map_matched(cfg, time.monotonic())
      telemetry = self.telemetry
      show_park = bool(cfg.get("auto_park_summary", True)) and telemetry.gear == "P" and telemetry.onroad
      renderer = self._get_renderer()
      ntune_all = self._read_ntune_all()
      summary_data = self._current_summary_data() if (int(cfg.get("page", 1)) == 4 or show_park) else None
      preview_cam = self._cam_reader._last_frame if (self._camera_ar_active and not show_park) else None
      img = renderer.render(telemetry, cfg, ntune_all, summary_data, show_park_summary=show_park, camera_frame=preview_cam)
      jpg = renderer.encode_preview_jpeg(img, quality=quality, subsampling=2, max_width=max_width)
      self._preview_jpeg = jpg
      self._preview_ts = now
      return jpg

  def register_stream_client(
    self,
    *,
    fps: int = 10,
    quality: int = 72,
    max_width: int = 960,
    max_clients: int = 6,
  ) -> bool:
    with self._stream_lock:
      if self._stream_clients >= max_clients:
        return False
      self._stream_clients += 1
      self._stream_fps_cap = max(2, min(15, int(fps)))
      self._stream_quality = max(50, min(90, int(quality)))
      self._stream_max_width = 0 if int(max_width or 0) <= 0 else max(640, min(1920, int(max_width)))
    self._wake_event.set()
    return True

  def unregister_stream_client(self) -> None:
    with self._stream_lock:
      self._stream_clients = max(0, self._stream_clients - 1)
      self._stream_cond.notify_all()

  def wait_stream_jpeg(self, last_seq: int, timeout: float = 1.0) -> tuple[int, bytes | None]:
    with self._stream_lock:
      if self._stream_seq == last_seq and not self._stop_event.is_set():
        self._stream_cond.wait(timeout=timeout)
      if self._stream_jpeg is not None and self._stream_seq != last_seq:
        return self._stream_seq, self._stream_jpeg
      return self._stream_seq, None

  def start(self) -> None:
    with self._lock:
      if self._thread is not None and self._thread.is_alive():
        return
      self._stop_event.clear()
      self._wake_event.clear()
      with self._usb_slot_lock:
        self._usb_pending_job = None
        self._usb_has_frame.clear()
        self._usb_ready_for_next.set()
      with self._web_slot_lock:
        self._web_pending_job = None
        self._web_has_frame.clear()
      self._usb_thread = threading.Thread(target=self._usb_send_loop, name="turzx_hud_usb", daemon=True)
      self._usb_thread.start()
      self._web_thread = threading.Thread(target=self._web_enc_loop, name="turzx_hud_web", daemon=True)
      self._web_thread.start()
      self._thread = threading.Thread(target=self._run_loop, name="turzx_hud_worker", daemon=True)
      self._thread.start()

  def stop(self) -> None:
    self._stop_event.set()
    self._wake_event.set()
    self._usb_has_frame.set()
    self._usb_ready_for_next.set()
    self._web_has_frame.set()
    with self._stream_lock:
      self._stream_cond.notify_all()
    th = self._thread
    if th is not None and th.is_alive():
      th.join(timeout=2.0)
    uth = self._usb_thread
    if uth is not None and uth.is_alive():
      uth.join(timeout=2.0)
    wth = self._web_thread
    if wth is not None and wth.is_alive():
      wth.join(timeout=2.0)
    self.usb.close()

  def _clear_pending_usb_frame(self) -> None:
    with self._usb_slot_lock:
      self._usb_pending_job = None
      self._usb_has_frame.clear()
      self._usb_ready_for_next.set()

  def _web_enc_loop(self) -> None:
    """Async wireless MJPEG encoder thread so web JPEG encoding adds 0ms to the USB HUD loop."""
    try:
      from openpilot.common.hardware import COMMA_HARDWARE
      from openpilot.common.realtime import set_core_affinity
      if COMMA_HARDWARE:
        set_core_affinity([0, 2])
    except Exception:
      pass
    while not self._stop_event.is_set():
      if not self._web_has_frame.wait(0.3):
        continue
      if self._stop_event.is_set():
        break
      with self._web_slot_lock:
        job = self._web_pending_job
        self._web_pending_job = None
        self._web_has_frame.clear()
      if job is None:
        continue
      frame_img, quality, max_w, ts = job
      try:
        s_jpg = TurzxHudRenderer.encode_preview_jpeg_to_buf(
          frame_img,
          buf=self._web_enc_buf,
          quality=quality,
          subsampling=2,
          max_width=max_w,
        )
        with self._stream_lock:
          self._stream_jpeg = s_jpg
          self._stream_ts = ts
          self._stream_seq += 1
          self._stream_cond.notify_all()
      except Exception as exc:
        cloudlog.warning(f"turzx_hud web encode warning: {exc}")

  def _usb_send_loop(self) -> None:
    """Dedicated USB JPEG encoder + ACK-paced Bulk OUT thread: overlaps encode & USB transfer with next render."""
    while not self._stop_event.is_set():
      if not self._usb_has_frame.wait(0.25):
        continue
      if self._stop_event.is_set():
        break
      with self._usb_slot_lock:
        job = self._usb_pending_job
        self._usb_pending_job = None
        self._usb_has_frame.clear()
        # Wake render thread immediately so Frame N+1 renders while Frame N encodes + transmits!
        self._usb_ready_for_next.set()
      if job is None or not self.usb.is_connected:
        continue
      frame_img, p_size, quality, max_bytes, rotate_180, zone_keys = job
      t_send = time.perf_counter()
      try:
        if self._pad_canvas is None or self._pad_canvas.size != p_size:
          self._pad_canvas = Image.new("RGB", p_size, (0, 0, 0))
        jpg = encode_portrait_jpeg(
          frame_img,
          portrait_size=p_size,
          quality=quality,
          subsampling=2,
          max_bytes=max_bytes,
          rotate_180=rotate_180,
          buf=self._portrait_buf,
          pad_canvas=self._pad_canvas,
          zone_keys=zone_keys,
          zone_cache=self._portrait_zone_cache,
        )
        self.usb.send_jpeg(jpg)
        now_done = time.monotonic()
        usb_ms = (time.perf_counter() - t_send) * 1000.0
        with self._lock:
          self._usb_ms = usb_ms
          self._frames_sent += 1
          self._last_error = ""
          if self._last_send_done_mono > 0.0:
            dt_s = now_done - self._last_send_done_mono
            if 0.004 < dt_s < 2.0:
              inst_fps = 1.0 / dt_s
              self._live_fps = inst_fps if self._live_fps <= 0.1 else (self._live_fps * 0.78 + inst_fps * 0.22)
          self._last_send_done_mono = now_done
      except Exception as exc:
        with self._lock:
          self._last_error = str(exc)[:180]
          self._live_fps = 0.0
          self._last_send_done_mono = 0.0
        cloudlog.warning(f"turzx_hud usb send warning: {exc}")
        self._wake_event.set()

  def _compute_pacing(
    self,
    cfg: dict[str, Any],
    *,
    in_park_grace: bool,
    show_park: bool,
    camera_ar_active: bool = False,
  ) -> tuple[float, str]:
    """Compute smart adaptive frame interval: smooth cap in auto mode + early stepped thermal protection."""
    if in_park_grace:
      return 0.50, "주차 요약"
    if not self.telemetry.onroad:
      return 0.25, "오프로드 절전"
    if int(cfg["page"]) != 1 or show_park:
      return 0.20, "보조 페이지"
    if self.telemetry.standstill and self.telemetry.v_kph < 0.5:
      return 0.20, "정차 절전"
    req_fps = int(cfg.get("fps", 12))
    # With native NEON NV12 + 1x glow AR + async USB/web encoding, Camera AR comfortably runs up to 18 FPS on Core 5
    auto_cap = 18 if camera_ar_active else 24
    base_fps = auto_cap if req_fps == 0 else (min(18, max(1, req_fps)) if camera_ar_active else max(1, req_fps))
    temp_c = float(self.telemetry.max_temp_c)
    if temp_c >= 80.0:
      eff_fps = min(base_fps, 5)
      return 1.0 / max(1, eff_fps), f"고온 보호 {eff_fps}FPS"
    if temp_c >= 74.0:
      eff_fps = min(base_fps, 8)
      return 1.0 / max(1, eff_fps), f"고온 보호 {eff_fps}FPS"
    if temp_c >= 68.0:
      eff_fps = min(base_fps, 12)
      return 1.0 / max(1, eff_fps), f"온도 조절 {eff_fps}FPS"
    if camera_ar_active:
      return 1.0 / float(base_fps), f"카메라 AR {base_fps}FPS"
    if req_fps == 0:
      return 1.0 / float(base_fps), f"실시간 {base_fps}FPS"
    return 1.0 / float(base_fps), f"{base_fps} FPS"

  def _is_offroad(self) -> bool:
    try:
      return bool(self.params.get_bool("IsOffroad"))
    except Exception:
      return True

  def _is_e2e(self) -> bool:
    try:
      return not bool(self.params.get_bool("UseLanelines"))
    except Exception:
      return True

  def _run_loop(self) -> None:
    sm = None
    can_sock = None
    messaging_mod = None
    last_usb_probe_mono = 0.0
    last_usb_err_log_mono = -30.0
    last_meta_mono = -10.0
    last_ip_mono = -10.0
    cached_offroad = True
    cached_e2e = True
    cached_car_name = ""
    cached_device_ip = self._read_device_ip()
    cached_scc_bus = self._read_scc_bus()
    cached_ntune_all: dict[str, Any] = {}
    asleep = False
    last_usb_br = -1
    last_usb_br_mono = 0.0

    while not self._stop_event.is_set():
      try:
        frame_start = time.monotonic()
        cfg = self.get_config()
        if not cfg["enabled"]:
          self._clear_pending_usb_frame()
          if self.usb.is_connected:
            self.usb.close()
          with self._lock:
            self._live_fps = 0.0
            self._last_send_done_mono = 0.0
            self._pacing_mode = "OFF"
          sm = None
          can_sock = None
          self._side_tracker.reset()
          asleep = False
          self._wake_event.wait(0.5)
          self._wake_event.clear()
          continue

        if (frame_start - last_meta_mono) >= 1.0:
          cached_offroad = self._is_offroad()
          cached_e2e = self._is_e2e()
          cached_car_name = self._read_car_name()
          cached_scc_bus = self._read_scc_bus()
          cached_ntune_all = self._read_ntune_all()
          # In-car page switch trigger via Params("HudPageNext")
          try:
            if self.params is not None and self.params.get("HudPageNext"):
              next_pg = (int(cfg.get("page", 1)) % 6) + 1
              self.params.put("HudPageNext", "")
              cfg = self.set_config({"page": next_pg})
          except Exception:
            pass
          last_meta_mono = frame_start
        if (frame_start - last_ip_mono) >= 5.0:
          cached_device_ip = self._read_device_ip()
          last_ip_mono = frame_start

        offroad = cached_offroad
        if self._display_sched is not None:
          hud_tids = [t.native_id for t in (self._thread, self._usb_thread) if t is not None and t.native_id]
          self._display_sched.update(onroad=not offroad, tids=hud_tids)
        offroad_output = bool(cfg.get("offroad_output", False))
        now = frame_start
        if not offroad:
          if asleep or self._last_onroad_mono <= 0.0:
            self._batt_monitor.reset_trip()
          self._last_onroad_mono = now
          if asleep and self.usb.is_connected:
            try:
              self.usb.set_brightness(cfg["brightness"])
            except Exception:
              pass
          asleep = False
        elif offroad_output and asleep and self.usb.is_connected:
          try:
            self.usb.set_brightness(cfg["brightness"])
          except Exception:
            pass
          asleep = False

        with self._stream_lock:
          has_stream = self._stream_clients > 0
          stream_fps_cap = self._stream_fps_cap
          stream_quality = self._stream_quality
          stream_max_width = self._stream_max_width

        in_park_grace = offroad and (self._last_onroad_mono > 0.0) and ((now - self._last_onroad_mono) < 30.0) and bool(cfg["auto_park_summary"])
        if offroad and not in_park_grace and not offroad_output and not has_stream:
          self._clear_pending_usb_frame()
          if self.usb.is_connected and not asleep:
            self.usb.sleep_screen()
            asleep = True
          with self._lock:
            self._live_fps = 0.0
            self._last_send_done_mono = 0.0
            self._pacing_mode = "절전"
          sm = None
          can_sock = None
          self._side_tracker.reset()
          try:
            from openpilot.common.display_scheduling import malloc_trim_now
            malloc_trim_now()
          except Exception:
            pass
          self._wake_event.wait(1.0)
          self._wake_event.clear()
          continue

        if not self.usb.is_connected:
          self._clear_pending_usb_frame()
          # Do not block wireless web streaming with synchronous libusb open probes when offroad USB output is disabled,
          # and throttle probes to 15s while streaming so the live feed never freezes every 5s.
          skip_usb_probe = bool(has_stream and offroad and not in_park_grace and not offroad_output)
          probe_interval = 15.0 if has_stream else 2.0
          if (not skip_usb_probe) and (now - last_usb_probe_mono) >= probe_interval:
            last_usb_probe_mono = now
            hw_fps = 60 if int(cfg["fps"]) == 0 else int(cfg["fps"])
            if self.usb.open(brightness=cfg["brightness"], fps=hw_fps):
              with self._lock:
                self._last_error = ""
                self._live_fps = 0.0
                self._last_send_done_mono = 0.0
              if hasattr(cloudlog, "info"):
                cloudlog.info(
                  f"turzx_hud connected: {self.usb.product_name} fw={getattr(self.usb, 'firmware', '') or '?'}"
                )
            else:
              uerr = str(getattr(self.usb, "last_error", "") or "")
              with self._lock:
                self._last_error = uerr[:180]
              if uerr and (now - last_usb_err_log_mono) >= 10.0:
                cloudlog.warning(f"turzx_hud usb open failed: {uerr}")
                last_usb_err_log_mono = now
              if not has_stream:
                self._wake_event.wait(2.0)
                self._wake_event.clear()
                continue
          elif not has_stream:
            self._wake_event.wait(0.5)
            self._wake_event.clear()
            continue

        # ACK-Paced 1:1 Lockstep when USB HUD is attached (skip wait when streaming wireless-only)
        usb_active = self.usb.is_connected and not (offroad and not in_park_grace and not offroad_output)
        if usb_active:
          if not self._usb_ready_for_next.wait(0.25):
            continue
          if self._stop_event.is_set():
            continue
        frame_start = time.monotonic()
        now = frame_start

        if sm is None:
          if messaging_mod is None:
            import openpilot.cereal.messaging as messaging_mod
          from openpilot.selfdrive.controls.neokii.quiet_sub import make_quiet_submaster
          sm = make_quiet_submaster(messaging_mod, HUD_SERVICES)
        if can_sock is None and messaging_mod is not None:
          try:
            can_sock = messaging_mod.sub_sock("can", conflate=False)
          except Exception:
            can_sock = None

        sm.update(0)

        # Drain recent CAN packets: Bus 0 BMS on all pages (trip SOC tracking), Bus 1 multi-radar on Page 1 only
        raw_can_batch: list[bytes] = []
        if can_sock is not None and messaging_mod is not None:
          try:
            drained = messaging_mod.drain_sock_raw(can_sock)
            if drained:
              raw_can_batch = drained[-120:]
          except Exception:
            raw_can_batch = []

        t0 = time.perf_counter()
        with self._lock:
          self.telemetry.update_from_messages(
            onroad=not offroad,
            car_name=cached_car_name,
            is_e2e=cached_e2e,
            device_ip=cached_device_ip,
            scc_bus=cached_scc_bus,
            car_state=sm["carState"] if sm.alive["carState"] else None,
            controls_state=sm["controlsState"] if sm.alive["controlsState"] else None,
            selfdrive_state=sm["selfdriveState"] if sm.alive["selfdriveState"] else None,
            long_plan=sm["longitudinalPlan"] if sm.alive["longitudinalPlan"] else None,
            radar_state=sm["radarState"] if sm.alive["radarState"] else None,
            car_control=sm["carControl"] if sm.alive["carControl"] else None,
            car_output=sm["carOutput"] if sm.alive["carOutput"] else None,
            vehicle_params=sm["vehicleParameters"] if sm.alive["vehicleParameters"] else None,
            device_state=sm["deviceState"] if sm.alive["deviceState"] else None,
            peripheral_state=sm["peripheralState"] if sm.alive["peripheralState"] else None,
            navi_data=sm["naviData"] if sm.alive["naviData"] else None,
            driving_model=sm["drivingModelData"] if sm.alive["drivingModelData"] else None,
            model_v2=sm["modelV2"] if sm.alive["modelV2"] else None,
            extrinsics_calib=sm["extrinsicsCalibration"] if ("extrinsicsCalibration" in sm.alive and sm.alive["extrinsicsCalibration"]) else None,
            gps_ext=sm["gpsLocationExternal"] if ("gpsLocationExternal" in sm.alive and sm.alive["gpsLocationExternal"]) else None,
            gps_int=sm["gpsLocation"] if ("gpsLocation" in sm.alive and sm.alive["gpsLocation"]) else None,
            now_mono=now,
          )
          show_park = in_park_grace or (bool(cfg["auto_park_summary"]) and self.telemetry.gear == "P" and not offroad)
          decode_side_radar = int(cfg["page"]) == 1 and not show_park
          if raw_can_batch and messaging_mod is not None:
            for raw in raw_can_batch:
              try:
                evt = messaging_mod.log_from_bytes(raw)
                for msg in evt.can:
                  if msg.src == 0 and msg.address in EV4_BATT_CAN_ADDRS:
                    self._batt_monitor.feed_frame(0, msg.address, bytes(msg.dat), now)
                  elif decode_side_radar and msg.src == 1 and ((0x235 <= msg.address <= 0x248) or (0x3A5 <= msg.address <= 0x3C4)):
                    self._side_tracker.feed_frame(1, msg.address, bytes(msg.dat), now)
                  elif msg.src == 1 and msg.address == 0x380 and len(msg.dat) == 24:
                    d380 = bytes(msg.dat)
                    self.telemetry._bus1_380_section = (int(d380[10]) == 0x10)
                    l380 = int(d380[12])
                    self.telemetry._bus1_380_limit = l380 if (10 <= l380 <= 160) else 0
                    self.telemetry._bus1_380_until = now + 2.5
              except Exception:
                continue
          self._batt_monitor.sync_from_shm(now, min_interval=0.4)
          self._batt_monitor.apply_to_telemetry(self.telemetry)
          self.telemetry.apply_ev4_adas_navi(read_ev4_adas_navi_shm())
          self.telemetry.apply_navi_tbt(read_navi_nda_status_shm())
          self.telemetry.apply_cits_stop_status(read_cits_stop_status_shm())
          self.telemetry.apply_ev4_atc_status(read_ev4_atc_status_shm())
          try:
            from openpilot.selfdrive.controls.neokii.turzx_ffsd import apply_ffsd_perception_to_state, read_ffsd_perception_shm
            if bool(cfg.get("ffsd_vision", True)):
              _fp = read_ffsd_perception_shm()
              if _fp is not None:
                apply_ffsd_perception_to_state(self.telemetry, _fp)
                self.telemetry.ffsd_vision_state = str(_fp.get("state") or "active")
              else:
                self.telemetry.ffsd_objects = []
                self.telemetry.ffsd_vision_state = "idle"
            else:
              self.telemetry.ffsd_objects = []
              self.telemetry.ffsd_vision_state = "disabled"
          except Exception:
            pass
          self._update_osm_map_matched(cfg, now)
          if decode_side_radar:
            curv_live = self.telemetry.curvature if abs(self.telemetry.curvature) > 1e-5 else self.telemetry.desired_curvature
            self.telemetry.side_vehicles = self._side_tracker.get_side_vehicles(
              v_ego_ms=self.telemetry.v_kph / 3.6,
              curvature=curv_live,
              lead_present=self.telemetry.lead_present,
              lead_d_rel=self.telemetry.lead_d_rel,
              lead_v_ms=self.telemetry.lead_v_kph / 3.6,
              now_mono=now,
            )
            self.telemetry.oncoming_vehicles = self._side_tracker.get_oncoming_vehicles(
              v_ego_ms=self.telemetry.v_kph / 3.6,
              curvature=curv_live,
              now_mono=now,
            )
            # Pure-radar cross-traffic estimation (0 vision CPU) -> inject into ffsd_objects as cross_car
            try:
              ct_est = getattr(self, "_cross_traffic_est", None)
              if ct_est is None:
                from openpilot.selfdrive.controls.neokii.cross_traffic import CrossTrafficEstimator
                ct_est = CrossTrafficEstimator()
                self._cross_traffic_est = ct_est
              raw_tracks = self._side_tracker.get_raw_tracks(now) if hasattr(self, "_side_tracker") and hasattr(self._side_tracker, "get_raw_tracks") else []
              yaw_r = float(getattr(self.telemetry, "yaw_rate_rad_s", 0.0) or 0.0)
              ct_hits = ct_est.update(
                now_s=now,
                v_ego=self.telemetry.v_kph / 3.6,
                yaw_rate_rad_s=yaw_r,
                steer_angle_deg=float(getattr(self.telemetry, "act_angle_deg", 0.0) or 0.0),
                tracks=raw_tracks,
              )
              existing = [o for o in (self.telemetry.ffsd_objects or []) if not (isinstance(o, dict) and o.get("source") == "radar" and o.get("kind") == "cross_car")]
              if ct_hits:
                mapped_ct = [
                  {
                    "id": h["id"],
                    "x": h["d_rel"],
                    "y": round(-float(h["y_rel"]), 2),  # negate left-positive -> right-positive for turzx_ffsd
                    "kind": h["kind"],
                    "facing": h["facing"],
                    "v_lat": h["v_lat"],
                    "source": "radar",
                  }
                  for h in ct_hits
                ]
                existing.extend(mapped_ct)
              self.telemetry.ffsd_objects = existing
            except Exception:
              pass

          # Camera AR acquisition with thermal auto-fallback hysteresis (75°C↑ -> BEV, <=70°C -> AR)
          want_cam_ar = (str(cfg.get("center_mode", "bev")) == "camera_ar") and int(cfg["page"]) == 1 and not show_park
          dev_temp_c = _finite(self.telemetry.max_temp_c, 0.0)
          if dev_temp_c >= AR_THERMAL_FALLBACK_ON_C:
            self._ar_thermal_fallback = True
          elif dev_temp_c <= AR_THERMAL_FALLBACK_OFF_C:
            self._ar_thermal_fallback = False

          cam_frame_ar: Image.Image | None = None
          if want_cam_ar:
            if offroad:
              self._cam_reader.reset_frame()
              self._camera_ar_active = False
              self._camera_ar_fallback_reason = "오프로드 대기 (BEV)"
            elif self._ar_thermal_fallback:
              self._cam_reader.reset_frame()
              self._camera_ar_active = False
              self._camera_ar_fallback_reason = f"고온 {dev_temp_c:.0f}°C↑ BEV 자동 복귀"
            else:
              cam_frame_ar = self._cam_reader.read_frame(now)
              if cam_frame_ar is not None:
                self.telemetry.ar_cam_src_size = self._cam_reader.last_src_size
                self._camera_ar_active = True
                self._camera_ar_fallback_reason = ""
              else:
                self._camera_ar_active = False
                self._camera_ar_fallback_reason = "카메라 프레임 대기 (BEV)"
          else:
            if self._camera_ar_active:
              self._cam_reader.reset_frame()
            self._camera_ar_active = False
            self._camera_ar_fallback_reason = ""

          summary_data = self._current_summary_data() if (int(cfg["page"]) == 4 or show_park) else None
          renderer = self._get_renderer()
          img = renderer.render(
            self.telemetry, cfg, cached_ntune_all, summary_data,
            show_park_summary=show_park,
            camera_frame=cam_frame_ar,
          )
          if usb_active and (now - last_usb_br_mono) >= 0.5:
            eff_br = renderer.compute_auto_brightness(self.telemetry, cfg)
            if eff_br != last_usb_br:
              try:
                self.usb.set_brightness(eff_br)
                last_usb_br = eff_br
                last_usb_br_mono = now
              except Exception:
                pass
          usb_job: tuple[Image.Image, tuple[int, int], int, int, bool, Any] | None = None
          web_job: tuple[Image.Image, int, int, float] | None = None
          if usb_active:
            usb_job = (
              img.copy(),
              self.usb.portrait_size,
              64 if self._camera_ar_active else 78,
              145_000 if self._camera_ar_active else 900_000,
              bool(cfg["rotate_180"]),
              renderer.last_p1_zone_keys,
            )
          render_ms = (time.perf_counter() - t0) * 1000.0
          interval, pacing_mode = self._compute_pacing(
            cfg,
            in_park_grace=in_park_grace,
            show_park=show_park,
            camera_ar_active=self._camera_ar_active,
          )
          if self._camera_ar_fallback_reason and want_cam_ar and not offroad:
            pacing_mode = self._camera_ar_fallback_reason
          if not usb_active and has_stream:
            eff_fps = min(stream_fps_cap, 10) if (offroad and not in_park_grace) else (5 if self.telemetry.max_temp_c >= 75.0 else stream_fps_cap)
            interval = 1.0 / max(1, eff_fps)
            pacing_mode = f"무선 {eff_fps}fps"
          self._render_ms = render_ms
          self._pacing_mode = pacing_mode
          # Hand off wireless MJPEG stream frame to async web encoder thread (0ms impact on USB HUD loop!)
          with self._stream_lock:
            stream_active_now = self._stream_clients > 0
          if stream_active_now:
            web_job = (img.copy(), stream_quality, stream_max_width, now)
          # Only encode secondary web preview JPEG while a client has recently requested it (saves ~22ms/s idle!)
          elif self._last_preview_req_mono > 0.0 and (now - self._last_preview_req_mono) < 15.0 and (now - self._preview_ts) >= 1.0:
            self._preview_jpeg = renderer.encode_preview_jpeg(img, quality=78, subsampling=2, max_width=960)
            self._preview_ts = now

        # Hand off frame to async web MJPEG encoder (latest-wins, non-blocking)
        if web_job is not None:
          with self._web_slot_lock:
            self._web_pending_job = web_job
            self._web_has_frame.set()

        # Hand off frame to dedicated USB JPEG encoder + Bulk OUT thread (overlaps encode + transfer with next render!)
        if usb_job is not None:
          with self._usb_slot_lock:
            self._usb_pending_job = usb_job
            self._usb_ready_for_next.clear()
            self._usb_has_frame.set()

        if interval > 0.0:
          elapsed = time.monotonic() - frame_start
          rem = interval - elapsed
          if usb_active and rem < 0.008:
            # Always give Core 5 a brief breather sleep so HUD never pins a big core at 100% continuously
            rem = 0.008
          if rem > 0.002:
            self._wake_event.wait(rem)
            self._wake_event.clear()
      except Exception as exc:
        with self._lock:
          self._last_error = str(exc)[:180]
        cloudlog.warning(f"turzx_hud loop warning: {exc}")
        self._wake_event.wait(1.0)
        self._wake_event.clear()
