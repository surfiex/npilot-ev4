#!/usr/bin/env python3
from __future__ import annotations

from collections import deque
from datetime import datetime
from io import BytesIO
import json
import math
import os
import tempfile
import threading
import time
from typing import Any

from PIL import Image, ImageDraw, ImageFont

from openpilot.common.basedir import BASEDIR
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.neokii.drive_summary import list_summaries, read_summary
from openpilot.selfdrive.controls.neokii.turzx_usb import TurzxUsbDevice, encode_portrait_jpeg
from openpilot.selfdrive.controls.ntune import CONF_PATH, NTUNE_GROUPS, ntune_read_group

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
  "safety_overlay": True,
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
  "naviData",
  "drivingModelData",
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


def normalize_hud_config(raw: dict[str, Any], base: dict[str, Any] | None = None) -> dict[str, Any]:
  if not isinstance(raw, dict):
    raise ValueError("HUD config must be a JSON object")
  out = dict(base if base is not None else HUD_CONFIG_DEFAULTS)

  if "enabled" in raw:
    out["enabled"] = _parse_bool(raw["enabled"])
  if "page" in raw:
    if isinstance(raw["page"], bool):
      raise ValueError("Invalid page number")
    try:
      page = int(raw["page"])
    except (TypeError, ValueError) as exc:
      raise ValueError("Invalid page number") from exc
    if page not in (1, 2, 3):
      raise ValueError("page must be 1, 2, or 3")
    out["page"] = page
  if "theme" in raw:
    theme = str(raw["theme"]).strip().lower()
    if theme not in ("dark", "light", "auto"):
      raise ValueError("theme must be 'dark', 'light', or 'auto'")
    out["theme"] = theme
  if "brightness" in raw:
    if isinstance(raw["brightness"], bool):
      raise ValueError("Invalid brightness")
    try:
      bright = int(raw["brightness"])
    except (TypeError, ValueError) as exc:
      raise ValueError("Invalid brightness") from exc
    out["brightness"] = max(10, min(100, bright))
  if "fps" in raw:
    if isinstance(raw["fps"], bool):
      raise ValueError("Invalid fps")
    try:
      fps = int(raw["fps"])
    except (TypeError, ValueError) as exc:
      raise ValueError("Invalid fps") from exc
    if fps not in (10, 15, 20):
      raise ValueError("fps must be 10, 15, or 20")
    out["fps"] = fps
  if "rotate_180" in raw:
    out["rotate_180"] = _parse_bool(raw["rotate_180"])
  if "auto_park_summary" in raw:
    out["auto_park_summary"] = _parse_bool(raw["auto_park_summary"])
  if "safety_overlay" in raw:
    out["safety_overlay"] = _parse_bool(raw["safety_overlay"])
  return out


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
        return normalize_hud_config(loaded)
    except Exception:
      pass
  return dict(HUD_CONFIG_DEFAULTS)


def save_hud_config(updates: dict[str, Any], conf_path: str | None = None) -> dict[str, Any]:
  current = load_hud_config(conf_path)
  updated = normalize_hud_config(updates, current)
  _atomic_write_json(get_hud_config_path(conf_path), updated)
  return updated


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

    self.cam_limit_kph = 0
    self.cam_dist_m = 0
    self.road_limit_kph = 0
    self.road_name = ""

    self.lead_present = False
    self.lead_radar = False
    self.lead_d_rel = 0.0
    self.lead_v_kph = 0.0
    self.gap_bars = 3
    self.time_gap_s: float | None = None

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
    car_state: Any = None,
    controls_state: Any = None,
    selfdrive_state: Any = None,
    long_plan: Any = None,
    radar_state: Any = None,
    car_control: Any = None,
    car_output: Any = None,
    vehicle_params: Any = None,
    device_state: Any = None,
    navi_data: Any = None,
    driving_model: Any = None,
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

    if car_control is not None:
      self.enabled = bool(getattr(car_control, "enabled", False))
      self.lat_active = bool(getattr(car_control, "latActive", False))
      self.long_active = bool(getattr(car_control, "longActive", False))
    elif selfdrive_state is not None:
      self.enabled = bool(getattr(selfdrive_state, "enabled", False))
      self.lat_active = self.enabled
      self.long_active = self.enabled

    if car_state is not None:
      v_ego = max(0.0, _finite(getattr(car_state, "vEgo", 0.0), 0.0))
      v_clu = _finite(getattr(car_state, "vEgoCluster", 0.0), 0.0)
      self.v_kph = (v_clu if v_clu > 0.1 else v_ego) * 3.6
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
        if nav_lim > 0:
          self.cam_limit_kph = nav_lim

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
      if active_n > 0:
        cam_lim = int(_finite(getattr(navi_data, "camLimitSpeed", 0), 0))
        cam_dist = int(_finite(getattr(navi_data, "camLimitSpeedLeftDist", 0), 0))
        self.cam_limit_kph = cam_lim if cam_lim > 0 else self.cam_limit_kph
        self.cam_dist_m = max(0, cam_dist)
        self.road_limit_kph = max(0, int(_finite(getattr(navi_data, "roadLimitSpeed", 0), 0)))
        self.road_name = _decode_str(getattr(navi_data, "currentRoadName", ""))
      else:
        self.cam_dist_m = 0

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

    if driving_model is not None:
      path = getattr(driving_model, "path", None)
      if path is not None:
        yc = getattr(path, "yCoefficients", None)
        if yc is not None:
          try:
            self.path_y_coeffs = [_finite(v, 0.0) for v in list(yc)[:4]]
          except Exception:
            pass
      lm = getattr(driving_model, "laneLineMeta", None)
      if lm is not None:
        self.lane_left_y = _finite(getattr(lm, "leftY", -1.75), -1.75)
        self.lane_right_y = _finite(getattr(lm, "rightY", 1.75), 1.75)
        self.lane_left_prob = max(0.0, min(1.0, _finite(getattr(lm, "leftProb", 0.7), 0.7)))
        self.lane_right_prob = max(0.0, min(1.0, _finite(getattr(lm, "rightProb", 0.7), 0.7)))

    if radar_state is not None:
      l1 = getattr(radar_state, "leadOne", None)
      if l1 is not None and bool(getattr(l1, "present", False)):
        self.lead_present = True
        self.lead_radar = bool(getattr(l1, "radar", False))
        self.lead_d_rel = max(0.0, _finite(getattr(l1, "dRel", 0.0), 0.0))
        self.lead_v_kph = max(0.0, _finite(getattr(l1, "vLead", 0.0), 0.0) * 3.6)
        v_ms = self.v_kph / 3.6
        self.time_gap_s = (self.lead_d_rel / v_ms) if v_ms > 5.0 else None
      else:
        self.lead_present = False
        self.lead_radar = False
        self.lead_d_rel = 0.0
        self.lead_v_kph = 0.0
        self.time_gap_s = None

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
      if self.lat_active and not self.steer_pressed and self.v_kph > 36.0 and abs(self.desired_curvature) < 0.0005:
        self.trace_straight_err.append(self.act_angle_deg - self.angle_offset_avg_deg)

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

  def has_safety_alert(self) -> tuple[str, str, int] | None:
    if self.fcw:
      return ("critical", "전방 충돌 주의! 감속 준비", 0)
    if self.steer_fault:
      return ("critical", "조향 제어 일시 해제 — 직접 조향하세요", 0)
    if self.tpms_enabled:
      for lbl, p in (("앞좌", self.tpms_fl), ("앞우", self.tpms_fr), ("뒤좌", self.tpms_rl), ("뒤우", self.tpms_rr)):
        if 0.0 < p < 31.0:
          return ("warn", f"타이어 공기압 저압 ({lbl} {p:.0f} PSI)", 0)
    if self.cam_limit_kph > 0 and self.cam_dist_m > 0:
      curve_txt = f" · 커브 목표 {self.curve_kph:.0f} km/h" if self.curve_kph > 0 else ""
      return ("cam", f"전방 단속카메라 {self.cam_limit_kph} km/h · {self.cam_dist_m}m 남음{curve_txt}", self.cam_limit_kph)
    return None


class TurzxHudRenderer:
  """Ultra-lightweight 1920x462 Pillow vector renderer for TURZX 9.2" HUD."""

  def __init__(self) -> None:
    self._font_paths = self._discover_fonts()
    self._fonts: dict[tuple[int, bool], ImageFont.FreeTypeFont | ImageFont.ImageFont] = {}
    self._bg_cache: dict[tuple[str, str], Image.Image] = {}
    self._preview_buf = BytesIO()

  def _discover_fonts(self) -> tuple[str | None, str | None]:
    fonts_dir = os.path.join(BASEDIR, "openpilot", "selfdrive", "assets", "fonts")
    kr_custom = os.path.join(fonts_dir, "NotoSansKR-Custom.ttf")
    kr_cjk = os.path.join(fonts_dir, "NotoSansCJKkr-Regular.otf")
    bold_cands = [
      r"C:\Windows\Fonts\malgunbd.ttf",
      kr_custom,
      kr_cjk,
      os.path.join(fonts_dir, "Inter-Bold.ttf"),
      "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
    ]
    reg_cands = [
      r"C:\Windows\Fonts\malgun.ttf",
      kr_custom,
      kr_cjk,
      os.path.join(fonts_dir, "Inter-Regular.ttf"),
      "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
    ]
    bold = next((p for p in bold_cands if os.path.isfile(p)), None)
    reg = next((p for p in reg_cands if os.path.isfile(p)), bold)
    return bold, reg

  def _font(self, size: int, bold: bool = False):
    key = (int(size), bool(bold))
    cached = self._fonts.get(key)
    if cached is not None:
      return cached
    path = self._font_paths[0] if bold else self._font_paths[1]
    if path:
      try:
        fo = ImageFont.truetype(path, size)
        self._fonts[key] = fo
        return fo
      except Exception:
        pass
    fo = ImageFont.load_default()
    self._fonts[key] = fo
    return fo

  @staticmethod
  def resolve_theme(theme_cfg: str) -> str:
    if theme_cfg in ("dark", "light"):
      return theme_cfg
    hour = datetime.now().hour
    return "light" if 7 <= hour < 19 else "dark"

  @staticmethod
  def _palette(theme: str) -> dict[str, str]:
    if theme == "light":
      return {
        "bg": "#F4F6FA",
        "card": "#FFFFFF",
        "card2": "#EEF2F7",
        "border": "#D2DCE8",
        "text": "#0F172A",
        "sub": "#475569",
        "muted": "#64748B",
        "accent": "#2563EB",
        "accent_soft": "#DBEAFE",
        "green": "#059669",
        "green_soft": "#D1FAE5",
        "amber": "#D97706",
        "amber_soft": "#FEF3C7",
        "red": "#DC2626",
        "red_soft": "#FEE2E2",
        "road": "#E2E8F0",
        "lane": "#334155",
        "track": "#DCE4F0",
      }
    return {
      "bg": "#0B101A",
      "card": "#131B2B",
      "card2": "#192338",
      "border": "#24324D",
      "text": "#F8FAFC",
      "sub": "#94A3B8",
      "muted": "#64748B",
      "accent": "#00E5FF",
      "accent_soft": "#0B2E3F",
      "green": "#10B981",
      "green_soft": "#0B3228",
      "amber": "#F59E0B",
      "amber_soft": "#3B280D",
      "red": "#EF4444",
      "red_soft": "#3F1219",
      "road": "#0E1626",
      "lane": "#64748B",
      "track": "#223049",
    }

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
    pad_x: int = 12,
    pad_y: int = 4,
    bold: bool = True,
  ) -> int:
    fo = self._font(size, bold=bold)
    bb = d.textbbox((0, 0), text, font=fo)
    rw = (bb[2] - bb[0]) + pad_x * 2
    rh = (bb[3] - bb[1]) + pad_y * 2 + 2
    d.rounded_rectangle((x, y, x + rw, y + rh), radius=rh // 2, fill=bg, outline=border, width=1 if border else 0)
    d.text((x + pad_x, y + pad_y - 2), text, fill=fg, font=fo)
    return rw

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
  ) -> None:
    d.text((x + w, y - 1), val_text, fill=val_c, font=self._font(16, bold=True), anchor="ra")
    by = y + 25
    fw = max(10, int(w * max(0.0, min(1.0, frac))))
    d.rounded_rectangle((x, by, x + fw, by + 12), radius=6, fill=fill_c)

  def _cached_base(self, key: str, theme: str, builder: Any) -> Image.Image:
    cache_key = (key, theme)
    cached = self._bg_cache.get(cache_key)
    if cached is not None:
      return cached.copy()
    pal = self._palette(theme)
    im = Image.new("RGB", (HUD_W, HUD_H), pal["bg"])
    d = ImageDraw.Draw(im)
    builder(d, pal)
    self._bg_cache[cache_key] = im
    return im.copy()

  def _build_p1_base(self, d: ImageDraw.ImageDraw, pal: dict[str, str]) -> None:
    for box in ((16, 14, 548, 448), (562, 14, 1358, 448), (1372, 14, 1904, 448)):
      d.rounded_rectangle(box, radius=16, fill=pal["card"], outline=pal["border"], width=2)
    d.text((42, 232), "km/h", fill=pal["sub"], font=self._font(20, bold=True))
    d.rounded_rectangle((574, 26, 1346, 382), radius=12, fill=pal["road"])
    d.line((590, 94, 1330, 94), fill=pal["border"], width=2)
    car_cx, car_cy = 1546, 214
    d.rounded_rectangle((car_cx - 56, car_cy - 118, car_cx + 56, car_cy + 118), radius=34, fill=pal["card2"], outline=pal["sub"], width=2)
    d.rounded_rectangle((car_cx - 40, car_cy - 68, car_cx + 40, car_cy + 58), radius=18, fill=pal["bg"], outline=pal["border"], width=1)
    for tx, wy in ((car_cx - 144, car_cy - 86), (car_cx + 76, car_cy - 86), (car_cx - 144, car_cy + 46), (car_cx + 76, car_cy + 46)):
      d.text((tx + 2, wy + 26), "PSI", fill=pal["muted"], font=self._font(11, bold=True))

  def _build_p2_base(self, d: ImageDraw.ImageDraw, pal: dict[str, str]) -> None:
    for box in ((18, 14, 602, 448), (616, 14, 1304, 448), (1318, 14, 1902, 448)):
      d.rounded_rectangle(box, radius=16, fill=pal["card"], outline=pal["border"], width=2)
    # Left column static labels & tracks
    d.text((38, 28), "조향 매칭 (목표 vs 실제)", fill=pal["text"], font=self._font(21, bold=True))
    for sy, slbl in ((74, "목표 조향각 (desired)"), (122, "실제 조향각 (actual)"), (272, "실제 조향 토크 / 최대 권한 (angleMaxTorque)")):
      d.text((38, sy), slbl, fill=pal["sub"], font=self._font(15, bold=True))
      d.rounded_rectangle((38, sy + 25, 582, sy + 37), radius=6, fill=pal["track"])
    d.text((38, 178), "운전자 개입 토크 vs 최소 기준", fill=pal["sub"], font=self._font(15, bold=True))
    d.rounded_rectangle((38, 210, 582, 230), radius=8, fill=pal["track"])
    for idx, klbl in enumerate(("반응속도 (Rate)", "경로강도 (Path)", "학습 조향비", "직진 보정 (Yaw)")):
      cx = 38 + (idx % 2) * 276
      cy = 334 + (idx // 2) * 50
      d.rounded_rectangle((cx, cy, cx + 266, cy + 42), radius=10, fill=pal["card2"], outline=pal["border"], width=1)
      d.text((cx + 12, cy + 11), klbl, fill=pal["sub"], font=self._font(13, bold=False))
    # Center column static headers, charts & grids
    d.text((636, 28), "실시간 추종 파형 (최근 10초)", fill=pal["text"], font=self._font(21, bold=True))
    for box, title in (
      ((636, 72, 1284, 224), "조향각 (°) — 목표(파랑/시안) vs 실제(그린)"),
      ((636, 238, 1284, 390), "가감속 (m/s²) — 목표(aTarget) vs 실제(aEgo)"),
    ):
      x0, y0, x1, y1 = box
      d.rounded_rectangle(box, radius=12, fill=pal["card2"], outline=pal["border"], width=1)
      for k in (0.28, 0.54, 0.80):
        gy = int(y0 + (y1 - y0) * k)
        d.line((x0 + 10, gy, x1 - 10, gy), fill=pal["border"], width=1)
      d.text((x0 + 14, y0 + 8), title, fill=pal["sub"], font=self._font(14, bold=True))
    d.rounded_rectangle((636, 402, 1284, 436), radius=10, fill=pal["card2"], outline=pal["border"], width=1)
    # Right column static headers & SCC row boxes
    d.text((1338, 28), "종방향 (SCC) 설정 vs 실제", fill=pal["text"], font=self._font(21, bold=True))
    scc_labels = ("정차 거리 (stopDistance)", "차간 거리 (followFactor)", "정차 감속률 (stoppingDecel)", "커브 감속 (curveFactor)", "응답지연 / 감속부드러움")
    for idx, slbl in enumerate(scc_labels):
      ry = 76 + idx * 62
      d.rounded_rectangle((1336, ry, 1884, ry + 54), radius=11, fill=pal["card2"], outline=pal["border"], width=1)
      d.text((1350, ry + 7), slbl, fill=pal["sub"], font=self._font(13, bold=True))

  def _build_p3_base(self, d: ImageDraw.ImageDraw, pal: dict[str, str]) -> None:
    for box in ((18, 14, 570, 448), (586, 14, 1268, 448), (1284, 14, 1902, 448)):
      d.rounded_rectangle(box, radius=16, fill=pal["card"], outline=pal["border"], width=2)
    d.text((38, 28), "PAGE 3 · 실시간 주행 리포트", fill=pal["text"], font=self._font(21, bold=True))
    for idx, klbl in enumerate(("주행 시간", "주행 거리", "오토파일럿 비율", "운전자 개입")):
      kx = 36 + (idx % 2) * 262
      ky = 102 + (idx // 2) * 164
      d.rounded_rectangle((kx, ky, kx + 248, ky + 148), radius=12, fill=pal["card2"], outline=pal["border"], width=1)
      d.text((kx + 16, ky + 16), klbl, fill=pal["sub"], font=self._font(15, bold=True))
    d.text((606, 28), "속도대별 조향 품질 & 종방향 지표", fill=pal["text"], font=self._font(21, bold=True))
    for ht, hx in (("구간", 616), ("시간", 786), ("각도오차", 884), ("직진편향", 1004), ("진동/분", 1136)):
      d.text((hx, 76), ht, fill=pal["muted"], font=self._font(14, bold=True))
    d.line((606, 102, 1248, 102), fill=pal["border"], width=1)
    d.rounded_rectangle((606, 356, 1248, 430), radius=11, fill=pal["card2"], outline=pal["border"], width=1)
    d.text((1304, 28), "실시간 AI 튜닝 진단 힌트", fill=pal["text"], font=self._font(21, bold=True))
    d.rounded_rectangle((1302, 390, 1884, 434), radius=10, fill=pal["accent_soft"], outline=pal["accent"], width=1)
    d.text((1318, 402), "시동 OFF 시 약 3.5KB 요약 JSON 자동 저장 → AGY 바로 분석", fill=pal["accent"], font=self._font(14, bold=True))

  def _build_park_base(self, d: ImageDraw.ImageDraw, pal: dict[str, str]) -> None:
    d.rounded_rectangle((18, 14, HUD_W - 18, HUD_H - 14), radius=16, fill=pal["card"], outline=pal["border"], width=2)
    d.text((58, 128), "P", fill=pal["amber"], font=self._font(148, bold=True))
    d.line((192, 108, 192, 356), fill=pal["border"], width=2)
    d.text((224, 134), "주행 요약", fill=pal["text"], font=self._font(36, bold=True))
    d.text((224, 186), "TRIP SUMMARY", fill=pal["sub"], font=self._font(20, bold=True))
    for idx, lbl in enumerate(("주행 시간", "주행 거리", "오토파일럿", "정차 횟수")):
      tx = 474 + idx * 246
      d.rounded_rectangle((tx, 118, tx + 226, 336), radius=16, fill=pal["card2"], outline=pal["border"], width=1)
      d.text((tx + 24, 152), lbl, fill=pal["sub"], font=self._font(18, bold=True))
    d.rounded_rectangle((1480, 118, 1872, 336), radius=16, fill=pal["card2"], outline=pal["border"], width=1)

  def _draw_safety_overlay(self, d: ImageDraw.ImageDraw, alert: tuple[str, str, int], pal: dict[str, str]) -> None:
    level, msg, cam_lim = alert
    is_crit = level == "critical"
    bg = pal["red_soft"] if is_crit else pal["amber_soft"]
    bd = pal["red"] if is_crit else pal["amber"]
    fg = "#FECACA" if (is_crit and pal["bg"].startswith("#0")) else pal["text"]
    d.rounded_rectangle((18, 8, HUD_W - 18, 52), radius=12, fill=bg, outline=bd, width=2)
    tx = 30 + self._pill(d, 30, 15, "안전 경고" if is_crit else "카메라 주의", bd, "#FFFFFF", None, size=14, pad_x=10, pad_y=3) + 12
    if cam_lim > 0:
      d.ellipse((tx, 13, tx + 34, 47), fill="#FFFFFF", outline=pal["red"], width=4)
      ltxt = str(cam_lim)
      fo = self._font(14, bold=True)
      bb = d.textbbox((0, 0), ltxt, font=fo)
      d.text((tx + 17 - (bb[2] - bb[0]) // 2, 20), ltxt, fill="#0F172A", font=fo)
      tx += 44
    d.text((tx, 18), msg, fill=fg, font=self._font(19, bold=True))

  def render(
    self,
    st: HudTelemetryState,
    config: dict[str, Any],
    ntune_all: dict[str, dict[str, float]] | None = None,
    summary_data: dict[str, Any] | None = None,
    *,
    show_park_summary: bool = False,
  ) -> Image.Image:
    theme = self.resolve_theme(str(config.get("theme", "auto")))
    pal = self._palette(theme)

    if show_park_summary and bool(config.get("auto_park_summary", True)):
      return self._render_park_summary(st, pal, theme, summary_data)

    page = int(config.get("page", 1))
    safety_alert = st.has_safety_alert() if bool(config.get("safety_overlay", True)) else None

    if page == 2:
      im = self._render_page2(st, pal, theme, ntune_all or {})
      if safety_alert is not None:
        self._draw_safety_overlay(ImageDraw.Draw(im), safety_alert, pal)
      return im

    if page == 3:
      im = self._render_page3(st, pal, theme, summary_data)
      if safety_alert is not None:
        self._draw_safety_overlay(ImageDraw.Draw(im), safety_alert, pal)
      return im

    return self._render_page1(st, pal, theme)

  def _render_page1(self, st: HudTelemetryState, pal: dict[str, str], theme: str) -> Image.Image:
    im = self._cached_base("p1", theme, self._build_p1_base)
    d = ImageDraw.Draw(im)

    # --- LEFT ZONE: Mode pills, Speed, Cruise, Curve, SpeedCam ---
    x = 36
    x += self._pill(d, x, 32, "E2E" if st.is_e2e else "차선인식", pal["green_soft"], pal["green"], pal["green"], size=15) + 8
    x += self._pill(
      d, x, 32,
      "RADAR" if (st.lead_radar or not st.lead_present) else "비전",
      pal["accent_soft"], pal["accent"], pal["accent"], size=15,
    ) + 10
    d.rounded_rectangle((x, 31, x + 36, 65), radius=9, fill=pal["card2"], outline=pal["border"], width=1)
    d.text((x + 10, 35), st.gear or "-", fill=pal["green"] if st.gear == "D" else pal["text"], font=self._font(21, bold=True))

    d.text((34, 96), f"{int(round(st.v_kph))}", fill=pal["text"], font=self._font(114, bold=True))

    # Cruise SET & Curve cards
    cx0 = 286
    d.rounded_rectangle((cx0, 114, 526, 178), radius=12, fill=pal["card2"], outline=pal["green"] if st.enabled else pal["border"], width=2)
    d.text((cx0 + 16, 122), "크루즈 설정", fill=pal["sub"], font=self._font(14, bold=True))
    set_txt = f"{int(round(st.set_kph))}" if st.set_kph > 0 else "--"
    d.text((cx0 + 16, 143), f"SET {set_txt} km/h", fill=pal["green"] if st.enabled else pal["text"], font=self._font(22, bold=True))

    d.rounded_rectangle((cx0, 192, 526, 252), radius=12, fill=pal["accent_soft"] if st.curve_kph > 0 else pal["card2"], outline=pal["accent"] if st.curve_kph > 0 else pal["border"], width=1)
    d.text((cx0 + 16, 200), "커브 감속 목표", fill=pal["sub"], font=self._font(14, bold=True))
    crv_txt = f"{int(round(st.curve_kph))} km/h" if st.curve_kph > 0 else "대기"
    d.text((cx0 + 16, 221), crv_txt, fill=pal["accent"] if st.curve_kph > 0 else pal["muted"], font=self._font(20, bold=True))

    if st.cam_limit_kph > 0:
      d.ellipse((36, 336, 108, 408), fill="#FFFFFF", outline=pal["red"], width=7)
      d.text((72, 372), str(st.cam_limit_kph), fill="#0F172A", font=self._font(28, bold=True), anchor="mm")
      dist_txt = f"{st.cam_dist_m}m" if st.cam_dist_m > 0 else "감시 구간"
      d.text((126, 344), "단속 카메라", fill=pal["sub"], font=self._font(15, bold=True))
      d.text((126, 368), dist_txt, fill=pal["amber"], font=self._font(28, bold=True))
    else:
      rd_txt = st.road_name[:18] if st.road_name else ("오토홀드 정차 중" if st.auto_hold and st.standstill else "주행 보조 대기")
      d.text((38, 350), "도로 / 상태", fill=pal["muted"], font=self._font(14, bold=True))
      d.text((38, 376), rd_txt, fill=pal["green"] if st.auto_hold else pal["sub"], font=self._font(21, bold=True))

    # --- CENTER ZONE: 2.5D Road Canvas, Curved Path Ribbon, Lead Car ---
    rx0, ry0, rx1, ry1 = 574, 26, 1346, 382
    cx_mid = (rx0 + rx1) / 2.0
    horizon_y = ry0 + 68
    bot_y = ry1

    c_val = st.desired_curvature if abs(st.desired_curvature) > 1e-5 else st.curvature
    curve_shift = max(-190.0, min(190.0, -c_val * 5800.0))

    for side, prob in ((-1.0, st.lane_left_prob), (1.0, st.lane_right_prob)):
      bx = cx_mid + side * 215.0
      tx = cx_mid + side * 58.0 + curve_shift
      pts = []
      for k in range(9):
        t = k / 8.0
        y = bot_y - (bot_y - horizon_y) * t
        px = bx * (1.0 - t) + tx * t + curve_shift * (t * t - t) * 0.4
        pts.append((px, y))
      d.line(pts, fill=pal["accent"] if prob > 0.4 else pal["lane"], width=4)

    left_poly, right_poly = [], []
    for k in range(11):
      t = k / 10.0
      y = bot_y - (bot_y - (horizon_y + 18)) * t
      center_x = cx_mid + curve_shift * (t ** 1.65)
      half_w = 96.0 * (1.0 - t) + 16.0 * t
      left_poly.append((center_x - half_w, y))
      right_poly.append((center_x + half_w, y))
    d.polygon(left_poly + list(reversed(right_poly)), fill=pal["green_soft"] if st.lat_active else pal["card2"], outline=pal["green"] if st.lat_active else pal["muted"])

    if st.lead_present:
      dist = max(2.0, min(120.0, st.lead_d_rel))
      t_norm = 0.14 + 0.72 * (1.0 - min(1.0, dist / 100.0))
      ly = horizon_y + 22 + (bot_y - horizon_y - 75) * t_norm
      depth_t = max(0.05, min(0.95, 1.0 - t_norm))
      lx = cx_mid + curve_shift * (depth_t ** 1.65)
      cw = int(52 + 86 * t_norm)
      ch = int(28 + 44 * t_norm)
      car_box = (int(lx - cw / 2), int(ly - ch), int(lx + cw / 2), int(ly))
      d.rounded_rectangle(car_box, radius=10, fill="#CBD5E1" if theme == "dark" else "#475569", outline=pal["accent"], width=2)
      d.rounded_rectangle((car_box[0] + 6, car_box[3] - 10, car_box[0] + 20, car_box[3] - 4), radius=2, fill=pal["red"])
      d.rounded_rectangle((car_box[2] - 20, car_box[3] - 10, car_box[2] - 6, car_box[3] - 4), radius=2, fill=pal["red"])

      if st.standstill:
        self._pill(d, int(lx - 58), car_box[1] - 34, f"정차 {st.lead_d_rel:.1f}m", pal["green"], "#FFFFFF", None, size=15, pad_x=10, pad_y=3)
      else:
        self._pill(d, int(lx - 86), car_box[1] - 36, f"L1 {st.lead_d_rel:.0f}m · {st.lead_v_kph:.0f} km/h", pal["accent"], "#0B101A" if theme == "dark" else "#FFFFFF", None, size=15, pad_x=11, pad_y=3)

    by = 396
    self._pill(d, 580, by, f"GAP {st.gap_bars}단", pal["card2"], pal["text"], pal["border"], size=15, pad_x=12, pad_y=4)
    for b_idx in range(4):
      bx = 682 + b_idx * 34
      d.rounded_rectangle((bx, by + 9, bx + 26, by + 20), radius=4, fill=pal["accent"] if b_idx < st.gap_bars else pal["track"])

    steer_col = pal["amber"] if st.steer_pressed else (pal["green"] if st.lat_active else pal["muted"])
    steer_txt = f"조향 {st.act_angle_deg:+.1f}°" + (" (개입)" if st.steer_pressed else "")
    self._pill(d, 1140, by, steer_txt, pal["card2"], steer_col, steer_col, size=15, pad_x=14, pad_y=4)

    # --- RIGHT ZONE: EV4 4 Wheels TPMS + Status Pills ---
    car_cx, car_cy = 1546, 214
    wheels = (
      (car_cx - 64, car_cy - 86, car_cx - 144, st.tpms_fl),
      (car_cx + 48, car_cy - 86, car_cx + 76, st.tpms_fr),
      (car_cx - 64, car_cy + 46, car_cx - 144, st.tpms_rl),
      (car_cx + 48, car_cy + 46, car_cx + 76, st.tpms_rr),
    )
    for wx, wy, tx, psi in wheels:
      low = st.tpms_enabled and 0.0 < psi < 31.0
      w_col = pal["red"] if low else (pal["accent"] if st.tpms_enabled else pal["muted"])
      d.rounded_rectangle((wx, wy, wx + 16, wy + 38), radius=5, fill=w_col)
      psi_str = f"{psi:.0f}" if (st.tpms_enabled and psi > 0.0) else "--"
      d.text((tx, wy + 1), psi_str, fill=pal["red"] if low else pal["text"], font=self._font(22, bold=True))

    sx = 1742
    self._pill(d, sx, 46, "조향 ON" if st.lat_active else "조향 OFF", pal["green_soft"] if st.lat_active else pal["card2"], pal["green"] if st.lat_active else pal["muted"], pal["green"] if st.lat_active else pal["border"], size=15)
    self._pill(d, sx, 94, "가감속 ON" if st.long_active else "가감속 OFF", pal["green_soft"] if st.long_active else pal["card2"], pal["green"] if st.long_active else pal["muted"], pal["green"] if st.long_active else pal["border"], size=15)
    self._pill(d, sx, 142, "AUTO HOLD" if st.auto_hold else "HOLD 대기", pal["accent_soft"] if st.auto_hold else pal["card2"], pal["accent"] if st.auto_hold else pal["muted"], pal["accent"] if st.auto_hold else pal["border"], size=14)

    d.text((1394, 404), f"PAGE 1/3 · {st.car_name[:14]} · {st.max_temp_c:.0f}°C", fill=pal["sub"], font=self._font(15, bold=True))
    return im

  def _render_page2(
    self,
    st: HudTelemetryState,
    pal: dict[str, str],
    theme: str,
    ntune_all: dict[str, dict[str, float]],
  ) -> Image.Image:
    im = self._cached_base("p2", theme, self._build_p2_base)
    d = ImageDraw.Draw(im)

    common = ntune_all.get("common", {})
    scc = ntune_all.get("scc_v3", {})
    min_tq = float(common.get("angleMinTorque", 50.0))
    max_tq = max(100.0, float(common.get("angleMaxTorque", 250.0)))
    rate_scale = float(common.get("angleRateScale", 1.0))
    path_factor = float(common.get("pathFactor", 0.95))
    yaw_trim = float(common.get("cameraYawTrimDeg", 0.0))
    live_sr = st.live_steer_ratio if st.live_steer_ratio is not None else float(common.get("steerRatio", 16.5))

    now = time.monotonic()
    holding = now < st.hold_until_mono
    err_show = st.hold_angle_err if holding else st.angle_err_deg
    drv_tq_show = st.hold_driver_tq if holding else abs(st.driver_torque)

    # --- LEFT COLUMN dynamic fills ---
    self._pill(d, 466, 27, f"오차 {err_show:+.1f}°", pal["amber_soft"] if abs(err_show) > 2.0 else pal["green_soft"], pal["amber"] if abs(err_show) > 2.0 else pal["green"], pal["green"], size=15)
    self._bar(d, 38, 74, 544, f"{st.des_angle_deg:+.1f}°", 0.5 + st.des_angle_deg / 60.0, pal["accent"], pal["accent"])
    self._bar(d, 38, 122, 544, f"{st.act_angle_deg:+.1f}°", 0.5 + st.act_angle_deg / 60.0, pal["green"], pal["green"])

    margin = min_tq - drv_tq_show
    hold_tag = f"개입 홀드 ({drv_tq_show:.0f})" if holding else (f"여유 +{margin:.0f}" if margin >= 0 else f"개입 초과 {margin:.0f}")
    self._pill(d, 424, 174, hold_tag, pal["amber_soft"], pal["amber"], pal["amber"], size=14, pad_x=10, pad_y=3)
    gx, gy, gw, gh = 38, 210, 544, 20
    fill_w = max(8, min(gw, int(gw * (drv_tq_show / 100.0))))
    d.rounded_rectangle((gx, gy, gx + fill_w, gy + gh), radius=8, fill=pal["amber"] if drv_tq_show >= min_tq else pal["accent"])
    thresh_x = gx + max(6, min(gw - 6, int(gw * (min_tq / 100.0))))
    d.line((thresh_x, gy - 5, thresh_x, gy + gh + 5), fill=pal["amber"], width=3)
    d.text((gx, gy + 24), f"현재 {drv_tq_show:.0f}", fill=pal["text"], font=self._font(14, bold=True))
    d.text((max(gx + 70, thresh_x - 52), gy + 24), f"기준 MIN {min_tq:.0f}", fill=pal["amber"], font=self._font(14, bold=True))

    self._bar(d, 38, 272, 544, f"{st.torque_output_can:.0f} / {max_tq:.0f}", st.torque_output_can / max_tq, pal["green"], pal["text"])

    for idx, val_s in enumerate((f"{rate_scale:.2f}x", f"{path_factor:.2f}x", f"{live_sr:.1f}", f"{yaw_trim:+.1f}°")):
      cx = 38 + (idx % 2) * 276
      cy = 334 + (idx // 2) * 50
      d.text((cx + 254, cy + 10), val_s, fill=pal["text"], font=self._font(15, bold=True), anchor="ra")

    # --- CENTER COLUMN: Waveforms & match badges ---
    w1 = self._pill(d, 1068, 27, f"조향 {st.lat_match_pct()}%", pal["green_soft"], pal["green"], pal["green"], size=15)
    self._pill(d, 1068 + w1 + 8, 27, f"가감속 {st.long_match_pct()}%", pal["accent_soft"], pal["accent"], pal["accent"], size=15)

    self._draw_trace_chart(
      d, (636, 72, 1284, 224),
      f"진동 {st.osc_per_min():.0f}회/분",
      list(st.trace_des_angle), list(st.trace_act_angle), list(st.trace_steer_ovr),
      pal, scale_min=10.0,
    )
    self._draw_trace_chart(
      d, (636, 238, 1284, 390),
      f"저크 {abs(st.hold_jerk if holding else st.jerk_ms3):.1f} m/s³",
      list(st.trace_a_target), list(st.trace_a_ego), None,
      pal, scale_min=2.0,
    )
    d.text((650, 409), f"PAGE 2/3 · 직진편향 {st.straight_bias_deg():+.2f}° · 웹 제어 센터 동기화됨", fill=pal["sub"], font=self._font(14, bold=True))

    # --- RIGHT COLUMN: SCC dynamic values & pills ---
    self._pill(d, 1790, 27, f"EV4 {st.max_temp_c:.0f}°C", pal["card2"], pal["sub"], pal["border"], size=14)
    stop_act = f"실제 {st.last_stop_dist_m:.1f}m" if st.last_stop_dist_m is not None else "정차 대기"
    gap_act = f"실제 {st.time_gap_s:.1f}s" if st.time_gap_s is not None else f"{st.gap_bars}단 대기"
    crv_act = f"목표 {st.curve_kph:.0f}" if st.curve_kph > 0 else "직진/대기"
    rows = (
      (f"설정 {scc.get('stopDistance', 5.0):.1f}m", stop_act, pal["green"], pal["green_soft"]),
      (f"배율 {scc.get('followDistanceFactor', 1.0):.2f}x", gap_act, pal["green"], pal["green_soft"]),
      (f"설정 {scc.get('stoppingDecelRate', 0.8):.2f}", f"직전저크 {st.pre_stop_jerk:.1f}", pal["green"], pal["green_soft"]),
      (f"민감도 {scc.get('curveSpeedFactor', 1.0):.2f}x", crv_act, pal["accent"], pal["accent_soft"]),
      (f"{scc.get('longActuatorDelay', 0.5):.2f}s / {scc.get('comportBrake', 2.6):.2f}", f"오차 {abs(st.a_target - st.a_ego):.2f}", pal["green"], pal["green_soft"]),
    )
    for idx, (sv, av, ac, abg) in enumerate(rows):
      ry = 76 + idx * 62
      d.text((1350, ry + 26), sv, fill=pal["text"], font=self._font(16, bold=True))
      self._pill(d, 1720, ry + 11, av, abg, ac, ac, size=14, pad_x=11, pad_y=4)

    has_recent = now < st.recent_change_until_mono and st.recent_change_text
    foot_txt = st.recent_change_text if has_recent else "웹에서 슬라이더 조절 시 6초간 변경값이 여기 표시됩니다"
    d.rounded_rectangle((1336, 392, 1884, 436), radius=10, fill=pal["accent_soft"] if has_recent else pal["card2"], outline=pal["accent"] if has_recent else pal["border"], width=1)
    d.text((1348, 405), foot_txt[:46], fill=pal["accent"] if has_recent else pal["sub"], font=self._font(14, bold=True))
    return im

  def _draw_trace_chart(
    self,
    d: ImageDraw.ImageDraw,
    box: tuple[int, int, int, int],
    badge: str,
    des_vals: list[float],
    act_vals: list[float],
    ovr_flags: list[bool] | None,
    pal: dict[str, str],
    scale_min: float,
  ) -> None:
    x0, y0, x1, y1 = box
    self._pill(d, x1 - 140, y0 + 6, badge, pal["accent_soft"], pal["accent"], None, size=13, pad_x=9, pad_y=2)

    n = min(len(des_vals), len(act_vals))
    if n < 2:
      d.text((x0 + 210, (y0 + y1) // 2 - 4), "주행 데이터 수신 대기 중...", fill=pal["muted"], font=self._font(15, bold=False))
      return

    span = max([scale_min] + [abs(v) for v in des_vals] + [abs(v) for v in act_vals])
    mid_y = (y0 + y1) / 2.0 + 14.0
    amp = (y1 - y0) * 0.31
    pts_d, pts_a = [], []
    for i in range(n):
      px = x0 + 16 + (x1 - x0 - 32) * i / (n - 1)
      pts_d.append((px, mid_y - (des_vals[i] / span) * amp))
      pts_a.append((px, mid_y - (act_vals[i] / span) * amp))
      if ovr_flags and i < len(ovr_flags) and ovr_flags[i]:
        d.line((px, y0 + 34, px, y1 - 8), fill=pal["amber"], width=3)
    d.line(pts_d, fill=pal["accent"], width=3)
    d.line(pts_a, fill=pal["green"], width=3)

  def _render_page3(
    self,
    st: HudTelemetryState,
    pal: dict[str, str],
    theme: str,
    summary_data: dict[str, Any] | None,
  ) -> Image.Image:
    im = self._cached_base("p3", theme, self._build_p3_base)
    d = ImageDraw.Draw(im)

    rep = summary_data or {}
    meta = rep.get("meta") if isinstance(rep.get("meta"), dict) else {}
    lat = rep.get("lateral") if isinstance(rep.get("lateral"), dict) else {}
    lon = rep.get("longitudinal") if isinstance(rep.get("longitudinal"), dict) else {}
    hw = rep.get("hardware") if isinstance(rep.get("hardware"), dict) else {}
    stops_obj = lon.get("stops") if isinstance(lon.get("stops"), dict) else {}
    bands = lat.get("bands") if isinstance(lat.get("bands"), dict) else {}
    diags = rep.get("diagnostics") if isinstance(rep.get("diagnostics"), list) else []

    dur_s = int(round(_finite(meta.get("duration_s", 0.0), 0.0)))
    dur_str = f"{dur_s // 60}분 {dur_s % 60}초" if dur_s >= 60 else f"{dur_s}초"
    dist_km = _finite(meta.get("distance_km", 0.0), 0.0)
    eng_pct = int(round(_finite(meta.get("engaged_ratio", 0.0), 0.0) * 100.0))
    ovr_cnt = (
      int(lat.get("driver_steer_overrides", 0) or 0)
      + int(lon.get("driver_brake_interventions", 0) or 0)
      + int(lon.get("driver_gas_interventions", 0) or 0)
    )

    d.text((38, 56), f"{meta.get('car') or st.car_name} · {'주행 중 누적' if rep.get('live') else '최근 저장 요약'}", fill=pal["sub"], font=self._font(14, bold=False))

    kpis = (
      (dur_str, f"최고 {_finite(meta.get('max_speed_kph', st.v_kph)):.0f} km/h", pal["text"]),
      (f"{dist_km:.2f} km", f"정차 {int(stops_obj.get('count', 0) or 0)}회", pal["accent"]),
      (f"{eng_pct}%", f"조향 {int(round(_finite(meta.get('lat_active_ratio', 0))*100))}%", pal["green"]),
      (f"{ovr_cnt}회", f"핸들 {int(lat.get('driver_steer_overrides', 0) or 0)} · 브레이크 {int(lon.get('driver_brake_interventions', 0) or 0)}", pal["amber"]),
    )
    for idx, (v, sub, col) in enumerate(kpis):
      kx = 36 + (idx % 2) * 262
      ky = 102 + (idx // 2) * 164
      d.text((kx + 16, ky + 50), v, fill=col, font=self._font(28, bold=True))
      d.text((kx + 16, ky + 108), sub, fill=pal["muted"], font=self._font(13, bold=False))

    for idx, (bk, lbl) in enumerate((("low_0_30", "저속 (0~30)"), ("mid_30_60", "중속 (30~60)"), ("high_60_plus", "고속 (60+)"))):
      b = bands.get(bk) if isinstance(bands.get(bk), dict) else {}
      ry = 118 + idx * 74
      osc = _finite(b.get("osc_per_min", 0.0), 0.0)
      warn = osc >= 18.0 and _finite(b.get("time_s", 0.0), 0.0) >= 10.0
      d.rounded_rectangle((606, ry, 1248, ry + 60), radius=11, fill=pal["amber_soft"] if warn else pal["card2"], outline=pal["amber"] if warn else pal["border"], width=1)
      d.text((620, ry + 18), lbl, fill=pal["text"], font=self._font(16, bold=True))
      d.text((778, ry + 18), f"{_finite(b.get('time_s', 0.0)):.0f}s", fill=pal["sub"], font=self._font(15, bold=False))
      d.text((894, ry + 18), f"{_finite(b.get('angle_err_rms_deg', 0.0)):.2f}°", fill=pal["text"], font=self._font(16, bold=True))
      d.text((1008, ry + 18), f"{_finite(b.get('angle_err_mean_deg', 0.0)):+.2f}°", fill=pal["text"], font=self._font(16, bold=True))
      self._pill(
        d, 1126, ry + 14, f"{osc:.0f}/분",
        pal["amber"] if warn else pal["green_soft"],
        "#0B101A" if warn else pal["green"],
        None if warn else pal["green"], size=14, pad_x=12, pad_y=4,
      )

    radar_pct = int(round(_finite(lon.get("lead_radar_ratio", 0.0), 0.0) * 100.0))
    d.text((622, 368), f"레이더 매칭 {radar_pct}% · 급감속 {int(lon.get('hard_brake_count', 0) or 0)}회 · 경고/오류 {int(meta.get('fault_count', 0) or 0)}건", fill=pal["accent"], font=self._font(16, bold=True))
    d.text((622, 398), f"콤마4 최고 {_finite(hw.get('max_temp_c', st.max_temp_c)):.1f}°C · CPU {_finite(hw.get('avg_cpu_pct', 0.0)):.0f}% · 메모리 {_finite(hw.get('max_mem_pct', 0.0)):.0f}%", fill=pal["sub"], font=self._font(14, bold=False))

    if diags:
      for idx, hint in enumerate(diags[:3]):
        hy = 82 + idx * 96
        d.rounded_rectangle((1302, hy, 1884, hy + 82), radius=11, fill=pal["amber_soft"], outline=pal["amber"], width=1)
        parts = str(hint).split("->", 1)
        d.text((1318, hy + 13), parts[0].strip()[:36], fill=pal["amber"], font=self._font(16, bold=True))
        if len(parts) > 1:
          d.text((1318, hy + 44), "-> " + parts[1].strip()[:38], fill=pal["text"], font=self._font(15, bold=False))
    else:
      d.rounded_rectangle((1302, 108, 1884, 224), radius=12, fill=pal["green_soft"], outline=pal["green"], width=1)
      d.text((1324, 134), "주행 품질 양호 (이상 징후 없음)", fill=pal["green"], font=self._font(18, bold=True))
      d.text((1324, 170), "저·중속 진동, 편향, 정차 저크 모두 안정 범위입니다.", fill=pal["text"], font=self._font(15, bold=False))
    return im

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
    dur_str = f"{dur_s // 60}분" if dur_s >= 60 else f"{dur_s}초"
    dist_km = _finite(meta.get("distance_km", 0.0), 0.0)
    eng_pct = int(round(_finite(meta.get("engaged_ratio", 0.0), 0.0) * 100.0))
    stop_cnt = int(stops_obj.get("count", 0) or 0)
    fault_cnt = int(meta.get("fault_count", 0) or 0)
    temp_c = _finite(hw.get("max_temp_c", st.max_temp_c), st.max_temp_c)

    d.text((224, 226), meta.get("car") or st.car_name, fill=pal["muted"], font=self._font(18, bold=False))

    for idx, (val, col) in enumerate(((dur_str, pal["text"]), (f"{dist_km:.1f} km", pal["accent"]), (f"{eng_pct}%", pal["green"]), (f"{stop_cnt}회", pal["text"]))):
      tx = 474 + idx * 246
      d.text((tx + 24, 212), val, fill=col, font=self._font(44, bold=True))

    rx = 1480
    d.text((rx + 26, 146), f"최고 온도  {temp_c:.0f}°C", fill=pal["text"], font=self._font(24, bold=True))
    d.text((rx + 26, 190), f"경고 / 오류  {fault_cnt}건", fill=pal["green"] if fault_cnt == 0 else pal["amber"], font=self._font(24, bold=True))
    self._pill(d, rx + 26, 254, "상태 양호" if fault_cnt == 0 else "이벤트 확인", pal["green_soft"] if fault_cnt == 0 else pal["amber_soft"], pal["green"] if fault_cnt == 0 else pal["amber"], pal["green"] if fault_cnt == 0 else pal["amber"], size=16)
    self._pill(d, rx + 168, 254, "JSON 저장됨", pal["accent_soft"], pal["accent"], pal["accent"], size=16)
    return im

  def encode_preview_jpeg(self, img: Image.Image, quality: int = 76) -> bytes:
    buf = self._preview_buf
    buf.seek(0)
    buf.truncate(0)
    rgb = img.convert("RGB") if img.mode != "RGB" else img
    rgb.save(buf, format="JPEG", quality=quality, optimize=False, progressive=False, subsampling=2)
    return buf.getvalue()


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

    self._lock = threading.RLock()
    self._stop_event = threading.Event()
    self._wake_event = threading.Event()
    self._thread: threading.Thread | None = None
    self._config = load_hud_config(conf_path)
    self._renderer: TurzxHudRenderer | None = None
    self._portrait_buf = BytesIO()

    self._preview_jpeg: bytes | None = None
    self._preview_ts = 0.0
    self._render_ms = 0.0
    self._usb_ms = 0.0
    self._frames_sent = 0
    self._last_error = ""
    self._last_onroad_mono = 0.0

  def _read_car_name(self) -> str:
    try:
      return _decode_str(self.params.get("SelectedCar_v2")) or "KIA EV4"
    except Exception:
      return "KIA EV4"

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
    if self.summary_collector is not None:
      try:
        live = self.summary_collector.get_live_summary()
        if live is not None:
          return live
        sdir = getattr(self.summary_collector, "summary_dir", None)
        if sdir:
          items = list_summaries(sdir)
          if items:
            return read_summary(sdir, items[0]["name"])
      except Exception:
        pass
    return None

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
          self.usb.set_fps(merged["fps"])
      except Exception:
        pass
    self._wake_event.set()
    return dict(merged)

  def get_status(self) -> dict[str, Any]:
    with self._lock:
      return {
        "connected": self.usb.is_connected,
        "product": self.usb.product_name or "TURZX 9.2 (미연결)",
        "render_ms": round(self._render_ms, 1),
        "usb_ms": round(self._usb_ms, 1),
        "frames_sent": int(self._frames_sent),
        "last_error": self._last_error,
      }

  def get_preview_jpeg(self, *, force: bool = True) -> bytes:
    with self._lock:
      now = time.monotonic()
      if not force and self._preview_jpeg is not None and (now - self._preview_ts) < 0.25:
        return self._preview_jpeg
      cfg = dict(self._config)
      telemetry = self.telemetry
      show_park = bool(cfg.get("auto_park_summary", True)) and telemetry.gear == "P" and telemetry.onroad
      renderer = self._get_renderer()
      ntune_all = self._read_ntune_all()
      summary_data = self._current_summary_data() if (int(cfg.get("page", 1)) == 3 or show_park) else None
      img = renderer.render(telemetry, cfg, ntune_all, summary_data, show_park_summary=show_park)
      jpg = renderer.encode_preview_jpeg(img, quality=78)
      self._preview_jpeg = jpg
      self._preview_ts = now
      return jpg

  def start(self) -> None:
    with self._lock:
      if self._thread is not None and self._thread.is_alive():
        return
      self._stop_event.clear()
      self._wake_event.clear()
      self._thread = threading.Thread(target=self._run_loop, name="turzx_hud_worker", daemon=True)
      self._thread.start()

  def stop(self) -> None:
    self._stop_event.set()
    self._wake_event.set()
    th = self._thread
    if th is not None and th.is_alive():
      th.join(timeout=2.0)
    self.usb.close()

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
    messaging_mod = None
    last_usb_probe_mono = 0.0
    last_meta_mono = -10.0
    cached_offroad = True
    cached_e2e = True
    cached_car_name = ""
    cached_ntune_all: dict[str, Any] = {}
    asleep = False

    while not self._stop_event.is_set():
      try:
        frame_start = time.monotonic()
        cfg = self.get_config()
        if not cfg["enabled"]:
          if self.usb.is_connected:
            self.usb.close()
          sm = None
          asleep = False
          self._wake_event.wait(0.5)
          self._wake_event.clear()
          continue

        if (frame_start - last_meta_mono) >= 1.0:
          cached_offroad = self._is_offroad()
          cached_e2e = self._is_e2e()
          cached_car_name = self._read_car_name()
          cached_ntune_all = self._read_ntune_all()
          last_meta_mono = frame_start

        offroad = cached_offroad
        now = frame_start
        if not offroad:
          self._last_onroad_mono = now
          asleep = False

        in_park_grace = offroad and (self._last_onroad_mono > 0.0) and ((now - self._last_onroad_mono) < 30.0) and bool(cfg["auto_park_summary"])
        if offroad and not in_park_grace:
          if self.usb.is_connected and not asleep:
            self.usb.sleep_screen()
            asleep = True
          sm = None
          self._wake_event.wait(1.0)
          self._wake_event.clear()
          continue

        if not self.usb.is_connected:
          if (now - last_usb_probe_mono) >= 2.0:
            last_usb_probe_mono = now
            if self.usb.open(brightness=cfg["brightness"], fps=cfg["fps"]):
              with self._lock:
                self._last_error = ""
            else:
              self._wake_event.wait(2.0)
              self._wake_event.clear()
              continue
          else:
            self._wake_event.wait(0.5)
            self._wake_event.clear()
            continue

        if sm is None:
          if messaging_mod is None:
            import openpilot.cereal.messaging as messaging_mod
          sm = messaging_mod.SubMaster(HUD_SERVICES)

        sm.update(0)

        t0 = time.perf_counter()
        with self._lock:
          self.telemetry.update_from_messages(
            onroad=not offroad,
            car_name=cached_car_name,
            is_e2e=cached_e2e,
            car_state=sm["carState"] if sm.alive["carState"] else None,
            controls_state=sm["controlsState"] if sm.alive["controlsState"] else None,
            selfdrive_state=sm["selfdriveState"] if sm.alive["selfdriveState"] else None,
            long_plan=sm["longitudinalPlan"] if sm.alive["longitudinalPlan"] else None,
            radar_state=sm["radarState"] if sm.alive["radarState"] else None,
            car_control=sm["carControl"] if sm.alive["carControl"] else None,
            car_output=sm["carOutput"] if sm.alive["carOutput"] else None,
            vehicle_params=sm["vehicleParameters"] if sm.alive["vehicleParameters"] else None,
            device_state=sm["deviceState"] if sm.alive["deviceState"] else None,
            navi_data=sm["naviData"] if sm.alive["naviData"] else None,
            driving_model=sm["drivingModelData"] if sm.alive["drivingModelData"] else None,
            now_mono=now,
          )
          show_park = in_park_grace or (bool(cfg["auto_park_summary"]) and self.telemetry.gear == "P" and not offroad)
          summary_data = self._current_summary_data() if (int(cfg["page"]) == 3 or show_park) else None
          renderer = self._get_renderer()
          img = renderer.render(self.telemetry, cfg, cached_ntune_all, summary_data, show_park_summary=show_park)
          portrait_jpg = encode_portrait_jpeg(
            img,
            portrait_size=self.usb.portrait_size,
            quality=66,
            rotate_180=bool(cfg["rotate_180"]),
            buf=self._portrait_buf,
          )
          render_ms = (time.perf_counter() - t0) * 1000.0
          if (now - self._preview_ts) >= 0.5:
            self._preview_jpeg = renderer.encode_preview_jpeg(img, quality=76)
            self._preview_ts = now

        t1 = time.perf_counter()
        self.usb.send_jpeg(portrait_jpg)
        usb_ms = (time.perf_counter() - t1) * 1000.0
        with self._lock:
          self._render_ms = render_ms
          self._usb_ms = usb_ms
          self._frames_sent += 1
          self._last_error = ""

        interval = 0.5 if in_park_grace else (1.0 / max(1, int(cfg["fps"])))
        elapsed = time.monotonic() - frame_start
        self._wake_event.wait(max(0.015, interval - elapsed))
        self._wake_event.clear()
      except Exception as exc:
        with self._lock:
          self._last_error = str(exc)[:180]
        cloudlog.warning(f"turzx_hud loop warning: {exc}")
        self._wake_event.wait(1.0)
        self._wake_event.clear()
