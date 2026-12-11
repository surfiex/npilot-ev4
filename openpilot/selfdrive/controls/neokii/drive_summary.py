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
from openpilot.selfdrive.controls.ntune import CONF_PATH, NTUNE_GROUPS, ntune_read_group

try:
  from openpilot.selfdrive.controls.neokii.ev4_battery import read_ev4_battery_shm
except Exception:
  def read_ev4_battery_shm(*_args: Any, **_kwargs: Any) -> dict[str, Any] | None:  # type: ignore[misc]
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

SCHEMA_VERSION = 1
MAX_SAVED_SUMMARIES = 20
MIN_SAVE_DURATION_S = 15.0
CHECKPOINT_INTERVAL_S = 300.0
MAX_STOP_EVENTS = 25
MAX_INTERVENTIONS = 15
MAX_EVENTS = 25

SUMMARY_FILENAME_RE = re.compile(r"^drive_[0-9]{8}_[0-9]{6}(?:_[0-9]{2})?\.json$")

COLLECTOR_SERVICES = [
  "carState",
  "controlsState",
  "selfdriveState",
  "longitudinalPlan",
  "radarState",
  "carControl",
  "carOutput",
  "onroadEvents",
  "vehicleParameters",
  "deviceState",
  "peripheralState",
  "naviData",
]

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
    self.interventions: list[dict[str, Any]] = []

    self.stop_total_count = 0
    self.lead_stop_count = 0
    self.stop_dist_sum = 0.0
    self.stop_dist_min: float | None = None
    self.pre_stop_jerk_sum = 0.0
    self.pre_stop_jerk_max = 0.0
    self.stops: list[dict[str, Any]] = []

    # Rolling pre-stop state
    self._was_moving = False
    self._pre_stop_max_jerk = 0.0
    self._pre_stop_min_accel = 0.0

    # Events
    self.event_counts: dict[str, int] = {}
    self.fault_count = 0
    self.events: list[dict[str, Any]] = []

    # Hardware
    self.max_temp_c = 0.0
    self._cpu_samples = 0
    self._cpu_sum = 0.0
    self.max_mem_pct = 0.0

    # EV4 HV battery telemetry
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
    self.chassis_peak_brake_g = 0.0
    self.chassis_peak_accel_g = 0.0
    self.chassis_peak_brake_bar = 0.0
    self.chassis_max_slip_pct = 0.0
    self.chassis_slip_events = 0
    self._prev_chassis_slip = False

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
    standstill = bool(getattr(car_state, "standstill", False))
    brake_hold_active = bool(getattr(car_state, "brakeHoldActive", False))
    fault_temp = bool(getattr(car_state, "steerFaultTemporary", False))
    fault_perm = bool(getattr(car_state, "steerFaultPermanent", False))

    cruise_state = getattr(car_state, "cruiseState", None)
    if cruise_state is not None:
      bars = int(_finite(getattr(cruise_state, "leadDistanceBars", 0), 0))
      if bars > 0:
        self.lead_distance_bars_last = bars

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

    if steer_pressed and not self._prev_steer_pressed and lat_active:
      self.driver_steer_overrides += 1
      self.override_torque_sum += abs(steer_torque)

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
    elif v_ego > 2.0:
      self._was_moving = True

    if 0.1 < v_ego <= 3.5 and (long_active or self._prev_long_active):
      self._pre_stop_max_jerk = max(self._pre_stop_max_jerk, abs(da_dt))
      self._pre_stop_min_accel = min(self._pre_stop_min_accel, a_ego)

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

    # --- Driver longitudinal interventions ---
    long_context = long_active or self._prev_long_active
    if long_context and brake_pressed and not self._prev_brake_pressed:
      self.driver_brake_interventions += 1
      if len(self.interventions) < MAX_INTERVENTIONS:
        self.interventions.append({
          "t_s": _r(self.duration_s, 1),
          "kind": "brake",
          "v_kph": _r(v_kph, 1),
          "lead_m": _r(lead_d_rel, 1) if lead_d_rel is not None else None,
          "a_target": _r(a_target, 2) if a_target is not None else None,
        })
    if long_context and gas_pressed and not self._prev_gas_pressed:
      self.driver_gas_interventions += 1
      if len(self.interventions) < MAX_INTERVENTIONS:
        self.interventions.append({
          "t_s": _r(self.duration_s, 1),
          "kind": "gas",
          "v_kph": _r(v_kph, 1),
          "lead_m": _r(lead_d_rel, 1) if lead_d_rel is not None else None,
          "a_target": _r(a_target, 2) if a_target is not None else None,
        })

    # --- Stop events ---
    if standstill and not self._prev_standstill and self._was_moving:
      if long_context or brake_hold_active or auto_hold:
        self.stop_total_count += 1
        stop_dist = _r(lead_d_rel, 2) if (lead_present and lead_d_rel is not None) else None
        if stop_dist is not None:
          self.lead_stop_count += 1
          self.stop_dist_sum += stop_dist
          if self.stop_dist_min is None or stop_dist < self.stop_dist_min:
            self.stop_dist_min = stop_dist
        self.pre_stop_jerk_sum += self._pre_stop_max_jerk
        if self._pre_stop_max_jerk > self.pre_stop_jerk_max:
          self.pre_stop_jerk_max = self._pre_stop_max_jerk
        if len(self.stops) < MAX_STOP_EVENTS:
          self.stops.append({
            "t_s": _r(self.duration_s, 1),
            "lead": lead_present,
            "stop_dist_m": stop_dist,
            "pre_stop_max_jerk": _r(self._pre_stop_max_jerk, 2),
            "pre_stop_min_accel": _r(self._pre_stop_min_accel, 2),
            "auto_hold": auto_hold or brake_hold_active,
            "brake_pressed": brake_pressed,
          })
      self._was_moving = False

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
          if ev_name not in _NON_FAULT_EVENTS:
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
        batt_data = read_ev4_battery_shm()

    if isinstance(batt_data, dict) and batt_data.get("available"):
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

    avg_pre_stop_jerk = (self.pre_stop_jerk_sum / self.stop_total_count) if self.stop_total_count > 0 else 0.0
    if self.pre_stop_jerk_max >= 3.0 or avg_pre_stop_jerk >= 2.2:
      hints.append("정차 직전 저크 높음 -> scc_v3.stoppingDecelRate 0.1~0.2 하향 권장")

    if self.stop_dist_min is not None and self.stop_dist_min < 3.8:
      hints.append("선행차 정차 거리 가까움 -> scc_v3.stopDistance 0.3~0.5m 상향 권장")

    if self.hard_brake_count >= 3 or self.driver_brake_interventions >= 3:
      hints.append("급감속/브레이크 개입 감지 -> scc_v3.comportBrake, decelTargetFactor, followDistanceFactor 조정 검토")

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
    avg_stop_dist = (self.stop_dist_sum / self.lead_stop_count) if self.lead_stop_count > 0 else None
    avg_stop_jerk = (self.pre_stop_jerk_sum / self.stop_total_count) if self.stop_total_count > 0 else 0.0
    avg_cpu = (self._cpu_sum / self._cpu_samples) if self._cpu_samples > 0 else 0.0
    batt_used_soc = (
      _r(self.batt_start_soc_pct - self.batt_end_soc_pct, 1)
      if (self.batt_start_soc_pct is not None and self.batt_end_soc_pct is not None)
      else None
    )
    batt_obj: dict[str, Any] | None = None
    if self.batt_end_soc_pct is not None or self.batt_pack_v_last is not None or self.batt_aux_12v_min is not None:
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
        },
      },
      "stops": list(self.stops),
      "interventions": list(self.interventions),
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
        "peak_brake_g": _r(self.chassis_peak_brake_g, 2),
        "peak_accel_g": _r(self.chassis_peak_accel_g, 2),
        "peak_brake_bar": _r(self.chassis_peak_brake_bar, 1),
        "max_slip_pct": _r(self.chassis_max_slip_pct, 2),
        "slip_events": int(self.chassis_slip_events),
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
    self.params = params if params is not None else Params()
    self.repo_path = repo_path or ""
    self.git_info_fn = git_info_fn

    self._lock = threading.Lock()
    self._stop_event = threading.Event()
    self._thread: threading.Thread | None = None
    self._session: DriveSessionAccumulator | None = None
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
    return name, payload

  def get_live_summary(self) -> dict[str, Any] | None:
    with self._lock:
      if self._session is None:
        return None
      return self._session.to_dict(ended_ts=time.time(), live=True)

  def save_current_snapshot(self, min_duration_s: float = 1.0) -> tuple[str, dict[str, Any]] | None:
    return self._flush_session(clear=False, min_duration_s=min_duration_s)

  def attach_session_for_test(self, session: DriveSessionAccumulator | None) -> None:
    with self._lock:
      self._session = session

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
          if self._session is not None:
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
          sm = messaging_mod.SubMaster(COLLECTOR_SERVICES)
          last_mono = time.monotonic()

        if self._session is None:
          new_sess = self._new_session()
          with self._lock:
            self._session = new_sess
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
