from __future__ import annotations

import json
import math
import os
import time
from typing import Any

import numpy as np
from opendbc.car.interfaces import ACCEL_MIN

try:
  from openpilot.common.npilot_error_log import append_cits_diag_record
except Exception:
  def append_cits_diag_record(_record: dict[str, Any], max_bytes: int = 0) -> None:  # type: ignore[misc]
    return None

CITS_STOP_SHM_PATH = "/dev/shm/cits_stop_status.json"
CITS_MAX_ENGAGE_DIST_M = 180.0
CITS_BASE_STOP_LINE_MARGIN_M = 3.0   # Calibrated on real compiled ACADOS MPC (40/50/65 km/h -> stops at +1.25..+1.49 m before stop line)
CITS_NEW_INTERSECTION_JUMP_M = 20.0
CITS_SIGNAL_TIMEOUT_S = 2.5
CITS_CONFIRM_FRAMES = 2              # 0.10 s @ 20 Hz debounce against 1-frame glitches
CITS_DILEMMA_MIN_V_MS = 4.0          # Above ~14.4 km/h, refuse panic-braking past stop line
CITS_DILEMMA_MAX_DECEL = 3.2         # m/s^2 max required decel to initiate a new stop
CITS_PRE_RED_MIN_S = 0.5
CITS_PRE_RED_MAX_S = 4.0
CITS_PRE_RED_COMFORT_BRAKE = 2.2     # m/s^2 comfortable stop-distance check for ending green
CITS_MPC_HORIZON_LEN = 13            # N + 1 (12 steps + initial state)

_SHM_CACHE_MTIME: float = 0.0
_SHM_CACHE_DATA: dict[str, Any] | None = None


def read_cits_stop_status_shm(
  path: str = CITS_STOP_SHM_PATH,
  max_age_s: float = 3.0,
) -> dict[str, Any] | None:
  global _SHM_CACHE_MTIME, _SHM_CACHE_DATA
  try:
    st = os.stat(path)
  except OSError:
    return None
  if max_age_s > 0.0 and (time.time() - st.st_mtime) > max_age_s:
    return None
  if _SHM_CACHE_MTIME == st.st_mtime and _SHM_CACHE_DATA is not None:
    return _SHM_CACHE_DATA
  try:
    with open(path, "r", encoding="utf-8") as f:
      data = json.load(f)
    if isinstance(data, dict):
      _SHM_CACHE_MTIME = st.st_mtime
      _SHM_CACHE_DATA = data
      return data
  except Exception:
    return None
  return None


class CitsTrafficLightController:
  """20 Hz C-ITS real-time traffic-light stop-line controller feeding a smooth virtual obstacle to LongitudinalMpc.

  Safety guards:
    - Never engages on highways (`naviData.isHighway`).
    - Smooth 20 Hz odometry dead-reckoning fused with 3 Hz C-ITS stop-line distance (zero step jumps).
    - Korean 3/4-bulb logic: red-only OR red+left-arrow stops straight traffic; left blinker honors `isLeftLightOn`.
    - Ending-green prediction (`1..4 s` remaining when arrival exceeds remaining green and comfort braking fits).
    - Dilemma-zone guard: never initiates panic braking (`req_decel > 3.2 m/s^2`) when too close at speed.
    - Driver override latch: tapping gas immediately releases & latches through the current intersection.
    - Instant 0-frame release when signal turns green (or left arrow while turning left).
  """

  def __init__(self) -> None:
    self.reset()
    self._last_shm_write_mono: float = 0.0
    self._last_shm_sig: tuple[Any, ...] | None = None
    self._last_diag_mono: float = 0.0
    self._last_diag_state: str | None = None
    self._last_diag_active: bool = False
    self._last_diag_lamps: str | None = None

  def reset(self) -> None:
    self.active: bool = False
    self.state: str = "idle"
    self.est_dist_m: float | None = None
    self.effective_dist_m: float = 0.0
    self.last_valid_ts: float = 0.0
    self.last_red: bool = False
    self.last_green: bool = False
    self.last_left: bool = False
    self.red_s: float = 0.0
    self.green_s: float = 0.0
    self.left_s: float = 0.0
    self.confirm_frames: int = 0
    self.driver_override_latched: bool = False
    self.dilemma_pass_latched: bool = False
    self.was_stopped_here: bool = False

  def _clear_intersection(self) -> None:
    self.active = False
    self.state = "idle"
    self.est_dist_m = None
    self.effective_dist_m = 0.0
    self.last_valid_ts = 0.0
    self.last_red = False
    self.last_green = False
    self.last_left = False
    self.red_s = 0.0
    self.green_s = 0.0
    self.left_s = 0.0
    self.confirm_frames = 0
    self.driver_override_latched = False
    self.dilemma_pass_latched = False
    self.was_stopped_here = False

  def update(
    self,
    *,
    enabled: bool,
    stop_offset_m: float,
    stop_distance: float,
    v_ego: float,
    standstill: bool,
    gas_pressed: bool,
    left_blinker: bool,
    right_blinker: bool,
    long_active: bool,
    navi_data: Any,
    navi_updated: bool,
    dt: float,
    now: float | None = None,
  ) -> tuple[np.ndarray | None, bool]:
    t = time.monotonic() if now is None else float(now)
    v = max(0.0, float(v_ego)) if math.isfinite(v_ego) else 0.0
    step_dt = max(0.0, min(0.5, float(dt))) if math.isfinite(dt) else 0.05

    if not enabled or navi_data is None or bool(getattr(navi_data, "isHighway", False)):
      self._clear_intersection()
      return None, False

    ts = getattr(navi_data, "ts", None)
    if ts is not None and navi_updated:
      raw_dist = max(0, int(getattr(ts, "distance", 0) or 0))
      red = bool(getattr(ts, "isRedLightOn", False))
      green = bool(getattr(ts, "isGreenLightOn", False))
      left = bool(getattr(ts, "isLeftLightOn", False))
      red_s = max(0, int(getattr(ts, "redLightRemainTime", 0) or 0))
      green_s = max(0, int(getattr(ts, "greenLightRemainTime", 0) or 0))
      left_s = max(0, int(getattr(ts, "leftLightRemainTime", 0) or 0))
      has_lamp = red or green or left

      if raw_dist > 0 and has_lamp:
        if self.est_dist_m is None or raw_dist > (self.est_dist_m + CITS_NEW_INTERSECTION_JUMP_M):
          self.active = False
          self.confirm_frames = 0
          self.driver_override_latched = False
          self.dilemma_pass_latched = False
          self.was_stopped_here = False
          self.est_dist_m = float(raw_dist)
        elif abs(raw_dist - self.est_dist_m) <= 12.0:
          self.est_dist_m = 0.55 * float(raw_dist) + 0.45 * self.est_dist_m
        else:
          self.est_dist_m = float(raw_dist)
        self.last_valid_ts = t
        self.last_red = red
        self.last_green = green
        self.last_left = left
        self.red_s = float(red_s)
        self.green_s = float(green_s)
        self.left_s = float(left_s)
      elif has_lamp and raw_dist == 0 and (
        self.was_stopped_here or (self.active and self.est_dist_m is not None and self.est_dist_m <= 15.0)
      ):
        # Some C-ITS feeds report distance==0 once right at the stop line; keep live lamp state while braking/stopped.
        self.est_dist_m = 0.0
        self.last_valid_ts = t
        self.last_red = red
        self.last_green = green
        self.last_left = left
        self.red_s = float(red_s)
        self.green_s = float(green_s)
        self.left_s = float(left_s)
      elif not has_lamp:
        self._clear_intersection()
        return None, False
    else:
      if self.est_dist_m is not None:
        self.est_dist_m = max(0.0, self.est_dist_m - v * step_dt)
        self.red_s = max(0.0, self.red_s - step_dt)
        self.green_s = max(0.0, self.green_s - step_dt)
        self.left_s = max(0.0, self.left_s - step_dt)

    if self.est_dist_m is None or self.last_valid_ts <= 0.0 or (t - self.last_valid_ts) > CITS_SIGNAL_TIMEOUT_S:
      self._clear_intersection()
      return None, False

    if self.est_dist_m > CITS_MAX_ENGAGE_DIST_M:
      self.active = False
      self.confirm_frames = 0
      self.state = "idle"
      self.effective_dist_m = max(0.0, self.est_dist_m - (CITS_BASE_STOP_LINE_MARGIN_M + float(stop_offset_m)))
      return None, False

    margin_m = CITS_BASE_STOP_LINE_MARGIN_M + max(-5.0, min(5.0, float(stop_offset_m)))
    signed_eff_dist = self.est_dist_m - margin_m
    eff_dist = max(0.0, signed_eff_dist)
    self.effective_dist_m = eff_dist

    if not long_active:
      self.active = False
      self.confirm_frames = 0
      self.dilemma_pass_latched = False
      self.state = "idle"
      return None, False

    if gas_pressed:
      self.driver_override_latched = True
      self.active = False
      self.confirm_frames = 0
      self.was_stopped_here = False
      self.state = "override"
      return None, False

    if self.driver_override_latched:
      self.state = "override"
      return None, False

    turning_left = bool(left_blinker and not right_blinker)
    if turning_left:
      allow_go = bool(self.last_left)
      must_stop_red = bool(self.last_red and not self.last_left)
      pre_red_stop = False
      if self.last_left and CITS_PRE_RED_MIN_S <= self.left_s <= CITS_PRE_RED_MAX_S and v > 2.0:
        tta = eff_dist / max(v, 0.5)
        comfort_stop_d = (v * v) / (2.0 * CITS_PRE_RED_COMFORT_BRAKE) + 4.0
        if tta > (self.left_s + 0.5) and eff_dist >= comfort_stop_d:
          pre_red_stop = True
    else:
      allow_go = bool(self.last_green)
      must_stop_red = bool(self.last_red and not self.last_green)
      pre_red_stop = False
      if self.last_green and CITS_PRE_RED_MIN_S <= self.green_s <= CITS_PRE_RED_MAX_S and v > 2.0:
        tta = eff_dist / max(v, 0.5)
        comfort_stop_d = (v * v) / (2.0 * CITS_PRE_RED_COMFORT_BRAKE) + 4.0
        if tta > (self.green_s + 0.5) and eff_dist >= comfort_stop_d:
          pre_red_stop = True

    if must_stop_red or pre_red_stop:
      if not self.active:
        avail_stop_d = max(self.est_dist_m - 1.5, 0.5)
        req_decel = (v * v) / (2.0 * avail_stop_d)
        if v > CITS_DILEMMA_MIN_V_MS and (self.est_dist_m < 3.0 or req_decel > CITS_DILEMMA_MAX_DECEL):
          self.dilemma_pass_latched = True
          self.confirm_frames = 0
          self.state = "dilemma"
          return None, False
      if self.dilemma_pass_latched:
        self.state = "dilemma"
        return None, False

      if not self.active:
        self.confirm_frames += 1
        if self.confirm_frames >= CITS_CONFIRM_FRAMES:
          self.active = True
        else:
          self.state = "idle"
          return None, False

      if standstill or (v < 0.5 and eff_dist <= 4.0):
        self.was_stopped_here = True

      # Stationary virtual stop-line obstacle calibrated to MPC stop_distance equilibrium:
      # Keep signed_eff_dist unclamped below 0 so rolling past the comfort point shrinks p2 into ACADOS's
      # danger-zone wall (< 4.5 m), bringing the vehicle cleanly to 0.0 m/s BEFORE the actual stop line (dist > 0).
      min_x_virtual = 0.5 * (v * v) / max(1.0, (-float(ACCEL_MIN)) * 2.0)
      x_virtual = max(signed_eff_dist + float(stop_distance), min_x_virtual)
      obs = np.full(CITS_MPC_HORIZON_LEN, x_virtual, dtype=np.float32)
      force_stop = bool(v < 1.0 and eff_dist <= 2.5)
      self.state = "stop" if must_stop_red else "pre_red"
      return obs, force_stop

    # Signal turned green (or left arrow while turning left) -> instant 0-frame release
    self.active = False
    self.confirm_frames = 0
    self.was_stopped_here = False
    self.dilemma_pass_latched = False
    self.state = "green" if allow_go else "idle"
    return None, False

  def to_dict(self) -> dict[str, Any]:
    remain_s = int(round(max(
      self.red_s if self.last_red else 0.0,
      self.green_s if self.last_green else 0.0,
      self.left_s if self.last_left else 0.0,
    )))
    return {
      "active": bool(self.active),
      "state": self.state,
      "dist_m": round(max(0.0, self.est_dist_m), 1) if self.est_dist_m is not None else 0.0,
      "raw_dist_m": round(self.est_dist_m, 1) if self.est_dist_m is not None else 0.0,
      "remain_s": remain_s,
    }

  def maybe_write_shm(
    self,
    now: float | None = None,
    min_interval: float = 0.25,
    path: str = CITS_STOP_SHM_PATH,
  ) -> bool:
    t = time.monotonic() if now is None else float(now)
    dist_bucket = int(round(self.effective_dist_m)) if self.est_dist_m is not None else -1
    sig = (self.active, self.state, dist_bucket)
    if sig == self._last_shm_sig and (t - self._last_shm_write_mono) < 1.0:
      return False
    if sig != self._last_shm_sig and (t - self._last_shm_write_mono) < min_interval and self.state == "idle":
      return False
    parent = os.path.dirname(path)
    if not parent or not os.path.isdir(parent):
      return False
    tmp_path = f"{path}.tmp.{os.getpid()}"
    try:
      with open(tmp_path, "w", encoding="utf-8") as f:
        f.write(json.dumps(self.to_dict(), separators=(",", ":")))
      os.replace(tmp_path, path)
      self._last_shm_write_mono = t
      self._last_shm_sig = sig
      return True
    except Exception:
      try:
        if os.path.exists(tmp_path):
          os.unlink(tmp_path)
      except Exception:
        pass
      return False

  def _lamps_tag(self) -> str:
    tag = ""
    if self.last_red:
      tag += "R"
    if self.last_green:
      tag += "G"
    if self.last_left:
      tag += "L"
    return tag or "-"

  def maybe_log_diag(
    self,
    *,
    v_ego: float,
    a_ego: float,
    a_mpc: float,
    a_target: float,
    mpc_source: str,
    should_stop: bool,
    cits_should_stop: bool,
    x_virtual: float | None,
    long_active: bool,
    gas_pressed: bool,
    brake_pressed: bool,
    lead_d: float | None = None,
    now: float | None = None,
  ) -> bool:
    t = time.monotonic() if now is None else float(now)
    lamps = self._lamps_tag()
    idle_quiet = (
      self.state == "idle"
      and not self.active
      and lamps == "-"
      and self._last_diag_state in (None, "idle")
      and not self._last_diag_active
      and self._last_diag_lamps in (None, "-")
    )
    if idle_quiet:
      return False

    changed = (
      self.state != self._last_diag_state
      or bool(self.active) != bool(self._last_diag_active)
      or lamps != self._last_diag_lamps
    )
    min_interval = 0.5 if (self.active or self.state in ("stop", "pre_red")) else 2.0
    if not changed and (t - self._last_diag_mono) < min_interval:
      return False

    remain_s = int(round(max(
      self.red_s if self.last_red else 0.0,
      self.green_s if self.last_green else 0.0,
      self.left_s if self.last_left else 0.0,
    )))
    rec: dict[str, Any] = {
      "src": "ctrl",
      "state": self.state,
      "active": bool(self.active),
      "lamps": lamps,
      "rem_s": remain_s,
      "dist": round(self.est_dist_m, 1) if self.est_dist_m is not None else 0.0,
      "eff_d": round(self.effective_dist_m, 1),
      "x_virt": round(float(x_virtual), 1) if x_virtual is not None else None,
      "v_kph": round(max(0.0, float(v_ego)) * 3.6, 1) if math.isfinite(v_ego) else 0.0,
      "a_ego": round(float(a_ego), 2) if math.isfinite(a_ego) else 0.0,
      "a_mpc": round(float(a_mpc), 2) if math.isfinite(a_mpc) else 0.0,
      "a_tgt": round(float(a_target), 2) if math.isfinite(a_target) else 0.0,
      "mpc_src": str(mpc_source),
      "stop": bool(should_stop),
      "cits_stop": bool(cits_should_stop),
      "long_on": bool(long_active),
      "gas": bool(gas_pressed),
      "brk": bool(brake_pressed),
      "lead_d": round(float(lead_d), 1) if (lead_d is not None and math.isfinite(lead_d)) else None,
    }
    append_cits_diag_record(rec)
    self._last_diag_mono = t
    self._last_diag_state = self.state
    self._last_diag_active = bool(self.active)
    self._last_diag_lamps = lamps
    return True
