"""Vision curve geometry and a distance-based approach-speed envelope.

Model velocity is used only to recover curvature from yaw rate. It is never
treated as a desired vehicle speed. All calculations use metres and seconds;
the result is converted to the cruise/display speed convention at the boundary.
"""
from collections import deque
from dataclasses import dataclass
import math

import numpy as np

from openpilot.selfdrive.modeld.constants import ModelConstants


NO_LIMIT_KPH = 250.0
MIN_MODEL_SPEED = 3.0
MAX_MODEL_TIME = 6.0
MAX_PREVIEW_DISTANCE = 180.0
TARGET_LAT_ACCEL = 1.9
APPROACH_DECEL = 1.0
APPROACH_JERK = 0.8
RESPONSE_TIME = 1.0
RELEASE_HOLD = 0.35
GEOMETRY_RELEASE_WINDOW = 0.25
GEOMETRY_MIN_SPAN = 0.20
RELEASE_RATE_KPH = 7.2
_IDX_N = ModelConstants.IDX_N
_MAX_MODEL_END = int(np.searchsorted(ModelConstants.T_IDXS, MAX_MODEL_TIME, side="right"))


@dataclass(frozen=True)
class CurveSpeed:
  approach_kph: float = NO_LIMIT_KPH
  curve_kph: float = NO_LIMIT_KPH
  distance: float = 0.0
  direction: float = 1.0


def curve_speed(model, v_ego, sensitivity=1.0, lower_limit_kph=30.0, *, speed_ratio=1.0, a_ego=0.0):
  """Find the tightest distance-adjusted speed constraint on a valid model path.

  A three-node median rejects isolated yaw spikes before taking any minimum.
  The time horizon bounds prediction age; the distance horizon bounds the road
  relevant to the vehicle, even when the model predicts a different speed.
  Invalid/slow nodes break the neighbourhood instead of bridging missing data.
  """
  if not (math.isfinite(v_ego) and math.isfinite(sensitivity) and math.isfinite(lower_limit_kph)
          and math.isfinite(speed_ratio) and math.isfinite(a_ego)):
    return None
  if sensitivity <= 0.0 or v_ego < 0.0:
    return None
  ratio = speed_ratio if 0.5 < speed_ratio <= 1.2 else 1.0
  try:
    pos = model.position
    px_all, py_all, pz_all = pos.x, pos.y, pos.z
    vel_all = model.velocity.x
    yaw_all = model.orientationRate.z
    if (len(px_all) != _IDX_N or len(py_all) != _IDX_N or len(pz_all) != _IDX_N
        or len(vel_all) != _IDX_N or len(yaw_all) != _IDX_N):
      return None
    n = _MAX_MODEL_END
  except (AttributeError, TypeError, ValueError):
    return None

  if n < 3:
    return None

  try:
    x0 = float(px_all[0])
    y0 = float(py_all[0])
    z0 = float(pz_all[0])
    if not (math.isfinite(x0) and math.isfinite(y0) and math.isfinite(z0)):
      return None

    dist = [0.0] * n
    cum = 0.0
    prev_x, prev_y, prev_z = x0, y0, z0
    sqrt = math.sqrt
    isfinite = math.isfinite
    for i in range(1, n):
      xi = float(px_all[i])
      yi = float(py_all[i])
      zi = float(pz_all[i])
      if not (isfinite(xi) and isfinite(yi) and isfinite(zi)):
        return None
      dx = xi - prev_x
      dy = yi - prev_y
      dz = zi - prev_z
      cum += sqrt(dx * dx + dy * dy + dz * dz)
      dist[i] = cum
      prev_x, prev_y, prev_z = xi, yi, zi

    max_distance = min(MAX_PREVIEW_DISTANCE, max(30.0, v_ego * MAX_MODEL_TIME))
    valid = [False] * n
    curv = [0.0] * n
    for i in range(n):
      vi = float(vel_all[i])
      yi = float(yaw_all[i])
      if isfinite(vi) and isfinite(yi) and vi >= MIN_MODEL_SPEED:
        valid[i] = True
        curv[i] = yi / vi
  except (IndexError, TypeError, ValueError):
    return None

  # Include time to unwind acceleration and build gentle braking, as well as
  # controller/actuator response. The downstream planner still enforces jerk.
  response_time = RESPONSE_TIME + (max(0.0, a_ego) + APPROACH_DECEL) / (2.0 * APPROACH_JERK)
  response_distance = v_ego * response_time
  floor_ms = max(5.0, lower_limit_kph) * ratio / 3.6
  sens = min(max(float(sensitivity), 0.5), 3.0)
  lateral_budget = TARGET_LAT_ACCEL / sens

  best_approach_kph = NO_LIMIT_KPH
  best_curve_kph = NO_LIMIT_KPH
  best_distance = 0.0
  best_direction = 1.0
  found_valid = False
  max_start = n - 3

  for i in range(n):
    di = dist[i]
    if di > max_distance:
      continue
    start = min(max(i - 1, 0), max_start)
    if not (valid[start] and valid[start + 1] and valid[start + 2]):
      continue
    # A stationary path with a nonzero velocity prediction is not usable.
    if dist[start + 2] - dist[start] < 0.05:
      continue
    found_valid = True
    a = curv[start]
    b = curv[start + 1]
    c = curv[start + 2]
    curve = a + b + c - min(a, b, c) - max(a, b, c)
    abs_curve = abs(curve)
    if abs_curve < 1e-6:
      continue
    curve_ms = max(floor_ms, sqrt(lateral_budget / abs_curve))
    braking_distance = max(0.0, di - response_distance)
    approach_ms = sqrt(curve_ms * curve_ms + 2.0 * APPROACH_DECEL * braking_distance)
    approach_kph = min(NO_LIMIT_KPH, approach_ms * 3.6 / ratio)
    if approach_kph < best_approach_kph:
      best_approach_kph = approach_kph
      best_curve_kph = min(NO_LIMIT_KPH, curve_ms * 3.6 / ratio)
      best_distance = di
      best_direction = math.copysign(1.0, curve)

  if not found_valid:
    return None
  return CurveSpeed(best_approach_kph, best_curve_kph, best_distance, best_direction)


class VisionCurveSpeed:
  """Tighten immediately; release against a short history of fresh geometry."""
  def __init__(self):
    self.speed = NO_LIMIT_KPH
    self.direction = 1.0
    self.last_time = None
    self.release_since = None
    self.geometry = deque()
    self.last_model_time = None

  def update(self, result, now, *, model_time=None):
    if not math.isfinite(now):
      return self.speed * self.direction
    dt = 0.0 if self.last_time is None else max(0.0, min(now - self.last_time, 0.2))
    self.last_time = now
    if result is not None and not math.isfinite(result.approach_kph):
      result = None
    if result is not None:
      # Re-reading one model frame is not independent confirmation of an exit.
      stamp = now if model_time is None else model_time
      if self.last_model_time is not None and stamp <= self.last_model_time:
        # Updated vehicle speed/acceleration can tighten the same model path.
        if result.approach_kph < self.speed:
          self.speed = result.approach_kph
          self.direction = result.direction
          self.geometry.clear()
        return self.speed * self.direction
      self.last_model_time = stamp
      if self.geometry and (now < self.geometry[-1][0] or now - self.geometry[-1][0] > GEOMETRY_MIN_SPAN):
        self.geometry.clear()
      self.geometry.append((now, result.approach_kph))
      while self.geometry and now - self.geometry[0][0] > GEOMETRY_RELEASE_WINDOW + 1e-9:
        self.geometry.popleft()
      target = result.approach_kph
      confirmed = len(self.geometry) >= 3 and now - self.geometry[0][0] >= GEOMETRY_MIN_SPAN - 1e-9
      if target <= self.speed:
        self.speed = target
        self.direction = result.direction
      elif confirmed:
        # Release the ceiling, not a commanded acceleration. The longitudinal
        # planner continues to enforce acceleration/jerk and other speed limits.
        self.speed = min(value for _, value in self.geometry)
      self.release_since = None
    else:
      # Missing/invalid geometry is not evidence that the road has straightened.
      self.geometry.clear()
      if self.release_since is None:
        self.release_since = now
      if now - self.release_since >= RELEASE_HOLD:
        self.speed = min(NO_LIMIT_KPH, self.speed + RELEASE_RATE_KPH * dt)
    return self.speed * self.direction
