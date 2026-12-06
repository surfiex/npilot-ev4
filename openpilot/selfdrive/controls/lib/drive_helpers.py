import numpy as np
from openpilot.common.constants import ACCELERATION_DUE_TO_GRAVITY
from openpilot.common.realtime import DT_CTRL, DT_MDL
from openpilot.selfdrive.controls.ntune import ntune_common_get

MIN_SPEED = 1.0
CONTROL_N = 17
# This is a turn radius smaller than most cars can achieve
MAX_CURVATURE = 0.2
MIN_STABLE_DELAY = 0.3

# EU guidelines (3.0 m/s^2 at highway speed; allow higher lateral accel at low/mid speed for IC ramps & tight turns)
MAX_LATERAL_JERK = 5.0  # m/s^3
MAX_LATERAL_ACCEL_NO_ROLL = 3.0  # m/s^2
MAX_LATERAL_ACCEL_NO_ROLL_LOW_SPEED = 4.2  # m/s^2
LATERAL_ACCEL_SPEED_BP_MS = (75.0 / 3.6, 120.0 / 3.6)


def max_lateral_accel_no_roll(v_ego: float) -> float:
  return float(np.interp(
    float(v_ego),
    LATERAL_ACCEL_SPEED_BP_MS,
    [MAX_LATERAL_ACCEL_NO_ROLL_LOW_SPEED, MAX_LATERAL_ACCEL_NO_ROLL],
  ))


def should_stop(v_ego: float, a_target: float) -> bool:
  return bool(v_ego < 0.3 and a_target < 0.1)

def clamp(val, min_val, max_val):
  clamped_val = float(np.clip(val, min_val, max_val))
  return clamped_val, clamped_val != val

def smooth_value(val, prev_val, tau, dt=DT_MDL):
  alpha = 1 - np.exp(-dt/tau) if tau > 0 else 1
  return alpha * val + (1 - alpha) * prev_val


# Low-speed E2E curvature smoothing: keep mild baseline above 30 km/h (and crisper turn-in on
# real corners), while adding gentle damping on straight/mild-curvature driving below 30 km/h
# where 1/v^2 amplifies model action noise into visible left-right steering ping-pong.
LANELESS_CURVATURE_SMOOTH_TAU = 0.08
LANELESS_CURVE_TURN_IN_TAU = 0.05
LANELESS_TURN_IN_CURV_BP = (0.004, 0.010)
LANELESS_LOW_SPEED_SMOOTH_EXTRA_TAU = 0.18
LANELESS_LOW_SPEED_SMOOTH_BP_MS = (3.0, 30.0 / 3.6)  # ~11..30 km/h
LANELESS_LOW_SPEED_CURV_BP = (0.006, 0.015)          # 1/m (R ~ 167..67 m): full damping straight, 0 on turns


def laneless_curvature_smooth_tau(v_ego: float, target_curvature: float, prev_curvature: float) -> float:
  curv_mag = max(abs(float(target_curvature)), abs(float(prev_curvature)))
  base_tau = float(np.interp(curv_mag, LANELESS_TURN_IN_CURV_BP, [LANELESS_CURVATURE_SMOOTH_TAU, LANELESS_CURVE_TURN_IN_TAU]))
  speed_weight = float(np.interp(v_ego, LANELESS_LOW_SPEED_SMOOTH_BP_MS, [1.0, 0.0]))
  if speed_weight <= 0.0:
    return base_tau
  straight_weight = float(np.interp(curv_mag, LANELESS_LOW_SPEED_CURV_BP, [1.0, 0.0]))
  return base_tau + LANELESS_LOW_SPEED_SMOOTH_EXTRA_TAU * speed_weight * straight_weight

def clip_curvature(v_ego, prev_curvature, new_curvature, roll, apply_path_factor: bool = True) -> tuple[float, bool]:
  # This function respects ISO lateral jerk and acceleration limits + a max curvature
  v_ego = max(v_ego, MIN_SPEED)
  max_curvature_rate = MAX_LATERAL_JERK / (v_ego ** 2)  # inexact calculation, check https://github.com/commaai/openpilot/pull/24755
  scaled_curvature = new_curvature * ntune_common_get('pathFactor') if apply_path_factor else new_curvature
  new_curvature = np.clip(scaled_curvature,
                          prev_curvature - max_curvature_rate * DT_CTRL,
                          prev_curvature + max_curvature_rate * DT_CTRL)

  roll_compensation = roll * ACCELERATION_DUE_TO_GRAVITY
  lat_accel_limit = max_lateral_accel_no_roll(v_ego)
  max_lat_accel = lat_accel_limit + roll_compensation
  min_lat_accel = -lat_accel_limit + roll_compensation
  new_curvature, limited_accel = clamp(new_curvature, min_lat_accel / v_ego ** 2, max_lat_accel / v_ego ** 2)

  new_curvature, limited_max_curv = clamp(new_curvature, -MAX_CURVATURE, MAX_CURVATURE)
  return float(new_curvature), limited_accel or limited_max_curv


def get_accel_from_plan(speeds, accels, t_idxs, action_t=DT_MDL):
  if len(speeds) == len(t_idxs):
    v_now = speeds[0]
    a_now = accels[0]
    if action_t < MIN_STABLE_DELAY:
      v_target = v_now + (action_t / MIN_STABLE_DELAY) * (np.interp(MIN_STABLE_DELAY, t_idxs, speeds) - v_now)
    else:
      v_target = np.interp(action_t, t_idxs, speeds)
    a_target = 2 * (v_target - v_now) / (action_t) - a_now
  else:
    a_target = 0.0
  return a_target

def curv_from_psis(psi_target, psi_rate, vego, action_t):
  vego = np.clip(vego, MIN_SPEED, np.inf)
  curv_from_psi = psi_target / (vego * action_t)
  return 2*curv_from_psi - psi_rate / vego

def get_curvature_from_plan(yaws, yaw_rates, t_idxs, vego, action_t):
  if action_t < MIN_STABLE_DELAY:
    psi_target = (action_t / MIN_STABLE_DELAY) * np.interp(MIN_STABLE_DELAY, t_idxs, yaws)
  else:
    psi_target = np.interp(action_t, t_idxs, yaws)
  psi_rate = yaw_rates[0]
  return curv_from_psis(psi_target, psi_rate, vego, action_t)
