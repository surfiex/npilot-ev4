#!/usr/bin/env python3
import json
import math
import os
import time
import numpy as np
from openpilot.cereal import log
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.common.realtime import DT_MDL
from openpilot.common.swaglog import cloudlog
# WARNING: imports outside of constants will not trigger a rebuild
from openpilot.selfdrive.modeld.constants import index_function, ModelConstants
from openpilot.selfdrive.controls.radard import _LEAD_ACCEL_TAU
from openpilot.selfdrive.controls.ntune import ntune_scc_get

if __name__ == '__main__':  # generating code
  from acados.acados_template import AcadosModel, AcadosOcp, AcadosOcpSolver
  from casadi import SX, vertcat
else:
  try:
    from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.acados_ocp_solver_pyx import AcadosOcpSolverCython
  except ImportError:
    AcadosOcpSolverCython = None

CRUISE_GAP_BP = [1., 2., 3., 4.]
CRUISE_GAP_V = [1.0, 1.2, 1.5, 1.8]

DYNAMIC_GAP_SHM_PATH = "/dev/shm/ev4_dynamic_gap.json"
# Speed breakpoints in m/s: [0, 10, 25, 50, 80, 100, 120] km/h
DYN_GAP_V_BP = [0.0, 2.78, 6.94, 13.89, 22.22, 27.78, 33.33]
DYN_GAP_T_FOLLOW: dict[int, list[float]] = {
  1: [0.75, 0.75, 0.80, 0.95, 1.30, 1.55, 1.75],
  2: [0.85, 0.85, 0.90, 1.10, 1.45, 1.75, 1.95],
  3: [1.00, 1.00, 1.05, 1.25, 1.65, 1.95, 2.15],
  4: [1.15, 1.15, 1.20, 1.40, 1.85, 2.15, 2.35],
}
DYN_GAP_STOP_DIST: dict[int, float] = {1: 3.8, 2: 4.4, 3: 5.0, 4: 5.6}
DYN_GAP_STOP_REF_M = 5.0
DYN_GAP_STOP_MIN_M = 3.5
DYN_GAP_STOP_MAX_M = 7.0
DYN_GAP_T_FOLLOW_MIN = 0.70
DYN_GAP_T_FOLLOW_MAX = 3.00
DYN_GAP_MAX_EMERG_BOOST_S = 0.45
DYN_GAP_APPROACH_PAD_MAX_M = 0.80


def _finite_float_or_none(val):
  try:
    if val is None:
      return None
    f = float(val)
    return f if math.isfinite(f) else None
  except (TypeError, ValueError):
    return None


def read_ev4_dynamic_gap_shm(
  max_age_s: float = 2.0,
  shm_path: str = DYNAMIC_GAP_SHM_PATH,
  *,
  now_mono: float | None = None,
) -> dict | None:
  try:
    with open(shm_path, "r", encoding="utf-8") as f:
      data = json.load(f)
    if not isinstance(data, dict):
      return None
    mono = _finite_float_or_none(data.get("mono"))
    if mono is not None:
      ref_mono = time.monotonic() if now_mono is None else float(now_mono)
      age = ref_mono - mono
      return data if (-0.5 <= age <= max_age_s) else None
    wall = _finite_float_or_none(data.get("wall"))
    if wall is not None:
      age_w = time.time() - wall
      return data if (-0.5 <= age_w <= max_age_s) else None
    return None
  except Exception:
    return None


def _personality_default_gap(personality) -> int:
  if personality == log.LongitudinalPersonality.aggressive:
    return 1
  if personality == log.LongitudinalPersonality.relaxed:
    return 3
  return 2


def compute_dynamic_gap_target(
  v_ego: float,
  cruise_gap: int,
  dynamic_enabled: bool,
  *,
  follow_factor: float = 1.0,
  stop_distance_setting: float = 5.0,
  personality=log.LongitudinalPersonality.standard,
  lead_one=None,
  lead_two=None,
  ev4_shm: dict | None = None,
  stock_fcw: bool = False,
  stock_aeb: bool = False,
) -> dict:
  """Compute Method-A dynamic auto GAP targets (t_follow, stop_distance) and telemetry."""
  v_raw = _finite_float_or_none(v_ego)
  v = max(0.0, v_raw if v_raw is not None else 0.0)
  ff_raw = _finite_float_or_none(follow_factor)
  ff = float(np.clip(ff_raw if ff_raw is not None else 1.0, 0.7, 1.4))
  sd_raw = _finite_float_or_none(stop_distance_setting)
  sd_set = float(np.clip(sd_raw if sd_raw is not None else DYN_GAP_STOP_REF_M, DYN_GAP_STOP_MIN_M, DYN_GAP_STOP_MAX_M))

  l1_present = bool(getattr(lead_one, "present", False)) if lead_one is not None else False
  d_rel1 = _finite_float_or_none(getattr(lead_one, "dRel", None)) if l1_present else None
  v_lead1 = _finite_float_or_none(getattr(lead_one, "vLead", None)) if l1_present else None
  v_rel1 = _finite_float_or_none(getattr(lead_one, "vRel", None)) if l1_present else None
  a_lead1 = _finite_float_or_none(getattr(lead_one, "aLeadK", None)) if l1_present else None
  l1_valid = bool(l1_present and d_rel1 is not None and 0.0 < d_rel1 <= 120.0)

  l2_present = bool(getattr(lead_two, "present", False)) if lead_two is not None else False
  d_rel2 = _finite_float_or_none(getattr(lead_two, "dRel", None)) if l2_present else None
  a_lead2 = _finite_float_or_none(getattr(lead_two, "aLeadK", None)) if l2_present else None
  l2_valid = bool(l2_present and d_rel2 is not None and 0.0 < d_rel2 <= 90.0)

  cg_raw = _finite_float_or_none(cruise_gap)
  cg = int(cg_raw) if cg_raw is not None else 0

  if not dynamic_enabled:
    gap = int(np.clip(cg, 1, 4)) if cg > 0 else 0
    base_t = float(np.interp(float(gap), CRUISE_GAP_BP, CRUISE_GAP_V)) if gap > 0 else get_T_FOLLOW(personality)
    eff_t = float(np.clip(base_t * ff, 0.8, 3.0))
    return {
      "enabled": False,
      "gap": gap,
      "base_t_follow": round(base_t, 3),
      "target_t_follow": round(eff_t, 3),
      "eff_t_follow": eff_t,
      "base_stop_dist": round(sd_set, 2),
      "target_stop_dist": round(sd_set, 2),
      "eff_stop_dist": sd_set,
      "emergency_boost_s": 0.0,
      "lead1_boost_s": 0.0,
      "lead2_boost_s": 0.0,
      "weather_boost_s": 0.0,
      "weather_reason": "",
      "approach_pad_m": 0.0,
      "v_ego_kph": round(v * 3.6, 1),
      "d_rel": round(d_rel1, 1) if l1_valid and d_rel1 is not None else None,
      "v_rel": round(v_rel1, 2) if l1_valid and v_rel1 is not None else None,
      "a_lead": round(a_lead1, 2) if l1_valid and a_lead1 is not None else None,
    }

  gap = int(np.clip(cg, 1, 4)) if cg > 0 else _personality_default_gap(personality)
  base_t = float(np.interp(v, DYN_GAP_V_BP, DYN_GAP_T_FOLLOW[gap]))

  lead1_boost = 0.0
  if l1_valid:
    a1 = a_lead1 if a_lead1 is not None else 0.0
    vr1 = v_rel1 if v_rel1 is not None else 0.0
    decel_b = float(np.interp(-a1, [1.0, 3.5], [0.0, 0.30]))
    close_scale = float(np.interp(v, [2.0, 6.0], [0.3, 1.0]))
    close_b = float(np.interp(-vr1, [2.0, 7.0], [0.0, 0.25])) * close_scale
    lead1_boost = min(0.40, max(decel_b, close_b) + 0.35 * min(decel_b, close_b))
  if stock_fcw or stock_aeb:
    lead1_boost = max(lead1_boost, DYN_GAP_MAX_EMERG_BOOST_S)

  lead2_boost = 0.0
  if l2_valid and v >= 5.5 and a_lead2 is not None and a_lead2 <= -1.5:
    lead2_boost = float(np.interp(-a_lead2, [1.5, 4.0], [0.0, 0.25]))

  emergency_boost = min(DYN_GAP_MAX_EMERG_BOOST_S, lead1_boost + 0.6 * lead2_boost)

  weather_reason = ""
  raw_w = 0.0
  if isinstance(ev4_shm, dict):
    ch = ev4_shm.get("chassis") if isinstance(ev4_shm.get("chassis"), dict) else {}
    tsr = ev4_shm.get("tsr") if isinstance(ev4_shm.get("tsr"), dict) else {}
    try:
      w_code = int(tsr.get("weather_code", 0) or 0)
    except (TypeError, ValueError):
      w_code = 0
    if bool(ch.get("slip_active")) or bool(tsr.get("icy_warn")) or w_code in (2, 3):
      raw_w = 0.35
      weather_reason = "icy_slip"
    elif bool(ch.get("wiper_wet_road")) or bool(ch.get("wiper_active")) or w_code == 1:
      raw_w = 0.25
      weather_reason = "rain_wiper"
  weather_boost = raw_w * float(np.interp(v, [2.78, 8.33], [0.25, 1.0]))

  target_t = float(np.clip(base_t * ff + emergency_boost + weather_boost, DYN_GAP_T_FOLLOW_MIN, DYN_GAP_T_FOLLOW_MAX))

  user_stop_delta = float(np.clip(sd_set - DYN_GAP_STOP_REF_M, -1.5, 2.0))
  base_stop = float(np.clip(DYN_GAP_STOP_DIST[gap] + user_stop_delta, DYN_GAP_STOP_MIN_M, DYN_GAP_STOP_MAX_M))
  speed_gate = float(np.interp(v, [2.0, 5.5], [0.0, 1.0]))
  urg = 0.0
  if l1_valid and d_rel1 is not None and d_rel1 <= 60.0:
    a1 = a_lead1 if a_lead1 is not None else 0.0
    vr1 = v_rel1 if v_rel1 is not None else 0.0
    urg = max(float(np.interp(-vr1, [1.5, 6.0], [0.0, 1.0])), float(np.interp(-a1, [0.8, 3.0], [0.0, 1.0])))
    if v_lead1 is not None and v_lead1 < 2.0 and d_rel1 <= 40.0:
      urg = max(urg, float(np.interp(v, [3.0, 10.0], [0.0, 0.75])))
  if stock_fcw or stock_aeb:
    urg = 1.0
  approach_pad = DYN_GAP_APPROACH_PAD_MAX_M * speed_gate * urg
  target_stop = float(np.clip(base_stop + approach_pad, DYN_GAP_STOP_MIN_M, DYN_GAP_STOP_MAX_M))

  return {
    "enabled": True,
    "gap": gap,
    "base_t_follow": round(base_t, 3),
    "target_t_follow": round(target_t, 3),
    "eff_t_follow": target_t,
    "base_stop_dist": round(base_stop, 2),
    "target_stop_dist": round(target_stop, 2),
    "eff_stop_dist": target_stop,
    "emergency_boost_s": round(emergency_boost, 3),
    "lead1_boost_s": round(lead1_boost, 3),
    "lead2_boost_s": round(lead2_boost, 3),
    "weather_boost_s": round(weather_boost, 3),
    "weather_reason": weather_reason,
    "approach_pad_m": round(approach_pad, 2),
    "v_ego_kph": round(v * 3.6, 1),
    "d_rel": round(d_rel1, 1) if l1_valid and d_rel1 is not None else None,
    "v_rel": round(v_rel1, 2) if l1_valid and v_rel1 is not None else None,
    "a_lead": round(a_lead1, 2) if l1_valid and a_lead1 is not None else None,
  }


class DynamicGapController:
  """Asymmetric slew-limited controller for Method-A dynamic auto GAP + 5 Hz SHM publisher."""

  def __init__(self) -> None:
    self.eff_t_follow: float | None = None
    self.eff_stop_dist: float | None = None
    self._last_gap: int | None = None
    self._last_enabled: bool | None = None
    self._last_state: dict | None = None
    self._last_shm_write_mono: float = 0.0

  def reset(self) -> None:
    self.eff_t_follow = None
    self.eff_stop_dist = None
    self._last_gap = None
    self._last_enabled = None

  def update(
    self,
    *,
    v_ego: float,
    cruise_gap: int,
    dynamic_enabled: bool,
    follow_factor: float = 1.0,
    stop_distance_setting: float = 5.0,
    personality=log.LongitudinalPersonality.standard,
    lead_one=None,
    lead_two=None,
    ev4_shm: dict | None = None,
    stock_fcw: bool = False,
    stock_aeb: bool = False,
    dt: float = DT_MDL,
    reset: bool = False,
    long_active: bool = False,
  ) -> dict:
    tgt = compute_dynamic_gap_target(
      v_ego=v_ego,
      cruise_gap=cruise_gap,
      dynamic_enabled=dynamic_enabled,
      follow_factor=follow_factor,
      stop_distance_setting=stop_distance_setting,
      personality=personality,
      lead_one=lead_one,
      lead_two=lead_two,
      ev4_shm=ev4_shm,
      stock_fcw=stock_fcw,
      stock_aeb=stock_aeb,
    )
    dt_s = float(np.clip(dt if math.isfinite(dt) and dt > 0.0 else DT_MDL, 0.005, 0.5))
    target_t = float(tgt["eff_t_follow"])
    target_s = float(tgt["eff_stop_dist"])
    snap = (
      reset
      or self.eff_t_follow is None
      or self.eff_stop_dist is None
      or tgt["gap"] != self._last_gap
      or bool(dynamic_enabled) != self._last_enabled
    )
    if snap:
      self.eff_t_follow = target_t
      self.eff_stop_dist = target_s
    else:
      t_up_rate = 0.60 if (tgt["emergency_boost_s"] >= 0.05 or stock_fcw or stock_aeb) else 0.25
      t_dn_rate = 0.25
      dt_step = target_t - self.eff_t_follow
      if dt_step > 0.0:
        self.eff_t_follow += min(dt_step, t_up_rate * dt_s)
      else:
        self.eff_t_follow += max(dt_step, -t_dn_rate * dt_s)

      s_step = target_s - self.eff_stop_dist
      if s_step > 0.0:
        self.eff_stop_dist += min(s_step, 1.20 * dt_s)
      else:
        self.eff_stop_dist += max(s_step, -0.60 * dt_s)

    self._last_gap = int(tgt["gap"])
    self._last_enabled = bool(dynamic_enabled)
    tgt["eff_t_follow"] = round(float(self.eff_t_follow), 3)
    tgt["eff_stop_dist"] = round(float(self.eff_stop_dist), 2)
    tgt["long_active"] = bool(long_active)
    self._last_state = tgt
    return tgt

  def maybe_write_shm(
    self,
    now: float | None = None,
    min_interval: float = 0.20,
    shm_path: str = DYNAMIC_GAP_SHM_PATH,
  ) -> bool:
    if self._last_state is None:
      return False
    t = time.monotonic() if now is None else float(now)
    if self._last_shm_write_mono > 0.0 and (t - self._last_shm_write_mono) < min_interval:
      return False
    payload = dict(self._last_state)
    payload["mono"] = round(t, 3)
    payload["wall"] = round(time.time(), 3)
    tmp_path = f"{shm_path}.tmp.{os.getpid()}"
    try:
      with open(tmp_path, "w", encoding="utf-8") as f:
        json.dump(payload, f, separators=(",", ":"))
      os.replace(tmp_path, shm_path)
      self._last_shm_write_mono = t
      return True
    except OSError:
      try:
        if os.path.exists(tmp_path):
          os.unlink(tmp_path)
      except OSError:
        pass
      return False

MODEL_NAME = 'long'
LONG_MPC_DIR = os.path.dirname(os.path.abspath(__file__))
EXPORT_DIR = os.path.join(LONG_MPC_DIR, "c_generated_code")
JSON_FILE = os.path.join(LONG_MPC_DIR, "acados_ocp_long.json")

LongitudinalPlanSource = log.LongitudinalPlan.LongitudinalPlanSource
MPC_SOURCES = (LongitudinalPlanSource.lead0, LongitudinalPlanSource.lead1)

X_DIM = 3
PARAM_DIM = 6
COST_E_DIM = 5
COST_DIM = COST_E_DIM + 1
CONSTR_DIM = 4

X_EGO_OBSTACLE_COST = 3.
X_EGO_COST = 0.
V_EGO_COST = 0.
A_EGO_COST = 0.
J_EGO_COST = 5.
A_CHANGE_COST = 200.
DANGER_ZONE_COST = 100.
CRASH_DISTANCE = .25
LEAD_DANGER_FACTOR = 0.75
MOVING_LEAD_DANGER_MAX = 0.90
LIMIT_COST = 1e6
ACADOS_SOLVER_TYPE = 'SQP_RTI'

# Fewer timestamps don't hurt performance and lead to
# much better convergence of the MPC with low iterations
N = 12
MAX_T = 10.0
T_IDXS_LST = [index_function(idx, max_val=MAX_T, max_idx=N) for idx in range(N+1)]

T_IDXS = np.array(T_IDXS_LST)
FCW_IDXS = T_IDXS < 5.0
T_DIFFS = np.diff(T_IDXS, prepend=[0.])
COMFORT_BRAKE = 2.5
STOP_DISTANCE = 6.0
MIN_X_LEAD_FACTOR = 0.5

# model/radar fusion
RADAR_RESIDUAL_DECAY_T = 2.0
RADAR_RESIDUAL_W = np.exp(-T_IDXS / RADAR_RESIDUAL_DECAY_T)
CLIP_MODEL_LEAD_ACCEL = 2.0
LEAD_FALLBACK_RANGE = [2.5, 3.5]

def get_jerk_factor(personality=log.LongitudinalPersonality.standard):
  if personality==log.LongitudinalPersonality.relaxed:
    return 1.0
  elif personality==log.LongitudinalPersonality.standard:
    return 1.0
  elif personality==log.LongitudinalPersonality.aggressive:
    return 0.5
  else:
    raise NotImplementedError("Longitudinal personality not supported")


def get_T_FOLLOW(personality=log.LongitudinalPersonality.standard):
  if personality in (log.LongitudinalPersonality.relaxed, log.LongitudinalPersonality.standard):
    return 1.45
  elif personality==log.LongitudinalPersonality.aggressive:
    return 1.25
  else:
    raise NotImplementedError("Longitudinal personality not supported")

def get_stopped_equivalence_factor(v_lead, brake=COMFORT_BRAKE):
  return (v_lead**2) / (2 * brake)

def get_safe_obstacle_distance(v_ego, t_follow):
  return (v_ego**2) / (2 * COMFORT_BRAKE) + t_follow * v_ego + STOP_DISTANCE

def moving_lead_danger_factors(lead_speeds, safe_distances, v_rel, *,
                               base_factor=LEAD_DANGER_FACTOR,
                               max_factor=MOVING_LEAD_DANGER_MAX,
                               brake=COMFORT_BRAKE):
  """Protect physical following gap when closing on a moving primary radar lead.

  The solver compares (gap + E_lead) against factor * S_ego. As E_lead grows at highway
  speed, a fixed factor eats deeper into the physical gap (S_ego - E_lead). Adding
  (1 - base) * E_lead / S_ego (capped at max_factor, faded smoothly over closing speed
  0.1..0.8 m/s) preserves physical margin without affecting stationary leads or opening gaps.
  """
  equivalent = get_stopped_equivalence_factor(lead_speeds, brake=brake)
  valid = (lead_speeds > 0.) & np.isfinite(equivalent) & (safe_distances > 0.) & np.isfinite(safe_distances)
  ratio = np.divide(equivalent, safe_distances, out=np.zeros_like(equivalent, dtype=np.float64), where=valid)
  increase = np.minimum((1. - base_factor) * ratio, max_factor - base_factor)
  closing = float(np.interp(-float(v_rel), [0.1, 0.8], [0., 1.]))
  return base_factor + closing * increase

def gen_long_model():
  model = AcadosModel()
  model.name = MODEL_NAME

  # states
  x_ego, v_ego, a_ego = SX.sym('x_ego'), SX.sym('v_ego'), SX.sym('a_ego')
  model.x = vertcat(x_ego, v_ego, a_ego)

  # controls
  j_ego = SX.sym('j_ego')
  model.u = vertcat(j_ego)

  # xdot
  x_ego_dot = SX.sym('x_ego_dot')
  v_ego_dot = SX.sym('v_ego_dot')
  a_ego_dot = SX.sym('a_ego_dot')
  model.xdot = vertcat(x_ego_dot, v_ego_dot, a_ego_dot)

  # runtime parameters
  a_min = SX.sym('a_min')
  a_max = SX.sym('a_max')
  x_obstacle = SX.sym('x_obstacle')
  a_prev = SX.sym('a_prev')
  lead_t_follow = SX.sym('lead_t_follow')
  lead_danger_factor = SX.sym('lead_danger_factor')
  model.p = vertcat(a_min, a_max, x_obstacle, a_prev, lead_t_follow, lead_danger_factor)

  # dynamics model
  f_expl = vertcat(v_ego, a_ego, j_ego)
  model.f_impl_expr = model.xdot - f_expl
  model.f_expl_expr = f_expl
  return model

def gen_long_ocp():
  ocp = AcadosOcp()
  ocp.model = gen_long_model()

  Tf = T_IDXS[-1]

  # set dimensions
  ocp.dims.N = N

  # set cost module
  ocp.cost.cost_type = 'NONLINEAR_LS'
  ocp.cost.cost_type_e = 'NONLINEAR_LS'

  QR = np.zeros((COST_DIM, COST_DIM))
  Q = np.zeros((COST_E_DIM, COST_E_DIM))

  ocp.cost.W = QR
  ocp.cost.W_e = Q

  x_ego, v_ego, a_ego = ocp.model.x[0], ocp.model.x[1], ocp.model.x[2]
  j_ego = ocp.model.u[0]

  a_min, a_max = ocp.model.p[0], ocp.model.p[1]
  x_obstacle = ocp.model.p[2]
  a_prev = ocp.model.p[3]
  lead_t_follow = ocp.model.p[4]
  lead_danger_factor = ocp.model.p[5]

  ocp.cost.yref = np.zeros((COST_DIM, ))
  ocp.cost.yref_e = np.zeros((COST_E_DIM, ))

  desired_dist_comfort = get_safe_obstacle_distance(v_ego, lead_t_follow)

  # The main cost in normal operation is how close you are to the "desired" distance
  # from an obstacle at every timestep. This obstacle can be a lead car
  # or other object. In e2e mode we can use x_position targets as a cost
  # instead.
  costs = [((x_obstacle - x_ego) - (desired_dist_comfort)) / (v_ego + 10.),
           x_ego,
           v_ego,
           a_ego,
           a_ego - a_prev,
           j_ego]
  ocp.model.cost_y_expr = vertcat(*costs)
  ocp.model.cost_y_expr_e = vertcat(*costs[:-1])

  # Constraints on speed, acceleration and desired distance to
  # the obstacle, which is treated as a slack constraint so it
  # behaves like an asymmetrical cost.
  constraints = vertcat(v_ego,
                        (a_ego - a_min),
                        (a_max - a_ego),
                        ((x_obstacle - x_ego) - lead_danger_factor * (desired_dist_comfort)) / (v_ego + 10.))
  ocp.model.con_h_expr = constraints

  x0 = np.zeros(X_DIM)
  ocp.constraints.x0 = x0
  ocp.parameter_values = np.array([-1.2, 1.2, 0.0, 0.0, get_T_FOLLOW(), LEAD_DANGER_FACTOR])


  # We put all constraint cost weights to 0 and only set them at runtime
  cost_weights = np.zeros(CONSTR_DIM)
  ocp.cost.zl = cost_weights
  ocp.cost.Zl = cost_weights
  ocp.cost.Zu = cost_weights
  ocp.cost.zu = cost_weights

  ocp.constraints.lh = np.zeros(CONSTR_DIM)
  ocp.constraints.uh = 1e4*np.ones(CONSTR_DIM)
  ocp.constraints.idxsh = np.arange(CONSTR_DIM)

  # The HPIPM solver can give decent solutions even when it is stopped early
  # Which is critical for our purpose where compute time is strictly bounded
  # We use HPIPM in the SPEED_ABS mode, which ensures fastest runtime. This
  # does not cause issues since the problem is well bounded.
  ocp.solver_options.qp_solver = 'PARTIAL_CONDENSING_HPIPM'
  ocp.solver_options.hessian_approx = 'GAUSS_NEWTON'
  ocp.solver_options.integrator_type = 'ERK'
  ocp.solver_options.nlp_solver_type = ACADOS_SOLVER_TYPE
  ocp.solver_options.qp_solver_cond_N = 1

  # More iterations take too much time and less lead to inaccurate convergence in
  # some situations. Ideally we would run just 1 iteration to ensure fixed runtime.
  ocp.solver_options.qp_solver_iter_max = 20
  ocp.solver_options.qp_tol = 1e-3

  # set prediction horizon
  ocp.solver_options.tf = Tf
  ocp.solver_options.shooting_nodes = T_IDXS

  ocp.code_export_directory = EXPORT_DIR
  return ocp


class _NumpyLongOcpSolverFallback:
  def __init__(self, n_steps):
    self.N = n_steps
    self.x = np.zeros((n_steps + 1, X_DIM))
    self.u = np.zeros((n_steps, 1))
    self.p = np.zeros((n_steps + 1, PARAM_DIM))
    self.x0 = np.zeros(X_DIM)

  def reset(self):
    self.x.fill(0.0)
    self.u.fill(0.0)

  def cost_set(self, stage, field, value):
    pass

  def constraints_set(self, stage, field, value):
    if stage == 0 and field == "lbx":
      self.x0 = np.array(value, dtype=float)

  def set(self, stage, field, value):
    if field == 'x':
      self.x[stage] = value
    elif field == 'p':
      self.p[stage] = value

  def get(self, stage, field):
    return self.x[stage].copy() if field == 'x' else self.u[stage].copy()

  def get_stats(self, name):
    return [0.0002]

  def solve(self):
    self.x[0] = self.x0
    for k in range(self.N):
      dt = float(T_DIFFS[k + 1])
      x_ego, v_ego, a_ego = self.x[k]
      a_min, a_max, x_obs, _, t_follow, _ = self.p[k]
      d_des = get_safe_obstacle_distance(max(v_ego, 0.0), t_follow)
      dist_err = (x_obs - x_ego) - d_des
      a_des = np.clip(0.25 * dist_err - 0.35 * a_ego, a_min, a_max)
      j_cmd = float(np.clip((a_des - a_ego) / max(dt, 0.05), -4.0, 4.0))
      self.u[k, 0] = j_cmd
      a_next = float(np.clip(a_ego + j_cmd * dt, a_min, a_max))
      v_next = float(max(0.0, v_ego + 0.5 * (a_ego + a_next) * dt))
      x_next = float(x_ego + 0.5 * (v_ego + v_next) * dt)
      self.x[k + 1] = [x_next, v_next, a_next]
    return 0


class LongitudinalMpc:
  def __init__(self, dt=DT_MDL):
    self.dt = dt
    if AcadosOcpSolverCython is not None:
      self.solver = AcadosOcpSolverCython(MODEL_NAME, ACADOS_SOLVER_TYPE, N)
    else:
      self.solver = _NumpyLongOcpSolverFallback(N)
    self.reset()
    self.source = LongitudinalPlanSource.cruise

  def reset(self):
    self.solver.reset()

    self.x_sol = np.zeros((N+1, X_DIM))
    self.u_sol = np.zeros((N, 1))
    self.v_solution = np.zeros(N+1)
    self.a_solution = np.zeros(N+1)
    self.j_solution = np.zeros(N)
    self.a_prev = np.array(self.a_solution)
    self.yref = np.zeros((N+1, COST_DIM))

    for i in range(N):
      self.solver.cost_set(i, "yref", self.yref[i])
    self.solver.cost_set(N, "yref", self.yref[N][:COST_E_DIM])

    self.params = np.zeros((N+1, PARAM_DIM))
    for i in range(N+1):
      self.solver.set(i, 'x', np.zeros(X_DIM))

    self.last_cloudlog_t = 0
    self.crash_cnt = 0.0
    self.solution_status = 0
    # timers
    self.solve_time = 0.0
    self.x0 = np.zeros(X_DIM)
    self.set_weights()

  def set_cost_weights(self, cost_weights, constraint_cost_weights):
    W = np.asfortranarray(np.diag(cost_weights))
    for i in range(N):
      # TODO don't hardcode A_CHANGE_COST idx
      # reduce the cost on (a-a_prev) later in the horizon.
      W[4,4] = cost_weights[4] * np.interp(T_IDXS[i], [0.0, 1.0, 2.0], [1.0, 1.0, 0.0])
      self.solver.cost_set(i, 'W', W)
    # Setting the slice without the copy make the array not contiguous,
    # causing issues with the C interface.
    self.solver.cost_set(N, 'W', np.copy(W[:COST_E_DIM, :COST_E_DIM]))

    # Set L2 slack cost on lower bound constraints
    Zl = np.array(constraint_cost_weights)
    for i in range(N):
      self.solver.cost_set(i, 'Zl', Zl)

  def set_weights(self, prev_accel_constraint=True, personality=log.LongitudinalPersonality.standard):
    jerk_factor = get_jerk_factor(personality)
    a_change_cost = A_CHANGE_COST if prev_accel_constraint else 0
    cost_weights = [X_EGO_OBSTACLE_COST, X_EGO_COST, V_EGO_COST, A_EGO_COST, jerk_factor * a_change_cost, jerk_factor * J_EGO_COST]
    constraint_cost_weights = [LIMIT_COST, LIMIT_COST, LIMIT_COST, DANGER_ZONE_COST]
    self.set_cost_weights(cost_weights, constraint_cost_weights)

  def set_cur_state(self, v, a):
    v_prev = self.x0[1]
    self.x0[1] = v
    self.x0[2] = a
    if abs(v_prev - v) > 2.:  # probably only helps if v < v_prev
      for i in range(N+1):
        self.solver.set(i, 'x', self.x0)

  @staticmethod
  def integrate_lead(x_lead, v_lead, a_lead_traj):
    v_lead_traj = np.clip(v_lead + np.cumsum(T_DIFFS * a_lead_traj), 0.0, 1e8)
    x_lead_traj = x_lead + np.cumsum(T_DIFFS * v_lead_traj)
    return np.column_stack((x_lead_traj, v_lead_traj))

  def process_lead(self, model_lead, radar_lead, stop_distance=STOP_DISTANCE):
    v_ego = self.x0[1]
    if radar_lead is not None and radar_lead.present:
      x_lead = radar_lead.dRel
      v_lead = radar_lead.vLead
      a_lead = radar_lead.aLeadK
      a_lead_tau = radar_lead.aLeadTau
      model_prob = radar_lead.modelProb
    else:
      # Fake a fast lead car, so mpc can keep running in the same mode
      x_lead = 50.0
      v_lead = v_ego + 10.0
      a_lead = 0.0
      a_lead_tau = _LEAD_ACCEL_TAU
      model_prob = 0.0

    # MPC will not converge if immediate crash is expected
    # Clip lead distance to what is still possible to brake for
    min_x_lead = MIN_X_LEAD_FACTOR * (v_ego + v_lead) * (v_ego - v_lead) / (-ACCEL_MIN * 2)
    x_lead = np.clip(x_lead, min_x_lead, 1e8)
    v_lead = np.clip(v_lead, 0.0, 1e8)
    a_lead = np.clip(a_lead, -10., 5.)

    # radar only lead traj estimate
    a_radar = a_lead * np.exp(-a_lead_tau * (T_IDXS**2) / 2.)
    radar_xv = self.integrate_lead(x_lead, v_lead, a_radar)

    if model_lead is not None and model_prob > 0.5:
      a_model = np.interp(T_IDXS, ModelConstants.LEAD_T_IDXS, np.clip(model_lead.a, -10., CLIP_MODEL_LEAD_ACCEL))
      a_lead_traj = np.clip(a_model + (a_lead - a_model[0]) * RADAR_RESIDUAL_W, -10., np.maximum(a_radar, CLIP_MODEL_LEAD_ACCEL))
      lead_xv = self.integrate_lead(x_lead, v_lead, a_lead_traj)

      # smoothly fall back to the more pessimistic radar trajectory when radar requires hard braking
      x_obs_radar = radar_xv[0, 0] + get_stopped_equivalence_factor(radar_xv[0, 1], brake=max(-ACCEL_MIN, -a_lead))
      d_hi, d_lo = (stop_distance + get_stopped_equivalence_factor(v_ego, brake=a) for a in LEAD_FALLBACK_RANGE)
      w = np.interp(x_obs_radar, [d_lo, d_hi + 0.5], [1.0, 0.0])

      x_obs_fused_comfort = lead_xv[:, 0] + get_stopped_equivalence_factor(lead_xv[:, 1])
      x_obs_radar_comfort = radar_xv[:, 0] + get_stopped_equivalence_factor(radar_xv[:, 1])
      pessimistic = np.where((x_obs_radar_comfort < x_obs_fused_comfort)[:, None], radar_xv, lead_xv)
      lead_xv = (1.0 - w) * lead_xv + w * pessimistic
      return lead_xv

    return radar_xv

  def update(self, modelV2, radarstate, personality=log.LongitudinalPersonality.standard, carstate=None, navi_obstacles=None, extra_obstacles=None,
             t_follow_override=None, stop_distance_override=None):
    tf_ovr = _finite_float_or_none(t_follow_override)
    if tf_ovr is not None:
      t_follow = float(np.clip(tf_ovr, DYN_GAP_T_FOLLOW_MIN, DYN_GAP_T_FOLLOW_MAX))
    else:
      if carstate is not None and carstate.cruiseState.leadDistanceBars > 0:
        cruise_gap = int(np.clip(carstate.cruiseState.leadDistanceBars, 1, 4))
        t_follow = float(np.interp(float(cruise_gap), CRUISE_GAP_BP, CRUISE_GAP_V))
      else:
        t_follow = get_T_FOLLOW(personality)
      t_follow = float(np.clip(t_follow * float(ntune_scc_get('followDistanceFactor')), 0.8, 3.0))

    sd_ovr = _finite_float_or_none(stop_distance_override)
    if sd_ovr is not None:
      stop_distance = float(np.clip(sd_ovr, DYN_GAP_STOP_MIN_M, DYN_GAP_STOP_MAX_M))
    else:
      stop_distance = ntune_scc_get('stopDistance')
    comfort_brake = ntune_scc_get('comportBrake')

    lead_xv_0 = self.process_lead(modelV2.leadsV3[0] if modelV2 is not None else None, radarstate.leadOne, stop_distance=stop_distance)
    lead_xv_1 = self.process_lead(modelV2.leadsV3[1] if modelV2 is not None else None, radarstate.leadTwo, stop_distance=stop_distance)

    # To estimate a safe distance from a moving lead, we calculate how much stopping
    # distance that lead needs as a minimum. We can add that to the current distance
    # and then treat that as a stopped car/obstacle at this new distance.
    lead_0_obstacle = lead_xv_0[:,0] + get_stopped_equivalence_factor(lead_xv_0[:,1], brake=comfort_brake)
    lead_1_obstacle = lead_xv_1[:,0] + get_stopped_equivalence_factor(lead_xv_1[:,1], brake=comfort_brake)

    x_obstacles = np.column_stack([lead_0_obstacle, lead_1_obstacle])
    if navi_obstacles is not None:
      for obstacle in navi_obstacles.obstacles:
        if obstacle.valid and len(obstacle.obstacle) == N + 1:
          x_obstacles = np.column_stack([x_obstacles, obstacle.obstacle])
    if extra_obstacles:
      for obs in extra_obstacles:
        if obs is not None and len(obs) == N + 1:
          x_obstacles = np.column_stack([x_obstacles, obs])

    # Apply nTune stopDistance offset while preserving pre-generated ACADOS PARAM_DIM = 6
    x_obstacles = x_obstacles - (stop_distance - STOP_DISTANCE)
    min_idx = int(np.argmin(x_obstacles[0]))
    self.source = MPC_SOURCES[min_idx] if min_idx < len(MPC_SOURCES) else LongitudinalPlanSource.cruise

    self.yref[:,:] = 0.0
    for i in range(N):
      self.solver.set(i, "yref", self.yref[i])
    self.solver.set(N, "yref", self.yref[N][:COST_E_DIM])

    # neokii: stronger danger zone when the lead is close (fits existing PARAM_DIM=6 slot)
    lead1 = radarstate.leadOne
    if getattr(lead1, 'present', False) and np.isfinite(lead1.dRel):
      lead_danger_factor = float(np.interp(lead1.dRel, [STOP_DISTANCE, 10.], [0.85, LEAD_DANGER_FACTOR]))
    else:
      lead_danger_factor = LEAD_DANGER_FACTOR

    stop_delta = STOP_DISTANCE - stop_distance
    danger_factors = np.full(N + 1, lead_danger_factor, dtype=np.float64)
    # carrot: scale danger factor up to 0.90 on primary moving-lead nodes while closing
    if (self.source == LongitudinalPlanSource.lead0 and getattr(lead1, 'present', False)
        and getattr(lead1, 'radar', False) and np.isfinite(lead1.vLead) and np.isfinite(lead1.vRel)
        and lead1.vLead > 0. and lead1.vRel < -0.1):
      v_ego = float(self.x0[1])
      gap_v = np.maximum(0.0, self.x_sol[:, 1] + v_ego - self.x_sol[0, 1])
      gap_safe_distance = np.maximum(1.0, get_safe_obstacle_distance(gap_v, t_follow) - stop_delta)
      # Only tighten horizon nodes where lead0 is strictly the limiting obstacle
      primary = x_obstacles[:, 0] < np.min(x_obstacles[:, 1:], axis=1)
      if np.any(primary):
        mv_factors = moving_lead_danger_factors(lead_xv_0[:, 1], gap_safe_distance, lead1.vRel, brake=comfort_brake)
        danger_factors[primary] = np.maximum(danger_factors[primary], mv_factors[primary])

    # kovapilot D6 compensation: shifting x_obstacles by +stop_delta leaves compiled ACADOS D6=6.0 intact;
    # adjust danger_factors so physical safety margin matches the configured stop_distance without recompiling.
    if abs(stop_delta) > 1e-6:
      d6_v = np.maximum(0.0, self.x_sol[:, 1] + float(self.x0[1]) - self.x_sol[0, 1])
      d6 = get_safe_obstacle_distance(d6_v, t_follow)  # uses compiled COMFORT_BRAKE = 2.5
      danger_factors = np.clip(danger_factors + (1.0 - danger_factors) * (stop_delta / d6), 0.65, 0.96)

    self.params[:,0] = ACCEL_MIN
    self.params[:,1] = ACCEL_MAX
    self.params[:,2] = np.min(x_obstacles, axis=1)
    self.params[:,3] = np.copy(self.a_prev)
    self.params[:,4] = t_follow
    self.params[:,5] = danger_factors

    self.run()
    if (np.any(lead_xv_0[FCW_IDXS,0] - self.x_sol[FCW_IDXS,0] < CRASH_DISTANCE) and
            radarstate.leadOne.modelProb > 0.9):
      self.crash_cnt += 1
    else:
      self.crash_cnt = 0

  def run(self):
    for i in range(N+1):
      self.solver.set(i, 'p', self.params[i])
    self.solver.constraints_set(0, "lbx", self.x0)
    self.solver.constraints_set(0, "ubx", self.x0)

    self.solution_status = self.solver.solve()
    self.solve_time = float(self.solver.get_stats('time_tot')[0])

    for i in range(N+1):
      self.x_sol[i] = self.solver.get(i, 'x')
    for i in range(N):
      self.u_sol[i] = self.solver.get(i, 'u')

    self.v_solution = self.x_sol[:,1]
    self.a_solution = self.x_sol[:,2]
    self.j_solution = self.u_sol[:,0]

    self.a_prev = np.interp(T_IDXS + self.dt, T_IDXS, self.a_solution)

    t = time.monotonic()
    if self.solution_status != 0:
      if t > self.last_cloudlog_t + 5.0:
        self.last_cloudlog_t = t
        cloudlog.warning(f"Long mpc reset, solution_status: {self.solution_status}")
      self.reset()


if __name__ == "__main__":
  ocp = gen_long_ocp()
  AcadosOcpSolver.generate(ocp, json_file=JSON_FILE)
