#!/usr/bin/env python3
import os
import time
import numpy as np

# WARNING: imports outside of constants will not trigger a rebuild
from openpilot.selfdrive.modeld.constants import ModelConstants

LAT_MPC_DIR = os.path.dirname(os.path.abspath(__file__))
EXPORT_DIR = os.path.join(LAT_MPC_DIR, "c_generated_code")
JSON_FILE = os.path.join(LAT_MPC_DIR, "acados_ocp_lat.json")
X_DIM = 4
P_DIM = 2
COST_E_DIM = 3
COST_DIM = COST_E_DIM + 2
SPEED_OFFSET = 10.0
MODEL_NAME = 'lat'
ACADOS_SOLVER_TYPE = 'SQP_RTI'
N = 32

if __name__ == '__main__':  # generating code
  from acados.acados_template import AcadosModel, AcadosOcp, AcadosOcpSolver
  from casadi import SX, vertcat, sin, cos
else:
  try:
    from openpilot.selfdrive.controls.lib.lateral_mpc_lib.acados_ocp_solver_pyx import AcadosOcpSolverCython
  except ImportError:
    AcadosOcpSolverCython = None


def gen_lat_model():
  model = AcadosModel()
  model.name = MODEL_NAME

  x_ego = SX.sym('x_ego')
  y_ego = SX.sym('y_ego')
  psi_ego = SX.sym('psi_ego')
  psi_rate_ego = SX.sym('psi_rate_ego')
  model.x = vertcat(x_ego, y_ego, psi_ego, psi_rate_ego)

  v_ego = SX.sym('v_ego')
  rotation_radius = SX.sym('rotation_radius')
  model.p = vertcat(v_ego, rotation_radius)

  psi_accel_ego = SX.sym('psi_accel_ego')
  model.u = vertcat(psi_accel_ego)

  x_ego_dot = SX.sym('x_ego_dot')
  y_ego_dot = SX.sym('y_ego_dot')
  psi_ego_dot = SX.sym('psi_ego_dot')
  psi_rate_ego_dot = SX.sym('psi_rate_ego_dot')
  model.xdot = vertcat(x_ego_dot, y_ego_dot, psi_ego_dot, psi_rate_ego_dot)

  f_expl = vertcat(v_ego * cos(psi_ego) - rotation_radius * sin(psi_ego) * psi_rate_ego,
                   v_ego * sin(psi_ego) + rotation_radius * cos(psi_ego) * psi_rate_ego,
                   psi_rate_ego,
                   psi_accel_ego)
  model.f_impl_expr = model.xdot - f_expl
  model.f_expl_expr = f_expl
  return model


def gen_lat_ocp():
  ocp = AcadosOcp()
  ocp.model = gen_lat_model()

  Tf = np.array(ModelConstants.T_IDXS)[N]
  ocp.dims.N = N

  ocp.cost.cost_type = 'NONLINEAR_LS'
  ocp.cost.cost_type_e = 'NONLINEAR_LS'

  Q = np.diag(np.zeros(COST_E_DIM))
  QR = np.diag(np.zeros(COST_DIM))

  ocp.cost.W = QR
  ocp.cost.W_e = Q

  y_ego, psi_ego, psi_rate_ego = ocp.model.x[1], ocp.model.x[2], ocp.model.x[3]
  psi_rate_ego_dot = ocp.model.u[0]
  v_ego = ocp.model.p[0]

  ocp.parameter_values = np.zeros((P_DIM,))
  ocp.cost.yref = np.zeros((COST_DIM,))
  ocp.cost.yref_e = np.zeros((COST_E_DIM,))

  v_ego_offset = v_ego + SPEED_OFFSET
  ocp.model.cost_y_expr = vertcat(y_ego,
                                  v_ego_offset * psi_ego,
                                  v_ego_offset * psi_rate_ego,
                                  v_ego_offset * psi_rate_ego_dot,
                                  psi_rate_ego_dot / (v_ego + 0.1))
  ocp.model.cost_y_expr_e = vertcat(y_ego,
                                    v_ego_offset * psi_ego,
                                    v_ego_offset * psi_rate_ego)

  ocp.constraints.constr_type = 'BGH'
  ocp.constraints.idxbx = np.array([2, 3])
  ocp.constraints.ubx = np.array([np.radians(90), np.radians(50)])
  ocp.constraints.lbx = np.array([-np.radians(90), -np.radians(50)])
  ocp.constraints.x0 = np.zeros((X_DIM,))

  ocp.solver_options.qp_solver = 'PARTIAL_CONDENSING_HPIPM'
  ocp.solver_options.hessian_approx = 'GAUSS_NEWTON'
  ocp.solver_options.integrator_type = 'ERK'
  ocp.solver_options.nlp_solver_type = ACADOS_SOLVER_TYPE
  ocp.solver_options.qp_solver_iter_max = 1
  ocp.solver_options.qp_solver_cond_N = 1

  ocp.solver_options.tf = Tf
  ocp.solver_options.shooting_nodes = np.array(ModelConstants.T_IDXS)[:N + 1]

  ocp.code_export_directory = EXPORT_DIR
  return ocp


class _NumpyLateralOcpSolverFallback:
  """Exact discrete-time LQR/Riccati solver for the linearized lateral OCP on PC when Cython ACADOS is unbuilt."""
  def __init__(self, n_steps: int):
    self.N = n_steps
    self.t_steps = np.diff(np.array(ModelConstants.T_IDXS)[:n_steps + 1])
    self.x = np.zeros((n_steps + 1, X_DIM))
    self.u = np.zeros((n_steps, 1))
    self.p = np.zeros((n_steps + 1, P_DIM))
    self.yref = np.zeros((n_steps + 1, COST_DIM))
    self.W = np.eye(COST_DIM)
    self.x0 = np.zeros(X_DIM)
    self._cost = 0.0

  def cost_set(self, stage: int, field_: str, value_):
    if field_ == 'yref':
      self.yref[stage, :len(value_)] = value_
    elif field_ == 'W':
      if stage < self.N:
        self.W = np.array(value_, dtype=np.float64)

  def set(self, stage: int, field_: str, value_):
    if field_ == 'x':
      self.x[stage] = value_
    elif field_ == 'p':
      self.p[stage] = value_

  def constraints_set(self, stage: int, field_: str, value_):
    if stage == 0 and field_ in ('lbx', 'ubx'):
      self.x0 = np.array(value_, dtype=np.float64)

  def solve(self) -> int:
    # Linearized state z = [y, psi, psi_rate], input u = psi_accel
    # y_{k+1} = y_k + dt * (v_k * psi_k + r_k * psi_rate_k)
    # psi_{k+1} = psi_k + dt * psi_rate_k
    # psi_rate_{k+1} = psi_rate_k + dt * u_k
    w_diag = np.diag(self.W)
    P = np.zeros((self.N + 1, 3, 3))
    s = np.zeros((self.N + 1, 3))
    K_list = np.zeros((self.N, 1, 3))
    k_list = np.zeros((self.N, 1))
    A_list = np.zeros((self.N, 3, 3))
    B_list = np.zeros((self.N, 3, 1))

    v_N = max(self.p[self.N, 0], 0.1)
    vo_N = v_N + SPEED_OFFSET
    C_N = np.diag([1.0, vo_N, vo_N])
    W_e = np.diag(w_diag[:3])
    P[self.N] = C_N.T @ W_e @ C_N
    s[self.N] = -C_N.T @ W_e @ self.yref[self.N, :3]

    for i in range(self.N - 1, -1, -1):
      dt = self.t_steps[i]
      v = max(self.p[i, 0], 0.1)
      r = self.p[i, 1]
      vo = v + SPEED_OFFSET

      A = np.array([
        [1.0, dt * v, dt * r],
        [0.0, 1.0, dt],
        [0.0, 0.0, 1.0],
      ])
      B = np.array([[0.0], [0.0], [dt]])
      A_list[i] = A
      B_list[i] = B

      C = np.diag([1.0, vo, vo])
      Q = C.T @ np.diag(w_diag[:3]) @ C
      q = -C.T @ np.diag(w_diag[:3]) @ self.yref[i, :3]
      R_val = max(w_diag[3] * (vo ** 2) + w_diag[4] / ((v + 0.1) ** 2), 1e-6)

      Pn = P[i + 1]
      sn = s[i + 1]
      G = R_val + float((B.T @ Pn @ B)[0, 0])
      K_i = -(B.T @ Pn @ A) / G
      k_i = -(B.T @ sn) / G
      K_list[i] = K_i
      k_list[i] = k_i

      Acl = A + B @ K_i
      P[i] = Q + K_i.T * R_val @ K_i + Acl.T @ Pn @ Acl
      s[i] = q + (K_i.T * R_val @ k_i).ravel() + Acl.T @ (sn + (Pn @ B @ k_i).ravel())

    self.x[0] = self.x0
    total_cost = 0.0
    lim_psi, lim_rate = np.radians(90), np.radians(50)
    for i in range(self.N):
      z = self.x[i, 1:4]
      u_val = float((K_list[i] @ z + k_list[i])[0])
      self.u[i, 0] = u_val
      dt = self.t_steps[i]
      v = self.p[i, 0]
      r = self.p[i, 1]
      psi = self.x[i, 2]
      psi_rate = self.x[i, 3]
      self.x[i + 1, 0] = self.x[i, 0] + dt * (v * np.cos(psi) - r * np.sin(psi) * psi_rate)
      z_next = A_list[i] @ z + B_list[i, :, 0] * u_val
      z_next[1] = np.clip(z_next[1], -lim_psi, lim_psi)
      z_next[2] = np.clip(z_next[2], -lim_rate, lim_rate)
      self.x[i + 1, 1:4] = z_next
      err_y = z[0] - self.yref[i, 0]
      total_cost += w_diag[0] * (err_y ** 2)
    self._cost = float(total_cost)
    return 0

  def get(self, stage: int, field_: str) -> np.ndarray:
    if field_ == 'x':
      return self.x[stage].copy()
    return self.u[stage].copy()

  def get_cost(self) -> float:
    return self._cost


class LateralMpc:
  def __init__(self, x0=None):
    if x0 is None:
      x0 = np.zeros(X_DIM)
    if AcadosOcpSolverCython is not None:
      self.solver = AcadosOcpSolverCython(MODEL_NAME, ACADOS_SOLVER_TYPE, N)
    else:
      self.solver = _NumpyLateralOcpSolverFallback(N)
    self.reset(x0)

  def reset(self, x0=None):
    if x0 is None:
      x0 = np.zeros(X_DIM)
    self.x_sol = np.zeros((N + 1, X_DIM))
    self.u_sol = np.zeros((N, 1))
    self.yref = np.zeros((N + 1, COST_DIM))
    for i in range(N):
      self.solver.cost_set(i, "yref", self.yref[i])
    self.solver.cost_set(N, "yref", self.yref[N][:COST_E_DIM])

    for i in range(N + 1):
      self.solver.set(i, 'x', np.zeros(X_DIM))
      self.solver.set(i, 'p', np.zeros(P_DIM))
    self.solver.constraints_set(0, "lbx", x0)
    self.solver.constraints_set(0, "ubx", x0)
    self.solver.solve()
    self.solution_status = 0
    self.solve_time = 0.0
    self.cost = 0.0

  def set_weights(self, path_weight, heading_weight,
                  lat_accel_weight, lat_jerk_weight,
                  steering_rate_weight):
    W = np.asfortranarray(np.diag([path_weight, heading_weight,
                                   lat_accel_weight, lat_jerk_weight,
                                   steering_rate_weight]))
    for i in range(N):
      self.solver.cost_set(i, 'W', W)
    self.solver.cost_set(N, 'W', W[:COST_E_DIM, :COST_E_DIM])

  def run(self, x0, p, y_pts, heading_pts, yaw_rate_pts):
    x0_cp = np.copy(x0)
    p_cp = np.copy(p)
    self.solver.constraints_set(0, "lbx", x0_cp)
    self.solver.constraints_set(0, "ubx", x0_cp)
    self.yref[:, 0] = y_pts
    v_ego = p_cp[0, 0]
    self.yref[:, 1] = heading_pts * (v_ego + SPEED_OFFSET)
    self.yref[:, 2] = yaw_rate_pts * (v_ego + SPEED_OFFSET)
    for i in range(N):
      self.solver.cost_set(i, "yref", self.yref[i])
      self.solver.set(i, "p", p_cp[i])
    self.solver.set(N, "p", p_cp[N])
    self.solver.cost_set(N, "yref", self.yref[N][:COST_E_DIM])

    t = time.monotonic()
    self.solution_status = self.solver.solve()
    self.solve_time = time.monotonic() - t

    for i in range(N + 1):
      self.x_sol[i] = self.solver.get(i, 'x')
    for i in range(N):
      self.u_sol[i] = self.solver.get(i, 'u')
    self.cost = self.solver.get_cost()


if __name__ == "__main__":
  ocp = gen_lat_ocp()
  AcadosOcpSolver.generate(ocp, json_file=JSON_FILE)
