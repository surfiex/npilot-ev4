#!/usr/bin/env python3
import math
from numbers import Number

from openpilot.cereal import log
from opendbc.car.structs import car
import openpilot.cereal.messaging as messaging
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.realtime import config_realtime_process, DT_CTRL, Priority, Ratekeeper
from openpilot.common.swaglog import cloudlog

from opendbc.car.car_helpers import interfaces
from opendbc.car.vehicle_model import VehicleModel
from openpilot.selfdrive.controls.lib.drive_helpers import clip_curvature, laneless_curvature_smooth_tau, smooth_value
from openpilot.selfdrive.controls.lib.latcontrol import LatControl
from openpilot.selfdrive.controls.lib.latcontrol_pid import LatControlPID
from openpilot.selfdrive.controls.lib.latcontrol_angle import LatControlAngle, STEER_ANGLE_SATURATION_THRESHOLD
from openpilot.selfdrive.controls.lib.latcontrol_curvature import LatControlCurvature
from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
from openpilot.selfdrive.controls.lib.longcontrol import LongControl
from openpilot.selfdrive.modeld.modeld import LAT_SMOOTH_SECONDS
from openpilot.selfdrive.locationd.helpers import PoseCalibrator, Pose
from openpilot.selfdrive.controls.ntune import ntune_common_enabled, ntune_common_get, ntune_scc_get
from openpilot.selfdrive.controls.neokii.lane_planner import CornerLaneCenterGuard, LanePlanner

try:
  from opendbc.car.hyundai.spas import read_ev4_atc_status_shm
except Exception:
  def read_ev4_atc_status_shm(*_args, **_kwargs):
    return None

try:
  from openpilot.selfdrive.controls.neokii.ev4_adas_navi import read_ev4_adas_navi_shm
except Exception:
  def read_ev4_adas_navi_shm(*_args, **_kwargs):
    return None

State = log.SelfdriveState.OpenpilotState
Desire = log.Desire
LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection
LongitudinalPlanSource = log.LongitudinalPlan.LongitudinalPlanSource

ABORT_GUARD_MAX_SEC = 3.2
ABORT_GUARD_MIN_SEC = 0.6
ABORT_GUARD_PROB_RELEASE = 0.08
ABORT_GUARD_CURV_MARGIN = 0.0004
ABORT_GUARD_REF_TAU = 0.35

ENTRY_ASSIST_START_S = 0.20
ENTRY_ASSIST_END_S = 1.05
ENTRY_ASSIST_RAMP_S = 0.30
ENTRY_ASSIST_MIN_SPEED_MS = 50.0 * CV.KPH_TO_MS
ENTRY_ASSIST_MAX_E2E_CURV = 0.0007
ENTRY_ASSIST_TARGET_MIN_CURV = 0.00038
ENTRY_ASSIST_MAX_DELTA_CURV = 0.00025
ENTRY_ASSIST_IMU_FADE_START_G = 0.10
ENTRY_ASSIST_IMU_FADE_END_G = 0.14
ENTRY_ASSIST_YAW_MAX_DPS = 8.0
ABORT_GUARD_POST_CROSS_JUMP_M = 1.5
ABORT_GUARD_MAX_CENTER_DELTA = 0.0005

# Dedicated smooth lane-change curvature envelope (prevents abrupt 10+ deg entry snaps & post-entry overshoot)
LC_SMOOTH_ENTRY_S = 1.20
LC_SMOOTH_ENTRY_TAU = 0.22
LC_SMOOTH_FINISH_TAU = 0.14
LC_SMOOTH_TAIL_S = 0.50
LC_ENTRY_MAX_LAT_JERK = 1.6
LC_FINISH_MAX_LAT_JERK = 2.2
LC_ENTRY_CURV_RATE_MIN = 0.0022
LC_ENTRY_CURV_RATE_MAX = 0.0068
LC_FINISH_CURV_RATE_MIN = 0.0028
LC_FINISH_CURV_RATE_MAX = 0.0090


class LaneChangeCurvatureSmoother:
  """Dedicated calm curvature rate & filter envelope during lane changes.

  Replaces the sharp-corner 0.03s tau / 5.0 m/s^3 jerk path during laneChangeStarting,
  laneChangeFinishing, and a 0.5s handoff tail so entry is smooth without sacrificing
  road-curve tracking or emergency abort responsiveness.
  """

  def __init__(self, dt: float = DT_CTRL):
    self.dt = float(dt)
    self._elapsed: float = 0.0
    self._tail_rem: float = 0.0

  def reset(self) -> None:
    self._elapsed = 0.0
    self._tail_rem = 0.0

  def update(
    self,
    *,
    lat_active: bool,
    lc_state,
    v_ego: float,
    target_curv: float,
    prev_curv: float,
    normal_tau: float,
    abort_guard_active: bool = False,
    steering_pressed: bool = False,
  ) -> tuple[float, bool]:
    if (
      not lat_active
      or abort_guard_active
      or steering_pressed
      or not math.isfinite(float(target_curv))
      or not math.isfinite(float(prev_curv))
    ):
      self.reset()
      return float(target_curv), False

    v = max(float(v_ego), 5.0)
    if lc_state == LaneChangeState.laneChangeStarting:
      self._elapsed += self.dt
      self._tail_rem = LC_SMOOTH_TAIL_S
      u = min(1.0, self._elapsed / LC_SMOOTH_ENTRY_S)
      tau = LC_SMOOTH_ENTRY_TAU + u * (LC_SMOOTH_FINISH_TAU - LC_SMOOTH_ENTRY_TAU)
      jerk = LC_ENTRY_MAX_LAT_JERK + u * (LC_FINISH_MAX_LAT_JERK - LC_ENTRY_MAX_LAT_JERK)
      r_min = LC_ENTRY_CURV_RATE_MIN + u * (LC_FINISH_CURV_RATE_MIN - LC_ENTRY_CURV_RATE_MIN)
      r_max = LC_ENTRY_CURV_RATE_MAX + u * (LC_FINISH_CURV_RATE_MAX - LC_ENTRY_CURV_RATE_MAX)
      max_rate = max(r_min, min(r_max, jerk / (v * v)))
      smoothed = smooth_value(float(target_curv), float(prev_curv), tau, dt=self.dt)
      step = max_rate * self.dt
      out = max(float(prev_curv) - step, min(float(prev_curv) + step, float(smoothed)))
      return float(out), True

    if lc_state == LaneChangeState.laneChangeFinishing:
      self._elapsed = LC_SMOOTH_ENTRY_S
      self._tail_rem = LC_SMOOTH_TAIL_S
      max_rate = max(LC_FINISH_CURV_RATE_MIN, min(LC_FINISH_CURV_RATE_MAX, LC_FINISH_MAX_LAT_JERK / (v * v)))
      smoothed = smooth_value(float(target_curv), float(prev_curv), LC_SMOOTH_FINISH_TAU, dt=self.dt)
      step = max_rate * self.dt
      out = max(float(prev_curv) - step, min(float(prev_curv) + step, float(smoothed)))
      return float(out), True

    if self._tail_rem > 0.0:
      self._elapsed = 0.0
      w = max(0.0, min(1.0, self._tail_rem / LC_SMOOTH_TAIL_S))
      self._tail_rem = max(0.0, self._tail_rem - self.dt)
      tau = float(normal_tau) + w * (LC_SMOOTH_FINISH_TAU - float(normal_tau))
      smoothed = smooth_value(float(target_curv), float(prev_curv), tau, dt=self.dt)
      return float(smoothed), True

    self._elapsed = 0.0
    return float(target_curv), False


class LaneChangeEntryAssist:
  """Subtle, IMU-governed initial curvature nudge to cure E2E lane-change entry hesitation.

  Sign convention: LEFT = negative curvature, RIGHT = positive curvature.
  Only injects up to 0.00035 1/m when E2E has not yet reached 0.00045 1/m in the target
  direction, linearly fades to 0 from 0.10G -> 0.14G via EV4 100Hz 0x04A IMU lateral G,
  and resets immediately on lane crossing, driver torque, or abort guard activation.
  """

  def __init__(self, dt: float = DT_CTRL):
    self.dt = float(dt)
    self.timer: float = 0.0
    self.crossed: bool = False
    self.near_line: bool = False
    self.prev_y: float | None = None
    self.out_curv: float = 0.0

  def reset(self) -> None:
    self.timer = 0.0
    self.crossed = False
    self.near_line = False
    self.prev_y = None
    self.out_curv = 0.0

  def _update_crossing(self, model_v2, lc_dir) -> bool:
    lane_lines = getattr(model_v2, "laneLines", None)
    if not lane_lines or len(lane_lines) < 3:
      return self.crossed
    line = lane_lines[1] if lc_dir == LaneChangeDirection.left else lane_lines[2]
    ys = getattr(line, "y", None)
    if ys is None or len(ys) < 1:
      return self.crossed
    raw_y = float(ys[0])
    if not math.isfinite(raw_y):
      return self.crossed
    y_side = -raw_y if lc_dir == LaneChangeDirection.left else raw_y
    if self.prev_y is not None:
      if abs(y_side - self.prev_y) >= 1.5 or (self.near_line and y_side <= 0.70):
        self.crossed = True
    elif y_side <= 0.70:
      self.crossed = True
    if 0.0 <= y_side <= 1.0:
      self.near_line = True
    self.prev_y = y_side
    return self.crossed

  def update(
    self,
    *,
    enabled: bool,
    lat_active: bool,
    lc_state,
    lc_dir,
    v_ego: float,
    e2e_curv: float,
    model_v2,
    abort_guard_active: bool,
    steering_pressed: bool,
    lat_g: float = 0.0,
    yaw_rate_dps: float = 0.0,
  ) -> float:
    if (
      not enabled
      or not lat_active
      or abort_guard_active
      or steering_pressed
      or lc_state != LaneChangeState.laneChangeStarting
      or lc_dir not in (LaneChangeDirection.left, LaneChangeDirection.right)
      or v_ego < ENTRY_ASSIST_MIN_SPEED_MS
      or not math.isfinite(float(e2e_curv))
      or abs(float(e2e_curv)) > ENTRY_ASSIST_MAX_E2E_CURV
    ):
      self.reset()
      return 0.0

    self._update_crossing(model_v2, lc_dir)
    self.timer += self.dt
    if self.crossed or self.timer > ENTRY_ASSIST_END_S:
      self.out_curv = 0.0
      return 0.0
    if self.timer < ENTRY_ASSIST_START_S:
      self.out_curv = 0.0
      return 0.0

    abs_g = abs(float(lat_g)) if math.isfinite(float(lat_g)) else 0.0
    abs_yaw = abs(float(yaw_rate_dps)) if math.isfinite(float(yaw_rate_dps)) else 0.0
    if abs_g >= ENTRY_ASSIST_IMU_FADE_END_G or abs_yaw >= ENTRY_ASSIST_YAW_MAX_DPS:
      imu_gain = 0.0
    elif abs_g <= ENTRY_ASSIST_IMU_FADE_START_G:
      imu_gain = 1.0
    else:
      imu_gain = (ENTRY_ASSIST_IMU_FADE_END_G - abs_g) / (ENTRY_ASSIST_IMU_FADE_END_G - ENTRY_ASSIST_IMU_FADE_START_G)

    sign = -1.0 if lc_dir == LaneChangeDirection.left else 1.0
    e2e_toward = sign * float(e2e_curv)
    deficit = max(0.0, ENTRY_ASSIST_TARGET_MIN_CURV - max(0.0, e2e_toward))
    mag = min(ENTRY_ASSIST_MAX_DELTA_CURV, deficit)
    ramp_in = min(1.0, (self.timer - ENTRY_ASSIST_START_S) / ENTRY_ASSIST_RAMP_S)
    ramp_out = min(1.0, max(0.0, (ENTRY_ASSIST_END_S - self.timer) / 0.25))
    target_delta = sign * mag * ramp_in * ramp_out * imu_gain
    self.out_curv = smooth_value(target_delta, self.out_curv, 0.08, dt=self.dt)
    return float(self.out_curv)


class LaneChangeAbortCurvatureGuard:
  """Layer-2 deterministic guard preventing zombie E2E lane changes after an abort.

  In openpilot E2E, modeld only sends rising-edge desire pulses, so modelV2.meta.desireState
  can stay pinned near 1.0 for 2-3 s after DesireHelper aborts (e.g. mid-LC BSD trigger).
  This guard latches the pre-LC road curvature and clamps desiredCurvature so E2E can NEVER
  steer further toward the aborted lane (left = negative curv, right = positive curv), while
  forcing CornerLaneCenterGuard active to pull the vehicle back into its original lane.
  """

  def __init__(self, dt: float = DT_CTRL):
    self.dt = float(dt)
    self.active_dir: str = "none"
    self.timer: float = 0.0
    self.ref_curv: float = 0.0
    self._prev_lc_state = LaneChangeState.off
    self._prev_lc_dir = LaneChangeDirection.none
    self._abort_prev_y: float | None = None
    self.crossed_after_abort: bool = False

  def reset(self) -> None:
    self.active_dir = "none"
    self.timer = 0.0
    self.ref_curv = 0.0
    self._prev_lc_state = LaneChangeState.off
    self._prev_lc_dir = LaneChangeDirection.none
    self._abort_prev_y = None
    self.crossed_after_abort = False

  @staticmethod
  def _side_line_y(model_v2, direction: str) -> float | None:
    lane_lines = getattr(model_v2, "laneLines", None)
    if not lane_lines or len(lane_lines) < 3 or direction not in ("left", "right"):
      return None
    line = lane_lines[1] if direction == "left" else lane_lines[2]
    ys = getattr(line, "y", None)
    if ys is None or len(ys) < 1:
      return None
    raw_y = float(ys[0])
    if not math.isfinite(raw_y):
      return None
    return -raw_y if direction == "left" else raw_y

  @staticmethod
  def _aborted_desire_prob(model_v2, direction: str) -> float:
    meta = getattr(model_v2, "meta", None)
    ds = getattr(meta, "desireState", None) if meta is not None else None
    if ds is None or len(ds) <= max(int(Desire.laneChangeLeft), int(Desire.laneChangeRight)):
      return 0.0
    idx = int(Desire.laneChangeLeft) if direction == "left" else int(Desire.laneChangeRight)
    val = float(ds[idx])
    return val if math.isfinite(val) else 0.0

  def update(
    self,
    *,
    lat_active: bool,
    lc_state,
    lc_dir,
    e2e_curv: float,
    model_v2,
    shm_abort_dir: str = "none",
  ) -> tuple[bool, float]:
    """Returns (guard_active, clamped_e2e_curv)."""
    curv = float(e2e_curv) if math.isfinite(float(e2e_curv)) else 0.0
    if not lat_active:
      self.reset()
      return False, curv

    # Trigger 1: Local edge detection (laneChangeStarting -> off/preLaneChange without finishing)
    self.crossed_after_abort = False
    aborted_locally = (
      self._prev_lc_state == LaneChangeState.laneChangeStarting
      and lc_state in (LaneChangeState.off, LaneChangeState.preLaneChange)
    )
    if aborted_locally:
      if self._prev_lc_dir == LaneChangeDirection.left:
        self.active_dir = "left"
        self.timer = 0.0
        self._abort_prev_y = self._side_line_y(model_v2, "left")
      elif self._prev_lc_dir == LaneChangeDirection.right:
        self.active_dir = "right"
        self.timer = 0.0
        self._abort_prev_y = self._side_line_y(model_v2, "right")

    # Trigger 2: Authoritative SHM abort_guard_dir from DesireHelper (only when not actively starting LC)
    if lc_state == LaneChangeState.laneChangeStarting:
      self.active_dir = "none"
      self.timer = 0.0
      self._abort_prev_y = None
    elif shm_abort_dir in ("left", "right") and self.active_dir != shm_abort_dir:
      self.active_dir = shm_abort_dir
      self.timer = 0.0
      self._abort_prev_y = self._side_line_y(model_v2, shm_abort_dir)

    # Track road curvature smoothly ONLY while genuinely not lane-changing and not abort-guarded
    if self.active_dir == "none" and not aborted_locally and lc_state in (LaneChangeState.off, LaneChangeState.preLaneChange):
      alpha = self.dt / (ABORT_GUARD_REF_TAU + self.dt)
      self.ref_curv += alpha * (curv - self.ref_curv)

    self._prev_lc_state = lc_state
    self._prev_lc_dir = lc_dir

    if self.active_dir == "none":
      return False, curv

    # If vehicle physically crossed into the new lane despite the abort, release immediately so we never fight the new lane!
    y_now = self._side_line_y(model_v2, self.active_dir)
    if y_now is not None:
      if self._abort_prev_y is not None and abs(y_now - self._abort_prev_y) >= ABORT_GUARD_POST_CROSS_JUMP_M:
        self.active_dir = "none"
        self.timer = 0.0
        self._abort_prev_y = None
        self.crossed_after_abort = True
        return False, curv
      self._abort_prev_y = y_now

    self.timer += self.dt
    prob = self._aborted_desire_prob(model_v2, self.active_dir)
    if self.timer >= ABORT_GUARD_MAX_SEC or (
      self.timer >= ABORT_GUARD_MIN_SEC
      and prob < ABORT_GUARD_PROB_RELEASE
      and shm_abort_dir != self.active_dir
    ):
      self.active_dir = "none"
      self.timer = 0.0
      self._abort_prev_y = None
      return False, curv

    # Openpilot curvature sign: negative = LEFT steer, positive = RIGHT steer.
    if self.active_dir == "left":
      clamped = max(curv, self.ref_curv - ABORT_GUARD_CURV_MARGIN)
    else:
      clamped = min(curv, self.ref_curv + ABORT_GUARD_CURV_MARGIN)
    return True, clamped

  def filter_center_guard_delta(self, guard_delta_curv: float) -> float:
    """Prevent CornerLaneCenterGuard from pushing into the aborted direction or slamming on abort recovery."""
    d = float(guard_delta_curv) if math.isfinite(float(guard_delta_curv)) else 0.0
    if self.active_dir == "left":
      return max(0.0, min(ABORT_GUARD_MAX_CENTER_DELTA, d))
    if self.active_dir == "right":
      return min(0.0, max(-ABORT_GUARD_MAX_CENTER_DELTA, d))
    return d

from openpilot.selfdrive.controls.neokii.ev4_safety_guards import AngleCommandFilter
ACTUATOR_FIELDS = tuple(car.CarControl.Actuators.schema.fields.keys())

MAD_DECEL_LEAD_ENTER_ACCEL = -0.45
MAD_DECEL_OPEN_ROAD_ENTER_ACCEL = -0.75
MAD_DECEL_LEAD_EXIT_ACCEL = -0.15
MAD_DECEL_OPEN_ROAD_EXIT_ACCEL = -0.25
MAD_DECEL_CONFIRM_FRAMES = 25
MAD_DECEL_CLOSE_LEAD_MIN_D = 60.0
MAD_DECEL_CLOSE_LEAD_TIME_S = 2.5
MAD_DECEL_STOP_LEAD_MAX_D = 15.0

ANGLE_ENVELOPE_SUSPEND_PRESSED_DEG = 176.7
ANGLE_ENVELOPE_SUSPEND_ABS_DEG = 185.0
ANGLE_ENVELOPE_SPAS_ABS_DEG = 455.0
ANGLE_ENVELOPE_RESUME_DEG = 165.0
ANGLE_ENVELOPE_RESUME_HOLD_S = 0.3
LIVE_SR_CLAMP_LOW_FACTOR = 0.94
LIVE_SR_CLAMP_HIGH_FACTOR = 1.04


class MadDecelAssistGuard:
  """Engages MAD deceleration assist only on genuine lead/strong-E2E braking, preventing SCC chatter on EV regen coasting."""

  def __init__(self, confirm_frames: int = MAD_DECEL_CONFIRM_FRAMES):
    self.confirm_frames = int(confirm_frames)
    self.active = False
    self.req_frames = 0

  def reset(self):
    self.active = False
    self.req_frames = 0

  def update(self, *, eligible: bool, v_ego: float, plan_a_target: float,
             plan_should_stop: bool, plan_source, lead_one) -> tuple[bool, bool]:
    if not eligible:
      self.reset()
      return False, False

    lead_present = bool(lead_one is not None and getattr(lead_one, 'present', False))
    lead_d = float(getattr(lead_one, 'dRel', 999.0)) if lead_present else 999.0
    lead_v = float(getattr(lead_one, 'vLead', 99.0)) if lead_present else 99.0
    lead_ok = lead_present and math.isfinite(lead_d) and lead_d > 0.5
    close_lead_dist = max(MAD_DECEL_CLOSE_LEAD_MIN_D, float(v_ego) * MAD_DECEL_CLOSE_LEAD_TIME_S)
    has_close_lead = lead_ok and lead_d < close_lead_dist
    lead_stopped_or_slow = bool(lead_ok and lead_d < MAD_DECEL_STOP_LEAD_MAX_D and math.isfinite(lead_v) and lead_v < 1.5)
    plan_lead_stop = bool(
      lead_ok
      and lead_d < MAD_DECEL_STOP_LEAD_MAX_D
      and v_ego < 2.2
      and (
        (plan_should_stop and plan_a_target < 0.05)
        or (lead_stopped_or_slow and v_ego < 0.85 and plan_a_target < 0.05)
      )
    )
    is_cruise_src = (plan_source == LongitudinalPlanSource.cruise or str(plan_source) == 'cruise')

    if not self.active:
      if is_cruise_src:
        self.req_frames = 0
        return False, plan_lead_stop
      low_speed_lead_approach = bool(
        lead_stopped_or_slow
        and 0.25 < v_ego <= 1.5
        and plan_a_target <= MAD_DECEL_LEAD_ENTER_ACCEL
      )
      want_decel = (
        (has_close_lead and v_ego > 1.5 and plan_a_target <= MAD_DECEL_LEAD_ENTER_ACCEL)
        or (not has_close_lead and v_ego > 1.5 and plan_a_target <= MAD_DECEL_OPEN_ROAD_ENTER_ACCEL)
        or low_speed_lead_approach
        or (v_ego > 0.25 and plan_lead_stop)
      )
      if want_decel:
        self.req_frames += 1
        needed = min(self.confirm_frames, 8) if (lead_stopped_or_slow and plan_a_target <= -0.8) else self.confirm_frames
        if self.req_frames >= needed:
          self.active = True
      else:
        self.req_frames = 0
    else:
      exit_accel = MAD_DECEL_LEAD_EXIT_ACCEL if has_close_lead else MAD_DECEL_OPEN_ROAD_EXIT_ACCEL
      # Never drop out mid-stop behind a close stopped/crawling lead when decel eases near standstill
      holding_lead_stop = bool(
        plan_lead_stop
        or (lead_stopped_or_slow and v_ego < 2.2 and plan_a_target < 0.05)
      )
      if (is_cruise_src or plan_a_target >= exit_accel) and not holding_lead_stop:
        self.reset()

    return self.active, plan_lead_stop


def compute_cutin_shyness_offset(
  ev4_st,
  *,
  v_ego: float,
  lane_changing: bool,
  turn_curb_guard_side: str = "none",
  steering_pressed: bool = False,
  lead_one=None,
) -> float:
  """Compute gentle in-lane opposite lateral shyness (12..16 cm) away from a close cutting-in vehicle.

  Sign matches CornerLaneCenterGuard: negative shifts LEFT (away from right cut-in), positive shifts RIGHT.
  Strictly yields 0.0 if opposite lane/curb has a close vehicle, BSD, or solid/road-edge boundary.
  """
  if (
    not isinstance(ev4_st, dict)
    or lane_changing
    or turn_curb_guard_side != "none"
    or steering_pressed
    or v_ego < 3.3
  ):
    return 0.0
  mr = ev4_st.get("multi_radar")
  ci = mr.get("cutin") if isinstance(mr, dict) else None
  if not (isinstance(ci, dict) and bool(ci.get("active"))):
    return 0.0
  side = str(ci.get("side") or "")
  if side not in ("left", "right"):
    return 0.0
  d_ci = float(ci.get("dist_m", 0.0) or 0.0)
  y_ci = abs(float(ci.get("y_lat_m", 0.0) or 0.0))
  if not (1.0 <= d_ci <= 16.5 and y_ci <= 2.15):
    return 0.0
  if lead_one is not None and bool(getattr(lead_one, "present", False)):
    if float(getattr(lead_one, "dRel", 999.0)) <= d_ci + 1.5:
      return 0.0

  rr = ev4_st.get("rear_radar") if isinstance(ev4_st.get("rear_radar"), dict) else {}
  lc = ev4_st.get("lane_cam") if isinstance(ev4_st.get("lane_cam"), dict) else {}
  opp = "left" if side == "right" else "right"
  opp_rr = rr.get(opp) if isinstance(rr.get(opp), dict) else {}
  opp_fc = rr.get(f"front_{opp}") if isinstance(rr.get(f"front_{opp}"), dict) else {}
  opp_mr = mr.get(f"{opp}_lane") if isinstance(mr.get(f"{opp}_lane"), dict) else {}

  if bool(opp_rr.get("oem_bsd", False)) or bool(opp_fc.get("blocking", False)) or bool(opp_mr.get("close_blocking", False)):
    return 0.0
  opp_min_y = float(opp_mr.get("min_abs_y_near", 0.0) or 0.0)
  if 0.1 < opp_min_y < 2.3:
    return 0.0
  if bool(lc.get(f"{opp}_solid", False)) or str(lc.get(f"{opp}_style") or "") in ("solid", "double_solid", "road_edge", "bus_lane"):
    return 0.0

  mag = 0.16 if (d_ci <= 11.0 or y_ci <= 1.45) else 0.12
  return -mag if side == "right" else mag


def apply_overtake_pid_accel_ceiling(
  pid_accel_limits: tuple[float, float],
  atc_st: dict | None,
  *,
  long_active: bool,
  lead_one: object,
  desired_curv: float,
) -> tuple[float, float]:
  """Lift LongControl upper accel limit (stock Hyundai 0.325@100kph -> 0.90..1.35 m/s^2) during safe overtake."""
  lo, hi = float(pid_accel_limits[0]), float(pid_accel_limits[1])
  if not long_active or not isinstance(atc_st, dict):
    return (lo, hi)
  stage = str(atc_st.get("overtake_stage") or "none")
  if stage not in ("changing_left", "passing"):
    return (lo, hi)
  cap = float(atc_st.get("overtake_accel_cap") or 0.0)
  if not (math.isfinite(cap) and 0.5 <= cap <= 1.5):
    return (lo, hi)
  if not math.isfinite(desired_curv) or abs(desired_curv) > 0.0018:
    return (lo, hi)
  min_clear_m = 30.0 if stage == "changing_left" else 55.0
  if getattr(lead_one, 'present', False):
    d_rel = float(getattr(lead_one, 'dRel', 0.0) or 0.0)
    if math.isfinite(d_rel) and d_rel < min_clear_m:
      return (lo, hi)
  return (lo, min(1.5, max(hi, cap)))


class Controls:
  def __init__(self) -> None:
    self.params = Params()
    cloudlog.info("controlsd is waiting for CarParams")
    self.CP = messaging.log_from_bytes(self.params.get("CarParams", block=True), car.CarParams)
    cloudlog.info("controlsd got CarParams")

    self.CI = interfaces[self.CP.carFingerprint](self.CP)

    self.sm = messaging.SubMaster(['lateralDelay', 'vehicleParameters', 'lateralTorqueParameters', 'modelV2', 'selfdriveState',
                                   'extrinsicsCalibration', 'deviceMotion', 'longitudinalPlan', 'lateralManeuverPlan', 'carState', 'carOutput',
                                   'driverMonitoringState', 'onroadEvents', 'driverAssistance', 'radarState', 'lateralPlan'], poll='selfdriveState')
    self.pm = messaging.PubMaster(['carControl', 'controlsState'])

    self.steer_limited_by_safety = False
    self._angle_cmd_filter = AngleCommandFilter()
    self.curvature = 0.0
    self.desired_curvature = 0.0
    self.mad_decel_guard = MadDecelAssistGuard()
    self.mad_decel_active = False
    self.lat_suspend_active = False
    self.lat_suspend_enter_t = 0.0
    self.lat_suspend_hold_t = 0.0
    self.angle_env_suspend = False
    self.angle_env_resume_t = 0.0
    self._shm_tick_div = 0
    self._atc_shm_cache = None
    self._ev4_shm_cache = None

    self.pose_calibrator = PoseCalibrator()
    self.calibrated_pose: Pose | None = None

    self.LoC = LongControl(self.CP)
    self.VM = VehicleModel(self.CP)
    self.corner_lane_guard = CornerLaneCenterGuard(DT_CTRL)
    self.lc_abort_guard = LaneChangeAbortCurvatureGuard(DT_CTRL)
    self.lc_entry_assist = LaneChangeEntryAssist(DT_CTRL)
    self.lc_curv_smoother = LaneChangeCurvatureSmoother(DT_CTRL)
    self.LaC: LatControl
    if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
      self.LaC = LatControlAngle(self.CP, self.CI, DT_CTRL)
    elif self.CP.steerControlType == car.CarParams.SteerControlType.curvature:
      self.LaC = LatControlCurvature(self.CP, self.CI, DT_CTRL)
    elif self.CP.lateralTuning.which() == 'pid':
      self.LaC = LatControlPID(self.CP, self.CI, DT_CTRL)
    elif self.CP.lateralTuning.which() == 'torque':
      self.LaC = LatControlTorque(self.CP, self.CI, DT_CTRL)

  def update(self):
    self.sm.update(15)
    if self.sm.updated["extrinsicsCalibration"]:
      self.pose_calibrator.feed_extrinsics_calibration(self.sm['extrinsicsCalibration'])
    if self.sm.updated["deviceMotion"]:
      device_motion = Pose.from_device_motion(self.sm['deviceMotion'])
      self.calibrated_pose = self.pose_calibrator.build_calibrated_pose(device_motion)

  def state_control(self):
    CS = self.sm['carState']

    # Update VehicleModel
    lp = self.sm['vehicleParameters']
    x = max(lp.stiffnessFactor, 0.1)
    if ntune_common_enabled('useLiveSteerRatio'):
      sr = max(lp.steerRatio, 0.1)
      if self.CP.steerControlType == car.CarParams.SteerControlType.angle and self.CP.steerRatio > 1.0:
        sr_lo = self.CP.steerRatio * LIVE_SR_CLAMP_LOW_FACTOR
        sr_hi = self.CP.steerRatio * LIVE_SR_CLAMP_HIGH_FACTOR
        sr = max(sr_lo, min(sr_hi, sr))
    else:
      sr = max(ntune_common_get('steerRatio'), 0.1)
    self.VM.update_params(x, sr)

    steer_angle_without_offset = math.radians(CS.steeringAngleDeg - lp.angleOffsetDeg)
    self.curvature = -self.VM.calc_curvature(steer_angle_without_offset, CS.vEgo, lp.roll)

    # Update Torque Params
    if isinstance(self.LaC, LatControlTorque):
      torque_params = self.sm['lateralTorqueParameters']
      if self.sm.all_checks(['lateralTorqueParameters']) and torque_params.useParams:
        self.LaC.update_torque_parameters(torque_params.latAccelFactorFiltered, torque_params.latAccelOffsetFiltered,
                                           torque_params.frictionCoefficientFiltered)

    long_plan = self.sm['longitudinalPlan']
    model_v2 = self.sm['modelV2']

    CC = car.CarControl.new_message()
    CC.enabled = self.sm['selfdriveState'].enabled
    CC.steerRatio = float(sr)

    # Check which actuators can be enabled
    standstill = abs(CS.vEgo) <= max(self.CP.minSteerSpeed, 0.3) or CS.standstill
    CC.latActive = self.sm['selfdriveState'].active and not CS.steerFaultTemporary and not CS.steerFaultPermanent and \
                   (not standstill or self.CP.steerAtStandstill)
    suspend_angle = float(ntune_common_get('latSuspendAngleDeg'))
    if suspend_angle <= 0.0 or not self.sm['selfdriveState'].active:
      self.lat_suspend_active = False
      self.lat_suspend_enter_t = 0.0
      self.lat_suspend_hold_t = 0.0
    else:
      if not self.lat_suspend_active:
        if CS.steeringPressed and abs(CS.steeringAngleDeg) > suspend_angle:
          self.lat_suspend_enter_t += DT_CTRL
          if self.lat_suspend_enter_t >= 1.0:
            self.lat_suspend_active = True
            self.lat_suspend_hold_t = 0.0
        else:
          self.lat_suspend_enter_t = 0.0
      if self.lat_suspend_active:
        self.lat_suspend_hold_t += DT_CTRL
        if self.lat_suspend_hold_t >= 0.5 and abs(CS.steeringAngleDeg) < 15.0 and not CS.steeringPressed:
          self.lat_suspend_active = False
          self.lat_suspend_enter_t = 0.0
        else:
          CC.latActive = False

    # Automatic EV4 / CAN-FD angle-envelope protection: if driver steers beyond the 176.7 deg MDPS ACI Lv2
    # hardware ceiling (e.g. U-turn / parking garage), suspend latActive cleanly to prevent MDPS AciFltSig_Lv2=2.
    # When low-speed SPAS1 (0x165) wide-angle assist is enabled and active-eligible (<= max_kph + 1.5, Drive,
    # hands-free, no gas), allow up to 455 deg so CarController can seamlessly hand off 176.7..450 deg to SPAS1.
    if self.CP.steerControlType == car.CarParams.SteerControlType.angle and self.sm['selfdriveState'].active:
      abs_sw = abs(float(CS.steeringAngleDeg))
      spas_max_kph = min(25.0, max(0.0, float(ntune_common_get('ev4SpasSteerMaxKph'))))
      spas_wide_zone = (
        spas_max_kph > 0.0
        and CS.gearShifter == car.CarState.GearShifter.drive
        and not CS.gasPressed
        and not CS.steeringPressed
        and (float(CS.vEgoRaw) * CV.MS_TO_KPH) <= (spas_max_kph + 1.5)
      )
      abs_suspend_lim = ANGLE_ENVELOPE_SPAS_ABS_DEG if spas_wide_zone else ANGLE_ENVELOPE_SUSPEND_ABS_DEG
      if (CS.steeringPressed and abs_sw > ANGLE_ENVELOPE_SUSPEND_PRESSED_DEG) or abs_sw > abs_suspend_lim:
        self.angle_env_suspend = True
        self.angle_env_resume_t = 0.0
      elif self.angle_env_suspend:
        if abs_sw <= ANGLE_ENVELOPE_RESUME_DEG and not CS.steeringPressed:
          self.angle_env_resume_t += DT_CTRL
          if self.angle_env_resume_t >= ANGLE_ENVELOPE_RESUME_HOLD_S:
            self.angle_env_suspend = False
            self.angle_env_resume_t = 0.0
        else:
          self.angle_env_resume_t = 0.0
      if self.angle_env_suspend:
        CC.latActive = False
    else:
      self.angle_env_suspend = False
      self.angle_env_resume_t = 0.0
    cruise_enabled = CS.cruiseState.enabled if self.CP.pcmCruise else CC.enabled
    CC.longActive = CC.enabled and not any(e.overrideLongitudinal for e in self.sm['onroadEvents']) and \
                    self.CP.openpilotLongitudinalControl and cruise_enabled

    actuators = CC.actuators

    # Poll ATC / EV4 ADAS SHM at 20 Hz (every 5th 100 Hz tick) to protect Core 4 CPU headroom
    if (self._shm_tick_div % 5) == 0:
      self._atc_shm_cache = read_ev4_atc_status_shm(max_age_s=0.6)
      self._ev4_shm_cache = read_ev4_adas_navi_shm(max_age_s=1.0)
    self._shm_tick_div += 1
    atc_st = self._atc_shm_cache
    ev4_st = self._ev4_shm_cache
    atc_turn_active = False
    if model_v2.meta.laneChangeState != LaneChangeState.off:
      CC.leftBlinker = model_v2.meta.laneChangeDirection == LaneChangeDirection.left
      CC.rightBlinker = model_v2.meta.laneChangeDirection == LaneChangeDirection.right
    elif isinstance(atc_st, dict) and (
      atc_st.get("desire_type") == "turn"
      or atc_st.get("action") in ("roundabout", "uturn", "manual_hold")
    ):
      breq = str(atc_st.get("blinker_req") or "none")
      if breq == "left":
        CC.leftBlinker = True
        atc_turn_active = (atc_st.get("desire_type") == "turn")
      elif breq == "right":
        CC.rightBlinker = True
        atc_turn_active = (atc_st.get("desire_type") == "turn")

    if not CC.latActive:
      self.LaC.reset()

    mad_decel_opt = bool(ntune_scc_get('madDecelAssist') >= 0.5)
    mad_decel_eligible = (
      mad_decel_opt
      and self.CP.openpilotLongitudinalControl
      and self.CP.pcmCruise
      and CC.enabled
      and CS.cruiseState.available
      and not cruise_enabled
      and not any(e.overrideLongitudinal for e in self.sm['onroadEvents'])
      and not CS.gasPressed
      and not CS.brakePressed
      and not CS.regenBraking
      and CS.gearShifter == car.CarState.GearShifter.drive
      and not CS.brakeHoldActive
      and not CS.parkingBrake
    )
    plan_a_target = float(long_plan.aTarget) if math.isfinite(long_plan.aTarget) else 0.0
    self.mad_decel_active, plan_lead_stop = self.mad_decel_guard.update(
      eligible=mad_decel_eligible,
      v_ego=float(CS.vEgo),
      plan_a_target=plan_a_target,
      plan_should_stop=bool(long_plan.shouldStop),
      plan_source=long_plan.longitudinalPlanSource,
      lead_one=self.sm['radarState'].leadOne,
    )

    if not (CC.longActive or self.mad_decel_active):
      self.LoC.reset()

    # accel PID loop (temporarily lift Hyundai highway accel cap during safe active overtake)
    pid_accel_limits = self.CI.get_pid_accel_limits(self.CP, CS.vEgo, CS.vCruise * CV.KPH_TO_MS)
    pid_accel_limits = apply_overtake_pid_accel_ceiling(
      pid_accel_limits,
      atc_st,
      long_active=CC.longActive,
      lead_one=self.sm['radarState'].leadOne,
      desired_curv=float(model_v2.action.desiredCurvature),
    )
    pitch_rad = (
      float(self.calibrated_pose.orientation.pitch)
      if (self.calibrated_pose is not None and self.pose_calibrator.calib_valid)
      else None
    )
    lead_one = self.sm['radarState'].leadOne
    if self.mad_decel_active and not CC.longActive:
      decel_limits = (max(float(pid_accel_limits[0]), -3.0), 0.0)
      actuators.accel = float(self.LoC.update(True, CS, min(0.0, plan_a_target), plan_lead_stop, decel_limits,
                                              lead=lead_one, pitch_rad=pitch_rad))
    else:
      actuators.accel = float(self.LoC.update(CC.longActive, CS, long_plan.aTarget, long_plan.shouldStop, pid_accel_limits,
                                              lead=lead_one, pitch_rad=pitch_rad))
    actuators.longControlState = self.LoC.long_control_state

    # Steering PID loop and lateral MPC
    lat_plan = self.sm['lateralPlan']
    lat_delay = self.sm["lateralDelay"].lateralDelay + LAT_SMOOTH_SECONDS
    path_factor = float(ntune_common_get('pathFactor'))
    if not CC.latActive:
      # Reset desired curvature to current to avoid violating limits on engage
      self.corner_lane_guard.reset()
      self.lc_abort_guard.reset()
      self.lc_entry_assist.reset()
      self.lc_curv_smoother.reset()
      new_desired_curvature = self.curvature
    elif lat_plan.useLaneLines and len(lat_plan.curvatures) > 0:
      self.corner_lane_guard.update(False, CS.vEgo, 0.0, model_v2, lane_changing=True)
      self.lc_abort_guard.reset()
      self.lc_entry_assist.reset()
      self.lc_curv_smoother.reset()
      scaled_target, _ = LanePlanner.get_lag_adjusted_curvature(
        CS.vEgo, lat_plan.psis, lat_plan.curvatures, lat_plan.distances, lp.roll,
        self.sm["lateralDelay"].lateralDelay, prev_curvature=self.desired_curvature, apply_path_factor=True,
      )
      # Hard bounded-correction envelope around E2E: LaneLines may apply smooth lane-centering
      # correction, but can NEVER diverge violently from E2E (+-6.9 deg low speed .. +-4.1 deg highway).
      e2e_raw = float(model_v2.action.desiredCurvature)
      if math.isfinite(e2e_raw):
        e2e_ref = e2e_raw * path_factor
        if not math.isfinite(scaled_target):
          scaled_target = e2e_ref
        v_t = max(0.0, min(1.0, (float(CS.vEgo) - (30.0 / 3.6)) / (40.0 / 3.6)))
        max_ll_delta_curv = 0.0030 + (0.0018 - 0.0030) * v_t
        scaled_target = max(e2e_ref - max_ll_delta_curv, min(e2e_ref + max_ll_delta_curv, float(scaled_target)))
      lane_tau = laneless_curvature_smooth_tau(CS.vEgo, scaled_target, self.desired_curvature)
      new_desired_curvature = smooth_value(scaled_target, self.desired_curvature, lane_tau, dt=DT_CTRL)
    else:
      if self.sm.valid['lateralManeuverPlan']:
        target_curvature = self.sm['lateralManeuverPlan'].desiredCurvature
      else:
        target_curvature = model_v2.action.desiredCurvature
      scaled_target = target_curvature * path_factor
      shm_abort_dir = str(atc_st.get("abort_guard_dir") or "none") if isinstance(atc_st, dict) else "none"
      abort_guard_active, scaled_target = self.lc_abort_guard.update(
        lat_active=CC.latActive,
        lc_state=model_v2.meta.laneChangeState,
        lc_dir=model_v2.meta.laneChangeDirection,
        e2e_curv=float(scaled_target),
        model_v2=model_v2,
        shm_abort_dir=shm_abort_dir,
      )
      chassis_st = ev4_st.get("chassis") if isinstance(ev4_st, dict) and isinstance(ev4_st.get("chassis"), dict) else {}
      imu_lat_g = float(chassis_st.get("lat_g", 0.0) or 0.0)
      imu_yaw_dps = float(chassis_st.get("yaw_rate_dps", 0.0) or 0.0)
      entry_delta_curv = self.lc_entry_assist.update(
        enabled=bool(ntune_common_enabled('fsdLcEntryAssist')),
        lat_active=CC.latActive,
        lc_state=model_v2.meta.laneChangeState,
        lc_dir=model_v2.meta.laneChangeDirection,
        v_ego=float(CS.vEgo),
        e2e_curv=float(scaled_target),
        model_v2=model_v2,
        abort_guard_active=abort_guard_active,
        steering_pressed=bool(CS.steeringPressed),
        lat_g=imu_lat_g,
        yaw_rate_dps=imu_yaw_dps,
      )
      scaled_target = float(scaled_target) + entry_delta_curv
      if self.lc_abort_guard.crossed_after_abort:
        # Smoothly re-ramp lane centering in the new lane instead of slamming full-authority barrier repulsion
        self.corner_lane_guard._lc_ramp = 0.0
      is_real_lc = bool(
        model_v2.meta.laneChangeState != LaneChangeState.off
        or lat_plan.laneChangeState != LaneChangeState.off
      )
      # Keep inside-curb physical barrier alive during low-speed right/left turns (blinker/ATC/E2E turn)
      # while disabling full lane centering during genuine lane changes so the car crosses smoothly.
      ds_meta = getattr(model_v2.meta, "desireState", None)
      e2e_turn_left = bool(ds_meta is not None and len(ds_meta) > int(Desire.turnLeft) and float(ds_meta[int(Desire.turnLeft)]) > 0.25)
      e2e_turn_right = bool(ds_meta is not None and len(ds_meta) > int(Desire.turnRight) and float(ds_meta[int(Desire.turnRight)]) > 0.25)
      e2e_turn_active = e2e_turn_left or e2e_turn_right
      turn_curb_guard_side = "none"
      if not abort_guard_active and not is_real_lc:
        if atc_turn_active:
          if CC.rightBlinker and not CC.leftBlinker:
            turn_curb_guard_side = "right"
          elif CC.leftBlinker and not CC.rightBlinker:
            turn_curb_guard_side = "left"
        elif CS.vEgo < (35.0 / 3.6) and (bool(CS.leftBlinker) != bool(CS.rightBlinker)):
          turn_curb_guard_side = "right" if CS.rightBlinker else "left"
        elif e2e_turn_left and not e2e_turn_right:
          turn_curb_guard_side = "left"
        elif e2e_turn_right and not e2e_turn_left:
          turn_curb_guard_side = "right"

      lane_changing = False if abort_guard_active else bool(
        is_real_lc
        or (
          turn_curb_guard_side == "none"
          and (CS.leftBlinker or CS.rightBlinker or atc_turn_active)
        )
      )
      shyness_enabled = bool(ntune_common_enabled('fsdAdjacentShyness'))
      shyness_m = (
        float(atc_st.get("shyness_offset_m") or 0.0)
        if (isinstance(atc_st, dict) and shyness_enabled)
        else 0.0
      )
      if shyness_enabled and abs(shyness_m) < 1e-4:
        shyness_m = compute_cutin_shyness_offset(
          ev4_st,
          v_ego=float(CS.vEgo),
          lane_changing=lane_changing,
          turn_curb_guard_side=turn_curb_guard_side,
          steering_pressed=bool(CS.steeringPressed),
          lead_one=self.sm['radarState'].leadOne,
        )
      # Keep CornerLaneCenterGuard tracking continuously while latActive (never reset on light driver
      # outward nudges so releasing the wheel never snaps back into Scarab's inside-cutting trajectory).
      guard_delta_curv = self.corner_lane_guard.update(
        active=True,
        v_ego=CS.vEgo,
        e2e_curv=float(scaled_target),
        model_v2=model_v2,
        lane_changing=lane_changing,
        shyness_offset_m=shyness_m,
        inside_curb_only_side=turn_curb_guard_side,
        turn_desire_active=(atc_turn_active or e2e_turn_active),
      )
      if abort_guard_active:
        guard_delta_curv = self.lc_abort_guard.filter_center_guard_delta(guard_delta_curv)
      scaled_target = float(scaled_target) + guard_delta_curv
      laneless_tau = laneless_curvature_smooth_tau(CS.vEgo, scaled_target, self.desired_curvature)
      eff_lc_state = (
        lat_plan.laneChangeState
        if lat_plan.laneChangeState in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing)
        else model_v2.meta.laneChangeState
      )
      lc_smoothed, lc_smooth_active = self.lc_curv_smoother.update(
        lat_active=CC.latActive,
        lc_state=eff_lc_state,
        v_ego=float(CS.vEgo),
        target_curv=float(scaled_target),
        prev_curv=float(self.desired_curvature),
        normal_tau=laneless_tau,
        abort_guard_active=abort_guard_active,
        steering_pressed=bool(CS.steeringPressed),
      )
      if lc_smooth_active:
        new_desired_curvature = lc_smoothed
      else:
        new_desired_curvature = smooth_value(scaled_target, self.desired_curvature, laneless_tau, dt=DT_CTRL)
    self.desired_curvature, curvature_limited = clip_curvature(
      CS.vEgo, self.desired_curvature, new_desired_curvature, lp.roll, apply_path_factor=False
    )

    actuators.curvature = self.desired_curvature
    steer, lateral_output, lac_log = self.LaC.update(CC.latActive, CS, self.VM, lp,
                                                     self.steer_limited_by_safety, self.desired_curvature,
                                                     curvature_limited, lat_delay)
    actuators.torque = float(steer)
    if self.CP.steerControlType == car.CarParams.SteerControlType.curvature:
      actuators.curvature = float(lateral_output)
    else:
      actuators.steeringAngleDeg = float(lateral_output)
    # Ensure no NaNs/Infs
    for p in ACTUATOR_FIELDS:
      attr = getattr(actuators, p)
      if not isinstance(attr, Number):
        continue

      if not math.isfinite(attr):
        cloudlog.error(f"actuators.{p} not finite {actuators.to_dict()}")
        setattr(actuators, p, 0.0)

    return CC, lac_log

  def publish(self, CC, lac_log):
    CS = self.sm['carState']

    # Orientation and angle rates can be useful for carcontroller
    # Only calibrated (car) frame is relevant for the carcontroller
    CC.currentCurvature = self.curvature
    if self.calibrated_pose is not None:
      CC.orientationNED = self.calibrated_pose.orientation.xyz.tolist()
      CC.angularVelocity = self.calibrated_pose.angular_velocity.xyz.tolist()

    CC.cruiseControl.override = CC.enabled and not CC.longActive and self.CP.openpilotLongitudinalControl
    CC.cruiseControl.cancel = CS.cruiseState.enabled and (not CC.enabled or not self.CP.pcmCruise)
    CC.cruiseControl.resume = CC.enabled and CS.cruiseState.standstill and not self.sm['longitudinalPlan'].shouldStop

    hudControl = CC.hudControl
    hudControl.setSpeed = float(CS.vCruiseCluster * CV.KPH_TO_MS)
    hudControl.speedVisible = CC.enabled
    hudControl.lanesVisible = CC.enabled
    hudControl.leadVisible = self.sm['longitudinalPlan'].hasLead
    hudControl.leadDistanceBars = CS.cruiseState.leadDistanceBars if CS.cruiseState.leadDistanceBars > 0 else self.sm['selfdriveState'].personality.raw + 1
    hudControl.visualAlert = self.sm['selfdriveState'].alertHudVisual

    hudControl.rightLaneVisible = True
    hudControl.leftLaneVisible = True
    if self.sm.valid['driverAssistance']:
      hudControl.leftLaneDepart = self.sm['driverAssistance'].leftLaneDeparture
      hudControl.rightLaneDepart = self.sm['driverAssistance'].rightLaneDeparture

    if self.sm['selfdriveState'].active:
      CO = self.sm['carOutput']
      if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
        raw_des = float(CC.actuators.steeringAngleDeg)
        try:
          use_ang_filter = (self.CP.carFingerprint == "KIA_EV4") and bool(ntune_common_enabled("ev4SafetyGuards"))
        except Exception:
          use_ang_filter = False
        if use_ang_filter:
          smoothed_des = self._angle_cmd_filter.update(raw_des, float(CS.vEgoRaw), DT_CTRL, bool(CC.latActive))
        else:
          self._angle_cmd_filter.reset(raw_des)
          smoothed_des = raw_des
        self.steer_limited_by_safety = abs(smoothed_des - float(CO.actuatorsOutput.steeringAngleDeg)) > STEER_ANGLE_SATURATION_THRESHOLD
      else:
        self.steer_limited_by_safety = abs(CC.actuators.torque - CO.actuatorsOutput.torque) > 1e-2
    else:
      self.steer_limited_by_safety = False
      self._angle_cmd_filter.reset(float(CS.steeringAngleDeg))

    # TODO: both controlsState and carControl valids should be set by
    #       sm.all_checks(), but this creates a circular dependency

    # controlsState
    dat = messaging.new_message('controlsState')
    dat.valid = CS.canValid
    cs = dat.controlsState

    cs.curvature = self.curvature
    cs.longitudinalPlanMonoTime = self.sm.logMonoTime['longitudinalPlan']
    cs.lateralPlanMonoTime = self.sm.logMonoTime['modelV2']
    cs.desiredCurvature = self.desired_curvature
    cs.longControlState = self.LoC.long_control_state
    cs.upAccelCmd = float(self.LoC.pid.p)
    cs.uiAccelCmd = float(self.LoC.pid.i)
    cs.ufAccelCmd = float(self.LoC.pid.f)
    cs.forceDecel = bool(self.sm['driverMonitoringState'].noResponseForceDecel or
                         (self.sm['selfdriveState'].state == State.softDisabling))

    # trigger the car's stock driver monitoring escalation
    CC.driverMonitoringEscalation = cs.forceDecel

    lat_tuning = self.CP.lateralTuning.which()
    if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
      cs.lateralControlState.angleState = lac_log
    elif self.CP.steerControlType == car.CarParams.SteerControlType.curvature:
      cs.lateralControlState.curvatureState = lac_log
    elif lat_tuning == 'pid':
      cs.lateralControlState.pidState = lac_log
    elif lat_tuning == 'torque':
      cs.lateralControlState.torqueState = lac_log

    self.pm.send('controlsState', dat)

    # carControl
    cc_send = messaging.new_message('carControl')
    cc_send.valid = CS.canValid
    cc_send.carControl = CC
    self.pm.send('carControl', cc_send)

  def run(self):
    rk = Ratekeeper(100, print_delay_threshold=None)
    while True:
      self.update()
      CC, lac_log = self.state_control()
      self.publish(CC, lac_log)
      rk.monitor_time()


def main():
  config_realtime_process(4, Priority.CTRL_HIGH)
  controls = Controls()
  controls.run()


if __name__ == "__main__":
  main()
