import math
import time
import numpy as np
from opendbc.can import CANPacker
from opendbc.car import Bus, CanData, DT_CTRL, make_tester_present_msg, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.hyundai import hyundaican, hyundaican_community, hyundaicanfd, spas
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.pass_recovery import PassRecovery
from opendbc.car.hyundai.shudder_damping import AngleStepSmoother, ShudderDamper
from opendbc.car.hyundai.values import CAR, SEND_MDPS12_CAR, Buttons, CarControllerParams, HyundaiFlags, HyundaiSafetyFlags
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.lateral import apply_driver_steer_torque_limits, common_fault_avoidance
from openpilot.common.params import Params
from openpilot.selfdrive.controls.neokii.cruise_state_manager import CruiseStateManager, is_radar_disabler
from openpilot.selfdrive.controls.neokii.navi_controller import SpeedLimiter
from openpilot.selfdrive.controls.ntune import ntune_common_enabled, ntune_common_get

try:
  from openpilot.selfdrive.controls.neokii.ev4_battery import (
    EV4_BMS_UDS_DIDS,
    EV4_BMS_UDS_FC_FRAME,
    EV4_BMS_UDS_TX_ADDR,
    build_bms_uds_read_frame,
    read_ev4_bms_uds_refresh_req,
  )
except Exception:
  EV4_BMS_UDS_DIDS = ()
  EV4_BMS_UDS_FC_FRAME = b"\x30\x00\x19\x00\x00\x00\x00\x00"
  EV4_BMS_UDS_TX_ADDR = 0x7E4
  def build_bms_uds_read_frame(_did: int) -> bytes:
    return b"\x03\x22\x01\x01\x00\x00\x00\x00"
  def read_ev4_bms_uds_refresh_req(*_args, **_kwargs) -> float:
    return 0.0

VisualAlert = structs.CarControl.HUDControl.VisualAlert
LongCtrlState = structs.CarControl.Actuators.LongControlState

MAX_ANGLE = 85
MAX_ANGLE_FRAMES = 89
MAX_ANGLE_CONSECUTIVE_FRAMES = 2

CANCEL_BUTTON_DELAY_FRAMES = 10

DRIVER_TORQUE_FILTER_TAU = 0.12
PRE_OVERRIDE_PREDICTION_TIME = 0.15
PRE_OVERRIDE_START_RATIO = 0.90
PRE_OVERRIDE_FULL_RATIO = 1.05
PRE_OVERRIDE_RAW_MIN_RATIO = 0.70
PRE_OVERRIDE_FILTERED_MIN_RATIO = 0.65
PRE_OVERRIDE_MIN_RATE_RATIO = 0.50
PRE_OVERRIDE_CONFIRM_FRAMES = 2
PRE_OVERRIDE_MAX_TORQUE_DELTA = -10.0
OVERRIDE_COUNT_MIN_FRAMES = int(0.3 / DT_CTRL)
HEAVY_OVERRIDE_RATIO = 1.65
HEAVY_OVERRIDE_CONFIRM_FRAMES = 5
HEAVY_OVERRIDE_INSTANT_RATIO = 2.20
HEAVY_OVERRIDE_INSTANT_CONFIRM_FRAMES = 3
CORNER_HEAVY_OVERRIDE_RATIO = 2.10
CORNER_HEAVY_OVERRIDE_CONFIRM_FRAMES = 8
CORNER_HEAVY_OVERRIDE_INSTANT_RATIO = 2.70
COOP_ASSIST_MIN_ANGLE_DEG = 8.0
COOP_HELP_MAX_ANGLE_DEG = 178.0
COOP_YIELD_CLEAR_RATIO = 1.80
COOP_RELEASE_TORQUE_RATIO = 1.25
COOP_RECOVERY_RATIO_BP = (1.05, 1.55)
COOP_HELP_TARGET_TORQUE = 80.0
# On EV4 corners (>=8 deg), hands-free MDPS torsion-bar reaction naturally reaches
# 0.55~0.85 of STEER_THRESHOLD (140~215). Keep active opposite steeringPressed yield instant,
# while preventing override_latched / pre_override from starving aTq at angleMinTorque after release.
CORNER_REACTION_MIN_ANGLE_DEG = 8.0
CORNER_PRE_OVERRIDE_RAW_MIN_RATIO = 0.90
CORNER_RELEASE_TORQUE_RATIO = 0.92
STRAIGHT_RELEASE_TORQUE_RATIO = 0.85
CORNER_OVERRIDE_RELEASE_FRAMES = int(0.05 / DT_CTRL)
STRAIGHT_OVERRIDE_RELEASE_FRAMES = int(0.10 / DT_CTRL)
CORNER_RECOVERY_RATIO_BP = (0.85, 1.10)
STRAIGHT_RECOVERY_RATIO_BP = (0.75, 0.98)
CORNER_RECOVERY_MAX_TIME_S = 0.35
HANDS_FREE_RECOVERY_MIN_SCALE = 0.25
OVERRIDE_RECOVERY_RATE_SCALE_CAP = 0.82
LOW_SPEED_ANGLE_RATE_RAMP_SPEED = 15.0 * CV.KPH_TO_MS
MID_SPEED_ANGLE_RATE_LIMIT_SPEED = 40.0 * CV.KPH_TO_MS
LOW_SPEED_YIELD_MAX_SPEED = 10.0 * CV.KPH_TO_MS
LOW_SPEED_YIELD_PRESS_TORQUE = 210.0
LOW_SPEED_YIELD_CUT_TORQUE = 260.0
LOW_SPEED_YIELD_CONFIRM_FRAMES = 3
LOW_SPEED_CORNER_ANGLE_BP = (8.0, 20.0)
LOW_SPEED_CORNER_RATE_CAP = 2.6
LARGE_ERROR_STRAIGHT_RATE_CAP = 1.3
LARGE_ERROR_CORNER_RATE_CAP = 2.4
INTERSECTION_TURN_ANGLE_BP = (35.0, 65.0)
INTERSECTION_TURN_SPEED_BP = (22.0 * CV.KPH_TO_MS, 32.0 * CV.KPH_TO_MS)
INTERSECTION_TURN_MIN_RATE = 2.6
EV4_MDPS_MAX_STEER_ANGLE_DEG = 176.7
LARGE_ANGLE_UNWIND_RATE = 2.4
EV4_BLINKER_KICK_MAX_SEC = 12.0
EV4_BLINKER_HOLD_MAX_SEC = 4.5
EV4_BLINKER_KICK_ECHO_HOLD_SEC = 1.8
EV4_BLINKER_KICK_OFF_TAIL_FRAMES = 5
EV4_ATC_STATUS_MAX_AGE_SEC = 0.6

# EV4 low-speed wide-angle steering handoff via RSPA / SPAS1 (0x165, +/-450 deg, Panda hard cap 27.0 km/h)
SPAS_ASSIST_MAX_CONFIG_KPH = 25.0
SPAS_ASSIST_SPEED_HYST_KPH = 1.5
SPAS_ASSIST_ACTUAL_ENTER_DEG = 150.0
SPAS_ASSIST_ENTER_DEG = 165.0
SPAS_ASSIST_EXIT_DEG = 150.0
SPAS_ASSIST_UNWIND_ACTUAL_DEG = 165.0
SPAS_ASSIST_MAX_ANGLE_DEG = 450.0
SPAS_ASSIST_RATE_DEG_PER_TICK = 1.8      # 180 deg/s (crisp 4-way turns, ~2x below Panda 3.5 deg/frame cap)
SPAS_ASSIST_ASK_FRAMES = 10              # 0.10 s mode 4 ask holding current wheel angle
SPAS_ASSIST_ECHO_WAIT_FRAMES = 15        # 0.15 s window for MDPS 0xEA byte 5 to echo mode 4/5
SPAS_ASSIST_OVERRIDE_FRAMES = 15         # 0.15 s sustained driver torque override while SPAS is active
SPAS_ASSIST_REJECT_COOLDOWN_FRAMES = 100 # 1.0 s cooldown after MDPS rejects SPAS1
SPAS_ASSIST_EXIT_TAIL_FRAMES = 2         # 20 ms idle mode 3 tail so 50 Hz piggyback always delivers clean exit

# EV4 reverse-gear automatic hazard lights (0.35 s R-gear debounce ignores P->R->N->D shifter pass-through)
EV4_REVERSE_HAZARD_DEBOUNCE_FRAMES = 35
EV4_REVERSE_HAZARD_OFF_TAIL_FRAMES = 5
EV4_REVERSE_HAZARD_MAX_KPH = 26.5


class Ev4BlinkerKickController:
  """Stock-following SPAS1/SPAS2 (0x165/0x16A) auto turn-signal controller for Kia EV4.

  Enforces 9 independent interlocks (safetyParam flag, live nTune toggle, latActive,
  drive gear + canValid, live 50 Hz stock SPAS stream, dual CarControl + ATC SHM match,
  physical 0x3E3 driver stalk priority, opposite/hazard lamp guard, and 12 s timeout cap).
  """

  def __init__(self, CP, CAN) -> None:
    self.CAN = CAN
    self.safety_supported = any(
      (cfg.safetyParam & HyundaiSafetyFlags.CANFD_BLINKER_KICK.value) for cfg in getattr(CP, "safetyConfigs", ())
    )
    self.enabled_cached = False
    self._last_opt_mono = 0.0
    self.active_dir = "none"
    self.active_req_id = 0
    self.active_start_mono = 0.0
    self.timed_out_req_id = 0
    self.off_tail_frames = 0
    self.kick_hold_until = 0.0

  def _is_option_enabled(self, now: float) -> bool:
    if (now - self._last_opt_mono) >= 0.5:
      self._last_opt_mono = now
      try:
        self.enabled_cached = bool(ntune_common_enabled("ev4AutoBlinkerKick"))
      except Exception:
        self.enabled_cached = False
    return self.enabled_cached

  def update(self, frame: int, CC, CS, *, now: float | None = None, atc_status: dict | None = None) -> list:
    if not self.safety_supported:
      return []
    t = time.monotonic() if now is None else float(now)
    opt_on = self._is_option_enabled(t)
    monitor = getattr(CS, "spas_monitor", None)
    stock_ready = bool(monitor is not None and monitor.stock_ready(t))

    status = atc_status if atc_status is not None else spas.read_ev4_atc_status_shm(max_age_s=EV4_ATC_STATUS_MAX_AGE_SEC)
    req_dir = "none"
    req_id = 0
    is_manual_hold = False
    if isinstance(status, dict):
      st_mono = float(status.get("mono", 0.0) or 0.0)
      if st_mono <= 0.0 or (0.0 <= (t - st_mono) <= EV4_ATC_STATUS_MAX_AGE_SEC):
        cand = str(status.get("blinker_req") or "none")
        if cand in ("left", "right"):
          req_dir = cand
          req_id = int(status.get("blinker_req_id", 0) or 0)
          is_manual_hold = (str(status.get("action") or "") == "manual_hold")

    # Dual confirmation: CarControl blinker bit must match ATC SHM request
    cc_match = (
      (req_dir == "left" and bool(getattr(CC, "leftBlinker", False)) and not bool(getattr(CC, "rightBlinker", False)))
      or (req_dir == "right" and bool(getattr(CC, "rightBlinker", False)) and not bool(getattr(CC, "leftBlinker", False)))
    )

    left_stalk = bool(getattr(CS, "ev4_left_stalk", False))
    right_stalk = bool(getattr(CS, "ev4_right_stalk", False))
    driver_dir = str(getattr(CS, "ev4_driver_blinker_dir", "none") or "none")
    left_lamp = bool(getattr(CS.out, "leftBlinker", False))
    right_lamp = bool(getattr(CS.out, "rightBlinker", False))
    hazard = left_lamp and right_lamp
    opposite_lamp = (req_dir == "left" and right_lamp) or (req_dir == "right" and left_lamp)
    if is_manual_hold:
      # One-touch wait hold: permit holding same-direction blinker once driver releases stalk;
      # any physical stalk press, opposite direction, or hazard still cancels immediately.
      driver_override = left_stalk or right_stalk or (driver_dir not in ("none", req_dir)) or hazard or opposite_lamp
      max_kick_sec = EV4_BLINKER_HOLD_MAX_SEC
    else:
      driver_override = left_stalk or right_stalk or (driver_dir != "none") or hazard or opposite_lamp
      max_kick_sec = EV4_BLINKER_KICK_MAX_SEC

    want_dir = "none"
    if (
      opt_on
      and stock_ready
      and bool(getattr(CC, "enabled", False))
      and bool(getattr(CC, "latActive", False))
      and bool(getattr(CS.out, "canValid", False))
      and getattr(CS.out, "gearShifter", None) == structs.CarState.GearShifter.drive
      and cc_match
      and not driver_override
      and (req_id == 0 or req_id != self.timed_out_req_id)
    ):
      if self.active_dir != req_dir or (req_id != 0 and req_id != self.active_req_id):
        self.active_start_mono = t
        self.active_req_id = req_id
      if (t - self.active_start_mono) <= max_kick_sec:
        want_dir = req_dir
      else:
        self.timed_out_req_id = req_id

    prev_dir = self.active_dir
    if want_dir in ("left", "right"):
      self.active_dir = want_dir
      self.off_tail_frames = 0
      self.kick_hold_until = t + EV4_BLINKER_KICK_ECHO_HOLD_SEC
    else:
      if prev_dir in ("left", "right"):
        self.off_tail_frames = EV4_BLINKER_KICK_OFF_TAIL_FRAMES
        self.kick_hold_until = max(self.kick_hold_until, t + EV4_BLINKER_KICK_ECHO_HOLD_SEC)
      self.active_dir = "none"
      self.active_start_mono = 0.0

    # Immediately mirror our kick ownership onto CS + SHM BEFORE emitting CAN so DesireHelper
    # never misclassifies the BCM's echoed lamp as a manual driver blinker request.
    if hasattr(CS, "ev4_kick_dir"):
      CS.ev4_kick_dir = self.active_dir
      CS.ev4_kick_hold_until = self.kick_hold_until
      if prev_dir != self.active_dir and hasattr(CS, "publish_ev4_blinker_driver_shm"):
        CS.publish_ev4_blinker_driver_shm(t, force=True)

    ret = []
    if not stock_ready:
      self.off_tail_frames = 0
      return ret

    if self.active_dir in ("left", "right"):
      if frame % 2 == 0 or prev_dir != self.active_dir:
        c165 = monitor.next_counter(0x165)
        c16a = monitor.next_counter(0x16A)
        ret.append(spas.frame(0x165, c165, None, self.CAN.ECAN))
        ret.append(spas.frame(0x16A, c16a, self.active_dir, self.CAN.ECAN))
    elif self.off_tail_frames > 0:
      if frame % 2 == 0 or prev_dir != "none":
        c165 = monitor.next_counter(0x165)
        c16a = monitor.next_counter(0x16A)
        ret.append(spas.frame(0x165, c165, None, self.CAN.ECAN))
        ret.append(spas.frame(0x16A, c16a, None, self.CAN.ECAN))
        self.off_tail_frames -= 1

    return ret


class Ev4SpasSteerAssist:
  """Low-speed wide-angle steering handoff via SPAS1 (0x165) for Kia EV4 angle-control.

  Normal LFA_ALT (0x0CB) caps at +/-176.7 deg. When enabled (up to 25 km/h + 1.5 km/h hysteresis,
  strictly within Panda's 27.0 km/h hardware cap), smoothly hands steering to SPAS1 (0x165)
  up to +/-450 deg at 100 deg/s, verifies MDPS 0xEA byte 5 mode 4/5 echo within 0.15 s, and
  falls back cleanly to 0x0CB if MDPS rejects or speed/driver-override limits are reached.
  """

  def __init__(self, CP, CAN) -> None:
    self.CAN = CAN
    self.safety_supported = any(
      (cfg.safetyParam & HyundaiSafetyFlags.CANFD_BLINKER_KICK.value) for cfg in getattr(CP, "safetyConfigs", ())
    )
    self.car_supported = bool(
      CP.carFingerprint == CAR.KIA_EV4
      and (CP.flags & HyundaiFlags.ANGLE_CONTROL)
      and (CP.flags & HyundaiFlags.CANFD_CAMERA_SCC)
      and self.safety_supported
    )
    self.max_kph_cached = 0.0
    self._last_opt_mono = -1.0
    self.active = False
    self.start_frame = 0
    self.spas_angle = 0.0
    self.override_frames = 0
    self.cooldown_until = 0
    self.exit_tail_frames = 0
    self.last_mdps_rejected = False
    self.consecutive_rejects = 0
    self.session_rejected = False

  def _get_max_kph(self, now: float) -> float:
    if self._last_opt_mono < 0.0 or (now - self._last_opt_mono) >= 0.5:
      self._last_opt_mono = now
      try:
        self.max_kph_cached = _sclip(float(ntune_common_get("ev4SpasSteerMaxKph")), 0.0, SPAS_ASSIST_MAX_CONFIG_KPH)
      except Exception:
        self.max_kph_cached = 0.0
    return self.max_kph_cached

  def update(self, frame: int, CC, CS, target_angle_deg: float, *,
             now: float | None = None, max_kph_override: float | None = None) -> tuple[bool, float, list[CanData]]:
    if not self.car_supported:
      return False, 0.0, []
    t = time.monotonic() if now is None else float(now)
    enter_kph = (
      _sclip(float(max_kph_override), 0.0, SPAS_ASSIST_MAX_CONFIG_KPH)
      if max_kph_override is not None else self._get_max_kph(t)
    )
    exit_kph = enter_kph + SPAS_ASSIST_SPEED_HYST_KPH
    monitor = getattr(CS, "spas_monitor", None)
    stock_ready = bool(monitor is not None and monitor.stock_ready(t))

    v_kph = float(getattr(CS.out, "vEgoRaw", getattr(CS.out, "vEgo", 0.0))) * CV.MS_TO_KPH
    actual = float(getattr(CS.out, "steeringAngleDeg", 0.0))
    target = float(target_angle_deg)
    if not (math.isfinite(v_kph) and math.isfinite(actual) and math.isfinite(target)):
      actual = 0.0
      target = 0.0
      v_kph = 999.0

    mdps_raw = getattr(CS, "mdps_raw", None)
    mdps_spas_mode = (mdps_raw[5] & 0x07) if (mdps_raw is not None and len(mdps_raw) > 5) else None

    if self.active and bool(getattr(CS.out, "steeringPressed", False)):
      self.override_frames += 1
    else:
      self.override_frames = 0
    driver_override = (
      self.override_frames >= SPAS_ASSIST_OVERRIDE_FRAMES
      if self.active else bool(getattr(CS.out, "steeringPressed", False))
    )

    eligible = (
      enter_kph > 0.0
      and not self.session_rejected
      and stock_ready
      and bool(getattr(CC, "latActive", False))
      and bool(getattr(CS.out, "canValid", False))
      and getattr(CS.out, "gearShifter", None) == structs.CarState.GearShifter.drive
      and not bool(getattr(CS.out, "gasPressed", False))
      and not driver_override
      and frame >= self.cooldown_until
    )

    was_active = self.active
    self.last_mdps_rejected = False
    if eligible:
      if self.active:
        age = frame - self.start_frame
        if mdps_spas_mode in (4, 5):
          self.consecutive_rejects = 0
        mdps_rejected = (
          mdps_spas_mode is not None
          and age > SPAS_ASSIST_ECHO_WAIT_FRAMES
          and mdps_spas_mode not in (4, 5)
        )
        if mdps_rejected:
          self.active = False
          self.consecutive_rejects += 1
          if self.consecutive_rejects >= 2:
            self.session_rejected = True
          self.cooldown_until = frame + SPAS_ASSIST_REJECT_COOLDOWN_FRAMES
          self.last_mdps_rejected = True
        else:
          # Keep SPAS active while unwinding past 165 deg so handback to 0x0CB happens smoothly below its 176.7 deg cap.
          self.active = (
            v_kph <= exit_kph
            and (abs(target) >= SPAS_ASSIST_EXIT_DEG or abs(actual) >= SPAS_ASSIST_UNWIND_ACTUAL_DEG)
          )
      else:
        near_lkas_limit = (abs(actual) >= SPAS_ASSIST_ACTUAL_ENTER_DEG) and (actual * target > 0.0)
        if v_kph <= enter_kph and near_lkas_limit and abs(target) >= SPAS_ASSIST_ENTER_DEG:
          self.active = True
          self.start_frame = frame
          self.spas_angle = _sclip(actual, -SPAS_ASSIST_MAX_ANGLE_DEG, SPAS_ASSIST_MAX_ANGLE_DEG)
          self.exit_tail_frames = 0
    else:
      self.active = False

    if self.active:
      age = frame - self.start_frame
      mode = 4 if age < SPAS_ASSIST_ASK_FRAMES else 5
      if mode == 4:
        # Hold actual wheel angle during mode 4 handshake (rate-limited after frame 0 for Panda continuity).
        clamped_actual = _sclip(actual, -SPAS_ASSIST_MAX_ANGLE_DEG, SPAS_ASSIST_MAX_ANGLE_DEG)
        if age == 0:
          self.spas_angle = clamped_actual
        else:
          self.spas_angle = _sclip(
            clamped_actual,
            self.spas_angle - SPAS_ASSIST_RATE_DEG_PER_TICK,
            self.spas_angle + SPAS_ASSIST_RATE_DEG_PER_TICK,
          )
      else:
        clamped_target = _sclip(target, -SPAS_ASSIST_MAX_ANGLE_DEG, SPAS_ASSIST_MAX_ANGLE_DEG)
        self.spas_angle = _sclip(
          clamped_target,
          self.spas_angle - SPAS_ASSIST_RATE_DEG_PER_TICK,
          self.spas_angle + SPAS_ASSIST_RATE_DEG_PER_TICK,
        )
      c165 = monitor.next_counter(0x165)
      return True, float(self.spas_angle), [spas.steer_frame(c165, mode, self.spas_angle, self.CAN.ECAN)]

    if was_active:
      self.exit_tail_frames = SPAS_ASSIST_EXIT_TAIL_FRAMES
    if self.exit_tail_frames > 0 and stock_ready:
      self.exit_tail_frames -= 1
      c165 = monitor.next_counter(0x165)
      return False, 0.0, [spas.steer_frame(c165, 3, 0.0, self.CAN.ECAN)]
    self.exit_tail_frames = 0
    return False, 0.0, []


class Ev4ReverseHazardController:
  """Automatic exterior hazard lights on Reverse gear (ON in R after 0.35 s debounce, instant OFF on leaving R).

  Mode 0: OFF
  Mode 1: ADRV_0x1ea bit 104 (default/recommended for EV4 ccNC — RX-paced in Panda, zero SPAS2 bus load)
  Mode 2: SPAS2 0x16A BLINKER_CONTROL=1 backup (trailing stock-1 counter in Panda, <= 27 km/h)
  """

  def __init__(self, CP, CAN) -> None:
    self.CAN = CAN
    self.car_supported = bool(
      CP.carFingerprint == CAR.KIA_EV4 and (CP.flags & HyundaiFlags.CANFD_CAMERA_SCC)
    )
    self.spas_safety_supported = any(
      (cfg.safetyParam & HyundaiSafetyFlags.CANFD_BLINKER_KICK.value) for cfg in getattr(CP, "safetyConfigs", ())
    )
    self.mode_cached = 1
    self._last_opt_mono = -1.0
    self.reverse_frames = 0
    self.active = False
    self.active_spas2 = False
    self.spas2_off_tail = 0

  def _get_mode(self, now: float) -> int:
    if self._last_opt_mono < 0.0 or (now - self._last_opt_mono) >= 0.5:
      self._last_opt_mono = now
      try:
        val = int(round(float(ntune_common_get("ev4ReverseAutoHazard"))))
        self.mode_cached = val if val in (0, 1, 2) else 1
      except Exception:
        self.mode_cached = 1
    return self.mode_cached

  def update(self, frame: int, CS, *,
             now: float | None = None, mode_override: int | None = None) -> tuple[bool, list[CanData]]:
    if not self.car_supported:
      return False, []
    t = time.monotonic() if now is None else float(now)
    mode = int(mode_override) if mode_override is not None else self._get_mode(t)
    in_reverse = (
      bool(getattr(CS.out, "canValid", False))
      and getattr(CS.out, "gearShifter", None) == structs.CarState.GearShifter.reverse
    )

    if mode in (1, 2) and in_reverse:
      self.reverse_frames = min(self.reverse_frames + 1, EV4_REVERSE_HAZARD_DEBOUNCE_FRAMES)
      self.active = self.reverse_frames >= EV4_REVERSE_HAZARD_DEBOUNCE_FRAMES
    else:
      self.reverse_frames = 0
      self.active = False

    hazard_1ea = bool(self.active and mode == 1)

    spas2_msgs: list[CanData] = []
    monitor = getattr(CS, "spas_monitor", None)
    stock_ready = bool(self.spas_safety_supported and monitor is not None and monitor.stock_ready(t))
    v_kph = float(getattr(CS.out, "vEgoRaw", getattr(CS.out, "vEgo", 0.0))) * CV.MS_TO_KPH
    want_spas2 = bool(self.active and mode == 2 and stock_ready and math.isfinite(v_kph) and v_kph <= EV4_REVERSE_HAZARD_MAX_KPH)

    prev_spas2 = self.active_spas2
    if want_spas2:
      self.active_spas2 = True
      self.spas2_off_tail = 0
      if frame % 2 == 0 or not prev_spas2:
        spas2_msgs.append(spas.frame(0x16A, monitor.next_counter(0x16A), "hazard", self.CAN.ECAN))
    else:
      if prev_spas2:
        self.spas2_off_tail = EV4_REVERSE_HAZARD_OFF_TAIL_FRAMES
      self.active_spas2 = False
      if self.spas2_off_tail > 0 and stock_ready:
        if frame % 2 == 0 or prev_spas2:
          spas2_msgs.append(spas.frame(0x16A, monitor.next_counter(0x16A), None, self.CAN.ECAN))
          self.spas2_off_tail -= 1
      elif not stock_ready:
        self.spas2_off_tail = 0

    return hazard_1ea, spas2_msgs


def process_hud_alert(enabled, fingerprint, hud_control):
  sys_warning = (hud_control.visualAlert in (VisualAlert.steerRequired, VisualAlert.ldw))

  sys_state = 1
  if hud_control.leftLaneVisible and hud_control.rightLaneVisible or sys_warning:
    sys_state = 3 if enabled or sys_warning else 4
  elif hud_control.leftLaneVisible:
    sys_state = 5
  elif hud_control.rightLaneVisible:
    sys_state = 6

  left_lane_warning = 0
  right_lane_warning = 0
  if hud_control.leftLaneDepart:
    left_lane_warning = 1 if fingerprint in (CAR.GENESIS_G90, CAR.GENESIS_G80) else 2
  if hud_control.rightLaneDepart:
    right_lane_warning = 1 if fingerprint in (CAR.GENESIS_G90, CAR.GENESIS_G80) else 2

  return sys_warning, sys_state, left_lane_warning, right_lane_warning


def _sinterp(x: float, xp, fp) -> float:
  """Pure-Python scalar interp (np.interp costs ~20 us per scalar call; this runs 6x per 10 ms in card)."""
  if x <= xp[0]:
    return float(fp[0])
  for i in range(1, len(xp)):
    if x <= xp[i]:
      x0, x1 = xp[i - 1], xp[i]
      return float(fp[i - 1] + (fp[i] - fp[i - 1]) * (x - x0) / (x1 - x0))
  return float(fp[-1])


def _sclip(x: float, lo: float, hi: float) -> float:
  return lo if x < lo else (hi if x > hi else x)


def apply_steer_angle_limits_physics(desired_sw_deg: float,
                                     last_sw_deg: float,
                                     v_ego: float,
                                     steering_sw_deg: float,
                                     lat_active: bool,
                                     wheelbase_m: float,
                                     steer_ratio: float,
                                     steer_sw_max_deg: float,
                                     model_v2=None,
                                     angle_rate_scale: float = 1.0) -> float:
  scale = _sclip(float(angle_rate_scale), 0.5, 1.5)
  max_lat_accel = 8.5   # m/s^2
  # Align effective lateral jerk with EU guideline 5.0 m/s^3 (previously 4.0/1.2 = 3.33 m/s^3)
  # and allow angleRateScale to gently tune mid/high-speed turn-in responsiveness.
  max_lat_jerk = 5.0 * _sclip(scale, 0.6, 1.3)
  y_std_1s = 0.1
  if model_v2 is not None and hasattr(model_v2, "position") and len(model_v2.position.yStd) > 10:
    model_y_std_1s = float(model_v2.position.yStd[10])
    if math.isfinite(model_y_std_1s) and model_y_std_1s >= 0.0:
      y_std_1s = model_y_std_1s
  max_sw_rate_deg_per_tick = _sinterp(y_std_1s, (0.1, 0.25, 0.5), (2.6, 2.0, 1.2))
  v = max(float(v_ego), 1.0)

  eff_sw_max_deg = min(float(steer_sw_max_deg), EV4_MDPS_MAX_STEER_ANGLE_DEG)
  target_sw = _sclip(float(desired_sw_deg), -eff_sw_max_deg, eff_sw_max_deg)
  corner_mag = max(abs(target_sw), abs(float(last_sw_deg)))
  turn_blend = (
    _sinterp(corner_mag, INTERSECTION_TURN_ANGLE_BP, (0.0, 1.0))
    * _sinterp(float(v_ego), INTERSECTION_TURN_SPEED_BP, (1.0, 0.0))
  )
  if turn_blend > 0.0:
    # Unmarked 4-way intersection boxes naturally raise y_std_1s; preserve crisp turn-in & unwind rate.
    max_sw_rate_deg_per_tick = max_sw_rate_deg_per_tick + turn_blend * max(0.0, INTERSECTION_TURN_MIN_RATE - max_sw_rate_deg_per_tick)
  if v_ego < MID_SPEED_ANGLE_RATE_LIMIT_SPEED:
    # Keep mild straight low-speed damping while unlocking crisp turn-in on corners (> 8..20 deg).
    straight_cap = _sinterp(
      v_ego,
      (0.0, LOW_SPEED_ANGLE_RATE_RAMP_SPEED, MID_SPEED_ANGLE_RATE_LIMIT_SPEED),
      (1.1, 1.4, 1.2),
    )
    low_mid_speed_cap = _sinterp(
      corner_mag,
      LOW_SPEED_CORNER_ANGLE_BP,
      (straight_cap, LOW_SPEED_CORNER_RATE_CAP),
    )
    max_sw_rate_deg_per_tick = min(max_sw_rate_deg_per_tick, low_mid_speed_cap)

  target_rw = target_sw / steer_ratio
  last_rw = _sclip(float(last_sw_deg), -eff_sw_max_deg, eff_sw_max_deg) / steer_ratio

  rw_max = math.degrees(math.atan((max_lat_accel * wheelbase_m) / (v * v)))

  max_drw_dt = (max_lat_jerk * wheelbase_m) / (v * v)
  max_drw_per_tick_deg = math.degrees(max_drw_dt * DT_CTRL)

  if abs(target_sw - last_sw_deg) > 20.0:
    large_err_cap = _sinterp(
      abs(target_sw),
      LOW_SPEED_CORNER_ANGLE_BP,
      (LARGE_ERROR_STRAIGHT_RATE_CAP, LARGE_ERROR_CORNER_RATE_CAP),
    )
    if turn_blend > 0.0:
      large_err_cap = max(large_err_cap, INTERSECTION_TURN_MIN_RATE)
    max_sw_rate_deg_per_tick = min(max_sw_rate_deg_per_tick, large_err_cap)

  eff_scale = scale + turn_blend * max(0.0, 1.0 - scale)
  max_sw_rate_deg_per_tick *= eff_scale

  unwinding_large_angle = abs(last_sw_deg) >= MAX_ANGLE and last_sw_deg * (target_sw - last_sw_deg) < 0.0
  if unwinding_large_angle:
    max_sw_rate_deg_per_tick = max(max_sw_rate_deg_per_tick, LARGE_ANGLE_UNWIND_RATE)

  max_drw_per_tick_deg = min(max_drw_per_tick_deg, max_sw_rate_deg_per_tick / steer_ratio)
  cmd_rw = _sclip(target_rw, last_rw - max_drw_per_tick_deg, last_rw + max_drw_per_tick_deg)
  cmd_rw = _sclip(cmd_rw, -rw_max, rw_max)

  if not lat_active:
    cmd_rw = _sclip(float(steering_sw_deg), -eff_sw_max_deg, eff_sw_max_deg) / steer_ratio

  return float(_sclip(cmd_rw * steer_ratio, -eff_sw_max_deg, eff_sw_max_deg))


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)
    self.CAN = CanBus(CP)
    self.params = CarControllerParams(CP)
    self.packer = CANPacker(dbc_names[Bus.pt])
    self.angle_limit_counter = 0

    self.accel_last = 0.0
    self.accel_value_last = 0.0
    self.apply_torque_last = 0
    self.apply_angle_last = 0.0
    self.car_fingerprint = CP.carFingerprint
    self.last_button_frame = 0
    self.cancel_counter = 0

    # Angle-control authority ramp & driver override handover state
    self.steering_template_ready = False
    self.lkas_max_torque = 0.0
    self.angle_max_torque = float(self.params.ANGLE_MAX_TORQUE)
    self.steering_pressed_prev = False
    self.recovering_from_override = False
    self.full_recovery_frames = 0
    self.repeated_override_count = 0
    self.steering_pressed_frames = 0
    self.override_latched = False
    self.override_release_frames = 0
    self.driver_torque_filtered = 0.0
    self.driver_torque_filtered_prev = 0.0
    self.pre_override_frames = 0
    self.heavy_override_frames = 0
    self.heavy_override_instant_frames = 0
    self.low_speed_override_frames = 0
    self.low_speed_cut_frames = 0
    self.angle_override_yield = False
    self.yield_recovering = False
    self.coop_yield_clear_frames = 0

    self.param = Params()
    self.ldws_opt = self.param.get_bool('IsLdwsCar')
    self.stock_accel_weight = 0.0
    self.ev4_blinker_kick = Ev4BlinkerKickController(CP, self.CAN)
    self.ev4_spas_steer = Ev4SpasSteerAssist(CP, self.CAN)
    self.ev4_reverse_hazard = Ev4ReverseHazardController(CP, self.CAN)
    # EV4 low-speed steering shudder damping (9-10 Hz column mode mitigation) & aborted auto-pass recovery
    self._is_ev4 = (CP.carFingerprint == CAR.KIA_EV4)
    self.ev4_angle_smoother = AngleStepSmoother() if self._is_ev4 else None
    self.ev4_shudder_damper = ShudderDamper(float(self.params.ANGLE_MAX_TORQUE)) if self._is_ev4 else None
    self.ev4_pass_recovery = PassRecovery() if self._is_ev4 else None
    # EV4 parked automatic DTC clear for FR_CMR (0x7C4) & ADAS_DRV (0x730) after latActive use
    self.ev4_park_dtc_clear_enabled = bool(self._is_ev4 and (CP.flags & HyundaiFlags.CANFD_CAMERA_SCC))
    self.ev4_park_dtc_dirty = False
    self.ev4_park_dtc_start_frame: int | None = None
    # EV4 parked read-only BMS UDS (0x7E4 -> 0x7EC) SOH / operating time / cumulative kWh / charge count poller
    self.ev4_bms_uds_enabled = bool(self.ev4_park_dtc_clear_enabled and len(EV4_BMS_UDS_DIDS) > 0)
    self._ev4_bms_uds_done = False
    self._ev4_bms_uds_idx = 0
    self._ev4_bms_uds_bus_idx = 0
    self._ev4_bms_uds_sent_frame: int | None = None
    self._ev4_bms_uds_last_rx_mono: float = 0.0
    self._ev4_bms_uds_got_any: bool = False
    self._ev4_bms_uds_req_wall: float = 0.0
    self._ev4_bms_uds_park_frames: int = 0

  def _update_angle_authority(self, CC, CS) -> int:
    torque_threshold = max(float(self.params.STEER_THRESHOLD), 1.0)
    driver_torque = float(CS.out.steeringTorque)
    driver_torque_abs = abs(driver_torque)
    desired_angle_deg = float(getattr(CC.actuators, "steeringAngleDeg", 0.0)) if hasattr(CC, "actuators") else 0.0
    if not np.isfinite(desired_angle_deg):
      desired_angle_deg = 0.0
    left_blinker = bool(getattr(CC, "leftBlinker", False)) or bool(getattr(CS.out, "leftBlinker", False))
    right_blinker = bool(getattr(CC, "rightBlinker", False)) or bool(getattr(CS.out, "rightBlinker", False))
    lc_same_dir_assist = (
      CC.latActive
      and (left_blinker != right_blinker)
      and ((left_blinker and driver_torque > 0.0) or (right_blinker and driver_torque < 0.0))
    )
    same_dir_assist = (
      CC.latActive
      and (
        (abs(desired_angle_deg) >= COOP_ASSIST_MIN_ANGLE_DEG and (driver_torque * desired_angle_deg > 0.0))
        or lc_same_dir_assist
      )
    )

    steering_pressed_rising = CS.out.steeringPressed and not self.steering_pressed_prev
    if steering_pressed_rising:
      self.recovering_from_override = True
    self.steering_pressed_frames = self.steering_pressed_frames + 1 if (CS.out.steeringPressed and CC.latActive and not same_dir_assist) else 0
    if self.steering_pressed_frames == OVERRIDE_COUNT_MIN_FRAMES:
      if 0 < self.full_recovery_frames < int(5.0 / DT_CTRL):
        self.repeated_override_count = min(self.repeated_override_count + 1, 3)
      self.full_recovery_frames = 0

    if not CC.latActive:
      self.driver_torque_filtered = driver_torque
      self.driver_torque_filtered_prev = driver_torque
      self.pre_override_frames = 0
    else:
      alpha = DT_CTRL / (DRIVER_TORQUE_FILTER_TAU + DT_CTRL)
      self.driver_torque_filtered_prev = self.driver_torque_filtered
      self.driver_torque_filtered += alpha * (driver_torque - self.driver_torque_filtered)

    coop_corner_hold = (
      CC.latActive
      and abs(desired_angle_deg) >= COOP_ASSIST_MIN_ANGLE_DEG
      and ((driver_torque * desired_angle_deg > 0.0) or (self.driver_torque_filtered * desired_angle_deg > 0.0))
    )

    filtered_abs = abs(self.driver_torque_filtered)
    prev_abs = abs(self.driver_torque_filtered_prev)
    torque_rate = max(0.0, (filtered_abs - prev_abs) / DT_CTRL)
    torque_ratio = filtered_abs / torque_threshold
    raw_ratio = driver_torque_abs / torque_threshold
    predicted_ratio = (filtered_abs + torque_rate * PRE_OVERRIDE_PREDICTION_TIME) / torque_threshold

    in_corner_no_override = (
      CC.latActive
      and not CS.out.steeringPressed
      and abs(desired_angle_deg) >= CORNER_REACTION_MIN_ANGLE_DEG
    )
    pre_override_raw_lim = CORNER_PRE_OVERRIDE_RAW_MIN_RATIO if in_corner_no_override else PRE_OVERRIDE_RAW_MIN_RATIO
    pre_override_candidate = (
      CC.latActive and
      not CS.out.steeringPressed and
      not same_dir_assist and
      raw_ratio > pre_override_raw_lim and
      torque_ratio > PRE_OVERRIDE_FILTERED_MIN_RATIO and
      predicted_ratio > PRE_OVERRIDE_START_RATIO and
      torque_rate > torque_threshold * PRE_OVERRIDE_MIN_RATE_RATIO
    )
    self.pre_override_frames = self.pre_override_frames + 1 if pre_override_candidate else 0
    pre_override_yield = 0.0
    if self.pre_override_frames >= PRE_OVERRIDE_CONFIRM_FRAMES:
      pre_override_yield = float(np.interp(
        predicted_ratio,
        [PRE_OVERRIDE_START_RATIO, PRE_OVERRIDE_FULL_RATIO],
        [0.0, 1.0],
      ))

    angle_min_torque = float(np.clip(ntune_common_get('angleMinTorque'), 0.0, 80.0))
    angle_max_torque = float(np.clip(ntune_common_get('angleMaxTorque'), max(150.0, angle_min_torque), float(self.params.ANGLE_MAX_TORQUE)))
    self.angle_max_torque = angle_max_torque

    # Opposite-direction or straight override keeps strict yield so OP never fights the driver,
    # while requiring multi-frame confirmation to reject 1-frame EV4 MDPS torsion-bar spikes
    # that previously killed aTq=0 mid-corner and snapped the wheel 35~47 deg toward the outer wall.
    # Same-direction cornering assist never cuts aTq=0 (eliminates IC loop Catch-22 deadlock).
    in_sharp_corner = CC.latActive and abs(desired_angle_deg) >= CORNER_REACTION_MIN_ANGLE_DEG
    heavy_ratio_lim = CORNER_HEAVY_OVERRIDE_RATIO if in_sharp_corner else HEAVY_OVERRIDE_RATIO
    heavy_confirm_lim = CORNER_HEAVY_OVERRIDE_CONFIRM_FRAMES if in_sharp_corner else HEAVY_OVERRIDE_CONFIRM_FRAMES
    heavy_instant_lim = CORNER_HEAVY_OVERRIDE_INSTANT_RATIO if in_sharp_corner else HEAVY_OVERRIDE_INSTANT_RATIO
    # Preserve calibrated EV4 absolute emergency-yank cutoffs (~412/550 straight, ~525/675 corner)
    # even when STEER_THRESHOLD is raised to 300 to reject light hand-resting on highways.
    heavy_ref = min(torque_threshold, 250.0)

    heavy_override_candidate = (
      CC.latActive and CS.out.steeringPressed and not same_dir_assist
      and (driver_torque_abs >= heavy_ref * heavy_ratio_lim)
    )
    self.heavy_override_frames = self.heavy_override_frames + 1 if heavy_override_candidate else 0
    heavy_instant_candidate = (
      CC.latActive and CS.out.steeringPressed and not same_dir_assist
      and (driver_torque_abs >= heavy_ref * heavy_instant_lim)
    )
    self.heavy_override_instant_frames = self.heavy_override_instant_frames + 1 if heavy_instant_candidate else 0
    heavy_override = (
      self.heavy_override_frames >= heavy_confirm_lim
      or self.heavy_override_instant_frames >= HEAVY_OVERRIDE_INSTANT_CONFIRM_FRAMES
    )

    # At crawl/launch speed (<10 km/h), EV4 STEER_THRESHOLD=300 (tuned to ignore highway hand-resting)
    # is too high for manual pull-out steering: a deliberate 210~295 torque turn stays steeringPressed=False
    # and can clash with MDPS ACI Lv2 (MDPS_ADAS_AciFltSig_Lv2=2 -> C2239-86). Yield gently at 210+ and
    # cut cleanly at 260+ (after 30ms debounce) while leaving >=10 km/h behavior untouched.
    v_ego_raw = getattr(CS.out, "vEgoRaw", getattr(CS.out, "vEgo", None))
    in_crawl_speed = (
      v_ego_raw is not None
      and math.isfinite(float(v_ego_raw))
      and float(v_ego_raw) < LOW_SPEED_YIELD_MAX_SPEED
    )
    if CC.latActive and in_crawl_speed and (abs(desired_angle_deg) < 35.0 or not same_dir_assist):
      ls_press_lim = min(torque_threshold, LOW_SPEED_YIELD_PRESS_TORQUE)
      ls_cut_lim = min(torque_threshold, LOW_SPEED_YIELD_CUT_TORQUE)
      self.low_speed_override_frames = self.low_speed_override_frames + 1 if (driver_torque_abs >= ls_press_lim) else 0
      self.low_speed_cut_frames = self.low_speed_cut_frames + 1 if (driver_torque_abs >= ls_cut_lim) else 0
    else:
      self.low_speed_override_frames = 0
      self.low_speed_cut_frames = 0
    low_speed_pressed = self.low_speed_override_frames >= LOW_SPEED_YIELD_CONFIRM_FRAMES
    low_speed_cut = self.low_speed_cut_frames >= LOW_SPEED_YIELD_CONFIRM_FRAMES
    effective_steering_pressed = bool(CS.out.steeringPressed or low_speed_pressed)

    angle_err_deg = desired_angle_deg - float(CS.out.steeringAngleDeg)
    same_dir_helping = (
      in_sharp_corner
      and same_dir_assist
      and not lc_same_dir_assist
      and abs(desired_angle_deg) < COOP_HELP_MAX_ANGLE_DEG
      and abs(float(CS.out.steeringAngleDeg)) < COOP_HELP_MAX_ANGLE_DEG
      and CS.out.steeringPressed
      and (angle_err_deg * driver_torque > 0.0)
      and abs(angle_err_deg) > 4.0
    )

    recovery_allowed = False
    torque_delta = 0.0
    if coop_corner_hold or lc_same_dir_assist:
      release_ratio_lim = COOP_RELEASE_TORQUE_RATIO
    elif in_corner_no_override:
      release_ratio_lim = CORNER_RELEASE_TORQUE_RATIO
    else:
      release_ratio_lim = STRAIGHT_RELEASE_TORQUE_RATIO
    if in_crawl_speed:
      release_ratio_lim = min(release_ratio_lim, (LOW_SPEED_YIELD_PRESS_TORQUE * 0.85) / torque_threshold)
    release_frames_lim = CORNER_OVERRIDE_RELEASE_FRAMES if (in_corner_no_override or lc_same_dir_assist) else STRAIGHT_OVERRIDE_RELEASE_FRAMES
    if same_dir_helping and not in_crawl_speed:
      # Driver and OP both want deeper steering in the same direction on a normal curve (<140 deg):
      # keep a gentle cooperative assist ceiling (~80) so IC loops never deadlock at 0 without fighting the driver.
      self.override_latched = False
      self.override_release_frames = 0
      help_target = min(angle_max_torque, max(angle_min_torque, COOP_HELP_TARGET_TORQUE))
      if self.lkas_max_torque < help_target:
        torque_delta = (help_target - angle_min_torque) * DT_CTRL / 0.25
      elif self.lkas_max_torque > help_target:
        torque_delta = -min(15.0, self.lkas_max_torque - help_target)
      else:
        torque_delta = 0.0
    elif effective_steering_pressed:
      self.override_latched = True
      self.override_release_frames = 0
      torque_delta = -20.0
    elif pre_override_yield > 0.0:
      torque_delta = PRE_OVERRIDE_MAX_TORQUE_DELTA * pre_override_yield
    elif self.lkas_max_torque >= angle_max_torque:
      torque_delta = 0.0
    elif self.override_latched:
      self.override_release_frames = self.override_release_frames + 1 if torque_ratio < release_ratio_lim else 0
      if self.override_release_frames >= release_frames_lim:
        self.override_latched = False
        self.override_release_frames = 0
        recovery_allowed = True
    else:
      recovery_allowed = True

    if heavy_override or low_speed_cut or (CC.latActive and CS.out.steerFaultTemporary):
      self.angle_override_yield = True
      self.yield_recovering = True
      self.coop_yield_clear_frames = 0
    elif not self.override_latched:
      self.angle_override_yield = False
      self.coop_yield_clear_frames = 0
    elif self.angle_override_yield and same_dir_assist and not CS.out.steerFaultTemporary and driver_torque_abs < torque_threshold * COOP_YIELD_CLEAR_RATIO:
      # Break the Catch-22 deadlock on long IC loops where rack self-centering torque keeps
      # steeringPressed=True while aTq=0: gently re-enable authority from 0 -> angle_min_torque.
      self.coop_yield_clear_frames += 1
      if self.coop_yield_clear_frames >= int(0.2 / DT_CTRL):
        self.angle_override_yield = False
        self.coop_yield_clear_frames = 0
    else:
      self.coop_yield_clear_frames = 0

    if self.yield_recovering and not self.angle_override_yield and same_dir_assist and CS.out.steeringPressed:
      # Gently restore to angle_min_torque so rack holding load drops off the driver's hands.
      torque_delta = max(torque_delta, (angle_min_torque * DT_CTRL) / 0.25)

    if recovery_allowed:
      y_std_1s = 0.2
      model_v2 = getattr(CS, "model_v2", None)
      if model_v2 is not None and hasattr(model_v2, "position") and len(model_v2.position.yStd) > 10:
        val = float(model_v2.position.yStd[10])
        if np.isfinite(val) and val >= 0.0:
          y_std_1s = val
      recovery_time = float(np.interp(y_std_1s, [0.1, 0.2, 0.3, 0.4], [0.35, 0.55, 1.0, 1.8]))
      recovery_time = max(recovery_time, float(np.interp(self.repeated_override_count, [0, 1, 2, 3], [0.1, 0.5, 0.9, 1.3])))
      if in_corner_no_override or lc_same_dir_assist:
        recovery_time = min(recovery_time, CORNER_RECOVERY_MAX_TIME_S)
      base_rate_up = (angle_max_torque - angle_min_torque) * DT_CTRL / recovery_time
      if coop_corner_hold or lc_same_dir_assist:
        ratio_bp = COOP_RECOVERY_RATIO_BP
      elif in_corner_no_override:
        ratio_bp = CORNER_RECOVERY_RATIO_BP
      else:
        ratio_bp = STRAIGHT_RECOVERY_RATIO_BP
      taper = float(np.interp(torque_ratio, ratio_bp, [1.0, 0.0]))
      if not CS.out.steeringPressed:
        taper = max(taper, HANDS_FREE_RECOVERY_MIN_SCALE)
      torque_delta = base_rate_up * taper

    min_torque_floor = 0.0 if self.yield_recovering else angle_min_torque
    self.lkas_max_torque = float(np.clip(self.lkas_max_torque + torque_delta, min_torque_floor, angle_max_torque))
    if self.angle_override_yield:
      self.lkas_max_torque = 0.0
    elif self.yield_recovering and self.lkas_max_torque >= angle_min_torque:
      self.yield_recovering = False

    if not CS.out.steeringPressed and self.recovering_from_override and self.lkas_max_torque >= angle_max_torque:
      self.recovering_from_override = False
      self.full_recovery_frames = 1
    elif not CS.out.steeringPressed and self.full_recovery_frames > 0:
      self.full_recovery_frames += 1
      if self.full_recovery_frames >= int(5.0 / DT_CTRL):
        self.full_recovery_frames = 0
        self.repeated_override_count = 0

    if not CC.latActive:
      self.lkas_max_torque = 0.0
      self.recovering_from_override = False
      self.full_recovery_frames = 0
      self.repeated_override_count = 0
      self.override_latched = False
      self.override_release_frames = 0
      self.driver_torque_filtered = 0.0
      self.driver_torque_filtered_prev = 0.0
      self.pre_override_frames = 0
      self.heavy_override_frames = 0
      self.heavy_override_instant_frames = 0
      self.low_speed_override_frames = 0
      self.low_speed_cut_frames = 0
      self.angle_override_yield = False
      self.yield_recovering = False
      self.coop_yield_clear_frames = 0

    self.steering_pressed_prev = bool(CS.out.steeringPressed) if CC.latActive else False
    return int(round(self.lkas_max_torque)) if (CC.latActive and not self.angle_override_yield) else 0

  def update(self, CC, CS, now_nanos):
    if hasattr(CC, "as_reader"):
      CC = CC.as_reader()
    angle_control = bool(self.CP.flags & HyundaiFlags.ANGLE_CONTROL)
    camera_scc_canfd = bool((self.CP.flags & HyundaiFlags.CANFD) and (self.CP.flags & HyundaiFlags.CANFD_CAMERA_SCC))

    if not self.steering_template_ready and camera_scc_canfd:
      template = CS.lfa_alt_raw if angle_control else CS.lfa_raw
      self.steering_template_ready = template is not None
      if not self.steering_template_ready and CC.latActive:
        CC = CC.as_builder()
        CC.latActive = False
        CC = CC.as_reader()

    actuators = CC.actuators
    hud_control = CC.hudControl

    new_torque = int(round(actuators.torque * self.params.STEER_MAX))
    apply_torque = apply_driver_steer_torque_limits(new_torque, self.apply_torque_last, CS.out.steeringTorque, self.params)

    self.angle_limit_counter, apply_steer_req = common_fault_avoidance(abs(CS.out.steeringAngleDeg) >= MAX_ANGLE, CC.latActive,
                                                                       self.angle_limit_counter, MAX_ANGLE_FRAMES,
                                                                       MAX_ANGLE_CONSECUTIVE_FRAMES)

    steering_authority = self._update_angle_authority(CC, CS) if angle_control else 0
    if angle_control and self.ev4_shudder_damper is not None:
      shudder_cap = int(round(self.ev4_shudder_damper.update(
        CS.out.steeringTorque,
        CS.out.vEgoRaw,
        bool(CC.latActive and not self.angle_override_yield and steering_authority > 0),
      )))
      steering_authority = min(steering_authority, max(0, shudder_cap))

    desired_angle = actuators.steeringAngleDeg
    if angle_control and self.ev4_pass_recovery is not None:
      meta = getattr(getattr(CS, "model_v2", None), "meta", None)
      auto_side = ""
      if meta is not None and str(getattr(meta, "laneChangeState", "")) == "laneChangeStarting":
        atc_st = spas.read_ev4_atc_status_shm(max_age_s=EV4_ATC_STATUS_MAX_AGE_SEC)
        if isinstance(atc_st, dict) and bool(atc_st.get("active", False)):
          act_name = str(atc_st.get("action") or "")
          if act_name in ("overtake_left", "merge_yield_left", "pre_lane_left", "fork_left"):
            auto_side = "left"
          elif act_name in ("overtake_return_right", "keep_right_return", "pre_lane_right", "fork_right"):
            auto_side = "right"
      desired_angle, pass_cap = self.ev4_pass_recovery.update(
        int(now_nanos),
        bool(CC.latActive and not self.angle_override_yield and steering_authority > 0),
        meta,
        CS.out,
        desired_angle,
        auto_side=auto_side,
      )
      if pass_cap < steering_authority:
        steering_authority = min(steering_authority, int(round(pass_cap)))

    if angle_control:
      apply_steer_req = bool(CC.latActive and not self.angle_override_yield and steering_authority > 0)

    angle_rate_scale = float(ntune_common_get('angleRateScale'))
    if angle_control and self.recovering_from_override and steering_authority < self.angle_max_torque * 0.65:
      angle_rate_scale = min(angle_rate_scale, OVERRIDE_RECOVERY_RATE_SCALE_CAP)

    apply_angle = apply_steer_angle_limits_physics(
      desired_angle,
      self.apply_angle_last,
      CS.out.vEgoRaw,
      CS.out.steeringAngleDeg,
      apply_steer_req if angle_control else CC.latActive,
      self.CP.wheelbase,
      self.CP.steerRatio,
      self.params.ANGLE_LIMITS.STEER_ANGLE_MAX,
      getattr(CS, "model_v2", None),
      angle_rate_scale=angle_rate_scale,
    )
    if angle_control and self.ev4_angle_smoother is not None:
      apply_angle = self.ev4_angle_smoother.update(apply_angle, CS.out.vEgoRaw, apply_steer_req)

    if not CC.latActive:
      apply_torque = 0

    spas_owns_steering, spas_angle_deg, spas_steer_msgs = (
      self.ev4_spas_steer.update(self.frame, CC, CS, actuators.steeringAngleDeg)
      if (self.CP.flags & HyundaiFlags.CANFD) else (False, 0.0, [])
    )
    if spas_owns_steering:
      self.apply_angle_last = _sclip(spas_angle_deg, -EV4_MDPS_MAX_STEER_ANGLE_DEG, EV4_MDPS_MAX_STEER_ANGLE_DEG)
    else:
      self.apply_angle_last = apply_angle

    self.apply_torque_last = apply_torque

    accel = float(np.clip(actuators.accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX))
    stopping = actuators.longControlState == LongCtrlState.stopping
    set_speed_in_units = hud_control.setSpeed * (CV.MS_TO_KPH if CS.is_metric else CV.MS_TO_MPH)

    can_sends = []

    if self.frame % 100 == 0 and not (self.CP.flags & HyundaiFlags.CANFD_CAMERA_SCC) and is_radar_disabler(self.CP):
      addr, bus = 0x7d0, self.CAN.ECAN if self.CP.flags & HyundaiFlags.CANFD else 0
      if self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG.value:
        addr, bus = 0x730, self.CAN.ECAN
      can_sends.append(make_tester_present_msg(addr, bus, suppress_response=True))

      if self.CP.flags & HyundaiFlags.CANFD_ENABLE_BLINKERS:
        can_sends.append(make_tester_present_msg(0x7b1, self.CAN.ECAN, suppress_response=True))

    self.cancel_counter = self.cancel_counter + 1 if CC.cruiseControl.cancel else 0

    if self.CP.flags & HyundaiFlags.CANFD:
      can_sends.extend(self.create_canfd_msgs(apply_steer_req, apply_torque, apply_angle, steering_authority,
                                              angle_control, set_speed_in_units, accel, stopping, hud_control, CS, CC,
                                              spas_owns_steering=spas_owns_steering, spas_steer_msgs=spas_steer_msgs))
    else:
      torque_fault = CC.latActive and not apply_steer_req
      can_sends.extend(self.create_can_msgs(apply_steer_req, apply_torque, torque_fault, set_speed_in_units, accel,
                                            stopping, hud_control, actuators, CS, CC))

    new_actuators = actuators.as_builder()
    new_actuators.torque = apply_torque / self.params.STEER_MAX
    new_actuators.torqueOutputCan = float(steering_authority if angle_control else apply_torque)
    new_actuators.steeringAngleDeg = float(spas_angle_deg if spas_owns_steering else apply_angle)
    new_actuators.accel = accel

    self.frame += 1
    return new_actuators, can_sends

  def create_can_msgs(self, apply_steer_req, apply_torque, torque_fault, set_speed_in_units, accel, stopping, hud_control, actuators, CS, CC):
    can_sends = []

    sys_warning, sys_state, left_lane_warning, right_lane_warning = process_hud_alert(CC.enabled, self.car_fingerprint,
                                                                                      hud_control)
    if SpeedLimiter.instance().get_cam_alert():
      left_lane_warning = right_lane_warning = 1

    can_sends.append(hyundaican.create_lkas11(self.packer, self.frame, self.CP, apply_torque, apply_steer_req,
                                              torque_fault, CS.lkas11, sys_warning, sys_state, CC.enabled,
                                              hud_control.leftLaneVisible, hud_control.rightLaneVisible,
                                              left_lane_warning, right_lane_warning, self.ldws_opt))

    if not self.CP.openpilotLongitudinalControl or CruiseStateManager.instance().is_resume_spam_allowed(self.CP):
      if self.cancel_counter > CANCEL_BUTTON_DELAY_FRAMES:
        can_sends.append(hyundaican.create_clu11(self.packer, self.frame, CS.clu11, Buttons.CANCEL, self.CP))
      elif CC.cruiseControl.resume:
        if (self.frame - self.last_button_frame) * DT_CTRL > 0.1:
          can_sends.extend([hyundaican.create_clu11(self.packer, self.frame, CS.clu11, Buttons.RES_ACCEL, self.CP)] * 25)
          if (self.frame - self.last_button_frame) * DT_CTRL >= 0.15:
            self.last_button_frame = self.frame

    if self.CP.carFingerprint in SEND_MDPS12_CAR and CS.mdps12 is not None:
      can_sends.append(hyundaican_community.create_mdps12(self.packer, self.frame, CS.mdps12))

    if self.frame % 2 == 0 and self.CP.openpilotLongitudinalControl:
      jerk = 3.0 if actuators.longControlState == LongCtrlState.pid else 1.0
      stock_cam = False
      if self.CP.sccBus == 2 and CS.scc12 is not None and CS.scc11 is not None:
        aReqValue = CS.scc12["aReqValue"]
        if not SpeedLimiter.instance().get_active() and CarControllerParams.ACCEL_MIN <= aReqValue <= CarControllerParams.ACCEL_MAX:
          accel, stock_cam = self.get_stock_cam_accel(accel, aReqValue, CS.scc11)

      if self.CP.sccBus == 0:
        use_fca = self.CP.flags & HyundaiFlags.USE_FCA.value
        can_sends.extend(hyundaican.create_acc_commands(self.packer, CC.enabled, accel, jerk, int(self.frame / 2),
                                                        hud_control, set_speed_in_units, stopping,
                                                        CC.cruiseControl.override, use_fca, self.CP, stock_cam))
      else:
        can_sends.extend(hyundaican_community.create_acc_commands(self.packer, CC.enabled, accel, jerk, int(self.frame / 2),
                                                                  hud_control, set_speed_in_units, stopping,
                                                                  CC.cruiseControl.override, CS, stock_cam))
      self.accel_last = accel

    if self.frame % 5 == 0 and self.CP.flags & HyundaiFlags.SEND_LFA.value:
      can_sends.append(hyundaican.create_lfahda_mfc(self.packer, CC.enabled, SpeedLimiter.instance().get_active()))

    if self.frame % 20 == 0 and self.CP.openpilotLongitudinalControl:
      if self.CP.sccBus == 0:
        can_sends.extend(hyundaican.create_acc_opt(self.packer, self.CP))
      elif CS.scc13 is not None:
        can_sends.append(hyundaican_community.create_acc_opt(self.packer, CS))

    if self.frame % 50 == 0 and self.CP.openpilotLongitudinalControl and self.CP.sccBus == 0:
      can_sends.append(hyundaican.create_frt_radar_opt(self.packer))

    return can_sends

  def create_canfd_msgs(self, apply_steer_req, apply_torque, apply_angle, steering_authority, angle_control,
                        set_speed_in_units, accel, stopping, hud_control, CS, CC,
                        *, spas_owns_steering: bool = False, spas_steer_msgs: list[CanData] | None = None):
    can_sends = []

    camera_scc = bool(self.CP.flags & HyundaiFlags.CANFD_CAMERA_SCC)
    lka_steering = bool(self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG)
    lka_steering_long = lka_steering and self.CP.openpilotLongitudinalControl
    if self.CP.openpilotLongitudinalControl:
      long_engaged = bool(CC.enabled and CS.out.cruiseState.enabled) if self.CP.pcmCruise else bool(CC.enabled)
    else:
      long_engaged = bool(CC.enabled)
    long_gas_override = bool(long_engaged and CC.cruiseControl.override)

    cc_steer = CC
    steer_req_cmd = apply_steer_req
    steer_auth_cmd = steering_authority
    if spas_owns_steering:
      steer_req_cmd = False
      steer_auth_cmd = 0
      cc_steer = CC.as_builder()
      cc_steer.latActive = False
      cc_steer = cc_steer.as_reader()

    if camera_scc:
      can_sends.extend(hyundaicanfd.create_steering_messages_camera_scc(
        self.frame, self.packer, self.CP, self.CAN, cc_steer, steer_req_cmd, apply_torque,
        CS, apply_angle, steer_auth_cmd, angle_control,
      ))
    else:
      can_sends.extend(hyundaicanfd.create_steering_messages(
        self.packer, self.CP, self.CAN, CC.enabled, steer_req_cmd, apply_torque,
        apply_angle, steer_auth_cmd, angle_control,
      ))

    if self.frame % 5 == 0 and lka_steering and not camera_scc:
      msg = hyundaicanfd.create_suppress_lfa(self.packer, self.CAN, CS.lfa_block_msg,
                                             self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG_ALT)
      if msg is not None:
        can_sends.append(msg)

    if self.frame % 5 == 0 and (not lka_steering or lka_steering_long or camera_scc):
      msg = hyundaicanfd.create_lfahda_cluster(self.packer, self.CAN, long_engaged if camera_scc else CC.enabled,
                                               CS=CS, lat_active=CC.latActive)
      if msg is not None:
        can_sends.append(msg)

    if spas_steer_msgs:
      can_sends.extend(spas_steer_msgs)

    reverse_hazard_1ea, reverse_hazard_spas2 = self.ev4_reverse_hazard.update(self.frame, CS)
    if reverse_hazard_spas2:
      can_sends.extend(reverse_hazard_spas2)

    if lka_steering and (self.CP.flags & HyundaiFlags.CANFD_ENABLE_BLINKERS) and not camera_scc:
      can_sends.extend(hyundaicanfd.create_spas_messages(self.packer, self.CAN, CC.leftBlinker, CC.rightBlinker))
    elif camera_scc and self.ev4_blinker_kick.safety_supported and not spas_steer_msgs and not reverse_hazard_spas2:
      can_sends.extend(self.ev4_blinker_kick.update(self.frame, CC, CS))

    if self.CP.openpilotLongitudinalControl:
      if camera_scc:
        _, _, left_lane_warning, right_lane_warning = process_hud_alert(CC.enabled, self.car_fingerprint, hud_control)
        can_sends.extend(hyundaicanfd.create_ccnc_messages(
          self.CP, self.packer, self.CAN, self.frame, CC, CS, hud_control,
          left_lane_warning, right_lane_warning, stopping, long_engaged=long_engaged,
          reverse_hazard=reverse_hazard_1ea,
        ))
      elif lka_steering:
        can_sends.extend(hyundaicanfd.create_adrv_messages(self.packer, self.CAN, self.frame, CP=self.CP))
      else:
        can_sends.extend(hyundaicanfd.create_fca_warning_light(self.packer, self.CAN, self.frame, CP=self.CP))

      if self.frame % 2 == 0:
        if camera_scc:
          decel_assist = (
            not long_engaged
            and bool(CC.enabled)
            and self.CP.pcmCruise
            and CC.actuators.longControlState != LongCtrlState.off
            and accel <= 0.0
            and not CS.out.gasPressed
            and not CS.out.brakePressed
            and not CS.out.regenBraking
          )
          msg, self.accel_value_last = hyundaicanfd.create_acc_control_scc2(
            self.packer, self.CAN, long_engaged, self.accel_value_last, accel, stopping,
            long_gas_override, set_speed_in_units, hud_control, CS, decel_assist=decel_assist,
          )
          if msg is not None:
            can_sends.append(msg)
          can_sends.extend(hyundaicanfd.create_tcs_messages(self.packer, self.CAN, CS))
        else:
          can_sends.append(hyundaicanfd.create_acc_control(
            self.packer, self.CAN, long_engaged, self.accel_last, accel, stopping,
            long_gas_override, set_speed_in_units, hud_control,
          ))
        self.accel_last = accel
    else:
      if (self.frame - self.last_button_frame) * DT_CTRL > 0.25:
        if CC.cruiseControl.cancel:
          if self.CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS:
            msg = hyundaicanfd.create_acc_cancel(self.packer, self.CP, self.CAN, CS.cruise_info, raw_dat=CS.cruise_info_raw)
            if msg is not None:
              can_sends.append(msg)
            self.last_button_frame = self.frame
          elif self.cancel_counter > CANCEL_BUTTON_DELAY_FRAMES:
            for _ in range(20):
              can_sends.append(hyundaicanfd.create_buttons(self.packer, self.CP, self.CAN, CS.buttons_counter + 1, Buttons.CANCEL))
            self.last_button_frame = self.frame
        elif CC.cruiseControl.resume:
          if not (self.CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS):
            for _ in range(20):
              can_sends.append(hyundaicanfd.create_buttons(self.packer, self.CP, self.CAN, CS.buttons_counter + 1, Buttons.RES_ACCEL))
            self.last_button_frame = self.frame

    can_sends.extend(self._ev4_park_dtc_clear_msgs(CC, CS))
    can_sends.extend(self._ev4_park_bms_uds_msgs(CC, CS))
    return can_sends

  def _ev4_park_dtc_clear_msgs(self, CC, CS) -> list[CanData]:
    """Clear EV4 FR_CMR (0x7C4 bus 0) & ADAS_DRV (0x730 bus 2) steering-mismatch DTCs once parked.

    Strictly gated in BOTH software (P gear, standstill, !enabled, !latActive, only after latActive
    was used) AND Panda hardware safety (!vehicle_moving, !cruise_engaged_prev, exact 3 UDS payloads).
    """
    if not self.ev4_park_dtc_clear_enabled:
      return []
    if CC.latActive:
      self.ev4_park_dtc_dirty = True
      self.ev4_park_dtc_start_frame = None
      return []
    parked = (
      CS.out.gearShifter == structs.CarState.GearShifter.park
      and CS.out.standstill
      and not CC.enabled
      and not CC.latActive
    )
    if not parked:
      self.ev4_park_dtc_start_frame = None
      return []
    if not self.ev4_park_dtc_dirty:
      return []
    if self.ev4_park_dtc_start_frame is None:
      self.ev4_park_dtc_start_frame = self.frame
    elapsed = self.frame - self.ev4_park_dtc_start_frame
    schedule = (
      (5, b"\x04\x14\xFF\xFF\xFF\x00\x00\x00"),   # +50 ms: ClearDTC (Default session)
      (11, b"\x02\x10\x03\x00\x00\x00\x00\x00"),  # +110 ms: Extended diagnostic session
      (16, b"\x04\x14\xFF\xFF\xFF\x00\x00\x00"),  # +160 ms: ClearDTC (Extended session)
      (21, b"\x02\x10\x01\x00\x00\x00\x00\x00"),  # +210 ms: Return to Default session
    )
    msgs: list[CanData] = []
    for step_frame, payload in schedule:
      if elapsed == step_frame:
        msgs.append(CanData(0x7C4, payload, self.CAN.ECAN))
        msgs.append(CanData(0x730, payload, self.CAN.CAM))
        if step_frame == schedule[-1][0]:
          self.ev4_park_dtc_dirty = False
          self.ev4_park_dtc_start_frame = None
        break
    return msgs

  def _ev4_park_bms_uds_msgs(self, CC, CS) -> list[CanData]:
    """Strictly parked, disengaged, read-only EV4 BMS UDS (0x7E4 bus 1 -> bus 0 fallback) sweep for SOH & lifetime stats."""
    if not self.ev4_bms_uds_enabled:
      return []
    batt = getattr(CS, "_ev4_batt", None)
    if batt is None:
      return []
    parked = (
      CS.out.gearShifter == structs.CarState.GearShifter.park
      and CS.out.standstill
      and not CC.enabled
      and not CC.latActive
      and self.ev4_park_dtc_start_frame is None
    )
    if not parked:
      self._ev4_bms_uds_park_frames = 0
      self._ev4_bms_uds_sent_frame = None
      return []

    # Probe Bus 1 (ACAN, where EV4 BMS 0x235 & UDS 0x7D0/0x7D8 live) first, then fall back to Bus 0 (ECAN).
    # If a previous verified bus already replied, stick to that single bus.
    known_bus = getattr(batt, "uds_bus", None)
    acan = getattr(self.CAN, "ACAN", 1)
    ecan = getattr(self.CAN, "ECAN", 0)
    probe_buses = (int(known_bus),) if known_bus in (0, 1) else (acan, ecan)
    bus_idx = int(getattr(self, "_ev4_bms_uds_bus_idx", 0))

    # Skip automatic boot sweep ONLY after BOTH Bus 0 and Bus 1 already confirmed CGW isolation (no_reply + bus1_tried);
    # manual web UI refresh (/api/battery/uds_refresh) sets _ev4_bms_uds_req_wall > 0 and still runs on demand.
    if (not self._ev4_bms_uds_done and self._ev4_bms_uds_idx == 0 and bus_idx == 0
        and self._ev4_bms_uds_sent_frame is None
        and self._ev4_bms_uds_req_wall == 0.0
        and getattr(batt, "uds_status", "pending") == "no_reply"
        and bool(getattr(batt, "uds_bus1_tried", False))):
      self._ev4_bms_uds_done = True

    self._ev4_bms_uds_park_frames += 1

    # Always answer ISO-TP Flow Control promptly on the exact bus where 0x7EC First Frame arrived
    cur_bus = probe_buses[min(bus_idx, len(probe_buses) - 1)]
    if hasattr(batt, "pop_pending_fc_bus"):
      fc_bus = batt.pop_pending_fc_bus(default_bus=cur_bus)
      if fc_bus is not None:
        return [CanData(EV4_BMS_UDS_TX_ADDR, EV4_BMS_UDS_FC_FRAME, fc_bus)]
    elif batt.pop_pending_fc():
      return [CanData(EV4_BMS_UDS_TX_ADDR, EV4_BMS_UDS_FC_FRAME, cur_bus)]

    # Check on-demand web UI refresh trigger once per second while parked
    if self._ev4_bms_uds_done and (self.frame % 100 == 0):
      req_w = read_ev4_bms_uds_refresh_req()
      if req_w > self._ev4_bms_uds_req_wall + 0.5:
        self._ev4_bms_uds_req_wall = req_w
        self._ev4_bms_uds_done = False
        self._ev4_bms_uds_idx = 0
        self._ev4_bms_uds_bus_idx = 0
        self._ev4_bms_uds_sent_frame = None
        self._ev4_bms_uds_got_any = False
        self._ev4_bms_uds_last_rx_mono = float(getattr(batt, "_uds_last_did_rx_mono", 0.0) or 0.0)

    if self._ev4_bms_uds_done:
      return []

    # Wait 1.5s parked after IG-ON so EV4 BMS is awake before starting the read-only sweep
    if self._ev4_bms_uds_park_frames < 150:
      return []

    # If a request is in flight, wait until full reply/NRC arrives (+30ms) or 350ms timeout
    if self._ev4_bms_uds_sent_frame is not None:
      rx_mono = float(getattr(batt, "_uds_last_did_rx_mono", 0.0) or 0.0)
      got_reply = rx_mono > self._ev4_bms_uds_last_rx_mono
      elapsed = self.frame - self._ev4_bms_uds_sent_frame
      if got_reply:
        if int(getattr(batt, "_uds_last_rx_did", 0) or 0) > 0:
          self._ev4_bms_uds_got_any = True
        if elapsed < 3:
          return []
      elif elapsed < 35:
        return []
      self._ev4_bms_uds_last_rx_mono = rx_mono
      self._ev4_bms_uds_idx += 1
      self._ev4_bms_uds_sent_frame = None

    # After finishing one bus sweep: if nothing replied and another probe bus remains, try the fallback bus
    if self._ev4_bms_uds_idx >= len(EV4_BMS_UDS_DIDS):
      if not self._ev4_bms_uds_got_any and (bus_idx + 1) < len(probe_buses):
        self._ev4_bms_uds_bus_idx = bus_idx + 1
        self._ev4_bms_uds_idx = 0
        cur_bus = probe_buses[self._ev4_bms_uds_bus_idx]
      else:
        self._ev4_bms_uds_done = True
        if not self._ev4_bms_uds_got_any:
          batt.mark_uds_no_reply(bus1_tried=(acan in probe_buses))
        return []

    did = EV4_BMS_UDS_DIDS[self._ev4_bms_uds_idx]
    self._ev4_bms_uds_last_rx_mono = float(getattr(batt, "_uds_last_did_rx_mono", 0.0) or 0.0)
    self._ev4_bms_uds_sent_frame = self.frame
    return [CanData(EV4_BMS_UDS_TX_ADDR, build_bms_uds_read_frame(did), cur_bus)]

  def get_stock_cam_accel(self, apply_accel, stock_accel, scc11):
    stock_cam = scc11["Navi_SCC_Camera_Act"] == 2 and scc11["Navi_SCC_Camera_Status"] == 2
    if stock_cam:
      self.stock_accel_weight += DT_CTRL / 3.
    else:
      self.stock_accel_weight -= DT_CTRL / 3.
    self.stock_accel_weight = float(np.clip(self.stock_accel_weight, 0., 1.))
    accel = stock_accel * self.stock_accel_weight + apply_accel * (1. - self.stock_accel_weight)
    return min(accel, apply_accel), stock_cam
