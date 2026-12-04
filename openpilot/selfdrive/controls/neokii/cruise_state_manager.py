from typing import Any
from opendbc.car.structs import car
from openpilot.common.constants import CV
from openpilot.common.numpy_fast import clip
from openpilot.common.params import Params
from openpilot.selfdrive.car.cruise import V_CRUISE_ENABLE_MIN, V_CRUISE_MAX
from openpilot.selfdrive.controls.neokii.navi_controller import SpeedLimiter
from openpilot.selfdrive.controls.ntune import ntune_scc_get

V_CRUISE_MIN_CRUISE_STATE = 10

V_CRUISE_DELTA_MI = 5 * CV.MPH_TO_KPH
V_CRUISE_DELTA_KM = 10
V_CRUISE_STEP_MIN = 1
V_CRUISE_STEP_MAX = 10
ButtonType = car.CarState.ButtonEvent.Type


def get_cruise_button_config() -> tuple[int, int, int, int]:
  try:
    short_raw = int(round(float(ntune_scc_get('cruiseStepShort'))))
    long_raw = int(round(float(ntune_scc_get('cruiseStepLong'))))
    long_sec = float(ntune_scc_get('cruiseLongPressSec'))
  except Exception:
    short_raw, long_raw, long_sec = 1, 10, 0.35

  short_step = max(V_CRUISE_STEP_MIN, min(V_CRUISE_STEP_MAX, short_raw))
  long_step = max(V_CRUISE_STEP_MIN, min(V_CRUISE_STEP_MAX, long_raw))
  long_ticks = max(20, min(70, int(round(long_sec / 0.01))))
  repeat_ticks = max(18, int(round(long_ticks * 0.65)))
  return short_step, long_step, long_ticks, repeat_ticks


def apply_cruise_speed_step(v_cruise_kph: float, is_accel: bool, step_kph: int, is_metric: bool) -> float:
  delta = float(step_kph) if is_metric else float(step_kph) * CV.MPH_TO_KPH
  if step_kph not in (5, 10):
    return (v_cruise_kph + delta) if is_accel else (v_cruise_kph - delta)
  if is_accel:
    rem = v_cruise_kph % delta
    inc = delta - rem
    if inc < 1e-3 or rem < 1e-3:
      inc = delta
    return v_cruise_kph + inc
  rem = (-v_cruise_kph) % delta
  dec = delta - rem
  if dec < 1e-3 or rem < 1e-3:
    dec = delta
  return v_cruise_kph - dec


def _get_mad_convenience_config() -> tuple[bool, bool]:
  try:
    auto_engage = bool(float(ntune_scc_get('madAutoEngage')) >= 0.5)
    auto_gas_tok = bool(float(ntune_scc_get('madAutoGasTok')) >= 0.5)
    return auto_engage, auto_gas_tok
  except Exception:
    return False, False


def is_radar_disabler(CP):
  return bool(CP.openpilotLongitudinalControl and CP.sccBus == 0)


def create_button_event(cur_but: int, prev_but: int, buttons_dict: dict[int, Any],
                        unpressed: int = 0) -> Any:
  if cur_but != unpressed:
    be = car.CarState.ButtonEvent(pressed=True)
    but = cur_but
  else:
    be = car.CarState.ButtonEvent(pressed=False)
    but = prev_but
  be.type = buttons_dict.get(but, ButtonType.unknown)
  return be


class CruiseStateManager:
  __instance = None

  @classmethod
  def __getInstance(cls):
    return cls.__instance

  @classmethod
  def instance(cls):
    cls.__instance = cls()
    cls.instance = cls.__getInstance
    return cls.__instance

  def __init__(self):
    self.params = Params()

    self.available = False
    self.enabled = False
    self.speed = V_CRUISE_ENABLE_MIN * CV.KPH_TO_MS
    gap = self.params.get('SccGapAdjust')
    self.leadDistanceBars = int(gap) if gap is not None else 4
    if self.leadDistanceBars < 1 or self.leadDistanceBars > 4:
      self.leadDistanceBars = 4

    self.prev_speed = 0
    self.prev_main_buttons = 0
    self.prev_cruise_button = 0
    self.button_events = None

    self.prev_btn = ButtonType.unknown
    self.btn_count = 0
    self.btn_long_pressed = False
    self.is_cruise_enabled = False

    self.prev_brake_pressed = False
    self._auto_engage_armed = True
    self._gas_press_ticks = 0

    self.is_metric = self.params.get_bool('IsMetric')
    self.cruise_state_control = self.params.get_bool('CruiseStateControl')

  def is_resume_spam_allowed(self, CP):
    if is_radar_disabler(CP):
      return False
    return not self.cruise_state_control

  def is_set_speed_spam_allowed(self, CP):
    return self.is_resume_spam_allowed(CP)

  def update(self, CS, main_buttons, cruise_buttons, buttons_dict, available=-1, cruise_state_control=True,
             lfa_toggle=False, separate_lfa_button=False):
    auto_engage_opt, auto_gas_tok_opt = _get_mad_convenience_config()
    main_pressed = (main_buttons[-1] != self.prev_main_buttons and bool(main_buttons[-1]))
    if CS.gearShifter in (car.CarState.GearShifter.park, car.CarState.GearShifter.reverse):
      self.available = False
      self.enabled = False
      self._auto_engage_armed = True
      self._gas_press_ticks = 0
    elif available >= 0:
      self.available = bool(available)
    elif separate_lfa_button:
      if lfa_toggle:
        self.available = not self.available
        self._auto_engage_armed = False
        if not self.available:
          self.enabled = False
      elif main_pressed:
        self._auto_engage_armed = False
        if self.enabled:
          self.enabled = False
        else:
          self.available = True
          if not CS.brakePressed:
            self.enabled = True
            v_cruise_kph = clip(
              round(CS.vEgoCluster * CV.MS_TO_KPH, 1),
              V_CRUISE_ENABLE_MIN if CS.vEgoCluster < 0.1 else V_CRUISE_MIN_CRUISE_STATE,
              V_CRUISE_MAX,
            )
            self.speed = v_cruise_kph * CV.KPH_TO_MS
      elif CS.gearShifter == car.CarState.GearShifter.drive and self._auto_engage_armed and not self.available:
        if auto_engage_opt:
          self.available = True
          self._auto_engage_armed = False
    elif main_pressed or lfa_toggle:
      self.available = not self.available

    self.prev_main_buttons = main_buttons[-1]

    cruise_button = cruise_buttons[-1]
    if cruise_button != self.prev_cruise_button:
      self.button_events = [create_button_event(cruise_button, self.prev_cruise_button, buttons_dict)]
      if cruise_button != 0 and self.prev_cruise_button != 0:
        self.button_events.append(create_button_event(0, self.prev_cruise_button, buttons_dict))
        self.prev_cruise_button = 0
      else:
        self.prev_cruise_button = cruise_button

    button = self.update_buttons()
    if button != ButtonType.unknown:
      self.update_cruise_state(CS, int(round(self.speed * CV.MS_TO_KPH)), button)

    if CS.gasPressed:
      self._gas_press_ticks += 1
    elif self._gas_press_ticks > 0:
      was_tok = 1 <= self._gas_press_ticks <= 40
      self._gas_press_ticks = 0
      if (was_tok and auto_gas_tok_opt and self.available and not self.enabled
          and not CS.brakePressed and CS.gearShifter == car.CarState.GearShifter.drive
          and (CS.vEgoCluster * CV.MS_TO_KPH) >= 15.0):
        self.enabled = True
        v_cruise_kph = clip(round(CS.vEgoCluster * CV.MS_TO_KPH, 1), V_CRUISE_ENABLE_MIN, V_CRUISE_MAX)
        self.speed = v_cruise_kph * CV.KPH_TO_MS

    if not self.available:
      self.enabled = False

    if self.prev_brake_pressed != CS.brakePressed and CS.brakePressed:
      self.enabled = False
    self.prev_brake_pressed = CS.brakePressed

    CS.cruiseState.available = self.available

    if cruise_state_control:
      CS.cruiseState.enabled = self.enabled
      CS.cruiseState.standstill = False
      CS.cruiseState.speed = self.speed
      CS.cruiseState.speedCluster = self.speed
      CS.cruiseState.leadDistanceBars = self.leadDistanceBars

  def update_buttons(self):
    if self.button_events is None:
      return ButtonType.unknown

    btn = ButtonType.unknown

    if self.btn_count > 0:
      self.btn_count += 1

    for b in self.button_events:
      if b.pressed and self.btn_count == 0 and b.type in (
        ButtonType.accelCruise,
        ButtonType.decelCruise,
        ButtonType.gapAdjustCruise,
        ButtonType.cancel,
      ):
        self.btn_count = 1
        self.prev_btn = b.type
      elif not b.pressed and self.btn_count > 0:
        if not self.btn_long_pressed:
          btn = b.type
        self.btn_long_pressed = False
        self.btn_count = 0

    _, _, long_ticks, repeat_ticks = get_cruise_button_config()
    if self.prev_btn in (ButtonType.accelCruise, ButtonType.decelCruise):
      threshold = repeat_ticks if self.btn_long_pressed else long_ticks
    else:
      threshold = max(50, long_ticks)

    if self.btn_count > threshold:
      self.btn_long_pressed = True
      btn = self.prev_btn
      self.btn_count = 1

    return btn

  def update_cruise_state(self, CS, v_cruise_kph, btn):
    if self.enabled:
      if btn in (ButtonType.accelCruise, ButtonType.decelCruise):
        short_step, long_step, _, _ = get_cruise_button_config()
        step = long_step if self.btn_long_pressed else short_step
        v_cruise_kph = apply_cruise_speed_step(v_cruise_kph, btn == ButtonType.accelCruise, step, self.is_metric)
    else:
      if not self.btn_long_pressed:
        if btn == ButtonType.decelCruise and not self.enabled:
          self.enabled = True
          v_cruise_kph = CS.vEgoCluster * CV.MS_TO_KPH
          if CS.vEgoCluster < 0.1:
            v_cruise_kph = clip(round(v_cruise_kph, 1), V_CRUISE_ENABLE_MIN, V_CRUISE_MAX)
          else:
            v_cruise_kph = clip(round(v_cruise_kph, 1), V_CRUISE_MIN_CRUISE_STATE, V_CRUISE_MAX)
        elif btn == ButtonType.accelCruise and not self.enabled:
          self.enabled = True
          v_cruise_kph = clip(round(self.speed * CV.MS_TO_KPH, 1), V_CRUISE_ENABLE_MIN, V_CRUISE_MAX)
          v_cruise_kph = clip(v_cruise_kph, round(CS.vEgoCluster * CV.MS_TO_KPH, 1), V_CRUISE_MAX)
          road_limit_speed = SpeedLimiter.instance().get_road_limit_speed()
          if V_CRUISE_ENABLE_MIN < road_limit_speed < V_CRUISE_MAX:
            v_cruise_kph = max(v_cruise_kph, road_limit_speed)

    if btn == ButtonType.gapAdjustCruise:
      if not self.btn_long_pressed:
        self.leadDistanceBars -= 1
        if self.leadDistanceBars < 1:
          self.leadDistanceBars = 4
        self.params.put("SccGapAdjust", str(self.leadDistanceBars))
      else:
        # In openpilot 0.11.3 Autospeed is always active; long-press cycles LongitudinalPersonality (0, 1, 2)
        cur_p = self.params.get("LongitudinalPersonality")
        next_p = ((int(cur_p) if cur_p is not None else 1) - 1) % 3
        self.params.put("LongitudinalPersonality", int(next_p))

    if btn == ButtonType.cancel:
      self.enabled = False
      if self.btn_long_pressed:
        self.available = False
        self._auto_engage_armed = False

    v_cruise_kph = clip(round(v_cruise_kph, 1), V_CRUISE_MIN_CRUISE_STATE, V_CRUISE_MAX)
    self.speed = v_cruise_kph * CV.KPH_TO_MS
