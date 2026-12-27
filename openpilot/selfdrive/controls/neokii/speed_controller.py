import random
import time

from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.hyundai.values import Buttons
from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.common.numpy_fast import clip
from openpilot.common.params import Params
from openpilot.selfdrive.car.cruise import (
  V_CRUISE_ENABLE_MIN,
  V_CRUISE_INITIAL,
  V_CRUISE_MAX,
  V_CRUISE_MIN,
  V_CRUISE_UNSET,
)
from openpilot.selfdrive.controls.neokii.cruise_state_manager import (
  V_CRUISE_MIN_CRUISE_STATE,
  CruiseStateManager,
  apply_cruise_speed_step,
  get_cruise_button_config,
)
from openpilot.selfdrive.controls.neokii.curve_speed import NO_LIMIT_KPH, VisionCurveSpeed, curve_speed
from openpilot.selfdrive.controls.neokii.navi_controller import SpeedLimiter, read_navi_nda_status_shm
from openpilot.selfdrive.controls.ntune import ntune_scc_get

try:
  from openpilot.selfdrive.controls.neokii.ev4_adas_navi import read_ev4_adas_navi_shm
except Exception:
  def read_ev4_adas_navi_shm(*_args, **_kwargs):
    return None

try:
  from opendbc.car.hyundai.spas import read_ev4_atc_status_shm
except Exception:
  def read_ev4_atc_status_shm(*_args, **_kwargs):
    return None

SYNC_MARGIN = 3.
CREEP_SPEED = 2.3

EventName = log.OnroadEvent.EventName
ButtonType = car.CarState.ButtonEvent.Type


class SpeedController:
  def __init__(self, CP, CI):
    self.CP = CP
    self.CI = CI

    self.long_control = CP.openpilotLongitudinalControl

    self.params = Params()
    self.read_param()

    self.target_speed = 0.
    self.wait_timer = 0
    self.alive_timer = 0
    self.btn = Buttons.NONE

    self.alive_index = 0
    self.wait_index = 0
    self.alive_count = 0

    if hasattr(CI, 'get_params_adjust_set_speed'):
      self.wait_count_list, self.alive_count_list = CI.get_params_adjust_set_speed(CP)
    else:
      self.wait_count_list, self.alive_count_list = [16], [20]
    self.wait_count_list = list(self.wait_count_list)
    self.alive_count_list = list(self.alive_count_list)
    random.shuffle(self.wait_count_list)
    random.shuffle(self.alive_count_list)

    self.slowing_down = False
    self.slowing_down_alert = False
    self.slowing_down_sound_alert = False
    self.active_cam = False

    self.max_speed_clu = 0.
    self.overtake_boost_kph = 0.0
    self.gap_seek_offset_kph = 0.0
    self.curve_speed_ms = 255.
    self.vision_curve_speed = VisionCurveSpeed()
    self._last_curve_model_time = None
    self._last_curve_result = None

    self.cruise_speed_kph = float(V_CRUISE_UNSET)
    self.real_set_speed_kph = float(V_CRUISE_UNSET)

    self.prev_cruise_enabled = False

    self.prev_button = ButtonType.unknown
    self.button_count = 0
    self.long_pressed = False

    self.limited_lead = False

    self.v_cruise_kph = V_CRUISE_UNSET
    self.v_cruise_cluster_kph = V_CRUISE_UNSET
    self.v_cruise_kph_last = 0
    self._last_navi_param_mono = 0.0

  def kph_to_clu(self, kph):
    return int(kph * CV.KPH_TO_MS * self.speed_conv_to_clu)

  def get_alive_count(self):
    count = self.alive_count_list[self.alive_index]
    self.alive_index = (self.alive_index + 1) % len(self.alive_count_list)
    return count

  def get_wait_count(self):
    count = self.wait_count_list[self.wait_index]
    self.wait_index = (self.wait_index + 1) % len(self.wait_count_list)
    return count

  def read_param(self):
    self.slow_on_curves = True
    self.use_navi_speed_control = self.params.get_bool('UseExternalNaviRoutes')
    self.sync_set_speed_while_gas_pressed = self.params.get_bool('SyncSetSpeedWhileGas')
    self.is_metric = self.params.get_bool('IsMetric')
    init_kph = self.params.get("InitialCruiseSpeedKph")
    self.initial_cruise_speed_kph = int(init_kph) if init_kph is not None else V_CRUISE_INITIAL

    self.speed_conv_to_ms = CV.KPH_TO_MS if self.is_metric else CV.MPH_TO_MS
    self.speed_conv_to_clu = CV.MS_TO_KPH if self.is_metric else CV.MS_TO_MPH
    self.min_set_speed_stock = 30
    self.min_set_speed_clu = self.kph_to_clu(V_CRUISE_MIN) if CruiseStateManager.instance().is_cruise_enabled else self.kph_to_clu(self.min_set_speed_stock)
    self.max_set_speed_clu = self.kph_to_clu(V_CRUISE_MAX)

  def reset(self):
    self.wait_timer = 0
    self.alive_timer = 0
    self.btn = Buttons.NONE
    self.target_speed = 0.

    self.max_speed_clu = 0.
    self.overtake_boost_kph = 0.0
    self.gap_seek_offset_kph = 0.0
    self.curve_speed_ms = 255.
    self.vision_curve_speed = VisionCurveSpeed()
    self._last_curve_model_time = None
    self._last_curve_result = None

    self.slowing_down = False
    self.slowing_down_alert = False
    self.slowing_down_sound_alert = False
    self.cruise_speed_kph = float(V_CRUISE_UNSET)

  def should_play_slowing_down(self, CS):
    if CS.cruiseState.enabled and self.slowing_down_sound_alert:
      self.slowing_down_sound_alert = False
      return True
    return False

  def _cal_max_speed(self, CS, sm, clu_speed, v_cruise_kph):
    now_m = time.monotonic()
    if (now_m - self._last_navi_param_mono) >= 1.0:
      self._last_navi_param_mono = now_m
      try:
        self.use_navi_speed_control = self.params.get_bool('UseExternalNaviRoutes')
      except Exception:
        pass
    if self.use_navi_speed_control:
      apply_limit_speed, road_limit_speed, left_dist, first_started, cam_type, _ = \
        SpeedLimiter.instance().get_max_speed(clu_speed, self.is_metric)
    else:
      SpeedLimiter.instance().reset_decel()
      apply_limit_speed, road_limit_speed, left_dist, first_started, cam_type = 0, 0, 0, False, 0

    curv_limit = 0
    self._cal_curve_speed(sm, CS)
    min_curve_ms = float(ntune_scc_get('curveMinSpeedKph')) * CV.KPH_TO_MS
    eff_curve_ms = self.curve_speed_ms
    shm = read_ev4_adas_navi_shm() if self.slow_on_curves else None
    if self.slow_on_curves and float(ntune_scc_get('ev4AdasisCurveDecel')) >= 0.5:
      adasis = shm.get("adasis") if isinstance(shm, dict) else None
      if isinstance(adasis, dict) and adasis.get("available"):
        adasis_crv_kph = float(adasis.get("curve_preview_kph") or 0.0)
        if 10.0 <= adasis_crv_kph < 200.0:
          adasis_crv_ms = max(min_curve_ms, adasis_crv_kph * CV.KPH_TO_MS)
          if adasis_crv_ms < eff_curve_ms:
            eff_curve_ms = adasis_crv_ms
    if self.slow_on_curves and self.use_navi_speed_control:
      nda_shm = read_navi_nda_status_shm(max_age_s=3.5)
      route_crv = nda_shm.get("route_curve") if isinstance(nda_shm, dict) else None
      if isinstance(route_crv, dict) and bool(route_crv.get("active", False)):
        route_crv_kph = float(route_crv.get("target_speed_kph") or 0.0)
        if 15.0 <= route_crv_kph < 200.0:
          route_crv_ms = max(min_curve_ms, route_crv_kph * CV.KPH_TO_MS)
          if route_crv_ms < eff_curve_ms:
            eff_curve_ms = route_crv_ms
    if self.slow_on_curves and eff_curve_ms < 250.0 and float(ntune_scc_get('ev4SlipCurveGuard')) >= 0.5:
      chassis = shm.get("chassis") if isinstance(shm, dict) else None
      if isinstance(chassis, dict) and bool(chassis.get("slip_active", False)):
        eff_curve_ms = max(min_curve_ms, eff_curve_ms * 0.85)
    atc_decel_active = False
    atc_shm = read_ev4_atc_status_shm(max_age_s=1.5)
    if self.slow_on_curves:
      if isinstance(atc_shm, dict) and (int(atc_shm.get("mode", 0) or 0) >= 2 or str(atc_shm.get("phase") or "") == "turn"):
        atc_tgt_kph = float(atc_shm.get("target_speed_kph") or 0.0)
        if 15.0 <= atc_tgt_kph < 150.0:
          atc_tgt_ms = atc_tgt_kph * CV.KPH_TO_MS
          if atc_tgt_ms < eff_curve_ms:
            eff_curve_ms = atc_tgt_ms
            atc_decel_active = True
    eff_min_curve_ms = (15.0 * CV.KPH_TO_MS) if atc_decel_active else min_curve_ms
    if self.slow_on_curves and eff_min_curve_ms <= eff_curve_ms < 250.0:
      max_speed_clu = min(v_cruise_kph * CV.KPH_TO_MS, eff_curve_ms) * self.speed_conv_to_clu
      curv_limit = int(max_speed_clu)
    else:
      max_speed_clu = self.kph_to_clu(v_cruise_kph)

    self.active_cam = road_limit_speed > 0 and left_dist > 0

    if apply_limit_speed >= self.kph_to_clu(10):
      if first_started:
        self.max_speed_clu = clu_speed

      max_speed_clu = min(max_speed_clu, apply_limit_speed)

      if clu_speed > apply_limit_speed:
        if not self.slowing_down_alert and not self.slowing_down:
          self.slowing_down_sound_alert = True
          self.slowing_down = True
        self.slowing_down_alert = True
      else:
        self.slowing_down_alert = False
    else:
      self.slowing_down_alert = False
      self.slowing_down = False

    lead_speed = self._get_long_lead_speed(clu_speed, sm)
    lead_floor_clu = max(self.min_set_speed_clu, self.kph_to_clu(self.min_set_speed_stock))
    if lead_speed >= lead_floor_clu:
      if lead_speed < max_speed_clu:
        max_speed_clu = lead_speed
        if not self.limited_lead:
          self.max_speed_clu = max(lead_floor_clu, clu_speed + 3.)
          self.limited_lead = True
    else:
      self.limited_lead = False

    # Smart Overtake v2/v3 temporary passing boost (+autoOvertakeBoostKph, strictly 0 on cams/sections/curves/leads)
    # and Active Gap-Seeking speed alignment (-8..+7 km/h; advance strictly blocked on cams/sections/curves/leads).
    raw_boost_kph = float(atc_shm.get("overtake_boost_kph") or 0.0) if isinstance(atc_shm, dict) else 0.0
    raw_gap_kph = float(atc_shm.get("gap_seek_offset_kph") or 0.0) if isinstance(atc_shm, dict) else 0.0
    accel_env_safe = bool(
      not self.active_cam
      and apply_limit_speed < self.kph_to_clu(10)
      and curv_limit == 0
      and not self.limited_lead
      and v_cruise_kph < V_CRUISE_UNSET
    )
    if 0.5 <= raw_boost_kph <= 20.0 and accel_env_safe:
      self.overtake_boost_kph = raw_boost_kph
      self.gap_seek_offset_kph = 0.0
      boosted_clu = min(self.max_set_speed_clu, self.kph_to_clu(v_cruise_kph + raw_boost_kph))
      if boosted_clu > max_speed_clu:
        max_speed_clu = boosted_clu
    else:
      self.overtake_boost_kph = 0.0
      if 0.5 <= raw_gap_kph <= 7.0 and accel_env_safe:
        self.gap_seek_offset_kph = raw_gap_kph
        adv_clu = min(self.max_set_speed_clu, self.kph_to_clu(v_cruise_kph + raw_gap_kph))
        if adv_clu > max_speed_clu:
          max_speed_clu = adv_clu
      elif -8.0 <= raw_gap_kph <= -0.5 and v_cruise_kph < V_CRUISE_UNSET and (v_cruise_kph + raw_gap_kph) >= 45.0:
        self.gap_seek_offset_kph = raw_gap_kph
        yield_clu = max(self.kph_to_clu(45.0), self.kph_to_clu(v_cruise_kph + raw_gap_kph))
        if yield_clu < max_speed_clu:
          max_speed_clu = yield_clu
      else:
        self.gap_seek_offset_kph = 0.0

    self._update_max_speed(
      int(round(max_speed_clu)),
      curv_limit != 0 and curv_limit == int(max_speed_clu),
      boost_active=(self.overtake_boost_kph > 0.0),
      gap_seek_active=(abs(self.gap_seek_offset_kph) >= 0.5),
    )
    return max_speed_clu

  def get_lead(self, sm):
    radar = sm['radarState']
    if radar.leadOne.present:
      return radar.leadOne
    return None

  def _get_long_lead_speed(self, clu11_speed, sm):
    if self.long_control:
      lead = self.get_lead(sm)
      if lead is not None:
        d = lead.dRel - 5.
        if 0. < d < -lead.vRel * 11. * 2. and lead.vRel < -1.:
          t = d / lead.vRel
          accel = -(lead.vRel / t) * self.speed_conv_to_clu * 1.2
          if accel < 0.:
            target_speed = clu11_speed + accel
            lead_floor_clu = max(self.min_set_speed_clu, self.kph_to_clu(self.min_set_speed_stock))
            return max(target_speed, lead_floor_clu)
    return 0

  def _cal_curve_speed(self, sm, CS):
    factor = float(ntune_scc_get('curveSpeedFactor'))
    min_kph = float(ntune_scc_get('curveMinSpeedKph'))
    if not self.slow_on_curves or factor <= 0.05:
      self.vision_curve_speed = VisionCurveSpeed()
      self._last_curve_model_time = None
      self._last_curve_result = None
      self.curve_speed_ms = 255.0
      return

    model_ok = bool(sm.alive.get('modelV2', False) and sm.valid.get('modelV2', False))
    if model_ok:
      model_time = sm.logMonoTime['modelV2']
      if sm.updated.get('modelV2', False) or model_time != self._last_curve_model_time or self._last_curve_result is None:
        self._last_curve_result = curve_speed(
          sm['modelV2'],
          CS.vEgo,
          sensitivity=factor,
          lower_limit_kph=min_kph,
          speed_ratio=CS.exState.vCluRatio,
          a_ego=CS.aEgo,
        )
        self._last_curve_model_time = model_time
      res = self._last_curve_result
    else:
      model_time = None
      self._last_curve_model_time = None
      self._last_curve_result = None
      res = None

    limit_kph = abs(self.vision_curve_speed.update(res, time.monotonic(), model_time=model_time))
    if limit_kph < NO_LIMIT_KPH - 0.5:
      self.curve_speed_ms = float(max(limit_kph, min_kph) * CV.KPH_TO_MS)
    else:
      self.curve_speed_ms = 255.0

  def _cal_target_speed(self, CS, clu_speed, v_cruise_kph, cruise_btn_pressed):
    override_speed = -1

    if not self.long_control:
      if CS.gasPressed and self.sync_set_speed_while_gas_pressed and not cruise_btn_pressed:
        if clu_speed + SYNC_MARGIN > self.kph_to_clu(v_cruise_kph):
          set_speed = clip(clu_speed + SYNC_MARGIN, self.min_set_speed_stock, self.max_set_speed_clu)
          v_cruise_kph = int(round(set_speed * self.speed_conv_to_ms * CV.MS_TO_KPH))
          override_speed = v_cruise_kph

      self.target_speed = self.kph_to_clu(v_cruise_kph)
      if self.max_speed_clu > self.min_set_speed_stock:
        self.target_speed = clip(self.target_speed, self.min_set_speed_stock, self.max_speed_clu)

    elif CS.cruiseState.enabled:
      if CS.gasPressed and self.sync_set_speed_while_gas_pressed and not cruise_btn_pressed:
        if clu_speed + SYNC_MARGIN > self.kph_to_clu(v_cruise_kph):
          set_speed = clip(clu_speed + SYNC_MARGIN, self.min_set_speed_clu, self.max_set_speed_clu)
          self.target_speed = set_speed
          CruiseStateManager.instance().speed = set_speed * self.speed_conv_to_ms

    return override_speed

  def _update_max_speed(self, max_speed, limited_curv, boost_active=False, gap_seek_active=False):
    if not self.long_control or self.max_speed_clu <= 0:
      self.max_speed_clu = max_speed
    else:
      error = max_speed - self.max_speed_clu
      if limited_curv and error < 0:
        kp = 0.05
      elif boost_active and error > 0:
        kp = 0.08
      elif gap_seek_active:
        kp = 0.06
      elif limited_curv:
        kp = 0.015
      elif error > 0:
        kp = 0.03
      else:
        kp = 0.01
      self.max_speed_clu = self.max_speed_clu + error * kp

  def _get_button(self, current_set_speed):
    if self.target_speed < self.min_set_speed_stock:
      return Buttons.NONE
    error = self.target_speed - current_set_speed
    if abs(error) < 0.9:
      return Buttons.NONE
    return Buttons.RES_ACCEL if error > 0 else Buttons.SET_DECEL

  def _initialize_v_cruise(self, CS):
    initial = self.initial_cruise_speed_kph
    if any(b.type in (ButtonType.accelCruise, ButtonType.resumeCruise) for b in CS.buttonEvents) and self.v_cruise_kph_last < 250:
      self.v_cruise_kph = self.v_cruise_kph_last
    else:
      self.v_cruise_kph = int(round(clip(max(CS.vEgo * CV.MS_TO_KPH, initial), V_CRUISE_INITIAL, V_CRUISE_MAX)))

    self.v_cruise_cluster_kph = self.v_cruise_kph
    return self.v_cruise_kph

  def _is_cruise_btn_pressed(self):
    cs_obj = getattr(self.CI, 'CS', None)
    cruise_btns = getattr(cs_obj, 'cruise_buttons', None)
    if cruise_btns and len(cruise_btns) > 0:
      return cruise_btns[-1] != Buttons.NONE
    return False

  def update_v_cruise(self, CS, sm, enabled):
    self.v_cruise_kph_last = self.v_cruise_kph
    v_cruise_kph = self.v_cruise_kph

    manage_button = not self.CP.openpilotLongitudinalControl or not self.CP.pcmCruise
    cruise_enabled = CS.cruiseState.enabled if self.CP.pcmCruise else enabled

    if cruise_enabled:
      if manage_button:
        v_cruise_kph = self._update_cruise_button(v_cruise_kph, CS.buttonEvents, enabled, self.is_metric)
      else:
        v_cruise_kph = CS.cruiseState.speed * CV.MS_TO_KPH
    else:
      v_cruise_kph = V_CRUISE_UNSET

    if self.prev_cruise_enabled != cruise_enabled:
      self.prev_cruise_enabled = cruise_enabled
      if cruise_enabled:
        if not self.CP.pcmCruise:
          v_cruise_kph = self._initialize_v_cruise(CS)
        else:
          v_cruise_kph = CS.cruiseState.speed * CV.MS_TO_KPH

    self.real_set_speed_kph = float(v_cruise_kph)

    if cruise_enabled:
      v_clu_ms = CS.vEgoCluster if CS.vEgoCluster > 0 else CS.vEgo
      clu_speed = v_clu_ms * self.speed_conv_to_clu

      self._cal_max_speed(CS, sm, clu_speed, v_cruise_kph)
      speed_offset_kph = self.overtake_boost_kph if self.overtake_boost_kph > 0.0 else self.gap_seek_offset_kph
      eff_cruise_kph = clip(float(v_cruise_kph) + speed_offset_kph, float(V_CRUISE_MIN), float(V_CRUISE_MAX))
      self.cruise_speed_kph = float(clip(eff_cruise_kph, V_CRUISE_MIN,
                                         self.max_speed_clu * self.speed_conv_to_ms * CV.MS_TO_KPH))

      if CruiseStateManager.instance().cruise_state_control:
        self.cruise_speed_kph = min(
          self.cruise_speed_kph,
          max(self.real_set_speed_kph + speed_offset_kph, V_CRUISE_MIN_CRUISE_STATE),
        )

      override_speed = self._cal_target_speed(CS, clu_speed, self.real_set_speed_kph, self._is_cruise_btn_pressed())
      if override_speed > 0:
        v_cruise_kph = override_speed
    else:
      self.reset()

    self.v_cruise_kph = v_cruise_kph
    self._update_message(CS)

  def spam_message(self, CS, can_sends):
    if not hasattr(self.CI, 'create_buttons'):
      return

    ascc_enabled = CS.cruiseState.enabled and 1 < CS.cruiseState.speed < 255 and not CS.brakePressed
    btn_pressed = self._is_cruise_btn_pressed()

    if not self.long_control:
      if not ascc_enabled or btn_pressed or not CruiseStateManager.instance().is_set_speed_spam_allowed(self.CP):
        self.reset()
        self.wait_timer = max(self.alive_count_list) + max(self.wait_count_list)
        return

    if not ascc_enabled:
      self.reset()

    if self.wait_timer > 0:
      self.wait_timer -= 1
    elif ascc_enabled and CS.vEgo > 0.1:
      if self.alive_timer == 0:
        current_set_speed_clu = int(round(CS.cruiseState.speed * self.speed_conv_to_clu))
        self.btn = self._get_button(current_set_speed_clu)
        self.alive_count = self.get_alive_count()

      if self.btn != Buttons.NONE:
        can = self.CI.create_buttons(self.btn)
        if can is not None:
          can_sends.append(can)

        self.alive_timer += 1
        if self.alive_timer >= self.alive_count:
          self.alive_timer = 0
          self.wait_timer = self.get_wait_count()
          self.btn = Buttons.NONE
      else:
        if self.long_control and self.target_speed >= self.min_set_speed_stock:
          self.target_speed = 0.
    else:
      if self.long_control:
        self.target_speed = 0.

  def _update_cruise_button(self, v_cruise_kph, buttonEvents, enabled, metric):
    if enabled:
      short_step, long_step, long_ticks, repeat_ticks = get_cruise_button_config()
      if self.button_count:
        self.button_count += 1
      for b in buttonEvents:
        if b.pressed and not self.button_count and b.type in (ButtonType.accelCruise, ButtonType.decelCruise):
          self.button_count = 1
          self.prev_button = b.type
        elif not b.pressed and self.button_count:
          if not self.long_pressed and b.type in (ButtonType.accelCruise, ButtonType.decelCruise):
            v_cruise_kph = apply_cruise_speed_step(v_cruise_kph, b.type == ButtonType.accelCruise, short_step, metric)
          self.long_pressed = False
          self.button_count = 0
      threshold = repeat_ticks if self.long_pressed else long_ticks
      if self.button_count > threshold:
        self.long_pressed = True
        if self.prev_button in (ButtonType.accelCruise, ButtonType.decelCruise):
          v_cruise_kph = apply_cruise_speed_step(v_cruise_kph, self.prev_button == ButtonType.accelCruise, long_step, metric)
        self.button_count = 1
      v_cruise_kph = clip(round(v_cruise_kph, 1), V_CRUISE_ENABLE_MIN, V_CRUISE_MAX)
    return v_cruise_kph

  def _update_message(self, CS):
    exState = CS.exState
    exState.vCruiseKph = float(self.v_cruise_kph)
    exState.cruiseMaxSpeed = float(self.real_set_speed_kph)
    exState.applyMaxSpeed = float(self.cruise_speed_kph)
    exState.longActuatorDelay = float(ntune_scc_get('longActuatorDelay'))
    exState.slowingDownAlert = bool(self.should_play_slowing_down(CS))
