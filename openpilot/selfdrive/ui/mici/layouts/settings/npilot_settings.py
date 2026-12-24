import json
from collections.abc import Callable
from openpilot.common.params import Params
from openpilot.selfdrive.controls.neokii.ntune_web import get_web_url
from openpilot.selfdrive.controls.ntune import GroupType, ntune_common_enabled, ntune_common_get, ntune_get, ntune_write_group
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.widgets.scroller import NavScroller
from openpilot.selfdrive.ui.layouts.settings.common import restart_needed_callback
from openpilot.selfdrive.ui.mici.widgets.button import BigButton, BigMultiToggle, BigParamControl, BigToggle
from openpilot.selfdrive.ui.ui_state import device, ui_state

LANE_MODE_OPTIONS = ["신형 E2E (기본)", "구형 차선인식 (레거시)"]
E2E_CENTER_GAIN_OPTIONS: list[tuple[str, float]] = [
  ("끄기 (순정 E2E)", 0.0),
  ("약함 (0.6x)", 0.6),
  ("표준 (1.0x)", 1.0),
  ("강함 (1.3x)", 1.3),
]
SOUND_VOLUME_OPTIONS: list[tuple[str, int]] = [
  ("무음 (0%)", 0),
  ("작게 (30%)", 30),
  ("보통 (60%)", 60),
  ("기본 (100%)", 100),
]
NAV_SOUND_MODE_OPTIONS: list[tuple[str, int]] = [
  ("끄기", 0),
  ("구분 차임음", 1),
  ("한국어 음성", 2),
]
CUTIN_ALERT_SOUND_OPTIONS: list[tuple[str, int]] = [
  ("끄기(화면만)", 0),
  ("짧은 경고음", 1),
  ("차임음", 2),
  ("아나운서 음성", 3),
  ("현대·기아 ccNC", 4),
  ("ccNC+음성 함께", 5),
]
SCREEN_BRIGHTNESS_OPTIONS: list[tuple[str, int]] = [
  ("자동", 0),
  ("야간 (15%)", 15),
  ("중간 (50%)", 50),
  ("최대 (100%)", 100),
]
ATC_MODE_OPTIONS: list[tuple[str, int]] = [
  ("OFF", 0),
  ("안내만", 1),
  ("고속도로 IC", 2),
  ("전체 (IC+교차로)", 3),
]
OVERTAKE_PROFILE_OPTIONS: list[tuple[str, int]] = [
  ("안정 (Chill)", 0),
  ("표준 (Standard)", 1),
  ("신속 (Hurry)", 2),
]
OFFROAD_POWER_OPTIONS: list[tuple[str, int]] = [
  ("3분", 3),
  ("5분", 5),
  ("10분", 10),
  ("15분", 15),
  ("30분", 30),
  ("1시간", 60),
  ("3시간", 180),
  ("6시간", 360),
  ("12시간", 720),
  ("30시간", 1800),
]


def load_hkg_cars_by_brand() -> dict[str, list[str]]:
  brands: dict[str, set[str]] = {"Hyundai": set(), "Kia": set(), "Genesis": set()}
  try:
    from opendbc.car.hyundai.values import CAR as HYUNDAI
    for platform in HYUNDAI:
      if platform.config.car_docs:
        for doc in platform.config.car_docs:
          make = doc.make.strip() if doc.make else "Hyundai"
          key = make if make in brands else ("Genesis" if "GENESIS" in doc.name.upper() or "EQ900" in doc.name.upper() else ("Kia" if "KIA" in doc.name.upper() else "Hyundai"))
          brands.setdefault(key, set()).add(doc.name)
      else:
        val = str(platform.value)
        key = "Genesis" if ("GENESIS" in val or "EQ900" in val) else ("Kia" if "KIA" in val else "Hyundai")
        brands.setdefault(key, set()).add(val)
  except Exception:
    raw = Params().get("SupportedCars")
    if raw:
      try:
        names = json.loads(raw.decode("utf-8") if isinstance(raw, bytes) else raw)
        for name in names:
          upper = name.upper()
          if upper.startswith("KIA"):
            brands["Kia"].add(name)
          elif upper.startswith("GENESIS") or "EQ900" in upper:
            brands["Genesis"].add(name)
          elif upper.startswith("HYUNDAI"):
            brands["Hyundai"].add(name)
      except Exception:
        pass

  return {b: sorted(models) for b, models in brands.items() if models}


def _short_car_label(full_name: str) -> str:
  if not full_name:
    return "자동 인식 (Auto)"
  for prefix in ("Hyundai ", "HYUNDAI ", "Kia ", "KIA ", "Genesis ", "GENESIS "):
    if full_name.startswith(prefix):
      return full_name[len(prefix):]
  return full_name


class LaneModeToggleMici(BigMultiToggle):
  """Two-state BigMultiToggle bound to BOOL param UseLanelines ('0' = E2E, '1' = LaneLines)."""

  def __init__(self):
    super().__init__(
      "차선 주행 모드",
      LANE_MODE_OPTIONS,
      select_callback=self._on_select,
      description="신형 E2E 인공지능 경로 제어와 구형 차선인식(LaneLines + MPC) 모드를 실시간 전환합니다.",
    )
    self._params = Params()
    self.refresh()

  def _on_select(self, value: str):
    use_ll = value == LANE_MODE_OPTIONS[1]
    self._params.put_bool("UseLanelines", use_ll, block=True)
    ui_state.use_lanelines = use_ll

  def refresh(self):
    use_ll = self._params.get_bool("UseLanelines")
    ui_state.use_lanelines = use_ll
    self.set_value(LANE_MODE_OPTIONS[1 if use_ll else 0])


class E2eCenterGainToggleMici(BigMultiToggle):
  """Multi-state toggle bound to ntune common.e2eLaneCenterGain (0.0=Off, 0.6/1.0/1.3)."""

  def __init__(self):
    super().__init__(
      "E2E 차선 중앙 보정",
      [label for label, _ in E2E_CENTER_GAIN_OPTIONS],
      select_callback=self._on_select,
      description="E2E 주행 중 직진·커브에서 좌우로 치우칠 때 차선 중앙으로 부드럽게 복귀시키는 보정 강도를 조절합니다 (웹에서 허용폭·카메라 앵글·오프셋 미세 조절 가능).",
    )
    self._label_to_val = dict(E2E_CENTER_GAIN_OPTIONS)
    self.refresh()

  def _on_select(self, value: str):
    val = self._label_to_val.get(value, 1.0)
    try:
      ntune_write_group(GroupType.COMMON, {"e2eLaneCenterGain": float(val)})
    except Exception:
      pass

  def refresh(self):
    try:
      cur = float(ntune_common_get("e2eLaneCenterGain"))
    except Exception:
      cur = 1.0
    nearest_label = min(E2E_CENTER_GAIN_OPTIONS, key=lambda item: abs(item[1] - cur))[0]
    self.set_value(nearest_label)


class SoundVolumeToggleMici(BigMultiToggle):
  """Multi-state toggle bound to ntune common.soundVolume (0=Mute, 30/60/100%)."""

  def __init__(self):
    super().__init__(
      "콤마4 사운드 볼륨",
      [label for label, _ in SOUND_VOLUME_OPTIONS],
      select_callback=self._on_select,
      description="콤마4 스피커 알림음 볼륨을 실시간으로 조절하거나 완전 무음(0%)으로 끕니다. 튜닝 웹에서 10% 단위 미세 조절도 가능합니다.",
    )
    self._label_to_val = dict(SOUND_VOLUME_OPTIONS)
    self.refresh()

  def _on_select(self, value: str):
    val = self._label_to_val.get(value, 100)
    try:
      ntune_write_group(GroupType.COMMON, {"soundVolume": float(val)})
    except Exception:
      pass

  def refresh(self):
    try:
      cur = float(ntune_common_get("soundVolume"))
    except Exception:
      cur = 100.0
    nearest_label = min(SOUND_VOLUME_OPTIONS, key=lambda item: abs(item[1] - cur))[0]
    self.set_value(nearest_label)


class NavSoundModeToggleMici(BigMultiToggle):
  """Multi-state toggle bound to ntune common.navSoundMode (0=Off, 1=Chime, 2=Korean Voice)."""

  def __init__(self):
    super().__init__(
      "ATC·추월·신호 안내음",
      [label for label, _ in NAV_SOUND_MODE_OPTIONS],
      select_callback=self._on_select,
      description="ATC 자동 차선변경·자동 추월·C-ITS 적신호 정지·과속방지턱 감속 시 구분 차임음 또는 한국어 음성으로 안내합니다.",
    )
    self._label_to_val = dict(NAV_SOUND_MODE_OPTIONS)
    self.refresh()

  def _on_select(self, value: str):
    val = self._label_to_val.get(value, 1)
    try:
      ntune_write_group(GroupType.COMMON, {"navSoundMode": float(val)})
    except Exception:
      pass

  def refresh(self):
    try:
      cur = int(round(float(ntune_common_get("navSoundMode"))))
    except Exception:
      cur = 1
    nearest_label = min(NAV_SOUND_MODE_OPTIONS, key=lambda item: abs(item[1] - cur))[0]
    self.set_value(nearest_label)


class CutinAlertSoundToggleMici(BigMultiToggle):
  """Multi-state toggle bound to ntune common.cutinAlertSound (0=Off..5=ccNC Tone + Voice, pure comma 4 speaker)."""

  def __init__(self):
    super().__init__(
      "끼어들기 경고 알림음",
      [label for label, _ in CUTIN_ALERT_SOUND_OPTIONS],
      select_callback=self._on_select,
      description="100% 순수 콤마4 스피커 출력 — 짧은 경고음 · 차임음 · 아나운서 음성 · 현대·기아 ccNC 톤 · ccNC+음성 중 선택합니다.",
    )
    self._label_to_val = dict(CUTIN_ALERT_SOUND_OPTIONS)
    self.refresh()

  def _on_select(self, value: str):
    val = self._label_to_val.get(value, 1)
    try:
      ntune_write_group(GroupType.COMMON, {"cutinAlertSound": float(val)})
    except Exception:
      pass

  def refresh(self):
    try:
      cur = int(round(float(ntune_common_get("cutinAlertSound"))))
    except Exception:
      cur = 1
    nearest_label = min(CUTIN_ALERT_SOUND_OPTIONS, key=lambda item: abs(item[1] - cur))[0]
    self.set_value(nearest_label)


class ScreenBrightnessToggleMici(BigMultiToggle):
  """Multi-state toggle bound to ntune common.screenBrightness (0=Auto, 15/50/100%)."""

  def __init__(self):
    super().__init__(
      "콤마4 화면 밝기",
      [label for label, _ in SCREEN_BRIGHTNESS_OPTIONS],
      select_callback=self._on_select,
      description="콤마4 화면 밝기를 자동(조도 센서) 또는 야간·중간·최대로 즉시 조절합니다. 튜닝 웹에서 5% 단위 미세 조절도 가능합니다.",
    )
    self._label_to_val = dict(SCREEN_BRIGHTNESS_OPTIONS)
    self.refresh()

  def _on_select(self, value: str):
    val = self._label_to_val.get(value, 0)
    try:
      ntune_write_group(GroupType.COMMON, {"screenBrightness": float(val)})
      device._refresh_display_prefs(force=True)
    except Exception:
      pass

  def refresh(self):
    try:
      cur = float(ntune_common_get("screenBrightness"))
    except Exception:
      cur = 0.0
    nearest_label = min(SCREEN_BRIGHTNESS_OPTIONS, key=lambda item: abs(item[1] - cur))[0]
    self.set_value(nearest_label)


class AtcModeToggleMici(BigMultiToggle):
  """Multi-state toggle bound to ntune common.atcMode (0=OFF, 1=Guide, 2=Highway IC, 3=All)."""

  def __init__(self):
    super().__init__(
      "내비 자동 차선변경 (ATC)",
      [label for label, _ in ATC_MODE_OPTIONS],
      select_callback=self._on_select,
      description="목적지 TBT 경로에 맞춰 고속도로 IC/분기 진출 및 끝차로 사전 이동(또는 교차로 포함 전체)을 자동 수행합니다.",
    )
    self._label_to_val = dict(ATC_MODE_OPTIONS)
    self.refresh()

  def _on_select(self, value: str):
    val = self._label_to_val.get(value, 2)
    try:
      ntune_write_group(GroupType.COMMON, {"atcMode": float(val)})
    except Exception:
      pass

  def refresh(self):
    try:
      cur = int(round(float(ntune_common_get("atcMode"))))
    except Exception:
      cur = 2
    nearest_label = min(ATC_MODE_OPTIONS, key=lambda item: abs(item[1] - cur))[0]
    self.set_value(nearest_label)


class OvertakeProfileToggleMici(BigMultiToggle):
  """Multi-state toggle bound to ntune common.autoOvertakeProfile (0=Chill, 1=Standard, 2=Hurry)."""

  def __init__(self):
    super().__init__(
      "자동 추월 성향",
      [label for label, _ in OVERTAKE_PROFILE_OPTIONS],
      select_callback=self._on_select,
      description="FSD v3 스마트 추월의 반응 속도·가속력·복귀 간격을 안정(Chill) / 표준(Standard) / 신속(Hurry) 3단계로 선택합니다.",
    )
    self._label_to_val = dict(OVERTAKE_PROFILE_OPTIONS)
    self.refresh()

  def _on_select(self, value: str):
    val = self._label_to_val.get(value, 1)
    try:
      ntune_write_group(GroupType.COMMON, {"autoOvertakeProfile": float(val)})
    except Exception:
      pass

  def refresh(self):
    try:
      cur = int(round(float(ntune_common_get("autoOvertakeProfile"))))
    except Exception:
      cur = 1
    nearest_label = min(OVERTAKE_PROFILE_OPTIONS, key=lambda item: abs(item[1] - cur))[0]
    self.set_value(nearest_label)


class NtCommonBoolToggleMici(BigToggle):
  """Boolean toggle bound to an ntune key (live synced with ntune_web)."""

  def __init__(self, text: str, ntune_key: str, *, group: str = GroupType.COMMON, description: str = "", on_changed: Callable[[bool], None] | None = None):
    super().__init__(text, "", toggle_callback=self._on_toggle, description=description)
    self._group = group
    self._ntune_key = ntune_key
    self._on_changed = on_changed
    self.refresh()

  def _on_toggle(self, checked: bool):
    try:
      ntune_write_group(self._group, {self._ntune_key: 1.0 if checked else 0.0})
    except Exception:
      pass
    if self._on_changed is not None:
      self._on_changed(checked)

  def refresh(self):
    try:
      self.set_checked(float(ntune_get(self._group, self._ntune_key)) >= 0.5)
    except Exception:
      self.set_checked(False)


class OffroadPowerOffToggleMici(BigMultiToggle):
  """Multi-state toggle bound to INT param MaxTimeOffroadMin."""

  def __init__(self):
    super().__init__(
      "오프로드 자동종료",
      [label for label, _ in OFFROAD_POWER_OPTIONS],
      select_callback=self._on_select,
      description="시동을 끈 뒤 설정한 시간이 지나면 12V 보조배터리 보호를 위해 콤마4를 자동 종료합니다.",
    )
    self._params = Params()
    self._label_to_min = dict(OFFROAD_POWER_OPTIONS)
    self.refresh()

  def _on_select(self, value: str):
    mins = self._label_to_min.get(value, 180)
    self._params.put("MaxTimeOffroadMin", int(mins), block=True)

  def refresh(self):
    try:
      raw = self._params.get("MaxTimeOffroadMin", return_default=True)
      cur_min = int(raw) if raw is not None else 180
    except Exception:
      cur_min = 180
    nearest_label = min(OFFROAD_POWER_OPTIONS, key=lambda item: abs(item[1] - cur_min))[0]
    self.set_value(nearest_label)


class CarModelSelectMici(NavScroller):
  def __init__(self, brand: str, models: list[str], on_selected: Callable[[str], None]):
    super().__init__()
    self._params = Params()
    cur_selected = (self._params.get("SelectedCar_v2") or "").strip()
    txt_check = gui_app.texture("icons_mici/setup/driver_monitoring/dm_check.png", 52, 52)

    cards: list[BigButton] = []
    for full_name in models:
      short_title = _short_car_label(full_name)
      is_cur = full_name == cur_selected
      sub = "현재 선택됨" if is_cur else brand.upper()
      btn = BigButton(short_title, sub, icon=txt_check if is_cur else None, scroll=True)

      def _pick(car_name: str = full_name):
        self._params.put("SelectedCar_v2", car_name)
        ui_state.selected_car = car_name
        restart_needed_callback()
        self.dismiss(lambda: on_selected(car_name))

      btn.set_click_callback(_pick)
      cards.append(btn)

    self._scroller.add_widgets(cards)


class CarBrandSelectMici(NavScroller):
  def __init__(self, on_changed: Callable[[], None]):
    super().__init__()
    self._params = Params()
    self._on_changed = on_changed
    cars_by_brand = load_hkg_cars_by_brand()
    cur_selected = (self._params.get("SelectedCar_v2") or "").strip()

    txt_check = gui_app.texture("icons_mici/setup/driver_monitoring/dm_check.png", 52, 52)
    txt_wheel = gui_app.texture("icons_mici/wheel.png", 54, 54)

    auto_btn = BigButton(
      "자동 인식 사용",
      "현재 활성화됨" if not cur_selected else "수동 고정 해제",
      icon=txt_check if not cur_selected else None,
      description="차량 VIN 및 CAN 핑거프린트로 차종을 자동 인식합니다.",
    )

    def _select_auto():
      self._params.remove("SelectedCar_v2")
      ui_state.selected_car = ""
      restart_needed_callback()
      self.dismiss(self._on_changed)

    auto_btn.set_click_callback(_select_auto)
    widgets: list[BigButton] = [auto_btn]

    brand_kr = {"Hyundai": "현대 (Hyundai)", "Kia": "기아 (Kia)", "Genesis": "제네시스 (Genesis)"}
    for brand, models in cars_by_brand.items():
      b_btn = BigButton(brand_kr.get(brand, brand), f"{len(models)}개 지원 차종", icon=txt_wheel)

      def _open_models(b_name: str = brand, m_list: list[str] = models):
        page = CarModelSelectMici(b_name, m_list, lambda _: self.dismiss(self._on_changed))
        gui_app.push_widget(page)

      b_btn.set_click_callback(_open_models)
      widgets.append(b_btn)

    self._scroller.add_widgets(widgets)


class NPilotLayoutMici(NavScroller):
  """Dedicated comma 4 (536x240) horizontal swipe settings panel for nPilot HKG & Custom HUD."""

  def __init__(self):
    super().__init__()
    self._params = Params()

    txt_wheel = gui_app.texture("icons_mici/wheel.png", 54, 54)
    self._car_select_btn = BigButton(
      "현대/기아 차량 선택",
      _short_car_label(self._params.get("SelectedCar_v2") or ""),
      icon=txt_wheel,
      description="차종이 자동 인식되지 않거나 구형/개조 차량일 때 수동으로 차종을 고정합니다.",
    )
    self._car_select_btn.set_click_callback(lambda: gui_app.push_widget(CarBrandSelectMici(self._update_toggles)))

    self._hud_toggle = BigParamControl(
      "콤마4 커스텀 HUD",
      "ShowCustomHud",
      toggle_callback=lambda checked: setattr(ui_state, "show_custom_hud", checked),
      description="주행 화면에 현재속도, 설정/적용속도, 단속카메라, 4단 차간거리, 브레이크/오토홀드, 4륜 TPMS를 표시합니다.",
    )

    self._lane_mode_toggle = LaneModeToggleMici()
    self._e2e_center_gain_toggle = E2eCenterGainToggleMici()

    self._sound_volume_toggle = SoundVolumeToggleMici()
    self._nav_sound_mode_toggle = NavSoundModeToggleMici()
    self._cutin_alert_sound_toggle = CutinAlertSoundToggleMici()
    self._mute_non_crit_toggle = NtCommonBoolToggleMici(
      "일반 안내음만 무음",
      "soundMuteNonCriticalOnly",
      description="크루즈 ON/OFF·감속 알림 등 일반 안내음은 끄고 핸들 잡기 등 위험 경보만 유지합니다 (볼륨 0%일 때는 위험 경보도 무음).",
    )
    self._screen_brightness_toggle = ScreenBrightnessToggleMici()
    self._screen_off_onroad_toggle = NtCommonBoolToggleMici(
      "주행 중 화면 끄기",
      "screenOffOnroad",
      description="주행 중 5초간 터치가 없으면 콤마4 화면을 끕니다. 화면 터치 또는 위험 경보 시 즉시 켜집니다 (외장 HUD 사용 시 유용).",
      on_changed=lambda _checked: device._refresh_display_prefs(force=True),
    )

    self._navi_toggle = BigParamControl(
      "단속카메라 자동감속",
      "UseExternalNaviRoutes",
      description="1순위 외부 내비(NDA·티맵·네이버지도), 미인식 시 2순위 EV4 순정 내비의 과속·구간단속 및 방지턱 정보로 자동 감속합니다.",
    )

    self._cits_tl_toggle = NtCommonBoolToggleMici(
      "C-ITS 신호등 정지",
      "citsTrafficLightStop",
      group=GroupType.SCC,
      description="NDA/CarrotLink C-ITS 실시간 신호등(빨간불·좌회전·초록불 종료 임박)과 정지선 거리를 감지해 자동 감속·정지합니다. 엑셀 시 즉시 통과.",
    )

    self._atc_mode_toggle = AtcModeToggleMici()
    self._auto_overtake_toggle = NtCommonBoolToggleMici(
      "자동 추월 (좌측)",
      "autoOvertakeEnabled",
      group=GroupType.COMMON,
      description="크루즈 주행 중 앞차로 감속이 지속되거나 고속도로 선제 추월 조건 충족 시 좌측 차로 안전 확인 후 자동 추월 및 우측 복귀합니다.",
    )
    self._overtake_profile_toggle = OvertakeProfileToggleMici()
    self._overtake_gap_seek_toggle = NtCommonBoolToggleMici(
      "자동 갭 정렬 (가감속)",
      "autoOvertakeGapSeek",
      group=GroupType.COMMON,
      description="차선변경 대기 중 옆 차로 차량 흐름에 맞춰 ±4~8 km/h 미세 가감속으로 안전 공간을 만들어 진입합니다.",
    )
    self._keep_right_toggle = NtCommonBoolToggleMici(
      "1차로 양보 복귀",
      "autoKeepRightEnabled",
      group=GroupType.COMMON,
      description="3차로 이상 고속도로 1차로에서 전방이 빈 상태로 12초 이상 주행 시 2차로로 자동 복귀합니다.",
    )
    self._merge_yield_toggle = NtCommonBoolToggleMici(
      "합류차 좌측 양보",
      "autoMergeYieldEnabled",
      group=GroupType.COMMON,
      description="고속도로 최우측 차로 주행 중 우측 합류 차량 감지 시 좌측 차로가 비어 있으면 자동으로 한 차로 양보합니다.",
    )

    self._haptic_cam_toggle = BigParamControl(
      "카메라 감속 진동알림",
      "HapticFeedbackWhenSpeedCamera",
      description="단속카메라 접근으로 자동 감속이 시작될 때 핸들 미세 진동으로 알려줍니다.",
    )

    self._sync_gas_toggle = BigParamControl(
      "가속페달 속도동기화",
      "SyncSetSpeedWhileGas",
      description="크루즈 주행 중 가속 페달을 밟아 가속하면 설정속도를 현재 속도에 자동 동기화합니다.",
    )

    self._cruise_ctrl_toggle = BigParamControl(
      "크루즈 직접 제어",
      "CruiseStateControl",
      toggle_callback=restart_needed_callback,
      description="오픈파일럿이 크루즈 활성, 설정속도 및 차간거리 상태를 직접 제어합니다.",
    )

    self._hda2_toggle = BigParamControl(
      "CAN-FD HDA2 차량",
      "CanFdHda2",
      toggle_callback=restart_needed_callback,
      description="현대·기아·제네시스 CAN-FD HDA2 사양 차량에서 활성화합니다.",
    )

    self._scc_bus2_toggle = BigParamControl(
      "SCC 버스 2 개조",
      "SccOnBus2",
      toggle_callback=restart_needed_callback,
      description="SCC 레이더 배선이 CAN 버스 2에 연결된 개조 차량에서 활성화합니다.",
    )

    self._ldws_toggle = BigParamControl(
      "LDWS 전용 차량",
      "IsLdwsCar",
      toggle_callback=restart_needed_callback,
      description="순정 LKAS 없이 LDWS만 장착된 구형 차량에서 활성화합니다.",
    )

    self._reverse_cam_toggle = BigParamControl(
      "후진 시 운전자카메라",
      "DriverCameraOnReverse",
      toggle_callback=lambda checked: setattr(ui_state, "driver_camera_on_reverse", checked),
      description="기어를 후진(R)에 넣으면 실내/후방 시야 확인용 카메라 화면으로 전환합니다.",
    )

    self._offroad_power_toggle = OffroadPowerOffToggleMici()

    self._tuning_web_btn = BigButton(
      "실시간 튜닝 웹",
      get_web_url(),
      description="같은 Wi-Fi 또는 핫스팟에 연결된 스마트폰 브라우저에서 위 주소로 접속하면 주행 파라미터를 실시간으로 조절할 수 있습니다.",
    )

    self._scroller.add_widgets([
      self._car_select_btn,
      self._sound_volume_toggle,
      self._nav_sound_mode_toggle,
      self._cutin_alert_sound_toggle,
      self._mute_non_crit_toggle,
      self._screen_brightness_toggle,
      self._screen_off_onroad_toggle,
      self._hud_toggle,
      self._lane_mode_toggle,
      self._e2e_center_gain_toggle,
      self._navi_toggle,
      self._cits_tl_toggle,
      self._atc_mode_toggle,
      self._auto_overtake_toggle,
      self._overtake_profile_toggle,
      self._overtake_gap_seek_toggle,
      self._keep_right_toggle,
      self._merge_yield_toggle,
      self._haptic_cam_toggle,
      self._sync_gas_toggle,
      self._cruise_ctrl_toggle,
      self._hda2_toggle,
      self._scc_bus2_toggle,
      self._ldws_toggle,
      self._reverse_cam_toggle,
      self._offroad_power_toggle,
      self._tuning_web_btn,
    ])

    self._bool_toggles = (
      ("ShowCustomHud", self._hud_toggle),
      ("UseExternalNaviRoutes", self._navi_toggle),
      ("HapticFeedbackWhenSpeedCamera", self._haptic_cam_toggle),
      ("SyncSetSpeedWhileGas", self._sync_gas_toggle),
      ("CruiseStateControl", self._cruise_ctrl_toggle),
      ("CanFdHda2", self._hda2_toggle),
      ("SccOnBus2", self._scc_bus2_toggle),
      ("IsLdwsCar", self._ldws_toggle),
      ("DriverCameraOnReverse", self._reverse_cam_toggle),
    )

    for restart_item in (self._car_select_btn, self._cruise_ctrl_toggle, self._hda2_toggle, self._scc_bus2_toggle, self._ldws_toggle):
      restart_item.set_enabled(lambda: not ui_state.engaged)

    ui_state.add_engaged_transition_callback(self._update_toggles)

  def show_event(self):
    super().show_event()
    self._update_toggles()

  def _update_toggles(self):
    ui_state.update_params()
    cur_car = self._params.get("SelectedCar_v2") or ""
    if isinstance(cur_car, bytes):
      cur_car = cur_car.decode("utf-8", errors="ignore")
    self._car_select_btn.set_value(_short_car_label(cur_car.strip()))
    self._sound_volume_toggle.refresh()
    self._nav_sound_mode_toggle.refresh()
    self._cutin_alert_sound_toggle.refresh()
    self._mute_non_crit_toggle.refresh()
    self._screen_brightness_toggle.refresh()
    self._screen_off_onroad_toggle.refresh()
    self._cits_tl_toggle.refresh()
    self._atc_mode_toggle.refresh()
    self._auto_overtake_toggle.refresh()
    self._overtake_profile_toggle.refresh()
    self._overtake_gap_seek_toggle.refresh()
    self._keep_right_toggle.refresh()
    self._merge_yield_toggle.refresh()
    self._lane_mode_toggle.refresh()
    self._e2e_center_gain_toggle.refresh()
    self._offroad_power_toggle.refresh()
    self._tuning_web_btn.set_value(get_web_url())
    for key, toggle in self._bool_toggles:
      toggle.set_checked(self._params.get_bool(key))
