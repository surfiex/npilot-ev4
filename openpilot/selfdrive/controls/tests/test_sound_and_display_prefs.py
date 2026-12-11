import tempfile
import time
from types import SimpleNamespace
import numpy as np

from openpilot.selfdrive.controls.ntune import (
  GroupType,
  ntune_defaults,
  ntune_read_group,
  ntune_write_group,
)


class TestSoundAndDisplayPrefs:
  def test_ntune_schema_defaults_and_clamping(self):
    tmpdir = tempfile.mkdtemp()
    defs = ntune_defaults(GroupType.COMMON)
    assert defs["soundVolume"] == 100.0
    assert defs["soundMuteNonCriticalOnly"] == 0.0
    assert defs["screenBrightness"] == 0.0
    assert defs["screenOffOnroad"] == 0.0

    written = ntune_write_group(
      GroupType.COMMON,
      {
        "soundVolume": 0.0,
        "soundMuteNonCriticalOnly": 1.0,
        "screenBrightness": 15.0,
        "screenOffOnroad": 1.0,
      },
      conf_path=tmpdir,
    )
    assert written["soundVolume"] == 0.0
    assert written["soundMuteNonCriticalOnly"] == 1.0
    assert written["screenBrightness"] == 15.0
    assert written["screenOffOnroad"] == 1.0

    reloaded = ntune_read_group(GroupType.COMMON, conf_path=tmpdir)
    assert reloaded["soundVolume"] == 0.0
    assert reloaded["screenBrightness"] == 15.0

  def test_soundd_volume_mute_and_non_critical_mute(self):
    from openpilot.selfdrive.ui.soundd import AudibleAlert, Soundd

    s = Soundd()
    s.current_volume = 0.6

    # 100% default -> plays engage at 0.6x
    s.user_volume_scale = 1.0
    s.mute_non_critical_only = False
    s.update_alert(AudibleAlert.engage)
    full_buf = s.get_sound_data(1024)
    assert float(np.max(np.abs(full_buf))) > 1e-4

    # 50% volume -> exact half amplitude
    s.current_sound_frame = 0
    s.user_volume_scale = 0.5
    half_buf = s.get_sound_data(1024)
    assert np.allclose(half_buf, full_buf * 0.5, atol=1e-6)

    # 0% volume -> 100% complete silence even for critical alert
    s.user_volume_scale = 0.0
    s.update_alert(AudibleAlert.warningImmediateSystem)
    s.current_volume = 1.0
    mute_buf = s.get_sound_data(1024)
    assert float(np.max(np.abs(mute_buf))) == 0.0

    # Non-critical mute with 80% volume: engage is silent, warningImmediateSystem plays at 0.8x
    s.user_volume_scale = 0.8
    s.mute_non_critical_only = True
    s.update_alert(AudibleAlert.none)
    s.current_alert = AudibleAlert.engage
    s.current_sound = AudibleAlert.engage
    s.current_sound_frame = 0
    assert s.effective_volume() == 0.0
    assert float(np.max(np.abs(s.get_sound_data(1024)))) == 0.0

    s.current_alert = AudibleAlert.warningImmediateSystem
    s.current_sound = AudibleAlert.warningImmediateSystem
    s.current_sound_frame = 0
    s.current_volume = 0.5
    assert abs(s.effective_volume() - 0.4) < 1e-6
    assert float(np.max(np.abs(s.get_sound_data(1024)))) > 1e-4

  def test_nav_sound_independent_of_non_critical_mute(self):
    from openpilot.selfdrive.ui.soundd import AudibleAlert, Soundd

    s = Soundd()
    s.current_volume = 0.6
    s.user_volume_scale = 0.5
    s.mute_non_critical_only = True
    s.nav_sound_mode = 2  # Korean voice
    s.current_alert = AudibleAlert.none

    # Option A: nav cue plays even when mute_non_critical_only is enabled (skip ~21ms TTS lead-in)
    assert s.trigger_nav_cue("overtake_start", now=100.0) is True
    cue_buf = s.get_sound_data(4096)
    assert float(np.max(np.abs(cue_buf))) > 1e-4

    # Turning nav_sound_mode off immediately silences in-progress cue and blocks new triggers
    s.nav_sound_mode = 0
    assert float(np.max(np.abs(s.get_sound_data(1024)))) == 0.0
    assert s.trigger_nav_cue("atc_left", now=200.0) is False

    # 0% volume remains complete silence for nav cues too
    s.nav_sound_mode = 2
    s.user_volume_scale = 0.0
    assert s.trigger_nav_cue("atc_right", now=300.0) is False

    # Critical alert immediately preempts an active nav cue
    s.user_volume_scale = 0.5
    assert s.trigger_nav_cue("cits_red", now=400.0) is True
    assert s._cue_sound_key == "voice_cits_red"
    s.update_alert(AudibleAlert.warningImmediateSystem)
    alert_buf = s.get_sound_data(1024)
    assert s._cue_sound_key is None
    assert float(np.max(np.abs(alert_buf))) > 1e-4

  def test_device_brightness_and_screen_off_onroad(self):
    from openpilot.cereal import log
    from openpilot.selfdrive.ui import ui_state as ui_mod

    orig_pc = ui_mod.PC
    orig_started = ui_mod.ui_state.started
    orig_ignition = ui_mod.ui_state.ignition
    orig_light = ui_mod.ui_state.light_sensor
    orig_gui = ui_mod.gui_app
    orig_set_power = ui_mod.HARDWARE.set_display_power

    dims: list[float] = []
    powers: list[bool] = []
    fake_gui = SimpleNamespace(
      target_fps=60,
      big_ui=lambda: False,
      set_dim=lambda d: dims.append(float(d)),
      set_should_render=lambda _on: None,
      mouse_events=[],
    )
    try:
      ui_mod.PC = False
      ui_mod.gui_app = fake_gui
      ui_mod.HARDWARE.set_display_power = lambda on: powers.append(bool(on))

      dev = ui_mod.Device()
      ui_mod.ui_state.started = True
      ui_mod.ui_state.ignition = True
      ui_mod.ui_state.light_sensor = 80.0

      # Manual 75% -> instant snap, backlight=75, dim <= 0
      dev._manual_brightness = 75.0
      dev._update_brightness()
      assert dev._brightness_target == 75
      assert dims[-1] <= 0.0

      # Manual 15% (night) -> backlight stays at BACKLIGHT_MIN (30), software dim = 0.5
      dev._manual_brightness = 15.0
      dev._update_brightness()
      assert dev._brightness_target == ui_mod.BACKLIGHT_MIN
      assert abs(dims[-1] - 0.5) < 1e-4

      # Screen off onroad: wakes for 5s when enabled, then sleeps when timed out
      dev._screen_off_onroad = True
      dev._prev_screen_off_onroad = False
      dev._update_wakefulness()
      assert dev.awake is True

      dev._interaction_time = time.monotonic() - 1.0
      dev._update_wakefulness()
      assert dev.awake is False
      dev._update_brightness()
      assert dev._brightness_target == 0

      # Touch wakes screen back up
      fake_gui.mouse_events = [SimpleNamespace(left_down=True)]
      dev._update_wakefulness()
      assert dev.awake is True
      fake_gui.mouse_events = []

      # Disable screen_off_onroad -> stays awake even past timeout while ignition is on
      dev._screen_off_onroad = False
      dev._interaction_time = time.monotonic() - 1.0
      dev._update_wakefulness()
      assert dev.awake is True

      # Critical alert wakes screen when screen_off_onroad is enabled
      dev._screen_off_onroad = True
      dev._prev_screen_off_onroad = True
      dev._interaction_time = time.monotonic() - 1.0
      dev._update_wakefulness()
      assert dev.awake is False

      orig_sm = ui_mod.ui_state.sm
      try:
        class _FakeSM:
          alive = {"selfdriveState": True}
          def __getitem__(self, _k):
            return SimpleNamespace(alertStatus=log.SelfdriveState.AlertStatus.critical)
        ui_mod.ui_state.sm = _FakeSM()
        dev._update_wakefulness()
        assert dev.awake is True
      finally:
        ui_mod.ui_state.sm = orig_sm
    finally:
      ui_mod.PC = orig_pc
      ui_mod.ui_state.started = orig_started
      ui_mod.ui_state.ignition = orig_ignition
      ui_mod.ui_state.light_sensor = orig_light
      ui_mod.gui_app = orig_gui
      ui_mod.HARDWARE.set_display_power = orig_set_power
