import json
import math
import os
import numpy as np
import time
import wave


from openpilot.cereal import log, messaging
from openpilot.common.basedir import BASEDIR
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import Ratekeeper
from openpilot.common.utils import retry
from openpilot.common.swaglog import cloudlog

from openpilot.system import micd
from openpilot.common.hardware import HARDWARE

try:
  from openpilot.selfdrive.controls.ntune import ntune_common_enabled, ntune_common_get
except Exception:
  def ntune_common_get(_key: str) -> float:
    return 100.0
  def ntune_common_enabled(_key: str) -> bool:
    return False

try:
  from opendbc.car.hyundai.spas import read_ev4_atc_status_shm
except Exception:
  def read_ev4_atc_status_shm(*_args, **_kwargs):
    return None

try:
  from openpilot.selfdrive.controls.neokii.cits_traffic_light import read_cits_stop_status_shm
except Exception:
  def read_cits_stop_status_shm(*_args, **_kwargs):
    return None

try:
  from openpilot.selfdrive.controls.neokii.ev4_adas_navi import read_ev4_adas_navi_shm
except Exception:
  def read_ev4_adas_navi_shm(*_args, **_kwargs):
    return None

SAMPLE_RATE = 48000
SAMPLE_BUFFER = 4096 # (approx 100ms)
MAX_VOLUME = 1.0
MIN_VOLUME = 0.1
DEFAULT_VOLUME = 0.55  # fallback when micd is not running (RecordAudio disabled)
ALERT_RAMP_TIME = 4 # seconds to ramp critical alerts to max volume
ALERT_MAX_TIME = 8 # seconds before critical alerts switch to the max sound
SELFDRIVE_STATE_TIMEOUT = 5 # 5 seconds
FILTER_DT = 1. / (micd.SAMPLE_RATE / micd.FFT_SAMPLES)

AMBIENT_DB = 22 # DB where MIN_VOLUME is applied
DB_SCALE = 30 # AMBIENT_DB + DB_SCALE is where MAX_VOLUME is applied

VOLUME_BASE = 20
if HARDWARE.get_device_type() == "tizi":
  AMBIENT_DB = 30
  VOLUME_BASE = 10

AudibleAlert = log.SelfdriveState.AudibleAlert
# internal sound keys, not AudibleAlerts
CRITICAL_MAX = -1
DM_CRITICAL_MAX = -2


sound_list: dict[int, tuple[str, int | None, float]] = {
  # AudibleAlert, file name, play count (none for infinite)
  AudibleAlert.engage: ("engage.wav", 1, MAX_VOLUME),
  AudibleAlert.disengage: ("disengage.wav", 1, MAX_VOLUME),
  AudibleAlert.refuse: ("refuse.wav", 1, MAX_VOLUME),

  AudibleAlert.prompt: ("warning.wav", 1, MAX_VOLUME),
  AudibleAlert.promptRepeat: ("warning.wav", None, MAX_VOLUME),
  AudibleAlert.promptDistracted: ("dm_warning.wav", None, MAX_VOLUME),

  AudibleAlert.preAlert: ("pre_alert.wav", 1, MAX_VOLUME),

  AudibleAlert.warningSoft: ("critical.wav", None, MAX_VOLUME),
  AudibleAlert.warningImmediateSystem: ("critical.wav", None, MAX_VOLUME),
  AudibleAlert.warningImmediateUser: ("dm_critical.wav", None, MAX_VOLUME),
  AudibleAlert.slowingDownSpeed: ("slowing_down_speed.wav", 1, MAX_VOLUME),
  AudibleAlert.cruiseOn: ("cruise_on.wav", 1, MAX_VOLUME),
  AudibleAlert.cruiseOff: ("cruise_off.wav", 1, MAX_VOLUME),
  CRITICAL_MAX: ("critical_max.wav", None, MAX_VOLUME),
  DM_CRITICAL_MAX: ("dm_critical_max.wav", None, MAX_VOLUME),
}

# critical alerts ramp up in volume, then switch to their max sound
critical_max_sounds = {
  AudibleAlert.warningSoft: CRITICAL_MAX,
  AudibleAlert.warningImmediateSystem: CRITICAL_MAX,
  AudibleAlert.warningImmediateUser: DM_CRITICAL_MAX,
}

NAV_CUE_KEYS = (
  "atc_left",
  "atc_right",
  "overtake_start",
  "overtake_return",
  "overtake_return_manual",
  "cits_red",
  "speed_bump",
)
NAV_CUE_COOLDOWN_S: dict[str, float] = {
  "atc_left": 8.0,
  "atc_right": 8.0,
  "overtake_start": 10.0,
  "overtake_return": 10.0,
  "overtake_return_manual": 8.0,
  "cits_red": 15.0,
  "speed_bump": 15.0,
  "cutin_left": 4.5,
  "cutin_right": 4.5,
}
CUTIN_CUE_KEYS = (
  "cutin_left",
  "cutin_right",
)
CUTIN_MODE_PREFIX: dict[int, str] = {
  1: "beep",
  2: "chime",
  3: "voice",
  4: "hkmc",
  6: "voice",
}
EV4_CUTIN_CAR_CHIME_MODES: frozenset[int] = frozenset({5, 6})
EV4_CUTIN_CAR_CHIME_SHM_PATH = "/dev/shm/ev4_cutin_car_chime.json"
NPILOT_SOUND_PREVIEW_SHM_PATH = "/dev/shm/npilot_sound_preview.json"


def _write_ev4_cutin_car_chime_shm(side: str, mode: int, now_mono: float) -> bool:
  parent = os.path.dirname(EV4_CUTIN_CAR_CHIME_SHM_PATH)
  if not parent or not os.path.isdir(parent):
    return False
  tmp = f"{EV4_CUTIN_CAR_CHIME_SHM_PATH}.tmp.{os.getpid()}"
  try:
    with open(tmp, "w", encoding="utf-8") as f:
      f.write(json.dumps({"mono": round(float(now_mono), 3), "wall": round(time.time(), 3), "side": str(side), "mode": int(mode)}))
    os.replace(tmp, EV4_CUTIN_CAR_CHIME_SHM_PATH)
    return True
  except Exception:
    try:
      if os.path.exists(tmp):
        os.unlink(tmp)
    except Exception:
      pass
    return False

def check_selfdrive_timeout_alert(sm):
  ss_missing = time.monotonic() - sm.recv_time['selfdriveState']

  if ss_missing > SELFDRIVE_STATE_TIMEOUT:
    if sm['selfdriveState'].enabled and (ss_missing - SELFDRIVE_STATE_TIMEOUT) < 10:
      return True

  return False


class Soundd:
  def __init__(self):
    self.load_sounds()

    self.current_alert = AudibleAlert.none
    self.current_sound = AudibleAlert.none
    self.current_volume = DEFAULT_VOLUME
    self.current_sound_frame = 0

    self.ramp_start_volume = DEFAULT_VOLUME
    self.ramp_start_time = 0.

    self.selfdrive_timeout_alert = False
    self.pending_stop = False

    self.user_volume_scale = 1.0
    self.mute_non_critical_only = False
    self.nav_sound_mode = 1  # 0=off, 1=chime, 2=korean voice
    self.cutin_alert_sound = 1  # 0=off, 1=short beep, 2=chime, 3=korean voice
    self._last_pref_check = 0.0

    # Non-critical one-shot ATC/overtake/C-ITS/bump/cut-in audio cue playback state
    self._cue_sound_key: str | None = None
    self._cue_frame: int = 0
    self._last_cue_poll: float = 0.0
    self._cue_last_played: dict[str, float] = {}
    self._prev_atc_sig: tuple[str, str] = ("", "")
    self._prev_manual_return_alert: bool = False
    self._prev_cits_active_state: str = ""
    self._prev_bump_near: bool = False
    self._prev_cutin_side: str = ""
    self._last_preview_wall: float = 0.0
    self._preview_queue: list[str] = []

    self.spl_filter_weighted = FirstOrderFilter(0, 2.5, FILTER_DT, initialized=False)
    self.refresh_user_volume_prefs(force=True)

  def refresh_user_volume_prefs(self, *, force: bool = False) -> None:
    now = time.monotonic()
    if not force and (now - self._last_pref_check) < 0.25:
      return
    self._last_pref_check = now
    try:
      vol_pct = float(ntune_common_get("soundVolume"))
      if not math.isfinite(vol_pct):
        vol_pct = 100.0
      self.user_volume_scale = max(0.0, min(1.0, vol_pct / 100.0))
      self.mute_non_critical_only = bool(ntune_common_enabled("soundMuteNonCriticalOnly"))
      mode_raw = float(ntune_common_get("navSoundMode"))
      self.nav_sound_mode = int(round(mode_raw)) if math.isfinite(mode_raw) else 1
      ci_mode_raw = float(ntune_common_get("cutinAlertSound"))
      self.cutin_alert_sound = int(round(ci_mode_raw)) if math.isfinite(ci_mode_raw) else 1
    except Exception:
      self.user_volume_scale = 1.0
      self.mute_non_critical_only = False
      self.nav_sound_mode = 1
      self.cutin_alert_sound = 1

  def effective_volume(self) -> float:
    if self.user_volume_scale <= 0.0:
      return 0.0
    if self.mute_non_critical_only and self.current_alert not in critical_max_sounds:
      return 0.0
    return float(min(MAX_VOLUME, max(0.0, self.current_volume * self.user_volume_scale)))

  def load_sounds(self):
    self.loaded_sounds: dict[int, np.ndarray] = {}

    # Load all sounds
    for sound in sound_list:
      filename, _, _ = sound_list[sound]

      with wave.open(BASEDIR + "/openpilot/selfdrive/assets/sounds/" + filename, 'r') as wavefile:
        assert wavefile.getnchannels() == 1
        assert wavefile.getsampwidth() == 2
        assert wavefile.getframerate() == SAMPLE_RATE

        length = wavefile.getnframes()
        self.loaded_sounds[sound] = np.frombuffer(wavefile.readframes(length), dtype=np.int16).astype(np.float32) / (2**16/2)

    # Load optional ATC / Auto Overtake / C-ITS / Speed Bump / Cut-in chimes, short beeps & Korean voice WAVs
    self.loaded_nav_cues: dict[str, np.ndarray] = {}
    npilot_dir = os.path.join(BASEDIR, "openpilot/selfdrive/assets/sounds/npilot")
    cue_specs = [(p, c) for p in ("chime", "voice") for c in NAV_CUE_KEYS] + [
      (p, c) for p in ("beep", "chime", "voice", "hkmc") for c in CUTIN_CUE_KEYS
    ]
    for prefix, cue in cue_specs:
      key = f"{prefix}_{cue}"
      fpath = os.path.join(npilot_dir, f"{key}.wav")
      if not os.path.isfile(fpath):
        continue
      try:
        with wave.open(fpath, 'r') as wf:
          if wf.getnchannels() == 1 and wf.getsampwidth() == 2 and wf.getframerate() == SAMPLE_RATE:
            n = wf.getnframes()
            self.loaded_nav_cues[key] = np.frombuffer(wf.readframes(n), dtype=np.int16).astype(np.float32) / (2**16/2)
      except Exception:
        pass

  def trigger_cutin_cue(self, side: str, now: float | None = None) -> bool:
    mode = int(self.cutin_alert_sound)
    prefix = CUTIN_MODE_PREFIX.get(mode)
    want_car_chime = mode in EV4_CUTIN_CAR_CHIME_MODES
    if not prefix and not want_car_chime:
      return False
    if self.current_alert != AudibleAlert.none:
      return False
    cue_name = "cutin_left" if side == "left" else ("cutin_right" if side == "right" else "")
    if not cue_name:
      return False
    t_now = time.monotonic() if now is None else float(now)
    cd = NAV_CUE_COOLDOWN_S.get(cue_name, 4.5)
    if (t_now - self._cue_last_played.get(cue_name, -1e9)) < cd:
      return False
    triggered = False
    if want_car_chime:
      _write_ev4_cutin_car_chime_shm(side, mode, t_now)
      triggered = True
    if prefix and self.user_volume_scale > 0.0:
      asset_key = f"{prefix}_{cue_name}"
      if asset_key in self.loaded_nav_cues:
        self._cue_sound_key = asset_key
        self._cue_frame = 0
        triggered = True
    if triggered:
      self._cue_last_played[cue_name] = t_now
    return triggered

  def trigger_nav_cue(self, cue_name: str, now: float | None = None) -> bool:
    if self.nav_sound_mode <= 0 or self.user_volume_scale <= 0.0:
      return False
    if self.current_alert != AudibleAlert.none:
      return False
    prefix = "voice" if self.nav_sound_mode >= 2 else "chime"
    asset_key = f"{prefix}_{cue_name}"
    if asset_key not in self.loaded_nav_cues:
      return False
    t_now = time.monotonic() if now is None else float(now)
    cd = NAV_CUE_COOLDOWN_S.get(cue_name, 8.0)
    if (t_now - self._cue_last_played.get(cue_name, -1e9)) < cd:
      return False
    self._cue_last_played[cue_name] = t_now
    self._cue_sound_key = asset_key
    self._cue_frame = 0
    return True

  def poll_nav_cues(self, sm, now: float | None = None) -> None:
    t_now = time.monotonic() if now is None else float(now)
    if (t_now - self._last_cue_poll) < 0.10:
      return
    self._last_cue_poll = t_now

    ss = sm['selfdriveState'] if sm.alive.get('selfdriveState', False) else None
    engaged = bool(ss.enabled) if ss is not None else False
    active = bool(ss.active) if ss is not None else False

    # Parked web UI preview playback via soundd (avoids ALSA conflict when soundd owns audio stream)
    if not engaged and self.current_alert == AudibleAlert.none:
      v_parked = True
      if sm.alive.get('carState', False):
        try:
          v_parked = abs(float(sm['carState'].vEgo)) < 0.3
        except Exception:
          v_parked = False
      if v_parked:
        if os.path.isfile(NPILOT_SOUND_PREVIEW_SHM_PATH):
          try:
            st = os.stat(NPILOT_SOUND_PREVIEW_SHM_PATH)
            if st.st_mtime > self._last_preview_wall and (time.time() - st.st_mtime) <= 10.0:
              with open(NPILOT_SOUND_PREVIEW_SHM_PATH, "r", encoding="utf-8") as pf:
                pdata = json.load(pf)
              self._last_preview_wall = st.st_mtime
              req_keys = pdata.get("keys") if isinstance(pdata, dict) else None
              if isinstance(req_keys, list):
                self._preview_queue = [str(k) for k in req_keys[:2] if str(k) in self.loaded_nav_cues]
          except Exception:
            pass
        if self._cue_sound_key is None and self._preview_queue:
          self._cue_sound_key = self._preview_queue.pop(0)
          self._cue_frame = 0

    # 0) EV4 Multi-Radar Cut-in Warning (highest priority among non-critical cues; works in Cruise & MAD)
    cutin_side_now = ""
    if engaged or active:
      driver_busy = False
      if sm.alive.get('carState', False):
        try:
          cs = sm['carState']
          driver_busy = bool(cs.brakePressed or cs.gasPressed or cs.leftBlinker or cs.rightBlinker)
        except Exception:
          driver_busy = False
      if not driver_busy:
        try:
          ev4_d = read_ev4_adas_navi_shm(max_age_s=1.0)
        except Exception:
          ev4_d = None
        mr = ev4_d.get("multi_radar") if isinstance(ev4_d, dict) else None
        ci = mr.get("cutin") if isinstance(mr, dict) else None
        if isinstance(ci, dict) and bool(ci.get("active")) and bool(ci.get("alert", True)):
          d_ci = float(ci.get("dist_m", 0.0) or 0.0)
          y_ci_abs = abs(float(ci.get("y_lat_m", 9.9) or 9.9))
          lead_margin_m = 4.5 if y_ci_abs < 1.05 else 1.5
          lead_closer = False
          if d_ci > 0.0 and sm.alive.get('radarState', False):
            try:
              lo = sm['radarState'].leadOne
              lead_closer = bool(getattr(lo, "present", False) and float(lo.dRel) <= d_ci + lead_margin_m)
            except Exception:
              lead_closer = False
          if not lead_closer:
            sd = str(ci.get("side") or "")
            if sd in ("left", "right"):
              cutin_side_now = sd
    if cutin_side_now and cutin_side_now != self._prev_cutin_side:
      self.trigger_cutin_cue(cutin_side_now, t_now)
    self._prev_cutin_side = cutin_side_now

    # 1) ATC & Auto Overtake phase transitions (only when engaged)
    atc = None
    try:
      atc = read_ev4_atc_status_shm()
    except Exception:
      atc = None
    manual_ret_now = bool(
      engaged
      and isinstance(atc, dict)
      and (bool(atc.get("manual_return_alert", False)) or str(atc.get("phase") or "") == "manual_return")
    )
    if manual_ret_now and not self._prev_manual_return_alert:
      self.trigger_nav_cue("overtake_return_manual", t_now)
    self._prev_manual_return_alert = manual_ret_now

    if engaged and isinstance(atc, dict) and bool(atc.get("active")):
      act = str(atc.get("action") or "")
      phase = str(atc.get("phase") or "")
      cur_sig = (act, phase)
      if cur_sig != self._prev_atc_sig and phase in ("pre_blink", "lane_change", "turn"):
        # Avoid re-firing when transitioning pre_blink -> lane_change/turn for the same maneuver
        if not (self._prev_atc_sig[0] == act and self._prev_atc_sig[1] in ("pre_blink", "lane_change", "turn")):
          if act == "overtake_left":
            self.trigger_nav_cue("overtake_start", t_now)
          elif act in ("overtake_return_right", "keep_right_return"):
            self.trigger_nav_cue("overtake_return", t_now)
          elif act in ("pre_lane_left", "fork_left", "turn_left", "merge_yield_left"):
            self.trigger_nav_cue("atc_left", t_now)
          elif act in ("pre_lane_right", "fork_right", "turn_right"):
            self.trigger_nav_cue("atc_right", t_now)
      self._prev_atc_sig = cur_sig
    else:
      self._prev_atc_sig = ("", "")

    # 2) C-ITS red / pre-red stop transition
    cits = None
    try:
      cits = read_cits_stop_status_shm()
    except Exception:
      cits = None
    if (engaged or active) and isinstance(cits, dict) and bool(cits.get("active")):
      c_st = str(cits.get("state") or "")
      if c_st in ("stop", "pre_red") and self._prev_cits_active_state not in ("stop", "pre_red"):
        self.trigger_nav_cue("cits_red", t_now)
      self._prev_cits_active_state = c_st
    else:
      self._prev_cits_active_state = ""

    # 3) Speed bump approach (camType == 22 within 120m)
    bump_near = False
    if (engaged or active) and sm.alive.get('naviData', False):
      try:
        nd = sm['naviData']
        bump_near = (int(nd.camType) == 22) and (0 < int(nd.camLimitSpeedLeftDist) <= 120)
      except Exception:
        bump_near = False
    if bump_near and not self._prev_bump_near:
      self.trigger_nav_cue("speed_bump", t_now)
    self._prev_bump_near = bump_near

  def get_sound_data(self, frames): # get "frames" worth of data from the current alert sound, looping when required

    ret = np.zeros(frames, dtype=np.float32)

    if self.current_alert != AudibleAlert.none:
      self._cue_sound_key = None
      num_loops = sound_list[self.current_alert][1]
      sound_data = self.loaded_sounds[self.current_sound]
      written_frames = 0

      current_sound_frame = self.current_sound_frame % len(sound_data)
      loops = self.current_sound_frame // len(sound_data)

      while written_frames < frames and (num_loops is None or loops < num_loops):
        available_frames = sound_data.shape[0] - current_sound_frame
        frames_to_write = min(available_frames, frames - written_frames)
        ret[written_frames:written_frames+frames_to_write] = sound_data[current_sound_frame:current_sound_frame+frames_to_write]
        written_frames += frames_to_write
        self.current_sound_frame += frames_to_write
        current_sound_frame = self.current_sound_frame % len(sound_data)
        loops = self.current_sound_frame // len(sound_data)
        if self.pending_stop and current_sound_frame == 0:
          self.current_alert = AudibleAlert.none
          self.pending_stop = False
          break
      return ret * self.effective_volume()

    # Play ATC / overtake / C-ITS / speed-bump / cut-in cue while no alert is active
    # Cut-in cues are gated independently by cutin_alert_sound (never silenced when nav_sound_mode == 0).
    cue_key = self._cue_sound_key
    if cue_key is not None and self.user_volume_scale > 0.0:
      is_cutin_cue = cue_key.endswith("_cutin_left") or cue_key.endswith("_cutin_right")
      cue_enabled = (self.cutin_alert_sound > 0) if is_cutin_cue else (self.nav_sound_mode > 0)
      if self._last_preview_wall > 0.0 and (time.time() - self._last_preview_wall) <= 8.0:
        cue_enabled = True
      if cue_enabled:
        cue_data = self.loaded_nav_cues.get(cue_key)
        if cue_data is not None and self._cue_frame < len(cue_data):
          n_write = min(frames, len(cue_data) - self._cue_frame)
          ret[:n_write] = cue_data[self._cue_frame:self._cue_frame + n_write]
          self._cue_frame += n_write
          if self._cue_frame >= len(cue_data):
            self._cue_sound_key = None
        else:
          self._cue_sound_key = None
        return ret * float(min(MAX_VOLUME, max(0.0, self.current_volume * self.user_volume_scale)))
      self._cue_sound_key = None

    return ret

  def callback(self, data_out: np.ndarray, frames: int, time, status) -> None:
    if status:
      cloudlog.warning(f"soundd stream over/underflow: {status}")
    data_out[:frames, 0] = self.get_sound_data(frames)

  def update_alert(self, new_alert):
    current_alert_played_once = self.current_alert == AudibleAlert.none or self.current_sound_frame >= len(self.loaded_sounds[self.current_sound])
    # let looping sounds finish the current loop instead of cutting off mid tone
    if new_alert == AudibleAlert.none and self.current_alert != AudibleAlert.none and sound_list[self.current_alert][1] is None:
      if current_alert_played_once:
        self.pending_stop = True
      else:
        self.current_alert = AudibleAlert.none
        self.current_sound_frame = 0
      return
    self.pending_stop = False
    if self.current_alert != new_alert and (new_alert != AudibleAlert.none or current_alert_played_once):
      if new_alert in critical_max_sounds:
        self.ramp_start_volume = self.current_volume
        self.ramp_start_time = time.monotonic()
      self.current_alert = new_alert
      self.current_sound = new_alert
      self.current_sound_frame = 0

  def get_audible_alert(self, sm):
    if sm.updated['selfdriveState']:
      new_alert = sm['selfdriveState'].alertSound.raw
      self.update_alert(new_alert)
    elif check_selfdrive_timeout_alert(sm):
      self.update_alert(AudibleAlert.warningImmediateSystem)
      self.selfdrive_timeout_alert = True
    elif self.selfdrive_timeout_alert:
      self.update_alert(AudibleAlert.none)
      self.selfdrive_timeout_alert = False

  def calculate_volume(self, weighted_db):
    volume = ((weighted_db - AMBIENT_DB) / DB_SCALE) * (MAX_VOLUME - MIN_VOLUME) + MIN_VOLUME
    return math.pow(VOLUME_BASE, (np.clip(volume, MIN_VOLUME, MAX_VOLUME) - 1))

  @retry(attempts=10, delay=3)
  def get_stream(self, sd):
    # reload sounddevice to reinitialize portaudio
    sd._terminate()
    sd._initialize()
    return sd.OutputStream(channels=1, samplerate=SAMPLE_RATE, callback=self.callback, blocksize=SAMPLE_BUFFER)

  def soundd_thread(self):
    # sounddevice must be imported after forking processes
    import sounddevice as sd
    micd.patch_sounddevice(sd)

    sm = messaging.SubMaster(['selfdriveState', 'soundPressure', 'naviData', 'radarState', 'carState'])

    with self.get_stream(sd) as stream:
      rk = Ratekeeper(20)

      cloudlog.info(f"soundd stream started: {stream.samplerate=} {stream.channels=} {stream.dtype=} {stream.device=}, {stream.blocksize=}")
      while True:
        sm.update(0)
        self.refresh_user_volume_prefs()

        # freeze volume during alerts to avoid mic feedback increasing volume
        if sm.updated['soundPressure']:
          self.spl_filter_weighted.update(sm["soundPressure"].soundPressureWeightedDb)
          if self.current_alert == AudibleAlert.none:
            self.current_volume = self.calculate_volume(float(self.spl_filter_weighted.x))
        elif self.current_alert == AudibleAlert.none and not sm.alive['soundPressure']:
          self.current_volume = DEFAULT_VOLUME

        self.get_audible_alert(sm)
        self.poll_nav_cues(sm)

        if self.current_alert in critical_max_sounds:
          elapsed = time.monotonic() - self.ramp_start_time
          ramp_vol = float(np.interp(elapsed, [0, ALERT_RAMP_TIME], [self.ramp_start_volume, MAX_VOLUME]))
          self.current_volume = max(self.current_volume, ramp_vol)
          max_sound = critical_max_sounds[self.current_alert]
          if elapsed >= ALERT_MAX_TIME and self.current_sound != max_sound:
            self.current_sound = max_sound
            self.current_sound_frame = 0

        rk.keep_time()

        assert stream.active


def main():
  s = Soundd()
  s.soundd_thread()


if __name__ == "__main__":
  main()
