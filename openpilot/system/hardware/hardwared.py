#!/usr/bin/env python3
import fcntl
import os
import queue
import struct
import subprocess
import sys
import threading
import time
from collections import OrderedDict, namedtuple

import openpilot.cereal.messaging as messaging
from openpilot.cereal import log
from openpilot.cereal.services import SERVICE_LIST
from openpilot.common.api import is_comma_api_enabled
from openpilot.common.utils import strip_deprecated_keys
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.params import Params
from openpilot.common.realtime import DT_HW, set_core_affinity
from openpilot.selfdrive.selfdrived.alertmanager import set_offroad_alert
from openpilot.common.hardware import HARDWARE, COMMA_HARDWARE, PC
from openpilot.common.basedir import BASEDIR
from openpilot.common.git import get_short_branch
from openpilot.common.hardware.usb import CHESTNUT_FW_VERSION, CHESTNUT_USB_PRODUCT, get_usb_state, get_usb_topology, is_chestnut_usb_id, set_usb_state
from openpilot.common.linux import LinuxSystemStats
from openpilot.system.loggerd.config import get_available_percent
from openpilot.common.swaglog import cloudlog
from openpilot.system.hardware.power_monitoring import PowerMonitoring
from openpilot.system.hardware.fan_controller import FanController
from openpilot.system.hardware.chestnut.monitoring import chestnut_state_thread
from openpilot.system.hardware.chestnut.status import ChestnutStatus
from openpilot.common.version import terms_version, training_version
from openpilot.system.athena.registration import UNREGISTERED_DONGLE_ID

ThermalStatus = log.DeviceState.ThermalStatus
NetworkType = log.DeviceState.NetworkType
NetworkStrength = log.DeviceState.NetworkStrength
TEMP_TAU = 5.   # 5s time constant
DISCONNECT_TIMEOUT = 5.  # wait 5 seconds before going offroad after disconnect so you get an alert
PANDA_STATES_TIMEOUT = round(1000 / SERVICE_LIST['pandaStates'].frequency * 1.5)  # 1.5x the expected pandaState frequency
ONROAD_CYCLE_TIME = 1  # seconds to wait offroad after requesting an onroad cycle

CAN_SILENT_OFFROAD_S = 45.0
CAN_INVALID_OFFROAD_S = 45.0
CAN_COLD_ICCU_OFFROAD_S = 15.0
CAN_POST_DRIVE_INVALID_OFFROAD_S = 6.0
CAN_POST_DRIVE_BUS1_SILENT_S = 4.0
CAN_WAKE_MIN_DELTA = 50
CAN_WAKE_CONFIRM_TICKS = 2
CAN_SUPPRESS_HOLD_S = 3.5

OBD_PARK_PAUSE_LEASE_PATH = "/dev/shm/ev4_obd_park_pause_lease"
OBD_PARK_PAUSE_MAX_TTL_S = 30.0

try:
  from opendbc.car import structs as _car_structs
  _GEAR_SHIFTER_PARK = _car_structs.CarState.GearShifter.park
except Exception:
  _GEAR_SHIFTER_PARK = None


def _is_gear_park(gear_shifter) -> bool:
  if gear_shifter is None:
    return False
  if _GEAR_SHIFTER_PARK is not None:
    try:
      if gear_shifter == _GEAR_SHIFTER_PARK:
        return True
    except Exception:
      pass
  return str(gear_shifter).lower() == "park"


def _has_valid_obd_park_pause_lease(path: str = OBD_PARK_PAUSE_LEASE_PATH, now_boot_s: float | None = None) -> bool:
  try:
    with open(path, "r", encoding="utf-8") as fp:
      expiry_s = float(fp.read().strip())
    if now_boot_s is None:
      if hasattr(time, "CLOCK_BOOTTIME"):
        now_s = float(time.clock_gettime(time.CLOCK_BOOTTIME))
      else:
        now_s = float(time.monotonic())
    else:
      now_s = float(now_boot_s)
    return (expiry_s > now_s) and ((expiry_s - now_s) <= OBD_PARK_PAUSE_MAX_TTL_S)
  except Exception:
    return False


class ObdParkPauseGate:
  """Fail-safe gate allowing temporary offroad OBD diagnostics only while parked in P with openpilot disengaged."""

  def __init__(self) -> None:
    self.active: bool = False

  def update(
    self,
    *,
    lease_active: bool,
    started: bool,
    cs_alive: bool,
    gear_park: bool,
    standstill: bool,
    v_ego: float,
    engaged: bool,
  ) -> bool:
    if not lease_active:
      self.active = False
      return False
    if self.active:
      return True
    if not started:
      self.active = True
      return True
    if cs_alive and gear_park and standstill and abs(float(v_ego)) < 0.1 and (not engaged):
      self.active = True
      return True
    return False


class DeviceStateCadence:
  """Maintains a stable 2Hz deviceState publish cadence even when pandaStates jitters or times out."""

  def __init__(self, dt: float = DT_HW, early_tol_s: float = 0.05):
    self.dt = float(dt)
    self.early_tol_s = float(early_tol_s)
    self.next_pub_ts: float | None = None

  def should_publish(self, now: float, frame_tick: bool, ign_edge: bool) -> bool:
    if self.next_pub_ts is None:
      self.next_pub_ts = now

    due_pub = (frame_tick and now >= (self.next_pub_ts - self.early_tol_s)) or (now >= self.next_pub_ts)
    if not due_pub and not ign_edge:
      return False

    if ign_edge or now > (self.next_pub_ts + self.dt):
      self.next_pub_ts = now + self.dt
    else:
      self.next_pub_ts += self.dt
    return True


class CanSilentIgnitionGuard:
  """Prevents ghost onroad drain when vehicle harness ignitionLine stays HIGH after CAN bus sleeps or while EV4 charges (bus 1 silent, canValid=False)."""

  def __init__(self, silent_offroad_s: float = CAN_SILENT_OFFROAD_S,
               wake_min_delta: int = CAN_WAKE_MIN_DELTA,
               wake_confirm_ticks: int = CAN_WAKE_CONFIRM_TICKS,
               invalid_offroad_s: float = CAN_INVALID_OFFROAD_S,
               suppress_hold_s: float = CAN_SUPPRESS_HOLD_S,
               post_drive_invalid_offroad_s: float = CAN_POST_DRIVE_INVALID_OFFROAD_S,
               post_drive_bus1_silent_s: float = CAN_POST_DRIVE_BUS1_SILENT_S,
               cold_iccu_offroad_s: float = CAN_COLD_ICCU_OFFROAD_S):
    self.silent_offroad_s = float(silent_offroad_s)
    self.invalid_offroad_s = float(invalid_offroad_s)
    self.cold_iccu_offroad_s = float(cold_iccu_offroad_s)
    self.post_drive_invalid_offroad_s = float(post_drive_invalid_offroad_s)
    self.post_drive_bus1_silent_s = float(post_drive_bus1_silent_s)
    self.wake_min_delta = int(wake_min_delta)
    self.wake_confirm_ticks = int(wake_confirm_ticks)
    self.suppress_hold_s = float(suppress_hold_s)
    self.suppressed = False
    self._suppressed_since: float | None = None
    self._prev_rx_total: int | None = None
    self._prev_bus1_rx_total: int | None = None
    self._rx_progress_total = 0
    self._bus1_progress_total = 0
    self._last_rx_activity_ts: float | None = None
    self._last_bus1_rx_ts: float | None = None
    self._can_invalid_since: float | None = None
    self._cold_silent_since: float | None = None
    self._wake_requires_bus1 = False
    self._wake_ticks = 0
    self._saw_bus01_traffic = False
    self._saw_bus1_traffic = False
    self._saw_can_invalid_onroad = False

  def update(self, *, now: float, raw_ignition: bool, ignition_can: bool, in_car: bool,
             bus01_rx_total: int, started: bool, can_valid: bool | None, v_ego: float = 0.0,
             bus1_rx_total: int | None = None) -> bool:
    if self._last_rx_activity_ts is None:
      self._last_rx_activity_ts = now
    if bus1_rx_total is not None and self._last_bus1_rx_ts is None:
      self._last_bus1_rx_ts = now

    delta_rx = 0
    if self._prev_rx_total is not None:
      if bus01_rx_total >= self._prev_rx_total:
        delta_rx = bus01_rx_total - self._prev_rx_total
      else:
        # Counter reset (panda reconnect/reboot)
        delta_rx = bus01_rx_total
    self._prev_rx_total = bus01_rx_total

    delta_bus1 = 0
    if bus1_rx_total is not None:
      if self._prev_bus1_rx_total is not None:
        if bus1_rx_total >= self._prev_bus1_rx_total:
          delta_bus1 = bus1_rx_total - self._prev_bus1_rx_total
        else:
          delta_bus1 = bus1_rx_total
      self._prev_bus1_rx_total = bus1_rx_total
      if delta_bus1 > 0:
        self._last_bus1_rx_ts = now
        self._bus1_progress_total += delta_bus1
        if self._bus1_progress_total >= 20:
          self._saw_bus1_traffic = True

    if delta_rx > 0:
      self._last_rx_activity_ts = now
      self._rx_progress_total += delta_rx
      if self._rx_progress_total >= 20:
        self._saw_bus01_traffic = True

    if started and can_valid is False and v_ego < 0.3:
      self._saw_can_invalid_onroad = True
      if self._can_invalid_since is None:
        self._can_invalid_since = now
    elif can_valid is True or v_ego >= 0.3:
      self._saw_can_invalid_onroad = False
      self._can_invalid_since = None

    if started and can_valid is None and delta_rx == 0 and v_ego < 0.3:
      if self._cold_silent_since is None:
        self._cold_silent_since = now
    else:
      self._cold_silent_since = None

    if not raw_ignition or not in_car:
      self.suppressed = False
      self._suppressed_since = None
      self._wake_requires_bus1 = False
      self._can_invalid_since = None
      self._cold_silent_since = None
      self._wake_ticks = 0
      return raw_ignition

    if ignition_can:
      self.suppressed = False
      self._suppressed_since = None
      self._wake_requires_bus1 = False
      self._can_invalid_since = None
      self._cold_silent_since = None
      self._wake_ticks = 0
      return True

    if self.suppressed:
      # Hold offroad briefly after suppressing so panda relay-open transient bursts (e.g. EV4 Bus 1) don't cause instant ghost re-wake
      if self._suppressed_since is not None and (now - self._suppressed_since) < self.suppress_hold_s:
        self._wake_ticks = 0
        return False
      if self._wake_requires_bus1 and not self._saw_bus1_traffic and (now - self._last_rx_activity_ts) >= 10.0:
        self._wake_requires_bus1 = False
      wake_delta = delta_bus1 if ((self._wake_requires_bus1 or self._saw_bus1_traffic) and bus1_rx_total is not None) else delta_rx
      if wake_delta >= self.wake_min_delta:
        self._wake_ticks += 1
        if self._wake_ticks >= self.wake_confirm_ticks:
          self.suppressed = False
          self._suppressed_since = None
          self._wake_requires_bus1 = False
          self._can_invalid_since = None
          self._cold_silent_since = None
          self._wake_ticks = 0
          return True
      else:
        self._wake_ticks = 0
      return False

    silent_s = max(0.0, now - self._last_rx_activity_ts)
    cold_silent_s = max(0.0, now - self._cold_silent_since) if self._cold_silent_since is not None else 0.0
    car_stopped = (v_ego < 0.3)
    can_sleep_confirmed = (can_valid is False) if (can_valid is not None) else True
    armed = self._saw_bus01_traffic or self._saw_can_invalid_onroad
    cold_silent_timeout = bool(started and car_stopped and can_valid is None and cold_silent_s >= self.silent_offroad_s)
    if (armed and car_stopped and can_sleep_confirmed and silent_s >= self.silent_offroad_s) or cold_silent_timeout:
      self.suppressed = True
      self._suppressed_since = now
      self._cold_silent_since = None
      self._wake_requires_bus1 = False
      self._wake_ticks = 0
      return False

    # EV4 post-drive shutdown & charging keepalive:
    # 1) After real Bus 1 traffic was seen (post-drive shutdown), if ADAS Bus 1 goes silent (>=10s)
    #    while canValid=False (>=12s) and car is stopped, suppress promptly BEFORE camera Bus 2 TX NAK storms.
    # 2) On cold boot without Bus 1 traffic (e.g. ICCU charging wake), suppress after invalid_offroad_s (45s).
    bus1_silent_s = max(0.0, now - self._last_bus1_rx_ts) if self._last_bus1_rx_ts is not None else silent_s
    can_invalid_s = max(0.0, now - self._can_invalid_since) if self._can_invalid_since is not None else 0.0
    post_drive_shutdown = (
      self._saw_bus1_traffic
      and bus1_rx_total is not None
      and can_invalid_s >= self.post_drive_invalid_offroad_s
      and bus1_silent_s >= self.post_drive_bus1_silent_s
    )
    cold_iccu_fast = (
      bus1_rx_total is not None
      and not self._saw_bus1_traffic
      and self._saw_bus01_traffic
      and can_invalid_s >= self.cold_iccu_offroad_s
      and bus1_silent_s >= self.cold_iccu_offroad_s
    )
    cold_iccu_charging = cold_iccu_fast or (
      can_invalid_s >= self.invalid_offroad_s
      and (bus1_rx_total is None or bus1_silent_s >= self.silent_offroad_s)
    )
    if started and car_stopped and can_valid is False and (post_drive_shutdown or cold_iccu_charging):
      self.suppressed = True
      self._suppressed_since = now
      bus0_recently_active = (delta_rx > 0) or ((now - self._last_rx_activity_ts) < 5.0)
      self._wake_requires_bus1 = bool(bus1_rx_total is not None and (self._saw_bus1_traffic or bus0_recently_active))
      self._wake_ticks = 0
      return False

    return True


def _panda_logical_bus01_rx_totals(valid_pandas) -> tuple[int, int]:
  """Map Panda hardware canState0/1/2 counters to logical Bus 0 + Bus 1 RX totals.

  Panda can_health[0..2] is indexed by hardware transceiver (can_number), not logical bus:
  when harnessStatus == flipped (e.g. Kia EV4 Q-harness), logical Bus 0 (vehicle ECAN)
  maps to canState2 while canState0 is logical Bus 2 (camera). Reading canState0 as Bus 0
  caused CanSilentIgnitionGuard to miss active Bus 0 ICCU charging frames while onroad
  (relay open) and immediately re-wake 3.5s after going offroad when relay closure shorted
  Bus 0 back into canState0.
  """
  bus01_rx_total = 0
  bus1_rx_total = 0
  for ps in valid_pandas:
    bus0_rx = int(ps.canState2.totalRxCnt) if ps.harnessStatus == log.PandaState.HarnessStatus.flipped else int(ps.canState0.totalRxCnt)
    bus1_rx = int(ps.canState1.totalRxCnt)
    bus01_rx_total += bus0_rx + bus1_rx
    bus1_rx_total += bus1_rx
  return bus01_rx_total, bus1_rx_total

class Chestnut:
  # flash before going onroad, modeld ignores chestnut until the product string matches
  MAX_ATTEMPTS = 3
  RETRY_INTERVAL = 20.
  STARTUP_TIMEOUT = 30.

  def __init__(self):
    self.thread: threading.Thread | None = None
    self.attempts = 0
    self.last_attempt = 0.
    self.flashed = False
    self.mismatch = False

  @property
  def flashing(self) -> bool:
    return self.thread is not None and self.thread.is_alive() and time.monotonic() - self.last_attempt < self.STARTUP_TIMEOUT

  @property
  def failed(self) -> bool:
    return self.mismatch and self.attempts >= self.MAX_ATTEMPTS and self.thread is not None and not self.thread.is_alive() and not self.flashed

  def flash(self) -> None:
    ret = subprocess.run(["sudo", sys.executable, os.path.join(BASEDIR, "openpilot/system/hardware/chestnut/flash.py"), CHESTNUT_FW_VERSION],
                         stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, check=False)
    cloudlog.event("chestnut flash done", returncode=ret.returncode, output=ret.stdout[-1000:], error=ret.returncode != 0)
    self.flashed = ret.returncode == 0

  def update(self, offroad: bool, usb_state: list[dict]) -> None:
    self.mismatch = any(is_chestnut_usb_id(d["vendorId"], d["productId"], include_bootloader=True) and
                        d["product"] != CHESTNUT_USB_PRODUCT for d in usb_state)
    if not self.mismatch:
      self.flashed = False
      return

    if not offroad or self.flashed or self.attempts >= self.MAX_ATTEMPTS:
      return
    if self.thread is not None and self.thread.is_alive():
      return
    if self.attempts > 0 and time.monotonic() - self.last_attempt < self.RETRY_INTERVAL:
      return

    self.attempts += 1
    self.last_attempt = time.monotonic()
    cloudlog.warning(f"chestnut firmware out of date, flashing (attempt {self.attempts})")
    self.thread = threading.Thread(target=self.flash, daemon=True)
    self.thread.start()


ThermalBand = namedtuple("ThermalBand", ['min_temp', 'max_temp'])
HardwareState = namedtuple("HardwareState", ['network_type', 'network_info', 'network_strength', 'network_stats',
                                             'network_metered', 'modem_temps', 'usb_state'])

# List of thermal bands. We will stay within this region as long as we are within the bounds.
# When exiting the bounds, we'll jump to the lower or higher band. Bands are ordered in the dict.
if HARDWARE.get_device_type() == "mici":
  THERMAL_BANDS = OrderedDict({
    ThermalStatus.ok: ThermalBand(None, 100.0),
    ThermalStatus.overheated: ThermalBand(92.0, 107.),
    ThermalStatus.critical: ThermalBand(98.0, None),
  })
else:
  THERMAL_BANDS = OrderedDict({
    ThermalStatus.ok: ThermalBand(None, 96.0),
    ThermalStatus.overheated: ThermalBand(88.0, 107.),
    ThermalStatus.critical: ThermalBand(94.0, None),
  })

# Override to highest thermal band when offroad and above this temp
OFFROAD_DANGER_TEMP = 85 if HARDWARE.get_device_type() == "mici" else 75

prev_offroad_states: dict[str, tuple[bool, str | None]] = {}



def set_offroad_alert_if_changed(offroad_alert: str, show_alert: bool, extra_text: str | None=None):
  # When show_alert is False, extra_text (e.g. changing CPU temp) is unused; normalize so we don't
  # hammer Params().remove() + fsync every 0.5s onroad and stall deviceState heartbeat!
  state = (bool(show_alert), extra_text if show_alert else None)
  if prev_offroad_states.get(offroad_alert, None) == state:
    return
  prev_offroad_states[offroad_alert] = state
  set_offroad_alert(offroad_alert, show_alert, extra_text)

def touch_thread(end_event):
  count = 0

  pm = messaging.PubMaster(["touch"])

  event_format = "llHHi"
  event_size = struct.calcsize(event_format)
  event_frame = []

  with open("/dev/input/by-path/platform-894000.i2c-event", "rb") as event_file:
    fcntl.fcntl(event_file, fcntl.F_SETFL, os.O_NONBLOCK)
    while not end_event.is_set():
      if (count % int(1. / DT_HW)) == 0:
        event = event_file.read(event_size)
        if event:
          (sec, usec, etype, code, value) = struct.unpack(event_format, event)
          if etype != 0 or code != 0 or value != 0:
            touch = log.Touch.new_message()
            touch.sec = sec
            touch.usec = usec
            touch.type = etype
            touch.code = code
            touch.value = value
            event_frame.append(touch)
          else: # end of frame, push new log
            msg = messaging.new_message('touch', len(event_frame), valid=True)
            msg.touch = event_frame
            pm.send('touch', msg)
            event_frame = []
          continue

      count += 1
      time.sleep(DT_HW)


def hw_state_thread(end_event, hw_queue):
  """Handles non critical hardware state, and sends over queue"""
  if COMMA_HARDWARE:
    try:
      set_core_affinity([0, 2])
    except Exception:
      pass
  count = 0
  prev_hw_state = None
  prev_usb_topology = set()

  while not end_event.is_set():
    usb_topology = get_usb_topology()
    usb_changed = usb_topology != prev_usb_topology

    # these are expensive calls. update every 10s or when USB devices change
    if (count % int(10. / DT_HW)) == 0 or usb_changed:
      prev_usb_topology = usb_topology
      try:
        network_type = HARDWARE.get_network_type()
        modem_temps = HARDWARE.get_modem_temperatures()
        if len(modem_temps) == 0 and prev_hw_state is not None:
          modem_temps = prev_hw_state.modem_temps

        tx, rx = HARDWARE.get_modem_data_usage()

        hw_state = HardwareState(
          network_type=network_type,
          network_info=HARDWARE.get_network_info(),
          network_strength=HARDWARE.get_network_strength(network_type),
          network_stats={'wwanTx': tx, 'wwanRx': rx},
          network_metered=HARDWARE.get_network_metered(network_type),
          modem_temps=modem_temps,
          usb_state=get_usb_state(),
        )

        try:
          hw_queue.put_nowait(hw_state)
        except queue.Full:
          pass

        prev_hw_state = hw_state
      except Exception:
        cloudlog.exception("Error getting hardware state")

    count += 1
    time.sleep(DT_HW)


class AsyncHardwareParamsCache:
  """Offloads periodic /data disk reads & writes from hardware_thread so UFS/ext4 stalls never freeze deviceState."""

  def __init__(self, params: Params, *, refresh_s: float = 1.0):
    self._params = params
    self._refresh_s = max(0.25, float(refresh_s))
    self._lock = threading.Lock()
    self._wake = threading.Event()
    self._write_q: queue.SimpleQueue[tuple[str, object, bool]] = queue.SimpleQueue()
    self._free_space_pct: float = get_available_percent(default=100.0)
    self._last_athena_ping: object = self._safe_get("LastAthenaPingTime")
    self._chestnut_loading: bool = self._safe_get_bool("ChestnutLoading")
    self._chestnut_active: object = self._safe_get("ChestnutActive")
    self._onroad_cycle_pending: bool = False
    self._pending_network_metered: bool | None = None

  def _safe_get(self, key: str) -> object:
    try:
      return self._params.get(key)
    except Exception:
      return None

  def _safe_get_bool(self, key: str) -> bool:
    try:
      return bool(self._params.get_bool(key))
    except Exception:
      return False

  def snapshot(self) -> tuple[float, object, bool, object]:
    with self._lock:
      return (self._free_space_pct, self._last_athena_ping, self._chestnut_loading, self._chestnut_active)

  def consume_onroad_cycle(self) -> bool:
    with self._lock:
      pending = self._onroad_cycle_pending
      self._onroad_cycle_pending = False
      return pending

  def enqueue_put(self, key: str, value: object, *, is_bool: bool = False) -> None:
    self._write_q.put((key, value, is_bool))
    self._wake.set()

  def enqueue_network_metered(self, metered: bool) -> None:
    with self._lock:
      self._pending_network_metered = bool(metered)
    self._wake.set()

  def step_once(self) -> None:
    # 1) Drain queued non-blocking writes & reconcile NetworkMetered off hardware_thread
    while True:
      try:
        key, val, is_bool = self._write_q.get_nowait()
      except queue.Empty:
        break
      try:
        if is_bool:
          self._params.put_bool(key, bool(val), block=True)
        else:
          self._params.put(key, val, block=True)
      except Exception:
        pass

    with self._lock:
      desired_metered = self._pending_network_metered
      self._pending_network_metered = None
    if desired_metered is not None:
      try:
        if self._params.get("NetworkMetered") != desired_metered:
          self._params.put_bool("NetworkMetered", desired_metered, block=True)
      except Exception:
        pass

    # 2) Refresh cached /data metrics & check OnroadCycleRequested
    free_pct = get_available_percent(default=100.0)
    last_ping = self._safe_get("LastAthenaPingTime")
    ch_loading = self._safe_get_bool("ChestnutLoading")
    ch_active = self._safe_get("ChestnutActive")
    cycle_req = False
    if self._safe_get_bool("OnroadCycleRequested"):
      try:
        self._params.put_bool("OnroadCycleRequested", False, block=False)
      except Exception:
        pass
      cycle_req = True

    with self._lock:
      self._free_space_pct = free_pct
      self._last_athena_ping = last_ping
      self._chestnut_loading = ch_loading
      self._chestnut_active = ch_active
      if cycle_req:
        self._onroad_cycle_pending = True

  def run(self, end_event: threading.Event) -> None:
    if COMMA_HARDWARE:
      try:
        set_core_affinity([0, 2])
      except Exception:
        pass
    while not end_event.is_set():
      try:
        self.step_once()
      except Exception:
        cloudlog.exception("AsyncHardwareParamsCache step failed")
      self._wake.wait(self._refresh_s)
      self._wake.clear()


def hardware_thread(end_event, hw_queue, params_cache: AsyncHardwareParamsCache | None = None) -> None:
  if COMMA_HARDWARE:
    try:
      # Pin 2Hz deviceState publisher to quiet Silver core 3 so Core 4/Core 1 load never stalls heartbeat
      set_core_affinity([3])
    except Exception:
      pass
  system_stats = LinuxSystemStats() if sys.platform == "linux" else None
  pm = messaging.PubMaster(['deviceState'])
  sm = messaging.SubMaster(["peripheralState", "gpsLocationExternal", "selfdriveState", "pandaStates", "chestnutState", "carState"], poll="pandaStates")
  can_ign_guard = CanSilentIgnitionGuard()
  obd_park_gate = ObdParkPauseGate()
  device_state_cadence = DeviceStateCadence(DT_HW)

  count = 0

  onroad_conditions: dict[str, bool] = {
    "ignition": False,
    "not_onroad_cycle": True,
    "not_obd_diag": True,
    "device_temp_good": True,
  }
  startup_conditions: dict[str, bool] = {}
  startup_conditions_prev: dict[str, bool] = {}

  off_ts: float | None = None
  started_ts: float | None = None
  started_seen = False
  startup_blocked_ts: float | None = None
  startup_blocked_is_error = False
  thermal_status = ThermalStatus.ok

  last_hw_state = HardwareState(
    network_type=NetworkType.none,
    network_info=None,
    network_metered=False,
    network_strength=NetworkStrength.unknown,
    network_stats={'wwanTx': -1, 'wwanRx': -1},
    modem_temps=[],
    usb_state=get_usb_state(),
  )

  all_temp_filter = FirstOrderFilter(0., TEMP_TAU, DT_HW, initialized=False)
  offroad_temp_filter = FirstOrderFilter(0., TEMP_TAU, DT_HW, initialized=False)
  should_start_prev = False
  in_car = False
  engaged_prev = False
  pwrsave = False
  check_metered = True
  offroad_cycle_count = 0

  params = Params()
  if params_cache is None:
    params_cache = AsyncHardwareParamsCache(params)
  power_monitor = PowerMonitoring()

  uptime_offroad: float = params.get("UptimeOffroad", return_default=True)
  uptime_onroad: float = params.get("UptimeOnroad", return_default=True)
  last_uptime_ts: float = time.monotonic()

  HARDWARE.initialize_hardware()
  thermal_config = HARDWARE.get_thermal_config()

  fan_controller = FanController(int(1./DT_HW))
  chestnut = Chestnut()
  chestnut_status = ChestnutStatus()
  branch = get_short_branch()

  while not end_event.is_set():
    sm.update(PANDA_STATES_TIMEOUT)

    pandaStates = sm['pandaStates']
    peripheralState = sm['peripheralState']

    # handle requests to cycle system started state (non-blocking via AsyncHardwareParamsCache)
    if params_cache.consume_onroad_cycle():
      offroad_cycle_count = sm.frame
    onroad_conditions["not_onroad_cycle"] = (sm.frame - offroad_cycle_count) >= ONROAD_CYCLE_TIME * SERVICE_LIST['pandaStates'].frequency

    try:
      cs_alive_gate = sm.alive['carState'] and (started_ts is not None)
      gear_park_gate = _is_gear_park(sm['carState'].gearShifter) if cs_alive_gate else False
      standstill_gate = bool(sm['carState'].standstill) if cs_alive_gate else False
      v_ego_gate = float(sm['carState'].vEgo) if cs_alive_gate else 0.0
      engaged_gate = bool(sm['selfdriveState'].enabled) if (sm.alive['selfdriveState'] and (started_ts is not None)) else False
      prev_obd_paused = obd_park_gate.active
      obd_park_paused = obd_park_gate.update(
        lease_active=_has_valid_obd_park_pause_lease(),
        started=started_ts is not None,
        cs_alive=cs_alive_gate,
        gear_park=gear_park_gate,
        standstill=standstill_gate,
        v_ego=v_ego_gate,
        engaged=engaged_gate,
      )
      if obd_park_paused != prev_obd_paused:
        cloudlog.warning(f"ObdParkPauseGate {'entered temporary offroad (Park OBD diag)' if obd_park_paused else 'released (resuming onroad)'}")
    except Exception:
      cloudlog.exception("ObdParkPauseGate update failed")
      obd_park_gate.active = False
      obd_park_paused = False
    onroad_conditions["not_obd_diag"] = not obd_park_paused

    if sm.updated['pandaStates'] and len(pandaStates) > 0:

      # Set ignition based on any panda connected
      valid_pandas = [ps for ps in pandaStates if ps.pandaType != log.PandaState.PandaType.unknown]
      raw_ignition = any(ps.ignitionLine or ps.ignitionCan for ps in valid_pandas)
      ignition_can = any(ps.ignitionCan for ps in valid_pandas)
      bus01_rx_total, bus1_rx_total = _panda_logical_bus01_rx_totals(valid_pandas)

      pandaState = pandaStates[0]

      in_car = pandaState.harnessStatus != log.PandaState.HarnessStatus.notConnected

      if obd_park_paused:
        onroad_conditions["ignition"] = raw_ignition
      else:
        cs_alive = sm.alive['carState'] and (started_ts is not None)
        can_valid = bool(sm['carState'].canValid) if cs_alive else None
        v_ego = float(sm['carState'].vEgo) if cs_alive else 0.0
        prev_suppressed = can_ign_guard.suppressed
        onroad_conditions["ignition"] = can_ign_guard.update(
          now=time.monotonic(),
          raw_ignition=raw_ignition,
          ignition_can=ignition_can,
          in_car=in_car,
          bus01_rx_total=bus01_rx_total,
          started=started_ts is not None,
          can_valid=can_valid,
          v_ego=v_ego,
          bus1_rx_total=bus1_rx_total,
        )
        if can_ign_guard.suppressed != prev_suppressed:
          cloudlog.warning(
            f"CanSilentIgnitionGuard {'suppressed ghost ignition' if can_ign_guard.suppressed else 'cleared (CAN resumed)'} "
            f"(bus01={bus01_rx_total}, bus1={bus1_rx_total}, wake_bus1={can_ign_guard._wake_requires_bus1})"
          )

    elif (time.monotonic() - sm.recv_time['pandaStates']) > DISCONNECT_TIMEOUT:
      if onroad_conditions["ignition"]:
        onroad_conditions["ignition"] = False
        cloudlog.error("panda timed out onroad")

    # Run at 2Hz, plus either edge of ignition (with monotonic fallback if pandaStates jitters/times out)
    ign_edge = (started_ts is not None) != all(onroad_conditions.values())
    frame_tick = (sm.frame % round(SERVICE_LIST['pandaStates'].frequency * DT_HW)) == 0
    if not device_state_cadence.should_publish(time.monotonic(), frame_tick, ign_edge):
      continue

    msg = messaging.new_message('deviceState', valid=True)
    msg.deviceState = thermal_config.get_msg()
    msg.deviceState.deviceType = HARDWARE.get_device_type()

    try:
      last_hw_state = hw_queue.get_nowait()
      check_metered = True
    except queue.Empty:
      pass

    memory_usage = system_stats.memory_usage_percent() if system_stats is not None else 0.
    cpu_usage = system_stats.cpu_usage_percent() if system_stats is not None else []

    free_space_pct, last_ping_cached, chestnut_loading_cached, chestnut_active_cached = params_cache.snapshot()
    msg.deviceState.freeSpacePercent = free_space_pct
    msg.deviceState.memoryUsagePercent = int(round(memory_usage))
    msg.deviceState.gpuUsagePercent = int(round(HARDWARE.get_gpu_usage_percent()))
    online_cpu_usage = [int(round(n)) for n in cpu_usage]
    offline_cpu_usage = [0., ] * (len(msg.deviceState.cpuTempC) - len(online_cpu_usage))
    msg.deviceState.cpuUsagePercent = online_cpu_usage + offline_cpu_usage

    msg.deviceState.networkType = last_hw_state.network_type
    msg.deviceState.networkMetered = last_hw_state.network_metered
    msg.deviceState.networkStrength = last_hw_state.network_strength
    msg.deviceState.networkStats = last_hw_state.network_stats
    if last_hw_state.network_info is not None:
      msg.deviceState.networkInfo = last_hw_state.network_info

    msg.deviceState.modemTempC = last_hw_state.modem_temps

    msg.deviceState.screenBrightnessPercent = HARDWARE.get_screen_brightness()

    set_usb_state(msg.deviceState, last_hw_state.usb_state)
    chestnut.update(started_ts is None, last_hw_state.usb_state)
    chestnut_state = sm["chestnutState"]
    chestnut_valid = sm.alive["chestnutState"] and sm.valid["chestnutState"]
    chestnut_status.update(started_ts is None or not onroad_conditions["ignition"], branch, last_hw_state.usb_state, chestnut.failed,
                           chestnut_loading_cached, chestnut_active_cached,
                           chestnut_state if chestnut_valid else None, set_offroad_alert_if_changed)
    # this subset is only used for offroad
    temp_sources = [
      msg.deviceState.memoryTempC,
      max(msg.deviceState.cpuTempC, default=0.),
      max(msg.deviceState.gpuTempC, default=0.),
    ]
    offroad_comp_temp = offroad_temp_filter.update(max(temp_sources))

    # this drives the thermal status while onroad
    temp_sources.append(max(msg.deviceState.pmicTempC, default=0.))
    all_comp_temp = all_temp_filter.update(max(temp_sources))
    msg.deviceState.maxTempC = all_comp_temp

    msg.deviceState.fanSpeedPercentDesired = fan_controller.update(all_comp_temp, onroad_conditions["ignition"])

    is_offroad_for_5_min = (started_ts is None) and ((not started_seen) or (off_ts is None) or (time.monotonic() - off_ts > 60 * 5))
    if is_offroad_for_5_min and offroad_comp_temp > OFFROAD_DANGER_TEMP:
      # if device is offroad and already hot without the extra onroad load,
      # we want to cool down first before increasing load
      thermal_status = ThermalStatus.critical
    else:
      current_band = THERMAL_BANDS[thermal_status]
      band_idx = list(THERMAL_BANDS.keys()).index(thermal_status)
      if current_band.min_temp is not None and all_comp_temp < current_band.min_temp:
        thermal_status = list(THERMAL_BANDS.keys())[band_idx - 1]
      elif current_band.max_temp is not None and all_comp_temp > current_band.max_temp:
        thermal_status = list(THERMAL_BANDS.keys())[band_idx + 1]

    # **** starting logic ****
    # Must be at an engageable thermal band to go onroad (also drives thermal alert onroad)
    startup_conditions["device_temp_engageable"] = thermal_status < ThermalStatus.overheated
    startup_conditions["free_space"] = msg.deviceState.freeSpacePercent > 2
    startup_conditions["not_flashing_chestnut"] = not chestnut.flashing

    # Startup params are only evaluated while offroad (started_ts is None); skip ~9 /data reads per tick onroad
    # so UFS/ext4 discard stalls can never block the 2Hz deviceState heartbeat while driving.
    if started_ts is None:
      startup_conditions["up_to_date"] = params.get("Offroad_ConnectivityNeeded") is None or params.get_bool("DisableUpdates") or params.get_bool("SnoozeUpdate")
      startup_conditions["no_excessive_actuation"] = params.get("Offroad_ExcessiveActuation") is None
      startup_conditions["not_uninstalling"] = not params.get_bool("DoUninstall")
      startup_conditions["accepted_terms"] = params.get("HasAcceptedTerms") == terms_version
      startup_conditions["completed_training"] = params.get("CompletedTrainingVersion") == training_version
      startup_conditions["not_driver_view"] = not params.get_bool("IsDriverViewEnabled")
      if not PC:
        # Allow offline operation without comma.ai registration when comma API is disabled
        startup_conditions["registered_device"] = (not is_comma_api_enabled()) or (params.get("DongleId") != UNREGISTERED_DONGLE_ID)

    # if the temperature enters the danger zone, go offroad to cool down
    onroad_conditions["device_temp_good"] = thermal_status < ThermalStatus.critical
    extra_text = f"{offroad_comp_temp:.1f}C"
    show_alert = (not onroad_conditions["device_temp_good"] or not startup_conditions["device_temp_engageable"]) and onroad_conditions["ignition"]
    set_offroad_alert_if_changed("Offroad_TemperatureTooHigh", show_alert, extra_text=extra_text)

    if show_alert:
      msg.deviceState.fanSpeedPercentDesired = 100

    # Handle offroad/onroad transition
    should_start = all(onroad_conditions.values())
    if started_ts is None:
      should_start = should_start and all(startup_conditions.values())

    if should_start != should_start_prev or (count == 0):
      params_cache.enqueue_put("IsEngaged", False, is_bool=True)
      engaged_prev = False

    if sm.updated['selfdriveState']:
      engaged = sm['selfdriveState'].enabled
      if engaged != engaged_prev:
        params_cache.enqueue_put("IsEngaged", engaged, is_bool=True)
        engaged_prev = engaged
        try:
          with open('/dev/kmsg', 'w') as kmsg:
            kmsg.write(f"<3>[hardware] engaged: {engaged}\n")
        except Exception:
          pass

    should_pwrsave = not onroad_conditions["ignition"] and msg.deviceState.screenBrightnessPercent < 1e-3
    if should_pwrsave != pwrsave or (count == 0):
      HARDWARE.set_power_save(should_pwrsave)
    pwrsave = should_pwrsave

    if should_start:
      off_ts = None
      if started_ts is None:
        started_ts = time.monotonic()
        started_seen = True
        if startup_blocked_ts is not None:
          cloudlog.event("Startup after block", block_duration=(time.monotonic() - startup_blocked_ts),
                         startup_conditions=startup_conditions, onroad_conditions=onroad_conditions,
                         startup_conditions_prev=startup_conditions_prev, **({'error': True} if startup_blocked_is_error else {}))
      startup_blocked_ts = None
      startup_blocked_is_error = False
    else:
      if onroad_conditions["ignition"] and (startup_conditions != startup_conditions_prev):
        only_onroad_cycle = (
          all(startup_conditions.values())
          and onroad_conditions.get("device_temp_good", True)
          and (not onroad_conditions.get("not_onroad_cycle", True) or not onroad_conditions.get("not_obd_diag", True))
        )
        startup_blocked_is_error = not only_onroad_cycle
        cloudlog.event("Startup blocked", startup_conditions=startup_conditions,
                       onroad_conditions=onroad_conditions, **({'error': True} if startup_blocked_is_error else {}))
        startup_conditions_prev = startup_conditions.copy()
        startup_blocked_ts = time.monotonic()

      started_ts = None
      if off_ts is None:
        off_ts = time.monotonic()

    # Offroad power monitoring
    voltage = None if peripheralState.pandaType == log.PandaState.PandaType.unknown else peripheralState.voltage
    power_monitor.calculate(voltage, onroad_conditions["ignition"])
    msg.deviceState.offroadPowerUsageUwh = power_monitor.get_power_used()
    msg.deviceState.carBatteryCapacityUwh = max(0, power_monitor.get_car_battery_capacity())
    current_power_draw = HARDWARE.get_current_power_draw()
    msg.deviceState.powerDrawW = current_power_draw

    som_power_draw = HARDWARE.get_som_power_draw()
    msg.deviceState.somPowerDrawW = som_power_draw

    # Check if we need to shut down
    if power_monitor.should_shutdown(onroad_conditions["ignition"], in_car, off_ts, started_seen):
      cloudlog.warning(f"shutting device down, offroad since {off_ts}")
      params.put_bool("DoShutdown", True, block=True)

    msg.deviceState.started = started_ts is not None
    msg.deviceState.startedMonoTime = int(1e9*(started_ts or 0))

    if last_ping_cached is not None:
      msg.deviceState.lastAthenaPingTime = last_ping_cached

    msg.deviceState.thermalStatus = thermal_status
    pm.send("deviceState", msg)

    # report to server once every 10 minutes, or every 1s when thermally blocked
    rising_edge_started = should_start and not should_start_prev
    status_packet_interval = 1. if show_alert else 600.
    if rising_edge_started or (count % int(status_packet_interval / DT_HW)) == 0:
      dat = {
        'count': count,
        'pandaStates': [strip_deprecated_keys(p.to_dict()) for p in pandaStates],
        'peripheralState': strip_deprecated_keys(peripheralState.to_dict()),
        'location': (strip_deprecated_keys(sm["gpsLocationExternal"].to_dict()) if sm.alive["gpsLocationExternal"] else None),
        'deviceState': strip_deprecated_keys(msg.to_dict())
      }
      cloudlog.event("STATUS_PACKET", **dat)

      # save last one before going onroad
      if rising_edge_started:
        try:
          params_cache.enqueue_put("LastOffroadStatusPacket", dat)
        except Exception:
          cloudlog.exception("failed to save offroad status")

    # Offload NetworkMetered & Uptime writes to AsyncHardwareParamsCache so fsync never stalls hardware_thread.
    if check_metered:
      params_cache.enqueue_network_metered(msg.deviceState.networkMetered)
      check_metered = False

    now_ts = time.monotonic()
    if off_ts:
      uptime_offroad += now_ts - max(last_uptime_ts, off_ts)
    elif started_ts:
      uptime_onroad += now_ts - max(last_uptime_ts, started_ts)
    last_uptime_ts = now_ts

    if (count % int(60. / DT_HW)) == 0:
      params_cache.enqueue_put("UptimeOffroad", uptime_offroad)
      params_cache.enqueue_put("UptimeOnroad", uptime_onroad)

    count += 1
    should_start_prev = should_start


def main():
  hw_queue = queue.Queue(maxsize=1)
  end_event = threading.Event()
  params_cache = AsyncHardwareParamsCache(Params())

  threads = [
    threading.Thread(target=hw_state_thread, args=(end_event, hw_queue)),
    threading.Thread(target=params_cache.run, args=(end_event,), name="hw_params_io"),
    threading.Thread(target=hardware_thread, args=(end_event, hw_queue, params_cache)),
  ]

  if COMMA_HARDWARE:
    threads.append(threading.Thread(target=touch_thread, args=(end_event,)))
    threads.append(threading.Thread(target=chestnut_state_thread, args=(end_event,)))

  for t in threads:
    t.start()

  try:
    while True:
      time.sleep(1)
      if not all(t.is_alive() for t in threads):
        break
  finally:
    end_event.set()

  for t in threads:
    t.join()


if __name__ == "__main__":
  main()
