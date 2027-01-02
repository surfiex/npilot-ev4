#!/usr/bin/env python3
import time

import openpilot.cereal.messaging as messaging
from openpilot.cereal import log
from openpilot.cereal.services import SERVICE_LIST
from openpilot.common.params import Params
from openpilot.common.realtime import DT_DMON, Ratekeeper, config_realtime_process
from openpilot.selfdrive.monitoring.policy import DriverMonitoring

PARAMS_READ_INTERVAL_S = 0.25


def _publish_disabled_packet(pm, rhd_saved: bool, valid: bool = True) -> None:
  dat = messaging.new_message('driverMonitoringState', valid=valid)
  dm = dat.driverMonitoringState
  dm.activePolicy = log.DriverMonitoringState.MonitoringPolicy.wheeltouch
  dm.isRHD = bool(rhd_saved)
  dm.alertLevel = log.DriverMonitoringState.AlertLevel.none
  dm.lockout = False
  dm.lockoutCount = 0
  dm.lockoutMinutesRemaining = 0
  dm.lockoutUntilRestart = False
  dm.alert3Count = 0
  dm.sleepAlert1Count = 0
  dm.noResponseCount = 0
  dm.noResponseForceDecel = False
  dm.alwaysOn = False
  dm.alwaysOnLockout = False
  vps = dm.visionPolicyState
  vps.faceDetected = False
  vps.isDistracted = False
  vps.awarenessPercent = 100
  vps.alwaysOnSleep.warning = False
  vps.alwaysOnSleep.validCount = 0
  vps.alwaysOnSleep.cooldownCount = 0
  wps = dm.wheeltouchPolicyState
  wps.awarenessPercent = 100
  wps.driverInteracting = False
  pm.send('driverMonitoringState', dat)


def _log_dm_state(event: str, **fields) -> None:
  try:
    from openpilot.selfdrive.controls.neokii.ev4_feature_diag import log_feature_event
    log_feature_event("system", event, **fields)
  except Exception:
    pass


WARM_MIN_PUB_DT = DT_DMON * 0.88    # 44.0 ms (22.73 Hz < 24.0 Hz max)
WARM_LOCK_DEADLINE = DT_DMON * 1.10  # 55.0 ms (18.18 Hz > 16.0 Hz min)
WARM_MAX_PUB_DT = DT_DMON * 1.15    # 57.5 ms (17.39 Hz > 16.0 Hz min)


def _warmstart_wait_ms(now: float, warm_next_pub: float) -> int:
  """Bounded blocking poll timeout in [1, 58] ms until next 20 Hz warmstart deadline."""
  rem_ms = int(round((warm_next_pub - now) * 1000.0))
  return max(1, min(int(round(WARM_MAX_PUB_DT * 1000.0)), rem_ms))


def _warmstart_update_pub(now: float, warm_last_pub: float, warm_next_pub: float, got_frame: bool) -> tuple[bool, float, float]:
  """Keep 20 Hz disabled keepalive publishing strictly inside [16, 24] Hz during DM warmstart."""
  if got_frame:
    if (now - warm_last_pub) >= WARM_MIN_PUB_DT:
      return True, now, now + WARM_LOCK_DEADLINE
    return False, warm_last_pub, max(warm_next_pub, warm_last_pub + WARM_MAX_PUB_DT)
  if now >= (warm_next_pub - 0.002):
    return True, now, now + DT_DMON
  return False, warm_last_pub, warm_next_pub


def _warmstart_poll(
  sm,
  wait_ms: int,
  warm_last_pub: float,
  warm_next_pub: float,
  now_fn=time.monotonic,
) -> tuple[bool, bool, float, float, bool]:
  """Poll driverStateV2 blocking up to wait_ms while draining non-polled 100 Hz services at <=22.7 Hz only."""
  if not (hasattr(sm, 'poller') and hasattr(sm, 'sock') and hasattr(sm, 'non_polled_services') and hasattr(sm, 'update_msgs')):
    sm.update(wait_ms)
    now = now_fn()
    got_frame = bool(sm.updated['driverStateV2'])
    should_pub, lp, np_t = _warmstart_update_pub(now, warm_last_pub, warm_next_pub, got_frame)
    ft = sm.freq_tracker.get('driverStateV2') if hasattr(sm, 'freq_tracker') else None
    ft_warm = (ft is None) or (ft.recent_avg_dt.count >= 10)
    ready = bool(got_frame and sm.freq_ok['driverStateV2'] and ft_warm)
    return got_frame, (False if ready else should_pub), lp, np_t, ready

  polled_msgs = [messaging.recv_one_or_none(sock) for sock in sm.poller.poll(wait_ms)]
  now = now_fn()
  got_frame = any(m is not None and m.which() == 'driverStateV2' for m in polled_msgs)
  should_pub, lp, np_t = _warmstart_update_pub(now, warm_last_pub, warm_next_pub, got_frame)
  msgs = list(polled_msgs) if got_frame else []
  if should_pub:
    for s in sm.non_polled_services:
      msgs.append(messaging.recv_one_or_none(sm.sock[s]))
  if got_frame or should_pub:
    sm.update_msgs(now, msgs)
  if got_frame:
    ft = sm.freq_tracker.get('driverStateV2') if hasattr(sm, 'freq_tracker') else None
    ft_warm = (ft is None) or (ft.recent_avg_dt.count >= 10)
    ready = bool(sm.updated['driverStateV2'] and sm.freq_ok['driverStateV2'] and ft_warm)
    if ready:
      return True, False, now, now + DT_DMON, True
  return got_frame, should_pub, lp, np_t, False


def dmonitoringd_thread():
  config_realtime_process([0, 1, 2, 3], 5)

  params = Params()
  pm = messaging.PubMaster(['driverMonitoringState'])
  sm = messaging.SubMaster(['driverStateV2', 'extrinsicsCalibration', 'carState', 'selfdriveState', 'modelV2'], poll='driverStateV2')

  rhd_saved = params.get_bool("IsRhdDetected")
  demo_mode = params.get_bool("IsDriverViewEnabled")
  # nPilot: DisableDM=1 -> dmonitoringmodeld is stopped by process_config; keep publishing 20 Hz disabled packet
  dm_disabled = params.get_bool("DisableDM")
  dm_disabled_prev = dm_disabled and not demo_mode
  always_on = params.get_bool("AlwaysOnDM")
  DM = DriverMonitoring(rhd_saved=rhd_saved, always_on=always_on)

  if dm_disabled_prev:
    params.remove("DriverTooDistracted")
    _log_dm_state("dm_model_state", mode="disabled_start", rhd=rhd_saved)

  waiting_for_dm_model = False
  warm_last_pub = 0.0
  warm_next_pub = 0.0
  rk = None
  next_params_read = time.monotonic() + PARAMS_READ_INTERVAL_S

  def _reload_params(force: bool = False) -> None:
    nonlocal always_on, demo_mode, dm_disabled, rhd_saved, next_params_read, waiting_for_dm_model, warm_last_pub, warm_next_pub
    now = time.monotonic()
    if not force and now < next_params_read:
      return
    next_params_read = now + PARAMS_READ_INTERVAL_S
    new_always_on = params.get_bool("AlwaysOnDM")
    new_demo = params.get_bool("IsDriverViewEnabled")
    new_disabled = params.get_bool("DisableDM")
    new_rhd = params.get_bool("IsRhdDetected")
    was_bypass = dm_disabled and not demo_mode
    now_bypass = new_disabled and not new_demo
    if was_bypass and not now_bypass:
      # Model is starting up (.safetensors load takes seconds): keep emitting 20 Hz packets until fresh driverStateV2
      waiting_for_dm_model = True
      warm_last_pub = now
      warm_next_pub = now + DT_DMON
      if hasattr(sm, 'freq_tracker') and 'driverStateV2' in sm.freq_tracker:
        sm.freq_tracker['driverStateV2'] = messaging.FrequencyTracker(SERVICE_LIST['driverStateV2'].frequency, sm.update_freq, True)
      _log_dm_state("dm_model_state", mode="warmstart_wait", demo=new_demo)
    elif not was_bypass and now_bypass:
      waiting_for_dm_model = False
      _log_dm_state("dm_model_state", mode="disabled_live")
    always_on = new_always_on
    demo_mode = new_demo
    dm_disabled = new_disabled
    rhd_saved = new_rhd
    DM.always_on = always_on

  # 20Hz <- dmonitoringmodeld (or local Ratekeeper while dmonitoringmodeld is stopped)
  while True:
    bypass = dm_disabled and not demo_mode
    if bypass:
      if rk is None:
        rk = Ratekeeper(1 / DT_DMON, print_delay_threshold=None)
      _reload_params()
      sm.update(0)
      if dm_disabled and not demo_mode:
        if not dm_disabled_prev:
          params.remove("DriverTooDistracted")
        dm_disabled_prev = True
        _publish_disabled_packet(pm, rhd_saved=rhd_saved, valid=True)
        rk.keep_time()
        continue
      # Live transition out of bypass into warmstart: publish one keepalive on this 20 Hz tick,
      # drop Ratekeeper, and hand off to blocking deadline-bounded sm.update(wait_ms) on next iteration.
      _publish_disabled_packet(pm, rhd_saved=rhd_saved, valid=True)
      warm_last_pub = time.monotonic()
      warm_next_pub = warm_last_pub + DT_DMON
      rk = None
      continue
    elif waiting_for_dm_model:
      rk = None
      wait_ms = _warmstart_wait_ms(time.monotonic(), warm_next_pub)
      _got_frame, should_pub, warm_last_pub, warm_next_pub, ready = _warmstart_poll(sm, wait_ms, warm_last_pub, warm_next_pub)
      _reload_params()
      if dm_disabled and not demo_mode:
        continue
      if ready:
        waiting_for_dm_model = False
        DM = DriverMonitoring(rhd_saved=rhd_saved, always_on=always_on)
        _log_dm_state("dm_model_state", mode="enabled_ready", demo=demo_mode)
      else:
        if should_pub:
          _publish_disabled_packet(pm, rhd_saved=rhd_saved, valid=True)
        continue
    else:
      rk = None
      sm.update()
      if not sm.updated['driverStateV2']:
        # Immediate param reload on 100ms timeout avoids 0->1 live-toggle commIssue
        _reload_params(force=True)
        continue

    valid = sm.all_checks()
    if demo_mode and sm.valid['driverStateV2']:
      DM.run_step(sm, demo=True)
    elif valid:
      DM.run_step(sm, demo=demo_mode)

    dm_disabled_prev = False

    # publish
    dat = DM.get_state_packet(valid=valid)
    pm.send('driverMonitoringState', dat)

    _reload_params()

    # save rhd virtual toggle every 5 mins
    if (sm['driverStateV2'].frameId % 6000 == 0 and not demo_mode and
     DM.wheelpos_offsetter.filtered_stat.n > DM.settings._WHEELPOS_FILTER_MIN_COUNT and
     DM.wheel_on_right == (DM.wheelpos_offsetter.filtered_stat.M > DM.settings._WHEELPOS_THRESHOLD)):
      params.put_bool("IsRhdDetected", DM.wheel_on_right)
      rhd_saved = DM.wheel_on_right


def main():
  dmonitoringd_thread()


if __name__ == '__main__':
  main()
