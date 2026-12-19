#!/usr/bin/env python3
"""Bench (offroad, no car needed) on-device test of the nPilot DisableDM toggle.

Runs the REAL dmonitoringd loop on the comma4 with the real compiled msgq + Params and the real
nTune web (:8080) toggle. Fake inputs (engaged car at 108 km/h, eyes-closed driver) are published in an
isolated msgq namespace (OPENPILOT_PREFIX) so the rest of the running system never sees them.
DM timeouts are shortened (5/8/13 s) only inside this test so escalation is observable quickly.

  cd /data/openpilot && python3 openpilot/selfdrive/monitoring/bench_dm_toggle.py
"""
import functools
import json
import os
import shutil
import sys
import threading
import time
import urllib.request

from openpilot.common.params import Params

REAL_PARAMS = Params()  # bound to the real /data/params before switching namespace
PREFIX = "dmbench"
os.environ["OPENPILOT_PREFIX"] = PREFIX
MSGQ_DIR = f"/dev/shm/msgq_{PREFIX}"
os.makedirs(MSGQ_DIR, exist_ok=True)

import openpilot.cereal.messaging as messaging
from openpilot.cereal.services import SERVICE_LIST
from opendbc.car.structs import car
import openpilot.selfdrive.monitoring.policy as policy
import openpilot.selfdrive.monitoring.dmonitoringd as dmond

WEB = "http://127.0.0.1:8080"
INPUTS = ["driverStateV2", "carState", "selfdriveState", "modelV2", "extrinsicsCalibration"]


def web_set(value):
  req = urllib.request.Request(WEB + "/api/params", data=json.dumps({"key": "DisableDM", "value": value}).encode(),
                               method="POST", headers={"Content-Type": "application/json"})
  with urllib.request.urlopen(req, timeout=5) as r:
    res = json.loads(r.read())
  assert res.get("ok") and res.get("value") is value, res
  assert REAL_PARAMS.get_bool("DisableDM") is value


def fast_settings():
  s = policy.DRIVER_MONITOR_SETTINGS()
  s._VISION_POLICY_ALERT_1_TIMEOUT, s._VISION_POLICY_ALERT_2_TIMEOUT, s._VISION_POLICY_ALERT_3_TIMEOUT = 5., 8., 13.
  s._WHEELTOUCH_POLICY_ALERT_1_TIMEOUT, s._WHEELTOUCH_POLICY_ALERT_2_TIMEOUT, s._WHEELTOUCH_POLICY_ALERT_3_TIMEOUT = 5., 15., 25.
  return s


def publisher(stop):
  pm = messaging.PubMaster(INPUTS)
  every = {s: max(1, round(100 / SERVICE_LIST[s].frequency)) for s in INPUTS}
  i = frame = 0
  next_t = time.monotonic()
  while not stop.is_set():
    for s in INPUTS:
      if i % every[s]:
        continue
      m = messaging.new_message(s, valid=True)  # new_message defaults to valid=False -> SubMaster.all_checks fails
      if s == "carState":
        m.carState.vEgo = 30.
        m.carState.gearShifter = car.CarState.GearShifter.drive
      elif s == "selfdriveState":
        m.selfdriveState.enabled = True
      elif s == "modelV2":
        m.modelV2.meta.disengagePredictions.brakeDisengageProbs = [0.]
      elif s == "extrinsicsCalibration":
        m.extrinsicsCalibration.rpyCalib = [0., 0., 0.]
      elif s == "driverStateV2":
        frame += 1
        ds = m.driverStateV2
        ds.frameId = frame
        d = ds.leftDriverData
        d.faceOrientation, d.facePosition = [0., 0., 0.], [0., 0.]
        d.faceOrientationStd, d.facePositionStd = [0., 0., 0.], [0., 0.]
        d.faceProb = d.leftEyeProb = d.rightEyeProb = 1.
        d.leftBlinkProb = d.rightBlinkProb = 1.  # eyes closed -> distracted
      pm.send(s, m)
    i += 1
    next_t += 0.01  # fixed 100 Hz schedule so SubMaster frequency checks pass
    time.sleep(max(0., next_t - time.monotonic()))


def collect(sm, secs):
  n, max_alert, lockout, decel = 0, 0, False, False
  t0 = time.monotonic()
  while time.monotonic() - t0 < secs:
    sm.update(100)
    if sm.updated["driverMonitoringState"]:
      d = sm["driverMonitoringState"]
      n += 1
      max_alert = max(max_alert, d.alertLevel.raw)
      lockout |= d.lockout or d.alwaysOnLockout
      decel |= d.noResponseForceDecel
  return {"packets": n, "max_alert": max_alert, "lockout": lockout, "force_decel": decel}


def main():
  if not REAL_PARAMS.get_bool("IsOffroad"):
    print("ABORT: run this offroad only")
    return 1
  original = REAL_PARAMS.get_bool("DisableDM")
  stop = threading.Event()
  ok = False
  try:
    web_set(True)
    dmond.Params = lambda: REAL_PARAMS
    dmond.config_realtime_process = lambda *a, **k: None
    dmond.DriverMonitoring = functools.partial(policy.DriverMonitoring, settings=fast_settings())
    threading.Thread(target=publisher, args=(stop,), daemon=True).start()
    dm_thread = threading.Thread(target=dmond.dmonitoringd_thread, daemon=True)
    dm_thread.start()
    sm = messaging.SubMaster(["driverMonitoringState"])
    time.sleep(3)

    p1 = collect(sm, 25)
    print("[1] web DisableDM=ON  (DM off) 25s:", p1)
    web_set(False)
    time.sleep(2.5)
    p2 = collect(sm, 25)
    print("[2] web DisableDM=OFF (DM on)  25s:", p2)
    web_set(True)
    time.sleep(2.5)
    p3 = collect(sm, 15)
    print("[3] web DisableDM=ON  (DM off) 15s:", p3)

    quiet = lambda p: p["packets"] > 100 and p["max_alert"] == 0 and not p["lockout"] and not p["force_decel"]  # noqa: E731
    ok = quiet(p1) and p2["packets"] > 100 and p2["max_alert"] == 3 and quiet(p3) and dm_thread.is_alive()
    print("dmonitoringd loop alive:", dm_thread.is_alive())
  finally:
    stop.set()
    REAL_PARAMS.put_bool("DisableDM", original, block=True)
    print("restored DisableDM =", REAL_PARAMS.get_bool("DisableDM"))
    shutil.rmtree(MSGQ_DIR, ignore_errors=True)
    pdir = Params().get_param_path()  # prefix params dir used by policy lockout bookkeeping
    if PREFIX in pdir and os.path.exists(pdir):
      shutil.rmtree(os.path.realpath(pdir), ignore_errors=True)
      if os.path.islink(pdir):
        os.remove(pdir)
  print("RESULT:", "PASS" if ok else "FAIL")
  return 0 if ok else 1


if __name__ == "__main__":
  rc = main()
  sys.stdout.flush()
  os._exit(rc)  # skip interpreter teardown while daemon msgq threads are still alive (avoids exit segfault)
