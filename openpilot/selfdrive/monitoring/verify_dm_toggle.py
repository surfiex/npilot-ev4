#!/usr/bin/env python3
"""On-device check for the nPilot DisableDM toggle (run on comma4 over SSH):

  cd /data/openpilot && python3 openpilot/selfdrive/monitoring/verify_dm_toggle.py [seconds]

1) param key exists (libparams rebuilt) and its value
2) nTune web (:8080) exposes the toggle and writes it (flip -> verify -> restore)
3) when onroad: dmonitoringd running and driverMonitoringState/onroadEvents carry no DM alerts while DisableDM=1
"""
import json
import sys
import time
import urllib.request

import openpilot.cereal.messaging as messaging
from openpilot.cereal import log
from openpilot.common.params import Params, UnknownKeyName

WEB = "http://127.0.0.1:8080"
EV = log.OnroadEvent.EventName
DM_EVENTS = {EV.tooDistracted, EV.sleepWarning, EV.driverDistracted1, EV.driverDistracted2, EV.driverDistracted3,
             EV.driverUnresponsive1, EV.driverUnresponsive2, EV.driverUnresponsive3}


def web(method, path, body=None):
  data = json.dumps(body).encode() if body is not None else None
  req = urllib.request.Request(WEB + path, data=data, method=method, headers={"Content-Type": "application/json"})
  with urllib.request.urlopen(req, timeout=5) as r:
    return json.loads(r.read())


def main():
  secs = float(sys.argv[1]) if len(sys.argv) > 1 else 20.
  p = Params()
  ok = True
  try:
    cur = p.get_bool("DisableDM")
  except UnknownKeyName:
    print("FAIL: DisableDM unknown -> libparams not rebuilt (reboot so build.py runs)")
    return 1
  print(f"[1] DisableDM param = {cur}")

  st = web("GET", "/api/state")
  in_schema = any(s["key"] == "DisableDM" for s in st["params_schema"])
  print(f"[2] web schema has DisableDM: {in_schema}, web value: {st['params'].get('DisableDM')}")
  ok &= in_schema and st["params"].get("DisableDM") == cur
  r = web("POST", "/api/params", {"key": "DisableDM", "value": not cur})
  flipped = p.get_bool("DisableDM")
  web("POST", "/api/params", {"key": "DisableDM", "value": cur})
  restored = p.get_bool("DisableDM")
  print(f"    web flip -> param {flipped} (expect {not cur}), restore -> {restored} (expect {cur})")
  ok &= r.get("ok") and flipped == (not cur) and restored == cur

  if not p.get_bool("IsOnroad"):
    print("[3] offroad: skip live DM stream check (start the car / ignition ON and re-run)")
  elif not cur:
    print("[3] DisableDM is OFF (DM active) -> live suppression check skipped")
  else:
    sm = messaging.SubMaster(["driverMonitoringState", "onroadEvents", "managerState"])
    n = bad = 0
    procs = {}
    t0 = time.monotonic()
    while time.monotonic() - t0 < secs:
      sm.update(100)
      if sm.updated["managerState"]:
        procs = {x.name: x.running for x in sm["managerState"].processes}
      if sm.updated["driverMonitoringState"]:
        n += 1
        d = sm["driverMonitoringState"]
        if d.alertLevel != 0 or d.lockout or d.alwaysOnLockout or d.noResponseForceDecel:
          bad += 1
      if sm.updated["onroadEvents"] and any(e.name.raw in DM_EVENTS for e in sm["onroadEvents"]):
        bad += 1
    d = sm["driverMonitoringState"]
    print(f"[3] dmonitoringd running={procs.get('dmonitoringd')} dmonitoringmodeld running={procs.get('dmonitoringmodeld')}")
    vps = d.visionPolicyState
    print(f"    {n} DM packets in {secs:.0f}s, violations={bad}, faceDetected={vps.faceDetected}, awareness={vps.awarenessPercent}%")
    ok &= n > 0 and bad == 0 and bool(procs.get("dmonitoringd"))

  print("RESULT:", "PASS" if ok else "FAIL")
  return 0 if ok else 1


if __name__ == "__main__":
  sys.exit(main())
