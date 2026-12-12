#!/usr/bin/env python3
"""EV4 drive health report from on-device rlogs.

Usage (on comma 4):
  cd /data/openpilot && PYTHONPATH=/data/openpilot /usr/local/venv/bin/python scripts/ev4_drive_health.py [route_prefix]

Reports, for the latest route (or the given route prefix):
  - controlsd frame rate / processing latency while engaged (core-4 load)
  - disengagements with their preceding error events and driver button presses
  - commIssue / selfdrivedLagging / deviceState heartbeat gaps
  - lateral oscillation (steering command sign flips per minute) by speed band
  - stops behind a stopped lead (stop distance, creeping toward the lead)
  - per-process CPU from procLog (only if proclogd was enabled via /data/media/0/npilot_proclog_on)
"""
import glob
import os
import sys
from collections import Counter, defaultdict

import numpy as np
from openpilot.tools.lib.logreader import LogReader

REALDATA = "/data/media/0/realdata"
ERROR_EVENTS = {"commIssue", "commIssueAvgFreq", "selfdrivedLagging", "controlsMismatch", "canError", "steerTempUnavailable",
                "processNotRunning", "radarFault", "modeldLagging", "cameraMalfunction", "posenetInvalid", "locationdTemporaryError"}


def _seg_num(path: str) -> int:
  return int(path.split("--")[-1].split("/")[0])


def find_route(prefix: str | None) -> tuple[str, list[str]]:
  segs = glob.glob(f"{REALDATA}/*--*/rlog.zst")
  routes: dict[str, list[str]] = defaultdict(list)
  for p in segs:
    routes[p.split("/")[-2].rsplit("--", 1)[0]].append(p)
  names = sorted(routes)
  if prefix:
    names = [n for n in names if n.startswith(prefix)]
  else:
    names = [n for n in names if len(routes[n]) >= 3]
  if not names:
    sys.exit("no matching route")
  name = names[-1]
  return name, sorted(routes[name], key=_seg_num)


def proc_name(p) -> str:
  cmd = list(p.cmdline)
  if cmd and "python" in cmd[0].split("/")[-1]:
    for c in cmd[1:]:
      if c.startswith("openpilot.") or c.endswith(".py"):
        return c.split(".")[-1] if c.startswith("openpilot.") else c.split("/")[-1]
  return (cmd[0].split("/")[-1] if cmd else p.name) or p.name


def main() -> None:
  route, segs = find_route(sys.argv[1] if len(sys.argv) > 1 else None)
  print(f"=== EV4 drive health: {route} ({len(segs)} segments) ===")

  n_sd = n_sd_eng = n_cc_eng = 0
  latencies: list[float] = []
  last_sd_t = None
  sd_enabled = False
  sd_state = ""
  events_count: Counter = Counter()
  recent_events: list[tuple[float, str]] = []
  recent_buttons: list[tuple[float, str]] = []
  disengages: list[str] = []
  soft_disables = 0
  last_ds_t = None
  ds_gaps: list[tuple[str, float]] = []
  flips = defaultdict(int)
  band_time = defaultdict(float)
  prev_sign = {}
  v_ego = 0.0
  lat_active = False
  lead = None
  stop_dists: list[float] = []
  creep_events = 0
  was_moving = True
  proc_first: dict[int, tuple[str, float]] = {}
  proc_last: dict[int, tuple[str, float, int]] = {}
  proc_t0 = proc_t1 = None
  t0 = None

  for path in segs:
    seg = path.split("/")[-2]
    try:
      lr = LogReader(path)
      for m in lr:
        w = m.which()
        t = m.logMonoTime * 1e-9
        if t0 is None:
          t0 = t
        rel = t - t0
        if w == "selfdriveState":
          s = m.selfdriveState
          n_sd += 1
          last_sd_t = m.logMonoTime
          state = str(s.state)
          if state == "softDisabling" and sd_state != "softDisabling":
            soft_disables += 1
          if sd_enabled and not s.enabled:
            ev = sorted({e for tt, e in recent_events if rel - tt < 4.0})
            bt = sorted({b for tt, b in recent_buttons if rel - tt < 2.0})
            disengages.append(f"  {seg} t={rel:7.1f}s v={v_ego*3.6:5.1f}km/h  events={ev}  buttons={bt}")
          sd_enabled = s.enabled
          sd_state = state
          if s.enabled:
            n_sd_eng += 1
        elif w == "carControl":
          lat_active = m.carControl.latActive
          if sd_enabled:
            n_cc_eng += 1
            if last_sd_t:
              latencies.append((m.logMonoTime - last_sd_t) * 1e-6)
        elif w == "carOutput":
          if lat_active and v_ego > 3.0:
            ang = m.carOutput.actuatorsOutput.steeringAngleDeg
            band = "0-30" if v_ego < 30 / 3.6 else ("30-60" if v_ego < 60 / 3.6 else "60+")
            band_time[band] += 0.01
            if abs(ang) > 1.0:
              sg = 1 if ang > 0 else -1
              if prev_sign.get(band) and sg != prev_sign[band]:
                flips[band] += 1
              prev_sign[band] = sg
        elif w == "carState":
          cs = m.carState
          v_ego = cs.vEgo
          for be in cs.buttonEvents:
            if be.pressed:
              recent_buttons.append((rel, str(be.type)))
          recent_buttons = recent_buttons[-20:]
          # stops behind a stopped lead
          if lead is not None and lead[0] < 15.0 and lead[1] < 0.5:
            if v_ego < 0.05 and was_moving:
              stop_dists.append(lead[0])
              was_moving = False
            if v_ego > 0.3 and lead[0] < 4.0:
              creep_events += 1
          if v_ego > 1.0:
            was_moving = True
        elif w == "radarState":
          lo = m.radarState.leadOne
          lead = (lo.dRel, lo.vLead) if lo.present else None
        elif w == "onroadEvents":
          for e in m.onroadEvents:
            n = str(e.name)
            if n in ERROR_EVENTS:
              if not recent_events or recent_events[-1][1] != n or rel - recent_events[-1][0] > 5.0:
                events_count[n] += 1
              recent_events.append((rel, n))
          recent_events = recent_events[-50:]
        elif w == "deviceState":
          if last_ds_t is not None and t - last_ds_t > 1.2:
            ds_gaps.append((seg, t - last_ds_t))
          last_ds_t = t
        elif w == "procLog":
          snap = {p.pid: (proc_name(p), p.cpuUser + p.cpuSystem, p.processor) for p in m.procLog.procs}
          if proc_t0 is None:
            proc_t0 = t
            proc_first = {k: (v[0], v[1]) for k, v in snap.items()}
          proc_t1 = t
          proc_last = snap
    except Exception as e:  # corrupted segment, keep going
      print(f"  {seg}: read error {e}")

  print("\n[1] controlsd while engaged (target 100%, latency < 5ms)")
  if n_sd_eng:
    lat = np.array(latencies) if latencies else np.array([0.0])
    print(f"  carControl/selfdriveState = {n_cc_eng}/{n_sd_eng} = {n_cc_eng / n_sd_eng * 100:.1f}%"
          f"  latency p50={np.percentile(lat, 50):.1f}ms p95={np.percentile(lat, 95):.1f}ms max={lat.max():.1f}ms")
  else:
    print("  never engaged")

  print("\n[2] error events (deduplicated)")
  for k, v in events_count.most_common():
    print(f"  {k:28s} {v}")
  print(f"  softDisabling entries          {soft_disables}")
  print(f"  deviceState gaps > 1.2s        {len(ds_gaps)}  " + ", ".join(f"{s}:{g:.1f}s" for s, g in ds_gaps[:8]))

  print(f"\n[3] disengagements ({len(disengages)})")
  for d in disengages:
    print(d)

  print("\n[4] steering command sign flips (per minute, latActive, |angle|>1deg)")
  for band in ("0-30", "30-60", "60+"):
    mins = band_time[band] / 60.0
    if mins > 0.2:
      print(f"  {band:>6s} km/h: {flips[band] / mins:5.1f}/min over {mins:.1f} min")

  print("\n[5] stops behind a stopped lead")
  if stop_dists:
    sd = np.array(stop_dists)
    print(f"  stops={len(sd)}  stop distance avg={sd.mean():.1f}m min={sd.min():.1f}m")
  else:
    print("  no stops behind a stopped lead")
  print(f"  creep frames (v>0.3 m/s within 4m of stopped lead) = {creep_events}")

  print("\n[6] per-process CPU (procLog)")
  if proc_t0 is not None and proc_t1 and proc_t1 > proc_t0:
    dt = proc_t1 - proc_t0
    rows = []
    for pid, (name, cpu, core) in proc_last.items():
      if pid in proc_first:
        rows.append(((cpu - proc_first[pid][1]) / dt * 100.0, name, core))
    rows.sort(reverse=True)
    for pct, name, core in rows[:20]:
      print(f"  {pct:6.1f}%  core{core}  {name}")
    core4 = sum(p for p, _, c in rows if c == 4)
    print(f"  -> sum on core4 ~ {core4:.0f}% (of one core)")
  else:
    print(f"  no procLog (enable: touch /data/media/0/npilot_proclog_on, then drive)")


if __name__ == "__main__":
  main()
