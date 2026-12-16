#!/usr/bin/env python3
"""Offline A/B Replay Harness: EV4 Auto Overtake v2 Baseline vs FSD v3 Ultra on real rlog.zst segments.

Usage on comma 4:
  PYTHONPATH=/data/openpilot /usr/local/venv/bin/python tools/ev4_fsd_replay_ab.py /data/media/0/realdata/0000001d--*--*/rlog.zst
"""
from __future__ import annotations

import glob
import json
import math
import os
import sys
from types import SimpleNamespace
from typing import Any

from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.selfdrive.controls.neokii.atc_controller import (
  ATC_MODE_OFF,
  OVERTAKE_PROFILE_STANDARD,
  AutoOvertakeConfig,
  Ev4AtcController,
)
from openpilot.selfdrive.controls.neokii.ev4_adas_navi import Ev4AdasNaviManager
from openpilot.tools.lib.logreader import LogReader


def _v2_would_trigger(
  *,
  v_ego_kph: float,
  set_kph: float,
  lead_present: bool,
  lead_radar: bool,
  lead_d_rel: float,
  lead_v_kph: float,
  cur_lane: int,
  lane_cnt: int,
  lane_pos_valid: bool,
  ctrl_access: bool,
  curv_abs: float,
  ot_cfg: AutoOvertakeConfig,
) -> bool:
  if not lead_present or set_kph < ot_cfg.min_speed_kph or curv_abs > 0.0018:
    return False
  if lane_pos_valid and (cur_lane <= 1 or lane_cnt < 2):
    return False
  drop_pct = ((set_kph - v_ego_kph) / max(1.0, set_kph)) * 100.0
  if ot_cfg.max_drop_pct > 0.0 and drop_pct >= ot_cfg.max_drop_pct:
    return False
  fast_ok = (
    ot_cfg.fast_speed_diff_kph > 0.0
    and ctrl_access
    and lead_radar
    and 25.0 <= lead_d_rel <= 100.0
    and (set_kph - lead_v_kph) >= ot_cfg.fast_speed_diff_kph
    and v_ego_kph >= max(35.0, ot_cfg.min_speed_kph * 0.85)
  )
  slow_ok = (
    lead_d_rel <= 90.0
    and v_ego_kph >= max(35.0, ot_cfg.min_speed_kph * 0.55)
    and drop_pct >= ot_cfg.speed_drop_pct
    and lead_v_kph < set_kph * (1.0 - ot_cfg.speed_drop_pct * 0.008)
  )
  return bool(fast_ok or slow_ok)


def replay_segment(rlog_path: str) -> dict[str, Any]:
  mgr = Ev4AdasNaviManager()
  atc_v3 = Ev4AtcController()
  ot_cfg = AutoOvertakeConfig(
    enabled=True,
    min_speed_kph=60.0,
    speed_drop_pct=10.0,
    max_drop_pct=30.0,
    fast_speed_diff_kph=20.0,
    slow_time_s=7.0,
    cooldown_s=25.0,
    return_right=True,
    far_bsd_guard=True,
    multi_radar_guard=True,
    boost_kph=10.0,
    profile=OVERTAKE_PROFILE_STANDARD,
    gap_seek=True,
    keep_right=True,
    merge_yield=True,
    return_retry_max=2,
    adjacent_shyness=True,
  )

  stats: dict[str, Any] = {
    "segment": os.path.basename(os.path.dirname(rlog_path)),
    "ticks_20hz": 0,
    "engaged_ticks": 0,
    "v2_candidate_ticks": 0,
    "v3_overtake_ticks": 0,
    "v3_overtake_ready_ticks": 0,
    "v3_brake_first_freezes": 0,
    "v3_keep_right_ticks": 0,
    "v3_merge_yield_ticks": 0,
    "v3_gap_seek_ticks": 0,
    "v3_punch_accel_ticks": 0,
    "v3_odd_pause_ticks": 0,
    "v3_mutual_merge_events": 0,
    "v3_convoy_ticks": 0,
    "max_lat_g": 0.0,
  }

  last_cs = None
  last_rs = None
  last_curv = 0.0
  last_lat_active = False
  last_dm_alert = False
  last_eval_t = -1.0
  v2_timer = 0.0

  lr = LogReader(rlog_path)
  for msg in lr:
    w = msg.which()
    t = msg.logMonoTime * 1e-9
    if w == "can":
      for c in msg.can:
        mgr.feed_frame(c.src, c.address, c.dat, now=t)
    elif w == "carState":
      last_cs = msg.carState
      mgr.update_vehicle_state(
        v_ego_ms=float(last_cs.vEgo),
        left_blinker=bool(last_cs.leftBlinker),
        right_blinker=bool(last_cs.rightBlinker),
        left_bsd_oem=bool(last_cs.leftBlindspot),
        right_bsd_oem=bool(last_cs.rightBlindspot),
        steer_deg=float(last_cs.steeringAngleDeg),
        gear_str=str(last_cs.gearShifter),
        now=t,
      )
    elif w == "radarState":
      last_rs = msg.radarState
    elif w == "controlsState":
      last_curv = float(msg.controlsState.curvature)
    elif w == "carControl":
      last_lat_active = bool(msg.carControl.latActive)
    elif w == "driverMonitoringState":
      dm = msg.driverMonitoringState
      last_dm_alert = bool(
        dm.alertLevel != log.DriverMonitoringState.AlertLevel.none
        or dm.lockout
        or dm.noResponseForceDecel
      )
    elif w == "modelV2":
      if last_cs is None:
        continue
      if last_eval_t > 0.0 and (t - last_eval_t) < 0.045:
        continue
      dt = (t - last_eval_t) if last_eval_t > 0.0 else 0.05
      last_eval_t = t
      stats["ticks_20hz"] += 1
      if not last_lat_active:
        continue
      stats["engaged_ticks"] += 1

      ev4_d = mgr.to_dict(t)
      ch = ev4_d.get("chassis", {})
      lat_g = abs(float(ch.get("lat_g", 0.0) or 0.0))
      if lat_g > stats["max_lat_g"]:
        stats["max_lat_g"] = round(lat_g, 4)
      mr = ev4_d.get("multi_radar", {})
      if isinstance(mr, dict):
        if bool((mr.get("left_lane") or {}).get("mutual_merge")) or bool((mr.get("right_lane") or {}).get("mutual_merge")):
          stats["v3_mutual_merge_events"] += 1
        if bool((mr.get("right_lane") or {}).get("convoy_active")):
          stats["v3_convoy_ticks"] += 1

      vc = float(last_cs.vCruiseCluster) if 0.0 < float(last_cs.vCruiseCluster) < 250.0 else float(last_cs.vCruise)
      cruise_on = bool(last_cs.cruiseState.enabled)
      lc_d = ev4_d.get("lane_cam", {})
      ad_d = ev4_d.get("adasis", {})
      ctrl_acc = int(ad_d.get("link_class", 0) or 0) in (1, 2, 3) or int(ad_d.get("road_class", 0) or 0) in (1, 2)
      lp, lr_ok, ld, lv, _la, *_ = Ev4AtcController._extract_lead_ext(last_rs)
      if cruise_on and _v2_would_trigger(
        v_ego_kph=float(last_cs.vEgo) * CV.MS_TO_KPH,
        set_kph=vc,
        lead_present=lp,
        lead_radar=lr_ok,
        lead_d_rel=ld,
        lead_v_kph=lv,
        cur_lane=int(lc_d.get("current_lane", 0) or 0),
        lane_cnt=int(lc_d.get("lane_count", 0) or 0),
        lane_pos_valid=bool(lc_d.get("lane_pos_valid", False)),
        ctrl_access=ctrl_acc,
        curv_abs=abs(last_curv),
        ot_cfg=ot_cfg,
      ):
        v2_timer += dt
        if v2_timer >= 1.5:
          stats["v2_candidate_ticks"] += 1
      else:
        v2_timer = max(0.0, v2_timer - dt * 2.0)

      dec = atc_v3.update(
        last_cs,
        last_lat_active,
        now=t,
        ev4_shm=ev4_d,
        nda_shm={},
        cits_shm={},
        radar_state=last_rs,
        v_cruise_kph=vc if 0.0 < vc < 250.0 else None,
        cruise_enabled=cruise_on,
        curvature=last_curv,
        atc_mode=ATC_MODE_OFF,
        overtake_cfg=ot_cfg,
        dm_alert=last_dm_alert,
        publish_shm=False,
      )
      if dec.odd_degraded_reason and not dec.active:
        stats["v3_odd_pause_ticks"] += 1
      if "제동우선" in dec.blocked_reason:
        stats["v3_brake_first_freezes"] += 1
      if dec.active and dec.action == "overtake_left":
        stats["v3_overtake_ticks"] += 1
        if dec.gates_clear:
          stats["v3_overtake_ready_ticks"] += 1
      elif dec.active and dec.action == "keep_right_return":
        stats["v3_keep_right_ticks"] += 1
      elif dec.active and dec.action == "merge_yield_left":
        stats["v3_merge_yield_ticks"] += 1
      if dec.gap_seek_mode != "none":
        stats["v3_gap_seek_ticks"] += 1
      if dec.overtake_accel_cap > 0.5:
        stats["v3_punch_accel_ticks"] += 1

  return stats


def main(argv: list[str] | None = None) -> int:
  args = list(sys.argv[1:] if argv is None else argv)
  paths: list[str] = []
  for a in args:
    matches = sorted(glob.glob(a))
    paths.extend(matches if matches else [a])
  if not paths:
    print("Usage: ev4_fsd_replay_ab.py <rlog.zst ...>", file=sys.stderr)
    return 2

  per_seg = []
  agg: dict[str, Any] = {
    "segments": 0,
    "ticks_20hz": 0,
    "engaged_ticks": 0,
    "v2_candidate_ticks": 0,
    "v3_overtake_ticks": 0,
    "v3_overtake_ready_ticks": 0,
    "v3_brake_first_freezes": 0,
    "v3_keep_right_ticks": 0,
    "v3_merge_yield_ticks": 0,
    "v3_gap_seek_ticks": 0,
    "v3_punch_accel_ticks": 0,
    "v3_odd_pause_ticks": 0,
    "v3_mutual_merge_events": 0,
    "v3_convoy_ticks": 0,
    "max_lat_g": 0.0,
  }
  for p in paths:
    if not os.path.isfile(p):
      continue
    s = replay_segment(p)
    per_seg.append(s)
    agg["segments"] += 1
    for k in agg:
      if k in ("segments", "max_lat_g"):
        continue
      agg[k] += s[k]
    agg["max_lat_g"] = max(agg["max_lat_g"], s["max_lat_g"])

  print(json.dumps({"summary": agg, "per_segment": per_seg}, ensure_ascii=False, indent=2))
  return 0


if __name__ == "__main__":
  raise SystemExit(main())
