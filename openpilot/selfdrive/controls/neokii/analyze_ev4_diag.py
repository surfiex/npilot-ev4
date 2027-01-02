"""Analyzer and CLI report for EV4 feature diagnostic JSONL logs."""
from __future__ import annotations

import argparse
import datetime
import json
import os
from collections import Counter
from typing import Any

from openpilot.selfdrive.controls.neokii.ev4_feature_diag import get_diag_dir


def _iter_recent_files(diag_dir: str, days: int) -> list[str]:
  if not os.path.isdir(diag_dir):
    return []
  cutoff = datetime.date.today() - datetime.timedelta(days=max(0, days - 1))
  paths: list[tuple[str, str]] = []
  for name in os.listdir(diag_dir):
    if not (name.startswith("diag_") and name.endswith(".jsonl")):
      continue
    stamp = name[5:13]
    if len(stamp) == 8 and stamp.isdigit():
      try:
        d = datetime.datetime.strptime(stamp, "%Y%m%d").date()
        if d < cutoff:
          continue
      except ValueError:
        pass
    paths.append((name, os.path.join(diag_dir, name)))
  paths.sort(key=lambda x: x[0])
  return [p for _, p in paths]


def summarize_diag_logs(diag_dir: str | None = None, days: int = 3) -> dict[str, Any]:
  root = diag_dir or get_diag_dir()
  files = _iter_recent_files(root, days)
  cat_counts: Counter[str] = Counter()
  ev_counts: Counter[str] = Counter()
  recent: list[dict[str, Any]] = []

  fg_lag_lockouts = 0
  fg_vetos: Counter[str] = Counter()
  fg_launches = 0
  fg_decode_errors = 0

  fb_restart_times: list[float] = []
  fb_frequent_restarts = 0
  fb_exit_reasons: Counter[str] = Counter()

  sec_cannot_meet = 0
  sec_tunnel_bridges = 0

  turn_clear_max_ms = 0.0
  turn_clear_fail = 0
  turn_repulses = 0

  panda_fast_cuts = 0
  soft_fault_absorbed = 0
  soft_fault_tripped = 0
  steer_stop_warnings = 0
  stock_fcw_alerts = 0
  gear_unknown_pauses = 0
  angle_sat_held = 0

  cross_traffic_count = 0
  passed_cam_suppressed = 0
  carrot_v2_stale = 0
  nmirror_unknown_keys: set[str] = set()

  last_panda_prereset: dict[str, Any] | None = None
  total_records = 0

  for path in files:
    try:
      with open(path, encoding="utf-8", errors="replace") as f:
        for line in f:
          line = line.strip()
          if not line:
            continue
          try:
            rec = json.loads(line)
          except json.JSONDecodeError:
            continue
          if not isinstance(rec, dict):
            continue
          total_records += 1
          cat = str(rec.get("cat", "unknown"))
          ev = str(rec.get("ev", "unknown"))
          cat_counts[cat] += 1
          ev_counts[f"{cat}.{ev}"] += 1
          recent.append(rec)
          if len(recent) > 30:
            recent.pop(0)

          if cat == "front_green":
            if ev == "lag_lockout":
              fg_lag_lockouts += 1
            elif ev == "veto":
              fg_vetos[str(rec.get("reason", "unknown"))] += 1
            elif ev == "launch_start":
              fg_launches += 1
            elif ev == "decode_error":
              fg_decode_errors += 1
          elif cat == "long_enh":
            if ev == "follow_boost_state":
              state = str(rec.get("state", ""))
              if state == "active":
                try:
                  ts = float(rec.get("ts", 0.0) or 0.0)
                except (TypeError, ValueError):
                  ts = 0.0
                if ts > 0.0:
                  fb_restart_times = [t for t in fb_restart_times if 0.0 <= (ts - t) <= 10.0]
                  fb_restart_times.append(ts)
                  if len(fb_restart_times) >= 3:
                    fb_frequent_restarts += 1
              elif state in ("off", "exit", "cooldown") and rec.get("reason"):
                fb_exit_reasons[str(rec.get("reason"))] += 1
          elif cat == "section_avg":
            if ev == "cannot_meet":
              sec_cannot_meet += 1
            elif ev == "tunnel_bridge":
              sec_tunnel_bridges += 1
          elif cat == "desire_turn":
            if ev == "memory_clear":
              try:
                ms = float(rec.get("elapsed_ms", 0.0) or 0.0)
              except (TypeError, ValueError):
                ms = 0.0
              if ms > turn_clear_max_ms:
                turn_clear_max_ms = ms
              if rec.get("verified_zero") is False:
                turn_clear_fail += 1
            elif ev == "repulse":
              turn_repulses += 1
          elif cat == "safety_guard":
            if ev == "panda_fast_cut":
              panda_fast_cuts += 1
            elif ev == "soft_fault_absorbed":
              soft_fault_absorbed += 1
            elif ev == "soft_fault_tripped":
              soft_fault_tripped += 1
            elif ev == "steer_stop_warning":
              steer_stop_warnings += 1
            elif ev == "stock_fcw_alert":
              stock_fcw_alerts += 1
            elif ev == "gear_unknown_pause":
              gear_unknown_pauses += 1
            elif ev == "angle_saturation" and rec.get("held_at_limit"):
              angle_sat_held += 1
          elif cat == "navi":
            if ev == "cross_traffic_detect":
              cross_traffic_count += 1
            elif ev == "passed_cam_suppressed":
              passed_cam_suppressed += 1
            elif ev == "carrot_v2_stale":
              carrot_v2_stale += 1
            elif ev == "nmirror_unknown_keys":
              keys = rec.get("keys")
              if isinstance(keys, list):
                for k in keys:
                  nmirror_unknown_keys.add(str(k))
          elif cat == "system":
            if ev == "panda_prereset":
              last_panda_prereset = rec
    except OSError:
      continue

  warnings: list[str] = []
  if fg_lag_lockouts > 0:
    warnings.append(f"front_green 지연 락아웃 {fg_lag_lockouts}회 발생 (CPU/디코딩 지연 점검 필요)")
  if fg_decode_errors > 0:
    warnings.append(f"front_green 디코더 오류 {fg_decode_errors}회 발생")
  if fb_frequent_restarts > 0:
    warnings.append(f"FollowBoost 10초 내 3회+ 빈번 재시작 {fb_frequent_restarts}회 (울컥임 주의)")
  if panda_fast_cuts > 0:
    warnings.append(f"PandaFastCut(~300ms 종방향 신속 해제) {panda_fast_cuts}회 발동")
  if soft_fault_tripped > 0:
    warnings.append(f"SoftFaultWindow 유예 초과 해제 {soft_fault_tripped}회 (흡수 {soft_fault_absorbed}회)")
  if steer_stop_warnings > 0:
    warnings.append(f"SteerStopWarning(무음 조향해제 방지 경고) {steer_stop_warnings}회 발동")
  if sec_cannot_meet > 0:
    warnings.append(f"구간단속 초과불가(cannotMeet) {sec_cannot_meet}회 감지")
  if turn_clear_fail > 0:
    warnings.append(f"desire_turn 메모리 클리어 0 검증 실패 {turn_clear_fail}건")
  if turn_clear_max_ms > 5.0:
    warnings.append(f"desire_turn 메모리 클리어 최대 소요 {turn_clear_max_ms:.2f}ms (5ms 초과)")
  if carrot_v2_stale > 0:
    warnings.append(f"CarrotNavi v2 무응답/스테일 폴백 {carrot_v2_stale}회")

  return {
    "diag_dir": root,
    "days": days,
    "files": [os.path.basename(p) for p in files],
    "total_records": total_records,
    "category_counts": dict(cat_counts),
    "event_counts": dict(ev_counts.most_common(40)),
    "metrics": {
      "front_green": {
        "launches": fg_launches,
        "lag_lockouts": fg_lag_lockouts,
        "decode_errors": fg_decode_errors,
        "vetos": dict(fg_vetos),
      },
      "follow_boost": {
        "frequent_restarts_10s": fb_frequent_restarts,
        "exit_reasons": dict(fb_exit_reasons),
      },
      "section_avg": {
        "cannot_meet": sec_cannot_meet,
        "tunnel_bridges": sec_tunnel_bridges,
      },
      "desire_turn": {
        "repulses": turn_repulses,
        "clear_max_ms": round(turn_clear_max_ms, 3),
        "clear_verify_failures": turn_clear_fail,
      },
      "safety_guard": {
        "panda_fast_cuts": panda_fast_cuts,
        "soft_fault_absorbed": soft_fault_absorbed,
        "soft_fault_tripped": soft_fault_tripped,
        "steer_stop_warnings": steer_stop_warnings,
        "stock_fcw_alerts": stock_fcw_alerts,
        "gear_unknown_pauses": gear_unknown_pauses,
        "angle_sat_held": angle_sat_held,
      },
      "navi": {
        "cross_traffic_detect": cross_traffic_count,
        "passed_cam_suppressed": passed_cam_suppressed,
        "carrot_v2_stale": carrot_v2_stale,
        "nmirror_unknown_keys": sorted(nmirror_unknown_keys),
      },
      "last_panda_prereset": last_panda_prereset,
    },
    "warnings": warnings,
    "recent_events": recent,
  }


def format_report_ko(summary: dict[str, Any]) -> str:
  lines = [
    f"=== EV4 기능 진단 리포트 (최근 {summary['days']}일) ===",
    f"경로: {summary['diag_dir']} | 파일 {len(summary['files'])}개 | 총 {summary['total_records']}건",
  ]
  if summary["files"]:
    lines.append("파일: " + ", ".join(summary["files"]))
  lines.append("")
  if summary["warnings"]:
    lines.append("[이상 징후]")
    for w in summary["warnings"]:
      lines.append(f"  - {w}")
  else:
    lines.append("[이상 징후] 특이사항 없음")

  lines.append("")
  lines.append("[카테고리별 건수]")
  if summary["category_counts"]:
    for cat, cnt in sorted(summary["category_counts"].items()):
      lines.append(f"  - {cat}: {cnt}")
  else:
    lines.append("  (기록 없음)")

  m = summary["metrics"]
  lines.extend([
    "",
    "[핵심 지표]",
    f"  - 초록불 출발: 발진 {m['front_green']['launches']}회 / 지연락아웃 {m['front_green']['lag_lockouts']}회 / 디코드오류 {m['front_green']['decode_errors']}회",
    f"  - FollowBoost: 10초 빈번재시작 {m['follow_boost']['frequent_restarts_10s']}회 / 종료사유 {m['follow_boost']['exit_reasons']}",
    f"  - 구간단속: 터널브리지 {m['section_avg']['tunnel_bridges']}회 / 초과불가 {m['section_avg']['cannot_meet']}회",
    f"  - 회전 메모리: 재펄스 {m['desire_turn']['repulses']}회 / 클리어 최대 {m['desire_turn']['clear_max_ms']}ms / 실패 {m['desire_turn']['clear_verify_failures']}건",
    f"  - 안전가드: stockFcw {m['safety_guard']['stock_fcw_alerts']}회 / SoftFault 흡수·해제 {m['safety_guard']['soft_fault_absorbed']}·{m['safety_guard']['soft_fault_tripped']} / PandaFastCut {m['safety_guard']['panda_fast_cuts']} / SteerStopWarning {m['safety_guard']['steer_stop_warnings']}",
    f"  - 내비: 교차차량 {m['navi']['cross_traffic_detect']}회 / 통과카메라억제 {m['navi']['passed_cam_suppressed']}회 / v2스테일 {m['navi']['carrot_v2_stale']}회",
  ])
  if m["last_panda_prereset"]:
    pr = m["last_panda_prereset"]
    lines.append(
      f"  - 최근 Panda 사전상태: uptime={pr.get('uptime')}s safety={pr.get('safety_mode')} "
      f"ign_line={pr.get('ignition_line')} ign_can={pr.get('ignition_can')} power_save={pr.get('power_save_enabled')}"
    )
  return "\n".join(lines)


def main() -> None:
  ap = argparse.ArgumentParser(description="EV4 feature diagnostic JSONL analyzer")
  ap.add_argument("--dir", dest="diag_dir", default=None, help="override diag directory")
  ap.add_argument("--days", type=int, default=3, help="number of recent days to include")
  ap.add_argument("--json", action="store_true", help="output JSON instead of text report")
  args = ap.parse_args()
  summary = summarize_diag_logs(diag_dir=args.diag_dir, days=args.days)
  if args.json:
    print(json.dumps(summary, ensure_ascii=False, indent=2))
  else:
    print(format_report_ko(summary))


if __name__ == "__main__":
  main()
