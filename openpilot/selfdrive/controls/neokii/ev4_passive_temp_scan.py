#!/usr/bin/env python3
"""EV4 Bus 0 Passive Temperature & TPMS 0x3A0 Bytes 12-15 Analyzer.

Ready-to-run offline/on-device scanner for inspecting recorded openpilot `rlog` / `rlog.zst`
segments on comma 4 to determine whether:
  1) Bus 0 `0x3A0` (TPMS, 16B, 5Hz) unparsed `bytes[12:16]` carry tire temperatures or other data.
  2) Any Bus 0 `1..10 Hz` frame carries passive HVAC indoor/outdoor/ambient temperatures.

Pure Python stdlib at import time (`LogReader` is lazily imported inside `scan_route_rlogs`).
"""
from __future__ import annotations

import argparse
from collections import defaultdict
from contextlib import suppress
import glob
import json
import os
import sys
from typing import Any

TPMS_ADDR = 0x3A0
TPMS_SENTINEL_12_16 = b"\xFF\xFF\xFF\x3F"

# Already-decoded BMS / powertrain / chassis addresses on EV4 Bus 0 (excluded by default).
DEFAULT_EXCLUDE_BUS0_ADDRS: frozenset[int] = frozenset({
  0x035, 0x045, 0x055, 0x060, 0x065, 0x070, 0x0A0, 0x0A1, 0x0EA, 0x0FA,
  0x10B, 0x120, 0x125, 0x150, 0x160, 0x161, 0x170, 0x1A0, 0x1AA, 0x1CF,
  0x1E0, 0x205, 0x20A, 0x215, 0x21A, 0x225, 0x235, 0x255, 0x2A3, 0x2B5,
  0x2FA, 0x320, 0x362, 0x364, 0x380, 0x3A0,
})

TEMP_ENCODINGS: tuple[tuple[str, Any], ...] = (
  ("hvac_half_c", lambda b: b * 0.5 - 40.0),
  ("offset_40", lambda b: float(b - 40)),
  ("offset_50", lambda b: float(b - 50)),
  ("int8_c", lambda b: float(b - 256 if b > 127 else b)),
)


def _byte_stats(values: list[int]) -> dict[str, Any]:
  if not values:
    return {"count": 0}
  uniq = sorted(set(values))
  return {
    "count": len(values),
    "unique_cnt": len(uniq),
    "min": uniq[0],
    "max": uniq[-1],
    "start": values[0],
    "end": values[-1],
    "delta": values[-1] - values[0],
    "sample_hex": [f"0x{v:02X}" for v in uniq[:8]],
  }


def _is_smooth_series(vals: list[float], max_step: float = 3.0) -> tuple[bool, int, float]:
  if len(vals) < 2:
    return False, 0, 0.0
  jumps = 0
  max_abs_step = 0.0
  for i in range(1, len(vals)):
    step = abs(vals[i] - vals[i - 1])
    if step > max_abs_step:
      max_abs_step = step
    if step > max_step:
      jumps += 1
  return (jumps == 0), jumps, round(max_abs_step, 2)


def _monotonic_ratio(vals: list[float]) -> float:
  if len(vals) < 2:
    return 0.0
  non_dec = 0
  changes = 0
  for i in range(1, len(vals)):
    diff = vals[i] - vals[i - 1]
    if diff != 0:
      changes += 1
      if diff > 0:
        non_dec += 1
  if changes == 0:
    return 0.0
  return non_dec / changes


def analyze_tpms_3a0_samples(samples: list[tuple[float, bytes]]) -> dict[str, Any]:
  """Analyze Bus 0 `0x3A0` (TPMS, 16B, 5Hz) frames across a drive, focusing on `bytes[12:16]`."""
  valid_16 = [(float(t), bytes(dat)) for t, dat in samples if len(dat) >= 16]
  valid_16.sort(key=lambda x: x[0])
  if not valid_16:
    return {
      "addr": f"0x{TPMS_ADDR:03X}",
      "total_frames": len(samples),
      "frames_16b": 0,
      "sentinel_frames": 0,
      "valid_tail_frames": 0,
      "verdict": "insufficient_data",
      "verdict_ko": "0x3A0 16바이트 프레임이 없어 분석할 수 없습니다.",
    }

  sentinel_cnt = 0
  tail_valid: list[tuple[float, bytes]] = []
  psi_lists: dict[str, list[int]] = {"fl": [], "fr": [], "rl": [], "rr": []}
  byte8_vals: list[int] = []
  bytes_9_11_vals: list[bytes] = []

  for t, dat in valid_16:
    psi_lists["fl"].append(dat[4])
    psi_lists["fr"].append(dat[5])
    psi_lists["rl"].append(dat[6])
    psi_lists["rr"].append(dat[7])
    byte8_vals.append(dat[8])
    bytes_9_11_vals.append(dat[9:12])
    if dat[12:16] == TPMS_SENTINEL_12_16:
      sentinel_cnt += 1
    else:
      tail_valid.append((t, dat[12:16]))

  duration_s = round(max(0.0, valid_16[-1][0] - valid_16[0][0]), 2)
  bytes_9_11_uniq = sorted({b.hex() for b in bytes_9_11_vals})

  tail_bytes: dict[str, Any] = {}
  temp_like_bytes: list[dict[str, Any]] = []
  word_vals = [int.from_bytes(w, "little") for _, w in tail_valid]
  word_uniq = sorted(set(word_vals))
  word_hex_samples = [f"0x{w:08X}" for w in word_uniq[:10]]

  for offset in range(4):
    idx = 12 + offset
    bvals = [w[offset] for _, w in tail_valid]
    st = _byte_stats(bvals)
    enc_hits: list[dict[str, Any]] = []
    if len(bvals) >= 4:
      for enc_name, fn in TEMP_ENCODINGS:
        cvals = [fn(v) for v in bvals]
        c_min, c_max = min(cvals), max(cvals)
        if not (-15.0 <= c_min <= 65.0 and -15.0 <= c_max <= 65.0):
          continue
        smooth, jumps, max_step = _is_smooth_series(cvals, max_step=3.0)
        if smooth:
          hit = {
            "encoding": enc_name,
            "start_c": round(cvals[0], 1),
            "end_c": round(cvals[-1], 1),
            "delta_c": round(cvals[-1] - cvals[0], 1),
            "min_c": round(c_min, 1),
            "max_c": round(c_max, 1),
            "max_step_c": max_step,
            "monotonic_pos_ratio": round(_monotonic_ratio(cvals), 2),
          }
          enc_hits.append(hit)
          temp_like_bytes.append({"byte": idx, **hit})
        elif jumps > 0 and len(set(bvals)) > 1:
          st["non_smooth_max_step_" + enc_name] = max_step
    st["temp_encoding_hits"] = enc_hits
    tail_bytes[f"byte_{idx}"] = st

  # Check if bytes[12:16] rotates across <= 8 discrete values (e.g. 4-wheel sensor ID / mux)
  rotates_discrete = 2 <= len(word_uniq) <= 8 and len(tail_valid) >= 12
  all_tail_temp_hits = len({h["byte"] for h in temp_like_bytes})

  if len(tail_valid) < 5:
    verdict = "insufficient_data"
    verdict_ko = "초기화 완료된 0x3A0 bytes[12:16] 샘플이 부족합니다 (모두 센티넬 또는 5프레임 미만)."
  elif all_tail_temp_hits >= 1 and any(
    0.5 <= h["delta_c"] <= 15.0 and h["monotonic_pos_ratio"] >= 0.7 for h in temp_like_bytes
  ):
    verdict = "temp_candidate"
    hit_bytes = sorted({h["byte"] for h in temp_like_bytes})
    verdict_ko = f"0x3A0 bytes {hit_bytes}에서 타이어 예열과 유사한 단조 상승 온도 패턴 후보가 발견되었습니다."
  elif rotates_discrete:
    verdict = "not_simple_temp"
    verdict_ko = f"0x3A0 bytes[12:16]는 {len(word_uniq)}개 고정값 순환(센서 ID 또는 상태 멀티플렉스 가능성)으로 단순 온도 바이트가 아닙니다."
  elif temp_like_bytes:
    verdict = "temp_candidate"
    hit_bytes = sorted({h["byte"] for h in temp_like_bytes})
    verdict_ko = f"0x3A0 bytes {hit_bytes}에서 완만한 온도 범위 후보 발견(단조 상승 아님 — 실차 OBD 값 대조 필요)."
  else:
    verdict = "not_simple_temp"
    verdict_ko = "0x3A0 bytes[12:16]는 단순 1바이트 온도 패턴(급격한 점프 또는 범위 이탈)이 아닙니다 (센서 ID/카운터/비트패킹 가능성)."

  return {
    "addr": f"0x{TPMS_ADDR:03X}",
    "total_frames": len(samples),
    "frames_16b": len(valid_16),
    "duration_s": duration_s,
    "sentinel_frames": sentinel_cnt,
    "valid_tail_frames": len(tail_valid),
    "psi_summary": {k: _byte_stats(v) for k, v in psi_lists.items()},
    "byte_8": _byte_stats(byte8_vals),
    "bytes_9_11_unique_hex": bytes_9_11_uniq[:8],
    "bytes_9_11_constant": len(bytes_9_11_uniq) <= 1,
    "bytes_12_15_word_unique_cnt": len(word_uniq),
    "bytes_12_15_word_samples": word_hex_samples,
    "bytes_12_15_rotates_discrete": rotates_discrete,
    "tail_bytes": tail_bytes,
    "temp_like_bytes": temp_like_bytes,
    "verdict": verdict,
    "verdict_ko": verdict_ko,
  }


def scan_bus0_temp_candidates(
  frames_by_addr: dict[int, list[tuple[float, bytes]]],
  *,
  exclude_addrs: set[int] | frozenset[int] | None = None,
  min_hz: float = 1.0,
  max_hz: float = 10.0,
  max_results: int = 25,
) -> list[dict[str, Any]]:
  """Scan Bus 0 `1..10 Hz` frames for smooth HKMC temperature byte candidates."""
  excluded = DEFAULT_EXCLUDE_BUS0_ADDRS if exclude_addrs is None else exclude_addrs
  candidates: list[dict[str, Any]] = []

  for addr in sorted(frames_by_addr.keys()):
    if addr in excluded:
      continue
    samples = frames_by_addr[addr]
    if len(samples) < 5:
      continue
    samples = sorted((float(t), bytes(d)) for t, d in samples if len(d) >= 4)
    if len(samples) < 5:
      continue
    dur_s = samples[-1][0] - samples[0][0]
    if dur_s <= 0.0:
      continue
    hz = len(samples) / dur_s
    if not (min_hz <= hz <= max_hz):
      continue

    # Use most common payload length
    len_counts: dict[int, int] = defaultdict(int)
    for _, dat in samples:
      len_counts[len(dat)] += 1
    dom_len = max(len_counts.items(), key=lambda kv: kv[1])[0]
    filt = [(t, d) for t, d in samples if len(d) == dom_len]
    if len(filt) < 5:
      continue

    # Downsample to ~1 Hz representative points if very dense so counter jitter doesn't dominate
    step_sample = max(1, int(round(hz)))
    sampled_vals = [d for _, d in filt[::step_sample]]
    if filt[-1][1] != sampled_vals[-1]:
      sampled_vals.append(filt[-1][1])
    if len(sampled_vals) < 4:
      sampled_vals = [d for _, d in filt]

    # Skip CRC/counter header bytes (idx 0..2)
    for idx in range(3, dom_len):
      raw_b = [d[idx] for d in sampled_vals]
      uniq_b = set(raw_b)
      if len(uniq_b) <= 1:
        # Constant bytes across entire drive are usually unused/config flags, not live sensors
        continue
      # Skip monotonic wrapping rolling counters (many +1 steps covering wide range)
      wrap_steps = sum(1 for i in range(1, len(raw_b)) if ((raw_b[i] - raw_b[i - 1]) & 0xFF) == 1)
      if wrap_steps >= max(3, int((len(raw_b) - 1) * 0.6)) and (max(raw_b) - min(raw_b)) > 20:
        continue

      for enc_name, fn in TEMP_ENCODINGS:
        cvals = [fn(v) for v in raw_b]
        c_min, c_max = min(cvals), max(cvals)
        if not (-15.0 <= c_min <= 65.0 and -15.0 <= c_max <= 65.0):
          continue
        smooth, _jumps, max_step = _is_smooth_series(cvals, max_step=3.0)
        if not smooth:
          continue

        delta_c = round(cvals[-1] - cvals[0], 1)
        span_c = c_max - c_min
        if span_c <= 0.0:
          continue
        mono_pos = _monotonic_ratio(cvals)
        is_warmup = (0.5 <= delta_c <= 15.0) and (mono_pos >= 0.65)
        is_steady_ambient = (abs(delta_c) <= 4.0) and (span_c <= 5.0) and (len(uniq_b) <= 12)
        if not (is_warmup or is_steady_ambient or span_c <= 15.0):
          continue

        # Higher score = smoother, physically plausible warmup or steady ambient signal
        kind = "warmup" if is_warmup else ("ambient" if is_steady_ambient else "smooth")
        step_pen = max_step * 8.0
        uniq_bonus = min(15.0, float(len(uniq_b)) * 2.0)
        kind_bonus = 40.0 if is_warmup else (25.0 if is_steady_ambient else 10.0)
        mono_bonus = mono_pos * 15.0 if is_warmup else 0.0
        enc_bonus = 5.0 if enc_name == "hvac_half_c" else (3.0 if enc_name == "offset_50" else 0.0)
        smoothness_score = round(max(0.0, kind_bonus + uniq_bonus + mono_bonus + enc_bonus - step_pen), 1)

        candidates.append({
          "addr": f"0x{addr:03X}",
          "addr_int": addr,
          "len": dom_len,
          "hz": round(hz, 2),
          "byte": idx,
          "encoding": enc_name,
          "kind": kind,
          "start_c": round(cvals[0], 1),
          "end_c": round(cvals[-1], 1),
          "delta_c": delta_c,
          "min_c": round(c_min, 1),
          "max_c": round(c_max, 1),
          "max_step_c": max_step,
          "unique_cnt": len(uniq_b),
          "monotonic_pos_ratio": round(mono_pos, 2),
          "smoothness_score": smoothness_score,
        })

  candidates.sort(
    key=lambda c: (
      c["smoothness_score"],
      1 if c["kind"] == "warmup" else 0,
      -c["max_step_c"],
      c["unique_cnt"],
    ),
    reverse=True,
  )
  return candidates[:max(1, int(max_results))]


def _find_rlog_segments(route_glob_or_dir: str, realdata_dir: str = "/data/media/0/realdata") -> tuple[str, list[str]]:
  if route_glob_or_dir:
    target = os.path.expanduser(route_glob_or_dir)
    if os.path.isdir(target):
      segs = sorted(glob.glob(os.path.join(target, "rlog.zst")) + glob.glob(os.path.join(target, "rlog")))
      if segs:
        return target, segs
      # Route prefix directory containing --0, --1, ...
      sub = sorted(
        glob.glob(os.path.join(target, "*", "rlog.zst"))
        + glob.glob(os.path.join(target, "*", "rlog"))
      )
      return target, sub
    matched = sorted(glob.glob(target))
    if matched:
      segs = []
      for p in matched:
        if os.path.isfile(p):
          segs.append(p)
        elif os.path.isdir(p):
          for fn in ("rlog.zst", "rlog"):
            fp = os.path.join(p, fn)
            if os.path.isfile(fp):
              segs.append(fp)
              break
      return route_glob_or_dir, sorted(set(segs))
    return route_glob_or_dir, []

  # Auto-pick the latest multi-segment route in realdata_dir
  if not os.path.isdir(realdata_dir):
    return "", []
  by_route: dict[str, list[tuple[int, str]]] = defaultdict(list)
  for entry in os.listdir(realdata_dir):
    if "--" not in entry:
      continue
    parts = entry.rsplit("--", 1)
    if len(parts) != 2 or not parts[1].isdigit():
      continue
    route_id, seg_idx = parts[0], int(parts[1])
    for fn in ("rlog.zst", "rlog"):
      fp = os.path.join(realdata_dir, entry, fn)
      if os.path.isfile(fp):
        by_route[route_id].append((seg_idx, fp))
        break
  if not by_route:
    return "", []
  # Prefer latest route (by newest segment mtime) that has >= 3 segments
  ranked: list[tuple[int, float, str, list[str]]] = []
  for route_id, items in by_route.items():
    items.sort(key=lambda x: x[0])
    paths = [p for _, p in items]
    with suppress(OSError):
      newest_mtime = max(os.path.getmtime(p) for p in paths)
      ranked.append((1 if len(paths) >= 3 else 0, newest_mtime, route_id, paths))
  if not ranked:
    return "", []
  ranked.sort(key=lambda x: (x[0], x[1]), reverse=True)
  return ranked[0][2], ranked[0][3]


def _pick_evenly(paths: list[str], max_segments: int) -> list[str]:
  if max_segments <= 0 or len(paths) <= max_segments:
    return list(paths)
  if max_segments == 1:
    return [paths[0]]
  last = len(paths) - 1
  idxs = sorted({int(round(i * last / (max_segments - 1))) for i in range(max_segments)})
  return [paths[i] for i in idxs]


def scan_route_rlogs(
  route_glob_or_dir: str = "",
  *,
  discoveries_path: str = "/data/ntune/ev4_can_discoveries.json",
  max_segments: int = 25,
  realdata_dir: str = "/data/media/0/realdata",
) -> dict[str, Any]:
  """Read Bus 0 CAN frames from recorded openpilot rlog segments and analyze temp candidates."""
  route_id, all_segs = _find_rlog_segments(route_glob_or_dir, realdata_dir=realdata_dir)
  selected = _pick_evenly(all_segs, max_segments)

  discoveries: Any = None
  if discoveries_path and os.path.isfile(discoveries_path):
    with suppress(Exception):
      with open(discoveries_path, "r", encoding="utf-8") as f:
        discoveries = json.load(f)

  if not selected:
    return {
      "route": route_id,
      "segments_found": 0,
      "segments_scanned": 0,
      "error": f"No rlog segments found for {route_glob_or_dir or realdata_dir!r}",
      "discoveries_loaded": discoveries is not None,
      "discoveries_path": discoveries_path,
      "tpms_3a0": analyze_tpms_3a0_samples([]),
      "bus0_temp_candidates": [],
    }

  # Lazy import so this module remains pure-stdlib on Windows dev machines.
  from openpilot.tools.lib.logreader import LogReader

  frames_by_addr: dict[int, list[tuple[float, bytes]]] = defaultdict(list)
  last_kept_ts: dict[int, float] = {}
  addr_counts: dict[int, int] = defaultdict(int)
  t0_ns: int | None = None
  total_bus0_frames = 0
  scan_errors: list[str] = []

  for seg_path in selected:
    try:
      lr = LogReader(seg_path)
      for msg in lr:
        if msg.which() != "can":
          continue
        if t0_ns is None:
          t0_ns = int(msg.logMonoTime)
        t_s = max(0.0, (int(msg.logMonoTime) - t0_ns) / 1e9)
        for fr in msg.can:
          if int(fr.src) != 0:
            continue
          addr = int(fr.address)
          total_bus0_frames += 1
          addr_counts[addr] += 1
          min_gap = 1.0 if addr == TPMS_ADDR else 2.0
          if (t_s - last_kept_ts.get(addr, -99.0)) >= min_gap:
            last_kept_ts[addr] = t_s
            frames_by_addr[addr].append((t_s, bytes(fr.dat)))
    except Exception as exc:
      scan_errors.append(f"{os.path.basename(os.path.dirname(seg_path))}: {exc}")

  tpms_report = analyze_tpms_3a0_samples(frames_by_addr.get(TPMS_ADDR, []))
  dur_est = max(1.0, len(selected) * 60.0)
  low_rate_frames = {
    a: seq for a, seq in frames_by_addr.items()
    if 0.2 <= (addr_counts[a] / dur_est) <= 12.0
  }
  temp_cands = scan_bus0_temp_candidates(low_rate_frames, min_hz=0.05, max_hz=10.0)
  disc_summary: dict[str, Any] | None = None
  if isinstance(discoveries, dict):
    disc_summary = {
      "keys": sorted(discoveries.keys())[:20],
      "count": len(discoveries.get("entries", discoveries.get("discoveries", discoveries))),
    }
  elif isinstance(discoveries, list):
    disc_summary = {"count": len(discoveries)}

  return {
    "route": route_id,
    "segments_found": len(all_segs),
    "segments_scanned": len(selected),
    "selected_segments": selected,
    "total_bus0_frames": total_bus0_frames,
    "unique_bus0_addrs": len(frames_by_addr),
    "scan_errors": scan_errors,
    "discoveries_loaded": discoveries is not None,
    "discoveries_path": discoveries_path,
    "discoveries_summary": disc_summary,
    "tpms_3a0": tpms_report,
    "bus0_temp_candidates": temp_cands,
  }


def format_report_ko(report: dict[str, Any]) -> str:
  lines: list[str] = []
  lines.append("=== EV4 Bus 0 패시브 온도 / 0x3A0 정밀 분석 리포트 ===")
  lines.append(f"경로/루트: {report.get('route') or '-'}")
  lines.append(
    f"세그먼트: {report.get('segments_scanned', 0)}/{report.get('segments_found', 0)}개 스캔"
    f" · Bus 0 프레임 {report.get('total_bus0_frames', 0):,}건"
    f" ({report.get('unique_bus0_addrs', 0)} ID)"
  )
  if report.get("error"):
    lines.append(f"[오류] {report['error']}")
  disc = report.get("discoveries_loaded")
  lines.append(
    f"ev4_can_discoveries.json: {'로드됨' if disc else '없음'} ({report.get('discoveries_path', '')})"
  )

  tp = report.get("tpms_3a0") or {}
  lines.append("")
  lines.append("[1] Bus 0 0x3A0 (TPMS, 16B) bytes[12:16] 분석")
  lines.append(
    f"  프레임: 전체 {tp.get('total_frames', 0)} / 16B {tp.get('frames_16b', 0)}"
    f" / 미초기화(FF FF FF 3F) {tp.get('sentinel_frames', 0)}"
    f" / 유효 {tp.get('valid_tail_frames', 0)}"
  )
  lines.append(f"  bytes[9:11] 고정 여부: {tp.get('bytes_9_11_constant')} {tp.get('bytes_9_11_unique_hex', [])}")
  lines.append(
    f"  bytes[12:15] 32bit LE 고유값: {tp.get('bytes_12_15_word_unique_cnt', 0)}개"
    f" 샘플={tp.get('bytes_12_15_word_samples', [])[:6]}"
  )
  lines.append(f"  판정: {tp.get('verdict')} — {tp.get('verdict_ko')}")

  cands = report.get("bus0_temp_candidates") or []
  lines.append("")
  lines.append(f"[2] Bus 0 1~10Hz 온도 후보 상위 {len(cands)}개")
  if not cands:
    lines.append("  후보 없음 (타이어 온도·실내/외기 온도는 OBD UDS 전용일 가능성이 높습니다).")
  else:
    for i, c in enumerate(cands[:15], 1):
      lines.append(
        f"  {i:2d}. {c['addr']} byte[{c['byte']}] ({c['encoding']}, {c['kind']})"
        f" {c['start_c']}→{c['end_c']}°C (Δ{c['delta_c']:+}°C, min={c['min_c']}, max={c['max_c']},"
        f" uniq={c['unique_cnt']}, hz={c['hz']}, score={c['smoothness_score']})"
      )
  return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
  parser = argparse.ArgumentParser(description="EV4 Bus 0 패시브 온도 및 0x3A0 bytes[12:16] 스캐너")
  parser.add_argument("--route", default="", help="rlog 루트 디렉토리 또는 glob 패턴 (미지정 시 최신 다중 세그먼트 자동 선택)")
  parser.add_argument("--realdata-dir", default="/data/media/0/realdata", help="기본 realdata 디렉토리")
  parser.add_argument("--discoveries", default="/data/ntune/ev4_can_discoveries.json", help="ev4_can_discoveries.json 경로")
  parser.add_argument("--max-segments", type=int, default=25, help="균등 샘플링할 최대 세그먼트 수")
  parser.add_argument("--out", default="", help="JSON 리포트 저장 경로")
  args = parser.parse_args(argv)

  report = scan_route_rlogs(
    args.route,
    discoveries_path=args.discoveries,
    max_segments=args.max_segments,
    realdata_dir=args.realdata_dir,
  )
  print(format_report_ko(report))
  if args.out:
    out_dir = os.path.dirname(os.path.abspath(args.out))
    if out_dir:
      os.makedirs(out_dir, exist_ok=True)
    with open(args.out, "w", encoding="utf-8") as f:
      json.dump(report, f, ensure_ascii=False, indent=2)
    print(f"\nJSON 저장 완료: {args.out}")
  return 0 if not report.get("error") else 1


if __name__ == "__main__":
  sys.exit(main())
