"""nPilot dedicated CLI & reusable storage breakdown/cleanup helpers.

Works identically from:
- SSH / interactive shell: `npilot <command> [args...]`
- Web terminal & allowlisted API: `run_registered_command(...)`

All subprocess calls use fixed argument lists (`shell=False`).
"""
from __future__ import annotations

from datetime import datetime, timedelta, timezone
import json
import os
import shutil
import subprocess
import sys
import time
from typing import Any
from urllib.error import URLError
from urllib.request import Request, urlopen

_KST = timezone(timedelta(hours=9))
_ERR_PREFIXES = ("error_", "car_diag_", "cits_diag_", "console_")


def _dir_size_and_count(path: str, *, max_entries: int = 20000) -> tuple[int, int]:
  """Return (bytes, entry_count) bounded to avoid stalling on giant trees."""
  if not os.path.exists(path):
    return 0, 0
  if os.path.isfile(path):
    try:
      return os.path.getsize(path), 1
    except OSError:
      return 0, 0
  total = 0
  count = 0
  try:
    for root, dirs, files in os.walk(path, followlinks=False):
      for fn in files:
        count += 1
        if count > max_entries:
          return total, count
        fp = os.path.join(root, fn)
        try:
          if not os.path.islink(fp):
            total += os.path.getsize(fp)
        except OSError:
          pass
      # count top-level directories only via caller when needed
      _ = dirs
  except OSError:
    pass
  return total, count


def _count_subdirs(path: str) -> int:
  if not os.path.isdir(path):
    return 0
  try:
    return sum(
      1
      for fn in os.listdir(path)
      if not fn.startswith(".") and os.path.isdir(os.path.join(path, fn))
    )
  except OSError:
    return 0


def get_storage_breakdown(data_root: str = "/data") -> dict[str, Any]:
  """Return disk usage summary and itemized category breakdown for `/data`."""
  target = data_root if os.path.isdir(data_root) else "."
  try:
    du = shutil.disk_usage(target)
    total_b = int(du.total)
    used_b = int(du.used)
    free_b = int(du.free)
  except OSError:
    total_b = used_b = free_b = 0

  total_gb = round(total_b / (1024 ** 3), 1)
  used_gb = round(used_b / (1024 ** 3), 1)
  free_gb = round(free_b / (1024 ** 3), 1)
  free_pct = round((free_b / total_b) * 100.0, 1) if total_b > 0 else 0.0
  used_pct = round((used_b / total_b) * 100.0, 1) if total_b > 0 else 0.0

  specs = [
    ("realdata", "주행 영상 (realdata)", [os.path.join(data_root, "media", "0", "realdata")], "routes", "오프로드에서 오래된 세그먼트 정리 가능"),
    ("git", "Git 저장소 (.git)", [os.path.join(data_root, "openpilot", ".git")], "files", "코드 업데이트 이력 (유지 권장)"),
    ("scons_cache", "빌드 캐시 (scons_cache)", [os.path.join(data_root, "scons_cache")], "files", "언제든 안전 삭제 가능"),
    ("swaglog", "시스템 로그 (swaglog)", [os.path.join(data_root, "log")], "files", "시스템 자동 순환 로그"),
    ("obd_logs", "OBD 진단 로그", [os.path.join(data_root, "community", "obd_logs")], "files", "ECU 덤프 · 배터리 이력"),
    ("npilot_errors", "에러 · 진단 로그", [os.path.join(data_root, "media", "0", "npilot_errors")], "files", "오래된 항목 정리 가능"),
    ("backups", "구버전 백업 · 임시 파일", [os.path.join(data_root, "openpilot.comma"), os.path.join(data_root, "tmp")], "files", "언제든 안전 삭제 가능"),
    ("tailscale", "Tailscale VPN", [os.path.join(data_root, "tailscale")], "files", "OS 업데이트 유지용 영구 설치"),
  ]

  items: list[dict[str, Any]] = []
  for item_id, label, paths, count_kind, note in specs:
    sz = 0
    cnt = 0
    for p in paths:
      if not os.path.exists(p):
        continue
      b, c = _dir_size_and_count(p)
      sz += b
      cnt += _count_subdirs(p) if count_kind == "routes" else c
    if sz == 0 and cnt == 0 and item_id in ("scons_cache", "backups"):
      continue
    items.append({
      "id": item_id,
      "label": label,
      "bytes": sz,
      "mb": round(sz / (1024 ** 2), 1),
      "gb": round(sz / (1024 ** 3), 2),
      "pct_of_total": round((sz / total_b) * 100.0, 1) if total_b > 0 else 0.0,
      "count": cnt,
      "cleanable": item_id in ("scons_cache", "npilot_errors", "backups", "realdata"),
      "note": note,
    })
  items.sort(key=lambda x: x["bytes"], reverse=True)

  return {
    "data_root": data_root,
    "total_gb": total_gb,
    "used_gb": used_gb,
    "free_gb": free_gb,
    "total_pct": 100.0 if total_b > 0 else 0.0,
    "used_pct": used_pct,
    "free_pct": free_pct,
    "low_space": bool(total_b > 0 and free_pct < 20.0),
    "items": items,
  }


def cleanup_caches_and_logs(data_root: str = "/data", keep_per_group: int = 3) -> dict[str, Any]:
  """Safely remove build cache, stale backups, old /data/tmp entries, and old error logs. Safe while onroad."""
  removed_items = 0
  freed_bytes = 0
  keep_n = max(1, min(50, int(keep_per_group)))

  # 1) Build cache & old backup directory
  for rel in ("scons_cache", "openpilot.comma"):
    p = os.path.join(data_root, rel)
    if os.path.isdir(p):
      sz, _ = _dir_size_and_count(p, max_entries=50000)
      try:
        shutil.rmtree(p, ignore_errors=False)
        removed_items += 1
        freed_bytes += sz
      except OSError:
        shutil.rmtree(p, ignore_errors=True)
    elif os.path.isfile(p):
      try:
        sz = os.path.getsize(p)
        os.unlink(p)
        removed_items += 1
        freed_bytes += sz
      except OSError:
        pass

  # 2) Old error/diagnostic logs (keep latest keep_n per prefix)
  err_dir = os.path.join(data_root, "media", "0", "npilot_errors")
  if os.path.isdir(err_dir):
    for prefix in _ERR_PREFIXES:
      try:
        matches = []
        for fn in os.listdir(err_dir):
          fp = os.path.join(err_dir, fn)
          if fn.startswith(prefix) and os.path.isfile(fp):
            matches.append((os.path.getmtime(fp), fp))
        matches.sort(reverse=True)
        for _mt, old_fp in matches[keep_n:]:
          try:
            sz = os.path.getsize(old_fp)
            os.unlink(old_fp)
            removed_items += 1
            freed_bytes += sz
          except OSError:
            pass
      except OSError:
        pass

  # 3) Stale /data/tmp entries (> 5 min old)
  tmp_dir = os.path.join(data_root, "tmp")
  if os.path.isdir(tmp_dir):
    now_s = time.time()
    try:
      for fn in os.listdir(tmp_dir):
        fp = os.path.join(tmp_dir, fn)
        try:
          if now_s - os.path.getmtime(fp) < 300.0:
            continue
          if os.path.isfile(fp):
            sz = os.path.getsize(fp)
            os.unlink(fp)
            removed_items += 1
            freed_bytes += sz
          elif os.path.isdir(fp) and fn.startswith("agnos-"):
            sz, _ = _dir_size_and_count(fp, max_entries=50000)
            shutil.rmtree(fp, ignore_errors=True)
            removed_items += 1
            freed_bytes += sz
        except OSError:
          pass
    except OSError:
      pass

  return {
    "removed_items": removed_items,
    "removed_files": removed_items,
    "freed_mb": round(freed_bytes / (1024.0 ** 2), 2),
  }


def cleanup_old_realdata(data_root: str = "/data", keep_segments: int = 40) -> dict[str, Any]:
  """Remove oldest realdata route segments beyond `keep_segments` (caller enforces offroad)."""
  keep_n = max(1, min(500, int(keep_segments)))
  rdir = os.path.join(data_root, "media", "0", "realdata")
  if not os.path.isdir(rdir):
    return {"removed_segments": 0, "kept_segments": 0, "freed_gb": 0.0, "freed_mb": 0.0}
  removed_dirs = 0
  freed_bytes = 0
  segs: list[tuple[float, str]] = []
  try:
    for fn in os.listdir(rdir):
      fp = os.path.join(rdir, fn)
      if os.path.isdir(fp) and not fn.startswith("."):
        try:
          segs.append((os.path.getmtime(fp), fp))
        except OSError:
          pass
    segs.sort(reverse=True)
    for _mt, old_seg in segs[keep_n:]:
      sz, _ = _dir_size_and_count(old_seg, max_entries=1000)
      try:
        shutil.rmtree(old_seg, ignore_errors=False)
        removed_dirs += 1
        freed_bytes += sz
      except OSError:
        shutil.rmtree(old_seg, ignore_errors=True)
  except OSError:
    pass
  kept = max(0, len(segs) - removed_dirs)
  return {
    "removed_segments": removed_dirs,
    "kept_segments": kept,
    "freed_gb": round(freed_bytes / (1024.0 ** 3), 2),
    "freed_mb": round(freed_bytes / (1024.0 ** 2), 2),
  }


def cleanup_all_storage(
  data_root: str = "/data",
  keep_segments: int = 40,
  *,
  is_onroad: bool = False,
  keep_per_group: int = 3,
) -> dict[str, Any]:
  """One-click safe cleanup: caches+logs always; old realdata only while offroad."""
  c_res = cleanup_caches_and_logs(data_root=data_root, keep_per_group=keep_per_group)
  if is_onroad:
    r_res = {"removed_segments": 0, "kept_segments": 0, "freed_gb": 0.0, "freed_mb": 0.0}
    skipped = True
  else:
    r_res = cleanup_old_realdata(data_root=data_root, keep_segments=keep_segments)
    skipped = False
  total_mb = round(float(c_res["freed_mb"]) + float(r_res["freed_mb"]), 2)
  return {
    "removed_items": int(c_res["removed_items"]),
    "removed_segments": int(r_res["removed_segments"]),
    "kept_segments": int(r_res["kept_segments"]),
    "freed_mb": total_mb,
    "freed_gb": round(total_mb / 1024.0, 2),
    "skipped_routes_onroad": skipped,
  }


def _http_json(method: str, url: str, payload: dict[str, Any] | None = None, timeout: float = 5.0) -> dict[str, Any]:
  data = json.dumps(payload).encode("utf-8") if payload is not None else None
  headers = {"Content-Type": "application/json"} if data is not None else {}
  req = Request(url, data=data, headers=headers, method=method)
  with urlopen(req, timeout=timeout) as resp:
    return json.loads(resp.read().decode("utf-8"))


def _run_cmd(argv: list[str], *, cwd: str | None = None, timeout: float = 15.0) -> tuple[int, str]:
  try:
    proc = subprocess.run(argv, cwd=cwd, capture_output=True, text=True, timeout=timeout, check=False)
    out = ((proc.stdout or "") + (proc.stderr or "")).strip()
    return proc.returncode, out
  except FileNotFoundError:
    return 127, f"명령을 찾을 수 없습니다: {argv[0]}"
  except subprocess.TimeoutExpired:
    return 124, f"실행 시간 초과 ({timeout}s)"
  except Exception as exc:
    return 1, str(exc)


def _format_disk_report(info: dict[str, Any]) -> str:
  flag = " ⚠️ 여유공간 부족(<20%)" if info.get("low_space") else " ✓ 정상"
  lines = [
    f"[nPilot 디스크 현황] {info['data_root']}{flag}",
    f"  전체 {info['total_gb']} GB | 사용 {info['used_gb']} GB ({info['used_pct']}%) | 여유 {info['free_gb']} GB ({info['free_pct']}%)",
    "  ------------------------------------------------------------",
  ]
  for it in info.get("items", []):
    sz_txt = f"{it['gb']:.2f} GB" if it["gb"] >= 1.0 else f"{it['mb']:.1f} MB"
    tag = " [정리가능]" if it.get("cleanable") else ""
    lines.append(f"  - {it['label']:<24} {sz_txt:>9} ({it['pct_of_total']:>4.1f}%) · {it['count']}개{tag}")
  return "\n".join(lines)


def _cmd_help(_args: list[str], _ctx: dict[str, Any]) -> tuple[int, str]:
  lines = ["[nPilot CLI 사용법]  (읽기전용 진단 명령은 주행 중에도 안전하게 실행됩니다)", ""]
  for meta in get_command_catalog():
    mode = "상시" if meta["onroad_safe"] else "오프로드"
    lines.append(f"  {meta['usage']:<34} [{mode}] {meta['summary']}")
  return 0, "\n".join(lines)


def _cmd_status(_args: list[str], ctx: dict[str, Any]) -> tuple[int, str]:
  data_root = ctx["data_root"]
  lines = ["[nPilot 시스템 상태 요약]"]
  # 1) uptime & load
  rc_up, out_up = _run_cmd(["uptime"], timeout=3.0)
  if rc_up == 0 and out_up:
    lines.append(f"  가동시간: {out_up}")
  # 2) disk
  d = get_storage_breakdown(data_root)
  warn = " ⚠️" if d["low_space"] else ""
  lines.append(f"  디스크:   여유 {d['free_gb']} GB ({d['free_pct']}%) / 전체 {d['total_gb']} GB{warn}")
  # 3) git
  repo = "/data/openpilot" if os.path.isdir("/data/openpilot/.git") else os.getcwd()
  rc_b, br = _run_cmd(["git", "-C", repo, "rev-parse", "--abbrev-ref", "HEAD"], timeout=4.0)
  rc_c, cm = _run_cmd(["git", "-C", repo, "log", "-n", "1", "--oneline"], timeout=4.0)
  if rc_b == 0 and rc_c == 0:
    lines.append(f"  Git:      {br.strip()} · {cm.strip()}")
  # 4) processes
  rc_ps, out_ps = _run_cmd(["pgrep", "-af", "hardwared|pandad|ntune_web|deleter|tailscaled"], timeout=3.0)
  procs = []
  if rc_ps == 0 and out_ps:
    for ln in out_ps.splitlines():
      for name in ("hardwared", "pandad", "ntune_web", "deleter", "tailscaled"):
        if name in ln and name not in procs:
          procs.append(name)
  lines.append(f"  프로세스: {', '.join(procs) if procs else '(조회 불가)'}")
  # 5) local ntune_web /api/obd/status & /api/state
  try:
    obd = _http_json("GET", "http://127.0.0.1:8080/api/obd/status", timeout=2.0)
    lines.append(
      f"  Panda:    전압 {obd.get('car_voltage_v') or '-'}V | safety={obd.get('safety_model', '-')} | "
      f"하네스={'연결' if obd.get('harness_connected') else '미연결'} | P단진단={'가능' if obd.get('park_diag_ready') else '대기'}"
    )
    if obd.get("soh_pct") is not None:
      lines.append(f"  배터리:   SOH {obd.get('soh_pct')}% | 잔여 {obd.get('remaining_kwh') or '-'} kWh | 셀 {obd.get('cells_populated', 0)}/93")
  except (URLError, OSError, ValueError):
    lines.append("  웹 API:   ntune_web(127.0.0.1:8080) 응답 없음")
  # 6) MaxTimeOffroadMin
  try:
    from openpilot.common.params import Params
    lines.append(f"  자동종료: MaxTimeOffroadMin = {Params().get('MaxTimeOffroadMin', return_default=True)}분")
  except Exception:
    pass
  return 0, "\n".join(lines)


def _cmd_disk(args: list[str], ctx: dict[str, Any]) -> tuple[int, str]:
  data_root = ctx["data_root"]
  is_onroad = bool(ctx.get("is_onroad", False))
  sub = (args[0].lower() if args else "show")
  if sub in ("show", "status", "df"):
    return 0, _format_disk_report(get_storage_breakdown(data_root))
  if sub == "clean":
    caches_only = "--caches-only" in args
    keep = 40
    if "--keep" in args:
      idx = args.index("--keep")
      if idx + 1 < len(args):
        try:
          keep = max(1, min(500, int(args[idx + 1])))
        except ValueError:
          return 2, "[disk] --keep 뒤에는 숫자를 입력하세요 (예: npilot disk clean --keep 40)"
    if caches_only:
      res = cleanup_caches_and_logs(data_root=data_root)
      return 0, f"[disk] 캐시·로그 정리 완료: {res['removed_items']}개 삭제 ({res['freed_mb']} MB 확보)"
    res = cleanup_all_storage(data_root=data_root, keep_segments=keep, is_onroad=is_onroad)
    msg = (
      f"[disk] 전체 정리 완료: 캐시·로그 {res['removed_items']}개 + "
      f"주행영상 {res['removed_segments']}개 삭제 ({res['freed_mb']} MB / {res['freed_gb']} GB 확보)"
    )
    if res["skipped_routes_onroad"]:
      msg += "\n  ※ 주행 중(Onroad)이므로 주행영상(realdata) 삭제는 안전상 건너뛰었습니다."
    return 0, msg
  return 2, "사용법: npilot disk [clean [--caches-only] [--keep 40]]"


def _cmd_obd(args: list[str], _ctx: dict[str, Any]) -> tuple[int, str]:
  sub = (args[0].lower() if args else "status")
  base = "http://127.0.0.1:8080"
  try:
    if sub == "status":
      d = _http_json("GET", f"{base}/api/obd/status", timeout=3.0)
      lines = [
        "[OBD 상태]",
        f"  상태: {d.get('state')} | 주행중: {d.get('is_onroad')} | P단진단가능: {d.get('park_diag_ready')}",
        f"  하네스: {d.get('harness_connected')} | 12V: {d.get('car_voltage_v')}V | safety: {d.get('safety_model')}",
        f"  성공: {d.get('poll_ok_count')}회 | 오류: {d.get('poll_err_count')}회 | SOH: {d.get('soh_pct')}",
      ]
      if d.get("last_error"):
        lines.append(f"  최근 오류: {d.get('last_error')}")
      return 0, "\n".join(lines)
    if sub == "poll":
      d = _http_json("POST", f"{base}/api/obd/poll", {}, timeout=4.0)
      return (0 if d.get("ok") else 1), (
        "정밀 진단 요청을 시작했습니다 (웹 OBD 탭에서 진행 로그 확인 가능)." if d.get("ok") else f"실행 불가: {d.get('error')}"
      )
    if sub == "scan":
      d = _http_json("POST", f"{base}/api/obd/ecu_scan", {"action": "start"}, timeout=4.0)
      return (0 if d.get("ok") else 1), (
        "14개 ECU 전체 스캔을 시작했습니다 (웹 OBD 탭에서 진행 로그 확인 가능)." if d.get("ok") else f"실행 불가: {d.get('error')}"
      )
    if sub == "logs":
      d = _http_json("GET", f"{base}/api/obd/logs", timeout=3.0)
      dumps = d.get("dumps") or []
      sessions = d.get("sessions") or []
      lines = [f"[OBD 로그] ECU 덤프 {len(dumps)}건 · 세션 로그 {len(sessions)}건"]
      for it in dumps[:5]:
        lines.append(f"  - [덤프] {it.get('name')} (ECU {it.get('ecus_found', 0)}종 · DID {it.get('dids_found', 0)}개)")
      for it in sessions[:5]:
        lines.append(f"  - [세션] {it.get('name')} ({it.get('size_bytes', 0)} B)")
      return 0, "\n".join(lines)
  except (URLError, OSError, ValueError) as exc:
    return 1, f"[obd] 로컬 웹 API 연결 실패: {exc}"
  return 2, "사용법: npilot obd [status | poll | scan | logs]"


def _cmd_logs(args: list[str], ctx: dict[str, Any]) -> tuple[int, str]:
  only_errors = "--errors" in args or "-e" in args
  max_lines = 40
  if "--lines" in args:
    idx = args.index("--lines")
    if idx + 1 < len(args):
      try:
        max_lines = max(5, min(200, int(args[idx + 1])))
      except ValueError:
        return 2, "[logs] --lines 뒤에는 숫자를 입력하세요"
  log_dir = os.path.join(ctx["data_root"], "log")
  if not os.path.isdir(log_dir):
    return 1, f"[logs] 로그 디렉터리가 없습니다: {log_dir}"
  files = [
    os.path.join(log_dir, fn)
    for fn in os.listdir(log_dir)
    if fn.startswith("swaglog") and os.path.isfile(os.path.join(log_dir, fn))
  ]
  if not files:
    return 0, "[logs] swaglog 파일이 없습니다."
  files.sort(key=os.path.getmtime, reverse=True)
  target = files[0]
  rows: list[str] = []
  try:
    with open(target, "r", encoding="utf-8", errors="ignore") as fp:
      for raw in fp:
        if "STATUS_PACKET" in raw:
          continue
        try:
          d = json.loads(raw)
        except Exception:
          continue
        lvl = str(d.get("level") or "")
        if only_errors and lvl not in ("ERROR", "CRITICAL", "WARNING"):
          continue
        ts = datetime.fromtimestamp(float(d.get("created") or 0), _KST).strftime("%m-%d %H:%M:%S")
        msg = d.get("msg$s") or d.get("msg") or ""
        s = json.dumps(msg, ensure_ascii=False) if isinstance(msg, dict) else str(msg)
        rows.append(f"{ts} [{lvl[:4]}] {d.get('module', '-')}: {s[:160]}")
  except OSError as exc:
    return 1, f"[logs] 읽기 실패: {exc}"
  tail = rows[-max_lines:]
  head = f"[logs] {os.path.basename(target)} ({'오류·경고' if only_errors else '전체'} 최근 {len(tail)}줄)"
  return 0, head + ("\n" + "\n".join(tail) if tail else "\n  (해당 로그 없음)")


def _cmd_git(args: list[str], _ctx: dict[str, Any]) -> tuple[int, str]:
  sub = (args[0].lower() if args else "status")
  repo = "/data/openpilot" if os.path.isdir("/data/openpilot/.git") else os.getcwd()
  if sub == "status":
    rc1, o1 = _run_cmd(["git", "-C", repo, "log", "-n", "3", "--oneline", "--decorate"], timeout=5.0)
    rc2, o2 = _run_cmd(["git", "-C", repo, "status", "-s"], timeout=5.0)
    if rc1 != 0:
      return rc1, o1
    return 0, f"[git status]\n{o1}\n" + (f"변경사항:\n{o2}" if o2 else "작업 트리 깨끗함 (clean)")
  if sub == "check":
    rc_b, br = _run_cmd(["git", "-C", repo, "rev-parse", "--abbrev-ref", "HEAD"], timeout=5.0)
    if rc_b != 0:
      return rc_b, br
    branch = br.strip()
    rc_f, out_f = _run_cmd(["git", "-C", repo, "fetch", "--no-tags", "origin", branch], timeout=30.0)
    if rc_f != 0:
      return rc_f, out_f
    _, cnt = _run_cmd(["git", "-C", repo, "rev-list", "--count", f"HEAD..origin/{branch}"], timeout=5.0)
    return 0, f"[git check] 브랜치 {branch} · 대기 업데이트 {cnt.strip() or '0'}건"
  if sub == "pull":
    rc_b, br = _run_cmd(["git", "-C", repo, "rev-parse", "--abbrev-ref", "HEAD"], timeout=5.0)
    if rc_b != 0:
      return rc_b, br
    rc_p, out_p = _run_cmd(["git", "-C", repo, "pull", "--ff-only", "origin", br.strip()], timeout=45.0)
    return rc_p, f"[git pull]\n{out_p}"
  return 2, "사용법: npilot git [status | check | pull]"


def _cmd_restart(args: list[str], _ctx: dict[str, Any]) -> tuple[int, str]:
  sub = (args[0].lower() if args else "")
  if sub == "web":
    rc, out = _run_cmd(["pkill", "-f", "openpilot.selfdrive.controls.neokii.ntune_web"], timeout=5.0)
    if rc in (0, 1):
      return 0, "[restart] ntune_web 재시작을 요청했습니다 (manager가 약 1~2초 내 자동 복구)."
    return rc, out
  return 2, "사용법: npilot restart web"


_COMMANDS: dict[str, dict[str, Any]] = {
  "help": {
    "name": "help",
    "usage": "npilot help",
    "summary": "사용 가능한 모든 CLI 명령 목록 보기",
    "onroad_safe": True,
    "handler": _cmd_help,
  },
  "status": {
    "name": "status",
    "usage": "npilot status",
    "summary": "시스템·디스크·Git·프로세스·Panda·배터리 요약",
    "onroad_safe": True,
    "handler": _cmd_status,
  },
  "disk": {
    "name": "disk",
    "usage": "npilot disk [clean [--keep 40]]",
    "summary": "/data 항목별 용량 분석 및 안전 정리",
    "onroad_safe": True,
    "handler": _cmd_disk,
  },
  "obd": {
    "name": "obd",
    "usage": "npilot obd [status|poll|scan|logs]",
    "summary": "comma power v3 OBD 상태·진단·스캔·로그",
    "onroad_safe": True,
    "handler": _cmd_obd,
  },
  "logs": {
    "name": "logs",
    "usage": "npilot logs [--errors] [--lines 40]",
    "summary": "최신 swaglog 조회 (KST 시각)",
    "onroad_safe": True,
    "handler": _cmd_logs,
  },
  "git": {
    "name": "git",
    "usage": "npilot git [status|check|pull]",
    "summary": "Git 상태 확인 · 업데이트 체크 · 풀",
    "onroad_safe": True,
    "handler": _cmd_git,
  },
  "restart": {
    "name": "restart",
    "usage": "npilot restart web",
    "summary": "ntune_web 웹 서버 안전 재시작",
    "onroad_safe": True,
    "handler": _cmd_restart,
  },
}


def get_command_catalog() -> list[dict[str, Any]]:
  return [
    {
      "name": meta["name"],
      "usage": meta["usage"],
      "summary": meta["summary"],
      "onroad_safe": bool(meta["onroad_safe"]),
    }
    for meta in _COMMANDS.values()
  ]


def run_registered_command(
  cmd_name: str,
  args: list[str] | None = None,
  *,
  is_onroad: bool = False,
  data_root: str = "/data",
) -> dict[str, Any]:
  name = str(cmd_name or "help").strip().lower()
  arg_list = [str(a) for a in (args or [])]
  meta = _COMMANDS.get(name)
  if meta is None:
    return {
      "ok": False,
      "returncode": 2,
      "command": f"npilot {name}".strip(),
      "output": f"[npilot] 알 수 없는 명령: {name}\n'npilot help' 로 사용 가능한 명령을 확인하세요.",
      "blocked_onroad": False,
    }
  if is_onroad and not meta["onroad_safe"]:
    return {
      "ok": False,
      "returncode": 1,
      "command": f"npilot {name}",
      "output": f"[npilot] 주행 중(Onroad)에는 '{name}' 명령을 실행할 수 없습니다.",
      "blocked_onroad": True,
    }
  ctx = {"data_root": data_root, "is_onroad": bool(is_onroad)}
  try:
    rc, output = meta["handler"](arg_list, ctx)
  except Exception as exc:
    rc, output = 1, f"[npilot] {name} 실행 오류: {exc}"
  full_cmd = " ".join(["npilot", name, *arg_list])
  return {
    "ok": rc == 0,
    "returncode": int(rc),
    "command": full_cmd,
    "output": str(output or ""),
    "blocked_onroad": False,
  }


def main(argv: list[str] | None = None) -> int:
  parts = list(sys.argv[1:] if argv is None else argv)
  if not parts:
    parts = ["help"]
  is_onroad = False
  try:
    from openpilot.common.params import Params
    is_onroad = bool(Params().get_bool("IsOnroad"))
  except Exception:
    pass
  res = run_registered_command(parts[0], parts[1:], is_onroad=is_onroad)
  if res["output"]:
    print(res["output"])
  return int(res["returncode"])


if __name__ == "__main__":
  raise SystemExit(main())
