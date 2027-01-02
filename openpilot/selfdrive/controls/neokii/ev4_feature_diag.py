"""Thread-safe, non-blocking JSONL diagnostic flight recorder for EV4 kovapilot-ported features.

Writes daily-rotated JSONL files to `/data/media/0/ev4_feature_diag/diag_YYYYMMDD.jsonl`
(overridable via `EV4_FEATURE_DIAG_DIR` for tests). Keeps at most 14 days / 200 MB total.
All I/O errors are silently swallowed so 100 Hz control loops can never crash or stall.
"""
from __future__ import annotations

import datetime
import json
import os
import threading
import time
from typing import Any

DEFAULT_DIAG_DIR = "/data/media/0/ev4_feature_diag"
MAX_DAYS = 14
MAX_TOTAL_BYTES = 200 * 1024 * 1024
PRUNE_INTERVAL_S = 600.0

VALID_CATEGORIES = frozenset({
  "front_green",
  "long_enh",
  "section_avg",
  "desire_turn",
  "safety_guard",
  "navi",
  "system",
})

_lock = threading.Lock()
_last_emit: dict[tuple[str, str], float] = {}
_last_prune_mono = time.monotonic()
_pruning = False
_ensured_dir: str | None = None


def get_diag_dir() -> str:
  env_dir = os.environ.get("EV4_FEATURE_DIAG_DIR")
  return env_dir.strip() if env_dir and env_dir.strip() else DEFAULT_DIAG_DIR


def _sanitize_value(val: Any) -> Any:
  if val is None or isinstance(val, (bool, int, str)):
    return val
  if isinstance(val, float):
    if val != val or val in (float("inf"), float("-inf")):
      return None
    return round(val, 4)
  if isinstance(val, (list, tuple)):
    return [_sanitize_value(v) for v in val[:32]]
  if isinstance(val, dict):
    out: dict[str, Any] = {}
    for k, v in list(val.items())[:32]:
      out[str(k)] = _sanitize_value(v)
    return out
  return str(val)[:160]


def _prune_old_logs(diag_dir: str, now_wall: float, active_path: str | None = None) -> None:
  global _pruning
  try:
    entries: list[tuple[float, int, str]] = []
    for name in os.listdir(diag_dir):
      if not (name.startswith("diag_") and name.endswith(".jsonl")):
        continue
      path = os.path.join(diag_dir, name)
      try:
        st = os.stat(path)
      except OSError:
        continue
      entries.append((st.st_mtime, st.st_size, path))

    cutoff = now_wall - (MAX_DAYS * 86400.0)
    entries.sort(key=lambda x: x[0])  # oldest first
    kept: list[tuple[float, int, str]] = []
    for mtime, size, path in entries:
      if mtime < cutoff and path != active_path:
        try:
          os.remove(path)
        except OSError:
          pass
      else:
        kept.append((mtime, size, path))

    total = sum(e[1] for e in kept)
    while len(kept) > 1 and total > MAX_TOTAL_BYTES:
      _, size, path = kept.pop(0)
      if path == active_path:
        continue
      try:
        os.remove(path)
        total -= size
      except FileNotFoundError:
        total -= size
        continue
      except OSError:
        break
  except Exception:
    pass
  finally:
    with _lock:
      _pruning = False


def log_feature_event(
  category: str,
  event: str,
  *,
  throttle_key: str | None = None,
  min_interval_s: float = 0.0,
  **fields: Any,
) -> bool:
  """Append one JSONL record. Returns True if written, False if throttled or failed."""
  global _last_prune_mono, _ensured_dir, _pruning
  try:
    cat = str(category)
    ev = str(event)
    now_mono = time.monotonic()
    tkey = (cat, throttle_key if throttle_key is not None else ev)

    # Check throttle BEFORE sanitizing/serializing JSON (keeps 100 Hz loops cheap)
    with _lock:
      if min_interval_s > 0.0:
        prev = _last_emit.get(tkey, -1e18)
        if (now_mono - prev) < min_interval_s:
          return False
      _last_emit[tkey] = now_mono
      if len(_last_emit) > 1024:
        _last_emit.clear()
        _last_emit[tkey] = now_mono

    now_wall = time.time()
    diag_dir = get_diag_dir()
    day_str = datetime.datetime.fromtimestamp(now_wall).strftime("%Y%m%d")
    log_path = os.path.join(diag_dir, f"diag_{day_str}.jsonl")

    record: dict[str, Any] = {
      "ts": round(now_wall, 3),
      "mono": round(now_mono, 3),
      "cat": cat,
      "ev": ev,
    }
    if fields:
      for k, v in fields.items():
        record[str(k)] = _sanitize_value(v)

    line = json.dumps(record, separators=(",", ":"), ensure_ascii=False) + "\n"
    spawn_prune = False

    with _lock:
      if _ensured_dir != diag_dir:
        os.makedirs(diag_dir, exist_ok=True)
        _ensured_dir = diag_dir

      try:
        with open(log_path, "a", encoding="utf-8") as f:
          f.write(line)
      except FileNotFoundError:
        _ensured_dir = None
        os.makedirs(diag_dir, exist_ok=True)
        _ensured_dir = diag_dir
        with open(log_path, "a", encoding="utf-8") as f:
          f.write(line)
      except OSError:
        _ensured_dir = None
        return False

      if (not _pruning) and (now_mono - _last_prune_mono) >= PRUNE_INTERVAL_S:
        _last_prune_mono = now_mono
        _pruning = True
        spawn_prune = True

    if spawn_prune:
      try:
        threading.Thread(
          target=_prune_old_logs,
          args=(diag_dir, now_wall, log_path),
          name="ev4-diag-prune",
          daemon=True,
        ).start()
      except Exception:
        with _lock:
          _pruning = False
    return True
  except Exception:
    return False
