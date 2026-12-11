import datetime
import json
import os
import time
from pathlib import Path

try:
  from openpilot.common.hardware.hw import Paths
except Exception:
  Paths = None

ERROR_LOG_MAX_BYTES = 5 * 1024 * 1024
DIAG_LOG_MAX_BYTES = 2 * 1024 * 1024
CITS_LOG_MAX_BYTES = 2 * 1024 * 1024
DEFAULT_KEEP_FILES = 14

# Benign repetitive noise signatures throttled to once per hour
_NOISE_PATTERNS: tuple[tuple[str, str], ...] = (
  ("pigeond", "Received NACK from ublox"),
  ("pigeond", "Error storing almanac"),
)
_NOISE_COOLDOWN_S = 3600.0
_DUP_COOLDOWN_S = 60.0
_err_dedup_state: dict[tuple[str, str, str], list] = {}  # key -> [last_logged_mono, suppressed_count]


def get_error_log_dir() -> Path:
  """Return persistent directory for nPilot error and car diagnostic logs."""
  override = os.environ.get("NPILOT_ERROR_LOG_DIR")
  if override:
    return Path(override)

  media_root = Path("/data/media/0")
  if media_root.exists():
    return media_root / "npilot_errors"

  if Paths is not None:
    try:
      return Path(Paths.log_root()).parent / "npilot_errors"
    except Exception:
      pass

  return Path.home() / ".comma" / "media" / "0" / "npilot_errors"


def _prune_old_files(err_dir: Path, pattern: str, keep: int) -> None:
  if keep <= 0:
    return
  files = sorted(
    (p for p in err_dir.glob(pattern) if p.is_file()),
    key=lambda p: (p.stat().st_mtime_ns, p.name),
    reverse=True,
  )
  for old in files[keep:]:
    try:
      old.unlink()
    except OSError:
      pass


def _append_bounded(path: Path, text: str, max_bytes: int, pattern: str, keep: int) -> None:
  path.parent.mkdir(parents=True, exist_ok=True)
  is_new = not path.exists()
  if not is_new and path.stat().st_size >= max_bytes:
    return
  with open(path, "a", encoding="utf-8", errors="replace") as f:
    f.write(text)
    if not text.endswith("\n"):
      f.write("\n")
  if is_new:
    _prune_old_files(path.parent, pattern, keep)


def append_error_record(raw_record: str, max_bytes: int = ERROR_LOG_MAX_BYTES) -> None:
  """Persist ERROR/CRITICAL swaglog records and tracebacks to daily error logs."""
  try:
    now = datetime.datetime.now()
    ts = now.strftime("%Y-%m-%d %H:%M:%S")
    date_tag = now.strftime("%Y%m%d")

    formatted = raw_record.strip()
    try:
      rec = json.loads(raw_record)
      if isinstance(rec, dict):
        ctx = rec.get("ctx") if isinstance(rec.get("ctx"), dict) else {}
        daemon = ctx.get("daemon") or rec.get("name") or "unknown"
        level = rec.get("level") or "ERROR"
        fn = rec.get("filename") or ""
        lineno = rec.get("lineno") or ""
        loc = f"{fn}:{lineno}" if fn else ""
        msg = rec.get("msg")
        if msg is None:
          msg = rec.get("msg$s")
        if msg is None:
          extra = {k: v for k, v in rec.items() if k not in ("ctx", "created", "level", "levelnum", "name", "filename", "lineno", "funcName", "exc_info")}
          msg = json.dumps(extra, ensure_ascii=False)
        elif not isinstance(msg, str):
          msg = json.dumps(msg, ensure_ascii=False)

        header = f"[{ts}] [{level}] [{daemon}]"
        if loc:
          header += f" {loc}"
        dedup_key = (str(daemon), str(loc), str(msg)[:160])
        now_m = time.monotonic()
        is_noise = any(d_pat == str(daemon) and m_pat in str(msg) for d_pat, m_pat in _NOISE_PATTERNS)
        cooldown_s = _NOISE_COOLDOWN_S if is_noise else _DUP_COOLDOWN_S
        prev_rec = _err_dedup_state.get(dedup_key)
        suppressed_note = ""
        if prev_rec is not None:
          if (now_m - float(prev_rec[0])) < cooldown_s:
            prev_rec[1] = int(prev_rec[1]) + 1
            return
          if int(prev_rec[1]) > 0:
            suppressed_note = f" (suppressed {int(prev_rec[1])} repeats)"
        if len(_err_dedup_state) > 256:
          _err_dedup_state.clear()
        _err_dedup_state[dedup_key] = [now_m, 0]

        lines = [f"{header} - {msg}{suppressed_note}"]
        exc = rec.get("exc_info")
        if exc:
          lines.append(str(exc).rstrip())
        formatted = "\n".join(lines)
    except Exception:
      formatted = f"[{ts}] [RAW] {formatted}"

    err_dir = get_error_log_dir()
    _append_bounded(err_dir / f"error_{date_tag}.log", formatted, max_bytes, "error_*.log", DEFAULT_KEEP_FILES)
  except Exception:
    pass


def append_diag_line(tag: str, text: str, max_bytes: int = DIAG_LOG_MAX_BYTES) -> None:
  """Persist car recognition, panda fault, and daemon crash diagnostics."""
  try:
    now = datetime.datetime.now()
    ts = now.strftime("%Y-%m-%d %H:%M:%S")
    date_tag = now.strftime("%Y%m%d")
    line = f"[{ts}] [{tag}] {text}"
    err_dir = get_error_log_dir()
    _append_bounded(err_dir / f"car_diag_{date_tag}.log", line, max_bytes, "car_diag_*.log", DEFAULT_KEEP_FILES)
  except Exception:
    pass


def append_cits_diag_record(record: dict, max_bytes: int = CITS_LOG_MAX_BYTES) -> None:
  """Persist C-ITS real-time traffic-light reception and stop-line control diagnostics as daily JSONL."""
  try:
    now = datetime.datetime.now()
    date_tag = now.strftime("%Y%m%d")
    payload = dict(record)
    payload.setdefault("ts", now.strftime("%Y-%m-%d %H:%M:%S.%f")[:-3])
    line = json.dumps(payload, ensure_ascii=False, separators=(",", ":"))
    err_dir = get_error_log_dir()
    _append_bounded(err_dir / f"cits_diag_{date_tag}.jsonl", line, max_bytes, "cits_diag_*.jsonl", DEFAULT_KEEP_FILES)
  except Exception:
    pass


def write_snapshot(prefix: str, content: str, keep: int = 10) -> None:
  """Write a timestamped snapshot file such as a scons build failure log."""
  try:
    err_dir = get_error_log_dir()
    err_dir.mkdir(parents=True, exist_ok=True)
    ts_tag = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    snap = err_dir / f"{prefix}_{ts_tag}.log"
    snap.write_text(content, encoding="utf-8", errors="replace")
    _prune_old_files(err_dir, f"{prefix}_*.log", keep)
  except Exception:
    pass
