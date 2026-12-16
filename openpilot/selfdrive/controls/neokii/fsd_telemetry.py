"""FSD v3 Lane-Change & Smart Overtake Event Telemetry Logger & KPI Summary CLI.

Append-only JSONL telemetry written strictly on maneuver state transitions (start, complete,
abort, manual-return handover) with automatic 2 MB file rotation so per-tick overhead is zero.
"""
from __future__ import annotations

from collections import Counter
import json
import os
import sys
import time
from typing import Any

DEFAULT_TELEMETRY_PATH = "/data/npilot_logs/fsd_lc_events.jsonl"
MAX_TELEMETRY_BYTES = 2 * 1024 * 1024  # 2 MB rotation cap


class FsdTelemetryLogger:
  def __init__(self, path: str = DEFAULT_TELEMETRY_PATH, max_bytes: int = MAX_TELEMETRY_BYTES) -> None:
    self.path = str(path)
    self.max_bytes = max(4096, int(max_bytes))

  def _rotate_if_needed(self) -> None:
    try:
      if os.path.isfile(self.path) and os.path.getsize(self.path) >= self.max_bytes:
        bak = self.path + ".1"
        try:
          if os.path.isfile(bak):
            os.remove(bak)
        except Exception:
          pass
        os.replace(self.path, bak)
    except Exception:
      pass

  def log_event(
    self,
    event: str,
    *,
    action: str = "none",
    side: str = "none",
    source: str = "auto",
    v_kph: float = 0.0,
    duration_s: float = 0.0,
    reason: str = "",
    profile: int = 1,
    retry_count: int = 0,
    gap_seek_mode: str = "none",
    pass_through: bool = False,
    wall_ts: float | None = None,
  ) -> bool:
    rec = {
      "ts": round(time.time() if wall_ts is None else float(wall_ts), 3),
      "event": str(event),
      "action": str(action),
      "side": str(side),
      "source": str(source),
      "v_kph": round(float(v_kph), 1),
      "duration_s": round(max(0.0, float(duration_s)), 2),
      "reason": str(reason),
      "profile": int(profile),
      "retry_count": int(retry_count),
      "gap_seek_mode": str(gap_seek_mode),
      "pass_through": bool(pass_through),
    }
    try:
      parent = os.path.dirname(self.path)
      if parent:
        os.makedirs(parent, exist_ok=True)
      self._rotate_if_needed()
      with open(self.path, "a", encoding="utf-8") as f:
        f.write(json.dumps(rec, ensure_ascii=False, separators=(",", ":")) + "\n")
      return True
    except Exception:
      return False


_DEFAULT_LOGGER = FsdTelemetryLogger()


def log_fsd_lc_event(event: str, **kwargs: Any) -> bool:
  return _DEFAULT_LOGGER.log_event(event, **kwargs)


def summarize_telemetry(path: str = DEFAULT_TELEMETRY_PATH) -> dict[str, Any]:
  events: list[dict[str, Any]] = []
  for p in (path + ".1", path):
    if not os.path.isfile(p):
      continue
    try:
      with open(p, "r", encoding="utf-8") as f:
        for line in f:
          line = line.strip()
          if not line:
            continue
          try:
            obj = json.loads(line)
            if isinstance(obj, dict):
              events.append(obj)
          except Exception:
            continue
    except Exception:
      continue

  starts = 0
  completions = 0
  aborts = 0
  right_return_aborts = 0
  manual_handovers = 0
  durations: list[float] = []
  by_action: Counter[str] = Counter()
  abort_reasons: Counter[str] = Counter()

  for ev in events:
    etype = str(ev.get("event") or "")
    act = str(ev.get("action") or "none")
    if etype == "lc_start":
      starts += 1
      by_action[act] += 1
    elif etype == "lc_complete":
      completions += 1
      d = float(ev.get("duration_s", 0.0) or 0.0)
      if d > 0.0:
        durations.append(d)
    elif etype == "lc_abort":
      aborts += 1
      if act == "overtake_return_right":
        right_return_aborts += 1
      r = str(ev.get("reason") or "unknown")
      abort_reasons[r] += 1
    elif etype == "manual_return_handover":
      manual_handovers += 1

  denom = completions + aborts
  comp_rate = round((100.0 * completions / denom), 1) if denom > 0 else 100.0
  avg_dur = round(sum(durations) / len(durations), 2) if durations else 0.0
  return {
    "total_events": len(events),
    "starts": starts,
    "completions": completions,
    "aborts": aborts,
    "completion_rate_pct": comp_rate,
    "right_return_aborts": right_return_aborts,
    "manual_handovers": manual_handovers,
    "avg_duration_s": avg_dur,
    "by_action": dict(by_action),
    "abort_reasons": dict(abort_reasons),
  }


def main(argv: list[str] | None = None) -> int:
  args = list(sys.argv[1:] if argv is None else argv)
  path = DEFAULT_TELEMETRY_PATH
  for i, a in enumerate(args):
    if a == "--path" and i + 1 < len(args):
      path = args[i + 1]
  rep = summarize_telemetry(path)
  print(json.dumps(rep, ensure_ascii=False, indent=2))
  return 0


if __name__ == "__main__":
  raise SystemExit(main())
