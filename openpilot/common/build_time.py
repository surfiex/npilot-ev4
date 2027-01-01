"""Offline clock floor for device startup, before any native build imports."""
from datetime import UTC, datetime
import os
from pathlib import Path
import subprocess
import tempfile
import time


# Keep the offline floor outside both Git and the restorable Params store.
LAST_SYNC = Path("/data/community/last_synced_epoch")
NETWORK_SYNC = Path("/run/systemd/timesync/synchronized")
AGNOS21_TIMESYNC_SUPERVISE = Path("/run/service/timesync/supervise")
AGNOS21_TIMESYNC_CGROUP_PROCS = Path("/sys/fs/cgroup/background/timesync/cgroup.procs")
_AGNOS21_CONFIRMED_MTIME_NS: int = 0


def network_sync_marker_ns() -> int:
  """Return monotonic-boot NTP sync marker mtime_ns on systemd (AGNOS<=20) or runit (AGNOS 21+), else 0."""
  global _AGNOS21_CONFIRMED_MTIME_NS
  try:
    return NETWORK_SYNC.stat().st_mtime_ns
  except OSError:
    pass
  try:
    mt_ns = AGNOS21_TIMESYNC_SUPERVISE.stat().st_mtime_ns
    if not (1767225600_000_000_000 <= mt_ns < 2051222400_000_000_000):
      return 0
    # Require >=2s settle after supervise mtime update so a 1s runsv crash-restart gap never false-triggers.
    if (time.time() - mt_ns / 1e9) < 2.0:  # noqa: TID251
      return 0
    try:
      # AGNOS 21 services.sh places timesync.py in this cgroup and calls `sv down timesync` only on CODE==0.
      if AGNOS21_TIMESYNC_CGROUP_PROCS.read_bytes().strip():
        return 0
      _AGNOS21_CONFIRMED_MTIME_NS = mt_ns
      return mt_ns
    except OSError:
      pass
    if _AGNOS21_CONFIRMED_MTIME_NS == mt_ns:
      return mt_ns
    for pid in os.listdir("/proc"):
      if not pid.isdigit():
        continue
      try:
        if b"timesync.py" in Path(f"/proc/{pid}/cmdline").read_bytes():
          return 0
      except OSError:
        continue
    _AGNOS21_CONFIRMED_MTIME_NS = mt_ns
    return mt_ns
  except OSError:
    return 0


def saved_epoch() -> int:
  try:
    with LAST_SYNC.open("rb") as f:
      raw = f.read(11)
    if len(raw) == 10 and raw.isdigit() and 1704067200 <= int(raw) < 2051222400:
      return int(raw)
  except OSError:
    pass
  return 0


def remember_epoch(epoch: int) -> None:
  if not (1704067200 <= int(epoch) < 2051222400):
    return
  LAST_SYNC.parent.mkdir(parents=True, exist_ok=True)
  with tempfile.TemporaryDirectory(dir=LAST_SYNC.parent) as tmp:
    value = Path(tmp) / "epoch"
    value.write_bytes(str(int(epoch)).encode())
    value.replace(LAST_SYNC)


def _utc(epoch: float) -> str:
  return datetime.fromtimestamp(epoch, UTC).isoformat()


def ensure_build_time(repo: Path) -> None:
  # Use the checked-out commit timestamp offline; never require network access.
  result = subprocess.run(['git', '-C', str(repo), 'show', '-s', '--format=%ct', 'HEAD'],
                          check=True, capture_output=True, text=True, timeout=10)
  commit_time = int(result.stdout.strip())
  if commit_time <= 0:
    raise ValueError('Invalid HEAD commit timestamp')
  commit_utc = _utc(commit_time)
  now = time.time()  # noqa: TID251
  print(f'[build-time] device={_utc(now)} HEAD={commit_utc}', flush=True)
  # An offline estimate must never override this boot's network synchronization.
  net_synced = network_sync_marker_ns() > 0
  floor = commit_time if net_synced else max(commit_time, saved_epoch())
  if now >= floor:
    print('[build-time] Clock already meets startup floor; unchanged.', flush=True)
    return

  # Recheck immediately before setting: NTP may have caught up during Git I/O.
  if time.time() >= floor or (floor > commit_time and network_sync_marker_ns() > 0):  # noqa: TID251
    print('[build-time] Clock caught up; unchanged.', flush=True)
    return
  target = floor + 1
  print(f'[build-time] Advancing clock to {_utc(target)} (offline startup floor).', flush=True)
  subprocess.run(['sudo', '-n', 'date', '-u', '-s', f'@{target}'],
                 check=True, capture_output=True, text=True, timeout=10)
  after = time.time()  # noqa: TID251
  print(f'[build-time] After correction: {_utc(after)}', flush=True)
  if after < floor and network_sync_marker_ns() == 0:
    raise RuntimeError('System clock is still older than the startup floor after correction')


def main() -> int:
  try:
    ensure_build_time(Path(__file__).resolve().parents[2])
  except (OSError, ValueError, OverflowError, RuntimeError, subprocess.SubprocessError) as exc:
    detail = getattr(exc, 'stderr', None) or str(exc)
    print(f'[build-time] Failed: {detail.strip()}', flush=True)
    return 1
  return 0


if __name__ == '__main__':
  raise SystemExit(main())
