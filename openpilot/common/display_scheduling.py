"""Low-priority display thread placement with CPU hotplug resilience.

Demotes display/HUD threads to SCHED_OTHER (nice 19 onroad) BEFORE placing them
onto big cores so UI/HUD rendering can never preempt real-time control loops
(card, controlsd, modeld, pandad), and gracefully returns to little cores 0..3
when big cores go offline during offroad power save.
"""
import ctypes
import os
import sys
import time
from pathlib import Path

LITTLE_CORES = frozenset({0, 1, 2, 3})
DISPLAY_NICE = 19

_LIBC_TRIM_INIT = False
_LIBC_MALLOC_TRIM = None


def malloc_trim_now() -> bool:
  """Release idle glibc heap arenas back to Linux when available (no-op on non-Linux)."""
  global _LIBC_TRIM_INIT, _LIBC_MALLOC_TRIM
  if sys.platform != "linux":
    return False
  if not _LIBC_TRIM_INIT:
    _LIBC_TRIM_INIT = True
    try:
      libc = ctypes.CDLL("libc.so.6")
      fn = getattr(libc, "malloc_trim", None)
      if fn is not None:
        fn.argtypes = [ctypes.c_size_t]
        fn.restype = ctypes.c_int
        _LIBC_MALLOC_TRIM = fn
    except Exception:
      _LIBC_MALLOC_TRIM = None
  if _LIBC_MALLOC_TRIM is None:
    return False
  try:
    return bool(_LIBC_MALLOC_TRIM(0))
  except Exception:
    return False


def core_online(core: int) -> bool:
  try:
    return Path(f"/sys/devices/system/cpu/cpu{core}/online").read_text().strip() == "1"
  except OSError:
    return False


def thread_ids(pid: int | str = "self") -> list[int]:
  try:
    return [int(p.name) for p in Path(f"/proc/{pid}/task").iterdir() if p.name.isdigit()]
  except OSError:
    return []


class DisplayScheduler:
  def __init__(
    self,
    onroad_core: int,
    *,
    enabled: bool,
    include_little: bool = False,
    extra_onroad_cores: tuple[int, ...] = (),
  ) -> None:
    self.core = int(onroad_core)
    self.include_little = bool(include_little)
    self.extra_onroad_cores = tuple(int(c) for c in extra_onroad_cores)
    self.enabled = bool(enabled and sys.platform == "linux")
    self.onroad: bool | None = None
    self.next_check: float = 0.0

  def update(
    self,
    onroad: bool,
    *,
    force: bool = False,
    child_pid: int | None = None,
    tids: list[int] | None = None,
  ) -> None:
    if not self.enabled:
      return
    now = time.monotonic()
    if not force and onroad == self.onroad and now < self.next_check:
      return
    self.onroad = bool(onroad)
    self.next_check = now + 0.5
    big_cores = {c for c in (self.core, *self.extra_onroad_cores) if onroad and core_online(c)}
    cores = set(big_cores) if big_cores else set(LITTLE_CORES)
    if onroad and self.include_little:
      cores |= LITTLE_CORES
    low_priority = bool(big_cores) or (onroad and self.include_little)
    nice = DISPLAY_NICE if low_priority else 0

    if tids is not None:
      workers = [int(t) for t in tids if t]
    else:
      workers = thread_ids("self")
      if child_pid is not None:
        workers.extend(thread_ids(child_pid))

    for tid in workers:
      try:
        # Always lower priority BEFORE moving onto big cores
        if os.sched_getscheduler(tid) != os.SCHED_OTHER:
          os.sched_setscheduler(tid, os.SCHED_OTHER, os.sched_param(0))
        if low_priority and os.getpriority(os.PRIO_PROCESS, tid) != nice:
          os.setpriority(os.PRIO_PROCESS, tid, nice)
        if os.sched_getaffinity(tid) != cores:
          try:
            os.sched_setaffinity(tid, cores)
          except OSError:
            os.sched_setaffinity(tid, set(LITTLE_CORES))
        if not low_priority and os.getpriority(os.PRIO_PROCESS, tid) != nice:
          try:
            os.setpriority(os.PRIO_PROCESS, tid, nice)
          except PermissionError:
            pass
      except (ProcessLookupError, PermissionError, OSError):
        pass
