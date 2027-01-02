"""SIGUSR2-masked SubMaster wrapper for polling (`update(0)`) background consumers.

msgq sends tkill(tid, SIGUSR2) to the thread that registered each subscriber socket
on every published message. Polling threads calling `update(0)` suffer hundreds of
spurious signal wakeups per second. Running those SubMaster instances on a single
parked daemon thread with SIGUSR2 blocked lets the kernel coalesce pending signals
with zero behavioral change.

Falls back transparently to a regular SubMaster on Windows / environments without SIGUSR2.
"""
from __future__ import annotations

import queue
import signal
import threading
from typing import Any, Callable

_HAS_QUIET_SIGNALS = hasattr(signal, "SIGUSR2") and hasattr(signal, "pthread_sigmask")

_worker_lock = threading.Lock()
_worker_thread: threading.Thread | None = None
_worker_queue: "queue.Queue[tuple[Callable[[], Any], threading.Event, list[Any]]]" = queue.Queue()


def _quiet_worker_loop() -> None:
  try:
    signal.pthread_sigmask(signal.SIG_BLOCK, {signal.SIGUSR2})
  except Exception:
    pass
  while True:
    fn, done, result = _worker_queue.get()
    try:
      result.append((True, fn()))
    except BaseException as exc:
      result.append((False, exc))
    finally:
      done.set()


def _ensure_worker() -> None:
  global _worker_thread
  if _worker_thread is not None and _worker_thread.is_alive():
    return
  with _worker_lock:
    if _worker_thread is not None and _worker_thread.is_alive():
      return
    t = threading.Thread(target=_quiet_worker_loop, name="ev4-quiet-sub", daemon=True)
    t.start()
    _worker_thread = t


def _run_on_quiet_thread(fn: Callable[[], Any]) -> Any:
  if not _HAS_QUIET_SIGNALS or threading.current_thread() is _worker_thread:
    return fn()
  _ensure_worker()
  done = threading.Event()
  result: list[Any] = []
  _worker_queue.put((fn, done, result))
  done.wait()
  ok, val = result[0]
  if ok:
    return val
  raise val


class QuietSubMaster:
  """Drop-in proxy around `messaging.SubMaster` for non-blocking `update(0)` callers."""

  def __init__(self, messaging_mod: Any, services: Any, **kwargs: Any):
    self._sm = _run_on_quiet_thread(lambda: messaging_mod.SubMaster(services, **kwargs))

  def update(self, timeout: int | None = 0) -> None:
    if timeout not in (0, None):
      raise ValueError("QuietSubMaster only supports non-blocking update(0)")
    _run_on_quiet_thread(lambda: self._sm.update(0))

  def update_msgs(self, cur_time: float, msgs: Any) -> None:
    self._sm.update_msgs(cur_time, msgs)

  def __getitem__(self, s: str) -> Any:
    return self._sm[s]

  def __getattr__(self, name: str) -> Any:
    return getattr(self._sm, name)


def make_quiet_submaster(messaging_mod: Any, services: Any, **kwargs: Any) -> Any:
  """Create a SIGUSR2-quiet SubMaster when supported, else a plain SubMaster."""
  if not _HAS_QUIET_SIGNALS:
    return messaging_mod.SubMaster(services, **kwargs)
  try:
    return QuietSubMaster(messaging_mod, services, **kwargs)
  except Exception:
    return messaging_mod.SubMaster(services, **kwargs)
