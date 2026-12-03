"""Process-lifetime exclusion for users and cleaners of a shared SCons cache."""
import fcntl
import os
from pathlib import Path
import stat
import sys
import time


class CacheBusyError(RuntimeError):
  pass


def guard_path(cache_dir: Path) -> Path:
  # Sibling of the cache dir so deleting/pruning cache never splits the lock inode.
  return cache_dir.with_name(cache_dir.name + '.build.lock')


def _open_guard(lock_path: Path) -> int:
  lock_path.parent.mkdir(parents=True, exist_ok=True)
  try:
    return os.open(lock_path, os.O_RDONLY | os.O_NOFOLLOW)
  except FileNotFoundError:
    os.close(os.open(lock_path, os.O_CREAT | os.O_WRONLY | os.O_NOFOLLOW, 0o666))
    return os.open(lock_path, os.O_RDONLY | os.O_NOFOLLOW)


def acquire_cache_lock(cache_dir: Path, timeout: float = 0.0):
  """Acquire exclusive flock on the cache guard file."""
  lock_path = guard_path(cache_dir)
  fd = _open_guard(lock_path)
  handle = os.fdopen(fd, 'r')
  try:
    if not stat.S_ISREG(os.fstat(handle.fileno()).st_mode):
      raise OSError(f'Cache guard is not a regular file: {lock_path}')
    deadline = time.monotonic() + timeout
    reported_wait = False
    while True:
      try:
        fcntl.flock(handle.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        return handle
      except BlockingIOError as exc:
        if time.monotonic() >= deadline:
          raise CacheBusyError(f'SCons cache is in use: {cache_dir}') from exc
        if not reported_wait:
          print(f"Waiting for another SCons build to release {cache_dir} (up to {timeout:g}s)", file=sys.stderr, flush=True)
          reported_wait = True
        time.sleep(0.2)
  except BaseException:
    handle.close()
    raise
