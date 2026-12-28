#!/usr/bin/env python3
import os
import shutil
import sys
import threading
import time
from openpilot.common.hardware.hw import Paths
from openpilot.common.realtime import set_core_affinity
from openpilot.common.swaglog import cloudlog
from openpilot.system.loggerd.config import get_available_bytes, get_available_percent
from openpilot.system.loggerd.uploader import listdir_by_creation
from openpilot.system.loggerd.xattr_cache import getxattr

MIN_BYTES = 5 * 1024 * 1024 * 1024
MIN_PERCENT = 20
LARGE_UNLINK_BYTES = 1 * 1024 * 1024
LARGE_UNLINK_YIELD_S = 0.15

DELETE_LAST = ['boot', 'crash']

PRESERVE_ATTR_NAME = 'user.preserve'
PRESERVE_ATTR_VALUE = b'1'
PRESERVE_COUNT = 5


def has_preserve_xattr(d: str) -> bool:
  return getxattr(os.path.join(Paths.log_root(), d), PRESERVE_ATTR_NAME) == PRESERVE_ATTR_VALUE


def get_preserved_segments(dirs_by_creation: list[str]) -> set[str]:
  # skip deleting most recent N preserved segments (and their prior segment)
  preserved = set()
  for n, d in enumerate(filter(has_preserve_xattr, reversed(dirs_by_creation))):
    if n == PRESERVE_COUNT:
      break
    date_str, _, seg_str = d.rpartition("--")

    # ignore non-segment directories
    if not date_str:
      continue
    try:
      seg_num = int(seg_str)
    except ValueError:
      continue

    # preserve segment and two prior
    for _seg_num in range(max(0, seg_num - 2), seg_num + 1):
      preserved.add(f"{date_str}--{_seg_num}")

  return preserved


def _gentle_rmtree(delete_path: str, exit_event: threading.Event | None = None) -> None:
  """Delete a segment directory pacing large unlinks so ext4 mount -o discard doesn't stall UFS/loggerd."""
  for root, dirs, files in os.walk(delete_path, topdown=False):
    for fn in files:
      fp = os.path.join(root, fn)
      sz = 0
      try:
        sz = os.path.getsize(fp)
      except OSError:
        pass
      try:
        os.unlink(fp)
      except FileNotFoundError:
        continue
      if sz >= LARGE_UNLINK_BYTES:
        if exit_event is not None:
          exit_event.wait(LARGE_UNLINK_YIELD_S)
        else:
          time.sleep(LARGE_UNLINK_YIELD_S)
    for dn in dirs:
      try:
        os.rmdir(os.path.join(root, dn))
      except FileNotFoundError:
        pass
  try:
    os.rmdir(delete_path)
  except FileNotFoundError:
    pass
  except OSError:
    shutil.rmtree(delete_path, ignore_errors=True)


def deleter_step(exit_event: threading.Event | None = None) -> tuple[bool, str | None]:
  out_of_bytes = get_available_bytes(default=MIN_BYTES + 1) < MIN_BYTES
  out_of_percent = get_available_percent(default=MIN_PERCENT + 1) < MIN_PERCENT
  out_of_space = out_of_percent or out_of_bytes
  if not out_of_space:
    return False, None

  dirs = listdir_by_creation(Paths.log_root())
  preserved_dirs = get_preserved_segments(dirs)

  # remove the earliest directory we can
  for delete_dir in sorted(dirs, key=lambda d: (d in DELETE_LAST, d in preserved_dirs)):
    delete_path = os.path.join(Paths.log_root(), delete_dir)

    try:
      if any(name.endswith(".lock") for name in os.listdir(delete_path)):
        continue
    except FileNotFoundError:
      continue

    try:
      cloudlog.info(f"deleting {delete_path}")
      _gentle_rmtree(delete_path, exit_event=exit_event)
      return True, delete_path
    except OSError:
      cloudlog.exception(f"issue deleting {delete_path}")
  return True, None


def deleter_thread(exit_event: threading.Event):
  while not exit_event.is_set():
    out_of_space, _ = deleter_step(exit_event=exit_event)
    exit_event.wait(.5 if out_of_space else 30)


def main():
  if sys.platform == "linux":
    try:
      set_core_affinity([0, 2])
      os.nice(19)
    except Exception:
      pass
  deleter_thread(threading.Event())


if __name__ == "__main__":
  main()
