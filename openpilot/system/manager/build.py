#!/usr/bin/env python3
import sys
import os
import stat
import subprocess
from pathlib import Path

# NOTE: Do NOT import anything here that needs be built (e.g. params)
from openpilot.common.basedir import BASEDIR
from openpilot.common.npilot_error_log import write_snapshot
from openpilot.common.scons_cache_lock import acquire_cache_lock
from openpilot.common.spinner import Spinner
from openpilot.common.text_window import TextWindow
from openpilot.common.hardware import HARDWARE, AGNOS

SCONS_CACHE_DIR = Path('/data/scons_cache')
MAX_CACHE_SIZE = 2 * 1024 * 1024 * 1024
LFS_POINTER_PREFIX = b"version https://git-lfs.github.com/spec/v1\n"


def has_unmaterialized_lfs_models(root: Path) -> bool:
  """Return True if any required on-device ONNX model under models/ is still a Git LFS pointer text file.

  Note: Chestnut big_*_tinygrad.safetensors files are intentionally LFS pointers in dev checkouts
  and gated via helpers.chestnut_compiled(), so only .onnx models are required for on-device builds.
  """
  models_dir = root / "openpilot" / "selfdrive" / "modeld" / "models"
  if not models_dir.is_dir():
    return False
  for path in models_dir.iterdir():
    if path.suffix != ".onnx" or not path.is_file():
      continue
    try:
      if path.stat().st_size <= 1024 and path.read_bytes().startswith(LFS_POINTER_PREFIX):
        return True
    except OSError:
      continue
  return False


def ensure_lfs_models_materialized(root: Path) -> bool:
  """Automatically materialize Git LFS model pointers via built-in ./lfs.py before scons compiles ONNX."""
  if not has_unmaterialized_lfs_models(root):
    return True
  lfs_py = root / "lfs.py"
  if not lfs_py.is_file():
    return False
  print("Detected unmaterialized Git LFS model pointer(s); running ./lfs.py pull ...")
  try:
    res = subprocess.run([sys.executable, str(lfs_py), "pull", "--exclude", ""], cwd=str(root), check=False)
    return res.returncode == 0 and not has_unmaterialized_lfs_models(root)
  except OSError as exc:
    print(f"LFS pull recovery failed: {exc}")
    return False


def remove_empty_build_outputs(root: Path, cache_dir: Path) -> int:
  """Remove zero-byte .o/.os/.a outputs left behind by mid-build power cuts on comma four."""
  removed = 0
  try:
    with acquire_cache_lock(cache_dir):
      for directory, dirs, files in os.walk(root):
        dirs[:] = [d for d in dirs if d != ".git"]
        for name in files:
          path = Path(directory) / name
          if path.suffix not in {".o", ".os", ".a"}:
            continue
          info = path.lstat()
          if stat.S_ISREG(info.st_mode) and info.st_size == 0:
            path.unlink()
            removed += 1
            print(f"Removed empty build output: {path.relative_to(root)}")
  except (OSError, RuntimeError) as exc:
    print(f"Empty build output recovery stopped: {exc}")
  return removed


def prunable_cache_files(cache_dir: Path) -> list[Path]:
  if not cache_dir.is_dir():
    return []
  return [f for d in cache_dir.iterdir() if d.is_dir() and len(d.name) == 2 for f in d.iterdir() if f.is_file()]


def prune_cache(cache_dir: Path, max_bytes: int = MAX_CACHE_SIZE) -> None:
  try:
    guard = acquire_cache_lock(cache_dir)
  except (OSError, RuntimeError):
    return
  with guard:
    cache_files = prunable_cache_files(cache_dir)
    cache_files.sort(key=lambda f: f.stat().st_mtime)
    cache_size = sum(f.stat().st_size for f in cache_files)
    for f in cache_files:
      if cache_size < max_bytes:
        break
      cache_size -= f.stat().st_size
      f.unlink()


def build() -> None:
  spinner = Spinner()
  spinner.update_progress(0, 100)

  HARDWARE.set_power_save(False)
  if AGNOS:
    os.sched_setaffinity(0, range(8))  # ensure we can use the isolcpus cores

  ensure_lfs_models_materialized(Path(BASEDIR))

  # building with all cores can result in using too much memory, so retry serially
  compile_output: list[bytes] = []
  attempts: list[list[str]] = [[], ["-j4"], ["-j1"]]
  repaired_empty = False
  idx = 0
  scons = None
  while idx < len(attempts):
    parallelism = attempts[idx]
    idx += 1
    compile_output.clear()
    with subprocess.Popen(["scons", *parallelism], cwd=BASEDIR, env={**os.environ, "PWD": BASEDIR}, stderr=subprocess.PIPE) as scons:
      assert scons.stderr is not None

      # Read progress from stderr and update spinner
      while scons.poll() is None:
        try:
          line = scons.stderr.readline()
          if line is None:
            continue
          line = line.rstrip()

          prefix = b'progress: '
          if line.startswith(prefix):
            progress = float(line[len(prefix):])
            spinner.update_progress(100 * min(1., progress / 100.), 100.)
          elif len(line):
            compile_output.append(line)
            print(line.decode('utf8', 'replace'))
        except Exception:
          pass

      # Drain and close the pipe before retrying or returning.
      for line in scons.stderr.read().split(b'\n'):
        line = line.rstrip()
        if len(line):
          compile_output.append(line)

    if scons.returncode == 0:
      break
    if AGNOS and HARDWARE.get_device_type() == "mici" and not repaired_empty:
      repaired_empty = True
      if remove_empty_build_outputs(Path(BASEDIR), SCONS_CACHE_DIR) > 0:
        spinner.update_progress(0, 100)
        attempts.append(["-j1", "--cache-disable"])

  os.sync()
  if scons is not None and scons.returncode == 0 and AGNOS:
    prune_cache(SCONS_CACHE_DIR)

  if scons is None or scons.returncode != 0:
    # Build failed log errors
    error_s = b"\n".join(compile_output).decode('utf8', 'replace')
    write_snapshot("build_error", error_s)

    # Show TextWindow
    spinner.close()
    if not os.getenv("CI"):
      with TextWindow("openpilot failed to build\n \n" + error_s) as t:
        t.wait_for_exit()
    sys.exit(1)

if __name__ == "__main__":
  build()
