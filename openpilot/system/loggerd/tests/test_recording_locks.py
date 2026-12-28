import os
import tempfile
import unittest
from pathlib import Path

from openpilot.system.loggerd.boot_cleanup import clear_recording_locks


class TestRecordingLocksBootCleanup(unittest.TestCase):
  def test_only_logger_markers_are_cleared(self) -> None:
    with tempfile.TemporaryDirectory() as td:
      tmp_path = Path(td)
      root = tmp_path / "realdata"
      segment = root / "0000132d--28a64d65ef--3"
      segment.mkdir(parents=True)
      shm = tmp_path / "shm"
      shm.mkdir()

      locks = ["rlog.lock", "fcamera.hevc.lock", "ecamera.hevc.lock", "dcamera.hevc.lock", "qcamera.ts.lock"]
      for name in locks:
        (segment / name).touch()
      keep = ["rlog.zst", "qlog.zst", "fcamera.hevc", "ecamera.hevc", "dcamera.hevc", "qcamera.ts", "other.lock"]
      for name in keep:
        (segment / name).write_bytes(b"keep")
      for name in ["boot", "crash", "0000132d--28a64d65ef--3.backup", "other"]:
        (root / name).mkdir()
        (root / name / "rlog.lock").touch()
      legacy = root / "2024-01-02--03-04-05--12"
      legacy.mkdir()
      (legacy / "rlog.lock").touch()

      self.assertEqual(clear_recording_locks(root, shm), 6)
      self.assertFalse((legacy / "rlog.lock").exists())
      self.assertEqual({p.name: p.read_bytes() for p in segment.iterdir()}, dict.fromkeys(keep, b"keep"))
      self.assertEqual(len(list(root.glob("*/rlog.lock"))), 4)

  def test_restart_does_not_touch_new_recordings(self) -> None:
    with tempfile.TemporaryDirectory() as td:
      tmp_path = Path(td)
      root = tmp_path / "realdata"
      segment = root / "0000132d--28a64d65ef--3"
      segment.mkdir(parents=True)
      shm = tmp_path / "shm"
      shm.mkdir()

      self.assertEqual(clear_recording_locks(root, shm), 0)
      live = segment / "rlog.lock"
      live.touch()
      os.utime(live, (1, 1))
      self.assertEqual(clear_recording_locks(root, shm), 0)
      self.assertTrue(live.exists())

      next_boot = tmp_path / "new-shm"
      next_boot.mkdir()
      self.assertEqual(clear_recording_locks(root, next_boot), 1)
      self.assertFalse(live.exists())

  def test_no_symlinks_or_special_files(self) -> None:
    if os.name != "posix":
      self.skipTest("posix filesystem only")
    with tempfile.TemporaryDirectory() as td:
      tmp_path = Path(td)
      root = tmp_path / "realdata"
      segment = root / "0000132d--28a64d65ef--3"
      segment.mkdir(parents=True)
      shm = tmp_path / "shm"
      shm.mkdir()
      outside = tmp_path / "outside"
      outside.mkdir()
      lock = outside / "rlog.lock"
      lock.touch()

      (root / "0000132d--28a64d65ef--4").symlink_to(outside, target_is_directory=True)
      (segment / "rlog.lock").symlink_to(lock)
      (segment / "ecamera.hevc.lock").mkdir()
      os.mkfifo(segment / "fcamera.hevc.lock")
      (segment / "qcamera.ts.lock").touch()

      self.assertEqual(clear_recording_locks(root, shm), 1)
      self.assertTrue(lock.exists() and (segment / "rlog.lock").is_symlink())
      self.assertTrue((segment / "ecamera.hevc.lock").is_dir() and (segment / "fcamera.hevc.lock").is_fifo())


if __name__ == "__main__":
  unittest.main()
