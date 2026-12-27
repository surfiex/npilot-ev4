"""Unit tests for npilot CLI, disk breakdown/cleanup, web terminal, SSH keys & mobile UI."""
from __future__ import annotations

import json
import os
import tempfile
import threading
import time
import unittest
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from openpilot.selfdrive.controls.neokii.npilot_cli import (
  cleanup_all_storage,
  cleanup_caches_and_logs,
  cleanup_old_realdata,
  get_command_catalog,
  get_storage_breakdown,
  run_registered_command,
)
from openpilot.selfdrive.controls.neokii.npilot_terminal import (
  WebTerminalManager,
  add_github_ssh_keys,
  clear_ssh_keys,
  get_ssh_key_status,
  set_ssh_enabled,
)


class _MemParams:
  def __init__(self) -> None:
    self._d: dict[str, object] = {}

  def get(self, key: str, return_default: bool = False):
    _ = return_default
    return self._d.get(key)

  def get_bool(self, key: str) -> bool:
    v = self._d.get(key)
    if isinstance(v, bool):
      return v
    return str(v or "").strip() in ("1", "true", "True")

  def put(self, key: str, value: object, block: bool = False) -> None:
    _ = block
    self._d[key] = value

  def put_bool(self, key: str, value: bool, block: bool = False) -> None:
    _ = block
    self._d[key] = bool(value)

  def remove(self, key: str) -> None:
    self._d.pop(key, None)


class TestNpilotDiskAndCli(unittest.TestCase):
  def _build_fake_data(self, root: str) -> None:
    # scons_cache & openpilot.comma
    sc = os.path.join(root, "scons_cache", "AA")
    os.makedirs(sc, exist_ok=True)
    with open(os.path.join(sc, "blob.bin"), "wb") as fp:
      fp.write(b"x" * 4096)

    bk = os.path.join(root, "openpilot.comma")
    os.makedirs(bk, exist_ok=True)
    with open(os.path.join(bk, "old.py"), "wb") as fp:
      fp.write(b"y" * 2048)

    # npilot_errors (5 files, keep 3 -> remove 2)
    ed = os.path.join(root, "media", "0", "npilot_errors")
    os.makedirs(ed, exist_ok=True)
    now = time.time()
    for i in range(5):
      p = os.path.join(ed, f"error_{i}.log")
      with open(p, "wb") as fp:
        fp.write(b"e" * 512)
      os.utime(p, (now - (10 - i) * 60, now - (10 - i) * 60))

    # realdata (5 segments)
    rd = os.path.join(root, "media", "0", "realdata")
    for i in range(5):
      sd = os.path.join(rd, f"000000a1--route--{i}")
      os.makedirs(sd, exist_ok=True)
      with open(os.path.join(sd, "rlog.zst"), "wb") as fp:
        fp.write(b"r" * 1024)
      os.utime(sd, (now - (10 - i) * 60, now - (10 - i) * 60))

  def test_storage_breakdown_and_cleanup(self):
    with tempfile.TemporaryDirectory() as td:
      self._build_fake_data(td)
      bd = get_storage_breakdown(td)
      ids = {it["id"] for it in bd["items"]}
      self.assertIn("realdata", ids)
      self.assertIn("scons_cache", ids)
      self.assertIn("backups", ids)
      self.assertIn("npilot_errors", ids)

      # Onroad all cleanup must skip realdata routes while cleaning caches/logs
      res_on = cleanup_all_storage(td, keep_segments=2, is_onroad=True, keep_per_group=3)
      self.assertTrue(res_on["skipped_routes_onroad"])
      self.assertEqual(res_on["removed_segments"], 0)
      self.assertGreaterEqual(res_on["removed_items"], 4)
      self.assertFalse(os.path.exists(os.path.join(td, "scons_cache")))
      self.assertFalse(os.path.exists(os.path.join(td, "openpilot.comma")))
      self.assertEqual(len(os.listdir(os.path.join(td, "media", "0", "realdata"))), 5)

      # Offroad route cleanup removes oldest segments beyond keep_segments
      res_rt = cleanup_old_realdata(td, keep_segments=2)
      self.assertEqual(res_rt["removed_segments"], 3)
      self.assertEqual(res_rt["kept_segments"], 2)
      kept = sorted(os.listdir(os.path.join(td, "media", "0", "realdata")))
      self.assertEqual(kept, ["000000a1--route--3", "000000a1--route--4"])

  def test_cli_catalog_and_dispatch(self):
    cat = get_command_catalog()
    names = {c["name"] for c in cat}
    self.assertTrue({"help", "status", "disk", "obd", "logs", "git", "restart"}.issubset(names))
    with tempfile.TemporaryDirectory() as td:
      self._build_fake_data(td)
      r_help = run_registered_command("help", [], data_root=td)
      self.assertTrue(r_help["ok"])
      self.assertIn("npilot disk", r_help["output"])

      r_disk = run_registered_command("disk", [], data_root=td)
      self.assertTrue(r_disk["ok"])
      self.assertIn("주행 영상", r_disk["output"])

      r_clean = run_registered_command("disk", ["clean", "--keep", "2"], is_onroad=True, data_root=td)
      self.assertTrue(r_clean["ok"])
      self.assertIn("주행 중", r_clean["output"])

      r_bad = run_registered_command("no_such_cmd", [], data_root=td)
      self.assertFalse(r_bad["ok"])
      self.assertEqual(r_bad["returncode"], 2)


class TestWebTerminalAndSshKeys(unittest.TestCase):
  def test_terminal_onroad_lock_and_offroad_exec(self):
    with tempfile.TemporaryDirectory() as td:
      tm = WebTerminalManager(repo_path=td, data_root=td)
      # Onroad: arbitrary shell & cd MUST be blocked with blocked_onroad=True
      r_blk = tm.exec_line("echo hi", is_onroad=True)
      self.assertFalse(r_blk["ok"])
      self.assertTrue(r_blk["blocked_onroad"])
      r_cd_blk = tm.exec_line("cd .", is_onroad=True)
      self.assertFalse(r_cd_blk["ok"])
      self.assertTrue(r_cd_blk["blocked_onroad"])

      # Onroad: allowlisted read-only npilot command MUST work
      r_np = tm.exec_line("npilot help", is_onroad=True)
      self.assertTrue(r_np["ok"])

      # Offroad: shell execution works and captures stdout
      r_sh = tm.exec_line("echo NPILOT_TERM_OK", is_onroad=False)
      self.assertTrue(r_sh["ok"])
      deadline = time.monotonic() + 3.0
      while time.monotonic() < deadline:
        st = tm.get_state(is_onroad=False)
        if not st["running"]:
          break
        time.sleep(0.05)
      joined = "\n".join(e["text"] for e in tm.get_state(is_onroad=False)["entries"])
      self.assertIn("NPILOT_TERM_OK", joined)

      st_clr = tm.clear()
      self.assertEqual(len(st_clr["entries"]), 1)

  def test_github_ssh_keys_helpers(self):
    p = _MemParams()
    with self.assertRaises(ValueError):
      add_github_ssh_keys(p, "bad user!!", fetcher=lambda _u: "")
    fake_keys = "ssh-ed25519 AAAAC3NzaC1lZDI1NTE5AAAAITESTKEYDATA1234567890 user@pc\nnot-a-key\n"
    st = add_github_ssh_keys(p, "surfiex", fetcher=lambda _u: fake_keys)
    self.assertTrue(st["ssh_enabled"])
    self.assertEqual(st["username"], "surfiex")
    self.assertEqual(st["key_count"], 1)
    self.assertEqual(len(st["keys_preview"]), 1)

    st_off = set_ssh_enabled(p, False)
    self.assertFalse(st_off["ssh_enabled"])
    st_rm = clear_ssh_keys(p)
    self.assertEqual(st_rm["key_count"], 0)
    self.assertEqual(get_ssh_key_status(p)["username"], "")


class TestWebServerNewEndpointsAndMobileUi(unittest.TestCase):
  def test_endpoints_and_html_markers(self):
    from openpilot.selfdrive.controls.neokii.ntune_web import create_server

    with tempfile.TemporaryDirectory() as td:
      conf_p = os.path.join(td, "common.json")
      p = _MemParams()
      p.put_bool("IsOffroad", False)  # onroad
      srv = create_server("127.0.0.1", 0, conf_path=conf_p, params=p, repo_path=td, start_collector=False)
      thr = threading.Thread(target=srv.serve_forever, daemon=True)
      thr.start()
      try:
        base = f"http://127.0.0.1:{srv.bind_port}"
        with urlopen(f"{base}/api/storage/breakdown", timeout=3.0) as r:
          bd = json.loads(r.read().decode("utf-8"))
        self.assertTrue(bd["ok"])
        self.assertIn("items", bd)

        with urlopen(f"{base}/api/terminal/commands", timeout=3.0) as r:
          cmds = json.loads(r.read().decode("utf-8"))
        self.assertTrue(cmds["ok"])
        self.assertTrue(any(c["name"] == "disk" for c in cmds["commands"]))

        with urlopen(f"{base}/api/terminal/state", timeout=3.0) as r:
          ts = json.loads(r.read().decode("utf-8"))
        self.assertTrue(ts["ok"])
        self.assertTrue(ts["is_onroad"])

        # Onroad arbitrary shell exec MUST return HTTP 409
        req_blk = Request(
          f"{base}/api/terminal/exec",
          data=json.dumps({"command": "echo nope"}).encode("utf-8"),
          headers={"Content-Type": "application/json"},
          method="POST",
        )
        with self.assertRaises(HTTPError) as ctx:
          urlopen(req_blk, timeout=3.0)
        self.assertEqual(ctx.exception.code, 409)

        # Allowlisted read-only command succeeds even onroad
        req_np = Request(
          f"{base}/api/terminal/command",
          data=json.dumps({"command": "help", "args": []}).encode("utf-8"),
          headers={"Content-Type": "application/json"},
          method="POST",
        )
        with urlopen(req_np, timeout=3.0) as r:
          np_res = json.loads(r.read().decode("utf-8"))
        self.assertTrue(np_res["ok"])

        with urlopen(f"{base}/api/ssh_keys", timeout=3.0) as r:
          sk = json.loads(r.read().decode("utf-8"))
        self.assertTrue(sk["ok"])

        with urlopen(f"{base}/", timeout=3.0) as r:
          html = r.read().decode("utf-8")
        for marker in (
          'id="bottom-nav"',
          'data-theme="dark"',
          'id="low-disk-banner"',
          'id="drive-sub-bar"',
          '/static/js/app.js',
        ):
          self.assertIn(marker, html)

        with urlopen(f"{base}/static/js/app.js", timeout=3.0) as r:
          app_js = r.read().decode("utf-8")
          etag = r.headers.get("ETag")
        self.assertTrue(etag)
        for marker in (
          "function renderTerminalTab(",
          "function cycleTheme(",
          "/api/storage/breakdown",
          "/api/terminal/exec",
          "/api/ssh_keys",
        ):
          self.assertIn(marker, app_js)

        # Verify ETag 304 Not Modified & gzip support on static assets
        req_304 = Request(f"{base}/static/js/app.js", headers={"If-None-Match": etag})
        with self.assertRaises(HTTPError) as ctx304:
          urlopen(req_304, timeout=3.0)
        self.assertEqual(ctx304.exception.code, 304)

        req_gz = Request(f"{base}/static/css/tokens.css", headers={"Accept-Encoding": "gzip"})
        with urlopen(req_gz, timeout=3.0) as rgz:
          self.assertEqual(rgz.headers.get("Content-Encoding"), "gzip")

        # Verify /hud and /recovery standalone routes
        with urlopen(f"{base}/hud", timeout=3.0) as rhud:
          self.assertEqual(rhud.status, 200)
          self.assertIn("data-page=\"6\"", rhud.read().decode("utf-8"))
        with urlopen(f"{base}/recovery", timeout=3.0) as rrec:
          self.assertEqual(rrec.status, 200)
          self.assertIn("/api/action", rrec.read().decode("utf-8"))
      finally:
        srv.shutdown()
        srv.server_close()


if __name__ == "__main__":
  unittest.main()
