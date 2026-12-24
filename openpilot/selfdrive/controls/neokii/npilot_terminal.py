"""Web Terminal & GitHub SSH key manager for nPilot Control Center.

Inspired by carrot's terminal/ssh_keys features, adapted cleanly to Python stdlib:
- Strict Onroad lock: arbitrary shell commands are refused while driving (`is_onroad=True`);
  only allowlisted read-only `npilot` CLI diagnostic commands and read-only tmux pane capture run.
- Zero external dependencies (no aiohttp, no pty required to run tests on Windows).
"""
from __future__ import annotations

from datetime import datetime
import os
import re
import shlex
import shutil
import signal
import subprocess
import threading
import time
from typing import Any, Callable
from urllib.error import HTTPError, URLError
from urllib.request import Request, urlopen

from openpilot.selfdrive.controls.neokii.npilot_cli import get_command_catalog, run_registered_command

MAX_TERMINAL_ENTRIES = 200
MAX_TERMINAL_CHARS = 256 * 1024
DEFAULT_CMD_TIMEOUT_S = 30.0

_GITHUB_USER_RE = re.compile(r"^[A-Za-z0-9](?:[A-Za-z0-9-]{0,37}[A-Za-z0-9])?$")
_SSH_KEY_PREFIXES = ("ssh-ed25519 ", "ssh-rsa ", "ecdsa-sha2-", "sk-ssh-", "sk-ecdsa-")


class WebTerminalManager:
  """Thread-safe web terminal session with process group interrupt and onroad safety guard."""

  def __init__(self, repo_path: str | None = None, *, data_root: str = "/data") -> None:
    if repo_path and os.path.isdir(repo_path):
      self.cwd = os.path.abspath(repo_path)
    elif os.path.isdir("/data/openpilot"):
      self.cwd = "/data/openpilot"
    else:
      self.cwd = os.getcwd()
    self.data_root = data_root
    self._lock = threading.Lock()
    self._entries: list[dict[str, Any]] = []
    self._total_chars = 0
    self._proc: subprocess.Popen[str] | None = None
    self._active_cmd = ""
    self._seq = 0
    self._append("info", f"nPilot 웹 터미널 준비 완료 (cwd: {self.cwd}) — 'npilot help' 로 전용 명령 확인")

  def _append(self, kind: str, text: str) -> None:
    txt = str(text or "")
    if not txt:
      return
    with self._lock:
      self._seq += 1
      entry = {
        "seq": self._seq,
        "t": datetime.now().strftime("%H:%M:%S"),
        "kind": kind if kind in ("cmd", "out", "err", "info", "warn") else "out",
        "text": txt[:16000],
      }
      self._entries.append(entry)
      self._total_chars += len(entry["text"])
      while len(self._entries) > MAX_TERMINAL_ENTRIES or self._total_chars > MAX_TERMINAL_CHARS:
        old = self._entries.pop(0)
        self._total_chars = max(0, self._total_chars - len(old["text"]))

  def get_state(self, *, is_onroad: bool = False) -> dict[str, Any]:
    with self._lock:
      running = self._proc is not None and self._proc.poll() is None
      return {
        "cwd": self.cwd,
        "running": running,
        "active_command": self._active_cmd if running else "",
        "is_onroad": bool(is_onroad),
        "entries": list(self._entries),
        "commands": get_command_catalog(),
      }

  def clear(self) -> dict[str, Any]:
    with self._lock:
      self._entries.clear()
      self._total_chars = 0
    self._append("info", "화면이 지워졌습니다.")
    return self.get_state()

  def interrupt(self) -> dict[str, Any]:
    with self._lock:
      proc = self._proc
    if proc is None or proc.poll() is not None:
      return {"ok": True, "interrupted": False, "message": "실행 중인 명령이 없습니다."}
    try:
      if hasattr(os, "killpg"):
        os.killpg(proc.pid, signal.SIGINT)
      else:
        proc.terminate()
      self._append("warn", "^C (중지 신호 전송)")
      return {"ok": True, "interrupted": True, "message": "실행 중인 명령을 중지했습니다."}
    except Exception as exc:
      return {"ok": False, "interrupted": False, "error": str(exc)}

  def run_cli_command(self, cmd_name: str, args: list[str] | None = None, *, is_onroad: bool = False) -> dict[str, Any]:
    label = " ".join(["npilot", str(cmd_name), *[str(a) for a in (args or [])]]).strip()
    self._append("cmd", f"$ {label}")
    res = run_registered_command(cmd_name, args, is_onroad=is_onroad, data_root=self.data_root)
    if res["output"]:
      self._append("out" if res["ok"] else "err", res["output"])
    return {**res, "state": self.get_state(is_onroad=is_onroad)}

  def capture_tmux(self, session: str = "comma") -> dict[str, Any]:
    sess = re.sub(r"[^A-Za-z0-9_.-]", "", str(session or "comma")) or "comma"
    self._append("cmd", f"$ tmux capture-pane -t {sess}")
    if shutil.which("tmux") is None:
      msg = "tmux 가 설치되어 있지 않습니다."
      self._append("warn", msg)
      return {"ok": False, "output": msg, "state": self.get_state()}
    try:
      proc = subprocess.run(
        ["tmux", "capture-pane", "-t", sess, "-p", "-S", "-80"],
        capture_output=True, text=True, timeout=5.0, check=False,
      )
      out = ((proc.stdout or "") + (proc.stderr or "")).rstrip()
      if proc.returncode == 0:
        self._append("out", out or "(빈 tmux 화면)")
        return {"ok": True, "output": out, "state": self.get_state()}
      self._append("warn", out or f"tmux 세션 '{sess}' 을 찾을 수 없습니다.")
      return {"ok": False, "output": out, "state": self.get_state()}
    except Exception as exc:
      msg = str(exc)
      self._append("err", msg)
      return {"ok": False, "output": msg, "state": self.get_state()}

  def _handle_cd(self, raw_target: str) -> dict[str, Any]:
    target = raw_target.strip() or os.path.expanduser("~")
    if not os.path.isabs(target):
      target = os.path.abspath(os.path.join(self.cwd, target))
    if not os.path.isdir(target):
      msg = f"디렉터리를 찾을 수 없습니다: {target}"
      self._append("err", msg)
      return {"ok": False, "error": msg, "blocked_onroad": False}
    with self._lock:
      self.cwd = target
    self._append("info", f"작업 폴더 변경: {target}")
    return {"ok": True, "cwd": target, "blocked_onroad": False}

  def exec_line(self, line: str, *, is_onroad: bool = False, timeout_s: float = DEFAULT_CMD_TIMEOUT_S) -> dict[str, Any]:
    raw = str(line or "").strip()
    if not raw:
      return {"ok": True, "empty": True, "blocked_onroad": False, "state": self.get_state(is_onroad=is_onroad)}
    if raw == "clear":
      return {"ok": True, "blocked_onroad": False, "state": self.clear()}

    # Route `npilot ...` directly through allowlisted CLI (safe onroad for read-only commands)
    if raw == "npilot" or raw.startswith("npilot "):
      try:
        parts = shlex.split(raw)
      except ValueError as exc:
        msg = f"명령 파싱 오류: {exc}"
        self._append("err", msg)
        return {"ok": False, "error": msg, "blocked_onroad": False, "state": self.get_state(is_onroad=is_onroad)}
      cmd_name = parts[1] if len(parts) > 1 else "help"
      args = parts[2:] if len(parts) > 2 else []
      return self.run_cli_command(cmd_name, args, is_onroad=is_onroad)

    if raw.startswith("cd ") or raw == "cd":
      if is_onroad:
        msg = "주행 중(Onroad)에는 쉘 명령이 잠깁니다. 읽기 전용 npilot 명령을 사용하세요."
        self._append("warn", msg)
        return {"ok": False, "error": msg, "blocked_onroad": True, "state": self.get_state(is_onroad=is_onroad)}
      self._append("cmd", f"$ {raw}")
      res = self._handle_cd(raw[2:].strip())
      return {**res, "state": self.get_state(is_onroad=is_onroad)}

    # Strict Onroad safety lock for arbitrary shell commands
    if is_onroad:
      msg = "주행 중(Onroad)에는 임의 쉘 실행이 잠깁니다. 읽기 전용 npilot 진단 명령만 실행할 수 있습니다."
      self._append("warn", f"[차단됨] $ {raw}\n{msg}")
      return {"ok": False, "error": msg, "blocked_onroad": True, "state": self.get_state(is_onroad=is_onroad)}

    with self._lock:
      if self._proc is not None and self._proc.poll() is None:
        msg = f"이전 명령이 아직 실행 중입니다: {self._active_cmd}"
        return {"ok": False, "error": msg, "blocked_onroad": False, "state": self.get_state(is_onroad=is_onroad)}

    self._append("cmd", f"$ {raw}")
    shell_bin = "/bin/bash" if os.path.exists("/bin/bash") else (shutil.which("bash") or shutil.which("sh") or "sh")
    shell_argv = [shell_bin, "-lc", raw] if os.path.basename(shell_bin) == "bash" else [shell_bin, "-c", raw]
    if os.name == "nt":
      shell_argv = ["cmd.exe", "/c", raw]

    env = os.environ.copy()
    env["TERM"] = "dumb"
    env.setdefault("PYTHONUNBUFFERED", "1")
    try:
      kwargs: dict[str, Any] = {
        "cwd": self.cwd,
        "stdout": subprocess.PIPE,
        "stderr": subprocess.STDOUT,
        "text": True,
        "encoding": "utf-8",
        "errors": "replace",
        "env": env,
      }
      if os.name != "nt":
        kwargs["start_new_session"] = True
      proc = subprocess.Popen(shell_argv, **kwargs)
    except Exception as exc:
      msg = f"실행 실패: {exc}"
      self._append("err", msg)
      return {"ok": False, "error": msg, "blocked_onroad": False, "state": self.get_state(is_onroad=is_onroad)}

    with self._lock:
      self._proc = proc
      self._active_cmd = raw

    def _reader() -> None:
      deadline = time.monotonic() + max(2.0, float(timeout_s))
      buf: list[str] = []
      last_flush = time.monotonic()
      try:
        assert proc.stdout is not None
        for ln in proc.stdout:
          buf.append(ln.rstrip("\r\n"))
          now = time.monotonic()
          if len(buf) >= 20 or (now - last_flush) >= 0.25:
            self._append("out", "\n".join(buf))
            buf.clear()
            last_flush = now
          if now >= deadline and proc.poll() is None:
            try:
              if os.name != "nt" and hasattr(os, "killpg"):
                os.killpg(proc.pid, signal.SIGTERM)
              else:
                proc.terminate()
            except Exception:
              pass
            self._append("warn", f"[시간 초과] {timeout_s:.0f}초 초과로 프로세스를 종료했습니다.")
            break
        if buf:
          self._append("out", "\n".join(buf))
        rc = proc.wait(timeout=2.0)
        if rc != 0:
          self._append("warn", f"[종료 코드: {rc}]")
      except Exception as exc:
        self._append("err", f"출력 읽기 오류: {exc}")
      finally:
        with self._lock:
          if self._proc is proc:
            self._proc = None
            self._active_cmd = ""

    thr = threading.Thread(target=_reader, name="npilot_web_term", daemon=True)
    thr.start()
    return {"ok": True, "started": True, "blocked_onroad": False, "state": self.get_state(is_onroad=is_onroad)}


# ---------------------------------------------------------------------------
# GitHub SSH Key Management (mirrors comma / carrot SSH key Params)
# ---------------------------------------------------------------------------

def _mask_ssh_key(key: str) -> str:
  s = key.strip()
  if len(s) <= 56:
    return s
  return f"{s[:28]}…{s[-24:]}"


def _extract_valid_ssh_keys(raw_text: str) -> list[str]:
  keys: list[str] = []
  for ln in str(raw_text or "").splitlines():
    s = ln.strip()
    if s and any(s.startswith(pref) for pref in _SSH_KEY_PREFIXES):
      keys.append(s)
  return keys


def _default_github_key_fetcher(username: str) -> str:
  url = f"https://github.com/{username}.keys"
  req = Request(url, headers={"User-Agent": "nPilot-Control-Center/1.0"})
  with urlopen(req, timeout=8.0) as resp:
    return resp.read().decode("utf-8", errors="ignore")


def get_ssh_key_status(params: Any) -> dict[str, Any]:
  try:
    ssh_enabled = bool(params.get_bool("SshEnabled"))
  except Exception:
    ssh_enabled = False
  try:
    username = str(params.get("GithubUsername") or "").strip()
  except Exception:
    username = ""
  try:
    raw_keys = str(params.get("GithubSshKeys") or "")
  except Exception:
    raw_keys = ""
  keys = _extract_valid_ssh_keys(raw_keys)
  return {
    "ssh_enabled": ssh_enabled,
    "username": username,
    "key_count": len(keys),
    "keys_preview": [_mask_ssh_key(k) for k in keys[:6]],
  }


def set_ssh_enabled(params: Any, enabled: bool) -> dict[str, Any]:
  params.put_bool("SshEnabled", bool(enabled), block=True)
  return get_ssh_key_status(params)


def add_github_ssh_keys(
  params: Any,
  username: str,
  *,
  fetcher: Callable[[str], str] | None = None,
) -> dict[str, Any]:
  user = str(username or "").strip().lstrip("@")
  if not _GITHUB_USER_RE.fullmatch(user):
    raise ValueError("올바른 GitHub 사용자 아이디(영문/숫자/하이픈)를 입력하세요.")
  fetch_fn = fetcher or _default_github_key_fetcher
  try:
    raw_text = fetch_fn(user)
  except HTTPError as exc:
    raise RuntimeError(f"GitHub 사용자 '{user}' 키 조회 실패 (HTTP {exc.code})") from exc
  except (URLError, OSError) as exc:
    raise RuntimeError(f"GitHub 연결 실패: {exc}") from exc
  keys = _extract_valid_ssh_keys(raw_text)
  if not keys:
    raise ValueError(f"GitHub 사용자 '{user}' 에 등록된 공개 SSH 키가 없습니다.")
  params.put("GithubUsername", user, block=True)
  params.put("GithubSshKeys", "\n".join(keys) + "\n", block=True)
  params.put_bool("SshEnabled", True, block=True)
  return get_ssh_key_status(params)


def clear_ssh_keys(params: Any) -> dict[str, Any]:
  for k in ("GithubUsername", "GithubSshKeys"):
    try:
      params.remove(k)
    except Exception:
      pass
  return get_ssh_key_status(params)
