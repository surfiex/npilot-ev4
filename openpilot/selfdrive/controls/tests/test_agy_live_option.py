from __future__ import annotations

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import sys
import tempfile
import threading
import types
import unittest
from urllib.error import HTTPError
from urllib.request import Request, urlopen
from typing import Any

try:
  import openpilot.common.swaglog  # noqa: F401
except (OSError, ImportError):
  _sw = types.ModuleType("openpilot.common.swaglog")

  class _StubLog:
    def info(self, *_a: Any, **_kw: Any) -> None:
      return

    def warning(self, *_a: Any, **_kw: Any) -> None:
      return

    def exception(self, *_a: Any, **_kw: Any) -> None:
      return

  _sw.cloudlog = _StubLog()  # type: ignore[attr-defined]
  sys.modules["openpilot.common.swaglog"] = _sw

try:
  import openpilot.common.realtime  # noqa: F401
except (OSError, ImportError):
  _rt = types.ModuleType("openpilot.common.realtime")
  _rt.set_core_affinity = lambda *_a, **_kw: None  # type: ignore[attr-defined]
  sys.modules["openpilot.common.realtime"] = _rt

try:
  import openpilot.common.params  # noqa: F401
except (OSError, ImportError):
  _stub = types.ModuleType("openpilot.common.params")

  class _StubParams:
    def get(self, *_args: Any, **_kwargs: Any) -> Any:
      return None

    def get_bool(self, *_args: Any, **_kwargs: Any) -> bool:
      return True

  _stub.Params = _StubParams  # type: ignore[attr-defined]
  sys.modules["openpilot.common.params"] = _stub

from openpilot.selfdrive.controls.neokii.ntune_web import (  # noqa: E402
  NTuneWebHandler,
  NTuneWebServer,
)


def _http_json(url: str, body: dict[str, Any] | None = None) -> tuple[int, dict[str, Any]]:
  data = json.dumps(body).encode("utf-8") if body is not None else None
  headers = {"Content-Type": "application/json"} if data is not None else {}
  req = Request(url, data=data, headers=headers, method="POST" if data is not None else "GET")
  try:
    with urlopen(req, timeout=5.0) as resp:
      return int(resp.status), json.loads(resp.read().decode("utf-8"))
  except HTTPError as exc:
    return int(exc.code), json.loads(exc.read().decode("utf-8"))


class _MockAgyState:
  def __init__(self) -> None:
    self.calls: list[tuple[str, str, Any]] = []
    self.settings: dict[str, Any] = {"live_agy_enabled": "0", "live_tune_auto_min": "0", "agy_model": "gemini-4-neon-xhigh"}
    self.sessions: list[dict[str, Any]] = [{"id": "s_1", "title": "실시간 튜닝", "message_count": 2}]
    self.proposals: list[dict[str, Any]] = [
      {
        "id": "tp_1",
        "summary": "중속 조향 안정화",
        "status": "proposed",
        "recommendations": [
          {"id": "common:angleRateScale", "group": "common", "key": "angleRateScale", "current": 1.0, "recommended": 0.95, "delta": -0.05, "reason": "진동 완화"}
        ],
      }
    ]


def _start_mock_agy(mock: _MockAgyState) -> tuple[ThreadingHTTPServer, str]:
  class _Handler(BaseHTTPRequestHandler):
    def log_message(self, format: str, *args: Any) -> None:
      return

    def _send(self, code: int, payload: dict[str, Any]) -> None:
      b = json.dumps(payload, ensure_ascii=False).encode("utf-8")
      self.send_response(code)
      self.send_header("Content-Type", "application/json")
      self.send_header("Content-Length", str(len(b)))
      self.end_headers()
      self.wfile.write(b)

    def do_GET(self) -> None:
      mock.calls.append(("GET", self.path, None))
      if self.path.startswith("/api/live_tuning/status"):
        self._send(200, {
          "ok": True,
          "enabled": mock.settings.get("live_agy_enabled") == "1",
          "auto_min": int(mock.settings.get("live_tune_auto_min", "0")),
          "onroad_only": True,
          "agy_model": mock.settings.get("agy_model", "gemini-4-neon-xhigh"),
          "pending_proposals": 1,
          "onroad": True,
          "live_active": True,
          "live_duration_s": 140.0,
          "live_distance_km": 2.8,
        })
        return
      if self.path.startswith("/api/sessions/s_1"):
        self._send(200, {
          "ok": True,
          "running": False,
          "live_status": "",
          "live_text": "",
          "session": {"id": "s_1", "title": "실시간 튜닝", "messages": [{"role": "assistant", "content": "정상 분석됨"}]},
        })
        return
      if self.path.startswith("/api/sessions"):
        self._send(200, {"ok": True, "sessions": mock.sessions})
        return
      if self.path.startswith("/api/tuning_proposals"):
        self._send(200, {"ok": True, "proposals": mock.proposals})
        return
      self._send(404, {"ok": False, "error": "not found"})

    def do_POST(self) -> None:
      ln = int(self.headers.get("Content-Length") or "0")
      body = json.loads(self.rfile.read(ln).decode("utf-8")) if ln else {}
      mock.calls.append(("POST", self.path, body))
      if self.path == "/api/settings":
        mock.settings.update(body)
        self._send(200, {"ok": True, "settings": mock.settings})
        return
      if self.path == "/api/sessions":
        self._send(200, {"ok": True, "session": {"id": "s_2", "title": body.get("title", "새 대화"), "messages": []}})
        return
      if self.path == "/api/sessions/s_1/chat":
        self._send(200, {"ok": True, "session_id": "s_1", "running": True, "mode": body.get("mode")})
        return
      if self.path == "/api/live_tuning/analyze":
        self._send(200, {"ok": True, "session_id": "s_1", "running": True, "mode": "tune"})
        return
      if self.path == "/api/tuning_proposals/tp_1/apply":
        mock.proposals[0]["status"] = "applied"
        self._send(200, {"ok": True, "proposal": mock.proposals[0], "applied_count": 1})
        return
      if self.path == "/api/tuning_proposals/tp_1/rollback":
        mock.proposals[0]["status"] = "rolled_back"
        self._send(200, {"ok": True, "proposal": mock.proposals[0]})
        return
      self._send(404, {"ok": False, "error": "not found"})

  srv = ThreadingHTTPServer(("127.0.0.1", 0), _Handler)
  th = threading.Thread(target=srv.serve_forever, daemon=True)
  th.start()
  return srv, f"http://127.0.0.1:{srv.server_address[1]}"


class TestAgyLiveOptionInNtuneWeb(unittest.TestCase):
  def setUp(self) -> None:
    self.tmp = tempfile.TemporaryDirectory()
    self.mock_agy = _MockAgyState()
    self.agy_srv, self.agy_url = _start_mock_agy(self.mock_agy)
    self.web_srv = NTuneWebServer(
      ("127.0.0.1", 0),
      NTuneWebHandler,
      conf_path=self.tmp.name,
      start_collector=False,
    )
    self.web_th = threading.Thread(target=self.web_srv.serve_forever, daemon=True)
    self.web_th.start()
    self.web_url = f"http://127.0.0.1:{self.web_srv.server_address[1]}"

  def tearDown(self) -> None:
    self.web_srv.shutdown()
    self.web_srv.server_close()
    self.agy_srv.shutdown()
    self.agy_srv.server_close()
    self.tmp.cleanup()

  def test_default_off_blocks_proxy_with_zero_upstream_calls(self) -> None:
    code, st = _http_json(f"{self.web_url}/api/state")
    self.assertEqual(code, 200)
    self.assertFalse(st["system"]["agy_live"]["enabled"])
    self.assertEqual(st["system"]["agy_live"]["auto_interval_min"], 0)

    # All proxy routes return 409 when OFF and make ZERO upstream requests
    for method_body, path in [
      (None, "/api/agy/status"),
      ({"session_id": "s_1", "prompt": "테스트"}, "/api/agy/chat"),
      ({"scope": "live"}, "/api/agy/analyze"),
      ({"id": "tp_1"}, "/api/agy/proposal/apply"),
    ]:
      c, data = _http_json(f"{self.web_url}{path}", method_body)
      self.assertEqual(c, 409, f"{path} should return 409 when disabled")
      self.assertFalse(data["ok"])
    self.assertEqual(len(self.mock_agy.calls), 0)

  def test_invalid_url_and_path_traversal_rejected(self) -> None:
    c, _ = _http_json(f"{self.web_url}/api/agy/config", {"server_url": "ftp://evil.local:8800"})
    self.assertEqual(c, 400)
    c2, _ = _http_json(f"{self.web_url}/api/agy/config", {"server_url": "http://user@100.93.116.4:8800"})
    self.assertEqual(c2, 400)

    # Enable first, then verify invalid IDs are rejected before upstream call
    c3, _ = _http_json(f"{self.web_url}/api/agy/config", {"enabled": True, "server_url": self.agy_url})
    self.assertEqual(c3, 200)
    calls_before = len(self.mock_agy.calls)
    c4, _ = _http_json(f"{self.web_url}/api/agy/session?id=../settings")
    self.assertEqual(c4, 400)
    c5, _ = _http_json(f"{self.web_url}/api/agy/proposal/apply", {"id": "../../etc/passwd"})
    self.assertEqual(c5, 400)
    self.assertEqual(len(self.mock_agy.calls), calls_before)

  def test_enable_syncs_and_proxies_chat_analyze_apply_rollback(self) -> None:
    c, cfg_res = _http_json(
      f"{self.web_url}/api/agy/config",
      {"enabled": True, "server_url": self.agy_url, "auto_interval_min": 5, "onroad_only": True},
    )
    self.assertEqual(c, 200)
    self.assertTrue(cfg_res["config"]["enabled"])
    self.assertEqual(cfg_res["config"]["auto_interval_min"], 5)
    self.assertTrue(cfg_res["synced_to_server"])
    self.assertEqual(self.mock_agy.settings["live_agy_enabled"], "1")
    self.assertEqual(self.mock_agy.settings["live_tune_auto_min"], "5")

    c_st, st_res = _http_json(f"{self.web_url}/api/agy/status")
    self.assertEqual(c_st, 200)
    self.assertTrue(st_res["reachable"])
    self.assertEqual(len(st_res["proposals"]), 1)

    c_ch, ch_res = _http_json(f"{self.web_url}/api/agy/chat", {"session_id": "s_1", "prompt": "핸들 진동 체크", "mode": "tune"})
    self.assertEqual(c_ch, 200)
    self.assertTrue(ch_res["running"])
    # Verify non-blocking stream=False was passed upstream
    last_chat = [x for x in self.mock_agy.calls if x[1] == "/api/sessions/s_1/chat"][-1]
    self.assertIs(last_chat[2]["stream"], False)

    c_an, an_res = _http_json(f"{self.web_url}/api/agy/analyze", {"scope": "live"})
    self.assertEqual(c_an, 200)
    self.assertEqual(an_res["session_id"], "s_1")

    c_ap, ap_res = _http_json(f"{self.web_url}/api/agy/proposal/apply", {"id": "tp_1"})
    self.assertEqual(c_ap, 200)
    self.assertEqual(ap_res["proposal"]["status"], "applied")
    self.assertIn("ntune", ap_res)

    c_rb, rb_res = _http_json(f"{self.web_url}/api/agy/proposal/rollback", {"id": "tp_1"})
    self.assertEqual(c_rb, 200)
    self.assertEqual(rb_res["proposal"]["status"], "rolled_back")
    self.assertIn("ntune", rb_res)

  def test_bidirectional_sync_loop_guard(self) -> None:
    # 1. Push originating from AGY server (_from_agy=True) saves locally with ZERO echo back
    c1, r1 = _http_json(
      f"{self.web_url}/api/agy/config",
      {"enabled": True, "server_url": self.agy_url, "auto_interval_min": 10, "onroad_only": False, "_from_agy": True},
    )
    self.assertEqual(c1, 200)
    self.assertTrue(r1["config"]["enabled"])
    self.assertEqual(r1["config"]["auto_interval_min"], 10)
    self.assertFalse(r1["config"]["onroad_only"])
    self.assertEqual(len(self.mock_agy.calls), 0)

    # 2. User edit on Comma 4 (:8080) syncs to AGY server with _from_comma=True
    c2, r2 = _http_json(f"{self.web_url}/api/agy/config", {"auto_interval_min": 3})
    self.assertEqual(c2, 200)
    self.assertTrue(r2["synced_to_server"])
    settings_calls = [x for x in self.mock_agy.calls if x[1] == "/api/settings"]
    self.assertEqual(len(settings_calls), 1)
    self.assertIs(settings_calls[0][2].get("_from_comma"), True)
    self.assertEqual(settings_calls[0][2].get("live_tune_auto_min"), "3")


if __name__ == "__main__":
  unittest.main()
