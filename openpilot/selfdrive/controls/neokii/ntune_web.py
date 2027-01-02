#!/usr/bin/env python3
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import gzip
import hashlib
import io
import json
import math
import os
import re
import shutil
import signal
import socket
import struct
import subprocess
import tempfile
import threading
import time
import wave
import zlib
from typing import Any
from urllib.error import HTTPError, URLError
from urllib.parse import parse_qs, urlencode, urlparse
from urllib.request import Request as UrlRequest, urlopen

from openpilot.common.basedir import BASEDIR
from openpilot.common.params import Params
from openpilot.common.realtime import set_core_affinity
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.neokii.drive_compare import (
  aggregate_compare_logs,
  delete_compare_log,
  get_compare_dir,
  list_compare_logs,
  read_compare_log,
  validate_compare_name,
)
from openpilot.selfdrive.controls.neokii.drive_summary import (
  DriveSummaryCollector,
  build_tuning_advisor,
  delete_summary,
  get_summary_dir,
  list_summaries,
  read_summary,
  validate_summary_name,
)
from openpilot.selfdrive.controls.neokii.ev4_battery import EV4_BMS_UDS_CACHE_PATH
from openpilot.selfdrive.controls.neokii.ev4_can_catalog import Ev4CanLabController
from openpilot.selfdrive.controls.neokii.ev4_obd import Ev4ObdController
from openpilot.selfdrive.controls.neokii.npilot_cli import (
  cleanup_all_storage,
  cleanup_caches_and_logs,
  cleanup_old_realdata,
  get_command_catalog,
  get_storage_breakdown,
)
from openpilot.selfdrive.controls.neokii.npilot_terminal import (
  WebTerminalManager,
  add_github_ssh_keys,
  clear_ssh_keys,
  get_ssh_key_status,
  set_ssh_enabled,
)
from openpilot.selfdrive.controls.neokii.turzx_hud import TurzxHudController
try:
  from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import read_ev4_dynamic_gap_shm
except Exception:
  def read_ev4_dynamic_gap_shm(*_args: Any, **_kwargs: Any) -> dict[str, Any] | None:  # type: ignore[misc]
    return None
from openpilot.selfdrive.controls.ntune import (
  CONF_PATH,
  GroupType,
  NTUNE_GROUPS,
  NTUNE_SCHEMA,
  _normalize_schema_value,
  ntune_read_group,
  ntune_reset_group,
  ntune_write_group,
)

DEFAULT_HOST = os.environ.get("NTUNE_WEB_HOST", "0.0.0.0")
DEFAULT_PORT = int(os.environ.get("NTUNE_WEB_PORT", "8080"))
DISCOVERY_UDP_PORT = int(os.environ.get("NTUNE_DISCOVERY_PORT", "42100"))
MAX_BODY_BYTES = 16384
MAX_ACTION_OUTPUT_CHARS = 4000
_SAFE_BRANCH_RE = re.compile(r"^[A-Za-z0-9._/-]+$")

_CSP_HEADER = (
  "default-src 'self'; "
  "script-src 'self' 'unsafe-inline'; "
  "style-src 'self' 'unsafe-inline'; "
  "img-src 'self' data:; "
  "connect-src 'self'; "
  "manifest-src 'self'; "
  "worker-src 'self'; "
  "frame-ancestors 'self'"
)

_WEB_STATIC_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "web_static")
_STATIC_MIME: dict[str, str] = {
  ".html": "text/html; charset=utf-8",
  ".css": "text/css; charset=utf-8",
  ".js": "application/javascript; charset=utf-8",
  ".svg": "image/svg+xml; charset=utf-8",
  ".png": "image/png",
  ".json": "application/json; charset=utf-8",
}
_STATIC_CACHE: dict[str, tuple[float, int, bytes, bytes, str, str]] = {}


def _load_static_asset(rel_path: str) -> tuple[bytes, bytes, str, str] | None:
  """Load a file under web_static/ safely with mtime-cached raw + gzip bytes and strong ETag."""
  clean = rel_path.lstrip("/").replace("\\", "/")
  if not clean or ".." in clean.split("/"):
    return None
  full = os.path.abspath(os.path.join(_WEB_STATIC_DIR, clean))
  root = os.path.abspath(_WEB_STATIC_DIR)
  try:
    if os.path.commonpath([root, full]) != root:
      return None
  except ValueError:
    return None
  ext = os.path.splitext(full)[1].lower()
  ctype = _STATIC_MIME.get(ext)
  if not ctype or not os.path.isfile(full):
    return None
  try:
    st = os.stat(full)
  except OSError:
    return None
  cached = _STATIC_CACHE.get(full)
  if cached is not None and cached[0] == st.st_mtime and cached[1] == st.st_size:
    return cached[2], cached[3], cached[4], cached[5]
  try:
    with open(full, "rb") as fp:
      raw = fp.read()
  except OSError:
    return None
  gz = gzip.compress(raw, compresslevel=6) if ext in (".html", ".css", ".js", ".svg", ".json") else b""
  etag = f'"{hashlib.sha256(raw).hexdigest()[:16]}"'
  _STATIC_CACHE[full] = (st.st_mtime, st.st_size, raw, gz, etag, ctype)
  return raw, gz, etag, ctype


_PWA_MANIFEST: dict[str, Any] = {
  "id": "/",
  "name": "nPilot EV4 제어 센터",
  "short_name": "nPilot",
  "description": "콤마4 EV4 nTune · TURZX HUD · 배터리 · 주행 리포트",
  "start_url": "/",
  "scope": "/",
  "display": "standalone",
  "orientation": "any",
  "background_color": "#080707",
  "theme_color": "#f0823e",
  "lang": "ko",
  "icons": [
    {"src": "/icon-192.png", "sizes": "192x192", "type": "image/png", "purpose": "any maskable"},
    {"src": "/icon-512.png", "sizes": "512x512", "type": "image/png", "purpose": "any maskable"},
    {"src": "/icon.svg", "sizes": "any", "type": "image/svg+xml", "purpose": "any"},
  ],
}

_PWA_ICON_SVG = """<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 512 512">
  <defs>
    <linearGradient id="bg" x1="0" y1="0" x2="1" y2="1">
      <stop offset="0%" stop-color="#1b1a19"/>
      <stop offset="100%" stop-color="#080707"/>
    </linearGradient>
  </defs>
  <rect width="512" height="512" rx="112" fill="url(#bg)"/>
  <circle cx="256" cy="240" r="134" fill="none" stroke="#f7f5f2" stroke-width="28" opacity="0.96"/>
  <circle cx="256" cy="240" r="36" fill="#f0823e"/>
  <path d="M126 240h96M290 240h96M256 276v96" stroke="#f7f5f2" stroke-width="26" stroke-linecap="round"/>
  <text x="256" y="454" text-anchor="middle" font-family="system-ui,sans-serif" font-size="64" font-weight="800" fill="#f7f5f2" letter-spacing="2">nPilot</text>
</svg>
"""

_PWA_SW_JS = r"""const CACHE_NAME = 'npilot-web-v2';
const SHELL_URLS = ['/', '/manifest.json', '/icon.svg', '/icon-192.png'];

self.addEventListener('install', (event) => {
  event.waitUntil(
    caches.open(CACHE_NAME).then((cache) => cache.addAll(SHELL_URLS)).catch(() => {})
  );
  self.skipWaiting();
});

self.addEventListener('activate', (event) => {
  event.waitUntil(
    caches.keys().then((keys) =>
      Promise.all(keys.filter((k) => k !== CACHE_NAME).map((k) => caches.delete(k)))
    )
  );
  self.clients.claim();
});

self.addEventListener('fetch', (event) => {
  const url = new URL(event.request.url);
  if (event.request.method !== 'GET' || url.pathname.startsWith('/api/')) {
    return;
  }
  event.respondWith(
    fetch(event.request)
      .then((resp) => {
        if (resp && resp.ok && url.origin === self.location.origin) {
          const copy = resp.clone();
          caches.open(CACHE_NAME).then((cache) => cache.put(event.request, copy)).catch(() => {});
        }
        return resp;
      })
      .catch(() => caches.match(event.request).then((cached) => cached || caches.match('/')))
  );
});
"""

_PWA_ICON_PNG_CACHE: dict[int, bytes] = {}


def _make_minimal_png(size: int) -> bytes:
  """Pure-Python fallback solid blue PNG with white steering ring when Pillow is unavailable."""
  w = h = int(size)
  cx = cy = (w - 1) * 0.5
  r_outer = w * 0.30
  r_inner = w * 0.21
  r_hub = w * 0.08
  rows = bytearray()
  for y in range(h):
    rows.append(0)
    dy = y - cy
    for x in range(w):
      dx = x - cx
      d = math.hypot(dx, dy)
      if r_inner <= d <= r_outer or (abs(dy) < w * 0.04 and d <= r_inner) or (dy > 0 and abs(dx) < w * 0.04 and d <= r_inner):
        rows.extend((255, 255, 255, 255))
      elif d <= r_hub:
        rows.extend((56, 189, 248, 255))
      else:
        t = (x + y) / max(1.0, 2.0 * w)
        r = int(37 * (1.0 - t) + 15 * t)
        g = int(99 * (1.0 - t) + 23 * t)
        b = int(235 * (1.0 - t) + 42 * t)
        rows.extend((r, g, b, 255))

  def _chunk(tag: bytes, data: bytes) -> bytes:
    return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)

  ihdr = struct.pack(">IIBBBBB", w, h, 8, 6, 0, 0, 0)
  return (
    b"\x89PNG\r\n\x1a\n"
    + _chunk(b"IHDR", ihdr)
    + _chunk(b"IDAT", zlib.compress(bytes(rows), 6))
    + _chunk(b"IEND", b"")
  )


def _get_pwa_icon_png(size: int) -> bytes:
  cached = _PWA_ICON_PNG_CACHE.get(size)
  if cached is not None:
    return cached
  try:
    from PIL import Image, ImageDraw
    s = size * 2
    img = Image.new("RGBA", (s, s), (0, 0, 0, 0))
    draw = ImageDraw.Draw(img)
    for y in range(s):
      t = y / max(1, s - 1)
      col = (
        int(37 * (1.0 - t) + 15 * t),
        int(99 * (1.0 - t) + 23 * t),
        int(235 * (1.0 - t) + 42 * t),
        255,
      )
      draw.line([(0, y), (s, y)], fill=col)
    mask = Image.new("L", (s, s), 0)
    ImageDraw.Draw(mask).rounded_rectangle([0, 0, s - 1, s - 1], radius=int(s * 0.22), fill=255)
    img.putalpha(mask)
    draw = ImageDraw.Draw(img)
    cx, cy = s // 2, int(s * 0.48)
    r = int(s * 0.27)
    sw = max(4, int(s * 0.055))
    draw.ellipse([cx - r, cy - r, cx + r, cy + r], outline=(255, 255, 255, 245), width=sw)
    hr = int(s * 0.08)
    draw.line([(cx - r + sw // 2, cy), (cx - hr, cy)], fill=(255, 255, 255, 245), width=sw)
    draw.line([(cx + hr, cy), (cx + r - sw // 2, cy)], fill=(255, 255, 255, 245), width=sw)
    draw.line([(cx, cy + hr), (cx, cy + r - sw // 2)], fill=(255, 255, 255, 245), width=sw)
    draw.ellipse([cx - hr, cy - hr, cx + hr, cy + hr], fill=(56, 189, 248, 255))
    resample = getattr(Image, "Resampling", Image).LANCZOS
    img = img.resize((size, size), resample)
    buf = io.BytesIO()
    img.save(buf, format="PNG", optimize=True)
    data = buf.getvalue()
  except Exception:
    data = _make_minimal_png(size)
  _PWA_ICON_PNG_CACHE[size] = data
  return data

_CAR_OPTIONS_CACHE: list[str] | None = None

WEB_PARAMS_SCHEMA: list[dict[str, Any]] = [
  # --- Live driving & nPilot settings ---
  {
    "key": "LongitudinalPersonality",
    "label": "주행 성향",
    "kind": "choice_int",
    "section": "driving",
    "choices": [0, 1, 2],
    "labels": ["공격적", "표준", "여유"],
    "default": 1,
    "requires_reboot": False,
    "desc": "공격적: 짧고 단단한 추종 / 표준: 권장 / 여유: 부드러운 가감속",
  },
  {
    "key": "InitialCruiseSpeedKph",
    "label": "초기 크루즈 속도",
    "kind": "range_int",
    "section": "driving",
    "min": 30,
    "max": 140,
    "step": 5,
    "unit": "km/h",
    "default": 40,
    "requires_reboot": False,
    "desc": "정차·저속에서 크루즈를 켤 때 시작되는 기본 설정 속도",
  },
  {
    "key": "MaxTimeOffroadMin",
    "label": "오프로드 자동종료",
    "kind": "choice_int",
    "section": "power",
    "choices": [3, 5, 10, 15, 30, 60, 180, 360, 720, 1800],
    "labels": ["3분", "5분", "10분", "15분", "30분", "1시간", "3시간", "6시간", "12시간", "30시간"],
    "default": 180,
    "requires_reboot": False,
    "desc": "시동 OFF 후 12V 보조배터리 보호를 위한 자동 종료 시간",
  },
  {
    "key": "UseLanelines",
    "label": "구형 차선인식 모드 (레거시)",
    "kind": "bool",
    "section": "driving",
    "default": False,
    "requires_reboot": False,
    "desc": "OFF(기본 권장): 신형 E2E 인공지능 경로 제어 + E2E 차선 중앙 보정 / ON: 구형 차선인식(LaneLines + MPC, 레거시 백업)",
  },
  {
    "key": "ShowCustomHud",
    "label": "콤마4 커스텀 HUD",
    "kind": "bool",
    "section": "driving",
    "default": True,
    "requires_reboot": False,
    "desc": "주행 화면에 속도·카메라·차간거리·오토홀드·TPMS 표시",
  },
  {
    "key": "UseExternalNaviRoutes",
    "label": "단속카메라 자동감속",
    "kind": "bool",
    "section": "driving",
    "default": True,
    "requires_reboot": False,
    "desc": "1순위 외부 내비(NDA·티맵·네이버지도) → 미인식 시 2순위 EV4 순정 내비 카메라·방지턱 자동 감속 (실시간 반영)",
  },
  {
    "key": "HapticFeedbackWhenSpeedCamera",
    "label": "카메라 감속 진동알림",
    "kind": "bool",
    "section": "driving",
    "default": False,
    "requires_reboot": False,
    "desc": "단속카메라 감속 시작 시 핸들 미세 진동 알림",
  },
  {
    "key": "SyncSetSpeedWhileGas",
    "label": "가속페달 속도동기화",
    "kind": "bool",
    "section": "driving",
    "default": True,
    "requires_reboot": False,
    "desc": "가속 페달로 가속 시 크루즈 설정속도를 현재 속도에 동기화",
  },
  {
    "key": "DriverCameraOnReverse",
    "label": "후진 시 운전자카메라",
    "kind": "bool",
    "section": "driving",
    "default": True,
    "requires_reboot": False,
    "desc": "후진(R) 기어 시 운전자 카메라 화면으로 전환",
  },
  {
    "key": "IsLdwEnabled",
    "label": "차선이탈경고 (LDW)",
    "kind": "bool",
    "section": "driving",
    "default": False,
    "requires_reboot": False,
    "desc": "50 km/h 이상에서 방향지시등 없이 차선 이탈 시 경고",
  },
  {
    "key": "AlwaysOnDM",
    "label": "상시 운전자 모니터링",
    "kind": "bool",
    "section": "driving",
    "default": False,
    "requires_reboot": False,
    "desc": "크루즈 비활성 상태에서도 운전자 주시 상태 모니터링",
  },
  {
    "key": "DisableDM",
    "label": "운전자 모니터링(DM) 끄기",
    "kind": "bool",
    "section": "driving",
    "default": True,
    "requires_reboot": False,
    "desc": "ON: 주시 경고·잠금(Lockout)·무응답 감속 해제 / OFF: DM 정상 동작 (실시간 반영). 전방 주시 책임은 운전자에게 있습니다",
  },
  # --- Live device settings ---
  {
    "key": "IsMetric",
    "label": "미터법 (km/h) 사용",
    "kind": "bool",
    "section": "device",
    "default": True,
    "requires_reboot": False,
    "desc": "OFF 시 마일(mph) 단위로 표시",
  },
  {
    "key": "SshEnabled",
    "label": "SSH 원격 접속 허용",
    "kind": "bool",
    "section": "device",
    "default": True,
    "requires_reboot": False,
    "desc": "로컬 네트워크에서 SSH(포트 22) 접속 허용",
  },
  # --- Offroad-only vehicle & system settings (require reboot) ---
  {
    "key": "SelectedCar_v2",
    "label": "현대/기아 차량 수동 선택",
    "kind": "car_select",
    "section": "vehicle",
    "default": "",
    "requires_reboot": True,
    "desc": "자동 인식이 안 될 때 차종 고정 (빈 값 = 자동 인식, 변경 후 재부팅 필요)",
  },
  {
    "key": "OpenpilotEnabledToggle",
    "label": "오픈파일럿 활성화",
    "kind": "bool",
    "section": "vehicle",
    "default": True,
    "requires_reboot": True,
    "desc": "OFF 시 대시캠 모드(차량 순정 ADAS + 녹화 전용). 정차 중에는 웹 '대시캠 모드' 스위치나 핸들 CANCEL 5회로 재부팅 없이 전환 가능합니다.",
  },
  {
    "key": "AlphaLongitudinalEnabled",
    "label": "알파 종방향 제어",
    "kind": "bool",
    "section": "vehicle",
    "default": False,
    "requires_reboot": True,
    "desc": "오픈파일럿 종방향 제어 실험 기능 활성화 (재부팅 필요)",
  },
  {
    "key": "CruiseStateControl",
    "label": "크루즈 직접 제어",
    "kind": "bool",
    "section": "vehicle",
    "default": False,
    "requires_reboot": True,
    "desc": "오픈파일럿이 크루즈 활성·설정속도·LFA 버튼 MAD를 직접 제어 (재부팅 필요)",
  },
  {
    "key": "CanFdHda2",
    "label": "CAN-FD HDA2 차량",
    "kind": "bool",
    "section": "vehicle",
    "default": False,
    "requires_reboot": True,
    "desc": "현대·기아·제네시스 CAN-FD HDA2 차량 옵션 (재부팅 필요)",
  },
  {
    "key": "SccOnBus2",
    "label": "SCC 버스 2 강제 (구형 호환)",
    "kind": "bool",
    "section": "vehicle",
    "default": False,
    "requires_reboot": True,
    "desc": "자동 감지(sccBusMode)가 우선 적용되며, 콤마 기본 토글 호환용입니다 (권장: 자동 감지 사용)",
  },
  {
    "key": "IsLdwsCar",
    "label": "LDWS 전용 차량",
    "kind": "bool",
    "section": "vehicle",
    "default": False,
    "requires_reboot": True,
    "desc": "순정 LKAS 없이 LDWS만 장착된 구형 차량 (재부팅 필요)",
  },
  {
    "key": "RecordFront",
    "label": "운전자 카메라 녹화",
    "kind": "bool",
    "section": "device",
    "default": False,
    "requires_reboot": True,
    "desc": "실내 운전자 카메라 영상 로컬 기록 (재부팅 필요)",
  },
  {
    "key": "RecordAudio",
    "label": "마이크 음성 녹음",
    "kind": "bool",
    "section": "device",
    "default": False,
    "requires_reboot": True,
    "desc": "주행 중 실내 마이크 음성 로컬 기록 (재부팅 필요)",
  },
  {
    "key": "ShowDebugInfo",
    "label": "UI 디버그 표시",
    "kind": "bool",
    "section": "device",
    "default": False,
    "requires_reboot": True,
    "desc": "콤마4 화면에 터치 포인트 및 FPS 표시 (재부팅 필요)",
  },
]

_PARAMS_SPEC_MAP: dict[str, dict[str, Any]] = {item["key"]: item for item in WEB_PARAMS_SCHEMA}
_NTUNE_GROUP_SPEC_MAP: dict[str, dict[str, dict[str, Any]]] = {
  gid: {item["key"]: item for item in items}
  for gid, items in NTUNE_SCHEMA.items()
}


def get_local_ip() -> str:
  """Detect local device IP offline without transmitting any packets."""
  try:
    import fcntl
    for ifname in ("wlan0", "ap0", "eth0", "usb0", "en0"):
      try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
          res = fcntl.ioctl(
            sock.fileno(),
            0x8915,  # SIOCGIFADDR
            struct.pack("256s", ifname[:15].encode("ascii")),
          )
          ip = socket.inet_ntoa(res[20:24])
          if ip and not ip.startswith("127."):
            return ip
      except OSError:
        continue
  except Exception:
    pass

  try:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
      sock.connect(("192.0.2.1", 80))
      ip = sock.getsockname()[0]
      if ip and not ip.startswith("127."):
        return ip
  except OSError:
    pass

  return "127.0.0.1"


def get_tailscale_ip() -> str:
  """Detect Tailscale interface IP offline without spawning any subprocess."""
  try:
    import fcntl
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
      res = fcntl.ioctl(
        sock.fileno(),
        0x8915,  # SIOCGIFADDR
        struct.pack("256s", b"tailscale0"),
      )
      ip = socket.inet_ntoa(res[20:24])
      if ip and not ip.startswith("127."):
        return ip
  except Exception:
    pass
  return ""


def get_web_url(port: int = DEFAULT_PORT) -> str:
  ip = get_local_ip()
  if ip == "127.0.0.1":
    return f"Wi-Fi 연결 필요 (:{port})"
  return f"http://{ip}:{port}"


def _safe_git_env() -> dict[str, str]:
  env = dict(os.environ)
  env["GIT_TERMINAL_PROMPT"] = "0"
  env["GIT_LFS_SKIP_SMUDGE"] = "1"
  env["GIT_CONFIG_COUNT"] = "3"
  env["GIT_CONFIG_KEY_0"] = "gc.auto"
  env["GIT_CONFIG_VALUE_0"] = "0"
  env["GIT_CONFIG_KEY_1"] = "gc.autoDetach"
  env["GIT_CONFIG_VALUE_1"] = "false"
  env["GIT_CONFIG_KEY_2"] = "maintenance.auto"
  env["GIT_CONFIG_VALUE_2"] = "false"
  return env


def _git_base_cmd(repo_path: str) -> list[str]:
  return [
    "git",
    "-C",
    repo_path,
    "-c",
    "filter.lfs.process=",
    "-c",
    "filter.lfs.smudge=",
    "-c",
    "filter.lfs.clean=",
    "-c",
    "filter.lfs.required=false",
  ]


def _load_hkg_cars(params: Any) -> list[str]:
  global _CAR_OPTIONS_CACHE
  if _CAR_OPTIONS_CACHE is not None:
    return _CAR_OPTIONS_CACHE

  models: set[str] = set()
  try:
    from opendbc.car.hyundai.values import CAR as HYUNDAI
    for platform in HYUNDAI:
      if platform.config.car_docs:
        for doc in platform.config.car_docs:
          models.add(doc.name)
      else:
        models.add(str(platform.value))
  except Exception:
    try:
      raw = params.get("SupportedCars")
      if raw:
        txt = raw.decode("utf-8", errors="ignore") if isinstance(raw, bytes) else str(raw)
        names = json.loads(txt)
        if isinstance(names, list):
          for name in names:
            if isinstance(name, str) and name.strip():
              models.add(name.strip())
    except Exception:
      pass

  result = sorted(models)
  if result:
    _CAR_OPTIONS_CACHE = result
  return result


def _read_selected_car(params: Any) -> str:
  try:
    raw = params.get("SelectedCar_v2")
    if isinstance(raw, bytes):
      return raw.decode("utf-8", errors="ignore").strip()
    if raw is not None:
      return str(raw).strip()
  except Exception:
    pass
  return ""


def _is_onroad(params: Any) -> bool:
  try:
    return not bool(params.get_bool("IsOffroad"))
  except Exception:
    return False


def _read_web_params(params: Any) -> dict[str, Any]:
  values: dict[str, Any] = {}
  for spec in WEB_PARAMS_SCHEMA:
    key = spec["key"]
    kind = spec["kind"]
    if kind == "bool":
      try:
        values[key] = bool(params.get_bool(key))
      except Exception:
        values[key] = bool(spec["default"])
    elif kind in ("choice_int", "range_int"):
      val = int(spec["default"])
      try:
        raw = params.get(key, return_default=True)
        if raw is not None:
          val = int(raw)
      except Exception:
        val = int(spec["default"])
      values[key] = val
    elif kind == "car_select":
      try:
        raw = params.get(key)
        if isinstance(raw, bytes):
          values[key] = raw.decode("utf-8", errors="ignore").strip()
        elif raw is not None:
          values[key] = str(raw).strip()
        else:
          values[key] = ""
      except Exception:
        values[key] = ""
  return values


def _parse_bool_value(raw: Any) -> bool:
  if isinstance(raw, bool):
    return raw
  if isinstance(raw, int) and raw in (0, 1):
    return bool(raw)
  if isinstance(raw, str):
    low = raw.strip().lower()
    if low in ("1", "true"):
      return True
    if low in ("0", "false"):
      return False
  raise ValueError(f"Invalid bool value: {raw!r}")


def _read_all_ntune(conf_path: str | None) -> dict[str, dict[str, float]]:
  return {group["id"]: ntune_read_group(group["id"], conf_path) for group in NTUNE_GROUPS}


def _get_git_info(repo_path: str) -> dict[str, Any]:
  info: dict[str, Any] = {"branch": "", "commit": "", "date": "", "subject": "", "dirty": False}
  if not repo_path or not os.path.isdir(repo_path):
    return info
  env = _safe_git_env()
  git_cmd = _git_base_cmd(repo_path)
  try:
    b = subprocess.run(
      git_cmd + ["rev-parse", "--abbrev-ref", "HEAD"],
      capture_output=True, text=True, timeout=5, env=env,
    )
    if b.returncode == 0:
      info["branch"] = b.stdout.strip()
    c = subprocess.run(
      git_cmd + ["log", "-1", "--format=%h%n%cs%n%s"],
      capture_output=True, text=True, timeout=5, env=env,
    )
    if c.returncode == 0:
      lines = c.stdout.splitlines()
      if len(lines) >= 1:
        info["commit"] = lines[0].strip()
      if len(lines) >= 2:
        info["date"] = lines[1].strip()
      if len(lines) >= 3:
        info["subject"] = lines[2].strip()
    s = subprocess.run(
      git_cmd + ["status", "--porcelain"],
      capture_output=True, text=True, timeout=5, env=env,
    )
    if s.returncode == 0:
      info["dirty"] = bool(s.stdout.strip())
  except Exception:
    pass
  return info


def _get_calibration_info(params: Any) -> dict[str, Any]:
  out: dict[str, Any] = {
    "calibrated": False,
    "pitch_deg": None,
    "roll_deg": None,
    "yaw_deg": None,
    "lag_perc": None,
    "torque_perc": None,
    "summary": "미보정 (주행 시 자동 보정)",
  }
  try:
    from openpilot.cereal import log
    import openpilot.cereal.messaging as messaging
  except Exception:
    return out

  parts: list[str] = []
  try:
    calib_bytes = params.get("CalibrationParams")
    if isinstance(calib_bytes, bytes) and calib_bytes:
      calib = messaging.log_from_bytes(calib_bytes, log.Event).extrinsicsCalibration
      if calib.calStatus != log.ExtrinsicsCalibration.Status.uncalibrated and len(calib.rpyCalib) >= 3:
        roll = round(math.degrees(float(calib.rpyCalib[0])), 1)
        pitch = round(math.degrees(float(calib.rpyCalib[1])), 1)
        yaw = round(math.degrees(float(calib.rpyCalib[2])), 1)
        out["calibrated"] = True
        out["roll_deg"] = roll
        out["pitch_deg"] = pitch
        out["yaw_deg"] = yaw
        p_dir = "아래" if pitch > 0 else "위"
        y_dir = "좌" if yaw > 0 else "우"
        parts.append(f"보정 완료 ({p_dir} {abs(pitch):.1f}° / {y_dir} {abs(yaw):.1f}°)")
      else:
        parts.append(f"보정 진행중 ({int(calib.calPerc)}%)")
  except Exception:
    pass

  try:
    lag_bytes = params.get("LiveDelay")
    if isinstance(lag_bytes, bytes) and lag_bytes:
      lag_perc = int(messaging.log_from_bytes(lag_bytes, log.Event).lateralDelay.calPerc)
      out["lag_perc"] = lag_perc
      parts.append(f"조향지연 {lag_perc}%")
  except Exception:
    pass

  try:
    torque_bytes = params.get("LiveTorqueParameters")
    if isinstance(torque_bytes, bytes) and torque_bytes:
      tq = messaging.log_from_bytes(torque_bytes, log.Event).lateralTorqueParameters
      if tq.useParams:
        tq_perc = int(tq.calPerc)
        out["torque_perc"] = tq_perc
        parts.append(f"토크학습 {tq_perc}%")
  except Exception:
    pass

  if parts:
    out["summary"] = " · ".join(parts)
  return out


def _get_storage_info() -> dict[str, float]:
  target = "/data" if os.path.isdir("/data") else "."
  try:
    du = shutil.disk_usage(target)
    total_gb = round(du.total / (1024 ** 3), 1)
    free_gb = round(du.free / (1024 ** 3), 1)
    used_gb = round(du.used / (1024 ** 3), 1)
    free_pct = round((du.free / du.total) * 100.0, 1) if du.total > 0 else 0.0
    used_pct = round((du.used / du.total) * 100.0, 1) if du.total > 0 else 0.0
    return {"free_gb": free_gb, "used_gb": used_gb, "total_gb": total_gb, "free_pct": free_pct, "used_pct": used_pct}
  except OSError:
    return {"free_gb": 0.0, "used_gb": 0.0, "total_gb": 0.0, "free_pct": 0.0, "used_pct": 0.0}


_COMMA_CPU_GPU_THERMAL_TYPES: frozenset[str] = frozenset({
  "cpu0-silver-usr", "cpu1-silver-usr", "cpu2-silver-usr", "cpu3-silver-usr",
  "cpu0-gold-usr", "cpu1-gold-usr", "cpu2-gold-usr", "cpu3-gold-usr",
  "gpu0-usr", "gpu1-usr",
})
_GENERIC_CPU_GPU_THERMAL_PREFIXES: tuple[str, ...] = (
  "cpu", "gpu", "x86_pkg_temp", "coretemp", "k10temp", "soc",
)


def _is_ignored_thermal_zone_type(ztype: str) -> bool:
  t = ztype.strip().lower()
  if not t:
    return False
  return t.startswith(("lmh-dcvs", "bcl")) or ("dcvs" in t) or ("limits" in t)


def _read_max_thermal_c(tdir: str = "/sys/class/thermal") -> float:
  best_exact = 0.0
  best_cpu_gpu = 0.0
  best_fallback = 0.0
  if not os.path.isdir(tdir):
    return 0.0
  try:
    for entry in os.listdir(tdir):
      if not entry.startswith("thermal_zone"):
        continue
      zdir = os.path.join(tdir, entry)
      ztype = ""
      try:
        with open(os.path.join(zdir, "type"), "r", encoding="utf-8") as tf:
          ztype = tf.read().strip().lower()
      except Exception:
        ztype = ""
      if _is_ignored_thermal_zone_type(ztype):
        continue
      p = os.path.join(zdir, "temp")
      try:
        with open(p, "r", encoding="utf-8") as f:
          raw = float(f.read().strip())
        c = raw / 1000.0 if raw > 200.0 else raw
        if not (0.0 < c < 120.0):
          continue
        if ztype in _COMMA_CPU_GPU_THERMAL_TYPES:
          if c > best_exact:
            best_exact = c
        elif ztype.startswith(_GENERIC_CPU_GPU_THERMAL_PREFIXES):
          if c > best_cpu_gpu:
            best_cpu_gpu = c
        elif c > best_fallback:
          best_fallback = c
      except Exception:
        continue
  except Exception:
    pass
  best = best_exact or best_cpu_gpu or best_fallback
  return round(best, 1)


def _read_mem_info() -> dict[str, float]:
  try:
    vals: dict[str, int] = {}
    with open("/proc/meminfo", "r", encoding="utf-8") as f:
      for line in f:
        if line.startswith(("MemTotal:", "MemAvailable:")):
          k, rest = line.split(":", 1)
          vals[k] = int(rest.strip().split()[0])
    tot_kb = vals.get("MemTotal", 0)
    avail_kb = vals.get("MemAvailable", 0)
    if tot_kb > 0:
      used_mb = round((tot_kb - avail_kb) / 1024.0, 0)
      tot_mb = round(tot_kb / 1024.0, 0)
      pct = round(((tot_kb - avail_kb) / tot_kb) * 100.0, 1)
      return {"used_mb": used_mb, "total_mb": tot_mb, "used_pct": pct}
  except Exception:
    pass
  return {"used_mb": 0.0, "total_mb": 0.0, "used_pct": 0.0}


def _read_proc_core_map() -> dict[str, str]:
  targets = ("./pandad", "ntune_web", "navi_controller", "manager.py", "./encoderd")
  out: dict[str, str] = {}
  if not os.path.isdir("/proc"):
    return out
  try:
    for entry in os.listdir("/proc"):
      if not entry.isdigit():
        continue
      try:
        with open(f"/proc/{entry}/cmdline", "rb") as f:
          cmd = f.read().replace(b"\x00", b" ").decode("utf-8", errors="ignore").strip()
        if not cmd:
          continue
        matched = None
        for t in targets:
          if t in cmd and t not in out:
            matched = t
            break
        if matched is None:
          continue
        with open(f"/proc/{entry}/status", "r", encoding="utf-8") as sf:
          for sl in sf:
            if sl.startswith("Cpus_allowed_list:"):
              out[matched.lstrip("./").replace(".py", "")] = sl.split(":", 1)[1].strip()
              break
      except Exception:
        continue
  except Exception:
    pass
  return out


def _get_system_health() -> dict[str, Any]:
  load_1m, load_5m = 0.0, 0.0
  try:
    l1, l5, _ = os.getloadavg()
    load_1m, load_5m = round(l1, 2), round(l5, 2)
  except Exception:
    pass

  online_cpus = ""
  try:
    with open("/sys/devices/system/cpu/online", "r", encoding="utf-8") as f:
      online_cpus = f.read().strip()
  except Exception:
    pass

  err_dir = "/data/media/0/npilot_errors"
  err_bytes = 0
  err_count = 0
  if os.path.isdir(err_dir):
    try:
      for fn in os.listdir(err_dir):
        fp = os.path.join(err_dir, fn)
        if os.path.isfile(fp):
          err_count += 1
          err_bytes += os.path.getsize(fp)
    except Exception:
      pass

  realdata_dir = "/data/media/0/realdata"
  route_count = 0
  if os.path.isdir(realdata_dir):
    try:
      route_count = sum(1 for fn in os.listdir(realdata_dir) if os.path.isdir(os.path.join(realdata_dir, fn)))
    except Exception:
      pass

  return {
    "cpu_temp_c": _read_max_thermal_c(),
    "load_1m": load_1m,
    "load_5m": load_5m,
    "mem": _read_mem_info(),
    "online_cpus": online_cpus,
    "cores": _read_proc_core_map(),
    "error_log_kb": round(err_bytes / 1024.0, 1),
    "error_log_count": err_count,
    "realdata_segments": route_count,
  }


def _validate_branch_name(branch: str) -> str:
  b = branch.strip()
  if not b or b == "HEAD" or b.startswith("-") or ".." in b or not _SAFE_BRANCH_RE.match(b):
    raise ValueError(f"안전하지 않거나 분리된(detached) Git 브랜치입니다: {branch!r}")
  return b


def _truncate_output(text: str) -> str:
  if len(text) <= MAX_ACTION_OUTPUT_CHARS:
    return text
  return text[-MAX_ACTION_OUTPUT_CHARS:]


def _run_git_check(repo_path: str) -> tuple[int, dict[str, Any]]:
  env = _safe_git_env()
  git_cmd = _git_base_cmd(repo_path)
  try:
    b_res = subprocess.run(
      git_cmd + ["rev-parse", "--abbrev-ref", "HEAD"],
      capture_output=True, text=True, timeout=5, env=env,
    )
    if b_res.returncode != 0:
      return 500, {"ok": False, "action": "git_check", "error": b_res.stderr.strip() or "브랜치 조회 실패"}
    branch = _validate_branch_name(b_res.stdout)

    f_res = subprocess.run(
      git_cmd + ["fetch", "--no-tags", "origin", branch],
      capture_output=True, text=True, timeout=30, env=env,
    )
    fetch_out = _truncate_output(((f_res.stdout or "") + "\n" + (f_res.stderr or "")).strip())
    if f_res.returncode != 0:
      return 500, {
        "ok": False,
        "action": "git_check",
        "branch": branch,
        "output": fetch_out,
        "error": f"원격 저장소 조회 실패 (exit {f_res.returncode})",
      }

    cnt_res = subprocess.run(
      git_cmd + ["rev-list", "--count", f"HEAD..origin/{branch}"],
      capture_output=True, text=True, timeout=5, env=env,
    )
    behind = int(cnt_res.stdout.strip()) if cnt_res.returncode == 0 and cnt_res.stdout.strip().isdigit() else 0

    log_res = subprocess.run(
      git_cmd + ["log", "--oneline", "-n", "10", f"HEAD..origin/{branch}"],
      capture_output=True, text=True, timeout=5, env=env,
    )
    commits = [line.strip() for line in log_res.stdout.splitlines() if line.strip()] if log_res.returncode == 0 else []
    head_res = subprocess.run(
      git_cmd + ["rev-parse", "--short", "HEAD"],
      capture_output=True, text=True, timeout=5, env=env,
    )
    head_commit = head_res.stdout.strip() if head_res.returncode == 0 else ""
    msg = f"새 업데이트 {behind}건이 있습니다." if behind > 0 else "이미 최신 커밋입니다."
    return 200, {
      "ok": True,
      "action": "git_check",
      "branch": branch,
      "head": head_commit,
      "behind": behind,
      "commits": commits,
      "output": fetch_out or msg,
      "message": msg,
    }
  except ValueError as exc:
    return 400, {"ok": False, "action": "git_check", "error": str(exc)}
  except subprocess.TimeoutExpired:
    return 504, {"ok": False, "action": "git_check", "error": "원격 확인 시간 초과 (네트워크 연결 확인)"}
  except Exception as exc:
    return 500, {"ok": False, "action": "git_check", "error": str(exc)}


def _run_git_pull(repo_path: str) -> tuple[int, dict[str, Any]]:
  env = _safe_git_env()
  git_cmd = _git_base_cmd(repo_path)
  try:
    b_res = subprocess.run(
      git_cmd + ["rev-parse", "--abbrev-ref", "HEAD"],
      capture_output=True, text=True, timeout=5, env=env,
    )
    if b_res.returncode != 0:
      return 500, {"ok": False, "action": "git_pull", "error": b_res.stderr.strip() or "브랜치 조회 실패"}
    branch = _validate_branch_name(b_res.stdout)

    before_res = subprocess.run(
      git_cmd + ["rev-parse", "--short", "HEAD"],
      capture_output=True, text=True, timeout=5, env=env,
    )
    before = before_res.stdout.strip() if before_res.returncode == 0 else ""

    p_res = subprocess.run(
      git_cmd + ["pull", "--ff-only", "origin", branch],
      capture_output=True, text=True, timeout=45, env=env,
    )
    out = _truncate_output(((p_res.stdout or "") + "\n" + (p_res.stderr or "")).strip())

    after_res = subprocess.run(
      git_cmd + ["rev-parse", "--short", "HEAD"],
      capture_output=True, text=True, timeout=5, env=env,
    )
    after = after_res.stdout.strip() if after_res.returncode == 0 else before
    updated = bool(before and after and before != after)

    if p_res.returncode != 0:
      return 500, {
        "ok": False,
        "action": "git_pull",
        "returncode": p_res.returncode,
        "branch": branch,
        "before": before,
        "after": after,
        "updated": updated,
        "output": out,
        "error": f"Git Pull 실패 (exit {p_res.returncode})",
      }

    msg = f"업데이트 완료 ({before} → {after}). 적용을 위해 재부팅을 권장합니다." if updated else f"이미 최신 상태입니다 ({after})."
    return 200, {
      "ok": True,
      "action": "git_pull",
      "returncode": 0,
      "branch": branch,
      "before": before,
      "after": after,
      "updated": updated,
      "output": out,
      "message": msg,
    }
  except ValueError as exc:
    return 400, {"ok": False, "action": "git_pull", "error": str(exc)}
  except subprocess.TimeoutExpired:
    return 504, {"ok": False, "action": "git_pull", "error": "Git Pull 시간 초과 (네트워크 연결 확인)"}
  except Exception as exc:
    return 500, {"ok": False, "action": "git_pull", "error": str(exc)}


GIT_UPDATER_DEFAULTS: dict[str, Any] = {
  "auto_pull": True,
  "auto_reboot_park": True,
  "check_interval_s": 120,
}
PARK_REBOOT_HOLD_S = 5.0


def _get_git_updater_config_path(conf_path: str | None = None) -> str:
  base = conf_path if conf_path is not None else CONF_PATH
  return os.path.join(base, "git_updater.json")


def normalize_git_updater_config(
  raw: dict[str, Any],
  base: dict[str, Any] | None = None,
) -> dict[str, Any]:
  if not isinstance(raw, dict):
    raise ValueError("git_updater config must be a JSON object")
  out = dict(base if base is not None else GIT_UPDATER_DEFAULTS)
  for key in ("auto_pull", "auto_reboot_park"):
    if key in raw:
      val = raw[key]
      if isinstance(val, bool):
        out[key] = val
      elif isinstance(val, int) and val in (0, 1):
        out[key] = bool(val)
      elif isinstance(val, str) and val.strip().lower() in ("1", "true", "0", "false"):
        out[key] = val.strip().lower() in ("1", "true")
      else:
        raise ValueError(f"Invalid boolean for {key}: {val!r}")
  if "check_interval_s" in raw:
    iv = raw["check_interval_s"]
    if isinstance(iv, bool):
      raise ValueError("Invalid check_interval_s")
    try:
      iv_int = int(iv)
    except (TypeError, ValueError) as exc:
      raise ValueError("Invalid check_interval_s") from exc
    out["check_interval_s"] = max(30, min(3600, iv_int))
  return out


def _atomic_write_json_file(path: str, payload: dict[str, Any]) -> None:
  parent = os.path.dirname(os.path.abspath(path))
  if parent:
    os.makedirs(parent, exist_ok=True)
  fd, tmp = tempfile.mkstemp(prefix=".tmp_", suffix=".json", dir=parent or ".")
  try:
    with os.fdopen(fd, "w", encoding="utf-8") as fh:
      json.dump(payload, fh, ensure_ascii=False, indent=2)
      fh.flush()
      os.fsync(fh.fileno())
    os.replace(tmp, path)
    try:
      dir_fd = os.open(parent, os.O_RDONLY)
      try:
        os.fsync(dir_fd)
      finally:
        os.close(dir_fd)
    except (OSError, AttributeError):
      pass
  except Exception:
    try:
      os.unlink(tmp)
    except OSError:
      pass
    raise


def load_git_updater_config(conf_path: str | None = None) -> dict[str, Any]:
  path = _get_git_updater_config_path(conf_path)
  try:
    with open(path, encoding="utf-8") as fh:
      raw = json.load(fh)
    return normalize_git_updater_config(raw, GIT_UPDATER_DEFAULTS)
  except Exception:
    return dict(GIT_UPDATER_DEFAULTS)


def _resolve_git_remote_host(repo_path: str) -> tuple[str, int]:
  try:
    res = subprocess.run(
      _git_base_cmd(repo_path) + ["remote", "get-url", "origin"],
      capture_output=True, text=True, timeout=3, env=_safe_git_env(),
    )
    if res.returncode == 0:
      url = res.stdout.strip()
      if "://" in url:
        parsed = urlparse(url)
        if parsed.hostname:
          port = parsed.port or (22 if parsed.scheme == "ssh" else 443)
          return parsed.hostname, port
      elif "@" in url and ":" in url:
        host = url.split("@", 1)[1].split(":", 1)[0].strip()
        if host:
          return host, 22
  except Exception:
    pass
  return "github.com", 443


def _check_internet_online(host: str = "github.com", port: int = 443, timeout: float = 3.0) -> bool:
  try:
    with socket.create_connection((host, port), timeout=timeout):
      return True
  except OSError:
    return False


def _commits_match(a: str, b: str) -> bool:
  sa, sb = (a or "").strip(), (b or "").strip()
  if not sa or not sb:
    return False
  if sa == sb:
    return True
  return min(len(sa), len(sb)) >= 7 and (sa.startswith(sb) or sb.startswith(sa))


class GitAutoUpdater:
  """Background internet-triggered Git auto-pull + P-gear-only safe auto-reboot manager."""

  def __init__(
    self,
    *,
    conf_path: str | None = None,
    params: Any,
    repo_path: str,
    action_lock: threading.Lock,
    write_lock: threading.Lock,
    summary_collector: Any,
    check_online_fn: Any | None = None,
    git_check_fn: Any | None = None,
    git_pull_fn: Any | None = None,
    git_info_fn: Any | None = None,
    park_hold_target_s: float = PARK_REBOOT_HOLD_S,
  ) -> None:
    self.conf_path = conf_path
    self.params = params
    self.repo_path = repo_path
    self.action_lock = action_lock
    self.write_lock = write_lock
    self.summary_collector = summary_collector
    self._check_online_fn = check_online_fn
    self._git_check_fn = git_check_fn or _run_git_check
    self._git_pull_fn = git_pull_fn or _run_git_pull
    self._git_info_fn = git_info_fn or _get_git_info
    self.park_hold_target_s = max(1.0, float(park_hold_target_s))

    self._lock = threading.RLock()
    self._stop_event = threading.Event()
    self._wake_event = threading.Event()
    self._thread: threading.Thread | None = None
    self._config = load_git_updater_config(conf_path)
    self._remote_host, self._remote_port = _resolve_git_remote_host(repo_path)

    boot_info = self._git_info_fn(repo_path)
    self._boot_commit = str((boot_info or {}).get("commit", "") or "")
    self._head_commit = self._boot_commit
    self._online = False
    self._prev_online = False
    self._busy = False
    self._pending_reboot = False
    self._auto_reboot_armed = False
    self._reboot_requested = False
    self._park_since_mono: float | None = None
    self._park_hold_s = 0.0
    self._behind = 0
    self._commits: list[str] = []
    self._last_check_ts = 0.0
    self._last_pull_ts = 0.0
    self._last_message = ""
    self._last_error = ""
    self._last_output = ""
    self._force_check = False

  def start(self) -> None:
    with self._lock:
      if self._thread is not None and self._thread.is_alive():
        return
      self._stop_event.clear()
      self._wake_event.clear()
      self._thread = threading.Thread(target=self._run_loop, name="git_auto_updater", daemon=True)
      self._thread.start()

  def stop(self) -> None:
    self._stop_event.set()
    self._wake_event.set()
    th = self._thread
    if th is not None and th.is_alive():
      th.join(timeout=2.0)

  def get_config(self) -> dict[str, Any]:
    with self._lock:
      return dict(self._config)

  def update_config(self, updates: dict[str, Any]) -> dict[str, Any]:
    with self._lock:
      arm_override = updates.get("auto_reboot_armed")
      check_now = bool(updates.get("check_now", False))
      cfg_keys = {k: v for k, v in updates.items() if k in GIT_UPDATER_DEFAULTS}
      if cfg_keys:
        merged = normalize_git_updater_config(cfg_keys, self._config)
        _atomic_write_json_file(_get_git_updater_config_path(self.conf_path), merged)
        prev_auto_pull = self._config["auto_pull"]
        prev_auto_reboot = self._config["auto_reboot_park"]
        self._config = merged
        if not merged["auto_reboot_park"]:
          self._auto_reboot_armed = False
          self._park_since_mono = None
          self._park_hold_s = 0.0
        elif (not prev_auto_reboot) and merged["auto_reboot_park"] and self._pending_reboot:
          self._auto_reboot_armed = True
        if (not prev_auto_pull) and merged["auto_pull"]:
          self._force_check = True
      if arm_override is not None:
        armed = bool(arm_override)
        self._auto_reboot_armed = armed and self._pending_reboot
        if not self._auto_reboot_armed:
          self._park_since_mono = None
          self._park_hold_s = 0.0
      if check_now:
        self._force_check = True
      out = self.get_payload()
    self._wake_event.set()
    return out

  def sync_head_commit(self, current_commit: str | None = None) -> bool:
    """Sync on-disk HEAD commit and detect external (e.g. SSH) git pulls."""
    head = (current_commit or "").strip() if current_commit is not None else ""
    if not head:
      try:
        info = self._git_info_fn(self.repo_path) or {}
        head = str(info.get("commit", "") or "").strip()
      except Exception:
        head = ""
    if not head:
      return False
    with self._lock:
      self._head_commit = head
      if not self._boot_commit:
        self._boot_commit = head
        return False
      if not _commits_match(self._boot_commit, self._head_commit):
        if not self._pending_reboot:
          self._pending_reboot = True
          self._auto_reboot_armed = bool(self._config.get("auto_reboot_park", True))
          self._park_since_mono = None
          self._park_hold_s = 0.0
          if (not self._last_message) or ("이미 최신" in self._last_message):
            self._last_message = f"외부 업데이트 감지 ({self._boot_commit} → {self._head_commit}). 적용을 위해 재부팅이 필요합니다."
        return True
      if self._pending_reboot and not self._reboot_requested:
        self._pending_reboot = False
        self._auto_reboot_armed = False
        self._park_since_mono = None
        self._park_hold_s = 0.0
      return False

  def record_manual_check(self, payload: dict[str, Any]) -> None:
    head = str(payload.get("head", "") or "").strip()
    if payload.get("ok"):
      self.sync_head_commit(head or None)
    with self._lock:
      self._last_check_ts = time.time()
      if payload.get("ok"):
        self._online = True
        self._behind = int(payload.get("behind", 0) or 0)
        self._commits = list(payload.get("commits") or [])
        msg = str(payload.get("message", "") or "")
        if self._pending_reboot and self._behind == 0 and "이미 최신" in msg:
          self._last_message = f"업데이트 반영됨 ({self._boot_commit} → {self._head_commit}). 적용을 위해 재부팅이 필요합니다."
        else:
          self._last_message = msg
        self._last_output = str(payload.get("output", "") or "")
        self._last_error = ""
      else:
        self._last_error = str(payload.get("error", "") or "")
        self._last_output = str(payload.get("output", "") or "")

  def record_manual_pull(self, payload: dict[str, Any]) -> None:
    with self._lock:
      self._last_check_ts = time.time()
      if payload.get("ok"):
        self._online = True
        self._behind = 0
        self._commits = []
        self._last_error = ""
        self._last_output = str(payload.get("output", "") or "")
        after = str(payload.get("after", "") or "")
        if after:
          self._head_commit = after
        if payload.get("updated") or (self._boot_commit and self._head_commit and not _commits_match(self._boot_commit, self._head_commit)):
          self._last_pull_ts = time.time()
          self._pending_reboot = True
          self._auto_reboot_armed = bool(self._config.get("auto_reboot_park", True))
          self._park_since_mono = None
          self._park_hold_s = 0.0
        self._last_message = str(payload.get("message", "") or "")
      else:
        self._last_error = str(payload.get("error", "") or "")
        self._last_output = str(payload.get("output", "") or "")
    self._wake_event.set()

  def get_payload(self) -> dict[str, Any]:
    with self._lock:
      return {
        "config": dict(self._config),
        "status": {
          "online": self._online,
          "busy": self._busy,
          "boot_commit": self._boot_commit,
          "head_commit": self._head_commit,
          "pending_reboot": self._pending_reboot,
          "auto_reboot_armed": self._auto_reboot_armed,
          "reboot_requested": self._reboot_requested,
          "park_hold_s": round(self._park_hold_s, 1),
          "park_hold_target_s": self.park_hold_target_s,
          "behind": self._behind,
          "commits": list(self._commits),
          "last_check_ts": round(self._last_check_ts, 1) if self._last_check_ts > 0 else 0,
          "last_pull_ts": round(self._last_pull_ts, 1) if self._last_pull_ts > 0 else 0,
          "last_message": self._last_message,
          "last_error": self._last_error,
          "last_output": self._last_output,
        },
      }

  def _is_online(self) -> bool:
    if self._check_online_fn is not None:
      return bool(self._check_online_fn())
    return _check_internet_online(self._remote_host, self._remote_port, timeout=3.0)

  def run_auto_check_and_pull(self) -> dict[str, Any]:
    """Run one background check + auto-pull cycle if action_lock is free."""
    if not self.action_lock.acquire(blocking=False):
      return {"skipped": True, "reason": "busy"}
    with self._lock:
      self._busy = True
    try:
      st_chk, p_chk = self._git_check_fn(self.repo_path)
      self.record_manual_check(p_chk)
      if st_chk == 200 and p_chk.get("ok") and int(p_chk.get("behind", 0) or 0) > 0:
        st_pull, p_pull = self._git_pull_fn(self.repo_path)
        self.record_manual_pull(p_pull)
        if st_pull == 200 and p_pull.get("ok") and p_pull.get("updated"):
          cloudlog.warning(
            f"git_auto_updater: auto-pulled {p_pull.get('before', '')} -> {p_pull.get('after', '')} "
            f"(auto_reboot_park={self._config.get('auto_reboot_park', True)})"
          )
        return p_pull
      return p_chk
    except Exception as exc:
      with self._lock:
        self._last_error = str(exc)
      return {"ok": False, "error": str(exc)}
    finally:
      with self._lock:
        self._busy = False
      self.action_lock.release()

  def evaluate_park_reboot(self, now_mono: float | None = None) -> bool:
    """Trigger DoReboot strictly when pending_reboot + armed + vehicle stably parked in P gear."""
    now = time.monotonic() if now_mono is None else float(now_mono)
    with self._lock:
      if (not self._pending_reboot) or (not self._auto_reboot_armed) or (not self._config.get("auto_reboot_park", True)):
        self._park_since_mono = None
        self._park_hold_s = 0.0
        return False
      if self._reboot_requested or self._busy:
        return False

    veh = self.summary_collector.get_live_vehicle_state() if self.summary_collector is not None else {}
    fresh = bool(veh.get("updated_mono", 0.0) > 0.0 and (now - float(veh.get("updated_mono", 0.0))) <= 3.5)
    safe_park = (
      bool(veh.get("onroad", False))
      and bool(veh.get("car_alive", False))
      and fresh
      and str(veh.get("gear", "")) == "P"
      and float(veh.get("v_ego", 99.0)) < 0.2
      and not bool(veh.get("engaged", True))
    )

    with self._lock:
      if not safe_park:
        self._park_since_mono = None
        self._park_hold_s = 0.0
        return False
      if self._park_since_mono is None:
        self._park_since_mono = now
        self._park_hold_s = 0.0
        return False
      self._park_hold_s = max(0.0, now - self._park_since_mono)
      if self._park_hold_s < self.park_hold_target_s:
        return False

    if not self.action_lock.acquire(blocking=False):
      return False
    try:
      with self._lock:
        if (not self._pending_reboot) or (not self._auto_reboot_armed) or self._reboot_requested:
          return False
      try:
        if self.summary_collector is not None:
          self.summary_collector.save_current_snapshot()
      except Exception:
        pass
      with self.write_lock:
        self.params.put_bool("DoReboot", True, block=True)
      with self._lock:
        self._reboot_requested = True
        self._last_message = "기어 P단 정차 확인 → 업데이트 적용을 위해 자동 재부팅을 시작합니다."
      cloudlog.warning("git_auto_updater: P-gear safe auto-reboot triggered")
      return True
    finally:
      self.action_lock.release()

  def _run_loop(self) -> None:
    boot_mono = time.monotonic()
    last_net_probe = -100.0
    last_auto_check = -10000.0
    last_head_sync = -100.0
    first_check_done = False

    while not self._stop_event.is_set():
      try:
        now = time.monotonic()
        if (now - last_head_sync) >= 30.0:
          self.sync_head_commit()
          last_head_sync = now
        cfg = self.get_config()

        if cfg.get("auto_pull", True):
          with self._lock:
            force_now = self._force_check
            self._force_check = False
            was_online = self._online

          probe_interval = 30.0 if was_online else 15.0
          if force_now or (now - last_net_probe) >= probe_interval:
            online_now = self._is_online()
            last_net_probe = now
            with self._lock:
              self._prev_online = self._online
              self._online = online_now
            became_online = online_now and (not was_online)
          else:
            online_now = was_online
            became_online = False

          interval = float(cfg.get("check_interval_s", 120))
          boot_ready = first_check_done or ((now - boot_mono) >= 10.0)
          due_periodic = online_now and boot_ready and ((now - last_auto_check) >= interval)
          if online_now and (force_now or became_online or due_periodic):
            res = self.run_auto_check_and_pull()
            if not res.get("skipped"):
              last_auto_check = time.monotonic()
              first_check_done = True

        self.evaluate_park_reboot(time.monotonic())
      except Exception:
        cloudlog.exception("git_auto_updater loop error")

      self._wake_event.wait(1.0)
      self._wake_event.clear()


AGY_LIVE_DEFAULTS: dict[str, Any] = {
  "enabled": False,
  "server_url": os.environ.get("NPILOT_AGY_SERVER_URL", "http://100.93.116.4:8800"),
  "auto_interval_min": 0,
  "onroad_only": True,
}
_SAFE_AGY_ID_RE = re.compile(r"^[A-Za-z0-9_-]{1,64}$")


def _get_agy_live_config_path(conf_path: str | None = None) -> str:
  base = conf_path if conf_path is not None else CONF_PATH
  return os.path.join(base, "agy_live.json")


def _normalize_agy_server_url(raw: Any, fallback: str) -> str:
  val = str(raw or "").strip().rstrip("/")
  if not val:
    return fallback
  if len(val) > 200 or any(ch.isspace() for ch in val) or "@" in val:
    raise ValueError("올바르지 않은 AGY 서버 주소입니다")
  parsed = urlparse(val)
  if parsed.scheme not in ("http", "https") or not parsed.hostname:
    raise ValueError("AGY 서버 주소는 http:// 또는 https:// 형식이어야 합니다")
  netloc = parsed.hostname
  if parsed.port is not None:
    netloc = f"{netloc}:{parsed.port}"
  base_path = parsed.path.rstrip("/")
  return f"{parsed.scheme}://{netloc}{base_path}"


def normalize_agy_live_config(raw: Any, base: dict[str, Any] | None = None) -> dict[str, Any]:
  cur = dict(AGY_LIVE_DEFAULTS)
  if isinstance(base, dict):
    cur.update(base)
  if not isinstance(raw, dict):
    return cur
  if "enabled" in raw:
    cur["enabled"] = bool(raw["enabled"])
  if "server_url" in raw:
    cur["server_url"] = _normalize_agy_server_url(raw["server_url"], cur["server_url"])
  if "auto_interval_min" in raw:
    try:
      iv = int(raw["auto_interval_min"])
    except (TypeError, ValueError):
      iv = 0
    cur["auto_interval_min"] = iv if iv in (0, 3, 5, 10) else 0
  if "onroad_only" in raw:
    cur["onroad_only"] = bool(raw["onroad_only"])
  return cur


def load_agy_live_config(conf_path: str | None = None) -> dict[str, Any]:
  path = _get_agy_live_config_path(conf_path)
  try:
    with open(path, encoding="utf-8") as fh:
      raw = json.load(fh)
    return normalize_agy_live_config(raw, AGY_LIVE_DEFAULTS)
  except Exception:
    return dict(AGY_LIVE_DEFAULTS)


class AgyLiveBridge:
  """Opt-in zero-overhead HTTP bridge from Comma 4 nPilot Web (:8080) to external AGY Server (:8800)."""

  def __init__(self, conf_path: str | None = None) -> None:
    self.conf_path = conf_path
    self._lock = threading.RLock()
    self._config = load_agy_live_config(conf_path)

  def get_config(self) -> dict[str, Any]:
    with self._lock:
      return dict(self._config)

  def is_enabled(self) -> bool:
    with self._lock:
      return bool(self._config.get("enabled", False))

  def update_config(
    self, updates: dict[str, Any], *, sync_remote: bool = True
  ) -> tuple[dict[str, Any], bool, str]:
    with self._lock:
      merged = normalize_agy_live_config(updates, self._config)
      _atomic_write_json_file(_get_agy_live_config_path(self.conf_path), merged)
      self._config = merged
      cfg = dict(self._config)

    if not sync_remote:
      return cfg, True, ""

    synced = False
    sync_error = ""
    try:
      status, _ = self.request_json(
        "POST",
        "/api/settings",
        body={
          "live_agy_enabled": "1" if cfg["enabled"] else "0",
          "live_tune_auto_min": str(cfg["auto_interval_min"]),
          "live_tune_onroad_only": "1" if cfg["onroad_only"] else "0",
          "_from_comma": True,
        },
        timeout=3.0,
        require_enabled=False,
      )
      synced = 200 <= status < 300
      if not synced:
        sync_error = f"HTTP {status}"
    except Exception as exc:
      sync_error = str(exc)
    return cfg, synced, sync_error

  def request_json(
    self,
    method: str,
    path: str,
    *,
    query: dict[str, str] | None = None,
    body: dict[str, Any] | None = None,
    timeout: float = 5.0,
    require_enabled: bool = True,
  ) -> tuple[int, dict[str, Any]]:
    cfg = self.get_config()
    if require_enabled and not cfg.get("enabled"):
      return 409, {"ok": False, "error": "실시간 AGY 채팅·주행튜닝 분석 옵션이 꺼져 있습니다."}
    base = str(cfg.get("server_url") or AGY_LIVE_DEFAULTS["server_url"]).rstrip("/")
    url = f"{base}{path}"
    if query:
      url += "?" + urlencode(query)
    data = json.dumps(body, ensure_ascii=False).encode("utf-8") if body is not None else None
    headers = {"Accept": "application/json"}
    if data is not None:
      headers["Content-Type"] = "application/json"
    req = UrlRequest(url, data=data, headers=headers, method=method.upper())
    try:
      with urlopen(req, timeout=timeout) as resp:
        raw = resp.read().decode("utf-8", errors="replace")
        parsed = json.loads(raw) if raw.strip() else {"ok": True}
        return int(resp.status), parsed if isinstance(parsed, dict) else {"ok": True, "data": parsed}
    except HTTPError as exc:
      raw = ""
      try:
        raw = exc.read().decode("utf-8", errors="replace")
      except Exception:
        pass
      try:
        parsed = json.loads(raw) if raw.strip() else {}
      except json.JSONDecodeError:
        parsed = {}
      err_msg = parsed.get("detail") or parsed.get("error") or f"AGY 서버 오류 (HTTP {exc.code})"
      return int(exc.code), {"ok": False, "error": str(err_msg), **({"detail": parsed} if parsed else {})}
    except (URLError, TimeoutError, OSError) as exc:
      return 502, {"ok": False, "reachable": False, "error": f"AGY 서버({base}) 연결 실패: {exc}"}


_SCC_MODE_LABELS = {
  0: "자동 감지",
  1: "SCC0 강제",
  2: "SCC2 강제",
}

_SCC_REASON_LABELS = {
  "forced_scc0": "사용자 강제 (Bus 0)",
  "forced_scc2": "사용자 강제 (Bus 2)",
  "canfd_auto_scc2_0x1a0_cam": "CAN-FD 0x1A0 · Bus 2",
  "canfd_auto_scc2_0x1a0_cam_only": "CAN-FD 0x1A0 · Bus 2",
  "canfd_auto_scc0_0x1a0_ecan": "CAN-FD 0x1A0 · ECAN",
  "can_auto_scc2_0x420_bus2": "CAN 0x420 · Bus 2",
  "can_auto_scc0_0x420_bus0": "CAN 0x420 · Bus 0",
  "legacy_param_scc2": "구형 SccOnBus2 설정",
  "canfd_model_default_scc2": "차종 기본값 (SCC2)",
  "can_model_default_scc2": "차종 기본값 (SCC2)",
  "canfd_model_default_scc0": "차종 기본값 (SCC0)",
  "can_model_default_scc0": "차종 기본값 (SCC0)",
}


def _read_car_params_summary(params: Any) -> dict[str, Any]:
  empty = {
    "present": False,
    "source": "",
    "fingerprint": "",
    "scc_bus": None,
    "flags": 0,
    "passive": False,
    "dashcam_only": False,
  }
  for key in ("CarParams", "CarParamsPersistent"):
    try:
      raw_cp = params.get(key)
    except Exception:
      raw_cp = None
    if not raw_cp:
      continue
    if isinstance(raw_cp, dict):
      return {
        "present": True,
        "source": key,
        "fingerprint": str(raw_cp.get("carFingerprint") or ""),
        "scc_bus": int(raw_cp["sccBus"]) if raw_cp.get("sccBus") is not None else None,
        "flags": int(raw_cp.get("flags") or 0),
        "passive": bool(raw_cp.get("passive", False)),
        "dashcam_only": bool(raw_cp.get("dashcamOnly", False)),
      }
    if isinstance(raw_cp, (bytes, bytearray)):
      try:
        from opendbc.car import structs
        with structs.CarParams.from_bytes(bytes(raw_cp)) as cp:
          return {
            "present": True,
            "source": key,
            "fingerprint": str(cp.carFingerprint),
            "scc_bus": int(cp.sccBus),
            "flags": int(cp.flags),
            "passive": bool(cp.passive),
            "dashcam_only": bool(cp.dashcamOnly),
          }
      except Exception:
        continue
  return empty


def _parse_car_fingerprints(params: Any) -> dict[int, dict[int, int]]:
  try:
    raw = params.get("CarFingerprints")
  except Exception:
    return {}
  if not raw:
    return {}
  try:
    txt = raw.decode("utf-8", errors="ignore") if isinstance(raw, (bytes, bytearray)) else str(raw)
    data = json.loads(txt)
  except Exception:
    return {}
  if not isinstance(data, dict):
    return {}
  out: dict[int, dict[int, int]] = {}
  for bus_k, msgs in data.items():
    try:
      bus_idx = int(bus_k)
    except (TypeError, ValueError):
      continue
    if not isinstance(msgs, dict):
      continue
    parsed_msgs: dict[int, int] = {}
    for addr_k, length in msgs.items():
      try:
        parsed_msgs[int(addr_k)] = int(length)
      except (TypeError, ValueError):
        continue
    out[bus_idx] = parsed_msgs
  return out


def _get_scc_bus_status(
  params: Any,
  conf_path: str | None,
  cp_info: dict[str, Any] | None = None,
) -> dict[str, Any]:
  cp = cp_info if cp_info is not None else _read_car_params_summary(params)
  try:
    raw_mode = int(round(float(ntune_read_group(GroupType.SCC, conf_path).get("sccBusMode", 0.0))))
  except Exception:
    raw_mode = 0
  mode = raw_mode if raw_mode in (0, 1, 2) else 0
  mode_label = _SCC_MODE_LABELS[mode]
  try:
    legacy_scc_on_bus2 = bool(params.get_bool("SccOnBus2"))
  except Exception:
    legacy_scc_on_bus2 = False

  fp = _parse_car_fingerprints(params)
  flags = int(cp.get("flags") or 0)
  detected_bus = 2 if (mode == 2 or (mode == 0 and legacy_scc_on_bus2)) else 0
  reason = "forced_scc2" if mode == 2 else ("forced_scc0" if mode == 1 else "legacy_param_scc2" if legacy_scc_on_bus2 else "can_model_default_scc0")

  try:
    from opendbc.car.hyundai.interface import detect_hyundai_scc_bus
    from opendbc.car.hyundai.values import HyundaiFlags
    if not cp.get("present") and fp:
      is_canfd_fp = any(
        any(ln > 8 or addr == 0x1A0 for addr, ln in msgs.items())
        for bus_idx, msgs in fp.items()
        if bus_idx in (0, 1, 2, 4, 5, 6)
      )
      if is_canfd_fp:
        flags |= int(HyundaiFlags.CANFD)
    detected_bus, _, reason = detect_hyundai_scc_bus(
      flags,
      cp.get("fingerprint") or "",
      fp,
      scc_bus_mode=mode,
      scc_on_bus2_legacy=legacy_scc_on_bus2,
      docs=False,
    )
  except Exception:
    pass

  reason_label = _SCC_REASON_LABELS.get(reason, reason)
  active_bus = cp.get("scc_bus")
  shown_bus = active_bus if (cp.get("present") and active_bus in (0, 2) and mode == 0 and not fp) else detected_bus
  return {
    "mode": mode,
    "mode_label": mode_label,
    "active_bus": active_bus,
    "detected_bus": detected_bus,
    "detected_reason": reason,
    "detected_reason_label": reason_label,
    "legacy_scc_on_bus2": legacy_scc_on_bus2,
    "summary": f"{mode_label} · SCC{shown_bus} ({reason_label})",
  }


def _get_dashcam_status(
  params: Any,
  veh: dict[str, Any],
  cp_info: dict[str, Any] | None = None,
) -> dict[str, Any]:
  onroad = _is_onroad(params)
  try:
    op_raw = params.get_bool("OpenpilotEnabledToggle")
    op_enabled = True if op_raw is None else bool(op_raw)
  except Exception:
    op_enabled = True
  dashcam_enabled = not op_enabled
  cp = cp_info if cp_info is not None else _read_car_params_summary(params)
  cp_live = bool(cp.get("present") and cp.get("source") == "CarParams")
  active_passive = bool(cp.get("passive")) if (onroad and cp_live) else dashcam_enabled
  dashcam_only = bool(onroad and cp_live and cp.get("dashcam_only"))
  switching = bool(onroad and cp_live and (active_passive != dashcam_enabled))

  can_toggle = True
  blocked_reason = ""
  if onroad:
    updated_mono = float(veh.get("updated_mono", 0.0) or 0.0)
    age_s = (time.monotonic() - updated_mono) if updated_mono > 0.0 else 999.0
    car_alive = bool(veh.get("car_alive", False))
    v_ego = abs(float(veh.get("v_ego", 99.0)))
    standstill = bool(veh.get("standstill", False))
    engaged = bool(veh.get("engaged", False))
    if dashcam_only and dashcam_enabled:
      can_toggle = False
      blocked_reason = "미지원 차량(dashcamOnly)은 대시캠 모드를 해제할 수 없습니다."
    elif engaged:
      can_toggle = False
      blocked_reason = "주행 보조(크루즈)를 먼저 해제한 뒤 정차 상태에서 전환하세요."
    elif not car_alive or age_s > 3.0:
      can_toggle = False
      blocked_reason = "차량 속도 신호 대기 중 — 완전 정차(0 km/h) 확인 후 전환 가능합니다."
    elif v_ego > 0.5 or not standstill:
      can_toggle = False
      blocked_reason = "주행 중에는 전환할 수 없습니다. 정차(0 km/h) 후 전환하세요."

  return {
    "enabled": dashcam_enabled,
    "active": active_passive,
    "switching": switching,
    "dashcam_only": dashcam_only,
    "can_toggle": can_toggle,
    "blocked_reason": blocked_reason,
  }


def _pending_params_path(conf_path: str | None) -> str | None:
  return os.path.join(conf_path, "pending_reboot_params.json") if conf_path else None


def _safe_read_pending_reboot_params(conf_path: str | None = None) -> dict[str, Any]:
  try:
    from openpilot.selfdrive.controls.ntune import read_pending_reboot_params
    return read_pending_reboot_params(path=_pending_params_path(conf_path))
  except Exception:
    return {}


def _build_state_payload(server: "NTuneWebServer") -> dict[str, Any]:
  ip = get_local_ip()
  port = server.bind_port
  selected_car = _read_selected_car(server.params)
  veh = server.summary_collector.get_live_vehicle_state()
  cp_info = _read_car_params_summary(server.params)
  git_info = _get_git_info(server.repo_path)
  server.git_updater.sync_head_commit(git_info.get("commit"))
  return {
    "device": {
      "ip": ip,
      "port": port,
      "url": get_web_url(port),
      "onroad": _is_onroad(server.params),
      "selected_car": selected_car,
      "car_is_ev4": "EV4" in selected_car.upper(),
      "gear": str(veh.get("gear", "") or ""),
      "v_kph": round(float(veh.get("v_ego", 0.0)) * 3.6, 1),
      "engaged": bool(veh.get("engaged", False)),
      "car_alive": bool(veh.get("car_alive", False)),
      "scc_bus": _get_scc_bus_status(server.params, server.conf_path, cp_info),
      "dashcam": _get_dashcam_status(server.params, veh, cp_info),
    },
    "system": {
      "git": git_info,
      "git_updater": server.git_updater.get_payload(),
      "agy_live": server.agy_bridge.get_config(),
      "calibration": _get_calibration_info(server.params),
      "storage": _get_storage_info(),
      "health": _get_system_health(),
    },
    "car_options": _load_hkg_cars(server.params),
    "groups": NTUNE_GROUPS,
    "schema": NTUNE_SCHEMA,
    "ntune": _read_all_ntune(server.conf_path),
    "params_schema": WEB_PARAMS_SCHEMA,
    "params": _read_web_params(server.params),
    "pending_reboot_params": _safe_read_pending_reboot_params(server.conf_path),
  }


# Modular web UI assets are served from web_static/ (index.html, hud.html, recovery.html, css/*, js/*)


class NTuneWebServer(ThreadingHTTPServer):
  allow_reuse_address = True
  daemon_threads = True
  request_queue_size = 16

  def __init__(
    self,
    server_address: tuple[str, int],
    RequestHandlerClass,
    *,
    conf_path: str | None = None,
    params: Any | None = None,
    repo_path: str | None = None,
    start_collector: bool = False,
  ):
    self.conf_path = conf_path
    self.params = params if params is not None else Params()
    self.repo_path = repo_path if repo_path is not None else BASEDIR
    self.write_lock = threading.Lock()
    self.action_lock = threading.Lock()
    self._last_dashcam_cycle_mono: float = 0.0
    self.summary_dir = get_summary_dir(self.conf_path)
    self.compare_dir = get_compare_dir(self.conf_path)
    self.summary_collector = DriveSummaryCollector(
      conf_path=self.conf_path,
      params=self.params,
      repo_path=self.repo_path,
      git_info_fn=_get_git_info,
    )
    self.hud_controller = TurzxHudController(
      conf_path=self.conf_path,
      params=self.params,
      summary_collector=self.summary_collector,
    )
    self.can_lab = Ev4CanLabController(
      repo_path=self.repo_path,
      conf_path=self.conf_path,
    )
    obd_uds_cache = (
      os.path.join(os.path.dirname(os.path.abspath(self.conf_path)), "ev4_bms_uds_cache.json")
      if self.conf_path else EV4_BMS_UDS_CACHE_PATH
    )
    self.obd_controller = Ev4ObdController(
      conf_path=self.conf_path,
      uds_cache_path=obd_uds_cache,
      on_update=lambda _snap: self.hud_controller.notify_obd_update(),
    )
    self.git_updater = GitAutoUpdater(
      conf_path=self.conf_path,
      params=self.params,
      repo_path=self.repo_path,
      action_lock=self.action_lock,
      write_lock=self.write_lock,
      summary_collector=self.summary_collector,
    )
    self.agy_bridge = AgyLiveBridge(conf_path=self.conf_path)
    self.terminal = WebTerminalManager(repo_path=self.repo_path)
    super().__init__(server_address, RequestHandlerClass)
    self.bind_port = int(self.server_address[1])
    if start_collector:
      self.summary_collector.start()
      self.hud_controller.start()
      self.obd_controller.start()
      self.git_updater.start()


_SOUND_PREVIEW_LOCK = threading.Lock()
_ALLOWED_PREVIEW_WAVS: frozenset[str] = frozenset({
  "beep_cutin_left",
  "beep_cutin_right",
  "chime_cutin_left",
  "chime_cutin_right",
  "voice_cutin_left",
  "voice_cutin_right",
  "hkmc_cutin_left",
  "hkmc_cutin_right",
  "hkmc_voice_cutin_left",
  "hkmc_voice_cutin_right",
  "chime_atc_left",
  "chime_atc_right",
  "chime_overtake_start",
  "chime_overtake_return",
  "chime_cits_red",
  "chime_speed_bump",
  "voice_atc_left",
  "voice_atc_right",
  "voice_overtake_start",
  "voice_overtake_return",
  "voice_cits_red",
  "voice_speed_bump",
})


def _resolve_preview_wav_path(key: str) -> str | None:
  k = str(key or "").strip()
  if k not in _ALLOWED_PREVIEW_WAVS:
    return None
  p = os.path.join(BASEDIR, "openpilot/selfdrive/assets/sounds/npilot", f"{k}.wav")
  return p if os.path.isfile(p) else None


def _play_preview_wavs_on_device(keys: list[str], volume_scale: float = 0.65) -> None:
  if not _SOUND_PREVIEW_LOCK.acquire(blocking=False):
    return
  try:
    import numpy as np
    import sounddevice as sd
    vol = max(0.15, min(1.0, float(volume_scale)))
    for idx, k in enumerate(keys[:2]):
      p = _resolve_preview_wav_path(k)
      if not p:
        continue
      with wave.open(p, "rb") as wf:
        sr = wf.getframerate()
        raw = wf.readframes(wf.getnframes())
      arr = (np.frombuffer(raw, dtype=np.int16).astype(np.float32) / 32768.0) * vol
      sd.play(arr, samplerate=sr, blocking=True)
      if idx == 0 and len(keys) > 1:
        time.sleep(0.32)
  except Exception as exc:
    cloudlog.warning(f"ntune_web sound preview failed: {exc}")
  finally:
    _SOUND_PREVIEW_LOCK.release()


def _is_preview_offroad() -> bool:
  try:
    return bool(Params().get_bool("IsOffroad"))
  except Exception:
    return False


class _RequestTooLargeError(ValueError):
  pass


class NTuneWebHandler(BaseHTTPRequestHandler):
  server: NTuneWebServer

  def log_message(self, format: str, *args: Any) -> None:
    return

  def _send_common_headers(self, content_type: str, length: int) -> None:
    self.send_header("Content-Type", content_type)
    self.send_header("Content-Length", str(length))
    self.send_header("Cache-Control", "no-store")
    self.send_header("X-Content-Type-Options", "nosniff")
    self.send_header("Content-Security-Policy", _CSP_HEADER)

  def _send_json(self, status: int, payload: dict[str, Any]) -> None:
    body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
    self.send_response(status)
    self._send_common_headers("application/json; charset=utf-8", len(body))
    self.end_headers()
    self.wfile.write(body)

  def _send_html(self, status: int, html: str, *, send_body: bool = True) -> None:
    body = html.encode("utf-8")
    self.send_response(status)
    self._send_common_headers("text/html; charset=utf-8", len(body))
    self.end_headers()
    if send_body:
      self.wfile.write(body)

  def _read_json_body(self) -> dict[str, Any]:
    raw_len = self.headers.get("Content-Length")
    if raw_len is None:
      raise ValueError("Missing Content-Length")
    try:
      length = int(raw_len)
    except ValueError as exc:
      raise ValueError("Invalid Content-Length") from exc
    if length < 0:
      raise ValueError("Negative Content-Length")
    if length > MAX_BODY_BYTES:
      raise _RequestTooLargeError(f"Body exceeds {MAX_BODY_BYTES} bytes")
    raw = self.rfile.read(length)
    try:
      data = json.loads(raw.decode("utf-8"))
    except Exception as exc:
      raise ValueError("Invalid JSON body") from exc
    if not isinstance(data, dict):
      raise ValueError("JSON body must be an object")
    return data

  def _send_bytes(self, status: int, content_type: str, data: bytes, *, cache_control: str = "no-store", extra_headers: dict[str, str] | None = None, send_body: bool = True) -> None:
    self.send_response(status)
    self.send_header("Content-Type", content_type)
    self.send_header("Content-Length", str(len(data)))
    self.send_header("Cache-Control", cache_control)
    self.send_header("X-Content-Type-Options", "nosniff")
    self.send_header("Content-Security-Policy", _CSP_HEADER)
    if extra_headers:
      for k, v in extra_headers.items():
        self.send_header(k, v)
    self.end_headers()
    if send_body:
      self.wfile.write(data)

  def _send_static_file(self, rel_path: str, *, cache_control: str = "no-cache", send_body: bool = True) -> bool:
    loaded = _load_static_asset(rel_path)
    if loaded is None:
      return False
    raw, gz, etag, ctype = loaded
    inm = (self.headers.get("If-None-Match") or "").strip()
    if inm == etag or (inm.startswith("W/") and inm[2:] == etag):
      self.send_response(304)
      self.send_header("ETag", etag)
      self.send_header("Cache-Control", cache_control)
      self.send_header("Vary", "Accept-Encoding")
      self.end_headers()
      return True
    ae = (self.headers.get("Accept-Encoding") or "").lower()
    use_gz = bool(gz) and ("gzip" in ae)
    payload = gz if use_gz else raw
    extra = {"ETag": etag, "Vary": "Accept-Encoding"}
    if use_gz:
      extra["Content-Encoding"] = "gzip"
    self._send_bytes(200, ctype, payload, cache_control=cache_control, extra_headers=extra, send_body=send_body)
    return True

  def do_HEAD(self) -> None:
    path = urlparse(self.path).path
    if path in ("/", "/index.html"):
      if self._send_static_file("index.html", cache_control="no-cache", send_body=False):
        return
    if path in ("/hud", "/hud/"):
      if self._send_static_file("hud.html", cache_control="no-cache", send_body=False):
        return
    if path in ("/recovery", "/recovery/"):
      if self._send_static_file("recovery.html", cache_control="no-cache", send_body=False):
        return
    if path.startswith("/static/"):
      if self._send_static_file(path[len("/static/"):], cache_control="public, max-age=300", send_body=False):
        return
    if path == "/manifest.json":
      body = json.dumps(_PWA_MANIFEST, ensure_ascii=False).encode("utf-8")
      self._send_bytes(200, "application/manifest+json; charset=utf-8", body, cache_control="no-cache", send_body=False)
      return
    if path == "/sw.js":
      self._send_bytes(200, "application/javascript; charset=utf-8", _PWA_SW_JS.encode("utf-8"), cache_control="no-cache", extra_headers={"Service-Worker-Allowed": "/"}, send_body=False)
      return
    if path == "/icon.svg":
      self._send_bytes(200, "image/svg+xml; charset=utf-8", _PWA_ICON_SVG.encode("utf-8"), cache_control="public, max-age=86400", send_body=False)
      return
    if path in ("/icon-192.png", "/icon-512.png", "/favicon.ico"):
      sz = 512 if "512" in path else 192
      self._send_bytes(200, "image/png", _get_pwa_icon_png(sz), cache_control="public, max-age=86400", send_body=False)
      return
    if path == "/api/health":
      body = json.dumps({"ok": True}).encode("utf-8")
      self.send_response(200)
      self._send_common_headers("application/json; charset=utf-8", len(body))
      self.end_headers()
      return
    self.send_response(404)
    self._send_common_headers("application/json; charset=utf-8", 0)
    self.end_headers()

  def end_headers(self) -> None:
    self._resp_started = True
    super().end_headers()

  def do_GET(self) -> None:
    self._resp_started = False
    try:
      self._dispatch_GET()
    except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, TimeoutError):
      return
    except Exception as exc:
      cloudlog.exception(f"ntune_web GET error on {self.path}: {exc}")
      if not getattr(self, "_resp_started", False):
        try:
          self._send_json(500, {"ok": False, "error": str(exc)})
        except Exception:
          pass

  def _dispatch_GET(self) -> None:
    parsed = urlparse(self.path)
    path = parsed.path
    query = parse_qs(parsed.query)
    if path in ("/", "/index.html"):
      if self._send_static_file("index.html", cache_control="no-cache"):
        return
      self._send_json(500, {"ok": False, "error": "Missing web_static/index.html"})
      return
    if path in ("/hud", "/hud/"):
      if self._send_static_file("hud.html", cache_control="no-cache"):
        return
      self._send_json(500, {"ok": False, "error": "Missing web_static/hud.html"})
      return
    if path in ("/recovery", "/recovery/"):
      if self._send_static_file("recovery.html", cache_control="no-cache"):
        return
      self._send_json(500, {"ok": False, "error": "Missing web_static/recovery.html"})
      return
    if path.startswith("/static/"):
      if self._send_static_file(path[len("/static/"):], cache_control="public, max-age=300"):
        return
      self._send_json(404, {"ok": False, "error": "Static asset not found"})
      return
    if path == "/manifest.json":
      body = json.dumps(_PWA_MANIFEST, ensure_ascii=False).encode("utf-8")
      self._send_bytes(200, "application/manifest+json; charset=utf-8", body, cache_control="no-cache")
      return
    if path == "/sw.js":
      self._send_bytes(200, "application/javascript; charset=utf-8", _PWA_SW_JS.encode("utf-8"), cache_control="no-cache", extra_headers={"Service-Worker-Allowed": "/"})
      return
    if path == "/icon.svg":
      self._send_bytes(200, "image/svg+xml; charset=utf-8", _PWA_ICON_SVG.encode("utf-8"), cache_control="public, max-age=86400")
      return
    if path in ("/icon-192.png", "/icon-512.png"):
      sz = 192 if "192" in path else 512
      self._send_bytes(200, "image/png", _get_pwa_icon_png(sz), cache_control="public, max-age=86400")
      return
    if path == "/favicon.ico":
      self._send_bytes(200, "image/png", _get_pwa_icon_png(192), cache_control="public, max-age=86400")
      return
    if path == "/api/health":
      self._send_json(200, {"ok": True})
      return
    if path == "/api/discover_info":
      self._send_json(200, _build_discover_payload(self.server))
      return
    if path == "/api/state":
      self._send_json(200, _build_state_payload(self.server))
      return
    if path == "/api/drive_summary":
      live = self.server.summary_collector.get_live_summary()
      summaries = list_summaries(self.server.summary_dir)
      self._send_json(200, {"ok": True, "live_active": live is not None, "live": live, "summaries": summaries})
      return
    if path == "/api/drive_summary/latest":
      self._handle_drive_summary_latest()
      return
    if path == "/api/drive_summary/item":
      name = (query.get("name") or [""])[0]
      self._handle_drive_summary_item(name)
      return
    if path == "/api/drive_compare":
      live = self.server.summary_collector.get_live_compare()
      logs = list_compare_logs(self.server.compare_dir)
      self._send_json(200, {"ok": True, "live_active": live is not None, "live": live, "logs": logs})
      return
    if path == "/api/drive_compare/latest":
      self._handle_drive_compare_latest()
      return
    if path == "/api/drive_compare/item":
      name = (query.get("name") or [""])[0]
      self._handle_drive_compare_item(name)
      return
    if path == "/api/drive_compare/aggregate":
      self._handle_drive_compare_aggregate(query)
      return
    if path == "/api/tune_advisor":
      self._handle_tune_advisor(query)
      return
    if path == "/api/diag/features":
      try:
        days = max(1, min(14, int((query.get("days") or ["3"])[0])))
      except Exception:
        days = 3
      from openpilot.selfdrive.controls.neokii.analyze_ev4_diag import summarize_diag_logs
      self._send_json(200, {"ok": True, **summarize_diag_logs(days=days)})
      return
    if path == "/api/hud":
      self._send_json(
        200,
        {
          "ok": True,
          "config": self.server.hud_controller.get_config(),
          "status": self.server.hud_controller.get_status(),
        },
      )
      return
    if path == "/api/hud/preview.jpg":
      self._handle_hud_preview()
      return
    if path == "/api/hud/stream.mjpg":
      self._handle_hud_stream(query)
      return
    if path == "/api/battery":
      self._send_json(200, {"ok": True, **self.server.hud_controller.get_battery_payload()})
      return
    if path == "/api/obd/status":
      poll_result = None
      if (query.get("refresh") or [""])[0] in ("1", "true") and hasattr(self.server.obd_controller, "request_manual_poll"):
        try:
          poll_result = self.server.obd_controller.request_manual_poll()
        except Exception as exc:
          poll_result = {"ok": False, "error": str(exc)}
      payload = {"ok": True, **self.server.obd_controller.get_status()}
      if poll_result is not None:
        payload["poll_result"] = poll_result
      self._send_json(200, payload)
      return
    if path == "/api/obd/logs":
      self._send_json(200, {"ok": True, **self.server.obd_controller.list_logs()})
      return
    if path == "/api/obd/logs/inspect":
      name = (query.get("name") or [""])[0]
      try:
        self._send_json(200, {"ok": True, **self.server.obd_controller.inspect_log(name)})
      except ValueError as exc:
        self._send_json(400, {"ok": False, "error": str(exc)})
      except FileNotFoundError:
        self._send_json(404, {"ok": False, "error": "OBD log not found"})
      except Exception as exc:
        self._send_json(500, {"ok": False, "error": str(exc)})
      return
    if path == "/api/obd/logs/download":
      name = (query.get("name") or [""])[0]
      try:
        raw_bytes, ctype = self.server.obd_controller.read_log_bytes(name)
        safe_fn = os.path.basename(name)
        self._send_bytes(
          200,
          ctype,
          raw_bytes,
          extra_headers={"Content-Disposition": f'attachment; filename="{safe_fn}"'},
        )
      except ValueError as exc:
        self._send_json(400, {"ok": False, "error": str(exc)})
      except FileNotFoundError:
        self._send_json(404, {"ok": False, "error": "OBD log not found"})
      except Exception as exc:
        self._send_json(500, {"ok": False, "error": str(exc)})
      return
    if path == "/api/sound/wav":
      wav_key = (query.get("key") or [""])[0]
      wav_path = _resolve_preview_wav_path(wav_key)
      if not wav_path:
        self._send_json(404, {"ok": False, "error": "Sound not found"})
        return
      try:
        with open(wav_path, "rb") as wf:
          data = wf.read()
        self._send_bytes(200, "audio/wav", data, cache_control="public, max-age=3600")
      except OSError:
        self._send_json(500, {"ok": False, "error": "Failed to read sound"})
      return
    if path == "/api/ev4_adas":
      self._send_json(200, {"ok": True, **self.server.hud_controller.get_adas_navi_payload()})
      return
    if path == "/api/dynamic_gap":
      dyn_shm = read_ev4_dynamic_gap_shm()
      live_sum = self.server.summary_collector.get_live_summary()
      latest_name = ""
      latest_gf = None
      latest_fca = None
      try:
        items = list_summaries(self.server.summary_dir)
        if items:
          latest_name = str(items[0].get("name") or "")
          if latest_name:
            latest_data = read_summary(self.server.summary_dir, latest_name)
            latest_gf = latest_data.get("gap_feedback")
            latest_fca = latest_data.get("fca_aeb")
      except Exception:
        pass
      self._send_json(
        200,
        {
          "ok": True,
          "live": dyn_shm,
          "live_gap_feedback": live_sum.get("gap_feedback") if isinstance(live_sum, dict) else None,
          "live_fca_aeb": live_sum.get("fca_aeb") if isinstance(live_sum, dict) else None,
          "latest_summary_name": latest_name,
          "latest_gap_feedback": latest_gf,
          "latest_fca_aeb": latest_fca,
        },
      )
      return
    if path == "/api/can_lab/catalog":
      self._send_json(200, {"ok": True, **self.server.can_lab.get_catalog_payload()})
      return
    if path == "/api/can_lab/status":
      self._send_json(200, {"ok": True, **self.server.can_lab.get_status()})
      return
    if path == "/api/agy/config":
      self._send_json(200, {"ok": True, "config": self.server.agy_bridge.get_config()})
      return
    if path == "/api/agy/status":
      self._handle_agy_status()
      return
    if path == "/api/agy/session":
      sid = (query.get("id") or [""])[0]
      self._handle_agy_session_get(sid)
      return
    if path == "/api/storage/breakdown":
      self._send_json(200, {"ok": True, **get_storage_breakdown()})
      return
    if path == "/api/terminal/state":
      self._send_json(200, {"ok": True, **self.server.terminal.get_state(is_onroad=_is_onroad(self.server.params))})
      return
    if path == "/api/terminal/commands":
      self._send_json(200, {"ok": True, "commands": get_command_catalog()})
      return
    if path == "/api/ssh_keys":
      self._send_json(200, {"ok": True, **get_ssh_key_status(self.server.params)})
      return
    self._send_json(404, {"ok": False, "error": "Not found"})

  def do_POST(self) -> None:
    self._resp_started = False
    try:
      self._dispatch_POST()
    except (BrokenPipeError, ConnectionResetError):
      return
    except Exception as exc:
      cloudlog.exception(f"ntune_web POST error on {self.path}: {exc}")
      if not getattr(self, "_resp_started", False):
        try:
          self._send_json(500, {"ok": False, "error": str(exc)})
        except Exception:
          pass

  def _check_post_csrf(self) -> bool:
    """Block cross-origin browser CSRF on state-mutating POST endpoints while allowing same-origin & CLI clients."""
    origin = (self.headers.get("Origin") or "").strip()
    host = (self.headers.get("Host") or "").strip().lower()
    if origin and host:
      orig_netloc = urlparse(origin).netloc.lower()
      if orig_netloc and orig_netloc != host:
        self._send_json(403, {"ok": False, "error": "Cross-origin POST blocked"})
        return False
    ct = (self.headers.get("Content-Type") or "").lower()
    raw_len = int(self.headers.get("Content-Length") or "0")
    if raw_len > 0 and ct and ("application/json" not in ct) and ("text/plain" not in ct or origin):
      if "application/json" not in ct:
        self._send_json(415, {"ok": False, "error": "Content-Type must be application/json"})
        return False
    return True

  def _dispatch_POST(self) -> None:
    path = urlparse(self.path).path
    if not self._check_post_csrf():
      return
    try:
      body = self._read_json_body()
    except _RequestTooLargeError as exc:
      self._send_json(413, {"ok": False, "error": str(exc)})
      return
    except ValueError as exc:
      self._send_json(400, {"ok": False, "error": str(exc)})
      return

    if path == "/api/ntune":
      self._handle_ntune_update(body)
      return
    if path == "/api/ntune/reset":
      self._handle_ntune_reset(body)
      return
    if path == "/api/ntune/import":
      self._handle_ntune_import(body)
      return
    if path == "/api/params":
      self._handle_params_update(body)
      return
    if path == "/api/params/pending/cancel":
      self._handle_params_pending_cancel(body)
      return
    if path == "/api/dashcam":
      self._handle_dashcam_toggle(body)
      return
    if path == "/api/action":
      self._handle_device_action(body)
      return
    if path == "/api/drive_summary/snapshot":
      self._handle_drive_summary_snapshot()
      return
    if path == "/api/drive_summary/delete":
      self._handle_drive_summary_delete(body)
      return
    if path == "/api/drive_compare/snapshot":
      self._handle_drive_compare_snapshot()
      return
    if path == "/api/drive_compare/delete":
      self._handle_drive_compare_delete(body)
      return
    if path == "/api/hud":
      self._handle_hud_update(body)
      return
    if path == "/api/git_updater":
      self._handle_git_updater_update(body)
      return
    if path == "/api/can_lab/diff/baseline":
      self._handle_can_lab_baseline(body)
      return
    if path == "/api/can_lab/diff/action":
      self._handle_can_lab_action(body)
      return
    if path == "/api/can_lab/snapshot":
      self._handle_can_lab_snapshot(body)
      return
    if path == "/api/can_lab/cancel":
      self._send_json(200, {"ok": True, **self.server.can_lab.cancel()})
      return
    if path == "/api/can_lab/discovery":
      self._handle_can_lab_save_discovery(body)
      return
    if path == "/api/can_lab/discovery/delete":
      self._handle_can_lab_delete_discovery(body)
      return
    if path == "/api/sound/preview":
      self._handle_sound_preview(body)
      return
    if path == "/api/battery/uds_refresh":
      from openpilot.selfdrive.controls.neokii.ev4_battery import request_ev4_bms_uds_refresh
      ok_req = request_ev4_bms_uds_refresh()
      self._send_json(200, {"ok": bool(ok_req)})
      return
    if path == "/api/obd/config":
      self.server.obd_controller.update_config(body)
      self._send_json(200, {"ok": True, **self.server.obd_controller.get_status()})
      return
    if path == "/api/obd/poll":
      res = self.server.obd_controller.request_manual_poll()
      self._send_json(200, {**res, "status": self.server.obd_controller.get_status()})
      return
    if path == "/api/obd/logs/delete":
      name = str(body.get("name") or "")
      try:
        deleted = self.server.obd_controller.delete_log(name)
        if not deleted:
          self._send_json(404, {"ok": False, "error": "OBD log not found"})
          return
        self._send_json(200, {"ok": True, "deleted": name})
      except ValueError as exc:
        self._send_json(400, {"ok": False, "error": str(exc)})
      return
    if path == "/api/obd/ecu_scan":
      act = str(body.get("action") or "start").strip().lower()
      if act == "cancel":
        st_scan = self.server.obd_controller.cancel_ecu_dump()
        self._send_json(200, {"ok": True, "ecu_scan": st_scan})
      else:
        st_scan = self.server.obd_controller.request_ecu_dump()
        err_msg = str(st_scan.get("error") or "")
        ok_flag = bool(st_scan.get("running")) or (not err_msg)
        payload = {"ok": ok_flag, "ecu_scan": st_scan}
        if err_msg and not ok_flag:
          payload["error"] = err_msg
        self._send_json(200, payload)
      return
    if path == "/api/terminal/exec":
      cmd = str(body.get("command") or "")
      res = self.server.terminal.exec_line(cmd, is_onroad=_is_onroad(self.server.params))
      code = 409 if res.get("blocked_onroad") else 200
      self._send_json(code, res)
      return
    if path == "/api/terminal/command":
      cname = str(body.get("command") or "help")
      cargs = body.get("args") if isinstance(body.get("args"), list) else []
      res = self.server.terminal.run_cli_command(cname, cargs, is_onroad=_is_onroad(self.server.params))
      code = 409 if res.get("blocked_onroad") else 200
      self._send_json(code, res)
      return
    if path == "/api/terminal/interrupt":
      self._send_json(200, self.server.terminal.interrupt())
      return
    if path == "/api/terminal/clear":
      self._send_json(200, {"ok": True, "state": self.server.terminal.clear()})
      return
    if path == "/api/terminal/tmux":
      sess = str(body.get("session") or "comma")
      self._send_json(200, self.server.terminal.capture_tmux(sess))
      return
    if path == "/api/ssh_keys":
      act = str(body.get("action") or "").strip().lower()
      try:
        if act == "toggle":
          st_k = set_ssh_enabled(self.server.params, bool(body.get("enabled", False)))
        elif act == "remove":
          st_k = clear_ssh_keys(self.server.params)
        elif act in ("add", "refresh"):
          uname = str(body.get("username") or self.server.params.get("GithubUsername") or "")
          st_k = add_github_ssh_keys(self.server.params, uname)
        else:
          self._send_json(400, {"ok": False, "error": f"Unsupported action: {act!r}"})
          return
        self._send_json(200, {"ok": True, **st_k})
      except ValueError as exc:
        self._send_json(400, {"ok": False, "error": str(exc)})
      except Exception as exc:
        self._send_json(502, {"ok": False, "error": str(exc)})
      return
    if path == "/api/agy/config":
      self._handle_agy_config_update(body)
      return
    if path == "/api/agy/session":
      self._handle_agy_session_create(body)
      return
    if path == "/api/agy/chat":
      self._handle_agy_chat(body)
      return
    if path == "/api/agy/cancel":
      self._handle_agy_cancel(body)
      return
    if path == "/api/agy/analyze":
      self._handle_agy_analyze(body)
      return
    if path == "/api/agy/proposal/apply":
      self._handle_agy_proposal_action(body, "apply")
      return
    if path == "/api/agy/proposal/rollback":
      self._handle_agy_proposal_action(body, "rollback")
      return
    if path == "/api/agy/proposal/reject":
      self._handle_agy_proposal_action(body, "reject")
      return
    if path == "/api/agy/server_settings":
      self._handle_agy_server_settings(body)
      return
    self._send_json(404, {"ok": False, "error": "Not found"})

  def _handle_ntune_update(self, body: dict[str, Any]) -> None:
    group = body.get("group")
    values = body.get("values")
    if not isinstance(group, str) or not isinstance(values, dict):
      self._send_json(400, {"ok": False, "error": "group and values object required"})
      return
    synced_params: dict[str, Any] = {}
    pending_after: dict[str, Any] | None = None
    try:
      with self.server.write_lock:
        before = ntune_read_group(group, self.server.conf_path)
        updated = ntune_write_group(group, values, self.server.conf_path)
        if group == GroupType.SCC and "sccBusMode" in values:
          try:
            scc_val = int(round(float(updated["sccBusMode"]))) == 2
            pending_p = _pending_params_path(self.server.conf_path)
            if not _is_onroad(self.server.params):
              self.server.params.put_bool("SccOnBus2", scc_val, block=True)
              synced_params["SccOnBus2"] = scc_val
              from openpilot.selfdrive.controls.ntune import cancel_pending_reboot_param
              pending_after = cancel_pending_reboot_param("SccOnBus2", path=pending_p)
            else:
              from openpilot.selfdrive.controls.ntune import (
                cancel_pending_reboot_param,
                queue_pending_reboot_param,
              )
              if bool(self.server.params.get_bool("SccOnBus2")) == scc_val:
                pending_after = cancel_pending_reboot_param("SccOnBus2", path=pending_p)
              else:
                pending_after = queue_pending_reboot_param("SccOnBus2", scc_val, spec_type="bool", path=pending_p)
          except Exception:
            pass
    except ValueError as exc:
      self._send_json(400, {"ok": False, "error": str(exc)})
      return
    for key in values:
      if key in updated and key in before:
        self.server.hud_controller.notify_param_change(group, key, before[key], updated[key])
    resp: dict[str, Any] = {"ok": True, "group": group, "values": updated}
    if synced_params:
      resp["params_patch"] = synced_params
    if pending_after is not None:
      resp["pending_reboot_params"] = pending_after
    self._send_json(200, resp)

  def _handle_ntune_reset(self, body: dict[str, Any]) -> None:
    group = body.get("group")
    if not isinstance(group, str):
      self._send_json(400, {"ok": False, "error": "group string required"})
      return
    try:
      with self.server.write_lock:
        if group == "all":
          for item in NTUNE_GROUPS:
            ntune_reset_group(item["id"], self.server.conf_path)
        else:
          ntune_reset_group(group, self.server.conf_path)
        all_ntune = _read_all_ntune(self.server.conf_path)
    except ValueError as exc:
      self._send_json(400, {"ok": False, "error": str(exc)})
      return
    self._send_json(200, {"ok": True, "ntune": all_ntune})

  def _handle_ntune_import(self, body: dict[str, Any]) -> None:
    ntune_obj = body.get("ntune")
    if not isinstance(ntune_obj, dict) or not ntune_obj:
      self._send_json(400, {"ok": False, "error": "ntune mapping required"})
      return
    validated: dict[str, dict[str, float]] = {}
    _LEGACY_IGNORED_GROUPS = {"lat_indi"}
    _LEGACY_IGNORED_KEYS = {("lat_torque_v4", "useSteeringAngle")}
    for group, values in ntune_obj.items():
      if group in _LEGACY_IGNORED_GROUPS:
        continue
      if group not in _NTUNE_GROUP_SPEC_MAP or not isinstance(values, dict):
        self._send_json(400, {"ok": False, "error": f"Invalid group in import: {group!r}"})
        return
      for key, val in values.items():
        if (group, key) in _LEGACY_IGNORED_KEYS:
          continue
        if key not in _NTUNE_GROUP_SPEC_MAP[group]:
          self._send_json(400, {"ok": False, "error": f"Unknown key '{key}' in group '{group}'"})
          return
        try:
          validated.setdefault(group, {})[key] = _normalize_schema_value(_NTUNE_GROUP_SPEC_MAP[group][key], val)
        except ValueError as exc:
          self._send_json(400, {"ok": False, "error": str(exc)})
          return
    if not validated:
      self._send_json(400, {"ok": False, "error": "No valid nTune values to import"})
      return

    with self.server.write_lock:
      for group, updates in validated.items():
        ntune_write_group(group, updates, self.server.conf_path)
      all_ntune = _read_all_ntune(self.server.conf_path)
    self._send_json(200, {"ok": True, "ntune": all_ntune})

  def _handle_params_update(self, body: dict[str, Any]) -> None:
    key = body.get("key")
    if not isinstance(key, str) or "value" not in body:
      self._send_json(400, {"ok": False, "error": "key and value required"})
      return
    spec = _PARAMS_SPEC_MAP.get(key)
    if spec is None:
      self._send_json(400, {"ok": False, "error": f"Unsupported param key: {key}"})
      return

    with self.server.write_lock:
      raw_val = body["value"]
      kind = spec["kind"]
      try:
        if kind == "bool":
          written: Any = _parse_bool_value(raw_val)
          store_type = "bool"
        elif kind == "choice_int":
          if isinstance(raw_val, bool):
            raise ValueError("Invalid integer choice")
          written = int(raw_val)
          if written not in spec["choices"]:
            raise ValueError(f"Unsupported choice {written} for {key}")
          store_type = "int"
        elif kind == "range_int":
          if isinstance(raw_val, bool):
            raise ValueError("Invalid integer value")
          written = int(raw_val)
          if written < int(spec["min"]) or written > int(spec["max"]):
            raise ValueError(f"Value {written} out of range [{spec['min']}, {spec['max']}] for {key}")
          store_type = "int"
        elif kind == "car_select":
          if not isinstance(raw_val, str):
            raise ValueError("car_select value must be a string")
          written = raw_val.strip()
          if len(written) > 128 or any(ch in written for ch in ("\r", "\n", "\0")):
            raise ValueError("Invalid car selection string")
          store_type = "string"
        else:
          raise ValueError(f"Unsupported param kind: {kind}")
      except (TypeError, ValueError) as exc:
        self._send_json(400, {"ok": False, "error": str(exc)})
        return

      pending_p = _pending_params_path(self.server.conf_path)
      if spec["requires_reboot"] and _is_onroad(self.server.params):
        live_val = _read_web_params(self.server.params).get(key)
        if live_val == written:
          from openpilot.selfdrive.controls.ntune import cancel_pending_reboot_param, read_pending_reboot_params
          had_pending = key in read_pending_reboot_params(path=pending_p)
          pending = cancel_pending_reboot_param(key, path=pending_p)
          self._send_json(
            200,
            {
              "ok": True,
              "queued": False,
              "unchanged": True,
              "cancelled": had_pending,
              "key": key,
              "value": written,
              "requires_reboot": True,
              "pending_reboot_params": pending,
            },
          )
          return
        from openpilot.selfdrive.controls.ntune import queue_pending_reboot_param
        pending = queue_pending_reboot_param(key, written, spec_type=store_type, path=pending_p)
        self._send_json(
          200,
          {
            "ok": True,
            "queued": True,
            "key": key,
            "value": written,
            "requires_reboot": True,
            "pending_reboot_params": pending,
          },
        )
        return

      from openpilot.selfdrive.controls.ntune import put_verified, cancel_pending_reboot_param
      ok = put_verified(self.server.params, key, written, is_bool=(store_type == "bool"), spec_type=store_type)
      if not ok:
        self._send_json(503, {"ok": False, "error": f"저장 검증 실패(readback mismatch): {key}"})
        return
      pending = cancel_pending_reboot_param(key, path=pending_p)

    self._send_json(
      200,
      {
        "ok": True,
        "queued": False,
        "key": key,
        "value": written,
        "requires_reboot": bool(spec["requires_reboot"]),
        "pending_reboot_params": pending,
      },
    )

  def _handle_params_pending_cancel(self, body: dict[str, Any]) -> None:
    key = body.get("key")
    if not isinstance(key, str) or not key.strip():
      self._send_json(400, {"ok": False, "error": "key required"})
      return
    from openpilot.selfdrive.controls.ntune import cancel_pending_reboot_param
    with self.server.write_lock:
      pending = cancel_pending_reboot_param(key.strip(), path=_pending_params_path(self.server.conf_path))
    self._send_json(200, {"ok": True, "pending_reboot_params": pending})

  def _handle_dashcam_toggle(self, body: dict[str, Any]) -> None:
    if "enabled" not in body:
      self._send_json(400, {"ok": False, "error": "enabled boolean required"})
      return
    try:
      desired_dashcam = _parse_bool_value(body["enabled"])
    except ValueError as exc:
      self._send_json(400, {"ok": False, "error": str(exc)})
      return

    with self.server.write_lock:
      onroad = _is_onroad(self.server.params)
      veh = self.server.summary_collector.get_live_vehicle_state()
      cp_info = _read_car_params_summary(self.server.params)
      if onroad:
        cp_live = bool(cp_info.get("present") and cp_info.get("source") == "CarParams")
        if (not desired_dashcam) and cp_live and cp_info.get("dashcam_only"):
          self._send_json(409, {"ok": False, "error": "미지원 차량(dashcamOnly)은 대시캠 모드를 해제할 수 없습니다."})
          return
        updated_mono = float(veh.get("updated_mono", 0.0) or 0.0)
        age_s = (time.monotonic() - updated_mono) if updated_mono > 0.0 else 999.0
        car_alive = bool(veh.get("car_alive", False))
        v_ego = abs(float(veh.get("v_ego", 99.0)))
        standstill = bool(veh.get("standstill", False))
        engaged = bool(veh.get("engaged", False))
        if engaged:
          self._send_json(409, {"ok": False, "error": "주행 보조(크루즈)를 먼저 해제한 뒤 정차 상태에서 전환하세요."})
          return
        if not car_alive or age_s > 3.0:
          self._send_json(409, {"ok": False, "error": "차량 속도 신호 대기 중 — 완전 정차(0 km/h) 확인 후 전환 가능합니다."})
          return
        if v_ego > 0.5 or not standstill:
          self._send_json(409, {"ok": False, "error": "주행 중에는 전환할 수 없습니다. 정차(0 km/h) 후 전환하세요."})
          return
        now_mono = time.monotonic()
        if self.server._last_dashcam_cycle_mono > 0.0 and (now_mono - self.server._last_dashcam_cycle_mono) < 5.0:
          self._send_json(409, {"ok": False, "error": "모드 전환이 진행 중입니다. 몇 초 후 다시 시도하세요."})
          return
        self.server.params.put_bool("OpenpilotEnabledToggle", not desired_dashcam, block=True)
        self.server.params.put_bool("OnroadCycleRequested", True, block=True)
        try:
          from openpilot.selfdrive.controls.ntune import cancel_pending_reboot_param
          pending_after = cancel_pending_reboot_param("OpenpilotEnabledToggle", path=_pending_params_path(self.server.conf_path))
        except Exception:
          pending_after = _safe_read_pending_reboot_params(self.server.conf_path)
        self.server._last_dashcam_cycle_mono = now_mono
        dc_status = _get_dashcam_status(self.server.params, veh, cp_info)
        label = "대시캠 모드 ON" if desired_dashcam else "오픈파일럿 모드 복귀"
        self._send_json(
          200,
          {
            "ok": True,
            "dashcam_mode": desired_dashcam,
            "openpilot_enabled": not desired_dashcam,
            "onroad": True,
            "onroad_cycle_requested": True,
            "dashcam": dc_status,
            "pending_reboot_params": pending_after,
            "message": f"{label} 요청됨 (~3초 후 재부팅 없이 자동 전환됩니다)",
          },
        )
        return

      self.server.params.put_bool("OpenpilotEnabledToggle", not desired_dashcam, block=True)
      try:
        from openpilot.selfdrive.controls.ntune import cancel_pending_reboot_param
        pending_after = cancel_pending_reboot_param("OpenpilotEnabledToggle", path=_pending_params_path(self.server.conf_path))
      except Exception:
        pending_after = _safe_read_pending_reboot_params(self.server.conf_path)
      dc_status = _get_dashcam_status(self.server.params, veh, cp_info)
      label = "대시캠 모드 ON" if desired_dashcam else "대시캠 모드 OFF (오픈파일럿 활성)"
      self._send_json(
        200,
        {
          "ok": True,
          "dashcam_mode": desired_dashcam,
          "openpilot_enabled": not desired_dashcam,
          "onroad": False,
          "onroad_cycle_requested": False,
          "dashcam": dc_status,
          "pending_reboot_params": pending_after,
          "message": f"{label} 저장됨 (다음 시동부터 바로 적용됩니다)",
        },
      )

  def _handle_git_updater_update(self, body: dict[str, Any]) -> None:
    try:
      res = self.server.git_updater.update_config(body)
    except ValueError as exc:
      self._send_json(400, {"ok": False, "error": str(exc)})
      return
    self._send_json(200, {"ok": True, "git_updater": res})

  def _handle_device_action(self, body: dict[str, Any]) -> None:
    action = body.get("action")
    if action not in ("git_check", "git_pull", "reset_calibration", "reboot", "poweroff", "cleanup_logs", "cleanup_caches", "cleanup_old_routes", "cleanup_all"):
      self._send_json(400, {"ok": False, "error": f"Unsupported action: {action!r}"})
      return

    # Allow manual git_check, git_pull, cleanup_logs, cleanup_caches, and user-chosen reboot even while onroad;
    # keep reset_calibration, cleanup_old_routes, cleanup_all, and poweroff strictly offroad-only for safety.
    if action in ("reset_calibration", "poweroff", "cleanup_old_routes", "cleanup_all") and _is_onroad(self.server.params):
      self._send_json(409, {"ok": False, "error": "주행 중(Onroad)에는 해당 유지보수 작업을 실행할 수 없습니다."})
      return

    if not self.server.action_lock.acquire(blocking=False):
      self._send_json(409, {"ok": False, "error": "다른 작업이 이미 실행 중입니다."})
      return

    status = 500
    payload: dict[str, Any] = {"ok": False, "error": "Internal error"}
    try:
      if action == "git_check":
        status, payload = _run_git_check(self.server.repo_path)
        self.server.git_updater.record_manual_check(payload)
      elif action == "git_pull":
        status, payload = _run_git_pull(self.server.repo_path)
        self.server.git_updater.record_manual_pull(payload)
        if status == 200 and payload.get("ok") and payload.get("updated"):
          gu_cfg = self.server.git_updater.get_config()
          before = payload.get("before", "")
          after = payload.get("after", "")
          if gu_cfg.get("auto_reboot_park", True):
            payload["message"] = f"업데이트 완료 ({before} → {after}). P단 정차 시 자동 재부팅되며, 원할 때 직접 재부팅하거나 보류할 수 있습니다."
          else:
            payload["message"] = f"업데이트 완료 ({before} → {after}). 원할 때 [재부팅으로 적용]을 눌러주세요."
      elif action == "reset_calibration":
        with self.server.write_lock:
          for k in ("CalibrationParams", "LiveTorqueParameters", "LiveParametersV2", "LiveDelay"):
            self.server.params.remove(k)
          self.server.params.put_bool("OnroadCycleRequested", True, block=True)
        status, payload = 200, {"ok": True, "action": "reset_calibration", "message": "캘리브레이션 및 학습값이 초기화되었습니다."}
      elif action == "reboot":
        try:
          self.server.summary_collector.save_current_snapshot()
        except Exception:
          pass
        if hasattr(os, "sync"):
          try:
            os.sync()
          except OSError:
            pass
        with self.server.write_lock:
          self.server.params.put_bool("DoReboot", True, block=True)
        status, payload = 200, {"ok": True, "action": "reboot", "message": "콤마4 재부팅을 요청했습니다. 잠시 후 다시 접속해 주세요."}
      elif action == "poweroff":
        if hasattr(os, "sync"):
          try:
            os.sync()
          except OSError:
            pass
        with self.server.write_lock:
          self.server.params.put_bool("DoShutdown", True, block=True)
        status, payload = 200, {"ok": True, "action": "poweroff", "message": "콤마4 전원 종료를 요청했습니다."}
      elif action in ("cleanup_logs", "cleanup_caches"):
        res = cleanup_caches_and_logs(keep_per_group=3)
        status, payload = 200, {
          "ok": True,
          "action": action,
          **res,
          "storage": get_storage_breakdown(),
          "message": f"캐시·오래된 로그 {res['removed_items']}개 정리 완료 ({res['freed_mb']} MB 확보).",
        }
      elif action == "cleanup_old_routes":
        try:
          keep_n = max(10, min(500, int(body.get("keep_segments", 40))))
        except Exception:
          keep_n = 40
        res = cleanup_old_realdata(keep_segments=keep_n)
        status, payload = 200, {
          "ok": True,
          "action": "cleanup_old_routes",
          **res,
          "storage": get_storage_breakdown(),
          "message": f"오래된 주행 세그먼트 {res['removed_segments']}개 정리 완료 ({res['freed_gb']} GB 확보 · 최근 {keep_n}개 유지).",
        }
      elif action == "cleanup_all":
        try:
          keep_n = max(10, min(500, int(body.get("keep_segments", 40))))
        except Exception:
          keep_n = 40
        res = cleanup_all_storage(keep_segments=keep_n, is_onroad=False)
        status, payload = 200, {
          "ok": True,
          "action": "cleanup_all",
          **res,
          "storage": get_storage_breakdown(),
          "message": f"전체 정리 완료: 캐시·로그 {res['removed_items']}개 + 주행영상 {res['removed_segments']}개 삭제 ({res['freed_mb']} MB / {res['freed_gb']} GB 확보).",
        }
    finally:
      self.server.action_lock.release()

    self._send_json(status, payload)

  def _handle_drive_summary_latest(self) -> None:
    summaries = list_summaries(self.server.summary_dir)
    if summaries:
      try:
        data = read_summary(self.server.summary_dir, summaries[0]["name"])
        self._send_json(200, data)
        return
      except Exception as exc:
        self._send_json(500, {"ok": False, "error": str(exc)})
        return
    live = self.server.summary_collector.get_live_summary()
    if live is not None:
      self._send_json(200, live)
      return
    self._send_json(404, {"ok": False, "error": "저장된 주행 리포트가 아직 없습니다."})

  def _handle_drive_summary_item(self, name: str) -> None:
    try:
      valid = validate_summary_name(name)
      data = read_summary(self.server.summary_dir, valid)
    except ValueError as exc:
      self._send_json(400, {"ok": False, "error": str(exc)})
      return
    except FileNotFoundError:
      self._send_json(404, {"ok": False, "error": "Summary not found"})
      return
    except Exception as exc:
      self._send_json(500, {"ok": False, "error": str(exc)})
      return
    self._send_json(200, data)

  def _handle_drive_summary_snapshot(self) -> None:
    snap = self.server.summary_collector.save_current_snapshot()
    if snap is None:
      self._send_json(409, {"ok": False, "error": "현재 기록 중인 주행 세션이 없습니다."})
      return
    name, summary = snap
    self._send_json(200, {"ok": True, "name": name, "summary": summary})

  def _handle_drive_summary_delete(self, body: dict[str, Any]) -> None:
    name = body.get("name")
    try:
      valid = validate_summary_name(name)
    except ValueError as exc:
      self._send_json(400, {"ok": False, "error": str(exc)})
      return
    with self.server.write_lock:
      removed = delete_summary(self.server.summary_dir, valid)
    if not removed:
      self._send_json(404, {"ok": False, "error": "Summary not found"})
      return
    self._send_json(200, {"ok": True, "deleted": valid})

  def _handle_drive_compare_latest(self) -> None:
    logs = list_compare_logs(self.server.compare_dir)
    if logs:
      try:
        data = read_compare_log(self.server.compare_dir, logs[0]["name"])
        self._send_json(200, data)
        return
      except Exception as exc:
        self._send_json(500, {"ok": False, "error": str(exc)})
        return
    live = self.server.summary_collector.get_live_compare()
    if live is not None:
      self._send_json(200, live)
      return
    self._send_json(404, {"ok": False, "error": "저장된 주행 비교 로그가 아직 없습니다."})

  def _handle_drive_compare_item(self, name: str) -> None:
    try:
      valid = validate_compare_name(name)
      data = read_compare_log(self.server.compare_dir, valid)
    except ValueError as exc:
      self._send_json(400, {"ok": False, "error": str(exc)})
      return
    except FileNotFoundError:
      self._send_json(404, {"ok": False, "error": "Compare log not found"})
      return
    except Exception as exc:
      self._send_json(500, {"ok": False, "error": str(exc)})
      return
    self._send_json(200, data)

  def _handle_drive_compare_aggregate(self, query: dict[str, list[str]]) -> None:
    try:
      max_trips = max(1, min(100, int((query.get("max_trips") or ["10"])[0])))
    except (TypeError, ValueError):
      max_trips = 10
    live = self.server.summary_collector.get_live_compare()
    loaded: list[dict[str, Any]] = []
    for item in list_compare_logs(self.server.compare_dir)[: max_trips + 2]:
      try:
        loaded.append(read_compare_log(self.server.compare_dir, item["name"]))
      except Exception:
        continue
    agg = aggregate_compare_logs(loaded, live_log=live, max_trips=max_trips)
    self._send_json(200, {"ok": True, **agg})

  def _handle_drive_compare_snapshot(self) -> None:
    snap = self.server.summary_collector.save_current_compare_snapshot()
    if snap is None:
      self._send_json(409, {"ok": False, "error": "현재 기록 중인 주행 비교 세션이 없습니다."})
      return
    name, compare_log = snap
    self._send_json(200, {"ok": True, "name": name, "compare": compare_log})

  def _handle_drive_compare_delete(self, body: dict[str, Any]) -> None:
    name = body.get("name")
    try:
      valid = validate_compare_name(name)
    except ValueError as exc:
      self._send_json(400, {"ok": False, "error": str(exc)})
      return
    with self.server.write_lock:
      removed = delete_compare_log(self.server.compare_dir, valid)
    if not removed:
      self._send_json(404, {"ok": False, "error": "Compare log not found"})
      return
    self._send_json(200, {"ok": True, "deleted": valid})

  def _handle_tune_advisor(self, query: dict[str, list[str]]) -> None:
    scope = (query.get("scope") or ["multi"])[0].strip().lower()
    if scope not in ("multi", "live"):
      scope = "multi"
    try:
      max_trips = max(1, min(20, int((query.get("max_trips") or ["5"])[0])))
    except (TypeError, ValueError):
      max_trips = 5
    live = self.server.summary_collector.get_live_summary()
    loaded: list[dict[str, Any]] = []
    if scope == "multi":
      for item in list_summaries(self.server.summary_dir)[: max_trips + 2]:
        try:
          loaded.append(read_summary(self.server.summary_dir, item["name"]))
        except Exception:
          continue
    current_ntune = _read_all_ntune(self.server.conf_path)
    advisor = build_tuning_advisor(
      loaded,
      current_ntune,
      live_summary=live,
      scope=scope,
      max_trips=max_trips,
    )
    self._send_json(200, {"ok": True, **advisor})

  def _handle_hud_update(self, body: dict[str, Any]) -> None:
    try:
      with self.server.write_lock:
        cfg = self.server.hud_controller.update_config(body)
        status = self.server.hud_controller.get_status()
    except ValueError as exc:
      self._send_json(400, {"ok": False, "error": str(exc)})
      return
    self._send_json(200, {"ok": True, "config": cfg, "status": status})

  def _handle_hud_preview(self) -> None:
    try:
      self.request.settimeout(4.0)
    except Exception:
      pass
    try:
      jpg = self.server.hud_controller.get_preview_jpeg(force=False, max_width=960, quality=78)
    except Exception as exc:
      self._send_json(500, {"ok": False, "error": str(exc)})
      return
    self.send_response(200)
    self._send_common_headers("image/jpeg", len(jpg))
    self.end_headers()
    self.wfile.write(jpg)

  def _handle_hud_stream(self, query: dict[str, list[str]]) -> None:
    try:
      req_fps = max(2, min(15, int((query.get("fps") or ["8"])[0])))
    except Exception:
      req_fps = 8
    try:
      req_q = max(50, min(90, int((query.get("q") or ["72"])[0])))
    except Exception:
      req_q = 72
    try:
      req_w = int((query.get("w") or ["960"])[0])
      if req_w > 0:
        req_w = max(640, min(1920, req_w))
    except Exception:
      req_w = 960

    ctrl = self.server.hud_controller
    if not ctrl.register_stream_client(fps=req_fps, quality=req_q, max_width=req_w, max_clients=6):
      self._send_json(503, {"ok": False, "error": "동시 무선 HUD 스트림 제한(최대 6대)을 초과했습니다."})
      return

    try:
      # Bound write timeout & disable Nagle so stale Tailscale/Wi-Fi sockets close in 4s instead of leaking slots
      try:
        self.request.settimeout(4.0)
        self.request.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
      except Exception:
        pass
      self.send_response(200)
      self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
      self.send_header("Cache-Control", "no-store, no-cache, must-revalidate")
      self.send_header("Pragma", "no-cache")
      self.send_header("Connection", "close")
      self.end_headers()

      # Send an initial frame immediately (reusing cached stream frame when fresh)
      first_jpg = ctrl.get_preview_jpeg(force=False, max_width=req_w, quality=req_q)
      self.wfile.write(
        b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
        + str(len(first_jpg)).encode("ascii")
        + b"\r\n\r\n"
        + first_jpg
        + b"\r\n"
      )
      self.wfile.flush()

      last_seq = 0
      min_gap = 1.0 / float(req_fps)
      last_sent = time.monotonic()
      while not ctrl._stop_event.is_set():
        seq, jpg = ctrl.wait_stream_jpeg(last_seq, timeout=1.0)
        if jpg is None:
          continue
        now = time.monotonic()
        if (now - last_sent) < min_gap * 0.85:
          last_seq = seq
          continue
        last_seq = seq
        last_sent = now
        self.wfile.write(
          b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
          + str(len(jpg)).encode("ascii")
          + b"\r\n\r\n"
          + jpg
          + b"\r\n"
        )
        self.wfile.flush()
    except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, TimeoutError, OSError):
      pass
    finally:
      ctrl.unregister_stream_client()

  def _handle_sound_preview(self, body: dict[str, Any]) -> None:
    keys_raw = body.get("keys")
    if not isinstance(keys_raw, list) or not keys_raw:
      self._send_json(400, {"ok": False, "error": "재생할 알림음 키가 없습니다."})
      return
    valid_keys = [str(k) for k in keys_raw[:2] if _resolve_preview_wav_path(str(k)) is not None]
    if not valid_keys:
      self._send_json(404, {"ok": False, "error": "요청한 알림음 파일을 찾을 수 없습니다."})
      return
    if not _is_preview_offroad():
      # Allow parked onroad preview (gear P, 0 km/h, not engaged) via soundd SHM so ALSA never conflicts!
      live_st = self.server.summary_collector.get_live_vehicle_state()
      v_kph_live = float(live_st.get("v_ego", 99.0) or 0.0) * 3.6 if isinstance(live_st, dict) else 99.0
      is_parked_safe = (
        isinstance(live_st, dict)
        and str(live_st.get("gear") or "") == "P"
        and v_kph_live < 1.0
        and not bool(live_st.get("engaged", False))
      )
      if is_parked_safe:
        shm_p = "/dev/shm/npilot_sound_preview.json"
        tmp_p = f"{shm_p}.tmp.{os.getpid()}"
        try:
          with open(tmp_p, "w", encoding="utf-8") as pf:
            pf.write(json.dumps({"keys": valid_keys, "wall": round(time.time(), 3)}))
          os.replace(tmp_p, shm_p)
          self._send_json(200, {"ok": True, "keys": valid_keys, "message": "정차(P단) 상태 — 콤마4 스피커(soundd)로 테스트 재생 중입니다."})
          return
        except Exception:
          pass
      self._send_json(409, {"ok": False, "error": "주행 중에는 안전상 콤마4 스피커 테스트가 비활성화됩니다. 정차(P단) 또는 폰/PC 미리듣기를 이용해 주세요."})
      return
    try:
      common_vals = ntune_read_group("common")
      vol_pct = float(common_vals.get("soundVolume", 60.0))
      vol_scale = max(0.15, min(1.0, vol_pct / 100.0)) if vol_pct > 0 else 0.5
    except Exception:
      vol_scale = 0.6
    threading.Thread(
      target=_play_preview_wavs_on_device,
      args=(valid_keys, vol_scale),
      daemon=True,
      name="ntune_sound_preview",
    ).start()
    self._send_json(200, {"ok": True, "keys": valid_keys, "message": "콤마4 스피커로 테스트 재생 중입니다."})

  def _handle_can_lab_baseline(self, body: dict[str, Any]) -> None:
    try:
      res = self.server.can_lab.start_baseline(
        preset_id=str(body.get("preset_id") or "driver_door"),
        label=str(body.get("label") or ""),
        duration_s=float(body.get("duration_s", 2.0)),
        buses=body.get("buses") if isinstance(body.get("buses"), list) else None,
        ignore_crc_cnt=bool(body.get("ignore_crc_cnt", True)),
      )
    except Exception as exc:
      self._send_json(400, {"ok": False, "error": str(exc)})
      return
    self._send_json(200, {"ok": True, **res})

  def _handle_can_lab_action(self, body: dict[str, Any]) -> None:
    try:
      res = self.server.can_lab.start_action(
        duration_s=float(body.get("duration_s", 3.5)),
        ignore_crc_cnt=body.get("ignore_crc_cnt") if "ignore_crc_cnt" in body else None,
      )
    except Exception as exc:
      self._send_json(400, {"ok": False, "error": str(exc)})
      return
    self._send_json(200, {"ok": True, **res})

  def _handle_can_lab_snapshot(self, body: dict[str, Any]) -> None:
    try:
      res = self.server.can_lab.start_snapshot(
        duration_s=float(body.get("duration_s", 2.0)),
        buses=body.get("buses") if isinstance(body.get("buses"), list) else None,
      )
    except Exception as exc:
      self._send_json(400, {"ok": False, "error": str(exc)})
      return
    self._send_json(200, {"ok": True, **res})

  def _handle_can_lab_save_discovery(self, body: dict[str, Any]) -> None:
    try:
      item = self.server.can_lab.save_discovery(body)
    except Exception as exc:
      self._send_json(400, {"ok": False, "error": str(exc)})
      return
    self._send_json(200, {"ok": True, "item": item})

  def _handle_can_lab_delete_discovery(self, body: dict[str, Any]) -> None:
    disc_id = str(body.get("id") or "")
    deleted = self.server.can_lab.delete_discovery(disc_id)
    if not deleted:
      self._send_json(404, {"ok": False, "error": "Discovery not found"})
      return
    self._send_json(200, {"ok": True, "deleted": disc_id})

  # --- Opt-in External AGY Server Proxy Handlers ---
  def _handle_agy_config_update(self, body: dict[str, Any]) -> None:
    from_agy = bool(body.get("_from_agy"))
    try:
      cfg, synced, sync_err = self.server.agy_bridge.update_config(body, sync_remote=not from_agy)
    except ValueError as exc:
      self._send_json(400, {"ok": False, "error": str(exc)})
      return
    self._send_json(
      200,
      {"ok": True, "config": cfg, "synced_to_server": synced, "sync_error": sync_err},
    )

  def _handle_agy_status(self) -> None:
    bridge = self.server.agy_bridge
    cfg = bridge.get_config()
    if not cfg.get("enabled"):
      self._send_json(409, {"ok": False, "enabled": False, "error": "실시간 AGY 옵션이 꺼져 있습니다."})
      return
    st_code, st_data = bridge.request_json("GET", "/api/live_tuning/status", timeout=4.5)
    if st_code >= 400:
      self._send_json(
        200,
        {
          "ok": True,
          "reachable": False,
          "config": cfg,
          "error": st_data.get("error", f"HTTP {st_code}"),
          "sessions": [],
          "proposals": [],
        },
      )
      return
    _, ss_data = bridge.request_json("GET", "/api/sessions", query={"limit": "20"}, timeout=4.0)
    _, tp_data = bridge.request_json("GET", "/api/tuning_proposals", query={"limit": "20"}, timeout=4.0)
    self._send_json(
      200,
      {
        "ok": True,
        "reachable": True,
        "config": cfg,
        "live_status": st_data,
        "sessions": ss_data.get("sessions", []) if isinstance(ss_data, dict) else [],
        "proposals": tp_data.get("proposals", []) if isinstance(tp_data, dict) else [],
      },
    )

  def _handle_agy_session_get(self, session_id: str) -> None:
    sid = str(session_id or "").strip()
    if not _SAFE_AGY_ID_RE.match(sid):
      self._send_json(400, {"ok": False, "error": "올바르지 않은 세션 ID입니다"})
      return
    code, data = self.server.agy_bridge.request_json("GET", f"/api/sessions/{sid}", timeout=5.0)
    self._send_json(code, data)

  def _handle_agy_session_create(self, body: dict[str, Any]) -> None:
    req_mode = str(body.get("mode") or "full")
    payload = {
      "title": str(body.get("title") or "새 EV4 질의")[:80],
      "mode": req_mode if req_mode in ("full", "chat", "tune") else "full",
    }
    code, data = self.server.agy_bridge.request_json("POST", "/api/sessions", body=payload, timeout=5.0)
    self._send_json(code, data)

  def _handle_agy_chat(self, body: dict[str, Any]) -> None:
    sid = str(body.get("session_id") or "").strip()
    prompt = str(body.get("prompt") or "").strip()
    if not _SAFE_AGY_ID_RE.match(sid):
      self._send_json(400, {"ok": False, "error": "올바르지 않은 세션 ID입니다"})
      return
    if not prompt:
      self._send_json(400, {"ok": False, "error": "질문 내용을 입력해 주세요"})
      return
    mode = str(body.get("mode") or "full")
    if mode not in ("full", "chat", "tune"):
      mode = "full"
    payload = {
      "prompt": prompt,
      "mode": mode,
      "scope": "multi" if str(body.get("scope") or "live") == "multi" else "live",
      "include_live_context": True,
      "stream": False,
    }
    code, data = self.server.agy_bridge.request_json(
      "POST", f"/api/sessions/{sid}/chat", body=payload, timeout=8.0
    )
    self._send_json(code, data)

  def _handle_agy_cancel(self, body: dict[str, Any]) -> None:
    sid = str(body.get("session_id") or "").strip()
    if not _SAFE_AGY_ID_RE.match(sid):
      self._send_json(400, {"ok": False, "error": "올바르지 않은 세션 ID입니다"})
      return
    code, data = self.server.agy_bridge.request_json("POST", f"/api/sessions/{sid}/cancel", body={}, timeout=5.0)
    self._send_json(code, data)

  def _handle_agy_analyze(self, body: dict[str, Any]) -> None:
    payload: dict[str, Any] = {
      "scope": "multi" if str(body.get("scope") or "live") == "multi" else "live",
      "stream": False,
    }
    prompt = str(body.get("prompt") or "").strip()
    if prompt:
      payload["prompt"] = prompt
    sid = str(body.get("session_id") or "").strip()
    if sid and _SAFE_AGY_ID_RE.match(sid):
      payload["session_id"] = sid
    code, data = self.server.agy_bridge.request_json("POST", "/api/live_tuning/analyze", body=payload, timeout=8.0)
    self._send_json(code, data)

  def _handle_agy_proposal_action(self, body: dict[str, Any], action: str) -> None:
    pid = str(body.get("id") or "").strip()
    if not _SAFE_AGY_ID_RE.match(pid):
      self._send_json(400, {"ok": False, "error": "올바르지 않은 제안 ID입니다"})
      return
    req_body: dict[str, Any] = {}
    if action == "apply" and isinstance(body.get("ids"), list):
      req_body["ids"] = body["ids"]
    code, data = self.server.agy_bridge.request_json(
      "POST", f"/api/tuning_proposals/{pid}/{action}", body=req_body, timeout=10.0
    )
    if 200 <= code < 300 and isinstance(data, dict):
      data = dict(data)
      data["ntune"] = _read_all_ntune(self.server.conf_path)
    self._send_json(code, data)

  def _handle_agy_server_settings(self, body: dict[str, Any]) -> None:
    allowed = {k: v for k, v in body.items() if k in ("agy_model", "live_tune_auto_min", "live_tune_onroad_only")}
    if not allowed:
      self._send_json(400, {"ok": False, "error": "변경할 AGY 서버 설정이 없습니다"})
      return
    upstream_payload = dict(allowed)
    upstream_payload["_from_comma"] = True
    code, data = self.server.agy_bridge.request_json("POST", "/api/settings", body=upstream_payload, timeout=5.0)
    if 200 <= code < 300:
      local_sync: dict[str, Any] = {}
      if "live_tune_auto_min" in allowed:
        local_sync["auto_interval_min"] = allowed["live_tune_auto_min"]
      if "live_tune_onroad_only" in allowed:
        local_sync["onroad_only"] = str(allowed["live_tune_onroad_only"]).lower() in ("1", "true", "on")
      if local_sync:
        try:
          with self.server.agy_bridge._lock:
            merged = normalize_agy_live_config(local_sync, self.server.agy_bridge._config)
            _atomic_write_json_file(_get_agy_live_config_path(self.server.agy_bridge.conf_path), merged)
            self.server.agy_bridge._config = merged
        except Exception:
          pass
    self._send_json(code, data)


def _build_discover_payload(server: NTuneWebServer) -> dict[str, Any]:
  params = server.params
  try:
    is_offroad = bool(params.get_bool("IsOffroad"))
  except Exception:
    is_offroad = True
  try:
    use_ll = bool(params.get_bool("UseLanelines"))
  except Exception:
    use_ll = False
  try:
    car = params.get("SelectedCar_v2") or "KIA EV4"
    if isinstance(car, bytes):
      car = car.decode("utf-8", errors="ignore")
    car = car.strip() or "KIA EV4"
  except Exception:
    car = "KIA EV4"
  return {
    "ok": True,
    "app": "npilot-comma4",
    "hostname": socket.gethostname(),
    "ip": get_local_ip(),
    "port": int(server.bind_port),
    "tailscale_ip": get_tailscale_ip(),
    "onroad": not is_offroad,
    "e2e": not use_ll,
    "car": car,
  }


class LanDiscoveryResponder:
  """Lightweight UDP broadcast responder (:42100) for same-LAN/hotspot auto-discovery by S25 Ultra app."""

  def __init__(self, server: NTuneWebServer, port: int = DISCOVERY_UDP_PORT):
    self._server = server
    self._port = int(port)
    self._stop = threading.Event()
    self._thread: threading.Thread | None = None

  def start(self) -> None:
    if self._thread is not None:
      return
    self._thread = threading.Thread(target=self._run, name="lan_discovery", daemon=True)
    self._thread.start()

  def stop(self) -> None:
    self._stop.set()
    if self._thread is not None:
      self._thread.join(timeout=2.0)

  def _run(self) -> None:
    sock = None
    try:
      sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
      sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
      try:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
      except OSError:
        pass
      sock.bind(("", self._port))
      sock.settimeout(1.5)
    except OSError as exc:
      cloudlog.warning(f"lan_discovery bind :{self._port} failed: {exc}")
      if sock is not None:
        sock.close()
      return

    try:
      while not self._stop.is_set():
        try:
          data, addr = sock.recvfrom(512)
        except socket.timeout:
          continue
        except OSError:
          break
        if not data:
          continue
        text = data.decode("utf-8", errors="ignore").strip()
        if not (text.startswith("NPILOT_DISCOVER") or '"discover"' in text):
          continue
        try:
          reply = json.dumps(_build_discover_payload(self._server), ensure_ascii=False).encode("utf-8")
          sock.sendto(reply, addr)
        except OSError:
          pass
    finally:
      sock.close()


def create_server(
  host: str = DEFAULT_HOST,
  port: int = DEFAULT_PORT,
  *,
  conf_path: str | None = None,
  params: Any | None = None,
  repo_path: str | None = None,
  start_collector: bool = False,
) -> NTuneWebServer:
  return NTuneWebServer(
    (host, port),
    NTuneWebHandler,
    conf_path=conf_path,
    params=params,
    repo_path=repo_path,
    start_collector=start_collector,
  )


def main() -> None:
  try:
    set_core_affinity([0, 2])
    os.nice(10)
  except Exception:
    pass

  server = create_server(DEFAULT_HOST, DEFAULT_PORT, start_collector=True)
  discovery = LanDiscoveryResponder(server, DISCOVERY_UDP_PORT)
  discovery.start()
  stop_once = threading.Event()

  def _handle_sig(_signum: int, _frame: Any) -> None:
    if not stop_once.is_set():
      stop_once.set()
      threading.Thread(target=server.shutdown, daemon=True).start()

  signal.signal(signal.SIGTERM, _handle_sig)
  signal.signal(signal.SIGINT, _handle_sig)

  cloudlog.info(f"ntune_web listening on {DEFAULT_HOST}:{server.bind_port} ({get_web_url(server.bind_port)})")
  try:
    server.serve_forever(poll_interval=0.5)
  finally:
    discovery.stop()
    server.git_updater.stop()
    server.obd_controller.stop()
    server.can_lab.stop()
    server.hud_controller.stop()
    server.summary_collector.stop()
    server.server_close()


if __name__ == "__main__":
  main()
