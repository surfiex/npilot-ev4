#!/usr/bin/env python3
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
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
from openpilot.selfdrive.controls.ntune import (
  CONF_PATH,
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
  "style-src 'unsafe-inline'; "
  "img-src 'self' data:; "
  "connect-src 'self'; "
  "manifest-src 'self'; "
  "worker-src 'self'"
)

_PWA_MANIFEST: dict[str, Any] = {
  "id": "/",
  "name": "nPilot EV4 제어 센터",
  "short_name": "nPilot",
  "description": "콤마4 EV4 nTune · TURZX HUD · 배터리 · 주행 리포트",
  "start_url": "/",
  "scope": "/",
  "display": "standalone",
  "orientation": "any",
  "background_color": "#f4f6fa",
  "theme_color": "#2563eb",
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
      <stop offset="0%" stop-color="#2563eb"/>
      <stop offset="100%" stop-color="#0f172a"/>
    </linearGradient>
  </defs>
  <rect width="512" height="512" rx="112" fill="url(#bg)"/>
  <circle cx="256" cy="240" r="134" fill="none" stroke="#ffffff" stroke-width="28" opacity="0.96"/>
  <circle cx="256" cy="240" r="34" fill="#38bdf8"/>
  <path d="M126 240h96M290 240h96M256 274v98" stroke="#ffffff" stroke-width="26" stroke-linecap="round"/>
  <path d="M266 196l-28 46h22l-8 42 30-48h-22z" fill="#0f172a"/>
  <text x="256" y="454" text-anchor="middle" font-family="system-ui,sans-serif" font-size="64" font-weight="800" fill="#e2e8f0" letter-spacing="2">nPilot</text>
</svg>
"""

_PWA_SW_JS = r"""const CACHE_NAME = 'npilot-web-v1';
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
    "desc": "OFF 시 차량 순정 ADAS 모드로 동작 (재부팅 필요)",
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
    "label": "SCC 버스 2 개조",
    "kind": "bool",
    "section": "vehicle",
    "default": False,
    "requires_reboot": True,
    "desc": "SCC 레이더 배선이 CAN 버스 2에 연결된 차량 (재부팅 필요)",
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
        pitch = round(math.degrees(float(calib.rpyCalib[1])), 1)
        yaw = round(math.degrees(float(calib.rpyCalib[2])), 1)
        out["calibrated"] = True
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


def _cleanup_error_and_tmp_logs(keep_per_group: int = 3) -> dict[str, Any]:
  removed_files = 0
  freed_bytes = 0
  err_dir = "/data/media/0/npilot_errors"
  if os.path.isdir(err_dir):
    for prefix in ("error_", "car_diag_", "cits_diag_", "console_"):
      try:
        matches = []
        for fn in os.listdir(err_dir):
          fp = os.path.join(err_dir, fn)
          if fn.startswith(prefix) and os.path.isfile(fp):
            matches.append((os.path.getmtime(fp), fp))
        matches.sort(reverse=True)
        for _mt, old_fp in matches[keep_per_group:]:
          try:
            sz = os.path.getsize(old_fp)
            os.unlink(old_fp)
            removed_files += 1
            freed_bytes += sz
          except OSError:
            pass
      except OSError:
        pass

  tmp_dir = "/data/tmp"
  if os.path.isdir(tmp_dir):
    now_s = time.time()
    try:
      for fn in os.listdir(tmp_dir):
        fp = os.path.join(tmp_dir, fn)
        try:
          if now_s - os.path.getmtime(fp) < 300.0:
            continue
          if os.path.isfile(fp):
            sz = os.path.getsize(fp)
            os.unlink(fp)
            removed_files += 1
            freed_bytes += sz
          elif os.path.isdir(fp) and fn.startswith("agnos-"):
            for root, _dirs, files in os.walk(fp):
              for f2 in files:
                try:
                  freed_bytes += os.path.getsize(os.path.join(root, f2))
                except OSError:
                  pass
            shutil.rmtree(fp, ignore_errors=True)
            removed_files += 1
        except OSError:
          pass
    except OSError:
      pass

  return {"removed_files": removed_files, "freed_mb": round(freed_bytes / (1024.0 * 1024.0), 2)}


def _cleanup_old_realdata_routes(keep_segments: int = 40) -> dict[str, Any]:
  removed_dirs = 0
  freed_bytes = 0
  rdir = "/data/media/0/realdata"
  if not os.path.isdir(rdir):
    return {"removed_segments": 0, "freed_gb": 0.0}
  try:
    segs = []
    for fn in os.listdir(rdir):
      fp = os.path.join(rdir, fn)
      if os.path.isdir(fp) and not fn.startswith("."):
        segs.append((os.path.getmtime(fp), fp))
    segs.sort(reverse=True)
    for _mt, old_seg in segs[keep_segments:]:
      try:
        for root, _dirs, files in os.walk(old_seg):
          for f2 in files:
            try:
              freed_bytes += os.path.getsize(os.path.join(root, f2))
            except OSError:
              pass
        shutil.rmtree(old_seg, ignore_errors=True)
        removed_dirs += 1
      except OSError:
        pass
  except OSError:
    pass
  return {"removed_segments": removed_dirs, "freed_gb": round(freed_bytes / (1024.0 ** 3), 2)}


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


def _build_state_payload(server: "NTuneWebServer") -> dict[str, Any]:
  ip = get_local_ip()
  port = server.bind_port
  selected_car = _read_selected_car(server.params)
  veh = server.summary_collector.get_live_vehicle_state()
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
  }


_HUD_KIOSK_HTML = r"""<!DOCTYPE html>
<html lang="ko">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no,viewport-fit=cover">
<meta name="mobile-web-app-capable" content="yes">
<meta name="apple-mobile-web-app-capable" content="yes">
<meta name="apple-mobile-web-app-status-bar-style" content="black">
<title>nPilot 무선 외장 HUD</title>
<style>
*{box-sizing:border-box;margin:0;padding:0;-webkit-tap-highlight-color:transparent;}
html,body{width:100%;height:100%;background:#000;color:#e2e8f0;overflow:hidden;font-family:-apple-system,BlinkMacSystemFont,"Segoe UI",Roboto,"Noto Sans KR",sans-serif;}
#wrap{position:fixed;inset:0;display:flex;align-items:center;justify-content:center;background:#000;}
#hud{width:100%;height:100%;object-fit:contain;display:block;background:#000;}
#bar{position:fixed;left:50%;bottom:14px;transform:translateX(-50%);display:flex;gap:8px;align-items:center;padding:8px 12px;border-radius:999px;background:rgba(15,23,42,.82);border:1px solid rgba(148,163,184,.28);backdrop-filter:blur(10px);transition:opacity .25s ease;z-index:20;flex-wrap:wrap;justify-content:center;}
#bar.hide{opacity:0;pointer-events:none;}
.b{background:#1e293b;color:#f8fafc;border:1px solid #334155;border-radius:999px;padding:6px 12px;font-size:12px;font-weight:700;cursor:pointer;}
.b.on{background:#2563eb;border-color:#60a5fa;}
#st{font-size:11px;color:#94a3b8;padding:0 6px;font-variant-numeric:tabular-nums;}
</style>
</head>
<body>
<div id="wrap"><img id="hud" alt="nPilot 무선 HUD"></div>
<div id="bar">
  <span id="st">연결 중...</span>
  <button class="b" data-p="1">1 주행</button>
  <button class="b" data-p="2">2 제어</button>
  <button class="b" data-p="3">3 배터리</button>
  <button class="b" data-p="4">4 리포트</button>
  <button class="b" id="b-fps">10 FPS</button>
  <button class="b" id="b-fs">전체화면</button>
  <button class="b" onclick="location.href='/'">설정</button>
</div>
<script>
let fps = 10, q = 82, hideTimer = null, wakeLock = null;
const img = document.getElementById("hud"), bar = document.getElementById("bar"), st = document.getElementById("st");
function connect(){
  st.textContent = "무선 " + fps + " FPS";
  img.src = "/api/hud/stream.mjpg?fps=" + fps + "&q=" + q + "&t=" + Date.now();
}
img.onerror = () => { st.textContent = "재연결 중..."; setTimeout(connect, 1500); };
function showBar(){
  bar.classList.remove("hide");
  if(hideTimer) clearTimeout(hideTimer);
  hideTimer = setTimeout(() => bar.classList.add("hide"), 4000);
}
document.body.addEventListener("click", (e) => {
  if(e.target.closest("#bar")){ showBar(); return; }
  if(bar.classList.contains("hide")) showBar(); else bar.classList.add("hide");
});
document.querySelectorAll("[data-p]").forEach(btn => {
  btn.onclick = async () => {
    const p = Number(btn.dataset.p);
    await fetch("/api/hud", {method:"POST", headers:{"Content-Type":"application/json"}, body:JSON.stringify({page:p})});
    showBar();
  };
});
document.getElementById("b-fps").onclick = () => {
  fps = fps === 10 ? 15 : (fps === 15 ? 5 : 10);
  document.getElementById("b-fps").textContent = fps + " FPS";
  connect(); showBar();
};
document.getElementById("b-fs").onclick = async () => {
  try{
    if(!document.fullscreenElement) await document.documentElement.requestFullscreen();
    else await document.exitFullscreen();
  }catch(_e){}
  showBar();
};
async function keepAwake(){
  try{ if("wakeLock" in navigator) wakeLock = await navigator.wakeLock.request("screen"); }catch(_e){}
}
document.addEventListener("visibilitychange", () => { if(document.visibilityState === "visible") keepAwake(); });
keepAwake(); connect(); showBar();
</script>
</body>
</html>
"""


_HTML_PAGE = r"""<!DOCTYPE html>
<html lang="ko">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,viewport-fit=cover">
<meta name="theme-color" id="meta-theme-color" content="#2563eb">
<meta name="color-scheme" content="light dark">
<meta name="mobile-web-app-capable" content="yes">
<meta name="apple-mobile-web-app-capable" content="yes">
<meta name="apple-mobile-web-app-status-bar-style" content="default">
<meta name="apple-mobile-web-app-title" content="nPilot">
<link rel="manifest" href="/manifest.json">
<link rel="icon" type="image/svg+xml" href="/icon.svg">
<link rel="apple-touch-icon" sizes="192x192" href="/icon-192.png">
<title>nPilot 제어 센터</title>
<style>
:root{
  color-scheme:light dark;
  --bg:#f4f6fa;--surface:#ffffff;--surface2:#f8fafc;--border:#e2e8f0;--border-strong:#cbd5e1;
  --header-bg:rgba(255,255,255,.94);--bnav-bg:rgba(255,255,255,.96);
  --text:#0f172a;--text-sub:#475569;--muted:#64748b;
  --accent:#2563eb;--accent-soft:#eff6ff;--accent-border:#bfdbfe;
  --ok:#059669;--ok-soft:#ecfdf5;--ok-border:#a7f3d0;
  --warn:#d97706;--warn-soft:#fffbeb;--warn-border:#fde68a;
  --danger:#dc2626;--danger-soft:#fef2f2;--danger-border:#fecaca;
  --shadow:0 1px 3px rgba(15,23,42,.06),0 1px 2px rgba(15,23,42,.04);
}
[data-theme="dark"]{
  color-scheme:dark;
  --bg:#0b1120;--surface:#111827;--surface2:#1e293b;--border:#263244;--border-strong:#334155;
  --header-bg:rgba(11,17,32,.92);--bnav-bg:rgba(15,23,42,.95);
  --text:#f1f5f9;--text-sub:#cbd5e1;--muted:#94a3b8;
  --accent:#3b82f6;--accent-soft:rgba(59,130,246,.16);--accent-border:rgba(59,130,246,.42);
  --ok:#10b981;--ok-soft:rgba(16,185,129,.16);--ok-border:rgba(16,185,129,.42);
  --warn:#f59e0b;--warn-soft:rgba(245,158,11,.16);--warn-border:rgba(245,158,11,.42);
  --danger:#f87171;--danger-soft:rgba(239,68,68,.16);--danger-border:rgba(239,68,68,.42);
  --shadow:0 2px 8px rgba(0,0,0,.35);
}
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent;}
body{margin:0;background:var(--bg);color:var(--text);font-family:-apple-system,BlinkMacSystemFont,"Noto Sans KR","Segoe UI",sans-serif;font-size:15px;line-height:1.45;padding-bottom:calc(84px + env(safe-area-inset-bottom,0px));overscroll-behavior-y:contain;word-break:keep-all;overflow-wrap:break-word;transition:background .15s,color .15s;}
header{position:sticky;top:0;z-index:30;background:var(--header-bg);backdrop-filter:blur(12px);border-bottom:1px solid var(--border);box-shadow:0 1px 2px rgba(15,23,42,.04);padding-top:env(safe-area-inset-top,0px);}
.header-inner{max-width:1140px;margin:0 auto;padding:10px 14px 9px;}
.top-row{display:flex;align-items:center;justify-content:space-between;gap:8px;}
.brand{display:flex;align-items:center;gap:9px;min-width:0;flex:1;}
.brand-dot{width:10px;height:10px;border-radius:50%;background:var(--accent);box-shadow:0 0 0 4px var(--accent-soft);flex-shrink:0;}
.brand-dot.onroad{background:var(--ok);box-shadow:0 0 0 4px var(--ok-soft);}
.title{font-size:16.5px;font-weight:800;letter-spacing:-.3px;color:var(--text);white-space:nowrap;overflow:hidden;text-overflow:ellipsis;}
.m-head-title{display:none;font-size:16px;font-weight:800;letter-spacing:-.2px;color:var(--text);white-space:nowrap;overflow:hidden;text-overflow:ellipsis;}
.m-status-chip{display:none;padding:4px 9px;border-radius:999px;font-size:11.5px;font-weight:800;border:1px solid var(--border);background:var(--surface2);color:var(--text-sub);white-space:nowrap;flex-shrink:0;}
.m-status-chip.onroad{color:var(--ok);border-color:var(--ok-border);background:var(--ok-soft);}
.m-status-chip.offroad{color:var(--accent);border-color:var(--accent-border);background:var(--accent-soft);}
.m-status-chip.warn{color:var(--warn);border-color:var(--warn-border);background:var(--warn-soft);}
.icon-btn{border:1px solid var(--border-strong);background:var(--surface);color:var(--text);border-radius:10px;min-width:36px;height:36px;padding:0 9px;font-size:14px;font-weight:700;cursor:pointer;display:inline-flex;align-items:center;justify-content:center;gap:4px;touch-action:manipulation;flex-shrink:0;}
.icon-btn:active{transform:scale(.95);}
.bottom-nav{display:none;}
.drive-sub-bar{display:none;}
.low-disk-banner{display:none;align-items:center;justify-content:space-between;gap:10px;padding:10px 13px;margin-bottom:12px;border-radius:12px;background:var(--warn-soft);border:1px solid var(--warn-border);color:var(--warn);font-size:12.5px;font-weight:700;}
.low-disk-banner.show{display:flex;}
.disk-bar{display:flex;height:12px;border-radius:999px;overflow:hidden;background:var(--surface2);border:1px solid var(--border);margin:10px 0;}
.disk-seg{height:100%;min-width:2px;}
.disk-rows{display:flex;flex-direction:column;gap:6px;margin-top:8px;}
.disk-row{display:flex;align-items:center;justify-content:space-between;gap:10px;padding:8px 10px;border-radius:10px;background:var(--surface2);border:1px solid var(--border);font-size:12.5px;}
.disk-dot{width:9px;height:9px;border-radius:50%;flex-shrink:0;}
.term-chips{display:flex;flex-wrap:wrap;gap:6px;margin-top:10px;}
.term-chip{padding:7px 11px;min-height:36px;border-radius:10px;border:1px solid var(--border-strong);background:var(--surface2);color:var(--text);font-size:12.5px;font-weight:700;cursor:pointer;touch-action:manipulation;}
.term-chip:hover:not(:disabled){border-color:var(--accent);color:var(--accent);}
.term-screen{margin-top:10px;background:#090e1a;color:#e2e8f0;border:1px solid #1e293b;border-radius:12px;padding:11px 12px;font-family:ui-monospace,SFMono-Regular,Menlo,Consolas,monospace;font-size:12px;line-height:1.5;min-height:240px;max-height:400px;overflow-y:auto;white-space:pre-wrap;word-break:break-word;}
.term-entry{margin-bottom:4px;}
.term-entry.cmd{color:#60a5fa;font-weight:700;}
.term-entry.err{color:#f87171;}
.term-entry.warn{color:#fbbf24;}
.term-entry.info{color:#94a3b8;}
.term-input-row{display:flex;gap:8px;margin-top:10px;align-items:center;}
.term-input-row input{font-family:ui-monospace,SFMono-Regular,Menlo,Consolas,monospace;background:#090e1a;color:#e2e8f0;border-color:#334155;}
@media (max-width:899px){
  body{padding-bottom:calc(96px + env(safe-area-inset-bottom,0px));}
  .header-inner{padding:8px 12px;}
  .meta{display:none !important;}
  .desk-only{display:none !important;}
  .m-head-title{display:block;}
  .m-status-chip{display:inline-flex;align-items:center;gap:4px;}
  .title.desk-brand{display:none;}
  .mobile-back-bar{display:none !important;}
  .m-only{display:inline-flex !important;}
  body.mobile-menu-open #btn-m-menu-back{display:none !important;}
  .card-head{flex-wrap:wrap;}
  .tbl td:last-child{white-space:normal;word-break:break-word;}
  input[type=text],input[type=search],input[type=number],select,textarea{font-size:16px !important;}
  .btn{min-height:44px;}
  .bottom-nav{position:fixed;left:0;right:0;bottom:0;z-index:40;display:grid;grid-template-columns:repeat(5,minmax(0,1fr));background:var(--bnav-bg);backdrop-filter:blur(14px);border-top:1px solid var(--border);padding:6px 6px calc(6px + env(safe-area-inset-bottom,0px));box-shadow:0 -4px 16px rgba(15,23,42,.08);}
  .bnav-btn{border:none;background:transparent;color:var(--muted);display:flex;flex-direction:column;align-items:center;justify-content:center;gap:2px;padding:5px 2px;border-radius:11px;cursor:pointer;touch-action:manipulation;font-family:inherit;min-height:50px;}
  .bnav-btn .bi{font-size:19px;line-height:1.1;}
  .bnav-btn .bl{font-size:10.5px;font-weight:800;letter-spacing:-.2px;white-space:nowrap;}
  .bnav-btn.active{color:var(--accent);background:var(--accent-soft);}
  .drive-sub-bar{display:flex;gap:6px;overflow-x:auto;padding-bottom:10px;margin-bottom:4px;scrollbar-width:none;}
  .drive-sub-bar::-webkit-scrollbar{display:none;}
  .drive-pill{flex-shrink:0;padding:7px 12px;border-radius:999px;border:1px solid var(--border-strong);background:var(--surface);color:var(--text-sub);font-size:12.5px;font-weight:800;cursor:pointer;touch-action:manipulation;}
  .drive-pill.active{background:var(--accent);border-color:var(--accent);color:#fff;}
  #toast{bottom:calc(78px + env(safe-area-inset-bottom,0px)) !important;}
  .term-chips{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));}
  .row-btns .btn{flex:1 1 calc(50% - 4px);}
}
.m-only{display:none;}
.meta{display:flex;align-items:center;gap:8px;margin-top:8px;flex-wrap:wrap;font-size:12px;color:var(--muted);}
.pill{display:inline-flex;align-items:center;gap:5px;padding:3px 10px;border-radius:999px;font-weight:700;font-size:12px;background:var(--surface2);border:1px solid var(--border);color:var(--text-sub);}
.pill.onroad{color:var(--ok);border-color:var(--ok-border);background:var(--ok-soft);}
.pill.offroad{color:var(--accent);border-color:var(--accent-border);background:var(--accent-soft);}
.btn{border:1px solid var(--border-strong);background:var(--surface);color:var(--text);border-radius:10px;padding:8px 13px;font-size:13px;font-weight:700;cursor:pointer;min-height:40px;display:inline-flex;align-items:center;justify-content:center;gap:6px;transition:background .12s,transform .1s;}
.btn:hover:not(:disabled){background:var(--surface2);}
.btn:active:not(:disabled){transform:scale(.98);}
.btn:disabled{opacity:.48;cursor:not-allowed;}
.btn.primary{background:var(--accent);border-color:var(--accent);color:#fff;}
.btn.primary:hover:not(:disabled){background:#1d4ed8;}
.btn.ok{background:var(--ok);border-color:var(--ok);color:#fff;}
.btn.warn{background:var(--warn-soft);border-color:var(--warn-border);color:#92400e;}
.btn.danger{background:var(--danger-soft);border-color:var(--danger-border);color:var(--danger);}
.layout{max-width:1180px;margin:0 auto;padding:12px 14px 20px;}
.nav-wrap{background:transparent;padding:0;}
.vmenu-search-wrap{margin-bottom:12px;}
.vmenu-search{width:100%;background:var(--surface);color:var(--text);border:1px solid var(--border-strong);border-radius:12px;padding:10px 13px;font-size:14px;font-family:inherit;box-shadow:var(--shadow);}
.vmenu-search:focus{outline:none;border-color:var(--accent);}
.vmenu-groups{display:flex;flex-direction:column;gap:14px;}
.vmenu-group-head{display:flex;align-items:baseline;justify-content:space-between;gap:8px;padding:0 4px 5px;}
.vmenu-group-title{font-size:12.5px;font-weight:800;color:var(--text-sub);letter-spacing:-.1px;}
.vmenu-group-sub{font-size:11.5px;color:var(--muted);}
.vmenu-card{background:var(--surface);border:1px solid var(--border);border-radius:15px;box-shadow:var(--shadow);overflow:hidden;}
.vmenu-item{width:100%;display:flex;align-items:center;justify-content:space-between;gap:10px;padding:12px 14px;border:none;border-bottom:1px solid var(--border);background:var(--surface);color:var(--text);text-align:left;cursor:pointer;transition:background .12s;touch-action:manipulation;}
.vmenu-item:last-child{border-bottom:none;}
.vmenu-item:hover{background:var(--surface2);}
.vmenu-item.active{background:var(--accent);color:#fff;}
.vmenu-left{display:flex;align-items:center;gap:11px;min-width:0;flex:1;}
.vmenu-ico{font-size:18px;line-height:1;flex-shrink:0;width:24px;text-align:center;}
.vmenu-txt{min-width:0;flex:1;}
.vmenu-lbl{font-size:14px;font-weight:800;line-height:1.25;white-space:nowrap;overflow:hidden;text-overflow:ellipsis;}
.vmenu-sub{font-size:11.5px;color:var(--muted);margin-top:2px;white-space:nowrap;overflow:hidden;text-overflow:ellipsis;}
.vmenu-item.active .vmenu-sub{color:rgba(255,255,255,.88);}
.vmenu-right{display:flex;align-items:center;gap:6px;flex-shrink:0;}
.vmenu-badge{padding:2px 7px;border-radius:999px;font-size:11px;font-weight:800;background:var(--accent);color:#fff;}
.vmenu-item.active .vmenu-badge{background:#fff;color:var(--accent);}
.vmenu-dot{display:inline-block;width:7px;height:7px;border-radius:50%;margin-right:5px;vertical-align:middle;}
.vmenu-chev{font-size:16px;font-weight:800;color:var(--muted);}
.vmenu-item.active .vmenu-chev{color:rgba(255,255,255,.9);}
.mobile-back-bar{position:sticky;top:calc(82px + env(safe-area-inset-top,0px));z-index:22;display:flex;align-items:center;justify-content:space-between;gap:10px;padding:9px 12px;margin-bottom:12px;border-radius:14px;background:rgba(255,255,255,.96);backdrop-filter:blur(8px);border:1px solid var(--border);box-shadow:var(--shadow);}
.mobile-back-btn{display:inline-flex;align-items:center;gap:5px;padding:7px 12px;border-radius:10px;border:1px solid var(--border-strong);background:var(--surface2);color:var(--text);font-size:13px;font-weight:800;cursor:pointer;min-height:36px;flex-shrink:0;}
.mobile-back-meta{min-width:0;flex:1;text-align:center;}
.mobile-back-title{font-size:14px;font-weight:800;color:var(--text);white-space:nowrap;overflow:hidden;text-overflow:ellipsis;}
.mobile-back-group{font-size:11px;color:var(--muted);}
.content{padding-top:0;min-width:0;}
.grid{display:grid;grid-template-columns:1fr;gap:12px;}
.span-2{grid-column:1 / -1;}
@media (max-width:899px){
  body.mobile-menu-open .nav-wrap{display:block;}
  body.mobile-menu-open .content{display:none;}
  body:not(.mobile-menu-open) .nav-wrap{display:none;}
  body:not(.mobile-menu-open) .content{display:block;}
}
@media (min-width:900px){
  .layout{display:grid;grid-template-columns:284px minmax(0,1fr);gap:22px;padding:18px 20px;align-items:start;}
  .nav-wrap{position:sticky;top:96px;max-height:calc(100vh - 112px);overflow-y:auto;padding-right:2px;}
  .mobile-back-bar{display:none !important;}
  .content{padding-top:0;}
  .grid{grid-template-columns:repeat(2,minmax(0,1fr));gap:14px;}
}
.card{background:var(--surface);border:1px solid var(--border);border-radius:14px;padding:15px 16px;box-shadow:var(--shadow);display:flex;flex-direction:column;min-width:0;transition:opacity .15s ease;}
.card.inactive-hint{opacity:.62;background:var(--surface2);}
.card.dimmed{opacity:.46;pointer-events:none;background:var(--surface2);}
.card-head{display:flex;align-items:flex-start;justify-content:space-between;gap:10px;}
.card-title{font-weight:700;font-size:15px;color:var(--text);line-height:1.35;}
.rec-tag{display:inline-block;margin-left:6px;padding:1px 7px;border-radius:999px;font-size:11px;font-weight:800;background:var(--ok-soft);color:var(--ok);border:1px solid var(--ok-border);vertical-align:middle;}
.card-key{font-size:11px;color:var(--muted);font-family:ui-monospace,SFMono-Regular,Consolas,monospace;margin-top:2px;}
body.hide-dev-keys .card-key{display:none;}
.card-desc{font-size:12.5px;color:var(--text-sub);margin-top:5px;line-height:1.45;}
.search-row{display:flex;align-items:center;gap:8px;margin-bottom:12px;}
.search-row input[type=search]{flex:1;min-width:0;background:var(--surface);color:var(--text);border:1px solid var(--border-strong);border-radius:12px;padding:9px 13px;font-size:13.5px;font-family:inherit;box-shadow:var(--shadow);}
.search-row input[type=search]:focus{outline:none;border-color:var(--accent);}
.preset-box{background:var(--surface);border:1px solid var(--border);border-radius:14px;padding:14px 16px;box-shadow:var(--shadow);}
.preset-head{display:flex;align-items:center;justify-content:space-between;gap:8px;flex-wrap:wrap;margin-bottom:10px;}
.preset-grid{display:grid;grid-template-columns:1fr;gap:8px;}
@media (min-width:640px){.preset-grid{grid-template-columns:repeat(3,minmax(0,1fr));}}
.preset-card{text-align:left;padding:11px 13px;border-radius:12px;border:1px solid var(--border-strong);background:var(--surface2);cursor:pointer;transition:border-color .12s,background .12s,box-shadow .12s;color:var(--text);}
.preset-card:hover{border-color:var(--accent);}
.preset-card.active{border-color:var(--accent);background:var(--accent-soft);box-shadow:0 0 0 1px var(--accent);}
.preset-top{display:flex;align-items:center;justify-content:space-between;gap:6px;}
.preset-title{font-weight:800;font-size:14px;color:var(--text);}
.preset-tag{font-size:11px;font-weight:800;padding:2px 8px;border-radius:999px;background:var(--surface);border:1px solid var(--border);color:var(--text-sub);}
.preset-card.active .preset-tag{background:var(--accent);border-color:var(--accent);color:#fff;}
.preset-sub{font-size:12px;color:var(--text-sub);margin-top:4px;line-height:1.35;}
.sec-head{display:flex;align-items:baseline;justify-content:space-between;gap:8px;flex-wrap:wrap;padding:10px 2px 2px;border-top:1px dashed var(--border);margin-top:6px;}
.sec-head.first{border-top:none;margin-top:0;padding-top:2px;}
.sec-title{font-size:14.5px;font-weight:800;color:var(--text);letter-spacing:-.2px;}
.sec-sub{font-size:12px;color:var(--muted);margin-top:2px;}
.off-pill{font-size:11.5px;font-weight:800;padding:3px 9px;border-radius:999px;background:var(--warn-soft);color:#92400e;border:1px solid var(--warn-border);}
.adv-btn{width:100%;display:flex;align-items:center;justify-content:space-between;gap:8px;padding:10px 14px;border-radius:12px;border:1px dashed var(--border-strong);background:var(--surface2);color:var(--text-sub);font-size:12.5px;font-weight:700;cursor:pointer;transition:border-color .12s,color .12s;}
.adv-btn:hover{border-color:var(--accent);color:var(--accent);}
.val-badge{background:var(--surface2);border:1px solid var(--border);border-radius:8px;padding:4px 10px;font-weight:800;font-size:14px;font-variant-numeric:tabular-nums;min-width:74px;text-align:center;color:var(--text);white-space:nowrap;flex-shrink:0;}
.val-badge.changed{border-color:var(--ok-border);background:var(--ok-soft);color:var(--ok);}
.stepper-wrap{margin-top:auto;padding-top:12px;}
.unit-row{display:flex;align-items:center;justify-content:space-between;gap:6px;margin-bottom:8px;flex-wrap:wrap;}
.unit-chips{display:flex;align-items:center;gap:5px;flex-wrap:wrap;}
.unit-lbl{font-size:11px;font-weight:700;color:var(--muted);margin-right:2px;}
.unit-chip{padding:4px 10px;min-height:30px;border-radius:8px;border:1px solid var(--border-strong);background:var(--surface2);color:var(--text-sub);font-size:12px;font-weight:800;font-variant-numeric:tabular-nums;cursor:pointer;touch-action:manipulation;transition:background .1s,color .1s,border-color .1s;}
.unit-chip.active{background:var(--accent);border-color:var(--accent);color:#fff;}
.unit-chip:disabled{opacity:.45;cursor:not-allowed;}
.stepper-row{display:flex;align-items:center;gap:10px;}
.step-btn{min-width:76px;height:46px;padding:0 10px;border-radius:11px;border:1px solid var(--border-strong);background:var(--surface2);color:var(--text);font-size:15px;font-weight:800;font-variant-numeric:tabular-nums;cursor:pointer;flex-shrink:0;touch-action:manipulation;display:inline-flex;align-items:center;justify-content:center;gap:2px;user-select:none;transition:background .1s,transform .08s;}
.step-btn:hover:not(:disabled){background:#eef2f7;}
.step-btn:active:not(:disabled){background:#dbeafe;border-color:var(--accent);color:var(--accent);transform:scale(.97);}
.step-btn:disabled{opacity:.45;cursor:not-allowed;}
.gauge-track{flex:1;height:10px;background:var(--surface2);border:1px solid var(--border);border-radius:999px;position:relative;pointer-events:none;user-select:none;touch-action:pan-y;}
.gauge-fill{height:100%;background:var(--accent);border-radius:999px;transition:width .08s ease;}
.gauge-dot{position:absolute;top:50%;width:16px;height:16px;border-radius:50%;background:#fff;border:3px solid var(--accent);transform:translate(-50%,-50%);box-shadow:0 1px 4px rgba(15,23,42,.22);transition:left .08s ease;}
.sub-row{display:flex;justify-content:space-between;align-items:center;margin-top:7px;font-size:11.5px;color:var(--muted);gap:8px;flex-wrap:wrap;}
.link-btn{background:none;border:none;color:var(--accent);font-size:12px;font-weight:700;padding:4px 6px;cursor:pointer;touch-action:manipulation;}
.link-btn:disabled{opacity:.45;cursor:not-allowed;}
.sub-group-title{font-size:12.5px;font-weight:800;color:var(--accent);letter-spacing:-.1px;padding:8px 2px 0;border-top:1px dashed var(--border);margin-top:4px;display:flex;align-items:center;gap:6px;}
.sub-group-title.first{border-top:none;margin-top:0;padding-top:2px;}
.mini-lbl{font-size:12px;font-weight:700;color:var(--text-sub);margin-top:12px;margin-bottom:4px;}
.switch-row{display:flex;align-items:center;justify-content:space-between;gap:14px;}
.toggle{width:54px;height:32px;border-radius:999px;border:1px solid var(--border-strong);background:#cbd5e1;position:relative;cursor:pointer;flex-shrink:0;transition:background .15s,border-color .15s;touch-action:manipulation;}
.toggle::after{content:"";position:absolute;top:3px;left:3px;width:24px;height:24px;border-radius:50%;background:#fff;box-shadow:0 1px 3px rgba(0,0,0,.2);transition:transform .15s;}
.toggle.on{background:var(--ok);border-color:var(--ok);}
.toggle.on::after{transform:translateX(22px);}
.toggle:disabled{opacity:.45;cursor:not-allowed;}
.choices{display:grid;grid-template-columns:repeat(auto-fit,minmax(88px,1fr));gap:8px;margin-top:8px;}
.choice-btn{padding:10px 6px;border-radius:10px;border:1px solid var(--border-strong);background:var(--surface2);color:var(--text);font-weight:700;font-size:13px;cursor:pointer;min-height:44px;touch-action:manipulation;}
.choice-btn.active{background:var(--accent);border-color:var(--accent);color:#fff;}
.choice-btn:disabled{opacity:.45;cursor:not-allowed;}
.banner{border-radius:12px;padding:11px 14px;font-size:13px;font-weight:600;border:1px solid var(--accent-border);background:var(--accent-soft);color:#1e40af;}
.banner.warn{border-color:var(--warn-border);background:var(--warn-soft);color:#92400e;}
.group-bar{display:flex;justify-content:space-between;align-items:center;gap:10px;flex-wrap:wrap;padding:2px 0;}
.sec-label{font-size:13px;font-weight:800;color:var(--text-sub);letter-spacing:-.1px;display:flex;align-items:center;gap:6px;}
.stat-grid{display:grid;grid-template-columns:1fr;gap:10px;margin-top:10px;}
@media (min-width:640px){.stat-grid{grid-template-columns:repeat(2,minmax(0,1fr));}}
.stat-box{background:var(--surface2);border:1px solid var(--border);border-radius:11px;padding:11px 12px;}
.stat-k{font-size:11.5px;color:var(--muted);font-weight:700;}
.stat-v{font-size:14px;font-weight:800;color:var(--text);margin-top:3px;word-break:keep-all;}
.stat-sub{font-size:11.5px;color:var(--text-sub);margin-top:2px;}
.row-btns{display:flex;gap:8px;flex-wrap:wrap;margin-top:12px;}
.log-box{margin-top:10px;background:#0f172a;color:#e2e8f0;border-radius:10px;padding:11px 12px;font-family:ui-monospace,SFMono-Regular,Consolas,monospace;font-size:12px;max-height:200px;overflow:auto;white-space:pre-wrap;word-break:break-all;}
.kpi-grid{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:8px;margin-top:10px;}
@media (min-width:640px){.kpi-grid{grid-template-columns:repeat(3,minmax(0,1fr));}}
.trip-list{display:flex;flex-direction:column;gap:8px;margin-top:10px;max-height:260px;overflow:auto;}
.trip-row{display:flex;align-items:center;justify-content:space-between;gap:10px;padding:10px 12px;border-radius:11px;border:1px solid var(--border);background:var(--surface2);cursor:pointer;}
.trip-row.active{border-color:var(--accent);background:var(--accent-soft);}
.trip-main{min-width:0;flex:1;}
.trip-title{font-weight:700;font-size:13.5px;color:var(--text);}
.trip-sub{font-size:12px;color:var(--text-sub);margin-top:2px;}
.tbl-wrap{overflow-x:auto;max-width:100%;margin-top:10px;}
.tbl{width:100%;border-collapse:collapse;font-size:12.5px;}
.tbl th,.tbl td{padding:7px 8px;border-bottom:1px solid var(--border);text-align:right;white-space:nowrap;}
.tbl th:first-child,.tbl td:first-child{text-align:left;font-weight:700;}
.tbl th{color:var(--muted);font-weight:700;font-size:11.5px;}
.diag-list{display:flex;flex-direction:column;gap:6px;margin-top:10px;}
.diag-item{padding:8px 11px;border-radius:9px;background:var(--warn-soft);border:1px solid var(--warn-border);color:#92400e;font-size:12.5px;font-weight:600;}
.diag-ok{padding:8px 11px;border-radius:9px;background:var(--ok-soft);border:1px solid var(--ok-border);color:var(--ok);font-size:12.5px;font-weight:600;}
.advisor-card{border:1px solid var(--accent-border, rgba(37,99,235,.28));background:linear-gradient(155deg,var(--accent-soft, rgba(37,99,235,.06)) 0%,var(--surface) 58%);}
.adv-scope-bar{display:flex;gap:6px;flex-wrap:wrap;margin-top:8px;}
.adv-scope-btn{border:1px solid var(--border-strong);background:var(--surface2);color:var(--muted);border-radius:999px;padding:6px 12px;font-size:12px;font-weight:700;cursor:pointer;}
.adv-scope-btn.active{background:var(--accent);border-color:var(--accent);color:#fff;}
.adv-prog-wrap{margin-top:10px;padding:10px 12px;border-radius:11px;background:var(--surface2);border:1px solid var(--border);}
.adv-prog-head{display:flex;justify-content:space-between;align-items:center;gap:8px;font-size:12px;font-weight:700;}
.adv-prog-track{height:7px;border-radius:999px;background:var(--border-strong);overflow:hidden;margin:7px 0 6px;}
.adv-prog-fill{height:100%;border-radius:999px;background:var(--accent);transition:width .25s ease;}
.adv-prog-fill.ready{background:var(--ok);}
.adv-prog-fill.collecting{background:var(--warn, #d97706);}
.adv-prog-meta{font-size:11.5px;color:var(--muted);display:flex;flex-wrap:wrap;gap:8px;}
.adv-list{display:flex;flex-direction:column;gap:8px;margin-top:10px;}
.adv-item{padding:11px 12px;border-radius:12px;background:var(--surface);border:1px solid var(--border-strong);display:flex;flex-direction:column;gap:7px;}
.adv-item.sev-high{border-color:var(--danger, #dc2626);}
.adv-item.sev-medium{border-color:var(--warn-border, #f59e0b);}
.adv-item-top{display:flex;justify-content:space-between;align-items:flex-start;gap:8px;flex-wrap:wrap;}
.adv-badges{display:flex;gap:5px;flex-wrap:wrap;align-items:center;}
.adv-badge{font-size:11px;font-weight:800;padding:2px 7px;border-radius:999px;background:var(--surface2);color:var(--muted);border:1px solid var(--border);}
.adv-badge.cat{background:var(--accent-soft, rgba(37,99,235,.1));color:var(--accent);border-color:transparent;}
.adv-badge.sev-high{background:#fef2f2;color:#b91c1c;border-color:#fecaca;}
.adv-badge.sev-medium{background:var(--warn-soft);color:#92400e;border-color:var(--warn-border);}
.adv-badge.sev-low{background:var(--surface2);color:var(--muted);}
.adv-badge.conf-high{background:var(--ok-soft);color:var(--ok);border-color:var(--ok-border);}
.adv-title{font-size:13.5px;font-weight:800;color:var(--text);}
.adv-reason{font-size:12px;color:var(--muted);line-height:1.45;}
.adv-val-row{display:flex;justify-content:space-between;align-items:center;gap:8px;flex-wrap:wrap;}
.adv-vals{display:inline-flex;align-items:center;gap:7px;font-variant-numeric:tabular-nums;font-size:13px;font-weight:800;padding:5px 10px;border-radius:9px;background:var(--surface2);border:1px solid var(--border);}
.adv-vals .cur{color:var(--muted);font-weight:700;}
.adv-vals .rec{color:var(--accent);}
.adv-vals .dlt{font-size:11.5px;font-weight:700;color:var(--ok);}
.adv-ok-chips{display:flex;flex-wrap:wrap;gap:6px;margin-top:10px;}
.adv-ok-chip{font-size:11.5px;font-weight:700;padding:4px 9px;border-radius:999px;background:var(--ok-soft);border:1px solid var(--ok-border);color:var(--ok);}
.adv-mini-chips{display:flex;flex-wrap:wrap;gap:6px;margin-top:8px;}
.adv-mini-chip{font-size:12px;font-weight:700;padding:4px 9px;border-radius:9px;background:var(--surface);border:1px solid var(--border-strong);color:var(--text);}
.hud-preview-box{margin-top:10px;background:#090c10;border-radius:12px;padding:8px;border:2px solid #334155;}
.hud-preview-img{display:block;width:100%;aspect-ratio:1920/462;border-radius:8px;object-fit:contain;background:#0b101a;}
.page-cards{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:8px;margin-top:10px;}
@media (min-width:960px){.page-cards{grid-template-columns:repeat(3,minmax(0,1fr));}}
.page-btn{padding:10px 11px;border-radius:11px;border:1px solid var(--border-strong);background:var(--surface2);text-align:left;cursor:pointer;color:var(--text);touch-action:manipulation;}
.page-btn.active{background:var(--accent);border-color:var(--accent);color:#fff;}
.page-btn .pt{font-weight:800;font-size:13.5px;}
.page-btn .ps{font-size:11px;opacity:.85;margin-top:3px;line-height:1.35;}
input[type=text],select,textarea{width:100%;background:var(--surface2);color:var(--text);border:1px solid var(--border-strong);border-radius:10px;padding:10px 12px;font-size:14px;font-family:inherit;}
input[type=text]:disabled,select:disabled{opacity:.55;color:var(--muted);cursor:not-allowed;}
textarea{min-height:170px;font-family:ui-monospace,SFMono-Regular,Consolas,monospace;font-size:12px;}
select{min-height:44px;font-weight:600;}
#toast{position:fixed;left:50%;bottom:20px;transform:translateX(-50%) translateY(90px);background:#0f172a;color:#fff;padding:10px 18px;border-radius:999px;font-size:13px;font-weight:700;box-shadow:0 8px 24px rgba(15,23,42,.25);transition:transform .18s ease,opacity .18s ease;opacity:0;z-index:60;max-width:92vw;text-align:center;}
#toast.show{transform:translateX(-50%) translateY(0);opacity:1;}
#toast.err{background:var(--danger);}
#toast.ok{background:var(--ok);}
.agy-seg-bar{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:6px;padding:4px;border-radius:12px;background:var(--surface2);border:1px solid var(--border);margin-top:10px;}
.agy-seg-btn{padding:9px 6px;border-radius:9px;border:1px solid transparent;background:transparent;color:var(--text-sub);font-size:12.5px;font-weight:800;cursor:pointer;touch-action:manipulation;}
.agy-seg-btn.active{background:var(--accent);color:#fff;box-shadow:0 1px 4px rgba(37,99,235,.22);}
.agy-chips{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:6px;margin:10px 0;}
@media (min-width:640px){.agy-chips{display:flex;flex-wrap:wrap;}}
.agy-chip{padding:8px 10px;border-radius:10px;border:1px solid var(--border-strong);background:var(--surface2);color:var(--text);font-size:12px;font-weight:700;cursor:pointer;text-align:left;}
.agy-chip.accent{border-color:var(--accent-border, rgba(37,99,235,.35));color:var(--accent);background:var(--accent-soft, rgba(37,99,235,.07));}
.agy-chat-box{display:flex;flex-direction:column;gap:8px;max-height:440px;overflow-y:auto;padding:10px;border-radius:12px;border:1px solid var(--border);background:var(--surface2);margin-top:8px;}
.agy-msg{max-width:95%;padding:10px 12px;border-radius:13px;font-size:13px;line-height:1.52;word-break:break-word;}
.agy-msg.user{align-self:flex-end;background:var(--accent);color:#fff;white-space:pre-wrap;}
.agy-msg.assistant{align-self:flex-start;background:var(--surface);border:1px solid var(--border);color:var(--text);width:100%;}
.agy-msg.status{align-self:flex-start;background:var(--accent-soft, rgba(37,99,235,.08));border:1px dashed var(--accent);color:var(--accent);font-size:12px;font-weight:700;}
.agy-msg code{background:rgba(15,23,42,.08);padding:1px 5px;border-radius:5px;font-family:ui-monospace,Consolas,monospace;font-size:11.5px;}
.agy-md-h{font-weight:800;font-size:13.5px;color:var(--text);margin:8px 0 4px;}
.agy-md-h:first-child{margin-top:0;}
.agy-md-p{margin:4px 0;}
.agy-md-ul{margin:4px 0;padding-left:18px;}
.agy-md-ul li{margin:2px 0;}
.agy-md-bq{margin:6px 0;padding:5px 10px;border-left:3px solid var(--accent);background:var(--surface2);border-radius:0 8px 8px 0;font-size:12px;color:var(--text-sub);}
.agy-md-hr{border:none;border-top:1px solid var(--border);margin:8px 0;}
.agy-md-tbl-wrap{overflow-x:auto;margin:6px 0;border:1px solid var(--border);border-radius:9px;}
.agy-md-tbl{width:100%;border-collapse:collapse;font-size:12px;}
.agy-md-tbl th,.agy-md-tbl td{padding:6px 8px;border-bottom:1px solid var(--border);text-align:left;vertical-align:top;}
.agy-md-tbl th{background:var(--surface2);font-weight:800;white-space:nowrap;}
.agy-md-tbl tr:last-child td{border-bottom:none;}
.agy-tune-card{padding:11px 12px;border-radius:12px;border:1px solid var(--border-strong);background:var(--surface);margin-top:8px;}
.agy-tune-card.pending{border-color:var(--accent);}
.agy-tune-row{padding:8px 9px;border-radius:9px;background:var(--surface2);border:1px solid var(--border);margin-top:6px;}
.agy-tune-val{font-family:ui-monospace,Consolas,monospace;font-size:12.5px;font-weight:800;color:var(--accent);margin-top:3px;}
.agy-composer{display:flex;gap:8px;align-items:flex-end;margin-top:10px;}
.agy-composer textarea{min-height:46px;max-height:120px;font-family:inherit;font-size:13.5px;resize:vertical;}
</style>
</head>
<body class="hide-dev-keys">
<header>
  <div class="header-inner">
    <div class="top-row">
      <div class="brand">
        <button class="icon-btn m-only" id="btn-m-menu-back" type="button" onclick="openMobileMenu()" aria-label="전체 메뉴" title="전체 메뉴">←</button>
        <span class="brand-dot" id="brand-dot"></span>
        <div class="title desk-brand">nPilot 제어 센터</div>
        <div class="m-head-title" id="m-head-title">nPilot</div>
      </div>
      <div style="display:flex;align-items:center;gap:6px;flex-shrink:0">
        <span class="m-status-chip offroad" id="m-status-chip">대기</span>
        <button class="icon-btn" id="btn-theme-toggle" type="button" onclick="cycleTheme()" title="테마 전환 (자동/다크/라이트)" aria-label="테마 전환">🌓</button>
        <button class="btn desk-only" id="btn-dev-keys" type="button" onclick="toggleDevKeys()" style="padding:6px 10px;min-height:36px;font-size:12px">개발자 키: OFF</button>
        <button class="btn primary desk-only" id="btn-pwa-install" style="display:none" onclick="triggerPwaInstall()">앱 설치</button>
        <button class="icon-btn" type="button" onclick="loadState(true)" title="새로고침" aria-label="새로고침">↻</button>
      </div>
    </div>
    <div class="meta">
      <span id="status-pill" class="pill offroad">상태 확인중</span>
      <span id="car-pill" class="pill">차량: -</span>
      <span id="git-pill" class="pill">Git: -</span>
      <span id="url-text" style="font-family:monospace;">-</span>
    </div>
  </div>
</header>
<div class="layout">
  <nav class="nav-wrap">
    <div class="vmenu-search-wrap">
      <input type="search" id="v-menu-search" class="vmenu-search" placeholder="🔍 전체 메뉴 · 설정 빠르게 찾기 (예: 추월, 비상등, OBD, SOH...)" oninput="onMenuSearch(this.value)">
    </div>
    <div class="vmenu-groups" id="tabs"></div>
  </nav>
  <main class="content">
    <div class="low-disk-banner" id="low-disk-banner">
      <span id="low-disk-text">⚠️ 저장 공간이 부족합니다</span>
      <button type="button" class="btn warn" style="min-height:34px;padding:4px 10px;font-size:12px;flex-shrink:0" onclick="navigateToTab('device')">디스크 정리 →</button>
    </div>
    <div class="mobile-back-bar" id="mobile-back-bar">
      <button type="button" class="mobile-back-btn" onclick="openMobileMenu()">← 메뉴</button>
      <div class="mobile-back-meta">
        <div class="mobile-back-title" id="mobile-back-title">-</div>
        <div class="mobile-back-group" id="mobile-back-group">-</div>
      </div>
      <span style="width:62px;flex-shrink:0"></span>
    </div>
    <div class="drive-sub-bar" id="drive-sub-bar" style="display:none"></div>
    <div class="search-row" id="search-row" style="display:none">
      <input type="search" id="setting-search" placeholder="설정 빠르게 찾기 (예: 추월, 실선, 복귀, 볼륨, 정차, 커브...)" oninput="onSettingSearch(this.value)">
    </div>
    <div id="app"><div class="card">불러오는 중...</div></div>
  </main>
</div>
<nav class="bottom-nav" id="bottom-nav" aria-label="하단 주 메뉴">
  <button type="button" class="bnav-btn" data-btab="drive" onclick="navigateToTab('lane_ot')"><span class="bi">🚗</span><span class="bl">주행</span></button>
  <button type="button" class="bnav-btn" data-btab="battery" onclick="navigateToTab('battery')"><span class="bi">🔋</span><span class="bl">배터리</span></button>
  <button type="button" class="bnav-btn" data-btab="obd_diag" onclick="navigateToTab('obd_diag')"><span class="bi">📡</span><span class="bl">OBD</span></button>
  <button type="button" class="bnav-btn" data-btab="terminal" onclick="navigateToTab('terminal')"><span class="bi">💻</span><span class="bl">터미널</span></button>
  <button type="button" class="bnav-btn" data-btab="menu" onclick="openMobileMenu()"><span class="bi">☰</span><span class="bl">전체</span></button>
</nav>
<div id="toast"></div>
<script>
const NAV_GROUPS = [
  {
    id: "drive",
    title: "🚗 주행 설정",
    desc: "차가 달리고 알리는 방식",
    tabs: [
      {id:"lane_ot", icon:"🛣️", label:"차선 · 추월 · ATC"},
      {id:"scc_v3", icon:"🚦", label:"가감속 · 안전"},
      {id:"steer", icon:"🛞", label:"조향 · 차선중앙"},
      {id:"sound_ui", icon:"🔊", label:"소리 · 화면 · 편의"},
    ],
  },
  {
    id: "status",
    title: "📊 차량 · 현황",
    desc: "배터리 · HUD · 리포트 · AI",
    tabs: [
      {id:"battery", icon:"🔋", label:"EV4 배터리"},
      {id:"hud", icon:"🖥️", label:"외부 HUD (TURZX)"},
      {id:"report", icon:"📈", label:"주행 리포트"},
      {id:"agy_live", icon:"🤖", label:"AGY 튜닝 · 채팅"},
    ],
  },
  {
    id: "device",
    title: "⚙️ 장치 · 연결 · 진단",
    desc: "OBD · CAN · 관리",
    tabs: [
      {id:"obd_diag", icon:"📡", label:"EV4 OBD 진단"},
      {id:"can_lab", icon:"🔬", label:"CAN 분석"},
      {id:"terminal", icon:"💻", label:"터미널 · CLI · SSH"},
      {id:"device", icon:"⚡", label:"장치 · 업데이트"},
      {id:"base_backup", icon:"💾", label:"기본설정 · 백업"},
    ],
  },
];
const TABS = NAV_GROUPS.flatMap(g => g.tabs.map(t => ({...t, groupId: g.id, groupTitle: g.title})));
let activeTab = "lane_ot";
let mobileMenuOpen = false;
let menuQuery = "";
let showLegacyTorque = false;
let diskBreakdown = null;
let diskKeepSegments = 40;
let termState = null;
let termHistory = (function(){ try{ return JSON.parse(localStorage.getItem("npilot_term_hist") || "[]"); }catch(_e){ return []; } })();
let termHistIdx = -1;
let sshKeyState = null;
let themeMode = (function(){ try{ return localStorage.getItem("npilot_theme") || "auto"; }catch(_e){ return "auto"; } })();
function applyTheme(mode){
  themeMode = (mode === "dark" || mode === "light") ? mode : "auto";
  const prefersDark = window.matchMedia && window.matchMedia("(prefers-color-scheme: dark)").matches;
  const eff = themeMode === "auto" ? (prefersDark ? "dark" : "light") : themeMode;
  document.documentElement.dataset.theme = eff;
  const meta = document.getElementById("meta-theme-color");
  if(meta) meta.setAttribute("content", eff === "dark" ? "#0b1120" : "#2563eb");
  const tb = document.getElementById("btn-theme-toggle");
  if(tb){
    tb.textContent = themeMode === "dark" ? "🌙" : (themeMode === "light" ? "☀️" : "🌓");
    tb.title = "테마: " + (themeMode === "dark" ? "다크" : (themeMode === "light" ? "라이트" : "자동"));
  }
}
function cycleTheme(){
  const next = themeMode === "auto" ? "dark" : (themeMode === "dark" ? "light" : "auto");
  try{ localStorage.setItem("npilot_theme", next); }catch(_e){}
  applyTheme(next);
  showToast("화면 테마: " + (next === "dark" ? "다크 (야간용)" : (next === "light" ? "라이트" : "시스템 자동")), "ok");
}
applyTheme(themeMode);
if(window.matchMedia){
  const mq = window.matchMedia("(prefers-color-scheme: dark)");
  if(mq.addEventListener) mq.addEventListener("change", () => { if(themeMode === "auto") applyTheme("auto"); });
}
document.body.classList.toggle("mobile-menu-open", mobileMenuOpen);
let showDevKeys = (function(){ try{ return localStorage.getItem("npilot_dev_keys") === "1"; }catch(_e){ return false; } })();
let settingQuery = "";
const openAdvSections = {};
if(showDevKeys){
  document.body.classList.remove("hide-dev-keys");
  const dkBtn = document.getElementById("btn-dev-keys");
  if(dkBtn) dkBtn.textContent = "개발자 키: ON";
}
function toggleDevKeys(){
  showDevKeys = !showDevKeys;
  document.body.classList.toggle("hide-dev-keys", !showDevKeys);
  const dkBtn = document.getElementById("btn-dev-keys");
  if(dkBtn) dkBtn.textContent = "개발자 키: " + (showDevKeys ? "ON" : "OFF");
  try{ localStorage.setItem("npilot_dev_keys", showDevKeys ? "1" : "0"); }catch(_e){}
}
function openMobileMenu(){
  mobileMenuOpen = true;
  document.body.classList.add("mobile-menu-open");
  renderTabs();
  updateBottomNav();
  window.scrollTo({top: 0, behavior: "instant"});
}
function onMenuSearch(val){
  menuQuery = String(val || "");
  renderTabs();
}
function onSettingSearch(val){
  settingQuery = String(val || "");
  if(["lane_ot","scc_v3","steer","sound_ui","lat_extra"].includes(activeTab) || settingQuery.trim()){
    renderBody();
  }
}
let state = null;
let gitLog = "";
let gitBehind = 0;
let gitBusy = false;
let carQuery = "";
let reportData = null;
let selectedReportName = "";
let selectedReport = null;
let reportLoading = false;
let advisorData = null;
let advisorScope = "multi";
let advisorLoading = false;
let advisorRollback = (function(){
  try{ return JSON.parse(localStorage.getItem("npilot_advisor_rollback") || "null"); }catch(_e){ return null; }
})();
let hudData = null;
let hudAutoPreview = false;
let hudPreviewTs = Date.now();
const agyUi = {
  reachable: false,
  loading: false,
  busy: false,
  error: "",
  liveStatus: null,
  sessions: [],
  proposals: [],
  activeSessionId: "",
  activeSession: null,
  chatDraft: "",
  tuneScope: "live",
  subTab: "chat",
  pollFailCount: 0,
  livePollStatus: "",
  livePollText: "",
};
const timers = {};
const selectedSteps = {};

function getStepOptions(min, max, baseStep){
  const span = Math.abs(Number(max) - Number(min));
  const step = Number(baseStep) || 1;
  if(step >= 1){
    return span <= 20 ? [1, 5, 10] : [1, 5, 10, 100];
  }
  const dec = step < 0.01 ? 3 : (step < 0.1 ? 2 : 1);
  const mults = (span >= step * 50) ? [1, 5, 10, 100] : [1, 5, 10];
  const opts = [];
  mults.forEach(m => {
    const v = Number((step * m).toFixed(dec));
    if(v > 0 && !opts.some(x => Math.abs(x - v) < 1e-9)) opts.push(v);
  });
  return opts;
}

function fmtStepChip(v){
  const n = Number(v);
  if(Math.abs(n - Math.round(n)) < 1e-6) return String(Math.round(n));
  return String(Number(n.toFixed(3)));
}

function mountStepper(container, opts){
  const {keyId, min, max, baseStep, def, unit, disabled, getValue, onApply} = opts;
  const stepOpts = getStepOptions(min, max, baseStep);
  if(selectedSteps[keyId] == null || !stepOpts.some(x => Math.abs(x - selectedSteps[keyId]) < 1e-9)){
    const defStep = stepOpts.find(x => Math.abs(x - Number(baseStep)) < 1e-9);
    selectedSteps[keyId] = defStep != null ? defStep : stepOpts[0];
  }
  const precStep = Math.min(Number(baseStep) || 1, stepOpts[0]);

  const wrap = document.createElement("div");
  wrap.className = "stepper-wrap";
  wrap.innerHTML = `
    <div class="unit-row">
      <div class="unit-chips"><span class="unit-lbl">단위</span></div>
      ${def != null ? `<button type="button" class="link-btn" ${disabled ? "disabled" : ""}>기본값 복원</button>` : ""}
    </div>
    <div class="stepper-row">
      <button type="button" class="step-btn" data-d="-1" ${disabled ? "disabled" : ""}></button>
      <div class="gauge-track" aria-hidden="true"><div class="gauge-fill"></div><div class="gauge-dot"></div></div>
      <button type="button" class="step-btn" data-d="1" ${disabled ? "disabled" : ""}></button>
    </div>
    <div class="sub-row">
      <span>범위 ${min} ~ ${max}${unit ? " " + unit : ""}${def != null ? " · 기본 " + fmtNum(def, precStep) : ""}</span>
      <span class="step-hint"></span>
    </div>`;

  const chipsBox = wrap.querySelector(".unit-chips");
  const minusBtn = wrap.querySelector('.step-btn[data-d="-1"]');
  const plusBtn = wrap.querySelector('.step-btn[data-d="1"]');
  const fillEl = wrap.querySelector(".gauge-fill");
  const dotEl = wrap.querySelector(".gauge-dot");
  const hintEl = wrap.querySelector(".step-hint");
  const resetBtn = wrap.querySelector(".link-btn");
  const chipBtns = [];

  const syncGauge = (val) => {
    const span = Number(max) - Number(min);
    const pct = span > 0 ? Math.max(0, Math.min(100, ((Number(val) - Number(min)) / span) * 100)) : 0;
    fillEl.style.width = pct.toFixed(1) + "%";
    dotEl.style.left = pct.toFixed(1) + "%";
  };

  const syncUnitLabels = () => {
    const stp = selectedSteps[keyId];
    const lbl = fmtStepChip(stp);
    minusBtn.textContent = "− " + lbl;
    plusBtn.textContent = "+ " + lbl;
    hintEl.textContent = "버튼당 ±" + lbl + (unit ? " " + unit : "");
    chipBtns.forEach(({btn, val}) => btn.classList.toggle("active", Math.abs(val - stp) < 1e-9));
  };

  stepOpts.forEach(sv => {
    const cb = document.createElement("button");
    cb.type = "button";
    cb.className = "unit-chip";
    cb.textContent = fmtStepChip(sv);
    cb.disabled = Boolean(disabled);
    cb.onclick = () => {
      selectedSteps[keyId] = sv;
      syncUnitLabels();
    };
    chipBtns.push({btn: cb, val: sv});
    chipsBox.appendChild(cb);
  });

  const commit = (rawTarget) => {
    const clamped = Math.max(Number(min), Math.min(Number(max), Number(rawTarget)));
    const rounded = precStep >= 1 ? Math.round(clamped) : Number(fmtNum(clamped, precStep));
    syncGauge(rounded);
    onApply(rounded, precStep);
  };

  minusBtn.onclick = () => commit(Number(getValue()) - selectedSteps[keyId]);
  plusBtn.onclick = () => commit(Number(getValue()) + selectedSteps[keyId]);
  if(resetBtn && def != null){
    resetBtn.onclick = () => commit(Number(def));
  }

  syncUnitLabels();
  syncGauge(getValue());
  container.appendChild(wrap);
  return { syncGauge };
}

function escHtml(s){
  return String(s == null ? "" : s).replace(/[&<>"']/g, c => (
    {"&":"&amp;","<":"&lt;",">":"&gt;",'"':"&quot;","'":"&#39;"}[c]
  ));
}

function fmtDur(sec){
  const s = Math.max(0, Math.round(Number(sec || 0)));
  const h = Math.floor(s / 3600);
  const m = Math.floor((s % 3600) / 60);
  const r = s % 60;
  if(h > 0) return h + "시간 " + m + "분";
  if(m > 0) return m + "분 " + r + "초";
  return r + "초";
}

function showToast(msg, kind){
  const el = document.getElementById("toast");
  el.textContent = msg;
  el.className = "show " + (kind || "ok");
  clearTimeout(timers._toast);
  timers._toast = setTimeout(() => { el.className = ""; }, 2200);
}

function fmtNum(val, step){
  const s = String(step || 0.01);
  const dot = s.indexOf(".");
  const dec = dot >= 0 ? (s.length - dot - 1) : 0;
  return Number(val).toFixed(Math.min(Math.max(dec, 0), 3));
}

async function api(path, body){
  const opts = body !== undefined ? {
    method: "POST",
    headers: {"Content-Type": "application/json"},
    body: JSON.stringify(body)
  } : {method: "GET"};
  const res = await fetch(path, opts);
  const data = await res.json().catch(() => ({}));
  if(!res.ok){
    const err = new Error(data.error || ("HTTP " + res.status));
    err.data = data;
    throw err;
  }
  return data;
}

let initialPreloadDone = false;

async function preloadMenuSummaries(){
  if(initialPreloadDone) return;
  initialPreloadDone = true;
  const tasks = [
    api("/api/battery").then(r => { if(r && r.ok) battData = r; }).catch(() => {}),
    api("/api/obd/status").then(r => { if(r && r.ok) obdStatus = r; }).catch(() => {}),
  ];
  if(state && state.system && state.system.agy_live && state.system.agy_live.enabled){
    tasks.push(
      api("/api/agy/status").then(r => {
        if(r && r.ok){
          agyUi.reachable = Boolean(r.reachable);
          agyUi.liveStatus = r.live_status || null;
          agyUi.proposals = r.proposals || [];
        }
      }).catch(() => {})
    );
  }
  await Promise.all(tasks);
  renderTabs();
}

async function loadState(notify){
  try{
    state = await api("/api/state");
    renderHeader();
    renderTabs();
    if(activeTab === "report"){
      await loadReports();
    }else if(activeTab === "agy_live"){
      await loadAgyLive(false);
    }else if(activeTab === "hud"){
      await loadHud();
    }else if(activeTab === "can_lab"){
      await loadCanLab();
    }else if(activeTab === "battery"){
      renderBody();
      await loadBattery(true);
    }else if(activeTab === "obd_diag"){
      renderBody();
      await loadObdStatus(true);
    }else{
      renderBody();
      loadAdvisor(advisorScope, true);
    }
    preloadMenuSummaries();
    if(notify) showToast("최신 상태를 불러왔습니다", "ok");
  }catch(e){
    showToast("불러오기 실패: " + e.message, "err");
  }
}

async function loadAdvisor(scope, silent){
  advisorScope = scope === "live" ? "live" : "multi";
  advisorLoading = true;
  if(!silent && activeTab === "report") renderBody();
  try{
    advisorData = await api("/api/tune_advisor?scope=" + encodeURIComponent(advisorScope) + "&max_trips=5");
  }catch(e){
    if(!silent) showToast("권장값 계산 실패: " + e.message, "err");
  }finally{
    advisorLoading = false;
    if(activeTab === "report" || activeTab === "lane_ot") renderBody();
    syncAdvisorLiveTimer();
  }
}

function syncAdvisorLiveTimer(){
  const needLivePoll = Boolean(
    activeTab === "report" &&
    advisorScope === "live" &&
    state && state.device && state.device.onroad
  );
  if(needLivePoll && !timers._advAuto){
    timers._advAuto = setInterval(() => {
      if(activeTab !== "report" || advisorScope !== "live"){
        clearInterval(timers._advAuto);
        timers._advAuto = null;
        return;
      }
      if(!advisorLoading) loadAdvisor("live", true);
    }, 5000);
  }else if(!needLivePoll && timers._advAuto){
    clearInterval(timers._advAuto);
    timers._advAuto = null;
  }
}

function fmtAdvisorVal(item, val){
  if(item.kind === "bool") return Number(val) >= 0.5 ? "ON" : "OFF";
  return fmtNum(val, item.step || 0.05) + (item.unit ? item.unit : "");
}

function fmtAdvisorDelta(item){
  if(item.kind === "bool") return Number(item.recommended) >= 0.5 ? "ON 전환" : "OFF 전환";
  const d = Number(item.delta || 0);
  return (d >= 0 ? "+" : "") + fmtNum(d, item.step || 0.05) + (item.unit ? item.unit : "");
}

function saveAdvisorRollback(prevByGroup, label){
  advisorRollback = { ts: Date.now(), label: label || "권장값 적용 전", groups: prevByGroup };
  try{ localStorage.setItem("npilot_advisor_rollback", JSON.stringify(advisorRollback)); }catch(_e){}
}

async function applyAdvisorItems(items, label){
  if(!items || !items.length) return;
  const byGroup = {};
  const prevByGroup = {};
  items.forEach(it => {
    byGroup[it.group] = byGroup[it.group] || {};
    prevByGroup[it.group] = prevByGroup[it.group] || {};
    byGroup[it.group][it.key] = Number(it.recommended);
    const curVal = state && state.ntune && state.ntune[it.group] && state.ntune[it.group][it.key] != null
      ? Number(state.ntune[it.group][it.key])
      : Number(it.current);
    prevByGroup[it.group][it.key] = curVal;
  });
  try{
    for(const g of Object.keys(byGroup)){
      const r = await api("/api/ntune", {group: g, values: byGroup[g]});
      if(state && state.ntune) state.ntune[g] = r.values;
    }
    saveAdvisorRollback(prevByGroup, label);
    showToast((label || "권장값") + " 반영 완료 (언제든 되돌리기 가능)", "ok");
    await loadAdvisor(advisorScope, true);
  }catch(e){
    showToast("권장값 적용 실패: " + e.message, "err");
  }
}

async function rollbackAdvisor(){
  if(!advisorRollback || !advisorRollback.groups) return;
  try{
    for(const g of Object.keys(advisorRollback.groups)){
      const r = await api("/api/ntune", {group: g, values: advisorRollback.groups[g]});
      if(state && state.ntune) state.ntune[g] = r.values;
    }
    advisorRollback = null;
    try{ localStorage.removeItem("npilot_advisor_rollback"); }catch(_e){}
    showToast("적용 전 설정으로 복원되었습니다", "ok");
    await loadAdvisor(advisorScope, true);
  }catch(e){
    showToast("되돌리기 실패: " + e.message, "err");
  }
}

function buildAdvisorHomeCard(){
  if(!advisorData) return null;
  const adv = advisorData;
  const rd = adv.readiness || {};
  const recs = adv.recommendations || [];
  const card = document.createElement("div");
  card.className = "card advisor-card span-2";
  const scopeTxt = adv.scope === "live"
    ? "실시간 주행"
    : ("최근 " + (adv.trips_analyzed || 0) + "회" + (adv.live_included ? "+실시간" : ""));
  const statusLine = recs.length
    ? `권장 조정 ${recs.length}건 · ${scopeTxt} (${Number(rd.distance_km || 0).toFixed(1)} km · 신뢰도 ${rd.pct || 0}%)`
    : (rd.level === "empty"
      ? "주행 데이터가 쌓이면 EV4 맞춤 권장값을 자동으로 계산합니다"
      : `현재 설정 최적 유지 중 ✓ · ${scopeTxt} (${Number(rd.distance_km || 0).toFixed(1)} km · 신뢰도 ${rd.pct || 0}%)`);

  const previewHtml = recs.length
    ? `<div class="adv-mini-chips">${recs.slice(0, 3).map(r =>
        `<span class="adv-mini-chip">${escHtml(r.label)}: ${escHtml(fmtAdvisorVal(r, r.current))} → <b style="color:var(--accent)">${escHtml(fmtAdvisorVal(r, r.recommended))}</b></span>`
      ).join("")}${recs.length > 3 ? `<span class="adv-mini-chip">+${recs.length - 3}건 더보기</span>` : ""}</div>`
    : "";

  card.innerHTML = `
    <div class="card-head">
      <div>
        <div class="card-title">주행 데이터 맞춤 튜닝 추천</div>
        <div class="card-desc">${escHtml(statusLine)}</div>
      </div>
      <div class="row-btns" style="margin-top:0">
        ${recs.length ? `<button type="button" class="btn primary" id="btn-home-adv-all" style="min-height:36px;padding:6px 12px;font-size:12.5px;">권장값 일괄 적용 (${recs.length})</button>` : ""}
        ${advisorRollback ? `<button type="button" class="btn" id="btn-home-adv-undo" style="min-height:36px;padding:6px 10px;font-size:12px;">되돌리기</button>` : ""}
        <button type="button" class="btn" id="btn-home-adv-open" style="min-height:36px;padding:6px 11px;font-size:12.5px;">상세 보기 →</button>
      </div>
    </div>${previewHtml}`;

  card.querySelector("#btn-home-adv-open").onclick = () => {
    navigateToTab("report");
  };
  if(recs.length){
    card.querySelector("#btn-home-adv-all").onclick = () => applyAdvisorItems(recs, `권장값 ${recs.length}건`);
  }
  if(advisorRollback){
    card.querySelector("#btn-home-adv-undo").onclick = () => rollbackAdvisor();
  }
  return card;
}

function buildAdvisorReportCard(liveActive){
  const card = document.createElement("div");
  card.className = "card advisor-card span-2";
  const adv = advisorData || {
    scope: advisorScope,
    trips_analyzed: 0,
    readiness: {pct: 0, level: "empty", label: "불러오는 중...", distance_km: 0, target_distance_km: 5, engaged_s: 0, target_engaged_s: 300, stops: 0, target_stops: 3},
    recommendations: [],
    checks_ok: [],
  };
  const rd = adv.readiness || {};
  const isum = adv.intervention_summary || {};
  const recs = adv.recommendations || [];
  const oks = adv.checks_ok || [];
  const sevMap = {high: "높음", medium: "권장", low: "참고"};
  const confMap = {high: "신뢰도 높음", medium: "신뢰도 보통", low: "초기 데이터"};
  const causeLabels = isum.cause_labels || {};
  const causesObj = isum.causes || {};
  const causeEntries = Object.entries(causesObj).filter(([, v]) => Number(v) > 0).sort((a, b) => Number(b[1]) - Number(a[1]));
  const relSet = new Set(["lead_late_decel", "curve_fast", "slow_accel", "lane_correct", "curve_assist"]);
  const intStripHtml = (causeEntries.length || Number(isum.driver_brake_stops || 0) > 0 || Number(isum.auto_stops || 0) > 0)
    ? `<div class="adv-prog-wrap" style="margin-top:8px;">
        <div class="adv-prog-head">
          <span>운전자 개입 분류 · 순수 자동정차 분리</span>
          <span style="font-size:11.5px;color:var(--muted);">자동정차 ${isum.auto_stops || 0}회${Number(isum.driver_brake_stops || 0) > 0 ? " (브레이크정차 " + isum.driver_brake_stops + "회 제외)" : ""}</span>
        </div>
        <div class="adv-prog-meta" style="margin-top:5px;">
          <span>튜닝 반영 개입: <b>${isum.tuning_relevant_total || 0}건</b></span>
          <span>일상 개입 자동 제외: <b>${isum.routine_excluded_total || 0}건</b></span>
        </div>
        ${causeEntries.length ? `<div class="adv-mini-chips">${causeEntries.map(([ck, cnt]) => {
          const isRel = relSet.has(ck);
          const lbl = causeLabels[ck] || ck;
          return `<span class="adv-badge ${isRel ? "sev-medium" : "sev-low"}">${escHtml(lbl)} ${cnt}</span>`;
        }).join("")}</div>` : ""}
      </div>`
    : "";

  card.innerHTML = `
    <div class="card-head">
      <div>
        <div class="card-title">실시간 · 누적 주행 맞춤 튜닝 권장값</div>
        <div class="card-desc">수집된 EV4 주행 데이터로 안전 범위 내(±1~2스텝) 권장값을 계산합니다. 자동 변경되지 않으며 버튼 클릭 시에만 반영됩니다.</div>
      </div>
      <div class="row-btns" style="margin-top:0">
        ${recs.length ? `<button type="button" class="btn primary" id="btn-adv-apply-all">권장값 일괄 적용 (${recs.length})</button>` : ""}
        ${advisorRollback ? `<button type="button" class="btn" id="btn-adv-rollback">적용 전으로 되돌리기</button>` : ""}
        <button type="button" class="btn" id="btn-adv-refresh">${advisorLoading ? "계산 중..." : "다시 계산"}</button>
      </div>
    </div>
    <div class="adv-scope-bar">
      <button type="button" class="adv-scope-btn ${advisorScope === "multi" ? "active" : ""}" id="btn-adv-multi">최근 누적 (최대 5회${adv.live_included ? " + 실시간" : ""})</button>
      <button type="button" class="adv-scope-btn ${advisorScope === "live" ? "active" : ""}" id="btn-adv-live">현재 실시간 주행${liveActive ? " ●" : ""}</button>
    </div>
    <div class="adv-prog-wrap">
      <div class="adv-prog-head">
        <span>데이터 수집 상태: ${escHtml(rd.label || "-")}</span>
        <span>${rd.pct || 0}%</span>
      </div>
      <div class="adv-prog-track"><div class="adv-prog-fill ${escHtml(rd.level || "")}" style="width:${Math.min(100, Math.max(0, Number(rd.pct || 0)))}%"></div></div>
      <div class="adv-prog-meta">
        <span>분석 주행: ${adv.trips_analyzed || 0}회</span>
        <span>거리: ${Number(rd.distance_km || 0).toFixed(2)} / ${rd.target_distance_km || 5} km</span>
        <span>인게이지: ${escHtml(fmtDur(rd.engaged_s || 0))} / 5분</span>
        <span>자동정차: ${rd.stops || 0} / ${rd.target_stops || 3}회</span>
      </div>
    </div>${intStripHtml}
    <div class="adv-list" id="adv-rec-list"></div>
    ${oks.length ? `<div class="adv-ok-chips">${oks.map(t => `<span class="adv-ok-chip">✓ ${escHtml(t)}</span>`).join("")}</div>` : ""}`;

  card.querySelector("#btn-adv-multi").onclick = () => loadAdvisor("multi", false);
  card.querySelector("#btn-adv-live").onclick = () => loadAdvisor("live", false);
  card.querySelector("#btn-adv-refresh").onclick = () => loadAdvisor(advisorScope, false);
  if(recs.length){
    card.querySelector("#btn-adv-apply-all").onclick = () => applyAdvisorItems(recs, `권장값 ${recs.length}건`);
  }
  if(advisorRollback){
    card.querySelector("#btn-adv-rollback").onclick = () => rollbackAdvisor();
  }

  const listEl = card.querySelector("#adv-rec-list");
  if(!recs.length){
    listEl.innerHTML = rd.level === "empty"
      ? `<div class="banner">${advisorScope === "live" ? "현재 진행 중인 실시간 주행 세션이 없습니다. 시동을 켜고 주행을 시작하거나 '최근 누적'을 선택해 주세요." : "아직 분석할 주행 요약이 없습니다. 15초 이상 주행하면 자동으로 누적됩니다."}</div>`
      : `<div class="diag-ok">분석된 주행 데이터 기준으로 추가 튜닝이 필요한 항목이 없습니다. 현재 EV4 설정이 매우 안정적입니다.</div>`;
  }else{
    recs.forEach(item => {
      const el = document.createElement("div");
      el.className = "adv-item sev-" + (item.severity || "low");
      el.innerHTML = `
        <div class="adv-item-top">
          <div>
            <div class="adv-badges">
              <span class="adv-badge cat">${escHtml(item.category || "튜닝")}</span>
              <span class="adv-badge sev-${escHtml(item.severity || "low")}">${escHtml(sevMap[item.severity] || "권장")}</span>
              <span class="adv-badge conf-${escHtml(item.confidence || "low")}">${escHtml(confMap[item.confidence] || "초기 데이터")}</span>
            </div>
            <div class="adv-title" style="margin-top:5px">${escHtml(item.title)} <span style="font-weight:600;color:var(--muted);font-size:12px;">(${escHtml(item.label)})</span></div>
          </div>
          <button type="button" class="btn primary" style="min-height:36px;padding:6px 13px;font-size:12.5px;">적용</button>
        </div>
        <div class="adv-val-row">
          <div class="adv-vals">
            <span class="cur">현재 ${escHtml(fmtAdvisorVal(item, item.current))}</span>
            <span>→</span>
            <span class="rec">권장 ${escHtml(fmtAdvisorVal(item, item.recommended))}</span>
            <span class="dlt">(${escHtml(fmtAdvisorDelta(item))})</span>
          </div>
          <span class="dev-key" style="font-size:11px;color:var(--muted);font-family:monospace;">${escHtml(item.group)}.${escHtml(item.key)}</span>
        </div>
        <div class="adv-reason">${escHtml(item.reason)}</div>`;
      el.querySelector("button").onclick = () => applyAdvisorItems([item], item.label);
      listEl.appendChild(el);
    });
  }
  return card;
}

async function loadHud(){
  try{
    hudData = await api("/api/hud");
    hudPreviewTs = Date.now();
    renderBody();
  }catch(e){
    showToast("외부 HUD 상태 조회 실패: " + e.message, "err");
  }
}

async function saveHud(updates, msg){
  try{
    hudData = await api("/api/hud", updates);
    hudPreviewTs = Date.now();
    renderBody();
    if(msg) showToast(msg, "ok");
  }catch(e){
    showToast("HUD 설정 저장 실패: " + e.message, "err");
  }
}

async function loadReports(preferName){
  reportLoading = true;
  renderBody();
  try{
    const [repRes, advRes] = await Promise.all([
      api("/api/drive_summary"),
      api("/api/tune_advisor?scope=" + encodeURIComponent(advisorScope) + "&max_trips=5").catch(() => null),
    ]);
    reportData = repRes;
    if(advRes) advisorData = advRes;
    const list = reportData.summaries || [];
    const targetName = preferName || selectedReportName;
    if(targetName === "__live__" && reportData.live){
      selectedReportName = "__live__";
      selectedReport = reportData.live;
    }else if(targetName && list.some(x => x.name === targetName)){
      selectedReportName = targetName;
      selectedReport = await api("/api/drive_summary/item?name=" + encodeURIComponent(targetName));
    }else if(list.length > 0){
      selectedReportName = list[0].name;
      selectedReport = await api("/api/drive_summary/item?name=" + encodeURIComponent(list[0].name));
    }else if(reportData.live){
      selectedReportName = "__live__";
      selectedReport = reportData.live;
    }else{
      selectedReportName = "";
      selectedReport = null;
    }
  }catch(e){
    showToast("주행 리포트 조회 실패: " + e.message, "err");
  }finally{
    reportLoading = false;
    renderBody();
    syncAdvisorLiveTimer();
  }
}

async function selectReport(name){
  if(name === "__live__" && reportData && reportData.live){
    selectedReportName = "__live__";
    selectedReport = reportData.live;
    renderBody();
    return;
  }
  try{
    selectedReportName = name;
    selectedReport = await api("/api/drive_summary/item?name=" + encodeURIComponent(name));
    renderBody();
  }catch(e){
    showToast("리포트 열기 실패: " + e.message, "err");
  }
}

async function takeSnapshot(){
  try{
    const r = await api("/api/drive_summary/snapshot", {});
    showToast("현재 주행 스냅샷 저장됨 (" + r.name + ")", "ok");
    await loadReports(r.name);
  }catch(e){
    showToast("스냅샷 저장 실패: " + e.message, "err");
  }
}

async function deleteReport(name){
  if(!confirm("선택한 주행 리포트(" + name + ")를 삭제할까요?")) return;
  try{
    await api("/api/drive_summary/delete", {name});
    if(selectedReportName === name){
      selectedReportName = "";
      selectedReport = null;
    }
    showToast("삭제되었습니다", "ok");
    await loadReports();
  }catch(e){
    showToast("삭제 실패: " + e.message, "err");
  }
}

function renderHeader(){
  const d = state.device;
  const g = (state.system && state.system.git) || {};
  const gu = (state.system && state.system.git_updater && state.system.git_updater.status) || {};
  const st = (state.system && state.system.storage) || {};
  const sp = document.getElementById("status-pill");
  const gearSuffix = (d.onroad && d.gear && d.gear !== "-") ? (" · " + d.gear + "단") : "";
  sp.textContent = (d.onroad ? "주행 중 (Onroad)" : "오프로드 (Offroad)") + gearSuffix;
  sp.className = "pill " + (d.onroad ? "onroad" : "offroad");
  document.getElementById("car-pill").textContent = "차량: " + (d.selected_car || "자동 인식");
  const gp = document.getElementById("git-pill");
  if(gu.pending_reboot){
    gp.textContent = "Git: " + (gu.boot_commit || "-") + " → " + (gu.head_commit || g.commit || "-") + " (재부팅 대기)";
    gp.style.background = "var(--warn-soft)";
    gp.style.borderColor = "var(--warn-border)";
    gp.style.color = "var(--warn)";
  }else{
    gp.textContent = "Git: " + (g.branch || "-") + (g.commit ? " (" + g.commit + ")" : "");
    gp.style.background = "";
    gp.style.borderColor = "";
    gp.style.color = "";
  }
  document.getElementById("url-text").textContent = d.url || window.location.origin;

  // Slim 1-row mobile header updates
  const bd = document.getElementById("brand-dot");
  if(bd) bd.className = "brand-dot" + (d.onroad ? " onroad" : "");
  const mchip = document.getElementById("m-status-chip");
  if(mchip){
    const vTxt = (obdStatus && obdStatus.car_voltage_v != null) ? (" · " + Number(obdStatus.car_voltage_v).toFixed(1) + "V") : "";
    if(d.onroad && obdStatus && obdStatus.park_diag_ready){
      mchip.textContent = "P단 진단가능" + vTxt;
      mchip.className = "m-status-chip onroad";
    }else if(d.onroad){
      mchip.textContent = "주행" + (d.gear && d.gear !== "-" ? " " + d.gear : "") + vTxt;
      mchip.className = "m-status-chip onroad";
    }else{
      mchip.textContent = "오프로드" + vTxt;
      mchip.className = "m-status-chip offroad";
    }
  }

  // Global low-disk warning banner (< 20% free)
  const ldb = document.getElementById("low-disk-banner");
  const ldt = document.getElementById("low-disk-text");
  if(ldb && ldt){
    const freePct = st.free_pct != null ? Number(st.free_pct) : 100;
    if(st.total_gb > 0 && freePct < 20){
      ldb.classList.add("show");
      ldt.textContent = `⚠️ /data 저장 공간 부족: 여유 ${st.free_gb} GB (${freePct}%)`;
    }else{
      ldb.classList.remove("show");
    }
  }
  updateBottomNav();
}

function updateBottomNav(){
  const bnav = document.getElementById("bottom-nav");
  if(!bnav) return;
  const driveSet = new Set(["lane_ot","scc_v3","steer","sound_ui","lat_extra"]);
  let activeKey = "menu";
  if(!mobileMenuOpen){
    if(driveSet.has(activeTab)) activeKey = "drive";
    else if(activeTab === "battery") activeKey = "battery";
    else if(activeTab === "obd_diag") activeKey = "obd_diag";
    else if(activeTab === "terminal") activeKey = "terminal";
    else activeKey = "menu";
  }
  bnav.querySelectorAll(".bnav-btn").forEach(btn => {
    const isAct = btn.getAttribute("data-btab") === activeKey;
    btn.classList.toggle("active", isAct);
    if(isAct) btn.setAttribute("aria-current", "page");
    else btn.removeAttribute("aria-current");
  });
  const mTitle = document.getElementById("m-head-title");
  if(mTitle){
    if(mobileMenuOpen){
      mTitle.textContent = "전체 메뉴";
    }else{
      const tm = TABS.find(t => t.id === activeTab);
      mTitle.textContent = tm ? `${tm.icon} ${tm.label}` : "nPilot";
    }
  }
  const dsb = document.getElementById("drive-sub-bar");
  if(dsb){
    const showDriveSub = !mobileMenuOpen && driveSet.has(activeTab);
    if(showDriveSub && window.innerWidth < 900){
      const dTabs = [
        ["lane_ot","🛣️ 차선·추월"],
        ["scc_v3","🚦 가감속·안전"],
        ["steer","🛞 조향·중앙"],
        ["sound_ui","🔊 소리·화면"],
      ];
      dsb.style.display = "flex";
      dsb.innerHTML = dTabs.map(([id, lbl]) =>
        `<button type="button" class="drive-pill${activeTab === id ? " active" : ""}" onclick="navigateToTab('${id}')">${lbl}</button>`
      ).join("");
    }else{
      dsb.style.display = "none";
    }
  }
}

function getTabSummary(tabId){
  const c = (state && state.ntune && state.ntune.common) || {};
  const s = (state && state.ntune && state.ntune.scc_v3) || {};
  if(tabId === "lane_ot"){
    const ot = Number(c.autoOvertakeEnabled || 0) >= 0.5 ? "추월 ON" : "추월 OFF";
    const am = Number(c.atcMode || 0);
    const atcLbl = am >= 3 ? "ATC 전체" : (am >= 2 ? "ATC 고속도로" : (am >= 1 ? "ATC 안내" : "ATC OFF"));
    return `${ot} · ${atcLbl}`;
  }
  if(tabId === "scc_v3"){
    return `정차 ${Number(s.stopDistance != null ? s.stopDistance : 5.9).toFixed(1)}m · 감속 ${Number(s.comportBrake != null ? s.comportBrake : 2.6).toFixed(2)}`;
  }
  if(tabId === "steer"){
    return `중앙 ${Number(c.e2eLaneCenterGain != null ? c.e2eLaneCenterGain : 0.7).toFixed(2)} · 반응 ${Number(c.angleRateScale != null ? c.angleRateScale : 0.92).toFixed(2)}x`;
  }
  if(tabId === "sound_ui"){
    const rh = Number(c.ev4ReverseAutoHazard || 0) >= 0.5 ? "후진비상등 ON" : "후진비상등 OFF";
    return `${rh} · 볼륨 ${Math.round(Number(c.soundVolume != null ? c.soundVolume : 70))}%`;
  }
  if(tabId === "battery"){
    if(battData && battData.soc_pct != null){
      const soh = battData.soh_pct != null ? ` · SOH ${Number(battData.soh_pct).toFixed(1)}%` : "";
      return `${Number(battData.soc_pct).toFixed(1)}%${battData.dte_km != null ? " · " + battData.dte_km + "km" : ""}${soh}`;
    }
    return "EV4 고전압 SOC · SOH · 93셀";
  }
  if(tabId === "hud"){
    const p = hudData && hudData.config ? hudData.config.page : null;
    const conn = hudData && hudData.status && hudData.status.connected;
    return p ? `${p}페이지 · ${conn ? "USB 연결됨" : "미리보기"}` : "TURZX 9.2\" 페이지 · 밝기 · 미리보기";
  }
  if(tabId === "report"){
    const n = reportData && Array.isArray(reportData.summaries) ? reportData.summaries.length : null;
    return n != null ? `저장된 주행 ${n}건 · AI 튜닝 추천` : "주행 요약 · 속도대별 분석 · 추천";
  }
  if(tabId === "agy_live"){
    const pend = (agyUi.liveStatus && Number(agyUi.liveStatus.pending_proposals || 0)) || (agyUi.proposals || []).filter(p => p.status === "proposed").length;
    if(agyUi.reachable) return pend ? `연결됨 · 승인 대기 제안 ${pend}건` : "연결됨 · 실시간 AI 채팅/튜닝";
    return "실시간 AI 주행 분석 · 통합 채팅";
  }
  if(tabId === "obd_diag"){
    if(obdStatus){
      const vTxt = obdStatus.car_voltage_v != null ? `${Number(obdStatus.car_voltage_v).toFixed(1)}V` : "";
      if(obdStatus.is_onroad) return `주행 중 · Bus 1 레이더 보호${vTxt ? " · " + vTxt : ""}`;
      if(obdStatus.soh_pct != null) return `comma power${vTxt ? " " + vTxt : ""} · SOH ${Number(obdStatus.soh_pct).toFixed(1)}%`;
      if(obdStatus.comma_power_detected) return `comma power${vTxt ? " " + vTxt : ""} 연결됨 · 오프로드 진단 가능`;
      return `하네스 직결 대기 (오프로드)${vTxt ? " · " + vTxt : ""}`;
    }
    return "comma power v3 하네스 직결 · ECU 스캔";
  }
  if(tabId === "can_lab") return "EV4 7대 카테고리 · Bit-Diff 탐지";
  if(tabId === "terminal") return "웹 쉘 · npilot CLI · GitHub SSH 키";
  if(tabId === "device"){
    const g = state && state.system && state.system.git;
    return g && g.commit ? `${g.branch || "hkg_mici"} (${g.commit}) · 업데이트/재부팅` : "시스템 상태 · Git 업데이트 · 전원";
  }
  if(tabId === "base_backup") return "차량/전원 기본설정 · JSON 백업/초기화";
  return "";
}

function updateMobileBackBar(){
  const tMeta = TABS.find(t => t.id === activeTab) || TABS[0];
  const tt = document.getElementById("mobile-back-title");
  const tg = document.getElementById("mobile-back-group");
  if(tt && tMeta) tt.textContent = `${tMeta.icon} ${tMeta.label}`;
  if(tg && tMeta) tg.textContent = tMeta.groupTitle || "";
}

function navigateToTab(tabId, opts){
  if(tabId === "obd_bt") tabId = "obd_diag";
  activeTab = tabId;
  mobileMenuOpen = false;
  document.body.classList.remove("mobile-menu-open");
  if(!(opts && opts.keepSearch)){
    if(settingQuery){
      settingQuery = "";
      const inp = document.getElementById("setting-search");
      if(inp) inp.value = "";
    }
    if(menuQuery){
      menuQuery = "";
      const minp = document.getElementById("v-menu-search");
      if(minp) minp.value = "";
    }
  }
  if(activeTab !== "hud" && timers._hudAuto){ clearInterval(timers._hudAuto); timers._hudAuto = null; }
  if(activeTab !== "device" && timers._devAuto){ clearInterval(timers._devAuto); timers._devAuto = null; }
  if(activeTab !== "report" && timers._advAuto){ clearInterval(timers._advAuto); timers._advAuto = null; }
  if(activeTab !== "can_lab" && timers._canPoll){ clearInterval(timers._canPoll); timers._canPoll = null; }
  if(activeTab !== "agy_live" && timers._agyPoll){ clearInterval(timers._agyPoll); timers._agyPoll = null; }
  if(activeTab !== "terminal" && timers._termPoll){ clearInterval(timers._termPoll); timers._termPoll = null; }
  renderTabs();
  updateMobileBackBar();
  updateBottomNav();
  window.scrollTo({top: 0, behavior: "instant"});
  if(tabId === "report"){
    loadReports();
  }else if(tabId === "agy_live"){
    loadAgyLive(false);
  }else if(tabId === "hud"){
    loadHud();
  }else if(tabId === "can_lab"){
    loadCanLab();
  }else if(tabId === "battery"){
    loadBattery(true);
    renderBody();
  }else if(tabId === "obd_diag"){
    loadObdStatus(true);
    renderBody();
  }else if(tabId === "terminal"){
    loadTerminalData(true);
    renderBody();
  }else if(tabId === "device"){
    renderBody();
    loadDiskBreakdown();
    loadState(false);
    if(!timers._devAuto){
      timers._devAuto = setInterval(() => {
        if(activeTab !== "device"){ clearInterval(timers._devAuto); timers._devAuto = null; return; }
        if(!gitBusy) loadState(false);
      }, 5000);
    }
  }else{
    renderBody();
  }
}

function renderTabs(){
  const root = document.getElementById("tabs");
  if(!root) return;
  root.innerHTML = "";
  const agyEnabled = Boolean(state && state.system && state.system.agy_live && state.system.agy_live.enabled);
  const visibleIds = new Set(TABS.filter(t => !(t.id === "agy_live" && !agyEnabled)).map(t => t.id));
  if(!visibleIds.has(activeTab)){
    activeTab = "lane_ot";
  }
  updateMobileBackBar();

  const q = menuQuery.trim().toLowerCase();
  if(q){
    // Cross-category quick search over both menu screens AND individual nTune settings
    const card = document.createElement("div");
    card.className = "vmenu-card";
    let hitCount = 0;
    TABS.filter(t => visibleIds.has(t.id)).forEach(t => {
      const sub = getTabSummary(t.id);
      if((t.label + " " + t.groupTitle + " " + sub).toLowerCase().includes(q)){
        hitCount++;
        const b = document.createElement("button");
        b.type = "button";
        b.className = "vmenu-item";
        b.innerHTML = `<div class="vmenu-left"><span class="vmenu-ico">${t.icon}</span><div class="vmenu-txt"><div class="vmenu-lbl">${escHtml(t.label)}</div><div class="vmenu-sub">${escHtml(t.groupTitle)} · ${escHtml(sub)}</div></div></div><div class="vmenu-right"><span class="vmenu-chev">›</span></div>`;
        b.onclick = () => navigateToTab(t.id);
        card.appendChild(b);
      }
    });
    // Also search all nTune setting labels/descriptions and jump straight to their tab
    const keyToTab = {};
    Object.keys(TAB_SECTIONS).forEach(tid => {
      (TAB_SECTIONS[tid] || []).forEach(sec => {
        sec.basic.concat(sec.advanced).forEach(k => { keyToTab[k] = tid; });
      });
    });
    if(state && state.schema){
      ["common", "scc_v3"].forEach(g => {
        (state.schema[g] || []).forEach(spec => {
          if(hitCount >= 18) return;
          if(((spec.label || "") + " " + (spec.desc || "") + " " + (spec.key || "")).toLowerCase().includes(q)){
            const tid = keyToTab[spec.key] || (g === "scc_v3" ? "scc_v3" : "steer");
            const tMeta = TABS.find(x => x.id === tid);
            hitCount++;
            const b = document.createElement("button");
            b.type = "button";
            b.className = "vmenu-item";
            b.innerHTML = `<div class="vmenu-left"><span class="vmenu-ico">🔎</span><div class="vmenu-txt"><div class="vmenu-lbl">${escHtml(spec.label)}</div><div class="vmenu-sub">${escHtml(tMeta ? tMeta.label : tid)} · ${escHtml((spec.desc || "").slice(0, 48))}</div></div></div><div class="vmenu-right"><span class="vmenu-chev">›</span></div>`;
            b.onclick = () => {
              settingQuery = menuQuery.trim();
              const sinp = document.getElementById("setting-search");
              if(sinp) sinp.value = settingQuery;
              navigateToTab(tid, {keepSearch: true});
            };
            card.appendChild(b);
          }
        });
      });
    }
    if(hitCount === 0){
      card.innerHTML = `<div style="padding:14px;font-size:13px;color:var(--muted);text-align:center;">"${escHtml(menuQuery.trim())}"에 일치하는 항목이 없습니다.</div>`;
    }
    root.appendChild(card);
    return;
  }

  NAV_GROUPS.forEach(g => {
    const gTabs = g.tabs.filter(t => visibleIds.has(t.id));
    if(!gTabs.length) return;
    const sec = document.createElement("section");
    sec.className = "vmenu-group";
    sec.innerHTML = `<div class="vmenu-group-head"><span class="vmenu-group-title">${g.title}</span><span class="vmenu-group-sub">${g.desc}</span></div>`;
    const card = document.createElement("div");
    card.className = "vmenu-card";
    gTabs.forEach(t => {
      const b = document.createElement("button");
      b.type = "button";
      const isAct = (t.id === activeTab) && !mobileMenuOpen;
      b.className = "vmenu-item" + (isAct ? " active" : "");
      let dotHtml = "";
      if(t.id === "obd_diag" && obdStatus){
        const dc = obdStatus.comma_power_detected ? "var(--ok)" : (obdStatus.is_onroad ? "var(--accent)" : "var(--muted)");
        dotHtml = `<span class="vmenu-dot" style="background:${dc}"></span>`;
      }
      let badgeHtml = "";
      if(t.id === "agy_live"){
        const pend = (agyUi.liveStatus && Number(agyUi.liveStatus.pending_proposals || 0)) || (agyUi.proposals || []).filter(p => p.status === "proposed").length;
        if(pend > 0) badgeHtml = `<span class="vmenu-badge">${pend}</span>`;
      }
      b.innerHTML = `<div class="vmenu-left"><span class="vmenu-ico">${t.icon}</span><div class="vmenu-txt"><div class="vmenu-lbl">${escHtml(t.label)}</div><div class="vmenu-sub">${dotHtml}${escHtml(getTabSummary(t.id))}</div></div></div><div class="vmenu-right">${badgeHtml}<span class="vmenu-chev">›</span></div>`;
      b.onclick = () => navigateToTab(t.id);
      card.appendChild(b);
    });
    sec.appendChild(card);
    root.appendChild(sec);
  });
}

const pendingSaves = {};

async function flushPendingSaves(useKeepalive){
  const entries = Object.entries(pendingSaves);
  if(!entries.length) return;
  const tasks = [];
  for(const [tk, info] of entries){
    clearTimeout(timers[tk]);
    delete timers[tk];
    delete pendingSaves[tk];
    if(!info) continue;
    if(useKeepalive && navigator.sendBeacon){
      try{
        const blob = new Blob([JSON.stringify(info.body)], {type: "application/json"});
        navigator.sendBeacon(info.path, blob);
      }catch(_e){
        try{ fetch(info.path, {method: "POST", headers: {"Content-Type": "application/json"}, body: JSON.stringify(info.body), keepalive: true}); }catch(__e){}
      }
    }else if(useKeepalive){
      try{ fetch(info.path, {method: "POST", headers: {"Content-Type": "application/json"}, body: JSON.stringify(info.body), keepalive: true}); }catch(_e){}
    }else{
      tasks.push(
        api(info.path, info.body).then(r => {
          if(info.onDone) info.onDone(r);
        }).catch(e => {
          showToast("저장 실패: " + e.message, "err");
        })
      );
    }
  }
  if(tasks.length) await Promise.all(tasks);
}

window.addEventListener("pagehide", () => { flushPendingSaves(true); });
window.addEventListener("beforeunload", () => { flushPendingSaves(true); });

function scheduleSave(group, key, val, immediate){
  const tk = "ntune:" + group + ":" + key;
  clearTimeout(timers[tk]);
  const payload = {group, values: {[key]: val}};
  const execSave = async () => {
    delete timers[tk];
    delete pendingSaves[tk];
    try{
      const r = await api("/api/ntune", payload);
      if(state && state.ntune) state.ntune[group] = r.values;
      renderTabs();
      showToast("저장됨 (" + key + ")", "ok");
    }catch(e){
      showToast("저장 실패: " + e.message, "err");
      loadState(false);
    }
  };
  if(immediate){
    execSave();
    return;
  }
  pendingSaves[tk] = {
    path: "/api/ntune",
    body: payload,
    onDone: (r) => { if(state && state.ntune && r && r.values) state.ntune[group] = r.values; },
  };
  timers[tk] = setTimeout(execSave, 120);
}

function makeFieldCard(group, spec, opts){
  const cur = Number(state.ntune[group][spec.key]);
  const def = Number(spec.default);
  const dimmed = Boolean(opts && opts.dimmed);
  const card = document.createElement("div");
  card.className = "card" + (dimmed ? " dimmed" : "");
  const recBadge = spec.rec ? `<span class="rec-tag">${spec.rec}</span>` : "";

  if(spec.kind === "bool"){
    const on = cur >= 0.5;
    card.innerHTML = `<div class="switch-row">
      <div><div class="card-title">${spec.label}${recBadge}</div><div class="card-key">${spec.key} · 기본 ${def >= 0.5 ? "ON" : "OFF"}</div><div class="card-desc">${spec.desc}</div></div>
      <button type="button" class="toggle ${on ? "on" : ""}" aria-label="${spec.label}"></button>
    </div>`;
    const btn = card.querySelector(".toggle");
    btn.onclick = () => {
      const nv = state.ntune[group][spec.key] >= 0.5 ? 0.0 : 1.0;
      state.ntune[group][spec.key] = nv;
      btn.classList.toggle("on", nv >= 0.5);
      scheduleSave(group, spec.key, nv, true);
      if(group === "common" && ["useLiveSteerRatio","autoOvertakeEnabled"].includes(spec.key)){
        renderBody();
      }
    };
    return card;
  }

  if(spec.kind === "choice" && Array.isArray(spec.choices)){
    const defIdx = spec.choices.findIndex(c => Math.abs(Number(c) - def) < 1e-6);
    const defLabel = (spec.labels && defIdx >= 0 && spec.labels[defIdx]) ? spec.labels[defIdx] : String(def);
    card.innerHTML = `<div class="card-title">${spec.label}${recBadge}</div><div class="card-key">${spec.key} · 기본 ${defLabel}</div><div class="card-desc">${spec.desc}</div><div class="choices"></div>`;
    const box = card.querySelector(".choices");
    const buttons = [];
    spec.choices.forEach((cval, idx) => {
      const btn = document.createElement("button");
      btn.type = "button";
      btn.className = "choice-btn" + (Math.abs(cur - Number(cval)) < 1e-6 ? " active" : "");
      btn.textContent = (spec.labels && spec.labels[idx]) ? spec.labels[idx] : String(cval);
      btn.onclick = () => {
        const nv = Number(cval);
        state.ntune[group][spec.key] = nv;
        buttons.forEach((b, bIdx) => b.classList.toggle("active", bIdx === idx));
        scheduleSave(group, spec.key, nv, true);
        if(group === "common" && ["atcMode","autoOvertakeProfile"].includes(spec.key)){
          renderBody();
        }
      };
      buttons.push(btn);
      box.appendChild(btn);
    });
    if(group === "common" && (spec.key === "cutinAlertSound" || spec.key === "navSoundMode")){
      const getPreviewKeys = () => {
        const v = Math.round(Number(state.ntune[group][spec.key] ?? def));
        if(spec.key === "cutinAlertSound"){
          if(v === 1) return ["beep_cutin_left", "beep_cutin_right"];
          if(v === 2) return ["chime_cutin_left", "chime_cutin_right"];
          if(v === 3) return ["voice_cutin_left", "voice_cutin_right"];
          if(v === 4) return ["hkmc_cutin_left", "hkmc_cutin_right"];
          if(v === 5) return ["hkmc_voice_cutin_left", "hkmc_voice_cutin_right"];
          return [];
        }
        if(v === 1) return ["chime_overtake_start", "chime_atc_left"];
        if(v === 2) return ["voice_overtake_start", "voice_atc_left"];
        return [];
      };
      const pRow = document.createElement("div");
      pRow.style.cssText = "display:flex;gap:8px;margin-top:10px;flex-wrap:wrap;";
      const bLocal = document.createElement("button");
      bLocal.type = "button";
      bLocal.className = "choice-btn";
      bLocal.style.cssText = "flex:1;min-width:120px;font-size:12px;padding:7px 10px;";
      bLocal.textContent = "📱 폰/PC 미리듣기";
      bLocal.onclick = async () => {
        const keys = getPreviewKeys();
        if(!keys.length){ showToast("알림음이 '끄기' 상태입니다"); return; }
        bLocal.disabled = true;
        try {
          for(let i = 0; i < keys.length; i++){
            await new Promise((resolve) => {
              const a = new Audio("/api/sound/wav?key=" + encodeURIComponent(keys[i]));
              a.onended = () => setTimeout(resolve, 260);
              a.onerror = () => resolve();
              a.play().catch(() => resolve());
            });
          }
        } finally {
          bLocal.disabled = false;
        }
      };
      const bDev = document.createElement("button");
      bDev.type = "button";
      bDev.className = "choice-btn";
      bDev.style.cssText = "flex:1;min-width:120px;font-size:12px;padding:7px 10px;";
      bDev.textContent = "🔊 콤마4 스피커 테스트";
      bDev.onclick = async () => {
        const keys = getPreviewKeys();
        if(!keys.length){ showToast("알림음이 '끄기' 상태입니다"); return; }
        bDev.disabled = true;
        try {
          const r = await api("/api/sound/preview", { keys });
          showToast(r.message || "콤마4 스피커로 테스트 재생 중", "ok");
        } catch(e) {
          showToast(e.message || "주행 중에는 폰/PC 미리듣기를 이용해 주세요", "err");
        } finally {
          setTimeout(() => { bDev.disabled = false; }, 1200);
        }
      };
      pRow.appendChild(bLocal);
      pRow.appendChild(bDev);
      card.appendChild(pRow);
    }
    return card;
  }

  const isManualSteerInactive = (group === "common" && spec.key === "steerRatio" && Number(state.ntune.common.useLiveSteerRatio) >= 0.5);
  if(isManualSteerInactive) card.classList.add("inactive-hint");

  const stepOpts0 = getStepOptions(spec.min, spec.max, spec.step)[0];
  const dispStep = Math.min(Number(spec.step) || 1, stepOpts0);
  const fmtBadge = (v, stepP) => {
    if(group === "common" && spec.key === "soundVolume" && Number(v) <= 0.001) return "0 % (완전 무음)";
    if(group === "common" && spec.key === "screenBrightness" && Number(v) <= 0.001) return "자동";
    return fmtNum(v, stepP) + (spec.unit ? " " + spec.unit : "");
  };
  const changed = Math.abs(cur - def) > 1e-6;
  card.innerHTML = `
    <div class="card-head">
      <div>
        <div class="card-title">${spec.label}${recBadge}${isManualSteerInactive ? ' <span style="font-size:11px;font-weight:700;color:var(--muted)">(자동 학습 ON · 미적용)</span>' : ""}</div>
        <div class="card-key">${spec.key}</div>
      </div>
      <span class="val-badge ${changed ? "changed" : ""}">${fmtBadge(cur, dispStep)}</span>
    </div>
    <div class="card-desc">${spec.desc}</div>`;

  const badge = card.querySelector(".val-badge");
  mountStepper(card, {
    keyId: group + ":" + spec.key,
    min: spec.min,
    max: spec.max,
    baseStep: spec.step,
    def: def,
    unit: spec.unit,
    disabled: dimmed,
    getValue: () => state.ntune[group][spec.key],
    onApply: (rounded, precStep) => {
      state.ntune[group][spec.key] = rounded;
      badge.textContent = fmtBadge(rounded, precStep);
      badge.classList.toggle("changed", Math.abs(rounded - def) > 1e-6);
      scheduleSave(group, spec.key, rounded);
    },
  });
  return card;
}

const LANE_OT_PRESETS = [
  {
    id: "calm",
    title: "여유 · 시내 중심",
    tag: "초보 추천",
    sub: "자동 추월 끔 · 깜빡이/법규 안전 최우선",
    values: {
      autoOvertakeEnabled: 0.0, autoOvertakeProfile: 0.0, autoOvertakeBoostKph: 5.0,
      autoOvertakeReturnRight: 1.0, autoOvertakeGapSeek: 1.0, autoKeepRightEnabled: 0.0,
      autoMergeYieldEnabled: 1.0, ev4SolidLineBlock: 1.0, ev4BusLaneBlock: 1.0,
      ev4KoreaLawGuard: 1.0, atcMode: 2.0,
    },
  },
  {
    id: "smart",
    title: "스마트 표준",
    tag: "권장",
    sub: "고속도로 자동 추월·복귀·양보 균형 세팅",
    values: {
      autoOvertakeEnabled: 1.0, autoOvertakeProfile: 1.0, autoOvertakeBoostKph: 10.0,
      autoOvertakeReturnRight: 1.0, autoOvertakeGapSeek: 1.0, autoKeepRightEnabled: 1.0,
      autoMergeYieldEnabled: 1.0, autoOvertakeReturnRetryMax: 2.0, autoOvertakeSlowTime: 7.0,
      autoOvertakeCooldown: 25.0, ev4SolidLineBlock: 1.0, ev4BusLaneBlock: 1.0,
      ev4KoreaLawGuard: 1.0, atcMode: 2.0,
    },
  },
  {
    id: "hurry",
    title: "민첩 추월",
    tag: "고속도로",
    sub: "빠른 선제 추월 + 추월 가속 +15 km/h",
    values: {
      autoOvertakeEnabled: 1.0, autoOvertakeProfile: 2.0, autoOvertakeBoostKph: 15.0,
      autoOvertakeReturnRight: 1.0, autoOvertakeGapSeek: 1.0, autoKeepRightEnabled: 1.0,
      autoMergeYieldEnabled: 1.0, autoOvertakeReturnRetryMax: 2.0, autoOvertakeSlowTime: 5.0,
      autoOvertakeCooldown: 15.0, ev4SolidLineBlock: 1.0, ev4BusLaneBlock: 1.0,
      ev4KoreaLawGuard: 1.0, atcMode: 3.0,
    },
  },
];

const TAB_SECTIONS = {
  lane_ot: [
    {
      id: "sec_overtake",
      group: "common",
      title: "스마트 자동 추월",
      subtitle: "앞차가 느릴 때 좌측으로 추월하고 안전하게 우측 복귀합니다",
      masterKey: "autoOvertakeEnabled",
      basic: [
        "autoOvertakeEnabled", "autoOvertakeProfile", "autoOvertakeBoostKph",
        "autoOvertakeReturnRight", "autoOvertakeGapSeek", "autoKeepRightEnabled", "autoMergeYieldEnabled",
      ],
      advanced: [
        "autoOvertakeReturnRetryMax", "autoOvertakeMinSpeed", "autoOvertakeFastSpeedDiff",
        "autoOvertakeSpeedDropPct", "autoOvertakeMaxDropPct", "autoOvertakeSlowTime",
        "autoOvertakeCooldown", "autoOvertakeFarBsdGuard", "autoOvertakeMultiRadar",
      ],
    },
    {
      id: "sec_atc",
      group: "common",
      title: "내비 연동 자동 차선변경 · IC 진출 (ATC)",
      subtitle: "목적지 경로에 맞춰 고속도로 분기점 진출과 차로 이동을 돕습니다",
      masterKey: "atcMode",
      basic: ["atcMode", "atcPreLaneChange", "ev4AutoBlinkerKick"],
      advanced: [],
    },
    {
      id: "sec_lc_law",
      group: "common",
      title: "깜빡이 차선변경 · 도로교통법 안전",
      subtitle: "수동 깜빡이 차선변경 동작과 실선·버스전용차로 보호 규칙입니다",
      basic: ["autoLaneChange", "ev4ManualBlinkerPriority", "autoLaneChangeOneTouchHold", "ev4SolidLineBlock", "ev4BusLaneBlock", "ev4KoreaLawGuard"],
      advanced: ["autoLaneChangeDelay", "manualLowSpeedTurn", "fsdLcEntryAssist", "fsdAdjacentShyness", "ev4FarBsdBlock"],
    },
  ],
  scc_v3: [
    {
      id: "sec_long_core",
      group: "scc_v3",
      title: "차간거리 · 정차 · 감속 감각",
      subtitle: "평소 주행감에 가장 직접적인 영향을 주는 가감속 핵심 설정입니다",
      basic: ["stopDistance", "followDistanceFactor", "comportBrake", "curveSpeedFactor"],
      advanced: ["stoppingDecelRate", "accelTargetFactor", "decelTargetFactor", "longActuatorDelay", "curveMinSpeedKph"],
    },
    {
      id: "sec_long_safety",
      group: "scc_v3",
      title: "신호등 · 끼어들기 · 안전 보조",
      subtitle: "실시간 신호등 정지와 끼어들기 조기 감속 등 주행 안전 기능입니다",
      basic: ["autospeed", "citsTrafficLightStop", "ev4MultiRadarCutin", "openRoadCruiseBoost"],
      advanced: ["citsStopLineOffset", "ev4StockAdasisLimit", "ev4AdasisCurveDecel", "ev4CameraTsrLimit", "ev4SlipCurveGuard"],
    },
    {
      id: "sec_cruise_mad",
      group: "scc_v3",
      title: "크루즈 버튼 · 상시조향(MAD)",
      subtitle: "핸들 버튼 증감 단위와 크루즈 OFF 상태의 회생제동 동작입니다",
      basic: ["cruiseStepShort", "cruiseStepLong", "stockAutoRegenPass"],
      advanced: ["cruiseLongPressSec", "madDecelAssist", "madAutoEngage", "madAutoGasTok"],
    },
  ],
  steer: [
    {
      id: "sec_e2e_center",
      group: "common",
      title: "E2E 차선 중앙 · 좌우 위치 보정",
      subtitle: "차량이 한쪽으로 치우쳐 달릴 때 중앙 위치를 미세하게 맞춥니다",
      basic: ["e2eLaneCenterGain", "cameraOffset"],
      advanced: ["e2eStraightDeadzone", "cameraYawTrimDeg"],
    },
    {
      id: "sec_steer_adv",
      group: "common",
      title: "EV4 조향 감각 · 저속 광각 보조",
      subtitle: "저속 급회전·유턴 SPAS1 광각 보조(최대 25~27 km/h) 및 조향 반응 튜닝입니다",
      basic: ["ev4SpasSteerMaxKph", "angleRateScale", "angleMinTorque"],
      advanced: ["useLiveSteerRatio", "steerRatio", "pathFactor", "angleMaxTorque", "latSuspendAngleDeg"],
    },
  ],
  sound_ui: [
    {
      id: "sec_sound_disp",
      group: "common",
      title: "콤마4 소리 · 화면 · 편의 · 계기판",
      subtitle: "안내음·끼어들기 경고음, 볼륨, 화면 밝기, 후진 자동 비상등 및 EV4 계기판 설정입니다",
      basic: ["ev4ReverseAutoHazard", "soundVolume", "navSoundMode", "cutinAlertSound", "screenBrightness", "screenOffOnroad"],
      advanced: ["soundMuteNonCriticalOnly", "ev4ClusterVisual"],
    },
  ],
};

function isCardDimmed(sec, key){
  if(key === "openRoadCruiseBoost"){
    return Number((state.ntune.scc_v3 || {}).autospeed) <= 0.001;
  }
  if(!sec.masterKey || key === sec.masterKey) return false;
  const grpVals = state.ntune[sec.group] || {};
  if(sec.masterKey === "atcMode" && key === "ev4AutoBlinkerKick"){
    return Number(grpVals.atcMode) <= 0.001 && Number(grpVals.autoOvertakeEnabled) <= 0.001;
  }
  return Number(grpVals[sec.masterKey]) <= 0.001;
}

function renderSectionIntoGrid(grid, sec, specMaps, isFirst, isSearch){
  const byKey = specMaps[sec.group] || {};
  const q = settingQuery.trim().toLowerCase();
  const match = (s) => !q || (s.label || "").toLowerCase().includes(q) || (s.desc || "").toLowerCase().includes(q) || (s.key || "").toLowerCase().includes(q);
  const basicSpecs = sec.basic.map(k => byKey[k]).filter(Boolean).filter(match);
  const advSpecs = sec.advanced.map(k => byKey[k]).filter(Boolean).filter(match);
  if(!basicSpecs.length && !advSpecs.length) return false;

  const masterOff = sec.masterKey && Number((state.ntune[sec.group] || {})[sec.masterKey]) <= 0.001;
  const hd = document.createElement("div");
  hd.className = "sec-head span-2" + (isFirst ? " first" : "");
  hd.innerHTML = `<div><div class="sec-title">${sec.title}</div><div class="sec-sub">${sec.subtitle}</div></div>`
    + (masterOff ? `<span class="off-pill">현재 OFF · 세부 항목 비활성</span>` : "");
  grid.appendChild(hd);

  basicSpecs.forEach(s => grid.appendChild(makeFieldCard(sec.group, s, {dimmed: isCardDimmed(sec, s.key)})));

  if(advSpecs.length){
    const isOpen = isSearch || Boolean(openAdvSections[sec.id]);
    const ab = document.createElement("button");
    ab.type = "button";
    ab.className = "adv-btn span-2";
    ab.innerHTML = `<span>⚙ 고급 세부 설정 ${isOpen ? "접기" : "펼치기"} (${advSpecs.length}개 · 기본값 권장)</span><span>${isOpen ? "▲" : "▼"}</span>`;
    ab.onclick = () => {
      openAdvSections[sec.id] = !openAdvSections[sec.id];
      renderBody();
    };
    grid.appendChild(ab);
    if(isOpen){
      advSpecs.forEach(s => grid.appendChild(makeFieldCard(sec.group, s, {dimmed: isCardDimmed(sec, s.key)})));
    }
  }
  return true;
}

function renderStructuredTab(root, tabId, title){
  const specMaps = {};
  Object.keys(state.schema || {}).forEach(g => {
    specMaps[g] = {};
    (state.schema[g] || []).forEach(s => { specMaps[g][s.key] = s; });
  });

  const sections = TAB_SECTIONS[tabId] || [];
  const grid = document.createElement("div");
  grid.className = "grid";

  const bar = document.createElement("div");
  bar.className = "group-bar span-2";
  bar.innerHTML = `<div class="sec-label">${title}</div><button type="button" class="btn">이 탭 기본값 복원</button>`;
  bar.querySelector("button").onclick = async () => {
    try{
      const byGroup = {};
      sections.forEach(sec => {
        const sm = specMaps[sec.group] || {};
        sec.basic.concat(sec.advanced).forEach(k => {
          if(sm[k]){
            byGroup[sec.group] = byGroup[sec.group] || {};
            byGroup[sec.group][k] = Number(sm[k].default);
          }
        });
      });
      for(const g of Object.keys(byGroup)){
        const r = await api("/api/ntune", {group: g, values: byGroup[g]});
        state.ntune[g] = r.values;
      }
      renderBody();
      showToast("이 탭의 설정이 기본값으로 복원되었습니다", "ok");
    }catch(e){
      showToast("복원 실패: " + e.message, "err");
    }
  };
  grid.appendChild(bar);

  // One-click presets & smart tuning advisor banner on Lane/Overtake/ATC tab
  if(tabId === "lane_ot"){
    const advHome = buildAdvisorHomeCard();
    if(advHome) grid.appendChild(advHome);
    const curCommon = state.ntune.common || {};
    const pbox = document.createElement("div");
    pbox.className = "preset-box span-2";
    pbox.innerHTML = `<div class="preset-head"><div><div class="sec-title">원클릭 추천 프리셋</div><div class="sec-sub">주행 스타일에 맞춰 자동 추월·성향·복귀·법규를 한 번에 적용합니다</div></div></div><div class="preset-grid"></div>`;
    const pgrid = pbox.querySelector(".preset-grid");
    LANE_OT_PRESETS.forEach(pr => {
      const isMatch = Object.keys(pr.values).every(k => Math.abs(Number(curCommon[k]) - Number(pr.values[k])) < 1e-4);
      const card = document.createElement("button");
      card.type = "button";
      card.className = "preset-card" + (isMatch ? " active" : "");
      card.innerHTML = `<div class="preset-top"><span class="preset-title">${pr.title}</span><span class="preset-tag">${pr.tag}</span></div><div class="preset-sub">${pr.sub}</div>`;
      card.onclick = async () => {
        try{
          const r = await api("/api/ntune", {group: "common", values: pr.values});
          state.ntune.common = r.values;
          renderBody();
          showToast(`'${pr.title}' 프리셋 실시간 반영됨`, "ok");
        }catch(e){
          showToast("프리셋 적용 실패: " + e.message, "err");
        }
      };
      pgrid.appendChild(card);
    });
    grid.appendChild(pbox);
  }

  let first = true;
  sections.forEach(sec => {
    if(renderSectionIntoGrid(grid, sec, specMaps, first, false)) first = false;
  });

  // Safety fallback: show any unmapped keys in the group so nothing is ever hidden
  if(tabId === "scc_v3" || tabId === "steer"){
    const g = tabId === "scc_v3" ? "scc_v3" : "common";
    const mapped = new Set();
    Object.values(TAB_SECTIONS).flat().filter(s => s.group === g).forEach(s => {
      s.basic.forEach(k => mapped.add(k));
      s.advanced.forEach(k => mapped.add(k));
    });
    const extras = (state.schema[g] || []).filter(s => !mapped.has(s.key));
    extras.forEach(s => grid.appendChild(makeFieldCard(g, s)));
  }

  root.appendChild(grid);
}

function renderSearchResults(root){
  const specMaps = {};
  Object.keys(state.schema || {}).forEach(g => {
    specMaps[g] = {};
    (state.schema[g] || []).forEach(s => { specMaps[g][s.key] = s; });
  });
  const grid = document.createElement("div");
  grid.className = "grid";
  const bar = document.createElement("div");
  bar.className = "group-bar span-2";
  bar.innerHTML = `<div class="sec-label">"${escHtml(settingQuery.trim())}" 전체 설정 검색 결과</div><button type="button" class="btn">검색 지우기</button>`;
  bar.querySelector("button").onclick = () => {
    settingQuery = "";
    const inp = document.getElementById("setting-search");
    if(inp) inp.value = "";
    renderBody();
  };
  grid.appendChild(bar);
  let found = false;
  let first = true;
  Object.values(TAB_SECTIONS).flat().forEach(sec => {
    if(renderSectionIntoGrid(grid, sec, specMaps, first, true)){
      found = true;
      first = false;
    }
  });
  if(!found){
    const emp = document.createElement("div");
    emp.className = "card span-2";
    emp.style.textAlign = "center";
    emp.style.color = "var(--muted)";
    emp.textContent = "일치하는 설정 항목이 없습니다.";
    grid.appendChild(emp);
  }
  root.appendChild(grid);
}

function renderGroupGrid(root, groupId, title){
  const grid = document.createElement("div");
  grid.className = "grid";
  const bar = document.createElement("div");
  bar.className = "group-bar span-2";
  bar.innerHTML = `<div class="sec-label">${title}</div><button class="btn">이 그룹 초기화</button>`;
  bar.querySelector("button").onclick = async () => {
    try{
      const r = await api("/api/ntune/reset", {group: groupId});
      state.ntune = r.ntune;
      renderBody();
      showToast("기본값으로 복원되었습니다", "ok");
    }catch(e){
      showToast("복원 실패: " + e.message, "err");
    }
  };
  grid.appendChild(bar);
  (state.schema[groupId] || []).forEach(spec => grid.appendChild(makeFieldCard(groupId, spec)));
  root.appendChild(grid);
}

async function saveParam(key, value, toastMsg){
  const r = await api("/api/params", {key, value});
  state.params[key] = r.value;
  if(key === "SelectedCar_v2"){
    state.device.selected_car = r.value;
    renderHeader();
  }
  showToast(toastMsg || (r.requires_reboot ? "저장됨 (재부팅 후 적용)" : "설정 저장됨"), "ok");
  return r;
}

function makeParamCard(spec, disabled){
  const cur = state.params[spec.key];
  const card = document.createElement("div");
  card.className = "card";

  if(spec.kind === "car_select"){
    card.className += " span-2";
    const cars = state.car_options || [];
    card.innerHTML = `
      <div class="card-head">
        <div><div class="card-title">${spec.label}</div><div class="card-key">${spec.key} · 현재: ${escHtml(cur || "자동 인식")}</div></div>
        <button class="btn" id="car-auto-btn" ${disabled ? "disabled" : ""}>자동 인식</button>
      </div>
      <div class="card-desc">${spec.desc}</div>
      <div style="display:grid;grid-template-columns:1fr;gap:8px;margin-top:10px">
        <input type="text" id="car-search" placeholder="차종 검색 (예: EV4, IONIQ, SORENTO...)" ${disabled ? "disabled" : ""}>
        <select id="car-sel" ${disabled ? "disabled" : ""}></select>
      </div>`;
    const search = card.querySelector("#car-search");
    const sel = card.querySelector("#car-sel");
    search.value = carQuery;
    const fillOptions = () => {
      const q = search.value.trim().toLowerCase();
      sel.innerHTML = "";
      const optAuto = document.createElement("option");
      optAuto.value = "";
      optAuto.textContent = "자동 인식 (Auto)";
      sel.appendChild(optAuto);
      cars.filter(c => !q || c.toLowerCase().includes(q)).forEach(c => {
        const o = document.createElement("option");
        o.value = c;
        o.textContent = c;
        sel.appendChild(o);
      });
      sel.value = cur || "";
    };
    fillOptions();
    search.oninput = () => { carQuery = search.value; fillOptions(); };
    sel.onchange = async () => {
      try{
        await saveParam(spec.key, sel.value, "차량 변경됨 (재부팅 필요): " + (sel.value || "자동 인식"));
        renderBody();
      }catch(e){
        showToast(e.message, "err");
        loadState(false);
      }
    };
    card.querySelector("#car-auto-btn").onclick = async () => {
      try{
        await saveParam(spec.key, "", "차량 자동 인식으로 변경됨 (재부팅 필요)");
        renderBody();
      }catch(e){
        showToast(e.message, "err");
      }
    };
    return card;
  }

  if(spec.kind === "choice_int"){
    card.innerHTML = `<div class="card-title">${spec.label}</div><div class="card-key">${spec.key}</div><div class="card-desc">${spec.desc}</div><div class="choices"></div>`;
    const box = card.querySelector(".choices");
    spec.choices.forEach((cval, idx) => {
      const btn = document.createElement("button");
      btn.className = "choice-btn" + (Number(cur) === Number(cval) ? " active" : "");
      btn.textContent = spec.labels[idx];
      btn.disabled = disabled;
      btn.onclick = async () => {
        try{
          await saveParam(spec.key, cval, spec.label + " → " + spec.labels[idx]);
          renderBody();
        }catch(e){
          showToast(e.message, "err");
        }
      };
      box.appendChild(btn);
    });
    return card;
  }

  if(spec.kind === "range_int"){
    const def = Number(spec.default);
    const val = Number(cur);
    const changed = val !== def;
    card.innerHTML = `
      <div class="card-head">
        <div><div class="card-title">${spec.label}</div><div class="card-key">${spec.key}</div></div>
        <span class="val-badge ${changed ? "changed" : ""}">${val}${spec.unit ? " " + spec.unit : ""}</span>
      </div>
      <div class="card-desc">${spec.desc}</div>`;
    const badge = card.querySelector(".val-badge");
    mountStepper(card, {
      keyId: "param:" + spec.key,
      min: spec.min,
      max: spec.max,
      baseStep: spec.step || 1,
      def: def,
      unit: spec.unit || "",
      disabled: disabled,
      getValue: () => state.params[spec.key],
      onApply: (rounded) => {
        state.params[spec.key] = rounded;
        badge.textContent = rounded + (spec.unit ? " " + spec.unit : "");
        badge.classList.toggle("changed", rounded !== def);
        const tk = "p:" + spec.key;
        clearTimeout(timers[tk]);
        pendingSaves[tk] = {
          path: "/api/params",
          body: {key: spec.key, value: rounded},
          onDone: (r) => { if(state && state.params && r) state.params[spec.key] = r.value; },
        };
        timers[tk] = setTimeout(() => {
          delete timers[tk];
          delete pendingSaves[tk];
          saveParam(spec.key, rounded, spec.label + ": " + rounded + (spec.unit ? " " + spec.unit : ""))
            .catch(e => { showToast(e.message, "err"); loadState(false); });
        }, 150);
      },
    });
    return card;
  }

  const on = Boolean(cur);
  card.innerHTML = `<div class="switch-row">
    <div><div class="card-title">${spec.label}</div><div class="card-key">${spec.key}</div><div class="card-desc">${spec.desc}</div></div>
    <button class="toggle ${on ? "on" : ""}" ${disabled ? "disabled" : ""}></button>
  </div>`;
  const btn = card.querySelector(".toggle");
  btn.onclick = async () => {
    if(disabled) return;
    const nv = !Boolean(state.params[spec.key]);
    try{
      const r = await saveParam(spec.key, nv);
      btn.classList.toggle("on", Boolean(r.value));
    }catch(e){
      showToast(e.message, "err");
      loadState(false);
    }
  };
  return card;
}

function renderBaseBackupTab(root){
  const onroad = state.device.onroad;
  const live = state.params_schema.filter(p => !p.requires_reboot && p.section !== "device");
  const locked = state.params_schema.filter(p => p.requires_reboot && p.section === "vehicle");

  const grid = document.createElement("div");
  grid.className = "grid";

  const l1 = document.createElement("div");
  l1.className = "sec-label span-2";
  l1.textContent = "실시간 변경 가능한 주행 · 전원 기본설정";
  grid.appendChild(l1);
  live.forEach(spec => grid.appendChild(makeParamCard(spec, false)));

  const l2 = document.createElement("div");
  l2.className = "sec-label span-2";
  l2.style.marginTop = "4px";
  l2.textContent = "차량 · 제어 핵심 설정 (변경 후 재부팅 필요)";
  grid.appendChild(l2);

  if(onroad){
    const b = document.createElement("div");
    b.className = "banner warn span-2";
    b.textContent = "주행 중(Onroad)이므로 안전을 위해 재부팅이 필요한 차량 설정은 잠겨 있습니다.";
    grid.appendChild(b);
  }
  locked.forEach(spec => grid.appendChild(makeParamCard(spec, onroad)));

  const l3 = document.createElement("div");
  l3.className = "sec-label span-2";
  l3.style.marginTop = "6px";
  l3.textContent = "nTune 설정 백업 · 복원 · 초기화";
  grid.appendChild(l3);

  const jsonStr = JSON.stringify({ntune: state.ntune}, null, 2);
  const c1 = document.createElement("div");
  c1.className = "card span-2";
  c1.innerHTML = `<div class="card-title">nTune 설정 백업 및 복원 (JSON)</div>
    <div class="card-desc">현재 콤마4에 저장된 튜닝 값을 복사하거나 수정 후 가져오기로 일괄 반영할 수 있습니다.</div>
    <div style="margin-top:10px"><textarea id="backup-txt"></textarea></div>
    <div class="row-btns">
      <button type="button" class="btn primary" id="btn-copy">JSON 복사</button>
      <button type="button" class="btn" id="btn-dl">파일 다운로드</button>
      <button type="button" class="btn" id="btn-import">JSON 가져오기 적용</button>
      <button type="button" class="btn danger" id="btn-reset-all">nTune 전체 기본값 초기화</button>
    </div>`;
  c1.querySelector("#backup-txt").value = jsonStr;
  c1.querySelector("#btn-copy").onclick = async () => {
    try{
      await navigator.clipboard.writeText(c1.querySelector("#backup-txt").value);
      showToast("클립보드에 복사되었습니다", "ok");
    }catch(_){
      c1.querySelector("#backup-txt").select();
      document.execCommand("copy");
      showToast("복사되었습니다", "ok");
    }
  };
  c1.querySelector("#btn-dl").onclick = () => {
    const blob = new Blob([c1.querySelector("#backup-txt").value], {type:"application/json"});
    const a = document.createElement("a");
    a.href = URL.createObjectURL(blob);
    a.download = "npilot_ntune_backup.json";
    a.click();
    URL.revokeObjectURL(a.href);
  };
  c1.querySelector("#btn-import").onclick = async () => {
    try{
      const parsed = JSON.parse(c1.querySelector("#backup-txt").value);
      const payload = parsed.ntune ? parsed : {ntune: parsed};
      const r = await api("/api/ntune/import", payload);
      state.ntune = r.ntune;
      renderTabs();
      renderBody();
      showToast("JSON 설정이 일괄 적용되었습니다", "ok");
    }catch(e){
      showToast("가져오기 실패: " + e.message, "err");
    }
  };
  c1.querySelector("#btn-reset-all").onclick = async () => {
    if(!confirm("모든 nTune 파라미터를 기본값으로 초기화할까요?")) return;
    try{
      const r = await api("/api/ntune/reset", {group: "all"});
      state.ntune = r.ntune;
      renderTabs();
      renderBody();
      showToast("전체 nTune 기본값으로 초기화되었습니다", "ok");
    }catch(e){
      showToast("초기화 실패: " + e.message, "err");
    }
  };
  grid.appendChild(c1);

  const legacyCard = document.createElement("div");
  legacyCard.className = "card span-2";
  legacyCard.innerHTML = `<div class="switch-row">
    <div>
      <div class="card-title">레거시 '토크 조향 (lat_torque_v4)' 설정 보기</div>
      <div class="card-desc">EV4는 각도제어(Angle) 차량으로 [조향 · 차선중앙] 탭을 사용합니다. 타 토크제어 차량을 사용할 때만 켜세요.</div>
    </div>
    <button type="button" class="toggle ${showLegacyTorque ? "on" : ""}" id="btn-toggle-legacy-tq"></button>
  </div>`;
  legacyCard.querySelector("#btn-toggle-legacy-tq").onclick = () => {
    showLegacyTorque = !showLegacyTorque;
    renderBody();
  };
  grid.appendChild(legacyCard);

  root.appendChild(grid);
  if(showLegacyTorque){
    const wrap = document.createElement("div");
    wrap.style.marginTop = "12px";
    renderGroupGrid(wrap, "lat_torque_v4", "토크 조향 (lat_torque_v4 · 타 차종 전용)");
    root.appendChild(wrap);
  }
}

async function runAction(action, confirmMsg){
  if(confirmMsg && !confirm(confirmMsg)) return;
  if(action === "reboot" || action === "poweroff"){
    await flushPendingSaves(false);
  }
  gitBusy = true;
  renderBody();
  try{
    const r = await api("/api/action", {action});
    if(action === "git_check"){
      gitBehind = Number(r.behind || 0);
      gitLog = (r.output || "") + (r.commits && r.commits.length ? "\n\n[대기 커밋]\n" + r.commits.join("\n") : "");
      showToast(r.message, "ok");
    }else if(action === "git_pull"){
      gitBehind = 0;
      gitLog = r.output || r.message || "";
      showToast(r.message, "ok");
      await loadState(false);
      return;
    }else{
      showToast(r.message || "작업 요청 완료", "ok");
      await loadState(false);
      return;
    }
  }catch(e){
    const out = (e.data && e.data.output) ? "\n" + e.data.output : "";
    if(action === "git_check" || action === "git_pull"){
      gitLog = (e.message || "오류") + out;
    }
    showToast(e.message, "err");
  }finally{
    gitBusy = false;
    renderBody();
  }
}

async function saveGitUpdater(updates, toastMsg){
  try{
    const r = await api("/api/git_updater", updates);
    if(state && state.system && r.git_updater){
      state.system.git_updater = r.git_updater;
    }
    renderHeader();
    renderBody();
    if(toastMsg) showToast(toastMsg, "ok");
  }catch(e){
    showToast("자동 업데이트 설정 실패: " + e.message, "err");
  }
}

async function saveAgyConfig(updates, toastMsg){
  try{
    const r = await api("/api/agy/config", updates);
    if(state && state.system && r.config){
      state.system.agy_live = r.config;
    }
    if(!r.config.enabled && activeTab === "agy_live"){
      navigateToTab("device");
    }else{
      renderTabs();
      renderBody();
    }
    if(toastMsg){
      const extra = r.synced_to_server ? " (AGY 서버 동기화됨)" : (r.config.enabled ? " (로컬 저장됨 · AGY 서버 오프라인)" : "");
      showToast(toastMsg + extra, "ok");
    }
  }catch(e){
    showToast("AGY 옵션 저장 실패: " + e.message, "err");
  }
}

function _agyInlineMd(raw){
  let s = escHtml(raw || "");
  s = s.replace(/`([^`\n]+)`/g, "<code>$1</code>");
  s = s.replace(/\*\*([^*\n]+)\*\*/g, "<strong>$1</strong>");
  return s;
}

function renderAgyMd(txt){
  const lines = String(txt || "").replace(/\r\n/g, "\n").split("\n");
  const out = [];
  let i = 0;
  const isTblSep = (l) => /^\s*\|?\s*:?-{2,}:?\s*(\|\s*:?-{2,}:?\s*)+\|?\s*$/.test(l);
  const splitRow = (l) => l.trim().replace(/^\|/, "").replace(/\|$/, "").split("|").map(c => c.trim());

  while(i < lines.length){
    const line = lines[i];
    const trimmed = line.trim();
    if(!trimmed){
      i++;
      continue;
    }
    // Fenced code block
    if(trimmed.startsWith("```")){
      const codeLines = [];
      i++;
      while(i < lines.length && !lines[i].trim().startsWith("```")){
        codeLines.push(lines[i]);
        i++;
      }
      if(i < lines.length) i++;
      out.push(`<pre class="log-box" style="margin:6px 0;max-height:220px;">${escHtml(codeLines.join("\n"))}</pre>`);
      continue;
    }
    // Markdown table
    if(trimmed.includes("|") && i + 1 < lines.length && isTblSep(lines[i + 1])){
      const headers = splitRow(line);
      i += 2;
      const bodyRows = [];
      while(i < lines.length && lines[i].trim().includes("|") && !lines[i].trim().startsWith("```")){
        bodyRows.push(splitRow(lines[i]));
        i++;
      }
      const thHtml = headers.map(h => `<th>${_agyInlineMd(h)}</th>`).join("");
      const tbHtml = bodyRows.map(r => `<tr>${headers.map((_, ci) => `<td>${_agyInlineMd(r[ci] || "")}</td>`).join("")}</tr>`).join("");
      out.push(`<div class="agy-md-tbl-wrap"><table class="agy-md-tbl"><thead><tr>${thHtml}</tr></thead><tbody>${tbHtml}</tbody></table></div>`);
      continue;
    }
    // Horizontal rule
    if(/^(-{3,}|\*{3,}|_{3,})$/.test(trimmed)){
      out.push('<hr class="agy-md-hr">');
      i++;
      continue;
    }
    // Heading
    const hm = trimmed.match(/^#{1,4}\s+(.+)$/);
    if(hm){
      out.push(`<div class="agy-md-h">${_agyInlineMd(hm[1])}</div>`);
      i++;
      continue;
    }
    // Blockquote
    if(trimmed.startsWith(">")){
      const bq = [];
      while(i < lines.length && lines[i].trim().startsWith(">")){
        bq.push(_agyInlineMd(lines[i].trim().replace(/^>\s?/, "")));
        i++;
      }
      out.push(`<div class="agy-md-bq">${bq.join("<br>")}</div>`);
      continue;
    }
    // Bullet / numbered list
    if(/^([-*•]|\d+\.)\s+/.test(trimmed)){
      const items = [];
      while(i < lines.length && /^([-*•]|\d+\.)\s+/.test(lines[i].trim())){
        items.push(`<li>${_agyInlineMd(lines[i].trim().replace(/^([-*•]|\d+\.)\s+/, ""))}</li>`);
        i++;
      }
      out.push(`<ul class="agy-md-ul">${items.join("")}</ul>`);
      continue;
    }
    // Paragraph
    const pLines = [];
    while(i < lines.length){
      const t = lines[i].trim();
      if(!t || t.startsWith("```") || /^#{1,4}\s+/.test(t) || /^(-{3,}|\*{3,}|_{3,})$/.test(t) || t.startsWith(">") || /^([-*•]|\d+\.)\s+/.test(t)) break;
      if(t.includes("|") && i + 1 < lines.length && isTblSep(lines[i + 1])) break;
      pLines.push(_agyInlineMd(lines[i]));
      i++;
    }
    out.push(`<div class="agy-md-p">${pLines.join("<br>")}</div>`);
  }
  return out.join("");
}

function stopAgyPoll(){
  if(timers._agyPoll){
    clearInterval(timers._agyPoll);
    timers._agyPoll = null;
  }
}

function startAgyPoll(sid){
  stopAgyPoll();
  if(!sid) return;
  agyUi.pollFailCount = 0;
  timers._agyPoll = setInterval(async () => {
    if(activeTab !== "agy_live"){
      stopAgyPoll();
      return;
    }
    try{
      const r = await api("/api/agy/session?id=" + encodeURIComponent(sid));
      agyUi.pollFailCount = 0;
      agyUi.activeSession = r.session || agyUi.activeSession;
      agyUi.busy = Boolean(r.running);
      agyUi.livePollStatus = r.live_status || "";
      agyUi.livePollText = r.live_text || "";
      if(!r.running){
        stopAgyPoll();
        await loadAgyLive(true);
      }else if(agyUi.subTab === "chat"){
        renderBody();
      }
    }catch(_e){
      agyUi.pollFailCount = (agyUi.pollFailCount || 0) + 1;
      if(agyUi.pollFailCount < 4){
        agyUi.livePollStatus = `통신 일시 오류 — 자동 재시도 중 (${agyUi.pollFailCount}/4)...`;
        if(agyUi.subTab === "chat") renderBody();
        return;
      }
      stopAgyPoll();
      agyUi.busy = false;
      showToast("AGY 응답 폴링 연결이 끊어졌습니다. 새로고침해 주세요.", "err");
      renderBody();
    }
  }, 1200);
}

async function loadAgyLive(silent){
  if(!state || !state.system || !state.system.agy_live || !state.system.agy_live.enabled) return;
  if(!silent) agyUi.loading = true;
  if(!silent) renderBody();
  try{
    const r = await api("/api/agy/status");
    agyUi.reachable = Boolean(r.reachable);
    agyUi.error = r.error || "";
    agyUi.liveStatus = r.live_status || null;
    agyUi.sessions = r.sessions || [];
    agyUi.proposals = r.proposals || [];
    if(agyUi.reachable){
      if(!agyUi.activeSessionId && agyUi.sessions.length){
        agyUi.activeSessionId = agyUi.sessions[0].id;
      }
      if(agyUi.activeSessionId){
        const sr = await api("/api/agy/session?id=" + encodeURIComponent(agyUi.activeSessionId)).catch(() => null);
        if(sr && sr.session){
          agyUi.activeSession = sr.session;
          agyUi.busy = Boolean(sr.running);
          agyUi.livePollStatus = sr.live_status || "";
          agyUi.livePollText = sr.live_text || "";
          if(sr.running) startAgyPoll(agyUi.activeSessionId);
        }
      }
    }
  }catch(e){
    agyUi.reachable = false;
    agyUi.error = e.message;
  }finally{
    agyUi.loading = false;
    renderTabs();
    if(activeTab === "agy_live") renderBody();
  }
}

async function agySelectSession(sid){
  agyUi.activeSessionId = sid;
  stopAgyPoll();
  try{
    const sr = await api("/api/agy/session?id=" + encodeURIComponent(sid));
    agyUi.activeSession = sr.session || null;
    agyUi.busy = Boolean(sr.running);
    agyUi.livePollStatus = sr.live_status || "";
    agyUi.livePollText = sr.live_text || "";
    if(sr.running) startAgyPoll(sid);
  }catch(e){
    showToast("대화 불러오기 실패: " + e.message, "err");
  }
  renderBody();
}

async function agyCreateSession(){
  try{
    const r = await api("/api/agy/session", {title: "새 EV4 질의", mode: "full"});
    if(r.session){
      agyUi.activeSessionId = r.session.id;
      agyUi.activeSession = r.session;
      agyUi.sessions.unshift(r.session);
      renderBody();
    }
  }catch(e){
    showToast("새 대화 생성 실패: " + e.message, "err");
  }
}

async function agySendChat(overridePrompt){
  if(agyUi.busy) return;
  const inp = document.getElementById("agy-chat-input");
  const prompt = String(overridePrompt != null ? overridePrompt : (inp ? inp.value : agyUi.chatDraft)).trim();
  if(!prompt) return;
  try{
    if(!agyUi.activeSessionId){
      const nr = await api("/api/agy/session", {title: prompt.slice(0, 36), mode: "full"});
      if(nr.session){
        agyUi.activeSessionId = nr.session.id;
        agyUi.activeSession = nr.session;
        agyUi.sessions.unshift(nr.session);
      }
    }
    if(overridePrompt == null){
      agyUi.chatDraft = "";
      if(inp) inp.value = "";
    }
    agyUi.busy = true;
    agyUi.livePollStatus = "AGY 분석 · 작업 시작...";
    agyUi.livePollText = "";
    if(agyUi.activeSession){
      agyUi.activeSession.messages = agyUi.activeSession.messages || [];
      agyUi.activeSession.messages.push({role: "user", content: prompt});
    }
    renderBody();
    await api("/api/agy/chat", {
      session_id: agyUi.activeSessionId,
      prompt,
      mode: "full",
      scope: agyUi.tuneScope,
    });
    startAgyPoll(agyUi.activeSessionId);
  }catch(e){
    agyUi.busy = false;
    if(overridePrompt == null && !agyUi.chatDraft) agyUi.chatDraft = prompt;
    showToast("AGY 전송 실패: " + e.message, "err");
    renderBody();
  }
}

async function agyCancelChat(){
  if(!agyUi.activeSessionId) return;
  try{
    await api("/api/agy/cancel", {session_id: agyUi.activeSessionId});
    showToast("응답 중지 요청됨", "ok");
  }catch(e){
    showToast("중지 실패: " + e.message, "err");
  }
}

async function agyRunAnalyze(scope){
  if(agyUi.busy) return;
  try{
    agyUi.subTab = "chat";
    agyUi.busy = true;
    agyUi.livePollStatus = "실시간 주행튜닝 분석 시작 중...";
    agyUi.livePollText = "";
    renderBody();
    const r = await api("/api/agy/analyze", {scope: scope || agyUi.tuneScope});
    if(r.session_id){
      agyUi.activeSessionId = r.session_id;
      const sr = await api("/api/agy/session?id=" + encodeURIComponent(r.session_id)).catch(() => null);
      if(sr && sr.session) agyUi.activeSession = sr.session;
      startAgyPoll(r.session_id);
      renderBody();
    }
  }catch(e){
    agyUi.busy = false;
    showToast("주행튜닝 분석 시작 실패: " + e.message, "err");
    renderBody();
  }
}

async function agyProposalAction(pid, action){
  if(action === "apply" && !confirm("AGY 권장 nTune 값을 콤마4에 즉시 반영할까요? (약 1초 내 핫-리로드 · 언제든 되돌리기 가능)")) return;
  if(action === "rollback" && !confirm("적용 직전의 원래 nTune 값으로 즉시 되돌릴까요?")) return;
  try{
    const r = await api("/api/agy/proposal/" + action, {id: pid});
    if(state && r.ntune) state.ntune = r.ntune;
    const msg = action === "apply" ? "콤마4에 즉시 반영 완료 (1초 핫-리로드)" : (action === "rollback" ? "적용 전 값으로 원복 완료" : "제안을 거절했습니다");
    showToast(msg, "ok");
    await loadAgyLive(true);
  }catch(e){
    showToast("처리 실패: " + e.message, "err");
  }
}

async function agySaveServerSettings(obj, toastMsg){
  try{
    await api("/api/agy/server_settings", obj);
    if(state && state.system && state.system.agy_live){
      if("live_tune_auto_min" in obj) state.system.agy_live.auto_interval_min = Number(obj.live_tune_auto_min || 0);
      if("live_tune_onroad_only" in obj) state.system.agy_live.onroad_only = String(obj.live_tune_onroad_only) === "1";
    }
    if(toastMsg) showToast(toastMsg, "ok");
    await loadAgyLive(true);
  }catch(e){
    showToast("AGY 서버 설정 실패: " + e.message, "err");
  }
}

function buildAgyProposalHtml(tp, inlineMode){
  const stMap = {proposed:"승인 대기", applied:"적용됨", rolled_back:"되돌림", rejected:"거절됨", failed:"실패"};
  const recsHtml = (tp.recommendations || []).map(r => {
    const sign = Number(r.delta) > 0 ? "+" : "";
    return `<div class="agy-tune-row">
      <div style="display:flex;justify-content:space-between;gap:8px;align-items:center">
        <strong style="font-size:12.5px">${escHtml(r.label || r.key)}</strong>
        <span style="font-size:11px;color:var(--muted);font-family:ui-monospace,monospace">${escHtml(r.group)}.${escHtml(r.key)}</span>
      </div>
      <div class="agy-tune-val">${r.current}${escHtml(r.unit || "")} → ${r.recommended}${escHtml(r.unit || "")} (${sign}${r.delta})</div>
      <div class="card-desc" style="margin-top:2px">${escHtml(r.reason || "")}</div>
    </div>`;
  }).join("");
  let btns = "";
  if(tp.status === "proposed" || tp.status === "rolled_back"){
    btns = `<div class="row-btns" style="margin-top:8px">
      <button class="btn ok" data-tp-act="apply" data-tp-id="${escHtml(tp.id)}">콤마4 즉시 적용 (1초 반영)</button>
      <button class="btn danger" data-tp-act="reject" data-tp-id="${escHtml(tp.id)}">거절</button>
    </div>`;
  }else if(tp.status === "applied"){
    btns = `<div class="row-btns" style="margin-top:8px">
      <button class="btn warn" data-tp-act="rollback" data-tp-id="${escHtml(tp.id)}">적용 전으로 되돌리기</button>
    </div>`;
  }
  return `<div class="agy-tune-card ${tp.status === "proposed" ? "pending" : ""}">
    <div style="display:flex;justify-content:space-between;gap:8px;align-items:center;flex-wrap:wrap">
      <strong style="font-size:13px">${tp.source === "auto" ? "[자동] " : ""}${escHtml(tp.summary || "AGY 주행튜닝 제안")}</strong>
      <span class="val-badge">${escHtml(stMap[tp.status] || tp.status)}</span>
    </div>
    ${recsHtml}
    ${btns}
    ${tp.apply_log && !inlineMode ? `<pre class="log-box" style="margin-top:8px;max-height:110px">${escHtml(tp.apply_log)}</pre>` : ""}
  </div>`;
}

function wireAgyProposalButtons(container){
  container.querySelectorAll("[data-tp-act]").forEach(btn => {
    btn.onclick = () => agyProposalAction(btn.getAttribute("data-tp-id"), btn.getAttribute("data-tp-act"));
  });
}

function fmtAgyAutoStatus(st){
  const s = String(st || "idle");
  const map = {
    idle: "대기",
    disabled: "비활성",
    manual_only: "수동 전용",
    busy: "분석 진행 중",
    comma_offline: "콤마4 오프라인",
    waiting_onroad: "주행 시작 대기",
    waiting_live_data: "주행 데이터 대기",
    no_new_drive_data: "신규 주행 대기",
    running: "분석 실행 중",
    dispatched: "자동 분석 요청됨",
    error: "일시 오류",
  };
  if(map[s]) return map[s];
  const m = s.match(/^collecting\((\d+)s\/(\d+)s\)$/);
  if(m) return `주행 수집 중 (${m[1]}초/${m[2]}초)`;
  return s;
}

function renderAgyLiveTab(root){
  const cfg = (state && state.system && state.system.agy_live) || {enabled:false, server_url:"", auto_interval_min:0, onroad_only:true};
  const ls = agyUi.liveStatus || {};
  const autoMin = ls.auto_min != null ? Number(ls.auto_min) : Number(cfg.auto_interval_min || 0);
  const onroadOnly = ls.onroad_only != null ? Boolean(ls.onroad_only) : Boolean(cfg.onroad_only);
  const curModel = ls.agy_model || "gemini-4-neon-xhigh";
  const modelLabelMap = {"gemini-4-neon-xhigh":"네온 최고성능", "gemini-4-neon-high":"네온 고속", "gemini-4-neon-medium":"네온 표준"};
  const props = agyUi.proposals || [];
  const pendingCnt = props.filter(p => p.status === "proposed").length || Number(ls.pending_proposals || 0);
  const grid = document.createElement("div");
  grid.className = "grid";

  // Compact top connection strip + 3-segment internal switcher
  const ctrlCard = document.createElement("div");
  ctrlCard.className = "card span-2 advisor-card";
  ctrlCard.innerHTML = `
    <div class="card-head">
      <div>
        <div class="card-title">🤖 실시간 AGY 튜닝 · 채팅</div>
        <div class="card-desc">
          <span style="display:inline-block;width:8px;height:8px;border-radius:50%;background:${agyUi.reachable ? "var(--ok)" : "var(--danger)"};margin-right:4px;vertical-align:middle;"></span>
          ${agyUi.reachable
            ? `연결됨 · ${escHtml(modelLabelMap[curModel] || curModel)} · ${ls.onroad ? "주행 중" : "주차 대기"}`
            : (agyUi.loading ? "AGY 서버 연결 확인 중..." : "AGY 서버 오프라인")}
          · <code>${escHtml(cfg.server_url || "-")}</code>
        </div>
      </div>
      <div class="row-btns" style="margin-top:0">
        ${agyUi.reachable ? `<button type="button" class="btn ok" id="btn-agy-quick-analyze" ${agyUi.busy ? "disabled" : ""} style="min-height:36px;padding:6px 11px;font-size:12.5px;">${agyUi.busy ? "분석 중..." : "지금 분석"}</button>` : ""}
        <button type="button" class="btn" id="btn-agy-ref" style="min-height:36px;padding:6px 10px;font-size:12.5px;">새로고침</button>
        <button type="button" class="btn danger" id="btn-agy-off" style="min-height:36px;padding:6px 10px;font-size:12px;">끄기</button>
      </div>
    </div>
    ${!agyUi.reachable && !agyUi.loading ? `<div class="banner warn" style="margin-top:10px">${escHtml(agyUi.error || "외부 AGY 서버에 연결할 수 없습니다. [장치 · 업데이트]에서 서버 주소를 확인해 주세요.")}</div>` : ""}
    ${agyUi.reachable ? `
      <div class="agy-seg-bar">
        <button type="button" class="agy-seg-btn ${agyUi.subTab === "chat" ? "active" : ""}" data-agy-sub="chat">💬 실시간 채팅</button>
        <button type="button" class="agy-seg-btn ${agyUi.subTab === "proposals" ? "active" : ""}" data-agy-sub="proposals">✨ 튜닝 제안${pendingCnt ? ` (${pendingCnt})` : (props.length ? ` (${props.length})` : "")}</button>
        <button type="button" class="agy-seg-btn ${agyUi.subTab === "config" ? "active" : ""}" data-agy-sub="config">⚙️ 분석 설정</button>
      </div>` : ""}`;
  ctrlCard.querySelector("#btn-agy-ref").onclick = () => loadAgyLive(false);
  ctrlCard.querySelector("#btn-agy-off").onclick = () => saveAgyConfig({enabled: false}, "실시간 AGY 옵션이 꺼졌습니다");
  const qAn = ctrlCard.querySelector("#btn-agy-quick-analyze");
  if(qAn) qAn.onclick = () => agyRunAnalyze(agyUi.tuneScope);
  ctrlCard.querySelectorAll("[data-agy-sub]").forEach(btn => {
    btn.onclick = () => {
      agyUi.subTab = btn.getAttribute("data-agy-sub") || "chat";
      renderBody();
    };
  });
  grid.appendChild(ctrlCard);

  if(agyUi.reachable){
    // SUB-TAB 1 (DEFAULT): Real-time Integrated Chat immediately at top!
    if(agyUi.subTab === "chat"){
      const chatCard = document.createElement("div");
      chatCard.className = "card span-2";
      const sess = agyUi.activeSession;
      const msgs = (sess && sess.messages) || [];
      const propMap = {};
      props.forEach(p => { propMap[p.id] = p; });
      const pendingBanner = pendingCnt > 0
        ? `<div class="banner" style="margin-top:8px;display:flex;justify-content:space-between;align-items:center;gap:8px;flex-wrap:wrap;">
            <span>✨ 승인 대기 중인 AGY 튜닝 제안 <strong>${pendingCnt}건</strong>이 있습니다 (적용 시 1초 반영)</span>
            <button type="button" class="btn primary" id="btn-agy-go-props" style="min-height:32px;padding:4px 10px;font-size:12px;">제안 확인 →</button>
          </div>`
        : "";
      chatCard.innerHTML = `<div class="card-head">
          <div>
            <div class="card-title">실시간 AGY 통합 채팅</div>
            <div class="card-desc">질문 · 에러 분석 · 실시간 주행튜닝 · 코드 수정안을 한 대화에서 바로 요청합니다.</div>
          </div>
          <div class="row-btns" style="margin-top:0">
            <button type="button" class="btn" id="btn-agy-new" style="min-height:36px;padding:6px 11px;font-size:12.5px;">+ 새 대화</button>
          </div>
        </div>
        ${pendingBanner}
        <div style="margin-top:8px">
          <select id="agy-sess-sel">${(agyUi.sessions || []).length ? agyUi.sessions.map(s => `<option value="${escHtml(s.id)}" ${s.id === agyUi.activeSessionId ? "selected" : ""}>${escHtml(s.title || s.id)} (${s.message_count || 0})</option>`).join("") : '<option value="">새 대화를 시작해 주세요</option>'}</select>
        </div>
        <div class="agy-chips">
          <button type="button" class="agy-chip accent" data-q="현재 실시간 주행 데이터를 보고 조향 안정성과 가감속 튜닝 권장안을 알려줘">실시간 주행 튜닝 추천</button>
          <button type="button" class="agy-chip" data-q="방금 코너 안쪽 쏠림이나 핸들 좌우 흔들림 원인을 분석하고 보수적 보정값을 제안해줘">코너 쏠림·흔들림 진단</button>
          <button type="button" class="agy-chip" data-q="정차 시 앞차 거리와 브레이크 저크를 부드럽게 다듬을 nTune 추천값을 알려줘">정차·가감속 부드럽게</button>
          <button type="button" class="agy-chip" data-q="현재 콤마4 상태와 에러 로그에 이상이 있는지 점검해줘">상태·에러 점검</button>
        </div>
        <div class="agy-chat-box" id="agy-chat-box">
          ${msgs.length ? msgs.map(m => {
            const tp = m.tuning_proposal_id ? propMap[m.tuning_proposal_id] : null;
            return `<div class="agy-msg ${m.role === "user" ? "user" : "assistant"}"><div>${m.role === "assistant" ? renderAgyMd(m.content) : escHtml(m.content)}</div>${tp ? buildAgyProposalHtml(tp, true) : ""}</div>`;
          }).join("") : '<div class="card-desc">실시간 주행 중 느낀 점·튜닝 요청·에러 진단을 입력하면 AGY가 현재 텔레메트리와 설정을 분석해 답변합니다.</div>'}
          ${agyUi.busy ? `<div class="agy-msg status">⏳ ${escHtml(agyUi.livePollStatus || "AGY 분석 중...")}</div>` : ""}
          ${agyUi.busy && agyUi.livePollText ? `<div class="agy-msg assistant">${renderAgyMd(agyUi.livePollText)}</div>` : ""}
        </div>
        <div class="agy-composer">
          <textarea id="agy-chat-input" rows="2" placeholder="예: 60km/h 커브에서 안쪽으로 조금 쏠려요. 보수적으로 튜닝 추천해줘">${escHtml(agyUi.chatDraft || "")}</textarea>
          ${agyUi.busy
            ? '<button type="button" class="btn danger" id="btn-agy-cancel" style="flex-shrink:0">중지</button>'
            : '<button type="button" class="btn primary" id="btn-agy-send" style="flex-shrink:0">전송</button>'}
        </div>`;
      wireAgyProposalButtons(chatCard);
      const goPropsBtn = chatCard.querySelector("#btn-agy-go-props");
      if(goPropsBtn) goPropsBtn.onclick = () => { agyUi.subTab = "proposals"; renderBody(); };
      chatCard.querySelector("#btn-agy-new").onclick = () => agyCreateSession();
      const sel = chatCard.querySelector("#agy-sess-sel");
      if(sel) sel.onchange = () => { if(sel.value) agySelectSession(sel.value); };
      chatCard.querySelectorAll("[data-q]").forEach(b => {
        b.onclick = () => agySendChat(b.getAttribute("data-q"));
      });
      const sendBtn = chatCard.querySelector("#btn-agy-send");
      if(sendBtn) sendBtn.onclick = () => agySendChat();
      const cancelBtn = chatCard.querySelector("#btn-agy-cancel");
      if(cancelBtn) cancelBtn.onclick = () => agyCancelChat();
      const inp = chatCard.querySelector("#agy-chat-input");
      if(inp){
        inp.oninput = () => { agyUi.chatDraft = inp.value; };
        inp.onkeydown = (ev) => {
          if(ev.key === "Enter" && !ev.shiftKey && !ev.isComposing && ev.keyCode !== 229){
            ev.preventDefault();
            agySendChat();
          }
        };
      }
      const cbox = chatCard.querySelector("#agy-chat-box");
      if(cbox) cbox.scrollTop = cbox.scrollHeight;
      grid.appendChild(chatCard);
    }

    // SUB-TAB 2: Tuning Proposals
    if(agyUi.subTab === "proposals"){
      const propCard = document.createElement("div");
      propCard.className = "card span-2";
      propCard.innerHTML = `<div class="card-head">
          <div>
            <div class="card-title">AGY 주행튜닝 권장안 (${props.length}건 · 대기 ${pendingCnt}건)</div>
            <div class="card-desc">AI가 주행 데이터를 분석해 제안한 안전 범위 보정값입니다. 승인 시 1초 내 핫-리로드되며 언제든 되돌릴 수 있습니다.</div>
          </div>
          <button type="button" class="btn ok" id="btn-agy-prop-analyze" ${agyUi.busy ? "disabled" : ""} style="min-height:36px;padding:6px 11px;font-size:12.5px;">${agyUi.busy ? "분석 중..." : "새 권장안 생성"}</button>
        </div>
        <div id="agy-prop-list">${props.length ? props.slice(0, 10).map(tp => buildAgyProposalHtml(tp, false)).join("") : '<div class="card-desc" style="margin-top:8px">아직 생성된 AGY 튜닝 권장안이 없습니다. 위 [새 권장안 생성]을 눌러 보세요.</div>'}</div>`;
      propCard.querySelector("#btn-agy-prop-analyze").onclick = () => agyRunAnalyze(agyUi.tuneScope);
      wireAgyProposalButtons(propCard);
      grid.appendChild(propCard);
    }

    // SUB-TAB 3: Model & Auto-Analysis Config
    if(agyUi.subTab === "config"){
      const cfgCard = document.createElement("div");
      cfgCard.className = "card span-2";
      cfgCard.innerHTML = `
        <div class="card-title">AGY 모델 · 자동 주행튜닝 분석 설정</div>
        <div class="stat-grid" style="margin-top:10px">
          <div class="stat-box">
            <div class="stat-k">차량 · 실시간 주행</div>
            <div class="stat-v">${ls.onroad ? "주행 중" : "주차 대기"} · ${ls.live_active ? (Math.round(ls.live_duration_s || 0) + "초 / " + Number(ls.live_distance_km || 0).toFixed(1) + "km") : "수집 대기"}</div>
            <div class="stat-sub">기기 내 어드바이저 준비도 ${(ls.advisor && ls.advisor.readiness_pct) || 0}%</div>
          </div>
          <div class="stat-box">
            <div class="stat-k">자동 주행튜닝 분석</div>
            <div class="stat-v">${autoMin ? (autoMin + "분 간격") : "수동 전용"}</div>
            <div class="stat-sub">상태: ${escHtml(fmtAgyAutoStatus(ls.last_auto_status))} · 적용은 항상 수동 승인</div>
          </div>
          <div class="stat-box">
            <div class="stat-k">승인 대기 튜닝 제안</div>
            <div class="stat-v">${pendingCnt}건</div>
            <div class="stat-sub">적용 후 1초 내 즉시 반영 · 언제든 되돌리기 가능</div>
          </div>
        </div>
        <div class="mini-lbl" style="margin-top:12px">AGY 응답 모델</div>
        <div class="choices" id="agy-model-choices"></div>
        <div class="mini-lbl" style="margin-top:12px">자동 주행튜닝 주기</div>
        <div class="choices" id="agy-auto-choices"></div>
        <div class="switch-row" style="margin-top:12px">
          <div>
            <div class="card-title" style="font-size:13.5px">주행 중(60초 이상)일 때만 자동 분석</div>
            <div class="card-desc">주차 상태나 중복 주행 구간에서는 불필요한 자동 AGY 호출을 막습니다.</div>
          </div>
          <button type="button" class="toggle ${onroadOnly ? "on" : ""}" id="agy-onroad-only-btn"></button>
        </div>
        <div class="row-btns" style="margin-top:12px">
          <button type="button" class="btn ${agyUi.tuneScope === "live" ? "primary" : ""}" id="btn-agy-scope-live">실시간 주행 기준</button>
          <button type="button" class="btn ${agyUi.tuneScope === "multi" ? "primary" : ""}" id="btn-agy-scope-multi">최근 누적 (5회)</button>
          <button type="button" class="btn ok" id="btn-agy-analyze" ${agyUi.busy ? "disabled" : ""}>${agyUi.busy ? "AGY 분석 진행 중..." : "지금 실시간 주행튜닝 분석"}</button>
        </div>`;
      const mBox = cfgCard.querySelector("#agy-model-choices");
      [["gemini-4-neon-xhigh","네온 최고성능"],["gemini-4-neon-high","네온 고속"],["gemini-4-neon-medium","네온 표준"]].forEach(([mv, ml]) => {
        const b = document.createElement("button");
        b.type = "button";
        b.className = "choice-btn" + (curModel === mv ? " active" : "");
        b.textContent = ml;
        b.onclick = () => agySaveServerSettings({agy_model: mv}, "AGY 모델 변경: " + ml);
        mBox.appendChild(b);
      });
      const aBox = cfgCard.querySelector("#agy-auto-choices");
      [[0,"수동만(기본)"],[3,"3분 자동"],[5,"5분 자동"],[10,"10분 자동"]].forEach(([av, al]) => {
        const b = document.createElement("button");
        b.type = "button";
        b.className = "choice-btn" + (autoMin === av ? " active" : "");
        b.textContent = al;
        b.onclick = () => agySaveServerSettings({live_tune_auto_min: String(av)}, av ? ("자동 주행튜닝 " + av + "분 설정됨") : "수동 요청 전용으로 변경됨");
        aBox.appendChild(b);
      });
      cfgCard.querySelector("#agy-onroad-only-btn").onclick = () => agySaveServerSettings(
        {live_tune_onroad_only: onroadOnly ? "0" : "1"},
        onroadOnly ? "주차 중에도 자동 분석 허용" : "주행 중 전용으로 설정됨"
      );
      cfgCard.querySelector("#btn-agy-scope-live").onclick = () => { agyUi.tuneScope = "live"; renderBody(); };
      cfgCard.querySelector("#btn-agy-scope-multi").onclick = () => { agyUi.tuneScope = "multi"; renderBody(); };
      cfgCard.querySelector("#btn-agy-analyze").onclick = () => agyRunAnalyze(agyUi.tuneScope);
      grid.appendChild(cfgCard);
    }
  }
  root.appendChild(grid);
}

function confirmRebootAction(){
  const d = (state && state.device) || {};
  const drivingWarn = d.onroad && (d.gear !== "P" || Number(d.v_kph || 0) >= 1.0 || d.engaged);
  const msg = drivingWarn
    ? "⚠️ 현재 주행 중(기어 " + (d.gear || "주행") + ", " + (d.v_kph || 0) + " km/h)입니다!\n지금 재부팅하면 오픈파일럿 제어가 즉시 해제됩니다.\n정말 지금 콤마4를 재부팅할까요?"
    : "지금 콤마4를 재부팅할까요?";
  return runAction("reboot", msg);
}

function renderDeviceTab(root){
  const d = state.device || {};
  const onroad = Boolean(d.onroad);
  const sys = state.system || {};
  const g = sys.git || {};
  const guWrap = sys.git_updater || {};
  const guCfg = guWrap.config || {auto_pull: true, auto_reboot_park: true, check_interval_s: 120};
  const guSt = guWrap.status || {};
  const cal = sys.calibration || {};
  const st = sys.storage || {};
  const grid = document.createElement("div");
  grid.className = "grid";

  const curBusy = gitBusy || Boolean(guSt.busy);
  const behindCnt = Math.max(Number(gitBehind || 0), Number(guSt.behind || 0));
  const gearLabel = !onroad ? "오프로드 (시동 OFF)"
    : (d.gear === "P" ? (Number(d.v_kph || 0) < 1.0 ? "기어 P (정차)" : "기어 P (" + d.v_kph + " km/h)")
    : ("기어 " + (d.gear || "-") + " · " + (d.v_kph || 0) + " km/h" + (d.engaged ? " · 제어중" : "")));
  const netLabel = guSt.online ? "인터넷 온라인" : "오프라인 / 확인 대기";
  const lastChkTxt = guSt.last_check_ts ? new Date(guSt.last_check_ts * 1000).toLocaleTimeString() : "-";

  const infoCard = document.createElement("div");
  infoCard.className = "card span-2";
  infoCard.innerHTML = `
    <div class="card-title">콤마4 시스템 상태</div>
    <div class="stat-grid">
      <div class="stat-box">
        <div class="stat-k">현재 코드 버전 (Git)</div>
        <div class="stat-v">${escHtml(g.branch || "-")} · ${escHtml(g.commit || "-")}</div>
        <div class="stat-sub">${escHtml((g.date || "") + " " + (g.subject || ""))}</div>
      </div>
      <div class="stat-box">
        <div class="stat-k">네트워크 · 차량 기어</div>
        <div class="stat-v">${escHtml(netLabel)} · ${escHtml(gearLabel)}</div>
        <div class="stat-sub">최근 자동확인: ${escHtml(lastChkTxt)}${guSt.boot_commit && guSt.pending_reboot ? " · 실행중 " + escHtml(guSt.boot_commit) : ""}</div>
      </div>
      <div class="stat-box">
        <div class="stat-k">내부 저장소 (/data) · 보정</div>
        <div class="stat-v">여유 ${st.free_gb || 0} GB (${st.free_pct || 0}%) · 사용 ${st.used_pct || 0}%</div>
        <div class="stat-sub">${escHtml(cal.summary || (cal.calibrated ? "보정 완료" : "미보정 / 진행중"))}</div>
      </div>
    </div>`;
  grid.appendChild(infoCard);

  const hl = sys.health || {};
  const mem = hl.mem || {};
  const cores = hl.cores || {};
  const corePairs = Object.entries(cores).map(([k, v]) => k + ":" + v).join(" · ") || "-";
  const tempVal = Number(hl.cpu_temp_c || 0);
  const tempCol = tempVal >= 78 ? "var(--danger)" : (tempVal >= 68 ? "var(--warn)" : "var(--ok)");
  const healthCard = document.createElement("div");
  healthCard.className = "card span-2";
  const bd = diskBreakdown || {total_gb: st.total_gb || 0, used_gb: st.used_gb || 0, free_gb: st.free_gb || 0, used_pct: st.used_pct || 0, free_pct: st.free_pct || 0, items: []};
  const segColors = ["#3b82f6", "#8b5cf6", "#f59e0b", "#10b981", "#ec4899", "#06b6d4", "#f97316", "#64748b"];
  const barHtml = (bd.items && bd.items.length)
    ? `<div class="disk-bar">${bd.items.map((it, i) => `<div class="disk-seg" style="width:${Math.max(1, Number(it.pct_of_total || 0))}%;background:${segColors[i % segColors.length]}" title="${escHtml(it.label)}: ${it.gb >= 1 ? it.gb + 'GB' : it.mb + 'MB'}"></div>`).join("")}</div>`
    : `<div class="disk-bar"><div class="disk-seg" style="width:${Number(bd.used_pct || 0)}%;background:${Number(bd.free_pct || 100) < 20 ? "var(--warn)" : "var(--accent)"}"></div></div>`;
  const rowsHtml = (bd.items && bd.items.length)
    ? `<div class="disk-rows">${bd.items.map((it, i) => `<div class="disk-row">
        <div style="display:flex;align-items:center;gap:8px;min-width:0;flex:1">
          <span class="disk-dot" style="background:${segColors[i % segColors.length]}"></span>
          <div style="min-width:0">
            <div style="font-weight:700;color:var(--text)">${escHtml(it.label)}${it.cleanable ? ' <span style="font-size:10.5px;color:var(--ok);font-weight:800">[정리가능]</span>' : ""}</div>
            <div style="font-size:11px;color:var(--muted)">${it.count}개 · ${escHtml(it.note || "")}</div>
          </div>
        </div>
        <div style="font-weight:800;font-variant-numeric:tabular-nums;white-space:nowrap">${it.gb >= 1 ? it.gb.toFixed(2) + " GB" : it.mb.toFixed(1) + " MB"}</div>
      </div>`).join("")}</div>`
    : `<div class="card-desc">상세 용량 분석을 불러오는 중입니다...</div>`;

  healthCard.innerHTML = `
    <div class="card-head">
      <div>
        <div class="card-title">저장소 (/data) 분석 · 발열 · 코어 격리</div>
        <div class="card-desc">여유 <strong style="color:${Number(bd.free_pct || 100) < 20 ? "var(--warn)" : "var(--ok)"}">${bd.free_gb || 0} GB (${bd.free_pct || 0}%)</strong> · 사용 ${bd.used_gb || 0} / ${bd.total_gb || 0} GB</div>
      </div>
      <button type="button" class="btn" id="btn-disk-refresh" style="min-height:34px;padding:4px 10px;font-size:12px">재분석</button>
    </div>
    ${barHtml}
    ${rowsHtml}
    <div style="display:flex;gap:8px;align-items:center;flex-wrap:wrap;margin-top:12px;padding-top:10px;border-top:1px dashed var(--border)">
      <label style="font-size:12px;font-weight:700;color:var(--text-sub);display:flex;align-items:center;gap:6px">유지 세그먼트
        <select id="disk-keep-sel" style="width:auto;min-height:36px;padding:4px 10px;font-size:13px">
          <option value="20" ${diskKeepSegments === 20 ? "selected" : ""}>최근 20개</option>
          <option value="40" ${diskKeepSegments === 40 ? "selected" : ""}>최근 40개</option>
          <option value="80" ${diskKeepSegments === 80 ? "selected" : ""}>최근 80개</option>
        </select>
      </label>
    </div>
    <div class="row-btns">
      <button type="button" class="btn" id="btn-clean-logs" ${curBusy ? "disabled" : ""}>🧹 캐시·로그 정리</button>
      <button type="button" class="btn warn" id="btn-clean-routes" ${(onroad || curBusy) ? "disabled" : ""}>🎬 주행영상 정리</button>
      <button type="button" class="btn primary" id="btn-clean-all" ${(onroad || curBusy) ? "disabled" : ""}>⚡ 원클릭 전체 정리</button>
    </div>
    <div class="stat-grid" style="margin-top:12px">
      <div class="stat-box">
        <div class="stat-k">CPU 온도 · 시스템 부하</div>
        <div class="stat-v" style="color:${tempCol}">${tempVal > 0 ? tempVal + "°C" : "-"} · Load ${hl.load_1m ?? "-"}</div>
        <div class="stat-sub">메모리 ${mem.used_mb || 0} / ${mem.total_mb || 0} MB (${mem.used_pct || 0}%) · 활성 코어 ${escHtml(hl.online_cpus || "-")}</div>
      </div>
      <div class="stat-box">
        <div class="stat-k">프로세스 CPU 코어 격리 · 개발자 옵션</div>
        <div class="stat-v" style="font-size:13px">${escHtml(corePairs)}</div>
        <div class="stat-sub" style="display:flex;justify-content:space-between;align-items:center;gap:6px;margin-top:6px">
          <span>pandad(3) · HUD/웹(0–2)</span>
          <button type="button" class="link-btn" id="btn-dev-keys-mobile">개발자 키: ${showDevKeys ? "ON" : "OFF"}</button>
        </div>
      </div>
    </div>`;
  healthCard.querySelector("#btn-disk-refresh").onclick = () => loadDiskBreakdown(true);
  healthCard.querySelector("#disk-keep-sel").onchange = (e) => { diskKeepSegments = Number(e.target.value || 40); };
  healthCard.querySelector("#btn-clean-logs").onclick = () => runDiskAction("cleanup_caches", "빌드 캐시(scons_cache), 구버전 백업, 오래된 에러·임시 로그를 정리할까요? (주행 중에도 안전)");
  healthCard.querySelector("#btn-clean-routes").onclick = () => runDiskAction("cleanup_old_routes", `최근 주행 세그먼트 ${diskKeepSegments}개를 제외하고 오래된 주행 영상(realdata)을 삭제할까요?`, {keep_segments: diskKeepSegments});
  healthCard.querySelector("#btn-clean-all").onclick = () => runDiskAction("cleanup_all", `캐시·오래된 로그 + 최근 ${diskKeepSegments}개를 제외한 주행 영상을 한 번에 정리할까요?`, {keep_segments: diskKeepSegments});
  healthCard.querySelector("#btn-dev-keys-mobile").onclick = () => { toggleDevKeys(); renderBody(); };
  grid.appendChild(healthCard);

  if(onroad){
    const b = document.createElement("div");
    b.className = "banner warn span-2";
    b.textContent = "주행 중(Onroad)에도 Git 확인 · Git Pull · 선택 재부팅을 직접 실행할 수 있습니다. (자동 재부팅은 기어 P단 5초 정차 시에만 작동 · 캘리브레이션 리셋/전원 끄기는 오프로드 전용)";
    grid.appendChild(b);
  }

  const gitCard = document.createElement("div");
  gitCard.className = "card span-2";
  let pendingBannerHtml = "";
  if(guSt.pending_reboot){
    const remain = Math.max(0, Math.ceil(Number(guSt.park_hold_target_s || 5) - Number(guSt.park_hold_s || 0)));
    const pMsg = guSt.reboot_requested
      ? "재부팅이 요청되었습니다. 잠시 후 콤마4가 재시작됩니다."
      : (guSt.auto_reboot_armed
        ? (Number(guSt.park_hold_s || 0) > 0
          ? ("기어 P단 정차 감지 — 자동 재부팅까지 약 " + remain + "초 남음")
          : "새 코드가 반영되었습니다 (" + (guSt.boot_commit || "-") + " → " + (guSt.head_commit || g.commit || "-") + "). 기어 P단 5초 정차 시 자동 재부팅되며, 원할 때 직접 재부팅하거나 보류할 수 있습니다.")
        : ("새 코드가 반영되었습니다 (" + (guSt.boot_commit || "-") + " → " + (guSt.head_commit || g.commit || "-") + "). 자동 재부팅 보류 상태 — 원할 때 아래 [재부팅으로 적용]을 눌러주세요."));
    pendingBannerHtml = `<div class="banner warn" style="margin-top:10px;display:flex;justify-content:space-between;align-items:center;gap:10px;flex-wrap:wrap">
      <span>${escHtml(pMsg)}</span>
      <div style="display:flex;gap:8px;flex-wrap:wrap">
        <button class="btn ok" id="btn-pending-reboot" ${curBusy ? "disabled" : ""}>지금 재부팅</button>
        <button class="btn" id="btn-pending-arm">${guSt.auto_reboot_armed ? "자동 재부팅 보류" : "P단 자동 재부팅 켜기"}</button>
      </div>
    </div>`;
  }
  const mergedLog = gitLog || guSt.last_output || guSt.last_error || guSt.last_message || "";
  gitCard.innerHTML = `
    <div class="card-head">
      <div>
        <div class="card-title">소프트웨어 업데이트 (자동 · 수동 Git Pull)</div>
        <div class="card-desc">브랜치 <b>${escHtml(g.branch || "-")}</b> · ${behindCnt > 0 ? "업데이트 " + behindCnt + "건 대기 중" : (guSt.pending_reboot ? "업데이트 반영 완료 (재부팅 대기)" : "최신 상태")}</div>
      </div>
    </div>
    <div style="display:flex;flex-direction:column;gap:12px;margin-top:12px;padding:12px;border-radius:12px;background:var(--surface2);border:1px solid var(--border)">
      <div class="switch-row">
        <div>
          <div class="card-title" style="font-size:14px">인터넷 연결 시 자동 Git Pull</div>
          <div class="card-desc">Wi-Fi/핫스팟 인터넷이 연결되면 자동으로 최신 커밋을 확인해 내려받습니다 (주기 ${guCfg.check_interval_s || 120}초)</div>
        </div>
        <button class="toggle ${guCfg.auto_pull ? "on" : ""}" id="git-auto-pull-btn" aria-label="자동 Git Pull"></button>
      </div>
      <div class="switch-row">
        <div>
          <div class="card-title" style="font-size:14px">기어 P단 정차 시 자동 재부팅</div>
          <div class="card-desc">업데이트가 반영된 상태에서 기어 P단·정차·비활성 5초 유지 시에만 자동 재부팅 (주행 중 D/R/N단에서는 절대 자동 재부팅 안 함)</div>
        </div>
        <button class="toggle ${guCfg.auto_reboot_park ? "on" : ""}" id="git-auto-reb-btn" aria-label="P단 자동 재부팅"></button>
      </div>
    </div>
    ${pendingBannerHtml}
    <div class="row-btns">
      <button class="btn" id="btn-git-chk" ${curBusy ? "disabled" : ""}>원격 업데이트 확인</button>
      <button class="btn primary" id="btn-git-pull" ${curBusy ? "disabled" : ""}>${curBusy ? "실행 중..." : "Git Pull 실행"}</button>
      <button class="btn ok" id="btn-git-reboot" ${curBusy ? "disabled" : ""}>재부팅으로 적용</button>
    </div>
    ${mergedLog ? '<pre class="log-box" id="git-log"></pre>' : ""}`;
  gitCard.querySelector("#git-auto-pull-btn").onclick = () => saveGitUpdater({auto_pull: !guCfg.auto_pull}, !guCfg.auto_pull ? "인터넷 자동 Git Pull 켜짐" : "자동 Git Pull 꺼짐");
  gitCard.querySelector("#git-auto-reb-btn").onclick = () => saveGitUpdater({auto_reboot_park: !guCfg.auto_reboot_park}, !guCfg.auto_reboot_park ? "기어 P단 자동 재부팅 켜짐" : "자동 재부팅 꺼짐 (수동 선택)");
  if(guSt.pending_reboot){
    gitCard.querySelector("#btn-pending-reboot").onclick = () => confirmRebootAction();
    gitCard.querySelector("#btn-pending-arm").onclick = () => saveGitUpdater(
      {auto_reboot_armed: !guSt.auto_reboot_armed},
      guSt.auto_reboot_armed ? "자동 재부팅을 보류했습니다 (원할 때 직접 재부팅)" : "P단 정차 시 자동 재부팅이 다시 예약되었습니다"
    );
  }
  gitCard.querySelector("#btn-git-chk").onclick = () => runAction("git_check");
  gitCard.querySelector("#btn-git-pull").onclick = () => runAction(
    "git_pull",
    onroad
      ? "주행 중에도 디스크에 최신 코드를 미리 받아옵니다(현재 주행 제어는 유지). Git Pull을 실행할까요?"
      : "원격 저장소에서 최신 코드를 받아올까요? (git pull --ff-only)"
  );
  gitCard.querySelector("#btn-git-reboot").onclick = () => confirmRebootAction();
  if(mergedLog) gitCard.querySelector("#git-log").textContent = mergedLog;
  grid.appendChild(gitCard);

  const agyCfg = sys.agy_live || {enabled: false, server_url: "http://100.93.116.4:8800", auto_interval_min: 0, onroad_only: true};
  const agyCard = document.createElement("div");
  agyCard.className = "card span-2";
  agyCard.innerHTML = `
    <div class="switch-row">
      <div>
        <div class="card-title">실시간 AGY 채팅 · 주행튜닝 분석 (별도 옵션)</div>
        <div class="card-desc">기본 꺼짐 · 켜면 외부 AGY 서버와 연동해 <b>AGY 튜닝·채팅</b> 탭이 열리며, 실시간 주행 분석·원클릭 튜닝 적용/되돌리기를 사용할 수 있습니다. (꺼짐 시 백그라운드 통신·CPU 부하 0%)</div>
      </div>
      <button class="toggle ${agyCfg.enabled ? "on" : ""}" id="agy-opt-toggle" aria-label="실시간 AGY 옵션"></button>
    </div>
    <div style="display:flex;flex-direction:column;gap:10px;margin-top:12px;padding:12px;border-radius:12px;background:var(--surface2);border:1px solid var(--border)">
      <div>
        <div class="mini-lbl" style="margin-top:0">외부 AGY 서버 주소 (테일스케일 / 내부망)</div>
        <div style="display:flex;gap:8px;margin-top:6px">
          <input type="text" id="agy-url-input" value="${escHtml(agyCfg.server_url || "http://100.93.116.4:8800")}" placeholder="http://100.93.116.4:8800">
          <button class="btn primary" id="agy-url-save" style="flex-shrink:0">저장</button>
        </div>
      </div>
      <div>
        <div class="mini-lbl" style="margin-top:4px">주기적 자동 주행튜닝 분석 (선택 · 적용은 항상 수동 승인)</div>
        <div class="choices" id="agy-dev-auto-choices" style="margin-top:6px"></div>
      </div>
      <div class="switch-row">
        <div>
          <div class="card-title" style="font-size:13.5px">주행 중일 때만 자동 분석</div>
          <div class="card-desc">주차 중에는 자동 AGY 호출을 하지 않습니다.</div>
        </div>
        <button class="toggle ${agyCfg.onroad_only !== false ? "on" : ""}" id="agy-dev-onroad-btn"></button>
      </div>
      ${agyCfg.enabled ? '<div class="row-btns" style="margin-top:2px"><button class="btn primary" id="agy-open-tab-btn">AGY 튜닝·채팅 탭 열기</button></div>' : ""}
    </div>`;
  agyCard.querySelector("#agy-opt-toggle").onclick = () => saveAgyConfig(
    {enabled: !agyCfg.enabled},
    !agyCfg.enabled ? "실시간 AGY 옵션 켜짐 (AGY 튜닝·채팅 탭 활성화)" : "실시간 AGY 옵션 꺼짐"
  );
  agyCard.querySelector("#agy-url-save").onclick = () => {
    const val = (agyCard.querySelector("#agy-url-input").value || "").trim();
    saveAgyConfig({server_url: val}, "AGY 서버 주소 저장됨");
  };
  const daBox = agyCard.querySelector("#agy-dev-auto-choices");
  [[0,"수동만(기본)"],[3,"3분"],[5,"5분"],[10,"10분"]].forEach(([iv, il]) => {
    const b = document.createElement("button");
    b.type = "button";
    b.className = "choice-btn" + (Number(agyCfg.auto_interval_min || 0) === iv ? " active" : "");
    b.textContent = il;
    b.onclick = () => saveAgyConfig({auto_interval_min: iv}, iv ? ("자동 주행튜닝 " + iv + "분으로 설정됨") : "수동 요청 전용으로 변경됨");
    daBox.appendChild(b);
  });
  agyCard.querySelector("#agy-dev-onroad-btn").onclick = () => saveAgyConfig(
    {onroad_only: !(agyCfg.onroad_only !== false)},
    (agyCfg.onroad_only !== false) ? "주차 중에도 자동 분석 허용" : "주행 중 전용으로 설정됨"
  );
  const openBtn = agyCard.querySelector("#agy-open-tab-btn");
  if(openBtn){
    openBtn.onclick = () => navigateToTab("agy_live");
  }
  grid.appendChild(agyCard);

  const maintCard = document.createElement("div");
  maintCard.className = "card span-2";
  maintCard.innerHTML = `
    <div class="card-title">장치 유지보수 및 전원 제어</div>
    <div class="card-desc">재부팅은 원할 때 직접 실행할 수 있으며, 캘리브레이션 리셋과 전원 종료는 안전을 위해 시동 OFF(오프로드)에서만 실행됩니다.</div>
    <div class="row-btns">
      <button class="btn warn" id="btn-cal-reset" ${(onroad || curBusy) ? "disabled" : ""}>캘리브레이션 리셋</button>
      <button class="btn ${onroad ? "warn" : ""}" id="btn-reboot" ${curBusy ? "disabled" : ""}>${onroad ? "콤마4 재부팅 (주행중 주의)" : "콤마4 재부팅"}</button>
      <button class="btn danger" id="btn-poweroff" ${(onroad || curBusy) ? "disabled" : ""}>콤마4 전원 끄기</button>
    </div>`;
  maintCard.querySelector("#btn-cal-reset").onclick = () => runAction("reset_calibration", "학습된 캘리브레이션(카메라 각도, 조향지연, 토크학습)을 모두 초기화할까요?");
  maintCard.querySelector("#btn-reboot").onclick = () => confirmRebootAction();
  maintCard.querySelector("#btn-poweroff").onclick = () => runAction("poweroff", "콤마4 전원을 끌까요? 다시 켜려면 전원을 재인가해야 합니다.");
  grid.appendChild(maintCard);

  const ldev = document.createElement("div");
  ldev.className = "sec-label span-2";
  ldev.textContent = "장치 · 녹화 · 단위 설정";
  grid.appendChild(ldev);

  state.params_schema.filter(p => p.section === "device").forEach(spec => {
    grid.appendChild(makeParamCard(spec, Boolean(spec.requires_reboot && onroad)));
  });

  root.appendChild(grid);
}

function renderReportTab(root){
  const grid = document.createElement("div");
  grid.className = "grid";

  const liveActive = Boolean(reportData && reportData.live_active && reportData.live);
  const summaries = (reportData && reportData.summaries) || [];
  grid.appendChild(buildAdvisorReportCard(liveActive));

  const topCard = document.createElement("div");
  topCard.className = "card span-2";
  topCard.innerHTML = `
    <div class="card-head">
      <div>
        <div class="card-title">초경량 주행 요약 (AI 튜닝 리포트)</div>
        <div class="card-desc">시동을 끄면(Offroad 전환 시) 3~8 KB 요약 JSON으로 자동 저장되며, 최근 20회 주행만 유지됩니다.</div>
      </div>
      <div class="row-btns" style="margin-top:0">
        ${liveActive ? '<button class="btn primary" id="btn-rep-live">실시간 보기</button><button class="btn ok" id="btn-rep-snap">지금 스냅샷 저장</button>' : ""}
        <button class="btn" id="btn-rep-reload">${reportLoading ? "불러오는 중..." : "목록 새로고침"}</button>
      </div>
    </div>`;
  topCard.querySelector("#btn-rep-reload").onclick = () => loadReports();
  if(liveActive){
    topCard.querySelector("#btn-rep-live").onclick = () => selectReport("__live__");
    topCard.querySelector("#btn-rep-snap").onclick = () => takeSnapshot();
  }
  grid.appendChild(topCard);

  const listCard = document.createElement("div");
  listCard.className = "card span-2";
  listCard.innerHTML = `<div class="card-head"><div class="card-title">저장된 주행 기록 (${summaries.length}/20)</div></div><div class="trip-list" id="trip-list"></div>`;
  const listEl = listCard.querySelector("#trip-list");
  if(!summaries.length && !liveActive){
    listEl.innerHTML = '<div class="banner">아직 저장된 주행 요약이 없습니다. 15초 이상 주행 후 시동을 끄면 자동으로 생성됩니다.</div>';
  }else{
    if(liveActive && reportData.live){
      const lm = reportData.live.meta || {};
      const row = document.createElement("div");
      row.className = "trip-row" + (selectedReportName === "__live__" ? " active" : "");
      row.innerHTML = `<div class="trip-main">
        <div class="trip-title">[실시간 기록 중] ${escHtml(lm.car || "차량 확인 중")}</div>
        <div class="trip-sub">${escHtml(fmtDur(lm.duration_s))} · ${Number(lm.distance_km || 0).toFixed(2)} km · 인게이지 ${Math.round((lm.engaged_ratio || 0) * 100)}%</div>
      </div>`;
      row.onclick = () => selectReport("__live__");
      listEl.appendChild(row);
    }
    summaries.forEach(item => {
      const row = document.createElement("div");
      row.className = "trip-row" + (selectedReportName === item.name ? " active" : "");
      const kb = ((item.size_bytes || 0) / 1024).toFixed(1);
      row.innerHTML = `<div class="trip-main">
        <div class="trip-title">${escHtml((item.started_at || item.name).replace("T", " "))} · ${escHtml(item.car || "미지정")}</div>
        <div class="trip-sub">${escHtml(fmtDur(item.duration_s))} · ${Number(item.distance_km || 0).toFixed(2)} km · 인게이지 ${Math.round((item.engaged_ratio || 0) * 100)}% · 정차 ${item.stops || 0}회 · 오류 ${item.faults || 0}건 (${kb} KB)</div>
      </div>
      <button class="btn danger" style="min-height:34px;padding:4px 10px;font-size:12px;">삭제</button>`;
      row.querySelector(".trip-main").onclick = () => selectReport(item.name);
      row.querySelector("button").onclick = (ev) => { ev.stopPropagation(); deleteReport(item.name); };
      listEl.appendChild(row);
    });
  }
  grid.appendChild(listCard);

  if(selectedReport){
    const rep = selectedReport;
    const m = rep.meta || {};
    const lat = rep.lateral || {};
    const lon = rep.longitudinal || {};
    const stopsInfo = lon.stops || {};
    const hw = rep.hardware || {};
    const diags = rep.diagnostics || [];

    const kpiCard = document.createElement("div");
    kpiCard.className = "card span-2";
    kpiCard.innerHTML = `<div class="card-head">
        <div>
          <div class="card-title">${rep.live ? "실시간 주행 요약" : "선택된 주행 요약"} (${escHtml(rep.id || "")})</div>
          <div class="card-desc">${escHtml(rep.started_at || "")} · ${escHtml(m.car || "-")} · Git ${escHtml(m.git_commit || "-")} · 제어 ${escHtml(m.lat_mode || "-")}</div>
        </div>
      </div>
      <div class="kpi-grid">
        <div class="stat-box"><div class="stat-k">주행 시간 / 거리</div><div class="stat-v">${escHtml(fmtDur(m.duration_s))} · ${Number(m.distance_km || 0).toFixed(2)} km</div><div class="stat-sub">최고속도 ${Number(m.max_speed_kph || 0).toFixed(0)} km/h</div></div>
        <div class="stat-box"><div class="stat-k">인게이지 비율</div><div class="stat-v">${Math.round((m.engaged_ratio || 0) * 100)}%</div><div class="stat-sub">조향 ${Math.round((m.lat_active_ratio || 0) * 100)}% · 가감속 ${Math.round((m.long_active_ratio || 0) * 100)}%</div></div>
        <div class="stat-box"><div class="stat-k">정차 횟수 / 거리</div><div class="stat-v">${stopsInfo.auto_count != null ? ("자동 " + stopsInfo.auto_count + " · 브레이크 " + (stopsInfo.driver_brake_stops || 0)) : ((stopsInfo.count || 0) + "회 (선행차 " + (stopsInfo.lead_stops || 0) + "회)")}</div><div class="stat-sub">자동정차 거리 ${stopsInfo.auto_avg_stop_dist_m != null ? stopsInfo.auto_avg_stop_dist_m + " m" : (stopsInfo.avg_stop_dist_m != null ? stopsInfo.avg_stop_dist_m + " m" : "-")} · 최대저크 ${stopsInfo.auto_max_pre_stop_jerk != null ? stopsInfo.auto_max_pre_stop_jerk : (stopsInfo.max_pre_stop_jerk || 0)}</div></div>
        <div class="stat-box"><div class="stat-k">운전자 개입</div><div class="stat-v">핸들 ${lat.steer_meaningful_overrides != null ? (lat.steer_meaningful_overrides + "/" + (lat.driver_steer_overrides || 0)) : (lat.driver_steer_overrides || 0)} · 브레이크 ${lon.driver_brake_interventions || 0}</div><div class="stat-sub">가속페달 개입 ${lon.driver_gas_interventions || 0}회${lat.steer_meaningful_overrides != null ? " (핸들=실교정/전체)" : ""}</div></div>
        <div class="stat-box"><div class="stat-k">경고 · 조향 오류</div><div class="stat-v">${m.fault_count || 0}건</div><div class="stat-sub">일시 ${(lat.steer_fault_temp || 0)} · 영구 ${(lat.steer_fault_perm || 0)}</div></div>
        <div class="stat-box"><div class="stat-k">하드웨어 상태</div><div class="stat-v">최고 ${hw.max_temp_c || 0}°C</div><div class="stat-sub">평균 CPU ${hw.avg_cpu_pct || 0}% · 메모리 ${hw.max_mem_pct || 0}%</div></div>
      </div>`;
    grid.appendChild(kpiCard);

    const diagCard = document.createElement("div");
    diagCard.className = "card span-2";
    diagCard.innerHTML = `<div class="card-title">자동 진단 힌트</div><div class="diag-list">${
      diags.length
        ? diags.map(d => {
            const isOk = /양호|유지 권장|정상/.test(String(d));
            return '<div class="' + (isOk ? "diag-ok" : "diag-item") + '">' + escHtml(d) + "</div>";
          }).join("")
        : '<div class="diag-ok">특이 진동·편향·급감속 이상 징후가 감지되지 않았습니다.</div>'
    }</div>`;
    grid.appendChild(diagCard);

    const battRep = rep.battery || null;
    if(battRep && (battRep.end_soc_pct != null || battRep.start_soc_pct != null)){
      const battRepCard = document.createElement("div");
      battRepCard.className = "card span-2";
      battRepCard.innerHTML = `<div class="card-title">EV4 배터리 주행 요약</div>
        <div class="kpi-grid">
          <div class="stat-box"><div class="stat-k">SOC 변화</div><div class="stat-v">${battRep.start_soc_pct != null ? battRep.start_soc_pct + "% → " : ""}${battRep.end_soc_pct != null ? battRep.end_soc_pct + "%" : "-"}</div><div class="stat-sub">사용 ${battRep.used_soc_pct != null ? battRep.used_soc_pct + "%" : "-"} · 잔여 ${battRep.end_dte_km != null ? battRep.end_dte_km + " km" : "-"}</div></div>
          <div class="stat-box"><div class="stat-k">배터리 온도 / 셀 편차</div><div class="stat-v">${battRep.temp_min_c != null ? battRep.temp_min_c + "~" + battRep.temp_max_c + "°C" : "-"}</div><div class="stat-sub">최대 셀 편차 ${battRep.max_cell_diff_mv != null ? battRep.max_cell_diff_mv + " mV" : "-"} · 12V 최저 ${battRep.aux_12v_min != null ? battRep.aux_12v_min + " V" : "-"}</div></div>
          <div class="stat-box"><div class="stat-k">피크 전력</div><div class="stat-v">방전 ${battRep.peak_discharge_kw != null ? "+" + battRep.peak_discharge_kw + " kW" : "-"}</div><div class="stat-sub">최대 회생 ${battRep.peak_regen_kw != null ? "-" + battRep.peak_regen_kw + " kW" : "-"}</div></div>
        </div>`;
      grid.appendChild(battRepCard);
    }

    const bands = lat.bands || {};
    const bandDefs = [
      ["low_0_30", "저속 (0~30 km/h)"],
      ["mid_30_60", "중속 (30~60 km/h)"],
      ["high_60_plus", "고속 (60+ km/h)"],
    ];
    const latCard = document.createElement("div");
    latCard.className = "card span-2";
    latCard.innerHTML = `<div class="card-title">속도대별 조향 · 횡방향 성능</div>
      <div class="card-desc">직진 편향: ${lat.straight_bias_deg || 0}° · 학습 조향비: ${lat.live_steer_ratio != null ? lat.live_steer_ratio : "-"} · 최대토크: ${lat.max_torque_output_can || 0}</div>
      <div class="tbl-wrap"><table class="tbl"><thead><tr><th>구간</th><th>시간</th><th>각도오차 RMS</th><th>편향</th><th>진동/분</th><th>포화율</th></tr></thead><tbody>${
        bandDefs.map(([k, lbl]) => {
          const b = bands[k] || {};
          return "<tr><td>" + lbl + "</td><td>" + (b.time_s || 0) + "s</td><td>" + (b.angle_err_rms_deg || 0) + "°</td><td>" + (b.angle_err_mean_deg || 0) + "°</td><td>" + (b.osc_per_min || 0) + "</td><td>" + (b.saturated_pct || 0) + "%</td></tr>";
        }).join("")
      }</tbody></table></div>`;
    grid.appendChild(latCard);

    const lonCard = document.createElement("div");
    lonCard.className = "card span-2";
    lonCard.innerHTML = `<div class="card-title">종방향 · 커브 · 정차 상세</div>
      <div class="tbl-wrap"><table class="tbl"><tbody>
        <tr><td>가감속 추종 오차 (RMS)</td><td>${lon.accel_err_rms || 0} m/s² (최대가속 ${lon.max_accel_ms2 || 0} / 최대감속 ${lon.max_decel_ms2 || 0})</td></tr>
        <tr><td>급감속 / 저크 스파이크</td><td>급감속 ${lon.hard_brake_count || 0}회 · 저크 ${lon.jerk_spike_count || 0}회 (최대 ${lon.max_abs_jerk_ms3 || 0} m/s³)</td></tr>
        <tr><td>선행차 레이더 매칭률</td><td>${Math.round((lon.lead_radar_ratio || 0) * 100)}% (평균 차간시간 ${lon.lead_time_gap_avg_s != null ? lon.lead_time_gap_avg_s + " s" : "-"} · ${lon.lead_distance_bars_last != null ? lon.lead_distance_bars_last + "단" : "-"})</td></tr>
        <tr><td>커브 / 카메라 감속 시간</td><td>커브 ${lon.curve_limit_active_s || 0}s${lon.curve_min_target_kph != null ? " (최저 " + lon.curve_min_target_kph + " km/h)" : ""} · 카메라 ${lon.navi_cam_limit_s || 0}s</td></tr>
        <tr><td>내비 수신 (1순위 NDA / 2순위 순정)</td><td>NDA ${lon.navi_nda_s || 0}s (${lon.navi_nda_rx_packets || 0}패킷${lon.navi_remote_ip ? " · " + escHtml(lon.navi_remote_ip) : ""}) · 순정 ${lon.navi_stock_s || 0}s</td></tr>
        <tr><td>정차 거리 / 직전 저크</td><td>최소 ${stopsInfo.min_stop_dist_m != null ? stopsInfo.min_stop_dist_m + " m" : "-"} · 평균 저크 ${stopsInfo.avg_pre_stop_jerk || 0} m/s³</td></tr>
      </tbody></table></div>`;
    grid.appendChild(lonCard);

    const evList = rep.events || [];
    const stList = rep.stops || [];
    const intList = rep.interventions || [];
    if(evList.length || stList.length || intList.length){
      const tlCard = document.createElement("div");
      tlCard.className = "card span-2";
      const stopHtml = stList.length ? `<div class="card-desc" style="font-weight:700;margin-top:6px;">정차 기록 (${stList.length}건)</div><div class="tbl-wrap"><table class="tbl"><thead><tr><th>시각(s)</th><th>정차 방식</th><th>선행차</th><th>정차거리</th><th>직전저크</th><th>최대감속</th><th>오토홀드</th></tr></thead><tbody>${
        stList.slice(0, 12).map(s => {
          const isDriverBrk = Boolean(s.driver_braked || s.brake_pressed);
          const modeBadge = isDriverBrk
            ? '<span class="adv-badge sev-medium">운전자 브레이크</span>'
            : '<span class="adv-badge conf-high">콤마4 자동</span>';
          return "<tr><td>" + s.t_s + "s</td><td>" + modeBadge + "</td><td>" + (s.lead ? "있음" : "없음") + "</td><td>" + (s.stop_dist_m != null ? s.stop_dist_m + " m" : "-") + "</td><td>" + s.pre_stop_max_jerk + "</td><td>" + s.pre_stop_min_accel + "</td><td>" + (s.auto_hold ? "ON" : "OFF") + "</td></tr>";
        }).join("")
      }</tbody></table></div>` : "";
      const kindMap = {brake: "브레이크", gas: "엑셀", steer: "핸들"};
      const intHtml = intList.length ? `<div class="card-desc" style="font-weight:700;margin-top:10px;">운전자 개입 원인 타임라인 (${intList.length}건)</div><div class="tbl-wrap"><table class="tbl"><thead><tr><th>시각(s)</th><th>종류</th><th>분류 원인</th><th>속도</th><th>상황 수치</th><th>튜닝 반영</th></tr></thead><tbody>${
        intList.slice(0, 15).map(iv => {
          const kLbl = kindMap[iv.kind] || iv.kind || "-";
          const cLbl = iv.cause_label || iv.cause || (iv.kind === "brake" ? "브레이크 개입" : (iv.kind === "gas" ? "엑셀 개입" : "핸들 개입"));
          const detParts = [];
          if(iv.lead_m != null) detParts.push("앞차 " + iv.lead_m + "m");
          if(iv.a_target != null) detParts.push("목표 " + iv.a_target + "m/s²");
          if(iv.dur_s != null) detParts.push(iv.dur_s + "s");
          if(iv.peak_tq != null) detParts.push("토크 " + iv.peak_tq);
          const relBadge = iv.tuning_relevant
            ? '<span class="adv-badge sev-medium">반영</span>'
            : '<span class="adv-badge sev-low">일상 제외</span>';
          return "<tr><td>" + iv.t_s + "s</td><td>" + escHtml(kLbl) + "</td><td>" + escHtml(cLbl) + "</td><td>" + (iv.v_kph != null ? iv.v_kph + " km/h" : "-") + "</td><td>" + escHtml(detParts.join(" · ") || "-") + "</td><td>" + relBadge + "</td></tr>";
        }).join("")
      }</tbody></table></div>` : "";
      const evHtml = evList.length ? `<div class="card-desc" style="font-weight:700;margin-top:10px;">경고 · 해제 · 이벤트 (${evList.length}건)</div><div class="tbl-wrap"><table class="tbl"><thead><tr><th>시각(s)</th><th>이벤트</th><th>속도</th><th>브레이크</th><th>오토홀드</th></tr></thead><tbody>${
        evList.slice(0, 12).map(ev => "<tr><td>" + ev.t_s + "s</td><td>" + escHtml(ev.event) + "</td><td>" + ev.v_kph + " km/h</td><td>" + (ev.brake ? "ON" : "-") + "</td><td>" + (ev.auto_hold ? "ON" : "-") + "</td></tr>").join("")
      }</tbody></table></div>` : "";
      tlCard.innerHTML = `<div class="card-title">정차 · 운전자 개입 · 이벤트 타임라인</div>` + stopHtml + intHtml + evHtml;
      grid.appendChild(tlCard);
    }

    const repJson = JSON.stringify(rep, null, 2);
    const jsonCard = document.createElement("div");
    jsonCard.className = "card span-2";
    jsonCard.innerHTML = `<div class="card-title">AGY / AI 튜닝용 초경량 JSON (${(repJson.length / 1024).toFixed(1)} KB)</div>
      <div class="card-desc">이 JSON을 복사해 AGY에 붙여넣거나 <code>/api/drive_summary/latest</code> 엔드포인트로 바로 분석·튜닝할 수 있습니다.</div>
      <div style="margin-top:10px"><textarea id="rep-json-txt" readonly></textarea></div>
      <div class="row-btns">
        <button class="btn primary" id="btn-rep-copy">AI 튜닝용 JSON 복사</button>
        <button class="btn" id="btn-rep-dl">JSON 파일 다운로드</button>
      </div>`;
    jsonCard.querySelector("#rep-json-txt").value = repJson;
    jsonCard.querySelector("#btn-rep-copy").onclick = async () => {
      const txt = jsonCard.querySelector("#rep-json-txt");
      try{
        await navigator.clipboard.writeText(txt.value);
        showToast("주행 요약 JSON이 복사되었습니다", "ok");
      }catch(_){
        txt.select();
        document.execCommand("copy");
        showToast("복사되었습니다", "ok");
      }
    };
    jsonCard.querySelector("#btn-rep-dl").onclick = () => {
      const blob = new Blob([repJson], {type:"application/json"});
      const a = document.createElement("a");
      a.href = URL.createObjectURL(blob);
      a.download = rep.filename || "drive_summary.json";
      a.click();
      URL.revokeObjectURL(a.href);
    };
    grid.appendChild(jsonCard);
  }

  root.appendChild(grid);
}

let battData = null;
let obdStatus = null;
let obdLogsData = null;
let obdInspectData = null;
let obdInspectName = "";
let battInFlight = false;
let battLastFetchMs = 0;
let battTimer = null;
let obdInFlight = false;
let obdLastFetchMs = 0;
let obdTimer = null;

async function loadBattery(reRender){
  if(battInFlight) return;
  battInFlight = true;
  try{
    const [r, obd] = await Promise.all([
      api("/api/battery"),
      api("/api/obd/status").catch(() => null),
    ]);
    battData = r;
    if(obd && obd.ok) obdStatus = obd;
    battLastFetchMs = Date.now();
    renderTabs();
    if(reRender && activeTab === "battery") renderBody();
  }catch(_){
  }finally{
    battInFlight = false;
  }
}

async function loadObdStatus(reRender, forceRefresh){
  if(obdInFlight) return;
  obdInFlight = true;
  try{
    const url = forceRefresh ? "/api/obd/status?refresh=1" : "/api/obd/status";
    const [obd, logs] = await Promise.all([
      api(url),
      api("/api/obd/logs").catch(() => null),
    ]);
    if(obd && obd.ok) obdStatus = obd;
    if(logs && logs.ok) obdLogsData = logs;
    obdLastFetchMs = Date.now();
    renderTabs();
    const ae = document.activeElement;
    const editingObd = Boolean(ae && (ae.tagName === "INPUT" || ae.tagName === "SELECT") && ae.closest && ae.closest("#obd-config-card"));
    if(reRender && activeTab === "obd_diag" && !editingObd) renderBody();
  }catch(_){
  }finally{
    obdInFlight = false;
  }
}

async function inspectObdLogFile(name){
  if(obdInspectName === name && obdInspectData){
    obdInspectName = "";
    obdInspectData = null;
    renderBody();
    return;
  }
  try{
    const r = await api("/api/obd/logs/inspect?name=" + encodeURIComponent(name));
    if(r && r.ok){
      obdInspectName = name;
      obdInspectData = r;
      renderBody();
    }
  }catch(e){
    showToast("로그 미리보기 실패: " + e.message, "err");
  }
}

async function deleteObdLogFile(name){
  if(!confirm("선택한 OBD 로그(" + name + ")를 삭제할까요?")) return;
  try{
    await api("/api/obd/logs/delete", {name});
    if(obdInspectName === name){
      obdInspectName = "";
      obdInspectData = null;
    }
    showToast("삭제되었습니다", "ok");
    await loadObdStatus(true, false);
  }catch(e){
    showToast("삭제 실패: " + e.message, "err");
  }
}

function fmtBytes(n){
  const v = Number(n || 0);
  if(v >= 1024 * 1024) return (v / (1024 * 1024)).toFixed(2) + " MB";
  if(v >= 1024) return (v / 1024).toFixed(1) + " KB";
  return v + " B";
}

function buildKwSvg(hist){
  const vals = Array.isArray(hist) ? hist.map(Number).filter(v => Number.isFinite(v)) : [];
  if(vals.length < 2){
    return '<div class="card-desc" style="padding:28px 0;text-align:center;">실시간 전력 파형 수신 대기 중...</div>';
  }
  const w = 620, h = 150, padL = 44, padR = 12, padT = 14, padB = 14;
  const maxAbs = Math.max(30, ...vals.map(v => Math.abs(v)));
  const span = Math.ceil(maxAbs / 10) * 10;
  const midY = (h - padT - padB) / 2 + padT;
  const amp = (h - padT - padB) / 2;
  const plotW = w - padL - padR;
  let segs = "";
  for(let i = 1; i < vals.length; i++){
    const x1 = padL + (plotW * (i - 1)) / (vals.length - 1);
    const x2 = padL + (plotW * i) / (vals.length - 1);
    const y1 = midY - Math.max(-1, Math.min(1, vals[i - 1] / span)) * amp;
    const y2 = midY - Math.max(-1, Math.min(1, vals[i] / span)) * amp;
    const vm = (vals[i - 1] + vals[i]) * 0.5;
    const col = vm < -0.5 ? "#16a34a" : (vm >= 40 ? "#d97706" : "#2563eb");
    segs += `<line x1="${x1.toFixed(1)}" y1="${y1.toFixed(1)}" x2="${x2.toFixed(1)}" y2="${y2.toFixed(1)}" stroke="${col}" stroke-width="3" stroke-linecap="round"/>`;
  }
  return `<svg viewBox="0 0 ${w} ${h}" style="width:100%;height:150px;display:block;margin-top:8px;background:var(--surface2);border-radius:10px;border:1px solid var(--border);">
    <line x1="${padL}" y1="${padT}" x2="${w - padR}" y2="${padT}" stroke="var(--border)" stroke-dasharray="4 4"/>
    <line x1="${padL}" y1="${midY}" x2="${w - padR}" y2="${midY}" stroke="var(--muted)" stroke-width="1.2"/>
    <line x1="${padL}" y1="${h - padB}" x2="${w - padR}" y2="${h - padB}" stroke="var(--border)" stroke-dasharray="4 4"/>
    <text x="${padL - 6}" y="${padT + 4}" text-anchor="end" font-size="11" fill="var(--muted)">+${span}</text>
    <text x="${padL - 6}" y="${midY + 4}" text-anchor="end" font-size="11" fill="var(--text-sub)">0kW</text>
    <text x="${padL - 6}" y="${h - padB + 4}" text-anchor="end" font-size="11" fill="var(--muted)">-${span}</text>
    ${segs}
  </svg>`;
}

function buildCellsSvg(cells){
  const arr = Array.isArray(cells) ? cells.map(Number) : [];
  const valid = [];
  for(let i = 0; i < arr.length; i++){
    if(arr[i] > 0) valid.push({idx: i + 1, mv: arr[i]});
  }
  if(!valid.length){
    return '<div class="card-desc" style="padding:28px 0;text-align:center;">93셀 개별 전압 프레임(0x215) 수신 대기 중...</div>';
  }
  let lo = valid[0].mv, hi = valid[0].mv, loIdx = valid[0].idx, hiIdx = valid[0].idx;
  for(const c of valid){
    if(c.mv < lo){ lo = c.mv; loIdx = c.idx; }
    if(c.mv > hi){ hi = c.mv; hiIdx = c.idx; }
  }
  const baseMv = Math.max(2500, lo - 25);
  const spanMv = Math.max(50, hi - baseMv + 15);
  const w = 930, h = 166, padX = 10, padT = 16, padB = 20;
  const barSlot = (w - padX * 2) / Math.max(1, arr.length || 93);
  const barW = Math.max(3, barSlot - 2);
  const plotH = h - padT - padB;
  let bars = "";
  for(let i = 0; i < arr.length; i++){
    const mv = arr[i];
    const x = padX + i * barSlot;
    if(!(mv > 0)){
      bars += `<rect x="${x.toFixed(1)}" y="${h - padB - 3}" width="${barW.toFixed(1)}" height="3" rx="1" fill="var(--border)"/>`;
      continue;
    }
    const frac = Math.max(0.06, Math.min(1, (mv - baseMv) / spanMv));
    const bh = frac * plotH;
    const y = h - padB - bh;
    const col = mv === hi ? "#2563eb" : (mv === lo ? "#d97706" : "#16a34a");
    bars += `<rect x="${x.toFixed(1)}" y="${y.toFixed(1)}" width="${barW.toFixed(1)}" height="${bh.toFixed(1)}" rx="1.5" fill="${col}"><title>Cell #${i + 1}: ${(mv/1000).toFixed(3)}V (${mv}mV)</title></rect>`;
  }
  return `<svg viewBox="0 0 ${w} ${h}" style="width:100%;height:166px;display:block;margin-top:8px;background:var(--surface2);border-radius:10px;border:1px solid var(--border);">
    ${bars}
    <text x="12" y="${h - 5}" font-size="11" fill="var(--text-sub)">1번 셀</text>
    <text x="${w / 2}" y="${h - 5}" text-anchor="middle" font-size="11" fill="var(--text-sub)">최저 #${loIdx} (${(lo/1000).toFixed(3)}V) · 최고 #${hiIdx} (${(hi/1000).toFixed(3)}V)</text>
    <text x="${w - 12}" y="${h - 5}" text-anchor="end" font-size="11" fill="var(--text-sub)">${arr.length}번 셀</text>
  </svg>`;
}

function buildCellsDetailGrid(cells){
  const arr = Array.isArray(cells) ? cells.map(Number) : [];
  const valid = [];
  for(let i = 0; i < arr.length; i++){
    if(arr[i] > 0) valid.push({idx: i + 1, mv: arr[i]});
  }
  if(!valid.length) return "";
  let lo = valid[0].mv, hi = valid[0].mv, sum = 0;
  for(const c of valid){
    if(c.mv < lo) lo = c.mv;
    if(c.mv > hi) hi = c.mv;
    sum += c.mv;
  }
  const avg = sum / valid.length;
  const items = valid.map(c => {
    const d = Math.round(c.mv - avg);
    const dTxt = d > 0 ? `+${d}` : String(d);
    const isOut = (avg - c.mv) >= 20;
    const isHi = c.mv === hi && hi > lo;
    const isLo = c.mv === lo && hi > lo && !isOut;
    const bd = isOut ? "var(--danger)" : (isHi ? "var(--accent)" : (isLo ? "var(--warn)" : "var(--border)"));
    const bg = isOut ? "rgba(220,38,38,.08)" : (isHi ? "var(--accent-soft)" : (isLo ? "var(--warn-soft)" : "var(--surface2)"));
    const col = isOut ? "var(--danger)" : (isHi ? "var(--accent)" : (isLo ? "var(--warn)" : "var(--text)"));
    return `<div style="border:1px solid ${bd};background:${bg};border-radius:8px;padding:5px 6px;font-family:ui-monospace,Consolas,monospace;">
      <div style="display:flex;justify-content:space-between;font-size:10.5px;color:var(--text-sub);"><span>#${String(c.idx).padStart(2,"0")}</span><span style="color:${col};font-weight:700;">${dTxt}</span></div>
      <div style="font-size:13px;font-weight:800;color:${col};text-align:center;margin-top:2px;">${(c.mv/1000).toFixed(3)}</div>
    </div>`;
  }).join("");
  return `<div style="display:grid;grid-template-columns:repeat(auto-fill,minmax(74px,1fr));gap:6px;margin-top:10px;">${items}</div>`;
}

function renderBatteryTab(root){
  if(!battTimer){
    battTimer = setInterval(() => {
      if(activeTab === "battery") loadBattery(true);
    }, 1500);
  }
  if(!battData || (Date.now() - battLastFetchMs) > 1400){
    loadBattery(true);
  }
  const grid = document.createElement("div");
  grid.className = "grid";
  const b = battData || {};
  const avail = !!b.available;
  const isCached = !!b.cached && !b.live;
  const fmtSavedTime = (w) => {
    if(!w || !(Number(w) > 0)) return "";
    const d = new Date(Number(w) * 1000);
    const mm = String(d.getMonth() + 1).padStart(2, "0");
    const dd = String(d.getDate()).padStart(2, "0");
    const hh = String(d.getHours()).padStart(2, "0");
    const mi = String(d.getMinutes()).padStart(2, "0");
    return `${mm}/${dd} ${hh}:${mi}`;
  };
  const savedLabel = fmtSavedTime(b.updated_wall);
  const battModeDesc = avail
    ? (isCached ? `주차(오프로드) 마지막 기록${savedLabel ? " · " + savedLabel + " 기준" : ""}` : "Bus 0 BMS 실시간 디코딩 (수신중)")
    : "Bus 0 BMS 실시간 디코딩 (신호 대기)";

  // Card 1: SOC, DTE, Efficiency
  const socCard = document.createElement("div");
  socCard.className = "card";
  const socTxt = b.soc_pct != null ? Number(b.soc_pct).toFixed(1) + "%" : "--.-%";
  const bmsTxt = b.bms_soc_pct != null ? Number(b.bms_soc_pct).toFixed(1) + "%" : "-";
  const dteTxt = b.dte_km != null ? b.dte_km + " km" : "-";
  const effTxt = b.est_eff_km_per_kwh != null ? Number(b.est_eff_km_per_kwh).toFixed(2) + " km/kWh" : "-";
  const socPct = Math.max(0, Math.min(100, Number(b.soc_pct || 0)));
  const socCol = socPct <= 15 ? "var(--danger)" : (socPct < 30 ? "var(--warn)" : "var(--ok)");
  const sohInlineTxt = b.soh_pct != null
    ? Number(b.soh_pct).toFixed(1) + "%"
    : (b.uds_status === "no_reply" ? "OBD-II(D-CAN) 전용 (E-CAN 미지원)" : "주차 시 자동 조회");
  socCard.innerHTML = `<div class="card-head">
      <div><div class="card-title">EV4 고전압 SOC · 주행가능거리</div><div class="card-desc">${escHtml(battModeDesc)}</div></div>
      <button class="btn" id="btn-batt-refresh">새로고침</button>
    </div>
    <div style="display:flex;align-items:baseline;gap:14px;margin-top:12px;">
      <div style="font-size:38px;font-weight:800;color:${avail ? socCol : "var(--muted)"};letter-spacing:-1px;">${socTxt}</div>
      <div>
        <div style="font-weight:700;font-size:15px;">주행가능 ${dteTxt}</div>
        <div class="card-desc">BMS SOC ${bmsTxt} · 가용 ${b.usable_kwh || 81.4} kWh</div>
      </div>
    </div>
    <div style="height:10px;background:var(--surface2);border-radius:999px;overflow:hidden;border:1px solid var(--border);margin-top:10px;">
      <div style="height:100%;width:${avail ? socPct : 0}%;background:${socCol};border-radius:999px;"></div>
    </div>
    <div class="tbl-wrap"><table class="tbl"><tbody>
      <tr><td>예상 전비</td><td>${effTxt}</td></tr>
      <tr><td>배터리 열화상태 (SOH)</td><td><strong style="color:${b.soh_pct != null ? (Number(b.soh_pct) >= 95 ? "var(--ok)" : (Number(b.soh_pct) >= 85 ? "var(--warn)" : "var(--danger)")) : "var(--muted)"};">${sohInlineTxt}</strong></td></tr>
      <tr><td>주행 시작 SOC</td><td>${b.start_soc_pct != null ? Number(b.start_soc_pct).toFixed(1) + "%" : "-"}${b.used_soc_pct != null ? " (변화 " + (-Number(b.used_soc_pct)).toFixed(1) + "%)" : ""}</td></tr>
    </tbody></table></div>`;
  socCard.querySelector("#btn-batt-refresh").onclick = () => loadBattery(true);
  grid.appendChild(socCard);

  // Card 2: Live Power kW & 30s SVG Waveform
  const pwrCard = document.createElement("div");
  pwrCard.className = "card";
  const kwVal = b.power_kw != null ? Number(b.power_kw) : null;
  const kwStr = kwVal != null ? (kwVal >= 0 ? "+" : "") + kwVal.toFixed(1) + " kW" : "--.- kW";
  const kwCol = kwVal == null ? "var(--muted)" : (kwVal < -0.5 ? "var(--ok)" : (kwVal >= 40 ? "var(--warn)" : "var(--accent)"));
  const pwrState = kwVal == null ? "대기" : (kwVal < -0.5 ? "회생제동" : (kwVal > 0.5 ? "방전 주행" : "유휴"));
  const rpmTxt = b.motor_rpm != null ? `${Number(b.motor_rpm).toLocaleString()} RPM` + (b.peak_motor_rpm ? ` (최고 ${Number(b.peak_motor_rpm).toLocaleString()})` : "") : "모터 대기";
  pwrCard.innerHTML = `<div class="card-head">
      <div><div class="card-title">실시간 전력 · 팩 전압/전류 · 구동 모터</div><div class="card-desc">${b.pack_v != null ? b.pack_v.toFixed(1) + " V" : "-"} · ${b.current_a != null ? (b.current_a >= 0 ? "+" : "") + b.current_a.toFixed(1) + " A" : "-"} · <strong style="color:var(--accent);">${rpmTxt}</strong></div></div>
      <span style="font-weight:800;font-size:20px;color:${kwCol};">${kwStr} <span style="font-size:12px;">(${pwrState})</span></span>
    </div>
    ${buildKwSvg(b.kw_history)}
    <div class="card-desc" style="margin-top:8px;">최대 방전 ${b.peak_discharge_kw != null ? "+" + Number(b.peak_discharge_kw).toFixed(1) : "-"} kW · 최대 회생 ${b.peak_regen_kw != null ? "-" + Number(b.peak_regen_kw).toFixed(1) : "-"} kW · 누적 방전 ${Number(b.kwh_discharged || 0).toFixed(2)} / 회생 ${Number(b.kwh_regen || 0).toFixed(2)} kWh</div>`;
  grid.appendChild(pwrCard);

  // Card 3: Cell Health (delta mV), Temps & 12V Aux
  const healthCard = document.createElement("div");
  healthCard.className = "card span-2";
  const diffMv = Number(b.cell_diff_mv || 0);
  const diffBadge = diffMv === 0 && !b.cell_max_mv ? "대기" : (diffMv < 20 ? "정상" : (diffMv <= 40 ? "주의" : "점검"));
  const diffCol = diffMv < 20 ? "var(--ok)" : (diffMv <= 40 ? "var(--warn)" : "var(--danger)");
  const mods = Array.isArray(b.module_temps_c) && b.module_temps_c.length ? b.module_temps_c.map((t, i) => `M${i + 1}: ${t}°C`).join(" · ") : "-";
  const cTemps = Array.isArray(b.cell_temps_c) && b.cell_temps_c.length ? b.cell_temps_c : [];
  const cTempTxt = cTemps.length
    ? `${Math.min(...cTemps).toFixed(2)} ~ ${Math.max(...cTemps).toFixed(2)}°C (편차 ${(Math.max(...cTemps) - Math.min(...cTemps)).toFixed(2)}°C)`
    : "-";
  const cTempDetail = cTemps.length
    ? cTemps.map((t, i) => `T${i + 1}:${Number(t).toFixed(1)}°`).join(" ")
    : "";
  healthCard.innerHTML = `<div class="card-head">
      <div><div class="card-title">셀 밸런스 · 온도 · 12V 보조</div><div class="card-desc">모듈별 열관리(0x150 4ch + 0x215 13ch 정밀 NTC) 및 셀 편차 상태</div></div>
      <span class="val-badge" style="color:${diffCol};">${diffMv} mV (${diffBadge})</span>
    </div>
    <div class="tbl-wrap"><table class="tbl"><tbody>
      <tr><td>최고 / 최저 셀 전압</td><td>${b.cell_max_mv ? (b.cell_max_mv/1000).toFixed(3) + " V" : "-"} / ${b.cell_min_mv ? (b.cell_min_mv/1000).toFixed(3) + " V" : "-"}</td></tr>
      <tr><td>배터리 최저 / 최고 온도</td><td>${b.temp_min_c != null ? Number(b.temp_min_c).toFixed(cTemps.length ? 2 : 1) + "°C" : "-"} / ${b.temp_max_c != null ? Number(b.temp_max_c).toFixed(cTemps.length ? 2 : 1) + "°C" : "-"}</td></tr>
      <tr><td>13채널 정밀 온도 (0x215)</td><td>${cTempTxt}${cTempDetail ? `<div style="font-size:11px;color:var(--muted);margin-top:2px;white-space:normal;word-break:break-word;line-height:1.45;">${escHtml(cTempDetail)}</div>` : ""}</td></tr>
      <tr><td>모듈 센서 4채널 (0x150)</td><td>${mods}</td></tr>
      <tr><td>12V 보조배터리</td><td>${b.aux_12v != null ? Number(b.aux_12v).toFixed(2) + " V" : "-"}</td></tr>
    </tbody></table></div>`;
  grid.appendChild(healthCard);

  // Card 3B: EV4 BMS Lifetime Diagnostics (UDS 0x7E4 -> 0x7EC: SOH, Operating Time, Cumulative kWh/Ah, DC/AC Charge Counts)
  const udsCard = document.createElement("div");
  udsCard.className = "card span-2";
  const sohVal = b.soh_pct != null ? Number(b.soh_pct) : null;
  const sohBadge = sohVal != null ? sohVal.toFixed(1) + "%" : (b.uds_status === "no_reply" ? "OBD-II(D-CAN) 전용" : "주차 조회 대기");
  const sohCol = sohVal == null ? "var(--muted)" : (sohVal >= 95 ? "var(--ok)" : (sohVal >= 85 ? "var(--warn)" : "var(--danger)"));
  const opHrTxt = b.op_time_hr != null ? `${Number(b.op_time_hr).toLocaleString(undefined,{maximumFractionDigits:1})} 시간 (${(Number(b.op_time_hr)/24).toFixed(1)}일)` : "-";
  const cecTxt = b.cum_chg_kwh != null ? `${Number(b.cum_chg_kwh).toLocaleString(undefined,{maximumFractionDigits:1})} kWh` + (b.cum_chg_ah != null ? ` (${Number(b.cum_chg_ah).toLocaleString(undefined,{maximumFractionDigits:1})} Ah)` : "") : "-";
  const cedTxt = b.cum_dischg_kwh != null ? `${Number(b.cum_dischg_kwh).toLocaleString(undefined,{maximumFractionDigits:1})} kWh` + (b.cum_dischg_ah != null ? ` (${Number(b.cum_dischg_ah).toLocaleString(undefined,{maximumFractionDigits:1})} Ah)` : "") : "-";
  const qcTxt = b.quick_charge_count != null ? `${Number(b.quick_charge_count).toLocaleString()} 회` : "-";
  const ncTxt = b.normal_charge_count != null ? `${Number(b.normal_charge_count).toLocaleString()} 회` : "-";
  const detCellTxt = (b.soh_max_det_cell != null || b.soh_min_det_cell != null)
    ? `최대 열화 #${b.soh_max_det_cell || "-"} · 최소 열화 #${b.soh_min_det_cell || "-"}`
    : "-";
  const remKwhTxt = b.remaining_kwh != null ? `${Number(b.remaining_kwh).toFixed(2)} kWh` : "-";
  const availPwrTxt = (b.avail_chg_kw != null || b.avail_dischg_kw != null)
    ? `충전 ${b.avail_chg_kw != null ? Number(b.avail_chg_kw).toFixed(1) + " kW" : "-"} · 방전 ${b.avail_dischg_kw != null ? Number(b.avail_dischg_kw).toFixed(1) + " kW" : "-"}`
    : "-";
  const heaterIsoTxt = (b.batt_heater_temp_c != null || b.isolation_kohm != null)
    ? `히터 ${b.batt_heater_temp_c != null ? Number(b.batt_heater_temp_c).toFixed(1) + "°C" : "-"} · 절연 ${b.isolation_kohm != null ? Number(b.isolation_kohm).toLocaleString() + " kΩ" : "-"}`
    : "-";
  const modDetArr = Array.isArray(b.module_det_pct) && b.module_det_pct.length ? b.module_det_pct : [];
  const modDetTxt = modDetArr.length
    ? `${Math.min(...modDetArr).toFixed(1)} ~ ${Math.max(...modDetArr).toFixed(1)}% (${modDetArr.length}모듈)`
    : "-";
  const tpmsArr = Array.isArray(b.obd_tpms) && b.obd_tpms.length ? b.obd_tpms : [];
  const tpmsTxt = tpmsArr.length
    ? tpmsArr.map(w => `${w.pos}: ${w.psi != null ? Number(w.psi).toFixed(1) + " PSI" : "-"}${w.temp_c != null ? " (" + w.temp_c + "°C)" : ""}`).join(" · ")
    : "-";
  const hvacTxt = (b.obd_hvac_indoor_c != null || b.obd_hvac_outdoor_c != null)
    ? `실내 ${b.obd_hvac_indoor_c != null ? Number(b.obd_hvac_indoor_c).toFixed(1) + "°C" : "-"} · 외기 ${b.obd_hvac_outdoor_c != null ? Number(b.obd_hvac_outdoor_c).toFixed(1) + "°C" : "-"}`
    : "-";
  const obdSrcTag = b.obd_source ? ` · 소스: OBD(${String(b.obd_source).toUpperCase()})` : "";
  const didsSeen = Array.isArray(b.uds_dids_seen) && b.uds_dids_seen.length ? b.uds_dids_seen.join(", ") : (b.uds_status === "no_reply" && b.uds_bus1_tried ? "Bus 0/1 미응답 (오프로드 하네스 OBD 조회 필요)" : "오프로드 하네스 OBD 조회 대기");
  const udsDesc = b.uds_status === "no_reply" && b.uds_bus1_tried && sohVal == null
    ? "주행 중 Bus 0/1 BMS 진단(0x7E4)이 차단되므로 오프로드(주행 종료·정차·충전)에서 comma power v3 직결 OBD로 SOH·93셀·TPMS를 수신합니다"
    : `읽기전용 UDS 진단${b.uds_bus != null ? " (Bus " + b.uds_bus + ")" : ""}${obdSrcTag} · 수신 DID: ${didsSeen}`;
  const obdConnected = Boolean(obdStatus && obdStatus.comma_power_detected);
  const obdLinkLbl = obdConnected
    ? `● comma power 연결됨${obdStatus.car_voltage_v != null ? " (" + Number(obdStatus.car_voltage_v).toFixed(1) + "V)" : ""} →`
    : "📡 EV4 OBD 진단 (하네스 직결) →";
  udsCard.innerHTML = `<div class="card-head">
      <div><div class="card-title">EV4 BMS 생애 진단 · SOH · 잔여 에너지 · 충전 횟수 · TPMS</div><div class="card-desc">${escHtml(udsDesc)}</div></div>
      <div style="display:flex;align-items:center;gap:8px;flex-wrap:wrap;">
        <span class="val-badge" style="color:${sohCol};">SOH ${sohBadge}</span>
        <button type="button" class="btn" id="btn-bms-uds-poll">정밀 조회 (P단·오프로드)</button>
        <button type="button" class="btn ${obdConnected ? "ok" : "primary"}" id="btn-batt-go-obd">${escHtml(obdLinkLbl)}</button>
      </div>
    </div>
    <div class="tbl-wrap"><table class="tbl"><tbody>
      <tr><td>배터리 열화상태 (SOH)</td><td><strong style="color:${sohCol};">${sohBadge}</strong> (${detCellTxt})</td></tr>
      <tr><td>잔여 에너지 · 가용 출력</td><td><strong>${remKwhTxt}</strong> · ${availPwrTxt}</td></tr>
      <tr><td>총 배터리 동작시간</td><td>${opHrTxt}</td></tr>
      <tr><td>누적 충전량 (CEC / CCC)</td><td>${cecTxt}</td></tr>
      <tr><td>누적 방전량 (CED / CDC)</td><td>${cedTxt}</td></tr>
      <tr><td>급속(DC) / 완속(AC) 충전 횟수</td><td>급속 <strong>${qcTxt}</strong> · 완속 <strong>${ncTxt}</strong></td></tr>
      <tr><td>배터리 히터 · 절연저항</td><td>${heaterIsoTxt}</td></tr>
      <tr><td>모듈별 열화도 (22 01 35/36)</td><td>${escHtml(modDetTxt)}</td></tr>
      <tr><td>OBD TPMS 타이어 공기압 · 온도</td><td>${escHtml(tpmsTxt)}</td></tr>
      <tr><td>OBD 공조 실내 / 외기 온도</td><td>${escHtml(hvacTxt)}</td></tr>
    </tbody></table></div>`;
  udsCard.querySelector("#btn-bms-uds-poll").onclick = async () => {
    try {
      const r = await api("/api/obd/poll", {});
      showToast(r.ok ? "오프로드 하네스 OBD 정밀 조회(SOH/93셀/누적/TPMS)를 시작합니다" : (r.error || "요청 실패"), r.ok ? "ok" : "err");
      setTimeout(() => loadBattery(true), 2200);
    } catch(e) { showToast("조회 요청 실패: " + e.message, "err"); }
  };
  udsCard.querySelector("#btn-batt-go-obd").onclick = () => navigateToTab("obd_diag");
  grid.appendChild(udsCard);

  // Card 4: 93-Cell Voltage Bar Chart
  const cellCard = document.createElement("div");
  cellCard.className = "card span-2";
  const popCnt = Number(b.cells_populated || 0);
  const sampleNote = popCnt === 52 ? `EV4 Bus 0 샘플 52/${b.cell_count || 93}셀 · 전체 93셀 Max/Min (0x055)` : `수신 ${popCnt} / ${b.cell_count || 93} 셀`;
  cellCard.innerHTML = `<div class="card-head">
      <div><div class="card-title">93셀 개별 전압 분포 (0x215 멀티플렉스)</div><div class="card-desc">파랑: 최고 셀 · 주황: 최저 셀 · 초록: 정상 (${sampleNote})</div></div>
      <span class="val-badge">Δ ${diffMv} mV</span>
    </div>
    ${buildCellsSvg(b.cells_mv)}
    ${buildCellsDetailGrid(b.cells_mv)}`;
  grid.appendChild(cellCard);

  root.appendChild(grid);
}

let obdPollMs = 2500;
function _isObdActive(){
  const os = obdStatus || {};
  const es = (obdLogsData && obdLogsData.ecu_scan) || os.ecu_scan || {};
  const pp = os.poll_progress || {};
  return os.state === "scanning" || os.state === "polling" || Boolean(es.running) || Boolean(pp.running) || Boolean(os.park_pause_active);
}
function _syncObdTimer(){
  const want = _isObdActive() ? 700 : 2500;
  if(obdTimer && obdPollMs === want) return;
  if(obdTimer) clearInterval(obdTimer);
  obdPollMs = want;
  obdTimer = setInterval(() => {
    if(activeTab === "obd_diag") loadObdStatus(true, false);
  }, want);
}
function renderObdTab(root){
  _syncObdTimer();
  if(!obdStatus || (Date.now() - obdLastFetchMs) > 2200){
    loadObdStatus(true, false);
  }
  const grid = document.createElement("div");
  grid.className = "grid";

  const obdCard = document.createElement("div");
  obdCard.className = "card span-2";
  obdCard.id = "obd-config-card";
  const osObj = obdStatus || {};
  const ocfg = osObj.config || {
    enabled: true, post_drive_scan: true, charging_poll_enabled: false, poll_interval_s: 15.0, min_voltage_v: 12.0, logging_enabled: true,
    usb_enabled: true, usb_onroad_poll: true, usb_port: "", usb_baudrate: 0, usb_live_interval_s: 5.0,
  };
  const ost = osObj.state || "idle";
  const ostMap = {
    idle: ["오프로드 대기", "var(--ok)"],
    polling: ["OBD 조회중", "var(--accent)"],
    scanning: ["ECU 스캔중", "var(--accent)"],
    usb_live: ["🔌 USB OBD 실시간 수집중", "var(--ok)"],
    onroad_locked: ["주행 중 보호 잠금", "var(--accent)"],
    error: ["오류", "var(--danger)"],
    off: ["꺼짐", "var(--muted)"],
  };
  const [ostLbl, ostCol] = (() => {
    if (Boolean(osObj.park_pause_active)) return ["🅿️ P단 일시 오프로드 진단중", "var(--accent)"];
    if (Boolean(osObj.is_onroad) && Boolean(osObj.park_diag_ready) && !Boolean(osObj.usb_connected)) return ["🅿️ P단 정차 · 진단 가능", "var(--ok)"];
    return ostMap[ost] || [ost, "var(--muted)"];
  })();
  const cpOk = Boolean(osObj.comma_power_detected);
  const usbOk = Boolean(osObj.usb_connected);
  const usbPorts = Array.isArray(osObj.usb_ports) ? osObj.usb_ports : [];
  const usbReady = usbOk || (usbPorts.length > 0 && ocfg.usb_enabled !== false);
  const usbBadgeTxt = usbOk
    ? `🔌 USB OBD 연결됨 (${osObj.usb_port_active || "자동"})`
    : (usbPorts.length > 0 ? `🔌 USB OBD 감지됨 (${usbPorts[0].port})` : "🔌 USB OBD 미연결");
  const vNum = osObj.car_voltage_v != null ? Number(osObj.car_voltage_v) : null;
  const vCol = vNum == null ? "var(--muted)" : (vNum < 12.0 ? "var(--warn)" : "var(--ok)");
  const vTxt = vNum != null ? `${vNum.toFixed(1)} V` : "--.- V";
  const onroad = Boolean(osObj.is_onroad);
  const parkReady = Boolean(osObj.park_diag_ready);
  const parkPaused = Boolean(osObj.park_pause_active);
  const pp = osObj.poll_progress || {};
  const ppRunning = Boolean(pp.running);
  const ppPct = pp.total > 0 ? Math.max(0, Math.min(100, Math.round((Number(pp.done || 0) / Number(pp.total)) * 100))) : 0;
  const smLbl = osObj.safety_model && osObj.safety_model !== "unknown" ? osObj.safety_model : "-";
  const pollDisabled = onroad && !parkReady && !usbReady;
  const pollBtnLbl = onroad && usbReady
    ? "🔌 USB OBD 즉시 정밀 진단 (주행중 가능)"
    : (onroad
      ? (parkReady ? "🅿️ P단 시동 ON 정밀 진단 (1회)" : "주행 중 잠금 (P단 정차·시동 OFF)")
      : "⚡ 지금 정밀 진단 (1회)");
  const scanBtnLbl = onroad && usbReady
    ? "🔎 USB OBD 전체 ECU 스캔"
    : (onroad
      ? (parkReady ? "🔎 P단 시동 ON 전체 ECU 스캔" : "주행 중 잠금 (P단 정차·시동 OFF)")
      : "🔎 전체 ECU 원본 스캔");
  const liveTpms = Array.isArray(osObj.tpms) ? osObj.tpms : [];
  const liveHvacIn = osObj.hvac_indoor_c != null ? Number(osObj.hvac_indoor_c) : null;
  const liveHvacOut = osObj.hvac_outdoor_c != null ? Number(osObj.hvac_outdoor_c) : null;
  const hasLiveTemps = liveTpms.length > 0 || liveHvacIn != null || liveHvacOut != null;
  const liveTpmsTxt = liveTpms.length
    ? liveTpms.map(w => `${w.pos} ${w.psi != null ? Number(w.psi).toFixed(1) + "PSI" : "-"}${w.temp_c != null ? " / " + w.temp_c + "°C" : ""}`).join(" · ")
    : "수신 대기";
  const liveHvacTxt = (liveHvacIn != null || liveHvacOut != null)
    ? `실내 ${liveHvacIn != null ? liveHvacIn.toFixed(1) + "°C" : "-"} · 외기 ${liveHvacOut != null ? liveHvacOut.toFixed(1) + "°C" : "-"}`
    : "수신 대기";
  const curUsbPort = String(ocfg.usb_port || "");
  const usbPortOpts = [`<option value="" ${!curUsbPort ? "selected" : ""}>자동 감지 (${usbPorts.length}개 발견)</option>`]
    .concat(usbPorts.map(p => `<option value="${escHtml(p.port)}" ${curUsbPort === p.port ? "selected" : ""}>${escHtml(p.port)} · ${escHtml(p.chip || (p.vid + ":" + p.pid))}</option>`));
  if(curUsbPort && !usbPorts.some(p => p.port === curUsbPort)){
    usbPortOpts.push(`<option value="${escHtml(curUsbPort)}" selected>${escHtml(curUsbPort)} (현재 미연결)</option>`);
  }
  const curBaud = Number(ocfg.usb_baudrate || 0);

  obdCard.innerHTML = `<div class="card-head">
      <div>
        <div class="card-title">⚡ comma power v3 하네스 OBD · 🔌 유선 USB OBD 실시간</div>
        <div class="card-desc">순정 AGNOS 유지 · 읽기전용 UDS 0x22 · Bus 1 무간섭 · safety: <code>${escHtml(smLbl)}</code> · 성공 ${osObj.poll_ok_count || 0}회</div>
      </div>
      <div style="display:flex;align-items:center;gap:8px;flex-wrap:wrap;">
        <span class="val-badge" style="color:${usbOk ? "var(--ok)" : (usbPorts.length > 0 ? "var(--accent)" : "var(--muted)")};">${escHtml(usbBadgeTxt)}</span>
        <span class="val-badge" style="color:${cpOk ? "var(--ok)" : "var(--muted)"};">${cpOk ? "⚡ comma power 감지됨" : (osObj.harness_connected ? "하네스 연결됨" : "하네스 미연결")}</span>
        <span class="val-badge" style="color:${vCol};">12V: ${escHtml(vTxt)}</span>
        <span class="val-badge" style="color:${ostCol};">${escHtml(ostLbl)}</span>
      </div>
    </div>
    ${hasLiveTemps ? `<div style="margin-top:10px;padding:9px 12px;border-radius:10px;background:rgba(16,185,129,.08);border:1px solid rgba(16,185,129,.32);font-size:12.5px;line-height:1.55;">
      <div><strong>🌡️ TPMS 타이어 공기압 · 온도:</strong> ${escHtml(liveTpmsTxt)}</div>
      <div style="margin-top:3px;"><strong>❄️ 공조 실내 / 외기 온도:</strong> ${escHtml(liveHvacTxt)}${osObj.usb_elm_version ? ` <span style="color:var(--muted);">· ${escHtml(osObj.usb_elm_version)}</span>` : ""}</div>
    </div>` : ""}
    <div style="padding:10px 12px;border-radius:10px;background:rgba(37,99,235,.08);border:1px solid rgba(37,99,235,.28);font-size:12.5px;margin-top:10px;line-height:1.55;">
      <div><strong>🔌 유선 USB OBD-II (<code>OBDLink EX/SX</code>, FTDI/CP210x/CH340 + OBD Y분배 케이블):</strong> 순정 AGNOS OS 그대로, Bus 1 ADAS 무간섭으로 <strong>주행 중 실시간 타이어 온도(°C)·실내/외기 온도·SOH·93셀</strong>을 수집합니다.</div>
      <div style="margin-top:4px;"><strong>🛣️ 주행 중 (Onroad · 하네스만 연결 시):</strong> OBD 전환 없음 (Bus 1 레이더 52트랙 · 안전 100% 보호). <code>loggerd</code>가 <strong>Bus 0(265종) · Bus 1(73종) · Bus 2(251종) 전체 원시 CAN-FD 프레임</strong>을 <code>rlog</code>에 100% 자동 기록합니다.</div>
      <div style="margin-top:4px;"><strong>🅿️ P단 시동 ON 정차 (자동 일시 오프로드):</strong> 기어 P단 정차 + 오픈파일럿 해제 시 약 10~30초간 주행 데몬만 내려 릴레이를 순정 직결한 뒤 <strong>EV4 CGW 활성 상태</strong>에서 정밀 진단·14개 ECU 스캔을 실행하고 자동 복귀합니다.</div>
      <div style="margin-top:4px;"><strong>🌙 오프로드 (시동 OFF 직후 · 충전 중):</strong> <code>comma power v3</code> 직결 OBD로 <strong>SOH · 93셀 · 누적 충방전 · ICCU · TPMS · 공조 14개 ECU</strong>를 읽기전용 수집합니다.</div>
    </div>
    ${ppRunning ? `<div style="margin-top:10px;padding:9px 11px;border-radius:10px;border:1px solid var(--accent-border);background:var(--surface2);">
      <div style="display:flex;justify-content:space-between;gap:8px;font-size:12.5px;font-weight:700;">
        <span>정밀 진단 진행중: <code>${escHtml(pp.step || "-")}</code> (${pp.done || 0}/${pp.total || 0})</span>
        <span style="color:var(--accent);">${ppPct}% · 수신 ${pp.got || 0}</span>
      </div>
      <div style="height:7px;background:var(--surface);border-radius:999px;overflow:hidden;margin-top:7px;border:1px solid var(--border);"><div style="height:100%;width:${ppPct}%;background:var(--accent);transition:width .2s;"></div></div>
    </div>` : ""}
    ${osObj.last_error ? `<div style="margin-top:8px;font-size:12px;color:var(--danger);font-weight:700;">최근 오류: ${escHtml(osObj.last_error)}</div>` : ""}
    <div style="display:flex;flex-wrap:wrap;gap:8px;margin-top:12px;">
      <button type="button" class="btn primary" id="btn-obd-poll" ${pollDisabled ? "disabled" : ""}>${escHtml(pollBtnLbl)}</button>
      <button type="button" class="btn ok" id="btn-obd-go-batt">🔋 EV4 배터리 결과 보기 →</button>
      <button type="button" class="btn" id="btn-obd-go-can-top">🔬 CAN 분석 탭 →</button>
      <button type="button" class="btn" id="btn-obd-refresh">새로고침</button>
    </div>
    <div style="display:grid;grid-template-columns:repeat(auto-fit,minmax(190px,1fr));gap:10px;margin-top:14px;padding-top:12px;border-top:1px dashed var(--border);">
      <label style="display:flex;flex-direction:column;gap:4px;font-size:12px;"><span>🔌 유선 USB OBD 자동 사용</span>
        <select id="obd-usb-enabled">
          <option value="1" ${ocfg.usb_enabled !== false ? "selected" : ""}>ON (연결 시 우선 사용)</option>
          <option value="0" ${ocfg.usb_enabled === false ? "selected" : ""}>OFF (하네스만 사용)</option>
        </select>
      </label>
      <label style="display:flex;flex-direction:column;gap:4px;font-size:12px;"><span>주행 중 실시간 TPMS·공조 폴링</span>
        <select id="obd-usb-onroad">
          <option value="1" ${ocfg.usb_onroad_poll !== false ? "selected" : ""}>ON (주행중 실시간)</option>
          <option value="0" ${ocfg.usb_onroad_poll === false ? "selected" : ""}>OFF (오프로드만)</option>
        </select>
      </label>
      <label style="display:flex;flex-direction:column;gap:4px;font-size:12px;"><span>USB 실시간 폴링 간격 (초, 2~60)</span>
        <input id="obd-usb-interval" type="number" min="2" max="60" step="1" value="${Number(ocfg.usb_live_interval_s || 5)}" style="width:100%;background:var(--surface2);color:var(--text);border:1px solid var(--border-strong);border-radius:10px;padding:10px 12px;font-size:14px;"/>
      </label>
      <label style="display:flex;flex-direction:column;gap:4px;font-size:12px;"><span>USB 시리얼 포트</span>
        <select id="obd-usb-port">${usbPortOpts.join("")}</select>
      </label>
      <label style="display:flex;flex-direction:column;gap:4px;font-size:12px;"><span>USB 통신 속도 (Baud)</span>
        <select id="obd-usb-baud">
          <option value="0" ${curBaud === 0 ? "selected" : ""}>자동 탐색 (115200/38400/500k)</option>
          <option value="115200" ${curBaud === 115200 ? "selected" : ""}>115200 bps</option>
          <option value="38400" ${curBaud === 38400 ? "selected" : ""}>38400 bps</option>
          <option value="500000" ${curBaud === 500000 ? "selected" : ""}>500000 bps (STN/OBDLink)</option>
        </select>
      </label>
      <label style="display:flex;flex-direction:column;gap:4px;font-size:12px;"><span>하네스 OBD 자동 수집</span>
        <select id="obd-enabled">
          <option value="1" ${ocfg.enabled !== false ? "selected" : ""}>ON (오프로드 자동 수집)</option>
          <option value="0" ${ocfg.enabled === false ? "selected" : ""}>OFF (수동 버튼만 사용)</option>
        </select>
      </label>
      <label style="display:flex;flex-direction:column;gap:4px;font-size:12px;"><span>주행 종료 직후 자동 1회 스냅샷</span>
        <select id="obd-post-drive">
          <option value="1" ${ocfg.post_drive_scan !== false ? "selected" : ""}>ON (추천 · 시동 종료 직후)</option>
          <option value="0" ${ocfg.post_drive_scan === false ? "selected" : ""}>OFF</option>
        </select>
      </label>
      <label style="display:flex;flex-direction:column;gap:4px;font-size:12px;"><span>충전/오프로드 주기 로깅</span>
        <select id="obd-charging-poll">
          <option value="0" ${!ocfg.charging_poll_enabled ? "selected" : ""}>OFF (1회 스냅샷만)</option>
          <option value="1" ${ocfg.charging_poll_enabled ? "selected" : ""}>ON (오프로드 주기 기록)</option>
        </select>
      </label>
      <label style="display:flex;flex-direction:column;gap:4px;font-size:12px;"><span>주기 간격 (초, 5~120)</span>
        <input id="obd-poll-interval" type="number" min="5" max="120" step="1" value="${Number(ocfg.poll_interval_s || 15)}" style="width:100%;background:var(--surface2);color:var(--text);border:1px solid var(--border-strong);border-radius:10px;padding:10px 12px;font-size:14px;"/>
      </label>
      <label style="display:flex;flex-direction:column;gap:4px;font-size:12px;"><span>12V 저전압 보호 하한 (V)</span>
        <input id="obd-min-voltage" type="number" min="11.8" max="13.5" step="0.1" value="${Number(ocfg.min_voltage_v || 12.0).toFixed(1)}" style="width:100%;background:var(--surface2);color:var(--text);border:1px solid var(--border-strong);border-radius:10px;padding:10px 12px;font-size:14px;"/>
      </label>
      <label style="display:flex;flex-direction:column;gap:4px;font-size:12px;"><span>원본 HEX + 해독 로그 저장</span>
        <select id="obd-logging">
          <option value="1" ${ocfg.logging_enabled !== false ? "selected" : ""}>ON (JSONL.GZ 자동 저장)</option>
          <option value="0" ${ocfg.logging_enabled === false ? "selected" : ""}>OFF (저장 안 함)</option>
        </select>
      </label>
    </div>
    <div class="row-btns">
      <button type="button" class="btn primary" id="btn-obd-save">설정 저장</button>
    </div>`;

  obdCard.querySelector("#btn-obd-go-batt").onclick = () => navigateToTab("battery");
  obdCard.querySelector("#btn-obd-go-can-top").onclick = () => navigateToTab("can_lab");
  obdCard.querySelector("#btn-obd-refresh").onclick = () => loadObdStatus(true, true);
  obdCard.querySelector("#btn-obd-poll").onclick = async () => {
    try {
      const r = await api("/api/obd/poll", {});
      if(r && r.status) obdStatus = r.status;
      _syncObdTimer();
      renderBody();
      const pollMsg = r && r.usb_serial
        ? "유선 USB OBD 정밀 진단을 시작합니다 (Bus 1 무간섭)"
        : "comma power v3 하네스 OBD 정밀 진단을 시작합니다";
      showToast(r && r.ok ? pollMsg : ((r && r.error) || "실행 불가"), r && r.ok ? "ok" : "err");
      if(r && r.ok) setTimeout(() => loadObdStatus(true, false), 400);
    } catch(e) { showToast("진단 요청 실패: " + e.message, "err"); }
  };
  obdCard.querySelector("#btn-obd-save").onclick = async () => {
    try {
      const payload = {
        enabled: obdCard.querySelector("#obd-enabled").value === "1",
        post_drive_scan: obdCard.querySelector("#obd-post-drive").value === "1",
        charging_poll_enabled: obdCard.querySelector("#obd-charging-poll").value === "1",
        poll_interval_s: Number(obdCard.querySelector("#obd-poll-interval").value || 15),
        min_voltage_v: Number(obdCard.querySelector("#obd-min-voltage").value || 12.0),
        logging_enabled: obdCard.querySelector("#obd-logging").value === "1",
        usb_enabled: obdCard.querySelector("#obd-usb-enabled").value === "1",
        usb_onroad_poll: obdCard.querySelector("#obd-usb-onroad").value === "1",
        usb_live_interval_s: Number(obdCard.querySelector("#obd-usb-interval").value || 5),
        usb_port: obdCard.querySelector("#obd-usb-port").value || "",
        usb_baudrate: Number(obdCard.querySelector("#obd-usb-baud").value || 0),
      };
      const r = await api("/api/obd/config", payload);
      if(r && r.ok){ obdStatus = r; showToast("OBD 설정이 저장되었습니다", "ok"); renderTabs(); renderBody(); }
      else showToast((r && r.error) || "저장 실패", "err");
    } catch(e) { showToast("OBD 저장 실패: " + e.message, "err"); }
  };
  grid.appendChild(obdCard);

  // Card 2: EV4 Full ECU Read-Only Raw Discovery Scanner
  const ecuScan = (obdLogsData && obdLogsData.ecu_scan) || osObj.ecu_scan || {};
  const dumpList = (obdLogsData && obdLogsData.dumps) || [];
  const ecuCard = document.createElement("div");
  ecuCard.className = "card span-2";
  ecuCard.id = "obd-ecu-scan-card";
  const scanRunning = Boolean(ecuScan.running);
  const scanPct = Math.max(0, Math.min(100, Number(ecuScan.progress_pct || 0)));
  const dumpRowsHtml = dumpList.length
    ? dumpList.slice(0, 8).map(d => `<div style="display:flex;align-items:center;justify-content:space-between;gap:8px;flex-wrap:wrap;padding:8px 10px;border-radius:9px;background:var(--surface2);border:1px solid ${obdInspectName === d.name ? "var(--accent)" : "var(--border)"};font-size:12.5px;">
        <div>
          <strong>${escHtml(d.name)}</strong>
          <div class="card-desc" style="margin-top:2px;">ECU ${d.ecus_found || 0}종 · DID ${d.dids_found || 0}개 발견 · ${fmtBytes(d.size_bytes)} · ${escHtml((d.modified_at || "").replace("T", " "))}</div>
        </div>
        <div style="display:flex;gap:6px;flex-wrap:wrap;">
          <button type="button" class="btn obd-log-inspect" data-name="${escHtml(d.name)}" style="min-height:32px;padding:4px 9px;font-size:12px;">${obdInspectName === d.name ? "닫기" : "결과 보기"}</button>
          <a class="btn primary" href="/api/obd/logs/download?name=${encodeURIComponent(d.name)}" style="min-height:32px;padding:4px 9px;font-size:12px;text-decoration:none;display:inline-flex;align-items:center;">다운로드</a>
          <button type="button" class="btn danger obd-log-del" data-name="${escHtml(d.name)}" style="min-height:32px;padding:4px 9px;font-size:12px;">삭제</button>
        </div>
      </div>`).join("")
    : `<div class="card-desc" style="margin-top:8px;">아직 저장된 ECU 원본 덤프가 없습니다. 시동 OFF 직후(오프로드 전환 직후) 또는 충전 중(차량 하네스 연결)에 위 스캔 버튼을 1회 실행하면 EV4의 모든 응답 ECU/DID 원본 HEX가 저장됩니다.</div>`;
  let dumpInspectHtml = "";
  if(obdInspectData && obdInspectData.kind === "dump" && obdInspectData.dump){
    const dm = obdInspectData.dump;
    const ecus = dm.ecus || [];
    dumpInspectHtml = `<div style="margin-top:10px;padding:10px;border-radius:10px;border:1px solid var(--accent-border);background:var(--surface2);">
      <div style="font-weight:800;font-size:13px;">덤프 분석: ${escHtml(obdInspectData.name)} (ECU ${dm.ecus_found || 0}종 · DID ${dm.dids_found || 0}개 · ${dm.duration_s || 0}초)</div>
      ${ecus.length ? `<div class="tbl-wrap"><table class="tbl"><thead><tr><th>ECU</th><th>DID</th><th>길이</th><th>ASCII / 원본 HEX</th></tr></thead><tbody>
        ${ecus.map(e => (e.dids || []).map((dd, di) => `<tr>
          <td>${di === 0 ? `<strong>${escHtml(e.ecu)}</strong> ${escHtml(e.name)}` : ""}</td>
          <td style="font-family:ui-monospace,monospace;">${escHtml(dd.did)}</td>
          <td>${dd.len}B</td>
          <td style="text-align:left;font-family:ui-monospace,monospace;font-size:11px;white-space:normal;word-break:break-all;">${dd.ascii ? `<span style="color:var(--ok);font-weight:700;">[${escHtml(dd.ascii)}]</span> ` : ""}${escHtml((dd.hex || "").slice(0, 64))}${(dd.hex || "").length > 64 ? "…" : ""}</td>
        </tr>`).join("")).join("")}
      </tbody></table></div>` : `<div class="card-desc" style="margin-top:6px;">응답한 ECU가 없습니다. 오프로드 상태와 comma power v3 연결을 확인해 주세요.</div>`}
    </div>`;
  }
  const traceList = (osObj.trace && osObj.trace.length ? osObj.trace : (ecuScan.trace || []));
  const traceHtml = traceList.length
    ? `<div style="margin-top:10px;border-radius:10px;border:1px solid #1e293b;background:#0b1120;color:#cbd5e1;padding:8px 10px;font-family:ui-monospace,SFMono-Regular,Menlo,monospace;font-size:11.5px;max-height:190px;overflow-y:auto;line-height:1.55;">
      <div style="color:#94a3b8;font-weight:700;margin-bottom:4px;font-size:11px;">실시간 진행 로그 (최근 ${traceList.length}건)</div>
      ${traceList.map(tr => {
        const c = tr.level === "ok" ? "#4ade80" : (tr.level === "err" ? "#f87171" : (tr.level === "warn" ? "#fbbf24" : "#94a3b8"));
        return `<div style="color:${c};"><span style="color:#64748b;">[${escHtml(tr.t || "--:--:--")}]</span> ${escHtml(tr.msg || "")}</div>`;
      }).join("")}
    </div>`
    : "";
  ecuCard.innerHTML = `<div class="card-head">
      <div>
        <div class="card-title">🔎 EV4 전체 ECU 읽기전용 원본 스캔 (ICCU · OBC · VCU · 공조 · BMS)</div>
        <div class="card-desc">100% 읽기전용(UDS 0x22)으로 EV4 14개 ECU의 응답 가능한 모든 DID 원본 HEX를 덤프 저장합니다 (시동 OFF 직후·충전 중 실행, 약 15~30초).</div>
      </div>
      ${scanRunning
        ? `<button type="button" class="btn danger" id="btn-obd-ecu-cancel">⏹ 스캔 중지</button>`
        : `<button type="button" class="btn primary" id="btn-obd-ecu-scan" ${pollDisabled ? "disabled" : ""}>${escHtml(scanBtnLbl)}</button>`}
    </div>
    ${scanRunning || ecuScan.error || ecuScan.last_file ? `<div style="margin-top:10px;padding:9px 11px;border-radius:10px;border:1px solid ${ecuScan.error ? "var(--danger)" : "var(--border)"};background:var(--surface2);">
      <div style="display:flex;justify-content:space-between;gap:8px;font-size:12.5px;font-weight:700;flex-wrap:wrap;">
        <span style="color:${ecuScan.error && !scanRunning ? "var(--danger)" : "var(--text)"};">${scanRunning ? `스캔 진행중: ${escHtml(ecuScan.current_ecu || "-")}${ecuScan.current_did ? ` · ${escHtml(ecuScan.current_did)}` : ""} (${ecuScan.ecu_index || 0}/${ecuScan.ecu_total || 14} · 조회 ${ecuScan.probed || 0})` : (ecuScan.error ? `오류: ${escHtml(ecuScan.error)}` : `최근 완료: ${escHtml(ecuScan.last_file)} (ECU ${ecuScan.last_ecus_found || 0}종 · DID ${ecuScan.last_dids_found || 0}개)`)}</span>
        <span style="color:var(--accent);">${scanRunning ? `${scanPct}% · 발견 ${ecuScan.found || 0}` : ""}</span>
      </div>
      ${scanRunning ? `<div style="height:7px;background:var(--surface);border-radius:999px;overflow:hidden;margin-top:7px;border:1px solid var(--border);"><div style="height:100%;width:${scanPct}%;background:var(--accent);transition:width .25s;"></div></div>` : ""}
    </div>` : ""}
    ${traceHtml}
    <div style="display:flex;flex-direction:column;gap:7px;margin-top:10px;">${dumpRowsHtml}</div>
    ${dumpInspectHtml}`;
  const btnScanStart = ecuCard.querySelector("#btn-obd-ecu-scan");
  if(btnScanStart){
    btnScanStart.onclick = async () => {
      try {
        const r = await api("/api/obd/ecu_scan", {action: "start"});
        if(r && r.ecu_scan){
          if(!obdLogsData) obdLogsData = {};
          obdLogsData.ecu_scan = r.ecu_scan;
          if(obdStatus) obdStatus.ecu_scan = r.ecu_scan;
          if(obdStatus && r.ecu_scan.trace) obdStatus.trace = r.ecu_scan.trace;
        }
        _syncObdTimer();
        renderBody();
        showToast(r && r.ok ? "EV4 전체 ECU 읽기전용 원본 스캔을 시작했습니다" : ((r && r.error) || "스캔 시작 실패"), r && r.ok ? "ok" : "err");
        if(r && r.ok) setTimeout(() => loadObdStatus(true, false), 350);
      } catch(e) { showToast("스캔 시작 실패: " + e.message, "err"); }
    };
  }
  const btnScanCancel = ecuCard.querySelector("#btn-obd-ecu-cancel");
  if(btnScanCancel){
    btnScanCancel.onclick = async () => {
      try {
        const r = await api("/api/obd/ecu_scan", {action: "cancel"});
        if(r && r.ecu_scan && obdStatus) obdStatus.ecu_scan = r.ecu_scan;
        showToast("스캔 중지를 요청했습니다", "ok");
        setTimeout(() => loadObdStatus(true, false), 350);
      } catch(e) { showToast("중지 실패: " + e.message, "err"); }
    };
  }
  ecuCard.querySelectorAll(".obd-log-inspect").forEach(b => { b.onclick = () => inspectObdLogFile(b.getAttribute("data-name")); });
  ecuCard.querySelectorAll(".obd-log-del").forEach(b => { b.onclick = () => deleteObdLogFile(b.getAttribute("data-name")); });
  grid.appendChild(ecuCard);

  // Card 3: OBD Session Time-Series Logger (Raw HEX + Decoded JSONL.GZ)
  const lgInfo = (obdLogsData && obdLogsData.logger) || osObj.logger || {};
  const sessList = (obdLogsData && obdLogsData.sessions) || [];
  const logCard = document.createElement("div");
  logCard.className = "card span-2";
  logCard.id = "obd-logs-card";
  const sessRowsHtml = sessList.length
    ? sessList.slice(0, 15).map(s => `<div style="display:flex;align-items:center;justify-content:space-between;gap:8px;flex-wrap:wrap;padding:8px 10px;border-radius:9px;background:var(--surface2);border:1px solid ${obdInspectName === s.name ? "var(--accent)" : "var(--border)"};font-size:12.5px;">
        <div>
          <strong>${escHtml(s.name)}</strong>${s.active ? ' <span style="color:var(--ok);font-weight:800;">● 녹화중</span>' : ""}
          <div class="card-desc" style="margin-top:2px;">${fmtBytes(s.size_bytes)} · ${escHtml((s.modified_at || "").replace("T", " "))}</div>
        </div>
        <div style="display:flex;gap:6px;flex-wrap:wrap;">
          <button type="button" class="btn obd-log-inspect" data-name="${escHtml(s.name)}" style="min-height:32px;padding:4px 9px;font-size:12px;">${obdInspectName === s.name ? "닫기" : "요약 보기"}</button>
          <a class="btn primary" href="/api/obd/logs/download?name=${encodeURIComponent(s.name)}" style="min-height:32px;padding:4px 9px;font-size:12px;text-decoration:none;display:inline-flex;align-items:center;">다운로드</a>
          ${!s.active ? `<button type="button" class="btn danger obd-log-del" data-name="${escHtml(s.name)}" style="min-height:32px;padding:4px 9px;font-size:12px;">삭제</button>` : ""}
        </div>
      </div>`).join("")
    : `<div class="card-desc" style="margin-top:8px;">아직 저장된 OBD 시계열 세션 로그가 없습니다. 오프로드(주행 종료 직후 · 충전 중 · 정차)에서 comma power v3 직결 OBD가 조회되면 원본 HEX + 해독값이 <code>.jsonl.gz</code>로 자동 저장됩니다.</div>`;
  let sessInspectHtml = "";
  if(obdInspectData && obdInspectData.kind === "session"){
    const si = obdInspectData;
    const stD = si.start || {};
    const enD = si.end || {};
    sessInspectHtml = `<div style="margin-top:10px;padding:10px;border-radius:10px;border:1px solid var(--accent-border);background:var(--surface2);">
      <div style="font-weight:800;font-size:13px;">세션 요약: ${escHtml(si.name)} (${si.records || 0}레코드 · 원본 ${si.raw_frames || 0}프레임 · ${escHtml(fmtDur(si.duration_s || 0))})</div>
      <div class="tbl-wrap"><table class="tbl"><tbody>
        <tr><td>SOC · 잔여 에너지</td><td>${stD.soc_pct != null ? stD.soc_pct + "%" : "-"} → ${enD.soc_pct != null ? enD.soc_pct + "%" : "-"} · 잔여 ${enD.remaining_kwh != null ? enD.remaining_kwh + " kWh" : "-"}</td></tr>
        <tr><td>SOH · 셀 최대 편차</td><td>${enD.soh_pct != null ? enD.soh_pct + "%" : "-"} · 최대 Δ ${si.max_cell_diff_mv || 0} mV (${enD.cells_populated || 0}셀)</td></tr>
        <tr><td>온도 범위 · 절연저항</td><td>${si.temp_min_c != null ? si.temp_min_c + "°C" : "-"} ~ ${si.temp_max_c != null ? si.temp_max_c + "°C" : "-"} · 절연 ${enD.isolation_kohm != null ? enD.isolation_kohm + " kΩ" : "-"}</td></tr>
        <tr><td>수신 원본 DID</td><td style="font-family:ui-monospace,monospace;font-size:11.5px;white-space:normal;text-align:left;">${escHtml((si.dids_seen || []).join(", ") || "-")}</td></tr>
      </tbody></table></div>
    </div>`;
  }
  logCard.innerHTML = `<div class="card-head">
      <div>
        <div class="card-title">💾 OBD 시계열 원본 · 해독 로거 (${sessList.length}/${(obdLogsData && obdLogsData.max_sessions) || 60}세션 · ${fmtBytes(obdLogsData && obdLogsData.total_bytes)})</div>
        <div class="card-desc">오프로드 하네스 OBD 수신 시 원본 UDS HEX + 해독값을 <code>/data/community/obd_logs/*.jsonl.gz</code>로 자동 저장하고, 주행 리포트에도 SOH·TPMS 요약을 결합합니다.</div>
      </div>
      <span class="val-badge" style="color:${lgInfo.recording ? "var(--ok)" : "var(--muted)"};">${lgInfo.recording ? `● 녹화중 (${lgInfo.records || 0})` : "대기중"}</span>
    </div>
    ${lgInfo.recording ? `<div class="banner" style="margin-top:8px;">녹화 중: <code>${escHtml(lgInfo.filename || "")}</code> · ${lgInfo.records || 0}레코드 / 원본 ${lgInfo.raw_frames || 0}프레임 (${fmtBytes(lgInfo.size_bytes)})</div>` : ""}
    <div style="display:flex;flex-direction:column;gap:7px;margin-top:10px;">${sessRowsHtml}</div>
    ${sessInspectHtml}`;
  logCard.querySelectorAll(".obd-log-inspect").forEach(b => { b.onclick = () => inspectObdLogFile(b.getAttribute("data-name")); });
  logCard.querySelectorAll(".obd-log-del").forEach(b => { b.onclick = () => deleteObdLogFile(b.getAttribute("data-name")); });
  grid.appendChild(logCard);

  // Card 4: Harness OBD & Full-CAN Collection Guide
  const guideCard = document.createElement("div");
  guideCard.className = "card span-2";
  guideCard.innerHTML = `<div class="card-head">
      <div>
        <div class="card-title">수집 구조 · 안전 정책</div>
        <div class="card-desc">주행 중 전체 CAN(rlog) + 오프로드 하네스 OBD(SOH·93셀·14개 ECU)로 블루투스 동글 없이 모든 데이터를 확보합니다.</div>
      </div>
      <button type="button" class="btn" id="btn-obd-go-can">🔬 CAN 분석으로 이동 →</button>
    </div>
    <div class="tbl-wrap"><table class="tbl"><tbody>
      <tr><td>주행 중 전체 CAN</td><td style="white-space:normal;text-align:left;">Bus 0(265종)·Bus 1(73종)·Bus 2(251종) 원시 CAN-FD가 <code>rlog</code>에 자동 기록되며, <b>[CAN 분석]</b> 탭에서 해독·분석합니다</td></tr>
      <tr><td>오프로드 하네스 OBD</td><td style="white-space:normal;text-align:left;"><code>comma power v3</code> 직결로 주행 종료 직후·충전 중·정차 시 14개 ECU(BMS·ICCU·VCU·TPMS·HVAC 등)를 안전하게 수집합니다</td></tr>
      <tr><td>이중 안전 잠금</td><td style="white-space:normal;text-align:left;">주행 중 OBD 전환 원천 차단(TTL 리스) + UDS <code>0x22</code> 읽기전용 화이트리스트(쓰기·DTC 삭제·리셋 불가)</td></tr>
    </tbody></table></div>`;
  guideCard.querySelector("#btn-obd-go-can").onclick = () => navigateToTab("can_lab");
  grid.appendChild(guideCard);

  root.appendChild(grid);
}

function renderHudTab(root){
  const grid = document.createElement("div");
  grid.className = "grid";
  if(!hudData || !hudData.config){
    const c = document.createElement("div");
    c.className = "card span-2";
    c.textContent = "외부 HUD 정보를 불러오는 중...";
    grid.appendChild(c);
    root.appendChild(grid);
    return;
  }

  const cfg = hudData.config;
  const st = hudData.status || {};
  const fwTag = st.firmware ? (" (" + escHtml(st.firmware) + ")") : "";
  const fpsTag = (st.live_fps && st.live_fps > 0) ? (" · 실측 " + st.live_fps + " FPS") : "";
  const paceTag = st.pacing_mode ? (" [" + escHtml(st.pacing_mode) + "]") : "";
  const connText = st.connected
    ? (escHtml(st.product || "TURZX 9.2") + fwTag + " 연결됨" + paceTag + fpsTag + " · 렌더 " + (st.render_ms || 0) + "ms · USB " + (st.usb_ms || 0) + "ms · " + (st.frames_sent || 0) + " 프레임")
    : "TURZX USB 미연결 (연결 전에도 아래 실시간 미리보기로 1~6페이지 확인 가능)";
  const eb = st.ev4_batt || {};
  const battLine = (eb.soc_pct != null)
    ? ("EV4 배터리: " + (eb.start_soc_pct != null ? eb.start_soc_pct + "% → " : "") + eb.soc_pct + "%"
      + (eb.used_soc_pct != null ? " (사용 " + eb.used_soc_pct + "%)" : "")
      + (eb.dte_km != null ? " · 잔여 " + eb.dte_km + "km" : "")
      + (eb.temp_c != null ? " · " + eb.temp_c + "°C" : "")
      + (eb.aux_12v != null ? " · 12V " + eb.aux_12v + "V" : ""))
    : (eb.aux_12v != null ? ("차량 12V: " + eb.aux_12v + "V · EV4 BMS 수신 대기") : "");

  const ea = st.ev4_adas || {};
  const eaRr = ea.rear_radar || {};
  const eaL = eaRr.left || {};
  const eaR = eaRr.right || {};
  const eaAd = ea.adasis || {};
  const eaLc = ea.lane_cam || {};
  const eaGps = ea.gps || {};
  const eaTbt = ea.tbt || {};
  const ns = st.navi_source || {};
  const naviLine = "내비 우선순위: " + (ns.label || "미수신")
    + (ns.road_limit_kph ? (" · 제한 " + ns.road_limit_kph + "km/h") : "")
    + " · 카메라 자동감속 " + (ns.auto_decel_enabled === false ? "OFF" : "ON")
    + " · 2순위 순정백업 " + (ns.stock_backup_enabled === false ? "OFF" : "ON");
  const ndaIfTxt = (ns.broadcast_ifaces && ns.broadcast_ifaces.length) ? ns.broadcast_ifaces.join(", ") : "-";
  const ndaGwTxt = (ns.broadcast_gateways && ns.broadcast_gateways.length) ? (" / GW " + ns.broadcast_gateways.join(",")) : "";
  const ndaProtoTag = ns.protocol === "carrotlink" ? "CarrotLink" : (ns.protocol === "nda" ? "NDA" : "외부내비");
  const dualCntTxt = "NDA " + (ns.nda_rx_packets || 0) + " / Carrot " + (ns.carrot_rx_packets || 0) + "패킷";
  const emptyTag = (ns.nda_empty_packets || 0) > 0 ? (" · 빈패킷 " + ns.nda_empty_packets) : "";
  const ndaDiagLine = ns.nda_connected
    ? ("외부내비 수신중 [" + ndaProtoTag + "]: " + (ns.remote_ip || "-") + " · " + dualCntTxt + emptyTag
      + (ns.last_rx_age_s != null ? (" (" + ns.last_rx_age_s + "s 전)") : "")
      + (ns.ext_road_name ? (" · " + ns.ext_road_name) : "")
      + (ns.fallback_reason && ns.fallback_reason !== "ok" ? (" · " + ns.fallback_reason) : ""))
    : ("외부내비 대기 (" + dualCntTxt + emptyTag + " · 2899/3843·7705/7706 · 탐색 " + ndaIfTxt + ndaGwTxt + ")");
  const ndaRawLine = ns.last_raw_preview ? ("최근 수신 패킷: " + ns.last_raw_preview) : "";
  const fmtSide = (s) => s.far_approach ? "25m+접근!" : (s.receding ? "추월멀어짐" : (s.dist_m > 0 ? s.dist_m + "m" : "안전"));
  const adasCamTxt = (eaAd.cam_speed_kph
    ? (" · 카메라 " + eaAd.cam_speed_kph + "km/h " + Math.round(eaAd.cam_dist_m || 0) + "m" + (eaAd.cam_is_rear ? "(후방)" : "") + (eaAd.cam_confirmed ? "(순정확인)" : ""))
    : "")
    + (eaAd.bump_dist_m ? (" · 방지턱 " + Math.round(eaAd.bump_dist_m) + "m") : "");
  const adasSecTxt = eaAd.section_active && eaAd.section_speed_kph
    ? (" · 구간 " + eaAd.section_speed_kph + "km/h"
      + (eaAd.section_avg_kph ? (" 평균" + Math.round(eaAd.section_avg_kph)) : "")
      + (eaAd.section_bank_s > 0.2 ? (" 여유+" + eaAd.section_bank_s + "s") : ""))
    : "";
  const laneTxt = eaLc.lane_pos_label
    ? (" · 차로 " + eaLc.lane_pos_label)
    : (eaAd.map_lane_count ? (" · 지도 " + eaAd.map_lane_count + "차로") : "");
  const tbtModeTag = eaTbt.mode === "carplay" ? "카플레이" : (eaTbt.mode === "adasis" ? "경로" : "순정");
  const tbtDistTxt = eaTbt.dist_m > 0 ? (" " + Math.round(eaTbt.dist_m) + "m") : "";
  const tbtTxt = eaTbt.active
    ? (tbtModeTag + " " + (eaTbt.label || eaTbt.code || "") + tbtDistTxt)
    : (eaTbt.received ? ((eaTbt.code || "") + " " + (eaTbt.label || "") + " (" + (eaTbt.rx_count || 0) + "건)") : "미수신(목적지 안내 대기)");
  const gpsTxt = eaGps.valid ? (" · GPS 수신(" + Number(eaGps.heading_deg || 0).toFixed(0) + "°)") : "";
  const adasLine = "후측방 L:" + fmtSide(eaL) + " / R:" + fmtSide(eaR)
    + laneTxt
    + " · ADASIS " + (eaAd.available ? ("제한 " + (eaAd.speed_limit_kph || "-") + "km/h(MS" + (eaAd.map_source || 0) + ")" + adasCamTxt + adasSecTxt + (eaAd.curve_preview_kph ? " · 커브 " + eaAd.curve_preview_kph + "km/h" : "")) : "대기")
    + " · TBT: " + tbtTxt + gpsTxt;

  const headCard = document.createElement("div");
  headCard.className = "card span-2";
  headCard.innerHTML = `<div class="switch-row">
    <div>
      <div class="card-title">TURZX 9.2" 외부 USB HUD (1920 × 462)</div>
      <div class="card-key">${connText}</div>
      ${battLine ? '<div class="card-key" style="color:var(--accent)">' + escHtml(battLine) + "</div>" : ""}
      <div class="card-key" style="color:var(--ok)">${escHtml(naviLine)}</div>
      <div class="card-key" style="color:var(--text-sub)">${escHtml(ndaDiagLine)}</div>
      ${ndaRawLine ? '<div class="card-key" style="color:var(--text-sub);font-family:monospace;font-size:11px;word-break:break-all">' + escHtml(ndaRawLine) + "</div>" : ""}
      <div class="card-key" style="color:var(--text-sub)">${escHtml(adasLine)}</div>
      <div class="card-desc">초경량 2.5D 벡터 렌더러 · 리틀 코어 고정 · OFF/미연결 시 CPU 0% · 오프로드 30초 후 자동 절전</div>
    </div>
    <button class="toggle ${cfg.enabled ? "on" : ""}" id="hud-enable-btn" aria-label="외부 HUD 활성화"></button>
  </div>${st.last_error ? '<div class="banner warn" style="margin-top:10px">' + escHtml(st.last_error) + "</div>" : ""}`;
  headCard.querySelector("#hud-enable-btn").onclick = () => saveHud({enabled: !cfg.enabled}, !cfg.enabled ? "외부 HUD가 켜졌습니다" : "외부 HUD가 꺼졌습니다");
  grid.appendChild(headCard);

  const pageCard = document.createElement("div");
  pageCard.className = "card span-2";
  const pages = [
    {id:1, title:"1 · 주행 HUD", sub:"속도 · NDA · 신호등 · 2.5D 경로 · TPMS"},
    {id:2, title:"2 · 조향 튜닝", sub:"조향 매칭 · 개입토크 · 10초 조향 파형"},
    {id:3, title:"3 · 가감속 (SCC)", sub:"정차·차간·커브 매칭 · 10초 가감속 파형"},
    {id:4, title:"4 · 주행 리포트", sub:"속도대별 진동/편향 · 실시간 AI 튜닝 힌트"},
    {id:5, title:"5 · EV4 배터리", sub:"HV SOC · 입출력 kW · 모듈 온도 · 93셀 편차"},
    {id:6, title:"6 · 셀 전압 상세", sub:"개별 셀 전압 매트릭스 · 평균 대비 mV · 4모듈 진단"},
  ];
  pageCard.innerHTML = `<div class="card-title">화면 페이지 즉시 전환</div>
    <div class="card-desc">TURZX 9.2" 디스플레이에 표시할 페이지를 실시간으로 전환합니다.</div>
    <div class="page-cards" id="hud-pages"></div>`;
  const pBox = pageCard.querySelector("#hud-pages");
  pages.forEach(p => {
    const b = document.createElement("button");
    b.className = "page-btn" + (Number(cfg.page) === p.id ? " active" : "");
    b.innerHTML = `<div class="pt">${p.title}</div><div class="ps">${p.sub}</div>`;
    b.onclick = () => saveHud({page: p.id}, p.title + " 화면으로 전환됨");
    pBox.appendChild(b);
  });
  grid.appendChild(pageCard);

  const prevCard = document.createElement("div");
  prevCard.className = "card span-2";
  prevCard.innerHTML = `<div class="card-head">
      <div><div class="card-title">실시간 HUD 화면 미리보기</div><div class="card-desc">현재 선택된 페이지(${cfg.page}페이지)와 테마가 실제 1920 × 462 해상도로 생성됩니다.</div></div>
      <div class="row-btns" style="margin-top:0">
        <a class="btn ok" href="/hud" target="_blank" style="text-decoration:none">무선 전체화면 HUD (/hud)</a>
        <button class="btn" id="btn-hud-ref">미리보기 갱신</button>
        <button class="btn ${hudAutoPreview ? "primary" : ""}" id="btn-hud-auto">${hudAutoPreview ? "자동갱신 ON (2초)" : "자동갱신 OFF"}</button>
      </div>
    </div>
    <div class="hud-preview-box"><img class="hud-preview-img" id="hud-prev-img" src="/api/hud/preview.jpg?t=${hudPreviewTs}" alt="TURZX HUD 미리보기"></div>`;
  const prevImg = prevCard.querySelector("#hud-prev-img");
  let prevRetried = false;
  prevImg.onerror = () => {
    if(prevRetried) return;
    prevRetried = true;
    setTimeout(() => {
      if(activeTab === "hud") prevImg.src = "/api/hud/preview.jpg?t=" + Date.now();
    }, 600);
  };
  prevCard.querySelector("#btn-hud-ref").onclick = () => {
    prevRetried = false;
    hudPreviewTs = Date.now();
    prevImg.src = "/api/hud/preview.jpg?t=" + hudPreviewTs;
  };
  prevCard.querySelector("#btn-hud-auto").onclick = () => {
    hudAutoPreview = !hudAutoPreview;
    if(timers._hudAuto){ clearInterval(timers._hudAuto); timers._hudAuto = null; }
    if(hudAutoPreview){
      timers._hudAuto = setInterval(() => {
        if(activeTab !== "hud"){ clearInterval(timers._hudAuto); timers._hudAuto = null; return; }
        const im = document.getElementById("hud-prev-img");
        if(im) im.src = "/api/hud/preview.jpg?t=" + Date.now();
      }, 2000);
    }
    renderBody();
  };
  grid.appendChild(prevCard);

  const dispCard = document.createElement("div");
  dispCard.className = "card";
  dispCard.innerHTML = `<div class="card-title">화면 테마 · 밝기 · FPS</div>
    <div class="card-desc">자동 테마는 주간(07~19시) 화이트 · 야간 다크로 자동 전환됩니다.</div>
    <div class="mini-lbl">화면 테마</div>
    <div class="choices" id="hud-themes"></div>
    <div class="mini-lbl">주사율 (FPS)</div>
    <div class="choices" id="hud-fps"></div>
    <div class="card-head" style="margin-top:14px">
      <div class="mini-lbl" style="margin:0">화면 밝기</div>
      <span class="val-badge" id="hud-br-badge">${cfg.brightness}%</span>
    </div>`;
  const tBox = dispCard.querySelector("#hud-themes");
  [["dark", "다크 테마"], ["light", "화이트 (주간)"], ["auto", "주·야간 자동"]].forEach(([tid, tlbl]) => {
    const b = document.createElement("button");
    b.type = "button";
    b.className = "choice-btn" + (cfg.theme === tid ? " active" : "");
    b.textContent = tlbl;
    b.onclick = () => saveHud({theme: tid}, "테마: " + tlbl);
    tBox.appendChild(b);
  });
  const fBox = dispCard.querySelector("#hud-fps");
  [10, 15, 20, 0].forEach(fv => {
    const b = document.createElement("button");
    b.type = "button";
    b.className = "choice-btn" + (Number(cfg.fps) === fv ? " active" : "");
    b.textContent = fv === 0 ? "실시간 MAX (ACK)" : (fv + " FPS" + (fv === 15 ? " (권장)" : ""));
    b.onclick = () => saveHud({fps: fv}, fv === 0 ? "실시간 MAX (ACK 동기화 · 정차/고온 자동절전) 적용" : ("주사율 " + fv + " FPS 적용"));
    fBox.appendChild(b);
  });
  const brBadge = dispCard.querySelector("#hud-br-badge");
  let curBr = Number(cfg.brightness);
  mountStepper(dispCard, {
    keyId: "hud:brightness",
    min: 10,
    max: 100,
    baseStep: 5,
    def: 80,
    unit: "%",
    disabled: false,
    getValue: () => curBr,
    onApply: (rounded) => {
      curBr = rounded;
      cfg.brightness = rounded;
      brBadge.textContent = rounded + "%";
      clearTimeout(timers._hudBr);
      timers._hudBr = setTimeout(() => saveHud({brightness: rounded}, "밝기 " + rounded + "% 적용"), 160);
    },
  });
  grid.appendChild(dispCard);

  const optCard = document.createElement("div");
  optCard.className = "card";
  optCard.innerHTML = `<div class="card-title">화면 편의 설정</div>
    <div style="display:flex;flex-direction:column;gap:14px;margin-top:12px">
      <div class="switch-row">
        <div><div class="card-title" style="font-size:14px">180° 화면 상하 반전</div><div class="card-desc">USB-C 케이블 방향이 반대일 때 화면을 뒤집습니다</div></div>
        <button class="toggle ${cfg.rotate_180 ? "on" : ""}" id="hud-rot-btn"></button>
      </div>
      <div class="switch-row">
        <div><div class="card-title" style="font-size:14px">기어 P 주차 시 주행 요약 자동 표시</div><div class="card-desc">P단 전환 또는 시동 OFF 직후 30초간 이번 주행 요약을 표시</div></div>
        <button class="toggle ${cfg.auto_park_summary ? "on" : ""}" id="hud-park-btn"></button>
      </div>
      <div class="switch-row">
        <div><div class="card-title" style="font-size:14px">오프로드(실내) 테스트 출력</div><div class="card-desc">시동 OFF·실내 전원 상태에서도 USB HUD 화면을 켜서 바로 테스트합니다</div></div>
        <button class="toggle ${cfg.offroad_output ? "on" : ""}" id="hud-offroad-btn"></button>
      </div>
    </div>`;
  optCard.querySelector("#hud-rot-btn").onclick = () => saveHud({rotate_180: !cfg.rotate_180}, "화면 회전 설정 변경됨");
  optCard.querySelector("#hud-park-btn").onclick = () => saveHud({auto_park_summary: !cfg.auto_park_summary}, "P단 주행요약 설정 변경됨");
  optCard.querySelector("#hud-offroad-btn").onclick = () => saveHud({offroad_output: !cfg.offroad_output}, !cfg.offroad_output ? "오프로드 테스트 출력 켜짐" : "오프로드 테스트 출력 꺼짐");
  grid.appendChild(optCard);

  root.appendChild(grid);
}

let canLabCatalog = null;
let canLabStatus = null;
let canLabSubTab = "diff"; // diff | catalog | snapshot
let canLabPreset = "driver_door";
let canLabCustomLabel = "";
let canLabIgnoreCrc = true;
let canLabCatFilter = "all";
let canLabBusFilter = "all";
let canLabStatusFilter = "all";
let canLabQuery = "";

function stopCanLabPoll(){
  if(timers._canPoll){
    clearInterval(timers._canPoll);
    timers._canPoll = null;
  }
}

function startCanLabPoll(){
  stopCanLabPoll();
  timers._canPoll = setInterval(async () => {
    if(activeTab !== "can_lab"){
      stopCanLabPoll();
      return;
    }
    try{
      const prevMode = canLabStatus ? canLabStatus.mode : "idle";
      const prevRunning = Boolean(canLabStatus && canLabStatus.running);
      const st = await api("/api/can_lab/status");
      canLabStatus = st;
      if(prevRunning && !st.running){
        stopCanLabPoll();
        if(st.error){
          showToast(st.error, "err");
        }else if(prevMode === "baseline"){
          showToast(st.status_msg || "기준선 캡처 완료", st.baseline_frames > 0 ? "ok" : "err");
        }else if(prevMode === "action"){
          showToast(st.status_msg || "Bit-Diff 완료", (st.diff_total_hits || 0) > 0 ? "ok" : "");
        }else if(prevMode === "snapshot"){
          showToast(st.status_msg || "실시간 버스 스냅샷 완료", "ok");
        }
      }
      if(activeTab === "can_lab") renderBody();
    }catch(_e){
      stopCanLabPoll();
    }
  }, 350);
}

async function loadCanLab(silent){
  try{
    const [cat, st] = await Promise.all([
      api("/api/can_lab/catalog"),
      api("/api/can_lab/status"),
    ]);
    canLabCatalog = cat;
    canLabStatus = st;
    if(st && st.running) startCanLabPoll();
    if(activeTab === "can_lab") renderBody();
  }catch(e){
    if(!silent) showToast("CAN 분석 데이터 로드 실패: " + e.message, "err");
  }
}

async function canLabStartBaseline(){
  const presets = (canLabCatalog && canLabCatalog.presets) || [];
  const p = presets.find(x => x.id === canLabPreset);
  const label = (canLabPreset === "custom" ? canLabCustomLabel.trim() : "") || (p ? p.label : "자유 실험");
  try{
    canLabStatus = await api("/api/can_lab/diff/baseline", {
      preset_id: canLabPreset,
      label,
      duration_s: 2.0,
      ignore_crc_cnt: canLabIgnoreCrc,
    });
    startCanLabPoll();
    renderBody();
  }catch(e){
    showToast("기준선 캡처 시작 실패: " + e.message, "err");
  }
}

async function canLabStartAction(){
  try{
    canLabStatus = await api("/api/can_lab/diff/action", {
      duration_s: 3.5,
      ignore_crc_cnt: canLabIgnoreCrc,
    });
    startCanLabPoll();
    renderBody();
  }catch(e){
    showToast("조작 캡처 시작 실패: " + e.message, "err");
  }
}

async function canLabStartSnapshot(){
  try{
    canLabStatus = await api("/api/can_lab/snapshot", {duration_s: 2.0});
    startCanLabPoll();
    renderBody();
  }catch(e){
    showToast("스냅샷 시작 실패: " + e.message, "err");
  }
}

async function canLabCancel(){
  try{
    canLabStatus = await api("/api/can_lab/cancel", {});
    stopCanLabPoll();
    renderBody();
  }catch(e){
    showToast("취소 실패: " + e.message, "err");
  }
}

async function canLabSaveDiscovery(hit, ch){
  const presets = (canLabCatalog && canLabCatalog.presets) || [];
  const p = presets.find(x => x.id === canLabPreset);
  const defLabel = (canLabStatus && canLabStatus.experiment_label) || (p ? p.label : "발견 신호");
  const label = prompt("확정 저장할 신호 이름을 입력하세요:", defLabel);
  if(!label || !label.trim()) return;
  const notes = prompt("메모 (선택, 예: 열림=0x04 / 닫힘=0x00):", `${ch.before_hex} -> ${ch.after_hex} (${ch.returned ? "순간버튼" : "상태유지"})`) || "";
  try{
    await api("/api/can_lab/discovery", {
      bus: hit.bus,
      addr: hit.addr,
      label: label.trim(),
      category: (p && p.category) || hit.category || "body",
      preset: canLabPreset,
      byte: ch.byte,
      bits: ch.bits || [],
      mask_hex: ch.mask_hex || "",
      before_hex: ch.before_hex || "",
      after_hex: ch.after_hex || "",
      notes: notes.trim(),
    });
    showToast("확정 신호 저장 완료 (/data/ev4_can_discoveries.json)", "ok");
    await loadCanLab(true);
  }catch(e){
    showToast("저장 실패: " + e.message, "err");
  }
}

async function canLabDeleteDiscovery(id){
  if(!confirm("이 저장된 발견 신호를 삭제할까요?")) return;
  try{
    await api("/api/can_lab/discovery/delete", {id});
    showToast("삭제되었습니다", "ok");
    await loadCanLab(true);
  }catch(e){
    showToast("삭제 실패: " + e.message, "err");
  }
}

function canLabExportJson(){
  if(!canLabCatalog) return;
  const blob = new Blob([JSON.stringify({
    exported_at: new Date().toISOString(),
    summary: canLabCatalog.summary,
    discoveries: canLabCatalog.discoveries || [],
    top_correlations: canLabCatalog.top_correlations || [],
    entries: canLabCatalog.entries || [],
  }, null, 2)], {type: "application/json"});
  const url = URL.createObjectURL(blob);
  const a = document.createElement("a");
  a.href = url;
  a.download = "ev4_can_catalog_discoveries.json";
  document.body.appendChild(a);
  a.click();
  a.remove();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
}

function _canStatusBadge(st){
  const map = {
    decoded: ["해독완료", "var(--ok-soft)", "var(--ok)", "var(--ok-border)"],
    correlated: ["자동상관", "#ede9fe", "#6d28d9", "#c4b5fd"],
    partial: ["부분/DBC", "var(--accent-soft)", "var(--accent)", "var(--accent-border)"],
    candidate: ["확장후보", "var(--warn-soft)", "#92400e", "var(--warn-border)"],
    undecoded: ["미해독", "var(--surface2)", "var(--text-sub)", "var(--border-strong)"],
    static: ["고정패딩", "var(--surface2)", "var(--muted)", "var(--border)"],
  };
  const m = map[st] || map.undecoded;
  return `<span style="display:inline-block;padding:2px 7px;border-radius:999px;font-size:11px;font-weight:800;background:${m[1]};color:${m[2]};border:1px solid ${m[3]};white-space:nowrap;">${m[0]}</span>`;
}

function _renderCanCatalogRows(box){
  if(!box || !canLabCatalog) return;
  const entries = canLabCatalog.entries || [];
  const cats = canLabCatalog.categories || [];
  const catMap = {};
  cats.forEach(c => { catMap[c.id] = c; });
  const q = canLabQuery.trim().toLowerCase();
  const filtered = entries.filter(e => {
    if(canLabCatFilter !== "all" && e.category !== canLabCatFilter) return false;
    if(canLabBusFilter !== "all" && String(e.bus) !== canLabBusFilter) return false;
    if(canLabStatusFilter === "user_disc"){
      if(!e.user_discoveries || !e.user_discoveries.length) return false;
    }else if(canLabStatusFilter !== "all" && e.status !== canLabStatusFilter){
      return false;
    }
    if(q){
      const hay = [
        "b" + e.bus,
        e.addr_hex || "",
        e.name || "",
        e.dbc_name || "",
        e.desc || "",
        e.collision_note || "",
        ...(e.correlations || []).map(c => (c.gt_label || "") + " " + (c.gt || "")),
        ...(e.user_discoveries || []).map(d => (d.label || "") + " " + (d.notes || "")),
      ].join(" ").toLowerCase();
      if(!hay.includes(q)) return false;
    }
    return true;
  });

  if(!filtered.length){
    box.innerHTML = `<div class="card-desc" style="padding:14px 4px;">조건에 맞는 CAN ID가 없습니다.</div>`;
    return;
  }

  const shown = filtered.slice(0, 140);
  const rows = shown.map(e => {
    const cm = catMap[e.category] || {short: e.category, color: "#64748b"};
    const crcTxt = e.has_crc16 ? `<span style="font-family:ui-monospace,monospace;font-size:11px;color:var(--ok);font-weight:700;">CRC ${escHtml(e.crc16_xor)}</span>` : "";
    const cntTxt = e.counter ? `<span style="font-family:ui-monospace,monospace;font-size:11px;color:var(--muted);">CNT[${e.counter.byte}]+${e.counter.stride}</span>` : "";
    const colHtml = e.collision_note ? `<div style="font-size:11px;color:#b45309;margin-top:3px;font-weight:700;">⚠ 충돌주의: ${escHtml(e.collision_note)}</div>` : "";
    const corrHtml = (e.correlations && e.correlations.length)
      ? `<div style="font-size:11.5px;color:#6d28d9;margin-top:3px;font-weight:700;">★ 상관: ${e.correlations.slice(0, 2).map(c => `dat[${c.byte}](${escHtml(c.dtype)}) ↔ ${escHtml(c.gt_label)} r=${c.r > 0 ? "+" : ""}${c.r}`).join(" · ")}</div>`
      : "";
    const udHtml = (e.user_discoveries && e.user_discoveries.length)
      ? `<div style="font-size:11.5px;color:var(--ok);margin-top:3px;font-weight:800;">✓ 내 확정: ${e.user_discoveries.map(d => `${escHtml(d.label)} (dat[${d.byte}] ${escHtml(d.mask_hex)})`).join(", ")}</div>`
      : "";
    return `<div style="padding:10px 12px;border-radius:11px;border:1px solid var(--border);background:var(--surface2);margin-bottom:8px;">
      <div style="display:flex;align-items:center;justify-content:space-between;gap:8px;flex-wrap:wrap;">
        <div style="display:flex;align-items:center;gap:6px;flex-wrap:wrap;">
          <span style="padding:2px 7px;border-radius:6px;font-size:11px;font-weight:800;background:#0f172a;color:#fff;font-family:ui-monospace,monospace;">B${e.bus}</span>
          <span style="font-family:ui-monospace,monospace;font-weight:800;font-size:14px;color:var(--text);">${escHtml(e.addr_hex)}</span>
          <span style="font-weight:700;font-size:13px;color:var(--text);">${escHtml(e.name)}</span>
          <span style="padding:2px 7px;border-radius:999px;font-size:10.5px;font-weight:800;background:${cm.color}18;color:${cm.color};">${escHtml(cm.short)}</span>
        </div>
        <div style="display:flex;align-items:center;gap:6px;flex-wrap:wrap;">
          ${_canStatusBadge(e.status)}
          <span style="font-size:11.5px;font-weight:700;color:var(--text-sub);font-variant-numeric:tabular-nums;">${e.length}B · ${Number(e.hz || 0).toFixed(1)}Hz · 변동 ${e.changing_bytes}/${e.length}</span>
        </div>
      </div>
      <div class="card-desc" style="margin-top:4px;">${escHtml(e.desc || "")} ${crcTxt} ${cntTxt}</div>
      ${colHtml}${corrHtml}${udHtml}
    </div>`;
  }).join("");

  box.innerHTML = `<div style="font-size:12px;color:var(--muted);font-weight:700;margin-bottom:8px;">검색 결과 ${filtered.length}종${filtered.length > shown.length ? ` (상위 ${shown.length}종 표시 — 검색어로 좁혀보세요)` : ""}</div>${rows}`;
}

function renderCanLabTab(root){
  if(!canLabCatalog){
    loadCanLab(true);
    const c = document.createElement("div");
    c.className = "card";
    c.textContent = "EV4 CAN 카탈로그 및 실시간 탐지기를 불러오는 중...";
    root.appendChild(c);
    return;
  }
  const grid = document.createElement("div");
  grid.className = "grid";
  const cat = canLabCatalog;
  const st = canLabStatus || {};
  const sum = cat.summary || {};
  const stU = sum.status_unique || {};
  const discList = cat.discoveries || [];

  // Top Sub-tab Switcher & Summary Card
  const topCard = document.createElement("div");
  topCard.className = "card span-2";
  topCard.innerHTML = `<div class="card-head">
      <div>
        <div class="card-title">Kia EV4 하네스 전체 CAN-FD 분석 · 실시간 Bit-Diff 탐지기</div>
        <div class="card-desc">Bus 0(ECAN ${sum.bus0_count || 0}) · Bus 1(ACAN ${sum.bus1_count || 0}) · Bus 2(카메라원천 ${sum.bus2_camera_origin_count || 0}) — 평상시 CPU 부하 0% (실험 중에만 소켓 열림)</div>
      </div>
      <div style="display:flex;gap:6px;flex-wrap:wrap;">
        <button class="btn" id="can-btn-refresh">새로고침</button>
        <button class="btn" id="can-btn-export">JSON 내보내기</button>
      </div>
    </div>
    <div class="kpi-grid">
      <div class="stat-box"><div class="stat-k">고유 원천 CAN 스트림</div><div class="stat-v">${sum.unique_source_streams || (cat.entries || []).length}종</div><div class="stat-sub">전체 쌍 ${sum.total_bus_addr_pairs || "-"}개</div></div>
      <div class="stat-box"><div class="stat-k">해독완료 · 자동상관</div><div class="stat-v" style="color:var(--ok);">${stU.decoded || 0} / <span style="color:#6d28d9;">+${stU.correlated || 0}</span></div><div class="stat-sub">CRC-16 증명 ${sum.crc16_proven_count || 0}종</div></div>
      <div class="stat-box"><div class="stat-k">내 확정 발견 라벨</div><div class="stat-v" style="color:var(--accent);">${discList.length}건</div><div class="stat-sub">/data 영구 보존</div></div>
    </div>
    <div class="choices" style="margin-top:12px;">
      <button class="choice-btn ${canLabSubTab === "diff" ? "active" : ""}" data-sub="diff">실시간 Bit-Diff 찾기</button>
      <button class="choice-btn ${canLabSubTab === "catalog" ? "active" : ""}" data-sub="catalog">전체 카탈로그 (${sum.unique_source_streams || (cat.entries || []).length}종)</button>
      <button class="choice-btn ${canLabSubTab === "snapshot" ? "active" : ""}" data-sub="snapshot">실시간 버스 스냅샷</button>
    </div>`;
  topCard.querySelector("#can-btn-refresh").onclick = () => loadCanLab(false);
  topCard.querySelector("#can-btn-export").onclick = canLabExportJson;
  topCard.querySelectorAll("[data-sub]").forEach(btn => {
    btn.onclick = () => {
      canLabSubTab = btn.getAttribute("data-sub");
      renderBody();
    };
  });
  grid.appendChild(topCard);

  // === SUB-TAB 1: Guided 2-Phase Real-Time Bit-Diff Finder ===
  if(canLabSubTab === "diff"){
    const presets = cat.presets || [];
    const curPreset = presets.find(p => p.id === canLabPreset) || presets[0] || {id: "custom", label: "자유 실험", hint: ""};
    const running = Boolean(st.running);
    const pct = (running && st.duration_s > 0) ? Math.min(100, Math.round((st.elapsed_s / st.duration_s) * 100)) : 0;

    const ctrlCard = document.createElement("div");
    ctrlCard.className = "card span-2";
    ctrlCard.innerHTML = `<div class="card-head">
        <div>
          <div class="card-title">정차 5분 "눌러서 찾기" — 2단계 Bit-Diff 탐지</div>
          <div class="card-desc">1단계(기준선 2초)에서 움직이는 시계·노이즈 비트를 자동 마스킹 제거한 뒤, 2단계(조작 3.5초)에서 새로 바뀐 순수 스위치 비트만 찾아냅니다.</div>
        </div>
        <span class="val-badge ${running ? "changed" : ""}">${running ? (st.mode === "baseline" ? "1단계 녹화중" : "2단계 조작감지") : (st.baseline_ready ? "기준선 준비됨" : "대기중")}</span>
      </div>
      <div class="mini-lbl">1) 찾을 기능 선택</div>
      <div class="unit-chips" id="can-preset-chips">
        ${presets.map(p => `<button class="unit-chip ${p.id === canLabPreset ? "active" : ""}" data-pid="${escHtml(p.id)}" ${running ? "disabled" : ""}>${escHtml(p.label)}</button>`).join("")}
      </div>
      ${canLabPreset === "custom" ? `<div style="margin-top:8px;"><input type="text" id="can-custom-lbl" value="${escHtml(canLabCustomLabel)}" placeholder="찾을 조작 이름 입력 (예: 충전구 열기, 통풍시트)" style="width:100%;padding:9px 12px;border-radius:10px;border:1px solid var(--border-strong);background:var(--surface2);color:var(--text);font-size:13px;"></div>` : ""}
      <div class="banner" style="margin-top:10px;">${escHtml(curPreset.hint || "")}</div>
      <div class="switch-row" style="margin-top:10px;">
        <div><div style="font-size:13px;font-weight:700;">CRC-16 · 롤링 카운터 자동 제외</div><div class="card-desc">체크섬·카운터 바이트를 걸러내 순수 스위치 비트만 깔끔하게 표시합니다</div></div>
        <button class="toggle ${canLabIgnoreCrc ? "on" : ""}" id="can-crc-toggle" ${running ? "disabled" : ""}></button>
      </div>
      <div class="row-btns">
        <button class="btn primary" id="can-start-base" ${running ? "disabled" : ""}>1단계 · 기준선 캡처 (2초)</button>
        <button class="btn ${st.baseline_ready && !running ? "ok" : ""}" id="can-start-act" ${(running || !st.baseline_ready) ? "disabled" : ""}>2단계 · 조작 캡처 (3.5초)</button>
        ${running ? `<button class="btn danger" id="can-cancel-btn">취소</button>` : ""}
      </div>
      <div style="margin-top:10px;padding:10px 12px;border-radius:10px;border:1px solid var(--border);background:var(--surface2);">
        <div style="display:flex;justify-content:space-between;align-items:center;gap:8px;font-size:12.5px;font-weight:700;">
          <span>${escHtml(st.status_msg || "차량 IG-ON 정차 상태에서 1단계 기준선 캡처를 누르세요.")}</span>
          ${running ? `<span style="color:var(--accent);font-variant-numeric:tabular-nums;">${Number(st.remaining_s || 0).toFixed(1)}s 남음</span>` : ""}
        </div>
        ${running ? `<div style="height:8px;background:var(--surface);border-radius:999px;overflow:hidden;margin-top:8px;border:1px solid var(--border);"><div style="height:100%;width:${pct}%;background:var(--accent);transition:width .25s linear;"></div></div>` : ""}
        ${st.error ? `<div style="color:var(--danger);font-size:12px;font-weight:700;margin-top:6px;">${escHtml(st.error)}</div>` : ""}
        ${st.baseline_ready ? `<div class="card-desc" style="margin-top:4px;">기준선 스냅샷: ${st.baseline_ids}개 ID · ${st.baseline_frames}프레임 (${st.baseline_age_s != null ? st.baseline_age_s + "초 전" : ""})</div>` : ""}
      </div>`;
    ctrlCard.querySelectorAll("[data-pid]").forEach(btn => {
      btn.onclick = () => {
        canLabPreset = btn.getAttribute("data-pid");
        renderBody();
      };
    });
    const cinp = ctrlCard.querySelector("#can-custom-lbl");
    if(cinp) cinp.oninput = (ev) => { canLabCustomLabel = ev.target.value; };
    ctrlCard.querySelector("#can-crc-toggle").onclick = () => {
      canLabIgnoreCrc = !canLabIgnoreCrc;
      renderBody();
    };
    ctrlCard.querySelector("#can-start-base").onclick = canLabStartBaseline;
    ctrlCard.querySelector("#can-start-act").onclick = canLabStartAction;
    const cbtn = ctrlCard.querySelector("#can-cancel-btn");
    if(cbtn) cbtn.onclick = canLabCancel;
    grid.appendChild(ctrlCard);

    // Diff results card
    const hits = st.diff_hits || [];
    const resCard = document.createElement("div");
    resCard.className = "card span-2";
    resCard.innerHTML = `<div class="card-head">
        <div>
          <div class="card-title">Bit-Diff 분석 결과 (${hits.length}개 후보 ID)</div>
          <div class="card-desc">신규 이벤트 ID와 1~4비트 깔끔한 스위치 변화가 최상단에 자동 정렬됩니다.</div>
        </div>
      </div>
      <div id="can-diff-results" style="margin-top:10px;"></div>`;
    const rbox = resCard.querySelector("#can-diff-results");
    if(!hits.length){
      rbox.innerHTML = `<div class="card-desc">아직 Bit-Diff 결과가 없습니다. 위에서 1단계 기준선 → 2단계 조작 캡처를 실행해보세요.</div>`;
    }else{
      hits.forEach((hit, hIdx) => {
        const card = document.createElement("div");
        card.style.cssText = "padding:11px 12px;border-radius:11px;border:1px solid var(--border-strong);background:var(--surface2);margin-bottom:9px;";
        const badge = hit.is_new_event_id
          ? `<span style="padding:2px 8px;border-radius:999px;font-size:11px;font-weight:800;background:#ede9fe;color:#6d28d9;border:1px solid #c4b5fd;">신규 이벤트 ID</span>`
          : (hit.total_changed_bits <= 4
            ? `<span style="padding:2px 8px;border-radius:999px;font-size:11px;font-weight:800;background:var(--ok-soft);color:var(--ok);border:1px solid var(--ok-border);">핵심 스위치 후보 (${hit.total_changed_bits}bit)</span>`
            : `<span style="padding:2px 8px;border-radius:999px;font-size:11px;font-weight:800;background:var(--warn-soft);color:#92400e;border:1px solid var(--warn-border);">다중 변화 (${hit.total_changed_bits}bit)</span>`);
        card.innerHTML = `<div style="display:flex;justify-content:space-between;align-items:center;gap:8px;flex-wrap:wrap;">
            <div style="display:flex;align-items:center;gap:6px;flex-wrap:wrap;">
              <span style="padding:2px 7px;border-radius:6px;font-size:11px;font-weight:800;background:#0f172a;color:#fff;font-family:ui-monospace,monospace;">B${hit.bus}</span>
              <span style="font-family:ui-monospace,monospace;font-weight:800;font-size:15px;">${escHtml(hit.addr_hex)}</span>
              <span style="font-weight:700;font-size:13px;">${escHtml(hit.name)}</span>
              ${badge}
            </div>
            <span style="font-size:11.5px;color:var(--muted);">${hit.length}B · 기준 ${hit.baseline_frames}f / 조작 ${hit.action_frames}f</span>
          </div>
          ${hit.desc ? `<div class="card-desc" style="margin-top:4px;">${escHtml(hit.desc)}</div>` : ""}
          <div class="can-chg-list" style="margin-top:8px;display:flex;flex-direction:column;gap:6px;"></div>`;
        const clist = card.querySelector(".can-chg-list");
        (hit.changes || []).slice(0, 6).forEach((ch, cIdx) => {
          const row = document.createElement("div");
          row.style.cssText = "display:flex;align-items:center;justify-content:space-between;gap:8px;flex-wrap:wrap;padding:7px 9px;border-radius:8px;background:var(--surface);border:1px solid var(--border);font-size:12px;";
          const bitTxt = ch.bits && ch.bits.length ? `bit ${ch.bits.join(",")}` : "전체 프레임";
          const retTxt = hit.is_new_event_id ? "이벤트 송출" : (ch.returned ? "순간버튼(복귀)" : "상태유지(토글)");
          row.innerHTML = `<div style="font-family:ui-monospace,monospace;">
              <strong>dat[${ch.byte}]</strong> (${escHtml(bitTxt)}, mask ${escHtml(ch.mask_hex)}) :
              <span style="color:var(--muted);">${escHtml(ch.before_hex)}</span> → <strong style="color:var(--accent);">${escHtml(ch.after_hex)}</strong>
              <span style="font-family:inherit;font-size:11px;color:var(--text-sub);margin-left:6px;">[${retTxt}]</span>
            </div>
            <button class="btn primary" style="min-height:32px;padding:4px 10px;font-size:12px;" data-save="${hIdx}-${cIdx}">확정 저장</button>`;
          row.querySelector("[data-save]").onclick = () => canLabSaveDiscovery(hit, ch);
          clist.appendChild(row);
        });
        rbox.appendChild(card);
      });
    }
    grid.appendChild(resCard);
  }

  // === SUB-TAB 2: Full 359+ EV4 CAN Catalog & Auto-Correlation Explorer ===
  if(canLabSubTab === "catalog"){
    const corrs = cat.top_correlations || [];
    if(corrs.length){
      const corCard = document.createElement("div");
      corCard.className = "card span-2";
      corCard.innerHTML = `<div class="card-head">
          <div>
            <div class="card-title">자동 상관분석(|r| ≥ 0.85) 신규 발굴 후보 Top ${Math.min(12, corrs.length)}</div>
            <div class="card-desc">실주행 로그에서 미해독 바이트를 14개 기준 신호(차속·토크·유압·배터리 kW 등)와 자동 매칭한 결과입니다.</div>
          </div>
        </div>
        <div class="tbl-wrap"><table class="tbl"><thead><tr><th>Bus/ID</th><th>바이트·타입</th><th>매칭 기준 신호</th><th>상관계수 r</th><th>범위</th></tr></thead><tbody>
          ${corrs.slice(0, 12).map(c => `<tr>
            <td style="font-family:ui-monospace,monospace;font-weight:800;">B${c.bus} ${escHtml(c.addr_hex)}</td>
            <td style="font-family:ui-monospace,monospace;">dat[${c.byte}] ${escHtml(c.dtype)}</td>
            <td>${escHtml(c.gt_label)}</td>
            <td style="font-weight:800;color:#6d28d9;">${c.r > 0 ? "+" : ""}${c.r}</td>
            <td style="font-family:ui-monospace,monospace;font-size:11.5px;">${c.min}..${c.max}</td>
          </tr>`).join("")}
        </tbody></table></div>`;
      grid.appendChild(corCard);
    }

    const catCard = document.createElement("div");
    catCard.className = "card span-2";
    const cats = cat.categories || [];
    catCard.innerHTML = `<div class="card-head">
        <div>
          <div class="card-title">EV4 전체 CAN-FD 7대 카테고리 탐색기</div>
          <div class="card-desc">스캔 기준: ${escHtml(cat.generated_at || "-")} · ${(cat.corpus && cat.corpus.scanned_segments) || 0}개 세그먼트 (${(cat.corpus && cat.corpus.scanned_duration_s) || 0}초)</div>
        </div>
      </div>
      <div class="search-row" style="margin-top:10px;margin-bottom:8px;">
        <input type="search" id="can-cat-search" value="${escHtml(canLabQuery)}" placeholder="CAN ID(0x362), 이름, 신호명, 충돌, 상관신호 검색...">
      </div>
      <div class="unit-chips" id="can-cat-chips" style="margin-bottom:8px;">
        <button class="unit-chip ${canLabCatFilter === "all" ? "active" : ""}" data-cat="all">전체</button>
        ${cats.map(c => `<button class="unit-chip ${canLabCatFilter === c.id ? "active" : ""}" data-cat="${escHtml(c.id)}">${escHtml(c.short)} (${(sum.categories_unique && sum.categories_unique[c.id]) || 0})</button>`).join("")}
      </div>
      <div style="display:flex;gap:8px;flex-wrap:wrap;margin-bottom:10px;">
        <div class="unit-chips">
          <span class="unit-lbl">버스</span>
          ${[["all","전체"],["0","Bus 0"],["1","Bus 1"],["2","Bus 2"]].map(([v, l]) => `<button class="unit-chip ${canLabBusFilter === v ? "active" : ""}" data-bus="${v}">${l}</button>`).join("")}
        </div>
        <div class="unit-chips">
          <span class="unit-lbl">상태</span>
          ${[["all","전체"],["decoded","해독완료"],["correlated","자동상관"],["undecoded","미해독"],["user_disc","내 확정"]].map(([v, l]) => `<button class="unit-chip ${canLabStatusFilter === v ? "active" : ""}" data-st="${v}">${l}</button>`).join("")}
        </div>
      </div>
      <div id="can-cat-list"></div>`;
    const listBox = catCard.querySelector("#can-cat-list");
    _renderCanCatalogRows(listBox);
    catCard.querySelector("#can-cat-search").oninput = (ev) => {
      canLabQuery = ev.target.value;
      _renderCanCatalogRows(listBox);
    };
    catCard.querySelectorAll("[data-cat]").forEach(btn => {
      btn.onclick = () => {
        canLabCatFilter = btn.getAttribute("data-cat");
        renderBody();
      };
    });
    catCard.querySelectorAll("[data-bus]").forEach(btn => {
      btn.onclick = () => {
        canLabBusFilter = btn.getAttribute("data-bus");
        renderBody();
      };
    });
    catCard.querySelectorAll("[data-st]").forEach(btn => {
      btn.onclick = () => {
        canLabStatusFilter = btn.getAttribute("data-st");
        renderBody();
      };
    });
    grid.appendChild(catCard);
  }

  // === SUB-TAB 3: Real-Time Bus Snapshot & Saved Discoveries ===
  if(canLabSubTab === "snapshot"){
    const running = Boolean(st.running);
    const snap = st.snapshot;
    const snapCard = document.createElement("div");
    snapCard.className = "card span-2";
    snapCard.innerHTML = `<div class="card-head">
        <div>
          <div class="card-title">실시간 EV4 CAN 버스 스냅샷 (IG-ON / Bus 1 생존 진단)</div>
          <div class="card-desc">지금 내 EV4 하네스로 들어오는 모든 Bus 0/1/2 CAN ID와 실시간 주기(Hz)·최신 바이트를 2초간 측정합니다.</div>
        </div>
        <button class="btn primary" id="can-snap-btn" ${running ? "disabled" : ""}>${running ? "수집 중..." : "2초 실시간 스냅샷"}</button>
      </div>
      ${snap ? `<div class="banner ${snap.bus1_alive ? "" : "warn"}" style="margin-top:10px;">
        <strong>${escHtml(snap.ig_state)}</strong> · 시각 ${escHtml(snap.captured_at)} · 총 ${snap.total_frames}프레임 / 고유 ${snap.unique_ids}종 (Bus0: ${snap.bus0_ids} · Bus1: ${snap.bus1_ids} · Bus2 CAM: ${snap.bus2_cam_ids})
      </div>
      <div class="tbl-wrap" style="max-height:380px;overflow:auto;"><table class="tbl"><thead><tr><th>Bus/ID</th><th>길이·Hz</th><th>변동</th><th>이름</th><th>최신 HEX</th></tr></thead><tbody>
        ${(snap.items || []).slice(0, 180).map(it => `<tr>
          <td style="font-family:ui-monospace,monospace;font-weight:800;white-space:nowrap;">B${it.bus} ${escHtml(it.addr_hex)}</td>
          <td style="white-space:nowrap;">${it.length}B · ${it.hz}Hz</td>
          <td>${it.changing_bytes}/${it.length}</td>
          <td>${escHtml(it.name)}</td>
          <td style="font-family:ui-monospace,monospace;font-size:11px;color:var(--text-sub);">${escHtml((it.last_hex || "").slice(0, 32))}${(it.last_hex || "").length > 32 ? "…" : ""}</td>
        </tr>`).join("")}
      </tbody></table></div>` : `<div class="card-desc" style="margin-top:10px;">[2초 실시간 스냅샷]을 누르면 현재 차량에서 살아있는 모든 CAN ID를 즉시 확인합니다.</div>`}`;
    snapCard.querySelector("#can-snap-btn").onclick = canLabStartSnapshot;
    grid.appendChild(snapCard);
  }

  // Always show user's persistently saved discoveries at the bottom
  const discCard = document.createElement("div");
  discCard.className = "card span-2";
  discCard.innerHTML = `<div class="card-head">
      <div>
        <div class="card-title">내가 확정 저장한 EV4 CAN 발견 목록 (${discList.length}건)</div>
        <div class="card-desc">Git 업데이트에도 지워지지 않는 영구 파일(${escHtml(cat.discoveries_path || "/data/ev4_can_discoveries.json")})에 보관됩니다.</div>
      </div>
    </div>
    <div id="can-saved-list" style="margin-top:8px;"></div>`;
  const sbox = discCard.querySelector("#can-saved-list");
  if(!discList.length){
    sbox.innerHTML = `<div class="card-desc">아직 저장된 발견 신호가 없습니다. Bit-Diff에서 찾은 신호의 [확정 저장]을 누르면 여기에 기록됩니다.</div>`;
  }else{
    discList.forEach(d => {
      const row = document.createElement("div");
      row.style.cssText = "display:flex;justify-content:space-between;align-items:center;gap:8px;flex-wrap:wrap;padding:9px 11px;border-radius:10px;border:1px solid var(--border);background:var(--surface2);margin-bottom:7px;";
      row.innerHTML = `<div>
          <div style="font-weight:800;font-size:13.5px;">B${d.bus} <span style="font-family:ui-monospace,monospace;">${escHtml(d.addr_hex)}</span> · ${escHtml(d.label)}</div>
          <div class="card-desc" style="margin-top:2px;">dat[${d.byte}] mask ${escHtml(d.mask_hex || "-")} (${escHtml(d.before_hex || "")} → ${escHtml(d.after_hex || "")}) · ${escHtml(d.notes || "")} · ${escHtml(d.saved_at || "")}</div>
        </div>
        <button class="btn danger" style="min-height:34px;padding:4px 10px;font-size:12px;" data-del="${escHtml(d.id)}">삭제</button>`;
      row.querySelector("[data-del]").onclick = () => canLabDeleteDiscovery(d.id);
      sbox.appendChild(row);
    });
  }
  grid.appendChild(discCard);

  root.appendChild(grid);
}

function renderBody(){
  const prevAgyInp = document.getElementById("agy-chat-input");
  const hadAgyFocus = Boolean(prevAgyInp && document.activeElement === prevAgyInp);
  const agySelStart = hadAgyFocus ? prevAgyInp.selectionStart : null;
  const agySelEnd = hadAgyFocus ? prevAgyInp.selectionEnd : null;
  if(prevAgyInp) agyUi.chatDraft = prevAgyInp.value;

  const root = document.getElementById("app");
  root.innerHTML = "";
  if(!state) return;
  const sr = document.getElementById("search-row");
  const isTuningTab = ["lane_ot","scc_v3","steer","sound_ui","lat_extra"].includes(activeTab);
  if(sr) sr.style.display = (isTuningTab || settingQuery.trim()) ? "flex" : "none";
  if(settingQuery.trim()){
    renderSearchResults(root);
    return;
  }
  if(activeTab === "lane_ot"){
    renderStructuredTab(root, "lane_ot", "차선변경 · 스마트 추월 · IC 진출 (EV4)");
  }else if(activeTab === "scc_v3"){
    renderStructuredTab(root, "scc_v3", "가감속 · 차간거리 · 신호등 안전 (EV4)");
  }else if(activeTab === "steer" || activeTab === "steer_ui"){
    renderStructuredTab(root, "steer", "조향 감각 · E2E 차선 중앙 (EV4)");
  }else if(activeTab === "sound_ui"){
    renderStructuredTab(root, "sound_ui", "콤마4 소리 · 화면 · 편의 · 계기판");
  }else if(activeTab === "report"){
    renderReportTab(root);
  }else if(activeTab === "agy_live"){
    renderAgyLiveTab(root);
    if(hadAgyFocus){
      const nextAgyInp = document.getElementById("agy-chat-input");
      if(nextAgyInp){
        nextAgyInp.focus();
        if(agySelStart !== null && agySelEnd !== null){
          try{ nextAgyInp.setSelectionRange(agySelStart, agySelEnd); }catch(_e){}
        }
      }
    }
  }else if(activeTab === "battery"){
    renderBatteryTab(root);
  }else if(activeTab === "obd_diag" || activeTab === "obd_bt"){
    renderObdTab(root);
  }else if(activeTab === "hud"){
    renderHudTab(root);
  }else if(activeTab === "can_lab"){
    renderCanLabTab(root);
  }else if(activeTab === "base_backup" || activeTab === "settings" || activeTab === "backup"){
    renderBaseBackupTab(root);
  }else if(activeTab === "terminal"){
    renderTerminalTab(root);
  }else if(activeTab === "device"){
    renderDeviceTab(root);
  }else if(activeTab === "lat_extra"){
    const b = document.createElement("div");
    b.className = "banner";
    b.style.marginBottom = "12px";
    b.textContent = "안내: 토크 조향 차량 전용 설정입니다. (EV4는 각도제어 차량으로 조향·차선중앙 탭을 사용합니다)";
    root.appendChild(b);
    renderGroupGrid(root, "lat_torque_v4", "토크 조향 (lat_torque_v4)");
  }
}

async function loadDiskBreakdown(notify){
  try{
    const r = await api("/api/storage/breakdown");
    if(r && r.ok){
      diskBreakdown = r;
      if(state && state.system){
        state.system.storage = {
          free_gb: r.free_gb, used_gb: r.used_gb, total_gb: r.total_gb,
          free_pct: r.free_pct, used_pct: r.used_pct,
        };
        renderHeader();
      }
      if(activeTab === "device") renderBody();
      if(notify) showToast("디스크 용량 분석을 갱신했습니다", "ok");
    }
  }catch(e){
    if(notify) showToast("용량 분석 실패: " + e.message, "err");
  }
}

async function runDiskAction(action, confirmMsg, extra){
  if(confirmMsg && !confirm(confirmMsg)) return;
  try{
    const r = await api("/api/action", Object.assign({action}, extra || {}));
    if(r && r.storage) diskBreakdown = r.storage;
    showToast((r && r.message) || "정리 완료", "ok");
    await loadState(false);
    await loadDiskBreakdown(false);
  }catch(e){
    showToast("정리 실패: " + e.message, "err");
  }
}

async function loadTerminalData(fetchSsh){
  try{
    const tasks = [api("/api/terminal/state").then(r => { if(r && r.ok) termState = r; }).catch(() => {})];
    if(fetchSsh) tasks.push(api("/api/ssh_keys").then(r => { if(r && r.ok) sshKeyState = r; }).catch(() => {}));
    await Promise.all(tasks);
    if(activeTab === "terminal"){
      renderBody();
      const scr = document.getElementById("term-screen");
      if(scr) scr.scrollTop = scr.scrollHeight;
      if(termState && termState.running && !timers._termPoll){
        timers._termPoll = setInterval(() => {
          if(activeTab !== "terminal" || !(termState && termState.running)){
            clearInterval(timers._termPoll); timers._termPoll = null; return;
          }
          loadTerminalData(false);
        }, 800);
      }else if((!termState || !termState.running) && timers._termPoll){
        clearInterval(timers._termPoll); timers._termPoll = null;
      }
    }
  }catch(_e){}
}

function renderTerminalTab(root){
  if(!termState) loadTerminalData(true);
  const grid = document.createElement("div");
  grid.className = "grid";
  const ts = termState || {cwd: "/data/openpilot", running: false, is_onroad: false, entries: [], commands: []};
  const onroad = Boolean((state && state.device && state.device.onroad) || ts.is_onroad);

  // Card 1: Interactive Web Terminal + Quick npilot CLI buttons
  const tCard = document.createElement("div");
  tCard.className = "card span-2";
  const quickButtons = [
    ["status", [], "📊 상태 요약"],
    ["disk", [], "💾 디스크 분석"],
    ["disk", ["clean", "--caches-only"], "🧹 캐시 정리"],
    ["obd", ["status"], "📡 OBD 상태"],
    ["logs", ["--errors", "--lines", "30"], "⚠️ 에러 로그"],
    ["git", ["status"], "🌿 Git 상태"],
    ["__tmux__", [], "📺 openpilot 콘솔"],
    ["restart", ["web"], "🔄 웹 재시작"],
  ];
  const entriesHtml = (ts.entries || []).map(en =>
    `<div class="term-entry ${escHtml(en.kind || "out")}">${escHtml(en.text || "")}</div>`
  ).join("") || `<div class="term-entry info">준비됨 — 위 빠른 버튼을 누르거나 아래에 명령을 입력하세요.</div>`;

  tCard.innerHTML = `<div class="card-head">
      <div>
        <div class="card-title">💻 웹 터미널 &amp; npilot 전용 CLI</div>
        <div class="card-desc">작업 폴더: <code>${escHtml(ts.cwd || "-")}</code> · ${ts.running ? "실행 중: " + escHtml(ts.active_command || "") : (onroad ? "주행 중 안전 잠금 (npilot 진단 명령만 허용)" : "오프로드 전체 쉘 사용 가능")}</div>
      </div>
      <span class="val-badge" style="color:${ts.running ? "var(--accent)" : (onroad ? "var(--warn)" : "var(--ok)")}">${ts.running ? "실행 중" : (onroad ? "읽기전용" : "준비됨")}</span>
    </div>
    ${onroad ? `<div class="banner warn" style="margin-top:8px">주행 중(Onroad)에는 임의 bash 명령이 잠깁니다. <code>npilot status / disk / obd / logs / git</code> 같은 진단 명령만 실행할 수 있습니다.</div>` : ""}
    <div class="term-chips">
      ${quickButtons.map((qb, idx) => `<button type="button" class="term-chip" data-qb="${idx}">${qb[2]}</button>`).join("")}
    </div>
    <div class="term-screen" id="term-screen">${entriesHtml}</div>
    <div class="term-input-row">
      <input type="text" id="term-cmd-input" placeholder="${onroad ? "예: npilot status, npilot disk" : "예: npilot status, df -h, git log -n 5"}" autocomplete="off" autocapitalize="off" spellcheck="false">
      <button type="button" class="btn primary" id="btn-term-run" style="flex-shrink:0">실행</button>
    </div>
    <div class="row-btns">
      <button type="button" class="btn danger" id="btn-term-ctrlc" ${ts.running ? "" : "disabled"}>⏹ Ctrl+C</button>
      <button type="button" class="btn" id="btn-term-clear">🧹 화면 지우기</button>
      <button type="button" class="btn" id="btn-term-refresh">↻ 새로고침</button>
    </div>`;

  tCard.querySelectorAll(".term-chip").forEach(btn => {
    btn.onclick = async () => {
      const qb = quickButtons[Number(btn.getAttribute("data-qb"))];
      try{
        let r;
        if(qb[0] === "__tmux__"){
          r = await api("/api/terminal/tmux", {session: "comma"});
        }else{
          r = await api("/api/terminal/command", {command: qb[0], args: qb[1]});
        }
        if(r && r.state) termState = r.state;
        renderBody();
        const scr = document.getElementById("term-screen");
        if(scr) scr.scrollTop = scr.scrollHeight;
      }catch(e){
        showToast(e.message || "명령 실행 실패", "err");
        loadTerminalData(false);
      }
    };
  });

  const inp = tCard.querySelector("#term-cmd-input");
  const runTyped = async () => {
    const cmd = (inp.value || "").trim();
    if(!cmd) return;
    termHistory = termHistory.filter(x => x !== cmd);
    termHistory.unshift(cmd);
    if(termHistory.length > 30) termHistory.length = 30;
    termHistIdx = -1;
    try{ localStorage.setItem("npilot_term_hist", JSON.stringify(termHistory)); }catch(_e){}
    inp.value = "";
    try{
      const r = await api("/api/terminal/exec", {command: cmd});
      if(r && r.state) termState = r.state;
      renderBody();
      const scr = document.getElementById("term-screen");
      if(scr) scr.scrollTop = scr.scrollHeight;
      if(termState && termState.running) loadTerminalData(false);
    }catch(e){
      showToast(e.message || "실행 실패", "err");
      loadTerminalData(false);
    }
  };
  tCard.querySelector("#btn-term-run").onclick = runTyped;
  inp.onkeydown = (e) => {
    if(e.key === "Enter"){ e.preventDefault(); runTyped(); }
    else if(e.key === "ArrowUp"){
      if(termHistory.length){
        e.preventDefault();
        termHistIdx = Math.min(termHistory.length - 1, termHistIdx + 1);
        inp.value = termHistory[termHistIdx] || "";
      }
    }else if(e.key === "ArrowDown"){
      if(termHistIdx >= 0){
        e.preventDefault();
        termHistIdx--;
        inp.value = termHistIdx >= 0 ? (termHistory[termHistIdx] || "") : "";
      }
    }
  };
  tCard.querySelector("#btn-term-ctrlc").onclick = async () => {
    try{ const r = await api("/api/terminal/interrupt", {}); showToast(r.message || "중지 신호 전송", "ok"); loadTerminalData(false); }
    catch(e){ showToast(e.message, "err"); }
  };
  tCard.querySelector("#btn-term-clear").onclick = async () => {
    try{ const r = await api("/api/terminal/clear", {}); if(r && r.state) termState = r.state; renderBody(); }
    catch(e){ showToast(e.message, "err"); }
  };
  tCard.querySelector("#btn-term-refresh").onclick = () => loadTerminalData(true);
  grid.appendChild(tCard);

  // Card 2: GitHub SSH Key Management (carrot ssh_keys style)
  const sk = sshKeyState || {ssh_enabled: false, username: "", key_count: 0, keys_preview: []};
  const sCard = document.createElement("div");
  sCard.className = "card span-2";
  sCard.innerHTML = `<div class="switch-row">
      <div>
        <div class="card-title">🔑 SSH 접속 &amp; GitHub 공개키 관리</div>
        <div class="card-desc">GitHub 사용자 아이디로 공개 SSH 키를 불러와 콤마4에 등록합니다 (Tailscale SSH 별도 유지).</div>
      </div>
      <button type="button" class="toggle ${sk.ssh_enabled ? "on" : ""}" id="ssh-enable-toggle" aria-label="SSH 활성화"></button>
    </div>
    <div style="display:flex;gap:8px;margin-top:12px;flex-wrap:wrap">
      <input type="text" id="ssh-gh-user" value="${escHtml(sk.username || "")}" placeholder="GitHub 아이디 (예: surfiex)" style="flex:1;min-width:180px">
      <button type="button" class="btn primary" id="btn-ssh-add">키 등록 · 갱신</button>
      <button type="button" class="btn danger" id="btn-ssh-rm" ${sk.key_count ? "" : "disabled"}>키 삭제</button>
    </div>
    <div class="card-desc" style="margin-top:8px">등록된 공개키: <strong>${sk.key_count || 0}개</strong>${sk.username ? " (" + escHtml(sk.username) + ")" : ""}</div>
    ${(sk.keys_preview && sk.keys_preview.length) ? `<pre class="log-box" style="max-height:110px">${escHtml(sk.keys_preview.join("\n"))}</pre>` : ""}`;
  sCard.querySelector("#ssh-enable-toggle").onclick = async () => {
    try{
      const r = await api("/api/ssh_keys", {action: "toggle", enabled: !sk.ssh_enabled});
      if(r && r.ok){ sshKeyState = r; showToast(r.ssh_enabled ? "SSH 켜짐" : "SSH 꺼짐", "ok"); renderBody(); }
    }catch(e){ showToast(e.message, "err"); }
  };
  sCard.querySelector("#btn-ssh-add").onclick = async () => {
    const u = (sCard.querySelector("#ssh-gh-user").value || "").trim();
    if(!u){ showToast("GitHub 아이디를 입력하세요", "err"); return; }
    try{
      const r = await api("/api/ssh_keys", {action: "add", username: u});
      if(r && r.ok){ sshKeyState = r; showToast(`SSH 공개키 ${r.key_count}개 등록 완료`, "ok"); renderBody(); }
    }catch(e){ showToast(e.message || "키 등록 실패", "err"); }
  };
  sCard.querySelector("#btn-ssh-rm").onclick = async () => {
    if(!confirm("등록된 GitHub SSH 키를 삭제할까요?")) return;
    try{
      const r = await api("/api/ssh_keys", {action: "remove"});
      if(r && r.ok){ sshKeyState = r; showToast("GitHub SSH 키가 삭제되었습니다", "ok"); renderBody(); }
    }catch(e){ showToast(e.message, "err"); }
  };
  grid.appendChild(sCard);

  root.appendChild(grid);
}

let deferredPwaPrompt = null;
const isStandalonePwa = (window.matchMedia && window.matchMedia("(display-mode: standalone)").matches) || window.navigator.standalone === true;
if(!isStandalonePwa){
  const installBtn = document.getElementById("btn-pwa-install");
  window.addEventListener("beforeinstallprompt", (e) => {
    e.preventDefault();
    deferredPwaPrompt = e;
    if(installBtn) installBtn.style.display = "inline-flex";
  });
  window.addEventListener("appinstalled", () => {
    deferredPwaPrompt = null;
    if(installBtn) installBtn.style.display = "none";
    showToast("홈 화면 앱으로 설치되었습니다", "ok");
  });
  if(installBtn && /Android|iPhone|iPad|iPod/i.test(navigator.userAgent)){
    installBtn.style.display = "inline-flex";
  }
}
async function triggerPwaInstall(){
  if(deferredPwaPrompt){
    deferredPwaPrompt.prompt();
    try{ await deferredPwaPrompt.userChoice; }catch(_){}
    deferredPwaPrompt = null;
    const btn = document.getElementById("btn-pwa-install");
    if(btn) btn.style.display = "none";
    return;
  }
  const isIOS = /iPhone|iPad|iPod/i.test(navigator.userAgent);
  showToast(isIOS ? "Safari 하단 공유 버튼 → '홈 화면에 추가'를 누르세요" : "브라우저 메뉴(⋮) → '홈 화면에 추가' 또는 '앱 설치'를 누르세요", "ok");
}
if("serviceWorker" in navigator && (location.protocol === "https:" || location.hostname === "localhost" || location.hostname === "127.0.0.1")){
  navigator.serviceWorker.register("/sw.js").catch(() => {});
}

loadState(false);
</script>
</body>
</html>
"""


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
    self.summary_dir = get_summary_dir(self.conf_path)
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

  def do_HEAD(self) -> None:
    path = urlparse(self.path).path
    if path in ("/", "/index.html"):
      self._send_html(200, _HTML_PAGE, send_body=False)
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
    except (BrokenPipeError, ConnectionResetError):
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
      self._send_html(200, _HTML_PAGE)
      return
    if path in ("/hud", "/hud/"):
      self._send_html(200, _HUD_KIOSK_HTML)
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
    if path == "/api/tune_advisor":
      self._handle_tune_advisor(query)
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
      self._send_json(200, {"ok": True, **self.server.obd_controller.get_status()})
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

  def _dispatch_POST(self) -> None:
    path = urlparse(self.path).path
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
    if path == "/api/action":
      self._handle_device_action(body)
      return
    if path == "/api/drive_summary/snapshot":
      self._handle_drive_summary_snapshot()
      return
    if path == "/api/drive_summary/delete":
      self._handle_drive_summary_delete(body)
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
    try:
      with self.server.write_lock:
        before = ntune_read_group(group, self.server.conf_path)
        updated = ntune_write_group(group, values, self.server.conf_path)
    except ValueError as exc:
      self._send_json(400, {"ok": False, "error": str(exc)})
      return
    for key in values:
      if key in updated and key in before:
        self.server.hud_controller.notify_param_change(group, key, before[key], updated[key])
    self._send_json(200, {"ok": True, "group": group, "values": updated})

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
      if spec["requires_reboot"] and _is_onroad(self.server.params):
        self._send_json(
          409,
          {"ok": False, "error": "주행 중(Onroad)에는 변경할 수 없는 설정입니다. 오프로드 상태에서 변경하세요."},
        )
        return

      raw_val = body["value"]
      kind = spec["kind"]
      try:
        if kind == "bool":
          written: Any = _parse_bool_value(raw_val)
          self.server.params.put_bool(key, written, block=True)
        elif kind == "choice_int":
          if isinstance(raw_val, bool):
            raise ValueError("Invalid integer choice")
          written = int(raw_val)
          if written not in spec["choices"]:
            raise ValueError(f"Unsupported choice {written} for {key}")
          self.server.params.put(key, written, block=True)
        elif kind == "range_int":
          if isinstance(raw_val, bool):
            raise ValueError("Invalid integer value")
          written = int(raw_val)
          if written < int(spec["min"]) or written > int(spec["max"]):
            raise ValueError(f"Value {written} out of range [{spec['min']}, {spec['max']}] for {key}")
          self.server.params.put(key, written, block=True)
        elif kind == "car_select":
          if not isinstance(raw_val, str):
            raise ValueError("car_select value must be a string")
          written = raw_val.strip()
          if len(written) > 128 or any(ch in written for ch in ("\r", "\n", "\0")):
            raise ValueError("Invalid car selection string")
          self.server.params.put(key, written, block=True)
        else:
          raise ValueError(f"Unsupported param kind: {kind}")
      except (TypeError, ValueError) as exc:
        self._send_json(400, {"ok": False, "error": str(exc)})
        return

    self._send_json(
      200,
      {"ok": True, "key": key, "value": written, "requires_reboot": bool(spec["requires_reboot"])},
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
      jpg = self.server.hud_controller.get_preview_jpeg(force=True)
    except Exception as exc:
      self._send_json(500, {"ok": False, "error": str(exc)})
      return
    self.send_response(200)
    self._send_common_headers("image/jpeg", len(jpg))
    self.end_headers()
    self.wfile.write(jpg)

  def _handle_hud_stream(self, query: dict[str, list[str]]) -> None:
    try:
      req_fps = max(2, min(15, int((query.get("fps") or ["10"])[0])))
    except Exception:
      req_fps = 10
    try:
      req_q = max(55, min(92, int((query.get("q") or ["82"])[0])))
    except Exception:
      req_q = 82

    ctrl = self.server.hud_controller
    if not ctrl.register_stream_client(fps=req_fps, quality=req_q, max_clients=3):
      self._send_json(503, {"ok": False, "error": "동시 무선 HUD 스트림 제한(최대 3대)을 초과했습니다."})
      return

    try:
      self.send_response(200)
      self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
      self.send_header("Cache-Control", "no-store, no-cache, must-revalidate")
      self.send_header("Pragma", "no-cache")
      self.send_header("Connection", "close")
      self.end_headers()

      # Send an initial frame immediately so clients render without waiting
      first_jpg = ctrl.get_preview_jpeg(force=True)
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
    except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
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
      live_st = self.server.summary_collector.get_live_device_state()
      is_parked_safe = (
        isinstance(live_st, dict)
        and str(live_st.get("gear") or "") == "P"
        and float(live_st.get("v_kph", 99.0) or 0.0) < 1.0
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
