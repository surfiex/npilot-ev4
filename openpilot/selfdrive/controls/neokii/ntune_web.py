#!/usr/bin/env python3
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import os
import re
import shutil
import signal
import socket
import struct
import subprocess
import threading
from typing import Any
from urllib.parse import urlparse

from openpilot.common.basedir import BASEDIR
from openpilot.common.params import Params
from openpilot.common.realtime import set_core_affinity
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.ntune import (
  NTUNE_GROUPS,
  NTUNE_SCHEMA,
  _normalize_schema_value,
  ntune_read_group,
  ntune_reset_group,
  ntune_write_group,
)

DEFAULT_HOST = os.environ.get("NTUNE_WEB_HOST", "0.0.0.0")
DEFAULT_PORT = int(os.environ.get("NTUNE_WEB_PORT", "8080"))
MAX_BODY_BYTES = 16384
MAX_ACTION_OUTPUT_CHARS = 4000
_SAFE_BRANCH_RE = re.compile(r"^[A-Za-z0-9._/-]+$")

_CSP_HEADER = (
  "default-src 'self'; "
  "script-src 'unsafe-inline'; "
  "style-src 'unsafe-inline'; "
  "img-src 'self' data:; "
  "connect-src 'self'"
)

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
    "choices": [30, 60, 180, 360, 720, 1800],
    "labels": ["30분", "1시간", "3시간", "6시간", "12시간", "30시간"],
    "default": 180,
    "requires_reboot": False,
    "desc": "시동 OFF 후 12V 보조배터리 보호를 위한 자동 종료 시간",
  },
  {
    "key": "UseLanelines",
    "label": "구형 차선인식 모드",
    "kind": "bool",
    "section": "driving",
    "default": False,
    "requires_reboot": False,
    "desc": "OFF: 신형 E2E 인공지능 / ON: 구형 차선인식(LaneLines + MPC)",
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
    "desc": "외부 내비게이션(NDA/Tmap) 카메라·방지턱 자동 감속",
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
  try:
    b = subprocess.run(
      ["git", "-C", repo_path, "rev-parse", "--abbrev-ref", "HEAD"],
      capture_output=True, text=True, timeout=5, env=env,
    )
    if b.returncode == 0:
      info["branch"] = b.stdout.strip()
    c = subprocess.run(
      ["git", "-C", repo_path, "log", "-1", "--format=%h%n%cs%n%s"],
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
      ["git", "-C", repo_path, "status", "--porcelain"],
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
    free_pct = round((du.free / du.total) * 100.0, 1) if du.total > 0 else 0.0
    return {"free_gb": free_gb, "total_gb": total_gb, "free_pct": free_pct}
  except OSError:
    return {"free_gb": 0.0, "total_gb": 0.0, "free_pct": 0.0}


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
  try:
    b_res = subprocess.run(
      ["git", "-C", repo_path, "rev-parse", "--abbrev-ref", "HEAD"],
      capture_output=True, text=True, timeout=5, env=env,
    )
    if b_res.returncode != 0:
      return 500, {"ok": False, "action": "git_check", "error": b_res.stderr.strip() or "브랜치 조회 실패"}
    branch = _validate_branch_name(b_res.stdout)

    f_res = subprocess.run(
      ["git", "-C", repo_path, "fetch", "--no-tags", "origin", branch],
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
      ["git", "-C", repo_path, "rev-list", "--count", f"HEAD..origin/{branch}"],
      capture_output=True, text=True, timeout=5, env=env,
    )
    behind = int(cnt_res.stdout.strip()) if cnt_res.returncode == 0 and cnt_res.stdout.strip().isdigit() else 0

    log_res = subprocess.run(
      ["git", "-C", repo_path, "log", "--oneline", "-n", "10", f"HEAD..origin/{branch}"],
      capture_output=True, text=True, timeout=5, env=env,
    )
    commits = [line.strip() for line in log_res.stdout.splitlines() if line.strip()] if log_res.returncode == 0 else []
    msg = f"새 업데이트 {behind}건이 있습니다." if behind > 0 else "이미 최신 커밋입니다."
    return 200, {
      "ok": True,
      "action": "git_check",
      "branch": branch,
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
  try:
    b_res = subprocess.run(
      ["git", "-C", repo_path, "rev-parse", "--abbrev-ref", "HEAD"],
      capture_output=True, text=True, timeout=5, env=env,
    )
    if b_res.returncode != 0:
      return 500, {"ok": False, "action": "git_pull", "error": b_res.stderr.strip() or "브랜치 조회 실패"}
    branch = _validate_branch_name(b_res.stdout)

    before_res = subprocess.run(
      ["git", "-C", repo_path, "rev-parse", "--short", "HEAD"],
      capture_output=True, text=True, timeout=5, env=env,
    )
    before = before_res.stdout.strip() if before_res.returncode == 0 else ""

    p_res = subprocess.run(
      ["git", "-C", repo_path, "pull", "--ff-only", "origin", branch],
      capture_output=True, text=True, timeout=45, env=env,
    )
    out = _truncate_output(((p_res.stdout or "") + "\n" + (p_res.stderr or "")).strip())

    after_res = subprocess.run(
      ["git", "-C", repo_path, "rev-parse", "--short", "HEAD"],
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


def _build_state_payload(server: "NTuneWebServer") -> dict[str, Any]:
  ip = get_local_ip()
  port = server.bind_port
  selected_car = _read_selected_car(server.params)
  return {
    "device": {
      "ip": ip,
      "port": port,
      "url": get_web_url(port),
      "onroad": _is_onroad(server.params),
      "selected_car": selected_car,
      "car_is_ev4": "EV4" in selected_car.upper(),
    },
    "system": {
      "git": _get_git_info(server.repo_path),
      "calibration": _get_calibration_info(server.params),
      "storage": _get_storage_info(),
    },
    "car_options": _load_hkg_cars(server.params),
    "groups": NTUNE_GROUPS,
    "schema": NTUNE_SCHEMA,
    "ntune": _read_all_ntune(server.conf_path),
    "params_schema": WEB_PARAMS_SCHEMA,
    "params": _read_web_params(server.params),
  }


_HTML_PAGE = r"""<!DOCTYPE html>
<html lang="ko">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1">
<title>nPilot 제어 센터</title>
<style>
:root{
  --bg:#f4f6fa;--surface:#ffffff;--surface2:#f8fafc;--border:#e2e8f0;--border-strong:#cbd5e1;
  --text:#0f172a;--text-sub:#475569;--muted:#64748b;
  --accent:#2563eb;--accent-soft:#eff6ff;--accent-border:#bfdbfe;
  --ok:#059669;--ok-soft:#ecfdf5;--ok-border:#a7f3d0;
  --warn:#d97706;--warn-soft:#fffbeb;--warn-border:#fde68a;
  --danger:#dc2626;--danger-soft:#fef2f2;--danger-border:#fecaca;
  --shadow:0 1px 3px rgba(15,23,42,.06),0 1px 2px rgba(15,23,42,.04);
}
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent;}
body{margin:0;background:var(--bg);color:var(--text);font-family:-apple-system,BlinkMacSystemFont,"Noto Sans KR","Segoe UI",sans-serif;font-size:15px;line-height:1.45;padding-bottom:84px;}
header{position:sticky;top:0;z-index:30;background:rgba(255,255,255,.94);backdrop-filter:blur(10px);border-bottom:1px solid var(--border);box-shadow:0 1px 2px rgba(15,23,42,.04);}
.header-inner{max-width:1140px;margin:0 auto;padding:12px 16px 10px;}
.top-row{display:flex;align-items:center;justify-content:space-between;gap:10px;}
.brand{display:flex;align-items:center;gap:10px;}
.brand-dot{width:10px;height:10px;border-radius:50%;background:var(--accent);box-shadow:0 0 0 4px var(--accent-soft);}
.title{font-size:17px;font-weight:800;letter-spacing:-.3px;color:var(--text);}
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
.layout{max-width:1140px;margin:0 auto;padding:0 14px;}
.nav-wrap{position:sticky;top:86px;z-index:20;background:var(--bg);padding:10px 0 8px;}
.nav-list{display:flex;gap:6px;overflow-x:auto;scrollbar-width:none;padding-bottom:2px;}
.nav-list::-webkit-scrollbar{display:none;}
.nav-btn{flex:0 0 auto;display:flex;align-items:center;gap:8px;padding:9px 14px;border-radius:11px;background:var(--surface);border:1px solid var(--border);color:var(--text-sub);font-weight:700;font-size:13px;cursor:pointer;box-shadow:var(--shadow);white-space:nowrap;}
.nav-btn.active{background:var(--accent);border-color:var(--accent);color:#fff;box-shadow:0 2px 8px rgba(37,99,235,.22);}
.content{padding-top:4px;}
.grid{display:grid;grid-template-columns:1fr;gap:12px;}
.span-2{grid-column:1 / -1;}
@media (min-width:900px){
  .layout{display:grid;grid-template-columns:228px minmax(0,1fr);gap:22px;padding:18px 20px;align-items:start;}
  .nav-wrap{position:sticky;top:98px;padding:0;background:transparent;}
  .nav-list{flex-direction:column;overflow:visible;gap:6px;}
  .nav-btn{width:100%;justify-content:flex-start;padding:11px 14px;font-size:14px;}
  .content{padding-top:0;}
  .grid{grid-template-columns:repeat(2,minmax(0,1fr));gap:14px;}
}
.card{background:var(--surface);border:1px solid var(--border);border-radius:14px;padding:15px 16px;box-shadow:var(--shadow);}
.card-head{display:flex;align-items:flex-start;justify-content:space-between;gap:10px;}
.card-title{font-weight:700;font-size:15px;color:var(--text);}
.card-key{font-size:11px;color:var(--muted);font-family:ui-monospace,SFMono-Regular,Consolas,monospace;margin-top:2px;}
.card-desc{font-size:12.5px;color:var(--text-sub);margin-top:4px;}
.val-badge{background:var(--surface2);border:1px solid var(--border);border-radius:8px;padding:4px 10px;font-weight:800;font-size:14px;font-variant-numeric:tabular-nums;min-width:72px;text-align:center;color:var(--text);}
.val-badge.changed{border-color:var(--ok-border);background:var(--ok-soft);color:var(--ok);}
.slider-row{display:flex;align-items:center;gap:8px;margin-top:12px;}
.step-btn{width:44px;height:44px;border-radius:10px;border:1px solid var(--border-strong);background:var(--surface2);color:var(--text);font-size:20px;font-weight:700;cursor:pointer;flex-shrink:0;}
.step-btn:active{background:#e2e8f0;}
input[type=range]{flex:1;height:44px;accent-color:var(--accent);cursor:pointer;}
.sub-row{display:flex;justify-content:space-between;align-items:center;margin-top:4px;font-size:11.5px;color:var(--muted);}
.link-btn{background:none;border:none;color:var(--accent);font-size:12px;font-weight:700;padding:4px 6px;cursor:pointer;}
.switch-row{display:flex;align-items:center;justify-content:space-between;gap:14px;}
.toggle{width:54px;height:32px;border-radius:999px;border:1px solid var(--border-strong);background:#cbd5e1;position:relative;cursor:pointer;flex-shrink:0;transition:background .15s,border-color .15s;}
.toggle::after{content:"";position:absolute;top:3px;left:3px;width:24px;height:24px;border-radius:50%;background:#fff;box-shadow:0 1px 3px rgba(0,0,0,.2);transition:transform .15s;}
.toggle.on{background:var(--ok);border-color:var(--ok);}
.toggle.on::after{transform:translateX(22px);}
.toggle:disabled{opacity:.45;cursor:not-allowed;}
.choices{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;margin-top:12px;}
.choice-btn{padding:10px 6px;border-radius:10px;border:1px solid var(--border-strong);background:var(--surface2);color:var(--text);font-weight:700;font-size:13px;cursor:pointer;min-height:44px;}
.choice-btn.active{background:var(--accent);border-color:var(--accent);color:#fff;}
.choice-btn:disabled{opacity:.45;cursor:not-allowed;}
.banner{border-radius:12px;padding:11px 14px;font-size:13px;font-weight:600;border:1px solid var(--accent-border);background:var(--accent-soft);color:#1e40af;}
.banner.warn{border-color:var(--warn-border);background:var(--warn-soft);color:#92400e;}
.group-bar{display:flex;justify-content:space-between;align-items:center;gap:10px;flex-wrap:wrap;padding:2px 0;}
.sec-label{font-size:13px;font-weight:800;color:var(--text-sub);letter-spacing:-.1px;display:flex;align-items:center;gap:6px;}
.stat-grid{display:grid;grid-template-columns:1fr;gap:10px;margin-top:10px;}
@media (min-width:640px){.stat-grid{grid-template-columns:repeat(3,minmax(0,1fr));}}
.stat-box{background:var(--surface2);border:1px solid var(--border);border-radius:11px;padding:11px 12px;}
.stat-k{font-size:11.5px;color:var(--muted);font-weight:700;}
.stat-v{font-size:14px;font-weight:800;color:var(--text);margin-top:3px;word-break:break-word;}
.stat-sub{font-size:11.5px;color:var(--text-sub);margin-top:2px;}
.row-btns{display:flex;gap:8px;flex-wrap:wrap;margin-top:12px;}
.log-box{margin-top:10px;background:#0f172a;color:#e2e8f0;border-radius:10px;padding:11px 12px;font-family:ui-monospace,SFMono-Regular,Consolas,monospace;font-size:12px;max-height:200px;overflow:auto;white-space:pre-wrap;word-break:break-all;}
input[type=text],select,textarea{width:100%;background:var(--surface2);color:var(--text);border:1px solid var(--border-strong);border-radius:10px;padding:10px 12px;font-size:14px;font-family:inherit;}
textarea{min-height:170px;font-family:ui-monospace,SFMono-Regular,Consolas,monospace;font-size:12px;}
select{min-height:44px;font-weight:600;}
#toast{position:fixed;left:50%;bottom:20px;transform:translateX(-50%) translateY(90px);background:#0f172a;color:#fff;padding:10px 18px;border-radius:999px;font-size:13px;font-weight:700;box-shadow:0 8px 24px rgba(15,23,42,.25);transition:transform .18s ease,opacity .18s ease;opacity:0;z-index:60;max-width:92vw;text-align:center;}
#toast.show{transform:translateX(-50%) translateY(0);opacity:1;}
#toast.err{background:var(--danger);}
#toast.ok{background:var(--ok);}
</style>
</head>
<body>
<header>
  <div class="header-inner">
    <div class="top-row">
      <div class="brand">
        <span class="brand-dot"></span>
        <div class="title">nPilot 제어 센터</div>
      </div>
      <button class="btn" onclick="loadState(true)">새로고침</button>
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
  <nav class="nav-wrap"><div class="nav-list" id="tabs"></div></nav>
  <main class="content" id="app"><div class="card">불러오는 중...</div></main>
</div>
<div id="toast"></div>
<script>
const TABS = [
  {id:"scc_v3", label:"종방향 (SCC)"},
  {id:"common", label:"공통·조향"},
  {id:"settings", label:"주행·nPilot 설정"},
  {id:"device", label:"장치·업데이트"},
  {id:"lat_extra", label:"토크/INDI"},
  {id:"backup", label:"백업/초기화"}
];
let activeTab = "scc_v3";
let state = null;
let gitLog = "";
let gitBehind = 0;
let gitBusy = false;
let carQuery = "";
const timers = {};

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

async function loadState(notify){
  try{
    state = await api("/api/state");
    renderHeader();
    renderTabs();
    renderBody();
    if(notify) showToast("최신 상태를 불러왔습니다", "ok");
  }catch(e){
    showToast("불러오기 실패: " + e.message, "err");
  }
}

function renderHeader(){
  const d = state.device;
  const g = (state.system && state.system.git) || {};
  const sp = document.getElementById("status-pill");
  sp.textContent = d.onroad ? "주행 중 (Onroad)" : "오프로드 (Offroad)";
  sp.className = "pill " + (d.onroad ? "onroad" : "offroad");
  document.getElementById("car-pill").textContent = "차량: " + (d.selected_car || "자동 인식");
  document.getElementById("git-pill").textContent = "Git: " + (g.branch || "-") + (g.commit ? " (" + g.commit + ")" : "");
  document.getElementById("url-text").textContent = d.url || window.location.origin;
}

function renderTabs(){
  const root = document.getElementById("tabs");
  root.innerHTML = "";
  TABS.forEach(t => {
    const b = document.createElement("button");
    b.className = "nav-btn" + (t.id === activeTab ? " active" : "");
    b.textContent = t.label;
    b.onclick = () => { activeTab = t.id; renderTabs(); renderBody(); };
    root.appendChild(b);
  });
}

function scheduleSave(group, key, val){
  const tk = group + ":" + key;
  clearTimeout(timers[tk]);
  timers[tk] = setTimeout(async () => {
    try{
      const r = await api("/api/ntune", {group, values: {[key]: val}});
      state.ntune[group] = r.values;
      showToast("실시간 반영됨 (" + key + ")", "ok");
    }catch(e){
      showToast("저장 실패: " + e.message, "err");
      loadState(false);
    }
  }, 120);
}

function makeFieldCard(group, spec){
  const cur = Number(state.ntune[group][spec.key]);
  const def = Number(spec.default);
  const card = document.createElement("div");
  card.className = "card";

  if(spec.kind === "bool"){
    const on = cur >= 0.5;
    card.innerHTML = `<div class="switch-row">
      <div><div class="card-title">${spec.label}</div><div class="card-key">${spec.key} · 기본 ${def >= 0.5 ? "ON" : "OFF"}</div><div class="card-desc">${spec.desc}</div></div>
      <button class="toggle ${on ? "on" : ""}" aria-label="${spec.label}"></button>
    </div>`;
    const btn = card.querySelector(".toggle");
    btn.onclick = () => {
      const nv = state.ntune[group][spec.key] >= 0.5 ? 0.0 : 1.0;
      state.ntune[group][spec.key] = nv;
      btn.classList.toggle("on", nv >= 0.5);
      scheduleSave(group, spec.key, nv);
    };
    return card;
  }

  const changed = Math.abs(cur - def) > 1e-6;
  card.innerHTML = `
    <div class="card-head">
      <div><div class="card-title">${spec.label}</div><div class="card-key">${spec.key}</div></div>
      <span class="val-badge ${changed ? "changed" : ""}">${fmtNum(cur, spec.step)}${spec.unit ? " " + spec.unit : ""}</span>
    </div>
    <div class="card-desc">${spec.desc}</div>
    <div class="slider-row">
      <button class="step-btn" data-d="-1">−</button>
      <input type="range" min="${spec.min}" max="${spec.max}" step="${spec.step}" value="${cur}">
      <button class="step-btn" data-d="1">+</button>
    </div>
    <div class="sub-row">
      <span>범위 ${spec.min} ~ ${spec.max} · 기본 ${fmtNum(def, spec.step)}</span>
      <button class="link-btn">기본값 복원</button>
    </div>`;

  const range = card.querySelector("input[type=range]");
  const badge = card.querySelector(".val-badge");
  const applyVal = (v) => {
    const clamped = Math.max(spec.min, Math.min(spec.max, Number(v)));
    const rounded = Number(fmtNum(clamped, spec.step));
    state.ntune[group][spec.key] = rounded;
    range.value = rounded;
    badge.textContent = fmtNum(rounded, spec.step) + (spec.unit ? " " + spec.unit : "");
    badge.classList.toggle("changed", Math.abs(rounded - def) > 1e-6);
    scheduleSave(group, spec.key, rounded);
  };
  range.oninput = (e) => applyVal(e.target.value);
  card.querySelectorAll(".step-btn").forEach(b => {
    b.onclick = () => applyVal(Number(state.ntune[group][spec.key]) + Number(b.dataset.d) * spec.step);
  });
  card.querySelector(".link-btn").onclick = () => applyVal(def);
  return card;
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
        <div><div class="card-title">${spec.label}</div><div class="card-key">${spec.key} · 현재: ${cur || "자동 인식"}</div></div>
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
        <span class="val-badge ${changed ? "changed" : ""}">${val} ${spec.unit || ""}</span>
      </div>
      <div class="card-desc">${spec.desc}</div>
      <div class="slider-row">
        <button class="step-btn" data-d="-1" ${disabled ? "disabled" : ""}>−</button>
        <input type="range" min="${spec.min}" max="${spec.max}" step="${spec.step}" value="${val}" ${disabled ? "disabled" : ""}>
        <button class="step-btn" data-d="1" ${disabled ? "disabled" : ""}>+</button>
      </div>
      <div class="sub-row">
        <span>범위 ${spec.min} ~ ${spec.max} ${spec.unit || ""} · 기본 ${def}</span>
        <button class="link-btn" ${disabled ? "disabled" : ""}>기본값 복원</button>
      </div>`;
    const range = card.querySelector("input[type=range]");
    const badge = card.querySelector(".val-badge");
    const applyInt = (nv) => {
      const clamped = Math.max(spec.min, Math.min(spec.max, Math.round(Number(nv) / spec.step) * spec.step));
      state.params[spec.key] = clamped;
      range.value = clamped;
      badge.textContent = clamped + (spec.unit ? " " + spec.unit : "");
      badge.classList.toggle("changed", clamped !== def);
      clearTimeout(timers["p:" + spec.key]);
      timers["p:" + spec.key] = setTimeout(() => {
        saveParam(spec.key, clamped, spec.label + ": " + clamped + (spec.unit ? " " + spec.unit : ""))
          .catch(e => { showToast(e.message, "err"); loadState(false); });
      }, 150);
    };
    range.oninput = (e) => applyInt(e.target.value);
    card.querySelectorAll(".step-btn").forEach(b => {
      b.onclick = () => applyInt(Number(state.params[spec.key]) + Number(b.dataset.d) * spec.step);
    });
    card.querySelector(".link-btn").onclick = () => applyInt(def);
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

function renderSettingsTab(root){
  const onroad = state.device.onroad;
  const live = state.params_schema.filter(p => !p.requires_reboot && p.section !== "device");
  const locked = state.params_schema.filter(p => p.requires_reboot && p.section === "vehicle");

  const grid = document.createElement("div");
  grid.className = "grid";

  const l1 = document.createElement("div");
  l1.className = "sec-label span-2";
  l1.textContent = "실시간 변경 가능한 주행 · 전원 설정";
  grid.appendChild(l1);
  live.forEach(spec => grid.appendChild(makeParamCard(spec, false)));

  const l2 = document.createElement("div");
  l2.className = "sec-label span-2";
  l2.textContent = "차량 · 제어 핵심 설정 (변경 후 재부팅 필요)";
  grid.appendChild(l2);

  if(onroad){
    const b = document.createElement("div");
    b.className = "banner warn span-2";
    b.textContent = "주행 중(Onroad)이므로 안전을 위해 재부팅이 필요한 차량 설정은 잠겨 있습니다.";
    grid.appendChild(b);
  }
  locked.forEach(spec => grid.appendChild(makeParamCard(spec, onroad)));
  root.appendChild(grid);
}

async function runAction(action, confirmMsg){
  if(confirmMsg && !confirm(confirmMsg)) return;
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

function renderDeviceTab(root){
  const onroad = state.device.onroad;
  const sys = state.system || {};
  const g = sys.git || {};
  const cal = sys.calibration || {};
  const st = sys.storage || {};
  const grid = document.createElement("div");
  grid.className = "grid";

  const infoCard = document.createElement("div");
  infoCard.className = "card span-2";
  infoCard.innerHTML = `
    <div class="card-title">콤마4 시스템 상태</div>
    <div class="stat-grid">
      <div class="stat-box">
        <div class="stat-k">현재 코드 버전 (Git)</div>
        <div class="stat-v">${g.branch || "-"} · ${g.commit || "-"}</div>
        <div class="stat-sub">${g.date || ""} ${g.subject || ""}</div>
      </div>
      <div class="stat-box">
        <div class="stat-k">캘리브레이션 상태</div>
        <div class="stat-v">${cal.calibrated ? "보정 완료" : "미보정 / 진행중"}</div>
        <div class="stat-sub">${cal.summary || "-"}</div>
      </div>
      <div class="stat-box">
        <div class="stat-k">내부 저장소 (/data)</div>
        <div class="stat-v">여유 ${st.free_gb || 0} GB / ${st.total_gb || 0} GB</div>
        <div class="stat-sub">남은 공간 ${st.free_pct || 0}%</div>
      </div>
    </div>`;
  grid.appendChild(infoCard);

  if(onroad){
    const b = document.createElement("div");
    b.className = "banner warn span-2";
    b.textContent = "현재 주행 중(Onroad)이므로 Git 업데이트, 캘리브레이션 리셋, 재부팅/전원 종료가 잠겨 있습니다. 시동을 끈 뒤 이용해 주세요.";
    grid.appendChild(b);
  }

  const gitCard = document.createElement("div");
  gitCard.className = "card span-2";
  gitCard.innerHTML = `
    <div class="card-head">
      <div><div class="card-title">소프트웨어 업데이트 (Git Pull)</div><div class="card-desc">현재 브랜치(<b>${g.branch || "-"}</b>)에서 최신 커밋을 확인하고 반영합니다. (${gitBehind > 0 ? "업데이트 " + gitBehind + "건 대기 중" : "대기 상태 확인"})</div></div>
    </div>
    <div class="row-btns">
      <button class="btn" id="btn-git-chk" ${(onroad || gitBusy) ? "disabled" : ""}>원격 업데이트 확인</button>
      <button class="btn primary" id="btn-git-pull" ${(onroad || gitBusy) ? "disabled" : ""}>${gitBusy ? "실행 중..." : "Git Pull 실행"}</button>
      <button class="btn ok" id="btn-git-reboot" ${(onroad || gitBusy) ? "disabled" : ""}>재부팅으로 적용</button>
    </div>
    ${gitLog ? '<pre class="log-box" id="git-log"></pre>' : ""}`;
  gitCard.querySelector("#btn-git-chk").onclick = () => runAction("git_check");
  gitCard.querySelector("#btn-git-pull").onclick = () => runAction("git_pull", "원격 저장소에서 최신 코드를 받아올까요? (git pull --ff-only)");
  gitCard.querySelector("#btn-git-reboot").onclick = () => runAction("reboot", "지금 콤마4를 재부팅할까요?");
  if(gitLog) gitCard.querySelector("#git-log").textContent = gitLog;
  grid.appendChild(gitCard);

  const maintCard = document.createElement("div");
  maintCard.className = "card span-2";
  maintCard.innerHTML = `
    <div class="card-title">장치 유지보수 및 전원 제어</div>
    <div class="card-desc">캘리브레이션 재학습 초기화 및 콤마4 재부팅/전원 종료를 실행합니다.</div>
    <div class="row-btns">
      <button class="btn warn" id="btn-cal-reset" ${(onroad || gitBusy) ? "disabled" : ""}>캘리브레이션 리셋</button>
      <button class="btn" id="btn-reboot" ${(onroad || gitBusy) ? "disabled" : ""}>콤마4 재부팅</button>
      <button class="btn danger" id="btn-poweroff" ${(onroad || gitBusy) ? "disabled" : ""}>콤마4 전원 끄기</button>
    </div>`;
  maintCard.querySelector("#btn-cal-reset").onclick = () => runAction("reset_calibration", "학습된 캘리브레이션(카메라 각도, 조향지연, 토크학습)을 모두 초기화할까요?");
  maintCard.querySelector("#btn-reboot").onclick = () => runAction("reboot", "콤마4를 재부팅할까요?");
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

function renderBackupTab(root){
  const grid = document.createElement("div");
  grid.className = "grid";
  const jsonStr = JSON.stringify({ntune: state.ntune}, null, 2);
  const c1 = document.createElement("div");
  c1.className = "card span-2";
  c1.innerHTML = `<div class="card-title">nTune 설정 백업 및 복원 (JSON)</div>
    <div class="card-desc">현재 콤마4에 저장된 튜닝 값을 복사하거나 수정 후 가져오기로 일괄 반영할 수 있습니다.</div>
    <div style="margin-top:10px"><textarea id="backup-txt"></textarea></div>
    <div class="row-btns">
      <button class="btn primary" id="btn-copy">JSON 복사</button>
      <button class="btn" id="btn-dl">파일 다운로드</button>
      <button class="btn" id="btn-import">JSON 가져오기 적용</button>
      <button class="btn danger" id="btn-reset-all">nTune 전체 기본값 초기화</button>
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
      renderBody();
      showToast("전체 nTune 기본값으로 초기화되었습니다", "ok");
    }catch(e){
      showToast("초기화 실패: " + e.message, "err");
    }
  };
  grid.appendChild(c1);
  root.appendChild(grid);
}

function renderBody(){
  const root = document.getElementById("app");
  root.innerHTML = "";
  if(!state) return;
  if(activeTab === "scc_v3"){
    renderGroupGrid(root, "scc_v3", "종방향 가감속 · 정차 거리 (EV4 적용)");
  }else if(activeTab === "common"){
    renderGroupGrid(root, "common", "공통 · 조향 설정 (EV4 적용)");
  }else if(activeTab === "settings"){
    renderSettingsTab(root);
  }else if(activeTab === "device"){
    renderDeviceTab(root);
  }else if(activeTab === "lat_extra"){
    const b = document.createElement("div");
    b.className = "banner";
    b.style.marginBottom = "12px";
    b.textContent = "안내: 기아 EV4는 각도제어(ANGLE_CONTROL) 차량으로, 아래 토크/INDI 항목은 토크 제어 차량 전용입니다.";
    root.appendChild(b);
    renderGroupGrid(root, "lat_torque_v4", "토크 조향 (lat_torque_v4)");
    const gap = document.createElement("div");
    gap.style.height = "16px";
    root.appendChild(gap);
    renderGroupGrid(root, "lat_indi", "INDI 조향 (lat_indi)");
  }else if(activeTab === "backup"){
    renderBackupTab(root);
  }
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
  ):
    self.conf_path = conf_path
    self.params = params if params is not None else Params()
    self.repo_path = repo_path if repo_path is not None else BASEDIR
    self.write_lock = threading.Lock()
    self.action_lock = threading.Lock()
    super().__init__(server_address, RequestHandlerClass)
    self.bind_port = int(self.server_address[1])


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

  def do_HEAD(self) -> None:
    path = urlparse(self.path).path
    if path in ("/", "/index.html"):
      self._send_html(200, _HTML_PAGE, send_body=False)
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

  def do_GET(self) -> None:
    path = urlparse(self.path).path
    if path in ("/", "/index.html"):
      self._send_html(200, _HTML_PAGE)
      return
    if path == "/favicon.ico":
      self.send_response(204)
      self._send_common_headers("image/x-icon", 0)
      self.end_headers()
      return
    if path == "/api/health":
      self._send_json(200, {"ok": True})
      return
    if path == "/api/state":
      self._send_json(200, _build_state_payload(self.server))
      return
    self._send_json(404, {"ok": False, "error": "Not found"})

  def do_POST(self) -> None:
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
    self._send_json(404, {"ok": False, "error": "Not found"})

  def _handle_ntune_update(self, body: dict[str, Any]) -> None:
    group = body.get("group")
    values = body.get("values")
    if not isinstance(group, str) or not isinstance(values, dict):
      self._send_json(400, {"ok": False, "error": "group and values object required"})
      return
    try:
      with self.server.write_lock:
        updated = ntune_write_group(group, values, self.server.conf_path)
    except ValueError as exc:
      self._send_json(400, {"ok": False, "error": str(exc)})
      return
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
    for group, values in ntune_obj.items():
      if group not in _NTUNE_GROUP_SPEC_MAP or not isinstance(values, dict):
        self._send_json(400, {"ok": False, "error": f"Invalid group in import: {group!r}"})
        return
      for key, val in values.items():
        if key not in _NTUNE_GROUP_SPEC_MAP[group]:
          self._send_json(400, {"ok": False, "error": f"Unknown key '{key}' in group '{group}'"})
          return
        try:
          validated.setdefault(group, {})[key] = _normalize_schema_value(_NTUNE_GROUP_SPEC_MAP[group][key], val)
        except ValueError as exc:
          self._send_json(400, {"ok": False, "error": str(exc)})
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

  def _handle_device_action(self, body: dict[str, Any]) -> None:
    action = body.get("action")
    if action not in ("git_check", "git_pull", "reset_calibration", "reboot", "poweroff"):
      self._send_json(400, {"ok": False, "error": f"Unsupported action: {action!r}"})
      return

    if _is_onroad(self.server.params):
      self._send_json(409, {"ok": False, "error": "주행 중(Onroad)에는 장치 제어 및 업데이트를 실행할 수 없습니다."})
      return

    if not self.server.action_lock.acquire(blocking=False):
      self._send_json(409, {"ok": False, "error": "다른 작업이 이미 실행 중입니다."})
      return

    status = 500
    payload: dict[str, Any] = {"ok": False, "error": "Internal error"}
    try:
      if action == "git_check":
        status, payload = _run_git_check(self.server.repo_path)
      elif action == "git_pull":
        status, payload = _run_git_pull(self.server.repo_path)
      elif action == "reset_calibration":
        with self.server.write_lock:
          for k in ("CalibrationParams", "LiveTorqueParameters", "LiveParametersV2", "LiveDelay"):
            self.server.params.remove(k)
          self.server.params.put_bool("OnroadCycleRequested", True, block=True)
        status, payload = 200, {"ok": True, "action": "reset_calibration", "message": "캘리브레이션 및 학습값이 초기화되었습니다."}
      elif action == "reboot":
        with self.server.write_lock:
          self.server.params.put_bool("DoReboot", True, block=True)
        status, payload = 200, {"ok": True, "action": "reboot", "message": "콤마4 재부팅을 요청했습니다. 잠시 후 다시 접속해 주세요."}
      elif action == "poweroff":
        with self.server.write_lock:
          self.server.params.put_bool("DoShutdown", True, block=True)
        status, payload = 200, {"ok": True, "action": "poweroff", "message": "콤마4 전원 종료를 요청했습니다."}
    finally:
      self.server.action_lock.release()

    self._send_json(status, payload)


def create_server(
  host: str = DEFAULT_HOST,
  port: int = DEFAULT_PORT,
  *,
  conf_path: str | None = None,
  params: Any | None = None,
  repo_path: str | None = None,
) -> NTuneWebServer:
  return NTuneWebServer(
    (host, port),
    NTuneWebHandler,
    conf_path=conf_path,
    params=params,
    repo_path=repo_path,
  )


def main() -> None:
  try:
    set_core_affinity([0, 1, 2, 3])
  except Exception:
    pass

  server = create_server(DEFAULT_HOST, DEFAULT_PORT)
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
    server.server_close()


if __name__ == "__main__":
  main()
