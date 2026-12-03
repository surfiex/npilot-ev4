#!/usr/bin/env python3
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
import signal
import socket
import struct
import threading
from typing import Any
from urllib.parse import urlparse

from openpilot.common.params import Params
from openpilot.common.realtime import set_core_affinity
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.ntune import (
  NTUNE_GROUPS,
  NTUNE_SCHEMA,
  ntune_read_group,
  ntune_reset_group,
  ntune_write_group,
)

DEFAULT_HOST = os.environ.get("NTUNE_WEB_HOST", "0.0.0.0")
DEFAULT_PORT = int(os.environ.get("NTUNE_WEB_PORT", "8080"))
MAX_BODY_BYTES = 16384

_CSP_HEADER = (
  "default-src 'self'; "
  "script-src 'unsafe-inline'; "
  "style-src 'unsafe-inline'; "
  "img-src 'self' data:; "
  "connect-src 'self'"
)

WEB_PARAMS_SCHEMA: list[dict[str, Any]] = [
  {
    "key": "MaxTimeOffroadMin",
    "label": "오프로드 자동종료",
    "kind": "choice_int",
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
    "default": False,
    "requires_reboot": False,
    "desc": "OFF: 신형 E2E 인공지능 / ON: 구형 차선인식(LaneLines + MPC)",
  },
  {
    "key": "ShowCustomHud",
    "label": "콤마4 커스텀 HUD",
    "kind": "bool",
    "default": True,
    "requires_reboot": False,
    "desc": "주행 화면에 속도·카메라·차간거리·오토홀드·TPMS 표시",
  },
  {
    "key": "UseExternalNaviRoutes",
    "label": "단속카메라 자동감속",
    "kind": "bool",
    "default": True,
    "requires_reboot": False,
    "desc": "외부 내비게이션(NDA/Tmap) 카메라·방지턱 자동 감속",
  },
  {
    "key": "HapticFeedbackWhenSpeedCamera",
    "label": "카메라 감속 진동알림",
    "kind": "bool",
    "default": False,
    "requires_reboot": False,
    "desc": "단속카메라 감속 시작 시 핸들 미세 진동 알림",
  },
  {
    "key": "SyncSetSpeedWhileGas",
    "label": "가속페달 속도동기화",
    "kind": "bool",
    "default": True,
    "requires_reboot": False,
    "desc": "가속 페달로 가속 시 크루즈 설정속도를 현재 속도에 동기화",
  },
  {
    "key": "DriverCameraOnReverse",
    "label": "후진 시 운전자카메라",
    "kind": "bool",
    "default": True,
    "requires_reboot": False,
    "desc": "후진(R) 기어 시 운전자 카메라 화면으로 전환",
  },
  {
    "key": "CruiseStateControl",
    "label": "크루즈 직접 제어",
    "kind": "bool",
    "default": False,
    "requires_reboot": True,
    "desc": "오픈파일럿이 크루즈 활성·설정속도·LFA 버튼 MAD를 직접 제어 (재부팅 필요)",
  },
  {
    "key": "CanFdHda2",
    "label": "CAN-FD HDA2 차량",
    "kind": "bool",
    "default": False,
    "requires_reboot": True,
    "desc": "현대·기아·제네시스 CAN-FD HDA2 차량 옵션 (재부팅 필요)",
  },
  {
    "key": "SccOnBus2",
    "label": "SCC 버스 2 개조",
    "kind": "bool",
    "default": False,
    "requires_reboot": True,
    "desc": "SCC 레이더 배선이 CAN 버스 2에 연결된 차량 (재부팅 필요)",
  },
  {
    "key": "IsLdwsCar",
    "label": "LDWS 전용 차량",
    "kind": "bool",
    "default": False,
    "requires_reboot": True,
    "desc": "순정 LKAS 없이 LDWS만 장착된 구형 차량 (재부팅 필요)",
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
    elif kind == "choice_int":
      val = int(spec["default"])
      try:
        raw = params.get(key, return_default=True)
        if raw is not None:
          val = int(raw)
      except Exception:
        val = int(spec["default"])
      values[key] = val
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
    "groups": NTUNE_GROUPS,
    "schema": NTUNE_SCHEMA,
    "ntune": _read_all_ntune(server.conf_path),
    "params_schema": WEB_PARAMS_SCHEMA,
    "params": _read_web_params(server.params),
  }


_HTML_PAGE = """<!DOCTYPE html>
<html lang="ko">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>nPilot 실시간 튜닝</title>
<style>
:root{
  --bg:#0b0f14;--card:#151c24;--card2:#1c2530;--border:#263241;
  --text:#edf2f7;--muted:#94a3b8;--accent:#3b82f6;--ok:#10b981;
  --warn:#f59e0b;--danger:#ef4444;
}
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent;}
body{margin:0;background:var(--bg);color:var(--text);font-family:-apple-system,BlinkMacSystemFont,"Noto Sans KR","Segoe UI",sans-serif;font-size:15px;line-height:1.4;padding-bottom:84px;}
header{position:sticky;top:0;z-index:20;background:rgba(11,15,20,.95);backdrop-filter:blur(8px);border-bottom:1px solid var(--border);padding:12px 14px 10px;}
.top-row{display:flex;align-items:center;justify-content:space-between;gap:8px;flex-wrap:wrap;}
.title{font-size:17px;font-weight:700;letter-spacing:-.2px;}
.meta{display:flex;align-items:center;gap:8px;margin-top:6px;flex-wrap:wrap;font-size:12px;color:var(--muted);}
.pill{display:inline-flex;align-items:center;gap:5px;padding:3px 9px;border-radius:999px;font-weight:600;font-size:12px;background:var(--card2);border:1px solid var(--border);}
.pill.onroad{color:#34d399;border-color:rgba(16,185,129,.4);background:rgba(16,185,129,.12);}
.pill.offroad{color:#60a5fa;border-color:rgba(59,130,246,.4);background:rgba(59,130,246,.12);}
.btn{border:1px solid var(--border);background:var(--card2);color:var(--text);border-radius:10px;padding:8px 12px;font-size:13px;font-weight:600;cursor:pointer;min-height:36px;}
.btn:active{transform:scale(.97);}
.btn.primary{background:var(--accent);border-color:var(--accent);color:#fff;}
.btn.danger{background:rgba(239,68,68,.15);border-color:rgba(239,68,68,.45);color:#fca5a5;}
.tabs{display:flex;gap:6px;overflow-x:auto;padding:10px 14px 4px;scrollbar-width:none;}
.tabs::-webkit-scrollbar{display:none;}
.tab{flex:0 0 auto;padding:8px 13px;border-radius:10px;background:var(--card);border:1px solid var(--border);color:var(--muted);font-weight:600;font-size:13px;cursor:pointer;}
.tab.active{background:var(--accent);border-color:var(--accent);color:#fff;}
main{max-width:720px;margin:0 auto;padding:10px 14px;}
.banner{background:rgba(59,130,246,.12);border:1px solid rgba(59,130,246,.35);color:#bfdbfe;border-radius:12px;padding:10px 12px;font-size:13px;margin-bottom:12px;}
.banner.warn{background:rgba(245,158,11,.12);border-color:rgba(245,158,11,.35);color:#fde68a;}
.card{background:var(--card);border:1px solid var(--border);border-radius:14px;padding:13px 14px;margin-bottom:10px;}
.card-head{display:flex;align-items:flex-start;justify-content:space-between;gap:10px;}
.card-title{font-weight:700;font-size:15px;}
.card-key{font-size:11px;color:var(--muted);font-family:monospace;margin-top:2px;}
.card-desc{font-size:12px;color:var(--muted);margin-top:4px;}
.val-box{display:flex;align-items:center;gap:6px;flex-shrink:0;}
.val-badge{background:var(--card2);border:1px solid var(--border);border-radius:8px;padding:4px 9px;font-weight:700;font-size:14px;font-variant-numeric:tabular-nums;min-width:68px;text-align:center;}
.val-badge.changed{border-color:var(--ok);color:#6ee7b7;}
.slider-row{display:flex;align-items:center;gap:8px;margin-top:10px;}
.step-btn{width:44px;height:44px;border-radius:10px;border:1px solid var(--border);background:var(--card2);color:var(--text);font-size:20px;font-weight:700;cursor:pointer;flex-shrink:0;}
.step-btn:active{background:#253244;}
input[type=range]{flex:1;height:44px;accent-color:var(--accent);cursor:pointer;}
.sub-row{display:flex;justify-content:space-between;align-items:center;margin-top:4px;font-size:11px;color:var(--muted);}
.link-btn{background:none;border:none;color:#93c5fd;font-size:12px;font-weight:600;padding:4px 6px;cursor:pointer;}
.switch-row{display:flex;align-items:center;justify-content:space-between;gap:12px;}
.toggle{width:54px;height:32px;border-radius:999px;border:1px solid var(--border);background:var(--card2);position:relative;cursor:pointer;flex-shrink:0;transition:background .15s;}
.toggle::after{content:"";position:absolute;top:3px;left:3px;width:24px;height:24px;border-radius:50%;background:#cbd5e1;transition:transform .15s;}
.toggle.on{background:var(--ok);border-color:var(--ok);}
.toggle.on::after{transform:translateX(22px);background:#fff;}
.toggle:disabled{opacity:.45;cursor:not-allowed;}
.choices{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;margin-top:10px;}
.choice-btn{padding:10px 6px;border-radius:10px;border:1px solid var(--border);background:var(--card2);color:var(--text);font-weight:600;font-size:13px;cursor:pointer;min-height:42px;}
.choice-btn.active{background:var(--accent);border-color:var(--accent);color:#fff;}
.group-bar{display:flex;justify-content:space-between;align-items:center;margin:4px 0 10px;gap:8px;}
.sec-label{font-size:12px;font-weight:700;color:var(--muted);margin:14px 2px 8px;text-transform:uppercase;letter-spacing:.3px;}
textarea{width:100%;min-height:150px;background:#0a0e13;color:#e2e8f0;border:1px solid var(--border);border-radius:10px;padding:10px;font-family:monospace;font-size:12px;}
.row-btns{display:flex;gap:8px;flex-wrap:wrap;margin-top:10px;}
#toast{position:fixed;left:50%;bottom:18px;transform:translateX(-50%) translateY(80px);background:#1e293b;color:#fff;border:1px solid var(--border);padding:10px 16px;border-radius:999px;font-size:13px;font-weight:600;box-shadow:0 8px 24px rgba(0,0,0,.45);transition:transform .18s ease,opacity .18s ease;opacity:0;z-index:50;max-width:90vw;text-align:center;}
#toast.show{transform:translateX(-50%) translateY(0);opacity:1;}
#toast.err{background:#7f1d1d;border-color:#ef4444;}
#toast.ok{background:#064e3b;border-color:#10b981;}
</style>
</head>
<body>
<header>
  <div class="top-row">
    <div class="title">nPilot 실시간 튜닝</div>
    <button class="btn" onclick="loadState(true)">새로고침</button>
  </div>
  <div class="meta">
    <span id="status-pill" class="pill offroad">상태 확인중</span>
    <span id="car-pill" class="pill">차량: -</span>
    <span id="url-text">-</span>
  </div>
</header>
<div class="tabs" id="tabs"></div>
<main id="app"><div class="card">불러오는 중...</div></main>
<div id="toast"></div>
<script>
const TABS = [
  {id:"scc_v3", label:"종방향 (SCC)"},
  {id:"common", label:"공통·조향"},
  {id:"params", label:"nPilot 설정"},
  {id:"lat_extra", label:"토크/INDI"},
  {id:"backup", label:"백업/초기화"}
];
let activeTab = "scc_v3";
let state = null;
const timers = {};

function showToast(msg, kind){
  const el = document.getElementById("toast");
  el.textContent = msg;
  el.className = "show " + (kind || "ok");
  clearTimeout(timers._toast);
  timers._toast = setTimeout(() => { el.className = ""; }, 1800);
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
    throw new Error(data.error || ("HTTP " + res.status));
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
  const sp = document.getElementById("status-pill");
  sp.textContent = d.onroad ? "주행 중 (Onroad)" : "오프로드 (Offroad)";
  sp.className = "pill " + (d.onroad ? "onroad" : "offroad");
  document.getElementById("car-pill").textContent = "차량: " + (d.selected_car || "자동 인식");
  document.getElementById("url-text").textContent = d.url || window.location.origin;
}

function renderTabs(){
  const root = document.getElementById("tabs");
  root.innerHTML = "";
  TABS.forEach(t => {
    const b = document.createElement("button");
    b.className = "tab" + (t.id === activeTab ? " active" : "");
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
      <div class="val-box"><span class="val-badge ${changed ? "changed" : ""}">${fmtNum(cur, spec.step)}${spec.unit ? " " + spec.unit : ""}</span></div>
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

function renderGroupSection(container, groupId, title){
  const bar = document.createElement("div");
  bar.className = "group-bar";
  bar.innerHTML = `<div class="sec-label" style="margin:0">${title}</div><button class="btn">이 그룹 초기화</button>`;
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
  container.appendChild(bar);
  (state.schema[groupId] || []).forEach(spec => container.appendChild(makeFieldCard(groupId, spec)));
}

function renderParamsTab(root){
  const onroad = state.device.onroad;
  const live = state.params_schema.filter(p => !p.requires_reboot);
  const locked = state.params_schema.filter(p => p.requires_reboot);

  const l1 = document.createElement("div");
  l1.className = "sec-label";
  l1.textContent = "실시간 변경 가능 설정";
  root.appendChild(l1);

  live.forEach(spec => root.appendChild(makeParamCard(spec, false)));

  const l2 = document.createElement("div");
  l2.className = "sec-label";
  l2.textContent = "차량/제어 핵심 설정 (변경 후 재부팅 필요)";
  root.appendChild(l2);

  if(onroad){
    const b = document.createElement("div");
    b.className = "banner warn";
    b.textContent = "현재 주행 중(Onroad)이므로 안전을 위해 재부팅이 필요한 차량 설정은 잠겨 있습니다.";
    root.appendChild(b);
  }
  locked.forEach(spec => root.appendChild(makeParamCard(spec, onroad)));
}

function makeParamCard(spec, disabled){
  const cur = state.params[spec.key];
  const card = document.createElement("div");
  card.className = "card";
  if(spec.kind === "choice_int"){
    card.innerHTML = `<div class="card-title">${spec.label}</div><div class="card-desc">${spec.desc}</div><div class="choices"></div>`;
    const box = card.querySelector(".choices");
    spec.choices.forEach((cval, idx) => {
      const btn = document.createElement("button");
      btn.className = "choice-btn" + (Number(cur) === Number(cval) ? " active" : "");
      btn.textContent = spec.labels[idx];
      btn.disabled = disabled;
      btn.onclick = async () => {
        try{
          const r = await api("/api/params", {key: spec.key, value: cval});
          state.params[spec.key] = r.value;
          renderBody();
          showToast(spec.label + " → " + spec.labels[idx], "ok");
        }catch(e){
          showToast(e.message, "err");
        }
      };
      box.appendChild(btn);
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
      const r = await api("/api/params", {key: spec.key, value: nv});
      state.params[spec.key] = r.value;
      btn.classList.toggle("on", Boolean(r.value));
      showToast(r.requires_reboot ? "저장됨 (재부팅 후 적용)" : "설정 저장됨", "ok");
    }catch(e){
      showToast(e.message, "err");
      loadState(false);
    }
  };
  return card;
}

function renderBackupTab(root){
  const jsonStr = JSON.stringify({ntune: state.ntune}, null, 2);
  const c1 = document.createElement("div");
  c1.className = "card";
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
  root.appendChild(c1);
}

function renderBody(){
  const root = document.getElementById("app");
  root.innerHTML = "";
  if(!state) return;
  if(activeTab === "scc_v3"){
    renderGroupSection(root, "scc_v3", "종방향 가감속 · 정차 거리 (EV4 적용)");
  }else if(activeTab === "common"){
    renderGroupSection(root, "common", "공통 · 조향 설정 (EV4 적용)");
  }else if(activeTab === "params"){
    renderParamsTab(root);
  }else if(activeTab === "lat_extra"){
    const b = document.createElement("div");
    b.className = "banner";
    b.textContent = "안내: 기아 EV4는 각도제어(ANGLE_CONTROL) 차량으로, 아래 토크/INDI 항목은 토크 제어 차량 전용입니다.";
    root.appendChild(b);
    renderGroupSection(root, "lat_torque_v4", "토크 조향 (lat_torque_v4)");
    renderGroupSection(root, "lat_indi", "INDI 조향 (lat_indi)");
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
  ):
    self.conf_path = conf_path
    self.params = params if params is not None else Params()
    self.write_lock = threading.Lock()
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

  def _send_html(self, status: int, html: str) -> None:
    body = html.encode("utf-8")
    self.send_response(status)
    self._send_common_headers("text/html; charset=utf-8", len(body))
    self.end_headers()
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

  def do_GET(self) -> None:
    path = urlparse(self.path).path
    if path == "/" or path == "/index.html":
      self._send_html(200, _HTML_PAGE)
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
        # Pre-validate values cleanly before writing any file
        from openpilot.selfdrive.controls.ntune import _normalize_schema_value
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
        else:
          raise ValueError(f"Unsupported param kind: {kind}")
      except (TypeError, ValueError) as exc:
        self._send_json(400, {"ok": False, "error": str(exc)})
        return

    self._send_json(
      200,
      {"ok": True, "key": key, "value": written, "requires_reboot": bool(spec["requires_reboot"])},
    )


def create_server(
  host: str = DEFAULT_HOST,
  port: int = DEFAULT_PORT,
  *,
  conf_path: str | None = None,
  params: Any | None = None,
) -> NTuneWebServer:
  return NTuneWebServer((host, port), NTuneWebHandler, conf_path=conf_path, params=params)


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
