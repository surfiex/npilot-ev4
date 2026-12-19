"""Kia EV4 Full-Harness CAN-FD Catalog, Offline Auto-Correlator & Live Bit-Diff Engine.

Provides:
1) Authoritative Kia EV4 (Bus 0 ECAN / Bus 1 ACAN / Bus 2 CAM) signal registry & 7-category classifier
2) Offline rlog corpus profiler: scans realdata segments, detects HKG CRC-16 XOR constants,
   rolling counters, byte behavior profiles, and Pearson correlations against 14 ground-truth signals
3) On-demand live CAN Bit-Diff Finder & Bus Snapshot controller for nTune Web (:8080) with
   ZERO background overhead when idle and persistent user discovery storage (/data/ev4_can_discoveries.json).
"""
from __future__ import annotations

import argparse
from collections import Counter, defaultdict
import glob
import json
import math
import os
import re
import struct
import threading
import time
from typing import Any

from openpilot.common.basedir import BASEDIR

# 7 standardized EV4 CAN-FD categories
CAN_CATEGORIES: list[dict[str, str]] = [
  {"id": "powertrain", "label": "파워트레인 · 구동 · 제동", "short": "구동·제동", "color": "#2563eb"},
  {"id": "chassis", "label": "조향 · 섀시 · 동역학", "short": "조향·섀시", "color": "#0891b2"},
  {"id": "adas", "label": "레이더 · 카메라 · ADAS", "short": "레이더·ADAS", "color": "#7c3aed"},
  {"id": "navi", "label": "내비 · ADASIS · TBT · TSR · GPS", "short": "내비·TSR", "color": "#059669"},
  {"id": "bms", "label": "BMS · 고전압배터리 · 열관리", "short": "BMS·열관리", "color": "#d97706"},
  {"id": "body", "label": "바디 · 스위치 · 운전자입력", "short": "바디·스위치", "color": "#db2777"},
  {"id": "diag_nm", "label": "진단(UDS) · 네트워크(NM) · 고정", "short": "진단·NM·고정", "color": "#64748b"},
]
CAN_CATEGORY_MAP: dict[str, dict[str, str]] = {c["id"]: c for c in CAN_CATEGORIES}

# One-tap presets for parked / live CAN Bit-Diff discovery in nTune Web
CAN_DIFF_PRESETS: list[dict[str, Any]] = [
  {"id": "driver_door", "label": "운전석 도어 열기/닫기", "category": "body", "hint": "확정: 0x3E2 B08 bit0 / 0x170 B15 bit2 / 0x3E1 B08 (재검증용)"},
  {"id": "passenger_door", "label": "조수석/뒷문 열기", "category": "body", "hint": "미발굴 — 기준선 2초 후 조수석 또는 뒷문을 열어 0x3E2 나머지 비트를 확인하세요"},
  {"id": "seatbelt", "label": "안전벨트 체결/해제", "category": "body", "hint": "확정: 0x3E0 B03 bit0 & B11 bit1 / 0x20A B04 bit6 / 0x3D3 B05 bit2 (재검증용)"},
  {"id": "regen_paddle_left", "label": "회생 패들 (-) 좌측", "category": "powertrain", "hint": "확정: 0x10B B11 bit3 (0x20→0x28, 재검증용)"},
  {"id": "regen_paddle_right", "label": "회생 패들 (+) 우측", "category": "powertrain", "hint": "확정: 0x10B B11 bit1 (0x20→0x22, 재검증용)"},
  {"id": "drive_mode", "label": "드라이브 모드 변경", "category": "body", "hint": "확정: 버튼 0x389 B18 bit6 / 모드 마스터 0x205 B03 / 구동맵 0x035 B07 (재검증용)"},
  {"id": "wiper", "label": "와이퍼 조작 (우천감지)", "category": "body", "hint": "확정: 스토크 0x404 B03 bit6·B04 bit0 / 모터 작동 0x3D7 B04 bit2 (재검증용)"},
  {"id": "highbeam", "label": "상향등 / 패싱 레버", "category": "body", "hint": "확정: 레버 0x404 B03 bit4 / 램프 0x35A·0x35B B04 bit0 / 계기판 0x3D4 B04 bit2"},
  {"id": "hazard", "label": "비상등 켜기/끄기", "category": "body", "hint": "확정: 스위치 래치 0x3E1 B10 bit6 / 램프 0x35A·0x35B B05 bit0 / 0x3E3 B11"},
  {"id": "autohold", "label": "오토홀드 버튼", "category": "powertrain", "hint": "확정: 0x060(ESP_STATUS) B27 AVH_LAMP/AVH_I_LAMP (0x30↔0x04)"},
  {"id": "trunk_charge", "label": "트렁크 / 충전구 / 기타", "category": "body", "hint": "미발굴 — 기준선 2초 후 트렁크·충전구 등 확인하고 싶은 스위치를 1회 조작하세요"},
  {"id": "custom", "label": "자유 실험 (직접 입력)", "category": "body", "hint": "아무 조작이나 1가지만 수행하면 기준선 대비 바뀐 안정 비트만 자동 추출합니다"},
]

# Bus 2 camera-originated CAN IDs on Kia EV4 (all other Bus 2 IDs are Panda mirrors of Bus 0)
BUS2_CAMERA_ORIGIN_ADDRS: frozenset[int] = frozenset({
  0x0CB, 0x12A, 0x160, 0x161, 0x162, 0x18B, 0x18C, 0x18D,
  0x1A0, 0x1BA, 0x1BB, 0x1DA, 0x1E0, 0x1E5, 0x1EA, 0x200,
  0x2D6, 0x327, 0x328, 0x345, 0x38C, 0x3BE, 0x17FC007A,
})

# Multi-bus collision IDs (same CAN ID means completely different things on Bus 0 vs Bus 1)
MULTIBUS_COLLISION_ADDRS: dict[int, str] = {
  0x165: "Bus 0 (24B)=SPAS1 vs Bus 1 (16B)=ACAN 보조",
  0x215: "Bus 0 (32B)=BMS 93셀 전압 (DBC명 RADAR_0x215 오기 주의)",
  0x21A: "Bus 0 (32B)=BMS SOC 백업 (DBC명 RADAR_0x21a 오기 주의)",
  0x235: "Bus 0 (32B, 5Hz)=BMS 팩전압·SOC vs Bus 1 (32B, 33.4Hz)=코너 레이더 #0",
  0x363: "Bus 0 (16B, 10Hz)=ADASIS POSITION vs Bus 1 (32B, 20Hz)=카메라 차선 다항식",
  0x364: "Bus 0 (16B, 5Hz)=ADASIS HDA_INFO vs Bus 1 (32B, 20Hz)=카메라 차선 다항식",
  0x380: "Bus 0 (8B, 5Hz)=ECAN 내비 보조 vs Bus 1 (24B, 20Hz)=A-CAN 구간단속·스쿨존",
  0x3A0: "Bus 0 (16B, 5Hz)=TPMS 4륜 공기압 vs Bus 1 (32B, 20Hz)=전방 레이더 헤더",
  0x3C1: "Bus 0 (24B, 5Hz)=BLINKER_STALKS vs Bus 1 (24B, 20Hz)=전방 레이더 #28",
}

# Ground-truth labels (Korean) for auto-correlation reporting
GT_LABELS_KO: dict[str, str] = {
  "v_ego_kph": "차속 (km/h · 0x0A0)",
  "accel_pedal": "가속 페달 개도 (0x035)",
  "brake_bar": "브레이크 유압 (bar · 0x060)",
  "steer_deg": "스티어링 조향각 (deg · 0x0EA)",
  "steer_torque": "운전자 스티어링 토크 (0x0EA)",
  "mdps_out_tq": "MDPS 출력 토크 (Nm · 0x0EA)",
  "yaw_rate": "요레이트 (deg/s · 0x04A)",
  "lat_g": "횡가속도 (g · 0x04A)",
  "long_g": "종가속도 (g · 0x04A)",
  "batt_kw": "고전압 배터리 전력 (kW · 0x2FA×0x235)",
  "batt_current_a": "고전압 팩 전류 (A · 0x2FA)",
  "batt_soc": "배터리 표시 SOC (% · 0x2FA)",
  "batt_temp": "배터리 평균 온도 (°C · 0x2FA)",
  "lead_dist": "전방 선행차 거리 (m · 0x1A0)",
  "ambient_dark": "야간/터널 조도 (0x2BA)",
}

# Maps correlated ground truth -> best automatic category guess for unknown IDs
GT_TO_CATEGORY: dict[str, str] = {
  "v_ego_kph": "powertrain",
  "accel_pedal": "powertrain",
  "brake_bar": "powertrain",
  "steer_deg": "chassis",
  "steer_torque": "chassis",
  "mdps_out_tq": "chassis",
  "yaw_rate": "chassis",
  "lat_g": "chassis",
  "long_g": "chassis",
  "batt_kw": "bms",
  "batt_current_a": "bms",
  "batt_soc": "bms",
  "batt_temp": "bms",
  "lead_dist": "adas",
  "ambient_dark": "adas",
}


def _build_known_ev4_signals() -> dict[tuple[int, int], dict[str, str]]:
  """Build authoritative (bus, addr) -> metadata dictionary verified on Kia EV4."""
  known: dict[tuple[int, int], dict[str, str]] = {
    # === Bus 0: Powertrain / Drive / Brake ===
    (0, 0x035): {"name": "ACCELERATOR", "category": "powertrain", "status": "decoded", "dir": "RX",
                 "desc": "가속 페달 개도(dat[5]) + 변속 기어(dat[24]&7) + 드라이브 모드 구동맵(dat[7]: 0x05 노멀/0x09 스포츠/0x01 에코) · +2 카운터"},
    (0, 0x060): {"name": "ESP_STATUS", "category": "powertrain", "status": "decoded", "dir": "RX",
                 "desc": "브레이크 유압(0.1 bar/LSB) · AutoHold(dat[27] AVH_LAMP/AVH_I_LAMP: 0x30 대기↔0x04 OFF)·SCC Hold 인터록 · TCS"},
    (0, 0x065): {"name": "BRAKE", "category": "powertrain", "status": "partial", "dir": "RX",
                 "desc": "IEB 제동·회생 협조 고속 프레임(100Hz, DBC 정의 · dat[25] 정밀차속 r=+1.000)"},
    (0, 0x120): {"name": "EV4_MOTOR_RPM", "category": "powertrain", "status": "decoded", "dir": "RX",
                 "desc": "EV4 전륜 구동 모터 회전수(int16_le @ dat[3:5], 50Hz, CRC-16 ^ 0x9F5B · 91.24 RPM/(km/h) 고정 감속비 검증 · 후진 음수 → HUD Page 1·5 & 웹 배터리)"},
    (0, 0x130): {"name": "GEAR_SHIFTER", "category": "powertrain", "status": "decoded", "dir": "RX",
                 "desc": "EV4 변속 레버 상태(50Hz · 주 기어는 0x035에서 판독)"},
    (0, 0x175): {"name": "TCS", "category": "powertrain", "status": "decoded", "dir": "RX+TX(B2)",
                 "desc": "운전자 브레이크 · ACC_REQ/Enable · 브레이크등(회생 포함) · EPB"},
    (0, 0x2E0): {"name": "MANUAL_SPEED_LIMIT_ASSIST", "category": "powertrain", "status": "decoded", "dir": "RX",
                 "desc": "수동 속도제한 보조(MSLA) 활성 상태"},
    # === Bus 0: Chassis / Steering / Dynamics ===
    (0, 0x04A): {"name": "IMU_01_10ms", "category": "chassis", "status": "decoded", "dir": "RX",
                 "desc": "100Hz 4축 IMU(요레이트 · 횡/종 G · 롤레이트, EMA α=0.25)"},
    (0, 0x0A0): {"name": "WHEEL_SPEEDS", "category": "chassis", "status": "decoded", "dir": "RX",
                 "desc": "4륜 휠속도(0.03125 km/h) · 4륜 슬립 감지 · 후륜 회전방향(wheel_rollback)"},
    (0, 0x0EA): {"name": "MDPS", "category": "chassis", "status": "decoded", "dir": "RX+TX(B2)",
                 "desc": "EV4 주 조향각(EstStrAngl) · 운전자 토크(임계 300) · 조향 폴트 · 스포츠 조향맵(dat[7] bit5=1) · Bus2 핸즈온 주입"},
    (0, 0x125): {"name": "STEERING_SENSORS", "category": "chassis", "status": "decoded", "dir": "RX",
                 "desc": "스티어링 휠 각도 및 각속도(차분 부호 복원)"},
    (0, 0x3A0): {"name": "TPMS", "category": "chassis", "status": "decoded", "dir": "RX",
                 "desc": "4륜 타이어 공기압(PSI) → 외장 HUD 표시 및 저압(<31 PSI) 경고"},
    # === Bus 0: ADAS / Control TX / Camera Aux ===
    (0, 0x0CB): {"name": "LFA_ALT", "category": "adas", "status": "decoded", "dir": "TX",
                 "desc": "EV4 각도조향 주 제어 명령(100Hz · 상한 176.7° · 토크게인)"},
    (0, 0x11A): {"name": "FR_CMR_01_10ms", "category": "adas", "status": "partial", "dir": "RX",
                 "desc": "전방 카메라 10ms 고속 동기화 프레임(100Hz)"},
    (0, 0x12A): {"name": "LFA", "category": "adas", "status": "decoded", "dir": "TX",
                 "desc": "각도조향 시 보조 LFA 동기화 송신(100Hz)"},
    (0, 0x160): {"name": "ADRV_0x160", "category": "adas", "status": "decoded", "dir": "TX",
                 "desc": "카메라 원천 ADAS 프레임 포워딩(50Hz)"},
    (0, 0x161): {"name": "CCNC_0x161", "category": "adas", "status": "decoded", "dir": "TX",
                 "desc": "계기판 차선/모드 하이라이트(E2E 초록·차선 파랑·개입 주황) 제어 송신"},
    (0, 0x162): {"name": "CCNC_0x162", "category": "adas", "status": "decoded", "dir": "TX",
                 "desc": "계기판 선행차·코너차·표지판 포워딩 송신"},
    (0, 0x165): {"name": "SPAS1", "category": "adas", "status": "decoded", "dir": "RX+TX",
                 "desc": "SPAS2(0x16A) 50Hz CRC 페어 동기화(CRC-16 ^ 0x819D)"},
    (0, 0x16A): {"name": "SPAS2", "category": "adas", "status": "decoded", "dir": "RX+TX",
                 "desc": "ATC·자동추월 무충돌 자동 깜빡이 송신(dat[16]=0x60/0x80, CRC ^ 0x9F5B)"},
    (0, 0x180): {"name": "CAM_0x180", "category": "adas", "status": "partial", "dir": "RX",
                 "desc": "카메라 보조 상태(50Hz, DBC 정의)"},
    (0, 0x185): {"name": "CAM_0x185", "category": "adas", "status": "partial", "dir": "RX",
                 "desc": "카메라 보조 상태(50Hz, DBC 정의)"},
    (0, 0x1A0): {"name": "SCC_CONTROL", "category": "adas", "status": "decoded", "dir": "TX",
                 "desc": "SCC2 종방향 가감속·정차(StopReq)·오토회생 패스스루 송신(50Hz)"},
    (0, 0x1B5): {"name": "FR_CMR_03_50ms", "category": "adas", "status": "decoded", "dir": "RX",
                 "desc": "전방 카메라 좌/우 차선 인식 품질(0~7) 및 이탈 상태"},
    (0, 0x1BA): {"name": "ADAS_CMD_50_50ms", "category": "adas", "status": "decoded", "dir": "RX",
                 "desc": "순정 후측방 경보(BSD) ECAN 측 프레임"},
    (0, 0x1DA): {"name": "ADRV_0x1da", "category": "adas", "status": "partial", "dir": "TX",
                 "desc": "ADAS 보조 설정/상태(1Hz, 카메라 원천 포워딩)"},
    (0, 0x1E0): {"name": "LFAHDA_CLUSTER", "category": "adas", "status": "decoded", "dir": "TX",
                 "desc": "계기판 HDA/LFA 아이콘 표시 및 핸즈오프 팝업/경고음 억제"},
    (0, 0x1E5): {"name": "BLINDSPOTS_FRONT_CORNER_1", "category": "adas", "status": "decoded", "dir": "RX",
                 "desc": "좌/우 전측방 BSD 인디케이터(dat[13] bit4/bit3)"},
    (0, 0x1EA): {"name": "ADRV_0x1ea", "category": "adas", "status": "decoded", "dir": "TX",
                 "desc": "계기판 차선변경 애니메이션·곡률·코너 감지 포워딩 송신"},
    (0, 0x200): {"name": "ADRV_0x200", "category": "adas", "status": "decoded", "dir": "TX",
                 "desc": "계기판 차간거리 단계(TauGapSet 1~4) 동기화"},
    (0, 0x2BA): {"name": "FR_CMR_04_40ms", "category": "adas", "status": "decoded", "dir": "RX",
                 "desc": "순정 조도/야간 센서(IFSref_ILLAmbtSta >= 1 → HUD 다크 자동전환)"},
    (0, 0x2BC): {"name": "CAM_0x2bc", "category": "adas", "status": "partial", "dir": "RX",
                 "desc": "카메라 보조 상태(5Hz, DBC 정의)"},
    (0, 0x345): {"name": "ADRV_0x345", "category": "adas", "status": "partial", "dir": "TX",
                 "desc": "ADAS 보조 상태(5Hz, 카메라 원천 포워딩)"},
    (0, 0x36A): {"name": "BLINDSPOTS_FRONT_CORNER_2", "category": "adas", "status": "partial", "dir": "RX",
                 "desc": "전측방 코너 사각지대 보조(20Hz)"},
    # === Bus 0: Navi / ADASIS / TBT / TSR / GPS ===
    (0, 0x093): {"name": "ADASIS_EVENT_093", "category": "navi", "status": "decoded", "dir": "RX",
                 "desc": "전방 고정/이동/후방(0x321) 과속카메라 · 과속방지턱 · 스쿨존 프리뷰"},
    (0, 0x094): {"name": "ADASIS_PROFILE_094", "category": "navi", "status": "decoded", "dir": "RX",
                 "desc": "본선 도로 곡률(커브 사전 감속) · 구간단속 구간 길이/제한속도"},
    (0, 0x098): {"name": "ADASIS_RAMP_098", "category": "navi", "status": "decoded", "dir": "RX",
                 "desc": "IC/JC 램프 곡률(램프 진입 전 사전 감속)"},
    (0, 0x099): {"name": "ADASIS_SEGMENT_099", "category": "navi", "status": "decoded", "dir": "RX",
                 "desc": "선택 경로 상태(route_state) · 도로 등급 · 세그먼트 차선 수"},
    (0, 0x09A): {"name": "ADASIS_STUB_09A", "category": "navi", "status": "decoded", "dir": "RX",
                 "desc": "전방 분기/출구 스텁 거리·각도(무목적지 IC 안내 & 오진입 차단)"},
    (0, 0x1FA): {"name": "FR_CMR_02_100ms", "category": "navi", "status": "decoded", "dir": "RX",
                 "desc": "전방카메라 ISLA/TSR 제한속도 · 결빙경고 · 어린이보호/보조표지"},
    (0, 0x206): {"name": "CANFD_VEHICLE_GPS", "category": "navi", "status": "decoded", "dir": "RX",
                 "desc": "차량 순정 CAN-FD GPS(위도·경도·헤딩·속도, 35m 프리징 감지)"},
    (0, 0x2A3): {"name": "EV4_TBT_NAVI", "category": "navi", "status": "decoded", "dir": "RX",
                 "desc": "순정 내비 / CarPlay TMap TBT(회전·분기·회전교차로·남은거리)"},
    (0, 0x363): {"name": "ADASIS_POSITION_363", "category": "navi", "status": "decoded", "dir": "RX",
                 "desc": "ADASIS 경로 오프셋 · 구간단속 평균속도 · 지도 차선 수(16B 한정)"},
    (0, 0x364): {"name": "CANFD_HDA_INFO_364", "category": "navi", "status": "decoded", "dir": "RX",
                 "desc": "도로등급 · 제한속도 · 터널 · 톨게이트 · 과속카메라 활성(MapSource==2)"},
    (0, 0x380): {"name": "CANFD_NAVI_STATUS_380_B0", "category": "navi", "status": "partial", "dir": "RX",
                 "desc": "ECAN 8B 내비 보조(구간단속은 Bus 1 24B 0x380 사용)"},
    # === Bus 0: BMS / High-Voltage Battery ===
    (0, 0x055): {"name": "EV4_BMS_CELL_MINMAX", "category": "bms", "status": "decoded", "dir": "RX",
                 "desc": "고전압 셀 최고/최저 전압(mV) → 셀 편차(ΔmV) 산출"},
    (0, 0x150): {"name": "EV4_BMS_MOD_TEMPS", "category": "bms", "status": "decoded", "dir": "RX",
                 "desc": "배터리 4모듈 개별 온도(int8 × 4, °C)"},
    (0, 0x215): {"name": "EV4_BMS_93CELL_MUX", "category": "bms", "status": "decoded", "dir": "RX",
                 "desc": "93개 개별 셀 전압 멀티플렉스(13셀×uint16 mV · DBC명 RADAR 오기 주의)"},
    (0, 0x216): {"name": "EV4_BMS_AUX_216", "category": "bms", "status": "partial", "dir": "RX",
                 "desc": "BMS 인접 보조 프레임(5Hz, DBC명 RADAR_0x216)"},
    (0, 0x21A): {"name": "EV4_BMS_SOC_BACKUP1", "category": "bms", "status": "decoded", "dir": "RX",
                 "desc": "표시 SOC 1차 백업 + 초기 1~3번 셀 전압 보강(1Hz)"},
    (0, 0x225): {"name": "EV4_BMS_EXT_225", "category": "bms", "status": "partial", "dir": "RX",
                 "desc": "BMS 확장 모니터링 후보(10Hz, EV4_BATT_CAN_ADDRS 사전 등록)"},
    (0, 0x235): {"name": "EV4_BMS_PACK_V_SOC", "category": "bms", "status": "decoded", "dir": "RX",
                 "desc": "고전압 팩 전압(0.1V) · BMS SOC(0.5%) · Bus1 코너레이더와 분리"},
    (0, 0x255): {"name": "EV4_BMS_EXT_255", "category": "bms", "status": "partial", "dir": "RX",
                 "desc": "BMS 확장 모니터링 후보(5Hz, EV4_BATT_CAN_ADDRS 사전 등록)"},
    (0, 0x2B5): {"name": "EV4_BMS_DTE", "category": "bms", "status": "decoded", "dir": "RX",
                 "desc": "주행가능거리 DTE(km, 드라이브 모드별 실시간 보정: 노멀/스포츠/에코) → 예상 전비(km/kWh) 자동 산출"},
    (0, 0x2FA): {"name": "EV4_BMS_SOC_CURR_TEMP", "category": "bms", "status": "decoded", "dir": "RX",
                 "desc": "표시 SOC 1순위(0.5%) · 팩 전류(0.1A) · 배터리 최저/최고 온도(°C)"},
    (0, 0x320): {"name": "EV4_BMS_SOC_BACKUP2", "category": "bms", "status": "decoded", "dir": "RX",
                 "desc": "표시 SOC 2차 백업(dat[7]×0.5%)"},
    # === Bus 0: Body / Switches / Driver Input ===
    (0, 0x000): {"name": "EV4_DOOR_WAKE_EVT_000", "category": "body", "status": "partial", "dir": "RX",
                 "desc": "EV4 도어 열림(dat[2]=0x01)·시동 OFF(0x00) 이벤트 트리거 프레임"},
    (0, 0x0BE): {"name": "EV4_DOOR_LATCH_EVT_0BE", "category": "body", "status": "partial", "dir": "RX",
                 "desc": "EV4 도어 닫힘 완료 0.8s 후 150ms 이벤트 펄스(CRC-16 ^ 0x041D · dat[6:8]=0x30 0x09)"},
    (0, 0x10B): {"name": "CRUISE_BUTTONS_ALT2", "category": "body", "status": "decoded", "dir": "RX+TX(B2)",
                 "desc": "EV4 물리 크루즈/LFA 버튼(dat[10]) + 회생제동 패들(dat[11]: 기본 0x20, bit3 0x08=좌측(-), bit1 0x02=우측(+))"},
    (0, 0x170): {"name": "EV4_DOOR_INTERLOCK_50HZ", "category": "body", "status": "partial", "dir": "RX",
                 "desc": "EV4 고속 바디/도어 인터록(50Hz, CRC-16 ^ 0x041D · dat[15] bit2=1 운전석 도어 열림)"},
    (0, 0x1AA): {"name": "CRUISE_BUTTONS_ALT", "category": "body", "status": "decoded", "dir": "RX",
                 "desc": "계기판 차속(CLU_SPEED) · 속도단위(km/h) · 드라이브 모드 표시(dat[9]: 0x00/0x08/0x28)"},
    (0, 0x205): {"name": "EV4_DRIVE_MODE_STATE", "category": "body", "status": "decoded", "dir": "RX",
                 "desc": "EV4 통합 드라이브 모드 마스터(5Hz, CRC-16 ^ 0x819D · dat[3]: 0x02 노멀/0x05 스포츠/0x00·0x01·0x04 에코·마이·스노우 · DTE 555/538/571km 검증)"},
    (0, 0x20A): {"name": "EV4_SRS_SEATBELT_10HZ", "category": "body", "status": "decoded", "dir": "RX",
                 "desc": "EV4 고속 운전석 안전벨트/SRS 상태(10Hz, CRC-16 ^ 0x041D · dat[4] bit6=1 체결 / 0 미체결 · 104km/h 주행 검증)"},
    (0, 0x35A): {"name": "EV4_HEADLAMP_LEFT", "category": "body", "status": "decoded", "dir": "RX",
                 "desc": "EV4 좌측 LED 헤드램프 제어(5Hz, CRC-16 ^ 0x041D · dat[4] bit0=상향등, dat[5] bit0=전면 방향지시등/비상등)"},
    (0, 0x35B): {"name": "EV4_HEADLAMP_RIGHT", "category": "body", "status": "decoded", "dir": "RX",
                 "desc": "EV4 우측 LED 헤드램프 제어(5Hz, CRC-16 ^ 0x041D · dat[4] bit0=상향등, dat[5] bit0=전면 방향지시등/비상등)"},
    (0, 0x389): {"name": "EV4_DRIVE_MODE_BTN", "category": "body", "status": "decoded", "dir": "RX",
                 "desc": "EV4 스티어링 드라이브 모드 물리 버튼(5Hz · dat[18] bit6=1 누름 펄스 0x00→0x40, dat[2] 이벤트 카운터)"},
    (0, 0x3C1): {"name": "BLINKER_STALKS", "category": "body", "status": "decoded", "dir": "RX",
                 "desc": "방향지시등 스토크 보조 상태(5Hz · Bus1 레이더 #28과 분리)"},
    (0, 0x3D3): {"name": "EV4_SEATBELT_WARN_3D3", "category": "body", "status": "partial", "dir": "RX",
                 "desc": "EV4 계기판 안전벨트 미체결 경고등(5Hz, CRC-16 ^ 0x9F5B · dat[5] bit2=1 미체결 경고 ON / 0 체결 OFF)"},
    (0, 0x3D4): {"name": "EV4_CLUSTER_LAMPS_3D4", "category": "body", "status": "partial", "dir": "RX",
                 "desc": "EV4 계기판 표시등/바디 상태(25Hz, CRC-16 ^ 0x9F5B · dat[4] bit2=상향등 표시등, dat[16:21] 드라이브모드 연동)"},
    (0, 0x3D5): {"name": "EV4_DOOR_EDGE_3D5", "category": "body", "status": "partial", "dir": "RX",
                 "desc": "EV4 운전석 도어 열림 이벤트 펄스(5Hz, CRC-16 ^ 0x9F5B · dat[10] bit1=1 120ms 열림 엣지)"},
    (0, 0x3D7): {"name": "EV4_WIPER_MOTOR_STATUS", "category": "body", "status": "decoded", "dir": "RX",
                 "desc": "EV4 와이퍼 모터 작동/파킹 상태(5Hz, CRC-16 ^ 0x819D · dat[4] bit2=0 작동중 / 1 파킹완료, dat[5] 단수 · 우천감지 활용 가능)"},
    (0, 0x3DB): {"name": "EV4_DOOR_CLOSE_3DB", "category": "body", "status": "partial", "dir": "RX",
                 "desc": "EV4 운전석 도어 닫힘 이벤트 펄스(5Hz, CRC-16 ^ 0x9F5B · dat[11] bit6 & dat[16] bit6..7 닫힘 엣지)"},
    (0, 0x3E0): {"name": "EV4_SEATBELT_STATUS", "category": "body", "status": "decoded", "dir": "RX",
                 "desc": "EV4 운전석 안전벨트 주 상태(5Hz, CRC-16 ^ 0x819D · dat[3] bit0=1 & dat[11] bit1=1 체결 / 0 미체결 · 0x411 대체, 104km/h 주행 검증)"},
    (0, 0x3E1): {"name": "EV4_HAZARD_DOOR_STATUS", "category": "body", "status": "decoded", "dir": "RX",
                 "desc": "EV4 비상등 스위치 래치(dat[10] bit6=1 ON, 점멸 무관 유지) + 운전석 도어 상태(dat[8] 0xA5→0xC5)"},
    (0, 0x3E2): {"name": "EV4_DRIVER_DOOR", "category": "body", "status": "decoded", "dir": "RX",
                 "desc": "EV4 운전석 도어 주 상태(5Hz, CRC-16 ^ 0x041D · dat[8] bit0=1 열림 / 0 닫힘 · 0x411 대체, carstate.doorOpen 연동)"},
    (0, 0x3E3): {"name": "BLINKERS_ALT", "category": "body", "status": "decoded", "dir": "RX",
                 "desc": "EV4 물리 깜빡이 레버(dat[9]) + 외부 램프/비상등 점멸(dat[11]: 0xB4↔0xAA) 분리 프레임"},
    (0, 0x401): {"name": "EV4_BODY_DOOR_EVENT_401", "category": "body", "status": "partial", "dir": "RX",
                 "desc": "EV4 바디 도어 열림/닫힘 엣지(dat[11] bit0) 및 웰컴/실내등 시퀀스(dat[16] 0x10→0x13→0x12→0x10)"},
    (0, 0x404): {"name": "EV4_STALK_WIPER_HIGHBEAM", "category": "body", "status": "decoded", "dir": "RX",
                 "desc": "EV4 와이퍼·상향등 통합 스토크(5Hz, CRC-16 ^ 0x819D · dat[3] bit4=상향등/패싱, bit6=와이퍼 미스트, dat[4] bit0=와이퍼 레버)"},
    (0, 0x478): {"name": "DRIVE_MODE", "category": "body", "status": "partial", "dir": "RX",
                 "desc": "보조/종료 이벤트 프레임(CRC-16 ^ 0x5F29 · EV4 실제 드라이브 모드 버튼은 0x389 dat[18] bit6, 상태는 0x205 dat[3])"},
    # === Bus 1: ACAN Radar / Camera / TSR ===
    (1, 0x100): {"name": "ACAN_ACCEL_BRAKE_ALT", "category": "powertrain", "status": "partial", "dir": "RX",
                 "desc": "ACAN 고속 가감속·동역학 동기화 프레임(100Hz)"},
    (1, 0x110): {"name": "ACAN_LKAS_ALT", "category": "adas", "status": "partial", "dir": "RX",
                 "desc": "ACAN 고속 조향/LKAS 동기화 프레임(100Hz)"},
    (1, 0x165): {"name": "ACAN_AUX_165", "category": "adas", "status": "partial", "dir": "RX",
                 "desc": "ACAN 16B 보조 프레임(50Hz · Bus 0 24B SPAS1과 무관)"},
    (1, 0x230): {"name": "CORNER_RADAR_HDR", "category": "adas", "status": "partial", "dir": "RX",
                 "desc": "코너 레이더 스캔 헤더/상태 프레임(33.4Hz)"},
    (1, 0x2F0): {"name": "ACAN_SYNC_2F0", "category": "adas", "status": "partial", "dir": "RX",
                 "desc": "ACAN 100Hz 8B 고속 동기화 프레임"},
    (1, 0x360): {"name": "CAM_LANE_POLY_360", "category": "adas", "status": "partial", "dir": "RX",
                 "desc": "전방 카메라 차선 다항식 클러스터(20Hz, 32B)"},
    (1, 0x361): {"name": "CAM_LANE_POLY_361", "category": "adas", "status": "partial", "dir": "RX",
                 "desc": "전방 카메라 차선 다항식 클러스터(20Hz, 32B)"},
    (1, 0x362): {"name": "CAM_0x362", "category": "adas", "status": "decoded", "dir": "RX",
                 "desc": "1순위 한국 차선 타입(점선/실선/경계)·색상(흰/황/파란 버스전용차로)·신뢰도(20Hz)"},
    (1, 0x363): {"name": "CAM_LANE_POLY_363", "category": "adas", "status": "partial", "dir": "RX",
                 "desc": "전방 카메라 차선 다항식(32B 20Hz · Bus 0 16B ADASIS와 분리)"},
    (1, 0x364): {"name": "CAM_LANE_POLY_364", "category": "adas", "status": "partial", "dir": "RX",
                 "desc": "전방 카메라 차선 다항식(32B 20Hz · Bus 0 16B HDA_INFO와 분리)"},
    (1, 0x380): {"name": "ACAN_TSR_SECTION_380", "category": "navi", "status": "decoded", "dir": "RX",
                 "desc": "A-CAN 구간단속(dat[10]==0x10) · 계기판 제한속도(dat[12], 스쿨존 30km/h)"},
    (1, 0x395): {"name": "ACAN_ADAS_395", "category": "adas", "status": "partial", "dir": "RX",
                 "desc": "ACAN 레이더/카메라 보조 상태(20Hz, 32B)"},
    (1, 0x3A0): {"name": "FRONT_RADAR_HDR", "category": "adas", "status": "partial", "dir": "RX",
                 "desc": "전방 레이더 스캔 헤더(32B 20Hz · Bus 0 16B TPMS와 분리)"},
    (1, 0x500): {"name": "ACAN_STATUS_500", "category": "adas", "status": "partial", "dir": "RX",
                 "desc": "ACAN 저주기 상태 프레임(5Hz, 16B)"},
  }

  # Bus 1 Corner Radar 20 tracks (0x235..0x248)
  for idx, addr in enumerate(range(0x235, 0x249)):
    known[(1, addr)] = {
      "name": f"CORNER_RADAR_TRK_{idx:02d}",
      "category": "adas",
      "status": "decoded",
      "dir": "RX",
      "desc": f"코너 레이더 다중 트랙 #{idx} (33.4Hz · d_rel/y_rel/v_rel · 오차 +0.10m/0.00m/s)",
    }

  # Bus 1 Front Radar 32 tracks (0x3A5..0x3C4)
  for idx, addr in enumerate(range(0x3A5, 0x3C5)):
    known[(1, addr)] = {
      "name": f"FRONT_RADAR_TRK_{idx:02d}",
      "category": "adas",
      "status": "decoded",
      "dir": "RX",
      "desc": f"전방 레이더 다중 트랙 #{idx} (20Hz · d_rel/y_rel/v_rel · 오차 -0.10m/0.00m/s)",
    }

  # Bus 1 Free-Space / Boundary candidate cluster (0x3D0..0x3D4)
  for idx, addr in enumerate(range(0x3D0, 0x3D5)):
    known[(1, addr)] = {
      "name": f"RADAR_FREESPACE_CAND_{idx}",
      "category": "adas",
      "status": "candidate",
      "dir": "RX",
      "desc": f"전방 레이더/퓨전 프리 스페이스·가드레일 배열 후보 #{idx} (20Hz, 31/32B 동적)",
    }

  # Bus 2 Camera-originated 23 frames
  bus2_meta: dict[int, tuple[str, str, str]] = {
    0x0CB: ("LFA_ALT (CAM 원천)", "decoded", "순정 카메라 각도조향 원천(콤마 4가 재작성 후 Bus 0 송신)"),
    0x12A: ("LFA (CAM 원천)", "decoded", "순정 카메라 LFA 원천(100Hz)"),
    0x160: ("ADRV_0x160 (CAM)", "decoded", "순정 카메라 ADAS 상태(50Hz)"),
    0x161: ("CCNC_0x161 (CAM)", "decoded", "2순위 차선 스타일(점/실선)·중앙선·HBA(20Hz)"),
    0x162: ("CCNC_0x162 (CAM)", "decoded", "과속점멸·표지판·날씨·후측방 보조·센서가림 폴트(fault_das)"),
    0x18B: ("CAM_RAW_0x18B", "partial", "순정 카메라 원천 ADAS 프레임(20Hz, 21/32B 변동)"),
    0x18C: ("CAM_RAW_0x18C", "partial", "순정 카메라 원천 ADAS 프레임(20Hz)"),
    0x18D: ("CAM_RAW_0x18D", "partial", "순정 카메라 원천 ADAS 프레임(20Hz)"),
    0x1A0: ("SCC_CONTROL (CAM)", "decoded", "순정 카메라 SCC2 원천(50Hz · 선행차 Ground Truth · 재작성 후 Bus 0 송신)"),
    0x1BA: ("ADAS_CMD_50 (CAM)", "decoded", "순정 후측방 경보(BSD) BCW_Lt/RtIndSta(20Hz)"),
    0x1BB: ("CAM_RAW_0x1BB", "partial", "순정 카메라 고정/상태 프레임(20Hz)"),
    0x1DA: ("ADRV_0x1da (CAM)", "partial", "순정 카메라 저주기 상태(1Hz)"),
    0x1E0: ("LFAHDA_CLUSTER (CAM)", "decoded", "순정 카메라 LFA/HDA 계기판 상태 원천(20Hz)"),
    0x1E5: ("BLINDSPOTS_FRONT_CORNER_1 (CAM)", "decoded", "전측방 BSD 인디케이터(dat[13] bit4/bit3, 20Hz)"),
    0x1EA: ("ADRV_0x1ea (CAM)", "decoded", "실차 현재/전체 차로(dat[15]) · 전측방(LF/RF) · 후측방(LR/RR 25~88m) 핵심 프레임"),
    0x200: ("ADRV_0x200 (CAM)", "decoded", "순정 카메라 차간거리/보조 상태(20Hz)"),
    0x2D6: ("CAM_RAW_0x2D6", "partial", "순정 카메라 원천 보조(5Hz)"),
    0x327: ("CAM_RAW_0x327", "partial", "순정 카메라 원천 보조(13.3Hz)"),
    0x328: ("CAM_RAW_0x328", "partial", "순정 카메라 원천 보조(13.3Hz)"),
    0x345: ("ADRV_0x345 (CAM)", "partial", "순정 카메라 ADAS 상태(5Hz)"),
    0x38C: ("CAM_RAW_0x38C", "partial", "순정 카메라 원천 보조(5Hz)"),
    0x3BE: ("CAM_RAW_0x3BE", "partial", "순정 카메라 원천 보조(8Hz)"),
    0x17FC007A: ("CAM_NM_HEARTBEAT", "partial", "전방 카메라 29-bit AUTOSAR NM 하트비트(10Hz)"),
  }
  for addr, (name, st, desc) in bus2_meta.items():
    cat = "diag_nm" if addr >= 0x10000000 else "adas"
    known[(2, addr)] = {"name": name, "category": cat, "status": st, "dir": "RX(CAM)", "desc": desc}

  # High-activity Bus 0 undecoded candidates noted in EV4_CAN_MAP
  for addr in range(0x1DB, 0x1DF):
    known[(0, addr)] = {
      "name": f"EV4_INV_CAND_{addr:03X}",
      "category": "powertrain",
      "status": "candidate",
      "dir": "RX",
      "desc": "고활성 10Hz 4연속 프레임(30/32B 동적) — 인버터/모터/열관리 상세 후보",
    }

  return known


KNOWN_EV4_SIGNALS: dict[tuple[int, int], dict[str, str]] = _build_known_ev4_signals()


# Fast CRC-16 XMODEM table (matching Hyundai/Kia CAN-FD checksum)
def _make_crc16_table() -> tuple[int, ...]:
  tbl = []
  for i in range(256):
    c = i << 8
    for _ in range(8):
      c = ((c << 1) ^ 0x1021) & 0xFFFF if (c & 0x8000) else (c << 1) & 0xFFFF
    tbl.append(c)
  return tuple(tbl)


_CRC16_XMODEM = _make_crc16_table()


def crc16_hkg_raw(address: int, data: bytes | bytearray) -> int:
  """Raw HKG CAN-FD CRC-16 XMODEM over data[2:] + address_le16 (before per-message XOR)."""
  crc = 0
  tbl = _CRC16_XMODEM
  for b in data[2:]:
    crc = ((crc << 8) ^ tbl[(crc >> 8) ^ b]) & 0xFFFF
  crc = ((crc << 8) ^ tbl[(crc >> 8) ^ (address & 0xFF)]) & 0xFFFF
  crc = ((crc << 8) ^ tbl[(crc >> 8) ^ ((address >> 8) & 0xFF)]) & 0xFFFF
  return crc


def detect_hkg_crc16_xor(address: int, samples: list[bytes]) -> int | None:
  """Return exact 16-bit XOR constant if bytes 0..1 are mathematically proven HKG CAN-FD CRC-16."""
  if len(samples) < 5:
    return None
  # Ensure payload bytes [2:] actually vary across samples so static frames don't false-positive
  uniq_payload = {s[2:] for s in samples if len(s) >= 4}
  if len(uniq_payload) < 3:
    return None
  xor_val: int | None = None
  for s in samples:
    if len(s) < 4:
      return None
    obs = s[0] | (s[1] << 8)
    calc = crc16_hkg_raw(address, s)
    xv = obs ^ calc
    if xor_val is None:
      xor_val = xv
    elif xv != xor_val:
      return None
  return xor_val


def detect_rolling_counter(samples: list[bytes]) -> dict[str, Any] | None:
  """Detect monotonic rolling counter in byte 2 (or 0..3) and its stride (+1, +2, etc.)."""
  if len(samples) < 8:
    return None
  min_len = min(len(s) for s in samples)
  for b_idx in (2, 3, 0, 1):
    if b_idx >= min_len:
      continue
    vals = [s[b_idx] for s in samples]
    # Test full-byte counter
    diffs = [(vals[i] - vals[i - 1]) & 0xFF for i in range(1, len(vals)) if vals[i] != vals[i - 1]]
    if len(diffs) >= 6:
      top_stride, top_cnt = Counter(diffs).most_common(1)[0]
      if 1 <= top_stride <= 4 and (top_cnt / len(diffs)) >= 0.78:
        return {"byte": b_idx, "bits": "0..7", "stride": top_stride, "confidence": round(top_cnt / len(diffs), 2)}
    # Test low-nibble counter (0..15)
    lo = [v & 0x0F for v in vals]
    lo_diffs = [(lo[i] - lo[i - 1]) & 0x0F for i in range(1, len(lo)) if lo[i] != lo[i - 1]]
    if len(lo_diffs) >= 6:
      top_stride, top_cnt = Counter(lo_diffs).most_common(1)[0]
      if 1 <= top_stride <= 2 and (top_cnt / len(lo_diffs)) >= 0.78:
        return {"byte": b_idx, "bits": "0..3", "stride": top_stride, "confidence": round(top_cnt / len(lo_diffs), 2)}
    # Test high-nibble counter (4..7)
    hi = [(v >> 4) & 0x0F for v in vals]
    hi_diffs = [(hi[i] - hi[i - 1]) & 0x0F for i in range(1, len(hi)) if hi[i] != hi[i - 1]]
    if len(hi_diffs) >= 6:
      top_stride, top_cnt = Counter(hi_diffs).most_common(1)[0]
      if 1 <= top_stride <= 2 and (top_cnt / len(hi_diffs)) >= 0.78:
        return {"byte": b_idx, "bits": "4..7", "stride": top_stride, "confidence": round(top_cnt / len(hi_diffs), 2)}
  return None


def classify_stream(
  bus: int,
  addr: int,
  length: int,
  hz: float,
  changing_bytes: int,
  dbc_name: str,
  correlations: list[dict[str, Any]],
) -> dict[str, str]:
  """Classify any (bus, addr) into one of the 7 EV4 CAN categories."""
  known = KNOWN_EV4_SIGNALS.get((bus, addr))
  if known is not None:
    return dict(known)

  # Bus 2 mirror of Bus 0 vehicle frames
  if bus == 2 and addr not in BUS2_CAMERA_ORIGIN_ADDRS:
    b0 = KNOWN_EV4_SIGNALS.get((0, addr))
    if b0 is not None:
      return {
        "name": f"{b0['name']} (Bus0→2 미러)",
        "category": b0["category"],
        "status": b0["status"],
        "dir": "FWD(0→2)",
        "desc": f"Panda Bus 0→2 통과 포워딩 — {b0['desc']}",
      }

  # Extended 29-bit NM / UDS diagnostic IDs
  if addr >= 0x10000000:
    return {
      "name": f"EXT_NM_0x{addr:08X}",
      "category": "diag_nm",
      "status": "undecoded",
      "dir": "RX",
      "desc": "29-bit 확장 ID 네트워크 관리(AUTOSAR NM) / 슬립·웨이크업 하트비트",
    }
  if 0x700 <= addr <= 0x7FF:
    return {
      "name": f"UDS_DIAG_0x{addr:03X}",
      "category": "diag_nm",
      "status": "undecoded",
      "dir": "DIAG",
      "desc": "UDS 진단 요청/응답(ECU 펌웨어 핑거프린팅·DTC 조회)",
    }

  # Static / zero-change padding frames
  if changing_bytes == 0:
    return {
      "name": dbc_name or f"STATIC_B{bus}_0x{addr:03X}",
      "category": "diag_nm",
      "status": "static",
      "dir": "RX",
      "desc": "전체 주행 구간 변동 바이트 0 — 고정 설정/버전/미사용 패딩 프레임",
    }

  # Use strongest high-confidence ground-truth correlation if available
  if correlations:
    top = correlations[0]
    gt_key = str(top.get("gt", ""))
    cat = GT_TO_CATEGORY.get(gt_key, "powertrain")
    gt_ko = GT_LABELS_KO.get(gt_key, gt_key)
    return {
      "name": dbc_name or f"CORR_B{bus}_0x{addr:03X}",
      "category": cat,
      "status": "correlated",
      "dir": "RX",
      "desc": f"자동 상관 발굴 후보: {gt_ko}와 r={top['r']:+.3f} (byte {top['byte']}, {top['dtype']})",
    }

  # Bus 1 unknown -> ADAS / Radar / Camera sub-bus
  if bus == 1:
    return {
      "name": dbc_name or f"ACAN_UNK_0x{addr:03X}",
      "category": "adas",
      "status": "undecoded",
      "dir": "RX",
      "desc": f"Bus 1(ACAN) 미해독 프레임({length}B, {hz:.1f}Hz, 변동 {changing_bytes}/{length}B)",
    }

  # Bus 0 heuristics by address band & frequency
  if 0x080 <= addr <= 0x09F:
    cat = "navi"
    hint = "ADASIS/내비 이벤트 대역(0x08x~0x09x) 미해독 프레임"
  elif hz >= 25.0 or addr < 0x180:
    cat = "powertrain"
    spd_lbl = "고속" if hz >= 25.0 else "저주기/이벤트"
    hint = f"{spd_lbl}({hz:.1f}Hz) 동력·제동·섀시 제어 대역 미해독 프레임"
  elif addr >= 0x350 or hz <= 2.5:
    cat = "body"
    hint = f"저주기/이벤트({hz:.1f}Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천)"
  else:
    cat = "chassis" if changing_bytes >= 12 else "body"
    hint = f"중주기({hz:.1f}Hz, 변동 {changing_bytes}/{length}B) 차량 상태 미해독 프레임"

  return {
    "name": dbc_name or f"ECAN_UNK_0x{addr:03X}",
    "category": cat,
    "status": "undecoded",
    "dir": "RX",
    "desc": hint,
  }


def _pearson_r(xs: list[float], ys: list[float]) -> float | None:
  n = len(xs)
  if n < 40:
    return None
  sx = sum(xs)
  sy = sum(ys)
  mx = sx / n
  my = sy / n
  num = 0.0
  dx2 = 0.0
  dy2 = 0.0
  for i in range(n):
    dx = xs[i] - mx
    dy = ys[i] - my
    num += dx * dy
    dx2 += dx * dx
    dy2 += dy * dy
  if dx2 < 1e-9 or dy2 < 1e-9:
    return None
  return num / math.sqrt(dx2 * dy2)


def _extract_gt_from_frame(bus: int, addr: int, dat: bytes, gt_cur: dict[str, float]) -> None:
  n = len(dat)
  if bus == 0:
    if addr == 0x0A0 and n >= 16:
      fl = (int.from_bytes(dat[8:10], "little") & 0x3FFF) * 0.03125
      fr = (int.from_bytes(dat[10:12], "little") & 0x3FFF) * 0.03125
      rl = (int.from_bytes(dat[12:14], "little") & 0x3FFF) * 0.03125
      rr = (int.from_bytes(dat[14:16], "little") & 0x3FFF) * 0.03125
      gt_cur["v_ego_kph"] = 0.25 * (fl + fr + rl + rr)
    elif addr == 0x035 and n >= 25:
      gt_cur["accel_pedal"] = float(dat[5])
    elif addr == 0x060 and n >= 18:
      gt_cur["brake_bar"] = (int.from_bytes(dat[16:18], "little") & 0x7FF) * 0.1
    elif addr == 0x0EA and n >= 18:
      gt_cur["mdps_out_tq"] = (int.from_bytes(dat[8:10], "little") & 0xFFF) * 0.1 - 204.8
      gt_cur["steer_torque"] = float((int.from_bytes(dat[10:12], "little") & 0x1FFF) - 4095)
      gt_cur["steer_deg"] = int.from_bytes(dat[16:18], "little", signed=True) * 0.1
    elif addr == 0x04A and n >= 14:
      gt_cur["yaw_rate"] = int.from_bytes(dat[8:10], "little") * 0.005 - 163.84
      gt_cur["lat_g"] = int.from_bytes(dat[10:12], "little") * 0.000127465 - 4.17677312
      gt_cur["long_g"] = int.from_bytes(dat[12:14], "little") * 0.000127465 - 4.17677312
    elif addr == 0x2FA and n >= 16:
      soc = dat[15] * 0.5
      if 0.5 <= soc <= 100.0:
        gt_cur["batt_soc"] = soc
      curr = struct.unpack_from("<h", dat, 8)[0] * 0.1
      if -300.0 <= curr <= 500.0:
        gt_cur["batt_current_a"] = curr
        pv = gt_cur.get("_pack_v")
        if pv is not None:
          gt_cur["batt_kw"] = pv * curr / 1000.0
      t0, t1 = struct.unpack_from("<bb", dat, 10)
      if -40 <= t0 <= 85 and -40 <= t1 <= 85:
        gt_cur["batt_temp"] = 0.5 * (t0 + t1)
    elif addr == 0x235 and n >= 15:
      pv = struct.unpack_from("<H", dat, 13)[0] * 0.1
      if 200.0 <= pv <= 900.0:
        gt_cur["_pack_v"] = pv
        curr = gt_cur.get("batt_current_a")
        if curr is not None:
          gt_cur["batt_kw"] = pv * curr / 1000.0
    elif addr == 0x2BA and n >= 4:
      gt_cur["ambient_dark"] = 1.0 if ((dat[3] >> 6) & 0x3) >= 1 else 0.0
  elif bus == 2 and addr == 0x1A0 and n >= 6:
    d = (int.from_bytes(dat[3:5], "little") & 0x7FF) * 0.1
    if 0.5 <= d <= 180.0:
      gt_cur["lead_dist"] = d


def _load_dbc_names(dbc_path: str | None = None) -> dict[int, str]:
  """Parse BO_ lines from Hyundai CAN-FD DBC into {addr: msg_name}."""
  candidates = [
    dbc_path,
    os.path.join(BASEDIR, "opendbc_repo", "opendbc", "dbc", "generator", "hyundai", "hyundai_canfd.dbc"),
    os.path.join(BASEDIR, "opendbc_repo", "opendbc", "dbc", "hyundai_canfd_generated.dbc"),
  ]
  names: dict[int, str] = {}
  for p in candidates:
    if p and os.path.isfile(p):
      try:
        with open(p, "r", encoding="utf-8", errors="ignore") as f:
          for line in f:
            if line.startswith("BO_ "):
              parts = line.split()
              if len(parts) >= 3:
                try:
                  mid = int(parts[1])
                  names[mid] = parts[2].rstrip(":")
                except ValueError:
                  pass
        if names:
          return names
      except OSError:
        continue
  return names


def _iter_rlog_events(rlog_path: str):
  """Stream capnp log.Event directly from rlog(.zst/.bz2) without building a giant CachedEventReader list."""
  import bz2
  import zstandard as zstd
  from openpilot.cereal import log as capnp_log

  with open(rlog_path, "rb") as f:
    raw = f.read()
  if rlog_path.endswith(".zst") or raw.startswith(b"\x28\xb5\x2f\xfd"):
    dctx = zstd.ZstdDecompressor()
    with dctx.stream_reader(raw) as reader:
      raw = reader.read()
  elif rlog_path.endswith(".bz2") or raw.startswith(b"BZh9"):
    raw = bz2.decompress(raw)
  try:
    for ev in capnp_log.Event.read_multiple_bytes(raw):
      yield ev
  except Exception:
    return


def scan_rlog_corpus(
  realdata_dir: str = "/data/media/0/realdata",
  *,
  max_segments: int = 30,
  steady_segment: str | None = None,
  corr_min_r: float = 0.85,
  dbc_path: str | None = None,
) -> dict[str, Any]:
  """Scan real Kia EV4 rlogs across routes, classify ALL CAN-FD streams, and auto-correlate unknown signals."""
  dbc_names = _load_dbc_names(dbc_path)

  # Discover all routes and segments
  all_dirs = sorted(d for d in glob.glob(os.path.join(realdata_dir, "*--*--*")) if os.path.isdir(d))
  routes: dict[str, list[tuple[int, str, str]]] = defaultdict(list)
  for d in all_dirs:
    base = os.path.basename(d)
    parts = base.rsplit("--", 1)
    if len(parts) != 2 or not parts[1].isdigit():
      continue
    rlog = None
    for cand in ("rlog.zst", "rlog.bz2", "rlog", "qlog.zst"):
      cp = os.path.join(d, cand)
      if os.path.isfile(cp) and os.path.getsize(cp) > 10000:
        rlog = cp
        break
    if rlog is not None:
      routes[parts[0]].append((int(parts[1]), base, rlog))

  for rk in routes:
    routes[rk].sort(key=lambda x: x[0])

  total_routes = len(routes)
  total_segments = sum(len(v) for v in routes.values())

  # Select diverse representative segments across routes (highway + city + start/mid/end + shorter trips)
  selected: list[tuple[str, str]] = []
  seen_seg: set[str] = set()
  sorted_routes = sorted(routes.items(), key=lambda kv: len(kv[1]), reverse=True)

  def _pick(seg_name: str, path: str) -> None:
    if seg_name not in seen_seg and len(selected) < max_segments:
      seen_seg.add(seg_name)
      selected.append((seg_name, path))

  if steady_segment:
    for _rk, segs in sorted_routes:
      for _idx, sname, spath in segs:
        if sname == steady_segment:
          _pick(sname, spath)

  for _rk, segs in sorted_routes[:8]:
    n = len(segs)
    picks = [0, n // 3, (2 * n) // 3, n - 1] if n >= 4 else ([0, n - 1] if n >= 2 else [0])
    for pi in picks:
      _pick(segs[pi][1], segs[pi][2])

  for _rk, segs in sorted_routes[8:]:
    mid = segs[len(segs) // 2]
    _pick(mid[1], mid[2])

  stats: dict[tuple[int, int], dict[str, Any]] = {}
  gt_keys = list(GT_LABELS_KO.keys())
  gt_bins: dict[str, list[float]] = {k: [] for k in gt_keys}
  bin_frames: dict[tuple[int, int], list[tuple[int, bytes]]] = defaultdict(list)
  bin_idx = 0

  total_dur_s = 0.0
  scanned_seg_names: list[str] = []
  steady_hz_map: dict[tuple[int, int], float] = {}
  fingerprint_info: dict[str, Any] = {}

  for s_i, (seg_name, rlog_path) in enumerate(selected, 1):
    t_seg_wall = time.monotonic()
    scanned_seg_names.append(seg_name)
    seg_t0: float | None = None
    seg_t1: float = 0.0
    seg_counts: dict[tuple[int, int], int] = defaultdict(int)
    seg_seen: set[tuple[int, int]] = set()
    gt_cur: dict[str, float] = {}
    last_frames_in_bin: dict[tuple[int, int], bytes] = {}
    next_bin_t: float | None = None
    seg_has_bus1 = False
    seg_max_v = 0.0

    for msg in _iter_rlog_events(rlog_path):
      w = msg.which()
      if w == "carParams" and not fingerprint_info:
        cp = msg.carParams
        fingerprint_info = {
          "carFingerprint": str(cp.carFingerprint),
          "flags": f"0x{int(cp.flags):08X}",
          "sccBus": int(cp.sccBus),
          "openpilotLong": bool(cp.openpilotLongitudinalControl),
        }
        continue
      if w != "can":
        continue
      t = msg.logMonoTime * 1e-9
      if seg_t0 is None:
        seg_t0 = t
        next_bin_t = t + 0.25
      seg_t1 = t

      for c in msg.can:
        src = int(c.src)
        if src >= 128 or src not in (0, 1, 2):
          continue
        addr = int(c.address)
        dat = bytes(c.dat)
        n = len(dat)
        if n == 0:
          continue
        if src == 1:
          seg_has_bus1 = True
        key = (src, addr)
        seg_counts[key] += 1
        seg_seen.add(key)

        st = stats.get(key)
        if st is None:
          ival = int.from_bytes(dat, "little")
          st = {
            "bus": src,
            "addr": addr,
            "len_counts": Counter({n: 1}),
            "dom_len": n,
            "total_frames": 1,
            "seg_count": 0,
            "first": dat,
            "last": dat,
            "or_int": ival,
            "and_int": ival,
            "byte_uniques": [{b} for b in dat],
            "crc_samples": [dat],
            "seq_samples": [dat],
            "max_seg_hz": 0.0,
          }
          stats[key] = st
        else:
          st["len_counts"][n] += 1
          st["total_frames"] += 1
          if n == st["dom_len"]:
            if dat != st["last"]:
              st["last"] = dat
              ival = int.from_bytes(dat, "little")
              st["or_int"] |= ival
              st["and_int"] &= ival
              if len(st["crc_samples"]) < 40:
                st["crc_samples"].append(dat)
              if st["total_frames"] % 5 == 0:
                bu = st["byte_uniques"]
                for i, b in enumerate(dat):
                  if len(bu[i]) < 16:
                    bu[i].add(b)
            if len(st["seq_samples"]) < 40:
              st["seq_samples"].append(dat)

        _extract_gt_from_frame(src, addr, dat, gt_cur)
        if src in (0, 1) or addr in BUS2_CAMERA_ORIGIN_ADDRS:
          last_frames_in_bin[key] = dat

      if next_bin_t is not None and t >= next_bin_t:
        next_bin_t = t + 0.25
        v_now = gt_cur.get("v_ego_kph", 0.0)
        if v_now > seg_max_v:
          seg_max_v = v_now
        if bin_idx < 2400 and "v_ego_kph" in gt_cur:
          for gk in gt_keys:
            gt_bins[gk].append(gt_cur.get(gk, float("nan")))
          for bk, bdat in last_frames_in_bin.items():
            kn = KNOWN_EV4_SIGNALS.get(bk)
            if kn is None or kn.get("status") != "decoded":
              bin_frames[bk].append((bin_idx, bdat))
          bin_idx += 1
        last_frames_in_bin.clear()

    seg_dur = max(0.0, (seg_t1 - seg_t0) if seg_t0 is not None else 0.0)
    total_dur_s += seg_dur
    for key in seg_seen:
      st = stats[key]
      st["seg_count"] += 1
      if seg_dur >= 10.0:
        shz = seg_counts[key] / seg_dur
        if shz > st["max_seg_hz"]:
          st["max_seg_hz"] = shz
        if seg_has_bus1 and seg_dur >= 45.0 and seg_max_v >= 40.0:
          if key not in steady_hz_map or shz > steady_hz_map[key]:
            steady_hz_map[key] = shz
    print(f"[{s_i}/{len(selected)}] {seg_name} ({seg_dur:.1f}s, ids={len(seg_seen)}, bins={bin_idx}) in {time.monotonic() - t_seg_wall:.1f}s", flush=True)

  # Convert or_int / and_int into per-byte masks
  for st in stats.values():
    dom_len = int(st["len_counts"].most_common(1)[0][0])
    st["dom_len"] = dom_len
    st["or_mask"] = st["or_int"].to_bytes(max(dom_len, len(st["first"])), "little")[:dom_len]
    st["and_mask"] = st["and_int"].to_bytes(max(dom_len, len(st["first"])), "little")[:dom_len]

  # Fast NumPy vectorized Pearson correlation discovery (<0.5s total!)
  t_corr = time.monotonic()
  corr_results: dict[tuple[int, int], list[dict[str, Any]]] = {}
  try:
    import numpy as np
    use_np = True
  except ImportError:
    np = None  # type: ignore[assignment]
    use_np = False

  if use_np and bin_idx >= 50:
    gt_mat = np.array([gt_bins[gk] for gk in gt_keys], dtype=np.float64)  # (G, B)
    for key, pairs in bin_frames.items():
      st = stats[key]
      dom_len = st["dom_len"]
      filtered = [(bi, d) for bi, d in pairs if len(d) == dom_len]
      if len(filtered) < 50:
        continue
      crc_xor = detect_hkg_crc16_xor(key[1], st["crc_samples"])
      cnt_info = detect_rolling_counter(st["seq_samples"])
      skip_bytes: set[int] = set()
      if crc_xor is not None:
        skip_bytes.update((0, 1))
      if cnt_info is not None:
        skip_bytes.add(int(cnt_info["byte"]))
      om = st["or_mask"]
      am = st["and_mask"]
      changing_idx = [i for i in range(dom_len) if i not in skip_bytes and (om[i] ^ am[i]) != 0]
      if not changing_idx:
        continue

      idxs = np.array([bi for bi, _ in filtered], dtype=np.int64)
      raw_mat = np.frombuffer(b"".join(d for _, d in filtered), dtype=np.uint8).reshape(len(filtered), dom_len)

      cand_meta: list[tuple[int, str, float, float]] = []
      cand_rows: list[Any] = []
      for i in changing_idx:
        col_u8 = raw_mat[:, i].astype(np.float64)
        if np.unique(col_u8).size >= 4:
          cand_meta.append((i, "uint8", float(col_u8.min()), float(col_u8.max())))
          cand_rows.append(col_u8)
        if i + 1 < dom_len and (i + 1) not in skip_bytes and ((om[i + 1] ^ am[i + 1]) != 0 or om[i + 1] != 0):
          u16 = (raw_mat[:, i].astype(np.uint16) | (raw_mat[:, i + 1].astype(np.uint16) << 8)).astype(np.float64)
          if np.unique(u16).size >= 4:
            cand_meta.append((i, "uint16_le", float(u16.min()), float(u16.max())))
            cand_rows.append(u16)
          i16 = np.where(u16 >= 32768.0, u16 - 65536.0, u16)
          if np.unique(i16).size >= 4:
            cand_meta.append((i, "int16_le", float(i16.min()), float(i16.max())))
            cand_rows.append(i16)
      if not cand_rows:
        continue

      X = np.vstack(cand_rows)  # (C, N)
      G_sub = gt_mat[:, idxs]   # (G, N)
      hits: list[dict[str, Any]] = []
      for g_i, gk in enumerate(gt_keys):
        y = G_sub[g_i]
        valid = np.isfinite(y)
        n_val = int(valid.sum())
        if n_val < 40:
          continue
        yv = y[valid]
        yc = yv - yv.mean()
        ynorm = float(np.sqrt(np.dot(yc, yc)))
        if ynorm < 1e-6:
          continue
        Xv = X[:, valid]
        Xc = Xv - Xv.mean(axis=1, keepdims=True)
        xnorms = np.sqrt(np.einsum("ij,ij->i", Xc, Xc))
        good = xnorms > 1e-6
        if not np.any(good):
          continue
        rs = np.zeros(X.shape[0], dtype=np.float64)
        rs[good] = (Xc[good] @ yc) / (xnorms[good] * ynorm)
        for ci in np.where(np.abs(rs) >= corr_min_r)[0]:
          bpos, dtype, vmin, vmax = cand_meta[int(ci)]
          hits.append({
            "byte": bpos,
            "dtype": dtype,
            "gt": gk,
            "gt_label": GT_LABELS_KO.get(gk, gk),
            "r": round(float(rs[ci]), 4),
            "min": round(vmin, 2),
            "max": round(vmax, 2),
            "samples": n_val,
          })

      if hits:
        hits.sort(key=lambda h: abs(h["r"]), reverse=True)
        dedup: list[dict[str, Any]] = []
        used_pairs: set[tuple[int, str]] = set()
        for h in hits:
          b = int(h["byte"])
          g = str(h["gt"])
          if (b, g) in used_pairs or (b - 1, g) in used_pairs:
            continue
          used_pairs.add((b, g))
          dedup.append(h)
          if len(dedup) >= 5:
            break
        corr_results[key] = dedup
  print(f"Correlation completed in {time.monotonic() - t_corr:.2f}s (matched {len(corr_results)} IDs)", flush=True)

  # Build complete sorted catalog entries
  entries: list[dict[str, Any]] = []
  cat_counts: dict[str, int] = {c["id"]: 0 for c in CAN_CATEGORIES}
  cat_unique_counts: dict[str, int] = {c["id"]: 0 for c in CAN_CATEGORIES}
  status_counts: Counter[str] = Counter()
  bus_counts: Counter[int] = Counter()

  for key in sorted(stats.keys()):
    bus, addr = key
    st = stats[key]
    dom_len = int(st["dom_len"])
    om = st["or_mask"]
    am = st["and_mask"]
    bu = st["byte_uniques"]
    changing_bytes = sum(1 for i in range(dom_len) if (om[i] ^ am[i]) != 0)
    nonzero_bytes = sum(1 for i in range(dom_len) if om[i] != 0)
    hz_avg = round(st["total_frames"] / max(total_dur_s, 1.0), 2)
    hz_onroad = round(steady_hz_map.get(key, st["max_seg_hz"] or hz_avg), 1)
    crc_xor = detect_hkg_crc16_xor(addr, st["crc_samples"])
    cnt_info = detect_rolling_counter(st["seq_samples"])
    dbc_name = dbc_names.get(addr, "")
    corrs = corr_results.get(key, [])
    is_bus2_mirror = bool(bus == 2 and addr not in BUS2_CAMERA_ORIGIN_ADDRS)

    meta = classify_stream(bus, addr, dom_len, hz_onroad, changing_bytes, dbc_name, corrs)

    # Byte-level profile summary
    byte_roles: list[str] = []
    for i in range(dom_len):
      if crc_xor is not None and i in (0, 1):
        byte_roles.append("crc")
      elif cnt_info is not None and i == int(cnt_info["byte"]):
        byte_roles.append("cnt")
      elif (om[i] ^ am[i]) == 0:
        byte_roles.append("const")
      elif i < len(bu) and len(bu[i]) <= 8:
        byte_roles.append("flag")
      else:
        byte_roles.append("analog")

    # Classify frame behavior pattern
    if changing_bytes == 0:
      pattern = "static"
    elif st["seg_count"] <= max(2, len(scanned_seg_names) // 5) and hz_onroad < 1.0:
      pattern = "event"
    elif any(r == "analog" for r in byte_roles):
      pattern = "telemetry"
    else:
      pattern = "state_flags"

    entry = {
      "bus": bus,
      "addr": addr,
      "addr_hex": f"0x{addr:03X}" if addr < 0x1000 else f"0x{addr:08X}",
      "length": dom_len,
      "hz": hz_onroad,
      "hz_avg": hz_avg,
      "frames": int(st["total_frames"]),
      "segments_seen": int(st["seg_count"]),
      "segments_total": len(scanned_seg_names),
      "changing_bytes": changing_bytes,
      "nonzero_bytes": nonzero_bytes,
      "has_crc16": crc_xor is not None,
      "crc16_xor": f"0x{crc_xor:04X}" if crc_xor is not None else "",
      "counter": cnt_info,
      "pattern": pattern,
      "byte_roles": byte_roles,
      "dbc_name": dbc_name,
      "name": meta["name"],
      "category": meta["category"],
      "status": meta["status"],
      "direction": meta["dir"],
      "desc": meta["desc"],
      "is_bus2_mirror": is_bus2_mirror,
      "collision_note": MULTIBUS_COLLISION_ADDRS.get(addr, ""),
      "correlations": corrs,
      "sample_hex": bytes(st["first"][:dom_len]).hex().upper(),
    }
    entries.append(entry)
    bus_counts[bus] += 1
    cat_counts[meta["category"]] = cat_counts.get(meta["category"], 0) + 1
    if not is_bus2_mirror:
      cat_unique_counts[meta["category"]] = cat_unique_counts.get(meta["category"], 0) + 1
      status_counts[meta["status"]] += 1

  # Top correlation discoveries across all non-mirrored streams
  top_discoveries: list[dict[str, Any]] = []
  for e in entries:
    if e["is_bus2_mirror"] or not e["correlations"]:
      continue
    best = e["correlations"][0]
    top_discoveries.append({
      "bus": e["bus"],
      "addr_hex": e["addr_hex"],
      "length": e["length"],
      "hz": e["hz"],
      "name": e["name"],
      "category": e["category"],
      "has_crc16": e["has_crc16"],
      "crc16_xor": e["crc16_xor"],
      **best,
    })
  top_discoveries.sort(key=lambda d: abs(d["r"]), reverse=True)

  unique_streams = [e for e in entries if not e["is_bus2_mirror"]]
  return {
    "version": 1,
    "generated_at": time.strftime("%Y-%m-%d %H:%M:%S"),
    "vehicle": "Kia EV4 2025+ (Hyundai Q Harness)",
    "fingerprint": fingerprint_info,
    "corpus": {
      "total_routes_on_device": total_routes,
      "total_segments_on_device": total_segments,
      "scanned_segments": len(scanned_seg_names),
      "scanned_duration_s": round(total_dur_s, 1),
      "correlation_bins": bin_idx,
      "sample_segments": scanned_seg_names[:10],
    },
    "summary": {
      "total_bus_addr_pairs": len(entries),
      "unique_source_streams": len(unique_streams),
      "bus0_count": bus_counts.get(0, 0),
      "bus1_count": bus_counts.get(1, 0),
      "bus2_total_count": bus_counts.get(2, 0),
      "bus2_camera_origin_count": sum(1 for e in unique_streams if e["bus"] == 2),
      "crc16_proven_count": sum(1 for e in unique_streams if e["has_crc16"]),
      "counter_detected_count": sum(1 for e in unique_streams if e["counter"] is not None),
      "categories_unique": cat_unique_counts,
      "categories_all": cat_counts,
      "status_unique": dict(status_counts),
    },
    "categories": CAN_CATEGORIES,
    "top_correlations": top_discoveries[:60],
    "entries": entries,
  }


def generate_markdown_report(catalog: dict[str, Any]) -> str:
  """Generate comprehensive Korean Markdown report from full EV4 CAN catalog."""
  s = catalog["summary"]
  c = catalog["corpus"]
  fp = catalog.get("fingerprint") or {}
  entries = [e for e in catalog["entries"] if not e.get("is_bus2_mirror")]
  lines: list[str] = []

  lines.append("# Kia EV4 하네스 전체 CAN-FD 전수 분석 · 자동 분류 리포트")
  lines.append("")
  lines.append(f"> **생성 시각**: `{catalog['generated_at']}` · **대상 차량**: {catalog['vehicle']}")
  lines.append(
    f"> **핑거프린트**: `{fp.get('carFingerprint', 'KIA_EV4')}` (`flags={fp.get('flags', '0x18002A0B')}`, `sccBus={fp.get('sccBus', 2)}`)  "
  )
  lines.append(
    f"> **스캔 데이터**: 디바이스 누적 **{c['total_routes_on_device']}개 루트 / {c['total_segments_on_device']}개 세그먼트** 중 "
    f"대표 **{c['scanned_segments']}개 세그먼트 (`{c['scanned_duration_s']}초` / `{c['correlation_bins']}`개 4Hz 상관 타임빈)** 전수 분석"
  )
  lines.append("")
  lines.append("---")
  lines.append("")
  lines.append("## 1. 하네스 전체 CAN-FD 수집 요약")
  lines.append("")
  lines.append("| 항목 | 실측 수치 | 설명 |")
  lines.append("| :--- | :---: | :--- |")
  lines.append(f"| **전체 `(bus, addr)` 관측 쌍** | **{s['total_bus_addr_pairs']}개** | Bus 0 `{s['bus0_count']}` + Bus 1 `{s['bus1_count']}` + Bus 2 `{s['bus2_total_count']}` |")
  lines.append(f"| **고유 원천 CAN 스트림 (미러 제외)** | **{s['unique_source_streams']}종** | Bus 0 `{s['bus0_count']}` + Bus 1 `{s['bus1_count']}` + Bus 2 카메라원천 `{s['bus2_camera_origin_count']}` |")
  lines.append(f"| **HKG CRC-16 체크섬 수학적 증명** | **{s['crc16_proven_count']}종** | 바이트 0~1이 `CRC16_XMODEM ^ XOR` 상수 일치 검증 완료 |")
  lines.append(f"| **롤링 카운터 자동 검출** | **{s['counter_detected_count']}종** | 주기적 카운터 바이트/니블 및 스트라이드(`+1`/`+2`) 자동 식별 |")
  st_u = s.get("status_unique", {})
  lines.append(f"| **해독 완료 (`decoded`)** | **{st_u.get('decoded', 0)}종** | `npilot-ev4` 제어·내비·FSD v3 레이더·BMS·HUD 실사용 중 |")
  lines.append(f"| **자동 상관 발굴 (`correlated`)** | **{st_u.get('correlated', 0)}종** | 미해독 ID 중 14개 기준 신호와 `|r| ≥ 0.85` 자동 매칭 성공 |")
  lines.append(f"| **부분/후보 (`partial`/`candidate`)** | **{st_u.get('partial', 0) + st_u.get('candidate', 0)}종** | DBC 정의 또는 역할 추정 완료 (확장 대기) |")
  lines.append(f"| **미해독 동적 (`undecoded`)** | **{st_u.get('undecoded', 0)}종** | 변동 바이트 존재 — nTune Web 실시간 Bit-Diff 탐지 대상 |")
  lines.append(f"| **고정/패딩 (`static`)** | **{st_u.get('static', 0)}종** | 주행 전 구간 바이트 변화 0 (설정/버전/미사용 슬롯) |")
  lines.append("")

  lines.append("## 2. 7대 카테고리 자동 분류 현황 (고유 원천 스트림 기준)")
  lines.append("")
  lines.append("| 카테고리 | 고유 스트림 수 | 해독 완료 | 자동 상관 발굴 | 미해독/후보 | 주요 대표 ID |")
  lines.append("| :--- | :---: | :---: | :---: | :---: | :--- |")
  for cat in CAN_CATEGORIES:
    cid = cat["id"]
    c_entries = [e for e in entries if e["category"] == cid]
    n_dec = sum(1 for e in c_entries if e["status"] == "decoded")
    n_cor = sum(1 for e in c_entries if e["status"] == "correlated")
    n_rem = len(c_entries) - n_dec - n_cor
    reps = ", ".join(f"`B{e['bus']}:{e['addr_hex']}`" for e in c_entries[:6])
    lines.append(f"| **{cat['label']}** | **{len(c_entries)}** | {n_dec} | {n_cor} | {n_rem} | {reps} |")
  lines.append("")

  lines.append("## 3. 자동 상관분석(`|r| ≥ 0.85`) 신규 발굴 미해독 신호 Top 35")
  lines.append("")
  lines.append("14개 검증된 EV4 기준 신호(차속·가속페달·브레이크유압·조향각·토크·IMU·배터리 kW/전류/SOC/온도·선행차거리·조도)와 모든 미해독 바이트/16-bit 신호의 피어슨 상관계수를 자동 계산한 결과입니다.")
  lines.append("")
  corrs = catalog.get("top_correlations") or []
  if corrs:
    lines.append("| Bus | CAN ID | 길이 | 주기 | 바이트·타입 | 매칭 기준 신호 | 상관계수 `r` | 값 범위 (`min..max`) | CRC-16 XOR |")
    lines.append("| :---: | :---: | :---: | :---: | :---: | :--- | :---: | :---: | :---: |")
    for d in corrs[:35]:
      crc_s = f"`{d['crc16_xor']}`" if d.get("has_crc16") else "-"
      lines.append(
        f"| B{d['bus']} | **`{d['addr_hex']}`** | {d['length']}B | {d['hz']:.1f}Hz | "
        f"`dat[{d['byte']}]` `{d['dtype']}` | {d['gt_label']} | **`{d['r']:+.3f}`** | "
        f"`{d['min']} .. {d['max']}` | {crc_s} |"
      )
  else:
    lines.append("*(상관 매칭 결과 없음)*")
  lines.append("")

  # Body / Switch event candidates for Stage 2 parked Bit-Diff (exclude UDS/NM & camera-originated frames)
  body_cands = [
    e for e in entries
    if e["bus"] == 0 and e["category"] != "diag_nm" and e["addr"] not in BUS2_CAMERA_ORIGIN_ADDRS
    and e["status"] in ("undecoded", "partial") and e["changing_bytes"] > 0
    and e["pattern"] in ("event", "state_flags") and e["hz"] <= 10.0
  ]
  body_cands.sort(key=lambda e: (e["changing_bytes"], e["hz"]))
  lines.append("## 4. 주차 5분 Bit-Diff 실험 최우선 후보 (바디·도어·벨트·패들·와이퍼 추정)")
  lines.append("")
  lines.append("변동 바이트가 소수(`flag`/`event` 패턴)이고 저주기(`≤10Hz`)인 Bus 0 프레임들입니다. nTune Web(`:8080`) → **`CAN 분석` 탭 → 실시간 Bit-Diff 탐지기**로 정차 중 버튼/도어를 1개씩 조작하면 즉시 확정 해독됩니다.")
  lines.append("")
  lines.append("| Bus | CAN ID | 길이 | 주기 | 변동 바이트 | 패턴 | CRC-16 | DBC / 추정명 |")
  lines.append("| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |")
  for e in body_cands[:30]:
    crc_s = f"`{e['crc16_xor']}`" if e["has_crc16"] else "-"
    lines.append(
      f"| B{e['bus']} | **`{e['addr_hex']}`** | {e['length']}B | {e['hz']:.1f}Hz | "
      f"{e['changing_bytes']}/{e['length']}B | `{e['pattern']}` | {crc_s} | {e['name']} |"
    )
  lines.append("")

  # Full per-category catalog appendix
  lines.append("## 5. 카테고리별 전체 고유 원천 CAN ID 인벤토리")
  lines.append("")
  for cat in CAN_CATEGORIES:
    cid = cat["id"]
    c_entries = [e for e in entries if e["category"] == cid]
    lines.append(f"### 5-{CAN_CATEGORIES.index(cat) + 1}. {cat['label']} ({len(c_entries)}종)")
    lines.append("")
    lines.append("| Bus | CAN ID | 길이 | 주기 | 변동 | 상태 | CRC-16 | 명칭 · 설명 |")
    lines.append("| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |")
    for e in c_entries:
      crc_s = f"`{e['crc16_xor']}`" if e["has_crc16"] else "-"
      col = f" ⚠️ {e['collision_note']}" if e.get("collision_note") else ""
      lines.append(
        f"| B{e['bus']} | `{e['addr_hex']}` | {e['length']}B | {e['hz']:.1f}Hz | "
        f"{e['changing_bytes']}/{e['length']} | `{e['status']}` | {crc_s} | **{e['name']}** — {e['desc']}{col} |"
      )
    lines.append("")

  return "\n".join(lines)


# ==============================================================================
# Stage 2: On-Demand Live CAN Bit-Diff Finder & Bus Snapshot Controller (Web :8080)
# ==============================================================================

def _default_catalog_path(repo_path: str | None = None) -> str:
  base = repo_path if repo_path else BASEDIR
  return os.path.join(base, "docs", "EV4_CAN_CATALOG.json")


def _default_discoveries_path(conf_path: str | None = None) -> str:
  if conf_path:
    parent = os.path.dirname(os.path.abspath(conf_path))
    if os.path.isdir(parent):
      return os.path.join(parent, "ev4_can_discoveries.json")
  if os.path.isdir("/data"):
    return "/data/ev4_can_discoveries.json"
  return os.path.join(BASEDIR, "ev4_can_discoveries.json")


def _atomic_write_json(path: str, payload: Any) -> None:
  parent = os.path.dirname(os.path.abspath(path))
  if parent:
    os.makedirs(parent, exist_ok=True)
  tmp = f"{path}.tmp.{os.getpid()}.{int(time.time() * 1000)}"
  with open(tmp, "w", encoding="utf-8") as f:
    json.dump(payload, f, ensure_ascii=False, indent=2)
  os.replace(tmp, path)


def compute_bit_diff(
  baseline: dict[tuple[int, int], dict[str, Any]],
  action: dict[tuple[int, int], dict[str, Any]],
  catalog_lookup: dict[tuple[int, int], dict[str, Any]],
  *,
  ignore_crc_cnt: bool = True,
  ignore_bus2_mirror: bool = True,
) -> list[dict[str, Any]]:
  """Compute ranked clean bit-level diffs between baseline capture and action capture."""
  hits: list[dict[str, Any]] = []
  all_keys = set(action.keys())

  for key in all_keys:
    bus, addr = key
    if ignore_bus2_mirror and bus == 2 and addr not in BUS2_CAMERA_ORIGIN_ADDRS:
      continue
    act = action[key]
    base = baseline.get(key)
    cat_entry = catalog_lookup.get(key)
    known = KNOWN_EV4_SIGNALS.get(key)
    name = (cat_entry or {}).get("name") or (known or {}).get("name") or f"B{bus}_0x{addr:03X}"
    category = (cat_entry or {}).get("category") or (known or {}).get("category") or ("adas" if bus == 1 else "body")
    status = (cat_entry or {}).get("status") or (known or {}).get("status") or "undecoded"
    desc = (cat_entry or {}).get("desc") or (known or {}).get("desc") or ""
    addr_hex = f"0x{addr:03X}" if addr < 0x1000 else f"0x{addr:08X}"

    # Case A: Brand-new event-only CAN ID (0 frames in baseline, >=1 in action!)
    if base is None:
      hits.append({
        "bus": bus,
        "addr": addr,
        "addr_hex": addr_hex,
        "length": int(act["length"]),
        "name": name,
        "category": category,
        "status": status,
        "desc": desc,
        "is_new_event_id": True,
        "baseline_frames": 0,
        "action_frames": int(act["count"]),
        "total_changed_bits": int(act["length"]) * 8,
        "clean_score": 1000.0 + min(50.0, float(act["count"])),
        "changes": [{
          "byte": 0,
          "bits": [],
          "mask_hex": "EVENT",
          "before_hex": "-",
          "after_hex": bytes(act["last"]).hex().upper(),
          "sample_values": [bytes(v).hex().upper() for v in act.get("samples", [])[:4]],
          "returned": False,
        }],
        "before_frame_hex": "",
        "after_frame_hex": bytes(act["last"]).hex().upper(),
      })
      continue

    # Case B: Compare stable baseline bits vs action frame flips
    length = min(int(base["length"]), int(act["length"]))
    if length <= 0:
      continue
    skip_bytes: set[int] = set()
    if ignore_crc_cnt and cat_entry:
      if cat_entry.get("has_crc16"):
        skip_bytes.update((0, 1))
      cnt = cat_entry.get("counter")
      if isinstance(cnt, dict) and isinstance(cnt.get("byte"), int):
        skip_bytes.add(int(cnt["byte"]))

    base_first = base["first"]
    base_or = base["or_mask"]
    base_and = base["and_mask"]
    act_or = act["or_mask"]
    act_and = act["and_mask"]
    act_last = act["last"]

    changes: list[dict[str, Any]] = []
    total_bits = 0
    for i in range(length):
      if i in skip_bytes:
        continue
      base_noise = (base_or[i] ^ base_and[i]) & 0xFF
      stable_mask = (~base_noise) & 0xFF
      if stable_mask == 0:
        continue
      b0 = base_first[i]
      # A stable bit changed if it was 0 in baseline & ever 1 in action, OR 1 in baseline & ever 0 in action
      changed_mask = stable_mask & (((~b0) & act_or[i]) | (b0 & (~act_and[i]))) & 0xFF
      if changed_mask == 0:
        continue
      bit_indices = [bit for bit in range(8) if (changed_mask >> bit) & 1]
      total_bits += len(bit_indices)
      # Collect distinct masked values seen during action
      act_vals = sorted({s[i] for s in act.get("samples", []) if len(s) > i})
      if not act_vals:
        act_vals = [act_last[i]]
      returned = bool((act_last[i] & changed_mask) == (b0 & changed_mask))
      changes.append({
        "byte": i,
        "bits": bit_indices,
        "mask_hex": f"0x{changed_mask:02X}",
        "before_hex": f"0x{b0:02X}",
        "after_hex": f"0x{act_last[i]:02X}",
        "sample_values": [f"0x{v:02X}" for v in act_vals[:6]],
        "returned": returned,
      })

    if not changes:
      continue

    # Score: clean 1~4 bit switches on undecoded Bus 0 frames rank highest!
    score = 500.0
    if 1 <= total_bits <= 2:
      score += 220.0
    elif total_bits <= 4:
      score += 150.0
    elif total_bits <= 8:
      score += 70.0
    else:
      score -= min(200.0, float(total_bits) * 4.0)
    if len(changes) == 1:
      score += 100.0
    elif len(changes) <= 2:
      score += 40.0
    if bus == 0:
      score += 40.0
    if status in ("undecoded", "partial", "candidate"):
      score += 60.0

    hits.append({
      "bus": bus,
      "addr": addr,
      "addr_hex": addr_hex,
      "length": length,
      "name": name,
      "category": category,
      "status": status,
      "desc": desc,
      "is_new_event_id": False,
      "baseline_frames": int(base["count"]),
      "action_frames": int(act["count"]),
      "total_changed_bits": total_bits,
      "clean_score": round(score, 1),
      "changes": changes,
      "before_frame_hex": bytes(base_first[:length]).hex().upper(),
      "after_frame_hex": bytes(act_last[:length]).hex().upper(),
    })

  hits.sort(key=lambda h: (-float(h["clean_score"]), h["total_changed_bits"], h["bus"], h["addr"]))
  return hits


def _accumulate_capture_frame(store: dict[tuple[int, int], dict[str, Any]], bus: int, addr: int, dat: bytes) -> None:
  n = len(dat)
  if n == 0:
    return
  key = (bus, addr)
  rec = store.get(key)
  if rec is None:
    store[key] = {
      "bus": bus,
      "addr": addr,
      "length": n,
      "count": 1,
      "first": bytearray(dat),
      "last": bytearray(dat),
      "or_mask": bytearray(dat),
      "and_mask": bytearray(dat),
      "samples": [bytes(dat)],
    }
    return
  rec["count"] += 1
  m = min(n, rec["length"])
  om = rec["or_mask"]
  am = rec["and_mask"]
  last = rec["last"]
  for i in range(m):
    b = dat[i]
    om[i] |= b
    am[i] &= b
    last[i] = b
  if len(rec["samples"]) < 16 and rec["samples"][-1] != dat:
    rec["samples"].append(bytes(dat))


class Ev4CanLabController:
  """On-demand CAN Catalog, Live Bus Snapshot, and 2-Phase Bit-Diff Finder for nTune Web (:8080).

  Zero CPU / socket overhead when idle: cereal 'can' socket is only opened inside short
  auto-stopping capture threads triggered explicitly by the user.
  """

  def __init__(
    self,
    *,
    repo_path: str | None = None,
    conf_path: str | None = None,
  ) -> None:
    self.catalog_path = _default_catalog_path(repo_path)
    self.discoveries_path = _default_discoveries_path(conf_path)
    self._lock = threading.Lock()
    self._catalog_cache: dict[str, Any] | None = None
    self._catalog_mtime: float = -1.0
    self._catalog_lookup: dict[tuple[int, int], dict[str, Any]] = {}

    # Live capture state
    self._thread: threading.Thread | None = None
    self._stop_ev = threading.Event()
    self._mode: str = "idle"  # idle | baseline | action | snapshot
    self._status_msg: str = "대기 중"
    self._started_mono: float = 0.0
    self._duration_s: float = 0.0
    self._error: str = ""
    self._preset_id: str = "driver_door"
    self._experiment_label: str = "운전석 도어 열기/닫기"
    self._bus_filter: set[int] = {0, 1, 2}
    self._ignore_crc_cnt: bool = True

    self._baseline_data: dict[tuple[int, int], dict[str, Any]] = {}
    self._baseline_ts: float = 0.0
    self._baseline_frames: int = 0
    self._action_data: dict[tuple[int, int], dict[str, Any]] = {}
    self._action_ts: float = 0.0
    self._action_frames: int = 0
    self._diff_hits: list[dict[str, Any]] = []
    self._snapshot_result: dict[str, Any] | None = None

  def stop(self) -> None:
    self._stop_ev.set()
    t = self._thread
    if t is not None and t.is_alive():
      t.join(timeout=1.5)

  def _load_catalog(self) -> dict[str, Any]:
    try:
      st = os.stat(self.catalog_path)
      if self._catalog_cache is not None and st.st_mtime == self._catalog_mtime:
        return self._catalog_cache
      with open(self.catalog_path, "r", encoding="utf-8") as f:
        data = json.load(f)
      if isinstance(data, dict):
        self._catalog_cache = data
        self._catalog_mtime = st.st_mtime
        self._catalog_lookup = {
          (int(e["bus"]), int(e["addr"])): e
          for e in data.get("entries", [])
          if isinstance(e, dict) and "bus" in e and "addr" in e
        }
        return data
    except Exception:
      pass
    # Fallback synthesized from KNOWN_EV4_SIGNALS if catalog JSON hasn't been generated yet
    entries = []
    for (bus, addr), meta in sorted(KNOWN_EV4_SIGNALS.items()):
      entries.append({
        "bus": bus,
        "addr": addr,
        "addr_hex": f"0x{addr:03X}" if addr < 0x1000 else f"0x{addr:08X}",
        "length": 0,
        "hz": 0.0,
        "changing_bytes": 0,
        "has_crc16": False,
        "crc16_xor": "",
        "pattern": "known",
        "name": meta["name"],
        "category": meta["category"],
        "status": meta["status"],
        "direction": meta["dir"],
        "desc": meta["desc"],
        "is_bus2_mirror": False,
        "collision_note": MULTIBUS_COLLISION_ADDRS.get(addr, ""),
        "correlations": [],
      })
    self._catalog_lookup = {(e["bus"], e["addr"]): e for e in entries}
    return {
      "version": 1,
      "generated_at": "",
      "vehicle": "Kia EV4 2025+",
      "corpus": {},
      "summary": {"unique_source_streams": len(entries), "total_bus_addr_pairs": len(entries)},
      "categories": CAN_CATEGORIES,
      "top_correlations": [],
      "entries": entries,
    }

  def load_discoveries(self) -> list[dict[str, Any]]:
    try:
      with open(self.discoveries_path, "r", encoding="utf-8") as f:
        data = json.load(f)
      if isinstance(data, list):
        return data
    except Exception:
      pass
    return []

  def save_discovery(self, payload: dict[str, Any]) -> dict[str, Any]:
    bus = int(payload.get("bus", 0))
    addr_raw = payload.get("addr", 0)
    if isinstance(addr_raw, str):
      addr = int(addr_raw, 16) if addr_raw.lower().startswith("0x") else int(addr_raw)
    else:
      addr = int(addr_raw)
    label = str(payload.get("label") or "").strip()
    if not label:
      raise ValueError("라벨(신호 이름)을 입력해주세요.")
    category = str(payload.get("category") or "body")
    if category not in CAN_CATEGORY_MAP:
      category = "body"
    item = {
      "id": f"disc_{int(time.time() * 1000)}_{bus}_{addr:X}",
      "saved_at": time.strftime("%Y-%m-%d %H:%M:%S"),
      "bus": bus,
      "addr": addr,
      "addr_hex": f"0x{addr:03X}" if addr < 0x1000 else f"0x{addr:08X}",
      "label": label[:80],
      "category": category,
      "preset": str(payload.get("preset") or ""),
      "byte": payload.get("byte"),
      "bits": payload.get("bits") or [],
      "mask_hex": str(payload.get("mask_hex") or ""),
      "before_hex": str(payload.get("before_hex") or ""),
      "after_hex": str(payload.get("after_hex") or ""),
      "notes": str(payload.get("notes") or "")[:300],
    }
    with self._lock:
      items = self.load_discoveries()
      items.insert(0, item)
      _atomic_write_json(self.discoveries_path, items[:200])
    return item

  def delete_discovery(self, disc_id: str) -> bool:
    if not disc_id:
      return False
    with self._lock:
      items = self.load_discoveries()
      new_items = [x for x in items if str(x.get("id")) != disc_id]
      if len(new_items) == len(items):
        return False
      _atomic_write_json(self.discoveries_path, new_items)
      return True

  def get_catalog_payload(self) -> dict[str, Any]:
    cat = self._load_catalog()
    discoveries = self.load_discoveries()
    disc_by_key: dict[tuple[int, int], list[dict[str, Any]]] = defaultdict(list)
    for d in discoveries:
      try:
        disc_by_key[(int(d["bus"]), int(d["addr"]))].append(d)
      except Exception:
        pass
    # Merge user discoveries onto catalog entries (without mutating cache)
    merged_entries: list[dict[str, Any]] = []
    for e in cat.get("entries", []):
      if e.get("is_bus2_mirror"):
        continue
      ec = dict(e)
      ud = disc_by_key.get((int(e["bus"]), int(e["addr"])))
      if ud:
        ec["user_discoveries"] = ud
      merged_entries.append(ec)
    return {
      "version": cat.get("version", 1),
      "generated_at": cat.get("generated_at", ""),
      "vehicle": cat.get("vehicle", "Kia EV4 2025+"),
      "fingerprint": cat.get("fingerprint", {}),
      "corpus": cat.get("corpus", {}),
      "summary": cat.get("summary", {}),
      "categories": CAN_CATEGORIES,
      "presets": CAN_DIFF_PRESETS,
      "top_correlations": cat.get("top_correlations", []),
      "entries": merged_entries,
      "discoveries": discoveries,
      "discoveries_path": self.discoveries_path,
    }

  def get_status(self) -> dict[str, Any]:
    with self._lock:
      now = time.monotonic()
      running = self._thread is not None and self._thread.is_alive() and self._mode != "idle"
      elapsed = max(0.0, now - self._started_mono) if running else 0.0
      remaining = max(0.0, self._duration_s - elapsed) if running else 0.0
      return {
        "mode": self._mode if running else "idle",
        "running": running,
        "status_msg": self._status_msg,
        "error": self._error,
        "elapsed_s": round(elapsed, 2),
        "duration_s": round(self._duration_s, 2),
        "remaining_s": round(remaining, 2),
        "preset_id": self._preset_id,
        "experiment_label": self._experiment_label,
        "ignore_crc_cnt": self._ignore_crc_cnt,
        "baseline_ready": bool(self._baseline_data),
        "baseline_ids": len(self._baseline_data),
        "baseline_frames": self._baseline_frames,
        "baseline_age_s": round(max(0.0, time.time() - self._baseline_ts), 1) if self._baseline_ts > 0 else None,
        "action_ids": len(self._action_data),
        "action_frames": self._action_frames,
        "diff_hits": list(self._diff_hits[:60]),
        "diff_total_hits": len(self._diff_hits),
        "snapshot": self._snapshot_result,
      }

  def cancel(self) -> dict[str, Any]:
    self._stop_ev.set()
    t = self._thread
    if t is not None and t.is_alive():
      t.join(timeout=1.5)
    with self._lock:
      self._mode = "idle"
      self._status_msg = "캡처 취소됨"
    return self.get_status()

  def _start_capture_worker(self, mode: str, duration_s: float, bus_filter: set[int]) -> dict[str, Any]:
    self._stop_ev.set()
    t_prev = self._thread
    if t_prev is not None and t_prev.is_alive():
      t_prev.join(timeout=1.5)

    self._load_catalog()
    self._stop_ev = threading.Event()
    dur = max(1.0, min(15.0, float(duration_s)))
    with self._lock:
      self._mode = mode
      self._duration_s = dur
      self._started_mono = time.monotonic()
      self._bus_filter = set(bus_filter)
      self._error = ""
      if mode == "baseline":
        self._baseline_data = {}
        self._baseline_frames = 0
        self._diff_hits = []
        self._status_msg = f"기준선 캡처 중 ({dur:.1f}초) — 차량을 건드리지 마세요..."
      elif mode == "action":
        self._action_data = {}
        self._action_frames = 0
        self._diff_hits = []
        self._status_msg = f"조작 캡처 중 ({dur:.1f}초) — 지금 [{self._experiment_label}] 조작하세요!"
      elif mode == "snapshot":
        self._snapshot_result = None
        self._status_msg = f"실시간 CAN 버스 스냅샷 수집 중 ({dur:.1f}초)..."

    self._thread = threading.Thread(
      target=self._run_live_capture,
      args=(mode, dur, set(bus_filter)),
      name=f"ev4_can_{mode}",
      daemon=True,
    )
    self._thread.start()
    return self.get_status()

  def start_baseline(
    self,
    *,
    preset_id: str = "driver_door",
    label: str = "",
    duration_s: float = 2.0,
    buses: list[int] | None = None,
    ignore_crc_cnt: bool = True,
  ) -> dict[str, Any]:
    p_map = {p["id"]: p["label"] for p in CAN_DIFF_PRESETS}
    with self._lock:
      self._preset_id = str(preset_id or "custom")
      self._experiment_label = str(label or p_map.get(self._preset_id, "자유 실험")).strip()
      self._ignore_crc_cnt = bool(ignore_crc_cnt)
    bus_set = {int(b) for b in buses if int(b) in (0, 1, 2)} if buses else {0, 1, 2}
    return self._start_capture_worker("baseline", duration_s, bus_set or {0, 1, 2})

  def start_action(
    self,
    *,
    duration_s: float = 3.5,
    ignore_crc_cnt: bool | None = None,
  ) -> dict[str, Any]:
    with self._lock:
      if not self._baseline_data:
        raise ValueError("먼저 1단계 [기준선 캡처]를 실행해주세요.")
      if ignore_crc_cnt is not None:
        self._ignore_crc_cnt = bool(ignore_crc_cnt)
      bus_set = set(self._bus_filter)
    return self._start_capture_worker("action", duration_s, bus_set)

  def start_snapshot(self, *, duration_s: float = 2.0, buses: list[int] | None = None) -> dict[str, Any]:
    bus_set = {int(b) for b in buses if int(b) in (0, 1, 2)} if buses else {0, 1, 2}
    return self._start_capture_worker("snapshot", duration_s, bus_set or {0, 1, 2})

  def _run_live_capture(self, mode: str, duration_s: float, bus_filter: set[int]) -> None:
    store: dict[tuple[int, int], dict[str, Any]] = {}
    total_frames = 0
    sock = None
    try:
      try:
        import openpilot.cereal.messaging as messaging
      except ImportError:
        import cereal.messaging as messaging
      sock = messaging.sub_sock("can", conflate=False)
      # Drain stale backlog quickly before measurement window
      for _ in range(30):
        if messaging.recv_one_or_none(sock) is None:
          break
      t0 = time.monotonic()
      deadline = t0 + duration_s
      while not self._stop_ev.is_set() and time.monotonic() < deadline:
        msgs = messaging.drain_sock(sock, wait_for_one=False)
        if not msgs:
          time.sleep(0.01)
          continue
        for msg in msgs:
          for c in msg.can:
            src = int(c.src)
            if src >= 128 or src not in bus_filter:
              continue
            _accumulate_capture_frame(store, src, int(c.address), bytes(c.dat))
            total_frames += 1
      elapsed = max(0.05, time.monotonic() - t0)
      self._finalize_capture(mode, store, total_frames, elapsed)
    except Exception as exc:
      with self._lock:
        self._mode = "idle"
        self._error = f"실시간 CAN 소켓 접근 실패: {exc}"
        self._status_msg = "CAN 캡처 오류 (차량 IG-ON 및 pandad 실행 상태 확인)"
    finally:
      if sock is not None:
        try:
          sock.close()
        except Exception:
          pass

  def _finalize_capture(
    self,
    mode: str,
    store: dict[tuple[int, int], dict[str, Any]],
    total_frames: int,
    elapsed_s: float,
  ) -> None:
    with self._lock:
      if mode == "baseline":
        self._baseline_data = store
        self._baseline_frames = total_frames
        self._baseline_ts = time.time()
        self._mode = "idle"
        if total_frames == 0:
          self._status_msg = "기준선 프레임 0건 — 차량 시동(IG-ON) 또는 CAN 연결을 확인하세요"
        else:
          self._status_msg = f"기준선 완료 ({len(store)}개 ID / {total_frames}프레임) → 이제 [2단계 조작 캡처]를 누르세요!"
      elif mode == "action":
        self._action_data = store
        self._action_frames = total_frames
        self._action_ts = time.time()
        hits = compute_bit_diff(
          self._baseline_data,
          store,
          self._catalog_lookup,
          ignore_crc_cnt=self._ignore_crc_cnt,
          ignore_bus2_mirror=True,
        )
        self._diff_hits = hits
        self._mode = "idle"
        if total_frames == 0:
          self._status_msg = "조작 캡처 프레임 0건 — CAN 수신이 끊겼습니다"
        elif hits:
          self._status_msg = f"Bit-Diff 완료! 기준선 안정 비트 변화 {len(hits)}개 ID 발견"
        else:
          self._status_msg = "변화된 안정 비트가 없습니다 — 조작이 하네스 ECAN/ACAN에 없거나 기준선 중 움직였을 수 있습니다"
      elif mode == "snapshot":
        bus_cnt: Counter[int] = Counter()
        items: list[dict[str, Any]] = []
        for (bus, addr), rec in sorted(store.items()):
          if bus == 2 and addr not in BUS2_CAMERA_ORIGIN_ADDRS:
            continue
          bus_cnt[bus] += 1
          ce = self._catalog_lookup.get((bus, addr))
          kn = KNOWN_EV4_SIGNALS.get((bus, addr))
          ch = sum(1 for i in range(rec["length"]) if (rec["or_mask"][i] ^ rec["and_mask"][i]) != 0)
          items.append({
            "bus": bus,
            "addr": addr,
            "addr_hex": f"0x{addr:03X}" if addr < 0x1000 else f"0x{addr:08X}",
            "length": rec["length"],
            "hz": round(rec["count"] / max(elapsed_s, 0.1), 1),
            "frames": rec["count"],
            "changing_bytes": ch,
            "name": (ce or {}).get("name") or (kn or {}).get("name") or f"B{bus}_0x{addr:03X}",
            "category": (ce or {}).get("category") or (kn or {}).get("category") or ("adas" if bus == 1 else "body"),
            "status": (ce or {}).get("status") or (kn or {}).get("status") or "undecoded",
            "last_hex": bytes(rec["last"][:rec["length"]]).hex().upper(),
          })
        bus1_alive = bus_cnt.get(1, 0) > 0
        self._snapshot_result = {
          "captured_at": time.strftime("%H:%M:%S"),
          "duration_s": round(elapsed_s, 2),
          "total_frames": total_frames,
          "unique_ids": len(items),
          "bus0_ids": bus_cnt.get(0, 0),
          "bus1_ids": bus_cnt.get(1, 0),
          "bus2_cam_ids": bus_cnt.get(2, 0),
          "bus1_alive": bus1_alive,
          "ig_state": "IG-ON 정상 (Bus 0+1+2 활성)" if bus1_alive else ("IG-OFF / 충전 대기 (Bus 1 침묵)" if total_frames > 0 else "CAN 무신호 (오프로드)"),
          "items": items,
        }
        self._mode = "idle"
        self._status_msg = f"실시간 스냅샷 완료: {len(items)}개 고유 ID ({self._snapshot_result['ig_state']})"

  def feed_synthetic_diff_for_test(
    self,
    baseline_frames: list[tuple[int, int, bytes]],
    action_frames: list[tuple[int, int, bytes]],
    *,
    preset_id: str = "driver_door",
    label: str = "테스트 실험",
    ignore_crc_cnt: bool = True,
  ) -> list[dict[str, Any]]:
    """Deterministic helper for unit tests without live cereal CAN socket."""
    self._load_catalog()
    b_store: dict[tuple[int, int], dict[str, Any]] = {}
    a_store: dict[tuple[int, int], dict[str, Any]] = {}
    for bus, addr, dat in baseline_frames:
      _accumulate_capture_frame(b_store, bus, addr, dat)
    for bus, addr, dat in action_frames:
      _accumulate_capture_frame(a_store, bus, addr, dat)
    with self._lock:
      self._preset_id = preset_id
      self._experiment_label = label
      self._ignore_crc_cnt = ignore_crc_cnt
    self._finalize_capture("baseline", b_store, len(baseline_frames), 2.0)
    self._finalize_capture("action", a_store, len(action_frames), 3.0)
    return list(self._diff_hits)


def main() -> None:
  ap = argparse.ArgumentParser(description="Kia EV4 Full-Harness CAN-FD Profiler & Correlator")
  ap.add_argument("--realdata", default="/data/media/0/realdata", help="Path to openpilot realdata directory")
  ap.add_argument("--max-segments", type=int, default=36, help="Max diverse segments to scan across all routes")
  ap.add_argument("--steady-segment", default="00000032--9a2402aab0--30", help="Reference steady-state highway segment")
  ap.add_argument("--min-r", type=float, default=0.85, help="Minimum |r| for auto-correlation discovery")
  ap.add_argument("--out-json", default=os.path.join(BASEDIR, "docs", "EV4_CAN_CATALOG.json"), help="Output catalog JSON path")
  ap.add_argument("--out-md", default=os.path.join(BASEDIR, "docs", "EV4_CAN_FULL_REPORT.md"), help="Output markdown report path")
  args = ap.parse_args()

  t0 = time.monotonic()
  catalog = scan_rlog_corpus(
    args.realdata,
    max_segments=args.max_segments,
    steady_segment=args.steady_segment,
    corr_min_r=args.min_r,
  )
  _atomic_write_json(args.out_json, catalog)
  md = generate_markdown_report(catalog)
  os.makedirs(os.path.dirname(os.path.abspath(args.out_md)), exist_ok=True)
  with open(args.out_md, "w", encoding="utf-8") as f:
    f.write(md)
  dt = time.monotonic() - t0
  s = catalog["summary"]
  print(
    f"DONE in {dt:.1f}s | pairs={s['total_bus_addr_pairs']} unique={s['unique_source_streams']} "
    f"crc16={s['crc16_proven_count']} cnt={s['counter_detected_count']} "
    f"top_corr={len(catalog['top_correlations'])} status={s['status_unique']}"
  )


if __name__ == "__main__":
  main()
