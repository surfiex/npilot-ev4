import contextlib
import json
import math
import os
import signal
import tempfile
import threading
import time
import weakref
from enum import Enum

try:
  import fcntl
except ImportError:
  fcntl = None


class LatType(Enum):
  NONE = 0
  TORQUE = 2


class GroupType:
  NONE = "none"
  TORQUE = "lat_torque_v4"
  COMMON = "common"
  SCC = "scc_v3"


NTUNE_GROUPS: list[dict[str, str]] = [
  {
    "id": GroupType.SCC,
    "title": "가감속 · 안전",
    "subtitle": "차간거리, 정차 감각, 신호등·커브·끼어들기 감속 및 크루즈 버튼",
  },
  {
    "id": GroupType.COMMON,
    "title": "차선·추월·조향·화면",
    "subtitle": "차선변경·스마트 추월·IC 진출, E2E 차선 중앙, 사운드·화면 및 조향 감각",
  },
  {
    "id": GroupType.TORQUE,
    "title": "토크 조향",
    "subtitle": "토크 제어 차량 전용 (EV4는 각도제어 차량)",
  },
]

NTUNE_SCHEMA: dict[str, list[dict]] = {
  GroupType.SCC: [
    {"key": "stopDistance", "label": "앞차 정차 거리", "min": 3.5, "max": 7.0, "default": 5.0, "step": 0.1, "unit": "m", "kind": "float",
     "desc": "앞차가 멈출 때 유지할 목표 거리입니다 (기본 5.0m; 능동 자동 차간거리 ON 시 5.0m 기준으로 1단 3.8m / 2단 4.4m / 3단 5.0m / 4단 5.6m 자동 적용)."},
    {"key": "comportBrake", "label": "감속 부드러움", "min": 2.3, "max": 2.7, "default": 2.6, "step": 0.05, "unit": "m/s²", "kind": "float",
     "desc": "높을수록 미리 여유롭게 감속하고, 낮을수록 단단하게 감속합니다."},
    {"key": "accelTargetFactor", "label": "가속 반응 배율", "min": 0.7, "max": 1.5, "default": 1.0, "step": 0.02, "unit": "x", "kind": "float",
     "desc": "전반적인 가속 강도 배율입니다 (1.0 = 기본)."},
    {"key": "decelTargetFactor", "label": "감속 반응 배율", "min": 0.7, "max": 1.5, "default": 1.0, "step": 0.02, "unit": "x", "kind": "float",
     "desc": "전반적인 감속 강도 배율입니다 (1.0 = 기본)."},
    {"key": "longActuatorDelay", "label": "차량 가감속 응답 지연", "min": 0.1, "max": 1.0, "default": 0.35, "step": 0.05, "unit": "s", "kind": "float",
     "desc": "EV4 모터·브레이크 응답 예측 시간입니다 (EV4 기본 0.35초)."},
    {"key": "stoppingDecelRate", "label": "정차 직전 브레이크 부드러움", "min": 0.2, "max": 1.5, "default": 0.8, "step": 0.05, "unit": "m/s³", "kind": "float",
     "desc": "낮을수록 완전히 멈추는 순간의 울컥거림이 줄어듭니다."},
    {"key": "followDistanceFactor", "label": "주행 차간거리 배율", "min": 0.7, "max": 1.4, "default": 1.0, "step": 0.05, "unit": "x", "kind": "float",
     "desc": "핸들 1~4단 차간거리의 전체 여유 폭을 조절합니다 (높을수록 멀리 추종)."},
    {"key": "dynamicAutoGap", "label": "능동 자동 차간거리 (속도·상황 연동)", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool", "rec": "권장",
     "desc": "ON(권장): 저속은 밀착(끼어들기 방지), 고속은 급제동 방어 거리로 자동 확장하고 1~4단별 정차거리(3.8~5.6m)·급감속·2대앞·우천/슬립에 능동 대응합니다. OFF 시 기존 고정 차간거리 사용."},
    {"key": "curveSpeedFactor", "label": "커브 자동 감속 민감도", "min": 0.0, "max": 2.0, "default": 1.0, "step": 0.05, "unit": "x", "kind": "float",
     "desc": "0이면 끄기, 높을수록 커브 진입 전 더 여유 있게 속도를 줄입니다."},
    {"key": "curveMinSpeedKph", "label": "커브 감속 최저 속도", "min": 20.0, "max": 80.0, "default": 35.0, "step": 5.0, "unit": "km/h", "kind": "float",
     "desc": "커브 자동 감속 시 이 속도 아래로는 줄이지 않습니다."},
    {"key": "cruiseStepShort", "label": "속도 버튼 짧게 누름 단위", "min": 1.0, "max": 10.0, "default": 1.0, "step": 1.0, "unit": "km/h", "kind": "float",
     "desc": "크루즈 +/− 버튼을 짧게 누를 때 증감되는 속도 단위입니다."},
    {"key": "cruiseStepLong", "label": "속도 버튼 길게 누름 단위", "min": 1.0, "max": 10.0, "default": 10.0, "step": 1.0, "unit": "km/h", "kind": "float",
     "desc": "크루즈 +/− 버튼을 길게 누를 때 증감되는 속도 단위입니다."},
    {"key": "cruiseLongPressSec", "label": "길게 누름 반응 시간", "min": 0.20, "max": 0.70, "default": 0.35, "step": 0.05, "unit": "s", "kind": "float",
     "desc": "속도 버튼을 길게 누를 때 첫 반응까지의 시간입니다 (낮을수록 빠름)."},
    {"key": "stockAutoRegenPass", "label": "순정 스마트 회생제동 유지", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool", "rec": "권장",
     "desc": "크루즈 OFF(조향만 ON) 상태에서 EV4 순정 AUTO 회생제동을 간섭 없이 유지합니다."},
    {"key": "madDecelAssist", "label": "조향모드 회생감속 보조", "min": 0.0, "max": 1.0, "default": 0.0, "step": 1.0, "unit": "", "kind": "bool",
     "desc": "크루즈 OFF에서 엑셀을 떼면 앞차·신호·커브에 맞춰 감속만 부드럽게 보조합니다."},
    {"key": "madAutoEngage", "label": "D단 변속 시 자동 조향 대기", "min": 0.0, "max": 1.0, "default": 0.0, "step": 1.0, "unit": "", "kind": "bool",
     "desc": "D단으로 변속하면 버튼 없이 조향 보조가 자동으로 켜집니다."},
    {"key": "madAutoGasTok", "label": "엑셀 톡 크루즈 진입", "min": 0.0, "max": 1.0, "default": 0.0, "step": 1.0, "unit": "", "kind": "bool",
     "desc": "15 km/h 이상에서 엑셀을 0.4초 이내로 톡 밟았다 떼면 현재 속도로 크루즈를 켭니다."},
    {"key": "ev4StockAdasisLimit", "label": "순정 내비 단속카메라 백업", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool", "rec": "권장",
     "desc": "외부 내비가 끊겨도 EV4 순정 내비의 단속카메라·방지턱·구간단속으로 자동 전환합니다."},
    {"key": "ev4AdasisCurveDecel", "label": "IC 램프·급커브 지도 사전 감속", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool", "rec": "권장",
     "desc": "고속도로 IC 램프 진입 전 순정 지도 곡률을 먼저 읽어 부드럽게 감속합니다."},
    {"key": "ev4CameraTsrLimit", "label": "카메라 표지판(스쿨존) 백업", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool", "rec": "권장",
     "desc": "지도에 없는 임시 30 km/h 스쿨존·공사 표지판을 전방 카메라로 보완합니다."},
    {"key": "ev4SlipCurveGuard", "label": "미끄러운 노면 커브 안전 감속", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool", "rec": "권장",
     "desc": "바퀴 슬립이나 결빙 감지 시 커브 진입 속도를 15% 더 보수적으로 낮춥니다."},
    {"key": "autospeed", "label": "오토스피드 (AI 모델 E2E 가감속)", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool", "rec": "권장",
     "desc": "ON(권장): 주행 AI 모델이 신호등·앞 도로·커브에 맞춰 가감속합니다. OFF: AI E2E 가감속을 끄고 앞차 추종(MPC)·설정속도·커브 감속만 사용합니다(주행 중 실시간 전환 가능)."},
    {"key": "openRoadCruiseBoost", "label": "탁 트인 도로 설정속도 유지", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool", "rec": "권장",
     "desc": "앞차·커브 없는 직선 도로에서 속도가 이유 없이 묶일 때 설정속도까지 부드럽게 가속합니다."},
    {"key": "citsTrafficLightStop", "label": "실시간 신호등 자동 정지 (C-ITS)", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool", "rec": "권장",
     "desc": "빨간불·정지선을 감지해 부드럽게 멈추고 초록불 시 출발합니다. 엑셀 시 즉시 통과합니다."},
    {"key": "citsStopLineOffset", "label": "신호등 정지선 위치 보정", "min": -5.0, "max": 5.0, "default": 0.0, "step": 0.5, "unit": "m", "kind": "float",
     "desc": "+값이면 정지선보다 더 앞에서 여유 있게, -값이면 정지선에 더 가깝게 멈춥니다."},
    {"key": "ev4MultiRadarCutin", "label": "끼어들기 차량 조기 감속", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool", "rec": "권장",
     "desc": "12 km/h 이상 도심·고속·완만한 커브에서 옆 차로 진입 차량을 레이더로 먼저 감지해 조기 감속합니다."},
    {"key": "sccBusMode", "label": "SCC CAN 버스 감지 모드", "min": 0.0, "max": 2.0, "default": 0.0, "step": 1.0, "unit": "", "kind": "choice", "rec": "권장",
     "choices": [0.0, 1.0, 2.0],
     "labels": ["자동 감지 (권장)", "SCC0 강제 (Bus 0)", "SCC2 강제 (Bus 2)"],
     "desc": "자동 감지(권장): 시동 시 실제 CAN 버스 신호(CAN-FD 0x1A0 / 구형 CAN 0x420)를 읽어 SCC0(Bus 0)와 SCC2(Bus 2)를 자동 인식합니다. 인식 오류가 있을 때만 강제 모드를 선택하세요 (변경 후 다음 시동/재부팅 시 반영)."},
    {"key": "frontGreenGo", "label": "맨 앞 초록불 자동 출발 (비C-ITS)", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool", "rec": "권장",
     "desc": "C-ITS 없는 일반 교차로 맨 앞에서 가로형 신호등 적→녹 전환과 모델 경로(>25m)를 함께 확인해 출발합니다 (C-ITS 활성 시 자동 양보, 깜빡이 켜짐 시 차단)."},
    {"key": "cityFreeRoadBoost", "label": "도심 빈 길 가속 보완 (<50km/h)", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool", "rec": "권장",
     "desc": "10.8~52 km/h 탁 트인 도심 직선에서 앞차·커브·신호 감속이 없을 때 설정속도까지 부드럽게 가속합니다."},
    {"key": "followLeadBoost", "label": "앞차 가속 추종 부스트", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool", "rec": "권장",
     "desc": "레이더 앞차가 가속하며 멀어질 때 부드럽게 따라붙습니다 (울컥임 방지 3단 히스테리시스 + 1초 쿨다운 포함)."},
    {"key": "curveSteerDecel", "label": "급커브 조향한계 감속 강화", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool", "rec": "권장",
     "desc": "완만한 커브는 -0.5 m/s²로 유지하고, 조향 한계(90%)를 넘는 급커브에서만 -1.2 m/s²까지 감속합니다."},
    {"key": "scurveCameraDecel", "label": "S-커브 부드러운 카메라 감속", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool", "rec": "권장",
     "desc": "과속카메라 감속 시 저크 제한(0.8 m/s³) S-커브 감속 프로파일을 적용합니다."},
    {"key": "sectionActiveControl", "label": "구간단속 통합 평균속도 제어", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool", "rec": "권장",
     "desc": "순정 CAN(0x363/0x364)과 앱 잔여거리를 융합하고 터널 10분 보정·끝점 150m까지 평균속도 목표를 적용합니다."},
    {"key": "mobileCameraDecel", "label": "이동식 단속 카메라 감속", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool",
     "desc": "TMAP 이동식 단속 카메라(타입 7·8) 안내 시 감속 여부를 선택합니다."},
  ],
  GroupType.COMMON: [
    {"key": "useLiveSteerRatio", "label": "실시간 조향비 자동 학습", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool", "rec": "권장",
     "desc": "주행하면서 차량 조향비를 자동으로 보정합니다 (OFF 시 아래 수동 조향비 사용)."},
    {"key": "steerRatio", "label": "수동 조향비", "min": 10.0, "max": 20.0, "default": 14.1, "step": 0.1, "unit": "", "kind": "float",
     "desc": "실시간 조향비 학습 OFF 시 적용됩니다 (EV4 공식 제원 14.1)."},
    {"key": "pathFactor", "label": "경로 추종 강도", "min": 0.9, "max": 1.1, "default": 1.0, "step": 0.01, "unit": "x", "kind": "float",
     "desc": "목표 곡률 추종 배율입니다 (기본 1.0)."},
    {"key": "angleRateScale", "label": "핸들 반응 속도", "min": 0.5, "max": 1.5, "default": 1.0, "step": 0.05, "unit": "x", "kind": "float",
     "desc": "낮을수록 부드럽고, 높을수록 급커브 반응이 빨라집니다 (기본 1.0)."},
    {"key": "angleMinTorque", "label": "수동 핸들 개입 가벼움", "min": 0.0, "max": 80.0, "default": 30.0, "step": 5.0, "unit": "", "kind": "float",
     "desc": "낮출수록 운전자가 핸들을 돌릴 때 저항이 가벼워집니다 (기본 30)."},
    {"key": "angleMaxTorque", "label": "곡선 최대 조향 힘", "min": 150.0, "max": 250.0, "default": 250.0, "step": 5.0, "unit": "", "kind": "float",
     "desc": "급커브에서 사용할 최대 조향 권한입니다 (기본 250)."},
    {"key": "e2eLaneCenterGain", "label": "차선 중앙 자동 보정 강도", "min": 0.0, "max": 1.5, "default": 1.0, "step": 0.1, "unit": "x", "kind": "float",
     "desc": "0이면 순정 E2E 그대로, 1.0이 표준 권장 강도, 높을수록 차선 중앙을 단단히 유지합니다."},
    {"key": "e2eStraightDeadzone", "label": "직진 좌우 허용 폭", "min": 0.05, "max": 0.35, "default": 0.15, "step": 0.01, "unit": "m", "kind": "float",
     "desc": "직진 중 이 폭(기본 15cm) 이상 치우칠 때만 부드럽게 중앙으로 복귀합니다."},
    {"key": "cameraYawTrimDeg", "label": "장착 각도(Yaw) 미세 보정", "min": -0.8, "max": 0.8, "default": 0.0, "step": 0.05, "unit": "°", "kind": "float",
     "desc": "콤마4 장착 각도 오차로 차선 없는 길에서도 한쪽으로 쏠릴 때 좌(-)·우(+)로 맞춥니다."},
    {"key": "cameraOffset", "label": "차선 내 좌우 위치 이동", "min": -0.25, "max": 0.25, "default": 0.0, "step": 0.01, "unit": "m", "kind": "float",
     "desc": "차선 안에서 목표 주행 위치를 왼쪽(-) 또는 오른쪽(+)으로 cm 단위 이동합니다."},
    {"key": "latSuspendAngleDeg", "label": "급회전 수동개입 일시정지 각도", "min": 0.0, "max": 175.0, "default": 0.0, "step": 5.0, "unit": "°", "kind": "float",
     "desc": "0이면 기본 보호(176.7° 자동 일시정지)만 사용합니다."},
    {"key": "ev4SpasSteerMaxKph", "label": "저속 광각 조향 보조 최대 속도 (SPAS1)", "min": 0.0, "max": 25.0, "default": 0.0, "step": 1.0, "unit": "km/h", "kind": "float",
     "desc": "기본 0(끄기 권장): EV4 ccNC MDPS가 주행(D) 중 단독 SPAS1(0x165) 조향을 거부해 토크 공백·반동이 발생할 수 있습니다. 테스트 시에만 1~25 km/h로 설정하세요(2회 연속 거부 시 해당 주행 자동 잠금)."},
    {"key": "ev4ReverseAutoHazard", "label": "후진(R) 시 자동 비상등", "min": 0.0, "max": 2.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "choice", "rec": "권장",
     "choices": [0.0, 1.0, 2.0],
     "labels": ["끄기", "자동 0x1EA (권장)", "보조 0x16A (SPAS2)"],
     "desc": "후진(R) 기어 0.35초 유지 시 비상등을 자동 점등하고 P/N/D 변속 시 즉시 소등합니다(P→R→D 통과 시 오작동 방지). 0x1EA 미반응 시 보조 0x16A 모드로 실시간 전환 가능합니다."},
    {"key": "ev4ClusterVisual", "label": "EV4 계기판 점선·모드 하이라이트", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool", "rec": "권장",
     "desc": "계기판에 실선/점선 구분과 주행 모드 색상 하이라이트를 함께 표시합니다."},
    {"key": "ev4FarBsdBlock", "label": "수동 깜빡이 원거리(25~88m) 차단", "min": 0.0, "max": 1.0, "default": 0.0, "step": 1.0, "unit": "", "kind": "bool",
     "desc": "OFF(권장): 원거리 경고만 표시 / ON: 수동 깜빡이 시 멀리서 오는 차도 변경 차단."},
    {"key": "autoLaneChange", "label": "깜빡이 자동 차선변경", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool", "rec": "권장",
     "desc": "25 km/h 이상에서 깜빡이를 켜고 옆이 비어 있으면 핸들을 밀지 않아도 자동으로 넘어갑니다."},
    {"key": "ev4ManualBlinkerPriority", "label": "수동 깜빡이 우선 차선변경", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool", "rec": "권장",
     "desc": "수동 깜빡이 자동 차선변경 시 사각지대·측방차량·실선·버스전용차로·터널·갓길·급커브만 안전 차단(대기)하고 불명확 차선·원거리·교량 등의 과잉 차단은 생략합니다. 비상 시 핸들 토크 입력으로 즉시 변경 가능합니다(OFF 시 전체 도로교통법 엄격 적용)."},
    {"key": "autoLaneChangeDelay", "label": "깜빡이 후 진입 대기시간", "min": 0.0, "max": 3.0, "default": 0.0, "step": 0.1, "unit": "s", "kind": "float",
     "desc": "깜빡이를 켠 뒤 차선변경을 시작할 때까지 기다리는 시간입니다 (0.0초 = 즉시)."},
    {"key": "ev4SolidLineBlock", "label": "실선 · 중앙선 차단", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool", "rec": "권장",
     "desc": "카메라가 실선이나 황색 중앙선을 인식하면 자동 차선변경과 추월을 막습니다."},
    {"key": "ev4BusLaneBlock", "label": "버스전용차로 차단", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool", "rec": "권장",
     "desc": "파란색 버스전용차선(점선 포함)이나 버스전용 구간에는 자동으로 들어가지 않습니다."},
    {"key": "ev4KoreaLawGuard", "label": "터널·교량·스쿨존·교차로 차단", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool", "rec": "권장",
     "desc": "한국 도로교통법상 진로변경 금지 구간과 교차로 직전(45m)에서는 자동 변경을 막습니다."},
    {"key": "autoLaneChangeOneTouchHold", "label": "원터치 깜빡이 대기 연장 · 2차로 예약", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool", "rec": "권장",
     "desc": "원터치 깜빡이 중 막혀 있으면 최대 4초 기다렸다가 진입하고, 횡단 직후 한 번 더 치면 2차로 연속 예약됩니다."},
    {"key": "manualLowSpeedTurn", "label": "저속(<30 km/h) 교차로 회전 보조", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool", "rec": "권장",
     "desc": "시내 교차로에서 깜빡이를 켜면 저속 좌·우회전을 부드럽게 보조합니다."},
    {"key": "atcMode", "label": "내비 자동 진출 모드 (ATC)", "min": 0.0, "max": 3.0, "default": 2.0, "step": 1.0, "unit": "", "kind": "choice",
     "choices": [0.0, 1.0, 2.0, 3.0],
     "labels": ["끄기", "안내만", "고속도로 IC (권장)", "전체 (IC+시내)"],
     "desc": "내비 경로(외부 내비 1순위, 순정 내비 2순위)에 맞춰 IC 분기와 차선변경을 자동 수행합니다."},
    {"key": "atcPreLaneChange", "label": "IC 전 끝차로 미리 이동", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool", "rec": "권장",
     "desc": "분기점 1~2 km 전부터 출구 차로로 한 차로씩 여유 있게 미리 이동합니다."},
    {"key": "ev4AutoBlinkerKick", "label": "차량 깜빡이 자동 점등", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool", "rec": "권장",
     "desc": "자동 추월·IC 진출 시 차량 방향지시등을 자동으로 켠 뒤 진입합니다. 레버 조작 시 즉시 해제됩니다."},
    {"key": "autoOvertakeEnabled", "label": "자동 추월 사용", "min": 0.0, "max": 1.0, "default": 0.0, "step": 1.0, "unit": "", "kind": "bool",
     "desc": "고속도로·간선도로에서 느린 앞차를 만나면 좌측 차로가 비었을 때 자동 추월합니다."},
    {"key": "autoOvertakeMinSpeed", "label": "추월 시작 최소 설정속도", "min": 40.0, "max": 110.0, "default": 60.0, "step": 5.0, "unit": "km/h", "kind": "float",
     "desc": "크루즈 설정속도가 이 값 이상일 때만 자동 추월이 동작합니다."},
    {"key": "autoOvertakeSpeedDropPct", "label": "감속 지속 추월 기준", "min": 5.0, "max": 30.0, "default": 10.0, "step": 1.0, "unit": "%", "kind": "float",
     "desc": "앞차 때문에 설정속도보다 이 비율 이상 느려지면 추월 대기를 시작합니다."},
    {"key": "autoOvertakeMaxDropPct", "label": "정체 구간 추월 중지 기준", "min": 0.0, "max": 70.0, "default": 30.0, "step": 5.0, "unit": "%", "kind": "float",
     "desc": "정체로 설정속도보다 이 비율 이상 떨어지면 불필요한 추월을 막습니다 (0 = 제한 없음)."},
    {"key": "autoOvertakeFastSpeedDiff", "label": "감속 전 선제 추월 속도차", "min": 0.0, "max": 50.0, "default": 20.0, "step": 1.0, "unit": "km/h", "kind": "float",
     "desc": "고속도로 앞차가 설정속도보다 이만큼 느리면 감속하기 전에 바로 추월합니다 (0 = 끔)."},
    {"key": "autoOvertakeSlowTime", "label": "저속 유지 확인 시간", "min": 3.0, "max": 30.0, "default": 10.0, "step": 1.0, "unit": "s", "kind": "float",
     "desc": "느린 앞차 뒤에서 이 시간만큼 지속되면 자동 추월을 시작합니다."},
    {"key": "autoOvertakeCooldown", "label": "추월 후 다음 추월 대기시간", "min": 10.0, "max": 120.0, "default": 30.0, "step": 5.0, "unit": "s", "kind": "float",
     "desc": "추월이나 복귀를 마친 뒤 다음 추월까지 쉬는 시간입니다."},
    {"key": "autoOvertakeReturnRight", "label": "추월 후 우측 차로 자동 복귀", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool", "rec": "권장",
     "desc": "앞차를 완전히 지나 우측이 비면 원래 차로로 돌아옵니다. 우측 차량 감지 시 즉시 중단합니다."},
    {"key": "autoOvertakeFarBsdGuard", "label": "후방 원거리 고속차 차단", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool", "rec": "권장",
     "desc": "추월차로 멀리서 빠르게 다가오는 차가 있으면 추월을 보류합니다."},
    {"key": "autoOvertakeMultiRadar", "label": "옆 차로 저속차(헛추월) 차단", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool", "rec": "권장",
     "desc": "옆 차로도 막혀 있으면 나가지 않고, 우측도 느리면 1차로에서 연속 추월합니다."},
    {"key": "autoOvertakeBoostKph", "label": "추월 시 추가 가속 여유", "min": 0.0, "max": 20.0, "default": 10.0, "step": 1.0, "unit": "km/h", "kind": "float",
     "desc": "추월하는 동안만 설정속도보다 더 빠르게 가속해 시원하게 앞지릅니다 (단속·커브 시 자동 0)."},
    {"key": "autoOvertakeProfile", "label": "추월 성향", "min": 0.0, "max": 2.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "choice",
     "choices": [0.0, 1.0, 2.0],
     "labels": ["안정 (여유)", "표준 (권장)", "신속 (민첩)"],
     "desc": "추월 타이밍, 가속 힘, 복귀 간격을 한 번에 조절합니다. 우천 시 자동으로 안정 모드로 내려갑니다."},
    {"key": "autoOvertakeGapSeek", "label": "차선변경 대기 시 갭 정렬", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool", "rec": "권장",
     "desc": "옆 차와 나란히 걸렸을 때 부드럽게 속도를 맞춰 빈 공간을 만들어 진입합니다."},
    {"key": "autoKeepRightEnabled", "label": "1차로 비어 있을 때 자동 양보", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool", "rec": "권장",
     "desc": "고속도로 1차로 정속 주행을 줄이기 위해 우측이 넓게 비면 2차로로 복귀합니다."},
    {"key": "autoPreferLane2", "label": "고속도로 2차로 선호 (3차로 이상 본선)", "min": 0.0, "max": 1.0, "default": 0.0, "step": 1.0, "unit": "", "kind": "bool",
     "desc": "자동 추월 ON 시 편도 3차로 이상 고속도로 본선에서 2차로 추월 후 2차로를 유지하고, 3차로 이상 정속 주행 중 좌측이 비면 2차로로 이동합니다."},
    {"key": "autoMergeYieldEnabled", "label": "합류 차량 좌측 양보", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool", "rec": "권장",
     "desc": "최우측 차로 주행 중 오른쪽 합류 차가 들어오면 좌측이 비었을 때 미리 비켜줍니다."},
    {"key": "autoOvertakeReturnRetryMax", "label": "우측 복귀 재시도 횟수", "min": 0.0, "max": 3.0, "default": 2.0, "step": 1.0, "unit": "회", "kind": "float",
     "desc": "복귀 중 우측 사각지대 감지 시 3초 후 재시도할 횟수입니다. 초과 시 '우측 직접 복귀' 음성 안내."},
    {"key": "fsdLcEntryAssist", "label": "차선변경 초반 머뭇거림 해소", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool", "rec": "권장",
     "desc": "50 km/h 이상에서 차선 진입 시작이 굼뜰 때 승차감 한계 내에서 자연스럽게 밀어줍니다."},
    {"key": "fsdAdjacentShyness", "label": "추월 중 옆 큰 차 미세 회피", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool", "rec": "권장",
     "desc": "추월하면서 오른쪽 차가 바짝 붙어 있으면 차선 안에서 왼쪽으로 살짝(15~22cm) 띄워 지납니다."},
    {"key": "soundVolume", "label": "콤마4 스피커 볼륨", "min": 0.0, "max": 100.0, "default": 100.0, "step": 10.0, "unit": "%", "kind": "float",
     "desc": "0%는 완전 무음, 100%는 주변 소음에 맞춘 자동 볼륨입니다."},
    {"key": "soundMuteNonCriticalOnly", "label": "일반 안내음만 무음 (위험 경보 유지)", "min": 0.0, "max": 1.0, "default": 0.0, "step": 1.0, "unit": "", "kind": "bool",
     "desc": "크루즈 ON/OFF 소리는 끄고 핸들 잡기 등 위험 경보만 유지합니다."},
    {"key": "navSoundMode", "label": "추월 · IC · 신호등 안내음", "min": 0.0, "max": 2.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "choice",
     "choices": [0.0, 1.0, 2.0],
     "labels": ["끄기", "차임음 (권장)", "한국어 음성"],
     "desc": "자동 추월, 우측 직접 복귀, IC 진출, 빨간불 정지 시 안내 방식입니다."},
    {"key": "cutinAlertSound", "label": "끼어들기 경고 알림음", "min": 0.0, "max": 5.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "choice",
     "choices": [0.0, 1.0, 2.0, 3.0, 4.0, 5.0],
     "labels": ["끄기 (화면만)", "짧은 경고음", "부드러운 차임음", "아나운서 음성", "현대·기아 ccNC 톤", "ccNC 톤 + 음성"],
     "desc": "끼어들기 차량 감지 시 100% 순수 콤마4 스피커에서만 출력되는 알림 방식입니다 (차량 CAN/스피커 미개입)."},
    {"key": "screenBrightness", "label": "콤마4 화면 밝기", "min": 0.0, "max": 100.0, "default": 0.0, "step": 5.0, "unit": "%", "kind": "float",
     "desc": "0%는 자동 밝기, 5~100%는 원하는 밝기로 고정합니다."},
    {"key": "screenOffOnroad", "label": "주행 중 화면 자동 끄기", "min": 0.0, "max": 1.0, "default": 0.0, "step": 1.0, "unit": "", "kind": "bool",
     "desc": "외장 HUD 사용 시 5초 뒤 콤마4 화면을 꺼서 야간 눈부심을 줄입니다. 터치 시 즉시 켜집니다."},
    {"key": "ev4SafetyGuards", "label": "안전가드 고도화 (무음해제·300ms컷·순간유예)", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool", "rec": "권장",
     "desc": "의도치 않은 조향 해제 최우선 경고, 순간 소프트 오류(0.5s/1.0s) 유예, 정차 중 벨트/문 조용한 일시정지, Panda 권한 상실 ~300ms 신속 종방향 해제를 활성화합니다."},
    {"key": "dmAlwaysOnSleep", "label": "DM 켬 시 항시 졸음경고·15회 잠금", "min": 0.0, "max": 1.0, "default": 0.0, "step": 1.0, "unit": "", "kind": "bool",
     "desc": "DisableDM=0으로 운전자 모니터링을 켰을 때 1.0.1 항시 졸음 경고와 15회 재시동 잠금을 허용합니다 (기본 OFF)."},
    {"key": "screenMode", "label": "주행 중 콤마 화면 모드", "min": 0.0, "max": 2.0, "default": 0.0, "step": 1.0, "unit": "", "kind": "choice",
     "choices": [0.0, 1.0, 2.0],
     "labels": ["카메라 화면", "시계 (번인방지)", "화면 끄기"],
     "desc": "외장 HUD를 주로 볼 때 '시계 (번인방지)' 모드로 카메라 렌더링을 꺼서 발열과 OLED 번인을 줄이고 KST 시계·핵심 상태만 표시합니다."},
    {"key": "autoDarkBrightness", "label": "자동 밝기 야간 10% 확장 (AUTO_DARK)", "min": 0.0, "max": 1.0, "default": 0.0, "step": 1.0, "unit": "", "kind": "bool",
     "desc": "자동 밝기 사용 시 야간 하한을 18%에서 10%(OLED 디밍)까지 낮춰 눈부심을 줄입니다. 경고 시 자동으로 밝기가 복귀됩니다."},
  ],
  GroupType.TORQUE: [
    {"key": "latAccelFactor", "label": "횡가속 계수 (latAccelFactor)", "min": 0.5, "max": 4.5, "default": 2.7, "step": 0.05, "unit": "", "kind": "float",
     "desc": "토크 컨트롤러 횡가속 게인"},
    {"key": "friction", "label": "조향 마찰 보정 (friction)", "min": 0.0, "max": 0.2, "default": 0.08, "step": 0.005, "unit": "", "kind": "float",
     "desc": "토크 컨트롤러 마찰 보상 계수"},
    {"key": "angle_deadzone_v2", "label": "조향각 데드존", "min": 0.0, "max": 2.0, "default": 0.0, "step": 0.1, "unit": "°", "kind": "float",
     "desc": "미세 조향 흔들림 억제 데드존"},
  ],
}

_SCHEMA_BY_GROUP: dict[str, dict[str, dict]] = {
  group: {item["key"]: item for item in items}
  for group, items in NTUNE_SCHEMA.items()
}


CONF_PATH = os.environ.get('NTUNE_CONF_PATH', '/data/ntune/')
CONF_LAT_TORQUE_FILE = os.path.join(CONF_PATH, GroupType.TORQUE + '.json')

ntunes = {}
_watch_fds: dict[str, int] = {}


def _file_stat(path: str) -> tuple[int, int, int] | None:
  try:
    st = os.stat(path)
    return (st.st_mtime_ns, st.st_ino, st.st_size)
  except OSError:
    return None


def _atomic_write_json(path: str, conf: dict) -> None:
  parent = os.path.dirname(os.path.abspath(path))
  os.makedirs(parent, exist_ok=True)
  tmp_path: str | None = None
  try:
    with tempfile.NamedTemporaryFile(
      mode='w',
      dir=parent,
      prefix='.ntune_',
      suffix='.tmp',
      delete=False,
      encoding='utf-8',
    ) as f:
      tmp_path = f.name
      json.dump(conf, f, indent=2, sort_keys=False)
      f.flush()
      os.fsync(f.fileno())
    os.chmod(tmp_path, 0o666)
    os.replace(tmp_path, path)
    tmp_path = None
    try:
      dir_fd = os.open(parent, os.O_RDONLY)
      try:
        os.fsync(dir_fd)
      finally:
        os.close(dir_fd)
    except (OSError, AttributeError):
      pass
  finally:
    if tmp_path is not None and os.path.exists(tmp_path):
      try:
        os.unlink(tmp_path)
      except OSError:
        pass


def _ensure_dir_watch(conf_dir: str) -> None:
  if fcntl is None or not hasattr(signal, 'SIGIO'):
    return
  norm_dir = os.path.abspath(conf_dir)
  if norm_dir in _watch_fds:
    return
  try:
    signal.signal(signal.SIGIO, file_watch_handler)
    signal.siginterrupt(signal.SIGIO, False)
    fd = os.open(norm_dir, os.O_RDONLY)
    mask = fcntl.DN_MODIFY | fcntl.DN_CREATE | getattr(fcntl, 'DN_RENAME', 0) | fcntl.DN_MULTISHOT
    fcntl.fcntl(fd, fcntl.F_SETSIG, 0)
    fcntl.fcntl(fd, fcntl.F_NOTIFY, mask)
    _watch_fds[norm_dir] = fd
  except Exception:
    pass


def file_watch_handler(signum, frame):
  global ntunes
  for ntune in list(ntunes.values()):
    if ntune is not None:
      ntune.handle()


def _group_file_path(group: str, conf_path: str | None = None) -> str:
  if group not in NTUNE_SCHEMA:
    raise ValueError(f"Unknown nTune group: {group}")
  base = conf_path if conf_path is not None else CONF_PATH
  return os.path.join(base, f"{group}.json")


def _normalize_schema_value(spec: dict, raw) -> float:
  if isinstance(raw, bool):
    val = 1.0 if raw else 0.0
  elif isinstance(raw, (int, float)):
    val = float(raw)
  else:
    raise ValueError(f"Invalid value type for {spec['key']}: {raw!r}")
  if not math.isfinite(val):
    raise ValueError(f"Non-finite value for {spec['key']}: {raw!r}")
  val = max(float(spec["min"]), min(float(spec["max"]), val))
  if spec.get("kind") == "bool":
    val = 1.0 if val >= 0.5 else 0.0
  elif spec.get("kind") == "choice" and spec.get("choices"):
    val = float(min(spec["choices"], key=lambda c: (abs(float(c) - val), -float(c))))
  else:
    val = round(val, 6)
  return val


def ntune_defaults(group: str) -> dict[str, float]:
  if group not in NTUNE_SCHEMA:
    raise ValueError(f"Unknown nTune group: {group}")
  return {spec["key"]: float(spec["default"]) for spec in NTUNE_SCHEMA[group]}


def ntune_read_group(group: str, conf_path: str | None = None) -> dict[str, float]:
  path = _group_file_path(group, conf_path)
  defaults = ntune_defaults(group)
  data: dict = {}
  try:
    if os.path.exists(path) and os.path.getsize(path) > 0:
      with open(path, 'r', encoding='utf-8') as f:
        loaded = json.load(f)
      if isinstance(loaded, dict):
        data = loaded
  except Exception:
    data = {}

  out: dict[str, float] = {}
  for spec in NTUNE_SCHEMA[group]:
    key = spec["key"]
    if key in data:
      try:
        out[key] = _normalize_schema_value(spec, data[key])
      except ValueError:
        out[key] = defaults[key]
    else:
      out[key] = defaults[key]
  if group == GroupType.COMMON and int(round(out.get("screenMode", 0.0))) == 0 and out.get("screenOffOnroad", 0.0) >= 0.5:
    out["screenMode"] = 2.0
  return out


def ntune_write_group(group: str, updates: dict, conf_path: str | None = None) -> dict[str, float]:
  if not isinstance(updates, dict):
    raise ValueError("updates must be a mapping")
  spec_map = _SCHEMA_BY_GROUP.get(group)
  if spec_map is None:
    raise ValueError(f"Unknown nTune group: {group}")

  current = ntune_read_group(group, conf_path)
  for key, raw_val in updates.items():
    if key not in spec_map:
      raise ValueError(f"Unknown key '{key}' in group '{group}'")
    current[key] = _normalize_schema_value(spec_map[key], raw_val)

  # Keep screenMode (0/1/2) and legacy screenOffOnroad (0/1) bidirectionally synced
  if group == GroupType.COMMON and "screenMode" in spec_map and "screenOffOnroad" in spec_map:
    if "screenMode" in updates and "screenOffOnroad" not in updates:
      current["screenOffOnroad"] = 1.0 if int(round(current["screenMode"])) == 2 else 0.0
    elif "screenOffOnroad" in updates and "screenMode" not in updates:
      if current["screenOffOnroad"] >= 0.5:
        current["screenMode"] = 2.0
      elif int(round(current["screenMode"])) == 2:
        current["screenMode"] = 0.0

  path = _group_file_path(group, conf_path)
  _atomic_write_json(path, current)
  return current


def ntune_reset_group(group: str, conf_path: str | None = None) -> dict[str, float]:
  defaults = ntune_defaults(group)
  path = _group_file_path(group, conf_path)
  _atomic_write_json(path, defaults)
  return defaults


class nTune:
  def get_ctrl(self):
    return self.ctrl() if self.ctrl is not None else None

  def __del__(self):
    if getattr(self, 'group', None) == GroupType.NONE and getattr(self, 'key', None) in ntunes:
      ntunes[self.key] = None

  def __init__(self, CP=None, ctrl=None, group=None, conf_path: str | None = None):
    self.invalidated = False
    self.CP = CP
    self.ctrl = weakref.ref(ctrl) if ctrl is not None else None
    self.type = LatType.NONE
    self.group = GroupType.NONE if group is None else group
    self.config = {}
    self.key = str(self)
    self.disable_lateral_live_tuning = False
    self._last_mtime = 0.0
    self._last_stat: tuple[int, int, int] | None = None
    self._last_poll_ts = time.monotonic()

    base_conf = conf_path if conf_path is not None else CONF_PATH
    if "LatControlTorque" in str(type(ctrl)):
      self.type = LatType.TORQUE
      self.file = os.path.join(base_conf, GroupType.TORQUE + '.json') if conf_path is not None else CONF_LAT_TORQUE_FILE
    else:
      self.file = os.path.join(base_conf, f"{self.group}.json")

    try:
      os.makedirs(os.path.dirname(os.path.abspath(self.file)), exist_ok=True)
    except OSError:
      pass

    self.read()

    if self.group == GroupType.NONE:
      ntunes[self.key] = self

    _ensure_dir_watch(os.path.dirname(os.path.abspath(self.file)))

  def handle(self):
    try:
      stat_sig = _file_stat(self.file)
      if stat_sig is None or stat_sig[2] == 0:
        return
      if stat_sig == self._last_stat:
        return

      with open(self.file, 'r', encoding='utf-8') as f:
        loaded = json.load(f)
      if not isinstance(loaded, dict):
        return
      self.config = loaded

      if self.checkValid():
        self.write_config(self.config)
      else:
        self._last_stat = _file_stat(self.file)

      self._last_mtime = os.path.getmtime(self.file)
      self.invalidated = True
    except Exception:
      pass

  def check(self):
    now = time.monotonic()
    if fcntl is None or (now - self._last_poll_ts) >= 1.0:
      self._last_poll_ts = now
      self.handle()
    if self.invalidated:
      self.invalidated = False
      self.update()

  def read(self):
    success = False
    try:
      if os.path.exists(self.file) and os.path.getsize(self.file) > 0:
        with open(self.file, 'r', encoding='utf-8') as f:
          loaded = json.load(f)
        if not isinstance(loaded, dict):
          raise ValueError("Invalid JSON object")
        self.config = loaded

        if self.checkValid():
          self.write_config(self.config)
        else:
          self._last_stat = _file_stat(self.file)

        self._last_mtime = os.path.getmtime(self.file)
        self.update()
        success = True
    except Exception:
      pass

    if not success:
      try:
        self.write_default()
        if os.path.exists(self.file):
          with open(self.file, 'r', encoding='utf-8') as f:
            loaded = json.load(f)
          if isinstance(loaded, dict):
            self.config = loaded
          if self.checkValid():
            self.write_config(self.config)
          else:
            self._last_stat = _file_stat(self.file)
          self._last_mtime = os.path.getmtime(self.file)
        self.update()
      except Exception:
        self.checkValid()
        self.update()

  def checkValue(self, key, min_, max_, default_, choices=None):
    updated = False
    if key not in self.config:
      self.config[key] = default_
      updated = True
    else:
      raw = self.config[key]
      if isinstance(raw, bool):
        val = 1.0 if raw else 0.0
        self.config[key] = val
        updated = True
      elif isinstance(raw, (int, float)) and math.isfinite(float(raw)):
        val = float(raw)
      else:
        self.config[key] = default_
        return True

      if min_ > val:
        self.config[key] = min_
        updated = True
      elif max_ < val:
        self.config[key] = max_
        updated = True
      elif choices:
        snapped = float(min(choices, key=lambda c: (abs(float(c) - val), -float(c))))
        if abs(val - snapped) > 1e-6:
          self.config[key] = snapped
          updated = True
    return updated

  def _checkValidGroup(self, group: str) -> bool:
    updated = False
    for spec in NTUNE_SCHEMA[group]:
      if self.checkValue(spec["key"], spec["min"], spec["max"], spec["default"], choices=spec.get("choices")):
        updated = True
    return updated

  def checkValid(self):
    if self.type == LatType.TORQUE or self.group == GroupType.TORQUE:
      return self.checkValidTorque()
    elif self.group == GroupType.COMMON:
      return self.checkValidCommon()
    elif self.group == GroupType.SCC:
      return self.checkValidSCC()
    return False

  def update(self):
    if self.disable_lateral_live_tuning:
      return
    if self.type == LatType.TORQUE:
      self.updateTorque()

  def checkValidCommon(self):
    updated = self._checkValidGroup(GroupType.COMMON)
    if int(round(float(self.config.get("screenMode", 0.0)))) == 0 and float(self.config.get("screenOffOnroad", 0.0)) >= 0.5:
      self.config["screenMode"] = 2.0
      updated = True
    return updated

  def checkValidTorque(self):
    return self._checkValidGroup(GroupType.TORQUE)

  def checkValidSCC(self):
    return self._checkValidGroup(GroupType.SCC)

  def updateTorque(self):
    torque = self.get_ctrl()
    if torque is not None:
      torque.steering_angle_deadzone_deg = float(self.config["angle_deadzone_v2"])
      torque.torque_params.latAccelFactor = float(self.config["latAccelFactor"])
      torque.torque_params.friction = float(self.config["friction"])
      torque.update_limits()

  def read_cp(self):
    try:
      if self.CP is not None:
        if self.type == LatType.TORQUE:
          self.config["latAccelFactor"] = float(self.CP.lateralTuning.torque.latAccelFactor)
          self.config["friction"] = round(float(self.CP.lateralTuning.torque.friction), 3)
          self.config["angle_deadzone_v2"] = round(float(self.CP.lateralTuning.torque.steeringAngleDeadzoneDeg), 1)
        else:
          self.config["useLiveSteerRatio"] = 1.
          self.config["steerRatio"] = round(float(self.CP.steerRatio), 2)
    except Exception:
      pass

  def write_default(self):
    try:
      self.read_cp()
      self.checkValid()
      self.write_config(self.config)
    except Exception:
      pass

  def write_config(self, conf):
    try:
      _atomic_write_json(self.file, conf)
      self._last_stat = _file_stat(self.file)
    except Exception:
      pass


def ntune_get(group, key):
  global ntunes
  if group not in ntunes or ntunes[group] is None:
    ntunes[group] = nTune(group=group)

  ntune = ntunes[group]
  ntune.check()

  if ntune.config is None or key not in ntune.config:
    ntune.read()

  v = ntune.config.get(key)
  if v is None:
    ntune.checkValid()
    v = ntune.config[key]

  return v


def ntune_common_get(key):
  return ntune_get(GroupType.COMMON, key)


def ntune_common_enabled(key):
  return ntune_common_get(key) > 0.5


def ntune_scc_get(key):
  return ntune_get(GroupType.SCC, key)


def ntune_torque_get(key):
  return ntune_get(GroupType.TORQUE, key)


def ntune_init():
  group_values = [value for key, value in GroupType.__dict__.items() if not key.startswith('__') and not callable(value)]
  for group in group_values:
    if group != GroupType.NONE:
      nTune(group=group)


PENDING_REBOOT_PARAMS_PATH = os.path.join(CONF_PATH, "pending_reboot_params.json")


def put_verified(params, key: str, value, *, is_bool: bool = False, spec_type: str | None = None) -> bool:
  """Write a Param and immediately read it back to guard against silent C++ Params::put failures."""
  try:
    resolved_type = (spec_type or "").lower()
    if is_bool or resolved_type == "bool":
      target = bool(value)
      params.put_bool(key, target, block=True)
      return bool(params.get_bool(key)) == target
    # Detect ParamKeyType.INT / FLOAT / BOOL (Python 3.12 IntEnum.__str__ returns digits, so use .name)
    if not resolved_type and hasattr(params, "get_type"):
      try:
        raw_pt = params.get_type(key)
        pt = getattr(raw_pt, "name", str(raw_pt)).upper()
        if "INT" in pt:
          resolved_type = "int"
        elif "FLOAT" in pt:
          resolved_type = "float"
        elif "BOOL" in pt:
          resolved_type = "bool"
      except Exception:
        pass
    if resolved_type == "bool":
      target = bool(value)
      params.put_bool(key, target, block=True)
      return bool(params.get_bool(key)) == target
    if resolved_type == "int":
      target_int = int(value)
      params.put(key, target_int, block=True)
      got = params.get(key)
      if isinstance(got, (bytes, bytearray)):
        got = got.decode("utf-8", errors="ignore").strip()
      return got is not None and int(got) == target_int
    if resolved_type == "float":
      import math as _math
      target_f = float(value)
      params.put(key, target_f, block=True)
      got = params.get(key)
      if isinstance(got, (bytes, bytearray)):
        got = got.decode("utf-8", errors="ignore").strip()
      return got is not None and _math.isclose(float(got), target_f, rel_tol=1e-6, abs_tol=1e-6)
    target_str = str(value)
    params.put(key, target_str, block=True)
    got = params.get(key)
    if isinstance(got, (bytes, bytearray)):
      got = got.decode("utf-8", errors="ignore")
    if target_str == "":
      return got in (None, "")
    return got == target_str
  except Exception:
    return False


def _pending_path(path: str | None = None) -> str:
  return path or os.path.join(CONF_PATH, "pending_reboot_params.json")


def read_pending_reboot_params(path: str | None = None) -> dict[str, dict]:
  p = _pending_path(path)
  if not os.path.exists(p):
    return {}
  try:
    with open(p, encoding="utf-8") as f:
      data = json.load(f)
    if isinstance(data, dict):
      return {str(k): v for k, v in data.items() if isinstance(v, dict) and "value" in v}
  except Exception:
    pass
  return {}


_PENDING_PARAMS_THREAD_LOCK = threading.Lock()


@contextlib.contextmanager
def _pending_params_lock(path: str):
  """Serialize cross-process & cross-thread RMW on pending_reboot_params.json."""
  with _PENDING_PARAMS_THREAD_LOCK:
    lock_path = f"{path}.lock"
    fd = None
    try:
      parent = os.path.dirname(lock_path)
      if parent:
        os.makedirs(parent, exist_ok=True)
      fd = os.open(lock_path, os.O_CREAT | os.O_RDWR, 0o644)
      if fcntl is not None:
        fcntl.flock(fd, fcntl.LOCK_EX)
    except OSError:
      if fd is not None:
        try:
          os.close(fd)
        except OSError:
          pass
        fd = None
    try:
      yield
    finally:
      if fd is not None:
        try:
          if fcntl is not None:
            fcntl.flock(fd, fcntl.LOCK_UN)
        except OSError:
          pass
        try:
          os.close(fd)
        except OSError:
          pass


def queue_pending_reboot_param(key: str, value, spec_type: str = "string", path: str | None = None) -> dict[str, dict]:
  """Queue a requires_reboot Param update to be applied atomically at next manager_init()."""
  import time as _time
  p = _pending_path(path)
  st = str(spec_type).lower()
  if st == "bool":
    norm_val = bool(value)
  elif st == "int":
    norm_val = int(value)
  elif st == "float":
    norm_val = float(value)
  else:
    norm_val = str(value)
  with _pending_params_lock(p):
    cur = read_pending_reboot_params(p)
    cur[str(key)] = {
      "value": norm_val,
      "type": st,
      "queued_at": round(_time.time(), 3),
    }
    _atomic_write_json(p, cur)
    return cur


def cancel_pending_reboot_param(key: str, path: str | None = None) -> dict[str, dict]:
  p = _pending_path(path)
  with _pending_params_lock(p):
    cur = read_pending_reboot_params(p)
    if str(key) in cur:
      cur.pop(str(key), None)
      if cur:
        _atomic_write_json(p, cur)
      else:
        try:
          os.remove(p)
        except OSError:
          pass
    return cur


def apply_pending_reboot_params(params, path: str | None = None) -> dict[str, bool]:
  """Apply queued reboot Params on boot with read-back verification. Returns {key: ok}."""
  p = _pending_path(path)
  with _pending_params_lock(p):
    pending = read_pending_reboot_params(p)
    if not pending:
      return {}
    results: dict[str, bool] = {}
    remaining: dict[str, dict] = {}
    for key, entry in pending.items():
      st = str(entry.get("type") or "string").lower()
      ok = put_verified(params, key, entry.get("value"), is_bool=(st == "bool"), spec_type=st)
      results[key] = ok
      if not ok:
        remaining[key] = entry
    if remaining:
      _atomic_write_json(p, remaining)
    else:
      try:
        os.remove(p)
      except OSError:
        pass
    return results


if __name__ == "__main__":
  ntune_init()
