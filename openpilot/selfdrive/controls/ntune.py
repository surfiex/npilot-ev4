import json
import math
import os
import signal
import tempfile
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
    "title": "종방향 (SCC)",
    "subtitle": "EV4 적용 · 정차 거리, 차간거리 배율, 크루즈 버튼 단위, 커브 감속 및 가감속 반응",
  },
  {
    "id": GroupType.COMMON,
    "title": "공통·조향",
    "subtitle": "EV4 적용 · E2E 차선 중앙·카메라 보정, 콤마4 사운드·밝기, 각도제어 및 ATC·자동추월",
  },
  {
    "id": GroupType.TORQUE,
    "title": "토크 조향",
    "subtitle": "토크 제어 차량 전용 (EV4는 각도제어 차량)",
  },
]

NTUNE_SCHEMA: dict[str, list[dict]] = {
  GroupType.SCC: [
    {"key": "stopDistance", "label": "정차 거리", "min": 4.0, "max": 7.0, "default": 5.0, "step": 0.1, "unit": "m", "kind": "float",
     "desc": "전방 차량 정차 시 유지할 목표 거리"},
    {"key": "comportBrake", "label": "감속 부드러움", "min": 2.3, "max": 2.7, "default": 2.6, "step": 0.05, "unit": "m/s²", "kind": "float",
     "desc": "높을수록 여유롭게 감속, 낮을수록 단단하게 감속"},
    {"key": "accelTargetFactor", "label": "가속 반응 배율", "min": 0.7, "max": 1.5, "default": 1.0, "step": 0.02, "unit": "x", "kind": "float",
     "desc": "종방향 가속 목표 배율 (1.0 = 기본)"},
    {"key": "decelTargetFactor", "label": "감속 반응 배율", "min": 0.7, "max": 1.5, "default": 1.0, "step": 0.02, "unit": "x", "kind": "float",
     "desc": "종방향 감속 목표 배율 (1.0 = 기본)"},
    {"key": "longActuatorDelay", "label": "가감속 응답 지연", "min": 0.1, "max": 1.0, "default": 0.35, "step": 0.05, "unit": "s", "kind": "float",
     "desc": "차량 종방향 액추에이터 예측 지연 시간 (EV4 IEB·모터 기본 0.35s)"},
    {"key": "stoppingDecelRate", "label": "정차 감속률", "min": 0.2, "max": 1.5, "default": 0.8, "step": 0.05, "unit": "m/s³", "kind": "float",
     "desc": "정차 직전 브레이크 압력 증가 속도 (낮을수록 정차 울컥거림 감소)"},
    {"key": "followDistanceFactor", "label": "차간거리 배율", "min": 0.7, "max": 1.4, "default": 1.0, "step": 0.05, "unit": "x", "kind": "float",
     "desc": "현재 차간거리(1~4단) 시간 간격 배율 (1.0 = 기본, 높을수록 더 멀리 추종)"},
    {"key": "curveSpeedFactor", "label": "커브 감속 민감도", "min": 0.0, "max": 2.0, "default": 1.0, "step": 0.05, "unit": "x", "kind": "float",
     "desc": "0 = 커브 자동감속 OFF / 1.0 = 기본 / 높을수록 커브 진입 전 더 여유 있게 감속"},
    {"key": "curveMinSpeedKph", "label": "커브 감속 최저속도", "min": 20.0, "max": 80.0, "default": 35.0, "step": 5.0, "unit": "km/h", "kind": "float",
     "desc": "커브 자동감속 시 이 속도 아래로는 줄이지 않음"},
    {"key": "cruiseStepShort", "label": "크루즈 짧게 누름 단위", "min": 1.0, "max": 10.0, "default": 1.0, "step": 1.0, "unit": "km/h", "kind": "float",
     "desc": "크루즈 속도 +/− 버튼을 짧게 한 번 누를 때 증감되는 속도 단위 (1~10 km/h, 1단위 조절, 실시간 반영)"},
    {"key": "cruiseStepLong", "label": "크루즈 길게 누름 단위", "min": 1.0, "max": 10.0, "default": 10.0, "step": 1.0, "unit": "km/h", "kind": "float",
     "desc": "크루즈 속도 +/− 버튼을 길게 누를 때 증감되는 속도 단위 (1~10 km/h, 1단위 조절, 실시간 반영)"},
    {"key": "cruiseLongPressSec", "label": "크루즈 길게 누름 반응시간", "min": 0.20, "max": 0.70, "default": 0.35, "step": 0.05, "unit": "s", "kind": "float",
     "desc": "속도 버튼을 길게 누를 때 첫 반응까지의 시간 (기존 0.70초 → 기본 0.35초, 낮을수록 빠름)"},
    {"key": "stockAutoRegenPass", "label": "순정 오토회생제동 유지 (A안)", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool",
     "desc": "크루즈 OFF(조향만 ON) 시 순정 카메라 선행차 신호와 MainMode=0을 그대로 통과시켜 EV4 스마트 회생제동(AUTO)을 간섭 없이 유지합니다 (실시간 반영)"},
    {"key": "madDecelAssist", "label": "조향모드 회생감속 보조 (감속 전용)", "min": 0.0, "max": 1.0, "default": 0.0, "step": 1.0, "unit": "", "kind": "bool",
     "desc": "크루즈 OFF·조향 ON 상태에서 엑셀을 떼면 앞차·신호등·커브에 맞춰 가속 없이 부드러운 회생감속(최대 -2.2 m/s²)만 보조합니다. 페달 입력 시 즉시 해제 (실시간 반영)"},
    {"key": "madAutoEngage", "label": "D단 자동 조향 대기 (AutoEngage)", "min": 0.0, "max": 1.0, "default": 0.0, "step": 1.0, "unit": "", "kind": "bool",
     "desc": "ON: P/R에서 D단으로 변속 시 버튼 없이 조향만 자동 활성화 (주행 중 수동 해제하면 다음 변속 전까지 유지, 실시간 반영)"},
    {"key": "madAutoGasTok", "label": "엑셀 톡 크루즈 진입 (AutoGasTok)", "min": 0.0, "max": 1.0, "default": 0.0, "step": 1.0, "unit": "", "kind": "bool",
     "desc": "ON: 조향만 켜진 상태에서 시속 15 km/h 이상일 때 엑셀을 짧게(0.4초 이내) 톡 밟았다 떼면 현재 속도로 크루즈 진입 (실시간 반영)"},
    {"key": "ev4StockAdasisLimit", "label": "EV4 순정 내비(ADASIS) 2순위 백업", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool",
     "desc": "ON: 1순위 외부 내비(NDA·티맵·네이버지도) 미인식·무응답 시 2순위 EV4 순정 내비(ADASIS 0x364·0x093) 과속카메라·방지턱·구간단속으로 자동 전환합니다 (실시간 반영)"},
    {"key": "ev4AdasisCurveDecel", "label": "EV4 순정 지도(ADASIS) 램프·급커브 사전 감속", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool",
     "desc": "ON: 고속도로·IC/JC 램프 진입 시 차량 지도 곡률(0x094·0x098)을 읽어 비전보다 먼저 부드럽게 감속합니다 (실시간 반영)"},
    {"key": "ev4CameraTsrLimit", "label": "EV4 전방카메라 표지판(TSR) 3순위 백업", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool",
     "desc": "ON: 외부 내비·순정 지도에 없는 30 km/h 스쿨존·공사구간·신규 표지판을 전방 카메라(0x1FA·0x162)로 즉시 보완 표시합니다 (실시간 반영)"},
    {"key": "ev4SlipCurveGuard", "label": "EV4 4륜 슬립 감지 커브 보수 감속", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool",
     "desc": "ON: 4륜 전·후축 속도 편차(0x0A0) 또는 결빙/TCS 개입 감지 시 HUD 경고와 함께 커브 진입 목표 속도를 15% 보수적으로 낮춥니다 (실시간 반영)"},
    {"key": "openRoadCruiseBoost", "label": "고속·개방도로 E2E 속도제한 완화", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool",
     "desc": "ON: 시속 50 km/h 이상 직선·개방도로(앞차·커브·제동 의도 없음)에서 E2E 모델이 크루즈 설정속도 아래로 속도를 묶을 때 설정속도까지 부드럽게 가속합니다 (신호등·앞차·커브·카메라 감속은 그대로 유지, 실시간 반영)"},
    {"key": "citsTrafficLightStop", "label": "C-ITS 실시간 신호등 자동 감속·정지", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool",
     "desc": "ON: NDA/CarrotLink C-ITS 신호등(빨간불·좌회전·초록불 종료 임박)과 정지선 거리를 20Hz로 보간해 정지선 앞에서 부드럽게 자동 감속·정지합니다. 엑셀을 밟으면 즉시 통과하며 초록불 시 즉시 출발합니다 (고속도로 제외, 실시간 반영)"},
    {"key": "citsStopLineOffset", "label": "C-ITS 정지선 위치 보정", "min": -5.0, "max": 5.0, "default": 0.0, "step": 0.5, "unit": "m", "kind": "float",
     "desc": "C-ITS 정지선 정차 위치 미세 보정 (+값: 정지선보다 더 앞에서 여유 있게 정지 / -값: 정지선에 더 가깝게 정지, 기본 0.0m, 실시간 반영)"},
    {"key": "ev4MultiRadarCutin", "label": "EV4 멀티레이더 끼어들기(Cut-in) 조기 감속", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool",
     "desc": "ON: EV4 Bus 1 전방·코너 멀티레이더(0x3A5~0x3C4·0x235~0x248)로 옆 차로에서 내 차로로 파고드는 끼어들기 차량을 감지해 SCC 포착 0.5~1초 전 부드럽게 선제 감속합니다 (시속 30km/h↑·직선/완커브·다중 오탐 차단, 실시간 반영)"},
  ],
  GroupType.COMMON: [
    {"key": "useLiveSteerRatio", "label": "실시간 조향비 학습", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool",
     "desc": "ON: 주행 중 자동 학습 조향비 사용 / OFF: 아래 수동 조향비 사용"},
    {"key": "steerRatio", "label": "수동 조향비", "min": 10.0, "max": 20.0, "default": 14.1, "step": 0.1, "unit": "", "kind": "float",
     "desc": "실시간 조향비 학습 OFF 시 적용되는 조향비 (EV4 공식 제원 14.1)"},
    {"key": "pathFactor", "label": "경로 조향 강도", "min": 0.9, "max": 1.1, "default": 0.95, "step": 0.01, "unit": "x", "kind": "float",
     "desc": "목표 곡률 및 경로 추종 배율 (기본 0.95)"},
    {"key": "angleRateScale", "label": "EV4 조향 반응속도 배율", "min": 0.5, "max": 1.5, "default": 1.0, "step": 0.05, "unit": "x", "kind": "float",
     "desc": "낮을수록 저·중속 핸들 흔들림 억제(부드러움), 높을수록 급커브 반응 빠름"},
    {"key": "angleMinTorque", "label": "EV4 개입 최소 토크", "min": 0.0, "max": 80.0, "default": 30.0, "step": 5.0, "unit": "", "kind": "float",
     "desc": "운전자 핸들 개입 시 최소 유지 토크 (기본 30, 낮출수록 수동 개입이 가벼워짐)"},
    {"key": "angleMaxTorque", "label": "EV4 조향 최대 권한", "min": 150.0, "max": 250.0, "default": 250.0, "step": 5.0, "unit": "", "kind": "float",
     "desc": "곡선 주행 시 각도제어 최대 토크 권한 (기본 250, 안전 상한 250)"},
    {"key": "e2eLaneCenterGain", "label": "E2E 좌우 치우침 자동 보정 강도", "min": 0.0, "max": 1.5, "default": 1.0, "step": 0.1, "unit": "x", "kind": "float",
     "desc": "E2E 주행 중 차선 중앙을 벗어나거나 커브 연석에 가까워질 때 부드럽게 중앙으로 복귀시키는 보정 강도 (0.0 = OFF 순정 무보정 E2E / 1.0 = 표준 권장 / 1.2~1.5 = 강한 중앙 유지, 실시간 반영)"},
    {"key": "e2eStraightDeadzone", "label": "E2E 직진 좌우 허용폭", "min": 0.05, "max": 0.35, "default": 0.15, "step": 0.01, "unit": "m", "kind": "float",
     "desc": "직진 E2E 주행 시 목표 위치에서 이 거리(기본 0.15m = 15cm) 이상 좌우로 치우치면 중앙 쪽으로 부드럽게 보정을 시작합니다 (낮출수록 정중앙 고수 / 0.35m = 직진 순정 E2E 우선, 실시간 반영)"},
    {"key": "cameraYawTrimDeg", "label": "E2E 카메라 앵글(Yaw) 좌우 보정", "min": -0.8, "max": 0.8, "default": 0.0, "step": 0.05, "unit": "°", "kind": "float",
     "desc": "콤마4 장착 미세 각도 오차로 E2E가 한쪽으로 치우칠 때 카메라 앵글을 실시간 보정합니다 (-: 좌측 이동 / +: 우측 이동, 차선 없는 구간에도 적용 · 자동 캘리브레이션과 충돌 없음, 실시간 반영)"},
    {"key": "cameraOffset", "label": "E2E 차선 내 좌우 오프셋", "min": -0.25, "max": 0.25, "default": 0.0, "step": 0.01, "unit": "m", "kind": "float",
     "desc": "E2E 차선 중앙 보정이 목표로 삼는 차선 내 주행 위치를 좌(-)·우(+)로 미세 이동합니다 (예: +0.08m = 중앙보다 8cm 우측 주행 · 물리 차선/연석 안전 마진은 별도 유지, 실시간 반영)"},
    {"key": "latSuspendAngleDeg", "label": "급회전 수동개입 조향 일시정지 각도", "min": 0.0, "max": 175.0, "default": 0.0, "step": 5.0, "unit": "°", "kind": "float",
     "desc": "0 = OFF (176.7° 초과 시에는 EV4 MDPS 폴트 방지를 위해 자동 일시정지) / 설정 각도 이상 핸들을 1초 이상 돌리면 조향 일시정지 후 15° 이내 복귀 시 자동 재개 (실시간 반영)"},
    {"key": "ev4ClusterVisual", "label": "EV4 계기판 점선·모드 하이라이트", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool",
     "desc": "ON: EV4 계기판에 점선/실선 차선 구분과 E2E(초록)·차선(파랑)·수동개입(주황) 하이라이트 표시 (실시간 반영)"},
    {"key": "ev4FarBsdBlock", "label": "후측방 원거리(25~88m) 차선변경 차단", "min": 0.0, "max": 1.0, "default": 0.0, "step": 1.0, "unit": "", "kind": "bool",
     "desc": "OFF(권장): TURZX HUD 원거리 접근 경고만 표시하고 수동 깜빡이 차선변경은 허용 / ON: 후방 25~88m 신규 접근 차량 감지 시 차선변경 차단 (방금 추월해 멀어지는 차 제외)"},
    {"key": "autoLaneChange", "label": "깜빡이 자동 차선변경 (후측방 없을 때)", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool",
     "desc": "ON: 시속 30 km/h 이상에서 방향지시등을 켜고 후측방 경고가 없으면 핸들 토크 없이 자동 차선변경 (연속 2차로 방지·가드레일 차단·반대 조향 시 즉시 취소) / OFF: 기존처럼 핸들 토크 확인 후 변경 (실시간 반영)"},
    {"key": "autoLaneChangeDelay", "label": "자동 차선변경 지연시간", "min": 0.0, "max": 3.0, "default": 0.0, "step": 0.1, "unit": "s", "kind": "float",
     "desc": "방향지시등을 켠 뒤 자동 차선변경을 시작하기까지의 대기 시간 (0.0s = 즉시, 0.3~0.5s 설정 시 깜빡이 1~2회 점멸 후 진입, 실시간 반영)"},
    {"key": "ev4SolidLineBlock", "label": "자동 차선변경 실선 차단 (0x362·0x161)", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool",
     "desc": "ON: 자동 차선변경·추월 시 순정 카메라 실선·복선 내측실선·황색 중앙선(1.2초 홀드 + 0.3초 점선 확인)을 넘지 못하도록 차단합니다 (전측방·후측방 차량 충돌 차단은 별도로 항상 활성, 실시간 반영)"},
    {"key": "ev4BusLaneBlock", "label": "버스전용차로 자동 진입·추월 차단", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool",
     "desc": "ON(권장): EV4 카메라 파란색 버스전용차선(실선·점선 모두) 및 내비 버스전용차로 구간 감지 시 자동 추월과 자동 차선변경을 차단합니다 (운전자 직접 핸들 토크로만 수동 진입 가능, 실시간 반영)"},
    {"key": "ev4KoreaLawGuard", "label": "한국 도로교통법 차선변경 금지구간 차단", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool",
     "desc": "ON(권장): 터널·교량·지하차도·철길건널목·끼어들기금지·갓길·추월금지표지판(0x1FA)·스쿨존·교차로/신호정지선 45m 이내에서 자동 차선변경 및 추월을 차단합니다 (실시간 반영)"},
    {"key": "autoLaneChangeOneTouchHold", "label": "원터치 깜빡이 대기 연장 및 연속 2차로 예약", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool",
     "desc": "ON: 원터치(3회) 깜빡이로 변경 대기 중 사각지대·실선으로 막히면 SPAS2(0x16A)로 최대 5회(4초)까지 점멸을 연장하고, 차선 횡단 직후 레버를 한 번 더 치면 다음 차로를 연속 자동 예약합니다 (실시간 반영)"},
    {"key": "manualLowSpeedTurn", "label": "저속(<30 km/h) 수동 깜빡이 교차로 회전 보조", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool",
     "desc": "ON: 시속 30 km/h 미만 교차로에서 수동 깜빡이를 켜고 인접 차로가 없을 때 E2E 교차로 좌·우회전(turnLeft/Right)을 자동 보조합니다 (반대 조향 시 즉시 취소, 실시간 반영)"},
    {"key": "atcMode", "label": "내비 연동 자동 차선변경·IC 진출 (ATC)", "min": 0.0, "max": 3.0, "default": 2.0, "step": 1.0, "unit": "", "kind": "choice",
     "choices": [0.0, 1.0, 2.0, 3.0],
     "labels": ["OFF", "안내만", "고속도로 IC/분기 (권장)", "전체 (IC+교차로)"],
     "desc": "1순위 외부 내비(CarrotLink·NDA)·2순위 EV4 순정 내비(0x2A3) TBT 목적지 경로에 맞춰 IC/JC 분기 진출과 교차로 회전을 자동 수행합니다 (실선·후측방·터널 차단, 수동 개입 시 즉시 취소, 실시간 반영)"},
    {"key": "atcPreLaneChange", "label": "IC/분기 전 끝차로 자동 사전 이동", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool",
     "desc": "ON: 고속도로 IC/JC 분기 1~2 km 전부터 EV4 실차 차로(0x1EA)를 보고 출구 끝차로까지 한 차로씩 안전하게 사전 이동합니다 (앞선 분기 오진입 방지·실선/측방 차단, 실시간 반영)"},
    {"key": "ev4AutoBlinkerKick", "label": "EV4 ATC 자동 방향지시등 점등 (0x16A)", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool",
     "desc": "ON: ATC 자동 차선변경·IC 진출·자동 추월 시 차량 깜빡이(SPAS2 0x16A)를 팬더 무충돌 피기백으로 자동 점등하고 선점멸 후 진입합니다. 운전자 깜빡이 레버(0x3E3) 입력 시 즉시 해제됩니다 (실시간 반영)"},
    {"key": "autoOvertakeEnabled", "label": "자동 추월 (좌측 차선변경)", "min": 0.0, "max": 1.0, "default": 0.0, "step": 1.0, "unit": "", "kind": "bool",
     "desc": "ON: 설정된 최소 크루즈 속도 이상 주행 중 앞차로 인해 감속 비율 조건이 설정 시간 지속되면 좌측 차로(실선·후측방·원거리 고속차·1차로 여부 확인)가 비었을 때 자동 추월합니다 (실시간 반영)"},
    {"key": "autoOvertakeMinSpeed", "label": "자동 추월: 최소 크루즈 속도", "min": 40.0, "max": 110.0, "default": 60.0, "step": 5.0, "unit": "km/h", "kind": "float",
     "desc": "크루즈 설정 속도가 이 값 이상일 때만 자동 추월 조건을 평가합니다 (실시간 반영)"},
    {"key": "autoOvertakeSpeedDropPct", "label": "자동 추월: 감속 비율", "min": 5.0, "max": 30.0, "default": 10.0, "step": 1.0, "unit": "%", "kind": "float",
     "desc": "앞차로 인해 현재 속도가 크루즈 설정 속도보다 이 비율 이상 낮아지면 자동 추월 타이머를 누적합니다 (실시간 반영)"},
    {"key": "autoOvertakeMaxDropPct", "label": "자동 추월: 비활성화 감속 비율", "min": 0.0, "max": 70.0, "default": 30.0, "step": 5.0, "unit": "%", "kind": "float",
     "desc": "정체 등으로 현재 속도가 크루즈 설정 속도보다 이 비율 이상 낮아지면 자동 추월을 비활성화합니다 (0 = 사용안함, 실시간 반영)"},
    {"key": "autoOvertakeFastSpeedDiff", "label": "자동 추월: 선제 추월 속도차", "min": 0.0, "max": 50.0, "default": 20.0, "step": 1.0, "unit": "km/h", "kind": "float",
     "desc": "고속도로·자동차전용도로에서 전방 레이더 앞차(25~100m)가 크루즈 설정 속도보다 이 값 이상 느릴 때 1.5초 확인 및 좌측 비전·레이더 안전 확인 후 감속 전에 바로 추월합니다 (0 = 사용안함, 실시간 반영)"},
    {"key": "autoOvertakeSlowTime", "label": "자동 추월: 저속 지속 시간", "min": 3.0, "max": 30.0, "default": 10.0, "step": 1.0, "unit": "s", "kind": "float",
     "desc": "감속 비율 조건이 이 시간(초) 이상 연속 유지되고 좌측 차로가 비어 있으면 자동 추월을 시작합니다 (실시간 반영)"},
    {"key": "autoOvertakeCooldown", "label": "자동 추월: 재추월 대기 시간", "min": 10.0, "max": 120.0, "default": 30.0, "step": 5.0, "unit": "s", "kind": "float",
     "desc": "자동 추월 또는 복귀 완료 후 다음 자동 추월을 다시 허용하기까지의 대기 시간(초) (실시간 반영)"},
    {"key": "autoOvertakeReturnRight", "label": "자동 추월: 추월 후 우측 차로 복귀", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool",
     "desc": "ON: 추월 완료 후 앞차를 안전하게 지나 우측 차로가 비면(최소 5~8초 경과 + 2.5초 안전 확인) 1차로 정속 방지를 위해 우측 차로로 자동 복귀합니다 (실시간 반영)"},
    {"key": "autoOvertakeFarBsdGuard", "label": "자동 추월: 후측방 원거리 고속차 차단", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool",
     "desc": "ON(권장): 좌측 추월차로 후방 원거리(25~88m)에서 빠르게 접근하는 차량 감지 시 자동 추월을 보류합니다 (실시간 반영)"},
    {"key": "autoOvertakeMultiRadar", "label": "자동 추월: 멀티레이더 헛추월·근접 차단", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool",
     "desc": "ON(권장): EV4 Bus 1 멀티레이더로 좌·우 차로 전방(5~85m)의 느린 차를 미리 확인해 헛추월과 좌우 핑퐁 복귀를 방지하고, 근접·TTC 위험 차량 감지 시 진입·복귀를 차단합니다 (실시간 반영)"},
    {"key": "autoOvertakeBoostKph", "label": "자동 추월: 추월 중 일시 속도 부스트", "min": 0.0, "max": 20.0, "default": 10.0, "step": 1.0, "unit": "km/h", "kind": "float",
     "desc": "자동 추월로 좌측 차선 진입 후 앞차를 앞지를 때까지 크루즈 설정속도에 일시적으로 더하는 추월 가속 여유 속도 (0 = 부스트 끔 / 기본 +10 km/h · 단속카메라·구간단속·커브 시 자동 0 해제 및 통과 후 원복, 실시간 반영)"},
    {"key": "autoOvertakeProfile", "label": "자동 추월: 주행 성향 프로필 (FSD v3)", "min": 0.0, "max": 2.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "choice",
     "choices": [0.0, 1.0, 2.0],
     "labels": ["Chill (여유)", "Standard (표준 · 권장)", "Hurry (민첩)"],
     "desc": "FSD v3 Ultra 추월·복귀·갭 시킹 반응 템포 및 추월 가속 상한을 조절합니다 (4-Zone 충돌 쉴드·도로교통법·우측 복귀 BSD 무관용은 모든 성향에서 불변 · 우천 시 자동 Chill 강등, 실시간 반영)"},
    {"key": "autoOvertakeGapSeek", "label": "자동 추월·원터치 대기: 정밀 갭 시킹", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool",
     "desc": "ON(권장): 차선변경 대기 중 옆 차와 나란히 걸리면 부드러운 감속(-4~-8 km/h) 또는 고속도로 안전 가속(+4~+7 km/h)으로 열린 슬롯에 정렬합니다 (단속카메라·커브·근접 선행차 시 가속 즉시 0 해제, 실시간 반영)"},
    {"key": "autoKeepRightEnabled", "label": "고속도로 1차로 자동 양보 (Keep-Right)", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool",
     "desc": "ON(권장): 고속도로 1차로(70 km/h 이상) 주행 중 우측 2차로가 85m 이상 비어 있고 전·중·후 BSD가 완전히 클리어하거나 후방 고속차 접근 시 자동으로 우측 2차로에 양보합니다 (실시간 반영)"},
    {"key": "autoMergeYieldEnabled", "label": "고속도로 합류차 좌측 자동 양보", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool",
     "desc": "ON(권장): 고속도로 우측 끝차로 주행 중 우측 합류 차량 접근 감지 시 좌측 차로 4-Zone·법규가 100% 클리어하면 부드럽게 좌측으로 미리 양보합니다 (실시간 반영)"},
    {"key": "autoOvertakeReturnRetryMax", "label": "우측 복귀 BSD 차단 시 자동 재시도 횟수", "min": 0.0, "max": 3.0, "default": 2.0, "step": 1.0, "unit": "회", "kind": "float",
     "desc": "추월 후 우측 복귀 중 우측 앞·옆·뒤 BSD 감지 시 3초 백오프 후 자동 재시도할 최대 횟수 (0 = 1회 감지 즉시 운전자 인계 / 기본 2회 초과 시 주황 HUD 경고 + 한국어 음성으로 직접 복귀 지시, 실시간 반영)"},
    {"key": "fsdLcEntryAssist", "label": "차선변경 초반 머뭇거림 해소 보조", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool",
     "desc": "ON(권장): 50 km/h 이상 차선변경 진입 직후 E2E 반응이 머뭇거릴 때만 초저강도 곡률 보조(≤0.00035)를 주입하고 100Hz IMU 횡G(0.10~0.14G)로 승차감을 자동 제한합니다 (중단/토크 시 즉시 0 해제, 실시간 반영)"},
    {"key": "fsdAdjacentShyness", "label": "추월 통과 중 인접 대형차 미세 회피 편향", "min": 0.0, "max": 1.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "bool",
     "desc": "ON(권장): 추월 통과 중 우측 차량이 차선 경계에 바짝 붙어 있으면 차로 폭 안전 경계 내에서 좌측으로 0.15~0.25m 부드럽게 편향해 체감 안정감을 높입니다 (실시간 반영)"},
    {"key": "soundVolume", "label": "콤마4 사운드 볼륨", "min": 0.0, "max": 100.0, "default": 100.0, "step": 10.0, "unit": "%", "kind": "float",
     "desc": "0% = 완전 무음(모든 알림·경보음 끔) / 10~90% = 볼륨 조절 / 100% = 순정 기본(주변 소음 자동 조절, 실시간 반영)"},
    {"key": "soundMuteNonCriticalOnly", "label": "일반 안내음만 무음 (위험 경보 유지)", "min": 0.0, "max": 1.0, "default": 0.0, "step": 1.0, "unit": "", "kind": "bool",
     "desc": "ON: 크루즈 진입/해제·감속 알림 등 기본 일반 안내음은 끄고 핸들 잡기·즉시 제동 등 위험 경보만 울립니다 (ATC·추월·신호·방지턱 전용 안내음은 아래 설정으로 별도 제어 · 볼륨 0%일 때는 모든 소리 완전 무음, 실시간 반영)"},
    {"key": "navSoundMode", "label": "ATC·추월·신호·방지턱 전용 안내음", "min": 0.0, "max": 2.0, "default": 1.0, "step": 1.0, "unit": "", "kind": "choice",
     "choices": [0.0, 1.0, 2.0],
     "labels": ["끄기", "구분 차임음 (권장)", "한국어 음성"],
     "desc": "ATC 자동 차선변경·자동 추월·우측 복귀·C-ITS 적신호 감속·과속방지턱 접근 시 구분 차임음 또는 한국어 음성으로 안내합니다 (위험 경보 최우선 · 일반 안내음 무음과 독립 동작 · 볼륨 0% 시 완전 무음, 실시간 반영)"},
    {"key": "screenBrightness", "label": "콤마4 화면 밝기", "min": 0.0, "max": 100.0, "default": 0.0, "step": 5.0, "unit": "%", "kind": "float",
     "desc": "0% = 자동 밝기(순정 조도 센서) / 5~100% = 수동 밝기 즉시 고정 (5~25% 야간 구간은 백라이트 최저 + 소프트웨어 딤으로 깜빡임 없이 어둡게 유지, 실시간 반영)"},
    {"key": "screenOffOnroad", "label": "주행 중 콤마4 화면 자동 끄기", "min": 0.0, "max": 1.0, "default": 0.0, "step": 1.0, "unit": "", "kind": "bool",
     "desc": "ON: 주행 중 화면 터치가 없으면 5초 뒤 콤마4 화면 백라이트를 끕니다. 화면 터치 또는 위험 경보 시 즉시 켜집니다 (외장 HUD 사용 시 눈부심 방지, 실시간 반영)"},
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
    return self._checkValidGroup(GroupType.COMMON)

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


if __name__ == "__main__":
  ntune_init()
