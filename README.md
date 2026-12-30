<div align="center">

# npilot-ev4 (`hkg_mici`)

**Kia EV4 (HKG CAN-FD 각도조향) · comma four (`mici`) 전용 커스텀 openpilot 매뉴얼**

[![Base: openpilot 1.0.1](https://img.shields.io/badge/openpilot-1.0.1%20(AGNOS%2021)-0EA5E9?style=flat-square)](https://github.com/commaai/openpilot)
[![Target Car: Kia EV4](https://img.shields.io/badge/Target%20Car-Kia%20EV4%20(CAN--FD)-10B981?style=flat-square)](#1-적용-대상-및-지원-환경)
[![Branch: hkg_mici](https://img.shields.io/badge/Branch-hkg__mici-6366F1?style=flat-square)](https://github.com/surfiex/npilot-ev4/tree/hkg_mici)
[![EV4 CAN-FD Map](https://img.shields.io/badge/Docs-EV4%20CAN--FD%20데이터%20맵-8B5CF6?style=flat-square)](docs/EV4_CAN_MAP.md)
[![License: MIT](https://img.shields.io/badge/License-MIT-F59E0B?style=flat-square)](LICENSE)

<br>

<img src="docs/hud_previews/hud_1_overtake_dark.jpg" alt="TURZX 9.2인치 3D 외장 HUD - 고속도로 선제 추월 좌측" width="100%" />

<sub>실제 <code>turzx_hud.py</code> 1920×462 2× SSAA 렌더러 출력 화면 (고속도로 실차 다차로 · 선제 추월 좌측 · EV4 TPMS · BMS)</sub>

</div>

---

이 저장소는 순정 **openpilot 1.0.1 (AGNOS 21 · fastcapnp)** 기반 위에 **기아 EV4 실차 주행 데이터와 CAN-FD 신호 분석**을 바탕으로 조향·가감속 안정화, 순정/외부 내비 3중 통합, C-ITS 실시간 신호등 자동 정지, 내비 연동 자동 차선변경·IC 진출(ATC), TURZX 9.2" 3D 외장 HUD, 모바일 실시간 튜닝 웹(PWA)을 통합 구축한 전용 포크입니다.

---

## 📑 목차

1. [적용 대상 및 지원 환경](#1-적용-대상-및-지원-환경)
2. [핵심 개발 기능 매뉴얼](#2-핵심-개발-기능-매뉴얼)
   - [2.1 EV4 전용 주행 제어 (조향 · 가감속 · 안전)](#21-ev4-전용-주행-제어-조향--가감속--안전)
   - [2.2 내비게이션 3순위 통합 & C-ITS 실시간 신호등 자동 정지](#22-내비게이션-3순위-통합--c-its-실시간-신호등-자동-정지)
   - [2.3 목적지 연동 자동 차선변경 · IC 진출 (ATC) & 자동 깜빡이](#23-목적지-연동-자동-차선변경--ic-진출-atc--자동-깜빡이)
   - [2.4 TURZX 9.2" 3D 외장 USB HUD](#24-turzx-92-3d-외장-usb-hud)
   - [2.5 콤마 4 사운드 · 화면 밝기 제어 & 모바일 튜닝 웹 (PWA)](#25-콤마-4-사운드--화면-밝기-제어--모바일-튜닝-웹-pwa)
   - [2.6 시스템 안정화 (AGNOS · USB HUD)](#26-시스템-안정화-agnos--usb-hud)
3. [실시간 튜닝(nTune) 주요 항목 가이드](#3-실시간-튜닝ntune-주요-항목-가이드)
4. [설치 · 업데이트 · 접속 방법](#4-설치--업데이트--접속-방법)
5. [로그 · 주행 요약 · 실시간 진단 파일 위치](#5-로그--주행-요약--실시간-진단-파일-위치)
6. [커스텀 모듈 구조 및 테스트](#6-커스텀-모듈-구조-및-테스트)
7. [EV4 CAN-FD 전체 데이터 맵 (`docs/EV4_CAN_MAP.md`)](docs/EV4_CAN_MAP.md)
8. [안전 고지 및 라이선스](#7-안전-고지-및-라이선스)

---

## 1. 적용 대상 및 지원 환경

| 구분 | 지원 사양 | 비고 |
| :--- | :--- | :--- |
| **대상 차량** | **Kia EV4 (HKG CAN-FD, LFA 각도조향)** | 순정 HDA2 / SCC2 / ADASIS / A-CAN·E-CAN 기반 검증 |
| **디바이스** | **comma four (`mici`)** | 순정 openpilot `1.0` (`5df3948e3`) · AGNOS `20.8` 병합 완료 |
| **대표 브랜치** | `hkg_mici` (기본 브랜치) | 단일 유지보수 브랜치 |
| **외장 HUD** | **TURZX 9.2" V2 USB 디스플레이** (`0x1CBE:0x0092`, `1920×462`) | 8.8" (`0x0088`) · 12.3" (`0x0123`) 해상도 호환 |
| **연동 내비** | ① **nPilot NDA** (티맵·네이버지도) / **CarrotLink**<br>② **EV4 순정 내비 · CarPlay · Android Auto (CAN-FD)**<br>③ **전방카메라 표지판 인식(TSR)** | 1 → 2 → 3순위 자동 폴백 |
| **실시간 튜닝** | 모바일/PC 웹 UI (`http://<콤마4 IP>:8080`) · 콤마4 터치 메뉴 | 재부팅·재빌드 없이 실시간 반영 (PWA 앱 설치 지원) |
| **CAN-FD 레퍼런스** | [**Kia EV4 전체 CAN-FD 데이터 맵 보기 (`docs/EV4_CAN_MAP.md`)**](docs/EV4_CAN_MAP.md) | Bus 0/1/2 전체 TX·RX ID, ADASIS·TBT·레이더·93셀 BMS 일람 |

---

## 2. 핵심 개발 기능 매뉴얼

### 2.1 EV4 전용 주행 제어 (조향 · 가감속 · 안전)

* **EV4 각도조향 정밀 튜닝 (`176.7°` 실차 한계)**
  * EV4 MDPS 폴트 방지 상한(`176.7°`)을 반영해 저속·인터체인지 코너 조향 권한을 확보하고, 상한 초과 시 안전하게 자동 일시정지 후 복귀합니다.
  * 코너 진입 반응 지연을 줄이고 연석/벽 쪽으로 파고드는 현상(`wall-cutting`), 코너 중 조향 토크 드롭아웃(`aTq=0`), 수동 조향 개입 시 에러 발생, 차선변경 시 좌우 핑퐁을 개선했습니다.
  * **신형 E2E 기본 주행 + 차선 중앙·카메라 보정**: `UseLanelines=OFF` (E2E 인공지능 경로)를 기본값으로 하며, `e2eLaneCenterGain`(좌우 치우침 자동 보정 강도), `e2eStraightDeadzone`(직진 허용폭, 기본 `0.15 m`), `cameraYawTrimDeg`(카메라 앵글 `0.05°` 단위 실시간 보정), `cameraOffset`(차선 내 좌우 오프셋, 물리 차선/연석 안전 마진 분리 유지)으로 직진 중앙 유지와 커브 인코스 방어를 모두 실시간 미세 조정할 수 있습니다.
* **종방향(가감속) 승차감 및 출발 응답 개선**
  * 크루즈·MAD 주행 중 발생하던 악셀 ON/OFF 울컥거림 3종을 제거하고, 정차 후 선행차 출발 시 뒤늦게 반응하던 지연 현상을 개선했습니다.
  * 레이더 급제동 폴백 거리에 `nTune`의 `stopDistance`를 반영해 정차 감각을 일관되게 유지합니다.
  * 크루즈 OFF(조향만 활성) 상태에서 EV4 순정 **스마트 회생제동(AUTO)** 이 간섭 없이 동작하도록 순정 선행차 신호와 `MainMode=0` 패스스루를 지원합니다.
* **EV4 차량 특화 안전·편의 기능**
  * **시동 OFF · 충전 중 유령 온로드 차단**: EV4 주차·충전 중 오인식 온로드 진입을 막아 불필요한 배터리 소모와 로그 오염을 방지합니다.
  * **4륜 슬립 감지 커브 보수 감속 (`0x0A0`·`0x060`·`0x1FA`)**: 전·후륜 속도 편차(노면 슬립/결빙) 감지 시 커브 감속을 자동으로 보수화합니다.
  * **EV4 계기판 차선/모드 시각화 (`ev4ClusterVisual`)**: 순정 계기판에 점선/실선 구분 및 E2E(초록)·차선(파랑)·수동개입(주황) 상태를 표시합니다.

---

### 2.2 내비게이션 3순위 통합 & C-ITS 실시간 신호등 자동 정지

내비게이션 제한속도·카메라·방지턱·구간단속·TBT 경로는 **1 → 2 → 3순위 자동 우선순위**로 동작합니다.

| 우선순위 | 소스 | 수신 방식 / CAN ID | 지원 정보 |
| :---: | :--- | :--- | :--- |
| **1순위** | **nPilot NDA** / **CarrotLink** | UDP 동시 수신<br>• NDA: `2899` / `3843`<br>• CarrotLink: `7705` / `7706` | 티맵·네이버지도 과속/후방/구간단속, 방지턱, TBT 턴(회전교차로 1~12시 포함), 도로명, C-ITS 신호등 |
| **2순위** | **EV4 순정 내비 / CarPlay·AA** | CAN-FD (`ev4_adas_navi.py`)<br>• Bus 0: `0x2A3`, `0x363`, `0x364`, `0x093`, `0x094`, `0x098`, `0x099`, `0x09A`, `0x206`<br>• Bus 1: `0x380` (24B)<br>• Bus 2: `0x1EA`, `0x161`, `0x162`, `0x1BA`, `0x1E5` | TBT 회전·분기·회전교차로, **실차 차로 위치 (`0x1EA`)**, 구간단속 평균속도·여유시간 계산 및 조기 이탈 해제, 30 km/h 스쿨존, 터널/톨게이트/램프 사전 감속, 차량 GPS (`0x206`) |
| **3순위** | **전방카메라 TSR** | Bus 0 `0x1FA` · Bus 2 `0x162` | 외부·순정 내비 미수신 시 전방 카메라 표지판 제한속도 및 보조표지(어린이보호·가변 등) 백업 |

* **C-ITS 실시간 신호등 자동 감속 · 정지 (`cits_traffic_light.py`)**
  * 실시간 신호 상태(적/황/녹·좌회전)와 교차로 정지선 거리(최대 `180 m`)를 수신해 부드럽게 감속·정지합니다.
  * 실제 컴파일된 ACADOS MPC 솔버 기준으로 정지선 기본 마진 **`3.0 m`** 를 보정했으며(40/50/65 km/h 주행 시 정지선 앞 `+1.25 ~ +1.49 m` 정지), 2프레임(`0.10s`) 디바운스와 딜레마존 급제동 방지(`> 3.2 m/s²` 요구 시 통과) 로직을 포함합니다.
  * `nTune`의 `citsStopLineOffset` (`-5.0 ~ +5.0 m`)으로 운전자 취향에 맞게 정지 위치를 미세 조정할 수 있습니다.

---

### 2.3 목적지 연동 자동 차선변경 · IC 진출 (ATC) & 자동 깜빡이

내비게이션 목적지 경로(TBT)에 맞춰 **사전 차로 이동 → 자동 깜빡이 점등 → 차선변경/IC 진출 → 특수구간 감속**까지 일관되게 보조합니다 (`atc_controller.py`).

* **4단계 ATC 동작 모드 (`atcMode`)**
  * `0 (OFF)`: 비활성
  * `1 (안내만)`: HUD 경로·배지 안내만 표시 (자동 조향/깜빡이 미실행)
  * `2 (고속도로 IC/분기)` *(기본값)*: 고속도로·자동차전용도로 IC/JC 분기 사전 차로 이동 및 진출 자동 수행
  * `3 (전체)`: 고속도로 + 시내 교차로 좌/우회전·회전교차로·유턴·톨게이트까지 확장 보조
* **고속도로 IC/JC 끝차로 자동 사전 이동 (`atcPreLaneChange`)**
  * 분기 `1 ~ 2 km` 전부터 EV4 실차 차로 위치(`0x1EA`)를 확인해 출구 쪽 끝차로까지 한 차로씩 안전하게 사전 이동합니다.
* **SPAS2 (`0x16A`) 팬더 무충돌 자동 방향지시등 (`ev4AutoBlinkerKick`)**
  * 차선변경·IC 진출 시 차량 자체 깜빡이를 피기백으로 자동 점등하고 **1초 선점멸** 후 진입합니다.
  * 자차 깜빡이 에코와 운전자 물리 레버(`0x3E3`) 입력을 분리 판별해, 운전자가 깜빡이나 핸들에 개입하면 즉시 ATC를 취소하고 제어권을 넘깁니다.
* **다중 안전 차단 가드**
  * 순정 실선 차선(`0x161` 황색/백색 실선), 후측방 레이더(BSD), 전측방 코너 레이더(`0x1EA` LF/RF), 터널 구간에서는 자동 차선변경을 자동 차단합니다.
* **특수구간(회전교차로 · 유턴 · 톨게이트) 대응**
  * **회전교차로 12시계 전 방향(1시~12시, 4지·5지/6지 대각·6시 회차)**: Carrot/TMAP 코드 `131~142`와 순정/CarPlay `(우)/(직)/(좌)/회차`를 모두 해석해 진입 감속 및 탈출 우측 깜빡이를 보조합니다.
  * **유턴 · 톨게이트**: 유턴 포켓 사전 감속 및 하이패스 톨게이트 진입 감속·시각화를 연동합니다.
* **자동 추월 · 선제 추월 · 추월 후 우측 복귀 (`Auto Overtake`)**
  * **일반 자동 추월**: 크루즈 설정 속도 이상(`autoOvertakeMinSpeed`, 기본 `60 km/h`) 주행 중 앞차로 인해 설정 비율(`10%`) 이상 감속이 설정 시간(`10초`) 지속되면 좌측 차로 안전 확인 후 SPAS2(`0x16A`) 깜빡이를 켜고 자동 추월합니다. 정체(`30%` 이상 감속) 시에는 자동 비활성화됩니다.
  * **고속도로 선제 추월 (`autoOvertakeFastSpeedDiff`)**: 고속도로·자동차전용도로에서 전방 레이더 앞차(`25~100 m`)가 크루즈 설정 속도보다 설정 속도차(기본 `20 km/h`) 이상 느릴 때 `1.5초` 확인 후 감속 전에 바로 추월합니다.
  * **추월 후 우측 차로 자동 복귀 (`autoOvertakeReturnRight`)**: 1차로 정속주행 방지를 위해 추월 완료 후 앞차를 안전하게 지나 우측 차로가 비면(최소 `5~8초` 경과 + `2.5초` 연속 안전 확인) 우측 차로로 자동 복귀합니다.
  * **EV4 다중 안전 가드**: 이미 1차로(`0x1EA`)·좌측 실선(`0x161`)·후측방 원거리 고속 접근차(`25~88 m`)·전/후측방 근접 차량·급커브·터널·스쿨존·4륜 슬립·C-ITS 적신호·전방 `1.2 km` 이내 내비 TBT(IC/분기 우선) 시 자동 차단되며, 운전자 깜빡이/핸들 개입 시 즉시 취소됩니다. (`atcMode=OFF`에서도 독립 동작)

---

### 2.4 TURZX 9.2" 3D 외장 USB HUD (자체 개발 클러스터)

콤마 4 USB 포트에 **TURZX 9.2" V2 와이드 디스플레이(`1920×462`, `0x1CBE:0x0092`)**를 직결해, 콤마 4 내부에서 직접 2× 슈퍼샘플링(2× SSAA Retina) 3D 클러스터 화면을 렌더링·전송하는 전용 외장 HUD 시스템([turzx_hud.py](openpilot/selfdrive/controls/neokii/turzx_hud.py) · [turzx_usb.py](openpilot/selfdrive/controls/neokii/turzx_usb.py))을 처음부터 직접 개발했습니다.

#### 핵심 구현 내용
* **전용 USB 드라이버 & 콤마 4 충돌 방지 (`turzx_usb.py`)**: TURZX DES-CBC 암호화 커맨드 패킷·ACK 페이싱 전용 송신 스레드(렌더링과 USB 전송 파이프라인 중첩), 밝기/화면 180° 회전/절전 제어, 외장 USB HUD 연결 시 콤마 4 eGPU(Chestnut) 오인식 아이콘·오류 차단
* **2× SSAA 3D 주행 스테이지 (Page 1)**:
  * **실차 다차로(1~8차로) 위치 & 부드러운 차선변경**: EV4 `0x1EA` + ADASIS + `modelV2` 융합으로 실제 내 차로(1~8차로)와 중앙분리대/가드레일을 입체 표시하고, 자동 차선변경·자동 추월 시 목표 차로 글로우 카펫 + 3D 유도 리본 + EV4 리어 LED 깜빡이 + 하단 차로 도크(`2→1차로`)를 실시간 표시합니다.
  * **특수 도로 3D 지형 & 입체 화살촉**: **회전교차로 전 방향(1시~12시, 4지·5지/6지 대각·6시 회차)** 동적 도로/출구 리본·TBT 아이콘, **3D 유턴**(중앙선 개방 + 점선 유턴 구역 + 입체 화살촉), **3D NATM 곡선 터널**(아치 리브·LED 천장등·타일 벽면·비상구 표지), **고속도로 IC/JC 핑크 분기 리본 + 3D 표지판**, **3D 과속방지턱·구간단속 게이트·하이패스 톨게이트**를 모두 3D로 렌더링합니다.
  * **조명·깊이감 & 자동 테마**: 가우시안 블러 볼류메트릭 LED 헤드라이트(코너 조향 연동), EV4/선행차 접지 그림자(AO), 지평선 대기 글로우, EV4 야간 점등(`0x2BA`)·터널 진입 연동 다크/화이트 자동 테마를 지원합니다.
* **콤마 4 무손실 CPU 최적화 & 발열 보호**:
  * 단일 패스 2× RGB 3D 캔버스 + **좌/우 고정 영역(55%) 분할 세로 회전 캐싱(비트 단위 완전 일치)** + 도로 데크/터널 바닥/배너/게이지/ATC 배지 스프라이트 캐싱 + 웹 미리보기 온디맨드 인코딩
  * 자동(`fps=0`) 모드 **15 FPS 상한** + 단계적 조기 발열 보호(**`68°C → 12 FPS` · `75°C → 8 FPS` · `82°C → 5 FPS`**)
  * **콤마 4 실측 (오프로드 리틀 코어 1.76GHz 기준)**: 회전교차로 `39~41 ms`, 고속도로 `49.8 ms`, 유턴 `50.9 ms`, 터널 `56.3 ms`, 세로 회전+JPEG `25.1 ms` *(실주행 빅코어 2.8GHz 활성 시 1프레임 전체 약 `40~50 ms`)*

#### 실제 외장 HUD 렌더링 갤러리 (`1920×462` 실출력)

| 장면 | 실제 HUD 출력 화면 |
| :--- | :--- |
| **고속도로 선제 추월 (다크)**<br>실차 2/3차로 · 선행차 레이더(`52m · 74`) · 좌측 3D 추월 리본 · `2→1차로` 도크 · 리어 깜빡이 | <img src="docs/hud_previews/hud_1_overtake_dark.jpg" alt="고속도로 선제 추월 다크" width="760" /> |
| **고속도로 IC 우측 진출 (다크)**<br>ccNC 핑크 3D 분기 리본 · 3D 고속도로 표지판(`판교IC ↗`) · ATC 자동 진출 | <img src="docs/hud_previews/hud_6_ic_fork_dark.jpg" alt="고속도로 IC 우측 진출" width="760" /> |
| **5지 회전교차로 2시 대각 출구 (다크)**<br>12방향 동적 5지 대각 도로 · 3D 입체 화살촉 · 2시 TBT 아이콘 · 볼류메트릭 LED | <img src="docs/hud_previews/hud_2_roundabout_5way_dark.jpg" alt="5지 회전교차로 2시 대각 출구" width="760" /> |
| **회전교차로 9시 좌측 출구 (화이트 주간)**<br>주간 화이트 테마 · C1 곡선 교차로 · 9시 반시계 3D 화살촉 · ATC 9시 감속 | <img src="docs/hud_previews/hud_3_roundabout_9h_light.jpg" alt="회전교차로 9시 좌측 출구 화이트" width="760" /> |
| **3D 유턴 (다크)**<br>2방향 도로 · 이중 황색 중앙선 개방 & 점선 유턴 구역 · 입체 화살촉 · 좌측 깜빡이 | <img src="docs/hud_previews/hud_4_uturn_3d_dark.jpg" alt="3D 유턴 다크" width="760" /> |
| **3D NATM 곡선 터널 (다크)**<br>곡선 터널 아치 리브 · 천장 LED 레일 · 비상구 표지 · 터널 자동 다크모드 | <img src="docs/hud_previews/hud_5_tunnel_3d_dark.jpg" alt="3D NATM 곡선 터널" width="760" /> |
| **Page 2 · 조향(횡방향) 실시간 튜닝**<br>목표/실제 조향각 · 운전자 개입 토크 임계선 · 10초 추종 파형 · 추종률/진동/편향 | <img src="docs/hud_previews/hud_7_page2_steer.jpg" alt="Page 2 조향 튜닝 파형" width="760" /> |
| **Page 5 · EV4 고전압 배터리 BMS**<br>SOC/DTE · 팩 전압/전류/전비 · 30초 실시간 kW 파형 · 93셀 전압 밸런스(`mV`) | <img src="docs/hud_previews/hud_8_page5_ev4_bms.jpg" alt="Page 5 EV4 고전압 배터리 BMS" width="760" /> |

#### 지원 페이지 전체 구성 (6개 주행 페이지 + 자동 주차 요약)

| 페이지 | 이름 | 주요 표시 내용 |
| :---: | :--- | :--- |
| **Page 1** | **실시간 3D 주행 HUD** *(기본)* | 3존(좌 속도·카메라·구간단속 / 중앙 3D 도로 / 우 TPMS·배터리·제어상태) 클러스터 |
| **Page 2** | **조향(Lateral) 튜닝 & 파형** | 목표/실제 조향각, 드라이버 토크, 10초 실시간 파형 및 조향 파라미터 |
| **Page 3** | **가감속(Long/SCC) 튜닝 & 파형** | 목표/실제 가속도, 선행차 상대속도·거리, 10초 실시간 파형 및 SCC 파라미터 |
| **Page 4** | **실시간 주행 리포트 & 진단** | 현재 주행의 조향 안정성, 핑퐁 지수, 크루즈 비율, 이벤트 통계 요약 |
| **Page 5** | **EV4 고전압 배터리 BMS** | SOC, 주행가능거리(DTE), 실시간 입출력(kW) 30초 그래프, 93셀 전압 편차·온도 |
| **Page 6** | **EV4 93셀 전압 매트릭스** | 93개 개별 배터리 셀 전압 매트릭스 및 4모듈 뱅크별 상세 진단 |
| **자동** | **주차 요약 화면** | 주행 종료(P단/시동 OFF) 시 30초간 이번 주행 요약 표시 후 자동 화면 절전 |

---

### 2.5 콤마 4 사운드 · 화면 밝기 제어 & 모바일 튜닝 웹 (PWA)

* **콤마 4 사운드 · 화면 제어** (콤마4 본체 `nPilot` 설정 메뉴 & 모바일 웹 양방향 실시간 동기화)
  * **사운드 볼륨 (`soundVolume`)**: `0% ~ 100%` (0% 시 위험 경보 포함 완전 무음, 10~90%는 순정 주변소음 자동 볼륨에 실시간 배율 적용)
  * **일반 안내음만 무음 (`soundMuteNonCriticalOnly`)**: 크루즈 ON/OFF·감속 알림 등 일반음만 끄고 핸들 잡기 등 위험 경보만 유지
  * **화면 밝기 (`screenBrightness`)**: `0% (자동)` 또는 `5% ~ 100%` 수동 즉시 반영 (`5~25%` 야간 구간은 백라이트 최저 + 소프트웨어 딤으로 깜빡임 최소화)
  * **주행 중 화면 자동 끄기 (`screenOffOnroad`)**: 외장 HUD 사용 시 주행 중 5초 무터치 후 콤마4 화면 백라이트를 완전 OFF (화면 터치 또는 위험 경보 시 즉시 점등)
* **모바일 실시간 튜닝 웹 (`ntune_web.py`, 포트 `8080`)**
  * 스마트폰/PC 브라우저에서 **`http://<콤마4 IP>:8080`** 으로 접속 (PWA 지원 — 홈 화면에 앱처럼 추가 가능)
  * **제공 기능**: SCC/공통·조향 파라미터 실시간 조절(재부팅 불필요), TURZX HUD 페이지·밝기·테마·FPS 변경 및 실시간 미리보기, NDA·CarrotLink·EV4 순정내비·배터리 상태 진단, 주행 요약 리포트 열람·JSON 다운로드, Git 원클릭 업데이트

---

### 2.6 시스템 안정화 (AGNOS · USB HUD)

* **AGNOS 업데이트 `/data/tmp` 권한 자동 복구**: 부팅 시 `/data/tmp` 소유자·권한을 자동 복구해 AGNOS 업데이트 중 `failed to open '/data/tmp/agnos-apps.../agnos-apps.bin' for writing` 오류가 재발하지 않도록 방지합니다.
* **USB HUD 연결 시 eGPU(Chestnut) 오인식 차단**: TURZX 외장 USB HUD를 연결해도 콤마4 UI에 잘못된 eGPU 아이콘이나 오류가 표시되지 않도록 필터링했습니다.

---

## 3. 실시간 튜닝(nTune) 주요 항목 가이드

모든 항목은 모바일 웹(`http://<콤마4 IP>:8080`) 또는 `/data/ntune/*.json`에서 **주행 중에도 재부팅 없이 즉시 반영**됩니다.

### 공통 · 조향 · ATC · 사운드/화면 (`/data/ntune/common.json`)

| 파라미터 키 | 설명 | 기본값 | 범위 / 옵션 |
| :--- | :--- | :---: | :--- |
| `e2eLaneCenterGain` | E2E 좌우 치우침 자동 보정 강도 (`0.0`=순정 무보정 E2E) | `1.0x` | `0.0x ~ 1.5x` (`0.1` 단위) |
| `e2eStraightDeadzone` | E2E 직진 좌우 허용폭 (초과 시 부드럽게 중앙 복귀) | `0.15 m` | `0.05 ~ 0.35 m` (`0.01 m` 단위) |
| `cameraYawTrimDeg` | E2E 카메라 앵글(Yaw) 좌우 보정 (`-` 좌 / `+` 우) | `0.00°` | `-0.80° ~ +0.80°` (`0.05°` 단위) |
| `cameraOffset` | E2E 차선 내 좌우 오프셋 (`-` 좌 / `+` 우, 안전 마진 별도) | `0.00 m` | `-0.25 ~ +0.25 m` (`0.01 m` 단위) |
| `atcMode` | 내비 연동 자동 차선변경·IC 진출 (ATC) | `2` (고속도로) | `0` OFF / `1` 안내 / `2` 고속도로 / `3` 전체 |
| `atcPreLaneChange` | IC/분기 1~2 km 전 끝차로 자동 사전 이동 | `ON (1)` | `OFF` / `ON` |
| `ev4AutoBlinkerKick` | ATC · 자동 추월 SPAS2 (`0x16A`) 자동 방향지시등 점등 | `ON (1)` | `OFF` / `ON` |
| `autoOvertakeEnabled` | 자동 추월 (좌측 차선변경) | `OFF (0)` | `OFF` / `ON` *(웹에서 즉시 켜기)* |
| `autoOvertakeMinSpeed` | 자동 추월: 최소 크루즈 속도 | `60 km/h` | `40 ~ 110 km/h` |
| `autoOvertakeSpeedDropPct` / `MaxDropPct` | 자동 추월: 감속 비율 / 정체 비활성화 비율 | `10%` / `30%` | `5~30%` / `0~70%` (`0`=사용안함) |
| `autoOvertakeFastSpeedDiff` | 자동 추월: 고속도로 선제 추월 속도차 (`25~100 m`) | `20 km/h` | `0 ~ 50 km/h` (`0`=사용안함) |
| `autoOvertakeSlowTime` / `Cooldown` | 자동 추월: 저속 지속 시간 / 재추월 대기 시간 | `10초` / `30초` | `3~30초` / `10~120초` |
| `autoOvertakeReturnRight` | 자동 추월: 추월 후 우측 차로 자동 복귀 | `ON (1)` | `OFF` / `ON` |
| `autoOvertakeFarBsdGuard` | 자동 추월: 후측방 원거리(`25~88 m`) 고속차 차단 | `ON (1)` | `OFF` / `ON` *(권장)* |
| `ev4SolidLineBlock` | 자동 차선변경 실선(`0x161`)·전측방(`0x1EA`) 차단 | `ON (1)` | `OFF` / `ON` |
| `ev4FarBsdBlock` | 후측방 원거리(`25~88 m`) 차선변경 차단 | `OFF (0)` | `OFF` / `ON` |
| `ev4ClusterVisual` | EV4 계기판 점선/실선·주행모드 하이라이트 | `ON (1)` | `OFF` / `ON` |
| `angleRateScale` | EV4 각도조향 반응속도 배율 | `1.0x` | `0.5x ~ 1.5x` |
| `angleMinTorque` / `angleMaxTorque` | EV4 조향 최소 개입 / 최대 권한 | `30` / `250` | `0~80` / `150~250` |
| `soundVolume` | 콤마4 사운드 볼륨 (`0%` = 완전 무음) | `100%` | `0% ~ 100%` |
| `soundMuteNonCriticalOnly` | 일반 안내음만 무음 (위험 경보 유지) | `OFF (0)` | `OFF` / `ON` |
| `screenBrightness` | 콤마4 화면 밝기 (`0%` = 자동) | `0%` (자동) | `0%` / `5% ~ 100%` |
| `screenOffOnroad` | 주행 중 5초 무터치 시 콤마4 화면 끄기 | `OFF (0)` | `OFF` / `ON` |

### 종방향 · 내비 · C-ITS (`/data/ntune/scc_v3.json`)

| 파라미터 키 | 설명 | 기본값 | 비고 |
| :--- | :--- | :---: | :--- |
| `ev4StockAdasisLimit` | EV4 순정 내비(ADASIS) 2순위 백업 | `ON (1)` | 1순위 외부 내비 미수신 시 자동 전환 |
| `ev4AdasisCurveDecel` | EV4 순정 지도 램프·급커브 사전 감속 | `ON (1)` | `0x364`/`0x09A` 기반 |
| `ev4CameraTsrLimit` | EV4 전방카메라 표지판(TSR) 3순위 백업 | `ON (1)` | 스쿨존·보조표지 인식 포함 |
| `ev4SlipCurveGuard` | 4륜 슬립 감지 커브 보수 감속 | `ON (1)` | `0x0A0`·`0x060`·`0x1FA` 기반 |
| `citsTrafficLightStop` | C-ITS 실시간 신호등 자동 감속·정지 | `ON (1)` | 최대 `180 m` 감속, 딜레마존 회피 |
| `citsStopLineOffset` | C-ITS 정지선 정차 위치 보정 | `0.0 m` | `-5.0 ~ +5.0 m` (기본 마진 `3.0 m` 기준) |

---

## 4. 설치 · 업데이트 · 접속 방법

### 4.1 최초 설치 (comma four SSH)

```bash
cd /data
git clone --recurse-submodules -b hkg_mici https://github.com/surfiex/npilot-ev4.git openpilot
sudo reboot
```

### 4.2 최신 버전 업데이트

* **방법 1 (권장 — SSH)**:
  ```bash
  cd /data/openpilot
  git pull --ff-only origin hkg_mici
  ```
  *(Python 제어·HUD 코드는 다음 시동/재부팅 시 자동 반영되며, C/C++·Panda·msgq 변경이 포함된 경우 `scons` 빌드 후 재부팅됩니다.)*
* **방법 2 (모바일 웹)**: `http://<콤마4 IP>:8080` 접속 → 상단 **업데이트** 탭에서 원클릭 Git Pull 실행

### 4.3 모바일 튜닝 웹 & 외장 HUD 사용

1. 스마트폰을 콤마 4와 같은 Wi-Fi 또는 핫스팟에 연결합니다.
2. 브라우저에서 **`http://<콤마4 IP>:8080`** 을 엽니다. (iOS Safari `공유 → 홈 화면에 추가` / Android Chrome `앱 설치`로 PWA 앱처럼 사용 가능)
3. TURZX 9.2" 외장 HUD는 콤마 4 USB 포트에 연결 후 웹 **HUD 탭**에서 활성(`enabled: true`) 및 원하는 페이지·테마·밝기를 선택하면 자동 인식됩니다.

---

## 5. 로그 · 주행 요약 · 실시간 진단 파일 위치

문제 분석이나 주행 데이터 점검 시 콤마 4 내부의 아래 파일들을 확인하면 됩니다.

| 종류 | 경로 (comma four 내부) | 용도 |
| :--- | :--- | :--- |
| **에러 / 크래시 로그** | `/data/media/0/npilot_errors/error_YYYYMMDD.log` | `ERROR`/`CRITICAL` 로그 및 파이썬 트레이스백 (일별, 최대 5 MB) |
| **차량 · 제어 진단 로그** | `/data/media/0/npilot_errors/car_diag_YYYYMMDD.log` | 차량 CAN·제어·온로드 진단 기록 (일별, 최대 2 MB) |
| **C-ITS 신호등 진단 로그** | `/data/media/0/npilot_errors/cits_diag_YYYYMMDD.jsonl` | 실시간 신호 수신·정지선 제어 판단 기록 (JSONL, 최대 2 MB) |
| **주행 요약 리포트** | `/data/ntune/drive_summaries/drive_YYYYMMDD_HHMMSS.json` | 주행별 조향·가감속·C-ITS·ATC 통계 요약 (웹 리포트 연동) |
| **튜닝 / HUD 설정** | `/data/ntune/common.json`, `scc_v3.json`, `hud_turzx.json` | 실시간 튜닝 및 외장 HUD 영구 설정 |
| **실시간 공유메모리 (SHM)** | `/dev/shm/ev4_adas_navi.json`<br>`/dev/shm/navi_nda_status.json`<br>`/dev/shm/cits_stop_status.json`<br>`/dev/shm/ev4_atc_status.json`<br>`/dev/shm/ev4_battery.json` | 순정내비/레이더, 외부내비 원문, C-ITS 상태, ATC 상태, EV4 BMS 실시간 스냅샷 |
| **순정 주행 원본 로그** | `/data/media/0/realdata/` | openpilot 기본 `rlog` / `qlog` / 카메라 영상 |

---

## 6. 커스텀 모듈 구조 및 테스트

### 주요 커스텀 파일 (`openpilot/selfdrive/controls/neokii/`)

| 파일 | 역할 |
| :--- | :--- |
| `ev4_adas_navi.py` | EV4 CAN-FD 순정내비(ADASIS)·TBT(`0x2A3`)·차로위치(`0x1EA`)·TSR(`0x380`/`0x162`)·실선(`0x161`)·전/후측방 레이더·차량 GPS(`0x206`) 디코더 |
| `navi_controller.py` | 1순위 외부 내비(NDA `2899/3843` · CarrotLink `7705/7706`) · 2순위 순정내비 · 3순위 TSR 통합 및 12시계 회전교차로 매핑 |
| `cits_traffic_light.py` | C-ITS 실시간 신호등·정지선 거리 연동 MPC 감속/정지 제어 및 진단 로깅 |
| `atc_controller.py` | 목적지 연동 자동 차선변경·IC 사전 끝차로 이동·특수구간 보조·SPAS2(`0x16A`) 자동 깜빡이 및 에코 분리 |
| `turzx_hud.py` / `turzx_usb.py` | TURZX 9.2" 3D 외장 HUD 2× SSAA 렌더러, 분할 세로 회전, 6개 페이지 + 주차 요약, USB 프로토콜·발열 페이싱 |
| `ev4_battery.py` | EV4 고전압 배터리 BMS · 93셀 전압/온도 · 주행 kW 모니터 |
| `drive_summary.py` | 주행 종료 요약 리포트 수집·저장·통계 엔진 |
| `ntune_web.py` | 모바일 실시간 튜닝·HUD·진단·업데이트 웹 서버 (포트 `8080`, PWA) |

### 콤마 4 실기 단위 테스트 실행

```bash
cd /data/openpilot
PYTHONPATH=/data/openpilot /usr/local/venv/bin/python -m unittest \
  openpilot/selfdrive/controls/tests/test_ev4_atc_and_blinker_kick.py \
  openpilot/selfdrive/controls/tests/test_launch_and_corner_guards.py \
  openpilot/selfdrive/controls/tests/test_latcontrol.py \
  openpilot/selfdrive/controls/tests/test_cits_traffic_light.py \
  openpilot/selfdrive/controls/tests/test_sound_and_display_prefs.py
```

---

## 7. 안전 고지 및 라이선스

<details>
<summary>MIT License & 안전 고지 (클릭하여 펼치기)</summary>

이 소프트웨어는 [openpilot](https://github.com/commaai/openpilot)을 기반으로 한 MIT 라이선스 오픈소스 연구용 프로젝트입니다.

* **운전자는 항상 전방을 주시하고 스티어링 휠과 페달을 즉시 제어할 수 있는 상태를 유지해야 합니다.**
* 모든 자동 차선변경(ATC), 신호등 정지(C-ITS), 커브·카메라 감속 기능은 운전 보조 수단이며, 도로 교통법 준수 및 최종 안전 책임은 전적으로 운전자에게 있습니다.
* 본 소프트웨어는 어떠한 명시적·묵시적 보증 없이 `"AS IS"` 상태로 제공됩니다.

</details>
