# Kia EV4 CAN-FD 데이터 전체 정리 (`npilot-ev4` · `hkg_mici`)

> **적용 차량**: Kia EV4 2025+ (HKG CAN-FD · `Hyundai Q` 하네스 · `EV | CANFD_CAMERA_SCC | ANGLE_CONTROL`)  
> **기준 브랜치**: `hkg_mici` · **관련 문서**: [README.md](../README.md)

이 문서는 `npilot-ev4`에서 **실제로 송신(TX) 및 수신(RX)하여 제어·내비·ATC·자동추월·외장 HUD·BMS 진단에 사용하는 기아 EV4의 모든 CAN-FD 메시지**를 한눈에 볼 수 있도록 정리한 레퍼런스입니다.

---

## 📑 목차

1. [EV4 CAN-FD 버스 구조 한눈에 보기](#1-ev4-can-fd-버스-구조-한눈에-보기)
2. [제어 송신 (TX: 콤마 4 → EV4)](#2-제어-송신-tx-콤마-4--ev4)
3. [차량 기본 주행 · 섀시 · 운전대 수신 (RX: Bus 0 ECAN)](#3-차량-기본-주행--섀시--운전대-수신-rx-bus-0-ecan)
4. [순정 내비(ADASIS) · TBT · TSR · 차량 GPS (RX: Bus 0 / Bus 1)](#4-순정-내비adasis--tbt--tsr--차량-gps-rx-bus-0--bus-1)
5. [차선 카메라 · 전/후측방 레이더 · 다중 주변차량 (RX: Bus 2 / Bus 1)](#5-차선-카메라--전후측방-레이더--다중-주변차량-rx-bus-2--bus-1)
6. [EV4 고전압 배터리 BMS · 93셀 모니터링 (RX: Bus 0 ECAN)](#6-ev4-고전압-배터리-bms--93셀-모니터링-rx-bus-0-ecan)
7. [실시간 공유메모리(SHM) · 모듈 매핑 요약](#7-실시간-공유메모리shm--모듈-매핑-요약)

---

## 1. EV4 CAN-FD 버스 구조 한눈에 보기

```mermaid
flowchart LR
  subgraph EV4["Kia EV4 차량 네트워크 (Hyundai Q 하네스)"]
    B0["Bus 0 · ECAN\n파워트레인·조향·제동·BMS·순정내비·TBT·GPS"]
    B1["Bus 1 · ACAN\n구간단속/스쿨존(0x380)·전/측방 다중 레이더"]
    B2["Bus 2 · CAM\n전방카메라·SCC2·차선(0x161)·차로(0x1EA)·BSD"]
  end

  subgraph C4["comma four (npilot-ev4)"]
    CC["제어 송신 (TX)\n조향 0x0CB · SCC2 0x1A0 · 깜빡이 0x16A · 계기판"]
    DEC["EV4 디코더 (RX)\ncarstate · ev4_adas_navi · ev4_battery"]
    ATC["ATC · 자동 추월 · C-ITS · SpeedController"]
    HUD["TURZX 9.2 외장 HUD · nTune Web (8080)"]
  end

  B0 --> DEC
  B1 --> DEC
  B2 --> DEC
  CC --> B0
  DEC --> ATC
  DEC --> HUD
  ATC --> CC
  ATC --> HUD
```

| 버스 | 명칭 | 방향 | 역할 요약 |
| :---: | :---: | :---: | :--- |
| **Bus 0** | **ECAN** | RX + TX | 구동·제동·MDPS 조향·고전압 BMS·순정 내비(ADASIS)·TBT(`0x2A3`)·차량 GPS(`0x206`) 수신 / 조향·가감속·계기판·자동 깜빡이(`0x16A`) 송신 |
| **Bus 1** | **ACAN** | RX | A-CAN 구간단속·스쿨존(`0x380` 24B), 코너 레이더(`0x235~0x248`) 및 전방 레이더(`0x3A5~0x3C4`) 다중 트랙 수신 |
| **Bus 2** | **CAM** | RX | 순정 전방카메라·SCC2 출력(`0x1A0`, `0x161`, `0x162`, `0x1EA`, `0x1BA`, `0x1E5`) 수신(카메라 직결 차단 후 openpilot이 Bus 0으로 재송신) |

---

## 2. 제어 송신 (TX: 콤마 4 → EV4)

> 관련 소스: [`hyundaicanfd.py`](../opendbc_repo/opendbc/car/hyundai/hyundaicanfd.py) · [`spas.py`](../opendbc_repo/opendbc/car/hyundai/spas.py) · [`carcontroller.py`](../opendbc_repo/opendbc/car/hyundai/carcontroller.py)

| CAN ID | Bus | 길이 | 메시지명 | 주요 송신 신호 및 제어 용도 |
| :---: | :---: | :---: | :--- | :--- |
| **`0x0CB`** | 0 | 24B | `LFA_ALT` | **EV4 각도조향 주 제어 명령** — 목표 조향각(EV4 MDPS 상한 `176.7°`), 조향 토크 상/하한(`angleMinTorque` / `angleMaxTorque`) |
| **`0x12A`** | 0 | 16B | `LFA` | 보조 LFA 조향 프레임 (차종 호환) |
| **`0x1A0`** | 0 | 32B | `SCC_CONTROL` | **SCC2 종방향 가감속 명령** — 목표 가속도, 설정 속도, 정차/출발, 크루즈 OFF 시 EV4 오토회생제동 패스스루 |
| **`0x161`** | 0 | 32B | `CCNC_0x161` | 계기판 차선(점선/실선) 및 주행 모드(E2E 초록·차선 파랑·수동개입 주황) 하이라이트 송신 |
| **`0x162`** | 0 | 32B | `CCNC_0x162` | 계기판 표지판·경고 상태 포워딩 |
| **`0x1E0`** | 0 | 16B | `LFAHDA_CLUSTER` | 계기판 LFA / HDA 조향 아이콘 표시 |
| **`0x1EA`** | 0 | 32B | `ADRV_0x1ea` | 계기판 ADAS 차선·주행 상태 포워딩 |
| **`0x200`** | 0 | 8B | `ADRV_0x200` | ADAS 보조 제어 상태 |
| **`0x16A`** | 0 | 32B | `SPAS2` | **ATC · 자동 추월 무충돌 자동 방향지시등 점등** (`BLINKER_CONTROL`, CRC-16 XMODEM `^ 0x9F5B` + 롤링 카운터 피기백) |
| **`0x165`** | 0 | 24B | `SPAS1` | SPAS 페어 동기화 프레임 (`0x16A`와 50Hz 쌍 검증, CRC-16 `^ 0x819D`) |
| **`0x10B`** | 0 | 16B | `CRUISE_BUTTONS_ALT2` | 크루즈 버튼 요청/동기화 |

---

## 3. 차량 기본 주행 · 섀시 · 운전대 수신 (RX: Bus 0 ECAN)

> 관련 소스: [`carstate.py`](../opendbc_repo/opendbc/car/hyundai/carstate.py) · [`ev4_adas_navi.py`](../openpilot/selfdrive/controls/neokii/ev4_adas_navi.py)

| CAN ID | Bus | 길이 | 메시지명 | 주요 수신 신호 · 단위 / 활용 |
| :---: | :---: | :---: | :--- | :--- |
| **`0x035`** | 0 | 32B | `ACCELERATOR` | 가속 페달 개도 (`50Hz`, EV4 전용 +2 카운터 스트라이드 대응) |
| **`0x045` / `0x040` / `0x130`** | 0 | 24/32/16B | `GEAR` / `GEAR_ALT` / `GEAR_SHIFTER` | 변속 기어(`P`/`R`/`N`/`D`) — 주차 요약 전환 및 시동 OFF 유령 온로드 차단 |
| **`0x04A`** | 0 | 26B+ | `IMU_01_10ms` | **100Hz 섀시 IMU** — 횡/종 G-포스, 요레이트(`0.005 deg/s`), 롤레이트 (EMA 필터링) |
| **`0x060`** | 0 | 32B | `ESP_STATUS` | **브레이크 유압 (`0.1 bar/LSB`)**, TCS 상태(`0=On`, `1=Off`, `5=Limited`) |
| **`0x0A0`** | 0 | 24B | `WHEEL_SPEEDS` | 4륜 개별 휠속도(`FL/FR/RL/RR`) → 차속 산출 및 **전·후륜 4륜 슬립 감지** (`ev4SlipCurveGuard`) |
| **`0x0EA`** | 0 | 24B | `MDPS` | 운전자 스티어링 토크, MDPS 상태 및 조향 폴트 감지 |
| **`0x125`** | 0 | 16B | `STEERING_SENSORS` | 스티어링 휠 각도(`deg`) 및 각속도 |
| **`0x10B`** | 0 | 16B | `CRUISE_BUTTONS_ALT2` | 스티어링 크루즈 버튼 (`SET` / `RES` / `CANCEL` / `GAP`) |
| **`0x175`** | 0 | 24B | `TCS` | **브레이크등 점등**(`BrakeLight`, 회생제동 점등 포함), **EPB(전자식 파킹브레이크)** 상태 |
| **`0x1B5`** | 0 | 16B+ | 카메라 차선 품질 | 좌/우 차선 인식 품질(`0~7`) 및 차선 이탈 상태 |
| **`0x2BA`** | 0 | — | `FR_CMR_04_40ms` | **차량 조도/야간 상태** (`IFSref_ILLAmbtSta >= 1`) → 외장 HUD 자동 다크/화이트 테마 |
| **`0x2E0`** | 0 | 32B | `MANUAL_SPEED_LIMIT_ASSIST` | 수동 속도제한 보조(MSLA) 상태 |
| **`0x3A0`** | 0 | 16B | `TPMS` | 4륜 타이어 공기압(`PSI`) → 외장 HUD 실시간 표시 및 저압 경고(`< 31 PSI`) |
| **`0x3E3`** | 0 | 16B | `BLINKERS_ALT` | **운전자 물리 깜빡이 레버 입력** — SPAS2(`0x16A`) 자차 점멸 에코와 운전자 개입을 정확히 분리 |
| **`0x411`** | 0 | 8B | `DOORS_SEATBELTS` | 도어 열림 · 안전벨트 체결 상태 |
| **`0x413`** | 0 | 8B | `BLINKERS` | 차량 실제 좌/우 방향지시등 램프 점등 상태 |

---

## 4. 순정 내비(ADASIS) · TBT · TSR · 차량 GPS (RX: Bus 0 / Bus 1)

> 관련 소스: [`ev4_adas_navi.py`](../openpilot/selfdrive/controls/neokii/ev4_adas_navi.py) · [`navi_controller.py`](../openpilot/selfdrive/controls/neokii/navi_controller.py)

| CAN ID | Bus | 길이 | 명칭 | 주요 수신 신호 · 활용처 |
| :---: | :---: | :---: | :--- | :--- |
| **`0x2A3`** | 0 | 24B | **순정 / CarPlay TBT** | 다음 회전·IC 분기·회전교차로(`0x44` 우 / `0x66` 직 / `0x45` 좌 / `0x43` 탈출)·남은 거리 → ATC 및 외장 HUD 2순위 TBT |
| **`0x363`** | 0 | 16B | `ADASIS POSITION` | 경로 오프셋(`m`), 구간단속 평균속도(부팅 무효값 `510/511` 차단), 지도 차선 수 (`Bus 1 32B` 제외) |
| **`0x364`** | 0 | 16B | `ADASIS HDA_INFO` | 도로 등급(`link_class`, 고속도로/일반도로), 도로 제한속도, **터널**, **톨게이트**, 카메라 활성 경고(`MapSource==2`) |
| **`0x099`** | 0 | 16~24B | `ADASIS SEGMENT` | 선택 경로(`route_state`), 도로 등급(`road_class`), 세그먼트 차선 수 (`0xFF` 패딩 자동 무시) |
| **`0x093`** | 0 | 16B+ | `ADASIS EVENT` | 전방 고정/이동/후방(`0x321`) 과속카메라, 과속방지턱, 스쿨존 프리뷰 큐 |
| **`0x094`** | 0 | 16B+ | `ADASIS PROFILE` | 본선 도로 곡률(커브 사전 감속) 및 **구간단속 구간 길이·제한속도** (여유시간·평균속도 계산) |
| **`0x098`** | 0 | 16B+ | `ADASIS RAMP CURVE` | IC/JC 램프 곡률 (램프 진입 사전 감속) |
| **`0x09A`** | 0 | 16B+ | `ADASIS STUB` | 전방 분기/출구 스텁 거리·각도 → 무목적지 IC 분기 3D HUD 및 앞선 분기 오진입 차단 |
| **`0x206`** | 0 | 32B | **CAN-FD 차량 GPS** | 차량 순정 위도·경도·헤딩 (무효값·프리징 자동 필터링) |
| **`0x1FA`** | 0 | 21B+ | `ISLA / TSR` | 전방카메라 표지판 제한속도(3순위 백업), 보조표지(어린이보호 등), 결빙 경고, 과속 점멸 |
| **`0x380`** | **1** | **24B** | `A-CAN TSR / 구간` | 바이트 10 `0x10` **구간단속 알림**(정확 일치), 바이트 12 계기판 제한속도(`30 km/h` 시 스쿨존 4.5초 홀드) |

---

## 5. 차선 카메라 · 전/후측방 레이더 · 다중 주변차량 (RX: Bus 2 / Bus 1)

> 관련 소스: [`ev4_adas_navi.py`](../openpilot/selfdrive/controls/neokii/ev4_adas_navi.py) · [`atc_controller.py`](../openpilot/selfdrive/controls/neokii/atc_controller.py) · [`turzx_hud.py`](../openpilot/selfdrive/controls/neokii/turzx_hud.py)

| CAN ID | Bus | 길이 | 명칭 | 주요 수신 신호 · 안전 가드 및 HUD 활용 |
| :---: | :---: | :---: | :--- | :--- |
| **`0x1EA`** | 2 | 32B | `ADRV_0x1ea` | **① 실차 현재 차로·전체 차로 수** (HUD 1~8차로 표시, ATC 끝차로 판단, 자동 추월 1차로 차단)<br>**② 전측방 코너 레이더(`LF/RF` 거리·횡위치)** (옆 차로 근접 차량 자동 차선변경 차단)<br>**③ 좌/우 후측방 거리 (`0.1m/LSB`, `25~88m` 원거리 접근 vs 추월 후 멀어짐 판별)** |
| **`0x161`** | 2 | 32B | `CCNC_0x161` | **좌/우 차선 스타일(점선 · 흰실선 · 황색실선)** → 자동 차선변경·ATC·자동 추월 시 실선 차단(`1.0초` 홀드 + `0.2초` 점선 확인) |
| **`0x162`** | 2 | 32B | `CCNC_0x162` | 전방카메라 TSR 백업, 보조표지/날씨 코드, **카메라·레이더 가림 폴트(`fault_das`)**, 좌/우 후측방 거리 보조 |
| **`0x1BA`** | 2 | 24B | `ADAS_CMD_50` | 순정 후측방 경보(BSD) 보조 신호 |
| **`0x1E5`** | 2 | 14B+ | `BLINDSPOTS_FRONT_CORNER_1` | 좌/우 전측방 BSD 인디케이터 (`byte 13 bit 4 / bit 3`) |
| **`0x362`** | 2 | 32B | `CAM_0x362` | 전방 카메라 보조 상태 |
| **`0x235 ~ 0x248`** | **1** | — | **코너 레이더 다중 트랙** | 외장 HUD 인접 좌/우 차로 주변 차량 실시간 위치·상대속도 3D 렌더링 (`Ev4SideRadarTracker`) |
| **`0x3A5 ~ 0x3C4`** | **1** | — | **전방 레이더 다중 트랙** | 외장 HUD 전방/인접 차로 주변 차량 보강 (`0x235~0x248`과 자동 중복 제거) |

---

## 6. EV4 고전압 배터리 BMS · 93셀 모니터링 (RX: Bus 0 ECAN)

> 관련 소스: [`ev4_battery.py`](../openpilot/selfdrive/controls/neokii/ev4_battery.py) · 가용 용량 **`81.4 kWh`**, **`93S` 직렬 셀** 기준

| CAN ID | Bus | 길이 | 주요 수신 신호 및 디코딩 규격 | 활용 위치 |
| :---: | :---: | :---: | :--- | :--- |
| **`0x2FA`** | 0 | 16B+ | **표시 SOC** (`dat[15] * 0.5%`, 최우선), **팩 전류** (`int16 @ 8 * 0.1A`), **배터리 최저/최고 온도** (`int8 @ 10, 11 °C`) | HUD Page 1·5, 회생/파워 게이지, 웹 배터리 탭 |
| **`0x235`** | 0 | 15B+ | **BMS SOC** (`dat[10] * 0.5%`), **고전압 팩 전압** (`uint16 @ 13 * 0.1V`) → 실시간 전력(`kW`) · 누적 방전/회생(`kWh`) 계산 | HUD Page 1·5, 30초 전력 그래프 |
| **`0x2B5`** | 0 | 10B+ | **주행가능거리 DTE** (`uint16 @ 8 km`) → 예상 전비(`km/kWh`) 자동 산출 | HUD Page 1·5 |
| **`0x055`** | 0 | 12B+ | **셀 최고/최저 전압** (`uint16 @ 8, 10 mV`) → 셀 편차(`ΔmV`) 산출 | HUD Page 5·6 |
| **`0x150`** | 0 | 11B+ | **배터리 4모듈 개별 온도** (`4 × int8 @ 7 °C`) | HUD Page 5 |
| **`0x215`** | 0 | 31B+ | **93개 개별 셀 전압 멀티플렉스** (`dat[3]==0x01`, `start_cell=1,14,...,79`, 13셀×`uint16 mV`) | HUD Page 5 막대그래프 · Page 6 93셀 매트릭스 |
| **`0x21A`** | 0 | 9~31B | 표시 SOC 1차 백업 (`dat[4]==0x03`, `dat[7]*0.5%`) + 초기 1~3번 셀 전압 보강 (`dat[24]==0x01`) | BMS 백업 |
| **`0x320`** | 0 | 8B+ | 표시 SOC 2차 백업 (`dat[7]*0.5%`) | BMS 백업 |

*(참고: `EV4_BATT_CAN_ADDRS` 구독 목록에는 향후 확장용으로 `0x225`, `0x255`도 함께 등록되어 있습니다.)*

---

## 7. 실시간 공유메모리(SHM) · 모듈 매핑 요약

위 CAN-FD 프레임들은 프로세스 간 저지연 공유를 위해 아래 `/dev/shm/*.json` 파일로 스냅샷 발행됩니다.

| 공유메모리 경로 | 생산자 (Writer) | 소비자 (Reader) | 포함 데이터 |
| :--- | :--- | :--- | :--- |
| `/dev/shm/ev4_adas_navi.json` | `carstate.py` (`Ev4AdasNaviManager`) | `navi_controller`, `speed_controller`, `desire_helper`, `atc_controller`, `turzx_hud`, `ntune_web` | ADASIS · TBT(`0x2A3`) · 차선/차로(`0x161`/`0x1EA`) · 전/후측방 레이더 · TSR(`0x1FA`/`0x380`) · 섀시 슬립/조도 · GPS(`0x206`) |
| `/dev/shm/ev4_blinker_driver.json` | `carstate.py` | `desire_helper`, `atc_controller` | 물리 깜빡이 레버(`0x3E3`) vs SPAS2(`0x16A`) 에코 분리 상태 |
| `/dev/shm/ev4_atc_status.json` | `desire_helper` (`Ev4AtcController`) | `carcontroller`, `controlsd`, `speed_controller`, `turzx_hud` | ATC / 자동 추월 / 우측 복귀 활성 상태, `0x16A` 깜빡이 요청 ID, 목표 감속 속도, HUD 배지 |
| `/dev/shm/ev4_battery.json` | `carstate.py` (`Ev4BatteryDecoder`) | `turzx_hud`, `ntune_web`, `drive_summary` | EV4 SOC, 팩 전압/전류/kW, DTE, 4모듈 온도, 93셀 개별 전압(`mV`) |
| `/dev/shm/navi_nda_status.json` | `navi_controller` | `atc_controller`, `turzx_hud`, `ntune_web` | 1순위 외부 내비(NDA·CarrotLink) 및 2순위 순정내비 통합 상태 |
| `/dev/shm/cits_stop_status.json` | `cits_traffic_light` | `atc_controller`, `turzx_hud`, `drive_summary` | C-ITS 실시간 신호 상태, 잔여시간, 정지선 거리 및 감속/정지 상태 |
