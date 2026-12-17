# Kia EV4 CAN-FD 데이터 전체 정리 (`npilot-ev4` · `hkg_mici`)

> **적용 차량**: Kia EV4 2025+ (`carFingerprint = KIA_EV4` · `flags = 0x18002A0B` = `EV | CANFD_CAMERA_SCC | ANGLE_CONTROL | CANFD`)  
> **하네스 / 제어 규격**: `Hyundai Q` 하네스 · `sccBus = 2` · `wheelbase = 2.82 m` · `steerRatio = 14.1` · `ANGLE_LIMITS = 176.7°` · `STEER_THRESHOLD = 300` · `ANGLE_MAX_TORQUE = 250`  
> **최종 업데이트**: `2026-12-16` · **실주행 검증 기준**: `comma-cd1d2e5e` **39개 루트 / 529개 세그먼트** (`Bus 0` 263종 · `Bus 1` 73종 · `Bus 2` 249종 = 총 **585개 `(bus, addr)` 쌍** 실측)  
> **기준 브랜치**: `hkg_mici` · **관련 문서**: [README.md](../README.md) · [EV4_CAN_FULL_REPORT.md](EV4_CAN_FULL_REPORT.md) · [EV4_FSD_V3_LANE_CHANGE_PLAN.md](EV4_FSD_V3_LANE_CHANGE_PLAN.md)

이 문서는 실제 기아 EV4 주행 로그(529개 세그먼트)와 현재 `npilot-ev4` 디코더·컨트롤러 소스를 1:1 대조하여, **실제로 송신(TX) 및 수신(RX)하는 모든 CAN-FD 메시지의 버스·길이·실측 주기(Hz)·비트 수식·활용처**를 정리한 최종 레퍼런스입니다.

> [!IMPORTANT]
> **2026-12-16 대규모 실측 업데이트 핵심 변경 사항 (2026-12-11 초판 대비)**
> - **`0x362` (`CAM_0x362`) 버스 정정**: 기존 `Bus 2` → 실차는 **`Bus 1 (ACAN, 32B, 20Hz)`** 송출 확인. 한국 도로 점선/실선/황색 중앙선/**파란색 버스전용차로** 1순위 디코더로 승격.
> - **EV4 미존재 레거시 ID 제거·정정**: `0x045` / `0x040`(구형 기어), `0x411` (`DOORS_SEATBELTS`), `0x413` (`BLINKERS`)는 EV4에 **미존재**. 실차는 **`0x035` (`ACCELERATOR.GEAR`) + `0x130` (`GEAR_SHIFTER`)**, **`0x3E3` (`BLINKERS_ALT`) + `0x3C1` (`BLINKER_STALKS`)** 사용.
> - **동일 CAN ID 다중 버스 충돌 주의표 신설**: `0x235`, `0x215/0x21A`, `0x165`, `0x363/0x364`, `0x380`, `0x3A0`, `0x3C1` 등 버스별 의미가 완전히 다른 7개 충돌군 명시.
> - **Bus 1 FSD v3 다중 레이더 52트랙 수식 추가**: 전방 32트랙(`0x3A5~0x3C4`, 20Hz) + 코너 20트랙(`0x235~0x248`, 33.4Hz) 비트 디코딩 및 `0x1A0` 실측 오차(중앙값 `±0.10m / 0.00 m/s`), 컷인·군집·갭시킹·2차로 동시진입·7방향 HUD 반영.
> - **Bus 2 역방향 TX · IG-OFF Bus 1 침묵 · 미해독 확장 후보 ID 추가**: 카메라 기만용 Bus 2 TX(`0x0EA`/`0x175`/`0x10B`), 시동 OFF 시 Bus 1 즉시 침묵 기반 45초 오프로드 12V 보호, 향후 활용 가능한 미해독 활성 ID 정리.

---

## 📑 목차

1. [EV4 CAN-FD 버스 구조 · 실측 통계 · IG-OFF 전원 특성](#1-ev4-can-fd-버스-구조--실측-통계--ig-off-전원-특성)
2. [동일 CAN ID 다중 버스 충돌 주의표 (필독)](#2-동일-can-id-다중-버스-충돌-주의표-필독)
3. [제어 송신 (TX: 콤마 4 ↔ EV4)](#3-제어-송신-tx-콤마-4--ev4)
4. [차량 기본 주행 · 섀시 · 운전대 · 조도 수신 (RX: Bus 0 ECAN)](#4-차량-기본-주행--섀시--운전대--조도-수신-rx-bus-0-ecan)
5. [순정 내비(ADASIS) · TBT · TSR · 차량 GPS (RX: Bus 0 / Bus 1)](#5-순정-내비adasis--tbt--tsr--차량-gps-rx-bus-0--bus-1)
6. [차선 카메라 · 7방향 레이더 · FSD v3 다중 트랙 (RX: Bus 1 / Bus 2)](#6-차선-카메라--7방향-레이더--fsd-v3-다중-트랙-rx-bus-1--bus-2)
7. [EV4 고전압 배터리 BMS · 93셀 모니터링 (RX: Bus 0 ECAN)](#7-ev4-고전압-배터리-bms--93셀-모니터링-rx-bus-0-ecan)
8. [실시간 공유메모리(SHM) · 모듈 매핑 요약](#8-실시간-공유메모리shm--모듈-매핑-요약)
9. [미해독 · 향후 확장 후보 EV4 CAN ID (실주행 로그 관측)](#9-미해독--향후-확장-후보-ev4-can-id-실주행-로그-관측)

---

## 1. EV4 CAN-FD 버스 구조 · 실측 통계 · IG-OFF 전원 특성

```mermaid
flowchart LR
  subgraph EV4["Kia EV4 차량 네트워크 (Hyundai Q 하네스 · 585개 (bus, addr) 실측)"]
    B0["Bus 0 · ECAN (263 IDs)\n파워트레인·MDPS·IEB·BMS·순정내비·TBT·GPS"]
    B1["Bus 1 · ACAN (73 IDs)\n한국 차선/버스전용(0x362)·구간단속(0x380)·다중 레이더 52트랙"]
    B2["Bus 2 · CAM (카메라 원천 23 IDs + Bus0 미러)\n순정 전방카메라·SCC2(0x1A0)·차선(0x161)·차로/코너(0x1EA)·BSD"]
  end

  subgraph C4["comma four (npilot-ev4 · hkg_mici)"]
    TX0["Bus 0 TX (차량 제어)\n0x0CB(100Hz)·0x1A0(50Hz)·0x16A(50Hz)·계기판 0x161/162/1E0/1EA"]
    TX2["Bus 2 TX (카메라 동기화)\n0x0EA 핸즈온(100Hz)·0x175 브레이크 마스킹(50Hz)·0x10B 버튼(25Hz)"]
    DEC["EV4 통합 디코더 (RX)\ncarstate · ev4_adas_navi · ev4_battery · spas"]
    ATC["FSD v3 ATC · 자동 추월 · 갭시킹 · C-ITS · SpeedController"]
    HUD["TURZX 9.2 외장 HUD (7방향 레이더) · nTune Web (8080)"]
  end

  B0 --> DEC
  B1 --> DEC
  B2 --> DEC
  TX0 --> B0
  TX2 --> B2
  DEC --> ATC
  DEC --> HUD
  ATC --> TX0
  ATC --> HUD
```

| 버스 | 명칭 | 실측 ID 수 | 방향 | 역할 및 실주행 특성 |
| :---: | :---: | :---: | :---: | :--- |
| **Bus 0** | **ECAN** | **263종** | RX + TX | 구동·제동·MDPS 조향·IMU·TPMS·고전압 BMS·순정 내비(ADASIS)·TBT(`0x2A3`)·차량 GPS(`0x206`) 수신 / 조향(`0x0CB`)·SCC2(`0x1A0`)·자동 깜빡이(`0x16A`)·계기판 표시 송신 |
| **Bus 1** | **ACAN** | **73종** | **RX 전용** | **한국 차선 타입·색상·파란색 버스전용차로(`0x362` 32B 20Hz)**, A-CAN 구간단속·스쿨존(`0x380` 24B 20Hz), **코너 레이더 20트랙(`0x235~0x248` 33.4Hz)** + **전방 레이더 32트랙(`0x3A5~0x3C4` 20Hz)** 수신 |
| **Bus 2** | **CAM** | **249종**<br>*(원천 23종)* | RX + TX | `Hyundai Q` 하네스가 카메라 직결을 절단하여 개입. 순정 카메라 원천 **23종**(`0x0CB`, `0x12A`, `0x160`, `0x161`, `0x162`, `0x18B~18D`, `0x1A0`, `0x1BA`, `0x1BB`, `0x1DA`, `0x1E0`, `0x1E5`, `0x1EA`, `0x200`, `0x2D6`, `0x327~328`, `0x345`, `0x38C`, `0x3BE`, `0x17FC007A`)을 수신해 제어/계기판 프레임은 재작성 후 Bus 0 송신, 나머지 Bus 0 프레임은 Panda가 Bus 2로 통과 포워딩 |

### IG-OFF / 충전 중 전원 · Bus 1 침묵 특성 (`2026-12-16` 실측 반영)
- Kia EV4는 시동 OFF(IG-OFF) 또는 완속/급속 충전·블루링크 원격 웨이크업 시 **하네스 `ignitionLine`이 HIGH로 남고 Bus 0(ECAN)도 바디·BMS 프레임을 수 분간 계속 송출**하는 반면, **Bus 1(ACAN: 레이더/카메라 서브버스)은 IG-OFF 직후 즉시 완전 침묵**합니다.
- 이 특성을 이용해 [`hardwared.py`](../openpilot/system/hardware/hardwared.py)의 `CanSilentIgnitionGuard`가 `CAN_SILENT_OFFROAD_S = 45.0초`, `CAN_INVALID_OFFROAD_S = 45.0초` 조건으로 유령 온로드(Ghost Onroad)를 강제 종료하여 **12V 보조배터리 저전압 방전(`10.82V` 이슈)**을 차단하며, Bus 1 트래픽 재개 시에만 온로드 웨이크업을 허용합니다.

---

## 2. 동일 CAN ID 다중 버스 충돌 주의표 (필독)

> [!WARNING]
> Kia EV4는 **Bus 0(ECAN)과 Bus 1(ACAN)이 동일한 11-bit CAN ID를 완전히 다른 용도·길이·주기로 재사용**합니다. 디코더 작성 시 반드시 **`src` (버스 번호) + `len(dat)` (페이로드 길이)**를 함께 검사해야 오디코딩 및 오작동을 막을 수 있습니다.

| CAN ID | Bus 0 (ECAN) 실제 의미 | Bus 1 (ACAN) 실제 의미 | 주의 사항 / 코드 가드 |
| :---: | :--- | :--- | :--- |
| **`0x165`** | `SPAS1` (**24B**, 50Hz) — `0x16A`와 50Hz CRC 페어 | ACAN 레이더/카메라 보조 (**16B**, 50Hz) | `spas.py`는 `bus == 0` & `len == 24` 엄격 검증 |
| **`0x215`** | **BMS 93셀 개별 전압 멀티플렉스** (32B, 10Hz) | *(미송출)* | DBC 명칭은 `RADAR_0x215`이나 EV4 Bus 0 실체는 **BMS 셀 전압** |
| **`0x21A`** | **BMS 표시 SOC 1차 백업 + 1~3셀 보강** (32B, 1Hz) | *(미송출)* | DBC 명칭은 `RADAR_0x21a`이나 EV4 Bus 0 실체는 **BMS SOC** |
| **`0x235`** | **BMS 팩 전압(`0.1V`) · BMS SOC(`0.5%`)** (32B, 5Hz) | **코너 레이더 트랙 #0** (32B, **33.4Hz**) | 길이(32B)까지 동일! `ev4_battery.py`는 `src == 0`, `Ev4MultiRadarTracker`는 `src == 1` 엄격 분리 |
| **`0x363`** | **ADASIS `POSITION`** (**16B**, 10Hz) — 경로 오프셋·구간단속 평균속도 | 전방 카메라 차선 다항식 (**32B**, 20Hz) | `ev4_adas_navi.py`는 `src == 0` & `len == 16`만 ADASIS로 파싱 |
| **`0x364`** | **ADASIS `HDA_INFO`** (**16B**, 5Hz) — 도로등급·제한속도·터널·톨게이트 | 전방 카메라 차선 다항식 (**32B**, 20Hz) | `ev4_adas_navi.py`는 `src == 0` & `len == 16`만 HDA 정보로 파싱 |
| **`0x380`** | ECAN 내비 상태 보조 (**8B**, 5Hz) | **A-CAN 구간단속(`0x10`) · 스쿨존 제한속도** (**24B**, 20Hz) | `Ev4TsrDecoder`는 `src == 1` & `len == 24`만 파싱 |
| **`0x3A0`** | **TPMS 4륜 타이어 공기압** (**16B**, 5Hz) | 전방 레이더 헤더 (**32B**, 20Hz) | DBC 명칭 `TPMS`는 Bus 0 16B 기준; Bus 1 32B는 레이더 프레임 |
| **`0x3C1`** | **`BLINKER_STALKS`** (24B, 5Hz) | **전방 레이더 트랙 #28** (24B, 20Hz) | 길이(24B)까지 동일! 반드시 `src == 0` vs `src == 1` 분리 |

---

## 3. 제어 송신 (TX: 콤마 4 ↔ EV4)

> 관련 소스: [`hyundaicanfd.py`](../opendbc_repo/opendbc/car/hyundai/hyundaicanfd.py) · [`spas.py`](../opendbc_repo/opendbc/car/hyundai/spas.py) · [`carcontroller.py`](../opendbc_repo/opendbc/car/hyundai/carcontroller.py)  
> 아래 주기는 정상 온로드 주행 세그먼트(`00000032--9a2402aab0--30`, `59.9s`)에서 `src >= 128` 송신 에코 프레임으로 **실측 검증된 값**입니다.

### 3-1. Bus 0 (ECAN) 송신 — 차량 조향 · 종방향 · 자동 깜빡이 · 계기판 제어

| CAN ID | Bus | 길이 | 실측 주기 | 메시지명 | 주요 송신 신호 및 제어 용도 |
| :---: | :---: | :---: | :---: | :--- | :--- |
| **`0x0CB`** | 0 | 24B | **100 Hz** | `LFA_ALT` | **EV4 각도조향 주 제어 명령** — `ADAS_ActvACILvl2Sta`(활성 `2`/대기 `1`), 목표 조향각 `ADAS_StrAnglReqVal`(EV4 MDPS 상한 **`176.7°`**, `>180°` 시 `AciFltSig_Lv2=2` 폴트), 조향 토크 게인 `ADAS_ACIAnglTqRedcGainVal = max_torque × 0.004` (`angleMinTorque`~`angleMaxTorque` 250) |
| **`0x12A`** | 0 | 16B | **100 Hz** | `LFA` | 각도조향 시 보조 LFA 프레임 동기화 (`ActToiSta=0`, `StrTqReqVal=-1024`, `LKA_RcgSta=3`, `LKA_SysIndReq=2`) |
| **`0x1A0`** | 0 | 32B | **50 Hz** | `SCC_CONTROL` | **SCC2 종방향 가감속 주 명령** — `ACCMode`, `aReqValue`/`aReqRaw`, 저크 상/하한(`JerkUpperLimit`/`JerkLowerLimit`), `StopReq`(`vEgo < 0.65 m/s` + 저속 `-0.60 m/s²` 하한으로 EV4 IEB 밀림 방지), 설정속도 `VSetDis`, 차간거리 `DISTANCE_SETTING`, 크루즈 OFF 시 **`stockAutoRegenPass` EV4 오토회생제동 패스스루** |
| **`0x160`** | 0 | 16B | **50 Hz** | `ADRV_0x160` | 카메라 원천 ADAS 프레임 포워딩 |
| **`0x16A`** | 0 | 32B | **50 Hz**<br>*(요청 시)* | `SPAS2` | **ATC · 자동 추월 무충돌 자동 방향지시등 점등** — `dat[16]` = `0x60`(좌) / `0x80`(우) / `0x00`(해제), CRC-16 XMODEM **`^ 0x9F5B`** + 순정 `0x16A` 롤링 카운터(`dat[2]`) 10연속 검증 후 피기백 송신 |
| **`0x165`** | 0 | 24B | **50 Hz**<br>*(요청 시)* | `SPAS1` | `0x16A`와 50Hz 동기화 검증 페어 (CRC-16 XMODEM **`^ 0x819D`**) |
| **`0x161`** | 0 | 32B | **20 Hz** | `CCNC_0x161` | **계기판 클러스터 주행 화면 제어** — 설정속도·선행차 거리·차선 색상/점선(`2/4/6` 실선, `8/10` 점선)·차선 곡률·`LANE_HIGHLIGHT`(E2E `1` 초록 / 차선모드 `3` 파랑 / 수동개입 `4` 주황)·순정 오경고(`ALERTS_2/3/5`, `SOUNDS_1~4`) 억제 |
| **`0x162`** | 0 | 32B | **20 Hz** | `CCNC_0x162` | 계기판 선행차(`LEAD`, `LEAD_DISTANCE`, `LEAD_LATERAL`)·코너 차량 상태·표지판·경고 포워딩 |
| **`0x1E0`** | 0 | 16B | **20 Hz** | `LFAHDA_CLUSTER` | 계기판 HDA/LFA 아이콘(`HDA_CntrlModSta`, `HDA_LFA_SymSta`) 표시 및 순정 핸즈오프 팝업/경고음(`HDA_InfoPUDis`, `HDA_LFA_WrnSnd`) 억제 |
| **`0x1EA`** | 0 | 32B | **20 Hz** | `ADRV_0x1ea` | 계기판 차선변경 애니메이션(`LANE_CHANGING`, `LEFT/RIGHT_BLINK_HOLD`), 차선 곡률, 코너 감지 상태 포워딩 |
| **`0x200`** | 0 | 8B | **20 Hz** | `ADRV_0x200` | 계기판 차간거리 단계(`TauGapSet = 1~4`) 동기화 |
| **`0x18B~18D` · `0x1BA` · `0x1BB` · `0x1E5` 등** | 0 | 16~32B | **1~20 Hz** | 카메라 패스스루 12종 | 순정 카메라 원천 비제어 프레임(`0x18B/18C/18D` 20Hz, `0x1BA/1BB/1E5` 20Hz, `0x327/328` 13.3Hz, `0x17FC007A` 10Hz, `0x3BE` 8Hz, `0x2D6/345/38C` 5Hz, `0x1DA` 1Hz)을 Panda가 Bus 2 → Bus 0 그대로 중계 |

### 3-2. Bus 2 (CAM) 역방향 송신 — 순정 전방카메라 동기화 · 핸즈온 유지

| CAN ID | Bus | 길이 | 실측 주기 | 메시지명 | 카메라 측 수정·송신 목적 |
| :---: | :---: | :---: | :---: | :--- | :--- |
| **`0x0EA`** | **2** | 24B | **100 Hz** | `MDPS` | 순정 카메라 핸즈오프 경고/폴트 방지를 위해 **`1000`프레임마다 40프레임 동안 `MDPS_StrTqSnsrVal + 220` 핸즈온 하트비트** 주입 + `MDPS_ADASAciActvSta_Lv2`를 순정 `0x0CB`와 동기화 |
| **`0x175`** | **2** | 24B | **50 Hz** | `TCS` | `DriverBraking = 0` / `DriverBrakingLowSens = 0` 마스킹 송신 — 브레이크 조작 및 정차 홀드 중 순정 카메라가 SCC2 템플릿을 해제하지 않도록 유지 |
| **`0x10B`** | **2** | 16B | **25 Hz** | `CRUISE_BUTTONS_ALT2` | 운전자가 버튼을 누르지 않을 때 순정 카메라의 LFA/SCC 대기 상태를 유지하기 위한 `LFA_BTN` / `CRUISE_BUTTONS`(Main `8`, SET `2`) 펄스 생성 (CRC-16 재계산) |

*(참고: 위 3개 외 나머지 Bus 0 ECAN 프레임 210+종은 Panda 펌웨어가 Bus 0 → Bus 2로 투명 포워딩합니다.)*

---

## 4. 차량 기본 주행 · 섀시 · 운전대 · 조도 수신 (RX: Bus 0 ECAN)

> 관련 소스: [`carstate.py`](../opendbc_repo/opendbc/car/hyundai/carstate.py) · [`ev4_adas_navi.py`](../openpilot/selfdrive/controls/neokii/ev4_adas_navi.py)

| CAN ID | Bus | 길이 | 실측 주기 | 메시지명 | 주요 수신 신호 · 비트/단위 · 실차 활용 |
| :---: | :---: | :---: | :---: | :--- | :--- |
| **`0x035`** | 0 | 32B | **50 Hz** | `ACCELERATOR` | **가속 페달 개도 (`ACCELERATOR_PEDAL`) + 변속 기어 (`GEAR`: P/R/N/D)** — Kia EV4는 EV 플래그로 `0x035`에서 기어와 가속페달을 동시에 판독. EV4 전용 **`+2` 롤링 카운터 스트라이드** 특성으로 `ignore_counter=True` 적용(CRC-16 및 50Hz 타임아웃은 유지) |
| **`0x04A`** | 0 | 32B | **100 Hz** | `IMU_01_10ms` | **100Hz 섀시 4축 IMU** — `YawRt@64(16)×0.005-163.84 deg/s`, `LatAccel@80(16)×0.000127465-4.17677312 g`, `LongAccel@96(16)`, `RollRt@192(16)` (EMA `α=0.25`, 곡률 보정·HUD G-미터·컷인 곡률 보상 핵심 입력) |
| **`0x060`** | 0 | 32B | **100 Hz** | `ESP_STATUS` | **AutoHold/SCC Hold 인터록** (`AVH_Sta`, `AVH_LAMP`), **브레이크 유압** (`@128(11) × 0.1 bar/LSB`, 실차 AVH `~12.1 bar`, 급제동 `~33.7 bar`), **TCS 상태** (`@42(3)`: `0=On`, `1=Off`, `5=Limited`) |
| **`0x0A0`** | 0 | 24B | **100 Hz** | `WHEEL_SPEEDS` | **4륜 휠속도** (`dat[8:16]` 각 `uint14 × 0.03125 km/h` → 차속 산출 및 **전·후륜 슬립 감지**: 직진 `6.0%` / 코너 `8.5%`, `0.25s` 지속, `5.0s` 래치)<br>**후륜 회전 방향** (`dat[7]`: `wheel_dir_rl = (b7>>4)&3`, `wheel_dir_rr = (b7>>6)&3` · `0=정지, 1=전진, 2=후진`) → 경사로 후진 밀림(**`wheel_rollback`**) 시 오정차(`standstill`) 즉시 해제 |
| **`0x0EA`** | 0 | 24B | **100 Hz** | `MDPS` | **조향각 주 소스 (`MDPS_EstStrAnglVal`, ANGLE_CONTROL 기준)**, 운전자 토크(`MDPS_StrTqSnsrVal`, `STEER_THRESHOLD=300`), EPS 출력 토크(`MDPS_OutTqVal`), 조향 폴트(`MDPS_LkaFailSta`, `MDPS_ADAS_AciFltSig_Lv2`) |
| **`0x125`** | 0 | 16B | **100 Hz** | `STEERING_SENSORS` | 스티어링 휠 각도(`STEERING_ANGLE`) 및 각속도 크기(`STEERING_RATE` — `STEERING_ANGLE` 차분으로 부호 복원) |
| **`0x11A`** | 0 | 16B | **100 Hz** | `FR_CMR_01_10ms` | 전방 카메라 10ms 고속 동기화 프레임 (100Hz ECAN 존재 확인) |
| **`0x120`** | 0 | 32B | **50 Hz** | **`EV4_MOTOR_RPM`** | **EV4 전륜 구동 모터 회전수** (`int16_le @ dat[3:5]`, CRC-16 `^ 0x9F5B`) — 실주행 31,274샘플 검증 고정 감속비 **`91.24 RPM/(km/h)`** (후진 `-615 RPM` ~ 고속 `9,613 RPM`) → 외장 HUD Page 1·5 & 웹 실시간 표시 |
| **`0x130`** | 0 | 16B | **50 Hz** | `GEAR_SHIFTER` | EV4 실차 변속 레버 프레임(50Hz 송출 확인, 기어 주 판독은 EV 플래그에 따라 `0x035` 사용) |
| **`0x175`** | 0 | 24B | **50 Hz** | `TCS` | 운전자 브레이크 페달(`DriverBraking`), 크루즈 활성(`ACC_REQ`), ACC 폴트(`ACCEnable`), **브레이크등 점등(`BrakeLight@74(2)`, 회생제동 점등 포함)**, **EPB(`ESC_PrkBrkActvSta@86(2)`)** |
| **`0x1AA`** | 0 | 16B | **50 Hz** | `CRUISE_BUTTONS_ALT` | **계기판 차속(`CLU_SPEED`)**, 속도 단위(`DISTANCE_UNIT`), 버튼 카운터(`COUNTER`) 및 백업 버튼 입력 |
| **`0x10B`** | 0 | 16B | **25 Hz** | `CRUISE_BUTTONS_ALT2` | **EV4 주 물리 크루즈/LFA 버튼 입력** (CRC-16 검증 필수: `CRUISE_BUTTONS == 8` Main, `1=RES`, `2=SET`, `3=GAP`, `4=CANCEL`, `LFA_BTN` LFA 토글) |
| **`0x2BA`** | 0 | 32B | **25 Hz** | `FR_CMR_04_40ms` | **차량 순정 조도/야간 센서** (`IFSref_ILLAmbtSta@30(2) = (dat[3]>>6)&3 >= 1` → 야간·터널 자동 감지 → 외장 HUD 다크/화이트 자동 전환) |
| **`0x1B5`** | 0 | 32B | **20 Hz** | `FR_CMR_03_50ms` | 전방 카메라 좌/우 차선 인식 품질(`dat[3]&7`, `dat[12]&7`, `0~7`) 및 차선 이탈 상태(`>>3 & 3`) |
| **`0x36A`** | 0 | 16B | **20 Hz** | `BLINDSPOTS_FRONT_CORNER_2` | 전측방 코너 사각지대 보조 프레임 (20Hz 활성, 4/16B 변동) |
| **`0x2E0`** | 0 | 32B | **5 Hz** | `MANUAL_SPEED_LIMIT_ASSIST` | 수동 속도제한 보조(`MSLA_ENABLED == 1` → `cruiseState.nonAdaptive`) |
| **`0x3A0`** | 0 | 16B | **5 Hz** | `TPMS` | **4륜 타이어 공기압** (`PRESSURE_FL/FR/RL/RR × UNIT×0.725`, `PSI`) → 외장 HUD 실시간 표시 및 저압 경고(`< 31 PSI`) |
| **`0x3E3`** | 0 | 16B | **5 Hz** | `BLINKERS_ALT` | **EV4 전용 물리 깜빡이 레버 + 외부 램프 분리 프레임** — 물리 레버(`LEFT_BLINKER` byte 9 bit 2 / `RIGHT_BLINKER` byte 9 bit 4)와 외부 램프(`LEFT/RIGHT_LAMP`, byte 11)를 독립 제공 → SPAS2(`0x16A`) 자동 깜빡이 에코와 운전자 개입 완벽 분리 |
| **`0x3C1`** | 0 | 24B | **5 Hz** | `BLINKER_STALKS` | 방향지시등 스토크 보조 상태 (Bus 1 `0x3C1` 전방 레이더와 혼동 주의) |
| **`0x478`** | 0 | 8B | 이벤트 | `DRIVE_MODE` | 주행 모드 버튼 누름/뗌 이벤트 펄스 (CRC-16 `^ 0x5F29`, `dat[2]` 카운터, `dat[6]=0x01/0x02` 누름 → `0x00` 뗌) |

> [!NOTE]
> **Kia EV4에 존재하지 않는 구형 CAN-FD ID (실측 529세그먼트 0건 확인)**  
> `0x040` (`GEAR_ALT`), `0x045` (`GEAR`), `0x1CF` (`CRUISE_BUTTONS`), `0x411` (`DOORS_SEATBELTS`), `0x413` (`BLINKERS`)는 EV4에 송출되지 않습니다. `carstate.py`는 해당 ID 부재를 안전하게 처리합니다.

---

## 5. 순정 내비(ADASIS) · TBT · TSR · 차량 GPS (RX: Bus 0 / Bus 1)

> 관련 소스: [`ev4_adas_navi.py`](../openpilot/selfdrive/controls/neokii/ev4_adas_navi.py) · [`navi_controller.py`](../openpilot/selfdrive/controls/neokii/navi_controller.py)

| CAN ID | Bus | 길이 | 실측 주기 | 명칭 | 주요 수신 신호 · 비트 규격 · 활용처 |
| :---: | :---: | :---: | :---: | :--- | :--- |
| **`0x363`** | 0 | **16B** | **10 Hz** | `ADASIS POSITION` | `dat[8:16]` 리틀엔디안: 경로 오프셋(`bit 0..12`, m), 순환 카운터(`bit 19..20`), **구간단속 평균속도**(`bit 21..29`, 부팅 무효값 `510/511` 차단), 지도 차선 수(`bit 50..53`, `1~14`) *(Bus 1 32B 제외)* |
| **`0x364`** | 0 | **16B** | **5 Hz** | `ADASIS HDA_INFO` | `dat[8:16]`: 도로등급 `link_class`(`0..2`: `1=고속, 2=램프, 3=전용, 4=간선`), `frw_info`(`3..5`), 도로 제한속도(`dat[9]`, `10~160 km/h`), 국가코드(`16..25`), **과속카메라 활성(`MapSource@27(3) == 2`)**, **톨게이트(`30..31`)**, **터널(`38..39`)** *(Bus 1 32B 제외)* |
| **`0x099`** | 0 | 24B | 이벤트<br>*(~0.1Hz)* | `ADASIS SEGMENT` | 선택 경로 상태(`route_state`, `0/1=경로유효`, `2/3=해제`), 도로등급(`road_class`), 세그먼트 차선 수(`1~14`) — 전체 `0xFF` 패딩 프레임 자동 무시, 버스트 큐(`_RawBurstMessageState`)로 전 프레임 보존 |
| **`0x093`** | 0 | 24B | 이벤트 | `ADASIS EVENT` | 전방 과속카메라(`kind 0=고정, 1=신호과속, 2=박스, 3=이동식`, **`(pval>>9)==0x321` 후방단속 카메라**), 과속방지턱(`60 km/h` 이상 간선 오탐 차단), 스쿨존 프리뷰 큐 |
| **`0x094`** | 0 | 32B | **0.3~1.4 Hz** | `ADASIS PROFILE` | 본선 도로 곡률(`radius = |raw-511|×4.4m`, `target_lat_accel = 1.9 m/s²` 사전 감속) 및 **구간단속 구간 길이(`×20m`)·제한속도** (잔여거리·평균속도·시간여유 계산) |
| **`0x098`** | 0 | 16B | 이벤트<br>*(~0.2Hz)* | `ADASIS RAMP CURVE` | IC/JC 램프 곡률 → 램프 진입 전 사전 감속 |
| **`0x09A`** | 0 | 24B | 이벤트<br>*(~0.1Hz)* | `ADASIS STUB` | 전방 분기/출구 스텁 거리·각도 → 무목적지 IC 분기 3D HUD 안내 및 앞선 분기 오진입 차단 |
| **`0x2A3`** | 0 | 24B | 경로 안내 시 | **순정 / CarPlay TBT** | 다음 회전·IC/JC 분기·회전교차로·남은 거리(순정 바이어스 보정 + CarPlay TMap 전환 보정) → ATC 및 외장 HUD 2순위 TBT<br>*(주요 코드: `0x46` 좌회전, `0x43/63` 우회전, `0x48` 유턴, `0x41/47` 좌분기, `0x42/51/A1/A4/11/93/95` 우분기/출구/램프, `0x60/69/44/45/66` 회전교차로, `0xB2/30` 톨게이트, `0x54/58/5B/4C/B7` 직진, `0x70/72/03` 목적지)* |
| **`0x206`** | 0 | 32B | **5 Hz** | **CAN-FD 차량 GPS** | `dat[16:24]` `int32×2` × `180 / 2³¹` (위도/경도), `dat[24:28]` `uint16×2` (헤딩 `×360/65536°`, 속도 `×0.01 m/s`) — 무효값(`-1/0x7FFFFFFF`) 및 주행 35m 이상 좌표 프리징 자동 감지 |
| **`0x1FA`** | 0 | 32B | **10 Hz** | `FR_CMR_02_100ms`<br>*(ISLA / TSR)* | `dat[:21]`: 카메라 표지판 제한속도(`@33(8)`, 3순위 백업), 기상조건(`@49(4)`), 과속경고(`@124(2)`), **결빙경고(`@126(2)`)**, 심볼점멸(`@128(3)`), 보조표지(`@149(5)`: `2=어린이보호, 16=추월금지, 24=회전교차로` 등), 스쿨존(`@154(2)`) |
| **`0x380`** | **1** | **24B** | **20 Hz** | `A-CAN TSR / 구간` | **`dat[10] == 0x10` 구간단속 알림(정확 일치, ~5초 펄스)**, **`dat[12]` 계기판 제한속도** (`30 km/h` 시 일반도로 스쿨존 `4.5초` 홀드; Bus 0 8B 제외) |

---

## 6. 차선 카메라 · 7방향 레이더 · FSD v3 다중 트랙 (RX: Bus 1 / Bus 2)

> 관련 소스: [`ev4_adas_navi.py`](../openpilot/selfdrive/controls/neokii/ev4_adas_navi.py) · [`atc_controller.py`](../openpilot/selfdrive/controls/neokii/atc_controller.py) · [`turzx_hud.py`](../openpilot/selfdrive/controls/neokii/turzx_hud.py)

### 6-1. 한국 차선 타입·색상(버스전용차로) · 실차 차로 · 코너 BSD (`Bus 1` / `Bus 2`)

| CAN ID | Bus | 길이 | 실측 주기 | 명칭 | 비트 규격 및 안전 가드 · HUD 활용 |
| :---: | :---: | :---: | :---: | :--- | :--- |
| **`0x362`** | **1** | **32B** | **20 Hz** | **`CAM_0x362`**<br>*(1순위 한국 차선)* | **`dat[5]`** 좌/우 차선 타입(하위/상위 4bit: `0/5=점선`, `1/4=실선`, `2/6=미확정`, `3/8=도로경계/가드레일`, `7=봇츠도트`)<br>**`dat[6]`** 좌/우 차선 색상(하위/상위 4bit: `0=없음`, `1=흰색`, `2=황색 중앙선`, **`3=파란색 버스전용차로`**)<br>**`dat[7]`** 좌/우 신뢰도(`0~3`) → **한국 도로교통법 가드(실선·황색선·파란색 버스전용차로 점선/실선 모두 자동차선변경/추월 차단)** |
| **`0x1EA`** | **2** | **32B** | **20 Hz** | **`ADRV_0x1ea`**<br>*(차로 + 4코너)* | **① 실차 현재 차로·전체 차로 수 (`dat[15]`)**: 상위 4bit = 현재 차로, 하위 4bit = 전체 차로 (`1 ≤ lane ≤ count < 15`) → HUD `2/4차로` 표시, ATC 끝차로·다차로 판단, 1차로 추월 차단<br>**② 전측방 코너 레이더**: `LF_dist@46(11)×0.1m`, `RF_dist@75(11)×0.1m`, `LF_lat@70(7 BE)×0.1m`, `RF_lat@94(7 BE)×0.1m`, `LF/RF_det` → `1.0~9.0m` & 횡거리 `1.5~4.2m` 근접 시 자동 차선변경 차단(`0.4s` 홀드, 가드레일 `lat=0` 오탐 배제)<br>**③ 좌/우 후측방 거리**: `LR_dist@139(8)×0.1m` (포화 `25.0m`), `RR_dist@163(8)×0.1m` (포화 `24.9m`) → `closing_ms`(EMA 접근속도), `rear_ttc_s`(충돌예상시간), `far_approach`(`0→25m` 25~88m 원거리 고속접근) vs `receding`(`<24.9→25m` 추월 후 이탈) 판별 |
| **`0x161`** | **2** | **32B** | **20 Hz** | `CCNC_0x161` | 2순위 차선 스타일 백업(`left@80(4)`, `right@90(4)`: `2/4/6=실선`, `8/10=점선`, `0x362` 무효 시 폴백), 중앙선(`@64(2)`), HBA 아이콘(`@33(3)`) |
| **`0x162`** | **2** | **32B** | **20 Hz** | `CCNC_0x162` | 과속점멸(`flash@28(4)==4`), 제한속도 백업(`@32(8)`), 보조표지(`@40(8)`), 기상코드(`@48(4)`: `1=우천, 2=결빙·적설, 3=우천·적설`), 후측방 보조(`LR=dat[21]×0.1m`, `RR@197(8)×0.1m`), **카메라/레이더 가림 폴트(`fault_das@246(3)` ∈ `{2,3,4}`)** |
| **`0x1BA`** | **2** | **24B** | **20 Hz** | `ADAS_CMD_50_50ms` | 순정 후측방 경보(BSD) `BCW_LtIndSta` / `BCW_RtIndSta` (Bus 0/Bus 2 중 최신 타임스탬프 선택) |
| **`0x1E5`** | **2** | **16B** | **20 Hz** | `BLINDSPOTS_FRONT_CORNER_1` | 좌/우 전측방 BSD 인디케이터 (`dat[13] bit 4` 좌 / `bit 3` 우) |

### 6-2. Bus 1 (ACAN) FSD v3 다중 오브젝트 레이더 52트랙 (`Ev4MultiRadarTracker`)

> 실제 EV4 고속도로 로그에서 순정 `SCC_CONTROL (0x1A0)` 선행차와 1:1 교차 검증 완료:
> - **전방 레이더 (`0x3A5 ~ 0x3C4`)**: 거리 오차 중앙값 **`-0.10 m`**, 상대속도 오차 **`0.00 m/s`**, 횡위치 오차 **`0.00 m`**
> - **코너 레이더 (`0x235 ~ 0x248`)**: 거리 오차 중앙값 **`+0.10 m`**, 상대속도 오차 **`0.00 m/s`**, 횡위치 오차 **`+0.10 m`**

| CAN ID 대역 | Bus | 길이 | 실측 주기 | 트랙 수 | 비트 디코딩 수식 (리틀엔디안) |
| :---: | :---: | :---: | :---: | :---: | :--- |
| **`0x3A5 ~ 0x3C4`** | **1** | **24B** | **20.0 Hz** | **32트랙**<br>*(전 슬롯 활성)* | 유효 조건: `vcnt = dat[5] > 12` (고신뢰 `≥ 20`)<br>`w = int.from_bytes(dat[7:13], "little")`<br>• 종거리 `d_rel = ((w >> 7) & 0x1FFF) × 0.05 m` (`1.0 ~ 120.0 m`)<br>• 횡위치 `y_rel = signed12(w >> 20) × 0.05 m` (`-12.0 ~ +12.0 m`, `+좌 / -우`)<br>• 상대속도 `v_rel = signed14(w >> 32) × 0.01 m/s` |
| **`0x235 ~ 0x248`** | **1** | **32B** | **33.4 Hz** | **20트랙**<br>*(주 활성 10 + 확장 10)* | 유효 조건: `qual = dat[3] & 0x7F ≥ 35` (고신뢰 `≥ 50`) & `dat[4] ≥ 4`<br>`w = int.from_bytes(dat[8:13], "little")`<br>• 종거리 `d_rel = (w & 0x1FFF) × 0.05 m` (`0.5 ~ 80.0 m`)<br>• 횡위치 `y_rel = ((w >> 14) & 0xFFF) × 0.05 - 102.4 m`<br>• 상대속도 `v_rel = ((w >> 27) & 0xFFF) × 0.05 - 100.0 m/s` |

#### FSD v3 · 외장 HUD 실시간 활용 파이프라인
1. **곡률 보정 컷인 선제 감지**: `y_lane = y_rel - 0.5·curv·d²`, `v_lat_lane = v_lat - curv·d·v_rel`로 커브 오탐 제거. `1.15~2.30m` 구간 `inward_streak ≥ 3` & `v_inward ≥ 0.65 m/s` & `inward_travel ≥ 0.55m` 시 선제 감속 (추월 통과 측방 반사파 `pass_by_adjacent` 오탐 0건 패치 적용).
2. **인접 차로 전술 분석 (군집 · 갭시킹 · 패스스루)**: `|y_lane| ∈ [1.65, 5.2m]` 트랙을 `4.5m` 단위 중복 제거 후 차로 흐름속도(`flow_kph`), 저속 군집(`convoy_active`, 2대 이상 간격 `≤55m`), 최적 빈 슬롯(`best_slot`, 최소 `max(18m, 0.85·v_ego)`), 통과 직후 발진(`pass_through_ready`, `v_rel ≥ +3.5 m/s`) 산출.
3. **2차로 건너 동시진입 충돌 예측 (`mutual_merge`)**: `|y_lane| ∈ [5.2, 8.5m]` (Lane ±2) 차량이 안쪽으로 `≥ 0.60 m/s` (`inward_travel ≥ 0.45m`) 진입 시 차선변경 즉시 취소·방패 경고.
4. **대형차 측방 회피 (`shyness`) & 7방향 외장 HUD**: 인접 근접 차량 `min_abs_y_near` 기반 오프셋 회피 + `turzx_hud.py`에서 전방 + 좌/우 전방·측방·후방 **7방향 차량 거리(`m`)·속도(`km/h`)·접근/이탈 화살표(`▲/▼`)** 실시간 렌더링.

> [!NOTE]
> **정후방(6시 정중앙) 레이더 한계**: 기아 EV4는 전방 중앙 1개 + 좌/우 전측방 + 좌/우 후측방 코너 레이더 구성으로, **트렁크 정중앙(6시 정후방 직선상) 전용 레이더는 미탑재**입니다. 정후방 차량은 자차 차로 기준 양측 후측방 코너 레이더(`0x1EA` / `0x162`) 가장자리에 걸릴 때만 부분 관측되며, 7방향 HUD는 신뢰도 높은 7개 구역(전방 + 좌측 전/측/후 + 우측 전/측/후)만 표시합니다.

---

## 7. EV4 고전압 배터리 BMS · 93셀 모니터링 (RX: Bus 0 ECAN)

> 관련 소스: [`ev4_battery.py`](../openpilot/selfdrive/controls/neokii/ev4_battery.py) · 가용 용량 **`81.4 kWh`** · **`93S` 직렬 셀** 기준  
> 모든 프레임은 `src == 0` (Bus 0 ECAN) 한정 구독이며, IG-ON 직후 잠시 나오는 `raw_soc == 0x00` 초기화 프레임은 자동 무시합니다.

| CAN ID | Bus | 길이 | 실측 주기 | 주요 수신 신호 및 비트/바이트 디코딩 규격 | 활용 위치 |
| :---: | :---: | :---: | :---: | :--- | :--- |
| **`0x2FA`** | 0 | 32B | **5 Hz** | **표시 SOC (1순위)** `dat[15] × 0.5%`, **팩 전류** `int16_le @ dat[8:10] × 0.1 A` (`-300~+500A`), **배터리 최저/최고 온도** `int8 @ dat[10], dat[11] °C` | HUD Page 1·5, 회생/파워 게이지, 웹 배터리 탭 |
| **`0x235`** | 0 | 32B | **5 Hz** | **BMS 내부 SOC** `dat[10] × 0.5%`, **고전압 팩 전압** `uint16_le @ dat[13:15] × 0.1 V` (`200~900V`) → 실시간 전력(`kW`) · 누적 방전/회생(`kWh`) 산출 *(Bus 1 코너 레이더와 분리)* | HUD Page 1·5, 30초 전력 그래프 |
| **`0x2B5`** | 0 | 32B | **10 Hz** | **주행가능거리 DTE** `uint16_le @ dat[8:10] km` (`0~1500 km`) → 예상 전비(`DTE / 잔여 kWh`) 자동 산출 | HUD Page 1·5 |
| **`0x055`** | 0 | 32B | **2 Hz** | **셀 최고/최저 전압** `uint16_le @ dat[8:10], dat[10:12] mV` (`2000~4600 mV`) → 셀 편차(`ΔmV`) 산출 | HUD Page 5·6 |
| **`0x120`** | 0 | 32B | **50 Hz** | **구동 모터 RPM** (`int16_le @ dat[3:5]`, `-5000~20000 RPM`, `91.24 RPM/(km/h)` 실측 검증 · 후진 음수) | HUD Page 1 파워바 중앙 · Page 5 · 웹 배터리 탭 |
| **`0x150`** | 0 | 32B | **5 Hz** | **배터리 4모듈 개별 온도** `4 × int8 @ dat[7:11] °C` (`-40~+85°C`) | HUD Page 5 |
| **`0x215`** | 0 | 32B | **10 Hz** | **93개 개별 셀 전압 멀티플렉스** (`dat[3] == 0x01`, `start_cell = dat[4] ∈ {1,14,27,40,53,66,79}`, 13셀 × `uint16_le @ dat[5..30] mV`) | HUD Page 5 막대그래프 · Page 6 93셀 매트릭스 |
| **`0x21A`** | 0 | 32B | **1 Hz** | 표시 SOC 1차 백업(`dat[4] == 0x03`, `dat[7] × 0.5%`) + 초기 1~3번 셀 전압 보강(`dat[24] == 0x01`, `3 × uint16_le @ dat[25..30] mV`) | BMS 백업 |
| **`0x320`** | 0 | 32B | **5 Hz** | 표시 SOC 2차 백업(`dat[7] × 0.5%`) | BMS 백업 |

*(참고: `EV4_BATT_CAN_ADDRS` 구독 목록에는 향후 BMS 확장 분석용으로 `0x225`(16B, 10Hz)와 `0x255`(32B, 5Hz)도 사전 등록되어 있습니다.)*

---

## 8. 실시간 공유메모리(SHM) · 모듈 매핑 요약

위 CAN-FD 디코딩 결과는 프로세스 간 저지연 공유를 위해 아래 **6개 `/dev/shm/*.json`** 파일로 원자적(`tmp` → `os.replace`) 스냅샷 발행됩니다.

| 공유메모리 경로 | 발행 주기 | 생산자 (Writer) | 소비자 (Reader) | 포함 데이터 |
| :--- | :---: | :--- | :--- | :--- |
| `/dev/shm/ev4_adas_navi.json` | ~6.7 Hz (`0.15s`) | `carstate.py` (`Ev4AdasNaviManager`) | `navi_controller`, `speed_controller`, `desire_helper`, `atc_controller`, `turzx_hud`, `ntune_web` | ADASIS · TBT(`0x2A3`) · 차선/버스전용(`0x362`/`0x161`) · 차로(`0x1EA`) · 7방향 레이더/컷인/군집/슬롯/동시진입(`Bus 1 52트랙`+`0x1EA`/`0x162`) · TSR(`0x1FA`/`0x380`) · 섀시 IMU/슬립/롤백/조도 · GPS(`0x206`) |
| `/dev/shm/ev4_blinker_driver.json` | 상태 변화 / `0.20s` | `carstate.py` (`spas.py`) | `desire_helper`, `atc_controller`, `carcontroller` | 물리 깜빡이 레버(`0x3E3`) vs SPAS2(`0x16A`) 자차 점멸 에코 분리, `spas_ready` 상태 |
| `/dev/shm/ev4_atc_status.json` | 제어 틱 변화 시 | `desire_helper` (`Ev4AtcController`) | `carcontroller`, `controlsd`, `speed_controller`, `turzx_hud`, `ntune_web` | FSD v3 ATC / 자동 추월 / 갭시킹 / 2차로 연속변경(`atc_queued_dir`) / `0x16A` 깜빡이 요청 / 목표 가감속 / HUD 배지 |
| `/dev/shm/ev4_battery.json` | `0.25s` | `carstate.py` (`Ev4BatteryDecoder`) | `turzx_hud`, `ntune_web`, `drive_summary` | EV4 SOC, 팩 전압/전류/kW, **구동 모터 RPM(`0x120`)**, 누적 방전·회생 kWh, DTE, 4모듈 온도, 93셀 개별 전압(`mV`), 12V 보조전압 |
| `/dev/shm/navi_nda_status.json` | 수신 변화 시 | `navi_controller` | `atc_controller`, `turzx_hud`, `ntune_web` | 1순위 외부 내비(NDA·CarrotLink) + 2순위 순정 ADASIS/TBT 통합 속도제한·카메라·TBT 상태 |
| `/dev/shm/cits_stop_status.json` | 수신 변화 시 | `cits_traffic_light` | `atc_controller`, `turzx_hud`, `drive_summary` | C-ITS 실시간 교차로 신호등 상태, 잔여시간, 정지선 거리 및 감속/정지 제어 상태 |

---

## 9. 미해독 · 향후 확장 후보 EV4 CAN ID (실주행 로그 관측)

529개 세그먼트 전수 스캔에서 **지속 송출 및 높은 바이트 변동률**이 확인되었으나 아직 `npilot-ev4` 제어에 미연결된 주요 EV4 CAN ID입니다. 향후 기능 확장(프리 스페이스, 드라이브 모드 연동, 정밀 인버터/열관리 등) 시 1순위 리버스 엔지니어링 대상입니다.

| CAN ID 대역 | Bus | 길이 | 실측 주기 | 변동 바이트 | 추정 역할 및 확장 활용 아이디어 |
| :---: | :---: | :---: | :---: | :---: | :--- |
| **`0x3D0 ~ 0x3D4`** | **1** | 32B | **20 Hz** | `31/32 B` | 전방 레이더/퓨전 프리 스페이스·가드레일 경계 배열 추정 (고속도로 도로 경계·터널 벽면 정밀화 후보) |
| **`0x360 · 0x361 · 0x363 · 0x364`** | **1** | 32B | **20 Hz** | `23/32 B` | `0x362`와 동일 20Hz 클러스터 — 전방 카메라 차선 3차 다항식(`C0~C3`)·인접 차선 계수 추정 |
| **`0x230` · `0x3A0`** | **1** | 16B / 32B | **33.4 / 20 Hz** | `7/16 · 29/32 B` | 코너 레이더(`0x235~0x248`) 및 전방 레이더(`0x3A5~0x3C4`) 스캔 헤더/상태 프레임 (센서 가림·트랙 카운트 교차검증 후보) |
| **`0x100` · `0x110`** | **1** | 24B / 32B | **100 Hz** | `19/24 · 22/32 B` | `ACCELERATOR_BRAKE_ALT` / `LKAS_ALT` — ACAN 측 고속 차량 동역학·조향 동기화 프레임 |
| **`0x478`** | **0** | 8B | 이벤트 | `4/8 B` | `DRIVE_MODE` — EV4 에코/노멀/스포츠 모드 연동(모드별 가속 성격·HUD 테마 연동 후보) |
| **`0x065`** | **0** | 32B | **100 Hz** | `20/32 B` | `BRAKE` — IEB 회생·유압 제동 협조 상세(현재 `0x060`/`0x175`로 충분) |
| **`0x1DB ~ 0x1DE`** | **0** | 32B | **10 Hz** | `30/32 B` | 고활성 4연속 프레임 — 구동 인버터/모터 토크·열관리 상세 추정 |
| **`0x225` · `0x255`** | **0** | 16B / 32B | **10 / 5 Hz** | `6/16 · 15/32 B` | BMS 확장 대역(`EV4_BATT_CAN_ADDRS` 사전 등록) — 냉각수·배터리 히터·충전 상태 추정 |
| **`0x730 ~ 0x7DA`** | 0 / 1 | 8B | 부팅/진단 | — | UDS 진단 요청/응답(펌웨어 핑거프린팅 `0x7D0/7D8`, `0x730/738` 등) |
| **`0x17FC00xx` · `0x19FFxxxx`** | 0 / 2 | 32B / 8B | 10 / 50 Hz | `0~2 B` | 29-bit 확장 ID 네트워크 관리(AUTOSAR NM) · ECU 슬립/웨이크업 하트비트 |
