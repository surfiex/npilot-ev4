# Kia EV4 하네스 전체 CAN-FD 전수 분석 · 자동 분류 리포트

> **생성 시각**: `2026-12-17 12:19:12` · **대상 차량**: Kia EV4 2025+ (Hyundai Q Harness)
> **핑거프린트**: `KIA_EV4` (`flags=0x18002A0B`, `sccBus=2`)  
> **스캔 데이터**: 디바이스 누적 **46개 루트 / 528개 세그먼트** 중 대표 **28개 세그먼트 (`1482.6초` / `2400`개 4Hz 상관 타임빈)** 전수 분석

---

## 1. 하네스 전체 CAN-FD 수집 요약

| 항목 | 실측 수치 | 설명 |
| :--- | :---: | :--- |
| **전체 `(bus, addr)` 관측 쌍** | **589개** | Bus 0 `265` + Bus 1 `73` + Bus 2 `251` |
| **고유 원천 CAN 스트림 (미러 제외)** | **361종** | Bus 0 `265` + Bus 1 `73` + Bus 2 카메라원천 `23` |
| **HKG CRC-16 체크섬 수학적 증명** | **273종** | 바이트 0~1이 `CRC16_XMODEM ^ XOR` 상수 일치 검증 완료 |
| **롤링 카운터 자동 검출** | **235종** | 주기적 카운터 바이트/니블 및 스트라이드(`+1`/`+2`) 자동 식별 |
| **해독 완료 (`decoded`)** | **112종** | `npilot-ev4` 제어·내비·FSD v3 레이더·BMS·HUD 실사용 중 |
| **자동 상관 발굴 (`correlated`)** | **22종** | 미해독 ID 중 14개 기준 신호와 `|r| ≥ 0.85` 자동 매칭 성공 |
| **부분/후보 (`partial`/`candidate`)** | **46종** | DBC 정의 또는 역할 추정 완료 (확장 대기) |
| **미해독 동적 (`undecoded`)** | **161종** | 변동 바이트 존재 — nTune Web 실시간 Bit-Diff 탐지 대상 |
| **고정/패딩 (`static`)** | **20종** | 주행 전 구간 바이트 변화 0 (설정/버전/미사용 슬롯) |

## 2. 7대 카테고리 자동 분류 현황 (고유 원천 스트림 기준)

| 카테고리 | 고유 스트림 수 | 해독 완료 | 자동 상관 발굴 | 미해독/후보 | 주요 대표 ID |
| :--- | :---: | :---: | :---: | :---: | :--- |
| **파워트레인 · 구동 · 제동** | **33** | 6 | 3 | 24 | `B0:0x000`, `B0:0x035`, `B0:0x05A`, `B0:0x060`, `B0:0x065`, `B0:0x06F` |
| **조향 · 섀시 · 동역학** | **13** | 5 | 2 | 6 | `B0:0x04A`, `B0:0x0A0`, `B0:0x0EA`, `B0:0x125`, `B0:0x207`, `B0:0x252` |
| **레이더 · 카메라 · ADAS** | **116** | 79 | 3 | 34 | `B0:0x0CB`, `B0:0x0F5`, `B0:0x11A`, `B0:0x12A`, `B0:0x160`, `B0:0x161` |
| **내비 · ADASIS · TBT · TSR · GPS** | **17** | 10 | 0 | 7 | `B0:0x084`, `B0:0x08A`, `B0:0x08C`, `B0:0x090`, `B0:0x092`, `B0:0x093` |
| **BMS · 고전압배터리 · 열관리** | **25** | 8 | 14 | 3 | `B0:0x055`, `B0:0x150`, `B0:0x1F5`, `B0:0x215`, `B0:0x216`, `B0:0x21A` |
| **바디 · 스위치 · 운전자입력** | **109** | 4 | 0 | 105 | `B0:0x10B`, `B0:0x18B`, `B0:0x18C`, `B0:0x18D`, `B0:0x1AA`, `B0:0x1F0` |
| **진단(UDS) · 네트워크(NM) · 고정** | **48** | 0 | 0 | 48 | `B0:0x0C0`, `B0:0x0CC`, `B0:0x159`, `B0:0x1BB`, `B0:0x25D`, `B0:0x27B` |

## 3. 자동 상관분석(`|r| ≥ 0.85`) 신규 발굴 미해독 신호 Top 35

14개 검증된 EV4 기준 신호(차속·가속페달·브레이크유압·조향각·토크·IMU·배터리 kW/전류/SOC/온도·선행차거리·조도)와 모든 미해독 바이트/16-bit 신호의 피어슨 상관계수를 자동 계산한 결과입니다.

| Bus | CAN ID | 길이 | 주기 | 바이트·타입 | 매칭 기준 신호 | 상관계수 `r` | 값 범위 (`min..max`) | CRC-16 XOR |
| :---: | :---: | :---: | :---: | :---: | :--- | :---: | :---: | :---: |
| B0 | **`0x065`** | 32B | 100.4Hz | `dat[25]` `uint16_le` | 차속 (km/h · 0x0A0) | **`+1.000`** | `0.0 .. 1199.0` | `0x9F5B` |
| B1 | **`0x100`** | 24B | 100.4Hz | `dat[8]` `uint16_le` | 차속 (km/h · 0x0A0) | **`+1.000`** | `0.0 .. 2919.0` | `0x819D` |
| B1 | **`0x110`** | 32B | 100.4Hz | `dat[20]` `uint16_le` | 차속 (km/h · 0x0A0) | **`+1.000`** | `0.0 .. 2929.0` | `0x9F5B` |
| B1 | **`0x395`** | 32B | 20.1Hz | `dat[6]` `uint16_le` | 차속 (km/h · 0x0A0) | **`+1.000`** | `0.0 .. 466.0` | `0x9F5B` |
| B1 | **`0x500`** | 16B | 5.0Hz | `dat[3]` `uint8` | 차속 (km/h · 0x0A0) | **`+1.000`** | `0.0 .. 29.0` | `0x041D` |
| B0 | **`0x241`** | 32B | 5.0Hz | `dat[28]` `uint16_le` | 차속 (km/h · 0x0A0) | **`+0.999`** | `0.0 .. 2960.0` | `0x9F5B` |
| B0 | **`0x1F5`** | 32B | 5.0Hz | `dat[11]` `uint8` | 배터리 표시 SOC (% · 0x2FA) | **`-0.996`** | `0.0 .. 7.0` | `0x9F5B` |
| B0 | **`0x325`** | 32B | 5.0Hz | `dat[17]` `uint8` | 배터리 표시 SOC (% · 0x2FA) | **`-0.996`** | `0.0 .. 7.0` | `0x9F5B` |
| B0 | **`0x360`** | 32B | 5.0Hz | `dat[5]` `uint16_le` | 배터리 평균 온도 (°C · 0x2FA) | **`+0.981`** | `17408.0 .. 25664.0` | `0x9F5B` |
| B0 | **`0x31A`** | 32B | 1.0Hz | `dat[9]` `uint16_le` | 스티어링 조향각 (deg · 0x0EA) | **`-0.975`** | `0.0 .. 65416.0` | `0x9F5B` |
| B0 | **`0x3F0`** | 32B | 1.0Hz | `dat[3]` `uint16_le` | 스티어링 조향각 (deg · 0x0EA) | **`-0.975`** | `0.0 .. 65513.0` | `0x9F5B` |
| B0 | **`0x30A`** | 32B | 5.0Hz | `dat[26]` `uint8` | 배터리 표시 SOC (% · 0x2FA) | **`+0.967`** | `0.0 .. 56.0` | `0x9F5B` |
| B0 | **`0x25A`** | 32B | 5.0Hz | `dat[12]` `uint16_le` | 배터리 표시 SOC (% · 0x2FA) | **`+0.966`** | `18442.0 .. 65535.0` | `0x9F5B` |
| B0 | **`0x2C0`** | 32B | 5.0Hz | `dat[25]` `int16_le` | 배터리 표시 SOC (% · 0x2FA) | **`+0.958`** | `-11264.0 .. 0.0` | `0x9F5B` |
| B0 | **`0x3E4`** | 16B | 5.0Hz | `dat[2]` `uint8` | 배터리 표시 SOC (% · 0x2FA) | **`-0.939`** | `7.0 .. 13.0` | `0x041D` |
| B0 | **`0x3C3`** | 32B | 5.0Hz | `dat[2]` `uint8` | 배터리 표시 SOC (% · 0x2FA) | **`+0.934`** | `10.0 .. 222.0` | `0x9F5B` |
| B0 | **`0x2E9`** | 32B | 3.3Hz | `dat[2]` `uint8` | 배터리 표시 SOC (% · 0x2FA) | **`-0.927`** | `3.0 .. 9.0` | `0x9F5B` |
| B0 | **`0x41B`** | 16B | 4.0Hz | `dat[8]` `uint16_le` | 배터리 표시 SOC (% · 0x2FA) | **`-0.918`** | `1866.0 .. 5194.0` | `0x041D` |
| B0 | **`0x0F5`** | 32B | 50.2Hz | `dat[27]` `uint16_le` | 전방 선행차 거리 (m · 0x1A0) | **`-0.915`** | `0.0 .. 63736.0` | `0x9F5B` |
| B0 | **`0x330`** | 32B | 5.0Hz | `dat[8]` `uint16_le` | 배터리 표시 SOC (% · 0x2FA) | **`-0.912`** | `0.0 .. 1380.0` | `0x9F5B` |
| B0 | **`0x3D1`** | 32B | 5.0Hz | `dat[2]` `uint8` | 배터리 표시 SOC (% · 0x2FA) | **`+0.910`** | `23.0 .. 255.0` | `0x9F5B` |
| B0 | **`0x367`** | 32B | 5.0Hz | `dat[24]` `uint16_le` | 배터리 표시 SOC (% · 0x2FA) | **`-0.907`** | `16264.0 .. 42888.0` | `0x9F5B` |
| B0 | **`0x401`** | 32B | 8.0Hz | `dat[14]` `uint8` | 전방 선행차 거리 (m · 0x1A0) | **`+0.900`** | `0.0 .. 255.0` | `0x9F5B` |
| B0 | **`0x3E5`** | 24B | 32.3Hz | `dat[11]` `uint16_le` | 배터리 표시 SOC (% · 0x2FA) | **`+0.879`** | `24933.0 .. 26755.0` | `0x819D` |
| B0 | **`0x415`** | 32B | 1.0Hz | `dat[30]` `uint16_le` | 차속 (km/h · 0x0A0) | **`-0.874`** | `15616.0 .. 16425.0` | `0x9F5B` |
| B0 | **`0x357`** | 32B | 5.0Hz | `dat[16]` `uint8` | 전방 선행차 거리 (m · 0x1A0) | **`+0.865`** | `0.0 .. 255.0` | `0x9F5B` |
| B0 | **`0x416`** | 16B | 1.0Hz | `dat[10]` `uint16_le` | 차속 (km/h · 0x0A0) | **`-0.850`** | `15759.0 .. 16436.0` | `0x041D` |

## 4. 주차 5분 Bit-Diff 실험 최우선 후보 (바디·도어·벨트·패들·와이퍼 추정)

변동 바이트가 소수(`flag`/`event` 패턴)이고 저주기(`≤10Hz`)인 Bus 0 프레임들입니다. nTune Web(`:8080`) → **`CAN 분석` 탭 → 실시간 Bit-Diff 탐지기**로 정차 중 버튼/도어를 1개씩 조작하면 즉시 확정 해독됩니다.

| Bus | CAN ID | 길이 | 주기 | 변동 바이트 | 패턴 | CRC-16 | DBC / 추정명 |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| B0 | **`0x40D`** | 8B | 5.0Hz | 1/8B | `state_flags` | - | ECAN_UNK_0x40D |
| B0 | **`0x400`** | 8B | 5.3Hz | 1/8B | `state_flags` | - | ECAN_UNK_0x400 |
| B0 | **`0x3CA`** | 16B | 1.0Hz | 3/16B | `state_flags` | `0x041D` | ECAN_UNK_0x3CA |
| B0 | **`0x3F4`** | 8B | 1.0Hz | 3/8B | `state_flags` | - | ECAN_UNK_0x3F4 |
| B0 | **`0x3F5`** | 32B | 1.0Hz | 3/32B | `state_flags` | `0x9F5B` | ECAN_UNK_0x3F5 |
| B0 | **`0x430`** | 16B | 1.0Hz | 3/16B | `state_flags` | `0x041D` | ECAN_UNK_0x430 |
| B0 | **`0x448`** | 32B | 1.0Hz | 3/32B | `state_flags` | - | ECAN_UNK_0x448 |
| B0 | **`0x449`** | 32B | 1.0Hz | 3/32B | `state_flags` | - | ECAN_UNK_0x449 |
| B0 | **`0x321`** | 32B | 2.5Hz | 3/32B | `state_flags` | `0xAC6A` | ECAN_UNK_0x321 |
| B0 | **`0x12E`** | 32B | 3.3Hz | 3/32B | `state_flags` | `0x9F5B` | ECAN_UNK_0x12E |
| B0 | **`0x05A`** | 32B | 5.0Hz | 3/32B | `state_flags` | `0x9F5B` | ECAN_UNK_0x05A |
| B0 | **`0x216`** | 32B | 5.0Hz | 3/32B | `state_flags` | `0x9F5B` | EV4_BMS_AUX_216 |
| B0 | **`0x2BC`** | 24B | 5.0Hz | 3/24B | `state_flags` | `0x819D` | CAM_0x2bc |
| B0 | **`0x2FF`** | 8B | 5.0Hz | 3/8B | `state_flags` | `0x5F29` | ECAN_UNK_0x2FF |
| B0 | **`0x311`** | 16B | 5.0Hz | 3/16B | `state_flags` | `0x041D` | ECAN_UNK_0x311 |
| B0 | **`0x36B`** | 16B | 5.0Hz | 3/16B | `state_flags` | `0x041D` | ECAN_UNK_0x36B |
| B0 | **`0x37C`** | 8B | 5.0Hz | 3/8B | `state_flags` | - | ECAN_UNK_0x37C |
| B0 | **`0x385`** | 8B | 5.0Hz | 3/8B | `state_flags` | `0x5F29` | ECAN_UNK_0x385 |
| B0 | **`0x38A`** | 16B | 5.0Hz | 3/16B | `state_flags` | `0x041D` | ECAN_UNK_0x38A |
| B0 | **`0x3A4`** | 8B | 5.0Hz | 3/8B | `state_flags` | `0x5F29` | ECAN_UNK_0x3A4 |
| B0 | **`0x3D2`** | 32B | 5.0Hz | 3/32B | `state_flags` | `0x9F5B` | ECAN_UNK_0x3D2 |
| B0 | **`0x3D9`** | 32B | 5.0Hz | 3/32B | `state_flags` | `0x9F5B` | ECAN_UNK_0x3D9 |
| B0 | **`0x29A`** | 8B | 10.0Hz | 3/8B | `state_flags` | `0x5F29` | ECAN_UNK_0x29A |
| B0 | **`0x121`** | 24B | 0.1Hz | 4/24B | `event` | - | ECAN_UNK_0x121 |
| B0 | **`0x478`** | 8B | 0.1Hz | 4/8B | `event` | `0x5F29` | DRIVE_MODE |
| B0 | **`0x09D`** | 24B | 0.2Hz | 4/24B | `state_flags` | `0x819D` | ECAN_UNK_0x09D |
| B0 | **`0x116`** | 32B | 0.3Hz | 4/32B | `event` | `0x9F5B` | ECAN_UNK_0x116 |
| B0 | **`0x465`** | 8B | 0.5Hz | 4/8B | `event` | `0x5F29` | ECAN_UNK_0x465 |
| B0 | **`0x423`** | 16B | 1.0Hz | 4/16B | `state_flags` | `0x041D` | ECAN_UNK_0x423 |
| B0 | **`0x42F`** | 16B | 1.7Hz | 4/16B | `state_flags` | `0x041D` | ECAN_UNK_0x42F |

## 5. 카테고리별 전체 고유 원천 CAN ID 인벤토리

### 5-1. 파워트레인 · 구동 · 제동 (33종)

| Bus | CAN ID | 길이 | 주기 | 변동 | 상태 | CRC-16 | 명칭 · 설명 |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| B0 | `0x000` | 8B | 0.3Hz | 6/8 | `undecoded` | - | **ECAN_UNK_0x000** — 저주기/이벤트(0.3Hz) 동력·제동·섀시 제어 대역 미해독 프레임 |
| B0 | `0x035` | 32B | 50.2Hz | 21/32 | `decoded` | `0x9F5B` | **ACCELERATOR** — 가속 페달 개도(dat[5]) + EV4 변속 기어(dat[24]&7) · +2 카운터 스트라이드 |
| B0 | `0x05A` | 32B | 5.0Hz | 3/32 | `undecoded` | `0x9F5B` | **ECAN_UNK_0x05A** — 저주기/이벤트(5.0Hz) 동력·제동·섀시 제어 대역 미해독 프레임 |
| B0 | `0x060` | 32B | 100.4Hz | 10/32 | `decoded` | `0x9F5B` | **ESP_STATUS** — 브레이크 유압(0.1 bar/LSB) · AutoHold/SCC Hold 인터록 · TCS 상태 |
| B0 | `0x065` | 32B | 100.4Hz | 19/32 | `partial` | `0x9F5B` | **BRAKE** — IEB 제동·회생 협조 고속 프레임(100Hz, DBC 정의 · dat[25] 정밀차속 r=+1.000) |
| B0 | `0x06F` | 8B | 100.4Hz | 5/8 | `undecoded` | `0x5F29` | **ECAN_UNK_0x06F** — 고속(100.4Hz) 동력·제동·섀시 제어 대역 미해독 프레임 |
| B0 | `0x0BB` | 32B | 0.1Hz | 5/32 | `undecoded` | `0x9F5B` | **ECAN_UNK_0x0BB** — 저주기/이벤트(0.1Hz) 동력·제동·섀시 제어 대역 미해독 프레임 |
| B0 | `0x0BE` | 16B | 0.2Hz | 6/16 | `undecoded` | `0x041D` | **ECAN_UNK_0x0BE** — 저주기/이벤트(0.2Hz) 동력·제동·섀시 제어 대역 미해독 프레임 |
| B0 | `0x112` | 32B | 2.6Hz | 9/32 | `undecoded` | `0x9F5B` | **ECAN_UNK_0x112** — 저주기/이벤트(2.6Hz) 동력·제동·섀시 제어 대역 미해독 프레임 |
| B0 | `0x116` | 32B | 0.3Hz | 4/32 | `undecoded` | `0x9F5B` | **ECAN_UNK_0x116** — 저주기/이벤트(0.3Hz) 동력·제동·섀시 제어 대역 미해독 프레임 |
| B0 | `0x120` | 32B | 50.2Hz | 27/32 | `decoded` | `0x9F5B` | **EV4_MOTOR_RPM** — EV4 전륜 구동 모터 회전수(int16_le @ dat[3:5], 50Hz, CRC-16 ^ 0x9F5B · 91.24 RPM/(km/h) 고정 감속비 검증 · 후진 음수 → HUD Page 1·5 & 웹 배터리) |
| B0 | `0x121` | 24B | 0.1Hz | 4/24 | `undecoded` | - | **ECAN_UNK_0x121** — 저주기/이벤트(0.1Hz) 동력·제동·섀시 제어 대역 미해독 프레임 |
| B0 | `0x12E` | 32B | 3.3Hz | 3/32 | `undecoded` | `0x9F5B` | **ECAN_UNK_0x12E** — 저주기/이벤트(3.3Hz) 동력·제동·섀시 제어 대역 미해독 프레임 |
| B0 | `0x130` | 16B | 50.0Hz | 5/16 | `decoded` | `0x041D` | **GEAR_SHIFTER** — EV4 변속 레버 상태(50Hz · 주 기어는 0x035에서 판독) |
| B0 | `0x145` | 32B | 50.2Hz | 16/32 | `undecoded` | `0x9F5B` | **ECAN_UNK_0x145** — 고속(50.2Hz) 동력·제동·섀시 제어 대역 미해독 프레임 |
| B0 | `0x15B` | 8B | 50.2Hz | 6/8 | `undecoded` | `0x5F29` | **ECAN_UNK_0x15B** — 고속(50.2Hz) 동력·제동·섀시 제어 대역 미해독 프레임 |
| B0 | `0x15D` | 32B | 10.0Hz | 5/32 | `undecoded` | `0x9F5B` | **ECAN_UNK_0x15D** — 저주기/이벤트(10.0Hz) 동력·제동·섀시 제어 대역 미해독 프레임 |
| B0 | `0x170` | 16B | 50.2Hz | 10/16 | `undecoded` | `0x041D` | **ECAN_UNK_0x170** — 고속(50.2Hz) 동력·제동·섀시 제어 대역 미해독 프레임 |
| B0 | `0x171` | 32B | 10.0Hz | 15/32 | `undecoded` | `0x9F5B` | **ECAN_UNK_0x171** — 저주기/이벤트(10.0Hz) 동력·제동·섀시 제어 대역 미해독 프레임 |
| B0 | `0x172` | 16B | 10.0Hz | 6/16 | `undecoded` | `0x041D` | **ECAN_UNK_0x172** — 저주기/이벤트(10.0Hz) 동력·제동·섀시 제어 대역 미해독 프레임 |
| B0 | `0x175` | 24B | 50.2Hz | 13/24 | `decoded` | `0x819D` | **TCS** — 운전자 브레이크 · ACC_REQ/Enable · 브레이크등(회생 포함) · EPB |
| B0 | `0x19A` | 32B | 50.2Hz | 13/32 | `undecoded` | `0x9F5B` | **ECAN_UNK_0x19A** — 고속(50.2Hz) 동력·제동·섀시 제어 대역 미해독 프레임 |
| B0 | `0x1B0` | 32B | 50.2Hz | 22/32 | `undecoded` | `0x9F5B` | **ECAN_UNK_0x1B0** — 고속(50.2Hz) 동력·제동·섀시 제어 대역 미해독 프레임 |
| B0 | `0x1DB` | 32B | 10.0Hz | 30/32 | `candidate` | `0x9F5B` | **EV4_INV_CAND_1DB** — 고활성 10Hz 4연속 프레임(30/32B 동적) — 인버터/모터/열관리 상세 후보 |
| B0 | `0x1DC` | 32B | 10.0Hz | 30/32 | `candidate` | `0x9F5B` | **EV4_INV_CAND_1DC** — 고활성 10Hz 4연속 프레임(30/32B 동적) — 인버터/모터/열관리 상세 후보 |
| B0 | `0x1DD` | 32B | 10.0Hz | 30/32 | `candidate` | `0x9F5B` | **EV4_INV_CAND_1DD** — 고활성 10Hz 4연속 프레임(30/32B 동적) — 인버터/모터/열관리 상세 후보 |
| B0 | `0x1DE` | 32B | 10.0Hz | 30/32 | `candidate` | `0x9F5B` | **EV4_INV_CAND_1DE** — 고활성 10Hz 4연속 프레임(30/32B 동적) — 인버터/모터/열관리 상세 후보 |
| B0 | `0x241` | 32B | 5.0Hz | 28/32 | `correlated` | `0x9F5B` | **CORR_B0_0x241** — 자동 상관 발굴 후보: 차속 (km/h · 0x0A0)와 r=+0.999 (byte 28, uint16_le) |
| B0 | `0x2E0` | 32B | 5.0Hz | 13/32 | `decoded` | `0x9F5B` | **MANUAL_SPEED_LIMIT_ASSIST** — 수동 속도제한 보조(MSLA) 활성 상태 |
| B0 | `0x3D4` | 32B | 25.1Hz | 19/32 | `undecoded` | `0x9F5B` | **ECAN_UNK_0x3D4** — 고속(25.1Hz) 동력·제동·섀시 제어 대역 미해독 프레임 |
| B0 | `0x415` | 32B | 1.0Hz | 29/32 | `correlated` | `0x9F5B` | **CORR_B0_0x415** — 자동 상관 발굴 후보: 차속 (km/h · 0x0A0)와 r=-0.874 (byte 30, uint16_le) |
| B0 | `0x416` | 16B | 1.0Hz | 16/16 | `correlated` | `0x041D` | **CORR_B0_0x416** — 자동 상관 발굴 후보: 차속 (km/h · 0x0A0)와 r=-0.850 (byte 10, uint16_le) |
| B1 | `0x100` | 24B | 100.4Hz | 20/24 | `partial` | `0x819D` | **ACAN_ACCEL_BRAKE_ALT** — ACAN 고속 가감속·동역학 동기화 프레임(100Hz) |

### 5-2. 조향 · 섀시 · 동역학 (13종)

| Bus | CAN ID | 길이 | 주기 | 변동 | 상태 | CRC-16 | 명칭 · 설명 |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| B0 | `0x04A` | 32B | 100.4Hz | 17/32 | `decoded` | `0x9F5B` | **IMU_01_10ms** — 100Hz 4축 IMU(요레이트 · 횡/종 G · 롤레이트, EMA α=0.25) |
| B0 | `0x0A0` | 24B | 100.4Hz | 16/24 | `decoded` | `0x819D` | **WHEEL_SPEEDS** — 4륜 휠속도(0.03125 km/h) · 4륜 슬립 감지 · 후륜 회전방향(wheel_rollback) |
| B0 | `0x0EA` | 24B | 100.4Hz | 14/24 | `decoded` | `0x819D` | **MDPS** — EV4 주 조향각(EstStrAngl) · 운전자 토크(임계 300) · 조향 폴트 · Bus2 핸즈온 주입 |
| B0 | `0x125` | 16B | 100.4Hz | 7/16 | `decoded` | `0x041D` | **STEERING_SENSORS** — 스티어링 휠 각도 및 각속도(차분 부호 복원) |
| B0 | `0x207` | 16B | 5.0Hz | 12/16 | `undecoded` | `0x041D` | **ECAN_UNK_0x207** — 중주기(5.0Hz, 변동 12/16B) 차량 상태 미해독 프레임 |
| B0 | `0x252` | 24B | 5.8Hz | 12/24 | `undecoded` | - | **ECAN_UNK_0x252** — 중주기(5.8Hz, 변동 12/24B) 차량 상태 미해독 프레임 |
| B0 | `0x2AA` | 32B | 5.0Hz | 19/32 | `undecoded` | `0x9F5B` | **ECAN_UNK_0x2AA** — 중주기(5.0Hz, 변동 19/32B) 차량 상태 미해독 프레임 |
| B0 | `0x2B4` | 32B | 5.0Hz | 19/32 | `undecoded` | `0x9F5B` | **ECAN_UNK_0x2B4** — 중주기(5.0Hz, 변동 19/32B) 차량 상태 미해독 프레임 |
| B0 | `0x2D3` | 32B | 5.0Hz | 22/32 | `undecoded` | `0x9F5B` | **ECAN_UNK_0x2D3** — 중주기(5.0Hz, 변동 22/32B) 차량 상태 미해독 프레임 |
| B0 | `0x2D4` | 32B | 10.0Hz | 15/32 | `undecoded` | `0x9F5B` | **ECAN_UNK_0x2D4** — 중주기(10.0Hz, 변동 15/32B) 차량 상태 미해독 프레임 |
| B0 | `0x31A` | 32B | 1.0Hz | 21/32 | `correlated` | `0x9F5B` | **CORR_B0_0x31A** — 자동 상관 발굴 후보: 스티어링 조향각 (deg · 0x0EA)와 r=-0.975 (byte 9, uint16_le) |
| B0 | `0x3A0` | 16B | 5.0Hz | 12/16 | `decoded` | `0x041D` | **TPMS** — 4륜 타이어 공기압(PSI) → 외장 HUD 표시 및 저압(<31 PSI) 경고 ⚠️ Bus 0 (16B, 5Hz)=TPMS 4륜 공기압 vs Bus 1 (32B, 20Hz)=전방 레이더 헤더 |
| B0 | `0x3F0` | 32B | 1.0Hz | 8/32 | `correlated` | `0x9F5B` | **CORR_B0_0x3F0** — 자동 상관 발굴 후보: 스티어링 조향각 (deg · 0x0EA)와 r=-0.975 (byte 3, uint16_le) |

### 5-3. 레이더 · 카메라 · ADAS (116종)

| Bus | CAN ID | 길이 | 주기 | 변동 | 상태 | CRC-16 | 명칭 · 설명 |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| B0 | `0x0CB` | 24B | 9.0Hz | 6/24 | `decoded` | `0x819D` | **LFA_ALT** — EV4 각도조향 주 제어 명령(100Hz · 상한 176.7° · 토크게인) |
| B0 | `0x0F5` | 32B | 50.2Hz | 17/32 | `correlated` | `0x9F5B` | **CORR_B0_0x0F5** — 자동 상관 발굴 후보: 전방 선행차 거리 (m · 0x1A0)와 r=-0.915 (byte 27, uint16_le) |
| B0 | `0x11A` | 16B | 100.4Hz | 6/16 | `partial` | `0x041D` | **FR_CMR_01_10ms** — 전방 카메라 10ms 고속 동기화 프레임(100Hz) |
| B0 | `0x12A` | 16B | 9.0Hz | 10/16 | `decoded` | `0x041D` | **LFA** — 각도조향 시 보조 LFA 동기화 송신(100Hz) |
| B0 | `0x160` | 16B | 4.5Hz | 7/16 | `decoded` | `0x041D` | **ADRV_0x160** — 카메라 원천 ADAS 프레임 포워딩(50Hz) |
| B0 | `0x161` | 32B | 1.8Hz | 7/32 | `decoded` | `0x9F5B` | **CCNC_0x161** — 계기판 차선/모드 하이라이트(E2E 초록·차선 파랑·개입 주황) 제어 송신 |
| B0 | `0x162` | 32B | 1.8Hz | 20/32 | `decoded` | `0x9F5B` | **CCNC_0x162** — 계기판 선행차·코너차·표지판 포워딩 송신 |
| B0 | `0x165` | 24B | 50.2Hz | 11/24 | `decoded` | `0x819D` | **SPAS1** — SPAS2(0x16A) 50Hz CRC 페어 동기화(CRC-16 ^ 0x819D) ⚠️ Bus 0 (24B)=SPAS1 vs Bus 1 (16B)=ACAN 보조 |
| B0 | `0x16A` | 32B | 50.2Hz | 8/32 | `decoded` | `0x9F5B` | **SPAS2** — ATC·자동추월 무충돌 자동 깜빡이 송신(dat[16]=0x60/0x80, CRC ^ 0x9F5B) |
| B0 | `0x180` | 8B | 50.2Hz | 3/8 | `partial` | `0x5F29` | **CAM_0x180** — 카메라 보조 상태(50Hz, DBC 정의) |
| B0 | `0x185` | 8B | 50.2Hz | 3/8 | `partial` | `0x5F29` | **CAM_0x185** — 카메라 보조 상태(50Hz, DBC 정의) |
| B0 | `0x1A0` | 32B | 4.5Hz | 10/32 | `decoded` | `0x9F5B` | **SCC_CONTROL** — SCC2 종방향 가감속·정차(StopReq)·오토회생 패스스루 송신(50Hz) |
| B0 | `0x1B5` | 32B | 20.1Hz | 23/32 | `decoded` | `0x9F5B` | **FR_CMR_03_50ms** — 전방 카메라 좌/우 차선 인식 품질(0~7) 및 이탈 상태 |
| B0 | `0x1BA` | 24B | 1.8Hz | 10/24 | `decoded` | `0x819D` | **ADAS_CMD_50_50ms** — 순정 후측방 경보(BSD) ECAN 측 프레임 |
| B0 | `0x1DA` | 32B | 0.1Hz | 5/32 | `partial` | - | **ADRV_0x1da** — ADAS 보조 설정/상태(1Hz, 카메라 원천 포워딩) |
| B0 | `0x1E0` | 16B | 1.8Hz | 4/16 | `decoded` | `0x041D` | **LFAHDA_CLUSTER** — 계기판 HDA/LFA 아이콘 표시 및 핸즈오프 팝업/경고음 억제 |
| B0 | `0x1E5` | 16B | 1.8Hz | 7/16 | `decoded` | `0x041D` | **BLINDSPOTS_FRONT_CORNER_1** — 좌/우 전측방 BSD 인디케이터(dat[13] bit4/bit3) |
| B0 | `0x1EA` | 32B | 1.8Hz | 7/32 | `decoded` | `0x9F5B` | **ADRV_0x1ea** — 계기판 차선변경 애니메이션·곡률·코너 감지 포워딩 송신 |
| B0 | `0x200` | 8B | 1.8Hz | 6/8 | `decoded` | `0x5F29` | **ADRV_0x200** — 계기판 차간거리 단계(TauGapSet 1~4) 동기화 |
| B0 | `0x2BA` | 32B | 25.1Hz | 27/32 | `decoded` | `0x9F5B` | **FR_CMR_04_40ms** — 순정 조도/야간 센서(IFSref_ILLAmbtSta >= 1 → HUD 다크 자동전환) |
| B0 | `0x2BC` | 24B | 5.0Hz | 3/24 | `partial` | `0x819D` | **CAM_0x2bc** — 카메라 보조 상태(5Hz, DBC 정의) |
| B0 | `0x345` | 8B | 0.5Hz | 5/8 | `partial` | - | **ADRV_0x345** — ADAS 보조 상태(5Hz, 카메라 원천 포워딩) |
| B0 | `0x357` | 32B | 5.0Hz | 10/32 | `correlated` | `0x9F5B` | **CORR_B0_0x357** — 자동 상관 발굴 후보: 전방 선행차 거리 (m · 0x1A0)와 r=+0.865 (byte 16, uint8) |
| B0 | `0x36A` | 16B | 20.1Hz | 4/16 | `partial` | `0x041D` | **BLINDSPOTS_FRONT_CORNER_2** — 전측방 코너 사각지대 보조(20Hz) |
| B0 | `0x401` | 32B | 8.0Hz | 11/32 | `correlated` | `0x9F5B` | **CORR_B0_0x401** — 자동 상관 발굴 후보: 전방 선행차 거리 (m · 0x1A0)와 r=+0.900 (byte 14, uint8) |
| B1 | `0x110` | 32B | 100.4Hz | 22/32 | `partial` | `0x9F5B` | **ACAN_LKAS_ALT** — ACAN 고속 조향/LKAS 동기화 프레임(100Hz) |
| B1 | `0x165` | 16B | 50.2Hz | 7/16 | `partial` | `0x041D` | **ACAN_AUX_165** — ACAN 16B 보조 프레임(50Hz · Bus 0 24B SPAS1과 무관) ⚠️ Bus 0 (24B)=SPAS1 vs Bus 1 (16B)=ACAN 보조 |
| B1 | `0x230` | 16B | 33.5Hz | 8/16 | `partial` | `0x041D` | **CORNER_RADAR_HDR** — 코너 레이더 스캔 헤더/상태 프레임(33.4Hz) |
| B1 | `0x235` | 32B | 33.5Hz | 30/32 | `decoded` | `0x9F5B` | **CORNER_RADAR_TRK_00** — 코너 레이더 다중 트랙 #0 (33.4Hz · d_rel/y_rel/v_rel · 오차 +0.10m/0.00m/s) ⚠️ Bus 0 (32B, 5Hz)=BMS 팩전압·SOC vs Bus 1 (32B, 33.4Hz)=코너 레이더 #0 |
| B1 | `0x236` | 32B | 33.5Hz | 24/32 | `decoded` | `0x9F5B` | **CORNER_RADAR_TRK_01** — 코너 레이더 다중 트랙 #1 (33.4Hz · d_rel/y_rel/v_rel · 오차 +0.10m/0.00m/s) |
| B1 | `0x237` | 32B | 33.5Hz | 24/32 | `decoded` | `0x9F5B` | **CORNER_RADAR_TRK_02** — 코너 레이더 다중 트랙 #2 (33.4Hz · d_rel/y_rel/v_rel · 오차 +0.10m/0.00m/s) |
| B1 | `0x238` | 32B | 33.5Hz | 24/32 | `decoded` | `0x9F5B` | **CORNER_RADAR_TRK_03** — 코너 레이더 다중 트랙 #3 (33.4Hz · d_rel/y_rel/v_rel · 오차 +0.10m/0.00m/s) |
| B1 | `0x239` | 32B | 33.5Hz | 24/32 | `decoded` | `0x9F5B` | **CORNER_RADAR_TRK_04** — 코너 레이더 다중 트랙 #4 (33.4Hz · d_rel/y_rel/v_rel · 오차 +0.10m/0.00m/s) |
| B1 | `0x23A` | 32B | 33.5Hz | 24/32 | `decoded` | `0x9F5B` | **CORNER_RADAR_TRK_05** — 코너 레이더 다중 트랙 #5 (33.4Hz · d_rel/y_rel/v_rel · 오차 +0.10m/0.00m/s) |
| B1 | `0x23B` | 32B | 33.5Hz | 24/32 | `decoded` | `0x9F5B` | **CORNER_RADAR_TRK_06** — 코너 레이더 다중 트랙 #6 (33.4Hz · d_rel/y_rel/v_rel · 오차 +0.10m/0.00m/s) |
| B1 | `0x23C` | 32B | 33.5Hz | 24/32 | `decoded` | `0x9F5B` | **CORNER_RADAR_TRK_07** — 코너 레이더 다중 트랙 #7 (33.4Hz · d_rel/y_rel/v_rel · 오차 +0.10m/0.00m/s) |
| B1 | `0x23D` | 32B | 33.5Hz | 24/32 | `decoded` | `0x9F5B` | **CORNER_RADAR_TRK_08** — 코너 레이더 다중 트랙 #8 (33.4Hz · d_rel/y_rel/v_rel · 오차 +0.10m/0.00m/s) |
| B1 | `0x23E` | 32B | 33.5Hz | 24/32 | `decoded` | `0x9F5B` | **CORNER_RADAR_TRK_09** — 코너 레이더 다중 트랙 #9 (33.4Hz · d_rel/y_rel/v_rel · 오차 +0.10m/0.00m/s) |
| B1 | `0x23F` | 32B | 33.5Hz | 24/32 | `decoded` | `0x9F5B` | **CORNER_RADAR_TRK_10** — 코너 레이더 다중 트랙 #10 (33.4Hz · d_rel/y_rel/v_rel · 오차 +0.10m/0.00m/s) |
| B1 | `0x240` | 32B | 33.5Hz | 24/32 | `decoded` | `0x9F5B` | **CORNER_RADAR_TRK_11** — 코너 레이더 다중 트랙 #11 (33.4Hz · d_rel/y_rel/v_rel · 오차 +0.10m/0.00m/s) |
| B1 | `0x241` | 32B | 33.5Hz | 24/32 | `decoded` | `0x9F5B` | **CORNER_RADAR_TRK_12** — 코너 레이더 다중 트랙 #12 (33.4Hz · d_rel/y_rel/v_rel · 오차 +0.10m/0.00m/s) |
| B1 | `0x242` | 32B | 33.5Hz | 24/32 | `decoded` | `0x9F5B` | **CORNER_RADAR_TRK_13** — 코너 레이더 다중 트랙 #13 (33.4Hz · d_rel/y_rel/v_rel · 오차 +0.10m/0.00m/s) |
| B1 | `0x243` | 32B | 33.5Hz | 24/32 | `decoded` | `0x9F5B` | **CORNER_RADAR_TRK_14** — 코너 레이더 다중 트랙 #14 (33.4Hz · d_rel/y_rel/v_rel · 오차 +0.10m/0.00m/s) |
| B1 | `0x244` | 32B | 33.5Hz | 24/32 | `decoded` | `0x9F5B` | **CORNER_RADAR_TRK_15** — 코너 레이더 다중 트랙 #15 (33.4Hz · d_rel/y_rel/v_rel · 오차 +0.10m/0.00m/s) |
| B1 | `0x245` | 32B | 33.5Hz | 24/32 | `decoded` | `0x9F5B` | **CORNER_RADAR_TRK_16** — 코너 레이더 다중 트랙 #16 (33.4Hz · d_rel/y_rel/v_rel · 오차 +0.10m/0.00m/s) |
| B1 | `0x246` | 32B | 33.5Hz | 22/32 | `decoded` | `0x9F5B` | **CORNER_RADAR_TRK_17** — 코너 레이더 다중 트랙 #17 (33.4Hz · d_rel/y_rel/v_rel · 오차 +0.10m/0.00m/s) |
| B1 | `0x247` | 32B | 33.5Hz | 3/32 | `decoded` | `0x9F5B` | **CORNER_RADAR_TRK_18** — 코너 레이더 다중 트랙 #18 (33.4Hz · d_rel/y_rel/v_rel · 오차 +0.10m/0.00m/s) |
| B1 | `0x248` | 32B | 33.5Hz | 3/32 | `decoded` | `0x9F5B` | **CORNER_RADAR_TRK_19** — 코너 레이더 다중 트랙 #19 (33.4Hz · d_rel/y_rel/v_rel · 오차 +0.10m/0.00m/s) |
| B1 | `0x2F0` | 8B | 100.4Hz | 7/8 | `partial` | - | **ACAN_SYNC_2F0** — ACAN 100Hz 8B 고속 동기화 프레임 |
| B1 | `0x360` | 32B | 20.1Hz | 23/32 | `partial` | `0x9F5B` | **CAM_LANE_POLY_360** — 전방 카메라 차선 다항식 클러스터(20Hz, 32B) |
| B1 | `0x361` | 32B | 20.1Hz | 23/32 | `partial` | `0x9F5B` | **CAM_LANE_POLY_361** — 전방 카메라 차선 다항식 클러스터(20Hz, 32B) |
| B1 | `0x362` | 32B | 20.1Hz | 24/32 | `decoded` | `0x9F5B` | **CAM_0x362** — 1순위 한국 차선 타입(점선/실선/경계)·색상(흰/황/파란 버스전용차로)·신뢰도(20Hz) |
| B1 | `0x363` | 32B | 20.1Hz | 23/32 | `partial` | `0x9F5B` | **CAM_LANE_POLY_363** — 전방 카메라 차선 다항식(32B 20Hz · Bus 0 16B ADASIS와 분리) ⚠️ Bus 0 (16B, 10Hz)=ADASIS POSITION vs Bus 1 (32B, 20Hz)=카메라 차선 다항식 |
| B1 | `0x364` | 32B | 20.1Hz | 23/32 | `partial` | `0x9F5B` | **CAM_LANE_POLY_364** — 전방 카메라 차선 다항식(32B 20Hz · Bus 0 16B HDA_INFO와 분리) ⚠️ Bus 0 (16B, 5Hz)=ADASIS HDA_INFO vs Bus 1 (32B, 20Hz)=카메라 차선 다항식 |
| B1 | `0x395` | 32B | 20.1Hz | 10/32 | `partial` | `0x9F5B` | **ACAN_ADAS_395** — ACAN 레이더/카메라 보조 상태(20Hz, 32B) |
| B1 | `0x3A0` | 32B | 20.1Hz | 29/32 | `partial` | `0x9F5B` | **FRONT_RADAR_HDR** — 전방 레이더 스캔 헤더(32B 20Hz · Bus 0 16B TPMS와 분리) ⚠️ Bus 0 (16B, 5Hz)=TPMS 4륜 공기압 vs Bus 1 (32B, 20Hz)=전방 레이더 헤더 |
| B1 | `0x3A5` | 24B | 20.1Hz | 24/24 | `decoded` | `0x819D` | **FRONT_RADAR_TRK_00** — 전방 레이더 다중 트랙 #0 (20Hz · d_rel/y_rel/v_rel · 오차 -0.10m/0.00m/s) |
| B1 | `0x3A6` | 24B | 20.1Hz | 24/24 | `decoded` | `0x819D` | **FRONT_RADAR_TRK_01** — 전방 레이더 다중 트랙 #1 (20Hz · d_rel/y_rel/v_rel · 오차 -0.10m/0.00m/s) |
| B1 | `0x3A7` | 24B | 20.1Hz | 24/24 | `decoded` | `0x819D` | **FRONT_RADAR_TRK_02** — 전방 레이더 다중 트랙 #2 (20Hz · d_rel/y_rel/v_rel · 오차 -0.10m/0.00m/s) |
| B1 | `0x3A8` | 24B | 20.1Hz | 24/24 | `decoded` | `0x819D` | **FRONT_RADAR_TRK_03** — 전방 레이더 다중 트랙 #3 (20Hz · d_rel/y_rel/v_rel · 오차 -0.10m/0.00m/s) |
| B1 | `0x3A9` | 24B | 20.1Hz | 24/24 | `decoded` | `0x819D` | **FRONT_RADAR_TRK_04** — 전방 레이더 다중 트랙 #4 (20Hz · d_rel/y_rel/v_rel · 오차 -0.10m/0.00m/s) |
| B1 | `0x3AA` | 24B | 20.1Hz | 24/24 | `decoded` | `0x819D` | **FRONT_RADAR_TRK_05** — 전방 레이더 다중 트랙 #5 (20Hz · d_rel/y_rel/v_rel · 오차 -0.10m/0.00m/s) |
| B1 | `0x3AB` | 24B | 20.1Hz | 24/24 | `decoded` | `0x819D` | **FRONT_RADAR_TRK_06** — 전방 레이더 다중 트랙 #6 (20Hz · d_rel/y_rel/v_rel · 오차 -0.10m/0.00m/s) |
| B1 | `0x3AC` | 24B | 20.1Hz | 24/24 | `decoded` | `0x819D` | **FRONT_RADAR_TRK_07** — 전방 레이더 다중 트랙 #7 (20Hz · d_rel/y_rel/v_rel · 오차 -0.10m/0.00m/s) |
| B1 | `0x3AD` | 24B | 20.1Hz | 24/24 | `decoded` | `0x819D` | **FRONT_RADAR_TRK_08** — 전방 레이더 다중 트랙 #8 (20Hz · d_rel/y_rel/v_rel · 오차 -0.10m/0.00m/s) |
| B1 | `0x3AE` | 24B | 20.1Hz | 24/24 | `decoded` | `0x819D` | **FRONT_RADAR_TRK_09** — 전방 레이더 다중 트랙 #9 (20Hz · d_rel/y_rel/v_rel · 오차 -0.10m/0.00m/s) |
| B1 | `0x3AF` | 24B | 20.1Hz | 24/24 | `decoded` | `0x819D` | **FRONT_RADAR_TRK_10** — 전방 레이더 다중 트랙 #10 (20Hz · d_rel/y_rel/v_rel · 오차 -0.10m/0.00m/s) |
| B1 | `0x3B0` | 24B | 20.1Hz | 24/24 | `decoded` | `0x819D` | **FRONT_RADAR_TRK_11** — 전방 레이더 다중 트랙 #11 (20Hz · d_rel/y_rel/v_rel · 오차 -0.10m/0.00m/s) |
| B1 | `0x3B1` | 24B | 20.1Hz | 24/24 | `decoded` | `0x819D` | **FRONT_RADAR_TRK_12** — 전방 레이더 다중 트랙 #12 (20Hz · d_rel/y_rel/v_rel · 오차 -0.10m/0.00m/s) |
| B1 | `0x3B2` | 24B | 20.1Hz | 24/24 | `decoded` | `0x819D` | **FRONT_RADAR_TRK_13** — 전방 레이더 다중 트랙 #13 (20Hz · d_rel/y_rel/v_rel · 오차 -0.10m/0.00m/s) |
| B1 | `0x3B3` | 24B | 20.1Hz | 23/24 | `decoded` | `0x819D` | **FRONT_RADAR_TRK_14** — 전방 레이더 다중 트랙 #14 (20Hz · d_rel/y_rel/v_rel · 오차 -0.10m/0.00m/s) |
| B1 | `0x3B4` | 24B | 20.1Hz | 24/24 | `decoded` | `0x819D` | **FRONT_RADAR_TRK_15** — 전방 레이더 다중 트랙 #15 (20Hz · d_rel/y_rel/v_rel · 오차 -0.10m/0.00m/s) |
| B1 | `0x3B5` | 24B | 20.1Hz | 24/24 | `decoded` | `0x819D` | **FRONT_RADAR_TRK_16** — 전방 레이더 다중 트랙 #16 (20Hz · d_rel/y_rel/v_rel · 오차 -0.10m/0.00m/s) |
| B1 | `0x3B6` | 24B | 20.1Hz | 24/24 | `decoded` | `0x819D` | **FRONT_RADAR_TRK_17** — 전방 레이더 다중 트랙 #17 (20Hz · d_rel/y_rel/v_rel · 오차 -0.10m/0.00m/s) |
| B1 | `0x3B7` | 24B | 20.1Hz | 24/24 | `decoded` | `0x819D` | **FRONT_RADAR_TRK_18** — 전방 레이더 다중 트랙 #18 (20Hz · d_rel/y_rel/v_rel · 오차 -0.10m/0.00m/s) |
| B1 | `0x3B8` | 24B | 20.1Hz | 23/24 | `decoded` | `0x819D` | **FRONT_RADAR_TRK_19** — 전방 레이더 다중 트랙 #19 (20Hz · d_rel/y_rel/v_rel · 오차 -0.10m/0.00m/s) |
| B1 | `0x3B9` | 24B | 20.1Hz | 23/24 | `decoded` | `0x819D` | **FRONT_RADAR_TRK_20** — 전방 레이더 다중 트랙 #20 (20Hz · d_rel/y_rel/v_rel · 오차 -0.10m/0.00m/s) |
| B1 | `0x3BA` | 24B | 20.1Hz | 23/24 | `decoded` | `0x819D` | **FRONT_RADAR_TRK_21** — 전방 레이더 다중 트랙 #21 (20Hz · d_rel/y_rel/v_rel · 오차 -0.10m/0.00m/s) |
| B1 | `0x3BB` | 24B | 20.1Hz | 24/24 | `decoded` | `0x819D` | **FRONT_RADAR_TRK_22** — 전방 레이더 다중 트랙 #22 (20Hz · d_rel/y_rel/v_rel · 오차 -0.10m/0.00m/s) |
| B1 | `0x3BC` | 24B | 20.1Hz | 23/24 | `decoded` | `0x819D` | **FRONT_RADAR_TRK_23** — 전방 레이더 다중 트랙 #23 (20Hz · d_rel/y_rel/v_rel · 오차 -0.10m/0.00m/s) |
| B1 | `0x3BD` | 24B | 20.1Hz | 23/24 | `decoded` | `0x819D` | **FRONT_RADAR_TRK_24** — 전방 레이더 다중 트랙 #24 (20Hz · d_rel/y_rel/v_rel · 오차 -0.10m/0.00m/s) |
| B1 | `0x3BE` | 24B | 20.1Hz | 23/24 | `decoded` | `0x819D` | **FRONT_RADAR_TRK_25** — 전방 레이더 다중 트랙 #25 (20Hz · d_rel/y_rel/v_rel · 오차 -0.10m/0.00m/s) |
| B1 | `0x3BF` | 24B | 20.1Hz | 23/24 | `decoded` | `0x819D` | **FRONT_RADAR_TRK_26** — 전방 레이더 다중 트랙 #26 (20Hz · d_rel/y_rel/v_rel · 오차 -0.10m/0.00m/s) |
| B1 | `0x3C0` | 24B | 20.1Hz | 23/24 | `decoded` | `0x819D` | **FRONT_RADAR_TRK_27** — 전방 레이더 다중 트랙 #27 (20Hz · d_rel/y_rel/v_rel · 오차 -0.10m/0.00m/s) |
| B1 | `0x3C1` | 24B | 20.1Hz | 23/24 | `decoded` | `0x819D` | **FRONT_RADAR_TRK_28** — 전방 레이더 다중 트랙 #28 (20Hz · d_rel/y_rel/v_rel · 오차 -0.10m/0.00m/s) ⚠️ Bus 0 (24B, 5Hz)=BLINKER_STALKS vs Bus 1 (24B, 20Hz)=전방 레이더 #28 |
| B1 | `0x3C2` | 24B | 20.1Hz | 23/24 | `decoded` | `0x819D` | **FRONT_RADAR_TRK_29** — 전방 레이더 다중 트랙 #29 (20Hz · d_rel/y_rel/v_rel · 오차 -0.10m/0.00m/s) |
| B1 | `0x3C3` | 24B | 20.1Hz | 22/24 | `decoded` | `0x819D` | **FRONT_RADAR_TRK_30** — 전방 레이더 다중 트랙 #30 (20Hz · d_rel/y_rel/v_rel · 오차 -0.10m/0.00m/s) |
| B1 | `0x3C4` | 24B | 20.1Hz | 23/24 | `decoded` | `0x819D` | **FRONT_RADAR_TRK_31** — 전방 레이더 다중 트랙 #31 (20Hz · d_rel/y_rel/v_rel · 오차 -0.10m/0.00m/s) |
| B1 | `0x3D0` | 32B | 20.1Hz | 31/32 | `candidate` | `0x9F5B` | **RADAR_FREESPACE_CAND_0** — 전방 레이더/퓨전 프리 스페이스·가드레일 배열 후보 #0 (20Hz, 31/32B 동적) |
| B1 | `0x3D1` | 32B | 20.1Hz | 31/32 | `candidate` | `0x9F5B` | **RADAR_FREESPACE_CAND_1** — 전방 레이더/퓨전 프리 스페이스·가드레일 배열 후보 #1 (20Hz, 31/32B 동적) |
| B1 | `0x3D2` | 32B | 20.1Hz | 31/32 | `candidate` | `0x9F5B` | **RADAR_FREESPACE_CAND_2** — 전방 레이더/퓨전 프리 스페이스·가드레일 배열 후보 #2 (20Hz, 31/32B 동적) |
| B1 | `0x3D3` | 32B | 20.1Hz | 31/32 | `candidate` | `0x9F5B` | **RADAR_FREESPACE_CAND_3** — 전방 레이더/퓨전 프리 스페이스·가드레일 배열 후보 #3 (20Hz, 31/32B 동적) |
| B1 | `0x3D4` | 32B | 20.1Hz | 19/32 | `candidate` | `0x9F5B` | **RADAR_FREESPACE_CAND_4** — 전방 레이더/퓨전 프리 스페이스·가드레일 배열 후보 #4 (20Hz, 31/32B 동적) |
| B1 | `0x500` | 16B | 5.0Hz | 7/16 | `partial` | `0x041D` | **ACAN_STATUS_500** — ACAN 저주기 상태 프레임(5Hz, 16B) |
| B2 | `0x0CB` | 24B | 100.4Hz | 7/24 | `decoded` | `0x819D` | **LFA_ALT (CAM 원천)** — 순정 카메라 각도조향 원천(콤마 4가 재작성 후 Bus 0 송신) |
| B2 | `0x12A` | 16B | 100.4Hz | 11/16 | `decoded` | `0x041D` | **LFA (CAM 원천)** — 순정 카메라 LFA 원천(100Hz) |
| B2 | `0x160` | 16B | 50.2Hz | 7/16 | `decoded` | `0x041D` | **ADRV_0x160 (CAM)** — 순정 카메라 ADAS 상태(50Hz) |
| B2 | `0x161` | 32B | 20.1Hz | 21/32 | `decoded` | `0x9F5B` | **CCNC_0x161 (CAM)** — 2순위 차선 스타일(점/실선)·중앙선·HBA(20Hz) |
| B2 | `0x162` | 32B | 20.1Hz | 22/32 | `decoded` | `0x9F5B` | **CCNC_0x162 (CAM)** — 과속점멸·표지판·날씨·후측방 보조·센서가림 폴트(fault_das) |
| B2 | `0x18B` | 32B | 20.1Hz | 26/32 | `partial` | `0x9F5B` | **CAM_RAW_0x18B** — 순정 카메라 원천 ADAS 프레임(20Hz, 21/32B 변동) |
| B2 | `0x18C` | 32B | 20.1Hz | 24/32 | `partial` | `0x9F5B` | **CAM_RAW_0x18C** — 순정 카메라 원천 ADAS 프레임(20Hz) |
| B2 | `0x18D` | 32B | 20.1Hz | 4/32 | `partial` | `0x9F5B` | **CAM_RAW_0x18D** — 순정 카메라 원천 ADAS 프레임(20Hz) |
| B2 | `0x1A0` | 32B | 50.2Hz | 23/32 | `decoded` | `0x9F5B` | **SCC_CONTROL (CAM)** — 순정 카메라 SCC2 원천(50Hz · 선행차 Ground Truth · 재작성 후 Bus 0 송신) |
| B2 | `0x1BA` | 24B | 20.1Hz | 14/24 | `decoded` | `0x819D` | **ADAS_CMD_50 (CAM)** — 순정 후측방 경보(BSD) BCW_Lt/RtIndSta(20Hz) |
| B2 | `0x1BB` | 32B | 20.1Hz | 0/32 | `partial` | - | **CAM_RAW_0x1BB** — 순정 카메라 고정/상태 프레임(20Hz) |
| B2 | `0x1DA` | 32B | 1.0Hz | 5/32 | `partial` | `0x9F5B` | **ADRV_0x1da (CAM)** — 순정 카메라 저주기 상태(1Hz) |
| B2 | `0x1E0` | 16B | 20.1Hz | 6/16 | `decoded` | `0x041D` | **LFAHDA_CLUSTER (CAM)** — 순정 카메라 LFA/HDA 계기판 상태 원천(20Hz) |
| B2 | `0x1E5` | 16B | 20.1Hz | 9/16 | `decoded` | `0x041D` | **BLINDSPOTS_FRONT_CORNER_1 (CAM)** — 전측방 BSD 인디케이터(dat[13] bit4/bit3, 20Hz) |
| B2 | `0x1EA` | 32B | 20.1Hz | 23/32 | `decoded` | `0x9F5B` | **ADRV_0x1ea (CAM)** — 실차 현재/전체 차로(dat[15]) · 전측방(LF/RF) · 후측방(LR/RR 25~88m) 핵심 프레임 |
| B2 | `0x200` | 8B | 20.1Hz | 6/8 | `decoded` | `0x5F29` | **ADRV_0x200 (CAM)** — 순정 카메라 차간거리/보조 상태(20Hz) |
| B2 | `0x2D6` | 32B | 5.0Hz | 3/32 | `partial` | `0x9F5B` | **CAM_RAW_0x2D6** — 순정 카메라 원천 보조(5Hz) |
| B2 | `0x327` | 32B | 13.4Hz | 3/32 | `partial` | `0x9F5B` | **CAM_RAW_0x327** — 순정 카메라 원천 보조(13.3Hz) |
| B2 | `0x328` | 32B | 13.4Hz | 3/32 | `partial` | `0x9F5B` | **CAM_RAW_0x328** — 순정 카메라 원천 보조(13.3Hz) |
| B2 | `0x345` | 8B | 5.0Hz | 5/8 | `partial` | `0x5F29` | **ADRV_0x345 (CAM)** — 순정 카메라 ADAS 상태(5Hz) |
| B2 | `0x38C` | 32B | 5.0Hz | 5/32 | `partial` | `0x9F5B` | **CAM_RAW_0x38C** — 순정 카메라 원천 보조(5Hz) |
| B2 | `0x3BE` | 32B | 8.0Hz | 3/32 | `partial` | `0x9F5B` | **CAM_RAW_0x3BE** — 순정 카메라 원천 보조(8Hz) |

### 5-4. 내비 · ADASIS · TBT · TSR · GPS (17종)

| Bus | CAN ID | 길이 | 주기 | 변동 | 상태 | CRC-16 | 명칭 · 설명 |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| B0 | `0x084` | 24B | 0.2Hz | 5/24 | `undecoded` | `0x819D` | **ECAN_UNK_0x084** — ADASIS/내비 이벤트 대역(0x08x~0x09x) 미해독 프레임 |
| B0 | `0x08A` | 32B | 0.2Hz | 27/32 | `undecoded` | `0x9F5B` | **ECAN_UNK_0x08A** — ADASIS/내비 이벤트 대역(0x08x~0x09x) 미해독 프레임 |
| B0 | `0x08C` | 32B | 0.2Hz | 5/32 | `undecoded` | `0x9F5B` | **ECAN_UNK_0x08C** — ADASIS/내비 이벤트 대역(0x08x~0x09x) 미해독 프레임 |
| B0 | `0x090` | 32B | 10.0Hz | 10/32 | `undecoded` | `0x9F5B` | **ECAN_UNK_0x090** — ADASIS/내비 이벤트 대역(0x08x~0x09x) 미해독 프레임 |
| B0 | `0x092` | 16B | 0.3Hz | 9/16 | `undecoded` | `0x041D` | **ECAN_UNK_0x092** — ADASIS/내비 이벤트 대역(0x08x~0x09x) 미해독 프레임 |
| B0 | `0x093` | 24B | 0.4Hz | 19/24 | `decoded` | `0x819D` | **ADASIS_EVENT_093** — 전방 고정/이동/후방(0x321) 과속카메라 · 과속방지턱 · 스쿨존 프리뷰 |
| B0 | `0x094` | 32B | 11.9Hz | 27/32 | `decoded` | `0x9F5B` | **ADASIS_PROFILE_094** — 본선 도로 곡률(커브 사전 감속) · 구간단속 구간 길이/제한속도 |
| B0 | `0x098` | 16B | 1.8Hz | 11/16 | `decoded` | `0x041D` | **ADASIS_RAMP_098** — IC/JC 램프 곡률(램프 진입 전 사전 감속) |
| B0 | `0x099` | 24B | 0.8Hz | 17/24 | `decoded` | `0x819D` | **ADASIS_SEGMENT_099** — 선택 경로 상태(route_state) · 도로 등급 · 세그먼트 차선 수 |
| B0 | `0x09A` | 24B | 1.3Hz | 19/24 | `decoded` | `0x819D` | **ADASIS_STUB_09A** — 전방 분기/출구 스텁 거리·각도(무목적지 IC 안내 & 오진입 차단) |
| B0 | `0x09D` | 24B | 0.2Hz | 4/24 | `undecoded` | `0x819D` | **ECAN_UNK_0x09D** — ADASIS/내비 이벤트 대역(0x08x~0x09x) 미해독 프레임 |
| B0 | `0x1FA` | 32B | 10.0Hz | 13/32 | `decoded` | `0x9F5B` | **FR_CMR_02_100ms** — 전방카메라 ISLA/TSR 제한속도 · 결빙경고 · 어린이보호/보조표지 |
| B0 | `0x206` | 32B | 5.0Hz | 28/32 | `decoded` | `0x9F5B` | **CANFD_VEHICLE_GPS** — 차량 순정 CAN-FD GPS(위도·경도·헤딩·속도, 35m 프리징 감지) |
| B0 | `0x363` | 16B | 10.1Hz | 10/16 | `decoded` | `0x041D` | **ADASIS_POSITION_363** — ADASIS 경로 오프셋 · 구간단속 평균속도 · 지도 차선 수(16B 한정) ⚠️ Bus 0 (16B, 10Hz)=ADASIS POSITION vs Bus 1 (32B, 20Hz)=카메라 차선 다항식 |
| B0 | `0x364` | 16B | 5.2Hz | 10/16 | `decoded` | `0x041D` | **CANFD_HDA_INFO_364** — 도로등급 · 제한속도 · 터널 · 톨게이트 · 과속카메라 활성(MapSource==2) ⚠️ Bus 0 (16B, 5Hz)=ADASIS HDA_INFO vs Bus 1 (32B, 20Hz)=카메라 차선 다항식 |
| B0 | `0x380` | 8B | 5.0Hz | 8/8 | `partial` | - | **CANFD_NAVI_STATUS_380_B0** — ECAN 8B 내비 보조(구간단속은 Bus 1 24B 0x380 사용) ⚠️ Bus 0 (8B, 5Hz)=ECAN 내비 보조 vs Bus 1 (24B, 20Hz)=A-CAN 구간단속·스쿨존 |
| B1 | `0x380` | 24B | 20.1Hz | 11/24 | `decoded` | `0x819D` | **ACAN_TSR_SECTION_380** — A-CAN 구간단속(dat[10]==0x10) · 계기판 제한속도(dat[12], 스쿨존 30km/h) ⚠️ Bus 0 (8B, 5Hz)=ECAN 내비 보조 vs Bus 1 (24B, 20Hz)=A-CAN 구간단속·스쿨존 |

### 5-5. BMS · 고전압배터리 · 열관리 (25종)

| Bus | CAN ID | 길이 | 주기 | 변동 | 상태 | CRC-16 | 명칭 · 설명 |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| B0 | `0x055` | 32B | 2.0Hz | 7/32 | `decoded` | `0x9F5B` | **EV4_BMS_CELL_MINMAX** — 고전압 셀 최고/최저 전압(mV) → 셀 편차(ΔmV) 산출 |
| B0 | `0x150` | 32B | 5.0Hz | 16/32 | `decoded` | `0x9F5B` | **EV4_BMS_MOD_TEMPS** — 배터리 4모듈 개별 온도(int8 × 4, °C) |
| B0 | `0x1F5` | 32B | 5.0Hz | 13/32 | `correlated` | `0x9F5B` | **CORR_B0_0x1F5** — 자동 상관 발굴 후보: 배터리 표시 SOC (% · 0x2FA)와 r=-0.996 (byte 11, uint8) |
| B0 | `0x215` | 32B | 10.0Hz | 31/32 | `decoded` | `0x9F5B` | **EV4_BMS_93CELL_MUX** — 93개 개별 셀 전압 멀티플렉스(13셀×uint16 mV · DBC명 RADAR 오기 주의) ⚠️ Bus 0 (32B)=BMS 93셀 전압 (DBC명 RADAR_0x215 오기 주의) |
| B0 | `0x216` | 32B | 5.0Hz | 3/32 | `partial` | `0x9F5B` | **EV4_BMS_AUX_216** — BMS 인접 보조 프레임(5Hz, DBC명 RADAR_0x216) |
| B0 | `0x21A` | 32B | 1.0Hz | 17/32 | `decoded` | `0x9F5B` | **EV4_BMS_SOC_BACKUP1** — 표시 SOC 1차 백업 + 초기 1~3번 셀 전압 보강(1Hz) ⚠️ Bus 0 (32B)=BMS SOC 백업 (DBC명 RADAR_0x21a 오기 주의) |
| B0 | `0x225` | 16B | 10.0Hz | 8/16 | `partial` | `0x041D` | **EV4_BMS_EXT_225** — BMS 확장 모니터링 후보(10Hz, EV4_BATT_CAN_ADDRS 사전 등록) |
| B0 | `0x235` | 32B | 5.0Hz | 11/32 | `decoded` | `0x9F5B` | **EV4_BMS_PACK_V_SOC** — 고전압 팩 전압(0.1V) · BMS SOC(0.5%) · Bus1 코너레이더와 분리 ⚠️ Bus 0 (32B, 5Hz)=BMS 팩전압·SOC vs Bus 1 (32B, 33.4Hz)=코너 레이더 #0 |
| B0 | `0x255` | 32B | 5.0Hz | 17/32 | `partial` | `0x9F5B` | **EV4_BMS_EXT_255** — BMS 확장 모니터링 후보(5Hz, EV4_BATT_CAN_ADDRS 사전 등록) |
| B0 | `0x25A` | 32B | 5.0Hz | 15/32 | `correlated` | `0x9F5B` | **CORR_B0_0x25A** — 자동 상관 발굴 후보: 배터리 표시 SOC (% · 0x2FA)와 r=+0.966 (byte 12, uint16_le) |
| B0 | `0x2B5` | 32B | 10.0Hz | 27/32 | `decoded` | `0x9F5B` | **EV4_BMS_DTE** — 주행가능거리 DTE(km) → 예상 전비(km/kWh) 자동 산출 |
| B0 | `0x2C0` | 32B | 5.0Hz | 15/32 | `correlated` | `0x9F5B` | **CORR_B0_0x2C0** — 자동 상관 발굴 후보: 배터리 표시 SOC (% · 0x2FA)와 r=+0.958 (byte 25, int16_le) |
| B0 | `0x2E9` | 32B | 3.3Hz | 7/32 | `correlated` | `0x9F5B` | **CORR_B0_0x2E9** — 자동 상관 발굴 후보: 배터리 표시 SOC (% · 0x2FA)와 r=-0.927 (byte 2, uint8) |
| B0 | `0x2FA` | 32B | 5.0Hz | 17/32 | `decoded` | `0x9F5B` | **EV4_BMS_SOC_CURR_TEMP** — 표시 SOC 1순위(0.5%) · 팩 전류(0.1A) · 배터리 최저/최고 온도(°C) |
| B0 | `0x30A` | 32B | 5.0Hz | 11/32 | `correlated` | `0x9F5B` | **CORR_B0_0x30A** — 자동 상관 발굴 후보: 배터리 표시 SOC (% · 0x2FA)와 r=+0.967 (byte 26, uint8) |
| B0 | `0x320` | 32B | 5.0Hz | 9/32 | `decoded` | `0x9F5B` | **EV4_BMS_SOC_BACKUP2** — 표시 SOC 2차 백업(dat[7]×0.5%) |
| B0 | `0x325` | 32B | 5.0Hz | 14/32 | `correlated` | `0x9F5B` | **CORR_B0_0x325** — 자동 상관 발굴 후보: 배터리 표시 SOC (% · 0x2FA)와 r=-0.996 (byte 17, uint8) |
| B0 | `0x330` | 32B | 5.0Hz | 11/32 | `correlated` | `0x9F5B` | **CORR_B0_0x330** — 자동 상관 발굴 후보: 배터리 표시 SOC (% · 0x2FA)와 r=-0.912 (byte 8, uint16_le) |
| B0 | `0x360` | 32B | 5.0Hz | 14/32 | `correlated` | `0x9F5B` | **CORR_B0_0x360** — 자동 상관 발굴 후보: 배터리 평균 온도 (°C · 0x2FA)와 r=+0.981 (byte 5, uint16_le) |
| B0 | `0x367` | 32B | 5.0Hz | 32/32 | `correlated` | `0x9F5B` | **CORR_B0_0x367** — 자동 상관 발굴 후보: 배터리 표시 SOC (% · 0x2FA)와 r=-0.907 (byte 24, uint16_le) |
| B0 | `0x3C3` | 32B | 5.0Hz | 6/32 | `correlated` | `0x9F5B` | **CORR_B0_0x3C3** — 자동 상관 발굴 후보: 배터리 표시 SOC (% · 0x2FA)와 r=+0.934 (byte 2, uint8) |
| B0 | `0x3D1` | 32B | 5.0Hz | 5/32 | `correlated` | `0x9F5B` | **CORR_B0_0x3D1** — 자동 상관 발굴 후보: 배터리 표시 SOC (% · 0x2FA)와 r=+0.910 (byte 2, uint8) |
| B0 | `0x3E4` | 16B | 5.0Hz | 5/16 | `correlated` | `0x041D` | **CORR_B0_0x3E4** — 자동 상관 발굴 후보: 배터리 표시 SOC (% · 0x2FA)와 r=-0.939 (byte 2, uint8) |
| B0 | `0x3E5` | 24B | 32.3Hz | 15/24 | `correlated` | `0x819D` | **CORR_B0_0x3E5** — 자동 상관 발굴 후보: 배터리 표시 SOC (% · 0x2FA)와 r=+0.879 (byte 11, uint16_le) |
| B0 | `0x41B` | 16B | 4.0Hz | 16/16 | `correlated` | `0x041D` | **CORR_B0_0x41B** — 자동 상관 발굴 후보: 배터리 표시 SOC (% · 0x2FA)와 r=-0.918 (byte 8, uint16_le) |

### 5-6. 바디 · 스위치 · 운전자입력 (109종)

| Bus | CAN ID | 길이 | 주기 | 변동 | 상태 | CRC-16 | 명칭 · 설명 |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| B0 | `0x10B` | 16B | 25.1Hz | 4/16 | `decoded` | `0x041D` | **CRUISE_BUTTONS_ALT2** — EV4 주 물리 크루즈/LFA 버튼(CRC-16 검증 · Main=8/RES/SET/GAP/CANCEL) |
| B0 | `0x18B` | 32B | 1.8Hz | 3/32 | `undecoded` | `0x9F5B` | **ECAN_UNK_0x18B** — 저주기/이벤트(1.8Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x18C` | 32B | 1.8Hz | 3/32 | `undecoded` | `0x9F5B` | **ECAN_UNK_0x18C** — 저주기/이벤트(1.8Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x18D` | 32B | 1.8Hz | 4/32 | `undecoded` | `0x9F5B` | **ECAN_UNK_0x18D** — 저주기/이벤트(1.8Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x1AA` | 16B | 50.2Hz | 10/16 | `decoded` | `0x041D` | **CRUISE_BUTTONS_ALT** — 계기판 차속(CLU_SPEED) · 속도단위(km/h) · 버튼 카운터 |
| B0 | `0x1F0` | 16B | 20.1Hz | 5/16 | `undecoded` | `0x041D` | **ECAN_UNK_0x1F0** — 중주기(20.1Hz, 변동 5/16B) 차량 상태 미해독 프레임 |
| B0 | `0x205` | 24B | 5.0Hz | 4/24 | `undecoded` | `0x819D` | **ECAN_UNK_0x205** — 중주기(5.0Hz, 변동 4/24B) 차량 상태 미해독 프레임 |
| B0 | `0x208` | 16B | 5.0Hz | 6/16 | `undecoded` | `0x041D` | **ECAN_UNK_0x208** — 중주기(5.0Hz, 변동 6/16B) 차량 상태 미해독 프레임 |
| B0 | `0x20A` | 16B | 10.0Hz | 11/16 | `undecoded` | `0x041D` | **ECAN_UNK_0x20A** — 중주기(10.0Hz, 변동 11/16B) 차량 상태 미해독 프레임 |
| B0 | `0x242` | 16B | 5.0Hz | 10/16 | `undecoded` | `0x041D` | **ECAN_UNK_0x242** — 중주기(5.0Hz, 변동 10/16B) 차량 상태 미해독 프레임 |
| B0 | `0x257` | 24B | 5.0Hz | 6/24 | `undecoded` | - | **ECAN_UNK_0x257** — 중주기(5.0Hz, 변동 6/24B) 차량 상태 미해독 프레임 |
| B0 | `0x282` | 32B | 5.0Hz | 6/32 | `undecoded` | `0x9F5B` | **ECAN_UNK_0x282** — 중주기(5.0Hz, 변동 6/32B) 차량 상태 미해독 프레임 |
| B0 | `0x287` | 8B | 5.0Hz | 5/8 | `undecoded` | - | **ECAN_UNK_0x287** — 중주기(5.0Hz, 변동 5/8B) 차량 상태 미해독 프레임 |
| B0 | `0x288` | 8B | 5.0Hz | 4/8 | `undecoded` | `0x5F29` | **ECAN_UNK_0x288** — 중주기(5.0Hz, 변동 4/8B) 차량 상태 미해독 프레임 |
| B0 | `0x28E` | 24B | 1.7Hz | 21/24 | `undecoded` | `0x819D` | **ECAN_UNK_0x28E** — 저주기/이벤트(1.7Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x29A` | 8B | 10.0Hz | 3/8 | `undecoded` | `0x5F29` | **ECAN_UNK_0x29A** — 중주기(10.0Hz, 변동 3/8B) 차량 상태 미해독 프레임 |
| B0 | `0x29E` | 24B | 1.7Hz | 20/24 | `undecoded` | `0x819D` | **ECAN_UNK_0x29E** — 저주기/이벤트(1.7Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x2AE` | 16B | 5.0Hz | 6/16 | `undecoded` | `0x041D` | **ECAN_UNK_0x2AE** — 중주기(5.0Hz, 변동 6/16B) 차량 상태 미해독 프레임 |
| B0 | `0x2B0` | 32B | 5.0Hz | 8/32 | `undecoded` | `0x9F5B` | **ECAN_UNK_0x2B0** — 중주기(5.0Hz, 변동 8/32B) 차량 상태 미해독 프레임 |
| B0 | `0x2CC` | 16B | 5.0Hz | 4/16 | `undecoded` | `0x041D` | **ECAN_UNK_0x2CC** — 중주기(5.0Hz, 변동 4/16B) 차량 상태 미해독 프레임 |
| B0 | `0x2D5` | 32B | 5.0Hz | 5/32 | `undecoded` | `0x9F5B` | **ECAN_UNK_0x2D5** — 중주기(5.0Hz, 변동 5/32B) 차량 상태 미해독 프레임 |
| B0 | `0x2D6` | 32B | 0.5Hz | 3/32 | `undecoded` | - | **ECAN_UNK_0x2D6** — 저주기/이벤트(0.5Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x2DC` | 24B | 1.7Hz | 13/24 | `undecoded` | `0x819D` | **ECAN_UNK_0x2DC** — 저주기/이벤트(1.7Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x2E5` | 32B | 5.0Hz | 5/32 | `undecoded` | `0x9F5B` | **ECAN_UNK_0x2E5** — 중주기(5.0Hz, 변동 5/32B) 차량 상태 미해독 프레임 |
| B0 | `0x2F9` | 32B | 5.0Hz | 4/32 | `undecoded` | `0x9F5B` | **ECAN_UNK_0x2F9** — 중주기(5.0Hz, 변동 4/32B) 차량 상태 미해독 프레임 |
| B0 | `0x2FB` | 16B | 5.1Hz | 4/16 | `undecoded` | `0x041D` | **ECAN_UNK_0x2FB** — 중주기(5.1Hz, 변동 4/16B) 차량 상태 미해독 프레임 |
| B0 | `0x2FF` | 8B | 5.0Hz | 3/8 | `undecoded` | `0x5F29` | **ECAN_UNK_0x2FF** — 중주기(5.0Hz, 변동 3/8B) 차량 상태 미해독 프레임 |
| B0 | `0x301` | 8B | 5.0Hz | 8/8 | `undecoded` | `0x5F29` | **ECAN_UNK_0x301** — 중주기(5.0Hz, 변동 8/8B) 차량 상태 미해독 프레임 |
| B0 | `0x311` | 16B | 5.0Hz | 3/16 | `undecoded` | `0x041D` | **ECAN_UNK_0x311** — 중주기(5.0Hz, 변동 3/16B) 차량 상태 미해독 프레임 |
| B0 | `0x315` | 16B | 5.0Hz | 5/16 | `undecoded` | `0x041D` | **ECAN_UNK_0x315** — 중주기(5.0Hz, 변동 5/16B) 차량 상태 미해독 프레임 |
| B0 | `0x321` | 32B | 2.5Hz | 3/32 | `undecoded` | `0xAC6A` | **ECAN_UNK_0x321** — 저주기/이벤트(2.5Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x322` | 16B | 5.0Hz | 4/16 | `undecoded` | `0x041D` | **ECAN_UNK_0x322** — 중주기(5.0Hz, 변동 4/16B) 차량 상태 미해독 프레임 |
| B0 | `0x327` | 32B | 0.7Hz | 3/32 | `undecoded` | - | **ECAN_UNK_0x327** — 저주기/이벤트(0.7Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x328` | 32B | 0.7Hz | 3/32 | `undecoded` | - | **ECAN_UNK_0x328** — 저주기/이벤트(0.7Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x32B` | 32B | 5.1Hz | 6/32 | `undecoded` | `0x9F5B` | **ECAN_UNK_0x32B** — 중주기(5.1Hz, 변동 6/32B) 차량 상태 미해독 프레임 |
| B0 | `0x32D` | 32B | 5.2Hz | 5/32 | `undecoded` | `0x9F5B` | **ECAN_UNK_0x32D** — 중주기(5.2Hz, 변동 5/32B) 차량 상태 미해독 프레임 |
| B0 | `0x33A` | 32B | 5.0Hz | 6/32 | `undecoded` | `0x9F5B` | **ECAN_UNK_0x33A** — 중주기(5.0Hz, 변동 6/32B) 차량 상태 미해독 프레임 |
| B0 | `0x33D` | 24B | 5.2Hz | 4/24 | `undecoded` | `0x819D` | **ECAN_UNK_0x33D** — 중주기(5.2Hz, 변동 4/24B) 차량 상태 미해독 프레임 |
| B0 | `0x33E` | 24B | 5.2Hz | 4/24 | `undecoded` | `0x819D` | **ECAN_UNK_0x33E** — 중주기(5.2Hz, 변동 4/24B) 차량 상태 미해독 프레임 |
| B0 | `0x34A` | 32B | 1.0Hz | 22/32 | `undecoded` | `0x9F5B` | **ECAN_UNK_0x34A** — 저주기/이벤트(1.0Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x355` | 32B | 5.0Hz | 22/32 | `undecoded` | `0x9F5B` | **ECAN_UNK_0x355** — 저주기/이벤트(5.0Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x35A` | 16B | 6.3Hz | 6/16 | `undecoded` | `0x041D` | **ECAN_UNK_0x35A** — 저주기/이벤트(6.3Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x35B` | 16B | 6.2Hz | 6/16 | `undecoded` | `0x041D` | **ECAN_UNK_0x35B** — 저주기/이벤트(6.2Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x361` | 16B | 5.1Hz | 4/16 | `undecoded` | `0x041D` | **ECAN_UNK_0x361** — 저주기/이벤트(5.1Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x366` | 24B | 5.3Hz | 8/24 | `undecoded` | `0x819D` | **ECAN_UNK_0x366** — 저주기/이벤트(5.3Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x36B` | 16B | 5.0Hz | 3/16 | `undecoded` | `0x041D` | **ECAN_UNK_0x36B** — 저주기/이벤트(5.0Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x37C` | 8B | 5.0Hz | 3/8 | `undecoded` | - | **ECAN_UNK_0x37C** — 저주기/이벤트(5.0Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x37F` | 8B | 10.0Hz | 2/8 | `undecoded` | - | **ECAN_UNK_0x37F** — 저주기/이벤트(10.0Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x381` | 8B | 5.0Hz | 4/8 | `undecoded` | - | **ECAN_UNK_0x381** — 저주기/이벤트(5.0Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x382` | 8B | 5.1Hz | 6/8 | `undecoded` | - | **ECAN_UNK_0x382** — 저주기/이벤트(5.1Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x383` | 8B | 5.0Hz | 6/8 | `undecoded` | - | **ECAN_UNK_0x383** — 저주기/이벤트(5.0Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x384` | 8B | 5.1Hz | 7/8 | `undecoded` | - | **ECAN_UNK_0x384** — 저주기/이벤트(5.1Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x385` | 8B | 5.0Hz | 3/8 | `undecoded` | `0x5F29` | **ECAN_UNK_0x385** — 저주기/이벤트(5.0Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x38A` | 16B | 5.0Hz | 3/16 | `undecoded` | `0x041D` | **ECAN_UNK_0x38A** — 저주기/이벤트(5.0Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x38C` | 32B | 0.5Hz | 5/32 | `undecoded` | - | **ECAN_UNK_0x38C** — 저주기/이벤트(0.5Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x3A4` | 8B | 5.0Hz | 3/8 | `undecoded` | `0x5F29` | **ECAN_UNK_0x3A4** — 저주기/이벤트(5.0Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x3A6` | 24B | 5.0Hz | 6/24 | `undecoded` | `0x819D` | **ECAN_UNK_0x3A6** — 저주기/이벤트(5.0Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x3A8` | 8B | 1.7Hz | 8/8 | `undecoded` | - | **ECAN_UNK_0x3A8** — 저주기/이벤트(1.7Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x3A9` | 8B | 1.7Hz | 5/8 | `undecoded` | - | **ECAN_UNK_0x3A9** — 저주기/이벤트(1.7Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x3AC` | 8B | 1.7Hz | 5/8 | `undecoded` | - | **ECAN_UNK_0x3AC** — 저주기/이벤트(1.7Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x3AD` | 8B | 1.7Hz | 5/8 | `undecoded` | - | **ECAN_UNK_0x3AD** — 저주기/이벤트(1.7Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x3B0` | 8B | 5.0Hz | 4/8 | `undecoded` | - | **ECAN_UNK_0x3B0** — 저주기/이벤트(5.0Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x3B1` | 8B | 5.0Hz | 6/8 | `undecoded` | - | **ECAN_UNK_0x3B1** — 저주기/이벤트(5.0Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x3B2` | 8B | 5.0Hz | 8/8 | `undecoded` | - | **ECAN_UNK_0x3B2** — 저주기/이벤트(5.0Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x3B5` | 32B | 5.0Hz | 12/32 | `undecoded` | `0x9F5B` | **ECAN_UNK_0x3B5** — 저주기/이벤트(5.0Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x3BD` | 24B | 5.2Hz | 9/24 | `undecoded` | `0x819D` | **ECAN_UNK_0x3BD** — 저주기/이벤트(5.2Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x3BE` | 32B | 0.4Hz | 3/32 | `undecoded` | - | **ECAN_UNK_0x3BE** — 저주기/이벤트(0.4Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x3C1` | 24B | 5.0Hz | 4/24 | `decoded` | `0x819D` | **BLINKER_STALKS** — 방향지시등 스토크 보조 상태(5Hz · Bus1 레이더 #28과 분리) ⚠️ Bus 0 (24B, 5Hz)=BLINKER_STALKS vs Bus 1 (24B, 20Hz)=전방 레이더 #28 |
| B0 | `0x3CA` | 16B | 1.0Hz | 3/16 | `undecoded` | `0x041D` | **ECAN_UNK_0x3CA** — 저주기/이벤트(1.0Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x3D2` | 32B | 5.0Hz | 3/32 | `undecoded` | `0x9F5B` | **ECAN_UNK_0x3D2** — 저주기/이벤트(5.0Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x3D3` | 32B | 5.7Hz | 7/32 | `undecoded` | `0x9F5B` | **ECAN_UNK_0x3D3** — 저주기/이벤트(5.7Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x3D5` | 32B | 5.5Hz | 7/32 | `undecoded` | `0x9F5B` | **ECAN_UNK_0x3D5** — 저주기/이벤트(5.5Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x3D6` | 32B | 5.0Hz | 7/32 | `undecoded` | `0x9F5B` | **ECAN_UNK_0x3D6** — 저주기/이벤트(5.0Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x3D7` | 24B | 9.2Hz | 9/24 | `undecoded` | `0x819D` | **ECAN_UNK_0x3D7** — 저주기/이벤트(9.2Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x3D8` | 16B | 5.1Hz | 5/16 | `undecoded` | `0x041D` | **ECAN_UNK_0x3D8** — 저주기/이벤트(5.1Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x3D9` | 32B | 5.0Hz | 3/32 | `undecoded` | `0x9F5B` | **ECAN_UNK_0x3D9** — 저주기/이벤트(5.0Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x3DB` | 32B | 5.1Hz | 7/32 | `undecoded` | `0x9F5B` | **ECAN_UNK_0x3DB** — 저주기/이벤트(5.1Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x3E0` | 24B | 5.3Hz | 10/24 | `undecoded` | `0x819D` | **ECAN_UNK_0x3E0** — 저주기/이벤트(5.3Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x3E1` | 24B | 5.4Hz | 6/24 | `undecoded` | `0x819D` | **ECAN_UNK_0x3E1** — 저주기/이벤트(5.4Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x3E2` | 16B | 5.3Hz | 6/16 | `undecoded` | `0x041D` | **ECAN_UNK_0x3E2** — 저주기/이벤트(5.3Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x3E3` | 16B | 6.6Hz | 7/16 | `decoded` | `0x041D` | **BLINKERS_ALT** — EV4 물리 깜빡이 레버(dat[9]) + 외부 램프(dat[11]) 분리 프레임 |
| B0 | `0x3F4` | 8B | 1.0Hz | 3/8 | `undecoded` | - | **ECAN_UNK_0x3F4** — 저주기/이벤트(1.0Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x3F5` | 32B | 1.0Hz | 3/32 | `undecoded` | `0x9F5B` | **ECAN_UNK_0x3F5** — 저주기/이벤트(1.0Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x400` | 8B | 5.3Hz | 1/8 | `undecoded` | - | **ECAN_UNK_0x400** — 저주기/이벤트(5.3Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x402` | 32B | 9.6Hz | 9/32 | `undecoded` | `0x9F5B` | **ECAN_UNK_0x402** — 저주기/이벤트(9.6Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x404` | 24B | 5.3Hz | 5/24 | `undecoded` | `0x819D` | **ECAN_UNK_0x404** — 저주기/이벤트(5.3Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x409` | 8B | 1.7Hz | 8/8 | `undecoded` | - | **ECAN_UNK_0x409** — 저주기/이벤트(1.7Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x40D` | 8B | 5.0Hz | 1/8 | `undecoded` | - | **ECAN_UNK_0x40D** — 저주기/이벤트(5.0Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x417` | 32B | 1.0Hz | 31/32 | `undecoded` | `0x9F5B` | **ECAN_UNK_0x417** — 저주기/이벤트(1.0Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x418` | 32B | 1.0Hz | 28/32 | `undecoded` | `0x9F5B` | **ECAN_UNK_0x418** — 저주기/이벤트(1.0Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x41C` | 16B | 19.9Hz | 9/16 | `undecoded` | `0x041D` | **ECAN_UNK_0x41C** — 저주기/이벤트(19.9Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x420` | 16B | 1.0Hz | 5/16 | `undecoded` | `0x041D` | **ECAN_UNK_0x420** — 저주기/이벤트(1.0Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x423` | 16B | 1.0Hz | 4/16 | `undecoded` | `0x041D` | **ECAN_UNK_0x423** — 저주기/이벤트(1.0Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x427` | 8B | 5.0Hz | 6/8 | `undecoded` | - | **ECAN_UNK_0x427** — 저주기/이벤트(5.0Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x429` | 8B | 5.0Hz | 4/8 | `undecoded` | - | **ECAN_UNK_0x429** — 저주기/이벤트(5.0Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x42A` | 8B | 5.0Hz | 4/8 | `undecoded` | - | **ECAN_UNK_0x42A** — 저주기/이벤트(5.0Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x42F` | 16B | 1.7Hz | 4/16 | `undecoded` | `0x041D` | **ECAN_UNK_0x42F** — 저주기/이벤트(1.7Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x430` | 16B | 1.0Hz | 3/16 | `undecoded` | `0x041D` | **ECAN_UNK_0x430** — 저주기/이벤트(1.0Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x448` | 32B | 1.0Hz | 3/32 | `undecoded` | - | **ECAN_UNK_0x448** — 저주기/이벤트(1.0Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x449` | 32B | 1.0Hz | 3/32 | `undecoded` | - | **ECAN_UNK_0x449** — 저주기/이벤트(1.0Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x465` | 8B | 0.5Hz | 4/8 | `undecoded` | `0x5F29` | **ECAN_UNK_0x465** — 저주기/이벤트(0.5Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x472` | 8B | 5.1Hz | 5/8 | `undecoded` | `0x5F29` | **ECAN_UNK_0x472** — 저주기/이벤트(5.1Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x476` | 8B | 1.9Hz | 8/8 | `undecoded` | - | **ECAN_UNK_0x476** — 저주기/이벤트(1.9Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x477` | 8B | 1.7Hz | 5/8 | `undecoded` | - | **ECAN_UNK_0x477** — 저주기/이벤트(1.7Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x478` | 8B | 0.1Hz | 4/8 | `partial` | `0x5F29` | **DRIVE_MODE** — 주행 모드 버튼 누름/뗌 이벤트 펄스(CRC-16 ^ 0x5F29 · dat[2] 카운터 · dat[6]=0x01/0x02 누름 → 0x00 뗌) |
| B0 | `0x48A` | 16B | 1.0Hz | 5/16 | `undecoded` | `0x041D` | **ECAN_UNK_0x48A** — 저주기/이벤트(1.0Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x4C0` | 16B | 0.5Hz | 7/16 | `undecoded` | `0x041D` | **ECAN_UNK_0x4C0** — 저주기/이벤트(0.5Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x4EA` | 32B | 1.0Hz | 5/32 | `undecoded` | - | **ECAN_UNK_0x4EA** — 저주기/이벤트(1.0Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |
| B0 | `0x4FA` | 32B | 2.0Hz | 8/32 | `undecoded` | `0x9F5B` | **ECAN_UNK_0x4FA** — 저주기/이벤트(2.0Hz) 바디·스위치·편의장치 대역 미해독 프레임 (주차 Diff 추천) |

### 5-7. 진단(UDS) · 네트워크(NM) · 고정 (48종)

| Bus | CAN ID | 길이 | 주기 | 변동 | 상태 | CRC-16 | 명칭 · 설명 |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| B0 | `0x0C0` | 32B | 5.0Hz | 0/32 | `static` | - | **STATIC_B0_0x0C0** — 전체 주행 구간 변동 바이트 0 — 고정 설정/버전/미사용 패딩 프레임 |
| B0 | `0x0CC` | 16B | 2.0Hz | 0/16 | `static` | - | **STATIC_B0_0x0CC** — 전체 주행 구간 변동 바이트 0 — 고정 설정/버전/미사용 패딩 프레임 |
| B0 | `0x159` | 32B | 3.3Hz | 0/32 | `static` | - | **STATIC_B0_0x159** — 전체 주행 구간 변동 바이트 0 — 고정 설정/버전/미사용 패딩 프레임 |
| B0 | `0x1BB` | 32B | 20.1Hz | 0/32 | `static` | - | **STATIC_B0_0x1BB** — 전체 주행 구간 변동 바이트 0 — 고정 설정/버전/미사용 패딩 프레임 |
| B0 | `0x25D` | 32B | 5.0Hz | 0/32 | `static` | - | **STATIC_B0_0x25D** — 전체 주행 구간 변동 바이트 0 — 고정 설정/버전/미사용 패딩 프레임 |
| B0 | `0x27B` | 8B | 5.0Hz | 0/8 | `static` | - | **STATIC_B0_0x27B** — 전체 주행 구간 변동 바이트 0 — 고정 설정/버전/미사용 패딩 프레임 |
| B0 | `0x2E8` | 32B | 2.0Hz | 0/32 | `static` | - | **STATIC_B0_0x2E8** — 전체 주행 구간 변동 바이트 0 — 고정 설정/버전/미사용 패딩 프레임 |
| B0 | `0x30D` | 32B | 5.0Hz | 0/32 | `static` | - | **STATIC_B0_0x30D** — 전체 주행 구간 변동 바이트 0 — 고정 설정/버전/미사용 패딩 프레임 |
| B0 | `0x351` | 32B | 5.0Hz | 0/32 | `static` | - | **STATIC_B0_0x351** — 전체 주행 구간 변동 바이트 0 — 고정 설정/버전/미사용 패딩 프레임 |
| B0 | `0x352` | 32B | 5.0Hz | 0/32 | `static` | - | **STATIC_B0_0x352** — 전체 주행 구간 변동 바이트 0 — 고정 설정/버전/미사용 패딩 프레임 |
| B0 | `0x35D` | 32B | 3.3Hz | 0/32 | `static` | - | **STATIC_B0_0x35D** — 전체 주행 구간 변동 바이트 0 — 고정 설정/버전/미사용 패딩 프레임 |
| B0 | `0x389` | 24B | 5.0Hz | 0/24 | `static` | - | **STATIC_B0_0x389** — 전체 주행 구간 변동 바이트 0 — 고정 설정/버전/미사용 패딩 프레임 |
| B0 | `0x391` | 16B | 5.0Hz | 0/16 | `static` | - | **STATIC_B0_0x391** — 전체 주행 구간 변동 바이트 0 — 고정 설정/버전/미사용 패딩 프레임 |
| B0 | `0x3CE` | 8B | 3.4Hz | 0/8 | `static` | - | **STATIC_B0_0x3CE** — 전체 주행 구간 변동 바이트 0 — 고정 설정/버전/미사용 패딩 프레임 |
| B0 | `0x3DE` | 32B | 5.0Hz | 0/32 | `static` | - | **STATIC_B0_0x3DE** — 전체 주행 구간 변동 바이트 0 — 고정 설정/버전/미사용 패딩 프레임 |
| B0 | `0x445` | 32B | 1.0Hz | 0/32 | `static` | - | **STATIC_B0_0x445** — 전체 주행 구간 변동 바이트 0 — 고정 설정/버전/미사용 패딩 프레임 |
| B0 | `0x49B` | 32B | 2.0Hz | 0/32 | `static` | - | **STATIC_B0_0x49B** — 전체 주행 구간 변동 바이트 0 — 고정 설정/버전/미사용 패딩 프레임 |
| B0 | `0x4AB` | 32B | 2.0Hz | 0/32 | `static` | - | **STATIC_B0_0x4AB** — 전체 주행 구간 변동 바이트 0 — 고정 설정/버전/미사용 패딩 프레임 |
| B0 | `0x51F` | 32B | 1.0Hz | 0/32 | `static` | - | **STATIC_B0_0x51F** — 전체 주행 구간 변동 바이트 0 — 고정 설정/버전/미사용 패딩 프레임 |
| B0 | `0x551` | 32B | 2.0Hz | 0/32 | `static` | - | **STATIC_B0_0x551** — 전체 주행 구간 변동 바이트 0 — 고정 설정/버전/미사용 패딩 프레임 |
| B0 | `0x730` | 8B | 0.1Hz | 4/8 | `undecoded` | - | **UDS_DIAG_0x730** — UDS 진단 요청/응답(ECU 펌웨어 핑거프린팅·DTC 조회) |
| B0 | `0x738` | 8B | 0.0Hz | 0/8 | `undecoded` | - | **UDS_DIAG_0x738** — UDS 진단 요청/응답(ECU 펌웨어 핑거프린팅·DTC 조회) |
| B0 | `0x791` | 8B | 0.0Hz | 0/8 | `undecoded` | - | **UDS_DIAG_0x791** — UDS 진단 요청/응답(ECU 펌웨어 핑거프린팅·DTC 조회) |
| B0 | `0x7B3` | 8B | 0.1Hz | 4/8 | `undecoded` | - | **UDS_DIAG_0x7B3** — UDS 진단 요청/응답(ECU 펌웨어 핑거프린팅·DTC 조회) |
| B0 | `0x7B7` | 8B | 0.0Hz | 1/8 | `undecoded` | - | **UDS_DIAG_0x7B7** — UDS 진단 요청/응답(ECU 펌웨어 핑거프린팅·DTC 조회) |
| B0 | `0x7BB` | 8B | 0.1Hz | 8/8 | `undecoded` | - | **UDS_DIAG_0x7BB** — UDS 진단 요청/응답(ECU 펌웨어 핑거프린팅·DTC 조회) |
| B0 | `0x7BF` | 8B | 0.0Hz | 3/8 | `undecoded` | - | **UDS_DIAG_0x7BF** — UDS 진단 요청/응답(ECU 펌웨어 핑거프린팅·DTC 조회) |
| B0 | `0x7C3` | 8B | 0.1Hz | 4/8 | `undecoded` | - | **UDS_DIAG_0x7C3** — UDS 진단 요청/응답(ECU 펌웨어 핑거프린팅·DTC 조회) |
| B0 | `0x7C4` | 8B | 0.1Hz | 4/8 | `undecoded` | - | **UDS_DIAG_0x7C4** — UDS 진단 요청/응답(ECU 펌웨어 핑거프린팅·DTC 조회) |
| B0 | `0x7CB` | 8B | 0.1Hz | 8/8 | `undecoded` | - | **UDS_DIAG_0x7CB** — UDS 진단 요청/응답(ECU 펌웨어 핑거프린팅·DTC 조회) |
| B0 | `0x7CC` | 8B | 0.1Hz | 8/8 | `undecoded` | - | **UDS_DIAG_0x7CC** — UDS 진단 요청/응답(ECU 펌웨어 핑거프린팅·DTC 조회) |
| B0 | `0x7D0` | 8B | 0.0Hz | 1/8 | `undecoded` | - | **UDS_DIAG_0x7D0** — UDS 진단 요청/응답(ECU 펌웨어 핑거프린팅·DTC 조회) |
| B0 | `0x7D2` | 8B | 0.1Hz | 4/8 | `undecoded` | - | **UDS_DIAG_0x7D2** — UDS 진단 요청/응답(ECU 펌웨어 핑거프린팅·DTC 조회) |
| B0 | `0x7D8` | 8B | 0.0Hz | 0/8 | `undecoded` | - | **UDS_DIAG_0x7D8** — UDS 진단 요청/응답(ECU 펌웨어 핑거프린팅·DTC 조회) |
| B0 | `0x7DA` | 8B | 0.1Hz | 8/8 | `undecoded` | - | **UDS_DIAG_0x7DA** — UDS 진단 요청/응답(ECU 펌웨어 핑거프린팅·DTC 조회) |
| B0 | `0x17FC0000` | 32B | 10.0Hz | 1/32 | `undecoded` | - | **EXT_NM_0x17FC0000** — 29-bit 확장 ID 네트워크 관리(AUTOSAR NM) / 슬립·웨이크업 하트비트 |
| B0 | `0x17FC006B` | 32B | 10.0Hz | 2/32 | `undecoded` | - | **EXT_NM_0x17FC006B** — 29-bit 확장 ID 네트워크 관리(AUTOSAR NM) / 슬립·웨이크업 하트비트 |
| B0 | `0x17FC0070` | 32B | 10.0Hz | 1/32 | `undecoded` | - | **EXT_NM_0x17FC0070** — 29-bit 확장 ID 네트워크 관리(AUTOSAR NM) / 슬립·웨이크업 하트비트 |
| B0 | `0x17FC0074` | 32B | 10.0Hz | 1/32 | `undecoded` | - | **EXT_NM_0x17FC0074** — 29-bit 확장 ID 네트워크 관리(AUTOSAR NM) / 슬립·웨이크업 하트비트 |
| B0 | `0x17FC007A` | 32B | 0.9Hz | 1/32 | `undecoded` | - | **EXT_NM_0x17FC007A** — 29-bit 확장 ID 네트워크 관리(AUTOSAR NM) / 슬립·웨이크업 하트비트 |
| B0 | `0x19FF1017` | 8B | 50.2Hz | 0/8 | `undecoded` | - | **EXT_NM_0x19FF1017** — 29-bit 확장 ID 네트워크 관리(AUTOSAR NM) / 슬립·웨이크업 하트비트 |
| B0 | `0x19FF1517` | 8B | 50.2Hz | 0/8 | `undecoded` | - | **EXT_NM_0x19FF1517** — 29-bit 확장 ID 네트워크 관리(AUTOSAR NM) / 슬립·웨이크업 하트비트 |
| B0 | `0x19FF1A17` | 8B | 10.0Hz | 0/8 | `undecoded` | - | **EXT_NM_0x19FF1A17** — 29-bit 확장 ID 네트워크 관리(AUTOSAR NM) / 슬립·웨이크업 하트비트 |
| B0 | `0x19FF2017` | 8B | 10.0Hz | 0/8 | `undecoded` | - | **EXT_NM_0x19FF2017** — 29-bit 확장 ID 네트워크 관리(AUTOSAR NM) / 슬립·웨이크업 하트비트 |
| B0 | `0x19FF2517` | 8B | 10.0Hz | 0/8 | `undecoded` | - | **EXT_NM_0x19FF2517** — 29-bit 확장 ID 네트워크 관리(AUTOSAR NM) / 슬립·웨이크업 하트비트 |
| B1 | `0x7D0` | 8B | 0.0Hz | 1/8 | `undecoded` | - | **UDS_DIAG_0x7D0** — UDS 진단 요청/응답(ECU 펌웨어 핑거프린팅·DTC 조회) |
| B1 | `0x7D8` | 8B | 0.0Hz | 0/8 | `undecoded` | - | **UDS_DIAG_0x7D8** — UDS 진단 요청/응답(ECU 펌웨어 핑거프린팅·DTC 조회) |
| B2 | `0x17FC007A` | 32B | 10.0Hz | 1/32 | `partial` | - | **CAM_NM_HEARTBEAT** — 전방 카메라 29-bit AUTOSAR NM 하트비트(10Hz) |
