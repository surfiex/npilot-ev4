# EV4 FSD-Class 자동 차선변경 · 스마트 추월 v3 Ultra 마스터 고도화 계획서

> **다른 PC에서 이어서 작업하기 (Handoff 정보)**
> - **작성 일시 / 기준 브랜치:** `2026-12-16` · `hkg_mici` (openpilot 1.0 `5df3948e3` 머지 완료 커밋 `1f1109864` 기반)
> - **현재 상태:** 설계 및 물리 검증 완료, 코드 구현 착수 직전 상태
> - **함께 참고할 현재 v2 동작 명세:** [EV4_LANE_CHANGE_V2_SPEC.md](EV4_LANE_CHANGE_V2_SPEC.md)
> - **다음 노트북에서 재개 명령 예시:**
>   - `git pull origin hkg_mici` 후 → *"docs/EV4_FSD_V3_LANE_CHANGE_PLAN.md 보고 Phase 1~4 구현 진행해줘"*
> - **Windows 푸시 주의:** openpilot 1.0 `.lfsconfig` (`fetchexclude = *`) 전환으로 인해 Windows PC에서 푸시할 때는 `git push --no-verify origin hkg_mici` 사용 권장.

> **목표:** 기아 EV4의 Bus 0/1/2 CAN-FD 전 센서(`0x04A` 100Hz IMU, `0x060` ESP/TCS, `0x094` ADASIS 커브·구간단속, `0x0A0` 4륜 슬립, `0x162`/`0x1FA` 날씨·센서폴트, `0x1B5` 차선품질, `0x1EA`/`0x162`/`0x1BA`/`0x1E5` 4-Zone BSD, `0x235~0x248`·`0x3A5~0x3C4` 멀티레이더 50+ 트랙, `0x16A` SPAS2 자동깜빡이)와 `openpilot 1.0 (Scarab)` 종·횡방향 제어 및 운전자 모니터링(`DM`)을 하나의 폐루프 아키텍처로 통합하여, **하드웨어 한계 내에서 구현 가능한 최고 수준의 고속도로·자동차전용도로 FSD 체감과 안전성**을 완성합니다.

---

## 1. 절대 안전 불변식 (Safety Invariants)

> [!IMPORTANT]
> 어떤 성향 프로필(`Hurry` 포함)이나 고도화 기능이 활성화되어도 아래 6가지는 **하드웨어/법규 불변식**으로 절대 완화하지 않습니다.
> 1. **4-Zone 충돌 쉴드 + 동시 차선변경(Mutual Merge) 차단:** OEM BSD(`0x1BA`/`0x1E5`), 전측방(`0x1EA` LF/RF), 근접 멀티(`close_blocking`), 후측방 고속접근(`closing_ms ≥ 2.5 m/s` 또는 `rear_ttc_s < 3.2s`), 2칸 옆 차로의 안쪽 급진입 차단 기준 불변.
> 2. **우측 복귀 전·중·후 BSD 무관용:** 우측 복귀 시 우측 **앞·옆·뒤 중 단 하나라도 감지**되면 즉시 차단/중단 → 백오프 재시도 → 한도 초과 시 **운전자 직접 복귀 지시(HUD + 한국어 음성/차임)**.
> 3. **한국 도로교통법 가드 불변:** 실선(`1.2s` 유지 + `0.25s` 점선 확인), 버스전용차로, 황색 중앙선, 터널·교량·지하차도·스쿨존·교차로 `45m` 이내 차단 유지.
> 4. **ODD 안전 강등:** 결빙/적설(`0x162`/`0x1FA`), 4륜 슬립(`0x0A0`), TCS 개입(`0x060`), 카메라·레이더 가림 폴트(`fault_das`), 차선품질 저하(`0x1B5 ≤ 2`), 운전자 주의저하(`driverMonitoringState`) 시 능동 추월·가속 갭 시킹 자동 억제/일시정지.
> 5. **고속도로 중심 능동 기동:** 선제 추월, 가속 갭 시킹, 연속 다차량 추월, 1차로 양보, 합류 양보는 **고속도로·자동차전용도로(`ctrl_access = True`) 전용**으로 제한.
> 6. **운전자 최우선 & Core4 CPU 보호:** 물리 깜빡이(`0x3E3`)·핸들 토크·페달 입력 시 즉시 양보, 추가 SubMaster 소켓 0개, 기존 `v2` 테스트 100% 하위 호환.

---

## 2. 4-Layer FSD Ultra 전체 아키텍처

```mermaid
flowchart TD
    subgraph L1["Layer 1: 전방위 인지 · 공간 맵 · ODD 감시 (ev4_adas_navi.py)"]
        MR["Bus 1 멀티레이더 50+ 트랙 (0x3A5~0x3C4, 0x235~0x248)"] --> SLOT["3차로 실시간 슬롯(best_slot) · 흐름(flow) · 군집(convoy)"]
        MR --> MUTUAL["2칸 옆 차로 동시 차선변경(Mutual Merge) 충돌 예지 (v_lat)"]
        RR["전·중·후측방 레이더 (0x1EA/0x162/0x1BA/0x1E5)"] --> SHIELD["4-Zone 쉴드 + 우측복귀 무관용 BSD + Pass-Through 감지"]
        ENV["ADASIS 커브(0x094) · 구간단속(0x380) · 날씨/폴트(0x162/0x1FA) · 차선품질(0x1B5) · TCS/슬립 · DM"] --> ODD["한국 도로교통법 + ODD 자동 강등"]
    end

    subgraph L2["Layer 2: 전술 판단 엔진 (atc_controller.py)"]
        GAP["carState.leadDistanceBars(1~4) + followDistanceFactor + stopDistance"] --> ADAPT["능동형 안전거리 엔벨로프 + 앞차 재가속 필터(aLeadK) + 2-Lead 예지"]
        SLOT --> TACTIC["FSD v3 Ultra 전술 플래너 (Chill / Standard / Hurry)"]
        MUTUAL --> TACTIC
        SHIELD --> TACTIC
        ODD --> TACTIC
        ADAPT --> TACTIC
        TACTIC --> ACT["추월 / 군집연속추월 / 1차로양보 / 합류양보 / 우측복귀·재시도·운전자인계"]
        TACTIC --> GSEEK["정밀 갭 인터셉트 & Pass-Through Launch (gap_seek_offset_kph)"]
    end

    subgraph L3["Layer 3: 종·횡방향 결합 실행 (desire_helper / controlsd / longitudinal_planner)"]
        ACT --> DH["DesireHelper (0x16A 선점멸 · 동적 중단 · keepLeft/Right 좀비 E2E 차단)"]
        DH --> LAT["controlsd: LaneChangeEntryAssist + 100Hz IMU 승차감 거버너 + 대형차 회피 편향 + AbortGuard"]
        GSEEK --> LONG["SpeedController + LongitudinalPlanner (정밀 갭 정렬 · 추월 가속 · 목표차로 MPC)"]
    end

    subgraph L4["Layer 4: 운전자 HMI & 폐루프 검증"]
        ACT --> HMI["mici HUD · TURZX 9.2 HUD · soundd (우측 직접복귀 한국어 음성/차임)"]
        DH --> TELEM["fsd_lc_events.jsonl 텔레메트리 -> ev4_diag KPI & comma4_logs rlog A/B 리플레이"]
    end
```

---

## 3. 4단계(Phase 1 → 4) 상세 구현 로드맵

### Phase 1: 지능형 판단 코어 · ODD 안전 강등 · 우측 복귀 무관용 인계

#### 1-1. 능동형 안전거리 연동 추월 엔벨로프 & EV4 급정거 물리 제동 한계 (`Adaptive Safety-Braking Envelope`)
- **EV4 실제 물리 제동 제약 반영 ([values.py](../opendbc_repo/opendbc/car/hyundai/values.py#L16), [ntune.py](../openpilot/selfdrive/controls/ntune.py#L48-L61)):**
  - EV4 오픈파일럿 `SCC_CONTROL(0x1A0)`의 최대 제동 한계는 **`ACCEL_MIN = -3.5 m/s²`** (컴포트 `2.6 m/s²`), 총 응답 지연 $\tau \approx 0.50\,\text{s}$ (`longActuatorDelay 0.35s` + 인지/제어 `0.15s`), 정차거리 `stopDistance = 5.0m`입니다.
  - 따라서 추월 거리는 단순 배수가 아니라 **① 운전자 차간거리(`leadDistanceBars` 1~4단)** 와 **② EV4 SCC2(`-3.5 m/s²`)가 앞차 강한 급감속(`-4.5 m/s²`) 시 안전 정지할 수 있는 물리 하한선($d_{\text{brake\_45}}$)** 을 동시에 반영한 **안전거리 밴드(Band)** 로 정의합니다:
    $$d_{\text{safe}} = v_{\text{ego}} \cdot \text{clip}\big(T_{\text{bars}} \times \text{followDistanceFactor},\; 0.8,\; 3.0\big) + d_{\text{stop}}$$
    $$d_{\text{brake\_45}}(v_{\text{ego}}) = d_{\text{stop}} + 0.5\,v_{\text{ego}} + v_{\text{ego}}^2 \left(\frac{1}{2 \cdot 3.5} - \frac{1}{2 \cdot 4.5}\right), \qquad d_{\text{safe\_eff}} = \max\!\big(d_{\text{safe}},\; d_{\text{brake\_45}}\big)$$

| 현재 속도 | 목표 차간거리 (`1~4단` · 기본 3단) | 강한 급감속(`-4.5 m/s²`) SCC2 정지선 | 풀 급정거(`-6.5 m/s²`) SCC2 정지선 | **추월 금지 초근접 하한 (`d_hard_floor`)** | **일반 추월 발동 상한 (`d_slow_max`, Standard)** | **선제 추월 최대 상한 (`d_fast_max`, 고속접근)** |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **60 km/h** | `22 / 25 / 30 / 35 m` | `22 m` | `32 m` | **`16 m`** (+급접근 보정) | **`36 m`** (`d_safe_eff × 1.2`) | **`48 m`** (`TTC ≤ 7.0s`) |
| **80 km/h** | `27 / 32 / 38 / 45 m` | `32 m` | `49 m` | **`20 m`** (+급접근 보정) | **`46 m`** (`d_safe_eff × 1.2`) | **`64 m`** (`TTC ≤ 7.0s`) |
| **100 km/h** | `33 / 38 / 47 / 55 m` | `43 m` | `70 m` | **`25 m`** (+급접근 보정) | **`56 m`** (`d_safe_eff × 1.2`) | **`78 m`** (`TTC ≤ 7.0s`) |
| **110 km/h** | `36 / 42 / 51 / 60 m` | `50 m` | `82 m` | **`28 m`** (+급접근 보정) | **`62 m`** (`d_safe_eff × 1.2`) | **`85 m`** (`TTC ≤ 7.0s`) |

- **일반 추월 (`d_slow_max`) & `lead_constrained` 3중 게이트:**
  - $d_{\text{slow\_max}} = \text{clip}(d_{\text{safe\_eff}} \cdot k_{\text{slow}},\; 24\,\text{m},\; 72\,\text{m})$ (`Chill=1.10`, `Standard=1.20`, `Hurry=1.30`)
  - **① `d_hard_floor ≤ lead_d_rel ≤ d_slow_max`** AND **② `lead_v_kph ≤ set_kph - min_gain_kph`** (`6~10 km/h`) AND **③ (`drop_pct ≥ speed_drop_pct` OR 안전거리 도달 후 저속 지속)** 모두 충족 시에만 추월 카운트 → `80m` 먼 앞차 헛추월 0%.
- **선제 추월 (`d_fast_max`, 고속 접근 브레이크 직전 타이밍):**
  - $v_{\text{close}} = \max(0,\, v_{\text{ego}} - v_{\text{lead}})$, $d_{\text{fast\_max}} = \text{clip}(d_{\text{safe\_eff}} \cdot k_{\text{fast}} + v_{\text{close}} \cdot T_{\text{react}},\; d_{\text{safe\_eff}} + 6\,\text{m},\; 85\,\text{m})$
  - **필수 TTC 게이트:** $v_{\text{close}} \ge 2.2\,\text{m/s}\,(8\,\text{km/h})$ AND $\text{TTC} = d_{\text{rel}} / v_{\text{close}} \le \text{TTC}_{\max}$ (`Chill 5.5s` / `Standard 7.0s` / `Hurry 8.5s`).
- **급정거 최우선 동결 가드 (`Brake-First Emergency Guard`):**
  - **초근접 제동 하한:** $d_{\text{hard\_floor}} = \max\!\left(d_{\text{stop}} + 0.65\,v_{\text{ego}},\; d_{\text{stop}} + 0.5\,v_{\text{close}} + \frac{v_{\text{close}}^2}{6.0} + 6.0\right)$ 안쪽에서는 옆으로 급조향하지 않고 **직선 감속/제동 최우선**.
  - **앞차 급제동 동결:** `leadOne.aLeadK ≤ -1.5 m/s²` 또는 `leadTwo.aLeadK ≤ -2.0 m/s²` 감지 시 추월 부스트·가속 갭 시킹 즉시 `0` 차단, `leadOne.aLeadK ≤ -2.0 m/s²` 급정거 중에는 신규 추월 진입 완전 동결(직선 최대 제동 + 운전자 개입 대비).
  - **목표차로 급정거 여유선 (`d_target_stop_margin`):** 좌측 추월·우측 복귀 진입 시 목표 차로 전방 차량과 $d_{\text{target}} \ge d_{\text{stop}} + 0.5\,v_{\text{ego}} + \max\!\big(0,\, \frac{v_{\text{ego}}^2}{7.0} - \frac{v_{\text{target}}^2}{9.0}\big) + 5.0$ 이상 확보될 때만 진입 허용(진입 직후 목표 차로 앞차 급감속 대비).

#### 1-2. 앞차 재가속 의도 필터 · ADASIS 전방 커브 예지 · 구간단속 스마트 추월
- **앞차 재가속 의도 필터 (`Lead Accel Filter`):** `radarState.leadOne.aLeadK ≥ +0.35 m/s²` 지속 또는 최근 `2초`간 앞차 속도가 `+5 km/h` 이상 상승 중이면 추월 타이머 감속/유예 → **재가속하는 앞차와 나란히 달리는 헛추월 제거**.
- **ADASIS 전방 커브 예지 (`0x094` Lookahead):** 현재 직선이라도 `0x094` 프로파일에 **전방 `150~250m` 이내 급커브(목표 감속 커브)**가 예정되어 있으면 추월 진입 사전 보류 ("코너 돌고 나서 추월").
- **구간단속 스마트 추월 (`0x094` / `0x380`):** 구간단속 내 부스트는 항상 `0 km/h`로 고정하되, 앞차가 제한속도보다 **`≥ 15 km/h`** 이상 크게 느릴 때만 **제한속도 이하(`≤ limit`) 범위 내**에서 추월 허용(이미 제한속도 근처면 추월 금지).

#### 1-3. FSD 3단 프로필 (`autoOvertakeProfile`) & 통합 ODD 자동 강등

| 항목 | `0: Chill (여유)` | `1: Standard (표준 · 권장)` | `2: Hurry (민첩)` | 우천(`weather=1`) 자동 보정 |
| :--- | :---: | :---: | :---: | :--- |
| 안전거리 배율 ($k_{\text{slow}}$ / $k_{\text{fast}}$) | `1.10` / `1.15` | `1.20` / `1.25` | `1.30` / `1.35` | `× 1.20` 확대 |
| 선제 추월 최대 TTC / $T_{\text{react}}$ | `5.5s` / `1.5s` | `7.0s` / `2.0s` | `8.5s` / `2.5s` | `≤ 5.5s` 강등 |
| 일반 / 선제 확인 시간 | `6.0s` / `1.5s` | `3.5s` / `1.0s` | `2.0s` / `0.8s` | `Chill` 수준 |
| 선점멸 (`0x16A`) / 재추월 쿨다운 | `1.2s` / `25s` | `0.9s` / `15s` | `0.75s` / `8s` | `+0.3s` / `≥ 25s` |
| 우측 복귀 최소 유지 / 클리어 확인 | `6.0s` / `2.0s` | `4.0s` / `1.5s` | `3.0s` / `1.2s` | `6.0s` / `2.0s` |
| 갭 시킹 오프셋 (감속 / 가속) | `-6` / `0 km/h` | `-7` / `+5 km/h` | `-8` / `+7 km/h` | 가속 금지 (`0`), 감속만 허용 |
| 추월 일시 가속 (`boost`) | 최대 `+6 km/h` | 설정값 (기본 `+10`) | 설정값 (최대 `+15`) | **`0 km/h` (부스트 금지)** |

- **통합 ODD 정지 조건 (하나라도 해당 시 능동 추월·양보 일시 정지):**
  - 결빙/적설(`weather_code` 2·3), 4륜 슬립(`0x0A0`), TCS 개입(`0x060`), 카메라·레이더 가림 폴트(`0x162 fault_das`), 차선 품질 불량(`0x1B5 ≤ 2`), 운전자 주의분산/졸음 경고(`driverMonitoringState` 주의도 저하 또는 DM 경고 활성).

#### 1-4. 우측 복귀 전·중·후측방(BSD) 무관용 감지 → 재시도 → 운전자 직접 복귀 지시
- **통합 엄격 감지 (`_right_return_any_bsd_active`):** 우측 복귀(`overtake_return_right`, `keep_right_return`) 시 우측 **앞(`0x1EA` RF / `0x1E5` / 멀티근접·TTC) · 옆(`0x1BA` OEM BSD + `1.0s` 홀드) · 뒤(실측 `< 24.9m` 차량 전부 — 기존 `receding 14m` 예외 제거 — 및 `far_approach`)** 중 **단 하나라도 감지**되면 즉시 차단/중단.
- **재시도 & 운전자 인계 상태 머신:**
  ```mermaid
  flowchart LR
      R1["우측 복귀 시도 (pre_blink / 초기 진입)"] -->|"우측 앞·옆·뒤 BSD 1건이라도 감지"| R2["즉시 중단 + keepLeft 좀비차단 + 래치 해제"]
      R2 --> R3{"재시도 < 한도(기본 2회) & 대기 < 25초?"}
      R3 -- 예 --> R4["3.0초 백오프 -> 앞·옆·뒤 완전 소거 확인 -> 자동 재시도"]
      R4 --> R1
      R3 -- 아니오 --> R5["자동 복귀 종료 -> 6초간 운전자 직접 복귀 지시 (HUD 주황 경고 + 차임/한국어 음성)"]
  ```
  - `DesireHelper` → `atc.notify_lane_change_aborted(action, reason, now)` 콜백으로 기존 6초 래치 플리커 제거.
  - `autoOvertakeReturnRetryMax` (`0~3회`, 기본 `2회`; `0`이면 1회 감지 즉시 운전자 지시).
  - 운전자 인계(`overtake_stage = "manual_return"`, `manual_return_alert = True`): 콤마 4 & TURZX 주황 강조 배지 **`우측 직접 복귀`** + [soundd.py](../openpilot/selfdrive/ui/soundd.py) 전용 큐 `overtake_return_manual` (`navSoundMode=1` 주의 차임 / `navSoundMode=2` 한국어 음성 `"우측 차로로 직접 복귀해 주세요"`, 4096샘플 리드인 WAV). 운전자 우측 깜빡이 입력 시 즉시 소거.

#### 1-5. 고속도로 1차로 자동 양보 (`Keep-Right`) · 동적 ATC 억제 · 운전자 의도 기억
- **1차로 비우기 (`autoKeepRightEnabled`):** 고속도로 1차로(`cur_lane == 1`, `lane_cnt >= 2`, `≥ 70 km/h`)에서 수동 진입 후 `30초` 경과, 우측 2차로 `≥ 85m` 클리어(또는 설정속도 이상) + 우측 전·중·후 BSD 완전 클리어가 `12~18초` 유지되거나 후측방 `far_approach` 감지 시 자동 우측 양보.
- **동적 ATC 추월 억제 거리:** 우측 출구 `max(700m, (lanes_to_edge + 2) * 350m)`, 좌측 분기 `max(600m, (lanes_to_edge + 1) * 350m)`.
- **운전자 취소 의도 기억 (`Smart Intent Memory`):** 운전자가 핸들 반대토크로 자동 추월을 취소하면 해당 구간/선행차에 대해 **`45초`**간 재추월 억제(기존 15초보다 귀찮음 방지).

---

### Phase 2: 3차로 전술 플래너 · 동시 합류 충돌 예지 · 정밀 갭 인터셉트 · 연속 추월

#### 2-1. 3차로 실시간 슬롯·흐름·군집(Convoy) 맵 ([ev4_adas_navi.py](../openpilot/selfdrive/controls/neokii/ev4_adas_navi.py))
Bus 1 멀티레이더 전체 트랙(`0x3A5~0x3C4` + `0x235~0x248`)을 `left_lane` / `right_lane` (`0~95m`)로 정렬 분석:
- **`best_slot` (열린 슬롯 탐지):** 인접 차량 간 빈 공간 중 최소 안전 슬롯 길이 $L_{\min} = \max(18\,\text{m},\; v_{\text{ego}} \cdot 0.85)$ 이상인 가장 가까운 슬롯의 `(slot_start_m, slot_end_m, slot_mid_m, slot_len_m, slot_v_kph)` 산출.
- **`flow_kph` & `density` (차로 흐름 점수):** 전방 `0~85m` 전체 트랙의 가중 흐름 속도와 밀도를 계산해 **좌측 기대 속도 이득 ≥ `8 km/h` & 여유 공간 ≥ `d_safe + 15m`**일 때만 추월 진입.
- **`convoy_active` (저속 군집 감지):** 우측 차로에 저속 차량이 `55m` 이내 간격으로 **2대 이상** 줄지어 있으면 군집 플래그 출력.

#### 2-2. 2칸 옆 차로 동시 차선변경(`Mutual Merge`) 충돌 예지
- 3차로 이상 도로에서 내가 3→2차로로 들어갈 때, **1차로(2칸 옆, `5.2 ≤ |y_lane| ≤ 8.5m`, `5 ≤ d_rel ≤ 45m`, 연속 `≥ 4프레임`) 차량이 안쪽(2차로 방향)으로 `v_inward ≥ 0.60 m/s` 이상 빠르게 진입**하는 패턴을 멀티레이더 `v_lat`으로 감지.
- 감지 시 즉시 `동시차선변경 위험`으로 진입 차단 / 초기 진입 중이면 즉시 중단(`keepRight`/`keepLeft` 좀비차단).

#### 2-3. 정밀 갭 인터셉트 (`Active Gap-Seeking`) & 고속차 통과 직후 추격 진입 (`Pass-Through Launch`)
- **정밀 갭 인터셉트 (`_compute_gap_seek_offset_kph`):**
  - **Yield (뒤 슬롯 정렬 감속):** 옆 차(`BSD` / `front_corner` / 근접 멀티)와 나란히 걸렸을 때 `best_slot` 뒤쪽 중앙에 맞추도록 `-4 ~ -8 km/h` 부드럽게 감속 (최대 `4.0초`, `v_ego ≥ 45 km/h`).
  - **Advance (앞 슬롯 정렬 가속 — 고속도로 `Standard`/`Hurry`):** 목표 차로 전방 `≥ 40m` 클리어, 내 앞차 `≥ d_safe + 12m`, 카메라·커브 없음, 후측방 완만(`8~22m`, `closing_ms ≤ 1.0 m/s`) 시 `+4 ~ +7 km/h` 가속 (최대 `3.5초`).
  - **즉시 0 해제 가드:** 단속카메라·구간단속, 커브(`> 0.0018`), 근접 선행차(`d_rel < d_safe`), 후측방 고속접근(`closing_ms ≥ 2.5 m/s`), 운전자 페달/토크, 타임아웃 시 즉시 `0.0`.
- **고속차 통과 직후 꼬리 진입 (`Pass-Through Launch`):**
  - 추월 대기 중 좌측 고속 접근차(`closing_ms ≥ 3.0 m/s`)가 내 옆을 지나 **전방 좌측(`front_left` / `left_lane`)으로 빠르게 멀어지는(`v_rel ≥ +3.5 m/s`) 전환**이 감지되고, 후측방 레이더에 **2번째 후속 고속차가 없으면** 불필요한 `BSD_HOLD_SEC(1.0s)` 대기 대신 **`0.35초` 단축 확인 + 즉시 선점멸 동기화**로 빠른 차 꼬리 뒤로 매끄럽게 진입 *(단, `rear_radar` 완전 클리어 + `leftBlindspot == False` 확인 필수)*.

#### 2-4. 2-Lead 연쇄 급감속 예지 · 군집 연속 다차량 추월 · 고속도로 합류차 양보
- **2-Lead Lookahead (`radarState.leadTwo`):** 앞앞차(`leadTwo`)가 급감속(`aLead < -1.5 m/s²`)·정체 꼬리 중이면 옆 차로 흐름 비교 후 안전한 회피 또는 헛복귀 차단.
- **군집 연속 다차량 추월 (`Multi-Car Continuous Pass`):** 1대 통과 후 우측 `convoy_active == True`(다음 저속차 `≤ 65m`)면 우측 복귀 깜빡이 없이 다음 차량까지 연속 추월(최대 연장 `35초`) 후 마지막 차량 통과 시 한 번에 우측 복귀.
- **고속도로 합류차 좌측 양보 (`autoMergeYieldEnabled`):** 고속도로 우측 끝차로(`cur_lane == lane_cnt`)에서 우측 합류 접근(`cutin` side=`right` 또는 ADASIS 우측 합류부 + 우전측방 접근) 감지 & 좌측 4-Zone·법규·흐름 100% 클리어 시 부드럽게 좌측 차로로 미리 양보 (`HUD: 합류차 좌측 양보`).

---

### Phase 3: FSD 주행 질감 완성 (초반 머뭇거림 해소 · 100Hz IMU 승차감 · 대형차 편향)

#### 3-1. E2E 초반 머뭇거림 해소 (`LaneChangeEntryAssist`, [controlsd.py](../openpilot/selfdrive/controls/controlsd.py))
- `laneChangeStarting` 직후(`0.15s ~ 1.3s`, 미횡단, `v_ego ≥ 50 km/h`, `|curv| ≤ 0.0018`, `abort_guard_active == False`, 핸들 미개입)에서 Scarab E2E 모델의 목표 방향 곡률이 부족(머뭇거림)할 때만 **초저강도 경계 바이어스(`|delta_curv| ≤ 0.00035`, 횡가속 `≤ 0.28 m/s²`)**를 `0.3s` 램프로 보조 주입.
- E2E가 자체 진입 곡률을 내거나, 차선을 횡단하거나, 중단/운전자 토크 입력 시 **즉시 0.0 해제**.

#### 3-2. 100Hz 섀시 IMU 승차감 거버너 (`Ride-Comfort Lateral-G Governor`)
- EV4 `0x04A` 100Hz 섀시 IMU의 실측 횡G(`lat_g`)·요레이트(`yaw_rate`)를 모니터링하여 차선변경 중 실측 횡가속이 **`0.14G (1.37 m/s²)`**를 넘으려 하거나 횡풍·요철 흔들림이 커지면 `LaneChangeEntryAssist`를 자동 감쇠해 물 흐르는 승차감 유지.

#### 3-3. 인접 대형차·편향차 미세 회피 편향 (`Adjacent Vehicle Lateral Shyness`)
- 추월 통과(`passing`) 중 우측 차량이 차선 경계에 바짝 붙어 있으면(`0x1EA rf_lat < 2.2m` 또는 멀티레이더 `1.5 ≤ |y| ≤ 2.4m`), `CornerLaneCenterGuard`의 차로 폭 안전 경계 내에서 좌측으로 **`0.15~0.25m`** 부드럽게 편향해 체감 안정감 향상 (차선 이탈 불가 클램프).

---

### Phase 4: 폐루프 FSD 텔레메트리 · 실차 rlog A/B 리플레이 검증 · 풀 HMI

#### 4-1. 폐루프 FSD 텔레메트리 (`fsd_telemetry.py` + `ev4_diag`)
- 모든 자동 차선변경·추월·연속추월·양보·중단·운전자 인계 이벤트를 `/data/npilot_logs/fsd_lc_events.jsonl`에 기록:
  - `event_type`, `profile`, `weather_code`, `v_ego_kph`, `lead_v_kph`, `d_rel_m`, `d_safe_m`, `d_trigger_m`, `ttc_s`, `gap_seek_mode/delta/s`, `pass_through_used`, `hesitation_s`, `lc_duration_s`, `peak_lat_g`, `peak_decel`, `return_retries`, `abort_reason`.
- `ev4_diag`에 `fsd-summary` 리포트를 추가해 실주행 1회 후 KPI(헛추월률, 평균 머뭇거림 시간, 우측 복귀 재시도·인계율, 횡G 승차감 분포) 자동 집계.

#### 4-2. 실차 rlog 오프라인 v2 vs v3 A/B 리플레이 하네스
- 실제 EV4 주행 로그(rlog)를 오프라인으로 재생해 **동일 주행 구간에서 기존 v2 vs 신규 v3 Ultra의 추월 시점·헛추월 감소·안전거리 준수·우측 복귀 BSD 차단/재시도 동작**을 코드 배포 전 정량 비교하는 검증 스크립트(`tools/ev4_fsd_replay_ab.py`) 작성.

#### 4-3. 설정 UI · 콤마 4 / TURZX 9.2" HUD · 음성 통합
- [ntune.py](../openpilot/selfdrive/controls/ntune.py) & [npilot_settings.py](../openpilot/selfdrive/ui/mici/layouts/settings/npilot_settings.py):
  - `autoOvertakeProfile` (`0=Chill`, `1=Standard`, `2=Hurry`), `autoOvertakeGapSeek`, `autoKeepRightEnabled`, `autoMergeYieldEnabled`, `autoOvertakeReturnRetryMax` (`0~3회`, 기본 `2회`), `fsdLcEntryAssist`, `fsdAdjacentShyness`
- [hud_renderer.py](../openpilot/selfdrive/ui/mici/onroad/hud_renderer.py) & [turzx_hud.py](../openpilot/selfdrive/controls/neokii/turzx_hud.py):
  - `갭 정렬 감속`, `갭 정렬 가속`, `통과 직후 진입`, `연속 추월`, `1차로 양보 →`, `합류차 양보 ←`, `우측 복귀 재시도 (1/2)`, `우측 직접 복귀`(주황 강조), `동시변경 차단`, `악천후 추월제한` 배지 지원.

---

## 4. 수정 · 신규 파일 전체 목록

| Phase | 파일 | 핵심 변경 |
| :---: | :--- | :--- |
| **P1** | [atc_controller.py](../openpilot/selfdrive/controls/neokii/atc_controller.py) | 능동형 안전거리 엔벨로프, 앞차 재가속 필터, ADASIS 커브 예지, 구간단속 스마트 추월, 3단 프로필 + 통합 ODD(날씨·슬립·TCS·폴트·차선품질·DM) 강등, 우측 복귀 전·중·후 BSD 무관용 재시도/운전자 인계, 1차로 양보, 동적 ATC 억제, 취소 의도 기억 |
| **P1** | [desire_helper.py](../openpilot/selfdrive/controls/lib/desire_helper.py) | `notify_lane_change_aborted()` 콜백 연결, `keep_right_return`/`merge_yield` 처리, `Pass-Through Launch` 단축 확인, 프로필별 선점멸·쿨다운 |
| **P1** | [soundd.py](../openpilot/selfdrive/ui/soundd.py) + `assets/sounds/npilot/` | `overtake_return_manual` 주의 차임 + 한국어 음성 WAV (`"우측 차로로 직접 복귀해 주세요"`, 4096샘플 리드인) |
| **P2** | [ev4_adas_navi.py](../openpilot/selfdrive/controls/neokii/ev4_adas_navi.py) | 3차로 멀티레이더 실시간 슬롯(`best_slot`)·흐름(`flow_kph`)·군집(`convoy`)·2칸 옆 동시 차선변경(`mutual_merge`)·`Pass-Through` 감지 추가 |
| **P2** | [speed_controller.py](../openpilot/selfdrive/controls/neokii/speed_controller.py), [longitudinal_planner.py](../openpilot/selfdrive/controls/lib/longitudinal_planner.py) | 정밀 갭 인터셉트(`gap_seek_offset_kph`) 안전 클램프 및 컴포트 종방향 추종 |
| **P3** | [controlsd.py](../openpilot/selfdrive/controls/controlsd.py) | `LaneChangeEntryAssist` + `0x04A` 100Hz IMU 횡G 승차감 거버너 + 추월 통과 중 `Adjacent Vehicle Shyness` 편향 |
| **P1~4** | [ntune.py](../openpilot/selfdrive/controls/ntune.py), [npilot_settings.py](../openpilot/selfdrive/ui/mici/layouts/settings/npilot_settings.py), [hud_renderer.py](../openpilot/selfdrive/ui/mici/onroad/hud_renderer.py), [turzx_hud.py](../openpilot/selfdrive/controls/neokii/turzx_hud.py) | 신규 설정 및 상태 배지 통합 |
| **P4** | `openpilot/selfdrive/controls/neokii/fsd_telemetry.py` *(신규)*, `tools/ev4_fsd_replay_ab.py` *(신규)* | `fsd_lc_events.jsonl` 텔레메트리, `ev4_diag` KPI 요약, 오프라인 v2 vs v3 A/B 리플레이 검증 |
| **P1~4** | `openpilot/selfdrive/controls/tests/test_ev4_fsd_lane_change_v3.py` *(신규)* | 전 시나리오(P1~P4 + 안전 불변식 + 기존 v2 회귀) 순수 파이썬 단위 테스트 |

---

## 5. 검증 체크리스트

1. **자동화 단위 테스트 (`test_ev4_fsd_lane_change_v3.py` + 기존 v2·stage123 회귀 + `py_compile`):**
   - 능동형 안전거리(`60/80/100/110 km/h` × Gap 1~4) · `d_brake_45` 바닥선 · 급정거 동결(`aLeadK ≤ -2.0 m/s²`) · 초근접 하한(`d_hard_floor`) · 목표차로 급정거 여유선(`d_target_stop_margin`) · 먼 앞차(`80m`) 헛추월 0건 · 앞차 재가속(`aLeadK ≥ 0.35`) 헛추월 0건 · 전방 ADASIS 커브 예지 차단 · 구간단속 스마트 판단
   - 우측 복귀 앞(`0x1EA` RF)/옆(`rightBlindspot`)/뒤(`< 24.9m`, `receding` 포함) 단 1건 감지 시 즉시 차단·중단 → `3.0s` 백오프 재시도 → 한도 초과(`0/1/2회`)/`25s` 초과 시 `manual_return` + HUD 경고 + `soundd` 트리거 → 우측 깜빡이 시 즉시 소거
   - 2칸 옆 차로 동시 차선변경(`Mutual Merge`) 차단, 3차로 슬롯 탐색 & 갭 인터셉트(`yield`/`advance`/안전 0 해제), `Pass-Through Launch`, 군집 2대 연속 통과, 합류차 좌측 양보
   - ODD 자동 강등(우천/결빙/슬립/TCS/`fault_das`/차선품질/DM 경고), `LaneChangeEntryAssist` 곡률 상한(`≤ 0.00035`)·IMU 횡G 감쇠·중단 시 즉시 `0.0`, `Adjacent Shyness` 차로 폭 클램프 검증
2. **오프라인 실차 로그 A/B 리플레이 (`comma4_logs`):**
   - 실제 EV4 주행 로그로 v2 대비 v3 Ultra의 헛추월 감소·안전거리 준수·우측 복귀 중단/재시도 동작 정량 검증
3. **실차 단계 검증:** `Chill` → `Standard` → `Hurry` 순 주행 후 `fsd_lc_events.jsonl` KPI 확인.

---

## 6. 착수 전 확인 사항 (권장 기본값)

1. **진행 방식:** Phase 1 → 2 → 3 → 4 일괄 구현 vs Phase 1+2 커밋·검증 → Phase 3+4 연속 구현
2. **기본값 (미지정 시 괄호 안 권장값 적용):**
   - `autoOvertakeEnabled`: (`OFF`, 설정에서 ON)
   - 수동 원터치 대기(`manual_hold`) 감속 갭 시킹: (`ON`)
   - 고속도로 1차로 자동 양보(`autoKeepRightEnabled`): (`ON`)
   - 고속도로 합류차 좌측 양보(`autoMergeYieldEnabled`): (`ON`)
   - 우측 복귀 BSD 재시도 기본 횟수(`autoOvertakeReturnRetryMax`): (`2회` 후 운전자 직접 복귀 지시)
