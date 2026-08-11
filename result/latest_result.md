# Result

- 상태: `running`
- 마지막 갱신 ROS time: `10591.551`
- **총 처리 시간(주 지표): `221.550 s`** (미션 시작 → 모든 주문의 배달·재배치 완료 / **복귀 제외**)
- 주문당 평균: `31.650 s` (7개 주문)
- 기준: One_AMR 은 재배치가 배달보다 먼저라 '마지막 배달'이 곧 전체 완료다. v4_2 는 병렬이라 재배치가 뒤에 남으므로 `max(배달, 재배치)` 로 맞춘다.

## AMR 역할 분담

| AMR | 역할 | Idle 진입 조건 | Idle 진입 시점 |
|---|---|---|---|
| AMR1 (`/iw_hub_ros`) | **장애물(blocker) 처리** | 마지막 주문의 blocker 재배치 LOWERING 완료 | `—` |
| AMR2 (`/iw_hub_ros_01`) | **타겟(target) 처리** | 마지막 주문의 target 을 PackingStation 에 내려놓음 | `—` |

> 총 처리 시간의 종료 시점 = `max(AMR1 idle, AMR2 idle)`

## 주문별 KPI

### Order 1 — target=`PalletBin_E_02`, blocker=`PalletBin_E_01`

#### AMR1 (장애물 담당)
| Phase | 소요 시간 | 시작 → 끝 |
|---|---|---|
| 이동 | `22.350 s` | `…370.001 → …392.351` |
| 재배치 | `21.850 s` | `…392.351 → …414.201` |
| 재배치 | `7.450 s` | `…414.201 → …421.651` |
| 재배치 중 대기 | `37.950 s` | `…421.651 → …459.601` |
| 재배치 | `24.750 s` | `…459.601 → …484.351` |
| 재배치 | `7.550 s` | `…484.351 → …491.901` |
| 재배치 | `0.000 s` | `…491.901 → …491.901` |
| 복귀 | `4.050 s` | `…491.901 → …495.951` |
| **Order 1 AMR1 합계** | **`125.950 s`** | |

#### AMR2 (타겟 담당)
| Phase | 소요 시간 | 시작 → 끝 |
|---|---|---|
| 대기 | `3.083 s` | `…369.917 → …373.001` |
| 이동 | `24.400 s` | `…373.001 → …397.401` |
| 이동 | `5.200 s` | `…397.401 → …402.601` |
| 대기 | `18.200 s` | `…402.601 → …420.801` |
| 재배치 | `28.100 s` | `…420.801 → …448.901` |
| 재배치 | `4.350 s` | `…448.901 → …453.251` |
| PackingStation 이동 | `3.000 s` | `…453.251 → …456.251` |
| PackingStation 이동 | `29.050 s` | `…456.251 → …485.301` |
| PackingStation 이동 | `3.600 s` | `…485.301 → …488.901` |
| 복귀 | `4.450 s` | `…488.901 → …493.351` |
| **Order 1 AMR2 합계** | **`123.433 s`** | |

### Order 2 — target=`PalletBin_K_02`, blocker=`PalletBin_K_01`

#### AMR1 (장애물 담당)
| Phase | 소요 시간 | 시작 → 끝 |
|---|---|---|
| 이동 | `21.900 s` | `…493.351 → …515.251` |
| 재배치 | `17.150 s` | `…515.251 → …532.401` |
| 재배치 | `7.450 s` | `…532.401 → …539.851` |
| 재배치 중 대기 | `33.350 s` | `…539.851 → …573.201` |
| 재배치 | `—` | `…573.201 → —` |
| 재배치 | `—` | `— → —` |
| 재배치 | `—` | `— → —` |
| 복귀 | `—` | `— → —` |
| **Order 2 AMR1 합계** | **`79.850 s`** | |

#### AMR2 (타겟 담당)
| Phase | 소요 시간 | 시작 → 끝 |
|---|---|---|
| 대기 | `3.050 s` | `…495.951 → …499.001` |
| 이동 | `7.400 s` | `…499.001 → …506.401` |
| 이동 | `18.200 s` | `…506.401 → …524.601` |
| 대기 | `14.400 s` | `…524.601 → …539.001` |
| 재배치 | `26.400 s` | `…539.001 → …565.401` |
| 재배치 | `4.050 s` | `…565.401 → …569.451` |
| PackingStation 이동 | `2.100 s` | `…569.451 → …571.551` |
| PackingStation 이동 | `20.000 s` | `…571.551 → …591.551` |
| PackingStation 이동 | `—` | `…591.551 → —` |
| 복귀 | `—` | `— → —` |
| **Order 2 AMR2 합계** | **`95.600 s`** | |

### Order 3 — target=`PalletBin_B_02`, blocker=`PalletBin_B_01`

#### AMR1 (장애물 담당)
| Phase | 소요 시간 | 시작 → 끝 |
|---|---|---|
| 이동 | `—` | `— → —` |
| 재배치 | `—` | `— → —` |
| 재배치 | `—` | `— → —` |
| 재배치 중 대기 | `—` | `— → —` |
| 재배치 | `—` | `— → —` |
| 재배치 | `—` | `— → —` |
| 재배치 | `—` | `— → —` |
| 복귀 | `—` | `— → —` |
| **Order 3 AMR1 합계** | **`0.000 s`** | |

#### AMR2 (타겟 담당)
| Phase | 소요 시간 | 시작 → 끝 |
|---|---|---|
| 대기 | `—` | `— → —` |
| 이동 | `—` | `— → —` |
| 이동 | `—` | `— → —` |
| 대기 | `—` | `— → —` |
| 재배치 | `—` | `— → —` |
| 재배치 | `—` | `— → —` |
| PackingStation 이동 | `—` | `— → —` |
| PackingStation 이동 | `—` | `— → —` |
| PackingStation 이동 | `—` | `— → —` |
| 복귀 | `—` | `— → —` |
| **Order 3 AMR2 합계** | **`0.000 s`** | |

### Order 4 — target=`PalletBin_H_02`, blocker=`PalletBin_H_01`

#### AMR1 (장애물 담당)
| Phase | 소요 시간 | 시작 → 끝 |
|---|---|---|
| 이동 | `—` | `— → —` |
| 재배치 | `—` | `— → —` |
| 재배치 | `—` | `— → —` |
| 재배치 중 대기 | `—` | `— → —` |
| 재배치 | `—` | `— → —` |
| 재배치 | `—` | `— → —` |
| 재배치 | `—` | `— → —` |
| 복귀 | `—` | `— → —` |
| **Order 4 AMR1 합계** | **`0.000 s`** | |

#### AMR2 (타겟 담당)
| Phase | 소요 시간 | 시작 → 끝 |
|---|---|---|
| 대기 | `—` | `— → —` |
| 이동 | `—` | `— → —` |
| 이동 | `—` | `— → —` |
| 대기 | `—` | `— → —` |
| 재배치 | `—` | `— → —` |
| 재배치 | `—` | `— → —` |
| PackingStation 이동 | `—` | `— → —` |
| PackingStation 이동 | `—` | `— → —` |
| PackingStation 이동 | `—` | `— → —` |
| 복귀 | `—` | `— → —` |
| **Order 4 AMR2 합계** | **`0.000 s`** | |

### Order 5 — target=`PalletBin_F_02`, blocker=`PalletBin_F_01`

#### AMR1 (장애물 담당)
| Phase | 소요 시간 | 시작 → 끝 |
|---|---|---|
| 이동 | `—` | `— → —` |
| 재배치 | `—` | `— → —` |
| 재배치 | `—` | `— → —` |
| 재배치 중 대기 | `—` | `— → —` |
| 재배치 | `—` | `— → —` |
| 재배치 | `—` | `— → —` |
| 재배치 | `—` | `— → —` |
| 복귀 | `—` | `— → —` |
| **Order 5 AMR1 합계** | **`0.000 s`** | |

#### AMR2 (타겟 담당)
| Phase | 소요 시간 | 시작 → 끝 |
|---|---|---|
| 대기 | `—` | `— → —` |
| 이동 | `—` | `— → —` |
| 이동 | `—` | `— → —` |
| 대기 | `—` | `— → —` |
| 재배치 | `—` | `— → —` |
| 재배치 | `—` | `— → —` |
| PackingStation 이동 | `—` | `— → —` |
| PackingStation 이동 | `—` | `— → —` |
| PackingStation 이동 | `—` | `— → —` |
| 복귀 | `—` | `— → —` |
| **Order 5 AMR2 합계** | **`0.000 s`** | |

### Order 6 — target=`PalletBin_L_02`, blocker=`PalletBin_L_01`

#### AMR1 (장애물 담당)
| Phase | 소요 시간 | 시작 → 끝 |
|---|---|---|
| 이동 | `—` | `— → —` |
| 재배치 | `—` | `— → —` |
| 재배치 | `—` | `— → —` |
| 재배치 중 대기 | `—` | `— → —` |
| 재배치 | `—` | `— → —` |
| 재배치 | `—` | `— → —` |
| 재배치 | `—` | `— → —` |
| 복귀 | `—` | `— → —` |
| **Order 6 AMR1 합계** | **`0.000 s`** | |

#### AMR2 (타겟 담당)
| Phase | 소요 시간 | 시작 → 끝 |
|---|---|---|
| 대기 | `—` | `— → —` |
| 이동 | `—` | `— → —` |
| 이동 | `—` | `— → —` |
| 대기 | `—` | `— → —` |
| 재배치 | `—` | `— → —` |
| 재배치 | `—` | `— → —` |
| PackingStation 이동 | `—` | `— → —` |
| PackingStation 이동 | `—` | `— → —` |
| PackingStation 이동 | `—` | `— → —` |
| 복귀 | `—` | `— → —` |
| **Order 6 AMR2 합계** | **`0.000 s`** | |

### Order 7 — target=`PalletBin_C_02`, blocker=`PalletBin_C_01`

#### AMR1 (장애물 담당)
| Phase | 소요 시간 | 시작 → 끝 |
|---|---|---|
| 이동 | `—` | `— → —` |
| 재배치 | `—` | `— → —` |
| 재배치 | `—` | `— → —` |
| 재배치 중 대기 | `—` | `— → —` |
| 재배치 | `—` | `— → —` |
| 재배치 | `—` | `— → —` |
| 재배치 | `—` | `— → —` |
| 복귀 | `—` | `— → —` |
| **Order 7 AMR1 합계** | **`0.000 s`** | |

#### AMR2 (타겟 담당)
| Phase | 소요 시간 | 시작 → 끝 |
|---|---|---|
| 대기 | `—` | `— → —` |
| 이동 | `—` | `— → —` |
| 이동 | `—` | `— → —` |
| 대기 | `—` | `— → —` |
| 재배치 | `—` | `— → —` |
| 재배치 | `—` | `— → —` |
| PackingStation 이동 | `—` | `— → —` |
| PackingStation 이동 | `—` | `— → —` |
| PackingStation 이동 | `—` | `— → —` |
| 복귀 | `—` | `— → —` |
| **Order 7 AMR2 합계** | **`0.000 s`** | |

## AMR별 누적 통계

| KPI | AMR1 (장애물) | AMR2 (타겟) |
|---|---|---|
| Nav2 이동 시간 (모든 leg 합) | `36.400 s` | `87.850 s` |
| 이동 | `44.250 s` | `55.200 s` |
| 대기 | `0.000 s` | `38.733 s` |
| 재배치 | `86.200 s` | `62.900 s` |
| 재배치 중 대기 | `71.300 s` | `0.000 s` |
| PackingStation 이동 | `0.000 s` | `57.750 s` |
| 복귀 | `4.050 s` | `4.450 s` |
| 이동 거리 (경로 적산) | `63.852 m` | `94.066 m` |
| 활성 시간 (주문 시작 → idle) | `—` | `—` |
| **Idle 진입 시점** | `—` | `—` |

## 이벤트 타임스탬프 (Order 1)

| 이벤트 | ROS time |
|---|---|
| 주문 시작 (AMR1 MOVE) | `10370.001` |
| AMR1 첫 pre_dock 도착 | `10392.351` |
| AMR1 DIGGING 시작 | `10392.351` |
| AMR1 lift up 완료 | `10414.201` |
| AMR1 stay_zone 도착 | `10421.651` |
| AMR2 delay 시작 | `10369.917` |
| AMR2 delay 종료 (Nav2 시작) | `10373.001` |
| AMR2 APPROACHING_GATE 시작 | `10397.401` |
| AMR2 WAIT_AT_GATE 시작 | `10402.601` |
| AMR2 Nav2 resume | `10420.801` |
| AMR2 pre_dock 도착 (target) | `10420.801` |
| AMR2 lift up 완료 (target) | `10448.901` |
| AMR2 shared pre_dock 복귀 with target | `10453.251` |
| AMR1 MOVE_TO_RELOCATION 시작 | `10459.601` |
| AMR1 relocation lift_align 완료 | `10484.351` |
| AMR1 LOWERING 완료 (재배치) | `10491.901` |
| AMR2 PackingStation 도착 | `10488.901` |

## 이벤트 타임스탬프 (Order 2)

| 이벤트 | ROS time |
|---|---|
| 주문 시작 (AMR1 MOVE) | `10493.351` |
| AMR1 첫 pre_dock 도착 | `10515.251` |
| AMR1 DIGGING 시작 | `10515.251` |
| AMR1 lift up 완료 | `10532.401` |
| AMR1 stay_zone 도착 | `10539.851` |
| AMR2 delay 시작 | `10495.951` |
| AMR2 delay 종료 (Nav2 시작) | `10499.001` |
| AMR2 APPROACHING_GATE 시작 | `10506.401` |
| AMR2 WAIT_AT_GATE 시작 | `10524.601` |
| AMR2 Nav2 resume | `10539.001` |
| AMR2 pre_dock 도착 (target) | `10539.001` |
| AMR2 lift up 완료 (target) | `10565.401` |
| AMR2 shared pre_dock 복귀 with target | `10569.451` |
| AMR1 MOVE_TO_RELOCATION 시작 | `10573.201` |
| AMR1 relocation lift_align 완료 | — |
| AMR1 LOWERING 완료 (재배치) | — |
| AMR2 PackingStation 도착 | — |

## 이벤트 타임스탬프 (Order 3)

| 이벤트 | ROS time |
|---|---|
| 주문 시작 (AMR1 MOVE) | — |
| AMR1 첫 pre_dock 도착 | — |
| AMR1 DIGGING 시작 | — |
| AMR1 lift up 완료 | — |
| AMR1 stay_zone 도착 | — |
| AMR2 delay 시작 | — |
| AMR2 delay 종료 (Nav2 시작) | — |
| AMR2 APPROACHING_GATE 시작 | — |
| AMR2 WAIT_AT_GATE 시작 | — |
| AMR2 Nav2 resume | — |
| AMR2 pre_dock 도착 (target) | — |
| AMR2 lift up 완료 (target) | — |
| AMR2 shared pre_dock 복귀 with target | — |
| AMR1 MOVE_TO_RELOCATION 시작 | — |
| AMR1 relocation lift_align 완료 | — |
| AMR1 LOWERING 완료 (재배치) | — |
| AMR2 PackingStation 도착 | — |

## 이벤트 타임스탬프 (Order 4)

| 이벤트 | ROS time |
|---|---|
| 주문 시작 (AMR1 MOVE) | — |
| AMR1 첫 pre_dock 도착 | — |
| AMR1 DIGGING 시작 | — |
| AMR1 lift up 완료 | — |
| AMR1 stay_zone 도착 | — |
| AMR2 delay 시작 | — |
| AMR2 delay 종료 (Nav2 시작) | — |
| AMR2 APPROACHING_GATE 시작 | — |
| AMR2 WAIT_AT_GATE 시작 | — |
| AMR2 Nav2 resume | — |
| AMR2 pre_dock 도착 (target) | — |
| AMR2 lift up 완료 (target) | — |
| AMR2 shared pre_dock 복귀 with target | — |
| AMR1 MOVE_TO_RELOCATION 시작 | — |
| AMR1 relocation lift_align 완료 | — |
| AMR1 LOWERING 완료 (재배치) | — |
| AMR2 PackingStation 도착 | — |

## 이벤트 타임스탬프 (Order 5)

| 이벤트 | ROS time |
|---|---|
| 주문 시작 (AMR1 MOVE) | — |
| AMR1 첫 pre_dock 도착 | — |
| AMR1 DIGGING 시작 | — |
| AMR1 lift up 완료 | — |
| AMR1 stay_zone 도착 | — |
| AMR2 delay 시작 | — |
| AMR2 delay 종료 (Nav2 시작) | — |
| AMR2 APPROACHING_GATE 시작 | — |
| AMR2 WAIT_AT_GATE 시작 | — |
| AMR2 Nav2 resume | — |
| AMR2 pre_dock 도착 (target) | — |
| AMR2 lift up 완료 (target) | — |
| AMR2 shared pre_dock 복귀 with target | — |
| AMR1 MOVE_TO_RELOCATION 시작 | — |
| AMR1 relocation lift_align 완료 | — |
| AMR1 LOWERING 완료 (재배치) | — |
| AMR2 PackingStation 도착 | — |

## 이벤트 타임스탬프 (Order 6)

| 이벤트 | ROS time |
|---|---|
| 주문 시작 (AMR1 MOVE) | — |
| AMR1 첫 pre_dock 도착 | — |
| AMR1 DIGGING 시작 | — |
| AMR1 lift up 완료 | — |
| AMR1 stay_zone 도착 | — |
| AMR2 delay 시작 | — |
| AMR2 delay 종료 (Nav2 시작) | — |
| AMR2 APPROACHING_GATE 시작 | — |
| AMR2 WAIT_AT_GATE 시작 | — |
| AMR2 Nav2 resume | — |
| AMR2 pre_dock 도착 (target) | — |
| AMR2 lift up 완료 (target) | — |
| AMR2 shared pre_dock 복귀 with target | — |
| AMR1 MOVE_TO_RELOCATION 시작 | — |
| AMR1 relocation lift_align 완료 | — |
| AMR1 LOWERING 완료 (재배치) | — |
| AMR2 PackingStation 도착 | — |

## 이벤트 타임스탬프 (Order 7)

| 이벤트 | ROS time |
|---|---|
| 주문 시작 (AMR1 MOVE) | — |
| AMR1 첫 pre_dock 도착 | — |
| AMR1 DIGGING 시작 | — |
| AMR1 lift up 완료 | — |
| AMR1 stay_zone 도착 | — |
| AMR2 delay 시작 | — |
| AMR2 delay 종료 (Nav2 시작) | — |
| AMR2 APPROACHING_GATE 시작 | — |
| AMR2 WAIT_AT_GATE 시작 | — |
| AMR2 Nav2 resume | — |
| AMR2 pre_dock 도착 (target) | — |
| AMR2 lift up 완료 (target) | — |
| AMR2 shared pre_dock 복귀 with target | — |
| AMR1 MOVE_TO_RELOCATION 시작 | — |
| AMR1 relocation lift_align 완료 | — |
| AMR1 LOWERING 완료 (재배치) | — |
| AMR2 PackingStation 도착 | — |

