# Result

- 상태: `diverged`
- 마지막 갱신 ROS time: `10382.801`
- **총 처리 시간(주 지표): `239.900 s`** (미션 시작 → 모든 주문의 배달·재배치 완료 / **복귀 제외**)
- 주문당 평균: `29.988 s` (8개 주문)
- 기준: One_AMR 은 재배치가 배달보다 먼저라 '마지막 배달'이 곧 전체 완료다. v4_2 는 병렬이라 재배치가 뒤에 남으므로 `max(배달, 재배치)` 로 맞춘다.

## AMR 역할 분담

| AMR | 역할 | Idle 진입 조건 | Idle 진입 시점 |
|---|---|---|---|
| AMR1 (`/iw_hub_ros_01`) | **장애물(blocker) 처리** | 마지막 주문의 blocker 재배치 LOWERING 완료 | `—` |
| AMR2 (`/iw_hub_ros`) | **타겟(target) 처리** | 마지막 주문의 target 을 PackingStation 에 내려놓음 | `—` |

> 총 처리 시간의 종료 시점 = `max(AMR1 idle, AMR2 idle)`

## 주문별 KPI

### Order 1 — target=`PalletBin_E_02`, blocker=`PalletBin_E_01`

#### AMR1 (장애물 담당)
| Phase | 소요 시간 | 시작 → 끝 |
|---|---|---|
| 이동 | `30.050 s` | `…806.001 → …836.051` |
| 재배치 | `18.050 s` | `…836.051 → …854.101` |
| 재배치 | `7.450 s` | `…854.101 → …861.551` |
| 재배치 중 대기 | `34.250 s` | `…861.551 → …895.801` |
| 재배치 | `22.350 s` | `…895.801 → …918.151` |
| 재배치 | `7.550 s` | `…918.151 → …925.701` |
| 재배치 | `0.000 s` | `…925.701 → …925.701` |
| 복귀 | `4.150 s` | `…925.701 → …929.851` |
| **Order 1 AMR1 합계** | **`123.850 s`** | |

#### AMR2 (타겟 담당)
| Phase | 소요 시간 | 시작 → 끝 |
|---|---|---|
| 대기 | `3.800 s` | `…805.201 → …809.001` |
| 이동 | `18.800 s` | `…809.001 → …827.801` |
| 이동 | `16.400 s` | `…827.801 → …844.201` |
| 대기 | `16.600 s` | `…844.201 → …860.801` |
| 재배치 | `26.150 s` | `…860.801 → …886.951` |
| 재배치 | `4.050 s` | `…886.951 → …891.001` |
| PackingStation 이동 | `3.000 s` | `…891.001 → …894.001` |
| PackingStation 이동 | `26.300 s` | `…894.001 → …920.301` |
| PackingStation 이동 | `3.600 s` | `…920.301 → …923.901` |
| 복귀 | `5.000 s` | `…923.901 → …928.901` |
| **Order 1 AMR2 합계** | **`123.700 s`** | |

### Order 2 — target=`PalletBin_K_02`, blocker=`PalletBin_K_01`

#### AMR1 (장애물 담당)
| Phase | 소요 시간 | 시작 → 끝 |
|---|---|---|
| 이동 | `24.150 s` | `…928.901 → …953.051` |
| 재배치 | `15.850 s` | `…953.051 → …968.901` |
| 재배치 | `7.550 s` | `…968.901 → …976.451` |
| 재배치 중 대기 | `32.550 s` | `…976.451 → …009.001` |
| 재배치 | `29.350 s` | `…009.001 → …038.351` |
| 재배치 | `7.550 s` | `…038.351 → …045.901` |
| 재배치 | `0.000 s` | `…045.901 → …045.901` |
| 복귀 | `21.650 s` | `…045.901 → …067.551` |
| **Order 2 AMR1 합계** | **`138.650 s`** | |

#### AMR2 (타겟 담당)
| Phase | 소요 시간 | 시작 → 끝 |
|---|---|---|
| 대기 | `3.150 s` | `…929.851 → …933.001` |
| 이동 | `9.200 s` | `…933.001 → …942.201` |
| 이동 | `15.200 s` | `…942.201 → …957.401` |
| 대기 | `18.200 s` | `…957.401 → …975.601` |
| 재배치 | `25.350 s` | `…975.601 → …000.951` |
| 재배치 | `4.250 s` | `…000.951 → …005.201` |
| PackingStation 이동 | `2.100 s` | `…005.201 → …007.301` |
| PackingStation 이동 | `20.200 s` | `…007.301 → …027.501` |
| PackingStation 이동 | `3.600 s` | `…027.501 → …031.101` |
| 복귀 | `4.700 s` | `…031.101 → …035.801` |
| **Order 2 AMR2 합계** | **`105.950 s`** | |

### Order 3 — target=`PalletBin_B_02`, blocker=`PalletBin_B_01`

#### AMR1 (장애물 담당)
| Phase | 소요 시간 | 시작 → 끝 |
|---|---|---|
| 이동 | `34.600 s` | `…035.801 → …070.401` |
| 재배치 | `38.450 s` | `…070.401 → …108.851` |
| 재배치 | `7.750 s` | `…108.851 → …116.601` |
| 재배치 중 대기 | `—` | `…116.601 → —` |
| 재배치 | `—` | `— → —` |
| 재배치 | `—` | `— → —` |
| 재배치 | `—` | `— → —` |
| 복귀 | `—` | `— → —` |
| **Order 3 AMR1 합계** | **`80.800 s`** | |

#### AMR2 (타겟 담당)
| Phase | 소요 시간 | 시작 → 끝 |
|---|---|---|
| 대기 | `3.050 s` | `…067.551 → …070.601` |
| 이동 | `—` | `…070.601 → —` |
| 이동 | `—` | `— → —` |
| 대기 | `—` | `— → —` |
| 재배치 | `—` | `— → —` |
| 재배치 | `—` | `— → —` |
| PackingStation 이동 | `—` | `— → —` |
| PackingStation 이동 | `—` | `— → —` |
| PackingStation 이동 | `—` | `— → —` |
| 복귀 | `—` | `— → —` |
| **Order 3 AMR2 합계** | **`3.050 s`** | |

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

### Order 8 — target=`PalletBin_I_02`, blocker=`PalletBin_I_01`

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
| **Order 8 AMR1 합계** | **`0.000 s`** | |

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
| **Order 8 AMR2 합계** | **`0.000 s`** | |

## AMR별 누적 통계

| KPI | AMR1 (장애물) | AMR2 (타겟) |
|---|---|---|
| Nav2 이동 시간 (모든 leg 합) | `43.433 s` | `113.417 s` |
| 이동 | `88.800 s` | `59.600 s` |
| 대기 | `0.000 s` | `44.800 s` |
| 재배치 | `161.900 s` | `59.800 s` |
| 재배치 중 대기 | `66.800 s` | `0.000 s` |
| PackingStation 이동 | `0.000 s` | `58.800 s` |
| 복귀 | `25.800 s` | `9.700 s` |
| 이동 거리 (경로 적산) | `117.122 m` | `92.351 m` |
| 활성 시간 (주문 시작 → idle) | `—` | `—` |
| **Idle 진입 시점** | `—` | `—` |

## 이벤트 타임스탬프 (Order 1)

| 이벤트 | ROS time |
|---|---|
| 주문 시작 (AMR1 MOVE) | `9806.001` |
| AMR1 첫 pre_dock 도착 | `9836.051` |
| AMR1 DIGGING 시작 | `9836.051` |
| AMR1 lift up 완료 | `9854.101` |
| AMR1 stay_zone 도착 | `9861.551` |
| AMR2 delay 시작 | `9805.201` |
| AMR2 delay 종료 (Nav2 시작) | `9809.001` |
| AMR2 APPROACHING_GATE 시작 | `9827.801` |
| AMR2 WAIT_AT_GATE 시작 | `9844.201` |
| AMR2 Nav2 resume | `9860.801` |
| AMR2 pre_dock 도착 (target) | `9860.801` |
| AMR2 lift up 완료 (target) | `9886.951` |
| AMR2 shared pre_dock 복귀 with target | `9891.001` |
| AMR1 MOVE_TO_RELOCATION 시작 | `9895.801` |
| AMR1 relocation lift_align 완료 | `9918.151` |
| AMR1 LOWERING 완료 (재배치) | `9925.701` |
| AMR2 PackingStation 도착 | `9923.901` |

## 이벤트 타임스탬프 (Order 2)

| 이벤트 | ROS time |
|---|---|
| 주문 시작 (AMR1 MOVE) | `9928.901` |
| AMR1 첫 pre_dock 도착 | `9953.051` |
| AMR1 DIGGING 시작 | `9953.051` |
| AMR1 lift up 완료 | `9968.901` |
| AMR1 stay_zone 도착 | `9976.451` |
| AMR2 delay 시작 | `9929.851` |
| AMR2 delay 종료 (Nav2 시작) | `9933.001` |
| AMR2 APPROACHING_GATE 시작 | `9942.201` |
| AMR2 WAIT_AT_GATE 시작 | `9957.401` |
| AMR2 Nav2 resume | `9975.601` |
| AMR2 pre_dock 도착 (target) | `9975.601` |
| AMR2 lift up 완료 (target) | `10000.951` |
| AMR2 shared pre_dock 복귀 with target | `10005.201` |
| AMR1 MOVE_TO_RELOCATION 시작 | `10009.001` |
| AMR1 relocation lift_align 완료 | `10038.351` |
| AMR1 LOWERING 완료 (재배치) | `10045.901` |
| AMR2 PackingStation 도착 | `10031.101` |

## 이벤트 타임스탬프 (Order 3)

| 이벤트 | ROS time |
|---|---|
| 주문 시작 (AMR1 MOVE) | `10035.801` |
| AMR1 첫 pre_dock 도착 | `10070.401` |
| AMR1 DIGGING 시작 | `10070.401` |
| AMR1 lift up 완료 | `10108.851` |
| AMR1 stay_zone 도착 | `10116.601` |
| AMR2 delay 시작 | `10067.551` |
| AMR2 delay 종료 (Nav2 시작) | `10070.601` |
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

## 이벤트 타임스탬프 (Order 8)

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

