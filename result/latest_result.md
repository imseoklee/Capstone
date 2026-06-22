# Result

- 상태: `running`
- 마지막 갱신 ROS time: `1782025058.666`
- **총 처리 시간: `계산 대기 중`** (주문 시작 → 두 AMR 모두 idle 진입)

## AMR 역할 분담

| AMR | 역할 | Idle 진입 조건 | Idle 진입 시점 |
|---|---|---|---|
| AMR1 (`/iw_hub_ros`) | **장애물(blocker) 처리** | 마지막 주문의 blocker 재배치 LOWERING 완료 | `…058.665` |
| AMR2 (`/iw_hub_ros_01`) | **타겟(target) 처리** | 마지막 주문의 target 을 PackingStation 에 내려놓음 | `—` |

> 총 처리 시간의 종료 시점 = `max(AMR1 idle, AMR2 idle)`

## 주문별 KPI

### Order 1 — target=`PalletBin_B_02`, blocker=`PalletBin_B_01`

#### AMR1 (장애물 담당)
| Phase | 소요 시간 | 시작 → 끝 |
|---|---|---|
| Nav2 → pre_dock | `72.580 s` | `…658.889 → …731.469` |
| Digging (manual dock + lift up) | `—` | `…731.469 → —` |
| Transport → stay_zone | `—` | `— → …816.415` |
| Wait at stay_zone | `175.850 s` | `…816.415 → …992.265` |
| Move to relocation | `65.600 s` | `…992.265 → …057.865` |
| Relocating + LOWERING | `0.800 s` | `…057.865 → …058.665` |
| **Order 1 AMR1 합계** | **`314.831 s`** | |

#### AMR2 (타겟 담당)
| Phase | 소요 시간 | 시작 → 끝 |
|---|---|---|
| 대기 (AMR2 start delay) | `20.185 s` | `…658.882 → …679.068` |
| Nav2 → gate (3.5 m precancel) | `51.997 s` | `…679.068 → …731.065` |
| Wait at gate (AMR1 clear) | `—` | `…731.065 → —` |
| Nav2 resume → pre_dock | `—` | `— → …837.447` |
| Digging (manual dock + lift up) | `—` | `…837.447 → —` |
| Transport reverse → shared pre_dock | `—` | `— → …973.365` |
| Nav2 → PackingStation | `—` | `…973.373 → —` |
| **Order 1 AMR2 합계** | **`72.183 s`** | |

## AMR별 누적 통계

| KPI | AMR1 (장애물) | AMR2 (타겟) |
|---|---|---|
| Nav2 이동 시간 (모든 leg 합) | `72.592 s` | `77.620 s` |
| Manual docking + lift 시간 | `0.800 s` | `0.000 s` |
| Transport/Reverse 시간 | `0.000 s` | `0.000 s` |
| Stay/Wait 대기 시간 | `175.850 s` | `20.185 s` |
| 이동 거리 (경로 적산) | `25.184 m` | `36.147 m` |
| 활성 시간 (주문 시작 → idle) | `399.777 s` | `—` |
| **Idle 진입 시점** | `…058.665` | `—` |

## 이벤트 타임스탬프 (Order 1)

| 이벤트 | ROS time |
|---|---|
| 주문 시작 (AMR1 MOVE) | `1782024658.889` |
| AMR1 첫 pre_dock 도착 | `1782024731.469` |
| AMR1 DIGGING 시작 | `1782024731.469` |
| AMR1 lift up 완료 | — |
| AMR1 stay_zone 도착 | `1782024816.415` |
| AMR2 delay 시작 | `1782024658.882` |
| AMR2 delay 종료 (Nav2 시작) | `1782024679.068` |
| AMR2 APPROACHING_GATE 시작 | `1782024731.065` |
| AMR2 WAIT_AT_GATE 시작 | `1782024733.865` |
| AMR2 Nav2 resume | — |
| AMR2 pre_dock 도착 (target) | `1782024837.447` |
| AMR2 lift up 완료 (target) | — |
| AMR2 shared pre_dock 복귀 with target | `1782024973.365` |
| AMR1 MOVE_TO_RELOCATION 시작 | `1782024992.265` |
| AMR1 relocation lift_align 완료 | `1782025057.865` |
| AMR1 LOWERING 완료 (재배치) | `1782025058.665` |
| AMR2 PackingStation 도착 | — |

