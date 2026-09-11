# Result

- 상태: `running`
- 마지막 갱신 ROS time: `21.000`
- **총 처리 시간(주 지표): `계산 대기 중`** (미션 시작 → 모든 주문의 배달·재배치 완료 / **복귀 제외**)
- 기준: One_AMR 은 재배치가 배달보다 먼저라 '마지막 배달'이 곧 전체 완료다. v4_2 는 병렬이라 재배치가 뒤에 남으므로 `max(배달, 재배치)` 로 맞춘다.

## AMR 역할 분담

| AMR | 역할 | Idle 진입 조건 | Idle 진입 시점 |
|---|---|---|---|
| AMR1 (`/iw_hub_ros`) | **장애물(blocker) 처리** | 마지막 주문의 blocker 재배치 LOWERING 완료 | `—` |
| AMR2 (`/iw_hub_ros_01`) | **타겟(target) 처리** | 마지막 주문의 target 을 PackingStation 에 내려놓음 | `—` |

> 총 처리 시간의 종료 시점 = `max(AMR1 idle, AMR2 idle)`

## 주문별 KPI

### Order 1 — target=`PalletBin_B_02`, blocker=`PalletBin_B_01`

#### AMR1 (장애물 담당)
| Phase | 소요 시간 | 시작 → 끝 |
|---|---|---|
| 이동 | `—` | `…18.000 → —` |
| 재배치 | `—` | `— → —` |
| 재배치 | `—` | `— → —` |
| 재배치 중 대기 | `—` | `— → —` |
| 재배치 | `—` | `— → —` |
| 재배치 | `—` | `— → —` |
| 재배치 | `—` | `— → —` |
| 복귀 | `—` | `— → —` |
| **Order 1 AMR1 합계** | **`0.000 s`** | |

#### AMR2 (타겟 담당)
| Phase | 소요 시간 | 시작 → 끝 |
|---|---|---|
| 대기 | `4.000 s` | `…17.000 → …21.000` |
| 이동 | `—` | `…21.000 → —` |
| 이동 | `—` | `— → —` |
| 대기 | `—` | `— → —` |
| 재배치 | `—` | `— → —` |
| 재배치 | `—` | `— → —` |
| PackingStation 이동 | `—` | `— → —` |
| PackingStation 이동 | `—` | `— → —` |
| PackingStation 이동 | `—` | `— → —` |
| 복귀 | `—` | `— → —` |
| **Order 1 AMR2 합계** | **`4.000 s`** | |

### Order 2 — target=`PalletBin_H_02`, blocker=`PalletBin_H_01`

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
| **Order 2 AMR1 합계** | **`0.000 s`** | |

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
| **Order 2 AMR2 합계** | **`0.000 s`** | |

## AMR별 누적 통계

| KPI | AMR1 (장애물) | AMR2 (타겟) |
|---|---|---|
| Nav2 이동 시간 (모든 leg 합) | `0.000 s` | `0.000 s` |
| 이동 | `0.000 s` | `0.000 s` |
| 대기 | `0.000 s` | `4.000 s` |
| 재배치 | `0.000 s` | `0.000 s` |
| 재배치 중 대기 | `0.000 s` | `0.000 s` |
| PackingStation 이동 | `0.000 s` | `0.000 s` |
| 복귀 | `0.000 s` | `0.000 s` |
| 이동 거리 (경로 적산) | `2.289 m` | `0.000 m` |
| 활성 시간 (주문 시작 → idle) | `—` | `—` |
| **Idle 진입 시점** | `—` | `—` |

## 이벤트 타임스탬프 (Order 1)

| 이벤트 | ROS time |
|---|---|
| 주문 시작 (AMR1 MOVE) | `18.000` |
| AMR1 첫 pre_dock 도착 | — |
| AMR1 DIGGING 시작 | — |
| AMR1 lift up 완료 | — |
| AMR1 stay_zone 도착 | — |
| AMR2 delay 시작 | `17.000` |
| AMR2 delay 종료 (Nav2 시작) | `21.000` |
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

## 이벤트 타임스탬프 (Order 2)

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

