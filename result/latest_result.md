# Result

- 상태: `running`
- 마지막 갱신 ROS time: `1783312631.070`
- **총 처리 시간: `계산 대기 중`** (주문 시작 → 두 AMR 모두 idle 진입)

## AMR 역할 분담

| AMR | 역할 | Idle 진입 조건 | Idle 진입 시점 |
|---|---|---|---|
| AMR1 (`/iw_hub_ros`) | **장애물(blocker) 처리** | 마지막 주문의 blocker 재배치 LOWERING 완료 | `…631.070` |
| AMR2 (`/iw_hub_ros_01`) | **타겟(target) 처리** | 마지막 주문의 target 을 PackingStation 에 내려놓음 | `—` |

> 총 처리 시간의 종료 시점 = `max(AMR1 idle, AMR2 idle)`

## 주문별 KPI

### Order 1 — target=`PalletBin_B_02`, blocker=`PalletBin_B_01`

#### AMR1 (장애물 담당)
| Phase | 소요 시간 | 시작 → 끝 |
|---|---|---|
| Nav2 → pre_dock | `39.405 s` | `…421.808 → …461.213` |
| Digging (manual dock + lift up) | `27.155 s` | `…461.214 → …488.369` |
| Transport → stay_zone | `26.350 s` | `…488.369 → …514.719` |
| Wait at stay_zone | `70.301 s` | `…514.719 → …585.020` |
| Move to relocation | `44.501 s` | `…585.020 → …629.521` |
| Relocating + LOWERING | `1.549 s` | `…629.521 → …631.070` |
| **Order 1 AMR1 합계** | **`209.261 s`** | |

#### AMR2 (타겟 담당)
| Phase | 소요 시간 | 시작 → 끝 |
|---|---|---|
| 대기 (AMR2 start delay) | `20.184 s` | `…421.641 → …441.825` |
| Nav2 → gate (3.5 m precancel) | `27.194 s` | `…441.825 → …469.019` |
| Wait at gate (AMR1 clear) | `—` | `…469.019 → —` |
| Nav2 resume → pre_dock | `—` | `— → …528.821` |
| Digging (manual dock + lift up) | `32.147 s` | `…528.821 → …560.969` |
| Transport reverse → shared pre_dock | `14.701 s` | `…560.969 → …575.669` |
| Nav2 → PackingStation | `—` | `…575.671 → —` |
| **Order 1 AMR2 합계** | **`94.226 s`** | |

## AMR별 누적 통계

| KPI | AMR1 (장애물) | AMR2 (타겟) |
|---|---|---|
| Nav2 이동 시간 (모든 leg 합) | `39.400 s` | `44.241 s` |
| Manual docking + lift 시간 | `28.704 s` | `32.147 s` |
| Transport/Reverse 시간 | `26.350 s` | `14.701 s` |
| Stay/Wait 대기 시간 | `70.301 s` | `20.184 s` |
| 이동 거리 (경로 적산) | `26.136 m` | `34.610 m` |
| 활성 시간 (주문 시작 → idle) | `209.262 s` | `—` |
| **Idle 진입 시점** | `…631.070` | `—` |

## 이벤트 타임스탬프 (Order 1)

| 이벤트 | ROS time |
|---|---|
| 주문 시작 (AMR1 MOVE) | `1783312421.808` |
| AMR1 첫 pre_dock 도착 | `1783312461.213` |
| AMR1 DIGGING 시작 | `1783312461.214` |
| AMR1 lift up 완료 | `1783312488.369` |
| AMR1 stay_zone 도착 | `1783312514.719` |
| AMR2 delay 시작 | `1783312421.641` |
| AMR2 delay 종료 (Nav2 시작) | `1783312441.825` |
| AMR2 APPROACHING_GATE 시작 | `1783312469.019` |
| AMR2 WAIT_AT_GATE 시작 | `1783312471.020` |
| AMR2 Nav2 resume | — |
| AMR2 pre_dock 도착 (target) | `1783312528.821` |
| AMR2 lift up 완료 (target) | `1783312560.969` |
| AMR2 shared pre_dock 복귀 with target | `1783312575.669` |
| AMR1 MOVE_TO_RELOCATION 시작 | `1783312585.020` |
| AMR1 relocation lift_align 완료 | `1783312629.521` |
| AMR1 LOWERING 완료 (재배치) | `1783312631.070` |
| AMR2 PackingStation 도착 | — |

