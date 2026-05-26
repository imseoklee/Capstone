# Result

- 상태: `running`
- 마지막 갱신 ROS time: `1779711388.943`
- **총 처리 시간: `계산 대기 중`** (주문 시작 → 두 AMR 모두 idle 진입)

## AMR 역할 분담

| AMR | 역할 | Idle 진입 조건 | Idle 진입 시점 |
|---|---|---|---|
| AMR1 (`/iw_hub_ros`) | **장애물(blocker) 처리** | 마지막 주문의 blocker 재배치 LOWERING 완료 | `…388.943` |
| AMR2 (`/iw_hub_ros_01`) | **타겟(target) 처리** | 마지막 주문의 target 을 PackingStation 에 내려놓음 | `—` |

> 총 처리 시간의 종료 시점 = `max(AMR1 idle, AMR2 idle)`

## 주문별 KPI

### Order 1 — target=`PalletBin_B_02`, blocker=`PalletBin_B_01`

#### AMR1 (장애물 담당)
| Phase | 소요 시간 | 시작 → 끝 |
|---|---|---|
| Nav2 → pre_dock | `136.180 s` | `…840.772 → …976.952` |
| Digging (manual dock + lift up) | `64.339 s` | `…976.953 → …041.292` |
| Transport → stay_zone | `64.350 s` | `…041.292 → …105.642` |
| Wait at stay_zone | `175.501 s` | `…105.642 → …281.144` |
| Move to relocation | `104.799 s` | `…281.144 → …385.942` |
| Relocating + LOWERING | `3.001 s` | `…385.942 → …388.943` |
| **Order 1 AMR1 합계** | **`548.170 s`** | |

#### AMR2 (타겟 담당)
| Phase | 소요 시간 | 시작 → 끝 |
|---|---|---|
| 대기 (AMR2 start delay) | `21.184 s` | `…839.761 → …860.945` |
| Nav2 → gate (3.5 m precancel) | `93.797 s` | `…860.945 → …954.743` |
| Wait at gate (AMR1 clear) | `—` | `…954.743 → —` |
| Nav2 resume → pre_dock | `—` | `— → …142.084` |
| Digging (manual dock + lift up) | `80.008 s` | `…142.085 → …222.092` |
| Transport reverse → shared pre_dock | `38.001 s` | `…222.092 → …260.093` |
| Nav2 → PackingStation | `—` | `…260.095 → —` |
| **Order 1 AMR2 합계** | **`232.990 s`** | |

## AMR별 누적 통계

| KPI | AMR1 (장애물) | AMR2 (타겟) |
|---|---|---|
| Nav2 이동 시간 (모든 leg 합) | `136.196 s` | `137.382 s` |
| Manual docking + lift 시간 | `67.340 s` | `80.008 s` |
| Transport/Reverse 시간 | `64.350 s` | `38.001 s` |
| Stay/Wait 대기 시간 | `175.501 s` | `21.184 s` |
| 활성 시간 (주문 시작 → idle) | `548.171 s` | `—` |
| **Idle 진입 시점** | `…388.943` | `—` |

## 이벤트 타임스탬프 (Order 1)

| 이벤트 | ROS time |
|---|---|
| 주문 시작 (AMR1 MOVE) | `1779710840.772` |
| AMR1 첫 pre_dock 도착 | `1779710976.952` |
| AMR1 DIGGING 시작 | `1779710976.953` |
| AMR1 lift up 완료 | `1779711041.292` |
| AMR1 stay_zone 도착 | `1779711105.642` |
| AMR2 delay 시작 | `1779710839.761` |
| AMR2 delay 종료 (Nav2 시작) | `1779710860.945` |
| AMR2 APPROACHING_GATE 시작 | `1779710954.743` |
| AMR2 WAIT_AT_GATE 시작 | `1779710962.342` |
| AMR2 Nav2 resume | — |
| AMR2 pre_dock 도착 (target) | `1779711142.084` |
| AMR2 lift up 완료 (target) | `1779711222.092` |
| AMR2 shared pre_dock 복귀 with target | `1779711260.093` |
| AMR1 MOVE_TO_RELOCATION 시작 | `1779711281.144` |
| AMR1 relocation lift_align 완료 | `1779711385.942` |
| AMR1 LOWERING 완료 (재배치) | `1779711388.943` |
| AMR2 PackingStation 도착 | — |

