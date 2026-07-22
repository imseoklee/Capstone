# Changelog

One-AMR 플래너/구동 변경 이력. (실행 방법은 [README.md](README.md) 참고.)

- **latest (2026-07-07)** — One-AMR 도킹/구동 다수 수정
  - **cmd_vel 이중발행 제거 (planner-as-mux)**: 수동 도킹 중 Nav2 velocity_smoother 의 idle 0-속도가 planner 명령과 40Hz 로 섞여 실효속도 절반·스터터를 유발하던 문제. collision_monitor 출력을 `cmd_vel` → `cmd_vel_nav_out` 로 remap, planner 가 "수동 도킹 중이 아닐 때만" `cmd_vel` 로 forward → cmd_vel 단일 발행자. (`_forward_nav_cmd_vel`, one_amr_nav2_params.yaml)
  - **블로커 재픽업을 180°+후진 삽입으로 (Option A)**: 후미 포크가 팔레트에 제대로 안 실려 끌리던 문제. 타겟 임시배치 후 pre_dock 복귀 → 180° 정렬(stay_align) → 후진(stay_reverse)으로 포크를 팔레트 밑(=드롭 지점)에 넣고 lift → 재배치. 드롭 경로의 거울상. 기존 forward/reverse-insert 로직 제거.
  - **재픽업 후 pre_dock 복귀: 후진 → 전진**: Option A 후 로봇이 −y(pre_dock 방향)를 보는데 기존 로직이 +y 로 후진해 반대편으로 가던 버그 수정.
  - **재픽업 전용 저속**: 180° 회전 `repickup_align_max_angular_speed=1.0` rad/s, 후진 삽입 `repickup_reverse_speed=0.5` m/s (드롭 등 다른 flow 무영향).
  - **lift 램프 smoothstep + 2.0s** (`isaac_lift_bridge.py`): 선형 램프의 급가속(jerk)으로 팔레트가 튕기던 문제. `α²(3−2α)` S-curve + 램프 시간 증가로 부드럽게. 모든 lift/lower 에 적용. (브리지는 Isaac Script Editor 재실행 필요)
  - **직선 후진 stall 복구 부스트**: 이동 명령 중 2초간 진전 <5cm 이면 속도 상한을 풀어 2배로 밀고, 재개 시 정상 복귀. (`linear_stall_*`)
  - **타겟 재픽업 정렬 heading 수정**: 팔레트 축이 아닌 `atan2(목적지−현재)` 진행방향으로 정렬 → 스파이럴 이탈 버그 수정.
  - **pre_turn 재부스트 루프 제거 (v4_2 동일화)**: `_pre_turn_forward_step` 의 cruise-stall 재부스트 삭제 → 1회 boost 후 고정 cruise.
  - **lift bridge 단일 로봇화**: `iw_hub_ros_01` 제거 → 존재하지 않는 로봇에 대한 dynamic_control `Invalid handle` 에러 폭주 제거.
  - **Nav2 실행 명령 통일**: `ros2 launch amr_navigation nav2.launch.py` (개별 launch + One-AMR 기본값 wrapper, 단일 로봇).
  - 기타: `KeyError('lift_publish_remaining')` 가드, 재픽업 forward offset 0.25.

- version 2
  - 수정사항: 제자리 회전속도 높임 `(최소 0.3 -> 0.4)`
  - lift driver 값 상승 `(100000 -> 200000)`
  - AMR2 출발 지연 변경 `(10초 -> 20초)`

- version 3 (2026-05-22)
  - **제자리 회전 부스팅 제거 메커니즘 (v4)**
    - `rotation_breakaway_boost_done` 플래그 도입 — 첫 stiction-break 이후 1 회 고정.
    - `pre_turn_forward` / `lift_align` 두 phase 에서 stall 재발동 차단 (boost ramp 0.7→2.0 rad/s 가 두 번 다시 안 일어남).
    - `_pre_turn_forward_step` 자체에서 헬퍼 우회 — boost 완료 후엔 `post_breakthrough_ceiling` (unloaded 0.6 / loaded 0.5 rad/s) 고정 cruise + 10° → 8° 선형 brake band.
    - 종료 조건 단순화 — `|yaw_error| ≤ pre_turn_heading_stop_tolerance (8°)` 시 즉시 dock 진입, `start_settle` 우회.
  - **Capstone_workspace 의 pre_turn_forward 동작 100 % 이식 (v5)**
    - "정지마찰을 깨는 동안만 회전힘 증가, 회전 시작 후엔 Capstone_workspace 파라미터 그대로" 라는 원칙으로 통일.
    - `_pre_turn_forward_step` 의 post-boost cruise+brake band 를 제거 — boost 완료 후엔 `post_breakthrough_ceiling` 고정 cruise 만 발행, `|yaw_error| ≤ stop_tolerance (8°)` 도달 시 즉시 정지하고 dock 진입.
    - 사용되지 않게 된 `pre_turn_brake_start_tolerance` YAML 키 제거 (Python 선언만 남겨 backward-compat 유지).
    - 파라미터 sync: `in_place_breakaway_post_breakthrough_ceiling_unloaded` 0.5 → 0.6 (Capstone_workspace 와 동일).
    - 결과: `_apply_in_place_rotation_breakaway_boost` 가 stiction-break 시점에만 회전힘을 0.7 → 2.0 rad/s 로 ramp 하고, 회전 시작 직후 unloaded 0.6 / loaded 0.5 rad/s 단일 속도로 cruise — Capstone_workspace 와 동일 거동.
  - **Capstone_workspace 의 align 방식 이식**
    - `_run_forward_in_place_rotation_step` / `_run_reverse_in_place_rotation_step` / `_apply_in_place_rotation_breakaway_boost` 의 floor 주입 (`in_place_min_angular_speed`) 완전 제거 — brake curve 가 `|yaw_error|` 비례로 cmd 를 0 까지 자연 감속.
    - `in_place_breakaway_moving_floor_scale_window` (0.30) 도입 — moving 단계에서 `moving_floor` 를 `|yaw_error|` 비례로 축소.
    - `lift_align_loaded_max_angular_speed` (0.5) 분리 — unloaded 0.4 / loaded 0.5.
    - `in_place_breakaway_lift_align_static_max_angular_speed` (1.2) — lift_align 전용 boost ceiling.
    - YAML: `pre_turn_min_angular_speed: 0.3 → 0.0`, `lift_align_min_angular_speed: 0.9 → 0.15`, `lift_align_loaded_min_angular_speed: 0.4 → 0.20`, `pre_turn_heading_stop_tolerance: 0.10 → 0.1396 (8°)`.
  - **RELOCATING 패턴 적용 (적재 마찰로 wait_pose drop 시 lift_align 정지 회피)**
    - 신규 phase `wait_pose_align_forward` — reverse 로 wait_pose 도착 후 0.4 m forward dock (선형 0.12 m/s + heading 보정) 으로 yaw 미세 정렬한 뒤 `pre_lift_stop` 진입.
    - 적용 대상 3 곳: `_stay_reverse_step` 의 target/blocker drop 분기, `_target_wait_reverse_step` 의 도착.
    - 신규 파라미터: `wait_pose_align_forward_distance` (0.4), `wait_pose_align_forward_speed` (0.12), `wait_pose_align_heading_gain` (1.4), `wait_pose_align_max_angular_speed` (0.45).
  - **stay_reverse 운동량 흡수 (Option E)**
    - `wait_pose_align_forward` 진입 직후 `wait_pose_align_initial_stop_sec` (1.0 초) 동안 cmd_vel(0,0) 만 발행 — stay_reverse 의 -1.2 m/s 운동량이 +Y drift 로 새는 것을 방지.
    - 정지 동안 `wait_pose_align_start_pose` 매 cycle 갱신 → forward 거리 측정은 "관성 흡수된 시점부터" 시작.
  - **`_move_to_relocation_step` 동적 heading (Option A)**
    - 기존: 시작 시점에 계산된 `target_heading` 을 fix → 측면 drift 시 pre_dock 옆을 스쳐 지나가는 버그.
    - 수정: 매 cycle 마다 `base_heading = atan2(pre_dock - current)` 로 재계산. 거리 ≤ arrival tolerance 안에서는 stored heading 유지 (oscillation 방지).
  - **pre_dock arrival tolerance 완화: 0.1 m → 0.2 m**
    - Option A 적용 후에도 측면 drift 로 최소 도달 거리 0.171 m (= 미달 0.071 m) 발생. `_move_to_relocation_step` 의 회전 cap 한계로 sharp course correction 불가.
    - one_amr return-to-pre_dock 시퀀스는 그 직후 forward dock 으로 다시 미세 정렬되므로 0.2 m 오차는 후속 단계에 영향 없음.
  - **블로커 re-pickup 충돌 수정 + AMR forward-shift 보정 (`_get_blocker_repickup_destination`)**
    - 기존: drop pose + 0.5 m forward 의 hardcoded offset → AMR 이 target_wait_pose 에서 blocker_wait_pose 까지 +Y 직진하면서 충돌 (Isaac Sim physics 폭주).
    - 1차 수정: drop pose 그대로 (offset 0) — 충돌 회피.
    - 2차 수정: 새 파라미터 `blocker_repickup_forward_offset = 0.5 m` 로 복원. AMR base_link 가 lift_joint 보다 앞쪽으로 쏠려있어 drop pose 그대로 가면 lift 가 pallet 뒤쪽에 위치 → 0.5 m 더 이동해서 lift 를 pallet 중앙에 정렬. 충돌 회피와 정확한 pickup 둘 다 달성하려면 Option A (dynamic heading) + arrival tolerance 완화 (0.2 m) + base_link 보정이 함께 적용되어야 함.
  - **Target 두 번째 dig 시 dock_forward 추가 거리 (`target_dig_extra_forward_distance`)**
    - 신규 파라미터: 기본 0.5 m. `_dock_forward_step` 에서 `dock_forward_extra_distance` 가 docking_state 에 세팅돼 있으면 `dock_entry_offset` 에 추가로 더해서 더 멀리 forward 이동.
    - `_move_to_relocation_step` 의 `return_for_target_dig` → `target_second_dig` 분기에서 `_start_docking_from_current_pose` 호출 직후 이 값을 docking_state 에 세팅.
    - blocker re-pickup 의 forward shift 보정과 같은 이유 — AMR base_link 가 lift 보다 앞쪽으로 쏠려있어, target 원래 위치에서 그대로 멈추면 lift 가 pallet 보다 뒤쪽 → 0.5 m 더 가서 정렬.
  - **wait_pose 거리 확장: `amr1_retreat_distance` 2.0 m → 2.5 m**
    - blocker_pallet_wait_pose 와 target_pallet_wait_pose 모두 pre_dock 으로부터 2.5 m 떨어진 곳에 배치 (pre_dock 양쪽 대칭, 두 wait_pose 간 거리 5.0 m).
    - 후속 forward dock alignment + drop 위치 +0.5 m offset 적용 시 pallet 들이 서로 더 멀어져 동선 충돌 위험 감소.
  - **`_move_to_relocation_step` 의 unloaded 회전 cap 정상화**
    - 기존: `max_angular = angular_limit × loaded_rotation_speed_scale (0.3)` 로 carrying_load 와 무관하게 70 % 감소 — MOVE_TO_BLOCKER_WAIT_POSE / MOVE_TO_TARGET_WAIT_POSE (unloaded 전진) 에서 측면 drift 시 보정 능력 부족.
    - 수정: `carrying_load=True` 일 때만 scale 적용. 빈 상태에서는 `angular_limit` 그대로 사용 → 회전 cap 이 unloaded 일 때 0.165 → 0.55 rad/s 로 회복.
  - **빌드 가이드 명확화**: 워크스페이스가 3-layer overlay (`humble_ws` + `amr_one_ws` + `amr_multi_ws`) 로 분리되어 있으므로, one-AMR 코드 수정 시 반드시 `amr_one_ws` 에서 `colcon build --packages-select amr_navigation` 실행 후 `use_one_amr_env.sh` 를 source 해야 새 코드가 반영됨. `humble_ws` 에서 빌드하면 install 위치가 달라서 효과 없음.

---

## 2대 독립 병렬 + 반복 실험 확장 (2026-07-20)

- **2대 독립 병렬 (옵션 B)**: 플래너를 로봇마다 1개씩 2인스턴스로 실행(`robot_namespace` 파라미터로 자기 로봇 1대만 담당). `independent_mode`(기본 True)로 협업(gate-wait/stay_zone/replace-safety) 우회. lift_cmd/target_visual/result 를 로봇별 파일로 분리(race 방지).
- **로봇별 전용 PackingStation**: `PackingStation_01`(AMR1) / `PackingStation_02`(AMR2) 로 배달지 분리 → 공유 PackingStation 충돌 제거. launch `packing_station_prim` 로봇별 주입.
- **target_visual union**: 브리지가 로봇별 `target_visual_<ns>.json` 을 합쳐 highlight → 다중주문 시 여러 팔레트 동시 노란색.
- **반복 실험 자동화 (Phase 4)**: `experiment_runner` coordinator + 브리지 reset IPC(로봇 teleport 초기위치 + 팔레트 복원 + lift 0) + 플래너 `/experiment/trial_seq` 재plan. `repeat_count:=N` 으로 같은 주문 N회 무인 반복, `result/summary.json` 에 평균/표준편차.
- **튜닝**: `stay_align_max_angular_speed`/`target_wait_align_max_angular_speed` 3.0→1.1, 타겟 재픽업에도 재픽업 저속 override 적용, local costmap 10×10→5×5.
