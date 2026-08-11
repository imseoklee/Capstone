# Result

- 상태: `completed`
- 마지막 갱신 ROS time: `2751.800`

## 결과
- DIGGING 시간: `68.000 s`
  AMR1이 DIGGING을 시작한 순간부터 AMR1이 target pallet을 lift한 뒤 shared pre_dock으로 복귀 완료하기 전까지
- RELOCATE 시간: `21.350 s`
  AMR1이 MOVE_TO_RELOCATION을 시작한 순간부터 LOWERING을 완료할 때까지
- 전체 시간: `205.350 s`
  첫 번째 AMR이 움직이기 시작한 순간부터 마지막 팔레트가 PackingStation에서 사라질 때까지
- AMR1 Nav2 이동 시간: `49.567 s`
  AMR1이 Nav2로 이동한 총 시간 (모든 leg 합계)

## 이벤트 시각
- AMR1 MOVE 시작 (주문 시작): `2520.000`
- AMR1 첫 shared pre_dock 도착: `2535.950`
- AMR1 DIGGING 시작: `2535.950`
- AMR1 target pallet lift 후 shared pre_dock 복귀 완료: `2603.950`
- AMR1 blocker_pallet_wait_pose 도착: `2563.100`
- AMR1 MOVE_TO_RELOCATION 시작: `2662.450`
- AMR1 blocker pallet 재배치 완료 (LOWERING 완료): `2683.800`
- AMR1 초기 위치 도착: `2751.717`
- 마지막 팔레트 PackingStation 소멸 (회차 종료): `2725.350`
