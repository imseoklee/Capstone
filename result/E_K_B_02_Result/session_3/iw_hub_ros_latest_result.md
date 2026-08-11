# Result

- 상태: `diverged`
- 마지막 갱신 ROS time: `5443.400`

## 결과
- DIGGING 시간: `70.200 s`
  AMR1이 DIGGING을 시작한 순간부터 AMR1이 target pallet을 lift한 뒤 shared pre_dock으로 복귀 완료하기 전까지
- RELOCATE 시간: `21.100 s`
  AMR1이 MOVE_TO_RELOCATION을 시작한 순간부터 LOWERING을 완료할 때까지
- 전체 시간(복귀 포함): `274.684 s`
  첫 번째 AMR이 움직이기 시작한 순간부터 모든 AMR이 초기 위치로 복귀 완료할 때까지
- 작업 시간(복귀 제외): `계산 대기 중`
  첫 번째 AMR이 움직이기 시작한 순간부터 마지막 팔레트가 PackingStation에서 사라질 때까지
- 복귀 시간: `계산 대기 중`
  마지막 팔레트가 사라진 순간부터 모든 AMR이 초기 위치로 복귀 완료할 때까지
- AMR1 Nav2 이동 시간: `20.350 s`
  AMR1이 Nav2로 이동한 총 시간 (모든 leg 합계)

## 이벤트 시각
- AMR1 MOVE 시작 (주문 시작): `4976.000`
- AMR1 첫 shared pre_dock 도착: `4999.300`
- AMR1 DIGGING 시작: `4999.300`
- AMR1 target pallet lift 후 shared pre_dock 복귀 완료: `5069.500`
- AMR1 blocker_pallet_wait_pose 도착: `5027.800`
- AMR1 MOVE_TO_RELOCATION 시작: `5121.000`
- AMR1 blocker pallet 재배치 완료 (LOWERING 완료): `5142.100`
- AMR1 초기 위치 도착: `대기 중`
- 마지막 팔레트 PackingStation 소멸 (회차 종료): `대기 중`
