**정정: 영점 파일은 `capture_profile.json`이 아니라 Pi의 `~/arm_poses.json`입니다.**

- launch·search_spin·팔 펴기·그리퍼 표가 실제로 읽는 영점은 `~/arm_poses.json`(`_j1_front` + `_offsets`)입니다. 수업 때 자기 로봇에서 잰 값이 들어 있어야 합니다.
- 저장소에 있는 `arm_poses.json`·`capture_profile.json`의 영점(`.7563 / .0245, .6243, .0276`)은 로봇 23 값입니다. 내 Pi에 복사하지 마세요.
- 댓글로 보내 줄 것(2번만 바뀜):
  ```bash
  scp <pi 사용자>@<pi 호스트>.local:arm_poses.json .
  ```
- `zero_check.json`(직접 쟀다는 확인)은 그대로입니다. 영점이 로봇 23과 똑같은데 이 파일이 없으면 그 로봇 자료는 학습에서 빠집니다.
- 명령서 `ros2_ws/src/lessons/13-react/AUTO_TEACH_COMMANDS_TEAM.md` §2(영점 확인)·§5(넘길 것)도 고쳤습니다.
