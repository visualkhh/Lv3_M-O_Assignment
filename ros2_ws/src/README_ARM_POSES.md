# ⚠ 이 폴더의 `arm_poses.json`은 로봇 23 전용입니다 — Pi에 복사하지 마세요

- `arm_poses.json`(`_j1_front` 0.7563, `_offsets` [0.0245, 0.6243, 0.0276])은 **로봇 23의 팔 모터 영점**입니다.
- Pi의 `~/arm_poses.json`은 launch·search_spin·팔 펴기(smooth)·그리퍼 표가 실제로 읽는 영점입니다. 다른 로봇에 이 값을 넣으면 팔 자세가 틀어져 **펴기·집기 때 부딪힐 수 있습니다.**
- 각 로봇 Pi에는 수업 때 **자기 로봇에서 잰** `~/arm_poses.json`이 있어야 합니다. 확인: `ssh <pi> cat ~/arm_poses.json` — 없거나 위 값과 똑같으면 실행하지 말고 캔 담당에게 묻습니다.
- 이 파일은 PC 쪽 시험·재생 도구가 읽어서 이름을 바꾸지 않고 둡니다.
- 자세한 순서: `ros2_ws/src/lessons/13-react/AUTO_TEACH_COMMANDS_TEAM.md` §2.
