## 요약
- 팀 정책으로 채택된 로봇·정책(자동 집기 교사, search_spin, YOLO 물품 확인, 미션 v2)을 main에 합칩니다.
- `on_ros2_ws/src`를 `ros2_ws/src`로 바꾸고, 기존 `ros2_ws/src` 패키지 7개는 지웠습니다(git 기록에는 남음).
- `ros2_ws/src/artifacts`에 `COLCON_IGNORE`를 넣어 Pi 사본의 package.xml이 colcon build에서 원본 패키지와 이름이 겹치지 않게 했습니다(`colcon list` 0개).
- 팀원 자동 교사 순서: `ros2_ws/src/lessons/13-react/AUTO_TEACH_COMMANDS_TEAM.md`

## 알려진 것
- 루트 README·docker(`COPY ros2_ws`, colcon build)·smoke_test는 지운 옛 패키지를 가리킵니다. 고칠지는 팀이 정해 주세요.
- 로봇 23에서만 확인했습니다. 다른 로봇은 도메인·팔 영점을 먼저 맞춰야 합니다.

🤖 Generated with [Claude Code](https://claude.com/claude-code)
