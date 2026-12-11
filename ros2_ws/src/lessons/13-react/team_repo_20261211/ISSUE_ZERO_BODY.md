자동 교사 자료를 캔 담당 학습(VLA v5)에 합치려고 합니다. 페트·종이팩 교사를 맡은 분은 자기 로봇 기준으로 아래 값을 이 이슈 댓글로 주세요.

## 보내 줄 것
1. **로봇 번호**: 내 로봇의 `ROS_DOMAIN_ID`
2. **팔 영점 파일**: Pi의 `~/arm_poses.json`(launch·search_spin이 실제로 읽는 영점)
   ```bash
   scp <pi 사용자>@<pi 호스트>.local:arm_poses.json .
   ```
   - 저장소의 `arm_poses.json`·`capture_profile.json` 영점 `.7563 / .0245, .6243, .0276`은 로봇 23 값입니다. 내 Pi에 복사하지 말고, 각자 로봇에서 잰 값을 쓰세요.
3. **직접 쟀다는 확인 `zero_check.json`**: 영점을 잰 날짜를 넣습니다. 값이 로봇 23과 똑같은데 이 파일이 없으면 그 로봇 자료는 학습에서 빠집니다.
   ```bash
   printf '{"robot": "r%s", "measured_on_this_robot": true, "date": "%s"}\n' "$ROBOT_DOMAIN" "$(date +%F)" > zero_check.json
   ```
4. **맡은 물품** `--item` 이름(`pokeball_soda220_label` 또는 `chocoemong190_choco`/`chocoemong190_matcha`)

## 자료는 나중에
교사를 돌린 뒤 `ros2_ws/src/artifacts/auto_teach_data/<세션>/` 폴더를 넘겨 주세요. 크기 때문에 넘기는 방법(드라이브 등)은 따로 정합니다. 순서는 `ros2_ws/src/lessons/13-react/AUTO_TEACH_COMMANDS_TEAM.md`를 따릅니다.
