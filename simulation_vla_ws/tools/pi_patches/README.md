# Pi 수정 기록

로봇 Pi(`~/waffle_mpx/src`)에서 직접 고친 내용 중 스크립트로 남은 것이다. 2026-12-09에 PC의 `/tmp` 스크래치패드에서 만들어 ssh로 Pi에서 실행했고, 실행 결과는 세션 기록(6bf716f9)으로 확인했다. 저장소 [`robot-overlay/`](../../robot-overlay/)에는 이 변경이 들어 있지 않다.

다시 돌리는 용도가 아니라 Pi에 무엇을 바꿨는지 남기는 기록이다. 각 스크립트는 그때 Pi 파일의 문자열을 찾아 바꾸므로, 팀 작업공간이 바뀐 지금은 `assert`에서 멈출 수 있다. 바꾸기 전 파일은 Pi 홈에 `*.before-*`로 백업했다.

| 순서 | 파일 | 실행 (KST) | 바꾼 것 |
|---|---|---|---|
| 1 | `1_launch_cameras.py` | 12-09 15:18 | `robot.launch.py`: 손목 D435 컬러·깊이 프로필을 `camera_profile` 인자로(기본 640,360,30), Pi 카메라 노드(`scripts/pi_camera_node.py`, 400×300 30 fps)와 `pi_camera*` 인자. `~/robot.launch.py.before-picam`에서 다시 시작 |
| 2 | `2_launch_depth_profile.py` | 12-09 15:41 | `robot.launch.py`: 깊이·적외선을 `depth_profile` 인자로 분리(기본 424,240,30). 정렬 깊이는 컬러 크기로 나온다 |
| 3 | `3_camera_transport.py` | 12-09 15:54 | `config/d435_team.yaml` 새로 만듦(컬러 JPEG q80, 깊이 PNG level 1)과 `d435_stereo.yaml`에 같은 줄 추가, 런치가 stereo 아닐 때 이 파일을 쓰게 함. q95일 때 와이파이로 2.5 Hz, q80에서 30 Hz |
| 4 | `4_description_project3_cameras.py` | 12-09 16:13 | xacro에 `project3_cameras` 스위치(손목 D435 + 앞 Pi 카메라), 런치에 같은 인자(기본 true). `project3_cameras.xacro`와 마운트 STL 2개를 Pi로 복사해 둔 뒤 실행 |
| 5 | `5_gripper_limit.py` | 12-09 17:49 | 그리퍼 하한 −0.003 → −0.0055(간격 34 → 30 mm, 35 mm 종이팩). URDF 2곳과 ros2_control `min` |

여기 없는 Pi 수정(회고 12.6절):

- 그리퍼 드라이버 전류 effort 출력과 `gripper_current` 인자(12-04)
- `robot.launch.py`의 `start_pose`(12-05)
- 18:25 손목 카메라 재맞춤 값(`project3_cameras.xacro`)
- 12-10 09:23 Pi의 `scripts/pi_camera_node.py`를 저장소 [`tools/pi_camera_node.py`](../pi_camera_node.py)로 교체

같은 시각에 만든 `patch_profile.py`는 `assert`에서 실패해 적용되지 않았고, 1번이 그 내용을 포함한다. 그래서 옮기지 않았다.
