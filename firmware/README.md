# OpenCR 펌웨어 (TurtleBot3 Manipulation)

로봇 23(팀 기준 로봇)의 OpenCR에 올라간 펌웨어와 올리기·컴파일 스크립트입니다. **펌웨어는 ROBOTIS 공식 그대로이고 우리가 고친 곳은 없습니다.** 우리 수정은 Pi 쪽 ROS 드라이버뿐입니다(`ros2_ws/src/patches/pi_base_waffle_mpx_5files.diff`, `ros2_ws/src/lessons/13-react/AUTO_TEACH_COMMANDS_TEAM.md` §2-0).

> 올리면 OpenCR이 다시 켜지며 **팔·바퀴 토크가 자동으로 켜집니다**(공식 펌웨어 동작). 실제 올리기는 캔 담당과 따로 정한 뒤에 합니다.

| 파일 | 무엇 |
|---|---|
| `turtlebot3_manipulation.opencr` | 로봇 23에 올린 공식 바이너리(버전 V230127R1) |
| `opencr_ld_shell_arm` | ROBOTIS 공식 올리기 도구(Pi용) |
| `upload.sh` | 올리기(우리 작성) |
| `compile.sh` | 소스에서 컴파일(우리 작성, 소스는 보드 패키지에 든 것을 씀) |
| `LICENSE` | Apache License 2.0 원문 |

## 올리기 (Pi에서, OpenCR이 Pi USB에 꽂힌 상태)
```bash
cd <clone>/Lv3_M-O_Assignment/firmware
bash upload.sh /dev/opencr --dry     # 확인만
bash upload.sh /dev/opencr           # 공식 바이너리는 바로 올림(공식이 아니면 '미검증 올림' 입력해야 올림)
```
- 멈추는 경우: 포트 없음, `fuser` 없음, 포트를 다른 프로그램이 씀, `ros2_control_node`·`ros2 launch`·`search_spin`·`auto_teach` 실행 중, 확인어 틀림.
- 공식 바이너리(sha256 아래 표)가 아닌 파일은 경고를 띄우고 확인어 `미검증 올림`을 받습니다.
- 64-bit Pi OS에서는 `LD_LIBRARY_PATH=/usr/arm-linux-gnueabihf/lib`을 자동으로 붙입니다(로봇 23이 이렇게 올렸음).
- 올리기 전: launch 등 모두 끄기, 팔은 접어 받치기, 바퀴는 띄우거나 둘레 비우기, 올리는 중 USB·전원 뽑지 않기.

## 컴파일 (고치거나 확인할 때)
```bash
bash compile.sh     # 결과 ~/opencr_build/turtlebot3_manipulation/turtlebot3_manipulation.ino.bin
```
- 필요: `arduino-cli`, OpenCR 보드 패키지 1.5.1, `Dynamixel2Arduino` 0.8.2. 없으면 설치 명령을 보여 주고 멈춥니다.
- 로봇 23 Pi에서 컴파일 확인(119236 B). 공식 바이너리와 바이트가 같지 않고, 컴파일본을 실물에 올린 적은 없습니다.

## 출처 (ROBOTIS 저작물, 수정 없음)
- `turtlebot3_manipulation.opencr`, `opencr_ld_shell_arm`: ROBOTIS TurtleBot3 공식 OpenCR 업데이트 묶음(`opencr_update.tar.bz2`) 그대로. 펌웨어 버전 **V230127R1**.
- 펌웨어 소스: ROBOTIS OpenCR Arduino 보드 패키지 **1.5.1** `libraries/turtlebot3_ros2`(ROBOTIS-GIT/OpenCR). 저장소에는 넣지 않고 `compile.sh`가 설치된 보드 패키지에서 씁니다.
- 라이선스: Apache License 2.0(`LICENSE`, 보드 패키지 동봉본). `upload.sh`·`compile.sh`·이 README만 우리가 작성했습니다.

| 파일 | sha256 |
|---|---|
| `turtlebot3_manipulation.opencr` | `f259db3f0b23134faafac9656465afc8f30bf87a0cbb90aac54b0a175fbd1ab5` |
| `opencr_ld_shell_arm` | `9ca99f1189532cc141e90a11d818404010268861fec67b68c76e07e38e81e6b6` |
