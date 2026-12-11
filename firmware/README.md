# OpenCR 펌웨어 (TurtleBot3 Manipulation)

> **올릴 때는 `upload.sh`만 씁니다.** `opencr_update/update.sh`는 ROBOTIS 원본을 기록용으로 둔 것이고(실행 비트 뺌), 포트 사용·launch 검사나 확인어가 없습니다.
> 올리면 OpenCR이 다시 켜지며 팔·바퀴 토크가 자동으로 켜집니다. 실제 올리기는 캔 담당과 따로 정한 뒤에 합니다.

## 출처 (ROBOTIS 저작물, 수정 없음)
- `opencr_update/*`: ROBOTIS TurtleBot3 공식 OpenCR 업데이트 묶음(`opencr_update.tar.bz2`)에서 그대로 가져옴. 펌웨어 이름 `turtlebot3_manipulation`, 버전 **V230127R1**.
- `src/turtlebot3_ros2/`: ROBOTIS OpenCR Arduino 보드 패키지 **1.5.1**의 `libraries/turtlebot3_ros2` 그대로(ROBOTIS-GIT/OpenCR).
- 라이선스: Apache License 2.0, 원문 `LICENSE`(보드 패키지 동봉본). 위 파일은 모두 ROBOTIS 저작물이고 수정하지 않았습니다. `compile.sh`·`upload.sh`·이 README만 우리가 작성했습니다.

| 바이너리 | sha256 |
|---|---|
| `opencr_update/turtlebot3_manipulation.opencr` | `f259db3f0b23134faafac9656465afc8f30bf87a0cbb90aac54b0a175fbd1ab5` |
| `opencr_update/opencr_ld_shell_arm` | `9ca99f1189532cc141e90a11d818404010268861fec67b68c76e07e38e81e6b6` |
| `opencr_update/opencr_ld_shell_x86` | `39181e88f36e5ca8176f921772e9b0180985442e2b8f9e30d2b1e5f90b24f4d1` |

로봇 23(팀 기준 로봇)의 OpenCR에 올라간 펌웨어와, 같은 펌웨어를 다시 올리거나 소스에서 컴파일하는 스크립트입니다. **펌웨어는 ROBOTIS 공식 그대로이고, 우리가 고친 곳은 없습니다.** 우리 수정은 Pi 쪽 ROS 드라이버뿐입니다(`ros2_ws/src/patches/pi_base_waffle_mpx_5files.diff`, 오른쪽 바퀴 부호 교정 포함 — `ros2_ws/src/lessons/13-react/AUTO_TEACH_COMMANDS_TEAM.md` §2-0).

| 파일 | 무엇 | 출처 |
|---|---|---|
| `opencr_update/turtlebot3_manipulation.opencr` | **로봇 23에 올린 바이너리** (이름 `turtlebot3_manipulation`, 버전 `V230127R1`, sha256 `f259db3f…`) | ROBOTIS 공식 `opencr_update.tar.bz2` |
| `opencr_update/opencr_ld_shell_arm`, `_x86`, `update.sh`, `README.md` | ROBOTIS 공식 올리기 도구(그대로) | 같은 묶음 |
| `src/turtlebot3_ros2/` | 펌웨어 소스(라이브러리 + `examples/turtlebot3_manipulation/turtlebot3_manipulation.ino`) | 로봇 23 Pi의 OpenCR 보드 패키지 1.5.1 `libraries/turtlebot3_ros2` 그대로 (ROBOTIS-GIT/OpenCR `68ec75d8`의 `open_manipulator_driver.cpp`와 같음) |
| `LICENSE` | Apache-2.0 (OpenCR 보드 패키지) | ROBOTIS |
| `compile.sh` | 소스 컴파일 → `build/turtlebot3_manipulation.ino.bin` | 우리 작성 |
| `upload.sh` | OpenCR에 올리기(기본은 공식 바이너리) | 우리 작성 |

## 기본: 공식 바이너리 올리기 (로봇 23과 같게)
Pi에서(OpenCR이 Pi USB에 꽂힌 상태):
```bash
cd <clone>/Lv3_M-O_Assignment/firmware
bash upload.sh /dev/opencr --dry     # 확인만(포트 사용 중인지, 쓸 도구·파일)
bash upload.sh /dev/opencr           # 공식 바이너리는 바로 올림(공식이 아니면 '미검증 올림' 입력해야 올림)
```
- 로봇 23은 11-26 이후 이 파일을 `opencr_ld_shell_arm /dev/opencr 115200 turtlebot3_manipulation.opencr 1`로 올렸습니다(Pi 명령 기록). 64-bit Pi OS라 `LD_LIBRARY_PATH=/usr/arm-linux-gnueabihf/lib`이 필요했고, `upload.sh`가 자동으로 붙입니다(32-bit armhf 라이브러리가 없으면 `sudo apt install libc6:armhf` 등은 사람이 판단).
- **올리기 전 안전:** launch·search_spin·auto_teach를 모두 끕니다(포트를 쓰는 프로그램이 있으면 스크립트가 멈춤). 팔은 접힘 자세로 받치고, 바퀴는 띄우거나 둘레를 비웁니다. 올린 뒤 OpenCR이 다시 켜지면 **팔·바퀴 토크가 자동으로 켜집니다**(공식 펌웨어 동작). 올리는 중에는 USB·전원을 뽑지 않습니다.
- 팀원 로봇의 OpenCR에 지금 무엇이 올라가 있는지는 모릅니다. 로봇 23과 같게 맞추려면 이 파일을 올립니다.

## 소스에서 컴파일 (고치거나 확인할 때)
```bash
bash compile.sh            # 결과 build/turtlebot3_manipulation.ino.bin
bash upload.sh /dev/opencr build/turtlebot3_manipulation.ino.bin --dry   # .opencr로 바꾼 뒤 확인만
```
- 필요: `arduino-cli`, OpenCR 보드 패키지 **1.5.1**, `Dynamixel2Arduino` **0.8.2** (로봇 23 Pi와 같음). 없으면 `compile.sh`가 설치 명령을 보여 주고 멈춥니다(다운로드는 사람이 실행).
- 로봇 23 Pi에서 12-11 컴파일 확인: 119236 B(15 %), 저장소 `src/turtlebot3_ros2`를 썼음. **공식 바이너리와 바이트가 같지 않습니다**(크기도 다름 — 공식은 다른 라이브러리 판으로 빌드된 것으로 보임). 우리 로봇에 컴파일본을 올려 시험한 적은 없습니다. 실제 운영은 공식 바이너리로 합니다.
- `upload.sh`는 `.bin`을 받으면 임시 폴더에서 `.opencr`로 바꾼 뒤(공식 파일을 덮지 않음) 올립니다.

## 알아 둘 점 (로봇 23 감사 기록, 공식 펌웨어 동작)
- 부팅 때 팔 5개·바퀴 토크가 자동 ON.
- heartbeat가 끊기면 바퀴만 0, 팔은 토크와 마지막 목표 유지.
- 소스와 실제 탑재 바이너리가 같은 판이라는 증명은 없습니다(탑재 바이너리 = 위 공식 파일).
