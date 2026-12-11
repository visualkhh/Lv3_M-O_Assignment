#!/bin/bash
# OpenCR 펌웨어(turtlebot3_manipulation) 컴파일 — OpenCR 보드 패키지 1.5.1에 들어 있는 ROBOTIS 소스 그대로.
# 필요: arduino-cli + OpenCR 보드 패키지 1.5.1 + Dynamixel2Arduino 0.8.2(로봇 23 Pi와 같음, 없으면 안내대로 사람이 직접 설치).
# 결과: ~/opencr_build/turtlebot3_manipulation/turtlebot3_manipulation.ino.bin (저장소 밖). OpenCR에 올리지는 않음(올리기는 upload.sh).
set -u
D="$(cd "$(dirname "$0")" && pwd)"
FQBN=OpenCR:OpenCR:OpenCR
OUT="${1:-$HOME/opencr_build/turtlebot3_manipulation}"
stop() { echo "멈춤: $*"; exit 1; }
command -v arduino-cli >/dev/null || stop "arduino-cli 없음. 설치 뒤 다시:
  curl -fsSL https://raw.githubusercontent.com/arduino/arduino-cli/master/install.sh | BINDIR=\$HOME/.local/bin sh"
arduino-cli core list 2>/dev/null | grep -q '^OpenCR:OpenCR' || stop "OpenCR 보드 패키지 없음. 설치 뒤 다시:
  arduino-cli config init 2>/dev/null
  arduino-cli config add board_manager.additional_urls https://raw.githubusercontent.com/ROBOTIS-GIT/OpenCR/master/arduino/opencr_release/package_opencr_index.json
  arduino-cli core update-index && arduino-cli core install OpenCR:OpenCR@1.5.1"
arduino-cli lib list 2>/dev/null | grep -q '^Dynamixel2Arduino' || stop "Dynamixel2Arduino 라이브러리 없음. 설치 뒤 다시:
  arduino-cli lib install Dynamixel2Arduino@0.8.2"
V=$(arduino-cli core list | awk '/^OpenCR:OpenCR/{print $2}')
[ "$V" = "1.5.1" ] || echo "주의: OpenCR 보드 패키지 $V (로봇 23은 1.5.1)"
DATA=$(arduino-cli config get directories.data 2>/dev/null || echo "$HOME/.arduino15")
SK="$DATA/packages/OpenCR/hardware/OpenCR/$V/libraries/turtlebot3_ros2/examples/turtlebot3_manipulation"
[ -f "$SK/turtlebot3_manipulation.ino" ] || stop "스케치 없음: $SK"
mkdir -p "$OUT"
echo "== 컴파일 ($FQBN, 스케치 $SK)"
LC_ALL=C LANG=C arduino-cli compile --no-color --fqbn "$FQBN" --output-dir "$OUT" -v "$SK" 2>&1 \
  | tee "$OUT/compile.log" | grep -E "^TurtleBot3 ROS2 |^Dynamixel2Arduino |Sketch uses|Global variables|error"
[ "${PIPESTATUS[0]}" = 0 ] || stop "컴파일 실패 ($OUT/compile.log)"
BIN="$OUT/turtlebot3_manipulation.ino.bin"
[ -s "$BIN" ] || stop "bin 없음"
echo "== 결과: $BIN ($(stat -c %s "$BIN") B, sha256 $(sha256sum "$BIN" | cut -c1-16))"
echo "   공식 바이너리와 바이트가 같지 않고 실물에 올린 적 없음 → upload.sh에서 '미검증 올림' 확인어가 필요합니다."
