#!/bin/bash
# OpenCR에 펌웨어 올리기. 기본은 로봇 23에 올린 공식 바이너리 opencr_update/turtlebot3_manipulation.opencr(V230127R1).
#   bash upload.sh <포트> [파일.opencr | 파일.bin] [--dry]
#   예) bash upload.sh /dev/opencr                 # 공식 바이너리
#       bash upload.sh /dev/opencr build/turtlebot3_manipulation.ino.bin   # compile.sh 결과
# Pi(또는 OpenCR이 USB로 꽂힌 PC)에서 실행. launch·다른 프로그램이 포트를 쓰는 중이면 멈춘다.
set -u
D="$(cd "$(dirname "$0")" && pwd)"
stop() { echo "멈춤: $*"; exit 1; }
PORT="${1:-}"; FILE="${2:-$D/opencr_update/turtlebot3_manipulation.opencr}"; DRY=0
for a in "$@"; do [ "$a" = "--dry" ] && DRY=1; done
[ "$FILE" = "--dry" ] && FILE="$D/opencr_update/turtlebot3_manipulation.opencr"
[ -n "$PORT" ] || stop "포트를 주세요. 예) bash upload.sh /dev/opencr"
[ -e "$PORT" ] || stop "포트 없음: $PORT (OpenCR USB 연결 확인)"
[ -s "$FILE" ] || stop "파일 없음: $FILE"
REAL=$(readlink -f "$PORT")
command -v fuser >/dev/null || stop "fuser 없음 — 포트 사용 검사를 못 해서 멈춤(sudo apt install psmisc 뒤 다시)"
if fuser "$REAL" >/dev/null 2>&1; then
  fuser -v "$REAL"; stop "$PORT를 다른 프로세스가 쓰는 중(launch 등). 그 프로그램을 정상 종료한 뒤 다시."
fi
if ps -eo args= | grep -E "ros2_control_node|ros2 launch|search_spin|auto_teach" | grep -v grep >/dev/null; then
  ps -eo pid=,args= | grep -E "ros2_control_node|ros2 launch|search_spin|auto_teach" | grep -v grep
  stop "ROS 제어·launch·search_spin·auto_teach가 실행 중. 정상 종료한 뒤 다시."
fi
case "$(uname -m)" in armv7l|aarch64|arm*) SH="$D/opencr_update/opencr_ld_shell_arm" ;; *) SH="$D/opencr_update/opencr_ld_shell_x86" ;; esac
RUN=("$SH")
if [ "$(uname -m)" = aarch64 ] && [ -d /usr/arm-linux-gnueabihf/lib ]; then   # 64-bit Pi OS에서 32-bit 도구
  RUN=(env LD_LIBRARY_PATH=/usr/arm-linux-gnueabihf/lib "$SH")
fi
chmod +x "$SH"
if [[ "$FILE" == *.bin ]]; then   # .bin → .opencr (도구의 make 명령)
  OC="${FILE%.bin}_build.opencr"
  echo "== .bin을 .opencr로 바꿈: $OC"
  TMP=$(mktemp -d); ABS=$(readlink -f "$FILE")   # 임시 폴더에서 만들어 공식 바이너리를 덮지 않게
  ( cd "$TMP" && "${RUN[@]}" make "$ABS" tb3_manip_build "V$(date +%y%m%d)B1" ) && mv -f "$TMP/tb3_manip_build.opencr" "$OC" 2>/dev/null
  rm -rf "$TMP"
  [ -s "$OC" ] || stop ".opencr 만들기 실패"
  FILE="$OC"
fi
OFFICIAL=f259db3f0b23134faafac9656465afc8f30bf87a0cbb90aac54b0a175fbd1ab5   # 로봇 23에 올린 공식 V230127R1
SUM=$(sha256sum "$FILE" | cut -d' ' -f1)
echo "== 올릴 파일: $FILE (sha256 ${SUM:0:16})"
WORD="올림"
if [ "$SUM" != "$OFFICIAL" ]; then
  WORD="미검증 올림"
  echo "!! 이 파일은 공식 바이너리(f259db3f…)가 아닙니다 — 실물 로봇에 올려 본 적 없는 판(컴파일본·다른 파일)입니다."
  echo "!! 동작이 공식 펌웨어와 다를 수 있습니다. 정말 올리려면 확인어 '미검증 올림'을 입력합니다."
fi
echo "== 명령: ${RUN[*]} $PORT 115200 $FILE 1"
cat <<'W'
!! 올리기 전에 꼭:
  - launch·search_spin·auto_teach 모두 끔(포트 검사는 위에서 함).
  - 팔은 접힘 자세로 받침 위에 두고 손으로도 받칩니다. 올린 뒤 OpenCR이 다시 켜지면서
    팔·바퀴 토크가 자동으로 켜집니다(공식 펌웨어 동작). 그 순간 팔이 마지막 목표 쪽으로 움직일 수 있습니다.
  - 바퀴는 바닥에서 띄우거나 둘레를 비웁니다.
  - 올리는 중(진행률이 끝날 때까지) USB·전원을 뽑지 않습니다.
W
[ "$DRY" = 1 ] && { echo "(--dry: 여기서 끝, 올리지 않음)"; exit 0; }
# 공식 바이너리는 확인어 없이 바로 올림(사용자 12-11). 미검증 파일만 확인어를 받음
if [ "$WORD" != "올림" ]; then
  read -r -p "올리려면 '$WORD'라고 입력: " ans
  [ "$ans" = "$WORD" ] || stop "입력이 달라서 올리지 않음"
fi
"${RUN[@]}" "$PORT" 115200 "$FILE" 1
rc=$?; echo "== 종료 $rc"; exit $rc
