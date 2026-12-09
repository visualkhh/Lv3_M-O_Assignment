#!/usr/bin/env bash
# [12-09] PC에서 실행. 이름을 치고 엔터마다 Pi 카메라(1640×1232 전체 화각) 1장을 PC 폴더에 <이름>.jpg로 저장(Pi에는 안 남김).
# 로봇 launch·다른 카메라 프로그램은 꺼 둔다(카메라는 한 프로그램만 연다). 팔·바퀴 명령 0.
# 끝내려면 q 엔터. 사용: bash capture_labeled.sh [저장 폴더]
set -u
PI=${P3_PI:-pa23@pa23.local}
OUT=${1:-$HOME/waffle-mpx-lyrical/artifacts/picam_blind_$(date +%y%m%d%H%M)}
mkdir -p "$OUT"
echo "저장: $OUT   이름 예: tape_c, tape_x20, cube30_d04, cube30_l15   (q=끝)"
while read -r -p "이름: " k; do
  [ "$k" = q ] && break
  [[ "$k" =~ ^[A-Za-z0-9_.-]+$ ]] || { echo "  영문·숫자·_ 만"; continue; }
  f="$OUT/$k.jpg"; [ -e "$f" ] && { echo "  이미 있음 → 다른 이름"; continue; }
  if ssh -o ConnectTimeout=8 "$PI" 'rpicam-still -n -t 1200 --mode 1640:1232 --width 1640 --height 1232 -e jpg -q 95 -o - 2>/dev/null' > "$f" && [ -s "$f" ]; then
    echo "  저장 $f ($(stat -c%s "$f") B)"
  else
    echo "  실패(rpicam-still 없음/카메라 사용 중/주소?)"; rm -f "$f"
  fi
done
(cd "$OUT" && ls *.jpg >/dev/null 2>&1 && sha256sum *.jpg > SHA256SUMS.txt)
echo "끝: $OUT"
