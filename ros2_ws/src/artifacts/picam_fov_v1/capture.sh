#!/usr/bin/env bash
# PC에서 실행. 엔터마다 Pi 카메라(1640×1232 전체 화각 모드) 1장을 PC shots/에 바로 저장(Pi에는 파일 안 남김).
# 끝내려면 q 엔터. 사용: bash capture.sh [저장 폴더]
set -u
PI=${P3_PI:-pa23@pa23.local}
OUT=${1:-$(dirname "$0")/shots_$(date +%y%m%d%H%M)}
mkdir -p "$OUT"; n=$(ls "$OUT"/*.jpg 2>/dev/null | wc -l)
echo "저장: $OUT  (지금 ${n}장). 체커보드 위치·기울기를 바꾼 뒤 엔터, 끝내려면 q"
while read -r -p "[$n] 엔터=찍기 / q=끝: " k; do
  [ "$k" = q ] && break
  f=$(printf '%s/%02d.jpg' "$OUT" "$n")
  if ssh -o ConnectTimeout=8 "$PI" 'rpicam-still -n -t 1200 --mode 1640:1232 --width 1640 --height 1232 -e jpg -q 95 -o - 2>/dev/null' > "$f" && [ -s "$f" ]; then
    echo "  저장 $f ($(stat -c%s "$f") B)"; n=$((n+1))
  else
    echo "  실패(rpicam-still 없음/카메라 사용 중?)"; rm -f "$f"
  fi
done
echo "다음: ~/IsaacLab/.venv/bin/python $(dirname "$0")/picam_fov_calib.py calib $OUT"
