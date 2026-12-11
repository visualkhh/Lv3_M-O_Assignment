#!/usr/bin/env bash
# CAPTURE-360 (12-09): make ~/p3_capture_360 on the Pi = copy of ~/p3_capture_runtime_v13l + the 360 files.
# Run on the PC, ONCE (Lv3 C2: if it fails after step 2, do not delete ~/p3_capture_360 or rerun - report), after Lv3 approval and after the user said the robot is on:
#   bash ~/waffle-mpx-lyrical/lessons/13-react/capture360/install_capture360_to_pi.sh
# Never touches ~/p3_capture_runtime_v13l or the v2t overlay (only reads them). Refuses when ~/p3_capture_360 exists.
# Stops before copying when a local file is not the one in capture360/SHA256SUMS, or when the Pi base files are not
# the reviewed ones. Prints the Pi SHA of every copied file; they must equal SHA256SUMS.
set -euo pipefail
PI="${P3_PI:-pa23@pa23.local}"
HERE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
L="$(cd -- "$HERE/.." && pwd)"
SUMS="$HERE/SHA256SUMS"

host="${PI#*@}"
for i in $(seq 1 10); do getent hosts "$host" >/dev/null && break; sleep 1; done
getent hosts "$host" >/dev/null || { echo "중단: $host 이름 해석 안 됨(Pi 켜짐·같은 망 확인)"; exit 1; }

# 1) local files = reviewed manifest
declare -A SRC=(
  [orbit_multi_v1.py]="$L/orbit_multi_v1.py" [orbit_auto_roi.py]="$L/orbit_auto_roi.py" [camera_scale.py]="$L/camera_scale.py"
  [orbit_simple_v2.py]="$L/orbit_simple_v2.py"
  [capture_robot_360.launch.py]="$HERE/capture_robot_360.launch.py" [pi_capture_360.launch.py]="$HERE/pi_capture_360.launch.py"
  [start_capture_360.sh]="$HERE/start_capture_360.sh" [check_cam_360.py]="$HERE/check_cam_360.py")
for n in "${!SRC[@]}"; do
  want="$(awk -v n="$n" '$2==n{print $1}' "$SUMS")"
  have="$(sha256sum "${SRC[$n]}" | cut -d' ' -f1)"
  [[ -n "$want" && "$have" == "$want" ]] || { echo "중단: PC $n ${have:0:8} ≠ SHA256SUMS ${want:0:8}"; exit 1; }
done
echo "PC 파일 8개 = SHA256SUMS"

# 2) Pi base = reviewed runtime / overlay (read only)
ssh "$PI" 'bash -s' <<'EOS'
set -euo pipefail
R=~/p3_capture_runtime_v13l; N=~/p3_capture_360
[[ -e "$N" ]] && { echo "중단: $N 이미 있음(덮어쓰지 않음)"; exit 1; }
chk(){ h="$(sha256sum "$1" | cut -c1-8)"; [[ "$h" == "$2" ]] || { echo "중단: Pi $1 $h ≠ $2"; exit 1; }; }
chk "$R/pi_capture.launch.py" 6366a5ed
chk "$R/start_capture_v2t.sh" c5551dff
chk "$R/capture_env_v2t.bash" 390b5c43
chk "$R/orbit_multi_v1.py" a48a8b61
test -f "$R/orbit_simple_ctl.py" || { echo "중단: orbit_simple_ctl.py 없음"; exit 1; }
chk ~/p3_capture_overlay_v2t/install/p3_capture_bringup/share/p3_capture_bringup/launch/capture_urdf.py c5889d80   # Lv3 C1
kb="$(du -sk "$R" | cut -f1)"; [[ "$kb" -lt 51200 ]] || { echo "중단: $R ${kb} KB(50 MB 넘음)"; exit 1; }
free="$(df -k ~ | awk 'NR==2{print $4}')"; [[ "$free" -gt $((kb + 102400)) ]] || { echo "중단: 디스크 여유 ${free} KB"; exit 1; }
cp -a "$R" "$N"
echo "Pi: $R → $N 복사(${kb} KB), orbit_simple_ctl $(sha256sum "$N/orbit_simple_ctl.py" | cut -c1-8), capture_urdf $(sha256sum ~/p3_capture_overlay_v2t/install/p3_capture_bringup/share/p3_capture_bringup/launch/capture_urdf.py | cut -c1-8)"
EOS

# 3) copy the 360 files into the new folder only
for n in "${!SRC[@]}"; do scp -q "${SRC[$n]}" "$PI:p3_capture_360/$n"; done

# 4) Pi SHA = manifest, files compile
T="$(mktemp)"
ssh "$PI" 'cd ~/p3_capture_360 && sha256sum orbit_multi_v1.py orbit_auto_roi.py camera_scale.py orbit_simple_v2.py capture_robot_360.launch.py pi_capture_360.launch.py start_capture_360.sh check_cam_360.py && python3 -c "import ast,sys;[ast.parse(open(f).read(),f) for f in sys.argv[1:]]" orbit_multi_v1.py orbit_auto_roi.py camera_scale.py orbit_simple_v2.py capture_robot_360.launch.py pi_capture_360.launch.py check_cam_360.py && echo "Pi: 문법 확인 통과(파일 쓰기 없음)"' > "$T" || { cat "$T"; echo "중단: Pi 확인 실패"; exit 1; }
cat "$T"
bad=0
while read -r h n; do
  [[ "$n" == *.py || "$n" == *.sh ]] || continue
  want="$(awk -v n="$n" '$2==n{print $1}' "$SUMS")"
  [[ "$h" == "$want" ]] || { echo "다름: $n Pi ${h:0:8} ≠ ${want:0:8}"; bad=1; }
done < <(grep -v '문법 확인' "$T")
rm -f "$T"
[[ $bad -eq 0 ]] || { echo "중단: Pi 파일이 SHA256SUMS와 다름 — 촬영하지 말고 보고"; exit 1; }
echo "완료: Pi ~/p3_capture_360 = v13l 사본 + 360 파일 8개(SHA256SUMS 일치). v13l·v2t는 그대로."
