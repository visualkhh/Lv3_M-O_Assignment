#!/usr/bin/env bash
# Isaac 창을 열고 학습된 학생(VLA)이 직접 잡는 모습을 봅니다. v8 시험과 같은 조건입니다:
# 도메인 랜덤화, 도킹 오차 ±3 cm·±9°(학생이 이미지로 보정해야 함), 학습에 안 쓴 시드.
#   tools/show_student.sh                         v8, 시드 281 283 285 (각 시드마다 캔·페트병·종이팩 3회)
#   tools/show_student.sh 290 291                 시드 지정 (학습에 안 쓴 시드: 280-299, 손상 440-449)
#   CKPT=~/waffle_mpx/learning_runs/p3-student-v7.pt tools/show_student.sh 281     v7로 비교
#   ITEMS="paper_pack" tools/show_student.sh 281 282                                 종이팩만
#   EXTRA="--damage 0.6" tools/show_student.sh 440 441                               손상 물품
#   EXTRA="--dock-noise 0 0" tools/show_student.sh 281                               도킹 오차 없이
# 한 회차 약 1분. 결과는 ~/waffle_mpx/learning_runs/p3-view-student-<시각>/ (passed/, failed/, results.json)에
# 남고, 끝나면 회차별 성공/실패를 출력합니다. 같은 시드의 v8 시험 결과(p3-student-v8-eval)도 함께 보여 줍니다.
# v9 파이프라인이 GPU를 같이 쓰므로 여유 메모리가 3.5 GB 미만이면 시작하지 않습니다(FORCE=1 로 무시).
set -eo pipefail
ASSETS=$(cd "$(dirname "$0")/.." && pwd)
R=~/waffle_mpx/learning_runs
CKPT=${CKPT:-$R/p3-student-v8.pt}
SEEDS=("$@"); [ ${#SEEDS[@]} -eq 0 ] && SEEDS=(281 283 285)
ITEMS=(${ITEMS:-can_slim pet_bottle paper_pack})
SCENE=~/waffle_mpx/simulation/project3_fixed_v6_fine/scene.usda
[ -f "$CKPT" ] || { echo "체크포인트 없음: $CKPT"; exit 1; }

free=$(nvidia-smi --query-gpu=memory.free --format=csv,noheader,nounits | head -1)
if [ "${FORCE:-0}" != 1 ] && [ "$free" -lt 3500 ]; then
  echo "GPU 여유 메모리 ${free} MiB < 3500 MiB: v9 교사가 메모리 부족으로 죽을 수 있어 시작하지 않습니다 (FORCE=1 로 강행)."
  exit 1
fi

source ~/waffle_mpx/src/tools/lyrical_env.bash >/dev/null 2>&1 || true
OUT=$R/p3-view-student-$(date +%Y%m%d-%H%M%S)
echo "학생 $(basename "$CKPT"), 시드 ${SEEDS[*]}, 물품 ${ITEMS[*]} -> $OUT"
~/isaacsim6_venv/bin/python "$ASSETS/sim/project3_teacher.py" "$SCENE" "$OUT" \
  --seeds "${SEEDS[@]}" --items "${ITEMS[@]}" --randomize --dock-noise .03 9 --student "$CKPT" --show ${EXTRA:-} \
  2>&1 | tee "$OUT.log" | grep --line-buffered -E "^TEACHER|Traceback|Error:" || true

[ -f "$OUT/results.json" ] || { echo "결과 없음 (로그: $OUT.log)"; exit 1; }
python3 - "$OUT/results.json" "$R/p3-student-v8-eval/results.json" "$R/p3-student-v8-eval-damaged/results.json" <<'EOF'
import json, sys
from pathlib import Path
KO = {'can_slim': '캔', 'pet_bottle': '페트병', 'paper_pack': '종이팩', 'upright': '세움', 'lying': '누움'}
d = json.load(open(sys.argv[1]))
ref = {}
for f in sys.argv[2:]:
    if Path(f).exists():
        ref.update({(r['seed'], r['item']): r['success'] for r in json.load(open(f))['results']})
print(f"\n성공 {d['successes']}/{d['trials']}")
for r in d['results']:
    was = ref.get((r['seed'], r['item']))
    was = '' if was is None else f"  (참고: v8 시험의 같은 회차는 {'성공' if was else '실패'}, 도킹 오차 난수는 다름)"
    print(f"  시드 {r['seed']} {KO[r['item']]} {KO.get(r.get('settled_pose', r['pose']), r['pose'])}: "
          f"{'성공' if r['success'] else '실패 - ' + (r.get('reason') or '')}{was}")
EOF
echo "손목 카메라 프레임: $OUT/passed, $OUT/failed  (갤러리: python3 $ASSETS/tools/student_gallery.py 이름=$(basename "$OUT"))"
