#!/usr/bin/env bash
# v7 pipeline (2026-12-04): what the real tests of v6 showed and how v7 answers it.
#   - v6 blended the upright and lying grasps ("세워진 종이팩" -> wrist 38 deg / 46 mm, between 26 deg / 75 mm and
#     52 deg / 30 mm) and ignored the image (a black frame gave the same chunk). v7: grasp-mode classifier
#     (item x pose) feeding a one-hot to the chunk head (train_chunk.py --modes).
#   - "서있는" never occurred in the v6 instructions. v7: 3 encodings per demonstration, two of them with a random
#     paraphrase and photometric augmentation (--variants 3).
#   - The real base is now docked by learning/precise_dock.py (residual ~1-2 cm). v7 docks the same way in the
#     simulation: --dock-perception with navigation stop noise and odometry noise, instead of --dock-noise.
#   - The teacher only ever showed the clean path. v7: DART noise (--dart-noise 0.04 rad) on the executed arm
#     command while the recorded action stays clean, so the student sees off-path states and how to get back.
# Writes ~/waffle_mpx/learning_runs/p3-v7 and p3-student-v7.pt, SUMMARY.txt at the end.
#   tools/run_v7_pipeline.sh        (about 9-10 h on the RTX 5060 laptop; each stage is skipped once done)
set -uo pipefail
A=$(cd "$(dirname "$0")/.." && pwd)
R=$HOME/waffle_mpx/learning_runs
OUT=$R/p3-v7
SCENE=$HOME/waffle_mpx/simulation/project3_fixed_v6_fine/scene.usda
ISAAC=$HOME/isaacsim6_venv/bin/python
LEARN=$HOME/IsaacLab-course/.venv/bin/python
CKPT=$R/p3-student-v7.pt
DOCK=(--dock-noise 0 0 --dock-perception --arrive-noise .03 6 --motion-noise .01 1.5)
DART=(--dart-noise .04)
mkdir -p "$OUT"
log() { echo "[$(date '+%m-%d %H:%M:%S')] $*" | tee -a "$OUT/pipeline.log"; }

teach() {   # name first last extra-args...
  local name=$1 first=$2 last=$3; shift 3
  if [ -f "$OUT/$name/results.json" ]; then log "skip $name (done)"; return; fi
  rm -rf "$OUT/$name"
  log "teacher $name seeds $first-$last $*"
  "$ISAAC" "$A/sim/project3_teacher.py" "$SCENE" "$OUT/$name" --seed-range "$first" "$last" --seeds --randomize \
    "${DOCK[@]}" "${DART[@]}" "$@" > "$OUT/$name.log" 2>&1
  log "teacher $name: $(grep -E '^TEACHER_RESULT' "$OUT/$name.log" || echo 'no result (see log)')"
}

log "v7 pipeline start (scene $SCENE)"
( teach seeds-100-199 100 199; teach seeds-200-299 200 299 ) &
( teach damaged-300-374 300 374 --damage 0.6; teach damaged-375-449 375 449 --damage 0.6 ) &
wait

if [ ! -f "$CKPT" ]; then
  log "training $CKPT"
  PYTHONPATH="$HOME/waffle_mpx/.learning-deps" HF_HUB_OFFLINE=1 "$LEARN" "$A/learning/train_chunk.py" "$OUT" "$CKPT" \
    --eval-seeds 280 299 440 449 --jpeg-quality 60 --variants 3 --modes > "$R/p3-student-v7.log" 2>&1
  log "training: $(grep -E 'demonstrations:|final chunk error' "$R/p3-student-v7.log" | tr '\n' ' ')"
fi

if [ -f "$CKPT" ]; then
  for spec in "eval 280 299" "eval-damaged 440 449 --damage 0.6"; do
    set -- $spec; name=$1 first=$2 last=$3; shift 3
    if [ -f "$R/p3-student-v7-$name/results.json" ]; then log "skip student $name (done)"; continue; fi
    rm -rf "$R/p3-student-v7-$name"
    log "student test $name seeds $first-$last $*"
    "$ISAAC" "$A/sim/project3_teacher.py" "$SCENE" "$R/p3-student-v7-$name" --seed-range "$first" "$last" --seeds \
      --randomize "${DOCK[@]}" "$@" --student "$CKPT" > "$R/p3-student-v7-$name.log" 2>&1
    log "student $name: $(grep -E '^TEACHER_RESULT' "$R/p3-student-v7-$name.log" || echo 'no result (see log)')"
  done
fi

{
  echo "v7 pipeline finished $(date)"
  for f in "$OUT"/*/results.json "$R"/p3-student-v7-*/results.json; do
    [ -f "$f" ] && python3 -c "
import json, sys, collections
d = json.load(open(sys.argv[1])); c = collections.defaultdict(lambda: [0, 0])
for r in d['results']:
    c[(r['item'], r['pose'])][0] += bool(r['success']); c[(r['item'], r['pose'])][1] += 1
print(f\"{sys.argv[1]}: {d['successes']}/{d['trials']}  \" + ', '.join(f'{i} {p} {a}/{b}' for (i, p), (a, b) in sorted(c.items())))" "$f"
  done
  grep -E 'final chunk error' "$R/p3-student-v7.log"
} > "$OUT/SUMMARY.txt"
log "done: $OUT/SUMMARY.txt"
