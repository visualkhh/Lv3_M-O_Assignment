#!/usr/bin/env bash
# Overnight v6 pipeline: teacher demonstrations on the real-camera / pad-collider scene, student training with
# JPEG-60 frames, then simulated student tests on the held-out seeds. Writes everything under
# ~/waffle_mpx/learning_runs/p3-v6 and a SUMMARY.txt at the end.
#   tools/run_v6_pipeline.sh            (about 5-7 h on the RTX 5060 laptop)
set -uo pipefail
A=$(cd "$(dirname "$0")/.." && pwd)
R=$HOME/waffle_mpx/learning_runs
OUT=$R/p3-v6
SCENE=$HOME/waffle_mpx/simulation/project3_fixed_v6_fine/scene.usda
ISAAC=$HOME/isaacsim6_venv/bin/python
LEARN=$HOME/IsaacLab-course/.venv/bin/python
CKPT=$R/p3-student-v6.pt
# Docking error (std): with the course default of 8 mm / 2 deg the item always sat at the same spot in the wrist
# view, joint1 hardly moved (median 1.5 deg) and the v4 student ignored where the item was. 30 mm / 6 deg makes
# the teacher turn joint1 by up to about 0.25 rad, so the student has to look.
DOCK=(--dock-noise .03 6)
mkdir -p "$OUT"
log() { echo "[$(date '+%m-%d %H:%M:%S')] $*" | tee -a "$OUT/pipeline.log"; }

teach() {   # name first last extra-args...
  local name=$1 first=$2 last=$3; shift 3
  if [ -f "$OUT/$name/results.json" ]; then log "skip $name (done)"; return; fi
  rm -rf "$OUT/$name"
  log "teacher $name seeds $first-$last $*"
  "$ISAAC" "$A/sim/project3_teacher.py" "$SCENE" "$OUT/$name" --seed-range "$first" "$last" --seeds --randomize "${DOCK[@]}" "$@" \
    > "$OUT/$name.log" 2>&1
  log "teacher $name: $(grep -E '^TEACHER_RESULT' "$OUT/$name.log" || echo 'no result (see log)')"
}

log "v6 pipeline start (scene $SCENE)"
# Two Isaac teachers at a time fit in 8 GB; each stream runs its batches in order.
( teach seeds-100-199 100 199; teach seeds-200-299 200 299 ) &
( teach damaged-300-374 300 374 --damage 0.6; teach damaged-375-449 375 449 --damage 0.6 ) &
wait

log "training $CKPT"
PYTHONPATH="$HOME/waffle_mpx/.learning-deps" HF_HUB_OFFLINE=1 "$LEARN" "$A/learning/train_chunk.py" "$OUT" "$CKPT" \
  --eval-seeds 280 299 440 449 --jpeg-quality 60 > "$R/p3-student-v6.log" 2>&1
log "training: $(grep -E 'demonstrations:|final chunk error' "$R/p3-student-v6.log" | tr '\n' ' ')"

if [ -f "$CKPT" ]; then
  for spec in "eval 280 299" "eval-damaged 440 449 --damage 0.6"; do
    set -- $spec; name=$1 first=$2 last=$3; shift 3
    rm -rf "$R/p3-student-v6-$name"
    log "student test $name seeds $first-$last $*"
    "$ISAAC" "$A/sim/project3_teacher.py" "$SCENE" "$R/p3-student-v6-$name" --seed-range "$first" "$last" --seeds \
      --randomize "${DOCK[@]}" "$@" --student "$CKPT" > "$R/p3-student-v6-$name.log" 2>&1
    log "student $name: $(grep -E '^TEACHER_RESULT' "$R/p3-student-v6-$name.log" || echo 'no result (see log)')"
  done
fi

{
  echo "v6 pipeline finished $(date)"
  for f in "$OUT"/*/results.json "$R"/p3-student-v6-*/results.json; do
    [ -f "$f" ] && python3 -c "import json,sys; d=json.load(open(sys.argv[1])); print(f\"{sys.argv[1]}: {d['successes']}/{d['trials']}\")" "$f"
  done
  grep -E 'final chunk error' "$R/p3-student-v6.log"
} > "$OUT/SUMMARY.txt"
log "done: $OUT/SUMMARY.txt"
