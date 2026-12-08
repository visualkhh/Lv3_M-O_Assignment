#!/usr/bin/env bash
# v8 pipeline (2026-12-05): make the VLA *look*. Real v7 went straight down with the can 2-3 cm to the right
# (sim 55/60, but the sim docking left items within ~2 cm and the student also got the elapsed time, so a fixed
# motion was enough). See learning/train_v8.py for the full reasoning.
#   - teacher: plain docking noise std 3 cm / 9 deg (restarted 12-05 20:11; 2 cm / 3 deg kept items within ~9 deg) (no perception docking), DART with a strong joint1 offset
#     (0.07 rad) through ready / pre / approach, clean labels -> the right joint1 depends on the image;
#   - student: frozen SmolVLM2 (grasp mode from image + instruction) + a trained CNN eye with spatial soft-argmax,
#     no time input (kind project3-v8);
#   - tests: the v8 student, the v7 student and a blind rule-based baseline (scripted grasp that trusts the
#     docking) on the same held-out seeds with the same docking noise, plus v8 under v7's perception docking.
# Writes ~/waffle_mpx/learning_runs/p3-v8, p3-student-v8.pt and p3-v8/SUMMARY.txt. Each stage is skipped once done.
#   tools/run_v8_pipeline.sh
set -uo pipefail
A=$(cd "$(dirname "$0")/.." && pwd)
R=$HOME/waffle_mpx/learning_runs
OUT=$R/p3-v8
SCENE=$HOME/waffle_mpx/simulation/project3_fixed_v6_fine/scene.usda
ISAAC=$HOME/isaacsim6_venv/bin/python
LEARN=$HOME/IsaacLab-course/.venv/bin/python
CKPT=$R/p3-student-v8.pt
DOCK=(--dock-noise .03 9)   # bearing up to about ±15-20 deg (teacher 15/18 on seeds 600-605, blind 6/18)
DART=(--dart-noise .03 --dart-joint1 .07 --dart-approach .3)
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

test_run() {   # name first last extra-args... (scored trials, never training data)
  local name=$1 first=$2 last=$3; shift 3
  if [ -f "$R/$name/results.json" ]; then log "skip $name (done)"; return; fi
  rm -rf "$R/$name"
  log "test $name seeds $first-$last $*"
  "$ISAAC" "$A/sim/project3_teacher.py" "$SCENE" "$R/$name" --seed-range "$first" "$last" --seeds --randomize "$@" \
    > "$R/$name.log" 2>&1
  log "test $name: $(grep -E '^TEACHER_RESULT' "$R/$name.log" || echo 'no result (see log)')"
}

log "v8 pipeline start (scene $SCENE)"
( teach seeds-100-199 100 199; teach seeds-200-279 200 279; teach seeds-450-519 450 519 ) &
( teach damaged-300-374 300 374 --damage 0.6; teach damaged-375-439 375 439 --damage 0.6; teach seeds-520-569 520 569 ) &
wait

if [ ! -f "$CKPT" ]; then
  log "training $CKPT"
  PYTHONPATH="$HOME/waffle_mpx/.learning-deps" HF_HUB_OFFLINE=1 "$LEARN" "$A/learning/train_v8.py" "$OUT" "$CKPT" \
    --eval-seeds 280 299 440 449 --jpeg-quality 60 --variants 3 > "$R/p3-student-v8.log" 2>&1
  log "training: $(grep -E 'demonstrations:|final chunk error' "$R/p3-student-v8.log" | tr '\n' ' ' | cut -c1-900)"
fi

if [ -f "$CKPT" ]; then
  # Same held-out seeds and docking noise for all three, so the numbers compare directly.
  ( test_run p3-student-v8-eval 280 299 "${DOCK[@]}" --student "$CKPT"
    test_run p3-student-v8-eval-damaged 440 449 "${DOCK[@]}" --damage 0.6 --student "$CKPT"
    test_run p3-student-v8-perception 280 299 --dock-noise 0 0 --dock-perception --arrive-noise .03 6 --motion-noise .01 1.5 \
      --student "$CKPT" ) &
  ( test_run p3-blind-v8-eval 280 299 "${DOCK[@]}" --blind-teacher
    test_run p3-blind-v8-eval-damaged 440 449 "${DOCK[@]}" --damage 0.6 --blind-teacher
    [ -f "$R/p3-student-v7.pt" ] && test_run p3-student-v7-noisy-eval 280 299 "${DOCK[@]}" --student "$R/p3-student-v7.pt" ) &
  wait
fi

{
  echo "v8 pipeline finished $(date)"
  for f in "$OUT"/*/results.json "$R"/p3-student-v8-*/results.json "$R"/p3-blind-v8-*/results.json "$R"/p3-student-v7-noisy-eval/results.json; do
    [ -f "$f" ] && python3 -c "
import json, sys, collections
d = json.load(open(sys.argv[1])); c = collections.defaultdict(lambda: [0, 0])
for r in d['results']:
    c[(r['item'], r['pose'])][0] += bool(r['success']); c[(r['item'], r['pose'])][1] += 1
print(f\"{sys.argv[1]}: {d['successes']}/{d['trials']}  \" + ', '.join(f'{i} {p} {a}/{b}' for (i, p), (a, b) in sorted(c.items())))" "$f"
  done
  grep -E 'final chunk error' "$R/p3-student-v8.log"
} > "$OUT/SUMMARY.txt"
log "done: $OUT/SUMMARY.txt"
