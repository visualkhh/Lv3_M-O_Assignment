#!/usr/bin/env bash
# v12 pipeline (docs/versions/v12-plan.md, 2026-12-10). As tools/run_v11_pipeline.sh, with:
#   - teacher (plan items 3, 4 and the 12-10 real failures):
#       lying items start 3-8 cm behind the docking pose (--approach-lying, real hand-over 5 cm; upright 10-25 cm as v11),
#       start heading at most 20 deg and only starts the teacher drive turns <= 18 deg through (real --max-turn 20),
#       upright cartons docked up to 45 deg off their faces (--upright-pack-heading),
#       "stopped short" demos: the base stops 2-5 cm short, then drives in at >= 12 mm/s before the arm goes down
#       (--short-stop-dart, 30 % of the upright trials);
#   - student tests with the code around the real student (--fence .10 20 --student-base-code: BaseFence, minimum turn,
#     no deadband boost while the arm goes down);
#   - student: learning/train_v12.py (Pi dropout and stronger Pi augmentation, VLM variants with the wrist CNN
#     augmentation and feature dropout, item and pose as inputs).
# Scene: simulation/project3_v11 (its round references usd/props of this repository, so the props of 12-10 -- the
# downloaded can, the carton photo textures -- are used). Isaac and the student worker do not fit next to the real
# robot's student on the 8 GB GPU: start this only after the real tests.
# Writes ~/waffle_mpx/learning_runs/p3-v12, p3-student-v12.pt, p3-v12/SUMMARY.txt. Finished stages are skipped.
#   TEACH_UNTIL='07:00' TEST_UNTIL='09:00' TEST_KILL='09:45' tools/run_v12_pipeline.sh
#   tools/run_v12_pipeline.sh --seeds A B     # small end-to-end check (p3-v12-check)
{   # whole script in one block: bash parses it before running, so editing the file while it runs is safe
set -uo pipefail
A=$(cd "$(dirname "$0")/.." && pwd)
R=$HOME/waffle_mpx/learning_runs
OUT=$R/p3-v12
CKPT=$R/p3-student-v12.pt
TAG=v12
if [ "${1:-}" = --seeds ]; then
  OUT=$R/p3-v12-check; CKPT=$R/p3-student-v12-check.pt; TAG=v12-check
  CLEAN=($(seq "$2" 10 "$3")); DAMAGED=()
  EVAL=(280 283); EVAL_DAMAGED=()
else
  CLEAN=($(seq 100 10 270))
  DAMAGED=($(seq 300 10 430))
  EVAL=(280 299); EVAL_DAMAGED=(440 449)
fi
SCENE=$HOME/waffle_mpx/simulation/project3_v11/scene.usda
ISAAC=$HOME/isaacsim6_venv/bin/python
LEARN=$HOME/IsaacLab-course/.venv/bin/python
LEARN_ENV=(env PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True PYTHONPATH="$HOME/waffle_mpx/.learning-deps" HF_HUB_OFFLINE=1)
START=(--dock-noise 0 0 --approach .10 .25 --approach-lying .03 .08 --approach-noise .06 20 --approach-noise-lying .02 8
       --approach-max-deg 20 --max-start-turn 18 --upright-pack-heading 45 --strict-start
       --carpet-base --axis-drive --base-actuation .04 .05 --dark-gripper --instructions v10 --fast-render
       --real-look --v11-sensors --soft-items 250 600 --camera-look --shake .4 .2)
DART=(--stop-tolerance .015 6 --base-dart .02 .15 --dart-noise .03 --dart-joint1 .07 --dart-approach .3
      --short-stop-dart .3 .02 .05)
STUDENT_CODE=(--fence .10 20 --student-base-code)
TRAIN_ARGS=(--jpeg-quality 60 --variants 3 --max-still 4)
mkdir -p "$OUT"
at() { [ -n "${1:-}" ] && date -d "$1" +%s || echo 9999999999; }
TEACH_END=$(at "${TEACH_UNTIL:-}"); TEST_END=$(at "${TEST_UNTIL:-}"); KILL_AT=$(at "${TEST_KILL:-}")
log() { echo "[$(date '+%m-%d %H:%M:%S')] $*" | tee -a "$OUT/pipeline.log"; }

encode() {   # chunk folder: VLM / eye features into the shared cache (one encoder at a time)
  ( flock 8
    "${LEARN_ENV[@]}" nice -n 5 "$LEARN" "$A/learning/train_v12.py" "$1" --encode-only "${TRAIN_ARGS[@]}" --workers 4 \
      >> "$OUT/encode.log" 2>&1
    log "encoded $(basename "$1"): $(tail -n 1 "$OUT/encode.log")"
  ) 8>"$OUT/.encode.lock"
}

teach() {   # name first last extra-args...
  local name=$1 first=$2 last=$3; shift 3
  if [ -f "$OUT/$name/results.json" ]; then log "skip $name (done)"; return; fi
  if [ "$(date +%s)" -ge "$TEACH_END" ]; then log "skip $name (past TEACH_UNTIL $TEACH_UNTIL)"; return; fi
  rm -rf "$OUT/$name"
  log "teacher $name seeds $first-$last $*"
  "$ISAAC" "$A/sim/project3_teacher.py" "$SCENE" "$OUT/$name" --seed-range "$first" "$last" --seeds --randomize \
    "${START[@]}" "${DART[@]}" --limit-upright-dart --pairs .5 --absent .10 "$@" > "$OUT/$name.log" 2>&1
  log "teacher $name: $(grep -E '^TEACHER_RESULT' "$OUT/$name.log" || echo 'no result (see log)')"
  [ -f "$OUT/$name/results.json" ] && encode "$OUT/$name" &
}

test_run() {   # name first last extra-args... (scored trials, never training data)
  local name=$1 first=$2 last=$3; shift 3
  if [ -f "$R/$name/results.json" ]; then log "skip $name (done)"; return; fi
  if [ "$(date +%s)" -ge "$TEST_END" ]; then log "skip $name (past TEST_UNTIL $TEST_UNTIL)"; return; fi
  rm -rf "$R/$name"
  log "test $name seeds $first-$last $*"
  timeout -s INT --kill-after 60 $(( KILL_AT - $(date +%s) )) "$ISAAC" "$A/sim/project3_teacher.py" "$SCENE" "$R/$name" --seed-range "$first" "$last" --seeds --randomize \
    "${START[@]}" "${STUDENT_CODE[@]}" "$@" > "$R/$name.log" 2>&1
  log "test $name: $(grep -E '^TEACHER_RESULT' "$R/$name.log" || echo 'no result (see log)')"
}

log "v12 pipeline start (scene $SCENE, out $OUT, TEACH_UNTIL ${TEACH_UNTIL:-none} TEST_UNTIL ${TEST_UNTIL:-none} TEST_KILL ${TEST_KILL:-none})"
( for first in "${CLEAN[@]}"; do teach seeds-$first-$((first + 9)) $first $((first + 9)); done; wait ) &
( for first in "${DAMAGED[@]}"; do teach damaged-$first-$((first + 9)) $first $((first + 9)) --damage 0.6; done; wait ) &
wait

if [ ! -f "$CKPT" ]; then
  log "training $CKPT"
  "${LEARN_ENV[@]}" "$LEARN" "$A/learning/train_v12.py" "$OUT" "$CKPT" --eval-seeds 280 299 440 449 "${TRAIN_ARGS[@]}" \
    > "$R/p3-student-$TAG.log" 2>&1
  log "training: $(grep -E 'demonstrations:|absent frames|final chunk error' "$R/p3-student-$TAG.log" | tr '\n' ' ' | cut -c1-1500)"
fi

if [ -f "$CKPT" ]; then
  test_run p3-student-$TAG-eval "${EVAL[@]}" --student "$CKPT" --instructions v10 --pairs .5 --absent .10 &
  [ ${#EVAL_DAMAGED[@]} -gt 0 ] && test_run p3-student-$TAG-eval-damaged "${EVAL_DAMAGED[@]}" --student "$CKPT" --instructions v10 --damage 0.6 &
  wait
fi

python3 "$A/tools/summarize_v10.py" "$OUT" "$R"/p3-student-$TAG-*/results.json "$R/p3-student-$TAG.log" > "$OUT/SUMMARY.txt" 2>&1
log "done: $OUT/SUMMARY.txt"
exit
}
