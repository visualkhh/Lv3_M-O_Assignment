#!/usr/bin/env bash
# v11 pipeline (2026-12-10; deadline moved to 14:00-15:00: the full v10 seed set if TEACH_UNTIL allows).
#   - teacher (sim/project3_teacher.py) on simulation/project3_v11 with the real robot's three streams
#     (--v11-sensors: wrist colour, aligned depth, front Pi camera) and the sim-to-real work of 12-09:
#     soft can / carton contact, real camera look, camera shake while driving, shiny can and office dome (--real-look),
#     measured base actuation (gain 4 %, lag 50 ms); starts, DART, pairs, absent and damaged items as v10;
#   - two teacher workers (clean seeds from 100, damaged from 300), chunks of 10 seeds, each chunk encoded while the
#     next runs; TEACH_UNTIL stops starting chunks, so the data is whatever is done by then;
#   - student: learning/train_v11.py; tests: held-out seeds (pairs .5, absent .10) and held-out damaged seeds.
# Writes ~/waffle_mpx/learning_runs/p3-v11, p3-student-v11.pt, p3-v11/SUMMARY.txt. Finished stages are skipped.
#   TEACH_UNTIL='11:00' TEST_UNTIL='13:00' TEST_KILL='13:45' tools/run_v11_pipeline.sh
#   tools/run_v11_pipeline.sh --seeds A B     # small end-to-end check
#   TEACH_UNTIL='15:30' tools/run_v11_pipeline.sh --more   # second batch (p3-v11-more, p3-student-v11b.pt): one
#     worker on damaged seeds from 450 at once, the clean worker after p3-v11's tests; trains on p3-v11 + p3-v11-more
{   # whole script in one block: bash parses it before running, so editing the file while it runs is safe
set -uo pipefail
A=$(cd "$(dirname "$0")/.." && pwd)
R=$HOME/waffle_mpx/learning_runs
OUT=$R/p3-v11
CKPT=$R/p3-student-v11.pt
TAG=v11
if [ "${1:-}" = --seeds ]; then
  OUT=$R/p3-v11-check; CKPT=$R/p3-student-v11-check.pt; TAG=v11-check
  CLEAN=($(seq "$2" 10 "$3")); DAMAGED=()
  EVAL=(280 283); EVAL_DAMAGED=()
elif [ "${1:-}" = --more ]; then   # 2026-12-10: deadline moved to the evening
  OUT=$R/p3-v11-more; CKPT=$R/p3-student-v11b.pt; TAG=v11b
  CLEAN=($(seq 600 10 690)); DAMAGED=($(seq 450 10 590))
  EVAL=(280 299); EVAL_DAMAGED=(440 449)
  ROOTS=("$R/p3-v11"); CLEAN_AFTER=$R/p3-v11/SUMMARY.txt
  ENCODE_LOCK=$R/p3-v11/.encode.lock   # one encoder at a time across both pipelines
  FIRST_LOG=$R/p3-v11/pipeline.log   # no new chunk while p3-v11's tests run (8 GB GPU: two Isaac at a time)
else
  CLEAN=($(seq 100 10 270))
  DAMAGED=($(seq 300 10 430))
  EVAL=(280 299); EVAL_DAMAGED=(440 449)
fi
SCENE=$HOME/waffle_mpx/simulation/project3_v11/scene.usda
ISAAC=$HOME/isaacsim6_venv/bin/python
LEARN=$HOME/IsaacLab-course/.venv/bin/python
LEARN_ENV=(env PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True PYTHONPATH="$HOME/waffle_mpx/.learning-deps" HF_HUB_OFFLINE=1)
START=(--dock-noise 0 0 --approach .10 .25 --approach-noise .06 20 --approach-max-deg 45 --strict-start
       --carpet-base --axis-drive --base-actuation .04 .05 --dark-gripper --instructions v10 --fast-render
       --real-look --v11-sensors --soft-items 250 600 --camera-look --shake .4 .2)
DART=(--stop-tolerance .015 6 --base-dart .02 .15 --dart-noise .03 --dart-joint1 .07 --dart-approach .3)
TRAIN_ARGS=(--jpeg-quality 60 --variants 3 --max-still 4)
ROOTS=("${ROOTS[@]}")   # extra training roots (--more)
mkdir -p "$OUT"
at() { [ -n "${1:-}" ] && date -d "$1" +%s || echo 9999999999; }
TEACH_END=$(at "${TEACH_UNTIL:-}"); TEST_END=$(at "${TEST_UNTIL:-}"); KILL_AT=$(at "${TEST_KILL:-}")
log() { echo "[$(date '+%m-%d %H:%M:%S')] $*" | tee -a "$OUT/pipeline.log"; }

encode() {   # chunk folder: VLM / eye features into the shared cache (one encoder at a time)
  ( flock 8
    "${LEARN_ENV[@]}" nice -n 5 "$LEARN" "$A/learning/train_v11.py" "$1" --encode-only "${TRAIN_ARGS[@]}" --workers 4 \
      >> "$OUT/encode.log" 2>&1
    log "encoded $(basename "$1"): $(tail -n 1 "$OUT/encode.log")"
  ) 8>"${ENCODE_LOCK:-$OUT/.encode.lock}"
}

teach() {   # name first last extra-args...
  local name=$1 first=$2 last=$3; shift 3
  if [ -f "$OUT/$name/results.json" ]; then log "skip $name (done)"; return; fi
  while [ -n "${FIRST_LOG:-}" ] && grep -q '\] test ' "$FIRST_LOG" && ! grep -q '\] done: ' "$FIRST_LOG"; do sleep 60; done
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
    "${START[@]}" "$@" > "$R/$name.log" 2>&1
  log "test $name: $(grep -E '^TEACHER_RESULT' "$R/$name.log" || echo 'no result (see log)')"
}

log "v11 pipeline start (scene $SCENE, out $OUT, TEACH_UNTIL ${TEACH_UNTIL:-none} TEST_UNTIL ${TEST_UNTIL:-none} TEST_KILL ${TEST_KILL:-none})"
( while [ -n "${CLEAN_AFTER:-}" ] && [ ! -f "$CLEAN_AFTER" ]; do sleep 60; done
  for first in "${CLEAN[@]}"; do teach seeds-$first-$((first + 9)) $first $((first + 9)); done; wait ) &
( for first in "${DAMAGED[@]}"; do teach damaged-$first-$((first + 9)) $first $((first + 9)) --damage 0.6; done; wait ) &
wait

if [ ! -f "$CKPT" ]; then
  log "training $CKPT"
  "${LEARN_ENV[@]}" "$LEARN" "$A/learning/train_v11.py" "${ROOTS[@]}" "$OUT" "$CKPT" --eval-seeds 280 299 440 449 "${TRAIN_ARGS[@]}" \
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
