#!/usr/bin/env bash
# v10 pipeline (2026-12-07, user: "네, 시작해" + target absent 10 % + speed-ups that keep the dataset).
#   - teacher (sim/project3_teacher.py): wide starts (heading std 20 deg, max 45, lateral 6 cm, item in view or the
#     trial is skipped), the real carpet base (breakaway + lag, real_arm.BaseDeadband in front), lying items driven
#     along their axis, upright items stopped never short of the grasp reach, upright can/PET grasp 0.35 / 75 mm and
#     0.25 / 85 mm, measured octagonal PET, new can / PET / gripper looks, two-item scenes for half of the seeds
#     (both items demonstrated from one shared start), "target absent" demos for 10 % of the trials, v10 wording;
#     same seeds and DART as v9 (clean 100-279, damaged 300-439, eval 280-299 / 440-449);
#   - speed: --fast-render (physics-only frames between the recorded images), two teacher workers, the VLM features
#     of each finished chunk encoded while the next chunks run (train_v10.py --encode-only), tests two at a time;
#   - student: learning/train_v10.py (item-conditioned eye + target pixel loss, 8 modes incl. none);
#   - tests: held-out seeds as trained; oblique starts (25-45 deg); close pairs (5-10 cm, behind / in front);
#     target absent (missed stops; false stops are counted in every other test); item slid 3 cm (cheat check);
#     D435 gap / push before the close in the upright trials.
# Writes ~/waffle_mpx/learning_runs/p3-v10, p3-student-v10.pt, p3-v10/SUMMARY.txt. Finished stages are skipped.
#   tools/run_v10_pipeline.sh                 # everything
#   tools/run_v10_pipeline.sh --seeds A B     # small end-to-end check: teacher seeds A..B, eval on the usual seeds
# Deadlines (optional env, any `date -d` time): TEACH_UNTIL = start no teacher chunk after it (train on what is done);
#   TEST_UNTIL = start no test after it; TEST_KILL = stop a running test at it (its per-trial lines stay in the log).
#   TEACH_UNTIL='05:45' TEST_UNTIL='08:00' TEST_KILL='08:50' tools/run_v10_pipeline.sh
{   # whole script in one block: bash parses it before running, so editing the file while it runs is safe
set -uo pipefail
A=$(cd "$(dirname "$0")/.." && pwd)
R=$HOME/waffle_mpx/learning_runs
OUT=$R/p3-v10
CKPT=$R/p3-student-v10.pt
TAG=v10
if [ "${1:-}" = --seeds ]; then
  OUT=$R/p3-v10-check; CKPT=$R/p3-student-v10-check.pt; TAG=v10-check
  CLEAN=($(seq "$2" 10 "$3"))
  DAMAGED=()
  EVAL=(280 285); EVAL_DAMAGED=()
else
  CLEAN=($(seq 100 10 270))
  DAMAGED=($(seq 300 10 430))
  EVAL=(280 299); EVAL_DAMAGED=(440 449)
fi
SCENE=$HOME/waffle_mpx/simulation/project3_fixed_v6_fine/scene.usda
ISAAC=$HOME/isaacsim6_venv/bin/python
LEARN=$HOME/IsaacLab-course/.venv/bin/python
LEARN_ENV=(env PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True PYTHONPATH="$HOME/waffle_mpx/.learning-deps" HF_HUB_OFFLINE=1)
START=(--dock-noise 0 0 --approach .10 .25 --approach-noise .06 20 --approach-max-deg 45 --strict-start
       --carpet-base --axis-drive --base-actuation .2 .15 --no-depth --dark-gripper --instructions v10 --fast-render
       --real-look)   # 2026-12-08 (user): real carpet only, measured light / item colours / relief (sim/real_look.py)
DART=(--stop-tolerance .015 6 --base-dart .02 .15 --dart-noise .03 --dart-joint1 .07 --dart-approach .3)
TRAIN_ARGS=(--jpeg-quality 60 --variants 3 --max-still 4)   # 2026-12-09: without it the student stalled before the arm start
mkdir -p "$OUT"
at() { [ -n "${1:-}" ] && date -d "$1" +%s || echo 9999999999; }
TEACH_END=$(at "${TEACH_UNTIL:-}"); TEST_END=$(at "${TEST_UNTIL:-}"); KILL_AT=$(at "${TEST_KILL:-}")
log() { echo "[$(date '+%m-%d %H:%M:%S')] $*" | tee -a "$OUT/pipeline.log"; }

encode() {   # chunk folder: VLM / eye features into the shared cache (one encoder at a time)
  ( flock 8
    "${LEARN_ENV[@]}" nice -n 5 "$LEARN" "$A/learning/train_v10.py" "$1" --encode-only "${TRAIN_ARGS[@]}" --workers 4 \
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
    "${START[@]}" "$@" > "$R/$name.log" 2>&1
  log "test $name: $(grep -E '^TEACHER_RESULT' "$R/$name.log" || echo 'no result (see log)')"
}

log "v10 pipeline start (scene $SCENE, out $OUT)"
( for first in "${CLEAN[@]}"; do teach seeds-$first-$((first + 9)) $first $((first + 9)); done; wait ) &
( for first in "${DAMAGED[@]}"; do teach damaged-$first-$((first + 9)) $first $((first + 9)) --damage 0.6; done; wait ) &
wait

if [ ! -f "$CKPT" ]; then
  log "training $CKPT"
  "${LEARN_ENV[@]}" "$LEARN" "$A/learning/train_v10.py" "$OUT" "$CKPT" --eval-seeds 280 299 440 449 "${TRAIN_ARGS[@]}" \
    > "$R/p3-student-$TAG.log" 2>&1
  log "training: $(grep -E 'demonstrations:|absent frames|final chunk error' "$R/p3-student-$TAG.log" | tr '\n' ' ' | cut -c1-1500)"
fi

S=(--student "$CKPT" --instructions v10)
if [ -f "$CKPT" ]; then
  ( test_run p3-student-$TAG-eval "${EVAL[@]}" "${S[@]}" --pairs .5 --absent .10
    test_run p3-student-$TAG-oblique "${EVAL[@]}" "${S[@]}" --start-heading-range 25 45
    test_run p3-student-$TAG-moved "${EVAL[@]}" "${S[@]}" --move-item .03 ) &
  ( test_run p3-student-$TAG-pairs-close "${EVAL[@]}" "${S[@]}" --pairs 1 --pair-gap .05 .10 --pair-kinds behind front
    test_run p3-student-$TAG-absent "${EVAL[@]}" "${S[@]}" --absent 1
    [ ${#EVAL_DAMAGED[@]} -gt 0 ] && test_run p3-student-$TAG-eval-damaged "${EVAL_DAMAGED[@]}" "${S[@]}" --damage 0.6 ) &
  wait
fi

python3 "$A/tools/summarize_v10.py" "$OUT" "$R"/p3-student-$TAG-*/results.json "$R/p3-student-$TAG.log" > "$OUT/SUMMARY.txt" 2>&1
log "done: $OUT/SUMMARY.txt"
exit
}
