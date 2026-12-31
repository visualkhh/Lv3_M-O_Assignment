#!/usr/bin/env bash
# v9 pipeline (2026-12-05): the VLA also does the approach. It takes over 10-25 cm short of the docking pose (where
# navigation leaves the robot, item in view with the arm in floor_grasp.LOOK), turns and drives in, then grasps.
#   - teacher: sim/project3_teacher.py --approach (closed-loop drive-in) + --base-dart (OU offset on the executed
#     twist, clean label) + the v8 arm DART;
#   - student: learning/train_v9.py (v8 eye student + base twist output, measured twist not an input), trained on
#     the v9 approach demos plus the v8 grasp-only demos (wide docking error);
#   - tests on the held-out seeds: v9 from the same kind of start; v9 with the item slid 3 cm sideways 1.5 s in
#     (cheat check: a student that replays a motion misses it); the rule-based pipeline it replaces (precise
#     docking from 15 cm short + scripted grasp that trusts the docking).
#   - v9 again with varied instructions (learning/instructions_v9: colour/brand words, no pose word, English).
#   - same starting wrist image and robot state, two visible items, one rollout per target instruction.
# Waits for the v8 pipeline (shares the GPU). Writes ~/waffle_mpx/learning_runs/p3-v9, p3-student-v9.pt and
# p3-v9/SUMMARY.txt. Each stage is skipped once done. Teacher demos come in 10-seed chunks.
#   tools/run_v9_pipeline.sh           # the whole pipeline, after the v8 pipeline
#   tools/run_v9_pipeline.sh --paired  # only the paired-target evaluation, using the existing v9 checkpoint
#   tools/run_v9_pipeline.sh --can-pilot  # compare upright-can teacher descent on the same seeds
#   tools/run_v9_pipeline.sh --early   # (2026-12-06, user) v9 teacher chunks in a free Isaac slot while the v8
#     teachers still run (one v8 worker left); stops when the v8 teacher phase ends and kills its running chunk as
#     soon as train_v8 starts (the chunk is redone later by the main run, which skips finished chunks)
{   # whole script in one block: bash parses it before running, so editing the file while it waits is safe
set -uo pipefail
A=$(cd "$(dirname "$0")/.." && pwd)
R=$HOME/waffle_mpx/learning_runs
OUT=$R/p3-v9
SCENE=$HOME/waffle_mpx/simulation/project3_fixed_v6_fine/scene.usda
ISAAC=$HOME/isaacsim6_venv/bin/python
LEARN=$HOME/IsaacLab-course/.venv/bin/python
CKPT=$R/p3-student-v9.pt
# Start 10-25 cm short, heading std 12 deg (so +-15 deg is well covered; starts with the item out of view are
# redrawn); per-trial base actuation error (gain +-20 %, up to 150 ms delay) so a drive
# cannot be replayed open loop. Depth is not used by train_v9.
START=(--dock-noise 0 0 --approach .10 .25 --approach-noise .03 12 --base-actuation .2 .15 --no-depth)
# The teacher stops within a per-trial tolerance (up to 15 mm / 6 deg), so the grasp after the drive has to correct
# from the image too (not one fixed motion); DART on the executed twist and on the arm, clean labels.
DART=(--stop-tolerance .015 6 --base-dart .02 .15 --dart-noise .03 --dart-joint1 .07 --dart-approach .3)
mkdir -p "$OUT"
log() { echo "[$(date '+%m-%d %H:%M:%S')] $*" | tee -a "$OUT/pipeline.log"; }

teach() {   # name first last extra-args...
  local name=$1 first=$2 last=$3; shift 3
  if [ -f "$OUT/$name/results.json" ]; then log "skip $name (done)"; return; fi
  rm -rf "$OUT/$name"
  log "teacher $name seeds $first-$last $*"
  "$ISAAC" "$A/sim/project3_teacher.py" "$SCENE" "$OUT/$name" --seed-range "$first" "$last" --seeds --randomize \
    "${START[@]}" "${DART[@]}" "$@" > "$OUT/$name.log" 2>&1
  log "teacher $name: $(grep -E '^TEACHER_RESULT' "$OUT/$name.log" || echo 'no result (see log)')"
}

test_run() {   # name first last extra-args... (scored trials, never training data)
  local name=$1 first=$2 last=$3; shift 3
  if [ -f "$R/$name/results.json" ]; then log "skip $name (done)"; return; fi
  rm -rf "$R/$name"
  log "test $name seeds $first-$last $*"
  "$ISAAC" "$A/sim/project3_teacher.py" "$SCENE" "$R/$name" --seed-range "$first" "$last" --seeds --randomize "$@" \
    > "$R/$name.log" 2>&1
  log "test $name: $(grep -E '^(TEACHER_RESULT|PAIRED_TARGETS)' "$R/$name.log" || echo 'no result (see log)')"
}

paired_run() (
  flock -n 9 || { log 'paired target evaluation already running'; return 1; }
  local name=p3-student-v9-paired
  if [ -d "$R/$name" ] && [ ! -f "$R/$name/results.json" ]; then
    local fresh
    fresh=$(mktemp -d "$R/$name-XXXXXX") || return 1
    name=$(basename "$fresh")
  fi
  test_run "$name" 280 285 "${START[@]}" --paired-targets --student "$CKPT"
  python3 - "$R/$name/results.json" <<'PY'
import json
from pathlib import Path
import sys

path = Path(sys.argv[1])
if not path.is_file():
    sys.exit(f'No paired evaluation result at {path}')
if not json.loads(path.read_text())['paired_targets']['scored_pairs']:
    sys.exit(f'No valid paired starts in {path}')
PY
) 9>"$R/.p3-student-v9-paired.lock"

if [ "${1:-}" = --paired ]; then
  [ -f "$CKPT" ] || { echo "v9 체크포인트가 아직 없습니다. $CKPT" >&2; exit 1; }
  paired_run
  exit $?
fi

if [ "${1:-}" = --can-pilot ]; then
  shift
  # Four prior failures and four prior successes spread across the existing clean teacher seeds.
  SEEDS=("$@"); [ "${#SEEDS[@]}" -gt 0 ] || SEEDS=(102 113 162 172 213 219 269 276)
  PILOT=$(mktemp -d "$R/p3-v9-upright-can-pilot-XXXXXX") || exit 1
  echo "Upright can teacher comparison: $PILOT"
  for variant in control limited; do
    extra=()
    [ "$variant" = control ] || extra=(--limit-upright-can-dart)
    "$ISAAC" "$A/sim/project3_teacher.py" "$SCENE" "$PILOT/$variant" --seeds "${SEEDS[@]}" --items can_slim \
      --randomize "${START[@]}" "${DART[@]}" "${extra[@]}" > "$PILOT/$variant.log" 2>&1 || {
      tail -n 30 "$PILOT/$variant.log"; exit 1;
    }
    grep -E '^TEACHER_RESULT' "$PILOT/$variant.log"
  done
  python3 - "$PILOT" <<'PY'
import json
from pathlib import Path
import sys

root = Path(sys.argv[1])

def read(variant):
    return {r['seed']: r for r in json.loads((root/variant/'results.json').read_text())['results']}

control, limited = read('control'), read('limited')
if control.keys() != limited.keys():
    sys.exit('Teacher pilot did not finish the same seeds in both runs.')
rows = []
for seed, prior in control.items():
    after = limited[seed]
    if prior['settled_pose'] == after['settled_pose'] == 'upright':
        rows.append(dict(seed=seed, control=prior['success'], limited=after['success'],
                         control_lift_m=prior.get('final_lift_m'), limited_lift_m=after.get('final_lift_m')))
if not rows:
    sys.exit('Teacher pilot has no comparable upright-can trials.')
report = dict(trials=len(rows), control_successes=sum(r['control'] for r in rows),
              limited_successes=sum(r['limited'] for r in rows), comparison=rows)
(root/'comparison.json').write_text(json.dumps(report, indent=2) + '\n')
print(f"Upright can teacher {report['control_successes']}/{len(rows)} with standard DART, "
      f"{report['limited_successes']}/{len(rows)} with the descent limit. {root/'comparison.json'}")
PY
  exit $?
fi

CLEAN=($(seq 100 10 270))      # seeds-100-109 ... seeds-270-279
DAMAGED=($(seq 300 10 430))    # damaged-300-309 ... damaged-430-439 (--damage 0.6)

v8_teachers() { pgrep -fc "^[^ ]*python[^ ]* [^ ]*project3_teacher.py [^ ]* [^ ]*learning_runs/p3-v8/" || true; }
v8_training() { pgrep -f "^[^ ]*python[^ ]* [^ ]*learning/train_v8.py" > /dev/null; }

if [ "${1:-}" = --early ]; then
  log "v9 early teacher: waits for a free slot (one v8 teacher worker left)"
  for first in "${CLEAN[@]}"; do
    name=seeds-$first-$((first + 9))
    [ -f "$OUT/$name/results.json" ] && continue
    while :; do   # a free slot: exactly one v8 teacher; none twice in a row (30 s apart) = v8 teacher phase over
      n=$(v8_teachers)
      if v8_training || ! pgrep -f "tools/run_v8_pipeline.sh" > /dev/null; then log "v9 early teacher: v8 past its teachers, stop"; exit 0; fi
      if [ "$n" = 0 ]; then sleep 30; [ "$(v8_teachers)" = 0 ] && { log "v9 early teacher: v8 teachers done, stop"; exit 0; }; continue; fi
      [ "$n" = 1 ] && break
      sleep 60
    done
    rm -rf "$OUT/$name"
    log "early teacher $name seeds $first-$((first + 9))"
    "$ISAAC" "$A/sim/project3_teacher.py" "$SCENE" "$OUT/$name" --seed-range "$first" $((first + 9)) --seeds --randomize \
      "${START[@]}" "${DART[@]}" > "$OUT/$name.log" 2>&1 &
    pid=$!
    while kill -0 $pid 2>/dev/null; do
      if v8_training; then
        log "early teacher $name: train_v8 started, killing it (redone by the main run)"
        kill -INT $pid; sleep 20; kill -KILL $pid 2>/dev/null
      fi
      sleep 15
    done
    wait $pid
    log "early teacher $name: $(grep -E '^TEACHER_RESULT' "$OUT/$name.log" || echo 'no result (killed or failed)')"
  done
  log "v9 early teacher: all clean chunks done"
  exit 0
fi

while pgrep -f "tools/run_v8_pipeline.sh" > /dev/null; do sleep 120; done
log "v9 pipeline start (scene $SCENE)"
# The early runner takes clean chunks from the front; the main run does the rest (and anything it left unfinished).
( for first in "${CLEAN[@]}"; do teach seeds-$first-$((first + 9)) $first $((first + 9)); done ) &
( for first in "${DAMAGED[@]}"; do teach damaged-$first-$((first + 9)) $first $((first + 9)) --damage 0.6; done ) &
wait

if [ ! -f "$CKPT" ]; then
  log "training $CKPT"
  ROOTS=("$OUT"); [ -d "$R/p3-v8" ] && ROOTS+=("$R/p3-v8")
  PYTORCH_CUDA_ALLOC_CONF=expandable_segments:True PYTHONPATH="$HOME/waffle_mpx/.learning-deps" HF_HUB_OFFLINE=1 "$LEARN" "$A/learning/train_v9.py" "${ROOTS[@]}" "$CKPT" \
    --eval-seeds 280 299 440 449 --jpeg-quality 60 --variants 3 > "$R/p3-student-v9.log" 2>&1
  log "training: $(grep -E 'demonstrations:|final chunk error' "$R/p3-student-v9.log" | tr '\n' ' ' | cut -c1-1200)"
fi

if [ -f "$CKPT" ]; then
  ( test_run p3-student-v9-eval 280 299 "${START[@]}" --student "$CKPT"
    test_run p3-student-v9-eval-damaged 440 449 "${START[@]}" --damage 0.6 --student "$CKPT"
    test_run p3-student-v9-moved 280 299 "${START[@]}" --move-item .03 --student "$CKPT"
    test_run p3-student-v9-paraphrased 280 299 "${START[@]}" --paraphrase --student "$CKPT" ) &
  ( test_run p3-rules-v9-eval 280 299 --dock-noise 0 0 --dock-perception --arrive-noise .03 6 --motion-noise .01 1.5 --blind-teacher
    test_run p3-rules-v9-eval-damaged 440 449 --dock-noise 0 0 --dock-perception --arrive-noise .03 6 --motion-noise .01 1.5 \
      --damage 0.6 --blind-teacher ) &
  wait
  # Same moved items for the rule-based pipeline (needs the sides of the student's moved test).
  test_run p3-rules-v9-moved 280 299 --dock-noise 0 0 --dock-perception --arrive-noise .03 6 --motion-noise .01 1.5 \
    --blind-teacher --move-item .03 --move-signs "$R/p3-student-v9-moved/results.json"
  # The instruction names the other pose (standing <-> lying): does the student follow the sentence?
  test_run p3-student-v9-poseflip 280 299 "${START[@]}" --say-pose flip --student "$CKPT"
  paired_run
fi

{
  echo "v9 pipeline finished $(date)"
  for f in "$OUT"/*/results.json "$R"/p3-student-v9-*/results.json "$R"/p3-rules-v9-*/results.json; do
    [ -f "$f" ] && python3 -c "
import json, sys, collections
d = json.load(open(sys.argv[1])); c = collections.defaultdict(lambda: [0, 0])
for r in d['results']:
    c[(r['item'], r['pose'])][0] += bool(r['success']); c[(r['item'], r['pose'])][1] += 1
print(f\"{sys.argv[1]}: {d['successes']}/{d['trials']}  \" + ', '.join(f'{i} {p} {a}/{b}' for (i, p), (a, b) in sorted(c.items())))
if 'paired_targets' in d:
    print('   paired targets:', d['paired_targets'])" "$f"
  done
  grep -E 'final chunk error' "$R/p3-student-v9.log"
  for f in "$R"/p3-student-v9-*/results.json; do
    [ -f "$f" ] && python3 -c "
import json, sys, numpy as np
d = json.load(open(sys.argv[1])); a = [r['approach']['student_arrival'] for r in d['results'] if (r.get('approach') or {}).get('student_arrival')]
if a:
    print(sys.argv[1], 'where the student stopped: reach error mm median %.0f, |.| p90 %.0f; bearing |deg| median %.1f, p90 %.1f; arm never left the drive pose %d' % (
        np.median([x['reach_error_m'] for x in a])*1000, np.percentile([abs(x['reach_error_m']) for x in a], 90)*1000,
        np.median([abs(x['bearing_deg']) for x in a]), np.percentile([abs(x['bearing_deg']) for x in a], 90), len(d['results']) - len(a)))
b = [(abs(r['approach'].get('start_bearing_deg', 0.)), r['success']) for r in d['results'] if r.get('approach')]
print('   success by |start bearing|: ' + ', '.join(f'{lo}-{hi} deg {sum(ok for x, ok in b if lo <= x < hi)}/{sum(lo <= x < hi for x, _ in b)}'
                                                     for lo, hi in ((0, 5), (5, 10), (10, 15), (15, 90))))" "$f"
  done
  f=$R/p3-student-v9-paraphrased/results.json
  [ -f "$f" ] && python3 -c "
import json, sys
for r in json.load(open(sys.argv[1]))['results']:
    print('   ', 'OK  ' if r['success'] else 'FAIL', r['item'], r.get('settled_pose', r['pose']), '|', r.get('instruction', ''))" "$f"
} > "$OUT/SUMMARY.txt"
log "done: $OUT/SUMMARY.txt"
exit
}
