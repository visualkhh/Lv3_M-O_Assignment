"""real_arm.BaseDeadband on a carpet base model built from the real v9 runs (2026-12-07):
  - v9-real-1207-095845: 2-3 mm/s and 0.01 rad/s left the base standing (odom 0.3 / 0.0 mm/s), 7.7 mm/s moved it;
  - v9-real-1207-143645: the base runs about 0.5 s behind its commands (first-order lag), so the old owed-motion
    version sent -12 mm/s while the student slowed from +60 to +10 (the user saw the base jerk).

  python3 learning/test_base_deadband.py
"""
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent/'sim')]
from real_arm import BaseDeadband   # noqa: E402

HZ = 7.5                             # real decision rate (median 133 ms)
STICK = np.array([.006, .02])        # a base at rest does not start below these
TAU = .35                            # s, first-order lag of the odom behind the command (0.5 s to ~75 %)
RUNS = Path.home()/'waffle_mpx/learning_runs'


def carpet(commands, guard=None):
    """Returns (asked motion, moved, sent commands)."""
    dt = 1/HZ
    v, moved, sent_log = np.zeros(2), np.zeros(2), []
    for c in commands:
        c = np.asarray(c, float)
        sent = c if guard is None else guard.step(c, v, dt)[0]
        sent_log.append(sent)
        target = np.where((np.abs(v) < 1e-4) & (np.abs(sent) < STICK), 0., sent)
        v = v + (target - v)*(1 - np.exp(-dt/TAU))
        v = np.where((np.abs(target) < 1e-9) & (np.abs(v) < STICK/4), 0., v)
        moved += v*dt
    return np.sum(commands, axis=0)*dt, moved, np.array(sent_log)


def main():
    ok = True

    def check(name, cond, detail=''):
        nonlocal ok
        ok &= bool(cond)
        print(('PASS ' if cond else 'FAIL ') + name + (f'  ({detail})' if detail else ''))

    creep = [(.003, .01)] * 60                     # 8 s of the real hesitation
    asked, plain, _ = carpet(creep)
    check('model: without it the base stands still', np.all(np.abs(plain) < 1e-9), f'asked {asked[0]*1000:.0f} mm')
    asked, moved, sent = carpet(creep, BaseDeadband())
    check('creep from rest: moves about what was asked', abs(moved[0] - asked[0]) < .006 and abs(moved[1] - asked[1]) < .04,
          f'asked {asked[0]*1000:.0f} mm / {np.degrees(asked[1]):.1f} deg, moved {moved[0]*1000:.0f} mm / '
          f'{np.degrees(moved[1]):.1f} deg in 8 s')
    pushes = int(np.sum(np.diff((sent[:, 0] != creep[0][0]).astype(int)) == 1))
    check('creep: a few pushes, not a jitter', pushes <= 8, f'{pushes} pushes in 8 s')
    check('creep: never faster than the minimum speed', np.all(np.abs(sent) <= BaseDeadband().min_speed + 1e-9))

    fast = [(.06, .2)] * 20
    _, _, sent = carpet(fast, BaseDeadband())
    check('fast commands go out unchanged', np.allclose(sent, fast))
    _, _, sent = carpet([(0., 0.)] * 20, BaseDeadband())
    check('zero stays zero', np.all(sent == 0))
    _, _, sent = carpet(creep, BaseDeadband(min_speed=(0., 0.)))
    check('0 0 turns it off', np.allclose(sent, creep))

    slow_down = [(.06, 0.)] * 20 + [(.008, 0.)] * 4 + [(.004, 0.)] * 6 + [(.0005, 0.)] * 10
    _, _, sent = carpet(slow_down, BaseDeadband())
    check('slowing down from a drive: commands untouched while the base still rolls',
          np.allclose(sent[:30], slow_down[:30]), f'{np.round(sent[20:30, 0]*1000, 1)}')

    real = RUNS/'v9-real-1207-143645/trace.jsonl'
    if real.exists():
        rows = [json.loads(line) for line in real.open()]
        cmds = np.array([r['action'][:2] for r in rows])
        odom = np.array([r['state'][:2] for r in rows])
        guard, sent = BaseDeadband(), []
        for k in range(len(rows)):
            dt = rows[k]['real_elapsed'] - rows[k - 1]['real_elapsed'] if k else 1/HZ
            sent.append(guard.step(cmds[k], odom[k], dt)[0])
        sent = np.array(sent)
        against = np.sign(sent) * np.sign(cmds) < 0
        check('real 143645 replay (recorded odom): never against the student', not against.any())
        changed = np.abs(sent - cmds) > 1e-9
        t = np.array([r['real_elapsed'] for r in rows])
        check('real 143645 replay: nothing raised while the base rolled to a stop (until 5.2 s)',
              not changed[t < 5.2].any(),
              f'pushed at {[round(t[k], 1) for k in np.flatnonzero(changed.any(1))][:8]}')

    lean = [(.0005, -.003)] * int(20*HZ)            # 20 s of v11 asking a tiny right turn (lying can, 12-10)
    asked, moved, sent = carpet(lean, BaseDeadband())
    check('tiny turn: the base turns right about as asked, never faster than the minimum',
          moved[1] < 0 and abs(moved[1] - asked[1]) < .015 and np.all(np.abs(sent[:, 1]) <= .03 + 1e-9)
          and abs(moved[0]) < 1e-9,
          f'asked {np.degrees(asked[1]):.1f} deg, turned {np.degrees(moved[1]):.1f} deg, forward {moved[0]*1000:.1f} mm')

    can = RUNS.parent/'real_runs/combo-153452/v11/trace.jsonl'
    if can.exists():
        rows = [json.loads(line) for line in can.open()]
        cmds = [r['sent'][:2] for r in rows if 14. <= r['elapsed'] < 56.]
        asked, moved, sent = carpet(cmds, BaseDeadband())
        check('real combo 15:34 14-56 s (lying can): the base turns about as asked',
              moved[1] < 0 and abs(moved[1] - asked[1]) < .015,
              f'asked {np.degrees(asked[1]):.1f} deg, turned {np.degrees(moved[1]):.1f} deg (real run: 0)')

    stuck = RUNS/'v9-real-1207-095845/trace.jsonl'
    if stuck.exists():
        rows = [json.loads(line) for line in stuck.open()]
        cmds = [r['sent'][:2] for r in rows if 8. <= r['elapsed'] < 15.5]
        asked, moved, sent = carpet(cmds, BaseDeadband())
        check('real 095845 8-15.5 s: the stuck base creeps in about as asked', abs(moved[0] - asked[0]) < .006,
              f'asked {asked[0]*1000:.0f} mm, moved {moved[0]*1000:.0f} mm (real run: 0)')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
