"""real_arm.ArrivalGuard on a drooping arm model built from the first real v8 run (2026-12-06,
learning_runs/v8-real-1206-124459): the student asked for the upright-carton grasp, the arm settled 2.6 / 5 / 10 deg
past the commands at joints 2-4, and the gripper closed 46 mm low / 28 mm short.

  python3 learning/test_arrival_guard.py
"""
import math
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent/'sim')]
import floor_grasp as F                      # noqa: E402
from real_arm import ArrivalGuard, StallClose, tip_error   # noqa: E402

GRASP = np.radians([.7, 54.0, .7, -29.3])          # student's arm request at the close (sim frame, from the trace)
DROOP = np.radians([0., 2.6, 5.0, 10.0])           # measured minus commanded near the grasp on the real arm
HZ = 10.


def run(droop, start_error=True, action_grip=-.0009, stuck=None, seconds=8., sink=None, relative=None):
    """Arm follows command + bias + droop with a 0.4 s lag; returns (guard, log of (t, error, gripper command))."""
    guard = ArrivalGuard()
    measured = np.r_[GRASP + (droop if start_error else 0.), F.GRIP_OPEN]
    command_grip, log = F.GRIP_OPEN, []
    for k in range(int(seconds*HZ)):
        t = k / HZ
        # relative: the student asks for measured + offset every step (as v8 does), not a fixed pose
        # (its first closing request is the grasp pose, as on the real arm where it was 30-60 mm away)
        request = GRASP if relative is None or k == 0 else measured[:4] + relative
        target = np.r_[request, action_grip]
        arm, grip, info = guard.step(t, 1/HZ, measured, target, action_grip, command_grip)
        command_grip = grip
        goal = arm + guard.bias + droop
        if sink is not None and measured[4] < F.GRIP_OPEN - .004:   # extra droop once the fingers start closing
            goal = goal + sink
        if stuck is not None:                   # a joint that cannot move (e.g. pressed on the floor)
            goal[stuck] = measured[stuck]
        measured[:4] += (goal - measured[:4]) * (1 - math.exp(-1/HZ/.4))
        measured[4] += np.clip(grip - measured[4], -.0043/HZ, .0043/HZ)   # real fingers closed ~4.3 mm/s
        log.append((t, tip_error(measured[:4], GRASP), grip, info, measured[:4].copy()))
    return guard, log


def main():
    ok = True

    def check(name, cond, detail=''):
        nonlocal ok
        ok &= bool(cond)
        print(f"{'PASS' if cond else 'FAIL'}  {name}  {detail}")

    print(f'without the guard the tip ends {tip_error(GRASP + DROOP, GRASP)*1000:.0f} mm from the request')

    guard, log = run(DROOP)
    held = [g for t, e, g, i, _ in log if i and i['holding']]
    a = guard.arrived
    check('real droop: holds the gripper open first', held and all(g == F.GRIP_OPEN for g in held), f'{len(held)} held decisions')
    check('real droop: arrives within 15 mm before closing', a and not a['timed_out'] and a['error_m'] <= .015,
          f"error {a['error_m']*1000:.1f} mm after {a['waited_s']:.1f} s, bias {np.round(a['bias_deg'], 1).tolist()} deg")
    check('real droop: then closes as the student asks', log[-1][2] < 0, f'gripper command {log[-1][2]*1000:+.1f} mm')
    check('real droop: tip stays on target while closing', log[-1][1] < .015, f'{log[-1][1]*1000:.1f} mm')

    offset = np.radians([1., 1., 0., -1.])   # what v8 kept asking for on the real arm during the hold
    guard, log = run(DROOP, relative=offset, seconds=3.)
    a = guard.arrived
    check('student asks relative to the joints: goal fixed, arrives', a and not a['timed_out'],
          f"error {a['error_m']*1000:.1f} mm after {a['waited_s']:.1f} s")
    check('student asks relative to the joints: goal is the first closing request', np.allclose(guard.goal, GRASP))
    check('student asks relative to the joints: joint1 does not run away', abs(math.degrees(log[-1][4][0] - GRASP[0])) < .5,
          f'joint1 {math.degrees(log[-1][4][0] - GRASP[0]):+.2f} deg from the request at the end')
    check('joint1 gets no correction', guard.bias[0] == 0.)

    sink = np.radians([0., 2., 2., 2.])      # 2nd real run: arrived within 7 mm, then sank 25 mm while closing
    print(f'extra droop while closing alone moves the tip {tip_error(GRASP + sink, GRASP)*1000:.0f} mm')
    guard, log = run(DROOP, sink=sink)
    closing = [e for t, e, g, i, _ in log if i and i.get('tracking')]
    check('sinks while closing: keeps correcting until the fingers are nearly shut', len(closing) > 5,
          f'{len(closing)} tracking decisions')
    check('sinks while closing: tip still within 15 mm at the end', log[-1][1] < .015, f'{log[-1][1]*1000:.1f} mm')

    guard, log = run(DROOP, stuck=1)
    a = guard.arrived
    check('joint2 blocked: joints 3-4 make up for it', a and not a['timed_out'],
          f"error {a['error_m']*1000:.0f} mm after {a['waited_s']:.1f} s, bias {np.round(a['bias_deg'], 1).tolist()} deg")

    guard, log = run(DROOP, stuck=[0, 1, 2, 3])
    a = guard.arrived
    check('whole arm jammed: gives up after 4 s and closes anyway', a and a['timed_out'] and abs(a['waited_s'] - 4.) < .15 and log[-1][2] < 0,
          f"waited {a['waited_s']:.1f} s, error {a['error_m']*1000:.0f} mm")
    check('whole arm jammed: bias within its limit', np.all(np.abs(guard.bias) <= ArrivalGuard.BIAS_MAX + 1e-9),
          f'{np.round(np.degrees(guard.bias), 1).tolist()} deg')

    guard, log = run(np.zeros(4), start_error=False)
    a = guard.arrived
    check('already there: closes on the first decision', a and a['waited_s'] == 0. and not a['timed_out'] and log[0][2] < 0)

    guard, log = run(DROOP, action_grip=F.GRIP_OPEN)
    check('student not closing: guard stays out of the way', guard.since is None and np.all(guard.bias == 0))

    guard, log = run(DROOP)   # reach 0 by default: goal is the request itself
    reach_guard = ArrivalGuard(reach=.006)
    reach_guard.step(0., .1, np.r_[GRASP, F.GRIP_OPEN], np.r_[GRASP, -.001], -.001, F.GRIP_OPEN)
    (x0, z0), p0 = F.fk(GRASP); (x1, z1), p1 = F.fk(reach_guard.goal)
    check('reach 6 mm: goal 6 mm further out, same height, wrist and joint1',
          abs(x1 - x0 - .006) < 1e-6 and abs(z1 - z0) < 1e-6 and abs(p1 - p0) < 1e-6 and reach_guard.goal[0] == GRASP[0],
          f'{(x1-x0)*1000:+.1f} mm out, {(z1-z0)*1000:+.1f} mm up')
    check('reach 6 mm: the arm already at the request is not "arrived" (6 mm left > 5 mm tol)',
          ArrivalGuard(tol=.005, reach=.006).step(0., .1, np.r_[GRASP, F.GRIP_OPEN], np.r_[GRASP, -.001], -.001, F.GRIP_OPEN)[2]['holding'])

    lying = F.ik(.256, .022 - F.SHOULDER_Z, math.radians(58))      # real lying PET: fingers on the floor
    def stall(q, seconds=10., grip=F.GRIP_OPEN, action=F.GRIP_OPEN, wobble=0.):
        sc = StallClose()
        for k in range(int(seconds*HZ)):
            qq = np.array(q) + [0, wobble*math.sin(k), 0, 0]
            if sc.step(k/HZ, np.r_[qq, grip], action):
                return k/HZ
    check('stall close: stopped at floor level with the gripper open -> code closes', stall(lying) is not None,
          f'after {stall(lying)} s')
    check('stall close: not at an upright grasp height', stall(GRASP) is None,
          f'lowest finger {F.finger_lowest(*GRASP[1:4])[1]*1000:.0f} mm')
    check('stall close: not while the arm still moves', stall(lying, wobble=.05) is None)
    check('stall close: not when the student is already closing', stall(lying, action=.010) is None)
    check('stall close: not before 4 s', stall(lying, seconds=3.9) is None)

    guard = ArrivalGuard(tol=0.)
    _, grip, info = guard.step(0., .1, np.r_[GRASP + DROOP, F.GRIP_OPEN], np.r_[GRASP, -.001], -.001, F.GRIP_OPEN)
    check('--arrival-tol 0 turns it off', grip == -.001 and info is None)
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
