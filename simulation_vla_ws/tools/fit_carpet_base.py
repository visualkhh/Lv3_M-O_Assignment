#!/usr/bin/env python3
"""Fit the simulated base (sim/approach_v10.CarpetBase) to a real step test (tools/base_step_test.py).

Truth for the body motion: linear speed from the odom POSE differences (wheel encoders, not the twist field) and
yaw rate from the IMU gyro (the wheels skid on the carpet when turning). The odom TWIST field is what the robot's
own code (BaseDeadband, ros_student) sees; it is a rolling mean (diff_drive_controller velocity_rolling_window_size
10), so it is fitted separately as a moving average of the true speed.

Model per axis: command -> pure delay -> static friction (no start below `stick` from rest) -> first order lag tau
-> gain. Grid search, error = mean |model - truth| over the whole test.

  python3 tools/fit_carpet_base.py base_step_....json [--travel-m 0.47]   # --travel-m: tape-measured travel
"""
import argparse
import json
import math

import numpy as np


def resample(t, v, grid):
    return np.interp(grid, t, v)


def simulate(cmd, dt, delay, tau, stick, gain):
    out = np.zeros_like(cmd)
    n = int(round(delay/dt))
    v = 0.
    a = 1 - math.exp(-dt/tau) if tau > 0 else 1.
    for i in range(len(cmd)):
        target = cmd[i - n] if i >= n else 0.
        if abs(v) < 1e-4 and abs(target) < stick:
            target = 0.
        v += (target - v)*a
        if abs(target) < 1e-9 and abs(v) < stick/4:
            v = 0.
        out[i] = v*gain
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('log')
    p.add_argument('--travel-m', type=float, help='forward travel measured with a tape (linear + ramp parts)')
    args = p.parse_args()
    L = json.load(open(args.log))
    od, imu, sent = np.array(L['odom']), np.array(L['imu']), np.array(L['sent'])
    dt = .01
    grid = np.arange(sent[0, 0], min(od[-1, 0], imu[-1, 0]), dt)
    # Commands as zero-order hold of what was sent
    idx = np.clip(np.searchsorted(sent[:, 0], grid, side='right') - 1, 0, len(sent) - 1)
    cmd_v, cmd_w = sent[idx, 1], sent[idx, 2]
    # Truth
    t = od[:, 0]
    seg = np.hypot(np.diff(od[:, 3]), np.diff(od[:, 4]))
    fwd = np.sign(np.cos(np.arctan2(np.diff(od[:, 4]), np.diff(od[:, 3])) - od[1:, 5]))
    v_pose = resample((t[1:] + t[:-1])/2, seg*fwd/np.maximum(np.diff(t), 1e-3), grid)
    w_imu = resample(imu[:, 0], imu[:, 1], grid)
    v_odom, w_odom = resample(t, od[:, 1], grid), resample(t, od[:, 2], grid)
    lin = np.abs(cmd_w) < 1e-9
    ang = np.abs(cmd_v) < 1e-9

    def fit(cmd, truth, mask, sticks, gains):
        best = None
        for delay in np.arange(0., .41, .02):
            for tau in (.02, .04, .06, .08, .1, .13, .16, .2, .25, .3, .4):
                for stick in sticks:
                    for gain in gains:
                        e = np.abs(simulate(cmd, dt, delay, tau, stick, gain) - truth)[mask].mean()
                        if best is None or e < best[0]:
                            best = (e, delay, tau, stick, gain)
        return best

    lin_mask = lin & (grid < grid[np.argmax(np.abs(cmd_w) > 0)] if (np.abs(cmd_w) > 0).any() else lin)
    ang_mask = ang & ~lin_mask
    bl = fit(cmd_v, v_pose, lin_mask, [0., .004, .006, .008, .009, .010, .011, .012, .014], [.9, .95, 1., 1.05])
    ba = fit(cmd_w, w_imu, ang_mask, [0., .005, .01, .012, .015, .02, .025, .03], [.85, .88, .9, .92, .94, .96, 1.])
    print(f'linear : delay {bl[1]:.2f} s, tau {bl[2]:.2f} s, breakaway {bl[3]*1000:.0f} mm/s, gain {bl[4]:.2f} '
          f'(mean error {bl[0]*1000:.1f} mm/s)')
    print(f'angular: delay {ba[1]:.2f} s, tau {ba[2]:.2f} s, breakaway {ba[3]:.3f} rad/s, gain {ba[4]:.2f} '
          f'(mean error {ba[0]:.4f} rad/s; IMU = true yaw rate)')
    # odom twist = moving average of the true (wheel) speed, plus transport delay
    best = None
    wheel_v = v_pose
    wheel_w = resample((t[1:] + t[:-1])/2, np.diff(np.unwrap(od[:, 5]))/np.maximum(np.diff(t), 1e-3), grid)
    for win in np.arange(.1, 1.21, .05):
        k = max(1, int(round(win/dt)))
        ker = np.ones(k)/k
        for lag in np.arange(0., .31, .02):
            s = int(round(lag/dt))
            mv = np.convolve(wheel_v, ker)[:len(grid)]; mw = np.convolve(wheel_w, ker)[:len(grid)]
            mv = np.concatenate([np.zeros(s), mv[:len(grid) - s]]); mw = np.concatenate([np.zeros(s), mw[:len(grid) - s]])
            e = np.abs(mv - v_odom)[lin_mask].mean()/.02 + np.abs(mw - w_odom)[ang_mask].mean()/.1
            if best is None or e < best[0]:
                best = (e, win, lag)
    print(f'odom twist: moving average over {best[1]:.2f} s + {best[2]:.2f} s delay of the wheel speed '
          f'(centre delay {best[1]/2 + best[2]:.2f} s)')
    a, o = od[0], od[-1]
    yaw_odom = math.degrees(np.unwrap(od[:, 5])[-1] - od[0, 5])
    yaw_imu = math.degrees(np.sum(imu[1:, 1]*np.diff(imu[:, 0])))
    print(f'heading over the test: odom {yaw_odom:+.1f} deg, IMU {yaw_imu:+.1f} deg')
    if args.travel_m:
        lin_odom = np.sum(seg[(t[1:] < grid[lin_mask][-1])])
        print(f'forward travel: odom {lin_odom:.3f} m, tape {args.travel_m:.3f} m -> linear scale {args.travel_m/lin_odom:.3f}')


if __name__ == '__main__':
    main()
