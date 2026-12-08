#!/usr/bin/env python3
"""Measure how far the real arm sags under its own weight and fit the sag model used by ros_student.py.

The arm moves through poses in the air (all fingertips at least 7 cm above the floor, nothing within reach),
holds each, and records measured - commanded joint angles. The fit is per joint:
    sag_j2 = k2 * gravity_torque_j2(pose),  sag_j3 = k3 * gravity_torque_j3(pose)   (floor_grasp.gravity_torques)
and is written to ~/waffle_mpx/learning_runs/arm-sag.json, which learning/ros_student.py loads by default.

  python3 tools/measure_sag.py                 # robot launch running, arm free to move, about 1 minute
Ends in the stow pose.
"""
import json
import math
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'sim'))
import floor_grasp as F   # noqa: E402

import numpy as np                                   # noqa: E402
import rclpy                                         # noqa: E402
from builtin_interfaces.msg import Duration          # noqa: E402
from rclpy.qos import qos_profile_sensor_data        # noqa: E402
from sensor_msgs.msg import JointState               # noqa: E402
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint   # noqa: E402

JOINTS = ('joint1', 'joint2', 'joint3', 'joint4')
OUT = Path.home()/'waffle_mpx/learning_runs/arm-sag.json'


def poses():
    out = [('stow', F.STOW), ('observe', F.OBSERVE), ('ready', F.ik(.295, .215 - F.SHOULDER_Z, .45))]
    for name, (r, z, pitch) in [('upright grasp +9 cm', (.300, .155, .45)), ('lying grasp +8 cm', (.272, .10, .90)),
                                ('far forward', (.320, .200, .20)), ('lift', (.295, .26, .45))]:
        out.append((name, F.ik(r, z - F.SHOULDER_Z, pitch)))
    return [(n, tuple(map(float, q))) for n, q in out if q is not None and F.within_limits(q)]


def main():
    rclpy.init()
    node = rclpy.create_node('measure_sag')
    arm = node.create_publisher(JointTrajectory, 'arm_controller/joint_trajectory', 1)
    latest = {}
    node.create_subscription(JointState, 'joint_states', lambda m: latest.update(zip(m.name, m.position)),
                             qos_profile_sensor_data)
    end = time.monotonic() + 10
    while time.monotonic() < end and (arm.get_subscription_count() < 1 or not all(j in latest for j in JOINTS)):
        rclpy.spin_once(node, timeout_sec=.1)
    if not all(j in latest for j in JOINTS):
        print('no /joint_states: is the robot launch running (same ROS_DOMAIN_ID)?')
        return 1
    rows = []
    for name, q in poses() + [('stow', F.STOW)]:
        arm.publish(JointTrajectory(joint_names=list(JOINTS), points=[JointTrajectoryPoint(
            positions=list(q), time_from_start=Duration(sec=4))]))
        end = time.monotonic() + 6.5
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.05)
        samples = []
        end = time.monotonic() + 1.
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.05)
            samples.append([latest[j] for j in JOINTS])
        measured = np.mean(samples, 0)
        err = measured - np.array(q)
        t2, t3 = F.gravity_torques(*q[1:])
        rows.append(dict(pose=name, commanded=list(q), measured=measured.tolist(), error=err.tolist(), torque=[t2, t3]))
        print(f'{name:20s} error j1..j4 {np.round(err, 3)} rad   gravity torque j2 {t2:.2f} j3 {t3:.2f} N m', flush=True)
    t = np.array([r['torque'] for r in rows]); e = np.array([r['error'] for r in rows])
    k2 = float((t[:, 0]*e[:, 1]).sum()/(t[:, 0]**2).sum())
    k3 = float((t[:, 1]*e[:, 2]).sum()/(t[:, 1]**2).sum())
    resid = np.abs(e[:, 1:3] - np.c_[k2*t[:, 0], k3*t[:, 1]]).max()
    OUT.write_text(json.dumps(dict(k2=k2, k3=k3, max_residual_rad=float(resid), when=time.strftime('%Y-%m-%d %H:%M'),
                                   rows=rows), indent=2))
    print(f'\nsag model: j2 {k2:.4f} rad/(N m), j3 {k3:.4f} rad/(N m); worst misfit {resid:.3f} rad -> {OUT}')
    node.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
