#!/usr/bin/env python3
"""Move the real (or Isaac) arm to a named pose, or put the finger ends at a given height, and report where
the arm really is.

  python3 tools/arm_pose.py stow                  # folded over the base (travel / idle)
  python3 tools/arm_pose.py ready                 # the pose every grasp demonstration starts from
  python3 tools/arm_pose.py stow --gripper open --seconds 4
  python3 tools/arm_pose.py tip --r 0.29 --z 0.05 --pitch 0.9     # finger ends 5 cm up, 0.29 m from joint1
  python3 tools/arm_pose.py zero --no-sag-comp      # all joints 0: check the joint zero offsets

stow  : joints (0, -0.90, 0.20, 0.30), fingertips level with the base front, camera looking ahead
ready : the teacher's start pose, fingertips about 16 cm in front of the base
tip   : finger ends (0.147 m along link5) at --r from the joint1 axis and --z above the floor, wrist --pitch rad
        below horizontal. Measure the real finger-end height with a ruler and compare with the report.

Commands are sag-compensated like learning/ros_student.py (tools/measure_sag.py fit, --no-sag-comp to skip).
The report gives the finger-end height from the measured joints and the base pitch from /imu: the base leans
forward on its casters when the arm reaches out, which the joint angles do not see.
"""
import argparse
import json
import math
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'sim'))
import floor_grasp as F   # noqa: E402

import rclpy                                         # noqa: E402
from builtin_interfaces.msg import Duration          # noqa: E402
from rclpy.qos import qos_profile_sensor_data        # noqa: E402
from sensor_msgs.msg import Imu, JointState          # noqa: E402
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint   # noqa: E402

POSES = {'stow': F.STOW, 'ready': tuple(F.ik(.295, .215 - F.SHOULDER_Z, .45)), 'observe': F.OBSERVE,
         # Calibration: by the URDF the upper arm stands almost upright and the forearm, wrist and fingers are
         # level, finger ends 0.306 m above the floor and 0.146 m ahead of the base front edge.
         'zero': (0., 0., 0., 0.)}
GRIP = {'open': F.GRIP_OPEN, 'close': F.GRIP_CLOSE}
JOINTS = ('joint1', 'joint2', 'joint3', 'joint4')
FINGER_FROM_EE = .147 - .126       # finger ends beyond end_effector_link along link5


def tip_target(r, z, pitch):
    """Joints putting the finger ends (not end_effector_link) at (r, z) with the wrist pitched `pitch`."""
    return F.ik(r - FINGER_FROM_EE*math.cos(pitch), z + FINGER_FROM_EE*math.sin(pitch) - F.SHOULDER_Z, pitch)


def base_pitch(imu):
    """Nose-down base pitch (rad) from the IMU orientation (ROS: x forward, y left, z up)."""
    q = imu.orientation
    return math.asin(max(-1., min(1., 2*(q.w*q.y - q.z*q.x))))


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('pose', choices=sorted(POSES) + ['tip'])
    p.add_argument('--r', type=float, help='tip: finger-end distance from the joint1 axis (m)')
    p.add_argument('--z', type=float, help='tip: finger-end height above the floor (m)')
    p.add_argument('--pitch', type=float, default=.9, help='tip: wrist pitch below horizontal (rad)')
    p.add_argument('--seconds', type=float, default=4., help='Motion time (slower is gentler)')
    p.add_argument('--gripper', choices=['open', 'close', 'keep'], default='keep')
    p.add_argument('--tolerance', type=float, default=.08, help='rad')
    p.add_argument('--sag-file', type=Path, default=Path.home()/'waffle_mpx/learning_runs/arm-sag.json')
    p.add_argument('--no-sag-comp', dest='sag_comp', action='store_false')
    args, ros_args = p.parse_known_args()
    if args.pose == 'tip':
        if args.r is None or args.z is None:
            p.error('tip needs --r and --z')
        if args.z < .01:
            p.error('--z below 10 mm would push the fingers into the floor')
        target = tip_target(args.r, args.z, args.pitch)
        if target is None or not F.within_limits(target):
            p.error(f'r {args.r} z {args.z} pitch {args.pitch} is out of reach or outside the R6 joint limits')
    else:
        target = POSES[args.pose]
    target = tuple(map(float, target))
    sag = dict(k2=0., k3=0.)
    if args.sag_comp:
        sag = dict(k2=.042, k3=.073)
        if args.sag_file.exists():
            sag.update({k: v for k, v in json.loads(args.sag_file.read_text()).items() if k in ('k2', 'k3')})
    t2, t3 = F.gravity_torques(*target[1:])
    command = (target[0], target[1] - sag['k2']*t2, target[2] - sag['k3']*t3, target[3])

    rclpy.init(args=ros_args)
    node = rclpy.create_node('arm_pose')
    arm = node.create_publisher(JointTrajectory, 'arm_controller/joint_trajectory', 1)
    grip = node.create_publisher(JointTrajectory, 'gripper_controller/joint_trajectory', 1)
    latest, imu = {}, {}
    node.create_subscription(JointState, 'joint_states', lambda m: latest.update(zip(m.name, m.position)),
                             qos_profile_sensor_data)
    node.create_subscription(Imu, 'imu', lambda m: imu.update(pitch=base_pitch(m)), qos_profile_sensor_data)
    end = time.monotonic() + 10
    while time.monotonic() < end and not all(j in latest for j in JOINTS):
        rclpy.spin_once(node, timeout_sec=.2)
    if not latest:
        print('no /joint_states: is the robot launch running (same ROS_DOMAIN_ID)?')
        return 1
    t = Duration(sec=int(args.seconds), nanosec=int((args.seconds % 1)*1e9))
    end = time.monotonic() + 5   # a message published before the controller's subscription matches is lost
    while time.monotonic() < end and (arm.get_subscription_count() < 1 or
                                       (args.gripper != 'keep' and grip.get_subscription_count() < 1)):
        rclpy.spin_once(node, timeout_sec=.1)
    start = time.monotonic()
    arm.publish(JointTrajectory(joint_names=list(JOINTS),
                                points=[JointTrajectoryPoint(positions=list(command), time_from_start=t)]))
    if args.gripper != 'keep':
        grip.publish(JointTrajectory(joint_names=['gripper_left_joint'],
                                     points=[JointTrajectoryPoint(positions=[GRIP[args.gripper]], time_from_start=t)]))
    end = time.monotonic() + args.seconds + 8
    error = None
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=.2)
        error = max(abs(latest[j] - v) for j, v in zip(JOINTS, target))
        if error < args.tolerance and time.monotonic() - start > args.seconds + 1.5:
            break
    q = [latest[j] for j in JOINTS]
    r, z = F.finger_end(*q[1:])
    line = f'{args.pose}: max joint error {error:.3f} rad ' + ('reached' if error < args.tolerance else 'NOT reached')
    line += f' | finger ends from the joints: r {r*1000:.0f} mm, z {z*1000:.0f} mm'
    if 'pitch' in imu:
        pitch = imu['pitch']
        x = r + F.JOINT1_X                       # ahead of the wheel axle, about which the base leans
        print(line + f' | base pitch {math.degrees(pitch):+.2f} deg -> z with the lean {(z - x*math.sin(pitch))*1000:.0f} mm')
    else:
        print(line + ' | no /imu (base pitch unknown)')
    node.destroy_node()
    rclpy.try_shutdown()
    return 0 if error < args.tolerance else 2


if __name__ == '__main__':
    sys.exit(main())
