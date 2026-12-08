"""Report the stationary arm state from ROS without sending any robot commands."""

import argparse
import json
import math
from pathlib import Path
import statistics
import sys
import time

import rclpy
from control_msgs.msg import JointTrajectoryControllerState
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'sim'))
import floor_grasp as geometry  # noqa: E402

JOINTS = ('joint1', 'joint2', 'joint3', 'joint4')


def ordered_positions(names, positions):
    values = dict(zip(names, positions))
    if all(joint in values and math.isfinite(values[joint]) for joint in JOINTS):
        return [values[joint] for joint in JOINTS]
    return None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--tip-height-mm', type=float, help='Physical height already measured in this pose')
    parser.add_argument('--wait', type=float, default=15., help='Seconds to allow for DDS discovery and samples')
    args = parser.parse_args()
    if args.tip_height_mm is not None and (not math.isfinite(args.tip_height_mm) or args.tip_height_mm < 0):
        parser.error('--tip-height-mm must be a finite, nonnegative number')
    if not math.isfinite(args.wait) or args.wait < 1:
        parser.error('--wait must be at least one second')

    joint_samples = []
    joint_message_ages = []
    full_joint_count = 0
    pitch_samples = []
    controller = None
    with rclpy.init():
        node = rclpy.create_node('project3_arm_state_report')

        def stamp_age(message):
            stamp = message.header.stamp
            return node.get_clock().now().nanoseconds / 1e9 - (stamp.sec + stamp.nanosec / 1e9)

        def on_joints(message):
            nonlocal full_joint_count
            age = stamp_age(message)
            joint_message_ages.append(age)
            positions = ordered_positions(message.name, message.position)
            if positions is not None:
                full_joint_count += 1
                if abs(age) <= 1.0:
                    joint_samples.append(positions)

        def on_controller(message):
            nonlocal controller
            if abs(stamp_age(message)) <= 1.0:
                controller = {
                    field: ordered_positions(message.joint_names, getattr(message, field).positions)
                    for field in ('reference', 'feedback', 'error')
                }

        def on_imu(message):
            q = message.orientation
            if (message.orientation_covariance[0] != -1 and abs(stamp_age(message)) <= 1.0
                    and all(math.isfinite(v) for v in (q.w, q.x, q.y, q.z))):
                pitch_samples.append(math.asin(max(-1., min(1., 2 * (q.w * q.y - q.z * q.x)))))

        node.create_subscription(JointState, '/joint_states', on_joints, qos_profile_sensor_data)
        node.create_subscription(JointTrajectoryControllerState, '/arm_controller/controller_state',
                                 on_controller, qos_profile_sensor_data)
        node.create_subscription(Imu, '/imu', on_imu, qos_profile_sensor_data)
        deadline = time.monotonic() + args.wait
        try:
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.2)
            publishers = [endpoint.node_name for endpoint in node.get_publishers_info_by_topic('/joint_states')]
        finally:
            node.destroy_node()

    if len(publishers) > 1:
        print(json.dumps({'joint_state_publishers': publishers,
                          'joint_messages_received': len(joint_message_ages)}, indent=2), file=sys.stderr)
        print('Multiple /joint_states publishers discovered. Use a dedicated robot ROS domain before calibration.',
              file=sys.stderr)
        return 1

    if not joint_samples:
        diagnostics = {
            'joint_state_publishers': publishers,
            'joint_messages_received': len(joint_message_ages),
            'messages_with_all_arm_joints': full_joint_count,
            'joint_message_age_range_seconds': [round(min(joint_message_ages), 3), round(max(joint_message_ages), 3)]
            if joint_message_ages else None,
        }
        print(json.dumps(diagnostics, indent=2), file=sys.stderr)
        if not joint_message_ages:
            print('No /joint_states data received. Check the running robot and DDS connectivity.', file=sys.stderr)
        elif not full_joint_count:
            print('Received /joint_states, but no message contained all four arm joints.', file=sys.stderr)
        else:
            print('Messages with arm joints were outside the one-second timestamp window.', file=sys.stderr)
        return 1

    per_joint = list(zip(*joint_samples))
    angles = [statistics.median(values) for values in per_joint]
    j2, j3, j4 = angles[1:]
    radius, height = geometry.finger_end(j2, j3, j4)
    pitch = statistics.median(pitch_samples) if pitch_samples else None
    height_with_lean = height - (radius + geometry.JOINT1_X) * math.sin(pitch) if pitch is not None else None
    report = {
        'joint_names': JOINTS,
        'joint_samples': len(joint_samples),
        'joint_state_rad': [round(angle, 4) for angle in angles],
        'joint_sample_span_rad': [round(max(values) - min(values), 4) for values in per_joint],
        'controller_rad': controller,
        'model_forearm_down_deg_relative_to_base': round(math.degrees(j2 + j3), 2),
        'model_gripper_down_deg_relative_to_base': round(math.degrees(j2 + j3 + j4), 2),
        'imu_pitch_deg_nose_down': round(math.degrees(pitch), 2) if pitch is not None else None,
        'model_tip_z_mm': round(height * 1000, 1),
        'model_tip_z_with_imu_mm': round(height_with_lean * 1000, 1) if height_with_lean is not None else None,
    }
    if args.tip_height_mm is not None:
        comparison = height if height_with_lean is None else height_with_lean
        report['measured_tip_z_mm'] = args.tip_height_mm
        report['model_minus_measured_tip_mm'] = round(comparison * 1000 - args.tip_height_mm, 1)
    print(json.dumps(report, indent=2))
    return 0


if __name__ == '__main__':
    sys.exit(main())
