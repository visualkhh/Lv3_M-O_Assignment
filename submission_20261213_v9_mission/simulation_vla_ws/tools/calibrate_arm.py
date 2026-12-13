#!/usr/bin/env python3
"""Interactive, local arm calibration using only a ruler (no angle reading).

PC (with the robot's ROS environment already sourced):
    python3 tools/calibrate_arm.py
Continue from saved measurements (does not repeat completed probes):
    python3 tools/calibrate_arm.py --resume /path/to/arm-calibration-session.json
Offline numerical demonstration, without importing ROS or moving anything:
    python3 tools/calibrate_arm.py --demo

Two ruler values per pose, both in mm, same finger opening and payload:
  height : floor to the LOWEST point of the fingertips;
  reach  : along the floor, from the front edge of the base plate to the point
           straight below the FRONTMOST fingertip (stand a book against it).
The wrist angle is NOT measured; it follows the encoders (load error removed
by the closing loop). This fits a local encoder-to-ruler model, not joint
zeros. It deliberately does not modify arm_pose.py, the URDF or the student.
"""

import argparse
from collections import deque
from copy import deepcopy
from datetime import datetime
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time

import numpy as np
from scipy.optimize import least_squares

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'sim'))
import floor_grasp as geometry  # noqa: E402

JOINTS = ('joint1', 'joint2', 'joint3', 'joint4')
# Nominal high poses, varied in height, reach and pitch. NOT physical targets.
PROBES = ((.290, .260, .25), (.300, .240, .25), (.290, .230, .35),
          (.300, .270, .15), (.290, .280, .15))
SCHEMA = 'project3-arm-local-calibration-v2'
LEGACY_SCHEMA = 'project3-arm-local-calibration-v1'
# Front edge of the base box in base_footprint (URDF: box 0.266 m centred at
# x=-0.064), i.e. 0.149 m ahead of the joint1 axis. A different real reference
# edge only adds a constant, which the reach bias absorbs.
FRONT_X = -.064 + .266 / 2
VALIDATION = (220., 145., 12.)   # height mm, reach mm, wrist pitch deg (encoder)
LOW_CHECK = (150., 145., 30.)    # lowest check pose; <= 25 deg hits the joint3 limit there
RECENT = 3   # latest readings that set the intercept (see Calibration.fit)
CORRECT_MM = 3.   # offer a correction move only above this height error (servo deadband)
MIN_PATH_MM = 100.   # lowest fingertip height on any checked path, after a 30 mm sag margin
WRIST_UP = -.42   # 'w': joint4 change from the 220 mm pose (pitch about -12 deg), under the 0.45 rad move limit


def nominal(q, lean=0.):
    """[finger height above floor, reach from the base front edge] in mm.

    Lean is the IMU nose-down pitch, rotating about the wheel axle (approximate
    pivot; the empirical bias absorbs the rest).
    """
    radius, height = geometry.finger_end(*q[1:])
    x, s = radius + geometry.JOINT1_X, math.sin(lean)
    return np.array([(height - x * s) * 1000, (x + height * s - FRONT_X) * 1000])


def pitch_deg(q, lean=0.):
    return math.degrees(sum(q[1:4]) + lean)


def tip_ik(radius, height, pitch):
    return geometry.ik(radius - .021 * math.cos(pitch),
                       height + .021 * math.sin(pitch) - geometry.SHOULDER_Z, pitch)


def features(height_mm, reach_mm):
    return np.array([1., (height_mm - 250.) / 100., (reach_mm - 145.) / 20.])


class Calibration:
    """Ridge fit of [height, reach] ruler residuals against encoder FK.

    With insufficient pose diversity only a constant bias is fitted. The default
    basis is ENCODER FK: on the real arm (2026-12-04, 13 samples) measured
    height minus encoder FK was -35.7 +- 1.5 mm, while minus command FK it was
    -57.8 +- 7.1 mm because the load error (command - encoder) changes from
    pose to pose and run to run. The load error is removed separately by
    closing the loop on the encoder after each move.
    """

    def __init__(self, samples=None, basis='encoder_geometry', use_reach=False):
        # Reach readings by hand were not repeatable (2026-12-04: 7 mm apart at
        # nearly the same pose), so by default reach stays at the URDF value
        # and any typed reach is only stored, never fitted.
        self.samples = list(samples or [])
        self.basis = basis
        self.use_reach = use_reach
        self.coef = np.zeros((2, 3))
        self.affine = [False, False]
        self.recent_offset = [0., 0.]
        self.fit()

    def rows(self, axis):
        if axis == 1 and not self.use_reach:
            return []
        # Wrist-up probes test which joint is off; the centreline-based fit
        # here assumes the usual wrist angle, so they stay out of it.
        return [s for s in self.samples if s['measured'][axis] is not None and s.get('probe') != 'wrist_up']

    def fit(self):
        for axis in range(2):
            rows = self.rows(axis)
            self.coef[axis] = 0.
            if not rows:
                continue
            x = np.array([features(*s[self.basis]) for s in rows])
            y = np.array([s['measured'][axis] - s[self.basis][axis] for s in rows])
            # Slopes are enabled only with several distinct excitation poses.
            self.affine[axis] = (len(rows) >= 4 and np.linalg.matrix_rank(x) == 3
                                 and np.ptp(x[:, 1]) >= .3 and np.ptp(x[:, 2]) >= .3)
            if self.affine[axis]:
                penalty = np.diag([0., .15, .15])
                self.coef[axis] = np.linalg.solve(x.T @ x + penalty, x.T @ y)
            else:
                self.coef[axis, 0] = np.median(y)
            # The offset drifted ~3 mm between sessions (17:30 -35.7 mm, 18:30
            # -38.9 mm) while repeat readings agree to ~1 mm. Keep the slopes
            # from all poses, but shift the intercept to the latest readings.
            self.recent_offset[axis] = 0.
            if len(rows) >= 8:
                recent = y[-RECENT:] - x[-RECENT:] @ self.coef[axis]
                self.recent_offset[axis] = float(np.median(recent))
                self.coef[axis, 0] += self.recent_offset[axis]

    def predict(self, value):
        value = np.asarray(value, dtype=float)
        return value + self.coef @ features(*value)

    def corrected(self, height_mm, reach_mm, pitch, lean):
        """Encoder joint angles putting the fingers at the ruler height/reach.

        pitch (deg below horizontal, floor frame) is NOT calibrated.
        Without any reach measurement the reach bias is zero (URDF only).
        """
        if not self.rows(0):
            raise ValueError('먼저 현재 자세나 탐색 자세의 높이를 한 번 실측해 주세요.')
        if not (150 <= height_mm <= 290 and 100 <= reach_mm <= 200 and -5 <= pitch <= 45):
            raise ValueError('이 도구는 높이 150~290 mm, 앞쪽 거리 100~200 mm, 손목 -5~45도의 높은 자세만 검사합니다.')
        desired = np.array([height_mm, reach_mm])
        low, high = [140., 60.], [340., 260.]
        solution = least_squares(lambda x: (self.predict(x) - desired) / 3.,
                                 np.clip(desired - self.coef[:, 0], low, high), bounds=(low, high))
        candidate = solution.x
        if np.max(np.abs(self.predict(candidate) - desired)) > 3:
            raise ValueError('보정식으로 요청한 높이·앞쪽 거리에 도달할 수 없습니다.')
        if np.any(np.abs(candidate - desired) > [70., 50.]):
            raise ValueError('보정량이 높이 70 mm 또는 앞쪽 거리 50 mm를 넘습니다. 조립·측정을 다시 확인해 주세요.')
        # Do not carry a local model arbitrarily far beyond the measured region.
        for axis, margin in ((0, 60.), (1, 40.)):
            seen = [s[self.basis][axis] for s in (self.rows(axis) or self.samples)]
            if not min(seen) - margin <= candidate[axis] <= max(seen) + margin:
                raise ValueError('측정한 범위에서 너무 멉니다. 가까운 탐색 자세를 먼저 실측해 주세요.')
        # Invert nominal(): floor-frame (height, reach) -> base-frame (x, z).
        s = math.sin(lean)
        a, b = candidate[1] / 1000 + FRONT_X, candidate[0] / 1000
        x, z = (a - s * b) / (1 + s * s), (b + s * a) / (1 + s * s)
        radius = x - geometry.JOINT1_X
        if not .26 <= radius <= .33:
            raise ValueError('보정한 손끝 위치가 검사 범위(관절1 축에서 260~330 mm) 밖입니다.')
        q = tip_ik(radius, z, math.radians(pitch) - lean)
        if q is None or not geometry.within_limits(q, margin=.015):
            raise ValueError('보정한 자세가 관절 한계 밖입니다. 높이·앞쪽 거리·각도를 조금 바꿔 주세요.')
        return np.asarray(q)

    def summary(self):
        return {'formula': 'ruler = basis + coefficients @ [1, (height_mm-250)/100, (reach_mm-145)/20]',
                'basis': self.basis,
                'height_coefficients_mm': self.coef[0].tolist(),
                'reach_coefficients_mm': self.coef[1].tolist(),
                'reach_reference': 'front edge of the base plate, horizontal along the floor',
                'reach_measurements': len(self.rows(1)),
                'wrist_pitch': 'encoder only, not calibrated',
                'recent_intercept_shift_mm': self.recent_offset,
                'fit_mode': ['local_affine' if a else ('constant_bias' if self.rows(i) else 'none')
                             for i, a in enumerate(self.affine)],
                'sample_count': len(self.samples),
                'production_calibration_approved': False}


def check_high_path(trajectory, start, target, model, lean):
    """Reject surprising planner excursions and low/invalid calibration paths."""
    if len(trajectory.joint_names) != 4 or set(trajectory.joint_names) != set(JOINTS):
        raise RuntimeError('계획의 관절 이름이 예상과 다릅니다.')
    order = [trajectory.joint_names.index(j) for j in JOINTS]
    points = trajectory.points
    if len(points) < 2:
        raise RuntimeError('유효한 경로가 없습니다.')
    qs = np.array([[p.positions[i] for i in order] for p in points])
    ts = np.array([p.time_from_start.sec + p.time_from_start.nanosec / 1e9 for p in points])
    if not np.isfinite(qs).all() or not np.isfinite(ts).all() or np.any(np.diff(ts) <= 0):
        raise RuntimeError('경로에 잘못된 값 또는 시간이 있습니다.')
    if np.max(np.abs(qs[0] - start)) > .015 or np.max(np.abs(qs[-1] - target)) > .012:
        raise RuntimeError('계획 시작 또는 끝이 실제 상태·목표와 다릅니다.')
    if np.max(np.abs(np.asarray(target) - start)) > .45:
        raise RuntimeError('한 번에 움직일 관절 각도가 큽니다. 현재 자세에서 가까운 높은 자세만 사용해 주세요.')
    low, high = np.minimum(start, target) - .06, np.maximum(start, target) + .06
    # Check dense interpolation as well as waypoints. MoveIt does collision
    # checking; this independent check only enforces our high-pose envelope.
    for a, b in zip(qs[:-1], qs[1:]):
        for q in np.linspace(a, b, max(2, int(np.max(np.abs(b - a)) / .005) + 2)):
            value = nominal(q, lean)
            if (not geometry.within_limits(q) or np.any(q < low) or np.any(q > high)
                    or abs(q[0]) > .08
                    # Calibrated fingertip height (encoder FK - ~37 mm). Path
                    # points may be commands, and the encoder sits up to ~30 mm
                    # lower under load: keep >= MIN_PATH_MM even then. Allows
                    # the 150 mm check pose (2026-12-04) with 100 mm floor gap.
                    or model.predict(value)[0] - 30 < MIN_PATH_MM):
                raise RuntimeError('경로가 높은 자세의 보정 검사 범위를 벗어납니다. 실행하지 않습니다.')
    # Even if the planner ignores the requested speed scaling, do not execute
    # segments averaging more than 0.12 rad/s.
    if np.max(np.abs(np.diff(qs, axis=0)) / np.diff(ts)[:, None]) > .12:
        raise RuntimeError('계획 속도가 보정 검사 제한 0.12 rad/s를 넘습니다.')
    return float(ts[-1])


def preserve_support_reference(physical_trajectory, actual_start, held_reference):
    """Convert a planned physical path into a continuous position reference.

    A loaded servo holds with command != encoder. Sending encoder position at
    t=0 removes that support error immediately. Plan from the REAL state to an
    estimated physical goal (command goal + current load error), then shift all
    reference points by the same offset. Do not change derivatives or speed.
    This assumes a locally constant load error; it is not a firmware/PID fix.
    """
    trajectory = deepcopy(physical_trajectory)
    order = [trajectory.joint_names.index(j) for j in JOINTS]
    offset = np.asarray(held_reference) - actual_start
    if not np.isfinite(offset).all() or np.max(np.abs(offset)) > .065:
        raise RuntimeError('기존 지지 명령과 실제 각도의 차이가 커서 연속 경로를 만들 수 없습니다.')
    first = np.array([trajectory.points[0].positions[i] for i in order])
    if np.max(np.abs(first - actual_start)) > .004:
        raise RuntimeError('계획 시작점이 실제 각도와 달라 시작 명령을 연결할 수 없습니다.')
    for point in trajectory.points:
        for i, index in enumerate(order):
            point.positions[index] += float(offset[i])
    # Remove planner numerical error at the first point, to keep the held
    # reference EXACTLY continuous. The resulting path is checked again below.
    for i, index in enumerate(order):
        trajectory.points[0].positions[index] = float(held_reference[i])
    return trajectory


def parse_measurement(raw):
    """Accept '215', '215 ?', '215 160' or '높이 215 mm, 앞 160 mm' -> (height, reach or None)."""
    if re.search(r'cm|센티', raw, re.IGNORECASE):
        raise ValueError('mm로 입력해 주세요.')
    numbers = re.findall(r'[-+]?(?:\d+(?:\.\d*)?|\.\d+)', raw)
    if len(numbers) not in (1, 2) or ('?' in raw and len(numbers) == 2):
        raise ValueError('높이(mm) 하나 또는 높이·앞쪽 거리(mm) 두 숫자를 입력해 주세요.')
    height = float(numbers[0])
    reach = float(numbers[1]) if len(numbers) == 2 else None
    if not math.isfinite(height) or not 0 < height < 500 or (reach is not None and (
            not math.isfinite(reach) or not 0 < reach < 400)):
        raise ValueError('높이는 0~500 mm, 앞쪽 거리는 0~400 mm 범위로 입력해 주세요.')
    return height, reach


class Robot:
    def __init__(self, logdir):
        # Lazy imports keep --demo and numerical tests completely outside ROS.
        import rclpy
        from rclpy.action import ActionClient
        from rclpy.qos import qos_profile_sensor_data
        from rclpy.signals import SignalHandlerOptions
        from control_msgs.action import FollowJointTrajectory
        from control_msgs.msg import JointTrajectoryControllerState
        from moveit_msgs.srv import GetMotionPlan, GetStateValidity
        from sensor_msgs.msg import Imu, JointState

        self.ros = rclpy
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        self.node = rclpy.create_node('project3_interactive_arm_calibration')
        self.joints = self.controller = self.imu = None
        self.goal = self.pending_goal = None
        self.process = self.log = None
        self.history = deque(maxlen=100)
        self.trace = None
        self.logdir = logdir
        self.action_type = FollowJointTrajectory
        self.plan_type, self.validity_type = GetMotionPlan, GetStateValidity
        self.client = ActionClient(self.node, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
        self.planner = self.node.create_client(GetMotionPlan, '/plan_kinematic_path')
        self.validity = self.node.create_client(GetStateValidity, '/check_state_validity')
        self.node.create_subscription(JointState, '/joint_states', self.on_joints, qos_profile_sensor_data)
        self.node.create_subscription(JointTrajectoryControllerState, '/arm_controller/controller_state',
                                      self.on_controller, qos_profile_sensor_data)
        self.node.create_subscription(Imu, '/imu', self.on_imu, qos_profile_sensor_data)

    def fresh(self, msg):
        stamp = msg.header.stamp
        return abs(self.node.get_clock().now().nanoseconds / 1e9 - stamp.sec - stamp.nanosec / 1e9) < .8

    @staticmethod
    def ordered(names, positions):
        values = dict(zip(names, positions))
        if all(j in values and math.isfinite(values[j]) for j in JOINTS):
            return np.array([values[j] for j in JOINTS])
        return None

    def on_joints(self, msg):
        q = self.ordered(msg.name, msg.position)
        if q is not None and self.fresh(msg):
            self.joints = (time.monotonic(), q, msg)

    def on_controller(self, msg):
        ref = self.ordered(msg.joint_names, msg.reference.positions)
        actual = self.ordered(msg.joint_names, msg.feedback.positions)
        if ref is not None and actual is not None and self.fresh(msg):
            self.controller = (time.monotonic(), ref, actual)
            record = {'stamp': msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9,
                      'reference': ref.tolist(), 'feedback': actual.tolist()}
            self.history.append(record)
            if self.trace is not None:
                self.trace['controller_samples'].append(record)

    def on_imu(self, msg):
        q = msg.orientation
        if (self.fresh(msg) and msg.orientation_covariance[0] != -1
                and all(math.isfinite(v) for v in (q.x, q.y, q.z, q.w))
                and abs(sum(v*v for v in (q.x, q.y, q.z, q.w)) - 1) < .05):
            self.imu = (time.monotonic(), math.asin(max(-1., min(1., 2*(q.w*q.y - q.z*q.x)))))

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.ros.spin_once(self.node, timeout_sec=min(.05, end - time.monotonic()))

    def wait(self, future, seconds):
        end = time.monotonic() + seconds
        while not future.done() and time.monotonic() < end:
            self.ros.spin_once(self.node, timeout_sec=.05)
        if not future.done():
            raise RuntimeError('ROS 응답 시간이 초과되었습니다.')
        return future.result()

    def source_check(self):
        for topic in ('/joint_states', '/arm_controller/controller_state'):
            if len(self.node.get_publishers_info_by_topic(topic)) != 1:
                raise RuntimeError(f'{topic} 발행기가 정확히 하나여야 합니다. ROS 도메인·중복 실행을 확인해 주세요.')
        servers = sum('/arm_controller/follow_joint_trajectory' in
                      [name for name, _ in self.node.get_action_server_names_and_types_by_node(n, ns)]
                      for n, ns in self.node.get_node_names_and_namespaces())
        if servers != 1:
            raise RuntimeError('팔 동작 서버가 정확히 하나여야 합니다. 중복 실행을 확인해 주세요.')

    def snapshot(self, seconds=1.):
        self.spin(seconds)
        self.source_check()
        if any(v is None or time.monotonic() - v[0] > .8
               for v in (self.joints, self.controller, self.imu)):
            raise RuntimeError('신선한 joint_states·controller_state·IMU가 모두 필요합니다. 시간 동기화·도메인을 확인해 주세요.')
        q, ref, feedback = self.joints[1], self.controller[1], self.controller[2]
        if np.max(np.abs(q - feedback)) > .02:
            raise RuntimeError('joint_states와 제어기 피드백이 다릅니다.')
        if np.max(np.abs(q - ref)) > .065:
            raise RuntimeError('현재 관절이 제어 목표에서 많이 벗어났습니다. 실측·이동을 중단합니다.')
        first = q.copy()
        self.spin(.3)
        if np.max(np.abs(self.joints[1] - first)) > .008:
            raise RuntimeError('팔이 움직이고 있습니다. 정지한 상태에서 시작해 주세요.')
        q = self.joints[1].copy()
        if any(time.monotonic() - v[0] > .8 for v in (self.joints, self.controller, self.imu)):
            raise RuntimeError('정지 확인 중 상태 수신이 끊겼습니다.')
        if abs(q[0]) > .08 or not geometry.within_limits(q):
            raise RuntimeError('현재 자세가 전방 보정 검사 범위 또는 관절 한계 밖입니다.')
        return {'q': q, 'command': self.controller[1].copy(), 'lean': self.imu[1]}

    def ensure_planner(self):
        if not self.client.wait_for_server(timeout_sec=8.):
            raise RuntimeError('팔 action 서버가 없습니다. Pi의 실물 launch를 먼저 실행해 주세요.')
        if not self.planner.wait_for_service(timeout_sec=2.):
            print('MoveIt을 실행합니다. 하드웨어 launch는 건드리지 않습니다.', flush=True)
            self.logdir.mkdir(parents=True, exist_ok=True)
            self.log = (self.logdir / 'moveit.log').open('w')
            self.process = subprocess.Popen(['ros2', 'launch', 'turtlebot3_manipulation_moveit_config',
                'move_group.launch.py', 'project3_cameras:=true', 'rviz:=false'],
                stdout=self.log, stderr=subprocess.STDOUT, start_new_session=True)
        if not self.planner.wait_for_service(timeout_sec=40.) or not self.validity.wait_for_service(timeout_sec=5.):
            raise RuntimeError(f'MoveIt 준비 실패. 로그: {self.logdir / "moveit.log"}')

    def move(self, target, model, expected):
        from builtin_interfaces.msg import Duration
        from control_msgs.msg import JointTolerance
        from moveit_msgs.msg import Constraints, JointConstraint

        self.ensure_planner()
        start = self.snapshot()
        if np.max(np.abs(start['q'] - expected['q'])) > .015 or abs(start['lean'] - expected['lean']) > .015:
            raise RuntimeError('미리보기 이후 자세·차체 기울기가 바뀌었습니다. 다시 시작해 주세요.')
        support_offset = start['command'] - start['q']
        physical_target = target - support_offset
        if not geometry.within_limits(physical_target, margin=.005):
            raise RuntimeError('현재 부하 오차를 반영한 실제 목표가 관절 한계에 가깝습니다. 이동하지 않습니다.')
        request = self.plan_type.Request()
        plan = request.motion_plan_request
        plan.group_name = 'arm'
        plan.start_state.is_diff = True
        # Preserve gripper and other joints; collision geometry depends on them.
        plan.start_state.joint_state = deepcopy(self.joints[2])
        plan.allowed_planning_time = 5.
        plan.num_planning_attempts = 2
        plan.max_velocity_scaling_factor = .015
        plan.max_acceleration_scaling_factor = .025
        plan.goal_constraints = [Constraints(joint_constraints=[JointConstraint(joint_name=j,
            position=float(v), tolerance_above=.003, tolerance_below=.003, weight=1.)
            for j, v in zip(JOINTS, physical_target)])]
        validity = self.validity_type.Request(robot_state=deepcopy(plan.start_state), group_name='arm')
        if not self.wait(self.validity.call_async(validity), 8.).valid:
            raise RuntimeError('MoveIt이 현재 자세를 충돌·한계 위반으로 판단했습니다. 이동하지 않습니다.')
        result = self.wait(self.planner.call_async(request), 17.).motion_plan_response
        if result.error_code.val != 1:
            raise RuntimeError(f'충돌 없는 경로를 찾지 못했습니다. MoveIt 코드 {result.error_code.val}')
        physical_trajectory = result.trajectory.joint_trajectory
        check_high_path(physical_trajectory, start['q'], physical_target, model, start['lean'])
        trajectory = preserve_support_reference(physical_trajectory, start['q'], start['command'])
        duration = check_high_path(trajectory, start['command'], target, model, start['lean'])
        # Check the changed reference path too, without replacing the real
        # planning start state. Interpolate densely in joint space for this
        # additional model collision check, preserving gripper state.
        order = [trajectory.joint_names.index(j) for j in JOINTS]
        for left, right in zip(trajectory.points[:-1], trajectory.points[1:]):
            a = np.array([left.positions[i] for i in order])
            b = np.array([right.positions[i] for i in order])
            for q in np.linspace(a, b, max(2, int(np.max(np.abs(b-a))/.01) + 2)):
                state = deepcopy(plan.start_state)
                for j, v in zip(JOINTS, q):
                    state.joint_state.position[state.joint_state.name.index(j)] = float(v)
                req = self.validity_type.Request(robot_state=state, group_name='arm')
                if not self.wait(self.validity.call_async(req), 5.).valid:
                    raise RuntimeError('연속된 지지 명령 경로가 모델 충돌 검사에 실패했습니다. 이동하지 않습니다.')
        current = self.snapshot()
        if (np.max(np.abs(current['q'] - start['q'])) > .015
                or np.max(np.abs(current['command'] - start['command'])) > .003
                or abs(current['lean'] - start['lean']) > .015):
            raise RuntimeError('계획 중 실제 자세 또는 지지 명령이 바뀌었습니다. 실행하지 않습니다.')
        first_command = np.array([trajectory.points[0].positions[i] for i in order])
        if np.max(np.abs(first_command - current['command'])) > .003:
            raise RuntimeError('시작 명령이 현재 지지 명령과 연속되지 않습니다. 실행하지 않습니다.')
        print('출발 시 기존 지지 명령 유지. 부하 오차(도):',
              ' '.join(f'{math.degrees(float(v)):+.2f}' for v in -support_offset))
        self.trace = {'started': datetime.now().astimezone().isoformat(),
                      'actual_start': start['q'].tolist(), 'held_reference': start['command'].tolist(),
                      'support_offset': support_offset.tolist(), 'requested_command_goal': list(map(float, target)),
                      'controller_samples': list(self.history),
                      'command_trajectory': [{'seconds': p.time_from_start.sec + p.time_from_start.nanosec/1e9,
                                              'positions': [p.positions[i] for i in order]} for p in trajectory.points]}
        goal = self.action_type.Goal(trajectory=trajectory,
            path_tolerance=[JointTolerance(name=j, position=.08) for j in JOINTS],
            goal_tolerance=[JointTolerance(name=j, position=.06) for j in JOINTS],
            goal_time_tolerance=Duration(sec=2))
        self.pending_goal = self.client.send_goal_async(goal)
        self.goal = self.wait(self.pending_goal, 5.)
        self.pending_goal = None
        if not self.goal.accepted:
            self.goal = None
            raise RuntimeError('제어기가 목표를 거절했습니다.')
        print(f'이동 중 ({duration:.1f}초). Ctrl+C로 목표 취소. 취소는 토크 OFF가 아닙니다.', flush=True)
        future = self.goal.get_result_async()
        end = time.monotonic() + duration + 5.
        bad_since = None
        next_source_check = time.monotonic()
        try:
            while not future.done():
                self.spin(.05)
                if any(v is None or time.monotonic() - v[0] > .8 for v in (self.joints, self.controller)):
                    raise RuntimeError('이동 중 피드백이 끊겼습니다.')
                error = np.max(np.abs(self.controller[1] - self.controller[2]))
                bad_since = (bad_since or time.monotonic()) if error > .08 else None
                if bad_since is not None and time.monotonic() - bad_since > .3:
                    raise RuntimeError('관절 추종 오차가 0.08 rad를 넘었습니다.')
                if time.monotonic() >= next_source_check:
                    self.source_check()
                    next_source_check = time.monotonic() + .5
                if time.monotonic() > end:
                    raise RuntimeError('팔 이동 시간이 초과되었습니다.')
            result = future.result()
            if result.status != 4 or result.result.error_code != 0:
                raise RuntimeError(f'팔 이동 실패: {result.result.error_code} {result.result.error_string}')
            self.goal = None
        finally:
            if self.goal is not None:
                self.cancel()
            self.save_trace()
        settled = self.snapshot(1.5)
        if np.max(np.abs(settled['command'] - target)) > .012:
            raise RuntimeError('이동 후 다른 명령이 들어왔습니다. 실측을 기록하지 않습니다.')
        return settled

    def save_trace(self):
        if self.trace is not None:
            self.logdir.mkdir(parents=True, exist_ok=True)
            path = self.logdir / ('motion-' + datetime.now().strftime('%H%M%S-%f') + '.json')
            path.write_text(json.dumps(self.trace, ensure_ascii=False, indent=2, allow_nan=False) + '\n')
            self.trace = None
            print(f'시작·이동 명령과 실제 각도 기록: {path}')

    def cancel(self):
        try:
            if self.goal is None and self.pending_goal is not None:
                self.goal = self.wait(self.pending_goal, 3.)
                self.pending_goal = None
            if self.goal is not None and self.goal.accepted:
                # A goal may already have aborted/completed when cancellation
                # arrives. Its terminal result is authoritative in that race.
                self.wait(self.goal.cancel_goal_async(), 3.)
                result = self.wait(self.goal.get_result_async(), 3.)
                if result.status not in (4, 5, 6):
                    raise RuntimeError('목표 종료가 확인되지 않았습니다.')
                print('이동 목표 종료를 확인했습니다. 현재 자세의 토크는 유지됩니다.', flush=True)
            self.goal = None
        except Exception as exc:
            print(f'목표 취소 확인 실패: {exc}\n팔이 계속 힘을 주면 구동 전원을 꺼 주세요.', file=sys.stderr)

    def close(self):
        if self.goal is not None or self.pending_goal is not None:
            self.cancel()
        self.save_trace()
        if self.process is not None and self.process.poll() is None:
            os.killpg(self.process.pid, signal.SIGINT)
            try:
                self.process.wait(timeout=5.)
            except subprocess.TimeoutExpired:
                os.killpg(self.process.pid, signal.SIGTERM)
        if self.log is not None:
            self.log.close()
        self.node.destroy_node()
        self.ros.try_shutdown()


def loop_correction(model, state, goal_q):
    """(next command or None, predicted [height, reach] error mm, joint error rad).

    Encoder short of goal_q by e -> command e further. Only for height errors
    above CORRECT_MM: steps under ~1 deg do not move the servos (deadband,
    18:38 traces), while a 13 mm continuation landed within 0.3 mm (19:32).
    """
    error = np.asarray(goal_q) - state['q']
    ruler_error = (model.predict(nominal(state['q'], state['lean']))
                   - model.predict(nominal(goal_q, state['lean'])))
    if abs(ruler_error[0]) <= CORRECT_MM:
        return None, ruler_error, error
    if np.max(np.abs(error)) > .08:
        raise RuntimeError('엔코더가 목표에서 0.08 rad 넘게 벗어났습니다. 보정 이동 대신 원인을 확인해 주세요.')
    return state['command'] + error, ruler_error, error


def close_loop(robot, model, state, goal_q, rounds=2):
    for done in range(rounds + 1):
        try:
            command, ruler_error, _ = loop_correction(model, state, goal_q)
        except RuntimeError as exc:
            print(exc)
            break
        print(f'엔코더 기준 목표와의 차이: 높이 {ruler_error[0]:+.1f} mm')
        if command is None or done == rounds:
            break
        while True:
            answer = input(f'{CORRECT_MM:.0f} mm 넘게 덜 갔습니다. 보정 이동: move 실행 / s 건너뛰기 > ').strip().lower()
            if answer in ('move', 's'):
                break
            print('move 또는 s만 입력해 주세요. 높이는 다음 질문에서 입력합니다.')
        if answer != 'move':
            break
        state = robot.move(command, model, state)
    return state


def hypotheses(samples):
    """Three explanations of the ~24 mm drop, each fitted on the usual-wrist heights.

    {name: function(q, lean) -> predicted ruler height in mm}."""
    rows = [s for s in samples if s.get('probe') != 'wrist_up' and s['measured'][0] is not None]
    qs = [s['encoder_rad'] for s in rows]
    leans = [s['base_pitch_rad'] for s in rows]
    heights = [s['measured'][0] / 1000 for s in rows]
    out = {}
    drop = float(np.median([h - geometry.lowest_above_floor(q, l) for q, l, h in zip(qs, leans, heights)]))
    out['높이 일정'] = lambda q, l, c=drop: (geometry.lowest_above_floor(q, l) + c) * 1000
    for joint, name in ((1, '2번 관절 영점'), (3, '4번 관절(손목) 영점')):
        d, _ = geometry.fit_joint_offset(qs, leans, heights, joint)
        out[name] = lambda q, l, j=joint, d=d: geometry.lowest_above_floor(np.asarray(q) + np.eye(4)[j] * d, l) * 1000
    return out


def wrist_report(samples):
    """Which explanation predicts the wrist-up heights best (mean error per hypothesis)."""
    probes = [s for s in samples if s.get('probe') == 'wrist_up']
    if not probes:
        return
    for name, predict in hypotheses(samples).items():
        errors = [s['measured'][0] - predict(s['encoder_rad'], s['base_pitch_rad']) for s in probes]
        print(f'  {name}: 손목 든 자세 {len(errors)}회 평균 오차 {np.mean(errors):+.1f} mm')


def measure(model, state, prediction, verify=None, desired=None, probe=None):
    print(f'계산 예상 높이: {prediction[0]:.0f} mm')
    while True:
        raw = input('실측 높이(mm) [건너뛰기 s] > ').strip()
        if raw.lower() == 's':
            return False
        try:
            measured = list(parse_measurement(raw))
        except ValueError as exc:
            print(f'{exc} 예: 215')
            continue
        break
    if verify is not None:
        after = verify()
        if (np.max(np.abs(after['q'] - state['q'])) > .01
                or np.max(np.abs(after['command'] - state['command'])) > .005
                or abs(after['lean'] - state['lean']) > .015):
            raise RuntimeError('측정 도중 자세가 바뀌었습니다. 이 측정은 저장하지 않습니다.')
    previous_error = [None if v is None else float(v - p) for v, p in zip(measured, prediction)]
    sample = {'time': datetime.now().astimezone().isoformat(),
              'command_rad': state['command'].tolist(), 'encoder_rad': state['q'].tolist(),
              'base_pitch_rad': state['lean'], 'nominal': nominal(state['command'], state['lean']).tolist(),
              'encoder_geometry': nominal(state['q'], state['lean']).tolist(),
              'encoder_pitch_deg': pitch_deg(state['q'], state['lean']),
              'prediction_before_measurement': list(map(float, prediction)),
              'measured': measured, 'prediction_error_before_fit': previous_error,
              'requested_height_reach_mm_pitch_deg': desired}
    if probe:
        sample['probe'] = probe
    model.samples.append(sample)
    model.fit()
    print(f'갱신 전 예측과 실측의 차이: 높이 {previous_error[0]:+.1f} mm')
    print(f'보정식 갱신: {len(model.samples)}회, 높이 기본 오차 {model.coef[0, 0]:+.1f} mm, '
          f'(높이 실측 {len(model.rows(0))}회)')
    return True


def save(path, model):
    path.parent.mkdir(parents=True, exist_ok=True)
    data = {'schema': SCHEMA, 'ros_domain_id': os.environ.get('ROS_DOMAIN_ID'),
            'model': model.summary(), 'samples': model.samples,
            'external_sag_compensation_applied': False,
            'scope': 'same robot, gripper opening, payload and nearby high poses only; '
                     'not approved for floor grasp or production execution'}
    temp = path.with_suffix('.tmp')
    temp.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False) + '\n')
    temp.replace(path)


def upgrade_v1(sample):
    """v1 stored [height, hand-read angle]; the angles were not reliable.

    Keep the old values under 'legacy_v1' and recompute both geometries from
    the stored joint angles with the current [height, reach] definition.
    """
    sample = dict(sample)
    sample['legacy_v1'] = {k: sample.get(k) for k in ('nominal', 'encoder_geometry', 'measured')}
    sample['nominal'] = nominal(sample['command_rad'], sample['base_pitch_rad']).tolist()
    sample['encoder_geometry'] = nominal(sample['encoder_rad'], sample['base_pitch_rad']).tolist()
    sample['encoder_pitch_deg'] = pitch_deg(sample['encoder_rad'], sample['base_pitch_rad'])
    sample['measured'] = [sample['measured'][0], None]
    return sample


def load_session(path):
    data = json.loads(path.read_text())
    if data.get('schema') not in (SCHEMA, LEGACY_SCHEMA) or not isinstance(data.get('samples'), list) \
            or not data['samples']:
        raise ValueError('지원하는 보정 실측 파일이 아닙니다.')
    samples = []
    for sample in data['samples']:
        for key, size in (('command_rad', 4), ('encoder_rad', 4)):
            values = sample[key]
            if len(values) != size or not np.isfinite(values).all():
                raise ValueError(f'실측 파일의 {key} 값이 잘못되었습니다.')
        if not math.isfinite(sample['base_pitch_rad']):
            raise ValueError('실측 파일의 차체 기울기 값이 잘못되었습니다.')
        if data['schema'] == LEGACY_SCHEMA:
            sample = upgrade_v1(sample)
        height, reach = sample['measured']
        if (not math.isfinite(height) or not 0 < height < 500 or
                (reach is not None and (not math.isfinite(reach) or not 0 < reach < 400))):
            raise ValueError('실측 파일의 높이·앞쪽 거리 값이 잘못되었습니다.')
        samples.append(sample)
    if str(data.get('ros_domain_id')) != os.environ.get('ROS_DOMAIN_ID'):
        raise ValueError('저장된 실측과 현재 ROS_DOMAIN_ID가 다릅니다.')
    model = Calibration(samples)
    # Files have no progress index. Match the actual recorded command to each
    # nominal probe, allowing the planner's joint tolerance.
    probe = 0
    for pose in PROBES:
        if not any(np.max(np.abs(np.array(s['command_rad']) - tip_ik(*pose))) < .02
                   for s in model.samples):
            break
        probe += 1
    return model, probe


def demo():
    model = Calibration()
    print('오프라인 모의 실측: 높이 약 38 mm 낮음, 손끝이 차체 앞면에서 12 mm 더 앞.')
    for radius, height, pitch in PROBES:
        q = tip_ik(radius, height, pitch)
        value = nominal(q)
        predicted = model.predict(value)
        actual = value + np.array([-38. - .08*(value[0] - 250.), 12.])
        model.samples.append({'nominal': value.tolist(), 'encoder_geometry': value.tolist(),
                              'measured': actual.tolist()})
        model.fit()
        print(f'계산 {value[0]:.0f}/{value[1]:.0f} mm → 갱신 전 예상 {predicted[0]:.1f}/{predicted[1]:.1f} mm'
              f' → 모의 실측 {actual[0]:.1f}/{actual[1]:.1f} mm (높이/앞쪽)')
    height, reach, pitch = VALIDATION
    q = model.corrected(height, reach, pitch, 0.)
    value = nominal(q)
    print(f'다음 실제 목표 {height:.0f}/{reach:.0f} mm → 엔코더 계산 {value[0]:.1f}/{value[1]:.1f} mm'
          f' → 보정 후 예상 {model.predict(value)[0]:.1f}/{model.predict(value)[1]:.1f} mm')
    print('모의 계산만 완료했습니다. ROS 연결·실물 이동·보정 파일 저장은 하지 않았습니다.')


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--demo', action='store_true', help='No ROS or actuation: synthetic numerical demonstration')
    parser.add_argument('--resume', type=Path, help='Continue using measured samples from a previous session')
    parser.add_argument('--output', type=Path, default=Path.home() / 'waffle_mpx/learning_runs' /
                        ('arm-calibration-' + datetime.now().strftime('%Y%m%d-%H%M%S') + '.json'))
    args = parser.parse_args()
    if args.demo:
        demo()
        return 0
    if not os.environ.get('ROS_DOMAIN_ID'):
        parser.error('실물 로봇과 같은 ROS_DOMAIN_ID를 먼저 설정해 주세요. 현재 사용값은 51입니다.')
    robot = None
    model = Calibration()
    probe = 0
    if args.resume:
        try:
            model, probe = load_session(args.resume)
        except (OSError, ValueError, KeyError, TypeError) as exc:
            parser.error(f'보정 기록을 읽지 못했습니다: {exc}')
    try:
        robot = Robot(args.output.with_suffix(''))
        print(f'ROS_DOMAIN_ID={os.environ["ROS_DOMAIN_ID"]} | 저장: {args.output}')
        print('팔에 물품을 들지 말고, 손가락 벌림과 차체 위치를 유지해 주세요. 다른 팔 명령 도구는 종료해 주세요.')
        print('높이: 바닥에서 손끝의 가장 낮은 점까지.')
        print('앞쪽 거리와 각도는 재지 않습니다. 둘 다 설계값·관절 각도 기준입니다.')
        print('실제 형상과 모델이 다르므로 높은 자세에서만 검사합니다. 접힘·바닥 집기는 실행하지 않습니다.')
        state = robot.snapshot(5.)
        value = nominal(state['q'], state['lean'])
        if args.resume:
            print(f'기존 실측 {len(model.samples)}회, 탐색 {probe}/5자세를 불러왔습니다. 조립·하중·손가락 벌림이 같을 때 사용하세요.')
            print('이전 기록의 각도·앞쪽 거리 값은 보관만 하고 보정에 쓰지 않습니다.')
            print('Enter로 다음 검증을 진행합니다. 현재 자세를 다시 측정하려면 m을 입력하세요.')
        else:
            print('현재 자세를 먼저 실측해 주세요.')
            if measure(model, state, model.predict(value), robot.snapshot):
                save(args.output, model)
        while True:
            print('\nEnter: 220 mm 검증 | w: 220 mm에서 손목만 들기 | l: 150 mm 확인 | t 높이 앞쪽 [각도] | m: 현재 실측 | q: 종료')
            raw = input('선택 > ').strip().lower()
            if raw == 'q':
                break
            state = robot.snapshot()
            if raw == 'm':
                if measure(model, state, model.predict(nominal(state['q'], state['lean'])), robot.snapshot):
                    save(args.output, model)
                continue
            desired = None
            try:
                if raw.startswith('t '):
                    fields = list(map(float, raw.split()[1:]))
                    if len(fields) not in (2, 3) or not np.isfinite(fields).all():
                        raise ValueError('예: t 220 145 또는 t 220 145 20')
                    desired = fields + [VALIDATION[2]] * (3 - len(fields))
                elif raw == 'w':
                    desired = list(VALIDATION)
                elif raw == 'l':
                    desired = list(LOW_CHECK)
                    print(f'낮은 자세 확인: 실제 높이 {desired[0]:.0f} mm (손목 {desired[2]:.0f}도). '
                          '보정식은 181 mm 이상에서만 실측됐으니 이번 실측으로 아래쪽 차이를 확인합니다.')
                elif not raw:
                    if probe >= len(PROBES):
                        desired = list(VALIDATION)
                        print(f'탐색 5자세 완료. 실제 높이 {desired[0]:.0f} mm, 앞쪽 거리 {desired[1]:.0f} mm를 검증합니다.')
                    else:
                        target = tip_ik(*PROBES[probe])
                else:
                    print('Enter, l, w, t 높이 앞쪽 [각도], m, q 중 하나를 입력해 주세요.')
                    continue
                if desired:
                    target = model.corrected(*desired, state['lean'])
                if raw == 'w':
                    target = target + [0., 0., 0., WRIST_UP]
                    if not geometry.within_limits(target, margin=.015):
                        raise ValueError('손목을 든 자세가 관절 한계 밖입니다.')
            except ValueError as exc:
                print(exc)
                continue
            goal_q = None
            if raw == 'w':
                print('손목만 위로 든 자세입니다. 손가락의 가장 낮은 점(손끝이 위를 향하므로 손가락 뿌리 쪽 아래 모서리)을 재 주세요.')
                for name, predict in hypotheses(model.samples).items():
                    print(f'  {name}이 원인이면 약 {predict(target, state["lean"]):.0f} mm')
            if desired:
                # corrected() returns the ENCODER angles to reach. Command
                # them plus the current load error; the loop below removes
                # what the load error changes on the way.
                goal_q = target
                target = goal_q + (state['command'] - state['q'])
                prediction = model.predict(nominal(goal_q, state['lean']))
                print(f'실제 목표: 높이 {desired[0]:.0f} mm, 앞쪽 {desired[1]:.0f} mm (손목 {desired[2]:.0f}도, 미보정)'
                      f' → 엔코더 목표 기준 예상: {prediction[0]:.1f} / {prediction[1]:.1f} mm')
            else:
                value = nominal(target, state['lean'])
                print(f'탐색 명령 기준 계산: 높이 {value[0]:.1f} mm, 앞쪽 {value[1]:.1f} mm '
                      '(실제 팔은 부하 때문에 이보다 낮습니다.)')
            print('관절 명령(rad):', ' '.join(f'{v:+.4f}' for v in target))
            if input('주변을 비운 뒤 실행하려면 move 입력, 그 외 취소 > ').strip() != 'move':
                continue
            state = robot.move(target, model, state)
            if desired is None:
                probe += 1
            else:
                # Large moves stop 10-19 mm short in the direction of travel
                # (stiction: j2 load error -0.9 deg after moving down, -3.3
                # deg after moving up), so the start-pose feed-forward misses.
                state = close_loop(robot, model, state, goal_q)
            prediction = model.predict(nominal(state['q'], state['lean']))
            if raw == 'w':
                prediction = [hypotheses(model.samples)['2번 관절 영점'](state['q'], state['lean']), prediction[1]]
                if measure(model, state, prediction, robot.snapshot, None, probe='wrist_up'):
                    save(args.output, model)
                    print('원인별 예측과 실측 비교 (0에 가까운 쪽이 맞는 설명):')
                    wrist_report(model.samples)
                continue
            if measure(model, state, prediction, robot.snapshot, desired):
                save(args.output, model)
                if desired:
                    sample = model.samples[-1]
                    print(f'요청 대비 실측 오차: 높이 {sample["measured"][0] - desired[0]:+.1f} mm', end='')
                    if sample['measured'][1] is not None:
                        print(f', 앞쪽 {sample["measured"][1] - desired[1]:+.1f} mm', end='')
                    print()
            print('갱신한 자세 자체의 일치는 검증이 아닙니다. 새 자세의 갱신 전 예측 오차를 확인해 주세요.')
    except (KeyboardInterrupt, EOFError):
        print('\n종료합니다. 자동으로 다른 자세에 보내지 않습니다.')
    except Exception as exc:
        print(f'중단: {exc}', file=sys.stderr)
        return 1
    finally:
        try:
            if robot is not None:
                robot.close()
        finally:
            if model.samples:
                save(args.output, model)
                print(f'실측과 보정식을 저장했습니다: {args.output}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
