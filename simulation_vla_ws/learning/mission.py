#!/usr/bin/env python3
"""Project 3 full mission on the real robot: start -> (zone -> grasp -> bin -> release -> check) x 3.

Who does what
  [Nav2]  start/zone/bin moves on the saved map (AMCL), arm stowed. Goals come from tools/arena_p3.yaml through the
          drawing -> map transform saved by `calibrate`.
  [code]  precise_dock.py: wrist depth -> item kind/pose -> base to the grasp pose (as before).
  [VLA]   ros_student.py: student v8 grasps from the docked pose, v9/v11 drive the last 20 cm and grasp, v12 drives
          the last 5 cm to a lying item and 20 cm to an upright one.
  [code]  bin: AprilTag on the bin (wrist D435) -> straight-in approach -> release -> new look into the bin
          (depth inside the bin + gripper open) = completion check, saved as images.

  # once per map, robot on the start mark, Nav2 running, rough "2D Pose Estimate" in RViz
  python3 learning/mission.py calibrate --map ~/waffle_mpx/maps/project3_arena.yaml
  python3 learning/mission.py plan            # no robot: draws the goals on the map (learning_runs/mission-plan.png)
  python3 learning/mission.py run             # asks Enter before each zone; --auto runs through
  python3 learning/mission.py run --student v9 --zones zone1   # one zone, VLA v9

tools/real_mission.sh sets the ROS environment (domain 51, peer file) and runs this.
"""
import argparse
from datetime import datetime
import io
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time
import warnings

import numpy as np

from pc_chime import ask   # chime on the PC, then input()

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent/'sim'), str(HERE.parent/'tools')]
import floor_grasp as F                 # noqa: E402
import mission_geometry as G            # noqa: E402
import real_arm                         # noqa: E402

RUNS = real_arm.RUNS
FRAME_FILE = RUNS/'arena-frame.json'
BASE_MAP = Path.home()/'waffle_mpx/maps/project3_arena.yaml'          # SLAM map, 12-03 (walls only)
BINS_MAP = Path.home()/'waffle_mpx/maps/project3_arena_bins.yaml'     # + the three bins, drawn by calibrate / add-bins
KEEPOUT = RUNS/'keepout.yaml'      # Nav2 keepout mask of the zones whose item is still on the floor (run rewrites it;
                                   # filtered_navigation.launch.py profile:=mission starts with all zones)
VENV_PY = Path.home()/'IsaacLab-course/.venv/bin/python'
CKPT = {'v8': RUNS/'p3-student-v8.pt', 'v9': RUNS/'p3-student-v9.pt', 'v11': RUNS/'p3-student-v11.pt',
        'v12': RUNS/'p3-student-v12.pt'}
# v11 hands over like v9 (trained from 10-25 cm short of the docking pose) and also reads the aligned depth and the
# front Pi camera: tools/pi_camera_node.py must run on the Pi
V9_SHORT = .20         # v9 hand-over: precise_dock stops 20 cm before the docking pose, on its heading (item ~35 cm
                       # ahead of the bumper; v9 learned to drive in from 10-25 cm short, lying items along their axis)
V9_FENCE = .10         # v9 base may go this far past the docking pose (stop-short + this, ros_student --max-forward):
                       # patrol 18:46 it crept 49 cm and pushed a lying can along; the 19:20 upright can grasp that
                       # worked drove 26.8 cm before it started down
V9_TURN = 20.          # deg either way (real v9 grasps that worked turned < 16 deg; the 18:46 push turned 50)
V9_NO_DESCENT = 10.    # s at the fence with the arm still up -> stop, back off, dock again
# v12 learned lying items from 3-8 cm short of the docking pose and upright ones from 10-25 cm (docs/versions/v12-plan.md
# item 4): precise_dock picks the distance from the pose the instruction names (YOLO with --detector).
V12_SHORT_LYING = .05
V12_SHORT_UPRIGHT = 0.  # upright items: hand over at the docking pose, the VLA only lowers the arm and grasps. Patrol
                         # 2026-12-11 15:03 from 10 cm short: stopped 1.5 cm short (closed in front of the can), went
                         # 2.8 cm past (knocked it over), drove 19 cm past a PET; the one PET it grasped went exactly 10.
V12_FENCE_UPRIGHT = .05  # m the base may still go forward after that hand-over (ros_student --max-forward)
CARRY_READY = np.array(F.ik(.295, .215 - F.SHOULDER_Z, .45))   # ros_student READY: the teacher carries the item here
STUDENT_READY_TIME = 2.  # s for ros_student to move to its start pose (LOOK; precise_dock leaves the arm at OBSERVE,
                         # 0.16 rad away; it took the default 4 s every attempt)
RELOOK_NAV_TIMEOUT = 45.  # s: Nav2 next to an upright item cannot turn (unmapped_cloud) and spent 2 min on recoveries
V12_TURN_LYING = 8.    # deg: precise_dock has already lined the base up with the lying item's axis. Combo 2026-12-11
                       # 12:27 (20 deg) turned 22 deg right at once and pushed the PET away behind the left finger;
                       # 12:32 (8 deg) grasped it. v11 grasped lying PETs 2/2 with 8 deg on 12-10.
START_WAIT = 30.       # s for the first TF lookup and arm answer of run / patrol. Starting the mission's ROS processes
                       # jams the Wi-Fi link for ~30 s (2026-12-11: ping 1-1.7 s from 3 s after each patrol start); the
                       # patrols at 13:13, 13:16 and 13:23 stopped on the 5 s arm answer or the 10 s TF wait.
CHECK_BACK = .10      # after the release: back off, LOOK pose sees the whole bin floor and the tag
CLEAR_BACK = .15       # then this much more before Nav2 takes over again
HOLD_A = .06           # gripper current (A) that means something is held (GripGuard keeps 0.12-0.30 A; empty 0.013 A,
                       # a carton squeezed to the closed limit 0.24 A: tools/grip_probe.py 2026-12-09)
HOLD_POS = -.0045      # without current readings: fingers stopped this far open (empty close reaches -5.5 mm;
                       # a 35 mm paper pack touches at -2.4 mm, real_arm.GRIP_COMMAND)
HOLD_OPEN_GAP = .004   # ... and at least this much closed from GRIP_OPEN (an open gripper holds nothing)
JOINTS = ('joint1', 'joint2', 'joint3', 'joint4')
GRIPPER = 'gripper_left_joint'
COLOR_TOPIC = '/camera/color/image_raw/compressed'
COLOR_INFO = '/camera/color/camera_info'
DEPTH_INFO = '/camera/aligned_depth_to_color/camera_info'


def mission_log(path, **record):
    record['time'] = datetime.now().strftime('%H:%M:%S')
    with (path/'mission.jsonl').open('a') as f:
        # numpy scalars (np.bool_ from the nav tolerance check killed the first real run right after arriving)
        f.write(json.dumps(record, ensure_ascii=False, default=lambda v: v.tolist() if hasattr(v, 'tolist') else str(v)) + '\n')


def load_frame(path=FRAME_FILE):
    if not path.exists():
        raise SystemExit(f'{path} 없음: 먼저 `mission.py calibrate` 로 도면 -> 지도 변환을 만드세요.')
    d = json.loads(path.read_text())
    return G.SE2.from_dict(d['transform']), d


# ---------------------------------------------------------------- offline: plan
def plan_goals(arena, T, order=None, student='v8'):
    zones = [z for z in arena['zones'] if order is None or z['name'] in order]
    if order:
        zones.sort(key=lambda z: order.index(z['name']))
    rows, remaining = [], list(zones)
    for z in zones:
        others = [o for o in remaining if o is not z]
        pose, gaps = G.choose_look(arena, z, others)
        rows.append(dict(kind='look', name=z['name'], drawing=pose, map=T.pose(pose), gaps=gaps))
        remaining.remove(z)
    for b in arena['bins']:
        pre, final, gap = G.choose_bin_pre(arena, b)
        rows.append(dict(kind='bin-pre', name=b['item'], drawing=pre, map=T.pose(pre),
                         gaps=dict(G.clearances(pre, arena, bins=False), lip=gap)))
        rows.append(dict(kind='bin-final', name=b['item'], drawing=final, map=T.pose(final)))
    rows.append(dict(kind='start', name='start', drawing=arena['start'], map=T.pose(arena['start']),
                     gaps=G.clearances(arena['start'], arena, list(zones))))
    for base, views in plan_survey(arena, real_arm.UrdfChain('camera_link'), arena['zones']):
        rows.append(dict(kind='survey', name=' '.join(f'tag{t}:{a}{math.degrees(q[0]):+.0f}@{uv}' for t, a, q, uv in views),
                         drawing=base, map=T.pose(base), gaps=G.clearances(base, arena, arena['zones'], bins=False)))
    return rows


def draw_plan(map_yaml, arena, T, rows, out):
    from PIL import Image, ImageDraw
    m = G.load_map(map_yaml)
    scale = 8
    img = Image.fromarray(np.where(m['occ'], 0, np.where(m['free'], 255, 205)).astype(np.uint8)).convert('RGB')
    img = img.resize((img.width*scale, img.height*scale), Image.NEAREST)
    d = ImageDraw.Draw(img)

    def px(p):
        """Drawing points (m) -> pixel coordinates of the enlarged map image."""
        xy = T.point(np.atleast_2d(p))
        fx = (xy[:, 0] - m['origin'][0])/m['res']*scale
        fy = (m['shape'][0] - (xy[:, 1] - m['origin'][1])/m['res'])*scale
        return list(zip(fx, fy))

    for a, b in arena['walls']:
        d.line(px(np.array([a, b])), fill=(0, 120, 255), width=2)
    for z in arena['zones']:
        d.polygon(px(G.rect(z['centre'], (arena['zone_size'],)*2)), outline=(0, 160, 0))
        d.text(px(z['centre'])[0], z['name'], fill=(0, 120, 0))
    for b in arena['bins']:
        d.polygon(px(G.rect(b['centre'], arena['bin_size'], b['opening'])), outline=(160, 80, 0))
    colours = {'look': (220, 0, 0), 'bin-pre': (200, 0, 200), 'bin-final': (120, 0, 120), 'start': (0, 0, 0),
               'survey': (0, 150, 150)}
    for r in rows:
        pose = r['drawing']
        d.polygon(px(G.footprint_at(pose)), outline=colours[r['kind']])
        tip = np.asarray(pose[:2]) + .15*G.unit(pose[2])
        d.line(px(np.array([pose[:2], tip])), fill=colours[r['kind']], width=2)
    img.save(out)
    return out


def cmd_plan(args):
    arena = G.load_arena(args.arena)
    if args.candidate is not None:
        m = G.load_map(args.map)
        T = G.coarse_fits(m, arena)[args.candidate][1]
        map_yaml = args.map
        print(f'지도만으로 맞춘 후보 {args.candidate}: {T} (경기장이 180도 대칭이라 실제 방향은 calibrate로 정함)')
    else:
        T, meta = load_frame(args.frame)
        map_yaml = args.map or meta['map']
    rows = plan_goals(arena, T, args.zones)
    for r in rows:
        x, y, h = r['map']
        dx, dy, dh = r['drawing']
        gaps = ', '.join(f'{k} {v*100:.0f} cm' for k, v in r.get('gaps', {}).items())
        print(f"{r['kind']:9s} {r['name']:10s} 도면 ({dx*1000:6.0f}, {dy*1000:6.0f}) mm {math.degrees(dh):+6.0f}도 -> "
              f"지도 ({x:+.3f}, {y:+.3f}) m {math.degrees(h):+6.1f}도  {gaps}")
    out = draw_plan(map_yaml, arena, T, rows, args.out)
    print(f'그림: {out}')


# ---------------------------------------------------------------- ROS side
class Robot:
    """ROS connections for calibrate and run (system python3 with the ROS environment sourced)."""

    def __init__(self, args):
        import rclpy
        from geometry_msgs.msg import PoseWithCovarianceStamped, TwistStamped
        from nav_msgs.msg import Odometry
        from rclpy.action import ActionClient
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CameraInfo, CompressedImage, JointState
        from tf2_ros import Buffer, TransformListener
        from trajectory_msgs.msg import JointTrajectory
        from control_msgs.action import FollowJointTrajectory
        from control_msgs.msg import JointTrajectoryControllerState
        from nav2_msgs.action import NavigateToPose
        self.rclpy = rclpy
        rclpy.init()
        self.node = rclpy.create_node('project3_mission')
        self.args = args
        self.s = dict(joints=None, effort=None, odom=None, reference=None, color_info=None, depth_info=None)
        n = self.node
        n.create_subscription(JointState, 'joint_states', self._joints, qos_profile_sensor_data)
        n.create_subscription(Odometry, 'odom', self._odom, qos_profile_sensor_data)
        n.create_subscription(JointTrajectoryControllerState, '/arm_controller/controller_state', self._reference,
                              qos_profile_sensor_data)
        n.create_subscription(CameraInfo, COLOR_INFO, lambda m: self.s.update(color_info=tuple(m.k[i] for i in (0, 4, 2, 5))),
                              qos_profile_sensor_data)
        n.create_subscription(CameraInfo, DEPTH_INFO, lambda m: self.s.update(depth_info=tuple(m.k[i] for i in (0, 4, 2, 5))),
                              qos_profile_sensor_data)
        self.CompressedImage, self.qos_sensor = CompressedImage, qos_profile_sensor_data
        self.base = n.create_publisher(TwistStamped, 'cmd_vel', 1)
        self.grip = n.create_publisher(JointTrajectory, 'gripper_controller/joint_trajectory', 1)
        self.initial = n.create_publisher(PoseWithCovarianceStamped, 'initialpose', 1)
        from std_msgs.msg import UInt8
        self.UInt8 = UInt8
        self.sound_pub = n.create_publisher(UInt8, SOUND_TOPIC, 5)
        self.arm = ActionClient(n, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
        self.nav = ActionClient(n, NavigateToPose, 'navigate_to_pose')
        from nav2_msgs.srv import LoadMap
        self.keepout_srv = n.create_client(LoadMap, 'keepout_filter_mask_server/load_map')
        self.LoadMap = LoadMap
        self.tf = Buffer()
        TransformListener(self.tf, n)
        from nav_msgs.msg import OccupancyGrid
        n.create_subscription(OccupancyGrid, '/global_costmap/costmap', lambda m: self.s.update(costmap=m), 1)
        self.msgs = dict(TwistStamped=TwistStamped, JointTrajectory=JointTrajectory, NavigateToPose=NavigateToPose,
                         PoseWithCovarianceStamped=PoseWithCovarianceStamped, FollowJointTrajectory=FollowJointTrajectory)
        self.d2 = 0.
        if getattr(args, 'arm_calibration_on', True):
            self.d2, _ = real_arm.joint2_offset(None, None)
        self.sag = real_arm.load_sag(RUNS/'arm-sag.json')
        yaw_file = RUNS/'camera-yaw.json'
        self.camera_yaw = math.radians(json.loads(yaw_file.read_text())['yaw_deg']) if yaw_file.exists() else 0.
        self.chain = real_arm.UrdfChain('camera_link')
        self.guard = None

    def enable_guard(self, map_yaml):
        """Lidar corridor check on every odometry drive (learning/drive_guard.py), walls and bins from map_yaml.
        Also handed to precise_dock (run_precise_dock)."""
        if not getattr(self.args, 'lidar_guard', True):
            print('라이다 통로 검사 끔 (--no-lidar-guard)', flush=True)
            return
        import drive_guard as DG
        self.guard = DG.LidarGuard(self.node, self.tf, map_yaml, wait=self.args.guard_wait)
        self.args.guard_map = str(map_yaml)
        print(f'라이다 통로 검사: 지도 {map_yaml}, 막히면 최대 {self.args.guard_wait:.0f}초 대기', flush=True)

    # -- callbacks
    def _joints(self, msg):
        m = dict(zip(msg.name, msg.position))
        if all(j in m for j in JOINTS):
            self.s['joints'] = (time.monotonic(), np.array([m[j] for j in JOINTS]))
        if GRIPPER in m:
            effort = dict(zip(msg.name, msg.effort)).get(GRIPPER, float('nan')) if len(msg.effort) == len(msg.name) else float('nan')
            self.s['effort'] = (time.monotonic(), m[GRIPPER], effort)

    def _odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.s['odom'] = (time.monotonic(), np.array([p.x, p.y, math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))]))

    def _reference(self, msg):
        m = dict(zip(msg.joint_names, msg.reference.positions))
        if all(j in m for j in JOINTS):
            self.s['reference'] = (time.monotonic(), np.array([m[j] for j in JOINTS]))

    # -- basics
    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.rclpy.spin_once(self.node, timeout_sec=min(.05, max(end - time.monotonic(), 0.)))

    def spin_until(self, future, seconds):
        end = time.monotonic() + seconds
        while not future.done() and time.monotonic() < end:
            self.rclpy.spin_once(self.node, timeout_sec=.05)
        return future.done()

    def fresh(self, key, age=.8):
        return self.s[key] is not None and time.monotonic() - self.s[key][0] < age

    def wait_data(self, keys=('joints', 'odom', 'effort'), seconds=8.):
        end = time.monotonic() + seconds
        while time.monotonic() < end and not all(self.fresh(k) for k in keys):
            self.spin(.1)
        missing = [k for k in keys if not self.fresh(k)]
        if missing:
            raise RuntimeError(f'ROS 데이터 없음: {missing} (Pi bringup, ROS_DOMAIN_ID 51, peer 파일 확인)')

    def watch_tracks(self, topic='/item_detector/tracks'):
        """Keep the latest track table of learning/detect_node.py in self.s['tracks'] = (time, rows)."""
        from std_msgs.msg import String
        self.s['tracks'] = None
        self.node.create_subscription(String, topic, lambda m: self.s.update(
            tracks=(time.monotonic(), json.loads(m.data)['tracks'], json.loads(m.data)['frame'])), 10)

    def cost_at(self, xy, radius=.03):
        """Highest Nav2 global costmap value (0-100, 99 = robot centre inside the inscribed radius) within radius of
        map point xy, or None before the first costmap."""
        m = self.s.get('costmap')
        if m is None:
            return None
        info = m.info
        res, w, h = info.resolution, info.width, info.height
        j = (xy[0] - info.origin.position.x)/res
        i = (xy[1] - info.origin.position.y)/res
        r = max(1, int(math.ceil(radius/res)))
        i0, i1 = max(0, int(i) - r), min(h, int(i) + r + 1)
        j0, j1 = max(0, int(j) - r), min(w, int(j) + r + 1)
        if i0 >= i1 or j0 >= j1:
            return None
        d = np.asarray(m.data, dtype=np.int16).reshape(h, w)[i0:i1, j0:j1]
        return int(d.max())

    def map_pose(self, frame='base_footprint'):
        from rclpy.time import Time
        t = self.tf.lookup_transform('map', frame, Time())
        p, q = t.transform.translation, t.transform.rotation
        return np.array([p.x, p.y, math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))])

    def wait_map_pose(self, seconds=10.):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            try:
                return self.map_pose()
            except Exception:   # noqa: BLE001 (tf2 raises several types)
                self.spin(.2)
        raise RuntimeError('TF map -> base_footprint 없음: Nav2(AMCL)가 떠 있고 초기 위치가 들어갔는지 확인하세요.')

    def odom_from_map(self, pose_map):
        """A map pose expressed in the odom frame (for the odometry-only short drives)."""
        from rclpy.time import Time
        t = self.tf.lookup_transform('odom', 'map', Time())
        p, q = t.transform.translation, t.transform.rotation
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
        return G.SE2(yaw, p.x, p.y).pose(pose_map)

    def map_T_odom(self):
        """The odom -> map transform now (AMCL), as an SE2."""
        from rclpy.time import Time
        t = self.tf.lookup_transform('map', 'odom', Time())
        p, q = t.transform.translation, t.transform.rotation
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
        return G.SE2(yaw, p.x, p.y)

    def map_from_odom(self, xy):
        """An odom-frame point expressed in the map frame."""
        return self.map_T_odom().point(xy)

    def set_initial_pose(self, pose):
        msg = self.msgs['PoseWithCovarianceStamped']()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = float(pose[0]), float(pose[1])
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(pose[2]/2), math.cos(pose[2]/2)
        cov = [0.]*36
        cov[0] = cov[7] = .05**2
        cov[35] = math.radians(5.)**2
        msg.pose.covariance = cov
        for _ in range(3):
            self.initial.publish(msg)
            self.spin(.3)

    def drive(self, v, w):
        msg = self.msgs['TwistStamped']()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.twist.linear.x, msg.twist.angular.z = float(v), float(w)
        self.base.publish(msg)

    def sound(self, value):
        """OpenCR buzzer (/opencr/sound; nothing happens on a bringup without tools/opencr_sound.patch)."""
        self.sound_pub.publish(self.UInt8(data=int(value)))
        self.spin(.05)

    def go_odom(self, target, label, timeout=40., quiet=False, trail=None, **drive):
        """Odometry drive to target (PD.Drive; drive: its v_max / pos_tol / yaw_tol). trail: odometry poses
        appended on the way (G.trail_add)."""
        import precise_dock as PD
        ctl = PD.Drive(target, self.s['odom'][1], **drive)
        end = time.monotonic() + timeout
        try:
            while True:
                self.spin(PD.PATH_STEP)
                if not self.fresh('odom', .5):
                    # Wi-Fi gap (as precise_dock.go): stop, wait up to 3 s for odometry, carry on from the new reading.
                    for _ in range(3):
                        self.drive(0., 0.)
                        self.spin(.05)
                    gap_end = time.monotonic() + 3.
                    while not self.fresh('odom', .2) and time.monotonic() < gap_end:
                        self.spin(.05)
                    if not self.fresh('odom', .2):
                        raise RuntimeError('주행 중 odom이 3초 넘게 끊겼습니다')
                    end += 3.
                    continue
                if trail is not None:
                    G.trail_add(trail, self.s['odom'][1])
                v, w, done = ctl.command(self.s['odom'][1])
                if done:
                    break
                if time.monotonic() > end:
                    raise RuntimeError(f'{label}: 주행 시간 초과')
                if self.guard is not None:
                    ahead = PD.relative(target, self.s['odom'][1])[0]
                    end += self.guard.hold(v, ahead, self.spin, lambda: self.drive(0., 0.), label)
                self.drive(v, w)
        finally:
            for _ in range(3):
                self.drive(0., 0.)
                self.spin(.05)
        f, l, t = PD.relative(target, self.s['odom'][1])
        if not quiet:
            print(f'  {label} 도착: 남은 오차 앞 {f*1000:+.0f} mm, 왼쪽 {l*1000:+.0f} mm, 회전 {math.degrees(t):+.1f}도', flush=True)

    def turn_by(self, angle, label):
        """Turn on the spot by angle (rad) with odometry."""
        x, y, h = self.s['odom'][1]
        self.go_odom((x, y, G.wrap(h + angle)), label, quiet=True)

    def retrace(self, trail, label, **plan):
        """Reverse along trail (odometry poses, oldest first) to where G.retrace_plan says. Returns the trail still
        behind the robot and why it stopped there."""
        way, stop, why = G.retrace_plan(trail, self.s['odom'][1], **plan)
        if not way:
            return trail, why
        print(f'  {label}: {why} (경유점 {len(way)}개)', flush=True)
        for i, p in enumerate(way):
            last = i == len(way) - 1
            self.go_odom(p, label, timeout=20., quiet=not last,
                         pos_tol=.006 if last else .012, yaw_tol=.03 if last else .06)
        return trail[:stop + 1], why

    def straight(self, distance, label):
        """Drive straight along the current heading (negative = reverse). No turn in place (carpet skid)."""
        x, y, h = self.s['odom'][1]
        self.go_odom((x + distance*math.cos(h), y + distance*math.sin(h), h), label)

    def move_arm(self, q_sim, seconds, label, answer=5.):
        """FollowJointTrajectory from the held command to a sag-compensated pose (as precise_dock.move_arm).
        answer: s to wait for the action server and for it to accept the goal (START_WAIT for the first command)."""
        from builtin_interfaces.msg import Duration
        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
        q = real_arm.compensate(real_arm.to_real(np.asarray(q_sim, float), self.d2), self.sag)
        if not self.arm.wait_for_server(timeout_sec=max(8., answer)):
            raise RuntimeError('팔 action 서버(/arm_controller/follow_joint_trajectory)가 없습니다.')
        end = time.monotonic() + 3.
        while not self.fresh('reference') and time.monotonic() < end:
            self.spin(.1)
        start = self.s['reference'][1] if self.fresh('reference') else self.s['joints'][1]
        points = [JointTrajectoryPoint(positions=list(map(float, start)), time_from_start=Duration()),
                  JointTrajectoryPoint(positions=list(map(float, q)),
                                       time_from_start=Duration(sec=int(seconds), nanosec=int((seconds % 1)*1e9)))]
        goal = self.msgs['FollowJointTrajectory'].Goal(trajectory=JointTrajectory(joint_names=list(JOINTS), points=points))
        print(f'  팔: {label} ({seconds:.0f}초)', flush=True)
        future = self.arm.send_goal_async(goal)
        if not self.spin_until(future, answer):
            raise RuntimeError(f'팔 동작 서버가 {label} 명령에 {answer:.0f}초 동안 응답하지 않았습니다 '
                               '(와이파이 지연이면 핑이 50 ms 밑으로 내려온 뒤 다시 시작하세요).')
        handle = future.result()
        if handle is None or not handle.accepted:
            raise RuntimeError(f'팔 동작 서버가 {label} 명령을 거부했습니다.')
        result = handle.get_result_async()
        self.spin_until(result, seconds + 10.)
        self.spin(.5)

    def arm_near(self, q_sim, tol=.12):
        """True when the measured arm is within tol rad of the simulated pose q_sim on every joint."""
        if self.s.get('joints') is None:
            return False
        q = real_arm.to_real(np.asarray(q_sim, float), self.d2)
        return float(np.abs(np.asarray(self.s['joints'][1][:4], float) - q[:4]).max()) < tol

    def fold_arm(self, label, seconds=3.):
        """STOW unless the arm is there already (ros_student or an earlier step may have folded it)."""
        if not self.arm_near(F.STOW):
            self.move_arm(F.STOW, seconds, label)

    def gripper(self, position, seconds=1.):
        from builtin_interfaces.msg import Duration
        from trajectory_msgs.msg import JointTrajectoryPoint
        msg = self.msgs['JointTrajectory'](joint_names=[GRIPPER], points=[JointTrajectoryPoint(
            positions=[real_arm.grip_command(position)], time_from_start=Duration(sec=int(seconds), nanosec=int((seconds % 1)*1e9)))])
        self.grip.publish(msg)

    def gripper_state(self, seconds=1.):
        """(median position m, median current A) over a short window."""
        pos, cur = [], []
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.spin(.05)
            if self.fresh('effort', .3):
                pos.append(self.s['effort'][1])
                cur.append(self.s['effort'][2])
        if not pos:
            raise RuntimeError('그리퍼 상태(/joint_states)가 들어오지 않습니다')
        cur = [c for c in cur if math.isfinite(c)]
        return float(np.median(pos)), (float(np.median(np.abs(cur))) if cur else float('nan'))

    def open_gripper(self, label='그리퍼 열기'):
        self.gripper(F.GRIP_OPEN, 1.)
        end = time.monotonic() + 4.
        while time.monotonic() < end:
            pos, _ = self.gripper_state(.3)
            if pos > F.GRIP_OPEN - .006:
                return pos
        raise RuntimeError(f'{label}: 그리퍼가 열리지 않습니다 ({pos*1000:+.1f} mm). 그리퍼 모터가 꺼졌을 수 있습니다 '
                           '(bringup 정지 -> OpenCR 전원 재시작 -> 손가락을 손으로 몇 mm 벌리고 다시 실행).')

    def camera_T(self):
        """4 x 4 base_footprint <- camera_color_optical_frame from the measured joints (as precise_dock)."""
        import precise_dock as PD
        q_sim = real_arm.to_sim(self.s['joints'][1], self.d2)
        return PD.camera_to_odom(q_sim, (0., 0., 0.), real_arm.CAMERA_LINK_TO_OPTICAL, self.chain, self.camera_yaw)

    def grab_color(self, seconds=3.):
        frames = []
        sub = self.node.create_subscription(self.CompressedImage, COLOR_TOPIC, frames.append, self.qos_sensor)
        end = time.monotonic() + seconds
        while len(frames) < 3 and time.monotonic() < end:
            self.spin(.05)
        self.node.destroy_subscription(sub)
        if not frames:
            raise RuntimeError(f'컬러 영상 없음 ({COLOR_TOPIC})')
        from PIL import Image
        return np.asarray(Image.open(io.BytesIO(bytes(frames[-1].data))).convert('RGB'))

    def camera_param(self, name, value=None):
        """Read (and with value: set) a /camera parameter; returns the value before. str -> string, int -> integer."""
        from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
        from rcl_interfaces.srv import GetParameters, SetParameters
        get = self.node.create_client(GetParameters, '/camera/get_parameters')
        if not get.wait_for_service(timeout_sec=5.):
            raise RuntimeError('/camera 파라미터 서비스 없음')
        fut = get.call_async(GetParameters.Request(names=[name]))
        self.spin_until(fut, 5.)
        v = fut.result().values[0] if fut.result() and fut.result().values else None
        before = None if v is None else (v.string_value if v.type == ParameterType.PARAMETER_STRING else v.integer_value)
        if value is not None and value != before:
            put = self.node.create_client(SetParameters, '/camera/set_parameters')
            put.wait_for_service(timeout_sec=5.)
            pv = (ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=value) if isinstance(value, str)
                  else ParameterValue(type=ParameterType.PARAMETER_INTEGER, integer_value=int(value)))
            fut = put.call_async(SetParameters.Request(parameters=[Parameter(name=name, value=pv)]))
            self.spin_until(fut, 5.)
        return before

    def grab_depth(self, count=3, seconds=6., switch=True, steady=None):
        """Median of a few aligned depth frames (metres). switch: set the compressed format to PNG for this call
        (like precise_dock) and back after; False when the caller keeps it on PNG (patrol scans). steady: drop
        pixels whose depth spreads more than this (m) across the frames; self.depth_moving = their share."""
        import precise_dock as PD
        before = self.camera_param(PD.FORMAT_PARAM, 'png') if switch else None
        frames = []
        try:
            sub = self.node.create_subscription(self.CompressedImage, PD.DEPTH_TOPIC, frames.append, self.qos_sensor)
            end = time.monotonic() + seconds
            while len(frames) < count + 1 and time.monotonic() < end:
                self.spin(.05)
            self.node.destroy_subscription(sub)
        finally:
            if before and before != 'png':
                self.camera_param(PD.FORMAT_PARAM, before)
        if len(frames) < 2:
            raise RuntimeError('깊이 영상 없음')
        depths = np.stack([PD.decode_depth(f.data) for f in frames[1:]])
        valid = depths > 0
        with warnings.catch_warnings():
            warnings.simplefilter('ignore', RuntimeWarning)      # all-NaN pixels (no depth in any frame)
            masked = np.where(valid, depths, np.nan)
            med = np.nan_to_num(np.where(valid.any(0), np.nanmedian(masked, axis=0), 0.))
            if steady is not None:
                spread = np.nan_to_num(np.nanmax(masked, 0) - np.nanmin(masked, 0))
                moving = (spread > steady) & (med > 0)
                self.depth_moving = float(moving.sum()/max(1, (med > 0).sum()))
                med[moving] = 0.
        return med

    def set_keepout(self, m, arena, T, zones, label, items=()):
        """Nav2 keeps out of these zones and a disc round each item (map frame) the lidar cannot see: write the mask,
        have the mask server load it."""
        import patrol as P
        if getattr(self, 'no_zones', False):
            return False
        path = P.write_item_keepout(m, items, KEEPOUT, extra=G.keepout_cells(m, arena, T, zones))
        names = ', '.join(z['name'] for z in zones) or '없음'
        return self.load_mask(path, f'진입 금지 구역 ({label}): {names}' + (f', 물품 {len(items)}개' if len(items) else ''))

    def keep_items(self, m, items, label):
        """Nav2 keepout mask with only the item discs (patrol)."""
        import patrol as P
        if getattr(self, 'no_zones', False):
            return False
        return self.load_mask(P.write_item_keepout(m, items, KEEPOUT), f'Nav2 가상 장애물 ({label}): 물품 {len(items)}개')

    def load_mask(self, path, text):
        """Have Nav2's zone mask server load a keepout mask (only when Nav2 runs with zones:=true)."""
        if getattr(self, 'no_zones', False):
            return False
        if not self.keepout_srv.wait_for_service(timeout_sec=3.):
            # Nav2 started with zones:=false (the default): no virtual zone obstacles at all.
            print('  Nav2 가상 장애물 없음 (Nav2 zones:=false): 라이다에 안 보이는 바닥 물품은 Nav2가 피하지 않습니다',
                  flush=True)
            self.no_zones = True
            return False
        req = self.LoadMap.Request()
        req.map_url = str(path)
        future = self.keepout_srv.call_async(req)
        ok = self.spin_until(future, 5.) and future.result() is not None and future.result().result == 0
        print(f'  {text}' + ('' if ok else ' -- 불러오기 실패'), flush=True)
        self.spin(.5)
        return ok

    def navigate(self, pose_map, label, timeout=150., tolerance=(.12, math.radians(18.)), trail=None, interrupt=None):
        """Nav2 NavigateToPose. trail: odometry poses appended while Nav2 drives (to reverse out the same way).
        interrupt(): checked 4 times a second while driving; a non-empty text cancels the goal, is kept in
        self.interrupted and the call returns (False, that text)."""
        self.interrupted = None
        from action_msgs.msg import GoalStatus
        from geometry_msgs.msg import PoseStamped
        if not self.nav.wait_for_server(timeout_sec=10.):
            raise RuntimeError('Nav2 navigate_to_pose 서버가 없습니다 (tools/filtered_navigation.launch.py profile:=mission)')
        goal = self.msgs['NavigateToPose'].Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(pose_map[0]), float(pose_map[1])
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(pose_map[2]/2), math.cos(pose_map[2]/2)
        print(f'  [Nav2] {label}: 지도 ({pose_map[0]:+.2f}, {pose_map[1]:+.2f}) m, {math.degrees(pose_map[2]):+.0f}도', flush=True)
        future = self.nav.send_goal_async(goal)
        self.spin_until(future, 10.)
        handle = future.result()
        if handle is None or not handle.accepted:
            raise RuntimeError(f'Nav2가 {label} 목표를 거부했습니다. bt_navigator가 inactive일 때 이렇게 됩니다: '
                               "Nav2 터미널에 'Aborting bringup'이 있으면 Nav2를 다시 띄우세요 "
                               '(확인: ros2 lifecycle get /bt_navigator)')
        result = handle.get_result_async()
        end = time.monotonic() + timeout
        check = time.monotonic()
        while not result.done() and time.monotonic() < end:
            self.rclpy.spin_once(self.node, timeout_sec=.05)
            if trail is not None and self.s['odom'] is not None:
                G.trail_add(trail, self.s['odom'][1])
            if interrupt is not None and time.monotonic() - check > .25:
                check = time.monotonic()
                why = interrupt()
                if why:
                    handle.cancel_goal_async()
                    for _ in range(3):
                        self.drive(0., 0.)
                        self.spin(.05)
                    self.spin(1.)
                    self.interrupted = why
                    return False, f'멈춤: {why}'
        if not result.done():
            handle.cancel_goal_async()
            self.spin(1.)
            return False, f'시간 초과 {timeout:.0f} s'
        status = result.result().status
        self.spin(.5)
        pose = self.wait_map_pose(5.)     # a bare lookup can throw an extrapolation error right after the goal
        err = np.linalg.norm(pose[:2] - np.asarray(pose_map[:2]))
        yaw = abs(G.wrap(pose[2] - pose_map[2]))
        text = f'상태 {status}, 위치 오차 {err*100:.1f} cm, 방향 오차 {math.degrees(yaw):.1f}도'
        ok = bool(status == GoalStatus.STATUS_SUCCEEDED and err <= tolerance[0] and yaw <= tolerance[1])
        self.nav_last = dict(succeeded=status == GoalStatus.STATUS_SUCCEEDED, err=float(err), yaw=float(yaw))
        return ok, text

    def close(self):
        try:
            for _ in range(3):
                self.drive(0., 0.)
                self.spin(.05)
        except Exception:     # noqa: BLE001 -- after Ctrl+C rclpy is already shut down (the base stopped with it)
            pass
        self.node.destroy_node()
        self.rclpy.try_shutdown()


# ---------------------------------------------------------------- calibrate
def cmd_calibrate(args):
    arena = G.load_arena(args.arena)
    m = G.load_map(args.map)
    robot = Robot(args)
    try:
        pose = robot.wait_map_pose()
    finally:
        robot.close()
    rough = G.SE2.from_poses(arena['start'], pose)
    cands = G.coarse_fits(m, arena)
    # The drawn arena is 180-degree symmetric: keep the wall fit nearest to the robot's own estimate.
    score, T = min(cands[:2], key=lambda c: abs(G.wrap(c[1].theta - rough.theta)) + np.linalg.norm(c[1].t - rough.t))
    T, score = G.refine_fit(m, arena, T, span=(.05, math.radians(2.)))
    cover = G.wall_coverage(m, arena, T)
    start_map = T.pose(arena['start'])
    off = np.linalg.norm(np.asarray(start_map[:2]) - pose[:2])
    print(f'AMCL 위치: ({pose[0]:+.3f}, {pose[1]:+.3f}) m, {math.degrees(pose[2]):+.1f}도')
    print(f'벽 맞춤: {T}, 벽 평균 거리 {score*1000:.1f} mm, 지도 벽과 겹친 도면 벽 {cover*100:.0f} %')
    print(f'도면 출발점의 지도 위치: ({start_map[0]:+.3f}, {start_map[1]:+.3f}) m, {math.degrees(start_map[2]):+.1f}도 '
          f'-> 지금 AMCL 위치와 {off*100:.1f} cm, {math.degrees(G.wrap(start_map[2] - pose[2])):+.1f}도 차이')
    if cover < .8:
        print('경고: 지도 벽과 도면 벽이 잘 겹치지 않습니다. 지도가 지금 경기장과 다르거나 도면 파일이 다릅니다.')
    if off > .25 or abs(G.wrap(start_map[2] - pose[2])) > math.radians(30):
        print('경고: 로봇이 출발점에 없거나 RViz 초기 위치가 크게 틀렸습니다. 출발점(테이프 구역, +X 방향)에 세우고 '
              '2D Pose Estimate를 대략 맞춘 뒤 다시 실행하세요.')
    data = dict(transform=T.as_dict(), map=str(Path(args.map).resolve()), arena=str(Path(args.arena).resolve()),
                wall_mean_mm=round(score*1000, 1), wall_coverage=round(cover, 3), amcl_pose=pose.tolist(),
                when=datetime.now().strftime('%Y-%m-%d %H:%M'))
    args.frame.write_text(json.dumps(data, indent=2))
    print(f'저장: {args.frame}')
    if args.bins_map:
        write_bins_map(m, arena, T, args.map, args.bins_map)


# ---------------------------------------------------------------- bins on the map
def write_bins_map(m, arena, T, yaml_in, yaml_out, preview=None):
    occ, added = G.add_bins(m, arena, T)
    out = G.write_map(m, occ, yaml_in, yaml_out)
    print(f'수거함 3개를 그린 지도: {out} (+{added} 칸). Nav2를 이 지도로 다시 띄우세요 (real_mission.sh nav2가 자동으로 고름).')
    if preview:
        from PIL import Image
        mb = G.load_map(out)
        img = np.where(mb['occ'], 0, np.where(mb['free'], 255, 205)).astype(np.uint8)
        rgb = np.stack([img]*3, -1)
        rgb[occ & ~m['occ']] = (220, 60, 0)
        Image.fromarray(rgb).resize((img.shape[1]*8, img.shape[0]*8), Image.NEAREST).save(preview)
        print(f'그림: {preview} (주황 = 새로 그린 수거함 칸)')
    return out


def cmd_add_bins(args):
    arena = G.load_arena(args.arena)
    m = G.load_map(args.map)
    if args.candidate is not None:
        T = G.coarse_fits(m, arena)[args.candidate][1]
        print(f'지도만으로 맞춘 후보 {args.candidate}: {T}')
        if args.save_frame:
            # The walls-only map is 180-degree symmetric, so either candidate is a consistent world: run publishes the
            # start pose through this same T, AMCL then believes the matching orientation, and the bins drawn with T
            # sit where the real bins show up in the scan. Only mixing two candidates (frame from one, bins from the
            # other) would be wrong, so the frame is saved together with the bins map.
            data = dict(transform=T.as_dict(), map=str(Path(args.map).resolve()), arena=str(Path(args.arena).resolve()),
                        source=f'add-bins --candidate {args.candidate} (map only, no robot)',
                        wall_coverage=round(G.wall_coverage(m, arena, T), 3),
                        when=datetime.now().strftime('%Y-%m-%d %H:%M'))
            args.frame.write_text(json.dumps(data, indent=2))
            print(f'저장: {args.frame} (이 지도와 짝이 되는 도면 -> 지도 변환)')
    else:
        T, meta = load_frame(args.frame)
        print(f"calibrate 결과({meta['when']}) 사용: {T}")
    write_bins_map(m, arena, T, args.map, args.out, args.preview)


# ---------------------------------------------------------------- run
def docked_record(dock_dir):
    path = dock_dir/'dock.jsonl'
    if not path.exists():
        return None
    for line in reversed(path.read_text().splitlines()):
        rec = json.loads(line)
        if rec.get('tag') == 'docked':
            return rec
    return None


def run_precise_dock(args, log_dir, expect, item=None):
    """item: what the patrol's detector saw there (with --detector precise_dock then takes the YOLO detection of that
    item nearest the expected spot; None = whatever it is)."""
    cmd = [sys.executable, str(HERE/'precise_dock.py'), '--item', item or 'auto', '--arm', '--execute', '--yes',
           '--expect-distance', f'{expect:.3f}', '--log', str(log_dir)]
    if args.student in ('v9', 'v11'):
        cmd += ['--stop-short', f'{V9_SHORT:.2f}']
    if args.student == 'v12':
        cmd += ['--stop-short', f'{V12_SHORT_UPRIGHT:.2f}', '--stop-short-lying', f'{V12_SHORT_LYING:.2f}']
    if getattr(args, 'detector', False):
        # YOLO-seg on the wrist frame names the item and pose and picks its depth points (precise_dock --detector);
        # the depth size + colour rule took a lying carton for a PET bottle (combo 2026-12-10 15:05).
        cmd += ['--detector', str(args.detector_weights)]
    if getattr(args, 'guard_map', None):
        cmd += ['--guard-map', args.guard_map, '--guard-wait', f'{args.guard_wait:.0f}']
    print('  [code] 정밀 접근: ' + ' '.join(cmd[2:]), flush=True)
    return subprocess.call(cmd, stdin=subprocess.DEVNULL)


def student_turn(args, record):
    """Base turn fence (deg either way) for the VLA after this hand-over."""
    return V12_TURN_LYING if args.student == 'v12' and record.get('handover_pose') == 'lying' else V9_TURN


def student_forward(args, record):
    """Base forward fence (m) for the VLA after this hand-over."""
    if args.student == 'v12' and record.get('handover_pose') == 'upright':
        return record.get('stop_short', V12_SHORT_UPRIGHT) + V12_FENCE_UPRIGHT
    return record.get('stop_short', V9_SHORT) + V9_FENCE


def run_student(args, trace, dock_dir, record):
    env = dict(os.environ, HF_HUB_OFFLINE='1')
    env.setdefault('PYTORCH_CUDA_ALLOC_CONF', 'expandable_segments:True')
    env['PYTHONPATH'] = ':'.join(filter(None, [env.get('PYTHONPATH'), '/usr/lib/python3/dist-packages',
                                               str(Path.home()/'waffle_mpx/.learning-deps')]))
    cmd = [str(VENV_PY), str(HERE/'ros_student.py'), '--policy', str(args.checkpoint), '--compressed', '--execute',
           '--trace', str(trace), '--joint-speed', str(args.joint_speed),
           # The mission folds the arm itself (grasp_at): with the item before it drives, not at all before a re-look.
           '--stow-after', '0', '--ready-time', f'{STUDENT_READY_TIME:g}']
    if args.student == 'v8':
        cmd += ['--from-dock', str(dock_dir/'dock.jsonl')]
    else:
        cmd += ['--instruction', record['instruction'],
                '--max-forward', f'{student_forward(args, record):.3f}',
                '--max-turn', f'{student_turn(args, record):.0f}', '--no-descent-stop', f'{V9_NO_DESCENT:.0f}']
    print(f"  [VLA {args.student}] \"{record['instruction']}\" -> {trace}", flush=True)
    return subprocess.call(cmd, stdin=subprocess.DEVNULL, env=env)


def holding(robot):
    pos, cur = robot.gripper_state(1.)
    # Either sign: the real current read only 0-0.06 A on 2026-12-07, so a held item may show by position alone:
    # fingers stopped part way, neither empty-closed (-3 mm) nor still open (+19 mm: the VLA never closed, 18:49).
    held = (math.isfinite(cur) and cur > HOLD_A) or HOLD_POS < pos < F.GRIP_OPEN - HOLD_OPEN_GAP
    return held, pos, cur


def grasp_zone(args, robot, arena, zone, zone_dir, events):
    """Dock, grasp with the VLA, check the grip. Returns the dock record of a held item, or None."""
    return grasp_at(args, robot, arena, zone['centre_map'], zone['look_map'], zone['name'], zone_dir, events,
                    refuse=lambda seen: G.pick_refusal(arena, zone, seen, bins=args.bins_drawing))


RELOOK_BACKS = (.20, .15, .10)   # m: straight back after a failed dock or a missed grasp (the first that fits),
                                 # then precise_dock again: the item is 30-40 cm ahead of the bumper again


def room(m, items=()):
    """Map m with its distance field and free cells, for patrol.footprint_gap checks. items: map-frame centres of
    the items still on the floor, or a callable returning them (read at each check)."""
    return dict(m=m, field=G.distance_field(m), floor=m['free'] if 'free' in m else ~m['occ'], items=items)


def room_items(room_):
    items = (room_ or {}).get('items', ())
    return [np.asarray(p, float) for p in (items() if callable(items) else items)]


def back_off(robot, room_, distances, label, catch=True):
    """Straight reverse by the first of distances whose strip behind the robot (patrol.drive_gap) keeps UNBLOCK_WALL
    from the map's walls and bins and from the items still on the floor (room_ from room(); None: no check). The
    lidar guard cannot do this: it lets points on mapped walls / bins pass (drive_guard.MAP_SLACK) and floor items are
    below its scan plane. It still watches the drive for anything else.
    Returns the distance driven (0. when none fits or, with catch, the drive was stopped; without catch the stop
    is raised)."""
    import patrol as P
    pose = robot.map_pose()
    others = room_items(room_)
    for d in distances:
        if d <= 0:
            continue
        if room_ is not None and \
                P.drive_gap(pose, -d, room_['m'], room_['field'], room_['floor'], others) < P.UNBLOCK_WALL:
            continue
        try:
            robot.straight(-d, f'{label} {d*100:.0f} cm 뒤로')
        except Exception as exc:     # noqa: BLE001 -- lidar guard (Blocked) or a drive timeout: stay here
            if not catch:
                raise
            print(f'  뒤로 못 감 ({exc})', flush=True)
            return 0.
        return d
    print(f"  뒤에 {min(distances)*100:.0f} cm 자리도 없어(지도 벽, 수거함, 바닥 물품) 물러나지 않습니다", flush=True)
    return 0.


def relook_back(args, robot, relook_map, name, events, step, label):
    """After a failed dock or a missed grasp: back off RELOOK_BACKS (args.room) for another precise_dock look; Nav2 to
    relook_map only when it cannot back off and is not there (2026-12-10 17:46 Nav2 to the pose the robot stood on
    turned on the spot only). Returns the distance backed off."""
    back = back_off(robot, getattr(args, 'room', None), RELOOK_BACKS, label)
    mission_log(events, step=step, zone=name, back=round(back, 3))
    if not back and np.linalg.norm(robot.map_pose()[:2] - np.asarray(relook_map[:2])) > .10:
        robot.fold_arm('접힌 자세 (Nav2로 다시 보러)')      # the hand is outside Nav2's footprint
        ok, text = robot.navigate(relook_map, f'{name} 관찰 위치 (다시)', timeout=RELOOK_NAV_TIMEOUT)
        print(f'  {text}', flush=True)
    return back


def grasp_at(args, robot, arena, centre_map, relook_map, name, item_dir, events, refuse, item=None):
    """Dock on the item expected at centre_map (map frame), grasp with the VLA, check the grip; after a failed dock
    or a missed grasp the robot backs off (relook_back: args.room checks the walls, bins and items on the floor) and
    precise_dock looks again. refuse(xy drawing) -> reason not to grasp, or None.
    Returns the dock record of a held item, or None."""
    for attempt in (1, 2):
        pose = robot.map_pose()
        rel = np.asarray(centre_map) - pose[:2]
        ahead = float(rel @ G.unit(pose[2]))
        expect = float(np.clip(ahead, .30, .55))
        dock_dir = item_dir/f'dock-{attempt}'
        code = run_precise_dock(args, dock_dir, expect, item)
        record = docked_record(dock_dir)
        mission_log(events, step='dock', zone=name, attempt=attempt, code=code,
                    item=record and record['item'], instruction=record and record['instruction'])
        if code != 0 or record is None:
            print(f'  정밀 접근 실패 (종료 코드 {code}).', flush=True)
            if attempt == 1:
                robot.wait_data()
                # No fold first: the arm stays at OBSERVE for the straight back-off and the next look (relook_back
                # folds it only before Nav2). 2026-12-10 17:46: the PET lay beside the fingers, closer than the D435's 28 cm minimum depth.
                relook_back(args, robot, relook_map, name, events, 'dock-back', '물품을 다시 찾으려고')
                continue
            return None
        if record.get('grip_xy') is not None:
            seen = args.T.inverse().point(robot.map_from_odom(record['grip_xy']))
            refusal = refuse(seen)
            mission_log(events, step='pick-check', zone=name, item_mm=[round(v*1000) for v in seen], refusal=refusal)
            if refusal:
                print(f'  집지 않음: {refusal}.', flush=True)
                robot.move_arm(F.STOW, 3., '접힌 자세')
                return None
        code = run_student(args, item_dir/f'{args.student}-{attempt}', dock_dir, record)
        robot.wait_data()
        held, pos, cur = holding(robot)
        print(f'  집기 확인: 그리퍼 {pos*1000:+.1f} mm, 전류 {cur:.2f} A -> {"잡음" if held else "빈 손"}', flush=True)
        if args.ask_hold:
            answer = ask('  물품을 들고 있나요? Enter=판정대로, y=들고 있음, n=못 잡음 > ').strip().lower()
            held = held if not answer else answer.startswith('y')
        mission_log(events, step='grasp', zone=name, attempt=attempt, student=args.student, code=code,
                    gripper_mm=round(pos*1000, 1), current_a=None if not math.isfinite(cur) else round(cur, 3), held=held)
        if held:
            # Lift the item off the floor before anything drives: 2026-12-11 15:14 the grasped PET stayed down in
            # the gripper, the lidar saw it beside the base and Nav2 backed the robot up on its way to the bin.
            if not robot.arm_near(CARRY_READY) and not robot.arm_near(F.STOW):
                robot.move_arm(CARRY_READY, 3., '준비 자세 (물품 들기)')
            robot.fold_arm('접힌 자세 (물품 들고 주행)')
            return record
        robot.open_gripper()
        if attempt == 1:
            # Fingers up off the floor (ros_student ends at READY) but not folded: the straight back-off and the
            # next precise_dock look start from here (2026-12-11: STOW then OBSERVE again cost ~9 s per retry).
            if not robot.arm_near(CARRY_READY):
                robot.move_arm(CARRY_READY, 2., '준비 자세 (다시 보기 전)')
            relook_back(args, robot, relook_map, name, events, 'grasp-back', '다시 집으려고')
    return None


REAL_K = (607.94, 607.75, 327.5, 241.7)     # wrist D435 colour 640 x 480 (camera_info, 2026-12-03)
# Tag views. The gripper hides the bottom middle of the image (u 170-420, v > 230 of 640 x 480, real survey
# 2026-12-07): from STOW the tags land at v 410-480 behind it, from OBSERVE above the top edge. SURVEY is 70 % of
# the way from STOW to OBSERVE (camera ~ 30 deg down): from the survey stop all three tags sit at v 110-185.
SURVEY = (0., -0.256, 0.088, 0.265)
# SURVEY_FAR: the wrist tilted up 0.115 rad from SURVEY, for the far survey stop (tags ~1 m away sit near the top
# edge in SURVEY).
SURVEY_FAR = (0., -0.256, 0.088, 0.15)
SURVEY_ARMS = (('survey', SURVEY), ('survey-far', SURVEY_FAR), ('observe', F.OBSERVE), ('stow', F.STOW))
# Survey stops: one per bin, in front of it (user 2026-12-13: look from 80-100 cm). One stop panning to all three
# saw the side bins 35-45 deg off and their side walls hid the tags (real 12-13 21:58, 22:24, 22:31).
SURVEY_DIST = (.45, 1.10, .90)    # m base_footprint -> bin tag: range searched, wanted (the can bin behind the stub: ~0.5)
SURVEY_BEARINGS = tuple(math.radians(d) for d in range(-20, 21, 5))
SURVEY_RETRIES = 2           # more stops, each moved, for a bin tag not read; then the drawing (user 2026-12-13)
SURVEY_RETRY_APART = .10     # m between those stops
SURVEY_WALL = .15            # m footprint -> walls at a survey stop: 5 cm put a stop 26 cm off the I1 stub's end
                             # where Nav2 could not turn ('RotationShimController detected collision ahead', 12-13 22:43)
SURVEY_COST = 90             # Nav2 global cost (0-100) at a survey stop's centre: this high and the stop is moved to the
                             # next candidate. Stop 3 sat 26 cm from an item in zone2 (cost 99) and Nav2 circled there
                             # for a minute, ending 28.6 / 13.5 cm off (patrol-1213-231046)
SURVEY_PANS = tuple(math.radians(d) for d in range(-60, 61, 5))
VIEW_U, VIEW_V = (70, 570), (60, 225)      # whole tag visible and above the gripper


def tag_in_view(chain, q, base_pose, point, K=REAL_K):
    """(u, v, black-square px) of a drawing-frame point seen from base_pose (drawing) with arm joints q."""
    import precise_dock as PD
    T = PD.camera_to_odom(q, base_pose, real_arm.CAMERA_LINK_TO_OPTICAL, chain)
    P = np.linalg.inv(T) @ np.append(point, 1.)
    if P[2] < .05:
        return None
    return K[0]*P[0]/P[2] + K[2], K[1]*P[1]/P[2] + K[3], K[0]*G.TAG_SIZE/float(np.linalg.norm(P[:3]))


HELD_U = (.10, .45, .27)   # image width fractions (min, max, aim) for the tag while an item is held: a lying can in
                           # the fingers covered u > 350 of 640 and the tag at u 300-350 next to it was not read
                           # (patrol-1213-204721); the bin check without the item read it at once


def best_view(chain, arena, base, b, K=REAL_K, held=False):
    """(score, arm name, joints, (u, v, px)) of the arm view that puts bin b's tag nearest the middle of the
    unblocked image area (above the gripper), seen from base (drawing pose); None if no view shows it.
    K: colour intrinsics (fx, fy, cx, cy); the view window scales with the image height 2 cy (VIEW_* are for
    640 x 480; the wrist colour is 640 x 360 since 2026-12-09). held: an item in the fingers hides the right half,
    so keep the tag in the left part (HELD_U)."""
    scale = 2*K[3]/480.
    width = 2*K[2]
    vu, vv = VIEW_U, (VIEW_V[0]*scale, VIEW_V[1]*scale)
    aim_u = K[2]
    if held:
        vu, aim_u = (HELD_U[0]*width, HELD_U[1]*width), HELD_U[2]*width
    best = None
    for k, (name, q) in enumerate(SURVEY_ARMS):
        for pan in SURVEY_PANS:
            qq = (pan, *q[1:])
            seen = tag_in_view(chain, qq, base, G.tag_point(arena, b), K)
            if seen is None:
                continue
            u, v, side = seen
            if vu[0] < u < vu[1] and vv[0] < v < vv[1] and side >= 22:
                score = -abs(u - aim_u) - abs(v - 150*scale) - 40*k
                if best is None or score > best[0]:
                    best = (score, name, qq, (round(u), round(v), round(side)))
    return best


def tag_sight_clear(arena, xy, tag, margin=.10):
    """True when the sight line xy -> tag (drawing frame) keeps margin off every arena wall: the can bin stands behind
    the I1 stub, and a stop beside it saw only the stub (real 12-13 22:38). With 10 cm the can bin is seen from
    farther back on a diagonal past the stub's end (user 2026-12-13), not from right beside it."""
    a, b = np.asarray(xy, float), np.asarray(tag, float)
    end = max(0., 1. - .15/max(np.linalg.norm(b - a), 1e-6))   # the tag is on the bin's back wall, by the arena wall
    pts = a + np.linspace(0., end, 41)[:, None]*(b - a)
    for p, q in arena['walls']:
        p, q = np.asarray(p, float), np.asarray(q, float)
        d = q - p
        t = np.clip(((pts - p) @ d)/max(d @ d, 1e-12), 0., 1.)
        if np.min(np.linalg.norm(pts - (p + t[:, None]*d), axis=1)) < arena['thickness']/2 + margin:
            return False
    return True


def far_survey_candidates(arena, b, view, zones):
    """[(score, base, [(tag, arm, joints, px)])] in front of bin b, best first: nearest SURVEY_DIST and the bin axis
    (within SURVEY_BEARINGS), SURVEY_WALL off the walls. Past ~26 deg off the axis the bin's side wall hides the tag on its back wall (0.246 m
    wide, 0.196 m deep), so each bin gets its own stop instead of one stop panning to all three (real 12-13 22:24
    and 22:31). The taped zones are kept 3 cm off (they sit in front of the bins)."""
    tag = np.asarray(G.tag_point(arena, b)[:2], float)
    out = []
    for dist in np.arange(SURVEY_DIST[0], SURVEY_DIST[1] + 1e-6, .05):
        for off in SURVEY_BEARINGS:
            xy = tag + dist*G.unit(b['opening'] + off)
            base = (float(xy[0]), float(xy[1]), math.atan2(tag[1] - xy[1], tag[0] - xy[0]))
            gap = G.clearances(base, arena, zones, bins=False)
            if gap['wall'] < SURVEY_WALL or gap.get('zone', 1.) < .03 or not tag_sight_clear(arena, xy, tag):
                continue
            v = view(base, b)
            if v is not None:
                score = abs(dist - SURVEY_DIST[2]) + abs(off)*.6     # 10 deg off ~ 10 cm off the wanted distance
                out.append((score, base, [(b['tag'], v[1], v[2], v[3])]))
    return sorted(out, key=lambda c: c[0])


def far_survey_stop(arena, b, view, zones):
    """The best far_survey_candidates entry as (base, views), or None."""
    c = far_survey_candidates(arena, b, view, zones)
    return c[0][1:] if c else None


def survey_retry_base(arena, chain, zones, K, b, tried, apart=SURVEY_RETRY_APART, free=None):
    """Next survey stop for bin b at least `apart` from every base already tried (drawing frame) and, with free,
    one free(base) accepts, or None."""
    for _, base, views in far_survey_candidates(arena, b, lambda bb, bin_: best_view(chain, arena, bb, bin_, K), zones):
        if all(math.hypot(base[0] - t[0], base[1] - t[1]) >= apart for t in tried) and (free is None or free(base)):
            return base, views
    return None


def plan_survey(arena, chain, zones, K=REAL_K):
    """Where to stand and which arm views (pose, joint1 pan) show each bin tag, before anything is held.
    One stop in front of each bin (far_survey_stop); if one does not fit, the old near stops."""
    def best_view_(base, b):
        return best_view(chain, arena, base, b, K)

    middle = np.mean([b['centre'] for b in arena['bins']], axis=0)
    order = sorted(arena['bins'], key=lambda b: np.linalg.norm(b['centre'] - middle))
    stops = []
    for b in arena['bins']:
        stop = far_survey_stop(arena, b, best_view_, zones)
        if stop is None:
            stops = None
            break
        stops.append(stop)
    if stops:
        return stops
    for host in order:
        base, _, _ = G.choose_bin_pre(arena, host, zones=zones)
        views = [(b, best_view_(base, b)) for b in arena['bins']]
        if all(v is not None for _, v in views):
            return [(base, [(b['tag'], v[1], v[2], v[3]) for b, v in views])]
    stops = []
    for b in arena['bins']:
        base, _, _ = G.choose_bin_pre(arena, b, zones=zones)
        v = best_view_(base, b)
        if v is None:
            raise RuntimeError(f"tag {b['tag']}: no arm view from its own pre pose")
        stops.append((base, [(b['tag'], v[1], v[2], v[3])]))
    return stops


TAG_SETTLE = 1.0     # s after an arm move before the tag picture (the arm sways; a blurred tag is not read)
TAG_FRAMES = 3       # pictures per view until a wanted tag is read


def read_tags(robot, arena, K, path, want=None):
    """Settle, then up to TAG_FRAMES colour frames until tag `want` (or any bin tag) is read. Saves the last frame
    to path. Returns {id: map pose of that bin (x, y, opening)} and the frame's detections {id: det}."""
    import cv2
    from PIL import Image
    robot.spin(TAG_SETTLE)
    ids = {b['tag'] for b in arena['bins']}
    seen, found, rgb = {}, {}, None
    for _ in range(TAG_FRAMES):
        rgb = robot.grab_color()
        found = G.detect_tags(cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY), K, ids=ids)
        if (want in found) if want is not None else found:
            break
        robot.spin(.3)
    if rgb is not None:
        Image.fromarray(rgb).save(path, quality=90)
    pose = robot.map_pose()
    map_from_base = G.SE2(pose[2], pose[0], pose[1])
    for i, det in found.items():
        bx, by, opening, _ = G.bin_from_tag(robot.camera_T() @ det['T'], arena['bin_size'][0])
        seen[i] = map_from_base.pose((bx, by, opening))
    return seen, found


SOUND_TOPIC = '/opencr/sound'   # OpenCR buzzer, std_msgs/UInt8 (tools/opencr_sound.patch on the Pi)
SOUND_OK = 6                    # short soft "OK" chirp (OpenCR firmware from tools/opencr_firmware): a bin tag was
                                # read and used, or the item was checked in its bin (user 2026-12-13)


def tee_console(log):
    """Copy everything printed to the terminal, by this process and by the precise_dock / ros_student / detector
    children it starts, to log/console.log (fd-level tee, so child output is caught too)."""
    if getattr(tee_console, 'proc', None) is not None:
        return
    os.environ['PYTHONUNBUFFERED'] = '1'               # children write to a pipe now: keep their lines in order
    os.environ.setdefault('RCUTILS_LOGGING_BUFFERED_STREAM', '0')
    sys.stdout.flush()
    sys.stderr.flush()
    # -i: Ctrl-C reaches the whole process group; tee must outlive it, or the summary printed after the interrupt
    # hits a closed pipe and is lost (patrol-1213-212456 ended without its 'end' record).
    tee = subprocess.Popen(['tee', '-i', '-a', str(log/'console.log')], stdin=subprocess.PIPE)
    os.dup2(tee.stdin.fileno(), 1)
    os.dup2(tee.stdin.fileno(), 2)
    sys.stdout.reconfigure(line_buffering=True)
    sys.stderr.reconfigure(line_buffering=True)
    tee_console.proc = tee


def survey_bins(args, robot, arena, zones, log):
    """Find every bin by its tag before grasping (a held item can hide it). {tag: (x, y, opening) in map}."""
    T = args.T
    K = robot.s['color_info'] or REAL_K
    found = {}
    def visit(base, views, label, stem):
        # The survey arm poses reach ~9 cm past the bumper, outside Nav2's footprint: fold for every drive.
        fold = getattr(robot, 'fold_arm', None)
        if fold is not None:
            fold('접힌 자세 (주행)')
        ok, text = robot.navigate(T.pose(base), label)
        print(f'  {text}', flush=True)
        if not ok:
            ok, text = robot.navigate(T.pose(base), f'{label} (다시)')
            print(f'  {text}', flush=True)
        last = getattr(robot, 'nav_last', None) or {}
        if not ok and last.get('succeeded') and last['err'] <= BIN_NEAR[0]:
            # The views are re-aimed from where the base really stands, so a stop short of the survey pose still
            # sees the tags (patrol-1213-212456 stopped 13.2 cm off and skipped every tag).
            print(f"  확인 위치에서 {last['err']*100:.0f} cm 떨어진 자리지만 여기서 팔을 다시 겨눠 태그를 봅니다", flush=True)
            ok = True
        if not ok:
            print(f'  {label}에 못 가서 태그를 안 봅니다', flush=True)
            return
        # Re-aim from where the robot really stopped (Nav2 leaves up to 5 cm / 6 deg).
        here = T.inverse().pose(robot.map_pose())
        for tag, arm_name, q, uv in views:
            b = next(bb for bb in arena['bins'] if bb['tag'] == tag)
            v = best_view(robot.chain, arena, here, b, K)
            tag, arm_name, q, uv = (tag, *v[1:]) if v else (tag, arm_name, q, uv)
            robot.move_arm(q, 2.5, f'태그 {tag} 보기 ({arm_name}, 팔 회전 {math.degrees(q[0]):+.0f}도, 예상 화면 {uv})')
            seen, dets = read_tags(robot, arena, K, log/f'{stem}-tag{tag}.jpg', want=tag)
            for i, pose in seen.items():
                found.setdefault(i, []).append((*pose, 0., dets[i]['side_px']))

    cost_at = getattr(robot, 'cost_at', None)

    def free(base):
        c = cost_at(T.pose(base)[:2]) if cost_at is not None else None
        return c is None or c < SURVEY_COST

    for k, (base, views) in enumerate(plan_survey(arena, robot.chain, zones, K)):
        if not free(base) and len(views) == 1:
            b = next(bb for bb in arena['bins'] if bb['tag'] == views[0][0])
            alt = survey_retry_base(arena, robot.chain, zones, K, b, [], apart=0., free=free)
            if alt is not None:
                print(f"  수거함 확인 위치 {k + 1}이 Nav2 비용지도에서 막혀 있어 (비용 {cost_at(T.pose(base)[:2])}, 물품이나 "
                      f"장애물 가까이) 도면 ({alt[0][0]*1000:.0f}, {alt[0][1]*1000:.0f}) mm로 옮깁니다", flush=True)
                base, views = alt
        visit(base, views, f'수거함 확인 위치 {k + 1}', f'survey-{k + 1}')
        tried = [base]
        for tag, *_ in views:
            b = next(bb for bb in arena['bins'] if bb['tag'] == tag)
            for r in range(SURVEY_RETRIES):
                if tag in found:
                    break
                nxt = survey_retry_base(arena, robot.chain, zones, K, b, tried, free=free)
                if nxt is None:
                    break
                print(f"  태그 {tag}를 못 봐서 자리를 옮겨 다시 봅니다 ({r + 1}/{SURVEY_RETRIES})", flush=True)
                tried.append(nxt[0])
                visit(*nxt, f'수거함 확인 위치 {k + 1}-{r + 2}', f'survey-{k + 1}-{r + 2}')
    robot.move_arm(F.STOW, 3., '접힌 자세')
    bins = {}
    for b in arena['bins']:
        drawn = (*T.point(b['centre']), G.wrap(b['opening'] + T.theta))
        obs = found.get(b['tag'])
        if obs:
            o = np.array(obs)
            pose = (float(np.median(o[:, 0])), float(np.median(o[:, 1])),
                    float(math.atan2(np.median(np.sin(o[:, 2])), np.median(np.cos(o[:, 2])))))
            off = math.hypot(pose[0] - drawn[0], pose[1] - drawn[1])
            print(f"  태그 {b['tag']} ({b['item']} 수거함): 도면 위치와 {off*100:.0f} cm, "
                  f"{math.degrees(G.wrap(pose[2] - drawn[2])):+.0f}도 차이 ({len(obs)}번 봄)", flush=True)
            if off > BIN_TAG_MAX:
                print(f"    {BIN_TAG_MAX*100:.0f} cm 넘게 달라서 안 씁니다: 도면 위치를 씁니다.", flush=True)
                bins[b['item']] = dict(pose=drawn, source='drawing', tag_off_cm=round(off*100, 1))
                continue
            pose, kept = tag_heading(pose, drawn)
            if kept:
                print(f"    방향은 {math.degrees(BIN_TAG_YAW):.0f}도 넘게 달라서 도면 방향을 씁니다.", flush=True)
            bins[b['item']] = dict(pose=pose, source='tag', seen=len(obs), off_cm=round(off*100, 1))
            robot.sound(SOUND_OK)
        else:
            print(f"  태그 {b['tag']} ({b['item']} 수거함)를 못 봤습니다: 도면 위치를 씁니다.", flush=True)
            bins[b['item']] = dict(pose=drawn, source='drawing')
    mission_log(log, step='survey', bins=bins)
    return bins


BIN_TAG_MAX = .25      # m: a tag fix further than this from the estimate is refused. Was .80 for '12-10 real bins sat
                       # 54-60 cm off the drawing', but the panned survey views put the tags 55-80 cm off on 12-10 and
                       # 12-13 alike while the can bin at its drawing pose read tag 30 straight on at the release
                       # (patrol-1213-204721): far tag fixes come from the panned views, not from moved bins
BIN_TAG_RENAV = (.08, math.radians(10.))   # new pre pose this far from where the base stands -> Nav2 again
BIN_TAG_YAW = math.radians(8.)    # a tag heading further than this from the estimate keeps the estimate's heading:
                                  # from ~1 m and 30 deg off the tag yaw is noisy (real 12-13 22:24: +24 deg at 4 cm)


def tag_heading(pose, ref):
    """pose with ref's heading when the tag heading is off by more than BIN_TAG_YAW (the bins stand against the
    wall; the position from the tag is still used)."""
    if abs(G.wrap(pose[2] - ref[2])) > BIN_TAG_YAW:
        return (pose[0], pose[1], ref[2]), True
    return tuple(pose), False


def bin_from_seen(arena, T, item, seen):
    """Bin pose (x, y, opening) in map for the held item's bin from tag sightings at the bin. seen: {tag: map pose
    of that bin read from its tag}. Its own tag gives it directly ('tag'); only a neighbour's tag moves the drawing
    pose of this bin by the neighbour's offset from its drawing pose ('neighbour-tag', the bins stand in one row).
    Returns (pose, source, tag) or None."""
    b = G.bin_for(arena, item)
    if b['tag'] in seen:
        return tuple(seen[b['tag']]), 'tag', b['tag']
    for other in arena['bins']:
        if other['tag'] in seen:
            drawn = (*T.point(other['centre']), G.wrap(other['opening'] + T.theta))
            got = seen[other['tag']]
            mine = (*T.point(b['centre']), G.wrap(b['opening'] + T.theta))
            return ((mine[0] + got[0] - drawn[0], mine[1] + got[1] - drawn[1], G.wrap(mine[2] + got[2] - drawn[2])),
                    'neighbour-tag', other['tag'])
    return None


def look_bin_tag(args, robot, arena, item, bin_map, zone_dir, events):
    """At the bin's pre pose, holding the item: turn the wrist camera to the bin's tag (best_view from where the base
    really stands, the tag kept left of the held item), read every bin tag in view and return the corrected bin pose
    in map (bin_from_seen) or None. Done before every release (place_in_bin). The arm goes back to the pose it
    carried the item in."""
    T = args.T
    K = robot.s['color_info'] or REAL_K
    here = T.inverse().pose(robot.map_pose())
    b = dict(G.bin_for(arena, item))
    b.update(centre=T.inverse().point(bin_map['pose'][:2]), opening=G.wrap(bin_map['pose'][2] - T.theta))
    v = best_view(robot.chain, arena, here, b, K, held=True)
    views = []
    if v:
        q = v[2]
        views = [(v[1], q), (v[1] + ' 왼쪽', (q[0] + .12, *q[1:])), (v[1] + ' 오른쪽', (q[0] - .12, *q[1:]))]
    # No planned view (the bin is not where it was thought): look straight ahead from the survey pose.
    views.append(('survey', SURVEY))
    carry = real_arm.to_sim(np.asarray(robot.s['joints'][1], float), robot.d2)[:4]
    seen, used = {}, None
    try:
        for k, (name, q) in enumerate(views):
            robot.move_arm(q, 2., f'{item} 수거함 태그 {b["tag"]} 보기 ({name}, 팔 회전 {math.degrees(q[0]):+.0f}도)')
            got, _ = read_tags(robot, arena, K, zone_dir/f'bin-tag-{k + 1}.jpg', want=b['tag'])
            seen.update(got)
            used = name
            if b['tag'] in seen:
                break
    finally:
        robot.move_arm(carry, 2., '들고 온 자세로')
    fix = bin_from_seen(arena, T, item, seen)
    entry = dict(step='bin-tag', item=item, view=used, seen={str(k): [round(x, 3) for x in p] for k, p in seen.items()})
    if fix is None:
        print(f'  수거함 태그를 못 봤습니다: {bin_map.get("source", "drawing")} 위치로 넣습니다.', flush=True)
        mission_log(events, **entry, used=False)
        return None
    pose, source, tag = fix
    off = math.hypot(pose[0] - bin_map['pose'][0], pose[1] - bin_map['pose'][1])
    turn = math.degrees(G.wrap(pose[2] - bin_map['pose'][2]))
    ok = off <= BIN_TAG_MAX
    print(f"  태그 {tag}({'이 수거함' if source == 'tag' else '옆 수거함'})로 본 위치: 기존과 {off*100:.0f} cm, "
          f"{turn:+.0f}도 차이 -> {'고쳐서 넣습니다' if ok else f'{BIN_TAG_MAX*100:.0f} cm 넘어서 안 씁니다'}", flush=True)
    mission_log(events, **entry, used=ok, source=source, tag=tag, off_cm=round(off*100, 1), turn_deg=round(turn, 1),
                pose=[round(x, 3) for x in pose])
    if ok:
        pose, _ = tag_heading(pose, bin_map['pose'])
        robot.sound(SOUND_OK)
    return dict(pose=pose, source=source) if ok else None


RELEASE_PITCHES = (.6, .5, .4, .3, .2)    # rad wrist down, steepest first: the reach release flattens the wrist


def release_joints(r, yaw):
    """Arm joints putting the finger ends r from joint1 at the RELEASE height, turned yaw, with the steepest wrist
    pitch the R6 limits allow there (0.6 reaches 0.335 m, 0.3 reaches 0.385 m), or None."""
    from arm_pose import tip_target
    for pitch in RELEASE_PITCHES:
        q = tip_target(r, G.RELEASE[1], pitch)
        if q is not None and F.within_limits(q):
            q = np.array(q, float)
            q[0] = yaw
            return q
    return None


def guard_bins(robot, arena, T, bins_drawing):
    """Add the bins where the tags put them (drawing frame) to the lidar guard's map, next to the drawn ones: the
    real paper bin stood 15 cm off the drawing and its side wall blocked the release drive twice (patrol-1213-231046)."""
    g = getattr(robot, 'guard', None)
    if g is None or g.m is None:
        return
    base = getattr(g, 'm0', None) or g.m
    g.m0 = base
    occ, added = G.add_bins(base, dict(arena, bins=bins_drawing), T)
    g.m = dict(base, occ=occ)
    g.field = G.distance_field(g.m)
    print(f'  라이다 보호 지도에 태그로 찾은 수거함 위치를 더했습니다 (+{added} 칸)', flush=True)


BIN_NEAR = (.35, math.radians(30.))  # Nav2 'succeeded' this close to the bin pre pose: drive the rest with odometry.
BIN_START_BACKS = (.20, .15, .10)   # m straight back before Nav2 to a bin (each attempt), first that fits
                                     # NavFn (tolerance 0.5) plans to the nearest free cell when the goal is blocked;
                                     # patrol-1213-204721 stopped 20.5 cm short of the carton bin twice and the item
                                     # was carried on


def place_in_bin(args, robot, arena, item, bin_map, zones, zone_dir, events, room_map=None, held=None):
    """Carry the held item to its bin (pose found by the survey), release it, and check from a new look. Then
    reverse out along the way in (odometry trail) until room_map (the map Nav2 runs on, with the bins) leaves room
    to turn on the spot: the can bin sits behind the I1 stub, a straight reverse ran into it. held: the item's pose
    at the dock ('upright' / 'lying'); an upright item may be released from beside the bin (G.choose_bin_approach)."""
    T = args.T
    Ti = T.inverse()
    b = dict(G.bin_for(arena, item))
    b.update(centre=Ti.point(bin_map['pose'][:2]), opening=G.wrap(bin_map['pose'][2] - T.theta))
    approach = G.choose_bin_approach(arena, b, item, held, zones=zones)
    pre, final = approach['pre'], approach['final']
    if approach['side']:
        print(f"  수거함 옆에서 투입: 중심선에서 {approach['side']*100:+.0f} cm 비켜 서서 팔 {math.degrees(approach['yaw']):+.0f}도, "
              f"{approach['r']*100:.1f} cm 뻗기 (앞 자세 간격 {approach['gap']*100:.0f} cm, 물품 {held})", flush=True)
    ok, text, near = False, '', False
    trail = []
    for attempt in (1, 2):
        # Back straight out first: after a grasp the robot stands over the item's spot, often facing a wall or a box,
        # and Nav2 spun / waited there for minutes without reversing (real 12-13 22:03 and 22:35; user: 후진하면 됨).
        back = back_off(robot, getattr(args, 'room', None), BIN_START_BACKS, f'{item} 수거함으로 가기 전')
        if back:
            mission_log(events, step='bin-back', item=item, attempt=attempt, back=round(back, 3))
        ok, text = robot.navigate(T.pose(pre), f'{item} 수거함 앞', trail=trail)
        print(f'  {text}', flush=True)
        if ok:
            break
        last = getattr(robot, 'nav_last', None) or {}
        if last.get('succeeded') and last['err'] <= BIN_NEAR[0] and last['yaw'] <= BIN_NEAR[1]:
            print(f"  Nav2가 수거함 앞 {last['err']*100:.0f} cm 전에서 멈췄습니다 (목표 자리가 막혔을 수 있음): "
                  '남은 거리는 코드 주행(라이다 보호)으로 갑니다', flush=True)
            ok = near = True
            break
    mission_log(events, step='nav-bin', item=item, ok=ok, near=near, detail=text, bin=bin_map, held=held,
                side=round(approach['side'], 3), gap=round(approach['gap'], 3), arm_yaw=round(approach['yaw'], 3))
    if not ok:
        return dict(placed=False, reason='nav')
    robot.wait_data()
    # Always read the tag again here, even when the bin pose came from a tag: that pose holds the AMCL error of the
    # moment it was read (survey ~1 m away), the release drive the AMCL error of now, and the two differed by ~12 cm
    # at the PET bin (patrol-1213-230308: released past the bin's side wall). Read from here both errors are the same.
    if getattr(args, 'bin_tag', True):
        fix = look_bin_tag(args, robot, arena, item, bin_map, zone_dir, events)
        if fix is not None:
            b.update(centre=Ti.point(fix['pose'][:2]), opening=G.wrap(fix['pose'][2] - T.theta))
            try:
                approach = G.choose_bin_approach(arena, b, item, held, zones=zones)
            except RuntimeError as exc:
                print(f'  태그 위치로는 투입 자세가 없습니다 ({exc}): 기존 위치로 넣습니다.', flush=True)
                b.update(centre=Ti.point(bin_map['pose'][:2]), opening=G.wrap(bin_map['pose'][2] - T.theta))
            else:
                bin_map = dict(bin_map, pose=tuple(fix['pose']), source=fix['source'])
                if getattr(args, 'bins_drawing', None):
                    args.bins_drawing = [dict(bb, centre=b['centre'], opening=b['opening']) if bb['item'] == item else bb
                                         for bb in args.bins_drawing]
                    guard_bins(robot, arena, T, args.bins_drawing)
                pre, final = approach['pre'], approach['final']
                import precise_dock as PD
                f_, l_, t_ = PD.relative(T.pose(pre), robot.map_pose())
                if math.hypot(f_, l_) > BIN_TAG_RENAV[0] or abs(t_) > BIN_TAG_RENAV[1]:
                    ok, text = robot.navigate(T.pose(pre), f'{item} 수거함 앞 (태그로 고친 위치)', trail=trail)
                    print(f'  {text}', flush=True)
                    if not ok:
                        return dict(placed=False, reason='nav')
                    robot.wait_data()
    G.trail_add(trail, robot.s['odom'][1], step=0.)
    keep = len(trail) - 1                     # the Nav2 arrival: reverse at least back to here
    bin_odom = robot.odom_from_map(bin_map['pose'])   # kept for the reach release and the check look
    release = None
    # The last stretch is a straight odometry drive to the release pose (AMCL map pose -> odom), arm still folded.
    try:
        robot.go_odom(robot.odom_from_map(T.pose(final)), '수거함 투입 위치', trail=trail)
    except RuntimeError as exc:     # lidar guard (Blocked) or a drive timeout: not at the bin, the item is still held
        # Stretch the arm from where the base stopped (user 2026-12-13: 대충 접근해서 팔을 쭉 뻗어 넣기).
        odom = robot.s['odom'][1]
        rel = G.SE2(odom[2], odom[0], odom[1]).inverse().pose(bin_odom)
        drop = G.reach_drop(arena, rel, item, held)
        release = release_joints(*drop) if drop else None
        if release is None:
            print(f'  수거함 투입 위치로 못 감 ({exc}): 여기서는 팔이 수거함 안에 안 닿습니다 '
                  f'(수거함 중심이 1번 관절에서 {math.hypot(rel[0] - G.JOINT1_X, rel[1])*100:.0f} cm)', flush=True)
            mission_log(events, step='bin-final', item=item, ok=False, detail=str(exc))
            leave_bin(args, robot, trail, keep, room_map, item, events)
            return dict(placed=False, reason='blocked')
        print(f'  수거함 투입 위치로 못 감 ({exc}): 여기서 팔을 {drop[0]*100:.0f} cm 뻗어 '
              f'({math.degrees(drop[1]):+.0f}도) 넣습니다', flush=True)
        mission_log(events, step='bin-final', item=item, ok=False, reach=True, detail=str(exc),
                    r=round(drop[0], 3), yaw=round(drop[1], 3))
    G.trail_add(trail, robot.s['odom'][1], step=0.)
    if release is None:
        from arm_pose import tip_target
        release = tip_target(approach['r'], G.RELEASE[1], G.RELEASE[2])
        release[0] = approach['yaw']
    robot.move_arm(release, 4., '수거함 위 놓기 자세')
    robot.open_gripper('놓기')
    robot.spin(1.)
    try:
        trail, _ = robot.retrace(trail, '확인을 위해 들어온 길로 뒤로', back=CHECK_BACK)
    except RuntimeError as exc:     # lidar guard (Blocked) or a drive timeout: the item is in, check from here
        print(f'  확인하려고 물러나다 멈춤 ({exc}): 이 자리에서 확인합니다', flush=True)
        mission_log(events, step='bin-check-back', item=item, how='blocked', detail=str(exc))
    robot.move_arm(F.LOOK, 3., '수거함 보기 자세')
    # Completion check from a new look: something inside the bin + gripper open.
    robot.spin(.5)
    rgb = robot.grab_color()
    depth = robot.grab_depth()
    K = robot.s['depth_info'] or robot.s['color_info']
    T_cam = robot.camera_T()
    import cv2
    from PIL import Image
    found = G.detect_tags(cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY), robot.s['color_info'], ids={b['tag']})
    tag_pose = None
    if b['tag'] in found:
        bx, by, opening, _ = G.bin_from_tag(T_cam @ found[b['tag']]['T'], arena['bin_size'][0])
        check_bin, check_src = (bx, by, opening), 'tag'
        # Second tag read (after the survey at the start): the bin pose for the next item of this kind.
        pose = robot.map_pose()
        tag_pose = G.SE2(pose[2], pose[0], pose[1]).pose(check_bin)
        if math.hypot(tag_pose[0] - bin_map['pose'][0], tag_pose[1] - bin_map['pose'][1]) > BIN_TAG_MAX:
            tag_pose = None
        else:
            tag_pose, _ = tag_heading(tag_pose, bin_map['pose'])
    else:
        odom = robot.s['odom'][1]
        check_bin, check_src = G.SE2(odom[2], odom[0], odom[1]).inverse().pose(bin_odom), 'odom'
    pts = G.depth_points(depth, K, T_cam)
    inside, info = G.item_in_bin(pts, check_bin, arena['bin_size'])
    gpos, _ = robot.gripper_state(.5)
    released = gpos > F.GRIP_OPEN - .006
    Image.fromarray(rgb).save(zone_dir/'bin-check.jpg', quality=90)
    np.savez_compressed(zone_dir/'bin-check.npz', depth=depth, rgb=rgb, K=np.array(K), T_cam=T_cam,
                        bin=np.array(check_bin), q=robot.s['joints'][1])
    verdict = bool(inside and released)
    print(f"  완료 판정({check_src}): 수거함 안 {info} / 그리퍼 {gpos*1000:+.1f} mm -> "
          f"{'완료' if verdict else '확인 실패'}  사진 {zone_dir/'bin-check.jpg'}", flush=True)
    mission_log(events, step='bin', item=item, check_source=check_src, inside=info,
                gripper_mm=round(gpos*1000, 1), complete=verdict)
    if verdict:
        robot.sound(SOUND_OK)
    robot.move_arm(F.STOW, 3., '접힌 자세')
    leave_bin(args, robot, trail, keep, room_map, item, events)
    out = dict(placed=True, complete=verdict, inside=info, check_source=check_src)
    if tag_pose is not None:
        out['tag_pose'] = [round(float(v), 4) for v in tag_pose]
    return out


def place_or_stop(args, robot, arena, item, bins, zones, zone_dir, events, room_map=None, held=None):
    """place_in_bin, then keep bins[item] at the pose the tag check read. When the item could not be brought to its
    bin: interactive, ask to try again (once); otherwise stop the mission (KeyboardInterrupt) instead of searching on
    with the item in the fingers (patrol-1213-204721). Returns place_in_bin's result."""
    for attempt in (1, 2):
        res = place_in_bin(args, robot, arena, item, bins[item], zones, zone_dir, events, room_map=room_map, held=held)
        if res.get('tag_pose'):
            old = bins[item]['pose']
            bins[item] = dict(bins[item], pose=tuple(res['tag_pose']), source='tag-after')
            print(f"  {item} 수거함 위치를 넣은 뒤 본 태그로 갱신 ({math.hypot(res['tag_pose'][0] - old[0], res['tag_pose'][1] - old[1])*100:.0f} cm 이동)",
                  flush=True)
            mission_log(events, step='bin-update', item=item, pose=res['tag_pose'], source='tag-after')
        if res.get('placed'):
            return res
        print(f"  {item}을(를) 수거함에 못 넣었습니다 ({res.get('reason')}). 물품을 들고 있습니다.", flush=True)
        if attempt == 2 or args.auto:
            break
        answer = ask('Enter=수거함에 다시 가기, q=끝내기 > ').strip().lower()
        if answer == 'q':
            break
    mission_log(events, step='bin-failed', item=item, reason=res.get('reason'))
    print('  물품을 든 채로 다른 물품을 찾지 않도록 미션을 멈춥니다. 물품을 손으로 수거함에 넣어 주세요.', flush=True)
    raise HeldItem(item, res)


class HeldItem(KeyboardInterrupt):
    """The item could not be placed and is still in the fingers: ends the mission like Ctrl-C (summary kept)."""

    def __init__(self, item, result):
        super().__init__(f'{item} held')
        self.item, self.result = item, result


def leave_bin(args, robot, trail, keep, room_map, item, events):
    """Reverse out of the bin along the way in (odometry trail) until room_map leaves room to turn on the spot; with
    no way in, straight back (back_off: walls, bins and floor items behind). A stop on the way (lidar guard Blocked:
    2026-12-10 21:17 an upright PET 25 cm behind the footprint; a drive timeout) ends the reverse there and the next
    Nav2 goal takes over: the item is already in its bin, the mission goes on."""
    turn_ok = None
    if room_map is not None:
        field, map_T_odom = G.distance_field(room_map), robot.map_T_odom()
        turn_ok = lambda p: G.turn_room(room_map, field, map_T_odom.point(p[:2]))   # noqa: E731
    start = robot.s['odom'][1]
    try:
        if len(trail) > 1:
            _, detail = robot.retrace(trail, '들어온 길로 수거함에서 빠져나오기', keep=min(keep, len(trail) - 1),
                                      room=turn_ok)
            how = 'retrace'
        else:
            room_ = None if room_map is None else room(room_map, room_items(getattr(args, 'room', None)))
            back = back_off(robot, room_, (CLEAR_BACK, .10, .05), '수거함에서', catch=False)
            how, detail = 'straight', f'{back*100:.0f} cm 뒤로'
    except RuntimeError as exc:     # lidar guard (Blocked) or a drive timeout
        print(f'  수거함에서 물러나다 멈춤 ({exc}): 이 자리에서 다음 주행으로 넘어갑니다', flush=True)
        how, detail = 'blocked', str(exc)
    end = robot.s['odom'][1]
    mission_log(events, step='bin-leave', item=item, how=how, detail=detail,
                moved=round(float(np.hypot(*(end[:2] - start[:2]))), 3))


def cmd_run(args):
    arena = G.load_arena(args.arena)
    args.T, meta = load_frame(args.frame)
    args.checkpoint = args.checkpoint or CKPT[args.student]
    if not args.checkpoint.exists():
        raise SystemExit(f'체크포인트 없음: {args.checkpoint}')
    order = args.zones or [z['name'] for z in arena['zones']]
    zones = {z['name']: z for z in arena['zones']}
    unknown = [n for n in order if n not in zones]
    if unknown:
        raise SystemExit(f'모르는 구역: {unknown} (arena: {list(zones)})')
    log = args.log or RUNS/('mission-' + datetime.now().strftime('%m%d-%H%M%S'))
    log.mkdir(parents=True, exist_ok=False)
    tee_console(log)
    print(f'기록: {log}\n도면 -> 지도: {args.T} (calibrate {meta["when"]}, 벽 겹침 {meta["wall_coverage"]*100:.0f} %)')
    mission_log(log, step='start', student=args.student, checkpoint=str(args.checkpoint), zones=order, frame=meta)
    robot = Robot(args)
    results = {}
    t0 = time.monotonic()
    searcher = None
    try:
        robot.wait_data()
        if args.initial_pose:
            robot.set_initial_pose(args.T.pose(arena['start']))
            robot.spin(2.)
        pose = robot.wait_map_pose(START_WAIT)
        start = args.T.pose(arena['start'])
        print(f'현재 지도 위치 ({pose[0]:+.2f}, {pose[1]:+.2f}) m {math.degrees(pose[2]):+.0f}도 / 출발점과 '
              f'{np.linalg.norm(pose[:2] - start[:2])*100:.0f} cm', flush=True)
        robot.open_gripper()
        robot.move_arm(F.STOW, 3., '접힌 자세 (주행)', answer=START_WAIT)
        remaining = list(arena['zones'])      # items still on the floor: every pose keeps clear of them
        grid = G.load_map(meta['map'])
        nav_grid = G.load_map(BINS_MAP) if BINS_MAP.exists() else grid    # walls + bins: room to turn after a drop
        robot.enable_guard(BINS_MAP if BINS_MAP.exists() else meta['map'])
        robot.set_keepout(grid, arena, args.T, remaining, '시작')
        if args.survey:
            print('\n== 수거함 확인: 물품을 들기 전에 태그로 수거함 위치와 종류를 찾습니다', flush=True)
            bins = survey_bins(args, robot, arena, remaining, log)
        else:
            bins = {b['item']: dict(pose=(*args.T.point(b['centre']), G.wrap(b['opening'] + args.T.theta)),
                                    source='drawing') for b in arena['bins']}
        Ti = args.T.inverse()      # bins where they really are (drawing frame), for the "never pick from a bin" check
        args.bins_drawing = [dict(b, centre=Ti.point(bins[b['item']]['pose'][:2]),
                                  opening=G.wrap(bins[b['item']]['pose'][2] - args.T.theta)) for b in arena['bins']]
        guard_bins(robot, arena, args.T, args.bins_drawing)
        # Search after a zone fails twice (zone_search): patrol stops, items found, Nav2 keepout discs on them.
        import patrol as P
        from types import SimpleNamespace
        plan = P.plan_stops(nav_grid, start[:2], avoid=[args.T.point(z['centre']) for z in arena['zones']])
        known = []
        current = dict(zone=None)
        corners = [(a*arena['zone_size']/2, b*arena['zone_size']/2) for a in (-1, 0, 1) for b in (-1, 0, 1)]

        def floor_items():
            """Items on the floor for the back-off checks (back_off): those found, and the zones still to do but the
            one being worked on (centre, corners and edge middles of the square: its item lies anywhere in it)."""
            return P.keepout_points(known) + [args.T.point(np.asarray(z['centre']) + o) for z in remaining
                                              if z is not current['zone'] for o in corners]

        args.room = dict(m=nav_grid, field=plan['field'], floor=plan['floor'], items=floor_items)     # back_off checks

        def keepout(label, extra=()):
            robot.set_keepout(grid, arena, args.T, [z for z in remaining if z is not current['zone']], label,
                              items=P.keepout_points(known) + [np.asarray(e, float) for e in extra])

        searcher = SimpleNamespace(args=args, robot=robot, arena=arena, m=nav_grid, plan=plan, known=known, bins=bins,
                                   refuse=lambda xy: P.bin_refusal(arena, args.bins_drawing, Ti.point(xy)), log=log,
                                   detector=None, keepout=keepout, stops_used=set(),
                                   zone_centre=lambda n: args.T.point(zones[n]['centre']))
        for name in order:
            zone = zones[name]
            others = [z for z in remaining if z is not zone]
            look, gaps = G.choose_look(arena, zone, others)
            zone = dict(zone, look_map=args.T.pose(look), centre_map=args.T.point(zone['centre']))
            zone_dir = log/name
            zone_dir.mkdir()
            print(f"\n== {name}: 관찰 위치 도면 ({look[0]*1000:.0f}, {look[1]*1000:.0f}) mm {math.degrees(look[2]):+.0f}도, "
                  'gaps ' + ', '.join(f'{k} {v*100:.0f} cm' for k, v in gaps.items()), flush=True)
            if not args.auto:
                if ask('Enter=진행, s=이 구역 건너뛰기, q=끝내기 > ').strip().lower() in ('s', 'q'):
                    results[name] = dict(skipped=True)
                    continue
            current['zone'] = zones[name]
            keepout(f'{name} 가는 중')
            ok, text = robot.navigate(zone['look_map'], f'{name} 관찰 위치')
            print(f'  {text}', flush=True)
            if not ok:
                ok, text = robot.navigate(zone['look_map'], f'{name} 관찰 위치 (다시)')
                print(f'  {text}', flush=True)
            mission_log(log, step='nav-zone', zone=name, ok=ok, detail=text)
            if not ok:
                results[name] = dict(reason='nav')
                continue
            record = grasp_zone(args, robot, arena, zone, zone_dir, log)
            if record is None:
                robot.move_arm(F.STOW, 3., '접힌 자세')
                # Do not give up the zone (user, 2026-12-10): look round here, then from a new patrol stop.
                print(f'\n== {name}: 두 번 다 못 집었습니다. 둘러보고 다시 찾습니다', flush=True)
                if args.detector and searcher.detector is None:
                    import item_detector as DT
                    searcher.detector = DT.Client(args.detector_weights)
                    print(f'탐지기: {args.detector_weights} ({searcher.detector.device})', flush=True)
                got = zone_search(searcher, name, zone_dir)
                results[name] = dict(reason='grasp', search=got, complete=got['complete'])
                if got['collected'] and zones[name] in remaining:
                    remaining.remove(zones[name])
                continue
            remaining.remove(zones[name])
            try:
                res = place_or_stop(args, robot, arena, record['item'], bins, remaining, zone_dir, log,
                                    room_map=nav_grid, held=(record.get('est') or {}).get('pose'))
            except HeldItem as exc:
                results[name] = dict(item=record['item'], **exc.result)
                raise
            results[name] = dict(item=record['item'], **res)
        if args.return_home:
            ok, text = robot.navigate(args.T.pose(arena['start']), '출발점')
            print(f'  {text}', flush=True)
    except KeyboardInterrupt:
        print('\n중단했습니다.', flush=True)
    except Exception as exc:     # noqa: BLE001 -- any crash still gets logged and summarised
        import traceback
        print(f'중단: {type(exc).__name__}: {exc}', file=sys.stderr, flush=True)
        traceback.print_exc()
        mission_log(log, step='error', error=f'{type(exc).__name__}: {exc}', trace=traceback.format_exc()[-2000:])
    finally:
        if searcher is not None and searcher.detector is not None:
            searcher.detector.close()
        robot.close()
    done = sum(1 for r in results.values() if r.get('complete'))
    print(f'\n== 결과 ({(time.monotonic() - t0)/60:.1f}분): 완료 {done}/{len(order)}')
    for name in order:
        print(f'  {name}: {results.get(name, "시작 안 함")}')
    mission_log(log, step='end', results=results, minutes=round((time.monotonic() - t0)/60, 1))
    (log/'summary.json').write_text(json.dumps(results, ensure_ascii=False, indent=2))


# ---------------------------------------------------------------- patrol
JPEG_PARAM = 'camera.color.image_raw.compressed.jpeg_quality'
PATROL_JPEG = 60     # 95 after a bringup restart: ~140 KB colour frames that crowd odometry off the Wi-Fi


class CollectNow(Exception):
    """scan_stop: the user wants an item just seen collected now; scan_round collects it and goes on with the round."""


def ask_item(t):
    """Ask about an item the moment the look round sees it (user, 2026-12-10: not after all nine headings).
    'now': collect it now, then back to the round for the headings left; 'later': after the round; 'skip'."""
    import patrol as P
    answer = ask(f"  -> 새 물품 #{t['id']} {P.label(t)} {t['dist']:.2f} m: "
                   'Enter=지금 집으러 가기, l=다 둘러본 뒤에, s=건너뛰기, q=끝내기 > ').strip().lower()
    if answer == 'q':
        raise KeyboardInterrupt
    if answer == 's':
        t['state'] = 'skipped'
        return 'skip'
    t['approved'] = True             # collect_item does not ask again
    if answer == 'l':
        return 'later'
    t['now'] = True
    return 'now'


def scan_round(scan, collect_now, back, where, known):
    """A full look round that stops for every item the user wants now. scan(progress): scan_stop with that progress
    dict; collect_now(): collect the items marked 'now'; back(): Nav2 to where the round was, True if it got there.
    Returns the new entries of the whole round."""
    import patrol as P
    progress, new = {}, []
    while True:
        new += scan(progress)
        if progress.get('done', True):
            return new
        collect_now()
        left = P.SCAN_HEADINGS - len(progress['seen'])
        if not left and not P.relook_targets(progress['partial'], known):
            return new
        print(f'\n== {where}: 둘러보던 자리로 돌아가 남은 {left}방향을 마저 봅니다', flush=True)
        if not back():
            print('  둘러보던 자리로 못 돌아가 남은 방향은 건너뜁니다', flush=True)
            return new


def scan_stop(robot, m, plan, known, refuse, out_dir, events, where, detector=None, focus=None, far_out=None,
              ask=None, progress=None, far_now=None):
    """Scan pose, turn on the spot in SCAN_HEADINGS steps, one colour + depth frame each; fold what is seen into
    `known`. Every turn is checked first against what the camera saw standing next to the robot (boxes, walls): a
    blocked turn to the left sends the scan back round to the right. Candidates seen only in part (image edge,
    behind the fingers) get a second look with the robot turned to them. Returns the new entries.
    detector: item_detector.Client; its masks name the depth clusters (patrol.scan_view). focus: map point (an
    item the Pi camera spotted while driving): one look turned to it instead of the full round. far_out: list that
    gets the sure detections beyond the size range (patrol.scan_view 'far', on the floor and off the walls / bins).
    ask(entry) -> 'now' / 'later' / 'skip': asked for each new item right after the look that found it; 'now' stops the
    round (progress['done'] False) with what it needs to go on later from the same progress dict (scan_round).
    far_now(far detections) -> True: a far detection worth a look stops the round the same way (user 2026-12-13:
    go to what is found at once, not after the nine headings)."""
    import patrol as P
    import precise_dock as PD
    from PIL import Image
    out_dir.mkdir(parents=True, exist_ok=True)
    robot.move_arm(P.SCAN_ARM, 3., '찾기 자세 (그리퍼 위, 카메라 36도 아래)')
    before = robot.camera_param(PD.FORMAT_PARAM, 'png')
    state = progress if progress is not None else {}
    state['done'] = True
    new, partial = [], state.setdefault('partial', [])
    obstacles = np.zeros((0, 2))       # odom frame: stays put relative to the robot while it turns on the spot
    shots = state.setdefault('shots', [0])     # view numbers go on after a break (scan_round)

    def to_odom(pose_map, pts):
        """Points (map frame) seen at map pose pose_map, in the odom frame of the same instant."""
        T = real_arm.planar(*robot.s['odom'][1]) @ np.linalg.inv(real_arm.planar(*pose_map))
        q = np.c_[pts, np.zeros(len(pts)), np.ones(len(pts))] @ T.T
        return q[:, :2]

    def to_map(pts):
        """Points in the odom frame, in the map frame now (kept over a break: odom drifts while collecting)."""
        T = real_arm.planar(*robot.wait_map_pose(5.)) @ np.linalg.inv(real_arm.planar(*robot.s['odom'][1]))
        q = np.c_[pts, np.zeros(len(pts)), np.ones(len(pts))] @ T.T
        return q[:, :2]

    def look(note):
        nonlocal obstacles
        shots[0] += 1
        robot.spin(P.SETTLE_S)
        for _ in range(3):
            depth = robot.grab_depth(count=3, switch=False, steady=P.STEADY_M)
            if robot.depth_moving < P.STEADY_FRAC:
                break
            robot.spin(.5)               # the arm still swings
        rgb = robot.grab_color()
        pose = robot.wait_map_pose(5.)
        K = robot.s['depth_info'] or robot.s['color_info'] or REAL_K
        T_cam = real_arm.planar(*pose) @ robot.camera_T()
        tag = f'view{shots[0]}'
        Image.fromarray(rgb).save(out_dir/f'{tag}.jpg', quality=90)
        found = None
        if detector is not None:
            try:
                found = detector.detect(out_dir/f'{tag}.jpg', draw=out_dir/f'{tag}_det.jpg')
            except Exception as exc:     # noqa: BLE001 -- the size / colour rules still work without it
                print(f'  탐지기 오류 (크기·색 규칙으로 계속): {exc}', flush=True)
        view = P.scan_view(depth, rgb, K, T_cam, pose, detections=found)
        if len(view['obstacles']):
            obstacles = np.concatenate([obstacles, to_odom(pose, view['obstacles'])])
        kept, off = P.screen(view['items'], m, plan['field'], plan['floor'], refuse)
        np.savez_compressed(out_dir/f'{tag}.npz', depth=np.round(depth*1000).astype(np.uint16), rgb=rgb,
                            K=np.array(K), T_cam=T_cam, pose=pose, q=robot.s['joints'][1],
                            obstacles=view['obstacles'])
        lines, fresh_here = [], []
        for it in kept:
            fresh = P.merge(known, [it])
            new.extend(fresh)
            fresh_here.extend(fresh)
            lines.append(f"찾음 {P.label(it)} {it['dist']:.2f} m" + (f" (새 물품 #{fresh[0]['id']})" if fresh else ' (이미 본 것)'))
        far_kept, far_off = P.screen(view['far'], m, plan['field'], plan['floor'], refuse)
        if far_out is not None:
            far_out.extend(far_kept)
        go_far = bool(far_kept) and far_now is not None and progress is not None and far_now(far_kept)
        lines += [f"멀리 탐지 {f['name']} {f['conf']:.2f} {f['dist']:.2f} m"
                  + ((' (지금 가까이 가서 봄)' if go_far else ' (나중에 가까이 가서 봄)') if far_out is not None else '')
                  for f in far_kept]
        ignored = view['ignored'] + off + [dict(f, reason=f"멀리 탐지 {f['name']}: {f['reason']}") for f in far_off]
        partial.extend(ig for ig in view['ignored'] if ig.get('partial'))
        lines += [f"무시 {ig['reason']} {ig['dist']:.2f} m" for ig in ignored]
        near = np.hypot(*(view['obstacles'] - pose[:2]).T).min() if len(view['obstacles']) else None
        print(f"  [{where} {note}] " + ('; '.join(lines) if lines else '없음')
              + (f"  (가장 가까운 장애물 {near:.2f} m)" if near is not None and near < .5 else ''), flush=True)
        if robot.depth_moving >= P.STEADY_FRAC:
            print(f'    (카메라가 덜 멈춤: 깊이 {robot.depth_moving*100:.0f} % 흔들림)', flush=True)
        mission_log(events, step='scan', where=where, view=shots[0], note=note, pose=[round(float(v), 3) for v in pose],
                    floor=view['level'], moving=round(robot.depth_moving, 3),
                    detector=None if found is None else [dict(name=d['name'], conf=round(d['conf'], 3)) for d in found],
                    items=[dict(item=it['item'], pose=it['pose'], dist=round(it['dist'], 2),
                                xy=[round(float(v), 3) for v in it['centre']]) for it in kept],
                    far=[dict(name=f['name'], conf=f['conf'], dist=round(f['dist'], 2), source=f['source'],
                              xy=[round(float(v), 3) for v in f['centre']]) for f in far_kept],
                    ignored=[dict(reason=ig['reason'], dist=round(ig['dist'], 2),
                                  xy=[round(float(v), 3) for v in ig['centre']]) for ig in ignored])
        if ask is not None and fresh_here:
            answers = [ask(t) for t in fresh_here]
            mission_log(events, step='ask', where=where, view=shots[0],
                        answers=[dict(id=t['id'], answer=a) for t, a in zip(fresh_here, answers)])
            if 'now' in answers:
                raise CollectNow
        if go_far:
            raise CollectNow

    def turn(angle, label):
        """Turn on the spot unless that sweeps the robot into something seen. True if it turned."""
        ok, gap = P.turn_clear(robot.s['odom'][1], angle, obstacles)
        if not ok:
            print(f'  {label} {math.degrees(angle):+.0f}도: 돌면 장애물과 {gap*100:.0f} cm까지 붙어서 돌지 않음', flush=True)
            mission_log(events, step='turn-blocked', where=where, angle=round(math.degrees(angle)), gap=round(gap, 3))
            return False
        robot.turn_by(angle, label)
        return True

    def unblock(h0, seen, n, step):
        """Both turn directions blocked: drive a few cm straight (patrol.unblock_shift) and look at the headings
        left (h0 + i*step in the odom frame), nearest turn first. Adds to `seen`."""
        missing = [i for i in range(n) if i not in seen]
        odom = robot.s['odom'][1]
        first = min(missing, key=lambda i: abs(G.wrap(h0 + i*step - odom[2])))
        pose_map = robot.wait_map_pose(5.)

        items = P.keepout_points(known)

        def map_ok(d):
            """The floor the shift moves onto keeps clear of the map walls / bins and the items seen (below the lidar)."""
            return P.drive_gap(pose_map, d, m, plan['field'], plan['floor'], items) >= P.UNBLOCK_WALL

        d = P.unblock_shift(odom, G.wrap(h0 + first*step - odom[2]), obstacles, map_ok)
        mission_log(events, step='scan-shift', where=where, missing=len(missing),
                    shift=None if d is None else round(d, 3))
        if d is None:
            print(f'  앞뒤로 {max(abs(s) for s in P.UNBLOCK_SHIFTS)*100:.0f} cm 안에서는 남은 방향으로 돌 자리가 없음',
                  flush=True)
            return
        try:
            robot.straight(d, f"남은 {len(missing)}방향을 보려고 {'뒤로' if d < 0 else '앞으로'} {abs(d)*100:.0f} cm")
        except Exception as exc:     # noqa: BLE001 -- lidar guard (Blocked) or a drive timeout: keep what was seen
            print(f'  이동 못 함 ({exc}): 남은 방향은 건너뜁니다', flush=True)
            return
        look_rest(h0, seen, n, step, '옮긴 뒤', give_up=True)

    def look_rest(h0, seen, n, step, note, give_up):
        """Turn to and look at the headings not seen yet (h0 + i*step, odom frame), nearest first. A blocked turn
        ends it (give_up) or moves on to the next heading."""
        missing = [i for i in range(n) if i not in seen]
        while missing:
            heading = robot.s['odom'][1][2]
            i = min(missing, key=lambda j: abs(G.wrap(h0 + j*step - heading)))
            missing.remove(i)
            angle = G.wrap(h0 + i*step - heading)
            if abs(angle) > math.radians(3.) and not turn(angle, '남은 방향으로'):
                if give_up:
                    break
                continue
            seen.add(i)
            look(f'보기 {len(seen)}/{n} ({note})')

    n = P.SCAN_HEADINGS
    step = math.tau/n
    try:
        if focus is not None:
            pose = robot.wait_map_pose(5.)
            K = robot.s['depth_info'] or robot.s['color_info'] or REAL_K
            angle = G.wrap(P.relook_heading(pose, focus, K) - pose[2])
            if abs(angle) > math.radians(8.):
                look('탐지한 쪽 보기 전 (주변 장애물 확인)')
                if not turn(angle, 'Pi 카메라가 찾은 물품 쪽으로'):
                    print('  물품 쪽으로 돌 수 없어 지금 본 것만 씁니다', flush=True)
                    angle = None
            if angle is not None:
                look('Pi 카메라가 찾은 물품 보기')
        elif 'seen' in state:
            # back after collecting an item the user wanted at once: the headings left, from the same map headings
            seen = state['seen']
            pose_map = robot.wait_map_pose(5.)
            h0 = G.wrap(state['h0_map'] - pose_map[2] + robot.s['odom'][1][2])
            obstacles = to_odom(pose_map, state['obstacles_map'])
            look_rest(h0, seen, n, step, '이어서', give_up=False)
            if len(seen) < n:
                unblock(h0, seen, n, step)
            if len(seen) < n:
                print(f'  장애물 때문에 {n - len(seen)}방향은 못 봤습니다', flush=True)
        else:
            h0 = robot.s['odom'][1][2]
            state['h0_map'] = robot.wait_map_pose(5.)[2]
            seen, k = state.setdefault('seen', {0}), 0
            look(f'보기 1/{n}')
            while k + 1 < n and turn(step, '둘러보기 회전'):
                k += 1
                seen.add(k)
                look(f'보기 {k + 1}/{n}')
            if len(seen) < n:
                # left is blocked: back to the first heading (already swept) and go on round to the right
                if k == 0 or turn(-k*step, '처음 방향으로'):
                    j = 0
                    while (j - 1) % n not in seen and turn(-step, '둘러보기 회전 (오른쪽)'):
                        j -= 1
                        seen.add(j % n)
                        look(f'보기 {len(seen)}/{n} (오른쪽)')
                if len(seen) < n:
                    unblock(h0, seen, n, step)
                if len(seen) < n:
                    print(f'  장애물 때문에 {n - len(seen)}방향은 못 봤습니다', flush=True)
        for c in P.relook_targets(partial, known):
            pose = robot.wait_map_pose(5.)
            K = robot.s['depth_info'] or robot.s['color_info'] or REAL_K
            angle = G.wrap(P.relook_heading(pose, c['centre'], K) - pose[2])
            if abs(angle) > math.radians(3.) and not turn(angle, '일부만 보인 것 다시 보기'):
                continue
            look(f"다시 보기 ({c['reason']} {c['dist']:.2f} m)")
    except CollectNow:
        state['done'] = False
        state['obstacles_map'] = to_map(obstacles)
        print(f"  둘러보기를 멈추고 물품부터 집습니다 ({len(state.get('seen', ()))}/{n}방향 봄)", flush=True)
    finally:
        if before and before != 'png':
            robot.camera_param(PD.FORMAT_PARAM, before)
        robot.move_arm(F.STOW, 3., '접힌 자세 (주행)')
    return new


def far_look(robot, m, plan, known, refuse, out_dir, events, where, detector, xy):
    """Look at a far detection turned to it; while it is still a far detection there (Nav2 stops up to STOP_TOL short;
    2026-12-10 the can stayed 0.84-0.91 m off and was never collected), turn to it, drive straight on to FAR_LOOK
    (patrol.closer_drive) and look again, up to CLOSER_MAX times. Returns the new entries."""
    import patrol as P
    xy = np.asarray(xy, float)
    new = []
    for k in range(P.CLOSER_MAX + 1):
        far = []
        new += scan_stop(robot, m, plan, known, refuse, out_dir if not k else out_dir.with_name(f'{out_dir.name}-closer{k}'),
                         events, where if not k else f'{where} (더 다가가서)', detector=detector, focus=xy, far_out=far)
        if any(t['state'] in ('pending', 'failed') and np.linalg.norm(t['centre'] - xy) < P.FAR_SAME for t in known):
            break                    # an item now, on the list to collect
        still = [f for f in far if np.linalg.norm(np.asarray(f['centre'], float) - xy) < P.FAR_SAME]
        if not still or k == P.CLOSER_MAX:
            break
        f = min(still, key=lambda e: e['dist'])
        xy = np.asarray(f['centre'], float)
        others = [t['centre'] for t in known if t['state'] != 'collected' and np.linalg.norm(t['centre'] - xy) > P.FAR_SAME]
        look = P.FAR_LOOK if f['dist'] > P.FAR_LOOK + .05 else P.FAR_NEAR
        move = P.closer_drive(robot.map_pose(), xy, m, plan['field'], plan['floor'], others, distance=look)
        mission_log(events, step='far-closer', where=where, name=f['name'], dist=round(f['dist'], 3),
                    xy=[round(float(v), 3) for v in xy], move=None if move is None else [round(float(v), 3) for v in move])
        if move is None:
            print(f"  {f['name']}이(가) 아직 멀리 보이는데 ({f['dist']:.2f} m) 더 다가갈 자리가 없습니다", flush=True)
            break
        turn, d = move
        print(f"  {f['name']}이(가) 아직 멀리 보임 ({f['dist']:.2f} m): {d*100:.0f} cm 더 다가가서 다시 봅니다", flush=True)
        try:
            if abs(turn) > math.radians(3.):
                robot.turn_by(turn, '멀리 탐지한 물품 쪽으로')
            robot.straight(d, '멀리 탐지한 물품에 더 다가가기')
        except Exception as exc:     # noqa: BLE001 -- lidar guard (Blocked) or a drive timeout: keep what was seen
            print(f'  이동 못 함 ({exc})', flush=True)
            break
    return new


def scrape_joints(z):
    """Arm joints for the finger ends P.SCRAPE_R ahead of joint1 at z, steepest wrist pitch the limits allow."""
    import patrol as P
    from arm_pose import tip_target
    for pitch in (.9, .8, .7, .6):
        q = tip_target(P.SCRAPE_R, z, pitch)
        if q is not None and F.within_limits(q):
            return np.array(q, float)
    return None


def scrape_plan_for(args, arena, m, plan, t, others):
    """patrol.scrape_plan with the bins where the tags put them (no dragging next to a bin)."""
    import patrol as P
    Ti = args.T.inverse()
    bins = getattr(args, 'bins_drawing', None) or (arena or {}).get('bins') or []
    at_bin = (lambda xy: P.bin_refusal(arena, bins, Ti.point(xy))) if arena is not None and bins else None
    return P.scrape_plan(t, m, plan['field'], plan['floor'], others, at_bin=at_bin)


def scrape_item(args, robot, arena, m, plan, t, others, log, sp=None):
    """Drag lying item t off the wall it lies along (patrol.scrape_plan): Nav2 to the pre pose facing the wall,
    odometry to the press pose, closed fingers on the item's top past its centre, back off SCRAPE_PULL with the arm
    held, lift and fold. Moves t['centre'] out by the pull. Returns True when it was dragged."""
    import patrol as P
    sp = sp or scrape_plan_for(args, arena, m, plan, t, others)
    if sp is None:
        return False
    hover = scrape_joints(min(sp['top'] + .04, .09))
    press = scrape_joints(max(sp['top'] - P.SCRAPE_PRESS, .02))
    if hover is None or press is None:
        return False
    t['scraped'] = True
    print(f"  벽에 붙어 있어 (벽에서 {sp['wall']*100:.0f} cm) 먼저 긁어 옵니다: 위에서 누르고 {P.SCRAPE_PULL*100:.0f} cm 뒤로",
          flush=True)
    robot.fold_arm('접힌 자세 (주행)')
    ok, text = robot.navigate(sp['pre'], f"물품 #{t['id']} 긁기 앞")
    print(f'  {text}', flush=True)
    if not ok:
        mission_log(log, step='scrape', id=t['id'], ok=False, detail=text)
        return False
    reached = False
    try:
        robot.go_odom(robot.odom_from_map(sp['stand']), '긁기 자리')
        robot.gripper(F.GRIP_CLOSE, 1.)
        reached = True
        robot.move_arm(hover, 3., f"긁기: 물품 위 ({sp['top']*100:.0f} cm 높이 물품)")
        robot.move_arm(press, 2., '긁기: 누르기')
        odom = robot.s['odom'][1]
        back = (odom[0] - P.SCRAPE_PULL*math.cos(odom[2]), odom[1] - P.SCRAPE_PULL*math.sin(odom[2]), odom[2])
        robot.go_odom(back, f'긁기: 당기기 ({P.SCRAPE_PULL*100:.0f} cm 뒤로)')
    except RuntimeError as exc:      # lidar guard or a drive timeout
        print(f'  긁기 중 멈춤 ({exc})', flush=True)
        mission_log(log, step='scrape', id=t['id'], ok=False, detail=str(exc))
        return False
    finally:
        if reached:
            robot.move_arm(hover, 2., '긁기: 들기')
            robot.open_gripper()
        robot.fold_arm('접힌 자세 (주행)')
    t['centre'] = np.asarray(t['centre'], float) + sp['normal']*P.SCRAPE_PULL*.8
    mission_log(log, step='scrape', id=t['id'], ok=True, wall=round(sp['wall'], 3),
                centre=[round(float(v), 3) for v in t['centre']])
    return True


def collect_item(args, robot, arena, m, plan, t, known, bins, log):
    """Approach item t with Nav2, dock, grasp with the VLA, put it in its bin. Updates t['state']."""
    import patrol as P
    t.pop('now', None)
    approved = t.pop('approved', False)      # answered when the round saw it (ask_item); a retry asks again
    t['attempts'] += 1
    item_dir = log/f"item{t['id']}-{t['attempts']}"
    item_dir.mkdir()
    here = robot.map_pose()
    others = [k['centre'] for k in known if k is not t and k['state'] != 'collected']
    d = args.T.inverse().point(t['centre'])
    print(f"\n== 물품 #{t['id']}: {P.label(t)}, 지도 ({t['centre'][0]:+.2f}, {t['centre'][1]:+.2f}) m = 도면 "
          f"({d[0]*1000:.0f}, {d[1]*1000:.0f}) mm, {t['seen']}번 봄, 시도 {t['attempts']}/{P.MAX_ATTEMPTS}", flush=True)
    poses = P.approach_poses(t, here[:2], m, plan['field'], plan['floor'], others)
    sp = scrape_plan_for(args, arena, m, plan, t, others)
    if not poses and sp is None:
        t['state'] = 'unreachable'
        print('  다가갈 자리가 없습니다 (벽, 수거함, 다른 물품에 막힘). 건너뜁니다.', flush=True)
        mission_log(log, step='approach', id=t['id'], ok=False, reason='no pose')
        return
    if not args.auto and not approved:
        answer = ask('Enter=집으러 가기, s=이 물품 건너뛰기, q=끝내기 > ').strip().lower()
        if answer == 'q':
            raise KeyboardInterrupt
        if answer == 's':
            t['state'] = 'skipped'
            return
    if sp is not None and scrape_item(args, robot, arena, m, plan, t, others, log, sp):
        poses = P.approach_poses(t, robot.map_pose()[:2], m, plan['field'], plan['floor'], others)
    if not poses:
        t['state'] = 'unreachable'
        print('  다가갈 자리가 없습니다 (벽, 수거함, 다른 물품에 막힘). 건너뜁니다.', flush=True)
        mission_log(log, step='approach', id=t['id'], ok=False, reason='no pose')
        return
    ok, text, pose = False, '', None
    for pose, gap in poses[:2]:
        ok, text = robot.navigate(pose, f"물품 #{t['id']} 접근 (물품이 범퍼 {P.APPROACH_GAP*100:.0f} cm 앞, "
                                        f"여유 {gap*100:.0f} cm)")
        print(f'  {text}', flush=True)
        if ok:
            break
    mission_log(log, step='approach', id=t['id'], ok=ok, detail=text, pose=pose)
    if not ok:
        t['state'] = 'failed' if t['attempts'] >= P.MAX_ATTEMPTS else 'pending'
        return
    record = grasp_at(args, robot, arena, t['centre'], pose, f"item{t['id']}", item_dir, log,
                      refuse=lambda seen: P.bin_refusal(arena, args.bins_drawing, seen),
                      item=t.get('item') if getattr(args, 'detector', False) else None)
    if record is None:
        t['state'] = 'failed' if t['attempts'] >= P.MAX_ATTEMPTS else 'pending'
        robot.fold_arm('접힌 자세')
        return
    t['state'] = 'held'      # 'collected' once it is in the bin: a Ctrl-C on the way showed it as binned (12-13 22:37)
    grip = robot.map_from_odom(record['grip_xy']) if record.get('grip_xy') is not None else t['centre']
    for k in known:      # the same item seen twice, a little apart
        if k is not t and k['state'] == 'pending' and np.linalg.norm(k['centre'] - grip) < P.MERGE_RADIUS:
            k['state'] = 'collected'
    try:
        res = place_or_stop(args, robot, arena, record['item'], bins, [], item_dir, log, room_map=m,
                            held=(record.get('est') or {}).get('pose'))
    except HeldItem as exc:
        t['state'], t['result'] = 'held', dict(item=record['item'], **exc.result)
        raise
    t['state'], t['result'] = 'collected', dict(item=record['item'], **res)


def zone_search(s, name, zone_dir):
    """After a zone's two failed docks (2026-12-10 17:46: one item was not in its zone, one lay too close to measure;
    the mission then ended): a patrol look round where the robot stands, then, if that finds nothing new, one more from
    the patrol stop nearest the zone not used yet. Every item found is collected into its bin; far detections are looked
    at again from FAR_LOOK. s: SimpleNamespace(args, robot, arena, m, plan, known, bins, refuse, log, detector,
    keepout(label, extra=()), stops_used: set). Returns dict(found, collected, complete, spots)."""
    import patrol as P
    args, robot, known = s.args, s.robot, s.known
    binned_before = {id(k) for k in known if k['state'] == 'collected'}
    looked_far = []

    def collect(only=None):
        while True:
            s.keepout('물품 수거 전')
            pending = [t for t in known if t['state'] == 'pending' and (only is None or only(t))]
            if not pending:
                break
            here = robot.map_pose()
            t = min(pending, key=lambda e: np.linalg.norm(e['centre'] - here[:2]))
            collect_item(args, robot, s.arena, s.m, s.plan, t, known, s.bins, s.log)
        s.keepout('물품 수거 후')

    def search(where, out_dir):
        far = []
        at = robot.map_pose()

        def back():
            here = robot.map_pose()
            s.keepout(f'{where} 돌아가는 중')
            goal = (float(at[0]), float(at[1]), math.atan2(at[1] - here[1], at[0] - here[0]))
            ok, text = robot.navigate(goal, f'{where} 둘러보던 자리', tolerance=(P.STOP_TOL, math.pi))
            print(f'  {text}', flush=True)
            return ok

        ask = None if args is None or args.auto else ask_item
        new = scan_round(lambda progress: scan_stop(robot, s.m, s.plan, known, s.refuse, out_dir, s.log, where,
                                                    detector=s.detector, far_out=far if s.detector is not None else None,
                                                    ask=ask, progress=progress),
                         lambda: collect(lambda t: t.get('now')), back, where, known)
        collect()
        for c in P.far_targets(far, known, looked_far):
            looked_far.append(c['centre'])
            others = [k['centre'] for k in known if k['state'] != 'collected']
            poses = P.approach_poses(dict(centre=c['centre'], pose='upright'), robot.map_pose()[:2], s.m,
                                     s.plan['field'], s.plan['floor'], others=others, distance=P.FAR_LOOK)
            label = f"멀리 탐지한 {c['name']} {c['conf']:.2f} ({c['dist']:.2f} m)"
            if not poses:
                print(f'  {label}: 가까이 설 자리가 없어 건너뜁니다', flush=True)
                continue
            print(f'\n== {where}: {label} 가까이 가서 다시 보기', flush=True)
            s.keepout('멀리 탐지한 물품 보러 가는 중', extra=[f['centre'] for f in far])
            ok, text = robot.navigate(poses[0][0], '멀리 탐지한 물품 앞', tolerance=(P.STOP_TOL, math.pi))
            print(f'  {text}', flush=True)
            mission_log(s.log, step='far-look', where=where, name=c['name'], conf=c['conf'],
                        xy=[round(float(v), 3) for v in c['centre']], ok=ok, detail=text)
            if ok:
                new += far_look(robot, s.m, s.plan, known, s.refuse, out_dir/f'far{len(looked_far)}', s.log,
                                f'{where} 멀리 탐지', s.detector, c['centre'])
                collect()
        return new

    spots = 1
    new = search(f'{name} 주변 찾기', zone_dir/'search-1')
    if not new:
        here = robot.map_pose()[:2]
        centre = np.asarray(s.zone_centre(name), float)
        free = [(k, st) for k, st in enumerate(s.plan['stops'])
                if k not in s.stops_used and np.linalg.norm(st - here) > P.STOP_TOL]
        if free:
            k, st = min(free, key=lambda e: np.linalg.norm(e[1] - centre))
            s.stops_used.add(k)
            where = f'{name} 주변 찾기 (순찰 정지점 {k + 1})'
            print(f'\n== {where}: 새 자리에서 다시 찾습니다', flush=True)
            s.keepout(f'{where} 가는 중')
            goal = (float(st[0]), float(st[1]), math.atan2(st[1] - here[1], st[0] - here[0]))
            ok, text = robot.navigate(goal, f'순찰 정지점 {k + 1}', tolerance=(P.STOP_TOL, math.pi))
            print(f'  {text}', flush=True)
            mission_log(s.log, step='search-stop', zone=name, stop=k + 1, ok=ok, detail=text)
            if ok:
                spots = 2
                new = search(where, zone_dir/'search-2')
    collected = [k for k in known if k['state'] == 'collected' and id(k) not in binned_before]
    out = dict(found=len(new), collected=[dict(id=k['id'], item=k['item'], result=k.get('result')) for k in collected],
               complete=any((k.get('result') or {}).get('complete') for k in collected), spots=spots)
    mission_log(s.log, step='zone-search', zone=name, **out)
    return out


DETECT_DEPS = Path.home()/'waffle_mpx/.detect-deps'     # ultralytics, apart from the venv's torch
SPOT_RANGE = 1.0       # m robot -> confirmed Pi track that stops Nav2 (Pi positions are tracked out to 0.85 m; the
                       # wrist look that follows sees 0.45-0.85 m, a far detection is looked at again)
SPOT_KNOWN = .20       # m: a track this close to an item already known is that item
SPOT_MAX = 4           # stops for spotted items on the way to one patrol stop, then it drives on regardless


def start_detector(args, log):
    """learning/detect_node.py on the Pi camera (its own process, venv python) and an item_detector worker for the
    wrist scan views. Returns (client, node process)."""
    import item_detector as DT
    env = dict(os.environ)
    env['PYTHONPATH'] = ':'.join(filter(None, [str(DETECT_DEPS), env.get('PYTHONPATH')]))
    out = (log/'detect-node.log').open('w')
    node = subprocess.Popen([str(VENV_PY), str(HERE/'detect_node.py'), '--weights', str(args.detector_weights),
                             '--log', str(log/'detect')], stdin=subprocess.DEVNULL, stdout=out,
                            stderr=subprocess.STDOUT, env=env)
    client = DT.Client(args.detector_weights)
    print(f'탐지기: {args.detector_weights} ({client.device}); Pi 탐지 노드 기록 {log/"detect-node.log"}', flush=True)
    return client, node


def cmd_patrol(args):
    import patrol as P
    arena = G.load_arena(args.arena)
    args.T, meta = load_frame(args.frame)
    map_yaml = args.map or (BINS_MAP if BINS_MAP.exists() else Path(meta['map']))
    m = G.load_map(map_yaml)
    start = args.T.pose(arena['start'])
    log = args.log or RUNS/('patrol-' + datetime.now().strftime('%m%d-%H%M%S'))
    log.mkdir(parents=True, exist_ok=False)
    tee_console(log)
    plan = P.plan_stops(m, start[:2], avoid=[args.T.point(z['centre']) for z in arena['zones']])
    P.draw_patrol(m, plan, log/'patrol-plan.png', start=start)
    print(f"기록: {log}\n지도: {map_yaml}\n정지점 {len(plan['stops'])}곳 (1 = 출발점), 바닥의 {plan['coverage']*100:.0f} %를 봄 "
          f"(정지점에서 {P.VIEW_NEAR:.2f}-{P.VIEW_FAR:.2f} m, {P.SCAN_HEADINGS}방향): {log/'patrol-plan.png'}", flush=True)
    for k, s_ in enumerate(plan['stops']):
        d = args.T.inverse().point(s_)
        print(f'  {k + 1}: 지도 ({s_[0]:+.2f}, {s_[1]:+.2f}) m = 도면 ({d[0]*1000:.0f}, {d[1]*1000:.0f}) mm', flush=True)
    if args.plan_only:
        return
    if not args.look_only:
        args.checkpoint = args.checkpoint or CKPT[args.student]
        if not args.checkpoint.exists():
            raise SystemExit(f'체크포인트 없음: {args.checkpoint}')
    mission_log(log, step='start', mode='patrol', student=args.student, checkpoint=str(args.checkpoint),
                stops=[s_.tolist() for s_ in plan['stops']], coverage=plan['coverage'], frame=meta, map=str(map_yaml))
    robot = Robot(args)
    known = []
    args.room = dict(m=m, field=plan['field'], floor=plan['floor'])     # back_off checks
    t0 = time.monotonic()
    detector = node = None
    handled = set()          # Pi tracks already looked at
    count = dict(found=0)
    try:
        if args.detector:
            import item_detector as DT
            detector, node = start_detector(args, log)
            robot.watch_tracks()
        if args.initial_pose:
            robot.set_initial_pose(start)
            robot.spin(2.)
        pose = robot.wait_map_pose(START_WAIT)
        print(f'현재 지도 위치 ({pose[0]:+.2f}, {pose[1]:+.2f}) m {math.degrees(pose[2]):+.0f}도 / 출발점과 '
              f'{np.linalg.norm(pose[:2] - start[:2])*100:.0f} cm', flush=True)
        robot.enable_guard(map_yaml)
        # Virtual obstacles in the patrol: none until 2026-12-10 (user, 12-07 18:40); then a wheel ran onto a crushed
        # can the Pi camera was tracking, so every item seen and not yet in a bin is kept out (Nav2 zones:=true).
        robot.keep_items(m, [], '시작')
        robot.open_gripper()
        try:
            robot.camera_param(JPEG_PARAM, PATROL_JPEG)
        except Exception as exc:     # noqa: BLE001 -- the patrol still works, just slower over Wi-Fi
            print(f'  카메라 jpeg_quality를 {PATROL_JPEG}로 못 바꿈: {exc}', flush=True)
        robot.move_arm(F.STOW, 3., '접힌 자세 (주행)', answer=START_WAIT)
        if args.survey:
            print('\n== 수거함 확인: 태그로 수거함 위치와 종류를 찾습니다', flush=True)
            bins = survey_bins(args, robot, arena, [], log)
        else:
            bins = {b['item']: dict(pose=(*args.T.point(b['centre']), G.wrap(b['opening'] + args.T.theta)),
                                    source='drawing') for b in arena['bins']}
        Ti = args.T.inverse()
        args.bins_drawing = [dict(b, centre=Ti.point(bins[b['item']]['pose'][:2]),
                                  opening=G.wrap(bins[b['item']]['pose'][2] - args.T.theta)) for b in arena['bins']]
        guard_bins(robot, arena, args.T, args.bins_drawing)
        refuse = lambda xy: P.bin_refusal(arena, args.bins_drawing, Ti.point(xy))   # noqa: E731

        keep_last = [None]

        def floor_items():
            """Items seen and not in a bin (known items, confirmed Pi tracks): Nav2 keepout discs, back_off checks."""
            tracks = robot.s['tracks'][1] if detector is not None and robot.fresh('tracks', 5.) \
                and robot.s['tracks'][2] == 'map' else ()
            return P.keepout_points(known, tracks)

        args.room['items'] = floor_items

        def keepout(label, extra=()):
            """Nav2 keepout discs on the items seen and not in a bin (floor_items) and extra."""
            pts = floor_items() + [np.asarray(e, float) for e in extra]
            key = tuple(sorted((round(float(x), 2), round(float(y), 2)) for x, y in pts))
            if key != keep_last[0]:
                keep_last[0] = key
                robot.keep_items(m, pts, label)

        def collect_pending(only=None):
            while True:
                keepout('물품 수거 전')
                pending = [t for t in known if t['state'] == 'pending' and (only is None or only(t))]
                if not pending:
                    break
                here = robot.map_pose()
                t = min(pending, key=lambda e: np.linalg.norm(e['centre'] - here[:2]))
                if args.look_only:
                    t['state'] = 'seen'
                    continue
                collect_item(args, robot, arena, m, plan, t, known, bins, log)
            keepout('물품 수거 후')

        def spotted():
            """Nav2 interrupt: a confirmed Pi track near the robot that is no known item (stored in spot['track'])."""
            if not robot.fresh('tracks', 3.) or robot.s['tracks'][2] != 'map':
                return None
            try:
                here = robot.map_pose()
            except Exception:            # noqa: BLE001 -- TF gap: check again next time
                return None
            near = []
            for t in robot.s['tracks'][1]:
                if not t['confirmed'] or t['id'] in handled:
                    continue
                xy = np.asarray(t['xy'], float)
                if any(np.linalg.norm(xy - k['centre']) < SPOT_KNOWN for k in known):
                    continue
                kept, _ = P.screen([dict(centre=xy, name='track')], m, plan['field'], plan['floor'], refuse)
                if not kept:
                    handled.add(t['id'])     # off the floor, at a wall or a bin: never worth a stop
                    continue
                d = float(np.linalg.norm(xy - here[:2]))
                if d <= SPOT_RANGE:
                    near.append((d, t))
            if not near:
                return None
            d, t = min(near, key=lambda e: e[0])
            spot['track'] = t
            return f"Pi 카메라가 {DT.describe(t)} 발견 (#{t['id']}, {d:.2f} m, {t['hits']}번 봄)"

        spot = {}

        def look_at_spot(where, out_dir):
            t = spot['track']
            handled.add(t['id'])
            xy = np.asarray(t['xy'], float)
            here = robot.map_pose()
            rel = xy - here[:2]
            d = float(np.linalg.norm(rel))
            if d < P.VIEW_NEAR + .05 and abs(G.wrap(math.atan2(rel[1], rel[0]) - here[2])) < math.radians(45.):
                need = P.VIEW_NEAR + .10 - d
                back_off(robot, args.room, [need] + [b for b in (.10, .05) if b < need], '찾은 물품이 너무 가까워')
            new = far_look(robot, m, plan, known, refuse, out_dir, log, where, detector, xy)   # Pi tracks reach 1 m
            mission_log(log, step='spot', where=where, track=t, new=len(new))
            count['found'] += len(new)

        def go(goal, label, where, out_dir):
            """Nav2 to goal; with the detector it stops for every item the Pi camera spots on the way: look with
            the wrist camera, collect, drive on."""
            for n_spot in range(SPOT_MAX + 1):
                ok, text = robot.navigate(goal, label, tolerance=(P.STOP_TOL, math.pi),
                                          interrupt=spotted if detector is not None and n_spot < SPOT_MAX else None)
                print(f'  {text}', flush=True)
                if not robot.interrupted:
                    return ok, text
                mission_log(log, step='nav-interrupt', where=where, why=robot.interrupted)
                look_at_spot(f'{where} 가는 길', out_dir/f"spot{spot['track']['id']}")
                collect_pending()
                here = robot.map_pose()
                goal = (*goal[:2], math.atan2(goal[1] - here[1], goal[0] - here[0]))
            return ok, text

        looked_far = []          # map points already looked at again for a far detection

        def look_far(cands, where, out_dir):
            """Sure detections beyond the scan's size range (patrol.VIEW_FAR): Nav2 to FAR_LOOK from each, one look
            turned to it, collect what that finds."""
            for c in P.far_targets(cands, known, looked_far):
                looked_far.append(c['centre'])
                xy = c['centre']
                others = [k['centre'] for k in known if k['state'] != 'collected']
                poses = P.approach_poses(dict(centre=xy, pose='upright'), robot.map_pose()[:2], m, plan['field'],
                                         plan['floor'], others=others, distance=P.FAR_LOOK)
                label = f"멀리 탐지한 {c['name']} {c['conf']:.2f} ({c['dist']:.2f} m)"
                if not poses:
                    print(f'\n== {where}: {label}: 가까이 설 자리가 없어 건너뜁니다', flush=True)
                    mission_log(log, step='far-look', where=where, name=c['name'], conf=c['conf'],
                                xy=[round(float(v), 3) for v in xy], ok=False, detail='no pose')
                    continue
                print(f'\n== {where}: {label} 가까이 가서 다시 보기', flush=True)
                keepout('멀리 탐지한 물품 보러 가는 중', extra=[f['centre'] for f in cands])
                ok, text = go(poses[0][0], '멀리 탐지한 물품 앞', where, out_dir)
                mission_log(log, step='far-look', where=where, name=c['name'], conf=c['conf'],
                            xy=[round(float(v), 3) for v in xy], ok=ok, detail=text)
                if not ok:
                    continue
                new = far_look(robot, m, plan, known, refuse, out_dir/f'far{len(looked_far)}', log,
                               f'{where} 멀리 탐지', detector, xy)
                count['found'] += len(new)
                collect_pending()

        for rnd in range(1, args.rounds + 1):
            count['found'] = 0
            for k, stop in enumerate(plan['stops']):
                where = f'{rnd}바퀴 정지점 {k + 1}/{len(plan["stops"])}'
                on_floor = [t['centre'] for t in known if t['state'] != 'collected']
                spot_xy = P.shift_stop(stop, on_floor, plan)
                if spot_xy is None:
                    print(f'\n== {where}: 근처에 물품이 있어 설 자리가 없습니다. 건너뜁니다.', flush=True)
                    continue
                print(f'\n== {where}', flush=True)
                here = robot.map_pose()
                if np.linalg.norm(here[:2] - spot_xy) > .15:
                    # The scan turns all the way round, so the heading on arrival does not matter (user, 18:40): face
                    # the way the robot drives there, and take any Nav2 success within STOP_TOL as arrived.
                    goal = (float(spot_xy[0]), float(spot_xy[1]),
                            math.atan2(spot_xy[1] - here[1], spot_xy[0] - here[0]))
                    keepout(f'{where} 가는 중')
                    ok, text = go(goal, f'정지점 {k + 1}', where, log/f'r{rnd}-stop{k + 1}')
                    if not ok:
                        here = robot.map_pose()
                        goal = (*goal[:2], math.atan2(spot_xy[1] - here[1], spot_xy[0] - here[0]))
                        ok, text = go(goal, f'정지점 {k + 1} (다시)', where, log/f'r{rnd}-stop{k + 1}')
                    mission_log(log, step='nav-stop', where=where, ok=ok, detail=text)
                    if not ok:
                        continue
                far = []
                out_dir, at = log/f'r{rnd}-stop{k + 1}', robot.map_pose()

                def back(at=at, k=k, where=where, out_dir=out_dir):
                    here = robot.map_pose()
                    keepout(f'{where} 돌아가는 중')
                    goal = (float(at[0]), float(at[1]), math.atan2(at[1] - here[1], at[0] - here[0]))
                    return go(goal, f'정지점 {k + 1} (이어서 둘러보기)', where, out_dir)[0]

                # Items are asked about the moment a look sees them (user, 2026-12-10), not after the nine headings
                def collect_now(far=far, where=where, out_dir=out_dir):
                    collect_pending(lambda t: t.get('now'))
                    look_far(far, where, out_dir)        # a far detection that stopped the round: look now

                new = scan_round(
                    lambda progress: scan_stop(robot, m, plan, known, refuse, out_dir, log, where, detector=detector,
                                               far_out=far if detector is not None else None,
                                               ask=None if args.auto or args.look_only else ask_item,
                                               progress=progress,
                                               far_now=lambda fs: bool(P.far_targets(fs, known, looked_far))),
                    collect_now, back, where, known)
                count['found'] += len(new)
                collect_pending()
                look_far(far, where, log/f'r{rnd}-stop{k + 1}')
                P.draw_patrol(m, plan, log/'patrol-map.png', start=start, known=known)
            if not count['found']:
                print(f'\n{rnd}바퀴 동안 새 물품이 없어 순찰을 마칩니다.', flush=True)
                break
        if args.return_home:
            ok, text = robot.navigate(start, '출발점')
            print(f'  {text}', flush=True)
    except KeyboardInterrupt:
        print('\n중단했습니다.', flush=True)
    except Exception as exc:     # noqa: BLE001 -- any crash still gets logged and summarised
        import traceback
        print(f'중단: {type(exc).__name__}: {exc}', file=sys.stderr, flush=True)
        traceback.print_exc()
        mission_log(log, step='error', error=f'{type(exc).__name__}: {exc}', trace=traceback.format_exc()[-2000:])
    finally:
        if detector is not None:
            detector.close()
        if node is not None:
            node.terminate()
            try:
                node.wait(10.)
            except subprocess.TimeoutExpired:
                node.kill()
        robot.close()
    P.draw_patrol(m, plan, log/'patrol-map.png', start=start, known=known)
    rows = [P.summary(k) for k in known]
    done = sum(1 for r in rows if (r['result'] or {}).get('complete'))
    states = {'collected': '수거함에 넣음', 'pending': '남음', 'failed': '실패', 'unreachable': '다가갈 수 없음',
              'skipped': '건너뜀', 'seen': '찾기만 함', 'held': '집었지만 수거함에 못 넣음 (들고 있음)'}
    print(f"\n== 결과 ({(time.monotonic() - t0)/60:.1f}분): 찾은 물품 {len(rows)}개, 수거 완료 {done}개  "
          f"(지도 {log/'patrol-map.png'})")
    for r in rows:
        print(f"  #{r['id']} {I_KOREAN(r['item'])} {'누움' if r['pose'] == 'lying' else '세움'} "
              f"({r['centre'][0]:+.2f}, {r['centre'][1]:+.2f}) m: {states.get(r['state'], r['state'])}"
              + (f" {r['result']}" if r['result'] else ''))
    mission_log(log, step='end', items=rows, minutes=round((time.monotonic() - t0)/60, 1))
    (log/'summary.json').write_text(json.dumps(rows, ensure_ascii=False, indent=2))


def I_KOREAN(item):
    import item_identity as I
    return I.KOREAN.get(item, item)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--arena', type=Path, default=G.ARENA_FILE)
    p.add_argument('--frame', type=Path, default=FRAME_FILE, help='drawing -> map transform (calibrate writes it)')
    sub = p.add_subparsers(dest='command', required=True)
    c = sub.add_parser('calibrate', help='robot on the start mark, Nav2 + rough initial pose: fit drawing -> map')
    c.add_argument('--map', type=Path, default=BASE_MAP, help='the walls-only SLAM map the fit is made against')
    c.add_argument('--bins-map', type=lambda v: Path(v) if v else None, default=BINS_MAP,
                   help='also write this copy of --map with the bins drawn in (empty string: skip)')
    ab = sub.add_parser('add-bins', help='draw the three bins into a copy of the map (fixed positions from the drawing)')
    ab.add_argument('--map', type=Path, default=BASE_MAP)
    ab.add_argument('--out', type=Path, default=BINS_MAP)
    ab.add_argument('--candidate', type=int, default=None,
                    help='no calibrate yet: place them with the k-th wall-only fit (preview only; may be 180 deg off)')
    ab.add_argument('--preview', type=Path, default=None, help='PNG of the result')
    ab.add_argument('--save-frame', action='store_true', help='with --candidate: also save that fit as the frame file')
    pl = sub.add_parser('plan', help='offline: print and draw the goals on the map')
    pl.add_argument('--map', type=Path, default=None)
    pl.add_argument('--candidate', type=int, default=None, help='no calibrate yet: use the k-th wall-only fit')
    pl.add_argument('--zones', nargs='+')
    pl.add_argument('--out', type=Path, default=RUNS/'mission-plan.png')
    r = sub.add_parser('run', help='the mission')
    r.add_argument('--student', choices=['v8', 'v9', 'v11', 'v12'], default='v9',
                   help='v12: as v11, but a lying item is handed over 5 cm short (turn fence 8 deg) and an upright one at the docking pose (forward fence 5 cm); v11: as v9, plus the aligned depth and the Pi camera (pi_camera_node on the Pi); v9 (default): precise_dock stops 20 cm short (item ~35 cm ahead), the VLA drives in and '
                        'grasps (real 2026-12-07: 5/10 lifted); v8: precise_dock to the grasp pose, then the VLA '
                        'grasps (real 2026-12-06: 9/13)')
    r.add_argument('--no-bin-tag', dest='bin_tag', action='store_false',
                   help='do not read the bin tag at the bin before releasing (default: read it and correct the bin pose)')
    r.add_argument('--no-survey', dest='survey', action='store_false',
                   help='skip the tag survey of the bins and use the drawing positions')
    r.add_argument('--checkpoint', type=Path)
    r.add_argument('--zones', nargs='+', help='zone names in visiting order (default: arena file order)')
    r.add_argument('--auto', action='store_true', help='do not wait for Enter before each zone')
    r.add_argument('--ask-hold', action='store_true', help='ask whether the item is held instead of trusting the gripper')
    r.add_argument('--no-initial-pose', dest='initial_pose', action='store_false',
                   help='do not publish the start pose to AMCL (robot not on the start mark)')
    r.add_argument('--return-home', action='store_true')
    r.add_argument('--joint-speed', type=float, default=.6)
    r.add_argument('--log', type=Path)
    r.add_argument('--guard-wait', type=float, default=10.,
                   help='lidar corridor check: seconds to wait for a blocked odometry drive to clear (learning/drive_guard.py)')
    r.add_argument('--no-lidar-guard', dest='lidar_guard', action='store_false',
                   help='odometry drives without the lidar corridor check')
    r.add_argument('--detector', action='store_true',
                   help='precise_dock takes the YOLO-seg detection on the wrist frame (item, pose, depth points)')
    r.add_argument('--detector-weights', type=Path, default=Path('/data/detect/runs/v1/weights/best.pt'))
    pa = sub.add_parser('patrol', help='look round at a few stops over the map, collect every item found into its bin')
    pa.add_argument('--student', choices=['v8', 'v9', 'v11', 'v12'], default='v9',
                    help='v9 (default): best real result so far (11/23, lying cans 5/7, docs/v9-mission.md); v12: lying items handed over 5 cm short (turn fence 8 deg), upright at the docking pose (forward fence 5 cm; see run --student)')
    pa.add_argument('--checkpoint', type=Path)
    pa.add_argument('--survey', action='store_true', default=True,
                    help='find the bins by their tags first (default since 2026-12-13; a tag pose more than BIN_TAG_MAX '
                         'from the drawing is refused; the tag is read again after each release)')
    pa.add_argument('--no-survey', dest='survey', action='store_false', help='use the drawing positions of the bins')
    pa.add_argument('--no-bin-tag', dest='bin_tag', action='store_false',
                    help='do not read the bin tag at the bin before releasing (default: read it and correct the bin pose)')
    pa.add_argument('--map', type=Path, default=None, help='map Nav2 runs on (default: the bins map)')
    pa.add_argument('--rounds', type=int, default=2, help='patrol rounds; ends early after a round with nothing new')
    pa.add_argument('--auto', action='store_true', help='do not wait for Enter before each item')
    pa.add_argument('--look-only', action='store_true', help='only look round and report the items (no grasping)')
    pa.add_argument('--plan-only', action='store_true', help='offline: compute and draw the stops, no robot')
    pa.add_argument('--ask-hold', action='store_true', help='ask whether the item is held instead of trusting the gripper')
    pa.add_argument('--no-initial-pose', dest='initial_pose', action='store_false',
                    help='do not publish the start pose to AMCL (robot not on the start mark)')
    pa.add_argument('--return-home', action='store_true')
    pa.add_argument('--joint-speed', type=float, default=.6)
    pa.add_argument('--detector', action='store_true',
                    help='detection mode: the item detector names what the wrist scans see, and runs on the Pi camera '
                         'all the way between stops; an item it spots stops Nav2 for a wrist look (learning/detect_node.py)')
    pa.add_argument('--detector-weights', type=Path, default=Path('/data/detect/runs/v1/weights/best.pt'))
    pa.add_argument('--log', type=Path)
    pa.add_argument('--guard-wait', type=float, default=10.,
                    help='lidar corridor check: seconds to wait for a blocked odometry drive to clear (learning/drive_guard.py)')
    pa.add_argument('--no-lidar-guard', dest='lidar_guard', action='store_false',
                    help='odometry drives without the lidar corridor check')
    args = p.parse_args()
    {'calibrate': cmd_calibrate, 'add-bins': cmd_add_bins, 'plan': cmd_plan, 'run': cmd_run,
     'patrol': cmd_patrol}[args.command](args)


if __name__ == '__main__':
    main()
