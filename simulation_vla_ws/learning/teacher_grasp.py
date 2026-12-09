"""Replay the Isaac teacher's grasp on the real arm from the pose learning/precise_dock.py docked at.

This checks docking and arm calibration without the student: if this grasp misses, the item position, the
docking or the arm model is off; if it holds, the remaining failures are the student's.

The waypoints are sim/floor_grasp.stages() for the item, placed the way sim/project3_teacher.py joints_for()
places them: fingertip on the line from joint1 through the grasp point, joint1 turned toward it. The grasp
point is the last precise_dock estimate (odometry frame) seen from the current odometry pose, so the residual
docking error is taken up by joint1 and the reach. Joint angles go out as real = sim - joint2 offset (ruler
calibration) with gravity sag compensation, like ros_student.py.

  source ~/waffle_mpx/src/tools/lyrical_env.bash
  python3 learning/teacher_grasp.py                 # print the plan only
  python3 learning/teacher_grasp.py --execute       # grasp, lift, carry back to the ready pose and hold

Real-arm differences from the simulation: every stage is slowed (--slow) and waits until the arm has arrived
or stopped (the real arm trails its commands by ~2 s and stalls when stretched out and loaded).
"""
import argparse
from datetime import datetime
import json
import math
from pathlib import Path
import sys
import time

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent/'sim')]
import floor_grasp as F       # noqa: E402
import real_arm               # noqa: E402

JOINTS = ('joint1', 'joint2', 'joint3', 'joint4')
GRIPPER = 'gripper_left_joint'
MAX_DOCK_ERROR = (.04, math.radians(8))   # current odometry pose vs the docked pose precise_dock recorded
MAX_JOINT1 = .25                          # rad; a larger turn means the docking missed
MAX_REACH_ERROR = .04                     # m from the planned grasp reach
MIN_FINGER_Z = -.010                      # m: lowest finger point of any waypoint (sim model; lying grasps
                                          #    plan -6..-8 mm on the outline's lower corner)


def latest_dock(path=None):
    """Last 'docked' record of the newest learning_runs/dock-*/dock.jsonl (or of the given folder/file)."""
    if path is None:
        logs = sorted(real_arm.RUNS.glob('dock-*/dock.jsonl'), key=lambda f: f.stat().st_mtime)
        if not logs:
            raise FileNotFoundError('no precise_dock log (learning_runs/dock-*/dock.jsonl)')
        path = logs[-1]
    path = Path(path)
    if path.is_dir():
        path = path/'dock.jsonl'
    records = [json.loads(line) for line in path.read_text().splitlines() if line.strip()]
    docked = [r for r in records if r.get('tag') == 'docked']
    if not docked:
        raise ValueError(f'가장 최근 도킹 기록 {path.parent.name}은 물체를 보기만 하고 도킹을 마치지 않았습니다 '
                         '(--execute 없이 실행했거나, move를 입력하지 않았거나, 주행 중 멈춤). '
                         'precise_dock.py를 --execute로 끝까지 실행한 뒤 다시 하세요.')
    return docked[-1], path


def item_plan(item, est):
    """The teacher's grasp plan for the located item (as item_locator.dock_poses chooses it)."""
    pose = est['pose']
    height = est['height'] if pose == 'upright' and est['height'] < .09 else (est['length'] if pose == 'lying' else None)
    return F.plan(item, pose, est.get('roll', 0.), height)


def grasp_targets(plan, grip_xy, base_pose, tilt=0.):
    """[(stage, q_sim (4), seconds, gripper)] for the grasp point grip_xy (odom) seen from base_pose (x, y, yaw).

    tilt: nose-down base pitch (rad, IMU). Same construction as project3_teacher.joints_for."""
    x, y, yaw = base_pose
    c, s = math.cos(yaw), math.sin(yaw)
    d = np.asarray(grip_xy, float) - [x, y]
    g = np.array([d[0]*c + d[1]*s, -d[0]*s + d[1]*c])       # grasp point in the base frame
    to_grip = g - [F.JOINT1_X, 0.]
    u = to_grip / np.linalg.norm(to_grip)
    out = []
    ct, st = math.cos(tilt), math.sin(tilt)
    for name, (r, z, pitch), seconds, grip in F.stages(plan):
        px, py = g + (r - plan['grip'][0])*u
        lx, lz = ct*px - st*z, st*px + ct*z                  # floor point -> tilted base frame
        dx = lx - F.JOINT1_X
        q = F.ik(math.hypot(dx, py), lz - F.SHOULDER_Z, pitch - tilt, math.atan2(py, dx))
        if not F.within_limits(q):
            raise ValueError(f'{name} waypoint (r {r:.3f}, z {z:.3f}, pitch {pitch:.2f}) is outside the R6 joint '
                             f'limits from this base pose: {np.round(q, 3) if q is not None else "unreachable"}')
        out.append((name, q, seconds, grip))
    return out, dict(joint1=float(math.atan2(to_grip[1], to_grip[0])), reach=float(np.linalg.norm(to_grip)))


def check(targets, info, plan):
    problems = []
    if abs(info['joint1']) > MAX_JOINT1:
        problems.append(f"joint1 would turn {math.degrees(info['joint1']):+.0f} deg (limit {math.degrees(MAX_JOINT1):.0f})")
    if abs(info['reach'] - plan['grip'][0]) > MAX_REACH_ERROR:
        problems.append(f"grasp point {info['reach']*1000:.0f} mm from joint1, planned {plan['grip'][0]*1000:.0f} mm")
    for name, q, _, _ in targets:
        z = F.finger_lowest(*q[1:4])[1]
        if z < MIN_FINGER_Z:
            problems.append(f'{name}: lowest finger point {z*1000:.0f} mm (below {MIN_FINGER_Z*1000:.0f} mm)')
    return problems


def table(targets):
    lines = []
    for name, q, seconds, grip in targets:
        (r, z), pitch = F.fk(q)
        low = F.finger_lowest(*q[1:4])[1]
        lines.append(f'  {name:8s} reach {r*1000:4.0f} mm  fingertip {(z + F.SHOULDER_Z)*1000:4.0f} mm  '
                     f'lowest finger {low*1000:+4.0f} mm  wrist {math.degrees(pitch):3.0f} deg  '
                     f"gripper {'open' if grip > 0 else 'close'}  {seconds:.1f} s (sim)")
    return '\n'.join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--dock-log', type=Path, help='precise_dock log folder (default: newest)')
    parser.add_argument('--item', choices=['can_slim', 'pet_bottle', 'paper_pack'], help='Override the logged item')
    parser.add_argument('--execute', action='store_true', help='Move the arm (default: print the plan)')
    parser.add_argument('--yes', action='store_true', help='Do not ask before moving')
    parser.add_argument('--slow', type=float, default=2.5, help='Stage time = sim time x this (min 1.5 s)')
    parser.add_argument('--arrive', type=float, default=.04, help='Joint error (rad) counted as arrived')
    parser.add_argument('--no-imu', dest='imu', action='store_false', help='Ignore the base pitch')
    parser.add_argument('--force', action='store_true', help='Grasp even if the base moved since docking')
    parser.add_argument('--arm-calibration', type=Path)
    parser.add_argument('--joint2-offset', type=float)
    parser.add_argument('--no-arm-calibration', dest='arm_calibration_on', action='store_false')
    parser.add_argument('--sag-file', type=Path, default=real_arm.RUNS/'arm-sag.json')
    parser.add_argument('--no-sag-comp', dest='sag_comp', action='store_false')
    parser.add_argument('--log', type=Path, default=real_arm.RUNS/('grasp-' + datetime.now().strftime('%Y%m%d-%H%M%S')))
    args, ros_args = parser.parse_known_args()

    try:
        record, dock_path = latest_dock(args.dock_log)
    except (FileNotFoundError, ValueError) as exc:
        print(f'중단: {exc}', file=sys.stderr)
        return 1
    item = args.item or record['item']
    est, grip_xy = record['est'], record['grip_xy']
    if not est or grip_xy is None:
        print(f'중단: {dock_path}의 도킹 기록에 물체 추정값이 없습니다.', file=sys.stderr)
        return 1
    plan = item_plan(item, est)
    d2, d2_source = (real_arm.joint2_offset(args.arm_calibration, args.joint2_offset)
                     if args.arm_calibration_on else (0., 'off'))
    sag = real_arm.load_sag(args.sag_file, args.sag_comp)
    print(f"도킹 기록: {dock_path.parent.name} ({item}, {'세움' if est['pose'] == 'upright' else '눕힘'})", flush=True)
    print(f'팔 보정: 2번 관절 영점 {math.degrees(d2):+.2f}도 ({d2_source})', flush=True)

    import rclpy
    from builtin_interfaces.msg import Duration
    from control_msgs.action import FollowJointTrajectory
    from control_msgs.msg import JointTrajectoryControllerState
    from nav_msgs.msg import Odometry
    from rclpy.action import ActionClient
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu, JointState
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

    rclpy.init(args=ros_args)
    node = rclpy.create_node('project3_teacher_grasp')
    s = dict(joints=None, grip=None, grip_effort=None, odom=None, reference=None, tilt=None, grip_cmd=None, grip_sent=None)

    def on_joints(msg):
        m = dict(zip(msg.name, msg.position))
        if all(j in m for j in JOINTS):
            s['joints'] = (time.monotonic(), np.array([m[j] for j in JOINTS]))
        if GRIPPER in m:
            s['grip'] = (time.monotonic(), m[GRIPPER])
            i = list(msg.name).index(GRIPPER)
            s['grip_effort'] = msg.effort[i] if len(msg.effort) > i else None

    def on_controller(msg):
        m = dict(zip(msg.joint_names, msg.reference.positions))
        if all(j in m for j in JOINTS):
            s['reference'] = (time.monotonic(), np.array([m[j] for j in JOINTS]))

    def on_odom(msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        s['odom'] = (time.monotonic(), np.array([p.x, p.y, math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))]))

    def on_imu(msg):
        q = msg.orientation
        if msg.orientation_covariance[0] != -1 and abs(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w - 1) < .05:
            s['tilt'] = (time.monotonic(), math.asin(max(-1., min(1., 2*(q.w*q.y - q.z*q.x)))))

    node.create_subscription(JointState, 'joint_states', on_joints, qos_profile_sensor_data)
    node.create_subscription(JointTrajectoryControllerState, '/arm_controller/controller_state', on_controller,
                             qos_profile_sensor_data)
    node.create_subscription(Odometry, 'odom', on_odom, qos_profile_sensor_data)
    node.create_subscription(Imu, 'imu', on_imu, qos_profile_sensor_data)
    arm = ActionClient(node, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
    gripper = node.create_publisher(JointTrajectory, 'gripper_controller/joint_trajectory', 1)

    guard = real_arm.GripGuard()

    def grip_tick():
        """Keep the gripper target where real_arm.GripGuard wants it (contact, current regulation, torque loss)."""
        if s['grip_cmd'] is None or s['grip'] is None:
            return
        target = guard.update(s['grip_cmd'], s['grip'][1], time.monotonic(), s['grip_effort'])
        if abs(target - s['grip_sent']) > .0002:
            send_gripper(target, .1)

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=min(.05, max(end - time.monotonic(), 0.)))
            grip_tick()

    def spin_until(future, seconds):
        end = time.monotonic() + seconds
        while not future.done() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.05)
            grip_tick()

    def fresh(key, age=.8):
        return s[key] is not None and time.monotonic() - s[key][0] < age

    def duration(t):
        return Duration(sec=int(t), nanosec=int((t % 1)*1e9))

    def send_arm(q_sim, seconds):
        """Goal from the held command (no start drop) to the sag-compensated real target; returns the handle."""
        target = real_arm.compensate(real_arm.to_real(q_sim, d2), sag)
        start = s['reference'][1] if fresh('reference') else s['joints'][1]
        goal = FollowJointTrajectory.Goal(trajectory=JointTrajectory(joint_names=list(JOINTS), points=[
            JointTrajectoryPoint(positions=list(map(float, start)), time_from_start=Duration()),
            JointTrajectoryPoint(positions=list(map(float, target)), time_from_start=duration(seconds))]))
        future = arm.send_goal_async(goal)
        spin_until(future, 5.)
        if future.result() is None or not future.result().accepted:
            raise RuntimeError('팔 동작 서버가 명령을 거부했습니다.')
        return future.result()

    def send_gripper(position, seconds):
        position = real_arm.grip_command(position)
        s['grip_sent'] = position
        gripper.publish(JointTrajectory(joint_names=[GRIPPER], points=[JointTrajectoryPoint(
            positions=[float(position)], time_from_start=duration(seconds))]))

    def arrive(q_sim, seconds):
        """Wait for the move to finish, then until the arm is within --arrive or stops moving."""
        spin(seconds)
        end, last, still_since = time.monotonic() + seconds + 4., None, None
        while time.monotonic() < end:
            spin(.1)
            q = real_arm.to_sim(s['joints'][1], d2)
            if np.abs(q - q_sim).max() < args.arrive:
                break
            if last is not None and np.abs(q - last).max() < .003:
                still_since = still_since or time.monotonic()
                if time.monotonic() - still_since > 1.:
                    break
            else:
                still_since = None
            last = q
        return real_arm.to_sim(s['joints'][1], d2)

    trace = dict(dock_log=str(dock_path), item=item, est=est, grip_xy=grip_xy, joint2_offset=d2, sag=sag, stages=[])
    try:
        end = time.monotonic() + 8.
        while time.monotonic() < end and not all(fresh(k) for k in ('joints', 'odom', 'grip')):
            spin(.1)
        if not all(fresh(k) for k in ('joints', 'odom', 'grip')):
            raise RuntimeError('joint_states(팔+그리퍼)와 odom이 필요합니다 (ROS_DOMAIN_ID / peer 설정?)')
        pose = s['odom'][1].copy()
        dist = math.hypot(*(pose[:2] - record['pose'][:2]))
        turn = abs(math.remainder(pose[2] - record['pose'][2], math.tau))
        print(f'도킹 후 차체 이동: {dist*1000:.0f} mm, {math.degrees(turn):.1f}도', flush=True)
        if (dist > MAX_DOCK_ERROR[0] or turn > MAX_DOCK_ERROR[1]) and not args.force:
            raise RuntimeError('도킹한 뒤 차체가 움직였거나 odom이 초기화됐습니다. precise_dock을 다시 실행하세요 (--force로 무시).')
        tilt = s['tilt'][1] if args.imu and fresh('tilt') else 0.
        if abs(tilt) > math.radians(3):
            print(f'IMU 기울기 {math.degrees(tilt):+.1f}도가 커서 무시합니다.', flush=True)
            tilt = 0.
        targets, info = grasp_targets(plan, grip_xy, pose, tilt)
        trace.update(pose=pose.tolist(), tilt=tilt, joint1=info['joint1'], reach=info['reach'])
        print(f"잡을 지점: 팔 기준축에서 {info['reach']*1000:.0f} mm (계획 {plan['grip'][0]*1000:.0f} mm), "
              f"1번 관절 {math.degrees(info['joint1']):+.1f}도, 차체 기울기 {math.degrees(tilt):+.1f}도", flush=True)
        print(table(targets), flush=True)
        problems = check(targets, info, plan)
        if problems:
            raise RuntimeError('계획 거부: ' + '; '.join(problems))
        if not args.execute:
            print('계획만 출력했습니다 (--execute 없음). 팔은 움직이지 않았습니다.', flush=True)
            return 0
        if not args.yes and input('팔 주변을 비운 뒤 move 입력 시 잡기 시작, 그 외 취소 > ').strip() != 'move':
            print('취소했습니다.')
            return 0
        if not arm.wait_for_server(timeout_sec=8.):
            raise RuntimeError('팔 action 서버(/arm_controller/follow_joint_trajectory)가 없습니다.')
        end = time.monotonic() + 5.
        while gripper.get_subscription_count() == 0 and time.monotonic() < end:
            spin(.1)
        if gripper.get_subscription_count() == 0:
            raise RuntimeError('gripper_controller/joint_trajectory 구독자가 없습니다.')

        for i, (name, q, seconds, grip) in enumerate(targets):
            t = max(1.5, seconds*args.slow)
            if name == 'ready':
                t = 4.
            previous_grip = targets[i - 1][3] if i else None
            if grip != previous_grip:
                s['grip_cmd'] = grip
                send_gripper(grip, 1. if grip > 0 else 1.5)
            if name == 'close':
                spin(2.5)                    # grip_tick: stop at the item, then hold it at a moderate current
                if guard.contact is not None:
                    amps = '' if guard.current is None else f', 모터 전류 {guard.current*1000:.0f} mA'
                    print(f"그리퍼가 {guard.contact*1000:+.1f} mm에서 물체에 닿아 {s['grip_sent']*1000:+.1f} mm로 잡고 "
                          f"있습니다 (과부하 방지{amps}).", flush=True)
                    trace['grip_contact'], trace['grip_command'] = guard.contact, s['grip_sent']
                reached = real_arm.to_sim(s['joints'][1], d2)
            else:
                send_arm(q, t)
                reached = arrive(q, t)
            gap = s['grip'][1]
            if name == 'ready' and grip > 0 and not real_arm.gripper_opened(gap):
                raise RuntimeError(f'그리퍼가 열리지 않습니다 ({gap*1000:+.1f} mm, 열기 목표 {F.GRIP_OPEN*1000:+.0f} mm). '
                                   f'Dynamixel 과부하로 꺼졌을 수 있습니다: bringup을 끄고 OpenCR 전원을 껐다 켠 뒤, 손가락을 '
                                   f'손으로 몇 mm 벌려 두고 bringup을 다시 실행하세요.')
            if guard.contact is not None:
                if guard.lost and not trace.get('grip_lost'):
                    trace['grip_lost'] = name
                    amps = '' if guard.current is None else f', 전류 {guard.current*1000:.0f} mA'
                    print(f'경고: 그리퍼 모터 힘이 빠졌습니다 ({guard.contact*1000:+.1f} -> {gap*1000:+.1f} mm{amps}; 과부하 '
                          f'보호). 끝나면 bringup을 끄고 OpenCR 전원을 껐다 켜세요.', flush=True)
            (r, z), _ = F.fk(reached)
            print(f'{name:8s} 도착: 관절 오차 최대 {math.degrees(np.abs(reached - q).max()):.1f}도, '
                  f'손끝 {r*1000:.0f} mm / 높이 {(z + F.SHOULDER_Z)*1000:.0f} mm, 그리퍼 {gap*1000:+.1f} mm', flush=True)
            trace['stages'].append(dict(stage=name, target_sim=q.tolist(), reached_sim=reached.tolist(),
                                        gripper=gap, gripper_current=guard.current, gripper_sent=s['grip_sent'],
                                        grip_peak=guard.peak, seconds=t))
            if name == 'close' and real_arm.empty_close(gap, guard.current, F.GRIP_CLOSE):   # a carton also reaches -5 mm
                print('그리퍼가 끝까지 닫혔습니다: 물체를 잡지 못했습니다. 그래도 들어 올려 경로를 확인합니다.', flush=True)
                trace['empty_close'] = True
        held = (guard.contact is not None or (guard.current or 0.) > real_arm.GRIP_EMPTY_A) and not guard.lost \
            and not trace.get('empty_close')
        trace['held_at_end'] = held
        print('물체를 들고 준비 자세에 있습니다.' if held else '그리퍼가 비어 있습니다.', flush=True)
        if not args.yes and input('Enter: 그대로 유지, open: 그리퍼 열기 > ').strip() == 'open':
            s['grip_cmd'] = F.GRIP_OPEN
            send_gripper(F.GRIP_OPEN, 1.)
            spin(1.5)
        return 0
    except KeyboardInterrupt:
        print('\n중단했습니다. 팔은 마지막 명령 자세를 유지합니다.', flush=True)
        return 130
    except (RuntimeError, ValueError) as exc:
        print(f'중단: {exc}', file=sys.stderr, flush=True)
        return 1
    finally:
        args.log.mkdir(parents=True, exist_ok=True)
        (args.log/'grasp.json').write_text(json.dumps(trace, ensure_ascii=False, indent=2, default=float))
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
