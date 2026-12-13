#!/usr/bin/env python3
"""Close the real gripper on an item held between the fingers and record where it stops (runs ON THE PI).

Sends the gripper to its closed limit over 1.0 s, watches /joint_states (position, effort) at full rate and calls it
contact when the motor current passes --contact-a (or the gripper stands still above the target). It then holds where
it is for 0.5 s, reads it, and opens to 0.019. First version waited for a stall only: an empty 7 g slim can (52 mm)
was squeezed to 32 mm (2026-12-09 20:25, current 0.3 A at 46 mm, 0.9 A at 37 mm) -- thin items yield, never stall.
Also recorded: where the current first rose (touch, > --touch-a). Appends one JSON line per probe to OUT.

  python3 grip_probe.py OUT.jsonl LABEL [--close -0.0055] [--open 0.019]
"""
import argparse
import json
import time

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

JOINT = 'gripper_left_joint'


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('out')
    p.add_argument('label')
    p.add_argument('--close', type=float, default=-.0055)
    p.add_argument('--open', type=float, default=.019)
    p.add_argument('--push', type=float, default=1.0, help='max seconds pushing after the close starts to stall')
    p.add_argument('--contact-a', type=float, default=.25, help='current (A) that ends the close')
    p.add_argument('--touch-a', type=float, default=.08, help='current (A) taken as the first touch')
    args = p.parse_args()
    rclpy.init()
    node = rclpy.create_node('grip_probe')
    trace = []
    t0 = time.monotonic()

    def on_js(m):
        if JOINT in m.name:
            i = m.name.index(JOINT)
            trace.append([time.monotonic() - t0, m.position[i], m.effort[i] if len(m.effort) > i else float('nan')])

    node.create_subscription(JointState, '/joint_states', on_js, 50)
    client = ActionClient(node, FollowJointTrajectory, '/gripper_controller/follow_joint_trajectory')
    if not client.wait_for_server(10.):
        raise SystemExit('no gripper action server')

    def goal(target, seconds):
        g = FollowJointTrajectory.Goal()
        g.trajectory.joint_names = [JOINT]
        g.trajectory.points = [JointTrajectoryPoint(positions=[float(target)],
                                                    time_from_start=Duration(sec=int(seconds), nanosec=int(seconds % 1*1e9)))]
        f = client.send_goal_async(g)
        rclpy.spin_until_future_complete(node, f, timeout_sec=3.)
        return f.result()

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.01)

    spin(.5)
    if not trace:
        raise SystemExit('no /joint_states with the gripper')
    start = trace[-1][1]
    t_close = time.monotonic() - t0
    goal(args.close, 1.0)
    contact = None
    while time.monotonic() - t0 < t_close + 1.0 + args.push:
        rclpy.spin_once(node, timeout_sec=.01)
        now = time.monotonic() - t0
        recent = [r for r in trace if r[0] >= now - .3]
        if trace[-1][2] > args.contact_a:
            contact = trace[-1][1]
            break
        if now - t_close > .4 and len(recent) >= 3 and max(r[1] for r in recent) - min(r[1] for r in recent) < .0002 \
                and recent[-1][1] > args.close + .0005:
            contact = recent[-1][1]
            break
        if trace[-1][1] <= args.close + .0003:
            break
    pushed = time.monotonic() - t0 - t_close
    reached = trace[-1][1]
    hold = contact if contact is not None else reached
    goal(hold, .2)                                   # stop pushing: hold where it stopped
    spin(.5)
    held = trace[-1][1]
    effort = [r[2] for r in trace if r[0] >= t_close]
    touch = next((r[1] for r in trace if r[0] >= t_close and r[2] > args.touch_a), None)
    goal(args.open, 1.0)
    spin(1.3)
    rec = dict(label=args.label, time=time.strftime('%Y-%m-%d %H:%M:%S'), start=start, contact=contact, held=held,
               reached_close=reached <= args.close + .0003, pushed_s=round(pushed, 2),
               peak_effort=max(effort) if effort else None, gap_mm=round(38.9 + 1.636*held*1000, 1),
               touch=touch, touch_gap_mm=round(38.9 + 1.636*touch*1000, 1) if touch is not None else None,
               trace=[r for r in trace if r[0] >= t_close - .2])
    with open(args.out, 'a') as f:
        f.write(json.dumps(rec) + '\n')
    print(f"{args.label}: {'contact' if contact is not None else 'no contact (closed fully)'} at "
          f"{held*1000:+.2f} mm (jaw ~{rec['gap_mm']} mm), first touch jaw ~{rec['touch_gap_mm']} mm, pushed {pushed:.2f} s, peak effort {rec['peak_effort']}, "
          f"now open {trace[-1][1]*1000:+.1f} mm", flush=True)
    node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
