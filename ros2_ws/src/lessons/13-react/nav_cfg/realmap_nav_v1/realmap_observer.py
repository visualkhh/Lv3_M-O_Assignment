#!/usr/bin/env python3
"""NAV-14B-01 observer: compare_observer logic with prereg start/goal, 1 Hz /cmd_vel publisher check
(only pi_exec allowed) and N3 Pi safety parameter record. Publishes /initialpose and the goal only;
creates no /cmd_vel or /nav_cmd_vel publisher."""
import argparse
import json
import math
import os
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'compare_dwb_rpp'))
from compare_prepare import prepare, LifecyclePoll  # noqa: E402

ALLOWED_CMD_VEL = [('pi_exec', '/')]


def publishers_ok(infos):
    """Exactly one /cmd_vel publisher endpoint and it belongs to the mock Pi executor."""
    names = sorted((i.node_name, i.node_namespace) for i in infos)
    return names == ALLOWED_CMD_VEL, names


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--out', required=True)
    p.add_argument('--start', type=float, nargs=3, required=True)
    p.add_argument('--goal', type=float, nargs=3, required=True)
    p.add_argument('--timeout', type=float, default=180.)
    a = p.parse_args()
    if os.environ.get('ROS_DOMAIN_ID') not in ('77', '78') or not os.environ.get('P3_NAV_COMPARE_RUN'):
        raise RuntimeError('isolation required')
    import rclpy
    from rclpy.node import Node
    from rclpy.action import ActionClient
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import PoseWithCovarianceStamped, TwistStamped
    from nav2_msgs.action import NavigateToPose
    from sensor_msgs.msg import LaserScan
    from lifecycle_msgs.srv import GetState
    from rcl_interfaces.srv import GetParameters
    import tf2_ros
    from rclpy.time import Time
    sx, sy, syaw = a.start
    gx, gy, gyaw = a.goal
    out = Path(a.out)
    streams = {'scan': [], 'cmd': [], 'tf': []}
    result = {'outcome': 'observer_error', 'error': None, 'start': None, 'end': None, 'streams': streams,
              'start_pose': a.start, 'goal_pose': a.goal, 'cmd_vel_checks': [], 'cmd_vel_invalid': None,
              'nav_cmd_vel_publishers': None, 'pi_params': None}
    node = None
    client = None
    goal_handle = None
    rclpy.init()
    try:
        node = Node('p3_realmap_observer')

        def scan(m):
            now = time.monotonic()
            age = (node.get_clock().now().nanoseconds - (m.header.stamp.sec * 10**9 + m.header.stamp.nanosec)) / 1e9
            if 0 <= age <= .5:
                streams['scan'].append(now)
        node.create_subscription(LaserScan, '/scan', scan, qos_profile_sensor_data)
        node.create_subscription(TwistStamped, '/nav_cmd_vel', lambda m: streams['cmd'].append(time.monotonic()), 10)
        buf = tf2_ros.Buffer()
        tf2_ros.TransformListener(buf, node)
        pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        client = ActionClient(node, NavigateToPose, '/navigate_to_pose')
        last_check = [0.]

        def check_cmd_vel(force=False):
            now = time.monotonic()
            if not force and now - last_check[0] < 1.:
                return
            last_check[0] = now
            ok, names = publishers_ok(node.get_publishers_info_by_topic('/cmd_vel'))
            result['cmd_vel_checks'].append({'t': now, 'ok': ok, 'publishers': names})
            if not ok:
                result['cmd_vel_invalid'] = names
                raise RuntimeError(f'/cmd_vel publishers not exactly pi_exec: {names}')

        def spin():
            rclpy.spin_once(node, timeout_sec=.05)
            if result['start'] is not None or len(result['cmd_vel_checks']) == 0:
                check_cmd_vel()

        def future_done(f, until):
            while not f.done() and time.monotonic() < until:
                spin()
            if not f.done():
                raise TimeoutError('service/action response timeout')
            return f.result()
        services = {name: node.create_client(GetState, f'/{name}/get_state')
                    for name in ('amcl', 'controller_server', 'planner_server', 'bt_navigator')}
        diag = {'last_lifecycle_state': {}}
        result['preparation'] = diag
        poller = LifecyclePoll(services, GetState.Request, diag)

        def initialize():
            if pub.get_subscription_count() == 0:
                return False
            m = PoseWithCovarianceStamped()
            m.header.frame_id = 'map'
            m.pose.pose.position.x, m.pose.pose.position.y = sx, sy
            m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(syaw / 2), math.cos(syaw / 2)
            m.pose.covariance[0] = m.pose.covariance[7] = .05**2
            m.pose.covariance[35] = math.radians(5)**2
            for _ in range(3):
                pub.publish(m)
            return True

        def pose():
            try:
                t = buf.lookup_transform('map', 'base_footprint', Time())
                age = (node.get_clock().now().nanoseconds - (t.header.stamp.sec * 10**9 + t.header.stamp.nanosec)) / 1e9
                if not -1.1 <= age <= .5:
                    return None
                z, w = t.transform.rotation.z, t.transform.rotation.w
                q = (t.transform.translation.x, t.transform.translation.y, 2 * math.atan2(z, w))
                if not all(math.isfinite(v) for v in q):
                    return None
                streams['tf'].append(time.monotonic())
                return q
            except tf2_ros.TransformException:
                return None
        stable_since = None

        def stable():
            nonlocal stable_since
            q = pose()
            now = time.monotonic()
            good = q and math.hypot(q[0] - sx, q[1] - sy) < .2 and abs(math.remainder(q[2] - syaw, 2 * math.pi)) < .2
            good = good and streams['scan'] and now - streams['scan'][-1] < .5
            stable_since = (stable_since or now) if good else None
            return bool(stable_since and now - stable_since >= 1)
        prepare(lambda: poller.active('amcl'), initialize, stable, poller.active, client.server_is_ready, spin, diag)
        # N3: Pi front-stop rule on (read only).
        pc = node.create_client(GetParameters, '/pi_exec/get_parameters')
        req = GetParameters.Request()
        req.names = ['safety', 'stop_dist', 'slow_dist', 'front_half_deg', 'cmd_topic']
        until = time.monotonic() + 5
        while not pc.service_is_ready() and time.monotonic() < until:
            spin()
        vals = future_done(pc.call_async(req), time.monotonic() + 3).values
        result['pi_params'] = {n: (v.bool_value, v.double_value, v.string_value)[[1, 3, 4].index(v.type)]
                               if v.type in (1, 3, 4) else None for n, v in zip(req.names, vals)}
        if result['pi_params'].get('safety') is not True:
            raise RuntimeError(f'N3: Pi safety not on: {result["pi_params"]}')
        result['nav_cmd_vel_publishers'] = sorted((i.node_name, i.node_namespace)
                                                  for i in node.get_publishers_info_by_topic('/nav_cmd_vel'))
        check_cmd_vel(force=True)
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = node.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = gx, gy
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(gyaw / 2), math.cos(gyaw / 2)
        result['start'] = time.monotonic()
        goal_handle = future_done(client.send_goal_async(goal), time.monotonic() + 3)
        if not goal_handle.accepted:
            raise RuntimeError('goal rejected')
        f = goal_handle.get_result_async()
        until = result['start'] + a.timeout
        while not f.done() and time.monotonic() < until:
            spin()
            pose()
        result['end'] = time.monotonic()
        if not f.done():
            result['outcome'] = 'timeout'
            future_done(goal_handle.cancel_goal_async(), time.monotonic() + 2)
        else:
            reply = f.result()
            result['action_status'] = reply.status
            result['outcome'] = 'action_succeeded' if reply.status == 4 else 'action_failed'
        check_cmd_vel(force=True)
        result['last_map_pose'] = pose()
    except BaseException as e:
        result['error'] = f'{type(e).__name__}: {e}'
        result['end'] = time.monotonic()
        if node and goal_handle and goal_handle.accepted:
            try:
                f = goal_handle.cancel_goal_async()
                end = time.monotonic() + 2
                while not f.done() and time.monotonic() < end:
                    rclpy.spin_once(node, timeout_sec=.05)
            except Exception:
                pass
    finally:
        errors = []
        for action in (lambda: client.destroy() if client else None, lambda: node.destroy_node() if node else None,
                       lambda: rclpy.shutdown() if rclpy.ok() else None):
            try:
                action()
            except Exception as e:
                errors.append(str(e))
        if errors:
            result['error'] = str(result.get('error')) + ' cleanup:' + str(errors)
        (out / 'observer.json').write_text(json.dumps(result, indent=2))
    return 2 if result['error'] else 0


if __name__ == '__main__':
    raise SystemExit(main())
