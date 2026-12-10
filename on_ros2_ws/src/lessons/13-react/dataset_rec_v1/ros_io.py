"""DATASET-REC-01: small rclpy helpers (subscribe-only sampling, parameter read/set, graph queries).

Every node made here is created with enable_rosout=False and start_parameter_services=False, so its only publisher is the
rclpy built-in /parameter_events (D3 infrastructure). Nothing here creates a data publisher.
"""
import time

import numpy as np


def _param_value(pv):
    # rcl_interfaces/ParameterValue -> python
    t = pv.type
    return {1: pv.bool_value, 2: pv.integer_value, 3: pv.double_value, 4: pv.string_value}.get(t, None)


class Probe:
    def __init__(self, name='dataset_rec_probe'):
        import rclpy
        from rclpy.node import Node
        if not rclpy.ok():
            rclpy.init()
        self.rclpy = rclpy
        self.node = Node(name, enable_rosout=False, start_parameter_services=False)

    def close(self):
        self.node.destroy_node()
        if self.rclpy.ok():
            self.rclpy.shutdown()

    def spin_for(self, secs):
        t_end = time.monotonic() + secs
        while time.monotonic() < t_end:
            self.rclpy.spin_once(self.node, timeout_sec=0.02)

    # ---------- graph ----------
    def topics(self):
        return {n: ts for n, ts in self.node.get_topic_names_and_types()}

    def node_publishers(self, node_name, ns='/'):
        return [t for t, _ in self.node.get_publisher_names_and_types_by_node(node_name, ns)]

    def nodes(self):
        return self.node.get_node_names_and_namespaces()

    # ---------- sampling ----------
    def sample(self, table, secs):
        """Subscribe to table topics for secs. -> (rates Hz, samples dict, bytes/s per topic)."""
        from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
        from sensor_msgs.msg import CameraInfo, CompressedImage, JointState
        from nav_msgs.msg import Odometry
        stamps = {t: [] for t in table}
        sizes = {t: 0 for t in table}
        first = {}
        subs = []
        for t, (kind, _, _) in table.items():
            typ = {'jpeg': CompressedImage, 'png16': CompressedImage, 'info': CameraInfo}.get(kind)
            if typ is None:
                typ = Odometry if t.endswith('odom') else JointState

            def cb(m, t=t, kind=kind):
                stamps[t].append(time.monotonic())
                if kind in ('jpeg', 'png16'):
                    sizes[t] += len(m.data)
                if t not in first:
                    first[t] = m
            subs.append(self.node.create_subscription(typ, t, cb, qos_profile_sensor_data))
        self.spin_for(secs)
        for s in subs:
            self.node.destroy_subscription(s)
        rates, bps, samples = {}, {}, {}
        for t, ts in stamps.items():
            rates[t] = len(ts) / secs     # over the whole window: a stream that stops inside the window fails
            span = (ts[-1] - ts[0]) if len(ts) > 1 else 0.0
            bps[t] = sizes[t] / span if span > 0 else 0.0
            m = first.get(t)
            kind = table[t][0]
            if m is None:
                samples[t] = None
            elif kind in ('jpeg', 'png16'):
                samples[t] = decode_compressed(m)
            elif kind == 'info':
                samples[t] = dict(w=m.width, h=m.height, k=list(m.k), d=list(m.d))
            else:
                samples[t] = dict(received=True)
        return rates, samples, bps

    def wait_latched(self, topic, typ, secs=3.0):
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
        q = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       history=HistoryPolicy.KEEP_LAST)
        got = []
        s = self.node.create_subscription(typ, topic, lambda m: got.append(m), q)
        t_end = time.monotonic() + secs
        while time.monotonic() < t_end and not got:
            self.rclpy.spin_once(self.node, timeout_sec=0.05)
        self.node.destroy_subscription(s)
        return got[0] if got else None

    def latest(self, topic, typ, secs=3.0, qos=None):
        from rclpy.qos import qos_profile_sensor_data
        got = []
        s = self.node.create_subscription(typ, topic, lambda m: got.append(m), qos or qos_profile_sensor_data)
        t_end = time.monotonic() + secs
        while time.monotonic() < t_end and not got:
            self.rclpy.spin_once(self.node, timeout_sec=0.05)
        self.node.destroy_subscription(s)
        return got[-1] if got else None

    def collect(self, topic, typ, secs):
        from rclpy.qos import qos_profile_sensor_data
        got = []
        s = self.node.create_subscription(typ, topic, lambda m: got.append(m), qos_profile_sensor_data)
        self.spin_for(secs)
        self.node.destroy_subscription(s)
        return got

    # ---------- parameters ----------
    def _call(self, srv_type, name, req, timeout=3.0):
        cli = self.node.create_client(srv_type, name)
        try:
            if not cli.wait_for_service(timeout_sec=timeout):
                return None
            fut = cli.call_async(req)
            t_end = time.monotonic() + timeout
            while time.monotonic() < t_end and not fut.done():
                self.rclpy.spin_once(self.node, timeout_sec=0.05)
            return fut.result() if fut.done() else None
        finally:
            self.node.destroy_client(cli)

    def list_params(self, node):
        from rcl_interfaces.srv import ListParameters
        r = self._call(ListParameters, f'{node}/list_parameters', ListParameters.Request())
        return None if r is None else list(r.result.names)

    def get_params(self, node, names):
        from rcl_interfaces.srv import GetParameters
        req = GetParameters.Request()
        req.names = list(names)
        r = self._call(GetParameters, f'{node}/get_parameters', req)
        if r is None:
            return None
        return {n: _param_value(v) for n, v in zip(names, r.values)}

    def all_params(self, node):
        names = self.list_params(node)
        if names is None:
            return None
        return self.get_params(node, names) or {}

    def set_param(self, node, name, value):
        from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType
        from rcl_interfaces.srv import SetParameters
        pv = ParameterValue()
        if isinstance(value, bool):
            pv.type, pv.bool_value = ParameterType.PARAMETER_BOOL, value
        elif isinstance(value, int):
            pv.type, pv.integer_value = ParameterType.PARAMETER_INTEGER, value
        else:
            pv.type, pv.string_value = ParameterType.PARAMETER_STRING, str(value)
        req = SetParameters.Request()
        req.parameters = [Parameter(name=name, value=pv)]
        r = self._call(SetParameters, f'{node}/set_parameters', req)
        return bool(r and r.results and r.results[0].successful)


def decode_compressed(m):
    import cv2
    fmt = m.format
    buf = np.frombuffer(bytes(m.data), np.uint8)
    img = cv2.imdecode(buf, cv2.IMREAD_UNCHANGED)
    if img is None:
        return dict(fmt=fmt, w=None, h=None, dtype=None)
    return dict(fmt=fmt, w=int(img.shape[1]), h=int(img.shape[0]), dtype=str(img.dtype))


def decode_to_gray(m):
    import cv2
    img = cv2.imdecode(np.frombuffer(bytes(m.data), np.uint8), cv2.IMREAD_GRAYSCALE)
    return img
