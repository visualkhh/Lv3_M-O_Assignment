"""Capture-only robot_description transform (pure Python, no ROS imports).

Input: the URDF produced by the overlay v3 xacro (same args as pi_all.launch.py).
Output: the same URDF with
  - arm joint1..4 URDF <limit> lower/upper AND ros2_control position command min/max both set to
    LIM_CAPTURE (logical) + saved offsets (raw), so the ros2_control limiter (intersection of both) equals
    LIM_CAPTURE raw exactly (RESULT.md §7: overlay v3 intersects unshifted URDF limits with shifted command limits);
  - hardware plugin swapped to p3_capture_hardware with keep_arm_torque_on_deactivate=true and
    require_arm_inside_limits=true (hardware mode only; mock mode keeps mock_components for tests).
This URDF is for the capture bringup only (RSP ignores <limit>); never use it for IK/MoveIt or the pick path.
"""
import hashlib, json, math, os
import xml.etree.ElementTree as ET

ENVELOPE_ID = 'capture_side_v2'
# == lessons/13-react/capture_limits_v2.py LIM_CAPTURE_V2 (logical rad, pose B-left); test_capture_overlay_v2.py checks equality + SHA
LIM_CAPTURE = [(1.0712006122008506, 1.5947993877991493), (-0.3602964625997165, -0.1857635374002835),
               (1.0225535374002837, 1.1970864625997164), (-0.8947864625997165, -0.7202535374002835)]
LIMITS_SHA256 = '644ab4ec86526b552f3ec33b5058d2db55a14bd3b43a3241718f9d4fddd46816'
ARM = ('joint1', 'joint2', 'joint3', 'joint4')
ORIG_PLUGIN = 'turtlebot3_manipulation_hardware/TurtleBot3ManipulationSystemHardware'
MOCK_PLUGIN = 'mock_components/GenericSystem'
CAPTURE_PLUGIN = 'p3_capture_hardware/TurtleBot3ManipulationSystemHardware'
CAPTURE_PARAMS = {'keep_arm_torque_on_deactivate': 'true', 'require_arm_inside_limits': 'true'}


def limits_sha(limits=LIM_CAPTURE):
    return hashlib.sha256(json.dumps([[round(a, 9), round(b, 9)] for a, b in limits]).encode()).hexdigest()


def raw_limits(offsets):
    if len(offsets) != 4 or not all(isinstance(o, float) and math.isfinite(o) for o in offsets):
        raise ValueError('four finite saved offsets required')
    if limits_sha() != LIMITS_SHA256:
        raise ValueError('embedded LIM_CAPTURE does not match its SHA')
    out = [(lo + o, hi + o) for (lo, hi), o in zip(LIM_CAPTURE, offsets)]
    if any(not (-math.pi < a < b < math.pi) for a, b in out):
        raise ValueError('capture raw limits leave the motor range')
    return out


def raw_inside(raw, offsets):
    return len(raw) == 4 and all(a <= q <= b for q, (a, b) in zip(raw, raw_limits(offsets)))


def transform(urdf_xml, offsets, hardware=True):
    lim = raw_limits(offsets)
    root = ET.fromstring(urdf_xml)
    if root.tag != 'robot':
        raise ValueError('not a URDF robot')
    for name, (a, b) in zip(ARM, lim):
        js = [j for j in root.findall('joint') if j.get('name') == name]
        if len(js) != 1 or js[0].get('type') != 'revolute' or js[0].find('limit') is None:
            raise ValueError('URDF joint %s missing' % name)
        js[0].find('limit').set('lower', repr(a)); js[0].find('limit').set('upper', repr(b))
    systems = [s for s in root.findall('ros2_control') if s.findtext('hardware/plugin', '').strip() in (ORIG_PLUGIN, MOCK_PLUGIN)]
    if len(systems) != 1:
        raise ValueError('expected exactly one TurtleBot3 manipulation ros2_control block, got %d' % len(systems))
    sysel = systems[0]
    plugin = sysel.find('hardware/plugin')
    if hardware:
        if plugin.text.strip() != ORIG_PLUGIN:
            raise ValueError('hardware capture bringup needs the real OpenCR plugin, got %s' % plugin.text.strip())
        plugin.text = CAPTURE_PLUGIN
        hw = sysel.find('hardware')
        if any(p.get('name') in CAPTURE_PARAMS for p in hw.findall('param')):
            raise ValueError('capture params already present')
        for k, v in CAPTURE_PARAMS.items():
            e = ET.SubElement(hw, 'param', name=k); e.text = v
    for name, (a, b) in zip(ARM, lim):
        js = [j for j in sysel.findall('joint') if j.get('name') == name]
        ci = [c for c in (js[0].findall('command_interface') if len(js) == 1 else []) if c.get('name') == 'position']
        if len(ci) != 1:
            raise ValueError('ros2_control position command for %s missing' % name)
        ps = {p.get('name'): p for p in ci[0].findall('param')}
        if 'min' not in ps or 'max' not in ps:
            raise ValueError('command min/max for %s missing' % name)
        ps['min'].text = repr(a); ps['max'].text = repr(b)
    return ET.tostring(root, encoding='unicode')


def describe(urdf_xml):
    """Effective (URDF limit ∩ command min/max) per arm joint, as ros2_control's limiter will see it."""
    root = ET.fromstring(urdf_xml); out = {}
    for name in ARM:
        lj = [j for j in root.findall('joint') if j.get('name') == name][0].find('limit')
        ci = [c for s in root.findall('ros2_control') for j in s.findall('joint') if j.get('name') == name
              for c in j.findall('command_interface') if c.get('name') == 'position'][0]
        ps = {p.get('name'): float(p.text) for p in ci.findall('param') if p.get('name') in ('min', 'max')}
        out[name] = (max(float(lj.get('lower')), ps['min']), min(float(lj.get('upper')), ps['max']))
    return out


def holders(device):
    """PIDs whose open fds resolve to the same file as `device` (port-free check, no fuser dependency)."""
    target = os.path.realpath(device); out = []
    for pid in filter(str.isdigit, os.listdir('/proc')):
        try:
            for fd in os.listdir('/proc/%s/fd' % pid):
                if os.path.realpath('/proc/%s/fd/%s' % (pid, fd)) == target:
                    out.append(int(pid)); break
        except OSError:
            continue
    return out


# ---- DEMO PICK (12-08, Lv3 DEMO-FRONT-SMOOTH-01 L1·L2): 실제로 쓰는 한계와 그 SHA ----
# 최소 상자 = LIM_R6(URDF) ∪ front±.15 ∪ B±.15 ∪ front↔B 전이(j1만). j1 위쪽은 모터 raw < π가 되게 2.375293.
# 촬영 envelope(capture_side_v2) SHA를 주장하지 않는다. 켤 때 '범위 안' 검사(require_arm_inside_limits)는 true 유지
# → 접힘(j3 논리 1.39/1.69 > 1.25982)·크게 처진 상태에서는 켜지지 않음. enforce_command_limits false는 시연 한정.
ENVELOPE_ID = 'demo_pick_wide'
LIM_CAPTURE = [(-2.827433388, 2.375293), (-1.790707813, 1.12), (-0.942477796, 1.25982), (-1.3, 0.35)]
LIMITS_SHA256 = '3856c7fc987d071f5f38b7d2de5c65abcaa6f604f54a1291f10d84db4f846b8b'


def limits_sha(limits=None):
    limits = LIM_CAPTURE if limits is None else limits
    return hashlib.sha256(json.dumps([[round(a, 9), round(b, 9)] for a, b in limits]).encode()).hexdigest()


assert limits_sha() == LIMITS_SHA256
