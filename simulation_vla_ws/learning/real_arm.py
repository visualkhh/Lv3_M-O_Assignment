"""Shared real-arm helpers for learning/ros_student.py and learning/precise_dock.py (numpy only, no ROS).

  joint2_offset(...)  Joint2 zero offset d fitted to the ruler calibration (tools/calibrate_arm.py). The real
                      fingers sit ~24 mm below the model at the same encoder angles; simulated angles are
                      sim = real + d on joint2, commands go out as real = sim - d.
  load_sag(...)       Gravity sag gains from tools/measure_sag.py; compensate() aims below a target so the
                      loaded arm settles on it.
  UrdfChain           Forward kinematics from robot/project3.urdf (wrist D435 on link5). The Pi's
                      robot_state_publisher is often launched without project3_cameras:=true and then places
                      camera_link on the base front, so the camera pose is computed here from the joints instead.
"""
import json
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'sim'))
import floor_grasp as F   # noqa: E402

RUNS = Path.home()/'waffle_mpx/learning_runs'
URDF = ROOT/'robot/project3.urdf'


def joint2_offset(path=None, override=None):
    """(d rad, description). path None: newest learning_runs/arm-calibration-*.json."""
    if override is not None:
        return float(override), 'command line'
    path = path or max(RUNS.glob('arm-calibration-*.json'), default=None, key=lambda f: f.stat().st_mtime)
    if path is None or not Path(path).exists():
        raise FileNotFoundError('no arm calibration file (tools/calibrate_arm.py)')
    samples = json.loads(Path(path).read_text())['samples']
    d, rms = F.fit_joint_offset([s['encoder_rad'] for s in samples], [s['base_pitch_rad'] for s in samples],
                                [s['measured'][0] / 1000 for s in samples], joint=1)
    if not abs(d) <= .15:
        raise ValueError(f'joint2 offset {d:.3f} rad from {path} is implausible; check the calibration')
    return d, f'{Path(path).name}, {len(samples)} heights, rms {rms*1000:.1f} mm'


def to_real(q4, d2):
    q = np.array(q4, float); q[1] -= d2
    return q


def to_sim(q4, d2):
    q = np.array(q4, float); q[1] += d2
    return q


def load_sag(path=RUNS/'arm-sag.json', enabled=True):
    sag = dict(k2=.042, k3=.073)
    if path is not None and Path(path).exists():
        sag.update({k: v for k, v in json.loads(Path(path).read_text()).items() if k in ('k2', 'k3')})
    return sag if enabled else dict(k2=0., k3=0.)


def compensate(q4, sag):
    """Command below the target by k * gravity torque so the loaded arm settles on it."""
    q = np.array(q4, float)
    t2, t3 = F.gravity_torques(*q[1:4])
    q[1] -= sag['k2']*t2
    q[2] -= sag['k3']*t3
    return q


def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr],
                     [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr],
                     [-sp, cp*sr, cp*cr]])


def _axis_angle(axis, a):
    k = np.asarray(axis, float) / np.linalg.norm(axis)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(a)*K + (1 - math.cos(a))*K@K


class UrdfChain:
    """base -> tip joint chain of a URDF; fk(joints) -> 4 x 4 (column vectors, p_base = T @ p_tip)."""

    def __init__(self, tip, base='base_footprint', urdf=URDF):
        joints = {j.find('child').get('link'): j for j in ET.parse(urdf).getroot().findall('joint')}
        chain, link = [], tip
        while link != base:
            if link not in joints:
                raise ValueError(f'{tip} is not below {base} in {urdf}')
            j = joints[link]
            o = j.find('origin')
            T = np.eye(4)
            if o is not None:
                T[:3, :3] = _rpy(*map(float, (o.get('rpy') or '0 0 0').split()))
                T[:3, 3] = list(map(float, (o.get('xyz') or '0 0 0').split()))
            ax = j.find('axis')
            chain.append((j.get('name'), j.get('type'), T,
                          np.array(list(map(float, ax.get('xyz').split()))) if ax is not None else None))
            link = j.find('parent').get('link')
        self.chain = chain[::-1]

    def fk(self, joints):
        T = np.eye(4)
        for name, kind, origin, axis in self.chain:
            T = T @ origin
            if kind in ('revolute', 'continuous'):
                R = np.eye(4); R[:3, :3] = _axis_angle(axis, joints[name])
                T = T @ R
            elif kind == 'prismatic':
                P = np.eye(4); P[:3, 3] = axis*joints[name]
                T = T @ P
        return T


# camera_link -> camera_color_optical_frame as published by the D435 driver (2026-12-04): 15 mm to the left,
# optical axes (z forward, x right, y down). Used if TF does not provide it.
CAMERA_LINK_TO_OPTICAL = np.array([[0., 0., 1., -.0003], [-1., 0., 0., .0149], [0., -1., 0., 0.], [0., 0., 0., 1.]])


def planar(x, y, yaw):
    T = np.eye(4)
    T[:2, :2] = [[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]]
    T[:2, 3] = x, y
    return T


GRIP_SQUEEZE = .0008    # m past the contact point to start with (and to keep when no current is reported)
GRIP_LOST = .0025       # m the fingers may spring back open while closed before torque counts as lost
GRIP_HOLD = (.12, .30)  # A: motor current band kept while holding (~0.2 A is ~10 N at the fingers)
GRIP_CONTACT_A = .50    # A: a closing gripper drawing this much has met something
# A: a gripper at its closed limit drawing more than this holds something. tools/grip_probe.py 2026-12-09: empty close
# 0.013 A; a 34 mm paper pack is squeezed to the closed limit (30.5 mm) at 0.24 A (wide side 0.34 A), so the position
# alone cannot tell a held carton from an empty close.
GRIP_EMPTY_A = .06


def empty_close(position, current, closed=None, margin=.0012):
    """Gripper closed on nothing: at its closed limit (default GRIP_COMMAND[0]) and, when the current is reported,
    drawing next to nothing."""
    closed = GRIP_COMMAND[0] if closed is None else closed
    return position < closed + margin and (current is None or current < GRIP_EMPTY_A)
# The robot's gripper command limits (Pi URDF). A target outside them makes ros2_control log "Command of at least
# one joint is out of limits" every second (2026-12-05 18:12, squeeze past a -2.4 mm contact).
# 2026-12-09: lower limit -3 -> -5.5 mm on the Pi. Measured jaw gap: 34 mm at -0.003, 70 mm at 0.019
# (gap = 38.9 mm + 1.636 mm per mm of command), so -0.0055 closes to 30 mm (35 mm paper packs need the squeeze).
GRIP_COMMAND = (-.0055, .020)


def grip_command(position):
    """Gripper target clamped to what the robot accepts."""
    return float(min(max(position, GRIP_COMMAND[0]), GRIP_COMMAND[1]))


def tip_error(a, b):
    """Fingertip distance (m) between two arm poses (joint1-4): radial / height plus sideways from joint1."""
    (ra, za), _ = F.fk(np.asarray(a, float)); (rb, zb), _ = F.fk(np.asarray(b, float))
    return float(np.hypot(np.hypot(ra - rb, za - zb), ra * (a[0] - b[0])))


class ArrivalGuard:
    """Hold the gripper open until the arm has arrived (code around the student, 2026-12-06).

    The student closes when its joint readings look like the grasp. On the real arm the readings drooped 4-10 deg
    per joint past the commands (sag beyond the model, wrist lag) and v8 closed 46 mm low / 28 mm short of the tip it
    asked for. When the student starts to close (its gripper action below open - 2 mm while the fingers are still
    open), the arm pose it asks for at that moment becomes the goal. The goal is then FIXED: the student plans
    relative to the measured joints (it asks "1 deg further left, a little lower" every step), so chasing its fresh
    requests while correcting the arm ran away (2026-12-06 13:48-13:51, three runs: joint1 turned +3-5 deg while
    the fingers closed and knocked the carton, corrections ran into their limits, 4 s timeouts). Until the measured
    tip is within `tol` of the goal (at most `wait` s) the gripper stays open; joints 2-4 get an integrated
    correction (bias) for the droop, joint1 none (no gravity on it, it tracked within 1 deg). While the fingers then
    close (down to `track_until` m, or contact) the goal and the correction stay; after that the student has the arm
    again, with the correction frozen.

    reach: the frozen goal is moved this far further out (same height and wrist angle) before the hold, so the jaws
    slide in horizontally at grasp height, after the descent. 2026-12-06 14:15 (upright can, dock-20261206-141502):
    the jaws closed 11 mm short of the can centre (estimate 5 mm short of a circle fit to the can's side, arm 6 mm
    short of the request) and the can slipped out forward. Not more than about 10 mm: with the item centred on the
    jaws the gripper body between the finger roots is only 11-12 mm from its near face (three real runs)."""
    BIAS_MAX = np.array([0., .12, .20, .20])

    def __init__(self, tol=.015, wait=4., gain=1., track_until=.005, reach=0.):
        self.tol, self.wait, self.gain, self.track_until, self.reach = tol, wait, gain, track_until, reach
        self.reached = 0.               # how far the goal was actually moved out (m)
        self.bias = np.zeros(4)
        self.goal = None
        self.since = None
        self.arrived = None
        self.released = False

    def _nudge(self, dt, measured):
        self.bias += np.clip(self.gain * dt * (self.goal - measured[:4]), -.02, .02)
        np.clip(self.bias, -self.BIAS_MAX, self.BIAS_MAX, out=self.bias)

    def step(self, t, dt, measured, target, action_grip, grip_command, contact=False):
        """measured / target: joint1-4 + gripper (sim frame), target = what the student asks now; contact: the
        fingers touch the item (GripGuard). Returns (arm joint1-4 to command, gripper command, info dict or None)."""
        arm = np.asarray(target[:4], float)
        if self.tol <= 0 or self.released:
            return arm, target[4], None
        if self.arrived is not None:
            if not self.arrived['timed_out'] and measured[4] > self.track_until and not contact:   # fingers closing
                self._nudge(dt, measured)
                return self.goal.copy(), target[4], dict(holding=False, tracking=True, error_m=tip_error(measured[:4], self.goal))
            self.released = True
            return arm, target[4], None
        if action_grip >= F.GRIP_OPEN - .002 or measured[4] <= F.GRIP_OPEN - .004:
            return arm, target[4], None
        if self.since is None:
            self.since, self.goal = t, arm.copy()
            if self.reach:
                (x, z), pitch = F.fk(arm)
                out = F.ik(x + self.reach, z, pitch, arm[0])
                if F.within_limits(out, .02):
                    self.goal, self.reached = out, self.reach
        error = tip_error(measured[:4], self.goal)
        waited = t - self.since
        if error > self.tol and waited < self.wait:
            self._nudge(dt, measured)
            return self.goal.copy(), grip_command, dict(holding=True, error_m=error, waited_s=waited)
        self.arrived = dict(error_m=error, waited_s=waited, bias_deg=np.degrees(self.bias).tolist(),
                            timed_out=bool(error > self.tol))
        if self.arrived['timed_out']:
            self.released = True
            return arm, target[4], dict(holding=False, **self.arrived)
        return self.goal.copy(), target[4], dict(holding=False, **self.arrived)


class StallClose:
    """Close the gripper when the student has stopped low with the gripper open (code around the student, 2026-12-06).

    Lying items on the real arm (v8-real-1206-145534 carton, -145729 PET): the student asked for its lying grasp
    (tool r 274 / z 55 mm), but joint2 could not hold the stretched arm (7 deg past the command) and it sank until the
    fingers stood on the floor, 18 mm short and 30 mm low. v8 closes when the joint readings look like its grasp, so
    it waited there with the gripper open for 4-5 s until the run ended (PET: never asked to close; carton: asked at
    9.2 s, too late). Lying items are held along their long axis, so closing where the arm stopped still holds them.

    step() -> True once (and from then on) when, after `after_s` s of student control: the fingers are open, the
    student is not closing, the lowest finger point is below `low_m` m (a floor-level grasp: upright grasps close
    with the fingers 40-60 mm up and are left to the student), and the fingertip has moved less than `still_m` m
    in the last `still_s` s."""

    def __init__(self, still_s=1.5, still_m=.006, low_m=.025, after_s=4.):
        self.still_s, self.still_m, self.low_m, self.after_s = still_s, still_m, low_m, after_s
        self.history = []
        self.since = None

    def step(self, elapsed, measured, action_grip):
        if self.since is not None:
            return True
        (x, z), _ = F.fk(np.asarray(measured[:4], float))
        self.history = [(t, p) for t, p in self.history if elapsed - t <= self.still_s] + [(elapsed, np.array([x, z]))]
        if elapsed < self.after_s or measured[4] < F.GRIP_OPEN - .003 or action_grip < F.GRIP_OPEN - .002:
            return False
        if self.history[0][0] > elapsed - self.still_s + .15:      # not watched long enough yet
            return False
        moved = max(np.linalg.norm(p - self.history[-1][1]) for _, p in self.history)
        low = F.finger_lowest(*measured[1:4])[1]
        if moved < self.still_m and low < self.low_m:
            self.since = elapsed
            self.reason = dict(elapsed_s=elapsed, moved_m=float(moved), finger_low_m=float(low))
            return True
        return False


class BaseDeadband:
    """Make slow student base commands actually move the real base (code around the student, 2026-12-07).

    v9-real-1207-095845 (upright can, 30 cm ahead): the base arrived at 4.5 s, then the student kept asking for the
    last centimetres at 2-3 mm/s and 0.01 rad/s for 9 s. On the carpet the wheels did not turn (odom 0.3 / 0.0 mm/s),
    the view never changed, and the student only started down at 17.2 s; the 20 s run ended before the close. In
    the simulator any small command moves the base, so the student learned to creep in slowly.

    First version (owed-motion pulses, v9-real-1207-142922 / -143645): it integrated commanded minus odom speed, but
    the real base runs about 0.5 s behind its commands (odom still 42 mm/s at 4.1 s when the student had slowed to
    10), so it took the lag for missing motion: it sent -12 mm/s (backwards) while the student asked +10, then
    +12 for 1.2 s while it asked +2..+7, and over-turned 6.8 deg for 2.0 asked. The user saw the base jerk.

    Now per axis (linear, angular), only in the slow regime (the student asks one way at idle..min_speed): it counts
    the motion asked since the regime began and the motion the odom saw (coasting from a faster drive counts).
    When the base has stood still for `stall_s` s and at least `step` of asked motion is missing, it sends
    `min_speed` in the student's direction until the odom plus the expected coast (speed x `coast_s`) has caught
    up, then sends the student's command again. Below the base's breakaway speed a creep can only be made of such
    short pushes (one every ~1 s at 3 mm/s); holding min_speed instead went 89 mm for 24 asked in the model, and
    driving in too close is what put the PET cap on the D435. Never against the student's sign, never faster than
    min_speed, nothing while the base still rolls; a push stops after `push_s` s if the base does not move (blocked).
    min_speed 0 turns an axis off. min_speed (.014 m/s, .03 rad/s): above the measured breakaway (2026-12-09 step
    test: 10 mm/s, 0.02 rad/s; sim/approach_v10.BASE_STICK draws up to 12 mm/s / 0.025 rad/s).

    step(command (v, w), measured (v, w), dt) -> (sent (v, w), state per axis: 0 off, 1 waiting, 2 pushing)."""

    # Turning: idle .004 -> .001 rad/s and step .025 -> .010 rad (combo 2026-12-10 15:32 / 15:34, lying can): v11
    # stops a lying can only once it is centred (sim drive ends x 349-406 px, real 421-432) and asked -0.002..-0.004
    # rad/s for 50 s to turn onto it; below the old idle the base never turned and the arm never came down.
    def __init__(self, min_speed=(.014, .03), idle=(.001, .001), still=(.002, .006), step=(.003, .010),
                 stall_s=.4, coast_s=.35, push_s=2.):
        self.min_speed, self.idle, self.still, self.step_ = (np.asarray(a, float) for a in (min_speed, idle, still, step))
        self.stall_s, self.coast_s, self.push_s = stall_s, coast_s, push_s
        self.sign, self.asked, self.moved = np.zeros(2), np.zeros(2), np.zeros(2)
        self.stopped, self.pushed = np.zeros(2), np.zeros(2)
        self.pushing = [False, False]

    def _reset(self, i, sign=0.):
        self.sign[i], self.asked[i], self.moved[i], self.stopped[i], self.pushed[i] = sign, 0., 0., 0., 0.
        self.pushing[i] = False

    def step(self, command, measured, dt):
        command, measured = np.asarray(command, float), np.asarray(measured, float)
        sent = command.copy()
        state = np.zeros(2)
        for i in range(2):
            c = command[i]
            slow = self.min_speed[i] > 0 and self.idle[i] <= abs(c) < self.min_speed[i]
            if not slow:
                self._reset(i)
                continue
            sign = math.copysign(1., c)
            if sign != self.sign[i]:
                self._reset(i, sign)
            along = sign*measured[i]
            self.asked[i] += abs(c)*dt
            self.moved[i] += along*dt
            self.stopped[i] = self.stopped[i] + dt if abs(measured[i]) < self.still[i] else 0.
            if self.pushing[i]:
                self.pushed[i] += dt
                caught = self.moved[i] + max(0., along)*self.coast_s >= self.asked[i]
                blocked = self.pushed[i] >= self.push_s and self.moved[i] < self.asked[i] - self.step_[i]
                if caught or blocked:
                    self.pushing[i], self.pushed[i], self.stopped[i] = False, 0., 0.
                    if blocked:     # do not keep pushing into something: start counting afresh
                        self.asked[i] = self.moved[i]
            elif self.stopped[i] >= self.stall_s and self.asked[i] - self.moved[i] >= self.step_[i]:
                self.pushing[i] = True
            if self.pushing[i]:
                sent[i] = sign*self.min_speed[i]
            state[i] = 2. if self.pushing[i] else 1.
        return sent, state


class BaseFence:
    """Keep the student's base near where it was handed over (code around the student, 2026-12-07).

    Patrol 18:46 (patrol-1207-184648/item1-1/v9-1): precise_dock stopped 20 cm short of a lying can, as v9 expects.
    v9 drove 17 cm in 3 s, then crept on at ~10 mm/s (BaseDeadband lifting the slowest commands) while turning
    right, for 40 s: 49 cm and -50 deg in all, the can pushed along beside the right finger. It began to lower the
    arm at 11 s (23 cm in) with the base still creeping and went back up. The real v9 grasps that worked drove 18-40 cm
    (cans placed by hand; 27 cm from the patrol hand-over at 19:20) and turned less than 16 deg.

    Forward motion along the start heading stops at max_forward (slowing to `gain` x the room left), turning stops
    at max_turn either way; reversing and turning back stay free. start(pose) at hand-over, then
    limit((v, w), pose) -> (v, w). at_limit: within `near` of the forward limit; clipped: what was cut last call."""

    def __init__(self, max_forward, max_turn, gain=1.5, near=.01):
        self.max_forward, self.max_turn, self.gain, self.near = float(max_forward), float(max_turn), gain, near
        self.origin = None
        self.forward = self.turn = 0.
        self.at_limit = False
        self.clipped = (False, False)

    def start(self, pose):
        self.origin = np.array(pose, float)

    def limit(self, command, pose):
        if self.origin is None:
            self.start(pose)
        v, w = map(float, command)
        h0 = self.origin[2]
        d = np.asarray(pose[:2], float) - self.origin[:2]
        self.forward = float(d @ (math.cos(h0), math.sin(h0)))
        self.turn = math.atan2(math.sin(pose[2] - h0), math.cos(pose[2] - h0))
        room = self.max_forward - self.forward
        self.at_limit = room < self.near
        cut_v = v > 0 and v > max(0., room)*self.gain
        if cut_v:
            v = max(0., room)*self.gain
        cut_w = (w > 0 and self.turn >= self.max_turn) or (w < 0 and self.turn <= -self.max_turn)
        if cut_w:
            w = 0.
        self.clipped = (cut_v, cut_w)
        return v, w


class GripGuard:
    """Keep the real gripper from crushing what it holds, and notice when its motor gives up.

    The gripper Dynamixel ignores the driver's goal current (2026-12-04 22:41, grasp-20261204-224100: 1.88 A at the
    close with gripper_current:=50, i.e. 0.13 A, set), so a position target past the item makes it push at nearly
    its stall current; within seconds it shut down on overload, three times that evening (PET bottle, a cable).
    The simulated grasp closes to F.GRIP_CLOSE (-5.5 mm, jaw 30 mm) whatever is between the fingers.

    update(command, reading, t, effort) -> gripper target to send, called continuously (10-20 Hz).
      contact   a closing gripper that draws > GRIP_CONTACT_A, or stops short of its target for `settle` s.
      hold      target = contact - squeeze. With the current reported (joint_states effort, Pi driver of 2026-12-04)
                squeeze is regulated so the current stays within GRIP_HOLD; without it squeeze stays small.
      release   a target opening past the contact starts over.
      lost      motor torque off: the fingers spring open by > `lost` m, or (current reported) the target is
                tighter than the fingers yet the current is ~0 for `quiet` s. The current is only trusted after
                a value above `alive` A has been seen, so a driver that reports zeros raises no alarm."""

    def __init__(self, squeeze=GRIP_SQUEEZE, lost=GRIP_LOST, hold=GRIP_HOLD, contact_amps=GRIP_CONTACT_A,
                 settle=1., still=.0005, min_closing=.6, alive=.05, idle=.02, quiet=.8,
                 squeeze_range=(-.0005, .002), loosen=.004, tighten=.001):
        self.squeeze0, self.lost_gap, self.hold, self.contact_amps = squeeze, lost, hold, contact_amps
        self.settle, self.still, self.min_closing = settle, still, min_closing
        self.alive, self.idle, self.quiet = alive, idle, quiet
        self.squeeze_range, self.loosen, self.tighten = squeeze_range, loosen, tighten   # m, m/s, m/s
        self.squeeze, self.contact, self.lost = squeeze, None, False
        self.current = None            # last motor current (A), None when not reported
        self.peak = 0.                 # highest current while holding (A)
        self.saw_current = False
        self.closing_since = self.anchor = self.anchor_t = self.idle_since = self.last_t = None

    # settle 1 s (was 0.3): the real gripper closes at 2-4 mm/s and joint_states can repeat a reading for 0.3 s, which
    # stopped a real close half way (13.5 mm, mission-1207-173645). A true stall still counts after 1 s.
    def update(self, command, reading, t, effort=None):
        dt = 0. if self.last_t is None else min(.5, max(0., t - self.last_t))
        self.last_t = t
        if effort is not None and math.isfinite(effort):
            self.current = abs(float(effort))
            self.saw_current = self.saw_current or self.current > self.alive
        amps = self.current if self.saw_current else None
        if self.contact is not None and command > self.contact + .002:
            self.contact, self.lost, self.squeeze, self.peak = None, False, self.squeeze0, 0.   # released
        closing = command < reading - .001 or (self.contact is not None and command <= self.contact)
        if not closing:
            self.closing_since = None
        elif self.closing_since is None:
            self.closing_since = t
        if self.anchor is None or abs(reading - self.anchor) > self.still:
            self.anchor, self.anchor_t = reading, t
        if self.contact is None and closing and reading < F.GRIP_OPEN - .004:
            pushed = amps is not None and amps > self.contact_amps and t - self.closing_since >= .1
            stalled = (t - self.closing_since >= self.min_closing and t - self.anchor_t >= self.settle
                       and reading > command + .002)
            if pushed or stalled:
                self.contact = reading
        if self.contact is None:
            return command
        if amps is not None:
            self.peak = max(self.peak, amps)
            if amps > self.hold[1]:
                self.squeeze -= self.loosen*dt
            elif amps < self.hold[0]:
                self.squeeze += self.tighten*dt
            self.squeeze = min(max(self.squeeze, self.squeeze_range[0]), self.squeeze_range[1])
        target = max(command, self.contact - self.squeeze)
        if reading > self.contact + self.lost_gap:
            self.lost = True
        if amps is not None and amps < self.idle and target < reading - .0005:
            self.idle_since = t if self.idle_since is None else self.idle_since
            if t - self.idle_since >= self.quiet:
                self.lost = True
        else:
            self.idle_since = None
        return target


def gripper_opened(reading, margin=.006):
    """True when an 'open' command has visibly opened the fingers (a dead gripper stays where it stopped)."""
    return reading >= F.GRIP_OPEN - margin
