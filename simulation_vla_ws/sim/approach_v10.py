"""v10 drive-in pieces for sim/project3_teacher.py, kept free of Isaac so they can be tested alone
(sim/test_approach_v10.py). User asked for these on 2026-12-07 ("네, 시작해"): no reversing / re-approach behaviour.

CarpetBase   the real base on carpet, step test 2026-12-09 (BASE_* below): breakaway 10 mm/s / 0.02 rad/s, 0.12-0.14 s
             delay, 0.06 s lag, yaw rate 0.94 x command; the odom twist the robot's code reads is a 0.7 s rolling
             mean. (v9 real runs had suggested a 0.5 s lag: that was the odom filter.) Commands first go through real_arm.BaseDeadband,
             the code that runs around the student on the real robot, so the sim sees what the real base gets.
             Per trial: breakaway speeds, lag, gain error and delay are drawn.
drive_goal   the teacher's twist. Upright items: face the grasp point, drive to the grasp reach (as v9). Lying items:
             pure pursuit of the item axis line up to the docking pose, so a start up to 45 deg off still ends with
             the arm along the item (v9 only faced the grasp point; the real v9 then came at an oblique lying PET and
             went for its thin neck). Forward speed is gated by the heading error, so large errors are turned in
             place first. (A polar pose controller swung past the item from close lateral starts.)
place_near   two-item scenes: put a second item 5-20 cm from the first, beside, behind or in front of it as seen
             from the first item's docking heading.

v12 (2026-12-10, docs/versions/v12-plan.md items 3 and 4, real failures 2 and 3 of 12-10):
StudentBaseCode    the code around a driving student on the real robot (learning/ros_student.py with mission.py's
                   settings): minimum turn, BaseFence, no BaseDeadband boost while the arm goes down or at the fence.
predicted_turn     how far the teacher drive turns from a start (starts beyond the real 20 deg turn limit are dropped).
upright_pack_headings  docking headings of an upright carton drawn apart from its faces (real docking misreads the
                   near-square carton's yaw).
"""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'learning'))
import floor_grasp as F                # noqa: E402
from real_arm import BaseDeadband, BaseFence      # noqa: E402

V_MAX, W_MAX = .08, .5                 # base twist limits used by the teacher and the student tests
ACCEL = np.array([.25, 2.])            # m/s^2, rad/s^2 (teacher command ramp)


def wrap(a):
    return (a + math.pi) % math.tau - math.pi


# Real base on the arena carpet, step test 2026-12-09 (tools/base_step_test.py -> tools/fit_carpet_base.py; truth:
# odom pose differences and the IMU gyro): it moves 0.12 s (linear) / 0.14 s (turn) after the command and follows
# with a 0.06 s lag; it does not start below 10 mm/s (3 and 6 mm/s: no motion) or 0.02 rad/s (0.01: half speed);
# linear speed as commanded, yaw rate 0.94 x commanded (the wheels skid on the carpet; odom says 0.99).
# The odom TWIST field is a 0.70 s rolling mean (diff_drive_controller velocity_rolling_window_size 10): the
# "0.5 s late" base of the v9 real runs was this filter, not the base.
BASE_DELAY = (.10, .16)           # s
BASE_TAU = (.04, .10)             # s
BASE_STICK = ((.008, .012), (.015, .025))   # m/s, rad/s
BASE_GAIN = (1., .94)             # turns: lidar ICP 2026-12-09 (tools/fit_turns.py) 0.91-0.98 x command, odom says 0.96-1.03
ODOM_WINDOW = .70                 # s


class CarpetBase:
    """Executed twist of the real base for a commanded one (call once per physics frame).

    Per trial: delay U(BASE_DELAY) + U(0, delay) (the extra: Wi-Fi / ROS latency of the command), lag U(BASE_TAU),
    breakaway U(BASE_STICK), gain BASE_GAIN x U(1 -+ gain). `odom` is what the robot's own code would read (rolling
    mean of the executed twist), and it is what real_arm.BaseDeadband sees."""

    def __init__(self, rng, dt, gain=.2, delay=.15, stick=BASE_STICK, tau=BASE_TAU, deadband=True, base_delay=BASE_DELAY):
        self.dt = dt
        self.gain = np.array(BASE_GAIN)*(rng.uniform(1 - gain, 1 + gain, 2) if gain else np.ones(2))
        lag = (rng.uniform(*base_delay) if base_delay else 0.) + (rng.uniform(0, delay) if delay else 0.)
        self.queue = [np.zeros(2)]*int(round(lag/dt))
        self.stick = np.array([rng.uniform(*stick[0]), rng.uniform(*stick[1])])
        self.tau = float(rng.uniform(*tau))
        self.v = np.zeros(2)
        self.history = [np.zeros(2)]*max(1, int(round(ODOM_WINDOW/dt)))
        self.odom = np.zeros(2)
        self.guard = BaseDeadband() if deadband else None
        self.sent = np.zeros(2)

    def info(self):
        return dict(actuation_gain=self.gain.tolist(), actuation_delay_s=len(self.queue)*self.dt,
                    breakaway=self.stick.tolist(), lag_s=self.tau, deadband_code=self.guard is not None,
                    odom_window_s=ODOM_WINDOW)

    def step(self, command, boost=True, limit=None):
        """boost False: the deadband code is not run this frame (ros_student: arm going down, base at its fence);
        limit: the fence applied after the deadband, sent = limit(sent) (ros_student applies BaseFence again)."""
        command = np.clip(np.asarray(command, float), [-V_MAX, -W_MAX], [V_MAX, W_MAX])
        # The code on the real robot sees the odometry twist (a rolling mean, late) and the student's command.
        self.sent = self.guard.step(command, self.odom, self.dt)[0] if self.guard is not None and boost else command
        if limit is not None:
            self.sent = np.asarray(limit(self.sent), float)
        self.queue.append(self.sent*self.gain)
        target = self.queue.pop(0)
        # Static friction: a base at rest does not start below its breakaway speed.
        target = np.where((np.abs(self.v) < 1e-4) & (np.abs(target) < self.stick), 0., target)
        self.v = self.v + (target - self.v)*(1 - math.exp(-self.dt/self.tau))
        self.v = np.where((np.abs(target) < 1e-9) & (np.abs(self.v) < self.stick/4), 0., self.v)
        self.history.append(self.v.copy()); self.history.pop(0)
        self.odom = np.mean(self.history, 0)
        return self.v.copy()


class StudentBaseCode:
    """The code around a driving student on the real robot, for the sim student tests (learning/ros_student.py and
    the settings mission.py passes it, 2026-12-10). Per decision, decide(action, pose, dt) -> (twist, boost):

      twist   the student's (v, w) clipped to V_MAX / W_MAX;
              minimum turn (ros_student --min-turn .03 --turn-ask .0015 --turn-window 8): base settled (|v| < 6 mm/s),
              arm not going down, gripper open, and the mean turn asked over the last 8 decisions beyond 0.0015 rad/s
              -> at least 0.03 rad/s that way;
              real_arm.BaseFence (mission: forward at most hand-over distance + 0.10 m, turn at most 20 deg either way).
      boost   False while the arm goes down (joint2 more than 0.12 rad past its start, or the gripper closing) or the
              base is at its forward limit: real_arm.BaseDeadband does not lift slow commands then (12-10 real failure
              2: the sim deadband pushed a creeping student in while it lowered the arm; the real one did not).

    The deadband itself runs per physics frame in CarpetBase.step(command, boost, limit=self.limit_at(pose_fn)).
    Also counts what the student asked while lowering: descent_forward_m (forward asks while going down, real
    failure 2: 27 mm; v12 target < 10 mm) and min_turns (decisions lifted by the minimum turn)."""

    def __init__(self, start_joint2, grip_open, max_forward=math.inf, max_turn=math.inf, min_turn=.03, turn_ask=.0015,
                 turn_window=8):
        self.start_joint2, self.grip_open = float(start_joint2), float(grip_open)
        self.fence = BaseFence(max_forward, max_turn) if math.isfinite(max_forward) or math.isfinite(max_turn) else None
        self.min_turn, self.turn_ask, self.turn_window = min_turn, turn_ask, turn_window
        self.asks = []
        self.descent_at = None
        self.descent_forward_m = 0.
        self.min_turns = 0
        self.fence_clipped = [0, 0]

    def descending(self, action):
        """ros_student.descending: the student has begun the grasp."""
        return action[3] > self.start_joint2 + .12 or action[6] < self.grip_open - .004

    def start(self, pose):
        if self.fence is not None:
            self.fence.start(pose)

    def decide(self, action, pose, dt, elapsed=0.):
        action = np.asarray(action, float)
        twist = (float(np.clip(action[0], -V_MAX, V_MAX)), float(np.clip(action[1], -W_MAX, W_MAX)))
        down = self.descending(action)
        if down:
            if self.descent_at is None:
                self.descent_at = elapsed
            self.descent_forward_m += max(0., float(action[0]))*dt
        else:
            self.descent_at = None
        self.asks.append(float(action[1])); del self.asks[:-self.turn_window]
        settled = abs(action[0]) < .006 and not down and action[6] > self.grip_open - .004
        mean_ask = float(np.mean(self.asks))
        if self.min_turn > 0 and settled and len(self.asks) == self.turn_window and abs(mean_ask) >= self.turn_ask \
                and abs(twist[1]) < self.min_turn:
            twist = (twist[0], math.copysign(self.min_turn, mean_ask))
            self.min_turns += 1
        if self.fence is not None:
            twist = self.fence.limit(twist, pose)
            self.fence_clipped = [c + int(k) for c, k in zip(self.fence_clipped, self.fence.clipped)]
        boost = not (down or (self.fence is not None and self.fence.at_limit))
        return twist, boost

    def limit_at(self, pose_fn):
        """The fence again after the deadband (pose_fn() -> current (x, y, yaw)), or None without a fence."""
        if self.fence is None:
            return None
        return lambda c: self.fence.limit(c, pose_fn())

    def info(self):
        out = dict(descent_forward_m=self.descent_forward_m, min_turns=self.min_turns)
        if self.fence is not None:
            out.update(fence_forward_m=self.fence.forward, fence_turn_deg=math.degrees(self.fence.turn),
                       fence_max=[self.fence.max_forward, math.degrees(self.fence.max_turn)],
                       fence_clipped_decisions=list(self.fence_clipped))
        return out


def upright_pack_headings(yaw, offset):
    """Docking headings of an upright carton `offset` rad off its faces: all four quarter turns (real precise_dock
    adds the quarter turns, and its depth yaw of the near-square carton jumped -137..+170 deg between looks, 12-10
    real failure 3). The teacher's base drives to face the grasp point (the carton centre) from there."""
    return [yaw + offset + k*math.pi/2 for k in range(4)]


def predicted_turn(xy, h, grip_xy, reach, axis=None, dt=1/60):
    """Turn (rad, signed, total) the teacher drive makes from this start: drive() with a nominal carpet base."""
    base = CarpetBase(np.random.default_rng(0), dt, gain=0., delay=0., base_delay=None)
    return float(drive(xy, h, grip_xy, reach, base, axis)['h'] - h)


def joint1(xy, h):
    return np.asarray(xy, float) + F.JOINT1_X*np.array([math.cos(h), math.sin(h)])


def errors(xy, h, grip_xy, reach, axis=None):
    """(reach error m, bearing rad, misalignment rad or None) of the arm (joint1) to the grasp point."""
    to = np.asarray(grip_xy) - joint1(xy, h)
    bearing = wrap(math.atan2(to[1], to[0]) - h)
    mis = None
    if axis is not None:
        a = math.atan2(axis[1], axis[0])
        mis = min(abs(wrap(a - math.atan2(to[1], to[0]))), abs(wrap(a + math.pi - math.atan2(to[1], to[0]))))
    return float(np.linalg.norm(to)) - reach, bearing, mis


def goal_heading(h, axis):
    """Docking heading along the item axis closest to the current heading (either end)."""
    a = math.atan2(axis[1], axis[0])
    return a if abs(wrap(a - h)) <= math.pi/2 else wrap(a + math.pi)


def drive_goal(xy, h, grip_xy, reach, axis=None, lookahead=.15):
    """Teacher twist (before the acceleration ramp). xy, h: base_link (wheel axle centre) and heading."""
    err, bearing, _ = errors(xy, h, grip_xy, reach)
    if axis is None:
        return np.array([np.clip(.8*err, -.04, V_MAX)*max(0., 1 - abs(bearing)/.35), np.clip(1.5*bearing, -W_MAX, W_MAX)])
    # Lying: pure pursuit of the axis line. The docking pose has joint1 `reach` short of the grasp point on the item
    # axis and the base on the same line; a carrot `lookahead` ahead of the base along that line (never past the
    # docking point) pulls the base onto the line and its heading along it.
    th = goal_heading(h, axis)
    u = np.array([math.cos(th), math.sin(th)])
    dock = np.asarray(grip_xy) - (reach + F.JOINT1_X)*u          # base_link at the docking pose
    s_b = float((np.asarray(xy) - dock) @ u)                     # <0: still short of the docking pose
    carrot = dock + min(0., s_b + lookahead)*u
    to = carrot - np.asarray(xy)
    bc = wrap(math.atan2(to[1], to[0]) - h) if np.linalg.norm(to) > 1e-4 else wrap(th - h)
    v = np.clip(.8*(-s_b), 0., V_MAX)*max(0., 1 - abs(bc)/.6)
    w = np.clip(2.*bc, -W_MAX, W_MAX)
    if -s_b < .004:                                              # at the docking distance: square up to the axis
        v, w = 0., np.clip(2.*wrap(th - h), -W_MAX, W_MAX)
    return np.array([v, w])


def drive(xy, h, grip_xy, reach, base, axis=None, tol=(.006, math.radians(2.5)), mis_tol=math.radians(5.),
          seconds=14., on_step=None):
    """Kinematic drive-in with the carpet base. Returns a dict with the path and the arrival errors.
    on_step(xy, h, command, executed) is called every frame (the teacher moves the pinned base and records)."""
    dt = base.dt
    cmd = np.zeros(2)
    stopping, still, reversed_m = False, 0, 0.
    xy = np.asarray(xy, float).copy()
    for i in range(int(seconds/dt)):
        err, bearing, mis = errors(xy, h, grip_xy, reach, axis)
        goal = drive_goal(xy, h, grip_xy, reach, axis)
        if not stopping and abs(err) < tol[0] and abs(bearing) < tol[1] and (mis is None or mis < mis_tol):
            stopping = True
        if stopping:
            goal[:] = 0.
        cmd = cmd + np.clip(goal - cmd, -ACCEL*dt, ACCEL*dt)
        ex = base.step(cmd)
        h += ex[1]*dt
        xy = xy + ex[0]*dt*np.array([math.cos(h), math.sin(h)])
        reversed_m += max(0., -ex[0])*dt
        if on_step is not None:
            on_step(xy, h, cmd, ex)
        still = still + 1 if stopping and np.abs(cmd).max() < 1e-3 and np.abs(ex).max() < 1e-3 else 0
        if still >= .3/dt:
            break
    err, bearing, mis = errors(xy, h, grip_xy, reach, axis)
    return dict(xy=xy, h=h, seconds=(i + 1)*dt, converged=still >= .3/dt, reach_error_m=err,
                bearing_deg=math.degrees(bearing), misalign_deg=None if mis is None else math.degrees(mis),
                reversed_m=reversed_m)


def place_near(rng, anchor_xy, heading, other_radius, anchor_radius, gap=(.05, .20), kinds=None):
    """Centre for a second item near an anchor item: (xy, arrangement, gap). heading: the anchor's docking heading.
    Beside (60 %), behind (25 %) or in front (15 %) as seen from the robot, `gap` m between the outlines
    (kinds: only these arrangements, equally likely)."""
    u = np.array([math.cos(heading), math.sin(heading)]); n = np.array([-u[1], u[0]])
    if kinds:
        kind = kinds[int(rng.integers(len(kinds)))]
    else:
        kind = ['beside', 'behind', 'front'][int(rng.choice(3, p=[.6, .25, .15]))]
    gap = float(rng.uniform(*gap))
    d = anchor_radius + other_radius + gap
    if kind == 'beside':
        off = float(rng.choice([-1., 1.]))*d*n + float(rng.uniform(-.04, .04))*u
    elif kind == 'behind':
        off = d*u + float(rng.uniform(-.05, .05))*n
    else:
        off = -d*u + float(rng.uniform(-.05, .05))*n
    return np.asarray(anchor_xy, float) + off, kind, gap
