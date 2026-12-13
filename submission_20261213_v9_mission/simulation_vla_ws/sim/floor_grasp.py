"""Floor grasp plans for the Project 3 items on the R6 Waffle (pure numpy; metres, radians).

Geometry follows the tutor's design/project3/round_trial.py in waffle-mpx-lyrical: the robot docks so the
arm points straight at the grasp point, the jaws close horizontally, and lying items are approached along
their long axis because OpenMANIPULATOR-X has no wrist roll. Run this file to print the reach check.
"""
import math
import numpy as np

# Arm chain in the base_footprint frame (x forward, z up), from the R6 URDF.
JOINT1_X = -0.080              # base_link -> link1 (-0.092) + joint1 offset (0.012)
SHOULDER_Z = 0.1775            # base_link 0.010 + link1 0.091 + 0.017 + joint2 0.0595
UPPER = np.array([0.024, 0.128])
FOREARM, TOOL = 0.124, 0.126   # joint4 -> end_effector_link (fingertip centre)
LIMITS = np.array([[-2.827, 2.827], [-1.7907, 1.12], [-0.9425, 0.25], [-1.30, 0.35]])
# Gripper values. Everything outside Isaac -- ROS topics, demonstrations, policies, the real robot and the team I/O
# doc -- uses the REAL robot's gripper_left_joint command (m). Measured on the robot 2026-12-09 (pads, ruler):
# jaw gap 34 mm at -0.003, 70 mm at 0.019, 29 mm at -0.0055, i.e. gap = 38.9 mm + 1.636 x value.
# Inside Isaac the URDF finger joints move each finger 1:1, so the simulated jaw gap is SIM_GAP0 + 2 x finger:
# 42.0 mm for 29-65 mm blocks at 32 and 45 mm along the finger in project3_fixed_v6_fine (its convexDecomposition
# finger colliders; tools/finger_contact_test.py --finger-collision scene, 2026-12-09). sim_finger / real_gripper
# convert at the Isaac DOFs (sim/ros_io.py, sim/project3_teacher.py, the tools that pose the sim from real joints).
REAL_GAP0, REAL_GAP_SLOPE = .0389, 1.636
SIM_GAP0 = .0420
GRIP_OPEN, GRIP_CLOSE = 0.019, -0.0055      # real command range (Pi limit -0.0055 since 2026-12-09)


def jaw_gap(value):
    """Real jaw gap (m) for a real gripper command."""
    return REAL_GAP0 + REAL_GAP_SLOPE*value


def sim_finger(value):
    """Isaac finger joint (m, each of gripper_left/right_joint) giving the real jaw gap of this real command."""
    return (jaw_gap(value) - SIM_GAP0)/2


def real_gripper(finger):
    """Real gripper command with the jaw gap of this Isaac finger joint."""
    return (SIM_GAP0 + 2*finger - REAL_GAP0)/REAL_GAP_SLOPE


# Folded travel / idle pose (joint1-4, rad): upper arm leaning back over the lidar, fingertips level with the base
# front at about 0.40 m, wrist D435 looking about 7 deg down the road ahead. Inside the R6 limits with a 0.05 rad
# margin. The camera cannot see an item at grasp distance from any folded pose (joint3 <= 0.25 and joint4 <= 0.35
# keep it from looking down), so the grasp still starts from the trained ready pose.
STOW = (0., -0.90, 0.20, 0.30)
# Observation pose for precise docking (joint1-4, rad), used 0.15 m short of the docking pose: fingertips 0.25 m
# up and 0.29 m out, wrist D435 looking 48 deg down, so upright and lying items are both inside the image.
OBSERVE = (0., 0.02, 0.04, 0.25)
# Drive-in pose for the learned approach (v9, joint1-4 rad): joint3 / joint4 at their limits minus 0.05, wrist D435
# about 59 deg down, floor visible from r 0.27 to 0.63 m (joint1), fingertips 0.22 m up at r 0.26 m (over a 170 mm
# PET). The item stays in the image from 25 cm short of the docking pose down to the grasp reach.
LOOK = (0., 0., 0.20, 0.30)

# Item shapes (must match tools/build_usd.py).
PET_R = 0.0528 / 2                     # octagonal PET (user, 2026-12-07): 52.8 mm between corners
PET_R_IN = PET_R * math.cos(math.pi / 8)   # 48.8 mm between faces


def fk(q):
    """Fingertip (x, z) in the shoulder plane relative to joint2, and tool pitch (down positive)."""
    _, q2, q3, q4 = q
    a = np.array([UPPER[0]*math.cos(q2) + UPPER[1]*math.sin(q2), -UPPER[0]*math.sin(q2) + UPPER[1]*math.cos(q2)])
    w = a + FOREARM*np.array([math.cos(q2+q3), -math.sin(q2+q3)])
    p = q2 + q3 + q4
    return w + TOOL*np.array([math.cos(p), -math.sin(p)]), p


def limit_can_descent_offset(q, joint1_offset, can_top, width):
    """Taper teacher exploration as an open jaw descends past the top of an upright can."""
    (reach, z), _ = fk(q)
    height_above_can = z + SHOULDER_Z - can_top
    # The open gap is at least 71.5 mm. Reserve 2 mm of the clearance on each side for tracking error.
    clearance = max(0., (.0715 - width)/2 - .002)
    limit = math.asin(min(1., clearance / max(abs(reach), 1e-6)))
    bounded = float(np.clip(joint1_offset, -limit, limit))
    alpha = float(np.clip((height_above_can - .032)/.03, 0., 1.))
    return alpha*joint1_offset + (1. - alpha)*bounded


def ik(r, dz, pitch, yaw=0.):
    """Joint angles for fingertip at radial distance r from joint1 and height dz above joint2 (elbow up)."""
    wx, wz = r - TOOL*math.cos(pitch), dz + TOOL*math.sin(pitch)
    a, b = float(np.hypot(*UPPER)), FOREARM
    a0 = math.atan2(UPPER[1], UPPER[0])
    c = (wx*wx + wz*wz - a*a - b*b) / (2*a*b)
    if abs(c) > 1:
        return None
    delta = -math.acos(c)                 # forearm folds down relative to the upper arm
    q3 = -delta - a0
    q2 = a0 - (math.atan2(wz, wx) - math.atan2(b*math.sin(delta), a + b*math.cos(delta)))
    return np.array([yaw, q2, q3, pitch - q2 - q3])


def within_limits(q, margin=0.):
    return q is not None and bool(np.all(q >= LIMITS[:, 0]+margin) and np.all(q <= LIMITS[:, 1]-margin))


# Upright side grasp per item: (fingertip centre height above the floor m, tool pitch rad down).
# Until v9 every upright item used pitch 0.45 (z 65 mm, carton 75): the wrist D435 then passes 18 mm from a PET
# and the real arm (pitch +0.1 rad, tip 20 mm low while closing) put the PET cap on the camera
# (v9-real-1207-143645). Pitch 0.35 / 75 mm keeps 28 mm in plan and ~8 mm with that real error
# (tools/upright_clearance.py); joint2 margin 0.118 rad at r 0.30. The carton keeps its plan: the D435 clears it
# by 23 mm even with the error, and a flatter wrist left no joint3 margin for it once the base tilt is compensated.
# The measured octagonal PET (user, 2026-12-07: 173 mm, red cap 128-153, nozzle to 173) puts its cap 6-7 mm higher
# than the old 170 mm model: at 0.35 / 75 the real-error gap fell to 2 mm, so the PET is held flatter and higher,
# 0.25 / 85 mm (D435 37 mm in plan, 16 mm with the real error, gripper body 13 mm; joint margin 0.118 at r 0.30).
UPRIGHT_GRIP = {'can_slim': (.075, .35), 'pet_bottle': (.085, .25), 'paper_pack': (.075, .45)}
UPRIGHT_GRIP_V9 = {'can_slim': (.065, .45), 'pet_bottle': (.065, .45), 'paper_pack': (.075, .45)}


def plan(item, pose, roll_deg=0., height=None):
    """Grasp plan: where to hold the item and the arm waypoints as (r, z_floor, pitch).

    Measured in Isaac: the jaw gap is about 33.5 mm + 2 x the finger joint (SIM_GAP0), so it opens to 71.5 mm and
    every item can be held across its body (can 52.5, PET 48.8-52.8, carton 37 or 50 mm).
    That figure came from the importer's convex-hull fingers, which touch deep items early. With
    project3_scene.py --finger-collision decomposition the pads close to 42.0 mm + 2 x the finger joint at
    any depth from 32 to 58 mm along the finger (tools/finger_contact_test.py); still wide enough for all items.
    height: body height of a damaged (crushed) item, if not the intact one."""
    lying = pose == 'lying'
    if not lying and height is not None and height < .09:
        # Crushed upright item (about 60 mm tall): hold it at 55 % of its height. That is below the 52 mm
        # the 0.45 rad wrist can reach at r = 0.30 m, so use the steeper lying-grasp wrist.
        grip = np.array([.288, max(.030, .55*height), .72])
        return dict(along=0., grip=grip, home=np.array([.295, .215, .45]), lift=grip + [0, .050, 0],
                    pre=grip + [0, .055, 0], width={'can_slim': .0525, 'pet_bottle': .0528, 'paper_pack': .034}[item])
    if not lying:
        # Upright: side grasp. The carton is held across its 34 mm faces (48 x 34 x 120 mm, user 2026-12-09).
        z, pitch = UPRIGHT_GRIP[item]
        grip = np.array([.300, z, pitch])
        return dict(along=0., grip=grip, home=np.array([.295, .215, pitch]), lift=grip + [0, .050, 0],
                    pre=grip + [0, .055, 0], width={'can_slim': .0525, 'pet_bottle': .0528, 'paper_pack': .034}[item])
    if item == 'paper_pack':
        # Lying carton: a steeper wrist reaches down its side faces instead of pinching the top edges.
        # Fingertips 20 mm below the top of the 48 mm side, 23 mm below the top of the 34 mm side: with the
        # wrist pitched the jaws first touch with their tips, so they must reach well down the side faces.
        grip = np.array([.272, .028 if roll_deg == 0 else .012, .90])
        return dict(along=(height or .120)/2, grip=grip, home=np.array([.295, .215, .45]), lift=grip + [0, .050, 0],
                    pre=grip + [0, .035, 0], width=.034 if roll_deg == 0 else .048)
    if item == 'can_slim':
        # Lying can: jaws above its axis wedge the round body out while lifting, so reach down to 10 mm
        # below the axis with the steeper wrist used for the carton.
        grip = np.array([.272, .016, .90])
        return dict(along=(height or .133)/2, grip=grip, home=np.array([.295, .215, .45]), lift=grip + [0, .050, 0],
                    pre=grip + [0, .035, 0], width=.0525)
    # Lying PET bottle: hold the body near the centre of mass, approached along the axis. (Pentagon model up to
    # 2026-12-07: widest at its side ridges 33 mm up, tips at 30 mm; at 18 mm the jaws squeezed the lower slanted
    # faces and pushed the bottle up and out.) The real bottle is octagonal (user, 2026-12-07): resting on a face, its
    # two vertical side faces (48.8 mm apart) run from 14 to 35 mm up; tips at 24 mm put the pads on them.
    # (Holding it by the cap made it pivot out of the jaws during the lift.)
    grip = np.array([.272, .024, .90])
    return dict(along=.060, grip=grip, home=np.array([.295, .215, .45]), lift=grip + [0, .050, 0],
                pre=grip + [0, .035, 0], width=2*PET_R_IN)


def stages(p):
    """Timed waypoints (name, (r, z, pitch), seconds, gripper target)."""
    g, h = p['grip'], p['home']
    return [('ready', h, .4, GRIP_OPEN), ('pre', p['pre'], 1.4, GRIP_OPEN), ('approach', g, 1.4, GRIP_OPEN),
            ('close', g, .8, GRIP_CLOSE), ('lift', p['lift'], 2.0, GRIP_CLOSE),
            ('return', h, 3.5, GRIP_CLOSE), ('hold', h, 1.0, GRIP_CLOSE)]


def headings(item, pose, yaw_deg):
    """Candidate base headings (rad) so the jaws close across the intended width."""
    yaw = math.radians(yaw_deg)
    if pose == 'lying' or item == 'paper_pack':
        return [yaw, yaw + math.pi]
    return [k * math.pi / 6 for k in range(12)]


if __name__ == '__main__':
    try:
        from scipy.optimize import root
    except ImportError:
        root = None
    print(f'{"item":10s} {"pose":7s} {"stage":8s} {"r":>6s} {"z":>6s} {"pitch":>6s}  q2..q4 (rad)            in limits  tutor-IK diff')
    cases = [(i, p, r) for i in ('can_slim', 'pet_bottle', 'paper_pack') for p in ('upright', 'lying')
             for r in ((0., 90.) if i == 'paper_pack' and p == 'lying' else (0.,))]
    worst = 0.
    for item, pose, roll in cases:
        p = plan(item, pose, roll)
        for name, (r, z, pitch), _, _ in stages(p):
            q = ik(r, z - SHOULDER_Z, pitch)
            ok = within_limits(q)
            diff = ''
            if root is not None and q is not None:
                # Tutor's numeric IK from grasp_trials.py (shoulder at 0.1775 m above the floor).
                res = lambda v: [0.024*np.cos(v[0])+0.128*np.sin(v[0])+0.124*np.cos(v[0]+v[1])+0.126*np.cos(pitch)-r,
                                 0.1775-0.024*np.sin(v[0])+0.128*np.cos(v[0])-0.124*np.sin(v[0]+v[1])-0.126*np.sin(pitch)-z]
                s = root(res, [0.6, 0]).x
                diff = f'{np.abs(np.array([*s, pitch-sum(s)]) - q[1:]).max():.1e}'
            tip, _ = fk(q)
            worst = max(worst, abs(tip[0]-r) + abs(tip[1]+SHOULDER_Z-z))
            label = f'{pose}{"/roll90" if roll else ""}'
            print(f'{item:10s} {label:7s} {name:8s} {r:6.3f} {z:6.3f} {pitch:6.2f}  {np.round(q[1:],3)!s:22s} {ok!s:9s} {diff}')
    print(f'FK round-trip error max {worst:.1e} m')


# ---------------------------------------------------------------- arm sag (real robot)
# Approximate masses (kg) and centres along each link from the URDF inertials, plus the R6 wrist load
# (bracket 28 g, D435 72 g, gripper fingers and an item of up to about 17 g).
_LINK3 = (.1385, .024, .102)        # mass, COM along / across the upper arm from joint2
_LINK4 = (.1327, .091)              # mass, COM along the forearm from joint3
_WRIST = (.1433 + .028 + .072 + .02, .055)   # link5 + bracket + D435 + fingers, COM along link5 from joint4


def gravity_torques(j2, j3, j4):
    """Static gravity torque (N m, positive = pulls the arm forward and down) at joint2 and joint3.
    Used as the sag model: measured - commanded ~= k * torque (tools/measure_sag.py fits k per joint)."""
    g = 9.81
    a2, a23, p = j2, j2 + j3, j2 + j3 + j4
    # Horizontal lever arms in the arm plane (forward = +), same geometry as ik() below.
    elbow = .024*math.cos(a2) + .128*math.sin(a2)
    link3 = _LINK3[1]*math.cos(a2) + _LINK3[2]*math.sin(a2)
    link4 = elbow + _LINK4[1]*math.cos(a23)
    wrist = elbow + .124*math.cos(a23)
    hand = wrist + _WRIST[1]*math.cos(p)
    t2 = g*(_LINK3[0]*link3 + _LINK4[0]*link4 + _WRIST[0]*hand)
    t3 = g*(_LINK4[0]*(link4 - elbow) + _WRIST[0]*(hand - elbow))
    return t2, t3


def finger_end(j2, j3, j4):
    """(r from the joint1 axis, z above the floor) of the finger ends, 0.147 m along link5."""
    p = j2 + j3 + j4
    r = .024*math.cos(j2) + .128*math.sin(j2) + .124*math.cos(j2 + j3) + .147*math.cos(p)
    z = SHOULDER_Z - .024*math.sin(j2) + .128*math.cos(j2) - .124*math.sin(j2 + j3) - .147*math.sin(p)
    return r, z


# Side outline of a finger (gripper_*_palm.stl, convex hull, simplified to within 0.2 mm) in the link5 frame:
# (x along link5 from joint4, z up). The finger is 58 mm tall around the link5 axis, so its lowest point lies
# 10-29 mm below finger_end() depending on the pitch.
FINGER_OUTLINE = np.array([[.0672, -.029], [.0835, -.029], [.1436, -.0122], [.1465, -.0089], [.1465, .0089]])


def finger_lowest(j2, j3, j4):
    """(r, z) of the lowest point of the fingers, same frame as finger_end(). This is what a ruler measures."""
    r_f, z_f = finger_end(j2, j3, j4)
    p = j2 + j3 + j4
    r_w, z_w = r_f - .147*math.cos(p), z_f + .147*math.sin(p)
    x, z = FINGER_OUTLINE[:, 0], FINGER_OUTLINE[:, 1]
    zs = z_w - x*math.sin(p) + z*math.cos(p)
    i = int(np.argmin(zs))
    return r_w + x[i]*math.cos(p) + z[i]*math.sin(p), float(zs[i])


def lowest_above_floor(q, lean=0.):
    """Height (m) of the lowest finger point with the base pitched nose-down by `lean` (IMU, about the axle)."""
    r, z = finger_lowest(*q[1:4])
    return z - (r + JOINT1_X)*math.sin(lean)


def fit_joint_offset(qs, leans, measured, joint=1, iters=20):
    """Zero offset d (rad) of one joint so that lowest_above_floor(q + d) matches ruler heights (m).

    Real arm 2026-12-04 (36 heights, 146-255 mm, pitch 3-31 deg): joint2 +5.2 deg, rms 2.6 mm. A joint4 offset
    (+11.9 deg) or a plain 24 mm drop fit about as well; only a wrist-up pose tells them apart (calibrate_arm w).
    Returns (d, rms_m)."""
    qs, leans, measured = np.asarray(qs, float), np.asarray(leans, float), np.asarray(measured, float)

    def resid(d):
        out = []
        for q, lean in zip(qs, leans):
            q = q.copy(); q[joint] += d
            out.append(lowest_above_floor(q, lean))
        return np.array(out) - measured

    d = 0.
    for _ in range(iters):
        e = resid(d)
        g = (resid(d + 1e-6) - e) / 1e-6
        step = float(g @ e / (g @ g))
        d -= step
        if abs(step) < 1e-9:
            break
    e = resid(d)
    return d, float(np.sqrt(np.mean(e*e)))
