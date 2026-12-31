"""Scripted teacher for Project 3 floor grasps: dock beside a seeded item, grasp it by friction, lift and carry.

Uses the round generator (tools/draw_round.py) for item poses and floor_grasp.py for the grasp plans.
Each trial is saved in the waffle-mpx-lyrical demonstration format (episode.json + frames.jsonl + JPEG),
so learning/policy.py can train on it directly. Successful trials go to <output>/demos, others to
<output>/failed. The round JSON poses are only used here (teacher and scoring), never as policy input.

  ~/isaacsim6_venv/bin/python sim/project3_teacher.py ~/waffle_mpx/simulation/project3/scene.usda \
      ~/waffle_mpx/learning_runs/p3-teacher-$(date +%Y%m%d-%H%M%S) --seeds 1 4 7
"""
import argparse
import json
import math
import os
import subprocess
from pathlib import Path
import sys

import numpy as np

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument('scene', type=Path, help='scene.usda written by sim/project3_scene.py')
parser.add_argument('output', type=Path)
parser.add_argument('--seeds', type=int, nargs='*', default=[1, 4, 7])
parser.add_argument('--seed-range', type=int, nargs=2, metavar=('FIRST', 'LAST'), help='Inclusive range, added to --seeds')
ITEM_ORDER = ['can_slim', 'pet_bottle', 'paper_pack']   # per-trial random streams are keyed by this order, so
# --items with a subset replays the same trials as a full run (tools/show_student.sh)
parser.add_argument('--items', nargs='*', default=ITEM_ORDER)
parser.add_argument('--hz', type=float, default=10., help='Recording rate')
parser.add_argument('--dock-noise', type=float, nargs=2, default=[.008, 2.], metavar=('M', 'DEG'),
                    help='Standard deviation of the docking position (m) and heading (deg)')
parser.add_argument('--no-depth', action='store_true', help='Do not save the aligned depth images')
parser.add_argument('--seg-labels', action='store_true',
                    help='Object detection labels: per wrist frame an instance mask PNG (<frame>_seg.png, 0 background, '
                         '1 can, 2 PET, 3 carton as in ITEM_PRIM) and row["seg"] with each visible item, its damage '
                         'condition, pose (upright/lying from the item axis now) and whether it is held '
                         '(learning/detect_dataset.py turns these into a YOLO-seg dataset). With --v11-sensors the Pi '
                         'frame gets the same (<frame>_pi_seg.png, row["seg_pi"])')
parser.add_argument('--soft-items', type=float, nargs=2, metavar=('CAN_N_M', 'CARTON_N_M'),
                    help='Compliant item contacts (N/m per contact): the real empty can and carton give under the gripper '
                         '(tools/grip_probe.py 2026-12-09: holding at 0.12-0.30 A leaves a 52 mm can at ~46 mm and the '
                         '48 mm carton at ~38-40 mm). With the sim finger drive (600 N/m, 6 N), 250 (can) and 600 (carton) give 47 and 40 mm '
                         '(convexHull: several contact points share the force, so k is far below force / squeeze). '
                         'PET stays rigid (48.7 -> 48 mm at that current). --randomize scales them by U(0.7, 1.4)')
parser.add_argument('--shake', type=float, nargs=2, default=None, metavar=('WRIST_DEG', 'PI_DEG'),
                    help='Camera shake while the base drives (2026-12-09, user: real frames wobble when moving): per '
                         'physics frame a correlated random rotation (tau 0.08 s) of std DEG x U(0.5, 1.5) per trial, '
                         'scaled by the base speed (1 at 0.05 m/s or 0.3 rad/s, at most 1.5). PROVISIONAL amplitudes '
                         '(not yet measured on the real robot); 0.4 0.2 suggested')
parser.add_argument('--camera-look', action='store_true',
                    help='Real camera look on the saved wrist and Pi frames (sim/camera_look.py: noise, sharpening, '
                         'colour, JPEG; Pi cast, bloom, vignetting), new parameters per trial')
parser.add_argument('--v11-sensors', action='store_true',
                    help='v11 (scene from robot/project3_full.urdf, simulation/project3_v11): record the real streams -- '
                         'wrist colour at the scene camera size (640x360, real camera_info), the aligned depth with the '
                         'real D435 look (sim/depth_look.py, rendered on the scene\'s sensor_color_depth_wide) and the '
                         'front Pi camera (400x300); student tests send all three')
parser.add_argument('--align-noise', type=float, nargs=3, metavar=('RADIAL_M', 'LATERAL_M', 'DEG'),
                    help='Fixed-base scene: start this far (std) from the docking pose and record the base alignment '
                         '(turn to face the grasp point, then drive to arm reach) as twist commands before the grasp')
parser.add_argument('--show', action='store_true', help='Open the Isaac Sim viewport')
parser.add_argument('--student', type=Path, metavar='CHECKPOINT',
                    help='Student test: after docking, the arm and gripper follow the student VLA (wrist RGB, '
                         'instruction and joint state only); the round poses are used for docking and scoring only')
parser.add_argument('--student-python', type=Path, default=Path.home()/'IsaacLab-course/.venv/bin/python',
                    help='Python with torch + transformers that runs learning/pick_place_worker.py')
parser.add_argument('--extra-time', type=float, default=2., help='Student test: seconds beyond the teacher duration')
parser.add_argument('--damage', type=float, default=0., metavar='P',
                    help='Probability per trial that the can and the carton are dented or crushed (props built by '
                         'tools/build_usd.py with project3:condition shapes)')
parser.add_argument('--dock-perception', action='store_true',
                    help='Precise-docking test: stop --pre-dock m short of the docking pose (with --arrive-noise), look '
                         'at the item from the observation pose, locate it in the aligned depth (sim/item_locator.py), '
                         'and dock where the measurement says (with --motion-noise). Use with --dock-noise 0 0.')
parser.add_argument('--pre-dock', type=float, default=.15, help='m short of the docking pose where the robot observes')
parser.add_argument('--arrive-noise', type=float, nargs=2, default=[.03, 6.], metavar=('M', 'DEG'),
                    help='Std of the observation stop (where navigation leaves the robot)')
parser.add_argument('--motion-noise', type=float, nargs=2, default=[.01, 1.5], metavar=('M', 'DEG'),
                    help='Std of the base motion error from the observation stop to the docking pose (odometry)')
parser.add_argument('--dart-noise', type=float, default=0., metavar='RAD',
                    help='DART-style demonstrations: the arm executes the teacher command plus a smooth random joint '
                         'offset (Ornstein-Uhlenbeck, this std in rad, 0.4 s correlation; full in ready/pre, 40 %% in '
                         'approach, none from close on) while the recorded action stays the clean command, so the '
                         'student also sees off-path states and learns to steer back')
parser.add_argument('--dart-joint1', type=float, default=None, metavar='RAD',
                    help='DART std for joint1 alone (default: --dart-noise). v8 uses a larger joint1 offset so the student '
                         'learns to turn towards the item it sees when docking left it off to one side')
parser.add_argument('--dart-approach', type=float, default=.4,
                    help='Fraction of the DART noise kept in the approach stage (ready and pre: full)')
parser.add_argument('--upright-grip-v9', action='store_true',
                    help='Comparison: the upright can/PET side grasp used up to v9 (pitch 0.45, 65 mm) instead of '
                         'floor_grasp.UPRIGHT_GRIP (0.35, 75 mm), which keeps the wrist D435 further from the item')
parser.add_argument('--limit-upright-can-dart', action='store_true',
                    help='Teacher pilot: limit joint1 exploration near an upright can during descent')
parser.add_argument('--limit-upright-dart', action='store_true',
                    help='v10: the joint1 descent limit of --limit-upright-can-dart for every upright item (2026-12-07: '
                         'the joint1 DART put the open jaws onto the top of upright cartons and tipped them)')
parser.add_argument('--blind-teacher', action='store_true',
                    help='Baseline for the student tests: the scripted grasp planned from where docking was meant to '
                         'leave the item (straight ahead at the grasp reach), not from where it is. This is a rule-based '
                         'pipeline that trusts its docking, like v6/v7 in practice; scored like a student')
parser.add_argument('--approach', type=float, nargs=2, metavar=('MIN_M', 'MAX_M'),
                    help='Learned approach (v9, fixed-base scene): start this far (uniform) behind the docking pose with '
                         'the arm in floor_grasp.LOOK; the teacher drives the base in closed loop (turn towards the grasp '
                         'point, drive to the grasp reach) before the grasp. Use with --dock-noise 0 0')
parser.add_argument('--approach-noise', type=float, nargs=2, default=[.03, 10.], metavar=('LATERAL_M', 'DEG'),
                    help='Std of the approach start: sideways offset and heading (clipped at 2.5 std)')
parser.add_argument('--base-dart', type=float, nargs=2, default=[0., 0.], metavar=('M_S', 'RAD_S'),
                    help='DART for the drive: the base executes the teacher twist plus an Ornstein-Uhlenbeck offset '
                         '(this std, 0.5 s correlation, fading out over the last 4 cm); the recorded action stays clean')
parser.add_argument('--stop-tolerance', type=float, nargs=2, metavar=('M', 'DEG'),
                    help='Drive-in teacher: per trial, stop once within U(4 mm, M) of the grasp reach and U(2 deg, DEG) of '
                         'the bearing (default 4 mm / 2 deg). The arm then has to make up the rest from what it sees, so '
                         'the grasp after the drive is not one fixed motion')
parser.add_argument('--base-actuation', type=float, nargs=2, default=[0., 0.], metavar=('GAIN', 'LATENCY_S'),
                    help='Per trial, the base executes twist x U(1-GAIN, 1+GAIN) (each axis) after U(0, LATENCY_S) of '
                         'delay, in the teacher drive and in student tests: no open-loop replay of a drive')
parser.add_argument('--move-item', type=float, default=0., metavar='M',
                    help='Student test (cheat check): 1.5 s into the student control, slide the target item this far '
                         'sideways. A student that steers by the image follows it; one that replays a motion does not. With '
                         '--blind-teacher the item is moved after the last look (docking) and before the arm moves')
parser.add_argument('--move-signs', type=Path, metavar='RESULTS_JSON',
                    help='--blind-teacher --move-item: move each item to the same side as in this moved student test')
parser.add_argument('--say-pose', choices=['true', 'flip'], default='true',
                    help='Student test: flip = name the other pose (standing <-> lying) in the same sentence')
parser.add_argument('--paraphrase', action='store_true',
                    help='Student test: word the instruction with learning/instructions_v9.paraphrase_v9 (colour, '
                         'brand, no-pose, English forms) instead of the 5 teacher templates')
parser.add_argument('--paired-targets', action='store_true',
                    help='v9 student test: replay each two-item scene from one shared start, once per target prompt')
# ---- v10 (2026-12-07, user "네, 시작해"; sim/approach_v10.py, tools/run_v10_pipeline.sh)
parser.add_argument('--carpet-base', action='store_true',
                    help='v10: the base as the real one on carpet (no breakaway below a few mm/s, ~0.35 s lag) with '
                         'real_arm.BaseDeadband in front of it, in the teacher drive and the student tests; gain and '
                         'delay from --base-actuation')
parser.add_argument('--axis-drive', action='store_true',
                    help='v10: lying items are driven to along their axis (pure pursuit of the axis line), so wide '
                         'starts still end with the arm along the item')
parser.add_argument('--approach-max-deg', type=float, default=None,
                    help='Clip of the start heading offset (default 2.5 x the --approach-noise std)')
parser.add_argument('--strict-start', action='store_true',
                    help='v10: skip the trial when no start with the item in view is found (v9 fell back to the docking '
                         'pose), and try up to 40 starts')
parser.add_argument('--dark-gripper', action='store_true',
                    help='v10: the wrist bracket and gripper black like the real ones (sim: untextured light grey)')
parser.add_argument('--fast-render', action='store_true',
                    help='Render only the two frames before each recorded image (and at the end of a placement); the '
                         'other physics frames are stepped without rendering (~2x faster; images 1 frame late '
                         'instead of 2)')
parser.add_argument('--pairs', type=float, default=0., metavar='FRACTION',
                    help='v10: this fraction of the seeds becomes a two-item scene (a second item 5-20 cm beside, '
                         'behind or in front of the first), demonstrated once per item from one shared start')
parser.add_argument('--absent', type=float, default=0., metavar='P',
                    help='v10: with this probability per trial, first record a "target absent" demo from the start: '
                         'the instruction names an item that is not in view, the robot stays (LOOK, twist 0, open)')
parser.add_argument('--pair-gap', type=float, nargs=2, default=[.05, .20], metavar=('MIN_M', 'MAX_M'),
                    help='--pairs: gap between the two item outlines')
parser.add_argument('--pair-kinds', nargs='+', choices=['beside', 'behind', 'front'],
                    help='--pairs: only these arrangements (default beside 60 %%, behind 25 %%, front 15 %%)')
parser.add_argument('--start-heading-range', type=float, nargs=2, metavar=('MIN_DEG', 'MAX_DEG'),
                    help='Test of oblique starts: heading offset |U(MIN, MAX)| with a random sign instead of the normal '
                         'draw (the item still has to be in view)')
parser.add_argument('--upright-heading-offset', type=float, default=0., metavar='DEG',
                    help='Test: dock to an upright carton this far off its 37 mm faces (0: across them)')
parser.add_argument('--none-stop', type=int, default=3, metavar='N',
                    help='Student test with a v10 checkpoint: stop when it says "none" N decisions in a row while the arm '
                         'is still in the drive-in pose (as ros_student.py); 0: off')
parser.add_argument('--instructions', choices=['v9', 'v10'], default='v9',
                    help='v10: the recorded instruction comes from learning/instructions_v10.paraphrase_v10')
parser.add_argument('--real-look', action='store_true',
                    help='v10 (implies --randomize): the real arena look and floor contact from the real wrist frames '
                         '(sim/real_look.py): real carpet texture only, soft overhead light and carpet brightness / '
                         'colour cast as measured, measured item colours, linear tone curve, carpet relief patch, '
                         'floor friction and item rolling damping (provisional ranges)')
parser.add_argument('--no-relief', action='store_true', help='--real-look without the carpet relief patch')
# ---- v12 (2026-12-10, user "응, 넘겨"; docs/versions/v12-plan.md items 3, 4 and the 12-10 real failures)
parser.add_argument('--approach-lying', type=float, nargs=2, metavar=('MIN_M', 'MAX_M'),
                    help='v12: lying items start this far behind the docking pose (default: --approach). The real hand-over '
                         'of lying items is 5 cm short (next.md 4: lying PET turned the wrong way from 20 cm, worked from 5)')
parser.add_argument('--approach-noise-lying', type=float, nargs=2, metavar=('LATERAL_M', 'DEG'),
                    help='v12: --approach-noise for lying items (default: --approach-noise). PROVISIONAL: precise_dock leaves '
                         'the base close to the docking line, a 3-8 cm start cannot make up a 6 cm offset')
parser.add_argument('--max-start-turn', type=float, default=0., metavar='DEG',
                    help='v12: keep only starts from which the teacher drive turns at most DEG (approach_v10.predicted_turn); '
                         'heading draws beyond --approach-max-deg are drawn again instead of clipped. The real student may '
                         'turn 20 deg (ros_student --max-turn); v11 starts went to 45 deg (12-10 real failure 3). 0: off')
parser.add_argument('--fence', type=float, nargs=2, metavar=('EXTRA_M', 'DEG'),
                    help='v12 student tests: real_arm.BaseFence as on the real robot (mission.py): forward at most the '
                         'start distance behind the docking pose + EXTRA_M, turn at most DEG either way (real: 0.10 20)')
parser.add_argument('--student-base-code', action='store_true',
                    help='v12 student tests: the rest of the code around the real student (approach_v10.StudentBaseCode, '
                         'ros_student): minimum turn 0.03 rad/s, and no BaseDeadband boost while the arm goes down or at '
                         'the fence (12-10 real failure 2: the sim pushed a creeping student in while it lowered the arm)')
parser.add_argument('--upright-pack-heading', type=float, default=0., metavar='DEG',
                    help='v12: dock to an upright carton U(-DEG, DEG) off its faces, all four quarter turns (real '
                         'precise_dock misreads the near-square carton yaw by up to 45 deg; 12-10 real failure 3). The '
                         'base drives to face the grasp point as before. 0: along its faces (v11)')
parser.add_argument('--short-stop-dart', type=float, nargs=3, metavar=('P', 'MIN_M', 'MAX_M'),
                    help='v12 teacher, upright items: in P of the trials the base stops U(MIN, MAX) m short of the grasp '
                         'reach for U(0.6, 1.5) s, then drives in at >= 12 mm/s (the real base does not move below '
                         '10 mm/s) and only then lowers the arm. The recorded action stays the teacher command (drive '
                         'in, arm up): "far: do not go down, drive in first" (12-10 real failure 2)')
parser.add_argument('--randomize', action='store_true',
                    help='Domain randomisation per trial: lighting, floor/wall/item colours, D435 mount error, '
                         'item friction and mass, instruction wording (recorded in episode.json)')
args = parser.parse_args()
IMG = (640, 360) if args.v11_sensors else (640, 480)    # wrist colour stream (W, H)
PI_SIZE = (400, 300)                                     # real Pi camera stream (sim/project3_scene.py PI_SIZE)
SENSORS = dict(kind='v11', color=list(IMG), pi=list(PI_SIZE), depth='aligned u16 mm, sim/depth_look.py') if args.v11_sensors \
    else dict(kind='v10', color=list(IMG))
if args.real_look:
    args.randomize = True
if args.limit_upright_can_dart and args.student:
    parser.error('--limit-upright-can-dart applies to teacher demonstrations only')
if args.paired_targets:
    if not args.student or args.move_item or args.dock_perception or args.align_noise or args.blind_teacher or args.paraphrase:
        parser.error('--paired-targets requires --student, a fixed start and one instruction template')
    if len(set(args.items)) < 2 or len(set(args.items)) != len(args.items) or not set(args.items) <= set(ITEM_ORDER):
        parser.error('--paired-targets requires two or three distinct supported --items')
if (args.pairs or args.absent) and not args.approach:
    parser.error('--pairs / --absent need --approach starts')
if args.absent and args.instructions != 'v10':
    parser.error('--absent needs --instructions v10 (the absent item is named with paraphrase_v10)')
seeds = list(args.seeds) + (list(range(args.seed_range[0], args.seed_range[1]+1)) if args.seed_range else [])
args.output = args.output.resolve()
args.output.mkdir(parents=True, exist_ok=False)
ROOT = Path(__file__).resolve().parents[1]

from isaacsim import SimulationApp
app = SimulationApp({'headless': not args.show, 'width': 640, 'height': 480})
import carb
if args.real_look:
    import real_look as RL
    for key, value in RL.RENDER_SETTINGS.items():
        carb.settings.get_settings().set(key, value)
if args.fast_render:
    # Synchronous rendering: an image is current after the second update (async: the third).
    for key in ('/app/asyncRendering', '/app/asyncRenderingLowLatency', '/omni/replicator/asyncRendering'):
        carb.settings.get_settings().set(key, False)
import omni.physx
import omni.replicator.core as rep
import omni.timeline
import omni.usd
from isaacsim.core.experimental.prims import Articulation, RigidPrim
from PIL import Image
from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade

sys.path[:0] = [str(ROOT/'tools'), str(Path(__file__).resolve().parent)]
import floor_grasp as F
MOVE_SIGNS = {}
if args.move_signs:
    for moved in json.loads(args.move_signs.read_text())['results']:
        if (moved.get('approach') or {}).get('moved_item_m'):
            MOVE_SIGNS[(moved['seed'], moved['item'])] = math.copysign(1., moved['approach']['moved_item_m'])
if args.upright_grip_v9:
    F.UPRIGHT_GRIP = F.UPRIGHT_GRIP_V9
sys.path.insert(0, str(ROOT/'tools'))
import upright_clearance as UC   # D435 collider and item outlines for the camera gap measurement
import item_locator as L
import paired_targets as P
import depth_look
import camera_look
import approach_v10 as A10
from build_usd import CAN_H, WALL_SEGMENTS, WALL_T
from draw_round import draw, HEIGHT as ITEM_LENGTH

SCHEMA = 'waffle-twist-joint-position-v1'      # learning/actions.py in waffle-mpx-lyrical
NAMES = ['linear_m_s', 'yaw_rad_s', 'joint1', 'joint2', 'joint3', 'joint4', 'gripper_left_joint']
ITEM_PRIM = {'can_slim': 'Item1', 'pet_bottle': 'Item2', 'paper_pack': 'Item3'}
ITEM_KO = {'can_slim': '캔', 'pet_bottle': '페트병', 'paper_pack': '종이팩'}
POSE_KO = {'upright': '세워진', 'lying': '누워 있는'}
ITEM_RADIUS = {'can_slim': .072, 'pet_bottle': .090, 'paper_pack': .064}  # half length when lying
FOOT_RADIUS = {'can_slim': .0263, 'pet_bottle': .0264, 'paper_pack': .035}  # upright outline (carton: corner)
BASE_CENTER, BASE_RADIUS = -.064, .19       # base footprint circle in the base frame
FRAME_RATE = 60


def quat_of(rotation):
    q = rotation.GetQuat()
    return [q.GetReal(), *q.GetImaginary()]


def quat_matrix(wxyz):
    w, x, y, z = map(float, wxyz)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)],
                     [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)],
                     [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)]])


def gf_rotation(wxyz):
    w, x, y, z = map(float, wxyz)
    return Gf.Rotation(Gf.Quatd(w, Gf.Vec3d(x, y, z)))


def item_pose(record):
    """World position and wxyz orientation of a round item (same composition as draw_round.write)."""
    m = Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), record['roll_deg']))
    m *= Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 1, 0), record['pitch_deg']))
    m *= Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), record['yaw_deg']))
    return [record['x_m'], record['y_m'], record['z_m']], quat_of(m.ExtractRotation())


def grasp_point(record, plan, position=None, orientation=None):
    """Horizontal grasp point: the item origin, moved along the long axis for lying items."""
    if position is None:
        position, orientation = item_pose(record)
    axis = gf_rotation(orientation).TransformDir(Gf.Vec3d(0, 0, 1))
    return np.array(position[:2]) + plan['along']*np.array([axis[0], axis[1]]), axis


def settled_grasp(name, pose_now, record):
    """(record, plan, grasp point xyz) of an item as it lies now (it may have settled on another face)."""
    rot = gf_rotation(pose_now[1])
    z_axis, x_axis = rot.TransformDir(Gf.Vec3d(0, 0, 1)), rot.TransformDir(Gf.Vec3d(1, 0, 0))
    pose = 'upright' if abs(z_axis[2]) > .7 else 'lying'
    yaw = math.atan2(x_axis[1], x_axis[0]) if pose == 'upright' else math.atan2(z_axis[1], z_axis[0])
    roll = 0. if abs(x_axis[2]) > .7 else 90.
    rec = dict(record, pose=pose, yaw_deg=math.degrees(yaw), roll_deg=roll)
    plan = F.plan(name, pose, roll)
    return rec, plan, np.array([*grasp_point(rec, plan, *pose_now)[0], plan['grip'][1]])


def reach_window(plan, margin=.03):
    """(lo, hi) m: offsets of the arm from the planned grasp reach for which all waypoints fit the joint limits."""
    ok = [d for d in np.arange(-.03, .0401, .001)
          if all(F.within_limits(F.ik(w[0] + d, w[1] - F.SHOULDER_Z, w[2]), margin) for _, w, _, _ in F.stages(plan))]
    return (float(min(ok)), float(max(ok))) if ok else (0., 0.)


def pixel_in(point, projection, margin=40.):
    """Image pixel of a world point, or None when it is behind the camera or not `margin` px inside the image
    (margin None: any pixel in front of the camera)."""
    m, fx, fy, cx, cy = projection
    c = np.append(np.asarray(point, float), 1.) @ np.linalg.inv(m)
    if c[2] >= -1e-3:
        return None
    u, v = cx + fx*c[0]/-c[2], cy - fy*c[1]/-c[2]
    if margin is not None and not (margin <= u <= IMG[0] - margin and margin <= v <= IMG[1] - margin):
        return None
    return [float(u), float(v)]


def item_in_view(name, pose_now, projection):
    """Any part of the item in the image (points along its axis and around its outline, no margin)."""
    p, q = np.asarray(pose_now[0], float), pose_now[1]
    z = np.array(gf_rotation(q).TransformDir(Gf.Vec3d(0, 0, 1)))
    r = FOOT_RADIUS[name]
    for t in np.linspace(0., 1., 6):
        c = p + t*ITEM_LENGTH[name]*z
        for off in ([0, 0, 0], [r, 0, 0], [-r, 0, 0], [0, r, 0], [0, -r, 0]):
            if pixel_in(c + np.array(off, float), projection, margin=0.) is not None:
                return True
    return False


def segment_distance(p, a, b):
    ab, ap = b-a, p-a
    t = np.clip(ap@ab/(ab@ab), 0, 1)
    return float(np.linalg.norm(ap - t*ab))


def dock(record, plan, others, rng, pose=None, seed=None):
    """Base pose so the arm points at the grasp point, avoiding walls and the other items."""
    grip_xy, _ = grasp_point(record, plan, *pose) if pose else grasp_point(record, plan)
    best = []
    headings = F.headings(record['item'], record['pose'], record['yaw_deg'])
    if args.upright_pack_heading and seed is not None and record['item'] == 'paper_pack' and record['pose'] == 'upright':
        offset = math.radians(args.upright_pack_heading)*float(np.random.default_rng([seed, 4545]).uniform(-1., 1.))
        headings = A10.upright_pack_headings(math.radians(record['yaw_deg']), offset)
    for heading in headings:
        if args.upright_heading_offset and record['item'] == 'paper_pack' and record['pose'] == 'upright':
            heading += math.radians(args.upright_heading_offset)
        u = np.array([math.cos(heading), math.sin(heading)])
        base = grip_xy - plan['grip'][0]*u - F.JOINT1_X*u
        centre = base + BASE_CENTER*u
        walls = min(segment_distance(centre, np.array([x1, y1])/1000, np.array([x2, y2])/1000)
                    for _, x1, y1, x2, y2 in WALL_SEGMENTS) - WALL_T/2000
        items = min((np.linalg.norm(centre-np.array(o[:2])) - ITEM_RADIUS[n] for n, o in others), default=9.)
        clearance = min(walls, items) - BASE_RADIUS
        if clearance >= .01:
            best.append((clearance, heading, base))
    best.sort(key=lambda c: -c[0])
    return [(base + rng.normal(0, args.dock_noise[0], 2), heading + math.radians(rng.normal(0, args.dock_noise[1])), clearance)
            for clearance, heading, base in best]


def item_centre(record):
    """Floor centre of a drawn item (the USD origin of a lying item is its bottom end)."""
    xy = np.array([record['x_m'], record['y_m']])
    if record['pose'] != 'lying':
        return xy
    yaw = math.radians(record['yaw_deg'])
    return xy + ITEM_LENGTH[record['item']]/2*np.array([math.cos(yaw), math.sin(yaw)])


def bound_radius(record):
    return ITEM_LENGTH[record['item']]/2 if record['pose'] == 'lying' else FOOT_RADIUS[record['item']]


def make_pair(seed, records):
    """--pairs: move a second item next to a first one (anchor) before the drop. Returns the pair description, or
    None for a one-item seed. The anchor's docking heading is drawn from its collision-free ones; a lying partner
    lies within 40 deg of that heading (either end), so one start can see both and reach either."""
    r = np.random.default_rng([seed, 4242])
    names = [n for n in args.items if n in records]
    if not args.pairs or r.random() >= args.pairs or len(names) < 2:
        return None
    a, b = (str(n) for n in r.choice(names, 2, replace=False))
    A = records[a]
    candidates = dock(A, F.plan(a, A['pose'], A['roll_deg']), [], r, seed=seed)
    if not candidates:
        return None
    heading = float(candidates[int(r.integers(len(candidates)))][1])
    others = [n for n in records if n not in (a, b)]
    for _ in range(40):
        B = dict(records[b])
        if B['pose'] == 'lying':
            yaw = heading + math.radians(r.uniform(-40., 40.)) + (math.pi if r.random() < .5 else 0.)
            B['yaw_deg'] = math.degrees(A10.wrap(yaw))
        centre, kind, gap = A10.place_near(r, item_centre(A), heading, bound_radius(B), bound_radius(A),
                                           args.pair_gap, args.pair_kinds)
        if B['pose'] == 'lying':
            yaw = math.radians(B['yaw_deg'])
            B['x_m'], B['y_m'] = (centre - ITEM_LENGTH[b]/2*np.array([math.cos(yaw), math.sin(yaw)])).tolist()
        else:
            B['x_m'], B['y_m'] = centre.tolist()
        walls = min(segment_distance(centre, np.array([x1, y1])/1000, np.array([x2, y2])/1000)
                    for _, x1, y1, x2, y2 in WALL_SEGMENTS) - WALL_T/2000
        if walls - bound_radius(B) < .03:
            continue
        if any(np.linalg.norm(centre - item_centre(records[n])) < bound_radius(B) + bound_radius(records[n]) + .04
               for n in others):
            continue
        records[b] = B
        return dict(anchor=a, partner=b, anchor_heading_deg=math.degrees(heading), arrangement=kind, gap_m=gap)
    return None


def run():
    ctx = omni.usd.get_context()
    if not ctx.open_stage(str(args.scene.resolve())):
        raise RuntimeError(f'Could not open {args.scene}')
    stage = ctx.get_stage()
    prims = list(stage.Traverse())
    physics = stage.GetPrimAtPath('/World/Physics')
    PhysxSchema.PhysxSceneAPI.Apply(physics).CreateTimeStepsPerSecondAttr(240)
    PHYSICS_SUBSTEPS = 240 // FRAME_RATE
    robot_root = next(p for p in prims if p.HasAPI(UsdPhysics.ArticulationRootAPI))
    # Stiff position servos like the real DYNAMIXEL arm; USD angular drive gains are per degree.
    for joint in prims:
        if joint.IsA(UsdPhysics.RevoluteJoint) and joint.GetName() in ('joint1', 'joint2', 'joint3', 'joint4'):
            drive = UsdPhysics.DriveAPI.Apply(joint, 'angular')
            # 3 N m instead of the URDF effort of 1 N m, which saturates while lifting (XM430 stall ~4 N m).
            drive.CreateStiffnessAttr(1.75); drive.CreateDampingAttr(.085); drive.CreateMaxForceAttr(3.)
        if joint.IsA(UsdPhysics.RevoluteJoint) and joint.GetName() in ('wheel_left_joint', 'wheel_right_joint'):
            # The imported wheel velocity drive (damping 1) lets the tilted base roll several cm after a reset.
            # A stopped DYNAMIXEL wheel holds zero velocity firmly, so brake the parked base while grasping.
            UsdPhysics.DriveAPI.Apply(joint, 'angular').CreateDampingAttr(50.)
        if joint.IsA(UsdPhysics.PrismaticJoint) and joint.GetName() in ('gripper_left_joint', 'gripper_right_joint'):
            # The importer leaves the mimic finger without gains; both fingers get the same servo.
            drive = UsdPhysics.DriveAPI.Apply(joint, 'linear')
            # 600 N/m saturates the 6 N limit for every item width (35-37 mm items got half the can's squeeze
            # at 300 N/m); 2000 N/m flicked the 11 g can out of the jaws.
            drive.CreateStiffnessAttr(600.); drive.CreateDampingAttr(10.); drive.CreateMaxForceAttr(6.)
    # project3_scene.py makes the low base contacts frictionless so the box-shaped casters do not drag
    # while driving. Parked, the base rests nose-down on that edge and skids on its braked wheels, so the
    # teacher gives it ordinary friction (the base never drives during these trials).
    caster = stage.GetPrimAtPath('/World/PhysicsMaterials/caster')
    if caster:
        material = UsdPhysics.MaterialAPI(caster)
        material.CreateStaticFrictionAttr(.8); material.CreateDynamicFrictionAttr(.8)
    # The URDF end_effector_link carries a 1 cm red visual box at the fingertips. It sits in the wrist
    # D435 view and does not exist on the real robot, so hide it from every camera.
    for prim in prims:
        if (prim.GetName() == 'box' and prim.GetParent().GetName() == 'link5'
                and not prim.HasAPI(UsdPhysics.CollisionAPI)):
            UsdGeom.Imageable(prim).MakeInvisible()
            print('Hidden fingertip marker:', prim.GetPath(), flush=True)
    if args.dark_gripper:
        # The real wrist bracket, gripper body and fingers are black plastic; the converted robot has them light grey
        # (the bracket has no material at all). Domain randomisation tints this colour like the others.
        look = UsdShade.Material.Define(stage, '/World/DarkGripperLook')
        surface = UsdShade.Shader.Define(stage, '/World/DarkGripperLook/Surface')
        surface.CreateIdAttr('UsdPreviewSurface')
        surface.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(.03, .03, .03))
        surface.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(.55)
        look.CreateSurfaceOutput().ConnectToSource(surface.ConnectableAPI(), 'surface')
        link5_prim = next(p for p in prims if p.GetName() == 'link5' and p.IsA(UsdGeom.Xform))
        dark = [p for p in Usd.PrimRange(link5_prim) if p.IsA(UsdGeom.Gprim) and p.GetName() not in ('D435_body', 'box')
                and not p.HasAPI(UsdPhysics.CollisionAPI) and UsdGeom.Imageable(p).ComputeVisibility() != UsdGeom.Tokens.invisible]
        for prim in dark:
            UsdShade.MaterialBindingAPI.Apply(prim).Bind(look, UsdShade.Tokens.strongerThanDescendants)
        print('Dark gripper:', [p.GetName() for p in dark], flush=True)
    sensors = {}
    streams = ((('sensor_color', 'rgb', IMG), ('sensor_color_depth_wide', 'distance_to_image_plane', None),
                ('sensor_pi', 'rgb', PI_SIZE)) if args.v11_sensors else
               (('sensor_color', 'rgb', IMG), ('sensor_depth', 'distance_to_image_plane', IMG)))
    for name, annotator, size in streams:
        prim = next(p for p in prims if p.GetName() == name)
        UsdGeom.Camera(prim).CreateClippingRangeAttr(Gf.Vec2f(.01, 100.))
        if size is None:        # wide depth film: same pixels as the colour camera plus the right margin
            cam_ = UsdGeom.Camera(prim)
            size = (round(IMG[0]*cam_.GetHorizontalApertureAttr().Get()/20.), IMG[1])
        product = rep.create.render_product(str(prim.GetPath()), size)
        reader = rep.AnnotatorRegistry.get_annotator(annotator)
        reader.attach(product)
        sensors[name] = reader
        if name in ('sensor_color', 'sensor_pi') and args.seg_labels:
            # Same render product as the colour frame, so the mask is pixel-aligned with the saved JPEG.
            seg = rep.AnnotatorRegistry.get_annotator('instance_id_segmentation_fast')
            seg.attach(product)
            sensors['seg' if name == 'sensor_color' else 'seg_pi'] = seg
        if name == 'sensor_color' and args.dock_perception:
            aligned = rep.AnnotatorRegistry.get_annotator('distance_to_image_plane')
            aligned.attach(product)
            sensors['aligned_depth'] = aligned
    # Scene built with project3_scene.py --fix-base: anchor the root joint to the world so each trial can
    # move the anchor to its docking pose (the importer anchors it to the /World/Robot Xform).
    anchor = next((UsdPhysics.FixedJoint(p) for p in prims if p.IsA(UsdPhysics.FixedJoint) and p.GetName() == 'root_joint'), None)
    if args.paired_targets and anchor is None:
        raise RuntimeError('--paired-targets needs a scene built with --fix-base')
    if anchor is not None:
        start = UsdGeom.Xformable(stage.GetPrimAtPath('/World/Robot')).ComputeLocalToWorldTransform(0)
        anchor.GetBody0Rel().ClearTargets(True)
        anchor.GetLocalPos0Attr().Set(Gf.Vec3f(start.ExtractTranslation()))
        anchor.GetLocalRot0Attr().Set(Gf.Quatf(start.ExtractRotationQuat()))
    print('Base:', 'pinned to the docking pose (fixed-base scene)' if anchor is not None else 'free', flush=True)
    clock = omni.timeline.get_timeline_interface()
    clock.set_target_framerate(FRAME_RATE)
    clock.play()

    physx_sim = omni.physx.get_physx_simulation_interface()
    sim_clock = {'t': 0., 'render_next': None}

    def now():
        return sim_clock['t'] if args.fast_render else clock.get_current_time()

    def advance(seconds, each=None):
        if args.fast_render:
            # Physics-only frames except the last two of the call and the two before a recorded image
            # (render_next: set by the trial while it records); app.update() also steps the playing timeline.
            frames = max(1, round(seconds*FRAME_RATE))
            for k in range(frames):
                wanted = sim_clock['render_next']
                if (frames > 2 and k >= frames - 2) or sim_clock.get('force') or (wanted is not None and wanted()):
                    app.update()
                else:
                    # The scene steps at 240 Hz (4 substeps per 60 Hz frame, as app.update does). One 1/60 s simulate
                    # step is a single 60 Hz step: grasps slipped (v10 smoke, 2026-12-07; 60 Hz slip of the light can).
                    for j in range(PHYSICS_SUBSTEPS):
                        physx_sim.simulate(1/(FRAME_RATE*PHYSICS_SUBSTEPS), sim_clock['t'] + j/(FRAME_RATE*PHYSICS_SUBSTEPS))
                        physx_sim.fetch_results()
                sim_clock['t'] += 1/FRAME_RATE
                if each is not None:
                    each()
            return
        end = clock.get_current_time() + seconds
        for _ in range(math.ceil(seconds*FRAME_RATE*4) + 60):
            app.update()
            if each is not None:
                each()
            if clock.get_current_time() >= end - 1e-6:
                return
        raise RuntimeError('Physics clock did not advance')

    advance(.5)
    body = Articulation(str(robot_root.GetPath()))
    fingers = [RigidPrim(str(next(p for p in prims if p.GetName() == f'gripper_{s}_link' and
                                  p.HasAPI(UsdPhysics.RigidBodyAPI)).GetPath())) for s in ('left', 'right')]
    items = {n: RigidPrim(f'/World/Project3/Items/{p}') for n, p in ITEM_PRIM.items()}
    arm = body.get_dof_indices(['joint1', 'joint2', 'joint3', 'joint4', 'gripper_left_joint', 'gripper_right_joint'])

    # Gripper values in this file (commands, recorded state/action) are real-robot commands (floor_grasp.GRIP_*);
    # the two Isaac finger joints get the joint with the same jaw gap.
    def arm_dofs(q5):
        finger = F.sim_finger(q5[4])
        return [*q5[:4], finger, finger]

    def arm_targets(q5):
        body.set_dof_position_targets([arm_dofs(q5)], dof_indices=arm)

    def arm_state():
        q = body.get_dof_positions(dof_indices=arm).numpy()[0][:5].astype(float)
        q[4] = F.real_gripper(q[4])
        return q
    wheels = body.get_dof_indices(['wheel_left_joint', 'wheel_right_joint'])
    start_z = float(body.get_world_poses()[0].numpy()[0][2])

    def tips():
        out = []
        for finger in fingers:
            p, q = finger.get_world_poses()
            axis = gf_rotation(q.numpy()[0]).TransformDir(Gf.Vec3d(1, 0, 0))
            out.append(p.numpy()[0] + .0443*np.array(axis))
        return np.array(out)

    def pose_of(prim):
        p, q = prim.get_world_poses()
        return p.numpy()[0].astype(float), q.numpy()[0].astype(float)

    def yaw_of(q):
        fwd = gf_rotation(q).TransformDir(Gf.Vec3d(1, 0, 0))
        return math.atan2(fwd[1], fwd[0])

    def hamilton(a, b):
        w1, x1, y1, z1 = a; w2, x2, y2, z2 = b
        return [w1*w2-x1*x2-y1*y2-z1*z2, w1*x2+x1*w2+y1*z2-z1*y2, w1*y2-x1*z2+y1*w2+z1*x2, w1*z2+x1*y2-y1*x2+z1*w2]

    def set_base(xy, heading):
        """Move the pinned base (fixed-base scene) without settling: anchor and root together."""
        q = [math.cos(heading/2), 0., 0., math.sin(heading/2)]
        anchor.GetLocalPos0Attr().Set(Gf.Vec3f(float(xy[0]), float(xy[1]), 0.))
        anchor.GetLocalRot0Attr().Set(Gf.Quatf(*q))
        body.set_world_poses([[float(xy[0]), float(xy[1]), 0.]], [q])

    def clear_of_obstacles(xy, heading, others):
        u = np.array([math.cos(heading), math.sin(heading)])
        centre = np.asarray(xy) + BASE_CENTER*u
        walls = min(segment_distance(centre, np.array([x1, y1])/1000, np.array([x2, y2])/1000)
                    for _, x1, y1, x2, y2 in WALL_SEGMENTS) - WALL_T/2000
        near = min((np.linalg.norm(centre-np.array(o[:2])) - ITEM_RADIUS[n] for n, o in others), default=9.)
        return min(walls, near) - BASE_RADIUS

    CAM_POINTS = UC.surface(*UC.link5_boxes()['D435'])          # D435 collider surface in the link5 frame
    link5 = RigidPrim(str(next(p for p in prims if p.GetName() == 'link5' and p.HasAPI(UsdPhysics.RigidBodyAPI)).GetPath()))

    def camera_to_world():
        """Wrist colour camera pose (USD row-vector matrix) and intrinsics from the rendered camera prim."""
        cam = UsdGeom.Camera(cameras[0])
        p, q = pose_of(link5)
        parent = Gf.Matrix4d().SetRotate(gf_rotation(q)); parent.SetTranslateOnly(Gf.Vec3d(*map(float, p)))
        m = UsdGeom.Xformable(cameras[0]).GetLocalTransformation() * parent
        f = cam.GetFocalLengthAttr().Get()
        (w, h), ah, av = IMG, cam.GetHorizontalApertureAttr().Get(), cam.GetVerticalApertureAttr().Get()
        fx, fy = f*w/ah, f*h/av
        # principal point from the film offsets (sim/project3_scene.py: offset = (W/2 - cx) A/W, (cy - H/2) V/H)
        cx = w/2 - (cam.GetHorizontalApertureOffsetAttr().Get() or 0.)*w/ah
        cy = h/2 + (cam.GetVerticalApertureOffsetAttr().Get() or 0.)*h/av
        return np.array(m), fx, fy, cx, cy

    look_rng = np.random.default_rng(seeds[0] if seeds else 0)
    shake_rng = np.random.default_rng((seeds[0] if seeds else 0) + 7919)

    cam_look = dict(look=None, rng=None)

    def save_v11_streams(rgb_path):
        """v11: aligned depth (real D435 look, u16 mm PNG) and Pi frame (JPEG) next to the wrist frame rgb_path.
        Returns {'depth': path, 'pi': path} or None when a stream has no frame yet."""
        wide = np.asarray(sensors['sensor_color_depth_wide'].get_data(), np.float32)
        pi = np.asarray(sensors['sensor_pi'].get_data())
        if wide.ndim != 2 or wide.shape[0] != IMG[1] or pi.shape[:2] != (PI_SIZE[1], PI_SIZE[0]):
            return None
        _, fx, _, _, _ = camera_to_world()
        depth = depth_look.realsense_aligned(wide, fx, look_rng, width=IMG[0])
        colour = np.asarray(sensors['sensor_color'].get_data())
        if colour.shape[:2] == depth.shape:
            depth = depth_look.dark_near_holes(depth, colour)
        mm = np.clip(np.round(depth*1000), 0, 65535).astype('<u2')
        out = dict(depth=rgb_path.with_name(rgb_path.stem + '_depth.png'), pi=rgb_path.with_name(rgb_path.stem + '_pi.jpg'))
        Image.fromarray(mm).save(out['depth'])
        pi = cam_look['look'].pi(pi, cam_look['rng']) if cam_look['look'] else pi[:, :, :3]
        Image.fromarray(pi).save(out['pi'], quality=90)
        return out

    def look_wrist(rgb, blur=(0., 0.)):
        return cam_look['look'].wrist(rgb, cam_look['rng'], blur) if cam_look['look'] else rgb[:, :, :3]

    SEG_ID = {n: i + 1 for i, n in enumerate(ITEM_PRIM)}      # mask values: 1 can, 2 PET, 3 carton

    def save_seg(rgb_path, condition, held, key='seg', size=IMG):
        """--seg-labels: item instance mask (u8 PNG next to the frame) and the labels of the items in it, or None
        when the segmentation has no frame of the image size yet."""
        out = sensors[key].get_data()
        ids = np.asarray(out['data']).reshape(out['data'].shape[:2]) if out is not None else None
        if ids is None or ids.shape != (size[1], size[0]):
            return None
        mask = np.zeros(ids.shape, np.uint8)
        for key, path in out['info']['idToLabels'].items():
            path = path if isinstance(path, str) else str(path)
            for n, prim_name in ITEM_PRIM.items():
                if path.startswith(f'/World/Project3/Items/{prim_name}/'):
                    mask[ids == int(key)] = SEG_ID[n]
        objects = []
        for n, value in SEG_ID.items():
            area = int((mask == value).sum())
            if area:
                up = quat_matrix(pose_of(items[n])[1])[:, 2]
                objects.append(dict(item=n, id=value, area=area, condition=condition.get(n, 'intact'),
                                    pose='upright' if abs(float(up[2])) > .7 else 'lying', held=n in held))
        path = rgb_path.with_name(rgb_path.stem + '_seg.png')
        Image.fromarray(mask).save(path)
        return dict(mask=path.name, objects=objects)

    def perceive_and_dock(actual, plan, ideal, item_pose_now, target, r):
        """Observation stop -> measured item -> docking pose. Returns ([(xy, heading, clearance)], info)."""
        _, head_i, _ = ideal[0][0], ideal[0][1], ideal[0][2]
        base_i = ideal[0][0]
        u = np.array([math.cos(head_i), math.sin(head_i)])
        pre_xy = base_i - args.pre_dock*u + r.normal(0, args.arrive_noise[0], 2)
        pre_head = head_i + math.radians(r.normal(0, args.arrive_noise[1]))
        place_robot(pre_xy, pre_head, F.OBSERVE)
        advance(.3)
        depth = np.asarray(sensors['aligned_depth'].get_data(), float)
        m, fx, fy, cx, cy = camera_to_world()
        pts = L.depth_to_points(depth, fx, fy, cx, cy, m, usd=True)
        pts, level = L.level_floor(pts, m[3, :3])
        p_now, q_now = pose_of(body)
        h_now = yaw_of(q_now)
        u_now = np.array([math.cos(h_now), math.sin(h_now)])
        centre = p_now[:2] + BASE_CENTER*u_now
        expect = p_now[:2] + (args.pre_dock + plan['grip'][0] + F.JOINT1_X)*u_now
        est = L.locate(pts, expect, keep_out=lambda xy: np.linalg.norm(xy - centre, axis=1) < BASE_RADIUS + .02)
        grip_gt, axis_gt = grasp_point(actual, plan, *item_pose_now)
        info = dict(pre_dock=[*map(float, p_now[:2]), h_now], level=level, error='')
        if est is None:
            info['error'] = 'item not found'
            return [], info
        poses, grip_est = L.dock_poses(target, est, h_now)
        bx, by, bh, plan_est = poses[0]
        ax_gt = math.atan2(axis_gt[1], axis_gt[0])
        yaw_err = (math.degrees(est['yaw'] - ax_gt) + 90) % 180 - 90
        info.update(pose_est=est['pose'], pose_ok=est['pose'] == actual['pose'], grip_err_m=float(np.linalg.norm(grip_est - grip_gt)),
                    yaw_err_deg=float(yaw_err), height=est['height'], length=est['length'], width=est['width'], points=est['points'])
        xy = np.array([bx, by]) + r.normal(0, args.motion_noise[0], 2)
        hd = bh + math.radians(r.normal(0, args.motion_noise[1]))
        # Where the true grasp point ends up in the final base frame (ideal: straight ahead at the grasp radius).
        rel = grip_gt - xy
        fwd = rel @ np.array([math.cos(hd), math.sin(hd)]) - F.JOINT1_X
        side = rel @ np.array([-math.sin(hd), math.cos(hd)])
        info.update(final_forward_err_m=float(fwd - plan['grip'][0]), final_side_err_m=float(side),
                    final_axis_err_deg=float((math.degrees(hd - ax_gt) + 90) % 180 - 90) if actual['pose'] == 'lying' else None)
        print(f"PERCEPTION {target} {actual['pose']}->{est['pose']} grip err {info['grip_err_m']*1000:.0f} mm, yaw err {yaw_err:.1f} deg, "
              f"final fwd {info['final_forward_err_m']*1000:+.0f} side {side*1000:+.0f} mm, floor tilt {level['tilt_deg']:.2f} deg", flush=True)
        return [(xy, hd, clear_of_obstacles(xy, hd, []))], info

    def place_robot(base_xy, heading, ready):
        """Teleport the base to (x, y, heading) with the arm in its ready pose.

        The parked base rests nose-down on its front edge (2-9 deg depending on the arm pose). Teleporting it
        level makes it drop onto that edge and skid by up to 4 cm and 12 deg, so each pass keeps the settled
        tilt and only corrects the horizontal position and the heading."""
        q0 = body.get_dof_positions().numpy()[0].copy()
        q0[arm] = arm_dofs([*ready, F.GRIP_OPEN])
        arm_targets([*ready, F.GRIP_OPEN])
        body.set_dof_velocity_targets([[0., 0.]], dof_indices=wheels)
        if anchor is not None:
            # Pinned base: move the world anchor and the root together, level at floor height.
            q = [math.cos(heading/2), 0., 0., math.sin(heading/2)]
            anchor.GetLocalPos0Attr().Set(Gf.Vec3f(float(base_xy[0]), float(base_xy[1]), 0.))
            anchor.GetLocalRot0Attr().Set(Gf.Quatf(*q))
            body.set_world_poses([[*base_xy, 0.]], [q])
            body.set_velocities([[0.]*3], [[0.]*3])
            body.set_dof_positions([q0]); body.set_dof_velocities([np.zeros_like(q0)])
            advance(.4)
            p, q = pose_of(body)
            return dict(position_m=float(np.linalg.norm(p[:2]-base_xy)),
                        heading_deg=math.degrees((yaw_of(q)-heading+math.pi) % math.tau - math.pi), passes=1)
        p, q = pose_of(body)
        for attempt in range(5):
            turn = heading - yaw_of(q)
            q = hamilton([math.cos(turn/2), 0., 0., math.sin(turn/2)], q)
            body.set_world_poses([[*base_xy, p[2]]], [q])
            body.set_velocities([[0.]*3], [[0.]*3])
            if attempt == 0:
                body.set_dof_positions([q0])
            body.set_dof_velocities([np.zeros_like(q0)])
            advance(.4)
            p, q = pose_of(body)
            error = (float(np.linalg.norm(p[:2]-base_xy)), math.degrees((yaw_of(q)-heading+math.pi) % math.tau - math.pi))
            if error[0] < .002 and abs(error[1]) < .3:
                break
        return dict(position_m=error[0], heading_deg=error[1], passes=attempt+1)

    def joints_for(waypoint, grip_xy, u, base_p, base_r):
        """Joint targets placing the fingertip on the radial line through the grasp point."""
        r, z, pitch = waypoint
        point = np.array([*(grip_xy + (r - plan['grip'][0])*u), z])
        local = np.array(base_r.GetInverse().TransformDir(Gf.Vec3d(*(point - base_p))))
        forward = base_r.TransformDir(Gf.Vec3d(1, 0, 0))
        tilt = -math.asin(max(-1., min(1., forward[2])))     # nose-down base pitch
        dx = local[0] - F.JOINT1_X
        q = F.ik(math.hypot(dx, local[1]), local[2] - F.SHOULDER_Z, pitch - tilt, math.atan2(local[1], dx))
        if not F.within_limits(q):
            raise ValueError(f'Waypoint {waypoint} outside the R6 joint limits: {q}')
        return q

    rng = np.random.default_rng(12345)
    student = None
    if args.student:
        env = os.environ.copy()
        env.pop('PYTHONHOME', None)
        # Kit rewrites the Python and library paths; give the worker the training environment instead.
        env.update(PYTHONPATH=os.environ.get('WAFFLE_LEARNING_DEPS', str(Path.home()/'waffle_mpx/.learning-deps')),
                   LD_LIBRARY_PATH='', HF_HUB_OFFLINE='1')
        worker = ROOT/'learning/student_worker.py'
        student = subprocess.Popen([str(args.student_python), str(worker), str(args.student.resolve())],
                                   stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, env=env)
        hello = json.loads(student.stdout.readline())
        if not hello.get('ready'):
            raise RuntimeError('student worker did not start')
        print('Student:', args.student, flush=True)

    # ---------------------------------------------------------------- domain randomisation
    # sensor_color_depth_wide (v11) is the same D435 as sensor_color: it must get the same mount error, or the aligned
    # depth is off the colour frame by the mount rotation (1.2 deg std, ~12 px)
    cameras = [p for p in prims if p.GetName() in ('sensor_color', 'sensor_depth', 'sensor_color_depth_wide')]
    camera_base = {c.GetPath(): UsdGeom.Xformable(c).GetLocalTransformation() for c in cameras}
    camera_mount = dict(camera_base)                 # with this trial's mount error (shake is applied on top)
    pi_cams = [p for p in prims if p.GetName() == 'sensor_pi']
    for c in pi_cams:
        camera_mount[c.GetPath()] = UsdGeom.Xformable(c).GetLocalTransformation()
    shake = dict(amp=None, x=np.zeros((2, 3)))
    shaders = {str(p.GetPath()): p for p in stage.Traverse() if p.IsA(UsdShade.Shader)
               and UsdShade.Shader(p).GetInput('diffuseColor') and UsdShade.Shader(p).GetInput('diffuseColor').Get() is not None}
    base_colors = {k: Gf.Vec3f(UsdShade.Shader(p).GetInput('diffuseColor').Get()) for k, p in shaders.items()}
    item_labels = [p for p in stage.Traverse() if p.GetName() == 'Label'
                   and f"/Items/{ITEM_PRIM['pet_bottle']}/" in str(p.GetPath()) and p.IsA(UsdGeom.Imageable)]
    physics_mats = {str(p.GetPath()): (UsdPhysics.MaterialAPI(p).GetStaticFrictionAttr().Get(),
                                       UsdPhysics.MaterialAPI(p).GetDynamicFrictionAttr().Get())
                    for p in stage.Traverse() if p.HasAPI(UsdPhysics.MaterialAPI) and '/Items/' in str(p.GetPath())}
    item_mass = {n: UsdPhysics.MassAPI(stage.GetPrimAtPath(f'/World/Project3/Items/{p}')).GetMassAttr().Get()
                 for n, p in ITEM_PRIM.items()}

    def set_softness(scale=1.):
        """Compliant contact on the can and carton materials (--soft-items); returns {item: N/m}."""
        out = {}
        for n, k in zip(('can_slim', 'paper_pack'), args.soft_items):
            for path in physics_mats:
                if f"/Items/{ITEM_PRIM[n]}/" not in path:
                    continue
                api = PhysxSchema.PhysxMaterialAPI.Apply(stage.GetPrimAtPath(path))
                api.CreateCompliantContactStiffnessAttr().Set(float(k*scale))
                api.CreateCompliantContactDampingAttr().Set(.3)
                out[n] = float(k*scale)
        return out
    if args.soft_items:
        print('Soft items:', set_softness(), flush=True)
    dome = UsdLux.DomeLight(stage.GetPrimAtPath('/World/Light'))
    sun = UsdLux.DistantLight.Define(stage, '/World/RandomSun')
    sun.CreateIntensityAttr(0.)
    sun_rotate = UsdGeom.Xformable(sun).AddRotateXYZOp()
    # Floor texture: a visual-only textured sheet 0.3 mm above the arena floor (below the tape marks), switched
    # per trial among tools/make_floor_textures.py textures or hidden (plain grey floor). The real arena floor is
    # not specified and the first real trials ran on carpet.
    floor_textures = sorted((ROOT/'textures').glob('floor_*.png'))
    floor_sheet = floor_tex = None
    if args.randomize and floor_textures and not args.real_look:
        x0, y0, x1, y1, tile = -.5, -.5, 2.9, 2.5, .5
        floor_sheet = UsdGeom.Mesh.Define(stage, '/World/RandomFloor')
        floor_sheet.CreatePointsAttr([Gf.Vec3f(x0, y0, .0003), Gf.Vec3f(x1, y0, .0003), Gf.Vec3f(x1, y1, .0003), Gf.Vec3f(x0, y1, .0003)])
        floor_sheet.CreateFaceVertexCountsAttr([4]); floor_sheet.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
        floor_sheet.CreateNormalsAttr([Gf.Vec3f(0, 0, 1)]*4); floor_sheet.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
        floor_sheet.CreateExtentAttr([Gf.Vec3f(x0, y0, 0), Gf.Vec3f(x1, y1, .001)])
        UsdGeom.PrimvarsAPI(floor_sheet).CreatePrimvar('st', Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex).Set(
            [Gf.Vec2f(x0/tile, y0/tile), Gf.Vec2f(x1/tile, y0/tile), Gf.Vec2f(x1/tile, y1/tile), Gf.Vec2f(x0/tile, y1/tile)])
        mat = UsdShade.Material.Define(stage, '/World/RandomFloorLook')
        surface = UsdShade.Shader.Define(stage, '/World/RandomFloorLook/Surface')
        surface.CreateIdAttr('UsdPreviewSurface')
        surface.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(.9)
        reader = UsdShade.Shader.Define(stage, '/World/RandomFloorLook/ST')
        reader.CreateIdAttr('UsdPrimvarReader_float2')
        reader.CreateInput('varname', Sdf.ValueTypeNames.Token).Set('st')
        floor_tex = UsdShade.Shader.Define(stage, '/World/RandomFloorLook/Texture')
        floor_tex.CreateIdAttr('UsdUVTexture')
        floor_tex.CreateInput('file', Sdf.ValueTypeNames.Asset).Set(str(floor_textures[0]))
        floor_tex.CreateInput('wrapS', Sdf.ValueTypeNames.Token).Set('repeat')
        floor_tex.CreateInput('wrapT', Sdf.ValueTypeNames.Token).Set('repeat')
        floor_tex.CreateInput('scale', Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(1, 1, 1, 1))
        floor_tex.CreateInput('st', Sdf.ValueTypeNames.Float2).ConnectToSource(reader.ConnectableAPI(), 'result')
        surface.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).ConnectToSource(floor_tex.ConnectableAPI(), 'rgb')
        mat.CreateSurfaceOutput().ConnectToSource(surface.ConnectableAPI(), 'surface')
        UsdShade.MaterialBindingAPI.Apply(floor_sheet.GetPrim()).Bind(mat)
        floor_sheet.MakeInvisible()
    look = RL.RealLook(stage, dome, sun, bumps=not args.no_relief) if args.real_look else None
    templates = ['{pose} {item}을 집어 들어 올려', '{pose} {item}을 집어 줘', '바닥에 {pose} {item}을 잡아서 들어 올려',
                 '{item}이 {where} 있어. 집어 들어 올려', '{pose} {item} 하나를 들어 올려']
    where = {'upright': '세워져', 'lying': '누워'}

    # Damage conditions authored in the props: the tagged parts of the chosen condition are shown and collide.
    conditions = {}
    for n, prim_name in ITEM_PRIM.items():
        tagged = [p for p in Usd.PrimRange(stage.GetPrimAtPath(f'/World/Project3/Items/{prim_name}'))
                  if p.GetAttribute('project3:condition') and p.GetAttribute('project3:condition').Get()]
        if any(p.GetAttribute('project3:condition').Get() != 'intact' for p in tagged):
            conditions[n] = tagged
    if args.damage and not conditions:
        raise RuntimeError('The scene props have no damaged shapes; rebuild them with tools/build_usd.py')

    def set_condition(item, chosen):
        for prim in conditions[item]:
            on = prim.GetAttribute('project3:condition').Get() == chosen
            image = UsdGeom.Imageable(prim)
            image.MakeVisible() if on else image.MakeInvisible()
            for part in Usd.PrimRange(prim):
                if part.HasAPI(UsdPhysics.CollisionAPI):
                    UsdPhysics.CollisionAPI(part).CreateCollisionEnabledAttr(on)

    def randomize(r, centre=None):
        """Per-trial appearance and contact variation; returns the values for episode.json.
        With --real-look the floor, light and item colours come from sim/real_look.py around `centre` (x, y)."""
        out = {}
        tint = lambda base, spread: Gf.Vec3f(*np.clip(np.array(base) + r.normal(0, spread, 3), 0, 1))
        gray = r.uniform(.35, .78)
        colors = {'/World/Project3/CommonMap/Looks/Floor/Surface': tint((gray,)*3, .03),
                  '/World/Project3/CommonMap/Looks/Wall/Surface': tint((r.uniform(.70, .95),)*3, .03)}
        # Item looks as the real ones (user, 2026-12-04): the can is always Coca-Cola red; the PET bottle has a red
        # cap and a blue label, or no label at all (stripped: clear bottle); the carton is the chocoemong (yellow and
        # brown) or matcha-emong (green and white) print from the real photos (v12).
        pet_label = bool(r.random() < .6)
        for label in item_labels:
            (UsdGeom.Imageable(label).MakeVisible if pet_label else UsdGeom.Imageable(label).MakeInvisible)()
        out['pet_label'] = pet_label
        if look is not None:
            # floor, light, item colours, floor contact: measured on the real robot (sim/real_look.py)
            UsdShade.Shader(shaders['/World/Project3/CommonMap/Looks/Wall/Surface']).GetInput('diffuseColor').Set(
                colors['/World/Project3/CommonMap/Looks/Wall/Surface'])
            out.update(look.apply(r, centre if centre is not None else (1.2, 1.0)))
        else:
            carton = ['yellow-brown', 'green-white'][int(r.choice(2))]
            paper_tex = stage.GetPrimAtPath(f"/World/Project3/Items/{ITEM_PRIM['paper_pack']}/Looks/Paper/Texture")
            if paper_tex:
                UsdShade.Shader(paper_tex).GetInput('file').Set(Sdf.AssetPath(str(
                    ROOT/'textures'/{'yellow-brown': 'paper_choco.jpg', 'green-white': 'paper_matcha.jpg'}[carton])))
            looks = {'CokeRed': ((.80, .04, .05), .02), 'Label': ((.15, .38, .80), .04), 'Cap': ((.85, .08, .10), .03)}
            for path, base in base_colors.items():
                if '/Items/' in path:
                    name = path.split('/Looks/')[1].split('/')[0] if '/Looks/' in path else ''
                    colors[path] = tint(*looks[name]) if name in looks else tint(base, .03)
            out.update(carton_colors=carton)
            for path, color in colors.items():
                UsdShade.Shader(shaders[path]).GetInput('diffuseColor').Set(color)
            out['floor_gray'] = gray
            if floor_sheet is not None:
                # The course arena floor is carpet-like (user, 2026-12-03): 60 % carpet, 25 % other floors, 15 % plain.
                carpets = [f for f in floor_textures if 'carpet' in f.stem]
                others = [f for f in floor_textures if 'carpet' not in f.stem]
                u = r.random()
                if u < .15:
                    floor_sheet.MakeInvisible()
                    out['floor_texture'] = None
                else:
                    pool = carpets if (u < .75 and carpets) or not others else others
                    choice = pool[int(r.integers(len(pool)))]
                    b = float(r.uniform(.7, 1.2))
                    floor_tex.GetInput('file').Set(str(choice))
                    floor_tex.GetInput('scale').Set(Gf.Vec4f(b, b, b, 1))
                    floor_sheet.MakeVisible()
                    out.update(floor_texture=choice.stem, floor_brightness=b)
            warm = r.uniform(-1, 1)
            dome.GetIntensityAttr().Set(float(r.uniform(350, 1400)))
            dome.GetColorAttr().Set(Gf.Vec3f(1., 1. - .08*abs(warm) if warm > 0 else 1., 1. - .2*warm if warm > 0 else 1.))
            sun.GetIntensityAttr().Set(float(r.choice([0., r.uniform(300, 2500)])))
            sun_rotate.Set(Gf.Vec3f(float(r.uniform(-60, -15)), float(r.uniform(-40, 40)), float(r.uniform(0, 360))))
            out.update(dome_intensity=float(dome.GetIntensityAttr().Get()), sun_intensity=float(sun.GetIntensityAttr().Get()), warm=float(warm))
        # D435 mount error: the printed bracket and screws place the camera within a few mm and degrees.
        angles = r.normal(0, 1.2, 3); shift = r.normal(0, .002, 3)
        delta = Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(1, 0, 0), angles[0]) * Gf.Rotation(Gf.Vec3d(0, 1, 0), angles[1])
                                        * Gf.Rotation(Gf.Vec3d(0, 0, 1), angles[2]))
        delta.SetTranslateOnly(Gf.Vec3d(*shift))
        for cam in cameras:
            op = UsdGeom.Xformable(cam).GetOrderedXformOps()[0]
            camera_mount[cam.GetPath()] = delta * camera_base[cam.GetPath()]
            op.Set(camera_mount[cam.GetPath()])
        out.update(camera_rot_deg=angles.tolist(), camera_shift_m=shift.tolist())
        if args.shake:
            shake['amp'] = np.array(args.shake)*r.uniform(.5, 1.5)
            out['shake_deg'] = shake['amp'].tolist()
        scale = float(r.uniform(.8, 1.2))
        for path, (fs, fd) in physics_mats.items():
            api = UsdPhysics.MaterialAPI(stage.GetPrimAtPath(path))
            api.GetStaticFrictionAttr().Set(fs*scale); api.GetDynamicFrictionAttr().Set(fd*scale)
        if args.soft_items:
            out['item_contact_stiffness'] = set_softness(float(r.uniform(.7, 1.4)))
        masses = {}
        for n, prim_name in ITEM_PRIM.items():
            masses[n] = float(item_mass[n]*r.uniform(.8, 1.3))
            UsdPhysics.MassAPI(stage.GetPrimAtPath(f'/World/Project3/Items/{prim_name}')).GetMassAttr().Set(masses[n])
        out.update(item_friction_scale=scale, item_mass_kg=masses)
        if args.camera_look:
            cam_look['look'] = camera_look.Look.draw(r)
            cam_look['rng'] = np.random.default_rng(int(r.integers(1 << 31)))
            out['camera_look'] = cam_look['look'].params()
        return out
    summary = []
    step_frames = round(FRAME_RATE/args.hz)
    if args.paired_targets:
        (args.output/'starts').mkdir()
    for seed in seeds:
        records = {r['item']: r for r in draw(seed)}
        trial_items = args.items
        paired_input = None
        if args.paired_targets:
            trial_items, records = P.layout(seed, args.items, records)
        scene_pair = make_pair(seed, records) if args.pairs else None
        shared = {}       # --pairs: the start found in the anchor's trial, reused in the partner's
        if scene_pair:
            trial_items = [scene_pair['anchor'], scene_pair['partner'],
                           *(n for n in trial_items if n not in (scene_pair['anchor'], scene_pair['partner']))]
        for target in trial_items:
            record = records[target]
            trial_rng = np.random.default_rng([seed, ITEM_ORDER.index(target), 2026])
            in_pair = bool(scene_pair) and target in (scene_pair['anchor'], scene_pair['partner'])
            # Both trials of a pair look the same (lighting, colours, mount error, base) so that only the
            # instruction tells them apart.
            scene_rng = np.random.default_rng([seed, 2091]) if args.paired_targets or in_pair else trial_rng
            sim_clock['render_next'], sim_clock['force'] = None, False
            # Docking / start noise per trial too (was one stream over the whole run, so a trial depended on the ones
            # before it): the same seed and item now gets the same noise in every run and in show_student.sh.
            rng = np.random.default_rng([seed, ITEM_ORDER.index(target), 12345])
            domain, height = {}, None
            if args.damage:
                chosen = {}
                for n in conditions:
                    names = sorted({p.GetAttribute('project3:condition').Get() for p in conditions[n]} - {'intact'})
                    chosen[n] = names[int(scene_rng.integers(len(names)))] if scene_rng.random() < args.damage else 'intact'
                    set_condition(n, chosen[n])
                domain['condition'] = chosen
                height = next((float(p.GetAttribute('project3:height').Get()) for p in conditions.get(target, [])
                               if p.GetAttribute('project3:condition').Get() == chosen.get(target)
                               and p.GetAttribute('project3:height')), None)
                domain['height_m'] = height
                advance(1/FRAME_RATE)
            if args.randomize:
                around = [target] if not in_pair else [scene_pair['anchor'], scene_pair['partner']]
                centre = np.mean([[records[n]['x_m'], records[n]['y_m']] for n in around], 0)
                domain.update(randomize(scene_rng, centre))
            # Drop the items at the drawn poses with the robot parked in the start zone, then plan from where they
            # actually settle: a crushed can, about as long as it is wide, may roll a few cm or stand on its end.
            for n, prim in items.items():
                p, q = item_pose(records[n])
                prim.set_world_poses([p], [q]); prim.set_velocities([[0.]*3], [[0.]*3])
            park = F.plan(target, 'upright')
            place_robot(np.array([.30, .30]), 0., F.ik(park['home'][0], park['home'][1]-F.SHOULDER_Z, park['home'][2]))
            advance(.8)
            settled = {n: pose_of(prim) for n, prim in items.items()}
            settle = max(np.linalg.norm(settled[n][0] - item_pose(records[n])[0]) for n in items)
            rot = gf_rotation(settled[target][1])
            z_axis, x_axis = rot.TransformDir(Gf.Vec3d(0, 0, 1)), rot.TransformDir(Gf.Vec3d(1, 0, 0))
            pose = 'upright' if abs(z_axis[2]) > .7 else 'lying'
            yaw = math.atan2(x_axis[1], x_axis[0]) if pose == 'upright' else math.atan2(z_axis[1], z_axis[0])
            roll = 0. if abs(x_axis[2]) > .7 else 90.   # lying carton: 50 mm side vertical (0) or 37 mm (90)
            actual = dict(record, pose=pose, yaw_deg=math.degrees(yaw), roll_deg=roll)
            plan = F.plan(target, pose, roll, height)
            others = [(n, settled[n][0]) for n in items if n != target]
            name = f'seed{seed:05d}-{target}-{record["pose"]}'
            result = dict(seed=seed, item=target, pose=record['pose'], roll_deg=record['roll_deg'],
                          yaw_deg=record['yaw_deg'], space=record['space'], settled_pose=pose, settled_roll_deg=roll,
                          settle_m=float(settle))
            candidates = [] if args.paired_targets else dock(actual, plan, others, rng, settled[target], seed=seed)
            if args.upright_pack_heading and target == 'paper_pack' and pose == 'upright':
                result['pack_heading_offset_deg'] = args.upright_pack_heading*float(np.random.default_rng([seed, 4545]).uniform(-1., 1.))
            if in_pair and target == scene_pair['anchor']:
                # The anchor docks from the side the partner was placed for.
                want = math.radians(scene_pair['anchor_heading_deg'])
                candidates.sort(key=lambda c: abs(A10.wrap(c[1] - want)))
            if not args.paired_targets and not candidates:
                result.update(success=False, reason='no collision-free docking pose')
                summary.append(result)
                print('TEACHER', name, 'SKIP', result['reason'], flush=True)
                continue
            if args.dock_perception:
                candidates, perception = perceive_and_dock(actual, plan, candidates, settled[target], target, trial_rng)
                result['perception'] = perception
                if not candidates:
                    result.update(success=False, reason='perception: ' + perception['error'])
                    summary.append(result)
                    print('TEACHER', name, 'FAIL', result['reason'], flush=True)
                    continue
            ready = F.ik(plan['home'][0], plan['home'][1]-F.SHOULDER_Z, plan['home'][2])
            waypoints = F.stages(plan)
            targets, errors = ([] if args.paired_targets else None), []
            # Re-dock (next heading, fresh noise) until the waypoints computed from the measured base pose fit the
            # R6 joint limits. The settled items are left where they are.
            for attempt in range(0 if args.paired_targets else 4):
                if attempt and attempt % len(candidates) == 0:
                    candidates = dock(actual, plan, others, rng, settled[target], seed=seed)
                base_xy, heading, clearance = candidates[attempt % len(candidates)]
                dock_error = place_robot(base_xy, heading, ready)
                initial = {n: pose_of(prim) for n, prim in items.items()}
                base_p, base_q = pose_of(body)
                base_r = gf_rotation(base_q)
                grip_xy, axis = grasp_point(actual, plan, *initial[target])
                to_grip = grip_xy - (base_p[:2] + F.JOINT1_X*np.array(base_r.TransformDir(Gf.Vec3d(1, 0, 0)))[:2])
                u = to_grip/np.linalg.norm(to_grip)
                plan_xy = grip_xy
                if args.blind_teacher:
                    fwd = np.array(base_r.TransformDir(Gf.Vec3d(1, 0, 0)))[:2]; u = fwd/np.linalg.norm(fwd)
                    plan_xy = base_p[:2] + (F.JOINT1_X + plan['grip'][0])*u
                try:
                    targets = [(n, joints_for(w, plan_xy, u, base_p, base_r), s_, g) for n, w, s_, g in waypoints]
                    break
                except ValueError as error:
                    errors.append(f'dock {dock_error["position_m"]*1000:.1f} mm {dock_error["heading_deg"]:.1f} deg: {error}')
            if targets is None:
                result.update(success=False, reason='arm plan outside joint limits after 4 dockings', attempts=errors)
                summary.append(result)
                print('TEACHER', name, 'SKIP', result['reason'], *errors, sep='\n   ', flush=True)
                continue
            approach, absent = None, None
            stopped_none, modes_seen = None, []
            if args.paired_targets:
                result['pair'] = pair = dict(items=list(trial_items), scored=False)
                start_xy, start_yaw = np.array(P.START[:2]), P.START[2]
                dock_error = place_robot(start_xy, start_yaw, F.LOOK)
                initial = {n: pose_of(prim) for n, prim in items.items()}
                base_p, base_q = pose_of(body)
                base_r = gf_rotation(base_q)
                heading = math.radians(record['yaw_deg'])
                u = np.array([math.cos(heading), math.sin(heading)])
                clearance = clear_of_obstacles(start_xy, start_yaw, [(n, p) for n, (p, _) in initial.items()])
                plans = {n: F.plan(n, records[n]['pose'], records[n]['roll_deg']) for n in items}
                plans[target] = plan
                grip_xy, axis = grasp_point(actual, plan, *initial[target])
                projection = camera_to_world()
                pixels = {n: P.visible_pixel([*grasp_point(records[n], plans[n], *initial[n])[0], plans[n]['grip'][1]],
                                             *projection, *IMG) for n in trial_items}
                snapshot = [(base_p, base_q), pose_of(link5), *initial.values()]
                q = arm_state()
                reason = None
                if clearance <= 0 or any(pixel is None for pixel in pixels.values()):
                    reason = 'shared start does not have two visible, reachable candidates'
                elif abs(pixels[trial_items[0]][0] - pixels[trial_items[1]][0]) < 50:
                    reason = 'candidate images overlap at the shared start'
                elif paired_input and (not P.same_start(paired_input['poses'], snapshot)
                                       or not np.allclose(q, paired_input['state'][2:], atol=.008, rtol=0)):
                    reason = 'scene did not reset to the shared start'
                if reason:
                    result.update(success=False, reason=reason)
                    summary.append(result)
                    print('TEACHER', name, 'SKIP', reason, flush=True)
                    continue
                if paired_input is None:
                    start_rgb = args.output/'starts'/f'seed{seed:05d}.jpg'
                    rgb = np.asarray(sensors['sensor_color'].get_data())
                    Image.fromarray(rgb[:, :, :3]).save(start_rgb, quality=95)
                    paired_input = dict(poses=snapshot, state=[0., 0., *q.tolist()], image=start_rgb)
                pair.update(start_rgb=str(paired_input['image'].relative_to(args.output)), start_pixels=pixels,
                            approached_item=None, lifted_items=[])
                to0 = grip_xy - (start_xy + np.array([F.JOINT1_X, 0.]))
                approach = dict(start=list(P.START), start_pixel=pixels[target], start_reach_m=float(np.linalg.norm(to0)),
                                start_bearing_deg=math.degrees(math.atan2(to0[1], to0[0])))
            else:
                dock_error['attempts'] = len(errors) + 1
            if args.approach and anchor is not None and not args.paired_targets:
                # Learned approach: start behind the docking pose (as navigation would leave the robot), arm in the
                # drive-in pose. The teacher (or the student) drives the base the rest of the way.
                h0 = yaw_of(base_q)
                u0, n0 = np.array([math.cos(h0), math.sin(h0)]), np.array([-math.sin(h0), math.cos(h0)])
                sl, sh = args.approach_noise_lying if pose == 'lying' and args.approach_noise_lying else args.approach_noise
                max_dh = args.approach_max_deg if args.approach_max_deg is not None else 2.5*sh
                back_range = args.approach_lying if pose == 'lying' and args.approach_lying else args.approach
                grip_point = np.array([*grasp_point(actual, plan, *settled[target])[0], plan['grip'][1]])
                turn_axis = None
                if args.axis_drive and pose == 'lying':
                    turn_axis = np.array(grasp_point(actual, plan, *settled[target])[1][:2], float)
                    turn_axis /= np.linalg.norm(turn_axis)
                start_turn = None
                partner = scene_pair['partner'] if in_pair and target == scene_pair['anchor'] else None
                partner_point = partner_line = None
                if partner:
                    p_rec, p_plan, partner_point = settled_grasp(partner, settled[partner], records[partner])
                    if p_rec['pose'] == 'lying' and args.axis_drive:
                        yaw_p = math.radians(p_rec['yaw_deg'])
                        partner_line = (partner_point[:2], np.array([math.cos(yaw_p), math.sin(yaw_p)]), p_plan['grip'][0])

                def partner_reachable(xy_, h_):
                    """The partner can be driven to from this start too: a lying partner (axis drive) from behind its
                    docking pose, at most 15 cm off its axis line and 45 deg off its heading (sim/test_approach_v10)."""
                    if partner_line is None:
                        to_ = partner_point[:2] - A10.joint1(xy_, h_)
                        return float(np.linalg.norm(to_)) > p_plan['grip'][0] + .05
                    g_, ax_, r_ = partner_line
                    th_ = A10.goal_heading(h_, ax_)
                    u_ = np.array([math.cos(th_), math.sin(th_)])
                    d_ = np.asarray(xy_) - (g_ - (r_ + F.JOINT1_X)*u_)
                    return -float(d_ @ u_) >= .08 and abs(float(d_ @ np.array([-u_[1], u_[0]]))) <= .15 \
                        and abs(A10.wrap(th_ - h_)) <= math.radians(45)

                def view(xy_, h_):
                    """Robot to (xy_, h_) in the drive-in pose: target and partner pixels (40 px inside or None)."""
                    place_robot(xy_, h_, F.LOOK)
                    projection = camera_to_world()
                    return (pixel_in(grip_point, projection),
                            pixel_in(partner_point, projection) if partner_point is not None else None)

                pixel, fallback, shared_used = None, None, False
                if in_pair and target == scene_pair['partner'] and 'start' in shared:
                    start_turn = None             # the anchor's start: not checked against --max-start-turn
                    # Partner trial: the anchor trial's start (same scene, same image), if the partner is in view.
                    xy_s, h_s = shared['start']
                    if clear_of_obstacles(xy_s, h_s, others) > 0:
                        px, _ = view(xy_s, h_s)
                        if px is not None:
                            d = xy_s - base_p[:2]
                            pixel, start_xy, shared_used = px, xy_s, True
                            back, dl, dh = -float(d @ u0), float(d @ n0), A10.wrap(h_s - h0)
                # Navigation would leave the item in view: keep only starts where the grasp point is in the image
                # (otherwise the student cannot know which way to turn). Anchor of a pair: the partner too, 40 px
                # apart from the target in the image.
                for _ in range(0 if pixel is not None else 40 if args.strict_start else 20):
                    back_ = float(trial_rng.uniform(*back_range))
                    dl_ = float(np.clip(trial_rng.normal(0, sl), -2.5*sl, 2.5*sl))
                    dh_deg = float(trial_rng.normal(0, sh))
                    if args.max_start_turn and abs(dh_deg) > max_dh:
                        continue                     # v12: truncated, not clipped (no pile-up at the limit)
                    dh_ = math.radians(float(np.clip(dh_deg, -max_dh, max_dh)))
                    if args.start_heading_range:
                        dh_ = math.radians(float(trial_rng.uniform(*args.start_heading_range))*float(trial_rng.choice([-1., 1.])))
                    xy_ = base_p[:2] - back_*u0 + dl_*n0
                    if clear_of_obstacles(xy_, h0 + dh_, others) <= 0:
                        continue
                    if args.max_start_turn:
                        turn_ = A10.predicted_turn(xy_, h0 + dh_, grip_point[:2], plan['grip'][0], turn_axis, 1/FRAME_RATE)
                        if abs(turn_) > math.radians(args.max_start_turn):
                            continue
                        start_turn = math.degrees(turn_)
                    px, ppx = view(xy_, h0 + dh_)
                    if px is None:
                        continue
                    if partner is None or (ppx is not None and math.dist(px, ppx) >= 40 and partner_reachable(xy_, h0 + dh_)):
                        pixel, start_xy, back, dl, dh = px, xy_, back_, dl_, dh_
                        break
                    if fallback is None:
                        fallback = (px, xy_, back_, dl_, dh_, start_turn)
                if pixel is None and fallback is not None:
                    pixel, start_xy, back, dl, dh, start_turn = fallback        # no start sees both: a one-item demo
                    partner = None
                    place_robot(start_xy, h0 + dh, F.LOOK)
                if pixel is None:
                    if args.strict_start:
                        result.update(success=False, reason='no start with the item in view')
                        summary.append(result)
                        print('TEACHER', name, 'SKIP', result['reason'], flush=True)
                        continue
                    back, dl, dh, start_xy = 0., 0., 0., base_p[:2]
                    place_robot(start_xy, h0, F.LOOK)
                if partner is not None:
                    shared['start'] = (np.array(start_xy, float), h0 + dh)
                initial = {n: pose_of(prim) for n, prim in items.items()}
                grip_xy, axis = grasp_point(actual, plan, *initial[target])
                to0 = grip_xy - (start_xy + F.JOINT1_X*np.array([math.cos(h0 + dh), math.sin(h0 + dh)]))
                approach = dict(start=[*map(float, start_xy), h0 + dh], back_m=back, lateral_m=dl, heading_deg=math.degrees(dh),
                                predicted_turn_deg=start_turn,
                                start_pixel=pixel, start_reach_m=float(np.linalg.norm(to0)),
                                start_bearing_deg=math.degrees((math.atan2(to0[1], to0[0]) - h0 - dh + math.pi) % math.tau - math.pi))
                if in_pair:
                    approach['scene_pair'] = dict(scene_pair, role='anchor' if target == scene_pair['anchor'] else 'partner',
                                                  shared_start=shared_used or partner is not None)
                if args.absent and np.random.default_rng([seed, ITEM_ORDER.index(target), 555]).random() < args.absent:
                    # "Target absent" demo from this start: name an item kind with no part in view; the robot stays.
                    projection = camera_to_world()
                    seen = [n for n in items if item_in_view(n, initial[n], projection)]
                    missing = [n for n in ITEM_ORDER if n not in seen]
                    if missing:
                        r_ = np.random.default_rng([seed, ITEM_ORDER.index(target), 556])
                        absent = dict(named_item=missing[int(r_.integers(len(missing)))], visible_items=seen)
            drives = approach is not None
            if drives:
                g_, l_ = args.base_actuation
                act_gain = scene_rng.uniform(1 - g_, 1 + g_, 2) if g_ else np.ones(2)
                act_delay = int(round(scene_rng.uniform(0, l_)*FRAME_RATE)) if l_ else 0
                act_queue = [np.zeros(2)]*act_delay
                tol_r, tol_b = (.004, math.radians(2.)) if not args.stop_tolerance else (
                    float(trial_rng.uniform(.004, args.stop_tolerance[0])), math.radians(float(trial_rng.uniform(2., args.stop_tolerance[1]))))
                approach.update(actuation_gain=act_gain.tolist(), actuation_delay_s=act_delay/FRAME_RATE,
                                stop_tolerance=[tol_r, math.degrees(tol_b)])
                carpet = A10.CarpetBase(scene_rng, 1/FRAME_RATE, gain=g_, delay=l_) if args.carpet_base else None
                if carpet is not None:
                    approach.update(carpet.info())

                def actuate(twist, boost=True, limit=None):
                    """Twist the base really executes: delayed, scaled (per-trial actuation error); with --carpet-base
                    through real_arm.BaseDeadband (not run with boost False) and the carpet base (breakaway speed, lag).
                    limit: the fence after the deadband (v12 student tests)."""
                    if carpet is not None:
                        return carpet.step(twist, boost, limit)
                    twist = np.asarray(limit(twist) if limit is not None else twist, float)
                    act_queue.append(twist)
                    return act_queue.pop(0)*act_gain
            align = None
            if args.align_noise and anchor is not None:
                # Start off the docking pose, as Nav2 would leave the robot; the recorded trial begins with the
                # teacher's base alignment. Noise is drawn in the docked base frame and kept collision-free.
                h0 = yaw_of(base_q)
                u0, n0 = np.array([math.cos(h0), math.sin(h0)]), np.array([-math.sin(h0), math.cos(h0)])
                sr, sl, sh = args.align_noise
                for _ in range(20):
                    dr, dl = np.clip(rng.normal(0, sr), -2.5*sr, 2.5*sr), np.clip(rng.normal(0, sl), -2.5*sl, 2.5*sl)
                    dh = math.radians(float(np.clip(rng.normal(0, sh), -2.5*sh, 2.5*sh)))
                    start_xy = base_p[:2] + dr*u0 + dl*n0
                    if clear_of_obstacles(start_xy, h0 + dh, others) > 0:
                        break
                place_robot(start_xy, h0 + dh, ready)
                initial = {n: pose_of(prim) for n, prim in items.items()}
                grip_xy, axis = grasp_point(actual, plan, *initial[target])
                to = grip_xy - start_xy
                turn = (math.atan2(to[1], to[0]) - (h0 + dh) + math.pi) % math.tau - math.pi
                drive = float(np.linalg.norm(to)) - (plan['grip'][0] + F.JOINT1_X)
                align = dict(start=[*start_xy.tolist(), h0 + dh], offset_m=[float(dr), float(dl)],
                             offset_deg=math.degrees(dh), turn_deg=math.degrees(turn), drive_m=drive)
            # How well the jaw line is aligned across the item (lying: arm along the item axis).
            misalign = (math.degrees(math.acos(min(1., abs(u @ np.array(axis[:2])/max(1e-9, np.linalg.norm(axis[:2]))))))
                        if pose == 'lying' else 0.)
            trial = args.output/'tmp'/name
            trial.mkdir(parents=True)
            if args.paired_targets:
                instruction = f'{ITEM_KO[target]}을 집어 들어 올려'
            else:
                template = templates[int(trial_rng.integers(len(templates)))] if args.randomize else templates[0]
                said = pose if args.say_pose == 'true' else {'upright': 'lying', 'lying': 'upright'}[pose]
                instruction = template.format(pose=POSE_KO[said], item=ITEM_KO[target], where=where[said])
                if args.paraphrase:
                    sys.path.insert(0, str(ROOT/'learning'))
                    from instructions_v9 import paraphrase_v9
                    instruction = paraphrase_v9(target, pose, np.random.default_rng([seed, ITEM_ORDER.index(target), 97]), domain)
                if args.instructions == 'v10':
                    sys.path.insert(0, str(ROOT/'learning'))
                    from instructions_v10 import paraphrase_v10
                    r97 = np.random.default_rng([seed, ITEM_ORDER.index(target), 97])
                    if absent is None:
                        instruction = paraphrase_v10(target, pose, r97, domain)
                    else:   # the named item is not in view: its pose word, if any, is a guess
                        instruction = paraphrase_v10(absent['named_item'], ['upright', 'lying'][int(r97.integers(2))], r97, domain)
            frames = (trial/'frames.jsonl').open('w')
            state = dict(frame=0, phase='ready', command=np.array([*(F.LOOK if drives else ready), F.GRIP_OPEN]), count=0,
                         floor=9., moved=0., carried=[], cam_gap=9., pushed=0., tilted=0.)
            ref = initial[target][0]
            lifted_items = set()
            # Per recorded frame, the image pixel of every item's grasp point (target-position auxiliary loss in
            # train_v10; None when behind the camera). Grasp height kept relative to the item origin.
            item_refs = {}
            for n in items:
                rec_n, plan_n, point_n = (actual, plan, [0., 0., plan['grip'][1]]) if n == target else \
                    settled_grasp(n, initial[n], records[n])
                item_refs[n] = (rec_n, plan_n, float(point_n[2] - initial[n][0][2]))
            pixel_items = item_refs if student is None else {}
            # --fast-render: render the two frames before each recorded image (record_frame keeps every step_frames-th).
            sim_clock['render_next'] = lambda: (state['frame'] + 1) % step_frames in (0, step_frames - 1)

            def record_frame():
                state['frame'] += 1
                tip = tips()
                state['floor'] = min(state['floor'], float(tip[:, 2].min()))
                pos = {n: pose_of(prim)[0] for n, prim in items.items()}
                state['moved'] = max(state['moved'], *(np.linalg.norm(pos[n][:2]-initial[n][0][:2]) for n in items if n != target))
                if pose == 'upright' and height is None:
                    # Wrist D435 collider to the target item (intact outline), and how far the item was shoved or
                    # tipped before the gripper started closing (2026-12-07: the PET cap hit the real camera).
                    lp, lq = pose_of(link5)
                    ip, iq = pose_of(items[target])
                    cam = lp + CAM_POINTS @ quat_matrix(lq).T
                    local = (cam - ip) @ quat_matrix(iq)
                    if target == 'paper_pack':
                        g = UC.gap_box(local[:, 0], local[:, 1], local[:, 2], UC.CARTON)
                    else:
                        g = UC.gap_round(local[:, 0], local[:, 1], local[:, 2], UC.PET if target == 'pet_bottle' else UC.CAN)
                    state['cam_gap'] = min(state['cam_gap'], float(np.nanmin(g)))
                    if state['phase'] not in ('close', 'lift', 'return', 'hold'):
                        state['pushed'] = max(state['pushed'], float(np.linalg.norm(pos[target][:2] - settled[target][0][:2])))
                        up = quat_matrix(iq)[:, 2]
                        state['tilted'] = max(state['tilted'], math.degrees(math.acos(min(1., abs(float(up[2]))))))
                for n, p in pos.items():
                    if n not in lifted_items and p[2] - initial[n][0][2] > .08:
                        rec_n, plan_n = (records[n], plans[n]) if args.paired_targets else item_refs[n][:2]
                        point = grasp_point(rec_n, plan_n, p, pose_of(items[n])[1])[0]
                        if np.linalg.norm(point - tip.mean(axis=0)[:2]) < .06:
                            lifted_items.add(n)
                if state['phase'] in ('return', 'hold'):
                    centre = tip.mean(axis=0)
                    state['carried'].append((float(pos[target][2]-ref[2]),
                                             float(np.linalg.norm(grasp_point(record, plan, pos[target], pose_of(items[target])[1])[0] - centre[:2]))))
                if shake['amp'] is not None:
                    lin_s, ang_s = body.get_velocities()
                    speed = min(1.5, float(np.hypot(*lin_s.numpy()[0][:2]))/.05 + abs(float(ang_s.numpy()[0][2]))/.3)
                    rho = math.exp(-1/(FRAME_RATE*.08))
                    shake['x'] = rho*shake['x'] + math.sqrt(1 - rho*rho)*shake_rng.standard_normal((2, 3))
                    for row, group in ((0, cameras), (1, pi_cams)):
                        a = shake['amp'][row]*speed*shake['x'][row]
                        jolt = Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(1, 0, 0), a[0]) * Gf.Rotation(Gf.Vec3d(0, 1, 0), a[1])
                                                       * Gf.Rotation(Gf.Vec3d(0, 0, 1), a[2]))
                        for cam in group:
                            UsdGeom.Xformable(cam).GetOrderedXformOps()[0].Set(jolt * camera_mount[cam.GetPath()])
                if state['frame'] % step_frames:
                    return
                q = arm_state()
                lin, ang = body.get_velocities()
                bq = pose_of(body)[1]
                v = gf_rotation(bq).GetInverse().TransformDir(Gf.Vec3d(*map(float, lin.numpy()[0])))
                rgb = np.asarray(sensors['sensor_color'].get_data())
                if rgb.shape[:2] != (IMG[1], IMG[0]):
                    return
                image = f'{state["count"]:07d}.jpg'
                # motion blur of a turning base: yaw rate x ~15 ms exposure x fx (~600 px), sideways in the image
                Image.fromarray(look_wrist(rgb, (float(ang.numpy()[0][2])*.015*600., 0.))).save(trial/image, quality=90)
                extra = {}
                if args.v11_sensors:
                    extra = save_v11_streams(trial/image)
                    if extra is None:
                        return
                row = dict(time=now(), image=image, phase=state['phase'],
                           state=[*(state['twist'] if 'twist' in state else (float(v[0]), float(ang.numpy()[0][2]))),
                                  *map(float, q[:5])],
                           action=[*state.get('twist_cmd', state.get('twist', (0., 0.))), *map(float, state['command'])])
                if state.get('raw') is not None:
                    row['predicted'] = list(map(float, state['raw']))
                if pixel_items:
                    projection = camera_to_world()
                    row['item_pixels'] = {}
                    for n, (rec_n, plan_n, dz) in pixel_items.items():
                        p_, q_ = pose_of(items[n])
                        row['item_pixels'][n] = pixel_in([*grasp_point(rec_n, plan_n, p_, q_)[0], p_[2] + dz], projection, None)
                row.update({k: str(Path(v).name) for k, v in extra.items()})
                if args.seg_labels:
                    seg_row = save_seg(trial/image, domain.get('condition', {}), lifted_items)
                    if seg_row is not None:
                        row['seg'] = seg_row
                    if 'seg_pi' in sensors and 'pi' in extra:
                        seg_row = save_seg(Path(extra['pi']), domain.get('condition', {}), lifted_items, 'seg_pi', PI_SIZE)
                        if seg_row is not None:
                            row['seg_pi'] = seg_row
                if not args.no_depth and not args.v11_sensors:
                    depth = np.asarray(sensors['sensor_depth'].get_data())
                    if depth.shape[:2] == (480, 640):
                        mm = np.where(np.isfinite(depth) & (depth > 0) & (depth < 65.535), depth*1000, 0).astype('<u2')
                        row['depth'] = image.replace('.jpg', '_depth.png')
                        Image.fromarray(mm).save(trial/row['depth'])
                frames.write(json.dumps(row)+'\n')
                state['count'] += 1

            previous = np.array([*(F.LOOK if drives else ready), F.GRIP_OPEN])
            start_base = pose_of(body)[0].copy()
            if absent is not None and student is None:
                # Target absent: stay in the drive-in pose with the gripper open (base twist 0) for 2.5 s.
                state['phase'] = 'absent'
                state['twist'] = state['twist_cmd'] = (0., 0.)
                for _ in range(round(2.5*FRAME_RATE)):
                    advance(1/FRAME_RATE, None)
                    record_frame()
                targets = []
            if approach is not None and student is None and absent is None:
                # Closed-loop drive-in: turn towards the grasp point (bearing from joint1), drive to the grasp reach.
                # Acceleration-limited like a real diff-drive base; with --base-dart the executed twist carries an
                # OU offset while the recorded action is the clean command for the state the base is really in.
                state['phase'] = 'drive'
                xy, h = np.array(approach['start'][:2]), approach['start'][2]
                cmd, noise, still, dt, stopping = np.zeros(2), np.zeros(2), 0, 1/FRAME_RATE, False
                sigma, accel = np.array(args.base_dart), np.array([.25, 2.])*dt
                reach = plan['grip'][0]

                def reachable(margin=.03):
                    """Every grasp waypoint fits the joint limits (with a margin) from where the base is now."""
                    bp_, bq_ = pose_of(body); br_ = gf_rotation(bq_)
                    to_ = grip_xy - (bp_[:2] + F.JOINT1_X*np.array(br_.TransformDir(Gf.Vec3d(1, 0, 0)))[:2])
                    try:
                        return all(F.within_limits(joints_for(w, grip_xy, to_/np.linalg.norm(to_), bp_, br_), margin)
                                   for _, w, _, _ in waypoints)
                    except ValueError:
                        return False

                # --axis-drive: lying items along their axis line (sim/approach_v10.py), upright as before.
                drive_axis = None
                if args.axis_drive and pose == 'lying':
                    drive_axis = np.array(axis[:2], float); drive_axis /= np.linalg.norm(drive_axis)
                # v10 upright items: stop inside the reach window where every grasp waypoint fits the joint limits
                # (reach_window; can -4..+18 mm, PET 0..+20, carton -8..+12). Stopping at the bare grasp reach left the
                # upright PET pre-grasp pose outside the joint3 limit after the carpet base rolled on, and +18 mm
                # put the carton ready pose outside the joint4 limit (v10 smoke, 2026-12-07).
                reach_d, tol_d = reach, tol_r
                if args.axis_drive and drive_axis is None:
                    lo, hi = reach_window(plan)
                    reach_d = reach + (lo + hi)/2 + .002          # the carpet base rolls ~2 mm on after the stop
                    tol_d = max(.002, min(tol_r, (hi - lo)/2 - .003))
                # v12 --short-stop-dart: the executed drive stops short for a moment, the recorded command keeps
                # driving in (at least V_FLOOR), then the base goes on; the arm only comes down after the drive.
                short, exe = None, np.zeros(2)
                if args.short_stop_dart and drive_axis is None:
                    r_ss = np.random.default_rng([seed, ITEM_ORDER.index(target), 888])
                    if r_ss.random() < args.short_stop_dart[0]:
                        short = dict(at_m=float(r_ss.uniform(*args.short_stop_dart[1:])), pause_s=float(r_ss.uniform(.6, 1.5)),
                                     stage='drive', paused_frames=0)
                V_FLOOR = .012
                for i in range((int((16 if args.axis_drive else 12)*FRAME_RATE)) + (round(3*FRAME_RATE) if short else 0)):
                    err, bearing, mis = A10.errors(xy, h, grip_xy, reach_d, drive_axis)
                    goal = A10.drive_goal(xy, h, grip_xy, reach_d, drive_axis)
                    # Close enough (per-trial tolerance): brake and stay; the arm makes up the rest.
                    if not stopping and abs(err) < tol_d and abs(bearing) < tol_b and (mis is None or mis < math.radians(5)):
                        stopping = reachable()
                    if short is not None and short['stage'] == 'drive' and not stopping and tol_d < err < short['at_m']:
                        short.update(stage='pause', stopped_err_m=float(err))
                    if short is not None and short['stage'] != 'drive' and not stopping and goal[0] > 0:
                        goal[0] = max(goal[0], V_FLOOR)
                    if stopping:
                        goal[:] = 0.
                    cmd = cmd + np.clip(goal - cmd, -accel, accel)
                    noise += -noise*dt/.5 + sigma*min(1., abs(err)/.04)*math.sqrt(2*dt/.5)*trial_rng.standard_normal(2)
                    if stopping and args.carpet_base:
                        # Stopped: no DART offset. Through BaseDeadband a leftover offset of a few mm/s became
                        # min-speed pushes, the base never stood still and crept 15 mm back (v10 smoke seed 606).
                        noise[:] = 0.
                    if short is not None and short['stage'] == 'pause':
                        noise[:] = 0.
                        exe = exe + np.clip(-exe, -accel, accel)
                        short['paused_frames'] += 1
                        if short['paused_frames'] >= short['pause_s']*FRAME_RATE:
                            short['stage'] = 'resume'
                    else:
                        exe = exe + np.clip(cmd - exe, -accel, accel)
                    executed = np.clip(actuate(exe + noise), [-.08, -.5], [.08, .5])
                    state['twist_cmd'], state['twist'] = tuple(map(float, cmd)), tuple(map(float, executed))
                    h += executed[1]*dt
                    xy = xy + executed[0]*dt*np.array([math.cos(h), math.sin(h)])
                    set_base(xy, h)
                    advance(dt, None)
                    record_frame()
                    still = still + 1 if stopping and np.abs(cmd).max() < 1e-3 and np.abs(executed).max() < 1e-3 else 0
                    if still >= .3*FRAME_RATE:
                        break
                state['twist'] = state['twist_cmd'] = (0., 0.)
                base_p, base_q = pose_of(body); base_r = gf_rotation(base_q)
                to_grip = grip_xy - (base_p[:2] + F.JOINT1_X*np.array(base_r.TransformDir(Gf.Vec3d(1, 0, 0)))[:2])
                u = to_grip/np.linalg.norm(to_grip)
                approach.update(seconds=(i+1)*dt, reach_error_m=float(np.linalg.norm(to_grip)) - reach,
                                bearing_deg=math.degrees(bearing), converged=still >= .3*FRAME_RATE,
                                turn_deg=math.degrees(A10.wrap(h - approach['start'][2])))
                if short is not None:
                    approach['short_stop'] = {k: v for k, v in short.items() if k != 'paused_frames'}
                try:
                    targets = [(n, joints_for(w, grip_xy, u, base_p, base_r), s_, g) for n, w, s_, g in waypoints]
                except ValueError as error:
                    targets = []
                    approach['error'] = str(error)
                misalign = (math.degrees(math.acos(min(1., abs(u @ np.array(axis[:2])/max(1e-9, np.linalg.norm(axis[:2]))))))
                            if pose == 'lying' else 0.)
            if align is not None and student is None:
                # Diff-drive alignment: turn in place to face the grasp point, then drive to arm reach.
                xy, h = np.array(align['start'][:2]), align['start'][2]
                for phase, amount, rate in (('align_turn', math.radians(align['turn_deg']), .35),
                                            ('align_drive', align['drive_m'], .05)):
                    state['phase'] = phase
                    count = max(1, round(max(.6, abs(amount)/rate)*FRAME_RATE))
                    done = 0.
                    for i in range(count):
                        u_ = (i+1)/count
                        now_ = amount*u_*u_*(3-2*u_)
                        step_ = now_ - done; done = now_
                        if phase == 'align_turn':
                            h += step_; state['twist'] = (0., step_*FRAME_RATE)
                        else:
                            xy = xy + step_*np.array([math.cos(h), math.sin(h)]); state['twist'] = (step_*FRAME_RATE, 0.)
                        set_base(xy, h)
                        advance(1/FRAME_RATE, None)
                        record_frame()
                state['twist'] = (0., 0.)
                base_p, base_q = pose_of(body); base_r = gf_rotation(base_q)
                to_grip = grip_xy - (base_p[:2] + F.JOINT1_X*np.array(base_r.TransformDir(Gf.Vec3d(1, 0, 0)))[:2])
                u = to_grip/np.linalg.norm(to_grip)
                try:
                    targets = [(n, joints_for(w, grip_xy, u, base_p, base_r), s_, g) for n, w, s_, g in waypoints]
                except ValueError as error:
                    targets = []
                    align['error'] = str(error)
                misalign = (math.degrees(math.acos(min(1., abs(u @ np.array(axis[:2])/max(1e-9, np.linalg.norm(axis[:2]))))))
                            if pose == 'lying' else 0.)
            if student is not None:
                # Student test: 10 Hz decisions from the wrist RGB, the instruction and the joint state. Joint
                # targets are rate-limited around the measured joints, the gripper around its last command.
                planned_seconds = sum(t[2] for t in (waypoints if args.paired_targets else targets))
                steps = round((planned_seconds + args.extra_time + (4. if align is not None else 8. if drives else 0.)) * args.hz)
                limit = np.array([.6, .6, .6, .6, .04]) / args.hz
                observation = args.output/'observation.jpg'
                state['phase'] = 'student'
                chunks = []          # (decision step, predicted commands for the next steps)
                modes_seen, none_run, stopped_none = [], 0, None
                if align is not None or drives:
                    state['twist'] = (0., 0.)   # parked until the student commands the base
                base_cmd, base_accel = np.zeros(2), np.array([.25, 2.])/FRAME_RATE
                base_code, boost, fence_limit = None, True, None
                if drives and (args.fence or args.student_base_code):
                    def base_pose3():
                        bp_, bq_ = pose_of(body)
                        return (float(bp_[0]), float(bp_[1]), yaw_of(bq_))
                    base_code = A10.StudentBaseCode(
                        F.LOOK[1], F.GRIP_OPEN,
                        max_forward=approach.get('back_m', 0.) + args.fence[0] if args.fence else math.inf,
                        max_turn=math.radians(args.fence[1]) if args.fence else math.inf,
                        min_turn=.03 if args.student_base_code else 0.)
                    base_code.start(base_pose3())
                    fence_limit = base_code.limit_at(base_pose3)
                for step in range(steps):
                    if step >= steps - round(args.hz):
                        state['phase'] = 'hold'          # the last second is scored like the teacher's hold
                    if drives and args.move_item and step == round(1.5*args.hz):
                        # Cheat check: slide the item sideways (away from the other items) while the student drives.
                        tp, tq = pose_of(items[target]); hb = yaw_of(pose_of(body)[1])
                        side = np.array([-math.sin(hb), math.cos(hb)])
                        first = float(trial_rng.choice([-1., 1.]))
                        for sign in (first, -first):
                            new = tp.copy(); new[:2] += sign*args.move_item*side
                            if all(np.linalg.norm(new[:2] - pose_of(items[n])[0][:2]) > .10 for n in items if n != target):
                                break
                        items[target].set_world_poses([new], [tq]); items[target].set_velocities([[0.]*3], [[0.]*3])
                        approach['moved_item_m'] = sign*args.move_item
                    if drives and 'student_arrival' not in approach:
                        qa = body.get_dof_positions(dof_indices=arm).numpy()[0][:4].astype(float)
                        if np.abs(qa[1:4] - np.array(F.LOOK[1:4])).max() > .05:
                            # The arm leaves the drive-in pose: where the student stopped the base.
                            gx = grasp_point(actual, plan, *pose_of(items[target]))[0]
                            bp, bq = pose_of(body); hb = yaw_of(bq)
                            to = gx - (bp[:2] + F.JOINT1_X*np.array([math.cos(hb), math.sin(hb)]))
                            approach['student_arrival'] = dict(
                                time_s=step/args.hz, reach_error_m=float(np.linalg.norm(to)) - plan['grip'][0],
                                bearing_deg=math.degrees((math.atan2(to[1], to[0]) - hb + math.pi) % math.tau - math.pi))
                            if args.paired_targets:
                                grip_points = {n: grasp_point(records[n], plans[n], *pose_of(items[n]))[0] for n in items}
                                pair['approached_item'], pair['approach_errors_m'] = P.approach_choice(bp[:2], hb, grip_points, plans)
                    rgb = np.asarray(sensors['sensor_color'].get_data())
                    Image.fromarray(look_wrist(rgb)).save(observation, quality=95)
                    extra_obs = {k: str(v) for k, v in (save_v11_streams(observation) or {}).items()} if args.v11_sensors else {}
                    q = arm_state()
                    lin, ang = body.get_velocities()
                    v = gf_rotation(pose_of(body)[1]).GetInverse().TransformDir(Gf.Vec3d(*map(float, lin.numpy()[0])))
                    policy_image = observation
                    policy_state = [*(state['twist'] if align is not None or drives else (float(v[0]), float(ang.numpy()[0][2]))),
                                    *q.tolist()]
                    if args.paired_targets and step == 0:
                        policy_image, policy_state = paired_input['image'], paired_input['state']
                    student.stdin.write(json.dumps(dict(rgb=str(policy_image), instruction=instruction, state=policy_state,
                                                        time=step/args.hz, **extra_obs))+'\n')
                    student.stdin.flush()
                    reply = json.loads(student.stdout.readline())
                    student_mode = None
                    if isinstance(reply, dict):            # v10 worker: {"chunk": [...], "mode": {...}}
                        reply, student_mode = reply['chunk'], reply.get('mode')
                    chunk = np.array(reply, float)
                    if student_mode is not None:
                        modes_seen.append(student_mode)
                        none_run = none_run + 1 if student_mode.get('item') == 'none' else 0
                        qa = body.get_dof_positions(dof_indices=arm).numpy()[0][:4].astype(float)
                        if args.none_stop and none_run >= args.none_stop and np.abs(qa[1:4] - np.array(F.LOOK[1:4])).max() < .12:
                            stopped_none = dict(time_s=step/args.hz, p_none=student_mode.get('p_none'))
                            state['twist'] = (0., 0.)
                            if drives:      # brake: the base runs on its lag for a moment, as the real one
                                for _ in range(round(.6*FRAME_RATE)):
                                    base_cmd = base_cmd + np.clip(-base_cmd, -base_accel, base_accel)
                                    ex = np.clip(actuate(base_cmd), [-.08, -.5], [.08, .5])
                                    bp, bq = pose_of(body); hh = yaw_of(bq) + ex[1]/FRAME_RATE
                                    set_base(bp[:2] + ex[0]/FRAME_RATE*np.array([math.cos(hh), math.sin(hh)]), hh)
                                    advance(1/FRAME_RATE, None)
                                    record_frame()
                            break
                    chunks.append((step, chunk))
                    # Temporal ensembling (ACT): average every recent chunk's prediction for this step, newer
                    # chunks weighted more (w = exp(-0.1 age)). A one-step policy reduces to its own output.
                    picks, weights = [], []
                    for start, c in chunks[-len(chunk):]:
                        age = step - start
                        if 0 <= age < len(c):
                            picks.append(c[age]); weights.append(np.exp(-.1*age))
                    action = np.average(picks, axis=0, weights=weights)
                    if align is not None or drives:
                        # Student drives the pinned base: integrate its twist (|v| <= 0.08 m/s, |w| <= 0.5 rad/s).
                        twist = (float(np.clip(action[0], -.08, .08)), float(np.clip(action[1], -.5, .5)))
                        if base_code is not None:
                            twist, boost = base_code.decide(action, base_pose3(), 1/args.hz, step/args.hz)
                            boost = boost or not args.student_base_code
                        state['twist'] = twist
                        if args.paired_targets and step == 0:
                            pair['initial_twist'] = list(twist)
                    goal = np.empty(5)
                    goal[:4] = q[:4] + np.clip(action[2:6] - q[:4], -limit[:4], limit[:4])
                    goal[4] = previous[4] + np.clip(action[6] - previous[4], -limit[4], limit[4])
                    goal[4] = np.clip(goal[4], F.GRIP_CLOSE, F.GRIP_OPEN)
                    state['command'], state['raw'], previous = goal, action, goal
                    arm_targets(goal)
                    for j in range(step_frames):
                        sim_clock['force'] = j >= step_frames - 2      # the next decision reads a current image
                        if drives:
                            # Like the teacher drive: acceleration-limited, then the per-trial actuation error.
                            base_cmd = base_cmd + np.clip(np.array(state['twist']) - base_cmd, -base_accel, base_accel)
                            ex = np.clip(actuate(base_cmd, boost, fence_limit), [-.08, -.5], [.08, .5])
                            bp, bq = pose_of(body); hh = yaw_of(bq) + ex[1]/FRAME_RATE
                            set_base(bp[:2] + ex[0]/FRAME_RATE*np.array([math.cos(hh), math.sin(hh)]), hh)
                        elif align is not None:
                            bp, bq = pose_of(body); hh = yaw_of(bq) + state['twist'][1]/FRAME_RATE
                            set_base(bp[:2] + state['twist'][0]/FRAME_RATE*np.array([math.cos(hh), math.sin(hh)]), hh)
                        advance(1/FRAME_RATE, None)
                        record_frame()
                if base_code is not None:
                    approach['base_code'] = base_code.info()
                targets = []
            if args.blind_teacher and args.move_item and targets:
                # The student's --move-item test for the rule-based pipeline: same distance, sideways of the base.
                tp, tq = pose_of(items[target]); hb = yaw_of(pose_of(body)[1])
                side = np.array([-math.sin(hb), math.cos(hb)])
                first = MOVE_SIGNS.get((seed, target)) or float(np.random.default_rng([seed, 31]).choice([-1., 1.]))
                for sign in (first, -first):
                    new = tp.copy(); new[:2] += sign*args.move_item*side
                    if all(np.linalg.norm(new[:2] - pose_of(items[n])[0][:2]) > .10 for n in items if n != target):
                        break
                items[target].set_world_poses([new], [tq]); items[target].set_velocities([[0.]*3], [[0.]*3])
                advance(1/FRAME_RATE, None)
                result['moved_item_m'] = sign*args.move_item
                result['moved_measured_m'] = float((pose_of(items[target])[0][:2] - tp[:2]) @ side)
            dart = np.zeros(4)
            dart_scale = {'ready': 1., 'pre': 1., 'approach': args.dart_approach}
            dart_sigma = np.full(4, args.dart_noise)
            if args.dart_joint1 is not None:
                dart_sigma[0] = args.dart_joint1
            limit_can_dart = pose == 'upright' and ((args.limit_upright_can_dart and target == 'can_slim') or args.limit_upright_dart)
            can_top = ITEM_LENGTH[target] if height is None else height
            grip_width = plan['width']
            if target == 'paper_pack' and pose == 'upright':
                # Width of the carton across the jaws for the direction the arm really comes from (37 mm faces
                # square to the approach at phi = 0, the 50 mm faces at 90 deg).
                phi = math.atan2(u[1], u[0]) - math.radians(actual['yaw_deg'])
                grip_width = .037*abs(math.cos(phi)) + .050*abs(math.sin(phi))
            dart_peak = 0.
            for phase, q, seconds, grip in targets:
                state['phase'] = phase
                goal = np.array([*q, grip])
                count = max(1, round(seconds*FRAME_RATE))
                for i in range(count):
                    s = (i+1)/count
                    s = s*s*(3-2*s)
                    state['command'] = previous + (goal-previous)*s      # recorded action: the clean command
                    c = state['command'].copy()
                    if dart_sigma.any():
                        dt, tau = 1/FRAME_RATE, .4
                        sigma = dart_sigma*dart_scale.get(phase, 0.)
                        dart += -dart*dt/tau + sigma*math.sqrt(2*dt/tau)*trial_rng.standard_normal(4)
                        if not sigma.any():
                            dart *= math.exp(-dt/.15)                    # fade out quickly before the grasp
                        applied = dart
                        if limit_can_dart and phase in ('pre', 'approach', 'close'):
                            applied = dart.copy()
                            applied[0] = F.limit_can_descent_offset(c[:4], dart[0], can_top, grip_width)
                        c[:4] = np.clip(c[:4] + applied, F.LIMITS[:, 0], F.LIMITS[:, 1])
                        dart_peak = max(dart_peak, float(np.abs(applied).max()))
                    arm_targets(c)
                    advance(1/FRAME_RATE, None)
                    record_frame()
                previous = goal
            frames.close()
            sim_clock['render_next'], sim_clock['force'] = None, False
            if absent is not None:
                moved = max(float(np.linalg.norm(pose_of(prim)[0] - initial[n][0])) for n, prim in items.items())
                drift = float(np.linalg.norm(pose_of(body)[0][:2] - start_base[:2]))
                if student is None:
                    success = moved < .005 and drift < .005 and state['count'] > 0
                    reason = '' if success else f'scene moved ({moved*1000:.1f} mm, base {drift*1000:.1f} mm)'
                else:
                    # Student test: it has to say "none" and stay (missed stop otherwise).
                    checks = [(stopped_none is not None, 'missed stop (never said none)'), (drift < .03, f'base moved {drift*1000:.0f} mm'),
                              (not lifted_items, f'lifted {sorted(lifted_items)}'), (moved < .015, f'items moved {moved*1000:.0f} mm')]
                    success = all(ok for ok, _ in checks)
                    reason = '; '.join(msg for ok, msg in checks if not ok)
                result.update(success=success, reason=reason, instruction=instruction, frames=state['count'], approach=approach,
                              absent=absent, settle_m=float(settle), student_stop=stopped_none, base_moved_m=drift,
                              lifted_items=sorted(lifted_items),
                              student_modes={k: sum(1 for m in modes_seen if f"{m.get('item')}/{m.get('pose')}" == k)
                                             for k in {f"{m.get('item')}/{m.get('pose')}" for m in modes_seen}})
                (trial/'episode.json').write_text(json.dumps(dict(
                    schema=SCHEMA, instruction=instruction, state=NAMES, action=NAMES,
                    source='project3_teacher', teacher=result, round_record=record, domain=domain, sensors=SENSORS), ensure_ascii=False, indent=2))
                name_ = name.replace(f'-{target}-', f'-absent_{absent["named_item"]}-in_{target}-')
                folder = args.output/(('passed' if success else 'failed') if student else ('demos' if success else 'failed'))
                folder.mkdir(exist_ok=True)
                trial.rename(folder/name_)
                summary.append(result)
                print('TEACHER', name_, 'OK' if success else 'FAIL', result['reason'],
                      f'absent: "{instruction}" (in view: {", ".join(absent["visible_items"]) or "none"})', flush=True)
                continue
            final = pose_of(items[target])[0]
            carried = state['carried'] or [(0., 9.)]     # nothing carried (e.g. arm plan failed after alignment)
            lift_min = min(c[0] for c in carried)
            gap_max = max(c[1] for c in carried)
            # Carried = still well off the floor and between the fingertips at the end of the hold. (The item may
            # roll a little inside the jaws right after the lift, so the minimum over the carry is only logged.)
            final_lift, final_gap = carried[-1]
            success = bool(final_lift > .08 and final_gap < .06 and state['moved'] < .015 and state['floor'] > .002)
            reason = [] if success else [msg for ok, msg in [
                (final_lift > .08, f'not carried (final lift {final_lift*1000:.0f} mm)'), (final_gap < .06, f'slipped ({final_gap*1000:.0f} mm from tips)'),
                (state['moved'] < .015, f'disturbed another item ({state["moved"]*1000:.0f} mm)'),
                (state['floor'] > .002, f'fingertip hit the floor ({state["floor"]*1000:.1f} mm)')] if not ok]
            result.update(dart_peak_rad=dart_peak if dart_sigma.any() else 0.)
            if student is not None:
                if stopped_none is not None:
                    success = False; reason.append(f'false stop (said none at {stopped_none["time_s"]:.1f} s)')
                if lifted_items - {target}:
                    success = False; reason.append(f'lifted the other item ({", ".join(sorted(lifted_items - {target}))})')
                result.update(student_stop=stopped_none, lifted_items=sorted(lifted_items),
                              student_modes={k: sum(1 for m in modes_seen if f"{m.get('item')}/{m.get('pose')}" == k)
                                             for k in {f"{m.get('item')}/{m.get('pose')}" for m in modes_seen}})
            if limit_can_dart:
                result['limit_upright_can_dart'] = True
            # Where the grasp point was relative to the docked arm: what the student has to correct for.
            to = grip_xy - (base_p[:2] + F.JOINT1_X*np.array(base_r.TransformDir(Gf.Vec3d(1, 0, 0)))[:2])
            fwd_u = np.array(base_r.TransformDir(Gf.Vec3d(1, 0, 0)))[:2]; fwd_u /= np.linalg.norm(fwd_u)
            result.update(grip_bearing_deg=math.degrees(math.atan2(fwd_u[0]*to[1] - fwd_u[1]*to[0], fwd_u @ to)),
                          grip_reach_m=float(np.linalg.norm(to)))
            result.update(success=success, reason='; '.join(reason), instruction=instruction, frames=state['count'], dock_error=dock_error, align=align, approach=approach,
                          heading_deg=math.degrees(heading), dock_clearance_m=clearance, settle_m=float(settle),
                          lying_misalign_deg=misalign, min_lift_m=lift_min, max_tip_gap_m=gap_max,
                          final_lift_m=float(final[2]-ref[2]), other_items_moved_m=state['moved'],
                          min_fingertip_z_m=state['floor'],
                          lying_end=(('cap_far' if float(u @ np.array(axis[:2])) > 0 else 'cap_near') if pose == 'lying' else None),
                          camera_gap_m=None if state['cam_gap'] > 8 else state['cam_gap'],
                          pushed_before_close_m=state['pushed'], tilted_before_close_deg=state['tilted'],
                          base_tilt_deg=math.degrees(-math.asin(
                              max(-1., min(1., base_r.TransformDir(Gf.Vec3d(1, 0, 0))[2])))))
            if args.paired_targets:
                pair.update(scored=True, lifted_items=sorted(lifted_items))
            (trial/'episode.json').write_text(json.dumps(dict(
                schema=SCHEMA, instruction=instruction, state=NAMES, action=NAMES,
                source='project3_teacher', teacher=result, round_record=record, domain=domain, sensors=SENSORS), ensure_ascii=False, indent=2))
            folder = args.output/(('passed' if success else 'failed') if student else ('demos' if success else 'failed'))
            folder.mkdir(exist_ok=True)
            trial.rename(folder/name)
            summary.append(result)
            print('TEACHER', name, 'OK' if success else 'FAIL', result['reason'],
                  f'lift {lift_min*1000:.0f} mm, misalign {misalign:.1f} deg, tilt {result["base_tilt_deg"]:.1f} deg, '
                  f'dock {dock_error["position_m"]*1000:.1f} mm {dock_error["heading_deg"]:.2f} deg x{dock_error["passes"]}', flush=True)
    (args.output/'tmp').rmdir() if (args.output/'tmp').exists() else None
    ok = sum(r['success'] for r in summary)
    if student is not None:
        student.stdin.close(); student.terminate()
    report = dict(mode='student' if args.student else 'teacher', checkpoint=str(args.student) if args.student else None,
                  seeds=seeds, items=args.items, successes=ok, trials=len(summary), results=summary)
    if args.paired_targets:
        report['paired_targets'] = P.summarize(summary)
        print('PAIRED_TARGETS', json.dumps(report['paired_targets']), flush=True)
    report_path = args.output/'results.json'
    pending = report_path.with_suffix('.json.tmp')
    pending.write_text(json.dumps(report, ensure_ascii=False, indent=2))
    pending.replace(report_path)
    print('TEACHER_RESULT', ok, '/', len(summary), flush=True)


try:
    run()
except BaseException:
    import traceback
    traceback.print_exc()
    app.close()
    raise
else:
    app.close()
