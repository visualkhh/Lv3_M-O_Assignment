"""Run the Project 3 student VLA (train_chunk.py checkpoint) on live ROS topics: real robot or Isaac mode:=isaac.

Call it after the base is parked beside the item (Nav2 / docking is not part of the student). The node
  1. moves the arm to the ready pose the demonstrations start from (--execute only),
  2. every 0.1 s feeds the wrist D435 RGB, the instruction, the joint state and the time since start to the
     student, averages the overlapping 1 s chunks (temporal ensembling) and sends a rate-limited joint target,
  3. stops after --duration seconds and holds the last command.
Without --execute it only publishes the prediction on /learning/predicted_action (dry run).

--trace DIR keeps, per decision, the RGB frame, the student's raw chunk, the ensembled command and the command
actually sent (trace.jsonl), which is what the course asks to compare between an upright and a lying round.

  source ~/waffle_mpx/src/tools/lyrical_env.bash
  export PYTHONPATH="$PYTHONPATH:/usr/lib/python3/dist-packages:$HOME/waffle_mpx/.learning-deps" HF_HUB_OFFLINE=1
  ~/IsaacLab-course/.venv/bin/python learning/ros_student.py --policy ~/waffle_mpx/learning_runs/p3-student-v4.pt \
      --trace ~/waffle_mpx/learning_runs/real-001 --execute
  Enter the instruction at the prompt, or pass --instruction for scripted runs.
  (in Isaac add: --ros-args -p use_sim_time:=true)

v11 students (policy.needs = ('depth', 'pi')) also get the wrist aligned depth
(camera/aligned_depth_to_color/image_raw/compressed, switched to PNG for the run as precise_dock.py does, set back at the
end) and the front Pi camera (pi_camera/image_raw/compressed, tools/pi_camera_node.py on the Pi). Depth is matched to the
colour frame by stamp (same camera); a missing or late depth frame is passed as "no depth" (the student was trained with
the whole depth dropped in 15 % of the samples). The Pi frame is taken by arrival time (the Pi clock is not the robot's);
with no Pi frame newer than --pi-max-age the decision is skipped.
"""
import argparse
import io
import json
import math
from pathlib import Path
import sys
import time

import numpy as np
from PIL import Image as PILImage

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent/'sim'), str(Path.home()/'waffle_mpx/src/learning')]
import floor_grasp as F                      # noqa: E402  (ready pose, R6 joint limits)
import real_arm                              # noqa: E402  (ruler calibration, sag compensation)
from actions import JOINTS, NAMES            # noqa: E402

READY = np.array([*F.ik(.295, .215 - F.SHOULDER_Z, .45), F.GRIP_OPEN])   # start pose of every demonstration


SOUND_TOPIC = '/opencr/sound'   # std_msgs/UInt8 -> OpenCR buzzer (turtlebot3_manipulation_hardware with
                                # tools/opencr_sound.patch): 0 descending, 1 ascending, 2 warning, 3 error,
                                # 6 short soft "OK" chirp (tools/opencr_firmware)
SOUND_VLA = 6                   # the VLA takes over the arm (user 2026-12-13)


def dock_instruction(max_age=900., path=None):
    """Read a recent successful dock, restricting lookup to path when supplied."""
    if path is not None:
        docks = [path] if path.is_file() else []
    else:
        docks = sorted(real_arm.RUNS.glob('dock-*/dock.jsonl'), key=lambda p: p.stat().st_mtime)
    for path in reversed(docks):
        records = [json.loads(line) for line in path.read_text().splitlines() if line.strip()]
        docked = [r for r in records if r.get('tag') == 'docked' and r.get('instruction')]
        if not docked:
            continue
        age = time.time() - path.stat().st_mtime
        if age > max_age:
            print(f'마지막 도킹 기록({path.parent.name})이 {age/60:.0f}분 전 것이라 쓰지 않습니다.', flush=True)
            return None
        print(f'도킹 기록 {path.parent.name}의 지시문: {docked[-1]["instruction"]}', flush=True)
        return docked[-1]['instruction']
    print('도킹 기록이 없습니다.', flush=True)
    return None


DEPTH_FORMAT = 'camera.aligned_depth_to_color.image_raw.compressed.format'


def decode_depth(m):
    """Aligned depth message -> (H, W) float32 metres, 0 = none. Compressed: PNG 16UC1 mm (compressed_image_transport
    puts a header before the PNG); raw: 16UC1 mm or 32FC1 m."""
    if hasattr(m, 'format'):
        raw = bytes(m.data)
        k = raw.find(b'\x89PNG')
        if k < 0:
            raise ValueError(f'aligned depth is not PNG ({m.format})')
        d = np.asarray(PILImage.open(io.BytesIO(raw[k:])), np.float32) / 1000.
    elif m.encoding in ('16UC1', 'mono16'):
        d = np.frombuffer(m.data, np.uint16).reshape(m.height, m.step // 2)[:, :m.width].astype(np.float32) / 1000.
    elif m.encoding == '32FC1':
        d = np.frombuffer(m.data, np.float32).reshape(m.height, m.step // 4)[:, :m.width].copy()
    else:
        raise ValueError(f'unsupported depth encoding {m.encoding}')
    return np.nan_to_num(d, nan=0., posinf=0., neginf=0.)


def decode_rgb(m):
    """Colour message (compressed or rgb8/bgr8) -> PIL RGB."""
    if hasattr(m, 'format'):
        return PILImage.open(io.BytesIO(bytes(m.data))).convert('RGB')
    if m.encoding not in ('rgb8', 'bgr8'):
        raise ValueError(f'unsupported RGB encoding {m.encoding}')
    rgb = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width*3].reshape(m.height, m.width, 3)
    return PILImage.fromarray(rgb if m.encoding == 'rgb8' else rgb[:, :, ::-1].copy())


def depth_format(node, camera_node, value, log):
    """Set the aligned depth compressed format (png / jpeg); returns the value before (None if unknown)."""
    import rclpy
    from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
    from rcl_interfaces.srv import GetParameters, SetParameters
    base = camera_node.rstrip('/')
    get = node.create_client(GetParameters, f'{base}/get_parameters')
    before = None
    if get.wait_for_service(timeout_sec=5.):
        f = get.call_async(GetParameters.Request(names=[DEPTH_FORMAT]))
        rclpy.spin_until_future_complete(node, f, timeout_sec=5.)
        if f.result() and f.result().values:
            before = f.result().values[0].string_value
    node.destroy_client(get)
    if before == value:
        return before
    put = node.create_client(SetParameters, f'{base}/set_parameters')
    ok = False
    if put.wait_for_service(timeout_sec=5.):
        f = put.call_async(SetParameters.Request(parameters=[Parameter(name=DEPTH_FORMAT, value=ParameterValue(
            type=ParameterType.PARAMETER_STRING, string_value=value))]))
        rclpy.spin_until_future_complete(node, f, timeout_sec=5.)
        ok = bool(f.result() and f.result().results and f.result().results[0].successful)
    node.destroy_client(put)
    (log.info if ok else log.warning)(f'{DEPTH_FORMAT} = {value}' + ('' if ok else ' failed: depth may stay JPEG (decided without depth)'))
    return before


def chime(kind):
    """Short bell sound without blocking (user 2026-12-06: hear when the VLA takes over): 'start' rises
    (도-미-솔, "또로롱"), 'end' falls. Written once to learning_runs/sounds, played with pw-play / aplay."""
    import subprocess
    import wave
    notes = {'start': (1046.5, 1318.5, 1568.0), 'end': (1568.0, 1318.5, 1046.5)}[kind]
    path = real_arm.RUNS/'sounds'/f'vla-{kind}.wav'
    if not path.exists():
        path.parent.mkdir(parents=True, exist_ok=True)
        rate, out = 44100, []
        for i, f in enumerate(notes):
            t = np.arange(int(rate*(.12 if i < len(notes) - 1 else .45)))/rate
            tone = np.sin(2*np.pi*f*t) + .3*np.sin(4*np.pi*f*t)
            out.append(tone*np.exp(-t*(9 if i < len(notes) - 1 else 5))*np.minimum(1, t/.004))
        pcm = (np.concatenate(out)/1.3*.6*32767).astype(np.int16)
        with wave.open(str(path), 'wb') as w:
            w.setnchannels(1); w.setsampwidth(2); w.setframerate(rate); w.writeframes(pcm.tobytes())
    for player in ('pw-play', 'paplay', 'aplay'):
        try:
            subprocess.Popen([player, str(path)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            return
        except FileNotFoundError:
            continue


def banner(text):
    print(f'\n========== {text} ==========', flush=True)


def stamp_s(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--policy', type=Path, required=True)
    parser.add_argument('--instruction', help='Grasp instruction (prompt in the terminal if omitted)')
    parser.add_argument('--from-dock', nargs='?', const=True, type=Path, metavar='DOCK_JSONL',
                        help='Use the instruction from this successful dock log (newest successful log if no path)')
    parser.add_argument('--execute', action='store_true', help='Send commands (default: dry run)')
    parser.add_argument('--trace', type=Path, help='Folder for trace.jsonl and the RGB frames (must not exist)')
    parser.add_argument('--hz', type=float, default=10., help='Decision rate; the student was trained at 10 Hz')
    parser.add_argument('--segment', type=float, default=.05,
                        help='Seconds each streamed arm/gripper target is given to arrive. Keep it shorter than one decision: '
                             'a target replaced before it ends leaves the controller reference part-way from the drooped measured '
                             'position, and the real joint2 then hangs ~0.11 rad below the command at 0.2 s (0.03 at 0.05 s, '
                             'the same as a single held command)')
    parser.add_argument('--duration', type=float, default=None, help='Seconds of student control (default 12.5; v9 30: on the real carpet v9 took 17 s to start '
                             'down where the simulator took 3-8.5 s, and the 20 s run ended before the close, '
                             'v9-real-1207-095845)')
    parser.add_argument('--ready-time', type=float, default=4., help='Seconds to move to the ready pose (0: skip)')
    parser.add_argument('--ready-tolerance', type=float, default=.08,
                        help='Start the student only once joints 1-4 are this close to the ready pose (rad). The real '
                             'arm settles about 0.04 rad off under its own weight')
    parser.add_argument('--ready-timeout', type=float, default=12.,
                        help='Give up waiting for the ready pose after this many seconds and stop')
    parser.add_argument('--joint-speed', type=float, default=.6, help='Max joint target change, rad/s')
    parser.add_argument('--gripper-speed', type=float, default=.04, help='Max gripper target change, m/s')
    parser.add_argument('--max-linear', type=float, default=.08, help='Base speed limit for students that drive the base, m/s')
    parser.add_argument('--max-angular', type=float, default=.5, help='Base turn rate limit, rad/s')
    parser.add_argument('--base-min-speed', type=float, nargs=2, default=[.012, .03], metavar=('M_S', 'RAD_S'),
                        help='[code] Slowest base speed the real base reliably moves at on the carpet. When a slower '
                             'student command has left the base standing (odom) for 0.4 s, the missing motion is driven '
                             'at this speed in the same direction (real_arm.BaseDeadband; 0 0: off)')
    parser.add_argument('--max-forward', type=float, default=0., metavar='M',
                        help='[code] The base may go at most this far ahead of where the student started, along its '
                             'start heading (real_arm.BaseFence; mission.py: precise_dock stop-short + 10 cm; 0: off). '
                             'Patrol 18:46: v9 crept 49 cm and pushed a lying can along')
    parser.add_argument('--max-turn', type=float, default=0., metavar='DEG',
                        help='[code] ... and turn at most this far either way (0: off; working real grasps < 16 deg)')
    parser.add_argument('--no-descent-stop', type=float, default=0., metavar='S',
                        help='[code] Stop the run when the base has stood at --max-forward this many s and the student '
                             'still keeps the arm up with the gripper open (the mission backs off and docks again; 0: off)')
    parser.add_argument('--compressed', action='store_true',
                        help='Subscribe to camera/color/image_raw/compressed (JPEG). Raw 640x480 frames (900 KB) do not '
                             'get through Wi-Fi; lower the camera jpeg_quality so each frame stays under 64 KB')
    parser.add_argument('--no-time-gating', dest='time_gating', action='store_false',
                        help='Feed the student the wall-clock time since the start (as before) instead of a clock '
                             'that slows down while the arm lags behind its commands')
    parser.add_argument('--lag-free', type=float, default=.08, help='Arm lag (rad) below which the student clock runs at full speed')
    parser.add_argument('--lag-stop', type=float, default=.25, help='Arm lag (rad) at which the student clock runs at --min-rate')
    parser.add_argument('--min-rate', type=float, default=.2, help='Slowest student clock rate while the arm lags')
    parser.add_argument('--max-stretch', type=float, default=2.5,
                        help='Stop after --duration x this much wall-clock time even if the student clock is behind')
    parser.add_argument('--sag-file', type=Path, default=Path.home()/'waffle_mpx/learning_runs/arm-sag.json',
                        help='Sag model from tools/measure_sag.py (default constants if missing)')
    parser.add_argument('--no-sag-comp', dest='sag_comp', action='store_false', help='Send the targets as they are')
    parser.add_argument('--min-tip-z', type=float, default=.012, help='Lowest finger-end height (m) a command may ask for')
    parser.add_argument('--arm-calibration', type=Path, default=None,
                        help='Ruler calibration from tools/calibrate_arm.py (default: newest learning_runs/arm-calibration-*.json). '
                             'Fits the joint2 zero offset that maps real encoder angles to the simulated arm')
    parser.add_argument('--joint2-offset', type=float, default=None,
                        help='Use this joint2 zero offset (rad, real = sim - offset) instead of fitting the calibration file')
    parser.add_argument('--no-arm-calibration', dest='arm_calibration_on', action='store_false',
                        help='Send simulated joint angles unchanged (before 2026-12-04 behaviour)')
    parser.add_argument('--stow-after', type=float, default=3.,
                        help='After carrying to the ready pose, fold the arm to the stow pose in this many seconds '
                             '(item still held; 0: stay at the ready pose)')
    parser.add_argument('--hold-arm-driving', type=float, default=.006, metavar='M_S',
                        help='[code] keep the arm at the start pose while the student drives the base faster than this '
                             '(the teacher never moves the arm while driving). On the real carpet v11 asked joint2 '
                             '+0.1 rad during the drive, the loaded arm drooped another 0.15 rad, the camera looked from '
                             'lower and closer than in any demonstration and the drive went astray (2026-12-10). 0: off')
    parser.add_argument('--min-turn', type=float, default=.03, metavar='RAD_S',
                        help='Minimum turn: with the base settled (|v| < 6 mm/s), the arm still up and the gripper open, a '
                             'turn the student keeps asking (mean of the last --turn-window decisions beyond --turn-ask) is '
                             'sent at least this fast, in its direction. Real lying items (2026-12-10 combos): v11 asks '
                             '~0.002 rad/s to centre the item where it asks 0.05-0.2 in sim, the base never turns and the '
                             'arm never comes down. 0 = off')
    parser.add_argument('--turn-ask', type=float, default=.0015, help='rad/s: mean ask that counts as a turn')
    parser.add_argument('--turn-window', type=int, default=8, help='decisions averaged (~1 s)')
    parser.add_argument('--end-empty', type=float, default=2., metavar='S',
                        help='End the student when the gripper has been closed past -3 mm with no GripGuard contact for S s '
                             '(student clock): it closed on air or the item slipped out, and the demos never reopen to '
                             'retry (real run 6, 2026-12-10: 40 s of moving a closed gripper). 0 = off')
    parser.add_argument('--end-after-grip', type=float, default=5., metavar='S',
                        help='End the student S s (student clock) after GripGuard sees contact; the code then carries '
                             'the item to the ready / stow pose. The teacher lifts within ~1 s of closing and its '
                             'episode ends ~6 s after the close, so later the student is past its demonstrations: '
                             'v11 held the can stretched out for 40 s and joint2 bobbed (2026-12-10). 0: off')
    parser.add_argument('--finish-ready', type=float, default=3.,
                        help='After --duration, carry the arm back to the ready pose in this many seconds, gripper '
                             'unchanged (0: hold the last command, as before)')
    parser.add_argument('--jpeg-quality', type=int, default=60,
                        help='With --compressed, set the camera node parameter camera.color.image_raw.compressed.'
                             'jpeg_quality to this at start (it resets to 95 whenever the robot launch restarts; '
                             '95 gives 140 KB frames that hardly get through Wi-Fi). 0 leaves it unchanged')
    parser.add_argument('--camera-node', default='/camera', help='Node that owns the compressed image parameters')
    parser.add_argument('--move-ready', action='store_true',
                        help='Dry run: still move the arm to the start pose the student looks from (default only with --execute)')
    parser.add_argument('--wait-enter', action='store_true',
                        help='After the start pose is reached, wait for Enter before the student starts (place the item '
                             'while the camera already looks from the student\'s viewpoint)')
    parser.add_argument('--arrival-reach', type=float, default=.006,
                        help='Arrival guard: aim this many m further out than the student asks when it starts to close '
                             '(same height and wrist), so the jaws slide in after the descent (upright can 2026-12-06 '
                             'closed 11 mm short of its centre and slipped out). Keep it under ~10 mm: the gripper body '
                             'between the finger roots is 11-12 mm from the near face of a centred item')
    parser.add_argument('--arrival-tol', type=float, default=.010,
                        help='Arrival guard (2026-12-06, real v8 run closed 50 mm from its own target): when the student '
                             'starts to close, keep the gripper open until the measured fingertip is within this many m '
                             'of the tip the student asks for, nudging the arm towards it (0: off)')
    parser.add_argument('--arrival-wait', type=float, default=6., help='Longest arrival hold (s); then close anyway')
    parser.add_argument('--arrival-gain', type=float, default=1., help='Arm correction rate during the hold, 1/s')
    parser.add_argument('--none-stop', type=int, default=3, metavar='N',
                        help='v10: stop when the student says the named item is not in view (mode none) for N decisions '
                             'in a row before any grasp motion (0: off)')
    parser.add_argument('--stall-close', type=float, default=1.5, metavar='S',
                        help='[code] close the gripper when the student has stopped with the fingers at floor level '
                             '(< 25 mm) and the gripper open for this many s (lying items on the real arm: the arm sank '
                             'onto the floor short of the student\'s grasp and v8 never closed; 0: off)')
    parser.add_argument('--close-grace', type=float, default=10.,
                        help='Run the student past --duration (at most this many s) while the arrival guard holds or '
                             'the gripper is still closing without contact. A run that ended mid-close left the '
                             'gripper target past the PET with no current limit and the gripper motor shut down '
                             '(2026-12-06 15:00)')
    parser.add_argument('--depth-slop', type=float, default=.10,
                        help='v11: largest stamp difference (s) between the colour and the aligned depth frame')
    parser.add_argument('--pi-max-age', type=float, default=.6,
                        help='v11: oldest Pi camera frame (s since it arrived) a decision may use')
    parser.add_argument('--device', default='cuda')
    args, ros_args = parser.parse_known_args()

    if args.instruction is None and args.from_dock:
        dock_path = None if args.from_dock is True else args.from_dock
        try:
            args.instruction = dock_instruction(path=dock_path)
        except (OSError, ValueError) as exc:
            parser.error(f'도킹 기록을 읽지 못했습니다: {exc}')
        if dock_path is not None and args.instruction is None:
            parser.error(f'지정한 도킹 기록에 완료된 집기 지시가 없습니다: {dock_path}')
    if args.instruction is None:
        if not sys.stdin.isatty():
            parser.error('--instruction is required when stdin is not a terminal')
        args.instruction = ''
        try:
            while not args.instruction:
                args.instruction = input('집기 지시문을 입력하세요: ').strip()
        except EOFError:
            parser.exit(1, '\n지시문 입력이 취소되었습니다.\n')
        except KeyboardInterrupt:
            parser.exit(130, '\n지시문 입력이 취소되었습니다.\n')
    elif not args.instruction.strip():
        parser.error('--instruction must not be empty')

    from train_v8 import load_policy
    policy = load_policy(args.policy, args.device)      # v9 / v8 (eye, no time input) or v1-v3 chunk checkpoints
    # v9 starts where navigation stops, 10-25 cm short of the item, arm in the drive-in pose, and drives in itself.
    START = np.array([*F.LOOK, F.GRIP_OPEN]) if getattr(policy, 'start', 'ready') == 'look' else READY
    if args.duration is None:
        # v11 on the real robot: unsure of an item's pose it settles slowly and starts down late (upright carton,
        # combo 15:28: down from 19 s, cut off at 30 s). --end-after-grip / --end-empty end a run early anyway.
        args.duration = 60. if getattr(policy, 'start', 'ready') == 'look' else 12.5
    needs = set(getattr(policy, 'needs', ()))
    warm = {}
    if 'depth' in needs:
        warm['depth'] = np.zeros((360, 640), np.float32)
    if 'pi' in needs:
        warm['pi'] = PILImage.new('RGB', (400, 300))
    for _ in range(2):   # warm up CUDA kernels so the first live decision is not dropped as stale
        try:
            policy.predict(PILImage.new('RGB', (640, 360)), args.instruction, np.zeros(7), 0., **warm)
        except ValueError as exc:   # v10 reads the item from the instruction (instructions_v10.parse_target)
            parser.error(f'지시문을 쓸 수 없습니다: {exc}')
    import message_filters
    import rclpy
    from builtin_interfaces.msg import Duration
    from geometry_msgs.msg import TwistStamped
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage, Image, JointState
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

    rclpy.init(args=ros_args)
    node = rclpy.create_node('project3_student')
    log = node.get_logger()
    if args.compressed and args.jpeg_quality > 0:
        from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
        from rcl_interfaces.srv import SetParameters
        client = node.create_client(SetParameters, f'{args.camera_node.rstrip("/")}/set_parameters')
        name = 'camera.color.image_raw.compressed.jpeg_quality'
        if client.wait_for_service(timeout_sec=10.):
            request = SetParameters.Request(parameters=[Parameter(name=name, value=ParameterValue(
                type=ParameterType.PARAMETER_INTEGER, integer_value=args.jpeg_quality))])
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=10.)
            result = future.result()
            if result and result.results and result.results[0].successful:
                log.info(f'camera {name} = {args.jpeg_quality}')
            else:
                log.warning(f'could not set {name}: {result.results[0].reason if result and result.results else "no reply"}')
        else:
            log.warning(f'{args.camera_node}/set_parameters not found; set {name} by hand if images do not arrive')
        node.destroy_client(client)
    depth_before = None
    if 'depth' in needs and args.compressed:
        depth_before = depth_format(node, args.camera_node, 'png', log)
    extra = dict(depth=None, pi=None, pi_rx=None, warned={})

    def warn(key, text, every=3.):
        now = time.monotonic()
        if now - extra['warned'].get(key, -1e9) > every:
            extra['warned'][key] = now
            log.warning(text)

    if 'depth' in needs:
        depth_topic = ((CompressedImage, 'camera/aligned_depth_to_color/image_raw/compressed') if args.compressed
                       else (Image, 'camera/aligned_depth_to_color/image_raw'))
        node.create_subscription(*depth_topic, lambda m: extra.update(depth=m), qos_profile_sensor_data)
    if 'pi' in needs:
        pi_topic = ((CompressedImage, 'pi_camera/image_raw/compressed') if args.compressed
                    else (Image, 'pi_camera/image_raw'))
        node.create_subscription(*pi_topic, lambda m: extra.update(pi=m, pi_rx=time.monotonic()), qos_profile_sensor_data)

    def extra_inputs(t):
        """v11: aligned depth (metres, 0 = none) and Pi frame for the colour frame stamped t; None = skip."""
        kw = {}
        if 'depth' in needs:
            m, depth = extra['depth'], None
            if m is None:
                warn('depth', 'no aligned depth frame yet: deciding without depth')
            elif abs(stamp_s(m.header.stamp) - t) > args.depth_slop:
                warn('depth', f'aligned depth {stamp_s(m.header.stamp) - t:+.2f} s off the colour frame: deciding without depth')
            else:
                try:
                    depth = decode_depth(m)
                except ValueError as exc:
                    warn('depth', f'{exc}: deciding without depth')
            kw['depth'] = depth if depth is not None else np.zeros((360, 640), np.float32)
            kw['depth_ok'] = depth is not None
        if 'pi' in needs:
            m = extra['pi']
            if m is None or time.monotonic() - extra['pi_rx'] > args.pi_max_age:
                warn('pi', 'no Pi camera frame (pi_camera/image_raw/compressed; tools/pi_camera_node.py on the Pi?): '
                           'decision skipped')
                return None
            kw['pi'] = decode_rgb(m)
        return kw

    arm = node.create_publisher(JointTrajectory, 'arm_controller/joint_trajectory', 1)
    grip = node.create_publisher(JointTrajectory, 'gripper_controller/joint_trajectory', 1)
    base = node.create_publisher(TwistStamped, 'cmd_vel', 1)
    shadow = node.create_publisher(JointState, 'learning/predicted_action', 1)
    from std_msgs.msg import UInt8
    sound = node.create_publisher(UInt8, SOUND_TOPIC, 5)
    trace = None
    if args.trace:
        args.trace.mkdir(parents=True, exist_ok=False)
        (args.trace/'run.json').write_text(json.dumps(dict(policy=str(args.policy), instruction=args.instruction,
                                                           execute=args.execute, hz=args.hz, duration=args.duration,
                                                           base_min_speed=args.base_min_speed if policy.drives_base else None,
                                                           max_forward=args.max_forward, max_turn_deg=args.max_turn,
                                                           no_descent_stop=args.no_descent_stop,
                                                           ready=START.tolist(), names=NAMES), ensure_ascii=False, indent=2))
        trace = (args.trace/'trace.jsonl').open('x', buffering=1)

    # Sag compensation: the real arm settles below its targets under gravity (about 0.04 rad at joint2 and joint3
    # in the ready pose), which put the lying-grasp fingertips into the floor. Command target - k * torque so the
    # arm ends at the target (k from tools/measure_sag.py, default from the ready-pose measurement).
    sag = real_arm.load_sag(args.sag_file, args.sag_comp)
    log.info(f"sag compensation k2 {sag['k2']:.4f} k3 {sag['k3']:.4f} rad/(N m); finger ends kept above {args.min_tip_z*1000:.0f} mm")

    # Geometry calibration: at the same encoder angles the real fingers sit ~24 mm lower than the model
    # (tools/calibrate_arm.py, 36 ruler heights), modelled as a joint2 zero offset d2 (fits as well as the
    # alternatives and always errs towards lifting the fingers). The student sees and plans in simulated angles
    # (sim = real + d2); every command goes out as real = sim - d2 before sag compensation.
    d2, d2_source = 0., 'off'
    if args.arm_calibration_on:
        try:
            d2, d2_source = real_arm.joint2_offset(args.arm_calibration, args.joint2_offset)
        except (FileNotFoundError, ValueError) as exc:
            parser.error(f'{exc}; pass --arm-calibration, --joint2-offset or --no-arm-calibration')
    log.info(f'arm calibration: joint2 zero offset {np.degrees(d2):+.2f} deg ({d2_source})')
    if trace:
        run = json.loads((args.trace/'run.json').read_text())
        run.update(joint2_offset_rad=d2, joint2_offset_source=d2_source)
        (args.trace/'run.json').write_text(json.dumps(run, ensure_ascii=False, indent=2))

    def to_real(q4):
        return real_arm.to_real(q4, d2)

    def compensate(q4):
        return real_arm.compensate(q4, sag)

    def floor_guard(q4):
        """Raise joint2 until the finger ends stay above --min-tip-z. The target is where the arm ends up once
        compensate() has removed the sag, so its own finger-end height is checked."""
        q = np.array(q4, float)
        for _ in range(30):
            if F.finger_end(*q[1:4])[1] >= args.min_tip_z:
                return q, False
            q[1] -= .01
        return q, True

    def send(target, seconds, bias=None):
        """Joint 1-4 and gripper position targets reached in `seconds` (single-point trajectories). bias: arrival
        correction added to the arm command only (the student's own target stays as it asked)."""
        t = Duration(sec=int(seconds), nanosec=int((seconds % 1) * 1e9))
        q4 = np.asarray(target[:4], float) + (0. if bias is None else bias)
        arm.publish(JointTrajectory(joint_names=JOINTS[:4], points=[JointTrajectoryPoint(positions=list(map(float, compensate(to_real(q4)))), time_from_start=t)]))
        grip.publish(JointTrajectory(joint_names=JOINTS[4:], points=[JointTrajectoryPoint(positions=[real_arm.grip_command(target[4])], time_from_start=t)]))

    def drive(linear, angular):
        msg = TwistStamped(); msg.header.stamp = node.get_clock().now().to_msg()
        msg.twist.linear.x, msg.twist.angular.z = float(linear), float(angular)
        base.publish(msg)

    def stop_base():
        drive(0., 0.)

    s = dict(start=None, ready_until=None, last=-np.inf, count=0, chunks=[], command=None, done=False, latest=None)
    limit = np.array([args.joint_speed]*4 + [args.gripper_speed]) / args.hz
    grip_guard = real_arm.GripGuard()
    arrival_guard = real_arm.ArrivalGuard(args.arrival_tol, args.arrival_wait, args.arrival_gain, reach=args.arrival_reach)
    stall_close = real_arm.StallClose(still_s=args.stall_close) if args.stall_close > 0 else None
    base_deadband = real_arm.BaseDeadband(min_speed=args.base_min_speed)
    fence = None
    if policy.drives_base and (args.max_forward > 0 or args.max_turn > 0):
        fence = real_arm.BaseFence(args.max_forward if args.max_forward > 0 else math.inf,
                                   math.radians(args.max_turn) if args.max_turn > 0 else math.inf)

    def descending(action):
        """The student has begun the grasp: arm going down from the start pose, or the gripper closing."""
        return action[3] > START[1] + .12 or action[6] < F.GRIP_OPEN - .004

    def sample(im, joints, odom):
        t = stamp_s(im.header.stamp)
        q_map = dict(zip(joints.name, joints.position))
        if any(k not in q_map for k in JOINTS):
            return
        measured = [q_map[k] for k in JOINTS]
        gi = list(joints.name).index(JOINTS[4])
        s['grip_effort'] = joints.effort[gi] if len(joints.effort) > gi else None
        state = np.array([odom.twist.twist.linear.x, odom.twist.twist.angular.z, *measured])
        state[3] += d2   # simulated joint2 (see to_real)
        s['latest'] = state
        o = odom.pose.pose.orientation
        base_pose = (odom.pose.pose.position.x, odom.pose.pose.position.y,
                     math.atan2(2*(o.w*o.z + o.x*o.y), 1 - 2*(o.y*o.y + o.z*o.z)))
        if s['done'] or t - s['last'] < 1/args.hz - .001 or not np.isfinite(state).all():
            return
        if s['ready_until'] is None:
            # First synchronized frame: go to the ready pose, then start the student clock.
            if args.execute and (arm.get_subscription_count() == 0 or grip.get_subscription_count() == 0):
                # A trajectory published before the Pi's controllers have matched this publisher is lost, and the
                # ready pose is sent once (2026-12-05 18:14: arm never moved, run stopped after the timeout).
                s.setdefault('match_wait', t)
                if t - s['match_wait'] > 10.:
                    s['done'] = True
                    log.error('arm_controller / gripper_controller do not subscribe to the trajectory topics '
                              '(bringup running? controllers active?); stopping')
                elif t - s.get('match_logged', -np.inf) > 2.:
                    s['match_logged'] = t
                    log.info('waiting for arm_controller / gripper_controller to see the trajectory publishers')
                return
            move = (args.execute or args.move_ready) and args.ready_time > 0
            s['ready_until'] = t + (args.ready_time if move else 0.)
            if move:
                stop_base()
                send(START, args.ready_time)
                s['ready_sent'], s['ready_from'] = t, state[2:6].copy()
                log.info(f'moving to the ready pose for {args.ready_time:.1f} s')
                banner('[코드] 준비 자세로 이동 (정해진 자세, VLA 아님)')
            s['command'] = START.copy() if move else state[2:].copy()
            return
        if t < s['ready_until'] + .3:
            return
        if (args.execute or args.move_ready) and args.ready_time > 0 and s['start'] is None:
            # The real arm trails its targets by about 2 s; starting the student at a fixed time cut the ready
            # move short and the student then held the arm wherever it had got to.
            error = np.abs(state[2:6] - START[:4]).max()
            if error > args.ready_tolerance:
                if t - s['ready_until'] > args.ready_timeout:
                    s['done'] = True
                    log.error(f'arm did not reach the ready pose (max joint error {error:.3f} rad, joints '
                              f'{np.round(state[2:6], 3).tolist()}, target {np.round(START[:4], 3).tolist()}); stopping')
                elif t - s.get('ready_logged', -np.inf) > 1.:
                    s['ready_logged'] = t
                    log.info(f'waiting for the ready pose: max joint error {error:.3f} rad')
                if t - s['ready_sent'] > 2. and np.abs(state[2:6] - s['ready_from']).max() < .02:
                    # The arm has not moved at all: the command was lost. Send it again.
                    log.warning('arm has not moved towards the ready pose; sending the ready command again')
                    send(START, args.ready_time)
                    s['ready_sent'] = t
                return
            if not s.get('ready_ok'):    # once (the check repeats while --wait-enter waits)
                s['ready_ok'] = True
                log.info(f'ready pose reached {t - s["ready_until"] + args.ready_time:.1f} s after the command')
        if s['start'] is None and args.wait_enter and not s.get('go'):
            if 'prompted' not in s:
                s['prompted'] = True
                banner('[코드] VLA 보기 자세 도착: 카메라가 VLA와 같은 시점입니다')
                print('  물품을 놓고(다른 터미널에서 tools/placement_view.py로 화면 확인 가능) Enter를 누르면 VLA가 시작합니다',
                      flush=True)

                def wait_enter():
                    try:
                        input()
                    except EOFError:
                        pass
                    s['go'] = True
                import threading
                threading.Thread(target=wait_enter, daemon=True).start()
            return
        if s['start'] is None:
            s['start'] = t
            s['command'] = state[2:].copy()
            if fence is not None:
                fence.start(base_pose)
            log.info('student control started')
            if args.execute:
                sound.publish(UInt8(data=SOUND_VLA))      # OpenCR buzzer (tools/opencr_sound.patch on the Pi)
            banner(f'[VLA 시작] 이제부터 {args.duration:.1f} s 동안 VLA가 카메라와 지시문을 보고 팔·그리퍼를 움직입니다'
                   + (' (명령은 보내지 않음, 예측만)' if not args.execute else ''))
            print('  코드는 안전장치만: 속도 제한, 관절 한계, 바닥 보호, 처짐 보정, 그리퍼 전류 감시'
                  + (', 느린 주행 보정(차체 한도에 닿거나 팔을 내리기 시작하면 끔)' if policy.drives_base and max(args.base_min_speed) > 0 else '')
                  + (f', 차체 한도 앞 {args.max_forward*100:.0f} cm' if fence is not None and args.max_forward > 0 else '')
                  + (f', 회전 ±{args.max_turn:.0f}도' if fence is not None and args.max_turn > 0 else '')
                  + (f', 한도에서 {args.no_descent_stop:.0f} s 동안 팔을 안 내리면 멈춤' if fence is not None and args.no_descent_stop > 0 else ''),
                  flush=True)
            chime('start')
        real = t - s['start']
        real_dt = real - s['last_real'] if 'last_real' in s else 1/args.hz
        # Student clock. The student takes the time since the grasp started and plans by it (teacher timing).
        # The real arm trails its commands by up to 2 s, so the wall clock ran ahead of the arm: the student closed
        # and lifted while the arm was still on its way down. Slow the student clock while the arm lags.
        rate = 1.
        if args.time_gating and args.execute and 'last_real' in s:
            lag = float(np.abs(s['command'][:4] - state[2:6]).max())
            rate = float(np.clip(1 - (lag - args.lag_free) / (args.lag_stop - args.lag_free), args.min_rate, 1.))
        s['clock'] = s.get('clock', 0.) + (real_dt if 'last_real' in s else 0.) * rate
        s['last_real'] = real
        elapsed = s['clock']
        over = elapsed > args.duration or real > args.duration * args.max_stretch
        # Held: GripGuard contact (0.5 A), or a closed gripper drawing the holding current: a soft carton squeezes
        # to the close limit at 0.12-0.49 A and never reaches the contact level (combo 15:31).
        squeezing = grip_guard.current is not None and grip_guard.current >= real_arm.GRIP_HOLD[0] and state[6] < .010
        if (grip_guard.contact is not None or squeezing) and 'grip_at' not in s:
            s['grip_at'] = elapsed
        # Empty = closed past -3 mm with no contact AND (when the current is reported) ~no current: a soft carton
        # squeezes to -4.8 mm at 0.12-0.49 A, under GripGuard's 0.5 A contact level (combo 15:31, ended while held);
        # an empty close draws ~0.01 A.
        if state[6] < -.003 and grip_guard.contact is None and (grip_guard.current is None or grip_guard.current < .08):
            s.setdefault('empty_at', elapsed)
        else:
            s.pop('empty_at', None)
        if args.end_empty > 0 and 'empty_at' in s and elapsed - s['empty_at'] > args.end_empty:
            if not over:
                print(f'  [코드] 그리퍼가 빈 채로 {args.end_empty:.0f} s 닫혀 있음(놓쳤거나 허공): VLA를 끝내고 준비 자세로 옮깁니다', flush=True)
            over = True
        if args.end_after_grip > 0 and 'grip_at' in s and elapsed - s['grip_at'] > args.end_after_grip:
            if not over:
                print(f'  [코드] 잡은 지 {args.end_after_grip:.0f} s: VLA를 끝내고 준비 자세로 옮깁니다', flush=True)
            over = True
        if over and args.execute and s['command'] is not None and s.get('latest') is not None:
            # Not while the code is in the middle of a grasp: the arrival guard holding / tracking, or the fingers
            # still closing with no contact yet (GripGuard only limits the squeeze while this loop runs).
            g = s['latest'][6]
            busy = (arrival_guard.since is not None and not arrival_guard.released) or \
                   (s['command'][4] < g - .002 and grip_guard.contact is None and g > real_arm.GRIP_COMMAND[0] + .002)
            s.setdefault('over_at', real)
            if busy and real - s['over_at'] < args.close_grace:
                if not s.get('grace_logged'):
                    s['grace_logged'] = True
                    print(f'  [코드] 잡는 중이라 VLA 구간을 늘립니다 (최대 {args.close_grace:.0f} s)', flush=True)
                over = False
        if over:
            s['done'] = True
            chime('end')
            banner(f'[VLA 끝] {s["count"]}번 결정' + (', 이후 [코드] 준비 자세로 옮긴 뒤 접기'
                                                     if args.execute and args.finish_ready > 0 else ''))
            if args.execute:
                stop_base()
                if args.finish_ready > 0 and s['command'] is not None:
                    # The teacher ends by carrying the item back to the ready pose. The real arm lags, so the
                    # student often ends with the arm still stretched out, where joint2 cannot hold its own
                    # weight and stalls (grinding). Finish the carry at the ready pose, gripper unchanged.
                    points = [(READY[:4], args.finish_ready)]
                    if args.stow_after > 0:
                        # Then fold the arm over the base with the item still held (travel pose).
                        points.append((np.array(F.STOW), args.finish_ready + args.stow_after))
                    arm.publish(JointTrajectory(joint_names=JOINTS[:4], points=[JointTrajectoryPoint(
                        positions=list(map(float, compensate(to_real(q)))), time_from_start=Duration(sec=int(t_), nanosec=int((t_ % 1)*1e9)))
                        for q, t_ in points]))
                    log.info(f'finished after {elapsed:.1f} s, carrying to the ready pose ({args.finish_ready:.0f} s)'
                             + (f' and folding to the stow pose (+{args.stow_after:.0f} s)' if args.stow_after > 0 else ''))
                    return
            log.info(f'finished after {elapsed:.1f} s, holding the last command')
            return
        if args.compressed:
            image = PILImage.open(io.BytesIO(bytes(im.data))).convert('RGB')
        else:
            if im.encoding not in ('rgb8', 'bgr8'):
                raise ValueError(f'unsupported RGB encoding {im.encoding}')
            rgb = np.frombuffer(im.data, np.uint8).reshape(im.height, im.step)[:, :im.width*3].reshape(im.height, im.width, 3)
            image = PILImage.fromarray(rgb if im.encoding == 'rgb8' else rgb[:, :, ::-1])
            if policy.jpeg_quality:   # raw frames (Isaac): match the JPEG the student was trained on
                from train_chunk import recompress
                image = recompress(image, policy.jpeg_quality)
        kw = extra_inputs(t) if needs else {}
        if kw is None:
            return
        depth_ok = kw.pop('depth_ok', None)
        tic = time.monotonic()
        chunk = policy.predict(image, args.instruction, state, elapsed, **kw)
        latency = time.monotonic() - tic
        # v10: the student says the named item is not in view ("none") -> stop and do nothing, if it says so for
        # --none-stop decisions in a row while the arm is still in the drive-in pose (before any grasp motion).
        mode_now = getattr(policy, 'last_mode', None) or {}
        s['none_count'] = s.get('none_count', 0) + 1 if mode_now.get('item') == 'none' else 0
        in_look = np.abs(np.asarray(state[3:6]) - np.asarray(F.LOOK[1:4])).max() < .12
        if args.none_stop > 0 and s['none_count'] >= args.none_stop and in_look:
            s['done'] = True
            if args.execute:
                stop_base()
            chime('end')
            banner(f'[VLA 멈춤] 지시한 물품({mode_now.get("named")})이 보이지 않는다고 판단해 움직이지 않습니다 '
                   f'(none 확률 {mode_now.get("p_none")}, {s["none_count"]}번 연속)')
            if trace:
                trace.write(json.dumps(dict(time=t, elapsed=elapsed, stopped='none', mode=mode_now, state=state.tolist())) + '\n')
            return
        age = node.get_clock().now().nanoseconds * 1e-9 - t
        step = s['count']
        # Temporal ensembling on the clock: chunk entries are 0.1 s apart, decisions may not be (camera rate,
        # inference time). Newer chunks weigh more, as in the simulated student test.
        s['chunks'] = [(t0, c) for t0, c in s['chunks'] if elapsed - t0 < len(c) * .1] + [(elapsed, chunk)]
        picks, weights = [], []
        for t0, c in s['chunks']:
            k = int(round((elapsed - t0) / .1))
            if k < len(c):
                picks.append(c[k]); weights.append(np.exp(-(elapsed - t0)))
        action = np.average(picks, axis=0, weights=weights)
        shadow.publish(JointState(header=im.header, name=NAMES, position=action.astype(float).tolist()))
        sent = base_boost = None
        guarded = False
        arrival = None
        if args.execute and latency < .3 and -.1 <= age < .45:
            q = state[2:]
            # Rate-limit around the last command, not the measured joints: the trajectory controller lags a
            # little behind every target, and limiting around the measured joints halved the arm speed (the
            # student then closed the gripper on time while the arm was still above the item). Re-anchor to
            # the measured joints if they fall far behind.
            step_limit = limit * min(3., max(.5, real_dt * args.hz))   # physical speed limit: wall-clock time
            ref = s['command'][:4].copy()
            # Keep the reference within 0.25 rad of the measured joints. Snapping it back to the measured value made
            # the command jump by 0.2 rad every second when joint2 stalled under load (sawtooth, grinding).
            ref = q[:4] + np.clip(ref - q[:4], -.25, .25)
            target = np.empty(5)
            target[:4] = np.clip(ref + np.clip(action[2:6] - ref, -step_limit[:4], step_limit[:4]), F.LIMITS[:, 0], F.LIMITS[:, 1])
            target[4] = np.clip(s['command'][4] + np.clip(action[6] - s['command'][4], -step_limit[4], step_limit[4]),
                                F.GRIP_CLOSE, F.GRIP_OPEN)
            if policy.drives_base and args.hold_arm_driving > 0 and abs(action[0]) > args.hold_arm_driving \
                    and action[6] > F.GRIP_OPEN - .004:
                if not s.get('hold_arm_logged'):
                    s['hold_arm_logged'] = True
                    print(f'  [코드] 주행 중에는 팔을 시작 자세에 둡니다 (VLA 주행 {args.hold_arm_driving*1000:.0f} mm/s 넘을 때)',
                          flush=True)
                target[:4] = np.clip(s['command'][:4] + np.clip(START[:4] - s['command'][:4], -step_limit[:4],
                                                                step_limit[:4]), F.LIMITS[:, 0], F.LIMITS[:, 1])
            # Hold just past where the fingers stopped on the item; the student's -10 mm close target at full current
            # tripped the gripper Dynamixel's overload shutdown on a PET bottle (real_arm.GripGuard).
            if stall_close is not None and stall_close.step(elapsed, q, action[6]):
                if not s.get('stall_logged'):
                    s['stall_logged'] = True
                    r_ = stall_close.reason
                    print(f'  [코드] 정지 감지: VLA가 손가락을 바닥 높이({r_["finger_low_m"]*1000:.0f} mm)에 둔 채 '
                          f'{args.stall_close:.1f} s 멈춤 -> 그 자리에서 그리퍼 닫기', flush=True)
                target[4] = np.clip(s['command'][4] - step_limit[4], F.GRIP_CLOSE, F.GRIP_OPEN)
                if grip_guard.contact is None and q[4] > .005:     # hold the arm still until the fingers have it
                    target[:4] = s['command'][:4]
            target[4] = grip_guard.update(target[4], q[4], t, s.get('grip_effort'))
            if grip_guard.lost and not s.get('grip_lost'):
                s['grip_lost'] = elapsed
                log.error(f'gripper sprang open from {grip_guard.contact*1000:+.1f} to {q[4]*1000:+.1f} mm while closed: '
                          'its motor torque is off (overload). Power-cycle the OpenCR after this run.')
            target[:4], guarded = floor_guard(target[:4])
            if guarded:
                log.warning('floor guard: lifted a command whose finger ends would reach the floor')
            # Arrival guard (code, not the student; real_arm.ArrivalGuard): when the student starts to close, keep
            # the gripper open and correct the arm until the measured tip is within --arrival-tol of the student's.
            target[:4], target[4], arrival = arrival_guard.step(t, real_dt, q, target, action[6], s['command'][4],
                                                         contact=grip_guard.contact is not None)
            if arrival and arrival['holding'] and t - s.get('hold_logged', -np.inf) > .5:
                s['hold_logged'] = t
                print(f'  [코드] 도착 대기: 손끝이 VLA 목표에서 {arrival["error_m"]*1000:.0f} mm, 그리퍼 열어 둔 채 팔 보정 '
                      f'{np.round(np.degrees(arrival_guard.bias), 1).tolist()} 도', flush=True)
            elif arrival and not arrival['holding'] and not arrival.get('tracking'):
                print(f'  [코드] 도착 {"대기 시간 초과" if arrival["timed_out"] else "확인"}: 손끝 오차 '
                      f'{arrival["error_m"]*1000:.0f} mm, {arrival["waited_s"]:.1f} s 기다림 -> VLA대로 그리퍼 닫기', flush=True)
            send(target, args.segment, arrival_guard.bias)
            twist = (0., 0.)
            if policy.drives_base:
                # Students trained with docking error also correct the base (diff-drive cmd_vel, 0.5 s timeout).
                # Scaled by the student clock rate: the student plans its base speed per student second, so while
                # the clock waits for the arm the base must slow with it. Unscaled, v11's slow settling creep at the
                # end of the drive (5-12 mm/s) ran for twice as long and pushed the can 5 cm (2026-12-10).
                twist = (float(np.clip(action[0] * rate, -args.max_linear, args.max_linear)),
                         float(np.clip(action[1] * rate, -args.max_angular, args.max_angular)))
                # Not sticky: a dip of the arm while still driving in (combo 2026-12-10 15:05, j2 +0.13 at 1 s, back
                # at the start pose from 17 s) turned the deadband boost off for good and the 3-9 mm/s creep never
                # moved the base.
                if descending(action):
                    s.setdefault('descent_at', elapsed)
                else:
                    s.pop('descent_at', None)
                asks = s.setdefault('turn_asks', [])
                asks.append(float(action[1])); del asks[:-args.turn_window]
                settled = abs(action[0]) < .006 and not descending(action) and action[6] > F.GRIP_OPEN - .004
                mean_ask = float(np.mean(asks))
                if args.min_turn > 0 and settled and len(asks) == args.turn_window and abs(mean_ask) >= args.turn_ask \
                        and abs(twist[1]) < args.min_turn:
                    twist = (twist[0], math.copysign(args.min_turn, mean_ask))
                    s['min_turns'] = s.get('min_turns', 0) + 1
                    if s['min_turns'] == 1:
                        print(f'  [코드] 최소 회전: VLA가 {mean_ask:+.4f} rad/s로 계속 돌려 해서 {twist[1]:+.3f} rad/s로 돌림 '
                              f'(실물 차체는 0.02 rad/s 아래로는 안 돎)', flush=True)
                if fence is not None:
                    twist = fence.limit(twist, base_pose)
                # Below ~10 mm/s the real base stands still on the carpet; the simulator moved it (BaseDeadband).
                # Not once the base is at its fence or the arm is on its way down: the lifted creep pushed the can.
                if fence is None or not (fence.at_limit or 'descent_at' in s):
                    boosted, base_boost = base_deadband.step(twist, state[:2], real_dt)
                    if np.any(boosted != twist) and not s.get('deadband_logged'):
                        s['deadband_logged'] = True
                        print(f'  [코드] 느린 주행 명령 보정: VLA {twist[0]*1000:+.0f} mm/s, {twist[1]:+.3f} rad/s에 실물 차체가 '
                              f'{base_deadband.stall_s:.1f} s 멈춰 있어 밀린 만큼 같은 방향 최소 속도로 밀어 줌', flush=True)
                    twist = tuple(map(float, boosted))
                if fence is not None:
                    twist = fence.limit(twist, base_pose)
                    if fence.clipped[0] and fence.at_limit and not s.get('fence_logged'):
                        s['fence_logged'] = True
                        print(f'  [코드] 차체 전진 한도: 시작점에서 {fence.forward*100:.0f} cm 왔습니다. VLA가 더 앞으로 '
                              f'가자고 해도 차체는 멈춥니다 (팔·그리퍼는 VLA대로)', flush=True)
                    if fence.clipped[1] and not s.get('turn_logged'):
                        s['turn_logged'] = True
                        print(f'  [코드] 차체 회전 한도: 시작 방향에서 {math.degrees(fence.turn):+.0f}도. 그쪽으로는 더 돌지 '
                              f'않습니다', flush=True)
                drive(*twist)
            s['command'] = target
            sent = np.r_[twist, target]
        elif args.execute:
            if policy.drives_base:
                stop_base()
            log.warning(f'skipped a stale decision (inference {latency:.2f} s, image age {age:.2f} s)')
        if trace:
            name = f'{step:05d}.jpg'
            image.save(args.trace/name, quality=90)
            if 'pi' in kw:
                kw['pi'].save(args.trace/f'{step:05d}_pi.jpg', quality=90)
            if depth_ok:
                PILImage.fromarray(np.clip(kw['depth']*1000, 0, 65535).astype(np.uint16)).save(args.trace/f'{step:05d}_depth.png')
            trace.write(json.dumps(dict(time=t, elapsed=elapsed, real_elapsed=real, clock_rate=rate, floor_guard=guarded, image=name, state=state.tolist(),
                                        arm_bias=arrival_guard.bias.tolist(), arrival=arrival,
                                        stall_close=stall_close.since if stall_close is not None else None,
                                        depth=bool(depth_ok) if needs else None,
                                        joints_measured=[float(v) for v in measured], chunk=chunk.tolist(),
                                        action=action.tolist(), sent=None if sent is None else sent.tolist(),
                                        base_boost=None if base_boost is None else base_boost.tolist(),   # per axis: 0 off, 1 waiting, 2 raised
                                        fence=None if fence is None else dict(forward=round(fence.forward, 4),
                                                                              turn=round(fence.turn, 4),
                                                                              clipped=list(fence.clipped)),
                                        inference_s=latency, image_age_s=age, mode=getattr(policy, 'last_mode', None),
                                        grip_contact=grip_guard.contact, grip_lost=grip_guard.lost,
                                        grip_current=grip_guard.current)) + '\n')
        s['count'] += 1
        s['last'] = t
        s['last_elapsed'] = elapsed
        if fence is not None and args.no_descent_stop > 0 and args.execute:
            # Time at the fence with the arm up; a start down (even one taken back) restarts it.
            if descending(action) or not fence.at_limit and 'up_since' not in s:
                s.pop('up_since', None)
            else:
                s.setdefault('up_since', real)
            if 'up_since' in s and real - s['up_since'] > args.no_descent_stop:
                s['done'] = True
                stop_base()
                chime('end')
                banner(f'[코드 멈춤] 차체가 전진 한도({fence.forward*100:.0f} cm)에 닿은 뒤 {args.no_descent_stop:.0f} s 동안 '
                       'VLA가 팔을 내리지 않았습니다. 그리퍼를 연 채 팔을 접습니다')
                arm.publish(JointTrajectory(joint_names=JOINTS[:4], points=[JointTrajectoryPoint(
                    positions=list(map(float, compensate(to_real(np.array(F.STOW))))), time_from_start=Duration(sec=3))]))
                if trace:
                    trace.write(json.dumps(dict(time=t, elapsed=elapsed, stopped='no-descent', forward=fence.forward,
                                                turn=fence.turn, state=state.tolist())) + '\n')
                log.warning(f'no descent {args.no_descent_stop:.0f} s after the base reached its fence; stopped')

    camera = ((CompressedImage, 'camera/color/image_raw/compressed') if args.compressed
              else (Image, 'camera/color/image_raw'))
    subs = [message_filters.Subscriber(node, typ, topic, qos_profile=qos_profile_sensor_data) for typ, topic in
            [camera, (JointState, 'joint_states'), (Odometry, 'odom')]]
    sync = message_filters.ApproximateTimeSynchronizer(subs, queue_size=15, slop=.10)
    sync.registerCallback(sample)
    log.info(f'student {args.policy.name}: "{args.instruction}" ({"execute" if args.execute else "dry run"})')
    try:
        while rclpy.ok() and not s['done']:
            rclpy.spin_once(node, timeout_sec=.5)
        for _ in range(10):            # let the last trajectory settle before exiting
            rclpy.spin_once(node, timeout_sec=.1)
    except KeyboardInterrupt:
        if args.execute and s['latest'] is not None:
            send(s['latest'][2:], .5)  # hold where the arm is
    finally:
        if args.execute and rclpy.ok():
            stop_base()
        if trace:
            trace.close()
        if depth_before is not None and depth_before != 'png' and rclpy.ok():
            depth_format(node, args.camera_node, depth_before, log)
        print(f'{s["count"]} student decisions', flush=True)
        node.destroy_node()
        rclpy.try_shutdown()
    if args.trace and args.execute and sys.stdin.isatty():
        record_result(args, s['count'])


def record_result(args, decisions):
    """Ask how the real trial ended and keep it in run.json and in learning_runs/real-results.csv."""
    import csv
    choices = {'s': 'success', 'f': 'fail', 'd': 'dropped', 'm': 'missed'}
    try:
        answer = input('결과? s=성공(들어 올림) d=잡았다 놓침 m=못 잡음 f=기타 실패, Enter=건너뜀: ').strip().lower()[:1]
        if answer not in choices:
            return
        note = input('메모 (물품·자세·배치 등, Enter=없음): ').strip()
    except EOFError:
        return
    run = json.loads((args.trace/'run.json').read_text())
    run.update(result=choices[answer], note=note, decisions=decisions)
    (args.trace/'run.json').write_text(json.dumps(run, ensure_ascii=False, indent=2))
    table = args.trace.parent/'real-results.csv'
    new = not table.exists()
    with table.open('a', newline='') as f:
        w = csv.writer(f)
        if new:
            w.writerow(['time', 'trace', 'policy', 'instruction', 'result', 'decisions', 'note'])
        w.writerow([time.strftime('%Y-%m-%d %H:%M'), args.trace.name, args.policy.name, args.instruction,
                    choices[answer], decisions, note])
    print('기록:', table, flush=True)


if __name__ == '__main__':
    main()
