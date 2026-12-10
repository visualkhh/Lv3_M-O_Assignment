"""Detection mode: the item detector (learning/item_detector.py) on the front Pi camera, live, while the robot drives
(Nav2, teleop or the patrol of learning/mission.py patrol --detector).

Every frame: masks + classes -> floor position (Pi mount, item_detector.floor_position) -> map frame through TF
(map <- base_footprint at the frame's stamp; odom when there is no map). A sighting joins the nearest track of the
same item (can / pet / pack, crushed and pose may differ) within --merge, one sighting per track a frame; a track
seen in --hits frames is confirmed. A track whose place is in view (trusted range, contact line inside the image)
but that is missing from --misses frames in a row is dropped: the item was taken away or moved (or a foot stood in
front of it). A track that comes back at the place of a confirmed track dropped in the last --revive seconds gets
that track's number again. Unconfirmed tracks (a flicker or two of a half hidden item) come and go silently. The Pi
sits 6.7 cm above the floor, so positions are trusted only up to item_detector.PI_MAX_RANGE (0.85 m); farther
sightings are drawn, not tracked. The console says at once when a track is confirmed (+), confirmed again after a
drop (+ ... 다시) or dropped (-), and lists the confirmed ones every 10 s.

Topics (all under /item_detector):
  detections        std_msgs/String JSON per processed frame: stamp, frame, robot pose, [name, conf, box, xy, range]
  tracks            std_msgs/String JSON, all tracks: id, name, item, crushed, pose, xy, hits, confirmed, range_min
  image/compressed  the Pi frame with masks and labels (rqt_image_view / RViz Image)
  markers           visualization_msgs/MarkerArray in the map: a cylinder per track (faint until confirmed) + label

  tools/real_mission.sh detect                     # PC, robot bringup + tools/pi_camera_node.py on the Pi
  tools/real_mission.sh detect --log ~/waffle_mpx/learning_runs/detect-test
"""
import argparse
import json
import math
from pathlib import Path
import sys
import time

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE)]
sys.path.append('/usr/lib/python3/dist-packages')
import item_detector as D            # noqa: E402

MERGE = .12        # m: a sighting this close to a track may be that track (Pi positions: median 2-3 cm, 90 % 6-8 cm;
                   # two cans lay 13 cm apart in test 3)
FAR = .6           # m: beyond this the merge distance grows with range (a lying pet bottle at 0.77 m spread over
                   # 12 cm, 5-95 %, and split into two tracks, test 3)
UNSURE_VOTE = .5   # vote weight of a sighting whose class was changed by its height (item_detector.fix_pose): the pose
                   # is right then, the item a guess (end-on lying pack: 7 pack, 5 can in 15 frames). Such a sighting
                   # joins a near track of any item, and a track with only such sightings takes any item.
POSE_COST = .05    # m added to the distance when upright/lying differ (the pose is rarely wrong, crushed often is)
HITS = 3           # frames before a track counts as confirmed
MISSES = 15        # frames in a row with the track's place in view but no item there before it is dropped (~2.5 s;
                   # 8 dropped a crushed pack the detector found in 40 % of frames, 4 times in 30 s, test 3)
REVIVE = 60.       # s: a new track where a confirmed one was dropped this recently takes its number back


class Tracks:
    """Sightings in the map frame folded into tracks: weighted mean position (near sightings count more), class
    by summed confidence. A sighting only joins a track of the same item, and a track takes at most one sighting a
    frame: a pet bottle and a paper pack 12 cm apart were one track (2026-12-10 test, the pack never showed).
    Second test the same day: a foot in front of the items dropped both confirmed tracks, which came back under new
    numbers, and a pack half hidden by a cable flickered into 1-2 frame tracks that were reported dropped over and
    over; hence the number taken back (revive) and the silent unconfirmed tracks."""

    def __init__(self, merge=MERGE, hits=HITS, misses=MISSES, revive=REVIVE):
        self.merge, self.hits, self.misses, self.revive = merge, hits, misses, revive
        self.items, self.gone, self.next_id = [], [], 1

    def add(self, sightings, now, visible=None):
        """Fold one frame's sightings in. visible(xy) -> True when a track there should show in this frame; such a
        track that got no sighting counts a miss. Returns (tracks just confirmed, tracks dropped).
        Each sighting goes to the cheapest of: a live track, a recently dropped confirmed track (revived under its
        number) or a new track. Cost = distance (< --merge, x range/FAR beyond FAR), + POSE_COST when upright/lying differ. Recently dropped
        tracks are in the same contest: after a foot hid an upright and a lying can 13 cm apart, the lying one came
        back first, joined the upright one's revived track, and the two numbers swapped (2026-12-10 test 3)."""
        self.gone = [g for g in self.gone if now - g['dropped'] <= self.revive]
        pts = [np.asarray(s['xy'], float) for s in sightings]
        parsed = [D.parse(s['name']) for s in sightings]
        pairs = []
        for i, xy in enumerate(pts):
            reach = self.merge*max(1., sightings[i]['range']/FAR)
            for kind, pool in (('live', self.items), ('gone', self.gone)):
                for k, t in enumerate(pool):
                    d = float(np.linalg.norm(t['xy'] - xy))
                    unsure = sightings[i].get('unsure') or not t.get('sure', 1)
                    if (t['item'] == parsed[i][0] or unsure) and d < reach:
                        pairs.append((d + POSE_COST*(self.pose(t) != parsed[i][2]), i, kind, k))
        took, fed, back, confirmed = set(), set(), {}, []
        for _, i, kind, k in sorted(pairs):
            if i in took or (kind, k) in fed:
                continue
            took.add(i)
            fed.add((kind, k))
            if kind == 'gone':
                back[i] = self.gone[k]
                continue
            t, s, xy = self.items[k], sightings[i], pts[i]
            w = s['conf']/max(s['range'], .3)**2
            t['xy'] = (t['w']*t['xy'] + w*xy)/(t['w'] + w)
            t['w'] += w
            t['hits'] += 1
            t['missed'] = 0
            t['votes'][s['name']] = t['votes'].get(s['name'], 0.) + s['conf']*(UNSURE_VOTE if s.get('unsure') else 1.)
            t['sure'] = t.get('sure', 0) + (not s.get('unsure'))
            t['item'] = D.parse(max(t['votes'], key=t['votes'].get))[0]
            t['range_min'] = min(t['range_min'], s['range'])
            t['last'] = now
            if t['hits'] == self.hits:
                confirmed.append(t)
        old = len(self.items)
        for i, s in enumerate(sightings):
            if i in took and i not in back:
                continue
            g = back.get(i)
            w = s['conf']/max(s['range'], .3)**2
            self.items.append(dict(id=g['id'] if g else self.next_id, revived=g is not None, item=parsed[i][0],
                                   xy=pts[i], w=w, hits=1, missed=0, sure=int(not s.get('unsure')),
                                   votes={s['name']: s['conf']*(UNSURE_VOTE if s.get('unsure') else 1.)},
                                   range_min=s['range'], first=now, last=now))
            self.next_id += g is None
        self.gone = [g for g in self.gone if not any(g is b for b in back.values())]
        dropped = []
        if visible is not None:
            out = []
            for k in range(old):
                t = self.items[k]
                if ('live', k) not in fed and visible(t['xy']):
                    t['missed'] += 1
                    if t['missed'] >= self.misses:
                        out.append(t)
            self.items = [t for t in self.items if t not in out]
            for t in out:
                if t['hits'] >= self.hits:
                    dropped.append(t)
                if t['hits'] >= self.hits or t['revived']:       # a number given back but not confirmed again:
                    self.gone.append(dict(id=t['id'], item=t['item'], xy=t['xy'], votes=dict(t['votes']),
                                          sure=t['sure'], dropped=now))          # keep it, quietly
        ids = lambda ts: {t['id'] for t in ts}         # noqa: E731
        return [r for r in self.rows() if r['id'] in ids(confirmed)], [self.row(t) for t in dropped]

    @staticmethod
    def pose(t):
        return D.parse(max(t['votes'], key=t['votes'].get))[2]

    def row(self, t):
        name = max(t['votes'], key=t['votes'].get)
        item, crushed, pose = D.parse(name)
        return dict(id=t['id'], name=name, item=item, crushed=crushed, pose=pose,
                    xy=[round(float(v), 3) for v in t['xy']], hits=t['hits'], confirmed=t['hits'] >= self.hits,
                    conf=round(t['votes'][name]/t['hits'], 3), range_min=round(t['range_min'], 2), missed=t['missed'],
                    revived=t['revived'], item_sure=t['sure'] > 0,
                    first=round(t['first'], 2), last=round(t['last'], 2))

    def rows(self):
        return [self.row(t) for t in self.items]


def in_view(xy, pose, K, size, T_pi, max_range, margin=12):
    """True when a floor point xy (pose's frame) is where the Pi would see an item's contact line and trust it."""
    _, x, y, yaw = pose[:4]
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = xy[0] - x, xy[1] - y
    b = np.array([c*dx + s*dy, -s*dx + c*dy, 0., 1.])
    if np.linalg.norm(b[:2] - T_pi[:2, 3]) > max_range:
        return False
    p = np.linalg.solve(T_pi, b)
    if p[2] < .05:
        return False
    u, v = K[0]*p[0]/p[2] + K[2], K[1]*p[1]/p[2] + K[3]
    w, h = size
    return margin <= u <= w - margin and 0 <= v <= h - D.BOTTOM_CUT - margin


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--weights', type=Path, default=D.WEIGHTS)
    p.add_argument('--topic', default='/pi_camera/image_raw/compressed')
    p.add_argument('--rate', type=float, default=6., help='frames a second at most (the Pi sends 30)')
    p.add_argument('--conf', type=float, default=D.CONF)
    p.add_argument('--max-range', type=float, default=D.PI_MAX_RANGE)
    p.add_argument('--merge', type=float, default=MERGE)
    p.add_argument('--hits', type=int, default=HITS)
    p.add_argument('--misses', type=int, default=MISSES)
    p.add_argument('--revive', type=float, default=REVIVE)
    p.add_argument('--log', type=Path, help='keep detections.jsonl and the drawn frames that had items (2 a second)')
    p.add_argument('--device', help='cuda:0 / cpu (default: GPU when there is one)')
    args, ros_args = p.parse_known_args()

    import rclpy
    from rclpy.qos import QoSProfile, qos_profile_sensor_data
    from rclpy.time import Time
    from rclpy.duration import Duration
    from sensor_msgs.msg import CameraInfo, CompressedImage
    from std_msgs.msg import String
    from tf2_ros import Buffer, TransformListener
    from visualization_msgs.msg import Marker, MarkerArray

    det = D.Detector(args.weights, device=args.device, conf=args.conf)
    T_pi = D.pi_T()
    from rclpy.signals import SignalHandlerOptions
    # Ctrl+C as KeyboardInterrupt only: rclpy's own handler shut the context down under the TF thread (traceback).
    rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('item_detector')
    tf = Buffer()
    # Its own thread: with spin_thread=False the TF messages wait while step() runs, so a lookup at the frame's
    # stamp always looked into the future and fell back to the latest pose (91 % of frames, 2026-12-10 test).
    # node=None: the listener makes its own node; spinning this node in a second executor hangs spin_once.
    tf_listener = TransformListener(tf, None, spin_thread=True)
    state = dict(msg=None, done=None, K=None, size=None, saved=0.)
    node.create_subscription(CompressedImage, args.topic, lambda m: state.update(msg=m), qos_profile_sensor_data)
    info_topic = args.topic.rsplit('/image_raw', 1)[0] + '/camera_info'
    node.create_subscription(CameraInfo, info_topic, lambda m: state.update(K=tuple(m.k[i] for i in (0, 4, 2, 5)),
                                                                            size=(m.width, m.height)),
                             qos_profile_sensor_data)
    reliable = QoSProfile(depth=5)
    pub_det = node.create_publisher(String, 'item_detector/detections', reliable)
    pub_tracks = node.create_publisher(String, 'item_detector/tracks', reliable)
    pub_img = node.create_publisher(CompressedImage, 'item_detector/image/compressed', qos_profile_sensor_data)
    pub_mark = node.create_publisher(MarkerArray, 'item_detector/markers', reliable)
    tracks = Tracks(args.merge, args.hits, args.misses, args.revive)
    log = None
    if args.log:
        args.log.mkdir(parents=True, exist_ok=True)
        log = (args.log/'detections.jsonl').open('a')
    print(f'탐지 모드: {args.weights} ({det.device}), {args.topic}, 최대 {args.rate:.0f} Hz', flush=True)

    def robot_pose(stamp):
        """(frame, x, y, yaw, at_stamp) of base_footprint at the frame's stamp: map, else odom, else None.
        A frame that is not there costs nothing: no Nav2 (no map) used to cost 2 x 60 ms of waiting every frame."""
        for frame in ('map', 'odom'):
            if not tf.can_transform(frame, 'base_footprint', Time()):
                continue
            for when, wait in ((Time.from_msg(stamp), .04), (Time(), 0.)):
                try:
                    t = tf.lookup_transform(frame, 'base_footprint', when, timeout=Duration(seconds=wait))
                except Exception:        # noqa: BLE001 -- extrapolation (odom comes at ~20 Hz): take the latest
                    continue
                q, tr = t.transform.rotation, t.transform.translation
                return frame, tr.x, tr.y, math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z)), when.nanoseconds > 0
        return None

    def markers(rows, frame):
        arr = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)
        for r in rows:
            c = np.array(D.COLOURS[r['item']])/255.
            for kind in ('body', 'text'):
                m = Marker()
                m.header.frame_id = frame
                m.header.stamp = node.get_clock().now().to_msg()
                m.ns, m.id = kind, r['id']
                m.pose.position.x, m.pose.position.y = r['xy']
                m.pose.orientation.w = 1.
                if kind == 'body':
                    m.type = Marker.CYLINDER
                    m.scale.x = m.scale.y = .07
                    m.scale.z = .05 if r['pose'] == 'lying' else .12
                    m.pose.position.z = m.scale.z/2
                    m.color.r, m.color.g, m.color.b = c
                    m.color.a = 1. if r['confirmed'] else .3
                else:
                    m.type = Marker.TEXT_VIEW_FACING
                    m.pose.position.z = .22
                    m.scale.z = .06
                    m.text = f"#{r['id']} {r['name']} x{r['hits']}"
                    m.color.r = m.color.g = m.color.b = m.color.a = 1.
                arr.markers.append(m)
        return arr

    def step():
        msg = state['msg']
        if msg is None or msg is state['done']:
            return
        state['done'] = msg
        bgr = cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_COLOR)
        if bgr is None:
            return
        rgb = bgr[:, :, ::-1]
        h, w = rgb.shape[:2]
        K = state['K'] if state['K'] and state['size'] == (w, h) else (
            D.PI_K[0]*w/400, D.PI_K[1]*h/300, D.PI_K[2]*w/400, D.PI_K[3]*h/300)
        t0 = time.monotonic()
        found = det.detect(rgb)
        ms = (time.monotonic() - t0)*1000
        pose = robot_pose(msg.header.stamp)
        rows, sightings, notes = [], [], []
        for j, d in enumerate(found):
            fp = D.floor_position(d, K, T_pi)
            fixed = D.fix_pose(d, fp)                    # 'upright' but too low: lying (a pack seen end on)
            if fixed is not d:
                found[j] = d = fixed
                fp = D.floor_position(d, K, T_pi)
            row = dict(name=d['name'], conf=round(d['conf'], 3), box=[round(v, 1) for v in d['box']])
            if 'was' in d:
                row['was'] = d['was']
            note = ''
            if fp is not None:
                row.update(range=round(fp['range'], 3), cut=fp['cut'], base_xy=[round(float(v), 3) for v in fp['xy']],
                           height=round(fp['height'], 3))
                note = f"{fp['range']:.2f}m" + (' cut' if fp['cut'] else '') + (f" ({d['was']})" if 'was' in d else '')
                if pose is not None:
                    _, x, y, yaw, _ = pose
                    c, s = math.cos(yaw), math.sin(yaw)
                    xy = (x + c*fp['xy'][0] - s*fp['xy'][1], y + s*fp['xy'][0] + c*fp['xy'][1])
                    row['xy'] = [round(float(v), 3) for v in xy]
                    if not fp['cut'] and fp['range'] <= args.max_range:
                        sightings.append(dict(xy=xy, name=d['name'], conf=d['conf'], range=fp['range'],
                                              unsure='was' in d))
            rows.append(row)
            notes.append(note)
        now = time.time()
        seen = None
        if pose is not None:
            seen = lambda xy: in_view(xy, pose, K, (w, h), T_pi, args.max_range)     # noqa: E731
        confirmed, dropped = tracks.add(sightings, now, seen)
        clock = time.strftime('%H:%M:%S')
        for r in confirmed:
            print(f"  {clock} + 물품 확인 #{r['id']} {r['name']} ({r['xy'][0]:+.2f}, {r['xy'][1]:+.2f}) {pose[0]}"
                  + (' 다시' if r['revived'] else '') + ('' if r['item_sure'] else ' (누운 건 확실, 종류는 추정)'),
                  flush=True)
        for r in dropped:
            print(f"  {clock} - 물품 안 보임 #{r['id']} {r['name']} ({r['xy'][0]:+.2f}, {r['xy'][1]:+.2f})"
                  + ' (가려진 거면 다시 보일 때 같은 번호)', flush=True)
        frame = pose[0] if pose else 'map'
        out = dict(stamp=msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9, frame=frame, ms=round(ms, 1),
                   robot=[round(float(v), 3) for v in pose[1:4]] if pose else None,
                   pose_at_stamp=bool(pose and pose[4]), found=rows)
        pub_det.publish(String(data=json.dumps(out)))
        table = tracks.rows()
        pub_tracks.publish(String(data=json.dumps(dict(frame=frame, stamp=now, tracks=table))))
        pub_mark.publish(markers(table, frame))
        drawn = D.draw(rgb, found, notes)
        ok, jpg = cv2.imencode('.jpg', drawn[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 80])
        if ok:
            img = CompressedImage()
            img.header = msg.header
            img.format = 'jpeg'
            img.data = jpg.tobytes()
            pub_img.publish(img)
        if log is not None:
            log.write(json.dumps(out) + '\n')
            log.flush()
            if found and now - state['saved'] >= .5:
                state['saved'] = now
                cv2.imwrite(str(args.log/f'{now:.2f}.jpg'), drawn[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 85])

    node.create_timer(1./args.rate, step)
    last_report = time.monotonic()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.1)
            if time.monotonic() - last_report > 10.:
                last_report = time.monotonic()
                conf = [r for r in tracks.rows() if r['confirmed']]
                print(f"  {time.strftime('%H:%M:%S')} 확인된 물품 {len(conf)}개: " + ', '.join(
                    f"#{r['id']} {r['name']} ({r['xy'][0]:+.2f}, {r['xy'][1]:+.2f})" for r in conf), flush=True)
                if state['msg'] is None:
                    print(f'  {args.topic} 영상이 안 옵니다 (Pi에서 tools/pi_camera_node.py 실행 확인)', flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        if log is not None:
            log.close()
            (args.log/'tracks.json').write_text(json.dumps(tracks.rows(), indent=1, ensure_ascii=False))
        tf_listener.executor.shutdown(timeout_sec=1.)      # first, or the process hangs at exit
        tf_listener.dedicated_listener_thread.join(2.)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
