#!/usr/bin/env python3
"""Window for detection mode (learning/detect_node.py): the drawn Pi frame, a top view of the tracks around the
robot and the track list. System python3 (its OpenCV has a GUI; the detector venv's has none).

  tools/real_mission.sh detect          # opens this window too (NOVIEW=1 to leave it out)
  tools/real_mission.sh view            # the window alone, for a detect node already running

Left: /item_detector/image/compressed at 2x. Right, top: the robot seen from above (forward = up, 1.2 m to the
top edge), the Pi's trusted range (0.85 m) as an arc, each track a dot with its number; filled = confirmed, ring
= not yet, grey = item type guessed from its height only. Right, bottom: the confirmed tracks and the last +/-
events. q or Esc closes the window (the detect node keeps running).
"""
import json
import math
import sys
import time

import cv2
import numpy as np

sys.path.append('/usr/lib/python3/dist-packages')

SCALE = 2
PANEL_W = 360
TOP_M = 1.2                      # m from the robot to the top edge of the top view
COLOURS = {'can_slim': (40, 40, 230), 'paper_pack': (40, 200, 240), 'pet_bottle': (230, 160, 60)}   # BGR
MAX_RANGE = .85


def main():
    import rclpy
    from rclpy.qos import QoSProfile, qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage
    from std_msgs.msg import String

    rclpy.init()
    node = rclpy.create_node('item_detector_view')
    st = dict(img=None, tracks=[], robot=None, events=[], known={}, t_img=0.)

    def on_img(m):
        st['img'] = cv2.imdecode(np.frombuffer(bytes(m.data), np.uint8), cv2.IMREAD_COLOR)
        st['t_img'] = time.monotonic()

    def on_tracks(m):
        rows = json.loads(m.data)['tracks']
        now = {r['id']: r for r in rows if r['confirmed']}
        clock = time.strftime('%H:%M:%S')
        for i, r in now.items():
            if i not in st['known']:
                st['events'].append((clock, f"+ #{i} {r['name']}" + (' again' if r.get('revived') else '')))
        for i, r in st['known'].items():
            if i not in now:
                st['events'].append((clock, f"- #{i} {r['name']}"))
        st['events'] = st['events'][-6:]
        st['known'], st['tracks'] = now, rows

    def on_det(m):
        st['robot'] = json.loads(m.data).get('robot')

    node.create_subscription(CompressedImage, 'item_detector/image/compressed', on_img, qos_profile_sensor_data)
    node.create_subscription(String, 'item_detector/tracks', on_tracks, QoSProfile(depth=5))
    node.create_subscription(String, 'item_detector/detections', on_det, QoSProfile(depth=5))
    cv2.namedWindow('detect', cv2.WINDOW_AUTOSIZE)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.03)
            frame = draw(st)
            cv2.imshow('detect', frame)
            k = cv2.waitKey(1) & 0xff
            if k in (ord('q'), 27) or cv2.getWindowProperty('detect', cv2.WND_PROP_VISIBLE) < 1:
                break
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()


def draw(st):
    h, w = 300*SCALE, 400*SCALE
    left = np.zeros((h, w, 3), np.uint8)
    if st['img'] is not None:
        left = cv2.resize(st['img'], (w, h), interpolation=cv2.INTER_LINEAR)
        age = time.monotonic() - st['t_img']
        if age > 2.:
            cv2.putText(left, f'no new frame for {age:.0f} s', (10, 30), 0, .8, (0, 0, 255), 2)
    else:
        cv2.putText(left, 'waiting for /item_detector/image/compressed', (10, 30), 0, .7, (0, 0, 255), 2)
    panel = np.full((h, PANEL_W, 3), 30, np.uint8)
    top_h = PANEL_W
    full, panel = panel, panel[:top_h]           # the top view first, on its own part of the panel
    px = (top_h - 30)/TOP_M                    # pixels per metre: TOP_M fits the top view
    ox, oy = PANEL_W//2, top_h - 15            # robot (base_footprint) on the panel
    for r_m in (.25, .5, .75, 1.):
        cv2.circle(panel, (ox, oy), int(r_m*px), (60, 60, 60), 1)
        cv2.putText(panel, f'{r_m:g}', (ox + 3, oy - int(r_m*px) - 2), 0, .35, (110, 110, 110), 1)
    # the Pi sees +-31 deg (fx 331 at 400 px); trusted to MAX_RANGE
    cv2.ellipse(panel, (ox, oy), (int(MAX_RANGE*px), int(MAX_RANGE*px)), 0, 180 + 59, 360 - 59, (0, 140, 0), 1)
    cv2.line(panel, (ox, oy), (int(ox - math.sin(math.radians(31))*MAX_RANGE*px),
                               int(oy - math.cos(math.radians(31))*MAX_RANGE*px)), (0, 100, 0), 1)
    cv2.line(panel, (ox, oy), (int(ox + math.sin(math.radians(31))*MAX_RANGE*px),
                               int(oy - math.cos(math.radians(31))*MAX_RANGE*px)), (0, 100, 0), 1)
    cv2.rectangle(panel, (ox - 14, oy - 10), (ox + 14, oy + 12), (200, 200, 200), 1)
    cv2.line(panel, (ox, oy - 10), (ox, oy - 22), (200, 200, 200), 1)
    if st['robot']:
        x, y, yaw = st['robot']
        c, s = math.cos(yaw), math.sin(yaw)
        for r in st['tracks']:
            dx, dy = r['xy'][0] - x, r['xy'][1] - y
            fx, ly = c*dx + s*dy, -s*dx + c*dy          # forward, left in the robot frame
            p = (int(ox - ly*px), int(oy - fx*px))
            col = COLOURS.get(r['item'], (200, 200, 200)) if r.get('item_sure', True) else (150, 150, 150)
            if r['confirmed']:
                cv2.circle(panel, p, 7, col, -1)
                if r['pose'] == 'lying':
                    cv2.line(panel, (p[0] - 9, p[1]), (p[0] + 9, p[1]), (255, 255, 255), 2)
            else:
                cv2.circle(panel, p, 6, col, 1)
            cv2.putText(panel, str(r['id']), (p[0] + 9, p[1] + 4), 0, .45, (255, 255, 255), 1)
    else:
        cv2.putText(panel, 'no robot pose yet', (10, 20), 0, .5, (0, 0, 255), 1)
    panel = full
    cv2.line(panel, (0, top_h), (PANEL_W, top_h), (90, 90, 90), 1)
    yy = top_h + 18
    cv2.putText(panel, f"confirmed {len(st['known'])}", (8, yy), 0, .55, (255, 255, 255), 1)
    for r in sorted(st['known'].values(), key=lambda r: r['id'])[:8]:
        yy += 20
        guess = '' if r.get('item_sure', True) else ' (type?)'
        cv2.putText(panel, f"#{r['id']} {r['name']}{guess} x{r['hits']}", (8, yy), 0, .45,
                    COLOURS.get(r['item'], (200, 200, 200)) if not guess else (170, 170, 170), 1)
    yy = h - 8 - 18*len(st['events'])
    for clock, text in st['events']:
        cv2.putText(panel, f'{clock} {text}', (8, yy), 0, .42, (0, 220, 0) if text[0] == '+' else (80, 80, 255), 1)
        yy += 18
    return np.hstack([left, panel])


if __name__ == '__main__':
    main()
