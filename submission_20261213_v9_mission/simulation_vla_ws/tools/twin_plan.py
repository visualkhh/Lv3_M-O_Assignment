"""Twin of a real run: where the base, arm and item were, moved into the sim arena (no Isaac imports).

Input: a real run folder (~/waffle_mpx/real_runs/combo-HHMMSS) with
  dock/dock.jsonl   precise_dock records; the last 'docked' record has the base pose at the handoff ('pose': x, y, yaw)
                    and the item measured from depth ('est': origin, axis, length, pose, height, yaw)
  v11/trace.jsonl   ros_student rows: 'time' (s), 'image', 'state' = [odom v, odom w, j1, j2 (sim, +d2), j3, j4, grip]

The base is not logged during the student run; its pose is the handoff pose plus the integrated odometry twist.
The twin keeps the base and arm relative to the item: the item centre goes to `item_at` in the sim arena and the base
heading at the handoff to `heading`.
"""
import json
import math
from pathlib import Path

import numpy as np

# Item sizes as in tools/build_usd.py (bottom-centre origins; lying = pitch 90 deg about Y, top towards +yaw).
LENGTH = {'can_slim': .133, 'pet_bottle': .173, 'paper_pack': .120}
REST = {'can_slim': .02625, 'pet_bottle': .0244}        # lying: axis height above the floor (PET rests on a face)
PACK_XY = (.048, .034)                                    # carton X, Y (lying: roll 0 -> X vertical, roll 90 -> Y)


def load_run(run):
    run = Path(run)
    dock = [json.loads(line) for line in open(run/'dock/dock.jsonl')]
    docked = [r for r in dock if r.get('tag') == 'docked']
    if not docked:
        raise ValueError(f'{run}: no docked record in dock/dock.jsonl')
    est = next((r['est'] for r in reversed(dock) if r.get('est')), None)
    if est is None:
        raise ValueError(f'{run}: no item estimate in dock/dock.jsonl')
    rows = [json.loads(line) for line in open(run/'v11/trace.jsonl')]
    return dict(run=run, docked=docked[-1], est=est, rows=rows)


def base_track(start, rows):
    """Base (x, y, yaw) at each row: start pose plus the odometry twist state[0:2] integrated over 'time'."""
    x, y, th = map(float, start)
    out, last = [], None
    for r in rows:
        t = float(r['time'])
        if last is not None:
            dt = min(max(t - last[0], 0.), .5)
            v, w = last[1]
            th_mid = th + w*dt/2
            x += v*dt*math.cos(th_mid); y += v*dt*math.sin(th_mid); th += w*dt
        last = (t, (float(r['state'][0]), float(r['state'][1])))
        out.append((x, y, th))
    return out


def item_real(est, item, flip=False):
    """Item in the real frame: centre (x, y), unit axis (top direction when lying, long side when upright), pose."""
    origin = np.asarray(est['origin'], float)[:2]
    if est['pose'] == 'lying':
        axis = np.asarray(est['axis'], float)[:2]
        axis = axis/np.linalg.norm(axis)
        centre = origin + est['length']/2*axis
        if flip:
            axis = -axis
    else:
        centre = origin
        axis = np.array([math.cos(est['yaw']), math.sin(est['yaw'])])
    return centre, axis


def to_sim(xy_yaw, real_centre, sim_centre, turn):
    """Real (x, y, yaw) -> sim: rotate by `turn` about the item centre, then move the centre to sim_centre."""
    c, s = math.cos(turn), math.sin(turn)
    d = np.asarray(xy_yaw[:2], float) - real_centre
    xy = np.asarray(sim_centre, float) + np.array([c*d[0] - s*d[1], s*d[0] + c*d[1]])
    return float(xy[0]), float(xy[1]), float(xy_yaw[2] + turn)


def item_record(item, est, centre, axis):
    """draw_round-style record (x_m, y_m, z_m, roll_deg, pitch_deg, yaw_deg) for project3_teacher.item_pose."""
    yaw = math.atan2(axis[1], axis[0])
    if est['pose'] == 'lying':
        length = LENGTH[item]
        bottom = np.asarray(centre) - length/2*np.asarray(axis)
        if item == 'paper_pack':
            roll = 0. if est.get('height', 0.) > (PACK_XY[0] + PACK_XY[1])/2 else 90.
            rest = (PACK_XY[0] if roll == 0. else PACK_XY[1])/2
        else:
            roll, rest = 0., REST[item]
        return dict(item=item, pose='lying', x_m=float(bottom[0]), y_m=float(bottom[1]), z_m=rest + .0005,
                    roll_deg=roll, pitch_deg=90., yaw_deg=math.degrees(yaw))
    return dict(item=item, pose='upright', x_m=float(centre[0]), y_m=float(centre[1]), z_m=0.,
                roll_deg=0., pitch_deg=0., yaw_deg=math.degrees(yaw))


def plan(run, item_at=(1.2, 1.0), heading=0., flip=False, every=5, frames=None):
    """Everything the renderer needs: the sim item record and, per chosen row, the base pose and joints."""
    rec = load_run(run)
    item = rec['docked']['item']
    start = rec['docked']['pose']
    real_c, real_axis = item_real(rec['est'], item, flip)
    turn = heading - float(start[2])
    _, _, axis_yaw = to_sim((0., 0., math.atan2(real_axis[1], real_axis[0])), real_c, item_at, turn)
    sim_axis = np.array([math.cos(axis_yaw), math.sin(axis_yaw)])
    track = base_track(start, rec['rows'])
    picks = sorted(set(frames)) if frames else list(range(0, len(rec['rows']), max(1, every)))
    out = []
    for k in picks:
        if not 0 <= k < len(rec['rows']):
            continue
        r = rec['rows'][k]
        state = [float(v) for v in r['state']]
        out.append(dict(row=k, image=r['image'], time=float(r['time']), state=state,
                        base_real=list(track[k]), base=list(to_sim(track[k], real_c, item_at, turn)),
                        joints=state[2:6], grip=state[6]))
    return dict(run=str(rec['run']), item=item, pose=rec['est']['pose'], flip=flip, instruction=rec['docked'].get('instruction'),
                item_real=dict(centre=real_c.tolist(), axis=real_axis.tolist()),
                item_record=item_record(item, rec['est'], np.asarray(item_at, float), sim_axis),
                item_at=list(item_at), heading=heading, turn=turn, frames=out)
