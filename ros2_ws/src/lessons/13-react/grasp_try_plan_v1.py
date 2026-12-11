"""R3 grasp_try plan v1 (Lv3 L3-52 P3/P4 + L3-53 G1~G6, R3_GRASP_TRY_DESIGN.md §10). Model only: no ROS, no device,
no GPU, operational=False. Result wording is always "가능 여부 관찰, 실행 근거 아님". C6 / VLA paths are not used.
Originals (standing_h0_v1, gripper_model_v2, d5_drop_contract_v1, capture_move_plan, capture_limits_v2) are imported or
read, never modified.

Sequence per candidate (design §3, G4):
  capture pose B-left -> (1) j1 1.333 -> 0 sweep -> (2) joint path to the pre-grasp (.06 above, fingers max open)
  -> (3) vertical descent (.005 steps) -> (4) close on the item (contact) -> (5) judge -> (6) lift .02 -> (7) lower .02
  -> (8) open -> (9) vertical raise .06 -> (10) joint path back + j1 0 -> 1.333 sweep.
Checks (pass_m below):
  FCL (nominal URDF arm meshes + 3 measured lidar housings + floor box) at every sample: arm-body, lidar, arm-floor.
  gripper_model_v2 finger hulls (c = 2 mm, pad root -> finger tip) added to the same FCL call as meshes; finger-floor
  also analytically (lowest hull point) under the 27 j2..j4 +-20 tick perturbations at EVERY sample (P4).
  Free item (not held): finger(v2)-item and URDF finger-item >= .003, arm(non-finger)-item >= .010 under the 27
  placement errors (r, lateral +-10 mm, yaw +-10 deg; G3) at every sample of (1)(2)(3)(9)(10); the (3) stop pose
  (= grasp pose, fingers open) additionally under 27 perturbations x 27 placements (G4).
  (4) contact geometry under 27 x 27: pads on the item face (vertical overlap >= half pad width), predicted contact gap
  w_c (at the planned contact x, taper A3) inside the G2 success window -> otherwise the runtime would judge
  "fail -> open" (reported; the nominal case must predict success).
  Held item (6)(7): item-robot (non-finger) >= .010, item-lidar >= .010 (item centred by closing, yaw 0: assumption).
  Static gravity current (capture_move_plan.gravity, + item mass when held) <= 540 mA (60 % of 900).
Stages (python3 grasp_try_plan_v1.py RUN_DIR STAGE): prereg | plan | report
"""
import hashlib, itertools, json, math, subprocess, sys, tempfile, time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
sys.path.insert(0, str(HERE))
import d5_drop_contract_v1 as C1
import gripper_model_v2 as GM
import capture_limits_v2 as CL2

SCHEMA = 'grasp_try_plan_v1'
H0_GRASP = REPO / 'artifacts/standing_h0_v1/grasp.json'
TICK = 2 * math.pi / 4096
PREREG = dict(
    schema=SCHEMA + '_prereg',
    source='Lv3 L3-52 P3/P4 + L3-53 G1~G6 (R3_GRASP_TRY_DESIGN.md §10 over the body)',
    wording='가능 여부 관찰, 실행 근거 아님 (C6 / VLA 경로 안 씀)',
    candidates=dict(source=str(H0_GRASP.relative_to(REPO)),
                    filter='mode vertical, item chocoemong190_50y/_37y, ok, bearing 0 (operator places the item at bearing 0)',
                    note='h0 rows were computed with the old URDF finger model; every check is redone here with gripper_model_v2'),
    capture_pose_logical=list(CL2.B_LEFT_LOGICAL),
    gripper=dict(model='gripper_model_v2', c_m=GM.C_Z2, open='max open (travel 0, tip gap .0725)',
                 urdf_finger_joint='j = .010 + (v2 tip gap - .062) / 2 (URDF inner face 62 mm at .010, 80 at .019), '
                                   'clipped to [-.010, .019]; URDF finger meshes kept for the finger body behind the pad'),
    path=dict(j1_sweep_step_rad=.05, joint_step_max_rad=.05, pregrasp_above_m=.06, descent_step_m=.005,
              lift_m=.02, lift_step_m=.005, orders=['linear', 'wrist_first', 'shoulder_first'],
              order_rule='(2) and (10) use the first order in this list that passes every check; all orders are reported'),
    limits='every sample inside LIM_OMX shrunk by .05 rad; samples of (3)~(9) inside LIM_R6 (floor-grasp command range)',
    pass_m=dict(arm_body=.010, lidar=.010, arm_floor=.010, finger_floor_v2=.010, finger_item_v2=.003, finger_item_urdf=.003,
                arm_item=.010, held_item_robot=.010, held_item_lidar=.010),
    perturbation=dict(joints=['joint2', 'joint3', 'joint4'], ticks=[-20, 0, 20],
                      applies='finger_floor_v2 at every sample; finger_item at the (3) stop pose; (4) contact geometry'),
    placement=dict(r_m=[-.010, 0., .010], lateral_m=[-.010, 0., .010], yaw_deg=[-10., 0., 10.],
                   applies='all free-item samples (1)(2)(3)(9)(10) and (4) contact; yaw about the item vertical axis'),
    contact=dict(pad_face_overlap_min_m=GM.PAD_WIDTH / 2,
                 wc_definition='gap at the planned contact x (nominal innermost pad point over the item) = v2 tip gap '
                               '- 2 x taper x (pad tip - contact x) / pad length (A3); the item may slide sideways while '
                               'both pads close (symmetric gripper)',
                 nominal_must_predict_success=True),
    g2=dict(close_target='item width - .010 at the planned contact x (converted to a tip gap, travel <= TRAVEL_MAX)',
            success='w_c in [width - .006, width + .002] AND a contact event', monitor_period_target_ms=20,
            contact_current_ma=120., stall_ticks=2, stall_n=5, close_max_s=4.0, gripper_current_cap_ma=300.,
            gap_from_tick='linear between the max-open tick read after (2) (= .0725 tip) and the closed tick 2636 '
                          '(0-BV snapshot, = .017 tip); then the A3 taper to the contact x',
            note='runtime values for v13p; free-closing current is not measured -> a false early contact ends as '
                 '"w_c too wide -> open" (safe side)'),
    battery=dict(start_min_v=12.0, run_min_v=11.5),
    current=dict(plan_limit_ma=540., runtime_max_ma=900., item_mass_kg=.25,
                 note='static gravity model (capture_move_plan.gravity); item mass 190 ml drink + pack, unmeasured, rounded up'),
    item_face='chocoemong190_50y: 50 mm between the fingers; _37y: 37 mm between the fingers (operator records which)',
    G3_rule='a candidate passes only if every check passes for ALL 27 placements at +-10 mm / +-10 deg',
    diagnostics=dict(tolerance_scales=[.7, .5, .3],
                     per_axis='each axis alone at +-full, the other two at 0',
                     label='diagnostic only, not a candidate (G3 is +-10 for all three); Lv3 decides'),
    select='passing candidates ranked by min finger_floor_v2 over perturbations (desc), then min finger_item_v2 (desc), '
           'then lower peak current; 0 passing -> no command sheet, report (G6)',
    no_change='results do not change these rules; a change needs a new run folder',
)


def sha(p): return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def prereg_sha(): return hashlib.sha256(json.dumps(PREREG, sort_keys=True).encode()).hexdigest()


def check_run(run):
    p = Path(run) / 'prereg.json'
    if not p.exists(): raise SystemExit('prereg.json missing')
    d = json.loads(p.read_text())
    if (d['prereg_sha256'] != prereg_sha() or d['script_sha256'] != sha(__file__) or d['gripper_v2_sha256'] != sha(GM.__file__)
            or d['h0_grasp_sha256'] != sha(H0_GRASP)):
        raise SystemExit('changed after pre-registration: close this run, open a new one')
    return d


def candidates():
    rows = json.loads(H0_GRASP.read_text())['rows']
    out = [r for r in rows if r['mode'] == 'vertical' and r['item'].startswith('chocoemong190_') and r['ok'] and r['bearing'] == 0.]
    return [dict(item=r['item'], frac=r['frac'], phi=r['phi'], r=r['r'], q_grasp_h0=r['q_grasp']) for r in out]


# ---------------------------------------------------------------- geometry helpers
def lim_ok(q, lims, m=0.):
    return all(lo + m - 1e-9 <= v <= hi - m + 1e-9 for v, (lo, hi) in zip(q, lims))


def urdf_grip(tip_gap):
    return float(min(.019, max(-.010, .010 + (tip_gap - .062) / 2)))


def link5_T(q, grip=.019):
    return C1.tree().transform('link5', C1.pos(q, grip), root='base_footprint')


def hull_tris(pts):
    from scipy.spatial import ConvexHull
    h = ConvexHull(pts)
    return pts[h.simplices]


def mesh_block(name, tris):
    return f'{name} 0 M {len(tris)}\n' + ' '.join(format(float(v), '.17g') for v in tris.reshape(-1)) + '\n'


def finger_blocks(q, travel):
    T = link5_T(q)
    out = []
    for s, nm in ((1, 'v2_finger_left'), (-1, 'v2_finger_right')):
        p = GM.finger_corners(s, travel, GM.C_Z2) @ T[:3, :3].T + T[:3, 3]
        out.append((nm, mesh_block(nm, hull_tris(p))))
    return out


def finger_lowest_z(q, travel):
    return GM.tip_lowest_z(link5_T(q), travel, GM.C_Z2)


def perturbed(q):
    d = [t * TICK for t in PREREG['perturbation']['ticks']]
    for a, b, c in itertools.product(d, d, d):
        yield [q[0], q[1] + a, q[2] + b, q[3] + c]


def placements(scale=1., axes=('r', 'lat', 'yaw')):
    P = PREREG['placement']
    rr = [v * scale if 'r' in axes else 0. for v in P['r_m']]
    ll = [v * scale if 'lat' in axes else 0. for v in P['lateral_m']]
    yy = [v * scale if 'yaw' in axes else 0. for v in P['yaw_deg']]
    return sorted(set(itertools.product(rr, ll, yy)))


def item_world(cand, qg, pl=(0., 0., 0.)):
    """Free item: placed where the nominal grasp pose expects it, then shifted by the placement error (world frame,
    bearing 0 -> r = +x, lateral = +y) and yawed about its own vertical axis."""
    it = C1.PREREG['items'][cand['item']]
    T = C1.ee_T(qg) @ C1.item_local(it, 'standing', cand['phi'], cand['frac'], 0.)
    dr, dl, yaw = pl
    R = C1.rot_z(math.radians(yaw)); T2 = T.copy()
    T2[:3, :3] = R @ T[:3, :3]; T2[:3, 3] = T[:3, 3] + np.array([dr, dl, 0.])
    return it, T2


def floor_block():
    T = np.eye(4); T[2, 3] = -.025
    return ('floor', C1.box_block('floor', [2., 2., .05], T))


ARMN = {'link2', 'link3', 'link4', 'link5', 'wrist_bracket', 'camera_link'}
UFING = {'gripper_left_link', 'gripper_right_link'}
V2F = {'v2_finger_left', 'v2_finger_right'}


def run_fcl(blocks):
    with tempfile.TemporaryDirectory(prefix='p3-gt-') as t:
        p = Path(t) / 'g.txt'; p.write_text(f'{len(blocks)}\n' + ''.join(blocks))
        r = subprocess.run([str(_bin()), str(p)], text=True, capture_output=True, timeout=120, check=True)
    return [(x['a'][0], x['b'][0], x['min_distance_m']) for x in json.loads(r.stdout)['pairs']]


def _bin():
    from capture_limits_fcl import BIN
    return BIN


def full_check(q, travel, item=None, held=False):
    """Every category at one sample. item = (it, T) or None."""
    from capture_limits_fcl import relevant
    tip_gap = GM.TIP_GAP_OPEN - 2 * travel
    keep = C1.robot_text(q, urdf_grip(tip_gap))
    blocks = ['\n'.join(keep[i:i + 2]) + '\n' for i in range(0, len(keep), 2)] + list(C1.lidar_blocks().values())
    blocks += [b for _, b in finger_blocks(q, travel)] + [floor_block()[1]]
    if item is not None: blocks.append(C1.item_block('item', item[0], item[1]))
    cat = {}
    def put(k, d, pr):
        if k not in cat or d < cat[k][0]: cat[k] = (d, pr)
    for a, b, d in run_fcl(blocks):
        s = {a, b}; pr = f'{a}~{b}'
        lid = [n for n in s if n.startswith('lidar')]
        if lid:
            o = next(iter((s - set(lid)) or {lid[0]}))
            if o in ARMN | UFING | V2F or o == 'link1': put('lidar', d, pr)
            elif o == 'item': put('held_item_lidar' if held else 'lidar_item', d, pr)
            continue
        if 'floor' in s:
            o = next(iter(s - {'floor'}))
            if o in V2F: put('finger_floor_v2', d, pr)
            elif o in ARMN | UFING or o == 'link1': put('arm_floor', d, pr)
            continue
        if 'item' in s:
            o = next(iter(s - {'item'}))
            if held:
                if o not in UFING | V2F: put('held_item_robot', d, pr)
            elif o in V2F: put('finger_item_v2', d, pr)
            elif o in UFING: put('finger_item_urdf', d, pr)
            elif o in ARMN: put('arm_item', d, pr)
            continue
        if s & V2F: continue                                   # v2 hulls vs robot: the URDF fingers cover the arm checks
        if relevant(a, b): put('arm_body', d, pr)
    return {k: (round(v[0], 5), v[1]) for k, v in cat.items()}


def arm_blocks(q, travel):
    """Arm links + URDF fingers + v2 finger hulls at one pose (shared by every placement variant of that pose)."""
    tip_gap = GM.TIP_GAP_OPEN - 2 * travel
    keep = C1.robot_text(q, urdf_grip(tip_gap))
    blocks = ['\n'.join(keep[i:i + 2]) + '\n' for i in range(0, len(keep), 2) if keep[i].split()[0] in ARMN | UFING]
    return blocks + [b for _, b in finger_blocks(q, travel)]


def item_check(q, travel, item, arm=None):
    """Placement variants: only arm / fingers vs the item (small FCL call)."""
    blocks = list(arm if arm is not None else arm_blocks(q, travel)) + [C1.item_block('item', item[0], item[1])]
    cat = {}
    for a, b, d in run_fcl(blocks):
        s = {a, b}
        if 'item' not in s: continue
        o = next(iter(s - {'item'}))
        k = 'finger_item_v2' if o in V2F else 'finger_item_urdf' if o in UFING else 'arm_item'
        if k not in cat or d < cat[k][0]: cat[k] = (round(d, 5), f'{a}~{b}')
    return cat


# ---------------------------------------------------------------- (4) contact model (2-D at the pad, link5 x-y)
def item_poly_link5(q, it, T):
    T5 = link5_T(q); Ti = np.linalg.inv(T5) @ T
    c = np.array([[sx * it['b'] / 2, sy * it['a'] / 2, sz * it['h'] / 2, 1.] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
    p = (c @ Ti.T)[:, :3]
    return p


def contact_predict(q, it, T, cand_contact_x):
    """Closing (both fingers symmetric, item free to slide sideways) on the item's vertical faces. Returns the travel at
    double contact, the contact x, w_c at the planned contact x, and the pad / item vertical overlap."""
    p = item_poly_link5(q, it, T)
    # sections of the item (vertical prism in the world) at the pad heights z5 = -w/2, 0, +w/2 (link5): each of the four
    # vertical edges (corner pairs 2k, 2k+1) cut where it spans that height; union of the cuts, densified along the outline
    cuts = []
    for zc in (-GM.PAD_WIDTH / 2, 0., GM.PAD_WIDTH / 2):
        for k in range(4):
            a, b = p[2 * k], p[2 * k + 1]
            if (a[2] - zc) * (b[2] - zc) <= 0 and abs(b[2] - a[2]) > 1e-12:
                t = (zc - a[2]) / (b[2] - a[2]); cuts.append((a + (b - a) * t)[:2])
    if len(cuts) < 3: return dict(contact=False, reason='pad_above_or_below_item')
    xy = np.unique(np.round(np.array(cuts), 6), axis=0)
    from scipy.spatial import ConvexHull
    hv = xy[ConvexHull(xy).vertices]
    pts = []
    for i in range(len(hv)):
        a, b = hv[i], hv[(i + 1) % len(hv)]
        n = max(2, int(np.linalg.norm(b - a) / .0005) + 1)
        pts += [a + (b - a) * t for t in np.linspace(0, 1, n)]
    pts = np.array(pts)
    x0, x1 = GM.pad_x_range(GM.C_Z2)
    inpad = pts[(pts[:, 0] >= x0 - 1e-9) & (pts[:, 0] <= x1 + 1e-9)]
    if len(inpad) == 0: return dict(contact=False, reason='item_not_between_pads')
    def f(t):
        hg = np.array([GM.half_gap(x, t, GM.C_Z2) for x in inpad[:, 0]])
        return np.max(inpad[:, 1] - hg) + np.max(-inpad[:, 1] - hg)
    if f(0.) > 0: return dict(contact=False, reason='item_wider_than_open_gap')
    lo, hi = 0., GM.TRAVEL_MAX
    if f(hi) < 0: return dict(contact=False, reason='closing_range_exhausted')
    for _ in range(60):
        m = (lo + hi) / 2
        lo, hi = (m, hi) if f(m) < 0 else (lo, m)
    t = hi
    hg = np.array([GM.half_gap(x, t, GM.C_Z2) for x in inpad[:, 0]])
    xl = float(inpad[np.argmax(inpad[:, 1] - hg), 0]); xr = float(inpad[np.argmax(-inpad[:, 1] - hg), 0])
    tip_gap = GM.TIP_GAP_OPEN - 2 * t
    wc = tip_gap - 2 * GM.TAPER_PER_SIDE * (x1 - cand_contact_x) / GM.PAD_LEN
    # vertical overlap: pad z range [-w/2, w/2] in link5 vs the item's z range near the contact x (top / bottom faces)
    ztop, zbot = float(p[:, 2].max()), float(p[:, 2].min())
    ov = min(GM.PAD_WIDTH / 2, ztop) - max(-GM.PAD_WIDTH / 2, zbot)
    return dict(contact=True, travel=round(t, 5), tip_gap=round(tip_gap, 5), contact_x=[round(xl, 4), round(xr, 4)],
                wc=round(wc, 5), pad_overlap=round(ov, 5))


# ---------------------------------------------------------------- path construction
def ik_point(cand, qg, dz=0.):
    """Joints for the grasp point raised by dz (vertical), same tool angle, or None."""
    it = C1.PREREG['items'][cand['item']]
    p = C1.ee_T(qg)[:3, 3]
    return C1.ik_ee((p[0], p[1], p[2] + dz), cand['phi'])


def joint_path(qa, qb, order, step):
    """Samples from qa to qb (qa excluded, qb included). order: linear / wrist_first / shoulder_first."""
    stages = {'linear': [(0, 1, 2, 3)], 'wrist_first': [(3,), (0, 1, 2)], 'shoulder_first': [(0, 1, 2), (3,)]}[order]
    out = []; cur = list(qa)
    for js in stages:
        nxt = list(cur)
        for j in js: nxt[j] = qb[j]
        n = max(1, math.ceil(max(abs(nxt[j] - cur[j]) for j in range(4)) / step))
        for i in range(1, n + 1):
            out.append([cur[j] + (nxt[j] - cur[j]) * i / n for j in range(4)])
        cur = nxt
    return [s for k, s in enumerate(out) if k == 0 or s != out[k - 1]]


def build(cand):
    P = PREREG['path']; cap = list(PREREG['capture_pose_logical'])
    qg = C1.ik_ee(tuple(C1.ee_T(cand['q_grasp_h0'])[:3, 3]), cand['phi'])
    if qg is None: return None, 'ik_grasp'
    nd = round(P['pregrasp_above_m'] / P['descent_step_m'])
    desc = []
    for i in range(nd, -1, -1):
        q = ik_point(cand, qg, P['pregrasp_above_m'] * i / nd)
        if q is None: return None, 'ik_descent'
        desc.append(q)
    for a, b in zip(desc, desc[1:]):
        if max(abs(x - y) for x, y in zip(a, b)) > P['joint_step_max_rad']: return None, 'descent_joint_jump'
    nl = round(P['lift_m'] / P['lift_step_m'])
    lift = [ik_point(cand, qg, P['lift_m'] * i / nl) for i in range(1, nl + 1)]
    if any(q is None for q in lift): return None, 'ik_lift'
    n1 = math.ceil(abs(cap[0]) / P['j1_sweep_step_rad'])
    sweep = [[cap[0] * (1 - i / n1)] + cap[1:] for i in range(1, n1 + 1)]
    return dict(qg=qg, desc=desc, lift=lift, sweep=sweep, cap=cap, front=[0.] + cap[1:]), None


# ---------------------------------------------------------------- evaluation
def _gravity_ma(q, held_kg=0., it=None, T=None):
    import capture_move_plan as P1
    tau, cur = P1.gravity(q)
    if held_kg and T is not None:
        tree = C1.tree(); pos = C1.pos(q, .01); com = T[:3, 3]
        for j, child in P1.DOWNSTREAM.items():
            Tc = tree.transform(child, pos, root='base_footprint'); axis = Tc[:3, :3] @ np.array([0., 1., 0.])
            tau[j] += float(np.dot(np.cross(com - Tc[:3, 3], [0., 0., -9.81 * held_kg]), axis))
        cur = {j: P1.I0_MA + abs(t) / P1.KT_NM_PER_A * 1000 for j, t in tau.items()}
    return max(cur.values())


def eval_sample(args):
    """One sample: full FCL (nominal item), perturbed finger-floor, placement item checks, current."""
    cand, phase, q, travel, held, plset = args
    it_n = C1.PREREG['items'][cand['item']]
    qg = cand['_qg']
    if held:
        T = C1.ee_T(q) @ C1.item_local(it_n, 'standing', cand['phi'], cand['frac'], 0.)
        item = (it_n, T)
    else:
        item = item_world(cand, qg)                            # the item stands in front during every free phase
    cat = full_check(q, travel, item, held)
    pert_floor = min(finger_lowest_z(qp, travel) for qp in perturbed(q))
    nom_floor = finger_lowest_z(q, travel)
    pl = []
    if not held:
        arm = arm_blocks(q, travel)
        for p in plset:
            if p == (0., 0., 0.): continue
            c = item_check(q, travel, item_world(cand, qg, p), arm)
            pl.append([list(p), {k: v[0] for k, v in c.items()}, {k: v[1] for k, v in c.items()}])
    cur = _gravity_ma(q, PREREG['current']['item_mass_kg'] if held else 0., it_n, item[1] if held else None)
    return dict(phase=phase, q=[round(v, 5) for v in q], travel=round(travel, 5), held=held, cat=cat,
                finger_floor_analytic=round(nom_floor, 5), finger_floor_pert_min=round(pert_floor, 5),
                placement_all=pl,
                current_ma=round(cur, 1), lim_omx=lim_ok(q, CL2.LIM_OMX, .05), lim_r6=lim_ok(q, __import__('arm_ik').LIM_R6))


def stop_pose_job(args):
    """(3) stop pose and (4) contact under 27 perturbations x 27 placements."""
    cand, qp = args
    qg = cand['_qg']; out = []; arm = arm_blocks(qp, 0.)
    for p in placements():
        it, T = item_world(cand, qg, p)
        c = item_check(qp, 0., (it, T), arm)
        k = contact_predict(qp, it, T, cand['_contact_x'])
        out.append(dict(placement=list(p), item=c, contact=k))
    return dict(q=[round(v, 5) for v in qp], rows=out)


def planned_contact_x(cand, qg):
    it, T = item_world(cand, qg)
    p = item_poly_link5(qg, it, T)
    x0, x1 = GM.pad_x_range(GM.C_Z2)
    return float(max(x0, min(x1, p[:, 0].min())))


def judge(rows, which):
    pm = PREREG['pass_m']; fails = []
    for r in rows:
        c = r['cat']
        for k in ('arm_body', 'lidar', 'arm_floor', 'finger_floor_v2'):
            if k in c and c[k][0] < pm[k]: fails.append((r['phase'], k, c[k]))
        if r['finger_floor_analytic'] < pm['finger_floor_v2']: fails.append((r['phase'], 'finger_floor_analytic', r['finger_floor_analytic']))
        if r['finger_floor_pert_min'] < pm['finger_floor_v2']: fails.append((r['phase'], 'finger_floor_pert', r['finger_floor_pert_min']))
        if r['held']:
            for k in ('held_item_robot', 'held_item_lidar'):
                if k in c and c[k][0] < pm[k]: fails.append((r['phase'], k, c[k]))
        else:
            for k in ('finger_item_v2', 'finger_item_urdf', 'arm_item'):
                if k in c and c[k][0] < pm[k]: fails.append((r['phase'], k, c[k]))
        if r['current_ma'] > PREREG['current']['plan_limit_ma']: fails.append((r['phase'], 'current', r['current_ma']))
        if not r['lim_omx']: fails.append((r['phase'], 'lim_omx', r['q']))
        if r['phase'] in ('descent', 'grasp', 'lift', 'lower', 'raise') and not r['lim_r6']: fails.append((r['phase'], 'lim_r6', r['q']))
    return fails


def stage_plan(run, workers=22):
    check_run(run); R = Path(run); t0 = time.time(); P = PREREG['path']
    cands = candidates(); built = []
    for i, c in enumerate(cands):
        b, why = build(c)
        c = dict(c, id=f"{c['item']}|f{c['frac']}|phi{c['phi']}|r{c['r']}")
        if b is None: built.append((c, None, why)); continue
        c['_qg'] = b['qg']; c['_contact_x'] = planned_contact_x(c, b['qg'])
        built.append((c, b, None))
    plall = placements()
    jobs = []
    for c, b, why in built:
        if b is None: continue
        pre = b['desc'][0]
        seg = [('sweep_out', q, 0., False) for q in b['sweep']]
        for o in P['orders']:
            seg += [(f'approach:{o}', q, 0., False) for q in joint_path(b['front'], pre, o, P['joint_step_max_rad'])]
            seg += [(f'return:{o}', q, 0., False) for q in joint_path(pre, b['front'], o, P['joint_step_max_rad'])]
        seg += [('descent', q, 0., False) for q in b['desc'][1:-1]] + [('grasp', b['desc'][-1], 0., False)]
        ct = contact_predict(b['qg'], *item_world(c, b['qg']), c['_contact_x'])
        tc = ct.get('travel', 0.)
        seg += [('closed', b['qg'], tc, True)] + [('lift', q, tc, True) for q in b['lift']]
        seg += [('lower', q, tc, True) for q in b['lift'][::-1][1:]] + [('released', b['qg'], 0., False)]
        seg += [('raise', q, 0., False) for q in b['desc'][::-1][1:]]
        seg += [('sweep_back', q, 0., False) for q in b['sweep'][::-1][1:] + [b['cap']]]
        c['_nominal_contact'] = ct
        for ph, q, tr, held in seg: jobs.append((c, ph, q, tr, held, plall))
    stop_jobs = [(c, qp) for c, b, _ in built if b for qp in perturbed(b['qg'])]
    print('candidates', len(cands), 'samples', len(jobs), 'stop-pose jobs', len(stop_jobs), flush=True)
    with ProcessPoolExecutor(workers) as ex:
        rows = list(ex.map(eval_sample, jobs, chunksize=2))
        srows = list(ex.map(stop_pose_job, stop_jobs, chunksize=1))
    res = []; k = 0; ks = 0
    for c, b, why in built:
        pub = {x: c[x] for x in c if not x.startswith('_')}
        if b is None: res.append(dict(cand=pub, ok=False, reason=why)); continue
        mine = [r for (cc, *_), r in zip(jobs, rows) if cc is c]
        stops = [r for (cc, _), r in zip(stop_jobs, srows) if cc is c]
        res.append(dict(cand=pub, q_grasp=[round(v, 5) for v in b['qg']], contact_x=round(c['_contact_x'], 5),
                        nominal_contact=c['_nominal_contact'], samples=mine, stop_pose=stops))
    out = dict(schema=SCHEMA + '_plan', script_sha256=sha(__file__), prereg_sha256=prereg_sha(), operational=False,
               wording=PREREG['wording'], elapsed_s=round(time.time() - t0, 1), results=res)
    (R / 'plan.json').write_text(json.dumps(out))
    print('elapsed', round(time.time() - t0), flush=True)


# ---------------------------------------------------------------- report / select
def _stop_fails(stops, scale=1., axes=('r', 'lat', 'yaw'), width=None):
    pm = PREREG['pass_m']; ok_pl = {tuple(round(v, 6) for v in p) for p in placements(scale, axes)}
    f = []; wcs = []
    for s in stops:
        for r in s['rows']:
            if tuple(round(v, 6) for v in r['placement']) not in ok_pl: continue
            for k in ('finger_item_v2', 'finger_item_urdf', 'arm_item'):
                v = r['item'].get(k)
                if v and v[0] < pm[k]: f.append(('stop_pose', k, v[0], r['placement'], s['q']))
            c = r['contact']
            if not c.get('contact'): f.append(('contact', c.get('reason'), None, r['placement'], s['q'])); continue
            if c['pad_overlap'] < PREREG['contact']['pad_face_overlap_min_m']:
                f.append(('contact', 'pad_overlap', c['pad_overlap'], r['placement'], s['q']))
            wcs.append(c['wc'])
    return f, wcs


def _path_fails(r, order, scale=1., axes=('r', 'lat', 'yaw')):
    keep = [s for s in r['samples'] if ':' not in s['phase'] or s['phase'].split(':')[1] == order]
    fails = judge(keep, None)
    pm = PREREG['pass_m']; ok_pl = {tuple(round(v, 6) for v in p) for p in placements(scale, axes)}
    for s in keep:
        for p, mins, pairs in s['placement_all']:
            if tuple(round(v, 6) for v in p) not in ok_pl: continue
            for k, v in mins.items():
                if v < pm[k]: fails.append((s['phase'], k + '_placement', v, pairs[k], p))
    return fails


def stage_report(run):
    check_run(run); R = Path(run); d = json.loads((R / 'plan.json').read_text())
    summ = []
    for r in d['results']:
        if 'samples' not in r: summ.append(dict(id=r['cand'].get('id'), ok=False, reason=r['reason'])); continue
        w = .050 if r['cand']['item'].endswith('50y') else .037
        per_order = {}
        for o in PREREG['path']['orders']:
            per_order[o] = _path_fails(r, o)
        order = next((o for o in PREREG['path']['orders'] if not per_order[o]), None)
        sf, wcs = _stop_fails(r['stop_pose'])
        nom = r['nominal_contact']; win = (w - .006, w + .002)
        nom_ok = bool(nom.get('contact')) and win[0] - 1e-9 <= nom['wc'] <= win[1] + 1e-9
        ok = order is not None and not sf and nom_ok
        mins = {}
        for s in r['samples']:
            for k, v in s['cat'].items(): mins[k] = min(mins.get(k, 9), v[0])
            mins['finger_floor_pert'] = min(mins.get('finger_floor_pert', 9), s['finger_floor_pert_min'])
            for p, m, _ in s['placement_all']:
                for k, v in m.items(): mins[k + '_placement'] = min(mins.get(k + '_placement', 9), v)
        diag = {}
        for sc in PREREG['diagnostics']['tolerance_scales']:
            o2 = next((o for o in PREREG['path']['orders'] if not _path_fails(r, o, sc)), None)
            f2, _ = _stop_fails(r['stop_pose'], sc)
            diag[f'scale_{sc}'] = dict(path_order=o2, stop_fails=len(f2), pass_=o2 is not None and not f2 and nom_ok)
        for ax in ('r', 'lat', 'yaw'):
            o2 = next((o for o in PREREG['path']['orders'] if not _path_fails(r, o, 1., (ax,))), None)
            f2, _ = _stop_fails(r['stop_pose'], 1., (ax,))
            diag[f'axis_{ax}_only'] = dict(path_order=o2, stop_fails=len(f2), first=f2[:2], pass_=o2 is not None and not f2 and nom_ok)
        def cnt(fs):
            c = {}
            for x in fs: c[x[1]] = c.get(x[1], 0) + 1
            return c
        summ.append(dict(id=r['cand']['id'], ok=ok, path_order=order, nominal_contact=nom, wc_window=[round(v, 4) for v in win],
                         nominal_predicts_success=nom_ok, stop_pose_fail_counts=cnt(sf),
                         path_fail_counts={o: cnt(f) for o, f in per_order.items()},
                         path_first_fails={o: f[:3] for o, f in per_order.items()},
                         wc_range_over_pert_x_place=[min(wcs), max(wcs)] if wcs else None,
                         minima=mins, peak_current_ma=max(s['current_ma'] for s in r['samples']), diagnostics=diag))
    passing = sorted([s for s in summ if s['ok']], key=lambda s: (-s['minima'].get('finger_floor_pert', 0),
                                                                 -s['minima'].get('finger_item_v2_placement', 0), s['peak_current_ma']))
    out = dict(schema=SCHEMA + '_report', wording=PREREG['wording'], operational=False, n_candidates=len(summ),
               n_passing=len(passing), chosen=passing[0]['id'] if passing else None,
               decision='no command sheet (G6), report to Lv3' if not passing else 'candidate found -> v13p code/mock -> Lv3 + ToCodex',
               summary=summ)
    (R / 'report.json').write_text(json.dumps(out, indent=1))
    print(json.dumps(dict(n=len(summ), passing=len(passing), chosen=out['chosen']), indent=1))
    for s in summ:
        print(s['id'], 'ok' if s.get('ok') else 'FAIL', s.get('path_order'), s.get('stop_pose_fail_counts'),
              {o: v for o, v in (s.get('path_fail_counts') or {}).items()}, s.get('nominal_contact', {}).get('wc'),
              {k: v['pass_'] for k, v in (s.get('diagnostics') or {}).items()})


def stage_prereg(run):
    run = Path(run)
    if run.exists(): raise SystemExit('run folder exists')
    run.mkdir(parents=True)
    import arm_ik
    from capture_limits_fcl import URDF, BIN
    import capture_move_plan as P1
    rec = dict(PREREG, prereg_sha256=prereg_sha(), script_sha256=sha(__file__), gripper_v2_sha256=sha(GM.__file__),
               h0_grasp_sha256=sha(H0_GRASP), d5v1_sha256=sha(C1.__file__), capture_limits_v2_sha256=sha(CL2.__file__),
               capture_move_plan_sha256=sha(P1.__file__), urdf_sha256=sha(URDF), fcl_binary_sha256=sha(BIN),
               lim_r6=arm_ik.LIM_R6, lim_omx=CL2.LIM_OMX, candidate_list=candidates(),
               written_unix=time.time(), operational=False)
    (run / 'prereg.json').write_text(json.dumps(rec, indent=1)); print('prereg', rec['prereg_sha256'][:12], 'candidates', len(rec['candidate_list']))


if __name__ == '__main__':
    run, stage = sys.argv[1], sys.argv[2]
    dict(prereg=stage_prereg, plan=stage_plan, report=stage_report)[stage](run)
