#!/usr/bin/env python3
"""BIN-V2-01 C4: search_spin --bin 운반 물품 FCL (PC 모형만, 실물 0).

Lv3 C4: URDF 4f86395c(+Pi 카메라 실측 자세 PI_MEASURED), 라이다 75/83/91 mm, Pi 기판 포함.
세운 물품 3종(콜라 .133·포켓볼 .170·초코에몽 .118)을 end_effector_link에 붙은 원통으로 넣는다.
  원통: 반지름 = search_spin ITEM_HALF_W(초코에몽은 상자 반대각선 .031이라 상자를 감쌈, 포켓볼은 몸통 반폭 — 뚜껑보다 넓어 보수적),
        길이 = 물품 높이, 잡을 때 수직(잡은 패드 중심 = 꼭대기 −.012, 패드 = end_effector + .009 도구축).
  운반 중 물품 기울기 = 운반 각 − 잡은 각(물품은 그리퍼에 고정이라 함께 기울어짐).
검사 경로(search_spin 06ca8f5d와 같은 IK·순서, 관절 직선 보간):
  A 잡기 jg → 들기 jl, B 들기 jl → 운반 jc(put_back은 같은 경로 거꾸로),
  C 운반 jc → 팔 뻗기(x +.01~+.04, y 0·±.04, ik_near ±.40) — 그리고 정지 자세만 +.05~+.12(제한값 정하기용, y 0),
  D 놓은 뒤(물품 없음, 그리퍼 .018) 놓은 자세 → +.06(ik_near ±.20), E +.06 → 정면 시작 자세(FRONT_REF, go_home).
판정(각 라이다 변형): 팔 링크·물품 ↔ 차체(base_link·바퀴·캐스터·link1)·라이다(base_scan)·Pi 기판 ≥ .010,
  팔·물품 ↔ 바닥 ≥ .010(A 경로의 물품~바닥은 들어 올리는 중이라 참고만). 물품 ↔ 팔 링크(D435 등)는 참고 기록.
잡는 x: .30(기본 --grasp-x)·.33·.36(Pi가 일찍 멈춘 경우), y: 0·±.03.
v1.1(12-09): 관절로 붙은 이웃 쌍 제외(v1은 link1~link2 11 mm가 최소로 나와 진짜 최소를 가림)·쌍별 최소 저장·--urdf old|new·놓은 뒤 ±.40.
사용: python3 bin_carry_fcl_v1.py <새 out_dir> --urdf new|old [--workers 8]   (무거우면 systemd-run MemoryMax 4G 안에서)
"""
import argparse, ast, json, math, subprocess, sys, tempfile, time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE / 'demo_nav_pick_test_20261207/pi'))
import urdf20261209_fcl_recheck as R              # noqa: E402
import arm_ik                                     # noqa: E402
from camera_surface_audit import export_geometry  # noqa: E402
from nominal_urdf_fk import Tree                  # noqa: E402
import gripper_map as GM                          # noqa: E402

F, P1 = R.F, R.P1
REPO = R.REPO
SS_SRC = HERE / 'demo_nav_pick_test_20261207/pi/search_spin.py'
FLOOR_Z = -(.010 + .091)                          # link1 기준 바닥(search_spin floor tf와 같은 값, 시험과 같음)
PAD = .009                                        # arm_ik TOOL .135 − end_effector .126
ITEMS = ('coke250', 'pokeball_soda220_label', 'chocoemong190_choco')
GX = (.30, .33, .36)
GY = (-.03, 0., .03)
EXT_XS = (.01, .02, .03, .04)
EXT_YS = (-.04, 0., .04)
EXT_STATIC = (.05, .06, .08, .10, .12)
N_SEG = 12
MIN_CLEAR = .010
BODY = {'base_link', 'base_scan', 'pi_camera_board', 'wheel_left_link', 'wheel_right_link',
        'caster_back_right_link', 'caster_back_left_link', 'link1'}
ARM = set(F.ARM) | {'carried_item'}
ITEM_HOLD = {'gripper_left_link', 'gripper_right_link', 'link5'}


def load_ss():
    """search_spin 모듈 수준 상수·순수 함수(시험과 같은 방식, ROS 없이)."""
    tree = ast.parse(SS_SRC.read_text()); M = {'math': math, 'np': np}
    for n in tree.body:
        if isinstance(n, (ast.Assign, ast.FunctionDef)) and not (isinstance(n, ast.FunctionDef) and n.name == 'main'):
            try:
                exec(compile(ast.Module([n], []), str(SS_SRC), 'exec'), M)
            except Exception:
                pass
    return M


def ik_near(x, y, z, phi, dphi=0.40, step=0.05):
    """search_spin main() 안 ik_near와 같은 식."""
    for o in [0.0] + [s_ * k * step for k in range(1, int(round(dphi / step)) + 1) for s_ in (1, -1)]:
        j = arm_ik.ik_phi(x, y, z, phi + o)
        if j is not None:
            return j, phi + o
    return None, None


def item_urdf(src, dst, r, h, phi):
    """src URDF에 carried_item(원통)을 end_effector_link 고정 자식으로 붙인다. 잡을 때(도구 각 phi) 물품 수직."""
    c = .012 - h / 2                              # 패드 중심 → 물품 중심(세계 z)
    x = PAD - c * math.sin(phi); z = c * math.cos(phi)
    s = Path(src).read_text()
    add = (f'  <joint name="carried_item_joint" type="fixed">\n    <parent link="end_effector_link"/>\n'
           f'    <child link="carried_item"/>\n    <origin rpy="0 0 0" xyz="0 0 0"/>\n  </joint>\n'
           f'  <link name="carried_item">\n    <collision>\n      <origin rpy="0 {-phi:.6f} 0" xyz="{x:.6f} 0 {z:.6f}"/>\n'
           f'      <geometry>\n        <cylinder length="{h}" radius="{r}"/>\n      </geometry>\n    </collision>\n  </link>\n')
    assert s.count('</robot>') == 1
    Path(dst).write_text(s.replace('</robot>', add + '</robot>'))
    return dst


def lerp(a, b, n=N_SEG):
    return [[x + (y - x) * k / n for x, y in zip(a, b)] for k in range(n + 1)]


def fcl_pairs(args):
    """(urdf, q, grip) → {쌍: 최소 거리(m), −1 = 접촉}."""
    urdf, q, grip = args
    data, _ = export_geometry(str(urdf), str(REPO), list(q), grip)
    n, rest = data.split('\n', 1)
    data = f'{int(n) + 1}\n{rest}{P1.FLOOR}'
    with tempfile.TemporaryDirectory(prefix='p3-bincarry-') as t:
        p = Path(t) / 'g.txt'; p.write_text(data)
        r = subprocess.run([str(F.BIN), str(p)], text=True, capture_output=True, timeout=60, check=True)
    out = {}
    for x in json.loads(r.stdout)['pairs']:
        a, b = x['a'][0], x['b'][0]
        if a == b:
            continue
        k = '~'.join(sorted((a, b))); out[k] = min(out.get(k, 9.), x['min_distance_m'])
    return out


def classify(pairs, item_floor_check=True):
    """판정 쌍(차체·라이다·Pi·바닥)과 참고 쌍(물품~팔)."""
    crit, info = {}, {}
    for k, d in pairs.items():
        a, b = k.split('~')
        if 'carried_item' in (a, b):
            o = b if a == 'carried_item' else a
            if o in ITEM_HOLD:
                continue
            if o in BODY or (o == 'floor' and item_floor_check):
                crit[k] = d
            elif o == 'floor':
                info[k] = d
            else:
                info[k] = d
        elif ((a in ARM and b in BODY) or (b in ARM and a in BODY)) and F.relevant(a, b):   # v1 결함 수정: 관절로 붙은 이웃(link1~link2 등) 제외
            crit[k] = d
        elif 'floor' in (a, b) and (a in ARM or b in ARM):
            crit[k] = d
    return crit, info


def summarize(rows):
    """rows: [(label, q, crit, info)] → 최솟값·최악 쌍·미달 수."""
    best = (9., None, None); bad = []; ibest = (9., None, None); pm = {}
    for lab, q, crit, info in rows:
        for kk, d in list(crit.items()) + list(info.items()):
            pm[kk] = min(pm.get(kk, 9.), d)
        if crit:
            k = min(crit, key=crit.get)
            if crit[k] < best[0]:
                best = (crit[k], k, lab)
            for kk, d in crit.items():
                if d < MIN_CLEAR:
                    bad.append(dict(at=lab, pair=kk, d=round(d, 4), q=[round(v, 4) for v in q]))
        if info:
            k = min(info, key=info.get)
            if info[k] < ibest[0]:
                ibest = (info[k], k, lab)
    return dict(min_m=round(best[0], 4), worst=best[1], worst_at=best[2], n_below=len(bad), below=bad[:12],
                item_arm_min_m=round(ibest[0], 4) if ibest[1] else None, item_arm_worst=ibest[1], item_arm_at=ibest[2],
                pair_min_m={k: round(v, 4) for k, v in sorted(pm.items())})


def check_fk(urdf, q, r, h, phi):
    """URDF FK와 arm_ik FK 일치·잡을 때 물품 바닥이 바닥 높이인지(모형 붙이기 검산)."""
    tr = Tree(str(urdf)); pos = dict(zip(('joint1', 'joint2', 'joint3', 'joint4'), q))
    pos.update(gripper_left_joint=.01, gripper_right_joint=.01, wheel_left_joint=0., wheel_right_joint=0.)
    l1 = tr.transform('link1', pos, root='base_footprint'); ee = tr.transform('end_effector_link', pos, root='base_footprint')
    pad = (np.linalg.inv(l1) @ ee @ np.array([PAD, 0, 0, 1]))[:3]
    (x, y, z), _ = arm_ik.fk(q)
    it = tr.transform('carried_item', pos, root='base_footprint')
    from nominal_urdf_fk import origin
    import xml.etree.ElementTree as ET
    c = ET.parse(str(urdf)).getroot().find("link[@name='carried_item']/collision/origin")
    T = it @ origin(c)
    axis = T[:3, 2]; bottom = T[:3, 3] - axis * h / 2
    return dict(pad_err_m=float(np.linalg.norm(pad - np.array([x, y, z]))), item_axis_tilt_deg=float(math.degrees(math.acos(min(1., abs(axis[2]))))),
                item_bottom_z_base_footprint=float(bottom[2]), link1_z=float(l1[2, 3]))


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('out_dir'); ap.add_argument('--workers', type=int, default=6)
    ap.add_argument('--urdf', choices=('new', 'old'), required=True,
                    help='new = URDF 4f86395c + Pi 실측 자세 기판(Lv3 C4) / old = 기존 r6_nominal_v1(Pi 카메라 충돌체 없음, 옛 D435 장착; 사용자 12-09 "기존 URDF로")')
    a = ap.parse_args()
    out = Path(a.out_dir); out.mkdir(parents=True, exist_ok=False)
    SS = load_ss()
    if a.urdf == 'new':
        base = R.build_new_base(out / 'robot_urdf20261209_base.urdf')
        R.apply_pi_override(base, **R.PI_MEASURED)
    else:
        base = out / 'robot_r6_nominal_v1_base.urdf'; base.write_bytes(R.OLD_BASE.read_bytes())
    R.G.URDF = base
    U = R.variants(base, out, a.urdf)                # lidar_75mm/83mm/91mm
    front = list(GM.FRONT_REF)
    jobs, plan = [], []                              # jobs: (key, (urdf, q, grip)); plan: 사례별 구성
    cache_keys = {}

    def job(urdf, q, grip):
        k = (str(urdf), tuple(round(v, 6) for v in q), round(grip, 5))
        if k not in cache_keys:
            cache_keys[k] = len(jobs); jobs.append((str(urdf), [float(v) for v in q], float(grip)))
        return cache_keys[k]

    fk_checks = []
    for item in ITEMS:
        top = SS['ITEM_TOP'][item]['standing']; r = SS['ITEM_HALF_W'][item]; grip = GM.gap_to_joint(SS['ITEM_GRIP_W'][item])
        gz = max(FLOOR_Z + top - .012, FLOOR_Z + .012)
        for gx in GX:
            for gy in GY:
                jg, phi = arm_ik.ik(gx, gy, gz)
                case = dict(item=item, gx=gx, gy=gy, gz=round(gz, 4), r_item=r, h_item=top, grip_joint=round(grip, 5))
                if not jg:
                    case['status'] = 'no_grasp_ik'; plan.append(case); continue
                jl = arm_ik.ik_phi(gx, gy, gz + .08, phi) or arm_ik.ik(gx, gy, gz + .08)[0]
                cp = SS['carry_pose'](arm_ik.ik_phi, gx, gz, phi)
                case.update(phi=round(phi, 4), jg=[round(v, 5) for v in jg], jl=[round(v, 5) for v in jl] if jl else None)
                if not (jl and cp):
                    case['status'] = 'no_lift_or_carry_ik'; plan.append(case); continue
                cx, dz, cphi, jc = cp
                case.update(carry=dict(x=cx, dz=dz, phi=round(cphi, 4), tilt_deg=round(math.degrees(cphi - phi), 1), q=[round(v, 5) for v in jc]))
                segs = {'A_grasp_to_lift': lerp(jg, jl), 'B_lift_to_carry': lerp(jl, jc)}
                drops = {'carry': jc}
                for ey in EXT_YS:
                    for ex in EXT_XS:
                        j, ph = ik_near(cx + ex, ey, gz + dz, cphi)
                        if j is not None:
                            segs[f'C_ext_x+{ex:.2f}_y{ey:+.2f}'] = lerp(jc, j, 6)
                            if ex == EXT_XS[-1]:
                                drops[f'ext_x+{ex:.2f}_y{ey:+.2f}'] = j
                        else:
                            case.setdefault('ext_no_ik', []).append([ex, ey])
                static = {}
                for ex in EXT_STATIC:
                    j, ph = ik_near(cx + ex, 0., gz + dz, cphi)
                    static[f'S_ext_x+{ex:.2f}'] = [j] if j is not None else None
                after = {}
                for dk, dq in drops.items():
                    (ex_, ey_, ez_), eph = arm_ik.fk(dq)
                    ju, _ = ik_near(ex_, ey_, ez_ + .06, eph, dphi=.4)     # search_spin 0d85c320과 같음(빈 그리퍼 ±.40)
                    if ju is None:
                        after[f'D_{dk}_up'] = None; continue
                    after[f'D_{dk}_up'] = lerp(dq, ju, 6)
                    after[f'E_{dk}_home'] = lerp(ju, front, 8)
                case['lidar'] = {}
                for lk, lu in U.items():
                    iu = item_urdf(lu, out / f'item_{item}_gx{gx:.2f}_gy{gy:+.2f}_{lk}.urdf', r, top, phi)
                    if lk == 'lidar_83mm':
                        fk_checks.append(dict(item=item, gx=gx, gy=gy, **check_fk(iu, jg, r, top, phi)))
                    L = {}
                    for sk, qs in segs.items():
                        L[sk] = [(f'{sk}#{i}', q, job(iu, q, grip)) for i, q in enumerate(qs)]
                    for sk, qs in static.items():
                        L[sk] = None if qs is None else [(sk, qs[0], job(iu, qs[0], grip))]
                    for sk, qs in after.items():
                        L[sk] = None if qs is None else [(f'{sk}#{i}', q, job(lu, q, GM.GRIP_MAX_CMD)) for i, q in enumerate(qs)]
                    case['lidar'][lk] = L
                case['status'] = 'checked'
                plan.append(case)
    bad_fk = [c for c in fk_checks if c['pad_err_m'] > .001 or c['item_axis_tilt_deg'] > .5 or abs(c['item_bottom_z_base_footprint']) > .002]
    print('jobs', len(jobs), 'fk_checks', len(fk_checks), 'fk_bad', len(bad_fk), flush=True)
    if bad_fk:
        print('FK 검산 실패 → 중단', bad_fk[:3]); return 2
    t0 = time.time()
    with ProcessPoolExecutor(a.workers, initializer=R.P2._init, initargs=(dict(R.P2._URDF_GEO),)) as ex:
        res = []
        for i, rr in enumerate(ex.map(fcl_pairs, jobs, chunksize=4)):
            res.append(rr)
            if i % 500 == 0:
                print('done', i, round(time.time() - t0, 1), flush=True)
    result = dict(schema='bin_carry_fcl_v1.1', request='BIN-V2-01 C4', urdf_choice=a.urdf, execution_allowed=False, physical_pose_certified=False,
                  source_sha256=F.sha(__file__), search_spin_sha256=F.sha(SS_SRC), arm_ik_sha256=F.sha(arm_ik.__file__),
                  base_urdf_sha256=F.sha(base), new_urdf_sha256=F.sha(R.NEW_URDF), old_base_sha256=F.sha(R.OLD_BASE),
                  pi_mount=R.PI_MEASURED if a.urdf == 'new' else 'none (pi_camera_link not exported)',
                  min_clear_m=MIN_CLEAR, body_links=sorted(BODY), item_hold_excluded=sorted(ITEM_HOLD),
                  fk_checks=fk_checks, n_fcl=len(jobs), cases=[],
                  limitations=['nominal URDF meshes; Pi camera bracket not modelled (board box only)',
                               'item = cylinder (chocoemong box enclosed by half-diagonal radius; pokeball body radius, cap narrower)',
                               'item rigidly fixed to gripper at grasp (no slip/rotation); vertical at grasp',
                               'joint-space linear interpolation (12 samples, ext/up 6, home 8); no cable/payload sag',
                               'bin, floor clutter and other obstacles not modelled'])
    verdict = {}
    for case in plan:
        if case.get('status') != 'checked':
            result['cases'].append(case); continue
        for lk, L in case['lidar'].items():
            sm = {}
            for sk, rows in L.items():
                if rows is None:
                    sm[sk] = dict(no_ik=True); continue
                ok_rows = []
                for lab, q, ji in rows:
                    crit, info = classify(res[ji], item_floor_check=not sk.startswith('A_'))
                    ok_rows.append((lab, q, crit, info))
                sm[sk] = summarize(ok_rows)
            case['lidar'][lk] = sm
            req = [k for k in sm if not k.startswith('S_')]
            fail = [k for k in req if sm[k].get('no_ik') is not True and sm[k]['n_below'] > 0]
            key = case['item']
            verdict.setdefault(key, dict(n=0, fail=[]))
            verdict[key]['n'] += 1
            if fail:
                verdict[key]['fail'].append(dict(gx=case['gx'], gy=case['gy'], lidar=lk, segs=fail,
                                                 worst=min((sm[k]['min_m'], sm[k]['worst'], sm[k]['worst_at']) for k in fail)))
        result['cases'].append(case)
    result['verdict'] = verdict
    result['elapsed_s'] = round(time.time() - t0, 1)
    (out / 'result.json').write_text(json.dumps(result, indent=1, ensure_ascii=False))
    for k, v in verdict.items():
        print('VERDICT', k, 'cases', v['n'], 'fail', len(v['fail']), v['fail'][:3], flush=True)
    print('result', out / 'result.json', F.sha(out / 'result.json'))
    return 0


if __name__ == '__main__':
    sys.exit(main())
