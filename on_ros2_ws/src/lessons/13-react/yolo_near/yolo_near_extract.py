#!/usr/bin/env python3
"""YOLO-NEAR-01 N0(12-11, 「VLA 261210 2」, Lv3 승인: 도구만, 학습 0): 자동 교사 회차 → 가까운 단계 장 뽑기 + 자동 상자 초안 + 훑어보기 시트.

    python3 lessons/13-react/yolo_near/yolo_near_extract.py --out artifacts/yolo_near_v1 <세션 폴더>...
    (세션 폴더 = auto_teach_data/<세션>, 그 아래 ep_*/approach/frames.jsonl)

- 가까운 단계 = phase approach(drive·found)·precise(다시 재기·팔 내리기·들기)·carry.
- **EB 막기(Lv3 조건):** YOLO-ITEM-01 평가 전용 EB(eb_list_v1.json, FROZEN.json의 SHA와 같아야 함)의
  (1) 출처 회차 4개는 통째로 뺌, (2) EB 사진 222장의 바이트 SHA256과 같은 사진이 나오면(복사·이름 바꿈) 아무것도 쓰지 않고 멈춤.
- 자동 상자(사용자 검토 전 초안, 학습에 바로 쓰지 않음):
  바닥 단계 = search_spin과 같은 깊이 후보(cut_range_edges → find_roi_split, 꼭대기 범위 = 물품 기대 ±.035·세움 하한 .062)에서
  목표 자리(teacher.goal_odom, 없으면 target_odom) .12 m 안 후보의 roi(src depth). 없으면 그 자리에 선 원기둥을 카메라(URDF FK + cam_fix 4.35°)로
  투영(src geom_floor). 들기(arm:5/들기)·운반 = 손가락 패드(end_effector +.009)에 매달린 원기둥, 잡는 높이 꼭대기 아래 .012~.045를
  모두 덮는 상자(src geom_held_loose). 화면 밖 일부면 cut, 상자 안 깊이 손가락 가림 비율(nav_seen.finger_mask, 깊이 무효 포함) 기록.
- 쓰는 곳: <out>/draft_near_v1.jsonl, sheets/near_###.jpg, MANIFEST.json. 검증 20 % 회차 나누기는 N2 prereg에서 정한다(여기서 안 함).
"""
import argparse, glob, hashlib, json, math, os, sys
from pathlib import Path
import numpy as np, cv2

REPO = Path(__file__).resolve().parents[3]
ART = REPO / 'artifacts'
sys.path.insert(0, str(REPO / 'lessons/13-react')); sys.path.insert(0, str(REPO / 'lessons/13-react/demo_nav_pick_test_20261207/pi'))
from nominal_urdf_fk import Tree   # noqa: E402
import nav_seen as NS   # noqa: E402
import importlib.util   # noqa: E402
_spec = importlib.util.spec_from_file_location('ss_near', str(REPO / 'lessons/13-react/demo_nav_pick_test_20261207/pi/search_spin.py'))
SS = importlib.util.module_from_spec(_spec); _spec.loader.exec_module(SS)   # 깊이 후보 함수만 씀(main 안 돌림)
STANDING_TOP_MIN = 0.062   # CRUSHED-CAND-02(세운 찌그러짐 포함)와 같은 세움 하한

EB_LIST = ART / 'yolo_item_v1/eb_list_v1.json'
EB_FROZEN = ART / 'yolo_item_v1/FROZEN.json'
URDF = ART / 'pi_runtime_snapshot_20261210/p3_capture_runtime_v13l/r6.urdf'
OFFS = [0.7563, 0.0245, 0.6243, 0.0276]   # AGENTS: raw − saved offsets = URDF(joint1 front .7563)
PITCH = 4.35                              # search_spin cam_fix
PAD = 0.009                               # end_effector → 손가락 패드 중심(arm_ik TOOL .135 − .126)
GRASP_DOWN = (0.012, 0.045)               # 세운 집기 목표는 꼭대기 −.012(search_spin pick)이나 실제 운반 장(run_1210 222416 #119)에서 꼭대기가
                                          # 패드 위 ~.035~.04 → 그 사이를 모두 덮는 느슨한 상자(사용자 검토에서 줄임)
ITEM_TOP = {'coke250': (0.133, 0.0525), 'pokeball_soda220_label': (0.170, 0.0528), 'pokeball_soda220_nolabel': (0.170, 0.0528),
            'chocoemong190_choco': (0.118, 0.045), 'chocoemong190_matcha': (0.118, 0.045)}   # search_spin ITEM_TOP(세움, 누움)
ITEM_R = {'coke250': 0.02625, 'pokeball_soda220_label': 0.0264, 'pokeball_soda220_nolabel': 0.0264,
          'chocoemong190_choco': 0.031, 'chocoemong190_matcha': 0.031}                       # search_spin ITEM_HALF_W(단면 반폭)
NEAR_PHASES = ('approach', 'precise', 'carry')
HELD_STAGES = ('arm:5/들기',)             # precise 안에서 물품이 손에 들린 단계(운반은 phase carry 전부)


class Stop(Exception):
    pass


def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def eb_guard():
    """(EB 출처 회차 realpath 집합, EB 사진 SHA 집합). EB 목록이 FROZEN과 다르면 멈춤."""
    fz = json.loads(EB_FROZEN.read_text())
    if sha(EB_LIST) != fz['eb_list_sha256']:
        raise Stop(f'EB 목록 SHA가 FROZEN과 다름: {sha(EB_LIST)[:8]} ≠ {fz["eb_list_sha256"][:8]}')
    eb = json.loads(EB_LIST.read_text())
    eps = {os.path.realpath(ART / e[0]) for e in eb['eps']}
    pics = set()
    for it in eb['items']:
        p = ART / it['rgb']
        if not p.exists():
            raise Stop(f'EB 사진 없음(막기 확인 불가): {it["rgb"]}')
        pics.add(sha(p))
    if len(pics) != eb['n']:
        raise Stop(f'EB 사진 SHA {len(pics)}개 ≠ n {eb["n"]}')
    return eps, pics


def cam_fix(T, deg=PITCH):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.asarray(T, float) @ np.array([[1, 0, 0, 0], [0, c, -s, 0], [0, s, c, 0], [0, 0, 0, 1.]])


def joints_pos(j):
    q = [j['joint1'] - OFFS[0], j['joint2'] - OFFS[1], j['joint3'] - OFFS[2], j['joint4'] - OFFS[3]]
    return dict(joint1=q[0], joint2=q[1], joint3=q[2], joint4=q[3], gripper_left_joint=j.get('gripper_left_joint', 0.0),
                gripper_right_joint=j.get('gripper_right_joint', 0.0))


def se2(odom):
    x, y, th = odom
    return np.array([[math.cos(th), -math.sin(th), 0, x], [math.sin(th), math.cos(th), 0, y], [0, 0, 1, 0], [0, 0, 0, 1.]])


def cylinder_box(T_cam, K, W, H, cx, cy, z0, z1, r, n=24):
    """odom 원기둥(중심 cx,cy, 높이 z0~z1, 반지름 r) → ([x,y,w,h] 화면 안으로 자른 상자 또는 None, cut)."""
    a = np.linspace(0, 2 * math.pi, n, endpoint=False)
    ring = np.stack([cx + r * np.cos(a), cy + r * np.sin(a)], 1)
    P = np.concatenate([np.c_[ring, np.full(n, z0)], np.c_[ring, np.full(n, z1)]])
    Ti = np.linalg.inv(T_cam)
    pc = (Ti[:3, :3] @ P.T).T + Ti[:3, 3]
    front = pc[:, 2] > 0.05
    if not front.any():
        return None, True
    u = K[0] * pc[front, 0] / pc[front, 2] + K[2]; v = K[4] * pc[front, 1] / pc[front, 2] + K[5]
    cut = (not front.all()) or u.min() < 0 or v.min() < 0 or u.max() > W - 1 or v.max() > H - 1
    x0, x1 = max(0.0, u.min()), min(W - 1.0, u.max()); y0, y1 = max(0.0, v.min()), min(H - 1.0, v.max())
    if x1 - x0 < 4 or y1 - y0 < 4:
        return None, True
    return [int(round(x0)), int(round(y0)), int(round(x1 - x0)), int(round(y1 - y0))], bool(cut)


def depth_box(dep, K, T_cam, base, tg, item, orient, near=0.12, grip_zone=False):
    """search_spin 찾기와 같은 깊이 후보 중 목표 자리 near 안 가장 가까운 것의 roi → [x,y,w,h] 또는 None.
    grip_zone(다시 재기·팔 단계): search_spin confirm(allow_grip_zone)처럼 '그리퍼 자리'·'가까워서 거리'로만 빠진 후보도 .08 안이면 씀."""
    top_s, top_l = ITEM_TOP[item]
    exp = top_s if orient == 'standing' else top_l
    lo = min(exp - 0.035, STANDING_TOP_MIN) if orient == 'standing' else exp - 0.035
    saved = (SS.OAR.TOP_MIN, SS.OAR.TOP_MAX)
    try:
        SS.OAR.TOP_MIN, SS.OAR.TOP_MAX = max(0.02, lo), exp + 0.035
        T = T_cam.tolist()
        f = SS.find_roi_split(SS.cut_range_edges(dep, K, T) if SS.ITEM_CUT else dep, K, T, base)
    finally:
        SS.OAR.TOP_MIN, SS.OAR.TOP_MAX = saved
    cs = [c for c in (f.get('candidates') or []) if math.dist(c['xy'], tg) < near]
    if grip_zone:
        cs += [c for c in f.get('rejected', []) if c.get('why') and c.get('roi') and c.get('xy') is not None
               and set(c['why']) <= {'그리퍼 자리', '거리'} and ('거리' not in c['why'] or c.get('dist', 9) < SS.OAR.R_MIN)
               and math.dist(c['xy'], tg) < 0.08]
    cs = sorted(cs, key=lambda c: math.dist(c['xy'], tg))
    return ([int(v) for v in cs[0]['roi']], [float(cs[0]['xy'][0]), float(cs[0]['xy'][1])]) if cs else (None, None)


def frame_box(tree, row, K, W, H, item, orient, depth=None, item_xy=None, info=None, ep_success=True):
    """→ (box, cut, src, why). 바닥/들림 모형으로 자동 상자.
    item_xy: 같은 회차 깊이 후보 위치 중앙값(있으면 목표 자리 대신 씀 — 교사 목표가 실제 물품과 어긋난 회차 대비).
    info: dict를 주면 깊이 후보 위치(depth_xy)를 넣어 돌려줌."""
    if item not in ITEM_TOP:
        return None, None, None, f'물품 모름 {item}'
    top_s, top_l = ITEM_TOP[item]
    pos = joints_pos(row['joints'])
    To = se2(row['odom'])
    T_cam = cam_fix(To @ np.asarray(tree.transform('camera_color_optical_frame', pos, root='base_footprint'), float))
    held = row.get('phase') == 'carry' or (row.get('stage') or '') in HELD_STAGES
    if held:
        if not ep_success:
            return None, None, None, '잡기 실패 회차(빈손) — 들림 상자 안 만듦'
        if orient != 'standing':
            return None, None, None, '누운 물품 들림 모형 없음(세운 집기만)'
        Te = To @ np.asarray(tree.transform('end_effector_link', pos, root='base_footprint'), float)
        pad = Te @ np.array([PAD, 0, 0, 1.0])
        bs = [cylinder_box(T_cam, K, W, H, pad[0], pad[1], pad[2] + gd - top_s, pad[2] + gd, ITEM_R[item]) for gd in GRASP_DOWN]
        bs = [(b, c) for b, c in bs if b]
        if not bs:
            return None, None, None, '화면 밖'
        x0 = min(b[0] for b, _ in bs); y0 = min(b[1] for b, _ in bs)
        x1 = max(b[0] + b[2] for b, _ in bs); y1 = max(b[1] + b[3] for b, _ in bs)
        return [x0, y0, x1 - x0, y1 - y0], any(c for _, c in bs), 'geom_held_loose', None
    tg = item_xy or (row.get('teacher') or {}).get('goal_odom') or row.get('target_odom')
    if not tg:
        return None, None, None, '목표 자리 기록 없음'
    st = row.get('stage') or ''
    gsrc = 'geom_floor' if orient == 'standing' else 'geom_floor_lying_loose'
    if orient == 'standing' and (st.startswith('arm:') or st.startswith('grip:')):
        # 팔이 물품 위·옆(arm:3·4·4b, grip:열기): 카메라와 패드가 같은 팔 사슬이라 패드 수평 자리가 목표 자리보다 정확.
        # 패드가 물품 자리 .05 안이면 패드 바로 아래 바닥에 선 원기둥.
        Te = To @ np.asarray(tree.transform('end_effector_link', pos, root='base_footprint'), float)
        pad = Te @ np.array([PAD, 0, 0, 1.0])
        if math.dist(pad[:2], tg[:2]) < 0.05:
            tg = [float(pad[0]), float(pad[1])]; gsrc = 'geom_pad_floor'
    if gsrc == 'geom_pad_floor':
        # 카메라가 물품 위 ~.1 m라 처짐(실측 1.45 cm)·자리 1~2 cm 오차가 수십 px → 꼭대기 +.025·수평 ±.015를 모두 덮는 느슨한 상자
        bs = [cylinder_box(T_cam, K, W, H, tg[0] + dx, tg[1] + dy, 0.0, zt, ITEM_R[item])
              for zt in (top_s, top_s + 0.025) for dx, dy in ((0, 0), (0.015, 0), (-0.015, 0), (0, 0.015), (0, -0.015))]
        bs = [(b, c) for b, c in bs if b]
        if bs:
            x0 = min(b[0] for b, _ in bs); y0 = min(b[1] for b, _ in bs)
            x1 = max(b[0] + b[2] for b, _ in bs); y1 = max(b[1] + b[3] for b, _ in bs)
            g, gcut = [x0, y0, x1 - x0, y1 - y0], any(c for _, c in bs)
        else:
            g, gcut = None, True
        gsrc = 'geom_pad_floor_loose'
    elif orient == 'standing':
        g, gcut = cylinder_box(T_cam, K, W, H, tg[0], tg[1], 0.0, top_s, ITEM_R[item])
    else:   # 누운 방향 모름 → 세운 높이 반을 반지름으로(느슨한 상자, 검토에서 줄임)
        g, gcut = cylinder_box(T_cam, K, W, H, tg[0], tg[1], 0.0, top_l, top_s / 2)
    edge = lambda b: b[0] <= 0 or b[1] <= 0 or b[0] + b[2] >= W - 1 or b[1] + b[3] >= H - 1
    if depth is not None:
        b, bxy = depth_box(depth, K, T_cam, row['odom'][:2], tg, item, orient, grip_zone=row.get('phase') == 'precise')
        if info is not None:
            info['depth_xy'] = bxy
        if b is not None:
            if g is not None and b[3] < 0.6 * g[3]:   # 아주 가까우면 몸통 깊이가 비어 뚜껑만 잡힘 → 좌우는 깊이, 위아래는 원기둥
                y0 = min(b[1], g[1]); y1 = max(b[1] + b[3], g[1] + g[3])
                m = [b[0], y0, b[2], y1 - y0]
                return m, edge(m) or bool(gcut), 'depth_x+geom_y', None
            return b, edge(b), 'depth', None
    return g, gcut, gsrc, None if g else '화면 밖'


def episodes(sessions):
    out = []
    for s in sessions:
        for ep in sorted(glob.glob(os.path.join(s, 'ep_*', 'approach'))):
            if os.path.exists(os.path.join(ep, 'frames.jsonl')):
                out.append(ep)
    return out


def rel(p):
    return os.path.relpath(os.path.realpath(p), os.path.realpath(ART))


def extract(sessions, out, step=1):
    eb_eps, eb_pics = eb_guard()
    tree = Tree(str(URDF))
    rows, skipped, seen_pic, repeats, ep_item = [], [], {}, [], {}
    for ep in episodes(sessions):
        epdir = os.path.realpath(os.path.dirname(ep))
        if epdir in eb_eps:
            skipped.append(dict(ep=rel(epdir), why='EB 출처 회차(YOLO-ITEM-01 평가 전용)')); continue
        epj = json.loads(Path(ep, 'episode.json').read_text())
        cam = epj['camera']; K, W, H = cam['K'], int(cam['width']), int(cam['height'])
        item, orient = epj.get('item'), epj.get('orientation') or 'standing'
        fr = [json.loads(l) for l in Path(ep, 'frames.jsonl').read_text().splitlines() if l.strip()]
        near = [r for r in fr if r.get('phase') in NEAR_PHASES][::step]
        if not near:
            skipped.append(dict(ep=rel(epdir), why='가까운 단계 장 없음')); continue
        # 1차: 목표 자리 기준 깊이 후보 위치 모음(물품이 바닥에 있는 장만) → 중앙값을 이 회차 물품 자리로
        xs = []
        for r in near:
            if r.get('phase') == 'carry' or (r.get('stage') or '') in HELD_STAGES or (r.get('stage') or '').startswith('arm:'):
                continue
            dp = Path(ep, 'frames', f"{int(r['i']):06d}_depth.png")
            if not dp.exists():
                continue
            inf = {}
            frame_box(tree, r, K, W, H, item, orient, cv2.imread(str(dp), cv2.IMREAD_UNCHANGED), info=inf)
            if inf.get('depth_xy'):
                xs.append(inf['depth_xy'])
        item_xy = [float(np.median([x[0] for x in xs])), float(np.median([x[1] for x in xs]))] if len(xs) >= 3 else None
        ep_item[rel(epdir)] = dict(item_xy=item_xy, n_depth=len(xs))
        for r in near:
            rgb = Path(ep, 'frames', f"{int(r['i']):06d}.jpg"); dp = Path(ep, 'frames', f"{int(r['i']):06d}_depth.png")
            if not rgb.exists():
                continue
            h = sha(rgb)
            if h in eb_pics:
                raise Stop(f'EB 사진과 바이트가 같은 장: {rel(rgb)} — 복사된 EB 사진, 아무것도 쓰지 않음')
            if h in seen_pic:
                if seen_pic[h][0] != rel(epdir):
                    raise Stop(f'같은 사진이 두 회차에: {rel(rgb)} = {seen_pic[h][1]}')
                repeats.append(dict(rgb=rel(rgb), same_as=seen_pic[h][1])); continue   # 같은 회차 안 같은 사진(컬러 안 바뀐 채 기록) — 한 장만
            seen_pic[h] = (rel(epdir), rel(rgb))
            dep = cv2.imread(str(dp), cv2.IMREAD_UNCHANGED) if dp.exists() else None
            held = r.get('phase') == 'carry' or (r.get('stage') or '') in HELD_STAGES
            box, cut, src, why = frame_box(tree, r, K, W, H, item, orient, dep, None if held else item_xy,
                                           ep_success=bool(epj.get('success')))
            ff = None
            if box is not None and dep is not None:
                fm = cv2.resize(NS.finger_mask(dep, 4).astype(np.uint8), (W, H), interpolation=cv2.INTER_NEAREST) > 0
                x, y, w, hh = box
                ff = round(float(fm[y:y + hh, x:x + w].mean()), 3)
            rows.append(dict(key=f"{rel(epdir)}#{int(r['i']):06d}", ep=rel(epdir), i=int(r['i']), res=H, phase=r.get('phase'),
                             stage=r.get('stage'), item=item, orientation=orient, rgb=rel(rgb), rgb_sha256=h, box_auto=box,
                             box_auto_src=src, box_cut=cut, box_why=why, finger_frac=ff, review='pending_user'))
    out = Path(out); out.mkdir(parents=True, exist_ok=True)
    (out / 'draft_near_v1.jsonl').write_text(''.join(json.dumps(x, ensure_ascii=False) + '\n' for x in rows))
    sheets(rows, out / 'sheets')
    cnt = {}
    for x in rows:
        k = f"{x['item']}|{x['orientation']}|{x['res']}|{x['phase']}"; cnt[k] = cnt.get(k, 0) + 1
    man = dict(tool='yolo_near_extract.py', tool_sha256=sha(__file__), eb_list_sha256=sha(EB_LIST), urdf_sha256=sha(URDF),
               sessions=[rel(s) for s in sessions], skipped=skipped, n=len(rows), counts=cnt, repeats=len(repeats), repeat_list=repeats, ep_item=ep_item,
               no_box=sum(x['box_auto'] is None for x in rows), cut=sum(bool(x['box_cut']) for x in rows),
               note='자동 상자는 초안 — 사용자 검토(yolo_near_review.py) 전 학습 금지. 검증 회차 20 %는 N2 prereg에서.')
    (out / 'MANIFEST.json').write_text(json.dumps(man, ensure_ascii=False, indent=1))
    return rows, man


def sheets(rows, d, cols=4, per=12, tw=320):
    d.mkdir(parents=True, exist_ok=True)
    for old in d.glob('near_*.jpg'):
        old.unlink()
    for k in range(0, len(rows), per):
        tiles = []
        for j, x in enumerate(rows[k:k + per]):
            img = cv2.imread(str(ART / x['rgb']))
            s = tw / img.shape[1]
            if x['box_auto']:
                bx, by, bw, bh = x['box_auto']
                cv2.rectangle(img, (bx, by), (bx + bw, by + bh), (0, 0, 255) if x['box_cut'] else (0, 255, 0), 2)
            t = cv2.resize(img, (tw, int(round(img.shape[0] * s))))
            t = cv2.copyMakeBorder(t, 0, 240 - t.shape[0], 0, 0, cv2.BORDER_CONSTANT, value=(40, 40, 40)) if t.shape[0] < 240 else t[:240]
            cv2.putText(t, f"{k + j} {x['phase']} {x['box_auto_src']} {x['res']}p", (4, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1)
            tiles.append(t)
        while len(tiles) % cols:
            tiles.append(np.zeros_like(tiles[0]))
        grid = np.vstack([np.hstack(tiles[i:i + cols]) for i in range(0, len(tiles), cols)])
        cv2.imwrite(str(d / f'near_{k // per:03d}.jpg'), grid, [cv2.IMWRITE_JPEG_QUALITY, 80])


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('sessions', nargs='+'); ap.add_argument('--out', required=True); ap.add_argument('--step', type=int, default=1)
    a = ap.parse_args()
    try:
        rows, man = extract(a.sessions, a.out, a.step)
    except Stop as e:
        print('멈춤:', e); sys.exit(2)
    print(json.dumps({k: man[k] for k in ('n', 'counts', 'no_box', 'cut', 'repeats', 'skipped')}, ensure_ascii=False, indent=1))
