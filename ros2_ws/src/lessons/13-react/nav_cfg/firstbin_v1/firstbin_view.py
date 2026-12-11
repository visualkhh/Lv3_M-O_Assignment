#!/usr/bin/env python3
"""FIRSTBIN-NAV-01 사전 계산 (12-10 밤, 「VLA 261210 4」, ROS 없음·모의 전): 출발 구역 → '세 수거함 보기 자리'.

왜: search_spin --bin은 수거함을 보기 자세에서 R .50~1.35 m(BIN_LIM, Lv3 BIN-LOOK V4 시야 근거)만 받는다. 출발점(layout .55,.55)
에서 세 수거함 앞면까지 1.6~1.9 m라 첫 바퀴에 못 찾고, 그다음은 라이다 앞 .75 m만 보고 .30 m 전진(search_cont rounds)한다.
→ 계획한 경로로 세 수거함이 모두 R 안(여유 .05)에 드는 자리까지 가서 거기서 search_spin --bin을 시작하는 안을 따진다.

세계: artifacts/realmap_world_v1/{A,B,C}(SLAM 지도 + 설치도 E1·E2·E3 명목 수거함 3개, Lv3 L3-48). 판정은 NAV-14B prereg_checks
(그대로 import): footprint 여유(미지=막힘)·내접 연결·Pi 앞 정지(.30)·팽창 비용. 거리는 차체 중심~수거함 앞면 가운데(중심+입구 방향 .098).
결과: artifacts/firstbin_view_v1/result.json·overview.png. 모의 실행(Nav2)은 Lv3 승인 뒤.
"""
import heapq
import json
import math
from pathlib import Path
import sys

import numpy as np
from scipy.ndimage import distance_transform_edt

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'realmap_nav_v1'))
import realmap_nav_core as C  # noqa: E402

ROOT = C.ROOT
OUT = ROOT / 'artifacts/firstbin_view_v1'
WORLDS = {k: ROOT / f'artifacts/realmap_world_v1/{k}' for k in 'ABC'}
R_MIN, R_MAX = 0.50, 1.35          # search_spin BIN_LIM(4cf28a62 294행)
MARGIN = 0.05                      # 양 끝 여유(명목 수거함 위치·AMCL 오차 몫)
BIN_HALF_DEPTH = 0.098             # 수거함 깊이 .196/2 (0-DN 튜터값)
LX = np.arange(0.85, 1.751, 0.05)  # 후보 layout x
LY = np.arange(0.55, 1.451, 0.05)  # 후보 layout y


def layout_to_map(m, lx, ly):
    deg, dx, dy = m['fit']['deg'], m['fit']['dx'], m['fit']['dy']
    t = math.radians(-deg)
    px, py = lx - dx, ly - dy
    return px * math.cos(t) - py * math.sin(t), px * math.sin(t) + py * math.cos(t)


def bin_fronts(m):
    out = {}
    for k, b in m['bins'].items():
        cx, cy = b['centre_map']
        ex, ey = b['entrance_dir_map']
        out[k] = (cx + ex * BIN_HALF_DEPTH, cy + ey * BIN_HALF_DEPTH)
    return out


def dist_from(free, a):
    """8-방향 Dijkstra(내접 원 중심이 지날 수 있는 칸), 출발 칸 하나에서 모든 칸까지 한 번에(m). 못 가면 inf."""
    H, W = free.shape
    dist = np.full(free.shape, np.inf)
    dist[a] = 0.0
    pq = [(0.0, a)]
    steps = [(dr, dc, math.hypot(dr, dc) * C.RES) for dr in (-1, 0, 1) for dc in (-1, 0, 1) if dr or dc]
    while pq:
        d, u = heapq.heappop(pq)
        if d > dist[u]:
            continue
        for dr, dc, w in steps:
            v = (u[0] + dr, u[1] + dc)
            if 0 <= v[0] < H and 0 <= v[1] < W and free[v] and d + w < dist[v]:
                dist[v] = d + w
                heapq.heappush(pq, (d + w, v))
    return dist


def path_len(dist, b):
    """dist_from 결과에서 목표 칸 길이(m). 없으면 None. (전에는 후보마다 따로 Dijkstra — 값은 같고 느렸음)"""
    v = float(dist[b])
    return round(v, 3) if math.isfinite(v) else None


def evaluate(key):
    w = C.load_world(WORLDS[key])
    m = w['manifest']
    fronts = bin_fronts(m)
    yaw = math.atan2(-np.mean([b['entrance_dir_map'][1] for b in m['bins'].values()]),
                     -np.mean([b['entrance_dir_map'][0] for b in m['bins'].values()]))   # 수거함 쪽(입구 반대 방향)
    s = w['start_map']
    start_d = {k: round(math.hypot(f[0] - s[0], f[1] - s[1]), 3) for k, f in fronts.items()}
    edt = distance_transform_edt(~w['grid']) * C.RES
    fp = C.compare_map.FOOTPRINT
    inscribed = float(min(np.abs(fp[:, 0]).min(), np.abs(fp[:, 1]).min()))
    free = edt > inscribed
    sc = C.cell(C.to_grid(s, w['origin']))
    cands = []
    for lx in LX:
        for ly in LY:
            mx, my = layout_to_map(m, lx, ly)
            d = {k: math.hypot(f[0] - mx, f[1] - my) for k, f in fronts.items()}
            in_range = all(R_MIN + MARGIN <= v <= R_MAX - MARGIN for v in d.values())
            rec = dict(layout=[round(lx, 3), round(ly, 3)], map=[round(mx, 4), round(my, 4), round(yaw, 4)],
                       bin_dist={k: round(v, 3) for k, v in d.items()}, all_bins_in_range=in_range)
            if in_range:
                chk = C.prereg_checks((mx, my, yaw), 'rpp', w)
                rec.update(verdict=chk['verdict'], goal_clearance=round(chk['goal_footprint_clearance_m'], 3),
                           pi_front=round(chk['pi_front_min_at_goal_m'], 3), inflation_cost=chk['goal_inflation_cost_estimate'],
                           blocking=chk['blocking'], warnings=chk['warnings'])
            cands.append(rec)
    ok = [c for c in cands if c.get('verdict') == 'runnable']
    dist = dist_from(free, sc)
    for c in ok:
        g = C.cell(C.to_grid(c['map'], w['origin']))
        c['path_len'] = path_len(dist, g)
    ok = [c for c in ok if c['path_len'] is not None]
    # 고르기(사전 고정): 팽창 비용 0인 것 중 → 목표 여유 큰 순 → 경로 짧은 순
    best = sorted(ok, key=lambda c: (c['inflation_cost'] > 0, -c['goal_clearance'], c['path_len']))[:1]
    return dict(world=str(WORLDS[key].relative_to(ROOT)), world_files=w['files'], start_map=list(s),
                start_to_bin_front=start_d, start_all_out_of_range=all(v > R_MAX for v in start_d.values()),
                yaw_map=round(yaw, 4), n_candidates=len(cands), n_in_range=sum(c['all_bins_in_range'] for c in cands),
                n_runnable=len(ok), best=best[0] if best else None,
                runnable_layout=[c['layout'] for c in ok], candidates=cands)


# ---- 계획: 출발(+X) → 보기 자리 → +X로 돌아봄. search_spin --turn/--move(이미 있는 단독 명령: 회전 궤적 라이다 검사·
# 앞 .30+이동 거리 라이다 검사)를 mission_run이 차례로 부른다.
# 기록(결과를 본 뒤 바꿈): 처음엔 세 지도 공통 최단 runnable 자리 (.95, .90)로 고정했으나, 놓는 오차·odom 오차(PERTURB)를 섞으면
# 팩 수거함 1.404 m > R_MAX 1.35라 탈락. → 규칙을 '세 지도 모두에서 check_plan 전부 통과(오차 섞은 거리 포함)하는 후보 중
# 세 지도 경로 길이 최댓값이 가장 짧은 것(같으면 오차 섞은 최대 거리가 작은 것)'으로 바꿈. 처음 자리 결과도 result.json에 남김.
START_LAYOUT = (0.55, 0.55, 0.0)    # 설치도 출발 ▶(+X)
FIRST_PICK = (0.95, 0.90)           # 처음 고정했던 자리(기록용)
PERTURB = dict(start_xy=0.05, start_deg=5.0, turn_scale=(0.94, 1.0), move_scale=(0.95, 1.05))   # 놓는 오차·odom 회전 4.6~5.8 % 과대


def layout_pose_to_map(m, lx, ly, lth):
    mx, my = layout_to_map(m, lx, ly)
    return mx, my, lth - math.radians(m['fit']['deg'])


def plan_numbers(view):
    t1 = round(math.degrees(math.atan2(view[1] - START_LAYOUT[1], view[0] - START_LAYOUT[0])), 1)
    mv = round(math.hypot(view[0] - START_LAYOUT[0], view[1] - START_LAYOUT[1]), 3)
    return t1, mv


def check_plan(key, view, w=None, early=False):
    """고정 계획을 세계 격자에서 검사: 직선 구간 footprint 여유·회전 원(외접) 여유·라이다 앞 거리(--move 조건)·보기 자리 수거함 거리,
    그리고 놓는 오차·odom 오차를 섞은 경우(PERTURB 모서리 조합)의 수거함 거리 최소/최대."""
    w = w or C.load_world(WORLDS[key])
    TURN1_DEG, MOVE_M = plan_numbers(view)
    m, grid, origin = w['manifest'], w['grid'], w['origin']
    fronts = bin_fronts(m)
    if '_edt' not in w:                       # 세계마다 한 번만(속도, 값은 같음)
        w['_edt'] = distance_transform_edt(~grid) * C.RES
    edt = w['_edt']
    fp = C.compare_map.FOOTPRINT
    circ = float(np.linalg.norm(fp, axis=1).max())

    def run(dx=0., dy=0., dth=0., ts=1., ms=1.):
        sx, sy, sth = START_LAYOUT[0] + dx, START_LAYOUT[1] + dy, START_LAYOUT[2] + math.radians(dth)
        h1 = sth + math.radians(TURN1_DEG) * ts
        ex, ey = sx + MOVE_M * ms * math.cos(h1), sy + MOVE_M * ms * math.sin(h1)
        h2 = h1 - math.radians(TURN1_DEG) * ts
        return (sx, sy, sth), h1, (ex, ey, h2)
    s0, h1, e0 = run()
    ev = layout_pose_to_map(m, *e0)
    d0 = {k: round(math.hypot(f[0] - ev[0], f[1] - ev[1]), 3) for k, f in fronts.items()}
    lo, hi = 9., 0.
    import itertools
    P = PERTURB
    for dx, dy, dth, ts, ms in itertools.product((-P['start_xy'], 0, P['start_xy']), (-P['start_xy'], 0, P['start_xy']),
                                                (-P['start_deg'], 0, P['start_deg']), P['turn_scale'], P['move_scale']):
        _, _, e = run(dx, dy, dth, ts, ms)
        pm = layout_pose_to_map(m, *e)
        for f in fronts.values():
            d = math.hypot(f[0] - pm[0], f[1] - pm[1]); lo, hi = min(lo, d), max(hi, d)
    nominal_ok = all(R_MIN + MARGIN <= v <= R_MAX - MARGIN for v in d0.values())
    pert_ok = R_MIN <= lo and hi <= R_MAX
    if early and not (nominal_ok and pert_ok):   # 고르기 단계만: 순수 기하로 이미 탈락이면 격자 검사 생략(판정은 같음)
        return dict(view_layout=list(view), turn1_deg=TURN1_DEG, move_m=MOVE_M, bin_dist_nominal=d0,
                    bin_dist_perturbed=[round(lo, 3), round(hi, 3)], all_ok=False, skipped_grid_checks=True)
    ms0 = layout_pose_to_map(m, *s0)
    seg = [layout_pose_to_map(m, s0[0] + t * (e0[0] - s0[0]), s0[1] + t * (e0[1] - s0[1]), h1) for t in np.linspace(0, 1, 27)]
    seg_clr = min(C.footprint_clearance(grid, C.to_grid(p, origin)) for p in seg)
    rot_clr = {}
    for name, p in (('start', ms0), ('view', layout_pose_to_map(m, *e0))):
        g = C.to_grid(p, origin)
        rot_clr[name] = round(float(edt[C.cell(g)]) - circ, 3)   # 중심~막힘 − 외접 반경(> 0이면 제자리 회전 원이 비어 있음)
    front = float(C.scan_ranges(grid, C.to_grid(layout_pose_to_map(m, s0[0], s0[1], h1), origin), [0.0])[0])
    ok = dict(segment_clear=seg_clr > 0, rotate_start=rot_clr['start'] > 0, rotate_view=rot_clr['view'] > 0,
              move_front_rule=front >= MOVE_M + 0.30, bins_nominal_in_margin=nominal_ok,
              bins_perturbed_in_range=pert_ok)
    return dict(view_layout=list(view), turn1_deg=TURN1_DEG, move_m=MOVE_M, turn2_deg=-TURN1_DEG, segment_min_footprint_clearance=round(seg_clr, 3),
                rotation_disk_margin=rot_clr, lidar_front_at_start_heading=round(front, 3), need_front=round(MOVE_M + 0.30, 3),
                bin_dist_nominal=d0, bin_dist_perturbed=[round(lo, 3), round(hi, 3)], perturb=P, checks=ok, all_ok=all(ok.values()))


def _geom_only(key, view, w):
    """check_plan의 순수 기하 부분(격자 안 씀): 명목 여유·오차 섞은 거리 범위."""
    m = w['manifest']
    fronts = bin_fronts(m)
    t1, mv = plan_numbers(view)
    import itertools
    P = PERTURB
    sx, sy, sth = START_LAYOUT
    ex, ey = sx + mv * math.cos(sth + math.radians(t1)), sy + mv * math.sin(sth + math.radians(t1))
    ev = layout_to_map(m, ex, ey)
    d0 = [math.hypot(f[0] - ev[0], f[1] - ev[1]) for f in fronts.values()]
    if not all(R_MIN + MARGIN <= round(v, 3) <= R_MAX - MARGIN for v in d0):
        return dict(ok=False, hi=max(d0))
    lo, hi = 9., 0.
    for dx, dy, dth, ts, ms in itertools.product((-P['start_xy'], 0, P['start_xy']), (-P['start_xy'], 0, P['start_xy']),
                                                (-P['start_deg'], 0, P['start_deg']), P['turn_scale'], P['move_scale']):
        h1 = sth + math.radians(dth) + math.radians(t1) * ts
        px, py = layout_to_map(m, sx + dx + mv * ms * math.cos(h1), sy + dy + mv * ms * math.sin(h1))
        for f in fronts.values():
            d = math.hypot(f[0] - px, f[1] - py); lo, hi = min(lo, d), max(hi, d)
    return dict(ok=R_MIN <= lo and hi <= R_MAX, hi=hi)


def overview(res):
    from PIL import Image, ImageDraw
    tiles = []
    for key, r in res.items():
        w = C.load_world(WORLDS[key])
        g = w['grid']
        img = Image.fromarray(np.where(g, 60, 255).astype(np.uint8)[::-1]).convert('RGB').resize((g.shape[1] * 3, g.shape[0] * 3), Image.NEAREST)
        d = ImageDraw.Draw(img)
        ox, oy = w['origin']

        def px(x, y):
            return ((x - ox) / C.RES * 3, (g.shape[0] - (y - oy) / C.RES) * 3)
        for c in r['candidates']:
            if c.get('verdict') == 'runnable':
                p = px(*c['map'][:2]); d.rectangle([p[0] - 2, p[1] - 2, p[0] + 2, p[1] + 2], fill=(120, 200, 120))
        s = px(*r['start_map'][:2]); d.ellipse([s[0] - 5, s[1] - 5, s[0] + 5, s[1] + 5], fill=(0, 140, 0))
        if r['best']:
            b = px(*r['best']['map'][:2]); d.ellipse([b[0] - 6, b[1] - 6, b[0] + 6, b[1] + 6], outline=(220, 0, 0), width=3)
        d.text((5, 5), key, fill=(0, 0, 255))
        tiles.append(img)
    W = sum(t.width for t in tiles) + 10 * (len(tiles) - 1)
    out = Image.new('RGB', (W, max(t.height for t in tiles)), 'white')
    x = 0
    for t in tiles:
        out.paste(t, (x, 0)); x += t.width + 10
    out.save(OUT / 'overview.png')


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    res = {k: evaluate(k) for k in 'ABC'}
    worlds = {k: C.load_world(WORLDS[k]) for k in 'ABC'}
    first = {k: check_plan(k, FIRST_PICK, worlds[k]) for k in 'ABC'}
    common = set.intersection(*[{tuple(c['layout']) for c in res[k]['candidates'] if c.get('verdict') == 'runnable' and c.get('path_len')}
                                for k in 'ABC'])
    plen = {k: {tuple(c['layout']): c['path_len'] for c in res[k]['candidates'] if c.get('path_len')} for k in 'ABC'}
    # 1) 순수 기하(명목 여유·오차 섞은 거리)만 세 지도 모두 통과하는 후보 → 2) 고르기 순서로 정렬 → 3) 그 순서대로 격자 검사(한 개
    # 3.4 s)를 해서 처음 N_KEEP개 통과한 것만 남김. 고른 자리는 '전부 검사 뒤 정렬'과 같음(정렬 열쇠가 기하 값뿐이라서).
    N_KEEP = 3
    geo = []
    for v in common:
        geo_ok, hi = True, 0.
        for k in 'ABC':
            r = _geom_only(k, v, worlds[k])
            if not r['ok']:
                geo_ok = False
                break
            hi = max(hi, r['hi'])
        if geo_ok:
            geo.append((max(plen[k][v] for k in 'ABC'), hi, v))
    geo.sort(key=lambda t: (t[0], t[1]))
    scored, n_grid_checked = [], 0
    for pmax, hi, v in geo:
        pl = {}
        for k in 'ABC':
            pl[k] = check_plan(k, v, worlds[k])
            if not pl[k]['all_ok']:
                break
        n_grid_checked += 1
        if len(pl) == 3 and all(p['all_ok'] for p in pl.values()):
            scored.append((pmax, max(p['bin_dist_perturbed'][1] for p in pl.values()), v, pl))
            if len(scored) >= N_KEEP:
                break
    view = scored[0][2] if scored else None
    for k in res:
        res[k]['plan_first_pick'] = first[k]
        res[k]['plan'] = scored[0][3][k] if scored else None
    doc = dict(schema='firstbin_view_v1', view_layout=list(view) if view else None, n_common_runnable=len(common),
               n_geometry_ok=len(geo), n_grid_checked=n_grid_checked, n_view_all_ok_found=len(scored),
               alternatives=[dict(layout=list(t[2]), max_path_len=t[0], max_perturbed_dist=t[1]) for t in scored[1:]],
               view_rule='세 지도 모두 check_plan 전부 통과 → 경로 길이 최댓값 최소 → 오차 섞은 최대 거리 최소 (결과 본 뒤 바꿈, FIRST_PICK 기록)',
               start_layout=list(START_LAYOUT), first_pick=list(FIRST_PICK), script=str(Path(__file__).relative_to(ROOT)), script_sha256=C.sha(__file__),
               core_sha256=C.sha(C.__file__), r_range=[R_MIN, R_MAX], margin=MARGIN, bin_half_depth=BIN_HALF_DEPTH,
               notes=[C.NOTE_BIN, C.NOTE_N1, '모의(Nav2) 실행 전 사전 계산. 낮은 물품(라이다 .132 아래)은 세계에 없음 — 설계서 §위험'],
               maps=res)
    (OUT / 'result.json').write_text(json.dumps(doc, ensure_ascii=False, indent=1))
    overview(res)
    for k, r in res.items():
        b = r['best']
        print(k, '출발→앞면', r['start_to_bin_front'], '| 범위 안', r['n_in_range'], 'runnable', r['n_runnable'],
              '| 고른 자리', None if not b else (b['layout'], b['map'], b['bin_dist'], b['goal_clearance'], b['inflation_cost'], b['path_len']))
        print('   계획', json.dumps(r['plan'], ensure_ascii=False))


if __name__ == '__main__':
    main()
