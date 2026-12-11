#!/usr/bin/env python3
"""APPROACH-LOWOBS-01 후보 재생: 후보 search_spin의 순수 함수(lowobs_frame·lowobs_clear_foot·lowobs_band·lowobs_item_r)를 그대로 써서
기록된 '다시 재기 전 접근' 장(stage drive:…)만 넣고(실행본도 접근 중에만 깊이 처리) 장마다 남은 접근 띠의 확인된 장애물 칸을 센다.
카메라 자세·가짜 상자는 ../replay_corridor.py와 같음. 기록은 2 Hz(실행본 처리 간격 .3 s보다 느림 → 검출 늦음 쪽, 보수적).
사용: replay_cand.py <SS 파일> <회차 approach 폴더> [--box rel:s,l,w,d,h] [--stop-x .42] [--item-r R]"""
import sys, os, json, math, argparse, importlib.util
import numpy as np, cv2
HERE = os.path.dirname(os.path.abspath(__file__))
R = os.path.expanduser('~/waffle-mpx-lyrical')
sys.path.insert(0, R + '/lessons/13-react/demo_nav_pick_test_20261207/pi'); sys.path.insert(0, R + '/lessons/13-react')
sys.path.insert(0, os.path.dirname(HERE))
import replay_corridor as RC   # noqa: E402


def load_ss(path):
    spec = importlib.util.spec_from_file_location('ss_cand', path)
    m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m)
    return m


ALIGN_DEG = 4.0


def run(SS, ep, stop_x=0.42, box_rel=None, item_r=None):
    rows = [json.loads(l) for l in open(os.path.join(ep, 'frames.jsonl'))]
    epj = json.load(open(os.path.join(ep, 'episode.json')))
    K = epj['camera']['K']
    if item_r is None:
        item_r = SS.lowobs_item_r(epj.get('item'), epj.get('orientation') or 'standing')
    l1x = RC.link1_x()
    drv = [r for r in rows if (r.get('stage') or '').startswith('drive:') and r.get('target_odom')]
    # v2(12-11): 실제 코드는 drive_to의 처음 회전(rotate)이 끝난 뒤 반복에서만 lowobs_tick → 회전 중 장 빼고, 목표 방향과 ALIGN_DEG 안이 된 첫 장부터
    def _off(r):
        x, y, th = r['odom']; tg = r['target_odom']
        return abs(math.degrees(math.remainder(math.atan2(tg[1] - y, tg[0] - x) - th, 2 * math.pi)))
    k0 = next((k for k, r in enumerate(drv) if _off(r) < ALIGN_DEG), len(drv))
    rot_frames = k0
    drv = drv[k0:]
    if not drv:
        return dict(ep=ep, frames=0, rot_frames=rot_frames, max_hits=0, first_hit=None, item_r=None, box=None, side=None)
    box = side = None
    if box_rel:
        s_, l_, w_, d_, h_ = box_rel
        r0 = drv[0]; x, y, th = r0['odom']; tg = r0['target_odom']; hd = math.atan2(tg[1] - y, tg[0] - x)
        cx, cy = x + math.cos(hd) * s_ - math.sin(hd) * l_, y + math.sin(hd) * s_ + math.cos(hd) * l_
        box = [cx - w_ / 2, cx + w_ / 2, cy - d_ / 2, cy + d_ / 2, h_]
        by = -math.sin(th) * (cx - x) + math.cos(th) * (cy - y)   # 첫 접근 장 차체 기준 옆(+ = 왼쪽)
        side = '왼쪽' if by > 0.03 else ('오른쪽' if by < -0.03 else '가운데')
    cnt = {}; res = []
    for r in drv:
        x, y, th = r['odom']
        SS.lowobs_clear_foot(cnt, x, y, th)
        p = os.path.join(ep, 'frames', f"{r['i']:06d}_depth.png")
        if os.path.exists(p):
            dep = cv2.imread(p, cv2.IMREAD_UNCHANGED)
            T = RC.T_odom_cam(r)
            if box is not None:
                dep, _ = RC.draw_box(dep, K, T, box)
            SS.lowobs_frame(cnt, dep, K, T.tolist())
        tg = r['target_odom']
        D = max(0.0, math.dist((x, y), tg) - (stop_x + l1x))
        hits = SS.lowobs_band(cnt, x, y, tg, D, item_r)
        bd = None
        if box is not None:   # 상자 가까운 면까지 범퍼 앞 거리(지금 장)
            hd = math.atan2(tg[1] - y, tg[0] - x)
            cxx, cyy = (box[0] + box[1]) / 2 - x, (box[2] + box[3]) / 2 - y
            bd = math.cos(hd) * cxx + math.sin(hd) * cyy - (box[1] - box[0]) / 2 - SS.FOOT[1]
        res.append(dict(i=r['i'], D=round(D, 3), hits=len(hits), near=None if not hits else round(hits[0][3], 3),
                        box_ahead=None if bd is None else round(bd, 3)))
    first = next((q for q in res if q['hits']), None)
    return dict(ep=ep, frames=len(res), rot_frames=rot_frames, max_hits=max((q['hits'] for q in res), default=0), first_hit=first,
                item_r=round(item_r, 3), box=box and [round(v, 3) for v in box], side=side)


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('ss'); ap.add_argument('ep')
    ap.add_argument('--box', default=None); ap.add_argument('--stop-x', type=float, default=0.42)
    ap.add_argument('--item-r', type=float, default=None)
    a = ap.parse_args()
    SS = load_ss(a.ss)
    br = [float(v) for v in a.box[4:].split(',')] if a.box else None
    out = run(SS, a.ep, a.stop_x, br, a.item_r)
    out.update(box_rel=br, stop_x=a.stop_x)
    print(json.dumps(out, ensure_ascii=False))
