"""ROAM-SEARCH-01 (a) 기억 표 — 순수 계산(ROS 없음). search_spin이 부른다.

Lv3 12-11 판정(설계 21df8d92) 조건:
- Q1 기억은 '갈 곳 힌트'만. 집기는 도착 뒤 다시 본 값(confirm)과 YOLO로만 한다.
- Q4 기억 위치는 LO 보정과 같은 G로 옮긴다(drift). 도착해서 ±ARRIVE_R 안에 없으면 지운다(drop_near).
- '물품 없음' 칸(본 빈 바닥)은 이번 단위에서 만들지 않는다(다음 보기 자리 탐색 (b)에서 Q2 유효 범위 조건과 함께).

기억하는 것
- items: 물품 기준(그 실행의 물품 꼭대기 범위·폭·색)에 맞는 깊이 덩어리. 같은 자리(±MERGE_R)에 NEED_N장 넘게 보여야 힌트.
  - 수거함 찾기(보기 자세, 정면에서 j4 −.20) 회전 중: 거리 R_MIN~HINT_MAX.
  - 물품 찾기(정면 자세) 회전 중: ITEM_R_FAR(1.40) 밖 '먼 의심'(화면 위에 잘린 것 포함, cut_suspect와 같은 조건).
- tags: 본 수거함 태그 번호와 수거함 중심(odom). 다음 물품 실행에 파일로 넘김(같은 launch일 때만 — odom이 이어짐).
"""
import json
import math
import os

# HINT_MAX 근거(artifacts/roam_v1/fov_far.py, FK + 공장 K 640×360 + cam_fix 4.35±.8°):
#   보기 자세는 바닥 위 1 cm가 4 m까지 화면 안, 세운 콜라·초코·포켓볼 전체는 .5~1.6 m 화면 안(far_look_v1/fov.txt).
#   2.0 m에서 세운 콜라 폭 .0525 m는 약 12 px(fx 454) — 덩어리로 잡히는 최소 크기 근처라 그 밖은 힌트로 안 씀.
#   1.6~2.0 m는 꼭대기가 화면 안이 아닐 수 있으나 힌트(갈 곳)로만 쓰고 집기 판단은 도착 뒤 다시 봄(Q1).
#   정면 자세(물품 찾기 회전)는 바닥 위 1 cm가 1.58~1.72 m(기울기 ±.8°)까지만 화면 안 → 먼 의심은 1.40~그 안에서만 생김.
HINT_MAX = 2.0
MERGE_R = 0.08      # 같은 덩어리로 묶는 거리(search_cont dismissed·cut_suspect와 같은 값)
NEED_N = 2          # 힌트가 되는 최소 장 수(한 장 깊이 잡음은 힌트로 안 씀)
ARRIVE_R = 0.10     # Lv3 Q4: 도착해서 이 안에 없으면 지움(confirm near_r와 같은 값)
STANDOFF = 0.60     # 힌트 앞 멈출 거리(정면 자세 물품 찾기 R .35~.90 가운데)
STANDOFFS = (STANDOFF, 0.80)   # 설 자리 거리 후보: .60 먼저, 막히면 .80(R_MAX .90 안 여유 .10)
TAG_MERGE_R = 0.30  # 같은 번호 태그 위치를 새 값으로 바꾸는 기준(수거함 폭 .245)
NEAR_NO_MOVE = 0.90  # 이 안 힌트는 가지 않고 서서 돌아 봄(정면 자세 물품 찾기 OAR R_MAX .90 — 돌면 화면에 듦)
VIEW_ANGLES = (0, 30, -30, 60, -60, 90, -90)   # 힌트 둘레 설 자리 후보(직선 쪽부터, 30° 간격 — 앞 자리가 막힐 때 옆)


def item_like(f, r_lo, r_hi, W=None, H=None, top_max=None, w_lim=None):
    """find_roi 한 장 결과 f에서 물품 기준 덩어리(후보, 또는 '거리'로만 빠진 것, 또는 화면 위에만 잘려 '높이'·'거리'로 빠진 것) 목록.
    W·H(화면 크기)를 주면 '화면 가장자리에 걸림'은 위 변에만 걸린 것만 받음(cut_suspect와 같은 조건). 거리 r_lo~r_hi만."""
    out = []
    for c in f.get('candidates') or []:
        if c.get('xy') is not None and r_lo <= c.get('dist', 9) <= r_hi:
            out.append(c)
    for c in f.get('rejected') or []:
        if c.get('xy') is None or c.get('dist') is None:
            continue
        w = set(c.get('why') or [])
        if not w <= {'거리', '화면 가장자리에 걸림', '높이'}:
            continue
        edge = '화면 가장자리에 걸림' in w
        if edge:
            if W is None or 'roi' not in c:
                continue
            x, y, cw, ch = c['roi']
            if not (y == 0 and x > 0 and x + cw < W and y + ch < H):
                continue
        elif '높이' in w:   # 다 보이는데 높이가 안 맞으면 물품 아님(잘려야만 높이를 봐줌)
            continue
        if top_max is not None and c.get('top', 9) > top_max:
            continue
        if w_lim is not None and not (w_lim[0] <= c.get('width', 0) <= w_lim[1]):
            continue
        if r_lo <= c['dist'] <= r_hi:
            out.append(c)
    return out


class RejStats:
    """3의 제안(12-11): 한 바퀴에서 빠진 덩어리 이유별 수와 가까운 5개 — 기록만(동작 안 바꿈)."""

    def __init__(self, keep=5):
        self.keep = keep
        self.by_why = {}
        self.near = []
        self.frames = 0

    def add(self, f):
        self.frames += 1
        for c in f.get('rejected') or []:
            for w in c.get('why') or ['(이유 없음)']:
                k = str(w).split('(')[0].strip()
                self.by_why[k] = self.by_why.get(k, 0) + 1
            if c.get('dist') is not None:
                self.near.append(dict(xy=None if c.get('xy') is None else [round(v, 3) for v in c['xy']], dist=round(c['dist'], 3),
                                      top=None if c.get('top') is None else round(c['top'], 3),
                                      width=None if c.get('width') is None else round(c['width'], 3), why=list(c.get('why') or [])))
                self.near.sort(key=lambda q: q['dist'])
                del self.near[self.keep:]

    def summary(self):
        return dict(frames=self.frames, rejected_by_why=dict(sorted(self.by_why.items(), key=lambda kv: -kv[1])), nearest=self.near)


class Mem:
    def __init__(self):
        self.items = []   # dict(xy, n, dist, width, top, src, t)
        self.tags = {}    # id -> dict(xy, n, t)

    # --- 넣기 ---
    def add_blob(self, xy, dist, width, top, src, t=None):
        xy = (float(xy[0]), float(xy[1]))
        for it in self.items:
            if math.dist(it['xy'], xy) <= MERGE_R:
                n = it['n']
                it['xy'] = ((it['xy'][0] * n + xy[0]) / (n + 1), (it['xy'][1] * n + xy[1]) / (n + 1))
                it['n'] = n + 1
                it['dist'] = min(it['dist'], round(float(dist), 3))
                if src not in it['src']:
                    it['src'].append(src)
                it['t'] = t
                return it
        it = dict(xy=xy, n=1, dist=round(float(dist), 3), width=round(float(width), 3), top=round(float(top), 3), src=[src], t=t)
        self.items.append(it)
        return it

    def add_tag(self, tag_id, xy, t=None):
        tag_id = int(tag_id); xy = (float(xy[0]), float(xy[1]))
        old = self.tags.get(tag_id)
        if old is not None and math.dist(old['xy'], xy) <= TAG_MERGE_R:
            n = old['n']
            old['xy'] = ((old['xy'][0] * n + xy[0]) / (n + 1), (old['xy'][1] * n + xy[1]) / (n + 1))
            old['n'] = n + 1; old['t'] = t
        else:   # 처음 보거나 많이 다르면 새 값(같은 번호 수거함은 하나)
            self.tags[tag_id] = dict(xy=xy, n=1, t=t)

    # --- 쓰기 ---
    def hints(self, here=None, avoid=None, dismissed=(), need=NEED_N, min_dist=None):
        """힌트(NEED_N장 넘게 본 덩어리) — avoid 원 안·dismissed(±MERGE_R) 빼고, here가 있으면 가까운 순."""
        out = []
        for it in self.items:
            if it['n'] < need:
                continue
            if avoid is not None and math.dist(it['xy'], avoid[0]) < avoid[1]:
                continue
            if any(math.dist(it['xy'], q) <= MERGE_R for q in dismissed):
                continue
            if here is not None and min_dist is not None and math.dist(it['xy'], here) < min_dist:
                continue
            out.append(it)
        if here is not None:
            out.sort(key=lambda it: math.dist(it['xy'], here))
        return out

    def drop_near(self, xy, r=ARRIVE_R):
        """Lv3 Q4: 도착해서 다시 봤는데 없으면 그 자리 힌트를 지움 → 지운 수."""
        n0 = len(self.items)
        self.items = [it for it in self.items if math.dist(it['xy'], xy) > r]
        return n0 - len(self.items)

    def drift(self, apply_pt):
        """LO 보정 G를 기억 위치에도(apply_pt = lambda p: NS.apply_pt(G, p))."""
        for it in self.items:
            it['xy'] = tuple(float(v) for v in apply_pt(it['xy']))
        for v in self.tags.values():
            v['xy'] = tuple(float(q) for q in apply_pt(v['xy']))

    def summary(self):
        return dict(items=len(self.items), hints=len(self.hints()), tags={k: [round(v['xy'][0], 3), round(v['xy'][1], 3)] for k, v in sorted(self.tags.items())})

    # --- 파일(다음 물품 실행으로 넘김) ---
    def save(self, path, launch):
        d = dict(v=1, launch=launch, items=[dict(it, xy=[round(it['xy'][0], 4), round(it['xy'][1], 4)]) for it in self.items],
                 tags={str(k): dict(v, xy=[round(v['xy'][0], 4), round(v['xy'][1], 4)]) for k, v in self.tags.items()})
        tmp = path + '.tmp'
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        with open(tmp, 'w') as f:
            f.write(json.dumps(d, ensure_ascii=False, indent=1))
        os.replace(tmp, path)

    @classmethod
    def load(cls, path, launch):
        """(Mem, 이유). 파일 없음·모양 틀림·다른 launch(odom 원점이 다름)면 빈 표."""
        m = cls()
        if not path or not os.path.exists(path):
            return m, '기억 파일 없음 → 빈 표로 시작'
        try:
            d = json.load(open(path))
            if d.get('launch') != launch:
                return m, f'다른 launch의 기억({d.get("launch")}) → odom 원점이 달라 안 씀, 빈 표로 시작'
            for it in d.get('items') or []:
                m.items.append(dict(it, xy=(float(it['xy'][0]), float(it['xy'][1])), src=list(it.get('src') or [])))
            for k, v in (d.get('tags') or {}).items():
                m.tags[int(k)] = dict(v, xy=(float(v['xy'][0]), float(v['xy'][1])))
        except (ValueError, KeyError, TypeError, OSError) as e:
            return cls(), f'기억 파일 모양 틀림({e.__class__.__name__}) → 빈 표로 시작'
        return m, f'같은 launch 기억 읽음(덩어리 {len(m.items)}, 태그 {sorted(m.tags)})'


def view_spots(here, target, standoffs=STANDOFFS, near=NEAR_NO_MOVE, angles=VIEW_ANGLES):
    """here(x, y)에서 target을 보러 설 자리 후보 [(x, y, heading)…]: target 둘레 standoff 원 위, here→target 직선 쪽부터
    ±angles(도) 순, 각 방향에서 가까운 거리부터(앞 자리가 다른 물품·벽·못 본 칸에 걸리면 옆·조금 먼 자리).
    이미 near 안이면 [](서서 돌기만 — 정면 자세 물품 찾기 R_MAX 안)."""
    dx, dy = target[0] - here[0], target[1] - here[1]
    if math.hypot(dx, dy) <= near:
        return []
    base = math.atan2(dy, dx)
    out = []
    for a in angles:
        hd = base + math.radians(a)
        for so in standoffs:
            out.append((target[0] - so * math.cos(hd), target[1] - so * math.sin(hd), hd))
    return out
