"""ROAM-SEARCH-01 (a)·02 기억 표 — 순수 계산(ROS 없음). search_spin이 부른다.

ROAM-SEARCH-02(12-11 오후, Lv3 Q1~Q6 조건부 승인, 요청서 ROAM_B_REQUEST_20261211.md):
- 다가가며 확인: 힌트로 가는 길을 STEP(.30)마다 멈춰 확인. D_NOT(.80) 안에서 확인 안 되고 물품 전체가 화면 안(in_view, 기울기 ±.8°)이면
  '확인 결과 대상 아님'. 화면 밖이면 '판정 못 함'(힌트 남김). 투명 nolabel은 아님 판정 안 함.
- 모든 종류 기억: 넣을 때 미션 물품 꼭대기 범위 합집합(union_top)으로, 쓸 때 그 실행 물품 기준(blob_fits)으로.
- 물품 없음 칸(Checked): 깊이 점이 모두 빈 바닥(|h| ≤ FLOOR_H)인 칸 E, 바닥 아닌 점이 있는 칸 J — 둘 다 물품 판정 고리(.35~.90)
  안이고 그 칸에 가장 큰 미션 물품을 세웠을 때 전체가 화면 안인 장에서만.
- 다음 보기 자리: 경기장(설치도 외곽을 출발 자세로 옮겨 .10 줄임, 라이다 벽과 .10 넘게 다른 쪽은 띠를 뺌) 안 아직 E·J가 아닌 칸을
  가장 많이 볼 본 바닥 자리(.25 격자, 제자리 회전 원 ROT_R) ÷ 길 길이.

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

import numpy as np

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

# ---- ROAM-SEARCH-02 ----
STEP = 0.30          # 다가갈 때 멈추는 간격(m) — Claude 제안값(Lv3 Q2)
D_NOT = 0.80         # 이 안에서 확인 안 되면(화면 조건 만족 시) '대상 아님' — Claude 제안값. 근거 far_look_v1/fov.txt: 정면 자세에서
                     # 꼭대기가 잘리기 시작하는 거리 세운 콜라 1.0·포켓볼 .85 m → .80이면 가장 짧은 포켓볼도 .05 여유
N_VIEW = 4           # 한 실행 다음 보기 자리 상한 — Claude 제안값(사용자 결정, Lv3 Q6)
RING = (0.35, 0.90)  # 물품 판정 고리(정면 자세 물품 찾기 OAR R_MIN·R_MAX)
FLOOR_H = 0.015      # 빈 바닥 문턱(nav_seen FLOOR_H와 같음). 가장 낮은 물품 꼭대기: 누운 초코에몽 .037~.045, 찌그러진 눕힘 p5 .032
                     # (crushed_candidate_v1) → 문턱과 .017 넘게 차이. 칸에 이보다 높은 점이 하나라도 있으면 그 칸은 '물품 없음'이 안 됨
TILTS = (-0.8, 0.0, 0.8)   # 카메라 기울기 불확실성(°, cam_fix 4.35 ± .8, Lv3 Q2) — 세 값 모두에서 화면 안이어야 함
VIEW_MARGIN_PX = 1.0
CYL_N = 8            # 물품 원기둥 테두리 점 수(위·아래 각각)
SPOT_GRID = 0.25     # 다음 보기 자리 후보 격자(m)
SPOT_MIN_MOVE = 0.20  # 지금 자리와 이보다 가까운 자리는 후보 아님
GAIN_MIN = 4         # 새로 볼 칸이 이보다 적으면 가지 않음 — 세운 콜라 바닥(지름 .0525)이 2.5 cm 칸 약 4.4개(Claude 제안값)
SPOT_PLAN_K = 4      # 점수 높은 자리부터 길 계산하는 수(Pi CPU — A* 한 번 수백 ms)
VIS_BIN_DEG = 3.0    # 보기 자리에서 라이다 벽 뒤 칸을 뺄 때 방향 칸
VIS_PAD = 0.05       # 벽 점보다 이만큼 넘게 먼 칸이 벽 뒤
LAYOUT_RECT = (0.075, 2.325, 0.045, 1.955)   # 설치도 외벽 중심선 x0,x1,y0,y1(nav_cfg/real_maps/p3_layout_nominal_v1.json walls W·E·S·N)
START_LAYOUT = (0.55, 0.55, 0.0)             # 출발 ▶(firstbin_view START_LAYOUT과 같음) — launch 때 odom 원점이 여기라고 둠
ARENA_SHRINK = 0.10  # Lv3 Q5: 출발 놓기 오차 ±.05 m·±5°와 odom 회전 과대를 흡수
SIDE_DIS = 0.10      # Lv3 Q5: 라이다 벽과 설치도 벽이 이만큼 넘게 다르면 그쪽은 탐색 안 함
SIDE_BAND = 0.30     # 벽 선 둘레 이 안 라이다 점으로 판정
SIDE_PCT = 20        # 안쪽 물체(수거함 등)를 덜 타게 낮은 백분위(벽은 가장 바깥 점)
SIDE_MIN_N = 10      # 이보다 적은 점이면 '안 보임'(판정 없이 설치도 그대로)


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
        self.items = []   # dict(xy, n, dist, width, top, src, t) (+ ROAM-02 top_lo·top_hi·red·cut·not_for)
        self.tags = {}    # id -> dict(xy, n, t)
        self.chk = None   # ROAM-02 Checked(--mem이고 물품 없음 칸을 쓸 때 search_spin이 만듦)
        self.arena = None  # ROAM-02 Arena

    # --- 넣기 ---
    def add_blob(self, xy, dist, width, top, src, t=None, red=None, cut=False):
        """ROAM-02: 잰 꼭대기 범위(top_lo·top_hi)·빨강 비율 최댓값(red)·위가 잘린 적(cut)도 같이(쓸 때 실행 물품으로 거름)."""
        xy = (float(xy[0]), float(xy[1]))
        top = round(float(top), 3)
        for it in self.items:
            if math.dist(it['xy'], xy) <= MERGE_R:
                n = it['n']
                it['xy'] = ((it['xy'][0] * n + xy[0]) / (n + 1), (it['xy'][1] * n + xy[1]) / (n + 1))
                it['n'] = n + 1
                it['dist'] = min(it['dist'], round(float(dist), 3))
                if src not in it['src']:
                    it['src'].append(src)
                it['t'] = t
                it['top_lo'] = min(it.get('top_lo', it['top']), top)
                it['top_hi'] = max(it.get('top_hi', it['top']), top)
                if red is not None:
                    it['red'] = round(max(float(red), it.get('red') or 0.0), 3)
                it['cut'] = bool(it.get('cut')) or bool(cut)
                return it
        it = dict(xy=xy, n=1, dist=round(float(dist), 3), width=round(float(width), 3), top=top, src=[src], t=t,
                  top_lo=top, top_hi=top, red=None if red is None else round(float(red), 3), cut=bool(cut), not_for=[])
        self.items.append(it)
        return it

    def add_tag(self, tag_id, xy, t=None, face=None):
        tag_id = int(tag_id); xy = (float(xy[0]), float(xy[1]))
        old = self.tags.get(tag_id)
        if old is not None and math.dist(old['xy'], xy) <= TAG_MERGE_R:
            n = old['n']
            old['xy'] = ((old['xy'][0] * n + xy[0]) / (n + 1), (old['xy'][1] * n + xy[1]) / (n + 1))
            old['n'] = n + 1; old['t'] = t
            if face is not None:   # BIN-FACE-01: 앞면 방향 평균(장 수 가중) 뒤 단위화
                f0 = old.get('face')
                fx, fy = (float(face[0]), float(face[1])) if f0 is None else (f0[0] * n + float(face[0]), f0[1] * n + float(face[1]))
                nn = math.hypot(fx, fy)
                if nn > 1e-6:
                    old['face'] = (fx / nn, fy / nn)
        else:   # 처음 보거나 많이 다르면 새 값(같은 번호 수거함은 하나)
            self.tags[tag_id] = dict(xy=xy, n=1, t=t)
            if face is not None:
                self.tags[tag_id]['face'] = (float(face[0]), float(face[1]))

    # --- 쓰기 ---
    def hints(self, here=None, avoid=None, dismissed=(), need=NEED_N, min_dist=None, crit=None, kind=None):
        """힌트(NEED_N장 넘게 본 덩어리) — avoid 원 안·dismissed(±MERGE_R) 빼고, here가 있으면 가까운 순.
        ROAM-02: crit(it)이 False면 뺌(실행 물품 기준), kind가 그 덩어리의 not_for에 있으면 뺌('대상 아님' 판정 받은 종류)."""
        out = []
        for it in self.items:
            if it['n'] < need:
                continue
            if crit is not None and not crit(it):
                continue
            if kind is not None and kind in (it.get('not_for') or ()):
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

    def mark_not(self, xy, kind, r=ARRIVE_R):
        """ROAM-02 '확인 결과 대상 아님': 그 자리 덩어리를 지우지 않고 이 종류만 뺌(다른 종류 물품일 수 있음 — 모든 종류 기억). → 표시한 수."""
        n = 0
        for it in self.items:
            if math.dist(it['xy'], xy) <= r:
                nf = it.setdefault('not_for', [])
                if kind not in nf:
                    nf.append(kind)
                n += 1
        return n

    def prune_not(self, names):
        """Lv3 ROAM-02 판정 1: 미션 물품 이름(names) 모두가 not_for에 든 덩어리는 지움(목록 정리 — 어느 실행도 힌트로 안 쓰므로 동작 같음). → 지운 수."""
        names = set(names or ())
        if not names:
            return 0
        n0 = len(self.items)
        self.items = [it for it in self.items if not names <= set(it.get('not_for') or ())]
        return n0 - len(self.items)

    def drift(self, apply_pt, G=None):
        """LO 보정 G를 기억 위치에도(apply_pt = lambda p: NS.apply_pt(G, p)). ROAM-02: G(3×3)를 주면 확인 칸·경기장도."""
        for it in self.items:
            it['xy'] = tuple(float(v) for v in apply_pt(it['xy']))
        o0, o1 = apply_pt((0.0, 0.0)), apply_pt((1.0, 0.0))   # BIN-FACE-01: 앞면 방향도 같은 회전
        rot = math.atan2(o1[1] - o0[1], o1[0] - o0[0])
        for v in self.tags.values():
            v['xy'] = tuple(float(q) for q in apply_pt(v['xy']))
            if v.get('face') is not None:
                c_, s_ = math.cos(rot), math.sin(rot)
                v['face'] = (c_ * v['face'][0] - s_ * v['face'][1], s_ * v['face'][0] + c_ * v['face'][1])
        if G is not None and getattr(self, 'chk', None) is not None:
            self.chk.drift(G)
        if getattr(self, 'arena', None) is not None:
            self.arena.drift(apply_pt)

    def bin_tag_xy(self, tag_id):
        """BIN-TAG-INFER-01: 수거함 태그 위치 → (xy, '본'|'추론', 이유) 또는 (None, None, 이유). 본 것이 먼저."""
        tag_id = int(tag_id)
        if tag_id in self.tags:
            return self.tags[tag_id]['xy'], '본', f'태그 {tag_id}를 본 기억'
        inf, why = infer_bin_tag(self.tags, getattr(self, 'arena', None))
        if inf is not None and inf['id'] == tag_id and inf.get('xy') is not None:
            return inf['xy'], '추론', why
        return None, None, why

    def bin_tag_face(self, tag_id):
        """BIN-FACE-01: 앞면 방향 (fx, fy) 또는 None. 본 태그는 그 값, 추론 태그는 이웃 두 태그 앞면 평균."""
        tag_id = int(tag_id)
        if tag_id in self.tags:
            f = self.tags[tag_id].get('face')
            return None if f is None else (float(f[0]), float(f[1]))
        fs = [v['face'] for k, v in self.tags.items() if int(k) in BIN_TAG_IDS and v.get('face') is not None]
        if not fs:
            return None
        fx, fy = sum(f[0] for f in fs), sum(f[1] for f in fs)
        n = math.hypot(fx, fy)
        return None if n < 1e-6 else (fx / n, fy / n)

    def bin_tag_alts(self, tag_id):
        """INFER-ALT-01: 못 본 태그의 후보 자리 [xy…](추론이 하나로 정해지면 그 하나, 칸에 못 맞추면 양쪽 끝 두 곳, 아니면 [])."""
        tag_id = int(tag_id)
        if tag_id in self.tags:
            return [self.tags[tag_id]['xy']]
        inf, _ = infer_bin_tag(self.tags, getattr(self, 'arena', None))
        if inf is None or inf['id'] != tag_id:
            return []
        if inf.get('xy') is not None:
            return [inf['xy']]
        return [tuple(p) for p in inf.get('alts') or []]

    def summary(self):
        d = dict(items=len(self.items), hints=len(self.hints()), tags={k: [round(v['xy'][0], 3), round(v['xy'][1], 3)] for k, v in sorted(self.tags.items())})
        inf, why_i = infer_bin_tag(self.tags, getattr(self, 'arena', None))   # BIN-TAG-INFER-01(기록만)
        d['tag_infer'] = None if inf is None else dict(id=inf['id'], xy=None if inf.get('xy') is None else [round(inf['xy'][0], 3), round(inf['xy'][1], 3)],
                                                       alts=[[round(p[0], 3), round(p[1], 3)] for p in inf.get('alts') or []], why=why_i)
        if getattr(self, 'chk', None) is not None:   # ROAM-02
            d.update(chk_E=len(self.chk.E), chk_J=len(self.chk.J), chk_frames=self.chk.frames,
                     not_for=sum(bool(it.get('not_for')) for it in self.items))
        if getattr(self, 'arena', None) is not None:
            d['arena_excl'] = dict(self.arena.excl)
        return d

    # --- 파일(다음 물품 실행으로 넘김) ---
    def save(self, path, launch):
        d = dict(v=2, launch=launch, items=[dict(it, xy=[round(it['xy'][0], 4), round(it['xy'][1], 4)]) for it in self.items],
                 tags={str(k): dict(v, xy=[round(v['xy'][0], 4), round(v['xy'][1], 4)]) for k, v in self.tags.items()})
        if getattr(self, 'chk', None) is not None:   # ROAM-02: 물품 없음 칸(미션 동안 유효)
            d['chk'] = self.chk.to_dict()
        if getattr(self, 'arena', None) is not None:
            d['arena'] = self.arena.to_dict()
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
            if d.get('chk') is not None:     # ROAM-02(v=1 파일엔 없음 → 없는 채로)
                m.chk = Checked.from_dict(d['chk'])
            if d.get('arena') is not None:
                m.arena = Arena.from_dict(d['arena'])
        except (ValueError, KeyError, TypeError, OSError) as e:
            return cls(), f'기억 파일 모양 틀림({e.__class__.__name__}) → 빈 표로 시작'
        extra = '' if getattr(m, 'chk', None) is None else f', 물품 없음 칸 {len(m.chk.E)}·판정 칸 {len(m.chk.J)}'
        return m, f'같은 launch 기억 읽음(덩어리 {len(m.items)}, 태그 {sorted(m.tags)}{extra})'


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



FACE_ANGLES = (0.0, 20.0, -20.0, 35.0, -35.0)   # BIN-FACE-01: 앞면 방향에서 벗어난 각(도) — 태그는 입구 쪽에서만 보임(Claude 제안값)
GO_MIN_MOVE = 0.20                               # BIN-FACE-01: 지금 자리에서 이보다 가까운 설 자리는 뺌(같은 자리에서 또 보기 방지 — Claude 제안값)


def face_spots(here, centre, face, standoffs, angles=FACE_ANGLES, min_move=GO_MIN_MOVE):
    """BIN-FACE-01: 수거함 centre 앞면(face 쪽) ±angles 방향 standoff 원 위 [(x, y, heading→centre)…]. here에서 min_move 안 자리는 뺌.
    face가 None이면 view_spots(here→centre 직선 쪽)에서 min_move 안 자리만 뺌."""
    if face is None:
        return [c for c in view_spots(here, centre, standoffs=standoffs, near=0.0) if math.dist(c[:2], here) >= min_move]
    base = math.atan2(face[1], face[0])
    out = []
    for a in angles:
        d = base + math.radians(a)
        for so in standoffs:
            x, y = centre[0] + so * math.cos(d), centre[1] + so * math.sin(d)
            if math.dist((x, y), here) >= min_move:
                out.append((x, y, math.atan2(centre[1] - y, centre[0] - x)))
    return out

# ===================== BIN-TAG-INFER-01(12-11 사용자) =====================
BIN_TAG_IDS = (30, 31, 32)                 # 경기장 수거함 태그(하나씩)
BIN_SLOT_Y = (0.5, 1.0, 1.5)               # 설치도 수거함 세 칸 중심 y(p3_layout_nominal_v1 bins, x 2.2)
SLOT_GAP = 0.50                            # 칸 간격(같은 파일)
SLOT_TOL = 0.20                            # 본 태그를 칸에 맞출 때 허용 어긋남(m, 칸 간격 절반 .25보다 작게 — Claude 제안값)
ALT_OUT_TOL = 0.30                         # INFER-ALT-01: 끝 후보가 설치도 사각형 밖으로 나가도 되는 여유(m, odom·출발 자세 오차 — Claude 제안값)
GAP_TOL = 0.15                             # 두 태그 거리와 칸 간격 차 허용(m, 태그 위치 오차 — Claude 제안값)


def infer_bin_tag(tags, arena=None):
    """tags: {번호: dict(xy=…)}(본 태그). → (추론 dict 또는 None, 이유).
    추론 dict = dict(id, xy, from_ids, slots, gap). 본 수거함 태그가 정확히 두 개일 때만."""
    seen = {int(k): v for k, v in tags.items() if int(k) in BIN_TAG_IDS}
    if len(seen) != 2:
        return None, f'본 수거함 태그 {sorted(seen)} — 두 개일 때만 나머지를 추론'
    (ka, va), (kb, vb) = sorted(seen.items())
    k3 = (set(BIN_TAG_IDS) - {ka, kb}).pop()
    pa, pb = va['xy'], vb['xy']
    gap = math.dist(pa, pb)
    if abs(gap - 2 * SLOT_GAP) <= GAP_TOL:   # 양 끝 칸 → 남은 칸은 가운데(경기장 방향 몰라도 됨)
        mid = ((pa[0] + pb[0]) / 2, (pa[1] + pb[1]) / 2)
        return dict(id=k3, xy=mid, from_ids=[ka, kb], slots='양 끝 → 가운데', gap=round(gap, 3)), f'{ka}·{kb}가 양 끝(거리 {gap:.2f} m) → {k3}는 가운데 칸'
    if abs(gap - SLOT_GAP) > GAP_TOL:
        return None, f'{ka}·{kb} 거리 {gap:.2f} m가 칸 간격 {SLOT_GAP}·{2 * SLOT_GAP} m와 안 맞음(± {GAP_TOL}) → 추론 안 함'
    if arena is None:
        return None, f'{ka}·{kb}가 이웃 칸(거리 {gap:.2f} m)인데 경기장 방향(--start-odom) 없음 → 남은 칸이 어느 쪽 끝인지 몰라 추론 안 함'
    L = arena.to_layout([pa, pb])
    ia = min(range(3), key=lambda i: abs(L[0][1] - BIN_SLOT_Y[i]))
    ib = min(range(3), key=lambda i: abs(L[1][1] - BIN_SLOT_Y[i]))
    da, db = abs(L[0][1] - BIN_SLOT_Y[ia]), abs(L[1][1] - BIN_SLOT_Y[ib])
    if ia == ib or abs(ia - ib) != 1 or max(da, db) > SLOT_TOL:
        # INFER-ALT-01(12-11 밤 실물 215707: 30·31 둘 다 칸 1, 어긋남 .22): 이웃인 것은 확실 → 남은 칸은 둘 중 한쪽 끝.
        # 설치도 밖(경기장 사각형 + ALT_OUT_TOL 밖)인 후보는 뺌. 자리 하나로 못 정하면 xy None + alts(가까운 순으로 가 봄).
        alts = [(pa[0] - (pb[0] - pa[0]), pa[1] - (pb[1] - pa[1])), (pb[0] + (pb[0] - pa[0]), pb[1] + (pb[1] - pa[1]))]
        keep = alts
        try:
            La = arena.to_layout(alts)
            x0, x1, y0, y1 = arena.rect
            keep = [p for p, q in zip(alts, La) if x0 - ALT_OUT_TOL <= q[0] <= x1 + ALT_OUT_TOL and y0 - ALT_OUT_TOL <= q[1] <= y1 + ALT_OUT_TOL]
        except Exception:   # noqa: BLE001
            keep = alts
        if len(keep) == 1:
            return (dict(id=k3, xy=keep[0], from_ids=[ka, kb], slots='끝 후보 중 경기장 안 하나', gap=round(gap, 3), alts=alts),
                    f'{ka}·{kb}를 칸에 못 맞췄지만(어긋남 {da:.2f}·{db:.2f} m) 이웃 → 양쪽 끝 중 경기장 안은 한 곳 → {k3}')
        return (dict(id=k3, xy=None, from_ids=[ka, kb], slots='끝 후보 둘', gap=round(gap, 3), alts=keep or alts),
                f'{ka}·{kb}를 칸에 못 맞춤(칸 {ia}·{ib}, 어긋남 {da:.2f}·{db:.2f} m > {SLOT_TOL}) → {k3}는 양쪽 끝 두 후보(가까운 곳부터)')
    ic = ({0, 1, 2} - {ia, ib}).pop()
    f = (ic - ia) / (ib - ia)
    xy = (pa[0] + (pb[0] - pa[0]) * f, pa[1] + (pb[1] - pa[1]) * f)
    return dict(id=k3, xy=xy, from_ids=[ka, kb], slots=[ia, ib, ic], gap=round(gap, 3)), f'{ka}(칸 {ia})·{kb}(칸 {ib}) → {k3}는 칸 {ic}'

# ===================== ROAM-SEARCH-02 =====================
def parse_kinds(s, item=None, orientation='standing'):
    """'coke250,pokeball_soda220_label:lying' → [(item, orientation)…]. 비었으면 그 실행 물품 하나(지금과 같음)."""
    out = []
    for w in (s or '').split(','):
        w = w.strip()
        if not w:
            continue
        name, _, ori = w.partition(':')
        out.append((name.strip(), (ori.strip() or 'standing')))
    if not out and item:
        out.append((item, orientation or 'standing'))
    return out


def union_top(kinds, lim_fn):
    """미션 물품 (이름, 자세)마다 lim_fn(이름, 자세) → (하한, 상한)의 합집합 (min 하한, max 상한). 하나도 없으면 None."""
    lims = [lim_fn(k, o) for k, o in kinds]
    lims = [x for x in lims if x is not None]
    if not lims:
        return None
    return min(x[0] for x in lims), max(x[1] for x in lims)


def biggest_cyl(kinds, cyl_fn):
    """화면 안 판정에 쓰는 가장 큰 미션 물품 원기둥 (반지름, 높이): cyl_fn(이름, 자세) → (반지름, 높이) 중 각각 최댓값. 없으면 None."""
    cs = [cyl_fn(k, o) for k, o in kinds]
    cs = [c for c in cs if c is not None]
    if not cs:
        return None
    return max(c[0] for c in cs), max(c[1] for c in cs)


def item_like_union(f, r_lo, r_hi, W, H, top_lo, top_hi, w_lim=None):
    """ROAM-02 모든 종류 기억: find_roi 한 장 f에서 미션 물품 꼭대기 합집합 [top_lo, top_hi]에 드는 덩어리.
    그 실행 물품 기준으로 '높이'·'색'·'거리'로 빠진 것도 받음(다른 종류일 수 있음). 화면 가장자리는 위 변에만 걸린 것만(잘림 → cut).
    → [dict(xy, dist, width, top, red, cut, cand)…] (cand = 그 실행 물품 후보였음)."""
    out = []
    for c in f.get('candidates') or []:
        if c.get('xy') is not None and r_lo <= c.get('dist', 9) <= r_hi:
            out.append(dict(xy=c['xy'], dist=c['dist'], width=c.get('width', 0.0), top=c.get('top', 0.0), red=c.get('red'), cut=False, cand=True, roi=c.get('roi')))
    for c in f.get('rejected') or []:
        if c.get('xy') is None or c.get('dist') is None:
            continue
        w = [str(x) for x in (c.get('why') or [])]
        core = {x for x in w if not x.startswith('색')}
        if not core <= {'거리', '화면 가장자리에 걸림', '높이'}:
            continue
        edge = '화면 가장자리에 걸림' in core
        if edge:
            if 'roi' not in c:
                continue
            x, y, cw, ch = c['roi']
            if not (y == 0 and x > 0 and x + cw < W and y + ch < H):
                continue
            if c.get('top', 9) > top_hi:
                continue
        elif not (top_lo <= c.get('top', -1) <= top_hi):
            continue
        if w_lim is not None and not (w_lim[0] <= c.get('width', 0) <= w_lim[1]):
            continue
        if r_lo <= c['dist'] <= r_hi:
            out.append(dict(xy=c['xy'], dist=c['dist'], width=c.get('width', 0.0), top=c.get('top', 0.0), red=c.get('red'), cut=edge, cand=False, roi=c.get('roi')))
    return out


def blob_fits(it, lim, red_min=None):
    """기억 덩어리가 그 실행 물품 기준(꼭대기 lim=(하한, 상한), 빨강 하한)에 맞나. 잴 때마다의 꼭대기 범위가 겹치면 맞음,
    위가 잘린 적이 있으면 하한은 안 봄. 빨강은 잰 값이 있을 때만(없으면 도착 뒤 confirm·YOLO가 판정)."""
    lo, hi = lim
    tlo, thi = it.get('top_lo', it['top']), it.get('top_hi', it['top'])
    if tlo > hi or (thi < lo and not it.get('cut')):
        return False
    if red_min is not None and it.get('red') is not None and it['red'] < red_min:
        return False
    return True


def _rx(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[1, 0, 0, 0], [0, c, -s, 0], [0, s, c, 0], [0, 0, 0, 1.0]])


def in_view_many(T, K, W, H, xy, r, hgt, tilts=TILTS, margin=VIEW_MARGIN_PX):
    """T(카메라 광학 → odom, cam_fix 적용한 값)에서 바닥 점 xy(M×2)마다 반지름 r·높이 hgt 원기둥(위·아래 테두리 CYL_N점씩)이
    기울기 tilts(° — cam_fix와 같은 카메라 x축 회전을 더함) 모두에서 화면 안(가장자리 margin px)인가 → bool(M)."""
    xy = np.atleast_2d(np.asarray(xy, float))
    M = len(xy)
    if M == 0:
        return np.zeros(0, bool)
    K = np.asarray(K, float).reshape(3, 3)
    ang = 2 * math.pi * np.arange(CYL_N) / CYL_N
    ring = np.stack([r * np.cos(ang), r * np.sin(ang)], 1)
    P = np.empty((M, 2 * CYL_N, 4))
    for zi, z in enumerate((0.0, hgt)):
        sl = slice(zi * CYL_N, (zi + 1) * CYL_N)
        P[:, sl, 0] = xy[:, None, 0] + ring[None, :, 0]
        P[:, sl, 1] = xy[:, None, 1] + ring[None, :, 1]
        P[:, sl, 2] = z
        P[:, sl, 3] = 1.0
    ok = np.ones(M, bool)
    T = np.asarray(T, float)
    for d in tilts:
        Ti = np.linalg.inv(T @ _rx(d))
        C = P @ Ti.T
        Z = C[..., 2]
        good = Z > 0.05
        Zs = np.where(good, Z, 1.0)
        u = K[0, 0] * C[..., 0] / Zs + K[0, 2]
        v = K[1, 1] * C[..., 1] / Zs + K[1, 2]
        good &= (u >= margin) & (u <= W - 1 - margin) & (v >= margin) & (v <= H - 1 - margin)
        ok &= good.all(1)
    return ok


def in_view(T, K, W, H, xy, r, hgt, tilts=TILTS, margin=VIEW_MARGIN_PX):
    return bool(in_view_many(T, K, W, H, [xy], r, hgt, tilts, margin)[0])


def view_ring(T_base_cam, K, W, H, r, hgt, tilts=TILTS, ring=RING, step=0.01):
    """정면을 볼 때(방향 0) 물품 전체가 화면 안인 base 거리 구간 ∩ ring → (lo, hi) 또는 None(보기 자리 점수용 추정).
    T_base_cam은 base → 카메라(cam_fix 적용). 실제 '확인 칸' 표시는 장마다 in_view_many로 정확히 함."""
    ds = np.arange(0.25, 1.80, step)
    ok = in_view_many(T_base_cam, K, W, H, np.stack([ds, np.zeros_like(ds)], 1), r, hgt, tilts)
    sel = ds[ok & (ds >= ring[0] - 1e-9) & (ds <= ring[1] + 1e-9)]
    if not len(sel):
        return None
    return float(sel.min()), float(sel.max())


class Checked:
    """ROAM-02 물품 없음 칸. 칸은 자기 map 프레임(2.5 cm), map→odom = M(LO 보정 G로 갱신 — 본 바닥 격자와 같은 방식).
    E: 물품 판정 고리 안·물품 전체 화면 안인 장에서 깊이 점이 모두 빈 바닥(|h| ≤ FLOOR_H)이었던 칸(= 물품 없음).
    J: 같은 조건에서 바닥 아닌 점이 있던 칸(무언가 있음 — 그 장에서 물품 찾기가 이미 판정함). 다음 보기 자리는 E·J 아닌 칸을 셈."""

    def __init__(self, cell=0.025):
        self.cell = cell
        self.E, self.J = set(), set()
        self.M = np.eye(3)
        self.frames = 0
        self.ms = 0.0

    def _to_map(self, xy):
        c, s = self.M[0, 0], self.M[1, 0]
        tx, ty = self.M[0, 2], self.M[1, 2]
        xy = np.atleast_2d(np.asarray(xy, float))
        x, y = xy[:, 0] - tx, xy[:, 1] - ty
        return np.stack([c * x + s * y, -s * x + c * y], 1)

    def to_odom(self, xy):
        xy = np.atleast_2d(np.asarray(xy, float))
        return xy @ self.M[:2, :2].T + self.M[:2, 2]

    def drift(self, G):
        self.M = np.asarray(G, float) @ self.M

    def key(self, xy_odom):
        m = self._to_map([xy_odom])[0]
        return (math.floor(m[0] / self.cell), math.floor(m[1] / self.cell))

    def centers(self, keys):
        k = np.asarray(list(keys), float).reshape(-1, 2)
        return self.to_odom((k + 0.5) * self.cell)

    def mark(self, P, h, base_xy, T, K, W, H, cyl, ring=RING, tilts=TILTS):
        """한 장의 odom 점 P(N×3)·바닥 위 높이 h(N). → (새 E, 새 J). h가 None이면(바닥 평면 못 맞춤) 아무것도 안 함."""
        if h is None or P is None or not len(P):
            return 0, 0
        xy = self._to_map(np.asarray(P, float)[:, :2])
        keys = np.floor(xy / self.cell).astype(np.int64)
        uk, inv = np.unique(keys, axis=0, return_inverse=True)
        inv = np.asarray(inv).reshape(-1)
        nonfloor = np.zeros(len(uk), bool)
        np.logical_or.at(nonfloor, inv, np.abs(np.asarray(h, float)) > FLOOR_H)
        cen = self.to_odom((uk + 0.5) * self.cell)
        d = np.hypot(cen[:, 0] - base_xy[0], cen[:, 1] - base_xy[1])
        sel = (d >= ring[0]) & (d <= ring[1])
        if not sel.any():
            self.frames += 1
            return 0, 0
        iv = np.zeros(len(uk), bool)
        iv[sel] = in_view_many(T, K, W, H, cen[sel], cyl[0], cyl[1], tilts)
        sel &= iv
        e0, j0 = len(self.E), len(self.J)
        self.E |= set(map(tuple, uk[sel & ~nonfloor].tolist()))
        self.J |= set(map(tuple, uk[sel & nonfloor].tolist()))
        self.frames += 1
        return len(self.E) - e0, len(self.J) - j0

    def to_dict(self):
        return dict(cell=self.cell, M=np.round(self.M, 6).tolist(), E=sorted(self.E), J=sorted(self.J), frames=self.frames)

    @classmethod
    def from_dict(cls, d):
        c = cls(d.get('cell', 0.025))
        c.M = np.asarray(d['M'], float)
        c.E = set(tuple(k) for k in d.get('E') or [])
        c.J = set(tuple(k) for k in d.get('J') or [])
        c.frames = int(d.get('frames', 0))
        return c


SIDES = ('W', 'E', 'S', 'N')


class Arena:
    """ROAM-02 경기장(Lv3 Q5): 설치도 외벽(LAYOUT_RECT)을 '출발 자세 = launch odom 원점'으로 odom에 옮김. odom 위 기준점 두 개
    (설치도 원점·x축 1 m)를 LO 보정과 같이 옮겨 방향을 유지. 안쪽 ARENA_SHRINK, 라이다와 .10 넘게 다른 쪽은 그 띠를 뺌."""

    def __init__(self, p0, p1, rect=LAYOUT_RECT, shrink=ARENA_SHRINK, note=''):
        self.p0, self.p1 = tuple(map(float, p0)), tuple(map(float, p1))
        self.rect, self.shrink = tuple(rect), float(shrink)
        self.excl = {}        # 쪽 → 그 벽에서 뺄 띠 폭(m)
        self.sides = {}       # 쪽 → 마지막 라이다 판정 기록
        self.note = note

    @classmethod
    def from_start(cls, start_odom=(0.0, 0.0, 0.0), start_layout=START_LAYOUT, **kw):
        """start_odom = 출발 ▶에 있을 때의 odom 자세(launch 원점이면 0). 설치도 점 L → odom."""
        sx, sy, sth = start_layout
        ox, oy, oth = start_odom
        dth = oth - sth

        def L2O(L):
            dx, dy = L[0] - sx, L[1] - sy
            c, s = math.cos(dth), math.sin(dth)
            return (ox + c * dx - s * dy, oy + s * dx + c * dy)
        return cls(L2O((0.0, 0.0)), L2O((1.0, 0.0)), note=f'출발 ▶ 설치도 {start_layout} = odom {tuple(round(v, 3) for v in start_odom)} 가정', **kw)

    def drift(self, apply_pt):
        self.p0 = tuple(float(v) for v in apply_pt(self.p0))
        self.p1 = tuple(float(v) for v in apply_pt(self.p1))

    def to_layout(self, xy):
        xy = np.atleast_2d(np.asarray(xy, float))
        th = math.atan2(self.p1[1] - self.p0[1], self.p1[0] - self.p0[0])
        c, s = math.cos(th), math.sin(th)
        x, y = xy[:, 0] - self.p0[0], xy[:, 1] - self.p0[1]
        return np.stack([c * x + s * y, -s * x + c * y], 1)

    def to_odom(self, L):
        L = np.atleast_2d(np.asarray(L, float))
        th = math.atan2(self.p1[1] - self.p0[1], self.p1[0] - self.p0[0])
        c, s = math.cos(th), math.sin(th)
        return np.stack([self.p0[0] + c * L[:, 0] - s * L[:, 1], self.p0[1] + s * L[:, 0] + c * L[:, 1]], 1)

    def _side_d(self, L):
        x0, x1, y0, y1 = self.rect
        return dict(W=L[:, 0] - x0, E=x1 - L[:, 0], S=L[:, 1] - y0, N=y1 - L[:, 1])

    def inside(self, xy):
        L = self.to_layout(xy)
        sd = self._side_d(L)
        ok = np.ones(len(L), bool)
        for k in SIDES:
            ok &= sd[k] >= max(self.shrink, self.excl.get(k, 0.0))
        return ok

    def side_check(self, pts_odom, band=SIDE_BAND, pct=SIDE_PCT, min_n=SIDE_MIN_N, dis=SIDE_DIS, end=0.20):
        """라이다 점(odom)으로 네 외벽 확인(Lv3 Q5). 벽 선 ±band 안·벽 끝 end 안쪽 점의 '안쪽 거리' 하위 pct 백분위 = 벽 어긋남.
        |어긋남| > dis면 그 벽에서 |어긋남| + shrink 띠는 탐색 안 함(한번 정하면 그 미션 동안 유지). → 기록 dict."""
        P = np.atleast_2d(np.asarray(pts_odom, float))
        L = self.to_layout(P) if len(P) else np.zeros((0, 2))
        sd = self._side_d(L)
        x0, x1, y0, y1 = self.rect
        along = dict(W=(L[:, 1], y0 + end, y1 - end), E=(L[:, 1], y0 + end, y1 - end),
                     S=(L[:, 0], x0 + end, x1 - end), N=(L[:, 0], x0 + end, x1 - end))
        out = {}
        for k in SIDES:
            a_, lo, hi = along[k]
            m = (np.abs(sd[k]) <= band) & (a_ >= lo) & (a_ <= hi)
            n = int(m.sum())
            if n < min_n:
                out[k] = dict(n=n, status='안 보임')
            else:
                off = float(np.percentile(sd[k][m], pct))
                st = 'ok' if abs(off) <= dis else '다름'
                out[k] = dict(n=n, off=round(off, 3), status=st)
                if st == '다름':
                    self.excl[k] = max(self.excl.get(k, 0.0), abs(off) + self.shrink)
            if k in self.excl:
                out[k]['excl'] = round(self.excl[k], 3)
            self.sides[k] = out[k]
        return out

    def to_dict(self):
        return dict(p0=list(self.p0), p1=list(self.p1), rect=list(self.rect), shrink=self.shrink, excl=self.excl, sides=self.sides, note=self.note)

    @classmethod
    def from_dict(cls, d):
        a = cls(d['p0'], d['p1'], rect=d.get('rect', LAYOUT_RECT), shrink=d.get('shrink', ARENA_SHRINK), note=d.get('note', ''))
        a.excl = {k: float(v) for k, v in (d.get('excl') or {}).items()}
        a.sides = d.get('sides') or {}
        return a


def todo_cells(chk, arena):
    """경기장 안이면서 아직 E·J가 아닌 칸 → (키 목록, odom 중심 N×2). 칸은 chk 격자."""
    x0, x1, y0, y1 = arena.rect
    corners = arena.to_odom([(x0, y0), (x1, y0), (x1, y1), (x0, y1)])
    cm = chk._to_map(corners)
    lo = np.floor(cm.min(0) / chk.cell).astype(int)
    hi = np.floor(cm.max(0) / chk.cell).astype(int)
    gx, gy = np.meshgrid(np.arange(lo[0], hi[0] + 1), np.arange(lo[1], hi[1] + 1), indexing='ij')
    keys = np.stack([gx.ravel(), gy.ravel()], 1)
    cen = chk.to_odom((keys + 0.5) * chk.cell)
    m = arena.inside(cen)
    done = chk.E | chk.J
    if done:
        m &= np.array([tuple(k) not in done for k in keys.tolist()], bool)
    return keys[m], cen[m]


def visible_mask(spot, cells, wall_xy, rmax, bin_deg=VIS_BIN_DEG, pad=VIS_PAD):
    """spot에서 cells가 라이다 벽 점 뒤가 아닌가(방향 칸마다 가장 가까운 벽 점보다 pad 넘게 멀면 가림). 벽 점 없으면 모두 보임."""
    dx, dy = cells[:, 0] - spot[0], cells[:, 1] - spot[1]
    d = np.hypot(dx, dy)
    if wall_xy is None or not len(wall_xy):
        return np.ones(len(cells), bool)
    W = np.asarray(wall_xy, float)
    wd = np.hypot(W[:, 0] - spot[0], W[:, 1] - spot[1])
    keep = (wd > 0.05) & (wd <= rmax + pad + 0.05)
    nb = int(round(360 / bin_deg))
    minr = np.full(nb, np.inf)
    if keep.any():
        wb = (np.floor((np.degrees(np.arctan2(W[keep, 1] - spot[1], W[keep, 0] - spot[0])) % 360) / bin_deg).astype(int)) % nb
        np.minimum.at(minr, wb, wd[keep])
    cb = (np.floor((np.degrees(np.arctan2(dy, dx)) % 360) / bin_deg).astype(int)) % nb
    return d <= minr[cb] + pad


def spot_candidates(arena, seen_free, here, step=SPOT_GRID, min_move=SPOT_MIN_MOVE):
    """경기장 안 .25 격자(설치도 축) 자리 중 seen_free(odom xy) → True인 곳(본 바닥·제자리 회전 원). → [(x, y)…]."""
    x0, x1, y0, y1 = arena.rect
    sh = arena.shrink
    xs = np.arange(x0 + sh, x1 - sh + 1e-9, step)
    ys = np.arange(y0 + sh, y1 - sh + 1e-9, step)
    L = np.array([(x, y) for x in xs for y in ys], float)
    O = arena.to_odom(L)
    O = O[arena.inside(O)]
    out = []
    for p in O:
        if math.dist(p, here) < min_move:
            continue
        if seen_free((float(p[0]), float(p[1]))):
            out.append((float(p[0]), float(p[1])))
    return out


def score_spots(spots, todo_xy, ring, wall_xy, here):
    """자리마다 새로 볼 칸 수(고리 ring 안·벽 뒤 아님) → [dict(spot, gain, straight)…] 많이 보는 순(같으면 가까운 순)."""
    out = []
    for sp in spots:
        d = np.hypot(todo_xy[:, 0] - sp[0], todo_xy[:, 1] - sp[1]) if len(todo_xy) else np.zeros(0)
        m = (d >= ring[0]) & (d <= ring[1])
        g = 0
        if m.any():
            g = int(visible_mask(sp, todo_xy[m], wall_xy, ring[1]).sum())
        out.append(dict(spot=sp, gain=g, straight=round(math.dist(sp, here), 3)))
    out.sort(key=lambda q: (-q['gain'], q['straight']))
    return out


def route_prefix(here, route, L=STEP, tail=0.05):
    """경유점 route(odom, 출발 제외)를 here부터 길이 L까지 자른 경유점 목록과 끝까지 갔는지. 남은 길이 L+tail 안이면 끝까지."""
    pts = [tuple(here)] + [tuple(p) for p in route]
    total = sum(math.dist(p, q) for p, q in zip(pts, pts[1:]))
    if total <= L + tail:
        return [tuple(p) for p in route], True
    out, acc = [], 0.0
    for p, q in zip(pts, pts[1:]):
        seg = math.dist(p, q)
        if acc + seg >= L:
            t = (L - acc) / seg if seg > 0 else 0.0
            out.append((p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t))
            return out, False
        out.append(q)
        acc += seg
    return out, True
