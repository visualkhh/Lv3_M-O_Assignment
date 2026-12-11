"""lying_j1 v2(J1 자리 직선 진입·joint1 기준 재기) 가짜 시험 — 로봇·ROS·search_spin 0. python3로 실행(pytest 아님).
P1 빈 바닥 → 진입 방향 = 자리 방향(ψ = h), L .15, E는 물품 중심에서 ≥ .315
P2 자리 뒤 벽 → ψ = h 진입은 벽에 걸려 거부, 고른 진입은 촘촘한 따로 검사(.005 m·1°)로도 여유 통과
P3 물품 너머 가까운 벽 → ψ = h 진입은 앞 라이다 .33으로 거부
P4 자리 자체에 벽 → 자리 거부('자리에서')
P5 θ +15 자리에서 보기 자세 팔 끝 쪽 라이다 점 → 팔 거부
P6 ψ = h + 90°면 자리 회전에서 차체가 물품을 쓸어 거부
P7 e_min: 고른 E 모두 물품 중심에서 ≥ .315
P8 직선 따라가기: 옆 .012·방향 3° 어긋난 출발 → 도착(남은 ≤ .005, 옆 ≤ .01)
P9 진입 중 앞 라이다 .30 → 'front', leave_spot이 간 만큼 후진
P10 낮은 장애물 띠: 물품 자신 칸만 → 안 멈춤(뺀 칸 수 기록) / 다른 칸 → 정지·비면 계속 → 도착
P11 낮은 장애물이 한도 넘게 안 비킴 → wait_timeout 부름, 'lowobs_wait'
P12 run_j1 빈 바닥: θ 0 자리 진입 → 보기 자세(j1 0) 잼 → 잡기, 기록(axis_ref joint1·γ·pivot_lat·entered)
P13 θ 0 두 끝 막힘(벽 점) → θ +5…에서 잡기, j1 = −θ, joint1 기준 폭 ≤ .060(차체 중심 기준이면 더 큼 — v2 수정 근거)
P14 처음 축이 6° 틀림 → 첫 자리에서 폭 > .060 → 팔 역순·자리 회전·후진 → 다시 자리(새 축) → 잡기
P15 순서: 바퀴가 움직일 때 팔 j1은 늘 0(C2·Lv3 조건 3)
"""
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve()
REPO = next(q for q in HERE.parents if (q / 'lessons/13-react/demo_nav_pick_test_20261207').is_dir())   # 저장소 또는 복사 트리
sys.path.insert(0, str(HERE.parents[1]))                                           # lying_j1(후보)
sys.path.insert(0, str(REPO / 'lessons/13-react/demo_nav_pick_test_20261207/pi'))  # lying_grasp, lying_pick
sys.path.insert(0, str(REPO / 'lessons/13-react/demo_nav_pick_test_20261207/tests'))  # lying_render
sys.path.insert(0, str(REPO / 'lessons/13-react'))                                  # orbit_auto_roi
import lying_j1 as LJ  # noqa: E402
import lying_pick as LP  # noqa: E402
import orbit_auto_roi as OAR  # noqa: E402
from lying_render import K, render  # noqa: E402

FAILS = []
FRONT = [0.0, -0.27303, 1.10982, -0.80752]
LIDAR_B = (-0.024, 0.0)
# 보기 자세(j1 0) 컬러 광학 프레임(base_footprint) — j1_diag_v1.cam_real(LOOK_Q)(URDF FK + 4.35° 보정) 값을 옮김
R_LOOK = np.array([[0.0, -0.9186, 0.3952], [-1.0, 0.0, 0.0], [0.0, -0.3952, -0.9186]])
P_LOOK = np.array([0.0624, 0.0325, 0.2692])


def check(name, cond, info=''):
    print(('PASS ' if cond else 'FAIL ') + name + ('' if cond else f'  {info}'))
    if not cond:
        FAILS.append(name)


def wall(x0, y0, x1, y1, step=0.01):
    n = max(2, int(math.hypot(x1 - x0, y1 - y0) / step) + 1)
    return np.linspace(x0, x1, n), np.linspace(y0, y1, n)


def cat(*ws):
    if not ws:
        return np.zeros(0), np.zeros(0)
    return np.concatenate([w[0] for w in ws]), np.concatenate([w[1] for w in ws])


ALL_WHEEL_J1 = []


class Bot:
    """가짜 차체·팔·카메라. 바퀴는 send/spin 적분, go_spot은 E로 옮김(기존 규칙은 search_spin 시험 몫)."""

    def __init__(self, item_c=(1.0, 0.0), item_deg=0.0, start=(1.0, -0.6, math.pi / 2), walls=(), go_ok=True, back_ok=True,
                 front_fn=None, cells=None, cells_clear_after=None, wait_lim=float('inf')):
        self.x, self.y, self.yaw = start
        self.v = self.w = 0.0
        self.t = 0.0
        self.q = list(FRONT)
        self.shape = ('cyl', item_c, item_deg, 0.02625, 0.133)
        self.WX, self.WY = cat(*walls)
        self.go_ok, self.back_ok, self.front_fn = go_ok, back_ok, front_fn
        self.cells = list(cells or [])
        self.cells_clear_after = cells_clear_after
        self.n_hits = 0
        self.events = []
        self.wheel_j1 = ALL_WHEEL_J1  # 바퀴가 움직일 때 팔 j1(모든 시험 누적)
        self.item, self.item_half = 'coke250', (0.0665, 0.02625)
        self.fit_floor, self.link1_x, self.front_q = OAR.fit_floor, -0.092, list(FRONT)
        self.margin, self.e_min, self.vmax, self.spd, self.wait_lim = 0.05, 0.315, 0.08, 1.0, wait_lim

    # 자세
    def pose(self):
        return (self.x, self.y, self.yaw)

    def pivot(self):
        return (self.x + LJ.J1_AXIS_X * math.cos(self.yaw), self.y + LJ.J1_AXIS_X * math.sin(self.yaw))

    def scan_odom(self):
        X, Y = self.WX, self.WY
        if len(X):
            c, s = math.cos(self.yaw), math.sin(self.yaw)
            u, v = c * (X - self.x) + s * (Y - self.y), -s * (X - self.x) + c * (Y - self.y)
            own = (u > LJ.FOOT[0] - .01) & (u < LJ.FOOT[1] + .01) & (v > LJ.FOOT[2] - .01) & (v < LJ.FOOT[3] + .01)
            X, Y = X[~own], Y[~own]
        return X, Y, LIDAR_B

    # 바퀴
    def go_spot(self, E, c, th, h_end):
        self.events.append(('go_spot', tuple(round(v, 3) for v in E[:2]), round(math.degrees(h_end), 1)))
        if not self.go_ok:
            return False, '가짜: 길 없음'
        self.wheel_j1.append(self.q[0])
        self.x, self.y, self.yaw = E[0], E[1], h_end
        return True, dict(mode='fake')

    def rotate(self, deg):
        self.wheel_j1.append(self.q[0])
        self.yaw += math.radians(deg); self.events.append(('rot', round(deg, 1)))
        return deg

    def back(self, d):
        self.events.append(('back', round(d, 3)))
        if not self.back_ok:
            return False
        self.wheel_j1.append(self.q[0])
        self.x -= d * math.cos(self.yaw); self.y -= d * math.sin(self.yaw)
        return True

    def spin(self, dt):
        self.t += dt
        self.x += self.v * math.cos(self.yaw) * dt; self.y += self.v * math.sin(self.yaw) * dt
        self.yaw += self.w * dt

    def send(self, v, w):
        if v:
            self.wheel_j1.append(self.q[0])
        self.v, self.w = v, w

    def stop(self):
        self.v = self.w = 0.0

    def check(self):
        pass

    def mono(self):
        return self.t

    def front(self):
        if self.front_fn is not None:
            return self.front_fn(self)
        return LJ.front_dist(self.x, self.y, self.yaw, self.WX, self.WY, LIDAR_B)

    # 낮은 장애물
    def lowobs_prime(self):
        self.events.append(('prime',))

    def lowobs_hits(self, tgt, rem):
        self.n_hits += 1
        if self.cells_clear_after is not None and self.n_hits > self.cells_clear_after:
            return [c for c in self.cells if c[4] == 'item']
        return list(self.cells)

    def lowobs_note(self, hits, label):
        self.events.append(('lowobs', len(hits)))

    def wait_timeout(self, hits, waited):
        self.events.append(('wait_timeout', round(waited, 1)))

    # 팔·카메라
    def arm(self, q, label):
        self.q = list(q); self.events.append(('arm', round(math.degrees(q[0]), 1), label))

    def cam_T(self):
        j1 = self.q[0]
        cj, sj = math.cos(j1), math.sin(j1)
        Rz = np.array([[cj, -sj, 0], [sj, cj, 0], [0, 0, 1.]])
        ax = np.array([LJ.J1_AXIS_X, 0, 0])
        p_b = ax + Rz @ (P_LOOK - ax); R_b = Rz @ R_LOOK
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        Rw = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.]])
        T = np.eye(4); T[:3, :3] = Rw @ R_b; T[:3, 3] = Rw @ p_b + np.array([self.x, self.y, 0.0])
        return T

    def look(self, centre):
        assert self.q[1:] == LJ.LOOK_Q[1:], ('보기 자세가 아님', self.q)
        T = self.cam_T()
        self.events.append(('look', round(math.degrees(self.q[0]), 1)))
        return [(render(T, self.shape, noise=0.001, seed=i), K, T) for i in range(4)], True, '가짜 4장'

    def log(self, m):
        self.events.append(('log', m))

    def photo(self, tag, extra=None):
        self.events.append(('photo', tag))


ITEM0 = dict(c=(1.0, 0.0), th=0.0, hl=0.0665, hw=0.02625)


def spot_of(theta=0, end_x=-1, item=ITEM0):
    sp = LJ.spots(item['c'], item['th'], (item['c'][0] + end_x, item['c'][1]), -0.092, thetas=(theta,))
    return sp[0]


def brute(spot, item, X, Y, opt):
    """고른 진입을 촘촘히(.005 m·1°) 다시 봄 → (차체–물품, 차체·팔–라이다, 앞) 최소."""
    bx, by = spot['base']; h = spot['h']; psi = opt['psi']
    ip = LJ.item_poly(item)
    gi = gw = gf = float('inf')
    for d in np.arange(opt['L'], -1e-9, -0.005):
        x2, y2 = bx - math.cos(psi) * d, by - math.sin(psi) * d
        gi = min(gi, LJ.poly_gap(LJ.foot_poly(x2, y2, psi), ip))
        gw = min(gw, LJ.foot_pts_gap(x2, y2, psi, X, Y), LJ.arm_pts_gap(LJ.arm_world(x2, y2, psi, 0, LJ.ARM_FRONT), X, Y))
        gf = min(gf, LJ.front_dist(x2, y2, psi, X, Y, LIDAR_B))
    dh = math.remainder(h - psi, 2 * math.pi)
    for t in np.linspace(0, dh, max(2, int(abs(math.degrees(dh))) + 1)):
        gi = min(gi, LJ.poly_gap(LJ.foot_poly(bx, by, psi + t), ip))
        gw = min(gw, LJ.foot_pts_gap(bx, by, psi + t, X, Y))
    return gi, gw, gf


E = np.zeros(0)

# P1
sp0 = spot_of(0)
pl = LJ.plan_entry(sp0, ITEM0, E, E, LIDAR_B, 0.05, 0.315)
o = pl['options'][0] if pl['options'] else None
check('P1 빈 바닥 → ψ = h·L .15', pl['ok'] and o and abs(math.remainder(o['psi'] - sp0['h'], 2 * math.pi)) < 1e-9 and o['L'] == 0.15, pl)
check('P1 J1 자리 차체 중심–물품 중심 .2055', abs(sp0['sb'] - 0.2055) < 1e-4, sp0['sb'])
check('P1 E–물품 중심 ≥ .315', o and math.hypot(o['E'][0] - 1.0, o['E'][1]) >= 0.315, o)
check('P1 자리 차체–물품 ≥ .03', pl['spot']['foot_item'] >= 0.03, pl['spot'])

# P2 자리 뒤 벽(자리 차체 뒤 끝 .589에서 .07 뒤)
W2 = cat(wall(0.52, -1.0, 0.52, 1.0))
ok_h, why_h, _ = LJ.check_entry(sp0, ITEM0, W2[0], W2[1], LIDAR_B, sp0['h'], 0.15)
pl2 = LJ.plan_entry(sp0, ITEM0, W2[0], W2[1], LIDAR_B, 0.05, 0.315)
check('P2 뒤 벽 → ψ = h 진입 거부', not ok_h and '라이다' in why_h, why_h)
if pl2['ok']:
    o2 = pl2['options'][0]
    gi, gw, gf = brute(sp0, ITEM0, W2[0], W2[1], o2)
    check('P2 고른 진입이 촘촘한 검사로도 여유 통과(물품 ≥ .029·벽 ≥ .049·앞 ≥ .33)', gi >= 0.029 and gw >= 0.049 and gf >= 0.33, (o2, gi, gw, gf))
    print('    P2 고른 진입:', round(o2['psi_deg'], 1), o2['L'], '회전', o2['rot_deg'])
else:
    check('P2 진입 없으면 이유', '진입' in pl2['why'], pl2['why'])
    print('    P2 진입 없음:', pl2['why'])

# P3 물품 너머 가까운 벽(라이다 .770 → 벽 1.09: .32 < .33)
W3 = cat(wall(1.09, -1.0, 1.09, 1.0))
ok3, why3, rec3 = LJ.check_entry(sp0, ITEM0, W3[0], W3[1], LIDAR_B, sp0['h'], 0.15)
check('P3 물품 너머 가까운 벽 → 앞 라이다 .33 거부', not ok3 and '앞 라이다' in why3, (why3, rec3))

# P4 자리에 벽
W4 = cat(wall(0.70, -1.0, 0.70, 1.0))
pl4 = LJ.plan_entry(sp0, ITEM0, W4[0], W4[1], LIDAR_B, 0.05, 0.315)
check('P4 자리 자체 막힘 → 자리 거부', not pl4['ok'] and pl4['why'].startswith('자리에서'), pl4['why'])

# P5 θ +15 자리, 보기 자세 팔 끝(j1 −15°) 둘레 라이다 점
sp15 = spot_of(15)
gr = LJ.arm_world(sp15['base'][0], sp15['base'][1], sp15['h'], math.radians(-15), LJ.ARM_GRASP[0])
ex_, ey_, _ = gr[0]                                   # 잡기(위) 자세 end_effector 점(반지름 .04 + GRASP_PAD .015)
nx_, ny_ = -math.sin(sp15['h'] - math.radians(15)), math.cos(sp15['h'] - math.radians(15))   # 팔 방향 왼쪽
W5 = (np.array([ex_ + 0.06 * nx_]), np.array([ey_ + 0.06 * ny_]))
ok5, why5, rec5 = LJ.check_spot(sp15, ITEM0, W5[0], W5[1])
check('P5 팔–라이다 점 → 자리 거부(팔)', not ok5 and '팔' in why5, (why5, rec5))
ok5b, _, _ = LJ.check_spot(sp15, ITEM0, E, E)
check('P5 점 없으면 θ +15 자리 통과', ok5b)

# P6 ψ = h + 90° 회전 쓸기
ok6, why6, rec6 = LJ.check_entry(sp0, ITEM0, E, E, LIDAR_B, sp0['h'] + math.pi / 2, 0.30)
check('P6 ψ = h + 90° → 자리 회전 중 차체–물품 거부', not ok6 and '회전' in why6 and '물품' in why6, (why6, rec6))

# P7
pl7 = LJ.plan_entry(sp0, ITEM0, E, E, LIDAR_B, 0.05, 0.315)
check('P7 모든 E ≥ .315', all(math.hypot(q['E'][0] - 1.0, q['E'][1]) >= 0.315 - 1e-9 for q in pl7['options']) and len(pl7['options']) > 3,
      len(pl7['options']))

# P8 직선 따라가기
psi = sp0['h']
Ex, Ey = sp0['base'][0] - 0.30 * math.cos(psi), sp0['base'][1] - 0.30 * math.sin(psi)
b = Bot(start=(Ex - 0.012 * math.sin(psi), Ey + 0.012 * math.cos(psi), psi + math.radians(3)))
ent = LJ.drive_entry(b, sp0, psi, ITEM0)
check('P8 옆 .012·3° 어긋난 출발 → 도착(남은 ≤ .005·옆 ≤ .01)', ent['end'] == 'arrive' and ent['rem'] <= 0.0051 and abs(ent['cross']) <= 0.01, ent)

# P9 앞 라이다 .30 → front, 후진
b = Bot(start=(Ex, Ey, psi), front_fn=lambda s: 0.30 if math.hypot(s.x - Ex, s.y - Ey) > 0.10 else 2.0)
ent = LJ.drive_entry(b, sp0, psi, ITEM0)
ent['psi'] = psi
okb, whyb = LJ.leave_spot(b, ent)
backs = [e for e in b.events if e[0] == 'back']
check('P9 진입 중 앞 .30 → front·간 만큼 후진', ent['end'] == 'front' and 0.09 < ent['travelled'] < 0.2 and okb and backs
      and abs(backs[0][1] - ent['travelled']) < 1e-3 and math.hypot(b.x - Ex, b.y - Ey) < 0.005, (ent, backs, (b.x, b.y)))

# P10 낮은 장애물: 물품 자신 칸만 → 안 멈춤 / 다른 칸 → 정지·비면 계속
item_cell = (1.0 - 0.0665 - 0.01, 0.0, 3, 0.05, 'item')
other = (sp0['base'][0] - 0.10, 0.0, 3, 0.10, 'other')
b = Bot(start=(Ex, Ey, psi), cells=[item_cell])
ent = LJ.drive_entry(b, sp0, psi, ITEM0)
check('P10a 물품 자신 칸만 → 안 멈추고 도착·뺀 칸 수 기록', ent['end'] == 'arrive' and ent['lowobs_blocks'] == 0 and ent['lowobs_item_cells'] > 0, ent)
b = Bot(start=(Ex, Ey, psi), cells=[item_cell, other], cells_clear_after=30)
ent = LJ.drive_entry(b, sp0, psi, ITEM0)
check('P10b 다른 칸 → 정지 1번·비면 계속 → 도착·기다린 시간 기록', ent['end'] == 'arrive' and ent['lowobs_blocks'] == 1 and ent['waited_s'] > 0
      and any(e[0] == 'lowobs' for e in b.events), ent)

# P11 한도 넘김
b = Bot(start=(Ex, Ey, psi), cells=[other], wait_lim=5.0)
ent = LJ.drive_entry(b, sp0, psi, ITEM0)
check('P11 한도 넘게 안 비킴 → wait_timeout·lowobs_wait', ent['end'] == 'lowobs_wait' and any(e[0] == 'wait_timeout' for e in b.events), (ent, b.events[-3:]))

# P12 run_j1 빈 바닥
M1 = dict(centre_rect=[1.0, 0.0], th1=0.0)
b = Bot()
out = LJ.run_j1(b, M1, '끝 쪽 자리 두 곳 모두 갈 길 없음(가짜)')
rec = out['rec']
check('P12 빈 바닥 → θ 0 진입 → 잡기', out['code'] is None and out['theta'] == 0 and rec['stage'] == 'near_t0', (out.get('why'), rec.get('tries')))
mr = rec['meas'][-1] if rec['meas'] else {}
check('P12 기록: joint1 기준·fresh·γ·pivot_lat·진입', rec['axis_ref'] == 'joint1' and mr.get('meas_source') == 'fresh' and 'gamma_deg' in mr
      and 'pivot_lat' in mr and 'entered' in rec and rec['tries'][0]['go'][0]['entry']['end'] == 'arrive', mr)
check('P12 폭 ≤ .060·γ 작음', mr.get('meas') and mr['meas']['width_max'] <= 0.060 and mr['gamma_deg'] < 3, mr)
xe = LJ.x_eq(*(lambda p: (p[0], p[1]))(
    (lambda c, x, y, yaw: (math.cos(yaw) * (c[0] - x) + math.sin(yaw) * (c[1] - y) + 0.092,
                           -math.sin(yaw) * (c[0] - x) + math.cos(yaw) * (c[1] - y)))(out['t'], b.x, b.y, b.yaw)))
check('P12 도착 뒤 잰 중심이 J1 창 안(x_eq)', LJ.WIN[0] <= xe <= LJ.WIN[1], xe)

# P13 θ 0 두 끝 막힘 → θ ±5 이후
pts = []
for s_ in (+1, -1):
    sp = [q for q in LJ.spots((1.0, 0.0), 0.0, (1.0, -0.6), -0.092, thetas=(0,)) if (q['base'][0] - 1.0) * s_ > 0][0]
    bx, by, h = sp['base'][0], sp['base'][1], sp['h']
    fx, fy = LJ.FOOT[0], LJ.FOOT[2] - 0.03           # 오른쪽 뒤 모서리 옆 .03(θ 0에서 차체–점 .03 < .05, θ −15°로 돌면 비켜남)
    pts.append((bx + math.cos(h) * fx - math.sin(h) * fy, by + math.sin(h) * fx + math.cos(h) * fy))
W13 = (np.array([p[0] for p in pts]), np.array([p[1] for p in pts]))
b = Bot(walls=[W13])
out = LJ.run_j1(b, M1, '가짜')
rec = out['rec']
t0_rej = [t for t in rec['tries'] if t['theta'] == 0]
check('P13 θ 0 자리 둘 다 거부 → θ ≠ 0에서 잡기', out['code'] is None and out['theta'] != 0 and len(t0_rej) == 2
      and all(not t['plan']['ok'] for t in t0_rej), (out.get('why'), [(t['theta'], t['plan']['why']) for t in rec['tries']]))
if out['code'] is None:
    th = out['theta']
    check('P13 j1 = −θ', abs(math.degrees(out['j1']) + th) < 1e-9, (out['j1'], th))
    mr = rec['meas'][-1]
    # 같은 장을 차체 중심 기준(초안)으로 재면
    frames, _, _ = b.look([1.0, 0.0])
    m_base, _ = LP.measure_frames(frames, [1.0, 0.0], (b.x, b.y), OAR.fit_floor)
    check('P13 joint1 기준 폭 ≤ .060', mr['meas']['width_max'] <= 0.060, mr)
    print(f'    P13 θ {th:+d}°: joint1 기준 폭 {mr["meas"]["width_max"]} γ {mr["gamma_deg"]}° / 차체 중심 기준 폭 {m_base and m_base["width_max"]}')
    check('P13 차체 중심 기준 폭이 더 큼(초안 결함 재현)', m_base is not None and m_base['width_max'] > mr['meas']['width_max'], m_base)

# P14 처음 축 6° 틀림 → 다시 자리
b = Bot(item_deg=6.0)
out = LJ.run_j1(b, M1, '가짜')
rec = out['rec']
arms = [e for e in b.events if e[0] == 'arm']
check('P14 첫 자리 폭 > .060 → 다시 자리 → 잡기', out['code'] is None and rec['respot'] == 1 and len(rec['meas']) == 2
      and rec['meas'][0]['action'] != 'grasp' and rec['meas'][1]['action'] == 'grasp', ([m_['why'] for m_ in rec['meas']], out.get('why')))
check('P14 첫 잰 γ > 다시 잰 γ', len(rec['meas']) == 2 and rec['meas'][0]['gamma_deg'] > rec['meas'][1]['gamma_deg'], [m_.get('gamma_deg') for m_ in rec['meas']])
check('P14 빠져나옴: 후진 기록', rec['meas'][0].get('leave', {}).get('ok') and any(e[0] == 'back' for e in b.events), rec['meas'][0].get('leave'))
print('    P14 γ:', [m_.get('gamma_deg') for m_ in rec['meas']], '폭:', [m_['meas']['width_max'] for m_ in rec['meas']])

# P15 바퀴 움직일 때 j1 0
check('P15 바퀴가 움직일 때 팔 j1 늘 0(P8~P14 전부)', len(ALL_WHEEL_J1) > 100 and all(abs(j) < 1e-12 for j in ALL_WHEEL_J1),
      (len(ALL_WHEEL_J1), set(round(j, 3) for j in ALL_WHEEL_J1)))

print('ALL PASS' if not FAILS else f'FAIL {FAILS}')
sys.exit(1 if FAILS else 0)
