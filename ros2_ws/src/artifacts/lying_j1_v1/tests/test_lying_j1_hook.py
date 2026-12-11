"""J1-DIAG-01 search_spin 연결 가짜 시험(로봇·ROS 0, python3 실행). test_lying_hook의 가짜 환경(make_env)에 J1에 필요한 가짜(라이다 점·
joint1 TF·팔·보기 자세 카메라)를 더해 merged search_spin(17a65a71 + patch_j1)의 pick_lying을 그대로 돌림.
J0 --lying-j1 켜도 지금 흐름 성공이면 J1 분기 0, 계약 |j1| > 25·창 밖 거부
J1 빈 바닥, 끝 쪽 자리 두 곳 길 없음 → J1 θ 0 자리: E까지 본 바닥 길 → 직선 진입 → 보기 자세 잼 → 계약 → grasp_tail(φ .9 IK, j1 ≈ 0)
J2 --lying-j1 꺼짐 → 지금과 같음(14, J1 기록 없음, 팔 0)
J3 θ 0 자리 두 곳 다 라이다 점으로 막힘 → θ ≠ 0 자리에서 잡기: IK j1 = 계약 j1 ≈ −θ, x_eq 창 안, dy를 j1만큼 돌림
J4 계약 밖(창을 일부러 바꿈) → 팔 보기 → 정면(j1) → 정면(j1 0) 뒤 자리에서 빠져나옴, 14, grasp_tail 없음
J5 J1 진입 출발점도 못 감 → 14, 팔 명령 0
J6 팔 시작 자세가 B → J1 안 함(14, 이유 기록)
J7 진입 띠 낮은 장애물(물품 아닌 칸) → 정지·기록 → 비면 계속 → 잡기
J8 자동 교사(--guard) 대기 한도 넘음 → Blocked(종료 5 경로)
J9 바퀴가 움직일 때(send·rotate·후진·길 따라가기) 팔 j1은 늘 0(J1~J8 전부)
J13 J1 E 길찾기 앞 stop(설치 전 확인)
J11 --no-lowobs면 J1 진입 안 함(Lv3 조건 1) / J12 J1 E 길찾기 시간 기록(조건 2)
J10 정적: --lying-j1 기본 꺼짐, --bin과 같이 못 씀, measured·lying 필요
기준판 SS_O4(기본: artifacts/lying_j1_v1/merged/search_spin.py)."""
import math
import os
import sys
import types
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve()
REPO = next(q for q in HERE.parents if (q / 'lessons/13-react/demo_nav_pick_test_20261207').is_dir())   # 저장소 또는 복사 트리
MERGED = HERE.parents[1] / 'merged'
os.environ.setdefault('SS_O4', str(MERGED / 'search_spin.py'))
TESTS = REPO / 'lessons/13-react/demo_nav_pick_test_20261207/tests'
HOOK = TESTS / 'test_lying_hook.py'
sys.path.insert(0, str(TESTS))
src = HOOK.read_text().split('\n# H1\n')[0]
G = {'__file__': str(HOOK), '__name__': 'hook'}
exec(compile(src, str(HOOK), 'exec'), G)
make_env, check, FAILS, first_res = G['make_env'], G['check'], G['FAILS'], G['first_res']
sys.path.insert(0, str(MERGED))
import lying_j1 as LJ  # noqa: E402
from lying_render import K, render  # noqa: E402
arm_ik = G['arm_ik']

LIDAR_B = (-0.024, 0.0)
R_LOOK = np.array([[0.0, -0.9186, 0.3952], [-1.0, 0.0, 0.0], [0.0, -0.3952, -0.9186]])   # test_lying_j1과 같음(C1 보기 자세 FK)
P_LOOK = np.array([0.0624, 0.0325, 0.2692])
WHEEL_J1 = []
PLAN_OK = (False, False) + (True,) * 40


class Blocked(Exception):
    def __init__(self, msg, detail=None):
        super().__init__(msg)
        self.detail = detail


def j1env(walls=None, plan_ok=PLAN_OK, j1_on=True, dy=0.0, home='front', cells=None, cells_clear_after=None, guard=False, guard_wait=120.0, lowobs=True):
    env, st, calls = make_env(plan_ok=plan_ok)
    a = env['a']
    a.lying_j1, a.bin, a.guard, a.guard_wait, a.sweep_margin, a.grasp_dy = j1_on, False, guard, guard_wait, 0.05, dy
    WX = np.array([p[0] for p in (walls or [])], float)
    WY = np.array([p[1] for p in (walls or [])], float)
    ARM = dict(q=list(env['FRONT_REF']), log=[])
    tf0 = env['tf_pt']

    def tf_pt(target, source, p):
        if (target, source) == ('link1', 'odom'):
            ARM['p1'] = tf0(target, source, p)      # 마지막 물품 중심(link1) — target_now의 p1
            return ARM['p1']
        if (target, source) == ('odom', 'link1'):
            bx, by = G['LX'] + p[0], p[1]
            c, s_ = math.cos(st['yaw']), math.sin(st['yaw'])
            return (st['x'] + c * bx - s_ * by, st['y'] + s_ * bx + c * by, G['Z1'] + p[2])
        return tf0(target, source, p)

    def scan_xy(raw=False):
        c, s_ = math.cos(st['yaw']), math.sin(st['yaw'])
        dx, dy_ = WX - st['x'], WY - st['y']
        return c * dx + s_ * dy_, -s_ * dx + c * dy_

    def front():
        return LJ.front_dist(st['x'], st['y'], st['yaw'], WX, WY, LIDAR_B)

    def arm_to(q, dur, label, tol=0.15):
        ARM['q'] = [float(v) for v in q]; ARM['log'].append((label, round(math.degrees(q[0]), 2), [round(float(v), 4) for v in q]))

    def wheel():
        WHEEL_J1.append(ARM['q'][0])

    send0, rot0, back0, route0 = env['send'], env['rotate'], env['forward_back'], env['follow_route']

    def send(v, w):
        if v or w:
            wheel()
        return send0(v, w)

    def rotate(deg):
        wheel(); return rot0(deg)

    def forward_back(d):
        wheel(); return back0(d)

    def follow_route(route, label, goal):
        wheel(); return route0(route, label, goal)

    conf0 = env['confirm']

    def cam_T():
        j1 = ARM['q'][0]
        cj, sj = math.cos(j1), math.sin(j1)
        Rz = np.array([[cj, -sj, 0], [sj, cj, 0], [0, 0, 1.]])
        ax = np.array([LJ.J1_AXIS_X, 0, 0])
        p_b = ax + Rz @ (P_LOOK - ax); R_b = Rz @ R_LOOK
        c, s_ = math.cos(st['yaw']), math.sin(st['yaw'])
        Rw = np.array([[c, -s_, 0], [s_, c, 0], [0, 0, 1.]])
        T = np.eye(4); T[:3, :3] = Rw @ R_b; T[:3, 3] = Rw @ p_b + np.array([st['x'], st['y'], 0.0])
        return T

    def confirm(kind, near=None, near_r=0.10, allow_grip_zone=False, avoid=None):
        if ARM['q'][1:] != [float(v) for v in LJ.LOOK_Q[1:]]:
            return conf0(kind, near, near_r, allow_grip_zone, avoid)
        T = cam_T()
        shape = SHAPE[0]
        for i in range(4):
            env['RAW'].append((render(T, shape, noise=0.001, seed=i), K, T))
        calls.append(('confirm_look', round(math.degrees(ARM['q'][0]), 1)))
        return [dict(candidates=[dict(xy=near)])], '4장(보기 자세)', None

    L = dict(on=lowobs, cnt={}, item_r=0.12, n=0, blocks=0, t=0.0, stamp=None, photos=0, tried=set())
    TICK = dict(n=0)

    def lowobs_tick():
        L['n'] += 1; TICK['n'] += 1
        L['cnt'].clear()
        if cells and (cells_clear_after is None or TICK['n'] <= cells_clear_after):
            for (x, y) in cells:
                L['cnt'][(math.floor(x / 0.025), math.floor(y / 0.025))] = 3

    def block_report(what, tag, sensor, pt=None, gap=None, extra=None):
        calls.append(('block_report', what)); return dict(what=what, extra=extra)

    env.update(tf_pt=tf_pt, scan_xy=scan_xy, lidar_xy=lambda: LIDAR_B, front=front, arm_to=arm_to, send=send, rotate=rotate,
               forward_back=forward_back, follow_route=follow_route, confirm=confirm, LJ=LJ, Blocked=Blocked, block_report=block_report,
               home_of=lambda q: home, LOWOBS=L, lowobs_tick=lowobs_tick)
    return env, st, calls, ARM


SHAPE = [('cyl', (1.0, 0.0), 0., .02625, .133)]   # make_env 기본 물품(누운 콜라, 축 x)


def j1rec(env):
    return next((r['lying_j1'] for r in env['RUNLOG'] if 'lying_j1' in r), None)


def lyrec(env):
    return next(r['lying'] for r in env['RUNLOG'] if 'lying' in r and 'flow' in r['lying'])


def gt_of(calls):
    return [c for c in calls if c[0] == 'grasp_tail']


# J0 Lv3 시험 목록: 지금 흐름이 끝 쪽 자리에 가면 J1 분기 0 / |j1| > 25 거부 / j1 ≠ 0 창 밖 거부
env, st, calls, ARM = j1env(plan_ok=(True,) * 40)
rc = env['pick_lying'](first_res(env))
check('J0 --lying-j1 켜도 지금 흐름 성공이면 J1 분기 0(grasp_tail, J1 기록·J1 팔 없음)', rc == 0 and gt_of(calls) and j1rec(env) is None
      and not any(x[0].startswith('J1/') for x in ARM['log']) and 'j1_target' not in lyrec(env), (rc, j1rec(env), ARM['log']))
pv = LJ.PIVOT_X
for jd, r, want in ((26.0, 0.2855, False), (-26.0, 0.2855, False), (25.0, 0.2855, True), (-24.9, 0.2855, True),
                    (10.0, 0.31 - pv, False), (10.0, 0.2775 - pv, False), (10.0, 0.2905 - pv, True)):
    gx_, gy_ = pv + r * math.cos(math.radians(jd)), r * math.sin(math.radians(jd))
    ok_, why_, xe_, jd_ = LJ.contract(gx_, gy_)
    check(f'J0 계약 j1 {jd:+.1f}°·x_eq {xe_:.4f} → {"통과" if want else "거부"}', ok_ == want and abs(jd_ - jd) < 1e-9, (ok_, why_))

# J1
env, st, calls, ARM = j1env()
rc = env['pick_lying'](first_res(env))
jr, gt = j1rec(env), gt_of(calls)
check('J1 끝 쪽 자리 길 없음 → J1 θ 0 → grasp_tail', rc == 0 and len(gt) == 1 and jr and jr.get('stage') == 'near_t0', (rc, jr and jr.get('why'), env['RUNLOG'][-3:]))
if gt:
    gx, gy, gz, phi, jg, jp, jl, q0, bf, MEAS, grip_w, extra = gt[0][1]
    lr = lyrec(env)
    t = lr['j1_target']
    check('J1 계약: x_eq 창 [.29,.305] 안·|j1| ≤ 25', t['ok'] and .29 <= t['x_eq'] <= .305 and abs(t['j1_deg']) <= 25, t)
    check('J1 φ .9·IK 세 자세 j1 = 계약 j1(±.01°)', phi == .9 and all(abs(v - t['j1_deg']) < .01 for v in t['ik_j1_deg']), t)
    # 처음 재기(옆 .62 m)가 축을 옆으로 틀리게 잡으면 θ 0 자리라도 j1 ≠ 0(= γ, 축 옆 오차 / .2855). 보기 자세로 다시 잰 중심을 향함.
    lat = jr['tries'][-1]['go'][-1]['arrive']['pivot_lat_planned_axis']
    m_ = jr['meas'][-1]['meas']
    check('J1 θ 0: j1은 다시 잰 중심을 향함(|j1| < 5°)·다시 잰 중심은 참값 (1, 0)에서 ≤ 1 cm',
          abs(t['j1_deg']) < 5.0 and math.dist(m_['centre_rect'], (1.0, 0.0)) <= 0.01, (t, m_['centre_rect']))
    print(f'    J1 θ 0: 처음 잰 축과 다시 잰 중심 차로 j1 {t["j1_deg"]:+.2f}°, γ {jr["meas"][-1].get("gamma_deg")}°, 폭 {m_["width_max"]}')
    check('J1 jg = φ .9 IK(진짜 gx, gy)', np.allclose(jg, arm_ik.ik_phi(gx, gy, gz, .9)))
    check('J1 q0 = 정면(j1 0)·lower 두 단계 넘김', q0 == env['FRONT_REF'] and 'lower' in gt[0][2], q0)
    check('J1 보기 자세(j1 ≈ 0)에서 잼·사진', any(c[0] == 'confirm_look' for c in calls) and any(c == ('photo', 'lyingj1look') for c in calls))
    check('J1 RUNLOG 기록: axis_ref joint1·v2-entry·meas_source fresh·entered',
          jr['axis_ref'] == 'joint1' and jr['version'] == 'v2-entry' and jr['meas'][-1]['meas_source'] == 'fresh' and 'entered' in jr, jr.keys())
    go = [g for tr in jr['tries'] for g in tr['go'] if 'entry' in g]
    check('J1 진입 기록: 도착·옆 ≤ .01', go and go[-1]['entry']['end'] == 'arrive' and abs(go[-1]['entry']['cross']) <= .01, go and go[-1])
    ls = [r['lying_straight'] for r in env['RUNLOG'] if 'lying_straight' in r]
    check('J1 지금 흐름 끝 쪽 자리 직선 2번 거부(> .60) 뒤 J1', len(ls) >= 2 and all(not r['ok'] for r in ls[:2]), ls[:2])
    arms = [x[0] for x in ARM['log']]
    check('J1 팔 순서: 정면(j1) → 보기(j1)', arms[:2] == ['J1/정면(j1 +0°)', 'J1/보기 자세(j1 +0°)'] or arms[:2] == ['J1/정면(j1 -0°)', 'J1/보기 자세(j1 -0°)'], arms)

# J2
env, st, calls, ARM = j1env(j1_on=False)
rc = env['pick_lying'](first_res(env))
check('J2 --lying-j1 꺼짐 → 14, J1 기록 없음·팔 0·직진 0', rc == 14 and j1rec(env) is None and not ARM['log'] and st['n_send'] == 0, (rc, ARM['log']))

# J3 θ 0 두 곳 막힘
pts = []
for s_ in (+1, -1):
    sp = [q for q in LJ.spots((1.0, 0.0), 0.0, (1.0, -0.62), -0.092, thetas=(0,)) if (q['base'][0] - 1.0) * s_ > 0][0]
    bx, by, h = sp['base'][0], sp['base'][1], sp['h']
    fx, fy = LJ.FOOT[0], LJ.FOOT[2] - 0.03
    pts.append((bx + math.cos(h) * fx - math.sin(h) * fy, by + math.sin(h) * fx + math.cos(h) * fy))
DY = 0.010
env, st, calls, ARM = j1env(walls=pts, dy=DY)
rc = env['pick_lying'](first_res(env))
jr, gt = j1rec(env), gt_of(calls)
check('J3 θ 0 막힘 → θ ≠ 0에서 grasp_tail', rc == 0 and gt and jr and jr.get('theta', 0) != 0, (rc, jr and jr.get('why'), jr and [(t_['theta'], t_['plan']['why']) for t_ in jr['tries']]))
if gt and jr:
    gx, gy, gz, phi, jg, jp, jl = gt[0][1][:7]
    t = lyrec(env)['j1_target']
    th = jr['theta']
    check('J3 IK j1 = 계약 j1(±.01°), ≈ −θ(±3°)', all(abs(v - t['j1_deg']) < .01 for v in t['ik_j1_deg']) and abs(t['j1_deg'] + th) < 3.0, (t, th))
    check('J3 x_eq 창 안', .29 <= t['x_eq'] <= .305, t)
    # dy를 j1만큼 돌렸나: (gx, gy) − 물품 중심(link1) = dy·(−sin j1, cos j1)
    p1 = ARM['p1']
    jj = LJ.j1_of(p1[0], p1[1])
    check('J3 dy를 j1만큼 돌림', abs(gx - (p1[0] - DY * math.sin(jj))) < 1e-9 and abs(gy - (p1[1] + DY * math.cos(jj))) < 1e-9, (gx, gy, p1, jj))
    print(f'    J3 θ {th:+d}°: j1 {t["j1_deg"]:+.2f}°, x_eq {t["x_eq"]:.4f}, gy {gy:+.4f}')

# J4 계약 밖
WIN0 = LJ.WIN
LJ.WIN = (0.31, 0.32)
try:
    env, st, calls, ARM = j1env()
    nb0 = st['n_back']
    rc = env['pick_lying'](first_res(env))
finally:
    LJ.WIN = WIN0
out_r = next((r['lying_j1_out'] for r in env['RUNLOG'] if 'lying_j1_out' in r), None)
arms = [x[0] for x in ARM['log']]
check('J4 계약 밖 → 14, grasp_tail 없음, pick_stop lying_j1_window', rc == 14 and not gt_of(calls)
      and any(r.get('pick_stop') == 'lying_j1_window' for r in env['RUNLOG']), (rc, env['RUNLOG'][-2:]))
check('J4 팔 역순(정면(j1) → 정면 j1 0) 뒤 빠져나옴(후진)', arms[-2:] == ['J1/정면(집기 그만둠, C2 p2 역순)', 'J1/정면 j1 0(C2 p1 역순) — 바퀴 움직이기 전']
      and out_r and out_r['leave_ok'] and st['n_back'] > nb0, (arms, out_r))

# J5 E도 못 감
env, st, calls, ARM = j1env(plan_ok=(False,) * 5000)
rc = env['pick_lying'](first_res(env))
jr = j1rec(env)
check('J5 J1 진입 출발점 못 감 → 14, 팔 명령 0', rc == 14 and jr and '진입 못 함' in jr.get('why', '') and not ARM['log'], (rc, jr and jr.get('why'), ARM['log']))
n_go = sum(len(tr['go']) for tr in (jr or {}).get('tries', []))
n_opt = sum(tr['plan']['n_options'] for tr in (jr or {}).get('tries', []))
check('J5 시도한 E끼리 ≥ .10(가까운 E 건너뜀)', all(math.dist(g1['E'], g2['E']) >= LJ.GO_E_SPREAD - 1e-3
      for tr in jr['tries'] for i, g1 in enumerate(tr['go']) for g2 in tr['go'][i + 1:]), n_go)
print(f'    J5 자리 {len(jr["tries"])}곳, 진입 방법 {n_opt}가지 중 go_spot 시도 {n_go}번(본 바닥 plan {len([c for c in calls if c[0] == "plan"])}번)')

# J6 B
env, st, calls, ARM = j1env(home='B')
rc = env['pick_lying'](first_res(env))
jr = j1rec(env)
check('J6 시작 자세 B → J1 안 함(14, 이유)', rc == 14 and jr and '정면이 아님' in jr.get('why', '') and not ARM['log'], (rc, jr))

# J7 낮은 장애물: θ 0 가까운 끝 진입 직선 위 칸(물품 밖), 몇 번 뒤 비움
CELLS = []
for sp0 in LJ.spots((1.0, 0.0), 0.0, (1.0, -0.62), -0.092, thetas=(0,)):   # 두 끝(같은 거리라 어느 쪽을 먼저 갈지 시험이 정하지 않음)
    bx, by, h = sp0['base'][0], sp0['base'][1], sp0['h']
    CELLS.append((bx + math.cos(h) * (LJ.FOOT[1] - 0.06), by + math.sin(h) * (LJ.FOOT[1] - 0.06)))   # 자리 앞 끝 .06 뒤(진입 중 띠 안, 물품 밖)
env, st, calls, ARM = j1env(cells=CELLS, cells_clear_after=25)
rc = env['pick_lying'](first_res(env))
jr = j1rec(env)
lo = [r['lowobs'] for r in env['RUNLOG'] if 'lowobs' in r]
go = [g for tr in (jr or {}).get('tries', []) for g in tr['go'] if 'entry' in g]
check('J7 진입 띠 낮은 장애물 → 정지·기록(우회 없음) → 비면 계속 → grasp_tail', rc == 0 and gt_of(calls) and lo and lo[0]['label'] == '누운 물품 J1 자리 직선 진입'
      and lo[0]['detour'] is False and go and go[-1]['entry']['lowobs_blocks'] >= 1, (rc, lo[:1], go[-1:] if go else None, jr and jr.get('why')))

# J8 자동 교사 대기 한도
env, st, calls, ARM = j1env(cells=CELLS, guard=True, guard_wait=1.0)
raised = None
try:
    env['pick_lying'](first_res(env))
except Blocked as e:
    raised = e
check('J8 --guard 한도 넘음 → Blocked·block_report', raised is not None and any(c[0] == 'block_report' for c in calls)
      and any(r.get('lowobs_wait') == '누운 물품 J1 자리 직선 진입' and r['cleared'] is False for r in env['RUNLOG']), raised)

# J11 Lv3 조건 1: --no-lowobs(띠 검사 꺼짐)면 J1 진입 안 함
env, st, calls, ARM = j1env(lowobs=False)
nsend0 = st['n_send']
rc = env['pick_lying'](first_res(env))
jr = j1rec(env)
check('J11 띠 검사 꺼짐 → J1 진입 안 함(14, 이유, 팔·바퀴 0)', rc == 14 and jr and '--no-lowobs' in jr.get('why', '') and not ARM['log']
      and st['n_send'] == nsend0 and not jr.get('tries'), (rc, jr, ARM['log']))

# J12 Lv3 조건 2: J1 E 길찾기 1회 시간 기록
env, st, calls, ARM = j1env()
env['pick_lying'](first_res(env))
pl = [r['lying_j1_plan'] for r in env['RUNLOG'] if 'lying_j1_plan' in r]
check('J12 J1 E 길찾기마다 lying_j1_plan(ms·ok·E) 기록, 지금 흐름 끝 쪽 자리 길찾기엔 안 붙음',
      pl and all(isinstance(x['ms'], int) and 'E' in x for x in pl) and len(pl) == len([c for c in calls if c[0] == 'plan']) - 2, (pl, len([c for c in calls if c[0] == 'plan'])))

# J13 Lv3 설치 전 확인: J1 E 길찾기 바로 앞에 stop()(바퀴 정지) — 지금 흐름 끝 쪽 자리 길찾기는 그대로
env, st, calls, ARM = j1env()
_stop0 = env['stop']
def _stop_rec():
    _stop0(); calls.append(('stop', st['v'], st['w']))
env['stop'] = _stop_rec
env['pick_lying'](first_res(env))
ip = [i for i, c in enumerate(calls) if c[0] == 'plan']
j1p = ip[2:]
check('J13 J1 E 길찾기마다 바로 앞이 stop(속도 0), 지금 흐름 길찾기 2번은 안 바뀜',
      j1p and all(calls[i - 1][0] == 'stop' and calls[i - 1][1:] == (0.0, 0.0) for i in j1p)
      and all(calls[i - 1][0] != 'stop' for i in ip[:2]), [calls[i - 1] for i in ip])

# J9
check('J9 바퀴가 움직일 때 팔 j1 늘 0(J1~J8)', len(WHEEL_J1) > 50 and all(abs(j) < 1e-12 for j in WHEEL_J1), (len(WHEEL_J1), sorted(set(round(j, 3) for j in WHEEL_J1))))

# J10 정적
text = Path(os.environ['SS_O4']).read_text()
check("J10 --lying-j1 기본 꺼짐(store_true)", "ap.add_argument('--lying-j1', action='store_true'," in text)
check('J10 --bin과 같이 못 씀·measured·lying 필요', "if a.lying_j1 and a.bin:\n        ap.error(" in text
      and "if a.lying_j1 and not (a.shape == 'measured' and a.orientation == 'lying'):\n        ap.error(" in text)
check('J10 J1은 spot_fail일 때만', "if out['code'] is not None and a.lying_j1 and LJ.spot_fail(out['rec']):" in text)

print('ALL PASS' if not FAILS else f'FAILS {len(FAILS)}: {FAILS}')
sys.exit(1 if FAILS else 0)
