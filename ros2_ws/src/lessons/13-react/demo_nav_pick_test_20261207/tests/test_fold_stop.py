#!/usr/bin/env python3
"""12-10 Lv3 FOLD-A7 ② smooth_arm_move --to fold_stop 가짜 시험(OpenCR·실물 없음, python3로 실행).
F1 표 = 결과 5e7794f0(SHA·8경로·출발 tick)
F2 8경로 모두 역순 경로를 멈출 지점 S에서 자르고(v1 fold_phases와 같은 단계) 마지막 관절(j2·j3)만 출발 쪽 12 tick 당긴 S′가 목표
   (Lv3 12-10 (3), S′ FCL: urdf20261210_fold_stop_pull_v1 — 원래 경로 위·S′ ≥14.0 mm·S′+12(=S) ≥14.0·S′+24 ≥11.8 mm)
F3 시작 자세 밖(정면·B ±33 tick 밖)·offsets 다름·없는 기준·overlap → 거부, 쓰기 0
F4 run: 정면→fold_1209·B→fold_1208 도착, 모든 커밋 목표가 출발~멈출 지점 사이(넘는 목표 0), 토크 주소(149·199) 쓰기 0
F5 처짐 20 tick: 보상 없이 모자란 채 끝(phase_short_no_bias), 넘는 목표 0
F6 main: 이번 부팅 보고서로 기준 고르기 / 보고서 없음·맞는 기록 없음·부팅 전 보고서 → 거부(쓰기 0)
   Lv3 12-10 (2): reached만 근거·가장 최근 reached 하나만(더 오래된 것으로 안 내려감)·보고서 SHA256·뒤 팔 이동 메모
F7 main: 중간 고착 hold → status stopped·종료 2(잠금 파일 없음), 토크 OFF 쓰기 0 / 정상 → reached·잠금 없음
F8 넘침(처짐이 접는 쪽): 멈출 지점을 20 tick 넘으면 움직이는 중 hold, 8 tick이면 끝(≤END_TOL 12)
   (넘침 거리: urdf20261210_fold_stop_overshoot_v1 — 12 tick 넘어도 ≥11.8 mm, 24 tick 9.5 mm, 40 tick까지 접촉 0)
"""
import hashlib
import json
import os
import sys
import tempfile
import time
import types
from pathlib import Path

HERE = Path(__file__).resolve()
PI = HERE.parents[1] / 'pi'
L13 = HERE.parents[2]
REPO = HERE.parents[4]
sys.path.insert(0, str(PI))
import smooth_arm_move as S  # noqa: E402

FAILS = []


def check(name, cond, info=''):
    print(('PASS ' if cond else 'FAIL ') + name, info)
    if not cond:
        FAILS.append(name)


RES = REPO / 'artifacts' / 'urdf20261210_fold_rev_fcl_v2_bracket' / 'result.json'
r = json.loads(RES.read_text())
off = [.7563, .0245, .6243, .0276]

# F1
tab = {}
for k, c in r['cases'].items():
    kind, ref = k.split('|')[0].replace('fold ', '').split('->')
    tab[(kind, ref)] = c['stop_short_ticks']
check('F1 결과 SHA = 상수', hashlib.sha256(RES.read_bytes()).hexdigest() == S.FOLD_RESULT_SHA256 and S.FOLD_RESULT_SHA256.startswith('5e7794f0'))
check('F1 멈출 지점 8경로 = 결과', tab == S.FOLD_STOP and len(tab) == 8 and all(c['ok'] for c in r['cases'].values()))
check('F1 접힘 기록·출발 tick = 결과', S.FOLD_REFS == r['starts'] and S.FOLD_NOMINAL_START == r['targets_ticks'])
check('F1 출발 tick = 이 offsets의 to_tick(TARGETS)', all([S.to_tick(q, o) for q, o in zip(S.TARGETS[k], off)] == v for k, v in S.FOLD_NOMINAL_START.items()))
seps = [max(abs(a - b) for a, b in zip(S.FOLD_REFS[x], S.FOLD_REFS[y])) for x in S.FOLD_REFS for y in S.FOLD_REFS if x < y]
check('F1 기준 고르기 허용 100 tick < 기록끼리 최소 차이의 절반', S.FOLD_MATCH_TICKS * 2 < min(seps), min(seps))

# F2
try:
    sys.path.insert(0, str(L13))
    import urdf20261210_fold_rev_fcl as V1
    v1 = V1.fold_phases
except Exception as e:  # noqa: BLE001
    v1 = None; print('v1 import 실패(비교 생략):', e)
ok2 = []; same_v1 = []
for (kind, ref), stop in sorted(S.FOLD_STOP.items()):
    ph, end, k, st = S.fold_stop_plan(S.FOLD_NOMINAL_START[kind], ref, off)
    j = ph[-1][0]; d = 1 if stop[j] > S.FOLD_NOMINAL_START[kind][j] else -1
    sp = list(stop); sp[j] -= d * S.FOLD_PULL
    ok2.append(st == stop and k == kind and end == sp and j in (1, 2))
    if v1:
        same_v1.append(S.fold_phases(S.FOLD_NOMINAL_START[kind], S.FOLD_REFS[ref], off) == v1(S.FOLD_NOMINAL_START[kind], S.FOLD_REFS[ref], off))
check('F2 8경로 모두 S = 결과 멈출 지점, 목표 = 마지막 관절(j2·j3)만 12 tick 당긴 S′', all(ok2) and len(ok2) == 8 and S.FOLD_PULL == 12, ok2)
PULL = REPO / 'artifacts' / 'urdf20261210_fold_stop_pull_v5_ebd87cfe' / 'result.json'   # 12-10 밤: smooth ebd87cfe(UNFOLD-NOBATT, 배터리 검사만 바뀜)로 재계산 — cases·summary가 v4(250a0110)와 바이트 같음(「VLA 261210 2」 F2 실패 알림)
pr = json.loads(PULL.read_text())
check('F2 S′ FCL 결과가 지금 smooth로 계산됨(SHA 대조)', pr['smooth_sha256'] == hashlib.sha256((PI / 'smooth_arm_move.py').read_bytes()).hexdigest(),
      (pr['smooth_sha256'][:8], hashlib.sha256((PI / 'smooth_arm_move.py').read_bytes()).hexdigest()[:8]))
ps = pr['summary']
check('F2 S′는 8경로 모두 원래 경로 위, 구간 최소 ≥ 원래 경로 최소(13.7 mm)', ps['all_on_original_path'] and ps['all_segment_ge_ref_path_min'] and ps['min_segment_m'] >= .0137, ps)
check('F2 S′+12(hold 걸려도 S) ≥13.7 mm, S′+24 ≥10 mm', ps['min_over_12_m'] >= .0137 and ps['min_over_24_m'] >= .010, (ps['min_over_12_m'], ps['min_over_24_m']))
check('F2 역순 단계 = v1 fold_phases(FCL 계산과 같은 단계)', v1 is not None and all(same_v1) and len(same_v1) == 8, same_v1)

# fake OpenCR (test_smooth_fake_opencr와 같은 모형 + 쓰기 주소 기록)
R = types.SimpleNamespace(GOAL=(200, 204, 208, 212, 216), PRESENT=(224, 228, 232, 236, 240), CURRENT=(264, 266, 268, 270),
                          ACC=(284, 288, 292, 296), VEL=(308, 312, 316, 320), SENTINEL=tuple(0x7FFFFF00 + i for i in range(5)), WINDOW_S=.35,
                          PROFILE_SENTINEL=0x7FFFFE00, ID=200)


class Fault(Exception):
    pass


class CommFault(Fault):
    pass


R.Fault, R.CommFault = Fault, CommFault


class Bus:
    def __init__(s, p, sag=(0, 0, 0, 0), stall=None, volt=1240, over=None):
        s.reg = {14: 0, 16: 1, 199: 1, 15: 0, 19: 0}
        s.pos = [float(x) for x in p]; s.goal = list(p); s.mail = list(p); s.t = time.monotonic(); s.vel = 8; s.acc_r = 3
        s.sag = sag; s.stall = stall; s.commits = []; s.volt = volt; s.writes = []; s.over = over; s.init = [float(x) for x in p]

    def adv(s):
        now = time.monotonic(); dt = now - s.t; s.t = now
        v = s.vel * S.TICKS_PER_S_PER_VEL
        for j in range(4):
            if s.stall == j:
                continue
            d = s.goal[j] - s.pos[j]
            if s.over and s.over[0] == j and s.goal[j] != s.init[j]:      # 접는 쪽으로 넘침(중력): 목표보다 n tick 더 감
                d += s.over[1] * (1 if s.goal[j] > s.init[j] else -1)
            if abs(d) <= s.sag[j]:
                continue
            d = d - (s.sag[j] if d > 0 else -s.sag[j])
            s.pos[j] += max(-v * dt, min(v * dt, d))

    def read(s, a, n):
        s.adv()
        if a == 42:
            return s.volt
        if a in R.PRESENT:
            return int(round(s.pos[R.PRESENT.index(a)]))
        if a in R.CURRENT:
            return 150
        if a in R.GOAL:
            return s.mail[R.GOAL.index(a)]
        if a in R.ACC:
            return s.acc_r
        if a in R.VEL:
            return s.vel
        if a == 15:
            return 1 if time.monotonic() - getattr(s, 'hbt', -9) < .5 else 0
        return s.reg.get(a, 0)

    def write(s, a, n, v):
        s.adv(); s.writes.append(a)
        if a in R.GOAL:
            s.mail[R.GOAL.index(a)] = v
        elif a == 220:
            s.goal[:4] = s.mail[:4]; s.commits.append(list(s.goal[:4]))
        elif a == 222:
            s.mail = [int(round(x)) for x in s.goal[:4]] + [2022]
        elif a in R.VEL:
            s.vtmp = v
        elif a in R.ACC:
            s.atmp = v
        elif a == 304:
            s.vel = s.vtmp
        elif a == 328:
            s.acc_r = s.atmp
        elif a == 19:
            s.reg[19] = v; s.hbt = time.monotonic()


def run_fold(start, ref, mode='sequential', off_=off, **kw):
    b = Bus(list(start) + [2022], **kw); ev = []
    log = lambda k, **k2: ev.append((k, k2))  # noqa: E731
    try:
        S.run(S.Arm(b, R, log), R, off_, None, 12, 4, 900, log, mode, fold_ref=ref); res = 'reached'; why = ''
    except S.Hold as e:
        res = 'hold'; why = str(e)
    except S.Refused as e:
        res = 'refused'; why = str(e)
    return res, why, b, ev


def within(commits, start, stop):
    bad = []
    for c in commits:
        for j in range(4):
            lo, hi = sorted((start[j], stop[j]))
            if not (lo - 3 <= c[j] <= hi + 3):
                bad.append((j + 1, c[j], lo, hi))
    return bad


FR = S.FOLD_NOMINAL_START['front']; CA = S.FOLD_NOMINAL_START['capture']
# F3
res, why, b, _ = run_fold([FR[0], FR[1], FR[2] + 40, FR[3]], 'fold_1209')
check('F3 정면에서 j3 +40 tick(>.05 rad) → 거부·쓰기 0(목표 되읽기 sentinel 포함)', res == 'refused' and not b.writes and not b.commits, (why, b.writes[:5]))
res, why, b, _ = run_fold([1000, 1000, 1000, 1000], 'fold_1209')
check('F3 접힌 자세 등 정면·B 밖 → 거부·쓰기 0', res == 'refused' and not b.commits)
res, why, b, _ = run_fold(FR, 'fold_1209', off_=[.70, .0245, .6243, .0276])
check('F3 offsets가 계산 때와 다름 → 거부·쓰기 0', res == 'refused' and 'offsets' in why and not b.commits, why)
res, why, b, _ = run_fold(FR, 'fold_9999')
check('F3 없는 기준 → 거부·쓰기 0', res == 'refused' and not b.commits, why)
res, why, b, _ = run_fold(FR, 'fold_1209', mode='overlap')
check('F3 overlap → 거부·쓰기 0', res == 'refused' and not b.commits, why)

# F4
for start, ref in ((FR, 'fold_1209'), ([c + 20 for c in CA], 'fold_1208'), (FR, 'fold_0EQ')):
    t0 = time.monotonic()
    res, why, b, ev = run_fold(start, ref, sag=(4, 10, 18, 8))
    plan = next(k2 for k, k2 in ev if k == 'fold_stop_plan')
    end = [round(x) for x in b.pos[:4]]
    check(f'F4 {plan["start_kind"]}→{ref} 도착(처짐 모형)', res == 'reached', (why, end, plan['target_S_prime'], f'{time.monotonic() - t0:.1f}s'))
    check(f'F4 {ref} 모든 커밋 목표가 출발~멈출 지점 사이(넘는 목표 0)', not within(b.commits, start, plan['target_S_prime']), within(b.commits, start, plan['target_S_prime'])[:4])
    check(f'F4 {ref} 토크 주소(149·199) 쓰기 0', not ({149, 199} & set(b.writes)))

# F5
res, why, b, ev = run_fold(FR, 'fold_1209', sag=(0, 20, 0, 0))
plan = next(k2 for k, k2 in ev if k == 'fold_stop_plan')
short = [k2 for k, k2 in ev if k == 'phase_short_no_bias']
done = next((k2 for k, k2 in ev if k == 'done'), {})
check('F5 j2 처짐 20: 보상 없이 모자란 채 끝(넘는 목표 0)', res == 'reached' and not within(b.commits, FR, plan['target_S_prime'])
      and not [k for k, _ in ev if k in ('phase_sag_bias', 'sag_correction')] and done.get('fold_stop'), (why, short[:1], done.get('short')))

# F8
res, why, b, ev = run_fold(FR, 'fold_1209', over=(1, 20))
check('F8 j2가 멈출 지점을 20 tick 넘음 → hold(움직이는 중 또는 끝 검사)', res == 'hold' and ('past phase target' in why or 'past stop point' in why), (why, [round(x) for x in b.pos[:4]]))
res, why, b, ev = run_fold(FR, 'fold_1209', over=(1, 8))
done = next((k2 for k, k2 in ev if k == 'done'), {})
plan = next(k2 for k, k2 in ev if k == 'fold_stop_plan')
check('F8 j2 8 tick 넘침(≤12) → 끝, 넘는 커밋 목표 0', res == 'reached' and not within(b.commits, FR, plan['target_S_prime']), (why, done.get('err')))
res, why, b, ev = run_fold(FR, 'fold_0EQ', over=(2, 20))
check('F8 fold_0EQ j3 20 tick 넘침 → hold', res == 'hold' and ('joint3' in why or '[0, 0, 20, 0]' in why), why)
res, why, b, ev = run_fold(FR, 'fold_0EQ', over=(1, 20))
check('F8 fold_0EQ 중간 단계 j2 20 tick 넘침 → 움직이는 중 hold(다음 단계 시작 전)', res == 'hold' and 'past phase target' in why and 'joint2' in why
      and not [k2 for k, k2 in ev if k == 'phase' and k2['joint'] == 3] and all(abs(c[2] - FR[2]) <= 3 for c in b.commits), why)
ov = json.loads((REPO / 'artifacts' / 'urdf20261210_fold_stop_overshoot_v1' / 'result.json').read_text())['summary']
check('F8 근거: S에서 넘침 12 tick까지 ≥10 mm(옛 계산), S′에서는 24 tick까지 ≥10 mm', ov['min_worst_at_12_m'] >= .010 and ov['min_ge10mm_up_to_ticks'] >= S.END_TOL
      and ps['min_over_24_m'] >= .010 and S.END_TOL + S.FOLD_PULL == 24, (ov['min_worst_at_12_m'], ps['min_over_24_m']))

# F6·F7 main (OpenCR·v13m 모듈은 가짜)
tmp = Path(tempfile.mkdtemp(prefix='fold_stop_'))
home = tmp / 'home'; (home / 'p3_demo_search' / 'reports').mkdir(parents=True)
(home / 'arm_poses.json').write_text(json.dumps({'_j1_front': .7563, '_offsets': [.0245, .6243, .0276]}))
os.environ['HOME'] = str(home)
S.DEMO = home / 'p3_demo_search'; S.STOP_LOCK = S.DEMO / 'reports' / 'SMOOTH_STOPPED.lock'
S.drive_mode_ok = lambda: (True, 'fake')
BUS = {}
rcm = types.ModuleType('r6_capture_move')
for k in ('GOAL', 'PRESENT', 'CURRENT', 'ACC', 'VEL', 'SENTINEL', 'WINDOW_S', 'PROFILE_SENTINEL', 'ID', 'Fault', 'CommFault'):
    setattr(rcm, k, getattr(R, k))
rcm.READ, rcm.WRITE = {}, {}
rcm.same_device = lambda d: d
rcm.Bus = lambda port, ph: BUS['bus']
op = types.ModuleType('r6_pose_operator')
op.idle_robot = lambda: None


class Port:
    def __init__(s, d):
        pass

    def setBaudRate(s, b):
        return True

    def closePort(s):
        pass


op.load_reviewed_sdk = lambda p: (types.SimpleNamespace(PortHandler=Port, PacketHandler=lambda v: None), None)
ro = types.ModuleType('opencr_readonly')
ro.serial_users = lambda d: []
ro.exclusive = lambda port, on: None
sys.modules.update({'r6_capture_move': rcm, 'r6_pose_operator': op, 'opencr_readonly': ro})
rep = S.DEMO / 'reports'


def unfold_report(name, start, to='front', status='reached', mtime=None):
    f = rep / name
    f.write_text(json.dumps(dict(status=status, to=to, events=[dict(kind='start', present=start)])))
    if mtime:
        os.utime(f, (mtime, mtime))


def run_main(bus, btime=None):
    BUS['bus'] = bus
    S.boot_time = (lambda: btime) if btime is not None else (lambda: time.time() - 3600)
    for f in rep.glob('smooth_fold_stop_*.json'):
        f.unlink()
    try:
        rc = S.main(['--to', 'fold_stop'])
    except SystemExit as e:
        rc = ('exit', str(e))
    outs = sorted(rep.glob('smooth_fold_stop_*.json'))
    return rc, (json.loads(outs[-1].read_text()) if outs else None)


b = Bus(FR + [2022])
rc, out = run_main(b)
check('F6 보고서 없음 → 거부(쓰기 0)', isinstance(rc, tuple) and '없음' in rc[1] and not b.writes, rc)
unfold_report('smooth_front_20261210T080000.json', [2716, 690, 3532, 2513], mtime=time.time() - 7200)
b = Bus(FR + [2022])
rc, out = run_main(b)
check('F6 부팅 전 보고서만 → 거부', isinstance(rc, tuple) and not b.writes, rc)
unfold_report('smooth_front_20261210T100000.json', [2414, 921, 3497, 2375], mtime=time.time() - 60)
b = Bus(FR + [2022])
rc, out = run_main(b)
check('F6 시작 자세가 기록과 안 맞음(12-08 [2414,921,..]) → 거부', isinstance(rc, tuple) and not b.writes, rc)
# 고르기 규칙 직접(Lv3 12-10 (2))
sel = Path(tempfile.mkdtemp(prefix='fold_sel_'))
bt = time.time() - 3600


def rep_in(dirp, name, start, status='reached', to='front', age=0):
    f = dirp / name
    f.write_text(json.dumps(dict(status=status, to=to, events=[dict(kind='start', present=start)])))
    os.utime(f, (time.time() - age, time.time() - age))
    return f


f_ok = rep_in(sel, 'smooth_front_a.json', [2720, 695, 3530, 2500], age=300)
rep_in(sel, 'smooth_front_b.json', [3411, 712, 3500, 2550], status='stopped', age=200)          # 1208 근처지만 stopped
(sel / 'pick_20261210T1.json').write_text('{}'); os.utime(sel / 'pick_20261210T1.json', (time.time() - 100,) * 2)
ref_, evd = S.select_fold_ref(sel, bt)
check('F6 stopped 보고서(더 최근·1208 근처)는 근거 아님 → 가장 최근 reached(1209)', ref_ == 'fold_1209'
      and any(c['status'] == 'stopped' for c in evd['checked']), (ref_, evd.get('checked')))
check('F6 근거에 보고서 SHA256', evd.get('report_sha256') == hashlib.sha256(f_ok.read_bytes()).hexdigest(), evd.get('report_sha256', '')[:8])
check('F6 뒤 팔 이동 보고서 목록·출발 tol만 확인한다는 메모', evd.get('later_reports_same_dir') == ['pick_20261210T1.json', 'smooth_front_b.json']
      and '±33' in evd.get('later_arm_moves_note', ''), (evd.get('later_reports_same_dir'), evd.get('later_arm_moves_note')))
rep_in(sel, 'smooth_front_c.json', [2414, 921, 3497, 2375], age=50)                               # 더 최근 reached, 안 맞음
ref_, evd = S.select_fold_ref(sel, bt)
check('F6 가장 최근 reached가 안 맞으면 더 오래된 맞는 reached로 내려가지 않고 거부', ref_ is None and 'smooth_front_c.json' in evd['why'], evd.get('why'))
sel2 = Path(tempfile.mkdtemp(prefix='fold_sel2_'))
rep_in(sel2, 'smooth_front_s.json', [2720, 695, 3530, 2500], status='stopped', age=10)
ref_, evd = S.select_fold_ref(sel2, bt)
check('F6 stopped만 있으면 거부(12-09처럼 smooth 멈춤 → v13m 마무리)', ref_ is None and 'reached가 없음' in evd['why'], evd.get('why'))

unfold_report('smooth_front_20261210T100500.json', [2720, 695, 3530, 2500], mtime=time.time() - 30)
b = Bus(FR + [2022], sag=(4, 10, 18, 8))
rc, out = run_main(b)
check('F7 이번 부팅 보고서(1209 근처) → fold_1209 골라 reached·잠금 없음', rc == 0 and out and out['status'] == 'reached'
      and out['fold_ref'] == 'fold_1209' and not S.STOP_LOCK.exists(), (rc, out and out['fold_evidence']))
plan_ev = next((e for e in out['events'] if e['kind'] == 'fold_stop_plan'), {}) if out else {}
check('F7 보고서에 S·S′·당김·근거 보고서 SHA', plan_ev.get('stop_S') == [2716, 818, 3178, 1540] and plan_ev.get('target_S_prime') == [2716, 830, 3178, 1540]
      and plan_ev.get('pull') == 12 and len(out['fold_evidence'].get('report_sha256', '')) == 64, plan_ev)
check('F7 reached 뒤 토크 쓰기 0', not ({149, 199} & set(b.writes)))
b = Bus(FR + [2022], stall=1)
rc, out = run_main(b)
check('F7 중간 고착 hold → stopped·종료 2·토크 쓰기 0·잠금 파일 없음(12-10 밤 사용자·Lv3: 잠금 제거)', rc == 2 and out and out['status'] == 'stopped' and not S.STOP_LOCK.exists()
      and not ({149, 199} & set(b.writes)), (rc, out and out['error']))
b = Bus(FR + [2022])
rc, out = run_main(b)
check('F7 stopped 뒤 다음 실행도 그대로 진행(잠금 없음) → reached', rc == 0 and out and out['status'] == 'reached', rc)

print(f'\n{"FAIL " + str(len(FAILS)) if FAILS else "모두 통과"}')
sys.exit(1 if FAILS else 0)
