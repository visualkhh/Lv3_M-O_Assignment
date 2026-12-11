#!/usr/bin/env python3
"""12-10 BIN-LOOK-V1 가짜 시험(ROS·실물 없음, python3로 실행). search_spin.py의 중첩 함수를 ast로 꺼내 가짜 팔·odom으로 돌린다.
L1 상수 = bin_look_v1 결과(고른 자세·K5 구간)·기준 파일 SHA·smooth 정면
L2~L5 find_bin_with_look: 정면→보기→찾기→정면 / 못 찾아도 정면 복귀 / 정면 아니면 팔 안 움직임(2) / 찾는 중 Abort면 그 자리
L6~L7 search_cont odom 400°·바퀴 기록(IMU 없음 표시) / 400° 겹침에서 같은 후보 다시 확인 안 함(병합)
L8 carry_watch 전류 못 받음 → 든 채 정지(Lv3 K1)
L9 종료 코드·빈 RUNLOG도 기록(Lv3 K2), --bin 시작 때 effort 없으면 거부
L10 시야 교차 확인: 고른 자세에서 R_MIN·R_MAX는 보임, 정면 자세 1.0 m는 안 보임
"""
import ast
import hashlib
import json
import math
import sys
import types
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve()
PI = HERE.parents[1] / 'pi'
SRC = PI / 'search_spin.py'
L13 = HERE.parents[2]
REPO = HERE.parents[4]
sys.path.insert(0, str(L13))
sys.path.insert(0, str(PI))
text = SRC.read_text()
tree = ast.parse(text)
main = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'main')
NESTED = {n.name: n for n in main.body if isinstance(n, (ast.FunctionDef, ast.ClassDef))}
CONST = {}
for n in tree.body:
    if isinstance(n, ast.Assign):
        try:
            exec(compile(ast.Module([n], []), str(SRC), 'exec'), {'math': math}, CONST)
        except Exception:
            pass
FAILS = []


def check(name, cond, info=''):
    print(('PASS ' if cond else 'FAIL ') + name, info)
    if not cond:
        FAILS.append(name)


class Abort(Exception):
    pass


def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def ns(names, **env):
    g = dict(math=math, np=np, RUNLOG=[], Abort=Abort, print=lambda *x, **k: None, **CONST)
    g.update(env)
    for nm in names:
        for _k, _v in (('mono', lambda _e=g: _e['time'].monotonic()), ('guard_check', lambda: None), ('guard_tick', lambda: None), ('GATHER', [False]), ('LO_PTS', 250)):   # 12-10 16시 --guard·mono·확인 중 쉼
            g.setdefault(_k, _v)
        exec(compile(ast.Module([NESTED[nm]], []), str(SRC), 'exec'), g)
    return g


# L1 상수
res = json.loads((REPO / 'artifacts/bin_look_v1/result.json').read_text())
ch = res['chosen']
check('L1 고른 자세 = BIN_LOOK_DJ4', ch is not None and abs(float(ch) - CONST['BIN_LOOK_DJ4']) < 1e-9, (ch, CONST['BIN_LOOK_DJ4']))
k5 = res['candidates'][ch]['k5_range']
check('L1 BIN_LIM R = K5 구간', abs(CONST['BIN_LIM']['R_MIN'] - k5[0]) < 1e-9 and abs(CONST['BIN_LIM']['R_MAX'] - k5[1]) < 1e-9, (CONST['BIN_LIM'], k5))
check('L1 기준 파일이 계산 뒤 안 바뀜', sha(L13 / 'BIN_LOOK_V1_CRITERIA.md') == res['criteria_sha256'], res['criteria_sha256'][:8])
import smooth_arm_move as SM  # noqa: E402
check('L1 FRONT_Q = smooth 정면', list(CONST['FRONT_Q']) == list(SM.TARGETS['front']), CONST['FRONT_Q'])
fr = res['fcl']['cases'][ch]
check('L1 고른 자세 FCL 통과·≥10 mm·전류 ≤700', all(v['ok'] for v in fr.values())
      and min(x['final_min'] for v in fr.values() for x in v['lidar'].values()) >= 0.010
      and max(v['max_expected_current_ma'] for v in fr.values()) <= 700, {k: v['max_expected_current_ma'] for k, v in fr.items()})

# L2~L5 find_bin_with_look
FRONT = list(CONST['FRONT_Q'])


def mk(present, search_ret=None, search_exc=None):
    calls, state = [], dict(q=list(present))
    def arm_to(q, dur, label, tol=0.15):
        calls.append((list(q), label)); state['q'] = list(q)
    def search_cont(kind, avoid=None):
        calls.append(('search', kind))
        if search_exc:
            raise search_exc
        return search_ret
    g = ns(['find_bin_with_look'], logical_now=lambda: (list(state['q']), None), arm_to=arm_to, arm=lambda: list(state['q']),
           search_cont=search_cont, search=lambda k: None, a=types.SimpleNamespace(step_search=False),
           ARM0=[None], ARM_FREE=[True], save_photo=lambda tag, kind='item', extra=None: PH.append((tag, kind)))
    return g, calls


PH = []


g, calls = mk(FRONT, search_ret='BRES')
r = g['find_bin_with_look']()
look = FRONT[:3] + [FRONT[3] + CONST['BIN_LOOK_DJ4']]
check('L2 정면 → 보기 자세 → 찾기 → 정면', r == ('BRES', None) and [c[0] if c[0] != 'search' else 'search' for c in calls] == [look, 'search', FRONT],
      calls)
check('L2 보기 자세는 j4만 다름', all(abs(a - b) < 1e-12 for a, b in zip(look[:3], FRONT[:3])) and abs(look[3] - (-1.00752)) < 1e-9, look)
check('L2 정면 복귀 뒤 팔 감시 다시 켬(ARM_FREE False·ARM0 = 정면)', g['ARM_FREE'] == [False] and g['ARM0'][0] == FRONT)
check('L2 RUNLOG bin_look 기록', any('bin_look' in x for x in g['RUNLOG']))
check('L11 보기 자세 도착 사진 binlook(수거함)', ('binlook', 'bin') in PH, PH)
g, calls = mk(FRONT, search_ret=None)
r = g['find_bin_with_look']()
check('L3 못 찾아도 정면으로 돌아옴', r == (None, None) and calls[-1][0] == FRONT, calls)
off = FRONT[:2] + [FRONT[2] + 0.06] + FRONT[3:]
g, calls = mk(off)
r = g['find_bin_with_look']()
check('L4 정면 아니면(j3 +.06) 팔 안 움직이고 2', r == (None, 2) and calls == [] and any('bin_look_refused' in x for x in g['RUNLOG']), calls)
g, calls = mk([v + 0.04 for v in FRONT], search_ret='B')
check('L4 정면 ±.04 안이면 진행', g['find_bin_with_look']() == ('B', None))
g, calls = mk(FRONT, search_exc=Abort('guard'))
try:
    g['find_bin_with_look'](); got = 'no abort'
except Abort as e:
    got = str(e)
check('L5 찾는 중 Abort면 그대로 올라가고 정면 복귀 명령 없음(팔 그 자리)', got == 'guard' and calls[-1] == ('search', 'bin') and len(calls) == 2, calls)

# L6~L7 search_cont 400°
clock = [0.0]; yaw = [0.0]; wz = [0.0]; acc = [0.0]; prev = [0.0]


def spin(dt):
    clock[0] += dt; yaw[0] = math.remainder(yaw[0] + wz[0] * dt, 2 * math.pi)


def pose():
    acc[0] += math.remainder(yaw[0] - prev[0], 2 * math.pi); prev[0] = yaw[0]
    return (0.0, 0.0, yaw[0])


def run_search(cands_at, rounds=1):
    clock[0] = yaw[0] = wz[0] = acc[0] = prev[0] = 0.0
    confirms, fno = [], [0]
    def one_frame(last):
        fno[0] += 1
        d = math.degrees(acc[0])
        cs = [dict(xy=xy, dist=1.0, width=.2, top=.19) for lo, hi, xy in cands_at if lo <= d < hi]
        return dict(candidates=cs, cam_xy=(0, 0)), fno[0]
    def confirm(kind, **kw):
        confirms.append(round(math.degrees(acc[0])))
        return None, '10장 중 같은 자리 1장(필요 5)', []
    def send(v, w):
        wz[0] = w
    def stop():
        wz[0] = 0.0
    g = ns(['search_cont', 'Turn'], time=types.SimpleNamespace(monotonic=lambda: clock[0]), spin=spin, send=send, stop=stop, pose=pose,
           check=lambda: None, guard_turn=lambda r, d: None, with_limits=lambda k, fn: fn(), one_frame=one_frame, confirm=confirm,
           forward=lambda d: True, front=lambda: 2.0, save_photo=lambda *x, **k: None, target_of=lambda r: None,
           a=types.SimpleNamespace(rounds=rounds, search_wz=0.15, fwd=0.3, search_turn_deg=CONST['SEARCH_TURN_DEG']))
    r = g['search_cont']('bin')
    return r, confirms, g['RUNLOG']


r, confirms, rl = run_search([])
rec = [x for x in rl if 'search_round' in x]
check('L6 기본 odom 400°', CONST['SEARCH_TURN_DEG'] == 400.0)
check('L6 후보 없으면 odom ≥400° 돌고 바퀴 기록(odom·IMU 없음)', r is None and len(rec) == 1 and 400 <= rec[0]['odom_turn_deg'] <= 402
      and 'imu' in rec[0] and rec[0]['target_deg'] == 400.0, rec)
r, confirms, rl = run_search([(20, 21.5, (1.0, 0.36)), (380, 381.5, (1.0, 0.37))])
check('L7 400° 겹침: 20°에서 거절한 후보를 380°에서 다시 확인 안 함(8 cm 안 병합)', r is None and confirms == [20], confirms)
r, confirms, rl = run_search([(20, 21.5, (1.0, 0.36)), (380, 381.5, (0.5, -0.5))])
check('L7 다른 자리 후보는 다시 확인함', confirms == [20, 380], confirms)

# L8 carry_watch
for eff, want in ((None, '못 받음'), ([950.0, 0, 0, 0], '900'), ([300.0, 100, 100, 50], None)):
    log = []
    g = ns(['carry_watch'], effort_ma=lambda e=eff: e, stop=lambda: log.append('stop'), hold=lambda: log.append('hold'))
    try:
        g['carry_watch'](); got = None
    except Abort as e:
        got = str(e)
    ok = (got is None) if want is None else (got is not None and want in got and log == ['stop', 'hold'])
    check(f'L8 carry_watch effort={eff} → {"계속" if want is None else "든 채 정지"}', ok, (got, log))

# L9 종료 코드·RUNLOG·--bin effort 거부(정적 확인)
fin = [n for n in ast.walk(main) if isinstance(n, ast.Try) and n.finalbody]
fsrc = ''.join(ast.get_source_segment(text, x) or '' for t in fin for x in t.finalbody)
check('L9 finally는 RUNLOG가 비어도 기록(if RUNLOG 없음)·exit_code 포함', 'exit_code=RCV[0]' in fsrc and 'if RUNLOG' not in fsrc)
body = ast.get_source_segment(text, main)
check('L9 모든 return이 done()을 거침(디스패처)', all(f'return {x}' not in body.split('    rc = 3')[1] for x in ('2\n', '3\n', '0\n', 'rc\n', '130\n', 'pick(')),)
check('L9 --bin 시작 때 effort 없으면 거부', "if effort_ma() is None and a.bin:" in body and 'return done(2)' in body)
check('L9 Abort·Ctrl+C도 RUNLOG에 남김', "RUNLOG.append(dict(abort=str(e)))" in body and 'RUNLOG.append(dict(interrupted=True))' in body)

# L10 시야 교차 확인(bin_look_v1_calc 함수, 360·480 공칭·위로 3°·실물 보정 위로 4.35°, yaw 0)
# 12-11 정정: bin_look_v1_calc.cam_pose(q, a)는 a>0이면 실제로 아래로 돈다(이름과 반대, 3이 찾음) → '위로 u°' = cam_pose(q, −u).
#   전에는 td=+3(실제 아래 3°)을 '위로 3°'로 검사했다. 정정 결과는 artifacts/bin_look_tiltfix_v1/NOTE.md.
import bin_look_v1_calc as C  # noqa: E402
lk = FRONT[:3] + [FRONT[3] + CONST['BIN_LOOK_DJ4']]
for K, kn in ((C.K360, '360'), (C.K480, '480')):
    for td in (0.0, 3.0, 4.35):
        T = C.cam_pose(lk, -td)
        ok = [C.view(T, K, D, 0.0)['full'] for D in (CONST['BIN_LIM']['R_MIN'], 1.0, CONST['BIN_LIM']['R_MAX'])]
        check(f'L10 보기 자세 {kn} 위로 {td}°: R_MIN·1.0·R_MAX 전체 보임', all(ok), ok)
    check(f'L10 정면 자세 {kn} 1.0 m는 안 보임(12-10 결함 재현)', not C.view(C.cam_pose(FRONT, 0.0), K, 1.0, 0.0)['full'])

print(f'\n{"전부 통과" if not FAILS else "실패 " + str(len(FAILS))}  search_spin {sha(SRC)[:8]}')
sys.exit(1 if FAILS else 0)
