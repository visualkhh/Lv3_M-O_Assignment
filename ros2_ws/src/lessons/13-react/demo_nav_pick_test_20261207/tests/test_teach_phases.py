#!/usr/bin/env python3
"""12-10 V2 교사 기록(「VLA 261210 2」 제안: phase·phase_done·scan72·teacher·phases 표) 가짜 시험 — ROS·실물 없음, python3로 실행.
P1 scan72: 5° 72칸, 칸 경계·NaN·range_min/max 거름, 빈 칸 None
P2 teach_row: 방위(왼쪽 +, yaw 반영)·거리, 목표 없으면 None
P3 --bin 성공 흐름: bin_search→search→approach→precise(들기 잡음 keep)→carry→drop, 단계 표·행 phase·phase_done 끝 장만·is_done 1장
   찾기 회전 누적 turned_deg, GATHER(정지 확인) 중 주기 장 건넘(수 기록), carry 교사 wp/n_wp·rest_m
P4 운반 중 정지(Abort): carry 단계 실패·why=정지 문구·exit_code
P5 --bin 아님: 들기 빈손이면 precise 실패로 닫고 기록 끝(전과 같음), af_exit 종료 코드
P6 기록 폴더 여유 < FRAMES_MIN_FREE_MB → 기록 안 켬(동작과 무관)
P7 --frames-ready: frames_ready가 회차 폴더에 report.json·manifest·READY → auto_teach_pull --local --once가 가져가고 Pi 쪽 지움
P8 인자: --frames-ready 는 --approach-frames …/approach 와 함께만(search_spin 실제 argparse)
P9 정적 연결: 주 흐름·pick·deliver의 단계 경계 순서
"""
import ast
import json
import math
import os
import subprocess
import sys
import tempfile
import types
from pathlib import Path

import numpy as np
import cv2

HERE = Path(__file__).resolve()
PI = HERE.parents[1] / 'pi'
L = HERE.parents[2]
SRC = PI / 'search_spin.py'
sys.path.insert(0, str(PI))
text = SRC.read_text()
tree = ast.parse(text)
main = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'main')
NESTED = {n.name: n for n in main.body if isinstance(n, (ast.FunctionDef, ast.ClassDef))}
TOP = {}
for n in tree.body:
    if isinstance(n, ast.FunctionDef) and n.name in ('scan72', 'teach_row', 'frames_ready', 'path_len'):
        TOP[n.name] = n
    elif isinstance(n, ast.Assign) and any(isinstance(t, ast.Name) and t.id in ('SCAN_BINS', 'FRAMES_MIN_FREE_MB') for t in n.targets):
        TOP[n.targets[0].id] = n
_g = dict(np=np, math=math, Path=Path)
exec(compile(ast.Module(list(TOP.values()), []), str(SRC), 'exec'), _g)
SS = types.SimpleNamespace(**{k: _g[k] for k in TOP})
FAILS = []


def check(name, cond, info=''):
    print(('PASS ' if cond else 'FAIL ') + name, info if not cond else '')
    if not cond:
        FAILS.append(name)


# P1 scan72
inc = math.radians(1.0)
r = np.full(360, np.inf)
ang = lambda deg: int(round(deg + 180))   # noqa: E731  angle_min −180°
r[ang(0)] = 1.0; r[ang(2)] = 0.8            # 칸 0 → .8
r[ang(-1)] = 2.0                            # −1° = 359° → 칸 71
r[ang(5)] = 1.5                             # 5° 경계 → 칸 1
r[ang(90)] = 0.05                           # range_min .12 이하 → 버림
r[ang(91)] = np.nan                         # NaN → 버림
r[ang(92)] = 0.6                            # 칸 18
r[ang(-90)] = 3.5                           # range_max 3.5 이상 → 버림
b = SS.scan72(r, -math.pi, inc, 0.12, 3.5)
check('P1 scan72: 72칸·칸0 .8·칸71 2.0·칸1 1.5·칸18 .6(.05·NaN 버림)·칸54 None(range_max)·나머지 None',
      len(b) == 72 and b[0] == 0.8 and b[71] == 2.0 and b[1] == 1.5 and b[18] == 0.6 and b[54] is None
      and sum(v is not None for v in b) == 4, [(i, v) for i, v in enumerate(b) if v is not None])
check('P1 빈 scan → 72 None', SS.scan72([], 0.0, inc, 0.1, 3.5) == [None] * 72)

# P2 teach_row
t1 = SS.teach_row((0.0, 0.0, 0.0), (1.0, 1.0), wp=None)
t2 = SS.teach_row((0.0, 0.0, math.pi / 2), (1.0, 0.0))
t3 = SS.teach_row((0.0, 0.0, 0.0), None, wp=2)
check('P2 teach_row: (1,1) 방위 +45°·1.414, yaw 90°에서 (1,0) −90°, 목표 없으면 None', t1['bearing_deg'] == 45.0 and abs(t1['dist_m'] - 1.4142) < 1e-4
      and t2['bearing_deg'] == -90.0 and t3['bearing_deg'] is None and t3['dist_m'] is None and t3['wp'] == 2, (t1, t2, t3))

# 가짜 환경
H, W = 36, 64
clock = [100.0]
POSE = [0.0, 0.0, 0.0]
col = types.SimpleNamespace(height=H, width=W, step=W * 3, encoding='rgb8', data=bytes(np.random.randint(0, 255, H * W * 3, np.uint8)), st=5.0)
dep = types.SimpleNamespace(height=H, width=W, step=W * 2, encoding='16UC1', data=np.full(H * W, 700, np.uint16).tobytes(), st=5.01)
scan = types.SimpleNamespace(ranges=list(r), angle_min=-math.pi, angle_increment=inc, range_min=0.12, range_max=3.5, st=5.02,
                             header=types.SimpleNamespace(frame_id='base_scan'))
js = types.SimpleNamespace(name=['joint1'], position=[0.1])
AFX = ['af_start', 'af_stage', 'af_tick', 'af_episode', 'af_begin', 'af_end', 'af_close', 'af_lift', 'af_exit']


def af_new():
    return dict(on=False, done=False, dir=None, n=0, last=0.0, stage='', t0=0.0, wall0=0.0, rows=None, err=0,
                gap=dict(js=0.0, scan=0.0, odom=0.0, color=0.0, depth=0.0), phase=None, ph=None, phases=[], n_gather=0, lift=None,
                done_i=None, closed_code=None)


def env(frames_dir, bin_=True, min_free=SS.FRAMES_MIN_FREE_MB):
    g = dict(math=math, np=np, os=os, json=json, RUNLOG=[], print=lambda *x, **k: None, cv2=cv2,
             scan72=SS.scan72, teach_row=SS.teach_row, SCAN_BINS=SS.SCAN_BINS, FRAMES_MIN_FREE_MB=min_free,
             GATHER=[False], TEACH=dict(goal=None, wp=None, n_wp=None, rest=None, yaw_last=None, turned=0.0),
             a=types.SimpleNamespace(approach_frames=str(frames_dir), approach_hz=2.0, item='coke250', orientation='standing', bin=bin_),
             AF=af_new(), S=dict(color=[col], depth=[dep], js=js, odom=1, scan=scan, info=types.SimpleNamespace(width=W, height=H, k=[1.0] * 9),
                                 t=dict(js=99.95, scan=99.9, odom=99.98)),
             LAST_CMD=[0.0, 0.2, 99.9], ARM_GOAL=[None], ITEM_T=[None], RUN_ID=['r1'], SPD=1.0, stamp_s=lambda m: m.st, pose=lambda: tuple(POSE))
    for nm in AFX:
        exec(compile(ast.Module([NESTED[nm]], []), str(SRC), 'exec'), g)
    g['time'] = types.SimpleNamespace(monotonic=lambda: clock[0], time=lambda: 1.7e9 + clock[0], strftime=__import__('time').strftime,
                                      localtime=__import__('time').localtime)
    return g


def run_for(g, sec, dyaw=0.0, dx=0.0):
    """spin 흉내: .02 s마다 af_tick(), 자세를 조금씩 움직임."""
    n = int(round(sec / 0.02))
    for _ in range(n):
        clock[0] += 0.02
        POSE[0] += dx / n; POSE[2] = math.remainder(POSE[2] + dyaw / n, 2 * math.pi)
        g['af_tick']()


def rows_of(d):
    return [json.loads(x) for x in (d / 'frames.jsonl').read_text().splitlines()]


tmp = Path(tempfile.mkdtemp())
# P3 --bin 성공
root = tmp / 'shm'
d3 = root / 'bin_1210' / 'ep_120000' / 'approach'
g = env(d3)
AF, TEACH, ITEM_T = g['AF'], g['TEACH'], g['ITEM_T']
POSE[:] = [0.0, 0.0, 3.0]
g['af_begin']('bin_search')
run_for(g, 3.0, dyaw=1.2)                 # 3 s 동안 왼쪽 1.2 rad(±π 넘어감)
g['af_end'](True)
g['af_begin']('search')
run_for(g, 1.0, dyaw=0.4)
g['GATHER'][0] = True; run_for(g, 2.0); g['GATHER'][0] = False   # 정지 확인 2 s → 주기 장 4번 건넘
g['af_end'](True)
ITEM_T[0] = (1.0, 1.0); POSE[:] = [0.0, 0.0, 0.0]
g['af_begin']('approach', stage='found', goal=lambda: ITEM_T[0])
run_for(g, 1.0, dx=0.2)
g['af_end'](True); g['af_begin']('precise', stage='remeasure', goal=(1.0, 1.0))
run_for(g, 1.0)
g['af_lift'](dict(held=True, lift_held=True), keep=True)
g['af_begin']('carry')
ROUTE = [(0.5, 0.5), (1.5, 0.0)]
TEACH.update(goal=lambda: ROUTE[TEACH['wp']] if TEACH['wp'] is not None else None,
             rest=lambda: SS.path_len([tuple(POSE[:2])] + list(ROUTE[TEACH['wp']:])), wp=0, n_wp=2)
run_for(g, 1.0)
g['af_end'](True); g['af_begin']('drop')
run_for(g, 0.6)
g['af_end'](True)
g['af_close'](0)
rows, ep = rows_of(d3), json.loads((d3 / 'episode.json').read_text())
ph = ep['phases']
check('P3 단계 표: bin_search·search·approach·precise·carry·drop 모두 성공·open 없음', [p['phase'] for p in ph] ==
      ['bin_search', 'search', 'approach', 'precise', 'carry', 'drop'] and all(p['ok'] for p in ph) and not any(p.get('open') for p in ph), ph)
check('P3 행 phase = 단계 표 범위(사이 장 없음)', all(rows[i]['phase'] == p['phase'] for p in ph for i in range(p['start_i'], p['end_i'] + 1))
      and ph[0]['start_i'] == 0 and ph[-1]['end_i'] == len(rows) - 1, [(p['phase'], p['start_i'], p['end_i']) for p in ph])
check('P3 phase_done: 단계마다 끝 장 1장씩(6장)', [r_['i'] for r_ in rows if r_['phase_done']] == [p['end_i'] for p in ph]
      and all(p['done_marked'] for p in ph))
check('P3 is_done: precise 끝 장 1장 = done_index·success', [r_['i'] for r_ in rows if r_['is_done']] == [ph[3]['end_i']] == [ep['done_index']]
      and ep['success'] is True and ep['exit_code'] == 0 and ep['teach_v'] == 2 and ep['bin'] is True, ep['done_index'])
check('P3 찾기 회전 누적: bin_search +68.75°(±π 넘어도)·search +22.92°', abs(ph[0]['turned_deg'] - math.degrees(1.2)) < 0.05
      and abs(ph[1]['turned_deg'] - math.degrees(0.4)) < 0.05, (ph[0]['turned_deg'], ph[1]['turned_deg']))
check('P3 GATHER 중 주기 장 건넘 4번·그동안 장 없음', ep['gather_skipped'] == 4, ep['gather_skipped'])
ap = [r_ for r_ in rows if r_['phase'] == 'approach']
check('P3 approach 교사: 물품 (1,1) 방위·거리(처음 45°·1.414)', ap[0]['teacher']['bearing_deg'] == 45.0 and ap[0]['teacher']['goal_odom'] == [1.0, 1.0]
      and ap[-1]['teacher']['dist_m'] < ap[0]['teacher']['dist_m'], ap[0]['teacher'])
ca = [r_ for r_ in rows if r_['phase'] == 'carry']
check('P3 carry 교사: 길 정하기 전 첫 장 목표 없음, 그 뒤 wp 0/2·goal 경유점·rest_m = 지금→경유점→정렬점', ca[0]['teacher']['goal_odom'] is None
      and ca[1]['teacher']['wp'] == 0 and ca[1]['teacher']['n_wp'] == 2
      and ca[1]['teacher']['goal_odom'] == [0.5, 0.5] and abs(ca[1]['teacher']['rest_m'] - SS.path_len([tuple(POSE[:2]), (0.5, 0.5), (1.5, 0.0)])) < 1e-3, ca[:2])
check('P3 행 scan72 72칸·scan_stamp·w_ms·search 장 turned_deg', all(len(r_['scan72']) == 72 for r_ in rows) and rows[0]['scan72'][0] == 0.8
      and rows[0]['scan_stamp'] == 5.02 and all(isinstance(r_['w_ms'], float) for r_ in rows)
      and [r_ for r_ in rows if r_['phase'] == 'search'][0]['teacher']['turned_deg'] == 0.0)
check('P3 episode: scan frame·규칙·labels.phase', ep['scan']['frame_id'] == 'base_scan' and ep['scan']['bins'] == 72 and 'carry' in ep['labels']['phase'])

# P4 운반 중 정지
d4 = tmp / 'p4' / 'approach'
g = env(d4)
g['af_begin']('search'); run_for(g, 0.6); g['af_end'](True)
g['af_begin']('approach', stage='found'); run_for(g, 0.6); g['af_end'](True)
g['af_begin']('precise'); run_for(g, 0.6); g['af_lift'](dict(held=True), keep=True)
g['af_begin']('carry'); run_for(g, 0.6)
g['af_close'](4, '[운반] 정렬점: 120 s 안에 못 감')
ep4 = json.loads((d4 / 'episode.json').read_text())
check('P4 정지: carry 실패·why 정지 문구·exit 4·phase_done 없음·잡음은 성공', ep4['phases'][-1]['phase'] == 'carry' and ep4['phases'][-1]['ok'] is False
      and '120 s' in ep4['phases'][-1]['why'] and ep4['exit_code'] == 4 and ep4['success'] is True
      and not any(r_['phase_done'] for r_ in rows_of(d4) if r_['phase'] == 'carry'), ep4['phases'][-1])

# P5 --bin 아님, 빈손
d5 = tmp / 'p5' / 'approach'
g = env(d5, bin_=False)
g['af_begin']('search'); run_for(g, 0.6); g['af_end'](True)
g['af_begin']('approach', stage='found'); run_for(g, 0.6); g['af_end'](True)
g['af_begin']('precise'); run_for(g, 0.6)
g['af_lift'](dict(held=False), keep=False)
n5 = len(rows_of(d5))
run_for(g, 1.0); g['af_tick'](force=True)
g['af_exit'](9)
ep5 = json.loads((d5 / 'episode.json').read_text())
check('P5 빈손: precise 실패로 닫고 기록 끝(뒤 tick 안 씀)·done_index None·exit 9', ep5['phases'][-1]['phase'] == 'precise' and ep5['phases'][-1]['ok'] is False
      and len(rows_of(d5)) == n5 and ep5['done_index'] is None and ep5['exit_code'] == 9 and g['AF']['on'] is False, ep5['phases'][-1])

# P6 여유 부족
d6 = tmp / 'p6' / 'approach'
g = env(d6, min_free=1e15)
g['af_begin']('search'); run_for(g, 1.0)
check('P6 여유 부족 → 기록 안 켬(frames.jsonl 없음, done)', g['AF']['on'] is False and g['AF']['done'] is True and not (d6 / 'frames.jsonl').exists())

# P7 --frames-ready → puller
rep = tmp / 'pick_r1.json'
rep.write_text(json.dumps(dict(run='r1', exit_code=0)))
nf, nb, msha = SS.frames_ready(str(d3), str(rep))
ep_dir = d3.parent
check('P7 frames_ready: 회차 폴더에 report.json·manifest·READY(= manifest sha)', (ep_dir / 'report.json').exists() and (ep_dir / 'READY').read_text().strip() == msha
      and nf == len(json.loads((ep_dir / 'manifest.json').read_text())['files']) and nf > 10)
pc = tmp / 'pc'
po = subprocess.run([sys.executable, str(PI / 'auto_teach_pull.py'), '--local', '--remote-root', str(root), '--dest', str(pc), '--once'],
                    capture_output=True, text=True, timeout=120)
got = pc / 'bin_1210' / 'ep_120000'
check('P7 auto_teach_pull --local --once: PC에 episode·frames·report, Pi 쪽 회차 폴더 지움', (got / 'approach' / 'episode.json').exists()
      and (got / 'report.json').exists() and (got / 'PULLED.json').exists() and not ep_dir.exists(), po.stdout[-600:] + po.stderr[-600:])

# P8 실제 argparse
envp = dict(os.environ, PYTHONPATH=str(L) + os.pathsep + str(PI))
for args, want in ((['--frames-ready'], True), (['--frames-ready', '--approach-frames', '/dev/shm/x/ep_1/frames'], True)):
    p = subprocess.run([sys.executable, str(SRC)] + args, capture_output=True, text=True, timeout=60, env=envp)
    check(f'P8 {args} → 인자 오류(2)', p.returncode == 2 and '--frames-ready' in p.stderr, (p.returncode, p.stderr[-300:]))

# P9 정적 연결
mf = text[text.index('        if a.bin:\n            af_begin'):]
check('P9 주 흐름 --bin: bin_search → find_bin_with_look → 위치 계산 뒤 af_end → search → 찾은 뒤 af_end → pick',
      mf.index("af_begin('bin_search')") < mf.index('find_bin_with_look()') < mf.index("수거함 위치 계산 실패'); return done(3)\n            af_end(True)")
      < mf.index("af_begin('search')") < mf.index("ires = search('item')") < mf.index("물품 못 찾음'); return done(3)\n            af_end(True)")
      < mf.index('return done(pick(ires, bin_front=B))'))
check('P9 주 흐름 --bin 아님: search_cont 앞 af_begin(search), 찾은 뒤 af_end, 단계 회전에도 같음',
      "af_begin('search')   # V2: 물품 찾기\n            res = search_cont('item')\n            if res is None:\n                print('못 찾음'); return done(3)\n            af_end(True)" in text
      and "af_begin('search')   # V2: 물품 찾기(단계 회전)" in text and "rc = 0\n                    af_end(True)" in text)
pk = text[text.index('    def pick(res, bin_front=None):'):text.index('    def bin_from(res):')]
check('P9 pick: approach → (다시 재기 전) af_end·precise(remeasure) → confirm, 가까우면 precise(near), 들기 af_lift(keep) → carry',
      pk.index("ITEM_T[0] = (float(t[0]), float(t[1]))") < pk.index("af_begin('approach', stage='found', goal=lambda: ITEM_T[0])") < pk.index("af_begin('precise', stage='remeasure', goal=t)")
      < pk.index("res2, why2, _ = confirm('item', near=t") and "af_begin('precise', stage='near', goal=t)" in pk
      and pk.index('af_lift(dict(held=held') < pk.index("af_begin('carry')") < pk.index('rc = deliver(bin_front, Gd, q0)'))   # 12-10 밤 BIN-RESET-01: return deliver → rc = deliver(…) 뒤 --reset
dv = text[text.index('    def deliver(B, G, q0):'):text.index('    FAR = (1e9, 1e9)')]   # 12-10 밤 BIN-RESET-01: deliver 다음에 원위치 함수가 들어옴
check('P9 deliver: put_back 첫 줄 af_end(False, why), 경유점 번호 갱신 뒤 carry_goto, 루프 뒤 af_end·drop, 넣기 끝 af_end 뒤 return 0',
      dv.index('def put_back(why, code):\n            af_end(False, why)') > 0
      and dv.index("TEACH.update(wp=k, n_wp=len(ROUTE))") < dv.index('carry_goto(lambda k=k: ROUTE[k]')
      and dv.index("af_begin('drop', goal=") < dv.index('# 4) 수거함 정면') and dv.rstrip().endswith('af_end(True)   # V2: drop 끝\n        return 0'.rstrip()))
dn = text[text.index('    def done(code):'):text.index('    def done(code):') + 500]
check('P9 done(): 열린 기록은 af_close(code, 마지막 정지 문구)', "af_close(code, next((x.get('abort')" in dn)
fin = text[text.index('    finally:\n        try:\n            stop()'):]
check('P9 finally: 실행 기록을 쓴 뒤 --frames-ready면 frames_ready(실패해도 자료 안 지움)', fin.index("open(fn, 'w').write") < fin.index('frames_ready(AF[')
      and 'READY 쓰기 실패' in fin and fin.index("af_close(RCV[0], '예상 밖 오류로 끝남')") < fin.index('frames_ready(AF['))
print('결과:', 'ALL PASS' if not FAILS else f'FAIL {FAILS}')
sys.exit(1 if FAILS else 0)
