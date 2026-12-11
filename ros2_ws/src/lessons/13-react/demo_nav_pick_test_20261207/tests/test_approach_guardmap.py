#!/usr/bin/env python3
"""12-10 사용자 요청 가짜 시험(ROS·실물 없음, python3로 실행):
G1 GuardMap learn_near: 가까운 물체도 ~2 s·3번 보이면 '원래 있던 것'(멈춘 동안 배움), 기본은 계속 처음 보는 것
G2 export/load_cells: 같은 자세면 넣음, .05 m·3° 넘게 다르거나 칸 크기 다르면 안 넣음
G3 guard_map_load: 고정+읽음 → 새로 안 배움(시작 창도), 고정+못 읽음 → 기본 배우기(경고), 배우기 → learn_near
G4 guard_tick learn 인자: 고정 False, 배우기는 멈춘 동안도 True, 기본은 멈춘 동안 False
G5 guard_map_save: 원자 쓰기(.tmp → 바꿈), 칸·자세
G6 접근 장면: 2 Hz 주기·컬러 jpg·깊이 png·frames.jsonl 필드(명령 .5 s 지나면 0)·잡음이면 마지막 장 is_done·episode.json·종료 코드
G7 정적 연결: pick 안 af_begin('approach', found) → af_lift(들기 판정), done()에서 af_close·af_exit·guard_map_save, spin 안 af_tick, --guard-map이면 LO
(12-10 V2: af_stop은 af_lift(keep)·af_close로 나뉨 — 단계 없이 시작해도 전과 같은 기록이 남는지 G6이 그대로 봄)
"""
import ast
import json
import math
import os
import sys
import tempfile
import types
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve()
PI = HERE.parents[1] / 'pi'
SRC = PI / 'search_spin.py'
sys.path.insert(0, str(PI))
import nav_seen as NS  # noqa: E402
text = SRC.read_text()
tree = ast.parse(text)
main = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'main')
NESTED = {n.name: n for n in main.body if isinstance(n, (ast.FunctionDef, ast.ClassDef))}
FAILS = []


def check(name, cond, info=''):
    print(('PASS ' if cond else 'FAIL ') + name, info if not cond else '')
    if not cond:
        FAILS.append(name)


TOP = {}
for _n in tree.body:   # 모듈 수준 순수 함수·상수(scan72·teach_row·SCAN_BINS·FRAMES_MIN_FREE_MB) — search_spin 전체 import 없이
    if isinstance(_n, ast.FunctionDef) and _n.name in ('scan72', 'teach_row', 'frames_ready'):
        TOP[_n.name] = _n
    elif isinstance(_n, ast.Assign) and any(isinstance(t_, ast.Name) and t_.id in ('SCAN_BINS', 'FRAMES_MIN_FREE_MB') for t_ in _n.targets):
        TOP[_n.targets[0].id] = _n
SS = types.SimpleNamespace()
_g = dict(np=np, math=math, Path=Path)
exec(compile(ast.Module(list(TOP.values()), []), str(SRC), 'exec'), _g)
for _k in TOP:
    setattr(SS, _k, _g[_k])

AFX = ['af_start', 'af_stage', 'af_tick', 'af_episode', 'af_begin', 'af_end', 'af_close', 'af_lift', 'af_exit']


def af_new(**kw):
    d = dict(on=False, done=False, dir=None, n=0, last=0.0, stage='', t0=0.0, wall0=0.0, rows=None, err=0,
             gap=dict(js=0.0, scan=0.0, odom=0.0, color=0.0, depth=0.0), phase=None, ph=None, phases=[], n_gather=0, lift=None,
             done_i=None, closed_code=None)
    d.update(kw)
    return d


def ns(names, **env):
    g = dict(math=math, np=np, os=os, json=json, time=__import__('time'), RUNLOG=[], print=lambda *x, **k: None, NS=NS,
             scan72=SS.scan72, teach_row=SS.teach_row, SCAN_BINS=SS.SCAN_BINS, FRAMES_MIN_FREE_MB=SS.FRAMES_MIN_FREE_MB,
             GATHER=[False], TEACH=dict(goal=None, wp=None, n_wp=None, rest=None, yaw_last=None, turned=0.0))
    g.update(env)
    for nm in names:
        exec(compile(ast.Module([NESTED[nm]], []), str(SRC), 'exec'), g)
    return g


P0 = np.eye(3)
LID = (-0.064, 0.0)
leg = np.array([[0.30, 0.10], [0.31, 0.10], [0.30, 0.11]])   # 가까운 책상 다리(라이다 .4 m 안)
# G1
for near, want in ((True, 0), (False, 3)):
    gm = NS.GuardMap(0.45, learn_s=1.0, learn_near=near)
    gm.update(np.array([[2.0, 0.0]]), P0, LID, 0.0)   # 시작 창
    ns_ = [gm.update(leg, P0, LID, 1.5 + 0.1 * i) for i in range(30)]   # 1.5~4.4 s 계속 보임
    check(f'G1 learn_near={near}: 처음엔 처음 보는 점 3, 3 s 뒤 {want}', ns_[0] == 3 and ns_[-1] == want, ns_)
# G2
gm = NS.GuardMap(0.45, learn_near=True)
gm.K = {(6, 2), (7, 3)}
d = json.loads(json.dumps(gm.export((1.0, 2.0, 0.5))))
for pose, ok in (((1.0, 2.0, 0.5), True), ((1.04, 2.0, 0.5), True), ((1.06, 2.0, 0.5), False), ((1.0, 2.0, 0.5 + math.radians(3.5)), False)):
    g2 = NS.GuardMap(0.45)
    got, why = g2.load_cells(d, pose)
    check(f'G2 자세 {pose} → {"넣음" if ok else "안 넣음"}', got == ok and (g2.K == {(6, 2), (7, 3)}) == ok, why)
g2 = NS.GuardMap(0.45, cell=0.10)
check('G2 칸 크기 다름 → 안 넣음', g2.load_cells(d, (1.0, 2.0, 0.5))[0] is False)
# G3
tmp = Path(tempfile.mkdtemp())
mp = tmp / 'gm.json'
mp.write_text(json.dumps(d))


def g3(freeze, near, path, pose=(1.0, 2.0, 0.5)):
    out = []
    GUARD = dict(map=NS.GuardMap(0.45, learn_s=1.0, learn_near=near and not freeze), frozen=False)
    g = ns(['guard_map_load'], a=types.SimpleNamespace(guard_map=str(path), guard_freeze=freeze), GUARD=GUARD, pose=lambda: pose,
           print=lambda *x, **k: out.append(' '.join(map(str, x))))
    g['guard_map_load']()
    return GUARD, out, g['RUNLOG']


G, out, rl = g3(True, False, mp)
check('G3 고정+읽음 → frozen·시작 창 없음·칸 2', G['frozen'] and G['map'].learn_s < 0 and len(G['map'].K) == 2 and rl[0]['guard_map']['loaded'], out)
G, out, rl = g3(True, False, mp, pose=(1.2, 2.0, 0.5))
check('G3 고정+자세 다름 → 기본 배우기(경고)', not G['frozen'] and G['map'].learn_s == 1.0 and len(G['map'].K) == 0 and '기본 배우기로' in out[0], out)
G, out, rl = g3(False, True, tmp / 'none.json')
check('G3 배우기·파일 없음(첫 회차) → learn_near, 칸 0', not G['frozen'] and G['map'].learn_near and len(G['map'].K) == 0 and '첫 회차' in out[0], out)
G, out, rl = g3(False, True, mp)
check('G3 배우기+읽음 → 칸 넣고 계속 배움', not G['frozen'] and G['map'].learn_near and len(G['map'].K) == 2)
# G4
calls = []


class FakeGM:
    learn_near = False

    def update(self, *x, learn=True):
        calls.append(learn); return 0


for frozen, near, pausing, want in ((True, False, False, False), (False, True, True, True), (False, False, True, False), (False, False, False, True)):
    gm4 = FakeGM(); gm4.learn_near = near
    sc = types.SimpleNamespace()
    GUARD = dict(map=gm4, last_scan=None, pausing=pausing, frozen=frozen, n=0, streak=0)
    g = ns(['guard_tick'], GUARD=GUARD, S=dict(scan=sc), odom_at=lambda t: P0, stamp_s=lambda s: 1.0, scan_pts=lambda s: leg,
           lidar_pose=lambda: (LID[0], LID[1], 0.0))
    calls.clear(); g['guard_tick']()
    check(f'G4 frozen={frozen} learn_near={near} pausing={pausing} → learn={want}', calls == [want], calls)
# G5
gm5 = NS.GuardMap(0.45); gm5.K = {(1, 1)}
p5 = tmp / 'sub' / 'g5.json'
GUARD = dict(map=gm5, frozen=True)
g = ns(['guard_map_save'], a=types.SimpleNamespace(guard_map=str(p5)), GUARD=GUARD, S=dict(odom=1), pose=lambda: (0.1, 0.2, 0.3))
g['guard_map_save']()
dd = json.loads(p5.read_text())
check('G5 저장: 칸·자세, .tmp 안 남음', dd['K'] == [[1, 1]] and dd['pose'] == [0.1, 0.2, 0.3] and not (tmp / 'sub' / 'g5.json.tmp').exists(), dd)
# G6
import cv2  # noqa: E402
clock = [100.0]
H, W = 36, 64
col = types.SimpleNamespace(height=H, width=W, step=W * 3, encoding='rgb8', data=bytes(np.random.randint(0, 255, H * W * 3, np.uint8)), st=5.0)
dep = types.SimpleNamespace(height=H, width=W, step=W * 2, encoding='16UC1', data=np.full(H * W, 700, np.uint16).tobytes(), st=5.01)
js = types.SimpleNamespace(name=['joint1', 'gripper_left_joint'], position=[0.1, 0.01])
S = dict(color=[col], depth=[dep], js=js, odom=1, scan=None, info=types.SimpleNamespace(width=W, height=H, k=[1.0] * 9), t=dict(js=99.95, scan=99.5))
AF = af_new()
LAST_CMD = [0.05, 0.1, 99.9]
af_dir = tmp / 'ep' / 'approach'
g = ns(AFX, a=types.SimpleNamespace(approach_frames=str(af_dir), approach_hz=2.0, item='coke250', orientation='standing', bin=False),
       AF=AF, S=S, LAST_CMD=LAST_CMD, ARM_GOAL=[dict(arm=[0, 0, 0, 0], grip=0.018, label='x')], ITEM_T=[(0.5, 0.0)], RUN_ID=['r6'], SPD=1.0,
       cv2=cv2, stamp_s=lambda m: m.st, pose=lambda: (0.0, 0.0, 0.0))
g['time'] = types.SimpleNamespace(monotonic=lambda: clock[0], time=lambda: 1.7e9 + clock[0], strftime=__import__('time').strftime,
                                  localtime=__import__('time').localtime)
g['af_start']('found')
g['af_tick']()            # 0번(t 0)
clock[0] += 0.3; g['af_tick']()   # 주기 안 → 안 씀
clock[0] += 0.25; g['af_stage']('arm:3/물품 위'); g['af_tick']()   # 1번
clock[0] += 0.6; g['af_tick']()   # 2번: 명령 .5 s 넘음 → 0
g['af_lift'](dict(held=True, lift_held=True))
rows = [json.loads(x) for x in (af_dir / 'frames.jsonl').read_text().splitlines()]
ep = json.loads((af_dir / 'episode.json').read_text())
check('G6 2 Hz: 4장(0·1·2 + 끝 1장), 주기 안 tick은 안 씀', [r['i'] for r in rows] == [0, 1, 2, 3], [r['t'] for r in rows])
check('G6 파일: jpg·depth png 읽힘(깊이 값 700)', all((af_dir / 'frames' / f'{i:06d}.jpg').exists() for i in range(4))
      and int(cv2.imread(str(af_dir / 'frames' / '000001_depth.png'), cv2.IMREAD_UNCHANGED)[0, 0]) == 700)
check('G6 행: 단계·명령(.5 s 안 그대로, 넘으면 0)·팔 목표·관절·대상', rows[0]['stage'] == 'found' and rows[1]['stage'] == 'arm:3/물품 위'
      and rows[0]['cmd']['vx'] == 0.05 and rows[2]['cmd'] == dict(vx=0.0, wz=0.0, age_s=rows[2]['cmd']['age_s']) and rows[0]['arm_goal']['grip'] == 0.018
      and rows[0]['joints']['joint1'] == 0.1 and rows[0]['target_odom'] == [0.5, 0.0], rows[:3])
check('G6 잡음 → 마지막 장만 is_done, episode.json done_index 3·success', [r['is_done'] for r in rows] == [False, False, False, True]
      and ep['done_index'] == 3 and ep['success'] is True and ep['frames'] == 4, ep)
check('G6 행 age_s: 저장 순간 센서 나이(js .05·scan .5 s)', rows[0]['age_s'] == dict(js=0.05, scan=0.5), rows[0].get('age_s'))
check('G6 episode.json max_gap_s 5개(js·scan·odom·color·depth)', set(ep.get('max_gap_s', {})) == {'js', 'scan', 'odom', 'color', 'depth'}, ep.get('max_gap_s'))
# G8 (Lv3 AUTO-TEACH-02 Q2) put 콜백: 접근 장면 저장 중에만 js·scan 받은 간격 최대를 셈
from collections import deque  # noqa: E402
clk = [10.0]
S8 = dict(color=deque(maxlen=8), depth=deque(maxlen=8), t={})
AF8 = dict(on=False, gap=dict(js=0.0, scan=0.0, odom=0.0, color=0.0, depth=0.0))
g8 = ns(['put'], S=S8, AF=AF8, deque=deque, stamp_s=lambda m: 0.0, yaw_of=lambda q: 0.0)
g8['time'] = types.SimpleNamespace(monotonic=lambda: clk[0])
fjs, fsc = g8['put']('js'), g8['put']('scan')
fjs(js); fsc(1); clk[0] += 3.0; fjs(js); fsc(1)          # 저장 전 3 s 끊김 → 세지 않음
AF8['on'] = True
clk[0] += 0.04; fjs(js); clk[0] += 0.9; fjs(js); fsc(1)   # 저장 중: js .9·scan .94
clk[0] += 0.1; fjs(js)
AF8['on'] = False; clk[0] += 5.0; fjs(js)                # 저장 뒤 끊김 → 세지 않음
check('G8 put: 저장 중 간격만 최대(js .90·scan .94), 앞뒤 끊김 안 셈', abs(AF8['gap']['js'] - 0.9) < 1e-9 and abs(AF8['gap']['scan'] - 0.94) < 1e-9, AF8['gap'])
g['af_exit'](0)
check('G6 af_exit: 종료 코드 기록', json.loads((af_dir / 'episode.json').read_text())['exit_code'] == 0)
g['af_tick'](force=True)
check('G6 끝난 뒤 tick은 안 씀·다시 시작 안 함', len((af_dir / 'frames.jsonl').read_text().splitlines()) == 4 and (g['af_start']('found') or not AF['on']))
AF2 = af_new()
af2 = tmp / 'ep2'
g['AF'] = AF2; g['a'] = types.SimpleNamespace(approach_frames=str(af2), approach_hz=2.0, item='coke250', orientation='standing', bin=False)
g['af_start']('found'); g['af_tick'](); g['af_close'](4)
ep2 = json.loads((af2 / 'episode.json').read_text())
check('G6 실패 → is_done 없음·done_index None', ep2['done_index'] is None and ep2['success'] is False
      and not any(json.loads(x)['is_done'] for x in (af2 / 'frames.jsonl').read_text().splitlines()))
g['AF'] = af_new(); g['a'] = types.SimpleNamespace(approach_frames=None, approach_hz=2.0)
g['af_start']('found')
check('G6 --approach-frames 없으면 안 켬', g['AF']['on'] is False)
# G7 정적
pk = text[text.index('    def pick(res, bin_front=None):'):]
check('G7 pick: 집기 조건 통과 뒤 af_begin(approach, found), 들기 판정 출력 뒤 af_lift', pk.index("af_begin('approach', stage='found'") > pk.index('집기 안 함\'); return 7')
      and pk.index('af_lift(dict(held=held') > pk.index("print('*** 들어 올림") and pk.index('af_lift(dict(held=held') < pk.index("arm_to(jg, 2.5, '6/내려놓기'"))
dn = text[text.index('    def done(code):'):text.index('    def done(code):') + 400]
check('G7 done(): af_close·af_exit·guard_map_save', 'af_close(code' in dn and 'af_exit(code)' in dn and 'guard_map_save()' in dn)
sp = text[text.index('    def spin(sec):'):text.index('    def send(vx, wz):')]
check('G7 spin 안 af_tick, send가 LAST_CMD 기록', 'af_tick()' in sp and 'LAST_CMD[:] = [vx, wz, time.monotonic()]' in text)
check('G7 --guard-map이면 LO 켬', "a.move is not None or (a.guard and a.guard_map)):" in text)
print('결과:', 'ALL PASS' if not FAILS else f'FAIL {FAILS}')
sys.exit(1 if FAILS else 0)
