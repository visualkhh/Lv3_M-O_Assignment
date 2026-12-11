#!/usr/bin/env python3
"""12-10 사용자 요청 가짜 시험(ROS·실물 없음, python3로 실행):
B1 side_of 8방향·front_pt_xy(Pi 앞 정지 계산을 후진·회전 뒤 자리로 옮겨 셈)
B2 relocate: 앞 막힘·뒤 빔 → 제자리 회전으로 트인 방향 찾아 회전·전진(후진 0)
B3 relocate: 앞만 막힘·제자리 회전 궤적 막힘 → 후진 .10 뒤 회전으로 계획
B4 relocate: 사방 막힘·뒤 띠도 막힘 → Blocked(종료 5) + block_report('blockfwd', 앞 점)
B5 rotate 시작 전 궤적 막힘 → Blocked + block_report('blockrot', 막는 점·각도)
B6 guard_turn 회전 중 막힘 → Blocked + block_report
B7 block_report: 방향·감지 수단·D435 화면 안/밖·사진 경로·라이다 그림 png/json 저장
B8 종료 처리: Blocked → 코드 5(정적)
B9 태그 표: 기본(임의 대응·확인 전)·확인 뒤 종류별 번호·틀린 표 거부·frame_result가 다른 종류 태그를 rejected로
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
MOD = dict(math=math, np=np, BIN_TAG_IDS=CONST['BIN_TAG_IDS'], BIN_CATS=CONST['BIN_CATS'], BIN_TAGS_DEFAULT=CONST['BIN_TAGS_DEFAULT'],
           LIDAR_MIN_PTS=CONST['LIDAR_MIN_PTS'], LIDAR_LINK_D=CONST['LIDAR_LINK_D'])   # LIDAR-CLUSTER-01 lidar_cluster_keep 기본값
for n in tree.body:
    if isinstance(n, ast.FunctionDef) and n.name in ('side_of', 'front_pt_xy', 'load_bin_tags', 'bin_tag_accept', 'lidar_cluster_keep'):   # lidar_cluster_keep: LIDAR-CLUSTER-01 scan_snapshot
        exec(compile(ast.Module([n], []), str(SRC), 'exec'), MOD)
MOD['SIDE8'] = CONST['SIDE8']
for n in tree.body:
    if isinstance(n, ast.FunctionDef) and n.name in ('side_of',):
        exec(compile(ast.Module([n], []), str(SRC), 'exec'), MOD)
MAIN_ASSIGN = {}
for n in main.body:
    if isinstance(n, ast.Assign) and isinstance(n.targets[0], ast.Name) and n.targets[0].id in ('RELOC_BACKS', 'RELOC_HEADS'):
        exec(compile(ast.Module([n], []), str(SRC), 'exec'), {}, MAIN_ASSIGN)
FAILS = []
FOOT = CONST['FOOT']


def check(name, cond, info=''):
    print(('PASS ' if cond else 'FAIL ') + name, info)
    if not cond:
        FAILS.append(name)


class Abort(Exception):
    pass


def ns(names, **env):
    g = dict(math=math, np=np, os=os, json=json, time=__import__('time'), RUNLOG=[], Abort=Abort, print=lambda *x, **k: None, **CONST)
    g.update(MOD); g.update(MAIN_ASSIGN)
    g.update(env)
    for nm in names:
        exec(compile(ast.Module([NESTED[nm]], []), str(SRC), 'exec'), g)
    return g


# B1
so = MOD['side_of']
check('B1 side_of 8방향', [so(1, 0)[0], so(1, 1)[0], so(0, 1)[0], so(-1, 1)[0], so(-1, 0)[0], so(-1, -1)[0], so(0, -1)[0], so(1, -1)[0]]
      == list(CONST['SIDE8']))
LID = (-0.064, 0.0)
wy = np.linspace(-0.3, 0.3, 61)
WX, WY = np.full_like(wy, 0.5), wy
fp = MOD['front_pt_xy']
d0, p0 = fp(WX, WY, 0.0, 0.0, LID)
d1, _ = fp(WX, WY, 0.0, 0.2, LID)
d2, _ = fp(WX, WY, math.pi, 0.0, LID)
check('B1 front_pt_xy 앞 벽 .5: 지금 ≈.564, 후진 .2 뒤 ≈.764, 뒤돌면 inf', abs(d0 - 0.5645) < 0.01 and abs(d1 - 0.7645) < 0.01 and d2 == float('inf'),
      (round(d0, 3), round(d1, 3), d2, p0))


def reloc_env(X, Y, front0):
    calls = dict(rot=[], back=[], fwd=[], rep=[])
    pos = dict(b=0.0)
    a = types.SimpleNamespace(front_clear=0.75, sweep_margin=0.05, vx=0.08)

    def scan_xy(raw=False):   # LIDAR-CLUSTER-01(12-11): 진짜 scan_xy의 raw 인자 — 가짜는 같은 점
        return np.asarray(X, float), np.asarray(Y, float)

    def block_report(what, tag, sensor, pt=None, gap=None, extra=None):
        calls['rep'].append(dict(what=what, tag=tag, sensor=sensor, pt=pt, gap=gap, extra=extra)); return dict(tag=tag)
    g = ns(['Blocked', 'sweep_gap', 'rear_gap', 'relocate'], a=a, scan_xy=scan_xy, arm_xy=lambda: [(0.30, 0.0, 0.04)], CARRY=[0.0],
           front=lambda: front0, forward=lambda d: calls['fwd'].append(d) or True, lidar_xy=lambda: LID,
           forward_back=lambda b: calls['back'].append(b) or True, rotate=lambda h: calls['rot'].append(h) or h,
           save_photo=lambda *x, **k: 'p', block_report=block_report)
    return g, calls, pos


# B2: 앞 벽만 → 제자리 회전
g, calls, _ = reloc_env(WX, WY, 0.56)
ok = g['relocate'](0.3)
plan = next(x['relocate']['plan'] for x in g['RUNLOG'] if 'relocate' in x)
check('B2 앞 막힘·뒤 빔 → 후진 없이 회전 뒤 전진', ok and calls['back'] == [] and len(calls['rot']) == 1 and calls['fwd'] == [0.3]
      and plan[0] == 0.0 and abs(plan[1]) >= 45, (plan, calls))

# B3: 앞 벽 + 옆 가까운 기둥(제자리 회전 궤적 막힘) → 후진 .10 뒤 회전
ang = np.linspace(-math.pi, math.pi, 120, endpoint=False)
PX = list(WX) + [0.00, 0.00]
PY = list(WY) + [0.17, -0.17]   # 차체 옆 .015 — 제자리에서 돌면 모서리가 닿음
g, calls, _ = reloc_env(PX, PY, 0.56)
try:
    ok = g['relocate'](0.3); err = None
except Abort as e:
    ok, err = False, e
plan = next(x['relocate']['plan'] for x in g['RUNLOG'] if 'relocate' in x)
check('B3 제자리 회전 막힘 → 후진 뒤 회전 계획', ok and plan is not None and plan[0] > 0 and calls['back'] == [plan[0]], (plan, err, calls['rep'][:1]))

# B4: 사방 .45 고리 → Blocked
RX, RY = 0.45 * np.cos(ang), 0.45 * np.sin(ang)
g, calls, _ = reloc_env(RX, RY, 0.45)
try:
    g['relocate'](0.3); err = None
except Abort as e:
    err = e
tried = next(x['relocate']['tried'] for x in g['RUNLOG'] if 'relocate' in x)
check('B4 사방 막힘 → Blocked(5) + blockfwd 상세 기록', err is not None and type(err).__name__ == 'Blocked' and calls['rep']
      and calls['rep'][0]['tag'] == 'blockfwd' and calls['rep'][0]['pt'] is not None and '라이다' in calls['rep'][0]['sensor']
      and any('why' in t for t in tried), (str(err), tried))

# B5: rotate 시작 전 막힘
rep = []
g = ns(['Blocked', 'rotate'], a=types.SimpleNamespace(sweep_margin=0.05, wz=0.2), sweep_gap=lambda deg, detail=False: (0.02, 40.0, (0.30, 0.20)),
       fresh_wait=lambda *x, **k: None,   # O4-FRESH-01: 새 값 흉내
       block_report=lambda *x, **k: rep.append(x) or {}, CARRY=[0.0])
try:
    g['rotate'](90); err = None
except Abort as e:
    err = e
check('B5 rotate 시작 전 궤적 막힘 → Blocked + blockrot(점·간격)', err is not None and type(err).__name__ == 'Blocked' and rep and rep[0][1] == 'blockrot'
      and rep[0][3] == (0.30, 0.20) and '회전 안 함' in str(err), rep[:1])

# B6: guard_turn
rep = []
g = ns(['Blocked', 'guard_turn'], a=types.SimpleNamespace(sweep_margin=0.05), sweep_gap=lambda deg, detail=False: (0.01, 20.0, (-0.1, 0.25)),
       block_report=lambda *x, **k: rep.append(x) or {}, stop=lambda: None, GUARD_T=[0.0])
g['time'] = types.SimpleNamespace(monotonic=lambda: 100.0)
try:
    g['guard_turn'](60.0, math.radians(30)); err = None
except Abort as e:
    err = e
check('B6 회전 중 막힘 → Blocked + blockrot', err is not None and type(err).__name__ == 'Blocked' and rep and rep[0][1] == 'blockrot', rep[:1])

# B7: block_report 실제
tmp = tempfile.mkdtemp()
out = []
g = ns(['block_report', 'scan_snapshot'], save_photo=lambda tag, kind='item', extra=None: f'coke{tag}_2612101700', photo_dir=lambda: tmp,
       cam_view=lambda: (0.0, 35.0, (0.10, 0.0)), scan_xy=lambda raw=False: (RX, RY), arm_xy=lambda: [(0.3, 0.0, 0.04)],
       CONSOLE=['/x/console.log'], RUN_ID=['r1'], cv2=__import__('cv2'), print=lambda *x, **k: out.append(' '.join(map(str, x))))
det = g['block_report']('제자리 +90° 회전 시작 전 거부', 'blockrot', '라이다(/scan) 회전 궤적 검사', (0.60, 0.30), 0.02, dict(cmd_deg=90))
txt = '\n'.join(out)
check('B7 block_report: 방향(왼앞)·감지·D435 화면 안·사진 경로·라이다 그림 파일', det['side'] == '왼앞' and det['in_d435_view'] is True
      and det['d435_photo'] == os.path.join(tmp, 'cokeblockrot_2612101700.jpg') and os.path.exists(det['scan_png']) and os.path.exists(det['scan_json'])
      and '감지 수단' in txt and det['d435_photo'] in txt and det['scan_png'] in txt and '종료 코드 5' in txt, txt)
det2 = g['block_report']('x', 'blockrot', 'y', (-0.30, -0.05), None, None)
check('B7 뒤쪽 장애물은 D435 화면 밖으로 표시', det2['side'] == '뒤' and det2['in_d435_view'] is False and '화면 밖' in out[-1] + '\n'.join(out[-6:]))

# B8
check('B8 Blocked → 종료 코드 5', "rc = 5 if isinstance(e, Blocked) or '회전 안 함' in str(e) else 4" in text)
check('B8 전진 호출 3곳 모두 relocate', text.count('relocate(a.fwd)') == 3 and 'not forward(a.fwd)' not in text and 'if forward(a.fwd)' not in text)

# B9 태그 표
L, A = MOD['load_bin_tags'], MOD['bin_tag_accept']
cfg = L(str(PI / 'bin_tags.json'))
acc, why = A(cfg, 'coke250')
check('B9 bin_tags.json = 임의 대응·확인 전 → 모든 번호', cfg['confirmed'] is False and cfg['tags'] == {30: 'can', 31: 'pet', 32: 'pack'} and acc == {30, 31, 32}, why)
c2 = dict(cfg, confirmed=True)
check('B9 확인 뒤 종류별 번호만', A(c2, 'coke250')[0] == {30} and A(c2, 'pokeball_soda220_nolabel')[0] == {31} and A(c2, 'chocoemong190_choco')[0] == {32}
      and A(c2, 'unknown')[0] == set())
bad = os.path.join(tmp, 'bad.json')
bads = [dict(confirmed='no', tags={'30': 'can', '31': 'pet', '32': 'pack'}, item_category={}),
        dict(confirmed=True, tags={'30': 'can', '31': 'pet'}, item_category={}),
        dict(confirmed=True, tags={'30': 'can', '31': 'can', '32': 'pack'}, item_category={}),
        dict(confirmed=True, tags={'30': 'can', '31': 'pet', '32': 'pack'}, item_category={'coke250': 'glass'})]
nerr = 0
for b in bads:
    json.dump(b, open(bad, 'w'))
    try:
        L(bad)
    except ValueError:
        nerr += 1
check('B9 틀린 표 4가지 모두 거부', nerr == 4, nerr)
check('B9 파일 없으면 기본값(확인 전)', L(os.path.join(tmp, 'none.json'))['source'].startswith('기본값') and L(os.path.join(tmp, 'none.json'))['confirmed'] is False)
tags = [dict(tag_id=30, roi=(1, 1, 2, 2), xy=(1.0, 0.0), side_px=20, depth=1.0), dict(tag_id=31, roi=(5, 5, 2, 2), xy=(1.5, 0.5), side_px=20, depth=1.2)]
g = ns(['frame_result'], img_array=lambda m: m, seen_add=lambda d, T: None, pose=lambda: (0, 0, 0), tag_bins=lambda *x: [dict(t) for t in tags],
       S=dict(info=types.SimpleNamespace(k=[1] * 9)), BIN_CUT=[True], BIN_ACCEPT=[{31}], BIN_TAGS=[c2],
       a=types.SimpleNamespace(shape='off'))   # TRASH-GRASP O4: frame_result가 --shape measured일 때만 깊이 장 보관
f = g['frame_result'](np.zeros((2, 2)), np.zeros((2, 2)), np.eye(4))
check('B9 frame_result: 받을 번호(31)만 후보, 30은 다른 종류로 rejected', f['ok'] and [c['tag_id'] for c in f['candidates']] == [31]
      and f['candidates'][0]['bin_cat'] == 'pet' and len(f['rejected']) == 1 and '다른 종류' in f['rejected'][0]['why'], f['rejected'])
g['BIN_ACCEPT'][0] = {32}
f = g['frame_result'](np.zeros((2, 2)), np.zeros((2, 2)), np.eye(4))
check('B9 맞는 번호 없으면 수거함 아님(다른 종류 태그만 보임)', not f['ok'] and f['reason'] == '다른 종류 수거함 태그만 보임')
print('결과:', 'ALL PASS' if not FAILS else f'FAIL {FAILS}')
sys.exit(1 if FAILS else 0)
