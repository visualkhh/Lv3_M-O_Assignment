#!/usr/bin/env python3
"""12-10 운반 우회 가짜 시험(ROS·실물 없음, python3로 실행):
D1 앞 막힘 + 본 바닥 칸이 넓음 → 라이다 점을 장애물 칸으로 넣고 다른 길(Detour, 길이 막힌 점 피함)
D2 본 바닥 칸이 좁은 통로뿐 → 우회 없음 → 정지 대기(wait_clear)
D3 지금 자리에선 길 없고 지나온 빈 칸 .10 후진 뒤엔 있음 → Detour(back .10)
D4 직전과 같은 길 → 다시 우회 안 하고 정지 대기(같은 길 되풀이 방지)
D5 수거함 둘레 라이다 점은 장애물로 안 넣음, 든 물품 점도 뺌
D6 정적: 막혀 기다린 뒤 120 s 시계 다시 시작, deliver가 Detour를 받아 ROUTE 바꿈, 든 채 후진도 900 mA 감시
"""
import ast
import math
import sys
import types
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve()
PI = HERE.parents[1] / 'pi'
SRC = PI / 'search_spin.py'
sys.path.insert(0, str(PI))
import nav_seen as NSm  # noqa: E402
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
FOOT = CONST['FOOT']


def check(name, cond, info=''):
    print(('PASS ' if cond else 'FAIL ') + name, '' if cond else info)
    if not cond:
        FAILS.append(name)


def seen_box(x0, x1, y0, y1):
    s = NSm.SeenFloor()
    c = s.cell
    s.F |= {(i, j) for i in range(int(math.floor(x0 / c)), int(math.floor(x1 / c)) + 1) for j in range(int(math.floor(y0 / c)), int(math.floor(y1 / c)) + 1)}
    return s


def run(seen, pts, pose=(0.0, 0.0, 0.0), goal=(1.5, 0.0), bin_c=(9.0, 9.0), last=None, rear=float('inf'), carry=0.0):
    waits, photos = [], []
    g = dict(math=math, np=np, RUNLOG=[], print=lambda *x, **k: None, NS=NSm, SEEN=[seen], FOOT=FOOT, BIN_EXCL_R=CONST['BIN_EXCL_R'],
             CARRY=[carry], arm_xy=lambda: [(0.30, 0.0, 0.04)], pose=lambda: pose, stop=lambda: None,
             scan_xy=lambda: (np.array([p[0] for p in pts], float), np.array([p[1] for p in pts], float)),
             rear_gap=lambda b: rear, a=types.SimpleNamespace(bin_max_carry=3.0), save_photo=lambda *x, **k: photos.append(x),
             seen_save=lambda *x, **k: None, wait_clear=lambda why, ahead: waits.append(why), LAST_DETOUR=[last])
    for nm in ('Detour', 'carry_blocked'):
        exec(compile(ast.Module([NESTED[nm]], []), str(SRC), 'exec'), g)
    try:
        g['carry_blocked']('경유 1/3: 앞 막힘', 0.35, (lambda: goal, 0.0, bin_c))
        return None, waits, g, photos
    except g['Detour'] as e:
        return e, waits, g, photos


wall = [(0.30, y) for y in np.linspace(-0.12, 0.12, 13)]   # 앞 .30에 판(폭 .24)
# D1
dt, waits, g, ph = run(seen_box(-0.6, 2.0, -1.0, 1.0), wall)
ok = dt is not None and dt.back == 0.0 and not waits
clear = ok and all(min(math.hypot(px - wx, py - wy) for wx, wy in wall) > 0.20 for px, py in dt.route)
check('D1 넓은 본 바닥 → Detour(후진 0), 경유점이 판에서 .20 넘게 떨어짐', clear, (None if dt is None else dt.route, waits, g['RUNLOG']))
check('D1 우회 사진·기록', ph and ph[0][0] == 'detour' and g['RUNLOG'][0]['carry_detour']['detour'] and g['RUNLOG'][0]['carry_detour']['lidar_cells_marked'] > 0)
# D2 좁은 통로(폭 .70)만 봄 → 판으로 막히면 우회 없음
dt, waits, g, _ = run(seen_box(-0.6, 2.0, -0.35, 0.35), wall)
check('D2 좁은 통로 → 우회 없음 → 정지 대기', dt is None and len(waits) == 1, g['RUNLOG'])
# D3 판이 차체 바로 앞(.20) + 옆도 가까움: 지금 자리 원이 막힘, 뒤 빈 칸 → .10 후진 뒤 길
close = [(0.20, y) for y in np.linspace(-0.12, 0.12, 13)] + [(0.0, 0.27), (0.0, -0.27)]
dt, waits, g, _ = run(seen_box(-0.8, 2.0, -1.2, 1.2), close)
tried = g['RUNLOG'][0]['carry_detour']['tried']
check('D3 지금 자리 길 없음 → 지나온 빈 칸 후진 뒤 길(Detour back>0)', dt is not None and dt.back > 0 and tried[0].get('found') is False, tried)
dt, waits, g, _ = run(seen_box(-0.8, 2.0, -1.2, 1.2), close, rear=0.1)
check('D3 뒤에 라이다 점 → 후진 안 함 → 정지 대기', dt is None and len(waits) == 1, g['RUNLOG'][0]['carry_detour']['tried'])
s3 = seen_box(0.0, 2.0, -1.2, 1.2)   # 뒤쪽은 본 적 없는 칸
dt, waits, g, _ = run(s3, close)
check('D3 뒤가 본 바닥 아님 → 후진 안 함 → 정지 대기', dt is None and len(waits) == 1, g['RUNLOG'][0]['carry_detour']['tried'])
# D4 직전과 같은 길
dt1, _, _, _ = run(seen_box(-0.6, 2.0, -1.0, 1.0), wall)
dt, waits, g, _ = run(seen_box(-0.6, 2.0, -1.0, 1.0), wall, last=dt1.route[0])
check('D4 직전과 같은 우회 길 → 정지 대기', dt is None and len(waits) == 1 and g['RUNLOG'][0]['carry_detour']['same_as_last'])
# D5 수거함 둘레 점·든 물품 점은 장애물로 안 넣음
s5 = seen_box(-0.6, 2.0, -1.0, 1.0)
binpts = [(1.6 + 0.05 * i, 0.0) for i in range(3)]
itempt = [(0.30, 0.0)]
dt, waits, g, _ = run(s5, binpts + itempt + wall[:1], bin_c=(1.7, 0.0), carry=0.05)
cells_bin = s5._cells(s5._to_map(np.array(binpts)))
cells_item = s5._cells(s5._to_map(np.array(itempt)))
check('D5 수거함 둘레·든 물품 점은 장애물 칸 아님', not (cells_bin & s5.O) and not (cells_item & s5.O) and (s5._cells(s5._to_map(np.array(wall[:1]))) <= s5.O))
# D6 정적
cg = text[text.index('    def carry_goto('):text.index('    def ik_near(')]
check('D6 carry_goto: 막힘 2곳 모두 carry_blocked + 120 s 시계 다시 시작(TURN-SIDE-01: 서서 돌기 대기 뒤도 다시 시작 → 3곳)',
      cg.count('carry_blocked(') == 2 and cg.count('t0 = mono(); continue') == 3 and 'wait_clear(' not in cg)
dl = text[text.index('        ROUTE[:] = list(route)'):text.index('        # 4) 수거함 정면')]
check('D6 deliver: Detour 받아 ROUTE 바꾸고 처음부터, 후진 먼저', 'except Detour as dt' in dl and 'ROUTE[:] = dt.route; k = 0' in dl and 'forward_back(dt.back)' in dl)
fb = text[text.index('    def forward_back(dist):'):text.index('    def search(kind):')]
check('D6 forward_back: 든 채면 carry_watch', 'if CARRY[0]:\n                carry_watch()' in fb)
print('결과:', 'ALL PASS' if not FAILS else f'FAIL {FAILS}')
sys.exit(1 if FAILS else 0)
