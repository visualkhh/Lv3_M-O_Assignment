#!/usr/bin/env python3
"""12-10 밤 Lv3 VLA-V1-TEAM-V3-01 Q3(「VLA 261210 3」 요청, 기록만): episode.json speed·carry teacher_kind·route_odom(·route_changes)."""
import ast, sys
from pathlib import Path
SRC = Path(__file__).resolve().parent.parent / 'pi' / 'search_spin.py'
src = SRC.read_text(); tree = ast.parse(src)
main = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'main')
fn = next(n for n in main.body if isinstance(n, ast.FunctionDef) and n.name == 'af_route')
ok = n = 0
def check(name, cond, info=''):
    global ok, n
    n += 1; ok += bool(cond); print('PASS' if cond else 'FAIL', name, info)
AF = dict(on=True, n=17, ph=dict(phase='carry'))
env = dict(AF=AF); exec(compile(ast.Module([fn], []), str(SRC), 'exec'), env)
env['af_route']('search_spin_seen', [(0.123456, -1.0), (0.5, 0.25)])
check('E1 carry 단계에 teacher_kind·route_odom([[x,y]…], 4자리)', AF['ph']['teacher_kind'] == 'search_spin_seen' and AF['ph']['route_odom'] == [[0.1235, -1.0], [0.5, 0.25]], AF['ph'])
AF['n'] = 30; env['af_route']('search_spin_seen', [(1, 1)], change=True)
check('E2 우회는 route_changes에 장 번호와 함께 덧붙임(처음 길은 그대로)', AF['ph']['route_changes'] == [dict(i=30, route_odom=[[1.0, 1.0]])] and AF['ph']['route_odom'][0] == [0.1235, -1.0])
AF['ph'] = dict(phase='approach'); env['af_route']('x', [(0, 0)])
check('E3 carry 단계가 아니면 아무것도 안 씀', 'route_odom' not in AF['ph'])
AF['on'] = False; AF['ph'] = dict(phase='carry'); env['af_route']('x', [(0, 0)])
check('E3 기록 꺼짐이면 아무것도 안 씀', 'route_odom' not in AF['ph'])
check('E4 episode.json 맨 위 speed=SPD, 호출 2곳(계획·우회)', "ep = dict(teach_v=2, speed=SPD," in src
      and "af_route('search_spin_seen' if use_seen else 'search_spin_retrace', ROUTE)" in src and "af_route('search_spin_seen', ROUTE, change=True)" in src)
print(f'{ok}/{n} passed'); sys.exit(0 if ok == n else 1)
