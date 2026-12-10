#!/usr/bin/env python3
"""12-10 B1 시험(ROS·실물 없음): 다시 재기 실패면 집기 중단(종료 14), 처음 값으로 계속하지 않음. 집는 자리는 카메라 재기 없이
다시 재기 값+odom(잰 뒤 이동 > .20 m면 14) — 12-10 Lv3 승인 d98dcc20/8ebca21a, 옛 "마지막 재기" 기대는 대체됨.
search_spin.py main() 안의 pick_measure_decision을 ast로 꺼내 실행하고, pick() 본문의 순서를 정적으로 확인한다."""
import ast
import math
from pathlib import Path
import sys

sys.dont_write_bytecode = True
SRC = Path(__file__).resolve().parents[1] / 'pi' / 'search_spin.py'
text = SRC.read_text()
tree = ast.parse(text)
main = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'main')
NESTED = {n.name: n for n in main.body if isinstance(n, ast.FunctionDef)}
FAILS = []


def check(name, cond, info=''):
    print(('PASS ' if cond else 'FAIL ') + name, info)
    if not cond:
        FAILS.append(name)


g = {'math': math}
exec(compile(ast.Module([NESTED['pick_measure_decision']], []), str(SRC), 'exec'), g)
dec = g['pick_measure_decision']
face = lambda t, res: (t[0] + .01, t[1])            # noqa: E731  가짜 앞면→중심 보정
target = lambda res: res[0]['xy']                  # noqa: E731

for stage in ('remeasure', 'final'):
    t2, msg = dec(stage, (1.0, 0.0), None, '10장 중 같은 자리 0장', face, target)
    check(f'{stage}: 결과 없음 → None(집기 안 함)', t2 is None and '집기 안 함' in msg, msg)
    t2, msg = dec(stage, (1.0, 0.0), [], '0장', face, target)
    check(f'{stage}: 빈 목록 → None', t2 is None)
    t2, msg = dec(stage, (1.0, 0.0), [{'xy': (1.03, 0.0)}], '6장', face, target)
    check(f'{stage}: 성공 → 새 중심 사용', t2 == (1.04, 0.0) and '4.0 cm' in msg, msg)

pick = NESTED['pick']
src = ast.get_source_segment(text, pick)
check('옛 "다시 재기 실패 → 처음 값으로 계속" 출력 없음', "→ 처음 값으로 계속', flush" not in text)
check('pick()에 return 14 두 곳(다시 재기·마지막 재기)', src.count('return 14') == 2)
# [대체됨 12-10, Lv3 승인 d98dcc20/8ebca21a] 옛 기대: 집는 자리(.30)에서 카메라 마지막 재기(confirm near_r .06) → 그 값으로 다시 계산.
#   집는 자리는 D435 깊이 최소 거리 안·그리퍼 가림이라 물리적으로 못 잼(cokefinalmeasure_2612101436) → 마지막 카메라 값은 다시 재기(.42) 값,
#   거기서 집는 자리까지 odom 직진만, 잰 뒤 이동 > FINAL_MOVE_MAX(.20)면 팔 안 내림(14). 아래가 지금 기대.
check('집는 자리 카메라 마지막 재기 없음(confirm near_r .06 없음)', "near_r=0.06" not in src)
i_rem = src.find("pick_measure_decision('remeasure'")
i_tt2 = src.find('t = t2', i_rem)
i_loop = src.find("p1 = tf_pt('link1', 'odom', (t[0], t[1], 0.0))", i_tt2)
i_mv = src.find('if not final_move_ok(moved):')
i_ret = src.find('return 14', i_mv)
i_ik = src.find('arm_ik.ik(gx, gy, gz)')
check('다시 재기 값 t2로 t 갱신 → 집는 자리 접근 → 이동 검사 → IK 순서', 0 < i_rem < i_tt2 < i_loop < i_mv < i_ret < i_ik,
      (i_rem, i_tt2, i_loop, i_mv, i_ret, i_ik))
check('잰 뒤 이동 = 다시 재기 자리(rem_xy)부터', "moved = math.dist(rem_xy, pose()[:2])" in src and src.find('rem_xy = pose()[:2]', i_tt2) > 0)
g2 = {}
exec(compile(ast.Module([n for n in tree.body if isinstance(n, (ast.Assign, ast.FunctionDef)) and
                         getattr(n, 'name', None) == 'final_move_ok' or (isinstance(n, ast.Assign) and any(
                             getattr(t_, 'id', '') == 'FINAL_MOVE_MAX' for t_ in n.targets))], []), str(SRC), 'exec'), g2)
check('FINAL_MOVE_MAX .20: .20 통과·.201 거부', g2['FINAL_MOVE_MAX'] == 0.20 and g2['final_move_ok'](0.20) and not g2['final_move_ok'](0.201))
i_rem2 = src.find("pick_measure_decision('remeasure'")
i_ret2 = src.find('return 14', i_rem2)
check('다시 재기 실패면 t 갱신 전에 return 14', 0 < i_rem2 < i_ret2 < i_tt2)
seg = src[i_mv:i_ik]
check('이동 검사 뒤 IK 전 바퀴 send() 없음', 'send(' not in seg)
check('후보 좌표가 prepick 메타·RUNLOG에 들어감', "candidates=MEAS))" in src and src.count('candidates=MEAS') >= 5)
check('문서에 종료 14 설명', '14 집기 전 측정 실패' in text)
# [대체됨 12-10] 옛 기대: remeasure·final 둘 다 shift_cm. 지금은 final 카메라 재기가 없어 remeasure만 shift_cm, final은 잰 뒤 이동을 기록.
check('Lv3 G3: remeasure 차이 cm·final 잰 뒤 이동 m 기록', src.count('shift_cm=None if') == 1 and "stage='final', camera=False" in src
      and 'moved_since_measure_m=round(moved, 3)' in src)
print('결과:', 'ALL PASS' if not FAILS else f'FAIL {FAILS}')
raise SystemExit(1 if FAILS else 0)
