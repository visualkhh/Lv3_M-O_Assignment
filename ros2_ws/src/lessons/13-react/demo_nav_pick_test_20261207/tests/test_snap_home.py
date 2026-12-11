#!/usr/bin/env python3
"""12-10 밤 자동 교사 2회 못 찾음 수정 확인(search_spin snap_home·복귀 목표 고정). 소스 검사 + 처짐 누적 모형."""
import re, sys
from pathlib import Path
SRC = Path(__file__).resolve().parents[1] / 'pi' / 'search_spin.py'
t = SRC.read_text(encoding='utf-8')
FAILS = []


def check(name, ok, info=''):
    print(('PASS ' if ok else 'FAIL ') + name, info)
    if not ok:
        FAILS.append(name)


body = t[t.index('    def snap_home(label):'):t.index('    def go_home(q0')]
check('S1 snap_home: 정면·B 근처면 설계 자세(FRONT_REF·B_REF)로, 오차 .01 넘을 때만 팔 움직임',
      "home_of(q)" in body and "FRONT_REF if h == 'front' else B_REF" in body and 'if err > 0.01:' in body and 'arm_to(ref' in body)
check('S2 snap_home: 근처 아니면 팔 안 움직이고 알림', "if h is None:" in body and body.index('if h is None:') < body.index('arm_to(ref'))
main = t[t.index("        if not a.step_search:"):]
i_snap = main.index("snap_home('물품 찾기 전')"); i_cont = main.index("res = search_cont('item')")
check('S3 연속 회전 찾기 전에 snap_home', i_snap < i_cont)
j = main.index('steps = max(1, round(360 / a.step_deg))')
check('S4 단계 회전 찾기 전에도 snap_home', main.index("snap_home('물품 찾기 전')", j) < main.index("af_begin('search')   # V2: 물품 찾기(단계 회전)"))
pk = t[t.index('    def pick(res, bin_front=None):'):]
pk = pk[:pk.index('    def face_center')]
check('S5 pick 복귀 목표 q0 = 설계 자세(처진 실제값 아님)', "q0 = list(FRONT_REF if home_of(q0) == 'front' else B_REF)" in pk)
# 처짐 누적 모형: 매번 목표에서 .03 처짐. 예전(실제값을 다음 목표로) vs 지금(설계값)
sag, old, new = 0.03, [], []
g_old = g_new = -0.273
for k in range(3):
    a_old = g_old + sag; old.append(a_old); g_old = a_old
    a_new = g_new + sag; new.append(a_new)
check('S6 모형: 예전 방식은 3회에 처짐 3배, 지금은 1배 유지', abs((old[-1] + 0.273) - 3 * sag) < 1e-9 and abs((new[-1] + 0.273) - sag) < 1e-9,
      [round(v, 3) for v in old] + ['|'] + [round(v, 3) for v in new])
print('결과:', 'ALL PASS' if not FAILS else 'FAIL %d' % len(FAILS))
sys.exit(1 if FAILS else 0)
