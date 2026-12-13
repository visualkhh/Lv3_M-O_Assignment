"""START-ZONE-01 Lv3 A1 — 미션 쪽: ▶ 확인 직후 첫 search_spin 명령에만 --start-here.
H1 run_mission(start_here=True, first_view) → 첫 명령(turn)만 --start-here / H2 start_here=False → 없음
H3 llm Robot: ▶ 확인(at_start) 뒤 첫 leg에 --start-odom·--start-here, 둘째 leg엔 없음 / H4 ▶ 아님(저장값) → 없음
H5 main: get_start_odom이 at_start면 start_here, 저장값이면 아님"""
import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import mission_run as M
import llm_mission as L
ok = True
def check(n, c, i=''):
    global ok; ok &= bool(c); print('PASS' if c else 'FAIL', n, i)
def runs(start_here):
    cmds = []
    def runner(cmd, capture=False):
        cmds.append(cmd); return (0, '회전 끝: 31°\n이동 끝: 0.58 m') if capture else 0
    try:
        M.run_mission(M.parse_items('coke250:standing'), runner, lambda r: None, max_items=1, first_view=True,
                      start_odom=(0.0, 0.0, 0.0), start_here=start_here, ask=lambda q: 'y')
    except Exception as e:   # noqa: BLE001 — 뒤 단계(보고 읽기 없음)에서 멈춰도 명령 목록만 봄
        pass
    return cmds
c1 = runs(True)
check('H1 첫 명령만 --start-here', len(c1) >= 2 and c1[0].endswith(' --start-here') and '--start-odom=' in c1[0] and all('--start-here' not in c for c in c1[1:]), c1[:2])
c2 = runs(False)
check('H2 start_here 아니면 없음', c2 and all('--start-here' not in c for c in c2))
def robot(at_start):
    got = []
    r = L.Robot('pi', runner=lambda cmd, capture=False: (got.append(cmd) or (0, '')), state_reader=lambda: '', pose_reader=lambda: '')
    orig = M.get_start_odom
    def fake(reader, ask, path=None, log=None):
        if log: log(dict(event='start_odom', at_start=at_start, launch='L1'))
        return (0.1, -0.2, 0.5), 'x'
    L.M.get_start_odom = fake
    try:
        r.start_odom(lambda q: 'y')
    finally:
        L.M.get_start_odom = orig
    r.leg('turn', 31); r.leg('move', 0.5)
    return got
g = robot(True)
check('H3 ▶ 직후 첫 leg만 --start-odom·--start-here', '--start-odom=0.1000,-0.2000,0.50000' in g[0] and g[0].endswith('--start-here') and '--start-here' not in g[1], g)
g = robot(False)
check('H4 저장값(▶ 아님)이면 없음', all('--start-here' not in c and '--start-odom' not in c for c in g), g)
import tempfile, json
d = tempfile.mkdtemp()
def so_main(ans):
    pre = []
    so, why = M.get_start_odom(lambda: 'POSE 0.1 -0.2 0.5\nAGE 0.1\nLAUNCH L1', lambda q: ans, path=os.path.join(d, 's.json'), log=pre.append)
    return so, bool(so is not None and any(r.get('event') == 'start_odom' and r.get('at_start') for r in pre[-1:]))
r1 = so_main('y'); r2 = so_main('n')
check('H5 main 판정: ▶ 확인 y → start_here, n(저장값) → 아님', r1[1] is True and r2[0] is not None and r2[1] is False, (r1, r2))
print('ALL PASS' if ok else 'FAIL'); sys.exit(0 if ok else 1)
