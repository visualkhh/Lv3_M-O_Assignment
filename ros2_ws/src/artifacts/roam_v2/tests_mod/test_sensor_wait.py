"""SENSOR-WAIT-01 가짜 시험: search_spin의 SENSOR_LIMS·sensor_wait·check·check_wheels를 AST로 떼어 가짜 시계·센서로 돌림.
S1 202958 그대로(odom 0.68 → 0.3 s 뒤 0.99, 그 뒤 1.5 s에 돌아옴) → 종료 대신 기다렸다 계속, paused_s 증가
S2 끝내 안 돌아옴 → --sensor-wait 5 s 뒤 Abort('odom 끊김 … 기다려도 안 돌아옴')
S3 0.3 s 안 회복 → 지금처럼 기다림 없음(stale 기록만)
S4 운반 중(check_wheels) 끊김 → 기다리는 동안 carry_watch 호출, 회복 뒤 계속
S5 운반 중 기다리다 팔 전류 > 900 → carry_watch의 Abort가 그대로 나감
S6 한 번 오고 다시 끊김 → 계속했다 다음 검사에서 다시 기다림(기준은 check()와 같음)
S7 정적: 기준판 대비 바뀐 함수는 check·check_wheels·새 sensor_wait와 인자 1줄뿐
사용: python3 test_sensor_wait.py [search_spin.py] [기준판] — 인자 없으면 ../pi/search_spin.py(복사 트리 tests/ 안)"""
import ast, math, sys, difflib
from pathlib import Path

SS = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parent.parent / 'pi' / 'search_spin.py'   # 회귀에서는 인자 없이(복사 트리 tests/)
SRC = SS.read_text()
mod = ast.parse(SRC)
main = next(n for n in mod.body if isinstance(n, ast.FunctionDef) and any(
    isinstance(m, ast.FunctionDef) and m.name == 'sensor_wait' for m in n.body))
want = ('sensor_wait', 'check', 'check_wheels')
nodes = [m for m in main.body if (isinstance(m, ast.FunctionDef) and m.name in want) or
         (isinstance(m, ast.Assign) and any(isinstance(t, ast.Name) and t.id == 'SENSOR_LIMS' for t in m.targets))]
CODE = compile(ast.Module(nodes, []), 'search_spin', 'exec')
FAIL = []


def ok(c, msg):
    print(('PASS ' if c else 'FAIL ') + msg)
    if not c:
        FAIL.append(msg)


class Abort(Exception):
    pass


def env(arrive, carry=None, effort=lambda t: 300, wait=5.0):
    """arrive(k, t) → 그 시각에 센서 k 메시지가 오는가. 가짜 시계 T, spin은 0.02 s씩 진행."""
    T = [100.0]
    S = {'t': {'odom': 100.0, 'js': 100.0, 'scan': 100.0}}
    log, calls = [], dict(stop=0, cw=0, guard=0)

    class TM:
        @staticmethod
        def monotonic():
            return T[0]

    def spin(sec):
        end = T[0] + sec
        while T[0] < end - 1e-9:
            T[0] += 0.02
            for k in S['t']:
                if arrive(k, T[0]):
                    S['t'][k] = T[0]

    def stop():
        calls['stop'] += 1

    def carry_watch():
        calls['cw'] += 1
        if effort(T[0]) > 900:
            raise Abort('운반 중 팔 전류 > 900')

    def guard_check():
        calls['guard'] += 1

    class A:
        sensor_wait = wait
    g = dict(time=TM, S=S, RUNLOG=log, spin=spin, stop=stop, carry_watch=carry_watch, guard_check=guard_check, Abort=Abort,
             GUARD=dict(paused_s=0.0), CARRY=[carry], a=A, math=math, print=lambda *x, **k: None,
             ARM_FREE=[True], ARM0=[None], arm=lambda: [0, 0, 0, 0])
    exec(CODE, g)
    return g, T, S, log, calls


def gap(k0, t0, t1):
    return lambda k, t: not (k == k0 and t0 <= t < t1)


# S1: 202958 — odom이 100.0 이후 끊김, 101.5에 돌아옴. 100.68에 check
g, T, S, log, c = env(gap('odom', 100.0, 101.5))
T[0] = 100.68; S['t']['js'] = S['t']['scan'] = 100.66
g['check']()
sw = [x['sensor_wait'] for x in log if 'sensor_wait' in x]
ok(sw and sw[0]['recovered'] and 'odom' in sw[0]['stale'], f'S1 202958 끊김 → 종료 대신 기다렸다 계속 {sw}')
ok(g['GUARD']['paused_s'] > 0.5 and c['stop'] >= 1, f"S1 기다린 시간 mono에서 뺌 paused_s {g['GUARD']['paused_s']:.2f}·바퀴 정지 {c['stop']}")
ok(log[0].get('stale') == {'odom': 0.68} and log[0]['recovered'] is False, f'S1 기존 stale 기록 그대로 {log[0]}')

# S2: 끝내 안 옴
g, T, S, log, c = env(gap('odom', 100.0, 1e9))
T[0] = 100.68; S['t']['js'] = S['t']['scan'] = 100.66
try:
    g['check'](); ok(False, 'S2 Abort 안 남')
except Abort as e:
    sw = [x['sensor_wait'] for x in log if 'sensor_wait' in x]
    ok('odom 끊김' in str(e) and '기다려도 안 돌아옴' in str(e) and sw[0]['recovered'] is False and 4.9 < sw[0]['waited_s'] < 5.3,
       f'S2 5 s 기다려도 안 오면 종료(4와 같은 Abort) {e} {sw}')

# S3: 0.3 s 안 회복
g, T, S, log, c = env(gap('odom', 100.0, 100.8))
T[0] = 100.6; S['t']['js'] = S['t']['scan'] = 100.58
g['check']()
ok(not any('sensor_wait' in x for x in log) and log[0]['recovered'] is True and g['GUARD']['paused_s'] == 0.0,
   f'S3 0.3 s 안 회복 → 지금처럼 기다림 없음 {log}')

# S4: 운반 중 check_wheels
g, T, S, log, c = env(gap('odom', 100.0, 101.2), carry=0.026)
T[0] = 100.6; S['t']['js'] = S['t']['scan'] = 100.58
g['check_wheels']()
sw = [x['sensor_wait'] for x in log if 'sensor_wait' in x]
ok(sw and sw[0]['recovered'] and c['cw'] >= 3 and log[0].get('where') == 'carry' and c['guard'] == 1,
   f"S4 운반 중 끊김 → 세워서 기다림·팔 전류 감시 {c['cw']}번·guard 1번 {sw}")

# S5: 운반 중 기다리다 전류 초과
g, T, S, log, c = env(gap('odom', 100.0, 1e9), carry=0.026, effort=lambda t: 1000 if t > 101.5 else 300)
T[0] = 100.6; S['t']['js'] = S['t']['scan'] = 100.58
try:
    g['check_wheels'](); ok(False, 'S5 Abort 안 남')
except Abort as e:
    ok('900' in str(e), f'S5 기다리는 중 팔 전류 > 900 → carry_watch 종료 그대로 {e}')

# S6: 깜박임 — 회복 기준은 check()와 같음(각 센서 lim 안에 하나). odom이 101.0에 한 번만 오고 다시 끊김
#     → 그때는 계속(기다림 1), 다음 check에서 다시 끊김 → 또 세워서 기다림, 끝내 안 오면 종료
seq = lambda k, t: not (k == 'odom' and (100.0 <= t < 101.0 or t >= 101.02))
g, T, S, log, c = env(seq)
T[0] = 100.6; S['t']['js'] = S['t']['scan'] = 100.58
g['check']()
T[0] += 0.3
try:
    g['check'](); ok(False, 'S6 두 번째 Abort 안 남')
except Abort as e:
    sw = [x['sensor_wait'] for x in log if 'sensor_wait' in x]
    ok(len(sw) == 2 and sw[0]['recovered'] and not sw[1]['recovered'],
       f"S6 한 번 오고 다시 끊김 → 계속했다 다음 검사에서 다시 기다림·안 오면 종료 {[(x['recovered'], x['waited_s']) for x in sw]}")

# S7: 정적 diff
import os
# S7 기준판: TURNCLOSE_BASE(run_in_copy_tree.sh가 넘김) > 기본 ac73728e(= 최종 05dfc64d에서 1의 패치 5개만 뺀 판, Lv3 05dfc64d 설치 조건 12-11) > 없으면 건너뜀
base = Path(os.environ.get('TURNCLOSE_BASE') or str(Path.home() / 'waffle-mpx-lyrical/artifacts/crushed_candidate_v1/cand2/search_spin_lowobs_crushed_on_4cf28a62.py'))
if len(sys.argv) > 2:
    base = Path(sys.argv[2])
if base.exists():
    B = ast.parse(base.read_text())
    bm = next(n for n in B.body if isinstance(n, ast.FunctionDef) and n.name == main.name)
    fb = {m.name: ast.dump(m) for m in bm.body if isinstance(m, ast.FunctionDef)}
    fn = {m.name: ast.dump(m) for m in main.body if isinstance(m, ast.FunctionDef)}
    changed = sorted(k for k in fn if fb.get(k) != fn[k])
    ok(set(changed) <= {'check', 'check_wheels', 'sensor_wait', 'carry_turn', 'turn_pick', 'turn_pref', 'near_closer', 'carry_goto', 'deliver', 'turn_ok', 'rotate',   # rotate: TIMEOUT-RC-01(시간 초과 표시만)
                        'grip_close_g3', 'grasp_tail',   # HELD-LIFT-01(12-11): 닫기 값 남김·들기 전 깊이 비교
                        'scan_xy', 'scan_snapshot', 'corridor_hits', 'ref_capture', 'bin_reloc', 'scan_rec', 'done',   # LIDAR-CLUSTER-01(12-11): done = 끝 기록 thin_lidar
                        'pick_lying',   # O4-STRAIGHT-01(12-11, 3): 안의 go_spot 직선 이동
                        'fresh_wait',   # O4-FRESH-01(12-11, 3): rotate·pick_lying 앞 센서 새 값 확인(새 함수)
                        'cut_suspect', 'cut_look', 'search_cont',   # FAR-LOOK-01(12-11, 2): 먼 물품 의심·보기 자세 확인(search_cont는 문구만)
                        'lo_apply', 'frame_result', 'roam_bin_items', 'roam_collect', 'roam_visit', 'roam_tag_turn',
                        'roam_approach', 'roam_mark', 'roam_seen_now', 'roam_free', 'roam_explore'},   # ROAM-SEARCH-01 (a)·02(12-11, 4): --mem일 때만(search_cont·done도)
       f'S7 바뀐 함수 {changed}')
    ok("'--sensor-wait', type=float, default=5.0" in SRC, 'S7 --sensor-wait 기본 5 s')
else:
    print(f'SKIP S7 바뀐 함수 비교(기준판 {base} 없음)')
    ok("'--sensor-wait', type=float, default=5.0" in SRC, 'S7 --sensor-wait 기본 5 s')
print('FAILS', len(FAIL))
sys.exit(1 if FAIL else 0)
