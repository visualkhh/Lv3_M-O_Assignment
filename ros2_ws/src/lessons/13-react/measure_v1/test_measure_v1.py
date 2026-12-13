#!/usr/bin/env python3
"""MEASURE-1212 시험(로봇 0, Pi 0): find_check 좌표 변환·판정·인자 거부, slam_compare 지도 값, mission_all measure 탭 셸."""
import math, os, subprocess, sys
H = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, H)
SH = os.path.join(H, 'mission_all.sh') if os.path.exists(os.path.join(H, 'mission_all.sh')) else os.path.join(H, '..', 'mission_run_v2', 'mission_all.sh')
import find_check as F
import slam_compare as S
fails = 0
def ok(c, m):
    global fails
    print(('PASS ' if c else 'FAIL ') + m); fails += (not c)
# 1 시작 자세 기준 변환: 시작 (1,2) 90°, odom (1,3) → 앞 1 m
x, y = F.to_start_frame([1.0, 2.0, math.pi / 2], [1.0, 3.0]); ok(abs(x - 1) < 1e-9 and abs(y) < 1e-9, 'M1 앞')
x, y = F.to_start_frame([0, 0, 0.3], [math.cos(0.3 + 0.5), math.sin(0.3 + 0.5)]); ok(abs(x - math.cos(.5)) < 1e-9 and abs(y - math.sin(.5)) < 1e-9, 'M2 회전')
# 2 판정: normal 0=맞음, absent 3=맞음, ambiguous 무엇이든 틀림, 130=틀림
ok(F.judge('normal', 0) and not F.judge('normal', 3), 'M3 normal')
ok(F.judge('absent', 3) and not F.judge('absent', 0), 'M4 absent')
ok(not F.judge('ambiguous', 0) and not F.judge('ambiguous', 3), 'M5 ambiguous=보류 없음')
ok(not F.judge('pos', 130), 'M6 Ctrl+C')
# 3 인자 거부·dry(로봇 명령 안 냄)
ok(F.main(['--scene', 'pos', '--item', 'coke250']) == 2, 'M7 pos에 줄자 값 없음 거부')
ok(F.main(['--scene', 'absent', '--item', 'coke250', '--x', '.5', '--y', '0']) == 2, 'M8 absent에 줄자 거부')
r = subprocess.run([sys.executable, os.path.join(H, 'find_check.py'), '--scene', 'normal', '--item', 'coke250', '--dry'],
                   capture_output=True, text=True)
o = r.stdout
ok(r.returncode == 0 and '--approach' not in o and '--pick' not in o and '--bin' not in o and '--yolo' in o
   and 'p3_firstview_test_362b9b57' in o, 'M9 dry: 찾기만·미션 판 폴더·--yolo')
# 4 SLAM 지도 값이 설치도(벽 중심선 2.25×1.909, I2 .749, I1 1.498)와 ±8 cm 안
for m, base in S.MAPS.items():
    P, _ = S.load(base); _, Q = S.align(P); d = S.dists(S.walls(Q))
    ok(abs(d['W'] - 2.25) < .08 and abs(d['H'] - 1.909) < .08 and abs(d['L2'] - .749) < .08
       and (d['L1'] is None or abs(d['L1'] - 1.498) < .08), f'M10 지도 {m} 설치도와 ±8 cm')
# 5 mission_all measure 인자·문법
sh = SH
ok(subprocess.run(['bash', '-n', sh]).returncode == 0, 'M11 문법')
r = subprocess.run(['bash', sh, 'voice', 'measure'], capture_output=True, text=True, env=dict(os.environ, XDG_RUNTIME_DIR='/tmp/claude-1000/s/238130815651/scratchpad/mt'))
ok(r.returncode == 2 and '같이 못 씀' in r.stdout, 'M12 voice+measure 거부')
r = subprocess.run(['bash', sh, 'xyz'], capture_output=True, text=True, env=dict(os.environ, XDG_RUNTIME_DIR='/tmp/claude-1000/s/238130815651/scratchpad/mt'))
ok(r.returncode == 2, 'M13 모르는 인자 거부')
src = open(os.path.join(H, 'find_check.py')).read()
ok("'오답: v1 정답=보류, 코드에 보류 동작 없음'" in src, 'M14 모호 장면 사유 기록(Lv3)')

# ---- Codex R1 (12-12): 실제 search_spin 찾기 함수로 동작 경계 확인(가짜 하드웨어, ROS·SSH·모터 0) ----
import ast, hashlib, types, csv, tempfile, contextlib, io
RR = os.path.abspath(os.path.join(H, '..', '..')) if os.path.basename(os.path.dirname(H)) == 'artifacts' else os.path.abspath(os.path.join(H, '..', '..', '..'))
SS = os.path.join(RR, 'artifacts', 'bin_tags_v1', 'cand5', 'search_spin.py')
sys.path.insert(0, os.path.join(RR, 'lessons', '13-react', 'mission_run_v2'))
import mission_run as MR
ok(hashlib.sha256(open(SS, 'rb').read()).hexdigest() == MR.APPROVED_PI_SHA['search_spin.py'], 'M15 시험 대상 search_spin = 미션 승인 판')
tree = ast.parse(open(SS).read()); mainf = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'main')
fnode = lambda nm: next(n for n in ast.walk(mainf) if isinstance(n, ast.FunctionDef) and n.name == nm)  # noqa: E731
def run_search(rounds, orientation):
    rel, roam = [], []
    a = types.SimpleNamespace(rounds=rounds, search_dir='left', search_wz=.15, orientation=orientation, search_turn_deg=400, fwd=.3, mem=None, roam_views=3)
    g = dict(a=a, math=math, Turn=lambda: types.SimpleNamespace(done=lambda: math.radians(400)), mono=lambda: 0., GWAIT=[0], stop=lambda: None,
             spin=lambda _: None, RUNLOG=[], save_photo=lambda *x, **k: None, relocate=lambda d: rel.append(d), print=lambda *x, **k: None,
             roam_visit=lambda *x, **k: (roam.append(1), (None, False))[1], roam_explore=lambda *x, **k: (roam.append(1), False)[1],
             lowlook_on=lambda *x, **k: roam.append('low'), lowlook_off=lambda *x, **k: None)
    exec(compile(ast.Module([fnode('search_cont')], []), 'search_cont', 'exec'), g)
    g['search_cont']('item')
    return rel, roam
for ori in ('standing', 'lying'):
    rel, roam = run_search(1, ori)
    ok(rel == [] and roam == [], f'M16 --rounds 1 {ori}: 못 찾아도 재배치(전후진)·돌아다니기·낮은 보기 0')
rel, _ = run_search(3, 'standing'); ok(rel == [.3, .3], 'M17 (대조) 기본 rounds 3이면 .30 재배치 2번 — Codex 반례 재현')
arm = []
g2 = dict(mono=lambda: 0., save_photo=lambda *x, **k: None, FRONT_Q=[0., 0., 0., 0.], BIN_LOOK_DJ4=-.2, arm_to=lambda *x, **k: arm.append(list(x[0])),
          ARM0=[None], arm=lambda: [0, 0, 0, 0], ARM_FREE=[False], OAR=types.SimpleNamespace(R_MAX=1.), confirm=lambda *x, **k: (None, 'not confirmed', None),
          RUNLOG=[], print=lambda *x, **k: None, ITEM_R_FAR=1.2)
exec(compile(ast.Module([fnode('cut_look')], []), 'cut_look', 'exec'), g2); g2['cut_look']('item', {'xy': (1., 0.)}, None, 0.)
ok(arm == [[0., 0., 0., -.2], [0., 0., 0., 0.]], 'M18 잘린 의심 팔 = 정면에서 j4 −0.20 보기 → 정면 복귀뿐(문서와 같음)')
r = subprocess.run([sys.executable, os.path.join(H, 'find_check.py'), '--scene', 'absent', '--item', 'coke250', '--dry'], capture_output=True, text=True)
ok('--rounds 1' in r.stdout and '--mem' not in r.stdout, 'M19 dry: --rounds 1, --mem 없음')
# Pi 판 불일치면 실행 안 함(ssh -t 0)
calls = []
F.pi_sha_ok = lambda: (False, 'Pi SHA 불일치: 가짜')
F.subprocess = types.SimpleNamespace(call=lambda *x, **k: calls.append(x) or 0, run=subprocess.run)
with contextlib.redirect_stdout(io.StringIO()):
    rc = F.main(['--scene', 'normal', '--item', 'coke250'])
ok(rc == 2 and calls == [], 'M20 Pi 판 불일치 → 실행 안 함')
# ---- Codex R2: C 지도 L1 미관측 + 줄자 L1 → 예외 없이 CSV(빈칸) ----
with tempfile.TemporaryDirectory() as td:
    S.OUT = td
    with contextlib.redirect_stdout(io.StringIO()):
        rc = S.main(['--tape', 'W=2.2,H=1.86,L2=.74,L1=1.49'])
    rows = list(csv.DictReader(open(os.path.join(td, 'slam_compare.csv'))))
    c1 = [x for x in rows if x['map'] == 'C' and x['name'] == 'L1']
    ok(rc == 0 and len(rows) == 12 and c1 and c1[0]['map_m'] == '' and c1[0]['diff_cm'] == '' and c1[0]['tape_m'] == '1.49', 'M21 C L1 미관측: CSV 12줄, 지도·차이 빈칸')
print('RESULT', 'PASS' if fails == 0 else f'FAIL {fails}')
sys.exit(1 if fails else 0)
