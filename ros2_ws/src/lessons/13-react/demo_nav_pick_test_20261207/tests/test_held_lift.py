"""HELD-LIFT-01 시험(잡았는데 빈손 판정 보완).
U1~U7 lift_unchanged_held·region_valid_frac 단위(빈 값·NaN·경계).
F1~F7 search_spin grasp_tail의 '닫기→들기 전 깊이→들기→들기 확인' 구간을 떼어 가짜 깊이·시계로 돌림.
R1   실물 재생: 12-10~11 잡기 13회(480·360)의 잡은 직후·들기 뒤 깊이 사진 + 기록된 그리퍼 관절로 판정 → 사람이 확인한 결과와 대조.
     사진이 없으면(팀 clone 등) SKIP.
S1   소스: 들기 전 깊이를 들기(arm_to '5/들기')보다 먼저 받음, GRIP_LAST는 닫기마다 비우고 마지막 값을 남김.
사용: python3 test_held_lift.py [search_spin.py] [camera_scale.py가 있는 폴더] [artifacts 폴더]"""
import ast, json, math, sys, textwrap, types
from pathlib import Path

HERE = Path(__file__).resolve().parent
SS = Path(sys.argv[1]) if len(sys.argv) > 1 else HERE.parent / 'pi' / 'search_spin.py'
CSDIR = Path(sys.argv[2]) if len(sys.argv) > 2 else None
ART = Path(sys.argv[3]) if len(sys.argv) > 3 else Path.home() / 'waffle-mpx-lyrical' / 'artifacts'
SRC = SS.read_text()
mod = ast.parse(SRC)
FAIL = []

import numpy as np  # noqa: E402


def ok(c, msg):
    print(('PASS ' if c else 'FAIL ') + msg)
    if not c:
        FAIL.append(msg)


# 모듈 수준 상수·함수 떼기
WANT_F = {'lift_held', 'lift_region_for', 'held_after_lift', 'region_valid_frac', 'lift_unchanged_held', 'fresh_after'}
WANT_V = {'LIFT_REGION', 'LIFT_VALID_MAX', 'LIFT_DV_MAX', 'GRIP_REACHED_TOL', 'GRIP_LAST', 'GRIP_OPEN', 'GRIP_CLOSED', 'GAP_OPEN', 'GAP_CLOSED'}
nodes = []
for n in mod.body:
    if isinstance(n, ast.FunctionDef) and n.name in WANT_F:
        nodes.append(n)
    elif isinstance(n, ast.Assign) and any(
            (isinstance(t, ast.Name) and t.id in WANT_V) or (isinstance(t, ast.Tuple) and any(isinstance(e, ast.Name) and e.id in WANT_V for e in t.elts))
            for t in n.targets):
        nodes.append(n)
G = dict(np=np, math=math)
exec(compile(ast.Module(nodes, []), 'search_spin', 'exec'), G)
ok(all(k in G for k in WANT_F | WANT_V), f'S0 떼어 낸 이름 모두 있음(없음: {sorted((WANT_F | WANT_V) - set(G))})')
LUH, RVF = G['lift_unchanged_held'], G['region_valid_frac']

# U: 단위
t = 0.0033
ok(LUH(.74, .72, t + .0007, t) is True, 'U1 093130 꼴(변화 −.02·목표보다 .0007 덜 닫힘) → 들림')
ok(LUH(.0, .79, t + .0003, t) is False, 'U2 빈손 꼴(변화 +.79) → 들림 아님')
ok(LUH(.85, .85, t + .0001, t) is False, 'U3 허공을 쥠(화면 그대로·목표 도착) → 들림 아님')
ok(LUH(.10, .36, t + .002, t) is False and LUH(.10, .34, t + .002, t) is True, 'U4 변화 경계 .25(.26 아님·.24 들림)')
ok(LUH(.5, .5, t + .0005, t) is True and LUH(.5, .5, t + .00049, t) is False, 'U5 그리퍼 경계 목표+.0005')
ok(all(LUH(*v) is None for v in [(None, .5, t, t), (.5, None, t, t), (.5, .5, None, t), (.5, .5, t, None), (float('nan'), .5, t + .001, t),
                                  (.5, .5, float('inf'), t), ('x', .5, t, t)]), 'U6 빈 값·NaN·inf·숫자 아님 → None(비교 안 함)')
d = np.zeros((10, 10), np.uint16); d[:5, :] = 300
ok(RVF(d, (0, 1, 0, 1)) == 0.5 and RVF(d, (0, 1, 0, 0.5)) == 1.0 and RVF(d, (0.5, 0.5, 0, 1)) is None, 'U7 영역 유효 비율·빈 영역 None')

# F: grasp_tail 구간 가짜 실행
i0 = SRC.index("            held = grip_close_g3(grip_w)\n")
i1 = SRC.index("            held = held_after_lift(held, lh)\n", i0) + len("            held = held_after_lift(held, lh)\n")
BLK = 'def blk():\n' + textwrap.indent(textwrap.dedent(SRC[i0:i1]), '    ') + '    return held\n'
cs_mod = None
for p in ([CSDIR] if CSDIR else []) + [SS.parent, HERE.parent.parent, Path.home() / 'waffle-mpx-lyrical' / 'lessons' / '13-react']:
    if p and (p / 'camera_scale.py').exists():
        sys.path.insert(0, str(p)); import camera_scale as cs_mod  # noqa: E402
        break
ok(cs_mod is not None, 'S0b camera_scale 찾음')
K360 = [454.388, 0, 322.2, 0, 454.25, 181.6, 0, 0, 1]


def img(frac_in_region, W=640, H=360):
    """LIFT 영역(360 변환) 안 유효 비율이 frac이 되게 만든 깊이."""
    reg = G['lift_region_for'](K360, W, H, cs_mod)
    a = np.zeros((H, W), np.uint16)
    x0, x1, y0, y1 = int(reg[0] * W), int(reg[1] * W), int(reg[2] * H), int(reg[3] * H)
    sub = a[y0:y1, x0:x1].reshape(-1)
    sub[:int(round(frac_in_region * sub.size))] = 300
    a[y0:y1, x0:x1] = sub.reshape(y1 - y0, x1 - x0)
    return a


def run_blk(grip_ok, g, before, after, before_frame=True, after_frame=True):
    T = [0.0]; frames = []; logs = []; RUNLOG = []; tgt = 0.0033
    seq = [0]

    def push(arr):
        seq[0] += 1
        frames.append(dict(t=float(seq[0]), img=arr))

    push(img(0.3))   # 닫기 전 낡은 프레임

    def grip_close_g3(w):
        G['GRIP_LAST'].clear(); G['GRIP_LAST'].update(g=g, tgt=tgt); return grip_ok

    def spin(sec):
        T[0] += sec
        if before_frame and not any(f.get('k') == 'b' for f in frames) and not state['lifted']:
            push(img(before)); frames[-1]['k'] = 'b'

    state = dict(lifted=False)

    def arm_to(j, s, label, tol=None):
        state['lifted'] = True
        if after_frame:
            push(img(after)); frames[-1]['k'] = 'a_old'   # 들기 중 받은 것(t_ref에 포함)

    def spin_after(sec):
        T[0] += sec
        if after_frame and state['lifted'] and not any(f.get('k') == 'a' for f in frames):
            push(img(after)); frames[-1]['k'] = 'a'

    def spin_all(sec):
        (spin_after if state['lifted'] else spin)(sec)

    from collections import deque
    S = dict(depth=deque(maxlen=8), info=types.SimpleNamespace(k=K360, width=640, height=360))

    class _D(deque):
        pass
    dq = frames  # list 그대로 씀
    S['depth'] = dq
    env = dict(G, grip_close_g3=grip_close_g3, grip_w=0.0525, save_photo=lambda *a, **k: None, S=S, stamp_s=lambda m: m['t'],
               spin=spin_all, time=types.SimpleNamespace(monotonic=lambda: T[0]), arm_to=arm_to, jl=None,
               img_array=lambda m: m['img'], CS=cs_mod, RUNLOG=RUNLOG, print=lambda *a, **k: logs.append(' '.join(map(str, a))))
    exec(compile(BLK, 'blk', 'exec'), env)
    held = env['blk']()
    return held, RUNLOG[-1]['lift_check'], logs


h, lc, lg = run_blk(False, 0.0040, 0.74, 0.72)
ok(h is True and lc['lift_held_old'] is False and lc['unchanged_held'] is True and lc['depth_valid_before'] is not None,
   f'F1 093130 꼴: 옛 판정 빈손 → 들기 전후 그대로라 잡음 {lc}')
ok(any('HELD-LIFT-01' in x for x in lg), 'F1b 화면 글에 HELD-LIFT-01 사유')
h, lc, _ = run_blk(False, 0.0036, 0.0, 0.79)
ok(h is False and lc['unchanged_held'] is False, f'F2 빈손 꼴(변화 +.79) → 빈손 {lc}')
h, lc, _ = run_blk(False, 0.0034, 0.85, 0.85)
ok(h is False and lc['unchanged_held'] is False, f'F3 허공 쥠(목표 도착·화면 그대로) → 빈손 {lc}')
h, lc, lg = run_blk(False, 0.0040, 0.74, 0.72, before_frame=False)
ok(h is False and lc['unchanged_held'] == 'unknown' and lc['depth_valid_before'] is None and any('들기 전 깊이' in x for x in lg),
   f'F4 들기 전 프레임 안 옴 → 비교 안 함·옛 판정 그대로 {lc}')
h, lc, _ = run_blk(False, 0.0036, 0.10, 0.12)
ok(h is True and lc['lift_held_old'] is True, f'F5 옛 판정(유효 < .5)은 그대로 잡음 {lc}')
h, lc, _ = run_blk(False, None, 0.74, 0.72)
ok(h is False and lc['unchanged_held'] == 'unknown', f'F6 그리퍼 값 없음 → 비교 안 함 {lc}')
h, lc, _ = run_blk(True, 0.0050, 0.0, 0.79)
ok(h is True and lc['lift_held'] is False, f'F7 그리퍼 잡음은 그대로(들기 확인은 승격만) {lc}')

# R: 실물 재생
cases = HERE / 'replay_cases.json'
if not cases.exists() or not ART.exists():
    print('SKIP R1 실물 사진 없음')
else:
    import cv2
    rows = json.loads(cases.read_text()); n = 0; wrong = []
    gtj = lambda gap: G['GRIP_CLOSED'] + (gap - G['GAP_CLOSED']) / (G['GAP_OPEN'] - G['GAP_CLOSED']) * (G['GRIP_OPEN'] - G['GRIP_CLOSED'])  # noqa: E731
    tgt = max(G['GRIP_CLOSED'], gtj(0.0525 - 0.010))
    for run, meta, dg, dp, g, truth in rows:
        if not all((ART / x).exists() for x in (meta, dg, dp)):
            print(f'SKIP R1 {run} 사진 없음'); continue
        K = json.loads((ART / meta).read_text())['K']
        a = cv2.imread(str(ART / dg), cv2.IMREAD_UNCHANGED); b = cv2.imread(str(ART / dp), cv2.IMREAD_UNCHANGED)
        H, W = b.shape[:2]
        reg = G['lift_region_for'](K, W, H, cs_mod)
        lh_old, fa = G['lift_held'](b, region=reg)
        fb = G['region_valid_frac'](a, reg)
        lu = LUH(fb, fa, g, tgt)
        held = bool(lh_old or lu)   # 그리퍼 판정은 13회 모두 '잡음 아님' 또는 들기 확인으로 바뀐 것 — 들기 확인만 봄
        n += 1
        print(f'    {run} {W}x{H} 사람 {truth:5s} 들기 전 {fb:.2f} 뒤 {fa:.2f} 변화 {fa - fb:+.2f} 그리퍼 목표+{g - tgt:+.4f} 옛 {lh_old} 새 {lu} → {"held" if held else "empty"}')
        if held != (truth == 'held'):
            wrong.append(run)
    ok(n >= 12 and not wrong, f'R1 실물 {n}회 판정 = 사람 확인(틀림 {wrong})')

# S: 소스
gt = SRC[i0:i1]
ok(gt.index('d_before = fresh_after') < gt.index("arm_to(jl, 2.5, '5/들기'"), 'S1 들기 전 깊이를 들기보다 먼저 받음')
gc0 = SRC.index('    def grip_close_g3(width):'); gc1 = SRC.index('\n    def ', gc0 + 10)
gc = SRC[gc0:gc1]
ok(gc.index('GRIP_LAST.clear()') < gc.index('grip_pub.publish') < gc.index('GRIP_LAST.update(g=g, tgt=tgt)'), 'S2 GRIP_LAST: 닫기 전에 비우고 마지막 g·목표를 남김')
ok("depth_valid_before=fb, dv=dv), keep=keep_rec)" in SRC, 'S3 교사 기록(af_lift)에 들기 전 유효·변화')
print('FAILS', len(FAIL))
sys.exit(1 if FAIL else 0)
