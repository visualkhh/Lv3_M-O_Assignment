#!/usr/bin/env python3
"""CONFIRM-EARLY-01 시험(python3): 물품 찾기 확인은 같은 자리 a.confirm_need장이 맞는 순간 멈춤.
연결 전 판(SS_BASE)과 새 판(SS_PATH)의 gather+confirm을 같은 가짜 장 흐름·가짜 시계로 실행해 비교한다.
- 통과/거부가 같다(무작위 장면, near/avoid/None 장/8 s 시간 초과 포함).
- 다시 재기(allow_grip_zone)·수거함(bin)은 결과·장 수·RUNLOG가 완전히 같다.
- YOLO 켜짐이면 보낸 장 = 멈출 때까지 모은 장 가운데 처음·가운데·끝.
사용: SS_BASE=<바꾸기 전 search_spin> python3 tests/test_confirm_early.py"""
import os, sys, math, time, json, textwrap, random, statistics
from types import SimpleNamespace as NS
from pathlib import Path
HERE = Path(__file__).resolve().parents[1]
if not (HERE / 'pi' / 'yolo_check.py').exists():   # 설치 전에는 artifacts/confirm_early_v1에 둠 → 공유 폴더를 씀
    HERE = Path(os.path.expanduser('~/waffle-mpx-lyrical/lessons/13-react/demo_nav_pick_test_20261207'))
P = Path(os.environ.get('SS_PATH', HERE / 'pi' / 'search_spin.py'))
B = Path(os.environ['SS_BASE']) if os.environ.get('SS_BASE') else None
sys.path.insert(0, str(HERE / 'pi'))
import yolo_check as YC  # noqa: E402
FAIL = []


def check(n, ok, info=''):
    print(('PASS ' if ok else 'FAIL ') + n + (f'  {info}' if info else ''))
    if not ok:
        FAIL.append(n)


def fn(src, name, nxt):
    return textwrap.dedent(src[src.index(f'    def {name}('):src.index(f'    def {nxt}(')])


t = P.read_text(encoding='utf-8')
check('B0 연결 전 판 사본(SS_BASE) 있음', B is not None and B.exists(), str(B))
if FAIL:
    print('FAIL'); sys.exit(1)
b = B.read_text(encoding='utf-8')
cf = fn(t, 'confirm', 'find_bin_with_look')
check('S1 조기 종료는 물품 찾기 확인만', "early = kind == 'item' and not allow_grip_zone" in cf
      and "fr = gather(kind, done=(lambda out: (lambda b: b is not None and b[0][0] >= a.confirm_need)(score(out))) if early else None)" in cf)
check('S2 gather는 done 없으면 그대로(n장·timeout)', "def gather(kind, n=10, timeout=8.0, done=None):" in t and "if done is not None and done(out):" in t)
check('S3 다시 재기 호출은 allow_grip_zone=True 그대로', "confirm('item', near=t, near_r=0.10, allow_grip_zone=True)" in t)
check('S4 RUNLOG confirm 줄에 early', "grip_zone=allow_grip_zone, early=early)" in cf)


class Clock:
    def __init__(self): self.t = 1000.0
    def monotonic(self): return self.t


def run(src, stream, dt, kind, kw, yolo_ok=None):
    """src의 gather+confirm을 가짜 장 흐름으로 실행 → (결과 res/None, 이유, 모은 장 수, RUNLOG, 보낸 YOLO 장)"""
    clk = Clock(); it = iter(stream); sent = []
    tm = NS(monotonic=clk.monotonic, time=time.time, strftime=time.strftime)

    def one_frame(last):
        clk.t += dt
        f = next(it, None)
        return None if f is None or f == 'none' else (f, last)

    class Cli:
        def check(self, frames, item):
            sent.append([r for _, r in frames])
            return dict(ok=yolo_ok, verdict='match' if yolo_ok else 'none', why='y', per_frame=[], wait_ms=5, sent=[], _jpeg=[])
    ns = dict(math=math, json=json, os=os, time=tm, OAR=NS(R_MIN=0.35), RUNLOG=[], YC=YC, LO={'pause': False}, GATHER=[False],
              GATHER_C=[[]], LAST_C=['col'], YOLO=[Cli() if yolo_ok is not None else None], spin=lambda s: None, check=lambda: None,
              with_limits=lambda k, f: f(), one_frame=one_frame, a=NS(confirm_need=3, item='coke250', no_photo=True),
              mono=clk.monotonic, ITEM_SHORT={}, photo_dir=lambda: '/nonexistent')
    ns['print'] = lambda *x, **k: None   # [YOLO] 줄 숨김
    for name, nxt in (('gather', 'yolo_confirm'), ('yolo_confirm', 'confirm'), ('confirm', 'find_bin_with_look')):
        exec(fn(src, name, nxt), ns)
    res, why, fr = ns['confirm'](kind, **kw)
    return res, why, len(fr), ns['RUNLOG'], sent


def frame(xys, dist0=0.6):
    return dict(ok=True, candidates=[dict(xy=list(xy), dist=dist0 + 0.01 * k, roi=[10, 20, 30, 40]) for k, xy in enumerate(xys)],
                rejected=[dict(xy=[0.4, 0.0], why=['그리퍼 자리'], dist=0.3)], cam_xy=(0, 0))


rng = random.Random(7)
scen = []
for k in range(400):
    p = rng.choice([0.0, 0.15, 0.3, 0.5, 0.8, 0.95, 1.0])
    T = (rng.uniform(0.5, 1.2), rng.uniform(-0.4, 0.4))
    st = []
    for i in range(14):
        if rng.random() < 0.12:
            st.append('none'); continue
        xs = []
        if rng.random() < p:
            xs.append((T[0] + rng.gauss(0, 0.008), T[1] + rng.gauss(0, 0.008)))
        for _ in range(rng.randint(0, 2)):   # 잡음 후보(다른 자리, 가끔 같은 자리 가까이)
            xs.append((rng.uniform(0.4, 1.3), rng.uniform(-0.5, 0.5)))
        rng.shuffle(xs); st.append(frame(xs))
    kw = rng.choice([{}, dict(near=T, near_r=0.10), dict(avoid=((T[0] + 0.05, T[1]), 0.04)), dict(avoid=((2.0, 2.0), 0.3))])
    dt = rng.choice([0.5, 0.7, 0.9])   # .9이면 8 s 시간 초과로 10장 못 채움
    scen.append((st, kw, dt, T))

same, early_n, nfr_pass, dif_cm, mism, big = 0, 0, [], [], [], []
for st, kw, dt, T in scen:
    rb = run(b, st, dt, 'item', kw); rn = run(t, st, dt, 'item', kw)
    if (rb[0] is None) == (rn[0] is None):
        same += 1
    else:
        mism.append((rb[1], rn[1]))
    if rn[0] is not None:
        nfr_pass.append(rn[2]); early_n += rn[2] < rb[2]
        xb = statistics.median(r['candidates'][0]['xy'][0] for r in rb[0]); yb = statistics.median(r['candidates'][0]['xy'][1] for r in rb[0])
        xn = statistics.median(r['candidates'][0]['xy'][0] for r in rn[0]); yn = statistics.median(r['candidates'][0]['xy'][1] for r in rn[0])
        dif_cm.append(100 * math.hypot(xb - xn, yb - yn))
        if dif_cm[-1] > 3:
            big.append((round(dif_cm[-1], 1), rn[1], rb[1], round(100 * math.hypot(xn - T[0], yn - T[1]), 1), round(100 * math.hypot(xb - T[0], yb - T[1]), 1)))
    if rn[0] is None and rb[0] is None:
        assert rn[2] == rb[2], (rn[2], rb[2])
check('E1 물품 찾기: 통과/거부가 연결 전 판과 같음(무작위 400장면, near·avoid·None 장·시간 초과 포함)', same == len(scen), f'{same}/{len(scen)} {mism[:2]}')
check('E2 통과면 같은 자리 3장에서 멈춤(모은 장 ≥3, 10 이하)', nfr_pass and min(nfr_pass) >= 3 and max(nfr_pass) <= 10,
      f'통과 {len(nfr_pass)}건 · 모은 장 {sorted(set(nfr_pass))} · 조기 {early_n}건')
q = sorted(dif_cm)
print(f'   정보: 다가갈 목표(맞은 장 xy 중앙값) 10장 대비 차이 cm  중앙 {statistics.median(q):.2f} · p90 {q[int(.9 * len(q))]:.2f} · 최대 {q[-1]:.2f}  (장마다 잡음 σ .8 cm)')
print(f'   정보: 3 cm 넘게 다른 {len(big)}건 (차이·새 판·옛 판·새 판 목표–진짜·옛 판 목표–진짜 cm): {big[:6]}')
ok_fail_full = all(run(t, st, dt, 'item', kw)[2] == run(b, st, dt, 'item', kw)[2] for st, kw, dt, T in scen if run(b, st, dt, 'item', kw)[0] is None)
check('E3 거부되는 장면은 끝까지 모음(장 수 같음)', ok_fail_full)
gz_same = bin_same = 0
for st, kw, dt, T in scen[:150]:
    kwg = dict(near=T, near_r=0.10, allow_grip_zone=True)
    rb = run(b, st, dt, 'item', kwg); rn = run(t, st, dt, 'item', kwg)
    rb[3][0].pop('early', None); en = rn[3][0].pop('early', None)
    gz_same += (rb[0] == rn[0] and rb[1] == rn[1] and rb[2] == rn[2] and rb[3] == rn[3] and en is False)
    rb = run(b, st, dt, 'bin', kw); rn = run(t, st, dt, 'bin', kw)
    rb[3][0].pop('early', None); en = rn[3][0].pop('early', None)
    bin_same += (rb[0] == rn[0] and rb[1] == rn[1] and rb[2] == rn[2] and rb[3] == rn[3] and en is False)
check('E4 다시 재기(allow_grip_zone): 결과·이유·장 수·RUNLOG가 연결 전 판과 같음, early=False', gz_same == 150, f'{gz_same}/150')
check('E5 수거함(bin) 확인: 결과·이유·장 수·RUNLOG가 같음, early=False', bin_same == 150, f'{bin_same}/150')
# YOLO 켜짐: 보낸 장은 멈출 때까지 모은 장에서 처음·가운데·끝
yo = []
for st, kw, dt, T in scen:
    rn = run(t, st, dt, 'item', kw, yolo_ok=True)
    if rn[0] is not None:
        yo.append(len(rn[4]) == 1 and len(rn[4][0]) == min(3, len(rn[0])) and len(rn[0]) <= rn[2])
check('E6 YOLO 켜짐: 1번 묻고, 멈출 때까지 모은 장 안의 3장을 보냄', yo and all(yo), f'{sum(yo)}/{len(yo)}')
r = run(t, scen[0][0], 0.5, 'item', {}, yolo_ok=False)
check('E7 YOLO 뺌이면 None(조기 종료와 무관)', r[0] is None and r[1] == 'y')
st = [frame([(0.8, 0.1)])] * 3 + [frame([(0.8, 0.1)])] * 7
r = run(t, st, 0.6, 'item', {})
check('E8 처음부터 같은 자리면 3장에서 멈춤, RUNLOG early=True·frames 3', r[2] == 3 and r[3][0]['early'] is True and r[3][0]['frames'] == 3 and r[1] == '3/3장', (r[1], r[2]))
st = ['none', frame([(0.8, 0.1)]), 'none', frame([]), frame([(0.81, 0.1)]), frame([(0.8, 0.11)])] + [frame([(0.8, 0.1)])] * 8
r = run(t, st, 0.6, 'item', {})
check('E9 None 장·빈 장이 섞여도 같은 자리 3장째에서 멈춤', r[0] is not None and r[2] == 4, (r[1], r[2]))
print('ALL PASS' if not FAIL else f'FAIL {FAIL}')
sys.exit(1 if FAIL else 0)
