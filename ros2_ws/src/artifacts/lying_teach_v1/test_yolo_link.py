#!/usr/bin/env python3
"""YOLO-LINK-01 시험 4(python3): search_spin --yolo 연결. 소스 검사 + confirm·yolo_confirm을 떼어 가짜 요청기로 실행.
- 꺼짐이면 confirm 결과가 연결 전 판(SS_BASE)과 같다. 켜짐이면 찾기 확인만 바뀌고, 다시 재기(allow_grip_zone)·수거함은 안 바뀐다.
- YOLO를 기다리는 동안 바퀴·팔 명령 0(confirm은 멈춘 채 부름).
사용: python3 tests/test_yolo_link.py  (SS_PATH=검사할 search_spin, SS_BASE=연결 전 search_spin 사본)"""
import os, sys, json, math, time, textwrap, tempfile, shutil, random
from types import SimpleNamespace as NS
from pathlib import Path
HERE = Path(__file__).resolve().parents[1]
P = Path(os.environ.get('SS_PATH', HERE / 'pi' / 'search_spin.py'))
B = Path(os.environ.get('SS_BASE', os.path.expanduser('~/waffle-mpx-lyrical/artifacts/search_spin_pre_yolo.py')))
t = P.read_text(encoding='utf-8')
sys.path.insert(0, str(HERE / 'pi'))
import yolo_check as YC  # noqa: E402
FAIL = []


def check(n, ok, info=''):
    print(('PASS ' if ok else 'FAIL ') + n + (f'  {info}' if info else ''))
    if not ok:
        FAIL.append(n)


def fn(src, name, nxt):
    s = src[src.index(f'    def {name}('):src.index(f'    def {nxt}(')]
    return textwrap.dedent(s)


ycf = fn(t, 'yolo_confirm', 'confirm')
cf = fn(t, 'confirm', 'find_bin_with_look')
main = t[t.index('def main():'):]
check('S1 --yolo 기본 꺼짐(store_true), 요청기는 --yolo일 때만', "ap.add_argument('--yolo', action='store_true'" in t and 'YOLO, LAST_C, GATHER_C = [None], [None], [[]]' in t
      and t.count('YOLO[0] = YC.YoloClient(') == 1)
check('S2 confirm 안 YOLO는 물품 찾기 확인만(allow_grip_zone·수거함 제외)', "if YOLO[0] is not None and kind == 'item' and not allow_grip_zone:" in cf)
check('S3 yolo_confirm에 바퀴·팔·그리퍼 명령 없음', not any(w in ycf for w in ('send(', 'stop(', 'arm_to(', 'grip(', 'pub.publish', 'rotate(')))
i_ping = main.index('ok_p, why_p = YOLO[0].ping(')
check('S4 시작 확인은 카메라 확인 뒤·바퀴/팔/LO 시작 전, 실패면 done(2)', main.index("print('카메라 화면을 다룰 수 없음") < i_ping < main.index('ARM0[0] = arm()\n        if not a.no_lo')
      and "run_node.sh 켜기 → 시작 안 함(바퀴·팔 0)'); return done(2)" in main)
check('S5 --item이 YOLO 클래스 밖이면 시작 거부', "if a.item not in YC.CLASSES:" in main)
check('S6 회전·이동·home·bin_probe에는 시작 확인 안 함', 'if a.yolo and a.bin_probe is None and not a.home and a.turn is None and a.move is None:' in main)
check('S7 one_frame이 쓴 컬러를 남기고 gather가 장마다 같이 모음', 'LAST_C[0] = c' in t and 'GATHER_C[0].append(LAST_C[0])' in t and "GATHER_C[0] = []" in t)
check('S8 ITEM-COLOR bgr8 두 번 뒤집기 없앰', "if col is not None and c.encoding == 'bgr8':" not in t)
check('S9 다시 재기 confirm(2345 근처)은 allow_grip_zone=True 그대로', "confirm('item', near=t, near_r=0.10, allow_grip_zone=True)" in t)
at = (HERE / 'pi' / 'auto_teach.py').read_text(encoding='utf-8')
check('S10 auto_teach --yolo는 집기·누운 캔 찾기에만 넘김(뒤로·회전 아님), 기본 꺼짐', "ap.add_argument('--yolo', action='store_true'" in at
      and "yolo_args = ['--yolo'] if a.yolo else []" in at and at.count('+ yolo_args') == (3 if 'lpick_args' in at else 2) and "['--move', f'{-back:.3f}'] + common," in at   # LYING-TEACH-01: 누운 캔 집기에도 yolo_args
      and "['--turn', f'{deg:.1f}'] + common," in at and "'--yolo'" not in at.split("common = [")[1].split("]")[0])


class FakeCli:
    def __init__(self, ok=True):
        self.ok, self.calls = ok, []

    def check(self, frames, item):
        self.calls.append((frames, item))
        return dict(ok=self.ok, verdict='match' if self.ok else 'none', why='YOLO 3장 중 맞음 3' if self.ok else 'YOLO로 확인 안 됨(맞음 0/3장)',
                    per_frame=[], wait_ms=12, sent=[], _jpeg=[b'\xff\xd8jpeg'] * len(frames))


def make_ns(frames, colors, cli, photo_d, use_yolo):
    sends = []
    ns = dict(math=math, json=json, os=os, time=time, OAR=NS(R_MIN=0.35), RUNLOG=[], YC=YC, RUN_ID=['T'], ITEM_SHORT={'coke250': 'coke'},
              a=NS(confirm_need=3, item='coke250', no_photo=False), mono=time.monotonic, photo_dir=lambda: photo_d,
              YOLO=[cli if use_yolo else None], GATHER_C=[colors], send=lambda *x: sends.append(x), stop=lambda: sends.append('stop'))
    ns['gather'] = lambda kind, n=10, timeout=8.0, done=None: frames   # CONFIRM-EARLY-01: done은 무시(다 준 장으로 판정 = 옛 판과 같음)
    return ns, sends


def frame(xys, roi=(10, 20, 30, 40)):
    return dict(candidates=[dict(xy=list(xy), dist=0.5 + 0.01 * k, roi=list(roi)) for k, xy in enumerate(xys)], rejected=[], cam_xy=(0, 0))


base_src = B.read_text(encoding='utf-8') if B.exists() else None
check('B0 연결 전 판 사본 있음(SS_BASE)', base_src is not None, str(B))
rng = random.Random(0)
scen = []
for k in range(40):   # 무작위 장면: 같은 자리 후보 n장 + 잡음 후보
    n = rng.randint(0, 10)
    fr = []
    for i in range(10):
        xs = [(0.5 + rng.uniform(-0.01, 0.01), 0.1)] if i < n else []
        if rng.random() < 0.3:
            xs.append((rng.uniform(-1, 1), rng.uniform(-1, 1)))
        fr.append(frame(xs, roi=(i, i + 1, 20, 30)))
    scen.append(fr)
same = 0
if base_src:
    bcf = fn(base_src, 'confirm', 'find_bin_with_look')
    for fr in scen:
        for kw in (dict(), dict(near=(0.5, 0.1)), dict(near=(0.5, 0.1), allow_grip_zone=True)):
            outs = []
            for src, use in ((bcf, False), (cf, False)):
                ns, _ = make_ns(fr, [None] * len(fr), FakeCli(), '/nonexistent', use)
                exec(src, ns)
                r = ns['confirm']('item', **kw)
                rl = [{k: v for k, v in row.items() if k != 'early'} for row in ns['RUNLOG']]   # CONFIRM-EARLY-01: early 칸은 비교에서 뺌
                outs.append((json.dumps(r[0], sort_keys=True, default=str), r[1], json.dumps(rl, sort_keys=True, default=str)))
            same += outs[0] == outs[1]
check('F1 --yolo 꺼짐이면 confirm 결과·이유·RUNLOG가 연결 전 판과 같음(무작위 40장면×3)', same == 120, same)

tmp = tempfile.mkdtemp()
try:
    fr = [frame([(0.5, 0.1)], roi=(i, 0, 20, 30)) if i % 2 == 0 else frame([]) for i in range(10)]   # 0,2,4,6,8에 후보(5장)
    colors = [f'C{i}' for i in range(10)]
    cli = FakeCli(True)
    ns, sends = make_ns(fr, colors, cli, tmp, True)
    exec(ycf, ns); exec(cf, ns)
    res, why, _ = ns['confirm']('item')
    sel = cli.calls[0][0] if cli.calls else []
    check('F2 켜짐·통과 → res 그대로, 이유에 YOLO', res is not None and 'YOLO 3장 중 맞음' in why and len(res) == 5, why)
    check('F3 보낸 장 = 후보 본 장의 처음·가운데·끝, 컬러·ROI가 같은 장', [c for c, _ in sel] == ['C0', 'C4', 'C8'] and [r[0] for _, r in sel] == [0, 4, 8], sel)
    check('F4 YOLO 기다리는 동안 바퀴·팔 명령 0', sends == [], sends)
    y = [r for r in ns['RUNLOG'] if 'yolo' in r]
    check('F5 RUNLOG yolo 기록(장 번호·후보 자리, JPEG 바이트는 기록에서 뺌)', len(y) == 1 and y[0]['yolo']['frames'] == [0, 4, 8] and '_jpeg' not in y[0]['yolo'], y)
    fs = sorted(os.listdir(tmp))
    check('F6 사진 로그: 보낸 JPEG 3장 + meta', len([f for f in fs if f.endswith('.jpg')]) == 3 and len([f for f in fs if f.endswith('.json')]) == 1, fs)
    cli2 = FakeCli(False)
    ns, sends = make_ns(fr, colors, cli2, tmp, True)
    exec(ycf, ns); exec(cf, ns)
    res, why, _ = ns['confirm']('item')
    check('F7 켜짐·뺌 → None과 YOLO 이유(그 자리 건너뜀은 호출한 쪽 그대로)', res is None and 'YOLO로 확인 안 됨' in why, why)
    cli3 = FakeCli(False)
    ns, _ = make_ns(fr, colors, cli3, tmp, True)
    exec(ycf, ns); exec(cf, ns)
    r1 = ns['confirm']('item', near=(0.5, 0.1), allow_grip_zone=True)
    r2 = ns['confirm']('bin')
    check('F8 다시 재기(allow_grip_zone)·수거함은 YOLO 안 부름', cli3.calls == [] and r1[0] is not None and r2[0] is not None)
    fr_few = [frame([(0.5, 0.1)]) if i < 2 else frame([]) for i in range(10)]
    cli4 = FakeCli(True)
    ns, _ = make_ns(fr_few, colors, cli4, tmp, True)
    exec(ycf, ns); exec(cf, ns)
    r = ns['confirm']('item')
    check('F9 같은 자리 장 수가 모자라면 YOLO 묻기 전에 None(지금과 같음)', r[0] is None and cli4.calls == [], r[1])
finally:
    shutil.rmtree(tmp)
print('ALL PASS' if not FAIL else f'실패 {len(FAIL)}: {FAIL}')
sys.exit(1 if FAIL else 0)
