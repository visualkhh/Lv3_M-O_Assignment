# -*- coding: utf-8 -*-
"""12-10 자동 집기 교사(auto_teach.py) 시험 — 가짜 search_spin으로(ROS·실물 없음).  python3 tests/test_auto_teach.py"""
import json
import os
import signal
import subprocess
import sys
import tempfile
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
AT = HERE.parent / 'pi' / 'auto_teach.py'
FAILS = []

FAKE = r'''
import json, os, signal, sys, time
from pathlib import Path
home = Path(os.environ['HOME']); rep = home / 'p3_demo_search' / 'reports'; rep.mkdir(parents=True, exist_ok=True)
scen = json.loads(Path(os.environ['FAKE_SCEN']).read_text())
cnt = home / 'n.txt'; k = int(cnt.read_text()) if cnt.exists() else 0; cnt.write_text(str(k + 1))
code = scen[k] if k < len(scen) else 99
with open(home / 'calls.jsonl', 'a') as f:
    f.write(json.dumps(dict(k=k, argv=sys.argv[1:], code=code, rosdir=os.environ.get('ROS_LOG_DIR'))) + '\n')
cons = rep / f'console_2026T{k:06d}.log'; cons.write_text('console')
(rep / f'pick_2026T{k:06d}.json').write_text(json.dumps(dict(exit_code=code, console_log=str(cons))))
av = sys.argv[1:]
if '--photo-dir' in av:
    pd = Path(av[av.index('--photo-dir') + 1]); pd.mkdir(parents=True, exist_ok=True); (pd / f'cokestart_{k}.jpg').write_bytes(os.urandom(2000))
if '--approach-frames' in av:
    fd = Path(av[av.index('--approach-frames') + 1]) / 'frames'; fd.mkdir(parents=True, exist_ok=True)
    for i in range(3):
        (fd / f'{i:06d}.jpg').write_bytes(os.urandom(5000)); (fd / f'{i:06d}_depth.png').write_bytes(os.urandom(8000))
    (fd.parent / 'frames.jsonl').write_text('{"i":0}\n'); (fd.parent / 'episode.json').write_text('{}')
if code == 'sleep':
    def h(s, f):
        (home / 'got_signal').write_text(signal.Signals(s).name); sys.exit(130)
    signal.signal(signal.SIGTERM, h); signal.signal(signal.SIGINT, h)
    (home / 'sleeping').write_text('1')
    time.sleep(20); sys.exit(0)
sys.exit(code)
'''


def check(name, ok, info=''):
    print(('PASS ' if ok else 'FAIL ') + name, '' if ok else info)
    if not ok:
        FAILS.append(name)


PULL = HERE.parent / 'pi' / 'auto_teach_pull.py'


def run(scen, args, stop_file=False, signal_after=None, stdin=subprocess.DEVNULL, puller=False, stop_after_s=None):
    d = Path(tempfile.mkdtemp(prefix='autoteach_'))
    if '--data-root' not in args:   # 시험은 /dev/shm을 안 씀. 옮기기 시험(puller=True)이 아니면 기다리지 않음
        args = args + ['--data-root', str(d / 'shm')] + ([] if puller else ['--no-transfer'])
    (d / 'p3_demo_search').mkdir()
    fake = d / 'p3_demo_search' / 'search_spin.py'
    fake.write_text(FAKE)
    (d / 'scen.json').write_text(json.dumps(scen))
    if stop_file:
        (d / 'p3_demo_search' / 'auto_teach').mkdir()
        (d / 'p3_demo_search' / 'auto_teach' / 'STOP').write_text('')
    env = dict(os.environ, HOME=str(d), FAKE_SCEN=str(d / 'scen.json'))
    env.pop('ROS_LOG_DIR', None)
    pp = None
    if puller:
        pp = subprocess.Popen([sys.executable, str(PULL), '--local', '--remote-root', str(d / 'shm'), '--dest', str(d / 'pc'), '--interval', '0.2',
                               '--max-s', '40'], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    p = subprocess.Popen([sys.executable, str(AT)] + args, env=env, stdin=stdin, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    if stop_after_s:
        time.sleep(stop_after_s)
        (d / 'p3_demo_search' / 'auto_teach').mkdir(parents=True, exist_ok=True)
        (d / 'p3_demo_search' / 'auto_teach' / 'STOP').write_text('')
    if signal_after:
        t0 = time.time()
        while not (d / 'sleeping').exists() and time.time() - t0 < 10:
            time.sleep(0.05)
        p.send_signal(signal_after)
    out, _ = p.communicate(timeout=60)
    pout = ''
    if pp is not None:
        pp.send_signal(signal.SIGINT)
        pout = pp.communicate(timeout=30)[0]
    calls = [json.loads(x) for x in (d / 'calls.jsonl').read_text().splitlines()] if (d / 'calls.jsonl').exists() else []
    sess = sorted((d / 'p3_demo_search' / 'auto_teach').glob('2*'))
    summ = json.loads((sess[-1] / 'summary.json').read_text()) if sess and (sess[-1] / 'summary.json').exists() else None
    eps = [json.loads(x) for x in (sess[-1] / 'episodes.jsonl').read_text().splitlines()] if sess else []
    return dict(rc=p.returncode, out=out, calls=calls, summ=summ, eps=eps, d=d, pout=pout, sess=sess[-1] if sess else None)


def kind(c):
    v = c['argv']
    if '--pick' in v and v[v.index('--orientation') + 1] == 'lying':
        return 'lpick'   # LYING-TEACH-01: 누운 캔 집기
    if '--pick' in v:
        return 'pick'
    if '--move' in v:
        return 'back'
    if '--turn' in v:
        return 'turn'
    if 'lying' in v:
        return 'lying'
    return '?'


# 1) 3회 모두 잡음
r = run([0, 0, 0, 0, 0, 0, 0], ['--episodes', '3', '--seed', '7'])
ks = [kind(c) for c in r['calls']]
check('3회 잡음: 집기·뒤로·회전 ×2 + 마지막 집기(마지막 뒤엔 되돌리기 없음)', ks == ['pick', 'back', 'turn', 'pick', 'back', 'turn', 'pick'], ks)
check('끝: 정한 회차 끝·잡음 3·종료 0', r['summ'] and r['summ']['end'] == '정한 회차 끝' and r['summ']['held'] == 3 and r['rc'] == 0, r['summ'])
pk = r['calls'][0]['argv']
check('집기 인자: --pick --item coke250 --orientation standing --rounds 1 --guard --guard-wait 120(사용자 12-10 2분)', pk[:10] == ['--pick', '--item', 'coke250', '--orientation', 'standing', '--rounds', '1', '--guard', '--guard-wait', '120'] and '--guard-map' in pk, pk)
check('모든 search_spin에 --guard-wait 120', all(c['argv'][c['argv'].index('--guard') + 1:c['argv'].index('--guard') + 3] == ['--guard-wait', '120'] for c in r['calls']))
check('모든 search_spin에 --guard', all('--guard' in c['argv'] for c in r['calls']))
backs = [float(c['argv'][c['argv'].index('--move') + 1]) for c in r['calls'] if kind(c) == 'back']
turns = [float(c['argv'][c['argv'].index('--turn') + 1]) for c in r['calls'] if kind(c) == 'turn']
check('뒤로: 음수 .25~.50', all(-0.50 <= b <= -0.25 for b in backs), backs)
check('회전: |θ| 30~180', all(30 <= abs(t) <= 180 for t in turns), turns)
check('ROS_LOG_DIR 없으면 /dev/shm/ros_log', all(c['rosdir'] == '/dev/shm/ros_log' for c in r['calls']))
check('회차 기록 3줄·pick_report 경로', len(r['eps']) == 3 and all(e.get('pick_report', '').endswith('.json') for e in r['eps']), r['eps'])
r2 = run([0, 0, 0, 0, 0, 0, 0], ['--episodes', '3', '--seed', '7'])
b2 = [float(c['argv'][c['argv'].index('--move') + 1]) for c in r2['calls'] if kind(c) == 'back']
check('같은 seed → 같은 무작위 값', b2 == backs, (b2, backs))

# 2) 잡기 실패 연속 2번 → 멈춤
r = run([9, 0, 0, 14], ['--episodes', '5', '--seed', '1'])
check('9 → 되돌리기 → 14 → 연속 2번 멈춤', [kind(c) for c in r['calls']] == ['pick', 'back', 'turn', 'pick'] and '연속 2번' in r['summ']['end'] and r['rc'] == 1,
      ([kind(c) for c in r['calls']], r['summ']))
# 3) 실패 뒤 잡으면 0으로
r = run([9, 0, 0, 0, 0, 0, 9, 0, 0, 0], ['--episodes', '4', '--seed', '1'])
check('9·0·9·0 → 멈추지 않고 4회 끝(실패 2·잡음 2)', r['summ']['end'] == '정한 회차 끝' and r['summ']['held'] == 2 and r['summ']['failed'] == 2, r['summ'])
# 4) 4(정지) → 바로 멈춤
r = run([4], ['--episodes', '5'])
check('집기 종료 4 → 바로 멈춤(1번 부름)', len(r['calls']) == 1 and '종료 코드 4' in r['summ']['end'], r['summ'])
r = run([130], ['--episodes', '5'])
check('집기 종료 130(Ctrl+C) → 바로 멈춤', len(r['calls']) == 1 and r['summ']['end'].startswith('search_spin 종료 코드 130'), r['summ'])
# 5) 뒤로 막힘 → 멈춤
r = run([0, 5], ['--episodes', '3'])
check('뒤로 5(막힘) → 멈춤, 회전 안 함', [kind(c) for c in r['calls']] == ['pick', 'back'] and '뒤로 가기' in r['summ']['end'], r['summ'])
# 6) 회전 막힘 → 반대 방향
r = run([0, 0, 5, 0, 0], ['--episodes', '2', '--seed', '3'])
tt = [float(c['argv'][c['argv'].index('--turn') + 1]) for c in r['calls'] if kind(c) == 'turn']
check('회전 5 → 반대 방향 1번 → 계속', len(tt) == 2 and tt[0] == -tt[1] and r['summ']['end'] == '정한 회차 끝', (tt, r['summ']))
r = run([0, 0, 5, 5, 0], ['--episodes', '2', '--seed', '3'])
check('회전 양쪽 막힘 → 회전 없이 다음 회차', [kind(c) for c in r['calls']] == ['pick', 'back', 'turn', 'turn', 'pick'] and r['summ']['end'] == '정한 회차 끝',
      [kind(c) for c in r['calls']])
r = run([0, 0, 4], ['--episodes', '2'])
check('회전 종료 4 → 멈춤', '회전 종료 코드 4' in r['summ']['end'], r['summ'])
# 7) 못 찾음 → 누운 캔 찾기(옛 동작 = --lying ask)
r = run([3, 0], ['--episodes', '3', '--lying', 'ask'])
lc = r['calls'][1]['argv'] if len(r['calls']) > 1 else []
check('3 → 누운 캔 찾기(--pick 없음, lying, --rounds 1, --guard)', kind(r['calls'][1]) == 'lying' and '--pick' not in lc and lc[lc.index('--orientation') + 1] == 'lying'
      and '--rounds' in lc and '--guard' in lc, lc)
check('누운 캔 찾음 + 터미널 아님 → 멈춤', '누운 캔' in r['summ']['end'] and len(r['calls']) == 2 and r['eps'][-1]['outcome'] == 'lying', r['summ'])
r = run([3, 3, 3, 3], ['--episodes', '5', '--lying', 'ask'])
check('세운 캔·누운 캔 둘 다 못 찾음 ×2 → 연속 실패 멈춤, 되돌리기 없음',
      [kind(c) for c in r['calls']] == ['pick', 'lying', 'pick', 'lying'] and '연속 2번' in r['summ']['end'], [kind(c) for c in r['calls']])
r = run([3, 4], ['--episodes', '5', '--lying', 'ask'])
check('누운 캔 찾기 종료 4 → 멈춤', '누운 캔 찾기 종료 코드 4' in r['summ']['end'], r['summ'])
r = run([3, 0], ['--episodes', '2', '--no-lying-check'])
check('--no-lying-check: 3 → 실패로만 셈', [kind(c) for c in r['calls']] == ['pick', 'pick'], [kind(c) for c in r['calls']])
# 8) STOP 파일·디스크
r = run([0], ['--episodes', '3'], stop_file=True)
check('STOP 파일 → 아무것도 안 부름', r['calls'] == [] and r['summ']['end'] == 'STOP 파일', r['summ'])
r = run([0], ['--episodes', '3', '--min-free-mb', '1e12'])
check('디스크 여유 부족 → 아무것도 안 부름', r['calls'] == [] and '디스크' in r['summ']['end'], r['summ'])
# 9) 신호: SIGTERM → search_spin에도 전달, 새 동작 없음
r = run(['sleep', 0, 0, 0], ['--episodes', '3'], signal_after=signal.SIGTERM)
got = (r['d'] / 'got_signal').read_text() if (r['d'] / 'got_signal').exists() else None
check('SIGTERM → 돌던 search_spin이 SIGTERM 받음·새 동작 없음·끝 SIGTERM', got == 'SIGTERM' and len(r['calls']) == 1 and r['summ']['end'].startswith('SIGTERM'),
      (got, r['summ'], len(r['calls'])))
# 10) 인자 확인
r = run([0], ['--episodes', '0'])
check('--episodes 0 → 거부(부르지 않음)', r['rc'] == 2 and r['calls'] == [])
r = run([0], ['--episodes', '2', '--back-min', '.6', '--back-max', '.3'])
check('back-min > back-max → 거부', r['rc'] == 2 and r['calls'] == [])
r = run([0], ['--episodes', '1', '--guard-wait', '0'])
check('--guard-wait 0 → 거부', r['rc'] == 2 and r['calls'] == [])
r = run([0], ['--episodes', '1', '--guard-wait', 'inf'])
check('--guard-wait inf → 거부(자동 교사는 유한, 사용자 2분)', r['rc'] == 2 and r['calls'] == [])
r = run([0], ['--episodes', '1', '--guard-wait', '30'])
av0 = r['calls'][0]['argv'] if r['calls'] else []
check('--guard-wait 30 → search_spin에 30', av0[av0.index('--guard-wait') + 1:av0.index('--guard-wait') + 2] == ['30'], r['calls'][:1])

# 11) 12-10 회차 자료: 회차마다 PC로 옮기고 Pi(data-root)에서 지움, 옮기는 동안 기다림
import hashlib
r = run([0, 0, 0, 0, 0, 0, 0], ['--episodes', '3', '--seed', '7'], puller=True)
shm = r['d'] / 'shm'
left = [p for p in shm.rglob('*') if p.is_file()] if shm.exists() else []
pcs = sorted((r['d'] / 'pc').glob('*/ep_*'))
check('옮기기: 3회차 모두 pulled·Pi data-root에 파일 0·PC에 ep 3개', [e.get('transfer') for e in r['eps']] == ['pulled'] * 3 and left == [] and len(pcs) == 3
      and r['summ']['episodes_pulled'] == 3, (r['eps'], left, r['out'][-800:], r['pout'][-500:]))
ok_sha = True
for ep_ in pcs:
    man = json.loads((ep_ / 'manifest.json').read_text())
    for f in man['files']:
        ok_sha &= hashlib.sha256((ep_ / f['path']).read_bytes()).hexdigest() == f['sha256']
    ok_sha &= (ep_ / 'PULLED.json').exists() and (ep_ / 'approach' / 'frames.jsonl').exists() and any((ep_ / 'photos').glob('*.jpg'))
check('옮기기: PC 사본 sha256 = manifest, PULLED.json·접근 장면·사진 있음', ok_sha)
rp = r['d'] / 'p3_demo_search' / 'reports'
check('옮기기: 회차 실행 기록·화면 글은 회차 폴더 reports/로 옮겨짐(Pi reports/ 비움)', not list(rp.glob('pick_*.json')) and not list(rp.glob('console_*.log'))
      and all(any((e / 'reports').glob('pick_*.json')) and any((e / 'reports').glob('console_*.log')) for e in pcs))
order_ok = all('PC로 옮김 확인' in seg for seg in r['out'].split('=====')[2::2][:2]) if r['out'].count('=====') >= 4 else False
check('옮기기: 다음 회차 시작 전에 앞 회차 옮김 확인(사이클 안)', order_ok, r['out'][-1500:])
calls_ = r['calls']
pick_av = [c['argv'] for c in calls_ if '--pick' in c['argv']]
check('접근 장면: 집기 실행에 --approach-frames <회차>/approach --approach-hz 2', all('--approach-frames' in v and v[v.index('--approach-hz') + 1] == '2'
                                                                                   and v[v.index('--approach-frames') + 1].endswith('/approach') for v in pick_av), pick_av[:1])
check('사진: 모든 실행에 --photo-dir <회차>/photos', all('--photo-dir' in c['argv'] and c['argv'][c['argv'].index('--photo-dir') + 1].endswith('/photos') for c in calls_))
# 12) 옮기는 PC 도구가 없으면 끝없이 기다림 → STOP 파일로 그만, 자료·READY는 남음 → 나중에 도구가 가져가 지움
r = run([0, 0, 0, 0, 0, 0, 0], ['--episodes', '3', '--seed', '7', '--data-root', str(Path(tempfile.mkdtemp()) / 'shm')], stop_after_s=3)
dr = Path(r['eps'][0]['ep_dir']) if r['eps'] else None
check('옮기기 기다림 중 STOP → 그만, 1회차만, transfer=stopped, READY 남음', len(r['eps']) == 1 and r['eps'][0]['transfer'] == 'stopped'
      and dr is not None and (dr / 'READY').exists() and '아직 기다림' not in r['out'][:0] and r['summ']['episodes_left_on_pi'] == 1, (r['eps'], r['out'][-600:]))
pc2 = Path(tempfile.mkdtemp())
po = subprocess.run([sys.executable, str(PULL), '--local', '--remote-root', str(dr.parent.parent), '--dest', str(pc2), '--once'], capture_output=True, text=True)
check('나중에 auto_teach_pull --once로 가져가 지움', not dr.exists() and (pc2 / dr.parent.name / dr.name / 'PULLED.json').exists(), po.stdout + po.stderr)
# 13) PC 사본이 다르면 Pi에서 안 지움
d3 = Path(tempfile.mkdtemp()); ep3 = d3 / 'shm' / 'S1' / 'ep_001'; (ep3 / 'photos').mkdir(parents=True)
(ep3 / 'photos' / 'a.jpg').write_bytes(b'abc')
sys.path.insert(0, str(AT.parent)); import auto_teach as ATm   # noqa: E402
nf, nb, msha = ATm.write_manifest(ep3)
(ep3 / 'photos' / 'a.jpg').write_bytes(b'abd')   # manifest 뒤 바뀜
po = subprocess.run([sys.executable, str(PULL), '--local', '--remote-root', str(d3 / 'shm'), '--dest', str(d3 / 'pc'), '--once'], capture_output=True, text=True)
check('사본 sha 다름 → Pi에서 안 지움(READY·파일 남음)', (ep3 / 'READY').exists() and (ep3 / 'photos' / 'a.jpg').exists() and '확인 실패' in po.stdout, po.stdout)
(ep3 / 'photos' / 'a.jpg').write_bytes(b'abc'); (ep3 / 'extra.txt').write_text('not listed')
po = subprocess.run([sys.executable, str(PULL), '--local', '--remote-root', str(d3 / 'shm'), '--dest', str(d3 / 'pc'), '--once'], capture_output=True, text=True)
check('목록 밖 파일은 안 지움(목록 파일·READY만 지움)', not (ep3 / 'READY').exists() and not (ep3 / 'photos').exists() and (ep3 / 'extra.txt').exists(), po.stdout)
# 14) 지형: 1..N 배우기(--guard-learn-near), 그 뒤 고정(--guard-freeze), 같은 --guard-map
r = run([0, 0, 0, 0, 0, 0, 0, 0, 0, 0], ['--episodes', '3', '--seed', '7', '--guard-learn-episodes', '2'])
mode = [('learn' if '--guard-learn-near' in c['argv'] else 'freeze' if '--guard-freeze' in c['argv'] else '?') for c in r['calls']]
gmaps = {c['argv'][c['argv'].index('--guard-map') + 1] for c in r['calls']}
check('지형: 1·2회차 실행은 배우기, 3회차는 고정, 지형 칸 파일 하나(세션 폴더)', mode[:6] == ['learn'] * 6 and set(mode[6:]) == {'freeze'} and len(gmaps) == 1
      and list(gmaps)[0].endswith('guard_map.json'), (mode, gmaps))
r = run([0, 0, 0], ['--episodes', '1'])
check('지형: 기본 배우기 회차 5(1회차는 배우기)', r['calls'] and '--guard-learn-near' in r['calls'][0]['argv'])
# 15) RAM 여유 부족 → 시작 전 멈춤
r = run([0], ['--episodes', '2', '--min-data-free-mb', '1e12'])
check('회차 자료 폴더 여유 부족 → 부르지 않고 멈춤', r['calls'] == [] and '여유' in r['summ']['end'], r['summ'])
r = run([0], ['--episodes', '1', '--frames-hz', '6'])
check('--frames-hz 6 → 거부', r['rc'] == 2 and r['calls'] == [])
r = run([0, 0, 0], ['--episodes', '1', '--frames-hz', '0'])
check('--frames-hz 0 → 접근 장면 인자 없음', r['calls'] and '--approach-frames' not in r['calls'][0]['argv'])

# 16) LYING-TEACH-01(12-11 사용자 "세움 누움 둘다 가능하도록 한번에"): 기본 --lying pick
r = run([3, 0, 0, 0, 0], ['--episodes', '2', '--seed', '7'])
ks = [kind(c) for c in r['calls']]
check('L1 세운 캔 3 → 누운 캔 집기 0 → 뒤로·회전 → 다음 회차는 누운 캔부터', ks == ['pick', 'lpick', 'back', 'turn', 'lpick'], ks)
check('L2 잡음 2(누운 캔 2)·회차 결과 held_lying·tried·orientation', r['summ'] and r['summ']['held'] == 2 and r['summ']['held_lying'] == 2
      and r['summ']['lying'] == 'pick' and [e['outcome'] for e in r['eps']] == ['held_lying', 'held_lying']
      and r['eps'][0]['tried'] == [['standing', 3], ['lying', 0]] and r['eps'][1]['tried'] == [['lying', 0]]
      and r['eps'][0]['orientation'] == 'lying', (r['summ'], r['eps']))
lv = r['calls'][1]['argv']
check('L3 누운 캔 집기 인자: --pick --item coke250 --orientation lying --shape measured --rounds 1 --guard(+ --guard-wait 120)',
      lv[:9] == ['--pick', '--item', 'coke250', '--orientation', 'lying', '--shape', 'measured', '--rounds', '1']
      and lv[lv.index('--guard') + 1:lv.index('--guard') + 3] == ['--guard-wait', '120'], lv)
check('L4 접근 장면: 누운 캔은 <회차>/approach_lying, 세운 캔은 <회차>/approach(VLA prereg 읽기는 approach/만)',
      lv[lv.index('--approach-frames') + 1].endswith('/approach_lying')
      and r['calls'][0]['argv'][r['calls'][0]['argv'].index('--approach-frames') + 1].endswith('/approach')
      and Path(r['eps'][0]['ep_dir'], 'approach_lying', 'frames.jsonl').exists(), lv)
check('L5 세운 캔 인자는 그대로(--shape 없음)', '--shape' not in r['calls'][0]['argv'])
r = run([3, 14, 0, 0, 14], ['--episodes', '4', '--seed', '7'])
check('L6 누운 캔 14(팔 없이 건너뜀)는 실패로 셈 → 다음 회차도 누운 캔부터 → 14 → 연속 2번 멈춤',
      [kind(c) for c in r['calls']] == ['pick', 'lpick', 'back', 'turn', 'lpick'] and '연속 2번' in r['summ']['end']
      and [e['outcome'] for e in r['eps']] == ['skip_lying', 'skip_lying'] and r['rc'] == 1, ([kind(c) for c in r['calls']], r['summ'], r['eps']))
r = run([3, 9, 0, 0, 0], ['--episodes', '2', '--seed', '7'])
check('L7 누운 캔 9(빈손) → empty_lying 실패 1·되돌리기 → 다음 회차 누운 캔 0',
      [e['outcome'] for e in r['eps']] == ['empty_lying', 'held_lying'] and r['summ']['failed'] == 1 and r['summ']['held'] == 1, (r['summ'], r['eps']))
r = run([3, 3, 3, 3], ['--episodes', '5'])
check('L8 세운 캔·누운 캔 둘 다 못 찾음 ×2 → not_found 연속 2번 멈춤, 되돌리기 없음, 다음 회차도 세운 캔부터',
      [kind(c) for c in r['calls']] == ['pick', 'lpick', 'pick', 'lpick'] and '연속 2번' in r['summ']['end']
      and [e['outcome'] for e in r['eps']] == ['not_found', 'not_found'] and r['eps'][0]['orientation'] is None, ([kind(c) for c in r['calls']], r['summ']))
r = run([3, 4], ['--episodes', '5'])
check('L9 누운 캔 집기 종료 4 → 바로 멈춤(끝 사유에 누운 캔)', len(r['calls']) == 2 and r['summ']['end'].startswith('search_spin 종료 코드 4')
      and '누운 캔' in r['summ']['end'] and r['eps'][0]['outcome'] == 'stop', r['summ'])
r = run([3, 0, 0, 0, 3, 0], ['--episodes', '2', '--seed', '7'])
check('L10 누운 캔부터 했는데 3 → 세운 캔 0(세워 둔 경우) → 다음은 세운 캔부터',
      [kind(c) for c in r['calls']] == ['pick', 'lpick', 'back', 'turn', 'lpick', 'pick'] and r['eps'][1]['tried'] == [['lying', 3], ['standing', 0]]
      and r['eps'][1]['outcome'] == 'held' and r['summ']['held_lying'] == 1, ([kind(c) for c in r['calls']], r['eps']))
r = run([0, 0, 0, 0], ['--episodes', '2', '--seed', '7'])
check('L11 세운 캔 0이면 누운 캔 집기 안 부름(옛 흐름과 같음)', [kind(c) for c in r['calls']] == ['pick', 'back', 'turn', 'pick'], [kind(c) for c in r['calls']])
r = run([3, 0], ['--episodes', '2', '--lying', 'off'])
check('L12 --lying off: 3 → 실패로만 셈(누운 캔 안 봄)', [kind(c) for c in r['calls']] == ['pick', 'pick'], [kind(c) for c in r['calls']])
r = run([0], ['--episodes', '1', '--lying', 'grab'])
check('L13 --lying 이상한 값 → 거부', r['rc'] == 2 and r['calls'] == [])

print('결과: ' + ('ALL PASS' if not FAILS else f'FAIL {FAILS}'))
sys.exit(1 if FAILS else 0)
