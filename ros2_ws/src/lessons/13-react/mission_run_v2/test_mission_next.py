"""MISSION-SKIP-EMPTY-01 + LLM-REST-01 시험(12-13 6회차: 말차 빈손 9 뒤 콜라·페트 안 함, "다른거부터치워"가 물품 0개).
N1 empty_skip: 9+끝 그리퍼 열림만 True
N2 run_mission: 말차 9(끝 그리퍼 열림) → skip, 콜라·페트 계속 실행
N3 끝 그리퍼 닫힘·못 읽음 → 지금처럼 정지, 콜라·페트 not_run
N4 rest_update·rest_order: 넣은 것 빠짐, 시도 실패는 failed(뒤로), 시작 전 거부(None)는 이번 물품 모두 not_run, 앞 목록 유지
N5 llm main 6회차 재생: 첫 미션 뒤 "초코에몽 맞고 다른거부터치워"(LLM 물품 0개) → 콜라·페트 먼저, 실패한 말차 뒤로 미션
N6 물품 0개 + 기억 없음/다른 말 → 미션 0, "아무것도 안 했어요"
N7 다른 거 다 넣으면 기억 비움 → "나머지"에도 미션 0"""
import contextlib, io, json, pathlib, sys, tempfile
HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import llm_mission as L  # noqa: E402
M = L.M
FAILS = []


def check(name, cond, info=''):
    print(('PASS ' if cond else 'FAIL ') + name, '' if cond else str(info)[:600])
    if not cond:
        FAILS.append(name)


OPEN = dict(pos=0.018, open=True, thr=0.016)
SHUT = dict(pos=-0.0046, open=False, thr=0.016)
check('N1 9+열림 True, 9+닫힘·None·4+열림 False', M.empty_skip(9, OPEN) and not M.empty_skip(9, SHUT) and not M.empty_skip(9, None)
      and not M.empty_skip(4, OPEN) and not M.empty_skip(9, dict(open='true')))

ITEMS = [('chocoemong190_matcha', 'standing'), ('coke250', 'lying'), ('pokeball_soda220_label', 'lying')]


def mission(rcs, grips):
    calls, n = [], [0]

    def run(cmd, *a, **k):
        calls.append(cmd); rc = rcs[len(calls) - 1]; return rc

    def rep():
        return f'pick_{len(calls)}.json'

    def grip():
        g = grips[len(calls) - 1]
        if isinstance(g, BaseException):
            raise g
        return json.dumps(dict(f=f'pick_{len(calls)}.json', g=g))
    s = M.run_mission(ITEMS, run, lambda r: None, max_items=3, yolo=True, report_reader=rep, grip_reader=grip)
    return calls, s


calls, s = mission([9, 0, 0], [OPEN, OPEN, OPEN])
r0 = s['results'][0]
check('N2 말차 9·열림 → skip(skip_empty), 콜라·페트 실행·넣음, 정지 없음',
      len(calls) == 3 and r0['status'] == 'skip' and r0.get('skip_empty') and s['placed'] == ['coke250', 'pokeball_soda220_label']
      and s['stopped'] is None and s['skipped'] == ['chocoemong190_matcha'], s)
calls, s = mission([9, 0, 0], [SHUT, OPEN, OPEN])
check('N3a 끝 그리퍼 닫힘 → 정지, 나머지 not_run', len(calls) == 1 and s['stopped'] and s['not_run'] == ['coke250', 'pokeball_soda220_label'], s)
calls, s = mission([9, 0, 0], [RuntimeError('ssh'), OPEN, OPEN])
check('N3b 끝 그리퍼 못 읽음 → 정지', len(calls) == 1 and s['stopped'], s)
calls, s = mission([4, 0, 0], [OPEN, OPEN, OPEN])
check('N3c 다른 정지 코드(4)는 열려 있어도 정지 그대로', len(calls) == 1 and s['stopped'], s)

# N4
summ = dict(results=[dict(item='chocoemong190_matcha', orientation='standing', rc=9, status='stop'),
                     dict(item='coke250', orientation='lying', status='not_run'),
                     dict(item='pokeball_soda220_label', orientation='lying', status='not_run')])
req = [f'{i}:{o}' for i, o in ITEMS]
rest = L.rest_update([], req, summ)
check('N4a 말차 failed·콜라·페트 not_run, 순서는 안 해 본 것 먼저',
      L.rest_order(rest) == ['coke250:lying', 'pokeball_soda220_label:lying', 'chocoemong190_matcha:standing'], rest)
r2 = L.rest_update(rest, ['coke250:lying'], None)
check('N4b 시작 전 거부(None) → 콜라 not_run 그대로, 페트·말차 유지', sorted(r2) == sorted(rest), r2)
r3 = L.rest_update(rest, ['coke250:lying', 'pokeball_soda220_label:lying'],
                   dict(results=[dict(item='coke250', orientation='lying', rc=0, status='done'),
                                 dict(item='pokeball_soda220_label', orientation='lying', rc=3, status='skip')]))
check('N4c 넣은 콜라 빠짐, 시도한 페트 failed, 말차 유지', r3 == [('chocoemong190_matcha:standing', 'failed'), ('pokeball_soda220_label:lying', 'failed')], r3)
check('N4d 이름', L.rest_names(rest) == '누운 콜라 캔, 누운 포켓볼 페트(라벨), 세운 초코에몽(말차) (앞에서 실패)', L.rest_names(rest))


class FakeRobot:
    start_launch = 'launch_A'

    def start_odom(self, ask):
        return (0.0, 0.0, 0.0), '가짜 출발 odom'

    def check(self):
        return True, 'Pi SHA 일치'

    def pose(self):
        return (0.0, 0.0, 0.0)

    def leg(self, kind, val, move_alt=None):
        return 'x', 0, {}


def talk(says, replies, rcs, summaries):
    seq, calls, rcs, summ = list(replies), [], list(rcs), list(summaries)

    def llm(msgs):
        return json.dumps(seq.pop(0), ensure_ascii=False)

    def fake_main(args):
        calls.append(args[args.index('--items') + 1]); return rcs.pop(0)
    inp = list(says)

    def read(prompt=''):
        print(prompt, end='')
        if not inp:
            raise EOFError
        return inp.pop(0)
    buf = io.StringIO(); td = tempfile.mkdtemp()
    with contextlib.redirect_stdout(buf):
        L.main([], llm=llm, run_mission_main=fake_main, read=read, robot=FakeRobot(), talk_dir=pathlib.Path(td) / 't',
               mission_rc=lambda t0: 9, mission_end=lambda t0: dict(end_gripper=OPEN), mission_summary=lambda t0: summ.pop(0) if summ else None)
    tl = [json.loads(l) for l in (pathlib.Path(td) / 't/talk.jsonl').read_text(encoding='utf-8').splitlines()]
    return calls, buf.getvalue(), tl


ALL = dict(reply='모두 수거하겠습니다.', action='mission', items=[dict(kind='pack', variant='matcha', orientation='standing'),
                                                                 dict(kind='can', variant=None, orientation='lying'),
                                                                 dict(kind='pet', variant='label', orientation='lying')], deg=None, m=None)
NONE_ITEMS = dict(reply='초코에몽(말차)은 확실하지 않으니, 다른 물품부터 치우겠습니다.', action='mission', items=[], deg=None, m=None)
SAY1 = '말차 초코에몽 세워져 있고, 콜라 누워 있고, 포켓볼 라벨 있는 페트 누워 있고 다 치워'
calls, out, tl = talk([SAY1, '초코에몽 맞고 다른거부터치워'], [ALL, NONE_ITEMS], [1, 0], [summ, None])
check('N5 6회차 재생: 두 번째 미션 = 콜라·페트 먼저, 실패한 말차 뒤',
      calls == ['chocoemong190_matcha:standing,coke250:lying,pokeball_soda220_label:lying',
                'coke250:lying,pokeball_soda220_label:lying,chocoemong190_matcha:standing'] and '앞에서 못 한 물품을 치울게요' in out
      and any(r.get('event') == 'rest_fill' for r in tl), (calls, out[-800:]))
calls, out, tl = talk(['다른거 치워'], [NONE_ITEMS], [], [])
check('N6a 기억 없음 + 물품 0개 → 미션 0, 사실대로 말함', calls == [] and '아무것도 안 했어요' in out, (calls, out[-400:]))
calls, out, tl = talk([SAY1, '그거 치워'], [ALL, NONE_ITEMS], [1], [summ])
check('N6b 기억 있어도 다른·나머지 말이 없으면 미션 0, 못 한 물품을 알려 줌',
      len(calls) == 1 and '아무것도 안 했어요' in out and '앞에서 못 한 물품' in out, (calls, out[-500:]))
done_all = dict(results=[dict(item=i, orientation=o, rc=0, status='done') for i, o in ITEMS])
calls, out, tl = talk([SAY1, '나머지 치워'], [ALL, NONE_ITEMS], [0], [done_all])
check('N7 다 넣으면 기억 비움 → "나머지"에도 미션 0', len(calls) == 1 and '아무것도 안 했어요' in out, (calls, out[-400:]))
print('결과:', 'ALL PASS' if not FAILS else f'{len(FAILS)} FAIL {FAILS}')
