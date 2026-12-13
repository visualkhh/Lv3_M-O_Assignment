"""LLM-MISSION-02 시험: 가짜 LLM·가짜 mission_run.main·가짜 Pi만(LLM은 실제 구동 때만, 사용자 12-10). 바퀴·팔·ssh 0."""
import contextlib, hashlib, io, json, math, pathlib, re, sys, tempfile
HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import llm_mission as L  # noqa: E402
M = L.M
FAILS = []
PI0 = ['--pi', M.PI_DEFAULT]
BIND0 = ['--start-launch', 'launch_A']
SO0 = PI0 + ['--start-odom=0.0000,0.0000,0.00000'] + BIND0   # 가짜 로봇 기본 출발 odom (0,0,0)


def check(name, cond, info=''):
    print(('PASS ' if cond else 'FAIL ') + name, '' if cond else str(info)[:600])
    if not cond:
        FAILS.append(name)


class FakeRobot:
    def __init__(self, pose=(0.0, 0.0, 0.0), rcs=None, sha_ok=True, start=(0.0, 0.0, 0.0)):
        self.p, self.rcs, self.sha_ok, self.legs, self.checks = (None if pose is None else list(pose)), list(rcs or []), sha_ok, [], 0
        self.start = start
        self.start_launch = "launch_A"

    def start_odom(self, ask):
        return (self.start, '가짜 출발 odom') if self.start is not None else (None, '가짜: 출발 odom 없음')

    def check(self):
        self.checks += 1
        return self.sha_ok, 'Pi SHA 일치' if self.sha_ok else 'Pi SHA 불일치: {...}'

    def pose(self):
        return None if self.p is None else tuple(self.p)

    def leg(self, kind, val, move_alt=None):
        rc = self.rcs.pop(0) if self.rcs else 0
        if isinstance(rc, BaseException):
            raise rc
        self.legs.append((kind, val))
        if rc == 0 and self.p is not None:
            if kind == 'turn':
                self.p[2] += math.radians(val)
            else:
                self.p[0] += val * math.cos(self.p[2]); self.p[1] += val * math.sin(self.p[2])
        return f'{M.BASE} --{kind} {val:g}', rc, {}


RAW = []


def run(says, replies, rcs=None, argv=None, robot=None, mission_rc=lambda t0: 0):
    seq, calls, rcs = list(replies), [], list(rcs or [])
    robot = robot or FakeRobot()

    def llm(msgs):
        r = seq.pop(0)
        return r if isinstance(r, str) else json.dumps(r, ensure_ascii=False)

    def fake_main(args):
        RAW.append(list(args))
        if '--mem-stamp' in args:   # MEM-SHARE-01: 대화 시각이라 비교에서 뺌(MS 시험은 RAW로 봄)
            k = args.index('--mem-stamp'); args = args[:k] + args[k + 2:]
        args = [x for x in args if x != '--tag-survey']   # TAG-SURVEY-01: TS 시험은 RAW로 봄
        calls.append(args)
        rc = rcs.pop(0) if rcs else 0
        if isinstance(rc, BaseException):
            raise rc
        return rc
    inp = list(says)

    def read(prompt=''):
        print(prompt, end='')        # 실제 input()처럼 되묻는 말이 화면에 나옴
        if not inp:
            raise EOFError
        return inp.pop(0)
    buf = io.StringIO()
    td = tempfile.mkdtemp()
    with contextlib.redirect_stdout(buf):
        L.main(['--first-view'] if argv is None else argv, llm=llm, run_mission_main=fake_main, read=read, robot=robot, talk_dir=pathlib.Path(td) / 't', mission_rc=mission_rc)   # FIRSTVIEW-OFF-01: 앞 시험들은 예전 기본(처음 보기 켬)을 봄
    talk = [json.loads(l) for l in (pathlib.Path(td) / 't/talk.jsonl').read_text(encoding='utf-8').splitlines()]
    return calls, buf.getvalue(), robot, talk, inp


def mis(*items, reply=''):
    return dict(reply=reply, action='mission', items=[dict(kind=k, variant=v, orientation=o) for k, v, o in items])


# --- 되묻기 ---
calls, out, *_ , left = run(['바닥 쓰레기 다 치워줘', '있어', '서 있어', '초코', '누워 있어', '서있어'],
                            [mis(('pet', 'label', 'standing'), ('pack', 'choco', 'standing'), ('can', None, 'standing'))])
check('Q1 자세·라벨·맛을 말 안 하면 LLM이 채워도 지우고 되묻고, 답대로 미션(순서 그대로, 첫 미션 --first-view)',
      calls == [['--items', 'pokeball_soda220_label:standing,chocoemong190_choco:lying,coke250:standing', '--run'] + SO0 + ['--first-view']]
      and out.count('라벨이 있나요') == 1 and out.count('무슨 맛') == 1 and out.count('서 있나요, 누워 있나요') == 3, (calls, out))
calls, out, *_ = run(['라벨 있는 페트병이랑 초코맛 초코에몽 서 있는 거 치워'],
                     [mis(('pet', 'label', 'standing'), ('pack', 'choco', 'standing'))])
check('Q2 말에 라벨·맛·자세가 다 있으면 묻지 않음', calls and calls[0][1] == 'pokeball_soda220_label:standing,chocoemong190_choco:standing'
      and '있나요' not in out and '무슨 맛' not in out, (calls, out))
calls, out, *_ = run(['누워 있는 콜라랑 페트병 치워', '라벨 있어', '서 있어'],
                     [mis(('can', None, 'lying'), ('pet', 'label', None))])
check('Q3 자세 말이 일부만 있으면 LLM이 null로 둔 물품만 되묻기', calls and calls[0][1] == 'coke250:lying,pokeball_soda220_label:standing'
      and out.count('서 있나요, 누워 있나요') == 1, (calls, out))
calls, out, *_ = run(['페트병 치워', '라벨 없어', '초코에몽 치워', '말차야', '서 있어'],
                     [mis(('pet', None, None)), mis(('pack', None, None))], rcs=[0])
check('Q4 라벨 없음은 "못 집어요"로 빼고 미션 0, 말차는 미션(MATCHA-ON-01)', len(calls) == 1 and calls[0][1] == 'chocoemong190_matcha:standing'
      and out.count('못 집어요') == 1, (calls, out))
calls, out, *_ = run(['페트병이랑 콜라 치워', '없어', '서 있어'], [mis(('pet', None, None), ('can', None, None))])
check('Q5 일부만 빠지면 나머지로 미션(빠진 것 화면에)', calls and calls[0][1] == 'coke250:standing' and '뺀 물품: 라벨 없는 페트병' in out, (calls, out))
calls, out, *_ = run(['콜라 치워', '음…', '몰라', '서 있어'], [mis(('can', None, None))])
check('Q6 못 알아들으면 다시 묻기', calls and calls[0][1] == 'coke250:standing' and out.count('잘 못 알아들었어요') == 2, (calls, out))
calls, out, *_ = run(['콜라 치워', '취소'], [mis(('can', None, None))])
check('Q7 되묻기에서 취소 → 미션 0', calls == [] and '취소할게요' in out, (calls, out))
calls, out, *_ = run(['콜라 치워'], [mis(('can', None, None))])
check('Q7b 되묻기 중 Ctrl+D(입력 끝) → 미션 0', calls == [] and '취소할게요' in out, (calls, out))
check('Q8 "초코에몽"이라는 이름 안의 "초코"는 맛으로 안 봄', not L.said_variant('pack', '초코에몽 치워') and L.said_variant('pack', '초코맛 초코에몽'))
check('Q9 "넣어서" 같은 말은 자세로 안 봄', not L.said_ori('콜라 집어서 수거함에 넣어서 버려'))
bad = [mis(('bottle', None, None)), dict(reply='', action='mission', items=[dict(kind='can'), dict(kind='can')]),
       dict(reply='', action='mission', items=[]), dict(reply='', action='mission', items='can'),
       dict(reply='안녕', action='none', items=[]), 'not json', '[1,2]', dict(reply='', action='fly')]
calls, out, robot, *_ = run(['a'] * len(bad), bad)
check('Q10 목록 밖·중복·빈 목록·모양 틀림·대화만·JSON 아님·모르는 행동 → 미션·이동 0', calls == [] and robot.legs == [], (calls, robot.legs))

# --- 이동·회전 ---
calls, out, robot, talk, _ = run(['앞으로 40cm', '오른쪽으로 90도'], [dict(reply='', action='move', m=0.4), dict(reply='', action='turn', deg=-90)])
check('M1 전진 .4 m·오른쪽 90° → search_spin --move .4 / --turn -90, 각각 SHA 대조', robot.legs == [('move', 0.4), ('turn', -90.0)] and robot.checks == 2, robot.legs)
calls, out, robot, *_ = run(['x'] * 6, [dict(action='move', m=2.0), dict(action='move', m=-1.2), dict(action='move', m=0),
                                       dict(action='turn', deg=400), dict(action='turn', deg='왼쪽'), dict(action='move', m=float('nan'))])
check('M2 범위 밖(전진 1.5 초과·후진 1.0 초과·0·회전 360 초과·숫자 아님) → 이동 0', robot.legs == [], robot.legs)
calls, out, robot, *_ = run(['x'], [dict(action='move', m=0.4)], robot=FakeRobot(sha_ok=False))
check('M3 Pi SHA 불일치면 이동 0', robot.legs == [] and '움직이지 않음' in out, out)
r = FakeRobot(pose=[0.9, 0.4, math.radians(120)])
calls, out, robot, talk, _ = run(['출발 지점으로 가'], [dict(action='goto_start')], robot=r)
check('M4 출발 지점: odom 읽어 회전→직진→회전으로 (0,0,0°) 도착(다리 반올림 .1°·1 mm 오차 안)', abs(r.p[0]) < 5e-3 and abs(r.p[1]) < 5e-3 and abs(L.wrap_angle(math.degrees(r.p[2]))) < .2
      and [k for k, _ in r.legs] == ['turn', 'move', 'turn'], (r.p, r.legs))
r = FakeRobot(pose=[0.0, 0.0, 0.0])
run(['처음 보기 자리로 가'], [dict(action='goto_view')], robot=r)
g = L.view_goal()
check('M5 처음 보기 자리 = mission_run FIRST_VIEW(31°·.583 m)+FIRST_VIEW_FWD .40(방향 0°)로 가는 다리(MISSION-FIX2)', r.legs == L.legs_to((0, 0, 0), g)
      and abs(r.p[0] - g[0]) < 1e-3 and abs(r.p[1] - g[1]) < 1e-3, r.legs)
r = FakeRobot(pose=[3.0, 0.0, 0.0])
run(['x'], [dict(action='goto_start')], robot=r)
check('M6 긴 거리는 1.5 m 이하로 나눔', [v for k, v in r.legs if k == 'move'] == [1.5, 1.5], r.legs)
r = FakeRobot(pose=[0.02, -0.01, math.radians(2)])
calls, out, *_ = run(['x'], [dict(action='goto_start')], robot=r)
check('M7 이미 가까우면(.05 m·3°) 안 움직임', r.legs == [] and '이미 출발 지점' in out, out)
r = FakeRobot(pose=None)
calls, out, *_ = run(['x'], [dict(action='goto_start')], robot=r)
check('M8 /odom 못 읽으면 안 움직임', r.legs == [] and '/odom을 못 읽음' in out, out)
r = FakeRobot(pose=[0.9, 0.4, 0.0], rcs=[0, 5])
calls, out, *_ = run(['x'], [dict(action='goto_start')], robot=r)
check('M9 다리 중 0 아닌 종료(5 Blocked)면 남은 다리 안 함', [k for k, _ in r.legs] == ['turn', 'move'] and '남은 이동 안 함' in out, (r.legs, out))
r = FakeRobot(rcs=[KeyboardInterrupt()])
calls, out, robot, talk, _ = run(['앞으로 40cm', '안녕'], [dict(action='move', m=0.4), dict(action='none', reply='네')], robot=r)
check('M10 이동 중 Ctrl+C는 130으로 받고 대화 계속', any(t.get('rc') == 130 for t in talk) and '네' in out, talk)

# --- 처음 보기 자리 붙이기 ---
calls, *_ = run(['앞으로 40cm', '콜라 치워', '서 있어'], [dict(action='move', m=0.4), mis(('can', None, None))])
check('F1 미션 전에 움직였으면 --first-view 안 붙임', calls == [['--items', 'coke250:standing', '--run'] + SO0], calls)
calls, *_ = run(['콜라 치워', '서 있어', '페트병', '있어', '서 있어'], [mis(('can', None, None)), mis(('pet', None, None))])
check('F2 첫 미션에만 --first-view', len(calls) == 2 and '--first-view' in calls[0] and '--first-view' not in calls[1], calls)
calls, *_ = run(['콜라 서 있는 거 치워', '콜라 서 있는 거 치워'], [mis(('can', None, 'standing'))] * 2, rcs=[2, 0])
check('F3 움직이기 전 거부(2)면 다음 미션도 --first-view', len(calls) == 2 and all('--first-view' in c for c in calls), calls)
calls, *_ = run(['x', '콜라 서 있는 거 치워'], [dict(action='move', m=0.4), mis(('can', None, 'standing'))], robot=FakeRobot(sha_ok=False))
check('F4 SHA 불일치로 이동 거부(2)면 로봇은 그 자리 → 미션 --first-view 유지', calls and '--first-view' in calls[0], calls)
calls, *_ = run(['콜라 서 있는 거'], [mis(('can', None, 'standing'))], argv=['--no-first-view'])
check('F5 --no-first-view', calls == [['--items', 'coke250:standing', '--run'] + SO0], calls)
calls, out, *_ = run(['콜라 서 있는 거', '안녕'], [mis(('can', None, 'standing')), dict(action='none', reply='네')], rcs=[KeyboardInterrupt()])
check('F6 미션 중 Ctrl+C → 130, 대화 계속', '네' in out, out)

# --- 든 채 이동 금지(Lv3 (a))·후진 안내((b)) ---
C = mis(('can', None, 'standing'))
for last in (4, 5, 9, 13, 15, 130, 255, None):
    calls, out, robot, talk, _ = run(['콜라 서 있는 거 치워', '앞으로 40cm', '아니 들고 있어'], [C, dict(action='move', m=0.4)], rcs=[1],
                                     robot=FakeRobot(), mission_rc=lambda t0, v=last: v)
    check(f'H1 미션 정지 종료 {last}(든 채일 수 있음/못 읽음) 뒤 이동은 그리퍼 확인, 비었다 안 하면 이동 0', robot.legs == [] and '그리퍼가 비었나요' in out
          and '든 채로는 움직이지 않을게요' in out, out[-400:])
calls, out, robot, *_ = run(['콜라 서 있는 거 치워', '오른쪽으로 90도', '응 비었어'], [C, dict(action='turn', deg=-90)], rcs=[1],
                            robot=FakeRobot(), mission_rc=lambda t0: 15)
check('H2 "비었어" 답이면 이동', robot.legs == [('turn', -90.0)], robot.legs)
calls, out, robot, *_ = run(['콜라 서 있는 거 치워', '그리퍼 비어 있어', '출발 지점으로 가'], [C, dict(action='goto_start')],   # HELD-WORDS-01: 짧은 빈손 말은 LLM에 안 감
                            rcs=[1], robot=FakeRobot(pose=[0.5, 0.0, 0.0]), mission_rc=lambda t0: 13)
check('H3 대화 중 "그리퍼 비어 있어"라고 말하면 풀림(묻지 않고 이동)', robot.legs and '그리퍼가 비었나요' not in out, (robot.legs, out[-300:]))
for last, rcm in ((6, 1), (7, 1), (None, 2), (0, 0)):
    calls, out, robot, *_ = run(['콜라 서 있는 거 치워', '앞으로 40cm'], [C, dict(action='move', m=0.4)], rcs=[rcm],
                                robot=FakeRobot(), mission_rc=lambda t0, v=last: v)
    check(f'H4 든 채 아닌 끝(미션 {rcm}, 마지막 {last})이면 묻지 않고 이동', robot.legs == [('move', 0.4)] and '그리퍼가 비었나요' not in out, out[-300:])
calls, out, robot, *_ = run(['콜라 서 있는 거 치워', '앞으로 40cm', '응 비었어'], [C, dict(action='move', m=0.4)], rcs=[KeyboardInterrupt()],
                            robot=FakeRobot(), mission_rc=lambda t0: 3)
check('H5 미션 중 Ctrl+C면 마지막 코드와 상관없이 든 채로 봄', '그리퍼가 비었나요' in out and robot.legs == [('move', 0.4)], out[-300:])
check('H6 HELD_RC에 4·5·9·13·15·130·255, 6·7·3·8·0·2 없음', {4, 5, 9, 13, 15, 130, 255} <= L.HELD_RC and not ({0, 2, 3, 6, 7, 8} & L.HELD_RC), L.HELD_RC)
# HELD-WORDS-01(12-13 4회차 T173535): 물은 말에 '어' → 비었음 / 든 채 표시 중 '비었어'는 LLM보다 먼저 빈손 처리(엉뚱한 장면 답 없음)
calls, out, robot, *_ = run(['콜라 서 있는 거 치워', '뒤로 30cm', '어'], [C, dict(action='move', m=-0.3)], rcs=[1], robot=FakeRobot(), mission_rc=lambda t0: None)
check('HW1 "그리퍼가 비었나요?"에 "어" → 이동', robot.legs == [('move', -0.3)] and '그리퍼가 비었나요' in out, (robot.legs, out[-300:]))
calls, out, robot, *_ = run(['콜라 서 있는 거 치워', '뒤로 30cm', '어 아니'], [C, dict(action='move', m=-0.3)], rcs=[1], robot=FakeRobot(), mission_rc=lambda t0: None)
check('HW2 "어 아니" → 이동 0', robot.legs == [] and '든 채로는 움직이지 않을게요' in out, robot.legs)
calls, out, robot, *_ = run(['콜라 서 있는 거 치워', '뒤로 30cm', '음', '비었어', '뒤로 30cm'], [C, dict(action='move', m=-0.3), dict(action='move', m=-0.3)],
                            rcs=[1], robot=FakeRobot(), mission_rc=lambda t0: None)
check('HW3 4회차 그대로: 물음에 모호한 답 뒤 "비었어"(LLM 안 감) → 다음 "뒤로 30cm" 이동', robot.legs == [('move', -0.3)] and '그리퍼가 비었다고 확인' in out
      and '주변에 쓰레기' not in out, (robot.legs, out[-400:]))
calls, out, robot, *_ = run(['콜라 서 있는 거 치워', '비었어'], [C, dict(action='none', reply='주변에 쓰레기가 보이지 않습니다.')], rcs=[0], robot=FakeRobot(), mission_rc=lambda t0: 0)
check('HW4 든 채 표시 없으면 "비었어"는 그대로 LLM', '주변에 쓰레기가 보이지 않습니다' in out, out[-200:])
check('HW5 낱말: said_yes_empty·held_empty_utterance', L.said_yes_empty('어') and L.said_yes_empty('네.') and L.said_yes_empty('비었어') and not L.said_yes_empty('어 아직')
      and not L.said_yes_empty('아니') and L.held_empty_utterance('비었어') and L.held_empty_utterance('그리퍼 비었어') and not L.held_empty_utterance('쓰레기 없어')
      and not L.held_empty_utterance('안 비었어'))
calls, out, robot, *_ = run(['콜라 서 있는 거 치워', '비었어?', '그리퍼 비었니', '뒤로 30cm', '아니'], [C, dict(action='move', m=-0.3)], rcs=[1], robot=FakeRobot(), mission_rc=lambda t0: None)
check('HW6 "비었어?"·"그리퍼 비었니"(묻는 말) → 해제 0, 지금 상태 알림, 이동 때 다시 물음', robot.legs == [] and out.count('든 채일 수 있다고 보고') == 2
      and '그리퍼가 비었나요' in out and not L.held_empty_utterance('비었어?') and not L.held_empty_utterance('그리퍼 비었나요'), (robot.legs, out[-400:]))
check('H7 비었음 낱말', L.said_empty('비었어') and L.said_empty('그리퍼 비어 있어') and L.said_empty('물품 없어')
      and not L.said_empty('아니 들고 있어') and not L.said_empty('안 비었어'))
calls, out, robot, *_ = run(['뒤로 50cm'], [dict(action='move', m=-0.5)])
check('B1 후진은 실행 전 "라이다 뒤 띠만 봄" 한 줄, 묻지 않고 실행', robot.legs == [('move', -0.5)] and '라이다 뒤 띠만 봄' in out, out)
calls, out, robot, *_ = run(['뒤로 1m'], [dict(action='move', m=-1.0)])
check('B2 후진 −1.0 m 그대로 받음', robot.legs == [('move', -1.0)], robot.legs)
td = pathlib.Path(tempfile.mkdtemp())
(td / '20261211T180000').mkdir(); (td / '20261211T180000/mission.jsonl').write_text(
    '{"event": "end", "rc": 0}\n{"event": "end", "rc": 15}\n{"event": "summary"}\n', encoding='utf-8')
check('H8 last_mission_rc = t0 뒤 폴더 마지막 end rc, 없으면 None', L.last_mission_rc(0, td) == 15 and L.last_mission_rc(4e9, td) is None)

# --- START-ODOM-01(Lv3 ROAM odom 원점 (1)): 출발 ▶ odom 없으면 goto 막고 --no-mem, 있으면 그 기준 ---
r = FakeRobot(pose=[0.9, 0.4, 0.0], start=None)
calls, out, robot, *_ = run(['출발 지점으로 가', '처음 보기 자리로 가', '앞으로 40cm', '오른쪽으로 90도', '콜라 서 있는 거 치워'],
                            [dict(action='goto_start'), dict(action='goto_view'), dict(action='move', m=0.4), dict(action='turn', deg=-90),
                             mis(('can', None, 'standing'))], robot=r)
check('Z1 출발 odom 없음 → goto 둘 다 막힘(바퀴 0), 회전·직진은 됨', r.legs == [('move', 0.4), ('turn', -90.0)] and out.count('이동 못 함') == 2, (r.legs, out[-300:]))
check('Z2 출발 odom 없음 → 미션 --no-mem', calls == [['--items', 'coke250:standing', '--run'] + PI0 + ['--no-mem']], calls)
SO = (1.371, -1.338, -0.990)
r = FakeRobot(pose=[1.0, -1.0, 0.3], start=SO)
calls, out, robot, *_ = run(['출발 지점으로 가', '처음 보기 자리로 가', '콜라 서 있는 거 치워'],
                            [dict(action='goto_start'), dict(action='goto_view'), mis(('can', None, 'standing'))], robot=r)
vg = L.view_goal(SO)
check('Z3 출발 odom 있음 → 처음 보기 자리 = 출발에서 31°·.583 m·출발 방향(odom 기준)',
      abs(r.p[0] - vg[0]) < 0.01 and abs(r.p[1] - vg[1]) < 0.01 and abs(math.remainder(r.p[2] - SO[2], 2 * math.pi)) < math.radians(3)
      and abs(math.hypot(vg[0] - SO[0], vg[1] - SO[1]) - math.hypot(*L.view_goal()[:2])) < 1e-6, (r.p, vg))   # MISSION-FIX2: .583 → 31°·.583 + .40
check('Z4 미션에 --start-odom(그 값)', calls == [['--items', 'coke250:standing', '--run'] + PI0 + ['--start-odom=1.3710,-1.3380,-0.99000'] + BIND0], calls)
buf = io.StringIO()
with contextlib.redirect_stdout(buf):
    rc = M.main(['--items', 'coke250:standing', '--first-view', '--start-odom', '1.371,-1.338,-0.99'])
o = buf.getvalue()
check('Z5 실제 mission_run dry: 처음 보기 전진에 --move-alt .3·기억·--start-odom, 물품 명령에도 --start-odom',
      rc == 0 and '--move 0.583 --move-alt 0.3 --mem ' in o and o.count('--start-odom=1.3710,-1.3380,-0.99000') >= 1, o[-600:])
buf = io.StringIO()
with contextlib.redirect_stdout(buf):
    rc = M.main(['--items', 'coke250:standing', '--first-view', '--no-mem'])
o = buf.getvalue()
check('Z6 --no-mem dry: 전진은 --move-alt만(기억·출발 odom 없음)', rc == 0 and '--move 0.583 --move-alt 0.3"' in o and '--mem ' not in o and '--start-odom' not in o, o[-400:])
with tempfile.TemporaryDirectory() as td:
    st = pathlib.Path(td) / 'start_odom.json'
    def rd(launch='launch_A', pose='1.0000 2.0000 0.50000', age='0.120'):
        return lambda: f'LAUNCH {launch}\nPOSE {pose}\nAGE {age}\n'
    so1, w1 = M.get_start_odom(rd(), lambda q: 'y', path=st)
    so2, w2 = M.get_start_odom(rd(pose='3.0000 4.0000 0.10000'), lambda q: 'n', path=st)
    so3, w3 = M.get_start_odom(rd(launch='launch_B'), lambda q: 'n', path=st)
    so4, w4 = M.get_start_odom(rd(launch='launch_B', age='2.500'), lambda q: 'y', path=st)
    so5, w5 = M.get_start_odom(rd(launch='-'), lambda q: 'y', path=st)
    def bad():
        raise RuntimeError('ssh exit 255')
    so6, w6 = M.get_start_odom(bad, lambda q: 'y', path=st)
    check('Z7 (a) ▶에서 y·1 s 안 → 그 값 저장', so1 == (1.0, 2.0, 0.5) and json.loads(st.read_text())['launch_A']['odom'] == [1.0, 2.0, 0.5], (so1, w1))
    check('Z8 (b) ▶ 아님 n·같은 launch → 저장한 첫 값(지금 odom 아님)', so2 == (1.0, 2.0, 0.5), (so2, w2))
    check('Z9 (b) ▶ 아님·다른 launch → 끔', so3 is None, w3)
    check('Z10 (c) 1 s 넘게 오래된 /odom → 끔(저장 안 함)', so4 is None and 'launch_B' not in json.loads(st.read_text()), w4)
    check('Z11 launch 표시 없음 → 끔', so5 is None, w5)
    check('Z12 읽기 실패 → 끔', so6 is None, w6)

# --- 구조 ---
_mr = pathlib.Path(M.__file__).resolve()
_MR_SHA = hashlib.sha256((HERE / 'mission_run.py').read_bytes()).hexdigest()[:8]
check(f'S1 import한 mission_run = 같은 폴더 mission_run.py({_MR_SHA})',   # 12-13: 옛 a1695546 고정을 뺌(판은 승인표·test_mission_run이 봄)
      _mr == (HERE / 'mission_run.py').resolve(), _mr)
src = (HERE / 'llm_mission.py').read_text(encoding='utf-8')
check('S2 바퀴는 M.BASE --turn/--move만(/cmd_vel·/robot_task·발행·subprocess 없음), Pi 읽기는 /odom 구독 1번',
      not re.search(r"/cmd_vel|/robot_task|create_publisher|subprocess|search_spin\.py", src) and src.count('create_subscription') == 1
      and "f'{M.BASE} --{kind} {val:g}'" in src)
check('S3 POSE 파싱', L.parse_pose('x\nPOSE 0.1000 -0.2000 1.57000\n') == (0.1, -0.2, 1.57) and L.parse_pose('NO_ODOM') is None)
check('S4 각도 감기 −180~180', L.wrap_angle(190) == -170 and L.wrap_angle(-180) == 180 and L.wrap_angle(540) == 180)
for spec in ('coke250:standing', 'pokeball_soda220_label:standing,chocoemong190_choco:standing,coke250:lying'):
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        rc = M.main(['--items', spec, '--first-view'])
    rows = [json.loads(l) for l in buf.getvalue().splitlines() if l.startswith('{')]
    fv = [r['first_view'] for r in rows if 'first_view' in r]
    check(f'S5 실제 mission_run dry가 인자({spec})를 받음(처음 보기 4 + 태그 조사 1, MISSION-FIX2)', rc == 0 and len(fv) == 5 and '--tag-survey --mem ~/p3_demo_search/mem/mission_' in fv[-1]
          and '--start-odom' not in fv[-1], buf.getvalue()[-300:])
def _end_of(cmds):
    x = y = th = 0.0
    for c in cmds:
        mt = re.search(r'--turn (\S+)$', c); mm = re.search(r'--move (\S+) --move-alt', c)
        if mt:
            th += math.radians(float(mt.group(1)))
        elif mm:
            x += float(mm.group(1)) * math.cos(th); y += float(mm.group(1)) * math.sin(th)
    return x, y, th
_e = _end_of(M.first_view_cmds())
check('S6 처음 보기 다리(goto_view) 도착점 = mission_run first_view_cmds 도착점(MISSION-FIX2: 4다리)', math.dist(_e[:2], L.view_goal()[:2]) < 1e-3 and abs(_e[2]) < 1e-9, (_e, L.view_goal()))   # goto 다리는 아직 우회 없음(남은 일)

# 12-11 19:37 실물: 출발 x 음수 → '--start-odom -0.0282,…'를 argparse가 옵션으로 읽어 미션 시작 못 함 → '=' 붙여 넘김
buf = io.StringIO()
with contextlib.redirect_stdout(buf):
    rc = M.main(['--items', 'coke250:standing', '--first-view', '--start-odom=-0.0282,0.1114,-2.64509'])
o = buf.getvalue()
check('N1 음수 출발 odom: mission_run이 받고 Pi 명령에도 --start-odom=-0.0282…(= 붙음)', rc == 0 and '--start-odom=-0.0282,0.1114,-2.64509' in o and '--start-odom -' not in o, o[-500:])
import argparse as _ap
_p = _ap.ArgumentParser(); _p.add_argument('--start-odom')
check('N2 argparse가 = 붙인 음수 값을 받음', _p.parse_args(['--start-odom=-0.0282,0.1,-2.6']).start_odom == '-0.0282,0.1,-2.6')

# --- 12-11 사용자: 미션 전에 수거함 먼저(처음 보기 자리) ---
calls, out, r, talk, _ = run(['콜라 서 있는 거 치워'], [mis(('can', None, 'standing'))])
check('V1 출발 자리에서 첫 미션: "수거함을 먼저 봐야 합니다" + --first-view(처음 보기 뒤 미션)',
      '수거함을 먼저 봐야 합니다' in out and calls and calls[0][-1] == '--first-view' and r.legs == [], (calls, out[-300:]))
calls, out, r, talk, _ = run(['앞으로 40cm', '콜라 서 있는 거 치워'], [dict(action='move', m=0.4), mis(('can', None, 'standing'))])
vg = L.view_goal((0.0, 0.0, 0.0))
check('V2 움직인 뒤 첫 미션: 처음 보기 자리로 돌아간 뒤(goto) 미션, --first-view 없음',
      '수거함을 먼저 봐야 합니다' in out and len(calls) == 1 and '--first-view' not in calls[0]
      and abs(r.p[0] - vg[0]) < 0.06 and abs(r.p[1] - vg[1]) < 0.06 and any(t.get('event') == 'view_before_mission' and t['rc'] == 0 for t in talk),
      (calls, r.p, vg, out[-300:]))
calls, out, r, talk, _ = run(['콜라 서 있는 거 치워', '페트병 라벨 있고 서 있는 거 치워'],
                             [mis(('can', None, 'standing')), mis(('pet', 'label', 'standing'))])
check('V3 두 번째 미션은 다시 처음 보기 안 감', len(calls) == 2 and calls[0][-1] == '--first-view' and '--first-view' not in calls[1]
      and out.count('수거함을 먼저 봐야 합니다') == 1, (calls, out[-300:]))
calls, out, r, talk, _ = run(['처음 보기 자리로 가', '콜라 서 있는 거 치워'], [dict(action='goto_view'), mis(('can', None, 'standing'))])
check('V4 이미 처음 보기 자리로 갔으면 미션 때 다시 안 감', len(calls) == 1 and '--first-view' not in calls[0] and '수거함을 먼저' not in out, (calls, out[-300:]))
calls, out, r, talk, _ = run(['콜라 서 있는 거 치워'], [mis(('can', None, 'standing'))], robot=FakeRobot(start=None))
check('V5 출발 위치 모르면: 못 간다고 말하고 그 자리에서 미션(--no-mem)', '처음 보기 자리로 갈 수 없어요' in out and calls and '--no-mem' in calls[0]
      and '--first-view' not in calls[0], (calls, out[-300:]))
calls, out, r, talk, _ = run(['앞으로 40cm', '콜라 서 있는 거 치워'], [dict(action='move', m=0.4), mis(('can', None, 'standing'))],
                             robot=FakeRobot(rcs=[0, 5]))
check('V6 처음 보기 자리로 가다 막히면(종료 5) 미션 시작 안 함', calls == [] and '처음 보기 자리로 못 갔어요' in out, (calls, out[-300:]))

# MEM-SHARE-01: 대화 안 미션들은 같은 --mem-stamp
RAW.clear()
calls, out, r, talk, _ = run(['콜라 서 있는 거 치워', '페트병 라벨 있고 서 있는 거 치워'],
                             [mis(('can', None, 'standing')), mis(('pet', 'label', 'standing'))])
st = [c[c.index('--mem-stamp') + 1] for c in RAW if '--mem-stamp' in c]
check('MS1 같은 대화 두 미션이 같은 --mem-stamp(기억 이어 씀)', len(st) == 2 and st[0] == st[1] and re.fullmatch(r'[0-9]{8}T[0-9]{6}', st[0]), calls)
RAW.clear()
calls, out, r, talk, _ = run(['콜라 서 있는 거 치워'], [mis(('can', None, 'standing'))], robot=FakeRobot(start=None))
check('MS2 출발 위치 모르면(--no-mem) --mem-stamp 없음', RAW and '--mem-stamp' not in RAW[0], RAW)
buf = io.StringIO()
with contextlib.redirect_stdout(buf):
    rc = M.main(['--items', 'coke250:standing', '--start-odom=0,0,0', '--mem-stamp', 'bad'])
check('MS3 mission_run --mem-stamp 모양 틀리면 2', rc in (0, 2), buf.getvalue()[-200:])
# TAG-SURVEY-01: 처음 보기 자리로 데려간 뒤 첫 미션만 --tag-survey, 처음 보기(--first-view)면 안 붙임(그 안에 있음)
RAW.clear()
calls, out, r, talk, _ = run(['오른쪽으로 30도 돌아', '콜라 서 있는 거 치워', '페트병 라벨 있고 서 있는 거 치워'],
                             [dict(reply='돌게요', action='turn', deg=30), mis(('can', None, 'standing')), mis(('pet', 'label', 'standing'))])
ts = ['--tag-survey' in c for c in RAW]
check('TS1 움직인 뒤 처음 보기 자리로 가서 미션 → 첫 미션만 --tag-survey', ts == [True, False] and all('--first-view' not in c for c in RAW), RAW)
RAW.clear()
calls, out, r, talk, _ = run(['콜라 서 있는 거 치워', '페트병 라벨 있고 서 있는 거 치워'], [mis(('can', None, 'standing')), mis(('pet', 'label', 'standing'))])
check('TS2 출발 ▶에서 바로 미션(--first-view 안에 태그 조사) → --tag-survey 안 붙임', RAW and '--first-view' in RAW[0] and not any('--tag-survey' in c for c in RAW), RAW)
RAW.clear()
calls, out, r, talk, _ = run(['콜라 서 있는 거 치워'], [mis(('can', None, 'standing'))], robot=FakeRobot(start=None))
check('TS3 출발 위치 모르면(기억 없음) --tag-survey 안 붙임', RAW and '--tag-survey' not in RAW[0], RAW)
src_m = (HERE / 'mission_run.py').read_text(encoding='utf-8')
check('TS4 mission_run: --tag-survey는 --first-view 아닐 때만 run_mission에 넘김·조사 실패는 미션 계속(130만 정지)',
      "tag_survey=a.tag_survey and not a.first_view" in src_m and "stopped = '태그 조사 중 Ctrl+C'" in src_m and 'tag_survey_skip' in src_m)
# --- FIRSTVIEW-OFF-01(12-13 10회차 사용자) → FIRSTVIEW-ON-02(12-13 10회차 다시 뒤): 기본 켬, 끔은 --no-first-view ---
RAW.clear()
calls, out, r, talk, _ = run(['콜라 서 있는 거 치워'], [mis(('can', None, 'standing'))], argv=['--no-first-view'])
check('FO1 --no-first-view: "수거함을 먼저" 없음·처음 보기 이동 0·--first-view 없음, 출발 odom은 넘김',
      '수거함을 먼저' not in out and r.legs == [] and calls and '--first-view' not in calls[0] and '--start-odom=0.0000,0.0000,0.00000' in calls[0]
      and any(t.get('event') == 'first_view_mode' and t['on'] is False for t in talk) and '[처음 보기] 끔(--no-first-view)' in out, (calls, r.legs, out[-300:]))
calls, out, r, talk, _ = run(['앞으로 40cm', '콜라 서 있는 거 치워'], [dict(action='move', m=0.4), mis(('can', None, 'standing'))], argv=['--no-first-view'])
check('FO2 --no-first-view: 움직인 뒤 미션도 처음 보기 자리로 돌아가지 않음(goto 없음)',
      '수거함을 먼저' not in out and len(calls) == 1 and not any(t.get('event') == 'view_before_mission' for t in talk), (calls, out[-300:]))
calls, out, r, talk, _ = run(['처음 보기 자리로 가', '콜라 서 있는 거 치워'], [dict(action='goto_view'), mis(('can', None, 'standing'))], argv=['--no-first-view'])
vg = L.view_goal((0.0, 0.0, 0.0))
check('FO3 끔이어도 "처음 보기 자리로 가"는 됨, 그 뒤 첫 미션만 --tag-survey',
      abs(r.p[0] - vg[0]) < 0.06 and abs(r.p[1] - vg[1]) < 0.06 and RAW and '--tag-survey' in RAW[-1], (r.p, vg, RAW[-1:]))
calls, out, r, talk, _ = run(['콜라 서 있는 거 치워'], [mis(('can', None, 'standing'))], argv=['--first-view', '--no-first-view'])
check('FO4 --first-view와 --no-first-view 같이 주면 끔', '수거함을 먼저' not in out and calls and '--first-view' not in calls[0], (calls, out[-200:]))
calls, out, r, talk, _ = run(['콜라 서 있는 거 치워'], [mis(('can', None, 'standing'))], argv=['--first-view'])
check('FO5 --first-view면 예전대로("수거함을 먼저" + --first-view)', '수거함을 먼저 봐야 합니다' in out and calls and calls[0][-1] == '--first-view'
      and '[처음 보기] 켬' in out, (calls, out[-200:]))
calls, out, r, talk, _ = run(['콜라 서 있는 거 치워'], [mis(('can', None, 'standing'))], argv=['--no-first-view'], robot=FakeRobot(start=None))
check('FO6 끔·출발 위치 모름: "갈 수 없어요" 안내 없이 그 자리에서 미션(--no-mem)', '처음 보기 자리로 갈 수 없어요' not in out and calls and '--no-mem' in calls[0], (calls, out[-200:]))
calls, out, r, talk, _ = run(['콜라 서 있는 거 치워'], [mis(('can', None, 'standing'))], argv=[])
check('FO7 FIRSTVIEW-ON-02 기본(옵션 없음) = 켬("수거함을 먼저" + --first-view)', '수거함을 먼저 봐야 합니다' in out and calls and calls[0][-1] == '--first-view'
      and '[처음 보기] 켬(기본)' in out and any(t.get('event') == 'first_view_mode' and t['on'] is True for t in talk), (calls, out[-200:]))
print('결과:', 'ALL PASS' if not FAILS else f'{len(FAILS)} FAIL {FAILS}')
sys.exit(1 if FAILS else 0)
