"""VLA-SKILL-V1 시험: 가짜 VLM·가짜 사진·가짜 Pi·가짜 mission_run만(LLM은 실제 구동 때만). 바퀴·팔·ssh 0."""
import base64, contextlib, io, json, pathlib, sys, tempfile
HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / 'mission_run_v2'))
import vla_skill as V  # noqa: E402
import math, subprocess  # noqa: E402
L = V.L
M = V.M
FAILS = []
_b = subprocess.run([sys.executable, str(HERE.parent / 'mission_run_v2/test_llm_mission.py')], capture_output=True, text=True, timeout=600)
BASE_FAILS = [l.split(' ', 1)[1][:60] for l in _b.stdout.splitlines() if l.startswith('FAIL ')]


class FakeRobot:   # test_llm_mission.FakeRobot과 같음(그 파일은 import 때 sys.exit라 복사)
    def __init__(self, pose=(0.0, 0.0, 0.0), rcs=None, sha_ok=True, start=(0.0, 0.0, 0.0)):
        self.p, self.rcs, self.sha_ok, self.legs, self.checks = (None if pose is None else list(pose)), list(rcs or []), sha_ok, [], 0
        self.start, self.start_launch = start, 'launch_A'

    def start_odom(self, ask):
        return (self.start, '가짜 출발 odom') if self.start is not None else (None, '가짜: 출발 odom 없음')

    def check(self):
        self.checks += 1
        return self.sha_ok, 'Pi SHA 일치' if self.sha_ok else 'Pi SHA 불일치'

    def pose(self):
        return None if self.p is None else tuple(self.p)

    def leg(self, kind, val, move_alt=None):
        rc = self.rcs.pop(0) if self.rcs else 0
        self.legs.append((kind, val))
        if rc == 0 and self.p is not None:
            if kind == 'turn':
                self.p[2] += math.radians(val)
            else:
                self.p[0] += val * math.cos(self.p[2]); self.p[1] += val * math.sin(self.p[2])
        return f'{M.BASE} --{kind} {val:g}', rc, {}
JPG = b'\xff\xd8\xff\xe0' + b'0' * 100


def check(name, cond, info=''):
    print(('PASS ' if cond else 'FAIL ') + name, '' if cond else str(info)[:600])
    if not cond:
        FAILS.append(name)


def snap_ok(age=0.12):
    return lambda: f'AGE {age:.3f}\nSIZE 640 360\nJPEG {base64.b64encode(JPG).decode()}\n'


def snap_fail():
    def f():
        raise RuntimeError('ssh exit 3')
    return f


def run(says, replies, snap=None, gate=False, robot=None, rcs=None, argv=('--photo-turn', '--photo-scene')):
    seq, sent, calls, rcs = list(replies), [], [], list(rcs or [])
    robot = robot or FakeRobot()

    def chat(msgs):
        sent.append(msgs)
        r = seq.pop(0)
        return r if isinstance(r, str) else json.dumps(r, ensure_ascii=False)

    def fake_main(args):
        calls.append(list(args))
        return rcs.pop(0) if rcs else 0
    inp = list(says)

    def read(prompt=''):
        print(prompt, end='')
        if not inp:
            raise EOFError
        return inp.pop(0)
    td = pathlib.Path(tempfile.mkdtemp()) / 't'
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        V.main(list(argv), chat=chat, snap_reader=snap or snap_ok(), read=read, robot=robot, run_mission_main=fake_main,
               talk_dir=td, gate=gate, mission_rc=lambda t0: 0)
    vla = [json.loads(x) for x in (td / 'vla.jsonl').read_text().splitlines()] if (td / 'vla.jsonl').exists() else []
    return dict(sent=sent, calls=calls, out=buf.getvalue(), robot=robot, vla=vla, td=td, left=inp)


def mis(*items, seen=()):
    return dict(reply='', action='mission', items=[dict(kind=k, variant=v, orientation=o) for k, v, o in items],
                seen=[dict(kind=k, orientation=o, where='center') for k, o in seen])


def items_arg(calls):
    for c in calls:
        if '--items' in c:
            return c[c.index('--items') + 1]


# P1 사진이 마지막 사용자 말에만 붙음, 앞 대화에는 없음, 시스템 글에 사진 규칙
r = run(['안녕', '앞에 뭐 있어?'], [dict(action='none', reply='네', seen=[]), dict(action='none', reply='콜라', seen=[dict(kind='can', orientation='lying', where='left')])])
m2 = r['sent'][1]
check('P1 사진 붙음(마지막 말)', m2[-1].get('images') == [base64.b64encode(JPG).decode()], m2[-1].keys())
check('P1 앞 말엔 사진 없음', all('images' not in m for m in m2[:-1]))
check('P1 시스템 글 사진 규칙', 'VLA-SKILL' in m2[0]['content'] and '"seen"' in m2[0]['content'])
check('P1 사진 파일 저장', len(list((r['td'] / 'photos').glob('*.jpg'))) == 2)
check('P1 vla.jsonl 행동·사진·나이', r['vla'][1]['action'] == 'none' and r['vla'][1]['photo'] and r['vla'][1]['photo_age'] == 0.12
      and r['vla'][1]['seen'] == [dict(kind='can', orientation='lying', where='left')], r['vla'])
check('P1 장면 답하기는 움직임 0', r['robot'].legs == [] and r['calls'] == [])
check('P1 원래 SYSTEM 복원', 'VLA-SKILL' not in L.SYSTEM and L.clean_items.__name__ == 'clean_items' and L.do_legs.__name__ == 'do_legs')

# P2 사진 실패 → 사진 없이 진행, 묻기 유지
r = run(['콜라 치워', '서 있어'], [mis(('can', None, None), seen=[('can', 'lying')])], snap=snap_fail(), gate=True)
check('P2 사진 없음 → images 없음', 'images' not in r['sent'][0][-1])
check('P2 사진 없음 기록', r['vla'][0]['photo'] is None and '사진 읽기 실패' in str(r['vla'][0]['photo_missing']), r['vla'])
check('P2 사진 없으면 seen 무시·사람 답 자세', items_arg(r['calls']) == 'coke250:standing', r['calls'])
for bad, why in [('AGE 1.800\nJPEG ' + base64.b64encode(JPG).decode(), '나이'), ('NO_IMAGE', 'NO_IMAGE'), ('AGE 0.1\nJPEG QUJD', 'JPEG 아님')]:
    jpg, age, _ = V.parse_snap(bad)
    check(f'P2 parse_snap 거부({why})', jpg is None and why in str(age), age)

# P3 사진 자세 채우기: 문턱 통과(gate) 때만
r = run(['콜라 치워'], [mis(('can', None, None), seen=[('can', 'lying')])], gate=True)
check('P3 gate 켬 → 사진 자세(누움)로 채움·묻지 않음', items_arg(r['calls']) == 'coke250:lying' and '서 있나요' not in r['out'], (r['calls'], r['out'][-400:]))
check('P3 채움 알림·기록', '사진에서 누워 있는 콜라' in r['out'] and any(x['event'] == 'ori_from_photo' for x in r['vla']))
r = run(['콜라 치워', '서 있어'], [mis(('can', None, None), seen=[('can', 'lying')])], gate=False)
check('P3 gate 끔 → 묻기', items_arg(r['calls']) == 'coke250:standing' and '서 있나요' in r['out'], r['calls'])
r = run(['콜라 치워', '누워 있어'], [mis(('can', None, None), seen=[('can', 'standing'), ('can', 'lying')])], gate=True)
check('P3 같은 종류 둘 보임 → 묻기', items_arg(r['calls']) == 'coke250:lying' and '서 있나요' in r['out'], r['calls'])
r = run(['서 있는 콜라 치워'], [mis(('can', None, 'standing'), seen=[('can', 'lying')])], gate=True)
check('P3 사용자 말 우선', items_arg(r['calls']) == 'coke250:standing' and '사진에서 누워' not in r['out'], r['calls'])
r = run(['콜라 치워', '서 있어'], [mis(('can', None, None), seen=[('pet', 'lying')])], gate=True)
check('P3 다른 종류만 보임 → 묻기', items_arg(r['calls']) == 'coke250:standing', r['calls'])
r = run(['콜라 치워', '서 있어'], [mis(('can', None, None), seen=[dict(kind='can', orientation='upright')])], gate=True)
check('P3 자세 값 이상 → 무시·묻기', items_arg(r['calls']) == 'coke250:standing', r['calls'])

# P4 사진을 보고 고른 회전: Y/n 확인(Lv3 Q3), 사용자가 말한 회전은 확인 없음(사용자 12-08)
r = run(['콜라 찾아봐', 'n'], [dict(action='turn', deg=60, reply='안 보여요', seen=[])])
check('P4 사진 회전 n → 안 돎', r['robot'].legs == [] and '사진을 보고 고른 행동' in r['out'], (r['robot'].legs, r['out'][-300:]))
check('P4 확인 기록', any(x['event'] == 'photo_turn_confirm' and x['ok'] is False for x in r['vla']))
r = run(['콜라 찾아봐', ''], [dict(action='turn', deg=60, reply='안 보여요', seen=[])])
check('P4 사진 회전 Enter → 돎', r['robot'].legs == [('turn', 60.0)], r['robot'].legs)
r = run(['왼쪽으로 60도 돌아'], [dict(action='turn', deg=60, reply='네', seen=[])])
check('P4 사용자 말 회전 → 확인 없이', r['robot'].legs == [('turn', 60.0)] and '사진을 보고 고른' not in r['out'], r['out'][-300:])
r = run(['앞으로 30cm'], [dict(action='move', m=0.3, reply='네', seen=[])])
check('P4 이동은 기존대로(확인 없음)', r['robot'].legs == [('move', 0.3)] and '사진을 보고 고른' not in r['out'])

# P5 사진만 보고 미션을 만들지 않게 한 것은 시스템 글 규칙 + 기존 clean_items(물품 없으면 거부)
r = run(['앞에 뭐 있어?'], [dict(action='mission', items=[], seen=[dict(kind='can', orientation='standing', where='center')])], gate=True)
check('P5 items 빈 mission → 실행 안 함', r['calls'] == [] and r['robot'].legs == [])
check('P5 --voice 거부', V.main(['--voice']) == 2)
check('P5 gate 파일 없으면 끔', V.gate_on(pathlib.Path(tempfile.mkdtemp()) / 'none.json') is False)

# 기존 시험: S1(mission_run SHA 기대값 a1695546 ≠ 지금 ef5d483b, 다른 세션 변경)만 원래 실패. 그 밖 실패 0
# P6 Lv3 12-13(평가 뒤): 사진 회전·장면 답하기 기본 끔, 셋 다 꺼지면 사진 안 붙임
snaps = []
r = run(['앞에 뭐 있어?'], [dict(action='none', reply='?', seen=[])], snap=lambda: snaps.append(1) or snap_ok()(), argv=())
check('P6 기본: 사진 안 받음·안 붙임', snaps == [] and 'images' not in r['sent'][0][-1], snaps)
check('P6 기본: 사진 규칙 없음(llm_mission SYSTEM 그대로)', r['sent'][0][0]['content'] == L.SYSTEM, r['sent'][0][0]['content'][-200:])
check('P6 기본: 화면에 꺼짐 표시', '사진 보고 고른 회전: 끔' in r['out'] and '사진 장면 답하기: 끔' in r['out'])
r = run(['콜라 찾아봐'], [dict(action='turn', deg=60, reply='네', seen=[])], argv=())
check('P6 기본: 사진 없으니 Y/n 없이 llm_mission과 같음', r['robot'].legs == [('turn', 60.0)] and '사진을 보고 고른' not in r['out'])
r = run(['콜라 치워', '서 있어'], [mis(('can', None, None), seen=[('can', 'lying')])], gate=True, argv=())
check('P6 gate만 켬 → 사진 붙음·회전·장면 규칙 없음', 'images' in r['sent'][0][-1] and 'turn(deg 60)' not in r['sent'][0][0]['content']
      and '앞에 무엇이 있는지' not in r['sent'][0][0]['content'], r['sent'][0][0]['content'][-300:])
r = run(['콜라 찾아봐', 'n'], [dict(action='turn', deg=60, reply='?', seen=[])], gate=True, argv=())
check('P6 사진 붙은 말의 회전은 Y/n(회전 기능 꺼져도)', r['robot'].legs == [] and '사진을 보고 고른 행동' in r['out'])
r = run(['x'], [dict(action='none', reply='?', seen=[])], argv=('--photo-scene',))
check('P6 --photo-scene만 → 장면 규칙만', '앞에 무엇이 있는지' in r['sent'][0][0]['content'] and 'turn(deg 60)' not in r['sent'][0][0]['content'])

check('기존 test_llm_mission 새 실패 0(S1 SHA 기대값만 원래 실패)', all(f.startswith('S1 import') for f in BASE_FAILS), BASE_FAILS)
print('ALL PASS' if not FAILS else f'FAIL {len(FAILS)}: {FAILS}')
sys.exit(1 if FAILS else 0)
