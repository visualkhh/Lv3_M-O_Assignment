"""VLA-SKILL-V2 시험: 가짜 LLM·가짜 사진·가짜 YOLO·가짜 Pi·가짜 mission_run(실제 YOLO 한 번은 Y9에서 실물 사진 1장). 바퀴·팔·ssh 0."""
import base64, contextlib, io, json, math, pathlib, sys, tempfile
HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import vla_skill_v2 as V  # noqa: E402
L, M = V.L, V.M
FAILS = []
JPG = b'\xff\xd8\xff\xe0' + b'0' * 100


def check(name, cond, info=''):
    print(('PASS ' if cond else 'FAIL ') + name, '' if cond else str(info)[:600])
    if not cond:
        FAILS.append(name)


class FakeRobot:
    def __init__(self):
        self.p, self.legs, self.start, self.start_launch = [0.0, 0.0, 0.0], [], (0.0, 0.0, 0.0), 'launch_A'

    def start_odom(self, ask):
        return self.start, '가짜 출발 odom'

    def check(self):
        return True, 'Pi SHA 일치'

    def pose(self):
        return tuple(self.p)

    def leg(self, kind, val, move_alt=None):
        self.legs.append((kind, val))
        if kind == 'turn':
            self.p[2] += math.radians(val)
        else:
            self.p[0] += val * math.cos(self.p[2]); self.p[1] += val * math.sin(self.p[2])
        return f'{M.BASE} --{kind} {val:g}', 0, {}


def snap_ok():
    return f'AGE 0.150\nSIZE 640 360\nJPEG {base64.b64encode(JPG).decode()}\n'


def det(item, box, conf=0.9):
    return dict(item=item, conf=conf, box=list(box))


def run(says, replies, dets=(), argv=('--ori', '--scene', '--find-turn'), gate=True, yolo_err=False, snap=snap_ok):
    seq, sent, calls, yq = list(replies), [], [], []
    robot = FakeRobot()

    def chat(msgs):
        sent.append(msgs)
        r = seq.pop(0)
        return r if isinstance(r, str) else json.dumps(r, ensure_ascii=False)

    def yolo(p):
        yq.append(str(p))
        return dict(path=str(p), error='boom') if yolo_err else dict(path=str(p), dets=list(dets), w=640, h=360, ms=50)

    def fake_main(args):
        calls.append(list(args)); return 0
    inp = list(says)

    def read(prompt=''):
        print(prompt, end='')
        if not inp:
            raise EOFError
        return inp.pop(0)
    td = pathlib.Path(tempfile.mkdtemp()) / 't'
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        V.main(list(argv), chat=chat, snap_reader=snap, read=read, robot=robot, run_mission_main=fake_main, talk_dir=td,
               gate=gate, yolo=yolo, mission_rc=lambda t0: 0)
    vla = [json.loads(x) for x in (td / 'vla.jsonl').read_text().splitlines()] if (td / 'vla.jsonl').exists() else []
    return dict(sent=sent, calls=calls, out=buf.getvalue(), robot=robot, vla=vla, yq=yq)


def mis(*items, seen=()):
    return dict(reply='', action='mission', items=[dict(kind=k, variant=v, orientation=o) for k, v, o in items], seen=list(seen))


def items_arg(calls):
    for c in calls:
        if '--items' in c:
            return c[c.index('--items') + 1]


STAND = (300, 100, 50, 100)   # 비율 2.0
LIE = (280, 150, 100, 50)     # 비율 .5

# Y1 자세 규칙: 기준 ± BAND, 기준 없는 종류, 가장자리
check('Y1 콜라 2.0 → 세움', V.orientation('coke250', STAND) == 'standing')
check('Y1 콜라 .5 → 누움', V.orientation('coke250', LIE) == 'lying')
check('Y1 콜라 1.70(기준 1.68 ± .10 안) → 모름', V.orientation('coke250', (300, 100, 50, 85)) is None)
check('Y1 페트 1.85 → 모름(기준 1.91)', V.orientation('pokeball_soda220_label', (300, 100, 40, 74)) is None)
check('Y1 초코 1.6 → 세움(기준 1.42)', V.orientation('chocoemong190_choco', (300, 100, 50, 80)) == 'standing')
check('Y1 말차(기준 없음) → 모름', V.orientation('chocoemong190_matcha', STAND) is None)
# Y2 가장자리(Lv3 V2 조건 1)
for name, b in [('왼쪽', (2, 100, 50, 100)), ('위', (300, 3, 50, 100)), ('오른쪽', (590, 100, 48, 100)), ('아래', (300, 258, 50, 100))]:
    check(f'Y2 {name} 가장자리 닿음 → 모름', V.orientation('coke250', b, 640, 360) is None, b)
check('Y2 가장자리 5 px 떨어짐 → 판단', V.orientation('coke250', (5, 100, 50, 100), 640, 360) == 'standing')
# Y10 CUT-EDGE-01: 3회차 16:18 잘린 포켓볼 페트를 콜라로 말한 장면 — 잘린 물체는 종류를 단정하지 않는 줄
seen, line = V.describe(dict(w=640, h=360, dets=[dict(item='coke250', conf=.70, box=[520, 130, 120, 230])]))
check('Y10 오른쪽 끝 잘린 상자 → 확실하지 않음 줄', seen[0]['cut'] and '오른쪽 끝에 잘린 물체' in line and '확실하지 않음' in line
      and '콜라 캔 —' not in line, line)
seen, line = V.describe(dict(w=640, h=360, dets=[dict(item='coke250', conf=.91, box=STAND)]))
check('Y10 안쪽 상자 → 원래 줄', not seen[0]['cut'] and line.startswith('[카메라 인식(YOLO): 콜라 캔 —'), line)
check('Y10 장면 규칙에 잘린 물체 문장', '잘려서 확실하지 않음' in V.RULE_SCENE)

# Y3 인식 줄이 사용자 말 앞에 붙고, 사진은 안 붙음
r = run(['앞에 뭐 있어?'], [dict(action='none', reply='콜라')], dets=[det('coke250', STAND, .91)])
u = r['sent'][0][-1]
check('Y3 인식 줄 붙음', u['content'].startswith('[카메라 인식(YOLO): 콜라 캔 — 세움, 화면 가운데, 확신 0.91]') and u['content'].endswith('앞에 뭐 있어?'), u)
check('Y3 사진 안 붙음', 'images' not in u)
check('Y3 시스템 글 V2 규칙·장면·회전', 'VLA-SKILL-V2' in r['sent'][0][0]['content'] and '앞에 무엇이 있는지' in r['sent'][0][0]['content']
      and 'turn(deg 60)' in r['sent'][0][0]['content'])
check('Y3 기록(줄·seen·사진·답)', r['vla'][0]['line'] and r['vla'][0]['seen'][0]['item'] == 'coke250' and r['vla'][0]['photo']
      and r['vla'][0]['reply'] == '콜라' and 'snap_s' in r['vla'][0] and 'yolo_s' in r['vla'][0], r['vla'])
check('Y3 원래 SYSTEM 복원', 'VLA-SKILL' not in L.SYSTEM and L.clean_items.__name__ == 'clean_items' and L.do_legs.__name__ == 'do_legs')
r = run(['안녕'], [dict(action='none', reply='?')], dets=[])
check('Y3 물품 없음 줄', r['sent'][0][-1]['content'].startswith('[카메라 인식(YOLO): 집을 물품 안 보임]'))

# Y4 seen은 YOLO로만(VLM seen 무시) + 자세 채우기
r = run(['콜라 치워'], [mis(('can', None, None), seen=[dict(kind='can', orientation='standing')])], dets=[det('coke250', LIE)])
check('Y4 YOLO 누움으로 채움(VLM seen 무시)', items_arg(r['calls']) == 'coke250:lying' and '카메라로 누워 있는 콜라' in r['out'], (r['calls'], r['out'][-300:]))
check('Y4 채움 기록', any(x['event'] == 'ori_from_yolo' and x['ratio'] == 0.5 for x in r['vla']))
r = run(['콜라 치워', '서 있어'], [mis(('can', None, None), seen=[dict(kind='can', orientation='lying')])], dets=[])
check('Y4 YOLO 안 보임 → VLM seen 있어도 묻기', items_arg(r['calls']) == 'coke250:standing' and '서 있나요' in r['out'], r['calls'])
r = run(['콜라 치워', '누워 있어'], [mis(('can', None, None))], dets=[det('coke250', (300, 100, 50, 85))])
check('Y4 자세 모름 → 묻기', items_arg(r['calls']) == 'coke250:lying' and '서 있나요' in r['out'], r['calls'])
r = run(['콜라 치워', '누워 있어'], [mis(('can', None, None))], dets=[det('coke250', STAND), det('coke250', LIE, .7)])
check('Y4 같은 종류 둘 → 묻기', items_arg(r['calls']) == 'coke250:lying', r['calls'])
r = run(['서 있는 콜라 치워'], [mis(('can', None, 'standing'))], dets=[det('coke250', LIE)])
check('Y4 사용자 말 우선', items_arg(r['calls']) == 'coke250:standing' and '카메라로' not in r['out'])
r = run(['콜라 치워', '서 있어'], [mis(('can', None, None))], dets=[det('coke250', LIE)], gate=False)
check('Y4 gate 없음 → --ori 줘도 묻기', items_arg(r['calls']) == 'coke250:standing' and '평가 문턱 못 넘음' in r['out'], r['calls'])

# Y5 찾기 회전 Y/n, 사용자 말 회전은 확인 없음
r = run(['페트병 찾아봐', 'n'], [dict(action='turn', deg=60, reply='안 보여요')], dets=[])
check('Y5 카메라 근거 회전 n → 안 돎', r['robot'].legs == [] and '카메라를 보고 고른 행동' in r['out'])
r = run(['페트병 찾아봐', ''], [dict(action='turn', deg=60, reply='안 보여요')], dets=[])
check('Y5 Enter → 돎', r['robot'].legs == [('turn', 60.0)])
r = run(['오른쪽으로 90도 돌아'], [dict(action='turn', deg=-90, reply='네')], dets=[])
check('Y5 사용자 말 회전 → 확인 없음', r['robot'].legs == [('turn', -90.0)] and '카메라를 보고' not in r['out'])

# Y6 기본(플래그 없음) = llm_mission과 같음
r = run(['콜라 찾아봐'], [dict(action='turn', deg=60, reply='네')], dets=[det('coke250', STAND)], argv=())
check('Y6 기본: YOLO·사진 안 씀', r['yq'] == [] and r['sent'][0][-1]['content'] == '콜라 찾아봐' and r['sent'][0][0]['content'] == L.SYSTEM)
check('Y6 기본: 회전 확인 없음(llm_mission과 같음)', r['robot'].legs == [('turn', 60.0)])
r = run(['x'], [dict(action='none', reply='?')], argv=('--scene',))
check('Y6 --scene만 → 회전 규칙 없음', '앞에 무엇이 있는지' in r['sent'][0][0]['content'] and 'turn(deg 60)' not in r['sent'][0][0]['content'])

# Y7 사진·YOLO 실패 → 줄 없이 진행
r = run(['콜라 치워', '서 있어'], [mis(('can', None, None))], yolo_err=True)
check('Y7 YOLO 실패 → 줄 없음·묻기', not r['sent'][0][-1]['content'].startswith('[') and items_arg(r['calls']) == 'coke250:standing'
      and 'YOLO 실패' in str(r['vla'][0]['missing']), r['vla'])
r = run(['콜라 치워', '서 있어'], [mis(('can', None, None))], snap=lambda: 'NO_IMAGE')
check('Y7 사진 없음 → YOLO 안 부름', r['yq'] == [] and 'NO_IMAGE' in str(r['vla'][0]['missing']))
check('Y8 --voice 거부', V.main(['--voice']) == 2)

# Y9 실제 YOLO 한 번(실물 원주 사진, 학습 split 1장) — yolo_see 연결 확인
p = V.ROOT / 'artifacts/orbit_real_v1_360'
row = next(json.loads(l) for l in (V.ROOT / 'artifacts/orbit_train_v1_360/index_v1c_360.jsonl').read_text().splitlines()
           if json.loads(l)['split'] == 'train' and json.loads(l)['label'] == 'coke250|standing')
y = V.YoloProc()
res = y(p / row['rgb'])
y.close()
seen, line = V.describe(res)
check('Y9 실제 YOLO 콜라 검출', any(s['item'] == 'coke250' for s in seen) and res['w'] == 640, (res, line))
print(' Y9', line, res.get('ms'), 'ms')

print('ALL PASS' if not FAILS else f'FAIL {len(FAILS)}: {FAILS}')
sys.exit(1 if FAILS else 0)
