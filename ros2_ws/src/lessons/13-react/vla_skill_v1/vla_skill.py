#!/usr/bin/env python3
"""VLA-SKILL-V1(12-13, 「VLA 261211 2 - 교사학습」, Lv3 조건부 승인): 사진 + 말 → VLM(gemma4:e4b vision)이 행동 고르기 → 승인된 계산 경로가 실행.

사용자 12-13 "VLA가 되어야하는데" → (가) 기술 단위 VLA, "가로 해."
- llm_mission.main(공유 mission_run_v2, 고치지 않음)을 그대로 부르고 llm=에 '손목 D435 컬러 사진 1장을 붙인 gemma4'를 넘긴다.
- 사진은 Pi에서 /camera/color/image_raw를 구독만 해서 1장(나이 ≤ 1.0 s, 발행 0, Pi 설치 0). 못 받으면 사진 없이 기존과 같게.
- VLM 답 JSON에 seen=[{kind, orientation, where}] 칸 추가(사진에 실제로 보이는 것만).
- 사진 자세 채우기: 평가 문턱(Claude 제안값, Lv3 Q2: 자세 ≥ .95·칸마다 ≥ .90) 통과 기록(gate.json)이 있을 때만.
  사용자가 자세를 말하지 않았고 같은 kind가 seen에 하나만 있을 때만 채움. 사용자 말이 이김. 그 외는 기존처럼 묻기.
- 장면 답하기(none): 움직임 없음.
- 사진을 보고 고른 회전(사용자 말에 회전 낱말이 없는 turn): Lv3 Q3 — 실행 전 Y/n 확인('사진을 보고 고른 행동' 표시).
  사용자가 직접 말한 회전·이동·미션은 기존처럼 확인 없이 실행(사용자 12-08 "Y/n 없음").
- 고른 행동·쓴 사진 경로·나이는 talk.jsonl(llm_mission 기록)과 같은 폴더 vla.jsonl에 남김.
Lv3 12-13(평가 뒤): 사진을 보고 고른 회전·장면 답하기는 기본 꺼짐(VLM이 보이는 물품 36/60에서 '없음'). 켜기는 사용자가 결과를 듣고 정함:
  --photo-turn(사진 보고 고른 회전, 실행 전 Y/n), --photo-scene(사진으로 장면 답하기). 셋(gate·이 둘) 다 꺼지면 사진을 붙이지 않음(= llm_mission과 같음).
사용: python3 vla_skill.py [--photo-turn] [--photo-scene] [--no-first-view] [첫 말]   (키보드만, 끝내기 q)
"""
import base64, json, pathlib, re, shlex, sys, time

HERE = pathlib.Path(__file__).resolve().parent
MR = HERE.parent / 'mission_run_v2'
sys.path.insert(0, str(MR))
import llm_mission as L  # noqa: E402
import mission_run as M  # noqa: E402

ROOT = M.ROOT
TALK_ROOT = ROOT / 'artifacts/vla_skill'
GATE = ROOT / 'artifacts/vla_skill_v1/eval/gate.json'
KINDS = ('can', 'pet', 'pack')
TURN_WORDS = ('돌', '회전', '왼쪽', '오른쪽', '뒤로')

SNAP_PY = r"""import base64, sys, time, rclpy, numpy as np, cv2
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
rclpy.init(); n = Node('vla_skill_photo_once'); r = []
n.create_subscription(Image, '/camera/color/image_raw', r.append, qos_profile_sensor_data)
t = time.time()
while not r and time.time() - t < 5.0:
    rclpy.spin_once(n, timeout_sec=0.2)
if not r:
    print('NO_IMAGE'); sys.exit(3)
m = r[-1]
age = time.time() - (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
if not -0.5 <= age <= 1.0:
    print('STALE_IMAGE %.3f' % age); sys.exit(3)
a = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
if m.encoding == 'rgb8':
    a = a[:, :, ::-1]
ok, b = cv2.imencode('.jpg', a, [cv2.IMWRITE_JPEG_QUALITY, 85])
print('AGE %.3f' % age)
print('SIZE %d %d' % (m.width, m.height))
print('JPEG ' + base64.b64encode(b.tobytes()).decode())
"""
SNAP_CMD = 'bash -lc ' + shlex.quote(L.ENV + ' && python3 -c ' + shlex.quote(SNAP_PY))   # 구독 1번만(발행 0) — 읽기 전용

RULE_HEAD = """
사진 규칙(VLA-SKILL): 사용자 말과 함께 로봇 손목 카메라 사진 1장이 올 수 있다.
- seen에는 사진에 실제로 보이는 물품만 적는다: kind(can|pet|pack), orientation(standing=세워져 있음 | lying=옆으로 누워 있음), where(left|center|right).
  확실하지 않으면 적지 않는다. 아무것도 안 보이면 seen은 [].
- 사진만 보고 mission을 만들지 않는다. 물품 치우기는 사용자가 말했을 때만 mission이다."""
RULE_TURN = """
- 사용자가 물품을 찾아 보라고 했는데 사진에 안 보이면 turn(deg 60)을 고를 수 있다."""
RULE_SCENE = """
- 사용자가 앞에 무엇이 있는지 물으면 action은 none이고, reply에 사진에 보이는 것을 짧게 말한다."""
RULE_TAIL = """
출력 JSON에는 "seen": [{"kind": "...", "orientation": "...", "where": "..."}] 칸을 꼭 넣는다."""
PHOTO_RULES = RULE_HEAD + RULE_TURN + RULE_SCENE + RULE_TAIL   # 평가(eval_vla_photo, prereg 310b14ae)에 쓴 글 그대로


def photo_rules(turn, scene):
    return RULE_HEAD + (RULE_TURN if turn else '') + (RULE_SCENE if scene else '') + RULE_TAIL


def parse_snap(out):
    """→ (jpeg bytes, age, size) 또는 (None, 이유, None)."""
    out = out or ''
    m = re.search(r'^JPEG ([A-Za-z0-9+/=]+)$', out, re.M)
    ag = re.search(r'^AGE (-?\d+\.\d+)$', out, re.M)
    sz = re.search(r'^SIZE (\d+) (\d+)$', out, re.M)
    if not (m and ag):
        why = 'NO_IMAGE' if 'NO_IMAGE' in out else ('STALE_IMAGE' if 'STALE_IMAGE' in out else '사진 출력 없음')
        return None, why, None
    age = float(ag.group(1))
    if not -0.5 <= age <= 1.0:
        return None, f'사진 나이 {age:.3f} s', None
    try:
        jpg = base64.b64decode(m.group(1), validate=True)
    except Exception:  # noqa: BLE001
        return None, 'base64 오류', None
    if jpg[:2] != b'\xff\xd8':
        return None, 'JPEG 아님', None
    return jpg, age, (int(sz.group(1)), int(sz.group(2))) if sz else None


def clean_seen(plan):
    out = []
    for s in plan.get('seen') or []:
        if isinstance(s, dict) and s.get('kind') in KINDS and s.get('orientation') in ('standing', 'lying'):
            out.append(dict(kind=s['kind'], orientation=s['orientation'], where=s.get('where')))
    return out


def gate_on(path=GATE):
    """평가 문턱 통과 기록이 있을 때만 True(없거나 못 읽으면 False, fail-closed)."""
    try:
        g = json.loads(pathlib.Path(path).read_text())
        return g.get('ori_from_photo') is True
    except Exception:  # noqa: BLE001
        return False


def said_turn(text):
    return L.has_any(text or '', TURN_WORDS)


class VLA:
    def __init__(self, snap_reader, chat, read, talk_dir, gate=None, photo_turn=False, photo_scene=False):
        self.snap_reader, self.chat, self.read = snap_reader, chat, read
        self.photo_turn, self.photo_scene = photo_turn, photo_scene
        self.talk_dir = pathlib.Path(talk_dir)
        self.gate = gate_on() if gate is None else gate
        self.last = dict(text='', seen=[], photo=None, age=None, why=None)
        self.n = 0
        self._vf = None
        self.use_photo = bool(self.gate or photo_turn or photo_scene)

    def vlog(self, rec):
        if self._vf is None:
            self._vf = open(self.talk_dir / 'vla.jsonl', 'a', buffering=1)
        self._vf.write(json.dumps(dict(t=round(time.time(), 2), **rec), ensure_ascii=False) + '\n')

    def photo(self):
        try:
            jpg, age, size = parse_snap(self.snap_reader())
        except Exception as e:  # noqa: BLE001
            jpg, age, size = None, f'사진 읽기 실패({e})', None
        if jpg is None:
            return None, None, age
        self.n += 1
        d = self.talk_dir / 'photos'
        d.mkdir(exist_ok=True)
        p = d / f'{self.n:03d}_{time.strftime("%H%M%S")}.jpg'
        p.write_bytes(jpg)
        return jpg, p, age

    def llm(self, messages):
        """llm_mission.main이 부르는 함수: 마지막 사용자 말에만 사진을 붙여 gemma4에 보냄(앞 대화엔 사진 없음)."""
        text = messages[-1].get('content', '') if messages and messages[-1].get('role') == 'user' else ''
        jpg, path, age = self.photo() if self.use_photo else (None, None, '사진 기능 모두 꺼짐')
        msgs = [dict(m) for m in messages]
        if jpg is not None:
            msgs[-1]['images'] = [base64.b64encode(jpg).decode()]
            print(f'  [사진] {path.name} (나이 {age:.2f} s)')
        else:
            print(f'  [사진 없음: {age}] — 말만 보고 고름')
        raw = self.chat(msgs)
        try:
            plan = json.loads(raw)
        except Exception:  # noqa: BLE001
            plan = {}
        seen = clean_seen(plan) if isinstance(plan, dict) and jpg is not None else []
        self.last = dict(text=text, seen=seen, photo=str(path) if path else None, age=age if jpg is not None else None,
                         why=None if jpg is not None else age)
        rec = dict(event='vla_pick', user=text, action=plan.get('action') if isinstance(plan, dict) else None,
                   seen=seen, photo=self.last['photo'], photo_age=self.last['age'], photo_missing=self.last['why'])
        self.vlog(rec)
        if seen:
            print('  [사진에서 봄] ' + ', '.join(f'{L.KIND_NAME[s["kind"]]} {"세움" if s["orientation"] == "standing" else "누움"}'
                                              f'({s.get("where") or "?"})' for s in seen))
        return raw

    def clean_items(self, orig):
        def f(plan, text):
            items, why = orig(plan, text)
            if items is None or not self.gate:
                return items, why
            for it in items:
                if it['ori'] is None:
                    same = [s for s in self.last['seen'] if s['kind'] == it['kind']]
                    if len(same) == 1:
                        it['ori'] = same[0]['orientation']
                        word = '서 있는' if it['ori'] == 'standing' else '누워 있는'
                        print(f'로봇> 사진에서 {word} {L.KIND_NAME[it["kind"]]}을(를) 봤어요 — {"세운" if it["ori"] == "standing" else "누운"} 것으로 할게요.')
                        self.vlog(dict(event='ori_from_photo', kind=it['kind'], ori=it['ori'], photo=self.last['photo']))
            return items, why
        return f

    def do_legs(self, orig):
        def f(robot, legs, log, label):
            if label == '회전' and self.last['photo'] and not said_turn(self.last['text']):
                q = f'사진을 보고 고른 행동: 제자리 {legs[0][1]:+g}° 회전할까요? (Y/n) '
                ans = self.read(f'로봇> {q}\n나> ').strip().lower()
                ok = ans in ('', 'y', 'yes', '네', '응', 'ㅇ')
                self.vlog(dict(event='photo_turn_confirm', legs=legs, answer=ans, ok=ok, photo=self.last['photo']))
                log(dict(event='photo_turn_confirm', answer=ans, ok=ok))
                if not ok:
                    print('  (회전 안 함)')
                    return 2
            return orig(robot, legs, log, label)
        return f


def ollama_chat(messages):
    body = dict(model='gemma4:e4b', stream=False, format='json', think=False, keep_alive='2h', options=dict(temperature=0), messages=messages)
    import urllib.request
    req = urllib.request.Request('http://127.0.0.1:11434/api/chat', json.dumps(body).encode(), {'Content-Type': 'application/json'})
    with urllib.request.urlopen(req, timeout=120) as r:
        return json.loads(r.read())['message']['content']


def main(argv=None, chat=ollama_chat, snap_reader=None, read=input, robot=None, run_mission_main=None, talk_dir=None, gate=None,
         mission_rc=None, mission_end=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    if '--voice' in argv:
        print('vla_skill은 키보드만 받습니다(--voice 빼고 실행).'); return 2
    pi = M.PI_DEFAULT
    for i, x in enumerate(argv):
        if x == '--pi' and i + 1 < len(argv):
            pi = argv[i + 1]
    talk_dir = pathlib.Path(talk_dir) if talk_dir else TALK_ROOT / time.strftime('%Y%m%dT%H%M%S')
    snap_reader = snap_reader or M.ssh_reader(pi, SNAP_CMD)
    photo_turn, photo_scene = '--photo-turn' in argv, '--photo-scene' in argv
    argv = [x for x in argv if x not in ('--photo-turn', '--photo-scene')]
    v = VLA(snap_reader, chat, read, talk_dir, gate=gate, photo_turn=photo_turn, photo_scene=photo_scene)
    print(f'[VLA-SKILL] 사진 자세 채우기: {"켬(평가 문턱 통과)" if v.gate else "끔(평가 문턱 못 넘음 → 자세는 물어봄)"}, '
          f'사진 보고 고른 회전: {"켬(Y/n)" if photo_turn else "끔"}, 사진 장면 답하기: {"켬" if photo_scene else "끔"}'
          + ('' if v.use_photo else ' → 사진 안 붙임(llm_mission과 같음)'))
    saved = (L.SYSTEM, L.clean_items, L.do_legs, L.do_goto)
    L.SYSTEM = saved[0] + (photo_rules(photo_turn, photo_scene) if v.use_photo else '')
    L.clean_items = v.clean_items(saved[1])
    L.do_legs = v.do_legs(saved[2])
    try:
        kw = dict(llm=v.llm, read=read, robot=robot, run_mission_main=run_mission_main, talk_dir=talk_dir)
        if mission_rc is not None:
            kw['mission_rc'] = mission_rc
        if mission_end is not None:
            kw['mission_end'] = mission_end
        return L.main(argv, **kw)
    finally:
        L.SYSTEM, L.clean_items, L.do_legs, L.do_goto = saved
        if v._vf:
            v._vf.close()


if __name__ == '__main__':
    sys.exit(main())
