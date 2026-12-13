#!/usr/bin/env python3
"""VLA-SKILL-V2(12-13, 「VLA 261211 2 - 교사학습」): 카메라 → YOLO가 본 것(글) → 언어 모델(gemma4:e4b, 글만)이 행동 고르기 → 승인된 계산 경로 실행.

사용자 12-13 "발제에서 원하는 방식은 넣는거아니야? 그렇게 해" (V1: VLM이 사진 직접 보기 → 종류 .35·자세 .317로 불통과).
- 사용자 말마다 Pi 컬러 1장(구독만, 나이 ≤ 1 s, V1과 같은 SNAP_CMD) → PC YOLO-ITEM-01(yolo_see.py, τ .62, CPU)
  → '[카메라 인식(YOLO): …]' 한 줄을 사용자 말 앞에 붙임. VLM에 사진은 안 붙임.
- seen은 코드가 YOLO 결과로 만듦(VLM 답의 seen은 버림).
- 자세 = YOLO 상자 세로/가로 비율, 종류별 기준(원주 train에서만 정함) ± BAND는 '모름'(→ 묻기).
- 기능(기본값은 평가·사용자 결정 뒤 정함, 지금은 모두 꺼짐):
  --ori(자세 채우기: gate 파일 ori_from_yolo=true일 때만 실제로 켜짐), --scene(인식 줄로 장면 답하기), --find-turn(말한 종류가 안 보이면 turn, 실행 전 Y/n).
  셋 다 꺼지면 사진·YOLO 안 씀(= llm_mission과 같음).
- 실행 경로·안전 장치는 llm_mission 그대로(공유 파일 수정 0, Pi 설치 0). 기록 artifacts/vla_skill_v2/<시각>/(talk.jsonl·vla.jsonl·photos).
사용: python3 vla_skill_v2.py [--ori] [--scene] [--find-turn] [--no-first-view] [첫 말]
"""
import json, pathlib, re, subprocess, sys, time

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import vla_skill as V1
import snap_keep as SK  # noqa: E402
import ori_geom as OG  # noqa: E402

L, M = V1.L, V1.M
ROOT = V1.ROOT
TALK_ROOT = ROOT / 'artifacts/vla_skill_v2'
GATE = ROOT / 'artifacts/vla_skill_v2/eval/gate.json'
YOLO_PY = pathlib.Path.home() / 'yolo-venv/bin/python'
ITEM_KIND = {'coke250': 'can', 'pokeball_soda220_label': 'pet', 'pokeball_soda220_nolabel': 'pet',
             'chocoemong190_choco': 'pack', 'chocoemong190_matcha': 'pack'}
ITEM_NAME = {'coke250': '콜라 캔', 'pokeball_soda220_label': '라벨 있는 페트병', 'pokeball_soda220_nolabel': '라벨 없는 페트병',
             'chocoemong190_choco': '초코에몽(초코)', 'chocoemong190_matcha': '초코에몽(말차)'}
# 원주 index_v1c_360 train에서만 정한 기준(세로/가로, 세움·누움 균형 정답 최대) — 평가 전 고정.
# 운영처럼 YOLO 상자로 정함(train 칸마다 40장 seed 2, artifacts/vla_skill_v2/fit_train_yolo.json 12754e0e·fit_ori.py).
# (처음엔 사용자 검토 상자로 1.68/1.91/1.42를 정했으나 YOLO 상자와 비율이 달라 평가 전에 바꿈 — 설계서·Lv3에 기록)
ORI_T = {'coke250': 1.74, 'pokeball_soda220_label': 1.80, 'chocoemong190_choco': 1.45}
BAND = 0.10   # Claude 제안값: 기준 ± .10은 '모름'
EDGE = 4      # Claude 제안값(Lv3 V2 조건 1): 상자가 화면 가장자리 4 px 안에 닿으면 잘려 비율이 왜곡 → '모름'

RULES = """
카메라 규칙(VLA-SKILL-V2): 사용자 말 앞에 '[카메라 인식(YOLO): …]' 줄이 붙을 수 있다. 로봇 손목 카메라로 지금 본 것이며 정확하다.
- 보이는 물품·자세는 이 줄만 믿는다. 줄에 없는 물품을 있다고 하지 않는다.
- 사진(줄)만 보고 mission을 만들지 않는다. 물품 치우기는 사용자가 말했을 때만 mission이다."""
RULE_SCENE = """
- 사용자가 앞에 무엇이 있는지 물으면 action은 none이고, reply에 인식 줄 내용을 짧게 말한다.
- 인식 줄에 '잘려서 확실하지 않음'이 있으면 그 물품이라고 단정하지 말고 화면 끝에 잘려 확실하지 않다고 말한다."""
RULE_TURN = """
- 사용자가 어떤 물품을 찾아 보라고 했는데 인식 줄에 그 물품이 없으면 turn(deg 60)을 고를 수 있다."""


def orientation(item, box, w=640, h=360):
    """→ 'standing' | 'lying' | None(모름·기준 없는 종류·가장자리에 닿은 상자)."""
    t = ORI_T.get(item)
    if t is None or not box or box[2] <= 0:
        return None
    if box[0] <= EDGE or box[1] <= EDGE or box[0] + box[2] >= w - EDGE or box[1] + box[3] >= h - EDGE:
        return None
    r = box[3] / box[2]
    return 'standing' if r >= t + BAND else 'lying' if r <= t - BAND else None


# ORI-GEOM-01(12-13 7회차 사용자 "세운 페트병이 보인대. 페트는 맞지만 누워 있었어"): 카메라 쪽으로 누운 병은 상자가 길게 서 보여 비율로는 '세움'.
# 팔이 정면 자세일 때만 카메라 기하(ori_geom: 상자 아래 끝 = 바닥 닿은 점, 위 끝 높이로 세움/누움)로 정함. 정면 자세 아님·관절 모름이면 예전 비율.
# 정면 자세 raw 값 = 논리 FRONT[-.273, 1.11, −.808] + 영점 offsets[.0245, .6243, .0276], j1 front .7563(Pi ~/arm_poses.json, 사용자 확인 값).
FRONT_RAW = {'joint1': 0.7563, 'joint2': -0.2485, 'joint3': 1.7343, 'joint4': -0.7804}
FRONT_TOL = 0.06   # rad — Claude 제안값(12-13 7회차 사진 관절: 처짐 j2 .021·j3 .028, 수거함 보기 자세는 j4 −.20이라 빠짐)


def parse_joints(out):
    """snap 출력의 'JOINTS 이름=값 …' → dict 또는 None."""
    m = re.search(r'^JOINTS (.+)$', out or '', re.M)
    if not m:
        return None
    try:
        return {k: float(v) for k, v in (t.split('=') for t in m.group(1).split())}
    except ValueError:
        return None


def front_pose(joints):
    """→ True(정면 자세)·False(다른 자세)·None(관절 모름)."""
    if not joints or any(k not in joints for k in FRONT_RAW):
        return None
    return all(abs(joints[k] - v) <= FRONT_TOL for k, v in FRONT_RAW.items())


def cut_edge(box, w=640, h=360):
    """상자가 화면 끝(EDGE px 안)에 닿음 = 물체가 잘려 보임 (CUT-EDGE-01, 3회차 16:18 잘린 포켓볼 페트를 콜라로 말함)."""
    return bool(box) and (box[0] <= EDGE or box[1] <= EDGE or box[0] + box[2] >= w - EDGE or box[1] + box[3] >= h - EDGE)


def where(box, w):
    cx = box[0] + box[2] / 2
    return 'left' if cx < w / 3 else 'right' if cx > 2 * w / 3 else 'center'


def describe(res, joints=None):
    """YOLO 결과 → (seen 목록, 인식 줄). joints(사진 때 /joint_states raw)가 정면 자세면 자세는 카메라 기하(ORI-GEOM-01), 아니면 비율."""
    seen = []
    fp = front_pose(joints)
    for d in sorted(res.get('dets', []), key=lambda d: -d['conf']):
        if fp:
            o, grec = OG.orientation(d['item'], d['box'], res.get('w', 640), res.get('h', 360))
            if cut_edge(d['box'], res.get('w', 640), res.get('h', 360)):
                o = None
            by = 'geom'
        else:
            o, grec, by = orientation(d['item'], d['box'], res.get('w', 640), res.get('h', 360)), None, 'ratio'
        seen.append(dict(item=d['item'], kind=ITEM_KIND.get(d['item']), orientation=o, where=where(d['box'], res.get('w', 640)),
                         conf=d['conf'], cut=cut_edge(d['box'], res.get('w', 640), res.get('h', 360)), ratio=round(d['box'][3] / d['box'][2], 3) if d['box'][2] > 0 else None,
                         ori_by=by, front=fp, geom=grec))
    if not seen:
        return seen, '[카메라 인식(YOLO): 집을 물품 안 보임]'
    wk = {'left': '화면 왼쪽', 'center': '화면 가운데', 'right': '화면 오른쪽'}
    ok = {'standing': '세움', 'lying': '누움', None: '자세 모름'}
    ek = {'left': '화면 왼쪽 끝', 'center': '화면 위·아래 끝', 'right': '화면 오른쪽 끝'}
    parts = [f'{ek[s["where"]]}에 잘린 물체 — {ITEM_NAME.get(s["item"], s["item"])}일 수 있음(잘려서 확실하지 않음), 확신 {s["conf"]:.2f}'
             if s['cut'] else
             f'{ITEM_NAME.get(s["item"], s["item"])} — {ok[s["orientation"]]}, {wk[s["where"]]}, 확신 {s["conf"]:.2f}' for s in seen]
    return seen, '[카메라 인식(YOLO): ' + '; '.join(parts) + ']'


class YoloProc:
    def __init__(self, cmd=None):
        self.p = subprocess.Popen(cmd or [str(YOLO_PY), str(HERE / 'yolo_see.py')], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                  stderr=subprocess.DEVNULL, text=True, bufsize=1)
        first = json.loads(self.p.stdout.readline())
        assert first.get('ready'), first

    def __call__(self, path):
        self.p.stdin.write(str(path) + '\n'); self.p.stdin.flush()
        return json.loads(self.p.stdout.readline())

    def close(self):
        try:
            self.p.stdin.close(); self.p.wait(timeout=5)
        except Exception:  # noqa: BLE001
            self.p.kill()


def gate_on(path=GATE):
    try:
        return json.loads(pathlib.Path(path).read_text()).get('ori_from_yolo') is True
    except Exception:  # noqa: BLE001
        return False


class VLA2:
    def __init__(self, snap_reader, chat, read, talk_dir, yolo, ori=False, scene=False, find_turn=False, gate=None):
        self.snap_reader, self.chat, self.read, self.yolo = snap_reader, chat, read, yolo
        self.talk_dir = pathlib.Path(talk_dir)
        self.gate = gate_on() if gate is None else gate
        self.ori = ori and self.gate
        self.scene, self.find_turn = scene, find_turn
        self.use = bool(ori or scene or find_turn)
        self.last = dict(text='', seen=[], photo=None, line=None)
        self.n, self._vf = 0, None

    def vlog(self, rec):
        if self._vf is None:
            self._vf = open(self.talk_dir / 'vla.jsonl', 'a', buffering=1)
        self._vf.write(json.dumps(dict(t=round(time.time(), 2), **rec), ensure_ascii=False) + '\n')

    def perceive(self):
        t0 = time.time()
        self.times = {}
        joints = None
        try:
            raw = self.snap_reader()
            jpg, age, _ = V1.parse_snap(raw)
            joints = parse_joints(raw)   # ORI-GEOM-01
        except Exception as e:  # noqa: BLE001
            jpg, age = None, f'사진 읽기 실패({e})'
        self.times['snap_s'] = round(time.time() - t0, 2)   # Lv3: 말마다 받는 시간 기록
        self.times['snap_mode'] = getattr(self.snap_reader, 'mode', None)   # keep | once | None(시험·옛 방식)
        if jpg is None:
            return None, None, None, age
        self.n += 1
        d = self.talk_dir / 'photos'
        d.mkdir(exist_ok=True)
        p = d / f'{self.n:03d}_{time.strftime("%H%M%S")}.jpg'
        p.write_bytes(jpg)
        t1 = time.time()
        try:
            res = self.yolo(p)
        except Exception as e:  # noqa: BLE001
            return None, p, None, f'YOLO 실패({e})'
        if 'error' in res:
            return None, p, None, f'YOLO 실패({res["error"]})'
        self.times['yolo_s'] = round(time.time() - t1, 2)
        seen, line = describe(res, joints)
        self.times['front'] = front_pose(joints)   # ORI-GEOM-01 기록: 정면 자세면 자세는 기하 판정
        return seen, p, line, age

    def llm(self, messages):
        text = messages[-1].get('content', '') if messages and messages[-1].get('role') == 'user' else ''
        msgs = [dict(m) for m in messages]
        self.times = {}
        seen, path, line, age = self.perceive() if self.use else (None, None, None, '카메라 기능 모두 꺼짐')
        if line:
            msgs[-1]['content'] = line + '\n' + text
            print(f'  {line}  ({path.name}, 사진 나이 {age:.2f} s)')
        elif self.use:
            print(f'  [카메라 인식 없음: {age}] — 말만 보고 고름')
        raw = self.chat(msgs)
        try:
            plan = json.loads(raw)
        except Exception:  # noqa: BLE001
            plan = {}
        self.last = dict(text=text, seen=seen or [], photo=str(path) if path else None, line=line)
        self.vlog(dict(event='vla_pick', user=text, line=line, seen=seen, photo=self.last['photo'],
                       photo_age=age if line else None, missing=None if line else age,
                       action=plan.get('action') if isinstance(plan, dict) else None,
                       reply=plan.get('reply') if isinstance(plan, dict) else None, **self.times))   # Lv3 실물 조건 3: 장면 답 내용
        return raw

    def clean_items(self, orig):
        def f(plan, text):
            items, why = orig(plan, text)
            if items is None or not self.ori:
                return items, why
            for it in items:
                if it['ori'] is None:
                    same = [s for s in self.last['seen'] if s['kind'] == it['kind']]
                    if len(same) == 1 and same[0]['orientation'] in ('standing', 'lying'):
                        it['ori'] = same[0]['orientation']
                        word = '서 있는' if it['ori'] == 'standing' else '누워 있는'
                        print(f'로봇> 카메라로 {word} {L.KIND_NAME[it["kind"]]}을(를) 봤어요 — {"세운" if it["ori"] == "standing" else "누운"} 것으로 할게요.')
                        self.vlog(dict(event='ori_from_yolo', kind=it['kind'], ori=it['ori'], ratio=same[0]['ratio'], photo=self.last['photo']))
            return items, why
        return f

    def do_legs(self, orig):
        def f(robot, legs, log, label):
            if label == '회전' and self.last['line'] and not V1.said_turn(self.last['text']):
                q = f'카메라를 보고 고른 행동: 제자리 {legs[0][1]:+g}° 회전할까요? (Y/n) '
                ans = self.read(f'로봇> {q}\n나> ').strip().lower()
                ok = ans in ('', 'y', 'yes', '네', '응', 'ㅇ')
                self.vlog(dict(event='photo_turn_confirm', legs=legs, answer=ans, ok=ok, photo=self.last['photo']))
                log(dict(event='photo_turn_confirm', answer=ans, ok=ok))
                if not ok:
                    print('  (회전 안 함)')
                    return 2
            return orig(robot, legs, log, label)
        return f


def main(argv=None, chat=V1.ollama_chat, snap_reader=None, read=input, robot=None, run_mission_main=None, talk_dir=None, gate=None,
         yolo=None, mission_rc=None, mission_end=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    if '--voice' in argv:
        print('vla_skill_v2는 키보드만 받습니다(--voice 빼고 실행).'); return 2
    flags = {f: f in argv for f in ('--ori', '--scene', '--find-turn')}
    argv = [x for x in argv if x not in flags]
    pi = M.PI_DEFAULT
    for i, x in enumerate(argv):
        if x == '--pi' and i + 1 < len(argv):
            pi = argv[i + 1]
    talk_dir = pathlib.Path(talk_dir) if talk_dir else TALK_ROOT / time.strftime('%Y%m%dT%H%M%S')
    own_yolo = own_snap = None
    if yolo is None and any(flags.values()):
        own_yolo = yolo = YoloProc()
    if snap_reader is None and any(flags.values()):
        # SNAP-KEEP-01(Lv3 Q2 A안): Pi에 받기 프로세스 하나를 두고 요청 때만 1장 구독. 실패하면 지금 방식으로.
        print('[사진] Pi에 사진 받기 프로세스를 띄웁니다(평소 구독 0, 말할 때만 1장)…')
        own_snap = snap_reader = SK.KeepSnap(['ssh', '-o', 'ServerAliveInterval=5', '-o', 'ServerAliveCountMax=3', pi,
                                              SK.server_cmd(L.ENV)], fallback=M.ssh_reader(pi, V1.SNAP_CMD))
        if own_snap.mode == 'keep':
            print(f'[사진] 상주 받기 준비됨(Pi pid {own_snap.remote_pid})')
    v = VLA2(snap_reader or M.ssh_reader(pi, V1.SNAP_CMD), chat, read, talk_dir, yolo,
             ori=flags['--ori'], scene=flags['--scene'], find_turn=flags['--find-turn'], gate=gate)
    print(f'[VLA-SKILL-V2] 카메라(YOLO) → 언어 모델. 자세 채우기: {"켬" if v.ori else ("끔(평가 문턱 못 넘음)" if flags["--ori"] else "끔")}, '
          f'장면 답하기: {"켬" if v.scene else "끔"}, 찾기 회전: {"켬(Y/n)" if v.find_turn else "끔"}'
          + ('' if v.use else ' → 카메라 안 씀(llm_mission과 같음)'))
    saved = (L.SYSTEM, L.clean_items, L.do_legs)
    L.SYSTEM = saved[0] + ((RULES + (RULE_SCENE if v.scene else '') + (RULE_TURN if v.find_turn else '')) if v.use else '')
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
        L.SYSTEM, L.clean_items, L.do_legs = saved
        if v._vf:
            v._vf.close()
        if own_yolo:
            own_yolo.close()
        if own_snap:
            own_snap.close()


if __name__ == '__main__':
    sys.exit(main())
