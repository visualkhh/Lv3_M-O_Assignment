#!/usr/bin/env python3
"""LLM-MISSION-02(12-11, 「VLA 261211 4 - 미션」): 시연처럼 말로 로봇을 부린다.
사용자 말 → 로컬 gemma4(Ollama, 대화 기억) → 행동 하나 → 승인된 경로로 실행.

행동(사용자 12-11 "되묻게 하고 … 단순 이동 회전, 출발지점으로 이동, 처음보기 자리로 이동 등도 가능하게"):
- mission: 물품 목록(item:자세, 순서) → mission_run.main(['--items', …, '--run'(, '--first-view')]) 그대로.
  Pi SHA 대조·미션 태그 표·YOLO·기억 표·누운 물품 O4·헷갈림 거절·종료 코드 정책·물품 사이 Enter/q가 미션과 같다.
- 되묻기: LLM 답과 상관없이 코드가 빈칸을 채울 때까지 묻는다(fail-closed).
  · 자세: 사용자 말에 자세 낱말(서 있/세워/누워/쓰러… )이 하나도 없으면 모든 물품, 있으면 LLM이 null로 둔 물품.
  · 페트병 라벨(있음/없음)·초코에몽 맛(초코/말차): 말에 '라벨'·맛 낱말이 없으면 묻는다. 라벨 없음은 투명이라 깊이 후보가 안 생겨
    "못 한다"고 알리고 그 물품만 뺀다(사용자 "필요없지만 그래도 되묻게"). 말차는 12-13부터 함(MATCHA-ON-01).
  · 답을 못 알아들으면 다시 묻고, '취소'면 그 미션을 하지 않는다.
- turn / move: Pi search_spin --turn / --move(처음 보기 자리 이동과 같은 승인 명령, 앞 라이다·손목 깊이 띠·뒤 띠·SLIP 검사 그대로).
  turn −360~360°(0 아님), move −1.0~1.5 m(0 아님) — 예전 llm_pick_item_test와 같은 범위.
- goto_start / goto_view: Pi /odom(launch 원점 = 출발 ▶, ROAM-02 경기장과 같은 가정)을 1번 읽어
  회전 → 직진 → 회전(--turn·--move 같은 명령)으로 간다. 출발 ▶ = odom (0, 0, 0°),
  처음 보기 자리 = mission_run FIRST_VIEW(31°로 .583 m, 방향 0°). 직진은 1.5 m씩 나눈다.
  odom 회전 과대(실측 4.6~5.8 %) 때문에 미션 뒤에는 수 cm~수십 cm 어긋날 수 있다(경기장 기억과 같은 오차).
- 각 이동 전 Pi SHA 대조(mission_run.pi_state). 0이 아닌 종료면 남은 다리는 하지 않는다.
- FIRSTVIEW-ON-02(12-13 10회차 다시 뒤, 사용자 "처음 보기를 없앤 버전에선 찾는걸 못하던데"): 다시 기본 켬, 끄려면 --no-first-view.
  처음 보기 우회 끝 판정(B)을 고쳤고, 처음 보기가 실패해도 빈손이면 미션은 그 자리에서 계속한다(mission_run).
- (옛) FIRSTVIEW-OFF-01(12-13 10회차, 사용자 "처음보기 자리를 뺄까?"→"둘 다 준비"): 기본은 처음 보기 안 함(미션 전 '수거함을 먼저' 이동도 안 함).
  처음 보기 길 끝(31°·.583 m)이 수거 3 바로 앞이라 9·10회차 모두 거기 놓인 물품에 막혀 미션이 멈췄다. 수거함은 집은 뒤 --bin 회전 찾기로 찾는다.
  켜려면 --first-view. "처음 보기 자리로 가"(goto_view)는 그대로 된다.
- 처음 보기 자리(--first-view)는 이 대화에서 로봇이 아직 안 움직였을 때 첫 미션에만 붙인다.
  이동·회전·미션(움직이기 전 거부 2 제외)을 한 뒤에는 붙이지 않는다. 처음 보기 자리로 가려면 "처음 보기 자리로 가".
- 사용자 12-08: 실행 전 Y/n 없음. 사용자 12-10: LLM은 실제 구동 때만(시험은 가짜 LLM·가짜 Pi).
- 든 채 이동 금지(Lv3 LLM-MISSION-02 (a)): 직전 미션이 물품을 든 채일 수 있는 종료(HELD_RC: 4·5·9·13·15·130·255와
  STOP_NOTES에 '든 채'·'그리퍼에 물품'이 있는 코드, 종료 코드를 못 읽으면 든 채로 봄. 5는 운반 중 회전 막힘도 같은 코드라 넣음)로 끝났으면 turn·move·goto 전에
  "그리퍼가 비었나요?"를 묻고, '비었다'는 답이 있어야 움직인다. 대화 중 "그리퍼 비었어"라고 말해도 풀린다.
- 후진(Lv3 (b)): 범위 −1.0 m 그대로, 실행 전 '후진은 라이다 뒤 띠만 봄, 낮은 물품은 못 봄' 한 줄(Y/n 없음).
- 대화·행동·종료 코드는 artifacts/llm_mission/<시각>/talk.jsonl에 남긴다.
사용: python3 llm_mission.py [--no-first-view] [첫 말]   (처음 보기는 기본 켬, --first-view는 예전 옵션·기본과 같음)   (끝내기: q 또는 Ctrl+D)
"""
import argparse, json, math, os, pathlib, re, shlex, sys, time, urllib.request

MISSION_DIR = pathlib.Path(__file__).resolve().parent   # 공유 lessons/13-react/mission_run_v2(승인 mission_run.py와 같은 폴더, Lv3 LLM-MISSION-01)
assert (MISSION_DIR / 'mission_run.py').is_file(), 'mission_run.py 옆에서만 실행'
sys.path.insert(0, str(MISSION_DIR))
import mission_run as M  # noqa: E402

TALK_ROOT = M.ROOT / 'artifacts/llm_mission'
OK_ITEMS = {'coke250': '콜라 250ml 캔', 'pokeball_soda220_label': '포켓볼 소다 220ml 페트병(라벨 있음)',
            'chocoemong190_choco': '초코에몽 190ml 우유팩(초코)',
            'chocoemong190_matcha': '초코에몽 190ml 우유팩(말차)'}   # MATCHA-ON-01(12-13 사용자 "말차맛도 있어야지. 사진찍고 학습도 했잖아"): YOLO 5종 학습(말차 val 재현율 1.0)
NO_ITEMS = {'pokeball_soda220_nolabel': '라벨 없는 페트병'}   # 투명이라 깊이로 후보를 못 만듦(PET_TRANSPARENT_DESIGN §3-3) → 못 함
assert set(OK_ITEMS) | set(NO_ITEMS) <= set(M.ITEMS)
KIND = {'pet': ('pokeball_soda220_label', 'pokeball_soda220_nolabel'), 'pack': ('chocoemong190_choco', 'chocoemong190_matcha'),
        'can': ('coke250',)}
KIND_NAME = {'pet': '페트병', 'pack': '초코에몽', 'can': '콜라'}
TURN_LIM, MOVE_LIM, LEG_MAX = (-360.0, 360.0), (-1.0, 1.5), 1.5
ARRIVE_M, ARRIVE_DEG = 0.05, 3.0
GOTO_MAX_LEGS = 32   # Codex 제안: 우회 뒤 재계산 반복의 유한 상한. 넘으면 종료 10, 새 이동 없음

SYSTEM = """너는 재활용 수거 로봇의 대화형 계획기다. 한국어로 짧게 대답한다.
경기장 바닥의 쓰레기를 주워 종류별 수거함(캔·페트·종이팩)에 넣는다. 물품 종류 kind:
- can = 콜라 캔(캔·깡통·콜라)
- pet = 포켓볼 소다 페트병(페트병·플라스틱 병·병·음료수 병). variant는 label(라벨 있음) 또는 nolabel(라벨 없음)
- pack = 초코에몽 우유팩(우유팩·종이팩·팩·초코에몽). variant는 choco(초코맛) 또는 matcha(말차맛)
"주워·버려·치워·갖다 버려·수거해"처럼 물품을 치우라는 말은 종류가 하나라도 있으면 mission이다.
행동 action:
- mission: 물품 치우기. 사용자가 말한 순서대로 items를 채운다. "다 치워", "전부"면 pet, pack, can 순서로 세 개.
- turn: 제자리 회전. deg에 각도(왼쪽 +, 오른쪽 −). 예: 오른쪽 90도 → -90, 뒤로 돌아 → 180.
- move: 직진. m에 거리(앞 +, 뒤 −, 미터). 예: 앞으로 40cm → 0.4.
- goto_start: 출발 지점(처음 놓은 자리)으로 돌아가기.
- goto_view: 처음 보기 자리(수거함 세 개가 보이는 자리)로 가기.
- arm_home: 팔을 정면 자세로 되돌리기(멈춘 뒤 팔이 뻗어 있을 때. 예: "팔 정면으로", "팔 원래대로", "팔 돌려놔"). 바퀴는 안 움직임.
- none: 대화만(인사·질문·애매할 때·못 하는 일).
items 각 항목: kind, variant(사용자가 라벨·맛을 말했을 때만, 아니면 null), orientation(사용자가 서 있다/누워 있다고 말했을 때만
standing 또는 lying, 말하지 않았으면 null). 추측해서 채우지 않는다.
반드시 JSON 한 줄만 출력:
{"reply": "<사용자에게 할 말>", "action": "mission|turn|move|goto_start|goto_view|arm_home|none",
 "items": [{"kind": "can|pet|pack", "variant": "label|nolabel|choco|matcha|null", "orientation": "standing|lying|null"}],
 "deg": <숫자 또는 null>, "m": <숫자 또는 null>}
mission이 아니면 items는 []."""

ARM_HOME_WORDS = ('정면', '되돌', '돌려놔', '돌려 놔', '원래', '원위치', '제자리로', '복귀')   # ROT-BLOCK-02 D3: '팔'과 함께면 LLM 답과 상관없이 arm_home


def arm_home_said(text):
    """ROT-BLOCK-02 D3: '팔' + 되돌리기 말이면 True(LLM이 '돌려'를 바퀴 회전으로 받는 일을 막음)."""
    return '팔' in (text or '') and has_any(text, ARM_HOME_WORDS)


ORI_WORDS = {'lying': ('누워', '누운', '눕', '쓰러', '넘어져', '넘어진', '옆으로'),
             'standing': ('서 있', '서있', '세워', '세운', '서 있는', '똑바로', '선 채')}
CANCEL = ('취소', '그만', '안 해', '안해', 'q')


def has_any(text, words):
    return any(w in text for w in words)


def said_ori(text):
    return has_any(text, ORI_WORDS['lying'] + ORI_WORDS['standing'])


def said_variant(kind, text):
    if kind == 'pet':
        return '라벨' in text
    if kind == 'pack':
        t = text.replace('초코에몽', '')
        return has_any(t, ('초코', '말차', '녹차'))
    return True


def parse_ori(ans):
    ly, st = has_any(ans, ORI_WORDS['lying'] + ('누',)), has_any(ans, ORI_WORDS['standing'] + ('서', '세'))
    return 'lying' if ly and not st else 'standing' if st and not ly else None


def parse_variant(kind, ans):
    if kind == 'pet':
        no, yes = has_any(ans, ('없',)), has_any(ans, ('있',))
        return 'nolabel' if no and not yes else 'label' if yes and not no else None
    if kind == 'pack':
        m, c = has_any(ans, ('말차', '녹차')), has_any(ans.replace('초코에몽', ''), ('초코',))
        return 'matcha' if m and not c else 'choco' if c and not m else None
    return None


def item_key(kind, variant):
    if kind == 'can':
        return 'coke250'
    return {('pet', 'label'): 'pokeball_soda220_label', ('pet', 'nolabel'): 'pokeball_soda220_nolabel',
            ('pack', 'choco'): 'chocoemong190_choco', ('pack', 'matcha'): 'chocoemong190_matcha'}.get((kind, variant))


def clean_items(plan, text):
    """LLM items → [{kind, variant|None, ori|None}] 또는 (None, 이유). 사용자 말에 근거 없는 값은 None으로 지워 되묻게 함."""
    items = plan.get('items')
    if not isinstance(items, list) or not items:
        return None, '물품 없음 → 실행 안 함'
    out, seen = [], set()
    any_ori = said_ori(text)
    for it in items:
        if not isinstance(it, dict) or it.get('kind') not in KIND:
            return None, f'목록 밖 답({it}) → 실행 안 함'
        k = it['kind']
        if k in seen:
            return None, '같은 물품이 두 번 → 실행 안 함'
        seen.add(k)
        v = it.get('variant')
        v = v if (k != 'can' and said_variant(k, text) and v in {'pet': ('label', 'nolabel'), 'pack': ('choco', 'matcha')}[k]) else None
        o = it.get('orientation')
        o = o if (any_ori and o in ('standing', 'lying')) else None
        out.append(dict(kind=k, variant=v, ori=o))
    return out, 'ok'


def fill_slots(items, read, say):
    """빈칸을 하나씩 물어 채움(물품마다 라벨·맛 → 자세). → (item:ori 목록, 뺀 물품 이름들) 또는 None(취소·Ctrl+D·Ctrl+C)."""
    try:
        return _fill_slots(items, read, say)
    except (EOFError, KeyboardInterrupt):
        print()
        return None


def _fill_slots(items, read, say):
    keep, dropped = [], []
    for it in items:
        k, name = it['kind'], KIND_NAME[it['kind']]
        if k != 'can' and it['variant'] is None:
            q = f'{name}에 라벨이 있나요, 없나요? ' if k == 'pet' else f'{name}은 무슨 맛인가요(초코/말차)? '
            while it['variant'] is None:
                ans = read(f'로봇> {q}\n나> ').strip()
                say(dict(ask=q, answer=ans))
                if has_any(ans, CANCEL):
                    return None
                it['variant'] = parse_variant(k, ans)
                if it['variant'] is None:
                    print('로봇> 잘 못 알아들었어요. 다시 말해 주세요.')
        key = item_key(k, it['variant'])
        if key in NO_ITEMS:
            print(f'로봇> {NO_ITEMS[key]}는 아직 알아보지 못해서 못 집어요. 그 물품은 빼고 할게요.')
            dropped.append(NO_ITEMS[key]); continue
        if it['ori'] is None:
            q = f'{name}은 서 있나요, 누워 있나요? '
            while it['ori'] is None:
                ans = read(f'로봇> {q}\n나> ').strip()
                say(dict(ask=q, answer=ans))
                if has_any(ans, CANCEL):
                    return None
                it['ori'] = parse_ori(ans)
                if it['ori'] is None:
                    print('로봇> 잘 못 알아들었어요. "서 있어" 또는 "누워 있어"로 말해 주세요.')
        keep.append(f'{key}:{it["ori"]}')
    return keep, dropped


def wrap_angle(d):
    d = (d + 180.0) % 360.0 - 180.0
    return 180.0 if d == -180.0 else d


def legs_to(pose, goal):
    """(x, y, yaw rad) → goal (x, y, yaw rad): [('turn', deg) | ('move', m) …]. 가까우면 건너뜀."""
    x, y, th = pose
    gx, gy, gth = goal
    d = math.hypot(gx - x, gy - y)
    out, head = [], th
    if d > ARRIVE_M:
        bear = math.atan2(gy - y, gx - x)
        t = wrap_angle(math.degrees(bear - th))
        if abs(t) > ARRIVE_DEG:
            out.append(('turn', round(t, 1)))
        head = bear
        n = math.ceil(d / LEG_MAX)
        out += [('move', round(d / n, 3))] * n
    t = wrap_angle(math.degrees(gth - head))
    if abs(t) > ARRIVE_DEG:
        out.append(('turn', round(t, 1)))
    return out


def view_goal(start=(0.0, 0.0, 0.0)):
    """처음 보기 자리(odom) = 출발 ▶ odom start에서 FIRST_VIEW(31°·.583 m) + 출발 방향 FIRST_VIEW_FWD(FIRSTVIEW-FWD-01), 방향은 출발 방향."""
    t, d = math.radians(M.FIRST_VIEW['turn1_deg']), M.FIRST_VIEW['move_m']
    f = getattr(M, 'FIRST_VIEW_FWD', 0.0) or 0.0
    sx, sy, sth = start
    return (sx + d * math.cos(sth + t) + f * math.cos(sth), sy + d * math.sin(sth + t) + f * math.sin(sth), sth)


# 12-11 18시 Lv3 ROAM odom 원점: 실물 첫 LLM 미션에서 launch odom 원점 ≠ 출발 ▶(itemlowobs_2612111754.json odom (1.371, −1.338, −.99)).
# START-ODOM-01((1) (a)~(c)): 대화 시작 때 "로봇이 출발 ▶에 있나요?" → 그 순간 /odom(1 s 안) = 출발 odom. 없으면(못 읽음·▶ 아님·저장값 없음)
# 미션은 --no-mem, 출발 지점·처음 보기 자리 이동은 막음(fail-closed). 있으면 미션에 --start-odom, 이동 목표는 이 값 기준.
ENV = 'source ~/p3_capture_runtime_v13l/capture_env_v2t.bash'
assert M.BASE.startswith(ENV + ' && ')
POSE_PY = r"""import math, os, sys, time, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
rclpy.init(); n = Node('llm_mission_pose_once'); r = []
n.create_subscription(Odometry, '/odom', r.append, qos_profile_sensor_data)
t = time.time()
while not r and time.time() - t < 5.0:
    rclpy.spin_once(n, timeout_sec=0.2)
if not r:
    print('NO_ODOM'); sys.exit(3)
m = r[-1]
age = time.time() - (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
if not -0.5 <= age <= 1.0:
    print('STALE_ODOM'); sys.exit(3)
p = m.pose.pose; q = p.orientation
print('LAUNCH ' + open(os.path.expanduser('~/p3_demo_search/photos/CURRENT')).read().strip())
print('AGE %.3f' % age)
print('POSE %.4f %.4f %.5f' % (p.position.x, p.position.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))))
"""
POSE_CMD = ENV + ' && python3 -c ' + shlex.quote(POSE_PY)   # 구독 1번만(발행 0) — 읽기 전용
_POSE_RE = re.compile(r'^POSE (-?\d+\.\d+) (-?\d+\.\d+) (-?\d+\.\d+)$', re.M)


def parse_pose(out):
    m = _POSE_RE.findall(out or '')
    return tuple(float(v) for v in m[-1]) if m else None


class Robot:
    """Pi 쪽 실행(주입 가능 — 시험은 가짜)."""
    def __init__(self, pi, runner=None, state_reader=None, pose_reader=None):
        self.pi = pi
        self.fresh_start, self.so = False, None   # START-ZONE-01 Lv3 A1: ▶ 확인 직후(그 뒤 로봇 명령 없음)
        self.runner = runner or M.ssh_runner(pi)
        self.state_reader = state_reader or M.ssh_reader(pi, M.PI_STATE_CMD)
        self.pose_reader = pose_reader or M.ssh_reader(pi, 'bash -lc ' + shlex.quote(POSE_CMD))   # search_spin 실행과 같은 login 셸 환경

    def check(self):
        ok, _, note = M.pi_state(self.state_reader)
        return ok, note

    def pose(self):
        try:
            raw = self.pose_reader()
            pose, age, launch = M.parse_start(raw)
            if age is None or not -0.5 <= age <= 1.0 or launch is None:
                return None
            if getattr(self, 'start_launch', None) is not None and launch != self.start_launch:
                return None
            return pose
        except Exception:      # noqa: BLE001 — 못 읽으면 None(이동 안 함)
            return None

    def start_odom(self, ask):
        rows = []
        result = M.get_start_odom(M.ssh_reader(self.pi, M.START_CMD), ask, log=rows.append)
        self.start_launch = rows[-1].get('launch') if rows else None
        self.so = result[0]
        self.fresh_start = bool(result[0] is not None and rows and rows[-1].get('at_start'))
        return result

    def take_fresh(self):
        """START-ZONE-01 Lv3 A1: ▶ 확인 직후 첫 로봇 명령이면 True(한 번만) — 그 명령만 출발 구역을 새로 계산(--start-here)."""
        f, self.fresh_start = self.fresh_start and self.so is not None, False
        return f

    def home(self):
        """ROT-BLOCK-02 D3: 팔만 정면으로(search_spin --home --home-need-open, 바퀴 0). → (명령, 종료 코드)."""
        cmd = f'{M.BASE} --home --home-need-open'
        try:
            res = self.runner(cmd, capture=True)
            rc = res[0] if isinstance(res, tuple) else res
        except KeyboardInterrupt:
            rc = 130
        return cmd, rc

    def leg(self, kind, val, move_alt=None):
        cmd = f'{M.BASE} --{kind} {val:g}'
        if kind == 'move' and val > 0 and move_alt is not None:
            cmd += f' --move-alt {move_alt:g}'
        if self.take_fresh():   # START-ZONE-01 Lv3 A1: ▶ 확인 직후 첫 명령이 이동이면 여기서 출발 구역을 계산해 지도에 저장
            cmd += f' --start-odom={M.fmt_start(self.so)} --start-here'
        try:
            res = self.runner(cmd, capture=True)
            rc, out = res if isinstance(res, tuple) else (res, '')
        except KeyboardInterrupt:
            rc, out = 130, ''
        return cmd, rc, M.parse_first_view_out(out)


def do_legs(robot, legs, log, label):
    """→ 종료 코드(0 = 다 감). 첫 0 아닌 코드에서 멈춤(남은 다리 안 함)."""
    ok, note = robot.check()
    if not ok:
        print(f'  움직이지 않음: {note}'); log(dict(event='motion_refused', label=label, note=note)); return 2
    for kind, val in legs:
        cmd, rc, got = robot.leg(kind, val)
        log(dict(event='leg', label=label, cmd=cmd, rc=rc, **got))
        if rc != 0:
            print(f'  {label} 중 종료 {rc}: {M.STOP_NOTES.get(rc, "ssh 끊김" if rc == 255 else "모르는 코드")} — 남은 이동 안 함')
            return rc
    return 0


def do_goto(robot, goal, log, label):
    """매 다리 뒤 실제 odom으로 남은 목표 재계산. goto_view 우회 때만 .30m 근처 도착을 허용한다.
    출발 복귀는 정확 목표(.05m) 유지. 데이터 실패·Pi 거절·0 아닌 종료는 뒤 다리 없이 끝난다.
    """
    ok, note = robot.check()
    if not ok:
        print(f'  움직이지 않음: {note}'); log(dict(event='motion_refused', label=label, note=note)); return 2
    alt = M.FIRST_VIEW_ALT if label == '처음 보기 자리' else 0.0
    detoured = False
    for i in range(GOTO_MAX_LEGS + 1):
        p = robot.pose()
        if p is None or len(p) != 3 or not all(math.isfinite(v) for v in p):
            print('  Pi /odom을 못 읽음 → 남은 이동 안 함'); log(dict(event='pose_fail', label=label)); return 2 if i == 0 else 10
        tol = alt if detoured and alt else ARRIVE_M
        d = math.hypot(goal[0] - p[0], goal[1] - p[1])
        if d <= tol:
            t = wrap_angle(math.degrees(goal[2] - p[2]))
            legs = [('turn', round(t, 1))] if abs(t) > ARRIVE_DEG else []
        else:
            legs = legs_to(p, goal)
        log(dict(event='goto', label=label, pose=[round(v, 4) for v in p], goal=[round(v, 4) for v in goal],
                 legs=legs, leg_index=i, detoured=detoured, arrive_m=tol))
        if not legs:
            print(f'  이미 {label}에 있음(거리 {d:.3f} m ≤ {tol} m, 방향 ≤ {ARRIVE_DEG}°)')
            return 0
        if i >= GOTO_MAX_LEGS:
            print('  이동 재계산 상한 → 남은 이동 안 함'); log(dict(event='goto_limit', label=label)); return 10
        ok, note = robot.check()
        if not ok:
            print(f'  움직이지 않음: {note}'); log(dict(event='motion_refused', label=label, note=note)); return 2 if i == 0 else 10
        kind, val = legs[0]
        print(f'  [이동] {label}: {kind} {val:g} — 끝난 뒤 실제 odom으로 남은 길 다시 계산')
        cmd, rc, got = robot.leg(kind, val, move_alt=alt if kind == 'move' else None)
        log(dict(event='leg', label=label, cmd=cmd, rc=rc, **got))
        if rc != 0:
            print(f'  {label} 중 종료 {rc} — 남은 이동 안 함')
            return rc
        if kind == 'move' and got.get('move_detour'):
            detoured = True
    return 10


# 5 포함(Lv3 확인 12-11): search_spin 44b2cf60 4189행 운반 회전 대기 넘김 raise Blocked('… 든 채 정지') → 5430행 Blocked → 종료 5.
# 6(5163행 집기 자리 재관측 실패, 잡기 전)·7(3256·3259·3770·3773행 집기 안 함, 팔 0)은 잡기 전이라 뺌.
HELD_RC = {4, 5, 9, 13, 15, 130, 255} | {c for c, n in M.STOP_NOTES.items() if '든 채' in n or '그리퍼에 물품' in n}
EMPTY_WORDS = ('비었', '비어', '빈 ', '없어', '없음', '비웠')


def said_empty(text):
    return has_any(text, EMPTY_WORDS) and not has_any(text, ('안 비', '안비', '아니', '들고', '쥐고', '잡고'))


YES_WORDS = ('어', '응', '웅', '네', '넹', '네네', '예', 'ㅇ', 'ㅇㅇ', '맞아', '그래', 'yes', 'y')


def said_yes_empty(ans):
    """HELD-WORDS-01(12-13 4회차 T173535: '그리퍼가 비었나요?'에 '어'로 답했는데 거부). 로봇이 물은 말에는 '비었어' 말고 '네' 계열 답(답 전체)도 비었음."""
    t = (ans or '').strip().strip('.!~?, ').lower()
    return said_empty(ans) or t in YES_WORDS


def held_empty_utterance(text):
    """HELD-WORDS-01(12-13 4회차 T173535: 든 채 표시 중 '비었어'를 LLM이 '주변에 쓰레기 없음'으로 받음). 든 채 표시 중
    그리퍼 빈손만 말한 말 — '그리퍼·집게·손'이 있거나, '비었어'처럼 짧은(공백 빼고 6자 이하) 비었음 말. LLM보다 먼저 처리."""
    t = (text or '').replace(' ', '')
    if asked_question(text):   # Lv3: "비었어?"는 묻는 말 → 해제 안 함
        return False
    return said_empty(text) and (has_any(text, ('그리퍼', '집게', '손')) or (len(t) <= 6 and has_any(text, ('비었', '비어', '비웠'))))


def asked_question(text):
    """HELD-WORDS-01 Lv3: 끝이 '?'이거나 질문 어미(나요·니·냐·까·지)면 묻는 말."""
    t = (text or '').strip().rstrip('.!~ ')
    return t.endswith('?') or t.endswith(('나요', '나', '니', '냐', '까', '까요', '지', '죠', '는지'))


def last_mission_end(t0, root=None):
    """END-STATE-01: t0 뒤 미션 폴더의 마지막 'end' 기록(dict) 또는 None."""
    root = pathlib.Path(root or M.OUT_ROOT)
    try:
        ds = sorted((d for d in root.iterdir() if d.is_dir() and d.stat().st_mtime >= t0 - 1), key=lambda d: d.stat().st_mtime)
        if not ds:
            return None
        end = None
        for line in (ds[-1] / 'mission.jsonl').read_text(encoding='utf-8').splitlines():
            rec = json.loads(line)
            if rec.get('event') in ('end', 'first_view_grip'):   # ROT-BLOCK-02 D5: 처음 보기 단계 정지도 끝 그리퍼 값
                end = rec
        return end
    except (OSError, ValueError):
        return None


def last_mission_summary(t0, root=None):
    """LLM-REST-01: t0 뒤 미션 폴더의 'summary' 기록(dict) 또는 None(미션이 폴더를 만들기 전에 거부·못 읽음)."""
    root = pathlib.Path(root or M.OUT_ROOT)
    try:
        ds = sorted((d for d in root.iterdir() if d.is_dir() and d.stat().st_mtime >= t0 - 1), key=lambda d: d.stat().st_mtime)
        if not ds:
            return None
        summ = None
        for line in (ds[-1] / 'mission.jsonl').read_text(encoding='utf-8').splitlines():
            rec = json.loads(line)
            if rec.get('event') == 'summary':
                summ = rec
        return summ
    except (OSError, ValueError):
        return None


# LLM-REST-01(12-13 6회차: "초코에몽 맞고 다른거부터치워" → LLM이 물품 0개로 답해 아무것도 안 함, 말로는 "치우겠습니다"):
# 이 대화에서 앞 미션이 못 한 물품을 기억해 두고, '다른 거·나머지'처럼 말했는데 LLM 물품이 비었으면 그 물품으로 채움.
REST_WORDS = ('다른', '나머지', '남은', '못 한', '못한')


def rest_update(rest, requested, summary):
    """못 한 물품 목록 갱신 → [(spec, 'not_run'|'failed')]. requested: 이번 미션 spec('item:ori'), summary: 이번 미션 요약
    또는 None(폴더 만들기 전 거부 → 이번 물품은 모두 안 함). 넣은 물품은 빠지고, 시도했는데 못 넣으면 failed."""
    got = {}
    for r in (summary or {}).get('results') or []:
        if isinstance(r, dict) and r.get('item'):
            got[f"{r['item']}:{r.get('orientation')}"] = None if r.get('status') == 'done' else ('failed' if 'rc' in r else 'not_run')
    out = [(s, st) for s, st in rest if s not in requested]
    for s in requested:
        st = got.get(s, 'not_run')
        if st is not None:
            out.append((s, st))
    return out


def rest_order(rest):
    """안 해 본 물품 먼저, 앞에서 실패한 물품은 뒤에."""
    return [s for s, st in rest if st == 'not_run'] + [s for s, st in rest if st == 'failed']


def rest_names(rest):
    def one(s, st):
        it, _, o = s.partition(':')
        return f"{M.ORI_KO.get(o, '')} {M.ITEM_KO.get(it, it)}".strip() + (' (앞에서 실패)' if st == 'failed' else '')
    order = rest_order(rest)
    st_of = dict(rest)
    return ', '.join(one(s, st_of[s]) for s in order)


FWD_WORDS, BACK_WORDS = ('전진', '앞으로', '앞쪽', '앞에'), ('후진', '뒤로', '뒤쪽', '물러')


def move_sign_fix(text, m):
    """MOVE-DIR-01: 말에 전진/후진 한쪽만 있으면 그 부호로 → (m, 바꿨나)."""
    f, b = has_any(text, FWD_WORDS), has_any(text, BACK_WORDS)
    if m is None or f == b:
        return m, False
    want = abs(m) if f else -abs(m)
    return want, want != m


def last_mission_rc(t0, root=None):
    """t0 뒤에 만든 미션 폴더의 마지막 물품 종료 코드. 못 읽으면 None(→ 든 채로 봄)."""
    root = pathlib.Path(root or M.OUT_ROOT)
    try:
        ds = sorted((d for d in root.iterdir() if d.is_dir() and d.stat().st_mtime >= t0 - 1), key=lambda d: d.stat().st_mtime)
        if not ds:
            return None
        rc = None
        for line in (ds[-1] / 'mission.jsonl').read_text(encoding='utf-8').splitlines():
            rec = json.loads(line)
            if rec.get('event') == 'end':
                rc = rec.get('rc')
        return rc
    except (OSError, ValueError):
        return None


class _SkipMission(Exception):
    """처음 보기 자리로 못 가서 이번 미션을 시작하지 않음(rc는 이미 정함)."""


def ask_llm(messages):
    # 12-11 사용자 "llm이 명령내리는시간 더 빨리": think 끄면 같은 답에 2~3 s → 0.4~0.5 s(실측), keep_alive로 모델 내려가지 않게(다시 올리기 3.6 s)
    body = dict(model='gemma4:e4b', stream=False, format='json', think=False, keep_alive='2h', options=dict(temperature=0), messages=messages)
    req = urllib.request.Request('http://127.0.0.1:11434/api/chat', json.dumps(body).encode(),
                                 {'Content-Type': 'application/json'})
    with urllib.request.urlopen(req, timeout=90) as r:
        return json.loads(r.read())['message']['content']


def num(v):
    try:
        f = float(v)
        return f if math.isfinite(f) else None
    except (TypeError, ValueError):
        return None


def main(argv=None, llm=ask_llm, run_mission_main=None, read=input, robot=None, talk_dir=None, mission_rc=last_mission_rc, mission_end=last_mission_end,
         mission_summary=last_mission_summary):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--first-view', action='store_true', help='처음 보기 켬(FIRSTVIEW-ON-02부터 기본과 같음)')
    p.add_argument('--no-first-view', action='store_true', help='처음 보기(첫 미션 전 수거함 먼저 보기) 끔')
    p.add_argument('--pi', default=os.environ.get('P3_PI', M.PI_DEFAULT))
    p.add_argument('--voice', action='store_true', help='VOICE-MODE-01: 말로 입력(ai-style-mixer 받아 적기 small·CPU, 소리 내기 없음). 키보드도 됨')
    p.add_argument('--wake', default='로봇', help="--voice 호출어(기본 '로봇', 빈 문자열이면 호출어 없이 모든 말)")
    p.add_argument('first', nargs='*', help='첫 말(없으면 입력을 기다림)')
    a = p.parse_args(argv)
    run_mission_main = run_mission_main or (lambda args: M.main(args, ask=read))
    robot = robot or Robot(a.pi)
    fv_on = not a.no_first_view   # FIRSTVIEW-ON-02: 기본 켬(FIRSTVIEW-OFF-01 되돌림)
    moved = not fv_on            # True면 첫 미션에도 --first-view 안 붙임
    at_view, surveyed = False, False   # TAG-SURVEY-01: 지금 처음 보기 자리에 있나·이 대화에서 태그 조사를 했나
    seen_bins = not fv_on        # 12-11 사용자: 이 대화에서 처음 보기 자리(수거함 셋 보이는 곳)에 갔거나 미션을 한 번 했으면 True(끔이면 처음부터 True → 미션 전 이동 없음)
    held = [False, None]         # [든 채일 수 있음, 그 까닭 종료 코드] — Lv3 (a)
    rest = []                    # LLM-REST-01: 이 대화에서 앞 미션이 못 한 물품 [(spec, 'not_run'|'failed')]
    conv_stamp = time.strftime('%Y%m%dT%H%M%S')   # MEM-SHARE-01: 이 대화의 미션들이 한 기억 파일을 같이 씀
    talk_dir = pathlib.Path(talk_dir) if talk_dir else TALK_ROOT / conv_stamp
    talk_dir.mkdir(parents=True, exist_ok=False)
    tf = open(talk_dir / 'talk.jsonl', 'x', buffering=1)
    if a.voice:   # VOICE-MODE-01: read를 말 입력으로(미션 안 Y/n 질문도 같은 read)
        import atexit
        import voice_input as V
        vi = V.VoiceInput(V.bridge_cmd(wake=a.wake or None), log_path=talk_dir / 'voice_bridge.log')
        atexit.register(vi.close)
        read = vi

    def log(rec):
        tf.write(json.dumps(dict(t=round(time.time(), 2), **rec), ensure_ascii=False) + '\n')

    def by_voice():   # VOICE-MODE-01 Lv3 (b): 마지막 글이 말로 들어왔나
        return getattr(read, 'last_src', None) == 'voice'
    if a.voice:
        read.on_heard = lambda r: log(dict(event='voice', **r))   # Lv3 (a): 들은 원문·needs_confirm

    messages = [dict(role='system', content=SYSTEM)]
    first = ' '.join(a.first).strip()
    print('대화 시작 (끝내기: q 또는 Ctrl+D). 말한 일은 바로 실행합니다. 바퀴 정지는 Ctrl+C. 기록:', talk_dir / 'talk.jsonl')
    print('[처음 보기] ' + ('켬(기본): 첫 미션 전에 처음 보기 자리로 가서 수거함부터 봄. 실패해도 빈손이면 그 자리에서 미션 계속' if fv_on
                            else '끔(--no-first-view): 출발 자리에서 바로 물품을 찾고, 수거함은 집은 뒤 돌며 찾음'))
    log(dict(event='first_view_mode', on=fv_on))
    try:
        try:
            so, why_so = robot.start_odom(read)
        except (EOFError, KeyboardInterrupt):
            so, why_so = None, '질문 답 없음 → 기억·출발 지점 이동 끔'
        except Exception as e:   # noqa: BLE001 — 못 읽으면 끔(fail-closed)
            so, why_so = None, f'출발 odom 읽기 실패({e}) → 기억·출발 지점 이동 끔'
        print(f'[출발] {why_so}')
        log(dict(event='start_odom', start_odom=None if so is None else list(so), why=why_so))
        while True:
            if first:
                text, first = first, ''
                print(f'나> {text}')
            else:
                try:
                    text = read('나> ').strip()
                except (EOFError, KeyboardInterrupt):
                    print(); break
            if text in ('q', 'quit', 'exit', '끝'):
                break
            if not text:
                continue
            if held[0] and asked_question(text) and said_empty(text.rstrip('?')):   # HELD-WORDS-01 Lv3: "비었어?"는 해제 안 하고 지금 상태를 알림
                print(f'로봇> 지금은 물품을 든 채일 수 있다고 보고 있어요(직전 미션 종료 {held[1]}). 그리퍼가 비었으면 "그리퍼 비었어"라고 입력해 주세요.')
                log(dict(event='held_query', user=text))
                continue
            if held[0] and held_empty_utterance(text):   # HELD-WORDS-01: LLM보다 먼저(인식 줄·장면 규칙이 붙어 엉뚱한 답이 되지 않게)
                if by_voice():   # Lv3 (b): 묻지 않은 말로 든 채 이동 금지 해제는 키보드만
                    print('  (그리퍼 비었음은 묻지 않은 말로 받지 않아요 — 키보드로 "그리퍼 비었어"를 입력하거나, 로봇이 물을 때 답해 주세요)')
                    log(dict(event='held_clear_refused', how='voice', user=text))
                else:
                    held[:] = [False, None]
                    print('로봇> 그리퍼가 비었다고 확인했어요. 이제 움직일 수 있어요.')
                    log(dict(event='held_clear', how='user_said_pre', user=text))
                if len(text.replace(' ', '')) <= 10:   # 빈손만 말한 짧은 말이면 LLM에 안 보냄, 길면(다른 지시가 붙음) 이어서 LLM
                    continue
            messages.append(dict(role='user', content=text))
            t0 = time.time()
            try:
                raw = llm(messages)
                plan = json.loads(raw)
                if not isinstance(plan, dict):
                    raise ValueError('JSON 객체 아님')
            except Exception as e:  # noqa: BLE001 — LLM 오류면 이번 말만 버림
                print(f'[LLM 오류: {e}]'); messages.pop(); log(dict(user=text, llm_error=str(e))); continue
            messages.append(dict(role='assistant', content=raw))
            act = plan.get('action')
            if arm_home_said(text) and act != 'arm_home':   # ROT-BLOCK-02 D3
                log(dict(event='arm_home_override', llm_action=act)); act = 'arm_home'
            log(dict(user=text, llm=plan))
            print(f'로봇> {plan.get("reply", "")}   [gemma4 {time.time() - t0:.1f}s]')
            rc = None
            if held[0] and has_any(text, ('그리퍼', '집게', '손')) and said_empty(text):
                if by_voice():   # Lv3 (b): 든 채 이동 금지 해제는 키보드만
                    print('  (그리퍼 비었음은 말로 받지 않아요 — 키보드로 "그리퍼 비었어"를 입력해 주세요)')
                    log(dict(event='held_clear_refused', how='voice'))
                else:
                    held[:] = [False, None]; print('  (그리퍼 비었음 확인 — 이동 가능)'); log(dict(event='held_clear', how='user_said'))
            try:
                if act in ('turn', 'move', 'goto_start', 'goto_view', 'arm_home') and held[0]:   # ROT-BLOCK-02 D3: 팔 되돌리기도 빈손일 때만(Lv3)
                    q = f'직전 미션이 종료 {held[1]}(물품을 든 채일 수 있음)로 끝났어요. 그리퍼가 비었나요? '
                    # 12-11 밤 사용자 "그리퍼 비었는지 물어봤을때는 말로도 풀 수있게 해": 로봇이 물었을 때 답은 말·키보드 둘 다(묻지 않은 말 해제는 키보드만, Lv3 (b))
                    ans = read(f'로봇> {q}\n나> ').strip()
                    log(dict(event='ask', ask=q, answer=ans))
                    if not said_yes_empty(ans):   # HELD-WORDS-01: 물은 말엔 '어·응·네'도 비었음
                        print('로봇> 물품을 든 채로는 움직이지 않을게요. 내려놓은 뒤 "그리퍼 비었어"라고 말해 주세요.')
                        log(dict(event='held_refuse', action=act)); continue
                    held[:] = [False, None]; log(dict(event='held_clear', how='answer'))
                if act in ('turn', 'move'):
                    at_view = False   # TAG-SURVEY-01: 움직이면 처음 보기 자리가 아님
                if act == 'turn':
                    d = num(plan.get('deg'))
                    if d is None or not TURN_LIM[0] <= d <= TURN_LIM[1] or d == 0:
                        print('  (각도 없음/범위 밖(−360~360) → 실행 안 함)'); continue
                    print(f'  [이동] 제자리 {"왼쪽" if d > 0 else "오른쪽"} {abs(d):g}° 회전')
                    rc = do_legs(robot, [('turn', d)], log, '회전')
                elif act == 'move':
                    m = num(plan.get('m'))
                    m, flipped = move_sign_fix(text, m)   # MOVE-DIR-01
                    if flipped:
                        print(f'  (말은 {"전진" if m > 0 else "후진"}인데 LLM이 반대 부호 → {m:g} m로 고침)'); log(dict(event='move_sign_fix', m=m))
                    if m is None or not MOVE_LIM[0] <= m <= MOVE_LIM[1] or m == 0:
                        print('  (거리 없음/범위 밖(−1.0~1.5 m) → 실행 안 함)'); continue
                    print(f'  [이동] {"전진" if m > 0 else "후진"} {abs(m):g} m')
                    if m < 0:
                        print('  (후진은 라이다 뒤 띠만 봄 — 바닥의 낮은 물품은 못 봄)')
                    rc = do_legs(robot, [('move', m)], log, '직진')
                elif act == 'arm_home':   # ROT-BLOCK-02 D3(12-13 8회차: 집기 접근 중 정지 뒤 팔이 반쯤 뻗은 채 → 할 수 있는 것 없음)
                    ok, note = robot.check()
                    if not ok:
                        print(f'  움직이지 않음: {note}'); log(dict(event='motion_refused', label='팔 정면', note=note)); continue
                    print('  [팔] 정면 자세로 되돌림(운반·들기 자세면 정상 복귀, 빈손 집기 접근 중 정지면 지나온 팔 길을 거꾸로). 바퀴 0. 이상하면 Ctrl+C')
                    cmd, rc = robot.home()
                    log(dict(event='arm_home', cmd=cmd, rc=rc))
                    if rc == 0:
                        print('  (팔 정면 자세 — 미션·이동 다시 할 수 있어요)')
                    else:
                        print(f'  팔 되돌리기 안 됨(종료 {rc}) — Pi 화면 글에 이유. 팔을 눈으로 확인하세요.')
                elif act in ('goto_start', 'goto_view') and so is None:
                    print(f'  (출발 지점·처음 보기 자리 이동 못 함: 출발 ▶ odom 없음 — {why_so}. 회전·직진은 됨. 다시 하려면 대화를 다시 시작해 ▶에서 "y")')
                    log(dict(event='goto_off', action=act)); continue
                elif act == 'goto_start':
                    at_view = False
                    rc = do_goto(robot, tuple(so), log, '출발 지점')
                elif act == 'goto_view':
                    rc = do_goto(robot, view_goal(so), log, '처음 보기 자리')
                    at_view = rc == 0
                    if rc == 0:
                        seen_bins = True
                elif act == 'mission':
                    items, why = clean_items(plan, text)
                    if items is None and not plan.get('items') and rest and has_any(text, REST_WORDS):   # LLM-REST-01
                        r = (rest_order(rest), [])
                        print(f'로봇> 앞에서 못 한 물품을 치울게요: {rest_names(rest)}')
                        log(dict(event='rest_fill', items=r[0], rest=[list(x) for x in rest]))
                    elif items is None:
                        if not plan.get('items'):   # LLM-REST-01: LLM이 '치우겠다'고 해도 물품이 없으면 사실대로
                            print('로봇> 어떤 물품인지 몰라서 아무것도 안 했어요. 물품(콜라·페트·초코에몽)과 자세를 말해 주세요'
                                  + (f' — 앞에서 못 한 물품: {rest_names(rest)}("나머지 치워"라고 해도 돼요).' if rest else '.'))
                        else:
                            print(f'  ({why})')
                        continue
                    else:
                        r = fill_slots(items, read, lambda rec: log(dict(event='ask', **rec)))
                    if r is None:
                        print('로봇> 이번 미션은 취소할게요.'); log(dict(event='cancel')); continue
                    keep, dropped = r
                    if not keep:
                        print('  (집을 수 있는 물품 없음 → 실행 안 함)'); continue
                    spec = ','.join(keep)
                    M.parse_items(spec)
                    fv_ready = not seen_bins and not moved and so is not None and M.start_pose_matches(so, robot.pose())
                    if not moved and not fv_ready and not seen_bins:
                        log(dict(event='first_view_disabled', why='현재 출발 기준 불일치/읽기 실패'))
                    # 12-11 사용자: "쓰레기 버리라고 명령줘도 '수거함을 먼저 봐야합니다'라고 대답하고 처음보기 위치로 갔다가 쓰레기 버리러 가길"
                    if not seen_bins:
                        names = ', '.join(OK_ITEMS.get(k.split(':')[0], k) for k in keep)
                        if fv_ready:
                            print(f'로봇> 수거함을 먼저 봐야 합니다. 처음 보기 자리로 갔다가 {names}을(를) 치우러 갈게요.')
                        elif so is not None:
                            print(f'로봇> 수거함을 먼저 봐야 합니다. 처음 보기 자리로 돌아갔다가 {names}을(를) 치우러 갈게요.')
                            rc_v = do_goto(robot, view_goal(so), log, '처음 보기 자리')
                            log(dict(event='view_before_mission', rc=rc_v))
                            if rc_v != 0:
                                rc = rc_v
                                print(f'로봇> 처음 보기 자리로 못 갔어요(종료 {rc_v}). 미션은 시작하지 않을게요. 로봇 상태를 확인해 주세요.')
                                raise _SkipMission()
                            seen_bins = True
                            at_view = True
                        else:
                            print(f'로봇> 수거함을 먼저 봐야 하는데 출발 위치를 몰라 처음 보기 자리로 갈 수 없어요({why_so}). '
                                  f'이 자리에서 돌며 수거함부터 찾고 {names}을(를) 치울게요.')
                    fresh = bool(getattr(robot, 'take_fresh', lambda: False)()) and so is not None   # START-ZONE-01 Lv3 A1(가짜 로봇은 없음)
                    args = (['--items', spec, '--run', '--pi', a.pi] + (['--no-mem'] if so is None else ['--start-odom=' + M.fmt_start(so), '--start-launch', robot.start_launch, '--mem-stamp', conv_stamp])
                            + (['--start-here'] if fresh else [])
                            + (['--first-view'] if fv_ready else [])
                            + (['--tag-survey'] if so is not None and not fv_ready and at_view and not surveyed else []))   # TAG-SURVEY-01
                    print(f'  [미션] mission_run.py {" ".join(args)}' + (f'   (뺀 물품: {", ".join(dropped)})' if dropped else ''))
                    log(dict(event='mission', args=args, dropped=dropped))
                    t_m = time.time()
                    try:
                        rc = run_mission_main(args)
                    except ValueError as e:      # 미션이 시작 전에 거부
                        print(f'  미션 시작 안 함: {e}'); rc = 2
                    except KeyboardInterrupt:
                        rc = 130
                    if rc not in (0, 2):        # 정지(1)·Ctrl+C: 마지막 물품 종료 코드로 든 채 여부(못 읽으면 든 채로 봄)
                        last = mission_rc(t_m)
                        endr = mission_end(t_m) or {}
                        eg = endr.get('end_gripper') if isinstance(endr.get('end_gripper'), dict) else None
                        if eg is not None and eg.get('open') is True:   # END-STATE-01: 끝에 그리퍼가 열려 있으면 빈손(물을 필요 없음)
                            print(f'  (마지막 종료 {last}: 끝에 그리퍼 열림(관절 {eg.get("pos")}) → 빈손, 그리퍼 질문 안 함)')
                            log(dict(event='held_clear', how='end_gripper_open', last_rc=last, end_gripper=eg))
                        elif last is None or last in HELD_RC or rc == 130:
                            held[:] = [True, last if last is not None else rc]
                            print(f'  (마지막 종료 {held[1]}: 물품을 든 채일 수 있음 — 다음 이동 전 그리퍼 확인)')
                            log(dict(event='held_maybe', last_rc=last, rc=rc))
                    rest = rest_update(rest, keep, mission_summary(t_m))   # LLM-REST-01
                    log(dict(event='rest', rest=[list(x) for x in rest]))
                    if rest:
                        print(f'  (못 한 물품: {rest_names(rest)} — "나머지 치워"·"다른 거 치워"로 다시 시킬 수 있어요)')
                    if rc != 2:
                        seen_bins = True
                        surveyed = surveyed or fv_ready or '--tag-survey' in args
                    at_view = False
                    print(f'  [미션 끝: {rc}] {"모두 끝" if rc == 0 else "정지·건너뜀이 있음 — 위 [미션] 줄 확인"}.')
                else:
                    continue
            except _SkipMission:
                pass
            except KeyboardInterrupt:
                rc = 130
                print('  [Ctrl+C] 멈춤. 대화 계속.')
            log(dict(event='done', action=act, rc=rc))
            if rc not in (None, 2):          # 2 = 움직이기 전에 거부 → 로봇은 그 자리
                moved = True
            if act in ('turn', 'move', 'goto_start', 'goto_view') and rc not in (0, None):
                print('  실패/중단. 로봇 상태를 눈으로 확인하세요. 대화 계속.')
    finally:
        tf.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
