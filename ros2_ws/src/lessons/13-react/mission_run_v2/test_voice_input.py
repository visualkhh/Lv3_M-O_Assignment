"""VOICE-MODE-01 시험: 가짜 브리지(파이썬 한 줄 스크립트)로 VoiceInput이 ready를 기다리고 utterance를 돌려주는지, needs_confirm 되묻기, 정지어 안내만, 끝난 뒤 키보드."""
import io, json, subprocess, sys, contextlib, pathlib
HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import voice_input as V
F = []
def ok(c, n):
    print(('PASS ' if c else 'FAIL ') + n); (None if c else F.append(n))

def fake(msgs):
    code = 'import json,sys,time\n' + ''.join(f'print(json.dumps({m!r}),flush=True);time.sleep(0.05)\n' for m in msgs) + 'time.sleep(0.3)\n'
    return [sys.executable, '-c', code]

R = dict(type='ready', stt_model='small', stt_device='cpu', wake='로봇')
with contextlib.redirect_stdout(io.StringIO()):
    vi = V.VoiceInput(fake([R, dict(type='utterance', text=' 콜라 세워져 있어 치워 ', needs_confirm=False)]), keyboard=False)
    t1 = vi(''); vi.close()
ok(t1 == '콜라 세워져 있어 치워', 'V1 utterance 글 돌려줌(앞뒤 공백 제거)')

# needs_confirm → 다음 말 "네" → 처음 글
with contextlib.redirect_stdout(io.StringIO()) as o:
    vi = V.VoiceInput(fake([R, dict(type='utterance', text='초코에몽 누워 있어', needs_confirm=True), dict(type='utterance', text='네', needs_confirm=False)]), keyboard=False)
    t2 = vi(''); vi.close()
ok(t2 == '초코에몽 누워 있어' and '로 들었어요' in o.getvalue(), 'V2 잘 안 들림 → 되묻고 "네"면 처음 글')

# needs_confirm → 다른 말 → 그 말
with contextlib.redirect_stdout(io.StringIO()):
    vi = V.VoiceInput(fake([R, dict(type='utterance', text='초코 누어', needs_confirm=True), dict(type='utterance', text='초코에몽 누워 있어', needs_confirm=False)]), keyboard=False)
    t3 = vi(''); vi.close()
ok(t3 == '초코에몽 누워 있어', 'V3 되물음에 다시 말하면 새 글')

# 정지어 → 안내만 하고 다음 말 기다림(로봇 명령 없음)
with contextlib.redirect_stdout(io.StringIO()) as o:
    vi = V.VoiceInput(fake([R, dict(type='stop', word='멈춰'), dict(type='utterance', text='q', needs_confirm=False)]), keyboard=False)
    t4 = vi(''); vi.close()
ok(t4 == 'q' and 'Ctrl+C' in o.getvalue(), 'V4 정지어는 Ctrl+C 안내만')

# 시작 전에 끝나면 RuntimeError
try:
    with contextlib.redirect_stdout(io.StringIO()):
        V.VoiceInput([sys.executable, '-c', 'import sys;sys.exit(3)'], keyboard=False, ready_timeout=5)
    ok(False, 'V5 시작 전 종료 → 오류')
except RuntimeError as e:
    ok('종료 3' in str(e), 'V5 시작 전 종료 → 오류')

# 명령: 소리 내기 없음·CPU·small·호출어
c = V.bridge_cmd()
ok('--no-tts' in c and c[c.index('--stt-device') + 1] == 'cpu' and c[c.index('--stt-model') + 1] == 'small' and c[c.index('--wake') + 1] == '로봇', 'V6 브리지 명령 = no-tts·cpu·small·로봇')
ok('--no-wake' in V.bridge_cmd(wake=None), 'V7 호출어 없음')

# llm_mission에 --voice 연결(인자·read 바꿈)
s = (HERE / 'llm_mission.py').read_text(encoding='utf-8')
ok("'--voice'" in s and 'read = vi' in s and 'atexit.register(vi.close)' in s, 'V8 llm_mission --voice → read를 음성 입력으로')
ok('cmd_vel' not in (HERE / 'voice_input.py').read_text(encoding='utf-8'), 'V9 음성 입력에 로봇 명령 없음')

# --- Lv3 조건(12-11 밤) ---
# (a) '들은 말: …' 표시 + on_heard(원문·needs_confirm)
heard = []
with contextlib.redirect_stdout(io.StringIO()) as o:
    vi = V.VoiceInput(fake([R, dict(type='utterance', text='콜라 치워', needs_confirm=True, avg_logprob=-0.7), dict(type='utterance', text='네')]), keyboard=False)
    vi.on_heard = heard.append
    t10 = vi(''); vi.close()
ok(t10 == '콜라 치워' and '들은 말: 콜라 치워' in o.getvalue() and heard and heard[0]['heard'] == '콜라 치워'
   and heard[0]['needs_confirm'] is True and vi.last_src == 'voice', 'V10 (a) 들은 말 표시·원문·needs_confirm 기록·출처 voice')

# llm_mission 통합: 가짜 음성 read
import json as _j, math, tempfile
import llm_mission as L
M = L.M


class FakeRobot:
    def __init__(self):
        self.legs, self.start_launch = [], 'launch_A'
    def start_odom(self, ask): return (0.0, 0.0, 0.0), '가짜'
    def check(self): return True, 'ok'
    def pose(self): return (0.0, 0.0, 0.0)
    def leg(self, kind, val, move_alt=None):
        self.legs.append((kind, val)); return f'{M.BASE} --{kind} {val:g}', 0, {}


class FakeVoice:
    """says: [(글, 'voice'|'keyboard')], keys: keyboard_line 답."""
    def __init__(self, says, keys=()):
        self.says, self.keys, self.last_src, self.on_heard, self.kb_prompts = list(says), list(keys), None, None, []
    def __call__(self, prompt=''):
        print(prompt, end='')
        if not self.says: raise EOFError
        t, src = self.says.pop(0); self.last_src = src
        if src == 'voice' and self.on_heard: self.on_heard(dict(heard=t, needs_confirm=False))
        return t
    def keyboard_line(self, prompt=''):
        print(prompt, end=''); self.kb_prompts.append(prompt)
        if not self.keys: raise EOFError
        self.last_src = 'keyboard'; return self.keys.pop(0)
    def close(self): pass


def talk(fv, replies, mission_rc, argv=()):
    seq = list(replies); robot = FakeRobot(); td = tempfile.mkdtemp()
    def llm(msgs):
        r = seq.pop(0); return r if isinstance(r, str) else _j.dumps(r, ensure_ascii=False)
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        L.main(list(argv), llm=llm, run_mission_main=lambda a: 1, read=fv, robot=robot, talk_dir=pathlib.Path(td) / 't', mission_rc=mission_rc)
    tk = [_j.loads(l) for l in (pathlib.Path(td) / 't/talk.jsonl').read_text(encoding='utf-8').splitlines()]
    return buf.getvalue(), robot, tk


C = dict(reply='', action='mission', items=[dict(kind='can', variant=None, orientation='standing')])
# (b-1) 말로 "그리퍼 비었어"(묻지 않은 말) → 풀리지 않음 → 이동 때 물음 → 말로 "아니 들고 있어" → 이동 0
fv = FakeVoice([('콜라 서 있는 거 치워', 'voice'), ('그리퍼 비었어', 'voice'), ('앞으로 40cm', 'voice'), ('아니 들고 있어', 'voice')])
out, robot, tk = talk(fv, [C, dict(action='move', m=0.4)], mission_rc=lambda t0: 13)   # HELD-WORDS-01: 짧은 빈손 말은 LLM에 안 감
ok(robot.legs == [] and '말로 받지 않아요' in out and any(r.get('event') == 'held_clear_refused' for r in tk)
   and '그리퍼가 비었나요' in out and not fv.kb_prompts, 'V11 (b) 묻지 않은 말 "그리퍼 비었어"는 해제 안 함, 이동 전 물음에 "아니"면 이동 0')
# (b-2) 사용자 12-11 밤: 로봇이 물었을 때는 말로 "비었어"면 이동
fv = FakeVoice([('콜라 서 있는 거 치워', 'voice'), ('앞으로 40cm', 'voice'), ('응 비었어', 'voice')])
out, robot, tk = talk(fv, [C, dict(action='move', m=0.4)], mission_rc=lambda t0: 13)
ok(robot.legs == [('move', 0.4)] and any(r.get('event') == 'held_clear' and r.get('how') == 'answer' for r in tk) and not fv.kb_prompts,
   'V12 로봇이 물었을 때 말 "비었어" 답이면 이동(사용자 12-11 밤)')
# (b-3) 키보드로 친 "그리퍼 비었어"는 지금처럼 풀림
fv = FakeVoice([('콜라 서 있는 거 치워', 'voice'), ('그리퍼 비었어', 'keyboard'), ('앞으로 40cm', 'voice')])
out, robot, tk = talk(fv, [C, dict(action='move', m=0.4)], mission_rc=lambda t0: 13)   # HELD-WORDS-01
ok(robot.legs == [('move', 0.4)] and not fv.kb_prompts, 'V13 (b) 키보드 "그리퍼 비었어"는 풀림(묻지 않고 이동)')
# (a) --voice면 on_heard → talk.jsonl event voice
import types
fakemod = types.SimpleNamespace(bridge_cmd=lambda wake=None: [], VoiceInput=None)
fvv = FakeVoice([('안녕', 'voice')])
fakemod.VoiceInput = lambda cmd, log_path=None: fvv
sys.modules['voice_input'] = fakemod
out, robot, tk = talk(None, [dict(action='none', reply='네')], mission_rc=lambda t0: 0, argv=['--voice'])
ok(any(r.get('event') == 'voice' and r.get('heard') == '안녕' and 'needs_confirm' in r for r in tk), 'V14 (a) --voice 들은 원문·needs_confirm이 talk.jsonl에')
print('결과:', 'ALL PASS' if not F else f'{len(F)} FAIL {F}')
sys.exit(1 if F else 0)
