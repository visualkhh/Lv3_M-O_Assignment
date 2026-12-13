"""VOICE-MODE-01(12-11 밤 사용자 "STT 얹는건 부하 문제없어? 가능하면 바로 올리자" · "올리고 STT 쓰는 모드 안쓰는 모드 둘로 나누자").

llm_mission --voice일 때만 씀. ai-style-mixer scripts/voice_bridge.py(받아 적기 small·CPU int8, 소리 내기 없음)를 하위 프로세스로 켜고,
들은 말(utterance)을 input() 대신 돌려준다. 키보드 입력도 그대로 받는다(먼저 온 쪽).
- 바퀴·팔 명령은 없다. 들은 글은 키보드로 친 글과 똑같이 llm_mission이 처리한다(로봇이 묻는 Y/n 답도 말로 할 수 있음).
- 호출어 기본 '로봇'(그 뒤 --follow-up 초 동안은 호출어 없이). 잘 안 들렸으면(needs_confirm) 글을 보여 주고 '맞으면 엔터/네, 아니면 다시 말해'를 물음.
- 정지어(멈춰·정지 등): 이 판은 로봇을 멈추지 않는다 — 화면에 "로봇을 멈추려면 Ctrl+C"만 띄움(자동 정지는 Lv3 검토 뒤).
- Lv3 조건(12-11 밤): (a) 알아들은 글은 '들은 말: …'로 그대로 보이고 on_heard로 talk.jsonl에 원문·needs_confirm 기록,
  (b) '그리퍼 비었음' 해제는 말로 받지 않음 — llm_mission이 last_src·keyboard_line()으로 키보드만 받음.
- 측정(12-11 23시, 회귀 시험이 CPU를 쓰는 중): 74 s 음성에 CPU 평균 1.3코어(24코어 중)·메모리 0.9 GB·그래픽 메모리 0, 말 끝 → 글 약 1.8 s.
"""
import json, os, pathlib, queue, select, subprocess, sys, threading, time

VOICE_ROOT = pathlib.Path(os.environ.get('P3_VOICE_ROOT', os.path.expanduser('~/git/BEOM/ai-style-mixer')))
YES = ('네', '예', '응', '맞아', '맞습니다', '그래', 'yes', 'y')


def bridge_cmd(wake='로봇', model='small', extra=()):
    py = VOICE_ROOT / '.venv/bin/python'
    cmd = [str(py), str(VOICE_ROOT / 'scripts/voice_bridge.py'), '--no-tts', '--stt-device', 'cpu', '--stt-model', model]
    cmd += ['--wake', wake] if wake else ['--no-wake']
    return cmd + list(extra)


class VoiceInput:
    """read(prompt) → 말 또는 키보드 한 줄(앞뒤 공백 그대로, EOF면 EOFError)."""

    def __init__(self, cmd=None, log_path=None, ready_timeout=180.0, popen=subprocess.Popen, keyboard=True):
        cmd = cmd or bridge_cmd()
        self.q = queue.Queue()
        self.keyboard = keyboard
        self.last_src = None      # 'voice' | 'keyboard' — 마지막으로 돌려준 글의 출처(Lv3 (b))
        self.on_heard = None      # 함수(dict) — 들은 말 기록(Lv3 (a))
        err = open(log_path, 'a') if log_path else subprocess.DEVNULL
        self.p = popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=err, text=True, bufsize=1, cwd=str(VOICE_ROOT))
        threading.Thread(target=self._pump, daemon=True).start()
        t0 = time.monotonic()
        print('[음성] 받아 적기 준비 중(처음엔 모델 읽기로 수십 초)…', flush=True)
        while True:
            try:
                m = self.q.get(timeout=1.0)
            except queue.Empty:
                if self.p.poll() is not None:
                    raise RuntimeError(f'음성 브리지가 시작 전에 끝남(종료 {self.p.returncode})')
                if time.monotonic() - t0 > ready_timeout:
                    raise RuntimeError('음성 브리지 준비 시간 초과')
                continue
            if m.get('type') == 'ready':
                w = m.get('wake')
                print(f'[음성] 준비됨(받아 적기 {m.get("stt_model")}·{m.get("stt_device")}). '
                      + (f'"{w}"라고 부른 뒤 말하세요. ' if w else '') + '키보드 입력도 됩니다.', flush=True)
                break

    def _pump(self):
        for line in self.p.stdout:
            try:
                self.q.put(json.loads(line))
            except ValueError:
                continue
        self.q.put(dict(type='_closed'))

    def _key_line(self):
        if not self.keyboard:
            return None
        try:
            r, _, _ = select.select([sys.stdin], [], [], 0)
        except (OSError, ValueError):
            return None
        if r:
            line = sys.stdin.readline()
            if line == '':
                raise EOFError
            return line.rstrip('\n')
        return None

    def __call__(self, prompt=''):
        print(prompt, end='', flush=True)
        while True:
            k = self._key_line()
            if k is not None:
                self.last_src = 'keyboard'
                return k
            try:
                m = self.q.get(timeout=0.1)
            except queue.Empty:
                continue
            t = m.get('type')
            if t == '_closed':
                print('\n[음성] 브리지가 끝남 → 키보드로만 입력', flush=True)
                self.keyboard = True
                line = sys.stdin.readline()
                if line == '':
                    raise EOFError
                self.last_src = 'keyboard'
                return line.rstrip('\n')
            if t == 'stop':
                print('\n[음성] 정지어를 들음 — 이 판은 로봇을 자동으로 멈추지 않습니다. 멈추려면 Ctrl+C', flush=True)
                print(prompt, end='', flush=True)
                continue
            if t != 'utterance' or not (m.get('text') or '').strip():
                continue
            text = m['text'].strip()
            print(f'\n들은 말: {text}', flush=True)
            if self.on_heard:
                self.on_heard(dict(heard=m.get('text'), needs_confirm=bool(m.get('needs_confirm')),
                                   avg_logprob=m.get('avg_logprob'), doubts=m.get('doubts')))
            if m.get('needs_confirm'):
                print(f'로봇> "{text}"로 들었어요. 맞으면 "네"(또는 엔터), 아니면 다시 말해 주세요.\n나> ', end='', flush=True)
                ans = self.__call__('')
                if ans.strip() == '' or any(ans.strip().startswith(y) for y in YES):
                    self.last_src = 'voice'
                    return text
                return ans
            self.last_src = 'voice'
            return text

    def keyboard_line(self, prompt=''):
        """Lv3 (b): 키보드로만 한 줄 받음(그동안 들은 말은 버림)."""
        print(prompt, end='', flush=True)
        line = sys.stdin.readline()
        if line == '':
            raise EOFError
        while True:
            try:
                self.q.get_nowait()
            except queue.Empty:
                break
        self.last_src = 'keyboard'
        return line.rstrip('\n')

    def close(self):
        try:
            self.p.terminate(); self.p.wait(timeout=5)
        except Exception:   # noqa: BLE001
            try:
                self.p.kill()
            except Exception:   # noqa: BLE001
                pass
