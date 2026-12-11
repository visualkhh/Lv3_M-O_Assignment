#!/usr/bin/python3
"""Pi 카메라 실시간 화면 + 체커보드 검출 표시 + 스페이스로 원본(1640×1232) 저장. PC에서 시스템 python3(QT OpenCV)로 실행.
화면: 초록 점 = 체커보드 찾음(저장 가능), 빨강 = 못 찾음. 4×4 칸 숫자 = 지금까지 저장한 장의 모서리 분포(0인 칸을 채우기).
키: 스페이스 = 저장, a = 자동 저장 켬/끔, q/ESC = 끝. 저장은 PC 폴더에만(Pi에는 파일 안 남김).
자동 저장(--auto 또는 a): 판을 연속 2장 찾고 멈춰 있으며(모서리 이동 < 3 px) 이미 저장한 자세와 충분히 다르면 저장하고 화면에 큰 글씨로 SAVED 번호를 띄운다(소리 없음).
  → 노트북 화면을 카메라 쪽으로 들어 화면을 못 볼 때 쓴다. 목표 25장이면 자동 저장을 멈추고 DONE을 띄운다(q로 끝).
사용: /usr/bin/python3 picam_calib_live.py [--auto] [저장 폴더]      검사만: --test 5
"""
import os, sys, time, threading, subprocess, datetime
import numpy as np, cv2

PI = os.environ.get('P3_PI', 'pa23@pa23.local')
W, H, FPS = 1640, 1232, 5
INNER = (10, 6)
CMD = (f'exec rpicam-vid -n -t 0 --mode 1640:1232 --width {W} --height {H} --codec mjpeg '
       f'--framerate {FPS} --quality 92 -o - 2>/dev/null')

class Stream:
    def __init__(s):
        s.p = subprocess.Popen(['ssh', '-o', 'ConnectTimeout=8', PI, CMD], stdout=subprocess.PIPE, stdin=subprocess.DEVNULL)
        s.latest, s.n, s.lock, s.alive = None, 0, threading.Lock(), True
        threading.Thread(target=s._read, daemon=True).start()
    def _read(s):
        buf = b''
        while s.alive:
            chunk = s.p.stdout.read1(1 << 16) if hasattr(s.p.stdout, 'read1') else s.p.stdout.read(1 << 16)
            if not chunk: break
            buf += chunk
            while True:
                a = buf.find(b'\xff\xd8'); b = buf.find(b'\xff\xd9', a + 2) if a >= 0 else -1
                if a < 0 or b < 0: break
                with s.lock: s.latest = buf[a:b + 2]; s.n += 1
                buf = buf[b + 2:]
            if len(buf) > 8 << 20: buf = b''
        s.alive = False
    def get(s):
        with s.lock: return s.latest, s.n
    def close(s):
        s.alive = False
        try: s.p.terminate(); s.p.wait(3)
        except Exception: s.p.kill()

def pose_key(c):
    c = c.reshape(-1, 2); ctr = c.mean(0); span = c.max(0) - c.min(0)
    a, b = c[0], c[INNER[0] - 1]; d = c[-INNER[0]]          # 윗줄 양 끝, 아래 왼쪽
    top = np.linalg.norm(b - a); left = np.linalg.norm(d - a); bot = np.linalg.norm(c[-1] - d); right = np.linalg.norm(c[-1] - b)
    return np.array([ctr[0], ctr[1], span[0], span[1], 100 * (top / max(bot, 1) - 1), 100 * (left / max(right, 1) - 1)])

def new_enough(k, keys):
    for q in keys:
        d = np.abs(k - q)
        if d[0] < 60 and d[1] < 60 and d[2] < 50 and d[3] < 50 and d[4] < 8 and d[5] < 8: return False
    return True

def main():
    args = sys.argv[1:]
    auto = '--auto' in args; args = [x for x in args if x != '--auto']; GOAL = 25
    st = Stream()
    if args[:1] == ['--test']:
        t = float(args[1]) if len(args) > 1 else 5; time.sleep(t); j, n = st.get(); st.close()
        img = cv2.imdecode(np.frombuffer(j, np.uint8), cv2.IMREAD_COLOR) if j else None
        print(f'{n}장/{t:.0f}s, 마지막 {len(j) if j else 0} B, 크기 {None if img is None else img.shape[1::-1]}'); return
    out = args[0] if args else os.path.join(os.path.dirname(os.path.abspath(__file__)), 'shots_' + datetime.datetime.now().strftime('%y%m%d%H%M'))
    os.makedirs(out, exist_ok=True)
    saved = len([f for f in os.listdir(out) if f.endswith('.jpg')]); cov = np.zeros((4, 4), int)
    win = 'picam calib (space=save, q=quit)'; cv2.namedWindow(win, cv2.WINDOW_NORMAL); cv2.resizeWindow(win, 1230, 924)
    last_n, found, corners, msg, msg_t = -1, False, None, '', 0
    prev, keys, want_save = None, [], False
    while True:
        j, n = st.get()
        if j is None:
            blank = np.zeros((616, 820, 3), np.uint8); cv2.putText(blank, 'waiting for Pi camera...', (30, 300), 0, 1, (255, 255, 255), 2)
            cv2.imshow(win, blank)
            if not st.alive: print('스트림 끊김(rpicam 사용 중인 다른 프로그램/launch를 끄세요)'); break
        elif n != last_n:
            last_n = n; full = cv2.imdecode(np.frombuffer(j, np.uint8), cv2.IMREAD_COLOR)
            small = cv2.resize(full, (820, 616)); g = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)
            found, corners = cv2.findChessboardCorners(g, INNER, cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_FAST_CHECK)
            view = small.copy()
            for r in range(1, 4):
                cv2.line(view, (0, r * 154), (820, r * 154), (200, 200, 200), 1); cv2.line(view, (r * 205, 0), (r * 205, 616), (200, 200, 200), 1)
            for r in range(4):
                for c in range(4):
                    cv2.putText(view, str(cov[r, c]), (c * 205 + 6, r * 154 + 22), 0, .6, (0, 200, 255) if cov[r, c] == 0 else (180, 180, 180), 2)
            if found: cv2.drawChessboardCorners(view, INNER, corners, True)
            still = found and prev is not None and np.abs(corners - prev).max() < 3
            prev = corners if found else None
            if auto and still and new_enough(pose_key(corners), keys): want_save = True
            cv2.putText(view, 'AUTO' if auto else 'manual', (720, 30), 0, .8, (255, 255, 0), 2)
            cv2.putText(view, f'{"FOUND" if found else "no board"}  saved {saved}', (10, 600), 0, .8, (0, 220, 0) if found else (0, 0, 255), 2)
            if time.time() - msg_t < 1.5:   # 저장 알림: 테두리 + 가운데 큰 글씨(외부 모니터에서 멀리서도 보이게)
                cv2.rectangle(view, (0, 0), (819, 615), (0, 255, 0) if msg.startswith(('saved', 'DONE')) else (0, 0, 255), 14)
                cv2.putText(view, msg.upper(), (190, 330), 0, 2.2, (0, 0, 0), 9); cv2.putText(view, msg.upper(), (190, 330), 0, 2.2, (0, 255, 0), 4)
            cv2.imshow(win, view)
        k = cv2.waitKey(30) & 0xFF
        if k in (ord('q'), 27): break
        if k == ord('a'): auto = not auto
        if (k == ord(' ') or want_save) and j is not None:
            want_save = False
            if not found: msg, msg_t = 'not saved: no board', time.time(); continue
            f = os.path.join(out, f'{saved:02d}.jpg'); open(f, 'wb').write(j); saved += 1
            for x, y in corners.reshape(-1, 2): cov[min(3, int(y / 154)), min(3, int(x / 205))] += 1
            keys.append(pose_key(corners))
            msg, msg_t = f'saved {saved}', time.time(); print('저장', f, '빈 칸', int((cov == 0).sum()))
            if auto and saved >= GOAL: auto = False; msg, msg_t = f'DONE {saved} - q', time.time() + 1e6
    st.close(); cv2.destroyAllWindows()
    print(f'저장 {saved}장: {out}\n다음: ~/IsaacLab/.venv/bin/python {os.path.dirname(os.path.abspath(__file__))}/picam_fov_calib.py calib {out}')

if __name__ == '__main__':
    main()
