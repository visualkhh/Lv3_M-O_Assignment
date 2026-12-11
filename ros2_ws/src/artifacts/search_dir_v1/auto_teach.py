#!/usr/bin/env python3
"""자동 집기 교사(12-10, 사용자 요청) — Pi에서 실행, 집기 launch(start_pick_demo.sh)가 떠 있고 팔이 정면 자세일 때.

한 회차 = search_spin.py --pick(찾기 → 다가감 → 다시 재기 → 집기 → 들기·사진 → 그 자리에 내려놓기 → 정면 복귀)
          → 뒤로 x m(무작위 [--back-min, --back-max]) → 제자리 회전 ±θ(무작위 [--turn-min, --turn-max], 부호 무작위)
          → 다음 회차(새 출발 자세에서 다시 찾기).
모든 바퀴 동작은 search_spin(/robot_task)만 쓴다. 이 도구는 ROS를 직접 쓰지 않는다. search_spin에는 항상 --guard(처음 보는
가까운 물체 → 바퀴 정지, 1 s 비면 계속, --guard-wait(기본 120 s, 사용자 12-10 "2분") 넘으면 정지)와 --rounds 1(찾기 중 전진 없음: 라이다가 못 보는 낮은 캔을 밟지 않게)을 준다.

멈추는 경우(사용자 12-10 "잡기 연속 2회 실패시 멈추기"):
  - 잡기 실패가 잇달아 --max-consec-fail(기본 2)번: 9(빈손)·14(집기 전 측정 실패)·3(세운 캔도 누운 캔도 못 찾음).
  - search_spin이 0·9·14·3이 아닌 코드로 끝남(4 센서·전류·막힘 정지, 5 회전 guard·후진 막힘, 2 시작 거부, 7, 130 Ctrl+C 등) → 바로 멈춤.
  - 뒤로 가기가 막힘(5) → 멈춤(캔이 너무 가까워 다음 찾기가 안 됨). 회전이 막히면(5) 반대 방향 1번, 그것도 막히면 회전 없이 계속.
  - LYING-TEACH-01(12-11 사용자 "세움 누움 둘다 가능하도록 한번에"): 기본 --lying pick — 세운 캔 집기가 3(못 찾음)이면
    누운 캔 집기(--orientation lying --shape measured, O4)로 이음. 0 = 잡음(held_lying), 9·14 = 실패로 셈(14는 팔 안 움직임),
    3 = 둘 다 못 찾음. 다음 회차는 앞 회차에서 캔을 찾은 자세부터 시도. 누운 캔 접근 장면은 <회차>/approach_lying/.
    --lying ask = 옛 동작(누운 캔 찾기만 → 사람이 세우고 엔터 / q, 터미널이 아니면 멈춤), --lying off = 누운 캔 안 봄.
  - ~/p3_demo_search/auto_teach/STOP 파일이 있으면 지금 동작을 마친 뒤 멈춤. Ctrl+C·SIGTERM·ssh 끊김 → search_spin도 정지 경로.
  - Pi 디스크 여유 < --min-free-mb(기본 1000, 명령서 1-0과 같음) → 회차 시작 전 멈춤.
기록: ~/p3_demo_search/auto_teach/<세션>/episodes.jsonl(회차마다 무작위 값·종료 코드·search_spin 실행 기록 pick_<run>.json 경로),
      session.json(argv·seed), auto_teach.log(이 도구 화면 글), guard_map.json(지형 칸).
회차 자료(12-10 사용자 "회차가 끝날 때마다 옮기고 Pi 안 자료는 지워 가용 용량 유지, 옮기는 동안 멈춰야 하면 사이클 안에"):
  --data-root(기본 /dev/shm/auto_teach, RAM — SD 쓰기 멈춤(12-07 4.27 s) 피함)/<세션>/ep_NNN/
     approach/  집기 시작(찾은 뒤)~들기 판정 --frames-hz(기본 2) 컬러 jpg·깊이 png·frames.jsonl(명령 twist·팔 목표·관절·odom·is_done)·episode.json
     photos/    이 회차 search_spin 기록 사진(집기·누운 캔 찾기·뒤로·회전)
     reports/   이 회차 search_spin 실행 기록 pick_<run>.json·console_<run>.log(reports/에서 옮겨 옴)
     row.json, manifest.json(파일·크기·sha256), READY(manifest sha256)
  회차 끝(로봇 정지, 팔 정면)마다 READY를 쓰고 PC의 auto_teach_pull.py가 가져가 sha256을 맞춰 본 뒤 목록 파일만 지울 때까지 기다림
  (30 s마다 '기다림' 출력, 끝없이 — 사용자 결정). --no-transfer면 기다리지 않음(자료는 data-root에 남음, RAM이라 재부팅 때 사라짐).
지형(12-10 사용자 "처음 5회차까지의 라이다를 기반으로 지형지물, 새로 생긴 근접 물체로만 정지·기다리기"):
  회차 1..--guard-learn-episodes(기본 5): search_spin --guard-learn-near(가까운 것도 ~2 s 보이면 원래 있던 것, 멈춘 동안도 배움).
  그 뒤: --guard-freeze(저장 칸만 원래 있던 것). 칸은 세션 폴더 guard_map.json으로 실행 사이에 넘김(odom 자세가 .05 m·3° 넘게
  다르면 안 씀). 칸이 odom 어긋남을 따라가도록 모든 실행에서 LO가 돔(search_spin --guard-map이면 켬).

  python3 auto_teach.py --episodes 20 --item coke250      # 정면 자세·캔을 앞 .45~.70 m에 세우거나 눕혀 두고
"""
import argparse
import hashlib
import json
import os
import random
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

HOME = Path(os.path.expanduser('~'))
BASE = HOME / 'p3_demo_search'
REPORTS = BASE / 'reports'
FAIL_CODES = (9, 14, 3)      # 잡기 실패로 셈(사용자 12-10: 연속 2회면 멈춤)
STATE = dict(stop=None, child=None, log=None)


def say(*parts):
    msg = ' '.join(str(p) for p in parts)
    for f in (sys.stdout, STATE['log']):
        if f is None:
            continue
        try:
            f.write(msg + '\n'); f.flush()
        except (OSError, ValueError):
            pass


def on_signal(signum, frame):
    """Ctrl+C·SIGTERM·SIGHUP → 새 동작을 시작하지 않고, 돌고 있는 search_spin에도 같은 신호(정지 경로: 바퀴 stop, 팔 그 자리)."""
    if STATE['stop'] is None:
        STATE['stop'] = signal.Signals(signum).name
    if signum == signal.SIGHUP:   # 끊긴 터미널에 쓰면 EIO → 화면 글은 로그 파일로만
        try:
            fd = os.open(os.devnull, os.O_WRONLY); os.dup2(fd, 1); os.dup2(fd, 2); os.close(fd)
        except OSError:
            pass
    ch = STATE['child']
    if ch is not None and ch.poll() is None:
        try:
            os.kill(ch.pid, signum)   # 같은 터미널이면 이미 받았음 — search_spin은 두 번째 신호를 무시(Lv3 N1)
        except OSError:
            pass


def runs_now():
    return set(p.name for p in REPORTS.glob('pick_*.json')) if REPORTS.exists() else set()


def run_ss(a, extra, label):
    """search_spin.py 한 번 → (종료 코드, 새 실행 기록 경로 또는 None). 화면 글은 그대로 이 터미널에 나옴."""
    cmd = [a.python, str(a.search_spin)] + extra
    before = runs_now()
    say(f'--- [{label}] {" ".join(cmd[1:])}')
    env = dict(os.environ)
    env.setdefault('ROS_LOG_DIR', '/dev/shm/ros_log')
    ch = subprocess.Popen(cmd, cwd=str(BASE), env=env)
    STATE['child'] = ch
    try:
        while True:
            try:
                rc = ch.wait()
                break
            except InterruptedError:
                continue
    finally:
        STATE['child'] = None
    new = sorted(runs_now() - before)
    rep = str(REPORTS / new[-1]) if new else None
    say(f'--- [{label}] 종료 코드 {rc}' + (f', 실행 기록 {rep}' if rep else ''))
    return rc, rep


def sha256_file(p):
    h = hashlib.sha256()
    with open(p, 'rb') as f:
        for b in iter(lambda: f.read(1 << 20), b''):
            h.update(b)
    return h.hexdigest()


def move_reports(rep_paths, dst):
    """회차 search_spin 실행 기록(pick_<run>.json)과 그 화면 글(console_<run>.log)을 회차 폴더로 옮김 → 옮긴 이름 목록."""
    dst.mkdir(parents=True, exist_ok=True)
    moved = []
    for rp in rep_paths:
        if not rp or not os.path.exists(rp):
            continue
        cons = None
        try:
            cons = json.loads(Path(rp).read_text()).get('console_log')
        except (OSError, ValueError):
            pass
        for src in (rp, cons):
            if src and os.path.exists(src):
                try:
                    shutil.move(src, str(dst / os.path.basename(src)))
                    moved.append(os.path.basename(src))
                except OSError as e:
                    say(f'[회차 자료] {src} 옮기기 실패: {e}')
    return moved


def write_manifest(ep_dir):
    """회차 폴더 파일 목록(상대 경로·크기·sha256) → manifest.json, READY(= manifest.json sha256). → (파일 수, 바이트, manifest sha)."""
    files = []
    for root, _dirs, names in os.walk(ep_dir):
        for n in sorted(names):
            fp = Path(root) / n
            rel = str(fp.relative_to(ep_dir))
            if rel in ('manifest.json', 'READY'):
                continue
            files.append(dict(path=rel, size=fp.stat().st_size, sha256=sha256_file(fp)))
    files.sort(key=lambda x: x['path'])
    man = dict(ep_dir=str(ep_dir), files=files, t=time.strftime('%Y-%m-%dT%H:%M:%S'))
    (ep_dir / 'manifest.json').write_text(json.dumps(man, ensure_ascii=False, indent=1))
    msha = sha256_file(ep_dir / 'manifest.json')
    (ep_dir / 'READY.tmp').write_text(msha)
    os.replace(ep_dir / 'READY.tmp', ep_dir / 'READY')
    return len(files), sum(f['size'] for f in files), msha


def wait_pulled(a, ep_dir):
    """PC auto_teach_pull.py가 가져가고 목록 파일을 지울 때까지(READY·manifest.json이 없어짐) 기다림. 로봇은 정지 상태.
    → 'pulled' | 'stopped'(신호·STOP 파일 — 자료는 남고 READY도 남아 나중에 PC가 가져갈 수 있음)."""
    t0 = time.monotonic(); last = t0
    say(f'[회차 자료] PC로 옮기기 기다림(로봇 정지): {ep_dir} — PC에서 auto_teach_pull.py가 돌고 있어야 함')
    while (ep_dir / 'READY').exists() or (ep_dir / 'manifest.json').exists():
        if STATE['stop'] or stop_file(a):
            say('[회차 자료] 멈춤 신호 → 기다림 그만(자료·READY는 Pi에 남음, 나중에 auto_teach_pull.py로 가져갈 수 있음)')
            return 'stopped'
        time.sleep(0.5)
        if time.monotonic() - last >= 30:
            last = time.monotonic()
            say(f'[회차 자료] 아직 기다림 {time.monotonic() - t0:.0f} s (PC: python3 auto_teach_pull.py 실행 중인지 확인)')
    for root, dirs, _names in os.walk(ep_dir, topdown=False):   # 남은 빈 폴더 정리(파일은 PC 도구가 목록대로 지움)
        for dn in dirs:
            try:
                os.rmdir(Path(root) / dn)
            except OSError:
                pass
    try:
        os.rmdir(ep_dir)
    except OSError:
        pass
    say(f'[회차 자료] PC로 옮김 확인({time.monotonic() - t0:.1f} s) → Pi에서 지워짐')
    return 'pulled'


def stop_file(a):
    return (a.out_root / 'STOP').exists()


def ask_stand_up():
    """누운 캔 → 사람이 세우고 엔터(True) / q(False). 터미널 아니면 False."""
    if not sys.stdin.isatty():
        return False
    say('*** 캔이 누워 있습니다. 누운 캔 집기는 아직 없습니다(search_spin 종료 7). 세워 놓고 엔터 → 계속, q 엔터 → 끝 ***')
    try:
        ans = sys.stdin.readline()
    except (OSError, ValueError):
        return False
    return ans.strip().lower() != 'q' and STATE['stop'] is None


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--episodes', type=int, required=True, help='회차 수(사용자가 정함)')
    ap.add_argument('--item', default='coke250')
    ap.add_argument('--back-min', type=float, default=0.25,
                    help='뒤로 가는 최소(m). 내려놓은 캔은 차체 중심 앞 약 .21 m → .25면 .46 m(찾기 거리 .35~.90 안)')
    ap.add_argument('--back-max', type=float, default=0.50, help='뒤로 가는 최대(m). .50이면 캔이 약 .71 m')
    ap.add_argument('--turn-min', type=float, default=30.0, help='회전 최소(도)')
    ap.add_argument('--search-dir', default='random', choices=['random', 'left', 'right'],
                    help='SEARCH-DIR-01(사용자 12-11 "둘다 랜덤으로"): 찾기 회전 방향. random이면 회차마다 무작위(출발 회전 부호와 따로)')
    ap.add_argument('--turn-max', type=float, default=180.0, help='회전 최대(도), 부호는 무작위')
    ap.add_argument('--guard-wait', type=float, default=120.0,
                    help='근접 물체가 비키기를 기다리는 최대 시간(s). 사용자 12-10: 2분 안에 비면 계속, 지나면 정지')
    ap.add_argument('--max-consec-fail', type=int, default=2, help='잡기 실패(9·14·3)가 잇달아 이만큼이면 멈춤(사용자 12-10)')
    ap.add_argument('--min-free-mb', type=float, default=1000.0, help='회차 시작 전 Pi 디스크 여유 하한(MB, 명령서 1-0)')
    ap.add_argument('--seed', type=int, default=None, help='무작위 seed(없으면 시각). session.json에 남김')
    ap.add_argument('--lying', default='pick', choices=['pick', 'ask', 'off'],
                    help='LYING-TEACH-01(12-11 사용자): 세운 캔을 못 찾았을 때 pick = 누운 캔 집기(기본), ask = 누운 캔 찾기만·사람이 세움(옛 동작), '
                         'off = 누운 캔 안 봄')
    ap.add_argument('--no-lying-check', action='store_true', help='= --lying off(옛 인자)')
    ap.add_argument('--yolo', action='store_true', help='YOLO-LINK-01: search_spin --yolo로 찾기 확인 후보 정체를 PC yolo_item_node에 확인(기본 꺼짐, PC에서 run_node.sh 먼저)')
    ap.add_argument('--search-spin', type=Path, default=BASE / 'search_spin.py')
    ap.add_argument('--python', default=sys.executable)
    ap.add_argument('--out-root', type=Path, default=BASE / 'auto_teach')
    ap.add_argument('--data-root', type=Path, default=Path('/dev/shm/auto_teach'), help='회차 자료 폴더(RAM). PC가 가져간 뒤 지움')
    ap.add_argument('--frames-hz', type=float, default=2.0, help='접근 장면 저장 빈도(Hz, 0이면 저장 안 함, 최대 5)')
    ap.add_argument('--no-transfer', action='store_true', help='회차마다 PC 옮기기를 기다리지 않음(자료는 data-root에 남음)')
    ap.add_argument('--min-data-free-mb', type=float, default=300.0,
                    help='회차 시작 전 data-root(RAM) 여유 하한(MB). RAM이 차면 Pi가 멈출 수 있어 둔 안전 장치')
    ap.add_argument('--guard-learn-episodes', type=int, default=5, help='지형 배우기 회차 수(사용자 12-10 "처음 5회차"), 그 뒤 고정')
    a = ap.parse_args(argv)
    if a.episodes < 1 or not (0 < a.back_min <= a.back_max) or not (0 <= a.turn_min <= a.turn_max <= 360) or a.max_consec_fail < 1 \
            or not (0 < a.guard_wait < float('inf')) or not (0 <= a.frames_hz <= 5) or a.guard_learn_episodes < 0:
        ap.error('--episodes ≥1, 0 < back-min ≤ back-max, 0 ≤ turn-min ≤ turn-max ≤ 360, max-consec-fail ≥1, 0 < guard-wait(유한), '
                 '0 ≤ frames-hz ≤ 5, guard-learn-episodes ≥ 0')
    if not a.search_spin.exists():
        ap.error(f'search_spin 없음: {a.search_spin}')
    if a.no_lying_check:
        a.lying = 'off'
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, on_signal)
    seed = a.seed if a.seed is not None else int(time.time())
    rng = random.Random(seed)
    SDIR_RNG = random.Random(seed ^ 0x5D1)   # SEARCH-DIR-01: 찾기 방향 전용(기존 rng 순서 그대로)
    sess = a.out_root / time.strftime('%Y%m%dT%H%M%S')
    sess.mkdir(parents=True, exist_ok=True)
    STATE['log'] = open(sess / 'auto_teach.log', 'a')
    (sess / 'session.json').write_text(json.dumps(dict(argv=sys.argv[1:] if argv is None else argv, seed=seed,
                                                      search_spin=str(a.search_spin), t=time.strftime('%Y-%m-%dT%H:%M:%S')),
                                                 ensure_ascii=False, indent=1))
    epf = open(sess / 'episodes.jsonl', 'a')
    say(f'[자동 교사] 세션 {sess} seed {seed}, 회차 {a.episodes}, 뒤로 {a.back_min}~{a.back_max} m, 회전 ±{a.turn_min:.0f}~{a.turn_max:.0f}°, '
        f'연속 실패 {a.max_consec_fail}번이면 멈춤, 근접 물체 {a.guard_wait:g} s 안 비키면 멈춤, '
        f'누운 캔 {dict(pick="집기", ask="찾기만(사람이 세움)", off="안 봄")[a.lying]}. 멈추려면 Ctrl+C 또는 touch {a.out_root / "STOP"}')
    gmap = sess / 'guard_map.json'
    sess_data = a.data_root / sess.name
    say(f'[자동 교사] 회차 자료 {sess_data}(접근 장면 {a.frames_hz:g} Hz, '
        f'{"회차마다 PC 옮기기 기다림(PC: auto_teach_pull.py)" if not a.no_transfer else "PC 옮기기 안 기다림"}), '
        f'지형 배우기 1~{a.guard_learn_episodes}회차 뒤 고정, 지형 칸 {gmap}')
    consec, n_ok, n_fail, why_end = 0, 0, 0, None
    n_ok_lying = 0
    first_or = ['standing']   # LYING-TEACH-01: 다음 회차에 먼저 시도할 자세(앞 회차에서 캔을 찾은 자세)
    n_pulled = n_kept = 0
    for ep in range(1, a.episodes + 1):
        if STATE['stop'] or stop_file(a):
            why_end = STATE['stop'] or 'STOP 파일'; break
        free = shutil.disk_usage(str(HOME)).free / 1e6
        if free < a.min_free_mb:
            why_end = f'Pi 디스크 여유 {free:.0f} MB < {a.min_free_mb:.0f} MB(사진 옮기기: PC pull_photos.sh)'; break
        try:
            a.data_root.mkdir(parents=True, exist_ok=True)
            dfree = shutil.disk_usage(str(a.data_root)).free / 1e6
        except OSError as e:
            why_end = f'회차 자료 폴더 {a.data_root} 못 씀: {e}'; break
        if dfree < a.min_data_free_mb:
            why_end = f'회차 자료 폴더 여유 {dfree:.0f} MB < {a.min_data_free_mb:.0f} MB(PC로 옮기기: auto_teach_pull.py)'; break
        ep_dir = sess_data / f'ep_{ep:03d}'
        learn = ep <= a.guard_learn_episodes
        common = ['--guard', '--guard-wait', f'{a.guard_wait:g}', '--guard-map', str(gmap),
                  '--guard-learn-near' if learn else '--guard-freeze', '--photo-dir', str(ep_dir / 'photos')]
        yolo_args = ['--yolo'] if a.yolo else []   # YOLO-LINK-01(Lv3 승인 73193a44): 물품 찾기(집기·누운 캔 찾기)에만, 뒤로·회전에는 안 붙임
        sdir = a.search_dir if a.search_dir != 'random' else SDIR_RNG.choice(('left', 'right'))   # SEARCH-DIR-01: 따로 난수(기존 뒤로·회전 순서 그대로)
        dir_args = ['--search-dir', sdir]
        pick_args = ['--pick', '--item', a.item, '--orientation', 'standing', '--rounds', '1'] + common + yolo_args + dir_args
        lpick_args = ['--pick', '--item', a.item, '--orientation', 'lying', '--shape', 'measured', '--rounds', '1'] + common + yolo_args + dir_args   # LYING-TEACH-01
        if a.frames_hz > 0:
            pick_args += ['--approach-frames', str(ep_dir / 'approach'), '--approach-hz', f'{a.frames_hz:g}']
            lpick_args += ['--approach-frames', str(ep_dir / 'approach_lying'), '--approach-hz', f'{a.frames_hz:g}']
        row = dict(ep=ep, t0=time.strftime('%Y-%m-%dT%H:%M:%S'), seed=seed, free_mb=round(free), data_free_mb=round(dfree),
                   guard='learn' if learn else 'freeze', ep_dir=str(ep_dir), search_dir=sdir)
        say(f'===== 회차 {ep}/{a.episodes} (연속 실패 {consec}, 지형 {"배우기" if learn else "고정"}) =====')
        reps = []

        def episode():
            nonlocal consec, n_ok, n_fail, n_ok_lying
            if a.lying == 'pick':   # LYING-TEACH-01: 세운 캔·누운 캔 집기를 한 회차에서(앞 회차에서 찾은 자세부터)
                order = [first_or[0]] + [o for o in ('standing', 'lying') if o != first_or[0]]
                rc, orient, tried = 3, None, []
                for o in order:
                    if STATE['stop']:
                        break
                    if o == 'standing':
                        rc, rep = run_ss(a, pick_args, f'{ep} 집기(세운 캔)'); row.update(pick_rc=rc, pick_report=rep)
                    else:
                        rc, rep = run_ss(a, lpick_args, f'{ep} 집기(누운 캔)'); row.update(lying_rc=rc, lying_report=rep)
                    reps.append(rep); tried.append([o, rc]); orient = o
                    if rc != 3:
                        break
                row.update(tried=tried, orientation=orient if rc != 3 else None)
                if rc != 3 and orient:
                    first_or[0] = orient
                ko = '누운 캔' if orient == 'lying' else '세운 캔'
                if rc == 0:
                    consec = 0; n_ok += 1; row['outcome'] = 'held'
                    if orient == 'lying':
                        n_ok_lying += 1; row['outcome'] = 'held_lying'
                elif rc in FAIL_CODES:
                    consec += 1; n_fail += 1
                    row['outcome'] = 'not_found' if rc == 3 else ({9: 'empty_lying', 14: 'skip_lying'}[rc] if orient == 'lying'
                                                                   else {9: 'empty', 14: 'measure_fail'}[rc])
                else:
                    row['outcome'] = 'stop'
                    return f'search_spin 종료 코드 {rc}({ko} 집기; 4 정지·5 회전/전진/후진 막힘·2 시작 거부·130 Ctrl+C 등) → 보고서 확인'
                row['consec_fail'] = consec
                if consec >= a.max_consec_fail:
                    return f'잡기 실패 연속 {consec}번'
                return back_turn(rc)
            rc, rep = run_ss(a, pick_args, f'{ep} 집기'); reps.append(rep)
            row.update(pick_rc=rc, pick_report=rep)
            if rc == 3 and a.lying == 'ask' and not STATE['stop']:
                lrc, lrep = run_ss(a, ['--item', a.item, '--orientation', 'lying', '--rounds', '1'] + common + yolo_args + dir_args, f'{ep} 누운 캔 찾기'); reps.append(lrep)
                row.update(lying_rc=lrc, lying_report=lrep)
                if lrc == 0:
                    row['outcome'] = 'lying'
                    return None if ask_stand_up() else '누운 캔(누운 캔 집기 없음)'   # 세운 뒤 다음 회차(실패로 세지 않음)
                if lrc not in (0, 3):
                    row['outcome'] = 'stop'
                    return f'누운 캔 찾기 종료 코드 {lrc}'
            if rc == 0:
                consec = 0; n_ok += 1; row['outcome'] = 'held'
            elif rc in FAIL_CODES:
                consec += 1; n_fail += 1; row['outcome'] = {9: 'empty', 14: 'measure_fail', 3: 'not_found'}[rc]
            else:
                row['outcome'] = 'stop'
                return f'search_spin 종료 코드 {rc}(4 정지·5 회전/전진/후진 막힘·2 시작 거부·130 Ctrl+C 등) → 보고서 확인'
            row['consec_fail'] = consec
            if consec >= a.max_consec_fail:
                return f'잡기 실패 연속 {consec}번'
            return back_turn(rc)

        def back_turn(rc):
            """뒤로 x m·제자리 회전 ±θ(세운 캔·누운 캔 같음). 못 찾음(3)·마지막 회차·멈춤이면 안 함."""
            if rc != 3 and ep < a.episodes and not STATE['stop'] and not stop_file(a):
                back = round(rng.uniform(a.back_min, a.back_max), 3)
                turn = round(rng.uniform(a.turn_min, a.turn_max) * rng.choice((-1, 1)), 1)
                row.update(back_m=back, turn_deg=turn)
                brc, brep = run_ss(a, ['--move', f'{-back:.3f}'] + common, f'{ep} 뒤로 {back} m'); reps.append(brep)
                row['back_rc'] = brc
                if brc != 0:
                    return f'뒤로 가기 종료 코드 {brc}(5 = 뒤가 막힘)'
                tried = []
                for deg in (turn, -turn):
                    if STATE['stop']:
                        break
                    trc, trep = run_ss(a, ['--turn', f'{deg:.1f}'] + common, f'{ep} 회전 {deg}°'); reps.append(trep)
                    tried.append([deg, trc])
                    if trc != 5:
                        break
                row['turn_tried'] = tried
                last = tried[-1][1] if tried else None
                if last not in (0, 5, None):
                    return f'회전 종료 코드 {last}'
                if last == 5:
                    say('회전 양쪽 다 막힘 → 회전 없이 다음 회차')
            return None

        why_end = episode()
        row['t1'] = time.strftime('%Y-%m-%dT%H:%M:%S')
        # 회차 자료 정리·PC 옮기기(사용자 12-10: 옮기는 동안 로봇은 정지 — 사이클 안에 넣음)
        row['moved_reports'] = move_reports(reps, ep_dir / 'reports')
        try:
            ep_dir.mkdir(parents=True, exist_ok=True)
            (ep_dir / 'row.json').write_text(json.dumps(row, ensure_ascii=False, indent=1))
            nf, nb, msha = write_manifest(ep_dir)
            row.update(data_files=nf, data_mb=round(nb / 1e6, 2), manifest_sha256=msha)
            say(f'[회차 자료] {ep_dir}: 파일 {nf}개 {nb / 1e6:.1f} MB, manifest {msha[:12]}')
            if a.no_transfer:
                row['transfer'] = 'kept'; n_kept += 1
            else:
                row['transfer'] = wait_pulled(a, ep_dir)
                if row['transfer'] == 'pulled':
                    n_pulled += 1
                else:
                    n_kept += 1
                    why_end = why_end or (STATE['stop'] or 'STOP 파일')
        except OSError as e:
            row['transfer'] = f'error {e}'
            why_end = why_end or f'회차 자료 정리 실패: {e}'
        epf.write(json.dumps(row, ensure_ascii=False) + '\n'); epf.flush()
        if why_end:
            break
    else:
        why_end = '정한 회차 끝'
    if STATE['stop'] and not why_end.startswith(('SIG', 'STOP')):
        why_end = f'{STATE["stop"]} ({why_end})'
    summ = dict(end=why_end, held=n_ok, held_lying=n_ok_lying, lying=a.lying, failed=n_fail, episodes_pulled=n_pulled, episodes_left_on_pi=n_kept, data_root=str(sess_data),
                guard_map=str(gmap), t=time.strftime('%Y-%m-%dT%H:%M:%S'))
    (sess / 'summary.json').write_text(json.dumps(summ, ensure_ascii=False, indent=1))
    say(f'[자동 교사] 끝: {why_end}. 잡음 {n_ok}(누운 캔 {n_ok_lying})·실패 {n_fail}. 기록 {sess}. 회차 자료 PC로 {n_pulled}회차'
        + (f', Pi에 남음 {n_kept}회차({sess_data})' if n_kept else ''))
    return 0 if why_end == '정한 회차 끝' else 1


if __name__ == '__main__':
    sys.exit(main())
