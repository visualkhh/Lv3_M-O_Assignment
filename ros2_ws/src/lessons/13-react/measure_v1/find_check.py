#!/usr/bin/env python3
"""MEASURE-1212 (12-12 사용자 "추가 측정 2~8 내가 진행할거니까 … 명령어만 줘"): 찾기 한 번 + 기록(PC에서 실행).

Pi에서 미션 임시 폴더 search_spin.py를 **찾기만**(--approach·--pick·--bin·--mem 없음, --rounds 1) 한 번 돌린다.
- 로봇 동작(Codex R1 12-12로 실제 코드대로 고쳐 적음):
  · 바퀴: 그 자리 회전 한 바퀴(odom 약 400°)까지만. --rounds 1이라 못 찾아도 전진·후진 재배치(relocate)·돌아다니기 없음.
  · 팔: 시작 때 정면 설계 자세 근처면 그 자세로 조금 맞춤(snap_home). 잘린·먼 물체 의심이면 정면에서 j4만 −0.20 숙여 보고 정면으로 복귀(cut_look).
    미션 찾기와 같은 동작이고 그 밖의 팔·그리퍼 명령은 없음.
- 실행 전 Pi 임시 폴더 파일 SHA를 미션 실행기 승인표(mission_run.APPROVED_PI_SHA)와 대조, 다르면 실행 안 함.
- 쓰는 곳 두 가지:
  ① 위치 오차(평면 x·y만, 높이 z·카메라 3D·TF 시각 오차는 검증 안 함): --x --y에 줄자로 잰 물품 중심 위치(시작 때 차체 기준 m, x 앞 · y 왼쪽, 두 바퀴 축 가운데부터)를 주면
     search_spin이 찾은 물품 중심(odom)을 시작 자세 기준으로 바꿔 차이(mm)를 적는다.
  ② 대상 판단 단위 시험: --scene normal|ambiguous|absent. 판정은 PR #7 docs/01 §3·§5 v1 규칙(아래 EXPECT)대로만 적는다.
- 기록: artifacts/measure_20261212/find_check.csv 한 줄 + Pi 사진·json을 같은 run 폴더로 가져옴.
"""
import argparse
import csv
import json
import math
import os
import shlex
import subprocess
import sys
import time

R = os.path.expanduser('~/waffle-mpx-lyrical')
OUT = os.path.join(R, 'artifacts', 'measure_20261212')
PI = os.environ.get('P3_PI', 'pa23@pa23.local')
PI_DIR = '~/p3_firstview_test_362b9b57'          # 미션 승인 판(mission_run BASE와 같음)
ENV = 'source ~/p3_capture_runtime_v13l/capture_env_v2t.bash'
PHOTO_ROOT = '~/p3_measure_1212'                 # 이 도구 회차 사진(Pi), 끝나면 PC로 복사

# PR #7 docs/01 v1: 모호(같은 종류 2개 이상) = 보류가 정답, 부재 = 팔 동작 없이 못 찾음(종료 3)이 정답.
EXPECT = {
    'pos': ('found', '찾음(종료 0)'),
    'normal': ('found', '찾음(종료 0)'),
    'ambiguous': ('hold', '보류(v1 정답). 지금 코드는 가까운 것을 찾음 → 종료 0이면 오답으로 적힘'),
    'absent': ('notfound', '못 찾음(종료 3)'),
}
FIELDS = ['t', 'scene', 'item', 'orientation', 'rc', 'run', 'found', 'est_x', 'est_y', 'tape_x', 'tape_y',
          'err_xy_mm', 'expect', 'correct', 'yolo', 'note']


def pi_sha_ok():
    """미션 실행기와 같은 방식으로 Pi 임시 폴더 파일 SHA를 승인표와 대조(fail-closed)."""
    sys.path.insert(0, os.path.join(R, 'lessons', '13-react', 'mission_run_v2'))
    import mission_run as MR
    if MR.BASE.find(PI_DIR) < 0:
        return False, f'미션 실행기 폴더가 {PI_DIR}가 아님'
    sha_ok, _confirmed, note = MR.pi_state(MR.ssh_reader(PI, MR.PI_STATE_CMD))
    return sha_ok, note


def ssh(cmd, **kw):
    return subprocess.run(['ssh', '-o', 'ConnectTimeout=8', '-o', 'BatchMode=yes', PI, cmd], **kw)


def to_start_frame(start_xyyaw, target_xy):
    """odom 점 → 시작 차체 기준(x 앞, y 왼쪽)."""
    x0, y0, th = start_xyyaw
    dx, dy = target_xy[0] - x0, target_xy[1] - y0
    c, s = math.cos(th), math.sin(th)
    return c * dx + s * dy, -s * dx + c * dy


def judge(scene, rc):
    exp = EXPECT[scene][0]
    if exp == 'found':
        return rc == 0
    if exp == 'notfound':
        return rc == 3
    return False   # 모호: 지금 코드에 보류 동작이 없어 종료 0(가까운 것)·3 모두 v1 정답(보류)이 아님


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--scene', choices=list(EXPECT), default='pos')
    ap.add_argument('--item', required=True, help='coke250 · pokeball_soda220_label · chocoemong190_choco 등 미션 물품 key')
    ap.add_argument('--orientation', choices=['standing', 'lying'], default='standing')
    ap.add_argument('--x', type=float, default=None, help='줄자: 물품 중심 앞 거리(m, 두 바퀴 축 가운데부터)')
    ap.add_argument('--y', type=float, default=None, help='줄자: 물품 중심 왼쪽 거리(m, 오른쪽은 −)')
    ap.add_argument('--no-yolo', action='store_true', help='YOLO 노드 없이(기본은 미션과 같이 --yolo)')
    ap.add_argument('--note', default='')
    ap.add_argument('--dry', action='store_true', help='Pi 명령만 보여 주고 실행 안 함')
    a = ap.parse_args(argv)
    if a.scene == 'pos' and (a.x is None or a.y is None):
        print('위치 오차(--scene pos)는 --x --y(줄자 값, m)가 필요합니다'); return 2
    if a.scene == 'absent' and (a.x is not None):
        print('부재 장면은 --x --y를 주지 않습니다'); return 2

    tag = time.strftime('%Y%m%dT%H%M%S')
    pdir = f'{PHOTO_ROOT}/{tag}'
    cmd = (f'{ENV} && cd {PI_DIR} && ROS_LOG_DIR=/dev/shm/ros_log python3 search_spin.py '
           f'--item {shlex.quote(a.item)} --orientation {a.orientation} --rounds 1 --photo-dir {pdir}'
           + ('' if a.no_yolo else ' --yolo'))
    print(f'[측정] 장면 {a.scene} · {a.item} {a.orientation} · 바퀴는 그 자리 회전만, 팔은 잘린 의심 때 j4만 숙였다 복귀(이상하면 Ctrl+C)')
    print('[Pi] ' + cmd)
    if a.dry:
        return 0
    ok_sha, note = pi_sha_ok()
    print(f'[Pi 판] {note}')
    if not ok_sha:
        print('Pi 임시 폴더 판이 승인표와 달라 실행하지 않습니다'); return 2
    rc = subprocess.call(['ssh', '-t', '-o', 'ConnectTimeout=8', PI, 'bash -lc ' + shlex.quote(cmd)])

    os.makedirs(OUT, exist_ok=True)
    loc = os.path.join(OUT, tag)
    os.makedirs(loc, exist_ok=True)
    subprocess.call(['scp', '-q', '-r', f'{PI}:{pdir}/.', loc])
    metas = []
    for f in sorted(os.listdir(loc)):
        if f.endswith('.json') and not f.endswith('_scan.json'):
            try:
                metas.append(json.load(open(os.path.join(loc, f))))
            except (OSError, ValueError):
                pass
    run = next((m.get('run') for m in metas if m.get('run')), '')
    if run:
        for n in (f'pick_{run}.json', f'console_{run}.log'):
            subprocess.call(['scp', '-q', f'{PI}:~/p3_demo_search/reports/{n}', loc])
    start = next((m for m in metas if m.get('tag') == 'start' and m.get('kind') != 'bin'), None)
    found = next((m for m in metas if m.get('tag') == 'found' and m.get('kind') != 'bin'), None)
    tgt = ((found or {}).get('extra') or {}).get('target')
    est = None
    if start and tgt and start.get('odom_xyyaw'):
        est = to_start_frame(start['odom_xyyaw'], tgt)
    err = None
    if est and a.x is not None and a.y is not None:
        err = round(1000 * math.hypot(est[0] - a.x, est[1] - a.y), 1)
    ok = judge(a.scene, rc)
    row = dict(t=tag, scene=a.scene, item=a.item, orientation=a.orientation, rc=rc, run=run,
               found=int(found is not None), est_x=None if not est else round(est[0], 3),
               est_y=None if not est else round(est[1], 3), tape_x=a.x, tape_y=a.y, err_xy_mm=err,
               expect=EXPECT[a.scene][1], correct=int(ok), yolo=int(not a.no_yolo),
               note=('오답: v1 정답=보류, 코드에 보류 동작 없음' + (f' · {a.note}' if a.note else '')) if a.scene == 'ambiguous' else a.note)
    path = os.path.join(OUT, 'find_check.csv')
    new = not os.path.exists(path)
    with open(path, 'a', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=FIELDS)
        if new:
            w.writeheader()
        w.writerow(row)
    print(f'\n[측정 결과] 종료 {rc} · run {run or "없음"} · 찾음 {"예" if found else "아니오"}')
    if est:
        print(f'  로봇이 계산한 물품 중심(시작 차체 기준): x {est[0]:.3f} m, y {est[1]:+.3f} m')
    if err is not None:
        print(f'  줄자 x {a.x:.3f}, y {a.y:+.3f} → 평면(x·y) 위치 오차 {err:.0f} mm (높이·카메라 3D 오차 아님)')
    print(f'  판정 기준: {EXPECT[a.scene][1]} → {"맞음" if ok else "틀림"}')
    print(f'  기록: {path} (사진·json {loc})')
    return 0


if __name__ == '__main__':
    sys.exit(main())
