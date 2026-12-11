#!/usr/bin/env python3
"""MISSION-RUN-V1 (B2, 12-10): PC 미션 실행기 — 물품 여러 개를 차례로 Pi search_spin.py --pick --bin 1회씩 실행한다.

- PC는 /cmd_vel·/robot_task를 직접 내지 않는다. 한 번에 Pi 실행 하나만(ssh), 끝난 종료 코드로 다음을 정한다.
- 순서(사용자 0-CW ⑤): 물품마다 search_spin --bin이 "수거함 먼저 찾기 → 물품 집기 → 지나온 길 되짚어 운반 → 앞 입구로 넣기"를 한다.
- 집기는 세운 물품만(Lv3 DEMO-FRONT-SMOOTH-01 (d)): lying은 실행하지 않고 'refused_not_approved'로 기록한다.
- 기본은 --dry(명령만 출력). 실제 실행은 --run이 있을 때만이다. 첫 실물 --bin은 따로 Lv3 승인이 필요하다
  (사용자 "로봇 사용 가능", coke 세움 1회, --bin-max-carry 1.5, arm_watch, 재시도 없음).
- 종료 코드 정책(POLICY, Lv3 M4 근거표 MISSION_RUN_V1_FIX.md): 0 다음 물품 / 3·8·14 그 물품 건너뜀(팔 안 움직임) /
  9(판정상 빈손이나 잡음 판정은 참고용 → 물품이 그리퍼에 있을 수 있음)·나머지·모르는 코드·Ctrl+C = 미션 정지 /
  255(ssh 실패·끊김) = 로봇 상태 모름, 사람 확인.
- Lv3 M1: --run 시작과 매 물품 전에 Pi search_spin.py·그리퍼 표 SHA를 읽어 승인값(APPROVED_PI_SHA)과 다르면 정지.
- Lv3 M3: 수거함 식별(B2b) 승인 전에는 --run이 물품 1개만 받는다.
- 한계: search_spin의 수거함 찾기는 모양(높이·폭)만 보고 어느 수거함인지(can/pet/pack 태그) 가리지 않는다 →
  수거함이 여럿이면 다른 칸에 넣을 수 있다(B2b 과제). Nav2는 쓰지 않는다(실물 Nav2 미승인).
사용:
  python3 mission_run.py --items coke250:standing,pokeball_soda220_label:standing,chocoemong190_choco:standing          (dry)
  python3 mission_run.py --items coke250:standing --run    (Lv3 승인·사용자 "로봇 사용 가능" 뒤)
"""
import argparse
import json
import os
from pathlib import Path
import shlex
import subprocess
import sys
import time

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
OUT_ROOT = ROOT / 'artifacts/mission_run_v1'
PI_DEFAULT = 'pa23@pa23.local'
BASE = ('source ~/p3_capture_runtime_v13l/capture_env_v2t.bash && cd ~/p3_demo_search && '
        'ROS_LOG_DIR=/dev/shm/ros_log python3 search_spin.py')
ITEMS = ('coke250', 'pokeball_soda220_label', 'pokeball_soda220_nolabel', 'chocoemong190_choco', 'chocoemong190_matcha')
APPROVED_ORIENTATIONS = ('standing',)
RUN_MAX_ITEMS = 1          # Lv3 M3: B2b(수거함 식별) 승인 전
APPROVED_PI_SHA = {        # Lv3 M1: Pi ~/p3_demo_search 파일이 이 값과 같을 때만 실행
    'search_spin.py': '42d5374366e7601be3bfe48436defa34b1ef0b781ef34953abe87d285bb5cf71',
    'gripper_tip_table_v1.json': '8a361a05d759b7aca8f713090100d58a2570dbbd4f2a49bdc4daf58770360d47'}
PI_SHA_CMD = 'cd ~/p3_demo_search && sha256sum search_spin.py gripper_tip_table_v1.json'
# 종료 코드 → (분류, 설명). search_spin.py 42d53743(Lv3 N1 반영본) 문서·return 기준.
POLICY = {
    0: ('done', '넣음'),
    3: ('skip', '수거함 또는 물품 못 찾음(팔 안 움직임)'),
    8: ('skip', 'IK 범위 밖 → 팔 안 움직임'),
    14: ('skip', '집기 전 측정 실패(다시 재기·마지막 재기) → 팔 안 내림'),
    255: ('unknown', 'ssh 실패·연결 끊김 → 로봇 상태 모름, 사람 확인 필요'),
}
STOP_NOTES = {
    2: '시작 거부(설정·센서·표)', 9: '판정상 빈손이나 잡음 판정은 참고용 → 그리퍼에 물품이 있을 수 있음, 사람 확인', 4: '운반 중 막힘·전류·센서(든 채 정지 — 팔 아래 받치기)',
    5: '회전·전진 안전 거부', 6: '집기 자리 재관측 실패', 7: '팔이 정면·B 자세 아님 또는 집기 미허용 자세',
    11: 'Pi가 든 물품을 봄/운반 자세 없음(내려놓음)', 12: '운반 길이 상한 넘음(내려놓음)',
    13: '정렬점에서 수거함 다시 보기 실패(내려놓음)', 130: 'Ctrl+C·연결 끊김·SIGTERM'}


def classify(rc):
    if rc in POLICY:
        return POLICY[rc]
    return 'stop', STOP_NOTES.get(rc, f'모르는 종료 코드 {rc}')


def parse_items(spec):
    out = []
    for tok in spec.split(','):
        tok = tok.strip()
        if not tok:
            continue
        item, _, ori = tok.partition(':')
        ori = ori or 'standing'
        if item not in ITEMS or ori not in ('standing', 'lying'):
            raise ValueError(f'목록 밖 물품/자세: {tok}')
        out.append((item, ori))
    if not out:
        raise ValueError('물품이 없음')
    if len({i for i, _ in out}) != len(out):
        raise ValueError('같은 물품이 두 번 있음')
    return out


def pi_command(item, ori, max_carry):
    if not 0.3 <= max_carry <= 3.0:
        raise ValueError('--bin-max-carry 0.3..3.0 m만')
    return f'{BASE} --pick --item {item} --orientation {ori} --bin --bin-max-carry {max_carry:g}'


def parse_sha(out):
    got = {}
    for line in out.splitlines():
        parts = line.split()
        if len(parts) == 2 and len(parts[0]) == 64:
            got[parts[1]] = parts[0]
    return got


def pi_sha_ok(reader):
    """reader() -> sha256sum 출력(문자열) 또는 None. 승인값과 모두 같아야 True."""
    try:
        out = reader()
    except Exception as e:      # noqa: BLE001 — 읽기 실패 = 불일치(fail-closed)
        return False, f'Pi SHA 읽기 실패: {e}'
    got = parse_sha(out or '')
    bad = {k: got.get(k) for k, v in APPROVED_PI_SHA.items() if got.get(k) != v}
    return (not bad), ('Pi SHA 일치' if not bad else f'Pi SHA 불일치: {bad}')


def ssh_sha_reader(pi):
    def read():
        r = subprocess.run(['ssh', pi, PI_SHA_CMD], capture_output=True, text=True, timeout=30)
        if r.returncode:
            raise RuntimeError(f'ssh exit {r.returncode}')
        return r.stdout
    return read


def ssh_runner(pi):
    def run(cmd):
        host = pi.split('@')[-1]
        for _ in range(10):
            if subprocess.call(['getent', 'hosts', host], stdout=subprocess.DEVNULL) == 0:
                break
            time.sleep(1)
        else:
            return 255
        return subprocess.call(['ssh', '-tt', pi, 'bash -lc ' + shlex.quote(cmd)])
    return run


def run_mission(items, runner, log, max_carry=1.5, clock=time.time, sha_reader=None, max_items=RUN_MAX_ITEMS):
    """runner(cmd) -> 종료 코드. 한 번에 하나, 정지 분류가 나오면 남은 물품은 실행하지 않는다.
    sha_reader가 있으면 매 물품 전에 Pi SHA를 대조한다(Lv3 M1). 물품 수는 max_items 이하(Lv3 M3)."""
    if len(items) > max_items:
        raise ValueError(f'물품 {len(items)}개 > {max_items}개(수거함 식별 B2b 승인 전, Lv3 M3)')
    results = []
    stopped = None
    for item, ori in items:
        if not stopped and sha_reader is not None and ori in APPROVED_ORIENTATIONS:
            ok, note = pi_sha_ok(sha_reader)
            log(dict(event='pi_sha', item=item, ok=ok, note=note))
            if not ok:
                stopped = note
        if stopped:
            results.append(dict(item=item, orientation=ori, status='not_run', why=f'미션 정지 뒤({stopped})'))
            continue
        if ori not in APPROVED_ORIENTATIONS:
            results.append(dict(item=item, orientation=ori, status='refused_not_approved',
                                why='집기는 세운 물품만(Lv3 DEMO-FRONT-SMOOTH-01 (d))'))
            continue
        cmd = pi_command(item, ori, max_carry)
        t0 = clock()
        log(dict(event='start', item=item, orientation=ori, cmd=cmd, t=t0))
        try:
            rc = runner(cmd)
        except KeyboardInterrupt:
            rc = 130
        kind, note = classify(rc)
        rec = dict(item=item, orientation=ori, rc=rc, status=kind, why=note, seconds=round(clock() - t0, 1))
        results.append(rec)
        log(dict(event='end', **rec))
        if kind in ('stop', 'unknown'):
            stopped = f'종료 {rc}: {note}'
    summary = dict(placed=[r['item'] for r in results if r['status'] == 'done'],
                   skipped=[r['item'] for r in results if r['status'] == 'skip'],
                   refused=[r['item'] for r in results if r['status'] == 'refused_not_approved'],
                   not_run=[r['item'] for r in results if r['status'] == 'not_run'],
                   unknown_robot_state=[r['item'] for r in results if r['status'] == 'unknown'],
                   stopped=stopped, results=results)
    log(dict(event='summary', **summary))
    return summary


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--items', required=True, help='item:orientation,... (orientation 생략 = standing)')
    p.add_argument('--bin-max-carry', type=float, default=1.5)
    p.add_argument('--run', action='store_true', help='실제 Pi 실행(없으면 dry: 명령만 출력)')
    p.add_argument('--pi', default=os.environ.get('P3_PI', PI_DEFAULT))
    a = p.parse_args(argv)
    items = parse_items(a.items)
    if a.run and len(items) > RUN_MAX_ITEMS:
        print(f'--run은 물품 {RUN_MAX_ITEMS}개만(수거함 식별 B2b 승인 전, Lv3 M3) → 실행 안 함'); return 2
    if not a.run:
        for item, ori in items:
            ok = ori in APPROVED_ORIENTATIONS
            print(json.dumps(dict(item=item, orientation=ori,
                                  cmd=pi_command(item, ori, a.bin_max_carry) if ok else None,
                                  note=None if ok else '실행 안 함: 세운 물품만'), ensure_ascii=False))
        print('(dry: 아무것도 실행하지 않음. 실제 실행은 --run, Lv3 승인·사용자 "로봇 사용 가능" 뒤)')
        return 0
    out = OUT_ROOT / time.strftime('%Y%m%dT%H%M%S')
    out.mkdir(parents=True, exist_ok=False)
    f = open(out / 'mission.jsonl', 'x', buffering=1)

    def log(rec):
        f.write(json.dumps(rec, ensure_ascii=False) + '\n')
        print('[mission]', json.dumps(rec, ensure_ascii=False), flush=True)
    try:
        s = run_mission(items, ssh_runner(a.pi), log, a.bin_max_carry, sha_reader=ssh_sha_reader(a.pi))
    finally:
        f.close()
    return 0 if not s['stopped'] else 1


if __name__ == '__main__':
    sys.exit(main())
