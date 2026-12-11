#!/usr/bin/env python3
"""PC에서 실행(12-10 사용자 "회차가 끝날 때마다 옮기고 Pi 안 자료는 지워서 가용 용량 유지"): 자동 집기 교사(auto_teach.py)가
회차마다 Pi /dev/shm/auto_teach/<세션>/ep_NNN/ 에 READY를 쓰면 가져와서 PC에서 sha256을 맞춰 보고, 모두 맞을 때만
Pi에서 manifest.json에 적힌 파일만 지운다(그 밖의 파일·폴더는 건드리지 않음). Pi의 auto_teach는 지워질 때까지 로봇을 멈춰 기다린다.

  python3 auto_teach_pull.py              # 계속 돌기(Ctrl+C로 끝). Pi 주소 P3_PI(기본 pa23@pa23.local)
  python3 auto_teach_pull.py --once       # 지금 READY인 것만 한 번

PC 위치: <저장소>/artifacts/auto_teach_data/(이 PC = ~/waffle-mpx-lyrical)<세션>/ep_NNN/ (+ PULLED.json), 기록 pull_log.jsonl.
지우기 조건: (1) PC 사본 manifest.json sha256 = READY 내용 (2) 목록 모든 파일 크기·sha256 일치 (3) Pi에서 다시 manifest sha256 =
READY(그 사이 안 바뀜) (4) 지울 파일 크기 = 목록 크기, 경로가 회차 폴더 안. 하나라도 아니면 지우지 않고 다음 주기에 다시 봄.
"""
import argparse
import hashlib
import json
import os
import shlex
import subprocess
import sys
import time
from pathlib import Path

REMOTE_DELETE = r'''
import hashlib, json, os, sys
ep, msha = os.path.normpath(sys.argv[1]), sys.argv[2]
def sh(p):
    h = hashlib.sha256()
    with open(p, 'rb') as f:
        for b in iter(lambda: f.read(1 << 20), b''):
            h.update(b)
    return h.hexdigest()
mp, rp = os.path.join(ep, 'manifest.json'), os.path.join(ep, 'READY')
try:
    ok = sh(mp) == msha and open(rp).read().strip() == msha
except OSError as e:
    print(json.dumps(dict(ok=False, why='manifest/READY 못 읽음 %r' % (e,)))); sys.exit(0)
if not ok:
    print(json.dumps(dict(ok=False, why='Pi manifest가 PC가 본 것과 다름'))); sys.exit(0)
man = json.load(open(mp))
n, skip = 0, []
for f in man['files']:
    p = os.path.normpath(os.path.join(ep, f['path']))
    if not p.startswith(ep + os.sep):
        skip.append([f['path'], '회차 폴더 밖']); continue
    try:
        if os.path.getsize(p) == f['size']:
            os.remove(p); n += 1
        else:
            skip.append([f['path'], '크기 다름'])
    except FileNotFoundError:
        skip.append([f['path'], '없음'])
os.remove(mp)
os.remove(rp)
for root, dirs, names in os.walk(ep, topdown=False):
    for d in dirs:
        try:
            os.rmdir(os.path.join(root, d))
        except OSError:
            pass
try:
    os.rmdir(ep)
except OSError:
    pass
print(json.dumps(dict(ok=True, deleted=n, skipped=skip)))
'''


def sha256_file(p):
    h = hashlib.sha256()
    with open(p, 'rb') as f:
        for b in iter(lambda: f.read(1 << 20), b''):
            h.update(b)
    return h.hexdigest()


class Remote:
    """원격(ssh, 연결 재사용) 또는 --local(시험: 같은 기계 경로)."""

    def __init__(self, a):
        self.a = a
        cp = os.path.expanduser('~/.ssh/cm_auto_teach_%r@%h:%p')
        self.ssh = ['ssh', '-o', 'ControlMaster=auto', '-o', f'ControlPath={cp}', '-o', 'ControlPersist=600',
                    '-o', 'ConnectTimeout=8', '-o', 'BatchMode=yes']

    def run(self, argv, stdin=None, timeout=120):
        if self.a.local:
            return subprocess.run(argv, input=stdin, capture_output=True, text=True, timeout=timeout)
        return subprocess.run(self.ssh + [self.a.host, shlex.join(argv)], input=stdin, capture_output=True, text=True, timeout=timeout)

    def fetch(self, rdir, ldir):
        ldir.mkdir(parents=True, exist_ok=True)
        if self.a.local:
            src = rdir.rstrip('/') + '/'
            cmd = ['rsync', '-a', '--checksum', src, str(ldir) + '/']   # 크기·시각만 보면 같은 초에 바뀐 파일을 안 받음(시험에서 발견)
        else:
            cmd = ['rsync', '-a', '--checksum', '-e', shlex.join(self.ssh), f'{self.a.host}:{rdir.rstrip("/")}/', str(ldir) + '/']
        return subprocess.run(cmd, capture_output=True, text=True, timeout=600)


def verify_local(ldir):
    """→ (맞음?, 사유, manifest sha, 파일 수, 바이트)."""
    try:
        msha = (ldir / 'READY').read_text().strip()
        if sha256_file(ldir / 'manifest.json') != msha:
            return False, 'manifest.json sha256 ≠ READY', msha, 0, 0
        man = json.loads((ldir / 'manifest.json').read_text())
    except (OSError, ValueError) as e:
        return False, f'READY/manifest 못 읽음 {e!r}', None, 0, 0
    nb = 0
    for f in man['files']:
        p = ldir / f['path']
        if not p.is_file() or p.stat().st_size != f['size'] or sha256_file(p) != f['sha256']:
            return False, f'파일 다름: {f["path"]}', msha, 0, 0
        nb += f['size']
    return True, '', msha, len(man['files']), nb


def log(a, row):
    row = dict(t=time.strftime('%Y-%m-%dT%H:%M:%S'), **row)
    with open(a.dest / 'pull_log.jsonl', 'a') as f:
        f.write(json.dumps(row, ensure_ascii=False) + '\n')


def once(a, R, quiet_until):
    r = R.run(['find', a.remote_root, '-mindepth', '3', '-maxdepth', '3', '-name', 'READY', '-print'])
    if r.returncode not in (0, 1):
        return f'Pi 목록 실패: {r.stderr.strip()[:200]}'
    n = 0
    for line in sorted(x for x in r.stdout.splitlines() if x.strip()):
        rdir = os.path.dirname(line.strip())
        rel = os.path.relpath(rdir, a.remote_root)
        if rel.startswith('..') or rel.count('/') != 1:
            continue
        ldir = a.dest / rel
        t0 = time.monotonic()
        fr = R.fetch(rdir, ldir)
        if fr.returncode != 0:
            print(f'[{rel}] 가져오기 실패: {fr.stderr.strip()[:200]}', flush=True); log(a, dict(ep=rel, ok=False, why='rsync', err=fr.stderr[:300]))
            continue
        ok, why, msha, nf, nb = verify_local(ldir)
        if not ok:
            if time.monotonic() >= quiet_until.get(rel, 0):
                print(f'[{rel}] PC 사본 확인 실패({why}) → Pi에서 안 지움, 다음에 다시', flush=True)
                quiet_until[rel] = time.monotonic() + 30
            log(a, dict(ep=rel, ok=False, why=why))
            continue
        d = R.run(['python3', '-', rdir, msha], stdin=REMOTE_DELETE)
        try:
            res = json.loads(d.stdout.strip().splitlines()[-1])
        except (ValueError, IndexError):
            res = dict(ok=False, why=f'지우기 응답 없음: {d.stderr.strip()[:200]}')
        if not res.get('ok'):
            print(f'[{rel}] Pi 지우기 안 함: {res.get("why")}', flush=True); log(a, dict(ep=rel, ok=False, why=res.get('why')))
            continue
        (ldir / 'PULLED.json').write_text(json.dumps(dict(t=time.strftime('%Y-%m-%dT%H:%M:%S'), files=nf, bytes=nb, manifest_sha256=msha,
                                                          pi_deleted=res['deleted'], pi_skipped=res['skipped'], host=None if a.local else a.host),
                                                     ensure_ascii=False, indent=1))
        log(a, dict(ep=rel, ok=True, files=nf, bytes=nb, manifest_sha256=msha, pi_deleted=res['deleted'], pi_skipped=res['skipped'],
                    s=round(time.monotonic() - t0, 2)))
        print(f'[{rel}] 옮김: 파일 {nf}개 {nb / 1e6:.1f} MB, Pi에서 {res["deleted"]}개 지움'
              + (f', 남김 {res["skipped"]}' if res['skipped'] else '') + f' ({time.monotonic() - t0:.1f} s) → {ldir}', flush=True)
        n += 1
    return n


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--host', default=os.environ.get('P3_PI', 'pa23@pa23.local'))
    ap.add_argument('--remote-root', default='/dev/shm/auto_teach')
    ap.add_argument('--dest', type=Path, default=Path(__file__).resolve().parents[4] / 'artifacts' / 'auto_teach_data')   # 12-10 밤 늦게: 저장소 위치 기준(팀 저장소 clone에서도 동작, Lv3 ④)
    ap.add_argument('--interval', type=float, default=2.0)
    ap.add_argument('--once', action='store_true')
    ap.add_argument('--local', action='store_true', help='시험용: remote-root가 이 기계 경로')
    ap.add_argument('--max-s', type=float, default=None, help='시험용: 이 시간 뒤 끝')
    a = ap.parse_args(argv)
    a.dest.mkdir(parents=True, exist_ok=True)
    R = Remote(a)
    quiet, t0, last_err = {}, time.monotonic(), 0.0
    print(f'[옮기기] {"(로컬 시험) " if a.local else a.host + ":"}{a.remote_root} → {a.dest}, {a.interval:g} s마다(Ctrl+C로 끝)', flush=True)
    try:
        while True:
            try:
                r = once(a, R, quiet)
            except subprocess.TimeoutExpired as e:
                r = f'시간 초과 {e.cmd[:3]}'
            if isinstance(r, str) and time.monotonic() - last_err > 30:
                print(f'[옮기기] {r} (다시 시도)', flush=True); last_err = time.monotonic()
            if a.once or (a.max_s is not None and time.monotonic() - t0 > a.max_s):
                break
            time.sleep(a.interval)
    except KeyboardInterrupt:
        print('[옮기기] 끝(Ctrl+C)')
    return 0


if __name__ == '__main__':
    sys.exit(main())
