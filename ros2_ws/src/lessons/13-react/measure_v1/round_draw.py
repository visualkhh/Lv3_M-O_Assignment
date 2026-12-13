#!/usr/bin/env python3
"""MEASURE-1212: 평가 회차 배치 뽑기(PC만, 로봇 0). PR #7 docs/01 §2-1 결정 v1 = 김민식 draw_round.py(--seed <회차 번호>).

팀 저장소 feature/simulation-vla의 simulation_vla_ws/tools를 임시 폴더로 꺼내 draw(seed)만 부른다(USD 파일은 안 만듦).
좌표는 설치도 좌표(테이프 바깥 왼쪽 아래 원점, x 오른쪽 · y 위, cm)다. 물품 이름을 우리 물품으로 바꿔 보여 주고,
미션 대화에 할 말 예시를 낸다. 기록: artifacts/measure_20261212/rounds/round_<seed>.json
쓰는 법: python3 round_draw.py 1     (회차 번호 = 시드)
배치는 고정 커밋(rounds/rev.txt, 첫 회차에 기록)으로 뽑는다(Lv3: 회차 사이 같은 도구). --rev로 바꾸는 것은 사용자 결정.
"""
import json, os, subprocess, sys, tempfile

TEAM = os.path.expanduser(os.environ.get('TEAM_REPO', '~/git/team/Lv3_M-O_Assignment'))
PY = os.path.expanduser('~/IsaacLab/.venv/bin/python')   # draw_round가 pxr을 import함
OUT = os.path.expanduser('~/waffle-mpx-lyrical/artifacts/measure_20261212/rounds')
OURS = {'can_slim': ('coke250', '콜라'), 'pet_bottle': ('pokeball_soda220_label', '포켓볼 페트'),
        'paper_pack': ('chocoemong190_choco', '초코에몽')}
POSE = {'upright': ('standing', '세워져', '세워'), 'lying': ('lying', '누워', '눕혀')}


def draw(seed, rev):
    """rev(고정 커밋)의 draw_round.draw(seed)를 부른다 → (items, draw_round.py sha256)."""
    import hashlib
    with tempfile.TemporaryDirectory() as td:
        subprocess.run(f'git -C {TEAM} archive {rev} simulation_vla_ws/tools | tar -x -C {td}', shell=True, check=True)
        tools = os.path.join(td, 'simulation_vla_ws', 'tools')
        sha = hashlib.sha256(open(os.path.join(tools, 'draw_round.py'), 'rb').read()).hexdigest()
        out = subprocess.run([PY, '-c', f'import json,draw_round as d; print(json.dumps(d.draw({seed})))'],
                             cwd=tools, capture_output=True, text=True, check=True).stdout
    return json.loads(out.strip().splitlines()[-1]), sha


def main(argv):
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument('seed', type=int, help='회차 번호 = 시드')
    ap.add_argument('--rev', default=None, help='팀원 draw_round 커밋(기본: rounds/rev.txt, 없으면 지금 최신을 처음 고정)')
    a = ap.parse_args(argv)
    os.makedirs(OUT, exist_ok=True)
    rev_file = os.path.join(OUT, 'rev.txt')
    subprocess.run(['git', '-C', TEAM, 'fetch', '-q', 'origin', 'feature/simulation-vla'], check=False)
    latest = subprocess.run(['git', '-C', TEAM, 'rev-parse', 'origin/feature/simulation-vla'],
                            capture_output=True, text=True).stdout.strip()
    rev = a.rev or (open(rev_file).read().strip() if os.path.exists(rev_file) else None)
    if rev is None:
        rev = latest
        open(rev_file, 'w').write(rev + '\n')
        print(f'첫 회차: 팀원 draw_round 커밋 {rev[:7]}로 고정({rev_file})')
    rev = subprocess.run(['git', '-C', TEAM, 'rev-parse', '--verify', rev + '^{commit}'],
                         capture_output=True, text=True, check=True).stdout.strip()
    if latest and latest != rev:
        print(f'⚠ 팀원 브랜치 최신 {latest[:7]}이 고정 커밋 {rev[:7]}과 다름 → 고정 커밋으로 뽑음'
              f'(최신으로 바꿀지는 사용자 결정: --rev 또는 rev.txt)')
    items, sha = draw(a.seed, rev)
    rec = dict(seed=a.seed, rev=rev, draw_round_sha256=sha,
               tool='feature/simulation-vla:simulation_vla_ws/tools/draw_round.py', items=items)
    path = os.path.join(OUT, f'round_{a.seed:03d}.json')
    json.dump(rec, open(path, 'w'), ensure_ascii=False, indent=1)
    print(f'회차 {a.seed} 배치(설치도 좌표, 테이프 바깥 왼쪽 아래 원점, 커밋 {rev[:7]}):')
    talk = []
    for it in items:
        key, ko = OURS.get(it['item'], (it['item'], it['item']))
        ori, ko_p, ko_v = POSE.get(it['pose'], (it['pose'], it['pose'], it['pose']))
        print(f"  {ko:7s} {it['space']}  x {it['x_m'] * 100:6.1f} cm, y {it['y_m'] * 100:6.1f} cm, "
              f"{ko_v} 놓기, 방향 {it['yaw_deg']:+.0f}°  ({key} {ori})")
        talk.append(f'{ko} {ko_p} 있고')
    print('미션 대화 예: "' + ', '.join(talk) + ' 다 치워"')
    print(f'기록: {path}')
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
