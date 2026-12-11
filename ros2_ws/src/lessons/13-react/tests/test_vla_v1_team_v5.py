#!/usr/bin/env python3
"""vla_v1_team_v5 가짜 시험(GPU 0, 실제 자료는 읽기만). python3 lessons/13-react/tests/test_vla_v1_team_v5.py
v5 변경: ① 여러 로봇(팀원 capture_profile offsets) ② 누운 물품(approach_lying, 입력 399) ③ holdout 칸(로봇|물품|세움/누움, 1회차 칸은 0) ④ 칸별 기술 통계."""
import io, json, shutil, sys, tempfile
from contextlib import redirect_stdout
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import numpy as np
import vla_v1_team_v5 as V
import vla_v1_team_v4 as V4
import test_vla_v1_team_v4 as T4   # 가짜 회차 만들기 도우미만 씀

FAILS = []
def ok(c, m):
    print(('PASS ' if c else 'FAIL ') + m)
    if not c:
        FAILS.append(m)


def make(root, run, n, item='coke250', carry=True, seed=0, lying=False, j1=.7563):
    d = T4.make_episode(root, run, n, item=item, carry=carry, seed=seed)
    ep = json.loads((d / 'episode.json').read_text()); ep['speed'] = 2.0; (d / 'episode.json').write_text(json.dumps(ep))   # 12-11 회차는 speed 기록
    if lying:
        dl = d.parent / 'approach_lying'
        d.rename(dl); d = dl
        ep = json.loads((d / 'episode.json').read_text()); ep['orientation'] = 'lying'; (d / 'episode.json').write_text(json.dumps(ep))
        (d.parent / 'report.json').write_text(json.dumps(dict(argv=['--pick', '--approach-frames', str(d)])))
    if j1 != .7563:
        F = [json.loads(x) for x in (d / 'frames.jsonl').read_text().splitlines()]
        for f in F:
            f['joints']['joint1'] = j1
        (d / 'frames.jsonl').write_text(''.join(json.dumps(f) + '\n' for f in F))
    return d


def profile(dirp, offsets):
    dirp.mkdir(parents=True, exist_ok=True)
    (dirp / 'capture_profile.json').write_text(json.dumps(dict(offsets=offsets)))


def unit():
    js = dict(joint1=1., joint2=.5, joint3=1., joint4=0., gripper_left_joint=.01)
    ok(V.logical_joints(js) == V4.logical_joints(js), '기본 offsets = v4와 같음')
    ok(V.logical_joints(js, (.1, .1, .1, .1))[:4] == [.9, .4, .9, -.1], '로봇별 offsets로 논리각')
    h = V.holdout_eps([('a1', 'r23|coke250|standing', '1'), ('a2', 'r23|coke250|standing', '2'), ('a3', 'r23|coke250|standing', '3'),
                       ('b1', 'rA|coke250|lying', '1')])
    ok(h == ['a3'], f'holdout: 3회차 칸 → 마지막 1, 1회차 칸 → 0 {h}')
    h5 = V.holdout_eps([(f'x{k}', 's', str(k)) for k in range(6)])
    ok(h5 == ['x4', 'x5'], f'6회차 칸 → 올림 2개 {h5}')
    c4, c5 = V4.constants(), V.constants()
    ok(all(c5[k] == c4[k] for k in c4) and set(c5) - set(c4) == {'base_v4_code_sha256', 'own_robot', 'team_data', 'orients', 'subdirs',
                                                                    'hold_stratum', 'hold_min_n', 'n_input', 'same_zero_rule', 'zero_source'},
       'v5 상수 = v4 상수 그대로 + 새 칸만')
    ok(V.constants()['base_v4_code_sha256'] == V.sha(Path(V4.__file__)), 'v4 코드 SHA 고정값 = 실제 v4 파일')
    ok(V.OUT.name == 'vla_v1_team_v5' and V4.OUT.name == 'vla_v1_team_v4', '출력 폴더 분리')


def roots_and_load():
    tmp = Path(tempfile.mkdtemp())
    data, team = tmp / 'data', tmp / 'team'
    make(data, '20261211T1000', 1, seed=1)
    make(data, '20261211T1000', 2, seed=2, lying=True)
    d = make(data, '20261211T1000', 3, seed=3, lying=True)
    ep = json.loads((d / 'episode.json').read_text()); ep['orientation'] = 'standing'; (d / 'episode.json').write_text(json.dumps(ep))
    profile(team / 'rA', [.1, .2, .3, .4]); make(team / 'rA', '20261211T1100', 1, item='pokeball_soda220_label', seed=4)
    (team / 'rB').mkdir(); make(team / 'rB', '20261211T1100', 1, seed=5)                       # 영점 파일 없음
    profile(team / 'rC', [.1, .2]); make(team / 'rC', '20261211T1100', 1, seed=6)                # 영점 형식 틀림
    profile(team / 'r23', [.7563, .0245, .6243, .0276]); make(team / 'r23', '20261211T1100', 1, seed=7)   # 이 PC 로봇 이름
    d = make(team / 'rA', '20261211T1100', 2, item='unknown_can', seed=8)
    profile(team / 'rD', [.7563, .0245, .6243, .0276]); make(team / 'rD', '20261211T1100', 1, seed=9)   # r23 영점 복사·확인 없음
    def poses(dirp, o):
        dirp.mkdir(parents=True, exist_ok=True)
        (dirp / 'arm_poses.json').write_text(json.dumps({'_j1_front': o[0], '_offsets': o[1:]}))
    poses(team / 'rG', [.70, .03, .60, .02]); make(team / 'rG', '20261211T1100', 1, seed=12)           # arm_poses.json만 → 씀
    poses(team / 'rH', [.70, .03, .60, .02]); profile(team / 'rH', [.7563, .0245, .6243, .0276])          # 둘이 다름 → 안 씀
    make(team / 'rH', '20261211T1100', 1, seed=13)
    poses(team / 'rI', [.7563, .0245, .6243, .0276]); make(team / 'rI', '20261211T1100', 1, seed=14)      # arm_poses가 r23 값·확인 없음 → 안 씀
    profile(team / 'rE', [.7563, .0245, .6243, .0276]); make(team / 'rE', '20261211T1100', 1, seed=10)  # 복사값이지만 직접 쟀음 확인
    (team / 'rE' / 'zero_check.json').write_text(json.dumps(dict(measured_on_this_robot=True, date='2026-12-12')))
    profile(team / 'rF', [.7563, .0245, .6243, .0276]); make(team / 'rF', '20261211T1100', 1, seed=11)  # 확인 파일 날짜 틀림
    (team / 'rF' / 'zero_check.json').write_text(json.dumps(dict(measured_on_this_robot=True, date='어제')))
    eps, sk = V.load_episodes(data, team)
    keys = sorted(E['key'] for E in eps)
    ok(keys == ['r23/20261211T1000/ep_001/standing', 'r23/20261211T1000/ep_002/lying', 'rA/20261211T1100/ep_001/standing',
                'rE/20261211T1100/ep_001/standing', 'rG/20261211T1100/ep_001/standing'], f'읽은 회차 {keys}')
    ok('영점이 다름' in sk.get('rH/20261211T1100/ep_001/standing', ''), 'arm_poses.json과 capture_profile.json이 다르면 안 씀')
    ok('zero_check' in sk.get('rI/20261211T1100/ep_001/standing', ''), 'arm_poses.json이 r23 값이고 확인 없으면 안 씀')
    rG = [r for r in V.robot_roots(data, team) if r[0] == 'rG'][0]
    ok(rG[2] == (.70, .03, .60, .02), f'arm_poses.json 순서 [_j1_front, *_offsets] = capture_profile offsets 순서 {rG[2]}')
    ok('zero_check' in sk.get('rD/20261211T1100/ep_001/standing', '') and 'zero_check' in sk.get('rF/20261211T1100/ep_001/standing', ''),
       'Lv3 Q3: r23 영점 복사본은 확인 파일(직접 쟀음·날짜) 없거나 틀리면 안 씀, 있으면 씀')
    ok('orientation standing' in sk.get('r23/20261211T1000/ep_003/lying', ''), '폴더(누움)와 orientation(세움) 다르면 안 씀')
    ok('없음' in sk.get('rB/20261211T1100/ep_001/standing', ''), '영점 파일 없는 로봇 회차는 안 씀')
    ok('형식' in sk.get('rC/20261211T1100/ep_001/standing', ''), '영점 형식 틀린 로봇 회차는 안 씀')
    ok('이 PC 로봇' in sk.get('r23/20261211T1100/ep_001/standing', ''), '팀 폴더 이름 r23 거부')
    ok('모름' in sk.get('rA/20261211T1100/ep_002/standing', ''), '모르는 물품 안 씀')
    E = {E['key']: E for E in eps}
    ok(E['rA/20261211T1100/ep_001/standing']['offsets'] == (.1, .2, .3, .4) and E['r23/20261211T1000/ep_002/lying']['orient'] == 'lying',
       '로봇별 offsets·세움/누움 붙음')
    ok(V.stratum(E['rA/20261211T1100/ep_001/standing']) == 'rA|pokeball_soda220_label|standing', '칸 이름')
    shutil.rmtree(tmp)


def pipeline():
    tmp = Path(tempfile.mkdtemp())
    data, team, out = tmp / 'data', tmp / 'team', tmp / 'out'
    for k in range(20):
        make(data, f'20261211T19{k:02d}00', 1, carry=k < 10, seed=k)
    for k in range(5):
        make(data, f'20261211T20{k:02d}00', 1, carry=False, seed=50 + k, lying=True)
    profile(team / 'rA', [.5563, .0245, .6243, .0276])
    for k in range(6):
        make(team / 'rA', f'20261211T18{k:02d}00', 1, item='pokeball_soda220_label', carry=False, seed=100 + k, j1=.5563 + .2)
    make(team / 'rA', '20261211T1700', 1, item='chocoemong190_choco', carry=False, seed=200)   # 1회차 칸 → holdout 없음
    doc = tmp / 'doc.md'; doc.write_text('prereg'); ms = tmp / 'ms.md'; ms.write_text('ms')
    V.DATA, V.TEAM_DATA, V.OUT = data, team, out
    V.inputs = lambda: dict(prereg_doc=doc, mode_split=ms)
    old_repo = V.REPO; V.REPO = tmp
    with redirect_stdout(io.StringIO()):
        V.prereg(); V.labels()
    S = json.loads((out / 'label_summary.json').read_text())
    hold = S['holdout_eps']
    cnt = {}
    for h in hold:
        r, _, _, o = h.split('/'); cnt[(r, o)] = cnt.get((r, o), 0) + 1
    ok(cnt == {('r23', 'standing'): 4, ('r23', 'lying'): 1, ('rA', 'standing'): 2}, f'holdout 칸별(캔 세움 4·캔 누움 1·rA 페트 2·rA 초코 1회차 0) {cnt}')
    ok(S['strata'] == {'r23|coke250|lying': 5, 'r23|coke250|standing': 20, 'rA|chocoemong190_choco|standing': 1,
                       'rA|pokeball_soda220_label|standing': 6}, f"칸 수 {S['strata']}")
    ok([x['offsets_same_as_own'] for x in S['robots']] == [True, False], '요약에 팀 영점이 이 PC와 같은지 표시')
    L = [json.loads(x) for x in (out / 'labels.jsonl').read_text().splitlines()]
    ra = [r for r in L if r['robot'] == 'rA']
    ok(ra and all(abs(r['joints'][0] - .2) < 1e-6 for r in ra) and all(abs(r['joints'][0]) < 1e-6 for r in L if r['robot'] == 'r23'),
       '관절 논리각: 각 로봇 자기 영점으로(rA j1 raw .7563 − .5563 = .2, r23 0)')
    ok(all(r['orient_onehot'] == ([0., 1.] if r['orient'] == 'lying' else [1., 0.]) for r in L), '세움/누움 2칸')
    FR = [json.loads(x) for x in (out / 'frames.jsonl').read_text().splitlines()]
    lab = {f"{r['ep']}/{r['i']}": r['chunk'][0] for r in L}
    rng = np.random.default_rng(0)
    Tf = rng.normal(0, .1, (len(FR), 960)).astype(np.float32)
    for k, f in enumerate(FR):
        c = lab.get(f['key'], (0., 0., False))
        Tf[k, :40] += 5 * c[1]; Tf[k, 40:80] += 5 * c[0]; Tf[k, 80:120] += 2 * float(c[2])
    np.save(out / 'feats.npy', Tf)
    (out / 'extract.json').write_text(json.dumps(dict(n=len(FR), feats_sha256=V.sha(out / 'feats.npy'))))
    fidx = {f['key']: k for k, f in enumerate(FR)}
    X = V.build_X(L[:3], fidx, np.zeros((len(FR), V.PCA_K)), np.zeros((len(FR), 48)))
    ok(X.shape[1] == 399, f'입력 399 {X.shape}')
    with redirect_stdout(io.StringIO()):
        V.fit()
    P = json.loads((out / 'results.json').read_text())['phases']
    ok(P['search']['n_ep'] == 32 and P['search']['n_hold_ep'] == 7, f"search 32회차·holdout 7 ({P['search'].get('n_ep')}, {P['search'].get('n_hold_ep')})")
    bs = P['approach']['by_stratum_descriptive']
    ok(set(bs) == {'r23|coke250|standing', 'r23|coke250|lying', 'rA|pokeball_soda220_label|standing'} and bs['r23|coke250|lying']['n_ep'] == 1,
       f'칸별 기술 통계 {sorted(bs)}')
    ok('rA|chocoemong190_choco|standing' in P['approach']['train_strata'], '1회차 칸은 학습에만')
    ok(set(P['approach']['verdict']) == {'vx_mae', 'dwz_p90', 'wz_sign', 'done_within1'}, '판정 규칙은 v4와 같은 칸')
    ok('자료 부족' in P['carry']['verdict'], 'carry 10회차 → 자료 부족(v4 MIN_EP 그대로)')
    ok('일반화는 평가하지 않음' in json.loads((out / 'results.json').read_text())['generalization_note'], 'Lv3 Q2 보고 문구')
    try:
        with redirect_stdout(io.StringIO()):
            V.fit()
        ok(False, 'holdout 두 번 거부')
    except SystemExit:
        ok(True, 'holdout 두 번 거부')
    V.REPO = old_repo
    shutil.rmtree(tmp)


def real_read_only():
    eps, sk = V.load_episodes(V.REPO / 'artifacts/auto_teach_data', V.REPO / 'artifacts/auto_teach_data_team')
    e4, s4 = V4.load_episodes(V.REPO / 'artifacts/auto_teach_data')
    ok(sorted(E['key'].split('/', 1)[1].rsplit('/', 1)[0] for E in eps if E['orient'] == 'standing') == sorted(E['key'] for E in e4),
       f'실제 자료: v5 세운 회차 = v4 회차({len(e4)})')
    nl = sum(1 for k in sk if k.endswith('/lying'))
    print(f'   실제 누운 장면: 읽음 {sum(1 for E in eps if E["orient"] == "lying")}, 안 씀 {nl}')
    ok(True, '실제 자료 읽기(쓰기 0)')


if __name__ == '__main__':
    unit()
    roots_and_load()
    real_read_only()
    pipeline()
    print('FAILS', len(FAILS))
    sys.exit(1 if FAILS else 0)
