#!/usr/bin/env python3
"""vla_v1_team_v4 가짜 시험(GPU 0, 실제 자료는 읽기만). python3 lessons/13-react/tests/test_vla_v1_team_v4.py
v3 시험(test_vla_v1_team.py) 사본 + v4 변경 두 가지 시험(v4_changes)."""
import io, json, math, shutil, sys, tempfile
from contextlib import redirect_stdout
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import numpy as np
from PIL import Image
import vla_v1_team_v4 as V
import vla_v1_team as V3     # 비교용(v3 동작 확인만)

FAILS = []
def ok(c, m):
    print(('PASS ' if c else 'FAIL ') + m)
    if not c:
        FAILS.append(m)


def fake_frame(i, t, phase, odom, cmd=(0., 0.), done=False, goal=None, rest=None, wp=None, age=.1):
    return dict(i=i, t=t, phase=phase, phase_done=done, odom=list(odom), cmd=dict(vx=cmd[0], wz=cmd[1], age_s=.05),
                joints=dict(joint1=.7563, joint2=-.25, joint3=1.73, joint4=-.78, gripper_left_joint=.018),
                age_s=dict(color=age, depth=age), scan72=[1.] * 72,
                teacher=dict(goal_odom=goal, bearing_deg=None, dist_m=None, wp=wp, n_wp=None, rest_m=rest, turned_deg=0.))


def make_episode(root, run, n_ep, item='coke250', carry=True, seed=0):
    """search 6장(odom으로 회전) → approach 8장(cmd) → carry 6장(경유점) 회차 하나를 만든다."""
    rng = np.random.default_rng(seed)
    d = root / run / f'ep_{n_ep:03d}' / 'approach'
    (d / 'frames').mkdir(parents=True)
    F, t, yaw, x = [], 0., 0., 0.
    w_s = rng.choice([-.3, .3])
    for k in range(6):                              # search: 0.5 s마다 .15 rad 돎, cmd는 0으로 기록됨
        F.append(fake_frame(len(F), t, 'search', (0., 0., yaw), done=(k == 5)))
        t += .5; yaw += w_s * .5 if k < 5 else 0
    s0 = len(F)
    for k in range(8):                              # approach: cmd 기록
        wz = .2 * (1 - k / 8) * np.sign(w_s)
        F.append(fake_frame(len(F), t, 'approach', (x, 0., yaw), cmd=(.06, wz), done=(k == 7)))
        t += .5; x += .03; yaw += wz * .5
    a0 = len(F)
    if carry:
        for k in range(6):
            F.append(fake_frame(len(F), t, 'carry', (x, 0., yaw), cmd=(.04, -.1), done=(k == 5),
                                goal=[x + .5, .3], rest=.6 - .1 * k, wp=0))
            t += .5; x += .02
    for f in F:
        n = f"{f['i']:06d}"
        Image.new('RGB', (640, 480), (100, 120, 140)).save(d / 'frames' / f'{n}.jpg')
        Image.fromarray(np.full((480, 640), 700, np.int32)).save(d / 'frames' / f'{n}_depth.png')
    phases = [dict(phase='search', start_i=0, end_i=5, ok=True), dict(phase='approach', start_i=s0, end_i=s0 + 7, ok=True)]
    if carry:
        phases.append(dict(phase='carry', start_i=a0, end_i=a0 + 5, ok=True))
    ep = dict(teach_v=2, run=run, item=item, hz=2., frames=len(F), phases=phases, success=True)
    (d / 'episode.json').write_text(json.dumps(ep))
    (d / 'frames.jsonl').write_text(''.join(json.dumps(f) + '\n' for f in F))
    (d.parent / 'report.json').write_text(json.dumps(dict(argv=['--pick', '--approach-frames', str(d)])))
    return d


def unit():
    # 관절 영점
    lj = V.logical_joints(dict(joint1=.7563, joint2=-.2485, joint3=1.7341, joint4=-.7799, gripper_left_joint=.018))
    ok(lj == [0., -.273, 1.1098, -.8075, .018], f'논리각 = raw − offsets {lj}')
    ok(V.logical_joints(dict(joint1=1.)) is None, '관절 빠지면 None')
    # 속도 배율
    ok(V.episode_speed(dict(speed=2.), ['--speed', '1']) == 2., 'episode speed 먼저')
    ok(V.episode_speed(dict(run='20261210T2200'), ['--speed', '1.5']) == 1.5, 'argv --speed 다음')
    ok(V.episode_speed(dict(run='20261210T202249'), []) == 1. and V.episode_speed(dict(run='20261210T2034'), []) is None,
       'SPEED-X2 설치 전 회차 1.0, 뒤 회차는 기록 없으면 모름')
    # odom 차분
    tw = V.odom_twist(dict(t=0., odom=[0, 0, math.pi / 2]), dict(t=.5, odom=[0, .02, math.pi / 2 + .1]))
    ok(abs(tw[0] - .04) < 1e-9 and abs(tw[1] - .2) < 1e-9, f'odom 차분 앞 방향 투영·회전 {tw}')
    tw = V.odom_twist(dict(t=0., odom=[0, 0, 3.1]), dict(t=1., odom=[0, 0, -3.1]))
    ok(abs(tw[1] - (2 * math.pi - 6.2)) < 1e-9, '±π 넘는 회전도 짧은 쪽')
    ok(V.odom_twist(dict(t=1., odom=[0, 0, 0]), dict(t=1., odom=[0, 0, 0])) is None, '시간 0이면 None')
    d, b = V.in_robot((0., 1.), (0., 0., 0.))
    ok(abs(d - 1) < 1e-9 and abs(b - math.pi / 2) < 1e-9, '왼쪽 점 방위 +90°')
    d, b = V.in_robot((1., 1.), (1., 0., math.pi / 2))
    ok(abs(b) < 1e-9, '로봇이 바라보는 쪽 점 방위 0')
    # 경로 입력
    f = fake_frame(0, 0., 'carry', (0., 0., 0.), goal=[.4, .3], rest=.9, wp=0)
    p = V.path_feats(f, 'carry')
    ok(len(p) == 13 and p[0] == 1 and abs(p[1] - .5) < 1e-9 and abs(p[2] - .6) < 1e-9 and p[4] == 0 and p[-1] == .9,
       '경로 입력: 지금 경유점 하나·남은 길')
    p = V.path_feats(f, 'carry', route=[[.4, .3], [1., 0.], [1., 1.], [2., 2.]])
    ok(p[0] == p[4] == p[8] == 1 and abs(p[5] - 1.) < 1e-9, '경로 입력: route_odom 있으면 경유점 3개')
    ok(V.path_feats(f, 'approach') == [0.] * 13, 'approach·search는 경로 입력 0')
    # 라벨
    F = [fake_frame(0, 0., 'search', (0, 0, 0)), fake_frame(1, .5, 'search', (0, 0, .1)), fake_frame(2, 1., 'search', (0, 0, .2), done=True),
         fake_frame(3, 1.5, 'approach', (0, 0, .2), cmd=(.06, .1))]
    ok(abs(V.label_twist(F, 0, 'search', 2)[1] - .2) < 1e-9 and F[0]['cmd']['wz'] == 0, '찾기 라벨 = 다음 장까지 odom 차분(cmd 0이어도)')
    ok(V.label_twist(F, 2, 'search', 2) == (0., 0.), '찾기 단계 끝 장 라벨 0')
    ok(V.label_twist(F, 3, 'approach', 3) == (.06, .1), 'approach 라벨 = cmd')
    ch = V.chunk_labels(F, 1, 'search', 2)
    ok(len(ch) == 5 and ch[1] == (0., 0., True) and ch[2] == (0., 0., True) and ch[4] == (0., 0., True), '청크: 단계 끝 뒤는 (0, 0, done)')
    # 이력
    G = [dict(t=x) for x in (0, .5, 1., 3., 3.5, 4., 4.5, 5., 5.5, 6., 6.5, 7.)]
    h, pad = V.history(G, 5)
    ok(h == [3] * 7 + [3, 4, 5] and pad == 7, f'간격 2 s에서 끊고 끊긴 뒤 첫 장으로 채움 {h}')
    h, pad = V.history(G, 11)
    ok(h == list(range(3, 12))[-10:] if False else (h[0] == 3 and pad == 1 and h[-1] == 11), f'이력 9장+채움 1 {h}')
    h, pad = V.history(G, 11, has_files=lambda j: j != 8)
    ok(h[-3:] == [9, 10, 11] and pad == 7, '앞 장 파일 없으면 끊음')
    ok(V.history([dict(t=0.)], 0) == ([0] * 10, 9), '회차 첫 장은 9칸 채움')
    # holdout
    eps = [(f'r/e{k}', 'coke250', f'2026121{k}') for k in range(10)] + [(f'r/p{k}', 'pokeball_soda220_label', f'2026122{k}') for k in range(3)]
    hold = V.holdout_eps(eps)
    ok(hold == sorted(['r/e8', 'r/e9', 'r/p2']), f'item별 시간상 마지막 20 % 올림 {hold}')
    ok(V.choose_group({('search_spin_retrace', 1.): 5, ('nav2_rpp', 2.): 5}) == ('nav2_rpp', 2.) and
       V.choose_group({('a', 1.): 6, ('nav2_rpp', 2.): 5}) == ('a', 1.) and
       V.choose_group({('a', 1.): 5, ('a', 2.): 5}) == ('a', 2.) and V.choose_group({}) is None, '묶음 고르기 규칙')
    # 깊이·360·라이다
    dm = np.zeros((480, 640), np.int32); dm[:80, :80] = 500
    g = V.depth_grid(dm)
    ok(len(g) == 48 and g[0] == .5 and g[1] == 0., '깊이 8×6 중앙값·무효 0')
    c = V.to360(Image.new('RGB', (640, 480), (0, 0, 0)))
    ok(c.size == (640, 360) and c.getpixel((10, 10)) == V.GREY and c.getpixel((320, 180)) == (0, 0, 0), '640×480 → 640×360 회색 띠')
    ok(V.to360(Image.new('RGB', (640, 360))).size == (640, 360), '640×360 그대로')
    try:
        V.to360(Image.new('RGB', (424, 240))); ok(False, '다른 크기 거부')
    except ValueError:
        ok(True, '다른 크기 거부')
    s = [2.] * 72; s[3] = .25; s[4] = .1
    ok(V.front_min(s) == .25, '앞 ±20° = 칸 0..3·68..71(칸 4는 밖)')
    ok(V.front_min([None] * 72) is None, '라이다 값 없으면 None')
    ok(V.clip_caps((.12, .5)) == (.12, .40), '자르기 = min(라벨 최대, Pi 상한)')
    de = V.done_eval([('a', 1, False, 3), ('a', 2, False, 3), ('a', 3, True, 3), ('b', 1, True, 5), ('c', 1, False, 2)])
    ok(de == dict(n_ep=3, within1=round(1 / 3, 3), early=1, never=1), f'done 평가 {de}')
    ok(V.better(.09, .1, True) and not V.better(.095, .1, True) and V.better(.91, .9, False) and not V.better(.905, .9, False),
       '10 % 기준(비율 지표는 틀린 비율로)')
    ok(V.better(None, .1, True) is None, '값 없으면 판정 없음')
    # 팀 형식·그림자
    j = V.team_chunk_json([(.05, .1, False)] * 5, [0., -.273, 1.11, -.808, .018], dict(phase='approach'))
    ok(len(j['chunk']) == 5 and set(j['chunk'][0]) == {'twist', 'joints5', 'is_done'} and j['meta']['interval_s'] == .5
       and j['meta']['pi_camera_present'] is False and j['chunk'][0]['joints5'][1] == -.273, '팀 청크 JSON 형식')
    tmp = Path(tempfile.mkdtemp())
    sr = V.ShadowRecorder(tmp / 'shadow.jsonl')
    sr.record(1., 'approach', [(.05, .1, False)] * 5, dict(vx=.06, wz=.1))
    row = json.loads((tmp / 'shadow.jsonl').read_text())
    src = Path(V.__file__).read_text()
    ok(sr.publishes is False and row['published'] is False and 'rclpy' not in sys.modules
       and 'create_publisher' not in src and "'/cmd_vel'" not in src and "'/robot_task'" not in src, '그림자 기록기 발행 0')
    shutil.rmtree(tmp)


def pipeline():
    tmp = Path(tempfile.mkdtemp())
    data, out = tmp / 'data', tmp / 'out'
    for k in range(25):                                  # coke 25회차(운반은 앞 18회차만 → 자료 부족)
        make_episode(data, f'20261210T19{k:02d}00', 1, carry=k < 18, seed=k)
    for k in range(5):
        make_episode(data, f'20261210T18{k:02d}00', 2, item='pokeball_soda220_label', carry=False, seed=100 + k)
    bad = make_episode(data, '20261210T1700', 9, seed=999)
    ep = json.loads((bad / 'episode.json').read_text()); ep['teach_v'] = 1; (bad / 'episode.json').write_text(json.dumps(ep))
    doc = tmp / 'doc.md'; doc.write_text('prereg'); ms = tmp / 'ms.md'; ms.write_text('ms')
    V.DATA, V.OUT = data, out
    V.inputs = lambda: dict(prereg_doc=doc, mode_split=ms)
    old_repo = V.REPO
    V.REPO = tmp
    with redirect_stdout(io.StringIO()):
        V.prereg()
    try:
        with redirect_stdout(io.StringIO()):
            V.prereg()
        ok(False, 'prereg 두 번 거부')
    except SystemExit:
        ok(True, 'prereg 두 번 거부')
    with redirect_stdout(io.StringIO()):
        V.labels()
    S = json.loads((out / 'label_summary.json').read_text())
    ok('20261210T1700/ep_009' in S['skipped'], 'teach_v 1 회차는 안 씀(수만)')
    hold = S['holdout_eps']
    ok(len([h for h in hold if h.startswith('20261210T19')]) == 5 and len([h for h in hold if h.startswith('20261210T18')]) == 1,
       f'holdout coke 5·pokeball 1 {len(hold)}')
    ok(S['cmd_vs_odom']['search']['dwz_med'] < 1e-6, '찾기 라벨이 odom 차분과 같음')
    L = [json.loads(x) for x in (out / 'labels.jsonl').read_text().splitlines()]
    ok(all(r['path'] == [0.] * 13 for r in L if r['phase'] != 'carry') and all(r['path'][0] == 1 for r in L if r['phase'] == 'carry'),
       '경로 입력은 carry만')
    ok(all(len(r['hist']) == 10 for r in L), '이력 10장')
    try:
        with redirect_stdout(io.StringIO()):
            V.labels()
        ok(False, 'labels 두 번 거부')
    except SystemExit:
        ok(True, 'labels 두 번 거부')
    # 가짜 특징(GPU 대신): 장의 라벨 wz·vx와 상관된 특징 + 잡음
    FR = [json.loads(x) for x in (out / 'frames.jsonl').read_text().splitlines()]
    lab = {}
    for r in L:
        lab[f"{r['ep']}/{r['i']}"] = r['chunk'][0]
    rng = np.random.default_rng(0)
    Tf = rng.normal(0, .1, (len(FR), 960)).astype(np.float32)
    for k, f in enumerate(FR):
        c = lab.get(f['key'], (0., 0., False))
        Tf[k, :40] += 5 * c[1]; Tf[k, 40:80] += 5 * c[0]; Tf[k, 80:120] += 2 * float(c[2])
    np.save(out / 'feats.npy', Tf)
    (out / 'extract.json').write_text(json.dumps(dict(n=len(FR), feats_sha256=V.sha(out / 'feats.npy'))))
    with redirect_stdout(io.StringIO()):
        V.fit()
    R = json.loads((out / 'results.json').read_text())
    P = R['phases']
    ok(P['drive']['verdict'] == '자료 없음', 'drive 자료 없음')
    ok('자료 부족' in P['carry']['verdict'], f"carry 18회차 → 자료 부족 ({P['carry'].get('n_ep')})")
    ok(P['search']['n_ep'] == 30 and P['search']['n_hold_ep'] == 6 and 'steps' in P['search'], 'search fit(30회차·holdout 6)')
    ok(P['approach']['verdict']['wz_sign']['better'] is True and P['approach']['verdict']['dwz_p90']['better'] is True,
       'approach: 신호 있는 가짜 특징이면 기준선보다 낫다')
    ok(P['approach']['b2_used'] is False and P['search']['b2_used'] is False, '교사 방위 없는 단계는 b2 = b1')
    ok(set(P['approach']['steps']) == {f'step{k}' for k in range(1, 6)} and 'done' in P['approach']['steps']['step1']['model'],
       '청크 5단계 지표·done 평가')
    ok(all(0 <= v <= .4 for v in P['approach']['caps']), '자르기 상한')
    ok(P['approach']['safety_ref']['rows_front_lt_030'] == 0, '안전 참고 지표(라이다 1 m) 0')
    try:
        with redirect_stdout(io.StringIO()):
            V.fit()
        ok(False, 'holdout 두 번 거부')
    except SystemExit:
        ok(True, 'holdout 두 번 거부')
    pr = json.loads((out / 'prereg.json').read_text()); pr['code_sha256'] = '0' * 64
    (out / 'prereg.json').write_text(json.dumps(pr))
    try:
        V.check_prereg(); ok(False, 'prereg 뒤 코드 바뀌면 거부')
    except AssertionError:
        ok(True, 'prereg 뒤 코드 바뀌면 거부')
    V.REPO = old_repo
    shutil.rmtree(tmp)


def real_read_only():
    """실제 회차(읽기만): 찾기 단계 cmd는 0인데 odom은 돎 → odom 차분 라벨 근거."""
    eps, _ = V.load_episodes(V.REPO / 'artifacts/auto_teach_data')
    n_cmd0 = n_turn = 0
    for E in eps:
        F = E['frames']
        for u in V.phase_units(E):
            if u['phase'] != 'search' or not u['ok']:
                continue
            for i in range(u['start_i'], u['end_i']):
                if F[i].get('phase') == 'search' and F[i + 1].get('phase') == 'search':
                    n_cmd0 += F[i]['cmd']['wz'] == 0
                    tw = V.odom_twist(F[i], F[i + 1])
                    n_turn += tw is not None and abs(tw[1]) > .02
    print(f'   실제 찾기 장: cmd wz 0 = {n_cmd0}, odom 회전 있음 = {n_turn}')
    ok(n_cmd0 > 0 and n_turn > 0, '실제 찾기 단계: cmd 0인데 odom 회전 있음')
    C = V.census(eps)
    print('   실제 자료:', {p: (c['ok'], c['failed']) for p, c in C.items()})
    ok(all(sum(c['ok'].values()) < V.MIN_EP for c in C.values()), '실제 자료는 아직 모든 단계 최소 조건 미달(fit 안 됨)')


def v4_changes():
    """v4 ① 성공 회차만 ② better() 동률 = false. 그 밖은 v3와 같음."""
    # ② 동률(Lv3: 1.0/1.0, 0/0, MAE가 같을 때)
    ok(V3.better(1., 1., False) is True and V3.better(0., 0., True) is True, 'v3는 1.0/1.0·MAE 0/0 동률에서 거짓 true(결함 재현)')
    ok(V.better(1., 1., False) is False, 'v4 비율 1.0/1.0 동률 → false')
    ok(V.better(0., 0., False) is False, 'v4 비율 0/0 동률 → false')
    ok(V.better(0., 0., True) is False and V.better(.0309, .0309, True) is False, 'v4 MAE 동률(0/0·.0309/.0309) → false')
    ok(V.better(.09, .1, True) and not V.better(.095, .1, True) and V.better(.91, .9, False) and not V.better(.905, .9, False)
       and V.better(1., .9, False) and V.better(0., .1, True), 'v4 동률 아닌 경우는 v3와 같음')
    ok(all(V.better(m, b, lo) == V3.better(m, b, lo) for m in (0., .03, .09, .5, .91, 1.) for b in (0., .03, .1, .5, .9, 1.)
           for lo in (True, False) if m != b), 'v4·v3 동률 밖 36×2 경우 모두 같음')
    # ① 성공 회차만
    tmp = Path(tempfile.mkdtemp())
    data = tmp / 'data'
    make_episode(data, '20261211T1000', 1, seed=1)
    for n, val in ((2, False), (3, None)):
        d = make_episode(data, '20261211T1000', n, seed=n)
        ep = json.loads((d / 'episode.json').read_text())
        if val is None:
            ep.pop('success')
        else:
            ep['success'] = val
        (d / 'episode.json').write_text(json.dumps(ep))
    eps, sk = V.load_episodes(data)
    ok([E['key'] for E in eps] == ['20261211T1000/ep_001'], 'v4 성공 회차만 읽음')
    ok(sk.get('20261211T1000/ep_002') == 'success not true' and sk.get('20261211T1000/ep_003') == 'success not true',
       'success false·없음 회차는 수만(사유 success not true)')
    e3, s3 = V3.load_episodes(data)
    ok(len(e3) == 3 and not s3, 'v3는 같은 자료 3회차 모두 읽음(차이는 ①뿐)')
    shutil.rmtree(tmp)
    # 상수·문구: v3 그대로 + 두 칸
    c3, c4 = V3.constants(), V.constants()
    ok(all(c4[k] == c3[k] for k in c3) and set(c4) - set(c3) == {'success_only', 'better_tie', 'base_v3_code_sha256'},
       'v4 상수 = v3 상수 + success_only·better_tie·base_v3_code_sha256')
    ok(V.OUT.name == 'vla_v1_team_v4' and V3.OUT.name == 'vla_v1_team', '출력 폴더 분리(v3 폴더 안 씀)')


if __name__ == '__main__':
    unit()
    v4_changes()
    real_read_only()
    pipeline()
    print('FAILS', len(FAILS))
    sys.exit(1 if FAILS else 0)
