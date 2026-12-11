#!/usr/bin/env python3
"""PICK-360 (A8, 12-10) tests — PC only, no robot. python3 로 실행(pytest 아님). ROS 쪽(T5)은 lyrical_env를 source한 뒤.
T1  make_demo_launch(1af8c30e)를 임시 HOME에서 돌려 480 묶음을 만든 뒤 make_demo_launch_360이 새 파일 3개만 만들고 480 묶음은 그대로
T2  capture_robot_360 = 480 사본에서 RealSense 2줄·camera_fps 검사·인자 선언·로그 1줄만 다름(diff 허용 목록), 640,480 문자열 0
T3  pi_pick_demo_360: bringup 경로·camera_fps 전달·인자 선언만 다름 / start_pick_demo_360.sh: --fps 20 거부, exec 줄에 camera_fps
T4  모양이 다르면(infra 줄 없음) 아무것도 쓰지 않고 SystemExit
T5  (ROS) 만든 launch의 start(): camera_fps 20 → ValueError(camera_fps), 15·30 → fps 검사 통과(다음 검사에서 멈춤)
T6  orbit_auto_roi(C2) find_roi: 640x360 공장 K 합성 장면에서 콜라 크기 원기둥 1개 찾음, 같은 장면을 640x480 K로 주면 거부
T7  search_spin.py 코드에 640·480 화소 상수 없음(360은 각도)(사진·ROI는 메시지 크기와 camera_info로만)
"""
import ast, difflib, hashlib, importlib.util, math, os, re, shutil, subprocess, sys, tempfile
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
PI = HERE.parent / 'pi'
L = HERE.parents[1]                      # lessons/13-react
R = L.parents[1]                         # repo
sys.path.insert(0, str(L))
SHARE_SRC = R / 'artifacts/r6_capture_overlay_v2t/install/p3_capture_bringup/share/p3_capture_bringup/launch'
V13L_SRC = R / 'artifacts/pi_capture_runtime_v13l/pi_capture.launch.py'
K360 = [454.388061523438, 0, 323.274353027344, 0, 454.259918212891, 183.854370117188, 0, 0, 1]
K480 = [605.850769042969, 0, 324.365814208984, 0, 605.679870605469, 245.139175415039, 0, 0, 1]
FAILS = []


def check(name, cond, info=''):
    print(('PASS ' if cond else 'FAIL ') + name, info if not cond else '')
    if not cond:
        FAILS.append(name)


def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def make_home():
    h = Path(tempfile.mkdtemp(prefix='pick360_'))
    share = h / 'p3_capture_overlay_v2t/install/p3_capture_bringup/share/p3_capture_bringup/launch'
    share.mkdir(parents=True)
    for n in ('capture_robot.launch.py', 'capture_urdf.py'):
        shutil.copy(SHARE_SRC / n, share / n)
    (h / 'p3_capture_runtime_v13l').mkdir()
    shutil.copy(V13L_SRC, h / 'p3_capture_runtime_v13l/pi_capture.launch.py')
    (h / 'p3_demo_search').mkdir()
    env = dict(os.environ, HOME=str(h))
    r = subprocess.run([sys.executable, '-B', str(PI / 'make_demo_launch.py')], cwd=h / 'p3_demo_search', env=env, capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    return h, env


def changed(a, b):
    return [l for l in difflib.unified_diff(a.splitlines(), b.splitlines(), lineterm='', n=0)
            if l[:1] in '+-' and not l.startswith(('+++', '---'))]


def t1_t4():
    check('T0 원본 SHA(v2t d121beb2·v13l 6366a5ed·make_demo_launch 59640778)',
          sha(SHARE_SRC / 'capture_robot.launch.py')[:8] == 'd121beb2' and sha(V13L_SRC)[:8] == '6366a5ed'
          and sha(PI / 'make_demo_launch.py')[:8] == '59640778')   # 12-11 Lv3 V2U-LAUNCH-FIX-01: 시작 검사 overlay v2t·v2u 둘 다 받음(89822576에서 확인 줄만)   # 12-10 16시: Pi 카메라 중계 끔(사용자) 1af8c30e → 89822576
    h, env = make_home()
    d = h / 'p3_demo_search'
    before = {p.relative_to(d): sha(p) for p in d.rglob('*') if p.is_file()}
    r = subprocess.run([sys.executable, '-B', str(PI / 'make_demo_launch_360.py')], cwd=d, env=env, capture_output=True, text=True)
    check('T1 360 생성 exit 0', r.returncode == 0, r.stdout + r.stderr)
    after = {p.relative_to(d): sha(p) for p in d.rglob('*') if p.is_file()}
    new = sorted(str(k) for k in set(after) - set(before))
    check('T1 새 파일 3개만', new == ['demo_bringup/capture_robot_360.launch.py', 'pi_pick_demo_360.launch.py', 'start_pick_demo_360.sh'], new)
    check('T1 480 묶음 byte 그대로', all(after[k] == v for k, v in before.items()))
    a = (d / 'demo_bringup/capture_robot.launch.py').read_text()
    b = (d / 'demo_bringup/capture_robot_360.launch.py').read_text()
    ch = changed(a, b)
    rem = [l for l in ch if l.startswith('-')]
    check('T2 지운 줄 = infra·depth/colour·msg 3줄뿐', len(rem) == 3 and sum("'640,480,30'" in l for l in rem) == 2, rem)
    add = [l for l in ch if l.startswith('+')]
    check('T2 640,480 문자열 0, 640,360·424,240 +fps', "640,480" not in b and "'640,360,' + fps" in b and b.count("'424,240,' + fps") == 2)
    check('T2 camera_fps 선언(기본 30, 15·30)', "DeclareLaunchArgument('camera_fps', default_value='30', choices=['15', '30'])" in b)
    check('T2 추가 줄은 PICK-360 표시 또는 그 검사·로그', all('PICK-360' in l or 'camera_fps' in l or 'fps' in l or 'ValueError' in l
                                                     or l.startswith('+    mode = ') or l.startswith('+        DeclareLaunchArgument(\'sensors\'')
                                                     for l in add), add)
    compile(b, 'x', 'exec')
    la = (d / 'pi_pick_demo.launch.py').read_text()
    lb = (d / 'pi_pick_demo_360.launch.py').read_text()
    ch2 = changed(la, lb)
    check('T3 pi_pick_demo_360: 지운 줄 = bringup 경로 1줄, 더한 줄 = 경로·camera_fps 2줄·문서 1줄',
          len([l for l in ch2 if l.startswith('-')]) == 1 and len([l for l in ch2 if l.startswith('+')]) == 4 and "capture_robot_360.launch.py'" in lb
          and "'camera_fps': C('camera_fps')," in lb and "DeclareLaunchArgument('camera_fps', default_value='30', choices=['15', '30'])" in lb, ch2)
    st = d / 'start_pick_demo_360.sh'
    check('T3 start 문법(bash -n)', subprocess.run(['bash', '-n', str(st)]).returncode == 0)
    r = subprocess.run(['bash', str(st), '--fps', '20'], env=env, capture_output=True, text=True)
    check('T3 --fps 20 거부(exit 1, source 전)', r.returncode == 1 and '15 또는 30' in r.stdout, (r.returncode, r.stdout, r.stderr))
    s = st.read_text()
    check('T3 exec 줄 = pi_pick_demo_360 + camera_fps:="$FPS", 기본 FPS=30',
          'pi_pick_demo_360.launch.py camera_fps:="$FPS" orbit_profile_file' in s and '\nFPS=30\n' in s and s.count('exec ros2 launch') == 1)
    # T4 모양이 다르면 아무것도 안 씀
    h2, env2 = make_home()
    d2 = h2 / 'p3_demo_search'
    p = d2 / 'demo_bringup/capture_robot.launch.py'
    p.write_text(p.read_text().replace("'depth_module.infra_profile': '640,480,30',", "'depth_module.infra_profile': '848,480,30',"))
    share2 = h2 / 'p3_capture_overlay_v2t/install/p3_capture_bringup/share/p3_capture_bringup/launch/capture_robot.launch.py'
    share2.write_text(p.read_text())          # 설치본과 같게 해서 모양 검사까지 가게 함
    before2 = sorted(str(x) for x in d2.rglob('*'))
    r = subprocess.run([sys.executable, '-B', str(PI / 'make_demo_launch_360.py')], cwd=d2, env=env2, capture_output=True, text=True)
    check('T4 모양 다르면 거부·새 파일 0', r.returncode != 0 and '예상과 다름' in (r.stdout + r.stderr)
          and sorted(str(x) for x in d2.rglob('*')) == before2, r.stderr[-200:])
    r = subprocess.run([sys.executable, '-B', str(PI / 'make_demo_launch_360.py')], cwd=d, env=dict(env, HOME=str(h / 'nohome')),
                       capture_output=True, text=True)
    check('T4 480 묶음 없으면 거부', r.returncode != 0 and 'make_demo_launch' in (r.stdout + r.stderr))
    return h, d


def t5_launch(d):
    try:
        from launch import LaunchContext
    except ImportError:
        print('SKIP T5 (ROS launch 없음: source tools/lyrical_env.bash)'); return
    p = d / 'demo_bringup/capture_robot_360.launch.py'
    spec = importlib.util.spec_from_file_location('cr360', p)
    m = importlib.util.module_from_spec(spec)
    sys.path.insert(0, str(p.parent))
    spec.loader.exec_module(m)
    names = [a.name for a in m.generate_launch_description().entities if hasattr(a, 'name') and type(a).__name__ == 'DeclareLaunchArgument']
    check('T5 launch 인자에 camera_fps', 'camera_fps' in names, names)
    for fps, want in (('20', 'camera_fps'), ('15', 'r6-logical-v2'), ('30', 'r6-logical-v2')):
        ctx = LaunchContext()
        ctx.launch_configurations.update({'mode': 'hardware', 'camera_fps': fps, 'capture_frame_profile': 'UNSET', 'rsp_joint_states_topic': 'UNSET'})
        try:
            m.start(ctx); got = 'no error'
        except ValueError as e:
            got = str(e)
        check(f'T5 start camera_fps {fps} → "{want}" 에서 멈춤', want in got, got)


def render(K, W, H, cam_h=0.30, pitch_deg=25.0, item=(0.60, 0.0), r_item=0.026, h_item=0.133):
    """카메라(odom 원점, 높이 cam_h, 아래로 pitch) 깊이 합성: 바닥 z=0 + 세운 원기둥. → depth_mm, T_cam_to_odom."""
    p = math.radians(pitch_deg)
    # 광학 좌표(x 오른쪽, y 아래, z 앞) → odom(x 앞, y 왼쪽, z 위)
    Rb = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)
    Rp = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    Rm = Rp @ Rb
    T = np.eye(4); T[:3, :3] = Rm; T[:3, 3] = (0, 0, cam_h)
    vv, uu = np.mgrid[0:H, 0:W]
    ray = np.stack([(uu - K[2]) / K[0], (vv - K[5]) / K[4], np.ones_like(uu, float)], -1) @ Rm.T
    o = np.array([0, 0, cam_h])
    t = np.full((H, W), np.inf)
    tf = -o[2] / np.where(ray[..., 2] < -1e-6, ray[..., 2], np.nan)
    t = np.where(np.isfinite(tf) & (tf > 0), tf, t)
    a = ray[..., 0] ** 2 + ray[..., 1] ** 2
    bx, by = o[0] - item[0], o[1] - item[1]
    b = 2 * (ray[..., 0] * bx + ray[..., 1] * by)
    c = bx * bx + by * by - r_item ** 2
    disc = b * b - 4 * a * c
    tc = (-b - np.sqrt(np.maximum(disc, 0))) / (2 * a)
    zc = o[2] + tc * ray[..., 2]
    hit = (disc > 0) & (tc > 0) & (zc >= 0) & (zc <= h_item) & (tc < t)
    t = np.where(hit, tc, t)
    zc_dir = (np.stack([(uu - K[2]) / K[0], (vv - K[5]) / K[4], np.ones_like(uu, float)], -1))[..., 2]
    depth = np.where(np.isfinite(t), t * zc_dir, 0) * 1000.0
    depth[depth > 4000] = 0
    return depth.astype(np.uint16), T


def t6_find_roi():
    import orbit_auto_roi as OAR
    check('T6 orbit_auto_roi = C2 판(1d2875a6)·camera_scale 230a8bdd', sha(L / 'orbit_auto_roi.py')[:8] == '1d2875a6' and sha(L / 'camera_scale.py')[:8] == '230a8bdd')
    dep, T = render(K360, 640, 360)
    f = OAR.find_roi(dep, K360, T, (0.0, 0.0))
    c = f['candidates'][0] if f['candidates'] else {}
    check('T6 640x360: 원기둥 1개 찾음(거리 ≈ .60, 높이 ≈ .133)', f['ok'] and abs(c.get('dist', 0) - 0.60) < 0.04 and abs(c.get('top', 0) - 0.133) < 0.02,
          (f.get('reason'), c))
    roi = f['roi'] or (0, 0, 0, 0)
    check('T6 ROI가 640x360 화면 안', roi[0] + roi[2] <= 640 and roi[1] + roi[3] <= 360, roi)
    g = OAR.find_roi(dep, K480, T, (0.0, 0.0))
    check('T6 640x360 깊이에 640x480 K → camera_info 거부', not g['ok'] and 'camera_info 거부' in g['reason'], g.get('reason'))
    dep4, T4 = render(K480, 640, 480)
    f4 = OAR.find_roi(dep4, K480, T4, (0.0, 0.0))
    c4 = f4['candidates'][0] if f4['candidates'] else {}
    check('T6 같은 장면 640x480도 찾음(같은 거리·높이 ±1 cm)', f4['ok'] and abs(c4.get('dist', 0) - c.get('dist', 9)) < 0.01 and abs(c4.get('top', 0) - c.get('top', 9)) < 0.01,
          (f4.get('reason'), c4))


def t7_search_spin():
    src = (PI / 'search_spin.py').read_text()
    code = [l.split('#')[0] for l in src.splitlines()]
    hits = [i + 1 for i, l in enumerate(code) if re.search(r'(?<![\d.])(480|640)(?![\d.])', l)]
    check('T7 search_spin 코드 줄에 640·480 화소 상수 없음(360은 회전 각도에만 쓰임)', not hits, hits)
    # [대체됨 12-10 16시] 옛 기대: d4de2aa8 고정(그 뒤 판은 모두 실패). Lv3: 지금 설치 대상(승인본)을 기대 — 설치 때마다 이 값과 명령서를 같이 고침.
INSTALLED = 'd18e124a'   # 12-11 Lv3 ROAM-SEARCH-02 승인·Pi 설치본(7bf135f7 + 다가가며 확인·모든 종류 기억·물품 없음 칸·다음 보기 자리, --mem일 때만, roam_mem d8a6e0d0, 「VLA 261211 4 - 미션」). 그 앞 7bf135f7: 12-11 15시 5x Lv3 J1-ENTRY-01 승인·Pi 설치본(1c6bc567 + 누운 물품 J1 자리 두 단계 직선 진입 --lying-j1 기본 꺼짐, 「VLA 261211 3」). 그 앞 1c6bc567: 12-11 Lv3 SEARCH-DIR-01 승인·Pi 설치본(17a65a71 + 찾기 회전 방향 --search-dir, 「VLA 261211 2」). 그 앞 17a65a71: ROAM-SEARCH-01 (a)(4). 그 앞 2b1ffe27: 12-11 Lv3 BIN-RELOC-02 승인·Pi 설치본(d75a72ab + 1의 정렬점 큰 보정: 품질 통과·Q4 초과면 .50 m·25° 안 시작점 8개로 확인 뒤 받고 고친 정렬점으로 본 바닥 길 다시 가기 1번, patch_bigreloc 0a5cc111, 사용자 "지금 바로 올려도 되면 올려. launch꺼있어"). 그 앞 d75a72ab: 12-11 12:0x Lv3 FAR-LOOK-01 최종 판 승인·Pi 설치본(75cd37fe + 2의 먼 물품(.90~1.40 m)도 멈춰 보기 자세로 확인 ffb9dd56, auto_teach bf6a5a3d 함께, 87349677 1회). 그 앞 75cd37fe: 12-11 11:50 Lv3 FRONT-FRAC-01 승인·Pi 설치본(b34d9c00 + 정렬점 bin_reloc 짝 비율을 정면 ±90° 점으로만·수거함 상자 짝 ≥8 막이, 「VLA 261210 4」). 그 앞 b34d9c00: 12-11 11:20 Lv3 O4-NEAR-01 승인·Pi 설치본(d5056462 + 3의 누운 물품 찾은 거리 > .50이면 .45까지 다가가 다시 찾기, patch_near 7f1f1104). 그 앞 d5056462: 12-11 Lv3 O4-FRESH-01·THIN-NEAR-01 합친 판 승인·Pi 설치본(38f15d72 + 1의 THIN-NEAR 65284c71 가까이서 뺀 라이다 점 기록 + 3의 rotate 센서 신선도 patch_fresh a00762fb). 그 앞 38f15d72: 12-11 Lv3 LIDAR-CLUSTER-01 승인·Pi 설치본 = edec92a1 + 라이다 3점 덩어리 기준·정렬점 재생 기록(사용자 "라이다 보완 설치 먼저"). edec92a1 = Lv3 O4-STRAIGHT-01 승인(6bdd5f61 + 누운 물품 끝 쪽 자리 빈손 직선·쓸기 .03·누운 물품 실행 SeenFloor). 그 앞 6bdd5f61: 12-11 Lv3 HELD-LIFT-01 승인·Pi 설치본(2fa89042 + 들기 전후 깊이 유효 변화·그리퍼 목표 판정). 그 앞 2fa89042: 12-11 Lv3 R3-FIX-01 승인·Pi 설치본(05dfc64d + near_closer 안 r3 람다 1줄, 실물 093358 NameError 고침). 그 앞 05dfc64d: 12-11 Lv3 설치 승인·Pi 설치본(최종 판 1회: 867247af ALIGN-TRY→28d14f5c O4→4cf28a62 CONFIRM-EARLY→01aaf143 1의 5패치(TURN-SIDE·NEAR-CLOSER·SENSOR-WAIT·TIMEOUT-RC·BINTAGS-PROV)→LOWOBS·높이 하한 .062, 스크립트 87349677). 그 앞 86160748: 12-10 밤 Lv3 YOLO-LINK-01 설치 승인·Pi 설치본(89bd89ce + --yolo 찾기 확인·ITEM-COLOR bgr8 고침). 그 앞 89bd89ce: 12-10 밤 Lv3 BIN-WALL-FIT-01 승인·Pi 설치본(87db2d26 + 벽에 붙은 수거함 정렬점 맞춤, nav_seen 23f76db7). 그 앞 87db2d26: 12-10 밤 Lv3 BIN-RESET-02 승인·Pi 설치본(50ebef14 + 원위치 지나온 길 되짚기·놓은 뒤 .15 후진). 그 앞 50ebef14: 12-10 밤 Lv3 ITEM-COLOR-01 승인·Pi 설치본(09758447 WALL-SPLIT + 콜라 빨강 비율 확인·Ctrl+C 두 번). 그 앞 4dc5b195: 12-10 밤 Lv3 BIN-RESET-01 승인·Pi 설치본(533f9827 SPEED-X2·CUTLOOK·BIN-NEAR-FIT·SNAPHOME 포함) — 새 판 설치 승인 때 바꿈
check(f'T7 search_spin = Pi 설치 승인본 {INSTALLED}', sha(PI / 'search_spin.py')[:8] == INSTALLED, sha(PI / 'search_spin.py')[:8])


def t8_camera_lift():
    """T8 (12-10 팀 규격 360 집기): camera_check(C2 없으면·모르는 화면·K 안 맞으면 거부) / lift_region_for(4:3 K면 그대로, 16:9 K면 같은 시야 비율)."""
    import types
    import camera_scale as CS
    import orbit_auto_roi as OAR
    src = (PI / 'search_spin.py').read_text()
    tree = ast.parse(src)
    g = dict(math=math, np=np)
    for n in tree.body:
        if isinstance(n, ast.Assign) and any(getattr(t, 'id', '') == 'LIFT_REGION' for t in n.targets):
            exec(compile(ast.Module([n], []), 'ss', 'exec'), g)
    for n in tree.body:
        if isinstance(n, ast.FunctionDef) and n.name in ('camera_check', 'lift_region_for'):
            exec(compile(ast.Module([n], []), 'ss', 'exec'), g)
    info = lambda K, W, H: types.SimpleNamespace(k=K, width=W, height=H)   # noqa: E731
    cc = g['camera_check']
    check('T8 camera_check 640x360 팀 규격 K → 됨', cc(info(K360, 640, 360), OAR, CS)[0], cc(info(K360, 640, 360), OAR, CS))
    check('T8 camera_check 640x480 K → 됨(배율 1)', cc(info(K480, 640, 480), OAR, CS)[0])
    check('T8 camera_check 424x240·K 안 맞음·C2 없음 → 거부', not cc(info(K360, 424, 240), OAR, CS)[0] and not cc(info(K480, 640, 360), OAR, CS)[0]
          and not cc(info(K360, 640, 360), types.SimpleNamespace(), CS)[0] and not cc(info(K360, 640, 360), OAR, None)[0])
    lr = g['lift_region_for']
    r480 = lr(K480, 640, 480, CS)
    check('T8 lift_region_for 640x480 → LIFT_REGION 그대로', all(abs(x - y) < 1e-9 for x, y in zip(r480, g['LIFT_REGION'])), r480)
    r360 = lr(K360, 640, 360, CS)
    ok = all(0 <= v <= 1 for v in r360) and r360[0] < r360[1] and r360[2] < r360[3]
    # 같은 실제 시야: 각 모서리 화소의 광선 방향(탄젠트)이 같아야 함(±1 화소)
    t480 = [((r480[0] * 640) - K480[2]) / K480[0], ((r480[1] * 640) - K480[2]) / K480[0], ((r480[2] * 480) - K480[5]) / K480[4], ((r480[3] * 480) - K480[5]) / K480[4]]
    t360 = [((r360[0] * 640) - K360[2]) / K360[0], ((r360[1] * 640) - K360[2]) / K360[0], ((r360[2] * 360) - K360[5]) / K360[4], ((r360[3] * 360) - K360[5]) / K360[4]]
    check('T8 lift_region_for 640x360 → 화면 안·같은 광선 방향(±1 px)', ok and all(abs(a - b) * K360[0] < 1.0 for a, b in zip(t480, t360)), (r360, t480, t360))
    # 들기 확인: 360 깊이에서 영역 안만 0이면 들림
    d = np.full((360, 640), 800, np.uint16)
    d[int(r360[2] * 360):int(r360[3] * 360), int(r360[0] * 640):int(r360[1] * 640)] = 0
    g2 = dict(np=np, LIFT_REGION=g['LIFT_REGION'], LIFT_VALID_MAX=0.5)
    for n in tree.body:
        if isinstance(n, ast.Assign) and any(getattr(t, 'id', '') == 'LIFT_VALID_MAX' for t in n.targets):
            exec(compile(ast.Module([n], []), 'ss', 'exec'), g2)
        if isinstance(n, ast.FunctionDef) and n.name == 'lift_held':
            exec(compile(ast.Module([n], []), 'ss', 'exec'), g2)
    check('T8 360 깊이: 옮긴 영역이 비면 들림 판정', g2['lift_held'](d, region=r360)[0] is True)
    check('T8 search_spin: 시작 때 camera_check, 들기 확인은 lift_region_for', 'camera_check(S[\'info\'], OAR, CS)' in src and 'lift_region_for(inf_.k' in src)


if __name__ == '__main__':
    h, d = t1_t4()
    t5_launch(d)
    t6_find_roi()
    t8_camera_lift()
    t7_search_spin()
    print(f'\n{"전부 통과" if not FAILS else "실패 " + str(len(FAILS))}')
    sys.exit(1 if FAILS else 0)
