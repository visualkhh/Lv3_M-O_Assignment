#!/usr/bin/env python3
"""MISSION-RUN-V2 시험(ROS·ssh·Pi 없음): 가짜 runner·Pi 상태·사람 확인으로 정책·헷갈림 막기·여러 물품 조건·dry를 확인한다."""
import ast
import contextlib
import io
import json
from pathlib import Path
import re
import sys

sys.dont_write_bytecode = True
HERE = Path(__file__).resolve().parent
ROOT = HERE.__class__('/home/pa4/waffle-mpx-lyrical')   # MISSION-FIX2 후보 폴더(artifacts/bin_tags_v1/cand5/mission)에서 돌림
sys.path.insert(0, str(HERE))
import mission_run as M  # noqa: E402

FAILS = []
SS = ROOT / 'artifacts/bin_tags_v1/cand5/search_spin.py'   # 06747257 SETASIDE-NEAR-01(12-13, 앞 98d913fa = artifacts/setaside_near_v1/search_spin.98d913fa.py) · 98d913fa MISSION-FIX2-01+NEAR-SEE-01(12-12 Pi 임시 폴더 설치본). 앞 cand3 37c65740 MISSION-FIX-ALL-01(Pi 임시 폴더 설치본). 앞: codex_v3 362b9b57(12-11 19시 합침): 미션 BASE = Pi ~/p3_firstview_test_362b9b57(Codex 검토 판, 공유 pi/는 48d45f2a 그대로)
PI = ROOT / 'lessons/13-react/demo_nav_pick_test_20261207/pi'


def check(name, cond, info=''):
    print(('PASS ' if cond else 'FAIL ') + name, info)
    if not cond:
        FAILS.append(name)


def fake(codes):
    calls = []

    def run(cmd, capture=False):
        calls.append(cmd)
        rc = codes[len(calls) - 1]
        if rc == 'KI':
            raise KeyboardInterrupt
        return rc
    return run, calls


def state(confirmed=True, sha=None, broken=False):
    sha = dict(M.APPROVED_PI_SHA, **(sha or {}))
    body = '\n'.join(f'{v}  {k}' for k, v in sha.items() if v)
    tags = '{oops' if broken else json.dumps(dict(confirmed=confirmed, tags={'30': 'can'}, item_category={}))
    return lambda: body + f'\n{M.TAGS_MARK}\n' + tags


def asker(answers):
    seen = []

    def ask(prompt):
        seen.append(prompt)
        return answers[len(seen) - 1] if len(seen) <= len(answers) else ''
    return ask, seen


C, P, K = 'coke250', 'pokeball_soda220_label', 'chocoemong190_choco'
ORDER = M.parse_items(f'{C},{P},{K}')
REV = M.parse_items(f'{K},{P},{C}')

# 1. 표 일치: ITEM_TOP·top-tol 기본값이 search_spin 원본과 같음
src = SS.read_text(encoding='utf-8')
tree = ast.parse(src)
it = next(n for n in ast.walk(tree) if isinstance(n, ast.Assign) and getattr(n.targets[0], 'id', '') == 'ITEM_TOP')
ss_top = {k.value: {kw.arg: kw.value.value for kw in v.keywords} for k, v in zip(it.value.keys, it.value.values)}
check('ITEM_TOP = search_spin 원본', ss_top == M.ITEM_TOP, ss_top)
m = re.search(r"'--top-tol', type=float, default=([0-9.]+)", src)
check('TOP_TOL = search_spin --top-tol 기본', m and float(m.group(1)) == M.TOP_TOL)


def ss_top_lim(path):
    """search_spin 원본의 (STANDING_TOP_MIN, item_top_lim) — 없으면 (None, None)."""
    t = path.read_text(encoding='utf-8')
    mm = re.search(r'^STANDING_TOP_MIN = ([0-9.]+)', t, re.M)
    fn = next((n for n in ast.walk(ast.parse(t)) if isinstance(n, ast.FunctionDef) and n.name == 'item_top_lim'), None)
    if fn is None:
        return None, None
    ns = dict(ITEM_TOP=M.ITEM_TOP, STANDING_TOP_MIN=float(mm.group(1)))
    exec(compile(ast.Module(body=[fn], type_ignores=[]), str(path), 'exec'), ns)
    return float(mm.group(1)), ns['item_top_lim']


def same_lims(f, smin):
    return all(abs(a - b) < 1e-12 for it in M.ITEMS for ori in ('standing', 'lying')
               for a, b in zip(f(it, ori, M.TOP_TOL, smin), M.top_lim(it, ori, M.TOP_TOL, smin)))


smin_now, f_now = ss_top_lim(SS)
if f_now is None:
    check('세움 하한: 승인 판엔 item_top_lim 없음 → STANDING_TOP_MIN None, 범위 = 기대±tol(1409행 식)',
          M.STANDING_TOP_MIN is None and 'abs(top - exp) > a.top_tol' in src
          and all(M.top_lim(i, o) == (M.ITEM_TOP[i][o] - M.TOP_TOL, M.ITEM_TOP[i][o] + M.TOP_TOL) for i in M.ITEMS for o in ('standing', 'lying')))
else:
    check('세움 하한: 승인 판 item_top_lim과 같은 범위·같은 기본값', M.STANDING_TOP_MIN == smin_now and same_lims(f_now, smin_now))
# CRUSHED-CAND-02 후보(「VLA 261210 2」 d083984a, 설치 전) 미리 대조: 값이 오면 상수 한 줄만 바꾸면 되게
CAND = ROOT / 'artifacts/crushed_candidate_v1/cand2/search_spin_lowobs_crushed_on_4cf28a62.py'
if CAND.exists():
    smin_c, f_c = ss_top_lim(CAND)
    check('후보(d083984a→ac73728e, 같은 경로) item_top_lim = mission top_lim(standing_min .062)', smin_c == 0.062 and same_lims(f_c, smin_c), smin_c)
    S_ = 'standing'
    pk, ck, ch = ('pokeball_soda220_label', S_), ('coke250', S_), ('chocoemong190_choco', S_)
    check('하한 .062면: 세운 포켓볼 찾을 때 세운 콜라·초코 헷갈림(지금 판 범위 .135~는 아님)',
          M.confusable(pk, [ck, ch], standing_min=.062) == [ck, ch] and M.confusable(pk, [ck, ch]) == [])
    check('세운 다른 물품은 찌그러지면 낮아짐: 세운 콜라 찾을 때 세운 포켓볼 헷갈림(두 판 모두)',
          M.confusable(ck, [pk], standing_min=.062) == [pk] and M.confusable(ck, [pk]) == [pk])
    lc, lk = ('coke250', 'lying'), ('chocoemong190_choco', 'lying')
    check('누운 물품 찾을 때: 누운 다른 물품(범위 안)·세운 물품(찌그러지면 낮아짐) 모두 헷갈림',
          M.confusable(lc, [lk, pk], standing_min=.062) == M.confusable(lc, [lk, pk]) == [lk, pk])
    check('세운 물품 찾을 때 누운 물품(명목 .045~.053 < lo)은 헷갈림 아님(두 판)',
          M.confusable(ck, [lc, lk], standing_min=.062) == M.confusable(ck, [lc, lk]) == [])
check('search_spin 후보 SHA = 승인표 값', __import__('hashlib').sha256(SS.read_bytes()).hexdigest() == M.APPROVED_PI_SHA['search_spin.py'])
# 미션 태그 표(사용자 12-11 임시 대응표): PC 파일 SHA = 승인표, 대응은 공유 bin_tags.json의 임시 표와 같고 confirmed·provisional true,
# search_spin load_bin_tags(원본 AST)가 받음, 명령에 --bin-tags로 들어감
MT = Path(M.__file__).with_name('bin_tags_mission.json')
check('미션 태그 표 SHA = 승인표 값', __import__('hashlib').sha256(MT.read_bytes()).hexdigest() == M.APPROVED_PI_SHA['bin_tags_mission.json'])
mt, shared = json.loads(MT.read_text(encoding='utf-8')), json.loads((PI / 'bin_tags.json').read_text(encoding='utf-8'))
check('미션 태그 표 = 실제 대응(사용자 12-11 확인: 30 can·31 pet·32 pack), confirmed true·provisional false, 공유 표는 그대로 false',
      mt['tags'] == shared['tags'] == {'30': 'can', '31': 'pet', '32': 'pack'} and mt['item_category'] == shared['item_category']
      and mt['confirmed'] is True and mt['provisional'] is False and shared['confirmed'] is False and '맞아' in mt['note'])
_ns = {}
for _n in ast.parse(src).body:
    if isinstance(_n, ast.Assign) and getattr(_n.targets[0], 'id', '') in ('BIN_TAG_IDS', 'BIN_CATS', 'BIN_TAGS_DEFAULT'):
        exec(compile(ast.Module(body=[_n], type_ignores=[]), 'ss', 'exec'), _ns)
    if isinstance(_n, ast.FunctionDef) and _n.name in ('load_bin_tags', 'bin_tag_accept'):
        exec(compile(ast.Module(body=[_n], type_ignores=[]), 'ss', 'exec'), _ns)
_cfg = _ns['load_bin_tags'](str(MT))
check('search_spin load_bin_tags가 미션 표를 받고, 콜라→30·포켓볼→31·초코→32만 수거함으로 인정',
      _cfg['confirmed'] and _ns['bin_tag_accept'](_cfg, 'coke250')[0] == {30} and _ns['bin_tag_accept'](_cfg, 'pokeball_soda220_label')[0] == {31}
      and _ns['bin_tag_accept'](_cfg, 'chocoemong190_choco')[0] == {32})
check('물품 명령에 --bin-tags bin_tags_mission.json, search_spin에 --bin-tags 인자 있음',
      ' --bin-tags bin_tags_mission.json' in M.pi_command('coke250', 'standing', 1.5) and "'--bin-tags'" in src
      and 'cat bin_tags_mission.json' in M.PI_STATE_CMD)
for fn in ('nav_seen.py', 'lying_grasp.py', 'yolo_check.py', 'gripper_tip_table_v1.json', 'lying_j1.py', 'slip_guard.py'):
    check(f'승인표 {fn} = PC 공유 판', __import__('hashlib').sha256((PI / fn).read_bytes()).hexdigest() == M.APPROVED_PI_SHA[fn])
for _f in ('roam_mem.py', 'lying_pick.py'):   # MISSION-FIX-ALL-01: 임시 폴더 설치본 = cand3(공유 pi/는 그대로, Lv3)
    check(f'승인표 {_f} = 임시 폴더 설치본(cand5)', __import__('hashlib').sha256((SS.parent / _f).read_bytes()).hexdigest() == M.APPROVED_PI_SHA[_f])
_rm = SS.parent / 'roam_mem.py'
check('승인표 roam_mem.py = 설치본(cand5)', __import__('hashlib').sha256(_rm.read_bytes()).hexdigest() == M.APPROVED_PI_SHA['roam_mem.py'], str(_rm))
check('search_spin 후보가 roam_mem을 import(승인표에 있어야 Pi 대조됨)', 'import roam_mem as RM' in SS.read_text())
for fn in ('orbit_auto_roi.py', 'camera_scale.py'):
    check(f'승인표 {fn} = PC 판', __import__('hashlib').sha256((ROOT / 'lessons/13-react' / fn).read_bytes()).hexdigest() == M.APPROVED_PI_SHA[fn])
imports = {n.names[0].name for n in ast.walk(tree) if isinstance(n, ast.Import)} | \
          {n.module for n in ast.walk(tree) if isinstance(n, ast.ImportFrom) and n.module}
local = {f[:-3] for f in M.APPROVED_PI_SHA if f.endswith('.py')} - {'search_spin'}
need = {x for x in imports if (PI / f'{x}.py').exists() or (ROOT / 'lessons/13-react' / f'{x}.py').exists()} - {'auto_teach', 'orbit_simple_ctl', 'orbit_simple_v2', 'arm_ik'}
check('search_spin이 import하는 p3_demo_search 파일 모두 대조(auto_teach·orbit_simple·arm_ik는 다른 폴더/자동 교사)', need <= local, need - local)

# 2. 종료 코드 정책
check('0 done', M.classify(0) == ('done', '넣음'))
check('3·8 skip', M.classify(3)[0] == 'skip' and M.classify(8)[0] == 'skip')
check('14 세움 skip / 누움 stop', M.classify(14, 'standing')[0] == 'skip' and M.classify(14, 'lying')[0] == 'stop')
check('9·11·12·13·4·5·7·130 stop', all(M.classify(c)[0] == 'stop' for c in (9, 11, 12, 13, 4, 5, 7, 130)))
check('255 unknown, 모르는 코드 stop', M.classify(255)[0] == 'unknown' and M.classify(77)[0] == 'stop')
check('15(SLIP-GUARD-01) stop·설명 있음(물품 든 채일 수 있음)', M.classify(15)[0] == 'stop' and '든 채' in M.classify(15)[1] and 'done(15)' in SS.read_text())
for _ori in ('standing', 'lying'):   # Lv3 SLIP-GUARD: 15면 미션 전체 정지(다음 물품 안 함, skip 아님) — 세움·누움 모두
    run, calls = fake([15, 0, 0])
    _its = [('coke250', _ori), ('pokeball_soda220_label', 'standing'), ('chocoemong190_choco', 'standing')]
    s15 = M.run_mission(_its, run, lambda r: None, max_items=3, yolo=True)
    check(f'15({_ori}) → 첫 물품 뒤 미션 정지: 실행 1번, 남은 둘 not_run, skip·placed 없음',
          len(calls) == 1 and s15['results'][0]['status'] == 'stop' and s15['skipped'] == [] and s15['placed'] == []
          and s15['not_run'] == ['pokeball_soda220_label', 'chocoemong190_choco'] and (s15['stopped'] or '').startswith('종료 15'), s15)
run, calls = fake([0, 0])
_fv = M.run_mission([('coke250', 'standing')], lambda c, capture=False: (15, '') if capture else 0, lambda r: None, max_items=1, yolo=True, first_view=True)
check('15가 처음 보기 이동에서 나도 미션 정지(물품 실행 0)', _fv['not_run'] == ['coke250'] and '15' in (_fv['stopped'] or ''), _fv)
# search_spin 후보의 모든 숫자 종료 코드가 표(POLICY·POLICY_BY_ORI·STOP_NOTES)에 있음
codes = {int(x) for x in re.findall(r'return (?:done\()?(\d+)\)?\b', src)} | {int(x) for x in re.findall(r"put_back\([^)]*, (\d+)\)", src)} | {14, 5, 4, 130}
codes -= {1}   # 'return 1'은 보조 함수 값(종료 코드 아님) — 아래에서 확인
known = set(M.POLICY) | {c for c, _ in M.POLICY_BY_ORI} | set(M.STOP_NOTES)
check('후보 판 종료 코드 모두 설명 있음', codes <= known, sorted(codes - known))

# 3. 헷갈림 막기
check('세운 콜라↔초코에몽 헷갈림', M.confusable((C, 'standing'), [(K, 'standing')]) == [(K, 'standing')])
check('세운 포켓볼은 콜라·초코와 안 헷갈림(.037·.052 > .035)', M.confusable((P, 'standing'), [(C, 'standing'), (K, 'standing')]) == [])
check('누운 물품끼리 모두 헷갈림', len(M.confusable((C, 'lying'), [(P, 'lying'), (K, 'lying')])) == 2)
run, calls = fake([0, 0, 0])
s = M.run_mission(ORDER, run, lambda r: None, max_items=3)
check('세움 하한 .062(최종 판): 세운 셋, YOLO 없음 → 셋 다 헷갈림 거절, 바퀴·팔 0 (하한 전 판은 포켓볼만 실행)',
      M.STANDING_TOP_MIN == 0.062 and s['refused_confusable'] == [C, P, K] and s['placed'] == [] and len(calls) == 0, s)
run, calls = fake([0, 0, 0])
s = M.run_mission(REV, run, lambda r: None, max_items=3)
check('순서 바꿔도 셋 다 거절(목록 순서 그대로)', s['refused_confusable'] == [K, P, C] and s['placed'] == [])
_old = M.STANDING_TOP_MIN
M.STANDING_TOP_MIN = None
try:
    run, calls = fake([0, 0, 0])
    s = M.run_mission(ORDER, run, lambda r: None, max_items=3)
finally:
    M.STANDING_TOP_MIN = _old
check('(비교) 하한 없는 옛 판이면: 콜라·초코 거절, 포켓볼만 실행', s['refused_confusable'] == [C, K] and s['placed'] == [P] and len(calls) == 1, s)
run, calls = fake([0, 0, 0])
s = M.run_mission(ORDER, run, lambda r: None, max_items=3, yolo=True)
check('--yolo면 셋 다 실행·넣음, 명령에 --yolo', s['placed'] == [C, P, K] and all(c.endswith(' --yolo') for c in calls))
run, calls = fake([3, 0, 0])
s = M.run_mission(M.parse_items(f'{C},{P}'), run, lambda r: None, max_items=2, yolo=True)
check('콜라·포켓볼(--yolo): 콜라 skip 3이면 포켓볼 계속', s['skipped'] == [C] and s['placed'] == [P])
run, calls = fake([0, 0])
s = M.run_mission(M.parse_items(f'{C},{P}'), run, lambda r: None, max_items=2)
check('콜라·포켓볼(--yolo 없음, 하한 .062): 둘 다 거절(포켓볼 범위 .062~.205에 콜라 듦, 콜라 범위에 찌그러진 포켓볼 듦)',
      s['refused_confusable'] == [C, P] and s['placed'] == [] and len(calls) == 0, s)

# 4. 정지·unknown·자세
run, calls = fake([0, 9, 0])
s = M.run_mission(ORDER, run, lambda r: None, max_items=3, yolo=True)
check('9 → 정지, 남은 물품 not_run', s['placed'] == [C] and s['not_run'] == [K] and len(calls) == 2)
run, calls = fake([255])
s = M.run_mission(ORDER, run, lambda r: None, max_items=3, yolo=True)
check('255 → unknown·정지', s['unknown_robot_state'] == [C] and s['stopped'] and len(calls) == 1)
run, calls = fake(['KI'])
s = M.run_mission(ORDER, run, lambda r: None, max_items=3, yolo=True)
check('Ctrl+C → 130 stop', s['results'][0]['rc'] == 130 and s['stopped'])
check('LYING_OPEN 기본 True(사용자 12-11 누운 물품 열기)', M.LYING_OPEN is True)
M.LYING_OPEN = False
run, calls = fake([0])
s = M.run_mission(M.parse_items(f'{C}:lying,{P}'), run, lambda r: None, max_items=2)
check('누운 물품은 LYING_OPEN 전 거절(움직임 0), 다음 물품 실행', s['refused'] == [C] and s['placed'] == [P] and len(calls) == 1)
M.LYING_OPEN = True
run, calls = fake([14, 0])
s = M.run_mission(M.parse_items(f'{C}:lying,{P}'), run, lambda r: None, max_items=2, yolo=True)
check('LYING_OPEN이면 --shape measured, 누운 14는 stop', '--shape measured' in calls[0] and s['stopped'] and s['not_run'] == [P])
run, calls = fake([0, 0])
s = M.run_mission(M.parse_items(f'{C}:lying,{P}'), run, lambda r: None, max_items=2, yolo=True)
check('LYING_OPEN이면 누운 물품도 --bin·미션 태그 표로 넣기(0 → done), 다음 물품 실행', '--bin ' in calls[0] and '--bin-tags bin_tags_mission.json' in calls[0]
      and '--orientation lying' in calls[0] and s['placed'] == [C, P] and len(calls) == 2)
try:
    M.parse_items(f'{C},{C}')
    check('같은 물품 두 번 거부', False)
except ValueError:
    check('같은 물품 두 번 거부', True)

# 5. Pi 상태(Lv3 M1·M3)
check('상태 일치·confirmed', M.pi_state(state(True))[:2] == (True, True))
check('confirmed=false', M.pi_state(state(False))[:2] == (True, False))
check('search_spin SHA 다르면 실패', M.pi_state(state(True, {'search_spin.py': 'a' * 64}))[0] is False)
check('lying_pick 빠지면 실패', M.pi_state(state(True, {'lying_pick.py': None}))[0] is False)
check('bin_tags 모양 틀리면 실패', M.pi_state(state(True, broken=True))[0] is False)
_prov = lambda: state(True)().replace('"confirmed": true', '"confirmed": true, "provisional": true')  # noqa: E731
_ok, _conf, _note = M.pi_state(_prov)
check('임시 표면 여러 물품 허용 + 안내에 "임시 표·실제 대응 아님"', _ok and _conf and '임시 표' in _note and '실제 대응 아님' in _note, _note)


def boom():
    raise RuntimeError('ssh exit 255')


check('읽기 실패 = 실패(fail-closed)', M.pi_state(boom)[0] is False)
run, calls = fake([0, 0, 0])
try:
    M.run_mission(ORDER, run, lambda r: None, state_reader=state(False), yolo=True)
    check('confirmed=false면 2개 이상 거부', False)
except ValueError:
    check('confirmed=false면 2개 이상 거부', len(calls) == 0)
run, calls = fake([0])
s = M.run_mission(ORDER[:1], run, lambda r: None, state_reader=state(False), yolo=True)
check('confirmed=false·1개는 실행', s['placed'] == [C])
seq = [state(True)(), state(True)(), state(True, {'nav_seen.py': 'b' * 64})()]
it_ = iter(seq)
run, calls = fake([0, 0, 0])
s = M.run_mission(ORDER, run, lambda r: None, state_reader=lambda: next(it_), yolo=True)
check('물품 사이 Pi 파일이 바뀌면 그 물품 전에 정지', s['placed'] == [C] and s['not_run'] == [P, K] and len(calls) == 1, s)

# 6. 사람 확인
ask, seen = asker(['', ''])
run, calls = fake([0, 0, 0])
s = M.run_mission(ORDER, run, lambda r: None, max_items=3, yolo=True, ask=ask, report_reader=lambda: 'pick_x.json\n')
check('물품 사이 확인 2번(첫 물품 전 없음), 보고서 이름 보임', len(seen) == 2 and 'pick_x.json' in seen[0] and '① 팔' in seen[0])
check('보고서 이름 기록', s['results'][0]['report'] == 'pick_x.json')
ask, seen = asker(['q'])
run, calls = fake([0, 0, 0])
s = M.run_mission(ORDER, run, lambda r: None, max_items=3, yolo=True, ask=ask)
check('q면 정지, 남은 물품 not_run', s['placed'] == [C] and s['not_run'] == [P, K] and len(calls) == 1)
ask, seen = asker([''])
run, calls = fake([0, 0])
s = M.run_mission(M.parse_items(f'{C}:lying,{P},{K}:lying'), run, lambda r: None, max_items=3, ask=ask)
check('거절(움직임 0) 뒤에는 확인 안 묻고, 실행 뒤에만(누운 콜라 거절 → 세운 포켓볼 실행 → 확인 1번 → 누운 초코 거절)',
      len(seen) == 1 and s['placed'] == [P] and len(calls) == 1, s)

# 6b. 처음 보기 자리(FIRSTBIN-NAV-01)
R = json.loads((ROOT / 'artifacts/firstbin_view_v1/result.json').read_text())
plan = R['maps']['A']['plan']
check('FIRST_VIEW = firstbin_view 결과(세 지도 같은 값)', all(R['maps'][k]['plan']['turn1_deg'] == M.FIRST_VIEW['turn1_deg'] and
      R['maps'][k]['plan']['move_m'] == M.FIRST_VIEW['move_m'] and R['maps'][k]['plan']['all_ok'] for k in 'ABC'), M.FIRST_VIEW)
cmds = M.first_view_cmds()
check('처음 보기 명령 = --turn θ, --move d --move-alt .3(FIRSTVIEW-DETOUR-01), --turn −θ (search_spin 단독 명령)',
      cmds[0].endswith(f"--turn {M.FIRST_VIEW['turn1_deg']:g}") and cmds[1].endswith(f"--move {M.FIRST_VIEW['move_m']:g} --move-alt {M.FIRST_VIEW_ALT:g}")
      and cmds[2].endswith(f"--turn {-M.FIRST_VIEW['turn1_deg']:g}") and all('--pick' not in c and '--bin' not in c for c in cmds))
# SEEN-MOVE-01 Lv3 Q1 조건(12-11): 처음 보기 전진의 카메라 낮은 장애물 검사는 search_spin LOWOBS가 켜졌을 때만 돎 → 미션은 --no-lowobs를 절대 넘기지 않음
_seen = [c for c in cmds] + [M.pi_command(i, o, 1.5, yolo=y) for i in ('coke250', 'chocoemong190_choco', 'pokeball_soda220_label') for o in ('standing', 'lying') for y in (True, False)]
check('SEEN-MOVE Q1: 미션이 만드는 모든 Pi 명령(처음 보기 3개·물품 12개)에 --no-lowobs 없음, mission_run.py 원문에도 no-lowobs·no_lowobs 없음',
      all('--no-lowobs' not in c for c in _seen) and 'no-lowobs' not in (HERE / 'mission_run.py').read_text() and 'no_lowobs' not in (HERE / 'mission_run.py').read_text(), len(_seen))
check('SEEN-MOVE: search_spin 후보의 --move 전진은 LOWOBS 켜짐일 때 카메라 띠 검사(mv_cam)', "mv_cam = a.move > 0 and LOWOBS['on']" in src and "lowobs_blocked(hits, lambda: MV_STATE[0]['target']" in src)
for flag in ("'--turn', type=float", "'--move', type=float"):
    check(f'search_spin 후보 판에 {flag.split(",")[0]} 있음', flag in src)
run, calls = fake([0, 0, 0, 0, 0, 0, 0])
s = M.run_mission(ORDER, run, lambda r: None, max_items=3, yolo=True, first_view=True)
check('first_view: 네 명령(MISSION-FIX2 .40 전진 추가) 뒤 물품 셋', len(calls) == 7 and calls[4].find('--pick') > 0 and s['placed'] == [C, P, K])
run, calls = fake([0, 5])
s = M.run_mission(ORDER, run, lambda r: None, max_items=3, yolo=True, first_view=True)
check('first_view 직진 5(막힘) → 미션 정지, 물품 실행 0', len(calls) == 2 and s['not_run'] == [C, P, K] and '종료 5' in s['stopped'])
run, calls = fake([0, 0, 0, 0])
s = M.run_mission(ORDER[:1], run, lambda r: None, state_reader=state(True, {'search_spin.py': 'c' * 64}), max_items=1, first_view=True)
check('first_view 전 Pi SHA 불일치면 바퀴 0', len(calls) == 0 and s['stopped'])
check('종료 10(회전·이동 시간 초과, 1의 다음 판) = stop, 처음 보기 이동 중이면 미션 정지',
      M.classify(10)[0] == 'stop' and '시간 초과' in M.classify(10)[1])
run, calls = fake([0, 10])
s = M.run_mission(ORDER, run, lambda r: None, max_items=3, yolo=True, first_view=True)
check('first_view 직진 10 → 미션 정지, 물품 실행 0', len(calls) == 2 and s['not_run'] == [C, P, K] and '종료 10' in s['stopped'])

# 6c. Lv3 Q4b (a): 처음 보기 이동은 Pi 출력의 실제 각·거리를 기록만(차이로 멈추지 않음)
check('출력 읽기: 회전 끝·이동 끝', M.parse_first_view_out('제자리 +31° 회전 — ...\n회전 끝: 29.2° (명령 +31°)\n') == dict(actual_deg=29.2, actual_m=None)
      and M.parse_first_view_out('이동 끝: 0.541 m\n') == dict(actual_deg=None, actual_m=0.541)
      and M.parse_first_view_out('') == dict(actual_deg=None, actual_m=None))
outs = iter([(0, '회전 끝: 29.2° (명령 +31°)\n'), (0, '이동 끝: 0.401 m\n'), (0, '회전 끝: -30.9° (명령 -31°)\n'), (0, '이동 끝: 0.395 m\n')])
seen = []


def cap_run(cmd, capture=False):
    seen.append(capture)
    return next(outs)


logs = []
why = M.run_first_view(cap_run, logs.append)
ends = [r for r in logs if r['event'] == 'first_view_end']
check('first_view: capture=True로 부르고 실제 값 기록, 덜 가도(.401<.583) 멈추지 않음(기준 없음)',
      why is None and seen == [True] * 4 and [e['actual_deg'] for e in ends] == [29.2, None, -30.9, None]
      and [e['actual_m'] for e in ends] == [None, 0.401, None, 0.395], ends)   # MISSION-FIX2: .40 전진 다리
check('물품 실행은 capture 안 씀(v1과 같음)', 'rc = runner(cmd)\n' in Path(M.__file__).read_text(encoding='utf-8'))

# 7. dry·main
buf = io.StringIO()
with contextlib.redirect_stdout(buf):
    rc = M.main(['--items', f'{C},{P},{K}', '--no-yolo'])
rows = [json.loads(x) for x in buf.getvalue().splitlines() if x.startswith('{')]
check('dry --no-yolo: 종료 0, 앞 물품 넣었다고 가정 — 콜라·포켓볼은 헷갈림 안내(하한 .062), 초코(마지막)만 명령',
      rc == 0 and rows[0]['cmd'] is None and rows[1]['cmd'] is None and rows[2]['cmd'] and '--yolo 필요' in rows[1]['note'], rows)
buf = io.StringIO()
with contextlib.redirect_stdout(buf):
    M.main(['--items', f'{C},{P},{K}', '--yolo'])
rows = [json.loads(x) for x in buf.getvalue().splitlines() if x.startswith('{')]
check('dry --yolo: 셋 다 명령', all(r['cmd'] and ' --yolo' in r['cmd'] for r in rows))
buf = io.StringIO()
with contextlib.redirect_stdout(buf):
    rc = M.main(['--items', f'{C},{P},{K}'])
out_txt = buf.getvalue()
rows = [json.loads(x) for x in out_txt.splitlines() if x.startswith('{')]
check('--yolo 기본 켬(사용자 12-11): 옵션 없이도 셋 다 --yolo 명령, dry 끝줄에 YOLO 켬',
      rc == 0 and len(rows) == 3 and all(r['cmd'] and ' --yolo' in r['cmd'] and ' --mem ~/p3_demo_search/mem/mission_' in r['cmd'] for r in rows) and 'YOLO 켬(기본)' in out_txt, rows)
buf = io.StringIO()
with contextlib.redirect_stdout(buf):
    M.main(['--items', C, '--no-yolo'])
rows = [json.loads(x) for x in buf.getvalue().splitlines() if x.startswith('{')]
check('--no-yolo: 명령에 --yolo 없음', len(rows) == 1 and rows[0]['cmd'] and '--yolo' not in rows[0]['cmd'], rows)
src_main = (HERE / 'mission_run.py').read_text(encoding='utf-8')
check('--run 시작 화면에 YOLO 켬/끔 줄', "print('[YOLO] '" in src_main and '종료 2' in src_main)
# 빨강 비율 측정 근거(목록 밖 물품을 콜라 색 규칙이 못 거름) — 파일·값 고정
RED = ROOT / 'artifacts/mission_run_v2/red_items_480.json'
red = json.loads(RED.read_text(encoding='utf-8'))
check('빨강 근거: 세운 초코 ≥.08 비율 .816·세운 콜라 최소 .415(콜라 색 규칙 .08은 초코를 못 거름)',
      red['chocoemong190_choco|standing']['frac_ge_08'] == 0.816 and red['coke250|standing']['min'] == 0.415)
check('PC는 /cmd_vel·/robot_task 안 냄(문자열 없음)', '/cmd_vel\'' not in (HERE / 'mission_run.py').read_text() and
      'create_publisher' not in (HERE / 'mission_run.py').read_text())

# ROAM-SEARCH-01 (a)(12-11 Lv3 조건부 승인): 미션 물품 실행마다 같은 기억 파일
c_mem = M.pi_command('coke250', 'standing', 1.5, yolo=True, mem=M.mem_path('20261211T140000'))
c_mk = M.pi_command('coke250', 'standing', 1.5, yolo=True, mem=M.mem_path('20261211T140000'), mem_kinds=[('coke250', 'standing'), ('pokeball_soda220_label', 'lying')])
check('ROAM-02 --mem-kinds: 미션 물품 전부를 넘김(--mem 있을 때만), search_spin 인자와 맞음',
      c_mk.endswith(' --mem-kinds coke250:standing,pokeball_soda220_label:lying') and '--mem-kinds' not in M.pi_command('coke250', 'standing', 1.5, mem_kinds=[('coke250', 'standing')])
      and "ap.add_argument('--mem-kinds'" in SS.read_text())
check('ROAM: --mem 경로 붙음(미션마다 새 파일 mission_<시각>.json)', c_mem.endswith(' --mem ~/p3_demo_search/mem/mission_20261211T140000.json'), c_mem)
try:
    M.pi_command('coke250', 'standing', 1.5, mem='~/x; rm -rf ~'); bad_ok = False
except ValueError:
    bad_ok = True
check('ROAM: 정해진 꼴 밖 기억 경로는 거부(ssh 명령에 섞이지 않게)', bad_ok)
seen_cmds = []
M.run_mission([('coke250', 'standing'), ('pokeball_soda220_label', 'standing')], lambda c: seen_cmds.append(c) or 3, lambda r: None,
              max_items=2, yolo=True, mem=M.mem_path('20261211T140000'))
check('ROAM: 두 물품 모두 같은 --mem', len(seen_cmds) == 2 and all(' --mem ~/p3_demo_search/mem/mission_20261211T140000.json' in c for c in seen_cmds), seen_cmds)
buf = io.StringIO()
with contextlib.redirect_stdout(buf):
    M.main(['--items', 'coke250', '--no-mem'])
rows = [json.loads(x) for x in buf.getvalue().splitlines() if x.startswith('{')]
check('ROAM: --no-mem이면 --mem 없음(전과 같음)', len(rows) == 1 and '--mem' not in rows[0]['cmd'], rows)
def _raises(fn):
    try:
        fn()
    except ValueError:
        return True
    return False


# MK1~MK3: 기억 파일 키 = (대화 stamp, launch) — Lv3 MISSION-FIX-ALL-01 조건 1
p1 = M.mem_path('20261211T140000', 'launch_261211094214'); p2 = M.mem_path('20261211T140000', 'launch_261211101500')
check('MK1 같은 대화라도 launch가 다르면 다른 기억 파일', p1 != p2 and p1.endswith('_launch261211094214.json'), (p1, p2))
check('MK2 같은 대화·같은 launch면 같은 파일', p1 == M.mem_path('20261211T140000', 'launch_261211094214'))
ok_cmd = M.pi_command('coke250', 'standing', 1.5, yolo=True, mem=p1)
check('MK3 launch 붙은 기억 경로도 Pi 명령 검사 통과, 다른 모양은 거부', '--mem ' + p1 in ok_cmd and
      _raises(lambda: M.pi_command('coke250', 'standing', 1.5, yolo=True, mem='~/p3_demo_search/mem/mission_1;rm.json')))
print('결과:', 'ALL PASS' if not FAILS else f'{len(FAILS)} FAIL {FAILS}')
sys.exit(1 if FAILS else 0)
