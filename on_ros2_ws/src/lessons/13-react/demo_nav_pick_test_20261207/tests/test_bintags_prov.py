"""BINTAGS-PROV-01 시험: load_bin_tags·bin_tag_accept를 떼어 실제 표 두 개(공유 bin_tags.json, 미션 bin_tags_mission.json)와 가짜 표로 확인.
P0 실제 미션 표(12-11 사용자 확인 74886403: confirmed true·provisional false) → '태그 대응 확인됨' 문구·임시 문구 없음
P1 미션 표에 provisional true만 켠 사본 → 문구 '임시 대응표(실제 대응 아님)', '확인됨' 없음, 받는 번호는 provisional 없을 때와 같음
   (12-11: 미션 표가 실제 표로 바뀌어 'provisional true' 전제가 낡음 → 사본으로 확인. 4가 알려 줌)
P2 provisional 없음·confirmed true → 지금 문구 '태그 대응 확인됨' 그대로
P3 공유 표(confirmed false) → 지금처럼 모든 번호·'확인 전'
P4 provisional이 true가 아닌 값("yes") → 지금과 같음(시작 거부 안 함)
P5 정적: RUNLOG bin_tags에 provisional
사용: python3 test_bintags_prov.py [search_spin.py] — 인자 없으면 ../pi/search_spin.py"""
import ast, json, sys, tempfile, os
from pathlib import Path

SS = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parent.parent / 'pi' / 'search_spin.py'
SRC = SS.read_text()
mod = ast.parse(SRC)
names = ('load_bin_tags', 'bin_tag_accept')
consts = ('BIN_TAG_IDS', 'BIN_CATS', 'BIN_TAGS_DEFAULT')
nodes = [n for n in mod.body if (isinstance(n, ast.FunctionDef) and n.name in names) or
         (isinstance(n, ast.Assign) and any(isinstance(t, ast.Name) and t.id in consts for t in n.targets))]
G = {}
exec(compile(ast.Module(nodes, []), 'search_spin', 'exec'), G)
R = Path.home() / 'waffle-mpx-lyrical'
SHARED = R / 'lessons/13-react/demo_nav_pick_test_20261207/pi/bin_tags.json'
MISSION = R / 'lessons/13-react/mission_run_v2/bin_tags_mission.json'
FAIL = []


def ok(c, msg):
    print(('PASS ' if c else 'FAIL ') + msg)
    if not c:
        FAIL.append(msg)


def tmp(d):
    f = tempfile.NamedTemporaryFile('w', suffix='.json', delete=False); json.dump(d, f); f.close(); return f.name


m = json.loads(MISSION.read_text())
c0 = G['load_bin_tags'](str(MISSION))
acc0, why0 = G['bin_tag_accept'](c0, 'coke250')
ok(m.get('confirmed') is True and m.get('provisional') is not True and c0['provisional'] is False
   and why0.startswith('태그 대응 확인됨') and '임시' not in why0 and acc0 == {30},
   f"P0 실제 미션 표(confirmed {m.get('confirmed')}·provisional {m.get('provisional')}) → 확인됨 문구 | {why0}")
mp = dict(m, provisional=True, confirmed=True)
pp = tmp(mp)
cfg = G['load_bin_tags'](pp)
acc, why = G['bin_tag_accept'](cfg, 'coke250')
m2 = dict(mp); m2.pop('provisional', None)
p2 = tmp(m2)
acc2, why2 = G['bin_tag_accept'](G['load_bin_tags'](p2), 'coke250')
ok('임시 대응표(실제 대응 아님)' in why and '확인됨' not in why and acc == acc2 == {30}, f'P1 미션 표 → 임시 문구·받는 번호 같음 {sorted(acc)} | {why}')
ok(why2.startswith('태그 대응 확인됨') and cfg['provisional'] is True, f'P2 provisional 없으면 지금 문구 | {why2}')
s = G['load_bin_tags'](str(SHARED))
acc3, why3 = G['bin_tag_accept'](s, 'coke250')
ok(acc3 == set(G['BIN_TAG_IDS']) and '확인 전' in why3 and s['provisional'] is False, f'P3 공유 표(확인 전) 그대로 {sorted(acc3)} | {why3}')
m4 = dict(m); m4['provisional'] = 'yes'
p4 = tmp(m4)
c4 = G['load_bin_tags'](p4)
acc4, why4 = G['bin_tag_accept'](c4, 'coke250')
ok(c4['provisional'] is False and why4.startswith('태그 대응 확인됨') and acc4 == {30}, f'P4 provisional "yes" → 지금과 같음(거부 안 함) | {why4}')
ok("provisional=BIN_TAGS[0].get('provisional', False)" in SRC, 'P5 RUNLOG bin_tags에 provisional')
for f in (pp, p2, p4):
    os.unlink(f)
print('FAILS', len(FAIL))
sys.exit(1 if FAIL else 0)
