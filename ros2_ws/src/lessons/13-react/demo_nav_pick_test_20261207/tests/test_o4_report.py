"""o4_first_run_report(PC 전용) 시험: 실제 기록 형식(12-10 190913 pick json의 arm·grip·lift_check 모양) + O4 lying·lying_lower 항목."""
import json
import os
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT / 'lessons/13-react'))
import o4_first_run_report as R  # noqa: E402

FAILS = []


def check(name, ok, info=''):
    print(('PASS ' if ok else 'FAIL ') + name + ('' if ok else f'  {info}'))
    if not ok:
        FAILS.append(name)


ok_rec = dict(run='20261211T100000', argv=['--pick', '--item', 'coke250', '--orientation', 'lying', '--shape', 'measured'], exit_code=0,
              effort_available=True, steps=[
                  {'lying': {'stage': 'first', 'variant': 'coke_lying_narrow', 'width_max': .0552}},
                  {'grasp_target_link1': [.29, 0., -.0748]},
                  {'arm': '3/물품 위', 'dur': 3.0, 'peak_ma': 420},
                  {'lying_lower': {'stage_dz': .03, 'need': .002, 'stage': {'cmd': [.29, 0, -.045], 'actual': [.281, 0, -.0595], 'phi_actual': .9,
                                                                             'ex': .009, 'ey': 0., 'dz_sag': .0145},
                                   'final_cmd': [.299, 0, -.0603], 'final': {'actual': [.2895, 0, -.0752], 'phi_actual': .9, 'pad_above_floor': .0258,
                                                                             'clearance': .0091, 'miss': [.0005, 0, .0004]}}},
                  {'arm': '4a/내리기(목표 +0.03)', 'dur': 2.5, 'peak_ma': 455},
                  {'arm': '4b/내리기(처짐 보정)', 'dur': 2.5, 'peak_ma': 470},
                  {'grip': .0046, 'gap_mm': 53.0, 'gap_old_line_mm': 51.0, 'gap_basis': 'gripper_tip_table_v1.json', 'contact': True, 'held': True},
                  {'arm': '5/들기', 'dur': 2.5, 'peak_ma': 724},
                  {'lift_check': {'grip_held': True, 'depth_valid': .032, 'lift_held': True}}])
o = R.summarize(ok_rec)
check('R1 dz_sag·여유·잡음·들기 전류 뽑음', o['dz_sag'] == .0145 and o['finger_floor_clearance'] == .0091 and o['grip']['held'] is True
      and o['lift_check']['lift_held'] is True and o['lift_peak_ma'] == 724, o)
check('R1 내리기 전류 4a/4b, 4x 없음', o['lower_peak_ma'] == {'4a/': 455, '4b/': 470, '4x/': None}, o['lower_peak_ma'])
t = R.text(o)
check('R1 문구에 네 가지', all(s in t for s in ('① dz_sag 실측: +14.5 mm', '② 도착 뒤 손가락–바닥 여유: +9.1 mm', '③ 잡음: 그리퍼 True', '④ 들기 전류: 724 mA')), t)

ab = json.loads(json.dumps(ok_rec))
ab['exit_code'] = 14
ab['steps'] = ab['steps'][:4] + [{'arm': '4a/내리기(목표 +0.03)', 'peak_ma': 455}, {'arm': '4b/내리기(처짐 보정)', 'peak_ma': 470},
                                 {'arm': '4x/위로(+.06)', 'peak_ma': 500}]
ab['steps'][3]['lying_lower']['final']['clearance'] = .0012
ab['steps'][3]['lying_lower']['abort'] = '도착 뒤 손가락–바닥 여유 1.2 mm < 2 mm'
o = R.summarize(ab)
t = R.text(o)
check('R2 여유 부족 중단: 이유·잡음 없음·들기 전류 없음', o['lower_abort'] and o['grip'] is None and o['lift_peak_ma'] is None
      and '내리기 중단(닫지 않음)' in t and o['lower_peak_ma']['4x/'] == 500, t)

real = ROOT / 'artifacts/bin_look_run_20261210/reports/pick_20261210T190913.json'
if real.exists():
    o = R.summarize(json.load(open(real)))
    t = R.text(o)
    check('R3 실제 세운 콜라 기록(190913): O4 아님 표시·들기 724 mA·누운 기록 없음', not o['shape_measured'] and o['lift_peak_ma'] == 724
          and o['dz_sag'] is None and '누운 물품 기록 없음' in t and 'O4)을 안 탔음' in t, t)
with tempfile.TemporaryDirectory() as d:
    p = os.path.join(d, 'pick.json'); q = os.path.join(d, 'out.json')
    json.dump(ok_rec, open(p, 'w'), ensure_ascii=False)
    rc = R.main([p, '--json', q])
    check('R4 명령줄·--json 저장', rc == 0 and json.load(open(q))['dz_sag'] == .0145)
print('ALL PASS' if not FAILS else f'FAILS {len(FAILS)}: {FAILS}')
