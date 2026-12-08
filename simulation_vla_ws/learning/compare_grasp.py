"""Compare a student run (ros_student.py --trace) with the teacher's grasp from the same docking.

  python3 learning/compare_grasp.py                       # newest student trace, its dock, newest teacher grasp
  python3 learning/compare_grasp.py --student DIR --teacher DIR --dock DIR

Everything is in the simulated arm frame (joint2 calibration applied, as the student sees it). Fingertip =
end_effector_link (centre between the finger ends), r = reach from joint1, z = height above the floor.

  teacher plan   the floor_grasp waypoints for the docked item (teacher_grasp.grasp_targets)
  teacher run    where the real arm got to in teacher_grasp.py --execute (grasp.json)
  student        what the student asked for (action, after temporal ensembling) and where the arm was (state)

The questions it answers: did the student ask for the teacher's grasp point (model), and did the arm get there
(arm/controller)? When the gripper closed, where was the fingertip relative to the item?
"""
import argparse
import json
import math
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent/'sim')]
import floor_grasp as F       # noqa: E402
import real_arm               # noqa: E402
import teacher_grasp as G     # noqa: E402

CLOSING = .005                # gripper target below this (m) counts as "close"


def tip(q4):
    (r, z), pitch = F.fk(np.asarray(q4, float))
    return r, z + F.SHOULDER_Z, pitch


def lowest(q4):
    return F.finger_lowest(*np.asarray(q4, float)[1:4])[1]


def newest(pattern, test=lambda p: True, before=None):
    paths = [p for p in real_arm.RUNS.glob(pattern) if test(p) and (before is None or p.stat().st_mtime <= before)]
    return max(paths, key=lambda p: p.stat().st_mtime, default=None)


def has_docked(p):
    f = p/'dock.jsonl'
    return f.exists() and '"docked"' in f.read_text()


def load_student(path):
    rows = [json.loads(line) for line in (path/'trace.jsonl').read_text().splitlines() if line.strip()]
    run = json.loads((path/'run.json').read_text()) if (path/'run.json').exists() else {}
    return rows, run


def student_summary(rows):
    """Key moments of a student trace (sim frame)."""
    t = np.array([r['elapsed'] for r in rows])
    state = np.array([r['state'][2:7] for r in rows])
    action = np.array([r['action'][2:7] for r in rows])
    out = dict(t=t, state=state, action=action)
    a_tip = np.array([tip(q[:4]) for q in action])
    s_tip = np.array([tip(q[:4]) for q in state])
    out['a_tip'], out['s_tip'] = a_tip, s_tip
    out['a_low'] = np.array([lowest(q[:4]) for q in action])
    out['s_low'] = np.array([lowest(q[:4]) for q in state])
    closing = np.nonzero(action[:, 4] < CLOSING)[0]
    out['close_i'] = int(closing[0]) if len(closing) else None
    out['skipped'] = sum(r['sent'] is None for r in rows)
    out['guarded'] = sum(bool(r.get('floor_guard')) for r in rows)
    return out


def fmt(r, z):
    return f'{r*1000:4.0f} / {z*1000:4.0f}'


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--student', type=Path, help='ros_student --trace folder (default: newest)')
    parser.add_argument('--teacher', type=Path, help='teacher_grasp log folder (default: newest with stages)')
    parser.add_argument('--dock', type=Path, help='precise_dock log used by the student run (default: newest '
                                                  'docked one before it)')
    parser.add_argument('--every', type=float, default=1., help='Timeline step (s)')
    args = parser.parse_args()

    student = args.student or newest('*/trace.jsonl')
    student = student.parent if student and student.name == 'trace.jsonl' else student
    if student is None:
        raise SystemExit('no student trace (ros_student.py --trace)')
    rows, run = load_student(student)
    dock = args.dock or newest('dock-*', has_docked, before=(student/'trace.jsonl').stat().st_mtime)
    teacher = args.teacher or newest('grasp-*', lambda p: (p/'grasp.json').exists()
                                     and json.loads((p/'grasp.json').read_text()).get('stages'))

    print(f"학생: {student.name}  ({Path(run.get('policy', '?')).name}, \"{run.get('instruction', '?')}\")")
    plan_tip = None
    if dock is not None:
        record, _ = G.latest_dock(dock)
        plan = G.item_plan(record['item'], record['est'])
        targets, info = G.grasp_targets(plan, record['grip_xy'], record['pose'])
        stages = {name: q for name, q, _, _ in targets}
        plan_tip = tip(stages['approach'])
        print(f"도킹: {dock.name}  ({record['item']}, {'세움' if record['est']['pose'] == 'upright' else '눕힘'}, "
              f"높이 {record['est']['height']*1000:.0f} mm)")
        print(f"teacher 계획 (이 도킹 기준): 잡기 지점 r/z {fmt(*plan_tip[:2])} mm, 1번 관절 "
              f"{math.degrees(info['joint1']):+.1f}도, 손목 {math.degrees(plan_tip[2]):.0f}도")
    else:
        print('도킹 기록 없음: teacher 계획과 비교하지 않습니다.')
    if teacher is not None:
        g = json.loads((teacher/'grasp.json').read_text())
        print(f"teacher 실행: {teacher.name} (도킹 {Path(g['dock_log']).parent.name}), 끝에 "
              f"{'물체를 들고 있음' if g.get('held_at_end') else '빈 그리퍼'}")
        for st in g['stages']:
            if st['stage'] in ('approach', 'close', 'lift'):
                print(f"  {st['stage']:8s} 목표 {fmt(*tip(st['target_sim'])[:2])}  도착 {fmt(*tip(st['reached_sim'])[:2])} mm, "
                      f"그리퍼 {st['gripper']*1000:+.1f} mm")

    s = student_summary(rows)
    modes = [r.get('mode') for r in rows if r.get('mode')]
    if modes:
        from collections import Counter
        count = Counter(f"{m['item']} {m['pose']}" for m in modes)
        print('학생의 잡기 종류 판단: ' + ', '.join(f'{k} {v}회' for k, v in count.most_common()))
    print(f"\n학생 시간표 (r / z mm, 손끝 중심; 최저 = 손가락 최저점 높이)")
    print('   t  | 학생 요청 r / z   최저 | 실제 팔 r / z   최저 | 그리퍼 요청/실제 mm | 1번 관절 요청 도')
    next_t = -1.
    for i in range(len(rows)):
        if s['t'][i] + 1e-9 < next_t and i != s['close_i'] and i != len(rows) - 1:
            continue
        next_t = s['t'][i] + args.every
        mark = ' <- 닫기 시작' if i == s['close_i'] else ''
        print(f"{s['t'][i]:5.1f} | {fmt(*s['a_tip'][i][:2])}  {s['a_low'][i]*1000:+5.0f} | "
              f"{fmt(*s['s_tip'][i][:2])}  {s['s_low'][i]*1000:+5.0f} | {s['action'][i][4]*1000:+5.1f} / "
              f"{s['state'][i][4]*1000:+5.1f}  | {math.degrees(s['action'][i][0]):+5.1f}{mark}")

    print('\n요약')
    ia = int(np.argmin(s['a_tip'][:, 1]))
    print(f"  학생이 요청한 가장 낮은 손끝: r/z {fmt(*s['a_tip'][ia][:2])} mm (t {s['t'][ia]:.1f} s), "
          f"손가락 최저 {s['a_low'][ia]*1000:+.0f} mm")
    ist = int(np.argmin(s['s_tip'][:, 1]))
    print(f"  실제 팔이 간 가장 낮은 손끝:  r/z {fmt(*s['s_tip'][ist][:2])} mm (t {s['t'][ist]:.1f} s)")
    if s['close_i'] is not None:
        i = s['close_i']
        print(f"  닫기 시작 (t {s['t'][i]:.1f} s): 요청 손끝 {fmt(*s['a_tip'][i][:2])}, 실제 손끝 {fmt(*s['s_tip'][i][:2])} mm, "
              f"요청 손목 {math.degrees(s['a_tip'][i][2]):.0f}도")
        kinds = {f"{it} {'세움' if po == 'upright' else '눕힘'}": F.plan(it, po)['grip']
                 for it in ('can_slim', 'pet_bottle', 'paper_pack') for po in ('upright', 'lying')}
        req = np.array([s['a_tip'][i][0], s['a_tip'][i][1], s['a_tip'][i][2]])
        name, g = min(kinds.items(), key=lambda kv: np.hypot((kv[1][0] - req[0])*1000, (kv[1][1] - req[1])*1000)
                      + abs(math.degrees(kv[1][2] - req[2])))
        print(f"  닫을 때 요청 자세가 가장 닮은 teacher 잡기: {name} (r/z {fmt(g[0], g[1])} mm, 손목 {math.degrees(g[2]):.0f}도)")
    else:
        print('  학생이 그리퍼를 닫으라고 요청하지 않았습니다.')
    if plan_tip is not None:
        ref = s['close_i'] if s['close_i'] is not None else ia
        dr_a, dz_a = (s['a_tip'][ref][:2] - plan_tip[:2])*1000
        dr_s, dz_s = (s['s_tip'][ref][:2] - plan_tip[:2])*1000
        print(f"  teacher 잡기 지점과 차이 ({'닫기 시작' if s['close_i'] is not None else '가장 낮은 요청'} 시점): "
              f"학생 요청 r {dr_a:+.0f} / z {dz_a:+.0f} mm, 실제 팔 r {dr_s:+.0f} / z {dz_s:+.0f} mm")
        model = math.hypot(dr_a, dz_a)
        arm = math.hypot(dr_s - dr_a, dz_s - dz_a)
        verdict = ('학생 모델이 잘못된 곳을 요청함' if model > 20 else '학생 요청은 teacher와 비슷함') + ', ' + \
                  ('팔이 요청을 따라가지 못함' if arm > 20 else '팔은 요청을 따라감')
        print(f'  판정: {verdict} (요청 오차 {model:.0f} mm, 추종 오차 {arm:.0f} mm; 20 mm 기준)')
    lag = np.abs(s['action'][:, 1] - s['state'][:, 1])
    print(f"  2번 관절 요청-실제 차이: 최대 {math.degrees(lag.max()):.0f}도 (t {s['t'][int(np.argmax(lag))]:.1f} s)")
    print(f"  건너뛴 결정 {s['skipped']}개, 바닥 보호로 올린 명령 {s['guarded']}개, 총 {len(rows)}개")
    return 0


if __name__ == '__main__':
    sys.exit(main())
