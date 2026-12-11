#!/usr/bin/env python3
"""TRASH-GRASP O4 첫 실행 보고 뽑기(PC 전용, 로봇·ROS 0, 읽기만).

Lv3(12-10 밤 늦게) O4 설치 승인 조건: 첫 실행 보고에 ① dz_sag 실측 ② 도착 뒤 손가락–바닥 여유 ③ 잡음 여부 ④ 들기 전류.
search_spin(05dfc64d 이후 12-11 설치 판들, 지금 b34d9c00)이 남기는 ~/p3_demo_search/reports/pick_<run>.json의 steps(RUNLOG)에서 그 네 가지와
누운 물품 흐름(잰 값·자리·창 맞추기·멈춘 이유)을 한 화면으로 뽑는다.

사용: python3 lessons/13-react/o4_first_run_report.py <pick_<run>.json> [--json 출력.json]
"""
import argparse
import json
import sys


def first(steps, key):
    return next((s[key] for s in steps if isinstance(s, dict) and key in s), None)


def all_of(steps, key):
    return [s[key] for s in steps if isinstance(s, dict) and key in s]


def arm_peak(steps, label_prefix):
    rows = [s for s in steps if isinstance(s, dict) and isinstance(s.get('arm'), str) and s['arm'].startswith(label_prefix)]
    return rows[-1] if rows else None


def summarize(rec):
    st = rec.get('steps') or []
    lying = all_of(st, 'lying')
    lower = first(st, 'lying_lower')
    grip = next((s for s in st if isinstance(s, dict) and 'grip' in s and 'gap_mm' in s), None)
    lift = first(st, 'lift_check')
    lift_arm = arm_peak(st, '5/들기')
    stops = [dict(where=s['pick_stop'], why=s.get('why')) for s in st if isinstance(s, dict) and 'pick_stop' in s]
    stage = (lower or {}).get('stage') or {}
    final = (lower or {}).get('final') or {}
    out = dict(
        run=rec.get('run'), exit_code=rec.get('exit_code'), argv=rec.get('argv'), effort_available=rec.get('effort_available'),
        shape_measured='measured' in ' '.join(map(str, rec.get('argv') or [])),
        lying_steps=lying,
        target_link1=first(st, 'grasp_target_link1'),
        # Lv3 J1-DIAG Q1(12-11): 실제 잡은 gx — < .285이면 Pi 브래킷 여유 미달 영역(모형 x .275에서 link4~pi_bracket 9.65 mm < 10)
        bracket_low=bracket_low(first(st, 'grasp_target_link1')),
        # Lv3 ① dz_sag 실측(+.03 자세에서 명령 FK − 실제 FK 높이, 양수 = 실제가 낮음)
        dz_sag=stage.get('dz_sag'), ex=stage.get('ex'), ey=stage.get('ey'),
        final_cmd=(lower or {}).get('final_cmd'),
        # Lv3 ② 도착 뒤 손가락–바닥 여유(m)
        finger_floor_clearance=final.get('clearance'), pad_above_floor=final.get('pad_above_floor'),
        phi_actual=final.get('phi_actual'), miss=final.get('miss'),
        lower_abort=(lower or {}).get('abort'),
        # Lv3 ③ 잡음 여부(그리퍼 A표·들기 깊이 — 둘 다 참고용, search_spin 문구 그대로)
        grip=grip, lift_check=lift,
        # Lv3 ④ 들기 전류(arm '5/들기' 최대 mA, effort 못 받으면 None)
        lift_peak_ma=None if lift_arm is None else lift_arm.get('peak_ma'),
        lower_peak_ma={k: (arm_peak(st, k) or {}).get('peak_ma') for k in ('4a/', '4b/', '4x/')},
        stops=stops,
        # 12-11 Lv3: O4-STRAIGHT(끝 쪽 자리 간 방법)·O4-NEAR(멀면 다가가 다시 찾기)·O4-FRESH(센서 새 값 기다림) 기록
        near=all_of(st, 'lying_near'), straight=all_of(st, 'lying_straight'), fresh_wait=all_of(st, 'fresh_wait'),
        sensor_wait=all_of(st, 'sensor_wait'),
        interrupted=any(isinstance(s, dict) and s.get('interrupted') for s in st),
        abort=first(st, 'abort'),
    )
    return out


BRACKET_GX = 0.285   # Lv3 J1-DIAG Q1: 이보다 작은 gx는 '브래킷 여유 미달 영역'(표시만, 동작 안 바꿈)


def bracket_low(t):
    """grasp_target_link1 [gx, gy, ...] → gx < BRACKET_GX면 True, 값 없으면 None."""
    try:
        return float(t[0]) < BRACKET_GX
    except (TypeError, IndexError, ValueError):
        return None


def mm(v):
    return '없음' if v is None else f'{v * 1000:+.1f} mm'


def text(o):
    L = [f"run {o['run']} · 종료 {o['exit_code']} · 인자 {' '.join(map(str, o['argv'] or []))}"]
    if not o['shape_measured']:
        L.append('주의: --shape measured로 돈 실행이 아님 → 누운 물품 흐름(O4)을 안 탔음')
    if o['lying_steps']:
        for r in o['lying_steps']:
            L.append(f"  누운 물품 기록: {json.dumps(r, ensure_ascii=False)[:300]}")
    else:
        L.append('  누운 물품 기록 없음(pick_lying까지 안 감)')
    L.append(f"  잡을 목표(link1): {o['target_link1']}"
             + ('  ← gx < .285: 브래킷 여유 미달 영역(모형 9.65 mm < 10, Lv3 J1-DIAG Q1)' if o.get('bracket_low') else ''))
    L.append('Lv3 보고 4가지')
    L.append(f"  ① dz_sag 실측: {mm(o['dz_sag'])} (앞 {mm(o['ex'])}·옆 {mm(o['ey'])}, +.03 자세에서 명령−실제)")
    L.append(f"  ② 도착 뒤 손가락–바닥 여유: {mm(o['finger_floor_clearance'])} (패드 바닥 위 {mm(o['pad_above_floor'])}, 실제 φ {o['phi_actual']}, 목표와 차 {o['miss']})")
    if o['lower_abort']:
        L.append(f"     내리기 중단(닫지 않음): {o['lower_abort']}")
    g, lc = o['grip'], o['lift_check']
    L.append(f"  ③ 잡음: 그리퍼 {None if g is None else g.get('held')} (간격 {None if g is None else g.get('gap_mm')} mm·접촉 {None if g is None else g.get('contact')}),"
             f" 들기 깊이 {None if lc is None else lc.get('lift_held')} (유효 {None if lc is None else lc.get('depth_valid')}) — 둘 다 참고용")
    L.append(f"  ④ 들기 전류: {o['lift_peak_ma']} mA (effort {'받음' if o['effort_available'] else '못 받음'}),"
             f" 내리기 4a/4b/4x {o['lower_peak_ma']}")
    for r in o.get('near') or []:
        L.append(f"  멀면 다가가기(O4-NEAR): 찾은 {r.get('d_found')} m → 멈춤 {r.get('d_now')} m({r.get('end')}), 다시 찾음 {r.get('ok')}"
                 f"{'' if r.get('ok') else ' — ' + str(r.get('why'))}, 차이 {r.get('shift')} m, 낮은 장애물 막힘 {r.get('lowobs_blocks')}")
    for r in o.get('straight') or []:
        L.append(f"  끝 쪽 자리 직선(O4-STRAIGHT): ok {r.get('ok')} 거리 {r.get('dist')} 쓸기 최소 {r.get('sweep_min')} 끝 {r.get('end')}"
                 f"{'' if r.get('ok') else ' — ' + str(r.get('why'))}")
    fw = o.get('fresh_wait') or []
    L.append(f"  센서 새 값 기다림(O4-FRESH): {'기록 없음(모두 .3 s 안)' if not fw else json.dumps(fw, ensure_ascii=False)[:300]}")
    if o.get('sensor_wait'):
        L.append(f"  sensor_wait: {json.dumps(o['sensor_wait'], ensure_ascii=False)[:300]}")
    if o['stops']:
        L.append(f"  멈춘 곳: {o['stops']}")
    if o['interrupted'] or o['abort']:
        L.append(f"  Ctrl+C {o['interrupted']}·abort {o['abort']}")
    return '\n'.join(L)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('report')
    ap.add_argument('--json')
    a = ap.parse_args(argv)
    rec = json.load(open(a.report))
    o = summarize(rec)
    print(text(o))
    if a.json:
        open(a.json, 'w').write(json.dumps(o, indent=1, ensure_ascii=False))
    return 0


if __name__ == '__main__':
    sys.exit(main())
