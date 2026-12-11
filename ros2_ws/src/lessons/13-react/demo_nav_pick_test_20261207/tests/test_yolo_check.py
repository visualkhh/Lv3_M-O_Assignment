#!/usr/bin/env python3
"""YOLO-LINK-01 시험 1(python3): Pi yolo_check 판정·fail-closed·장 고르기·영상 변환. 실물 재생 고정 자료 sameframe_fixture_v1.json(89319436)."""
import sys, os, json
from types import SimpleNamespace as NS
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'pi'))
import yolo_check as Y  # noqa: E402
FAIL = []


def check(n, ok, info=''):
    print(('PASS ' if ok else 'FAIL ') + n + (f'  {info}' if info else ''))
    if not ok:
        FAIL.append(n)


A = os.path.expanduser('~/waffle-mpx-lyrical/artifacts/yolo_link_v1')
fx = json.load(open(f'{A}/sameframe_fixture_v1.json'))
rows = fx['rows']
it = [r for r in rows if r['truth'] == 'item']; fl = [r for r in rows if r['truth'] == 'false']
v_it = [Y.frame_verdict(r['dets'], r['roi'], r['item'])[0] for r in it]
v_fl = [Y.frame_verdict(r['dets'], r['roi'], r['item'])[0] for r in fl]
check('R1 진짜 콜라 후보 38장 모두 맞음', len(it) == 38 and all(v == 'match' for v in v_it), (len(it), v_it.count('match')))
check('R2 거짓 후보 21장(전선·어댑터 9, 수거함 벽 12) 모두 맞음 아님', len(fl) == 21 and all(v != 'match' for v in v_fl), (len(fl), v_fl))
check('R3 480·360 모두 들어 있음', {r['res'][0] for r in it} == {360, 480})

box = lambda c, s, x1, y1, x2, y2: [c, s, x1, y1, x2, y2]   # noqa: E731
roi = (100, 100, 100, 100)
check('V1 cov .50이면 맞음', Y.frame_verdict([box('coke250', .9, 100, 100, 150, 200)], roi, 'coke250')[0] == 'match')
check('V2 cov .49면 맞음 아님', Y.frame_verdict([box('coke250', .9, 100, 100, 149, 200)], roi, 'coke250')[0] == 'none')
check('V3 conf < τ면 안 셈', Y.frame_verdict([box('coke250', .61, 100, 100, 200, 200)], roi, 'coke250')[0] == 'none')
check('V4 다른 클래스가 덮으면 other', Y.frame_verdict([box('chocoemong190_choco', .9, 90, 90, 210, 210)], roi, 'coke250')[:2] == ('other', 'chocoemong190_choco'))
check('V5 같은 클래스·다른 클래스 둘 다 덮으면 맞음', Y.frame_verdict([box('chocoemong190_choco', .9, 90, 90, 210, 210), box('coke250', .7, 100, 100, 200, 200)], roi, 'coke250')[0] == 'match')
m, o, n = ('match', None, .9), ('other', 'chocoemong190_choco', 0), ('none', None, 0)
check('V6 3장 중 2장 맞음 → 통과', Y.candidate_verdict([m, m, n])[:2] == (True, 'match'))
check('V7 3장 중 1장 맞음 → 뺌', Y.candidate_verdict([m, n, n])[:2] == (False, 'none'))
check('V8 3장 중 2장 다른 물품 → 뺌(other)', Y.candidate_verdict([o, o, m])[:2] == (False, 'other') and 'chocoemong190_choco' in Y.candidate_verdict([o, o, m])[2])
check('V9 2장뿐이면 2장 다 맞아야 통과', Y.candidate_verdict([m, m])[0] and not Y.candidate_verdict([m, n])[0])
check('V10 1장뿐이면 통과 못 함(NEED 2)', not Y.candidate_verdict([m])[0])

check('P1 장 고르기 10 → 처음·가운데·끝', Y.pick_frames(10) == [0, 4, 9])
check('P2 장 고르기 3 → 전부, 2 → 전부, 0 → 없음', Y.pick_frames(3) == [0, 1, 2] and Y.pick_frames(2) == [0, 1] and Y.pick_frames(0) == [])
check('P3 장 고르기 4 → 0·1·3', Y.pick_frames(4) == [0, 1, 3])

good = dict(req='r:1', stamp=[5, 7], model8=Y.MODEL8, tau=Y.TAU, res=[360, 640], dets=[['coke250', .9, 1, 2, 3, 4]], err='')
ok = lambda **k: Y.check_result(dict(good, **k), 'r:1', (5, 7), (360, 640))   # noqa: E731
check('F0 맞는 결과는 dets', ok()[0] == [['coke250', .9, 1.0, 2.0, 3.0, 4.0]])
check('F1 req 다름 → None', ok(req='r:2')[0] is None)
check('F2 stamp 다름 → None', ok(stamp=[5, 8])[0] is None)
check('F3 모델 다름 → None', ok(model8='deadbeef')[0] is None)
check('F4 τ 다름 → None', ok(tau=.5)[0] is None and ok(tau=None)[0] is None)
check('F5 해상도 다름 → None', ok(res=[480, 640])[0] is None)
check('F6 노드 오류 → None', ok(err='x')[0] is None)
check('F7 dets 형식·클래스 다름 → None', ok(dets=[['pet', .9, 1, 2, 3, 4]])[0] is None and ok(dets=[[1, 2]])[0] is None and ok(dets=None)[0] is None)
check('F8 dict 아님 → None', Y.check_result(None, 'r:1', (5, 7), (360, 640))[0] is None and Y.check_result('x', 'r:1', (5, 7), (360, 640))[0] is None)

img = np.zeros((2, 3, 3), np.uint8); img[..., 0] = 200   # RGB에서 R=200
msg = lambda enc, arr: NS(encoding=enc, height=arr.shape[0], width=arr.shape[1], step=arr.shape[1] * 3, data=arr.tobytes())   # noqa: E731
check('I1 rgb8 → BGR(R이 마지막 채널)', Y.bgr_of(msg('rgb8', img))[0, 0, 2] == 200 and Y.bgr_of(msg('rgb8', img))[0, 0, 0] == 0)
check('I2 bgr8 → 그대로', Y.bgr_of(msg('bgr8', img))[0, 0, 0] == 200)
check('I3 다른 인코딩·None → None', Y.bgr_of(msg('mono8', img)) is None and Y.bgr_of(None) is None)
check('I4 step에 여백이 있어도 폭만', Y.bgr_of(NS(encoding='rgb8', height=2, width=3, step=12, data=np.zeros((2, 12), np.uint8).tobytes())).shape == (2, 3, 3))
check('C1 클래스 5개·상수(모델 826d588a·τ .62·cov .5·3장·2장·2.0 s·시작 5 s)',
      Y.CLASSES == ['coke250', 'pokeball_soda220_label', 'pokeball_soda220_nolabel', 'chocoemong190_choco', 'chocoemong190_matcha']
      and (Y.MODEL8, Y.TAU, Y.COV_MIN, Y.NSEND, Y.NEED, Y.WAIT_S, Y.PING_S) == ('826d588a', 0.62, 0.5, 3, 2, 2.0, 5.0))
src = open(os.path.join(HERE, '..', 'pi', 'yolo_check.py'), encoding='utf-8').read()
check('S1 발행은 /yolo_item/request 하나뿐(바퀴·팔 명령 없음)', src.count('create_publisher(') == 1 and '/cmd_vel' not in src.replace("'/cmd_vel'", '')
      and '/robot_task' not in src.split('"""', 2)[2] and 'JointTrajectory' not in src)
print('ALL PASS' if not FAIL else f'실패 {len(FAIL)}: {FAIL}')
sys.exit(1 if FAIL else 0)
