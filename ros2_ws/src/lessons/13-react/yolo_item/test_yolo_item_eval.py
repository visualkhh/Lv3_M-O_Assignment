#!/usr/bin/env python3
"""YOLO-ITEM-01 평가 도구 순수 계산 시험 (python3, ultralytics 안 씀)."""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
import yolo_item_eval as E  # noqa: E402

FAIL = []
def check(n, ok, info=''):
    print(('PASS ' if ok else 'FAIL ') + n + ('' if ok else ' — %s' % (info,)))
    if not ok: FAIL.append(n)

gt = [(0, 100, 100, 150, 200), (3, 300, 100, 350, 160)]
pr = [(0, .9, 102, 98, 152, 198), (0, .3, 400, 50, 420, 90), (2, .8, 300, 100, 350, 160)]
tp, fp, fn = E.match(gt, pr, .5)
check('M1 맞는 클래스·IoU만 TP', tp[0] == 1 and fp[0] == 0 and fn[3] == 1 and fp[2] == 1, (tp, fp, fn))
tp, fp, fn = E.match(gt, pr, .2)
check('M2 τ 낮추면 낮은 conf 오검출이 FP', fp[0] == 1)
items = [(gt, pr)]
t, m, curve = E.pick_tau(items)
check('M3 τ는 낮은 conf 오검출을 빼는 쪽(>.3)', t is not None and t > .3 and len(curve) == 91, (t, m))
check('M4 같은 F1이면 낮은 τ', E.pick_tau([([(0, 0, 0, 10, 10)], [(0, .99, 0, 0, 10, 10)])])[0] == .05)
check('H1 칸 맞음', E.hit([(0, .9, 160, 0, 200, 40)], ['C1'], .5))
check('H2 이웃 1칸 맞음', E.hit([(0, .9, 245, 70, 260, 100)], ['C1'], .5))
check('H3 두 칸 떨어지면 틀림', not E.hit([(0, .9, 330, 0, 350, 40)], ['C1'], .5))
check('H4 다른 클래스·낮은 conf는 안 셈', not E.hit([(3, .9, 160, 0, 200, 40), (0, .1, 160, 0, 200, 40)], ['C1'], .5))
rows = [dict(label='top_cut', cells=['C1'], preds=[(0, .9, 160, 0, 200, 40)]),
        dict(label='whole', cells=['E4'], preds=[(3, .9, 320, 200, 360, 260)]),
        dict(label='absent', cells=[], preds=[(1, .6, 0, 0, 10, 10)]),
        dict(label='absent', cells=[], preds=[]), dict(label='unsure', cells=[], preds=[(0, .9, 0, 0, 5, 5)])]
mm = E.eb_metrics(rows, .5)
check('E1 A1·A2·A3·A4 계산', mm['A1_recall'] == .5 and mm['A2_top_cut_recall'] == 1 and mm['A3_absent_any_det'] == .5
      and mm['A4_present_other_cls'] == .5 and mm['n_unsure'] == 1, mm)
ok, adopt = E.judge(dict(A1_recall=.95, n_top_cut=12, A2_top_cut_recall=.9, A3_absent_any_det=0, A4_present_other_cls=0),
                    {c: .95 for c in E.D.CLASSES}, 12.)
check('J1 모두 통과면 채택', adopt)
ok, adopt = E.judge(dict(A1_recall=.95, n_top_cut=8, A2_top_cut_recall=1., A3_absent_any_det=0, A4_present_other_cls=0),
                    {c: .95 for c in E.D.CLASSES}, 12.)
check('J2 top_cut < 10이면 근거 부족 → 채택 아님', not adopt and 'A2_note' in ok)
ok, adopt = E.judge(dict(A1_recall=.95, n_top_cut=12, A2_top_cut_recall=.9, A3_absent_any_det=.06, A4_present_other_cls=0),
                    {c: .95 for c in E.D.CLASSES}, 12.)
check('J3 A3 넘으면 채택 아님', not adopt)
print('결과:', 'ALL PASS' if not FAIL else 'FAIL %s' % FAIL)
sys.exit(1 if FAIL else 0)
