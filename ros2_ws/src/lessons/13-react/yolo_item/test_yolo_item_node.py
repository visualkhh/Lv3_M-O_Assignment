#!/usr/bin/env python3
"""YOLO-LINK-01 시험 2(yolo-venv, CPU): PC 노드 핵심(handle·infer·load). EB-360을 JPEG로 넣으면 평가 예측(eb_preds.jsonl)과 같은지.
실행: YOLO_OFFLINE=1 CUDA_VISIBLE_DEVICES= ~/yolo-venv/bin/python test_yolo_item_node.py"""
import sys, json, tempfile, shutil
from pathlib import Path
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import numpy as np  # noqa: E402
import cv2  # noqa: E402
import yolo_item_node as N  # noqa: E402
import yolo_item_data as D  # noqa: E402
FAIL = []


def check(n, ok, info=''):
    print(('PASS ' if ok else 'FAIL ') + n + (f'  {info}' if info else ''))
    if not ok:
        FAIL.append(n)


m, tau = N.load(D.OUT / 'train/weights/best.pt', D.OUT / 'tau.json')
check('L1 best.pt·tau.json SHA 맞으면 시작', tau == 0.62)
tmp = Path(tempfile.mkdtemp())
try:
    bad = tmp / 'best.pt'; bad.write_bytes(b'x')
    try:
        N.load(bad, D.OUT / 'tau.json'); check('L2 best.pt 다르면 시작 안 함', False)
    except SystemExit as e:
        check('L2 best.pt 다르면 시작 안 함', 'SHA 다름' in str(e))
    tj = tmp / 'tau.json'; tj.write_text(json.dumps(dict(tau=0.5)))
    try:
        N.load(D.OUT / 'train/weights/best.pt', tj); check('L3 tau.json 다르면 시작 안 함', False)
    except SystemExit as e:
        check('L3 tau.json 다르면 시작 안 함', 'tau.json 다름' in str(e))
finally:
    shutil.rmtree(tmp)

L = json.loads((D.OUT / 'eb_list_v1.json').read_text())['items']
P = {json.loads(l)['id']: json.loads(l) for l in (D.OUT / 'eb_preds.jsonl').read_text().splitlines()}
diff, n, md, ms = 0, 0, 0.0, []
for e in L:
    if e['res'] != 360:
        continue
    im = D.to360(cv2.imread(str(D.ART / e['rgb'])))
    data = cv2.imencode('.jpg', im, [cv2.IMWRITE_JPEG_QUALITY, 90])[1].tobytes()
    r = N.handle(m, data, f'eb:{n}', (11, 22), tau)
    n += 1; ms.append(r['ms'])
    a = sorted([p for p in P[e['id']]['preds'] if p[1] >= tau]); b = sorted([[D.CLASSES.index(d[0]), d[1]] + d[2:] for d in r['dets']])
    if [p[0] for p in a] != [p[0] for p in b] or r['err'] or r['res'] != [360, 640] or r['stamp'] != [11, 22] or r['req'] != f'eb:{n - 1}':
        diff += 1
    for p, q in zip(a, b):
        md = max(md, max(abs(x - y) for x, y in zip(p[2:], q[2:])))
check('E1 EB-360 59장 JPEG → 평가 예측과 τ 이상 클래스 같음(달라진 장 0)', n == 59 and diff == 0, (n, diff))
check('E2 상자 좌표 차 ≤ 1 px', md <= 1.0, round(md, 2))
check('E3 결과에 model8·τ·req·stamp', r['model8'] == '826d588a' and r['tau'] == 0.62)
print(f'     CPU handle 평균 {np.mean(ms):.1f} ms, p95 {np.percentile(ms, 95):.1f} ms')

fx = json.load(open(D.ART / 'yolo_link_v1/sameframe_fixture_v1.json'))['rows']
r480 = [x for x in fx if x['res'][0] == 480 and x['truth'] == 'item'][0]
im = cv2.imread(str(D.ART / (r480['f'][:-5] + '.jpg')))
res, dets, err = N.infer(m, im, tau)
co = [d for d in dets if d[0] == 'coke250']
check('M1 640×480은 to360 넣고 상자를 480 좌표로 되돌림', res == [480, 640] and not err and co and all(0 <= d[2] < d[4] <= 640 and 0 <= d[3] < d[5] <= 480 for d in co))
x, y, w, h = r480['roi']; cx = x + w / 2
check('M2 되돌린 480 상자가 깊이 ROI 가운데를 지남', any(d[2] <= cx <= d[4] for d in co), (cx, [d[2:] for d in co]))
check('M3 다른 해상도는 err', N.infer(m, np.zeros((240, 320, 3), np.uint8), tau)[2] != '')
check('M4 깨진 JPEG는 err(예외 아님)', N.handle(m, b'notjpeg', 'x', (0, 0), tau)['err'] != '')
src = (HERE / 'yolo_item_node.py').read_text(encoding='utf-8')
check('S1 노드 발행은 /yolo_item/result 하나(바퀴·팔 명령 없음)', src.count('create_publisher(') == 1 and "'/yolo_item/result'" in src
      and 'cmd_vel' not in src.split('"""', 2)[2] and 'robot_task' not in src.split('"""', 2)[2] and 'JointTrajectory' not in src)   # 설명문 밖 코드만
check('S2 GPU 안 씀(device cpu, run_node.sh CUDA_VISIBLE_DEVICES 비움)', "device='cpu'" in src and 'CUDA_VISIBLE_DEVICES=' in (HERE / 'run_node.sh').read_text())
# YOLO-DOMAIN-FIX(12-11): 셸 ROS_DOMAIN_ID(bashrc 26)와 상관없이 23, YOLO_DOMAIN이면 그 값
import os, subprocess as _sp
_probe = (HERE / 'run_node.sh').read_text(encoding='utf-8').split('export RMW_IMPLEMENTATION')[0].replace('source ', ': ')
def _dom(env):
    r = _sp.run(['bash', '-c', _probe + '\necho "DOM=$ROS_DOMAIN_ID"'], capture_output=True, text=True, env=env)
    return [l for l in r.stdout.splitlines() if l.startswith('DOM=')], r.stderr
_base = {k: v for k, v in os.environ.items() if k not in ('ROS_DOMAIN_ID', 'YOLO_DOMAIN')}
d1, e1 = _dom(dict(_base, ROS_DOMAIN_ID='26'))
d2, _ = _dom(dict(_base))
d3, _ = _dom(dict(_base, ROS_DOMAIN_ID='26', YOLO_DOMAIN='78'))
check('S3 셸 ROS_DOMAIN_ID=26이어도 노드는 23(경고 출력)', d1 == ['DOM=23'] and '쓰지 않음' in e1, (d1, e1.strip()))
check('S4 아무것도 없으면 23', d2 == ['DOM=23'], d2)
check('S5 모의 YOLO_DOMAIN=78이면 78', d3 == ['DOM=78'], d3)
print('ALL PASS' if not FAIL else f'실패 {len(FAIL)}: {FAIL}')
sys.exit(1 if FAIL else 0)
