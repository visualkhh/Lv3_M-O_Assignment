#!/usr/bin/env python3
"""YOLO-LINK-01 PC 노드(Lv3 승인, 설계 YOLO_LINK_DESIGN_20261210.md 73193a44).

/yolo_item/request(sensor_msgs/CompressedImage, JPEG, header.stamp = 그 컬러 stamp, frame_id = 요청 id)
 → YOLO-ITEM-01 best.pt(826d588a, CPU, 평가와 같은 설정 imgsz 640·conf .01·iou .7 → τ .62 이상만)
 → /yolo_item/result(std_msgs/String JSON {req, stamp, model8, tau, res, dets[[cls, conf, x1, y1, x2, y2]…], ms, err}).
- 640×480은 평가와 같은 to360(0.75 축소 + x 80 회색 띠)으로 넣고 상자는 원래 좌표로 돌려준다.
- 결과 문자열만 발행한다(/cmd_vel·/robot_task·팔 명령 없음). 영상은 저장하지 않고 요청마다 한 줄 로그만.
- 시작할 때 best.pt·tau.json SHA가 다르면 시작하지 않는다(종료 2).
실행: run_node.sh (yolo-venv, 시스템 ROS 패키지를 뒤에 붙임).
"""
import argparse
import hashlib
import json
import os
import sys
import time
from pathlib import Path

sys.path.append('/usr/lib/python3/dist-packages')   # yolo-venv에서 rclpy가 쓰는 em(empy) 등
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import numpy as np  # noqa: E402
import cv2  # noqa: E402
import yolo_item_data as D  # noqa: E402

MODEL_SHA = '826d588a848fbd91fe3ca5e1862bacf815c8d7d352f83dbb03e825ec5cca4bda'
TAU_SHA8 = '9e84e35e'
TAU = 0.62


def sha256(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def load(weights, tau_json, threads=4):
    """SHA 대조 후 (모델, τ). 다르면 SystemExit(2)."""
    if sha256(weights) != MODEL_SHA:
        raise SystemExit(f'best.pt SHA 다름({sha256(weights)[:8]} ≠ {MODEL_SHA[:8]}) → 시작 안 함')
    if sha256(tau_json)[:8] != TAU_SHA8 or abs(json.loads(Path(tau_json).read_text())['tau'] - TAU) > 1e-9:
        raise SystemExit(f'tau.json 다름({sha256(tau_json)[:8]} ≠ {TAU_SHA8}) → 시작 안 함')
    import torch
    torch.set_num_threads(threads)
    from ultralytics import YOLO
    return YOLO(str(weights)), TAU


def infer(model, bgr, tau=TAU):
    """BGR 영상 → (res[h, w], dets[[cls, conf, x1, y1, x2, y2]…] 원래 좌표, 오류 문자열)."""
    h, w = bgr.shape[:2]
    if (h, w) == (480, 640):
        im, s, ox = D.to360(bgr), 0.75, 80.0
    elif (h, w) == (360, 640):
        im, s, ox = bgr, 1.0, 0.0
    else:
        return [h, w], [], f'해상도 {w}x{h} 안 받음(640x360·640x480만)'
    p = model.predict(im, imgsz=640, conf=0.01, iou=0.7, verbose=False, device='cpu')[0]
    dets = []
    for c, sc, b in zip(p.boxes.cls.tolist(), p.boxes.conf.tolist(), p.boxes.xyxy.tolist()):
        if sc >= tau:
            dets.append([D.CLASSES[int(c)], round(float(sc), 4), round((b[0] - ox) / s, 1), round(b[1] / s, 1),
                         round((b[2] - ox) / s, 1), round(b[3] / s, 1)])
    return [h, w], dets, ''


def handle(model, data, req, stamp, tau=TAU):
    """JPEG 바이트 → 결과 dict(JSON으로 보낼 것)."""
    t0 = time.perf_counter()
    out = dict(req=req, stamp=[int(stamp[0]), int(stamp[1])], model8=MODEL_SHA[:8], tau=tau, res=None, dets=[], err='')
    try:
        bgr = cv2.imdecode(np.frombuffer(bytes(data), np.uint8), cv2.IMREAD_COLOR)
        if bgr is None:
            out['err'] = 'JPEG 복호 실패'
        else:
            out['res'], out['dets'], out['err'] = infer(model, bgr, tau)
    except Exception as e:   # noqa: BLE001  오류는 err로 돌려줌(Pi는 fail-closed)
        out['err'] = f'{type(e).__name__}: {e}'
    out['ms'] = round((time.perf_counter() - t0) * 1000, 1)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--weights', default=str(D.OUT / 'train/weights/best.pt'))
    ap.add_argument('--tau-json', default=str(D.OUT / 'tau.json'))
    ap.add_argument('--threads', type=int, default=4)
    ap.add_argument('--log-dir', default=str(D.ART / 'yolo_link_v1'))
    a = ap.parse_args()
    model, tau = load(a.weights, a.tau_json, a.threads)
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import CompressedImage
    from std_msgs.msg import String
    rclpy.init()
    node = Node('yolo_item_node')
    pub = node.create_publisher(String, '/yolo_item/result', 10)
    os.makedirs(a.log_dir, exist_ok=True)
    logf = open(os.path.join(a.log_dir, time.strftime('node_%Y%m%dT%H%M%S.jsonl')), 'a', encoding='utf-8')
    warm = handle(model, cv2.imencode('.jpg', np.full((360, 640, 3), 114, np.uint8))[1].tobytes(), 'warm', (0, 0), tau)

    def on_req(m):
        r = handle(model, m.data, m.header.frame_id, (m.header.stamp.sec, m.header.stamp.nanosec), tau)
        pub.publish(String(data=json.dumps(r, ensure_ascii=False)))
        logf.write(json.dumps(dict(t=time.strftime('%H:%M:%S'), **r), ensure_ascii=False) + '\n'); logf.flush()
        print(f'[YOLO] {r["req"]} {r["res"]} 검출 {[(d[0], d[1]) for d in r["dets"]]} {r["ms"]} ms {r["err"]}', flush=True)

    node.create_subscription(CompressedImage, '/yolo_item/request', on_req, 10)
    print(f'yolo_item_node 준비: best {MODEL_SHA[:8]} τ {tau} CPU {a.threads}스레드, ROS_DOMAIN_ID={os.environ.get("ROS_DOMAIN_ID")} '
          f'(첫 추론 {warm["ms"]} ms). Ctrl+C로 끝', flush=True)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        logf.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
