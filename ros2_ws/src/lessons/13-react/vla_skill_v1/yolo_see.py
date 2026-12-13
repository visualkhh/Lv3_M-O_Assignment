#!/usr/bin/env python3
"""VLA-SKILL-V2: PC YOLO-ITEM-01(best.pt, τ .62, CPU)을 한 번 올려 두고 사진 경로를 한 줄씩 받아 검출을 JSON 한 줄로 돌려준다.
~/yolo-venv/bin/python yolo_see.py  (stdin: 사진 경로, stdout: {"path":…, "dets":[{"item","conf","box":[x,y,w,h]}], "w","h","ms"})
읽기 전용(파일만 읽음). 바퀴·팔·ROS 0."""
import json, os, pathlib, sys, time

os.environ.setdefault('YOLO_OFFLINE', '1')
W = pathlib.Path(__file__).resolve().parents[3] / 'artifacts/yolo_item_v1/train/weights/best.pt'
TAU = 0.62


def main():
    from ultralytics import YOLO
    m = YOLO(str(W))
    print(json.dumps(dict(ready=True, names=m.names)), flush=True)
    for line in sys.stdin:
        p = line.strip()
        if not p:
            continue
        t = time.time()
        try:
            r = m.predict(p, conf=TAU, device='cpu', verbose=False)[0]
            h, w = r.orig_shape
            dets = [dict(item=r.names[int(c)], conf=round(float(s), 3),
                         box=[round(float(b[0]), 1), round(float(b[1]), 1), round(float(b[2] - b[0]), 1), round(float(b[3] - b[1]), 1)])
                    for c, s, b in zip(r.boxes.cls, r.boxes.conf, r.boxes.xyxy)]
            out = dict(path=p, dets=dets, w=w, h=h, ms=round((time.time() - t) * 1000))
        except Exception as e:  # noqa: BLE001
            out = dict(path=p, error=str(e))
        print(json.dumps(out), flush=True)


if __name__ == '__main__':
    main()
