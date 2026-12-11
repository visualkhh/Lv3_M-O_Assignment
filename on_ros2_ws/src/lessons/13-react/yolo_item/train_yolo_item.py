#!/usr/bin/env python3
"""YOLO-ITEM-01 학습 1회 (prereg = artifacts/yolo_item_v1/FROZEN.json 의 train 설정).
- 내려받기·외부 전송 0: YOLO_OFFLINE=1(run_train.sh가 설정), amp=False(AMP 확인용 yolo26n.pt 내려받기를 피함), plots=False(글꼴 내려받기 피함).
- 가중치: PC에 있던 yolo11n.pt(SHA 0ebbc80d…)를 결과 폴더로 복사해 씀.
- 끝나면 best.pt → best.onnx(imgsz 640, opset 12) 내보내기.
"""
import argparse, hashlib, json, os, shutil, sys, time
from pathlib import Path

assert os.environ.get('YOLO_OFFLINE') == '1', 'YOLO_OFFLINE=1 필요(run_train.sh로 실행)'
from ultralytics import YOLO  # noqa: E402

W_SRC = Path('/home/pa4/centerpose-practice/yolo11n.pt')
W_SHA = '0ebbc80d4a7680d1'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default=str(Path.home() / 'waffle-mpx-lyrical/artifacts/yolo_item_v1'))
    ap.add_argument('--epochs', type=int, default=None, help='시험용(기본은 prereg 값)')
    a = ap.parse_args()
    out = Path(a.out)
    fz = json.loads((out / 'FROZEN.json').read_text())
    cfg = dict(fz['prereg']['train'])
    if a.epochs:
        cfg['epochs'] = a.epochs
    if (out / 'train').exists():
        sys.exit('멈춤: %s/train 이미 있음(1회만)' % out)
    wd = out / 'weights_src'
    wd.mkdir(exist_ok=True)
    w = wd / 'yolo11n.pt'
    shutil.copy2(W_SRC, w)
    if not hashlib.sha256(w.read_bytes()).hexdigest().startswith(W_SHA):
        sys.exit('멈춤: yolo11n.pt SHA 불일치')
    os.chdir(wd)
    t0 = time.time()
    m = YOLO(str(w))
    m.train(data=str(out / 'dataset/data.yaml'), imgsz=cfg['imgsz'], epochs=cfg['epochs'], patience=cfg['patience'],
            batch=cfg['batch'], workers=cfg['workers'], seed=cfg['seed'], deterministic=True, close_mosaic=cfg['close_mosaic'],
            amp=False, plots=False, project=str(out), name='train', exist_ok=False, verbose=True)
    best = out / 'train/weights/best.pt'
    onnx = YOLO(str(best)).export(format='onnx', imgsz=cfg['imgsz'], opset=12, simplify=False, dynamic=False)
    info = dict(train_s=round(time.time() - t0, 1), cfg=cfg, amp=False, weights_sha256=hashlib.sha256(w.read_bytes()).hexdigest(),
                best_sha256=hashlib.sha256(best.read_bytes()).hexdigest(), onnx=str(onnx),
                onnx_sha256=hashlib.sha256(Path(onnx).read_bytes()).hexdigest())
    (out / 'TRAIN_DONE.json').write_text(json.dumps(info, ensure_ascii=False, indent=1))
    print('학습 끝', json.dumps(info, ensure_ascii=False))


if __name__ == '__main__':
    main()
