"""Train the item detector (YOLO segmentation, 10 classes of learning/detect_dataset.py) and export ONNX.

Ultralytics is installed apart from the training venv's torch (disk space): ~/waffle_mpx/.detect-deps.

  PYTHONPATH=~/waffle_mpx/.detect-deps ~/IsaacLab-course/.venv/bin/python learning/train_detector.py \
      /data/detect/datasets/sim-v1/data.yaml --name sim-v1

Result: /data/detect/runs/<name>/weights/best.pt and best.onnx (input 1x3x640x640, letterboxed). With
data_real.yaml next to data.yaml (detect_dataset.py --real) the best weights are also scored on the real val frames.
Augmentation: colour (hsv), small rotation/scale/translate, left-right flip (all ten classes are mirror symmetric),
no up-down flip (the wrist camera never looks at the floor upside down), mosaic until the last 10 epochs.
"""
import argparse
import os
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('data', type=Path, help='data.yaml from learning/detect_dataset.py')
    parser.add_argument('--model', default='yolo26s-seg.pt', help='Start weights (COCO pretrained) or a .pt to resume from')
    parser.add_argument('--name', required=True)
    parser.add_argument('--project', type=Path, default=Path('/data/detect/runs'))
    parser.add_argument('--epochs', type=int, default=80)
    parser.add_argument('--imgsz', type=int, default=640)
    parser.add_argument('--batch', type=int, default=16, help='16 fits the 8 GB laptop GPU at 640 for the s model')
    parser.add_argument('--workers', type=int, default=8)
    parser.add_argument('--patience', type=int, default=25)
    parser.add_argument('--no-export', action='store_true')
    parser.add_argument('--resume', action='store_true',
                        help='go on from <project>/<name>/weights/last.pt after an interrupted run (same settings)')
    args = parser.parse_args()

    weights = Path('/data/detect/weights')
    weights.mkdir(parents=True, exist_ok=True)
    os.chdir(weights)          # Ultralytics downloads the pretrained weights into the working folder
    from ultralytics import YOLO
    if args.resume:
        YOLO(str(args.project/args.name/'weights'/'last.pt')).train(resume=True)
    else:
        YOLO(args.model).train(data=str(args.data.resolve()), epochs=args.epochs, imgsz=args.imgsz, batch=args.batch,
                               workers=args.workers, patience=args.patience, project=str(args.project), name=args.name,
                               exist_ok=False, seed=0, cos_lr=True, close_mosaic=10,
                               hsv_h=.02, hsv_s=.6, hsv_v=.45, degrees=8., translate=.1, scale=.4, fliplr=.5, flipud=0.,
                               mosaic=1., mixup=0., plots=True)
    best = args.project/args.name/'weights'/'best.pt'
    metrics = YOLO(str(best)).val(data=str(args.data.resolve()), imgsz=args.imgsz, split='val', plots=True,
                                  project=str(args.project), name=f'{args.name}-val')
    print('box mAP50-95', round(float(metrics.box.map), 4), 'mask mAP50-95', round(float(metrics.seg.map), 4), flush=True)
    real = args.data.parent/'data_real.yaml'          # learning/detect_dataset.py --real: the real val frames alone
    if real.exists():
        m = YOLO(str(best)).val(data=str(real.resolve()), imgsz=args.imgsz, split='val', plots=True,
                                project=str(args.project), name=f'{args.name}-val-real')
        print('REAL box mAP50', round(float(m.box.map50), 4), 'box mAP50-95', round(float(m.box.map), 4),
              'mask mAP50-95', round(float(m.seg.map), 4), flush=True)
        for i, c in enumerate(m.names.values()):
            if i in m.box.ap_class_index:
                k = list(m.box.ap_class_index).index(i)
                print(f'  {c:22s} box mAP50 {m.box.ap50[k]:.3f}  mask mAP50 {m.seg.ap50[k]:.3f}', flush=True)
    if not args.no_export:
        onnx = YOLO(str(best)).export(format='onnx', imgsz=args.imgsz, simplify=True, dynamic=False)
        print('ONNX', onnx, flush=True)


if __name__ == '__main__':
    main()
