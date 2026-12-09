#!/usr/bin/env python3
"""C1 YOLO11n 학습·독립 test 평가. 데이터와 모델은 로컬 vision_* 폴더에만 저장한다."""
import argparse
import json
import os
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--data', type=Path, default=ROOT / 'vision_data/box_v1/data.yaml')
    parser.add_argument('--output', type=Path, default=ROOT / 'vision_models/box_v1')
    parser.add_argument('--epochs', type=int, default=30)
    parser.add_argument('--imgsz', type=int, default=320)
    parser.add_argument('--threads', type=int, default=4)
    parser.add_argument('--evaluate-weights', type=Path, help='Evaluate existing weights without training')
    args = parser.parse_args()
    if not args.data.is_file() or args.epochs < 1 or args.threads < 1 or args.imgsz < 1:
        parser.error('Existing dataset and positive epochs/threads required')
    if args.evaluate_weights and not args.evaluate_weights.is_file():
        parser.error('Evaluation requires an existing weights file')
    if args.output.exists() and any(args.output.iterdir()):
        parser.error('Output already exists; choose another run name')
    os.environ['YOLO_CONFIG_DIR'] = str(ROOT / 'vision_models/.config')
    import torch
    from ultralytics import YOLO, settings
    # 학습 영상과 지표를 외부 서비스로 자동 전송하지 않는다.
    settings.update({key: False for key in ('sync', 'clearml', 'comet', 'dvc', 'mlflow', 'raytune', 'tensorboard', 'wandb')})
    torch.set_num_threads(args.threads)
    base = ROOT / 'vision_models/yolo11n.pt'
    base.parent.mkdir(parents=True, exist_ok=True)
    weights = args.evaluate_weights or args.output / 'weights/best.pt'
    if args.evaluate_weights is None:
        model = YOLO(str(base))
        model.train(data=str(args.data.resolve()), epochs=args.epochs, imgsz=args.imgsz,
                batch=8, device='cpu', workers=0, project=str(args.output.parent.resolve()),
                name=args.output.name, exist_ok=False, plots=False, seed=42,
                deterministic=True, amp=False, close_mosaic=5, patience=10)
    best = YOLO(str(weights.resolve()))
    evaluation_dir = args.output if args.evaluate_weights else args.output.with_name(args.output.name + '_test')
    metrics = best.val(data=str(args.data.resolve()), split='test', imgsz=args.imgsz,
                       device='cpu', workers=0, plots=False, save_json=False,
                       project=str(evaluation_dir.parent.resolve()), name=evaluation_dir.name,
                       exist_ok=bool(args.evaluate_weights))
    summary = dict(split='test', weights=str(weights.resolve()), imgsz=args.imgsz,
                   map50=float(metrics.box.map50), map50_95=float(metrics.box.map),
                   precision=float(metrics.box.mp), recall=float(metrics.box.mr),
                   inference_ms_per_image=float(metrics.speed['inference']))
    report = Path(metrics.save_dir) / 'evaluation.json'
    report.parent.mkdir(parents=True, exist_ok=True)
    report.write_text(json.dumps(summary, indent=2) + '\n', encoding='utf-8')
    print(report)


if __name__ == '__main__':
    main()
