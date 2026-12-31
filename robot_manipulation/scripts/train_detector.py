#!/usr/bin/env python3
"""
Trains YOLOv8n on the images of generate_dataset.py and copies the best weights to --out.

  ros2 run robot_manipulation train_detector.py --data datasets/items \
      --out src/robot_manipulation/models/items.pt
"""
import argparse
from pathlib import Path
import shutil

from ultralytics import YOLO
import yaml


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--data', type=Path, default=Path('datasets/items'))
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--epochs', type=int, default=30)
    parser.add_argument('--batch', type=int, default=16)
    parser.add_argument('--workers', type=int, default=4)
    parser.add_argument('--weights', default='yolov8n.pt', help='start weights, downloaded once')
    args = parser.parse_args()

    root = args.data.resolve()
    data = yaml.safe_load((root / 'data.yaml').read_text())
    local = root / 'data.local.yaml'            # ultralytics wants the full path of the dataset
    local.write_text(yaml.safe_dump({**data, 'path': str(root)}))
    model = YOLO(args.weights)
    # both flips are possible views of a tote; the colours tell the classes apart, so keep the hue
    model.train(data=str(local), epochs=args.epochs, batch=args.batch, imgsz=640, workers=args.workers,
                project=str(root / 'runs'), name='train', exist_ok=True, flipud=0.5, degrees=15,
                hsv_h=0.005, seed=1, plots=False)
    best = Path(model.trainer.best)
    metrics = YOLO(str(best)).val(data=str(local), workers=args.workers, plots=False, verbose=False,
                                  project=str(root / 'runs'), name='val', exist_ok=True)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy(best, args.out)
    print(f'mAP50 {metrics.box.map50:.3f}, mAP50-95 {metrics.box.map:.3f}, weights in {args.out}')


if __name__ == '__main__':
    main()
