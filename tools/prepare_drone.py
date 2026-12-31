"""Make single-class fuselage pseudo-labels from office flights (640x480)."""

import argparse
from pathlib import Path

import cv2
import numpy as np


def frames(src):
    if src.is_dir():
        for p in sorted(src.glob("*.png")):
            yield cv2.imread(str(p))
    else:
        cap = cv2.VideoCapture(str(src))
        if not cap.isOpened():
            raise ValueError(src)
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            yield frame
        cap.release()


def label(im):
    hsv = cv2.cvtColor(im, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (0, 145, 52), (7, 255, 255)) | cv2.inRange(
        hsv, (173, 145, 52), (179, 255, 255)
    )
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    stats = cv2.connectedComponentsWithStats(mask)[2][1:]
    if not len(stats) or max(stats[:, 4]) < 9:
        return ""
    x, y, w, h, area = max(stats, key=lambda row: row[4])
    if (
        area < 34
        or w < 7
        or h < 5
        or not 0.65 < w / h < 4
        or area < 0.32 * w * h
        or w > 205
    ):
        return None
    return f"0 {(x + w / 2) / 640:.6f} {(y + h / 2) / 480:.6f} {min(w * 1.15, 2 * x + w, 1280 - 2 * x - w) / 640:.6f} {min(h * 1.22, 2 * y + h, 960 - 2 * y - h) / 480:.6f}\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    for key in ("train", "val", "test"):
        parser.add_argument("--" + key, nargs="+", type=Path, required=True)
    args = parser.parse_args()
    root = args.root.resolve()
    root.mkdir(parents=True, exist_ok=False)
    cv2.setNumThreads(1)
    for split in ("train", "val", "test"):
        for group in ("images", "labels"):
            (root / group / split).mkdir(parents=True)
        for i, src in enumerate(getattr(args, split)):
            n = pos = 0
            for j, im in enumerate(frames(src)):
                assert im.shape == (480, 640, 3)
                row = label(im)
                if row is None or (not row and j % 5):
                    continue
                name = f"{i}_{j:05}"
                if not cv2.imwrite(str(root / "images" / split / (name + ".jpg")), im):
                    raise OSError("Could not write camera image")
                (root / "labels" / split / (name + ".txt")).write_text(row)
                n += 1
                pos += bool(row)
            print(split, src, n, pos, flush=True)
    (root / "data.yaml").write_text(
        f"path: {root}\ntrain: images/train\nval: images/val\ntest: images/test\nnames: [drone]\n"
    )


if __name__ == "__main__":
    main()
