"""Randomize shell paint on training flights only, preserving shadows and geometry."""

import sys
from pathlib import Path

import cv2
import numpy as np


def main():
    src, dst = (Path(p).resolve() for p in sys.argv[1:3])
    dst.mkdir(exist_ok=False, parents=True)
    (dst / "images/train").mkdir(parents=True)
    (dst / "labels").symlink_to(src / "labels", target_is_directory=True)
    rng = np.random.default_rng(73)
    cv2.setNumThreads(1)
    for p in sorted((src / "images/train").glob("*.jpg")):
        out = dst / "images/train" / p.name
        lab = (src / "labels/train" / p.with_suffix(".txt").name).read_text()
        if not lab or rng.random() < 0.25:
            out.symlink_to(p)
            continue
        _, x, y, w, h = map(float, lab.split())
        im = cv2.imread(str(p))
        crop = im[
            max(0, int((y - h * 2) * 480)) : int((y + h * 2) * 480),
            max(0, int((x - w * 2) * 640)) : int((x + w * 2) * 640),
        ]
        hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)
        mask = ((hsv[:, :, 0] < 10) | (hsv[:, :, 0] > 169)) & (hsv[:, :, 1] > 80)
        hsv[mask, 0] = rng.integers(180)
        hsv[mask, 1] = (
            rng.integers(0, 32) if rng.random() < 0.65 else rng.integers(60, 251)
        )
        hsv[mask, 2] = np.clip(hsv[mask, 2] * rng.uniform(0.5, 1.2), 0, 255)
        crop[mask] = cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)[mask]
        if not cv2.imwrite(str(out), im):
            raise OSError("Could not write camera image")
    (dst / "data.yaml").write_text(
        f"path: {dst}\ntrain: images/train\nval: {src}/images/val\ntest: {src}/images/test\nnames: [drone]\n"
    )


if __name__ == "__main__":
    main()
