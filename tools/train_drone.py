"""Fine-tune YOLO11n, evaluate on a separate flight and export CPU-compatible ONNX."""

import os
import sys
from pathlib import Path

os.environ["YOLO_AUTOINSTALL"] = "false"
from ultralytics import YOLO

if __name__ == "__main__":
    data = str(Path(sys.argv[1]).resolve())
    model = YOLO(sys.argv[2] if len(sys.argv) > 2 else "yolo11n.pt")
    model.train(
        data=data,
        epochs=8 if len(sys.argv) > 2 else 12,
        imgsz=384,
        batch=32,
        device=0,
        workers=4,
        amp=True,
        cache="ram",
        hsv_h=0.4,
        hsv_s=0.45,
        degrees=10,
        mosaic=0.4,
        close_mosaic=3,
        scale=0.35,
        plots=False,
        project=str(Path.cwd() / "runs"),
        name="paint" if len(sys.argv) > 2 else "office",
    )
    best = YOLO(str(model.trainer.best))
    best.val(data=data, split="test", imgsz=384, device=0, workers=2, plots=False)
    best.export(
        format="onnx", imgsz=384, opset=17, simplify=False, dynamic=False, device="cpu"
    )
