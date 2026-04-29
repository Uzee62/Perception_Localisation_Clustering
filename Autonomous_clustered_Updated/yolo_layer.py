"""
yolo_layer.py — YOLOv8 detection layer (Layer 00b).

Wraps Ultralytics YOLO. Reads one BGR frame, returns List[BoundingBox]
and the annotated frame.

Unchanged from v1 — BoundingBox.area and .bottom_y properties added
in datatypes.py so this file needs no changes.
"""

import sys
from typing import List, Tuple
import numpy as np

try:
    from ultralytics import YOLO
except ImportError:
    sys.exit("[ERROR] Ultralytics not found.  Run: pip install ultralytics")

from datatypes import BoundingBox


class YOLODetectionLayer:

    def __init__(self, model_path: str,
                 conf_threshold: float = 0.35,
                 device: str = "cpu"):
        model_path = r"C:\Users\LENOVO\Desktop\autonomous\best.pt"
        print(f"[YOLO] Loading model : {model_path}")
        self.model  = YOLO(model_path)
        self.conf   = conf_threshold
        self.device = device
        print(f"[YOLO] Ready  |  device={device}  |  conf>={conf_threshold}")

    def detect(self, frame: np.ndarray
               ) -> Tuple[List[BoundingBox], np.ndarray]:
        results   = self.model(frame, conf=self.conf,
                               device=self.device, verbose=False)[0]
        annotated = results.plot()
        boxes: List[BoundingBox] = []
        for box in results.boxes:
            x1,y1,x2,y2 = box.xyxy[0].cpu().numpy()
            cx   = int((x1+x2)/2)
            cy   = int((y1+y2)/2)
            w    = int(x2-x1)
            h    = int(y2-y1)
            conf = float(box.conf[0])
            cls  = int(box.cls[0])
            boxes.append(BoundingBox(cx, cy, w, h, conf, results.names[cls]))
        return boxes, annotated
