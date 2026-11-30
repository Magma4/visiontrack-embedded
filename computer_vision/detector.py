"""Thin wrapper around OpenCV's official YuNet inference API."""
from dataclasses import dataclass
import math
import cv2
from config import CONFIDENCE, NMS, MIN_FACE


@dataclass(frozen=True)
class Face:
    x: float
    y: float
    w: float
    h: float
    score: float

    @property
    def center(self):
        return self.x + self.w / 2, self.y + self.h / 2

    @property
    def area(self):
        return self.w * self.h


class FaceDetector:
    def __init__(self, model, confidence=CONFIDENCE):
        if not model.is_file():
            raise FileNotFoundError('Run python download_model.py first.')
        self.model = cv2.FaceDetectorYN.create(
            str(model), '', (320, 320), confidence, NMS, 1000,
            cv2.dnn.DNN_BACKEND_OPENCV, cv2.dnn.DNN_TARGET_CPU)
        self.size = None

    def detect(self, frame):
        h, w = frame.shape[:2]
        if self.size != (w, h):
            self.model.setInputSize((w, h))
            self.size = (w, h)
        _, rows = self.model.detect(frame)
        faces = []
        if rows is None:
            return faces
        for row in rows:
            x, y, bw, bh = map(float, row[:4])
            score = float(row[-1])
            if not all(map(math.isfinite, (x, y, bw, bh, score))):
                continue
            # Use the unclipped center; reject centers outside the frame.
            if min(bw, bh) < MIN_FACE or not (0 <= x+bw/2 < w and 0 <= y+bh/2 < h):
                continue
            faces.append(Face(x, y, bw, bh, score))
        return faces
