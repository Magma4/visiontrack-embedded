
"""VisionTrack V2 - Person detection using YOLO11n."""

import math
from dataclasses import dataclass
from pathlib import Path
import torch

from ultralytics import YOLO


@dataclass(frozen=True)
class Person:

    x: float
    y: float
    w: float
    h: float
    score: float

    @property
    def center(self):
        return (
            self.x + self.w / 2,
            self.y + self.h / 2
        )

    @property
    def upper_center(self):
        # Approximate head and upper-body position
        return (
            self.x + self.w / 2,
            self.y + self.h * 0.20
        )

    @property
    def area(self):
        return self.w * self.h

    def contains(self, point):

        px, py = point

        return (
            self.x <= px <= self.x + self.w
            and self.y <= py <= self.y + self.h
        )


class PersonDetector:

    def __init__(self, confidence=0.60):

        model_path = (
            Path(__file__).resolve().parent
            / "models"
            / "yolo11n.pt"
        )

        if not model_path.is_file():
            raise FileNotFoundError("Missing bundled models/yolo11n.pt")
        self.model = YOLO(str(model_path))
        self.confidence = confidence
        # Automatically select the best available device
        if torch.backends.mps.is_available():
            self.device = "mps"
        elif torch.cuda.is_available():
            self.device = "cuda"
        else:
            self.device = "cpu"

        print(f"Person detection device: {self.device.upper()}")

    def detect(self, frame):

        results = self.model.predict(
            source=frame,
            classes=[0],
            conf=self.confidence,
            imgsz=416,
            device=self.device,
            verbose=False
        )

        people = []

        for result in results:

            if result.boxes is None:
                continue

            for box in result.boxes:

                x1, y1, x2, y2 = (
                    box.xyxy[0].cpu().tolist()
                )

                score = float(
                    box.conf[0].item()
                )

                w = x2 - x1
                h = y2 - y1

                height, width = frame.shape[:2]
                if (not all(math.isfinite(v) for v in (x1,y1,x2,y2,score))
                        or not self.confidence <= score <= 1
                        or x1 < 0 or y1 < 0 or x2 > width or y2 > height
                        or min(w, h) < 40):
                    continue

                people.append(
                    Person(x1, y1, w, h, score)
                )

        return people
