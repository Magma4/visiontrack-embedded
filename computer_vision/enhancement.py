
"""VisionTrack V2 - Adaptive image enhancement."""

import cv2
import numpy as np


class AdaptiveEnhancement:

    def __init__(self):

        self.gamma = 1.0
        self.brightness = 0.0
        self.frame_count = 0
        self.lut = np.arange(256, dtype=np.uint8)

    def process(self, frame):

        self.frame_count += 1

        # Measure brightness every fifth frame
        if self.frame_count % 5 == 1:

            small = cv2.resize(frame, (160, 90))

            gray = cv2.cvtColor(
                small, cv2.COLOR_BGR2GRAY
            )

            self.brightness = float(np.mean(gray))

            # Adjust gamma based on lighting
            if self.brightness < 60:
                target_gamma = 0.60

            elif self.brightness < 90:
                target_gamma = 0.75

            elif self.brightness < 115:
                target_gamma = 0.90

            else:
                target_gamma = 1.0

            # Smooth changes to avoid flickering
            self.gamma = (
                0.85 * self.gamma
                + 0.15 * target_gamma
            )

            self.lut = np.array([
                ((i / 255.0) ** self.gamma) * 255
                for i in range(256)
            ], dtype=np.uint8)

        if abs(self.gamma - 1.0) < 0.02:
            return frame

        return cv2.LUT(frame, self.lut)
