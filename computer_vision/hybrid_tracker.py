
"""Confirmed face, associated person and short visual preview fallback."""

import math
import cv2

from detector import Face
from tracker import SingleTargetTracker, Track
from person_detector import PersonDetector


class HybridTracker:

    def __init__(self):

        self.detector_tracker = SingleTargetTracker()
        self.person_detector = PersonDetector()

        self.reset()

    def reset(self):

        self.detector_tracker.reset()

        self.visual_tracker = None
        self.last_confirmed = None
        self.last_face = None
        self.last_person = None

        self.frame_number = 0
        self.last_refresh = 0

    def initialize_visual(self, frame, face):

        h, w = frame.shape[:2]

        x1 = max(0, int(face.x))
        y1 = max(0, int(face.y))

        x2 = min(w, int(face.x + face.w))
        y2 = min(h, int(face.y + face.h))

        if min(x2 - x1, y2 - y1) < 20:
            self.visual_tracker = None
            return

        factory = getattr(cv2, 'TrackerCSRT_create', None)
        if factory is None:
            # Base OpenCV supports face/person tracking; contrib CSRT is optional preview.
            self.visual_tracker = None
            return
        self.visual_tracker = factory()

        self.visual_tracker.init(
            frame,
            (x1, y1, x2 - x1, y2 - y1)
        )

    def update(self, frame, faces, now):

        self.frame_number += 1

        track = self.detector_tracker.update(
            faces, now
        )

        # Priority 1: Confirmed face tracking

        if track.state == "TRACKING":

            self.last_confirmed = now
            self.last_face = track.face

            if (
                self.visual_tracker is None
                or now - self.last_refresh > 0.5
            ):
                self.initialize_visual(
                    frame, track.face
                )

                self.last_refresh = now

            # Associate face with detected person
            if self.frame_number % 10 == 0:

                people = self.person_detector.detect(
                    frame
                )

                matches = [
                    p for p in people
                    if p.contains(track.face.center)
                ]

                self.last_person = (
                    matches[0]
                    if len(matches) == 1
                    else None
                )

            return track

        # Ambiguity must never fall through into another tracker that permits motion.
        if track.state == "AMBIGUOUS" or len(faces) > 1:
            return Track("AMBIGUOUS")

        # Require an initially confirmed face

        if self.last_confirmed is None:
            return track

        elapsed = now - self.last_confirmed

        # Stop fallback after prolonged face loss

        if elapsed > 3.0:

            self.visual_tracker = None
            self.last_person = None

            return track

        # Priority 2: Person detection fallback

        people = self.person_detector.detect(frame)

        candidates = []

        if self.last_person is not None:

            previous = self.last_person

            for person in people:

                distance = math.dist(
                    previous.center,
                    person.center
                )

                gate = max(
                    40,
                    0.5 * math.hypot(
                        previous.w,
                        previous.h
                    )
                )

                ratio = (
                    person.area / previous.area
                )

                if (
                    distance <= gate
                    and 0.5 <= ratio <= 2.0
                ):
                    candidates.append(person)

        elif self.last_face is not None:

            candidates = [
                person for person in people
                if person.contains(
                    self.last_face.center
                )
            ]

        if len(people) > 1:
            return Track("AMBIGUOUS")

        if len(candidates) == 1:

            person = candidates[0]
            self.last_person = person

            return Track(
                "PERSON TRACKING",
                person,
                person.upper_center
            )

        # Never select an ambiguous person

        if len(people) > 1:
            return Track("AMBIGUOUS")

        # Priority 3: Short CSRT fallback

        if (
            self.visual_tracker is not None
            and elapsed <= 0.75
        ):

            success, box = (
                self.visual_tracker.update(frame)
            )

            if success:

                x, y, w, h = map(float, box)

                height, width = frame.shape[:2]

                if (
                    all(map(math.isfinite, box))
                    and min(w, h) >= 20
                    and x >= 0
                    and y >= 0
                    and x + w <= width
                    and y + h <= height
                ):

                    face = Face(
                        x, y, w, h, 0.0
                    )

                    return Track(
                        "VISUAL TRACKING",
                        face,
                        face.center
                    )

            self.visual_tracker = None

        return track
