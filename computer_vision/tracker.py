"""Single-target tracking-by-detection, inspired by SORT, not a SORT port."""
from dataclasses import dataclass
import math
import numpy as np
from config import CONFIRM_FRAMES, MAX_LOST_SECONDS
from detector import Face


@dataclass(frozen=True)
class Track:
    state: str
    face: Face | None = None
    center: tuple[float, float] | None = None


def iou(a, b):
    w = max(0., min(a.x+a.w, b.x+b.w)-max(a.x, b.x))
    h = max(0., min(a.y+a.h, b.y+b.h)-max(a.y, b.y))
    intersection = w*h
    return intersection / max(1e-9, a.area+b.area-intersection)


class MotionFilter:
    """Constant-velocity Kalman filter, coordinates in processing-frame pixels."""
    def __init__(self, center):
        self.x = np.array([*center, 0., 0.], dtype=float)
        self.p = np.diag([25., 25., 2500., 2500.])
        self.h = np.eye(2, 4)
        self.r = np.eye(2)*16.  # measurement noise, px^2

    def predict(self, dt):
        dt = max(0.001, min(dt, 0.5))
        f = np.eye(4)
        f[0, 2] = f[1, 3] = dt
        g = np.array([[dt*dt/2, 0], [0, dt*dt/2], [dt, 0], [0, dt]])
        q = 90000.*(g @ g.T)
        self.x = f @ self.x
        self.p = f @ self.p @ f.T + q
        return tuple(self.x[:2])

    def correct(self, center):
        innovation = np.asarray(center)-self.h @ self.x
        s = self.h @ self.p @ self.h.T + self.r
        k = np.linalg.solve(s, self.h @ self.p).T
        self.x += k @ innovation
        a = np.eye(4)-k @ self.h
        self.p = a @ self.p @ a.T + k @ self.r @ k.T
        return tuple(self.x[:2])


class SingleTargetTracker:
    """Acquire only a single visible face; reacquire visually after expiry; controller still requires explicit rearm."""
    def __init__(self):
        self.reset()

    def reset(self):
        self.face = self.filter = self.last_time = self.last_seen = None
        self.hits = 0
        self.expired = False

    def update(self, faces, now):
        if self.expired:
            if len(faces) == 1:
                self.reset()
            else:
                return Track('LOST')
        if self.face is None:
            if len(faces) != 1:
                return Track('WAITING' if not faces else 'AMBIGUOUS')
            self.face = faces[0]
            self.filter = MotionFilter(self.face.center)
            self.last_seen = self.last_time = now
            self.hits = 1
            return Track('ACQUIRING', self.face, self.face.center)
        if now-self.last_seen > MAX_LOST_SECONDS:
            self.expired = True
            return Track('LOST')
        cx, cy = self.filter.predict(now-self.last_time)
        self.last_time = now
        previous = self.face
        predicted = Face(cx-previous.w/2, cy-previous.h/2, previous.w, previous.h, previous.score)
        gate = max(35., 0.85*math.hypot(previous.w, previous.h))
        candidates = []
        for face in faces:
            dist = math.dist((cx, cy), face.center)
            ratio = face.area / previous.area
            if dist <= gate and 0.4 <= ratio <= 2.5:
                cost = 0.65*dist/gate + 0.35*(1-iou(predicted, face))
                candidates.append((cost, face))
        candidates.sort(key=lambda pair: pair[0])
        ambiguous = (len(candidates) > 1 and candidates[1][0]-candidates[0][0] < 0.15)
        if not candidates or ambiguous:
            self.hits = 0
            return Track('AMBIGUOUS' if ambiguous else 'OCCLUDED')
        self.face = candidates[0][1]
        self.last_seen = now
        self.hits += 1
        center = self.filter.correct(self.face.center)
        state = 'TRACKING' if self.hits >= CONFIRM_FRAMES else 'ACQUIRING'
        return Track(state, self.face, center)
