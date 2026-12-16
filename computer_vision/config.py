"""VisionTrack camera, serial, and independent pan/tilt tuning."""
from dataclasses import dataclass
from pathlib import Path

ROOT = Path(__file__).resolve().parent
MODEL = ROOT / 'models' / 'face_detection_yunet_2023mar.onnx'
CONFIDENCE = 0.80
NMS = 0.30
MIN_FACE = 24
WIDTH, HEIGHT, CAMERA_FPS = 1280, 720, 30
PROCESS_WIDTH, PROCESS_HEIGHT = 640, 360
CONFIRM_FRAMES, MAX_LOST_SECONDS = 3, 0.5
MAX_PROCESS_SECONDS = 0.20
BAUD = 115200
DEADBAND = 0.05
TELEMETRY_TIMEOUT = 0.55
DEFAULT_SETTINGS = ROOT.parent / 'config' / 'hardware.local.json'
VERSION = 'OK: VISIONTRACK 1.0 CAPS=CENTER,LIMITS,PULSE,WATCHDOG,TOKEN'

@dataclass(frozen=True)
class AxisTuning:
    pwm: int
    fine_ms: int
    coarse_ms: int
    fine_counts: int
    coarse_counts: int
    deadband: float
    coarse_error: float

PAN = AxisTuning(40, 60, 100, 30, 60, 0.10, 0.35)
TILT = AxisTuning(30, 40, 60, 15, 30, 0.15, 0.50)
