"""Starting values; tune on the real camera and mechanism."""
from pathlib import Path

MODEL = Path(__file__).resolve().parent / 'models' / 'face_detection_yunet_2023mar.onnx'
CONFIDENCE = 0.80
NMS = 0.30
MIN_FACE = 24  # pixels at processing resolution
WIDTH = 640
HEIGHT = 480
CAMERA_FPS = 30
CONFIRM_FRAMES = 3
MAX_LOST_SECONDS = 0.5
DEADBAND = 0.05  # fraction of half frame width/height
SEND_HZ = 20
BAUD = 115200
MAX_PROCESS_SECONDS = 0.20
