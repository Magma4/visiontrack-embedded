"""Fetch the official pinned YuNet weights and verify their SHA-256."""
import hashlib
from urllib.request import urlopen
from config import MODEL

URL = ('https://huggingface.co/opencv/opencv_zoo/resolve/'
       'd4938dfc9d4ec5d098bfa33e98b3f3345a236586/'
       'models/face_detection_yunet/face_detection_yunet_2023mar.onnx')
SHA256 = '8f2383e4dd3cfbb4553ea8718107fc0423210dc964f9f4280604804ed2552fa4'


def main():
    if MODEL.exists() and hashlib.sha256(MODEL.read_bytes()).hexdigest() == SHA256:
        print(f'Model already verified: {MODEL}')
        return
    with urlopen(URL, timeout=30) as response:
        data = response.read(1_000_000)
    if hashlib.sha256(data).hexdigest() != SHA256:
        raise RuntimeError('Model checksum mismatch; no file written.')
    MODEL.parent.mkdir(parents=True, exist_ok=True)
    temp = MODEL.with_suffix('.tmp')
    temp.write_bytes(data)
    temp.replace(MODEL)
    print(f'Verified model: {MODEL}')


if __name__ == '__main__':
    main()
