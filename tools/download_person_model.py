"""Provision the existing YOLO11n model without changing application behavior.

Review docs/third-party.md before downloading. This does not grant a license.
"""
import hashlib
from pathlib import Path
from urllib.request import urlopen

MODEL = Path(__file__).resolve().parents[1] / 'computer_vision/models/yolo11n.pt'
URL = 'https://github.com/ultralytics/assets/releases/download/v8.3.0/yolo11n.pt'
SHA256 = '0ebbc80d4a7680d14987a577cd21342b65ecfd94632bd9a8da63ae6417644ee1'


def main():
    if MODEL.is_file() and hashlib.sha256(MODEL.read_bytes()).hexdigest() == SHA256:
        print('YOLO11n model verified.')
        return
    with urlopen(URL, timeout=60) as response:
        data = response.read(10_000_001)
    if hashlib.sha256(data).hexdigest() != SHA256:
        raise RuntimeError('Model checksum mismatch; existing weights left unchanged.')
    MODEL.parent.mkdir(parents=True, exist_ok=True)
    temp = MODEL.with_suffix('.tmp')
    temp.write_bytes(data)
    temp.replace(MODEL)
    print('YOLO11n model downloaded and verified.')


if __name__ == '__main__':
    main()
