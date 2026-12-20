# Detection models

The host initialises both detectors at startup, including in camera-only preview. Run these commands from the repository root to verify existing files or fetch missing weights.

```sh
python computer_vision/download_model.py
python tools/download_person_model.py
```

| File | Purpose | Source |
| --- | --- | --- |
| `face_detection_yunet_2023mar.onnx` | Face detection and landmarks | Included from [OpenCV Zoo](https://huggingface.co/opencv/opencv_zoo/resolve/d4938dfc9d4ec5d098bfa33e98b3f3345a236586/models/face_detection_yunet/face_detection_yunet_2023mar.onnx) with its [MIT notice](LICENSE-YuNet.txt) |
| `yolo11n.pt` | Associated person detection during brief face loss | Downloaded from [Ultralytics assets v8.3.0](https://github.com/ultralytics/assets/releases/download/v8.3.0/yolo11n.pt) and ignored by Git |

The [YuNet](../download_model.py) and [YOLO11n](../../tools/download_person_model.py) helpers each check a pinned SHA-256 digest before replacing a file. A mismatch stops the download. Review [third-party terms](../../docs/third-party.md) before redistributing weights or packaged applications.
