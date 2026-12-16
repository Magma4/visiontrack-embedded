# Model resources

The application requires both models, including in camera preview mode.

| File | Role | Provisioning |
|---|---|---|
| `face_detection_yunet_2023mar.onnx` | OpenCV YuNet face detection | Included; verify/download using `python computer_vision/download_model.py` from the repository root |
| `yolo11n.pt` | Ultralytics person fallback | Local copy retained; provision using `python tools/download_person_model.py` from the repository root |

Both helpers verify expected SHA-256 hashes. The YuNet MIT notice is in `LICENSE-YuNet.txt`. YOLO weights are excluded from publication pending a licensing decision; this is not a size-based exclusion. See [third-party notices](../../docs/third-party.md) for sources, checksums, sizes and licensing choices. Only use trusted model files.
