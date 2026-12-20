# Third-party software and models

VisionTrack has no project-wide licence. The notices below cover third-party components. The project report, photographs and other original materials have no separate reuse grant in this repository.

## Vision stack

| Component | Terms and distribution |
| --- | --- |
| [OpenCV](https://github.com/opencv/opencv/blob/4.x/LICENSE) | The required OpenCV 4.9+ versions use Apache-2.0. Preserve the applicable licence, notices and modification information when redistributing covered code. |
| [opencv-python](https://github.com/opencv/opencv-python#licensing) | The packaging scripts use MIT terms. Wheels include additional components such as FFmpeg and, on some platforms, Qt. Check the [wheel notices](https://github.com/opencv/opencv-python/blob/4.x/LICENSE-3RD-PARTY.txt) before bundling binaries. |
| [YuNet](https://github.com/opencv/opencv_zoo/blob/main/models/face_detection_yunet/LICENSE) | The repository includes the ONNX weights and their [MIT copyright and permission notice](../computer_vision/models/LICENSE-YuNet.txt). Keep the notice with redistributed copies. |
| [Ultralytics and YOLO11n](https://www.ultralytics.com/license) | The application imports Ultralytics and loads pretrained YOLO11n weights. Ultralytics offers AGPL-3.0 and Enterprise terms. A separate weights download does not remove obligations for the integration. |

The host installs NumPy, pySerial, PyTorch and their dependencies from packages. Consult each installed distribution’s notices when packaging a release. The proprietary mikroC toolchain and TFT library are external build requirements. Compiler licences and binaries are not included.

## Licensing options

For an open release using the existing Ultralytics integration, review the [AGPL-3.0 terms](https://github.com/ultralytics/ultralytics/blob/main/LICENSE), including corresponding source, notices and the network-use provisions for modified software. Ultralytics describes this route as requiring an AGPL-compatible open release of the integrated project.

If a permissive or proprietary distribution is preferred, review Enterprise terms or replace the dependency and weights with suitably licensed alternatives. MIT or Apache-2.0 may suit independently authored components once the applicable rights are clear. Decide separately which terms cover firmware, the host and the report. No project licence has been selected.
