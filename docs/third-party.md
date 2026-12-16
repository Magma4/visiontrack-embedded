# Third-party resources and licensing choices

No license has been assigned to VisionTrack's original source or report. Third-party notices do not license the project as a whole.

## Model resources

| Resource | Local size | Publication treatment |
|---|---:|---|
| `face_detection_yunet_2023mar.onnx` | 232,589 bytes | Included with the upstream MIT notice |
| `yolo11n.pt` | 5,613,764 bytes | Existing local copy preserved; excluded from staging pending licensing choice; reproducible download helper provided |

YuNet is retrieved by the existing `computer_vision/download_model.py` from OpenCV Zoo at pinned revision `d4938dfc9d4ec5d098bfa33e98b3f3345a236586`. Its expected SHA-256 is `8f2383e4dd3cfbb4553ea8718107fc0423210dc964f9f4280604804ed2552fa4`. The [upstream YuNet license](https://github.com/opencv/opencv_zoo/blob/main/models/face_detection_yunet/LICENSE) is MIT; its notice is included in `computer_vision/models/LICENSE-YuNet.txt`.

`tools/download_person_model.py` uses the [official YOLO11n release asset](https://github.com/ultralytics/assets/releases/download/v8.3.0/yolo11n.pt) and checks SHA-256 `0ebbc80d4a7680d14987a577cd21342b65ecfd94632bd9a8da63ae6417644ee1`, matching the supplied working model. The remote asset was not downloaded during this cleanup; the existing local hash and model loading were verified. The downloader fails without replacing a model if the remote bytes do not match.

Ultralytics describes its software/models as available under AGPL-3.0 or an Enterprise license. Its [licensing page](https://www.ultralytics.com/license) describes AGPL use for projects released under those terms and an Enterprise option for use outside them. See also the [upstream AGPL text](https://github.com/ultralytics/ultralytics/blob/main/LICENSE) and [YOLO11 documentation](https://docs.ultralytics.com/models/yolo11/). Keeping weights out of Git does not resolve licensing obligations for an application that integrates Ultralytics.

## Dependencies

The working environment's package metadata identifies OpenCV-Python as Apache 2.0, pySerial as BSD, Ultralytics as AGPL-3.0, and NumPy/PyTorch as carrying multiple component licenses including BSD/MIT/Apache terms. Dependencies are installed from `requirements.txt`; their libraries and environment are not vendored into the repository. Refer to the installed distributions' license/notice files and upstream source for full component terms.

The mikroC compiler and TFT library are proprietary external build dependencies. No installer, dongle license data or compiler library binary is included. The report contains a photograph of the USB dongle, not a license key or compiler distribution.

## Choices for the author before publication

- **AGPL-3.0:** consider licensing the integrated application consistently with the Ultralytics open-source terms and retaining all required notices/source availability.
- **Enterprise permission:** obtain appropriate Ultralytics rights if you want a different distribution model. MIT, BSD-3-Clause or Apache-2.0 are possible licenses for your own code, but applying one alone does not override third-party rights.
- **No project license yet:** keep publication on hold while deciding; public visibility by itself is not an open-source license grant.

No option has been selected automatically. These are publication decisions, not changes to the tracking implementation.
