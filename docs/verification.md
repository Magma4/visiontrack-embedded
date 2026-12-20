# Testing and verification

The [CI workflow](../.github/workflows/ci.yml) runs on pushes, pull requests and manual dispatches. It uses Ubuntu 24.04, Python 3.13, CPU-only PyTorch and Clang. The tests use synthetic frames and simulated registers, so CI needs no camera, display, serial port, weights download, project secrets or mikroC installation.

## Run locally

Install [the host dependencies](../requirements.txt) in an active virtual environment and put Clang on the executable search path. Run these commands from the repository root on macOS or Linux.

```sh
python -m pip check
python -m compileall -q computer_vision/*.py tests tools
python tools/check_firmware.py
python -m unittest discover -s tests -v
```

## What the tests exercise

| Suite | Scope |
| --- | --- |
| [Host control](../tests/test_control.py) | Encoder wrap, calibration persistence, clearance and projected travel, directional choices, parsing fragmented UART lines, stale or invalid input, fault reset, settling and visual progress |
| [Vision](../tests/test_vision.py) | Single-face confirmation, ambiguous detections, visual reacquisition, stale frames, display geometry and cleanup on exit |
| [Firmware and integration](../tests/test_firmware.py) | Boot interlocks, command framing, 13-field telemetry, pulse completion, stalled or reversed encoders, stop input, UART errors, watchdog and a continuous session through the Python controller |

The [firmware helper](../tools/check_firmware.py) reads [main.c](../firmware/main.c) into a temporary file. It substitutes register variables, removes mikroC interrupt annotations, renames the entry point and disables the TFT section. Clang checks this translation for ARMv7-M with C99 and warnings treated as errors.

The integration tests compile the translated source as a native shared library. Python passes bytes to the receive handler, advances the timer interrupt and reads the transmit queue. The simulated plant supplies encoder changes. This catches protocol and control regressions without communicating with an actual board.

## Local checks on 18 December 2026

All 31 tests passed on macOS with Python 3.13.5, including a run using only the tracked project files and the installed dependencies. Python syntax, module imports, dependency consistency and the Clang ARM syntax check also passed. In a separate CPU smoke test, YuNet and YOLO11n both loaded and processed a blank frame. That test checks model compatibility only.

The local environment used OpenCV Python 4.14.0.94, NumPy 2.5.5, pySerial 3.5, Ultralytics 8.4.239, PyTorch 2.15.0 and torchvision 0.29.2. These versions describe the test environment. The supported dependency ranges are in the requirements file.

## What still needs hardware

Host integers and simulated registers cannot reproduce all MCU behaviour. A target build must still verify the mikroC interrupt declarations, TFT library and clock tree. Hardware checks must cover physical routing, PWM timing, stop latency, motor current and coasting distance. The [bench report](reports/R3_Raymond.pdf) records earlier experiments. The automated suite does not measure tracking accuracy.
