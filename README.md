# VisionTrack

[![VisionTrack CI](https://github.com/Magma4/visiontrack-embedded/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/Magma4/visiontrack-embedded/actions/workflows/ci.yml)

VisionTrack keeps a moving face near the centre of the frame by adjusting a camera’s pan and tilt. Python and OpenCV choose the next correction. An STM32F107VC uses quadrature encoders and a hardware timer to limit each motor pulse.

![Illustration of a face moving across the frame, the mount correcting its aim and the encoders reporting movement](docs/images/VisionTrack_System_Animation.gif)

*Control loop illustration. The movement and telemetry are simulated.*

[Bench results](#demonstrated-results) · [Camera preview](#installation-and-usage) · [Firmware](firmware/main.c) · [Project report (PDF, 27 pages)](docs/reports/R3_Raymond.pdf)

## The prototype

| Pan-tilt camera and motor driver | EasyMx PRO v7 and encoder wiring |
| --- | --- |
| ![Bench assembly with the yellow camera mount, L298N and STM32 board](docs/images/hardware-assembly.jpg) | ![Development board with the STM32 module, onboard TFT and jumper wiring](docs/images/development-board.jpg) |

The [STL files for the pan-tilt mount](hardware/stl/) include the base, pan mechanism, tilt uprights and camera cradle.

![VisionTrack application with a detected face, centre crosshair, deadband and live UART telemetry](docs/images/tracking-hud.png)

*Application screenshot from the bench test. The green box marks the detected face. The HUD shows the serial link connected, the controller disarmed and both PWM outputs at 0%.*

## Key features

- Confirms a single face across three frames and uses an associated person detection during brief occlusions.
- Corrects one axis at a time. A deadband around the image centre prevents repeated small movements.
- Stops output on loss of a valid target, stale communication, encoder faults or a press of the board’s stop button.
- Shows tracking error and motor feedback in a resizable OpenCV window. The firmware also drives an onboard ILI9341 status display.

## Technologies

| Subsystem | Implementation |
| --- | --- |
| Vision | Python, OpenCV YuNet, NumPy, Ultralytics YOLO11n, PyTorch |
| Communication | pySerial and USART2 at 115200 baud |
| Embedded control | Register-level C, STM32F107VC, mikroC PRO for ARM |
| Motion | L298N dual H-bridge, two 12 V geared DC motors, quadrature encoders |

## System architecture

```mermaid
flowchart TD
    Camera[USB camera] -->|Frames| Host[Python and OpenCV]
    Host -->|UART correction command| MCU[STM32F107VC]
    MCU -->|UART status and counts| Host
    MCU -->|PWM and direction| Driver[L298N]
    Driver --> Mount[Pan and tilt motors]
    Mount -->|Camera orientation| Camera
    Mount -->|Quadrature pulses| MCU
    Stop[PB12 stop button] --> MCU
```

1. **Vision.** YuNet detects faces. A Kalman filter estimates the target centre. The host compares pan and tilt error relative to each axis’s deadband.
2. **UART.** The host requests one numbered correction. The STM32 reports encoder counts, PWM, faults and the last completed command in a [13-field telemetry packet](docs/protocol.md).
3. **Motor control.** TIM4 drives pan at 40% duty or tilt at 30%. Every 10 ms, TIM5 checks the TIM2 and TIM3 encoder counts, the stop input and the host watchdog. The firmware can end a pulse even when the next camera frame is late.
4. **Feedback.** Once the encoders settle, the host checks the new image error before requesting another move. This separates a motor that failed to turn from a motor that turned without improving the aim.

## Demonstrated results

During one powered run, the absolute distance from the image centre decreased on both axes. Each value is normalised by half the corresponding frame dimension.

| Axis | Initial error | Final error |
| --- | ---: | ---: |
| Pan | 0.632 | 0.049 |
| Tilt | 0.300 | 0.196 |

The [project report, sections 4.1–4.3](docs/reports/R3_Raymond.pdf) records separate correction sequences for each axis. These observations come from one run. Repeatability and angular accuracy remain unmeasured.

One integration issue came from sharing GPIOE with the TFT. Moving the pan encoder to TIM2 on PA15/PB3 required both disabling JTAG in firmware and switching the board’s J3/J4 jumpers to I/O. Signed counts then appeared in telemetry.

The board had to be returned immediately upon submission. That requirement came as a surprise, leaving no time to record a demo video. The [photos and screenshot](docs/images/README.md) and the report’s logs document the bench setup.

## Installation and usage

The **camera-only preview** needs Python 3.13, a webcam and a desktop display. Run these commands from the repository root on macOS or Linux.

```sh
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python computer_vision/download_model.py
python tools/download_person_model.py
python computer_vision/main.py --preview --camera 0
```

Preview leaves the serial port closed. The first script verifies the included YuNet model. The second downloads and verifies YOLO11n. Both models are required at startup. See [model sources and licences](docs/third-party.md).

For **powered tracking**, follow the [wiring and firmware guide](docs/wiring.md) and [host setup and controls](docs/setup.md). The system starts disarmed. In count mode, press **A** with a confirmed target to start and **Space** to stop. **F11** toggles fullscreen and **Q** or **Esc** exits.

## Repository structure

| Path | Contents |
| --- | --- |
| [computer_vision/](computer_vision/) | Detection, tracking, calibration, serial link and HUD |
| [firmware/main.c](firmware/main.c) | Peripheral setup, interrupt handlers and motor supervision |
| [hardware/stl/](hardware/stl/) | Mechanical models and part dimensions |
| [config/](config/) | Template for measured hardware settings |
| [tests/](tests/) · [tools/](tools/) | Regression tests, Clang harness and model provisioning |
| [docs/](docs/) | Wiring, protocol, setup, verification and experimental evidence |

## Testing and verification

The [GitHub Actions workflow](.github/workflows/ci.yml) checks Python syntax, verifies the firmware with Clang and runs the test suite. To run the firmware checks and tests locally, install Clang and the Python dependencies above.

```sh
python tools/check_firmware.py
python -m unittest discover -s tests -v
```

The [test suite](docs/verification.md) exercises the Python controller against the C command parser and interrupt logic using simulated registers. It runs without a board, camera or mikroC installation.

## Limitations and future improvements

- **Position reference.** The encoders measure relative motion. Zero-span mode has no software travel boundary. Physical reference sensors and measured output-shaft resolution would enable repeatable homing.
- **Safety.** PB12 triggers a firmware stop. An independent motor-power cutoff would provide a second means of stopping the mount.
- **Validation.** Repeat controlled target movements and record settling time, overshoot, motor current and tracking error. The current evidence does not establish long-duration performance or final TFT operation.
