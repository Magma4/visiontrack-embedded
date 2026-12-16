# VisionTrack

**An embedded vision-guided pan-tilt tracking system by Raymond Frimpong Amoateng.**

VisionTrack connects computer vision on a host computer with real-time motor control on an STM32F107VC. A camera supplies images to a Python/OpenCV application, which detects a face, estimates its position in the frame, and requests bounded pan or tilt corrections. Register-level firmware drives an L298N motor controller, measures quadrature encoder feedback, and supervises each movement independently of the host's frame rate.

The project explores the practical integration of perception, feedback control, peripheral remapping, serial protocols, and fault handling. It was developed with the EasyMx PRO v7 board and mikroC PRO for ARM.

[Read the final project report (PDF, 27 pages)](docs/reports/R3_Raymond.pdf) · [Wiring](docs/wiring.md) · [Protocol](docs/protocol.md) · [Verification](docs/verification.md) · [Publication inventory](docs/repository.md)

![Assembled VisionTrack system with STM32 board, motor driver and pan-tilt camera](docs/images/hardware-assembly.jpg)

*Hardware photograph supplied in the final report, Appendix B. The report is retained unchanged; its historical source filenames and line numbers may differ from this repository.*

## Architecture

```mermaid
flowchart LR
    Camera[Camera] --> Vision[Host: OpenCV YuNet face detection]
    Vision --> Tracker[Host: target association and YOLO11n person fallback]
    Tracker --> Control[Host: filtered image error and tracking state machine]
    Control <-->|115200 baud UART commands / telemetry| STM32[STM32F107VC: timers, encoders and supervision]
    STM32 --> Driver[L298N motor driver]
    Driver --> Mount[Pan and tilt motors]
    Mount -->|camera orientation| Camera
    Encoders[Quadrature encoders] --> STM32
    Stop[PB12 stop input] --> STM32
    STM32 --> TFT[Onboard ILI9341 status display]
    Control --> HUD[Host camera view and telemetry]
```

Image processing runs on the host. The STM32 handles PWM, direction outputs, encoder accumulation, bounded pulse termination, communication supervision, ADC sampling, and local display updates.

## Features

- Face detection and single-target tracking, with associated YOLO11n person fallback. Optional CSRT imagery does not authorize motor motion.
- Press **A** to start automatic tracking; the system starts disarmed.
- Independent pan and tilt tuning, 40% pan PWM and 30% tilt PWM, visual error filtering, and encoder settling checks.
- Continuous tracking with zero position spans, or optional configured travel limits. Zero spans do not represent calibrated angular bounds.
- A resizable 1280 × 720 default display that adapts to the screen, F11 fullscreen, preserved camera aspect ratio, and a compact two-column HUD.
- Emergency-stop input, host heartbeat watchdog, encoder fault monitoring, UART fault handling, and target-loss stopping.
- Onboard ILI9341 display support for state, encoder counts, PWM, fault status, and stop-input status.

## Hardware and software

The documented assembly uses an EasyMx PRO v7 board with STM32F107VC, two JGA25-371 12 V geared motors with quadrature encoders, an L298N dual H-bridge, a regulated motor supply, a pan-tilt camera mount, a USB camera, and the board's USB-UART connection. The onboard ADC reads PC0. Use a common signal ground and the correct supply and logic levels for the actual modules.

The host needs Python, the packages in [requirements.txt](requirements.txt), and camera access. The current environment was checked with Python 3.13. CPU inference is supported; the person detector selects Apple MPS or CUDA when available. A display-capable OpenCV installation is required for the GUI. The firmware requires a separately installed, licensed mikroC PRO for ARM compiler and its TFT library. Clang is needed only for the software firmware harness.

| Function | Pins / peripheral |
|---|---|
| Pan encoder A/B | PA15 / PB3, TIM2 partial remap 1 |
| Tilt encoder A/B | PC6 / PC7, TIM3 full remap |
| Pan PWM | PD12, TIM4_CH1, 40% |
| Tilt PWM | PD13, TIM4_CH2, 30% |
| Motor direction | PD0–PD3 |
| UART TX/RX | PD5 / PD6, USART2 remapped, 115200 baud, 8N1 |
| Emergency stop | PB12, active high, EXTI12 |
| ADC | PC0, ADC1 channel 10 |
| Control interrupt | TIM5, nominal 10 ms |
| TFT | GPIOE, ILI9341 8-bit interface |
| Heartbeat | PD7 |
| Clock assumption | 8 MHz peripheral/timer clocks |

Set board jumpers **J3 and J4 to I/O** for the pan encoder connections. The firmware disables JTAG while preserving SWD. See [wiring details and TFT allocation](docs/wiring.md).

## Build the firmware

The production source is [firmware/main.c](firmware/main.c). It is retained byte-for-byte from the working project. No `.mcarm` project, compiler version record, or generated binary was supplied.

1. Create a project in mikroC PRO for ARM targeting **STM32F107VC** and add `firmware/main.c` as its source.
2. Configure the board clock so the peripheral/timer clocks match the source's **8 MHz** assumption. The timer divisors and UART baud divisor depend on this configuration; a project CPU-frequency label alone is not verification of the clock tree.
3. Enable the mikroC TFT library supporting `TFT_Init_ILI9341_8bit`, the drawing/text functions, and the default font used by the source. Keep `ENABLE_TFT` set to `1` for the production build.
4. Build in mikroC and resolve project/library configuration against the installed compiler and board documentation. Keep the resulting project configuration with the firmware when it becomes available.

The repository's Clang harness does not validate mikroC project settings, TFT library linking, or electrical behavior. No board was flashed during repository preparation.

## Set up the host

Run commands from the repository root:

```sh
python3 -m venv computer_vision/.venv
source computer_vision/.venv/bin/activate
python -m pip install --upgrade pip
python -m pip install -r requirements.txt
```

On Windows, activate with `computer_vision\.venv\Scripts\Activate.ps1` in PowerShell. Use the same Python interpreter for installation and launch.

### Models

YuNet weights are included with their upstream MIT notice. YOLO11n weights are required for the person detector and are downloaded separately. Review [third-party licensing](docs/third-party.md) before downloading or redistributing the models.

```sh
python computer_vision/download_model.py
python tools/download_person_model.py
```

Both scripts verify SHA-256 checksums. Model paths resolve relative to the source files, so launch does not depend on changing into `computer_vision/`. No Git LFS is needed for these model sizes. The original local YOLO weights are preserved but excluded from the publication index pending the author's licensing choice.

### Preview

```sh
python computer_vision/main.py --preview --camera 0
```

Preview opens no serial port and sends no motor commands. Both detectors still need their model resources. Change the camera index if needed.

### Continuous tracking: press A to start

Find the serial device:

```sh
python -m serial.tools.list_ports
```

Set `VISIONTRACK_PORT` to that device, such as `/dev/cu.usbserial-DEVICE` on macOS, `/dev/ttyUSB0` on Linux, or `COM3` on Windows. The following shell example uses macOS/Linux syntax:

```sh
export VISIONTRACK_PORT='/dev/cu.usbserial-DEVICE'
python computer_vision/main.py \
  --port "$VISIONTRACK_PORT" --camera 0 \
  --counts --clearance-confirmed \
  --pan-span 0 --tilt-span 0 --pan-margin 0 --tilt-margin 0
```

Wait for the serial connection and a confirmed target, then press **A** in the camera window. In count mode A captures a stopped encoder reference, uploads the configuration, and requests arming. No home sensors or manually entered encoder counts are required. Motor motion begins only after firmware acknowledgement and the remaining validity checks.

With both spans zero, the configured session-time and correction-count cutoffs are disabled; individual motor pulses, the watchdog, emergency stop, and encoder checks remain active. This mode assumes a mechanism and cabling that permit the intended movement. The `--clearance-confirmed` flag is an operator declaration, not a measurement of mechanical clearance.

### Optional degree-based settings

Copy `config/hardware.example.json` to `config/hardware.local.json` and supply measured output-shaft counts per revolution, stopping margins, encoder signs, and verified clearance. The example deliberately contains null values and cannot authorize motion as supplied.

```sh
cp config/hardware.example.json config/hardware.local.json
# Edit the local JSON with measured hardware values before continuing.
python computer_vision/main.py --check-settings
python computer_vision/main.py --port "$VISIONTRACK_PORT" --camera 0
```

In degree mode, establish the intended physical centre while stopped, press **C** to capture it, then **A** to start. Encoder references are relative; this firmware does not perform physical homing. See `python computer_vision/main.py --help` for existing count-envelope and direction options.

## Keyboard controls

| Key | Action |
|---|---|
| A | Start / authorize automatic tracking |
| C | Capture the stopped centre in degree-based mode |
| Space | Stop and disarm |
| E | Explicitly reset a latched fault after its cause is cleared |
| X / Y | Reverse pan / tilt image-to-motor direction while READY and stopped |
| F11 | Toggle fullscreen |
| Q / Esc | Stop, release camera and serial resources, and quit |

## UART protocol

The host verifies this exact capability response:

```text
OK: VISIONTRACK 1.0 CAPS=CENTER,LIMITS,PULSE,WATCHDOG,TOKEN
```

Telemetry contains **13 comma-separated fields including `TEL`**:

```text
TEL,ticks,token,pan,tilt,panPWM,tiltPWM,adc,estop,active,fault,armed,completed
```

The STM32 emits telemetry every 20 control ticks (nominally 200 ms). Host commands are newline terminated. `V` queries capabilities, `S` stops, `R` explicitly resets, `L` supplies a reference/configuration token, `A` arms, `H` refreshes the watchdog, and `M` requests a sequenced bounded pulse. See [protocol details](docs/protocol.md) for field meanings and fault codes.

## Safety and limitations

PB12/EXTI12 immediately clears the motor outputs and latches a stop fault. The control interrupt also checks the input. The heartbeat watchdog stops armed output after nominally 550 ms without valid host traffic. Firmware monitors encoder movement, direction and implausible jumps; commands and receive-buffer failures also stop the motors. Nonzero spans enforce software travel boundaries.

The host rejects stale telemetry and invalid targets. Target loss stops output; a short, qualified reacquisition path may resume the authorized session, while an unconfirmed interrupted pulse or an expired reacquisition window ends motion authorization. Count mode treats its reference as single-use after disarming; follow the HUD and restart after inspecting the mechanism. Visual non-progress can hold an axis or stop the session. Pressing A does not clear a latched fault.

The stop input is firmware-managed, not a certified independent power-disconnection circuit. Absolute angular position has not been commissioned. Zero-span mode provides no angular travel boundary, and no physical home/limit-switch implementation is active.

## Results and verification

The [final report](docs/reports/R3_Raymond.pdf), sections 4.1–4.3, records UART communication, signed encoder counts on both axes, and powered corrections that reduced image error. In one reported pan trace, absolute normalized error fell from 0.632 to 0.049. This is an observation from the supplied report, not a repeatability or average-accuracy benchmark. Endurance, motor current, calibrated angular accuracy, and final physical TFT output are not established by that evidence.

Repository verification passed **31 automated tests**, including a Python-to-C continuous-tracking session with simulated registers. Python syntax/import checks, model loading, dependency consistency, and ARM-target C syntax checks are recorded in [verification notes](docs/verification.md). These checks do not establish hardware performance or a successful mikroC build.

```sh
python -m compileall -q computer_vision/*.py tests tools
python tools/check_firmware.py
python -m unittest discover -s tests -v
python -m pip check
```

## Repository layout

```text
firmware/main.c                 Production register-level firmware
computer_vision/                Host application, tracking, HUD and model resources
config/hardware.example.json   Optional measured-hardware settings template
tests/                         Host, vision and C-harness regression tests
tools/                         Firmware verification and model provisioning
docs/wiring.md                 Hardware connections
docs/protocol.md               Serial contract
docs/reports/R3_Raymond.pdf     Original final project report
docs/images/                   Hardware photographs extracted from the report
requirements.txt               Host dependencies
```

## Licensing and author

**Raymond Frimpong Amoateng** — system design, firmware, host integration, wiring and bench evaluation. The report includes an AI-assistance declaration.

No project-wide open-source license has been selected. The included YuNet notice applies only to that third-party resource. Ultralytics software and YOLO11n weights have separate licensing requirements; see [third-party notices and licensing choices](docs/third-party.md). Downloading weights separately does not remove obligations associated with using or distributing the integrated application.
