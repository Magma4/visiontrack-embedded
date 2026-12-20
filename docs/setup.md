# Running VisionTrack

Start with the [camera preview](../README.md#installation-and-usage). It uses the same detection pipeline as a powered run and leaves the serial port closed. Both [model files](../computer_vision/models/README.md) are required. A desktop OpenCV build and camera permission are needed for the window.

The examples use a virtual environment in the repository root. On Windows, activate it with `.venv\Scripts\Activate.ps1` in PowerShell. An existing environment under `computer_vision/.venv` also works. The person detector selects Apple MPS, CUDA or CPU in that order. YuNet runs on the CPU.

## Before powering the mount

1. Check the [board wiring and firmware build](wiring.md), including J3/J4 and the PB12 stop input. Verify the encoder directions, cable clearance and the stopping distance on the actual mechanism.
2. Identify the serial device with `python -m serial.tools.list_ports`. Use the port for the board's USART2 connection. On macOS or Linux, set `VISIONTRACK_PORT` to the path printed by that command. In PowerShell, supply the actual COM port directly to `--port`.
3. Choose the mode below. The host waits for the [capability handshake](protocol.md), fresh stopped telemetry, a clear stop input and stable encoders. A new connection starts disarmed.

## Relative encoder counts

Count mode captures the current stopped encoder readings when **A** is pressed with a confirmed target. The firmware must acknowledge the reference and arming request before a pulse can start. This sets a relative reference without seeking a mechanical home.

**Continuous mode requires unrestricted travel on both axes, including the cables.** The following example disables both software position boundaries and the host's session and correction budgets. The clearance flag records the operator's confirmation. It cannot detect physical obstructions.

```sh
export VISIONTRACK_PORT='/dev/ttyUSB0'  # Replace with the detected port.
python computer_vision/main.py --port "$VISIONTRACK_PORT" --camera 0 \
  --counts --clearance-confirmed \
  --pan-span 0 --tilt-span 0 --pan-margin 0 --tilt-margin 0
```

For restricted travel, supply verified half-ranges in counts using `--pan-span` and `--tilt-span`, and reserve measured stopping margins with `--pan-margin` and `--tilt-margin`. A zero span on one axis requires zero margin on that axis. Count mode requests fine pulses. Bounded sessions default to 180 seconds or 60 corrections, whichever comes first.

Check the count parameters without opening a camera or port by replacing `--port "$VISIONTRACK_PORT" --camera 0` with `--check-settings`. Validation checks numeric constraints and declarations only.

## Degree-based limits

Copy the [settings template](../config/hardware.example.json) to `config/hardware.local.json` if the local file does not already exist. For each axis, enter measured output-shaft counts per revolution, half-range in degrees, stopping margin in counts and encoder sign. Confirm clearance only after checking the mechanism. The template deliberately leaves measurements unset.

```sh
python computer_vision/main.py --check-settings
python computer_vision/main.py --port "$VISIONTRACK_PORT" --camera 0
```

The host converts each half-range to counts using `floor(cpr × half_range / 360)`. The schema accepts at most 180° pan and 45° tilt on either side of centre. These are configuration limits. Absolute angular motion was never calibrated on the prototype. With the mechanism stopped at the intended centre, press **C**, wait for acknowledgement, then press **A** with a valid target.

## Controls and recovery

| Key | Effect |
| --- | --- |
| A | Authorise tracking from READY. In count mode, capture the initial reference as well. |
| C | Capture the stopped centre in degree mode. |
| Space | Stop and disarm. |
| E | Request a fault reset once the cause is clear and telemetry confirms stopped output. |
| X / Y | Reverse the image-to-motor mapping for pan / tilt while READY and disarmed. |
| F11 | Toggle fullscreen. |
| Q / Esc | Request a stop, close the serial port, release the camera and exit. |

The image mapping determines which direction moves the target towards the crosshair. Encoder signs describe the expected change in counts for F and U. See `python computer_vision/main.py --help` for the separate direction and sign options.

If the target becomes invalid, the host requests a stop. A paused session can resume within three seconds after three valid frames and stable stopped telemetry. In count mode, losing the target during an unconfirmed pulse ends authorisation. A timed-out pause also ends the session. After disarming a used count reference, inspect clearance and restart the application before another session.

**A does not reset a fault.** Inspect the [fault code](protocol.md#timing-and-fault-handling) first. A reset clears the reference. On a broken serial link, stop delivery cannot be guaranteed, so the firmware independently limits each pulse and supervises the host heartbeat.
