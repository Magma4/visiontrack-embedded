# UART protocol

The [firmware](../firmware/main.c) and [Python parser](../computer_vision/telemetry.py) use 115200 baud, 8 data bits, no parity, one stop bit. Host commands end with LF; firmware messages use CRLF. The host expects this reply to `V`.

```text
OK: VISIONTRACK 1.0 CAPS=CENTER,LIMITS,PULSE,WATCHDOG,TOKEN
```

## Commands

| Command | Meaning |
|---|---|
| `V` | Read version/capabilities |
| `S` | Stop and disarm |
| `R` | Explicit fault reset; reference must subsequently be configured again |
| `L,token,centerPan,centerTilt,panSpan,tiltSpan,panMargin,tiltMargin,panSign,tiltSign` | Upload stopped encoder reference and configuration |
| `A,token` | Request arming for the accepted reference token |
| `H,token` | Refresh heartbeat while authorized |
| `M,token,sequence,direction` | Request one bounded motor correction |

Directions `F`/`B` select opposite pan directions and `U`/`D` select tilt directions. Lowercase requests the fine pulse. Electrical direction and image-error mapping are separate from the encoder sign. Tokens and sequences guard against stale authorization and repeated commands. Commands do not bypass stop, fault, reference or timing checks.

A zero span with zero margin disables that axis's position envelope. It does not disable pulse bounds or encoder monitoring. The [continuous host mode](setup.md#relative-encoder-counts) requires both zero spans and explicit clearance confirmation.

## Telemetry

The STM32 schedules one packet every 20 control ticks (nominally 200 ms).

```text
TEL,ticks,token,pan,tilt,panPWM,tiltPWM,adc,estop,active,fault,armed,completed
```

| Field | Meaning |
|---|---|
| `TEL` | Message marker; included in the 13-field count |
| `ticks` | MCU control-tick counter |
| `token` | Accepted reference/configuration token; zero when invalid |
| `pan`, `tilt` | Signed accumulated encoder counts |
| `panPWM`, `tiltPWM` | Programmed duty percentages, not measured speed |
| `adc` | Raw 12-bit ADC reading |
| `estop` | Stop input/latch state |
| `active` | Motor pulse active |
| `fault` | Latched fault code |
| `armed` | Host motion authorization active |
| `completed` | Last completed command sequence |

The host checks for exactly 13 fields, validates numeric ranges and requires advancing tick counters. A sample expires after 550 ms. Startup synchronisation aligns reception to a newline, then requests a stop and reads the firmware capabilities. A firmware banner after connection invalidates the session.

## Timing and fault handling

At the assumed 8 MHz timer clock the firmware uses the following thresholds. Each pulse ends at the first applicable time or count threshold.

| Axis | Duty | Fine pulse | Coarse pulse | Host projection, fine / coarse |
| --- | ---: | --- | --- | --- |
| Pan | 40% | 30 ms or 15 counts | 50 ms or 30 counts | 30 / 60 counts |
| Tilt | 30% | 30 ms or 10 counts | 40 ms or 20 counts | 15 / 30 counts |

While waiting for initial movement, firmware allows up to six ticks (60 ms) at the same duty. A pulse ending without progress faults. Firmware requires at least 60 stopped ticks (600 ms) before a new correction.

The host uses larger projected counts to check clearance before requesting a bounded move. Its older `fine_ms` and `coarse_ms` values in [config.py](../computer_vision/config.py) do not set the pulse duration. Only the direction, token and sequence travel with an `M` command. The timer interrupt in [main.c](../firmware/main.c) controls pulse termination.

In continuous mode, the host filters each axis with a rolling median of up to five valid samples. After a pulse, the encoders must stay within two counts of a fixed reading for 0.7 seconds. Settling times out after four seconds. In bounded modes, the readings must stay unchanged and the deadline is two seconds.

The nominal armed heartbeat deadline is 550 ms. The host normally refreshes it at 150 ms intervals. Resetting a fault requires an explicit `R` after clearing the cause; A does not reset it.

| Code | Firmware meaning |
|---|---|
| 0 | No latched fault |
| 1 | Emergency stop |
| 2 | Configured travel boundary |
| 3 | UART hardware, buffer or command error |
| 4 | Host heartbeat timeout |
| 5 | No encoder movement during the allowed pulse |
| 6 | Encoder movement opposite to the configured direction |
| 7 | Implausible encoder delta / accumulator limit |

`ENC,...` diagnostic messages and `OK:`, `ERROR:`, `SAFETY:` responses may also appear. The host accepts diagnostic encoder lines without treating them as fresh telemetry.
