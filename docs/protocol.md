# UART protocol

The production firmware and Python parser use 115200 baud, 8 data bits, no parity, one stop bit. Host commands end with LF; firmware messages use CRLF. The host requires:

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

A zero span with zero margin disables that axis's position envelope. It does not disable pulse bounds or encoder monitoring. The host's continuous mode requires both zero spans and explicit clearance confirmation.

## Telemetry

Every 20 nominal 10 ms control ticks:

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

The host validates field counts, numeric ranges, advancing tick counters and telemetry age. It does not accept old nine-field or homing eighteen-field messages as compatible telemetry.

## Timing and fault handling

At the source's assumed 8 MHz timer clock, pan fine/coarse durations are 30/50 ms; tilt fine/coarse durations are 30/40 ms. Corresponding encoder count targets are 15/30 for pan and 10/20 for tilt. A stationary motor can receive up to 60 ms of startup allowance while waiting for movement. These are firmware limits, not measured mechanical response times. Python's older `fine_ms`/`coarse_ms` metadata is not used to set pulse duration. Its count projections (30/60 pan and 15/30 tilt) are more conservative than the firmware's pulse targets. These existing values were preserved; the retained firmware is authoritative for actual pulse termination.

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
