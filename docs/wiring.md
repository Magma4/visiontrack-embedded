# Wiring and peripheral allocation

The prototype uses an EasyMx PRO v7 for STM32 ARM with an STM32F107VC, two JGA25-371 12 V geared motors with quadrature encoders, a USB camera and an L298N dual H-bridge. The [firmware](../firmware/main.c) assumes 8 MHz peripheral and timer clocks.

| Connection | STM32 pin(s) | Configuration |
|---|---|---|
| Pan encoder A, B | PA15, PB3 | TIM2 CH1/CH2, partial remap 1, quadrature mode 3, pull-ups |
| Tilt encoder A, B | PC6, PC7 | TIM3 CH1/CH2, full remap, quadrature mode 3, pull-ups |
| L298N ENA | PD12 | TIM4_CH1 remapped PWM, compare 400 / period 1000 |
| L298N ENB | PD13 | TIM4_CH2 remapped PWM, compare 300 / period 1000 |
| L298N IN1, IN2 | PD0, PD1 | Pan direction outputs |
| L298N IN3, IN4 | PD2, PD3 | Tilt direction outputs |
| UART to host RX | PD5 | USART2 TX, remapped |
| UART from host TX | PD6 | USART2 RX, remapped |
| Emergency-stop input | PB12 | Active high, pull-down, EXTI12 rising edge |
| ADC / board potentiometer | PC0 | ADC1 channel 10 |
| Activity indicator | PD7 | GPIO heartbeat |
| TFT data D0–D7 | PE0–PE7 | 8-bit GPIOE data bus |
| TFT reset / read / write | PE8 / PE10 / PE11 | mikroC TFT control declarations |
| TFT register select / chip select | PE12 / PE15 | mikroC TFT control declarations |
| Control interrupt | TIM5 | PSC 7999, ARR 9; nominal 10 ms |

Set J3/J4 to I/O so the physical board routing exposes the pan encoder pins. Firmware writes the AFIO remap bits to disable JTAG and keep SWD. PE12 belongs to the TFT; the production stop input is PB12. There are no configured home sensors.

The [bench setup](reports/R3_Raymond.pdf) uses a 12 V motor supply, an L298N module, and a common ground between the board, driver and encoder circuitry. Remove the L298N enable jumpers when using PWM on ENA/ENB. Driver logic power depends on the module's regulator/jumper configuration. Encoder supply and output levels must match the board inputs; the report records 3.3 V encoder VCC in the bench setup. Check the specific motor and driver pinouts before connecting power.

![STM32 development board and wiring](images/development-board.jpg)

*Development board and wiring, Appendix B of the project report.*

## Build the firmware

1. Create a mikroC PRO for ARM project for **STM32F107VC**. Add [main.c](../firmware/main.c) as the application source. The report refers to an earlier filename, `VisionTrack.c`. This repository contains the C source only, without a saved mikroC project or compiler version.
2. Configure the clock tree to give the timers and USART2 the expected 8 MHz inputs. Check the peripheral clocks independently of the CPU clock label.
3. Enable the mikroC TFT library with `TFT_Init_ILI9341_8bit`, the text and drawing routines and `TFT_defaultFont`. The production source sets `ENABLE_TFT` to 1. Port E carries the display bus.
4. Build and link the project in mikroC. With motor power disconnected, verify the UART handshake, the stop input and the encoder directions before [running the host](setup.md).

## Timing checks

TIM4 divides 8 MHz by 8 and then by 1000 for a nominal 1 kHz PWM signal. The active channel uses 400 timer counts for pan or 300 for tilt. Those compare values describe duty cycle, not measured shaft speed.

TIM5 divides 8 MHz by 8000 and then by 10 for a 100 Hz control interrupt. USART2 uses a baud register value of `0x0045` for the nominal 115200 baud link. An incorrect clock tree affects both the serial link and the [pulse and watchdog timings](protocol.md#timing-and-fault-handling).

The [Clang checks](verification.md) exercise the control code with simulated registers. The physical clock, GPIO routing, TFT library and stop latency still require a board and the target toolchain.
