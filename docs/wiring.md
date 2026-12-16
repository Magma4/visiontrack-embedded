# Wiring and peripheral allocation

This table describes the retained production source, `firmware/main.c`. It does not describe earlier homing firmware. Nominal peripheral and timer clocks are 8 MHz.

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

The supplied report documents a 12 V motor supply, an L298N module, and a common ground between the board, driver and encoder circuitry. Remove the L298N enable jumpers when using PWM on ENA/ENB. Driver logic power depends on the module's regulator/jumper configuration. Encoder supply and output levels must match the board inputs; the report records 3.3 V encoder VCC in the bench setup. Avoid assuming that every similarly named motor/driver module has identical wiring.

![STM32 development board and wiring](images/development-board.jpg)

Photograph extracted from page 25 of the [original report](reports/R3_Raymond.pdf). The TFT's live content is not legible in the photograph; this is wiring evidence, not a display validation result.
