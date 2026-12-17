/*
 * Project: VisionTrack
 * MCU: STM32F107VC
 * Board: EasyMx PRO v7 for STM32 ARM
 * Compiler: mikroC PRO for ARM
 *
 * TIM2   - Pan encoder
 * TIM5   - Periodic control interrupt
 * TIM3   - Tilt encoder
 * TIM4   - Motor PWM
 * USART2 - Computer communication
 *
 * Raymond Frimpong Amoateng
 * TFT build: continuous rotation is selected by zero spans from the PC.
 * Pan encoder: PA15/PB3 (TIM2); tilt encoder: PC6/PC7 (TIM3).
 * Stop button: PB12, active high. PORT E is reserved for the TFT.
 * Clock settings are unchanged from the working 8 MHz firmware.
 */

// The on-board TFT uses an 8-bit parallel data bus on Port E.
// Set ENABLE_TFT to 0 for a serial-only diagnostic build with the NEW pin map.
#define ENABLE_TFT 1 // Turn the TFT display on for this build.
#if ENABLE_TFT // Include TFT declarations only when the display is enabled.
unsigned int TFT_DataPort at
    GPIOE_ODR; // Connect the TFT data bus to the Port E output register.
sbit TFT_RST at GPIOE_ODR.B8; // Use PE8 to reset the display.
sbit TFT_RD at GPIOE_ODR.B10; // Use PE10 for the display read signal.
sbit TFT_WR at GPIOE_ODR.B11; // Use PE11 for the display write signal.
sbit TFT_RS at GPIOE_ODR.B12; // Use PE12 to select commands or data.
sbit TFT_CS at GPIOE_ODR.B15; // Use PE15 to select the display chip.
#endif                        // End the TFT declarations.

// GLOBAL VARIABLES

volatile unsigned long systemTicks = 0; // Count the control timer interrupts.
volatile unsigned int heartbeat = 0; // Count ticks for the activity indicator.
volatile unsigned short emergencyStop =
    0; // Remember whether the emergency stop is latched.
volatile unsigned short emergencyEvent =
    0; // Flag a stop event for reporting to the computer.

char rxBuffer[128]; // Store one complete incoming serial command.

unsigned int rxIndex = 0; // Track the next free position in the command buffer.
unsigned short rxOverflow =
    0; // Remember whether the current command is too long or invalid.
// UART interrupt stores bytes here; main reads and parses them.
static volatile unsigned char
    uartRxRing[128]; // Hold incoming UART bytes until the main loop reads them.
static volatile unsigned int uartRxHead =
    0; // Track where the receive interrupt writes next.
static volatile unsigned int uartRxTail =
    0; // Track where the main loop reads next.
static volatile unsigned short uartRxFault =
    0; // Flag an error in the receive path.
static volatile unsigned long uartLastErrorStatus =
    0; // Save the UART hardware error flags.
static volatile unsigned long uartHardwareErrors =
    0; // Count hardware receive errors.
static volatile unsigned long uartRingOverflows =
    0; // Count times the receive ring fills up.
static volatile unsigned long uartDiscardedDR =
    0; // Save the byte discarded during a hardware error.

volatile unsigned short trackingActive =
    0; // Indicate whether a motor pulse is running.
volatile unsigned long stoppedTick =
    0; // Remember when the motors last stopped.
volatile unsigned long lastCommandTick =
    0; // Remember when the current pulse started.
volatile unsigned short pulseTilt =
    0; // Select the tilt motor when this flag is set.
volatile unsigned long pulseTicks =
    10UL; // Hold the normal time limit for the current pulse.
volatile unsigned int pulseCounts =
    60U;                 // Hold the encoder count target for the current pulse.
#define COARSE_TICKS 5UL // Set the normal coarse pan pulse duration.
#define FINE_TICKS 3UL   // Set the normal fine pan pulse duration.
#define TILT_COARSE_TICKS 4UL // Set the normal coarse tilt pulse duration.
#define TILT_FINE_TICKS 3UL   // Set the normal fine tilt pulse duration.
// A stationary motor may need extra time to start. Never drive beyond this time
// while waiting for the first encoder movement (6 control ticks = 60 ms).
#define STARTUP_MAX_TICKS                                                      \
  6UL // Limit how long a stationary motor is given to start.

// Encoder positions, host authorization and fault state shared with interrupts.
volatile long centerPan = 0,
              centerTilt = 0; // Store the reference positions for both axes.
volatile long
    spanPan = 0,
    spanTilt = 0, marginPan = 0,
    marginTilt =
        0; // Store travel spans and stopping margins for restricted operation.
volatile int
    signPan = 1,
    signTilt = 1,
    pulseDirection =
        1; // Store the expected encoder signs and current pulse direction.
volatile unsigned long calibrationToken =
    0; // Store the reference token accepted from the computer.
volatile unsigned long
    lastHostTick = 0,
    commandSequence = 0,
    completedSequence =
        0; // Track the host heartbeat and accepted/completed command numbers.
volatile unsigned short hostArmed = 0, faultCode = 0,
                        faultEvent = 0; // Store arming status, the fault code
                                        // and the fault notification flag.
volatile long pulseStartPosition =
    0;             // Remember the encoder position at the start of a pulse.
void stopMotors(); // Declare the function that switches off both motors.
void faultStop(
    unsigned short faultCodeValue); // Declare the function that latches a fault
                                    // and stops motion.
void updateEncoders(); // Declare the function that updates the accumulated
                       // encoder counts.
long encoderDelta(unsigned int currentCount,
                  unsigned int previousCount); // Declare the function that
                                               // handles counter wraparound.

unsigned int previousPan = 0; // Keep the previous pan hardware counter reading.
unsigned int previousTilt =
    0; // Keep the previous tilt hardware counter reading.
volatile long panPosition = 0;  // Hold the accumulated signed pan position.
volatile long tiltPosition = 0; // Hold the accumulated signed tilt position.

// Queue outgoing serial messages so the main loop does not wait for UART.
#define TELEMETRY_TICKS 20UL // Set how often telemetry is sent.
#define TX_SIZE 256          // Set the size of the outgoing serial buffer.
static char
    txQueue[TX_SIZE]; // Hold outgoing serial bytes until the UART is ready.
static unsigned int txHead =
    0; // Track the next write position in the transmit queue.
static unsigned int txTail =
    0; // Track the next read position in the transmit queue.
static unsigned long lastTelemetryTick =
    0;                             // Remember when telemetry was last queued.
static unsigned int latestADC = 0; // Store the latest completed ADC reading.

void initializeADC() // Set up the ADC for the onboard potentiometer.
{
  RCC_APB2ENR |= 0x00000210; // Enable the GPIOC and ADC1 peripheral clocks.
  GPIOC_CRL &= 0xFFFFFFF0;   // Configure PC0 as an analog input.

  // ADC clock = PCLK2 / 2
  RCC_CFGR &= 0xFFFF3FFF; // Select the ADC clock prescaler.
  ADC1_CR1 = 0x00000000;  // Reset ADC control settings, including scan and
                          // interrupt options.
  ADC1_CR2 = 0x00000000;  // Reset ADC power, trigger and conversion settings.
  ADC1_SQR1 = 0x00000000; // Select a single conversion in the regular sequence.
  ADC1_SQR3 = 0x0000000A; // Select channel 10, which is connected to PC0.
  ADC1_SMPR1 &= 0xFFFFFFF8; // Clear the channel 10 sampling-time setting.
  ADC1_SMPR1 |=
      0x00000007; // Select the longest ADC sampling time for channel 10.
  ADC1_CR2 =
      0x000E0000; // Choose the software-start trigger for regular conversions.
  ADC1_CR2 |= 0x00000001; // Power on ADC1.

  Delay_ms(10);           // Give the ADC time to stabilize.
  ADC1_CR2 |= 0x00000008; // Request a reset of the ADC calibration registers.
  while (ADC1_CR2 & 0x00000008)
    ; // Wait until the hardware finishes the calibration reset.
  ADC1_CR2 |= 0x00000004; // Start ADC calibration.
  while (ADC1_CR2 & 0x00000004)
    ; // Wait until calibration is complete.
}

void initializeEmergencyStop() // Set up the PB12 emergency-stop input and
                               // interrupt.
{
  // PB12 replaces PE12 because PE12 is the TFT register-select pin.
  RCC_APB2ENR |=
      0x00000009; // AFIO and GPIOB; Enable the AFIO and GPIOB clocks.
  GPIOB_CRH = (GPIOB_CRH & 0xFFF0FFFF) |
              0x00080000; // Configure PB12 as an input with a pull resistor.
  GPIOB_BRR =
      0x1000; // input pull-down; Select the internal pull-down for PB12.
  AFIO_EXTICR4 = (AFIO_EXTICR4 & 0xFFFFFFF0) |
                 0x00000001; // Route external interrupt line 12 to Port B.
  EXTI_RTSR |= 0x1000; // Trigger the interrupt when the stop button goes high.

  // Disable falling edge trigger
  EXTI_FTSR &=
      ~0x1000;        // Do not trigger the interrupt when the button goes low.
  EXTI_PR = 0x1000;   // Clear any existing pending EXTI12 event.
  EXTI_IMR |= 0x1000; // Allow EXTI12 to generate an interrupt.
  NVIC_ISER1 = 0x00000100; // Enable the shared EXTI15_10 interrupt in the NVIC.

  // Emergency stop priority = 1
  NVIC_IPR10 &=
      0xFFFFFF00; // Clear the old priority field for the stop interrupt.
  NVIC_IPR10 |= 0x00000010; // Give the stop interrupt a higher priority than
                            // the control and UART interrupts.

  // Check whether button is already pressed
  if (GPIOB_IDR & 0x1000) // Check if the stop button is already held down.
  {
    emergencyStop = 1;  // Latch the emergency-stop state.
    emergencyEvent = 1; // Request an emergency-stop notification.
  }
}

void EmergencyStop_ISR() iv IVT_INT_EXTI15_10 ics
    ICS_AUTO // Handle interrupts from external lines 10 through 15.
{
  if (EXTI_PR & 0x1000) // Check whether PB12 caused this interrupt.
  {
    // Clear EXTI12 pending flag
    EXTI_PR = 0x1000; // Acknowledge and clear the pending EXTI12 flag.

    // Report only the first edge of a latched stop
    if (!emergencyStop)
      emergencyEvent =
          1; // Queue a notification only on the first latched stop edge.
    emergencyStop = 1; // Keep the emergency stop latched.

    faultStop(1); // Stop the motors and record emergency-stop fault 1.

    // Notification already queued on first edge
  }
}

// GPIO INITIALIZATION

void initializeGPIO() // Set up the motor direction and enable pins.
{
  RCC_APB2ENR |= 0x00000021; // Enable the GPIOD and AFIO clocks.
  // Initialize motor control signals to LOW
  GPIOD_BRR = 0x0000300F; // Set motor direction and enable outputs low before
                          // configuring them.
  // PD0-PD3: General purpose push-pull outputs
  GPIOD_CRL &= 0xFFFF0000; // Clear the old pin settings for PD0 through PD3.
  GPIOD_CRL |= 0x00003333; // Configure PD0 through PD3 as push-pull outputs.
  // PD12 and PD13: Initially ordinary outputs
  GPIOD_CRH &= 0xFF00FFFF; // Clear the old settings for PD12 and PD13.
  GPIOD_CRH |= 0x00330000; // Configure both motor enable pins as ordinary
                           // outputs initially.
}
// PWM INITIALIZATION

// TIM4 creates PWM for the two L298N enable inputs.
void initializePWM() // Configure TIM4 to generate the two motor PWM signals.
{
  RCC_APB1ENR |= 0x00000004; // Enable the TIM4 peripheral clock.
  // Remap TIM4 to Port D
  AFIO_MAPR =
      (AFIO_MAPR & 0xF8FFFFFF) // Read the remap register while clearing the
                               // debug selection field.
      | 0x00001000;   // Select the TIM4 remap to Port D and write the register.
  TIM4_CR1 = 0x0000;  // Stop TIM4 while changing its settings.
  TIM4_CCER = 0x0000; // Disable the timer output channels during setup.
  // Configure PWM frequency
  // Assuming TIM4 clock = 8 MHz
  TIM4_PSC = 7;   // Set the timer prescaler for the PWM clock.
  TIM4_ARR = 999; // Set the PWM period to 1000 counter steps.
  TIM4_CCR1 = 0;  // Start the pan PWM duty at zero.
  TIM4_CCR2 = 0;  // Start the tilt PWM duty at zero.
  TIM4_CCMR1_Output =
      0x6868;        // Select PWM mode 1 and compare preload on both channels.
  TIM4_CR1 = 0x0080; // Enable the auto-reload preload feature.
  TIM4_EGR = 0x0001; // Generate an update to load the timer settings.
  TIM4_SR = 0x0000;  // Clear any pending timer status flags.
  // Configure PD12 and PD13 as
  GPIOD_CRH &= 0xFF00FFFF; // Clear the pin configuration for the PWM outputs.
  GPIOD_CRH |= 0x00BB0000; // Configure PD12 and PD13 as alternate-function
                           // push-pull outputs.
  TIM4_CCER =
      0x0011; // Enable PWM output channels 1 and 2 with normal polarity.
  TIM4_CR1 |= 0x0001; // Start the PWM timer.
}

// MOTOR CONTROL FUNCTIONS

void stopMotors() // Turn off both motor drive signals.
{
  // Disable PWM on both motors
  TIM4_CCR1 = 0; // Set the pan PWM duty to zero.
  TIM4_CCR2 = 0; // Set the tilt PWM duty to zero.

  // Force zero duty cycles to take effect
  TIM4_EGR = 0x0001; // Apply the new compare values immediately.

  // Clear all direction signals
  GPIOD_BRR = 0x0000000F; // Clear all four motor direction outputs.
}

// Motor outputs are controlled only by explicit one-shot commands.

// ENCODER INITIALIZATION

// Hardware encoder mode counts both quadrature signals without polling.
void initializeEncoders() // Configure the timers to read the quadrature
                          // encoders.
{
  // Enable AFIO, GPIOA, GPIOB and GPIOC; TIM2 and TIM3 are on APB1.
  RCC_APB2ENR |= 0x0000001D; // Enable AFIO and GPIO ports A, B and C.
  RCC_APB1ENR |= 0x00000003; // Enable the TIM2 and TIM3 peripheral clocks.
  // PA8 is used by the Ethernet PHY on the MCU card, not the GPIO header.
  // TIM2 partial remap 1 uses PA15 (A) and PB3 (B).
  GPIOA_CRH =
      (GPIOA_CRH & 0x0FFFFFFF) |
      0x80000000; // Configure PA15 as an encoder input with a pull resistor.
  GPIOA_ODR |= 0x8000; // Select the internal pull-up for PA15.
  GPIOB_CRL =
      (GPIOB_CRL & 0xFFFF0FFF) |
      0x00008000; // Configure PB3 as an encoder input with a pull resistor.
  GPIOB_ODR |= 0x0008; // Select the internal pull-up for PB3.
  // TIM3 uses PC6 (A) and PC7 (B), with pull-ups.
  GPIOC_CRL =
      (GPIOC_CRL & 0x00FFFFFF) | 0x88000000; // Configure PC6 and PC7 as encoder
                                             // inputs with pull resistors.
  GPIOC_ODR |= 0x00C0; // Select internal pull-ups on both tilt encoder inputs.
  // TIM2 partial remap 1; TIM3 and TIM4 full remap.
  AFIO_MAPR = (AFIO_MAPR & 0xF8FFE03F) |
              0x02001D00; // Set the timer pin remaps and disable JTAG while
                          // keeping SWD. TIM2: Pan motor encoder

  TIM2_CR1 = 0x0000;  // Stop the pan encoder timer before setup.
  TIM2_CCER = 0x0000; // Disable its input channels during configuration.
  TIM2_PSC = 0;       // Run the pan encoder timer without a prescaler.
  TIM2_ARR = 0xFFFF;  // Set the pan counter to wrap at the 16-bit boundary.
  TIM2_CCMR1_Input =
      0x3131; // Select both encoder inputs and enable input filtering.
  TIM2_SMCR =
      0x0003; // Use encoder mode 3 to count transitions on both channels.
  TIM2_CCER = 0x0011; // Enable the two pan encoder input channels.

  // Generate update event
  TIM2_EGR = 0x0001; // Load the new pan timer settings.
  TIM2_SR = 0x0000;  // Clear the pan timer status flags.
  TIM2_CNT = 0;      // Reset the hardware pan counter.

  // Start TIM2
  TIM2_CR1 = 0x0001; // Start counting pan encoder transitions.
                     // TIM3: Tilt motor encoder

  TIM3_CR1 = 0x0000;  // Stop the tilt encoder timer before setup.
  TIM3_CCER = 0x0000; // Disable its input channels during configuration.

  TIM3_PSC = 0;      // Run the tilt encoder timer without a prescaler.
  TIM3_ARR = 0xFFFF; // Set the tilt counter to wrap at the 16-bit boundary.

  // Select encoder input channels and filters
  TIM3_CCMR1_Input =
      0x3131; // Select both tilt encoder inputs and enable input filtering.
  TIM3_SMCR =
      0x0003; // Use encoder mode 3 to count transitions on both channels.
  TIM3_CCER = 0x0011; // Enable the two tilt encoder input channels.
  TIM3_EGR = 0x0001;  // Load the new tilt timer settings.

  // Clear status flags
  TIM3_SR = 0x0000; // Clear the tilt timer status flags.

  // Initialize encoder counter
  TIM3_CNT = 0; // Reset the hardware tilt counter.

  // Start TIM3
  TIM3_CR1 = 0x0001; // Start counting tilt encoder transitions.
}

// UART INITIALIZATION

void initializeUART() // Set up the serial link to the computer.
{
  // Enable AFIO and Port D clocks
  RCC_APB2ENR |= 0x00000021; // Enable AFIO and GPIOD for the serial pins.
  // Enable USART2 clock
  RCC_APB1ENR |= 0x00020000; // Enable the USART2 peripheral clock.
  // Remap USART2 to PD5/PD6 and keep the encoder/timer remaps.
  // SWJ bits must be explicitly rewritten on each MAPR update.
  AFIO_MAPR = (AFIO_MAPR & 0xF8FFE037) |
              0x02001D08;  // Route USART2 to PD5 and PD6 without losing the
                           // timer remaps or SWD.
  GPIOD_CRL &= 0xF00FFFFF; // Clear the old configuration of the TX and RX pins.
  GPIOD_CRL |=
      0x08B00000; // Set PD5 as UART TX and PD6 as a pull-resistor input.
  GPIOD_BSRR = 0x00000040; // Select the internal pull-up for the RX pin.

  // Disable USART during configuration
  USART2_CR1 = 0x0000; // Disable USART2 before configuring it.
  USART2_CR2 = 0x0000; // Select the default UART frame and stop-bit settings.
  USART2_CR3 = 0x0000; // Disable optional UART features during setup.

  // Baud rate: 115200
  // Assuming APB1 clock = 8 MHz
  USART2_BRR =
      0x0045; // Set the baud rate for the configured 8 MHz peripheral clock.

  // Enable USART, transmitter and receiver
  USART2_CR1 = 0x200C; // Enable USART2, the transmitter and the receiver.
}

// UART COMMUNICATION FUNCTIONS

// Enable receive interrupt only after all peripherals are initialized.
void initializeUARTReceiveInterrupt() // Enable interrupt-driven reception after
                                      // initialization.
{
  NVIC_IPR9 = (NVIC_IPR9 & 0xFF00FFFF) |
              0x00300000; // Set the UART interrupt priority below the stop and
                          // control interrupts.
  USART2_CR3 |= 0x0001; // EIE: framing/noise/overrun errors; Enable interrupts
                        // for UART receive errors.
  USART2_CR1 |= 0x0020; // RXNEIE; Enable the receive-data-ready interrupt.
  NVIC_ISER1 = 0x00000040; // Enable USART2 IRQ38 in the NVIC.
}

void UartReceive_ISR() iv IVT_INT_USART2 ics
    ICS_AUTO // Handle incoming UART bytes and receive errors.
{
  unsigned long status;   // Hold a snapshot of the UART status register.
  unsigned long received; // Hold the received data register value.
  unsigned int next;      // Hold the next receive ring index.
  status = USART2_SR; // Read the UART status before reading the data register.
  if (!(status & 0x002F))
    return; // Leave if there is no received byte or relevant error.
  // SR followed by DR clears RXNE and receive error flags.
  received = USART2_DR; // Read the byte and clear the associated receive flags.
  if (status & 0x000F)  // Check for a UART hardware error.
  {
    uartDiscardedDR = received; // Save the discarded data for troubleshooting.
    uartLastErrorStatus =
        status & 0x000F;  // Save the error flags from the status register.
    uartHardwareErrors++; // Increase the hardware error counter.
    uartRxFault = 1;      // Tell the main loop that the receive path failed.
    faultStop(3);         // Stop motion and latch communication fault 3.
    return; // Leave the interrupt after handling the hardware error.
  }
  if (uartRxFault)
    return; // Discard new data while a receive fault is pending.
  next = (uartRxHead + 1U) &
         127U; // Advance the write index and wrap at the end of the ring.
  if (next ==
      uartRxTail) // Check whether advancing would overwrite unread data.
  {
    uartRingOverflows++; // Record a receive ring overflow.
    uartRxFault = 1;     // Flag the overflow for the main loop.
    faultStop(3);        // Stop motion because the receive buffer is full.
    return;              // Leave without storing the overflowing byte.
  }
  uartRxRing[uartRxHead] =
      (unsigned char)received; // Store the received byte in the ring.
  uartRxHead = next; // Publish the new write index after storing the byte.
}

// Queue is owned exclusively by main; interrupts never write UART.
unsigned int
UART_TxFree() // Return how many bytes can still fit in the transmit queue.
{
  return (txTail - txHead - 1U) &
         255U; // Calculate the free slots while reserving one slot to
               // distinguish full from empty.
}

void UART_ServiceTX() // Send a queued serial byte if the hardware is ready.
{
  // At most one byte per call; never wait for TXE.
  if (txHead != txTail &&
      (USART2_SR &
       0x0080)) // Check for queued data and an empty UART transmit register.
  {
    USART2_DR =
        (unsigned char)txQueue[txTail]; // Write the next queued byte to USART2.
    txTail = (txTail + 1U) &
             255U; // Advance the transmit read index and wrap when needed.
  }
}

void UART_SendString(
    char *text) // Queue a complete text message for later transmission.
{
  unsigned int length = 0; // Start counting the message length.
  char *cursor = text;     // Use a temporary pointer to scan the string.
  while (*cursor++)
    length++; // Count characters until the null terminator.
  // Drop a whole message rather than enqueue a truncated line.
  if (length > UART_TxFree())
    return;     // Drop the whole message if there is not enough queue space.
  while (*text) // Copy each character until the end of the string.
  {
    txQueue[txHead] =
        *text++; // Store a character and advance the source pointer.
    txHead = (txHead + 1U) &
             255U; // Advance the queue write index and wrap if needed.
  }
}

// PERIODIC CONTROL TIMER INITIALIZATION

void initializeControlTimer() // Configure TIM5 as the periodic control timer.
{
  // TIM5 replaces TIM2 as the 10 ms control timer; same APB1 clock.
  RCC_APB1ENR |= 0x00000008; // Enable the TIM5 peripheral clock.
  TIM5_CR1 = 0x0000;         // Stop TIM5 during configuration.
  TIM5_SMCR = 0x0000;        // Select normal internal-clock operation.
  TIM5_DIER = 0x0000;        // Disable timer interrupts during setup.
  // Configure interrupt every 10ms
  // Assuming TIM5 clock = 8 MHz
  TIM5_PSC = 7999; // Set the control timer prescaler.
  TIM5_ARR = 9;    // Set the counter period for a nominal 10 ms tick.
  TIM5_CNT = 0;    // Start the control counter at zero.

  TIM5_EGR = 0x0001;  // Load the prescaler immediately using an update event.
  TIM5_SR = 0x0000;   // Clear the timer flags created during setup.
  TIM5_DIER = 0x0001; // Enable the timer update interrupt.
  // Enable TIM5 interrupt in NVIC
  // TIM5 IRQ number = 50 (NVIC register 1, bit 18).
  NVIC_IPR12 = (NVIC_IPR12 & 0xFF00FFFF) |
               0x00200000; // Set the control interrupt priority between
                           // emergency stop and UART.
  NVIC_ISER1 = 0x00040000; // Enable TIM5 IRQ50 in the NVIC.

  // Start TIM5
  TIM5_CR1 = 0x0001; // Start the periodic control timer.
}

// TIM5 INTERRUPT SERVICE ROUTINE

// All motor authorization/commit and calibration updates use these short masks.
// Never format text or wait for peripherals inside a critical section.
void lockControl() // Temporarily mask the interrupts that share control data.
{
  NVIC_ICER1 =
      0x00040140; // Disable USART2, EXTI15_10 and TIM5 interrupts in the NVIC.
}
void unlockControl() // Restore the control-related interrupts after the
                     // critical section.
{
  NVIC_ISER1 = 0x00040140; // Re-enable USART2, EXTI15_10 and TIM5 interrupts.
}

void stopTracking() // End the current tracking authorization and motor pulse.
{
  trackingActive = 0;        // Mark the motor pulse as inactive.
  hostArmed = 0;             // Remove host authorization to move the motors.
  stoppedTick = systemTicks; // Record when motion was stopped.
  stopMotors();              // Switch off both motor outputs.
}

void faultStop(
    unsigned short faultCodeValue) // Latch the first fault and stop the system.
{
  // Callable from any safety ISR. Faults can only be cleared by explicit R.
  if (!faultCode) // Keep an existing fault instead of replacing its cause.
    faultCode = faultCodeValue; // Store the new fault code if none was latched.

  faultEvent = 1;       // Request a fault message from the main loop.
  calibrationToken = 0; // Invalidate the reference token so motion cannot
                        // resume automatically.
  stopTracking();       // Disarm the host and turn off the motor outputs.
}

long magnitude(long value) // Return the absolute value of a signed number.
{
  return value < 0 ? -value
                   : value; // Remove the sign when the value is negative.
}

void updateEncoders() // Read both encoder timers and accumulate their position
                      // changes.
{
  unsigned int panCount,
      tiltCount; // Hold the current hardware counts for both motors.
  long dp, dt;   // Hold the signed count changes for both motors.
  panCount =
      TIM2_CNT & 0xFFFF; // Read the low 16 bits of the pan encoder counter.
  tiltCount =
      TIM3_CNT & 0xFFFF; // Read the low 16 bits of the tilt encoder counter.
  dp = encoderDelta(
      panCount,
      previousPan); // Find the pan movement since the previous reading.
  dt = encoderDelta(
      tiltCount,
      previousTilt);      // Find the tilt movement since the previous reading.
  previousPan = panCount; // Save the current pan count for the next update.
  previousTilt = tiltCount; // Save the current tilt count for the next update.
  // Bound before addition, avoiding signed overflow; manual over-speed is
  // invalid.
  if (magnitude(dp) > 2000L ||
      magnitude(dt) >
          2000L || // Reject an unexpectedly large change in either encoder.
      magnitude(panPosition) > 999990000L ||
      magnitude(tiltPosition) >
          999990000L) // Also guard the accumulated positions against numerical
                      // overflow.
  {
    faultStop(7); // Latch fault 7 if the encoder values are outside the
                  // accepted range.
    return;       // Leave before adding an invalid movement value.
  }
  panPosition += dp;  // Add the latest signed pan movement to its position.
  tiltPosition += dt; // Add the latest signed tilt movement to its position.
}

unsigned short
insideLimits() // Check the reference token and configured position boundaries.
{
  return calibrationToken && // Require a valid reference token.
         (spanPan == 0 || magnitude(panPosition - centerPan) <
                              spanPan) && // Check the pan span unless
                                          // continuous rotation is selected.
         (spanTilt == 0 || magnitude(tiltPosition - centerTilt) <
                               spanTilt); // Check the tilt span unless
                                          // continuous rotation is selected.
}

// Every 10 ms: read encoders, check safety, and end completed motor pulses.
void Timer5_ISR() iv IVT_INT_TIM5 ics
    ICS_AUTO // Run periodic encoder updates and motor safety checks.
{
  long travel;                // Hold movement during the current motor pulse.
  unsigned long elapsed;      // Hold the number of ticks since the pulse began.
  unsigned long allowedTicks; // Hold the allowed time for the current pulse.
  TIM5_SR = 0; // Acknowledge the timer interrupt by clearing its status flags.
  systemTicks++;       // Advance the system time counter.
  updateEncoders();    // Read the latest motor encoder positions.
  heartbeat++;         // Advance the activity indicator counter.
  if (heartbeat >= 50) // Check whether it is time to toggle the indicator.
  {
    if (GPIOD_ODR & 0x0080)
      GPIOD_BRR = 0x0080; // Turn the PD7 indicator output off if it is high.
    else
      GPIOD_BSRR = 0x0080; // Otherwise turn the indicator output on.
    heartbeat = 0;         // Restart the indicator counter.
  }
  if (emergencyStop || (GPIOB_IDR & 0x1000) ||
      (EXTI_PR & 0x1000)) // Check the stop latch, button input and pending stop
                          // interrupt.
  {
    emergencyStop = 1; // Latch the stop condition.
    if (hostArmed || trackingActive || calibrationToken)
      faultStop(1); // Record emergency-stop fault 1 if a session is active or
                    // configured.
    return;         // Skip the remaining motor checks while stopped.
  }
  if (uartRxFault) {
    faultStop(3);
    return;
  } // Stop with fault 3 if a UART receive error is pending.
  if (hostArmed &&
      systemTicks - lastHostTick >= 55UL) // Check whether an armed host has
                                          // missed its heartbeat deadline.
  {
    faultStop(4);
    return;
  } // Latch watchdog fault 4 and leave the interrupt.
  // Hard boundary: the reserved margin is available for stopping, not new
  // outward pulses.
  if (calibrationToken && !insideLimits()) {
    faultStop(2);
    return;
  } // Stop with fault 2 if a configured hard position boundary is crossed.
  if (trackingActive) // Check pulse completion only when a motor is active.
  {
    travel = (pulseTilt ? tiltPosition : panPosition) -
             pulseStartPosition; // Find how far the selected motor has moved
                                 // during this pulse.
    if (travel * pulseDirection < -2L) {
      faultStop(6);
      return;
    } // Stop with fault 6 if the encoder moves in the wrong direction.
    elapsed =
        systemTicks -
        lastCommandTick; // Find how long the motor pulse has been running.
    allowedTicks = pulseTicks; // Start with the normal pulse duration.
    // Keep the short pulse when the motor responds normally. If it has not
    // started, allow a bounded startup interval at the same PWM duty.
    if (travel * pulseDirection <= 0 &&
        allowedTicks < STARTUP_MAX_TICKS) // Allow extra startup time if the
                                          // motor has not moved as expected.
      allowedTicks = STARTUP_MAX_TICKS; // Use the bounded startup time instead
                                        // of the shorter normal duration.
    if (elapsed >= allowedTicks ||
        magnitude(travel) >=
            (long)pulseCounts) // End the pulse when its time limit or count
                               // target is reached.
    {
      trackingActive = 0; // Mark the correction as finished.
      stopMotors();       // Turn off both motor outputs.
      stoppedTick =
          systemTicks; // Record the end of the pulse for the settling interval.
      if (travel * pulseDirection <= 0) {
        faultStop(5);
        return;
      } // Latch fault 5 if the expected encoder movement never occurred.
      completedSequence =
          commandSequence; // Record the successfully completed command number.
    }
  }
}

unsigned short
parseLong(char **p,
          long *result) // Read a signed decimal number from a command string.
{
  long value = 0; // Start the accumulated number at zero.
  int sign = 1;   // Assume the number is positive unless a minus sign appears.
  if (**p == '-') {
    sign = -1;
    (*p)++;
  } // Remember a negative sign and advance past it.
  if (**p < '0' || **p > '9')
    return 0; // Reject the field if it does not begin with a digit.
  while (
      **p >= '0' &&
      **p <=
          '9') // Keep reading while the current character is a decimal digit.
  {
    if (value > 100000000L || (value == 100000000L && **p != '0'))
      return 0; // Reject numbers outside the parser's supported range.
    value = value * 10L +
            (**p - '0'); // Append the new digit to the number being built.
    (*p)++;              // Advance to the next character in the command.
  }
  *result =
      value *
      sign; // Write the parsed number with its correct sign to the caller.
  return 1; // Report that the number was parsed successfully.
}
unsigned short
commaNumber(char **p,
            long *result) // Read the next comma-separated numeric field.
{
  if (**p != ',')
    return 0; // Reject the field if the expected comma is missing.
  (*p)++;     // Move past the comma to the number.
  return parseLong(p,
                   result); // Parse the number and return its success status.
}

void rejectCommand() // Handle an invalid or unsafe host command.
{
  faultStop(3); // Stop motion and latch command fault 3.
  UART_SendString(
      "ERROR: COMMAND REJECTED\r\n"); // Queue a message telling the host its
                                      // command was rejected.
}

// V = version, L = reference, A = arm, H = heartbeat, M = move, S = stop, R =
// reset.
void processCommand() // Interpret and validate a complete command from Python.
{
  char cmd,
      direction; // Hold the command letter and requested movement direction.
  char *cursor;  // Point to the next character to be parsed.
  long token, seq, cp, ct, sp, st, mp, mt, ep, et,
      projection; // Hold the token, sequence, reference settings and projected
                  // position.
  unsigned short fine, rejected; // Track fine-pulse selection and whether the
                                 // command must be rejected.
  cmd = rxBuffer[0];          // Read the first character as the command type.
  cursor = rxBuffer + 1;      // Point to the remaining command text.
  if (cmd == 'V' && !*cursor) // Recognize a standalone version request.
  {
    UART_SendString(
        "OK: VISIONTRACK 1.0 CAPS=CENTER,LIMITS,PULSE,WATCHDOG,TOKEN\r\n");
    return;
  } // Report the firmware version and supported protocol, then return.
  if (cmd == 'S' && !*cursor) // Recognize a standalone stop request.
  {
    stopTracking();
    UART_SendString("OK: STOP\r\n");
    return;
  } // Disarm both motors, acknowledge the stop and return.
  if (cmd == 'R' && !*cursor) // Recognize a standalone fault-reset request.
  {
    lockControl();  // Mask control interrupts while resetting shared state.
    stopTracking(); // Ensure motor drive is off and the host is disarmed.
    calibrationToken =
        0; // Clear the reference token so a fresh reference is required.
    if (!(GPIOB_IDR & 0x1000) && !(EXTI_PR & 0x1000) &&
        !uartRxFault) // Allow reset only if the stop input and pending flags
                      // are clear.
    {
      emergencyStop = 0;
      faultCode = 0;
      faultEvent = 0;
      emergencyEvent = 0;
    } // Clear the emergency and fault latches and their notification flags.
    rejected =
        emergencyStop || faultCode ||
        uartRxFault; // Check whether any condition still prevents a reset.
    unlockControl(); // Restore the masked interrupts.
    if (rejected)
      UART_SendString(
          "ERROR: RESET BLOCKED\r\n"); // Report that a reset is blocked if a
                                       // fault condition remains.
    else
      UART_SendString(
          "OK: RESET; CENTER REQUIRED\r\n"); // Otherwise acknowledge the reset
                                             // and request a new reference.
    return; // Finish handling the reset command.
  }
  if (!commaNumber(&cursor, &token) || token <= 0) {
    rejectCommand();
    return;
  } // Require a valid positive token for all remaining command types.
  if (cmd == 'L') // Handle the reference and travel-configuration command.
  {
    if (!commaNumber(&cursor, &cp) ||
        !commaNumber(
            &cursor,
            &ct) || // Read the requested pan and tilt reference counts.
        !commaNumber(&cursor, &sp) ||
        !commaNumber(&cursor, &st) || // Read the two configured travel spans.
        !commaNumber(&cursor, &mp) ||
        !commaNumber(&cursor, &mt) || // Read the two stopping margins.
        !commaNumber(&cursor, &ep) || !commaNumber(&cursor, &et) ||
        *cursor || // Read the two encoder signs and reject extra command text.
        magnitude(cp) > 999000000L ||
        magnitude(ct) >
            999000000L || // Reject reference counts outside the accepted range.
        sp < 0L ||
        st < 0L || sp > 500000L ||
        st > 125000L || // Check that the requested travel spans are within
                        // allowed numeric bounds.
        (sp == 0L ? mp != 0L
                  : (mp < 60L ||
                     sp <= mp + 30L)) || // Require a valid pan margin, or zero
                                         // margin for continuous rotation.
        (st == 0L
             ? mt != 0L
             : (mt < 30L || st <= mt + 15L)) || // Apply the same validation to
                                                // the tilt margin.
        magnitude(ep) != 1 ||
        magnitude(et) != 1) // Require each encoder direction sign to be either
                            // positive or negative one.
    {
      rejectCommand();
      return;
    } // Reject the entire configuration if any check fails.
    lockControl();    // Protect shared position and authorization data while
                      // configuring it.
    updateEncoders(); // Read the latest encoder positions before accepting the
                      // reference.
    rejected =
        trackingActive || hostArmed || TIM4_CCR1 || TIM4_CCR2 || faultCode ||
        uartRxFault || emergencyStop || // Reject configuration if the system is
                                        // moving, armed or faulted.
        (GPIOB_IDR & 0x1000) ||
        (EXTI_PR &
         0x1000) || // Also reject an asserted or pending emergency-stop input.
        systemTicks - stoppedTick < 60UL || // Require the motors to have been
                                            // stopped for the minimum interval.
        magnitude(panPosition - cp) > 2L ||
        magnitude(tiltPosition - ct) >
            2L;    // Require the host reference counts to match the current
                   // encoder readings closely.
    if (!rejected) // Accept the reference only after all safety checks pass.
    {
      centerPan = cp;
      centerTilt = ct; // Save the accepted pan and tilt reference positions.
      spanPan = sp;
      spanTilt = st;
      marginPan = mp;
      marginTilt = mt; // Save the accepted spans and stopping margins.
      signPan = ep;
      signTilt = et; // Save the direction signs for the two encoders.
      commandSequence = 0;
      completedSequence =
          0; // Reset the accepted and completed movement sequence numbers.
      calibrationToken =
          token; // Store the token that identifies this reference.
    }
    unlockControl(); // Restore control interrupts after saving the reference.
    if (rejected)
      rejectCommand(); // Report a fault if the configuration was rejected.
    else
      UART_SendString(
          "OK: CENTER LIMITS\r\n"); // Otherwise acknowledge the accepted
                                    // reference and limits.
    return;                         // Finish handling the reference command.
  }
  if (cmd == 'H' || cmd == 'A') // Handle heartbeat and arm requests.
  {
    if (*cursor) {
      rejectCommand();
      return;
    } // Reject any extra text after the token.
    lockControl(); // Mask interrupts while checking and changing authorization.
    rejected =
        (unsigned long)token != calibrationToken || !insideLimits() ||
        emergencyStop || // Check the token, position boundaries and stop latch.
        faultCode || uartRxFault || (GPIOB_IDR & 0x1000) ||
        (EXTI_PR & 0x1000); // Also reject outstanding faults and asserted or
                            // pending stop inputs.
    if (cmd == 'A' && (hostArmed || trackingActive || TIM4_CCR1 || TIM4_CCR2 ||
                       systemTicks - stoppedTick < 60UL))
      rejected = 1; // Allow arming only when not already armed and sufficiently
                    // stopped.
    if (cmd == 'H' && !hostArmed)
      rejected = 1; // Accept a heartbeat only from an already armed host.
    if (!rejected) {
      hostArmed = 1;
      lastHostTick = systemTicks;
    } // Arm or keep the host armed and refresh its heartbeat timestamp.
    unlockControl(); // Restore control interrupts.
    if (rejected)
      rejectCommand(); // Report invalid arm or heartbeat requests as a command
                       // fault.
    return;            // Finish handling the arm or heartbeat command.
  }
  if (cmd != 'M' || !commaNumber(&cursor, &seq) || *cursor++ != ',' ||
      !*cursor) // Check the movement command format and read its sequence
                // number.
  {
    rejectCommand();
    return;
  } // Reject malformed movement commands.
  direction =
      *cursor++; // Read the requested direction and advance the pointer.
  if (*cursor) {
    rejectCommand();
    return;
  } // Reject unexpected characters after the direction.
  fine =
      direction == 'f' || direction == 'b' || direction == 'u' ||
      direction ==
          'd'; // Treat lowercase direction letters as fine movement requests.
  if (fine)
    direction -=
        32; // Convert a fine direction letter to uppercase for motor selection.
  if (direction != 'F' && direction != 'B' && direction != 'U' &&
      direction != 'D') // Accept only the four supported motor directions.
  {
    rejectCommand();
    return;
  } // Reject any other direction and return.
  lockControl();    // Protect shared data while preparing the motor command.
  updateEncoders(); // Refresh encoder readings before calculating the movement.
  rejected =
      (unsigned long)token != calibrationToken || !hostArmed ||
      !insideLimits() || // Require the correct token, an armed host and valid
                         // position boundaries.
      seq <= 0 || (unsigned long)seq != commandSequence + 1UL ||
      trackingActive || faultCode || // Require the next command in sequence, no
                                     // active pulse and no fault.
      emergencyStop || uartRxFault || (GPIOB_IDR & 0x1000) ||
      (EXTI_PR &
       0x1000) || // Reject emergency-stop and UART receive fault conditions.
      (USART2_SR & 0x000F) ||
      systemTicks - lastHostTick >=
          55UL || // Check UART hardware errors and the host heartbeat deadline.
      systemTicks - stoppedTick <
          60UL; // Require the minimum stopped interval between motor pulses.
  pulseTilt =
      direction == 'U' ||
      direction ==
          'D'; // Select the tilt motor for up or down commands, otherwise pan.
  pulseTicks = pulseTilt
                   ? (fine ? TILT_FINE_TICKS : TILT_COARSE_TICKS)
                   : (fine ? FINE_TICKS
                           : COARSE_TICKS); // Choose the pulse duration for the
                                            // selected axis and movement size.
  pulseCounts = pulseTilt
                    ? (fine ? 10U : 20U)
                    : (fine ? 15U : 30U); // Choose the target encoder count
                                          // change for the requested movement.
  pulseDirection = (pulseTilt ? signTilt : signPan) *
                   ((direction == 'F' || direction == 'U')
                        ? 1
                        : -1); // Determine the expected encoder direction from
                               // the command and stored sign.
  pulseStartPosition =
      pulseTilt
          ? tiltPosition
          : panPosition; // Save the selected motor's current encoder position.
  projection =
      pulseStartPosition - (pulseTilt ? centerTilt : centerPan) +
      pulseDirection * (long)pulseCounts; // Predict the requested movement
                                          // relative to its reference position.
  if ((pulseTilt ? spanTilt : spanPan) !=
          0L && // Apply the projection check only if this axis has a nonzero
                // span.
      magnitude(projection) >=
          (pulseTilt ? spanTilt - marginTilt : spanPan - marginPan))
    rejected = 1; // Reject a projected movement that enters the reserved
                  // stopping margin.
  if (!rejected)  // Start a motor only if all command checks have passed.
  {
    stopMotors();  // Clear the old motor outputs before selecting a direction.
    if (pulseTilt) // Choose the tilt motor output if this is a tilt request.
    {
      GPIOD_BSRR =
          direction == 'U'
              ? 0x4
              : 0x8;   // Set the appropriate PD2 or PD3 tilt direction output.
      TIM4_CCR2 = 300; // Set the tilt motor PWM duty to 30 percent.
    } else             // Otherwise select the pan motor output.
    {
      GPIOD_BSRR =
          direction == 'F'
              ? 0x1
              : 0x2;   // Set the appropriate PD0 or PD1 pan direction output.
      TIM4_CCR1 = 400; // Set the pan motor PWM duty to 40 percent.
    }
    // Recheck level and pending edge immediately before committing PWM.
    if ((GPIOB_IDR & 0x1000) || (EXTI_PR & 0x1000) ||
        (USART2_SR & 0x000F)) // Check the stop input and UART errors again
                              // before applying PWM.
    {
      rejected = 1;
      stopMotors();
    } // Cancel the command and switch the motors off if a new fault is present.
    else // Proceed only if the final checks pass.
    {
      lastCommandTick = systemTicks; // Record when the movement pulse starts.
      lastHostTick = systemTicks;    // Refresh the host heartbeat timestamp.
      commandSequence = seq; // Save the accepted movement sequence number.
      trackingActive = 1;    // Mark the motor pulse as active.
      TIM4_EGR = 1; // Generate an update to apply the new PWM compare value.
    }
  }
  unlockControl(); // Restore the control-related interrupts.
  if (rejected)
    rejectCommand(); // Report a fault if the command was rejected.
}

// UART COMMAND RECEIVER

void processUART() // Read buffered UART bytes and assemble complete commands.
{
  char ch; // Hold the next received character.
  unsigned int processed =
      0; // Count how many characters were processed in this call.
  unsigned long errorFlags; // Hold the hardware error flags for reporting.

  // Discard buffered bytes on a fault, stop and resynchronize at newline.
  // Mask only USART2 briefly while clearing the shared fault state.
  if (uartRxFault) // Check whether the receive interrupt reported an error.
  {
    NVIC_ICER1 = 0x00000040; // Temporarily mask the USART2 interrupt while
                             // clearing shared state.
    uartRxTail = uartRxHead; // Discard the unread bytes in the receive ring.
    errorFlags = uartLastErrorStatus; // Copy the saved hardware error flags.
    uartLastErrorStatus = 0;          // Clear the saved hardware error status.
    uartRxFault =
        0; // Clear the receive-path error flag, not the latched fault code.
    NVIC_ISER1 = 0x00000040; // Re-enable the USART2 interrupt.
    rxIndex = 0;    // Discard the incomplete command by resetting its index.
    rxOverflow = 1; // Mark the stream invalid until the next newline.
    stopTracking(); // Disarm the motors after the receive failure.
    if (errorFlags & 8)
      UART_SendString(
          "ERROR: UART ORE\r\n"); // Report a UART hardware overrun if present.
    if (errorFlags & 4)
      UART_SendString(
          "ERROR: UART NE\r\n"); // Report a UART noise error if present.
    if (errorFlags & 2)
      UART_SendString(
          "ERROR: UART FE\r\n"); // Report a UART framing error if present.
    if (errorFlags & 1)
      UART_SendString(
          "ERROR: UART PE\r\n"); // Report a UART parity error if present.
    if (!errorFlags)
      UART_SendString(
          "ERROR: UART RX RING FULL\r\n"); // Report a full receive ring if
                                           // there are no hardware error flags.
    return; // Return to the main loop after handling the error.
  }

  // Bounded parser work; only the ISR reads the hardware RX register.
  while (processed < 40 && uartRxTail != uartRxHead &&
         !uartRxFault) // Process at most 40 available bytes per call unless a
                       // fault occurs.
  {
    ch = (char)
        uartRxRing[uartRxTail]; // Read the next byte from the receive ring.
    uartRxTail =
        (uartRxTail + 1U) &
        127U;    // Advance the read index and wrap at the end of the ring.
    processed++; // Count the byte toward this call's processing limit.

    // Ignore carriage return
    if (ch == '\r') // Check for a carriage return character.
      continue;     // Ignore it and continue with the next byte.

    // Newline indicates complete command
    if (ch == '\n') // Treat a newline as the end of a command.
    {
      if (rxOverflow) // Check if the command was marked invalid or too long.
      {
        faultStop(3); // Latch command fault 3 for an overflowed command.

        UART_SendString("ERROR: OVERFLOW\r\n"); // Notify the host that the
                                                // command buffer overflowed.
      } else if (rxIndex > 0 &&
                 !uartRxFault) // Otherwise process a nonempty command if
                               // reception is healthy.
      {
        // Terminate received string
        rxBuffer[rxIndex] =
            0; // Add the string terminator at the end of the received command.

        // Process complete command
        processCommand(); // Interpret the completed command.
      }

      // Reset receive buffer state
      rxIndex = 0; // Reset the command write index for the next message.
      rxOverflow =
          0; // Clear the overflow flag now that a newline was received.
    } else if (!rxOverflow) // Accept ordinary characters only while the command
                            // is valid.
    {
      // Reject embedded null characters
      if (ch == 0) // Reject embedded null characters inside the command.
      {
        rxOverflow = 1;         // Mark the current command as invalid.
        faultStop(3);           // Latch communication fault 3.
      } else if (rxIndex < 127) // Check that there is room for another
                                // character and the terminator.
      {
        rxBuffer[rxIndex] =
            ch;    // Append the received character to the command buffer.
        rxIndex++; // Advance the command write index.
      } else // Handle the case where no room remains in the command buffer.
      {
        rxOverflow = 1; // Mark the oversized command as invalid.

        // Stop on buffer overflow
        faultStop(3); // Stop motion and latch the communication fault.
      }
    }
  }
}

// Encoder delta with 16-bit wraparound; accumulated at every control tick.

long encoderDelta(
    unsigned int currentCount,
    unsigned int previousCount) // Calculate the signed change between two
                                // encoder counter readings.
{
  long delta; // Hold the signed count difference.
  delta =
      (long)(currentCount & 0xFFFF) - // Read the current 16-bit counter value
                                      // as a signed long for subtraction.
      (long)(previousCount &
             0xFFFF); // Subtract the previous 16-bit counter value.
  if (delta > 32767L)
    delta -= 65536L; // Correct the difference if the counter wrapped in the
                     // negative direction.
  if (delta < -32768L)
    delta += 65536L; // Correct the difference if the counter wrapped in the
                     // positive direction.
  return delta;      // Return the corrected signed count change.
}

// STRUCTURED PRODUCTION TELEMETRY
// TEL,ticks,token,pan,tilt,panPWM,tiltPWM,adc,estop,active,fault,armed,completed
// PWM is unsigned programmed compare duty, not measured motor speed.

char *telemetryNumber(
    char *out,
    long value) // Append a signed decimal number to an output string.
{
  char digits[10];         // Temporarily store decimal digits in reverse order.
  unsigned int count = 0;  // Count how many digits have been stored.
  unsigned long magnitude; // Hold the unsigned magnitude of the number.
  if (value < 0)           // Check if a minus sign is needed.
  {
    *out++ = '-'; // Write a minus sign and advance the output pointer.
    // Avoid overflow even for the most negative signed long.
    magnitude = (unsigned long)(-(value + 1L)) +
                1UL; // Convert the negative number to an unsigned magnitude
                     // without signed overflow.
  } else
    magnitude = (unsigned long)
        value; // Use the original value as the magnitude if it is nonnegative.
  do // Extract at least one decimal digit, even if the number is zero.
  {
    digits[count++] =
        (char)('0' + magnitude % 10UL); // Convert the last decimal digit to a
                                        // character and store it.
    magnitude /= 10UL; // Remove the digit that was just stored.
  } while (magnitude); // Repeat until no digits remain in the magnitude.
  while (count)
    *out++ = digits[--count]; // Copy the saved digits to the output in normal
                              // reading order.
  return out; // Return the pointer to the next free output position.
}

char *telemetryUnsigned(char *out,
                        unsigned long value) // Append an unsigned decimal
                                             // number to an output string.
{
  char digits[10];        // Temporarily store the digits in reverse order.
  unsigned int count = 0; // Count the stored digits.
  do {
    digits[count++] = (char)('0' + value % 10UL);
    value /= 10UL;
  } while (value); // Extract each decimal digit until the value is exhausted.
  while (count)
    *out++ =
        digits[--count]; // Write the digits to the output in the correct order.
  return out; // Return the next available position in the output buffer.
}

// Send encoder counts and motor status to the Python application every 200 ms.
void updateTelemetry() // Build and queue the periodic telemetry message.
{
  unsigned long now, token,
      done; // Hold the tick, reference token and completed command number.
  unsigned int pp, tp, adc; // Hold the pan PWM, tilt PWM and ADC values.
  unsigned short estop, active, fault,
      armed;         // Hold the emergency, activity, fault and arming states.
  long pan, tilt;    // Hold a snapshot of both signed encoder positions.
  char packet[160];  // Reserve space for the complete telemetry packet.
  char *out;         // Point to the next position in the packet.
  now = systemTicks; // Read the current control tick.
  if (now - lastTelemetryTick < TELEMETRY_TICKS || UART_TxFree() < 192U)
    return; // Skip this update if it is too early or the transmit queue lacks
            // space.
  lastTelemetryTick = now; // Record the time of this telemetry attempt.
  lockControl(); // Mask interrupts briefly to take a consistent control-state
                 // snapshot.
  pan = panPosition;
  tilt = tiltPosition;
  token =
      calibrationToken; // Copy both encoder positions and the reference token.
  done = completedSequence;
  armed = hostArmed;
  active = trackingActive; // Copy the completed sequence and current arming and
                           // activity flags.
  fault = faultCode;       // Copy the latched fault number.
  estop = emergencyStop || (GPIOB_IDR & 0x1000) ||
          (EXTI_PR & 0x1000); // Record whether the stop latch, input or pending
                              // interrupt is active.
  pp = TIM4_CCR1 / 10U;
  tp = TIM4_CCR2 / 10U;
  adc = latestADC; // Convert programmed PWM compare values to percentages and
                   // copy the ADC result.
  unlockControl(); // Restore interrupts before formatting the packet.
  out = packet;    // Start writing at the beginning of the packet buffer.
  *out++ = 'T';
  *out++ = 'E';
  *out++ = 'L';
  *out++ = ','; // Write the TEL prefix and its separator.
  out = telemetryUnsigned(out, now);
  *out++ = ','; // Append the control tick and a comma.
  out = telemetryNumber(out, token);
  *out++ = ','; // Append the reference token and a comma.
  out = telemetryNumber(out, pan);
  *out++ = ','; // Append the accumulated pan encoder count and a comma.
  out = telemetryNumber(out, tilt);
  *out++ = ','; // Append the accumulated tilt encoder count and a comma.
  out = telemetryNumber(out, pp);
  *out++ = ','; // Append the programmed pan PWM percentage and a comma.
  out = telemetryNumber(out, tp);
  *out++ = ','; // Append the programmed tilt PWM percentage and a comma.
  out = telemetryNumber(out, adc);
  *out++ = ','; // Append the latest ADC reading and a comma.
  out = telemetryNumber(out, estop);
  *out++ = ','; // Append the emergency-stop status and a comma.
  out = telemetryNumber(out, active);
  *out++ = ','; // Append the motor pulse activity flag and a comma.
  out = telemetryNumber(out, fault);
  *out++ = ','; // Append the fault number and a comma.
  out = telemetryNumber(out, armed);
  *out++ = ','; // Append the host arming flag and a comma.
  out = telemetryNumber(
      out, done); // Append the completed movement sequence as the last field.
  *out++ = '\r';
  *out++ = '\n';
  *out = 0; // Finish the line with carriage return, newline and a string
            // terminator.
  UART_SendString(
      packet); // Queue the complete telemetry packet for transmission.
}

#if ENABLE_TFT // Include display functions only when TFT support is enabled.
// Display only the information that is available on the STM32.
// Face detection and image error stay on the Python computer.
#define DISPLAY_ROWS 6  // Set the number of status rows on the display.
#define DISPLAY_COLS 12 // Set the number of character positions per value.
#define DISPLAY_X 130 // Set the horizontal starting point of the value column.
#define DISPLAY_Y 42  // Set the vertical starting point of the first row.
#define DISPLAY_ROW_HEIGHT 29 // Set the vertical distance between status rows.
#define DISPLAY_CHAR_WIDTH                                                     \
  15 // Set the horizontal spacing between character positions.

static char wanted[DISPLAY_ROWS]
                  [DISPLAY_COLS + 1]; // Store the latest text to be shown, with
                                      // room for string terminators.
static char shown[DISPLAY_ROWS][DISPLAY_COLS]; // Remember the characters
                                               // already drawn on the screen.
static unsigned int displayCursor =
    0; // Track the next display cell to check for a change.
static unsigned long displaySampleTick =
    0; // Remember when the display values were last sampled.
static unsigned long displayDrawTick =
    0; // Remember when a display character was last redrawn.

void displayValue(
    unsigned int row,
    char *value) // Prepare a fixed-width text value for a display row.
{
  unsigned int i = 0; // Start at the first character position in the row.
  while (i < DISPLAY_COLS && *value)
    wanted[row][i++] =
        *value++; // Copy the supplied text without exceeding the row width.
  while (i < DISPLAY_COLS)
    wanted[row][i++] =
        ' '; // Fill unused positions with spaces to erase older text.
  wanted[row][DISPLAY_COLS] = 0; // Terminate the row string.
}

void initializeDisplay() // Set up the onboard display and draw its fixed
                         // labels.
{
  unsigned int row,
      col; // Use row and column counters to initialize the display buffers.
  // Use the same ILI9341 8-bit initialization as the class TFT example.
  // Set the board's backlight switch to constant brightness.
  RCC_APB2ENR |= 0x00000040; // Enable the Port E clock for the TFT interface.
  TFT_Init_ILI9341_8bit(320, 240); // Initialize the ILI9341 display in 8-bit
                                   // mode with the chosen dimensions.
  TFT_Fill_Screen(CL_WHITE);       // Clear the screen to white.
  TFT_Set_Font(
      TFT_defaultFont, CL_NAVY,
      FO_HORIZONTAL); // Choose the navy horizontal font for the heading.
  TFT_Write_Text("VisionTrack", 12,
                 8);       // Draw the project name near the top of the screen.
  TFT_Set_Pen(CL_NAVY, 1); // Select a thin navy drawing pen.
  TFT_H_Line(10, 309, 31); // Draw a horizontal line below the heading.
  TFT_Set_Font(TFT_defaultFont, CL_BLACK,
               FO_HORIZONTAL); // Switch to black text for the status labels.
  TFT_Write_Text("State", 10, DISPLAY_Y); // Draw the motor state label.
  TFT_Write_Text("Pan count", 10,
                 DISPLAY_Y + 29); // Draw the pan encoder count label.
  TFT_Write_Text("Tilt count", 10,
                 DISPLAY_Y + 58); // Draw the tilt encoder count label.
  TFT_Write_Text("PWM P/T %", 10,
                 DISPLAY_Y + 87); // Draw the pan and tilt PWM percentage label.
  TFT_Write_Text("Fault", 10, DISPLAY_Y + 116); // Draw the fault number label.
  TFT_Write_Text("Stop input", 10,
                 DISPLAY_Y + 145); // Draw the emergency-stop input label.
  TFT_Set_Font(TFT_defaultFont, CL_NAVY,
               FO_HORIZONTAL); // Select navy text for the footer.
  TFT_Write_Text("STM32F107VC  |  UART", 10,
                 218); // Draw the MCU and UART footer.
  TFT_Set_Font(TFT_defaultFont, CL_BLACK,
               FO_HORIZONTAL); // Restore black text for the changing values.
  // Only the changing values are redrawn after startup.
  for (row = 0; row < DISPLAY_ROWS;
       row++) // Initialize each display row before live updates begin.
  {
    displayValue(row, ""); // Set the desired value for this row to blank.
    for (col = 0; col < DISPLAY_COLS; col++)
      shown[row][col] =
          ' '; // Mark every character in this row as already blank.
  }
  displayValue(0, "STOPPED"); // Set the initial motor status text to STOPPED.
}

void sampleDisplay() // Take a snapshot of the hardware status for display.
{
  long pan, tilt; // Hold the copied pan and tilt encoder positions.
  unsigned int pp, tp, fault, armed, active,
      estop;       // Hold copied PWM values and motor safety status flags.
  char number[24]; // Reserve a temporary buffer for formatted numbers.
  char *end;       // Point to the end of the formatted value.

  // Copy shared variables quickly, then release the interrupt masks.
  lockControl(); // Mask the control interrupts before copying shared variables.
  pan = panPosition;
  tilt = tiltPosition; // Copy both accumulated encoder positions.
  pp = TIM4_CCR1 / 10U;
  tp = TIM4_CCR2 / 10U; // Copy the programmed motor duty cycles as percentages.
  fault = faultCode;
  armed = hostArmed;
  active = trackingActive; // Copy the fault, arming and pulse activity flags.
  estop =
      emergencyStop || (GPIOB_IDR & 0x1000) ||
      (EXTI_PR & 0x1000); // Check the stop latch, input and pending interrupt.
  unlockControl(); // Restore interrupts before formatting the display text.

  if (estop)
    displayValue(0, "E-STOP"); // Show E-STOP if the emergency stop is active.
  else if (fault)
    displayValue(0, "FAULT"); // Otherwise show FAULT if a fault is latched.
  else if (active)
    displayValue(0, "MOVING"); // Otherwise show MOVING during a motor pulse.
  else if (armed)
    displayValue(
        0, "ARMED"); // Otherwise show ARMED if the host has permission to move.
  else
    displayValue(0,
                 "STOPPED"); // Show STOPPED if none of the other states apply.

  // Reuse the serial number formatter instead of another library.
  end = telemetryNumber(number, pan);
  *end = 0; // Format the signed pan count and terminate the string.
  displayValue(1, number); // Set the pan count row to the formatted value.
  end = telemetryNumber(number, tilt);
  *end = 0; // Format the signed tilt count and terminate the string.
  displayValue(2, number); // Set the tilt count row to the formatted value.
  end = telemetryUnsigned(number, pp);
  *end++ = '/'; // Format the pan PWM percentage and append a slash.
  end = telemetryUnsigned(end, tp);
  *end = 0; // Append the tilt PWM percentage and terminate the string.
  displayValue(3, number); // Set the PWM row to the combined value.
  end = telemetryUnsigned(number, fault);
  *end = 0; // Format the current fault number and terminate the string.
  displayValue(4, number); // Set the fault row to the formatted number.
  displayValue(5,
               estop ? "ACTIVE" : "CLEAR"); // Show whether the emergency-stop
                                            // input is active or clear.
}

void updateDisplay() // Update the display gradually without redrawing the whole
                     // screen.
{
  unsigned long now; // Hold the current control tick.
  unsigned int row, col, n, x,
      y; // Hold the display row, column, scan index and drawing coordinates.
  now = systemTicks; // Read the current system tick.
  if (now - displaySampleTick >=
      20UL) // Check whether it is time to sample new display values.
  {
    displaySampleTick = now; // Remember when the sample was taken.
    sampleDisplay();         // Prepare fresh values from the hardware status.
  }
  // Leave serial processing and motor interrupts time to run.
  if (now - displayDrawTick < 2UL || uartRxHead != uartRxTail)
    return; // Skip drawing if it is too soon or received UART data needs
            // attention.
  for (n = 0; n < DISPLAY_ROWS * DISPLAY_COLS;
       n++) // Search through the display cells for a changed character.
  {
    row = displayCursor /
          DISPLAY_COLS; // Find the row for the current display cursor.
    col = displayCursor %
          DISPLAY_COLS; // Find the column for the current display cursor.
    displayCursor++;    // Advance the cursor to the next cell.
    if (displayCursor >= DISPLAY_ROWS * DISPLAY_COLS)
      displayCursor =
          0; // Wrap back to the first cell when the scan reaches the end.
    if (wanted[row][col] !=
        shown[row][col]) // Check whether this character differs from what is
                         // already shown.
    {
      x = DISPLAY_X +
          col * DISPLAY_CHAR_WIDTH; // Calculate the horizontal drawing position
                                    // for this cell.
      y = DISPLAY_Y +
          row * DISPLAY_ROW_HEIGHT; // Calculate the vertical drawing position
                                    // for this row.
      TFT_Set_Pen(CL_WHITE,
                  1); // Select a white pen to erase the old character area.
      TFT_Set_Brush(
          1, CL_WHITE, 0, 0, CL_WHITE,
          CL_WHITE); // Choose a solid white brush for the character background.
      TFT_Rectangle(
          x, y, x + DISPLAY_CHAR_WIDTH - 1,
          y + 19); // Clear the old character area with a white rectangle.
      if (wanted[row][col] != ' ')
        TFT_Write_Char(
            wanted[row][col], x,
            y); // Draw the new character unless the position should be blank.
      shown[row][col] =
          wanted[row][col];  // Remember the character that is now displayed.
      displayDrawTick = now; // Record the time of this screen update.
      return; // Return after redrawing just one changed character.
    }
  }
}
#endif // End the conditional TFT implementation.

// Set up hardware once, then service serial communication and the display.
void main() // Initialize the board and run the main application loop.
{
  initializeGPIO();     // Configure the motor direction and enable pins first.
  initializePWM();      // Set up PWM with both motor duties initially zero.
  initializeEncoders(); // Configure the two hardware encoder counters.
  stopMotors();         // Make sure the motor outputs are off.
  GPIOD_CRL &= 0x0FFFFFFF; // Clear the old configuration for PD7.
  GPIOD_CRL |=
      0x30000000;     // Configure PD7 as a push-pull activity indicator output.
  GPIOD_BRR = 0x0080; // Set the indicator output low initially.
  initializeEmergencyStop(); // Configure the emergency-stop input and
                             // interrupt.
#if ENABLE_TFT         // Initialize the display only if TFT support is enabled.
  initializeDisplay(); // Draw the initial screen before accepting host
                       // commands.; Draw the initial screen before enabling
                       // host command reception.
#endif                 // End the conditional display startup section.
  initializeUART();    // Configure the serial connection to the computer.
  initializeADC();     // Initialize and calibrate the potentiometer ADC.
  initializeControlTimer();         // Start the periodic motor control timer.
  initializeUARTReceiveInterrupt(); // Enable UART receive interrupts after
                                    // hardware setup.
  UART_SendString("VisionTrack Ready\r\n"); // Queue a message telling Python
                                            // that the firmware is ready.
  while (
      1) // Keep servicing the peripherals for as long as the board is powered.
  {
    if (emergencyEvent) // Check whether an emergency-stop notification is
                        // pending.
    {
      emergencyEvent =
          0; // Clear the event flag before sending the notification.
      UART_SendString("SAFETY: EMERGENCY STOP\r\n"); // Queue the emergency-stop
                                                     // message for the host.
    }
    if (faultEvent) // Check whether a safety fault needs to be reported.
    {
      faultEvent =
          0; // Clear the notification flag, leaving the fault itself latched.
      if (faultCode ==
          5) // Check whether the fault was caused by missing encoder movement.
      {
        if (pulseTilt)
          UART_SendString(
              "SAFETY: FAULT 5; TILT NO ENCODER MOVEMENT\r\n"); // Report that
                                                                // the tilt
                                                                // motor failed
                                                                // to register
                                                                // movement.
        else
          UART_SendString(
              "SAFETY: FAULT 5; PAN NO ENCODER MOVEMENT\r\n"); // Otherwise
                                                               // report that
                                                               // the pan motor
                                                               // failed to
                                                               // register
                                                               // movement.
      } else
        UART_SendString(
            "SAFETY: LATCHED FAULT; EXPLICIT RESET REQUIRED\r\n"); // Report
                                                                   // other
                                                                   // latched
                                                                   // faults and
                                                                   // the need
                                                                   // for an
                                                                   // explicit
                                                                   // reset.
    }
    processUART(); // Read and process incoming host commands.
    // Nonblocking ADC sampling: motor safety never depends on EOC.
    if (ADC1_SR & 0x0002)
      latestADC =
          ADC1_DR &
          0x0FFF; // Read the completed ADC conversion if one is available.
    ADC1_CR2 |= 0x00500000; // Request the next ADC conversion using software
                            // triggering.
    updateTelemetry(); // Queue updated motor status and encoder telemetry when
                       // due.
    UART_ServiceTX();  // Send the next queued UART byte when the hardware is
                       // ready.
#if ENABLE_TFT       // Run the display refresh only if TFT support is enabled.
    updateDisplay(); // One changed character at a time; no drawing in an ISR.;
                     // Refresh one changed display character when possible.
#endif               // End the conditional display refresh section.
  }
}
