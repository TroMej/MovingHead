/*
  BluePill_1Axis_DMX_L293D_PWM.ino

  STM32F103C8T6 "Blue Pill" + L293D + one bipolar stepper.
  DMX channel 1 on PB11 maps 0..255 over configurable START..STOP.

  Microstepping method:
    - PB12..PB15 select the polarity of the two L293D bridges.
    - PB6 and PB7 drive the two L293D enable inputs with 20 kHz PWM.
    - A sine/cosine table approximates the two phase-current commands.

  IMPORTANT: The L293D has no winding-current measurement. This is open-loop
  voltage PWM, not regulated chopper current control. CURRENT and HOLD are duty
  limits, not calibrated current values. Start at low duty and verify winding
  current and L293D temperature on real hardware.

  Target core: STM32duino, Generic STM32F1 / Blue Pill F103C8.
*/

#include <Arduino.h>
#include <math.h>
#include <string.h>
#include <strings.h>
#include <stdlib.h>

#define CONTROL_SERIAL Serial1

// ------------------------------ Pin allocation ------------------------------
// USART1 serial control/programming: PA9 TX, PA10 RX
// USART3 DMX receive:              PB11 RX (PB10 TX is unused)
// TIM4 hardware PWM:               PB6 CH1, PB7 CH2
// L293D bridge inputs:             PB12..PB15
static constexpr uint32_t PWM_ENABLE_A_PIN = PB6;
static constexpr uint32_t PWM_ENABLE_B_PIN = PB7;
static constexpr uint32_t DMX_RX_PIN        = PB11;
static constexpr uint32_t A_IN1_PIN         = PB12;
static constexpr uint32_t A_IN2_PIN         = PB13;
static constexpr uint32_t B_IN1_PIN         = PB14;
static constexpr uint32_t B_IN2_PIN         = PB15;

// ------------------------------- Timing -------------------------------------
static constexpr uint32_t CONTROL_BAUD       = 115200;
static constexpr uint32_t DMX_BAUD           = 250000;
static constexpr uint32_t PWM_FREQUENCY_HZ   = 20000;
static constexpr uint32_t MOTION_TICK_HZ     = 20000;
static constexpr uint32_t Q16_ONE            = 65536UL;
static constexpr uint8_t  MAX_MICROSTEP      = 32;
static constexpr uint16_t MAX_TABLE_ENTRIES  = 4 * MAX_MICROSTEP;
static constexpr float    TWO_PI_F           = 6.2831853071795864769f;

// ------------------------- User-adjustable settings -------------------------
static int32_t rangeStartFullSteps = 0;
static int32_t rangeStopFullSteps  = 200;
static float accelerationFullSteps = 400.0f;   // full steps/s^2
static float decelerationFullSteps = 400.0f;   // full steps/s^2
static float minimumSpeedFullSteps = 5.0f;     // full steps/s
static float maximumSpeedFullSteps = 250.0f;   // full steps/s
static volatile uint8_t runDutyPercent  = 70;   // open-loop PWM amplitude
static volatile uint8_t holdDutyPercent = 25;
static uint32_t dmxTimeoutMs             = 1000;
static bool dmxControlEnabled            = true;
static volatile bool driverEnabled       = true;

// ----------------------------- Motion state ---------------------------------
static volatile int32_t currentMicrostepPosition = 0;
static volatile int32_t targetMicrostepPosition  = 0;
static volatile int32_t commandedRateQ16         = 0;
static volatile uint16_t electricalIndex         = 0;
static volatile uint8_t microstepResolution      = 8;
static volatile bool targetReachedInIsr          = true;
static volatile uint32_t phaseAccumulatorQ16      = 0;
static float signedVelocityFullSteps              = 0.0f;

// Table entries are PWM timer counts at 100% amplitude.
static uint16_t phaseAMagnitude[MAX_TABLE_ENTRIES];
static uint16_t phaseBMagnitude[MAX_TABLE_ENTRIES];
static int8_t phaseASign[MAX_TABLE_ENTRIES];
static int8_t phaseBSign[MAX_TABLE_ENTRIES];
static uint16_t phaseTableLength = 32;
static uint16_t pwmTop = 3599;

// ------------------------------- DMX state -----------------------------------
static volatile bool dmxReceivingSlots   = false;
static volatile uint16_t dmxSlotNumber   = 0;
static volatile uint8_t dmxChannel1Value = 0;
static volatile uint32_t dmxFrameCounter = 0;
static uint32_t processedDmxFrameCounter = 0;
static uint32_t lastValidDmxMillis       = 0;
static bool dmxSignalValid               = false;
static bool dmxTimeoutWasApplied         = false;

// ---------------------------- Serial parser ---------------------------------
static char commandLine[96];
static uint8_t commandLength = 0;

// --------------------------- Low-level helpers -------------------------------
static inline uint32_t apb1TimerClockHz()
{
  const uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();
  const uint32_t hclk  = HAL_RCC_GetHCLKFreq();
  return (pclk1 == hclk) ? pclk1 : (pclk1 * 2UL);
}

static inline int32_t positiveModulo(int32_t value, int32_t modulus)
{
  int32_t result = value % modulus;
  return (result < 0) ? result + modulus : result;
}

static inline void setBridgePolarities(int8_t aSign, int8_t bSign)
{
  uint32_t setMask = 0;
  uint32_t resetMask = 0;

  if (aSign >= 0) {
    setMask   |= (1UL << 12); // A_IN1 high
    resetMask |= (1UL << 13); // A_IN2 low
  } else {
    resetMask |= (1UL << 12);
    setMask   |= (1UL << 13);
  }

  if (bSign >= 0) {
    setMask   |= (1UL << 14); // B_IN1 high
    resetMask |= (1UL << 15); // B_IN2 low
  } else {
    resetMask |= (1UL << 14);
    setMask   |= (1UL << 15);
  }

  GPIOB->BSRR = setMask | (resetMask << 16);
}

static inline void setPwmDutyCounts(uint16_t dutyA, uint16_t dutyB)
{
  TIM4->CCR1 = dutyA;
  TIM4->CCR2 = dutyB;
}

static inline void applyElectricalState(uint8_t powerPercent)
{
  if (!driverEnabled || powerPercent == 0) {
    setPwmDutyCounts(0, 0);
    return;
  }

  const uint16_t index = electricalIndex;
  setBridgePolarities(phaseASign[index], phaseBSign[index]);

  const uint16_t dutyA = (uint16_t)(((uint32_t)phaseAMagnitude[index] * powerPercent + 50UL) / 100UL);
  const uint16_t dutyB = (uint16_t)(((uint32_t)phaseBMagnitude[index] * powerPercent + 50UL) / 100UL);
  setPwmDutyCounts(dutyA, dutyB);
}

static void rebuildPhaseTable(uint8_t resolution)
{
  const uint16_t length = 4U * resolution;
  for (uint16_t i = 0; i < length; ++i) {
    // Half-microstep offset makes MICROSTEP 1 a two-phase-on full-step sequence.
    const float theta = TWO_PI_F * ((float)i + 0.5f) / (float)length;
    const float a = cosf(theta);
    const float b = sinf(theta);

    phaseASign[i] = (a >= 0.0f) ? 1 : -1;
    phaseBSign[i] = (b >= 0.0f) ? 1 : -1;
    phaseAMagnitude[i] = (uint16_t)lroundf(fabsf(a) * (float)pwmTop);
    phaseBMagnitude[i] = (uint16_t)lroundf(fabsf(b) * (float)pwmTop);
  }
  phaseTableLength = length;
}

static void configurePwmTimer4()
{
  RCC->APB2ENR |= RCC_APB2ENR_IOPBEN;
  RCC->APB1ENR |= RCC_APB1ENR_TIM4EN;

  // PB6 and PB7: alternate-function push-pull, 50 MHz output mode.
  GPIOB->CRL &= ~((0xFUL << 24) | (0xFUL << 28));
  GPIOB->CRL |=  ((0xBUL << 24) | (0xBUL << 28));

  const uint32_t timerClock = apb1TimerClockHz();
  uint32_t periodCounts = timerClock / PWM_FREQUENCY_HZ;
  if (periodCounts < 2) periodCounts = 2;
  if (periodCounts > 65536UL) periodCounts = 65536UL;
  pwmTop = (uint16_t)(periodCounts - 1UL);

  TIM4->CR1 = 0;
  TIM4->PSC = 0;
  TIM4->ARR = pwmTop;
  TIM4->CCR1 = 0;
  TIM4->CCR2 = 0;

  // PWM mode 1 plus preload on CH1 and CH2.
  TIM4->CCMR1 = (6UL << 4) | TIM_CCMR1_OC1PE |
                (6UL << 12) | TIM_CCMR1_OC2PE;
  TIM4->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E;
  TIM4->EGR = TIM_EGR_UG;
  TIM4->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
}

static void configureMotionTimer2()
{
  RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;

  const uint32_t timerClock = apb1TimerClockHz();
  uint32_t periodCounts = timerClock / MOTION_TICK_HZ;
  if (periodCounts < 2) periodCounts = 2;

  // TIM2 is 32-bit on STM32F103; no prescaler is needed at 20 kHz.
  TIM2->CR1 = 0;
  TIM2->PSC = 0;
  TIM2->ARR = periodCounts - 1UL;
  TIM2->CNT = 0;
  TIM2->EGR = TIM_EGR_UG;
  TIM2->SR = 0;
  TIM2->DIER = TIM_DIER_UIE;

  NVIC_SetPriority(TIM2_IRQn, 1);
  NVIC_EnableIRQ(TIM2_IRQn);
  TIM2->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
}

static void configureDmxUsart3()
{
  RCC->APB2ENR |= RCC_APB2ENR_IOPBEN;
  RCC->APB1ENR |= RCC_APB1ENR_USART3EN;

  // PB11: floating input. The external RS-485 receiver drives this pin.
  GPIOB->CRH &= ~(0xFUL << 12);
  GPIOB->CRH |=  (0x4UL << 12);

  USART3->CR1 = 0;
  USART3->CR2 = 0;
  USART3->CR3 = 0;
  USART3->BRR = (HAL_RCC_GetPCLK1Freq() + (DMX_BAUD / 2UL)) / DMX_BAUD;
  USART3->CR2 = USART_CR2_STOP_1; // STOP=10: two stop bits.
  USART3->CR3 = USART_CR3_EIE;
  USART3->CR1 = USART_CR1_RE | USART_CR1_RXNEIE | USART_CR1_UE;

  // DMX byte service has priority over the motion tick.
  NVIC_SetPriority(USART3_IRQn, 0);
  NVIC_EnableIRQ(USART3_IRQn);
}

// ------------------------------ Interrupts -----------------------------------
extern "C" void TIM2_IRQHandler(void)
{
  if ((TIM2->SR & TIM_SR_UIF) == 0) return;
  TIM2->SR &= ~TIM_SR_UIF;

  const int32_t signedRate = commandedRateQ16;
  if (signedRate == 0 || !driverEnabled) return;

  const uint32_t increment = (signedRate > 0)
                           ? (uint32_t)signedRate
                           : (uint32_t)(-signedRate);
  phaseAccumulatorQ16 += increment;
  if (phaseAccumulatorQ16 < Q16_ONE) return;
  phaseAccumulatorQ16 -= Q16_ONE;

  const int32_t direction = (signedRate > 0) ? 1 : -1;
  const int32_t position = currentMicrostepPosition;
  const int32_t target = targetMicrostepPosition;

  if ((direction > 0 && position >= target) ||
      (direction < 0 && position <= target)) {
    commandedRateQ16 = 0;
    targetReachedInIsr = true;
    applyElectricalState(holdDutyPercent);
    return;
  }

  currentMicrostepPosition = position + direction;
  if (direction > 0) {
    ++electricalIndex;
    if (electricalIndex >= phaseTableLength) electricalIndex = 0;
  } else {
    if (electricalIndex == 0) electricalIndex = phaseTableLength;
    --electricalIndex;
  }

  const bool reached = (currentMicrostepPosition == targetMicrostepPosition);
  applyElectricalState(reached ? holdDutyPercent : runDutyPercent);
  if (reached) {
    commandedRateQ16 = 0;
    targetReachedInIsr = true;
  }
}

extern "C" void USART3_IRQHandler(void)
{
  const uint32_t status = USART3->SR;
  const uint8_t data = (uint8_t)USART3->DR; // Reading SR then DR clears errors.

  if (status & USART_SR_FE) {
    // A DMX break appears as a framing error. The next byte is the start code.
    dmxReceivingSlots = true;
    dmxSlotNumber = 0;
    return;
  }

  if (status & (USART_SR_ORE | USART_SR_NE | USART_SR_PE)) {
    dmxReceivingSlots = false;
    return;
  }

  if ((status & USART_SR_RXNE) == 0 || !dmxReceivingSlots) return;

  if (dmxSlotNumber == 0) {
    if (data == 0) {
      dmxSlotNumber = 1; // Standard DMX start code accepted.
    } else {
      dmxReceivingSlots = false;
    }
    return;
  }

  if (dmxSlotNumber == 1) {
    dmxChannel1Value = data;
    ++dmxFrameCounter;
  }

  ++dmxSlotNumber;
  if (dmxSlotNumber > 512) dmxReceivingSlots = false;
}

// ---------------------------- Motion control --------------------------------
static int32_t clampFullStepPosition(int32_t requested)
{
  const int32_t low  = min(rangeStartFullSteps, rangeStopFullSteps);
  const int32_t high = max(rangeStartFullSteps, rangeStopFullSteps);
  return constrain(requested, low, high);
}

static void setTargetFullSteps(int32_t requested)
{
  const int32_t clamped = clampFullStepPosition(requested);
  noInterrupts();
  targetMicrostepPosition = clamped * (int32_t)microstepResolution;
  targetReachedInIsr = (targetMicrostepPosition == currentMicrostepPosition);
  interrupts();
}

static void freezeAtCurrentPosition()
{
  noInterrupts();
  targetMicrostepPosition = currentMicrostepPosition;
  commandedRateQ16 = 0;
  targetReachedInIsr = true;
  interrupts();
  signedVelocityFullSteps = 0.0f;
  applyElectricalState(holdDutyPercent);
}

static void zeroPosition()
{
  noInterrupts();
  currentMicrostepPosition = 0;
  targetMicrostepPosition = 0;
  commandedRateQ16 = 0;
  electricalIndex = 0;
  phaseAccumulatorQ16 = 0;
  targetReachedInIsr = true;
  interrupts();
  signedVelocityFullSteps = 0.0f;
  applyElectricalState(holdDutyPercent);
}

static bool motionIsStopped()
{
  return commandedRateQ16 == 0 &&
         currentMicrostepPosition == targetMicrostepPosition &&
         fabsf(signedVelocityFullSteps) < 0.01f;
}

static bool changeMicrostepResolution(uint8_t newResolution)
{
  if (!(newResolution == 1 || newResolution == 2 || newResolution == 4 ||
        newResolution == 8 || newResolution == 16 || newResolution == 32)) {
    return false;
  }
  if (!motionIsStopped()) return false;

  const uint8_t oldResolution = microstepResolution;
  const int32_t oldPosition = currentMicrostepPosition;

  NVIC_DisableIRQ(TIM2_IRQn);
  microstepResolution = newResolution;
  rebuildPhaseTable(newResolution);

  const int32_t newPosition = (int32_t)lroundf(
      (float)oldPosition * (float)newResolution / (float)oldResolution);
  currentMicrostepPosition = newPosition;
  targetMicrostepPosition = newPosition;
  electricalIndex = (uint16_t)positiveModulo(newPosition, phaseTableLength);
  phaseAccumulatorQ16 = 0;
  commandedRateQ16 = 0;
  NVIC_EnableIRQ(TIM2_IRQn);

  applyElectricalState(holdDutyPercent);
  return true;
}

static void serviceMotionPlanner()
{
  static uint32_t previousMicros = 0;
  const uint32_t now = micros();
  if ((uint32_t)(now - previousMicros) < 1000UL) return;

  float dt = (previousMicros == 0) ? 0.001f : (float)(now - previousMicros) * 1.0e-6f;
  previousMicros = now;
  if (dt > 0.020f) dt = 0.020f;

  if (!driverEnabled) {
    signedVelocityFullSteps = 0.0f;
    commandedRateQ16 = 0;
    return;
  }

  const int32_t position = currentMicrostepPosition;
  const int32_t target = targetMicrostepPosition;
  const int32_t distanceMicrosteps = target - position;

  if (distanceMicrosteps == 0) {
    signedVelocityFullSteps = 0.0f;
    commandedRateQ16 = 0;
    if (targetReachedInIsr) applyElectricalState(holdDutyPercent);
    return;
  }

  const int8_t desiredDirection = (distanceMicrosteps > 0) ? 1 : -1;
  float speed = fabsf(signedVelocityFullSteps);
  const int8_t velocityDirection = (signedVelocityFullSteps > 0.0f) ? 1 :
                                   (signedVelocityFullSteps < 0.0f) ? -1 : 0;

  if (velocityDirection != 0 && velocityDirection != desiredDirection) {
    speed -= decelerationFullSteps * dt;
    if (speed <= 0.0f) {
      speed = 0.0f;
      signedVelocityFullSteps = 0.0f;
    } else {
      signedVelocityFullSteps = (float)velocityDirection * speed;
    }
  } else {
    const float distanceFullSteps = fabsf((float)distanceMicrosteps) /
                                    (float)microstepResolution;
    const float stoppingDistance = (speed * speed) /
                                   (2.0f * max(decelerationFullSteps, 0.01f));

    if (distanceFullSteps <= stoppingDistance) {
      speed -= decelerationFullSteps * dt;
    } else {
      speed += accelerationFullSteps * dt;
    }

    speed = constrain(speed, 0.0f, maximumSpeedFullSteps);
    if (speed < minimumSpeedFullSteps) speed = minimumSpeedFullSteps;
    signedVelocityFullSteps = (float)desiredDirection * speed;
  }

  // If reversal deceleration has reached zero, start the opposite direction on
  // the next planner pass.
  if (signedVelocityFullSteps == 0.0f) {
    commandedRateQ16 = 0;
    return;
  }

  float microstepsPerSecond = fabsf(signedVelocityFullSteps) *
                              (float)microstepResolution;
  const float maximumRepresentableRate = (float)MOTION_TICK_HZ * 0.90f;
  if (microstepsPerSecond > maximumRepresentableRate) {
    microstepsPerSecond = maximumRepresentableRate;
  }

  int32_t rateQ16 = (int32_t)lroundf(
      microstepsPerSecond * (float)Q16_ONE / (float)MOTION_TICK_HZ);
  if (rateQ16 < 1) rateQ16 = 1;
  commandedRateQ16 = (signedVelocityFullSteps > 0.0f) ? rateQ16 : -rateQ16;
  targetReachedInIsr = false;
}

// ------------------------------- DMX logic -----------------------------------
static int32_t mapDmxToFullSteps(uint8_t value)
{
  const int64_t span = (int64_t)rangeStopFullSteps - (int64_t)rangeStartFullSteps;
  return rangeStartFullSteps + (int32_t)((span * value + (span >= 0 ? 127 : -127)) / 255);
}

static void serviceDmx()
{
  uint32_t frame;
  uint8_t value;
  noInterrupts();
  frame = dmxFrameCounter;
  value = dmxChannel1Value;
  interrupts();

  if (frame != processedDmxFrameCounter) {
    processedDmxFrameCounter = frame;
    lastValidDmxMillis = millis();
    dmxSignalValid = true;
    dmxTimeoutWasApplied = false;
    if (dmxControlEnabled) setTargetFullSteps(mapDmxToFullSteps(value));
  }

  if (dmxControlEnabled && dmxSignalValid && !dmxTimeoutWasApplied &&
      (uint32_t)(millis() - lastValidDmxMillis) > dmxTimeoutMs) {
    freezeAtCurrentPosition();
    dmxSignalValid = false;
    dmxTimeoutWasApplied = true;
  }
}

// ---------------------------- Serial commands -------------------------------
static void printStatus()
{
  noInterrupts();
  const int32_t position = currentMicrostepPosition;
  const int32_t target = targetMicrostepPosition;
  const uint8_t resolution = microstepResolution;
  const uint8_t dmxValue = dmxChannel1Value;
  interrupts();

  CONTROL_SERIAL.println(F("--- STATUS ---"));
  CONTROL_SERIAL.print(F("POSITION="));
  CONTROL_SERIAL.println((float)position / resolution, 3);
  CONTROL_SERIAL.print(F("TARGET="));
  CONTROL_SERIAL.println((float)target / resolution, 3);
  CONTROL_SERIAL.print(F("START=")); CONTROL_SERIAL.println(rangeStartFullSteps);
  CONTROL_SERIAL.print(F("STOP=")); CONTROL_SERIAL.println(rangeStopFullSteps);
  CONTROL_SERIAL.print(F("ACC=")); CONTROL_SERIAL.println(accelerationFullSteps, 2);
  CONTROL_SERIAL.print(F("DEC=")); CONTROL_SERIAL.println(decelerationFullSteps, 2);
  CONTROL_SERIAL.print(F("MINSPEED=")); CONTROL_SERIAL.println(minimumSpeedFullSteps, 2);
  CONTROL_SERIAL.print(F("MAXSPEED=")); CONTROL_SERIAL.println(maximumSpeedFullSteps, 2);
  CONTROL_SERIAL.print(F("MICROSTEP=")); CONTROL_SERIAL.println(resolution);
  CONTROL_SERIAL.print(F("CURRENT=")); CONTROL_SERIAL.println(runDutyPercent);
  CONTROL_SERIAL.print(F("HOLD=")); CONTROL_SERIAL.println(holdDutyPercent);
  CONTROL_SERIAL.print(F("DMX=")); CONTROL_SERIAL.println(dmxControlEnabled ? F("ON") : F("OFF"));
  CONTROL_SERIAL.print(F("DMX1=")); CONTROL_SERIAL.println(dmxValue);
  CONTROL_SERIAL.print(F("DMX_SIGNAL=")); CONTROL_SERIAL.println(dmxSignalValid ? F("VALID") : F("LOST/NOT SEEN"));
  CONTROL_SERIAL.print(F("ENABLE=")); CONTROL_SERIAL.println(driverEnabled ? 1 : 0);
  CONTROL_SERIAL.print(F("PWM_HZ=")); CONTROL_SERIAL.println(PWM_FREQUENCY_HZ);

  const float requestedMicrostepRate = maximumSpeedFullSteps * resolution;
  const float rateLimit = (float)MOTION_TICK_HZ * 0.90f;
  if (requestedMicrostepRate > rateLimit) {
    CONTROL_SERIAL.println(F("WARNING: MAXSPEED*MICROSTEP exceeds the step-generator limit and will be capped."));
  }
}

static void printHelp()
{
  CONTROL_SERIAL.println(F("Commands:"));
  CONTROL_SERIAL.println(F("  STATUS"));
  CONTROL_SERIAL.println(F("  START <full-steps>"));
  CONTROL_SERIAL.println(F("  STOP <full-steps>"));
  CONTROL_SERIAL.println(F("  POS <full-steps>       (manual target; use DMX OFF first)"));
  CONTROL_SERIAL.println(F("  ZERO                   (only while stopped)"));
  CONTROL_SERIAL.println(F("  ACC <full-steps/s^2>"));
  CONTROL_SERIAL.println(F("  DEC <full-steps/s^2>"));
  CONTROL_SERIAL.println(F("  MINSPEED <full-steps/s>"));
  CONTROL_SERIAL.println(F("  MAXSPEED <full-steps/s>"));
  CONTROL_SERIAL.println(F("  MICROSTEP <1|2|4|8|16|32>  (only while stopped)"));
  CONTROL_SERIAL.println(F("  CURRENT <0..100>       (run PWM duty limit)"));
  CONTROL_SERIAL.println(F("  HOLD <0..100>          (stationary PWM duty limit)"));
  CONTROL_SERIAL.println(F("  DMX <ON|OFF>"));
  CONTROL_SERIAL.println(F("  TIMEOUT <milliseconds>"));
  CONTROL_SERIAL.println(F("  ENABLE <0|1>"));
  CONTROL_SERIAL.println(F("  HELP"));
}

static char *nextToken()
{
  return strtok(nullptr, " \t");
}

static bool parseLongToken(char *token, int32_t &value)
{
  if (!token) return false;
  char *end = nullptr;
  const long parsed = strtol(token, &end, 10);
  if (*token == '\0' || (end && *end != '\0')) return false;
  value = (int32_t)parsed;
  return true;
}

static bool parseFloatToken(char *token, float &value)
{
  if (!token) return false;
  char *end = nullptr;
  const float parsed = strtof(token, &end);
  if (*token == '\0' || (end && *end != '\0') || !isfinite(parsed)) return false;
  value = parsed;
  return true;
}

static void processCommand(char *line)
{
  char *command = strtok(line, " \t");
  if (!command) return;

  if (!strcasecmp(command, "HELP")) {
    printHelp();
  } else if (!strcasecmp(command, "STATUS")) {
    printStatus();
  } else if (!strcasecmp(command, "START")) {
    int32_t value;
    if (!parseLongToken(nextToken(), value)) goto badArgument;
    rangeStartFullSteps = value;
    setTargetFullSteps(mapDmxToFullSteps(dmxChannel1Value));
    CONTROL_SERIAL.println(F("OK"));
  } else if (!strcasecmp(command, "STOP")) {
    int32_t value;
    if (!parseLongToken(nextToken(), value)) goto badArgument;
    rangeStopFullSteps = value;
    setTargetFullSteps(mapDmxToFullSteps(dmxChannel1Value));
    CONTROL_SERIAL.println(F("OK"));
  } else if (!strcasecmp(command, "POS")) {
    int32_t value;
    if (!parseLongToken(nextToken(), value)) goto badArgument;
    setTargetFullSteps(value);
    CONTROL_SERIAL.println(F("OK"));
  } else if (!strcasecmp(command, "ZERO")) {
    if (!motionIsStopped()) {
      CONTROL_SERIAL.println(F("ERR stop the motor before ZERO"));
    } else {
      zeroPosition();
      CONTROL_SERIAL.println(F("OK"));
    }
  } else if (!strcasecmp(command, "ACC")) {
    float value;
    if (!parseFloatToken(nextToken(), value) || value <= 0.0f) goto badArgument;
    accelerationFullSteps = value;
    CONTROL_SERIAL.println(F("OK"));
  } else if (!strcasecmp(command, "DEC")) {
    float value;
    if (!parseFloatToken(nextToken(), value) || value <= 0.0f) goto badArgument;
    decelerationFullSteps = value;
    CONTROL_SERIAL.println(F("OK"));
  } else if (!strcasecmp(command, "MINSPEED")) {
    float value;
    if (!parseFloatToken(nextToken(), value) || value < 0.0f || value > maximumSpeedFullSteps) goto badArgument;
    minimumSpeedFullSteps = value;
    CONTROL_SERIAL.println(F("OK"));
  } else if (!strcasecmp(command, "MAXSPEED")) {
    float value;
    if (!parseFloatToken(nextToken(), value) || value <= 0.0f || value < minimumSpeedFullSteps) goto badArgument;
    maximumSpeedFullSteps = value;
    CONTROL_SERIAL.println(F("OK"));
  } else if (!strcasecmp(command, "MICROSTEP")) {
    int32_t value;
    if (!parseLongToken(nextToken(), value)) goto badArgument;
    if (!motionIsStopped()) {
      CONTROL_SERIAL.println(F("ERR MICROSTEP requires a stopped motor"));
    } else if (!changeMicrostepResolution((uint8_t)value)) {
      CONTROL_SERIAL.println(F("ERR use 1, 2, 4, 8, 16 or 32"));
    } else {
      CONTROL_SERIAL.println(F("OK"));
    }
  } else if (!strcasecmp(command, "CURRENT")) {
    int32_t value;
    if (!parseLongToken(nextToken(), value) || value < 0 || value > 100) goto badArgument;
    runDutyPercent = (uint8_t)value;
    applyElectricalState(motionIsStopped() ? holdDutyPercent : runDutyPercent);
    CONTROL_SERIAL.println(F("OK"));
  } else if (!strcasecmp(command, "HOLD")) {
    int32_t value;
    if (!parseLongToken(nextToken(), value) || value < 0 || value > 100) goto badArgument;
    holdDutyPercent = (uint8_t)value;
    if (motionIsStopped()) applyElectricalState(holdDutyPercent);
    CONTROL_SERIAL.println(F("OK"));
  } else if (!strcasecmp(command, "DMX")) {
    char *value = nextToken();
    if (!value) goto badArgument;
    if (!strcasecmp(value, "ON")) {
      dmxControlEnabled = true;
      CONTROL_SERIAL.println(F("OK"));
    } else if (!strcasecmp(value, "OFF")) {
      dmxControlEnabled = false;
      freezeAtCurrentPosition();
      CONTROL_SERIAL.println(F("OK"));
    } else goto badArgument;
  } else if (!strcasecmp(command, "TIMEOUT")) {
    int32_t value;
    if (!parseLongToken(nextToken(), value) || value < 100 || value > 60000) goto badArgument;
    dmxTimeoutMs = (uint32_t)value;
    CONTROL_SERIAL.println(F("OK"));
  } else if (!strcasecmp(command, "ENABLE")) {
    int32_t value;
    if (!parseLongToken(nextToken(), value) || (value != 0 && value != 1)) goto badArgument;
    if (value == 0) {
      freezeAtCurrentPosition();
      driverEnabled = false;
      setPwmDutyCounts(0, 0);
    } else {
      driverEnabled = true;
      applyElectricalState(holdDutyPercent);
    }
    CONTROL_SERIAL.println(F("OK"));
  } else {
    CONTROL_SERIAL.println(F("ERR unknown command; type HELP"));
  }
  return;

badArgument:
  CONTROL_SERIAL.println(F("ERR invalid or missing argument"));
}

static void serviceSerial()
{
  while (CONTROL_SERIAL.available()) {
    const char c = (char)CONTROL_SERIAL.read();
    if (c == '\r') continue;
    if (c == '\n') {
      commandLine[commandLength] = '\0';
      processCommand(commandLine);
      commandLength = 0;
    } else if (commandLength < sizeof(commandLine) - 1) {
      commandLine[commandLength++] = c;
    } else {
      commandLength = 0;
      CONTROL_SERIAL.println(F("ERR line too long"));
    }
  }
}

// -------------------------------- Arduino ------------------------------------
void setup()
{
  CONTROL_SERIAL.begin(CONTROL_BAUD);

  pinMode(A_IN1_PIN, OUTPUT);
  pinMode(A_IN2_PIN, OUTPUT);
  pinMode(B_IN1_PIN, OUTPUT);
  pinMode(B_IN2_PIN, OUTPUT);
  digitalWrite(A_IN1_PIN, LOW);
  digitalWrite(A_IN2_PIN, LOW);
  digitalWrite(B_IN1_PIN, LOW);
  digitalWrite(B_IN2_PIN, LOW);

  configurePwmTimer4();
  rebuildPhaseTable(microstepResolution);
  electricalIndex = 0;
  applyElectricalState(holdDutyPercent);
  configureDmxUsart3();
  configureMotionTimer2();

  delay(20);
  CONTROL_SERIAL.println();
  CONTROL_SERIAL.println(F("Blue Pill DMX L293D PWM microstep test"));
  CONTROL_SERIAL.println(F("WARNING: open-loop voltage PWM; verify winding current and temperature."));
  printHelp();
  printStatus();
}

void loop()
{
  serviceSerial();
  serviceDmx();
  serviceMotionPlanner();
}
