/*
 * BluePill_1Axis_DMX_A4988.ino
 *
 * One-axis STM32F103C8 "Blue Pill" test controller for a Pololu-style
 * A4988 STEP/DIR microstepping driver using the official STM32duino core.
 *
 * Retained features:
 *   - DMX512 channel 1 on PB11 maps 0..255 to configurable START..STOP.
 *   - Absolute position, controlled reversal, MIN/MAX speed, ACC and DEC.
 *   - Manual ZERO, immediate STOP, ENABLE/DISABLE and STATUS commands.
 *   - Priority 50 kHz timer; serial parsing remains in loop().
 *
 * A4988 additions:
 *   - STEP PB12, DIR PB13, active-low ENABLE PB14.
 *   - MS1 PB15, MS2 PB0, MS3 PB1.
 *   - MICROSTEP 1|2|4|8|16 may be changed by serial while stopped.
 *   - Serial positions and speeds stay in full-step units. Internally the
 *     position grid is 1/16 full step so changing resolution keeps the same
 *     physical scale. Coarser modes quantize targets to a reachable grid.
 *
 * IMPORTANT:
 *   - The A4988 drives a bipolar motor. For a 6-wire unipolar motor, use the
 *     two outer ends of each phase and leave both centre taps unconnected.
 *   - Set the A4988 current limit before testing. Put at least 47 uF across
 *     VMOT/GND close to the carrier and never connect/disconnect a live motor.
 *   - Tie RESET to SLEEP and pull them high if they are not MCU-controlled.
 */

#include <Arduino.h>
#include <HardwareTimer.h>
#include <ctype.h>
#include <errno.h>
#include <limits.h>
#include <stdlib.h>
#include <string.h>

/* ----------------------------- User settings ----------------------------- */

/* USART1: PA9=TX, PA10=RX. This can share the pins used by the STM32 ROM
 * serial bootloader; the bootloader is not active while this sketch runs. */
#define COMMAND_PORT Serial1
#define COMMAND_BAUD 115200

static const uint32_t DMX_BAUD = 250000U;
static const uint32_t STEP_TICK_HZ = 50000U;   /* 20 us; also polls DMX RX. */
static const uint32_t MOTION_TICK_HZ = 1000U;
static const uint32_t MOTION_DIVIDER = STEP_TICK_HZ / MOTION_TICK_HZ;
static const uint32_t Q16_ONE = 65536U;
static const uint32_t STEP_PHASE_THRESHOLD_Q16 = STEP_TICK_HZ * Q16_ONE;

/* User-facing motion units are full steps. Internally one unit is 1/16 step. */
static const int32_t POSITION_UNITS_PER_FULL_STEP = 16;
static const int32_t SYSTEM_POSITION_LIMIT_STEPS = 100000000L;
static const int32_t SYSTEM_POSITION_LIMIT_UNITS =
  SYSTEM_POSITION_LIMIT_STEPS * POSITION_UNITS_PER_FULL_STEP;

/* The 50 kHz service guarantees one 20 us high tick and one 20 us low tick.
 * A conservative 20 kSTEP/s pulse cap leaves margin below the 25 kSTEP/s
 * theoretical maximum. Effective full-step speed is capped by resolution:
 * 1/16 -> 1250 full steps/s, 1/8 or coarser -> up to 2000 full steps/s. */
static const uint32_t SYSTEM_MAX_FULL_STEP_RATE = 2000U;
static const uint32_t SYSTEM_MAX_PULSE_RATE = 20000U;
static const uint32_t SYSTEM_MAX_ACCELERATION = 100000U;
static_assert(SYSTEM_MAX_PULSE_RATE < (STEP_TICK_HZ / 2U),
              "Pulse rate must leave at least one full low timer tick");

static const size_t SERIAL_LINE_LENGTH = 112U;
static const size_t MAX_TOKENS = 6U;

/* Power-up defaults. Motors start disabled, as in the previous project. */
static const int32_t DEFAULT_DMX_START = 0;
static const int32_t DEFAULT_DMX_STOP = 1400;
static const uint32_t DEFAULT_MIN_SPEED = 50U;
static const uint32_t DEFAULT_MAX_SPEED = 1000U;
static const uint32_t DEFAULT_ACCELERATION = 2000U;
static const uint32_t DEFAULT_DECELERATION = 2000U;
static const uint8_t DEFAULT_MICROSTEP_RESOLUTION = 16U;
static const bool DEFAULT_MOTOR_ENABLED = false;
static const bool DEFAULT_DMX_CONTROL_ENABLED = true;
static const uint32_t DEFAULT_DMX_TIMEOUT_MS = 1000U;

/* A4988 logic connections. All are on GPIOB for fast BSRR writes. */
static const uint16_t STEP_PIN_MASK = GPIO_PIN_12; /* PB12 -> STEP */
static const uint16_t DIR_PIN_MASK = GPIO_PIN_13;  /* PB13 -> DIR */
static const uint16_t ENABLE_PIN_MASK = GPIO_PIN_14; /* PB14 -> ENABLE, active low */
static const uint16_t MS1_PIN_MASK = GPIO_PIN_15;  /* PB15 -> MS1 */
static const uint16_t MS2_PIN_MASK = GPIO_PIN_0;   /* PB0  -> MS2 */
static const uint16_t MS3_PIN_MASK = GPIO_PIN_1;   /* PB1  -> MS3 */
static const bool INVERT_DIRECTION = false;

/* ----------------------------- Data structures --------------------------- */

typedef struct {
  /* Positions are signed 1/16-full-step units. */
  volatile int32_t currentPosition;
  volatile int32_t targetPosition;
  volatile int32_t dmxStartPosition;
  volatile int32_t dmxStopPosition;

  volatile int32_t velocityQ16;       /* Signed full steps/second, Q16.16. */
  volatile uint32_t phaseIncrementQ16; /* STEP pulses/second, Q16.16. */
  volatile uint64_t phaseAccumulatorQ16;
  volatile int8_t stepDirection;
  volatile uint8_t microstepResolution;
  volatile uint8_t positionUnitsPerPulse;
  volatile bool stepPulseHigh;
  volatile bool enabled;

  volatile uint32_t minSpeed;
  volatile uint32_t maxSpeed;         /* Configured full-step speed ceiling. */
  volatile uint32_t acceleration;
  volatile uint32_t deceleration;
} Motor;

static Motor motor;
static HardwareTimer *stepTimer = nullptr;
static char serialLine[SERIAL_LINE_LENGTH];
static size_t serialLineLength = 0U;
static bool serialLineOverflow = false;

enum DmxReceiveState : uint8_t {
  DMX_WAIT_FOR_BREAK = 0,
  DMX_WAIT_FOR_START_CODE,
  DMX_WAIT_FOR_CHANNEL_1,
  DMX_IGNORE_REST_OF_FRAME
};

static volatile DmxReceiveState dmxReceiveState = DMX_WAIT_FOR_BREAK;
static volatile uint8_t dmxLatestChannel1 = 0U;
static volatile uint32_t dmxValueSequence = 0U;
static volatile uint32_t dmxFrameCount = 0U;
static volatile uint32_t dmxBreakCount = 0U;
static volatile uint32_t dmxErrorCount = 0U;

static bool dmxControlEnabled = DEFAULT_DMX_CONTROL_ENABLED;
static bool dmxSignalSeen = false;
static bool dmxFailsafeActive = false;
static uint8_t dmxAppliedChannel1 = 0U;
static uint32_t dmxAppliedSequence = 0U;
static uint32_t dmxLastFrameMillis = 0U;
static uint32_t dmxTimeoutMs = DEFAULT_DMX_TIMEOUT_MS;

/* ----------------------------- Small helpers ----------------------------- */

static inline int8_t signOf(int32_t value) {
  return (value > 0) ? 1 : ((value < 0) ? -1 : 0);
}

static inline uint32_t absoluteQ16(int32_t value) {
  return (value < 0) ? (uint32_t)(-(int64_t)value) : (uint32_t)value;
}

static inline int32_t rangeLowUnsafe(void) {
  return (motor.dmxStartPosition < motor.dmxStopPosition)
           ? motor.dmxStartPosition : motor.dmxStopPosition;
}

static inline int32_t rangeHighUnsafe(void) {
  return (motor.dmxStartPosition > motor.dmxStopPosition)
           ? motor.dmxStartPosition : motor.dmxStopPosition;
}

/* ----------------------------- Low-level drive --------------------------- */

static inline void writePinMask(uint16_t mask, bool high) {
  GPIOB->BSRR = high ? (uint32_t)mask : ((uint32_t)mask << 16U);
}

static inline void setStepLow(void) {
  writePinMask(STEP_PIN_MASK, false);
}

static inline uint8_t unitsPerPulseForResolution(uint8_t resolution) {
  return (uint8_t)(POSITION_UNITS_PER_FULL_STEP / resolution);
}

static inline uint32_t effectiveMaxSpeedUnsafe(void) {
  uint32_t pulseLimited = SYSTEM_MAX_PULSE_RATE / motor.microstepResolution;
  if (pulseLimited > SYSTEM_MAX_FULL_STEP_RATE) {
    pulseLimited = SYSTEM_MAX_FULL_STEP_RATE;
  }
  return (motor.maxSpeed < pulseLimited) ? motor.maxSpeed : pulseLimited;
}

static inline void writeDirectionPin(int8_t direction) {
  if (direction == 0) {
    return;
  }
  bool high = (direction > 0);
  if (INVERT_DIRECTION) {
    high = !high;
  }
  writePinMask(DIR_PIN_MASK, high);
}

static inline void writeMicrostepPins(uint8_t resolution) {
  bool ms1 = false;
  bool ms2 = false;
  bool ms3 = false;
  switch (resolution) {
    case 2U:  ms1 = true; break;
    case 4U:  ms2 = true; break;
    case 8U:  ms1 = true; ms2 = true; break;
    case 16U: ms1 = true; ms2 = true; ms3 = true; break;
    case 1U:
    default: break;
  }
  const uint16_t setMask = (uint16_t)((ms1 ? MS1_PIN_MASK : 0U) |
                                      (ms2 ? MS2_PIN_MASK : 0U) |
                                      (ms3 ? MS3_PIN_MASK : 0U));
  const uint16_t allMask = (uint16_t)(MS1_PIN_MASK | MS2_PIN_MASK | MS3_PIN_MASK);
  const uint16_t resetMask = (uint16_t)(allMask & (uint16_t)~setMask);
  GPIOB->BSRR = ((uint32_t)resetMask << 16U) | setMask;
}

static inline int32_t snapUnitsToGrid(int32_t value, uint8_t grid) {
  if (grid <= 1U) {
    return value;
  }
  int32_t quotient = value / (int32_t)grid;
  const int32_t remainder = value % (int32_t)grid;
  const int32_t absoluteRemainder = (remainder < 0) ? -remainder : remainder;
  if ((absoluteRemainder * 2) >= (int32_t)grid) {
    quotient += (value >= 0) ? 1 : -1;
  }
  return quotient * (int32_t)grid;
}

static inline void forceMotorStopped(bool keepTargetAtPosition) {
  motor.velocityQ16 = 0;
  motor.phaseIncrementQ16 = 0U;
  motor.phaseAccumulatorQ16 = 0U;
  motor.stepDirection = 0;
  if (keepTargetAtPosition) {
    motor.targetPosition = motor.currentPosition;
  }
}

static inline void executeOneStepPulse(int8_t direction) {
  if ((!motor.enabled) || (direction == 0) || motor.stepPulseHigh) {
    return;
  }

  const int32_t current = motor.currentPosition;
  const int32_t delta = (int32_t)motor.positionUnitsPerPulse * direction;
  if (((direction > 0) && (current > SYSTEM_POSITION_LIMIT_UNITS - delta)) ||
      ((direction < 0) && (current < -SYSTEM_POSITION_LIMIT_UNITS - delta))) {
    forceMotorStopped(true);
    return;
  }

  const int32_t nextPosition = current + delta;
  const int32_t low = rangeLowUnsafe();
  const int32_t high = rangeHighUnsafe();

  if (((direction < 0) && (nextPosition < low) && (current <= low)) ||
      ((direction > 0) && (nextPosition > high) && (current >= high))) {
    forceMotorStopped(true);
    return;
  }

  writePinMask(STEP_PIN_MASK, true);
  motor.stepPulseHigh = true;
  motor.currentPosition = nextPosition;

  if (motor.currentPosition == motor.targetPosition) {
    /* Keep STEP high until the next timer tick so the pulse is 20 us wide. */
    forceMotorStopped(false);
  }
}

/* ----------------------------- Motion planner ---------------------------- */

static uint32_t integerSquareRoot64(uint64_t value) {
  uint64_t result = 0U;
  uint64_t bit = (uint64_t)1U << 62U;

  while (bit > value) {
    bit >>= 2U;
  }

  while (bit != 0U) {
    if (value >= result + bit) {
      value -= result + bit;
      result = (result >> 1U) + bit;
    } else {
      result >>= 1U;
    }
    bit >>= 2U;
  }

  return (result > UINT32_MAX) ? UINT32_MAX : (uint32_t)result;
}

static int32_t moveMagnitudeToward(int32_t current,
                                   int32_t desired,
                                   uint32_t accelerationStepQ16,
                                   uint32_t decelerationStepQ16,
                                   uint32_t minimumSpeedQ16) {
  const int8_t currentSign = signOf(current);
  const int8_t desiredSign = signOf(desired);
  const uint32_t currentMagnitude = absoluteQ16(current);
  const uint32_t desiredMagnitude = absoluteQ16(desired);
  uint32_t nextMagnitude = currentMagnitude;
  int8_t nextSign = currentSign;

  if (currentSign == 0) {
    if (desiredSign == 0) {
      return 0;
    }
    nextSign = desiredSign;
    nextMagnitude = (desiredMagnitude < accelerationStepQ16)
                      ? desiredMagnitude : accelerationStepQ16;
    if ((nextMagnitude > 0U) && (nextMagnitude < minimumSpeedQ16)) {
      nextMagnitude = minimumSpeedQ16;
    }
  } else if ((desiredSign != 0) && (currentSign != desiredSign)) {
    /* Brake to zero before changing step direction. Reversal starts at the
     * next 1 ms planner update, with no intentional dwell. */
    if (currentMagnitude <= decelerationStepQ16) {
      nextMagnitude = 0U;
      nextSign = 0;
    } else {
      nextMagnitude = currentMagnitude - decelerationStepQ16;
    }
  } else if (desiredMagnitude > currentMagnitude) {
    nextMagnitude = currentMagnitude + accelerationStepQ16;
    if (nextMagnitude > desiredMagnitude) {
      nextMagnitude = desiredMagnitude;
    }
  } else if (desiredMagnitude < currentMagnitude) {
    if ((currentMagnitude - desiredMagnitude) <= decelerationStepQ16) {
      nextMagnitude = desiredMagnitude;
    } else {
      nextMagnitude = currentMagnitude - decelerationStepQ16;
    }
    if (nextMagnitude == 0U) {
      nextSign = 0;
    }
  }

  const int64_t signedResult = (nextSign < 0)
                                ? -(int64_t)nextMagnitude
                                : (int64_t)nextMagnitude;
  return (int32_t)signedResult;
}

static inline void updateMotionPlan(void) {
  if (!motor.enabled) {
    forceMotorStopped(true);
    return;
  }

  const int64_t error = (int64_t)motor.targetPosition -
                        (int64_t)motor.currentPosition;
  const int8_t desiredDirection = (error > 0) ? 1 : ((error < 0) ? -1 : 0);
  int32_t desiredVelocityQ16 = 0;

  if (desiredDirection != 0) {
    const uint64_t distanceUnits = (error < 0)
                                      ? (uint64_t)(-error)
                                      : (uint64_t)error;

    /* v_allowed = sqrt(2*a*d), converting 1/16-step distance to full steps.
     * Round upward so a one-microstep move still receives a nonzero speed. */
    const uint64_t numerator =
      2ULL * (uint64_t)motor.deceleration * distanceUnits;
    const uint64_t allowedSquared =
      (numerator + POSITION_UNITS_PER_FULL_STEP - 1U) /
      POSITION_UNITS_PER_FULL_STEP;
    uint32_t allowedSpeed = integerSquareRoot64(allowedSquared);

    const uint32_t effectiveMaximum = effectiveMaxSpeedUnsafe();
    if (allowedSpeed > effectiveMaximum) {
      allowedSpeed = effectiveMaximum;
    }
    if ((allowedSpeed > 0U) && (allowedSpeed < motor.minSpeed)) {
      allowedSpeed = motor.minSpeed;
      if (allowedSpeed > effectiveMaximum) {
        allowedSpeed = effectiveMaximum;
      }
    }

    const int64_t desired = (int64_t)allowedSpeed * (int64_t)Q16_ONE;
    desiredVelocityQ16 = (desiredDirection > 0)
                           ? (int32_t)desired : (int32_t)-desired;
  }

  const uint32_t accelStepQ16 =
    (uint32_t)(((uint64_t)motor.acceleration * Q16_ONE) / MOTION_TICK_HZ);
  const uint32_t decelStepQ16 =
    (uint32_t)(((uint64_t)motor.deceleration * Q16_ONE) / MOTION_TICK_HZ);
  const uint32_t minimumSpeedQ16 = motor.minSpeed * Q16_ONE;
  const int8_t oldDirection = signOf(motor.velocityQ16);

  motor.velocityQ16 = moveMagnitudeToward(motor.velocityQ16,
                                           desiredVelocityQ16,
                                           accelStepQ16,
                                           decelStepQ16,
                                           minimumSpeedQ16);

  const int8_t newDirection = signOf(motor.velocityQ16);
  if ((oldDirection != 0) && (newDirection != oldDirection)) {
    motor.phaseAccumulatorQ16 = 0U;
  }

  motor.stepDirection = newDirection;
  if ((newDirection != 0) && (newDirection != oldDirection)) {
    writeDirectionPin(newDirection); /* At least one 20 us tick before STEP. */
  }
  /* Convert full steps/s into STEP pulses/s for the selected resolution. */
  motor.phaseIncrementQ16 =
    absoluteQ16(motor.velocityQ16) * motor.microstepResolution;

  if (newDirection == 0) {
    motor.phaseAccumulatorQ16 = 0U;
  }
}

/* ----------------------------- DMX receiver ------------------------------ */

/* USART3 is configured directly and polled from the 50 kHz priority timer.
 * No USART3 interrupt is enabled, so this cannot collide with STM32duino's
 * HardwareSerial interrupt handlers. Each DMX byte lasts 44 us; a 20 us poll
 * interval reads it before the following slot arrives. */
static void initializeDmxReceiver(void) {
  pinMode(PB11, INPUT);
  __HAL_RCC_USART3_CLK_ENABLE();

  USART3->CR1 = 0U;
  USART3->CR2 = 0U;
  USART3->CR3 = 0U;

  const uint32_t peripheralClock = HAL_RCC_GetPCLK1Freq();
  USART3->BRR = (peripheralClock + (DMX_BAUD / 2U)) / DMX_BAUD;

  /* STOP=10 means two stop bits on STM32F1. Receiver only; no UART IRQ. */
  USART3->CR2 = USART_CR2_STOP_1;
  USART3->CR1 = USART_CR1_RE | USART_CR1_UE;

  /* Clear any stale status/data after enabling the peripheral. */
  volatile uint32_t discard = USART3->SR;
  discard = USART3->DR;
  (void)discard;
}

static inline void serviceDmxReceiverInTimerISR(void) {
  const uint32_t status = USART3->SR;
  const uint32_t relevant = USART_SR_RXNE | USART_SR_FE | USART_SR_NE |
                            USART_SR_ORE | USART_SR_PE;
  if ((status & relevant) == 0U) {
    return;
  }

  /* Reading SR followed by DR clears RXNE and the STM32F1 UART errors. */
  const uint8_t received = (uint8_t)USART3->DR;

  if ((status & USART_SR_FE) != 0U) {
    /* A DMX break is much longer than one UART character and arrives as a
     * framing error. Repeated FE events during one long break are harmless. */
    dmxReceiveState = DMX_WAIT_FOR_START_CODE;
    ++dmxBreakCount;
    return;
  }

  if ((status & (USART_SR_NE | USART_SR_ORE | USART_SR_PE)) != 0U) {
    dmxReceiveState = DMX_WAIT_FOR_BREAK;
    ++dmxErrorCount;
    return;
  }

  if ((status & USART_SR_RXNE) == 0U) {
    return;
  }

  switch (dmxReceiveState) {
    case DMX_WAIT_FOR_START_CODE:
      if (received == 0U) {
        dmxReceiveState = DMX_WAIT_FOR_CHANNEL_1;
      } else {
        dmxReceiveState = DMX_IGNORE_REST_OF_FRAME;
      }
      break;

    case DMX_WAIT_FOR_CHANNEL_1:
      dmxLatestChannel1 = received;
      ++dmxValueSequence;
      ++dmxFrameCount;
      dmxReceiveState = DMX_IGNORE_REST_OF_FRAME;
      break;

    case DMX_WAIT_FOR_BREAK:
    case DMX_IGNORE_REST_OF_FRAME:
    default:
      break;
  }
}

/* ----------------------------- Priority timer ---------------------------- */

static void stepperTimerISR(void) {
  static uint32_t motionDivider = 0U;

  /* Physical STEP service comes first. Accumulate on every tick, including
   * the high-pulse tick, but require one complete low tick before another rise. */
  const uint32_t increment = motor.phaseIncrementQ16;
  if (increment != 0U) {
    motor.phaseAccumulatorQ16 += increment;
  }

  if (motor.stepPulseHigh) {
    setStepLow();
    motor.stepPulseHigh = false;
  } else if ((increment != 0U) &&
             (motor.phaseAccumulatorQ16 >= STEP_PHASE_THRESHOLD_Q16)) {
    motor.phaseAccumulatorQ16 -= STEP_PHASE_THRESHOLD_Q16;
    executeOneStepPulse(motor.stepDirection);
  }

  /* Bounded register-level DMX service. No parsing or printing occurs here. */
  serviceDmxReceiverInTimerISR();

  ++motionDivider;
  if (motionDivider >= MOTION_DIVIDER) {
    motionDivider = 0U;
    updateMotionPlan();
  }
}

/* ----------------------------- Safe setters ------------------------------ */

static int32_t clampToConfiguredRangeUnsafe(int32_t requested,
                                             bool *wasClamped) {
  const int32_t low = rangeLowUnsafe();
  const int32_t high = rangeHighUnsafe();
  int32_t result = requested;
  bool clamped = false;

  if (result < low) {
    result = low;
    clamped = true;
  }
  if (result > high) {
    result = high;
    clamped = true;
  }

  if (wasClamped != nullptr) {
    *wasClamped = clamped;
  }
  return result;
}

static int32_t mapDmxToPositionUnsafe(uint8_t value) {
  const int64_t start = motor.dmxStartPosition;
  const int64_t delta = (int64_t)motor.dmxStopPosition - start;
  const int64_t scaled = delta * (int64_t)value;
  int64_t quotient = scaled / 255LL;
  const int64_t remainder = scaled % 255LL;

  /* Round to the nearest 1/16-step position unit, including reversed ranges. */
  const int64_t absoluteRemainder = (remainder < 0) ? -remainder : remainder;
  if ((absoluteRemainder * 2LL) >= 255LL) {
    quotient += (scaled >= 0) ? 1LL : -1LL;
  }

  return (int32_t)(start + quotient);
}

static int32_t mapDmxToPosition(uint8_t value) {
  noInterrupts();
  const int32_t result = mapDmxToPositionUnsafe(value);
  interrupts();
  return result;
}

static int32_t snapshotPosition(void) {
  noInterrupts();
  const int32_t value = motor.currentPosition;
  interrupts();
  return value;
}

static bool motorIsStopped(void) {
  noInterrupts();
  const bool stopped = (motor.velocityQ16 == 0) &&
                       (motor.phaseIncrementQ16 == 0U) &&
                       !motor.stepPulseHigh;
  interrupts();
  return stopped;
}

static void setTargetClamped(int32_t requested, bool *wasClamped) {
  noInterrupts();
  bool clamped = false;
  int32_t accepted = clampToConfiguredRangeUnsafe(requested, &clamped);
  accepted = snapUnitsToGrid(accepted, motor.positionUnitsPerPulse);
  accepted = clampToConfiguredRangeUnsafe(accepted, nullptr);
  motor.targetPosition = accepted;
  if (wasClamped != nullptr) {
    *wasClamped = clamped || (accepted != requested);
  }
  interrupts();
}

static void stopMotorImmediately(void) {
  noInterrupts();
  forceMotorStopped(true);
  setStepLow();
  motor.stepPulseHigh = false;
  interrupts();
}

static void setMotorEnabled(bool enabled) {
  noInterrupts();
  motor.enabled = enabled;
  if (enabled) {
    writePinMask(ENABLE_PIN_MASK, false); /* A4988 ENABLE is active low. */
  } else {
    forceMotorStopped(true);
    setStepLow();
    motor.stepPulseHigh = false;
    writePinMask(ENABLE_PIN_MASK, true);
  }
  interrupts();
}

static bool setMicrostepResolution(uint8_t resolution,
                                   int32_t *snappedPosition) {
  if (!motorIsStopped()) {
    return false;
  }

  const uint8_t grid = unitsPerPulseForResolution(resolution);
  noInterrupts();
  setStepLow();
  motor.stepPulseHigh = false;
  writeMicrostepPins(resolution);
  motor.microstepResolution = resolution;
  motor.positionUnitsPerPulse = grid;
  motor.currentPosition = snapUnitsToGrid(motor.currentPosition, grid);
  motor.targetPosition = snapUnitsToGrid(motor.targetPosition, grid);
  motor.targetPosition = clampToConfiguredRangeUnsafe(motor.targetPosition,
                                                       nullptr);
  motor.phaseAccumulatorQ16 = 0U;
  *snappedPosition = motor.currentPosition;
  interrupts();
  return true;
}

static void applyLatestDmxTarget(void) {
  const int32_t target = mapDmxToPosition(dmxAppliedChannel1);
  setTargetClamped(target, nullptr);
}

static void serviceDmxControl(void) {
  uint32_t sequence;
  uint8_t value;

  noInterrupts();
  sequence = dmxValueSequence;
  value = dmxLatestChannel1;
  interrupts();

  if (sequence != dmxAppliedSequence) {
    dmxAppliedSequence = sequence;
    dmxAppliedChannel1 = value;
    dmxLastFrameMillis = millis();
    dmxSignalSeen = true;
    dmxFailsafeActive = false;

    if (dmxControlEnabled) {
      applyLatestDmxTarget();
    }
  }

  if (dmxControlEnabled && dmxSignalSeen && !dmxFailsafeActive &&
      (dmxTimeoutMs > 0U) &&
      ((uint32_t)(millis() - dmxLastFrameMillis) > dmxTimeoutMs)) {
    /* Loss-of-signal safety: command a decelerated hold at the current
     * software position. A returning valid frame resumes DMX tracking. */
    setTargetClamped(snapshotPosition(), nullptr);
    dmxFailsafeActive = true;
  }
}

/* ----------------------------- Serial output ----------------------------- */

static const __FlashStringHelper *yesNo(bool value) {
  return value ? F("YES") : F("NO");
}

static void printPositionUnits(int32_t units) {
  static const uint16_t FRACTION_10000[16] = {
    0U, 625U, 1250U, 1875U, 2500U, 3125U, 3750U, 4375U,
    5000U, 5625U, 6250U, 6875U, 7500U, 8125U, 8750U, 9375U
  };
  const bool negative = units < 0;
  const uint32_t magnitude = negative ? (uint32_t)(-(int64_t)units)
                                      : (uint32_t)units;
  if (negative) {
    COMMAND_PORT.print('-');
  }
  COMMAND_PORT.print(magnitude / POSITION_UNITS_PER_FULL_STEP);
  const uint16_t fraction = FRACTION_10000[magnitude % POSITION_UNITS_PER_FULL_STEP];
  if (fraction != 0U) {
    COMMAND_PORT.print('.');
    if (fraction < 1000U) COMMAND_PORT.print('0');
    if (fraction < 100U) COMMAND_PORT.print('0');
    if (fraction < 10U) COMMAND_PORT.print('0');
    COMMAND_PORT.print(fraction);
  }
}

static void printStatus(void) {
  int32_t position;
  int32_t target;
  int32_t start;
  int32_t stop;
  int32_t velocityQ16;
  uint32_t minSpeed;
  uint32_t maxSpeed;
  uint32_t effectiveMaximum;
  uint32_t acceleration;
  uint32_t deceleration;
  uint8_t microstepResolution;
  bool enabled;
  uint32_t frames;
  uint32_t breaks;
  uint32_t errors;

  noInterrupts();
  position = motor.currentPosition;
  target = motor.targetPosition;
  start = motor.dmxStartPosition;
  stop = motor.dmxStopPosition;
  velocityQ16 = motor.velocityQ16;
  minSpeed = motor.minSpeed;
  maxSpeed = motor.maxSpeed;
  effectiveMaximum = effectiveMaxSpeedUnsafe();
  acceleration = motor.acceleration;
  deceleration = motor.deceleration;
  microstepResolution = motor.microstepResolution;
  enabled = motor.enabled;
  frames = dmxFrameCount;
  breaks = dmxBreakCount;
  errors = dmxErrorCount;
  interrupts();

  const int32_t speedRounded = (velocityQ16 >= 0)
                                 ? (velocityQ16 + 32768L) / (int32_t)Q16_ONE
                                 : (velocityQ16 - 32768L) / (int32_t)Q16_ONE;

  COMMAND_PORT.print(F("M1 POS="));
  printPositionUnits(position);
  COMMAND_PORT.print(F(" TARGET="));
  printPositionUnits(target);
  COMMAND_PORT.print(F(" START="));
  printPositionUnits(start);
  COMMAND_PORT.print(F(" STOP="));
  printPositionUnits(stop);
  COMMAND_PORT.print(F(" SPEED="));
  COMMAND_PORT.print(speedRounded);
  COMMAND_PORT.print(F(" MIN="));
  COMMAND_PORT.print(minSpeed);
  COMMAND_PORT.print(F(" MAX_CFG="));
  COMMAND_PORT.print(maxSpeed);
  COMMAND_PORT.print(F(" MAX_EFFECTIVE="));
  COMMAND_PORT.print(effectiveMaximum);
  COMMAND_PORT.print(F(" ACC="));
  COMMAND_PORT.print(acceleration);
  COMMAND_PORT.print(F(" DEC="));
  COMMAND_PORT.print(deceleration);
  COMMAND_PORT.print(F(" MICROSTEP=1/"));
  COMMAND_PORT.print(microstepResolution);
  COMMAND_PORT.print(F(" ENABLED="));
  COMMAND_PORT.println(yesNo(enabled));

  const uint32_t age = dmxSignalSeen
                         ? (uint32_t)(millis() - dmxLastFrameMillis) : 0U;
  bool valid = dmxSignalSeen;
  if (valid && (dmxTimeoutMs > 0U) && (age > dmxTimeoutMs)) {
    valid = false;
  }

  COMMAND_PORT.print(F("DMX CONTROL="));
  COMMAND_PORT.print(dmxControlEnabled ? F("ON") : F("OFF"));
  COMMAND_PORT.print(F(" VALUE="));
  if (dmxSignalSeen) {
    COMMAND_PORT.print(dmxAppliedChannel1);
  } else {
    COMMAND_PORT.print(F("NA"));
  }
  COMMAND_PORT.print(F(" SIGNAL="));
  COMMAND_PORT.print(valid ? F("VALID") : F("LOST/WAITING"));
  COMMAND_PORT.print(F(" AGE_MS="));
  if (dmxSignalSeen) {
    COMMAND_PORT.print(age);
  } else {
    COMMAND_PORT.print(F("NA"));
  }
  COMMAND_PORT.print(F(" TIMEOUT_MS="));
  COMMAND_PORT.print(dmxTimeoutMs);
  COMMAND_PORT.print(F(" FAILSAFE="));
  COMMAND_PORT.print(dmxFailsafeActive ? F("ACTIVE") : F("NO"));
  COMMAND_PORT.print(F(" FRAMES="));
  COMMAND_PORT.print(frames);
  COMMAND_PORT.print(F(" BREAKS="));
  COMMAND_PORT.print(breaks);
  COMMAND_PORT.print(F(" ERRORS="));
  COMMAND_PORT.println(errors);
}

static void printHelp(void) {
  COMMAND_PORT.println(F("COMMANDS (newline terminated; optional M1 prefix):"));
  COMMAND_PORT.println(F("  M1 RANGE <start> <stop>  DMX 0->start, 255->stop"));
  COMMAND_PORT.println(F("  M1 START <steps>         change DMX start endpoint"));
  COMMAND_PORT.println(F("  M1 END <steps>           change DMX stop endpoint"));
  COMMAND_PORT.println(F("  M1 POS <full-steps>      manual target; turns DMX OFF"));
  COMMAND_PORT.println(F("  M1 MIN <full-steps/s>    minimum moving speed"));
  COMMAND_PORT.println(F("  M1 MAX <full-steps/s>    configured maximum (<=2000)"));
  COMMAND_PORT.println(F("  MICROSTEP <1|2|4|8|16>  change A4988 mode while stopped"));
  COMMAND_PORT.println(F("  MICROSTEP?               read selected resolution"));
  COMMAND_PORT.println(F("  M1 ACC <steps/s^2>       linear acceleration"));
  COMMAND_PORT.println(F("  M1 DEC <steps/s^2>       linear deceleration"));
  COMMAND_PORT.println(F("  DMX ON | OFF | STATUS"));
  COMMAND_PORT.println(F("  DMX TIMEOUT <ms>         0=hold last target forever"));
  COMMAND_PORT.println(F("  ZERO [1|ALL]             set stopped position to zero"));
  COMMAND_PORT.println(F("  STOP [1|ALL]             immediate hold; turns DMX OFF"));
  COMMAND_PORT.println(F("  ENABLE [1|ALL]           energize coils"));
  COMMAND_PORT.println(F("  DISABLE [1|ALL]          stop and release coils"));
  COMMAND_PORT.println(F("  RANGE? | STATUS [1] | HELP"));
}

/* ----------------------------- Serial parser ----------------------------- */

static bool parseLongStrict(const char *text,
                            long minimum,
                            long maximum,
                            long *result) {
  if ((text == nullptr) || (*text == '\0')) {
    return false;
  }

  errno = 0;
  char *end = nullptr;
  const long value = strtol(text, &end, 10);
  if ((errno != 0) || (end == text) || (*end != '\0') ||
      (value < minimum) || (value > maximum)) {
    return false;
  }

  *result = value;
  return true;
}

static size_t tokenize(char *line, char *tokens[MAX_TOKENS]) {
  size_t count = 0U;
  char *savePointer = nullptr;
  char *token = strtok_r(line, " \t", &savePointer);
  while ((token != nullptr) && (count < MAX_TOKENS)) {
    tokens[count++] = token;
    token = strtok_r(nullptr, " \t", &savePointer);
  }
  if (token != nullptr) {
    return MAX_TOKENS + 1U;
  }
  return count;
}

static void uppercaseInPlace(char *text) {
  while (*text != '\0') {
    *text = (char)toupper((unsigned char)*text);
    ++text;
  }
}

static bool validOptionalSelector(size_t tokenCount, char **tokens) {
  if (tokenCount == 1U) {
    return true;
  }
  return (tokenCount == 2U) &&
         ((strcmp(tokens[1], "1") == 0) ||
          (strcmp(tokens[1], "ALL") == 0));
}

static void printRange(void) {
  noInterrupts();
  const int32_t start = motor.dmxStartPosition;
  const int32_t stop = motor.dmxStopPosition;
  interrupts();
  COMMAND_PORT.print(F("M1 START="));
  printPositionUnits(start);
  COMMAND_PORT.print(F(" STOP="));
  printPositionUnits(stop);
  COMMAND_PORT.println();
}

static void processMotorSetting(const char *command,
                                size_t tokenCount,
                                char **tokens) {
  if (strcmp(command, "RANGE") == 0) {
    if (tokenCount != 3U) {
      COMMAND_PORT.println(F("ERR use RANGE <start> <stop>"));
      return;
    }
    long start;
    long stop;
    if (!parseLongStrict(tokens[1], -SYSTEM_POSITION_LIMIT_STEPS,
                         SYSTEM_POSITION_LIMIT_STEPS, &start) ||
        !parseLongStrict(tokens[2], -SYSTEM_POSITION_LIMIT_STEPS,
                         SYSTEM_POSITION_LIMIT_STEPS, &stop)) {
      COMMAND_PORT.println(F("ERR range endpoints exceed configured full-step limit"));
      return;
    }

    noInterrupts();
    motor.dmxStartPosition =
      (int32_t)start * POSITION_UNITS_PER_FULL_STEP;
    motor.dmxStopPosition =
      (int32_t)stop * POSITION_UNITS_PER_FULL_STEP;
    motor.targetPosition = clampToConfiguredRangeUnsafe(motor.targetPosition,
                                                         nullptr);
    interrupts();
    if (dmxControlEnabled && dmxSignalSeen) {
      applyLatestDmxTarget();
    }
    COMMAND_PORT.print(F("OK RANGE START="));
    COMMAND_PORT.print(start);
    COMMAND_PORT.print(F(" STOP="));
    COMMAND_PORT.println(stop);
    return;
  }

  if ((strcmp(command, "START") == 0) || (strcmp(command, "END") == 0)) {
    if (tokenCount != 2U) {
      COMMAND_PORT.println(F("ERR expected one position"));
      return;
    }
    long value;
    if (!parseLongStrict(tokens[1], -SYSTEM_POSITION_LIMIT_STEPS,
                         SYSTEM_POSITION_LIMIT_STEPS, &value)) {
      COMMAND_PORT.println(F("ERR position exceeds configured full-step limit"));
      return;
    }
    noInterrupts();
    if (strcmp(command, "START") == 0) {
      motor.dmxStartPosition =
        (int32_t)value * POSITION_UNITS_PER_FULL_STEP;
    } else {
      motor.dmxStopPosition =
        (int32_t)value * POSITION_UNITS_PER_FULL_STEP;
    }
    motor.targetPosition = clampToConfiguredRangeUnsafe(motor.targetPosition,
                                                         nullptr);
    interrupts();
    if (dmxControlEnabled && dmxSignalSeen) {
      applyLatestDmxTarget();
    }
    COMMAND_PORT.print(F("OK "));
    COMMAND_PORT.print(command);
    COMMAND_PORT.print(F("="));
    COMMAND_PORT.println(value);
    return;
  }

  if (tokenCount != 2U) {
    COMMAND_PORT.println(F("ERR expected one numeric value"));
    return;
  }

  long value;
  if (strcmp(command, "POS") == 0) {
    if (!parseLongStrict(tokens[1], -SYSTEM_POSITION_LIMIT_STEPS,
                         SYSTEM_POSITION_LIMIT_STEPS, &value)) {
      COMMAND_PORT.println(F("ERR invalid position"));
      return;
    }
    dmxControlEnabled = false;
    dmxFailsafeActive = false;
    bool clamped = false;
    int32_t requestedUnits =
      (int32_t)value * POSITION_UNITS_PER_FULL_STEP;
    noInterrupts();
    requestedUnits = snapUnitsToGrid(requestedUnits,
                                     motor.positionUnitsPerPulse);
    interrupts();
    setTargetClamped(requestedUnits, &clamped);
    noInterrupts();
    const int32_t accepted = motor.targetPosition;
    interrupts();
    COMMAND_PORT.print(F("OK TARGET="));
    printPositionUnits(accepted);
    COMMAND_PORT.print(F(" DMX=OFF"));
    if (clamped) {
      COMMAND_PORT.print(F(" CLAMPED"));
    }
    COMMAND_PORT.println();
    return;
  }

  if (!parseLongStrict(tokens[1], 1L,
                       (strcmp(command, "MIN") == 0 ||
                        strcmp(command, "MAX") == 0)
                         ? (long)SYSTEM_MAX_FULL_STEP_RATE
                         : (long)SYSTEM_MAX_ACCELERATION,
                       &value)) {
    COMMAND_PORT.println(F("ERR invalid or out-of-range value"));
    return;
  }

  if (strcmp(command, "MIN") == 0) {
    noInterrupts();
    if ((uint32_t)value > motor.maxSpeed) {
      interrupts();
      COMMAND_PORT.println(F("ERR MIN cannot exceed MAX"));
      return;
    }
    motor.minSpeed = (uint32_t)value;
    interrupts();
  } else if (strcmp(command, "MAX") == 0) {
    noInterrupts();
    if ((uint32_t)value < motor.minSpeed) {
      interrupts();
      COMMAND_PORT.println(F("ERR MAX cannot be below MIN"));
      return;
    }
    motor.maxSpeed = (uint32_t)value;
    interrupts();
  } else if (strcmp(command, "ACC") == 0) {
    noInterrupts();
    motor.acceleration = (uint32_t)value;
    interrupts();
  } else if (strcmp(command, "DEC") == 0) {
    noInterrupts();
    motor.deceleration = (uint32_t)value;
    interrupts();
  } else {
    COMMAND_PORT.println(F("ERR unknown motor command"));
    return;
  }

  COMMAND_PORT.print(F("OK "));
  COMMAND_PORT.print(command);
  COMMAND_PORT.print(F("="));
  COMMAND_PORT.println(value);
}

static void processCommandLine(char *line) {
  uppercaseInPlace(line);

  char *tokens[MAX_TOKENS] = {nullptr};
  size_t tokenCount = tokenize(line, tokens);
  if (tokenCount == 0U) {
    return;
  }
  if (tokenCount > MAX_TOKENS) {
    COMMAND_PORT.println(F("ERR too many tokens"));
    return;
  }

  /* Keep M1-prefixed commands compatible with the previous project. */
  if (strcmp(tokens[0], "M1") == 0) {
    if (tokenCount == 1U) {
      COMMAND_PORT.println(F("ERR missing M1 command"));
      return;
    }
    for (size_t index = 0U; index + 1U < tokenCount; ++index) {
      tokens[index] = tokens[index + 1U];
    }
    --tokenCount;
  }

  const char *command = tokens[0];

  if (strcmp(command, "HELP") == 0) {
    if (tokenCount != 1U) {
      COMMAND_PORT.println(F("ERR unexpected argument"));
    } else {
      printHelp();
    }
    return;
  }

  if ((strcmp(command, "STATUS") == 0) ||
      (strcmp(command, "CONFIG?") == 0)) {
    if (!validOptionalSelector(tokenCount, tokens)) {
      COMMAND_PORT.println(F("ERR use STATUS or STATUS 1"));
    } else {
      printStatus();
    }
    return;
  }

  if (strcmp(command, "RANGE?") == 0) {
    if (tokenCount != 1U) {
      COMMAND_PORT.println(F("ERR unexpected argument"));
    } else {
      printRange();
    }
    return;
  }

  if (strcmp(command, "DMX") == 0) {
    if (tokenCount == 2U && strcmp(tokens[1], "ON") == 0) {
      dmxControlEnabled = true;
      dmxFailsafeActive = false;
      if (dmxSignalSeen) {
        applyLatestDmxTarget();
      }
      COMMAND_PORT.println(F("OK DMX=ON"));
    } else if (tokenCount == 2U && strcmp(tokens[1], "OFF") == 0) {
      dmxControlEnabled = false;
      dmxFailsafeActive = false;
      COMMAND_PORT.println(F("OK DMX=OFF"));
    } else if (tokenCount == 2U && strcmp(tokens[1], "STATUS") == 0) {
      printStatus();
    } else if (tokenCount == 3U && strcmp(tokens[1], "TIMEOUT") == 0) {
      long value;
      if (!parseLongStrict(tokens[2], 0L, 60000L, &value)) {
        COMMAND_PORT.println(F("ERR timeout must be 0..60000 ms"));
      } else {
        dmxTimeoutMs = (uint32_t)value;
        dmxFailsafeActive = false;
        COMMAND_PORT.print(F("OK DMX TIMEOUT="));
        COMMAND_PORT.println(value);
      }
    } else {
      COMMAND_PORT.println(F("ERR use DMX ON|OFF|STATUS|TIMEOUT <ms>"));
    }
    return;
  }

  if ((strcmp(command, "MICROSTEP?") == 0) ||
      (strcmp(command, "MS?") == 0)) {
    if (tokenCount != 1U) {
      COMMAND_PORT.println(F("ERR unexpected argument"));
    } else {
      noInterrupts();
      const uint8_t resolution = motor.microstepResolution;
      interrupts();
      COMMAND_PORT.print(F("MICROSTEP=1/"));
      COMMAND_PORT.println(resolution);
    }
    return;
  }

  if ((strcmp(command, "MICROSTEP") == 0) ||
      (strcmp(command, "MS") == 0)) {
    long value;
    if ((tokenCount != 2U) ||
        !parseLongStrict(tokens[1], 1L, 16L, &value) ||
        !((value == 1L) || (value == 2L) || (value == 4L) ||
          (value == 8L) || (value == 16L))) {
      COMMAND_PORT.println(F("ERR use MICROSTEP 1|2|4|8|16"));
      return;
    }
    int32_t snappedPosition = 0;
    if (!setMicrostepResolution((uint8_t)value, &snappedPosition)) {
      COMMAND_PORT.println(F("ERR motor must be stopped before MICROSTEP"));
      return;
    }
    COMMAND_PORT.print(F("OK MICROSTEP=1/"));
    COMMAND_PORT.print(value);
    COMMAND_PORT.print(F(" POS="));
    printPositionUnits(snappedPosition);
    COMMAND_PORT.print(F(" MAX_EFFECTIVE="));
    noInterrupts();
    const uint32_t maximum = effectiveMaxSpeedUnsafe();
    interrupts();
    COMMAND_PORT.println(maximum);
    return;
  }

  if ((strcmp(command, "RANGE") == 0) ||
      (strcmp(command, "START") == 0) ||
      (strcmp(command, "END") == 0) ||
      (strcmp(command, "POS") == 0) ||
      (strcmp(command, "MIN") == 0) ||
      (strcmp(command, "MAX") == 0) ||
      (strcmp(command, "ACC") == 0) ||
      (strcmp(command, "DEC") == 0)) {
    processMotorSetting(command, tokenCount, tokens);
    return;
  }

  if ((strcmp(command, "ZERO") == 0) ||
      (strcmp(command, "STOP") == 0) ||
      (strcmp(command, "ENABLE") == 0) ||
      (strcmp(command, "DISABLE") == 0)) {
    if (!validOptionalSelector(tokenCount, tokens)) {
      COMMAND_PORT.println(F("ERR optional selector is 1 or ALL"));
      return;
    }

    if (strcmp(command, "ZERO") == 0) {
      if (!motorIsStopped()) {
        COMMAND_PORT.println(F("ERR motor must be stopped before ZERO"));
        return;
      }
      noInterrupts();
      motor.currentPosition = 0;
      motor.targetPosition = 0;
      motor.phaseAccumulatorQ16 = 0U;
      interrupts();
    } else if (strcmp(command, "STOP") == 0) {
      dmxControlEnabled = false;
      dmxFailsafeActive = false;
      stopMotorImmediately();
    } else if (strcmp(command, "ENABLE") == 0) {
      setMotorEnabled(true);
    } else {
      dmxControlEnabled = false;
      dmxFailsafeActive = false;
      setMotorEnabled(false);
    }

    COMMAND_PORT.print(F("OK "));
    COMMAND_PORT.println(command);
    return;
  }

  COMMAND_PORT.println(F("ERR unknown command; send HELP"));
}

static void serviceSerial(void) {
  while (COMMAND_PORT.available() > 0) {
    const char incoming = (char)COMMAND_PORT.read();

    if ((incoming == '\r') || (incoming == '\n')) {
      if (serialLineOverflow) {
        COMMAND_PORT.println(F("ERR command line too long"));
      } else if (serialLineLength > 0U) {
        serialLine[serialLineLength] = '\0';
        processCommandLine(serialLine);
      }
      serialLineLength = 0U;
      serialLineOverflow = false;
      continue;
    }

    if (serialLineOverflow) {
      continue;
    }

    if (serialLineLength < (SERIAL_LINE_LENGTH - 1U)) {
      serialLine[serialLineLength++] = incoming;
    } else {
      serialLineOverflow = true;
    }
  }
}

/* ----------------------------- Arduino lifecycle ------------------------- */

static void initializeMotor(void) {
  motor.currentPosition = 0;
  motor.targetPosition = 0;
  motor.dmxStartPosition =
    DEFAULT_DMX_START * POSITION_UNITS_PER_FULL_STEP;
  motor.dmxStopPosition =
    DEFAULT_DMX_STOP * POSITION_UNITS_PER_FULL_STEP;
  motor.velocityQ16 = 0;
  motor.phaseIncrementQ16 = 0U;
  motor.phaseAccumulatorQ16 = 0U;
  motor.stepDirection = 0;
  motor.microstepResolution = DEFAULT_MICROSTEP_RESOLUTION;
  motor.positionUnitsPerPulse =
    unitsPerPulseForResolution(DEFAULT_MICROSTEP_RESOLUTION);
  motor.stepPulseHigh = false;
  motor.enabled = DEFAULT_MOTOR_ENABLED;
  motor.minSpeed = DEFAULT_MIN_SPEED;
  motor.maxSpeed = DEFAULT_MAX_SPEED;
  motor.acceleration = DEFAULT_ACCELERATION;
  motor.deceleration = DEFAULT_DECELERATION;

  writeMicrostepPins(motor.microstepResolution);
  writeDirectionPin(1);
  setStepLow();
  writePinMask(ENABLE_PIN_MASK, !motor.enabled);
}

void setup(void) {
  COMMAND_PORT.begin(COMMAND_BAUD);

  pinMode(PB0, OUTPUT);
  pinMode(PB1, OUTPUT);
  pinMode(PB12, OUTPUT);
  pinMode(PB13, OUTPUT);
  pinMode(PB14, OUTPUT);
  pinMode(PB15, OUTPUT);

  initializeMotor();
  initializeDmxReceiver();

  stepTimer = new HardwareTimer(TIM2);
  stepTimer->setOverflow(STEP_TICK_HZ, HERTZ_FORMAT);
  stepTimer->attachInterrupt(stepperTimerISR);

  /* Highest pre-emption priority: foreground serial work cannot delay steps
   * or the 20 us DMX register polling deadline. */
  HAL_NVIC_SetPriority(TIM2_IRQn, 0U, 0U);
  stepTimer->resume();

  COMMAND_PORT.println(F("BluePill 1-axis DMX A4988 controller ready"));
  COMMAND_PORT.println(F("Motor starts DISABLED; default MICROSTEP=1/16."));
  COMMAND_PORT.println(F("Configure RANGE/MIN/MAX/ACC/DEC/MICROSTEP, then ENABLE."));
  COMMAND_PORT.println(F("Send HELP for commands."));
}

void loop(void) {
  /* DMX is copied from ISR-owned state before slower foreground services. */
  serviceDmxControl();
  serviceSerial();

  /* Future non-blocking LCD/button/housekeeping services belong here.
   * Do not add blocking delays and do not print from stepperTimerISR(). */
}
