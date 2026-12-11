/*
 * BluePill_1Axis_DMX_Unipolar.ino
 *
 * One-axis test controller for an STM32F103C8 "Blue Pill" using the
 * official STM32duino (Arduino_Core_STM32) core.
 *
 * Functions retained from the previous stepper sketches:
 *   - Absolute position control with acceleration and deceleration.
 *   - Independent minimum speed, maximum speed, acceleration and deceleration.
 *   - Manual ZERO, immediate STOP, ENABLE/DISABLE and STATUS commands.
 *   - High-priority timer-based step generation; serial parsing stays in loop().
 *
 * Test-project changes:
 *   - One four-phase unipolar motor on PB12, PB13, PB14 and PB15.
 *   - DMX512 receive on USART3 RX / PB11 through an RS-485 receiver.
 *   - DMX channel 1 maps exactly from 0..255 to configurable START..STOP.
 *   - START may be lower or higher than STOP, so the DMX direction is reversible.
 *
 * IMPORTANT ELECTRICAL NOTE:
 * PB12..PB15 must drive transistor/MOSFET inputs. Never connect motor windings
 * directly to the STM32. Connect the two unipolar winding centre taps to the
 * motor supply and use four protected low-side switches for the winding ends.
 * PB11 receives the logic output of an RS-485/DMX receiver; do not connect a
 * DMX cable directly to PB11.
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
static const uint32_t STEP_TICK_HZ = 50000U;   /* 20 us: also polls DMX RX. */
static const uint32_t MOTION_TICK_HZ = 1000U;
static const uint32_t MOTION_DIVIDER = STEP_TICK_HZ / MOTION_TICK_HZ;
static const uint32_t Q16_ONE = 65536U;
static const uint32_t STEP_PHASE_THRESHOLD_Q16 = STEP_TICK_HZ * Q16_ONE;

/* 2000 steps/s gives at least 25 timer ticks per full step. */
static const uint32_t SYSTEM_MAX_STEP_RATE = 2000U;
static const uint32_t SYSTEM_MAX_ACCELERATION = 100000U;
static const int32_t SYSTEM_POSITION_LIMIT = 2000000000L;
static_assert((uint64_t)STEP_PHASE_THRESHOLD_Q16 +
              ((uint64_t)SYSTEM_MAX_STEP_RATE * Q16_ONE) <= UINT32_MAX,
              "Step phase accumulator can overflow");

static const size_t SERIAL_LINE_LENGTH = 112U;
static const size_t MAX_TOKENS = 6U;

/* Power-up defaults. Motors start disabled, as in the previous project. */
static const int32_t DEFAULT_DMX_START = 0;
static const int32_t DEFAULT_DMX_STOP = 1400;
static const uint32_t DEFAULT_MIN_SPEED = 50U;
static const uint32_t DEFAULT_MAX_SPEED = 1000U;
static const uint32_t DEFAULT_ACCELERATION = 2000U;
static const uint32_t DEFAULT_DECELERATION = 2000U;
static const bool DEFAULT_MOTOR_ENABLED = false;
static const bool DEFAULT_DMX_CONTROL_ENABLED = true;
static const uint32_t DEFAULT_DMX_TIMEOUT_MS = 1000U;

/* Motor pin order: A1, A2, B1, B2. The two centre taps go to motor V+.
 * PB12 -> phase A winding end 1
 * PB13 -> phase A winding end 2
 * PB14 -> phase B winding end 1
 * PB15 -> phase B winding end 2
 */
static const uint16_t MOTOR_PIN_MASK[4] = {
  GPIO_PIN_12, GPIO_PIN_13, GPIO_PIN_14, GPIO_PIN_15
};
static const uint16_t MOTOR_ALL_PINS =
  (uint16_t)(GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15);

/* ----------------------------- Data structures --------------------------- */

typedef struct {
  volatile int32_t currentPosition;
  volatile int32_t targetPosition;
  volatile int32_t dmxStartPosition;
  volatile int32_t dmxStopPosition;

  volatile int32_t velocityQ16;       /* Signed full steps/second, Q16.16. */
  volatile uint32_t phaseIncrementQ16;
  volatile uint32_t phaseAccumulatorQ16;
  volatile int8_t stepDirection;
  volatile uint8_t electricalPhase;
  volatile bool enabled;

  volatile uint32_t minSpeed;
  volatile uint32_t maxSpeed;
  volatile uint32_t acceleration;
  volatile uint32_t deceleration;
} Motor;

static Motor motor;
static HardwareTimer *stepTimer = nullptr;
static char serialLine[SERIAL_LINE_LENGTH];
static size_t serialLineLength = 0U;
static bool serialLineOverflow = false;

/* Full-step, two-phase-on sequence for A1, A2, B1, B2.
 * One end of each phase is energized at a time. */
static const uint8_t FULL_STEP_PATTERN[4] = {
  0b0101, /* A1 + B1 */
  0b0110, /* A2 + B1 */
  0b1010, /* A2 + B2 */
  0b1001  /* A1 + B2 */
};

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

static inline void releaseMotorCoils(void) {
  GPIOB->BSRR = ((uint32_t)MOTOR_ALL_PINS << 16U);
}

static inline void writeMotorPhase(void) {
  const uint8_t pattern = FULL_STEP_PATTERN[motor.electricalPhase & 0x03U];
  uint16_t setMask = 0U;

  for (uint8_t index = 0U; index < 4U; ++index) {
    if ((pattern & (1U << index)) != 0U) {
      setMask |= MOTOR_PIN_MASK[index];
    }
  }

  const uint16_t resetMask =
    (uint16_t)(MOTOR_ALL_PINS & (uint16_t)~setMask);
  GPIOB->BSRR = ((uint32_t)resetMask << 16U) | setMask;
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

static inline void executeOneStep(int8_t direction) {
  if ((!motor.enabled) || (direction == 0)) {
    return;
  }

  const int32_t current = motor.currentPosition;
  if (((direction > 0) && (current >= SYSTEM_POSITION_LIMIT)) ||
      ((direction < 0) && (current <= -SYSTEM_POSITION_LIMIT))) {
    forceMotorStopped(true);
    return;
  }

  const int32_t nextPosition = current + direction;
  const int32_t low = rangeLowUnsafe();
  const int32_t high = rangeHighUnsafe();

  /* If a range is changed while the motor is outside it, inward movement is
   * allowed, but movement farther away from the configured interval is not. */
  if (((direction < 0) && (nextPosition < low) && (current <= low)) ||
      ((direction > 0) && (nextPosition > high) && (current >= high))) {
    forceMotorStopped(true);
    return;
  }

  if (direction > 0) {
    motor.electricalPhase = (uint8_t)((motor.electricalPhase + 1U) & 0x03U);
  } else {
    motor.electricalPhase = (uint8_t)((motor.electricalPhase + 3U) & 0x03U);
  }

  writeMotorPhase();
  motor.currentPosition = nextPosition;

  if (motor.currentPosition == motor.targetPosition) {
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
    const uint64_t distance = (error < 0)
                                ? (uint64_t)(-error)
                                : (uint64_t)error;

    /* v_allowed = sqrt(2 * deceleration * distance). */
    const uint64_t allowedSquared =
      2ULL * (uint64_t)motor.deceleration * distance;
    uint32_t allowedSpeed = integerSquareRoot64(allowedSquared);

    if (allowedSpeed > motor.maxSpeed) {
      allowedSpeed = motor.maxSpeed;
    }
    if ((allowedSpeed > 0U) && (allowedSpeed < motor.minSpeed)) {
      allowedSpeed = motor.minSpeed;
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
  /* Add signed-speed magnitude on every tick and compare with
   * STEP_TICK_HZ * one step. This preserves low-speed resolution without a
   * division-truncation error at the 50 kHz service rate. */
  motor.phaseIncrementQ16 = absoluteQ16(motor.velocityQ16);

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

  /* Physical step service comes first on every timer tick. */
  const uint32_t increment = motor.phaseIncrementQ16;
  if (increment != 0U) {
    uint32_t accumulator = motor.phaseAccumulatorQ16 + increment;
    if (accumulator >= STEP_PHASE_THRESHOLD_Q16) {
      accumulator -= STEP_PHASE_THRESHOLD_Q16;
      motor.phaseAccumulatorQ16 = accumulator;
      executeOneStep(motor.stepDirection);
    } else {
      motor.phaseAccumulatorQ16 = accumulator;
    }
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

  /* Round to the nearest integer step, symmetrically for reversed ranges. */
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
                       (motor.phaseIncrementQ16 == 0U);
  interrupts();
  return stopped;
}

static void setTargetClamped(int32_t requested, bool *wasClamped) {
  noInterrupts();
  motor.targetPosition = clampToConfiguredRangeUnsafe(requested, wasClamped);
  interrupts();
}

static void stopMotorImmediately(void) {
  noInterrupts();
  forceMotorStopped(true);
  interrupts();
}

static void setMotorEnabled(bool enabled) {
  noInterrupts();
  motor.enabled = enabled;
  if (enabled) {
    writeMotorPhase();
  } else {
    forceMotorStopped(true);
    releaseMotorCoils();
  }
  interrupts();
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

static void printStatus(void) {
  int32_t position;
  int32_t target;
  int32_t start;
  int32_t stop;
  int32_t velocityQ16;
  uint32_t minSpeed;
  uint32_t maxSpeed;
  uint32_t acceleration;
  uint32_t deceleration;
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
  acceleration = motor.acceleration;
  deceleration = motor.deceleration;
  enabled = motor.enabled;
  frames = dmxFrameCount;
  breaks = dmxBreakCount;
  errors = dmxErrorCount;
  interrupts();

  const int32_t speedRounded = (velocityQ16 >= 0)
                                 ? (velocityQ16 + 32768L) / (int32_t)Q16_ONE
                                 : (velocityQ16 - 32768L) / (int32_t)Q16_ONE;

  COMMAND_PORT.print(F("M1 POS="));
  COMMAND_PORT.print(position);
  COMMAND_PORT.print(F(" TARGET="));
  COMMAND_PORT.print(target);
  COMMAND_PORT.print(F(" START="));
  COMMAND_PORT.print(start);
  COMMAND_PORT.print(F(" STOP="));
  COMMAND_PORT.print(stop);
  COMMAND_PORT.print(F(" SPEED="));
  COMMAND_PORT.print(speedRounded);
  COMMAND_PORT.print(F(" MIN="));
  COMMAND_PORT.print(minSpeed);
  COMMAND_PORT.print(F(" MAX="));
  COMMAND_PORT.print(maxSpeed);
  COMMAND_PORT.print(F(" ACC="));
  COMMAND_PORT.print(acceleration);
  COMMAND_PORT.print(F(" DEC="));
  COMMAND_PORT.print(deceleration);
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
  COMMAND_PORT.println(F("  M1 POS <steps>           manual target; turns DMX OFF"));
  COMMAND_PORT.println(F("  M1 MIN <steps/s>         minimum moving speed"));
  COMMAND_PORT.println(F("  M1 MAX <steps/s>         maximum speed (<=2000)"));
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
  COMMAND_PORT.print(start);
  COMMAND_PORT.print(F(" STOP="));
  COMMAND_PORT.println(stop);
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
    if (!parseLongStrict(tokens[1], -SYSTEM_POSITION_LIMIT,
                         SYSTEM_POSITION_LIMIT, &start) ||
        !parseLongStrict(tokens[2], -SYSTEM_POSITION_LIMIT,
                         SYSTEM_POSITION_LIMIT, &stop)) {
      COMMAND_PORT.println(F("ERR range endpoints must be -2000000000..2000000000"));
      return;
    }

    noInterrupts();
    motor.dmxStartPosition = (int32_t)start;
    motor.dmxStopPosition = (int32_t)stop;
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
    if (!parseLongStrict(tokens[1], -SYSTEM_POSITION_LIMIT,
                         SYSTEM_POSITION_LIMIT, &value)) {
      COMMAND_PORT.println(F("ERR position must be -2000000000..2000000000"));
      return;
    }
    noInterrupts();
    if (strcmp(command, "START") == 0) {
      motor.dmxStartPosition = (int32_t)value;
    } else {
      motor.dmxStopPosition = (int32_t)value;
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
    if (!parseLongStrict(tokens[1], -SYSTEM_POSITION_LIMIT,
                         SYSTEM_POSITION_LIMIT, &value)) {
      COMMAND_PORT.println(F("ERR invalid position"));
      return;
    }
    dmxControlEnabled = false;
    dmxFailsafeActive = false;
    bool clamped = false;
    setTargetClamped((int32_t)value, &clamped);
    noInterrupts();
    const int32_t accepted = motor.targetPosition;
    interrupts();
    COMMAND_PORT.print(F("OK TARGET="));
    COMMAND_PORT.print(accepted);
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
                         ? (long)SYSTEM_MAX_STEP_RATE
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
  motor.dmxStartPosition = DEFAULT_DMX_START;
  motor.dmxStopPosition = DEFAULT_DMX_STOP;
  motor.velocityQ16 = 0;
  motor.phaseIncrementQ16 = 0U;
  motor.phaseAccumulatorQ16 = 0U;
  motor.stepDirection = 0;
  motor.electricalPhase = 0U;
  motor.enabled = DEFAULT_MOTOR_ENABLED;
  motor.minSpeed = DEFAULT_MIN_SPEED;
  motor.maxSpeed = DEFAULT_MAX_SPEED;
  motor.acceleration = DEFAULT_ACCELERATION;
  motor.deceleration = DEFAULT_DECELERATION;

  if (motor.enabled) {
    writeMotorPhase();
  } else {
    releaseMotorCoils();
  }
}

void setup(void) {
  COMMAND_PORT.begin(COMMAND_BAUD);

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

  COMMAND_PORT.println(F("BluePill 1-axis DMX unipolar controller ready"));
  COMMAND_PORT.println(F("Motor starts DISABLED; DMX channel 1 is selected."));
  COMMAND_PORT.println(F("Configure RANGE/MIN/MAX/ACC/DEC, then send ENABLE."));
  COMMAND_PORT.println(F("Send HELP for commands."));
}

void loop(void) {
  /* DMX is copied from ISR-owned state before slower foreground services. */
  serviceDmxControl();
  serviceSerial();

  /* Future non-blocking LCD/button/housekeeping services belong here.
   * Do not add blocking delays and do not print from stepperTimerISR(). */
}
