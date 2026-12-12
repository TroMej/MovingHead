#include "MotorDriver.h"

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

Motor motor;

/* Full-step, two-phase-on sequence for A1, A2, B1, B2.
 * One end of each phase is energized at a time. */
static const uint8_t FULL_STEP_PATTERN[4] = {
  0b0101, /* A1 + B1 */
  0b0110, /* A2 + B1 */
  0b1010, /* A2 + B2 */
  0b1001  /* A1 + B2 */
};

static inline int32_t rangeLowUnsafe(void) {
  return (motor.dmxStartPosition < motor.dmxStopPosition)
           ? motor.dmxStartPosition : motor.dmxStopPosition;
}

static inline int32_t rangeHighUnsafe(void) {
  return (motor.dmxStartPosition > motor.dmxStopPosition)
           ? motor.dmxStartPosition : motor.dmxStopPosition;
}

/* ----------------------------- Low-level drive --------------------------- */
void releaseMotorCoils(void) {
  GPIOB->BSRR = ((uint32_t)MOTOR_ALL_PINS << 16U);
}

void writeMotorPhase(void) {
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

void forceMotorStopped(bool keepTargetAtPosition) {
  motor.velocityQ16 = 0;
  motor.phaseIncrementQ16 = 0U;
  motor.phaseAccumulatorQ16 = 0U;
  motor.stepDirection = 0;
  if (keepTargetAtPosition) {
    motor.targetPosition = motor.currentPosition;
  }
}

void executeOneStep(int8_t direction) {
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
    motor.velocityQ16 = 0;
    motor.phaseIncrementQ16 = 0U;
    motor.stepDirection = 0;
  }
}