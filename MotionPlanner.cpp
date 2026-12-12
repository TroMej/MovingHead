#include "MotionPlanner.h"
#include "MotorDriver.h"

namespace {

constexpr uint64_t FINAL_APPROACH_STEPS = 4ULL;
constexpr uint32_t FINAL_APPROACH_SPEED_CAP = 20U;

constexpr uint32_t DECEL_SCOPE_PIN = GPIO_PIN_0;
GPIO_TypeDef *const DECEL_SCOPE_PORT = GPIOA;
bool decelScopePinInitialized = false;

constexpr uint32_t ANOMALY_SCOPE_PIN = GPIO_PIN_1;
GPIO_TypeDef *const ANOMALY_SCOPE_PORT = GPIOA;
bool anomalyScopePinInitialized = false;
uint8_t anomalyPulseTicksRemaining = 0U;

void ensureDecelScopePinReady(void) {
  if (!decelScopePinInitialized) {
    __HAL_RCC_GPIOA_CLK_ENABLE();
    GPIO_InitTypeDef gpioInit = {};
    gpioInit.Pin = DECEL_SCOPE_PIN;
    gpioInit.Mode = GPIO_MODE_OUTPUT_PP;
    gpioInit.Pull = GPIO_NOPULL;
    gpioInit.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(DECEL_SCOPE_PORT, &gpioInit);
    HAL_GPIO_WritePin(DECEL_SCOPE_PORT, DECEL_SCOPE_PIN, GPIO_PIN_RESET);
    decelScopePinInitialized = true;
  }
}

inline void setDecelScopeHigh(bool active) {
  ensureDecelScopePinReady();
  DECEL_SCOPE_PORT->BSRR = active
                             ? (uint32_t)DECEL_SCOPE_PIN
                             : ((uint32_t)DECEL_SCOPE_PIN << 16U);
}

void ensureAnomalyScopePinReady(void) {
  if (!anomalyScopePinInitialized) {
    __HAL_RCC_GPIOA_CLK_ENABLE();
    GPIO_InitTypeDef gpioInit = {};
    gpioInit.Pin = ANOMALY_SCOPE_PIN;
    gpioInit.Mode = GPIO_MODE_OUTPUT_PP;
    gpioInit.Pull = GPIO_NOPULL;
    gpioInit.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(ANOMALY_SCOPE_PORT, &gpioInit);
    HAL_GPIO_WritePin(ANOMALY_SCOPE_PORT, ANOMALY_SCOPE_PIN, GPIO_PIN_RESET);
    anomalyScopePinInitialized = true;
  }
}

inline void setAnomalyScopeHigh(bool active) {
  ensureAnomalyScopePinReady();
  ANOMALY_SCOPE_PORT->BSRR = active
                               ? (uint32_t)ANOMALY_SCOPE_PIN
                               : ((uint32_t)ANOMALY_SCOPE_PIN << 16U);
}

inline int8_t signOf(int32_t value) {
  return (value > 0) ? 1 : ((value < 0) ? -1 : 0);
}

inline uint32_t absoluteQ16(int32_t value) {
  return (value < 0) ? (uint32_t)(-(int64_t)value) : (uint32_t)value;
}

uint32_t integerSquareRoot64(uint64_t value) {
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

int32_t moveMagnitudeToward(int32_t current,
                            int32_t desired,
                            uint32_t accelerationStepQ16,
                            uint32_t decelerationStepQ16,
                            uint32_t minimumSpeedQ16,
                            bool *isDeceleratingOut) {
  if (isDeceleratingOut != nullptr) {
    *isDeceleratingOut = false;
  }

  const int8_t currentSign = signOf(current);
  const int8_t desiredSign = signOf(desired);
  const uint32_t currentMagnitude = absoluteQ16(current);
  const uint32_t desiredMagnitude = absoluteQ16(desired);

  if (desiredSign == 0) {
    if (currentMagnitude == 0U) {
      return 0;
    }
    if (isDeceleratingOut != nullptr) {
      *isDeceleratingOut = true;
    }
    if (currentMagnitude <= decelerationStepQ16) {
      return 0;
    }
    const uint32_t nextMag = currentMagnitude - decelerationStepQ16;
    return (currentSign < 0) ? -(int32_t)nextMag : (int32_t)nextMag;
  }

  /* Brake cleanly to zero before reversing direction. */
  if ((currentSign != 0) && (currentSign != desiredSign)) {
    if (isDeceleratingOut != nullptr) {
      *isDeceleratingOut = true;
    }
    if (currentMagnitude <= decelerationStepQ16) {
      return 0;
    }
    const uint32_t nextMag = currentMagnitude - decelerationStepQ16;
    return (currentSign < 0) ? -(int32_t)nextMag : (int32_t)nextMag;
  }

  uint32_t nextMagnitude = currentMagnitude;
  if (desiredMagnitude > currentMagnitude) {
    nextMagnitude = currentMagnitude + accelerationStepQ16;
    if (nextMagnitude > desiredMagnitude) {
      nextMagnitude = desiredMagnitude;
    }
    if ((currentMagnitude == 0U) && (nextMagnitude < minimumSpeedQ16) &&
        (desiredMagnitude >= minimumSpeedQ16)) {
      nextMagnitude = minimumSpeedQ16;
    }

    const uint32_t maxNormalStep =
        (currentMagnitude == 0U)
            ? ((desiredMagnitude >= minimumSpeedQ16) ? minimumSpeedQ16
                                                    : accelerationStepQ16)
            : accelerationStepQ16;
    if (nextMagnitude > (currentMagnitude + maxNormalStep)) {
      ++plannerAnomalyCount;
      anomalyPulseTicksRemaining = 5U;
    }
  } else if (desiredMagnitude < currentMagnitude) {
    if (isDeceleratingOut != nullptr) {
      *isDeceleratingOut = true;
    }
    if ((currentMagnitude - desiredMagnitude) <= decelerationStepQ16) {
      nextMagnitude = desiredMagnitude;
    } else {
      nextMagnitude = currentMagnitude - decelerationStepQ16;
    }
  }

  if (nextMagnitude == 0U) {
    return 0;
  }
  return (desiredSign < 0) ? -(int32_t)nextMagnitude : (int32_t)nextMagnitude;
}

}  // namespace

volatile uint32_t plannerAnomalyCount = 0U;

void updateMotionPlan(void) {
  if (!motor.enabled) {
    setDecelScopeHigh(false);
    setAnomalyScopeHigh(false);
    anomalyPulseTicksRemaining = 0U;
    forceMotorStopped(true);
    return;
  }

  const int32_t targetSnapshot = motor.targetPosition;
  const int32_t currentSnapshot = motor.currentPosition;
  const int64_t error = (int64_t)targetSnapshot - (int64_t)currentSnapshot;
  const int8_t desiredDirection = (error > 0) ? 1 : ((error < 0) ? -1 : 0);

  int32_t desiredVelocityQ16 = 0;
  if (desiredDirection != 0) {
    const uint64_t distance = (error < 0)
                                ? (uint64_t)(-error)
                                : (uint64_t)error;

    /* Braking curve: v_allowed = sqrt(2 * deceleration * distance).
     * Do NOT force minSpeed on approach so deceleration tapers smoothly. */
    const uint64_t allowedSquared =
      2ULL * (uint64_t)motor.deceleration * distance;
    uint32_t allowedSpeed = integerSquareRoot64(allowedSquared);

    if (allowedSpeed > motor.maxSpeed) {
      allowedSpeed = motor.maxSpeed;
    }
    if ((distance <= FINAL_APPROACH_STEPS) &&
        (allowedSpeed > FINAL_APPROACH_SPEED_CAP)) {
      allowedSpeed = FINAL_APPROACH_SPEED_CAP;
    }
    if (allowedSpeed < 100U) {
      allowedSpeed = 100U;
    }

    const int64_t desired = (int64_t)allowedSpeed * (int64_t)Q16_ONE;
    desiredVelocityQ16 = (desiredDirection > 0)
                           ? (int32_t)desired
                           : (int32_t)-desired;
  }

  const uint32_t accelStepQ16 =
    (uint32_t)(((uint64_t)motor.acceleration * Q16_ONE) / MOTION_TICK_HZ);
  const uint32_t decelStepQ16 =
    (uint32_t)(((uint64_t)motor.deceleration * Q16_ONE) / MOTION_TICK_HZ);
  const uint32_t minimumSpeedQ16 = motor.minSpeed * Q16_ONE;

  const int8_t oldDirection = signOf(motor.velocityQ16);
  bool isDecelerating = false;
  motor.velocityQ16 = moveMagnitudeToward(motor.velocityQ16,
                                          desiredVelocityQ16,
                                          accelStepQ16,
                                          decelStepQ16,
                                          minimumSpeedQ16,
                                          &isDecelerating);
  const int8_t newDirection = signOf(motor.velocityQ16);

  setDecelScopeHigh((newDirection != 0) && isDecelerating);

  if (anomalyPulseTicksRemaining > 0U) {
    setAnomalyScopeHigh(true);
    --anomalyPulseTicksRemaining;
  } else {
    setAnomalyScopeHigh(false);
  }

  if ((oldDirection != 0) && (newDirection != oldDirection)) {
    motor.phaseAccumulatorQ16 = 0U;
  }

  motor.stepDirection = newDirection;
  motor.phaseIncrementQ16 = absoluteQ16(motor.velocityQ16);
  if (newDirection == 0) {
    motor.phaseAccumulatorQ16 = 0U;
  }
}