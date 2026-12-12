#pragma once
#include "BoardConfig.h"
#include <stdint.h>
#include <limits.h>
#include <stddef.h>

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
static const uint32_t SYSTEM_MAX_STEP_RATE = 5000U;
static const uint32_t SYSTEM_MAX_ACCELERATION = 100000U;
static const int32_t SYSTEM_POSITION_LIMIT = 2000000000L;
static_assert((uint64_t)STEP_PHASE_THRESHOLD_Q16 +
              ((uint64_t)SYSTEM_MAX_STEP_RATE * Q16_ONE) <= UINT32_MAX,
              "Step phase accumulator can overflow");
static const size_t SERIAL_LINE_LENGTH = 112U;
static const size_t MAX_TOKENS = 6U;
/* Power-up defaults. Motors start disabled, as in the previous project. */
static const int32_t DEFAULT_DMX_START = 0;
static const int32_t DEFAULT_DMX_STOP = 500;
static const uint32_t DEFAULT_MIN_SPEED = 10U;
static const uint32_t DEFAULT_MAX_SPEED = 200U;
static const uint32_t DEFAULT_ACCELERATION = 200U;
static const uint32_t DEFAULT_DECELERATION = 200U;
static const bool DEFAULT_MOTOR_ENABLED = true;
static const bool DEFAULT_DMX_CONTROL_ENABLED = true;
static const uint32_t DEFAULT_DMX_TIMEOUT_MS = 1000U;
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

extern Motor motor;
extern volatile uint8_t dmxLatestChannel1;
extern volatile uint32_t dmxValueSequence;
extern volatile uint32_t dmxFrameCount;
extern volatile uint32_t dmxBreakCount;
extern volatile uint32_t dmxErrorCount;
extern bool dmxControlEnabled;
extern bool dmxSignalSeen;
extern bool dmxFailsafeActive;
extern uint8_t dmxAppliedChannel1;
extern uint32_t dmxAppliedSequence;
extern uint32_t dmxLastFrameMillis;
extern uint32_t dmxTimeoutMs;
