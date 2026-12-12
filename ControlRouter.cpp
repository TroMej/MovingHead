#include "ControlRouter.h"
#include "PositionMapper.h"
#include "MotorDriver.h"

bool dmxControlEnabled = DEFAULT_DMX_CONTROL_ENABLED;
bool dmxSignalSeen = false;
bool dmxFailsafeActive = false;
uint8_t dmxAppliedChannel1 = 0U;
uint32_t dmxAppliedSequence = 0U;
uint32_t dmxLastFrameMillis = 0U;
uint32_t dmxTimeoutMs = DEFAULT_DMX_TIMEOUT_MS;

namespace {

/* Maximum target steps to advance per millisecond when tracking DMX.
 * At 1000 loop/ms updates, 2 steps/ms equals ~2000 steps/s max slew,
 * well above the 200 steps/s test speed while smoothing fast DMX jumps. */
constexpr uint32_t DMX_TARGET_SLEW_STEPS_PER_MS = 2U;
constexpr uint8_t DMX_MIN_STEP_DEADBAND = 1U;

int32_t dmxDesiredTarget = 0;
int32_t dmxSmoothedTarget = 0;
bool dmxTargetInitialized = false;
uint32_t lastSlewMillis = 0U;

int32_t snapshotPosition(void) {
  noInterrupts();
  const int32_t value = motor.currentPosition;
  interrupts();
  return value;
}

void stepDmxTargetTowardDesired(uint32_t nowMs) {
  if (!dmxTargetInitialized) {
    dmxSmoothedTarget = clampToConfiguredRangeUnsafe(snapshotPosition(), nullptr);
    dmxDesiredTarget = dmxSmoothedTarget;
    lastSlewMillis = nowMs;
    dmxTargetInitialized = true;
  }

  dmxDesiredTarget = clampToConfiguredRangeUnsafe(dmxDesiredTarget, nullptr);

  const uint32_t elapsedMs = (uint32_t)(nowMs - lastSlewMillis);
  if (elapsedMs == 0U) {
    return;
  }
  lastSlewMillis = nowMs;

  const uint64_t maxStep64 =
    (uint64_t)elapsedMs * (uint64_t)DMX_TARGET_SLEW_STEPS_PER_MS;
  const int32_t maxStep =
    (maxStep64 > (uint64_t)INT32_MAX) ? INT32_MAX : (int32_t)maxStep64;

  const int64_t diff = (int64_t)dmxDesiredTarget - (int64_t)dmxSmoothedTarget;
  if (diff == 0) {
    setTargetClamped(dmxSmoothedTarget, nullptr);
    return;
  }

  if ((diff > 0) && (diff <= maxStep)) {
    dmxSmoothedTarget = dmxDesiredTarget;
  } else if ((diff < 0) && ((-diff) <= maxStep)) {
    dmxSmoothedTarget = dmxDesiredTarget;
  } else if (diff > 0) {
    dmxSmoothedTarget += maxStep;
  } else {
    dmxSmoothedTarget -= maxStep;
  }

  setTargetClamped(dmxSmoothedTarget, nullptr);
}

}  // namespace

/* ----------------------------- Safe setters ------------------------------ */
int32_t clampToConfiguredRangeUnsafe(int32_t requested, bool *wasClamped) {
  return PositionMapper::clamp(requested, motor.dmxStartPosition,
                               motor.dmxStopPosition, wasClamped);
}

static int32_t mapDmxToPositionUnsafe(uint8_t value) {
  return PositionMapper::fromDmx(value, motor.dmxStartPosition,
                                 motor.dmxStopPosition);
}

static int32_t mapDmxToPosition(uint8_t value) {
  noInterrupts();
  const int32_t result = mapDmxToPositionUnsafe(value);
  interrupts();
  return result;
}

bool motorIsStopped(void) {
  noInterrupts();
  const bool stopped = (motor.velocityQ16 == 0) &&
                       (motor.phaseIncrementQ16 == 0U);
  interrupts();
  return stopped;
}

void setTargetClamped(int32_t requested, bool *wasClamped) {
  noInterrupts();
  motor.targetPosition = clampToConfiguredRangeUnsafe(requested, wasClamped);
  interrupts();
}

void stopMotorImmediately(void) {
  noInterrupts();
  forceMotorStopped(true);
  interrupts();
}

void setMotorEnabled(bool enabled) {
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

void applyLatestDmxTarget(void) {
  const int32_t target = mapDmxToPosition(dmxAppliedChannel1);
  dmxDesiredTarget = target;
  if (!dmxTargetInitialized) {
    dmxSmoothedTarget = target;
    lastSlewMillis = millis();
    dmxTargetInitialized = true;
  }
  setTargetClamped(dmxSmoothedTarget, nullptr);
}

void serviceDmxControl(void) {
  uint32_t sequence;
  uint8_t value;
  noInterrupts();
  sequence = dmxValueSequence;
  value = dmxLatestChannel1;
  interrupts();

  const uint32_t nowMs = millis();

  if (sequence != dmxAppliedSequence) {
    const uint8_t previousValue = dmxAppliedChannel1;
    const bool firstFrame = !dmxSignalSeen;
    const uint8_t delta = (value >= previousValue)
                            ? (uint8_t)(value - previousValue)
                            : (uint8_t)(previousValue - value);
    const bool atEndpoint = (value == 0U) || (value == 255U);

    dmxAppliedSequence = sequence;
    dmxLastFrameMillis = nowMs;
    dmxSignalSeen = true;
    dmxFailsafeActive = false;

    if (firstFrame || atEndpoint || (delta >= DMX_MIN_STEP_DEADBAND)) {
      dmxAppliedChannel1 = value;
      if (dmxControlEnabled) {
        dmxDesiredTarget = mapDmxToPosition(value);
        if (!dmxTargetInitialized) {
          dmxSmoothedTarget = dmxDesiredTarget;
          lastSlewMillis = nowMs;
          dmxTargetInitialized = true;
        }
      }
    }
  }

  if (dmxControlEnabled && dmxTargetInitialized) {
    stepDmxTargetTowardDesired(nowMs);
  }

  if (dmxControlEnabled && dmxSignalSeen && !dmxFailsafeActive &&
      (dmxTimeoutMs > 0U) &&
      ((uint32_t)(nowMs - dmxLastFrameMillis) > dmxTimeoutMs)) {
    /* Loss-of-signal safety: command a decelerated hold at the current
     * software position. A returning valid frame resumes DMX tracking. */
    const int32_t holdPos = snapshotPosition();
    dmxDesiredTarget = holdPos;
    dmxSmoothedTarget = holdPos;
    setTargetClamped(holdPos, nullptr);
    dmxFailsafeActive = true;
  }
}