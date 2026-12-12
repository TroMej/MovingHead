#include "StepScheduler.h"
#include "DmxReceiver.h"
#include "MotionPlanner.h"
#include "MotorDriver.h"
/* ----------------------------- Priority timer ---------------------------- */
void stepperTimerISR(void) {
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
