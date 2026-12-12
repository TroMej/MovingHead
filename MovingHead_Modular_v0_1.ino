/* Modular extraction v0.1: legacy STM32F103/Blue Pill single-axis experiment.
 * Preserve original firmware in original_reference.ino.txt; do not compile that file.
 * DMX polling and planner still execute in the 50 kHz TIM2 handler.
 */
#include "FirmwareState.h"
#include "MotorDriver.h"
#include "MotionPlanner.h"
#include "DmxReceiver.h"
#include "StepScheduler.h"
#include "ControlRouter.h"
#include "CommandSerial.h"
static HardwareTimer *stepTimer = nullptr;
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
