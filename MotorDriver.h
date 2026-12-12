#pragma once
#include "FirmwareState.h"
void releaseMotorCoils();
void writeMotorPhase();
void forceMotorStopped(bool keepTargetAtPosition);
void executeOneStep(int8_t direction);
