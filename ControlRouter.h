#pragma once
#include "FirmwareState.h"
void serviceDmxControl();
void setMotorEnabled(bool enabled);
int32_t clampToConfiguredRangeUnsafe(int32_t requested, bool *wasClamped);
bool motorIsStopped();
void setTargetClamped(int32_t requested, bool *wasClamped);
void stopMotorImmediately();
void applyLatestDmxTarget();
