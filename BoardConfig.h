#pragma once
#include <Arduino.h>
#include <HardwareTimer.h>
// Phase 1 is a Blue Pill 1-axis extraction, not yet a multi-axis implementation.
#ifndef AXIS_COUNT
#define AXIS_COUNT 1
#endif
static_assert(AXIS_COUNT == 1, "Phase 1 supports exactly 1 axis; do not enable 2-4 until scheduler and driver are verified");
#define BOARD_BLUEPILL_F103 1
#define FEATURE_DMX 1
#define FEATURE_MASTER_UART 0
#define FEATURE_LCD 0
#define FEATURE_HOMING 0
#define FEATURE_CONFIG_PERSISTENCE 0
#define FW_VERSION "0.1-extraction"
