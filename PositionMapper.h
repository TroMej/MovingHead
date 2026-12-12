#pragma once
#include <stdint.h>
namespace PositionMapper {
// Exactly matches the legacy signed nearest-integer mapping, including reversed ranges.
int32_t fromDmx(uint8_t value, int32_t start, int32_t stop);
int32_t clamp(int32_t requested, int32_t a, int32_t b, bool *wasClamped = nullptr);
}
