#include "PositionMapper.h"
namespace PositionMapper {
int32_t fromDmx(uint8_t value, int32_t startPosition, int32_t stopPosition) {
  const int64_t start = startPosition;
  const int64_t delta = (int64_t)stopPosition - start;
  const int64_t scaled = delta * (int64_t)value;
  int64_t quotient = scaled / 255LL;
  const int64_t remainder = scaled % 255LL;
  const int64_t absoluteRemainder = remainder < 0 ? -remainder : remainder;
  if (absoluteRemainder * 2LL >= 255LL) quotient += scaled >= 0 ? 1LL : -1LL;
  return (int32_t)(start + quotient);
}
int32_t clamp(int32_t requested, int32_t a, int32_t b, bool *wasClamped) {
  const int32_t low = a < b ? a : b;
  const int32_t high = a > b ? a : b;
  const int32_t result = requested < low ? low : (requested > high ? high : requested);
  if (wasClamped) *wasClamped = (result != requested);
  return result;
}
}
