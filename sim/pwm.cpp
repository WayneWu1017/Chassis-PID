#include "sim/pwm.hpp"

#include <algorithm>
#include <cmath>

namespace sim {

double pwm_duty_to_voltage(double duty, double supply_v, int resolution_bits) {
  // NaN 視為 0（安全：不輸出電壓）
  if (std::isnan(duty)) return 0.0;
  const double clamped = std::clamp(duty, -1.0, 1.0);
  // 計時器最大計數，例如 10-bit → 1023 [counts]
  const double max_count = std::ldexp(1.0, resolution_bits) - 1.0;
  const double quantized = std::round(clamped * max_count) / max_count;  // [duty]
  return quantized * supply_v;
}

}  // namespace sim
