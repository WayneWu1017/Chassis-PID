#include "chassis/units.hpp"

#include <math.h>  // fmodf

namespace chassis {

namespace {
constexpr float kPi = kTwoPi * 0.5f;  // π [rad]
}  // namespace

float wrap_angle(float rad) {
  // 先平移 +π，再對 2π 取餘數：fmodf 的結果與被除數同號，落在 (-2π, 2π)
  float r = fmodf(rad + kPi, kTwoPi);
  // 把 (-2π, 0] 搬到 (0, 2π]，於是 r ∈ (0, 2π]
  if (r <= 0.0f) {
    r += kTwoPi;
  }
  // 平移回來：r - π ∈ (-π, π]
  float out = r - kPi;
  // 保險：浮點捨入若剛好得到 -π，依定義換成 +π
  if (out <= -kPi) {
    out = kPi;
  }
  return out;
}

}  // namespace chassis
