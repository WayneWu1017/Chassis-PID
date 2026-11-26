#include "sim/encoder.hpp"

#include <cmath>

namespace sim {

namespace {

constexpr double kTwoPi = 6.283185307179586;        // 2π [rad]
constexpr int64_t kTwoPow32 = INT64_C(4294967296);  // 2^32：32 位元計數器的週期 [counts]
constexpr int64_t kTwoPow31 = INT64_C(2147483648);  // 2^31 [counts]

}  // namespace

int32_t encoder_counts(double wheel_angle_rad, int32_t counts_per_wheel_rev) {
  if (!std::isfinite(wheel_angle_rad)) return 0;

  // 先除 2π 再乘 cpr：角度剛好 2π 時得到精確的 1.0 · cpr
  const double raw = std::floor(wheel_angle_rad / kTwoPi * counts_per_wheel_rev);

  // 模 2^32：fmod 對 double 是精確的，結果落在 (−2^32, 2^32)，轉成 int64 不會溢位
  int64_t wrapped = static_cast<int64_t>(std::fmod(raw, static_cast<double>(kTwoPow32)));
  // 映射到 [0, 2^32)（等同 uint32_t 的值）…
  if (wrapped < 0) wrapped += kTwoPow32;
  // …再用二補數解讀成有號 32 位元：≥ 2^31 的部分變成負值
  if (wrapped >= kTwoPow31) wrapped -= kTwoPow32;
  return static_cast<int32_t>(wrapped);
}

}  // namespace sim
