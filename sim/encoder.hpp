#pragma once

#include <cstdint>

namespace sim {

// 把輪子的真實角度換成正交編碼器的整數計數，模擬硬體計數器。
//
// counts = floor(angle / 2π · cpr)
//   floor：編碼器只在「跨過一格」時才加 1，所以是向下取整（負角度也一樣往 −∞ 取）
//   cpr：每輪轉一圈的計數，例如霍爾 11 PPR × 4 倍頻 × 減速比 30 = 1320
//
// 結果以 32 位元計數器的方式環繞（模 2^32，再解讀成有號數）：
// 超過 INT32_MAX 會跳到負值，就像 MCU 的硬體計數器溢位。不會有未定義行為。
//
// wheel_angle_rad：輪子累積角度 [rad]
// counts_per_wheel_rev：每輪轉一圈的計數 [counts]
// 回傳：計數器讀值 [counts]；角度非有限值（NaN/inf）時回傳 0
int32_t encoder_counts(double wheel_angle_rad, int32_t counts_per_wheel_rev);

}  // namespace sim
