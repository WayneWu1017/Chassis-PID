#pragma once

#include <cstdint>

namespace chassis {

// 兩次編碼器讀數之間的計數差 [counts]。
// now：這一次讀到的計數 [counts]；prev：上一次讀到的計數 [counts]
// 回傳：從 prev 走到 now 的最短有號差值 [counts]。
// 硬體計數器是 32 位元、會環繞（INT32_MAX 再 +1 變成 INT32_MIN），
// 跨越環繞點時仍要回傳實際走過的小差值，而不是約 ±2^32 的巨大數字。
int32_t encoder_count_delta(int32_t now, int32_t prev);

// 輪速估測器設定
struct WheelSpeedEstimatorConfig {
  int32_t counts_per_wheel_rev;  // 車輪轉一圈的編碼器計數 [counts/rev]，須 > 0
  float lpf_alpha;               // 一階低通濾波係數 [無單位]，範圍 (0, 1]；
                                 // 1 = 不濾波（直接用原始速度），越小越平滑但延遲越大
};

// 輪速估測器：由每個控制週期讀到的編碼器計數，估出車輪角速度 [rad/s]。
// 行為約定：
//   - 輸出經過一階低通濾波，濾波係數為 cfg.lpf_alpha
//   - update 的 dt_s <= 0 時：不改任何內部狀態，直接回傳目前速度
//   - reset 把速度歸零，並以給定計數作為下一次 update 的基準
//   - 計數器環繞（溢位）時估測值應連續，不能出現尖峰
class WheelSpeedEstimator {
 public:
  explicit WheelSpeedEstimator(const WheelSpeedEstimatorConfig& cfg);

  // 重新開始估測。count：目前的編碼器計數 [counts]；速度歸零。
  void reset(int32_t count);

  // 每個控制週期呼叫一次。
  // count：這一次讀到的編碼器計數 [counts]
  // dt_s：距離上一次 update（或 reset）的時間 [s]
  // 回傳：濾波後的車輪角速度 [rad/s]，正負號與計數增減方向一致
  float update(int32_t count, float dt_s);

  // 目前（最後一次 update 之後）的濾波後車輪角速度 [rad/s]
  float speed_rad_s() const;

 private:
  WheelSpeedEstimatorConfig cfg_;
  int32_t last_count_;  // 上一次的編碼器計數 [counts]
  float speed_rad_s_;   // 濾波後車輪角速度 [rad/s]
};

}  // namespace chassis
