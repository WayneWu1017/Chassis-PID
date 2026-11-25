#pragma once

#include <cstdint>

#include "chassis/pid.hpp"
#include "chassis/wheel_speed_estimator.hpp"

namespace chassis {

// 單一車輪的速度迴路設定：輪速估測器 + 輪速 PID
struct WheelLoopConfig {
  WheelSpeedEstimatorConfig est;  // 編碼器 → 輪速 [rad/s] 的估測設定
  PidConfig pid;                  // 輪速 [rad/s] → 佔空比 [duty] 的 PID 設定
};

// 單一車輪的速度迴路（膠水程式，不是使用者要寫的檔案）：
//   編碼器計數 [counts] → WheelSpeedEstimator → 量測輪速 [rad/s]
//   目標輪速 [rad/s] 與量測輪速 → Pid → 佔空比 [duty]
// 它本身沒有演算法，只是把階段 1（估測）與階段 2（PID）串起來。
class WheelSpeedLoop {
 public:
  explicit WheelSpeedLoop(const WheelLoopConfig& cfg);

  // 重新開始：估測器以 count [counts] 為基準、速度歸零；PID 清掉積分與微分歷史。
  void reset(int32_t count);

  // 每個控制週期呼叫一次。
  // target_rad_s：目標輪速 [rad/s]，正值 = 往前滾
  // count：這一次讀到的編碼器計數 [counts]
  // dt_s：距離上一次 update（或 reset）的時間 [s]
  // 回傳：馬達佔空比 [duty]，在 PidConfig 的 [out_min, out_max] 之內
  float update(float target_rad_s, int32_t count, float dt_s);

  // 最後一次 update 之後的量測（濾波後）輪速 [rad/s]
  float measured_rad_s() const;

 private:
  WheelSpeedEstimator est_;
  Pid pid_;
};

}  // namespace chassis
