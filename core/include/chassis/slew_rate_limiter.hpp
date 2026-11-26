#pragma once

namespace chassis {

// 速率限制器（slew-rate limiter）：讓一個訊號「追」目標值，但每秒的變化量
// 不超過 max_rate_per_s。用在運動控制器裡限制線加速度（訊號是 v [m/s]，
// 速率單位 m/s²）與角加速度（訊號是 ω [rad/s]，速率單位 rad/s²），
// 避免命令突然跳變讓車輪打滑或車子點頭。
// 下面以「訊號單位 / s」泛稱速率單位。
// 行為約定（測試依此檢查）：
//   - 建構後 value() 為 0。
//   - 每次 update，value 朝 target 移動；這一次的變化量大小不超過
//     max_rate_per_s × dt_s。若 target 已經在這一步可達的範圍內，value 就
//     剛好等於 target（不會衝過頭）。
//   - 上升與下降對稱（同一個 max_rate_per_s）。
//   - dt_s <= 0（或 dt_s 不是有效數字，例如 NaN）：value 不變，回傳目前 value。
//     輸出絕不能是 NaN 或 inf。
//   - reset(value) 直接把 value 設成給定值（不受速率限制）。
class SlewRateLimiter {
 public:
  // max_rate_per_s：最大變化率 [訊號單位/s]，須 > 0
  explicit SlewRateLimiter(float max_rate_per_s);

  // 把目前值直接設成 value [訊號單位]。
  void reset(float value);

  // 每個控制週期呼叫一次。
  // target：想要的值 [訊號單位]
  // dt_s：距離上一次 update（或 reset）的時間 [s]
  // 回傳：更新後的 value [訊號單位]
  float update(float target, float dt_s);

  // 目前的值 [訊號單位]
  float value() const;

 private:
  float max_rate_per_s_;  // 最大變化率 [訊號單位/s]
  float value_;           // 目前的值 [訊號單位]
};

}  // namespace chassis
