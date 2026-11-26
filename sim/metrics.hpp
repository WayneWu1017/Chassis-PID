#pragma once
// 步階響應指標：超越量、安定時間、穩態誤差。驗收測試和教材實驗都用它來「量」控制器好不好。

#include <vector>

namespace sim {

// 一次步階響應的量測結果
struct StepMetrics {
  double overshoot_pct;           // 超越量 [%]：沿步階方向衝過 y_target 的最大量，
                                  //   相對步階大小 |y_target − y_initial|；沒衝過就是 0
  double settling_time_s;         // 安定時間 [s]：從 t_step 起，到 y 進入安定帶後「再也不離開」
                                  //   的那一刻；視窗結束時還在帶外則為 +∞（沒安定）
  double steady_state_error_pct;  // 穩態誤差 [%]：[t_end − 0.2 s, t_end] 的平均值和 y_target
                                  //   的差，相對 |y_target|（y_target = 0 時改用步階大小）
};

// 計算步階響應指標。只看 t 落在 [t_step, t_end] 內的樣本。
//   t：各樣本時間 [s]，遞增；y：對應的響應（單位任意，例如輪速 [rad/s]），長度須和 t 相同
//   t_step：步階發生的時間 [s]
//   y_initial：步階前的值（和 y 同單位）
//   y_target：步階後的目標值（和 y 同單位）
//   t_end：視窗結束時間 [s]
//   settle_band_frac：安定帶半寬，相對步階大小 [無單位]，預設 0.05 = ±5%
// 安定帶 = y_target ± settle_band_frac·|y_target − y_initial|。
StepMetrics step_metrics(const std::vector<double>& t, const std::vector<double>& y,
                         double t_step, double y_initial, double y_target, double t_end,
                         double settle_band_frac = 0.05);

}  // namespace sim
