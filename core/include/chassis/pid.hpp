#pragma once

namespace chassis {

// PID 控制器設定。
// 在輪速迴路中：setpoint / measurement 是車輪角速度 [rad/s]，輸出是 PWM 佔空比 [duty]。
// 下面的單位以這個用法標示；換到別的迴路時，「duty」換成該迴路的輸出單位即可。
struct PidConfig {
  float kp;           // 比例增益 [duty/(rad/s)]
  float ki;           // 積分增益 [duty/rad]（= duty/((rad/s)·s)）
  float kd;           // 微分增益 [duty·s²/rad]（= duty/(rad/s²)）
  float out_min;      // 輸出下限 [duty]，須 < out_max
  float out_max;      // 輸出上限 [duty]
  float d_lpf_alpha;  // 微分項的一階低通濾波係數 [無單位]，範圍 (0, 1]；
                      // 1 = 不濾波，越小越平滑但延遲越大
};

// 輪速 PID：由目標輪速與量測輪速算出馬達佔空比。
// 行為約定（測試依此檢查）：
//   - 誤差 e 的定義是 setpoint − measurement；e > 0 時 P、I 往正輸出推。
//   - 積分項：i_term() 回傳的是「已乘上 ki」的積分貢獻 [duty]，可以直接
//     加到輸出上；它隨 e 與 dt_s 累積。
//   - 微分項作用在「量測值」的變化，而不是誤差的變化：
//       · setpoint 突然跳變不會產生微分突波（D kick）；
//       · 量測值上升時微分項為負（抵抗變化），下降時為正。
//     微分項經過一階低通濾波（係數 cfg.d_lpf_alpha），濾波器從 0 開始。
//   - 建構後或 reset 後的第一次有效 update 沒有「上一次量測」，微分項為 0。
//   - 輸出一律夾在 [out_min, out_max] 之內。
//   - 抗積分飽和（anti-windup），兩條都要滿足：
//       · 限幅前的總輸出已超過上限、且 e > 0（或已低於下限、且 e < 0）時，
//         這一次不累積積分；
//       · i_term() 本身也永遠在 [out_min, out_max] 之內。
//     效果：長時間飽和後誤差反向，輸出要在幾個週期內就離開飽和。
//   - 積分與輸出的先後（本專案的約定，測試的預期值依此算出）：
//     每次有效 update，先決定這一步的積分要不要累積（用「累積前」的
//     未限幅輸出判斷上面的抗飽和條件）；允許的話，先把這一步的積分量
//     加進 i_term，這一步的輸出 = P + 「更新後」的 i_term + D，最後限幅。
//     也就是說，這一步的誤差會立刻反映在這一步的積分貢獻裡。
//   - dt_s <= 0（或 dt_s 不是有效數字，例如 NaN）：不改任何內部狀態，
//     回傳「比例項 + 目前積分項」夾到 [out_min, out_max] 的結果（沒有微分項）。
//     輸出絕不能是 NaN 或 inf。
//   - 正負方向對稱：setpoint 取負號，輸出大小相同、方向相反。
class Pid {
 public:
  explicit Pid(const PidConfig& cfg);

  // 清掉積分項與微分歷史（上一次量測、濾波後的微分），回到剛建構好的狀態。
  void reset();

  // 每個控制週期呼叫一次。
  // setpoint：目標值 [rad/s]
  // measurement：量測值 [rad/s]
  // dt_s：距離上一次 update（或 reset）的時間 [s]
  // 回傳：控制輸出 [duty]，在 [out_min, out_max] 之內
  float update(float setpoint, float measurement, float dt_s);

  // 目前的積分貢獻（已乘 ki）[duty]
  float i_term() const;

 private:
  PidConfig cfg_;
  float i_term_;            // 積分貢獻（已乘 ki）[duty]
  float prev_measurement_;  // 上一次有效 update 的量測值 [rad/s]
  float d_filtered_;        // 濾波後的微分貢獻 [duty]
  bool has_prev_;           // prev_measurement_ 是否有效
};

}  // namespace chassis
