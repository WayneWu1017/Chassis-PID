#pragma once

#include "chassis/kinematics.hpp"
#include "chassis/odometry.hpp"
#include "chassis/slew_rate_limiter.hpp"

namespace chassis {

// 運動控制器設定
struct MotionConfig {
  float v_max_m_s;         // 最大線速度 [m/s]，須 > 0
  float a_max_m_s2;        // 最大線加速度 [m/s²]，須 > 0
  float omega_max_rad_s;   // 最大角速度 [rad/s]，須 > 0
  float alpha_max_rad_s2;  // 最大角加速度 [rad/s²]，須 > 0（只用在轉彎）
  float kp_dist;           // 直走：距離比例增益 [(m/s)/m] = [1/s]
  float kp_heading;        // 直走：航向修正比例增益 [(rad/s)/rad] = [1/s]
  float kp_theta;          // 轉彎：角度比例增益 [(rad/s)/rad] = [1/s]
  float dist_tol_m;        // 直走完成門檻：剩餘距離的絕對值小於它 [m]
  float angle_tol_rad;     // 轉彎完成門檻：剩餘角度的絕對值小於它 [rad]
};

// 運動控制器：把「直走 d 公尺」「原地轉 θ」這種指令，配合里程計的位姿回授，
// 變成每個控制週期的車體速度命令 BodyTwist（再交給逆運動學 → 輪速 PID）。
// 一次只執行一個指令；呼叫 start_straight / start_turn 會取代目前的指令。
//
// 行為約定（測試依此檢查）：
//   共通：
//   - 建構後還沒有指令：done() 為真，update 回傳 v = 0、ω = 0。
//   - start_* 之後 done() 為假；start_* 假設車子從靜止開始（內部的兩個
//     速率限制器歸零）。
//   - 達到完成條件的那一次 update，done() 變成真並回傳 0；之後每次 update
//     都回傳 0、done() 維持真，直到下一次 start_*。
//   - dt_s <= 0 或 NaN：不能產生 NaN/inf；經過速率限制的那個量維持上一次的值。
//   直走（start_straight）：
//   - 「已前進距離」= 從起點到目前位置的位移，投影在「起始航向」上的長度
//     （側向偏移不算）。剩餘距離 d = distance_m − 已前進距離；
//     distance_m < 0 代表倒車，與前進完全對稱。
//   - 完成條件：|d| < dist_tol_m。
//   - 線速度：目標與 d 成正比（比例 kp_dist），大小不超過 v_max_m_s；
//     再經過 a_max_m_s2 的加速度限制（SlewRateLimiter）才輸出。
//     走過頭時 d < 0，速度命令變成負的（往回走）。
//   - 角速度：維持起始航向。與「起始航向 − 目前航向」（用 wrap_angle
//     正規化到 (-π, π]）成正比（比例 kp_heading），大小不超過
//     omega_max_rad_s；不經過角加速度限制。
//   轉彎（start_turn）：
//   - 目標航向 = 起始航向 + angle_rad，正規化到 (-π, π]。
//   - 剩餘角度 err = 「目標航向 − 目前航向」正規化到 (-π, π]；所以永遠走
//     比較近的那一邊（例如 170° 再轉 +90°，是往正方向轉 90°，不是反向轉 270°）。
//   - 完成條件：|err| < angle_tol_rad。
//   - 角速度：與 err 成正比（比例 kp_theta），大小不超過 omega_max_rad_s；
//     再經過 alpha_max_rad_s2 的角加速度限制才輸出。線速度一律為 0。
class MotionController {
 public:
  explicit MotionController(const MotionConfig& cfg);

  // 開始「沿 start 的航向直走 distance_m」。
  // start：起始位姿 [m, m, rad]（通常是當下的里程計位姿）
  // distance_m：要走的距離 [m]，正值 = 往車頭方向，負值 = 倒車
  void start_straight(const Pose2D& start, float distance_m);

  // 開始「原地轉 angle_rad」。
  // start：起始位姿 [m, m, rad]
  // angle_rad：要轉的角度 [rad]，正值 = 逆時針（向左轉）。
  //   一次轉彎指令的 |angle_rad| 應 ≤ π：目標角會被正規化，超過 π 會走
  //   另一邊較近的方向（例如 +270° 實際會變成往負方向轉 90°）。
  void start_turn(const Pose2D& start, float angle_rad);

  // 每個控制週期呼叫一次。
  // current：目前位姿估測（里程計）[m, m, rad]
  // dt_s：距離上一次 update（或 start_*）的時間 [s]
  // 回傳：車體速度命令 [m/s, rad/s]
  BodyTwist update(const Pose2D& current, float dt_s);

  // 目前的指令是否已完成（沒有指令時也為真）
  bool done() const;

 private:
  enum class Mode { kIdle, kStraight, kTurn };

  MotionConfig cfg_;
  Mode mode_;                       // 目前執行的指令種類
  Pose2D start_;                    // 指令開始時的位姿 [m, m, rad]
  float distance_m_;                // 直走：要走的距離 [m]（負值 = 倒車）
  float target_theta_rad_;          // 轉彎：目標航向 [rad]，在 (-π, π]
  bool done_;                       // 目前指令是否已完成
  SlewRateLimiter v_limiter_;       // 線速度的加速度限制（速率 a_max_m_s2）
  SlewRateLimiter omega_limiter_;   // 角速度的角加速度限制（速率 alpha_max_rad_s2）
};

}  // namespace chassis
