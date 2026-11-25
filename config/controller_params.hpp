#pragma once
// 控制器（核心）的預設參數：輪速估測濾波、輪速 PID 增益、運動指令限制。
//
// 和 robot_params.hpp 分開放的原因：robot_params.hpp 會 include 模擬器（sim/、double），
// 而這個檔案只用核心的型別（chassis/、float），之後移植到 ESP32 也能直接拿來用，
// 不會把模擬器拉進核心的 include 關係裡。
//
// 換車子時：幾何（輪半徑、輪距、cpr）要和實際硬體一致；增益則要重新調。

#include "chassis/chassis_controller.hpp"

namespace config {

// 單一輪速迴路的預設值。
// 注意：lpf_alpha 與 PID 增益是「能用的起點，教材實驗會改它」——
// 這組預設值已用參考解答跑過驗收測試（tests/acceptance_test.cpp）驗證，符合設計 §2 的標準；做階段 1、2 的實驗時，
// 也請用 chassis_sim 的 --alpha、--kp、--ki、--kd、--d-alpha 自己改改看。
inline chassis::WheelLoopConfig default_wheel_loop() {
  chassis::WheelLoopConfig w{};
  w.est.counts_per_wheel_rev = 1320;  // [counts/rev]（11 PPR × 4 倍頻 × 減速比 30）
  w.est.lpf_alpha = 0.5f;             // [無單位] 輪速低通濾波（能用的起點，教材實驗會改它）
  w.pid.kp = 0.08f;                   // [duty/(rad/s)]（能用的起點，教材實驗會改它）
  w.pid.ki = 0.6f;                    // [duty/rad]（能用的起點，教材實驗會改它）
  w.pid.kd = 0.0f;                    // [duty·s²/rad]（能用的起點，教材實驗會改它）
  w.pid.out_min = -1.0f;              // [duty] H 橋全速反轉
  w.pid.out_max = 1.0f;               // [duty] H 橋全速正轉
  w.pid.d_lpf_alpha = 0.5f;           // [無單位] 微分項低通濾波（kd = 0 時沒有作用）
  return w;
}

// 整個底盤控制器的預設值
inline chassis::ChassisConfig default_chassis_config() {
  chassis::ChassisConfig c{};
  c.geom.wheel_radius_m = 0.0325f;  // [m]（輪徑 65 mm）
  c.geom.track_width_m = 0.20f;     // [m]
  c.left = default_wheel_loop();
  c.right = default_wheel_loop();

  // 運動指令設定（能用的起點，教材實驗會改它）。
  // 轉彎的減速要來得及：比例控制在剩餘角度 err = omega_max / kp_theta 時開始從 omega_max
  // 往下降，而以 alpha_max 煞停需要 omega_max² / (2·alpha_max) 的角度；前者要比後者大，
  // 也就是 omega_max < 2·alpha_max / kp_theta。這裡 2·8 / 4 = 4 rad/s，明顯大於
  // omega_max = 2 rad/s（剛好相等時會衝過頭）。
  c.motion.v_max_m_s = 0.3f;          // [m/s]
  c.motion.a_max_m_s2 = 0.5f;         // [m/s²]
  c.motion.omega_max_rad_s = 2.0f;    // [rad/s]
  c.motion.alpha_max_rad_s2 = 8.0f;   // [rad/s²]
  c.motion.kp_dist = 2.0f;            // [1/s]
  c.motion.kp_heading = 3.0f;         // [1/s]
  c.motion.kp_theta = 4.0f;           // [1/s]
  c.motion.dist_tol_m = 0.005f;       // [m]
  c.motion.angle_tol_rad = 0.01f;     // [rad]
  return c;
}

}  // namespace config
