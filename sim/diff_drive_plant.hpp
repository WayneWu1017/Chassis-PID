#pragma once

#include <cstdint>

#include "sim/dc_motor.hpp"

namespace sim {

// 整台差速車的參數。左右可以設得不一樣，用來模擬「兩顆馬達不完全相同」。
struct PlantParams {
  MotorParams left;              // 左馬達參數
  MotorParams right;             // 右馬達參數
  double wheel_radius_left_m;    // 左輪半徑 [m]
  double wheel_radius_right_m;   // 右輪半徑 [m]
  double track_width_m;          // 輪距：左右輪接地點之間的距離 [m]
  double vehicle_mass_kg;        // 整台車質量 [kg]
  int32_t counts_per_wheel_rev;  // 編碼器每輪轉一圈的計數 [counts]
  int pwm_bits;                  // PWM 解析度 [bit]
};

// 真實位姿（模擬器的「上帝視角」，控制器看不到，只用來和里程計比較）。
// 座標：x 朝車子起始的正前方、y 朝左、θ 逆時針為正。
struct TruePose {
  double x_m;        // [m]
  double y_m;        // [m]
  double theta_rad;  // 航向 [rad]；連續累積、「不」正規化到 (−π, π]（原地轉幾圈就是幾個 2π）
};

// 差速車模擬器：兩顆 DcMotor + 車體運動學 + 編碼器 + PWM。
//
// 每次 step(dt) 內部切成 1e-4 s 的物理子步（10 kHz），每個子步：
//   1. 兩顆馬達各自積分（半隱式 Euler，見 DcMotor）
//   2. 車體運動學（輪子不打滑）：
//        v = (r_R·ω_R + r_L·ω_L) / 2        車體前進速度 [m/s]
//        ω = (r_R·ω_R − r_L·ω_L) / track     車體角速度 [rad/s]
//   3. 用中點航向 θ + ω·h/2 積分位置：x += v·cos(·)·h、y += v·sin(·)·h，θ += ω·h
//
// 車重的影響（AI 的簡化判斷）：每個輪子分擔「半台車的平移慣量」，
//   extra_wheel_inertia = m · r² / 2 [kg·m²]（質量 m 換算成輪子轉動慣量要乘 r²，兩輪各一半），
//   加到該輪馬達的慣量上；車體「轉動」慣量造成的左右輪耦合忽略不計。
//   所以左右輪在模擬裡彼此獨立，只透過運動學合成車體運動。
class DiffDrivePlant {
 public:
  explicit DiffDrivePlant(const PlantParams& params);

  // 以佔空比驅動兩輪並往前推進 dt_s。
  // duty_left / duty_right：佔空比 [duty]，範圍 [-1, 1]（超出會被夾住），經 PWM 量化成電壓
  // dt_s：推進的時間 [s]（通常是控制週期 0.01 s）；內部切成 ≤ 1e-4 s 的子步；dt_s ≤ 0 時不做事
  void step(double duty_left, double duty_right, double dt_s);

  // 設定輪子側的負載擾動扭矩 [N·m]（正值朝負方向作用，例如前進時上坡），持續生效直到再次設定；預設 0
  void set_load_torque_nm(double left_wheel, double right_wheel);

  int32_t left_count() const;   // 左輪編碼器計數 [counts]
  int32_t right_count() const;  // 右輪編碼器計數 [counts]
  double left_speed_rad_s() const;   // 左輪真實轉速 [rad/s]
  double right_speed_rad_s() const;  // 右輪真實轉速 [rad/s]
  const TruePose& pose() const;      // 真實位姿

 private:
  PlantParams p_;
  DcMotor left_;
  DcMotor right_;
  double load_left_nm_ = 0.0;   // 左輪負載扭矩 [N·m]
  double load_right_nm_ = 0.0;  // 右輪負載扭矩 [N·m]
  TruePose pose_{0.0, 0.0, 0.0};
};

}  // namespace sim
