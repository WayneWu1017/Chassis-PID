#include "sim/diff_drive_plant.hpp"

#include <algorithm>
#include <cmath>

#include "sim/encoder.hpp"
#include "sim/pwm.hpp"

namespace sim {

namespace {

constexpr double kSubstepS = 1e-4;  // 物理子步上限 [s]（10 kHz）

// 每個輪子分擔的車重慣量（輪子側）[kg·m²]：半台車的質量 × r²
double wheel_share_inertia(double mass_kg, double radius_m) {
  return mass_kg * radius_m * radius_m / 2.0;
}

}  // namespace

DiffDrivePlant::DiffDrivePlant(const PlantParams& params)
    : p_(params),
      left_(params.left, wheel_share_inertia(params.vehicle_mass_kg, params.wheel_radius_left_m)),
      right_(params.right, wheel_share_inertia(params.vehicle_mass_kg, params.wheel_radius_right_m)) {}

void DiffDrivePlant::step(double duty_left, double duty_right, double dt_s) {
  if (!(dt_s > 0.0)) return;

  // 一個控制週期內 PWM 命令固定（零階保持），先換成電壓
  const double v_left = pwm_duty_to_voltage(duty_left, p_.left.supply_v, p_.pwm_bits);
  const double v_right = pwm_duty_to_voltage(duty_right, p_.right.supply_v, p_.pwm_bits);

  // 切成 n 個等長子步，每步 h ≤ 1e-4 s（減掉 1e-9 避免 0.01/1e-4 的捨入誤差多切一步）
  const int n = std::max(1, static_cast<int>(std::ceil(dt_s / kSubstepS - 1e-9)));
  const double h = dt_s / n;

  for (int k = 0; k < n; ++k) {
    left_.step(v_left, load_left_nm_, h);
    right_.step(v_right, load_right_nm_, h);

    // 輪子線速度 [m/s] = 輪半徑 × 輪轉速
    const double wl_r = p_.wheel_radius_left_m * left_.wheel_speed_rad_s();
    const double wr_r = p_.wheel_radius_right_m * right_.wheel_speed_rad_s();
    const double v = (wr_r + wl_r) / 2.0;                // 車體前進速度 [m/s]
    const double omega = (wr_r - wl_r) / p_.track_width_m;  // 車體角速度 [rad/s]

    // 中點法：用這一小段時間「中間」的航向前進，比用起點航向準
    const double heading_mid = pose_.theta_rad + omega * h / 2.0;
    pose_.x_m += v * std::cos(heading_mid) * h;
    pose_.y_m += v * std::sin(heading_mid) * h;
    pose_.theta_rad += omega * h;
  }
}

void DiffDrivePlant::set_load_torque_nm(double left_wheel, double right_wheel) {
  load_left_nm_ = left_wheel;
  load_right_nm_ = right_wheel;
}

int32_t DiffDrivePlant::left_count() const {
  return encoder_counts(left_.wheel_angle_rad(), p_.counts_per_wheel_rev);
}

int32_t DiffDrivePlant::right_count() const {
  return encoder_counts(right_.wheel_angle_rad(), p_.counts_per_wheel_rev);
}

double DiffDrivePlant::left_speed_rad_s() const { return left_.wheel_speed_rad_s(); }

double DiffDrivePlant::right_speed_rad_s() const { return right_.wheel_speed_rad_s(); }

const TruePose& DiffDrivePlant::pose() const { return pose_; }

}  // namespace sim
