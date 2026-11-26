#include "sim/dc_motor.hpp"

#include <cmath>

namespace sim {

namespace {

// 低於這個轉速 [rad/s]（馬達軸側）就檢查是否被靜摩擦卡住
constexpr double kStictionSpeedRadS = 1e-3;

double sign_of(double x) { return (x > 0.0) - (x < 0.0); }

}  // namespace

DcMotor::DcMotor(const MotorParams& params, double extra_wheel_inertia_kgm2)
    : p_(params),
      // 輪子側慣量折算到馬達軸：除以 N²
      total_inertia_kgm2_(params.rotor_inertia_kgm2 +
                          extra_wheel_inertia_kgm2 / (params.gear_ratio * params.gear_ratio)) {}

void DcMotor::step(double voltage_v, double load_torque_wheel_nm, double dt_s) {
  if (!(dt_s > 0.0)) return;

  // --- 電氣：L·di/dt = V − R·i − ke·ω_m（用「舊」的 ω_m）---
  const double back_emf_v = p_.ke_v_s_per_rad * motor_speed_rad_s_;  // 反電動勢 [V]
  const double di_dt = (voltage_v - p_.resistance_ohm * current_a_ - back_emf_v) / p_.inductance_h;
  current_a_ += di_dt * dt_s;

  // --- 機械：J_tot·dω_m/dt = kt·i − b·ω_m − Tc·sign(ω_m) − T_load/N（用「新」的 i）---
  const double motor_torque_nm = p_.kt_nm_per_a * current_a_;               // 電磁扭矩 [N·m]
  const double viscous_nm = p_.viscous_nm_s_per_rad * motor_speed_rad_s_;   // 黏滯摩擦 [N·m]
  const double load_nm = load_torque_wheel_nm / p_.gear_ratio;              // 負載折算到馬達軸 [N·m]
  const double drive_nm = motor_torque_nm - viscous_nm - load_nm;           // 庫倫摩擦以外的合扭矩 [N·m]

  if (std::fabs(motor_speed_rad_s_) < kStictionSpeedRadS && std::fabs(drive_nm) <= p_.coulomb_nm) {
    // 靜摩擦卡住：推不動就完全不動（不爬行、不抖動）
    motor_speed_rad_s_ = 0.0;
  } else {
    // 庫倫摩擦方向：在轉就和轉向相反；剛好靜止（剛脫離靜摩擦）時和合扭矩方向相反
    const double dir = (motor_speed_rad_s_ != 0.0) ? sign_of(motor_speed_rad_s_) : sign_of(drive_nm);
    const double accel = (drive_nm - p_.coulomb_nm * dir) / total_inertia_kgm2_;  // [rad/s²]
    const double new_speed = motor_speed_rad_s_ + accel * dt_s;
    // 若這一步讓轉速「跨過 0」（變號），代表摩擦把它煞停了：停在 0，
    // 下一步再由靜摩擦條件決定要不要往反方向起步。避免在 0 附近來回抖動。
    if (motor_speed_rad_s_ != 0.0 && sign_of(new_speed) != sign_of(motor_speed_rad_s_)) {
      motor_speed_rad_s_ = 0.0;
    } else {
      motor_speed_rad_s_ = new_speed;
    }
  }

  // --- 角度：用「新」的 ω 積分（半隱式 Euler）；輪子轉速 = 馬達轉速 / N ---
  wheel_angle_rad_ += (motor_speed_rad_s_ / p_.gear_ratio) * dt_s;
}

double DcMotor::wheel_speed_rad_s() const { return motor_speed_rad_s_ / p_.gear_ratio; }

double DcMotor::wheel_angle_rad() const { return wheel_angle_rad_; }

double DcMotor::current_a() const { return current_a_; }

}  // namespace sim
