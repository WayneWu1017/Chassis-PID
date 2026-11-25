#pragma once
// 所有馬達、車體（模擬器）預設參數都集中在這裡。
// 換成實際的馬達或車子時，只改這個檔案（控制器的預設值在 controller_params.hpp）。

#include "sim/diff_drive_plant.hpp"

namespace config {

// 預設硬體：JGB37-520 12 V 減速馬達（減速比 30）+ 霍爾編碼器，輪徑 65 mm，輪距 0.20 m。
//
// 由這組參數可以手算出（也是 sim 測試在驗證的）：
//   空載最高轉速：kt·(V − ke·ω)/R = b·ω + Tc
//     → ω_m ≈ (0.033 − 0.0012) / (3.025e-5 + 1e-6) ≈ 1018 rad/s（馬達軸）
//     → 輪子 ≈ 1018 / 30 ≈ 33.9 rad/s ≈ 324 rpm
//   機械時間常數（含車重）：τ ≈ J_tot·R / (kt·ke + b·R)
//     J_tot = 3e-6 + (3.0·0.0325²/2)/30² ≈ 4.76e-6 kg·m²
//     → τ ≈ 4.76e-6·4 / (1.21e-4 + 4e-6) ≈ 0.15 s
//   電氣時間常數：L/R = 1.5e-3/4 ≈ 0.4 ms（比機械快很多，所以物理子步要 1e-4 s）
inline sim::MotorParams default_motor() {
  sim::MotorParams m{};
  m.supply_v = 12.0;               // [V]
  m.resistance_ohm = 4.0;          // [Ω]
  m.inductance_h = 1.5e-3;         // [H]
  m.kt_nm_per_a = 0.011;           // [N·m/A]
  m.ke_v_s_per_rad = 0.011;        // [V·s/rad]（SI 單位下 kt 與 ke 數值相等）
  m.rotor_inertia_kgm2 = 3e-6;     // [kg·m²]
  m.viscous_nm_s_per_rad = 1e-6;   // [N·m·s/rad]
  m.coulomb_nm = 1.2e-3;           // [N·m]
  m.gear_ratio = 30.0;             // [-]
  return m;
}

// 預設差速車（左右完全相同）
inline sim::PlantParams default_plant() {
  sim::PlantParams p{};
  p.left = default_motor();
  p.right = default_motor();
  p.wheel_radius_left_m = 0.0325;   // [m]（輪徑 65 mm）
  p.wheel_radius_right_m = 0.0325;  // [m]
  p.track_width_m = 0.20;           // [m]
  p.vehicle_mass_kg = 3.0;          // [kg]
  p.counts_per_wheel_rev = 1320;    // [counts]（11 PPR × 4 倍頻 × 減速比 30）
  p.pwm_bits = 10;                  // [bit]
  return p;
}

}  // namespace config
