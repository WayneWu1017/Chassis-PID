#pragma once

namespace sim {

// 直流有刷減速馬達的參數。除了 gear_ratio，全部是「馬達軸側」（減速箱之前）的量。
struct MotorParams {
  double supply_v;              // 供電電壓 [V]；PWM 佔空比 1.0 時加在馬達上的電壓
  double resistance_ohm;        // 電樞電阻 R [Ω]
  double inductance_h;          // 電樞電感 L [H]
  double kt_nm_per_a;           // 扭矩常數 kt [N·m/A]：每安培電流產生多少扭矩
  double ke_v_s_per_rad;        // 反電動勢常數 ke [V·s/rad]：每 rad/s 轉速產生多少反向電壓
  double rotor_inertia_kgm2;    // 轉子（含減速箱馬達側）轉動慣量 [kg·m²]
  double viscous_nm_s_per_rad;  // 黏滯摩擦係數 b [N·m·s/rad]：摩擦扭矩與轉速成正比的部分
  double coulomb_nm;            // 庫倫（乾）摩擦扭矩 Tc [N·m]：大小固定、方向永遠和轉動相反
  double gear_ratio;            // 減速比 N（無單位）：馬達轉 N 圈，輪子轉 1 圈
};

// 直流馬達 + 減速箱的動態模型（電氣 + 機械），輸出在「輪子側」。
//
// 狀態量：電流 i [A]、馬達軸轉速 ω_m [rad/s]、輪子角度 θ_w [rad]。
//
// 電氣方程式（電樞迴路，克希荷夫電壓定律）：
//   L·di/dt = V − R·i − ke·ω_m
//     V        外加電壓 [V]（由 PWM 決定）
//     R·i      電阻上的壓降 [V]
//     ke·ω_m   反電動勢 [V]：馬達轉越快，抵銷的電壓越多 → 這就是為什麼馬達有最高轉速
//     L·di/dt  電感上的壓降 [V]：電流不能瞬間改變，時間常數 L/R ≈ 0.4 ms（很快）
//
// 機械方程式（馬達軸，牛頓第二定律的轉動版 J·α = ΣT）：
//   J_tot·dω_m/dt = kt·i − b·ω_m − Tc·sign(ω_m) − T_load/N
//     kt·i          電磁扭矩 [N·m]：電流產生的驅動力
//     b·ω_m         黏滯摩擦 [N·m]：越快阻力越大（軸承油、風阻）
//     Tc·sign(ω_m)  庫倫摩擦 [N·m]：只看方向、不看大小的固定阻力
//     T_load/N      輪子上的外加負載扭矩 T_load [N·m] 經過減速箱折算回馬達軸（除以 N）
//     J_tot         折算到馬達軸的總慣量 = rotor_inertia + extra_wheel_inertia / N²
//                   （輪子側的慣量經過減速箱折算時要除以 N²：轉速放大 N 倍、扭矩縮小 N 倍）
//
// 靜摩擦（避免 sign(0) 造成在零速附近抖動或慢慢爬行）：
//   若 |ω_m| < 1e-3 rad/s 且「想讓它轉的扭矩」|kt·i − b·ω_m − T_load/N| ≤ Tc，
//   就視為卡住：ω_m = 0、角加速度 = 0。
//   （brief 的條件只寫 kt·i − b·ω_m；這裡把負載也算進去，負載為 0 時兩者完全相同，
//    但負載夠大時輪子會被「推動」，這才符合物理。）
//
// 輪子側的量：ω_wheel = ω_m / N、θ_wheel 由 ω_wheel 積分而來。
class DcMotor {
 public:
  // params：馬達參數（馬達軸側）
  // extra_wheel_inertia_kgm2：掛在「輪子側」的額外慣量 [kg·m²]（例如分攤到這個輪子的車重），
  //                           0 表示空載（輪子懸空）
  explicit DcMotor(const MotorParams& params, double extra_wheel_inertia_kgm2);

  // 往前積分一步（半隱式 Euler：先用舊 ω 更新 i，再用新 i 更新 ω，最後用新 ω 更新角度）。
  // voltage_v：加在馬達上的電壓 [V]，正值讓輪子往正方向轉
  // load_torque_wheel_nm：輪子側的負載扭矩 [N·m]；正值朝「負方向」作用（例如前進時上坡）
  // dt_s：步長 [s]；應 ≤ 1e-4 s（電氣時間常數只有約 0.4 ms），dt_s ≤ 0 時不做事
  void step(double voltage_v, double load_torque_wheel_nm, double dt_s);

  double wheel_speed_rad_s() const;  // 輪子轉速 [rad/s]
  double wheel_angle_rad() const;    // 輪子累積角度 [rad]（不正規化，可超過 2π）
  double current_a() const;          // 電樞電流 [A]

 private:
  MotorParams p_;
  double total_inertia_kgm2_;  // 折算到馬達軸的總慣量 J_tot [kg·m²]
  double current_a_ = 0.0;     // 電流 i [A]
  double motor_speed_rad_s_ = 0.0;  // 馬達軸轉速 ω_m [rad/s]
  double wheel_angle_rad_ = 0.0;    // 輪子角度 θ_w [rad]
};

}  // namespace sim
