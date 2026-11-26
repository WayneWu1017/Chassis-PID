#pragma once

namespace chassis {

// 座標與正負號慣例（整個底盤共用）：
//   - 車體座標：x 朝車頭正前方、y 朝車身左側。
//   - 角度 θ / 角速度 ω：逆時針（從上往下看）為正；ω > 0 = 車子向左轉。
//   - 車輪角速度：正值 = 這個輪子讓車子「往前」滾的方向（左右輪一致，
//     不管馬達實際裝的方向；裝反的問題在硬體層處理）。

// 差速底盤的幾何參數
struct DiffDriveGeometry {
  float wheel_radius_m;  // 車輪半徑 [m]，須 > 0（預設 0.0325）
  float track_width_m;   // 輪距：左右兩輪接地點之間的距離 [m]，須 > 0（預設 0.20）
};

// 左右兩輪的角速度
struct WheelSpeeds {
  float left_rad_s;   // 左輪角速度 [rad/s]，正值 = 往前滾
  float right_rad_s;  // 右輪角速度 [rad/s]，正值 = 往前滾
};

// 車體速度（車體座標下的「扭轉」twist）
struct BodyTwist {
  float v_m_s;        // 前進線速度 [m/s]，正值 = 往車頭方向
  float omega_rad_s;  // 偏航角速度 [rad/s]，正值 = 逆時針（向左轉）
};

// 逆運動學：由「想要的車體速度」算出「兩輪該轉多快」。
// geom：底盤幾何；twist：目標車體速度 [m/s, rad/s]
// 回傳：左右輪目標角速度 [rad/s]，交給兩個輪速 PID 當 setpoint。
// 行為約定（測試依此檢查）：
//   - 只有前進（ω = 0）：兩輪角速度相同，且輪緣線速度等於 v。
//   - 原地旋轉（v = 0）：兩輪大小相同、方向相反；ω > 0 時右輪往前、左輪往後。
//   - 對 twist 是線性的：v 與 ω 同時取負號，兩輪都取負號（倒車與前進對稱）。
//   - 與 forward_kinematics 互為反函數：forward(inverse(t)) == t。
WheelSpeeds inverse_kinematics(const DiffDriveGeometry& geom,
                               const BodyTwist& twist);

// 正運動學：由「兩輪實際轉多快」算出「車體實際的速度」。
// geom：底盤幾何；wheels：左右輪角速度 [rad/s]
// 回傳：車體速度 [m/s, rad/s]。
// 行為約定：
//   - 兩輪相同：ω = 0，車子直走。
//   - 兩輪大小相同、方向相反：v = 0，原地旋轉；右輪往前時 ω > 0。
//   - 與 inverse_kinematics 互為反函數：inverse(forward(w)) == w。
BodyTwist forward_kinematics(const DiffDriveGeometry& geom,
                             const WheelSpeeds& wheels);

}  // namespace chassis
