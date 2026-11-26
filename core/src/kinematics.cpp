// 階段 3：差速運動學（使用者要寫的檔案）
//
// 這個檔案是「車體」與「車輪」之間的翻譯官。上層（之後的運動控制器、遙控）
// 只想說「以多快的速度前進、以多快的角速度轉彎」，但馬達只聽得懂
// 「左輪幾 rad/s、右輪幾 rad/s」。逆運動學把前者翻成後者，交給兩個輪速 PID；
// 正運動學反過來，把量到的兩輪速度翻回車體速度，用來檢查車子實際怎麼動。
//
// 標記 TODO(你) 的地方由你完成。
// 正負號慣例與行為約定寫在 core/include/chassis/kinematics.hpp，請先讀那份註解。
// 寫完後執行：ctest --preset default -L stage3
#include "chassis/kinematics.hpp"

namespace chassis {

// ---------------------------------------------------------------------------
// inverse_kinematics
//
// 角色：每個控制週期把「目標車體速度」換成「左右輪目標角速度」，
//       結果直接當成兩個輪速 PID 的 setpoint。
// 輸入：
//   geom.wheel_radius_m — 車輪半徑 [m]（預設 0.0325）
//   geom.track_width_m  — 輪距，左右輪接地點距離 [m]（預設 0.20）
//   twist.v_m_s         — 目標前進線速度 [m/s]，正值 = 往車頭方向
//   twist.omega_rad_s   — 目標偏航角速度 [rad/s]，正值 = 逆時針（向左轉）
// 輸出：
//   WheelSpeeds — 左右輪目標角速度 [rad/s]，正值 = 該輪往前滾。
// 想一想：
//   - 車子原地向左轉時，左右輪各自的接地點在畫什麼樣的路徑？哪一邊往前、
//     哪一邊往後？它們離旋轉中心多遠？
//   - 「輪緣走了多遠」和「輪子轉了多少角度」之間差了哪個幾何量？
// 邊界情況：
//   - twist 全為 0：兩輪都是 0。
//   - 倒車（v < 0）與前進要對稱；向右轉（ω < 0）與向左轉要對稱。
//   - 幾何參數假設都 > 0（呼叫端保證），不需要額外檢查。
// ---------------------------------------------------------------------------
WheelSpeeds inverse_kinematics(const DiffDriveGeometry& geom,
                               const BodyTwist& twist) {
  // TODO(你)
  (void)geom;   // 寫好之後刪掉這兩行（只是為了讓空殼編譯時不出現「未使用參數」警告）
  (void)twist;
  return WheelSpeeds{0.0f, 0.0f};
}

// ---------------------------------------------------------------------------
// forward_kinematics
//
// 角色：把兩輪的（量測或目標）角速度換回車體速度；它是 inverse_kinematics
//       的反函數，也是里程計（階段 4）背後同一套幾何關係。
// 輸入：
//   geom.wheel_radius_m — 車輪半徑 [m]
//   geom.track_width_m  — 輪距 [m]
//   wheels.left_rad_s   — 左輪角速度 [rad/s]，正值 = 往前滾
//   wheels.right_rad_s  — 右輪角速度 [rad/s]，正值 = 往前滾
// 輸出：
//   BodyTwist — 車體前進線速度 [m/s] 與偏航角速度 [rad/s]（逆時針為正）。
// 想一想：
//   - 兩輪一樣快時車子怎麼動？一快一慢時呢？右輪比較快時，車頭往哪邊偏？
// 邊界情況：
//   - 兩輪相同：ω 必須剛好是 0（直走）。
//   - 兩輪大小相同、方向相反：v 必須剛好是 0（原地轉）。
//   - 對任意 twist t，forward_kinematics(geom, inverse_kinematics(geom, t))
//     要還原出 t（測試會檢查）。
// ---------------------------------------------------------------------------
BodyTwist forward_kinematics(const DiffDriveGeometry& geom,
                             const WheelSpeeds& wheels) {
  // TODO(你)
  (void)geom;    // 寫好之後刪掉這兩行（只是為了讓空殼編譯時不出現「未使用參數」警告）
  (void)wheels;
  return BodyTwist{0.0f, 0.0f};
}

}  // namespace chassis
