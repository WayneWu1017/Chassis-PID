#pragma once

#include "chassis/kinematics.hpp"

namespace chassis {

// 機器人在平面上的位姿（世界座標）
// 正負號慣例與 kinematics.hpp 相同：θ = 0 時車頭朝世界 +x，逆時針為正。
struct Pose2D {
  float x_m;        // 位置 x [m]
  float y_m;        // 位置 y [m]
  float theta_rad;  // 航向 [rad]，一律落在 (-π, π]
};

// 輪式里程計：把兩輪「這一週期轉了多少角度」累加成位姿估測。
// 行為約定（測試依此檢查）：
//   - 建構後位姿為 (0, 0, 0)。
//   - 每一步的位移與轉角只由兩輪角度增量與幾何參數（輪徑、輪距）決定；
//     里程計不知道真實車子的輪徑誤差或打滑，只相信它拿到的幾何參數。
//   - 積分方式：中點法——每一步的位移沿著「這一步起始航向與結束航向的
//     中間方向」前進（不是沿起始航向，也不是精確圓弧）。
//   - θ 每一步都用 chassis::wrap_angle（units.hpp）正規化到 (-π, π]；
//     例如從 170° 再左轉 90°，θ 變成 -100°，不會累積成 260°。
//   - 兩輪增量都恰好為 0：位姿完全不變。
//   - 正負號：兩輪都往前 → 沿目前航向前進；右輪比左輪多 → θ 增加（左轉）。
class Odometry {
 public:
  explicit Odometry(const DiffDriveGeometry& geom);

  // 把位姿設成 pose（θ 會被正規化到 (-π, π]）。
  void reset(const Pose2D& pose);

  // 每個控制週期呼叫一次。
  // left_delta_rad：左輪自上一次 update 以來轉過的角度 [rad]，正值 = 往前
  // right_delta_rad：右輪自上一次 update 以來轉過的角度 [rad]，正值 = 往前
  void update(float left_delta_rad, float right_delta_rad);

  // 目前的位姿估測 [m, m, rad]
  const Pose2D& pose() const;

 private:
  DiffDriveGeometry geom_;
  Pose2D pose_;  // 目前位姿 [m, m, rad]
};

}  // namespace chassis
