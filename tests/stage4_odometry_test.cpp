// [stage4] 階段 4：輪式里程計測試
#include "doctest/doctest.h"

#include <cmath>

#include "chassis/odometry.hpp"

namespace {

constexpr float kPi = 3.14159265358979f;  // π [rad]
constexpr float kR = 0.0325f;             // 輪半徑 [m]
constexpr float kTrack = 0.20f;           // 輪距 [m]

const chassis::DiffDriveGeometry kGeom{kR, kTrack};

// 原地轉 90° 時每個輪子要轉的角度 [rad]：輪緣走 (π/2)·(輪距/2)，再除以輪半徑
const float kQuarterSpinRad = (kPi / 2.0f) * (kTrack / 2.0f) / kR;

}  // namespace

TEST_CASE("straight 10 rad each wheel -> x = 0.325, y = 0, theta = 0") {
  chassis::Odometry odo(kGeom);
  odo.update(10.0f, 10.0f);
  CHECK(odo.pose().x_m == doctest::Approx(0.325f));
  CHECK(std::fabs(odo.pose().y_m) < 1e-6f);
  CHECK(std::fabs(odo.pose().theta_rad) < 1e-6f);
}

TEST_CASE("spin quarter turn in 100 small steps -> theta = pi/2, |x|,|y| < 1e-4") {
  chassis::Odometry odo(kGeom);
  const float step = kQuarterSpinRad / 100.0f;
  for (int k = 0; k < 100; ++k) {
    odo.update(-step, +step);  // 右輪往前、左輪往後 → 向左轉
  }
  CHECK(odo.pose().theta_rad == doctest::Approx(kPi / 2.0f).epsilon(1e-4));
  CHECK(std::fabs(odo.pose().x_m) < 1e-4f);
  CHECK(std::fabs(odo.pose().y_m) < 1e-4f);
}

TEST_CASE("quarter arc of radius 0.5 m ends near (0.5, 0.5)") {
  // 以 0.5 m 半徑向左轉 1/4 圈：左輪走半徑 0.4 m 的弧、右輪走 0.6 m 的弧
  const float radius = 0.5f;
  const float left_total = (radius - kTrack / 2.0f) * (kPi / 2.0f) / kR;
  const float right_total = (radius + kTrack / 2.0f) * (kPi / 2.0f) / kR;
  chassis::Odometry odo(kGeom);
  for (int k = 0; k < 200; ++k) {
    odo.update(left_total / 200.0f, right_total / 200.0f);
  }
  CHECK(std::fabs(odo.pose().x_m - 0.5f) < 2e-3f);
  CHECK(std::fabs(odo.pose().y_m - 0.5f) < 2e-3f);
  CHECK(odo.pose().theta_rad == doctest::Approx(kPi / 2.0f).epsilon(1e-4));
}

TEST_CASE("single large step uses the midpoint heading") {
  // 左輪不動、右輪一步轉到讓 θ 增加 π/2：
  //   車體中心走了 0.1 · (π/2) ≈ 0.15708 m，Δθ = π/2。
  // 中點法沿 π/4 方向前進 → x = y ≈ 0.11107。
  // 對照：沿起始航向（歐拉法）會得到 (0.157, 0)；精確圓弧會得到 (0.1, 0.1)。
  const float right = (kPi / 2.0f) * kTrack / kR;
  chassis::Odometry odo(kGeom);
  odo.update(0.0f, right);
  CHECK(odo.pose().x_m == doctest::Approx(0.11107f).epsilon(1e-3));
  CHECK(odo.pose().y_m == doctest::Approx(0.11107f).epsilon(1e-3));
  CHECK(odo.pose().theta_rad == doctest::Approx(kPi / 2.0f).epsilon(1e-4));
}

TEST_CASE("theta wraps: three quarter turns -> -pi/2") {
  chassis::Odometry odo(kGeom);
  for (int k = 0; k < 3; ++k) {
    odo.update(-kQuarterSpinRad, +kQuarterSpinRad);
  }
  // 累計 +3π/2，正規化後是 -π/2
  CHECK(std::fabs(odo.pose().theta_rad - (-kPi / 2.0f)) < 1e-4f);
  CHECK(std::fabs(odo.pose().x_m) < 1e-4f);
  CHECK(std::fabs(odo.pose().y_m) < 1e-4f);
}

TEST_CASE("theta wraps across +pi: 170 deg + 90 deg -> -100 deg") {
  const float deg = kPi / 180.0f;
  chassis::Odometry odo(kGeom);
  odo.reset(chassis::Pose2D{1.0f, 2.0f, 170.0f * deg});
  odo.update(-kQuarterSpinRad, +kQuarterSpinRad);
  CHECK(std::fabs(odo.pose().theta_rad - (-100.0f * deg)) < 1e-4f);
  CHECK(odo.pose().theta_rad > -kPi);
  CHECK(odo.pose().theta_rad <= kPi);
  // 原地轉：位置不動
  CHECK(odo.pose().x_m == doctest::Approx(1.0f));
  CHECK(odo.pose().y_m == doctest::Approx(2.0f));
}

TEST_CASE("zero deltas leave the pose unchanged; motion starts from reset pose") {
  chassis::Odometry odo(kGeom);
  odo.reset(chassis::Pose2D{1.0f, -2.0f, 0.5f});
  odo.update(0.0f, 0.0f);
  CHECK(odo.pose().x_m == 1.0f);
  CHECK(odo.pose().y_m == -2.0f);
  CHECK(odo.pose().theta_rad == 0.5f);

  // 對照組：從 reset 的位姿沿 θ = 0.5 rad 前進 0.325 m
  odo.update(10.0f, 10.0f);
  CHECK(odo.pose().x_m == doctest::Approx(1.0f + 0.325f * std::cos(0.5f)));
  CHECK(odo.pose().y_m == doctest::Approx(-2.0f + 0.325f * std::sin(0.5f)));
  CHECK(odo.pose().theta_rad == doctest::Approx(0.5f));
}

TEST_CASE("reverse is symmetric to forward") {
  chassis::Odometry odo(kGeom);
  odo.update(-10.0f, -10.0f);
  CHECK(odo.pose().x_m == doctest::Approx(-0.325f));
  CHECK(std::fabs(odo.pose().y_m) < 1e-6f);
  CHECK(std::fabs(odo.pose().theta_rad) < 1e-6f);
}

TEST_CASE("unequal wheel radius in plant is invisible to odometry") {
  // 注意：這個測試描述的是「限制」，而不是錯誤。
  // 真實車子若左右輪徑不一樣（磨損、胎壓、製造誤差），兩輪轉一樣多的角度時，
  // 車子其實會慢慢偏向輪徑小的那一側。但里程計只看得到「兩輪轉過的角度」，
  // 並假設兩輪半徑都是 geom.wheel_radius_m，所以兩輪增量相同時，它永遠算出
  // θ 不變、沿直線前進——它無從得知真實車子已經在轉彎。
  // 這種系統性誤差要靠校正輪徑或外部感測器（IMU、視覺）修正，不是里程計的 bug。
  chassis::Odometry odo(kGeom);
  const float delta = 1.0f;  // 每步每輪 1 rad
  for (int k = 0; k < 50; ++k) {
    odo.update(delta, delta);
  }
  CHECK(std::fabs(odo.pose().theta_rad) < 1e-6f);
  CHECK(std::fabs(odo.pose().y_m) < 1e-6f);
  // 對照組：確實前進了 r · Δ · 步數 = 0.0325 · 1 · 50
  CHECK(odo.pose().x_m == doctest::Approx(kR * delta * 50.0f));
}
