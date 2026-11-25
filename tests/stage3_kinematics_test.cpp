// [stage3] 階段 3：差速運動學測試
#include "doctest/doctest.h"

#include "chassis/kinematics.hpp"

namespace {

// 預設硬體：輪徑 65 mm（r = 0.0325 m）、輪距 0.20 m
const chassis::DiffDriveGeometry kGeom{0.0325f, 0.20f};

}  // namespace

TEST_CASE("straight: v=0.325 -> both wheels 10 rad/s") {
  const chassis::WheelSpeeds w =
      chassis::inverse_kinematics(kGeom, chassis::BodyTwist{0.325f, 0.0f});
  // 0.325 m/s ÷ 0.0325 m = 10 rad/s，兩輪一樣
  CHECK(w.left_rad_s == doctest::Approx(10.0f));
  CHECK(w.right_rad_s == doctest::Approx(10.0f));
}

TEST_CASE("spin: omega=1 -> left -3.0769, right +3.0769") {
  const chassis::WheelSpeeds w =
      chassis::inverse_kinematics(kGeom, chassis::BodyTwist{0.0f, 1.0f});
  // 向左原地轉：右輪往前、左輪往後；輪緣離中心 0.10 m → 0.10 / 0.0325
  CHECK(w.left_rad_s == doctest::Approx(-3.0769f).epsilon(1e-4));
  CHECK(w.right_rad_s == doctest::Approx(3.0769f).epsilon(1e-4));
}

TEST_CASE("reverse and right turn are symmetric") {
  const chassis::WheelSpeeds fwd =
      chassis::inverse_kinematics(kGeom, chassis::BodyTwist{0.2f, 0.7f});
  const chassis::WheelSpeeds rev =
      chassis::inverse_kinematics(kGeom, chassis::BodyTwist{-0.2f, -0.7f});
  // 對照組：確認不是全 0
  CHECK(fwd.left_rad_s != doctest::Approx(0.0f));
  CHECK(fwd.right_rad_s > fwd.left_rad_s);  // ω > 0：右輪比左輪快
  CHECK(rev.left_rad_s == doctest::Approx(-fwd.left_rad_s));
  CHECK(rev.right_rad_s == doctest::Approx(-fwd.right_rad_s));
}

TEST_CASE("forward: equal wheels go straight, right faster turns left") {
  const chassis::BodyTwist straight =
      chassis::forward_kinematics(kGeom, chassis::WheelSpeeds{10.0f, 10.0f});
  CHECK(straight.v_m_s == doctest::Approx(0.325f));
  CHECK(straight.omega_rad_s == doctest::Approx(0.0f));

  // 左 2、右 4 rad/s：輪緣 0.065、0.13 m/s → v = 0.0975 m/s、ω = 0.065/0.20
  const chassis::BodyTwist turn =
      chassis::forward_kinematics(kGeom, chassis::WheelSpeeds{2.0f, 4.0f});
  CHECK(turn.v_m_s == doctest::Approx(0.0975f));
  CHECK(turn.omega_rad_s == doctest::Approx(0.325f));
}

TEST_CASE("forward(inverse(t)) == t") {
  const chassis::BodyTwist t{0.2f, 0.7f};
  const chassis::BodyTwist back = chassis::forward_kinematics(
      kGeom, chassis::inverse_kinematics(kGeom, t));
  CHECK(back.v_m_s == doctest::Approx(t.v_m_s).epsilon(1e-5));
  CHECK(back.omega_rad_s == doctest::Approx(t.omega_rad_s).epsilon(1e-5));
}
