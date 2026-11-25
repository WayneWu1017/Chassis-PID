// [sim] 模擬器測試：馬達、PWM、編碼器、差速車
#include "doctest/doctest.h"

#include <cmath>
#include <cstdint>
#include <vector>

#include "robot_params.hpp"
#include "sim/dc_motor.hpp"
#include "sim/diff_drive_plant.hpp"
#include "sim/encoder.hpp"
#include "sim/pwm.hpp"

namespace {

constexpr double kPi = 3.141592653589793;
constexpr double kSubstepS = 1e-4;  // 物理子步 [s]
constexpr double kControlS = 0.01;  // 控制週期 [s]

// 以控制週期 dt 讓車跑 duration 秒
void run_plant(sim::DiffDrivePlant& plant, double duty_l, double duty_r, double duration_s) {
  const int n = static_cast<int>(std::lround(duration_s / kControlS));
  for (int k = 0; k < n; ++k) plant.step(duty_l, duty_r, kControlS);
}

}  // namespace

TEST_CASE("full duty no-load wheel speed is about 34 rad/s") {
  const sim::PlantParams p = config::default_plant();
  sim::DcMotor motor(p.left, 0.0);
  const int n = static_cast<int>(std::lround(2.0 / kSubstepS));
  for (int k = 0; k < n; ++k) motor.step(12.0, 0.0, kSubstepS);
  CHECK(motor.wheel_speed_rad_s() == doctest::Approx(34.0).epsilon(0.06));
}

TEST_CASE("mechanical time constant with vehicle load is 0.1-0.25 s") {
  sim::DiffDrivePlant plant(config::default_plant());
  const double step_s = 1e-3;
  const int n = static_cast<int>(std::lround(2.0 / step_s));
  std::vector<double> speed;
  speed.reserve(n);
  for (int k = 0; k < n; ++k) {
    plant.step(1.0, 1.0, step_s);
    speed.push_back(plant.left_speed_rad_s());
  }
  const double final_speed = speed.back();
  REQUIRE(final_speed > 0.0);
  double t63 = -1.0;
  for (int k = 0; k < n; ++k) {
    if (speed[k] >= 0.632 * final_speed) {
      t63 = (k + 1) * step_s;
      break;
    }
  }
  CHECK(t63 > 0.10);
  CHECK(t63 < 0.25);
}

TEST_CASE("one wheel revolution = 1320 counts") {
  CHECK(sim::encoder_counts(2 * kPi, 1320) == 1320);
  CHECK(sim::encoder_counts(-2 * kPi / 1320 * 0.5, 1320) == -1);
  CHECK(sim::encoder_counts(0.0, 1320) == 0);
}

TEST_CASE("encoder counter wraps like hardware") {
  // 2^31 + 5 counts（再加半格避免落在邊界上）→ 超過 INT32_MAX，
  // 32 位元計數器環繞成 2^31 + 5 − 2^32 = −2147483643
  const double counts_pos = 2147483648.0 + 5.0 + 0.5;
  CHECK(sim::encoder_counts(counts_pos / 1320.0 * 2 * kPi, 1320) == INT32_C(-2147483643));

  // 反方向：−2^31 − 1 counts（減半格）→ 環繞成 INT32_MAX
  const double counts_neg = -2147483648.0 - 1.0 + 0.5;
  CHECK(sim::encoder_counts(counts_neg / 1320.0 * 2 * kPi, 1320) == INT32_MAX);

  // 剛好 INT32_MAX 不環繞
  const double counts_max = 2147483647.0 + 0.5;
  CHECK(sim::encoder_counts(counts_max / 1320.0 * 2 * kPi, 1320) == INT32_MAX);
}

TEST_CASE("pwm quantizes to 10 bit and clamps") {
  CHECK(sim::pwm_duty_to_voltage(1.5, 12, 10) == doctest::Approx(12.0));
  CHECK(sim::pwm_duty_to_voltage(-1.5, 12, 10) == doctest::Approx(-12.0));
  // 小於半個 LSB（0.5/1023 ≈ 4.89e-4）→ 量化成 0。
  // 註：brief 原寫 0.0005，但 0.0005·1023 = 0.5115 依規定公式 round 後是 1 LSB，
  // 與「應為 0」矛盾；這裡改用 0.0004 測「量化成 0」，並另外確認 0.0005 → 1 LSB。
  CHECK(sim::pwm_duty_to_voltage(0.0004, 12, 10) == doctest::Approx(0.0));
  CHECK(sim::pwm_duty_to_voltage(0.0005, 12, 10) == doctest::Approx(12.0 / 1023.0));
  CHECK(sim::pwm_duty_to_voltage(-0.5, 12, 10) == doctest::Approx(-12.0 * 512 / 1023.0));
}

TEST_CASE("zero duty from rest: wheels stay exactly still") {
  sim::DiffDrivePlant plant(config::default_plant());
  run_plant(plant, 0.0, 0.0, 1.0);
  CHECK(plant.left_count() == 0);
  CHECK(plant.right_count() == 0);
  CHECK(plant.left_speed_rad_s() == 0.0);
  CHECK(plant.right_speed_rad_s() == 0.0);
  CHECK(plant.pose().x_m == 0.0);
  CHECK(plant.pose().y_m == 0.0);
  CHECK(plant.pose().theta_rad == 0.0);
}

TEST_CASE("tiny duty below stiction does not move the wheel") {
  // 0.005 → round(5.115) = 5 LSB → 12·5/1023 ≈ 0.0587 V
  // 堵轉扭矩 kt·V/R ≈ 0.011·0.0587/4 ≈ 1.6e-4 N·m < Tc = 1.2e-3 N·m → 不會動
  sim::DiffDrivePlant plant(config::default_plant());
  run_plant(plant, 0.005, 0.005, 1.0);
  CHECK(plant.left_count() == 0);
  CHECK(plant.right_count() == 0);
  CHECK(plant.left_speed_rad_s() == 0.0);
}

TEST_CASE("load torque slows the wheel") {
  sim::DiffDrivePlant loaded(config::default_plant());
  sim::DiffDrivePlant reference(config::default_plant());
  run_plant(loaded, 0.5, 0.5, 1.0);
  run_plant(reference, 0.5, 0.5, 1.0);
  const double left_before = loaded.left_speed_rad_s();
  REQUIRE(left_before > 0.0);

  loaded.set_load_torque_nm(0.2, 0.0);
  run_plant(loaded, 0.5, 0.5, 1.0);
  run_plant(reference, 0.5, 0.5, 1.0);

  CHECK(loaded.left_speed_rad_s() < 0.9 * left_before);
  CHECK(loaded.left_speed_rad_s() < 0.9 * reference.left_speed_rad_s());
  // 左右輪互不耦合：右輪與沒加負載的對照組完全相同
  CHECK(loaded.right_speed_rad_s() == reference.right_speed_rad_s());
}

TEST_CASE("reverse duty is symmetric") {
  sim::DiffDrivePlant fwd(config::default_plant());
  sim::DiffDrivePlant rev(config::default_plant());
  run_plant(fwd, 0.5, 0.5, 1.0);
  run_plant(rev, -0.5, -0.5, 1.0);
  REQUIRE(fwd.left_speed_rad_s() > 1.0);
  CHECK(std::fabs(fwd.left_speed_rad_s() + rev.left_speed_rad_s()) < 1e-9);
  CHECK(std::fabs(fwd.right_speed_rad_s() + rev.right_speed_rad_s()) < 1e-9);
  CHECK(fwd.left_count() == -rev.left_count() - 1);  // floor 對負數向下取整，差一格
}

TEST_CASE("equal duty drives straight; opposite duty spins in place") {
  SUBCASE("straight") {
    sim::DiffDrivePlant plant(config::default_plant());
    run_plant(plant, 0.5, 0.5, 1.0);
    CHECK(plant.pose().x_m > 0.1);
    CHECK(std::fabs(plant.pose().y_m) < 1e-9);
    CHECK(plant.pose().theta_rad == 0.0);
  }
  SUBCASE("spin") {
    sim::DiffDrivePlant plant(config::default_plant());
    run_plant(plant, -0.5, 0.5, 1.0);
    CHECK(std::fabs(plant.pose().x_m) < 1e-6);
    CHECK(std::fabs(plant.pose().y_m) < 1e-6);
    CHECK(plant.pose().theta_rad > 0.0);
  }
}
