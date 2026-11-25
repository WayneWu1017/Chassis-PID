// [acceptance] 驗收測試：設計 §2 的成功標準。
// 空殼建置（default preset）下這些測試「應該」失敗——它們是你寫完所有階段後的終點線。
// 參考解答建置（reference preset）下全部通過，證明這些標準在預設參數下做得到。
// 失敗時會印出實際量到的數字（INFO／CAPTURE），看看你離標準還差多少。
#include "doctest/doctest.h"

#include <cmath>
#include <string>
#include <vector>

#include "sim/log.hpp"
#include "sim/metrics.hpp"
#include "sim/scenarios.hpp"

namespace {

constexpr double kPi = 3.141592653589793;
constexpr double kDegToRad = kPi / 180.0;

// 設計 §2 的數值（不得放寬）
constexpr double kMaxOvershootPct = 10.0;      // 輪速步階超越量上限 [%]
constexpr double kMaxSettlingS = 0.3;          // 輪速步階 ±5% 安定時間上限 [s]
constexpr double kMaxSteadyErrPct = 2.0;       // 輪速步階穩態誤差上限 [%]
constexpr double kMaxPosErrM = 0.02;           // 直走 1 m 終點位置誤差上限 [m]
constexpr double kMaxAngleErrRad = 2.0 * kDegToRad;  // 航向誤差上限 [rad]（2°）
constexpr double kAsymmetry = 0.05;            // 馬達不對稱 ±5% [無單位]

// 把角度差正規化到 (-π, π] [rad]
double wrap_angle(double a) {
  while (a > kPi) a -= 2.0 * kPi;
  while (a <= -kPi) a += 2.0 * kPi;
  return a;
}

// 判斷依據：輪速步階用「真實」輪速（left_true / right_true，模擬器的上帝視角）評估，
// 安定帶取 ±5%。用量測值（meas）會把估測器的低通延遲和量化雜訊算進來，
// 而且控制器「自己說自己好」不算數——車子真正的輪子轉得怎樣才是重點。
void check_wheel_step(const std::vector<sim::LogRow>& rows, double t_step, double y_initial,
                      double y_target, double t_end) {
  std::vector<double> t, left, right;
  for (const sim::LogRow& r : rows) {
    t.push_back(r.t);
    left.push_back(r.left_true);
    right.push_back(r.right_true);
  }
  for (const bool is_left : {true, false}) {
    const std::string wheel = is_left ? "left" : "right";
    const sim::StepMetrics m =
        sim::step_metrics(t, is_left ? left : right, t_step, y_initial, y_target, t_end);
    INFO("wheel = ", wheel, ", step ", y_initial, " -> ", y_target, " rad/s at t = ", t_step,
         " s");
    INFO("overshoot = ", m.overshoot_pct, " % (limit ", kMaxOvershootPct, " %)");
    INFO("settling  = ", m.settling_time_s, " s (limit ", kMaxSettlingS,
         " s; inf = never settled)");
    INFO("steady-state error = ", m.steady_state_error_pct, " % (limit ", kMaxSteadyErrPct,
         " %)");
    CHECK(m.overshoot_pct < kMaxOvershootPct);
    CHECK(m.settling_time_s < kMaxSettlingS);
    CHECK(m.steady_state_error_pct < kMaxSteadyErrPct);
  }
}

}  // namespace

TEST_CASE("wheel PID step 0->15 rad/s meets spec") {
  const std::vector<sim::LogRow> rows = sim::run_wheel_pid_step(sim::ScenarioOptions{});
  REQUIRE(!rows.empty());
  check_wheel_step(rows, 0.1, 0.0, 15.0, 1.0);
}

TEST_CASE("wheel PID step 15->5 rad/s meets spec") {
  const std::vector<sim::LogRow> rows = sim::run_wheel_pid_step(sim::ScenarioOptions{});
  REQUIRE(!rows.empty());
  check_wheel_step(rows, 1.0, 15.0, 5.0, 2.0);
}

TEST_CASE("drive straight 1 m with +-5% motor asymmetry") {
  for (const double pct : {kAsymmetry, -kAsymmetry}) {
    sim::ScenarioOptions opt;
    opt.plant = sim::with_motor_asymmetry(opt.plant, pct);
    const std::vector<sim::LogRow> rows = sim::run_drive_straight(opt);
    REQUIRE(!rows.empty());
    const sim::LogRow& f = rows.back();
    const double pos_err = std::hypot(f.x - 1.0, f.y);
    const double theta_err = wrap_angle(f.theta);
    CAPTURE(pct);
    INFO("final true pose: x = ", f.x, " m, y = ", f.y, " m, theta = ", f.theta / kDegToRad,
         " deg (t = ", f.t, " s)");
    INFO("position error = ", pos_err, " m (limit ", kMaxPosErrM, " m)");
    INFO("heading error = ", theta_err / kDegToRad, " deg (limit 2 deg)");
    CHECK(pos_err < kMaxPosErrM);
    CHECK(std::fabs(theta_err) < kMaxAngleErrRad);
  }
}

TEST_CASE("turn 90 deg with +-5% motor asymmetry") {
  for (const double pct : {kAsymmetry, -kAsymmetry}) {
    sim::ScenarioOptions opt;
    opt.plant = sim::with_motor_asymmetry(opt.plant, pct);
    const std::vector<sim::LogRow> rows = sim::run_turn(opt);
    REQUIRE(!rows.empty());
    const sim::LogRow& f = rows.back();
    // theta 是連續累積、不正規化的；差值正規化後再比，避免繞圈的情況被誤判
    const double theta_err = wrap_angle(f.theta - kPi / 2.0);
    CAPTURE(pct);
    INFO("final true theta = ", f.theta / kDegToRad, " deg (target 90 deg, t = ", f.t, " s)");
    INFO("heading error = ", theta_err / kDegToRad, " deg (limit 2 deg)");
    CHECK(std::fabs(theta_err) < kMaxAngleErrRad);
  }
}

TEST_CASE("odometry cannot see wheel-radius asymmetry") {
  // 這是教學示範，不是錯誤：真實右輪大 2%，但控制器的幾何設定不知道。
  // 輪速 PID 把兩輪「轉速」控得一樣，里程計就以為車子走直線（odom_theta ≈ 0）；
  // 然而右輪較大、實際跑得比較遠，車子其實一直往左偏（真實 theta 明顯 > 0）。
  // 里程計只能看到編碼器，看不到輪子本身的誤差——這正是之後要加 IMU 或外部定位的原因。
  const std::vector<sim::LogRow> rows = sim::run_odometry_asym(sim::ScenarioOptions{});
  REQUIRE(!rows.empty());
  const sim::LogRow& f = rows.back();
  INFO("odom_theta = ", f.odom_theta, " rad (expect |.| < 0.01)");
  // 預期真實 theta 約 0.09 rad（約 5°）：右輪線速度多 2% → Δv = 0.02 × 0.3 = 0.006 m/s，
  // 偏航角速度 = Δv / 輪距 = 0.006 / 0.20 = 0.03 rad/s，走 3 s 最多 0.09 rad（起步加速會再少一點，
  // 參考解答實測約 0.089 rad）。門檻取 0.05 rad：遠大於里程計的 0.01，又留了足夠餘裕。
  INFO("true theta = ", f.theta, " rad (expect |.| > 0.05, about 0.09 by physics)");
  CHECK(std::fabs(f.odom_theta) < 0.01);
  CHECK(std::fabs(f.theta) > 0.05);
}
