// [sim] 模擬器測試：馬達、PWM、編碼器、差速車
#include "doctest/doctest.h"

#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "controller_params.hpp"
#include "robot_params.hpp"
#include "sim/dc_motor.hpp"
#include "sim/diff_drive_plant.hpp"
#include "sim/encoder.hpp"
#include "sim/log.hpp"
#include "sim/metrics.hpp"
#include "sim/pwm.hpp"
#include "sim/scenarios.hpp"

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

// ---------------------------------------------------------------------------
// 情境、CSV、不對稱輔助函式（Task 7）
// 這些測試只用開迴路情境與純模擬器的輔助函式，不依賴使用者檔案（core/src 的
// TODO 空殼）是否寫對；閉迴路情境只檢查「長度有上限」，不檢查控制品質。
// ---------------------------------------------------------------------------

TEST_CASE("csv header and row count") {
  const std::vector<sim::LogRow> rows = sim::run_open_loop_step(sim::ScenarioOptions{});
  CHECK(rows.size() == 150);  // 100 Hz × 1.5 s
  // 編碼器原始計數有寫進紀錄：靜止時為 0，開迴路往前轉之後為正
  CHECK(rows.front().left_count == 0);
  CHECK(rows.back().left_count > 0);
  CHECK(rows.back().right_count > 0);

  const std::filesystem::path path =
      std::filesystem::temp_directory_path() / "chassis_sim_test_open_loop.csv";
  REQUIRE(sim::write_csv(path.string(), rows));

  std::ifstream in(path);
  REQUIRE(in.good());
  std::string first;
  std::getline(in, first);
  CHECK(first ==
        "t,left_target,left_meas,left_true,left_duty,right_target,right_meas,right_true,"
        "right_duty,x,y,theta,odom_x,odom_y,odom_theta,left_count,right_count");
  int data_lines = 0;
  std::string line;
  while (std::getline(in, line)) {
    if (!line.empty()) ++data_lines;
  }
  CHECK(data_lines == 150);
  in.close();
  std::filesystem::remove(path);
}

TEST_CASE("write_csv fails cleanly on an unwritable path") {
  const std::filesystem::path path = std::filesystem::temp_directory_path() /
                                     "chassis_sim_no_such_dir_xyz" / "sub" / "a.csv";
  CHECK_FALSE(sim::write_csv(path.string(), {}));
}

TEST_CASE("open loop step: duty applied after 0.1 s, wheels speed up") {
  const std::vector<sim::LogRow> rows = sim::run_open_loop_step(sim::ScenarioOptions{});
  REQUIRE(rows.size() == 150);
  for (std::size_t k = 0; k < rows.size(); ++k) {
    CAPTURE(k);
    CHECK(rows[k].t == doctest::Approx(0.01 * static_cast<double>(k)));
    const double expected_duty = (k < 10) ? 0.0 : 0.5;
    CHECK(rows[k].left_duty == expected_duty);
    CHECK(rows[k].right_duty == expected_duty);
  }
  // t ≤ 0.1 s（含 0.1 s 那一列：狀態在套用 duty 之前取樣）車輪完全靜止
  for (std::size_t k = 0; k <= 10; ++k) {
    CAPTURE(k);
    CHECK(rows[k].left_true == 0.0);
    CHECK(rows[k].right_true == 0.0);
  }
  // 之後加速：0.4 s 時已在動，結尾比 0.4 s 更快；左右相同，車子直走
  CHECK(rows[40].left_true > 1.0);
  CHECK(rows.back().left_true > rows[40].left_true);
  CHECK(rows.back().left_true > 10.0);
  CHECK(rows.back().right_true == rows.back().left_true);
  CHECK(rows.back().x > 0.1);
  CHECK(std::fabs(rows.back().y) < 1e-9);
}

TEST_CASE("motor asymmetry helper changes only the right motor") {
  const sim::PlantParams p = config::default_plant();
  const sim::PlantParams q = sim::with_motor_asymmetry(p, 0.05);

  // 右馬達：kt、ke、coulomb × 1.05；resistance × 0.95
  CHECK(q.right.kt_nm_per_a == doctest::Approx(p.right.kt_nm_per_a * 1.05));
  CHECK(q.right.ke_v_s_per_rad == doctest::Approx(p.right.ke_v_s_per_rad * 1.05));
  CHECK(q.right.coulomb_nm == doctest::Approx(p.right.coulomb_nm * 1.05));
  CHECK(q.right.resistance_ohm == doctest::Approx(p.right.resistance_ohm * 0.95));
  // 右馬達其他參數不變
  CHECK(q.right.supply_v == p.right.supply_v);
  CHECK(q.right.inductance_h == p.right.inductance_h);
  CHECK(q.right.rotor_inertia_kgm2 == p.right.rotor_inertia_kgm2);
  CHECK(q.right.viscous_nm_s_per_rad == p.right.viscous_nm_s_per_rad);
  CHECK(q.right.gear_ratio == p.right.gear_ratio);
  // 左馬達完全不變
  CHECK(q.left.supply_v == p.left.supply_v);
  CHECK(q.left.resistance_ohm == p.left.resistance_ohm);
  CHECK(q.left.inductance_h == p.left.inductance_h);
  CHECK(q.left.kt_nm_per_a == p.left.kt_nm_per_a);
  CHECK(q.left.ke_v_s_per_rad == p.left.ke_v_s_per_rad);
  CHECK(q.left.rotor_inertia_kgm2 == p.left.rotor_inertia_kgm2);
  CHECK(q.left.viscous_nm_s_per_rad == p.left.viscous_nm_s_per_rad);
  CHECK(q.left.coulomb_nm == p.left.coulomb_nm);
  CHECK(q.left.gear_ratio == p.left.gear_ratio);
  // 車體幾何不變
  CHECK(q.wheel_radius_left_m == p.wheel_radius_left_m);
  CHECK(q.wheel_radius_right_m == p.wheel_radius_right_m);
  CHECK(q.track_width_m == p.track_width_m);
  CHECK(q.vehicle_mass_kg == p.vehicle_mass_kg);
  CHECK(q.counts_per_wheel_rev == p.counts_per_wheel_rev);
  CHECK(q.pwm_bits == p.pwm_bits);

  // 負值 = 右馬達比較弱
  const sim::PlantParams w = sim::with_motor_asymmetry(p, -0.05);
  CHECK(w.right.kt_nm_per_a == doctest::Approx(p.right.kt_nm_per_a * 0.95));
  CHECK(w.right.resistance_ohm == doctest::Approx(p.right.resistance_ohm * 1.05));
}

TEST_CASE("asymmetric motors open loop: wheel speeds differ and the car veers") {
  // pct > 0：右馬達 ke 變大 → 同樣電壓下的穩態轉速（約 V/ke）反而較低，
  // 所以開迴路時右輪較慢、車子往右偏（θ < 0）；pct < 0 則相反。
  for (const double pct : {0.05, -0.05}) {
    CAPTURE(pct);
    sim::ScenarioOptions opt;
    opt.plant = sim::with_motor_asymmetry(opt.plant, pct);
    const std::vector<sim::LogRow> rows = sim::run_open_loop_step(opt);
    REQUIRE(!rows.empty());
    const double diff = rows.back().right_true - rows.back().left_true;
    CHECK(std::fabs(diff) > 0.1);
    CHECK(std::fabs(rows.back().theta) > 0.01);
    CHECK((diff > 0.0) == (rows.back().theta > 0.0));  // 右輪較快 ↔ 往左偏
    CHECK((pct > 0.0) == (diff < 0.0));
  }
}

TEST_CASE("encoder_speed scenario: 1 s ramp then 0.5 s hold") {
  const std::vector<sim::LogRow> rows = sim::run_encoder_speed(sim::ScenarioOptions{});
  REQUIRE(rows.size() == 150);
  CHECK(rows[0].left_duty == 0.0);
  CHECK(rows[50].left_duty == doctest::Approx(0.5));
  CHECK(rows[100].left_duty == doctest::Approx(1.0));
  CHECK(rows[149].left_duty == doctest::Approx(1.0));
  CHECK(rows[149].right_duty == doctest::Approx(1.0));
  CHECK(rows.back().left_true > 20.0);
}

TEST_CASE("closed-loop scenarios have bounded length (never hang)") {
  // 只檢查長度，不檢查控制品質：空殼建置下控制器輸出可能全是 0。
  const sim::ScenarioOptions opt{};
  CHECK(sim::run_wheel_pid_step(opt).size() == 200);
  CHECK(sim::run_chassis_twist(opt).size() == 500);
  CHECK(sim::run_odometry_asym(opt).size() == 300);
  // 直走／轉彎：動作最多 10 s，完成（或逾時）後再跑 1 s → 最多 1100 列
  const std::size_t straight = sim::run_drive_straight(opt).size();
  CHECK(straight > 100);
  CHECK(straight <= 1100);
  const std::size_t turn = sim::run_turn(opt).size();
  CHECK(turn > 100);
  CHECK(turn <= 1100);
}

TEST_CASE("controller geometry and encoder cpr match the plant defaults") {
  // 幾何與 cpr 在 controller_params.hpp（控制器、float）和 robot_params.hpp（模擬器、double）
  // 各寫了一份；兩邊不一致時，里程計和輪速估測會「默默地」偏掉，所以在這裡鎖住。
  const chassis::ChassisConfig c = config::default_chassis_config();
  const sim::PlantParams p = config::default_plant();
  CHECK(c.geom.wheel_radius_m == doctest::Approx(p.wheel_radius_left_m));
  CHECK(c.geom.wheel_radius_m == doctest::Approx(p.wheel_radius_right_m));
  CHECK(c.geom.track_width_m == doctest::Approx(p.track_width_m));
  CHECK(c.left.est.counts_per_wheel_rev == p.counts_per_wheel_rev);
  CHECK(c.right.est.counts_per_wheel_rev == p.counts_per_wheel_rev);
}

TEST_CASE("step_metrics: first-order response has no overshoot, 5% settling = 3 tau") {
  // y = 1 − e^{−(t − t_step)/τ}，τ = 0.05 s：5% 安定時間 = τ·ln(20) ≈ 0.150 s
  const double tau = 0.05;
  const double t_step = 0.1;
  std::vector<double> t, y;
  for (int k = 0; k <= 1000; ++k) {
    const double tk = k * 1e-3;
    t.push_back(tk);
    y.push_back(tk < t_step ? 0.0 : 1.0 - std::exp(-(tk - t_step) / tau));
  }
  const sim::StepMetrics m = sim::step_metrics(t, y, t_step, 0.0, 1.0, 1.0);
  CHECK(m.overshoot_pct == doctest::Approx(0.0));
  CHECK(std::fabs(m.settling_time_s - tau * std::log(20.0)) < 0.01);
  CHECK(m.steady_state_error_pct < 1e-3);
}

TEST_CASE("step_metrics: under-damped second order with 20% overshoot") {
  // 二階系統超越量 = exp(−πζ/√(1−ζ²))；反推 ζ 讓超越量剛好 20%
  const double ln_os = std::log(0.2);
  const double zeta = -ln_os / std::sqrt(kPi * kPi + ln_os * ln_os);
  const double wn = 20.0;  // [rad/s]
  const double wd = wn * std::sqrt(1.0 - zeta * zeta);
  std::vector<double> t, y;
  for (int k = 0; k <= 2000; ++k) {
    const double tk = k * 1e-3;
    t.push_back(tk);
    y.push_back(1.0 - std::exp(-zeta * wn * tk) *
                          (std::cos(wd * tk) + zeta / std::sqrt(1.0 - zeta * zeta) * std::sin(wd * tk)));
  }
  const sim::StepMetrics m = sim::step_metrics(t, y, 0.0, 0.0, 1.0, 2.0);
  CHECK(std::fabs(m.overshoot_pct - 20.0) < 0.5);
  // 第一次進入 ±5% 帶很早（約 0.1 s），但之後衝出去再回來；安定時間要算「最後一次」
  // 進入帶內後不再離開的時刻：這組參數下約 0.263 s（數值模擬得到）
  CHECK(std::fabs(m.settling_time_s - 0.263) < 0.01);
  CHECK(m.steady_state_error_pct < 0.1);
}

TEST_CASE("step_metrics: downward step and a response that never moves") {
  // 往下的步階 15 → 5：衝到 4 = 超越量 10%（相對步階大小 10）
  const std::vector<double> t = {1.0, 1.1, 1.2, 1.3, 1.4, 1.5, 1.6, 1.7};
  const std::vector<double> down = {15.0, 8.0, 4.0, 5.2, 5.0, 5.0, 5.0, 5.0};
  const sim::StepMetrics d = sim::step_metrics(t, down, 1.0, 15.0, 5.0, 1.7);
  CHECK(d.overshoot_pct == doctest::Approx(10.0));
  CHECK(d.settling_time_s == doctest::Approx(0.3));  // 1.3 s 進入 5 ± 0.5 之後不再離開
  CHECK(d.steady_state_error_pct == doctest::Approx(0.0));  // 只平均 [1.5, 1.7] 的樣本

  // 進入（1.2 s）、離開（1.4 s）、再進入（1.5 s）：安定時間取最後一次進入 → 0.5 s，不是 0.2 s
  const std::vector<double> wobble = {0.0, 0.5, 1.0, 1.0, 1.2, 1.0, 1.0, 1.0};
  const sim::StepMetrics w = sim::step_metrics(t, wobble, 1.0, 0.0, 1.0, 1.7);
  CHECK(w.settling_time_s == doctest::Approx(0.5));
  CHECK(w.overshoot_pct == doctest::Approx(20.0));

  // 完全不動（例如控制器還是空殼）：永遠沒安定、穩態誤差 100%
  const std::vector<double> flat(t.size(), 0.0);
  const sim::StepMetrics f = sim::step_metrics(t, flat, 1.0, 0.0, 1.0, 1.7);
  CHECK(f.overshoot_pct == doctest::Approx(0.0));
  CHECK(std::isinf(f.settling_time_s));
  CHECK(f.steady_state_error_pct == doctest::Approx(100.0));
}
