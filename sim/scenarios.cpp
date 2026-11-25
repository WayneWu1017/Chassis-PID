#include "sim/scenarios.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "chassis/wheel_speed_estimator.hpp"

namespace sim {

namespace {

constexpr double kDt = 0.01;             // 控制週期 [s]（100 Hz）
constexpr double kPi = 3.141592653589793;  // π
constexpr double kMotionLimitS = 10.0;   // 直走／轉彎動作的時間上限 [s]
constexpr double kAfterDoneS = 1.0;      // 動作完成（或逾時）後再跑多久 [s]

// 秒數 → 控制週期數（四捨五入，避免 0.1 / 0.01 這類浮點誤差少算一步）
int steps_for(double seconds) { return static_cast<int>(std::lround(seconds / kDt)); }

// 第 k 個控制週期的時間 [s]
double time_of(int k) { return static_cast<double>(k) * kDt; }

// 只填「模擬器看得到」的欄位（時間、真實輪速、真實位姿、編碼器原始計數），其餘為 0
LogRow plant_row(int k, const DiffDrivePlant& plant) {
  LogRow r{};
  r.t = time_of(k);
  r.left_true = plant.left_speed_rad_s();
  r.right_true = plant.right_speed_rad_s();
  r.x = plant.pose().x_m;
  r.y = plant.pose().y_m;
  r.theta = plant.pose().theta_rad;  // 連續、不正規化（見 LogRow 註解）
  r.left_count = plant.left_count();
  r.right_count = plant.right_count();
  return r;
}

// 閉迴路情境的共用骨架。每個控制週期 k：
//   1. 讀編碼器計數（t = k·dt 的取樣）
//   2. schedule(k, ctrl)：依時間設定命令（輪速／twist／運動指令）
//   3. ctrl.step → 佔空比
//   4. 記錄一列
//   5. plant.step 把佔空比套用 dt 秒
//   6. stop(k, ctrl) 為真就結束
// 最多跑 max_steps 步（硬上限，控制器壞掉也不會卡住）。
template <typename Schedule, typename Stop>
std::vector<LogRow> run_closed_loop(const ScenarioOptions& opt, int max_steps,
                                    Schedule schedule, Stop stop) {
  DiffDrivePlant plant(opt.plant);
  chassis::ChassisController ctrl(opt.controller);
  ctrl.reset(plant.left_count(), plant.right_count(), chassis::Pose2D{0.0f, 0.0f, 0.0f});

  std::vector<LogRow> rows;
  rows.reserve(static_cast<std::size_t>(max_steps));
  for (int k = 0; k < max_steps; ++k) {
    const int32_t lc = plant.left_count();
    const int32_t rc = plant.right_count();
    schedule(k, ctrl);
    const chassis::DutyCommand duty = ctrl.step(lc, rc, static_cast<float>(kDt));

    LogRow r = plant_row(k, plant);
    const chassis::WheelSpeeds target = ctrl.target_wheel_speeds();
    const chassis::WheelSpeeds meas = ctrl.measured_wheel_speeds();
    const chassis::Pose2D& odom = ctrl.odom_pose();
    r.left_target = target.left_rad_s;
    r.right_target = target.right_rad_s;
    r.left_meas = meas.left_rad_s;
    r.right_meas = meas.right_rad_s;
    r.left_duty = duty.left;
    r.right_duty = duty.right;
    r.odom_x = odom.x_m;
    r.odom_y = odom.y_m;
    r.odom_theta = odom.theta_rad;
    rows.push_back(r);

    plant.step(duty.left, duty.right, kDt);
    if (stop(k, ctrl)) {
      break;
    }
  }
  return rows;
}

// 固定長度的閉迴路情境（不提前結束）
template <typename Schedule>
std::vector<LogRow> run_fixed(const ScenarioOptions& opt, double duration_s, Schedule schedule) {
  return run_closed_loop(opt, steps_for(duration_s), schedule,
                         [](int, const chassis::ChassisController&) { return false; });
}

// 運動指令情境（直走／轉彎）：k = 0 下指令；完成或滿 10 s 後再跑 1 s。
template <typename Start>
std::vector<LogRow> run_motion(const ScenarioOptions& opt, Start start) {
  const int motion_limit = steps_for(kMotionLimitS);
  const int after = steps_for(kAfterDoneS);
  int end_step = -1;  // 要停在第幾步之後（還沒決定時為 -1）
  return run_closed_loop(
      opt, motion_limit + after,
      [&](int k, chassis::ChassisController& ctrl) {
        if (k == 0) start(ctrl);
      },
      [&](int k, const chassis::ChassisController& ctrl) {
        const int steps_done = k + 1;
        if (end_step < 0 && (ctrl.motion_done() || steps_done >= motion_limit)) {
          end_step = steps_done + after;
        }
        return end_step >= 0 && steps_done >= end_step;
      });
}

}  // namespace

PlantParams with_motor_asymmetry(PlantParams p, double pct) {
  p.right.kt_nm_per_a *= (1.0 + pct);
  p.right.ke_v_s_per_rad *= (1.0 + pct);
  p.right.resistance_ohm *= (1.0 - pct);
  p.right.coulomb_nm *= (1.0 + pct);
  return p;
}

std::vector<LogRow> run_open_loop_step(const ScenarioOptions& opt) {
  DiffDrivePlant plant(opt.plant);
  const int n = steps_for(1.5);
  const int k_step = steps_for(0.1);
  std::vector<LogRow> rows;
  rows.reserve(static_cast<std::size_t>(n));
  for (int k = 0; k < n; ++k) {
    const double duty = (k >= k_step) ? 0.5 : 0.0;
    LogRow r = plant_row(k, plant);
    r.left_duty = duty;
    r.right_duty = duty;
    rows.push_back(r);
    plant.step(duty, duty, kDt);
  }
  return rows;
}

std::vector<LogRow> run_encoder_speed(const ScenarioOptions& opt) {
  DiffDrivePlant plant(opt.plant);
  chassis::WheelSpeedEstimator est_l(opt.controller.left.est);
  chassis::WheelSpeedEstimator est_r(opt.controller.right.est);
  est_l.reset(plant.left_count());
  est_r.reset(plant.right_count());

  const int n = steps_for(1.5);
  const double ramp_s = 1.0;
  std::vector<LogRow> rows;
  rows.reserve(static_cast<std::size_t>(n));
  for (int k = 0; k < n; ++k) {
    const double duty = std::min(time_of(k) / ramp_s, 1.0);
    LogRow r = plant_row(k, plant);
    r.left_meas = est_l.update(plant.left_count(), static_cast<float>(kDt));
    r.right_meas = est_r.update(plant.right_count(), static_cast<float>(kDt));
    r.left_duty = duty;
    r.right_duty = duty;
    rows.push_back(r);
    plant.step(duty, duty, kDt);
  }
  return rows;
}

std::vector<LogRow> run_wheel_pid_step(const ScenarioOptions& opt) {
  const int k_up = steps_for(0.1);
  const int k_down = steps_for(1.0);
  return run_fixed(opt, 2.0, [=](int k, chassis::ChassisController& ctrl) {
    float target = 0.0f;  // [rad/s]
    if (k >= k_down) {
      target = 5.0f;
    } else if (k >= k_up) {
      target = 15.0f;
    }
    ctrl.set_wheel_targets(chassis::WheelSpeeds{target, target});
  });
}

std::vector<LogRow> run_chassis_twist(const ScenarioOptions& opt) {
  const int k_arc = steps_for(2.0);
  return run_fixed(opt, 5.0, [=](int k, chassis::ChassisController& ctrl) {
    if (k == 0) ctrl.set_twist(chassis::BodyTwist{0.3f, 0.0f});
    if (k == k_arc) ctrl.set_twist(chassis::BodyTwist{0.2f, 1.0f});
  });
}

std::vector<LogRow> run_odometry_asym(const ScenarioOptions& opt) {
  ScenarioOptions o = opt;
  o.plant.wheel_radius_right_m *= 1.02;  // 真實右輪大 2%，控制器的 geom 不變（它不知道）
  return run_fixed(o, 3.0, [](int k, chassis::ChassisController& ctrl) {
    if (k == 0) ctrl.set_twist(chassis::BodyTwist{0.3f, 0.0f});
  });
}

std::vector<LogRow> run_drive_straight(const ScenarioOptions& opt) {
  return run_motion(opt, [](chassis::ChassisController& ctrl) { ctrl.drive_straight(1.0f); });
}

std::vector<LogRow> run_turn(const ScenarioOptions& opt) {
  return run_motion(opt, [](chassis::ChassisController& ctrl) {
    ctrl.turn(static_cast<float>(kPi / 2.0));
  });
}

}  // namespace sim
