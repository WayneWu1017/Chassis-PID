// 底盤控制器（膠水程式，AI 寫好的，不是 TODO）。
// 每個控制週期的順序：計數差 → 里程計 → 決定兩輪目標 → 兩個速度迴路 → 佔空比。
#include "chassis/chassis_controller.hpp"

#include "chassis/units.hpp"

namespace chassis {

namespace {

// 編碼器計數差 [counts] → 車輪轉過的角度 [rad]。cpr <= 0（設定錯誤）時回傳 0，避免除以 0。
float counts_to_rad(int32_t delta_counts, int32_t counts_per_rev) {
  if (counts_per_rev <= 0) {
    return 0.0f;
  }
  return static_cast<float>(delta_counts) * (kTwoPi / static_cast<float>(counts_per_rev));
}

}  // namespace

ChassisController::ChassisController(const ChassisConfig& cfg)
    : cfg_(cfg),
      left_loop_(cfg.left),
      right_loop_(cfg.right),
      odom_(cfg.geom),
      motion_(cfg.motion),
      mode_(Mode::kWheelTargets),
      twist_{0.0f, 0.0f},
      wheel_cmd_{0.0f, 0.0f},
      last_targets_{0.0f, 0.0f},
      last_left_count_(0),
      last_right_count_(0) {}

void ChassisController::reset(int32_t left_count, int32_t right_count, const Pose2D& pose) {
  left_loop_.reset(left_count);
  right_loop_.reset(right_count);
  odom_.reset(pose);
  // 重新建一個運動控制器：丟掉舊指令，回到「沒有指令」
  motion_ = MotionController(cfg_.motion);
  mode_ = Mode::kWheelTargets;
  twist_ = BodyTwist{0.0f, 0.0f};
  wheel_cmd_ = WheelSpeeds{0.0f, 0.0f};
  last_targets_ = WheelSpeeds{0.0f, 0.0f};
  last_left_count_ = left_count;
  last_right_count_ = right_count;
}

void ChassisController::set_twist(const BodyTwist& twist) {
  twist_ = twist;
  mode_ = Mode::kTwist;
}

void ChassisController::set_wheel_targets(const WheelSpeeds& targets) {
  wheel_cmd_ = targets;
  mode_ = Mode::kWheelTargets;
}

void ChassisController::drive_straight(float distance_m) {
  motion_.start_straight(odom_.pose(), distance_m);
  mode_ = Mode::kMotion;
}

void ChassisController::turn(float angle_rad) {
  motion_.start_turn(odom_.pose(), angle_rad);
  mode_ = Mode::kMotion;
}

DutyCommand ChassisController::step(int32_t left_count, int32_t right_count, float dt_s) {
  // 1. 里程計：用「計數差」（會處理 32 位元環繞）換成兩輪角度增量。
  //    位置只跟計數有關、跟 dt 無關，所以 dt_s <= 0 也照樣累加（沒轉就是 0）。
  const int32_t dl = encoder_count_delta(left_count, last_left_count_);
  const int32_t dr = encoder_count_delta(right_count, last_right_count_);
  last_left_count_ = left_count;
  last_right_count_ = right_count;
  odom_.update(counts_to_rad(dl, cfg_.left.est.counts_per_wheel_rev),
               counts_to_rad(dr, cfg_.right.est.counts_per_wheel_rev));

  // 2. 依目前模式決定兩輪目標輪速 [rad/s]
  WheelSpeeds targets = wheel_cmd_;
  if (mode_ == Mode::kTwist) {
    targets = inverse_kinematics(cfg_.geom, twist_);
  } else if (mode_ == Mode::kMotion) {
    // 運動控制器用「剛更新完」的里程計位姿當回授
    const BodyTwist cmd = motion_.update(odom_.pose(), dt_s);
    targets = inverse_kinematics(cfg_.geom, cmd);
  }
  last_targets_ = targets;

  // 3. 兩個輪速迴路：計數 → 量測輪速 → PID → 佔空比
  DutyCommand out{};
  out.left = left_loop_.update(targets.left_rad_s, left_count, dt_s);
  out.right = right_loop_.update(targets.right_rad_s, right_count, dt_s);
  return out;
}

const Pose2D& ChassisController::odom_pose() const { return odom_.pose(); }

WheelSpeeds ChassisController::target_wheel_speeds() const { return last_targets_; }

WheelSpeeds ChassisController::measured_wheel_speeds() const {
  return WheelSpeeds{left_loop_.measured_rad_s(), right_loop_.measured_rad_s()};
}

bool ChassisController::motion_done() const {
  if (mode_ != Mode::kMotion) {
    return true;
  }
  return motion_.done();
}

}  // namespace chassis
