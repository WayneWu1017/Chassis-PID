#pragma once

#include <cstdint>

#include "chassis/kinematics.hpp"
#include "chassis/motion_controller.hpp"
#include "chassis/odometry.hpp"
#include "chassis/wheel_speed_loop.hpp"

namespace chassis {

// 整個底盤控制器的設定
struct ChassisConfig {
  DiffDriveGeometry geom;  // 控制器「以為」的幾何（輪半徑 [m]、輪距 [m]），運動學與里程計都用它
  WheelLoopConfig left;    // 左輪速度迴路（估測 + PID）
  WheelLoopConfig right;   // 右輪速度迴路（估測 + PID）
  MotionConfig motion;     // 運動指令（直走／轉彎）設定
};

// 一個控制週期要送給兩顆馬達的佔空比
struct DutyCommand {
  float left;   // 左馬達佔空比 [duty]，正值 = 讓左輪往前滾
  float right;  // 右馬達佔空比 [duty]，正值 = 讓右輪往前滾
};

// 底盤控制器（膠水程式，不是使用者要寫的檔案）：把各階段的元件串成一條完整的控制鏈。
//
//   運動指令（直走 d／轉 θ）── MotionController ──┐
//   車體速度 twist（v, ω）─────────────────────────┤→ 逆運動學 → 兩輪目標輪速
//   直接給兩輪目標輪速 ─────────────────────────────┘
//   兩輪目標輪速 + 編碼器計數 → 兩個 WheelSpeedLoop → 兩個佔空比
//   編碼器計數差 × 2π / cpr → 兩輪角度增量 → Odometry → 位姿估測（給 MotionController 當回授）
//
// 三種模式，「最後一次設定的那個」生效：
//   set_wheel_targets（直接輪速）、set_twist（車體速度）、drive_straight / turn（運動指令）。
// 建構後與 reset 後的模式是「直接輪速，兩輪目標 0」。
class ChassisController {
 public:
  explicit ChassisController(const ChassisConfig& cfg);

  // 重新開始：兩個速度迴路以目前計數為基準、里程計設成 pose，
  // 模式回到「直接輪速、兩輪目標 0」（取消正在執行的運動指令）。
  // left_count / right_count：目前的編碼器計數 [counts]
  // pose：起始位姿 [m, m, rad]
  void reset(int32_t left_count, int32_t right_count, const Pose2D& pose);

  // 車體速度模式：之後每個 step 都以這個 twist [m/s, rad/s] 經逆運動學算兩輪目標。
  void set_twist(const BodyTwist& twist);

  // 直接輪速模式：之後每個 step 都以這組輪速 [rad/s] 當兩輪目標。
  void set_wheel_targets(const WheelSpeeds& targets);

  // 運動指令模式：從目前的里程計位姿出發，沿目前航向直走 distance_m [m]（負值 = 倒車）。
  void drive_straight(float distance_m);

  // 運動指令模式：從目前的里程計位姿出發，原地轉 angle_rad [rad]（正值 = 逆時針）。
  void turn(float angle_rad);

  // 每個控制週期呼叫一次。
  // left_count / right_count：這一次讀到的編碼器計數 [counts]
  // dt_s：距離上一次 step（或 reset）的時間 [s]
  // 回傳：兩顆馬達的佔空比 [duty]
  DutyCommand step(int32_t left_count, int32_t right_count, float dt_s);

  // 目前的里程計位姿估測 [m, m, rad]，θ 在 (-π, π]
  const Pose2D& odom_pose() const;

  // 最近一次 step 用的兩輪目標輪速 [rad/s]（還沒 step 過時為 0）
  WheelSpeeds target_wheel_speeds() const;

  // 最近一次 step 之後的兩輪量測（濾波後）輪速 [rad/s]
  WheelSpeeds measured_wheel_speeds() const;

  // 運動指令是否已完成；不在運動指令模式（直接輪速、twist）時一律為真。
  bool motion_done() const;

 private:
  enum class Mode { kWheelTargets, kTwist, kMotion };

  ChassisConfig cfg_;
  WheelSpeedLoop left_loop_;
  WheelSpeedLoop right_loop_;
  Odometry odom_;
  MotionController motion_;
  Mode mode_;                 // 目前生效的模式
  BodyTwist twist_;           // twist 模式的車體速度 [m/s, rad/s]
  WheelSpeeds wheel_cmd_;     // 直接輪速模式的目標 [rad/s]
  WheelSpeeds last_targets_;  // 最近一次 step 用的目標輪速 [rad/s]
  int32_t last_left_count_;   // 上一次 step（或 reset）的左輪計數 [counts]
  int32_t last_right_count_;  // 上一次 step（或 reset）的右輪計數 [counts]
};

}  // namespace chassis
