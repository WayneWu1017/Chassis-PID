#pragma once

#include <vector>

#include "chassis/chassis_controller.hpp"
#include "controller_params.hpp"
#include "robot_params.hpp"
#include "sim/diff_drive_plant.hpp"
#include "sim/log.hpp"

namespace sim {

// 一次模擬用的參數：真實車子（模擬器）+ 控制器設定。預設值取自 config/。
// 兩者故意分開：控制器「以為」的幾何（controller.geom）可以和真實車子（plant）不一樣，
// 這正是里程計誤差的來源。
struct ScenarioOptions {
  PlantParams plant = config::default_plant();                             // 真實車子
  chassis::ChassisConfig controller = config::default_chassis_config();  // 控制器設定
};

// 回傳一份「右馬達和左馬達不完全相同」的車子參數，用來模擬馬達的個體差異。
// pct：不對稱比例 [無單位]，例如 0.05 = 5%、-0.05 = -5%；須在 (-1, 1)。
// 右馬達：kt、ke × (1 + pct)，resistance × (1 − pct)，coulomb × (1 + pct)；其餘不變。
// 注意 pct > 0 不等於「右馬達比較快」：堵轉扭矩（≈ kt·V/R）變大，但反電動勢常數 ke
// 也變大，所以同樣電壓下的穩態轉速（≈ V/ke）反而變低。開迴路時車子會偏，閉迴路
// （輪速 PID）則應該把差異吃掉。
PlantParams with_motor_asymmetry(PlantParams p, double pct);

// 以下情境皆以 100 Hz 控制週期（dt = 0.01 s）執行，每個週期記一列 LogRow。
// 第 k 列的時間 t = k·dt（從 0 開始）。直走／轉彎以外的情境長度固定。

// 開迴路步階：兩輪 duty 0，t = 0.1 s 起變成 0.5，共 1.5 s（150 列）。
// 不用控制器；target、meas、odom 欄位填 0。
std::vector<LogRow> run_open_loop_step(const ScenarioOptions& opt);

// 輪速估測：兩輪 duty 從 0 線性升到 1（1 s），再維持 1（0.5 s），共 1.5 s（150 列）。
// 用控制器設定的 WheelSpeedEstimator 估測輪速（meas），和真實輪速（true）比較。
// target、odom 欄位填 0。
std::vector<LogRow> run_encoder_speed(const ScenarioOptions& opt);

// 輪速 PID 步階：兩輪目標 0 → 15 rad/s（t = 0.1 s）、15 → 5 rad/s（t = 1.0 s），共 2 s（200 列）。
std::vector<LogRow> run_wheel_pid_step(const ScenarioOptions& opt);

// 車體速度：v = 0.3 m/s、ω = 0 持續 2 s，再 v = 0.2 m/s、ω = 1.0 rad/s 持續 3 s（500 列）。
std::vector<LogRow> run_chassis_twist(const ScenarioOptions& opt);

// 里程計看不到的誤差：真實右輪半徑 +2%（控制器不知道），twist v = 0.3 m/s 走 3 s（300 列）。
std::vector<LogRow> run_odometry_asym(const ScenarioOptions& opt);

// 直走 1.0 m：完成（motion_done）後再跑 1 s；動作最多 10 s，逾時也再跑 1 s 就結束
// （控制器有問題也不會卡住），所以最多 1100 列。
std::vector<LogRow> run_drive_straight(const ScenarioOptions& opt);

// 原地左轉 +π/2：時間限制同 run_drive_straight。
std::vector<LogRow> run_turn(const ScenarioOptions& opt);

}  // namespace sim
