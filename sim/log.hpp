#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace sim {

// 模擬紀錄的一列（每個控制週期一列）。所有情境共用同一組欄位；某情境沒用到的欄位填 0。
// CSV 的欄位名稱與順序和這裡的成員完全相同。
//
// 取樣時間約定：t 那一列記錄的是「t 時刻取樣到的狀態」（量測、真實輪速、位姿），
// 以及「t 時刻算出、要套用在 [t, t + dt] 的命令」（目標、佔空比）。
struct LogRow {
  double t;             // 時間 [s]
  double left_target;   // 左輪目標輪速 [rad/s]
  double left_meas;     // 左輪量測（估測、濾波後）輪速 [rad/s]
  double left_true;     // 左輪真實輪速 [rad/s]（模擬器的上帝視角）
  double left_duty;     // 左馬達佔空比 [duty]
  double right_target;  // 右輪目標輪速 [rad/s]
  double right_meas;    // 右輪量測（估測、濾波後）輪速 [rad/s]
  double right_true;    // 右輪真實輪速 [rad/s]
  double right_duty;    // 右馬達佔空比 [duty]
  double x;             // 真實位置 x [m]
  double y;             // 真實位置 y [m]
  double theta;         // 真實航向 [rad]；連續累積、「不」正規化（轉一圈就是 2π），
                        // 和 odom_theta 比較時要先把差值正規化
  double odom_x;        // 里程計估測 x [m]
  double odom_y;        // 里程計估測 y [m]
  double odom_theta;    // 里程計估測航向 [rad]，在 (-π, π]
  int32_t left_count;   // 左輪編碼器原始計數 [counts]（模擬器的編碼器讀值）
  int32_t right_count;  // 右輪編碼器原始計數 [counts]
};

// CSV 標頭（不含換行）："t,left_target,...,odom_theta,left_count,right_count"
const char* csv_header();

// 把紀錄寫成 CSV（第一列是標頭）。path 的上層資料夾必須已存在。
// 回傳：成功為 true；檔案打不開或寫入失敗為 false。
bool write_csv(const std::string& path, const std::vector<LogRow>& rows);

}  // namespace sim
