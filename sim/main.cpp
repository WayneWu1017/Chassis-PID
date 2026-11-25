// chassis_sim：執行一個模擬情境，輸出 CSV。
//   chassis_sim <scenario> [--out PATH] [--kp X --ki X --kd X --alpha X --d-alpha X] [--asym FRACTION]
// 預設輸出 out/<scenario>.csv（資料夾不存在會自動建立）。
// 未知的情境或參數、缺少參數值、數值不合法 → 用法印到 stderr，回傳 2。
// （輸出訊息用英文，避免 Windows 主控台的字碼頁把中文印成亂碼。）
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <string>
#include <system_error>
#include <vector>

#include "sim/log.hpp"
#include "sim/scenarios.hpp"

namespace {

using ScenarioFn = std::vector<sim::LogRow> (*)(const sim::ScenarioOptions&);

struct ScenarioEntry {
  const char* name;
  ScenarioFn fn;
};

const ScenarioEntry kScenarios[] = {
    {"open_loop_step", sim::run_open_loop_step}, {"encoder_speed", sim::run_encoder_speed},
    {"wheel_pid_step", sim::run_wheel_pid_step}, {"chassis_twist", sim::run_chassis_twist},
    {"odometry_asym", sim::run_odometry_asym},   {"drive_straight", sim::run_drive_straight},
    {"turn", sim::run_turn},
};

void print_usage() {
  std::cerr
      << "usage: chassis_sim <scenario> [--out PATH] [--kp X] [--ki X] [--kd X]\n"
         "                   [--alpha X] [--d-alpha X] [--asym FRACTION]\n"
         "scenarios:\n"
         "  open_loop_step encoder_speed wheel_pid_step chassis_twist\n"
         "  odometry_asym drive_straight turn\n"
         "options:\n"
         "  --out PATH    output CSV (default: out/<scenario>.csv)\n"
         "  --kp/--ki/--kd X   wheel speed PID gains (both wheels)\n"
         "  --alpha X     wheel speed estimator low-pass alpha, (0, 1] (both wheels)\n"
         "  --d-alpha X   PID derivative low-pass alpha, (0, 1] (both wheels)\n"
         "  --asym FRACTION  right motor asymmetry as a fraction, e.g. 0.05 = +5%, -0.05 = -5%;\n"
         "                must be in (-1, 1)\n";
}

// 把字串整個轉成有限的 double；失敗回傳 false
bool parse_double(const char* s, double* out) {
  if (s == nullptr || *s == '\0') return false;
  char* end = nullptr;
  const double v = std::strtod(s, &end);
  if (end == s || *end != '\0' || !std::isfinite(v)) return false;
  *out = v;
  return true;
}

bool in_alpha_range(double a) { return a > 0.0 && a <= 1.0; }

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    print_usage();
    return 2;
  }

  const std::string scenario = argv[1];
  ScenarioFn fn = nullptr;
  for (const ScenarioEntry& e : kScenarios) {
    if (scenario == e.name) fn = e.fn;
  }
  if (fn == nullptr) {
    std::cerr << "unknown scenario: " << scenario << "\n";
    print_usage();
    return 2;
  }

  sim::ScenarioOptions opt;  // 預設值取自 config/
  std::string out_path = "out/" + scenario + ".csv";

  for (int i = 2; i < argc; ++i) {
    const std::string flag = argv[i];
    if (i + 1 >= argc) {
      std::cerr << "missing value for " << flag << "\n";
      print_usage();
      return 2;
    }
    const char* value = argv[++i];
    if (flag == "--out") {
      out_path = value;
      continue;
    }
    double v = 0.0;
    if (!parse_double(value, &v)) {
      std::cerr << "invalid number for " << flag << ": " << value << "\n";
      print_usage();
      return 2;
    }
    // 增益與濾波係數同時套用到左右兩輪
    if (flag == "--kp") {
      opt.controller.left.pid.kp = opt.controller.right.pid.kp = static_cast<float>(v);
    } else if (flag == "--ki") {
      opt.controller.left.pid.ki = opt.controller.right.pid.ki = static_cast<float>(v);
    } else if (flag == "--kd") {
      opt.controller.left.pid.kd = opt.controller.right.pid.kd = static_cast<float>(v);
    } else if (flag == "--alpha" && in_alpha_range(v)) {
      opt.controller.left.est.lpf_alpha = opt.controller.right.est.lpf_alpha =
          static_cast<float>(v);
    } else if (flag == "--d-alpha" && in_alpha_range(v)) {
      opt.controller.left.pid.d_lpf_alpha = opt.controller.right.pid.d_lpf_alpha =
          static_cast<float>(v);
    } else if (flag == "--asym" && v > -1.0 && v < 1.0) {
      opt.plant = sim::with_motor_asymmetry(opt.plant, v);
    } else {
      std::cerr << "unknown option or value out of range: " << flag << " " << value << "\n";
      print_usage();
      return 2;
    }
  }

  const std::vector<sim::LogRow> rows = fn(opt);

  // 自動建立輸出資料夾（例如 out/）
  const std::filesystem::path path(out_path);
  if (path.has_parent_path()) {
    std::error_code ec;
    std::filesystem::create_directories(path.parent_path(), ec);
    if (ec) {
      std::cerr << "cannot create directory " << path.parent_path().string() << ": "
                << ec.message() << "\n";
      return 1;
    }
  }
  if (!sim::write_csv(out_path, rows)) {
    std::cerr << "cannot write " << out_path << "\n";
    return 1;
  }

  // 簡短摘要：最後一列（方便不畫圖也能先看結果）
  std::cout << "wrote " << out_path << " (" << rows.size() << " rows)\n";
  if (!rows.empty()) {
    const sim::LogRow& r = rows.back();
    char buf[512];
    std::snprintf(buf, sizeof(buf),
                  "final t=%.2f s\n"
                  "  left : target=%.3f meas=%.3f true=%.3f duty=%.3f\n"
                  "  right: target=%.3f meas=%.3f true=%.3f duty=%.3f\n"
                  "  true pose: x=%.4f y=%.4f theta=%.4f rad\n"
                  "  odom pose: x=%.4f y=%.4f theta=%.4f rad\n",
                  r.t, r.left_target, r.left_meas, r.left_true, r.left_duty, r.right_target,
                  r.right_meas, r.right_true, r.right_duty, r.x, r.y, r.theta, r.odom_x, r.odom_y,
                  r.odom_theta);
    std::cout << buf;
  }
  return 0;
}
