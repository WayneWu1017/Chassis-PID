#include "sim/metrics.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>

namespace sim {

namespace {

constexpr double kTimeEps = 1e-9;      // 比較時間用的容差 [s]（k·0.01 這類浮點誤差）
constexpr double kSteadyWindowS = 0.2;  // 穩態誤差取平均的視窗長度 [s]

bool in_window(double t, double t_from, double t_to) {
  return t >= t_from - kTimeEps && t <= t_to + kTimeEps;
}

}  // namespace

StepMetrics step_metrics(const std::vector<double>& t, const std::vector<double>& y,
                         double t_step, double y_initial, double y_target, double t_end,
                         double settle_band_frac) {
  const double inf = std::numeric_limits<double>::infinity();
  StepMetrics m{0.0, inf, inf};
  const std::size_t n = std::min(t.size(), y.size());

  const double step_size = std::fabs(y_target - y_initial);  // 步階大小
  const double dir = (y_target >= y_initial) ? 1.0 : -1.0;    // 步階方向（往上 +1、往下 −1）
  const double band = settle_band_frac * step_size;           // 安定帶半寬

  // 超越量與安定時間：只看 [t_step, t_end]
  double max_beyond = 0.0;        // 沿步階方向衝過目標的最大量
  bool any_sample = false;
  bool settled = false;           // 從最近一次進入安定帶到目前的樣本，是否都在帶內
  double settle_t = inf;          // 最近一次「進入帶內」的樣本時間 [s]
  for (std::size_t i = 0; i < n; ++i) {
    if (!in_window(t[i], t_step, t_end)) continue;
    any_sample = true;
    max_beyond = std::max(max_beyond, dir * (y[i] - y_target));
    const bool inside = std::fabs(y[i] - y_target) <= band;
    if (inside && !settled) {
      settled = true;
      settle_t = t[i];  // 進入帶內；若之後又離開，這個值會被下一次進入覆蓋
    } else if (!inside) {
      settled = false;
      settle_t = inf;
    }
  }
  if (any_sample && step_size > 0.0) {
    m.overshoot_pct = 100.0 * max_beyond / step_size;
  }
  if (settled) {
    m.settling_time_s = std::max(0.0, settle_t - t_step);
  }

  // 穩態誤差：[t_end − 0.2 s, t_end] 的平均值（仍限制在 t_step 之後）
  double sum = 0.0;
  int count = 0;
  for (std::size_t i = 0; i < n; ++i) {
    if (!in_window(t[i], std::max(t_step, t_end - kSteadyWindowS), t_end)) continue;
    sum += y[i];
    ++count;
  }
  if (count > 0) {
    const double ref = (std::fabs(y_target) > 0.0) ? std::fabs(y_target) : step_size;
    if (ref > 0.0) {
      m.steady_state_error_pct = 100.0 * std::fabs(sum / count - y_target) / ref;
    } else {
      m.steady_state_error_pct = 0.0;  // 目標與步階都是 0：沒有可比較的基準
    }
  }
  return m;
}

}  // namespace sim
