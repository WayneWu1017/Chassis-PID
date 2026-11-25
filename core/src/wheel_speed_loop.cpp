// 單一車輪速度迴路（膠水程式，AI 寫好的，不是 TODO）。
// 只負責把估測器與 PID 接在一起；兩者的演算法在階段 1、2 的檔案裡。
#include "chassis/wheel_speed_loop.hpp"

namespace chassis {

WheelSpeedLoop::WheelSpeedLoop(const WheelLoopConfig& cfg)
    : est_(cfg.est), pid_(cfg.pid) {}

void WheelSpeedLoop::reset(int32_t count) {
  est_.reset(count);
  pid_.reset();
}

float WheelSpeedLoop::update(float target_rad_s, int32_t count, float dt_s) {
  // 先量測（計數 → 輪速），再用量測值算佔空比
  const float measured = est_.update(count, dt_s);
  return pid_.update(target_rad_s, measured, dt_s);
}

float WheelSpeedLoop::measured_rad_s() const { return est_.speed_rad_s(); }

}  // namespace chassis
