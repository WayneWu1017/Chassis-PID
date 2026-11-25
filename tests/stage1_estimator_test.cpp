// [stage1] 階段 1：輪速估測測試
#include "doctest/doctest.h"

#include <cmath>
#include <cstdint>

#include "chassis/wheel_speed_estimator.hpp"

namespace {

constexpr float kTwoPiF = 6.2831853f;
constexpr int32_t kCountsPerRev = 1320;  // 30 減速比 × 11 PPR × 4 倍頻
constexpr float kDt = 0.01f;             // 控制週期 [s]

// 每步 n 格、每步 dt 秒時的車輪角速度 [rad/s]
float counts_to_rad_s(float counts, float dt_s) {
  return counts * kTwoPiF / static_cast<float>(kCountsPerRev) / dt_s;
}

}  // namespace

TEST_CASE("count delta handles normal and wrapped counters") {
  CHECK(chassis::encoder_count_delta(110, 100) == 10);
  CHECK(chassis::encoder_count_delta(90, 100) == -10);
  CHECK(chassis::encoder_count_delta(INT32_MIN + 4, INT32_MAX - 5) == 10);
  CHECK(chassis::encoder_count_delta(INT32_MAX - 5, INT32_MIN + 4) == -10);
}

TEST_CASE("one wheel revolution in one second is 2*pi rad/s (no filter)") {
  chassis::WheelSpeedEstimator est({kCountsPerRev, 1.0f});
  est.reset(0);
  CHECK(est.update(1320, 1.0f) == doctest::Approx(6.2831853f));
  CHECK(est.speed_rad_s() == doctest::Approx(6.2831853f));
}

TEST_CASE("negative direction is symmetric") {
  chassis::WheelSpeedEstimator est({kCountsPerRev, 1.0f});
  est.reset(0);
  CHECK(est.update(-1320, 1.0f) == doctest::Approx(-6.2831853f));
}

TEST_CASE("speed across counter wrap has no spike") {
  chassis::WheelSpeedEstimator est({kCountsPerRev, 1.0f});
  est.reset(INT32_MAX - 5);
  const float v = est.update(INT32_MIN + 4, kDt);
  CHECK(v == doctest::Approx(counts_to_rad_s(10.0f, kDt)));
}

TEST_CASE("dt <= 0 leaves state unchanged and finite") {
  chassis::WheelSpeedEstimator est({kCountsPerRev, 1.0f});
  est.reset(0);
  const float v1 = est.update(13, kDt);
  // 先確認有一個非零的有效速度，後面的「不變」才有意義
  REQUIRE(v1 == doctest::Approx(counts_to_rad_s(13.0f, kDt)));

  const float v_zero = est.update(100, 0.0f);
  CHECK(std::isfinite(v_zero));
  CHECK(v_zero == v1);
  CHECK(est.speed_rad_s() == v1);

  const float v_neg = est.update(200, -0.01f);
  CHECK(std::isfinite(v_neg));
  CHECK(v_neg == v1);
  CHECK(est.speed_rad_s() == v1);

  // 無效的 update 也不能改到「上一次計數」：再來一筆以 13 為基準 +13 格的有效資料，速度不變
  const float v2 = est.update(26, kDt);
  CHECK(v2 == doctest::Approx(v1));
}

TEST_CASE("low-pass filter alpha=0.5 converges geometrically") {
  // 每步固定 13 格、dt = 0.01 s → 原始速度 raw = 13·2π/1320/0.01 ≈ 6.188 rad/s
  const float raw = counts_to_rad_s(13.0f, kDt);
  chassis::WheelSpeedEstimator est({kCountsPerRev, 0.5f});
  est.reset(0);

  int32_t count = 13;
  // 第一步從 0 出發，alpha = 0.5 → 剛好一半
  CHECK(est.update(count, kDt) == doctest::Approx(raw * 0.5f));
  // 第二步：與目標的差距再減半 → 0.75 raw
  count += 13;
  CHECK(est.update(count, kDt) == doctest::Approx(raw * 0.75f));

  // 再 18 步（共 20 步）：差距只剩 raw / 2^20，遠小於 1%
  float v = 0.0f;
  for (int k = 0; k < 18; ++k) {
    count += 13;
    v = est.update(count, kDt);
  }
  CHECK(v == doctest::Approx(raw).epsilon(0.01));
  // 單調逼近、不超過目標
  CHECK(v <= raw * 1.0001f);
}
