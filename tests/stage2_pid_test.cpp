// [stage2] 階段 2：輪速 PID 測試
#include "doctest/doctest.h"

#include <cmath>

#include "chassis/pid.hpp"

namespace {

constexpr float kDt = 0.01f;  // 控制週期 [s]

// 測試用設定：預設輸出範圍 ±100（大到不會飽和）、微分不濾波
chassis::PidConfig cfg(float kp, float ki, float kd, float out_min = -100.0f,
                       float out_max = 100.0f, float d_lpf_alpha = 1.0f) {
  return chassis::PidConfig{kp, ki, kd, out_min, out_max, d_lpf_alpha};
}

}  // namespace

TEST_CASE("P only") {
  chassis::Pid pid(cfg(2.0f, 0.0f, 0.0f));
  // 只有比例項：預期值自己推推看
  CHECK(pid.update(1.0f, 0.25f, kDt) == doctest::Approx(1.5f));
}

TEST_CASE("I only accumulates") {
  chassis::Pid pid(cfg(0.0f, 1.0f, 0.0f));
  float out = 0.0f;
  for (int k = 0; k < 10; ++k) {
    out = pid.update(1.0f, 0.0f, kDt);
  }
  // 固定誤差 10 步之後的積分貢獻（預期值自己推推看；輸出用的是更新後的積分項）
  CHECK(pid.i_term() == doctest::Approx(0.1f));
  CHECK(out == doctest::Approx(0.1f));
}

TEST_CASE("D acts on measurement: setpoint step gives no kick") {
  chassis::Pid pid(cfg(0.0f, 0.0f, 1.0f));
  pid.update(0.0f, 0.0f, kDt);
  // setpoint 0 → 10，量測不變：沒有微分突波
  CHECK(pid.update(10.0f, 0.0f, kDt) == doctest::Approx(0.0f));
  // 對照組：量測值改變時微分項確實有作用（預期值自己推推看）
  CHECK(pid.update(10.0f, 0.1f, kDt) == doctest::Approx(-10.0f));
}

TEST_CASE("D opposes rising measurement") {
  chassis::Pid pid(cfg(0.0f, 0.0f, 1.0f));
  pid.update(0.0f, 0.0f, kDt);
  CHECK(pid.update(0.0f, 0.1f, kDt) == doctest::Approx(-10.0f));
}

TEST_CASE("D opposes falling measurement") {
  chassis::Pid pid(cfg(0.0f, 0.0f, 1.0f));
  pid.update(0.0f, 0.0f, kDt);
  CHECK(pid.update(0.0f, -0.1f, kDt) == doctest::Approx(10.0f));
}

TEST_CASE("first update has no D even if measurement is non-zero") {
  chassis::Pid pid(cfg(0.0f, 0.0f, 1.0f));
  CHECK(pid.update(5.0f, 5.0f, kDt) == doctest::Approx(0.0f));
  // 對照組：第二次起微分項開始作用
  CHECK(pid.update(5.0f, 5.1f, kDt) == doctest::Approx(-10.0f));
}

TEST_CASE("D low-pass filter alpha=0.5") {
  chassis::Pid pid(cfg(0.0f, 0.0f, 1.0f, -100.0f, 100.0f, 0.5f));
  pid.update(0.0f, 0.0f, kDt);
  // 濾波器從 0 出發（預期值由 alpha = 0.5 算出，自己推推看）
  CHECK(pid.update(0.0f, 0.1f, kDt) == doctest::Approx(-5.0f));
  // 量測不再變：濾波後的微分逐步回到 0
  CHECK(pid.update(0.0f, 0.1f, kDt) == doctest::Approx(-2.5f));
}

TEST_CASE("output is clamped") {
  chassis::Pid pid(cfg(100.0f, 0.0f, 0.0f, -1.0f, 1.0f));
  CHECK(pid.update(1.0f, 0.0f, kDt) == doctest::Approx(1.0f));
  CHECK(pid.update(-1.0f, 0.0f, kDt) == doctest::Approx(-1.0f));
}

TEST_CASE("anti-windup: leaves saturation quickly after error reverses") {
  chassis::Pid pid(cfg(0.0f, 10.0f, 0.0f, -1.0f, 1.0f));
  float out = 0.0f;
  // 1 秒的持續正誤差：沒有抗飽和時積分會遠超過輸出上限
  for (int k = 0; k < 100; ++k) {
    out = pid.update(1.0f, 0.0f, kDt);
  }
  CHECK(out == doctest::Approx(1.0f));
  CHECK(pid.i_term() <= 1.0001f);
  CHECK(pid.i_term() >= 0.99f);

  // 誤差反向（e = −1）：15 步內輸出要轉負
  int steps_to_negative = -1;
  for (int k = 1; k <= 15; ++k) {
    if (pid.update(-1.0f, 0.0f, kDt) < 0.0f) {
      steps_to_negative = k;
      break;
    }
  }
  CHECK(steps_to_negative > 0);
  CHECK(steps_to_negative <= 15);
}

TEST_CASE("anti-windup: integration pauses while output is saturated in the same direction") {
  // kp 1、e = 1 時 P 單獨就已頂到上限 1；積分不應該再往上堆。
  // （若只把積分項夾在 ±1，它會堆到 1；條件積分會讓它停在遠小於 1 的地方。）
  chassis::Pid pid(cfg(1.0f, 10.0f, 0.0f, -1.0f, 1.0f));
  float out = 0.0f;
  for (int k = 0; k < 100; ++k) {
    out = pid.update(1.0f, 0.0f, kDt);
  }
  CHECK(out == doctest::Approx(1.0f));
  CHECK(pid.i_term() >= 0.0f);
  CHECK(pid.i_term() < 0.5f);
}

TEST_CASE("i_term stays within output limits on the negative side") {
  chassis::Pid pid(cfg(0.0f, 10.0f, 0.0f, -1.0f, 1.0f));
  float out = 0.0f;
  for (int k = 0; k < 100; ++k) {
    out = pid.update(-1.0f, 0.0f, kDt);
  }
  CHECK(out == doctest::Approx(-1.0f));
  CHECK(pid.i_term() >= -1.0001f);
  CHECK(pid.i_term() <= -0.99f);
}

TEST_CASE("negative setpoint is symmetric") {
  chassis::Pid pos(cfg(0.05f, 0.5f, 0.0f));
  chassis::Pid neg(cfg(0.05f, 0.5f, 0.0f));
  float out_pos = 0.0f;
  float out_neg = 0.0f;
  for (int k = 0; k < 10; ++k) {
    out_pos = pos.update(15.0f, 0.0f, kDt);
    out_neg = neg.update(-15.0f, 0.0f, kDt);
  }
  // P、I 都有作用、沒有飽和（預期值自己推推看）
  CHECK(out_pos == doctest::Approx(1.5f));
  CHECK(out_neg == doctest::Approx(-out_pos));
  CHECK(neg.i_term() == doctest::Approx(-pos.i_term()));
}

TEST_CASE("dt <= 0 does not change state and is finite") {
  chassis::Pid pid(cfg(1.0f, 1.0f, 1.0f));
  pid.update(1.0f, 0.0f, kDt);  // 第一次：沒有 D
  pid.update(1.0f, 0.0f, kDt);  // 量測沒變：D 為 0
  const float i_before = pid.i_term();
  // 先確認積分項非零，後面的「不變」才有意義
  REQUIRE(i_before == doctest::Approx(0.02f));

  // 無效 dt：回傳「P + 目前積分」夾到上下限（標頭約定），不改任何狀態
  const float out_zero = pid.update(1.0f, 0.5f, 0.0f);
  CHECK(std::isfinite(out_zero));
  CHECK(out_zero == doctest::Approx(0.52f));
  CHECK(pid.i_term() == i_before);

  const float out_neg = pid.update(1.0f, 0.5f, -0.01f);
  CHECK(std::isfinite(out_neg));
  CHECK(out_neg == doctest::Approx(0.52f));
  CHECK(pid.i_term() == i_before);

  const float out_nan = pid.update(1.0f, 0.5f, NAN);
  CHECK(std::isfinite(out_nan));
  CHECK(out_nan == doctest::Approx(0.52f));
  CHECK(pid.i_term() == i_before);

  // 「上一次量測」也不能被無效呼叫改掉：量測回到 0（與上次有效值相同）
  // → 這一步不應該出現微分項；若誤存了無效呼叫的量測，這裡會多出很大的微分。
  CHECK(pid.update(1.0f, 0.0f, kDt) == doctest::Approx(1.03f));
}

TEST_CASE("dt <= 0 on the very first call does not start D history") {
  chassis::Pid pid(cfg(0.0f, 0.0f, 1.0f));
  CHECK(pid.update(0.0f, 7.0f, 0.0f) == doctest::Approx(0.0f));
  // 第一次「有效」呼叫：仍視為第一次，D = 0
  CHECK(pid.update(0.0f, 0.0f, kDt) == doctest::Approx(0.0f));
  // 對照組：之後量測變化會產生微分
  CHECK(pid.update(0.0f, 0.1f, kDt) == doctest::Approx(-10.0f));
}

TEST_CASE("reset clears integral and derivative history") {
  chassis::Pid pid(cfg(0.0f, 10.0f, 1.0f, -100.0f, 100.0f, 0.5f));
  // 先累積一段積分
  for (int k = 0; k < 20; ++k) {
    pid.update(1.0f, 0.0f, kDt);
  }
  // 再讓量測改變一次，留下非零的濾波微分
  pid.update(1.0f, 0.1f, kDt);
  REQUIRE(pid.i_term() > 1.0f);

  pid.reset();
  CHECK(pid.i_term() == 0.0f);

  // reset 後第一次：量測 5（與 reset 前的 0.1 差很多）也沒有微分突波；e = 0 → 輸出 0
  CHECK(pid.update(5.0f, 5.0f, kDt) == doctest::Approx(0.0f));
  CHECK(pid.i_term() == 0.0f);

  // 對照組：濾波器與積分也要從 0 重新開始（預期值自己推推看；
  // 若濾波器殘留 reset 前的值，結果會明顯更負）
  CHECK(pid.update(5.0f, 5.1f, kDt) == doctest::Approx(-5.01f));
}
