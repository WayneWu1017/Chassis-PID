// [stage5] 階段 5：速率限制器與運動控制器測試
#include "doctest/doctest.h"

#include <cmath>

#include "chassis/motion_controller.hpp"
#include "chassis/slew_rate_limiter.hpp"
#include "chassis/units.hpp"

namespace {

constexpr float kPi = 3.14159265358979f;  // π [rad]
constexpr float kDeg = kPi / 180.0f;      // 1° [rad]
constexpr float kDt = 0.01f;              // 控制週期 [s]

// 測試預設設定：
//   v_max 0.3 m/s、a_max 0.5 m/s²、omega_max 2.0 rad/s、alpha_max 4.0 rad/s²、
//   kp_dist 2.0、kp_heading 3.0、kp_theta 4.0、dist_tol 0.005 m、angle_tol 0.01 rad
const chassis::MotionConfig kCfg{0.3f, 0.5f, 2.0f, 4.0f, 2.0f,
                                 3.0f, 4.0f, 0.005f, 0.01f};

bool is_finite(const chassis::BodyTwist& t) {
  return std::isfinite(t.v_m_s) && std::isfinite(t.omega_rad_s);
}

// 理想的車子：完全照命令的車體速度移動（沒有打滑、沒有延遲），走 dt 秒。
chassis::Pose2D integrate(const chassis::Pose2D& p, const chassis::BodyTwist& t,
                          float dt) {
  chassis::Pose2D out = p;
  out.x_m += t.v_m_s * std::cos(p.theta_rad) * dt;
  out.y_m += t.v_m_s * std::sin(p.theta_rad) * dt;
  out.theta_rad = chassis::wrap_angle(p.theta_rad + t.omega_rad_s * dt);
  return out;
}

}  // namespace

// ===========================================================================
// SlewRateLimiter
// ===========================================================================

TEST_CASE("slew limiter ramps at max rate") {
  chassis::SlewRateLimiter lim(1.0f);  // 1 /s
  float out = 0.0f;
  for (int k = 0; k < 10; ++k) {
    out = lim.update(1.0f, kDt);
  }
  // 10 步之後只爬到 0.1，還沒到 target 1
  CHECK(out == doctest::Approx(0.1f));
  CHECK(lim.value() == doctest::Approx(0.1f));
}

TEST_CASE("slew limiter reaches target exactly without overshoot") {
  chassis::SlewRateLimiter lim(1.0f);
  for (int k = 0; k < 200; ++k) {
    lim.update(0.5f, kDt);
    CHECK(lim.value() <= 0.5f + 1e-6f);  // 不能衝過頭
  }
  CHECK(lim.value() == doctest::Approx(0.5f));
  // 這一步就到得了：剛好等於 target
  CHECK(lim.update(0.503f, kDt) == doctest::Approx(0.503f));
}

TEST_CASE("slew limiter is symmetric going down") {
  chassis::SlewRateLimiter lim(1.0f);
  lim.reset(0.2f);
  CHECK(lim.value() == doctest::Approx(0.2f));
  float out = 0.0f;
  for (int k = 0; k < 10; ++k) {
    out = lim.update(-1.0f, kDt);
  }
  // 往下也是每秒最多 1：0.2 → 0.1
  CHECK(out == doctest::Approx(0.1f));
  for (int k = 0; k < 10; ++k) {
    out = lim.update(-1.0f, kDt);
  }
  CHECK(std::fabs(out) < 1e-5f);
  for (int k = 0; k < 10; ++k) {
    out = lim.update(-1.0f, kDt);
  }
  CHECK(out == doctest::Approx(-0.1f));
}

TEST_CASE("slew limiter dt<=0 holds value") {
  chassis::SlewRateLimiter lim(1.0f);
  lim.reset(0.3f);
  CHECK(lim.update(1.0f, 0.0f) == doctest::Approx(0.3f));
  CHECK(lim.update(1.0f, -0.01f) == doctest::Approx(0.3f));
  const float out_nan = lim.update(1.0f, std::nanf(""));
  CHECK(std::isfinite(out_nan));
  CHECK(out_nan == doctest::Approx(0.3f));
  CHECK(lim.value() == doctest::Approx(0.3f));
  // 時間恢復前進後照常爬升
  CHECK(lim.update(1.0f, kDt) == doctest::Approx(0.31f));
}

// ===========================================================================
// MotionController：直走
// ===========================================================================

TEST_CASE("straight from origin commands forward v, zero omega") {
  chassis::MotionController mc(kCfg);
  mc.start_straight(chassis::Pose2D{0.0f, 0.0f, 0.0f}, 1.0f);
  CHECK_FALSE(mc.done());
  const chassis::BodyTwist t = mc.update(chassis::Pose2D{0.0f, 0.0f, 0.0f}, kDt);
  CHECK(t.v_m_s > 0.0f);
  // 第一步受加速度限制：v ≈ 0.005 m/s
  CHECK(t.v_m_s == doctest::Approx(0.005f));
  CHECK(std::fabs(t.omega_rad_s) < 1e-6f);
  CHECK_FALSE(mc.done());
}

TEST_CASE("straight ramps up by a_max and saturates at v_max") {
  chassis::MotionController mc(kCfg);
  const chassis::Pose2D origin{0.0f, 0.0f, 0.0f};
  mc.start_straight(origin, 1.0f);
  float prev_v = 0.0f;
  float v = 0.0f;
  for (int k = 0; k < 100; ++k) {  // 位姿固定在起點，剩餘距離一直是 1 m
    v = mc.update(origin, kDt).v_m_s;
    // 每步的增量不超過 a_max · dt（0.005 m/s）
    CHECK(v - prev_v <= 0.005f + 1e-6f);
    CHECK(v <= 0.3f + 1e-6f);
    prev_v = v;
  }
  // 1 s 之後已經到達上限 0.3 m/s
  CHECK(v == doctest::Approx(0.3f));
}

TEST_CASE("straight corrects heading drift") {
  chassis::MotionController mc(kCfg);
  mc.start_straight(chassis::Pose2D{0.0f, 0.0f, 0.0f}, 1.0f);
  // 車頭偏左 0.05 rad → 要向右轉回來（ω < 0）
  chassis::BodyTwist t = mc.update(chassis::Pose2D{0.0f, 0.0f, 0.05f}, kDt);
  CHECK(t.omega_rad_s < 0.0f);
  CHECK(t.omega_rad_s == doctest::Approx(-0.15f));
  // 車頭偏右 → 向左轉回來
  t = mc.update(chassis::Pose2D{0.0f, 0.0f, -0.05f}, kDt);
  CHECK(t.omega_rad_s == doctest::Approx(0.15f));
  // 偏很大：ω 夾在 omega_max（2 rad/s）
  t = mc.update(chassis::Pose2D{0.0f, 0.0f, 1.5f}, kDt);
  CHECK(t.omega_rad_s == doctest::Approx(-2.0f));
}

TEST_CASE("straight heading error wraps across pi") {
  // 起始航向 179°，目前航向 -179°（其實只往左偏了 2°）→ 要向右修（ω < 0），
  // 而且是很小的修正，不是夾到上限
  chassis::MotionController mc(kCfg);
  mc.start_straight(chassis::Pose2D{0.0f, 0.0f, 179.0f * kDeg}, 1.0f);
  const chassis::BodyTwist t =
      mc.update(chassis::Pose2D{0.0f, 0.0f, -179.0f * kDeg}, kDt);
  CHECK(t.omega_rad_s < 0.0f);
  CHECK(t.omega_rad_s > -0.2f);
}

TEST_CASE("straight done within tolerance outputs zero") {
  chassis::MotionController mc(kCfg);
  mc.start_straight(chassis::Pose2D{0.0f, 0.0f, 0.0f}, 1.0f);
  // 剩 0.01 m（> 0.005 門檻）：還沒完成，仍往前
  chassis::BodyTwist t = mc.update(chassis::Pose2D{0.99f, 0.0f, 0.0f}, kDt);
  CHECK_FALSE(mc.done());
  CHECK(t.v_m_s > 0.0f);
  // 剩 0.003 m（< 門檻）：完成，輸出 0
  t = mc.update(chassis::Pose2D{0.997f, 0.0f, 0.02f}, kDt);
  CHECK(mc.done());
  CHECK(t.v_m_s == 0.0f);
  CHECK(t.omega_rad_s == 0.0f);
  // 完成後就算位姿又跑掉，也維持完成、輸出 0（直到下一次 start）
  t = mc.update(chassis::Pose2D{0.5f, 0.0f, 0.3f}, kDt);
  CHECK(mc.done());
  CHECK(t.v_m_s == 0.0f);
  CHECK(t.omega_rad_s == 0.0f);
}

TEST_CASE("straight progress is projected on the start heading") {
  // 起點 (1, 2)、航向 +90°（朝世界 +y），走 0.5 m
  chassis::MotionController mc(kCfg);
  const chassis::Pose2D start{1.0f, 2.0f, kPi / 2.0f};
  mc.start_straight(start, 0.5f);
  // 往世界 +x 側移 0.5 m：沿起始航向沒有前進，不算完成
  mc.update(chassis::Pose2D{1.5f, 2.0f, kPi / 2.0f}, kDt);
  CHECK_FALSE(mc.done());
  // 沿 +y 前進 0.498 m、另外側移 0.1 m：側移不算，剩 0.002 m → 完成
  const chassis::BodyTwist t =
      mc.update(chassis::Pose2D{1.1f, 2.498f, kPi / 2.0f}, kDt);
  CHECK(mc.done());
  CHECK(t.v_m_s == 0.0f);
}

TEST_CASE("straight overshoot commands negative v") {
  chassis::MotionController mc(kCfg);
  mc.start_straight(chassis::Pose2D{0.0f, 0.0f, 0.0f}, 1.0f);
  // 已經走到 1.1 m（超過 0.1 m）：要往回走
  const chassis::BodyTwist t = mc.update(chassis::Pose2D{1.1f, 0.0f, 0.0f}, kDt);
  CHECK_FALSE(mc.done());
  CHECK(t.v_m_s < 0.0f);
  CHECK(t.v_m_s == doctest::Approx(-0.005f));
}

TEST_CASE("straight reverse (negative distance) is symmetric to forward") {
  chassis::MotionController fwd(kCfg);
  chassis::MotionController rev(kCfg);
  const chassis::Pose2D origin{0.0f, 0.0f, 0.0f};
  fwd.start_straight(origin, 1.0f);
  rev.start_straight(origin, -1.0f);
  CHECK_FALSE(rev.done());
  float v_rev = 0.0f;
  for (int k = 0; k < 100; ++k) {
    const float v_fwd = fwd.update(origin, kDt).v_m_s;
    v_rev = rev.update(origin, kDt).v_m_s;
    CHECK(v_rev == doctest::Approx(-v_fwd));
  }
  CHECK(v_rev == doctest::Approx(-0.3f));
  // 倒車時航向偏左 → 一樣向右修回起始航向
  const chassis::BodyTwist t = rev.update(chassis::Pose2D{0.0f, 0.0f, 0.05f}, kDt);
  CHECK(t.omega_rad_s == doctest::Approx(-0.15f));
  // 退到 -0.997 m：完成
  rev.update(chassis::Pose2D{-0.997f, 0.0f, 0.0f}, kDt);
  CHECK(rev.done());
}

TEST_CASE("straight closed loop on an ideal robot stops at the target") {
  chassis::MotionController mc(kCfg);
  chassis::Pose2D pose{0.2f, -0.1f, 30.0f * kDeg};
  mc.start_straight(pose, 0.8f);
  const chassis::Pose2D start = pose;
  int steps = 0;
  while (!mc.done() && steps < 2000) {  // 最多 20 s
    const chassis::BodyTwist t = mc.update(pose, kDt);
    REQUIRE(is_finite(t));
    CHECK(std::fabs(t.v_m_s) <= 0.3f + 1e-6f);
    pose = integrate(pose, t, kDt);
    ++steps;
  }
  CHECK(mc.done());
  CHECK(steps < 2000);
  // 終點 = 起點沿 30° 方向 0.8 m，誤差在門檻附近
  const float ex = start.x_m + 0.8f * std::cos(start.theta_rad);
  const float ey = start.y_m + 0.8f * std::sin(start.theta_rad);
  CHECK(std::fabs(pose.x_m - ex) < 0.01f);
  CHECK(std::fabs(pose.y_m - ey) < 0.01f);
}

TEST_CASE("straight dt<=0 or NaN: finite output, velocity held") {
  chassis::MotionController mc(kCfg);
  const chassis::Pose2D origin{0.0f, 0.0f, 0.0f};
  mc.start_straight(origin, 1.0f);
  chassis::BodyTwist t = mc.update(origin, kDt);
  const float v1 = t.v_m_s;
  CHECK(v1 > 0.0f);
  t = mc.update(origin, 0.0f);
  CHECK(is_finite(t));
  CHECK(t.v_m_s == doctest::Approx(v1));  // 時間沒前進：不再加速
  t = mc.update(origin, std::nanf(""));
  CHECK(is_finite(t));
  CHECK(t.v_m_s == doctest::Approx(v1));
  t = mc.update(origin, kDt);
  CHECK(t.v_m_s == doctest::Approx(0.01f));  // 恢復後接著爬升
}

// ===========================================================================
// MotionController：轉彎
// ===========================================================================

TEST_CASE("turn +90 deg from 170 deg goes positive (wraps through pi)") {
  chassis::MotionController mc(kCfg);
  mc.start_turn(chassis::Pose2D{0.0f, 0.0f, 170.0f * kDeg}, kPi / 2.0f);
  CHECK_FALSE(mc.done());
  // 在起點：往正方向轉（不是反向轉 270°）；第一步受角加速度限制 ω ≈ 0.04 rad/s
  chassis::BodyTwist t = mc.update(chassis::Pose2D{0.0f, 0.0f, 170.0f * kDeg}, kDt);
  CHECK(t.omega_rad_s > 0.0f);
  CHECK(t.omega_rad_s == doctest::Approx(0.04f));
  CHECK(t.v_m_s == 0.0f);
  // 已經跨過 ±π，到了 -110°：還差 10°（大於門檻），仍往正方向轉
  t = mc.update(chassis::Pose2D{0.0f, 0.0f, -110.0f * kDeg}, kDt);
  CHECK_FALSE(mc.done());
  CHECK(t.omega_rad_s > 0.0f);
  // 170° + 90° = 260° ≡ -100°：到了就完成
  t = mc.update(chassis::Pose2D{0.0f, 0.0f, -100.0f * kDeg}, kDt);
  CHECK(mc.done());
  CHECK(t.omega_rad_s == 0.0f);
  CHECK(t.v_m_s == 0.0f);
}

TEST_CASE("turn ramps by alpha_max, saturates at omega_max, v stays 0") {
  chassis::MotionController mc(kCfg);
  const chassis::Pose2D start{0.3f, 0.4f, 0.0f};
  mc.start_turn(start, kPi / 2.0f);
  float prev_w = 0.0f;
  float w = 0.0f;
  for (int k = 0; k < 100; ++k) {  // 航向固定在起點，一直差 90°
    const chassis::BodyTwist t = mc.update(start, kDt);
    w = t.omega_rad_s;
    CHECK(t.v_m_s == 0.0f);
    // 每步的增量不超過 alpha_max · dt（0.04 rad/s）
    CHECK(w - prev_w <= 0.04f + 1e-5f);
    CHECK(w <= 2.0f + 1e-5f);
    prev_w = w;
  }
  CHECK(w == doctest::Approx(2.0f));
}

TEST_CASE("turn negative angle is symmetric") {
  chassis::MotionController left(kCfg);
  chassis::MotionController right(kCfg);
  const chassis::Pose2D start{0.0f, 0.0f, 0.0f};
  left.start_turn(start, kPi / 2.0f);
  right.start_turn(start, -kPi / 2.0f);
  for (int k = 0; k < 80; ++k) {
    const float wl = left.update(start, kDt).omega_rad_s;
    const float wr = right.update(start, kDt).omega_rad_s;
    CHECK(wr < 0.0f);
    CHECK(wr == doctest::Approx(-wl));
  }
  right.update(chassis::Pose2D{0.0f, 0.0f, -90.0f * kDeg}, kDt);
  CHECK(right.done());
}

TEST_CASE("turn overshoot commands the other direction") {
  chassis::MotionController mc(kCfg);
  mc.start_turn(chassis::Pose2D{0.0f, 0.0f, 0.0f}, kPi / 2.0f);
  // 已經轉到 100°（多了 10°）：要往回（ω < 0）
  const chassis::BodyTwist t = mc.update(chassis::Pose2D{0.0f, 0.0f, 100.0f * kDeg}, kDt);
  CHECK_FALSE(mc.done());
  CHECK(t.omega_rad_s == doctest::Approx(-0.04f));
}

TEST_CASE("turn closed loop from 170 deg by +90 deg never turns negative") {
  chassis::MotionController mc(kCfg);
  chassis::Pose2D pose{0.0f, 0.0f, 170.0f * kDeg};
  mc.start_turn(pose, kPi / 2.0f);
  float turned = 0.0f;  // 累計轉過的角度（不正規化）[rad]
  int steps = 0;
  while (!mc.done() && steps < 1000) {  // 最多 10 s
    const chassis::BodyTwist t = mc.update(pose, kDt);
    REQUIRE(is_finite(t));
    CHECK(t.v_m_s == 0.0f);
    CHECK(t.omega_rad_s > -0.05f);  // 不會往反方向大轉
    turned += t.omega_rad_s * kDt;
    pose = integrate(pose, t, kDt);
    ++steps;
  }
  CHECK(mc.done());
  CHECK(steps < 1000);
  CHECK(turned == doctest::Approx(kPi / 2.0f).epsilon(0.02));
  CHECK(std::fabs(chassis::wrap_angle(pose.theta_rad - (-100.0f * kDeg))) < 0.02f);
}

// ===========================================================================
// MotionController：沒有指令、重新開始
// ===========================================================================

TEST_CASE("idle controller outputs zero and is done") {
  chassis::MotionController mc(kCfg);
  CHECK(mc.done());
  chassis::BodyTwist t = mc.update(chassis::Pose2D{0.0f, 0.0f, 0.0f}, kDt);
  CHECK(t.v_m_s == 0.0f);
  CHECK(t.omega_rad_s == 0.0f);
  // 給了指令之後就不再是 idle：done() 變假、開始輸出速度
  mc.start_straight(chassis::Pose2D{0.0f, 0.0f, 0.0f}, 0.5f);
  CHECK_FALSE(mc.done());
  t = mc.update(chassis::Pose2D{0.0f, 0.0f, 0.0f}, kDt);
  CHECK(t.v_m_s > 0.0f);
}

TEST_CASE("new command after done starts again from rest") {
  chassis::MotionController mc(kCfg);
  const chassis::Pose2D origin{0.0f, 0.0f, 0.0f};
  mc.start_turn(origin, kPi / 2.0f);
  for (int k = 0; k < 50; ++k) {
    mc.update(origin, kDt);
  }
  mc.update(chassis::Pose2D{0.0f, 0.0f, kPi / 2.0f}, kDt);
  CHECK(mc.done());
  // 接著直走：從靜止開始加速，第一步 v ≈ 0.005 m/s、ω 只有航向修正
  const chassis::Pose2D here{0.0f, 0.0f, kPi / 2.0f};
  mc.start_straight(here, 0.3f);
  CHECK_FALSE(mc.done());
  const chassis::BodyTwist t = mc.update(here, kDt);
  CHECK(t.v_m_s == doctest::Approx(0.005f));
  CHECK(std::fabs(t.omega_rad_s) < 1e-6f);
  // 再轉一次：角速度也從 0 開始
  mc.start_turn(here, -kPi / 2.0f);
  CHECK(mc.update(here, kDt).omega_rad_s == doctest::Approx(-0.04f));
}
