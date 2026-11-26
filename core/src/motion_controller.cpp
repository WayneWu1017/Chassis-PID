// 階段 5：運動控制器（使用者要寫的檔案）
//
// 到階段 4 為止，你可以命令「車體以 v、ω 移動」，也知道「車子現在在哪」。
// 這個檔案把兩者接起來：給它一個任務——「直走 0.5 公尺」或「原地左轉 90°」——
// 它每個控制週期看一次里程計位姿，決定這一刻該送出什麼車體速度，
// 並在到達目標時停下來、回報完成。
// 它用階段 5 的速率限制器（slew_rate_limiter.hpp）讓速度命令平順地加減速。
//
// 標記 TODO(你) 的地方由你完成；其餘（建構子、start_*、done）已寫好。
// 行為約定寫在 core/include/chassis/motion_controller.hpp，請先讀那份註解。
// 寫完後執行：ctest --preset default -L stage5
// （記得先完成 slew_rate_limiter.cpp，這裡會用到它。）
#include "chassis/motion_controller.hpp"

#include "chassis/units.hpp"

namespace chassis {

// ---------------------------------------------------------------------------
// 建構子：保存設定，沒有指令（done 為真），兩個速率限制器從 0 開始（已寫好）
// ---------------------------------------------------------------------------
MotionController::MotionController(const MotionConfig& cfg)
    : cfg_(cfg),
      mode_(Mode::kIdle),
      start_{0.0f, 0.0f, 0.0f},
      distance_m_(0.0f),
      target_theta_rad_(0.0f),
      done_(true),
      v_limiter_(cfg.a_max_m_s2),
      omega_limiter_(cfg.alpha_max_rad_s2) {}

// ---------------------------------------------------------------------------
// start_straight：記下起點與距離，車子視為從靜止開始（已寫好）
// ---------------------------------------------------------------------------
void MotionController::start_straight(const Pose2D& start, float distance_m) {
  mode_ = Mode::kStraight;
  start_ = start;
  distance_m_ = distance_m;
  done_ = false;
  v_limiter_.reset(0.0f);
  omega_limiter_.reset(0.0f);
}

// ---------------------------------------------------------------------------
// start_turn：記下起點與目標航向（正規化到 (-π, π]），車子視為從靜止開始
// （已寫好）
// ---------------------------------------------------------------------------
void MotionController::start_turn(const Pose2D& start, float angle_rad) {
  mode_ = Mode::kTurn;
  start_ = start;
  target_theta_rad_ = wrap_angle(start.theta_rad + angle_rad);
  done_ = false;
  v_limiter_.reset(0.0f);
  omega_limiter_.reset(0.0f);
}

// ---------------------------------------------------------------------------
// MotionController::update
//
// 角色：每個控制週期（100 Hz，dt_s = 0.01）呼叫一次，依目前指令與里程計
//       位姿，算出這一週期的車體速度命令；到達目標時把 done_ 設為真。
// 輸入：
//   current — 目前位姿估測 [m, m, rad]：x_m、y_m（世界座標）、theta_rad
//   dt_s    — 距離上一次 update（或 start_*）經過的時間 [s]
// 會用到的成員：
//   mode_              — kIdle / kStraight / kTurn
//   start_             — 指令開始時的位姿 [m, m, rad]
//   distance_m_        — 直走要走的距離 [m]（負值 = 倒車）
//   target_theta_rad_  — 轉彎的目標航向 [rad]，已在 (-π, π]
//   done_              — 目前指令是否已完成
//   cfg_               — 速度上限、增益、完成門檻（單位見標頭檔）
//   v_limiter_         — 線速度的速率限制器（已設好 a_max）
//   omega_limiter_     — 角速度的速率限制器（已設好 alpha_max）
// 輸出：
//   車體速度命令 BodyTwist{v_m_s [m/s], omega_rad_s [rad/s]}。
// 規則（標頭檔有完整約定）：
//   - 直走：先算出「沿起始航向還剩多少距離」，再決定線速度；角速度用來
//     維持起始航向。
//     （想一想：車子被推歪、側移了一點，為什麼「沿起始航向的投影」比
//      「到起點的直線距離」更適合拿來判斷走了多遠？倒車時又會怎樣？）
//   - 轉彎：線速度為 0，角速度看還差多少角度。
//   - 角度相減的結果一定要用 wrap_angle（chassis/units.hpp，已 include）
//     正規化到 (-π, π]。
//     （想一想：從 170° 要轉到 -100°，直接相減會得到多少？車子會往哪邊轉？）
//   - 標頭檔說明了哪些量要經過速率限制器、哪些不用；上限是用夾的。
// 邊界情況：
//   - 沒有指令，或指令已完成：回傳 0（v 與 ω 都是 0）。
//   - 這一次剛好達到完成條件：done_ 設為真，這一次就回傳 0。
//   - 走過頭（剩餘距離變負）或轉過頭（剩餘角度變號）：命令要往回修正。
//   - dt_s <= 0 或 NaN：不能產生 NaN/inf。
//   - 前進與倒車、左轉與右轉要對稱。
// ---------------------------------------------------------------------------
BodyTwist MotionController::update(const Pose2D& current, float dt_s) {
  // TODO(你)
  (void)current;  // 寫好之後刪掉這兩行（只是為了讓空殼編譯時不出現「未使用參數」警告）
  (void)dt_s;
  return BodyTwist{0.0f, 0.0f};
}

// ---------------------------------------------------------------------------
// done：目前指令是否已完成（已寫好）
// ---------------------------------------------------------------------------
bool MotionController::done() const { return done_; }

}  // namespace chassis
