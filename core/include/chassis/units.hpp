#pragma once

namespace chassis {

// 2π [rad]：一整圈
constexpr float kTwoPi = 6.283185307179586f;

// 把角度正規化到 (-π, π]。
// rad：輸入角度 [rad]，可為任意有限值
// 回傳：等價角度 [rad]，落在 (-π, π]（-π 會被換成 +π）
float wrap_angle(float rad);

}  // namespace chassis
