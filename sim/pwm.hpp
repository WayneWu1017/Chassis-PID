#pragma once

namespace sim {

// 把 PWM 佔空比換成「平均」馬達電壓，模擬 H 橋 + 有限解析度的 PWM 計時器。
//
// 1. 先把 duty 夾在 [-1, 1]（命令飽和：再大也只能全開）；負號代表 H 橋反向。
// 2. 再量化：計時器只能輸出整數格，max_count = 2^bits − 1（10-bit → 1023），
//    duty_q = round(duty · max_count) / max_count（round 為四捨五入、0.5 遠離 0）。
// 3. 電壓 = duty_q · supply_v。
//
// duty：佔空比 [duty]，正負代表方向
// supply_v：供電電壓 [V]
// resolution_bits：PWM 解析度 [bit]，例如 10
// 回傳：平均電壓 [V]
double pwm_duty_to_voltage(double duty, double supply_v, int resolution_bits);

}  // namespace sim
