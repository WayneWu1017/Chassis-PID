---
name: hint
description: 本專案 TODO(你) 函式的分級卡關提示（① 方向 → ② 相關公式 → ③ 虛擬碼 → 使用者明確要求才給答案）。使用者輸入 /hint <函式名>，或用中文說「我卡住了」「給我提示」「再給一點提示」「下一級提示」「這個函式不知道怎麼寫」「給我答案」，指的是 encoder_count_delta、WheelSpeedEstimator::update、Pid::update、inverse_kinematics、forward_kinematics、Odometry::update、SlewRateLimiter::update、MotionController::update 其中之一時使用。
---

# hint（Claude Code 轉接檔）

這個 skill 的正本是 `.agents/skills/hint/SKILL.md`。這樣 Claude Code、Codex、Antigravity 三個工具共用同一份內容。

**開始前先完整讀取 `.agents/skills/hint/SKILL.md`，然後從頭到尾照它執行。** 它的規則優先於你的任何其他判斷。讀不到那個檔案時，就停下來告訴使用者，不要憑印象執行。

不要修改正本來配合 Claude Code。正本裡寫 `/tutor`、`/hint`、`/review` 的地方，在 Claude Code 中就照字面使用。
