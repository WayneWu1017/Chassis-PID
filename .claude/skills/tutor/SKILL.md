---
name: tutor
description: 本專案（差速底盤 PID 學習模擬）的原理家教。使用者輸入 /tutor，或用中文問「為什麼…」「…是什麼意思」「…的原理」「這個參數有什麼影響」「我不懂…」等原理／觀念問題（編碼器、輪速估測、PID、積分飽和、微分、運動學、里程計、加減速限制、馬達模型）時使用。只講原理與建議小實驗，不替使用者寫 TODO(你) 的程式碼。
---

# tutor（Claude Code 轉接檔）

這個 skill 的正本是 `.agents/skills/tutor/SKILL.md`。這樣 Claude Code、Codex、Antigravity 三個工具共用同一份內容。

**開始前先完整讀取 `.agents/skills/tutor/SKILL.md`，然後從頭到尾照它執行。** 它的規則優先於你的任何其他判斷。讀不到那個檔案時，就停下來告訴使用者，不要憑印象執行。

不要修改正本來配合 Claude Code。正本裡寫 `/tutor`、`/hint`、`/review` 的地方，在 Claude Code 中就照字面使用。
