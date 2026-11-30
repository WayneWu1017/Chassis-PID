---
name: review
description: 檢查使用者自己寫的 TODO(你) 實作（core/src/ 的使用者檔案），先跑該階段測試，再對照原理與常見陷阱，只指出問題與原因、引用行號，不改寫程式碼。使用者輸入 /review，或用中文說「幫我看看我寫的」「檢查我的程式」「我的實作對嗎」「測試過了但我不確定」「為什麼測試沒過」時使用。
---

# review（Claude Code 轉接檔）

這個 skill 的正本是 `.agents/skills/review/SKILL.md`。這樣 Claude Code、Codex、Antigravity 三個工具共用同一份內容。

**開始前先完整讀取 `.agents/skills/review/SKILL.md`，然後從頭到尾照它執行。** 它的規則優先於你的任何其他判斷。讀不到那個檔案時，就停下來告訴使用者，不要憑印象執行。

不要修改正本來配合 Claude Code。正本裡寫 `/tutor`、`/hint`、`/review` 的地方，在 Claude Code 中就照字面使用。
