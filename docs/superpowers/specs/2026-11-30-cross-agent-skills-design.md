# 跨工具 Agent Skills（Claude Code／Codex／Antigravity）— 短設計

## 目的

`/tutor`、`/hint`、`/review` 三個學習 skill 目前只有 Claude Code 讀得到。使用者也會用 **Codex** 和 **Antigravity** 學這個專案，希望三個工具共用同一套 skill，並且都遵守同樣的學習規則：分級提示、不偷看解答、不替使用者寫 `TODO(你)`。

## 目標／非目標

- **目標**：Codex、Antigravity 打開專案就找得到三個 skill。Claude Code 照常可用。skill 內容只維護一份。沒呼叫 skill 時，三個工具也知道全專案規則。
- **非目標**：不改 skill 的教學行為與規則本身。不新增 skill。不處理各工具的全域（使用者層級）設定。
- **反目標**：出現兩份會分歧的完整 skill 內容。依賴 symlink，因為 Windows 需要開發人員模式、git 可能存成文字檔，雙系統 NTFS 也有風險。

## 各工具的讀取位置（2026-11 查證）

| | Claude Code | Codex | Antigravity |
|---|---|---|---|
| repo 層級 skill | `.claude/skills/<name>/SKILL.md` | `.agents/skills/<name>/SKILL.md` | `.agents/skills/<name>/SKILL.md` |
| 全專案規則 | `CLAUDE.md`（可用 `@AGENTS.md` 引用） | `AGENTS.md` | `AGENTS.md`／`GEMINI.md` |
| 明確呼叫 | `/hint` | `$hint`、`/skills` | 依 description 自動選；用中文說「給我提示」 |

SKILL.md 格式遵循 Agent Skills 開放標準（agentskills.io）：frontmatter 的 `name` 只能用小寫英數字和連字號，而且要等於資料夾名；`description` 不超過 1024 字元。

## 做法（考慮過的三種）

- **A. 正本在 `.agents/skills/`，`.claude/skills/` 放轉接檔**：使用者選了這個。內容只有一份，沒有 symlink。代價是 Claude Code 多讀一個檔案。
- B. 兩份完整內容加同步腳本：改完容易忘了同步，兩份完整內容也容易搞混該改哪一份。
- C. symlink：理由見上面的反目標。

## 設計

1. **正本**：把 `.claude/skills/{tutor,hint,review}/SKILL.md` 搬到 `.agents/skills/` 同名資料夾，用 `git mv` 保留歷史。
   - 內文改成不分工具的說法：「用 Edit 修改」改成「編輯檔案」，「不要用 Glob／Grep 搜進去」改成「不要搜尋或列出其中的檔案」，「你自己用 Bash 工具（Git Bash）」改成「若你在 POSIX shell（Git Bash／Linux）執行」。
   - 規則和教學流程一字不改。
2. **轉接檔** `.claude/skills/<name>/SKILL.md`：frontmatter 的 `name`、`description` 和正本完全相同。內文只有一句：先完整讀取 `.agents/skills/<name>/SKILL.md`，再完全照它執行，它的規則優先；讀不到就停下來告訴使用者，不可憑印象執行。
3. **`AGENTS.md`**（新增，放 repo 根目錄，不加 frontmatter）：
   - 專案一句話說明、目錄地圖、建置／測試指令（Windows 與 Linux）。
   - 全專案規則：
     - 不讀、不搜尋 `.reference/`、`docs/superpowers/plans/`、`.superpowers/`；唯一例外是 hint skill 的「給答案」流程讀 `.reference/`。
     - 不用 `reference` preset 建置。
     - 不替使用者寫或改 `core/src/` 的 `TODO(你)` 函式。
     - 學習相關的問題，交給 `.agents/skills/` 的三個 skill 處理。
     - `docs/progress.md` 由三個工具共用。
4. **`CLAUDE.md`**（新增）：只有 `@AGENTS.md`，讓 Claude Code 也載入同一份規則。
5. **一致性測試**：在 `tools/` 新增 pytest 測試。
   - 三組正本和轉接檔的 `name`、`description` 必須相同。
   - `name` 等於資料夾名，並符合標準的格式與長度。
   - 轉接檔內文必須指向對應的正本路徑。
   - 不引入新套件，frontmatter 用簡單的字串解析。
6. **文件**：
   - README、`docs/learn/00–02`、`docs/progress.md` 裡寫死 `/hint`、`/tutor`、`/review` 的地方，補上「Codex 用 `$hint`；Antigravity 直接用中文說」。
   - README 新增一小節「用不同 AI 工具學習」。

## 留給實作者決定

- 轉接檔確切怎麼措辭。
- 測試檔的檔名與結構。
- 文件中補充呼叫方式的確切位置。

## 驗證

- `pytest tools`：全部通過，包含新測試。
- 由使用者實測：
  - Claude Code：`/hint encoder_count_delta`。
  - Codex：`$hint encoder_count_delta`。
  - Antigravity：說「encoder_count_delta 給我提示」。

  三者都應該給 ① 級提示，而且會更新同一張 `docs/progress.md` 表格。測完要把表格清空。

## 交付

從 `master` 開分支 `cross-agent-skills`，完成後推上去開 PR。
