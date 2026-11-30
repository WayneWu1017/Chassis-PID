# 跨工具 Agent Skills Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 讓 `tutor`／`hint`／`review` 三個 skill 同時被 Claude Code、Codex、Antigravity 讀到，內容只有一份。

**Architecture:** 正本在 `.agents/skills/<name>/SKILL.md`，Codex 和 Antigravity 讀這裡。`.claude/skills/<name>/SKILL.md` 是轉接檔：frontmatter 和正本相同，內文指示 Claude 讀取正本並照做。全專案規則寫在 `AGENTS.md`，`CLAUDE.md` 用 `@AGENTS.md` 引用。一支 pytest 檢查兩邊一致。

**Tech Stack:** Markdown、YAML frontmatter、pytest（`.venv`）、git、gh。

**Spec:** `docs/superpowers/specs/2026-11-30-cross-agent-skills-design.md`

## Global Constraints

- `name` 只能是小寫英數字和 `-`，長度 1–64，不能以 `-` 開頭或結尾，不能有 `--`，而且要等於資料夾名。`description` 長度 1–1024 字元。
- 正本和轉接檔的 `name`、`description` 必須逐字相同。
- 不用 symlink。不引入新的 Python 套件。
- skill 的規則和教學流程一字不改，只改「工具名稱」與「呼叫方式」的措辭。
- `AGENTS.md` 不加 frontmatter（Antigravity 把整份當規則）。
- 檔案用 LF 換行（`.gitattributes` 已設定 `eol=lf`）。

## Review Focus

1. description 裡出現 ASCII 的 `: ` 或 ` #`，會讓 YAML 的 plain scalar 解析失敗，或被截斷。測試要擋。
2. 只改了正本的 description、忘了改轉接檔，會讓 Claude 的觸發條件和其他工具不一致。測試要擋。
3. 轉接檔指到錯的正本路徑，例如 hint 指向 review。測試要擋。
4. `git mv` 之後，舊的 `.claude/skills/*/SKILL.md` 必須重新建立，否則 Claude Code 就失去 skill。測試要求兩邊都存在。
5. 正本裡仍殘留 Claude 專屬工具名稱（`Edit`、`Glob`、`Grep`、`Bash 工具`），其他工具會看不懂。測試要擋：正本不得含有這些字樣。

---

### Task 1: 一致性測試、搬移正本、建立轉接檔

**Files:**
- Create: `tools/test_skills.py`
- Move: `.claude/skills/{tutor,hint,review}/SKILL.md` → `.agents/skills/{tutor,hint,review}/SKILL.md`（用 `git mv`）
- Create: `.claude/skills/{tutor,hint,review}/SKILL.md`（轉接檔）

- [ ] **Step 1: 寫測試** `tools/test_skills.py`

  - `REPO = Path(__file__).resolve().parents[1]`，`SKILLS = ["tutor", "hint", "review"]`。
  - 輔助函式 `read_skill(path) -> (dict, str)`：
    - 確認檔案以 `---\n` 開頭。
    - 切出 frontmatter，逐行讀成 `key: value`，第一個 `": "` 左邊是 key、右邊是 value。
    - 回傳 frontmatter 和內文。
  - 用 `@pytest.mark.parametrize("name", SKILLS)` 寫這些測試：
    - `test_canonical_and_adapter_exist`：兩個路徑都存在。
    - `test_name_matches_folder_and_spec`：兩邊的 `name == 資料夾名`，並符合正規式 `^[a-z0-9]+(-[a-z0-9]+)*$`，長度 ≤ 64。
    - `test_description_valid_and_identical`：兩邊的 description 相同，長度在 1–1024 之間，不含 `": "` 也不含 `" #"`。
    - `test_adapter_points_to_canonical`：轉接檔內文含有 `.agents/skills/<name>/SKILL.md`，而且不含其他兩個 skill 的正本路徑。
    - `test_canonical_is_tool_neutral`：正本內文不含 `Edit`、`Glob`、`Grep`、`Bash 工具`。

- [ ] **Step 2: 執行，確認失敗**
  執行：`.venv/Scripts/python -m pytest tools/test_skills.py -q`
  預期：FAIL，因為 `.agents/skills` 還不存在。

- [ ] **Step 3: 搬移並建立轉接檔**
  - `git mv .claude/skills/<n>/SKILL.md .agents/skills/<n>/SKILL.md`，三個 skill 都要搬。
  - 新的轉接檔用同樣的 frontmatter。內文是一個標題，加上一段話：「這是 Claude Code 的轉接檔。開始前先完整讀取 `.agents/skills/<n>/SKILL.md`，從頭到尾照它執行，它的規則優先於任何其他判斷。讀不到就停下來告訴使用者，不要憑印象執行。不要修改這個轉接檔以外的 skill 內容來配合 Claude。」

- [ ] **Step 4: 執行測試**
  預期：除了 `test_canonical_is_tool_neutral` 之外都通過。那一項要等 Task 2 才會通過。

### Task 2: 正本改成不分工具的措辭

**Files:** Modify `.agents/skills/{tutor,hint,review}/SKILL.md`

- [ ] **Step 1: 替換措辭**（意思不變）

  | 原文 | 改成 |
  |---|---|
  | 「用 Glob 找」「用 Glob `docs/learn/NN-*.md` 找」 | 「找符合 `docs/learn/NN-*.md` 的檔案」 |
  | 「也不要 Glob／Grep 進去」「不要用 Glob／Grep 搜尋到這三個資料夾裡面」 | 「也不要搜尋或列出其中的檔案」 |
  | 「用 Edit 修改」「用 Edit 更新」 | 「直接編輯」 |
  | 「不得用 Edit／Write 修改」 | 「不得修改」 |
  | 「你自己用 Bash 工具（Windows 上是 Git Bash）執行時」「Windows 上用 Bash 工具（Git Bash）」 | 「若你在 POSIX shell（Windows 的 Git Bash 或 Linux）執行」 |

- [ ] **Step 2: 加上呼叫方式說明**
  在每份正本的 H1 標題下加一行引言：
  > 呼叫方式依工具而定：Claude Code 用 `/x`，Codex 用 `$x`，Antigravity 直接用中文描述需求。下文寫 `/tutor`、`/hint`、`/review` 時，請換成使用者正在用的工具的寫法。

- [ ] **Step 3: 執行測試**
  執行：`.venv/Scripts/python -m pytest tools -q`
  預期：全部通過。

- [ ] **Step 4: Commit**
  Task 1 和 Task 2 一起 commit，訊息為 `feat(skills): move skills to .agents/skills with Claude adapters`。

### Task 3: AGENTS.md 與 CLAUDE.md

**Files:** Create `AGENTS.md`、`CLAUDE.md`

- [ ] **Step 1: 寫 `AGENTS.md`**（繁體中文，不加 frontmatter）。分段如下：
  - **專案是什麼**：一段話。
  - **目錄地圖**：`core/`、`sim/`、`config/`、`tests/`、`tools/`、`docs/learn/`、`docs/progress.md`、`.agents/skills/`。
  - **建置與測試**：Windows PowerShell 的寫法（沒有 `&&`），以及 Linux 的寫法。
  - **學習規則（必須遵守）**：spec 設計第 3 點列的五條規則。
  - **skills**：三個 skill 的用途，以及在三種工具裡的呼叫方式。
- [ ] **Step 2: 寫 `CLAUDE.md`**：只有一行 `@AGENTS.md`。
- [ ] **Step 3: Commit**：`docs: add AGENTS.md (shared agent rules) and CLAUDE.md import`

### Task 4: 文件補上三種工具的呼叫方式

**Files:** Modify `README.md`（「學習流程」一節）、`docs/learn/00-setup-and-open-loop.md`、`docs/learn/01-wheel-speed-estimation.md`、`docs/learn/02-wheel-speed-pid.md`、`docs/progress.md`（如果有提到）

- [ ] **Step 1: README**
  - 把「卡住時可以在 Claude Code 中使用」改成「卡住時可以在 Claude Code、Codex 或 Antigravity 中使用」。
  - 清單後補一行：「呼叫方式：Claude Code 用 `/hint`；Codex 用 `$hint` 或 `/skills`；Antigravity 直接說『encoder_count_delta 給我提示』。skill 正本在 `.agents/skills/`。」
- [ ] **Step 2: 教材 00、01、02**
  在第一次介紹這三個 skill 的地方補一行同樣的說明（可以簡短），其他 `/tutor` 的寫法維持原樣。
- [ ] **Step 3: 驗證並 commit**
  - 執行 `.venv/Scripts/python -m pytest tools -q`，預期全部通過。
  - commit 訊息：`docs: note skill invocation for Codex and Antigravity`。

### Task 5: 交付

- [ ] 把 spec 與本計畫一起 commit，訊息為 `docs: cross-agent skills spec and plan`。
- [ ] `git push -u origin cross-agent-skills`。
- [ ] `gh pr create --base master`，PR 內文附上實測清單：
  - Claude Code：`/hint encoder_count_delta`
  - Codex：`$hint encoder_count_delta`
  - Antigravity：用中文要求提示
  - 測完清空 `progress.md` 的提示紀錄
