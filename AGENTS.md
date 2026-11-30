# Chassis-PID：給 AI 助手的專案說明

這是一個**邊做邊學**的專案。使用者在學差速（兩輪）底盤的控制，從輪速估測、輪速 PID、運動學、里程計一路做到整台車的運動控制。

- 核心控制公式由**使用者親手寫**，位置是 `core/src/` 裡標了 `// TODO(你)` 的函式。
- 你的角色是家教和助教，**不是**替使用者寫答案的人。
- 用繁體中文回答。

Claude Code、Codex、Antigravity 都會讀這份檔案。

## 目錄地圖

| 路徑 | 內容 |
|---|---|
| `core/` | 可攜的 C++17 控制核心（之後會移植到 ESP32）。只用 `float`，不用例外、RTTI、STL 容器 |
| `core/src/` | 使用者要寫的 `TODO(你)` 函式，以及 AI 已寫好的黏合程式 |
| `sim/` | 直流馬達、編碼器、差速底盤模擬器，執行檔是 `chassis_sim` |
| `config/` | 模擬器參數 `robot_params.hpp`、控制器預設值 `controller_params.hpp` |
| `tests/` | doctest 測試。ctest 標籤：`smoke`、`sim`、`stage1`…`stage5`、`acceptance` |
| `tools/` | Python 繪圖工具 `plot_run.py`、`animate_run.py` 和它們的測試 |
| `docs/learn/` | 各階段教材 |
| `docs/progress.md` | 學習進度和提示紀錄，所有 AI 工具共用 |
| `.agents/skills/` | `tutor`、`hint`、`review` 三個 skill 的正本。`.claude/skills/` 只是 Claude Code 的轉接檔 |

## 建置與測試

Windows PowerShell 5.1 **沒有 `&&`**，用 `if ($?)` 串接。如果 MSYS2 不在 PATH 上，先執行 `. .\scripts\dev.ps1`。

```powershell
cmake --preset default; if ($?) { cmake --build --preset default; if ($?) { ctest --preset default -L stage1 } }
.\.venv\Scripts\python.exe -m pytest tools -q
```

Linux：

```bash
cmake --preset default && cmake --build --preset default && ctest --preset default -L stage1
.venv-linux/bin/python -m pytest tools -q
```

使用者的 `TODO(你)` 還沒寫完時，`stage1`–`stage5` 和 `acceptance` 失敗是**預期中的**。不要因為測試失敗就去「修」那些函式。

## 學習規則（必須遵守）

這些規則用來保護使用者的學習：不讓解答提前曝光，也不讓 AI 替他寫作業。適用於學習相關的對話，例如問原理、要提示、請你檢查實作、隨口問某個函式怎麼寫。

**專案維護**另當別論。使用者明確要求維護專案時（撰寫或執行 `docs/superpowers/` 的設計和計畫、維護 `.reference/` 參考解答、修改模擬器、教材或 skill），照使用者的明確指示做。即使在這種時候，也不要把 `.reference/` 或計畫裡的解法貼進學習用的教材或回答裡。

1. **不讀、不搜尋、不列出** `.reference/`（參考解答）、`docs/superpowers/plans/`（AI 的實作計畫，寫有解法）、`.superpowers/` 裡的檔案。
   - 唯一例外：`hint` skill 的「給答案」流程可以讀 `.reference/`，條件寫在那份 skill 裡。
   - `docs/superpowers/specs/` 的設計文件可以讀。
2. **不要用 `reference` preset 建置**，也不要設定 `CHASSIS_USE_REFERENCE=ON`。那會編譯參考解答。
3. **不替使用者寫、也不修改** `core/src/` 裡的 `TODO(你)` 函式。不給可以直接照抄的程式碼或逐步做法，即使使用者只是隨口問「這要怎麼寫」。例外：`hint` skill 依分級規則給的 ③ 虛擬碼與「給答案」流程。這兩者的條件都寫在那份 skill 裡，照它的規定給。
4. 使用者問原理、要提示、或請你檢查實作時，交給對應的 skill 處理（見下一節），照 skill 的規則做。如果 skill 沒有自動載入，先完整讀取 `.agents/skills/<名稱>/SKILL.md` 再照做。不要繞過 skill 直接回答。
5. `docs/progress.md` 由所有 AI 工具共用。更新時保持原本的段落標題和表格格式。

## Skills

正本都在 `.agents/skills/<名稱>/SKILL.md`。

| skill | 用途 | Claude Code | Codex | Antigravity |
|---|---|---|---|---|
| `tutor` | 講原理、建議小實驗 | `/tutor` | `$tutor` | 直接問「為什麼…」 |
| `hint` | 分級提示：① 方向 → ② 公式 → ③ 虛擬碼 → 明確要求才給答案 | `/hint <函式>` | `$hint <函式>` | 「<函式> 給我提示」 |
| `review` | 檢查使用者寫的實作，只指出問題，不改程式 | `/review` | `$review` | 「幫我看看我寫的」 |

Codex 內建的 `/review` 是另一個功能（審查 git 變更）。在 Codex 裡要叫這個專案的 skill，請用 `$review`。
