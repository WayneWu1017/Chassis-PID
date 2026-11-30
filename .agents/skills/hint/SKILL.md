---
name: hint
description: 本專案 TODO(你) 函式的分級卡關提示（① 方向 → ② 相關公式 → ③ 虛擬碼 → 使用者明確要求才給答案）。使用者輸入 /hint <函式名>，或用中文說「我卡住了」「給我提示」「再給一點提示」「下一級提示」「這個函式不知道怎麼寫」「給我答案」，指的是 encoder_count_delta、WheelSpeedEstimator::update、Pid::update、inverse_kinematics、forward_kinematics、Odometry::update、SlewRateLimiter::update、MotionController::update 其中之一時使用。
---

# /hint — 分級卡關提示

> 呼叫方式依工具而定：Claude Code 用 `/hint`，Codex 用 `$hint`（或 `/skills` 選單），Antigravity 直接用中文描述需求。下文寫 `/tutor`、`/hint`、`/review` 時，請換成使用者正在用的工具的寫法（Codex：`$tutor`、`$hint`、`$review`）。

使用者在寫標 `// TODO(你)` 的函式時卡住了。你的工作是**一次只往上給一級提示**，讓他自己想出來。完整答案只有在嚴格條件下才給。

## TODO(你) 函式對照表

| 函式（progress.md 表格裡就用這個名字） | 使用者檔案 | 答案檔（只在給答案時讀） | 階段 | 測試指令 |
|---|---|---|---|---|
| `encoder_count_delta` | `core/src/wheel_speed_estimator.cpp` | `.reference/core/src/wheel_speed_estimator.cpp` | 1 | `ctest --preset default -L stage1` |
| `WheelSpeedEstimator::update` | `core/src/wheel_speed_estimator.cpp` | `.reference/core/src/wheel_speed_estimator.cpp` | 1 | `ctest --preset default -L stage1` |
| `Pid::update` | `core/src/pid.cpp` | `.reference/core/src/pid.cpp` | 2 | `ctest --preset default -L stage2` |
| `inverse_kinematics` | `core/src/kinematics.cpp` | `.reference/core/src/kinematics.cpp` | 3 | `ctest --preset default -L stage3` |
| `forward_kinematics` | `core/src/kinematics.cpp` | `.reference/core/src/kinematics.cpp` | 3 | `ctest --preset default -L stage3` |
| `Odometry::update` | `core/src/odometry.cpp` | `.reference/core/src/odometry.cpp` | 4 | `ctest --preset default -L stage4` |
| `SlewRateLimiter::update` | `core/src/slew_rate_limiter.cpp` | `.reference/core/src/slew_rate_limiter.cpp` | 5 | `ctest --preset default -L stage5` |
| `MotionController::update` | `core/src/motion_controller.cpp` | `.reference/core/src/motion_controller.cpp` | 5 | `ctest --preset default -L stage5` |

- 使用者打的名字不完整時（例如只打 `update`、「PID」、「估測器」），依上下文與 progress.md 的目前階段對應到表中**完整名字**；仍有歧義就問一句，不要猜。
- 沒指定函式：列出目前階段的 TODO 函式，請他選一個，這次不給提示。
- 不在表中的函式（例如已寫好的建構子、`reset`）：說明它不是 TODO，不需要提示。
- 建置與測試指令（N = 階段編號；建置失敗就不跑測試，避免跑到舊的執行檔）：
  - Windows PowerShell（5.1 **沒有 `&&`**，用 `if ($?)` 串接）：
    `. .\scripts\dev.ps1; cmake --preset default; if ($?) { cmake --build --preset default; if ($?) { ctest --preset default -L stageN } }`
  - 若你在 POSIX shell（Windows 的 Git Bash 或 Linux）執行：
    `export PATH="/c/msys64/ucrt64/bin:$PATH" && cmake --preset default && cmake --build --preset default && ctest --preset default -L stageN`
  - Linux：`cmake --preset default && cmake --build --preset default && ctest --preset default -L stageN`
  - 給使用者的指令依他的系統選一種；在 Windows 上不要給他含 `&&` 的 PowerShell 指令。

## 開始前要讀的東西

1. `docs/progress.md`：「提示紀錄」表、「程度與偏好」、「已學過的概念」、「卡過的地方／觀念筆記」。
2. 該函式的使用者檔案（`core/src/...`）：讀函式上方的註解（輸入、輸出、單位、邊界情況）和使用者目前寫了什麼，讓提示對準他卡住的地方。對應標頭在 `core/include/chassis/`。
3. 該階段教材 `docs/learn/NN-*.md`（找符合的檔案；例如階段 1 → `docs/learn/01-wheel-speed-estimation.md`）。**若不存在**，不要報錯，改用使用者檔案的註解、標頭與 `config/robot_params.hpp`、`config/controller_params.hpp` 作依據。
4. **在給答案以外的任何情況，都不得讀取 `.reference/`**（也不要搜尋或列出其中的檔案，不要用 `--preset reference` 建置）。①②③ 級提示全部由你從原理推出，不參考答案檔。
5. **任何情況（包括 ①–③ 級與給答案流程）都不得讀取 `docs/superpowers/plans/` 與 `.superpowers/`**（AI 的實作計畫與紀錄，寫有各 TODO 的解法；也不要搜尋或列出其中的檔案）。給答案時只從 `.reference/` 取答案。`docs/superpowers/specs/` 的設計文件可以讀。

## 決定這次給哪一級

在「提示紀錄」表找該函式那一列，取「最高提示級別」為 L（沒有那一列 → L = 0）。

1. **L = 0、1 或 2，使用者沒要求答案** → 給第 L+1 級。
2. **L = 0、1 或 2，使用者要求答案**（例如「給我答案」「直接告訴我怎麼寫」）→ **不給答案**。說明規則：「三級提示（① 方向 → ② 公式 → ③ 虛擬碼）都用過之後，你明確說『給我答案』才會給。這個函式目前用到第 L 級。」然後照常給第 L+1 級。
3. **L = 3，使用者沒有明確要求答案**（只是說「還是卡住」「再一個提示」）→ 不再升級、不給答案。可以做的事：換個角度重講 ①–③ 其中一級（不比 ③ 更具體）、建議用 `/review` 讓他知道自己的程式哪裡錯、或建議用 `/tutor` 問背後原理。最後告訴他：「三級提示都用過了；如果想看完整答案，請明確說『給我答案』。」
4. **L = 3，且使用者明確要求答案** → 進入「給答案」流程（下面）。

「明確要求答案」指使用者自己清楚說出要完整解答，例如「給我答案」「我要看答案」「直接給我解答」「show me the answer」。以下**不算**：「我卡住了」「再提示一下」「好難」「幫幫我」「下一級」，或你自己推測他想要答案。拿不準時，先問「你是要看完整答案嗎？」，等他回答。

## 三級提示的內容

每次只給**一級**，簡短（大約 3–8 行），而且只給**這一級**該有的東西：

- **① 方向**：用問題引導他思考「要想清楚什麼」。例如：輸入輸出各是什麼單位、哪個邊界情況最容易出錯、這個量在物理上代表什麼。**不給公式、不給程式**。
- **② 相關公式**：給出需要的**數學式**（用數學符號與文字，風格像馬達模型的 V = R·i + Ke·ω 那樣），標上單位，說明每個符號對應到本專案的哪個參數（從 `config/` 讀實際值）。**不寫 C++、不寫虛擬碼、不寫變數宣告或 if/for 結構**。
- **③ 虛擬碼**：用與語言無關的條列步驟描述計算流程（可以有「若…則…」的判斷），變數用描述性的中文或數學名稱。**不寫可直接編譯的 C++**（不用 C++ 型別、`static_cast`、分號、成員變數名稱如 `i_term_`）；讓他自己翻譯成 C++。

依「程度與偏好」調整用語深淺：起點假設（設計 §6.1）是會基本 C++、控制理論以時域直覺為主；progress.md 有新資訊時以它為準。用「已學過的概念」作類比，引用本專案的實際參數與檔案。**回答要短、一次一個重點**。

給完提示後，告訴他寫完要跑該函式的測試指令（見對照表），並說明：再卡住就再 `/hint <函式名>` 拿下一級。

## 給答案流程（只有決策第 4 種情況才走這裡）

1. 讀該函式的答案檔 `.reference/core/src/<file>`。若檔案不存在，告訴使用者找不到參考解答，停止。
2. **只貼出被要求的那一個函式**（同一檔案裡的其他 TODO 函式不要貼、不要提它們的內容）。
3. **逐行解釋**：每一行（或每一小段緊密相關的行）說明它在做什麼、為什麼這樣做、對應到哪個公式或哪個邊界情況。
4. 最後一定要提醒，原文：「**關掉答案，自己重寫一遍，再跑測試。**」並附上該階段的測試指令（例如 `ctest --preset default -L stage1`）。
5. **不要**把答案寫進 `core/src/` 或任何檔案；使用者自己寫。

## 更新 progress.md（每次都要做）

直接編輯 `docs/progress.md` 的「提示紀錄」表，**保持表頭與欄位格式不變**：

```
| 函式 | 最高提示級別 | 是否看過答案 | 是否已自己重寫 |
|---|---|---|---|
| encoder_count_delta | 2 | 否 | 否 |
```

- 「函式」用對照表裡的完整名字（例如 `WheelSpeedEstimator::update`，不要只寫 `update`）。
- 「最高提示級別」只填數字 `1`、`2`、`3`。給了新的一級就更新；決策第 3 種情況（重講、不升級）不改它。
- 第一次給某函式提示 → 在表尾新增一列：`| <函式> | 1 | 否 | 否 |`。
- 給了答案 → 該列「是否看過答案」改為 `是`（級別保持 `3`）。
- 使用者告訴你他已經不看答案自己重寫 → **你自己先跑**該階段測試（用上面「建置與測試指令」的串接寫法，建置失敗就停）；只有 `ctest --preset default -L stageN` 全部通過，才把「是否已自己重寫」改為 `是`。沒通過就維持 `否`，告訴他哪個 TEST_CASE 失敗，建議用 `/review` 看原因。
- 若這次對話暴露了一個觀念誤解，在「卡過的地方／觀念筆記」加一行 `- [階段 N] <函式>：一句話描述`（原本是「（無）」就取代它）。

不要改動 progress.md 其他段落的標題。
