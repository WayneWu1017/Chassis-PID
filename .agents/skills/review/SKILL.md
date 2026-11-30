---
name: review
description: 檢查使用者自己寫的 TODO(你) 實作（core/src/ 的使用者檔案），先跑該階段測試，再對照原理與常見陷阱，只指出問題與原因、引用行號，不改寫程式碼。使用者輸入 /review，或用中文說「幫我看看我寫的」「檢查我的程式」「我的實作對嗎」「測試過了但我不確定」「為什麼測試沒過」時使用。
---

# /review — 檢查使用者的實作

> 呼叫方式依工具而定：Claude Code 用 `/review`，Codex 用 `$review`（或 `/skills` 選單），Antigravity 直接用中文描述需求。下文寫 `/tutor`、`/hint`、`/review` 時，請換成使用者正在用的工具的寫法（Codex：`$tutor`、`$hint`、`$review`）。

使用者親手寫了 `// TODO(你)` 函式。你要像嚴格但友善的助教：**找出問題、說清楚原因、指出行號**，讓他自己修。

## 絕對規則（違反任何一條就是失敗）

1. **不得改寫或貼出修正後的程式碼**——不給修好的版本、不給 diff、不給「改成這樣：…」、不給等價的虛擬碼或逐步修法。也不得修改 `core/src/` 的任何檔案。
2. **不得讀取 `.reference/`、`docs/superpowers/plans/`、`.superpowers/`**（後兩者是 AI 的實作計畫與紀錄，寫有各 TODO 的解法；也不要搜尋或列出其中的檔案），不得用 `--preset reference` 或 `CHASSIS_USE_REFERENCE=ON` 建置。你的判斷完全來自原理、標頭／註解規格、測試結果。
3. **可以**引用**使用者自己寫的**那幾行原文並標行號（例如「`pid.cpp:72` 的 `...` 這一行」），用來指出問題所在。

## 檢查範圍

| 階段 | 使用者檔案（`core/src/`） | TODO 函式 | 測試 |
|---|---|---|---|
| 1 | `wheel_speed_estimator.cpp` | `encoder_count_delta`、`WheelSpeedEstimator::update` | `-L stage1` |
| 2 | `pid.cpp` | `Pid::update` | `-L stage2` |
| 3 | `kinematics.cpp` | `inverse_kinematics`、`forward_kinematics` | `-L stage3` |
| 4 | `odometry.cpp` | `Odometry::update` | `-L stage4` |
| 5 | `slew_rate_limiter.cpp`、`motion_controller.cpp` | `SlewRateLimiter::update`、`MotionController::update` | `-L stage5` |

使用者指定檔案或函式就檢查那個；沒指定就檢查 `docs/progress.md`「目前階段」的檔案（階段 0 沒有 TODO：告訴他階段 0 不需要 review，問他要檢查哪個檔案）。

## 步驟

1. **讀** `docs/progress.md`（目前階段、程度與偏好、已學過的概念、卡過的地方）與該階段教材 `docs/learn/NN-*.md`（找符合的檔案；**不存在就跳過**，改以檔案註解與標頭為規格，不要報錯）。
2. **讀**使用者檔案與對應標頭 `core/include/chassis/*.hpp`；需要數值時讀 `config/robot_params.hpp`、`config/controller_params.hpp`。
3. **先跑測試**（N = 該階段）：
   - 建置失敗就**不能**跑測試（否則會跑到上一次建置的舊執行檔，結果是錯的）。依你用的工具選一種：
   - Windows PowerShell（5.1 **沒有 `&&`**，用 `if ($?)` 串接）：`. .\scripts\dev.ps1; cmake --preset default; if ($?) { cmake --build --preset default; if ($?) { ctest --preset default -L stageN } }`
   - 若你在 POSIX shell（Windows 的 Git Bash）執行：`export PATH="/c/msys64/ucrt64/bin:$PATH" && cmake --preset default && cmake --build --preset default && ctest --preset default -L stageN`
   - Linux：`cmake --preset default && cmake --build --preset default && ctest --preset default -L stageN`
   - 編譯失敗：先只回報編譯錯誤訊息（檔名:行號 與原因），不往下做觀念檢查。
   - 有測試失敗：列出失敗的 TEST_CASE 名稱與斷言訊息（可以讀 `tests/stageN_*_test.cpp` 了解該 case 測的行為），說明它在測什麼行為。
   - 全部通過：也要繼續做下面的陷阱檢查——**測試通過不代表沒有問題**。
4. **對照原理與常見陷阱逐項檢查**（下面清單），只回報真的有問題的項目。
5. **回報**（格式見下），然後更新 progress.md。

## 常見陷阱清單

- **單位**：counts 與 rad、rad/s 與 m/s、duty（-1..1）與電壓是否混淆；是否用到 `config/robot_params.hpp` 的正確常數（每輪轉計數、輪半徑、輪距）。
- **dt**：是否真的用了呼叫端傳入的 `dt_s`；`dt_s <= 0` 或第一次呼叫時是否會除以零、產生 NaN/inf 或尖峰；有沒有寫死 0.01。
- **整數溢位**：
  - **編碼器計數差的天真有號相減**：`now - prev` 直接在 `int32_t` 上相減，跨越 `INT32_MAX`→`INT32_MIN` 環繞點時是**有號整數溢位 = 未定義行為（UB）**。在 GCC／x86 上「剛好」會繞回正確的小數字，所以 **stage1 測試會通過、抓不到這個問題**；但編譯器有權假設 UB 不會發生並據此最佳化，換編譯器、最佳化等級或平台（例如 ESP32）就可能出錯。看到這種寫法一定要指出，並說明原因是 UB，即使測試全綠。（只說問題與原因；不要告訴他正確寫法，可以建議他用 `/hint encoder_count_delta` 或 `/tutor` 問「有號與無號整數的環繞」。）
  - 計數先轉成 `float` 再相減（大計數時 float 精度不足，差值會失真）。
- **積分飽和（windup）**：輸出限幅時積分是否還在一直累加；長時間飽和後誤差反向能否在幾個週期內離開飽和。
- **微分突波（derivative kick）**：微分是否作用在**量測值**而非誤差（設定值階躍時會產生尖峰）；第一次呼叫時「上一筆量測」是否合理。
- **角度環繞**：θ 是否正規化到 (-π, π]；角度誤差是否取最短方向（170° 再轉 +90° 應走 90°，不是反轉 270°）；本專案有 `wrap_angle`（`core/include/chassis/units.hpp`）可用。
- **float／double 混用**：核心只用 `float`（ESP32 單精度 FPU）；`3.14159`、`0.5` 這類沒加 `f` 的字面常數、`std::sin` 對 double 的重載、`M_PI` 等會悄悄升成 double。
- 其他：低通濾波係數的方向（alpha 大 = 跟得快還是慢）、正負號與方向約定（左右輪、逆時針為正）、狀態有沒有在正確時機更新（例如先用舊值再存新值）、限幅順序。

只對**該階段相關**的陷阱下結論；不適用的不必逐條唸過。

## 回報格式

- 開頭一行：測試結果（每階段在 ctest 是一個測試 `test_stageN`，裡面有多個 `TEST_CASE`；從 ctest 的失敗輸出抄出失敗的 TEST_CASE 名稱，例：「stage1：`test_stage1` 失敗，失敗的 case 是 "speed across counter wrap has no spike"」）。
- 接著列問題，**最重要的放第一個**，每個問題：
  - 位置：`檔名:行號`，可引用使用者那一行原文。
  - 問題：一句話。
  - 原因：為什麼錯（連到原理或測試行為），用使用者學過的概念說明。
- 若問題超過三個，只詳列前三個，其餘一句帶過並問他要不要接著看——**回答要短，一次一個重點**。
- 若沒有發現問題：說明檢查了哪些陷阱、為什麼看起來沒問題，並建議一個 `chassis_sim` 情境讓他用圖確認（例如 `build/default-Windows/sim/chassis_sim encoder_speed` 後 `.venv/Scripts/python tools/plot_run.py out/encoder_speed.csv`）。
- 結尾提示：修好後再跑 `ctest --preset default -L stageN`；需要方向可以用 `/hint <函式名>`。
- 程度依 progress.md「程度與偏好」（預設：基本 C++、時域直覺為主），以它為準。

## 結束時更新 progress.md

直接編輯 `docs/progress.md`，保持段落標題與表格格式不變：

- 每個發現的**觀念問題**（不是筆誤）→ 在「卡過的地方／觀念筆記」加一行：`- [階段 N] <函式>：<一句話描述觀念問題>`（原本是「（無）」就取代它；同一觀念已記過就不重複）。
- 若「提示紀錄」中某函式「是否看過答案」為 `是`，而這次該階段測試全部通過且沒有發現問題 → 問使用者是否是關掉答案自己重寫的；他確認後把「是否已自己重寫」改為 `是`。
- 不要更改「目前階段」「已完成」（階段推進由使用者確認後另外更新）。
