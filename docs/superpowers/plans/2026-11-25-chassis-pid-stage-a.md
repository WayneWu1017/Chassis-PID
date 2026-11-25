# 差速底盤 PID 學習模擬（階段 A）Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 建好可在 Windows 與 Linux 建置的 C++ 底盤控制核心（使用者要寫的函式留空殼）、馬達／車體模擬器、Python 繪圖、三個學習 skill、階段 0–2 教材，以及藏在 `.reference/` 的階段 1–5 參考解答，並用參考解答證明設計文件 §2 的成功標準做得到。

**Architecture:** `core/` 是不依賴平台的 C++17 控制程式庫（`float`、無例外、無 RTTI、迴圈中不配置記憶體）；其中「使用者檔案」在一般建置用 `core/src/` 的空殼，在 `-DCHASSIS_USE_REFERENCE=ON` 建置時改用 `.reference/core/src/` 的解答。`sim/` 以 `double` 模擬直流馬達、PWM、編碼器與差速車，透過「編碼器計數進、佔空比出」的 `ChassisController::step()` 和核心相接，輸出 CSV 給 `tools/` 的 Python 畫圖。

**Tech Stack:** C++17、CMake ≥ 3.24 + Ninja、GCC（Windows：MSYS2 UCRT64；Linux：系統 g++）、doctest 2.4.11（單一標頭，放進 repo）、Python 3 + numpy + matplotlib + pytest（專案內 `.venv`）。

**Spec:** `docs/superpowers/specs/2026-11-25-chassis-pid-learning-sim-design.md`

## Global Constraints

- 核心（`core/`）：C++17；編譯旗標 `-fno-exceptions -fno-rtti`；不 include `<iostream>`、不用 `new`/`malloc`/STL 容器；只用 `float`；不呼叫任何作業系統或平台 API；時間一律由呼叫端以 `dt_s` 傳入。
- 每個公開函式與欄位都要在註解標單位（m、rad、s、rad/s、counts、duty）。
- 識別字用英文；說明性註解與所有 `docs/learn/`、skill 內容用**繁體中文**。
- 使用者要寫的函式本體以 `// TODO(你)` 標示；空殼必須能編譯，回傳 `0`／預設值，讓測試以「斷言失敗」而非「編譯失敗」呈現。
- **執行者絕不在 `core/src/` 的 TODO 空殼裡寫出解答**；解答只放在 `.reference/`（git 忽略）。
- 控制週期 100 Hz（`dt_s = 0.01`）；物理子步 10 kHz（`1e-4 s`）。
- 預設硬體：JGB37-520 12 V、減速比 30、霍爾 11 PPR × 4 倍頻 → 1320 counts/輪轉、輪徑 65 mm（r = 0.0325 m）、輪距 0.20 m、PWM 10-bit。
- 跨 OS：建置目錄依作業系統分開（`build/<preset>-<hostSystemName>`），LF 換行（`.gitattributes` 已存在）。
- 檔名用 ASCII；內容可中文（UTF-8）。

## Review Focus

1. **編碼器計數器溢位**：計數從 `INT32_MAX` 附近跨到負值時，速度估測應連續、不會出現巨大尖峰 → 測試加在 Task 3。
2. **`dt_s <= 0` 或第一次呼叫**：估測器、PID、速度限制器都不能產生 NaN/inf 或微分突波 → 測試加在 Task 3、4、6。
3. **長時間飽和後反向**：PID 輸出卡在上限很久後誤差反向，應在幾個週期內離開飽和（抗積分飽和）→ 測試加在 Task 4。
4. **轉彎跨越 ±π**：從 θ = 170° 再轉 +90°，控制器應走 90°，而不是反向轉 270°；里程計 θ 必須正規化到 (-π, π] → 測試加在 Task 5、6。
5. **零速與反轉**：佔空比 0 時模擬車輪不應因庫倫摩擦的 sign(0) 抖動或爬行；負目標速度（倒車）應與正方向對稱 → 測試加在 Task 2、4。

---

## File Structure

```
CMakeLists.txt                 根：選項 CHASSIS_USE_REFERENCE、子目錄、警告旗標
CMakePresets.json              presets: default、reference（binaryDir 依 OS 分開）
.gitignore                     build/ .venv/ .reference/ out/ __pycache__/
README.md                      安裝（Windows MSYS2 / Linux）、雙系統注意事項、常用指令
scripts/dev.ps1                Windows：本次 PowerShell 工作階段把 MSYS2 UCRT64 加進 PATH
third_party/doctest/doctest.h  doctest 2.4.11
config/robot_params.hpp        所有馬達、車體、控制預設參數（constexpr）
core/CMakeLists.txt            chassis_core 程式庫；使用者檔案來源依選項切換
core/include/chassis/
  units.hpp                    kTwoPi、wrap_angle（AI 寫，非 TODO）
  wheel_speed_estimator.hpp    階段 1
  pid.hpp                      階段 2
  kinematics.hpp               階段 3（DiffDriveGeometry、WheelSpeeds、BodyTwist）
  odometry.hpp                 階段 4（Pose2D、Odometry）
  slew_rate_limiter.hpp        階段 5
  motion_controller.hpp        階段 5
  wheel_speed_loop.hpp         膠水：估測器 + PID（AI 寫）
  chassis_controller.hpp       膠水：整台車（AI 寫）
core/src/
  units.cpp, wheel_speed_loop.cpp, chassis_controller.cpp       AI 寫
  wheel_speed_estimator.cpp, pid.cpp, kinematics.cpp,
  odometry.cpp, slew_rate_limiter.cpp, motion_controller.cpp    使用者檔案（TODO 空殼）
.reference/core/src/           上面 6 個使用者檔案的解答（git 忽略）
.reference/README.md           說明這是解答、給 /hint 用
sim/CMakeLists.txt             chassis_sim_lib + chassis_sim 執行檔
sim/dc_motor.hpp/.cpp          直流馬達（電氣 + 機械 + 減速 + 摩擦）
sim/pwm.hpp/.cpp               佔空比量化（10-bit）→ 電壓
sim/encoder.hpp/.cpp           角度 → 整數計數
sim/diff_drive_plant.hpp/.cpp  兩顆馬達 + 車體運動學 + 真實位姿
sim/log.hpp/.cpp               LogRow 與 CSV 寫出
sim/metrics.hpp/.cpp           階躍響應指標
sim/scenarios.hpp/.cpp         各情境函式
sim/main.cpp                   CLI：chassis_sim <scenario> [--out f.csv] [--kp --ki --kd --alpha --d-alpha]
tests/CMakeLists.txt           各測試執行檔與 ctest 標籤
tests/test_main.cpp            doctest main
tests/smoke_test.cpp           [smoke]
tests/sim_test.cpp             [sim]
tests/stage1_estimator_test.cpp [stage1]
tests/stage2_pid_test.cpp       [stage2]
tests/stage3_kinematics_test.cpp [stage3]
tests/stage4_odometry_test.cpp  [stage4]
tests/stage5_motion_test.cpp    [stage5]
tests/acceptance_test.cpp       [acceptance]：設計 §2 成功標準
tools/requirements.txt         numpy matplotlib pytest
tools/plot_run.py              CSV → 輪速／佔空比／誤差圖（PNG）
tools/animate_run.py           CSV → 2D 軌跡（真實 vs 里程計）動畫或 PNG
tools/test_tools.py            pytest 冒煙測試
.claude/skills/tutor/SKILL.md
.claude/skills/hint/SKILL.md
.claude/skills/review/SKILL.md
docs/progress.md               學習進度
docs/learn/00-setup-and-open-loop.md
docs/learn/01-wheel-speed-estimation.md
docs/learn/02-wheel-speed-pid.md
docs/learn/references.md       參考資料清單
```

---

### Task 1: 工具鏈、建置骨架與冒煙測試

**Files:**
- Create: `CMakeLists.txt`, `CMakePresets.json`, `.gitignore`, `README.md`, `scripts/dev.ps1`, `third_party/doctest/doctest.h`, `core/CMakeLists.txt`, `core/include/chassis/units.hpp`, `core/src/units.cpp`, `sim/CMakeLists.txt`（先空殼）, `tests/CMakeLists.txt`, `tests/test_main.cpp`, `tests/smoke_test.cpp`

**Interfaces:**
- Produces: CMake 目標 `chassis_core`（STATIC）、`chassis_sim_lib`（STATIC）、函式 `add_chassis_test(name label sources...)`（在 `tests/CMakeLists.txt`，建立以 `test_main.cpp` 為 main、連結 `chassis_core chassis_sim_lib` 的執行檔並以 `LABELS` 註冊 ctest）；`chassis::kTwoPi`（`constexpr float`）、`float chassis::wrap_angle(float rad)` → 回傳 (-π, π]。
- Produces: CMake 變數 `CHASSIS_STUDENT_FILES` = `wheel_speed_estimator.cpp pid.cpp kinematics.cpp odometry.cpp slew_rate_limiter.cpp motion_controller.cpp`；來源目錄 = `CHASSIS_USE_REFERENCE ? ${CMAKE_SOURCE_DIR}/.reference/core/src : ${CMAKE_SOURCE_DIR}/core/src`；選項 ON 但該目錄不存在時 `message(FATAL_ERROR ...)`。在 Task 3 之前清單內檔案尚不存在，Task 1 先只放 `units.cpp`，清單從 Task 3 起逐一加入。

- [ ] **Step 1: 安裝 Windows 工具鏈（先徵求使用者同意再執行安裝）**

```powershell
winget install --id MSYS2.MSYS2 -e
C:\msys64\usr\bin\bash.exe -lc "pacman -Syu --noconfirm; pacman -S --noconfirm mingw-w64-ucrt-x86_64-gcc mingw-w64-ucrt-x86_64-cmake mingw-w64-ucrt-x86_64-ninja"
```
不修改系統／使用者 PATH；`scripts/dev.ps1` 只在目前工作階段 `$env:Path = "C:\msys64\ucrt64\bin;" + $env:Path`。
驗證：`. .\scripts\dev.ps1; g++ --version; cmake --version; ninja --version` 三者皆有輸出，cmake ≥ 3.24。

- [ ] **Step 2: 下載 doctest 2.4.11 到 `third_party/doctest/doctest.h`**

來源：`https://raw.githubusercontent.com/doctest/doctest/v2.4.11/doctest/doctest.h`。

- [ ] **Step 3: 寫冒煙測試 `tests/smoke_test.cpp`**

```cpp
TEST_CASE("wrap_angle keeps angles in (-pi, pi]") {
  CHECK(chassis::wrap_angle(0.0f) == doctest::Approx(0.0f));
  CHECK(chassis::wrap_angle(3.5f * 3.14159265f) == doctest::Approx(-0.5f * 3.14159265f).epsilon(1e-4));
  CHECK(chassis::wrap_angle(-3.14159265f) == doctest::Approx(3.14159265f).epsilon(1e-5));
  CHECK(chassis::wrap_angle(3.14159265f) == doctest::Approx(3.14159265f).epsilon(1e-5));
}
```

- [ ] **Step 4: 寫 CMake 與 presets**

- 根 `CMakeLists.txt`：`cmake_minimum_required(VERSION 3.24)`、`project(ChassisPID CXX)`、`CMAKE_CXX_STANDARD 17`、`option(CHASSIS_USE_REFERENCE "Build core from .reference/" OFF)`、`enable_testing()`、全域 `-Wall -Wextra -Wpedantic`。
- `core/CMakeLists.txt`：`chassis_core` 加 `-fno-exceptions -fno-rtti`；include 目錄 `core/include` 與 `config`（PUBLIC）。
- `CMakePresets.json`：configure presets `default`（Ninja、Debug、`binaryDir: ${sourceDir}/build/${presetName}-${hostSystemName}`）與 `reference`（繼承 default，`CHASSIS_USE_REFERENCE=ON`）；對應的 build 與 test presets（test preset `output.outputOnFailure: true`）。
- `.gitignore`：`build/`、`.venv/`、`.reference/`、`out/`、`__pycache__/`。

- [ ] **Step 5: 跑冒煙測試確認失敗（尚未實作 `wrap_angle`）**

Run: `cmake --preset default; cmake --build --preset default`
Expected: 連結錯誤 `undefined reference to chassis::wrap_angle`。

- [ ] **Step 6: 在 `core/src/units.cpp` 實作 `wrap_angle`**（用 `fmodf`，結果落在 (-π, π]）

- [ ] **Step 7: 驗證**

Run: `cmake --build --preset default; ctest --preset default -L smoke`
Expected: `100% tests passed`。

- [ ] **Step 8: README**

內容：專案目的一段；Windows 安裝（Step 1 指令）、每次開新 PowerShell 先 `. .\scripts\dev.ps1`；Linux 安裝（`sudo apt install g++ cmake ninja-build python3-venv`）；雙系統注意事項：關閉 Windows「快速啟動」與休眠，否則 Linux 只能唯讀掛載 D 槽；Linux 端執行 `git config core.fileMode false`；常用指令（`cmake --preset default`、`cmake --build --preset default`、`ctest --preset default -L stage1`、`chassis_sim` 用法與 `tools/` 繪圖）；學習流程一段，指向 `docs/progress.md` 與 `/tutor` `/hint` `/review`。

- [ ] **Step 9: Commit**

```bash
git add -A
git commit -m "build: CMake skeleton, presets, doctest, smoke test"
```

---

### Task 2: 模擬器——馬達、PWM、編碼器、差速車

**Files:**
- Create: `config/robot_params.hpp`, `sim/dc_motor.hpp/.cpp`, `sim/pwm.hpp/.cpp`, `sim/encoder.hpp/.cpp`, `sim/diff_drive_plant.hpp/.cpp`, `tests/sim_test.cpp`
- Modify: `sim/CMakeLists.txt`, `tests/CMakeLists.txt`

**Interfaces:**
- Produces（`namespace sim`，全部 `double`）：
  - `struct MotorParams { double supply_v, resistance_ohm, inductance_h, kt_nm_per_a, ke_v_s_per_rad, rotor_inertia_kgm2, viscous_nm_s_per_rad, coulomb_nm, gear_ratio; };`（全部在馬達軸側）
  - `class DcMotor { explicit DcMotor(const MotorParams&, double extra_wheel_inertia_kgm2); void step(double voltage_v, double load_torque_wheel_nm, double dt_s); double wheel_speed_rad_s() const; double wheel_angle_rad() const; double current_a() const; };`
  - `double pwm_duty_to_voltage(double duty, double supply_v, int resolution_bits);` duty 先夾在 [-1, 1]，再量化為 `round(duty * (2^bits - 1)) / (2^bits - 1)`。
  - `int32_t encoder_counts(double wheel_angle_rad, int32_t counts_per_wheel_rev);` = `floor(angle / 2π * cpr)`，轉成 int32（以 uint32 運算環繞，模擬硬體計數器）。
  - `struct PlantParams { MotorParams left, right; double wheel_radius_left_m, wheel_radius_right_m, track_width_m, vehicle_mass_kg; int32_t counts_per_wheel_rev; int pwm_bits; };`
  - `struct TruePose { double x_m, y_m, theta_rad; };`
  - `class DiffDrivePlant { explicit DiffDrivePlant(const PlantParams&); void step(double duty_left, double duty_right, double dt_s); void set_load_torque_nm(double left_wheel, double right_wheel); int32_t left_count() const; int32_t right_count() const; double left_speed_rad_s() const; double right_speed_rad_s() const; const TruePose& pose() const; };`
- Produces（`config/robot_params.hpp`，`namespace config`）：`inline` 函式 `sim::PlantParams default_plant()`（左右相同）以及 Task 7 會加入的控制預設值。預設數值：`supply_v=12`、`R=4.0`、`L=1.5e-3`、`kt=ke=0.011`、`rotor_inertia=3e-6`、`viscous=1e-6`、`coulomb=1.2e-3`、`gear_ratio=30`、輪半徑 `0.0325`、輪距 `0.20`、車重 `3.0 kg`、`cpr=1320`、`pwm_bits=10`。

模型（設計 §7.3 留給實作者的部分，此處定案）：
- 電氣：`L di/dt = V − R i − ke ω_m`。
- 機械（馬達軸）：`J_tot dω_m/dt = kt i − b ω_m − Tc·sign(ω_m) − T_load/N`（`T_load` 為輪側負載擾動扭矩，預設 0），其中 `J_tot = rotor_inertia + (extra_wheel_inertia / N²)`，`extra_wheel_inertia = vehicle_mass · r² / 2`（每輪分擔半台車的平移慣量；車體轉動耦合忽略——AI 的判斷，寫進註解）。
- 靜摩擦：若 `|ω_m| < 1e-3` 且 `|kt i − b ω_m| ≤ Tc`，則 `ω_m = 0`、加速度為 0（不爬行、不抖動）。
- 積分：`DiffDrivePlant::step` 內以 `1e-4 s` 子步做半隱式 Euler（先更新 i 與 ω，再用新 ω 更新角度）。
- 車體：`v = (r_R ω_R + r_L ω_L)/2`，`ω = (r_R ω_R − r_L ω_L)/track`，以子步積分真實位姿。

- [ ] **Step 1: 寫 `tests/sim_test.cpp`（標籤 `sim`）**

```cpp
TEST_CASE("full duty no-load wheel speed is about 34 rad/s") {
  // DcMotor(default, extra inertia 0), 12 V for 2 s at 1e-4 steps
  CHECK(motor.wheel_speed_rad_s() == doctest::Approx(34.0).epsilon(0.06));
}
TEST_CASE("mechanical time constant with vehicle load is 0.1-0.25 s") {
  // plant default, duty 1 both wheels; time to reach 63% of speed at t=2s
  CHECK(t63 > 0.10); CHECK(t63 < 0.25);
}
TEST_CASE("one wheel revolution = 1320 counts") {
  CHECK(sim::encoder_counts(2 * M_PI, 1320) == 1320);
  CHECK(sim::encoder_counts(-2 * M_PI / 1320 * 0.5, 1320) == -1);
}
TEST_CASE("encoder counter wraps like hardware") {
  // angle large enough that floor(...) exceeds INT32_MAX → wraps negative, no UB
}
TEST_CASE("pwm quantizes to 10 bit and clamps") {
  CHECK(sim::pwm_duty_to_voltage(1.5, 12, 10) == doctest::Approx(12.0));
  CHECK(sim::pwm_duty_to_voltage(0.0005, 12, 10) == doctest::Approx(0.0));
  CHECK(sim::pwm_duty_to_voltage(-0.5, 12, 10) == doctest::Approx(-12.0 * 512 / 1023.0));
}
TEST_CASE("zero duty from rest: wheels stay exactly still") {
  // plant default, duty 0 for 1 s → counts stay 0, speed == 0.0 exactly
}
TEST_CASE("tiny duty below stiction does not move the wheel") {
  // duty 0.005 for 1 s → left_count() == 0
}
TEST_CASE("load torque slows the wheel") {
  // duty 0.5, after 1 s apply set_load_torque_nm(0.2, 0) → left speed drops > 10%, right unchanged
}
TEST_CASE("reverse duty is symmetric") {
  // duty +0.5 vs -0.5 for 1 s → speeds equal magnitude, opposite sign (1e-9)
}
TEST_CASE("equal duty drives straight; opposite duty spins in place") {
  // duty 0.5/0.5 1 s → |y| < 1e-9, theta == 0; duty -0.5/0.5 → |x|,|y| < 1e-6, theta > 0
}
```

- [ ] **Step 2: 執行確認失敗**

Run: `cmake --build --preset default`（`test_sim` 尚未能編譯，或斷言失敗）
Expected: 編譯錯誤或 FAIL。

- [ ] **Step 3: 實作 `config/robot_params.hpp` 與 `sim/` 的四個模組**（介面如上）

- [ ] **Step 4: 驗證**

Run: `cmake --build --preset default; ctest --preset default -L sim`
Expected: 全部通過。若時間常數或無載轉速不在範圍內，只調 `viscous`／`coulomb`／`rotor_inertia`，並在 `robot_params.hpp` 註解寫下理由。

- [ ] **Step 5: Commit**

```bash
git add config sim tests
git commit -m "sim: DC motor, PWM, encoder, diff-drive plant"
```

---

### Task 3: 階段 1——輪速估測（空殼 + 解答 + 測試）

**Files:**
- Create: `core/include/chassis/wheel_speed_estimator.hpp`, `core/src/wheel_speed_estimator.cpp`（TODO 空殼）, `.reference/core/src/wheel_speed_estimator.cpp`, `.reference/README.md`, `tests/stage1_estimator_test.cpp`
- Modify: `core/CMakeLists.txt`（加入使用者檔案）, `tests/CMakeLists.txt`

**Interfaces:**
- Produces（`namespace chassis`）：
  - `int32_t encoder_count_delta(int32_t now, int32_t prev);` 回傳最短的有號差值（以 uint32 相減後轉 int32）。
  - `struct WheelSpeedEstimatorConfig { int32_t counts_per_wheel_rev; float lpf_alpha; };` alpha ∈ (0, 1]，1 = 不濾波；一階低通 `y += alpha (x − y)`。
  - `class WheelSpeedEstimator { explicit WheelSpeedEstimator(const WheelSpeedEstimatorConfig&); void reset(int32_t count); float update(int32_t count, float dt_s); float speed_rad_s() const; private: WheelSpeedEstimatorConfig cfg_; int32_t last_count_; float speed_rad_s_; };`
  - 規則：`update` 在 `dt_s <= 0` 時不改狀態、回傳目前值；`reset` 把速度歸零。

空殼規則（適用 Task 3–6 所有使用者檔案）：檔頭註解寫「這個函式在系統中的角色、輸入輸出單位、邊界情況（例如 dt ≤ 0、計數溢位）」，**不寫公式**；函式本體 `// TODO(你)` 後回傳 `0`／不動作。建構子、`reset`、getter 等純樣板由 AI 寫好，不算 TODO。

- [ ] **Step 1: 寫 `tests/stage1_estimator_test.cpp`（標籤 `stage1`）**

```cpp
TEST_CASE("count delta handles normal and wrapped counters") {
  CHECK(chassis::encoder_count_delta(110, 100) == 10);
  CHECK(chassis::encoder_count_delta(90, 100) == -10);
  CHECK(chassis::encoder_count_delta(INT32_MIN + 4, INT32_MAX - 5) == 10);
  CHECK(chassis::encoder_count_delta(INT32_MAX - 5, INT32_MIN + 4) == -10);
}
TEST_CASE("one wheel revolution in one second is 2*pi rad/s (no filter)") {
  // cfg {1320, 1.0f}; reset(0); update(1320, 1.0f) → Approx(6.2831853f)
}
TEST_CASE("negative direction is symmetric") {
  // update(-1320, 1.0f) → Approx(-6.2831853f)
}
TEST_CASE("speed across counter wrap has no spike") {
  // reset(INT32_MAX - 5); update(INT32_MIN + 4, 0.01f) → Approx(10 * 2pi/1320 / 0.01)
}
TEST_CASE("dt <= 0 leaves state unchanged and finite") {
  // after a valid update, update(x, 0.0f) and update(x, -0.01f) return previous value; std::isfinite
}
TEST_CASE("low-pass filter alpha=0.5 converges geometrically") {
  // constant 13.2 counts/step at dt 0.01 (alternate 13/14 to average), raw = ~6.28 rad/s;
  // first update with alpha 0.5 from 0 → half of raw; after 20 updates within 1% of raw average
}
```

- [ ] **Step 2: 建立空殼與標頭，跑 `ctest --preset default -L stage1`**

Expected: 編譯成功、斷言 FAIL（空殼回傳 0）。

- [ ] **Step 3: 寫 `.reference/core/src/wheel_speed_estimator.cpp`**

- [ ] **Step 4: 用參考解答驗證**

Run: `cmake --preset reference; cmake --build --preset reference; ctest --preset reference -L stage1`
Expected: 全部通過。

- [ ] **Step 5: 寫 `.reference/README.md`**（一段話：這裡是解答；只有 `/hint` 在使用者明確說「給我答案」時才讀；其他 skill 與執行者不得把內容貼進 `core/src/`）

- [ ] **Step 6: Commit（`.reference/` 被忽略，不會進 git）**

```bash
git add core tests
git commit -m "stage1: wheel speed estimator skeleton and tests"
```

---

### Task 4: 階段 2——輪速 PID（空殼 + 解答 + 測試）

**Files:**
- Create: `core/include/chassis/pid.hpp`, `core/src/pid.cpp`（TODO 空殼）, `.reference/core/src/pid.cpp`, `tests/stage2_pid_test.cpp`
- Modify: `core/CMakeLists.txt`, `tests/CMakeLists.txt`

**Interfaces:**
- Produces（`namespace chassis`）：
  - `struct PidConfig { float kp, ki, kd; float out_min, out_max; float d_lpf_alpha; };`
  - `class Pid { explicit Pid(const PidConfig&); void reset(); float update(float setpoint, float measurement, float dt_s); float i_term() const; private: PidConfig cfg_; float i_term_; float prev_measurement_; float d_filtered_; bool has_prev_; };`
  - 行為：`e = setpoint − measurement`；P = `kp·e`；`i_term_` 累積 `ki·e·dt`（儲存的是已乘 ki 的積分項）；D = `−kd · d(measurement)/dt`，經 `d_lpf_alpha` 一階低通，第一次呼叫（`!has_prev_`）D = 0；輸出夾在 `[out_min, out_max]`；**抗積分飽和**：若未限幅輸出已超出上限且 e > 0（或低於下限且 e < 0）則本次不累積積分，另外 `i_term_` 本身也夾在 `[out_min, out_max]`；`dt_s <= 0`：不改任何狀態，回傳 `clamp(kp·e + i_term_)`。

- [ ] **Step 1: 寫 `tests/stage2_pid_test.cpp`（標籤 `stage2`）**

```cpp
// helper: PidConfig cfg(kp, ki, kd, -100, 100, 1.0f)
TEST_CASE("P only")            { /* kp 2: update(1, 0.25, 0.01) → 1.5 */ }
TEST_CASE("I only accumulates") { /* ki 1, e 1, dt 0.01 ×10 → i_term() ≈ 0.1, output ≈ 0.1 */ }
TEST_CASE("D acts on measurement: setpoint step gives no kick") {
  /* kp 0, kd 1: update(0,0,.01); update(10,0,.01) → 0.0 */ }
TEST_CASE("D opposes rising measurement") {
  /* kd 1: update(0,0,.01); update(0,0.1,.01) → ≈ -10 */ }
TEST_CASE("output is clamped") { /* kp 100, limits ±1: update(1,0,.01) → 1.0 */ }
TEST_CASE("anti-windup: leaves saturation quickly after error reverses") {
  /* kp 0, ki 10, limits ±1: 100 steps e=+1 dt .01 → i_term() <= 1.0001;
     then e=-1: output < 0 within 15 steps */ }
TEST_CASE("negative setpoint is symmetric") {
  /* kp 0.05 ki 0.5: run 10 steps with (+15, 0) and (-15, 0) → outputs equal magnitude, opposite sign */ }
TEST_CASE("dt <= 0 does not change state and is finite") { /* i_term unchanged; isfinite */ }
TEST_CASE("reset clears integral and derivative history") {
  /* after windup, reset(); kd 1: update(0, 5, .01) → 0 (no D kick), i_term()==0 */ }
```

- [ ] **Step 2: 空殼 + 標頭；`ctest --preset default -L stage2`** → Expected: 斷言 FAIL。

- [ ] **Step 3: 寫 `.reference/core/src/pid.cpp`**

- [ ] **Step 4: `ctest --preset reference -L stage2`** → Expected: 全部通過。

- [ ] **Step 5: Commit**

```bash
git add core tests
git commit -m "stage2: PID skeleton and tests"
```

---

### Task 5: 階段 3–4——差速運動學與里程計（空殼 + 解答 + 測試）

**Files:**
- Create: `core/include/chassis/kinematics.hpp`, `core/include/chassis/odometry.hpp`, `core/src/kinematics.cpp`, `core/src/odometry.cpp`（TODO 空殼）, `.reference/core/src/kinematics.cpp`, `.reference/core/src/odometry.cpp`, `tests/stage3_kinematics_test.cpp`, `tests/stage4_odometry_test.cpp`
- Modify: `core/CMakeLists.txt`, `tests/CMakeLists.txt`

**Interfaces:**
- Produces（`namespace chassis`）：
  - `struct DiffDriveGeometry { float wheel_radius_m; float track_width_m; };`
  - `struct WheelSpeeds { float left_rad_s; float right_rad_s; };`
  - `struct BodyTwist { float v_m_s; float omega_rad_s; };`
  - `WheelSpeeds inverse_kinematics(const DiffDriveGeometry&, const BodyTwist&);`
  - `BodyTwist forward_kinematics(const DiffDriveGeometry&, const WheelSpeeds&);`
  - `struct Pose2D { float x_m; float y_m; float theta_rad; };`
  - `class Odometry { explicit Odometry(const DiffDriveGeometry&); void reset(const Pose2D&); void update(float left_delta_rad, float right_delta_rad); const Pose2D& pose() const; };` 以中點法（用 θ + Δθ/2 的方向前進）積分，θ 用 `wrap_angle` 正規化。

- [ ] **Step 1: 寫測試**

```cpp
// stage3, geom {0.0325f, 0.20f}
TEST_CASE("straight: v=0.325 → both wheels 10 rad/s") {}
TEST_CASE("spin: omega=1 → left -3.0769, right +3.0769") {}
TEST_CASE("forward(inverse(t)) == t") { /* t = {0.2, 0.7} within 1e-5 */ }
// stage4
TEST_CASE("straight 10 rad each wheel → x = 0.325, y = 0, theta = 0") {}
TEST_CASE("spin quarter turn in 100 small steps → theta = pi/2, |x|,|y| < 1e-4") {
  /* total right = +a, left = -a, a = (pi/2)*(0.10)/0.0325 */ }
TEST_CASE("quarter arc of radius 0.5 m ends near (0.5, 0.5)") { /* 200 steps, tol 2e-3 */ }
TEST_CASE("theta wraps: three quarter turns → -pi/2") {}
TEST_CASE("unequal wheel radius in plant is invisible to odometry") {
  /* 註解說明：此測試描述的是限制，而非錯誤——equal deltas always give theta 0 */ }
```

- [ ] **Step 2: 空殼；`ctest --preset default -L "stage3|stage4"`** → FAIL。
- [ ] **Step 3: 寫兩個參考解答。**
- [ ] **Step 4: `ctest --preset reference -L "stage3|stage4"`** → PASS。
- [ ] **Step 5: Commit** `git commit -m "stage3-4: kinematics and odometry skeletons and tests"`

---

### Task 6: 階段 5——速度限制與運動指令（空殼 + 解答 + 測試）

**Files:**
- Create: `core/include/chassis/slew_rate_limiter.hpp`, `core/include/chassis/motion_controller.hpp`, `core/src/slew_rate_limiter.cpp`, `core/src/motion_controller.cpp`（TODO 空殼）, 兩個 `.reference/core/src/` 解答, `tests/stage5_motion_test.cpp`
- Modify: `core/CMakeLists.txt`, `tests/CMakeLists.txt`

**Interfaces:**
- Consumes: `Pose2D`、`BodyTwist`、`wrap_angle`。
- Produces：
  - `class SlewRateLimiter { explicit SlewRateLimiter(float max_rate_per_s); void reset(float value); float update(float target, float dt_s); float value() const; };` `dt_s <= 0` 不動作。
  - `struct MotionConfig { float v_max_m_s, a_max_m_s2, omega_max_rad_s, alpha_max_rad_s2, kp_dist, kp_heading, kp_theta, dist_tol_m, angle_tol_rad; };`
  - `class MotionController { explicit MotionController(const MotionConfig&); void start_straight(const Pose2D& start, float distance_m); void start_turn(const Pose2D& start, float angle_rad); BodyTwist update(const Pose2D& current, float dt_s); bool done() const; };`
  - 行為：直走——沿起始航向投影的剩餘距離 `d`，`v_cmd = clamp(kp_dist·d, ±v_max)` 經加速度限制；`ω_cmd = kp_heading · wrap_angle(θ_start − θ)`（夾 ±omega_max）。轉彎——`err = wrap_angle(θ_target − θ)`，`ω_cmd = clamp(kp_theta·err, ±omega_max)` 經角加速度限制，`v = 0`。`|d| < dist_tol_m`（或 `|err| < angle_tol_rad`）時 `done()` 為真，之後輸出 0。未呼叫 start 前 `done()` 為真、輸出 0。

- [ ] **Step 1: 寫 `tests/stage5_motion_test.cpp`**

```cpp
TEST_CASE("slew limiter ramps at max rate") { /* rate 1: target 1, 10×dt .01 → 0.1 */ }
TEST_CASE("slew limiter dt<=0 holds value") {}
TEST_CASE("straight from origin commands forward v, zero omega") {
  /* start {0,0,0}, 1.0 m; first update → v > 0, |omega| < 1e-6 */ }
TEST_CASE("straight corrects heading drift") { /* current theta = +0.05 → omega < 0 */ }
TEST_CASE("straight done within tolerance outputs zero") {}
TEST_CASE("turn +90 deg from 170 deg goes positive (wraps through pi)") {
  /* start theta = 170° in rad; start_turn(+pi/2); update at theta=170° → omega > 0;
     at theta = -110° (=250°) → done() */ }
TEST_CASE("idle controller outputs zero and is done") {}
```
（以 `MotionConfig{0.3, 0.5, 2.0, 4.0, 2.0, 3.0, 4.0, 0.005, 0.01}` 為測試預設。）

- [ ] **Step 2: 空殼；`ctest --preset default -L stage5`** → FAIL。
- [ ] **Step 3: 寫兩個參考解答。**
- [ ] **Step 4: `ctest --preset reference -L stage5`** → PASS。
- [ ] **Step 5: Commit** `git commit -m "stage5: slew limiter and motion controller skeletons and tests"`

---

### Task 7: 膠水、情境、CSV 與 CLI

**Files:**
- Create: `core/include/chassis/wheel_speed_loop.hpp`, `core/src/wheel_speed_loop.cpp`, `core/include/chassis/chassis_controller.hpp`, `core/src/chassis_controller.cpp`, `sim/log.hpp/.cpp`, `sim/scenarios.hpp/.cpp`, `sim/main.cpp`
- Modify: `config/robot_params.hpp`（加控制預設值）, `sim/CMakeLists.txt`, `core/CMakeLists.txt`, `tests/sim_test.cpp`

**Interfaces:**
- Consumes: Task 2–6 全部介面。
- Produces（`namespace chassis`，AI 寫，非 TODO）：
  - `struct WheelLoopConfig { WheelSpeedEstimatorConfig est; PidConfig pid; };`
  - `class WheelSpeedLoop { explicit WheelSpeedLoop(const WheelLoopConfig&); void reset(int32_t count); float update(float target_rad_s, int32_t count, float dt_s); float measured_rad_s() const; };` 回傳 duty。
  - `struct ChassisConfig { DiffDriveGeometry geom; WheelLoopConfig left, right; MotionConfig motion; };`
  - `struct DutyCommand { float left; float right; };`
  - `class ChassisController { explicit ChassisController(const ChassisConfig&); void reset(int32_t left_count, int32_t right_count, const Pose2D&); void set_twist(const BodyTwist&); void set_wheel_targets(const WheelSpeeds&); void drive_straight(float distance_m); void turn(float angle_rad); DutyCommand step(int32_t left_count, int32_t right_count, float dt_s); const Pose2D& odom_pose() const; WheelSpeeds target_wheel_speeds() const; WheelSpeeds measured_wheel_speeds() const; bool motion_done() const; };` 三種模式（直接輪速、twist、運動指令），最後一次設定者生效；`step` 內用 `encoder_count_delta × 2π/cpr` 更新里程計。
- Produces（`config/robot_params.hpp`）：`chassis::ChassisConfig default_chassis_config()`，含 `lpf_alpha`、PID 增益、`MotionConfig`。增益在 Task 8 以參考解答調到通過驗收後定案（註解說明這是「能用的起點」，教材實驗會改它）。
- Produces（`namespace sim`）：
  - `struct LogRow { double t, left_target, left_meas, left_true, left_duty, right_target, right_meas, right_true, right_duty, x, y, theta, odom_x, odom_y, odom_theta; };` CSV 欄位名同名、同序，所有情境共用（沒用到的填 0）。
  - `bool write_csv(const std::string& path, const std::vector<LogRow>&);`
  - `struct ScenarioOptions { sim::PlantParams plant; chassis::ChassisConfig controller; };` 預設取自 config。
  - 情境函式皆為 `std::vector<LogRow> f(const ScenarioOptions&)`：`run_open_loop_step`（duty 0 → 0.5 於 t = 0.1 s，共 1.5 s）、`run_encoder_speed`（duty 0 → 1 斜坡 1 s 再持平 0.5 s，記錄估測 vs 真實）、`run_wheel_pid_step`（左輪目標 0 → 15 rad/s 於 0.1 s、15 → 5 於 1.0 s，共 2 s；右輪目標同步）、`run_chassis_twist`（v 0.3 ω 0 持續 2 s，再 v 0.2 ω 1.0 持續 3 s）、`run_odometry_asym`（右輪半徑 +2%，twist v 0.3 走 3 s）、`run_drive_straight`（1.0 m，最多 10 s，完成後再跑 1 s）、`run_turn`（+π/2，同上）。
  - `PlantParams with_motor_asymmetry(PlantParams, double pct)`：右馬達 `kt`、`ke` × (1 + pct)、`resistance` × (1 − pct)、`coulomb` × (1 + pct)。
- CLI：`chassis_sim <scenario> [--out PATH] [--kp X --ki X --kd X --alpha X --d-alpha X] [--asym PCT]`；情境名 `open_loop_step encoder_speed wheel_pid_step chassis_twist odometry_asym drive_straight turn`；預設輸出 `out/<scenario>.csv`（自動建立 `out/`）；未知情境或參數 → 印用法到 stderr、回傳 2。

- [ ] **Step 1: 在 `tests/sim_test.cpp` 加測試**

```cpp
TEST_CASE("csv header and row count") {
  /* run_open_loop_step(default) → rows.size() == 150 (100 Hz × 1.5 s); write_csv to temp;
     first line == "t,left_target,left_meas,left_true,left_duty,right_target,right_meas,right_true,right_duty,x,y,theta,odom_x,odom_y,odom_theta" */ }
TEST_CASE("open loop step: duty applied after 0.1 s, wheels speed up") {}
TEST_CASE("motor asymmetry helper changes only the right motor") {}
```

- [ ] **Step 2: 執行確認失敗 → 實作 → `ctest --preset default -L sim`** → PASS（這些測試不依賴使用者檔案的正確性）。

- [ ] **Step 3: CLI 驗證**

Run: `build/default-Windows/sim/chassis_sim open_loop_step; build/default-Windows/sim/chassis_sim bogus`
Expected: 產生 `out/open_loop_step.csv`；第二個指令印用法、exit code 2。

- [ ] **Step 4: Commit** `git commit -m "glue: wheel loop, chassis controller, scenarios, CSV, CLI"`

---

### Task 8: 驗收測試——證明設計 §2 做得到

**Files:**
- Create: `sim/metrics.hpp/.cpp`, `tests/acceptance_test.cpp`
- Modify: `config/robot_params.hpp`（定案增益）, `tests/CMakeLists.txt`, `tests/sim_test.cpp`

**Interfaces:**
- Produces：`struct StepMetrics { double overshoot_pct, settling_time_s, steady_state_error_pct; };` `StepMetrics step_metrics(const std::vector<double>& t, const std::vector<double>& y, double t_step, double y_initial, double y_target, double t_end, double settle_band_frac = 0.05);` 安定時間 = 從 `t_step` 到 y 最後一次離開 `y_target ± band·|y_target − y_initial|` 的時間；穩態誤差 = `[t_end − 0.2 s, t_end]` 平均值相對 `y_target` 的百分比；只看 `[t_step, t_end]`。
- 判斷依據（AI 的判斷，寫進測試註解）：輪速用**真實**輪速（`left_true`），安定帶 ±5%。

- [ ] **Step 1: `tests/sim_test.cpp` 加 `step_metrics` 單元測試**（人造一階響應 `1 − e^{-t/0.05}`：超越量 0、5% 安定時間 ≈ 0.15 s ± 0.01；人造 20% 超越量訊號 → 20 ± 0.5）。

- [ ] **Step 2: 寫 `tests/acceptance_test.cpp`（標籤 `acceptance`）**

```cpp
TEST_CASE("wheel PID step 0→15 rad/s meets spec") {
  /* run_wheel_pid_step; window [0.1, 1.0]: overshoot < 10, settling < 0.3, sse < 2 */ }
TEST_CASE("wheel PID step 15→5 meets spec") { /* window [1.0, 2.0], same limits */ }
TEST_CASE("drive straight 1 m with ±5% motor asymmetry") {
  /* plant = with_motor_asymmetry(default, ±0.05) — test both signs;
     final true pose: hypot(x-1, y) < 0.02; |theta| < 2° */ }
TEST_CASE("turn 90° with ±5% motor asymmetry") { /* |theta - pi/2| < 2° */ }
TEST_CASE("odometry cannot see wheel-radius asymmetry") {
  /* run_odometry_asym: |odom_theta| < 0.01 while |true theta| > 0.1 — 這是教學示範，不是錯誤 */ }
```

- [ ] **Step 3: 預設建置執行** `ctest --preset default -L acceptance` → Expected: FAIL（空殼）。

- [ ] **Step 4: 參考建置執行並調增益**

Run: `cmake --build --preset reference; ctest --preset reference -L acceptance`
Expected: 全部通過。若未通過，只調 `default_chassis_config()` 的增益、`lpf_alpha`、`MotionConfig`；若需改模擬器或標準才能通過，**停下來回報**，不得放寬設計 §2 的數值。

- [ ] **Step 5: Commit** `git commit -m "acceptance: spec success criteria verified against reference"`

---

### Task 9: Python 繪圖工具

**Files:**
- Create: `tools/requirements.txt`, `tools/plot_run.py`, `tools/animate_run.py`, `tools/test_tools.py`

**Interfaces:**
- Consumes: Task 7 的 CSV 欄位。
- Produces：
  - `python tools/plot_run.py <csv> [--out PNG] [--show]`：三列子圖——左右輪目標 / 估測 / 真實速度、佔空比、速度誤差；預設輸出與 CSV 同名的 `.png`。
  - `python tools/animate_run.py <csv> [--out PNG|GIF] [--show]`：真實軌跡 vs 里程計軌跡（等比例座標軸），`--show` 時以動畫播放車子位置與朝向；`--out *.png` 存最後一格靜態圖。
  - 兩支腳本都在無 `--show` 時使用 `Agg` backend（可在無螢幕環境跑）。

- [ ] **Step 1: 建 venv**

Run（Windows）: `py -3 -m venv .venv; .\.venv\Scripts\pip install -r tools/requirements.txt`
若 Python 3.15 沒有 matplotlib wheel 導致安裝失敗：改用 `py install 3.13` 後 `py -3.13 -m venv .venv`，並把這個選擇寫進 README。

- [ ] **Step 2: 寫 `tools/test_tools.py`**

```python
def test_plot_run_writes_png(tmp_path): ...   # 合成 50 列 CSV（正確欄位）→ 執行 main → png 存在且 > 1 KB
def test_animate_run_writes_png(tmp_path): ...
def test_missing_column_gives_clear_error(tmp_path): ...  # 少 odom_x → SystemExit，訊息含欄位名
```

- [ ] **Step 3: `.venv/Scripts/python -m pytest tools -q`** → FAIL → 實作 → PASS。

- [ ] **Step 4: 實際跑一次**：`chassis_sim wheel_pid_step`（參考建置）→ `plot_run.py out/wheel_pid_step.csv` → 用 Read 看 PNG，確認曲線合理。

- [ ] **Step 5: Commit** `git commit -m "tools: CSV plotting and trajectory animation"`

---

### Task 10: 學習 skill 與進度檔

**Files:**
- Create: `.claude/skills/tutor/SKILL.md`, `.claude/skills/hint/SKILL.md`, `.claude/skills/review/SKILL.md`, `docs/progress.md`

**Interfaces:**
- Consumes: `docs/progress.md` 格式（下方）、`docs/learn/*.md`、`core/`、`.reference/`。

每個 SKILL.md 有 frontmatter（`name`、`description`；description 寫清楚觸發時機，使用者以 `/tutor` 等呼叫），內容以繁體中文寫給 Claude 看，必須包含：

- **共通**：先讀 `docs/progress.md` 與目前階段的 `docs/learn/NN-*.md`；用使用者已學過的概念說明，引用本專案的參數（`config/robot_params.hpp`）與檔案；回答要短、一次一個重點。設計 §6.1 的程度假設（基本 C++、時域直覺為主）作為起點，若 progress.md 有新資訊以它為準。
- **`/tutor`**：回答原理；可以建議一個 `chassis_sim` 情境 + 參數的小實驗讓使用者自己驗證；**不得寫出任何 `TODO(你)` 函式的程式碼或等價虛擬碼**；不得讀取 `.reference/`。
- **`/hint`**：針對使用者指定的 TODO 函式；在 progress.md 的「提示紀錄」查該函式目前到第幾級，只往上給一級：① 方向（要想什麼問題）→ ② 相關公式（數學式，不是程式）→ ③ 虛擬碼。三級用完且使用者**明確說「給我答案」**才讀 `.reference/core/src/<file>`，逐行解釋，最後提醒「關掉答案，自己重寫一遍，再跑測試」。每次更新 progress.md 的提示紀錄。
- **`/review`**：讀使用者的使用者檔案，先跑 `ctest --preset default -L stageN` 看結果；對照原理與常見陷阱（單位、dt、整數溢位、積分飽和、微分突波、角度環繞、float/double 混用）只**指出問題與原因**，引用行號；**不得改寫或貼出修正後的程式碼**；不得讀取 `.reference/`。結束時把發現的觀念問題記進 progress.md。

`docs/progress.md` 初始內容（格式固定，skill 依此讀寫）：

```markdown
# 學習進度
## 目前階段
0 — 環境與馬達開迴路
## 已完成
（無）
## 已學過的概念
（無）
## 程度與偏好
- C++：基本（假設，待確認）
- 控制理論：時域直覺為主（假設，待確認）
## 提示紀錄
| 函式 | 最高提示級別 | 是否看過答案 | 是否已自己重寫 |
|---|---|---|---|
## 卡過的地方／觀念筆記
（無）
```

- [ ] **Step 1: 寫三個 SKILL.md 與 progress.md。**
- [ ] **Step 2: 驗證（以 Claude Code 實際呼叫）**：在專案根目錄執行 `/hint encoder_count_delta` 兩次，確認第一次給①、第二次給②，且 progress.md 的提示紀錄更新；執行 `/review` 時確認輸出不含修正後程式碼。驗證完把 progress.md 的提示紀錄還原為空表。
- [ ] **Step 3: Commit** `git commit -m "skills: tutor, hint, review; progress file"`

---

### Task 11: 階段 0–2 教材

**Files:**
- Create: `docs/learn/00-setup-and-open-loop.md`, `docs/learn/01-wheel-speed-estimation.md`, `docs/learn/02-wheel-speed-pid.md`, `docs/learn/references.md`

每份教材（繁體中文）固定段落：
1. **這一階段要解決什麼問題**（在 7.1 架構圖中的位置，附 ASCII 圖並標出本階段方塊）
2. **原理**：時域、離散時間、圖形直覺優先；拉普拉斯／轉移函數放在最後的「延伸閱讀」側欄
3. **公式 ↔ 程式對應**：列出你要寫的函式、輸入輸出單位、要處理的邊界情況（**不給實作**）
4. **動手**：要改哪個檔案、跑哪個測試（`ctest --preset default -L stageN`）
5. **實驗**：具體指令（`chassis_sim <情境> --kp ...` + `plot_run.py`），每個實驗先寫「預測會看到什麼」再寫「去看」，不寫答案
6. **自我檢查題** 3–5 題（答案不附，可用 `/tutor` 討論）
7. **卡住時**：`/hint 函式名`、`/review`

各份重點：
- **00**：工具鏈與 `dev.ps1`、建置與測試流程、雙系統注意事項；直流馬達模型（電壓→電流→扭矩→轉速、反電動勢、摩擦）與 `config/robot_params.hpp` 每個參數的意義；實驗：`open_loop_step`，從圖量出時間常數與穩態轉速，比較 `--asym 0.05` 下左右輪差異，體會「開迴路走不直」。
- **01**：編碼器、四倍頻、1320 counts/輪轉的由來；計數差 → 角速度；100 Hz 下一個 count 對應約 0.476 rad/s 的量化；為何要低通、alpha 的取捨（雜訊 vs 延遲）；整數溢位與 uint32 相減；實驗：`encoder_speed --alpha 1.0 / 0.3 / 0.05`。
- **02**：回授與誤差；P、I、D 各自的作用與副作用；離散化；微分作用在量測值（為何沒有突波）；微分濾波；輸出限幅與抗積分飽和；調參順序（先 P、再 I、最後才考慮 D）；實驗：`wheel_pid_step` 只用 P（穩態誤差）、加 I（消除誤差、過大時超越量）、把 `--ki` 調很大看飽和；驗收標準（超越 < 10%、安定 < 300 ms、穩態誤差 < 2%）與 `ctest --preset default -L acceptance` 的對應。
- **references.md**：每階段 2–4 筆可公開取得的資料（例如 Åström & Murray《Feedback Systems》相關章節、Brett Beauregard「Improving the Beginner's PID」系列、Siegwart《Introduction to Autonomous Mobile Robots》差速運動學章節），每筆一句說明為何值得讀。只列執行者確認存在的資料。

- [ ] **Step 1: 寫四份文件。**
- [ ] **Step 2: 驗證每個指令**：在參考建置下逐一執行教材中出現的所有 `chassis_sim`、`plot_run.py`、`ctest` 指令，全部成功；用 Read 看產生的圖，確認教材的「預測」段落描述的現象確實會出現（但教材本身不寫答案）。
- [ ] **Step 3: 檢查沒有洩漏解答**：`grep` 三份教材，確認沒有出現 `.reference/` 中任何函式本體的程式碼片段。
- [ ] **Step 4: Commit** `git commit -m "docs: stage 0-2 learning materials"`

---

### Task 12: 收尾與 Linux 檢查清單

**Files:**
- Modify: `README.md`（加「Linux 首次檢查」小節）, `docs/progress.md`（若需要）

- [ ] **Step 1: Windows 全面驗證**

Run: `cmake --preset default; cmake --build --preset default; ctest --preset default -L "smoke|sim"`（預期通過）；`ctest --preset default -L "stage1|stage2|stage3|stage4|stage5|acceptance"`（預期失敗——空殼）；`cmake --preset reference; cmake --build --preset reference; ctest --preset reference`（預期 100% 通過）；`.venv/Scripts/python -m pytest tools -q`（通過）。

- [ ] **Step 2: 確認 `git status` 中沒有 `.reference/`、`build/`、`.venv/`、`out/`**；`git ls-files | grep -i reference` 只應出現 `tests/` 的標籤字樣，不應有 `.reference/` 路徑。

- [ ] **Step 3: README「Linux 首次檢查」**：使用者開機進 Linux 後要做的事——安裝套件、`git config core.fileMode false`、`cmake --preset reference && cmake --build --preset reference && ctest --preset reference`、`python3 -m venv .venv-linux`（Linux 用獨立 venv；把 `.venv-linux/` 加進 `.gitignore`）。

- [ ] **Step 4: Commit** `git commit -m "docs: final verification and Linux checklist"`

- [ ] **Step 5: 回報使用者**：說明已完成項目、Linux 端需由使用者重開機後依 README 檢查、下一步從 `docs/learn/00-setup-and-open-loop.md` 開始。
