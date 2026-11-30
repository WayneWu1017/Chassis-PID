# Chassis-PID：差速底盤 PID 控制學習專案

這是一個邊做邊學的專案：用可攜的 C++17 寫出差速（兩輪）底盤的控制核心，從輪速估測、輪速 PID、運動學、里程計一路做到整台車的運動控制。開發時先在電腦上用直流馬達／編碼器／車體模擬器驗證，再把同一份核心移植到 ESP32。核心程式庫（`core/`）只用 `float`，不使用例外、RTTI、動態配置或任何作業系統 API，方便直接搬到微控制器上。

## Windows 安裝

1. 安裝 MSYS2 與 UCRT64 工具鏈（g++、cmake、ninja）：

   ```powershell
   winget install --id MSYS2.MSYS2 -e
   C:\msys64\usr\bin\bash.exe -lc "pacman -Syu --noconfirm; pacman -S --noconfirm mingw-w64-ucrt-x86_64-gcc mingw-w64-ucrt-x86_64-cmake mingw-w64-ucrt-x86_64-ninja"
   ```

2. 讓 PowerShell 找得到 `C:\msys64\ucrt64\bin`（g++、cmake、ninja 和它們的執行期 DLL）。二選一：

   - **（建議）永久加入使用者 PATH**，只要做一次。加完之後要重開終端機（包括 Claude Code）才會生效：

     ```powershell
     $p = [Environment]::GetEnvironmentVariable('Path','User')
     [Environment]::SetEnvironmentVariable('Path', $p.TrimEnd(';') + ';C:\msys64\ucrt64\bin', 'User')
     ```

     這是加在使用者 PATH 的最後面。如果電腦上還裝了別的 MinGW、Strawberry Perl 之類，裡面也有 `g++` 或 `libstdc++-6.dll`，可能會搶先被找到。可以用 `Get-Command g++ -All` 檢查，排第一個的應該是 `C:\msys64\ucrt64\bin`。

   - **不想動 PATH**：每開一個新的 PowerShell，就在專案根目錄執行一次：

     ```powershell
     . .\scripts\dev.ps1
     ```

     它只在目前這個視窗把 `C:\msys64\ucrt64\bin` 加到 `PATH` 最前面。已經永久加入的話，再執行也不會出問題。

   用下列指令確認：

   ```powershell
   g++ --version; cmake --version; ninja --version
   ```

## Linux 安裝

需要 cmake ≥ 3.24（`CMakePresets.json` 用 schema v5）。

**Ubuntu 24.04**（apt 的 cmake 是 3.28，夠用）：

```bash
sudo apt install g++ cmake ninja-build python3-venv
```

**Ubuntu 22.04**（apt 的 cmake 只有 3.22，**不夠新**；所以 apt 這一行**不要裝 cmake**）：

```bash
sudo apt install g++ ninja-build python3-venv
```

再用下面兩種方法之一裝新版 cmake：

- （建議）Kitware 的 APT 套件庫：照 <https://apt.kitware.com/> 的步驟加入套件庫後 `sudo apt install cmake`，它會直接提供新版，不會有 PATH 先後的問題。
- 或用 pipx：`sudo apt install pipx`、`pipx install cmake`、`pipx ensurepath`，然後**登出再登入**。如果之前已經用 apt 裝過舊版，先 `sudo apt remove cmake`，否則 `/usr/bin/cmake`（3.22）可能還排在 `~/.local/bin` 前面。

最後執行 `hash -r; cmake --version` 確認版本 ≥ 3.24。

若之後想用 `--show` 開視窗看圖，另外裝 `sudo apt install python3-tk`（只存 PNG／GIF 的話不需要）。

## 雙系統（Windows + Linux）注意事項

- **關閉 Windows「快速啟動」與休眠**，否則 Windows 沒有真正關機，Linux 只能用唯讀方式掛載 D 槽，無法在上面建置或修改檔案。
- 在 Linux 端的 repo 內執行一次：

  ```bash
  git config core.fileMode false
  ```

  NTFS 上的檔案權限位元會亂跳，不關掉的話 `git status` 會把每個檔案都列成已修改。
- 建置目錄依作業系統分開（`build/default-Windows`、`build/default-Linux`），兩邊可以共用同一份原始碼互不干擾。
- 換行一律是 LF（由 `.gitattributes` 管理）。

## 常用指令

```bash
cmake --preset default              # 設定（第一次或改了 CMakeLists.txt 之後）
cmake --build --preset default      # 建置
ctest --preset default -L stage1    # 只跑某一階段的測試（標籤：smoke、sim、stage1 … stage5、acceptance）
ctest --preset default              # 跑全部測試
```

上面的指令在 Windows PowerShell 與 Linux bash 都一樣。Windows PowerShell 5.1 **沒有 `&&`**：一行一個指令，或寫成 `cmake --build --preset default; if ($?) { ctest --preset default -L stage1 }`。

### 模擬器 `chassis_sim`

```text
chassis_sim <scenario> [--out PATH] [--kp X] [--ki X] [--kd X] [--alpha X] [--d-alpha X] [--asym FRACTION]
```

- 情境（scenario）：`open_loop_step`、`encoder_speed`、`wheel_pid_step`、`chassis_twist`、`odometry_asym`、`drive_straight`、`turn`
- `--kp/--ki/--kd`：輪速 PID 增益（左右輪同時套用）；`--alpha`：輪速估測低通係數，`--d-alpha`：PID 微分低通係數，兩者範圍 (0, 1]。
- `--asym`：右馬達不對稱程度，**用小數表示**：`0.05` 代表 +5%、`-0.05` 代表 −5%，範圍 (−1, 1)。
- 預設輸出 `out/<scenario>.csv`（資料夾會自動建立）；`--out` 可改路徑。

執行檔位置依作業系統不同：

```powershell
# Windows PowerShell（MSYS2 要在 PATH 上，見「Windows 安裝」第 2 步；否則會找不到執行期 DLL）
.\build\default-Windows\sim\chassis_sim.exe wheel_pid_step --kp 0.05 --ki 0
.\build\default-Windows\sim\chassis_sim.exe open_loop_step --asym 0.05 --out out\open_loop_asym.csv
```

```bash
# Linux
./build/default-Linux/sim/chassis_sim wheel_pid_step --kp 0.05 --ki 0
./build/default-Linux/sim/chassis_sim open_loop_step --asym 0.05 --out out/open_loop_asym.csv
```

### 繪圖（`tools/`）

- `tools/plot_run.py <csv> [--out PNG] [--show]`：輪速／佔空比／誤差圖，預設存成與 CSV 同名的 `.png`。
- `tools/animate_run.py <csv> [--out PNG或GIF] [--show]`：真實軌跡 vs 里程計軌跡；`--out xxx.gif` 存動畫，`--out xxx.png` 存最後一格。

Python 套件（`tools/requirements.txt`）裝在專案內的虛擬環境；Windows 與 Linux **各用一個**，因為 Windows 建的 venv 在 Linux 上不能用：

```powershell
# Windows PowerShell：建立一次（已在 Python 3.15 驗證）
py -3 -m venv .venv
.\.venv\Scripts\pip install -r tools\requirements.txt
# 使用
.\.venv\Scripts\python tools\plot_run.py out\wheel_pid_step.csv
.\.venv\Scripts\python tools\animate_run.py out\drive_straight.csv --out out\drive_straight.gif
```

```bash
# Linux：建立一次
python3 -m venv .venv-linux
.venv-linux/bin/pip install -r tools/requirements.txt
# 使用
.venv-linux/bin/python tools/plot_run.py out/wheel_pid_step.csv
.venv-linux/bin/python tools/animate_run.py out/drive_straight.csv --out out/drive_straight.gif
```

（也可以先啟用 venv——Windows `.\.venv\Scripts\Activate.ps1`、Linux `source .venv-linux/bin/activate`——之後直接打 `python`。）

## Linux 首次檢查

第一次重開機進 Linux 時，在 repo 根目錄依序做一次：

1. 安裝套件（見上面「Linux 安裝」；Ubuntu 22.04 記得 cmake 要另外裝新版），確認 `cmake --version` ≥ 3.24、`g++ --version`、`ninja --version` 都有輸出。
2. 關掉檔案權限追蹤，然後確認 `git status` 是乾淨的（沒有一大堆「已修改」）：

   ```bash
   git config core.fileMode false
   git status
   ```

   如果 git 回報 `detected dubious ownership`（NTFS 分割區以 root 身分掛載時常見），先執行 `git config --global --add safe.directory "$(pwd)"`（在 repo 根目錄執行；`$(pwd)` 就是 repo 的完整路徑）再重試。

3. 用參考解答建置並跑全部測試，應該 100% 通過（這一步驗證的是 Linux 工具鏈，不是你的程式）：

   ```bash
   cmake --preset reference && cmake --build --preset reference && ctest --preset reference
   ```

   在這台雙系統電腦上，Linux 用的是 D 槽上**同一份**工作目錄，所以 `.reference/` 已經在了，直接跑上面那行即可。只有在別處重新 `git clone` 時 `.reference/` 才會不存在（它被 git 忽略，不會跟著 repo 走），那時這一步改跑 `cmake --preset default && cmake --build --preset default && ctest --preset default -L "smoke|sim"`。

4. 建立 Linux 專用的 Python 虛擬環境並跑工具測試：

   ```bash
   python3 -m venv .venv-linux
   .venv-linux/bin/pip install -r tools/requirements.txt
   .venv-linux/bin/python -m pytest tools -q
   ```

5. 跑一次模擬並畫圖，確認整條流程通：

   ```bash
   cmake --preset default && cmake --build --preset default
   ./build/default-Linux/sim/chassis_sim open_loop_step
   .venv-linux/bin/python tools/plot_run.py out/open_loop_step.csv
   ```

注意：Windows 那邊建的 `.venv/` 和 `build/*-Windows/` 在 Linux 上**不能用**，也不用刪——保持原樣，Linux 只用自己的 `.venv-linux/` 和 `build/*-Linux/`（都已被 git 忽略）。

## 學習流程

**從 [`docs/learn/00-setup-and-open-loop.md`](docs/learn/00-setup-and-open-loop.md) 開始**（環境建置、建置／測試／模擬／畫圖流程、馬達開迴路實驗），接著是 [`01-wheel-speed-estimation.md`](docs/learn/01-wheel-speed-estimation.md)、[`02-wheel-speed-pid.md`](docs/learn/02-wheel-speed-pid.md)；參考資料在 [`references.md`](docs/learn/references.md)。

學習進度記錄在 `docs/progress.md`，教材在 `docs/learn/`。每個階段的流程是：讀教材 → 在 `core/src/` 標有 `// TODO(你)` 的地方自己寫程式 → 跑該階段的測試（例如 `ctest --preset default -L stage1`）→ 用 `chassis_sim` 跑情境並畫圖觀察。卡住時可以在 Claude Code、Codex 或 Antigravity 中使用這三個 skill：

- `/tutor`：講解概念、陪你一步一步想
- `/hint`：給提示，但不直接給答案
- `/review`：檢查你寫好的程式

上面是 Claude Code 的叫法。其他工具：

| 工具 | 怎麼叫 |
|---|---|
| Claude Code | `/tutor`、`/hint encoder_count_delta`、`/review` |
| Codex | `$tutor`、`$hint encoder_count_delta`、`$review`，或打 `/skills` 從選單選（Codex 內建的 `/review` 是另一個功能，要用 `$review`） |
| Antigravity | 直接用中文說，例如「encoder_count_delta 給我提示」「幫我看看我寫的」，它會依描述自動選 skill |

三個工具用的是同一份 skill：正本在 `.agents/skills/`，`.claude/skills/` 只是 Claude Code 的轉接檔；全專案規則寫在 `AGENTS.md`。要改 skill 時請改 `.agents/skills/` 的正本，並保持轉接檔的 `name`、`description` 一致（`pytest tools` 會檢查）。

> **防雷提醒**：`docs/superpowers/plans/` 是 AI 的實作計畫，裡面有各 TODO 的解法方向，**學習期間不要打開**（`.superpowers/` 資料夾同理，`.reference/` 是參考解答，當然也不要看）。`docs/superpowers/specs/` 的設計文件可以看，教材引用的是其中的 §1–§3（目的、成功標準、目標）與 §7.1（架構圖）。
