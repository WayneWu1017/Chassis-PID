# Chassis-PID：差速底盤 PID 控制學習專案

這是一個邊做邊學的專案：用可攜的 C++17 寫出差速（兩輪）底盤的控制核心，從輪速估測、輪速 PID、運動學、里程計一路做到整台車的運動控制。開發時先在電腦上用直流馬達／編碼器／車體模擬器驗證，再把同一份核心移植到 ESP32。核心程式庫（`core/`）只用 `float`，不使用例外、RTTI、動態配置或任何作業系統 API，方便直接搬到微控制器上。

## Windows 安裝

1. 安裝 MSYS2 與 UCRT64 工具鏈（g++、cmake、ninja）：

   ```powershell
   winget install --id MSYS2.MSYS2 -e
   C:\msys64\usr\bin\bash.exe -lc "pacman -Syu --noconfirm; pacman -S --noconfirm mingw-w64-ucrt-x86_64-gcc mingw-w64-ucrt-x86_64-cmake mingw-w64-ucrt-x86_64-ninja"
   ```

2. **每次開新的 PowerShell**，先在專案根目錄執行：

   ```powershell
   . .\scripts\dev.ps1
   ```

   這只會在目前這個工作階段把 `C:\msys64\ucrt64\bin` 加到 `PATH` 最前面，不會修改系統或使用者的 `PATH`。可以用下列指令確認：

   ```powershell
   g++ --version; cmake --version; ninja --version
   ```

## Linux 安裝

```bash
sudo apt install g++ cmake ninja-build python3-venv
```

（需要 cmake ≥ 3.24。）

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

### 模擬器 `chassis_sim`

```bash
build/default-Windows/sim/chassis_sim <scenario> [--out PATH] [--kp X --ki X --kd X --alpha X --d-alpha X] [--asym PCT]
```

- 情境（scenario）：`open_loop_step`、`encoder_speed`、`wheel_pid_step`、`chassis_twist`、`odometry_asym`、`drive_straight`、`turn`
- 預設輸出 `out/<scenario>.csv`；Linux 上把路徑換成 `build/default-Linux/...`。

### 繪圖（`tools/`）

```bash
python tools/plot_run.py out/wheel_pid_step.csv            # 輪速／佔空比／誤差圖（PNG）
python tools/animate_run.py out/drive_straight.csv --show  # 真實軌跡 vs 里程計軌跡
```

Python 套件裝在專案內的 `.venv`（`tools/requirements.txt`）。Windows：`py -3 -m venv .venv; .\.venv\Scripts\pip install -r tools/requirements.txt`（已在 Python 3.15 驗證）；Linux：`python3 -m venv .venv && .venv/bin/pip install -r tools/requirements.txt`。`animate_run.py --out xxx.gif` 可存動畫 GIF。

> 模擬器與繪圖工具會在後續階段陸續加入；如果指令還不存在，代表那一部分尚未完成。

## 學習流程

**從 [`docs/learn/00-setup-and-open-loop.md`](docs/learn/00-setup-and-open-loop.md) 開始**（環境建置、建置／測試／模擬／畫圖流程、馬達開迴路實驗），接著是 [`01-wheel-speed-estimation.md`](docs/learn/01-wheel-speed-estimation.md)、[`02-wheel-speed-pid.md`](docs/learn/02-wheel-speed-pid.md)；參考資料在 [`references.md`](docs/learn/references.md)。

學習進度記錄在 `docs/progress.md`，教材在 `docs/learn/`。每個階段的流程是：讀教材 → 在 `core/src/` 標有 `// TODO(你)` 的地方自己寫程式 → 跑該階段的測試（例如 `ctest --preset default -L stage1`）→ 用 `chassis_sim` 跑情境並畫圖觀察。卡住時可以在 Claude Code 中使用：

- `/tutor`：講解概念、陪你一步一步想
- `/hint`：給提示，但不直接給答案
- `/review`：檢查你寫好的程式
