"""畫出 chassis_sim 輸出 CSV 的輪速圖。

三列子圖（左欄＝左輪、右欄＝右輪）：
  1. 目標 / 估測 / 真實輪速（rad/s）
  2. 佔空比（duty，-1 ~ 1）
  3. 速度誤差 = 目標 − 估測（rad/s），也就是 PID 實際看到的誤差

用法：
  python tools/plot_run.py out/wheel_pid_step.csv            # 輸出 out/wheel_pid_step.png
  python tools/plot_run.py run.csv --out fig.png --show      # 存檔並開視窗

沒有 --show 時使用 Agg backend，可在沒有螢幕的環境（SSH、CI）執行。
圖上的文字用英文，避免 matplotlib 預設字型缺中文字而顯示成方框。
"""
import argparse
import sys
from pathlib import Path

import numpy as np

# 預設調色盤的前兩個類別色（藍、橘），目標值用中性灰虛線當參考線。
COLOR_MEAS = "#257de0"
COLOR_TRUE = "#f47230"
COLOR_REF = "#6b6b6b"

WHEEL_COLUMNS = [
    f"{side}_{name}"
    for side in ("left", "right")
    for name in ("target", "meas", "true", "duty")
]


def load_csv(path, required):
    """讀取 CSV，回傳 {欄位名: numpy 陣列}；缺檔或缺欄位時以 SystemExit 結束並說明原因。"""
    path = Path(path)
    if not path.is_file():
        raise SystemExit(f"error: CSV file not found: {path}")
    with path.open(encoding="utf-8") as f:
        header = [h.strip() for h in f.readline().strip().split(",")]
    missing = [c for c in required if c not in header]
    if missing:
        raise SystemExit(
            f"error: {path} is missing column(s): {', '.join(missing)}"
        )
    data = np.loadtxt(path, delimiter=",", skiprows=1, ndmin=2)
    if data.shape[0] == 0:
        raise SystemExit(f"error: {path} has no data rows")
    return {name: data[:, i] for i, name in enumerate(header)}


def setup_backend(show):
    """沒有 --show 時切到 Agg（不需要螢幕）；必須在 import pyplot 之前呼叫。"""
    import matplotlib

    if not show:
        matplotlib.use("Agg")


def style_axis(ax):
    """把格線與邊框調淡，讓資料線成為視覺重點。"""
    ax.grid(True, color="#e0e0e0", linewidth=0.8)
    ax.set_axisbelow(True)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)


def make_figure(cols, title):
    import matplotlib.pyplot as plt

    t = cols["t"]
    fig, axes = plt.subplots(3, 2, figsize=(12, 8), sharex=True, sharey="row")
    for j, side in enumerate(("left", "right")):
        target = cols[f"{side}_target"]
        meas = cols[f"{side}_meas"]
        ax_speed, ax_duty, ax_err = axes[:, j]

        ax_speed.plot(t, target, "--", color=COLOR_REF, linewidth=1.5, label="target")
        ax_speed.plot(t, meas, "-", color=COLOR_MEAS, linewidth=2, label="measured")
        ax_speed.plot(t, cols[f"{side}_true"], ":", color=COLOR_TRUE, linewidth=2,
                      label="true")
        ax_speed.set_title(f"{side.capitalize()} wheel")
        ax_speed.legend(loc="best", frameon=False)

        ax_duty.plot(t, cols[f"{side}_duty"], color=COLOR_MEAS, linewidth=2)
        ax_err.axhline(0.0, color=COLOR_REF, linewidth=1)
        ax_err.plot(t, target - meas, color=COLOR_MEAS, linewidth=2)
        ax_err.set_xlabel("time t (s)")

        for ax in axes[:, j]:
            style_axis(ax)

    axes[0, 0].set_ylabel("wheel speed (rad/s)")
    axes[1, 0].set_ylabel("duty (-1..1)")
    axes[2, 0].set_ylabel("error target-meas (rad/s)")
    fig.suptitle(title)
    fig.tight_layout()
    return fig


def parse_args(argv):
    p = argparse.ArgumentParser(description="Plot wheel speed / duty / error from a chassis_sim CSV.")
    p.add_argument("csv", help="CSV produced by chassis_sim")
    p.add_argument("--out", help="output PNG path (default: CSV path with .png suffix)")
    p.add_argument("--show", action="store_true", help="also open an interactive window")
    return p.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    cols = load_csv(args.csv, ["t"] + WHEEL_COLUMNS)
    setup_backend(args.show)
    import matplotlib.pyplot as plt

    out = Path(args.out) if args.out else Path(args.csv).with_suffix(".png")
    fig = make_figure(cols, Path(args.csv).stem)
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=100)
    print(f"wrote {out}")
    if args.show:
        plt.show()
    plt.close(fig)
    return 0


if __name__ == "__main__":
    sys.exit(main())
