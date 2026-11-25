"""畫出 chassis_sim CSV 的二維軌跡：真實軌跡（x, y, theta）vs 里程計軌跡（odom_*）。

- 座標軸等比例（1 m 在 x、y 方向一樣長），才看得出真正的形狀與偏差。
- 箭頭表示車頭朝向（theta）。顏色與 plot_run 一致：橘＝真實、藍＝估測（里程計）。
- --show：開視窗以動畫播放車子的位置與朝向隨時間的變化。
- --out *.png：存最後一格的靜態圖（預設為 <csv 名稱>_traj.png）。
- --out *.gif：用 matplotlib 的 PillowWriter 存動畫；需要 pillow（matplotlib 本身就依賴它）。

沒有 --show 時使用 Agg backend，可在沒有螢幕的環境執行。
"""
import argparse
import importlib.util
import sys
from pathlib import Path

import numpy as np

from plot_run import COLOR_MEAS, COLOR_TRUE, load_csv, setup_backend, style_axis

TRAJ_COLUMNS = ["t", "x", "y", "theta", "odom_x", "odom_y", "odom_theta"]
MAX_FRAMES = 200      # 動畫最多幾格，避免長時間情境的 GIF 太大
MIN_SPAN_M = 0.2      # 原地旋轉時軌跡範圍接近 0，給一個最小視野（m）


def frame_indices(n, max_frames=MAX_FRAMES):
    """從 n 列資料中均勻挑出最多 max_frames 個索引，最後一列一定包含在內。"""
    idx = np.unique(np.linspace(0, n - 1, min(n, max_frames)).round().astype(int))
    return idx


def build_plot(cols):
    """建立圖與軸，回傳 (fig, draw)；draw(i) 把畫面更新到第 i 列資料。"""
    import matplotlib.pyplot as plt

    t = cols["t"]
    paths = {
        "true": (cols["x"], cols["y"], cols["theta"], COLOR_TRUE, "-"),
        "odometry": (cols["odom_x"], cols["odom_y"], cols["odom_theta"], COLOR_MEAS, "--"),
    }

    xs = np.concatenate([cols["x"], cols["odom_x"]])
    ys = np.concatenate([cols["y"], cols["odom_y"]])
    span = max(np.ptp(xs), np.ptp(ys), MIN_SPAN_M)
    arrow_len = 0.08 * span
    margin = 0.15 * span
    cx, cy = (xs.max() + xs.min()) / 2, (ys.max() + ys.min()) / 2
    half = span / 2 + margin

    fig, ax = plt.subplots(figsize=(7, 7))
    ax.set_xlim(cx - half, cx + half)
    ax.set_ylim(cy - half, cy + half)
    ax.set_aspect("equal", adjustable="box")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    style_axis(ax)
    time_text = ax.text(0.02, 0.02, "", transform=ax.transAxes, va="bottom")

    artists = {}
    # 真實值先畫且畫得比較粗大，兩者重疊時（例如原地旋轉）仍看得到底下的真實位置
    sizes = {"true": (11, 0.012), "odometry": (7, 0.006)}
    for label, (x, y, _, color, ls) in paths.items():
        markersize, arrow_width = sizes[label]
        # 整條路徑先畫成淡色背景，動畫時再用實線描出已走過的部分
        ax.plot(x, y, ls, color=color, linewidth=1, alpha=0.25)
        trail, = ax.plot([], [], ls, color=color, linewidth=2, label=label)
        dot, = ax.plot([], [], "o", color=color, markersize=markersize)
        arrow = ax.quiver([x[0]], [y[0]], [0.0], [0.0], color=color,
                          angles="xy", scale_units="xy", scale=1, width=arrow_width)
        artists[label] = (trail, dot, arrow)
    ax.legend(loc="upper right", frameon=False)

    def draw(i):
        for label, (x, y, th, _, _) in paths.items():
            trail, dot, arrow = artists[label]
            trail.set_data(x[: i + 1], y[: i + 1])
            dot.set_data([x[i]], [y[i]])
            arrow.set_offsets([[x[i], y[i]]])
            arrow.set_UVC([arrow_len * np.cos(th[i])], [arrow_len * np.sin(th[i])])
        time_text.set_text(
            f"t = {t[i]:.2f} s   theta = {cols['theta'][i]:.3f} rad   "
            f"odom_theta = {cols['odom_theta'][i]:.3f} rad"
        )
        return [a for trio in artists.values() for a in trio] + [time_text]

    return fig, draw


def parse_args(argv):
    p = argparse.ArgumentParser(
        description="True vs odometry 2D trajectory from a chassis_sim CSV.")
    p.add_argument("csv", help="CSV produced by chassis_sim")
    p.add_argument("--out", help="output .png (final frame) or .gif (animation); "
                                 "default: <csv>_traj.png")
    p.add_argument("--show", action="store_true", help="play the animation in a window")
    return p.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    csv_path = Path(args.csv)
    out = Path(args.out) if args.out else csv_path.with_name(csv_path.stem + "_traj.png")
    suffix = out.suffix.lower()
    if suffix not in (".png", ".gif"):
        raise SystemExit(f"error: --out must end with .png or .gif, got: {out}")
    if suffix == ".gif" and importlib.util.find_spec("PIL") is None:
        raise SystemExit("error: writing .gif needs the 'pillow' package "
                         "(pip install pillow), or use --out with a .png path")

    cols = load_csv(csv_path, TRAJ_COLUMNS)
    setup_backend(args.show)
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation, PillowWriter

    fig, draw = build_plot(cols)
    frames = frame_indices(len(cols["t"]))
    t = cols["t"]
    # 每格之間的實際時間間隔，讓動畫約略等於真實速度
    interval_ms = max(1000.0 * (t[-1] - t[0]) / max(len(frames) - 1, 1), 20.0)

    out.parent.mkdir(parents=True, exist_ok=True)
    if suffix == ".gif":
        anim = FuncAnimation(fig, draw, frames=frames, interval=interval_ms, blit=False)
        anim.save(out, writer=PillowWriter(fps=1000.0 / interval_ms))
    else:
        draw(len(t) - 1)
        fig.savefig(out, dpi=100)
    print(f"wrote {out}")

    if args.show:
        anim = FuncAnimation(fig, draw, frames=frames, interval=interval_ms,
                             blit=False, repeat=True)
        plt.show()
    plt.close(fig)
    return 0


if __name__ == "__main__":
    sys.exit(main())
