"""繪圖工具的測試：用合成的 CSV 跑 main()，確認會產生圖檔、缺欄位時給出清楚的錯誤。

執行：.venv/Scripts/python -m pytest tools -q
"""
import math

import pytest

import animate_run
import plot_run

COLUMNS = [
    "t",
    "left_target", "left_meas", "left_true", "left_duty",
    "right_target", "right_meas", "right_true", "right_duty",
    "x", "y", "theta",
    "odom_x", "odom_y", "odom_theta",
]


def write_csv(path, columns=COLUMNS, rows=50):
    """寫一份 rows 列的合成 CSV：車子以固定線速度沿圓弧前進，里程計略有偏差。"""
    lines = [",".join(columns)]
    for i in range(rows):
        t = i * 0.01
        theta = 0.5 * t
        values = {
            "t": t,
            "left_target": 10.0, "left_meas": 10.0 * (1 - math.exp(-t / 0.05)),
            "left_true": 10.0 * (1 - math.exp(-t / 0.05)), "left_duty": 0.4,
            "right_target": 12.0, "right_meas": 12.0 * (1 - math.exp(-t / 0.05)),
            "right_true": 12.0 * (1 - math.exp(-t / 0.05)), "right_duty": 0.45,
            "x": math.sin(theta), "y": 1 - math.cos(theta), "theta": theta,
            "odom_x": 0.98 * math.sin(theta), "odom_y": 0.98 * (1 - math.cos(theta)),
            "odom_theta": 0.98 * theta,
        }
        lines.append(",".join(f"{values[c]:.6f}" for c in columns))
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return path


def test_plot_run_writes_png(tmp_path):
    csv_path = write_csv(tmp_path / "run.csv")
    out = tmp_path / "plot.png"
    plot_run.main([str(csv_path), "--out", str(out)])
    assert out.exists()
    assert out.stat().st_size > 1024


def test_plot_run_default_output_next_to_csv(tmp_path):
    csv_path = write_csv(tmp_path / "run.csv")
    plot_run.main([str(csv_path)])
    png = tmp_path / "run.png"
    assert png.exists()
    assert png.stat().st_size > 1024


def test_animate_run_writes_png(tmp_path):
    csv_path = write_csv(tmp_path / "run.csv")
    out = tmp_path / "traj.png"
    animate_run.main([str(csv_path), "--out", str(out)])
    assert out.exists()
    assert out.stat().st_size > 1024


def test_missing_column_gives_clear_error(tmp_path):
    cols = [c for c in COLUMNS if c != "odom_x"]
    csv_path = write_csv(tmp_path / "bad.csv", columns=cols)
    with pytest.raises(SystemExit) as exc:
        animate_run.main([str(csv_path), "--out", str(tmp_path / "bad.png")])
    assert "odom_x" in str(exc.value)


def test_animate_run_writes_gif(tmp_path):
    csv_path = write_csv(tmp_path / "run.csv")
    out = tmp_path / "traj.gif"
    animate_run.main([str(csv_path), "--out", str(out)])
    assert out.exists()
    assert out.read_bytes()[:6] in (b"GIF87a", b"GIF89a")


def test_gif_without_pillow_gives_clear_error(tmp_path, monkeypatch):
    csv_path = write_csv(tmp_path / "run.csv")
    real_find_spec = animate_run.importlib.util.find_spec
    monkeypatch.setattr(animate_run.importlib.util, "find_spec",
                        lambda name: None if name == "PIL" else real_find_spec(name))
    with pytest.raises(SystemExit) as exc:
        animate_run.main([str(csv_path), "--out", str(tmp_path / "traj.gif")])
    assert "pillow" in str(exc.value)
