#!/usr/bin/python3
"""读取对应实验CSV，单独生成曲线，不启动仿真。"""
import csv
import math
import os
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
WHEELS = ("fl", "fr", "rl", "rr")


def save_plot(rows, output):
    # 保留原程序的 Matplotlib 环境设置，避免影响当前 Ubuntu 环境。
    with tempfile.TemporaryDirectory(prefix="offroad-plot-") as cache:
        os.environ["MPLCONFIGDIR"] = cache
        os.environ["PATH"] = "/usr/bin:/bin:" + os.environ.get("PATH", "")
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        times = []
        targets = []
        speeds = []
        torques = []
        for row in rows:
            times.append(row[0])
            targets.append(row[1])
            speeds.append(row[2])
            torques.append(row[3])  # 四轮指令相同，只画左前轮即可。

        fig, (speed_ax, torque_ax) = plt.subplots(2, 1, figsize=(9, 6), sharex=True)
        speed_ax.plot(times, targets, "--", label="Target speed")
        speed_ax.plot(times, speeds, label="Actual speed (Gazebo)")
        speed_ax.set_ylabel("Speed (m/s)")
        torque_ax.step(times, torques, where="post", label="Each wheel")
        torque_ax.set_ylabel("Drive command (N m)")
        torque_ax.set_xlabel("Simulation time (s)")
        for ax in (speed_ax, torque_ax):
            ax.grid(True, alpha=0.3)
            ax.legend()
        fig.tight_layout()
        fig.savefig(output / "curves.png", dpi=150)
        plt.close(fig)


def main():
    output = ROOT / "results/longitudinal_control/flat/open_loop"
    with (output / "timeseries.csv").open(newline="") as file:
        reader = csv.reader(file)
        next(reader)
        rows = [tuple(float(value) if value else None for value in row) for row in reader]
    save_plot(rows, output)
    print(f"图片：{output / 'curves.png'}")


if __name__ == "__main__":
    main()
