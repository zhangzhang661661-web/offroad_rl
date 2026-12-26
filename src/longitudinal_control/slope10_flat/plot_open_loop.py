#!/usr/bin/python3
"""读取对应实验CSV，单独生成曲线，不启动仿真。"""
import csv
import json
import math
import os
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
WHEELS = ("fl", "fr", "rl", "rr")


def save_plot(rows, output):
    with tempfile.TemporaryDirectory(prefix="offroad-plot-") as cache:
        os.environ["MPLCONFIGDIR"] = cache
        os.environ["PATH"] = "/usr/bin:/bin:" + os.environ.get("PATH", "")
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        def values(index):
            return [row[index] if row[index] is not None else math.nan for row in rows]

        times = values(0)
        fig, axes = plt.subplots(4, 1, figsize=(10, 10), sharex=True)
        axes[0].plot(times, values(2), "--", label="Reference speed (open loop)")
        axes[0].plot(times, values(3), label="Actual speed")
        axes[0].set_ylabel("Speed (m/s)")
        axes[1].step(times, values(4), where="post", label="Each wheel")
        axes[1].set_ylabel("Drive command (N m)")
        axes[2].plot(times, values(1), "--", label="Road grade (+ uphill)")
        axes[2].plot(times, [math.degrees(v) for v in values(12)],
                     label="Body pitch (+ nose down)")
        axes[2].set_ylabel("Angle (deg)")
        for i, wheel in enumerate(WHEELS):
            axes[3].step(times, values(14 + i), where="post", label=wheel.upper(),
                         linestyle=("-", "--", "-.", ":")[i])
        axes[3].set_yticks([-1, 0, 1], ["Unknown", "No report", "Contact"])
        axes[3].set_ylim(-1.2, 1.2)
        axes[3].set_ylabel("Wheel contact")
        axes[3].set_xlabel("Simulation time (s)")
        for ax in axes:
            ax.grid(True, alpha=0.3)
            ax.legend(loc="best")
        fig.tight_layout()
        fig.savefig(output / "curves.png", dpi=150)
        plt.close(fig)


def main():
    config = json.loads((ROOT / "configs/longitudinal_control/slope10_flat/open_loop.json").read_text())
    variant = "box100" if Path(config["scene"]).stem.endswith("_100") else "box6"
    output = ROOT / "results/longitudinal_control/slope10_flat/open_loop" / variant
    with (output / "timeseries.csv").open(newline="") as file:
        reader = csv.reader(file)
        next(reader)
        rows = [tuple(float(value) if value else None for value in row) for row in reader]
    save_plot(rows, output)
    print(f"图片：{output / 'curves.png'}")


if __name__ == "__main__":
    main()
