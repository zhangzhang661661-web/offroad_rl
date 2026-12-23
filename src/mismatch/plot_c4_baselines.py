"""读取C4的PI/PID测试CSV，绘制速度和每轮扭矩对照。"""
import csv
import os
import tempfile

from src.simple_vehicle.model import ROOT

OUTPUT = ROOT / "results/mismatch/c4/baselines"


def main():
    with tempfile.TemporaryDirectory(prefix="offroad-c4-baselines-plot-") as cache:
        os.environ["MPLCONFIGDIR"] = cache
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        fig, axes = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
        for name, color in (("pi", "tab:orange"), ("pid", "tab:green")):
            with (OUTPUT / name / "timeseries.csv").open(newline="") as file:
                rows = list(csv.DictReader(file))
            times = [float(r["time_s"]) for r in rows]
            commands = [float(r["command_time_s"]) for r in rows]+[times[-1]]
            if name == "pi":
                targets = [float(r["target_speed_m_s"]) for r in rows]
                axes[0].step(commands, targets+[targets[-1]], where="post",
                             linestyle="--", color="black", label="Target speed")
            axes[0].plot([commands[0]]+times, [float(rows[0]["speed_before_m_s"])]+
                         [float(r["speed_m_s"]) for r in rows], color=color, label=name.upper())
            torques = [float(r["drive_per_wheel_nm"])-float(r["brake_per_wheel_nm"]) for r in rows]
            axes[1].step(commands, torques+[torques[-1]], where="post", color=color, label=name.upper())
        axes[0].set_title("C4 | PI/PID")
        axes[0].set_ylabel("Speed (m/s)")
        axes[1].set_ylabel("Wheel torque command (N m)\n(+ drive, - brake)")
        axes[1].set_xlabel("Time (s)")
        for ax in axes:
            ax.grid(True, alpha=.3)
            ax.legend(loc="best")
        fig.tight_layout()
        fig.savefig(OUTPUT / "curves.png", dpi=150)
        plt.close(fig)
    print(f"图片：{OUTPUT}/curves.png")


if __name__ == "__main__":
    main()
