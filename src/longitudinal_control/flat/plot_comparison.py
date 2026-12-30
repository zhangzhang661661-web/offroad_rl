#!/usr/bin/python3
"""读取平地开环、PI和PID的已有CSV，生成一张汇总图，不启动仿真。"""
import csv
import os
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
RESULTS = ROOT / "results/longitudinal_control/flat"


def read_data(name):
    columns = ("time_s", "target_speed_m_s", "actual_speed_m_s",
               "fl_drive_command_nm")
    with (RESULTS / name / "timeseries.csv").open(newline="") as file:
        return [{key: float(row[key]) for key in columns}
                for row in csv.DictReader(file)]


def main():
    experiments = [("Open loop", "open_loop", "tab:blue"),
                   ("PI", "pi_loop", "tab:orange"),
                   ("PID", "pid_loop", "tab:green")]
    datasets = [(label, read_data(name), color)
                for label, name, color in experiments]
    targets = {row["target_speed_m_s"] for _, rows, _ in datasets for row in rows}
    if len(targets) != 1:
        raise ValueError("本图要求三组实验使用相同的固定目标速度")

    # 沿用已有绘图程序的环境设置，使用系统Python的Matplotlib。
    with tempfile.TemporaryDirectory(prefix="offroad-plot-") as cache:
        os.environ["MPLCONFIGDIR"] = cache
        os.environ["PATH"] = "/usr/bin:/bin:" + os.environ.get("PATH", "")
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        fig, (speed_ax, torque_ax) = plt.subplots(2, 1, figsize=(9, 6), sharex=True)
        speed_ax.axhline(next(iter(targets)), color="black", linestyle="--",
                         label="Target speed (reference for open loop)")
        for label, rows, color in datasets:
            times = [row["time_s"] for row in rows]
            speed_ax.plot(times, [row["actual_speed_m_s"] for row in rows],
                          color=color, label=label)
            # 四轮指令相同，只画左前轮；保留符号，不取绝对值。
            torque_ax.step(times, [row["fl_drive_command_nm"] for row in rows],
                           where="post", color=color, label=label)
            print(f"{label}：读取 {len(rows)} 条数据，时长 {times[-1]:g} s")

        speed_ax.set_ylabel("Speed (m/s)")
        torque_ax.set_ylabel("Drive command per wheel (N m)")
        torque_ax.set_xlabel("Simulation time (s)")
        torque_ax.set_xlim(0, max(rows[-1]["time_s"] for _, rows, _ in datasets))
        for ax in (speed_ax, torque_ax):
            ax.grid(True, alpha=0.3)
        speed_ax.legend(loc="lower right")
        torque_ax.legend(loc="upper right")
        fig.tight_layout()
        output = RESULTS / "comparison.png"
        fig.savefig(output, dpi=300)
        plt.close(fig)
    print(f"图片：{output}")


if __name__ == "__main__":
    main()
