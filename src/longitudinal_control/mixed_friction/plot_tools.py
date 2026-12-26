#!/usr/bin/python3
"""分段摩擦实验的独立绘图：读取已保存的CSV与参数。"""
import csv
import json
import math
import os
from pathlib import Path
import statistics
import tempfile

from experiment import WHEELS, friction_entries

ROOT = Path(__file__).resolve().parents[3]


def read_case(folder):
    config = json.loads((folder / "config.json").read_text())
    with (folder / "timeseries.csv").open(newline="") as file:
        rows = [{key: float(value) if value else None for key, value in row.items()}
                for row in csv.DictReader(file)]
    return rows, config


def plot(rows, output, radius, entries=()):
    with tempfile.TemporaryDirectory(prefix="offroad-plot-") as cache:
        os.environ["MPLCONFIGDIR"] = cache
        os.environ["PATH"] = "/usr/bin:/bin:" + os.environ.get("PATH", "")
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        def values(key):
            return [row[key] if row[key] is not None else math.nan for row in rows]

        t = values("time_s")
        fig, axes = plt.subplots(4, 1, figsize=(10, 10), sharex=True)
        axes[0].plot(t, values("target_speed_m_s"), "--", label="Reference speed")
        axes[0].plot(t, values("actual_speed_m_s"), label="Actual speed")
        axes[0].set_ylabel("Speed (m/s)")
        axes[1].step(t, values("fl_drive_command_nm"), where="post", label="Drive / wheel")
        axes[1].step(t, values("fl_brake_command_nm"), where="post", label="Brake / wheel")
        axes[1].set_ylabel("Command (N m)")
        for i, wheel in enumerate(WHEELS):
            slip = [radius*w-v for w, v in zip(values(wheel+"_omega_rad_s"), values("actual_speed_m_s"))]
            axes[2].plot(t, slip, label=wheel.upper(), linestyle=("-", "--", "-.", ":")[i])
            axes[3].step(t, values(wheel+"_contact"), where="post", label=wheel.upper(),
                         linestyle=("-", "--", "-.", ":")[i])
        axes[2].set_ylabel("r*omega - v (m/s)")
        axes[3].set_ylabel("Wheel contact")
        axes[3].set_yticks([-1, 0, 1], ["Unknown", "No report", "Contact"])
        axes[3].set_ylim(-1.2, 1.2)
        axes[3].set_xlabel("Simulation time (s)")
        for ax in axes:
            for (label, entry_time), color in zip(entries, ("purple", "brown")):
                ax.axvline(entry_time, color=color, linestyle=":", linewidth=1.2,
                           label=f"{label} ({entry_time:.3f} s)" if ax is axes[0] else "_nolegend_")
            ax.grid(True, alpha=.3)
            ax.legend(loc="best")
        fig.tight_layout()
        fig.savefig(output / "curves.png", dpi=150)
        plt.close(fig)


def plot_comparison(output):
    data, configs = {}, {}
    for name in ("high", "low"):
        data[name], configs[name] = read_case(output / name)
    with tempfile.TemporaryDirectory(prefix="offroad-plot-") as cache:
        os.environ["MPLCONFIGDIR"] = cache
        os.environ["PATH"] = "/usr/bin:/bin:"+os.environ.get("PATH", "")
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, axes = plt.subplots(4, 1, figsize=(10, 10), sharex=True)
        for name in ("high", "low"):
            rows = data[name]
            t = [row["time_s"] for row in rows]
            label = name.capitalize()+" friction"
            axes[0].plot(t, [row["actual_speed_m_s"] for row in rows], label=label)
            axes[2].plot(t, [statistics.mean(configs[name]["vehicle"]["wheel_radius"]*row[wheel+"_omega_rad_s"]
                                            -row["actual_speed_m_s"] for wheel in ("fl", "fr", "rl", "rr"))
                             for row in rows], label=label)
            axes[3].plot(t, [row["surface_mu_body"] for row in rows], label=label)
        rows = data["high"]
        t = [row["time_s"] for row in rows]
        axes[1].step(t, [row["fl_drive_command_nm"] for row in rows], where="post", label="Drive / wheel")
        axes[1].step(t, [row["fl_brake_command_nm"] for row in rows], where="post", label="Brake / wheel")
        for ax, label in zip(axes, ("Speed (m/s)", "Command (N m)", "Mean r*omega - v (m/s)", "Surface setting")):
            ax.set_ylabel(label)
            ax.grid(True, alpha=.3)
            ax.legend(loc="best")
        axes[3].set_xlabel("Simulation time (s)")
        fig.tight_layout()
        fig.savefig(output/"comparison.png", dpi=150)
        plt.close(fig)


def plot_experiment(experiment):
    output = ROOT / f"results/longitudinal_control/mixed_friction/{experiment}"
    names = ("high", "low") if experiment in ("traction_test", "brake_test") else ("mixed",)
    for name in names:
        folder = output / name
        rows, config = read_case(folder)
        entries = (friction_entries(rows, config["vehicle"], config["road_x0_x1_mu"])
                   if name == "mixed" else ())
        plot(rows, folder, config["vehicle"]["wheel_radius"], entries)
        print(f"图片：{folder / 'curves.png'}")
    if experiment in ("traction_test", "brake_test"):
        plot_comparison(output)
        print(f"对比图：{output / 'comparison.png'}")
