"""只读取分段摩擦测试结果绘图，不启动仿真。"""
import argparse
import json

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import yaml

from src.simple_vehicle.model import ROOT
from .friction_tools import WHEELS
from .plot_flat import NAMES, read_csv, values, finish

CONFIG = ROOT / "configs/sim_to_sim/mixed_friction.yaml"


def plot_case(folder, label):
    physical = read_csv(folder / "timeseries.csv")
    simple = read_csv(folder / "python.csv")
    entries = json.loads((folder / "friction_entries.json").read_text())
    fig, axes = plt.subplots(5, 1, figsize=(10, 13), sharex=True)
    fig.suptitle(label)
    for rows, name, color in ((simple, "Python", "tab:blue"), (physical, "Gazebo", "tab:orange")):
        axes[0].plot(np.r_[0, values(rows, "time_s")],
                     np.r_[float(rows[0]["speed_before_m_s"]), values(rows, "speed_m_s")],
                     label=name, color=color)
        axes[1].plot(values(rows, "command_time_s"), values(rows, "action"), label=name, color=color)
    axes[0].axhline(float(physical[0]["target_speed_m_s"]), ls="--", color="black", label="Target speed")
    axes[0].set_ylabel("Speed (m/s)")
    axes[1].set_ylabel("Action (+ drive, - brake)")
    axes[2].plot(values(physical, "time_s"), np.degrees(values(physical, "pitch_rad")), label="Gazebo pitch")
    axes[2].set_ylabel("Pitch (deg)")
    contacts = read_csv(folder / "wheel_contact.csv")
    for wheel, style in zip(WHEELS, ("-", "--", "-.", ":")):
        axes[3].plot(values(physical, "time_s"), values(physical, f"slip_speed_{wheel}_m_s"),
                     ls=style, label=wheel.upper())
        contact = [float(row[f"contact_{wheel}"]) if row[f"contact_{wheel}"] else np.nan for row in contacts]
        axes[4].step(values(contacts, "time_s"), contact, where="post", ls=style, label=wheel.upper())
    axes[3].set_ylabel("r*omega - v (m/s)")
    axes[4].set_ylabel("Wheel contact")
    axes[4].set_yticks([-1, 0, 1], ["Unknown", "No report", "Contact"])
    axes[4].set_ylim(-1.15, 1.15)
    for entry, color in zip(entries, ("purple", "brown")):
        for ax in axes:
            ax.axvline(entry["time_s"], color=color, ls=":", lw=1.2,
                       label=f"{entry['label']} ({entry['time_s']:.2f} s)" if ax is axes[0] else "_nolegend_")
    finish(fig, axes, folder / "curves.png")
    if "slip_speed_fl_m_s" in simple[0]:
        # 新模型显式积分四轮轮速，逐轮对照以免八条曲线挤在同一子图。
        fig, axes = plt.subplots(4, 1, figsize=(10, 9), sharex=True)
        fig.suptitle(label + " | wheel slip speed")
        for ax, wheel in zip(axes, WHEELS):
            for rows, name, color in ((simple, "Python", "tab:blue"), (physical, "Gazebo", "tab:orange")):
                ax.plot(values(rows, "time_s"), values(rows, f"slip_speed_{wheel}_m_s"),
                        label=name, color=color)
            ax.set_ylabel(f"{wheel.upper()} r*omega - v\n(m/s)")
        finish(fig, axes, folder / "wheel_slip.png")


def plot_seed(seed, settings):
    output = ROOT / settings["result_dir"] / f"SAC_seed{seed}_test"
    fig, axes = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
    fig.suptitle(f"Low to high friction | Gazebo | training seed {seed}")
    for name, label in NAMES.items():
        folder = output / name
        rows = read_csv(folder / "timeseries.csv")
        axes[0].plot(np.r_[0, values(rows, "time_s")],
                     np.r_[float(rows[0]["speed_before_m_s"]), values(rows, "speed_m_s")], label=label)
        axes[1].plot(values(rows, "command_time_s"), values(rows, "action"), label=label)
        plot_case(folder, f"Low to high friction | {label} | training seed {seed}")
    axes[0].axhline(settings["target_speed_m_s"], ls="--", color="black", label="Target speed")
    axes[0].set_ylabel("Speed (m/s)")
    axes[1].set_ylabel("Action (+ drive, - brake)")
    finish(fig, axes, output / "comparison.png")
    summary = read_csv(output / "model_metrics.csv")
    fig, axes = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
    fig.suptitle(f"Low to high friction | training seed {seed}")
    for platform, label in (("python", "Python"), ("gazebo", "Gazebo")):
        rows = [next(row for row in summary if row["controller"] == name and row["platform"] == platform)
                for name in NAMES]
        axes[0].plot(range(4), values(rows, "speed_rmse_m_s"), "o-", label=label)
        axes[1].plot(range(4), values(rows, "final_abs_speed_error_m_s"), "o-", label=label)
    axes[0].set_ylabel("Speed RMSE (m/s)")
    axes[1].set_ylabel("Final error (m/s)")
    axes[1].set_xticks(range(4), NAMES.values())
    axes[1].set_xlabel("Controller")
    for ax in axes:
        ax.grid(alpha=.3)
        ax.legend(fontsize=10)
    fig.tight_layout()
    fig.savefig(output / "summary.png", dpi=180)
    plt.close(fig)
    print(f"图片：{output}")


def main(config_path=CONFIG):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.parse_args()
    settings = yaml.safe_load(config_path.read_text())
    for seed in settings["training_seeds"]:
        output = ROOT / settings["result_dir"] / f"SAC_seed{seed}_test"
        required = [output / name / filename for name in NAMES
                    for filename in ("timeseries.csv", "python.csv", "wheel_contact.csv", "friction_entries.json")]
        required.append(output / "model_metrics.csv")
        missing = [path for path in required if not path.is_file()]
        if missing:
            script_name = {"independent_wheels_step1": "test_wheel_step1_mixed_friction.sh",
                           "independent_wheels_step2": "test_wheel_step2_mixed_friction.sh",
                           "independent_wheels_step3": "test_wheel_step3_mixed_friction.sh"}.get(
                               settings.get("python_model"), "test_mixed_friction.sh")
            parser.error(f"测试数据不完整，缺少：{missing[0]}\n"
                         f"请先运行：bash scripts/sim_to_sim/{script_name} --gui")
    plt.rcParams.update({"font.size": 12, "lines.linewidth": 1.8})
    for seed in settings["training_seeds"]:
        plot_seed(seed, settings)


if __name__ == "__main__":
    main()
