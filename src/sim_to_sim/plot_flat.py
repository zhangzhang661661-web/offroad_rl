"""只读取平地测试CSV绘图，不运行Gazebo或修改原始数据。"""
import argparse
import csv

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import yaml

from src.simple_vehicle.model import ROOT

OUTPUT = ROOT / "results/sim_to_sim/flat"
NAMES = {"pi": "PI", "pid": "PID", "original_sac": "Original SAC", "full_random_sac": "Full-Random SAC"}


def read_csv(path):
    with path.open() as file:
        return list(csv.DictReader(file))


def values(rows, key):
    return np.array([float(r[key]) for r in rows])


def finish(fig, axes, path):
    for ax in axes:
        ax.grid(alpha=.3)
        ax.legend(fontsize=10)
    axes[-1].set_xlabel("Time (s)")
    fig.tight_layout()
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=180)
    plt.close(fig)


def plot_case(folder, label):
    physical, simple = read_csv(folder / "timeseries.csv"), read_csv(folder / "python.csv")
    fig, axes = plt.subplots(4, 1, figsize=(10, 11), sharex=True)
    fig.suptitle(label)
    for rows, name, color in ((simple, "Python", "tab:blue"), (physical, "Gazebo", "tab:orange")):
        times = np.r_[0, values(rows, "time_s")]
        speeds = np.r_[float(rows[0]["speed_before_m_s"]), values(rows, "speed_m_s")]
        axes[0].plot(times, speeds, label=name, color=color)
        axes[1].plot(values(rows, "command_time_s"), values(rows, "action"), label=name, color=color)
    axes[0].axhline(float(physical[0]["target_speed_m_s"]), ls="--", color="black", label="Target speed")
    axes[0].set_ylabel("Speed (m/s)")
    axes[1].set_ylabel("Action (+ drive, - brake)")
    axes[2].plot(values(physical, "time_s"), np.degrees(values(physical, "pitch_rad")), label="Gazebo pitch")
    axes[2].set_ylabel("Pitch (deg)")
    contact_path = folder / "wheel_contact.csv"
    contact_rows = read_csv(contact_path) if contact_path.is_file() else physical
    for wheel, style in zip(("fl", "fr", "rl", "rr"), ("-", "--", "-.", ":")):
        contact = [float(r["contact_"+wheel]) if r["contact_"+wheel] else np.nan for r in contact_rows]
        axes[3].step(values(contact_rows, "time_s"), contact,
                     where="post", ls=style, label=wheel.upper())
    axes[3].set_yticks([-1, 0, 1], ["Unknown", "No report", "Contact"])
    axes[3].set_ylim(-1.15, 1.15)
    axes[3].set_ylabel("Wheel contact")
    finish(fig, axes, folder / "curves.png")


def plot_seed(seed, settings, output=None, scene_label="Flat"):
    output = OUTPUT / f"SAC_seed{seed}_test" if output is None else output
    fig, axes = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
    fig.suptitle(f"{scene_label} | Gazebo | training seed {seed}")
    for name in NAMES:
        folder = output / name
        rows = read_csv(folder / "timeseries.csv")
        axes[0].plot(np.r_[0, values(rows, "time_s")],
                     np.r_[float(rows[0]["speed_before_m_s"]), values(rows, "speed_m_s")], label=NAMES[name])
        axes[1].plot(values(rows, "command_time_s"), values(rows, "action"), label=NAMES[name])
        plot_case(folder, f"{scene_label} | {NAMES[name]} | training seed {seed}")
    axes[0].axhline(settings["target_speed_m_s"], ls="--", color="black", label="Target speed")
    axes[0].set_ylabel("Speed (m/s)")
    axes[1].set_ylabel("Action (+ drive, - brake)")
    finish(fig, axes, output / "comparison.png")
    summary = read_csv(output / "model_metrics.csv")
    fig, axes = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
    for platform, label in (("python", "Python"), ("gazebo", "Gazebo")):
        rows = [next(r for r in summary if r["controller"] == name and r["platform"] == platform) for name in NAMES]
        axes[0].plot(range(4), values(rows, "speed_rmse_m_s"), "o-", label=label)
        axes[1].plot(range(4), values(rows, "final_abs_speed_error_m_s"), "o-", label=label)
    axes[0].set_ylabel("Speed RMSE (m/s)")
    axes[1].set_ylabel("Final error (m/s)")
    axes[1].set_xticks(range(4), NAMES.values())
    for ax in axes:
        ax.grid(alpha=.3)
        ax.legend()
    axes[1].set_xlabel("Controller")
    fig.suptitle(f"{scene_label} | training seed {seed}")
    fig.tight_layout()
    fig.savefig(output / "summary.png", dpi=180)
    plt.close(fig)
    print(f"图片：{output}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.parse_args()
    settings = yaml.safe_load((ROOT / "configs/sim_to_sim/flat.yaml").read_text())
    for seed in settings["training_seeds"]:
        output = OUTPUT / f"SAC_seed{seed}_test"
        required = [output / name / filename for name in NAMES
                    for filename in ("timeseries.csv", "python.csv")]+[output / "model_metrics.csv"]
        missing = [path for path in required if not path.is_file()]
        if missing:
            parser.error(f"seed {seed}的测试数据不完整，缺少：{missing[0]}\n"
                         "请先完成测试：bash scripts/sim_to_sim/test_flat.sh --gui")
    plt.rcParams.update({"font.size": 12, "lines.linewidth": 1.8})
    for seed in settings["training_seeds"]:
        plot_seed(seed, settings)


if __name__ == "__main__":
    main()
