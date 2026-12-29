"""读取牵引标定CSV，绘制接触力、力比及四轮轮速差。"""
import argparse
import csv

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import yaml

from src.simple_vehicle.model import ROOT

CONFIG = ROOT / "configs/sim_to_sim/traction_calibration.yaml"


def plot_slip(output, settings, mu):
    """所选车轮各一行；阴影为打滑判定的测量窗口。"""
    wheels = ("fl", "fr", "rl", "rr")
    fig, axes = plt.subplots(len(wheels), 1, figsize=(10, 2.5 * len(wheels) + 2),
                             sharex=True, squeeze=False)
    axes = axes[:, 0]
    for torque in settings["drive_per_wheel_nm"]:
        path = output / f"mu_{mu:g}" / f"torque_{torque:g}nm" / "timeseries.csv"
        with path.open() as file:
            samples = list(csv.DictReader(file))
        time = [float(r["time_s"]) for r in samples]
        for wheel, axis in zip(wheels, axes):
            axis.plot(time, [float(r[f"slip_speed_{wheel}_m_s"]) for r in samples],
                      label=f"{torque:g} N m / wheel")
    for wheel, axis in zip(wheels, axes):
        axis.axhline(settings["slip_speed_threshold_m_s"], color="black", ls="--", lw=1,
                     label=f"Spin threshold ({settings['slip_speed_threshold_m_s']:g} m/s)")
        axis.axvspan(settings["measure_start_s"], settings["measure_end_s"], color="gray", alpha=.12)
        axis.set_ylabel(f"{wheel.upper()}\nr omega - v (m/s)")
        axis.grid(alpha=.3)
    axes[-1].set_xlabel("Simulation time (s)")
    fig.suptitle(f"Gazebo wheel slip speed | SDF mu = {mu:g}")
    fig.legend(*axes[0].get_legend_handles_labels(), loc="upper center", bbox_to_anchor=(.5, .94), ncol=4)
    fig.tight_layout(rect=(0, 0, 1, .88))
    path = output / f"wheel_slip_mu_{mu:g}.png"
    fig.savefig(path, dpi=180)
    plt.close(fig)
    print(f"图片：{path}")


def main():
    argparse.ArgumentParser(description=__doc__).parse_args()
    settings = yaml.safe_load(CONFIG.read_text())
    output = ROOT / settings["result_dir"]
    with (output / "summary.csv").open() as file:
        rows = list(csv.DictReader(file))
    plt.rcParams.update({"font.size": 12, "lines.linewidth": 1.8})
    for mu in settings["surface_mu"]:
        fig, axes = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
        fig.suptitle(f"Gazebo traction calibration | SDF mu = {mu:g}")
        for wheel, style in zip(("fl", "fr", "rl", "rr"), ("-", "--", "-.", ":")):
            selected = sorted((r for r in rows if float(r["surface_mu"]) == mu and r["wheel"] == wheel),
                              key=lambda r: float(r["drive_per_wheel_nm"]))
            if len(selected) != len(settings["drive_per_wheel_nm"]):
                raise ValueError(f"mu={mu:g}的{wheel}标定数据不完整")
            x = [float(r["drive_per_wheel_nm"]) for r in selected]
            axes[0].plot(x, [float(r["mean_fx_n"]) for r in selected], marker="o", ls=style, label=wheel.upper())
            axes[1].plot(x, [float(r["force_ratio"]) for r in selected], marker="o", ls=style, label=wheel.upper())
        axes[0].set_ylabel("Longitudinal force (N / wheel)")
        axes[1].set_ylabel("Measured Fx / N")
        axes[1].set_xlabel("Drive torque (N m / wheel)")
        for axis in axes:
            axis.grid(alpha=.3)
            axis.legend(loc="best")
        fig.tight_layout()
        path = output / f"calibration_mu_{mu:g}.png"
        fig.savefig(path, dpi=180)
        plt.close(fig)
        print(f"图片：{path}")
        plot_slip(output, settings, mu)


if __name__ == "__main__":
    main()
