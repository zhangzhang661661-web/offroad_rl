"""读取范围内测试CSV绘图，不加载策略或重新运行实验。"""
import csv
import math
import os
import tempfile

from src.simple_vehicle.model import ROOT

RESULT_DIR = ROOT / "results/randomization/in_range"
GROUP_NAMES = {"mass": "Mass", "slope": "Slope", "friction": "Friction", "full": "Full"}


def read_csv(path):
    with path.open(newline="") as file:
        return list(csv.DictReader(file))


def plot_test(group):
    output = RESULT_DIR / group
    summary = read_csv(output / "summary.csv")
    records = read_csv(output / "seed_metrics.csv")
    seeds = sorted({int(r["training_seed"]) for r in records})
    cases = [r for r in summary if r["controller"] == "original_sac"]
    controllers = [("original_sac", "Original SAC", "tab:blue"),
                   ("randomized_sac", GROUP_NAMES[group]+"-Random SAC", "tab:orange"),
                   ("pid", "PID", "tab:green")]
    with tempfile.TemporaryDirectory(prefix="offroad-inrange-plot-") as cache:
        os.environ["MPLCONFIGDIR"] = cache
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        # 每个seed、每个工况单独画速度/扭矩2×1图。
        for seed in seeds:
            for case in cases:
                folder = output / f"SAC_seed{seed}_test" / case["case"]
                fig, axes = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
                for name, label, color in controllers:
                    rows = read_csv(folder / name / "timeseries.csv")
                    times = [float(r["time_s"]) for r in rows]
                    commands = [float(r["command_time_s"]) for r in rows]+[times[-1]]
                    if name == "original_sac":
                        targets = [float(r["target_speed_m_s"]) for r in rows]
                        axes[0].step(commands, targets+[targets[-1]], where="post",
                                     color="black", linestyle="--", label="Target speed")
                    axes[0].plot([commands[0]]+times, [float(rows[0]["speed_before_m_s"])]+
                                 [float(r["speed_m_s"]) for r in rows], color=color, label=label)
                    torques = [float(r["drive_per_wheel_nm"])-float(r["brake_per_wheel_nm"]) for r in rows]
                    axes[1].step(commands, torques+[torques[-1]], where="post", color=color, label=label)
                axes[0].set_title(f"{case['case']} | SAC training seed {seed}")
                axes[0].set_ylabel("Speed (m/s)")
                axes[1].set_ylabel("Wheel torque command (N m)\n(+ drive, - brake)")
                axes[1].set_xlabel("Time (s)")
                for ax in axes:
                    ax.grid(True, alpha=.3)
                    ax.legend(loc="best")
                fig.tight_layout()
                fig.savefig(folder / "curves.png", dpi=150)
                plt.close(fig)

        # 汇总图采用SAC三个训练seed的均值±样本标准差；PID为单次结果。
        lookup = {(r["case"], r["controller"]): r for r in summary}
        x = list(range(len(cases)))
        key, xlabel = {"mass": ("mass_ratio", "Total mass ratio m/m0"),
                       "slope": ("slope_deg", "Slope (deg)"),
                       "friction": ("traction_coefficient", "Traction coefficient"),
                       "full": (None, "Combined condition")}[group]
        labels = [f"{float(c[key]):g}" if key else
                  f"m/m0={float(c['mass_ratio']):g}\n{float(c['slope_deg']):g} deg, traction={float(c['traction_coefficient']):g}"
                  for c in cases]

        def draw(ax, metric, table, scale=1):
            for name, label, color in controllers:
                rows = [table[(c["case"], name)] for c in cases]
                means = [float(r["mean_"+metric])*scale if r["mean_"+metric] else math.nan for r in rows]
                stds = [float(r["std_"+metric])*scale if r.get("std_"+metric) else 0 for r in rows]
                curve = ax.errorbar(x, means, yerr=stds, marker="o", linestyle="-",
                                    color=color, capsize=3, label="_nolegend_")
                # 图例只显示圆点和折线，标准差仍画在实际数据点上。
                curve.lines[0].set_label(label)

        def finish(fig, axes, filename, destination):
            for ax in axes:
                ax.grid(True, alpha=.3)
                ax.legend(loc="best", fontsize=10)
                lower, upper = ax.get_ylim()
                # 零值曲线不贴住横轴，同时保留标准差下界。
                upper = max(upper, 0.1)
                ax.set_ylim(min(lower, -0.08*upper), upper)
            axes[1].set_xticks(x, labels)
            axes[1].set_xlabel(xlabel)
            fig.tight_layout()
            fig.savefig(destination / filename, dpi=150)
            plt.close(fig)

        def plot_summaries(table, destination, seed=None):
            caption = GROUP_NAMES[group]+f" | SAC training seed {seed}"
            fig, axes = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
            draw(axes[0], "speed_rmse_m_s", table)
            draw(axes[1], "settling_time_s", table)
            axes[0].set_title(caption if seed is not None else
                              GROUP_NAMES[group]+" | SAC: mean +/- SD; PID: one run")
            axes[0].set_ylabel("Speed RMSE (m/s)")
            axes[1].set_ylabel("Settling time within +/-5% (s)")
            if any(not r["mean_settling_time_s"] for r in table.values()):
                axes[1].text(.02, .97, "Gaps: not all runs settled", transform=axes[1].transAxes,
                             va="top", fontsize=9)
            finish(fig, axes, "summary.png", destination)

            fig, axes = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
            draw(axes[0], "mean_abs_action", table)
            draw(axes[1], "saturation_fraction", table, scale=100)
            axes[0].set_title(caption if seed is not None else GROUP_NAMES[group]+" | Command comparison")
            axes[0].set_ylabel("Mean absolute action (dimensionless)")
            axes[1].set_ylabel("Actuator saturation (%)")
            finish(fig, axes, "commands.png", destination)

        plot_summaries(lookup, output)
        # 每个seed使用自身指标，不跨训练seed平均，也不添加标准差。
        for seed in seeds:
            seed_lookup = {
                (r["case"], r["controller"]): {"mean_"+key: r[key] for key in
                  ("speed_rmse_m_s", "settling_time_s", "mean_abs_action", "saturation_fraction")}
                for r in records if int(r["training_seed"]) == seed
            }
            plot_summaries(seed_lookup, output / f"SAC_seed{seed}_test", seed)
    print(f"图片：{output}及各SAC_seed编号_test下的summary.png、commands.png；各工况curves.png")
