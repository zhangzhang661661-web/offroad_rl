"""读取范围外测试CSV绘图，不加载策略或重新运行实验。"""
import csv
import math
import os
import tempfile

from src.simple_vehicle.model import ROOT

RESULT_DIR = ROOT / "results/randomization/out_of_range"
GROUP_NAMES = {"mass": "Mass", "slope": "Slope", "friction": "Friction", "full": "Full"}


def read_csv(path):
    with path.open(newline="") as file:
        return list(csv.DictReader(file))


def plot_test(group, result_dir=RESULT_DIR):
    output = result_dir / group
    summary = read_csv(output / "summary.csv")
    records = read_csv(output / "seed_metrics.csv")
    seeds = sorted({int(r["training_seed"]) for r in records})
    cases = [r for r in summary if r["controller"] == "original_sac"]
    if group == "mass":
        cases.sort(key=lambda case: float(case["mass_ratio"]))
    controllers = [("original_sac", "Original SAC", "tab:blue"),
                   ("randomized_sac", GROUP_NAMES[group]+"-Random SAC", "tab:orange"),
                   ("pid", "PID", "tab:green")]
    final_errors = {}
    traction_fractions = {}
    with tempfile.TemporaryDirectory(prefix="offroad-outrange-plot-") as cache:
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
                    final_errors[(seed, case["case"], name)] = abs(
                        float(rows[-1]["speed_m_s"])-float(rows[-1]["target_speed_m_s"]))
                    if group == "friction":
                        traction_fractions[(seed, case["case"], name)] = sum(
                            float(r["traction_limited_fraction"]) for r in rows)/len(rows)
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

        # 汇总图采用SAC三个训练seed的均值；PID为单次结果。
        lookup = {(r["case"], r["controller"]): dict(r) for r in summary}
        for (case, name), record in lookup.items():
            selected = seeds[:1] if name == "pid" else seeds
            # 先对每个模型的终点误差取绝对值，再求均值，避免正负误差抵消。
            record["mean_final_abs_speed_error_m_s"] = sum(
                final_errors[(seed, case, name)] for seed in selected)/len(selected)
            if group == "friction":
                record["mean_traction_limited_fraction"] = sum(
                    traction_fractions[(seed, case, name)] for seed in selected)/len(selected)
        x = [float(c["mass_ratio"]) for c in cases] if group == "mass" else list(range(len(cases)))
        key, xlabel = {"mass": ("mass_ratio", "Total mass ratio m/m0"),
                       "slope": ("slope_deg", "Slope (deg)"),
                       "friction": ("traction_coefficient", "Traction coefficient"),
                       "full": (None, "Combined condition")}[group]
        labels = [f"{float(c[key]):g}" if key else
                  f"{c['case']}: m/m0={float(c['mass_ratio']):g}\n{float(c['slope_deg']):g} deg, traction={float(c['traction_coefficient']):g}"
                  for c in cases]

        def draw(ax, metric, table, scale=1, linestyle="-", suffix=""):
            for name, label, color in controllers:
                rows = [table[(c["case"], name)] for c in cases]
                means = [float(r["mean_"+metric])*scale if r["mean_"+metric] not in (None, "") else math.nan
                         for r in rows]
                ax.plot(x, means, marker="o", linestyle=linestyle, color=color, label=label+suffix)

        def finish(fig, axes, filename, destination):
            for index, ax in enumerate(axes):
                ax.grid(True, alpha=.3)
                two_columns = ((filename == "summary.png" and index == 0) or
                               (filename == "commands.png" and group == "friction" and index == 1))
                ax.legend(loc="best", fontsize=9, ncol=2 if two_columns else 1)
                lower, upper = ax.get_ylim()
                # 零值曲线不贴住横轴。
                upper = max(upper, 0.1)
                if filename == "summary.png" and index == 1:
                    upper *= 1.2  # 稳定时间曲线上方留白，避免贴住上边框。
                if filename == "commands.png" and group == "friction" and index == 1:
                    upper *= 1.2
                ax.set_ylim(min(lower, -0.08*upper), upper)
            axes[1].set_xticks(x, labels)
            axes[1].set_xlabel(xlabel)
            fig.tight_layout()
            fig.savefig(destination / filename, dpi=150)
            plt.close(fig)

        def plot_summaries(table, destination, seed=None):
            caption = GROUP_NAMES[group]+f" out of range | SAC training seed {seed}"
            fig, axes = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
            draw(axes[0], "speed_rmse_m_s", table, suffix=" RMSE")
            draw(axes[0], "final_abs_speed_error_m_s", table, linestyle="--", suffix=" final error")
            draw(axes[1], "settling_time_s", table)
            axes[0].set_title(caption if seed is not None else
                              GROUP_NAMES[group]+" out of range | SAC: mean; PID: one run")
            axes[0].set_ylabel("Speed error (m/s)")
            axes[1].set_ylabel("Settling time within +/-5% (s)")
            if any(not r["mean_settling_time_s"] for r in table.values()):
                axes[1].text(.5, .02, "Gaps: not all runs settled", transform=axes[1].transAxes,
                             ha="center", va="bottom", fontsize=9)
            finish(fig, axes, "summary.png", destination)

            fig, axes = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
            draw(axes[0], "mean_abs_action", table)
            draw(axes[1], "saturation_fraction", table, scale=100,
                 suffix=" saturation" if group == "friction" else "")
            if group == "friction":
                draw(axes[1], "traction_limited_fraction", table, scale=100,
                     linestyle="--", suffix=" traction limited")
            axes[0].set_title(caption if seed is not None else GROUP_NAMES[group]+" out of range | Command comparison")
            axes[0].set_ylabel("Mean absolute action (dimensionless)")
            axes[1].set_ylabel("Time fraction (%)" if group == "friction" else "Actuator saturation (%)")
            finish(fig, axes, "commands.png", destination)

        plot_summaries(lookup, output)
        # 每个seed使用自身指标，不跨训练seed平均，也不添加标准差。
        for seed in seeds:
            seed_lookup = {
                (r["case"], r["controller"]): {"mean_"+key: r[key] for key in
                  ("speed_rmse_m_s", "settling_time_s", "mean_abs_action", "saturation_fraction")}
                for r in records if int(r["training_seed"]) == seed
            }
            for (case, name), record in seed_lookup.items():
                record["mean_final_abs_speed_error_m_s"] = final_errors[(seed, case, name)]
                if group == "friction":
                    record["mean_traction_limited_fraction"] = traction_fractions[(seed, case, name)]
            plot_summaries(seed_lookup, output / f"SAC_seed{seed}_test", seed)
    print(f"图片：{output}及各SAC_seed编号_test下的summary.png、commands.png；各工况curves.png")
