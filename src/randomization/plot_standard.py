"""标准工况五类SAC与PID对照，只读取已有测试结果。"""
import csv
import math
import os
import tempfile

from src.simple_vehicle.model import ROOT

OUTPUT = ROOT / "results/randomization/standard"
CONTROLLERS = [("original_sac", "Original SAC", "tab:blue"),
               ("mass_random_sac", "Mass-Random SAC", "tab:orange"),
               ("slope_random_sac", "Slope-Random SAC", "tab:purple"),
               ("friction_random_sac", "Friction-Random SAC", "tab:red"),
               ("full_random_sac", "Full-Random SAC", "tab:brown"),
               ("pid", "PID", "tab:green")]


def read_csv(path):
    with path.open(newline="") as file:
        return list(csv.DictReader(file))


def main(output=OUTPUT, controllers=CONTROLLERS, case_name=None):
    records = read_csv(output / "seed_metrics.csv")
    summary = read_csv(output / "summary.csv")
    seeds = sorted({int(r["training_seed"]) for r in records})
    final_errors = {}
    with tempfile.TemporaryDirectory(prefix="offroad-standard-plot-") as cache:
        os.environ["MPLCONFIGDIR"] = cache
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        def finish(fig, axes, destination, filename, indicators=False):
            for index, ax in enumerate(axes):
                ax.grid(True, alpha=.3)
                ax.legend(loc="best", fontsize=9)
                if indicators:
                    lower, upper = ax.get_ylim()
                    if filename == "commands.png" and index == 0:
                        # 指令均值较小，按数据范围取上限，不再强制放到0.1。
                        upper = max(.01, math.ceil(upper*100)/100)
                    else:
                        upper = max(upper, .1)
                    if filename == "summary.png" and index == 1:
                        upper *= 1.2
                    ax.set_ylim(min(lower, -.08*upper), upper)
            fig.tight_layout()
            fig.savefig(destination / filename, dpi=150)
            plt.close(fig)

        for seed in seeds:
            destination = output / f"SAC_seed{seed}_test"
            fig, axes = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
            for name, label, color in controllers:
                # 新批次复用单工况测试的目录；旧标准实验仍直接读取控制器目录。
                source = destination / case_name if case_name else destination
                rows = read_csv(source / name / "timeseries.csv")
                final_errors[(seed, name)] = abs(
                    float(rows[-1]["speed_m_s"])-float(rows[-1]["target_speed_m_s"]))
                times = [float(r["time_s"]) for r in rows]
                commands = [float(r["command_time_s"]) for r in rows]+[times[-1]]
                if name == "original_sac":
                    targets = [float(r["target_speed_m_s"]) for r in rows]
                    axes[0].step(commands, targets+[targets[-1]], where="post",
                                 linestyle="--", color="black", label="Target speed")
                axes[0].plot([commands[0]]+times, [float(rows[0]["speed_before_m_s"])]+
                             [float(r["speed_m_s"]) for r in rows], color=color, label=label)
                torques = [float(r["drive_per_wheel_nm"])-float(r["brake_per_wheel_nm"]) for r in rows]
                axes[1].step(commands, torques+[torques[-1]], where="post", color=color, label=label)
            axes[0].set_title(f"Standard | SAC training seed {seed}")
            axes[0].set_ylabel("Speed (m/s)")
            axes[1].set_ylabel("Wheel torque command (N m)\n(+ drive, - brake)")
            axes[1].set_xlabel("Time (s)")
            finish(fig, axes, destination, "curves.png")

        for record in summary:
            name = record["controller"]
            selected = seeds[:1] if name == "pid" else seeds
            # 每个模型先取终点误差绝对值，再跨训练seed求均值。
            record["mean_final_abs_speed_error_m_s"] = sum(
                final_errors[(seed, name)] for seed in selected)/len(selected)

        labels = [label.replace("-Random SAC", "-Random\nSAC").replace("Original SAC", "Original\nSAC")
                  for _, label, _ in controllers]
        x = list(range(len(labels)))

        def plot_indicators(table, destination, title):
            indexed = {r["controller"]: r for r in table}
            fields = [("speed_rmse_m_s", "Speed error (m/s)", "Speed RMSE", 1),
                      ("settling_time_s", "Settling time within +/-5% (s)", "Settling time", 1),
                      ("mean_abs_action", "Mean absolute action", "Mean absolute action", 1),
                      ("saturation_fraction", "Actuator saturation (%)", "Actuator saturation", 100)]
            for filename, pair in (("summary.png", fields[:2]), ("commands.png", fields[2:])):
                fig, axes = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
                for ax, (key, ylabel, label, scale) in zip(axes, pair):
                    values = [indexed[name]["mean_"+key] for name, _, _ in controllers]
                    means = [float(v)*scale if v not in (None, "") else math.nan for v in values]
                    ax.plot(x, means, marker="o", color="tab:blue", label=label)
                    if key == "speed_rmse_m_s":
                        errors = [float(indexed[name]["mean_final_abs_speed_error_m_s"])
                                  for name, _, _ in controllers]
                        ax.plot(x, errors, marker="o", linestyle="--", color="tab:orange",
                                label="Final absolute speed error")
                    ax.set_ylabel(ylabel)
                    if key == "settling_time_s" and any(v in (None, "") for v in values):
                        ax.text(.02, .97, "Gaps: not all runs settled", transform=ax.transAxes, va="top", fontsize=9)
                axes[0].set_title(title)
                axes[1].set_xticks(x, labels)
                axes[1].set_xlabel("Controller")
                finish(fig, axes, destination, filename, indicators=True)

        plot_indicators(summary, output, "Standard | SAC: mean; PID: one run")
        for seed in seeds:
            table = [{"controller": r["controller"], **{"mean_"+key: r[key] for key in
                      ("speed_rmse_m_s", "settling_time_s", "mean_abs_action", "saturation_fraction")},
                      "mean_final_abs_speed_error_m_s": final_errors[(seed, r["controller"])]}
                     for r in records if int(r["training_seed"]) == seed]
            plot_indicators(table, output / f"SAC_seed{seed}_test", f"Standard | SAC training seed {seed}")
    print(f"图片：{output}及各seed目录下的curves.png、summary.png、commands.png（总体不额外画曲线）")


if __name__ == "__main__":
    main()
