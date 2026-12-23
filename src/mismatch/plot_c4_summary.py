"""汇总已有C4结果：三张逐seed对照图及一张控制器指标图。"""
import csv
import os
import tempfile

from src.simple_vehicle.model import ROOT

DATA = ROOT / "results/mismatch/c4"
OUTPUT = DATA / "summary"


def read_csv(path):
    with path.open(newline="") as file:
        return list(csv.DictReader(file))


def main():
    records = read_csv(DATA / "test/model_metrics.csv")
    seeds = sorted({int(r["training_seed"]) for r in records})
    sac_metrics = {r["controller"]: r for r in read_csv(DATA / "test/summary.csv")}
    baselines = []
    for ki, folder, colors in ((0.3, "baselines_ki_0.3", ("tab:purple", "tab:brown")),
                               (0.1, "baselines", ("tab:green", "tab:red"))):
        metrics = {r["controller"]: r for r in read_csv(DATA / folder / "summary.csv")}
        for name, color in zip(("pi", "pid"), colors):
            rows = read_csv(DATA / folder / name / "timeseries.csv")
            baselines.append((f"{name.upper()} (ki={ki})", color,
                              "-" if name == "pi" else "--", rows, metrics[name]))
    OUTPUT.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="offroad-c4-summary-plot-") as cache:
        os.environ["MPLCONFIGDIR"] = cache
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        for seed in seeds:
            fig, axes = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
            series = [
                ("Original SAC", "tab:blue", "-",
                 read_csv(DATA / f"test/SAC_seed{seed}_test/original/timeseries.csv")),
                ("C4 SAC", "tab:orange", "-",
                 read_csv(DATA / f"test/SAC_seed{seed}_test/specialized/timeseries.csv")),
            ]
            series.extend((label, color, style, rows) for label, color, style, rows, _ in baselines)
            reference = series[0][3]
            commands = [float(r["command_time_s"]) for r in reference]+[float(reference[-1]["time_s"])]
            targets = [float(r["target_speed_m_s"]) for r in reference]
            axes[0].step(commands, targets+[targets[-1]], where="post",
                         linestyle="--", color="black", label="Target speed")
            for label, color, style, rows in series:
                times = [float(r["time_s"]) for r in rows]
                commands = [float(r["command_time_s"]) for r in rows]+[times[-1]]
                axes[0].plot([commands[0]]+times, [float(rows[0]["speed_before_m_s"])]+
                             [float(r["speed_m_s"]) for r in rows],
                             color=color, linestyle=style, label=label)
                torques = [float(r["drive_per_wheel_nm"])-float(r["brake_per_wheel_nm"]) for r in rows]
                axes[1].step(commands, torques+[torques[-1]], where="post",
                             color=color, linestyle=style, label=label)
            axes[0].set_title(f"C4 | SAC training seed {seed}")
            axes[0].set_ylabel("Speed (m/s)")
            axes[1].set_ylabel("Wheel torque command (N m)\n(+ drive, - brake)")
            axes[1].set_xlabel("Time (s)")
            for ax in axes:
                ax.grid(True, alpha=.3)
                ax.legend(loc="best", fontsize=9)
            fig.tight_layout()
            fig.savefig(OUTPUT / f"curves_sac_seed{seed}.png", dpi=150)
            plt.close(fig)

        # SAC采用三个训练seed的均值；两档ki的PI/PID分别采用各自单次测试结果。
        controllers = [("Original SAC", sac_metrics["original"], "mean_"),
                       ("C4 SAC", sac_metrics["specialized"], "mean_")]
        controllers.extend((label, metrics, "") for label, _, _, _, metrics in baselines)
        labels = [label.replace(" (", "\n(") for label, _, _ in controllers]
        fig, axes = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
        fields = [(0, "speed_rmse_m_s", "Speed RMSE", 1),
                  (0, "final_abs_speed_error_m_s", "Final absolute speed error", 1),
                  (1, "saturation_fraction", "Actuator saturation", 100),
                  (1, "traction_limited_fraction", "Traction limited", 100)]
        for panel, key, label, scale in fields:
            values = [scale*float(row[prefix+key]) for _, row, prefix in controllers]
            axes[panel].plot(labels, values, marker="o", label=label)
        axes[0].set_title("C4 | Controller comparison")
        axes[0].set_ylabel("Speed error (m/s)")
        axes[1].set_ylabel("Time fraction (%)")
        axes[1].set_xlabel("Controller")
        for ax in axes:
            # 在零值下方留白，使零线和接近零的误差点不贴住横轴。
            upper = max(0.1, ax.get_ylim()[1])
            ax.set_ylim(-0.08*upper, upper)
            ax.grid(True, alpha=.3)
            ax.legend(loc="best")
        fig.tight_layout()
        fig.savefig(OUTPUT / "summary.png", dpi=150)
        plt.close(fig)
    print(f"图片：{OUTPUT}/curves_sac_seed编号.png、summary.png")


if __name__ == "__main__":
    main()
