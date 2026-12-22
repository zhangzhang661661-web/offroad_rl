"""从恒定坡度测试CSV绘制速度/动作及指标，不运行模型。"""
import csv
import os
import tempfile

from src.simple_vehicle.model import ROOT

OUTPUT = ROOT / "results/mismatch/slope/constant"


def read_csv(path):
    with path.open(newline="") as file:
        return list(csv.DictReader(file))


def main():
    records = read_csv(OUTPUT / "model_metrics.csv")
    summary = read_csv(OUTPUT / "summary.csv")
    seeds = sorted({int(r["training_seed"]) for r in records})
    curves_dir = OUTPUT
    curves_dir.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="offroad-slope-plot-") as cache:
        os.environ["MPLCONFIGDIR"] = cache
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        for seed in seeds:
            fig, axes = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
            first = True
            for record in records:
                if int(record["training_seed"]) != seed:
                    continue
                slope = float(record["slope_deg"])
                rows = read_csv(OUTPUT / f"SAC_seed{seed}_test" / f"slope_{slope:g}deg" / "timeseries.csv")
                times = [float(r["time_s"]) for r in rows]
                commands = [float(r["command_time_s"]) for r in rows]+[times[-1]]
                if first:
                    targets = [float(r["target_speed_m_s"]) for r in rows]
                    axes[0].step(commands, targets+[targets[-1]], where="post",
                                 linestyle="--", color="black", label="Target speed")
                    first = False
                line, = axes[0].plot([0.0]+times, [float(rows[0]["speed_before_m_s"])]+
                                     [float(r["speed_m_s"]) for r in rows], label=f"{slope:g} deg")
                actions = [float(r["action"]) for r in rows]
                axes[1].step(commands, actions+[actions[-1]], where="post",
                             color=line.get_color(), label=f"{slope:g} deg")
            axes[0].set_title(f"Training seed {seed}")
            axes[0].set_ylabel("Speed (m/s)")
            axes[1].set_ylabel("Action (+ drive, - brake)")
            axes[1].set_ylim(-1.05, 1.05)
            axes[1].set_xlabel("Time (s)")
            for ax in axes:
                ax.grid(True, alpha=.3)
                ax.legend(loc="best")
            fig.tight_layout()
            fig.savefig(curves_dir / f"curves_sac_seed{seed}.png", dpi=150)
            plt.close(fig)
        slopes = [float(r["slope_deg"]) for r in summary]
        fig, axes = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
        fields = [("mean_speed_rmse_m_s", "Mean RMSE (m/s)", 1),
                  ("mean_saturation_fraction", "Mean saturation (%)", 100)]
        for ax, (key, label, scale) in zip(axes, fields):
            values = [float(r[key])*scale for r in summary]
            ax.plot(slopes, values, marker="o")
            ax.set_ylabel(label)
            ax.set_ylim(bottom=0)
            if key == "mean_saturation_fraction":
                # 给零值曲线留出下边距，避免与底部边框重合。
                ax.set_ylim(bottom=-0.1 * ax.get_ylim()[1])
            ax.grid(True, alpha=.3)
        axes[1].set_xlabel("Slope (deg)")
        fig.tight_layout()
        fig.savefig(OUTPUT / "summary.png", dpi=150)
        plt.close(fig)
    print(f"曲线图：{curves_dir}/curves_sac_seed编号.png；综合图：{OUTPUT / 'summary.png'}")


if __name__ == "__main__":
    main()
