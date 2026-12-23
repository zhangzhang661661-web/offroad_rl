"""读取C4测试CSV，每个训练seed画一张Original/专用SAC对照图。"""
import csv
import os
import tempfile

from src.simple_vehicle.model import ROOT

OUTPUT = ROOT / "results/mismatch/c4/test"


def read_csv(path):
    with path.open(newline="") as file:
        return list(csv.DictReader(file))


def main():
    records = read_csv(OUTPUT / "model_metrics.csv")
    summary = read_csv(OUTPUT / "summary.csv")
    seeds = sorted({int(r["training_seed"]) for r in records})
    with tempfile.TemporaryDirectory(prefix="offroad-c4-plot-") as cache:
        os.environ["MPLCONFIGDIR"] = cache
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        for seed in seeds:
            fig, axes = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
            for name, label, color in (("original", "Original SAC", "tab:blue"),
                                       ("specialized", "C4 SAC", "tab:orange")):
                rows = read_csv(OUTPUT / f"SAC_seed{seed}_test" / name / "timeseries.csv")
                times = [float(r["time_s"]) for r in rows]
                commands = [float(r["command_time_s"]) for r in rows]+[times[-1]]
                if name == "original":
                    targets = [float(r["target_speed_m_s"]) for r in rows]
                    axes[0].step(commands, targets+[targets[-1]], where="post",
                                 linestyle="--", color="black", label="Target speed")
                axes[0].plot([commands[0]]+times, [float(rows[0]["speed_before_m_s"])]+
                             [float(r["speed_m_s"]) for r in rows], color=color, label=label)
                torques = [float(r["drive_per_wheel_nm"])-float(r["brake_per_wheel_nm"]) for r in rows]
                axes[1].step(commands, torques+[torques[-1]], where="post", color=color, label=label)
            axes[0].set_title(f"C4 | Training seed {seed}")
            axes[0].set_ylabel("Speed (m/s)")
            axes[1].set_ylabel("Wheel torque command (N m)\n(+ drive, - brake)")
            axes[1].set_xlabel("Time (s)")
            for ax in axes:
                ax.grid(True, alpha=.3)
                ax.legend(loc="best")
            fig.tight_layout()
            fig.savefig(OUTPUT / f"curves_sac_seed{seed}.png", dpi=150)
            plt.close(fig)
        labels = [{"original": "Original SAC", "specialized": "C4 SAC"}[r["controller"]]
                  for r in summary]
        fig, axes = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
        error_fields = (("mean_speed_rmse_m_s", "Mean RMSE"),
                        ("mean_final_abs_speed_error_m_s", "Mean final absolute error"))
        for key, label in error_fields:
            axes[0].plot(labels, [float(r[key]) for r in summary], marker="o", label=label)
        axes[0].set_ylabel("Speed error (m/s)")
        axes[0].legend(loc="best")
        axes[1].plot(labels, [100*float(r["mean_saturation_fraction"]) for r in summary], marker="o")
        axes[1].set_ylabel("Mean saturation (%)")
        for ax in axes:
            ax.set_ylim(bottom=0)
            ax.grid(True, alpha=.3)
        axes[0].set_ylim(top=max(0.35, 1.15*max(float(r[key]) for r in summary for key, _ in error_fields)))
        # 全为0时也让饱和比例的点和线清晰可见。
        upper = max(1.0, axes[1].get_ylim()[1])
        axes[1].set_ylim(-0.1*upper, upper)
        axes[1].set_xlabel("Controller")
        fig.tight_layout()
        fig.savefig(OUTPUT / "summary.png", dpi=150)
        plt.close(fig)
    print(f"图片：{OUTPUT}/curves_sac_seed编号.png、summary.png")


if __name__ == "__main__":
    main()

