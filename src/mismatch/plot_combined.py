"""读取组合工况CSV绘图，不运行车辆或SAC。"""
import csv
import os
import tempfile

from src.simple_vehicle.model import ROOT

OUTPUT = ROOT / "results/mismatch/combined"


def read_csv(path):
    with path.open(newline="") as file:
        return list(csv.DictReader(file))


def main():
    records = read_csv(OUTPUT / "model_metrics.csv")
    summary = read_csv(OUTPUT / "summary.csv")
    seeds = sorted({int(r["training_seed"]) for r in records})
    with tempfile.TemporaryDirectory(prefix="offroad-combined-plot-") as cache:
        os.environ["MPLCONFIGDIR"] = cache
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        for seed in seeds:
            fig, axes = plt.subplots(3, 1, figsize=(10, 9), sharex=True)
            first = True
            for record in records:
                if int(record["training_seed"]) != seed:
                    continue
                name = record["case"]
                rows = read_csv(OUTPUT / f"SAC_seed{seed}_test" / name / "timeseries.csv")
                times = [float(r["time_s"]) for r in rows]
                commands = [float(r["command_time_s"]) for r in rows]+[times[-1]]
                if first:
                    targets = [float(r["target_speed_m_s"]) for r in rows]
                    axes[0].step(commands, targets+[targets[-1]], where="post",
                                 linestyle="--", color="black", label="Target speed")
                    first = False
                line, = axes[0].plot([commands[0]]+times,
                                     [float(rows[0]["speed_before_m_s"])]+
                                     [float(r["speed_m_s"]) for r in rows], label=name)
                torques = [float(r["drive_per_wheel_nm"])-float(r["brake_per_wheel_nm"]) for r in rows]
                forces = [float(r["mean_contact_force_n"]) for r in rows]
                for ax, values in zip(axes[1:], (torques, forces)):
                    ax.step(commands, values+[values[-1]], where="post", color=line.get_color(), label=name)
            axes[0].set_title(f"Training seed {seed}")
            axes[0].set_ylabel("Speed (m/s)")
            axes[1].set_ylabel("Wheel torque command (N m)\n(+ drive, - brake)")
            axes[2].set_ylabel("Longitudinal contact force (N)")
            axes[2].set_xlabel("Time (s)")
            for ax in axes:
                ax.grid(True, alpha=.3)
                ax.legend(loc="best", ncol=2)
            fig.tight_layout()
            fig.savefig(OUTPUT / f"curves_sac_seed{seed}.png", dpi=150)
            plt.close(fig)
        names = [r["case"] for r in summary]
        fig, axes = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
        rmse = [float(r["mean_speed_rmse_m_s"]) for r in summary]
        axes[0].plot(names, rmse, marker="o")
        axes[0].set_ylabel("Whole-run mean RMSE (m/s)")
        axes[0].set_ylim(0, max(0.35, 1.15*max(rmse)))
        for key, label in (("mean_saturation_fraction", "Actuator saturation"),
                           ("mean_traction_limited_fraction", "Traction limited")):
            axes[1].plot(names, [float(r[key])*100 for r in summary], marker="o", label=label)
        axes[1].set_ylabel("Mean time (%)")
        axes[1].set_ylim(bottom=0)
        axes[1].set_ylim(bottom=-.1*axes[1].get_ylim()[1])
        axes[1].set_xlabel("Combined condition")
        axes[1].legend(loc="best")
        for ax in axes:
            ax.grid(True, alpha=.3)
        fig.tight_layout()
        fig.savefig(OUTPUT / "summary.png", dpi=150)
        plt.close(fig)
    print(f"图片：{OUTPUT}/curves_sac_seed编号.png、summary.png")


if __name__ == "__main__":
    main()
