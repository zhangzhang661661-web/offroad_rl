"""仅读取三档冻结SAC测试CSV，绘制速度、指令和接触力。"""
import csv
import os
import tempfile

from src.simple_vehicle.model import ROOT

OUTPUT = ROOT / "results/mismatch/traction/sac"


def read_csv(path):
    with path.open(newline="") as file:
        return list(csv.DictReader(file))


def main():
    records = read_csv(OUTPUT / "model_metrics.csv")
    summary = read_csv(OUTPUT / "summary.csv")
    seeds = sorted({int(r["training_seed"]) for r in records})
    with tempfile.TemporaryDirectory(prefix="offroad-traction-sac-plot-") as cache:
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
                coefficient = float(record["traction_coefficient"])
                rows = read_csv(OUTPUT / f"SAC_seed{seed}_test" / f"traction_{coefficient:g}" / "timeseries.csv")
                times = [float(r["time_s"]) for r in rows]
                commands = [float(r["command_time_s"]) for r in rows]+[times[-1]]
                if first:
                    targets = [float(r["target_speed_m_s"]) for r in rows]
                    axes[0].step(commands, targets+[targets[-1]], where="post",
                                 linestyle="--", color="black", label="Target speed")
                    first = False
                label = f"Coefficient {coefficient:g}"
                line, = axes[0].plot([commands[0]]+times,
                                     [float(rows[0]["speed_before_m_s"])]+
                                     [float(r["speed_m_s"]) for r in rows], label=label)
                torques = [float(r["drive_per_wheel_nm"])-float(r["brake_per_wheel_nm"]) for r in rows]
                forces = [float(r["mean_contact_force_n"]) for r in rows]
                axes[1].step(commands, torques+[torques[-1]], where="post",
                             color=line.get_color(), label=label)
                axes[2].step(commands, forces+[forces[-1]], where="post",
                             color=line.get_color(), label=label)
            axes[0].set_title(f"Training seed {seed}")
            axes[0].set_ylabel("Speed (m/s)")
            axes[1].set_ylabel("Wheel torque command (N m)\n(+ drive, - brake)")
            axes[2].set_ylabel("Longitudinal contact force (N)")
            axes[2].set_xlabel("Time (s)")
            for ax in axes:
                ax.grid(True, alpha=.3)
                ax.legend(loc="best")
            fig.tight_layout()
            fig.savefig(OUTPUT / f"curves_sac_seed{seed}.png", dpi=150)
            plt.close(fig)
        coefficients = [float(r["traction_coefficient"]) for r in summary]
        fig, axes = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
        axes[0].plot(coefficients, [float(r["mean_speed_rmse_m_s"]) for r in summary], marker="o")
        axes[0].set_ylabel("Whole-run mean RMSE (m/s)")
        for key, label in (("mean_saturation_fraction", "Actuator saturation"),
                           ("mean_traction_limited_fraction", "Traction limited")):
            axes[1].plot(coefficients, [100*float(r[key]) for r in summary], marker="o", label=label)
        axes[1].set_ylabel("Mean time (%)")
        axes[1].legend(loc="best")
        for ax in axes:
            ax.set_ylim(bottom=0)
            ax.grid(True, alpha=.3)
        axes[1].set_ylim(bottom=-0.1*axes[1].get_ylim()[1])
        axes[0].set_ylim(top=max(0.35, 1.15*max(float(r["mean_speed_rmse_m_s"]) for r in summary)))
        axes[1].set_xlabel("Traction coefficient")
        fig.tight_layout()
        fig.savefig(OUTPUT / "summary.png", dpi=150)
        plt.close(fig)
    print(f"图片：{OUTPUT}/curves_sac_seed编号.png、summary.png")


if __name__ == "__main__":
    main()
