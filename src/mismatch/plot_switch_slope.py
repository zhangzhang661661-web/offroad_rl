"""仅读取坡道切换CSV，绘制速度、每轮扭矩指令和模型接触力。"""
import csv
import os
import tempfile

from src.simple_vehicle.model import ROOT

OUTPUT = ROOT / "results/mismatch/slope/switch"


def read_csv(path):
    with path.open(newline="") as file:
        return list(csv.DictReader(file))


def main():
    records = read_csv(OUTPUT / "model_metrics.csv")
    summary = read_csv(OUTPUT / "summary.csv")
    seeds = sorted({int(r["training_seed"]) for r in records})
    with tempfile.TemporaryDirectory(prefix="offroad-slope-switch-plot-") as cache:
        os.environ["MPLCONFIGDIR"] = cache
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        for seed in seeds:
            fig, axes = plt.subplots(3, 1, figsize=(10, 9), sharex=True)
            first = True
            changes = set()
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
                line, = axes[0].plot([commands[0]]+times,
                                     [float(rows[0]["speed_before_m_s"])]+
                                     [float(r["speed_m_s"]) for r in rows], label=f"{slope:g} deg")
                # 负值为制动指令幅值，不表示制动扭矩已完整传递到地面。
                torques = [float(r["drive_per_wheel_nm"])-float(r["brake_per_wheel_nm"]) for r in rows]
                forces = [float(r["mean_contact_force_n"]) for r in rows]
                axes[1].step(commands, torques+[torques[-1]], where="post",
                             color=line.get_color(), label=f"{slope:g} deg")
                # 此力是每个控制区间内的平均值，按区间绘制。
                axes[2].step(commands, forces+[forces[-1]], where="post",
                             color=line.get_color(), label=f"{slope:g} deg")
                changes.update(float(b["command_time_s"]) for a, b in zip(rows, rows[1:])
                               if float(a["slope_deg"]) != float(b["slope_deg"]))
            axes[0].set_title(f"Training seed {seed}")
            axes[0].set_ylabel("Speed (m/s)")
            axes[1].set_ylabel("Wheel torque command (N m)\n(+ drive, - brake)")
            axes[2].set_ylabel("Longitudinal contact force (N)")
            axes[2].set_xlabel("Time (s)")
            for ax in axes:
                for time in sorted(changes):
                    ax.axvline(time, color="gray", linestyle=":", alpha=.7)
                ax.grid(True, alpha=.3)
                ax.legend(loc="best")
            fig.tight_layout()
            fig.savefig(OUTPUT / f"curves_sac_seed{seed}.png", dpi=150)
            plt.close(fig)
        slopes = [float(r["slope_deg"]) for r in summary]
        fig, axes = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
        fields = [("mean_speed_rmse_m_s", "Whole-run mean RMSE (m/s)", 1),
                  ("mean_saturation_fraction", "Whole-run mean saturation (%)", 100)]
        for ax, (key, label, scale) in zip(axes, fields):
            ax.plot(slopes, [float(r[key])*scale for r in summary], marker="o")
            ax.set_ylabel(label)
            ax.set_ylim(bottom=0)
            if key == "mean_saturation_fraction":
                ax.set_ylim(bottom=-0.1*ax.get_ylim()[1])
            ax.grid(True, alpha=.3)
        axes[0].set_ylim(top=0.35)
        axes[1].set_xlabel("Slope after transition (deg)")
        fig.tight_layout()
        fig.savefig(OUTPUT / "summary.png", dpi=150)
        plt.close(fig)
    print(f"图片：{OUTPUT}/curves_sac_seed编号.png、summary.png")


if __name__ == "__main__":
    main()
