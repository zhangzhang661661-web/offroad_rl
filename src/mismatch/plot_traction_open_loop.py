"""从固定驱动CSV绘制三档牵引系数对照，不运行车辆模型。"""
import csv
import os
import tempfile

from src.simple_vehicle.model import ROOT

OUTPUT = ROOT / "results/mismatch/traction/open_loop"


def read_csv(path):
    with path.open(newline="") as file:
        return list(csv.DictReader(file))


def main():
    summary = read_csv(OUTPUT / "summary.csv")
    with tempfile.TemporaryDirectory(prefix="offroad-traction-plot-") as cache:
        os.environ["MPLCONFIGDIR"] = cache
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, axes = plt.subplots(3, 1, figsize=(10, 9), sharex=True)
        changes = set()
        for record in summary:
            coefficient = float(record["traction_coefficient"])
            rows = read_csv(OUTPUT / f"traction_{coefficient:g}" / "timeseries.csv")
            times = [float(r["time_s"]) for r in rows]
            commands = [float(r["command_time_s"]) for r in rows]+[times[-1]]
            label = f"Coefficient {coefficient:g}"
            line, = axes[0].plot([commands[0]]+times,
                                 [float(rows[0]["speed_before_m_s"])]+
                                 [float(r["speed_m_s"]) for r in rows], label=label)
            for ax, key in zip(axes[1:], ("mean_acceleration_m_s2", "mean_contact_force_n")):
                values = [float(r[key]) for r in rows]
                ax.step(commands, values+[values[-1]], where="post", color=line.get_color(), label=label)
            changes.update(float(b["command_time_s"]) for a, b in zip(rows, rows[1:])
                           if float(a["drive_per_wheel_nm"]) != float(b["drive_per_wheel_nm"]))
        torque = max(float(r["drive_per_wheel_nm"]) for r in rows)
        axes[0].set_title(f"Fixed drive: {torque:g} N m per wheel")
        axes[0].set_ylabel("Speed (m/s)")
        axes[1].set_ylabel("Acceleration (m/s²)")
        axes[2].set_ylabel("Longitudinal contact force (N)")
        axes[2].set_xlabel("Time (s)")
        axes[2].set_xlim(commands[0], times[-1])
        for ax in axes:
            for time in sorted(changes):
                ax.axvline(time, color="gray", linestyle=":", alpha=.7)
            ax.grid(True, alpha=.3)
            ax.legend(loc="best")
        fig.tight_layout()
        fig.savefig(OUTPUT / "curves.png", dpi=150)
        plt.close(fig)
    print(f"图片：{OUTPUT / 'curves.png'}")


if __name__ == "__main__":
    main()
