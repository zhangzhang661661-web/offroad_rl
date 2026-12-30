#!/usr/bin/python3
"""读取已有CSV，画撤驱动响应及前后轮差异，不启动仿真。"""
import os
import statistics
import tempfile
from pathlib import Path

from plot_tools import read_case, friction_entries

ROOT = Path(__file__).resolve().parents[3]
RESULTS = ROOT / "results/longitudinal_control/mixed_friction"
WHEELS = ("fl", "fr", "rl", "rr")


def main():
    fixed, fixed_config = read_case(RESULTS / "traction_test/low")
    mixed, mixed_config = read_case(RESULTS / "open_loop/mixed")
    entries = friction_entries(mixed, mixed_config["vehicle"],
                               mixed_config["road_x0_x1_mu"])
    with tempfile.TemporaryDirectory(prefix="offroad-plot-") as cache:
        os.environ["MPLCONFIGDIR"] = cache
        os.environ["PATH"] = "/usr/bin:/bin:" + os.environ.get("PATH", "")
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        fig, axes = plt.subplots(3, 2, figsize=(9, 6), sharex="col")
        for column, rows, config in ((0, fixed, fixed_config),
                                      (1, mixed, mixed_config)):
            times = [row["time_s"] for row in rows]
            radius = config["vehicle"]["wheel_radius"]
            axes[0, column].step(times, [r["fl_drive_command_nm"] for r in rows],
                                  where="post", color="tab:blue")
            axes[1, column].plot(times, [r["actual_speed_m_s"] for r in rows],
                                  color="tab:orange")
            if column == 0:
                difference = [statistics.mean(abs(radius*r[w+"_omega_rad_s"]
                                                   - r["actual_speed_m_s"])
                                               for w in WHEELS) for r in rows]
                axes[2, column].plot(times, difference, color="tab:green")
                axes[2, column].set_ylabel("Mean |rω − v| (m/s)")
                events = [("Drive off", 3.0, "black", "--")]
            else:
                for wheel, style, color in zip(WHEELS, ("-", "--", "-.", ":"),
                                               ("tab:blue", "tab:orange", "tab:green", "tab:red")):
                    axes[2, column].plot(times, [radius*r[wheel+"_omega_rad_s"]
                                                  - r["actual_speed_m_s"] for r in rows],
                                          linestyle=style, color=color, label=wheel.upper())
                axes[2, column].set_ylabel("rω − v (m/s)")
                axes[2, column].legend(loc="upper left", fontsize=8, ncol=2)
                events = [(label.split()[0], time, color, ":")
                          for (label, time), color in zip(entries, ("purple", "brown"))]
                events.append(("Drive off", 9.0, "black", "--"))
            for label, time, color, style in events:
                for row in range(3):
                    axes[row, column].axvline(time, color=color, linestyle=style,
                                               linewidth=1, label=label if row == 0 else "_nolegend_")
            axes[0, column].legend(loc="upper right", fontsize=7)
            axes[0, column].set_ylabel("Drive / wheel (N m)")
            axes[1, column].set_ylabel("Speed (m/s)")
            axes[2, column].set_xlabel("Simulation time (s)")
        axes[0, 0].set_title("(a) Low-friction fixed drive")
        axes[0, 1].set_title("(b) High-to-low friction: axle difference")
        axes[2, 0].set_xlim(0, 4)
        # 右列只放大过界及撤驱动附近；直接画原始样本，不平滑或补值。
        axes[2, 1].set_xlim(7.6, 9.2)
        axes[2, 1].set_xticks([7.6, 8.0, 8.4, 8.8, 9.2])
        for ax in axes.flat:
            ax.grid(True, alpha=0.3)
        fig.tight_layout()
        output = RESULTS / "diagnostics.png"
        fig.savefig(output, dpi=300)
        plt.close(fig)
    for label, time in entries:
        print(f"{label}: {time:.3f} s")
    print(f"图片：{output}")


if __name__ == "__main__":
    main()
