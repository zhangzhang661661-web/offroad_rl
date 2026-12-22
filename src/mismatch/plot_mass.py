"""仅读取质量失配CSV，每个训练seed画五档质量的速度和动作。"""
import csv
import json
import os
import statistics
import tempfile

from src.simple_vehicle.model import ROOT
from src.simple_vehicle.comparison_tools import write_csv
from .metrics import response_metrics

OUTPUT = ROOT / "results/mismatch/mass"


def read_csv(path):
    with path.open(newline="") as file:
        return list(csv.DictReader(file))


def main():
    records = read_csv(OUTPUT / "model_metrics.csv")
    summary = read_csv(OUTPUT / "summary.csv")
    seeds = sorted({int(r["training_seed"]) for r in records})
    # 从历史日志读取当时的容差，已有CSV也可直接补算，不重跑策略。
    metadata, _ = json.JSONDecoder().raw_decode((OUTPUT / "run.log").read_text())
    tolerance = metadata["settings"]["success_tolerance_percent"]
    responses = []
    with tempfile.TemporaryDirectory(prefix="offroad-mass-plot-") as cache:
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
                ratio = float(record["mass_ratio"])
                rows = read_csv(OUTPUT / f"SAC_seed{seed}_test" / f"mass_{ratio:.2f}" / "timeseries.csv")
                responses.append({"training_seed": seed, "mass_ratio": ratio,
                                  **response_metrics(rows, tolerance)})
                times = [float(r["time_s"]) for r in rows]
                commands = [float(r["command_time_s"]) for r in rows]+[times[-1]]
                if first:
                    targets = [float(r["target_speed_m_s"]) for r in rows]
                    axes[0].step(commands, targets+[targets[-1]], where="post",
                                 linestyle="--", color="tab:blue", label="Target speed")
                    first = False
                label = f"m/m0 = {ratio:.2f}"
                line, = axes[0].plot([0.0]+times, [float(rows[0]["speed_before_m_s"])]+
                                     [float(r["speed_m_s"]) for r in rows], label=label)
                actions = [float(r["action"]) for r in rows]
                axes[1].step(commands, actions+[actions[-1]], where="post", color=line.get_color(), label=label)
            axes[0].set_title(f"Training seed {seed}")
            axes[0].set_ylabel("Speed (m/s)")
            axes[1].set_ylabel("Action (+ drive, - brake)")
            axes[1].set_ylim(-1.05, 1.05)
            axes[1].set_xlabel("Time (s)")
            for ax in axes:
                ax.grid(True, alpha=.3)
                ax.legend(loc="best")
            fig.tight_layout()
            fig.savefig(OUTPUT / f"SAC_seed{seed}_test" / "curves.png", dpi=150)
            plt.close(fig)
        fig, axes = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
        ratios = [float(r["mass_ratio"]) for r in summary]
        axes[0].plot(ratios, [float(r["mean_speed_rmse_m_s"]) for r in summary], marker="o")
        axes[1].plot(ratios, [100*float(r["mean_saturation_fraction"]) for r in summary], marker="o")
        axes[0].set_ylabel("Mean RMSE (m/s)")
        axes[1].set_ylabel("Mean saturation (%)")
        axes[1].set_xlabel("Total mass ratio m/m0")
        for ax in axes:
            ax.grid(True, alpha=.3)
        fig.tight_layout()
        fig.savefig(OUTPUT / "summary.png", dpi=150)
        plt.close(fig)
        response_summary = []
        for ratio in ratios:
            selected = [r for r in responses if r["mass_ratio"] == ratio]
            settled = [r["settling_time_s"] for r in selected if r["settling_time_s"] is not None]
            response_summary.append({"mass_ratio": ratio,
                                     "mean_overshoot_m_s": statistics.mean(r["overshoot_m_s"] for r in selected),
                                     "mean_settling_time_s": statistics.mean(settled) if len(settled) == len(selected) else None,
                                     "settled_models": len(settled), "model_count": len(selected)})
        write_csv(OUTPUT / "response_metrics.csv", responses)
        write_csv(OUTPUT / "response_summary.csv", response_summary)
        fig, axes = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
        axes[0].plot(ratios, [r["mean_overshoot_m_s"] for r in response_summary], marker="o")
        axes[1].plot(ratios, [r["mean_settling_time_s"] for r in response_summary], marker="o")
        axes[0].set_ylabel("Mean overshoot (m/s)")
        axes[1].set_ylabel("Mean settling time (s)")
        axes[1].set_title(f"Settling band: +/-{tolerance:g}%")
        axes[1].set_xlabel("Total mass ratio m/m0")
        for ax in axes:
            ax.set_ylim(bottom=0)
            ax.grid(True, alpha=.3)
        fig.tight_layout()
        fig.savefig(OUTPUT / "response.png", dpi=150)
        plt.close(fig)
    print(f"图片：{OUTPUT}/SAC_seed编号_test/curves.png、summary.png、response.png")
    if any(r["settled_models"] < r["model_count"] for r in response_summary):
        print("部分模型在记录内未稳定，对应平均稳定时间留空；详见response_summary.csv。")


if __name__ == "__main__":
    main()
