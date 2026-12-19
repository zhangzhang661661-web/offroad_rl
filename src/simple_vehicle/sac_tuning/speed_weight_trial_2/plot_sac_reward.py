"""读取奖励对照的CSV绘图，每个seed和训练步数单独一张速度/动作图。"""
import csv
import os
from pathlib import Path
import sys
import tempfile

import numpy as np

from ...model import ROOT
from ..original_reward_1.plot_sac_training import plot_training_curve
from .train_sac_reward import prepare_experiment, reward_paths


def read_csv(path):
    with path.open(newline="") as file:
        return list(csv.DictReader(file))


def plot_test(output):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    records = read_csv(output / "model_metrics.csv")
    pairs = sorted({(int(row["budget"]), int(row["training_seed"])) for row in records})
    for budget, seed in pairs:
        fig, axes = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
        reference = None
        for group, color, label in (("original", "tab:orange", "Original reward"),
                                    ("adjusted", "tab:green", "Adjusted reward")):
            record, = [row for row in records if row["group"] == group
                       and int(row["budget"]) == budget and int(row["training_seed"]) == seed]
            rows = read_csv(output / record["result_dir"] / "timeseries.csv")
            times = np.array([float(row["time_s"]) for row in rows])
            commands = np.array([float(row["command_time_s"]) for row in rows])
            target = np.array([float(row["target_speed_m_s"]) for row in rows])
            initial = float(rows[0]["speed_before_m_s"])
            if reference is None:
                reference = (times, commands, target, initial)
                axes[0].plot(np.r_[0, times], np.r_[target[0], target], "--",
                             color="tab:blue", label="Target speed")
            elif any(np.shape(a) != np.shape(b) or not np.allclose(a, b, rtol=0, atol=1e-9)
                     for a, b in zip(reference, (times, commands, target, initial))):
                raise ValueError("新旧测试时间、目标或初始条件不一致")
            axes[0].plot(np.r_[0, times], [initial]+[float(row["speed_m_s"]) for row in rows],
                         color=color, label=label)
            actions = [float(row["action"]) for row in rows]
            axes[1].step(np.r_[commands, times[-1]], actions+[actions[-1]], where="post",
                         color=color, label=label)
        axes[0].set_title(f"SAC {budget:,} steps | Seed {seed}")
        axes[0].set_ylabel("Speed (m/s)")
        axes[1].set_ylabel("Action (+ drive, - brake)")
        axes[1].set_ylim(-1.05, 1.05)
        axes[1].set_xlabel("Time (s)")
        for ax in axes:
            ax.grid(True, alpha=.3)
            ax.legend()
        fig.tight_layout()
        fig.savefig(output / f"curves_{budget}_seed_{seed}.png", dpi=150)
        plt.close(fig)


def main():
    if len(sys.argv) > 2:
        raise SystemExit("用法：scripts/simple_vehicle/sac_tuning/speed_weight_trial_2/plot.sh [测试结果目录]")
    plan, _, _ = prepare_experiment()
    results = ROOT / "results/simple_vehicle/sac_tuning/speed_weight_trial_2"
    with tempfile.TemporaryDirectory(prefix="offroad-reward-plot-") as cache:
        os.environ["MPLCONFIGDIR"] = cache
        for budget in plan["budgets"]:
            for seed in plan["seeds"]:
                _, train, _ = reward_paths("fixed_3m", seed, budget)
                plot_training_curve(train / "episodes.monitor.csv", budget)
        if len(sys.argv) == 2:
            output = Path(sys.argv[1]).expanduser().resolve()
        else:
            output = results / "test"
            if not (output / "budget_summary.csv").is_file():
                print("训练曲线已生成；运行test_sac_reward.sh后，再绘制新旧对照图。")
                return
        plot_test(output)
        print(f"对照图片：{output}")


if __name__ == "__main__":
    main()
