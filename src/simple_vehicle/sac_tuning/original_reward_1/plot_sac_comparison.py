"""读取已有评价CSV，绘制平均曲线和按训练预算分组的原始动作。"""
import csv
import os
from pathlib import Path
import sys
import tempfile

import numpy as np

from ...model import ROOT


def read_csv(path):
    with path.open(newline="") as file:
        return list(csv.DictReader(file))


def plot_comparison(output):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    records = read_csv(output / "model_metrics.csv")
    summary = read_csv(output / "budget_summary.csv")
    budgets = [int(row["budget"]) for row in summary]
    if not budgets or not records:
        raise ValueError("对比结果为空")
    fig, (speed_ax, action_ax) = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
    seed_fig, seed_axes = plt.subplots(len(budgets), 1, figsize=(10, 3*len(budgets)),
                                       sharex=True, squeeze=False)
    reference = None
    colors = ("tab:orange", "tab:green", "tab:red")
    for column, budget in enumerate(budgets):
        group = [row for row in records if int(row["budget"]) == budget]
        if len(group) != int(summary[column]["model_count"]):
            raise ValueError(f"{budget}步的模型数量与汇总表不一致")
        speeds, actions = [], []
        for record in group:
            rows = read_csv(output / record["result_dir"] / "timeseries.csv")
            times = np.array([float(row["time_s"]) for row in rows])
            commands = np.array([float(row["command_time_s"]) for row in rows])
            targets = np.array([float(row["target_speed_m_s"]) for row in rows])
            initial = float(rows[0]["speed_before_m_s"])
            grid = (times, commands, targets, initial)
            if reference is None:
                reference = grid
            elif any(np.shape(a) != np.shape(b) or not np.allclose(a, b, rtol=0, atol=1e-9)
                     for a, b in zip(grid, reference)):
                raise ValueError("时间、初始速度或目标不同，不能直接平均")
            speeds.append([initial]+[float(row["speed_m_s"]) for row in rows])
            actions.append([float(row["action"]) for row in rows])
        speed_array = np.array(speeds)
        speed_times = np.r_[0.0, times]
        speed_mean = speed_array.mean(axis=0)
        color = colors[column % len(colors)]
        label = f"SAC {budget:,}"
        if column == 0:
            speed_ax.step(np.r_[commands, times[-1]], np.r_[targets, targets[-1]],
                          where="post", color="tab:blue", linestyle="--", label="Target speed")
        speed_ax.plot(speed_times, speed_mean, color=color, label=label)

        # 先逐个模型取绝对值，再跨seed求均值，避免正负动作抵消。
        absolute_actions = np.abs(np.array(actions))
        action_mean = absolute_actions.mean(axis=0)
        action_times = np.r_[commands, times[-1]]
        action_ax.step(action_times, np.r_[action_mean, action_mean[-1]], where="post",
                       color=color, label=label)

        # 每种预算单独一个子图，保留各seed原始动作的正负号。
        seed_ax = seed_axes[column, 0]
        for index, (record, action) in enumerate(zip(group, actions)):
            seed_ax.step(action_times, np.r_[action, action[-1]], where="post",
                         color=plt.get_cmap("tab10")(index % 10), linewidth=1, alpha=.8,
                         label=f"Seed {record['training_seed']}")
        seed_ax.set_title(f"SAC {budget:,} steps")
        seed_ax.set_ylabel("Action (-)")
        seed_ax.set_ylim(-1.05, 1.05)
        seed_ax.grid(True, alpha=.3)

    speed_ax.set_ylabel("Speed (m/s)")
    action_ax.set_ylabel("Mean |action| (-)")
    action_ax.set_ylim(-.02, 1.02)
    action_ax.set_xlabel("Time (s)")
    for ax in (speed_ax, action_ax):
        ax.grid(True, alpha=.3)
    speed_ax.legend(loc="lower right")
    action_ax.legend(loc="upper right")
    fig.tight_layout()
    fig.savefig(output / "curves.png", dpi=150)
    plt.close(fig)
    print(f"图片：{output / 'curves.png'}", flush=True)

    seed_axes[-1, 0].set_xlabel("Time (s)")
    handles, labels = seed_axes[0, 0].get_legend_handles_labels()
    seed_fig.legend(handles, labels, loc="lower center", ncol=min(10, len(labels)), fontsize=8)
    seed_fig.tight_layout(rect=(0, .035, 1, 1))
    seed_fig.savefig(output / "actions_by_seed.png", dpi=150)
    plt.close(seed_fig)
    print(f"图片：{output / 'actions_by_seed.png'}", flush=True)


def main():
    if len(sys.argv) > 2:
        raise SystemExit("用法：scripts/simple_vehicle/sac_tuning/original_reward_1/plot.sh [评价结果目录]")
    if len(sys.argv) == 2:
        output = Path(sys.argv[1]).expanduser()
        if not output.is_absolute():
            output = ROOT / output
    else:
        completed = sorted((ROOT / "results/simple_vehicle/sac_tuning/original_reward_1/test/fixed_3m").glob("*/budget_summary.csv"))
        if not completed:
            raise FileNotFoundError("没有完整的评价结果，请先运行compare_sac.sh")
        output = completed[-1].parent
    with tempfile.TemporaryDirectory(prefix="offroad-sac-comparison-plot-") as cache:
        os.environ["MPLCONFIGDIR"] = cache
        plot_comparison(output)


if __name__ == "__main__":
    main()
