"""读取CSV，绘制六组汇总、各seed原始动作和单模型对照图。"""
import csv
import os
from pathlib import Path
import sys
import tempfile

import numpy as np
import yaml

from ..original_reward_1.plot_sac_training import plot_training_curve
from .sac_action_change_tools import CONFIG_PATH, RESULTS, experiment_paths, prepare_experiment


def read_csv(path):
    with path.open(newline="") as file:
        return list(csv.DictReader(file))


def load_test_data(output):
    """核对新旧六组的seed、时间和初始条件，再计算平均值。"""
    plan = yaml.safe_load(CONFIG_PATH.read_text())
    seeds = sorted(plan["seeds"])
    records = read_csv(output / "model_metrics.csv")
    summary = read_csv(output / "budget_summary.csv")
    budgets = sorted({int(row["budget"]) for row in records})
    if budgets != plan["budgets"] or len(records) != 2*len(budgets)*len(seeds):
        raise ValueError("测试模型数量或训练步数与配置不一致")
    data, reference = {}, None
    for group in ("original", "adjusted"):
        for budget in budgets:
            models = sorted((row for row in records if row["group"] == group
                             and int(row["budget"]) == budget), key=lambda row: int(row["training_seed"]))
            if [int(row["training_seed"]) for row in models] != seeds:
                raise ValueError(f"{group}/{budget}缺少或重复训练seed")
            stats = [row for row in summary if row["group"] == group and int(row["budget"]) == budget]
            if len(stats) != 1 or int(stats[0]["model_count"]) != len(seeds):
                raise ValueError(f"{group}/{budget}与汇总表的模型数量不一致")
            speeds, actions = [], []
            for model in models:
                rows = read_csv(output / model["result_dir"] / "timeseries.csv")
                if not rows:
                    raise ValueError(f"测试CSV为空：{model['result_dir']}")
                times = np.array([float(row["time_s"]) for row in rows])
                commands = np.array([float(row["command_time_s"]) for row in rows])
                targets = np.array([float(row["target_speed_m_s"]) for row in rows])
                initial = float(rows[0]["speed_before_m_s"])
                grid = (times, commands, targets, initial)
                if any(not np.isfinite(value).all() for value in grid):
                    raise ValueError("时间、目标或初始速度存在无效数值")
                if reference is None:
                    reference = grid
                elif any(np.shape(a) != np.shape(b) or not np.allclose(a, b, rtol=0, atol=1e-9)
                         for a, b in zip(reference, grid)):
                    raise ValueError("各模型时间、目标或初始条件不一致，不能平均")
                speeds.append([initial]+[float(row["speed_m_s"]) for row in rows])
                actions.append([float(row["action"]) for row in rows])
            speed_array, action_array = np.array(speeds), np.array(actions)
            if not np.isfinite(speed_array).all() or not np.isfinite(action_array).all():
                raise ValueError("测试速度或动作存在无效数值")
            data[group, budget] = (speed_array, action_array)
    return budgets, data, reference


def plot_overview(output):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    budgets, data, (times, commands, targets, initial) = load_test_data(output)
    seeds = sorted(yaml.safe_load(CONFIG_PATH.read_text())["seeds"])
    speed_times = np.r_[0.0, times]
    action_times = np.r_[commands, times[-1]]
    fig, (speed_ax, action_ax) = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
    speed_ax.step(action_times, np.r_[targets, targets[-1]], where="post",
                  color="tab:blue", linestyle="--", label="Target speed")
    colors = ("tab:orange", "tab:green", "tab:red", "tab:purple", "tab:brown", "tab:pink")
    index = 0
    for group, name, style in (("original", "Change 2.0", "--"), ("adjusted", "Change 0.5", "-")):
        for budget in budgets:
            speeds, actions = data[group, budget]
            label = f"{name} {budget // 1000}k"
            speed_ax.plot(speed_times, speeds.mean(axis=0), color=colors[index],
                          linestyle=style, label=label)
            # 逐个seed取绝对值后平均，保留驱动和制动各自的动作幅度。
            mean_action = np.abs(actions).mean(axis=0)
            action_ax.step(action_times, np.r_[mean_action, mean_action[-1]], where="post",
                           color=colors[index], linestyle=style, label=label)
            index += 1
    speed_ax.set_ylabel("Speed (m/s)")
    action_ax.set_ylabel("Mean |action| (-)")
    action_ax.set_ylim(-.02, 1.02)
    action_ax.set_xlabel("Time (s)")
    for ax in (speed_ax, action_ax):
        ax.grid(True, alpha=.3)
    speed_ax.legend(loc="lower right", ncol=2, fontsize=9)
    action_ax.legend(loc="upper right", ncol=2, fontsize=9)
    fig.tight_layout()
    fig.savefig(output / "curves.png", dpi=150)
    plt.close(fig)

    # 新旧权重各三种训练步数，每行保留配置中各seed的原始动作。
    fig, axes = plt.subplots(6, 1, figsize=(10, 18), sharex=True)
    index = 0
    for group, name in (("original", "Change weight 2.0"), ("adjusted", "Change weight 0.5")):
        for budget in budgets:
            ax = axes[index]
            for seed, actions in zip(seeds, data[group, budget][1]):
                ax.step(action_times, np.r_[actions, actions[-1]], where="post",
                        color=plt.get_cmap("tab10")(seed-1), linewidth=1, alpha=.8, label=f"Seed {seed}")
            ax.set_title(f"{name} | SAC {budget:,} steps")
            ax.set_ylabel("Action (-)")
            ax.set_ylim(-1.05, 1.05)
            ax.grid(True, alpha=.3)
            index += 1
    axes[-1].set_xlabel("Time (s)")
    handles, labels = axes[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="lower center", ncol=10, fontsize=8)
    fig.tight_layout(rect=(0, .02, 1, 1))
    fig.savefig(output / "actions_by_seed.png", dpi=150)
    plt.close(fig)
    print(f"汇总图片：{output / 'curves.png'}\n原始动作：{output / 'actions_by_seed.png'}", flush=True)


def plot_individual_comparisons(output):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    records = read_csv(output / "model_metrics.csv")
    compare = output / "compare"
    compare.mkdir(exist_ok=True)
    pairs = sorted({(int(row["budget"]), int(row["training_seed"])) for row in records})
    for budget, seed in pairs:
        fig, axes = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
        reference = None
        for group, color, label in (("original", "tab:orange", "Change weight 2.0"),
                                    ("adjusted", "tab:green", "Change weight 0.5")):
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
        fig.savefig(compare / f"curves_{budget}_seed_{seed}.png", dpi=150)
        plt.close(fig)


def plot_test(output):
    plot_overview(output)
    plot_individual_comparisons(output)


def main():
    if len(sys.argv) > 2:
        raise SystemExit("用法：scripts/simple_vehicle/sac_tuning/action_weight_trial_4/plot.sh [测试结果目录]")
    plan, _, _ = prepare_experiment()
    results = RESULTS
    with tempfile.TemporaryDirectory(prefix="offroad-action-change-plot-") as cache:
        os.environ["MPLCONFIGDIR"] = cache
        for budget in plan["budgets"]:
            for seed in plan["seeds"]:
                _, train, _ = experiment_paths("fixed_3m", seed, budget)
                plot_training_curve(train / "episodes.monitor.csv", budget)
        if len(sys.argv) == 2:
            output = Path(sys.argv[1]).expanduser().resolve()
        else:
            output = results / "test"
            if not (output / "budget_summary.csv").is_file():
                print("训练曲线已生成；运行scripts/simple_vehicle/sac_tuning/action_weight_trial_4/test.sh后，再绘制新旧对照图。")
                return
        plot_test(output)
        print(f"对照图片：{output}")


if __name__ == "__main__":
    main()
