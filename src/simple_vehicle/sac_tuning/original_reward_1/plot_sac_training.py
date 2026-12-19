"""读取已有SAC训练CSV绘制奖励曲线，不加载模型、不运行训练。"""
import csv
from itertools import accumulate
import math
import os
import tempfile

import yaml

from ...model import CONFIG_DIR, ROOT


def read_training_curve(csv_path, budget):
    """Monitor首行为元数据；l是回合步数，r是回合总奖励。"""
    with csv_path.open(newline="") as file:
        rows = list(csv.DictReader(line for line in file if not line.startswith("#")))
    lengths = [int(row["l"]) for row in rows]
    rewards = [float(row["r"]) for row in rows]
    if (not rows or any(length <= 0 for length in lengths)
            or any(not math.isfinite(reward) for reward in rewards)
            or sum(lengths) != budget):
        raise ValueError(f"训练CSV为空、数值无效或累计步数不等于{budget}：{csv_path}")
    return list(accumulate(lengths)), rewards


def plot_training_curve(csv_path, budget):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    steps, rewards = read_training_curve(csv_path, budget)
    fig, ax = plt.subplots(figsize=(8, 4))
    ax.plot(steps, rewards, marker="o")
    ax.set_xlabel("Training steps")
    ax.set_ylabel("Episode return")
    ax.grid(True, alpha=.3)
    fig.tight_layout()
    output = csv_path.with_name("learning_curve.png")
    fig.savefig(output, dpi=150)
    plt.close(fig)
    print(f"图片：{output}", flush=True)


def main():
    settings = yaml.safe_load((CONFIG_DIR / "sac_tuning/original_reward_1/sac.yaml").read_text())
    plan = settings["experiment"]
    jobs = []
    for scenario in plan["scenarios"]:
        for seed in plan["seeds"]:
            for budget in plan["budgets"]:
                folder = ROOT / "results/simple_vehicle/sac_tuning/original_reward_1/train" / scenario / str(budget) / f"SAC_{budget}_{seed}"
                csv_path = folder / "episodes.monitor.csv"
                if not csv_path.is_file():
                    raise FileNotFoundError(f"缺少训练CSV：{csv_path}")
                jobs.append((csv_path, budget))
    with tempfile.TemporaryDirectory(prefix="offroad-sac-plot-") as cache:
        os.environ["MPLCONFIGDIR"] = cache
        for csv_path, budget in jobs:
            plot_training_curve(csv_path, budget)


if __name__ == "__main__":
    main()
