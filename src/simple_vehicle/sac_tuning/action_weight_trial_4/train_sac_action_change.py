"""从头训练seed 1、4、9，比较动作变化惩罚2.0与0.5。"""
import torch

from ...common_tools import sac_jobs
from ..original_reward_1.train_sac import train_seed
from .sac_action_change_tools import experiment_paths, prepare_experiment


def main():
    plan, base, settings = prepare_experiment()
    base["environment"]["reward_weights"] = dict(plan["reward_weights"])
    for scenario, seed, budget in sac_jobs(settings):
        model, output, _ = experiment_paths(scenario, seed, budget)
        if model.exists() or output.exists():
            raise FileExistsError(f"已有模型或结果，不会覆盖：{model} / {output}")
    torch.set_num_threads(settings["training"]["cpu_threads"])
    print(f"从头训练seed={plan['seeds']}，保存步数={plan['budgets']}。", flush=True)
    print(f"奖励权重：{plan['reward_weights']}，其余训练参数沿用对照模型。", flush=True)
    for seed in plan["seeds"]:
        train_seed(base, settings, "fixed_3m", seed, paths=experiment_paths)


if __name__ == "__main__":
    main()
