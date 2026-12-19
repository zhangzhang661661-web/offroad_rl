"""只调整速度误差奖励权重，复用原训练流程，分别训练三个seed。"""
from copy import deepcopy
import hashlib
import json
import math
from pathlib import Path
import zipfile

import torch
import yaml

from ...common_tools import sac_jobs, sac_paths
from ...model import CONFIG_DIR, ROOT
from ..original_reward_1.train_sac import train_seed

CONFIG_PATH = CONFIG_DIR / "sac_tuning/speed_weight_trial_2/sac_reward_comparison.yaml"


def reward_paths(scenario, seed, budget):
    suffix = f"{scenario}/{budget}/SAC_{budget}_{seed}"
    model = ROOT / "models/sac/sac_tuning/speed_weight_trial_2" / (suffix + ".zip")
    results = ROOT / "results/simple_vehicle/sac_tuning/speed_weight_trial_2"
    return model, results / "train" / suffix, results / "test" / suffix


def read_model_config(path, budget, seed):
    with zipfile.ZipFile(path) as archive:
        saved = json.loads(archive.read("data"))
    if (saved["training_budget"] != budget or saved["num_timesteps"] != budget
            or saved["experiment_config"]["seed"] != seed
            or saved["scenario_name"] != "fixed_3m"):
        raise ValueError(f"模型步数、seed或工况不符：{path}")
    return saved


def prepare_experiment():
    """从原模型恢复任务和SAC参数，防止当前共用配置改变对照条件。"""
    plan = yaml.safe_load(CONFIG_PATH.read_text())
    weight = plan["speed_error_weight"]
    if not isinstance(weight, (int, float)) or not math.isfinite(weight) or weight <= 0:
        raise ValueError("speed_error_weight必须为正且有限")
    if type(plan["test_seed"]) is not int or plan["test_seed"] < 0:
        raise ValueError("test_seed必须为非负整数")
    reference = read_model_config(sac_paths("fixed_3m", 3, 50000)[0], 50000, 3)
    base = deepcopy(reference["experiment_config"])
    settings = deepcopy(reference["sac_config"])
    settings["experiment"].update(scenarios=["fixed_3m"], seeds=plan["seeds"], budgets=plan["budgets"])
    for scenario, seed, budget in sac_jobs(settings):
        saved = read_model_config(sac_paths(scenario, seed, budget)[0], budget, seed)
        if (saved["experiment_config"]["vehicle"] != base["vehicle"]
                or saved["experiment_config"]["environment"] != base["environment"]
                or saved["sac_config"]["training"] != settings["training"]):
            raise ValueError("原模型参数不一致，无法进行单因素对照")
    if (base["environment"]["target_speed_m_s"] != 3.0
            or base["environment"].get("target_mode", "fixed") != "fixed"
            or base["environment"]["reward_weights"]["speed_error"] == weight):
        raise ValueError("要求固定3 m/s，且新旧速度误差权重不同")
    settings["reward_comparison"] = {
        **plan,
        "original_reward_weights": deepcopy(base["environment"]["reward_weights"]),
        "config_sha256": hashlib.sha256(CONFIG_PATH.read_bytes()).hexdigest(),
        "program_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
    }
    return plan, base, settings


def main():
    plan, base, settings = prepare_experiment()
    base["environment"]["reward_weights"]["speed_error"] = plan["speed_error_weight"]
    jobs = sac_jobs(settings)
    for scenario, seed, budget in jobs:
        model, output, _ = reward_paths(scenario, seed, budget)
        if model.exists() or output.exists():
            raise FileExistsError(f"已有模型或结果，不会覆盖：{model} / {output}")
    torch.set_num_threads(settings["training"]["cpu_threads"])
    print(f"固定3 m/s，速度误差权重改为{plan['speed_error_weight']}，seed={plan['seeds']}。", flush=True)
    for seed in plan["seeds"]:
        train_seed(base, settings, "fixed_3m", seed, paths=reward_paths)


if __name__ == "__main__":
    main()
