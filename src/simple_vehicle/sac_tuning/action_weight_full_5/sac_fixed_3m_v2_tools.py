"""奖励权重0.5、0.01、0.5的十种子验证配置和路径。"""
from copy import deepcopy
import hashlib
import math
from pathlib import Path

import yaml

from ...common_tools import make_sac_config, sac_jobs
from ...model import ROOT
from ..speed_weight_full_3.sac_fixed_3m_tools import experiment_paths as baseline_paths, read_model, check_completed_seed

CONFIG_PATH = ROOT / "configs/simple_vehicle/sac_tuning/action_weight_full_5/sac_fixed_3m_v2.yaml"
RESULTS = ROOT / "results/simple_vehicle/sac_tuning/action_weight_full_5"


def experiment_paths(scenario, seed, budget):
    suffix = f"{budget}/SAC_{budget}_{seed}"
    model = ROOT / "models/sac/sac_tuning/action_weight_full_5" / (suffix + ".zip")
    return model, RESULTS / "train" / suffix, RESULTS / "test" / suffix


def prepare_experiment():
    plan = yaml.safe_load(CONFIG_PATH.read_text())
    reference = read_model(baseline_paths("fixed_3m", 1, 50000)[0], 50000, 1)
    base = deepcopy(reference["experiment_config"])
    settings = deepcopy(reference["sac_config"])
    settings.pop("fixed_speed_validation", None)
    settings["experiment"].update(scenarios=["fixed_3m"], seeds=plan["seeds"], budgets=plan["budgets"])
    jobs = sac_jobs(settings)
    weights = plan["reward_weights"]
    if (set(weights) != {"speed_error", "action", "action_change"}
            or any(not isinstance(v, (int, float)) or not math.isfinite(v) or v < 0 for v in weights.values())
            or weights["speed_error"] <= 0):
        raise ValueError("奖励权重必须完整、有限、非负，速度误差权重必须大于0")
    if type(plan["test_seed"]) is not int or plan["test_seed"] < 0:
        raise ValueError("测试seed必须为非负整数")
    if (len(set(plan["reuse_seeds"])) != len(plan["reuse_seeds"])
            or not set(plan["reuse_seeds"]).issubset(plan["seeds"])):
        raise ValueError("复用seed必须唯一且属于本次训练列表")
    old_weights = base["environment"]["reward_weights"]
    if (any(weights[key] != old_weights[key] for key in ("speed_error", "action"))
            or weights["action_change"] == old_weights["action_change"]):
        raise ValueError("本次只能改变action_change，其他奖励权重必须与对照组相同")
    if (base["environment"]["target_speed_m_s"] != 3.0
            or base["environment"].get("target_mode", "fixed") != "fixed"):
        raise ValueError("要求固定3 m/s目标")
    for scenario, seed, budget in jobs:
        saved = read_model(baseline_paths(scenario, seed, budget)[0], budget, seed)
        if (saved["experiment_config"] != make_sac_config(base, settings, scenario, seed)
                or saved["sac_config"]["training"] != settings["training"]):
            raise ValueError("已有对照模型的参数不一致")
    settings["fixed_speed_validation_v2"] = {
        **plan,
        "baseline_reward_weights": deepcopy(old_weights),
        "config_sha256": hashlib.sha256(CONFIG_PATH.read_bytes()).hexdigest(),
        "helper_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        "train_program_sha256": hashlib.sha256(Path(__file__).with_name("train_sac_fixed_3m_v2.py").read_bytes()).hexdigest(),
    }
    return plan, base, settings


def previous_paths(scenario, seed, budget):
    """只读取已经完成的seed 1、4、9，不向旧实验写入。"""
    suffix = f"{budget}/SAC_{budget}_{seed}"
    model = ROOT / "models/sac/sac_tuning/action_weight_trial_4" / (suffix + ".zip")
    output = ROOT / "results/simple_vehicle/sac_tuning/action_weight_trial_4/train" / suffix
    return model, output, None
