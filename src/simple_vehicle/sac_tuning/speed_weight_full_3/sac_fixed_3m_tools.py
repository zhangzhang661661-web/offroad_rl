"""固定3 m/s验证的配置、路径和已有模型检查。"""
from copy import deepcopy
import csv
import hashlib
import json
import math
from pathlib import Path
import zipfile

import yaml

from ...common_tools import make_sac_config, sac_jobs, sac_paths
from ...model import ROOT

CONFIG_PATH = ROOT / "configs/simple_vehicle/sac_tuning/speed_weight_full_3/sac_fixed_3m.yaml"
RESULTS = ROOT / "results/simple_vehicle/sac_tuning/speed_weight_full_3"


def experiment_paths(scenario, seed, budget):
    suffix = f"{budget}/SAC_{budget}_{seed}"
    model = ROOT / "models/sac/sac_tuning/speed_weight_full_3" / (suffix + ".zip")
    return model, RESULTS / "train" / suffix, RESULTS / "test" / suffix


def previous_paths(scenario, seed, budget):
    """只读取先前3个seed的奖励对照，不往旧目录写入。"""
    suffix = f"{scenario}/{budget}/SAC_{budget}_{seed}"
    model = ROOT / "models/sac/sac_tuning/speed_weight_trial_2" / (suffix + ".zip")
    output = ROOT / "results/simple_vehicle/sac_tuning/speed_weight_trial_2/train" / suffix
    return model, output, None


def read_model(path, budget, seed):
    with zipfile.ZipFile(path) as archive:
        saved = json.loads(archive.read("data"))
    if (saved["num_timesteps"] != budget or saved["training_budget"] != budget
            or saved["experiment_config"]["seed"] != seed or saved["scenario_name"] != "fixed_3m"):
        raise ValueError(f"模型步数、seed或工况不符：{path}")
    return saved


def prepare_experiment():
    plan = yaml.safe_load(CONFIG_PATH.read_text())
    reference = read_model(sac_paths("fixed_3m", 3, 50000)[0], 50000, 3)
    base = deepcopy(reference["experiment_config"])
    settings = deepcopy(reference["sac_config"])
    settings["experiment"].update(scenarios=["fixed_3m"], seeds=plan["seeds"], budgets=plan["budgets"])
    jobs = sac_jobs(settings)
    weights = plan["reward_weights"]
    if (set(weights) != {"speed_error", "action", "action_change"}
            or any(not isinstance(v, (int, float)) or not math.isfinite(v) or v < 0 for v in weights.values())
            or weights["speed_error"] <= 0):
        raise ValueError("奖励权重必须完整、有限、非负，速度误差权重必须大于0")
    if (type(plan["test_seed"]) is not int or plan["test_seed"] < 0
            or len(set(plan["reuse_seeds"])) != len(plan["reuse_seeds"])
            or not set(plan["reuse_seeds"]).issubset(plan["seeds"])):
        raise ValueError("测试seed或复用seed设置无效")
    if (base["environment"]["target_speed_m_s"] != 3.0
            or base["environment"].get("target_mode", "fixed") != "fixed"):
        raise ValueError("本实验只使用固定3 m/s目标")
    for key in ("action", "action_change"):
        if weights[key] != base["environment"]["reward_weights"][key]:
            raise ValueError("本次只验证速度误差权重的改变")
    for scenario, seed, budget in jobs:
        original = read_model(sac_paths(scenario, seed, budget)[0], budget, seed)
        expected = make_sac_config(base, settings, scenario, seed)
        if (original["experiment_config"] != expected
                or original["sac_config"]["training"] != settings["training"]):
            raise ValueError("原模型参数不一致，无法配对比较")
    settings["fixed_speed_validation"] = {
        **plan,
        "config_sha256": hashlib.sha256(CONFIG_PATH.read_bytes()).hexdigest(),
        "helper_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        "train_program_sha256": hashlib.sha256(Path(__file__).with_name("train_sac_fixed_3m.py").read_bytes()).hexdigest(),
    }
    return plan, base, settings


def check_completed_seed(paths, base, settings, seed):
    """三个检查点及训练记录均完整、参数一致时才允许复用。"""
    budgets = settings["experiment"]["budgets"]
    files = [paths("fixed_3m", seed, budget) for budget in budgets]
    if not any(model.exists() or output.exists() for model, output, _ in files):
        return False
    expected = make_sac_config(base, settings, "fixed_3m", seed)
    for budget, (model, output, _) in zip(budgets, files):
        csv_path = output / "episodes.monitor.csv"
        if not (model.is_file() and csv_path.is_file() and (output / "run.log").is_file()):
            raise FileExistsError(f"已有不完整结果，不会覆盖或断点续训：{output}")
        saved = read_model(model, budget, seed)
        if (saved["experiment_config"] != expected
                or saved["sac_config"]["training"] != settings["training"]):
            raise ValueError(f"已有模型的参数不符合本实验：{model}")
        with csv_path.open(newline="") as file:
            rows = list(csv.DictReader(line for line in file if not line.startswith("#")))
        if (not rows or sum(int(row["l"]) for row in rows) != budget
                or any(int(row["l"]) != settings["experiment"]["episode_steps"]
                       or not math.isfinite(float(row["r"])) for row in rows)):
            raise ValueError(f"训练回合记录不完整：{csv_path}")
    return True
