"""在C7工况从头训练三个专用SAC，仅训练，不自动测试或绘图。"""
from copy import deepcopy
import hashlib
import math

import torch
import yaml
from stable_baselines3 import SAC
from stable_baselines3.common.env_checker import check_env
from stable_baselines3.common.monitor import Monitor

from src.simple_vehicle.comparison_tools import write_log
from src.simple_vehicle.env import SpeedControlEnv
from src.simple_vehicle.model import ROOT
from .train_original_sac import load_training_plan as load_original_plan

PLAN_PATH = ROOT / "configs/mismatch/train_c7_sac.yaml"
MODEL_DIR = ROOT / "models/sac/mismatch/c7"
RESULT_DIR = ROOT / "results/mismatch/c7/train"


def load_c7_plan():
    plan = yaml.safe_load(PLAN_PATH.read_text())
    seeds = plan["seeds"]
    if (not isinstance(seeds, list) or not seeds
            or any(type(seed) is not int or seed < 0 for seed in seeds)
            or len(set(seeds)) != len(seeds)):
        raise ValueError("训练seed必须为不重复的非负整数")
    if (not all(math.isfinite(plan[key]) for key in ("mass_ratio", "slope_deg", "traction_coefficient"))
            or plan["mass_ratio"] <= 0 or not 0 <= plan["slope_deg"] < 90
            or plan["traction_coefficient"] <= 0):
        raise ValueError("质量比例、坡角或牵引系数无效")
    # 复用原程序的配置读取和校验；此处只读ZIP配置，不加载网络权重。
    _, original, config, original_path, reference_path = load_original_plan()
    vehicle = config["vehicle"]
    for key in ("chassis_mass_kg", "wheel_mass_kg", "wheel_inertia_kg_m2"):
        vehicle[key] *= plan["mass_ratio"]
    vehicle["slope_deg"] = plan["slope_deg"]
    vehicle["traction_coefficient"] = plan["traction_coefficient"]
    return plan, original, config, original_path, reference_path


def train_one(seed, plan, original, base_config, original_path, reference_path):
    config = deepcopy(base_config)
    config["seed"] = seed
    budget = original["total_timesteps"]
    training = original["training"]
    settings = {"seed": seed, "total_timesteps": budget,
                "environment": deepcopy(config["environment"]), "training": deepcopy(training)}
    name = f"SAC_{budget}_{seed}"
    model_path = MODEL_DIR / (name+".zip")
    output = RESULT_DIR / name
    output.mkdir(parents=True, exist_ok=False)
    MODEL_DIR.mkdir(parents=True, exist_ok=True)
    sources = [PLAN_PATH, original_path, ROOT / "configs/mismatch/train_original_sac.yaml",
               ROOT / "src/mismatch/train_c7_sac.py", ROOT / "src/mismatch/train_original_sac.py",
               ROOT / "src/simple_vehicle/model.py", ROOT / "src/simple_vehicle/env.py",
               ROOT / "src/simple_vehicle/common_tools.py", ROOT / "src/simple_vehicle/comparison_tools.py"]
    with (output / "run.log").open("w") as log:
        write_log(log, {
            "case": "C7", "training_plan": plan, "experiment_config": config, "sac_config": settings,
            "reference_model": str(reference_path.relative_to(ROOT)),
            "reference_model_sha256": hashlib.sha256(reference_path.read_bytes()).hexdigest(),
            "initialization": "从头训练，不继承参考模型的权重或经验池",
        }, sources)
        env = None
        try:
            env = SpeedControlEnv(config=config)
            check_env(env)
            env = Monitor(env, filename=str(output / "episodes.monitor.csv"),
                          info_keywords=("target_order",))
            model = SAC(
                policy=original["policy"], env=env, seed=seed,
                device=training["device"], learning_rate=training["learning_rate"],
                buffer_size=training["buffer_size"], learning_starts=training["learning_starts"],
                batch_size=training["batch_size"], gamma=training["gamma"], tau=training["tau"],
                train_freq=training["train_freq"], gradient_steps=training["gradient_steps"],
                ent_coef=training["ent_coef"], policy_kwargs={"net_arch": training["net_arch"]},
                verbose=1,
            )
            model.experiment_config = config
            model.sac_config = settings
            model.scenario_name = "c7"
            print(f"C7专用SAC：seed={seed}，目标3 m/s，训练{budget}步。", flush=True)
            model.learn(total_timesteps=budget, log_interval=1)
            if model.num_timesteps != budget:
                raise RuntimeError("实际训练步数与配置不一致")
            model.training_budget = budget
            model.save(model_path)
            log.write(f"完成{model.num_timesteps}步；模型：{model_path}\n")
        except Exception as error:
            log.write(f"训练未完成：{error}\n")
            raise
        finally:
            if env is not None:
                env.close()
    print(f"模型：{model_path}\n训练记录：{output}", flush=True)


def main():
    plan, original, config, original_path, reference_path = load_c7_plan()
    budget = original["total_timesteps"]
    for seed in plan["seeds"]:
        name = f"SAC_{budget}_{seed}"
        if (MODEL_DIR / (name+".zip")).exists() or (RESULT_DIR / name).exists():
            raise FileExistsError(f"已有C7模型或训练记录，不会覆盖：{name}")
    torch.set_num_threads(original["training"]["cpu_threads"])
    print(f"C7训练seed：{plan['seeds']}；只训练，不自动测试或绘图。", flush=True)
    for seed in plan["seeds"]:
        train_one(seed, plan, original, config, original_path, reference_path)


if __name__ == "__main__":
    main()

