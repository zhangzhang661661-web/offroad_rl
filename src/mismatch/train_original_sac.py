"""按已选定的Original SAC参数，从头训练三个独立seed。"""
from copy import deepcopy
import hashlib
import json
import zipfile

import torch
import yaml
from stable_baselines3 import SAC
from stable_baselines3.common.env_checker import check_env
from stable_baselines3.common.monitor import Monitor

from src.simple_vehicle.comparison_tools import write_log
from src.simple_vehicle.env import SpeedControlEnv
from src.simple_vehicle.model import ROOT

PLAN_PATH = ROOT / "configs/mismatch/train_original_sac.yaml"
MODEL_DIR = ROOT / "models/sac/mismatch/original"
RESULT_DIR = ROOT / "results/mismatch/original/train"


def load_training_plan():
    plan = yaml.safe_load(PLAN_PATH.read_text())
    seeds = plan["seeds"]
    if (not isinstance(seeds, list) or not seeds
            or any(type(seed) is not int for seed in seeds)
            or len(set(seeds)) != len(seeds)):
        raise ValueError("训练seed必须为非空列表，且为不重复的整数")
    original_path = ROOT / plan["original_config"]
    original = yaml.safe_load(original_path.read_text())
    reference_path = ROOT / original["model_path"]
    # 仅读取旧模型的配置；新网络通过SAC(...)初始化，不调用SAC.load。
    with zipfile.ZipFile(reference_path) as archive:
        reference = json.loads(archive.read("data"))
    config = deepcopy(reference["experiment_config"])
    if (original["training"] != reference["sac_config"]["training"]
            or original["environment"] != config["environment"]
            or original["policy"] != "MlpPolicy" or reference["scenario_name"] != "fixed_3m"):
        raise ValueError("Original SAC清单与参考模型的训练设置不一致")
    budget = original["total_timesteps"]
    episode_steps = round(config["environment"]["duration_s"]/config["vehicle"]["control_dt_s"])
    if type(budget) is not int or budget < 1 or budget % episode_steps:
        raise ValueError("训练步数必须为正整数并包含完整回合")
    # plan：configs/mismatch/train_original_sac.yaml 读取后的字典。
    # original：configs/mismatch/original_sac.yaml 读取后的字典。
    # config：参考ZIP内data文件的experiment_config副本，不直接读取当前车辆YAML。
    # original_path：指向 configs/mismatch/original_sac.yaml 的路径对象。
    # reference_path：指向 models/sac/fixed_3m/SAC_50000_11.zip 的路径对象。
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
    sources = [PLAN_PATH, original_path, ROOT / "src/mismatch/train_original_sac.py",
               ROOT / "src/simple_vehicle/model.py", ROOT / "src/simple_vehicle/env.py",
               ROOT / "src/simple_vehicle/common_tools.py", ROOT / "src/simple_vehicle/comparison_tools.py"]
    with (output / "run.log").open("w") as log:
        write_log(log, {
            "training_plan": plan, "experiment_config": config, "sac_config": settings,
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
            model.scenario_name = "fixed_3m"
            print(f"Original SAC：seed={seed}，目标3 m/s，训练{budget}步。", flush=True)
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
    plan, original, config, original_path, reference_path = load_training_plan()
    budget = original["total_timesteps"]
    # 启动前检查全部目标路径，已有模型或部分训练记录均不覆盖。
    for seed in plan["seeds"]:
        name = f"SAC_{budget}_{seed}"
        if (MODEL_DIR / (name+".zip")).exists() or (RESULT_DIR / name).exists():
            raise FileExistsError(f"已有模型或训练记录，不会覆盖：{name}")
    torch.set_num_threads(original["training"]["cpu_threads"])
    print(f"本批训练seed：{plan['seeds']}；只训练，不自动测试或绘图。", flush=True)
    for seed in plan["seeds"]:
        train_one(seed, plan, original, config, original_path, reference_path)


if __name__ == "__main__":
    main()
