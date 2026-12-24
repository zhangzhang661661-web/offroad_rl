"""只训练随机化SAC，保存模型、每回合参数和复现日志。"""
from copy import deepcopy
import csv

import torch
import yaml
from stable_baselines3 import SAC

from src.mismatch.train_original_sac import load_training_plan
from src.simple_vehicle.comparison_tools import write_log
from src.simple_vehicle.model import ROOT
from .env import PARAMETER_FIELDS, RandomizedSpeedEnv

PLAN_PATH = ROOT / "configs/randomization/train_sac.yaml"
MODEL_DIR = ROOT / "models/sac/randomization"
RESULT_DIR = ROOT / "results/randomization/train"


def main(plan_path=PLAN_PATH, model_dir=MODEL_DIR, result_dir=RESULT_DIR):
    # 1. 读取随机化范围，复用原来的车辆、奖励和SAC训练参数。
    plan = yaml.safe_load(plan_path.read_text())
    _, original, base_config, original_path, reference_path = load_training_plan()
    if "target_speed_m_s" in plan:
        base_config["environment"].update(target_mode="fixed", target_speed_m_s=plan["target_speed_m_s"])
    budget = original["total_timesteps"]
    training = deepcopy(original["training"])
    torch.set_num_threads(training.pop("cpu_threads"))
    training["policy_kwargs"] = {"net_arch": training.pop("net_arch")}

    for group in plan["groups"]:
        for seed in plan["seeds"]:
            config = deepcopy(base_config)
            config["seed"] = seed
            name = f"SAC_{budget}_{seed}"
            model_path = model_dir / group / (name+".zip")
            output = result_dir / group / name
            if model_path.exists() or output.exists():
                raise FileExistsError(f"已有模型或记录：{group}/{name}")
            output.mkdir(parents=True)
            model_path.parent.mkdir(parents=True, exist_ok=True)

            # 2. 记录实际配置、seed、版本和源码校验值。
            sources = [plan_path, original_path, reference_path,
                       ROOT / "src/randomization/train_sac.py", ROOT / "src/randomization/env.py",
                       ROOT / "src/mismatch/train_original_sac.py", ROOT / "configs/mismatch/train_original_sac.yaml",
                       ROOT / "src/simple_vehicle/env.py", ROOT / "src/simple_vehicle/model.py",
                       ROOT / "src/simple_vehicle/comparison_tools.py"]
            with (output / "run.log").open("w") as log:
                write_log(log, {"group": group, "seed": seed, "total_timesteps": budget,
                                "randomization": plan, "standard_config": config,
                                "sac_training": original["training"],
                                "initialization": "从头训练，仅复用参考模型配置，不加载权重",
                                "parameter_record": "每个完整回合一行，不包含最后一次自动reset的未训练回合"}, sources)
                env = None
                try:
                    # 3. 创建环境和全新SAC，SB3自动调用reset开始每个回合。
                    env = RandomizedSpeedEnv(config, group, plan)
                    model = SAC(policy=original["policy"], env=env, seed=seed, verbose=1, **training)
                    print(f"开始训练：{group}，seed={seed}，目标{config['environment']['target_speed_m_s']:g} m/s，{budget}步。", flush=True)
                    model.learn(total_timesteps=budget)

                    # 4. 保存模型及其配置，供后续独立测试使用。
                    model.experiment_config = config
                    model.randomization_config = deepcopy(plan)
                    model.randomization_group = group
                    model.sac_config = {"seed": seed, "total_timesteps": budget,
                                        "environment": config["environment"], "training": original["training"]}
                    model.scenario_name = f"{group}_random"
                    model.training_budget = model.num_timesteps
                    model.save(model_path)
                    log.write(f"完成{model.num_timesteps}步；模型：{model_path}\n")
                except (Exception, KeyboardInterrupt) as error:
                    log.write(f"训练未完成：{type(error).__name__}：{error}\n")
                    raise
                finally:
                    # 正常完成或中断时，都保留已完成回合的参数并关闭环境。
                    if env is not None:
                        env.close()
                        with (output / "episode_parameters.csv").open("w", newline="") as file:
                            writer = csv.DictWriter(file, fieldnames=PARAMETER_FIELDS)
                            writer.writeheader()
                            writer.writerows(env.parameter_history)
            print(f"模型：{model_path}\n参数与日志：{output}", flush=True)


if __name__ == "__main__":
    main()
