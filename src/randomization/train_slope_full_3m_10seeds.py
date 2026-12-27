"""固定3 m/s，从头训练Slope和Full各十个SAC，保存训练记录。"""
from copy import deepcopy
import csv

import torch
import yaml
from stable_baselines3 import SAC
from stable_baselines3.common.monitor import Monitor

from src.mismatch.train_original_sac import load_training_plan
from src.simple_vehicle.comparison_tools import write_log
from src.simple_vehicle.model import ROOT
from .env import PARAMETER_FIELDS, RandomizedSpeedEnv

PLAN_PATH = ROOT / "configs/randomization/train_slope_full_3m_10seeds.yaml"
MODEL_DIR = ROOT / "models/sac/randomization/3m_10seeds"
RESULT_DIR = ROOT / "results/randomization/3m_10seeds/train"


def main():
    plan = yaml.safe_load(PLAN_PATH.read_text())
    # 只读取参考模型的配置，下面通过SAC(...)创建新网络，不加载旧权重。
    _, original, base_config, original_path, reference_path = load_training_plan()
    base_config["environment"].update(target_mode="fixed", target_speed_m_s=plan["target_speed_m_s"])
    budget = original["total_timesteps"]
    training = deepcopy(original["training"])
    torch.set_num_threads(training.pop("cpu_threads"))
    training["policy_kwargs"] = {"net_arch": training.pop("net_arch")}

    # 先检查整批保存位置，不覆盖已有模型或训练记录。
    for group in plan["groups"]:
        if group not in ("slope", "full"):
            raise ValueError(f"本批不支持该组：{group}")
        for seed in plan["seeds"]:
            name = f"SAC_{budget}_{seed}"
            if (MODEL_DIR / group / (name+".zip")).exists() or (RESULT_DIR / group / name).exists():
                raise FileExistsError(f"已有模型或训练记录，不会覆盖：{group}/{name}")

    sources = [PLAN_PATH, original_path, reference_path,
               ROOT / "configs/mismatch/train_original_sac.yaml",
               ROOT / "src/randomization/train_slope_full_3m_10seeds.py", ROOT / "src/randomization/env.py",
               ROOT / "src/mismatch/train_original_sac.py", ROOT / "src/simple_vehicle/env.py",
               ROOT / "src/simple_vehicle/model.py", ROOT / "src/simple_vehicle/comparison_tools.py"]
    print(f"训练组：{plan['groups']}；seed：{plan['seeds']}；每个{budget}步。", flush=True)
    for group in plan["groups"]:
        for seed in plan["seeds"]:
            config = deepcopy(base_config)
            config["seed"] = seed
            name = f"SAC_{budget}_{seed}"
            model_path = MODEL_DIR / group / (name+".zip")
            output = RESULT_DIR / group / name
            output.mkdir(parents=True)
            model_path.parent.mkdir(parents=True, exist_ok=True)
            settings = {"seed": seed, "total_timesteps": budget,
                        "environment": deepcopy(config["environment"]), "training": deepcopy(original["training"])}
            with (output / "run.log").open("w") as log:
                write_log(log, {"training_plan": plan, "group": group,
                                "experiment_config": config, "sac_config": settings,
                                "initialization": "从头训练，不加载旧权重或经验池"}, sources)
                base_env, env = None, None
                try:
                    # 复用原随机化环境；每回合抽参数，SB3自动reset。
                    base_env = RandomizedSpeedEnv(config, group, plan)
                    env = Monitor(base_env, filename=str(output / "episodes.monitor.csv"))
                    model = SAC(policy=original["policy"], env=env, seed=seed, verbose=1, **training)
                    print(f"开始训练：{group}，seed={seed}，目标{plan['target_speed_m_s']:g} m/s。", flush=True)
                    model.learn(total_timesteps=budget, log_interval=1)
                    if model.num_timesteps != budget:
                        raise RuntimeError("实际训练步数与配置不一致")
                    model.experiment_config = config
                    model.sac_config = settings
                    model.scenario_name = f"{group}_random"
                    model.training_budget = model.num_timesteps
                    model.randomization_config = deepcopy(plan)
                    model.randomization_group = group
                    model.save(model_path)
                    log.write(f"完成{model.num_timesteps}步；模型：{model_path}\n")
                except (Exception, KeyboardInterrupt) as error:
                    log.write(f"训练未完成：{type(error).__name__}：{error}\n")
                    raise
                finally:
                    if env is not None:
                        env.close()
                    elif base_env is not None:
                        base_env.close()
                    # 正常结束或中断，都保存已经完成回合的随机参数。
                    if base_env is not None:
                        with (output / "episode_parameters.csv").open("w", newline="") as file:
                            writer = csv.DictWriter(file, fieldnames=PARAMETER_FIELDS)
                            writer.writeheader()
                            writer.writerows(base_env.parameter_history)
            print(f"模型：{model_path}\n训练记录：{output}", flush=True)


if __name__ == "__main__":
    main()
