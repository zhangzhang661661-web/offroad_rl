"""从头训练三个固定10 m/s的Original SAC，只改变目标速度。"""
from copy import deepcopy

import torch
import yaml
from stable_baselines3 import SAC
from stable_baselines3.common.monitor import Monitor

from src.mismatch.train_original_sac import load_training_plan
from src.simple_vehicle.comparison_tools import write_log
from src.simple_vehicle.env import SpeedControlEnv
from src.simple_vehicle.model import ROOT

PLAN_PATH = ROOT / "configs/randomization/train_original_10m.yaml"
MODEL_DIR = ROOT / "models/sac/randomization/10m/original"
RESULT_DIR = ROOT / "results/randomization/10m/train/original"


def main():
    plan = yaml.safe_load(PLAN_PATH.read_text())
    # 仅读取原训练配置；下面使用SAC(...)新建网络，不加载旧权重。
    _, original, base_config, original_path, reference_path = load_training_plan()
    base_config["environment"].update(target_mode="fixed", target_speed_m_s=plan["target_speed_m_s"])
    seeds = plan["seeds"]
    if (not isinstance(seeds, list) or not seeds
            or any(type(seed) is not int for seed in seeds) or len(set(seeds)) != len(seeds)):
        raise ValueError("训练seed必须为非空列表，且为不重复的整数")
    budget = original["total_timesteps"]
    training = deepcopy(original["training"])
    torch.set_num_threads(training.pop("cpu_threads"))
    training["policy_kwargs"] = {"net_arch": training.pop("net_arch")}

    # 先检查全部输出路径，避免覆盖已有模型或训练记录。
    for seed in seeds:
        name = f"SAC_{budget}_{seed}"
        if (MODEL_DIR / (name+".zip")).exists() or (RESULT_DIR / name).exists():
            raise FileExistsError(f"已有模型或训练记录，不会覆盖：{name}")
    print(f"训练seed：{seeds}；目标{plan['target_speed_m_s']:g} m/s；每个{budget}步。", flush=True)

    for seed in seeds:
        config = deepcopy(base_config)
        config["seed"] = seed
        name = f"SAC_{budget}_{seed}"
        model_path = MODEL_DIR / (name+".zip")
        output = RESULT_DIR / name
        output.mkdir(parents=True)
        MODEL_DIR.mkdir(parents=True, exist_ok=True)
        sources = [PLAN_PATH, original_path, reference_path,
                   ROOT / "configs/mismatch/train_original_sac.yaml",
                   ROOT / "src/randomization/train_original_10m.py",
                   ROOT / "src/mismatch/train_original_sac.py",
                   ROOT / "src/simple_vehicle/env.py", ROOT / "src/simple_vehicle/model.py",
                   ROOT / "src/simple_vehicle/comparison_tools.py"]
        settings = {"seed": seed, "total_timesteps": budget,
                    "environment": deepcopy(config["environment"]), "training": deepcopy(original["training"])}
        with (output / "run.log").open("w") as log:
            write_log(log, {"training_plan": plan, "experiment_config": config, "sac_config": settings,
                            "reference_model": str(reference_path.relative_to(ROOT)),
                            "initialization": "从头训练，仅复用原配置，不加载旧权重或经验池"}, sources)
            env = None
            try:
                env = SpeedControlEnv(config=config)
                env = Monitor(env, filename=str(output / "episodes.monitor.csv"),
                              info_keywords=("target_order",))
                model = SAC(policy=original["policy"], env=env, seed=seed, verbose=1, **training)
                print(f"开始训练Original SAC 10 m/s：seed={seed}。", flush=True)
                model.learn(total_timesteps=budget, log_interval=1)
                if model.num_timesteps != budget:
                    raise RuntimeError("实际训练步数与配置不一致")
                model.experiment_config = config
                model.sac_config = settings
                model.scenario_name = "fixed_10m"
                model.training_budget = model.num_timesteps
                model.save(model_path)
                log.write(f"完成{model.num_timesteps}步；模型：{model_path}\n")
            except (Exception, KeyboardInterrupt) as error:
                log.write(f"训练未完成：{type(error).__name__}：{error}\n")
                raise
            finally:
                if env is not None:
                    env.close()
        print(f"模型：{model_path}\n训练记录：{output}", flush=True)


if __name__ == "__main__":
    main()
