"""训练单个固定3 m/s的SAC模型，仅保存模型、训练CSV和日志。"""
import hashlib

import torch
import yaml
from stable_baselines3 import SAC
from stable_baselines3.common.env_checker import check_env
from stable_baselines3.common.monitor import Monitor

from .common_tools import write_sac_log
from .env import SpeedControlEnv
from .model import CONFIG_DIR, ROOT, load_config

CONFIG_PATH = CONFIG_DIR / "sac_fixed_3m.yaml"


def load_training_config():
    settings = yaml.safe_load(CONFIG_PATH.read_text())
    if type(settings["seed"]) is not int or settings["seed"] < 0:
        raise ValueError("seed必须为非负整数")
    if type(settings["total_timesteps"]) is not int or settings["total_timesteps"] <= 0:
        raise ValueError("训练步数必须为正整数")
    config = load_config()
    config["seed"] = settings["seed"]
    config["environment"].update(settings["environment"])
    config["environment"]["target_mode"] = "fixed"
    return config, settings


def main():
    config, settings = load_training_config()
    training = settings["training"]
    budget = settings["total_timesteps"]
    name = f"SAC_{budget}_{config['seed']}"
    model_path = ROOT / "models/sac/fixed_3m" / (name + ".zip")
    output = ROOT / "results/simple_vehicle/sac_fixed_3m/train" / name
    if model_path.exists() or output.exists():
        raise FileExistsError(f"已有模型或训练结果，不会覆盖：{model_path} / {output}")
    model_path.parent.mkdir(parents=True, exist_ok=True)
    output.mkdir(parents=True, exist_ok=False)
    torch.set_num_threads(training["cpu_threads"])

    with (output / "run.log").open("w") as log:
        write_sac_log(log, config, settings, __file__, config_path=CONFIG_PATH)
        log.write(f"训练配置：{CONFIG_PATH.relative_to(ROOT)}\n")
        log.write(f"训练配置SHA256：{hashlib.sha256(CONFIG_PATH.read_bytes()).hexdigest()}\n")
        log.write("从头训练单个模型，不加载历史模型，不自动测试或绘图。\n")
        log.flush()
        env = SpeedControlEnv(config=config)
        try:
            check_env(env)
            env = Monitor(env, filename=str(output / "episodes.monitor.csv"),
                          info_keywords=("target_order",))
            model = SAC(
                policy="MlpPolicy",
                env=env,
                seed=config["seed"],
                device=training["device"],
                learning_rate=training["learning_rate"],
                buffer_size=training["buffer_size"],
                learning_starts=training["learning_starts"],
                batch_size=training["batch_size"],
                gamma=training["gamma"],
                tau=training["tau"],
                train_freq=training["train_freq"],
                gradient_steps=training["gradient_steps"],
                ent_coef=training["ent_coef"],
                policy_kwargs={"net_arch": training["net_arch"]},
                verbose=1,
            )
            model.experiment_config = config
            model.sac_config = settings
            model.scenario_name = "fixed_3m"
            print(f"固定目标{config['environment']['target_speed_m_s']} m/s，"
                  f"seed={config['seed']}，训练{budget}步。", flush=True)
            print(f"训练结果：{output}", flush=True)
            model.learn(total_timesteps=budget, log_interval=1)
            if model.num_timesteps != budget:
                raise RuntimeError("实际训练步数与配置不一致")
            model.training_budget = budget
            model.save(model_path)
            log.write(f"完成训练{model.num_timesteps}步；模型：{model_path}\n")
        except Exception as error:
            log.write(f"训练未完成：{error}\n")
            raise
        finally:
            env.close()
    print(f"模型已保存：{model_path}", flush=True)


if __name__ == "__main__":
    main()
