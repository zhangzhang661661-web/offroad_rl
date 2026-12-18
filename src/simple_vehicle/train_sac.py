"""SAC训练与模型保存。"""

from datetime import datetime

import numpy as np
import torch
import yaml
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from stable_baselines3 import SAC
from stable_baselines3.common.monitor import Monitor
from stable_baselines3.common.env_checker import check_env

from .common_tools import write_sac_log
from .env import SpeedControlEnv
from .model import CONFIG_DIR, ROOT, load_config


def main():
    # 1. 读取配置
    config = load_config()
    settings = yaml.safe_load((CONFIG_DIR / "sac.yaml").read_text())
    training = settings["training"]

    # 2. 创建结果目录
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    output = ROOT / "results/simple_vehicle/sac_train" / timestamp
    output.mkdir(parents=True)

    torch.set_num_threads(training["cpu_threads"])

    with (output / "run.log").open("w") as log:

        write_sac_log(log, config, settings, __file__)

        # 3. 创建训练环境
        env = SpeedControlEnv(config=config)

        try:
            check_env(env)

            env = Monitor(
                env,
                filename=str(output / "episodes.monitor.csv")
            )

            # 4. 创建SAC模型
            model = SAC(
                policy="MlpPolicy",  # 无默认值，必须指定
                env=env,  # 无默认值，必须指定
                seed=config["seed"],  # 默认参数：None
                device=training["device"],  # 默认参数："auto"
                learning_rate=training["learning_rate"],  # 默认参数：0.0003
                buffer_size=training["buffer_size"],  # 默认参数：1_000_000
                learning_starts=training["learning_starts"],  # 默认参数：100
                batch_size=training["batch_size"],  # 默认参数：256
                gamma=training["gamma"],  # 默认参数：0.99
                tau=training["tau"],  # 默认参数：0.005
                train_freq=training["train_freq"],  # 默认参数：1
                gradient_steps=training["gradient_steps"],  # 默认参数：1
                ent_coef=training["ent_coef"],  # 默认参数："auto"
                policy_kwargs={"net_arch": training["net_arch"]},  # 默认None，隐藏层[256,256]
                verbose=1,  # 默认参数：0
            )

            # 保存配置，供后续测试使用
            model.experiment_config = config
            model.sac_config = settings

            # 5. 开始训练
            print(f"训练目录：{output}", flush=True)

            log.write(f"开始训练：{training['total_timesteps']}步；训练预算不代表已收敛。\n")
            log.flush()

            model.learn(
                total_timesteps=training["total_timesteps"],
                log_interval=1
            )

            # 6. 保存模型
            model.save(output / "model.zip")

            # 7. 绘制训练奖励曲线
            steps = np.cumsum(env.get_episode_lengths())
            rewards = env.get_episode_rewards()

            fig, ax = plt.subplots(figsize=(8, 4))

            ax.plot(steps, rewards, marker="o")
            ax.set_xlabel("Training steps")
            ax.set_ylabel("Episode return")
            ax.grid(True, alpha=0.3)

            fig.tight_layout()
            fig.savefig(output / "learning_curve.png", dpi=150)
            plt.close(fig)

            log.write(
                f"训练完成：{model.num_timesteps}步。"
                "模型已保存，需单独运行test_sac。\n"
            )

        except Exception as error:
            log.write(f"训练失败：{error}\n")
            raise

        finally:
            env.close()

    print(f"模型：{output / 'model.zip'}", flush=True)


if __name__ == "__main__":
    main()
