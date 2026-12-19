"""批量训练：每类工况10个seed，在三个预算点保存模型，共60个。"""
import os
import shutil
import tempfile

import torch
import yaml

from ...common_tools import make_sac_config, sac_jobs, sac_paths, write_sac_log
from ...env import SpeedControlEnv
from ...model import CONFIG_DIR, load_config


def train_seed(base, settings, scenario, seed, paths=sac_paths):
    """同一种子连续训练，保存10k/20k/50k三个检查点，不重新预热。"""
    from stable_baselines3 import SAC
    from stable_baselines3.common.monitor import Monitor
    from stable_baselines3.common.env_checker import check_env

    config = make_sac_config(base, settings, scenario, seed)
    training = settings["training"]
    budgets = settings["experiment"]["budgets"]
    outputs = {}
    for budget in budgets:
        model_path, output, _ = paths(scenario, seed, budget)
        model_path.parent.mkdir(parents=True, exist_ok=True)
        output.mkdir(parents=True, exist_ok=False)
        outputs[budget] = output
    final_output = outputs[budgets[-1]]
    monitor_file = final_output / "episodes.monitor.csv"

    with (final_output / "run.log").open("w") as log:
        write_sac_log(log, config, settings, __file__)
        log.write(f"工况：{scenario}，训练seed：{seed}；连续训练并在{budgets}步保存。\n")
        log.flush()
        env = SpeedControlEnv(config=config)
        try:
            check_env(env)
            env = Monitor(env, filename=str(monitor_file), info_keywords=("target_order",))
            model = SAC(
                policy="MlpPolicy",  # 无默认值，必须指定；使用多层全连接网络处理状态向量
                env=env,  # 无默认值，必须指定；提供观测、执行动作并返回奖励的训练环境
                seed=config["seed"],  # 默认参数：None；设置随机种子，用于复现实验和比较不同训练
                device=training["device"],  # 默认参数："auto"；选择使用CPU还是GPU训练
                learning_rate=training["learning_rate"],  # 默认参数：0.0003；控制每次更新网络参数的幅度
                buffer_size=training["buffer_size"],  # 默认参数：1_000_000；经验池最多保存多少条状态转移记录
                learning_starts=training["learning_starts"],  # 默认参数：100；先随机采样多少步，再开始更新网络
                batch_size=training["batch_size"],  # 默认参数：256；每次更新从经验池抽取多少条记录
                gamma=training["gamma"],  # 默认参数：0.99；未来奖励的折扣系数，越接近1越重视长期收益
                tau=training["tau"],  # 默认参数：0.005；目标网络软更新比例，越小更新越缓慢
                train_freq=training["train_freq"],  # 默认参数：1；每采集多少个环境步，进行一轮训练
                gradient_steps=training["gradient_steps"],  # 默认参数：1；每轮训练进行多少次梯度更新
                ent_coef=training["ent_coef"],  # 默认参数："auto"；熵系数控制探索强度，auto表示自动调整
                policy_kwargs={"net_arch": training["net_arch"]},  # 默认None，隐藏层[256,256]；设置策略和价值网络的隐藏层结构
                verbose=1,  # 默认参数：0；控制日志输出，1表示打印训练进度
            )
            model.experiment_config = config
            model.sac_config = settings
            model.scenario_name = scenario
            previous_budget = 0
            for budget in budgets:
                print(f"训练 {scenario} / seed={seed} / 保存预算={budget}", flush=True)
                model.learn(total_timesteps=budget-previous_budget,
                            reset_num_timesteps=(previous_budget == 0), log_interval=1)
                if model.num_timesteps != budget:
                    raise RuntimeError("实际训练步数与保存预算不一致")
                model.training_budget = budget
                model_path, output, _ = paths(scenario, seed, budget)
                if output != final_output:
                    # Monitor每回合刷新文件，当前预算都是完整回合的整数倍。
                    shutil.copyfile(monitor_file, output / "episodes.monitor.csv")
                if output != final_output:
                    with (output / "run.log").open("w") as checkpoint_log:
                        write_sac_log(checkpoint_log, config, settings, __file__)
                        checkpoint_log.write(f"工况：{scenario}；训练seed：{seed}；实际训练{budget}步。\n")
                        checkpoint_log.write(f"模型：{model_path}\n同一种子连续训练的预算检查点，不是额外独立训练。\n")
                model.save(model_path)
                log.write(f"已保存{budget}步模型：{model_path}\n")
                log.flush()
                previous_budget = budget
        except Exception as error:
            log.write(f"训练失败：{error}\n")
            raise
        finally:
            env.close()


def main():
    base = load_config()
    settings = yaml.safe_load((CONFIG_DIR / "sac_tuning/original_reward_1/sac.yaml").read_text())
    jobs = sac_jobs(settings)
    # 先检查全部路径，避免运行到中途才发现同名数据。
    for scenario, seed, budget in jobs:
        model_path, output, _ = sac_paths(scenario, seed, budget)
        if model_path.exists() or output.exists():
            raise FileExistsError(f"已有模型或训练结果，不会覆盖：{model_path} / {output}")
    torch.set_num_threads(settings["training"]["cpu_threads"])
    print(f"计划保存{len(jobs)}个模型；每类每个seed训练到最大预算，沿途保存检查点。", flush=True)
    with tempfile.TemporaryDirectory(prefix="offroad-sac-train-") as cache:
        os.environ["MPLCONFIGDIR"] = cache
        for scenario in settings["experiment"]["scenarios"]:
            for seed in settings["experiment"]["seeds"]:
                train_seed(base, settings, scenario, seed)
    print(f"完成：已保存{len(jobs)}个模型。", flush=True)


if __name__ == "__main__":
    main()
