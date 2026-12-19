"""加载训练好的模型，冻结策略、确定性测试，不调用learn。"""
import csv
from datetime import datetime
import hashlib
import json
import math
import os
from pathlib import Path
import tempfile

import torch
import yaml

from ...common_tools import calculate_metrics, plot_curves, write_sac_log
from ...env import SpeedControlEnv
from ...model import CONFIG_DIR, ROOT


def main():
    settings = yaml.safe_load((CONFIG_DIR / "sac_tuning/original_reward_1/sac.yaml").read_text())
    selected = settings["testing"]["model_path"]
    if selected is None:
        models = sorted((ROOT / "results/simple_vehicle/sac_tuning/original_reward_1/train").glob("*/model.zip"))
        if not models:
            raise RuntimeError("没有已保存的SAC模型，请先运行train_sac.sh")
        model_path = models[-1]
    else:
        model_path = ROOT / Path(selected)
    if not model_path.is_file():
        raise FileNotFoundError(model_path)
    output = ROOT / "results/simple_vehicle/sac_tuning/original_reward_1/legacy_test" / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    output.mkdir(parents=True)
    torch.set_num_threads(settings["training"]["cpu_threads"])
    with tempfile.TemporaryDirectory(prefix="offroad-sac-test-") as cache, (output / "run.log").open("w") as log:
        os.environ["MPLCONFIGDIR"] = cache
        from stable_baselines3 import SAC

        model = SAC.load(model_path, device="cpu")
        config = model.experiment_config
        write_sac_log(log, config, model.sac_config, __file__)
        log.write(f"测试模型：{model_path}\n模型SHA256：{hashlib.sha256(model_path.read_bytes()).hexdigest()}\n")
        log.write("使用模型保存的环境配置；predict(deterministic=True)，不更新参数。\n")
        log.flush()
        env = SpeedControlEnv(config=config)
        rows = []
        try:
            observation, initial = env.reset(seed=config["seed"])
            previous_action = 0.0
            for i in range(env.max_steps):
                action, _ = model.predict(observation, deterministic=True)
                command_time = initial["time_s"] if i == 0 else rows[-1]["time_s"]
                observation, reward, terminated, truncated, info = env.step(action)
                assert math.isfinite(reward) and not terminated and truncated == (i == env.max_steps-1)
                rows.append({"command_time_s": command_time, **info, "reward": reward,
                             "action_rate_per_s": (info["action"]-previous_action)/config["vehicle"]["control_dt_s"],
                             "terminated": terminated, "truncated": truncated})
                previous_action = info["action"]
            with (output / "timeseries.csv").open("w", newline="") as file:
                writer = csv.DictWriter(file, rows[0].keys())
                writer.writeheader()
                writer.writerows(rows)
            metrics = calculate_metrics(rows, config)
            (output / "metrics.json").write_text(json.dumps(metrics, indent=2)+"\n")
            plot_curves({"sac": rows}, config, output)
            log.write(f"测试完成：{len(rows)}步；RMSE={metrics['speed_rmse_m_s']:.6f} m/s。\n")
            log.write(f"±2%={metrics['tracking_within_2_percent_at_end']}，±5%={metrics['tracking_within_5_percent_at_end']}。\n")
        except Exception as error:
            log.write(f"测试失败：{error}\n")
            raise
        finally:
            env.close()
    print(f"SAC: RMSE={metrics['speed_rmse_m_s']:.4f} m/s，末速度={metrics['final_speed_m_s']:.4f} m/s，"
          f"±2%={metrics['tracking_within_2_percent_at_end']}，±5%={metrics['tracking_within_5_percent_at_end']}")
    print(f"结果：{output}")


if __name__ == "__main__":
    main()
