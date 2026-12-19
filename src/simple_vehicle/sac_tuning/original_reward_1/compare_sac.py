"""固定速度SAC预算对比：只评价并保存数据，不训练、不绘图。"""
from copy import deepcopy
import csv
from datetime import datetime
import hashlib
import json
import math
import os
import statistics
import tempfile
import zipfile

import numpy as np
import torch
import yaml

from ...common_tools import calculate_metrics, sac_paths, write_sac_log
from ...env import SpeedControlEnv
from ...model import CONFIG_DIR, ROOT

METRICS = ("speed_rmse_m_s", "steady_mean_abs_speed_error_m_s", "overshoot_m_s",
           "mean_abs_action", "mean_abs_action_rate_per_s",
           "end_max_abs_speed_error_percent", "steady_mean_abs_speed_error_percent")


def write_csv(path, rows):
    with path.open("w", newline="") as file:
        writer = csv.DictWriter(file, rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)


def prepare_comparison(plan):
    """预先检查所有模型；车辆和奖励使用模型保存的配置，不悄悄替换。"""
    for key in ("budgets", "training_seeds"):
        values = plan[key]
        if (not values or len(set(values)) != len(values)
                or any(type(value) is not int or value < 1 for value in values)):
            raise ValueError(f"{key}必须为不重复的正整数列表")
    if type(plan["test_seed"]) is not int or plan["test_seed"] < 0:
        raise ValueError("test_seed必须为非负整数")
    if type(plan["cpu_threads"]) is not int or plan["cpu_threads"] < 1:
        raise ValueError("cpu_threads必须为正整数")
    jobs, reference = [], None
    for budget in plan["budgets"]:
        for seed in plan["training_seeds"]:
            path, _, _ = sac_paths("fixed_3m", seed, budget)
            if not path.is_file():
                raise FileNotFoundError(f"缺少模型：{path}")
            with zipfile.ZipFile(path) as archive:
                saved = json.loads(archive.read("data"))
            config = saved["experiment_config"]
            if (saved["num_timesteps"] != budget or saved["training_budget"] != budget
                    or saved["scenario_name"] != "fixed_3m" or config["seed"] != seed
                    or config["environment"].get("target_mode", "fixed") != "fixed"):
                raise ValueError(f"模型工况、步数或seed与名称不符：{path}")
            if reference is None:
                reference = deepcopy(config)
            if (config["vehicle"] != reference["vehicle"]
                    or config["environment"] != reference["environment"]):
                raise ValueError(f"车辆或任务配置不一致，不能直接对照：{path}")
            jobs.append((budget, seed, path))
    # 本轮只比较训练预算，目标、初速和时长保持与训练任务一致。
    for key in ("target_speed_m_s", "initial_speed_m_s", "duration_s"):
        if plan[key] != reference["environment"][key]:
            raise ValueError(f"对比配置的{key}与训练任务不一致")
    duration = plan["duration_s"]
    for key in ("steady_window_s", "success_window_s"):
        value = plan["evaluation"][key]
        if not math.isfinite(value) or not 0 < value <= duration:
            raise ValueError(f"评价时间窗无效：{key}")
    if plan["evaluation"]["relative_error_bands_percent"] != [2.0, 5.0]:
        raise ValueError("本项目统一报告2%和5%误差带")
    reference["seed"] = plan["test_seed"]
    reference["baselines"].update(plan["evaluation"])
    reference["baselines"].pop("speed_tolerance_m_s", None)
    return jobs, reference


def evaluate_model(path, budget, seed, config, plan, output,
                   config_path=CONFIG_DIR / "sac_tuning/original_reward_1/sac_comparison.yaml"):
    from stable_baselines3 import SAC

    output.mkdir(parents=True, exist_ok=False)
    with (output / "run.log").open("w") as log:
        try:
            policy = SAC.load(path, device="cpu")
            write_sac_log(log, config, policy.sac_config, __file__)
            log.write("\n=== 对比配置 ===\n"+yaml.safe_dump(plan, allow_unicode=True, sort_keys=False))
            log.write(f"配置SHA256：{hashlib.sha256(config_path.read_bytes()).hexdigest()}\n")
            log.write(f"模型：{path}\n模型SHA256：{hashlib.sha256(path.read_bytes()).hexdigest()}\n")
            log.write(f"训练seed={seed}；测试seed={config['seed']}；训练预算={budget}。\n")
            log.write("冻结策略，predict(deterministic=True)；没有learn调用。\n")
            log.flush()
            env = SpeedControlEnv(config=config)
            rows = []
            try:
                observation, initial = env.reset(seed=config["seed"])
                previous_action = 0.0
                dt = config["vehicle"]["control_dt_s"]
                for step in range(env.max_steps):
                    action, _ = policy.predict(observation, deterministic=True)
                    command_time = initial["time_s"] if step == 0 else rows[-1]["time_s"]
                    speed_before = initial["speed_m_s"] if step == 0 else rows[-1]["speed_m_s"]
                    observation, reward, terminated, truncated, info = env.step(action)
                    if (not np.isfinite(observation).all() or not math.isfinite(reward)
                            or terminated or truncated != (step == env.max_steps-1)):
                        raise RuntimeError("评价数值或回合结束步数异常")
                    rows.append({"command_time_s": command_time, "speed_before_m_s": speed_before,
                                 **info, "reward": reward,
                                 "action_rate_per_s": (info["action"]-previous_action)/dt,
                                 "terminated": terminated, "truncated": truncated})
                    previous_action = info["action"]
            finally:
                env.close()
            write_csv(output / "timeseries.csv", rows)
            metrics = calculate_metrics(rows, config)
            metrics["overshoot_m_s"] = max(0.0, metrics["peak_speed_m_s"]-plan["target_speed_m_s"])
            metrics["mean_abs_action"] = statistics.mean(abs(row["action"]) for row in rows)
            (output / "metrics.json").write_text(json.dumps(metrics, indent=2)+"\n")
            log.write(f"完成{len(rows)}步，RMSE={metrics['speed_rmse_m_s']:.6f} m/s；"
                      f"±2%={metrics['tracking_within_2_percent_at_end']}，"
                      f"±5%={metrics['tracking_within_5_percent_at_end']}。\n")
        except Exception as error:
            log.write(f"评价失败：{error}\n")
            raise
    print(f"SAC_{budget}_{seed}: RMSE={metrics['speed_rmse_m_s']:.4f} m/s；"
          f"±2%={metrics['tracking_within_2_percent_at_end']}；±5%={metrics['tracking_within_5_percent_at_end']}", flush=True)
    return metrics


def summarize(results, budgets):
    """先计算每个模型的指标，再汇总；标准差使用样本标准差。"""
    summary = []
    for budget in budgets:
        group = [row for row in results if row["budget"] == budget]
        record = {"budget": budget, "model_count": len(group),
                  "percentage_evaluable_count": sum(row["end_max_abs_speed_error_percent"] is not None for row in group),
                  "within_2_percent_count": sum(row["tracking_within_2_percent_at_end"] is True for row in group),
                  "within_5_percent_count": sum(row["tracking_within_5_percent_at_end"] is True for row in group)}
        for metric in METRICS:
            values = [row[metric] for row in group if row[metric] is not None]
            record[metric+"_mean"] = statistics.mean(values) if values else None
            record[metric+"_std"] = (statistics.stdev(values) if len(values) > 1 else 0.0) if values else None
        summary.append(record)
    return summary


def main():
    plan = yaml.safe_load((CONFIG_DIR / "sac_tuning/original_reward_1/sac_comparison.yaml").read_text())
    jobs, config = prepare_comparison(plan)
    torch.set_num_threads(plan["cpu_threads"])
    output = ROOT / "results/simple_vehicle/sac_tuning/original_reward_1/test/fixed_3m" / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    output.mkdir(parents=True, exist_ok=False)
    print(f"结果目录：{output}\n计划评价{len(jobs)}个模型，不训练、不绘图。", flush=True)
    results = []
    with tempfile.TemporaryDirectory(prefix="offroad-sac-compare-") as cache, (output / "run.log").open("w") as log:
        os.environ["MPLCONFIGDIR"] = cache
        log.write(yaml.safe_dump(plan, allow_unicode=True, sort_keys=False))
        log.write("同一训练seed的三个预算为配对检查点，不是30个独立训练seed。\n")
        log.write("本轮用于比较和选择预算，不自动挑选最好seed，也不代替后续独立验证。\n")
        log.flush()
        try:
            for budget, seed, path in jobs:
                relative = f"{budget}/SAC_{budget}_{seed}"
                metrics = evaluate_model(path, budget, seed, config, plan, output / relative)
                results.append({"budget": budget, "training_seed": seed,
                                "test_seed": config["seed"], "result_dir": relative, **metrics})
                log.write(f"已完成：{relative}\n")
                log.flush()
            write_csv(output / "model_metrics.csv", results)
            write_csv(output / "budget_summary.csv", summarize(results, plan["budgets"]))
            log.write("评价全部完成，汇总表已保存；请单独运行绘图程序。\n")
        except Exception as error:
            log.write(f"对比中断：{error}；保留已完成数据，不跳过失败模型。\n")
            raise
    print(f"完成：{output}", flush=True)


if __name__ == "__main__":
    main()
