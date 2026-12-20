"""相同条件比较PI、PID和单个SAC，仅保存测试数据与指标。"""
from copy import deepcopy
import csv
import hashlib
import json
import math
import statistics
import zipfile

import numpy as np
import torch
import yaml
from stable_baselines3 import SAC

from .common_tools import TorquePI, TorquePID, calculate_metrics, write_sac_log
from .env import SpeedControlEnv
from .model import CONFIG_DIR, ROOT

CONFIG_PATH = CONFIG_DIR / "compare_fixed_3m.yaml"
OUTPUT = ROOT / "results/simple_vehicle/sac_fixed_3m/comparison"


def write_csv(path, rows):
    with path.open("w", newline="") as file:
        writer = csv.DictWriter(file, rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)


def prepare_comparison(config_path=CONFIG_PATH):
    plan = yaml.safe_load(config_path.read_text())
    if type(plan["test_seed"]) is not int or plan["test_seed"] < 0:
        raise ValueError("测试seed必须为非负整数")
    if type(plan["cpu_threads"]) is not int or plan["cpu_threads"] < 1:
        raise ValueError("CPU线程数必须为正整数")
    target_speed = plan["target_speed_m_s"]
    if not math.isfinite(target_speed) or target_speed < 0:
        raise ValueError("目标速度必须为有限的非负数")
    model_path = ROOT / plan["model_path"]
    if not model_path.is_file():
        raise FileNotFoundError(f"找不到SAC模型，请先运行训练程序：{model_path}")
    with zipfile.ZipFile(model_path) as archive:
        saved = json.loads(archive.read("data"))
    config = deepcopy(saved["experiment_config"])
    task = config["environment"]
    if (saved["scenario_name"] != "fixed_3m" or task.get("target_mode", "fixed") != "fixed"
            or task["initial_speed_m_s"] != 0.0
            or task["duration_s"] != 20.0):
        raise ValueError("本次比较要求固定目标模式、初速0、时长20秒")
    if saved["num_timesteps"] != saved["training_budget"]:
        raise ValueError("模型实际训练步数与记录不一致")
    task["target_speed_m_s"] = target_speed
    if "target_schedule" in plan:
        task.update(target_mode="scheduled", duration_s=plan["duration_s"],
                    target_schedule=deepcopy(plan["target_schedule"]))
    evaluation = plan["evaluation"]
    for name in ("steady_window_s", "success_window_s"):
        if not math.isfinite(evaluation[name]) or not 0 < evaluation[name] <= task["duration_s"]:
            raise ValueError("指标时间窗必须为正且不超过测试时长")
    if evaluation["relative_error_bands_percent"] != [2.0, 5.0]:
        raise ValueError("本次分别报告2%和5%误差带")
    config["seed"] = plan["test_seed"]
    for name in ("pi", "pid"):
        config["baselines"][name] = yaml.safe_load((CONFIG_DIR / f"{name}_loop.yaml").read_text())
    config["baselines"].pop("speed_tolerance_m_s", None)
    config["baselines"].update(evaluation)
    return plan, config, saved, model_path


def run_trial(name, config, policy):
    p = config["vehicle"]
    controller = None
    if name in ("pi", "pid"):
        controller_class = TorquePI if name == "pi" else TorquePID
        controller = controller_class(config["baselines"][name], p["control_dt_s"],
                                      p["max_drive_nm"], p["max_brake_nm"])
        controller.reset()
    env = SpeedControlEnv(config=config)
    rows = []
    try:
        observation, initial = env.reset(seed=config["seed"])
        previous_action = 0.0
        for step in range(env.max_steps):
            if controller is None:
                action, _ = policy.predict(observation, deterministic=True)
            else:
                action = np.array([controller.update(float(observation[2]))], dtype=np.float32)
            command_time = initial["time_s"] if step == 0 else rows[-1]["time_s"]
            speed_before = initial["speed_m_s"] if step == 0 else rows[-1]["speed_m_s"]
            observation, reward, terminated, truncated, info = env.step(action)
            if (not np.isfinite(observation).all() or not math.isfinite(reward)
                    or terminated or truncated != (step == env.max_steps-1)):
                raise RuntimeError(f"{name}的数值或测试结束步数异常")
            rows.append({"command_time_s": command_time, "speed_before_m_s": speed_before,
                         **info, "reward": reward,
                         "action_rate_per_s": (info["action"]-previous_action)/p["control_dt_s"],
                         "terminated": terminated, "truncated": truncated})
            previous_action = info["action"]
    finally:
        env.close()
    metrics = calculate_metrics(rows, config)
    if config["environment"].get("target_mode", "fixed") == "fixed":
        metrics["overshoot_m_s"] = max(0.0, metrics["peak_speed_m_s"]-config["environment"]["target_speed_m_s"])
    metrics["mean_abs_action"] = statistics.mean(abs(row["action"]) for row in rows)
    return rows, metrics


def segment_metrics(rows, config):
    """按指令开始时间划分阶跃段，评价窗口相对于每段结束时间。"""
    task = config["environment"]
    schedule = task["target_schedule"]
    records = []
    dt = config["vehicle"]["control_dt_s"]
    for index, segment in enumerate(schedule):
        start = segment["start_time_s"]
        end = schedule[index+1]["start_time_s"] if index+1 < len(schedule) else task["duration_s"]
        if any(config["baselines"][key] > end-start for key in ("steady_window_s", "success_window_s")):
            raise ValueError("逐段评价时间窗不能超过该段时长")
        selected = [row for row in rows
                    if round(start/dt) <= round(row["command_time_s"]/dt) < round(end/dt)]
        local_config = deepcopy(config)
        local_config["environment"]["duration_s"] = end
        metrics = calculate_metrics(selected, local_config)
        metrics["mean_abs_action"] = statistics.mean(abs(row["action"]) for row in selected)
        records.append({"segment": index+1, "start_time_s": start, "end_time_s": end,
                        "target_speed_m_s": segment["target_speed_m_s"], **metrics})
    return records


def main(config_path=CONFIG_PATH, output=OUTPUT):
    plan, config, saved, model_path = prepare_comparison(config_path)
    if output.exists():
        raise FileExistsError(f"已有比较结果，不会覆盖：{output}")
    torch.set_num_threads(plan["cpu_threads"])
    policy = SAC.load(model_path, device="cpu")
    output.mkdir(parents=True, exist_ok=False)
    summary = []
    segments = []
    with (output / "run.log").open("w") as log:
        write_sac_log(log, config, saved["sac_config"], __file__, config_path=config_path)
        log.write(f"SAC模型：{model_path}\n模型SHA256：{hashlib.sha256(model_path.read_bytes()).hexdigest()}\n")
        log.write(f"SAC训练seed={saved['experiment_config']['seed']}，训练{saved['num_timesteps']}步。\n")
        log.write(f"三者使用相同测试seed={plan['test_seed']}及模型保存的车辆和奖励配置。\n")
        log.write(f"测试目标读取YAML：{config['environment']['target_speed_m_s']} m/s；"
                  f"模型训练目标：{saved['experiment_config']['environment']['target_speed_m_s']} m/s。\n")
        scheduled = config["environment"].get("target_mode") == "scheduled"
        if scheduled:
            log.write(f"阶跃时间表：{config['environment']['target_schedule']}\n")
            log.write("逐段指标见segment_metrics.csv；metrics.csv中的末段窗口仅指最后一段。\n")
        log.write(f"PI参数：{config['baselines']['pi']}\nPID参数：{config['baselines']['pid']}\n")
        log.write("冻结SAC策略，使用确定性预测，不调用learn。每个控制器单独重置环境。\n")
        log.write("最后2秒逐点统计2%和5%，最后4秒计算稳态误差；单模型对照不代表多seed总体性能。\n")
        log.flush()
        try:
            for name in ("pi", "pid", "sac"):
                folder = output / name
                folder.mkdir()
                rows, metrics = run_trial(name, config, policy)
                write_csv(folder / "timeseries.csv", rows)
                (folder / "metrics.json").write_text(json.dumps(metrics, indent=2)+"\n")
                summary.append({"controller": name.upper(), **metrics})
                if scheduled:
                    segments.extend({"controller": name.upper(), **record}
                                    for record in segment_metrics(rows, config))
                message = (f"{name.upper()}：RMSE={metrics['speed_rmse_m_s']:.4f} m/s，"
                           f"±2%={metrics['tracking_within_2_percent_at_end']}，"
                           f"±5%={metrics['tracking_within_5_percent_at_end']}")
                log.write(message+"\n")
                log.flush()
                print(message, flush=True)
            write_csv(output / "metrics.csv", summary)
            if scheduled:
                write_csv(output / "segment_metrics.csv", segments)
        except Exception as error:
            log.write(f"比较未完成：{error}\n")
            raise
    print(f"结果：{output}", flush=True)


if __name__ == "__main__":
    main()
