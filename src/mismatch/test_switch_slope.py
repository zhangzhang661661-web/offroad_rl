"""冻结Original SAC，测试平地—坡道；不训练网络。"""
from copy import deepcopy
import hashlib
import json
import math
import statistics
import zipfile

import numpy as np
import torch
import yaml
from stable_baselines3 import SAC

from src.simple_vehicle.comparison_tools import write_csv, write_log
from src.simple_vehicle.env import SpeedControlEnv
from src.simple_vehicle.model import ROOT
from .metrics import evaluate

CONFIG_PATH = ROOT / "configs/mismatch/test_switch_slope.yaml"
OUTPUT = ROOT / "results/mismatch/slope/switch"


def prepare_cases():
    settings = yaml.safe_load(CONFIG_PATH.read_text())
    seeds, slopes = settings["training_seeds"], settings["slope_degrees"]
    if not seeds or len(set(seeds)) != len(seeds):
        raise ValueError("模型seed不能为空或重复")
    if (not slopes or len(set(slopes)) != len(slopes) or 0.0 not in slopes
            or any(not math.isfinite(a) or not 0 <= a < 90 for a in slopes)):
        raise ValueError("坡角必须包含0°，且不重复、有限、在0～90°之间")
    enter = settings["enter_slope_time_s"]
    if not 0 < enter < settings["duration_s"]:
        raise ValueError("切换时间必须满足0 < 进坡 < 实验结束")
    if settings["target_speed_m_s"] <= 0 or settings["success_tolerance_percent"] <= 0:
        raise ValueError("目标速度和成功容差必须为正")
    cases, reference = [], None
    for seed in seeds:
        path = ROOT / settings["model_dir"] / f"SAC_{settings['training_steps']}_{seed}.zip"
        with zipfile.ZipFile(path) as archive:
            saved = json.loads(archive.read("data"))
        base = saved["experiment_config"]
        if (saved["seed"] != seed or base["seed"] != seed
                or saved["num_timesteps"] != settings["training_steps"]
                or saved["training_budget"] != settings["training_steps"]):
            raise ValueError(f"模型seed或训练步数不一致：{path}")
        conditions = (base["vehicle"], base["environment"], saved["sac_config"]["training"])
        if reference is not None and conditions != reference:
            raise ValueError("三个模型的训练条件不一致")
        reference = conditions
        dt = base["vehicle"]["control_dt_s"]
        if any(not math.isclose(round(t/dt)*dt, t, rel_tol=0, abs_tol=1e-9)
               for t in (enter, settings["duration_s"])):
            raise ValueError("切换时间及实验时长必须对齐控制周期")
        for slope in slopes:
            config = deepcopy(base)
            config["seed"] = settings["test_seed"]
            config["environment"].update(target_mode="fixed", duration_s=settings["duration_s"],
                                         target_speed_m_s=settings["target_speed_m_s"],
                                         initial_speed_m_s=settings["initial_speed_m_s"])
            config["vehicle"]["slope_deg"] = 0.0
            cases.append({"training_seed": seed, "slope_deg": slope,
                          "model_path": path, "config": config})
    return settings, cases


def run_switch(config, policy, slope_deg, settings):
    """仅改变模型坡角；车速仍由受力积分得到，观测和动作映射不变。"""
    env = SpeedControlEnv(config=config)
    dt = config["vehicle"]["control_dt_s"]
    enter_step = round(settings["enter_slope_time_s"]/dt)
    rows = []
    try:
        observation, _ = env.reset(seed=config["seed"])
        for step in range(env.max_steps):
            slope = slope_deg if step >= enter_step else 0.0
            # 同步更新角度参数和模型实际用于受力计算的弧度值。
            env.model.parameters["slope_deg"] = slope
            env.model.slope = math.radians(slope)
            speed_before = env.model.speed_m_s
            action, _ = policy.predict(observation, deterministic=True)
            observation, reward, terminated, truncated, info = env.step(action)
            if (not np.isfinite(observation).all() or not math.isfinite(reward)
                    or terminated or truncated != (step == env.max_steps-1)):
                raise RuntimeError("测试出现无效数值或提前结束")
            rows.append({"command_time_s": step*dt, "speed_before_m_s": speed_before,
                         "slope_deg": slope, **info, "reward": reward,
                         "terminated": terminated, "truncated": truncated})
    finally:
        env.close()
    return rows


def evaluate_switch(rows, settings):
    """保留全程指标，另取进坡后至结束的区间评价，0°也用同一窗口。"""
    metrics = evaluate(rows, settings)
    dt = rows[0]["time_s"]-rows[0]["command_time_s"]
    start = round(settings["enter_slope_time_s"]/dt)
    errors = [abs(r["speed_error_m_s"]) for r in rows[start:]]
    metrics.update(
        slope_speed_rmse_m_s=math.sqrt(statistics.mean(e*e for e in errors)),
        slope_max_abs_speed_error_m_s=max(errors),
        slope_final_abs_speed_error_m_s=errors[-1],
    )
    return metrics


def main():
    settings, cases = prepare_cases()
    if OUTPUT.exists():
        raise FileExistsError(f"已有结果，不会覆盖：{OUTPUT}")
    torch.set_num_threads(settings["cpu_threads"])
    OUTPUT.mkdir(parents=True, exist_ok=False)
    sources = [CONFIG_PATH, ROOT / "src/mismatch/test_switch_slope.py",
               ROOT / "src/mismatch/metrics.py", ROOT / "src/simple_vehicle/model.py",
               ROOT / "src/simple_vehicle/env.py", ROOT / "src/simple_vehicle/comparison_tools.py"]
    records, policy, current_seed = [], None, None
    with (OUTPUT / "run.log").open("w") as log:
        write_log(log, {
            "settings": settings,
            "assumption": "一维时间切换坡角，无三维道路几何或轮地碰撞；其余车辆参数不变",
            "evaluation": "保留全程指标；slope_指标仅取进坡后至结束，0°使用同一时间窗。成功仅按终点配置容差判断，整体稳定时间不等于进坡恢复时间",
            "force": "drive/brake_per_wheel_nm为每轮扭矩指令；mean_contact_force_n为模型限幅后控制周期平均纵向接触力",
            "policy": "冻结、确定性预测，不调用learn；每组独立重置，中途不重置车速或上一动作",
            "models": {str(seed): hashlib.sha256(next(c["model_path"] for c in cases
                       if c["training_seed"] == seed).read_bytes()).hexdigest()
                       for seed in settings["training_seeds"]},
            "cases": [{**c, "model_path": str(c["model_path"].relative_to(ROOT))} for c in cases],
        }, sources)
        try:
            for case in cases:
                seed, slope = case["training_seed"], case["slope_deg"]
                if seed != current_seed:
                    policy = SAC.load(case["model_path"], device="cpu")
                    current_seed = seed
                rows = run_switch(case["config"], policy, slope, settings)
                metrics = evaluate_switch(rows, settings)
                folder = OUTPUT / f"SAC_seed{seed}_test" / f"slope_{slope:g}deg"
                folder.mkdir(parents=True)
                write_csv(folder / "timeseries.csv", rows)
                (folder / "metrics.json").write_text(json.dumps(metrics, indent=2)+"\n")
                records.append({"training_seed": seed, "slope_deg": slope, **metrics})
                message = f"seed={seed}，切换坡度={slope:g}°，坡道段RMSE={metrics['slope_speed_rmse_m_s']:.4f} m/s，成功={metrics['task_success']}"
                print(message, flush=True)
                log.write(message+"\n")
                log.flush()
            write_csv(OUTPUT / "model_metrics.csv", records)
            summary = []
            for slope in settings["slope_degrees"]:
                selected = [r for r in records if r["slope_deg"] == slope]
                means = {f"mean_{key}": (statistics.mean(r[key] for r in selected)
                         if all(r[key] is not None for r in selected) else None)
                         for key in metrics if key != "task_success"}
                summary.append({"slope_deg": slope, **means,
                                "success_rate": statistics.mean(r["task_success"] for r in selected)})
            write_csv(OUTPUT / "summary.csv", summary)
        except Exception as error:
            log.write(f"测试未完成：{error}\n")
            raise
    print(f"结果：{OUTPUT}", flush=True)


if __name__ == "__main__":
    main()
