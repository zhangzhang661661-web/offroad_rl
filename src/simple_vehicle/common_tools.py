"""PI/PID控制器，以及共用的实验运行、数据记录、指标和绘图。"""
import csv
from datetime import datetime
import hashlib
import importlib.metadata
import json
import math
import os
from pathlib import Path
import platform
import statistics
import subprocess
import tempfile
from copy import deepcopy

import gymnasium as gym
import numpy as np
import yaml

from .env import SpeedControlEnv
from .model import CONFIG_FILES, ROOT, load_config


class TorquePI:
    """PI控制器：输出归一化动作，正值驱动、负值制动。"""

    def __init__(self, gains, dt, max_drive_nm, max_brake_nm):
        self.kp, self.ki = gains["kp"], gains["ki"]
        if any(not math.isfinite(v) or v < 0 for v in (self.kp, self.ki)) or gains.get("kd", 0) != 0:
            raise ValueError("PI增益必须有限且非负，微分增益必须为0")
        if any(not math.isfinite(v) or v <= 0 for v in (dt, max_drive_nm, max_brake_nm)):
            raise ValueError("控制周期和驱动、制动限幅必须为正")
        self.dt = dt
        self.max_drive_nm = max_drive_nm
        self.max_brake_nm = max_brake_nm
        self.reset()

    def reset(self):
        self.integral = 0.0

    def update(self, error):
        if not math.isfinite(error):
            raise ValueError("速度误差必须为有限数值")
        candidate = self.integral + error*self.dt
        torque = self.kp*error + self.ki*candidate
        # 达到限幅且误差继续推向饱和方向时，不累积积分。
        if ((torque > self.max_drive_nm and error > 0)
                or (torque < -self.max_brake_nm and error < 0)):
            candidate = self.integral
        torque = self.kp*error + self.ki*candidate
        torque = max(-self.max_brake_nm, min(self.max_drive_nm, torque))
        self.integral = candidate
        return torque/(self.max_drive_nm if torque >= 0 else self.max_brake_nm)


class TorquePID:
    """PID控制器：在PI基础上加入误差微分，保留条件积分抗饱和。"""

    def __init__(self, gains, dt, max_drive_nm, max_brake_nm):
        self.kp, self.ki, self.kd = (gains[key] for key in ("kp", "ki", "kd"))
        if any(not math.isfinite(v) or v < 0 for v in (self.kp, self.ki, self.kd)):
            raise ValueError("PI/PID增益必须有限且非负")
        if any(not math.isfinite(v) or v <= 0 for v in (dt, max_drive_nm, max_brake_nm)):
            raise ValueError("控制周期和驱动、制动限幅必须为正")
        self.dt = dt
        self.max_drive_nm = max_drive_nm
        self.max_brake_nm = max_brake_nm
        self.reset()

    def reset(self):
        self.integral = 0.0
        self.previous_error = None

    def update(self, error):
        if not math.isfinite(error):
            raise ValueError("速度误差必须为有限数值")
        # 首步微分为0，避免把初始化的目标误差作为一次跳变。
        derivative = 0.0 if self.previous_error is None else (error-self.previous_error)/self.dt
        candidate = self.integral + error*self.dt
        torque = self.kp*error + self.ki*candidate + self.kd*derivative
        if ((torque > self.max_drive_nm and error > 0)
                or (torque < -self.max_brake_nm and error < 0)):
            candidate = self.integral
        torque = self.kp*error + self.ki*candidate + self.kd*derivative
        torque = max(-self.max_brake_nm, min(self.max_drive_nm, torque))
        self.integral = candidate
        self.previous_error = error
        return torque/(self.max_drive_nm if torque >= 0 else self.max_brake_nm)


def run_controller(name, config, output):
    env = SpeedControlEnv()
    if env.config != config:
        env.close()
        raise RuntimeError("运行期间配置发生变化，请重新运行以保持对照一致")
    settings = config["baselines"]
    p = config["vehicle"]
    if name == "pi":
        controller = TorquePI(settings[name], p["control_dt_s"], p["max_drive_nm"], p["max_brake_nm"])
    else:
        controller = TorquePID(settings[name], p["control_dt_s"], p["max_drive_nm"], p["max_brake_nm"])
    rows = []
    try:
        observation, initial = env.reset(seed=config["seed"])
        controller.reset()
        previous_action = 0.0
        for i in range(env.max_steps):
            # 只读取环境提供的观测，不用模型内部状态替代控制器输入。
            action = controller.update(float(observation[2]))
            command_time = initial["time_s"] if i == 0 else rows[-1]["time_s"]
            observation, reward, terminated, truncated, info = env.step(np.array([action], dtype=np.float32))
            assert env.observation_space.contains(observation) and math.isfinite(reward)
            assert not terminated and truncated == (i == env.max_steps-1)
            applied = info["action"]
            rows.append({"command_time_s": command_time, **info, "reward": reward,
                         "action_rate_per_s": (applied-previous_action)/p["control_dt_s"],
                         "terminated": terminated, "truncated": truncated})
            previous_action = applied
    finally:
        env.close()
    with (output/"timeseries.csv").open("w", newline="") as file:
        writer = csv.DictWriter(file, rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    metrics = calculate_metrics(rows, config)
    (output/"metrics.json").write_text(json.dumps(metrics, indent=2)+"\n")
    return rows, metrics


def percentage_metrics(rows, config):
    """按目标速度计算百分比；目标为0时相对误差不适用，返回None。"""
    settings = config["baselines"]
    if settings.get("relative_error_bands_percent", [2.0, 5.0]) != [2.0, 5.0]:
        raise ValueError("本项目统一报告2%和5%误差带")
    duration = config["environment"]["duration_s"]
    windows = {}
    for name, key in (("end", "success_window_s"), ("steady", "steady_window_s")):
        window = [row for row in rows if float(row["command_time_s"]) >= duration-settings[key]-1e-9]
        if not window:
            raise ValueError("指标时间窗内没有采样数据")
        errors = []
        for row in window:
            target, speed = float(row["target_speed_m_s"]), float(row["speed_m_s"])
            if not math.isfinite(target) or not math.isfinite(speed):
                raise ValueError("目标或实际速度包含无效数值")
            if target == 0:
                errors = None
                break
            errors.append(abs(speed-target)/abs(target)*100)
        windows[name] = errors
    maximum = max(windows["end"]) if windows["end"] is not None else None
    return {
        "end_max_abs_speed_error_percent": maximum,
        "steady_mean_abs_speed_error_percent": (statistics.mean(windows["steady"])
                                                if windows["steady"] is not None else None),
        "tracking_within_2_percent_at_end": None if maximum is None else maximum <= 2.0+1e-12,
        "tracking_within_5_percent_at_end": None if maximum is None else maximum <= 5.0+1e-12,
    }


def calculate_metrics(rows, config):
    """PI、PID和SAC使用同一套速度跟踪指标。"""
    settings = config["baselines"]
    duration = config["environment"]["duration_s"]
    steady = [row for row in rows if row["command_time_s"] >= duration-settings["steady_window_s"]-1e-9]
    metrics = {
        "speed_rmse_m_s": math.sqrt(statistics.mean(row["speed_error_m_s"]**2 for row in rows)),
        "max_abs_speed_error_m_s": max(abs(row["speed_error_m_s"]) for row in rows),
        "peak_speed_m_s": max(row["speed_m_s"] for row in rows),
        "final_speed_m_s": rows[-1]["speed_m_s"],
        "steady_mean_abs_speed_error_m_s": statistics.mean(abs(row["speed_error_m_s"]) for row in steady),
        "saturation_fraction": statistics.mean(abs(row["action"]) >= 1-1e-7 for row in rows),
        "mean_abs_action_rate_per_s": statistics.mean(abs(row["action_rate_per_s"]) for row in rows),
        "traction_limited_fraction": statistics.mean(row["traction_limited_fraction"] for row in rows),
        "total_reward": sum(row["reward"] for row in rows),
        **percentage_metrics(rows, config),
    }
    return metrics


def plot_curves(data, config, output):
    with tempfile.TemporaryDirectory(prefix="offroad-baseline-plot-") as cache:
        os.environ["MPLCONFIGDIR"] = cache
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, axes = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
        duration = config["environment"]["duration_s"]
        reference = next(iter(data.values()))
        axes[0].step([row["command_time_s"] for row in reference]+[duration],
                     [row["target_speed_m_s"] for row in reference]+[reference[-1]["target_speed_m_s"]],
                     where="post", linestyle="--", label="Target speed")
        for name, rows in data.items():
            color = {"pi": "tab:orange", "pid": "tab:green", "sac": "tab:purple"}[name]
            axes[0].plot([0]+[row["time_s"] for row in rows],
                         [config["environment"]["initial_speed_m_s"]]+[row["speed_m_s"] for row in rows],
                         label=name.upper(), color=color)
            axes[1].step([row["command_time_s"] for row in rows]+[duration],
                         [row["action"] for row in rows]+[rows[-1]["action"]], where="post", label=name.upper(), color=color)
        axes[0].set_ylabel("Speed (m/s)")
        axes[1].set_ylabel("Action (+ drive, - brake)")
        axes[1].set_ylim(-1.05, 1.05)
        axes[1].set_xlabel("Time (s)")
        for ax in axes:
            ax.grid(True, alpha=.3)
            ax.legend(loc="best")
        fig.tight_layout()
        fig.savefig(output/"curves.png", dpi=150)
        plt.close(fig)


def run_experiment(name):
    if name not in ("pi", "pid"):
        raise ValueError("仅支持PI或PID基线")
    config = load_config()
    settings = config["baselines"]
    duration = config["environment"]["duration_s"]
    for key in ("steady_window_s", "success_window_s"):
        if not math.isfinite(settings[key]) or not 0 < settings[key] <= duration:
            raise ValueError("指标时间窗必须为正且不超过实验时长")
    if settings["relative_error_bands_percent"] != [2.0, 5.0]:
        raise ValueError("本项目统一报告2%和5%误差带")
    output = ROOT/"results/simple_vehicle"/(name+"_loop")/datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    output.mkdir(parents=True)
    paths = (*CONFIG_FILES, ROOT/"src/simple_vehicle/model.py", ROOT/"src/simple_vehicle/env.py",
             ROOT/f"src/simple_vehicle/{name}_loop.py", Path(__file__).resolve())
    metadata = {"python": platform.python_version(), "gymnasium": gym.__version__, "numpy": np.__version__,
                "pyyaml": yaml.__version__, "matplotlib": importlib.metadata.version("matplotlib"),
                "seed": config["seed"], "random_sampling": False,
                "git_commit": subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip(),
                "sha256": {str(path.relative_to(ROOT)): hashlib.sha256(path.read_bytes()).hexdigest() for path in paths}}
    with (output/"run.log").open("w") as log:
        # 只记录本次控制器使用的参数；不复制另一控制器和检查工况。
        experiment_config = {"controller": name, "vehicle": config["vehicle"],
                             "seed": config["seed"], "environment": config["environment"],
                             "gains": settings[name],
                             "evaluation": {key: value for key, value in settings.items() if key not in ("pi", "pid")}}
        log.write("=== 实验配置（YAML） ===\n")
        log.write(yaml.safe_dump(experiment_config, allow_unicode=True, sort_keys=False))
        log.write("\n=== 版本和代码记录（JSON） ===\n")
        log.write(json.dumps(metadata, indent=2, ensure_ascii=False)+"\n")
        log.write("\n=== 运行记录 ===\n")
        log.flush()
        try:
            rows, metrics = run_controller(name, config, output)
            log.write(f"{name.upper()}：{len(rows)}步，末速度{metrics['final_speed_m_s']:.6f} m/s。\n")
            plot_curves({name: rows}, config, output)
            log.write("独立运行当前控制器，使用共用环境、配置和动作映射；未自动调参。\n")
            for percent in (2, 5):
                log.write(f"末段±{percent}%：{metrics[f'tracking_within_{percent}_percent_at_end']}。\n")
        except Exception as error:
            log.write(f"基线运行失败：{error}\n")
            raise
    print(f"{name.upper()}: RMSE={metrics['speed_rmse_m_s']:.4f} m/s，"
          f"末速度={metrics['final_speed_m_s']:.4f} m/s，"
          f"±2%={metrics['tracking_within_2_percent_at_end']}，±5%={metrics['tracking_within_5_percent_at_end']}")
    print(f"结果：{output}")


def write_sac_log(log, config, settings, program, config_path=None):
    """将SAC实际配置、版本和代码校验值写入同一日志。"""
    config_path = (ROOT/"configs/simple_vehicle/sac_tuning/original_reward_1/sac.yaml"
                   if config_path is None else Path(config_path))
    paths = (*CONFIG_FILES, config_path,
             ROOT/"src/simple_vehicle/model.py", ROOT/"src/simple_vehicle/env.py",
             Path(__file__).resolve(), Path(program).resolve())
    versions = {name: importlib.metadata.version(name)
                for name in ("gymnasium", "numpy", "PyYAML", "torch", "stable-baselines3")}
    record = {"python": platform.python_version(), "versions": versions,
              "seed": config["seed"],
              "git_commit": subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip(),
              "sha256": {str(path.relative_to(ROOT)): hashlib.sha256(path.read_bytes()).hexdigest() for path in paths}}
    log.write("=== 实验配置（YAML） ===\n")
    log.write(yaml.safe_dump({"vehicle": config["vehicle"], "environment": config["environment"],
                             "seed": config["seed"], "sac": settings,
                             "evaluation": {**{k: v for k, v in config["baselines"].items()
                                                if k not in ("pi", "pid", "speed_tolerance_m_s")},
                                            "relative_error_bands_percent": [2.0, 5.0]}},
                            allow_unicode=True, sort_keys=False))
    log.write("\n=== 当前版本和代码记录（JSON） ===\n"+json.dumps(record, indent=2)+"\n")
    log.flush()


def sac_jobs(settings):
    """列出模型清单，不运行训练；默认2×10×3=60个。"""
    plan = settings["experiment"]
    scenarios, seeds, budgets = plan["scenarios"], plan["seeds"], plan["budgets"]
    if not scenarios or len(set(scenarios)) != len(scenarios) or any(s not in ("fixed_3m", "random_segments") for s in scenarios):
        raise ValueError("工况只能选择fixed_3m、random_segments，且不能重复")
    if not seeds or len(set(seeds)) != len(seeds) or any(type(s) is not int or s < 0 for s in seeds):
        raise ValueError("训练seed必须为不重复的非负整数")
    if not budgets or budgets != sorted(set(budgets)) or any(type(b) is not int or b <= 0 for b in budgets):
        raise ValueError("预算必须为严格递增的正整数")
    steps, segment = plan["episode_steps"], plan["segment_steps"]
    speeds = plan["target_speeds_m_s"]
    if (type(steps) is not int or type(segment) is not int or steps <= 0 or segment <= 0
            or segment*len(speeds) != steps or len(set(speeds)) != len(speeds)
            or any(not math.isfinite(v) or v < 0 for v in speeds)
            or any(b % steps for b in budgets)):
        raise ValueError("回合、分段步数或预算无效，预算须包含完整回合")
    if not math.isfinite(plan["fixed_target_speed_m_s"]) or plan["fixed_target_speed_m_s"] < 0:
        raise ValueError("固定目标速度必须为非负有限值")
    return [(scenario, seed, budget) for scenario in scenarios for seed in seeds for budget in budgets]


def sac_paths(scenario, seed, budget):
    name = f"SAC_{budget}_{seed}"
    suffix = Path(scenario)/str(budget)/name
    model = ROOT/"models/sac/sac_tuning/original_reward_1"/scenario/str(budget)/(name+".zip")
    train = ROOT/"results/simple_vehicle/sac_tuning/original_reward_1/train"/suffix
    test = ROOT/"results/simple_vehicle/sac_tuning/original_reward_1/legacy_test"/suffix
    return model, train, test


def make_sac_config(base, settings, scenario, seed):
    config = deepcopy(base)
    plan = settings["experiment"]
    env = config["environment"]
    config["seed"] = seed
    env["duration_s"] = plan["episode_steps"]*config["vehicle"]["control_dt_s"]
    env["target_speed_m_s"] = plan["fixed_target_speed_m_s"]
    env["target_mode"] = "fixed" if scenario == "fixed_3m" else "random_segments"
    if scenario == "random_segments":
        env["segment_steps"] = plan["segment_steps"]
        env["target_speeds_m_s"] = list(plan["target_speeds_m_s"])
    return config
