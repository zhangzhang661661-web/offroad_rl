"""共用比较工具：控制器运行、两项评价、CSV与复现日志。"""
import csv
import hashlib
import importlib.metadata
import json
import math
from pathlib import Path
import platform
import statistics
import subprocess

import numpy as np

from .common_tools import TorquePI, TorquePID
from .env import SpeedControlEnv
from .model import ROOT


def run_trial(name, config, policy):
    """每次新建并重置环境，目标切换时保留控制器历史。"""
    p = config["vehicle"]
    controller = None
    if name in ("pi", "pid"):
        cls = TorquePI if name == "pi" else TorquePID
        controller = cls(config["baselines"][name], p["control_dt_s"],
                         p["max_drive_nm"], p["max_brake_nm"])
    elif name != "sac":
        raise ValueError("控制器只能为pi、pid或sac")
    env = SpeedControlEnv(config=config)
    rows = []
    try:
        observation, initial = env.reset(seed=config["seed"])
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
                raise RuntimeError(f"{name}测试出现无效数值或提前结束")
            rows.append({"command_time_s": command_time, "speed_before_m_s": speed_before,
                         **info, "reward": reward, "terminated": terminated, "truncated": truncated})
    finally:
        env.close()
    metrics = {
        "speed_rmse_m_s": math.sqrt(statistics.mean(row["speed_error_m_s"]**2 for row in rows)),
        "saturation_fraction": statistics.mean(abs(row["action"]) >= 1-1e-7 for row in rows),
    }
    return rows, metrics


def write_csv(path, rows):
    with path.open("w", newline="") as file:
        writer = csv.DictWriter(file, rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)


def write_log(file, record, source_paths):
    """实际配置、版本和校验值集中保存，不附加其他评价标准。"""
    metadata = {
        "python": platform.python_version(),
        "versions": {name: importlib.metadata.version(name) for name in
                     ("gymnasium", "numpy", "PyYAML", "torch", "stable-baselines3")},
        "git_commit": subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip(),
        "sha256": {str(Path(path).relative_to(ROOT)): hashlib.sha256(Path(path).read_bytes()).hexdigest()
                   for path in source_paths},
        **record,
    }
    file.write(json.dumps(metadata, ensure_ascii=False, indent=2)+"\n")
    file.flush()
