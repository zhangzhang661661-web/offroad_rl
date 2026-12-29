"""第三步模型平地迁移测试：Python换新模型，Gazebo仍运行原车与原场景。"""
from copy import deepcopy
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import numpy as np
import torch
import yaml
from stable_baselines3 import SAC

from src.simple_vehicle.common_tools import TorquePI, TorquePID
from src.simple_vehicle.comparison_tools import write_csv, write_log
from src.simple_vehicle.model import ROOT
from src.randomization.test_common import format_times, write_metrics_csv
from .test_flat import prepare_cases, run_gazebo, evaluate
from .wheel_step3_friction_env import WheelStep3FrictionEnv

CONFIG = ROOT / "configs/sim_to_sim/wheel_step3_flat.yaml"
OUTPUT = ROOT / "results/sim_to_sim/wheel_step3_flat"


def run_python_flat(name, config, policy, settings):
    """原平地任务只替换Python车辆；独立闭环，不使用Gazebo速度推进。"""
    p = config["vehicle"]
    world = ET.parse(ROOT / settings["scene"]).getroot().find("world")
    plane = world.find("model[@name='ground']/link/collision/geometry/plane")
    if plane is None or list(map(float, plane.findtext("normal").split())) != [0, 0, 1]:
        raise ValueError("当前平地测试需要水平plane场景")
    length = float(plane.findtext("size").split()[0])
    initial_x = float(world.findtext("include/pose").split()[0])
    profile = [(-length / 2, length / 2, settings["python_traction_coefficient"])]
    env = WheelStep3FrictionEnv(config, profile, initial_x)
    controller = None
    if name in ("pi", "pid"):
        cls = TorquePI if name == "pi" else TorquePID
        controller = cls(config["baselines"][name], p["control_dt_s"], p["max_drive_nm"], p["max_brake_nm"])
    rows = []
    try:
        observation, initial = env.reset(seed=config["seed"])
        for step in range(env.max_steps):
            action = (policy.predict(observation, deterministic=True)[0] if controller is None else
                      np.array([controller.update(float(observation[2]))], dtype=np.float32))
            speed_before = initial["speed_m_s"] if step == 0 else rows[-1]["speed_m_s"]
            observation, reward, terminated, truncated, info = env.step(action)
            if (not np.isfinite(observation).all() or not math.isfinite(reward)
                    or terminated or truncated != (step == env.max_steps - 1)):
                raise RuntimeError("Python平地测试出现无效状态或提前结束")
            rows.append({"command_time_s": round(step * p["control_dt_s"], 2),
                         "speed_before_m_s": speed_before, **info, "reward": reward,
                         "terminated": terminated, "truncated": truncated})
    finally:
        env.close()
    return rows


def run_seed(settings, seed):
    settings = deepcopy(settings)
    settings["training_seeds"] = [seed]
    output = OUTPUT / f"SAC_seed{seed}_test"
    base, cases = prepare_cases(settings)
    python_config = deepcopy(base)
    parameters = yaml.safe_load((ROOT / settings["python_vehicle_config"]).read_text())
    for key, value in base["vehicle"].items():
        if parameters[key] != value:
            raise ValueError(f"更换Python模型时不得同时改变原车辆参数：{key}")
    python_config["vehicle"] = parameters
    python_config["rear_traction_coefficients"] = [settings["python_traction_coefficient"]]
    output.mkdir(parents=True, exist_ok=False)
    print(f"开始seed {seed}，结果：{output}", flush=True)
    sources = [CONFIG, Path(__file__), ROOT / "src/sim_to_sim/test_flat.py", ROOT / "src/sim_to_sim/gazebo.py",
               ROOT / "src/sim_to_sim/control_service.py", ROOT / settings["scene"],
               ROOT / "models/four_wheel/model.sdf", ROOT / "models/four_wheel/FourWheelSystem.cc",
               ROOT / "build/libFourWheelSystem.so", ROOT / "src/simple_vehicle/env.py",
               ROOT / "src/simple_vehicle/model.py", ROOT / "src/simple_vehicle/common_tools.py",
               ROOT / "src/simple_vehicle/comparison_tools.py", ROOT / "src/randomization/test_common.py",
               ROOT / "src/mismatch/metrics.py", ROOT / settings["python_vehicle_config"],
               ROOT / "src/sim_to_sim/wheel_model.py", ROOT / "src/sim_to_sim/wheel_step3_friction_env.py",
               ROOT / "src/sim_to_sim/wheel_step2_friction_env.py", ROOT / "src/sim_to_sim/friction_tools.py"]
    records = []
    with (output / "run.log").open("w") as log:
        write_log(log, {"settings": settings, "experiment_config": base,
                       "python_experiment_config": python_config,
                       "python_assumption": "第三步四轮独立转速及准静态载荷模型，平地前后轮系数均取1.0为近似测试值；"
                                            "Gazebo仍为原车和路面mu=0.8，两平台每组分别重新闭环运行。",
                       "gazebo": subprocess.check_output(["/usr/bin/gz", "sim", "--versions"], text=True).strip(),
                       "policy": "冻结、确定性预测，不调用learn；观测为[v, v_ref, v_ref-v, a_previous]的float32原值",
                       "mapping": "每轮drive=max(a,0)*5；brake=max(-a,0)*5；每20个物理步刷新并确认8条指令",
                       "contact": "原始0表示未报告轮地接触，不能仅据此判断实际离地；不滤波物理步的0",
                       "models": {str(c["path"].relative_to(ROOT)): hashlib.sha256(c["path"].read_bytes()).hexdigest()
                                  for c in cases if c["path"]}}, sources)
        for case in cases:
            name, seed = case["controller"], case["training_seed"]
            folder = output / name
            folder.mkdir(parents=True)
            policy = SAC.load(case["path"], device="cpu") if case["path"] else None
            python_rows = run_python_flat(name, python_config, policy, settings)
            write_csv(folder / "python.csv", python_rows)
            gazebo_rows = run_gazebo(case, base, settings, policy, folder)
            metrics = {}
            for platform, rows in (("python", python_rows), ("gazebo", gazebo_rows)):
                metrics[platform] = format_times(evaluate(rows, settings))
                records.append({"controller": name, "training_seed": seed, "platform": platform, **metrics[platform]})
            (folder / "metrics.json").write_text(json.dumps(metrics, indent=2)+"\n")
            write_metrics_csv(output / "model_metrics.csv", records)
            message = f"完成 {name} seed={seed}，Gazebo RMSE={metrics['gazebo']['speed_rmse_m_s']:.4f} m/s"
            print(message, flush=True)
            log.write(message+"\n")
            log.flush()
    print(f"结果：{output}", flush=True)


def main():
    settings = yaml.safe_load(CONFIG.read_text())
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--gui", action="store_true", help="打开Gazebo窗口，依次测试配置中的全部seed")
    settings["gui"] = parser.parse_args().gui
    existing = [OUTPUT / f"SAC_seed{seed}_test" for seed in settings["training_seeds"]
                if (OUTPUT / f"SAC_seed{seed}_test").exists()]
    if existing:
        parser.error(f"已有结果，不会覆盖：{existing[0]}。已有数据可直接运行plot_wheel_step3_flat.sh绘图。")
    # 独立通信分区，避免影响用户已打开的Gazebo；子进程继承相同分区。
    os.environ["GZ_PARTITION"] = f"offroad_transfer_step3_flat_{os.getpid()}"
    os.environ["GZ_SIM_RESOURCE_PATH"] = str(ROOT / "models")
    os.environ["GZ_SIM_SYSTEM_PLUGIN_PATH"] = str(ROOT / "build")
    torch.set_num_threads(settings["cpu_threads"])
    for seed in settings["training_seeds"]:
        run_seed(settings, seed)


if __name__ == "__main__":
    main()
