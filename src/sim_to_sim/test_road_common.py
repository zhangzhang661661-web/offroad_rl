"""两种box路线共用的第七阶段测试逻辑，不训练网络。"""
import argparse
from copy import deepcopy
import hashlib
import json
import math
import os
import subprocess

import numpy as np
import torch
import yaml
from stable_baselines3 import SAC

from src.simple_vehicle.common_tools import TorquePI, TorquePID
from src.simple_vehicle.comparison_tools import write_csv, write_log
from src.simple_vehicle.model import ROOT
from src.randomization.test_common import format_times, write_metrics_csv
from .road_tools import RoadSpeedEnv, load_road, road_angle
from .test_flat import prepare_cases, run_gazebo, evaluate



def run_python(name, config, policy, profile, initial_x):
    env = RoadSpeedEnv(config, profile, initial_x)
    p = config["vehicle"]
    controller = None
    if name in ("pi", "pid"):
        cls = TorquePI if name == "pi" else TorquePID
        controller = cls(config["baselines"][name], p["control_dt_s"], p["max_drive_nm"], p["max_brake_nm"])
    rows = []
    try:
        observation, initial = env.reset(seed=config["seed"])
        for step in range(env.max_steps):
            if controller is None:
                action = policy.predict(observation, deterministic=True)[0]
            else:
                action = np.array([controller.update(float(observation[2]))], dtype=np.float32)
            speed_before = initial["speed_m_s"] if step == 0 else rows[-1]["speed_m_s"]
            observation, reward, terminated, truncated, info = env.step(action)
            if (not np.isfinite(observation).all() or not math.isfinite(reward)
                    or terminated or truncated != (step == env.max_steps-1)):
                raise RuntimeError("Python路线测试出现无效状态或提前结束")
            rows.append({"command_time_s": round(step*p["control_dt_s"], 2),
                         "speed_before_m_s": speed_before, **info, "reward": reward,
                         "terminated": terminated, "truncated": truncated})
    finally:
        env.close()
    return rows


def run_seed(settings, seed, profile, pose):
    settings = deepcopy(settings)
    settings["training_seeds"] = [seed]
    base, cases = prepare_cases(settings)
    output = ROOT / settings["result_dir"] / f"SAC_seed{seed}_test"
    output.mkdir(parents=True, exist_ok=False)
    print(f"开始{settings['label']}，seed {seed}，结果：{output}", flush=True)
    sources = [ROOT / settings["config_file"], ROOT / f"src/sim_to_sim/test_{settings['case_name']}.py",
               ROOT / "src/sim_to_sim/test_road_common.py", ROOT / "src/sim_to_sim/road_tools.py",
               ROOT / "src/sim_to_sim/test_flat.py", ROOT / "src/sim_to_sim/gazebo.py",
               ROOT / "src/sim_to_sim/control_service.py", ROOT / settings["scene"],
               ROOT / "src/longitudinal_control/slope5_flat/pid_loop.py",
               ROOT / "models/four_wheel/model.sdf", ROOT / "models/four_wheel/FourWheelSystem.cc",
               ROOT / "build/libFourWheelSystem.so", ROOT / "src/simple_vehicle/model.py",
               ROOT / "src/simple_vehicle/env.py", ROOT / "src/simple_vehicle/common_tools.py",
               ROOT / "src/simple_vehicle/comparison_tools.py", ROOT / "src/randomization/test_common.py",
               ROOT / "src/mismatch/metrics.py"]
    records = []
    with (output / "run.log").open("w") as log:
        write_log(log, {
            "settings": settings, "experiment_config": base,
            "gazebo": subprocess.check_output(["/usr/bin/gz", "sim", "--versions"], text=True).strip(),
            "initial_sdf_pose": pose, "collision_profile_x_z_m": profile,
            "route": "坡角来自实际box碰撞顶面；两端各5米，段数由配置指定。Python每1 ms按自身x更新坡角",
            "python_assumption": "一维质点沿道路运动；无车身俯仰、独立轮速或接触状态；不模拟接缝冲击和离地",
            "policy": "冻结、确定性预测；Python与Gazebo分别闭环运行，不共享各自的速度或位置",
            "mapping": "观测[v,v_ref,v_ref-v,previous_action]；动作正驱动、负制动；每轮最大5 N·m",
            "contact": "Gazebo原始1=报告接触，0=未报告，-1=未知；不滤波物理步的0",
            "models": {str(c["path"].relative_to(ROOT)): hashlib.sha256(c["path"].read_bytes()).hexdigest()
                       for c in cases if c["path"]},
        }, sources)
        for case in cases:
            name = case["controller"]
            folder = output / name
            folder.mkdir()
            policy = SAC.load(case["path"], device="cpu") if case["path"] else None
            python_rows = run_python(name, base, policy, profile, pose[0])
            write_csv(folder / "python.csv", python_rows)
            gazebo_rows = run_gazebo(case, base, settings, policy, folder, record_contacts=True)
            for row in gazebo_rows:
                row["slope_deg"] = road_angle(profile, row["x_m"])
            write_csv(folder / "timeseries.csv", gazebo_rows)
            metrics = {}
            for platform, rows in (("python", python_rows), ("gazebo", gazebo_rows)):
                metrics[platform] = format_times(evaluate(rows, settings))
                records.append({"controller": name, "training_seed": case["training_seed"],
                                "platform": platform, **metrics[platform]})
            (folder / "metrics.json").write_text(json.dumps(metrics, indent=2)+"\n")
            write_metrics_csv(output / "model_metrics.csv", records)
            message = f"完成{settings['label']}，seed {seed}，{name}，Gazebo RMSE={metrics['gazebo']['speed_rmse_m_s']:.4f} m/s"
            print(message, flush=True)
            log.write(message+"\n")
            log.flush()


def run_test(config_path):
    settings = yaml.safe_load(config_path.read_text())
    settings["config_file"] = str(config_path.relative_to(ROOT))
    parser = argparse.ArgumentParser(description=settings["label"])
    parser.add_argument("--gui", action="store_true", help="打开Gazebo窗口")
    settings["gui"] = parser.parse_args().gui
    profile, pose = load_road(settings["scene"])
    if len(profile) != 2*settings["segments_per_transition"]+4:
        raise ValueError("SDF的过渡段数量与配置不一致")
    for seed in settings["training_seeds"]:
        output = ROOT / settings["result_dir"] / f"SAC_seed{seed}_test"
        if output.exists():
            parser.error(f"已有结果，不会覆盖：{output}")
    os.environ["GZ_PARTITION"] = f"offroad_transfer_{settings['case_name']}_{os.getpid()}"
    os.environ["GZ_SIM_RESOURCE_PATH"] = str(ROOT / "models")
    os.environ["GZ_SIM_SYSTEM_PLUGIN_PATH"] = str(ROOT / "build")
    torch.set_num_threads(settings["cpu_threads"])
    for seed in settings["training_seeds"]:
        run_seed(settings, seed, profile, pose)
