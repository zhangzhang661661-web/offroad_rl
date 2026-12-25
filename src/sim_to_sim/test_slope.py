"""恒定5°、10°坡道迁移；复用平地接口，冻结原有SAC网络。"""
import argparse
from copy import deepcopy
import hashlib
import json
import math
import os
import subprocess
import xml.etree.ElementTree as ET

import torch
import yaml
from stable_baselines3 import SAC

from src.simple_vehicle.comparison_tools import run_trial, write_csv, write_log
from src.simple_vehicle.model import ROOT
from src.randomization.test_common import format_times, write_metrics_csv
from .test_flat import prepare_cases, run_gazebo, evaluate

CONFIG = ROOT / "configs/sim_to_sim/slope.yaml"
OUTPUT = ROOT / "results/sim_to_sim"


def check_scene(case):
    """从碰撞平面的法向量核对坡角，确认车头沿上坡方向。"""
    world = ET.parse(ROOT / case["scene"]).getroot().find("world")
    normal = world.findtext("model[@name='ground']/link/collision/geometry/plane/normal")
    nx, ny, nz = map(float, normal.split())
    angle = math.degrees(math.atan2(-nx, nz))
    if nz <= 0 or abs(ny) > 1e-12 or not math.isclose(angle, case["slope_deg"], abs_tol=1e-8):
        raise ValueError(f"碰撞坡角与配置不符：{case['scene']}")
    pose = list(map(float, world.findtext("include/pose").split()))
    if not math.isclose(pose[4], -math.radians(angle), abs_tol=1e-8):
        raise ValueError(f"车辆初始俯仰与坡面不符：{case['scene']}")
    return angle


def run_seed(settings, seed):
    settings = deepcopy(settings)
    settings["training_seeds"] = [seed]
    base, cases = prepare_cases(settings)
    # 仅读取已保存的训练配置，再改变测试坡度；不修改网络权重。
    base["vehicle"]["slope_deg"] = settings["slope_deg"]
    output = OUTPUT / f"slope{settings['slope_deg']:g}" / f"SAC_seed{seed}_test"
    output.mkdir(parents=True, exist_ok=False)
    print(f"开始{settings['slope_deg']:g}°、seed {seed}，结果：{output}", flush=True)
    sources = [CONFIG, ROOT / "src/sim_to_sim/test_slope.py", ROOT / "src/sim_to_sim/test_flat.py",
               ROOT / "src/sim_to_sim/gazebo.py", ROOT / "src/sim_to_sim/control_service.py",
               ROOT / settings["scene"], ROOT / "models/four_wheel/model.sdf",
               ROOT / "models/four_wheel/FourWheelSystem.cc", ROOT / "build/libFourWheelSystem.so",
               ROOT / "src/simple_vehicle/model.py", ROOT / "src/simple_vehicle/env.py",
               ROOT / "src/simple_vehicle/common_tools.py", ROOT / "src/simple_vehicle/comparison_tools.py",
               ROOT / "src/randomization/test_common.py", ROOT / "src/mismatch/metrics.py"]
    records = []
    with (output / "run.log").open("w") as log:
        write_log(log, {
            "settings": settings, "experiment_config": base,
            "gazebo": subprocess.check_output(["/usr/bin/gz", "sim", "--versions"], text=True).strip(),
            "slope": "slope_deg来自碰撞平面法向量；正值上坡；body pitch抬头为负，CSV单位rad",
            "policy": "冻结、确定性预测；观测为[v, v_ref, v_ref-v, previous_action]，不调用learn",
            "mapping": "每轮drive=max(a,0)*5，brake=max(-a,0)*5；控制周期0.02 s",
            "contact": "原始1=报告轮地接触，0=未报告，-1=未知；不滤波或人为改值",
            "models": {str(c["path"].relative_to(ROOT)): hashlib.sha256(c["path"].read_bytes()).hexdigest()
                       for c in cases if c["path"]},
        }, sources)
        for case in cases:
            name = case["controller"]
            folder = output / name
            folder.mkdir()
            policy = SAC.load(case["path"], device="cpu") if case["path"] else None
            python_rows = run_trial(name if policy is None else "sac", base, policy)[0]
            for row in python_rows:
                row["slope_deg"] = settings["slope_deg"]
            write_csv(folder / "python.csv", python_rows)
            gazebo_rows = run_gazebo(case, base, settings, policy, folder)
            for row in gazebo_rows:
                row["slope_deg"] = settings["slope_deg"]
            write_csv(folder / "timeseries.csv", gazebo_rows)
            metrics = {}
            for platform, rows in (("python", python_rows), ("gazebo", gazebo_rows)):
                metrics[platform] = format_times(evaluate(rows, settings))
                records.append({"controller": name, "training_seed": case["training_seed"],
                                "slope_deg": settings["slope_deg"], "platform": platform, **metrics[platform]})
            (folder / "metrics.json").write_text(json.dumps(metrics, indent=2)+"\n")
            write_metrics_csv(output / "model_metrics.csv", records)
            message = f"完成{settings['slope_deg']:g}°，seed {seed}，{name}，Gazebo RMSE={metrics['gazebo']['speed_rmse_m_s']:.4f} m/s"
            print(message, flush=True)
            log.write(message+"\n")
            log.flush()


def main():
    settings = yaml.safe_load(CONFIG.read_text())
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--slope", type=int, choices=[case["slope_deg"] for case in settings["scenes"]],
                        required=True, help="选择本次测试的恒定坡角")
    parser.add_argument("--gui", action="store_true", help="打开Gazebo窗口")
    args = parser.parse_args()
    settings["gui"] = args.gui
    scenes = [case for case in settings.pop("scenes") if case["slope_deg"] == args.slope]
    for case in scenes:
        check_scene(case)
        for seed in settings["training_seeds"]:
            output = OUTPUT / f"slope{case['slope_deg']:g}" / f"SAC_seed{seed}_test"
            if output.exists():
                parser.error(f"已有结果，不会覆盖：{output}。已有数据可运行plot_slope{args.slope}.sh绘图。")
    # 每条轨迹新建服务器重置物理状态；通信和步进方式与平地相同。
    os.environ["GZ_PARTITION"] = f"offroad_transfer_slope_{os.getpid()}"
    os.environ["GZ_SIM_RESOURCE_PATH"] = str(ROOT / "models")
    os.environ["GZ_SIM_SYSTEM_PLUGIN_PATH"] = str(ROOT / "build")
    torch.set_num_threads(settings["cpu_threads"])
    for case in scenes:
        current = {**settings, **case, "slope_deg": check_scene(case)}
        for seed in settings["training_seeds"]:
            run_seed(current, seed)


if __name__ == "__main__":
    main()
