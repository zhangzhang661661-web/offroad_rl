"""第七阶段：低摩擦起步至高摩擦区，比较PI/PID与两类冻结SAC。"""
import argparse
from copy import deepcopy
import hashlib
import json
import math
import os
import subprocess
import tempfile
from pathlib import Path

import numpy as np
import torch
import yaml
from stable_baselines3 import SAC

from src.simple_vehicle.common_tools import TorquePI, TorquePID
from src.simple_vehicle.comparison_tools import write_csv, write_log
from src.simple_vehicle.model import ROOT
from src.randomization.test_common import format_times, write_metrics_csv
from .friction_tools import FrictionSpeedEnv, make_run_scene, load_scene, add_physical_fields
from .test_flat import prepare_cases, run_gazebo, evaluate

CONFIG = ROOT / "configs/sim_to_sim/mixed_friction.yaml"


def run_python(name, config, policy, profile, initial_x, env_class=FrictionSpeedEnv):
    env = env_class(config, profile, initial_x)
    p = config["vehicle"]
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
                raise RuntimeError("Python分段摩擦测试出现无效状态或提前结束")
            rows.append({"command_time_s": round(step * p["control_dt_s"], 2),
                         "speed_before_m_s": speed_before, **info, "reward": reward,
                         "terminated": terminated, "truncated": truncated})
    finally:
        env.close()
    return rows


def run_seed(settings, seed, road, profile, pose):
    settings = deepcopy(settings)
    settings["training_seeds"] = [seed]
    base, cases = prepare_cases(settings)
    python_config = deepcopy(base)
    env_class = FrictionSpeedEnv
    python_assumption = "每1 ms按自身车身x切换整车牵引上限；无独立轮速，不模拟跨界时前后轴分区及空转能量"
    friction_assumption = "Python牵引系数与SDF mu采用同数值名义近似，未经等效标定，不代表真实轮胎土壤系数"
    python_sources = []
    if settings.get("python_model") == "independent_wheels_step1":
        from src.sim_to_sim.wheel_step1_friction_env import WheelStep1FrictionEnv

        parameters = deepcopy(base["vehicle"])
        parameters.update(yaml.safe_load((ROOT / settings["python_vehicle_config"]).read_text()))
        for key, value in base["vehicle"].items():
            if parameters[key] != value:
                raise ValueError(f"第一步不得同时改变原有车辆参数：{key}")
        python_config["vehicle"] = parameters
        env_class = WheelStep1FrictionEnv
        python_assumption = ("第一步仅增加四轮独立转速，四轮均分m*g*cos(alpha)，不计算载荷转移；"
                             "沿用原环境每1 ms按车身X为整车查询同一牵引系数，不引入前后轴分区；"
                             "四维观测、动作映射和冻结网络不变，尚未等效标定接触参数")
        python_sources = [ROOT / settings["python_vehicle_config"], ROOT / "configs/simple_vehicle/vehicle.yaml",
                          ROOT / "src/sim_to_sim/wheel_model_step1.py",
                          ROOT / "src/sim_to_sim/wheel_step1_friction_env.py",
                          ROOT / "src/sim_to_sim/test_wheel_step1_mixed_friction.py"]
    elif settings.get("python_model") in ("independent_wheels_step2", "independent_wheels_step3"):
        from src.sim_to_sim.wheel_step2_friction_env import WheelStep2FrictionEnv

        parameters = yaml.safe_load((ROOT / settings["python_vehicle_config"]).read_text())
        for key, value in base["vehicle"].items():
            if parameters[key] != value:
                raise ValueError(f"第二步不得同时改变原有车辆参数：{key}")
        python_config["vehicle"] = parameters
        env_class = WheelStep2FrictionEnv
        python_assumption = ("第二步在独立轮速上加入准静态前后轴载荷转移，保留车轮自转角动量变化，"
                             "由接触力和力矩平衡联立求解支持力；不模拟车身俯仰/竖向运动或悬架；"
                             "仍每1 ms按车身X给整车查询同一系数，不引入前后轴分区，"
                             "四维观测、动作映射和冻结网络不变，尚未等效标定接触参数")
        python_sources = [ROOT / settings["python_vehicle_config"], ROOT / "src/sim_to_sim/wheel_model.py",
                          ROOT / "src/sim_to_sim/wheel_step2_friction_env.py",
                          ROOT / "src/sim_to_sim/test_wheel_step2_mixed_friction.py"]
        if settings["python_model"] == "independent_wheels_step3":
            from src.sim_to_sim.wheel_step3_friction_env import WheelStep3FrictionEnv

            python_config["rear_traction_coefficients"] = settings["python_rear_traction_coefficients"]
            env_class = WheelStep3FrictionEnv
            python_assumption = ("第三步沿用第二步的四轮独立转速、准静态载荷转移和每1 ms车身X路面查询；"
                                 "仅改变Python牵引系数；四维观测、动作映射和冻结网络不变；"
                                 "Python与Gazebo每组均重新独立闭环运行，不读取旧测试数据")
            friction_assumption = ("Python低摩擦区前轮0.21882010、后轮0.18870121，来自第一次1～5 N·m标定中"
                                   "各轮持续打滑组Fx/N的算术平均；高摩擦区四轮1.0为指定近似值。"
                                   "Gazebo路面仍为0.2/0.8，不声称完成制动或坡面标定，不代表真实轮胎土壤系数")
            python_sources.append(ROOT / "src/sim_to_sim/test_wheel_step3_mixed_friction.py")
            python_sources.append(ROOT / "src/sim_to_sim/wheel_step3_friction_env.py")
            python_sources.append(ROOT / "results/sim_to_sim/traction_calibration/summary.csv")
    if base["vehicle"]["physics_dt_s"] != .001:
        raise ValueError("当前分段摩擦场景的物理步长为1 ms")
    vehicle = json.loads((ROOT / "configs/vehicle.json").read_text())
    output = ROOT / settings["result_dir"] / f"SAC_seed{seed}_test"
    output.mkdir(parents=True, exist_ok=False)
    sources = [ROOT / settings["config_path"], ROOT / "src/sim_to_sim/test_mixed_friction.py", ROOT / "src/sim_to_sim/friction_tools.py",
               ROOT / "src/sim_to_sim/test_flat.py", ROOT / "src/sim_to_sim/gazebo.py",
               ROOT / "src/sim_to_sim/control_service.py", ROOT / settings["source_scene"], ROOT / "configs/vehicle.json",
               ROOT / "models/four_wheel/model.sdf", ROOT / "models/four_wheel/FourWheelSystem.cc",
               ROOT / "build/libFourWheelSystem.so", ROOT / "src/simple_vehicle/model.py",
               ROOT / "src/simple_vehicle/env.py", ROOT / "src/simple_vehicle/common_tools.py",
               ROOT / "src/simple_vehicle/comparison_tools.py", ROOT / "src/randomization/test_common.py",
               ROOT / "src/mismatch/metrics.py", ROOT / "src/longitudinal_control/mixed_friction/experiment.py"] + python_sources
    records = []
    with (output / "run.log").open("w") as log:
        write_log(log, {
            "settings": settings, "experiment_config": base, "python_experiment_config": python_config, "vehicle": vehicle,
            "gazebo": subprocess.check_output(["/usr/bin/gz", "sim", "--versions"], text=True).strip(),
            "road_x0_x1_sdf_mu": road, "python_x0_x1_traction_coefficient": profile, "initial_sdf_pose": pose,
            "runtime_scene_sdf": Path(settings["scene"]).read_text(),
            "runtime_scene_sha256": hashlib.sha256(Path(settings["scene"]).read_bytes()).hexdigest(),
            "policy": "冻结、确定性预测；Python与Gazebo分别独立闭环，均不调用learn",
            "python_assumption": python_assumption,
            "friction_assumption": friction_assumption,
            "events": "从Gazebo车身物理位姿和原车轴距估计轴心过界，按相邻20 ms样本插值；非接触斑精确过界时刻",
            "mapping": "观测[v,v_ref,v_ref-v,previous_action]；正驱动、负制动，满幅每轮5 N·m，控制周期20 ms",
            "contact": "1=报告接触，0=未报告，-1=未知；保存1 ms原始接触，不滤波或补值",
            "models": {str(c["path"].relative_to(ROOT)): hashlib.sha256(c["path"].read_bytes()).hexdigest()
                       for c in cases if c["path"]},
        }, sources)
        for case in cases:
            name = case["controller"]
            folder = output / name
            folder.mkdir()
            print(f"分段摩擦 seed {seed}：开始 {name}", flush=True)
            policy = SAC.load(case["path"], device="cpu") if case["path"] else None
            python_rows = run_python(name, python_config, policy, profile, pose[0], env_class)
            write_csv(folder / "python.csv", python_rows)
            rows = run_gazebo(case, base, settings, policy, folder, record_contacts=True)
            entries = add_physical_fields(rows, road, vehicle)
            write_csv(folder / "timeseries.csv", rows)
            (folder / "friction_entries.json").write_text(json.dumps(entries, indent=2) + "\n")
            metrics = {}
            for platform, samples in (("python", python_rows), ("gazebo", rows)):
                metrics[platform] = format_times(evaluate(samples, settings))
                records.append({"controller": name, "training_seed": case["training_seed"],
                                "platform": platform, **metrics[platform]})
            (folder / "metrics.json").write_text(json.dumps(metrics, indent=2) + "\n")
            write_metrics_csv(output / "model_metrics.csv", records)
            message = f"完成 seed {seed} / {name}，Gazebo RMSE={metrics['gazebo']['speed_rmse_m_s']:.4f} m/s，轴过界记录{len(entries)}条"
            print(message, flush=True)
            log.write(message + "\n")
            log.flush()
    print(f"结果：{output}", flush=True)


def main(config_path=CONFIG):
    settings = yaml.safe_load(config_path.read_text())
    settings["config_path"] = str(config_path.relative_to(ROOT))
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--gui", action="store_true", help="打开Gazebo，依次测试全部seed")
    settings["gui"] = parser.parse_args().gui
    for seed in settings["training_seeds"]:
        output = ROOT / settings["result_dir"] / f"SAC_seed{seed}_test"
        if output.exists():
            parser.error(f"已有结果，不会覆盖：{output}")
    os.environ["GZ_PARTITION"] = f"offroad_transfer_friction_{os.getpid()}"
    os.environ["GZ_SIM_RESOURCE_PATH"] = str(ROOT / "models")
    os.environ["GZ_SIM_SYSTEM_PLUGIN_PATH"] = str(ROOT / "build")
    torch.set_num_threads(settings["cpu_threads"])
    settings["source_scene"] = settings["scene"]
    with tempfile.TemporaryDirectory(prefix="offroad-transfer-friction-") as directory:
        settings["scene"] = str(make_run_scene(settings, Path(directory)))
        road, profile, pose = load_scene(settings)
        for seed in settings["training_seeds"]:
            run_seed(settings, seed, road, profile, pose)


if __name__ == "__main__":
    main()
