"""平地迁移测试：冻结SAC，与相同接口的PI/PID比较。"""
from copy import deepcopy
import argparse
import hashlib
import json
import os
import subprocess
import zipfile

import numpy as np
import torch
import yaml
from stable_baselines3 import SAC

from src.simple_vehicle.common_tools import TorquePI, TorquePID
from src.simple_vehicle.comparison_tools import run_trial, write_csv, write_log
from src.simple_vehicle.model import ROOT
from src.randomization.test_common import calculate_metrics, format_times, write_metrics_csv

CONFIG = ROOT / "configs/sim_to_sim/flat.yaml"
OUTPUT = ROOT / "results/sim_to_sim/flat"


def prepare_cases(settings):
    """读取所选seed的两个模型，核对接口和标准车辆。"""
    cases, reference = [], None
    for seed in settings["training_seeds"]:
        for name, directory in (("original_sac", "original_model_dir"),
                                ("full_random_sac", "randomized_model_dir")):
            path = ROOT / settings[directory] / f"SAC_{settings['training_steps']}_{seed}.zip"
            with zipfile.ZipFile(path) as archive:
                saved = json.loads(archive.read("data"))
            config = saved["experiment_config"]
            signature = (config["vehicle"], config["environment"], saved["sac_config"]["training"])
            if reference is not None and signature != reference:
                raise ValueError("待测模型的标准车辆或训练设置不一致")
            if saved["seed"] != seed or saved["num_timesteps"] != settings["training_steps"]:
                raise ValueError(f"模型seed或训练步数不符：{path}")
            reference = signature
            cases.append({"controller": name, "training_seed": seed, "path": path})
    base = deepcopy(config)
    base["seed"] = settings["test_seed"]
    base["environment"].update(target_mode="fixed", duration_s=settings["duration_s"],
                               target_speed_m_s=settings["target_speed_m_s"],
                               initial_speed_m_s=settings["initial_speed_m_s"])
    for name in ("pi", "pid"):
        base["baselines"][name] = settings[name]
    p = base["vehicle"]
    vehicle = json.loads((ROOT / "configs/vehicle.json").read_text())
    for key, physical in (("chassis_mass_kg", "chassis_mass"), ("wheel_mass_kg", "wheel_mass"),
                          ("wheel_radius_m", "wheel_radius"), ("max_drive_nm", "max_drive_nm"),
                          ("max_brake_nm", "max_brake_nm"),
                          ("brake_regularization_rad_s", "brake_regularization_rad_s")):
        if p[key] != vehicle[physical]:
            raise ValueError(f"训练车辆与Gazebo车辆配置不符：{key}")
    if p["control_dt_s"] != settings["control_dt_s"] or p["slope_deg"] != 0:
        raise ValueError("控制周期不一致，或训练参考车辆不是平地")
    return base, [{"controller": n, "training_seed": "", "path": None} for n in ("pi", "pid")]+cases


def run_gazebo(case, config, settings, policy, folder, record_contacts=False):
    from .gazebo import GazeboFlat, WHEELS

    p, name = config["vehicle"], case["controller"]
    controller = None
    if name in ("pi", "pid"):
        cls = TorquePI if name == "pi" else TorquePID
        controller = cls(settings[name], p["control_dt_s"], p["max_drive_nm"], p["max_brake_nm"])
    bridge = GazeboFlat(settings, p, folder / "gazebo.log")
    rows, previous, contact_rows = [], 0.0, []
    try:
        speed = bridge.reset()
        for i in range(round(settings["duration_s"]/settings["control_dt_s"])):
            target = settings["target_speed_m_s"]
            observation = np.array([speed, target, target-speed, previous], dtype=np.float32)
            if controller is None:
                action = float(policy.predict(observation, deterministic=True)[0][0])
            else:
                action = float(np.float32(controller.update(float(observation[2]))))
            sample = bridge.step(action)
            row = {"command_time_s": round(i*settings["control_dt_s"], 2),
                   "time_s": round(bridge.time_ns/1e9, 2), "speed_before_m_s": speed,
                   "observation_speed_m_s": float(observation[0]), "previous_action": previous,
                   "target_speed_m_s": target, "speed_m_s": sample["speed"],
                   "speed_error_m_s": target-sample["speed"], "action": action,
                   "mapping_error_nm": sample["mapping_error"]}
            row.update(zip(("x_m", "y_m", "z_m", "roll_rad", "pitch_rad", "yaw_rad"), sample["pose"]))
            for j, wheel in enumerate(WHEELS):
                row.update({f"drive_{wheel}_nm": sample["drive"], f"brake_{wheel}_nm": sample["brake"],
                            f"applied_{wheel}_nm": sample["state"][j],
                            f"omega_{wheel}_rad_s": sample["state"][j+4],
                            f"contact_{wheel}": sample["contact"][j]})
            rows.append(row)
            speed, previous = sample["speed"], action
            if (i+1) % 250 == 0:
                print(f"{name} seed={case['training_seed']}：{row['time_s']:.0f} s，速度={speed:.4f} m/s", flush=True)
    finally:
        bridge.close()
        if rows:
            write_csv(folder / "timeseries.csv", rows)
        if record_contacts:
            # 直接保存已有的1 ms回调记录；缺失值留空，不用20 ms数据补值。
            with bridge.condition:
                for ns in range(bridge.physics_ns, bridge.time_ns+1, bridge.physics_ns):
                    values = bridge.data["contact"].get(ns, (None,)*4)
                    pose = bridge.data["pose"].get(ns, (None,)*6)
                    contact_rows.append({"time_s": ns/1e9, "x_m": pose[0],
                                         **dict(zip((f"contact_{w}" for w in WHEELS), values))})
            if contact_rows:
                write_csv(folder / "wheel_contact.csv", contact_rows)
    checks = {"reset": "每次新建Gazebo服务器，重新加载原场景；不设置车速或位姿",
              "initial_speed_m_s": rows[0]["speed_before_m_s"],
              "control_dt_s": settings["control_dt_s"], "physics_steps_per_action": bridge.steps,
              "sample_count": len(rows), "commands_confirmed": True,
              "max_mapping_error_nm": max(r["mapping_error_nm"] for r in rows),
              "max_abs_pitch_rad": max(abs(r["pitch_rad"]) for r in rows),
              "contact_zero_samples": {w: sum(r[f"contact_{w}"] == 0 for r in rows) for w in WHEELS},
              "contact_unknown_samples": {w: sum(r[f"contact_{w}"] < 0 for r in rows) for w in WHEELS}}
    if record_contacts:
        checks["contact_detail_dt_s"] = bridge.physics_ns/1e9
        checks["contact_detail_rows"] = len(contact_rows)
        checks["contact_detail_missing_rows"] = sum(any(r[f"contact_{w}"] is None for w in WHEELS)
                                                     for r in contact_rows)
    (folder / "interface_checks.json").write_text(json.dumps(checks, ensure_ascii=False, indent=2)+"\n")
    return rows


def evaluate(rows, settings):
    return {**calculate_metrics(rows, settings),
            "final_speed_m_s": rows[-1]["speed_m_s"],
            "final_abs_speed_error_m_s": abs(rows[-1]["speed_error_m_s"])}


def run_seed(settings, seed):
    settings = deepcopy(settings)
    settings["training_seeds"] = [seed]
    output = OUTPUT / f"SAC_seed{seed}_test"
    base, cases = prepare_cases(settings)
    output.mkdir(parents=True, exist_ok=False)
    print(f"开始seed {seed}，结果：{output}", flush=True)
    sources = [CONFIG, ROOT / "src/sim_to_sim/test_flat.py", ROOT / "src/sim_to_sim/gazebo.py",
               ROOT / "src/sim_to_sim/control_service.py", ROOT / settings["scene"],
               ROOT / "models/four_wheel/model.sdf", ROOT / "models/four_wheel/FourWheelSystem.cc",
               ROOT / "build/libFourWheelSystem.so", ROOT / "src/simple_vehicle/env.py",
               ROOT / "src/simple_vehicle/model.py", ROOT / "src/simple_vehicle/common_tools.py",
               ROOT / "src/simple_vehicle/comparison_tools.py", ROOT / "src/randomization/test_common.py",
               ROOT / "src/mismatch/metrics.py"]
    records = []
    with (output / "run.log").open("w") as log:
        write_log(log, {"settings": settings, "experiment_config": base,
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
            python_rows = run_trial(name if policy is None else "sac", base, policy)[0]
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
        parser.error(f"已有结果，不会覆盖：{existing[0]}。已有数据可直接运行plot_flat.sh绘图。")
    # 独立通信分区，避免影响用户已打开的Gazebo；子进程继承相同分区。
    os.environ["GZ_PARTITION"] = f"offroad_transfer_flat_{os.getpid()}"
    os.environ["GZ_SIM_RESOURCE_PATH"] = str(ROOT / "models")
    os.environ["GZ_SIM_SYSTEM_PLUGIN_PATH"] = str(ROOT / "build")
    torch.set_num_threads(settings["cpu_threads"])
    for seed in settings["training_seeds"]:
        run_seed(settings, seed)


if __name__ == "__main__":
    main()
