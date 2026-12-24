"""标准条件：复用已有三类控制器数据，只补测三类随机化SAC。"""
from copy import deepcopy
import csv
import hashlib
import json
import math
import shutil
import statistics
import zipfile

import torch
import yaml
from stable_baselines3 import SAC

from src.simple_vehicle.comparison_tools import run_trial, write_csv, write_log
from src.simple_vehicle.model import ROOT
from .test_common import calculate_metrics, format_times, write_metrics_csv

CONFIG_PATH = ROOT / "configs/randomization/test_standard.yaml"
OUTPUT = ROOT / "results/randomization/standard"


def read_rows(path):
    with path.open(newline="") as file:
        rows = list(csv.DictReader(file))
    for row in rows:
        for key in ("time_s", "command_time_s", "speed_before_m_s", "speed_m_s",
                    "target_speed_m_s", "speed_error_m_s", "action"):
            row[key] = float(row[key])
    return rows


def prepare_test(config_path=CONFIG_PATH):
    settings = yaml.safe_load(config_path.read_text())
    reference_dir = ROOT / settings["reference_results"]
    reference_log = reference_dir / "run.log"
    reference = json.JSONDecoder().raw_decode(reference_log.read_text())[0]
    for key in ("training_seeds", "training_steps", "test_seed", "initial_speed_m_s",
                "target_speed_m_s", "duration_s", "settling_tolerance_percent", "pid"):
        if settings[key] != reference["settings"][key]:
            raise ValueError(f"{key}与已有数据不同，不能复用")
    # 复用原始轨迹前确认车辆、环境和控制器代码没有改变。
    for name in ("model.py", "env.py", "common_tools.py", "comparison_tools.py"):
        path = ROOT / "src/simple_vehicle" / name
        if hashlib.sha256(path.read_bytes()).hexdigest() != reference["sha256"][str(path.relative_to(ROOT))]:
            raise ValueError(f"共享运行代码与原实验不同：{path}")
    config = deepcopy(next(c["config"] for c in reference["cases"]
                           if c["condition"]["case"] == settings["reference_case"]))
    p = config["vehicle"]
    if not (p["chassis_mass_kg"] == 20 and p["wheel_mass_kg"] == 1
            and p["slope_deg"] == 0 and p["traction_coefficient"] == .8):
        raise ValueError("引用的不是标准车辆工况")
    jobs = []
    for seed in settings["training_seeds"]:
        old = next(m for m in reference["models"] if m["training_seed"] == seed)
        models = {"original_sac": ROOT / old["paths"]["original_sac"],
                  "mass_random_sac": ROOT / old["paths"]["randomized_sac"]}
        for name, old_name in (("original_sac", "original_sac"), ("mass_random_sac", "randomized_sac")):
            if hashlib.sha256(models[name].read_bytes()).hexdigest() != old["sha256"][old_name]:
                raise ValueError(f"已有数据的模型已改变：{models[name]}")
        with zipfile.ZipFile(models["original_sac"]) as archive:
            original = json.loads(archive.read("data"))
        for group in ("slope", "friction", "full"):
            path = ROOT / settings["randomized_model_dir"] / group / f"SAC_{settings['training_steps']}_{seed}.zip"
            with zipfile.ZipFile(path) as archive:
                saved = json.loads(archive.read("data"))
            if (saved["seed"] != seed or saved["experiment_config"]["seed"] != seed
                    or saved["num_timesteps"] != settings["training_steps"]
                    or saved["training_budget"] != settings["training_steps"]
                    or saved["randomization_group"] != group
                    or saved["sac_config"]["training"] != original["sac_config"]["training"]):
                raise ValueError(f"随机化模型的组别、seed或训练设置不一致：{path}")
            standard = deepcopy(saved["experiment_config"])
            standard["seed"] = settings["test_seed"]
            standard["baselines"]["pid"] = settings["pid"]
            if standard != config:
                raise ValueError(f"车辆、任务或奖励与原实验不同：{path}")
            models[group+"_random_sac"] = path
        source = reference_dir / f"SAC_seed{seed}_test" / settings["reference_case"]
        reused = {"original_sac": source / "original_sac/timeseries.csv",
                  "mass_random_sac": source / "randomized_sac/timeseries.csv",
                  "pid": source / "pid/timeseries.csv"}
        for path in reused.values():
            rows = read_rows(path)
            steps = round(settings["duration_s"]/config["vehicle"]["control_dt_s"])
            if (len(rows) != steps or rows[0]["speed_before_m_s"] != settings["initial_speed_m_s"]
                    or not math.isclose(rows[-1]["time_s"], settings["duration_s"], abs_tol=1e-9)
                    or any(r["target_speed_m_s"] != settings["target_speed_m_s"] for r in rows)):
                raise ValueError(f"原始数据的初始条件或时间不一致：{path}")
        jobs.append({"training_seed": seed, "models": models, "reused": reused})
    return settings, config, jobs, reference_log


def main(config_path=CONFIG_PATH, output=OUTPUT):
    settings, config, jobs, reference_log = prepare_test(config_path)
    if output.exists():
        raise FileExistsError(f"已有结果，不会覆盖：{output}")
    torch.set_num_threads(settings["cpu_threads"])
    output.mkdir(parents=True)
    records = []
    sources = [config_path, reference_log, ROOT / "src/randomization/test_standard.py",
               ROOT / "src/randomization/test_common.py", ROOT / "src/mismatch/metrics.py",
               ROOT / "src/simple_vehicle/model.py", ROOT / "src/simple_vehicle/env.py",
               ROOT / "src/simple_vehicle/common_tools.py", ROOT / "src/simple_vehicle/comparison_tools.py"]
    with (output / "run.log").open("w") as log:
        write_log(log, {
            "settings": settings, "experiment_config": config,
            "policy": "冻结、确定性预测；仅补测Slope/Friction/Full，每组各3个模型；各轨迹独立重置",
            "reused": "Original、Mass-Random及PID复制已有标准条件CSV，不重新运行；PID按一个独立样本汇总",
            "evaluation": "与范围内测试相同四项指标；未稳定留空，不以0替代",
            "jobs": [{"training_seed": j["training_seed"],
                      "models": {k: {"path": str(p.relative_to(ROOT)), "sha256": hashlib.sha256(p.read_bytes()).hexdigest()}
                                 for k, p in j["models"].items()},
                      "source_csv": {k: {"path": str(p.relative_to(ROOT)), "sha256": hashlib.sha256(p.read_bytes()).hexdigest()}
                                     for k, p in j["reused"].items()}} for j in jobs],
        }, sources)
        for job in jobs:
            seed = job["training_seed"]
            for name in ("original_sac", "mass_random_sac", "slope_random_sac", "friction_random_sac", "full_random_sac", "pid"):
                if name in job["reused"]:
                    rows = read_rows(job["reused"][name])
                else:
                    policy = SAC.load(job["models"][name], device="cpu")
                    rows, _ = run_trial("sac", config, policy)
                metrics = calculate_metrics(rows, settings)
                folder = output / f"SAC_seed{seed}_test" / name
                folder.mkdir(parents=True)
                if name in job["reused"]:
                    shutil.copyfile(job["reused"][name], folder / "timeseries.csv")
                else:
                    write_csv(folder / "timeseries.csv", rows)
                (folder / "metrics.json").write_text(json.dumps(format_times(metrics), indent=2)+"\n")
                records.append({"training_seed": seed, "controller": name, **metrics})
                settling = metrics["settling_time_s"]
                settling_text = "未稳定" if settling is None else f"{settling:.2f} s"
                message = f"seed={seed}，{name}：RMSE={metrics['speed_rmse_m_s']:.4f} m/s，稳定时间={settling_text}"
                print(message, flush=True)
                log.write(message+"\n")
                log.flush()
        write_metrics_csv(output / "seed_metrics.csv", records)
        summary = []
        for name in dict.fromkeys(r["controller"] for r in records):
            selected = [r for r in records if r["controller"] == name]
            if name == "pid":
                selected = selected[:1]
            row = {"controller": name, "sample_count": len(selected),
                   "settled_count": sum(r["settling_time_s"] is not None for r in selected)}
            for key in metrics:
                values = [r[key] for r in selected]
                valid = all(v is not None for v in values)
                row["mean_"+key] = statistics.mean(values) if valid else None
                row["std_"+key] = statistics.stdev(values) if valid and len(values) > 1 else None
            summary.append(row)
        write_metrics_csv(output / "summary.csv", summary)
    print(f"结果：{output}", flush=True)


if __name__ == "__main__":
    main()
