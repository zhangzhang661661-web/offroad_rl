"""四段随机速度、每段10秒，独立比较PI/PID和冻结的SAC。"""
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

from .comparison_tools import run_trial, write_csv, write_log
from .model import CONFIG_DIR, ROOT

CONFIG_PATH = CONFIG_DIR / "compare_random_segments.yaml"
OUTPUT = ROOT / "results/simple_vehicle/random_segments_10s"
CONTROLLERS = ("pi", "pid", "sac")


def prepare_cases(config_path=CONFIG_PATH):
    settings = yaml.safe_load(config_path.read_text())
    seeds = settings["test_seeds"]
    if (not seeds or len(set(seeds)) != len(seeds)
            or any(type(seed) is not int or seed < 0 for seed in seeds)):
        raise ValueError("测试seed必须为不重复的非负整数")
    count, duration = settings["segment_count"], settings["segment_duration_s"]
    if type(count) is not int or count < 1 or not math.isfinite(duration) or duration <= 0:
        raise ValueError("段数必须为正整数，每段时长必须为正")
    low, high = settings["target_speed_range_m_s"]
    if not all(math.isfinite(v) for v in (low, high)) or not 0 <= low < high:
        raise ValueError("目标速度范围必须有限且满足0≤下限<上限")
    if type(settings["cpu_threads"]) is not int or settings["cpu_threads"] < 1:
        raise ValueError("CPU线程数必须为正整数")
    model_path = ROOT / settings["model_path"]
    with zipfile.ZipFile(model_path) as archive:
        saved = json.loads(archive.read("data"))
    if saved["num_timesteps"] != saved["training_budget"]:
        raise ValueError("模型实际训练步数与记录不一致")
    base = deepcopy(saved["experiment_config"])
    base["baselines"] = {name: yaml.safe_load((CONFIG_DIR / f"{name}_loop.yaml").read_text())
                         for name in ("pi", "pid")}
    dt = base["vehicle"]["control_dt_s"]
    if round(duration/dt) < 1 or not math.isclose(round(duration/dt)*dt, duration, rel_tol=0, abs_tol=1e-9):
        raise ValueError("每段时长必须对齐控制周期")
    cases = []
    for seed in seeds:
        rng = np.random.default_rng(seed)
        targets = []
        while len(targets) < count:
            value = float(rng.uniform(low, high))
            if low < value < high:
                targets.append(value)
        config = deepcopy(base)
        config["seed"] = seed
        config["environment"].update(
            initial_speed_m_s=0.0, target_speed_m_s=targets[0],
            duration_s=count*duration, target_mode="scheduled",
            target_schedule=[{"start_time_s": i*duration, "target_speed_m_s": target}
                             for i, target in enumerate(targets)],
        )
        cases.append(config)
    return settings, saved, model_path, cases


def main():
    settings, saved, model_path, cases = prepare_cases()
    if OUTPUT.exists():
        raise FileExistsError(f"已有结果，不会覆盖：{OUTPUT}")
    torch.set_num_threads(settings["cpu_threads"])
    policy = SAC.load(model_path, device="cpu")
    OUTPUT.mkdir(parents=True, exist_ok=False)
    sources = [CONFIG_PATH, CONFIG_DIR / "pi_loop.yaml", CONFIG_DIR / "pid_loop.yaml",
               ROOT / "src/simple_vehicle/model.py", ROOT / "src/simple_vehicle/env.py",
               ROOT / "src/simple_vehicle/common_tools.py",
               ROOT / "src/simple_vehicle/comparison_tools.py", ROOT / "src/simple_vehicle/compare_random_segments.py"]
    records = []
    with (OUTPUT / "run.log").open("w") as log:
        write_log(log, {
            "test_settings": settings,
            "model_sha256": hashlib.sha256(model_path.read_bytes()).hexdigest(),
            "training_seed": saved["experiment_config"]["seed"],
            "training_steps": saved["num_timesteps"],
            "training_target_m_s": saved["experiment_config"]["environment"]["target_speed_m_s"],
            "sac_settings": saved["sac_config"],
            "cases": cases,
            "evaluation": {"metrics": ["speed_rmse_m_s", "saturation_fraction"],
                           "saturation_rule": "abs(action) >= 1-1e-7",
                           "aggregation": "各seed分别计算，再取算术平均",
                           "deterministic_policy": True},
        }, sources)
        try:
            for config in cases:
                seed = config["seed"]
                folder = OUTPUT / f"seed_{seed}"
                folder.mkdir()
                for name in CONTROLLERS:
                    rows, metrics = run_trial(name, config, policy)
                    write_csv(folder / f"{name}_timeseries.csv", rows)
                    (folder / f"{name}_metrics.json").write_text(json.dumps(metrics, indent=2)+"\n")
                    records.append({"controller": name.upper(), "test_seed": seed, **metrics})
                    message = f"{name.upper()} seed {seed}：RMSE={metrics['speed_rmse_m_s']:.4f} m/s，饱和比例={metrics['saturation_fraction']:.2%}"
                    print(message, flush=True)
                    log.write(message+"\n")
                    log.flush()
            write_csv(OUTPUT / "seed_metrics.csv", records)
            summary = []
            for name in CONTROLLERS:
                selected = [row for row in records if row["controller"] == name.upper()]
                summary.append({"controller": name.upper(),
                                "mean_speed_rmse_m_s": statistics.mean(row["speed_rmse_m_s"] for row in selected),
                                "mean_saturation_fraction": statistics.mean(row["saturation_fraction"] for row in selected)})
            write_csv(OUTPUT / "summary.csv", summary)
            for row in summary:
                message = f"{row['controller']}平均：RMSE={row['mean_speed_rmse_m_s']:.4f} m/s，饱和比例={row['mean_saturation_fraction']:.2%}"
                print(message, flush=True)
                log.write(message+"\n")
        except Exception as error:
            log.write(f"测试未完成：{error}\n")
            raise
    print(f"结果：{OUTPUT}", flush=True)


if __name__ == "__main__":
    main()
