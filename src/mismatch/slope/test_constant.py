"""冻结三个Original SAC，测试恒定0°、5°、10°坡度失配。"""
from copy import deepcopy
import hashlib
import json
import math
import statistics
import zipfile

import torch
import yaml
from stable_baselines3 import SAC

from src.simple_vehicle.comparison_tools import run_trial, write_csv, write_log
from src.simple_vehicle.model import ROOT
from ..metrics import evaluate

CONFIG_PATH = ROOT / "configs/mismatch/slope/test_constant.yaml"
OUTPUT = ROOT / "results/mismatch/slope/constant"


def prepare_cases():
    settings = yaml.safe_load(CONFIG_PATH.read_text())
    seeds, slopes = settings["training_seeds"], settings["slope_degrees"]
    if not seeds or len(set(seeds)) != len(seeds):
        raise ValueError("模型seed不能为空或重复")
    if (not slopes or len(set(slopes)) != len(slopes) or 0.0 not in slopes
            or any(not math.isfinite(a) or not 0 <= a < 90 for a in slopes)):
        raise ValueError("坡角必须包含0°，且不重复、有限、在0～90°之间")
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
        for slope in slopes:
            config = deepcopy(base)
            config["seed"] = settings["test_seed"]
            config["environment"].update(target_mode="fixed", duration_s=settings["duration_s"],
                                         target_speed_m_s=settings["target_speed_m_s"],
                                         initial_speed_m_s=settings["initial_speed_m_s"])
            config["vehicle"]["slope_deg"] = slope
            cases.append({"training_seed": seed, "slope_deg": slope,
                          "model_path": path, "config": config})
    return settings, cases


def main():
    settings, cases = prepare_cases()
    if OUTPUT.exists():
        raise FileExistsError(f"已有结果，不会覆盖：{OUTPUT}")
    torch.set_num_threads(settings["cpu_threads"])
    OUTPUT.mkdir(parents=True, exist_ok=False)
    sources = [CONFIG_PATH, ROOT / "src/mismatch/slope/test_constant.py", ROOT / "src/mismatch/metrics.py",
               ROOT / "src/simple_vehicle/model.py", ROOT / "src/simple_vehicle/env.py",
               ROOT / "src/simple_vehicle/common_tools.py", ROOT / "src/simple_vehicle/comparison_tools.py"]
    records, policy, current_seed = [], None, None
    with (OUTPUT / "run.log").open("w") as log:
        write_log(log, {
            "settings": settings,
            "assumption": "仅改变恒定坡角，原质量、惯量及阻力不变；一维纵向模型无实际坡面碰撞",
            "evaluation": "成功只判断末速度±容差；稳定时间为进入同一误差带后至记录结束不再越界，未稳定为null",
            "models": {str(seed): hashlib.sha256(next(c["model_path"] for c in cases
                       if c["training_seed"] == seed).read_bytes()).hexdigest() for seed in settings["training_seeds"]},
            "cases": [{**case, "model_path": str(case["model_path"].relative_to(ROOT))} for case in cases],
            "policy": "冻结，确定性预测，不调用learn；每组从静止独立重置",
        }, sources)
        try:
            for case in cases:
                seed, slope = case["training_seed"], case["slope_deg"]
                if seed != current_seed:
                    policy = SAC.load(case["model_path"], device="cpu")
                    current_seed = seed
                folder = OUTPUT / f"SAC_seed{seed}_test" / f"slope_{slope:g}deg"
                folder.mkdir(parents=True)
                rows, _ = run_trial("sac", case["config"], policy)
                metrics = evaluate(rows, settings)
                write_csv(folder / "timeseries.csv", rows)
                (folder / "metrics.json").write_text(json.dumps(metrics, indent=2)+"\n")
                records.append({"training_seed": seed, "slope_deg": slope, **metrics})
                message = f"seed={seed}，坡度={slope:g}°，RMSE={metrics['speed_rmse_m_s']:.4f} m/s，成功={metrics['task_success']}"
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
