"""冻结三个Original SAC，仅改变一维模型的牵引系数。"""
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
from .metrics import evaluate

CONFIG_PATH = ROOT / "configs/mismatch/test_traction_sac.yaml"
OUTPUT = ROOT / "results/mismatch/traction/sac"


def prepare_cases():
    settings = yaml.safe_load(CONFIG_PATH.read_text())
    seeds = settings["training_seeds"]
    coefficients = settings["traction_coefficients"]
    if not seeds or len(set(seeds)) != len(seeds):
        raise ValueError("模型seed不能为空或重复")
    if (not coefficients or len(set(coefficients)) != len(coefficients)
            or any(not math.isfinite(c) or c <= 0 for c in coefficients)):
        raise ValueError("牵引系数必须有限、为正、不重复")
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
        if base["vehicle"]["slope_deg"] != 0:
            raise ValueError("本实验要求训练基准车辆为平地条件")
        reference = conditions
        for coefficient in coefficients:
            config = deepcopy(base)
            config["seed"] = settings["test_seed"]
            config["environment"].update(target_mode="fixed", duration_s=settings["duration_s"],
                                         target_speed_m_s=settings["target_speed_m_s"],
                                         initial_speed_m_s=settings["initial_speed_m_s"])
            config["vehicle"]["traction_coefficient"] = coefficient
            cases.append({"training_seed": seed, "traction_coefficient": coefficient,
                          "model_path": path, "config": config})
    return settings, cases


def main():
    settings, cases = prepare_cases()
    if OUTPUT.exists():
        raise FileExistsError(f"已有结果，不会覆盖：{OUTPUT}")
    torch.set_num_threads(settings["cpu_threads"])
    OUTPUT.mkdir(parents=True, exist_ok=False)
    sources = [CONFIG_PATH, ROOT / "src/mismatch/test_traction_sac.py", ROOT / "src/mismatch/metrics.py",
               ROOT / "src/simple_vehicle/model.py", ROOT / "src/simple_vehicle/env.py",
               ROOT / "src/simple_vehicle/comparison_tools.py"]
    records, policy, current_seed = [], None, None
    with (OUTPUT / "run.log").open("w") as log:
        write_log(log, {
            "settings": settings,
            "assumption": "一维模型仅改变牵引系数；质量、惯量、坡角、阻力及扭矩限幅保持训练时参数，无独立轮速状态",
            "evaluation": "沿用全程评价；末速度误差近似稳态误差，成功仅判断终点配置容差，不含持续时间要求",
            "policy": "冻结、确定性预测，不调用learn；每组新建环境并独立重置",
            "models": {str(seed): hashlib.sha256(next(c["model_path"] for c in cases
                       if c["training_seed"] == seed).read_bytes()).hexdigest()
                       for seed in settings["training_seeds"]},
            "cases": [{**c, "model_path": str(c["model_path"].relative_to(ROOT))} for c in cases],
        }, sources)
        try:
            for case in cases:
                seed, coefficient = case["training_seed"], case["traction_coefficient"]
                if seed != current_seed:
                    policy = SAC.load(case["model_path"], device="cpu")
                    current_seed = seed
                rows, _ = run_trial("sac", case["config"], policy)
                metrics = evaluate(rows, settings)
                for row in rows:
                    row["traction_coefficient"] = coefficient
                folder = OUTPUT / f"SAC_seed{seed}_test" / f"traction_{coefficient:g}"
                folder.mkdir(parents=True)
                write_csv(folder / "timeseries.csv", rows)
                (folder / "metrics.json").write_text(json.dumps(metrics, indent=2)+"\n")
                records.append({"training_seed": seed, "traction_coefficient": coefficient, **metrics})
                message = (f"seed={seed}，牵引系数={coefficient:g}，RMSE={metrics['speed_rmse_m_s']:.4f} m/s，"
                           f"牵引受限={metrics['traction_limited_fraction']:.1%}，成功={metrics['task_success']}")
                print(message, flush=True)
                log.write(message+"\n")
                log.flush()
            write_csv(OUTPUT / "model_metrics.csv", records)
            summary = []
            for coefficient in settings["traction_coefficients"]:
                selected = [r for r in records if r["traction_coefficient"] == coefficient]
                means = {f"mean_{key}": (statistics.mean(r[key] for r in selected)
                         if all(r[key] is not None for r in selected) else None)
                         for key in metrics if key != "task_success"}
                summary.append({"traction_coefficient": coefficient, **means,
                                "success_rate": statistics.mean(r["task_success"] for r in selected)})
            write_csv(OUTPUT / "summary.csv", summary)
        except Exception as error:
            log.write(f"测试未完成：{error}\n")
            raise
    print(f"结果：{OUTPUT}", flush=True)


if __name__ == "__main__":
    main()
