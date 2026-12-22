"""冻结三个Original SAC，仅改变整车总质量，保存15组测试。"""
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
from .metrics import response_metrics

CONFIG_PATH = ROOT / "configs/mismatch/test_mass.yaml"
OUTPUT = ROOT / "results/mismatch/mass"


def prepare_cases():
    settings = yaml.safe_load(CONFIG_PATH.read_text())
    seeds, ratios = settings["training_seeds"], settings["mass_ratios"]
    if not seeds or len(set(seeds)) != len(seeds) or len(set(ratios)) != len(ratios):
        raise ValueError("模型seed不能为空，seed和质量比例不能重复")
    if not ratios or any(not math.isfinite(r) or r <= 0 for r in ratios) or 1.0 not in ratios:
        raise ValueError("质量比例必须为正，并包含1.00基线")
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
        training_conditions = (base["vehicle"], base["environment"], saved["sac_config"]["training"])
        if reference is not None and training_conditions != reference:
            raise ValueError("三个模型的训练条件不一致")
        reference = training_conditions
        p = base["vehicle"]
        mass0 = p["chassis_mass_kg"]+p["wheel_count"]*p["wheel_mass_kg"]
        for ratio in ratios:
            config = deepcopy(base)
            config["seed"] = settings["test_seed"]
            config["environment"].update(target_mode="fixed", duration_s=settings["duration_s"],
                                         target_speed_m_s=settings["target_speed_m_s"],
                                         initial_speed_m_s=settings["initial_speed_m_s"])
            # 尺寸和质量分布形状不变，质量与对应转动惯量按同一比例缩放。
            for key in ("chassis_mass_kg", "wheel_mass_kg", "wheel_inertia_kg_m2"):
                config["vehicle"][key] = p[key]*ratio
            cases.append({"training_seed": seed, "mass_ratio": ratio,
                          "total_mass_kg": mass0*ratio, "model_path": path, "config": config})
    return settings, cases


def evaluate(rows, settings):
    """原七项指标加超调量、稳定时间；成功仍只判断终点。"""
    final_error = abs(rows[-1]["speed_error_m_s"])
    dt = rows[0]["time_s"]-rows[0]["command_time_s"]
    actions = [0.0]+[r["action"] for r in rows]
    return {
        "speed_rmse_m_s": math.sqrt(statistics.mean(r["speed_error_m_s"]**2 for r in rows)),
        "max_abs_speed_error_m_s": max(abs(r["speed_error_m_s"]) for r in rows),
        "final_abs_speed_error_m_s": final_error,
        "mean_abs_action_rate_per_s": statistics.mean(abs(b-a)/dt for a, b in zip(actions, actions[1:])),
        "saturation_fraction": statistics.mean(abs(r["action"]) >= 1-1e-7 for r in rows),
        "traction_limited_fraction": statistics.mean(r["traction_limited_fraction"] for r in rows),
        "task_success": final_error <= settings["target_speed_m_s"]
                        *settings["success_tolerance_percent"]/100+1e-12,
        **response_metrics(rows, settings["success_tolerance_percent"]),
    }


def main():
    settings, cases = prepare_cases()
    if OUTPUT.exists():
        raise FileExistsError(f"已有结果，不会覆盖：{OUTPUT}")
    torch.set_num_threads(settings["cpu_threads"])
    OUTPUT.mkdir(parents=True, exist_ok=False)
    sources = [CONFIG_PATH, ROOT / "src/mismatch/test_mass.py", ROOT / "src/mismatch/metrics.py",
               ROOT / "src/simple_vehicle/model.py", ROOT / "src/simple_vehicle/env.py",
               ROOT / "src/simple_vehicle/common_tools.py", ROOT / "src/simple_vehicle/comparison_tools.py"]
    records, policy, current_seed = [], None, None
    with (OUTPUT / "run.log").open("w") as log:
        write_log(log, {
            "settings": settings,
            "evaluation": "稳态误差用末速度绝对误差近似，任务成功仅按终点相对容差判断，不含持续时间要求",
            "settling_rule": "进入目标误差带后直到记录结束不再越界；未稳定为null；误差带采用success_tolerance_percent",
            "mass_assumption": "车身质量、每轮质量和轮转动惯量同比缩放；尺寸与其他参数固定；一维模型无质心和车身姿态状态",
            "models": {str(seed): hashlib.sha256(next(c["model_path"] for c in cases
                       if c["training_seed"] == seed).read_bytes()).hexdigest() for seed in settings["training_seeds"]},
            "cases": [{**case, "model_path": str(case["model_path"].relative_to(ROOT))} for case in cases],
            "policy": "冻结，确定性预测，不调用learn；每组独立重置",
        }, sources)
        try:
            for case in cases:
                seed, ratio = case["training_seed"], case["mass_ratio"]
                if seed != current_seed:
                    policy = SAC.load(case["model_path"], device="cpu")
                    current_seed = seed
                folder = OUTPUT / f"SAC_seed{seed}_test" / f"mass_{ratio:.2f}"
                folder.mkdir(parents=True)
                rows, _ = run_trial("sac", case["config"], policy)
                metrics = evaluate(rows, settings)
                write_csv(folder / "timeseries.csv", rows)
                (folder / "metrics.json").write_text(json.dumps(metrics, indent=2)+"\n")
                record = {"training_seed": seed, "mass_ratio": ratio,
                          "total_mass_kg": case["total_mass_kg"], **metrics}
                records.append(record)
                message = f"seed={seed}，质量比={ratio:.2f}，RMSE={metrics['speed_rmse_m_s']:.4f} m/s，成功={metrics['task_success']}"
                print(message, flush=True)
                log.write(message+"\n")
                log.flush()
            write_csv(OUTPUT / "model_metrics.csv", records)
            summary = []
            for ratio in settings["mass_ratios"]:
                selected = [r for r in records if r["mass_ratio"] == ratio]
                keys = [key for key in metrics if key != "task_success"]
                summary.append({"mass_ratio": ratio, "total_mass_kg": selected[0]["total_mass_kg"],
                                **{f"mean_{key}": (statistics.mean(r[key] for r in selected)
                                                   if all(r[key] is not None for r in selected) else None)
                                   for key in keys},
                                "success_rate": statistics.mean(r["task_success"] for r in selected)})
            write_csv(OUTPUT / "summary.csv", summary)
        except Exception as error:
            log.write(f"测试未完成：{error}\n")
            raise
    print(f"结果：{OUTPUT}", flush=True)


if __name__ == "__main__":
    main()
