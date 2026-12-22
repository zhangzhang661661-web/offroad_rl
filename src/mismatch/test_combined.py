"""冻结三个Original SAC，测试质量、坡度、牵引条件的组合。"""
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

CONFIG_PATH = ROOT / "configs/mismatch/test_combined.yaml"
OUTPUT = ROOT / "results/mismatch/combined"


def prepare_cases():
    settings = yaml.safe_load(CONFIG_PATH.read_text())
    seeds, conditions = settings["training_seeds"], settings["conditions"]
    if not seeds or len(set(seeds)) != len(seeds):
        raise ValueError("模型seed不能为空或重复")
    names = [c["case"] for c in conditions]
    if (not names or len(set(names)) != len(names) or "C0" not in names
            or any(not isinstance(name, str) or not name.isalnum() for name in names)):
        raise ValueError("工况名称须为不重复的字母/数字，并包含C0基准")
    for c in conditions:
        if (not all(math.isfinite(c[k]) for k in ("mass_ratio", "slope_deg", "traction_coefficient"))
                or c["mass_ratio"] <= 0 or not 0 <= c["slope_deg"] < 90
                or c["traction_coefficient"] <= 0):
            raise ValueError(f"质量比例、坡角或牵引系数无效：{c['case']}")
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
        training = (base["vehicle"], base["environment"], saved["sac_config"]["training"])
        if reference is not None and training != reference:
            raise ValueError("三个模型的训练条件不一致")
        reference = training
        p = base["vehicle"]
        if p["rolling_resistance_coefficient"] != 0 or p["air_drag_factor_kg_per_m"] != 0:
            raise ValueError("当前组合实验沿用零滚阻、零风阻基准")
        baseline = next(c for c in conditions if c["case"] == "C0")
        if (baseline["mass_ratio"] != 1 or baseline["slope_deg"] != p["slope_deg"]
                or baseline["traction_coefficient"] != p["traction_coefficient"]):
            raise ValueError("C0必须与训练时的标准质量、坡角及牵引系数一致")
        mass0 = p["chassis_mass_kg"]+p["wheel_count"]*p["wheel_mass_kg"]
        for condition in conditions:
            config = deepcopy(base)
            config["seed"] = settings["test_seed"]
            config["environment"].update(target_mode="fixed", duration_s=settings["duration_s"],
                                         target_speed_m_s=settings["target_speed_m_s"],
                                         initial_speed_m_s=settings["initial_speed_m_s"])
            vehicle = config["vehicle"]
            for key in ("chassis_mass_kg", "wheel_mass_kg", "wheel_inertia_kg_m2"):
                vehicle[key] = p[key]*condition["mass_ratio"]
            vehicle["slope_deg"] = condition["slope_deg"]
            vehicle["traction_coefficient"] = condition["traction_coefficient"]
            mass = mass0*condition["mass_ratio"]
            angle = math.radians(condition["slope_deg"])
            slope_force = mass*p["gravity_m_s2"]*math.sin(angle)
            info = {**condition, "total_mass_kg": mass, "slope_force_n": slope_force,
                    "traction_force_limit_n": condition["traction_coefficient"]*mass*p["gravity_m_s2"]*math.cos(angle),
                    "hold_drive_per_wheel_nm": slope_force*p["wheel_radius_m"]/p["wheel_count"]}
            cases.append({"training_seed": seed, "condition": info,
                          "model_path": path, "config": config})
    return settings, cases


def main():
    settings, cases = prepare_cases()
    if OUTPUT.exists():
        raise FileExistsError(f"已有结果，不会覆盖：{OUTPUT}")
    torch.set_num_threads(settings["cpu_threads"])
    OUTPUT.mkdir(parents=True, exist_ok=False)
    sources = [CONFIG_PATH, ROOT / "src/mismatch/test_combined.py", ROOT / "src/mismatch/metrics.py",
               ROOT / "src/simple_vehicle/model.py", ROOT / "src/simple_vehicle/env.py",
               ROOT / "src/simple_vehicle/comparison_tools.py"]
    records, policy, current_seed = [], None, None
    with (OUTPUT / "run.log").open("w") as log:
        write_log(log, {
            "settings": settings,
            "assumption": "显式测试质量、坡角、牵引条件组合；整车质量和轮惯量同比缩放；零滚阻、零风阻，无独立轮速或三维接触",
            "force_budget": "slope_force为坡向重力，traction_force_limit为纵向接触力上限；hold_drive为零阻力匀速时每轮需求，不代表动态达标保证",
            "evaluation": "复用全程指标；末速度误差近似稳态误差，成功仅判断终点配置容差，不含持续时间要求",
            "policy": "冻结、确定性预测，不调用learn；各组独立重置，原扭矩上限不变",
            "models": {str(seed): hashlib.sha256(next(c["model_path"] for c in cases
                       if c["training_seed"] == seed).read_bytes()).hexdigest()
                       for seed in settings["training_seeds"]},
            "cases": [{**c, "model_path": str(c["model_path"].relative_to(ROOT))} for c in cases],
        }, sources)
        try:
            for case in cases:
                seed, condition = case["training_seed"], case["condition"]
                if seed != current_seed:
                    policy = SAC.load(case["model_path"], device="cpu")
                    current_seed = seed
                rows, _ = run_trial("sac", case["config"], policy)
                metrics = evaluate(rows, settings)
                for row in rows:
                    row.update(condition)
                folder = OUTPUT / f"SAC_seed{seed}_test" / condition["case"]
                folder.mkdir(parents=True)
                write_csv(folder / "timeseries.csv", rows)
                (folder / "metrics.json").write_text(json.dumps(metrics, indent=2)+"\n")
                records.append({"training_seed": seed, **condition, **metrics})
                message = (f"seed={seed}，{condition['case']}，RMSE={metrics['speed_rmse_m_s']:.4f} m/s，"
                           f"牵引受限={metrics['traction_limited_fraction']:.1%}，成功={metrics['task_success']}")
                print(message, flush=True)
                log.write(message+"\n")
                log.flush()
            write_csv(OUTPUT / "model_metrics.csv", records)
            summary = []
            for condition in settings["conditions"]:
                name = condition["case"]
                selected = [r for r in records if r["case"] == name]
                info = next(c["condition"] for c in cases if c["condition"]["case"] == name)
                means = {f"mean_{key}": (statistics.mean(r[key] for r in selected)
                         if all(r[key] is not None for r in selected) else None)
                         for key in metrics if key != "task_success"}
                summary.append({**info, **means,
                                "success_rate": statistics.mean(r["task_success"] for r in selected)})
            write_csv(OUTPUT / "summary.csv", summary)
        except Exception as error:
            log.write(f"测试未完成：{error}\n")
            raise
    print(f"结果：{OUTPUT}", flush=True)


if __name__ == "__main__":
    main()
