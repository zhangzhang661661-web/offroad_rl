"""分别比较三个seed的C4专用SAC和已有Original SAC，仅保存数据。"""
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
from .metrics import evaluate

CONFIG_PATH = ROOT / "configs/mismatch/test_c4_sac.yaml"
OUTPUT = ROOT / "results/mismatch/c4/test"


def read_original_rows(path):
    with path.open(newline="") as file:
        rows = list(csv.DictReader(file))
    for row in rows:
        for key in ("time_s", "command_time_s", "speed_before_m_s", "speed_m_s",
                    "target_speed_m_s", "speed_error_m_s", "action", "traction_limited_fraction"):
            row[key] = float(row[key])
    return rows


def prepare_cases():
    settings = yaml.safe_load(CONFIG_PATH.read_text())
    seeds = settings["training_seeds"]
    if not seeds or len(set(seeds)) != len(seeds) or any(type(s) is not int or s < 0 for s in seeds):
        raise ValueError("训练seed必须为不重复的非负整数")
    original_dir = ROOT / settings["original_results"]
    metadata = json.JSONDecoder().raw_decode((original_dir / "run.log").read_text())[0]
    cases = []
    for seed in seeds:
        model_path = ROOT / settings["model_dir"] / f"SAC_{settings['training_steps']}_{seed}.zip"
        with zipfile.ZipFile(model_path) as archive:
            saved = json.loads(archive.read("data"))
        if (saved["scenario_name"] != "c4" or saved["seed"] != seed
                or saved["experiment_config"]["seed"] != seed
                or saved["num_timesteps"] != settings["training_steps"]
                or saved["training_budget"] != settings["training_steps"]):
            raise ValueError(f"C4模型的工况、seed或训练步数不一致：{model_path}")
        config = deepcopy(saved["experiment_config"])
        config["seed"] = settings["test_seed"]
        config["environment"].update(target_mode="fixed", target_speed_m_s=settings["target_speed_m_s"],
                                     initial_speed_m_s=settings["initial_speed_m_s"],
                                     duration_s=settings["duration_s"])
        reference = next(c for c in metadata["cases"]
                         if c["training_seed"] == seed and c["condition"]["case"] == "C4")
        if config != reference["config"]:
            raise ValueError(f"seed {seed}的新测试条件与已有Original SAC的C4记录不同，不能直接对照")
        original_model = ROOT / reference["model_path"]
        if hashlib.sha256(original_model.read_bytes()).hexdigest() != metadata["models"][str(seed)]:
            raise ValueError(f"Original SAC模型与原测试记录不一致：{original_model}")
        with zipfile.ZipFile(original_model) as archive:
            original = json.loads(archive.read("data"))
        if saved["sac_config"]["training"] != original["sac_config"]["training"]:
            raise ValueError("专用SAC与Original SAC的训练超参数不一致")
        original_csv = original_dir / f"SAC_seed{seed}_test/C4/timeseries.csv"
        rows = read_original_rows(original_csv)
        steps = round(settings["duration_s"]/config["vehicle"]["control_dt_s"])
        if (len(rows) != steps or rows[0]["speed_before_m_s"] != settings["initial_speed_m_s"]
                or not math.isclose(rows[-1]["time_s"], settings["duration_s"], abs_tol=1e-9)
                or any(r["target_speed_m_s"] != settings["target_speed_m_s"] for r in rows)):
            raise ValueError(f"已有C4原始数据的时间、目标或初始速度不一致：{original_csv}")
        cases.append({"training_seed": seed, "model_path": model_path, "config": config,
                      "condition": reference["condition"], "original_csv": original_csv,
                      "original_rows": rows})
    return settings, metadata, cases


def main():
    settings, reference_metadata, cases = prepare_cases()
    if OUTPUT.exists():
        raise FileExistsError(f"已有测试结果，不会覆盖：{OUTPUT}")
    torch.set_num_threads(settings["cpu_threads"])
    OUTPUT.mkdir(parents=True, exist_ok=False)
    sources = [CONFIG_PATH, ROOT / "src/mismatch/test_c4_sac.py", ROOT / "src/mismatch/metrics.py",
               ROOT / "src/simple_vehicle/model.py", ROOT / "src/simple_vehicle/env.py",
               ROOT / "src/simple_vehicle/common_tools.py", ROOT / "src/simple_vehicle/comparison_tools.py"]
    records = []
    with (OUTPUT / "run.log").open("w") as log:
        write_log(log, {
            "settings": settings, "policy": "冻结、确定性预测，不调用learn；各seed独立重置",
            "reference": "Original SAC引用原组合实验C4数据，逐seed核对模型及测试条件",
            "original_models": reference_metadata["models"],
            "cases": [{"training_seed": c["training_seed"], "config": c["config"],
                       "model_path": str(c["model_path"].relative_to(ROOT)),
                       "model_sha256": hashlib.sha256(c["model_path"].read_bytes()).hexdigest(),
                       "original_csv": str(c["original_csv"].relative_to(ROOT)),
                       "original_csv_sha256": hashlib.sha256(c["original_csv"].read_bytes()).hexdigest()}
                      for c in cases],
        }, sources)
        try:
            for case in cases:
                seed = case["training_seed"]
                policy = SAC.load(case["model_path"], device="cpu")
                # run_trial内部新建环境并reset(seed=100)，再循环predict和step。
                rows, _ = run_trial("sac", case["config"], policy)
                if (len(rows) != len(case["original_rows"])
                        or any(not math.isclose(a["time_s"], b["time_s"], abs_tol=1e-9)
                               for a, b in zip(rows, case["original_rows"]))):
                    raise ValueError("新旧SAC的采样时刻不一致")
                for row in rows:
                    row.update(case["condition"])
                for name, data in (("original", case["original_rows"]), ("specialized", rows)):
                    folder = OUTPUT / f"SAC_seed{seed}_test" / name
                    folder.mkdir(parents=True)
                    if name == "original":
                        shutil.copyfile(case["original_csv"], folder / "timeseries.csv")
                    else:
                        write_csv(folder / "timeseries.csv", data)
                    metrics = evaluate(data, settings)
                    (folder / "metrics.json").write_text(json.dumps(metrics, indent=2)+"\n")
                    records.append({"training_seed": seed, "controller": name, **metrics})
                    message = f"seed={seed}，{name}：RMSE={metrics['speed_rmse_m_s']:.4f} m/s，末速度误差={metrics['final_abs_speed_error_m_s']:.4f} m/s，成功={metrics['task_success']}"
                    print(message, flush=True)
                    log.write(message+"\n")
                    log.flush()
            write_csv(OUTPUT / "model_metrics.csv", records)
            summary = []
            for name in ("original", "specialized"):
                selected = [r for r in records if r["controller"] == name]
                means = {f"mean_{key}": (statistics.mean(r[key] for r in selected)
                         if all(r[key] is not None for r in selected) else None)
                         for key in metrics if key != "task_success"}
                summary.append({"controller": name, **means,
                                "success_rate": statistics.mean(r["task_success"] for r in selected)})
            write_csv(OUTPUT / "summary.csv", summary)
        except Exception as error:
            log.write(f"测试未完成：{error}\n")
            raise
    print(f"测试结果：{OUTPUT}", flush=True)


if __name__ == "__main__":
    main()

