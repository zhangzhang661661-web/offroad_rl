"""四组范围外测试；指标沿用范围内实验，不改变模型或训练设置。"""
from copy import deepcopy
import hashlib
import json
import zipfile

import torch
import yaml
from stable_baselines3 import SAC

from src.simple_vehicle.comparison_tools import run_trial, write_csv, write_log
from src.simple_vehicle.model import ROOT
from .test_common import calculate_metrics, format_times, write_metrics_csv, summarize

CONFIG_PATH = ROOT / "configs/randomization/test_out_of_range.yaml"
RESULT_DIR = ROOT / "results/randomization/out_of_range"


def prepare_test(group, config_path=CONFIG_PATH):
    settings = yaml.safe_load(config_path.read_text())
    pairs = []
    reference = None
    for seed in settings["training_seeds"]:
        paths = {
            "original_sac": ROOT / settings["original_model_dir"] / f"SAC_{settings['training_steps']}_{seed}.zip",
            "randomized_sac": ROOT / settings["randomized_model_dir"] / group / f"SAC_{settings['training_steps']}_{seed}.zip",
        }
        saved = {}
        for name, path in paths.items():
            with zipfile.ZipFile(path) as archive:
                saved[name] = json.loads(archive.read("data"))
            data = saved[name]
            if (data["seed"] != seed or data["experiment_config"]["seed"] != seed
                    or data["num_timesteps"] != settings["training_steps"]
                    or data["training_budget"] != settings["training_steps"]):
                raise ValueError(f"模型seed或训练步数不一致：{path}")
            training = (data["experiment_config"]["vehicle"], data["experiment_config"]["environment"],
                        data["sac_config"]["training"])
            if reference is not None and training != reference:
                raise ValueError("标准车辆、奖励或SAC训练参数不一致，不能直接对照")
            reference = training
        if saved["original_sac"]["scenario_name"] != f"fixed_{settings['target_speed_m_s']:g}m":
            raise ValueError("Original SAC的训练目标速度与测试配置不符")
        randomized = saved["randomized_sac"]
        if randomized["randomization_group"] != group:
            raise ValueError(f"随机化模型组别不符：{paths['randomized_sac']}")
        base = deepcopy(saved["original_sac"]["experiment_config"])
        base["seed"] = settings["test_seed"]
        base["environment"].update(target_mode="fixed", initial_speed_m_s=settings["initial_speed_m_s"],
                                   target_speed_m_s=settings["target_speed_m_s"], duration_s=settings["duration_s"])
        base["baselines"]["pid"] = settings["pid"]
        cases = []
        ranges = randomized["randomization_config"]
        standard = base["vehicle"]
        for condition in settings["conditions"][group]:
            # 单因素组仅改变对应参数；Full组至少有一个参数超出训练范围。
            outside = False
            for axis, key, fixed in (("mass", "mass_ratio", 1.0),
                                     ("slope", "slope_deg", standard["slope_deg"]),
                                     ("friction", "traction_coefficient", standard["traction_coefficient"])):
                if group in (axis, "full"):
                    low, high = ranges[key+"_range"]
                    outside = outside or not low <= condition[key] <= high
                elif condition[key] != fixed:
                    raise ValueError(f"单因素测试改变了其他参数：{condition['case']}")
            if not outside:
                raise ValueError(f"工况未超出模型训练范围：{condition['case']}")
            config = deepcopy(base)
            p = config["vehicle"]
            for key in ("chassis_mass_kg", "wheel_mass_kg", "wheel_inertia_kg_m2"):
                p[key] *= condition["mass_ratio"]
            p["slope_deg"] = condition["slope_deg"]
            p["traction_coefficient"] = condition["traction_coefficient"]
            cases.append({"condition": condition, "config": config})
        pairs.append({"training_seed": seed, "paths": paths, "cases": cases})
    return settings, pairs


def run_test(group, config_path=CONFIG_PATH, result_dir=RESULT_DIR):
    settings, pairs = prepare_test(group, config_path)
    output = result_dir / group
    if output.exists():
        raise FileExistsError(f"已有结果，不会覆盖：{output}")
    torch.set_num_threads(settings["cpu_threads"])
    output.mkdir(parents=True)
    sources = [config_path, ROOT / f"src/randomization/test_out_{group}.py", ROOT / "src/randomization/test_out_common.py",
               ROOT / "src/randomization/test_common.py",
               ROOT / "src/mismatch/metrics.py", ROOT / "src/simple_vehicle/model.py", ROOT / "src/simple_vehicle/env.py",
               ROOT / "src/simple_vehicle/common_tools.py", ROOT / "src/simple_vehicle/comparison_tools.py"]
    records, pid_cache = [], {}
    with (output / "run.log").open("w") as log:
        write_log(log, {
            "group": group, "test_type": "out_of_range", "settings": settings,
            "policy": "冻结、确定性预测，不调用learn；固定工况下独立重置，不使用随机化训练环境",
            "pid": "每个工况只测试一次，各seed目录复制同一结果；汇总样本数为1，不计算训练seed标准差",
            "metrics": "响应时间采用±5%稳定时间；未稳定留空，任一SAC未稳定则平均稳定时间留空；指令幅值为归一化动作的绝对值，满幅对应每轮5 N·m",
            "models": [{"training_seed": pair["training_seed"],
                        "paths": {name: str(path.relative_to(ROOT)) for name, path in pair["paths"].items()},
                        "sha256": {name: hashlib.sha256(path.read_bytes()).hexdigest() for name, path in pair["paths"].items()}}
                       for pair in pairs],
            "cases": pairs[0]["cases"],
        }, sources)
        for pair in pairs:
            seed = pair["training_seed"]
            policies = {name: SAC.load(path, device="cpu") for name, path in pair["paths"].items()}
            for case in pair["cases"]:
                condition, config = case["condition"], case["config"]
                name = condition["case"]
                if name not in pid_cache:
                    pid_cache[name] = run_trial("pid", config, None)[0]
                for controller in ("original_sac", "randomized_sac", "pid"):
                    rows = pid_cache[name] if controller == "pid" else run_trial("sac", config, policies[controller])[0]
                    metrics = calculate_metrics(rows, settings)
                    folder = output / f"SAC_seed{seed}_test" / name / controller
                    folder.mkdir(parents=True)
                    write_csv(folder / "timeseries.csv", rows)
                    (folder / "metrics.json").write_text(json.dumps(format_times(metrics), indent=2)+"\n")
                    records.append({"training_seed": seed, **condition, "controller": controller, **metrics})
                    settling = metrics["settling_time_s"]
                    settling_text = "未稳定" if settling is None else f"{settling:.2f} s"
                    message = f"{group}，seed={seed}，{name}，{controller}：RMSE={metrics['speed_rmse_m_s']:.4f} m/s，稳定时间={settling_text}"
                    print(message, flush=True)
                    log.write(message+"\n")
                    log.flush()
        write_metrics_csv(output / "seed_metrics.csv", records)
        summary = summarize(records, settings["conditions"][group])
        write_metrics_csv(output / "summary.csv", summary)
    print(f"结果：{output}", flush=True)
