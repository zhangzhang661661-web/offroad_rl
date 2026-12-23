"""在与SAC相同的C4条件下分别测试PI和PID，仅保存数据。"""
from copy import deepcopy
import hashlib
import json

import yaml

from src.simple_vehicle.comparison_tools import run_trial, write_csv, write_log
from src.simple_vehicle.model import ROOT
from .metrics import evaluate

CONFIG_PATH = ROOT / "configs/mismatch/test_c4_baselines.yaml"
OUTPUT = ROOT / "results/mismatch/c4/baselines"


def prepare_config():
    settings = yaml.safe_load(CONFIG_PATH.read_text())
    reference_path = ROOT / settings["reference_log"]
    reference = json.JSONDecoder().raw_decode(reference_path.read_text())[0]
    # 从已完成的C4实验读取实际车辆参数，避免质量被重复缩放。
    config = deepcopy(reference["cases"][0]["config"])
    for key in ("test_seed", "target_speed_m_s", "initial_speed_m_s", "duration_s",
                "success_tolerance_percent"):
        if settings[key] != reference["settings"][key]:
            raise ValueError(f"{key}与已有C4测试不同，不能直接对照")
    for name in ("src/simple_vehicle/model.py", "src/simple_vehicle/env.py"):
        if hashlib.sha256((ROOT / name).read_bytes()).hexdigest() != reference["sha256"][name]:
            raise ValueError(f"车辆或环境源码与已有C4测试不同：{name}")
    config["baselines"].update(pi=settings["pi"], pid=settings["pid"])
    return settings, config, reference_path


def main():
    settings, config, reference_path = prepare_config()
    if OUTPUT.exists():
        raise FileExistsError(f"已有结果，不会覆盖：{OUTPUT}")
    OUTPUT.mkdir(parents=True, exist_ok=False)
    sources = [CONFIG_PATH, reference_path, ROOT / "src/mismatch/test_c4_baselines.py",
               ROOT / "src/mismatch/metrics.py", ROOT / "src/simple_vehicle/model.py",
               ROOT / "src/simple_vehicle/env.py", ROOT / "src/simple_vehicle/common_tools.py",
               ROOT / "src/simple_vehicle/comparison_tools.py"]
    records = []
    with (OUTPUT / "run.log").open("w") as log:
        write_log(log, {
            "settings": settings, "experiment_config": config,
            "comparison": "复用C4车辆与任务，每个控制器独立重置；PI/PID各运行一次，不重复训练seed",
            "evaluation": "沿用本阶段指标；成功只按终点速度在目标±5%内判断，不自动调参",
        }, sources)
        try:
            for name in ("pi", "pid"):
                rows, _ = run_trial(name, config, None)
                metrics = evaluate(rows, settings)
                folder = OUTPUT / name
                folder.mkdir()
                write_csv(folder / "timeseries.csv", rows)
                (folder / "metrics.json").write_text(json.dumps(metrics, indent=2)+"\n")
                records.append({"controller": name, **metrics})
                message = (f"{name.upper()}：RMSE={metrics['speed_rmse_m_s']:.4f} m/s，"
                           f"末速度={rows[-1]['speed_m_s']:.4f} m/s，成功={metrics['task_success']}")
                print(message, flush=True)
                log.write(message+"\n")
                log.flush()
            write_csv(OUTPUT / "summary.csv", records)
        except Exception as error:
            log.write(f"测试未完成：{error}\n")
            raise
    print(f"结果：{OUTPUT}", flush=True)


if __name__ == "__main__":
    main()
