"""三档简化牵引系数的固定驱动对照，只运行原一维车辆模型。"""
import json
import math
import statistics
import zipfile

import yaml

from src.simple_vehicle.comparison_tools import write_csv, write_log
from src.simple_vehicle.model import ROOT, VehicleModel

CONFIG_PATH = ROOT / "configs/mismatch/test_traction_open_loop.yaml"
OUTPUT = ROOT / "results/mismatch/traction/open_loop"


def prepare_cases():
    settings = yaml.safe_load(CONFIG_PATH.read_text())
    with zipfile.ZipFile(ROOT / settings["reference_model"]) as archive:
        base = json.loads(archive.read("data"))["experiment_config"]["vehicle"]
    coefficients = settings["traction_coefficients"]
    if (not coefficients or len(set(coefficients)) != len(coefficients)
            or any(not math.isfinite(c) or c <= 0 for c in coefficients)):
        raise ValueError("牵引系数必须有限、为正、不重复")
    torque = settings["drive_per_wheel_nm"]
    if not math.isfinite(torque) or not 0 < torque <= base["max_drive_nm"]:
        raise ValueError("固定驱动扭矩必须为正，且不超过原执行器上限")
    start, duration = settings["drive_start_time_s"], settings["duration_s"]
    if not 0 <= start < duration:
        raise ValueError("时间必须满足0 ≤ 开始驱动 < 实验结束")
    dt = base["control_dt_s"]
    if any(not math.isclose(round(t/dt)*dt, t, rel_tol=0, abs_tol=1e-9)
           for t in (start, duration)):
        raise ValueError("实验时间必须对齐控制周期")
    # 其余参数均来自同一训练车辆，只改变牵引系数，三组都在平地测试。
    cases = [{**base, "slope_deg": 0.0, "traction_coefficient": c} for c in coefficients]
    return settings, cases


def run_trial(parameters, settings):
    model = VehicleModel(parameters)
    model.reset(settings["initial_speed_m_s"])
    dt = parameters["control_dt_s"]
    steps = round(settings["duration_s"]/dt)
    start = round(settings["drive_start_time_s"]/dt)
    action = settings["drive_per_wheel_nm"]/parameters["max_drive_nm"]
    force_limit = parameters["traction_coefficient"]*model.mass*parameters["gravity_m_s2"]
    rows = []
    for step in range(steps):
        speed_before = model.speed_m_s
        info = model.advance(action if step >= start else 0.0)
        if not all(math.isfinite(value) for value in info.values()):
            raise RuntimeError("车辆模型输出了无效数值")
        rows.append({"command_time_s": step*dt, "speed_before_m_s": speed_before,
                     "traction_coefficient": parameters["traction_coefficient"],
                     "force_limit_n": force_limit, **info})
    driven = rows[start:]
    metrics = {
        "traction_coefficient": parameters["traction_coefficient"],
        "force_limit_n": force_limit,
        "drive_mean_acceleration_m_s2": statistics.mean(r["mean_acceleration_m_s2"] for r in driven),
        "drive_mean_contact_force_n": statistics.mean(r["mean_contact_force_n"] for r in driven),
        "drive_traction_limited_fraction": statistics.mean(r["traction_limited_fraction"] for r in driven),
        "final_speed_m_s": rows[-1]["speed_m_s"],
    }
    return rows, metrics


def main():
    settings, cases = prepare_cases()
    if OUTPUT.exists():
        raise FileExistsError(f"已有结果，不会覆盖：{OUTPUT}")
    OUTPUT.mkdir(parents=True, exist_ok=False)
    sources = [CONFIG_PATH, ROOT / "src/mismatch/test_traction_open_loop.py",
               ROOT / "src/simple_vehicle/model.py", ROOT / "src/simple_vehicle/comparison_tools.py",
               ROOT / settings["reference_model"]]
    with (OUTPUT / "run.log").open("w") as log:
        write_log(log, {
            "settings": settings, "vehicle_cases": cases,
            "assumption": "简化一维牵引上限测试，无独立轮速或真实轮地接触，不代表真实土壤mu标定",
            "control": "三组使用相同固定驱动，零制动；seed仅记录，无随机扰动，不调用SAC策略",
            "evaluation": "drive_指标仅统计固定驱动区间，final_speed为全程末速度；不计算速度跟踪RMSE",
        }, sources)
        records = []
        try:
            for parameters in cases:
                rows, metrics = run_trial(parameters, settings)
                coefficient = parameters["traction_coefficient"]
                folder = OUTPUT / f"traction_{coefficient:g}"
                folder.mkdir()
                write_csv(folder / "timeseries.csv", rows)
                records.append(metrics)
                message = (f"牵引系数={coefficient:g}，驱动阶段平均加速度="
                           f"{metrics['drive_mean_acceleration_m_s2']:.4f} m/s²，"
                           f"牵引受限比例={metrics['drive_traction_limited_fraction']:.1%}")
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
