"""四项载荷验证：平地静止、驱动、制动、法向力总和平衡。"""
from datetime import datetime
import json
import math
from pathlib import Path

import yaml

from src.simple_vehicle.comparison_tools import write_csv, write_log
from src.simple_vehicle.model import ROOT
from .wheel_model import CONFIG, WheelVehicleModel, load_parameters

SETTINGS = ROOT / "configs/sim_to_sim/check_wheel_loads.yaml"


def run_case(name, parameters, speed, action, duration):
    model = WheelVehicleModel(parameters)
    model.reset(speed)  # 初始纯滚动；之后不设定车速或轮速。
    count = round(duration / parameters["control_dt_s"])
    if count < 1 or not math.isclose(count * parameters["control_dt_s"], duration, abs_tol=1e-12):
        raise ValueError("验证时长必须是控制周期的整数倍")
    expected_total = model.mass * parameters["gravity_m_s2"] * math.cos(model.slope)
    rows = []
    for _ in range(count):
        previous_speed = model.speed_m_s
        info = model.advance(action)
        front = info["normal_force_fl_n"] + info["normal_force_fr_n"]
        rear = info["normal_force_rl_n"] + info["normal_force_rr_n"]
        rows.append({"case": name, "time_s": info["time_s"], "slope_deg": parameters["slope_deg"],
                     "speed_before_m_s": previous_speed, "speed_m_s": info["speed_m_s"],
                     "acceleration_m_s2": info["mean_acceleration_m_s2"],
                     "drive_per_wheel_nm": info["drive_per_wheel_nm"],
                     "brake_per_wheel_nm": info["brake_per_wheel_nm"],
                     "front_axle_load_n": front, "rear_axle_load_n": rear,
                     "expected_total_load_n": expected_total,
                     "load_balance_error_n": front + rear - expected_total})
    return rows


def main():
    settings = yaml.safe_load(SETTINGS.read_text())
    parameters = load_parameters()
    dt, duration = parameters["control_dt_s"], settings["duration_s"]
    tolerance = settings["force_tolerance_n"]
    drive, brake = settings["drive_per_wheel_nm"], settings["brake_per_wheel_nm"]
    if (not 0 < drive <= parameters["max_drive_nm"] or not 0 < brake <= parameters["max_brake_nm"]
            or settings["initial_speed_m_s"] <= 0 or not math.isfinite(tolerance) or tolerance <= 0):
        raise ValueError("需使用限幅内的正驱动/制动力矩、正初速度及正数比较容差")
    output = ROOT / "results/sim_to_sim/wheel_vehicle/load_validation" / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    output.mkdir(parents=True, exist_ok=False)
    records, tests = [], []
    sources = [CONFIG, SETTINGS, Path(__file__).resolve(), ROOT / "src/sim_to_sim/wheel_model.py",
               ROOT / "src/simple_vehicle/model.py", ROOT / "src/simple_vehicle/comparison_tools.py"]
    passed = False
    with (output / "run.log").open("w") as log:
        write_log(log, {"vehicle": parameters, "settings": settings, "seed": settings["seed"],
                       "random_sampling": False, "model": "Python独立轮速及准静态前后轴载荷",
                       "note": "轴荷为控制周期平均值；恒定坡角、四轮持续接触、无路面法向加速度；不读取Gazebo曲线"}, sources)
        try:
            flat = {**parameters, "slope_deg": 0.0}
            gravity, length = parameters["gravity_m_s2"], parameters["wheelbase_m"]
            weight = (parameters["chassis_mass_kg"] + 4 * parameters["wheel_mass_kg"]) * gravity
            # 静态期望值由绕后轴的重力矩求出，不调用模型的载荷计算函数。
            expected_front = (parameters["chassis_mass_kg"] * gravity * parameters["chassis_cg_from_rear_axle_m"]
                              + 2 * parameters["wheel_mass_kg"] * gravity * length) / length
            expected_rear = weight - expected_front

            rest = run_case("flat_rest", flat, 0.0, 0.0, duration)
            records.extend(rest)
            tests.append({"test": "flat_rest", "passed": all(
                abs(row["front_axle_load_n"] - expected_front) <= tolerance
                and abs(row["rear_axle_load_n"] - expected_rear) <= tolerance for row in rest),
                "expected_front_axle_n": expected_front, "expected_rear_axle_n": expected_rear})

            accelerating = run_case("forward_drive", flat, 0.0, drive / parameters["max_drive_nm"], duration)
            records.extend(accelerating)
            tests.append({"test": "forward_drive", "passed": all(
                row["acceleration_m_s2"] > 0 and row["front_axle_load_n"] < expected_front - tolerance
                and row["rear_axle_load_n"] > expected_rear + tolerance for row in accelerating)})

            braking = run_case("forward_brake", flat, settings["initial_speed_m_s"],
                               -brake / parameters["max_brake_nm"], duration)
            records.extend(braking)
            tests.append({"test": "forward_brake", "passed": all(
                row["speed_before_m_s"] > 0 and row["acceleration_m_s2"] < 0
                and row["front_axle_load_n"] > expected_front + tolerance
                and row["rear_axle_load_n"] < expected_rear - tolerance for row in braking)})

            # 第四项涵盖前面三组，并检查恒定坡角下mg*cos(alpha)的总支撑力。
            for angle in settings["balance_slopes_deg"]:
                records.extend(run_case(f"balance_slope_{angle:g}", {**parameters, "slope_deg": angle},
                                        settings["initial_speed_m_s"], 0.0, duration))
            max_error = max(abs(row["load_balance_error_n"]) for row in records)
            tests.append({"test": "normal_load_balance", "passed": max_error <= tolerance and all(
                row["front_axle_load_n"] >= 0 and row["rear_axle_load_n"] >= 0 for row in records),
                "max_abs_balance_error_n": max_error, "control_dt_s": dt})
            passed = all(test["passed"] for test in tests)
            for test in tests:
                message = f"{test['test']}：{'通过' if test['passed'] else '未通过'}"
                print(message, flush=True)
                log.write(message + "\n")
            if not passed:
                raise AssertionError("有载荷检查未通过，请查看checks.json及原始CSV")
        except Exception as error:
            log.write(f"验证未完成或未通过：{error}\n")
            raise
        finally:
            if records:
                write_csv(output / "timeseries.csv", records)
            (output / "checks.json").write_text(json.dumps({"passed": passed, "tests": tests}, indent=2) + "\n")
    print(f"结果：{output}", flush=True)


if __name__ == "__main__":
    main()
