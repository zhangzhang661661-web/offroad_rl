#!/usr/bin/python3
"""运行一维模型的基础物理检查，保存配置、日志和原始计算数据。"""
import csv
from datetime import datetime
import hashlib
import json
import math
from pathlib import Path
import platform
import subprocess

import yaml

from model import CONFIG_FILES, ROOT, VehicleModel, load_config


def check(condition, message):
    if not condition:
        raise AssertionError(message)


def main():
    config = load_config()
    output = ROOT/"results/simple_vehicle/validation"/datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    output.mkdir(parents=True)
    (output/"config.yaml").write_text(yaml.safe_dump(config, allow_unicode=True, sort_keys=False))
    metadata = {
        "model": "Python 1D (not Gazebo)", "python": platform.python_version(),
        "pyyaml": yaml.__version__, "seed": config["seed"], "random_sampling": False,
        "git_commit": subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip(),
        "sha256": {str(path.relative_to(ROOT)): hashlib.sha256(path.read_bytes()).hexdigest()
                   for path in (*CONFIG_FILES, ROOT/"src/simple_vehicle/model.py", Path(__file__).resolve())},
    }
    (output/"metadata.json").write_text(json.dumps(metadata, indent=2)+"\n")
    cases = {}
    try:
        for case in config["validation_cases"]:
            parameters = {**config["vehicle"], **case.get("changes", {})}
            model = VehicleModel(parameters)
            model.reset(case["initial_speed_m_s"])
            count = round(case["duration_s"]/parameters["control_dt_s"])
            check(count > 0 and math.isclose(count*parameters["control_dt_s"], case["duration_s"]), "检查时长必须与控制周期对齐")
            rows = [model.advance(case["action"]) for _ in range(count)]
            with (output/(case["name"]+".csv")).open("w", newline="") as file:
                writer = csv.DictWriter(file, rows[0].keys())
                writer.writeheader()
                writer.writerows(rows)
            cases[case["name"]] = rows

        rest, coast = cases["rest"], cases["coast"]
        check(all(row["speed_m_s"] == 0 for row in rest), "平地静置失败")
        check(all(row["speed_m_s"] == coast[0]["speed_m_s"] for row in coast), "无阻力自由滑行不应减速")
        drive, heavy = cases["drive"], cases["heavy"]
        check(all(0 < b["speed_m_s"] < a["speed_m_s"] for a,b in zip(drive,heavy)), "相同动作下，重车应加速更慢")
        brake = cases["brake"]
        check(all(0 <= b["speed_m_s"] <= a["speed_m_s"] for a,b in zip(brake,brake[1:])), "制动应减速且不自行倒车")
        check(brake[-1]["speed_m_s"] < .05, "制动未能接近停止")
        check(cases["uphill"][-1]["speed_m_s"] < 0, "无驱动、无驻车制动时上坡应后溜")
        high, low = cases["high_traction"], cases["low_traction"]
        check(low[-1]["speed_m_s"] < high[-1]["speed_m_s"], "低牵引上限应限制加速度")
        check(all(row["traction_limited_fraction"] == 1 for row in low), "低牵引工况未触及上限")
        # 与原Gazebo固定驱动高摩擦结果一致的解析量级：3 N·m/轮约3.077 m/s²。
        check(math.isclose(high[0]["mean_acceleration_m_s2"], 3.076923076923077, rel_tol=1e-9), "高摩擦加速度量级不一致")
        check(math.isclose(low[0]["mean_acceleration_m_s2"], 1.962, rel_tol=1e-9), "低牵引上限量级不一致")
        for kind in ("rolling", "air"):
            forward, reverse = cases[kind+"_forward"], cases[kind+"_reverse"]
            check(0 < forward[-1]["speed_m_s"] < coast[-1]["speed_m_s"], kind+"阻力应让车辆减速")
            check(all(math.isclose(a["speed_m_s"], -b["speed_m_s"], abs_tol=1e-12)
                      for a,b in zip(forward,reverse)), kind+"阻力在前进与后退时应对称")
            column = "mean_rolling_resistance_n" if kind == "rolling" else "mean_air_resistance_n"
            check(all(a[column] > 0 and b[column] < 0 for a,b in zip(forward,reverse)), kind+"阻力方向错误")
        summary = {"passed": True, "cases": {
            name: {"final_speed_m_s": rows[-1]["speed_m_s"],
                   "first_acceleration_m_s2": rows[0]["mean_acceleration_m_s2"]}
            for name, rows in cases.items()}}
        (output/"summary.json").write_text(json.dumps(summary, indent=2)+"\n")
        (output/"run.log").write_text(f"Python一维运动模型：{len(cases)}个检查工况通过。\n无随机采样；无Gazebo运行；未计算车轮打滑或接触状态。\n非零阻力仅用于计算检查，未标定为真实车辆参数。\n")
    except Exception as error:
        (output/"run.log").write_text(f"基础检查失败：{error}\n")
        raise
    print(f"{len(cases)}个检查工况通过。")
    for name, result in summary["cases"].items():
        print(f"{name}: 末速度 {result['final_speed_m_s']:.6f} m/s")
    print(f"结果：{output}")


if __name__ == "__main__":
    main()
