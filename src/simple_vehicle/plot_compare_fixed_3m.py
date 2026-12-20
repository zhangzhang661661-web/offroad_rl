"""只读取PI/PID/SAC比较CSV，绘制速度和保留正负号的动作。"""
import csv

import numpy as np

from .common_tools import plot_curves
from .model import ROOT

OUTPUT = ROOT / "results/simple_vehicle/sac_fixed_3m/comparison"


def main(output=OUTPUT):
    data, reference = {}, None
    for name in ("pi", "pid", "sac"):
        with (output / name / "timeseries.csv").open(newline="") as file:
            rows = list(csv.DictReader(file))
        if not rows:
            raise ValueError(f"{name}的CSV为空")
        for row in rows:
            for key in ("command_time_s", "time_s", "target_speed_m_s", "speed_m_s", "action", "speed_before_m_s"):
                row[key] = float(row[key])
                if not np.isfinite(row[key]):
                    raise ValueError(f"{name}的CSV存在无效数值")
        grid = ([row["time_s"] for row in rows], [row["command_time_s"] for row in rows],
                [row["target_speed_m_s"] for row in rows], rows[0]["speed_before_m_s"])
        if reference is None:
            reference = grid
        elif any(np.shape(a) != np.shape(b) or not np.allclose(a, b, rtol=0, atol=1e-9)
                 for a, b in zip(reference, grid)):
            raise ValueError("三个控制器的时间、目标或初始速度不一致")
        data[name] = rows
    config = {"environment": {"duration_s": reference[0][-1], "initial_speed_m_s": reference[-1]}}
    plot_curves(data, config, output)
    print(f"图片：{output / 'curves.png'}")


if __name__ == "__main__":
    main()
