"""读取恒定坡道测试结果，按坡度和seed分别绘图。"""
import argparse

import yaml

from src.simple_vehicle.model import ROOT
from .plot_flat import NAMES, plot_seed
import matplotlib.pyplot as plt


def main():
    settings = yaml.safe_load((ROOT / "configs/sim_to_sim/slope.yaml").read_text())
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--slope", type=int, choices=[case["slope_deg"] for case in settings["scenes"]],
                        required=True, help="选择需要绘图的恒定坡角")
    angle = parser.parse_args().slope
    settings["scenes"] = [case for case in settings["scenes"] if case["slope_deg"] == angle]
    for case in settings["scenes"]:
        for seed in settings["training_seeds"]:
            output = ROOT / "results/sim_to_sim" / f"slope{case['slope_deg']:g}" / f"SAC_seed{seed}_test"
            required = [output / name / filename for name in NAMES
                        for filename in ("timeseries.csv", "python.csv")]+[output / "model_metrics.csv"]
            missing = [path for path in required if not path.is_file()]
            if missing:
                parser.error(f"坡道测试数据不完整，缺少：{missing[0]}\n"
                             f"请先完成测试：bash scripts/sim_to_sim/test_slope{angle}.sh --gui")
    plt.rcParams.update({"font.size": 12, "lines.linewidth": 1.8})
    for case in settings["scenes"]:
        angle = case["slope_deg"]
        for seed in settings["training_seeds"]:
            output = ROOT / "results/sim_to_sim" / f"slope{angle:g}" / f"SAC_seed{seed}_test"
            plot_seed(seed, settings, output, f"Slope {angle:g} deg")


if __name__ == "__main__":
    main()
