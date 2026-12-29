"""第三步模型平地测试的独立绘图，读取新目录，不修改原flat结果。"""
import argparse

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import yaml

from src.simple_vehicle.model import ROOT
from .plot_flat import NAMES, plot_seed

CONFIG = ROOT / "configs/sim_to_sim/wheel_step3_flat.yaml"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.parse_args()
    settings = yaml.safe_load(CONFIG.read_text())
    for seed in settings["training_seeds"]:
        output = ROOT / settings["result_dir"] / f"SAC_seed{seed}_test"
        required = [output / name / filename for name in NAMES
                    for filename in ("python.csv", "timeseries.csv")]
        required.append(output / "model_metrics.csv")
        missing = [path for path in required if not path.is_file()]
        if missing:
            parser.error(f"缺少：{missing[0]}；请先运行test_wheel_step3_flat.sh")
    plt.rcParams.update({"font.size": 12, "lines.linewidth": 1.8})
    for seed in settings["training_seeds"]:
        output = ROOT / settings["result_dir"] / f"SAC_seed{seed}_test"
        plot_seed(seed, settings, output=output, scene_label="Flat | step3 Python model")


if __name__ == "__main__":
    main()
