"""按配置绘制一组box路线的三个seed，不运行仿真。"""
import argparse
import yaml

from src.simple_vehicle.model import ROOT
from .plot_flat import NAMES, plot_seed
import matplotlib.pyplot as plt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", help="路线测试的YAML配置")
    args = parser.parse_args()
    config_path = ROOT / args.config
    settings = yaml.safe_load(config_path.read_text())
    for seed in settings["training_seeds"]:
        output = ROOT / settings["result_dir"] / f"SAC_seed{seed}_test"
        required = [output / name / filename for name in NAMES
                    for filename in ("timeseries.csv", "python.csv", "wheel_contact.csv")]+[output / "model_metrics.csv"]
        missing = [path for path in required if not path.is_file()]
        if missing:
            parser.error(f"测试数据不完整，缺少：{missing[0]}\n"
                         f"请先运行：bash scripts/sim_to_sim/test_{settings['case_name']}.sh --gui")
    plt.rcParams.update({"font.size": 12, "lines.linewidth": 1.8})
    for seed in settings["training_seeds"]:
        output = ROOT / settings["result_dir"] / f"SAC_seed{seed}_test"
        plot_seed(seed, settings, output, settings["label"])


if __name__ == "__main__":
    main()
