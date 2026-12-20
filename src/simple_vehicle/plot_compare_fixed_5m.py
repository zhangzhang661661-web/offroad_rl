"""读取5 m/s比较数据，沿用速度及带正负号动作的两幅图。"""
from .model import ROOT
from .plot_compare_fixed_3m import main


if __name__ == "__main__":
    main(output=ROOT / "results/simple_vehicle/sac_fixed_5m/comparison")
