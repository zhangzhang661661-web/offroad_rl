"""读取分段目标CSV，绘制速度和带正负号的动作。"""
from .model import ROOT
from .plot_compare_fixed_3m import main


if __name__ == "__main__":
    main(output=ROOT / "results/simple_vehicle/sac_segments/comparison")
