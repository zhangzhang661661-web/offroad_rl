"""10 m/s标准工况绘图，复用现有程序。"""
from src.simple_vehicle.model import ROOT
from .plot_standard import main

if __name__ == "__main__":
    main(output=ROOT / "results/randomization/10m/standard")
