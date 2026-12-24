"""10 m/s组合绘图，复用现有程序。"""
from src.simple_vehicle.model import ROOT
from .plot_common import plot_test

if __name__ == "__main__":
    plot_test("full", result_dir=ROOT / "results/randomization/10m/in_range")
