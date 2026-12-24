"""10 m/s坡度绘图，复用现有程序。"""
from src.simple_vehicle.model import ROOT
from .plot_out_common import plot_test

if __name__ == "__main__":
    plot_test("slope", result_dir=ROOT / "results/randomization/10m/out_of_range")
