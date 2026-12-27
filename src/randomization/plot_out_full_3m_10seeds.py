"""十个seed的范围外组合工况绘图，沿用原图形风格。"""
from src.simple_vehicle.model import ROOT
from .plot_out_common import plot_test

if __name__ == "__main__":
    plot_test("full", result_dir=ROOT / "results/randomization/3m_10seeds/out_of_range")
