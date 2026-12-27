"""Slope和Full的标准结果分别绘图，不重新运行实验。"""
from src.simple_vehicle.model import ROOT
from .plot_standard import main

if __name__ == "__main__":
    for group, label in (("slope", "Slope-Random SAC"), ("full", "Full-Random SAC")):
        controllers = [("original_sac", "Original SAC", "tab:blue"),
                       ("randomized_sac", label, "tab:orange"),
                       ("pid", "PID", "tab:green")]
        main(output=ROOT / "results/randomization/3m_10seeds/standard" / group,
             controllers=controllers, case_name="standard")
