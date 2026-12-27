"""标准工况分两组绘图，只读取已有结果。"""
from src.simple_vehicle.model import ROOT
from .plot_standard import main

if __name__ == "__main__":
    for group, label in (("mass", "Mass-Random SAC"), ("friction", "Friction-Random SAC")):
        controllers = [("original_sac", "Original SAC", "tab:blue"),
                       ("randomized_sac", label, "tab:orange"),
                       ("pid", "PID", "tab:green")]
        main(output=ROOT / "results/randomization/3m_10seeds/standard" / group,
             controllers=controllers, case_name="standard")
