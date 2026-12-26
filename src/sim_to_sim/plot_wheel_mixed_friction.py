"""读取新轮速模型的分段摩擦结果绘图，不启动测试。"""
from src.simple_vehicle.model import ROOT
from src.sim_to_sim.plot_mixed_friction import main


if __name__ == "__main__":
    main(ROOT / "configs/sim_to_sim/wheel_mixed_friction.yaml")
