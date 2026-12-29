"""读取第二步载荷转移模型的迁移结果绘图，不运行仿真。"""
from src.simple_vehicle.model import ROOT
from src.sim_to_sim.plot_mixed_friction import main


if __name__ == "__main__":
    main(ROOT / "configs/sim_to_sim/wheel_step2_mixed_friction.yaml")
