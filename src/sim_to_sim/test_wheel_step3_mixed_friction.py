"""第三步：Python取近似系数，Gazebo保持原参数；每组均重新独立闭环运行。"""
from src.simple_vehicle.model import ROOT
from src.sim_to_sim.test_mixed_friction import main


if __name__ == "__main__":
    main(ROOT / "configs/sim_to_sim/wheel_step3_mixed_friction.yaml")
