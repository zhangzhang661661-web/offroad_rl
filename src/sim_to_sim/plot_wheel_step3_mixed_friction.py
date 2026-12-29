"""绘制第三步Python近似系数与原Gazebo实测数据的对照。"""
from src.simple_vehicle.model import ROOT
from src.sim_to_sim.plot_mixed_friction import main


if __name__ == "__main__":
    main(ROOT / "configs/sim_to_sim/wheel_step3_mixed_friction.yaml")
