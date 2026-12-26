"""新轮速模型与原Gazebo车辆对照，复用原测试流程，不训练策略。"""
from src.simple_vehicle.model import ROOT
from src.sim_to_sim.test_mixed_friction import main


if __name__ == "__main__":
    main(ROOT / "configs/sim_to_sim/wheel_mixed_friction.yaml")
