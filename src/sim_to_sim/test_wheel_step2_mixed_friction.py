"""第二步独立轮速及载荷转移模型：低摩擦起步至高摩擦的迁移对照。"""
from src.simple_vehicle.model import ROOT
from src.sim_to_sim.test_mixed_friction import main


if __name__ == "__main__":
    main(ROOT / "configs/sim_to_sim/wheel_step2_mixed_friction.yaml")
