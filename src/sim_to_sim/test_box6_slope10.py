"""第七阶段：10°双端5米、6段box路线测试。"""
from src.simple_vehicle.model import ROOT
from .test_road_common import run_test

if __name__ == "__main__":
    run_test(ROOT / "configs/sim_to_sim/box6_slope10.yaml")
