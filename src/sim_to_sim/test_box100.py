"""第七阶段：两端5米、100段box路线测试。"""
from src.simple_vehicle.model import ROOT
from .test_road_common import run_test

if __name__ == "__main__":
    run_test(ROOT / "configs/sim_to_sim/box100.yaml")
