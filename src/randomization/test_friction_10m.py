"""10 m/s牵引条件测试，复用现有程序。"""
from src.simple_vehicle.model import ROOT
from .test_common import run_test

if __name__ == "__main__":
    run_test("friction", config_path=ROOT / "configs/randomization/test_in_range_10m.yaml",
             result_dir=ROOT / "results/randomization/10m/in_range")
