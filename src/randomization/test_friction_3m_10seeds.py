"""十个seed的范围内牵引条件测试，复用原测试逻辑。"""
from src.simple_vehicle.model import ROOT
from .test_common import run_test

if __name__ == "__main__":
    run_test("friction", config_path=ROOT / "configs/randomization/test_in_range_3m_10seeds.yaml",
             result_dir=ROOT / "results/randomization/3m_10seeds/in_range")
