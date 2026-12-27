"""十个seed的范围外组合工况测试，复用原测试逻辑。"""
from src.simple_vehicle.model import ROOT
from .test_out_common import run_test

if __name__ == "__main__":
    run_test("full", config_path=ROOT / "configs/randomization/test_out_of_range_slope_full_3m_10seeds.yaml",
             result_dir=ROOT / "results/randomization/3m_10seeds/out_of_range")
