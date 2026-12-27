"""十个seed的标准测试：Slope和Full分别与Original、PID对照。"""
from src.simple_vehicle.model import ROOT
from .test_common import run_test

if __name__ == "__main__":
    for group in ("slope", "full"):
        run_test(group, config_path=ROOT / "configs/randomization/test_standard_slope_full_3m_10seeds.yaml",
                 result_dir=ROOT / "results/randomization/3m_10seeds/standard")
