"""十个seed的标准测试，两种随机化分别与Original SAC、PID对照。"""
from src.simple_vehicle.model import ROOT
from .test_common import run_test

if __name__ == "__main__":
    for group in ("mass", "friction"):
        run_test(group, config_path=ROOT / "configs/randomization/test_standard_3m_10seeds.yaml",
                 result_dir=ROOT / "results/randomization/3m_10seeds/standard")
