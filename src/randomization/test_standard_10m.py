"""10 m/s标准工况测试，复用现有程序。"""
from src.simple_vehicle.model import ROOT
from .test_standard import main

if __name__ == "__main__":
    main(config_path=ROOT / "configs/randomization/test_standard_10m.yaml",
         output=ROOT / "results/randomization/10m/standard")
