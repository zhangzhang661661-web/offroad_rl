"""复用现有训练程序，训练目标10 m/s的四种随机化SAC。"""
from src.simple_vehicle.model import ROOT
from .train_sac import main

if __name__ == "__main__":
    main(plan_path=ROOT / "configs/randomization/train_sac_10m.yaml",
         model_dir=ROOT / "models/sac/randomization/10m",
         result_dir=ROOT / "results/randomization/10m/train")
