"""沿用3 m/s训练的SAC，与PI/PID比较固定5 m/s跟踪。"""
from .compare_fixed_3m import main
from .model import CONFIG_DIR, ROOT


if __name__ == "__main__":
    main(config_path=CONFIG_DIR / "compare_fixed_5m.yaml",
         output=ROOT / "results/simple_vehicle/sac_fixed_5m/comparison")
