"""比较2→1→3→0 m/s分段目标，每段5秒，只记录测试数据。"""
from .compare_fixed_3m import main
from .model import CONFIG_DIR, ROOT


if __name__ == "__main__":
    main(config_path=CONFIG_DIR / "compare_segments.yaml",
         output=ROOT / "results/simple_vehicle/sac_segments/comparison")
