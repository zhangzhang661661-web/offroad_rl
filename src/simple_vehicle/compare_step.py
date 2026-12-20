"""固定20秒阶跃目标下比较PI、PID和已有SAC，只记录测试数据。"""
from .compare_fixed_3m import main
from .model import CONFIG_DIR, ROOT


if __name__ == "__main__":
    main(config_path=CONFIG_DIR / "compare_step.yaml",
         output=ROOT / "results/simple_vehicle/sac_step/comparison")
