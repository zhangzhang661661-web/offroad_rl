# 环境模块（目录示意）

本目录仅说明环境模块的位置，不参与当前程序运行。实际代码继续保留在原位置：

- 基础速度环境：[src/simple_vehicle/env.py](../src/simple_vehicle/env.py)。
- 随机化环境：[src/randomization/env.py](../src/randomization/env.py)。
- 独立轮速环境：[src/sim_to_sim/wheel_env.py](../src/sim_to_sim/wheel_env.py)。
- 独立轮速分段摩擦环境：[src/sim_to_sim/wheel_friction_env.py](../src/sim_to_sim/wheel_friction_env.py)。

环境负责重置、步进、观测、奖励和终止规则；动力学模型另见 [models/README.md](../models/README.md)。

运行命令、导入路径及实验参数保持不变。
