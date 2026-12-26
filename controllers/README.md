# 控制器模块（目录示意）

本目录仅说明控制器模块的职责，不参与当前程序运行。实际实现继续使用原位置：

- 共用PI、PID控制器：位于 [src/simple_vehicle/common_tools.py](../src/simple_vehicle/common_tools.py) 的 `TorquePI`、`TorquePID`。
- Gazebo纵向控制实验：控制计算仍保留在 [src/longitudinal_control/](../src/longitudinal_control/) 对应实验程序中。
- SAC算法：直接使用Stable-Baselines3的 `SAC`；训练及测试程序仍在 `src/` 的对应阶段目录中，已训练模型仍在 [models/sac/](../models/sac/)。

没有在本目录复制控制算法，运行命令与参数保持不变。
