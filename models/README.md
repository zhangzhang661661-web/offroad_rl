# 模型说明

- Gazebo车辆模型：[four_wheel/](four_wheel/)，包含车辆SDF及轮端扭矩插件。
- 已训练SAC模型：[sac/](sac/)，保存网络权重等训练成果。

## Python动力学模型（位置示意）

以下代码仍保留在原位置，没有移动或改变导入：

- 基础一维模型：[src/simple_vehicle/model.py](../src/simple_vehicle/model.py)，计算车身纵向运动，采用简化牵引上限，不独立计算四轮转速。
- 独立轮速模型：[src/sim_to_sim/wheel_model.py](../src/sim_to_sim/wheel_model.py)，计算车身纵向运动、四轮转速和前后轴载荷。

动力学模型负责受力和运动积分；环境接口见 [environments/README.md](../environments/README.md)。
