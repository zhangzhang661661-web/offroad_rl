# 交付清单

按实验阶段逐项检查、补充。

## 1. 硬件与模拟器安装

| 内容 | 文件 |
| --- | --- |
| 硬件配置与平台选择 | [硬件检查记录](hardware_report.md) |
| Gazebo版本、场景加载与播放/暂停验证 | [安装验证记录](installation.md) |
| 最小检查截图 | [场景加载](../results/simulator_check/gazebo_harmonic_shapes_loaded.png)、[运行](../results/simulator_check/gazebo_harmonic_running.png)、[暂停](../results/simulator_check/gazebo_harmonic_paused.png) |

硬件与安装记录已整理；当前安装步骤及依赖版本见[README](../README.md)。

## 2. 四轮车辆与物理验证

| 内容 | 文件 |
| --- | --- |
| 模型来源、参数表及运行命令 | [车辆验证说明](vehicle_validation.md) |
| 车辆模型与轮端扭矩插件 | [four_wheel](../models/four_wheel/) |
| 公共车辆配置 | [vehicle.json](../configs/vehicle.json) |
| 五项测试程序（测试及绘图） | [test_vehicle.py](../src/vehicle_validation/test_vehicle.py) |
| 静置、驱动、制动、质量变化、坡道结果 | [rest](../results/vehicle_validation/rest/)、[drive](../results/vehicle_validation/drive/)、[brake](../results/vehicle_validation/brake/)、[mass](../results/vehicle_validation/mass/)、[slope](../results/vehicle_validation/slope/) |

五项历史测试报告均为PASS，各组保留原始CSV、曲线、报告和录像。已核对数据与主要物理响应。
