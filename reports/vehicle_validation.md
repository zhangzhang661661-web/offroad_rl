# 四轮车辆基础物理验证

通过五项测试检查原车的物理响应、轮端扭矩接口及状态读取，为速度控制实验提供基础。

## 模型文件与来源

车辆为项目自建的最简四轮模型，由生成程序根据公共配置生成。车身为长方体，四轮为刚性圆柱，通过转动关节连接，无悬架和轮胎弹性。插件向关节施加扭矩，运动由Gazebo物理引擎计算。

| 文件 | 用途 |
| --- | --- |
| [model.sdf](../models/four_wheel/model.sdf) | 车辆几何、碰撞体、质量、惯量及关节 |
| [model.config](../models/four_wheel/model.config) | 模型名称、版本与作者信息 |
| [generate.py](../src/vehicle_validation/generate.py) | 根据配置生成车辆及基础平地场景 |
| [vehicle.json](../configs/vehicle.json) | 公共车辆参数 |
| [FourWheelSystem.cc](../models/four_wheel/FourWheelSystem.cc) | 轮端驱动、制动及物理状态发布 |

## 主要参数

以下为基准车辆参数，长度、质量和惯量分别采用m、kg、kg·m²。

| 参数 | 数值 |
| --- | --- |
| 车身质量 / 单轮质量 / 整车质量 | 20 / 1 / 24 kg |
| 车身长×宽×高 | 1.00×0.50×0.20 m |
| 车轮半径 / 宽度 | 0.15 / 0.08 m |
| 轴距 / 轮距 | 0.70 / 0.62 m |
| 车身质心高度 / 整车质心高度 | 0.300 / 0.275 m，按平地几何计算 |
| 车身惯量 Ixx / Iyy / Izz | 0.48333 / 1.73333 / 2.08333 kg·m² |
| 单轮绕轮轴转动惯量 | 0.01125 kg·m² |
| 基准车轮及地面 mu / mu2 | 0.8 / 0.8 |
| 单轮驱动 / 制动指令幅值上限 | 5 / 5 N·m |
| 制动轮速平滑参数 | 0.5 rad/s |
| 指令超时时间 | 0.5 s，按仿真时间计 |
| 物理步长 / seed | 0.001 s / 42 |

惯量按均匀长方体和实心圆柱计算。5 N·m为单轮指令上限，基础驱动与制动测试使用1 N·m。mu、mu2为仿真接触设置，未经真实轮胎—土壤附着标定。

## 测试内容

| 测试 | 检查内容 |
| --- | --- |
| 静置 `rest` | 是否明显穿地、持续跳动或翻转 |
| 固定驱动 `drive` | 恒定轮端扭矩下是否合理加速 |
| 固定制动 `brake` | 制动方向是否正确、车速是否下降 |
| 质量变化 `mass` | 相同驱动指令下，增重后的加速度是否降低 |
| 固定坡道 `slope` | 零驱动时是否产生合理的坡道自由运动 |

质量测试仅改变车身质量与对应惯量，车轮参数保持不变；具体参数记录在各次结果的 `report.md` 中。

## 运行命令

在项目根目录执行，使用系统Python。首次运行前编译插件：

```bash
bash scripts/vehicle_validation/build.sh
/usr/bin/python3 src/vehicle_validation/test_vehicle.py rest --gui
/usr/bin/python3 src/vehicle_validation/test_vehicle.py drive --gui
/usr/bin/python3 src/vehicle_validation/test_vehicle.py brake --gui
/usr/bin/python3 src/vehicle_validation/test_vehicle.py mass --gui
/usr/bin/python3 src/vehicle_validation/test_vehicle.py slope --gui
```

程序自动启动Gazebo。窗口加载后在终端按Enter开始，测试结束后手动关闭窗口，再保存结果。省略 `--gui` 可无界面运行。

## 结果与判读

结果保存到 `results/vehicle_validation/<测试名称>/`：

- `timeseries.csv`：速度、姿态、轮速及扭矩等原始数据。
- `curves.png`：测试曲线。
- `report.md`：检查结果、异常、参数、seed及版本记录。

已有结果时程序拒绝覆盖；如需重跑，先备份并移走对应测试目录。

实际车速和轮速来自Gazebo物理状态。记录的执行器合扭矩不等于轮地牵引力；质量测试用于比较加速响应，不能据此验证加速度与质量严格成反比。测试是否通过，以对应报告和原始数据为准。
