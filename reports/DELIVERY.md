# 交付清单

本项目可作为指导书要求的简化车辆纵向控制研究交付：代码与MIT许可、模型场景、原始数据与评价程序、研究报告及演示视频均已提供。结论限于已测仿真工况，不将参数随机化或两平台吻合解释为真实车辆有效性。

## 交付前复核（2026-12-30）

在临时干净副本中运行，未覆盖历史结果，未重新训练网络。

| 检查 | 结果 |
| --- | --- |
| 全新Python 3.12环境安装README指定依赖、`pip check`、环境接口 | 通过；成功加载并推理53个已训练模型 |
| 官方shapes场景无界面最小运行、插件脚本编译 | 通过；编译无警告 |
| 车辆静置、驱动、制动、变质量、坡道五项测试 | 均通过 |
| Python物理检查、PI/PID及绘图；Gazebo平地PID及绘图 | 均通过 |
| 三个seed的平地跨仿真测试及绘图 | 12组两平台对照完成；24条RMSE记录与历史值一致 |
| 202个Python、181个Shell、81份配置、10份SDF；225个模型压缩包 | 语法、配置引用及模型压缩包完整性检查通过 |
| 主批次50个模型的训练记录；288份迁移CSV | 训练日志齐全；各50回合，随机化参数齐全；重算RMSE与保存值一致 |
| 已有演示视频 | 文件可完整解码；本轮未重新录屏 |

复核记录及本轮原始结果见[delivery_check](../results/delivery_check/)。已修正README的平地PID界面说明；该入口始终无界面运行。

系统Gazebo使用已有8.15.0，本轮未在空白Ubuntu上重装APT或验证GUI交互。APT依赖仅做安装解析检查，当前软件源可能提供更新的Harmonic 8.x版本。部分绘图出现Fontconfig缓存警告，但图像正常生成。第五阶段仅以终点±5%判定达标，其他阶段另报稳定时间；两种统计不可混用。滚阻、风阻、真实轮胎标定及新模型的坡道验证仍属已声明的局限。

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

## 3. 道路场景与纵向控制

| 内容 | 文件 |
| --- | --- |
| 实验设计、坡面选择、结果与局限 | [场景实验报告](scenarios.md) |
| 平地、5°/10°坡道及6段/100段过渡路面 | [flat](../scenes/flat/)、[slope](../scenes/slope/) |
| 分段摩擦路面 | [mixed_friction.sdf](../scenes/mixed_friction/mixed_friction.sdf) |
| 测试、绘图程序与实验参数 | [源码](../src/longitudinal_control/)、[启动脚本](../scripts/longitudinal_control/)、[配置](../configs/longitudinal_control/) |
| CSV、配置快照、日志、曲线及坡面分段对照 | [实验结果](../results/longitudinal_control/) |

已完成平地开环/PI/PID、坡道开环/PID及高低摩擦固定驱动/制动验证。坡面保留6段和100段两种取舍，仍有短时接触0及速度超调；接触设置未经真实轮胎—土壤标定。

## 4. 一维模型与强化学习控制

| 内容 | 文件 |
| --- | --- |
| 奖励调整、训练预算选择及控制器对照 | [一维车辆实验报告](simple_vehicle.md) |
| 车辆动力学与Gymnasium环境 | [model.py](../src/simple_vehicle/model.py)、[env.py](../src/simple_vehicle/env.py) |
| PI/PID、SAC训练、测试与绘图程序 | [源码](../src/simple_vehicle/)、[启动脚本](../scripts/simple_vehicle/) |
| 车辆、环境、奖励和实验参数 | [配置](../configs/simple_vehicle/) |
| 本阶段选定的固定3 m/s策略 | [SAC_50000_11.zip](../models/sac/fixed_3m/SAC_50000_11.zip) |
| 调参、固定/阶跃目标及随机目标结果 | [实验结果](../results/simple_vehicle/) |

已完成物理与接口检查、PI/PID基线、奖励及训练步数对照，以及十个测试seed的随机目标验证。SAC在所测目标上全程RMSE较低，但仍有残余偏差；本阶段简化模型不用于解释真实车轮打滑或接触细节。训练参数、seed、原始CSV与指标均在对应模型及结果目录记录。

## 5. 动力学失配

| 内容 | 文件 |
| --- | --- |
| 单因素与组合结果、C4/C7问题分析及处理 | [失配实验报告](mismatch.md) |
| 冻结Original SAC及C4/C7专用模型 | [模型](../models/sac/mismatch/) |
| 训练、测试、评价与绘图程序 | [源码](../src/mismatch/)、[启动脚本](../scripts/mismatch/) |
| 质量、坡度、牵引与组合工况参数 | [配置](../configs/mismatch/) |
| 单因素原始数据、指标与曲线 | [质量](../results/mismatch/mass/)、[坡度](../results/mismatch/slope/)、[牵引](../results/mismatch/traction/) |
| 组合表及失效诊断对照 | [组合工况](../results/mismatch/combined/summary.csv)、[C4](../results/mismatch/c4/)、[C7](../results/mismatch/c7/) |

已完成三个训练seed的冻结策略测试及C4/C7专用SAC对照。C7专用训练减小了原策略偏差；C4存在可量化的起步牵引限制，降低PI/PID的Ki后可完成任务。已记录C4专用SAC的错误速度平衡与持续制动，并分析训练预算和奖励权重的可能影响，尚未进行对应单因素训练验证。原参数、调整后结果及失败模型均保留；该阶段仍采用无独立轮速、零滚阻和零风阻的简化模型。

## 6. 动力学随机化

| 内容 | 文件 |
| --- | --- |
| 实验设计、扩大seed验证及收益与代价 | [随机化实验报告](randomization.md) |
| Original、Mass、Slope、Friction、Full训练及独立测试/绘图 | [源码](../src/randomization/)、[启动脚本](../scripts/randomization/)、[配置](../configs/randomization/) |
| 固定3 m/s、seed 15–24的五十个模型 | [模型](../models/sac/randomization/3m_10seeds/) |
| 十个seed的训练参数、原始CSV、指标与曲线 | [结果](../results/randomization/3m_10seeds/) |
| 10 m/s三个seed的补充对照 | [模型](../models/sac/randomization/10m/)、[结果](../results/randomization/10m/) |
| Mass的seed 12–21补充汇总及原数据来源 | [补充结果](../results/randomization/3m_seeds12_21/) |

已完成标准、范围内及范围外对照。Mass和Friction未显示稳定的平均精度收益；Slope在较大坡度下改善精度，但平地精度略降；Full提高C4/C7的稳定达标数量，但全程RMSE未一致改善，部分模型起步略慢，失败seed仍保留。10 m/s结果受基础训练偏差及部分工况物理时限约束，不能全部解释为泛化收益。训练与测试分离，原始数据和逐回合随机参数保留；结论限于当前简化模型，尚不足以分离Full各因素及交互作用的贡献。

## 7. 跨仿真部署与失配诊断

| 内容 | 文件 |
| --- | --- |
| 接口核对、场景结果与失配诊断 | [跨仿真报告](sim_to_sim.md) |
| 部署、测试及独立绘图程序 | [源码](../src/sim_to_sim/)、[启动脚本](../scripts/sim_to_sim/)、[配置](../configs/sim_to_sim/) |
| 平地、恒定5°/10°对照 | [平地](../results/sim_to_sim/flat/)、[5°](../results/sim_to_sim/slope5/)、[10°](../results/sim_to_sim/slope10/) |
| 双端6段/100段组合坡道 | [5°六段](../results/sim_to_sim/slope5_flat_box6/)、[5°百段](../results/sim_to_sim/slope5_flat_box100/)、[10°六段](../results/sim_to_sim/slope10_flat_box6/)、[10°百段](../results/sim_to_sim/slope10_flat_box100/) |
| 低摩擦起步失配案例及三步对照 | [旧模型](../results/sim_to_sim/mixed_friction_low_high/)、[独立轮速](../results/sim_to_sim/wheel_step1_low_high/)、[载荷转移](../results/sim_to_sim/wheel_step2_low_high/)、[平均力比](../results/sim_to_sim/wheel_step3_low_high_mean/) |
| 当前动力学模型与牵引标定 | [模型源码](../src/sim_to_sim/wheel_model.py)、[原始标定数据](../results/sim_to_sim/traction_calibration/) |

已完成三个训练seed的冻结策略部署，保留两平台原始CSV、参数、日志及对照图。平地与恒定坡道的主要指标接近；10°及组合路线仍有未达标控制器。低摩擦起步的瞬态失配通过独立轮速、载荷转移及前后轮平均力比逐步对照，Original/Full两平台车速差RMSE由0.2328/0.2351降至0.0058/0.0055 m/s，控制超调仍存在。旧wheel_vehicle实验已舍弃；当前模型补充结论限于原车平地3 m/s工况，不将有效力比视为真实轮胎—土壤系数。

运行命令统一见[COMMANDS.md](../COMMANDS.md)。
