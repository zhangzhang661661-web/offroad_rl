# 跨仿真验证

## 实验设置

将Python环境训练的策略冻结后部署到Gazebo Sim 8.15.0（DART）。复用原车和`scenes/flat/flat2.sdf`，初速度0、目标3 m/s、时长20 s、控制周期0.02 s。一条命令依次运行配置中的训练seed 12、13、14，每组对比对应seed的Original SAC、Full-Random SAC及PI、PID，结果按seed分别保存。PI/PID本身没有训练seed，分别运行只为便于各组独立查看，不作为三个独立训练样本。

观测为`[v, v_ref, v_ref-v, previous_action]`，使用未经归一化的float32数值。正动作映射为每轮驱动扭矩，负动作映射为每轮制动扭矩，满幅均为5 N·m。PI/PID复用同一接口，参数见`configs/sim_to_sim/flat.yaml`。

每组重新启动服务器加载场景，完成独立物理重置；确认指令被插件接收后推进20个1 ms物理步。实际速度读取`/four_wheel/body_twist.linear.x`，未直接设置车辆速度或位姿。另用相同配置运行Python对照。

## 结果

下表为此前8组测试的记录，SAC报告三个训练seed的均值，±数值为样本标准差。当前按seed分别保存的测试结果，以各seed目录中的CSV为准。

| 控制器 | Python RMSE（m/s） | Gazebo RMSE（m/s） | Gazebo末速度绝对误差（m/s） | Gazebo ±5%稳定时间（s） |
|---|---:|---:|---:|---:|
| PI | 0.4019 | 0.4020 | 0.0407 | 1.80 |
| PID | 0.4222 | 0.4223 | 0.0454 | 1.96 |
| Original SAC | 0.2915 ± 0.0006 | 0.2919 ± 0.0006 | 0.0342 | 0.59 |
| Full-Random SAC | 0.2957 ± 0.0050 | 0.2961 ± 0.0050 | 0.0482 | 0.59 |

8组均完成1000次控制，末速度均在目标±5%以内，按原满幅判据统计的执行器饱和比例均为0。插件实际施加扭矩与映射的最大校验差为`2.4e-7 N·m`，处于Float_V数值精度量级。

## 发现与处理

- 多路状态订阅时，Python同步步进请求超时；改用独立通信进程请求步进后通过验证。仅修改新部署接口，原车辆、插件、场景及模型权重未改动。
- Python与Gazebo曲线基本重合。启动阶段最大车速差约0.043 m/s；1 s后八组最大差小于0.00025 m/s。标准平地未观察到明显迁移退化，Full-Random也未优于Original；不能据此推断其他工况。
- 按0.02 s保存的接触采样中，每组前轮在0.02 s各有一次0，0.04～20 s四轮均为1，无未知值。0只表示未报告接触，不作为真实离地证明，也不代表已检查每个1 ms物理步。
- 首批运行进程被中断（退出码143）；保留六组完整轨迹，剩余seed 14两组从零初速度重新运行完成，记录见`run.log`。

当前仍沿用无显式滚动阻力、无空气阻力的标准模型。平地接口验证通过；恒定坡道迁移及失配诊断尚未开展。

## 文件

结果统一保存在`results/sim_to_sim/flat/SAC_seed12_test/`、`SAC_seed13_test/`、`SAC_seed14_test/`。每个seed目录中有`pi/`、`pid/`、`original_sac/`、`full_random_sac/`四组结果，各组保存`timeseries.csv`、`python.csv`、`metrics.json`、`interface_checks.json`、`gazebo.log`及`curves.png`。每个seed目录中的`comparison.png`对比四个控制器的速度与动作，`summary.png`对比两种仿真环境的RMSE与最终误差，`model_metrics.csv`保存指标，`run.log`保存版本、配置与文件校验值。不混合不同seed求平均。

- 测试全部seed：`bash scripts/sim_to_sim/test_flat.sh --gui`（已有结果时拒绝覆盖）。窗口加载后在终端按Enter开始，不点击GUI播放；省略`--gui`则无界面运行。
- 绘制全部seed：`bash scripts/sim_to_sim/plot_flat.sh`。
- seed列表取自`configs/sim_to_sim/flat.yaml`中的`training_seeds`，无需命令行指定。

## 恒定坡道测试（待运行）

使用现有`scenes/slope/slope.sdf`与`slope10.sdf`，从碰撞平面法向量核对坡角分别为5°、10°。目标仍为3 m/s、初速度0、时长20 s，车辆、模型权重、PI/PID参数、动作映射及控制周期沿用平地设置；Python对照只改变车辆配置中的测试坡度。

5°与10°使用独立启动命令，共用Python程序和配置。每个坡度的一条命令依次测试seed 12、13、14，每个seed对比PI、PID、Original SAC与Full-Random SAC。CSV记录实测纵向速度、控制指令、插件送入关节的净扭矩、车身俯仰、原始四轮接触状态及几何坡角。俯仰角为rad，绘图转为deg；车头抬起时pitch为负。

结果分别保存到`results/sim_to_sim/slope5/SAC_seed12_test/`与`slope10/SAC_seed12_test/`等目录，数据和图的组织方式与平地一致。配置为`configs/sim_to_sim/slope.yaml`，运行命令见`COMMANDS.md`。本次仅编写程序，尚未运行坡道迁移仿真，不能提前判定迁移是否成功。

- 5°测试／绘图：`bash scripts/sim_to_sim/test_slope5.sh --gui`、`bash scripts/sim_to_sim/plot_slope5.sh`。
- 10°测试／绘图：`bash scripts/sim_to_sim/test_slope10.sh --gui`、`bash scripts/sim_to_sim/plot_slope10.sh`。
