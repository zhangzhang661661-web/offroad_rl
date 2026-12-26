# 越野四轮车辆仿真

一维Python车辆模型和Gymnasium速度控制环境已建立，参数、用法和简化假设见 [一维模型说明](docs/simple_vehicle.md)。一维模型及后续强化学习使用Conda环境 `offroad_rl`，依赖版本见 `environment.yml`。物理基础检查与官方环境接口检查通过；目标3 m/s的PI/PID基线已跑通，新奖励SAC的50000步组已完成10个seed验证，最后2秒均满足目标±2%和±5%的误差带，当前保留该组用于后续对比，现有Gazebo实验保持不变。PI/PID控制器和共用工具在 `src/simple_vehicle/common_tools.py`，分别运行 `bash scripts/simple_vehicle/pi_loop.sh`、`bash scripts/simple_vehicle/pid_loop.sh`，各自生成CSV、指标及曲线，脚本自动使用Conda环境。

SAC调参程序、配置、脚本、模型及结果已归入各自的 `sac_tuning/`，按实验先后使用5组编号目录，详见 [目录与实验组说明](docs/simple_vehicle.md#sac调参记录按训练先后整理)。当前选用第5组50000步模型。

本阶段配置按用途拆分到 `configs/simple_vehicle/`。PI、PID的每次结果只保存 `timeseries.csv`、`curves.png`、`metrics.json` 和 `run.log`；实际参数、seed和版本统一记录在日志中。

SAC训练曲线单独绘制：`bash scripts/simple_vehicle/sac_tuning/original_reward_1/plot_training.sh`。读取已有训练CSV，在原训练结果目录生成 `learning_curve.png`，无需重新训练。

SAC参数在 `configs/simple_vehicle/sac_tuning/original_reward_1/sac.yaml`。固定3 m/s、随机分段目标两类训练已完成：各保存10000/20000/50000步，共6组，每组训练seed为1～10，共60个模型。模型放在 `models/sac/sac_tuning/original_reward_1/类别/预算/SAC_预算_seed.zip`，训练记录在 `results/simple_vehicle/sac_tuning/original_reward_1/train/类别/预算/SAC_预算_seed/`。模型、CSV和日志完整性检查通过；固定速度的30个模型已完成一轮评价，早期奖励组三种预算的±2%达标数量为3/10、2/10、3/10，±5%为4/10、4/10、5/10，变速组尚未评价。当前 `test_sac.py` 仍是旧版单模型入口，尚未适配新配置和目录，暂不运行。变速训练模型先保留，后续可能舍弃，详见说明文档。

固定3 m/s的三种SAC预算评价：`bash scripts/simple_vehicle/sac_tuning/original_reward_1/test.sh`；评价后单独绘图：`bash scripts/simple_vehicle/sac_tuning/original_reward_1/plot.sh`。配置在 `configs/simple_vehicle/sac_tuning/original_reward_1/sac_comparison.yaml`，新结果保存到 `results/simple_vehicle/sac_tuning/original_reward_1/test/fixed_3m/时间戳/`。本轮只比较30个固定速度SAC，不包含PI/PID；绘图生成上下两个子图的 `curves.png`，上图平均速度，下图平均绝对动作；标准差保留在统计表中。

本项目使用 Gazebo Harmonic 研究四轮车辆的纵向速度控制。目前可以在平地场景加载车辆，并向四个车轮分别发送驱动和制动扭矩。已使用的环境为 Ubuntu 24.04、Gazebo Sim 8.15.0 和系统 G++ 13.3.0。

Gazebo测试与绘图继续使用 `/usr/bin/python3`。绘图依赖通过 `sudo apt install python3-matplotlib` 安装，运行Gazebo测试前可用 `conda deactivate` 退出已激活的 Conda 环境。

## 启动

```bash
cd ~/Projects/offroad_rl
bash scripts/vehicle_validation/build.sh
bash scripts/vehicle_validation/run.sh
```

首次使用或修改 C++ 插件后运行构建脚本，日常启动只需运行 `bash scripts/vehicle_validation/run.sh`。Gazebo 默认暂停，点击左下角 ▶ 开始仿真。

## 目录

| 路径 | 用途 |
| --- | --- |
| `configs/vehicle.json` | 车辆尺寸、质量、扭矩限幅和接触参数 |
| `models/four_wheel/` | 车辆模型 `model.sdf`、模型描述 `model.config` 和驱动插件源码 `FourWheelSystem.cc` |
| `scenes/flat/flat.sdf` | 加载四轮车的平地场景 |
| `src/vehicle_validation/` | 模型生成程序及五项车辆物理验证程序 |
| `src/longitudinal_control/flat/` | 平地开环、PI、PID 实验程序 |
| `src/longitudinal_control/slope/` | 保留原恒定5°开环、PID实验 |
| `src/longitudinal_control/slope5_flat/`、`slope10_flat/` | 进坡6段、直接出坡的5°和10°组合坡道实验 |
| `src/longitudinal_control/slope10/` | 恒定10°开环、PID实验 |
| `src/longitudinal_control/mixed_friction/` | S3固定驱动、固定制动验证，以及分段道路开环和PID |
| `scripts/vehicle_validation/` | `build.sh` 编译插件，`run.sh`、`run_slope.sh` 启动 Gazebo |
| `scripts/longitudinal_control/flat/` | 启动对应平地控制实验的 Shell 脚本 |
| `configs/longitudinal_control/flat/` | 平地控制实验配置 |
| `CMakeLists.txt` | 声明插件目标和 Gazebo 依赖 |
| `build/` | CMake 自动生成的编译产物，含供 VS Code 使用的 `compile_commands.json` |
| `docs/` | 科研指导书、安装记录、硬件报告和截图 |
| `results/vehicle_validation/` | 五项车辆物理验证的历史结果及新输出 |
| `results/longitudinal_control/flat/` | 按 `open_loop/`、`pi_loop/`、`pid_loop/` 分类保存平地实验结果 |

常用运行命令见 [COMMANDS.md](COMMANDS.md)，车辆验证命令说明见 [TEST_COMMANDS.md](docs/vehicle_validation/TEST_COMMANDS.md)。坡面对照报告、图片和候选SDF见 [slope_comparison](docs/slope_report.md)。正式实验继续使用原车和原插件，仍存在短时未报告接触，详见报告。

修改车辆配置后，在项目根目录运行 `python3 src/vehicle_validation/generate.py` 并重新启动 Gazebo。历史静置实验数据和旧测试代码可在 Git 备份分支 `codex/backup-before-minimal-20261118` 的提交 `54cfcaa` 中查看。

S3仅保留 `scenes/mixed_friction/mixed_friction.sdf`：0–50米高摩擦（0.8），50–100米低摩擦（0.2），道路宽20米，显示与实际碰撞一致。原车和插件保持不变。固定驱动、固定制动测试均使用这一份路面，分别从x=2米和x=52米出生，比较期间车辆保持在各自区域。加载副本仅改变初始出生位置，不在行驶中设置速度或位姿。各命令末尾加 `--headless` 可自动无窗口运行。参数在 `configs/longitudinal_control/mixed_friction/`，结果在 `results/longitudinal_control/mixed_friction/`。摩擦参数是仿真设置，未标定为真实轮胎附着。

## 控制接口

车辆验证默认通信分区为 `offroad_stage2_v1`；S3程序为每个工况建立独立通信分区。下表中的轮名可取 `fl`、`fr`、`rl` 或 `rr`。

| 话题 | 消息类型 | 含义 |
| --- | --- | --- |
| `/four_wheel/{轮名}/drive_nm` | `gz.msgs.Double` | 有符号驱动扭矩，范围为 −5 至 5 N·m |
| `/four_wheel/{轮名}/brake_nm` | `gz.msgs.Double` | 制动扭矩幅值，范围为 0 至 5 N·m |
| `/four_wheel/body_twist` | `gz.msgs.Twist` | 从物理状态读取的车身坐标系线速度和角速度 |

指令超过 0.5 仿真秒未刷新会归零。制动扭矩随轮速平滑变化，零轮速时制动扭矩为零。车身质量为 20 kg，每个车轮为 1 kg，采用无悬架结构。接触摩擦参数尚待标定。

S3固定驱动测试：先静置1秒，再于1–3秒每轮驱动3 N·m，最后滑行1秒，制动始终为零。固定制动测试：先静置1秒，1–16秒每轮用0.2 N·m加速，再于16–24秒施加每轮3 N·m制动，驱动归零。程序核对两组指令相同、车辆未跨区，并要求加速准备全程四轮的绝对轮速差 |rω−v| 不超过0.001 m/s、制动初速差不超过0.01 m/s，结果不满足时报告失败。轮速差容差用于允许极小的数值求解差异，不对原始数据滤波或补零。这里固定的是轮端扭矩指令，实际轮地力由物理引擎计算。

两个测试分别输出一个时间戳文件夹，其中 `high/`、`low/` 保存各自CSV、曲线、参数及日志，父目录的 `comparison.png` 和 `summary.json` 保存对比图和检查结果。结果目录不再保存Python或SDF副本，运行场景放在临时目录，结束后自动清理。

分段道路开环和PID均加载同一个50/50路面，从x=2米、零初速出发，经过x=50米的摩擦分界。开环运行10秒：0–1秒静置，1–9秒每轮驱动2 N·m，9–10秒撤去驱动，制动始终为0；3 m/s仅为参考，不参与计算。PID运行30秒，目标保持3 m/s，沿用Kp=1.3、Ki=0.3、Kd=0.1和原车±5 N·m限幅，不重新整定；沿用原有有符号驱动扭矩接口，制动话题保持0。实际速度仍来自插件的 `body_twist.linear.x`，同时保存轮速、姿态、接触和车身位置下的路面参数。

运行后，单组曲线与CSV分别保存到 `results/longitudinal_control/mixed_friction/open_loop/时间戳/mixed/` 和 `pid_loop/时间戳/mixed/`。这些入口各运行一组，不产生高低区域独立试验的 `comparison.png`。图中3 m/s参考线不会限制开环车速。四个子图中的紫色、棕色竖线分别表示前轴、后轴中心越过低摩擦边界的时刻，根据记录的物理位姿和车辆尺寸计算。

S3基础实验已收尾：固定驱动与制动对照验证了高低摩擦区的运动响应差异；补充PID实验观察到低摩擦起步时四轮明显空转、速度超调增大，随后恢复跟踪。已有结果的时间覆盖、数据同步和通信检查通过。匀速过界时驱动力需求很小，没有明显变化，不能据此评价鲁棒性。数据位置、定量对照与限制见 [S3实验小结](docs/mixed_friction_report.md)。

低摩擦到高摩擦PID实验：`bash scripts/longitudinal_control/mixed_friction/pid_step.sh`，配置为 `configs/longitudinal_control/mixed_friction/pid_step.json`。只运行一组，与原PID一样从x=2 m、零初速出发，朝正X方向行驶，目标全程3 m/s，运行30 s，PID参数不变。此工况在临时加载副本中互换两块路面的mu、mu2及显示颜色：0–50 m为低摩擦0.2，50–100 m为高摩擦0.8；源SDF与其他实验保持不变。实际加载参数同时记录在结果配置和日志中。结果位于 `results/longitudinal_control/mixed_friction/pid_step/时间戳/mixed/`，包含CSV、曲线、参数和日志，竖线标出前后轴进入高摩擦区的时刻。已核对 `20261217_221700_188849` 结果：前轮轮速差峰值约15.10 m/s、后轮约8.95 m/s，车速峰值约3.56 m/s，之后恢复跟踪。文件名沿用旧名，当前目标恒定，不含目标阶跃；更早的不同工况结果以各自保存的配置为准。

## 演示视频
[demonstration_github.webm](https://github.com/user-attachments/assets/812b8648-02c4-4433-90a7-bb5e0dc84b52)



