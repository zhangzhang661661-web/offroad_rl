# 越野四轮车辆仿真

本项目使用 Gazebo Harmonic 研究四轮车辆的纵向速度控制。目前可以在平地场景加载车辆，并向四个车轮分别发送驱动和制动扭矩。已使用的环境为 Ubuntu 24.04、Gazebo Sim 8.15.0 和系统 G++ 13.3.0。

当前 Gazebo 测试与绘图统一使用 `/usr/bin/python3`。绘图依赖通过 `sudo apt install python3-matplotlib` 安装，运行测试前可用 `conda deactivate` 退出已激活的 Conda 环境。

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

## 控制接口

通信分区为 `offroad_stage2_v1`。下表中的轮名可取 `fl`、`fr`、`rl` 或 `rr`。

| 话题 | 消息类型 | 含义 |
| --- | --- | --- |
| `/four_wheel/{轮名}/drive_nm` | `gz.msgs.Double` | 有符号驱动扭矩，范围为 −5 至 5 N·m |
| `/four_wheel/{轮名}/brake_nm` | `gz.msgs.Double` | 制动扭矩幅值，范围为 0 至 5 N·m |
| `/four_wheel/body_twist` | `gz.msgs.Twist` | 从物理状态读取的车身坐标系线速度和角速度 |

指令超过 0.5 仿真秒未刷新会归零。制动扭矩随轮速平滑变化，零轮速时制动扭矩为零。车身质量为 20 kg，每个车轮为 1 kg，采用无悬架结构。接触摩擦参数尚待标定。
