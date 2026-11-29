# 越野四轮车辆仿真

本项目使用 Gazebo Harmonic 研究四轮车辆的纵向速度控制。目前可以在平地场景加载车辆，并向四个车轮分别发送驱动和制动扭矩。已使用的环境为 Ubuntu 24.04、Gazebo Sim 8.15.0 和系统 G++ 13.3.0。

当前 Gazebo 测试与绘图统一使用 `/usr/bin/python3`。绘图依赖通过 `sudo apt install python3-matplotlib` 安装，运行测试前可用 `conda deactivate` 退出已激活的 Conda 环境。

## 启动

```bash
cd ~/Projects/offroad_rl
bash scripts/stage2/build.sh
bash scripts/stage2/run.sh
```

首次使用或修改 C++ 插件后运行构建脚本，日常启动只需运行 `bash scripts/stage2/run.sh`。Gazebo 默认暂停，点击左下角 ▶ 开始仿真。

## 目录

| 路径 | 用途 |
| --- | --- |
| `configs/vehicle.json` | 车辆尺寸、质量、扭矩限幅和接触参数 |
| `models/four_wheel/` | 车辆模型 `model.sdf`、模型描述 `model.config` 和驱动插件源码 `FourWheelSystem.cc` |
| `scenes/flat/flat.sdf` | 加载四轮车的平地场景 |
| `scripts/stage2/` | `generate.py` 生成模型和场景，`build.sh` 编译插件，`run.sh` 启动 Gazebo |
| `CMakeLists.txt` | 声明插件目标和 Gazebo 依赖 |
| `build/` | CMake 自动生成的编译产物，含供 VS Code 使用的 `compile_commands.json` |
| `docs/` | 科研指导书、安装记录、硬件报告和截图 |
| `results/` | 实验输出的存放位置 |

修改车辆配置后，在项目根目录运行 `python3 scripts/stage2/generate.py` 并重新启动 Gazebo。历史静置实验数据和旧测试代码可在 Git 备份分支 `codex/backup-before-minimal-20261118` 的提交 `54cfcaa` 中查看。

## 控制接口

通信分区为 `offroad_stage2_v1`。下表中的轮名可取 `fl`、`fr`、`rl` 或 `rr`。

| 话题 | 消息类型 | 含义 |
| --- | --- | --- |
| `/four_wheel/{轮名}/drive_nm` | `gz.msgs.Double` | 有符号驱动扭矩，范围为 −5 至 5 N·m |
| `/four_wheel/{轮名}/brake_nm` | `gz.msgs.Double` | 制动扭矩幅值，范围为 0 至 5 N·m |
| `/four_wheel/body_twist` | `gz.msgs.Twist` | 从物理状态读取的车身坐标系线速度和角速度 |

指令超过 0.5 仿真秒未刷新会归零。制动扭矩随轮速平滑变化，零轮速时制动扭矩为零。车身质量为 20 kg，每个车轮为 1 kg，采用无悬架结构。接触摩擦参数尚待标定。
