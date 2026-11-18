# 越野车辆纵向控制与动力学失配研究

项目根目录：`~/Projects/offroad_rl`。目标是建立可复现的车辆纵向控制基准，按“仿真器 → 车辆及基础物理测试 → 场景 → PI/PID → Gym → SAC → 失配与泛化”的顺序开展科研训练。指导书见 `docs/Offroad_RL_Student_Guide.md`。

## 当前结构和进度

- `experiments/stage2_vehicle_v1/`：已验证可编译、加载的基准四轮车辆，原SDF、参数、生成器和扭矩/制动插件继续保留。暂不迁移，因为GUI、CMake、资源搜索和既有运行命令都引用该目录。
- `configs/vehicle_tests.json`：五项测试的工况、种子和工程阈值。
- `scripts/test_vehicle.py`：唯一测试入口，每次只运行一项，要求上一项PASS，不自动连续运行。
- `scripts/analyze_vehicle.py`：CSV诊断与绘图辅助函数。
- `scripts/physics_recorder/`：必要的只读Gazebo记录插件及CMake文件，不包含车辆动力学或驱动逻辑。
- `results/`：新实验的独立场景、参数快照、CSV、PNG/PDF、日志和判据结果。
- `reports/`：整理记录和阶段总结。
- `models/tutorial_robot/`：已有官方教程学习模型，保留作为参考；尚无内容的场景、控制器和环境目录已删除，后续需要时再创建。

已删除旧测试工程、重复归档、`results/my_checks` 及旧静置脚本。正式结果仅保留 `results/vehicle_checks_20261118/`，其中参数和基准快照用于追溯，不属于废弃模型。手动静置原始数据仍保留于 `experiments/stage2_vehicle_v1/results/static/`。

## 构建与运行

环境：Ubuntu 24.04、Gazebo Harmonic Sim 8.15.0、系统G++ 13.3.0。仿真控制使用系统Python的 `gz.transport13` 和 `gz.msgs10`；绘图需要NumPy、Matplotlib。本机已有 `/home/allin/anaconda3/bin/python` 可绘图，作为单独分析进程使用，不向C++构建注入Conda依赖。

从项目根目录执行：

```bash
cd ~/Projects/offroad_rl
bash experiments/stage2_vehicle_v1/scripts/build.sh
PATH=/usr/bin:/bin /usr/bin/cmake -S scripts/physics_recorder -B scripts/physics_recorder/build -DCMAKE_CXX_COMPILER=/usr/bin/g++
PATH=/usr/bin:/bin /usr/bin/cmake --build scripts/physics_recorder/build -j2
/usr/bin/python3 scripts/test_vehicle.py rest --output results/new_checks --plot-python /home/allin/anaconda3/bin/python
```

输出目录已有同名测试时会拒绝覆盖。2026-11-18的实际静置结果在 `results/vehicle_checks_20261118/rest/`；本轮其余四项仅完成代码，尚未实测。静置结果经用户确认后，才逐项执行以下命令，每项检查报告后再继续：

```bash
/usr/bin/python3 scripts/test_vehicle.py acceleration --output results/vehicle_checks_20261118 --plot-python /home/allin/anaconda3/bin/python
/usr/bin/python3 scripts/test_vehicle.py braking --output results/vehicle_checks_20261118 --plot-python /home/allin/anaconda3/bin/python
/usr/bin/python3 scripts/test_vehicle.py mass --output results/vehicle_checks_20261118 --plot-python /home/allin/anaconda3/bin/python
/usr/bin/python3 scripts/test_vehicle.py slope --output results/vehicle_checks_20261118 --plot-python /home/allin/anaconda3/bin/python
```

每次启动独立无GUI服务端与唯一通信分区，不向交互GUI场景发送控制。每0.1仿真秒通过原有八个Double话题刷新指令，确认接收后请求100个1ms物理步，小于0.5秒超时。暂停期间仿真时间不推进；墙钟等待不参与加速度计算。终止使用 `/server_control`，不操作原GUI进程。

## 五项工况与判据

| 测试 | 独立工况 | 主要检查 |
|---|---|---|
| rest | 零驱动、零制动5秒，前2秒为接触收敛 | 全程穿透/姿态，收敛后速度、角速度、持续跳动和四轮接触 |
| acceleration | 静置2秒，每轮+1Nm至6秒，再滑行1秒 | 扭矩一致、正加速度、低滑移、接触力与整车质心动量一致 |
| braking | 静置2秒，驱动3秒，再每轮制动幅值1Nm持续5秒 | 耗散功率非正、速度下降、无明显反向驱动、最终低速 |
| mass | 同样指令分别用于车身20kg与40kg | 车轮各1kg不变，整车24→44kg；惯量同比缩放，整车质心及平行轴惯量重算；实际净力分别核对 |
| slope | 5°恒坡，车头朝上坡，零驱动/制动6秒 | 重力导致后退、沿坡加速度量级合理，接触及姿态正常 |

质量和坡道只改输出目录的实验SDF，不覆盖基准。车身均匀增重假设下车身局部质心不变；整车质心高度从0.275变为约0.28636m。质量测试不声称相同扭矩等于相同净力；参照加速度包含车轮转动惯量，实测净力取接触合力与重力。

`raw.csv`逐物理步保存姿态、速度、差分加速度、关节扭矩和接触数据；`commands.csv`保存发送并确认的指令区间；`timeseries.csv`合并两者。`curves.png/pdf`为曲线，`result.json`和`REPORT.md`给出PASS/FAIL与指标；`server_stats.csv`记录真实服务端暂停状态，`shutdown.json`记录退出码。第一条加速度无前一帧，保留NaN，不补造零值。

扭矩 `*_tau` 是驱动插件写入并送入物理引擎的JointForceCmd，非力传感器读数；轮地牵引力来自DART接触数据，非简单tau/r。记录器为单平面接触选择朝外的压缩力方向，保留原始力分量；动态使用前须通过接触力与整车COM动量一致性判据。当前不将摩擦参数解释成真实轮胎—土壤标定值。

## GUI和实验边界

分段物理步测试会真实地从暂停进入有限步推进并回到暂停；若把GUI连到测试分区，按钮可能随之变化，这是预期控制。自动测试使用独立分区，不影响默认 `offroad_stage2_v1`。必须看stats中的paused、iterations和sim_time判断是否真正暂停，不能仅凭按钮外观。

此前Qt文件对话框警告已在独立Qt程序复现，临时GUI信号退出曾段错误；详见车辆工程CHECKS。测试使用无GUI服务端，检查退出码与连续1ms时间戳。本轮不重装Gazebo、不改Qt或显卡驱动；不将GUI退出异常宣称为已修复。
