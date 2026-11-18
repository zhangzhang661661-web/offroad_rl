# 第二阶段：最小四轮独立扭矩车辆

本目录独立于已有成果。选择记录见 SELECTION.md。完整模型：models/four_wheel/model.sdf；平地加载场景：worlds/flat.sdf；C++ 插件：src/FourWheelSystem.cc；唯一参数来源：config/vehicle.json；生成器：scripts/generate.py。

## 结构和参数（SI）
坐标：x 前、y 左、z 上。四轮轴均沿车体 +y，无转向关节，无悬架。车轮几何局部 z 轴旋转 -π/2 对准车体 y；关节正扭矩对应向前滚动方向（待动态验证）。

| 参数 | 值 |
|---|---|
| 车身尺寸、质量 | 1 × 0.5 × 0.2 m；20 kg |
| 车身质心 | link原点；模型坐标 (0,0,0.30) m |
| 车身主惯量 Ixx,Iyy,Izz | 0.4833333333,1.7333333333,2.0833333333 kg·m² |
| 单轮半径、宽度、质量 | 0.15 m；0.08 m；1 kg |
| 单轮局部主惯量 Ixx,Iyy,Izz | 0.0061583333,0.0061583333,0.01125 kg·m² |
| 轮心（模型坐标） | (±0.35, ±0.31, 0.15) m |
| 轴距、轮距 | 0.70 m；0.62 m |
| 总质量、总质心 | 24 kg；(0,0,0.275) m（未加生成高度） |
| 初始离地间隙 | 轮底 0.002 m |
| 轮和地面 mu/mu2 | 均 0.8/0.8 |
| slip1/slip2；恢复系数 | 0/0；0 |
| 单轮最大驱动/制动幅值 | 5/5 N·m；关节 effort 上限10 N·m |
| 制动平滑参数 | 0.5 rad/s |
| 指令超时 | 0.5 仿真秒，驱动和制动分别超时归零 |
| 步长、种子 | 0.001 s；42 |

惯量假设为均质长方体和实心圆柱，交叉项为0；公式为 Ixx=m(y²+z²)/12 等，以及圆柱 Izz=mr²/2、Ixx=Iyy=m(3r²+w²)/12。无轮胎弹性、土壤沉陷或真实轮胎标定。DART接触求解使用默认求解器；只明确配置摩擦、滑移柔度和恢复系数，不假装支持任意 ODE kp/kd。

## 编译、生成、运行
使用系统 `/usr/bin/g++` 和 `/usr/bin/cmake`：
```bash
cd ~/Projects/offroad_rl/experiments/stage2_vehicle_v1
python3 scripts/generate.py
SDF_PATH="$PWD/models" gz sdf -k worlds/flat.sdf
bash scripts/build.sh
bash scripts/run.sh
```
run.sh 默认暂停加载；不要在本阶段点击播放。命令使用独立 GZ_PARTITION=offroad_stage2_v1，资源和插件路径只作用于该进程。所有新文件都在本目录。参数修改后需重新生成 SDF 并重新启动。

## 接口
以下均为 Gazebo Transport，无 ROS 依赖；其他终端先 `export GZ_PARTITION=offroad_stage2_v1`。

| 话题 | 类型 | 语义 |
|---|---|---|
| /four_wheel/{fl,fr,rl,rr}/drive_nm | gz.msgs.Double | 有符号驱动扭矩 N·m，限幅 ±5 |
| /four_wheel/{fl,fr,rl,rr}/brake_nm | gz.msgs.Double | 非负制动幅值 N·m，限幅 0…5 |
| /four_wheel/body_twist | gz.msgs.Twist | chassis原点实际线速度 m/s、角速度 rad/s，均转至车体坐标；header仿真时间 |
| /four_wheel/applied_nm | gz.msgs.Double_V | fl,fr,rl,rr 最后写入关节的总扭矩命令；不是接触力/传感器测量 |
| /four_wheel/accepted_commands | gz.msgs.Double_V | 四驱动+四制动最后接收限幅值；可能已经超时，不代表当前施加量 |

正/负驱动使用 Joint::SetForce，绝不写位姿、车身速度或轮速。每个仿真步：
`tau_i = drive_i - brake_i*tanh(omega_i/0.5)`。
制动项满足 tau_brake*omega ≤ 0，是有限的平滑耗散扭矩；零轮速时为0，**不是静摩擦停车制动，坡道可缓慢滑动**。驱动和制动可同时输入并相加。停止转动后不会继续施加固定反向扭矩把车辆倒着驱动。所有输入拒绝 NaN/Inf；reset清零；暂停时不施加新力。超时按仿真时间计，暂停不消耗超时，暂停中收到的非零命令可能在恢复时生效。

实际速度来自开启 EnableVelocityChecks 后的 chassis.WorldLinearVelocity/WorldAngularVelocity，而非命令或轮速积分。未得到物理组件时不发布伪造的零速度。暂停加载时话题可建立，但首次物理状态填充可能仍需要后续阶段的仿真步。

本阶段仅用零值检查接口。例如：
```bash
export GZ_PARTITION=offroad_stage2_v1
gz topic -l
gz topic -t /four_wheel/fl/drive_nm -m gz.msgs.Double -p 'data: 0'
gz topic -t /four_wheel/fl/brake_nm -m gz.msgs.Double -p 'data: 0'
gz topic -e -t /four_wheel/body_twist
```
后续阶段才发送非零驱动/制动并运行物理测试。没有加入 PID、Gym、SAC 或正式测试。

## 只读服务查询

先运行现有场景，再在另一终端执行以下命令。通信分区与 `run.sh` 一致，不启动第二个服务端。

```bash
export GZ_PARTITION=offroad_stage2_v1

# 先核对当前服务公布的请求、响应类型。
gz service --info --service /world/stage2/scene/info
gz service --info --service /world/stage2/state

# 场景：gz.msgs.Empty -> gz.msgs.Scene
gz service --service /world/stage2/scene/info \
  --reqtype gz.msgs.Empty --reptype gz.msgs.Scene \
  --timeout 5000 --req ''

# 仿真状态：gz.msgs.Empty -> gz.msgs.SerializedStepMap
gz service --service /world/stage2/state \
  --reqtype gz.msgs.Empty --reptype gz.msgs.SerializedStepMap \
  --timeout 5000 --req ''
```

`--reqtype` / `--reptype` 指定消息类型，`--req` 指定请求内容；Empty 使用空字符串。这两项查询不改变暂停状态、位姿或控制指令。返回状态中的 `stats` 给出仿真时间、迭代数和暂停状态；protobuf 文本可能省略默认值，例如 `paused: false`。

## Qt 文件对话框警告

2026-11-17 已在系统 Qt 5.15.13 的独立最小程序中复现 `DefaultFileDialog.qml` 的 `implicitHeight binding loop`，无需加载 Gazebo 或车辆。当前 Sim 8.15.0 / gz-gui 8.4.0 的新 GUI 客户端同样复现。基础样式测试无效，未找到可靠的项目级修复，**警告仍存在**。

保持原启动脚本及系统 Qt 不变，不屏蔽日志、不添加样式环境变量。具体版本、来源、只读查询结果，以及临时 GUI 退出时发生的独立异常，见 CHECKS.md 的“GUI 与服务复核”记录。

## 本机实际编译方式
系统编译器为 `/usr/bin/g++` 13.3.0。执行 `bash scripts/build.sh` 即可重新配置和编译；脚本固定使用系统编译器和 CMake，不含编译器回退逻辑。

脚本保留 `PATH=/usr/bin:/bin`，使 CMake 查找系统构建工具与依赖。2026-11-17 在独立目录验证：不设置 `CMAKE_IGNORE_PREFIX_PATH` 仍可配置、编译成功，因此已删除对 Anaconda 路径的排除配置。Python 的 Conda 配置不受影响。`build/` 是本机生成产物，不必提交；迁移机器需安装系统 C++ 编译器和 Gazebo 开发依赖。

检查结果见 CHECKS.md；原始日志在 logs/。GUI 已加载并聚焦车辆，保持暂停。

## VS Code 头文件提示修复（2026-11-17）

构建与编辑器均使用系统 `/usr/bin/g++`。

CMake 现在生成 `build/compile_commands.json`，项目根目录的 `.vscode/settings.json` 已让 C/C++ 扩展读取它。Gazebo 的版本化头文件路径和宏定义由真实编译命令提供，无需手工逐项添加 includePath，也没有关闭错误检查。

用 VS Code 打开整个 `offroad_rl` 文件夹，运行 `bash experiments/stage2_vehicle_v1/scripts/build.sh`。若编辑器仍显示旧的 C/C++(1696) 红线，按 `Ctrl+Shift+P`，执行 `Developer: Reload Window`（开发人员：重新加载窗口）；仍有缓存时执行 `C/C++: Reset IntelliSense Database`。

配置方式依据 [VS Code 官方 IntelliSense 文档](https://code.visualstudio.com/docs/cpp/configure-intellisense)。编译成功不等同于车辆动力学验证。

## 2026-11-18：基础物理测试入口

本目录继续保存基准车辆，原先“仅加载、不运行物理测试”的说明是建模阶段历史边界。现在的测试入口是项目根目录 `scripts/test_vehicle.py`，使用独立分区和实验SDF，不覆盖本目录模型。完整构建及逐项运行命令见项目根目录 README。

本轮只运行静置测试，结果位于根目录 `results/vehicle_checks_20261118/rest/`。旧手动数据仍保存在本目录 `results/static/`；旧静置入口已删除，统一使用根目录 `scripts/test_vehicle.py`。其余四项待用户确认后逐项实测。
