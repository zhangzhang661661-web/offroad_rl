# 静置测试 FAIL

运行命令 `/usr/bin/python3 scripts/test_vehicle.py rest --gui`

Gazebo Sim 8.15.0，随机种子 42，步长 0.001 s，运行 5000 步。
使用独立通信分区 offroad_rest_17349。只运行已有平地场景，驱动与制动指令均为零。
CSV 的指令列为本次工况值，接收的 accepted_commands 和 applied_nm 全部为零检查结果为 True。
applied_nm 是插件送入关节的执行器合扭矩，轮地牵引力未测量。

- PASS 数据覆盖（首样本≤0.05 s，末样本≥4.95 s，最大间隔≤0.05 s）
- PASS 全部接收的指令和执行器合扭矩为零
- PASS 明显穿地（全程几何穿透≤2 mm）
- PASS 持续跳动（2–5 s 高度极差≤2 mm，竖直速度≤0.01 m/s）
- PASS 异常翻转（全程横滚、俯仰绝对值≤5°）
- PASS 静置速度（2–5 s 三维速度≤0.01 m/s）
- PASS 仿真服务端正常退出
- FAIL GUI 正常退出（退出码 -11）

## 关键指标

- 同时间戳配对样本 300，范围 0.001000–5.000000 s，最大间隔 0.019000 s。
- 最大车轮几何穿透 0.0601 mm。
- 2–5 s 车身高度极差 0.000111294 mm。
- 2–5 s 最大竖直速度 1.12419e-06 m/s，最大三维速度 1.12419e-06 m/s。
- 全程最大横滚或俯仰绝对值 3.08849e-15°。
- 初始车轮离地间隙配置 2 mm，前 2 s 包含落地过程。
- 接收指令消息 43696 条，执行器合扭矩消息 43696 条。
- 服务端退出码 0。

## 数据来源与判断限制

位置和姿态来自 /world/stage2/pose/info 的真实模型与 Link 相对姿态，组合得到世界姿态。
速度来自 /four_wheel/body_twist，分量在车身坐标系，姿态角以弧度存入 CSV。
只使用仿真时间戳完全相同的姿态和速度，采样间隙内的短暂现象可能遗漏。
圆柱轴为车轮局部 Z 轴，最低点为中心高度减去
r·sqrt(1−axis_z²)+length/2·|axis_z|，地面为 z=0。
这是碰撞几何的穿透估计，接触力、求解器接触点深度和轮胎变形未通过现有接口测量。
2 mm 穿透阈值约为轮半径的 1.3%，允许数值接触误差，5°用于筛查异常倾斜。
2–5 s 的速度与高度阈值用于识别持续运动，均为本次基础筛查标准。
异常项见上方 FAIL 条目，应先排查对应数据或物理行为。

## 复现信息

配置内容 `{"chassis_mass": 20.0, "chassis_size": [1.0, 0.5, 0.2], "chassis_z": 0.3, "wheel_mass": 1.0, "wheel_radius": 0.15, "wheel_width": 0.08, "wheelbase": 0.7, "track": 0.62, "spawn_clearance": 0.002, "ground_mu": 0.8, "ground_mu2": 0.8, "wheel_mu": 0.8, "wheel_mu2": 0.8, "slip1": 0.0, "slip2": 0.0, "restitution": 0.0, "max_drive_nm": 5.0, "max_brake_nm": 5.0, "brake_regularization_rad_s": 0.5, "command_timeout_sim_s": 0.5, "step_size_s": 0.001, "seed": 42}`

- models/four_wheel/model.sdf SHA256 4826f6756ff7e592dcda839591774ee3d17bb58f4b404c026b51fe1a5e7c865f
- scenes/flat/flat.sdf SHA256 bcb1d0430b8a48c985b0005ed49731d84d95511aa30a0dd30b831667de784808
- configs/vehicle.json SHA256 1eaf554e84a364679e6f8d2a890d9ee48099169efd7248cb330b4209e78fee27
- models/four_wheel/FourWheelSystem.cc SHA256 c32e3fb1fd7375f51aa5d202694e4a0bac94248e6eddc5625d2a991ef1d9dd57
- build/libFourWheelSystem.so SHA256 43d0af248ff1f545b00e9ca82929bbd2be921912d7a9048b48acc61e5d3708ef

服务端输出（内存捕获，仅在报告内保留）

```text
[1;33m[Wrn] [Component.hh:144] [0m[1;33mTrying to serialize component with data type [[0m[1;33mSt6vectorIdSaIdEE[0m[1;33m], which doesn't have [0m[1;33m`operator<<`. Component will not be serialized.[0m[1;33m[0m
```
