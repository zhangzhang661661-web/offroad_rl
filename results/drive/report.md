# 固定驱动测试 FAIL

运行命令 `/usr/bin/python3 scripts/test_vehicle.py drive --gui`

Gazebo Sim 8.15.0，seed=42，物理步长 0.001 s。
0–2 s 自然落地，2–5 s 每轮驱动 +1.0 N·m（限幅 5.0 N·m），四轮制动为零。
每推进 0.1 仿真秒前刷新指令，低于 0.5 s 超时。
独立通信分区 offroad_drive_18239，运行原有平地场景。
每段结束保持物理状态暂停，收取三个新到达且相同的 applied_nm 消息，
与该端点同时间戳的姿态和速度配对。暂停期间物理时间不推进。

- PASS 完整端点数据（50 组，0.1–5.0 s）
- PASS 驱动前稳定（1.5–2 s 速度≤0.01 m/s）
- PASS 各轮端点扭矩等于指令（误差≤1e-6 N·m）
- PASS 向前运动（驱动阶段位移>0.1 m，速度增量>0.1 m/s）
- PASS 速度增长（相邻速度下降≤0.02 m/s）
- PASS 平均加速度合理（理想参考值的0.5–1.5倍）
- PASS 明显穿地（采样几何穿透≤2 mm）
- PASS 跳动（驱动阶段高度极差≤2 mm，竖直速度≤0.01 m/s）
- PASS 异常翻转（横滚、俯仰绝对值≤5°）
- PASS 服务端正常退出
- FAIL GUI 正常退出（退出码 -11）

## 关键结果

- 样本 50，最大间隔 0.1 s。
- 驱动起点纵向速度 4.24304e-17 m/s，终点 3.07692 m/s。
- 驱动阶段向前位移 4.61692 m，速度增量 3.07692 m/s。
- 平均加速度 1.02564 m/s²，理想参考 1.11111 m/s²。
- 相邻驱动样本最小速度增量 0.102564 m/s。
- 四轮端点实际执行器扭矩与指令最大误差 0 N·m。
- 最大采样几何穿透 0.0268998 mm。
- 2–5 s 高度极差 0.000111294 mm，最大竖直速度 1.12419e-06 m/s。
- 最大横滚、俯仰绝对值 7.96915e-08°，退出码 0。

## 合理性分析及限制

速度来自现有 body_twist 物理状态接口，位置和姿态来自 pose/info，
按模型与 Link 的相对位姿组合。CSV 速度分量位于车身坐标系。
加速度为采样纵向速度的中心差分，首尾使用单边差分，时间窗约 0.2 s。
该值描述车身纵向速度分量变化率。扭矩切换附近差分跨越切换时刻，
应结合平均加速度理解，不能把单点微分波动直接视作异常。

applied_nm 是插件实际传给 Joint::SetForce 的执行器合扭矩反馈，
没有仿真时间戳。此处在暂停端点读取最后一物理步的稳定反馈，CSV 不填造运行中扭矩时间戳。
每个端点均验证四轮反馈，端点间短暂通信或执行异常无法由端点采样完全排除。
制动指令为插件初始零值，驱动指令列是本次发出的工况值。
轮地实际牵引力与接触力未测量，执行器扭矩不代表实测牵引力。

总质量 24 kg、轮半径 0.15 m。
4τ/(r·m)=1.11111 m/s² 仅作忽略车轮转动惯量、滑移及损耗的理想参考。
车轮转动惯量会降低加速度。0.5–1.5 倍参考范围为宽松基础筛查阈值。
姿态≤5°、高度极差≤2 mm、竖直速度≤0.01 m/s 用于筛查异常运动。
穿透由车轮真实姿态和圆柱几何相对 z=0 地面计算，非求解器接触深度。
采样间隔 0.1 s，可能遗漏更短暂的峰值。
存在异常，请依据上方 FAIL 项检查执行器反馈、接触或运动方向。

## 复现信息

配置 `{"chassis_mass": 20.0, "chassis_size": [1.0, 0.5, 0.2], "chassis_z": 0.3, "wheel_mass": 1.0, "wheel_radius": 0.15, "wheel_width": 0.08, "wheelbase": 0.7, "track": 0.62, "spawn_clearance": 0.002, "ground_mu": 0.8, "ground_mu2": 0.8, "wheel_mu": 0.8, "wheel_mu2": 0.8, "slip1": 0.0, "slip2": 0.0, "restitution": 0.0, "max_drive_nm": 5.0, "max_brake_nm": 5.0, "brake_regularization_rad_s": 0.5, "command_timeout_sim_s": 0.5, "step_size_s": 0.001, "seed": 42}`

- models/four_wheel/model.sdf SHA256 4826f6756ff7e592dcda839591774ee3d17bb58f4b404c026b51fe1a5e7c865f
- scenes/flat/flat.sdf SHA256 bcb1d0430b8a48c985b0005ed49731d84d95511aa30a0dd30b831667de784808
- configs/vehicle.json SHA256 1eaf554e84a364679e6f8d2a890d9ee48099169efd7248cb330b4209e78fee27
- models/four_wheel/FourWheelSystem.cc SHA256 c32e3fb1fd7375f51aa5d202694e4a0bac94248e6eddc5625d2a991ef1d9dd57
- build/libFourWheelSystem.so SHA256 43d0af248ff1f545b00e9ca82929bbd2be921912d7a9048b48acc61e5d3708ef

服务端输出

```text
[1;33m[Wrn] [Component.hh:144] [0m[1;33mTrying to serialize component with data type [[0m[1;33mSt6vectorIdSaIdEE[0m[1;33m], which doesn't have [0m[1;33m`operator<<`. Component will not be serialized.[0m[1;33m[0m
```
