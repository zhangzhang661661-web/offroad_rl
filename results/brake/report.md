# brake FAIL

运行命令 `/usr/bin/python3 scripts/test_vehicle.py brake --gui`

0–2 s 静置，2–5 s 每轮驱动 +1 N·m，5–9 s 驱动归零、每轮制动指令恒定 1 N·m。

Gazebo Sim 8.15.0，seed=42，物理步长 0.001 s。
每0.1仿真秒刷新指令并推进，暂停端点采集同时间戳的姿态、真实速度和稳定执行器反馈。

- PASS 24 kg 数据完整且有限
- PASS 24 kg 服务端正常退出
- FAIL 24 kg GUI 正常退出
- PASS 24 kg 姿态偏差≤5°、采样穿透≤2 mm、法向高度极差≤2 mm
- PASS 24 kg 驱动前速度≤0.01 m/s
- PASS 制动前速度>0.5 m/s
- PASS 制动后速度降低≥80%，末速绝对值≤0.15 m/s
- PASS 制动阶段速度无明显反向或增长（容差0.02 m/s）
- PASS 制动幅值在0–1 N·m内，扭矩反向耗散
- PASS 驱动阶段反馈等于指令

## 关键结果

- 24 kg，最大采样穿透 0.0268998 mm，2 s 后法向高度极差 0.000111294 mm，最大横滚/相对坡面俯仰偏差 7.96915e-08°。
- 制动起点速度 3.07692 m/s，末速 2.36574e-06 m/s。
- 制动期间位移 4.61831 m，平均加速度 -0.76923 m/s²。
- 最大估计 τ·ω -0 W，最小值 -20.1675 W。

## 分析与限制

插件制动规律为 −b·tanh(ω/0.5)。固定的是制动幅值指令，实际扭矩在低轮速时自然减小。轮速由相邻车轮 Link 相对模型的旋转四元数差、绕关节模型 Y 轴的有符号角增量除以 0.1 s 估算。τ·ω 结合端点扭矩与区间平均轮速检查耗散方向，不能视为精确瞬时功率。当前工况区间轮转角低于 π，首个无前样本的轮速记为 NaN。

加速度采用纵向真实速度的中心差分，首尾单边差分，约0.2 s时间窗，控制切换附近会平滑阶跃。
CSV phase为0静置、1驱动、2制动、3坡道自由运动；total_mass_kg区分质量工况。
applied_nm来自插件最后一次Joint::SetForce值，是实际施加的执行器扭矩；轮地牵引力和接触力未测量。
扭矩反馈无仿真时间戳，保持暂停后读取三个新到达的相同值，与端点状态配对。
0.1 s采样可能遗漏短暂峰值，所有结论限定于本次基础筛查。
姿态和几何穿透阈值用于识别明显异常，不等同于真实轮胎标定。
存在FAIL项，停止后续测试，保留数据并分析对应异常。

## 复现信息

参数 `{"chassis_mass": 20.0, "chassis_size": [1.0, 0.5, 0.2], "chassis_z": 0.3, "wheel_mass": 1.0, "wheel_radius": 0.15, "wheel_width": 0.08, "wheelbase": 0.7, "track": 0.62, "spawn_clearance": 0.002, "ground_mu": 0.8, "ground_mu2": 0.8, "wheel_mu": 0.8, "wheel_mu2": 0.8, "slip1": 0.0, "slip2": 0.0, "restitution": 0.0, "max_drive_nm": 5.0, "max_brake_nm": 5.0, "brake_regularization_rad_s": 0.5, "command_timeout_sim_s": 0.5, "step_size_s": 0.001, "seed": 42}`

- configs/vehicle.json SHA256 1eaf554e84a364679e6f8d2a890d9ee48099169efd7248cb330b4209e78fee27
- models/four_wheel/model.sdf SHA256 4826f6756ff7e592dcda839591774ee3d17bb58f4b404c026b51fe1a5e7c865f
- models/four_wheel/FourWheelSystem.cc SHA256 c32e3fb1fd7375f51aa5d202694e4a0bac94248e6eddc5625d2a991ef1d9dd57
- build/libFourWheelSystem.so SHA256 43d0af248ff1f545b00e9ca82929bbd2be921912d7a9048b48acc61e5d3708ef
- scenes/flat/flat.sdf SHA256 bcb1d0430b8a48c985b0005ed49731d84d95511aa30a0dd30b831667de784808

服务端输出

```text
[1;33m[Wrn] [Component.hh:144] [0m[1;33mTrying to serialize component with data type [[0m[1;33mSt6vectorIdSaIdEE[0m[1;33m], which doesn't have [0m[1;33m`operator<<`. Component will not be serialized.[0m[1;33m[0m
```
