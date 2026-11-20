# mass FAIL

运行命令 `/usr/bin/python3 scripts/test_vehicle.py mass --gui`

两工况各静置 2 s，然后每轮 +1 N·m 驱动 3 s。仅车身质量由20增至40 kg，车轮各1 kg。

Gazebo Sim 8.15.0，seed=42，物理步长 0.001 s。
每0.1仿真秒刷新指令并推进，暂停端点采集同时间戳的姿态、真实速度和稳定执行器反馈。

- PASS 24 kg 数据完整且有限
- PASS 24 kg 服务端正常退出
- FAIL 24 kg GUI 正常退出
- PASS 24 kg 姿态偏差≤5°、采样穿透≤2 mm、法向高度极差≤2 mm
- PASS 24 kg 驱动前速度≤0.01 m/s
- PASS 44 kg 数据完整且有限
- PASS 44 kg 服务端正常退出
- FAIL 44 kg GUI 正常退出
- PASS 44 kg 姿态偏差≤5°、采样穿透≤2 mm、法向高度极差≤2 mm
- PASS 44 kg 驱动前速度≤0.01 m/s
- PASS 两工况均向前加速，重车加速度降低至少15%
- PASS 两工况四轮实际执行器扭矩均等于相同指令

## 关键结果

- 24 kg，最大采样穿透 0.0268998 mm，2 s 后法向高度极差 0.000111294 mm，最大横滚/相对坡面俯仰偏差 7.96915e-08°。
- 44 kg，最大采样穿透 0.0269002 mm，2 s 后法向高度极差 0.000111293 mm，最大横滚/相对坡面俯仰偏差 5.14404e-08°。
- 整车 24 kg，末速 3.07692 m/s，平均加速度 1.02564 m/s²。
- 整车 44 kg，末速 1.73913 m/s，平均加速度 0.57971 m/s²。
- 车身质量 20 kg，整车质量 24 kg，模型坐标系整车质心 (0,0,0.275) m，车身局部惯量对角项 [0.4833333333333334, 1.7333333333333334, 2.0833333333333335] kg·m²。
- 车身质量 40 kg，整车质量 44 kg，模型坐标系整车质心 (0,0,0.28636364) m，车身局部惯量对角项 [0.9666666666666668, 3.466666666666667, 4.166666666666667] kg·m²。
- 实测加速度比（重/基准）0.565217。

## 分析与限制

将增加质量视为相同长方体内均匀增加密度，车身局部质心保持原点，完整惯量张量同比乘2。整车质心由各 Link 质量加权计算，随车身质量增加略向上移动。工况世界仅在临时目录内生成，运行结束删除，基准模型保持可追溯。相同执行器扭矩下观察到的加速度差只用于比较响应。法向载荷、接触状态和实际净牵引力可能变化，牵引力未测量，不能据此验证严格质量反比关系。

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

[1;33m[Wrn] [Component.hh:144] [0m[1;33mTrying to serialize component with data type [[0m[1;33mSt6vectorIdSaIdEE[0m[1;33m], which doesn't have [0m[1;33m`operator<<`. Component will not be serialized.[0m[1;33m[0m
```
