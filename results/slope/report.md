# slope FAIL

运行命令 `/usr/bin/python3 scripts/test_vehicle.py slope --gui`

5° 恒定平面，世界+X为上坡方向。车辆初始姿态与坡面对齐，驱动和制动均为零，运行5 s。

Gazebo Sim 8.15.0，seed=42，物理步长 0.001 s。
每0.1仿真秒刷新指令并推进，暂停端点采集同时间戳的姿态、真实速度和稳定执行器反馈。

- PASS 24 kg 数据完整且有限
- PASS 24 kg 服务端正常退出
- FAIL 24 kg GUI 正常退出
- PASS 24 kg 姿态偏差≤5°、采样穿透≤2 mm、法向高度极差≤2 mm
- PASS 坡角5°，所有驱动、制动、执行器扭矩为零
- PASS 后退下滑（末速<−0.2 m/s，沿世界X位移<−0.2 m）
- PASS 下滑平均加速度为负且量级合理

## 关键结果

- 24 kg，最大采样穿透 0.0233915 mm，2 s 后法向高度极差 1.31728e-10 mm，最大横滚/相对坡面俯仰偏差 2.22358e-09°。
- 末速 -3.94614 m/s，1–5 s 世界X位移 -9.43628 m。
- 1–5 s 平均加速度 -0.789229 m/s²，坡向重力分量除以质量 -0.854998 m/s²。
- 最终俯仰角 -5°。

## 分析与限制

Gazebo俯仰−5°对应车头向+X上仰。车辆自由落地后自然向−X运动。法向高度与穿透依据坡面单位法向量计算。−g·sin(5°)给出重力的坡向作用量级，车轮转动惯量、接触和滑移会影响实际加速度。本工况观察无驱动下的自然后退，不含上坡驱动或驻车制动验证。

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
- scenes/slope/slope.sdf SHA256 ca7e771c210ac90b7880bb3bd26ba3dcb9db9864e894259bb83a1c0f8a754270

服务端输出

```text
[1;33m[Wrn] [Component.hh:144] [0m[1;33mTrying to serialize component with data type [[0m[1;33mSt6vectorIdSaIdEE[0m[1;33m], which doesn't have [0m[1;33m`operator<<`. Component will not be serialized.[0m[1;33m[0m
```
