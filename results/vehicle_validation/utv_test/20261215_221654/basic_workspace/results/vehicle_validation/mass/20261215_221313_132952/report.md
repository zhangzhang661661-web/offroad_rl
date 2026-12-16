# mass 动力学与采集检查 PASS

运行命令 `/usr/bin/python3 src/vehicle_validation/test_vehicle.py mass`

Gazebo Sim 8.15.0，seed=42，物理步长0.001 s。
启动发现阶段保持暂停，准备就绪后只解除暂停一次，随后连续运行。
使用Gazebo原生--iterations限制5000步（5 s）或9000步（9 s），服务端自行结束，结束时刻不依赖Python停止请求。
drive/mass在2 s切换为每轮+70.00875 N·m；brake在5 s切为每轮70.00875 N·m制动幅值、驱动归零；rest/slope均为零。
CSV phase表示预定阶段，0静置、1驱动、2制动、3坡道自由运动。

## 判断

- PASS 793.8 kg 状态完整、有限且时间递增（覆盖起止50 ms内，最大间隔≤50 ms）
- PASS 793.8 kg 带时间戳扭矩连续覆盖（最大间隔≤10 ms）
- PASS 793.8 kg 仿真区间未暂停
- PASS 793.8 kg 指令刷新间隔≤50 ms且无通信错误
- PASS 793.8 kg 2 s 四轮实际扭矩切换误差0–50 ms
- PASS 793.8 kg 稳定阶段实际执行器扭矩符合指令，无超时归零
- PASS 793.8 kg 驱动前速度≤0.01 m/s
- PASS 793.8 kg 几何穿透≤2 mm，横滚及相对坡面俯仰≤5°
- PASS 793.8 kg 2 s后法向高度极差≤2 mm
- PASS 793.8 kg 2 s后竖直速度≤0.01 m/s
- PASS 793.8 kg 向前运动且速度增长
- PASS 793.8 kg 平均加速度在理想参考值0.5–1.5倍内
- PASS 1539.6 kg 状态完整、有限且时间递增（覆盖起止50 ms内，最大间隔≤50 ms）
- PASS 1539.6 kg 带时间戳扭矩连续覆盖（最大间隔≤10 ms）
- PASS 1539.6 kg 仿真区间未暂停
- PASS 1539.6 kg 指令刷新间隔≤50 ms且无通信错误
- PASS 1539.6 kg 2 s 四轮实际扭矩切换误差0–50 ms
- PASS 1539.6 kg 稳定阶段实际执行器扭矩符合指令，无超时归零
- PASS 1539.6 kg 驱动前速度≤0.01 m/s
- PASS 1539.6 kg 几何穿透≤2 mm，横滚及相对坡面俯仰≤5°
- PASS 1539.6 kg 2 s后法向高度极差≤2 mm
- PASS 1539.6 kg 2 s后竖直速度≤0.01 m/s
- PASS 1539.6 kg 向前运动且速度增长
- PASS 1539.6 kg 平均加速度在理想参考值0.5–1.5倍内
- PASS 重车加速度降低至少15%
- PASS 两种质量工况均完成

## 关键结果

- 294 组精确时间戳同步样本，0.017000–4.999000 s，最大间隔 0.018000 s。
- 指令最大仿真时间刷新间隔 0.020000 s；停机前最后观测仿真时间 5.000000 s。
- 2 s 切换，各轮首次实测生效时间 [2.001, 2.001, 2.001, 2.001] s；相对计划误差 [1.0, 1.0, 1.0, 1.0] ms。
- 最大采样穿透 0.0522135 mm；2 s后法向高度极差 2.04836e-10 mm；最大姿态偏差 2.54144e-08°。
- 整车 793.8 kg，驱动末速 3.23443 m/s，平均加速度 1.0785 m/s²，理想参考 1.11111 m/s²。
- 294 组精确时间戳同步样本，0.018000–4.996000 s，最大间隔 0.018000 s。
- 指令最大仿真时间刷新间隔 0.020000 s；停机前最后观测仿真时间 5.000000 s。
- 2 s 切换，各轮首次实测生效时间 [2.001, 2.001, 2.001, 2.001] s；相对计划误差 [1.0, 1.0, 1.0, 1.0] ms。
- 最大采样穿透 0.0522136 mm；2 s后法向高度极差 1.71752e-10 mm；最大姿态偏差 1.39887e-08°。
- 整车 1539.6 kg，驱动末速 1.68999 m/s，平均加速度 0.564083 m/s²，理想参考 0.572876 m/s²。
- 重/基准加速度比 0.523024。
- 车身745.8 kg / 整车793.8 kg：车身均匀增密、局部质心不变，惯量对角项[78.46437499999999, 489.99364534999995, 523.7100203499999] kg·m²；整车质心(0,0,0.53969917) m。
- 车身1491.6 kg / 整车1539.6 kg：车身均匀增密、局部质心不变，惯量对角项[156.92874999999998, 979.9872906999999, 1047.4200406999998] kg·m²；整车质心(0,0,0.54662666) m。

## 进程运行检查 PASS

- 793.8 kg Server退出码 0；GUI退出码 未启用；通信分区 offroad_mass_103485_1。
- 1539.6 kg Server退出码 0；GUI退出码 未启用；通信分区 offroad_mass_103485_2。

GUI采用已验证的进程级D-Bus隔离和内存偏好设置以规避Qt退出崩溃，该窗口读屏和桌面偏好持久化受限。
GUI加载后等待终端Enter开始；服务端完成限定步数后自行退出，窗口保留，手动关闭后保存报告。
异常中断时清理仍运行的进程；真实退出码保留。
GUI退出状态独立于动力学结果；运行期间GUI异常会另记通信/运行错误。

## 数据来源和精度

车身速度来自body_twist，位置姿态来自pose/info。对模型和Link相对位姿组合，姿态、速度、
applied_state仅按完全相同的仿真时间戳取交集；最大缺口超过50 ms判失败。
新观测话题 /four_wheel/applied_state 类型gz.msgs.Float_V，Header为PostUpdate仿真时刻，
data顺序为fl/fr/rl/rr的实际执行器合扭矩(N·m)，再接四轮关节速度(rad/s)。
数据为Float_V的float32精度；扭矩是本步传入Joint::SetForce的值，轮地牵引力和接触力未测量。
原无时间戳反馈不参与时间匹配。

指令以每20 ms观测仿真时间刷新，并在阶段切换时立即发送。CSV的drive_command_nm/brake_command_nm
表示在command_observed_sim_s对应的仿真时间回调中发出的指令，非执行器接收时刻。
外部Python调度和话题传输无法保证严格1 ms同步。报告用高频带时间戳实际扭矩逐轮寻找生效时间，
要求无提前切换且延迟≤50 ms，检测50 ms允许切换区间以外的稳定扭矩丢失，超限判失败。
制动切换存在短暂异步到达窗口，幅值误差按现有平滑制动规律与轮速核对，2e-2 N·m容差允许
PreUpdate读轮速与PostUpdate当前轮速相差一个物理步；同时独立检查耗散方向。
上述时序指标是本次实测验收，无法保证任意机器负载下仍达标。

加速度采用真实纵向速度在约0.1 s窗口上的差分（边界单边），用于降低数值噪声，
切换附近会平滑阶跃，数据没有据此修改速度。车轮轮速直接读现有关节物理状态。
穿透由真实圆柱姿态、半径和宽度计算相对坡面最低点，非接触求解器深度。
2 mm穿透、高度极差，0.01 m/s稳定速度及5°姿态阈值沿用原基础判断。
4τ/(rm)和−g·sin坡角仅提供理想量级，车轮转动惯量、接触和滑移影响实际响应；
质量对照未测实际净牵引力，不能验证严格质量反比关系。
mass仅在临时世界修改车身质量与惯量；wheel质量、基准文件及接触参数保持原值。

## 复现信息

配置 `{"chassis_mass": 745.8, "chassis_size": [2.743, 0.95, 0.6], "chassis_z": 0.554, "wheel_mass": 12.0, "wheel_radius": 0.3175, "wheel_width": 0.2286, "wheelbase": 1.83, "track": 1.2064000000000001, "spawn_clearance": 0.002, "ground_mu": 0.8, "ground_mu2": 0.8, "wheel_mu": 0.8, "wheel_mu2": 0.8, "slip1": 0.0, "slip2": 0.0, "restitution": 0.0, "max_drive_nm": 350.04375000000005, "max_brake_nm": 350.04375000000005, "brake_regularization_rad_s": 0.5, "command_timeout_sim_s": 0.5, "step_size_s": 0.001, "seed": 42, "reference": {"vehicle": "2020 Polaris RANGER EV", "source": "https://publications.polaris.com/owner/owners-manuals/0000553528.xml/$/0000407388", "published_dry_mass_kg": 793.8, "published_overall_length_m": 2.743, "published_overall_width_m": 1.435, "published_overall_height_m": 1.854, "published_wheelbase_m": 1.83, "published_ground_clearance_m": 0.254, "published_tires": "25x9-12", "unladen_no_driver": true}, "assumptions": ["Simple rigid body plus four solid cylindrical collision wheels; no suspension or deformable tire.", "Chassis box represents lower body only, omits cab/roof; model height 0.854m, not the published full height 1.854m.", "Each complete wheel is estimated as 12kg; remaining mass is lumped into lower chassis.", "Chassis width 0.95m is a simplifying assumption; track 1.2064m is derived from published overall width and nominal tire width.", "CG at box center and uniform-box/cylinder inertias are estimates, not manufacturer measurements.", "Original friction/contact settings unchanged and not validated as real tire/soil properties.", "Independent wheel actuation and smooth brake law reuse original plugin, not the production drivetrain.", "Torque limits and PID output scale are experimental settings, not published motor specifications."], "test_torque_scale_vs_original": 70.00875, "test_pid": {"kp": 91.01137500000002, "ki": 21.002625000000002, "kd": 7.000875000000001, "target_speed_m_s": 3, "refresh_s": 0.02, "method": "Multiply original PID torque output and limits by (new_total_mass*new_radius)/(24*0.15); unchanged PID formula."}}`

- configs/vehicle.json SHA256 d5a992e6e2b78956bb84d3258fe3774c7124ecc8224b4a0befb0656b208b4fc9
- models/four_wheel/model.sdf SHA256 1f6b66bf0c046688ac1bf953a0e072040902347034154a39d3224bf27dd04f1d
- models/four_wheel/FourWheelSystem.cc SHA256 ec5289c5c3154038a664a324c6d786da269238a5bdd9c56bc9b1914734d891d2
- build/libFourWheelSystem.so SHA256 a9596e5f7586ba4e9602c16df348c8eacf139c3b4ce8cf92f0e0afc94b3d7984
- scenes/flat/flat.sdf SHA256 bcb1d0430b8a48c985b0005ed49731d84d95511aa30a0dd30b831667de784808
- src/vehicle_validation/test_vehicle.py SHA256 7853d972ca55bc691365d79c545757bf49f994e00fcafc77e8bc9c86c82d4614

服务端输出

```text

```
