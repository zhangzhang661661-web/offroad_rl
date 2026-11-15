# 基本加载检查（2026-11-15）

结论：模型格式、插件编译、Gazebo Sim 8.15.0 暂停加载及接口建立通过。**车辆动力学未验证。** 本次仿真时间保持0，没有推进物理步，没有施加非零指令，没有进行五项正式物理测试。

| 项目 | 结果与证据 |
|---|---|
| SDF | model.sdf 和带 SDF_PATH 的 flat.sdf 均返回 Valid；logs/sdf_validation.txt |
| C++插件 | GCC13，C++17，编译并链接成功；logs/configure.log、build.log |
| 版本 | libgz-sim8 8.15.0-1~noble；全部关键依赖见 logs/versions.txt |
| 后端 | DART加载；日志和GUI显示 gz-physics-dartsim-plugin |
| 车辆显示 | 车身及四个圆柱轮可见；logs/vehicle_closeup.png |
| 实体 | 5个车辆link、4个revolute joint；运行时state包含四个 *_joint 和四个 *_collision；logs/state.txt |
| 接口 | 8个 gz.msgs.Double 订阅、body_twist/accepted_commands/applied_nm 发布者已建立；logs/topics.txt、command_interfaces.txt |
| 零指令 | 向8个入口发送0，accepted_commands全部0；仅验证接口可建立，不证明非零映射或力学效果 |
| 速度 | 已收到物理组件来源 body_twist，仿真时间0，线/角速度为0；logs/body_twist.txt；动态读取准确性留后续验证 |
| 接触参数 | 完整加载状态含 ground 与 wheels 的 mu/mu2=0.8、slip1/2=0、恢复系数0 |
| 暂停边界 | logs/stats.txt、state.txt 显示 paused:true，sim_time为0；未开展正式静置或其他物理实验 |

## 遇到的问题及处理
1. 无C++编译器：用户授权安装后，sudo因需密码失败；改为下载官方g++包本地解压，未进行系统级安装。包保存在toolchain/。
2. 本地编译器的默认头文件路径不正确：cxx-local.sh显式指定现有系统C++头文件。
3. 首次CMake搜索到了Conda的旧Protobuf：改用系统PATH、全新CMake配置并排除Conda前缀后编译通过；这不是模型错误。
4. `gz sdf -k`解析include需SDF_PATH；运行Gazebo使用GZ_SIM_RESOURCE_PATH。已分别配置。
5. GUI出现Qt文件对话框implicitHeight绑定循环警告；未阻止场景显示和接口建立。
6. 首次只读服务查询用了错误CLI选项；修正为 --reqtype/--reptype，场景与状态读取成功。

## 当前限制与下一阶段入口
- 实际四轮接触承载、加速、制动效果、改变质量的响应及坡道表现均未测试。
- 制动是平滑耗散扭矩，不包含静态停车锁，低速可能有蠕动；当前没有真实轮胎、土壤、悬架模型。
- 接触参数只是求解器参数，未经牵引标定。
- 非零指令的执行、超时及reset逻辑已实现但尚未进行动态验证；applied_nm是执行器命令日志而非力传感器。
- Fuel Utility Cart/ELM4-Chassis 和 SmartDrive 完整源码未成功取证，不能宣称兼容或经过验证。
- GUI保留暂停供用户检查；不应同时启动第二个同名partition实例。

用户可查看GUI的four_wheel实体树、四个轮碰撞体和关节，检查源码与参数；本轮不点击播放。正式物理测试须另行开始。
