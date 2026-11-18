# 基本加载检查（2026-11-15）

## 补充：GUI 与服务复核（2026-11-17）

### Qt 警告：已定位，未消除

- 完整检查 `logs/load.log`，并保存新 GUI 客户端启动日志 `logs/gui_service_20261117/gui_relaunch.log`。目标警告由 Gazebo 的 Qt 消息处理器转发，实际来源为系统 `QtQuick/Dialogs/DefaultFileDialog.qml`：413 行的 ToolButton 和309行的 Button。
- 当前版本：Gazebo Sim 8.15.0-1~noble、gz-gui 8.4.0-1~noble、Qt Core 5.15.13+dfsg-1ubuntu1、Qt Quick 5.15.13+dfsg-1ubuntu0.1、Qt Quick Dialogs/Controls 5.15.13-1。运行中 GUI 的 Qt 动态库均来自 `/usr/lib/x86_64-linux-gnu`，没有使用 Conda Qt。证据：`versions.txt`、`loaded_qt_libraries.txt`。
- 直接创建 Qt Quick FileDialog 的独立 C++ 最小程序即可复现同样3条警告，不依赖 Gazebo、SDF或车辆插件。根因范围已缩小至 Qt 5 文件对话框内部的按钮/样式布局尺寸绑定循环；并非车辆物理结构错误。系统 QML 的 IconButtonStyle 使用 ButtonStyle，后者从 label/background 推导 implicitHeight；项目 SDF 没有这些内部控件的尺寸配置入口。
- 单次测试 `QT_QUICK_CONTROLS_STYLE=Base` 仍出现相同3条警告，因此没有将该变量加入启动脚本。未尝试通过卸载GUI插件、覆盖系统QML、切换到未安装的平台主题或过滤日志来规避。
- [Qt 独立使用者报告](https://forum.qt.io/topic/145861/using-filedialog-binding-loop-warning)和[Gazebo Harmonic / Ubuntu 24.04 报告](https://github.com/gazebosim/gz-sim/issues/2510)中存在同类警告；这只能证明并非本项目特有，不能据此断定警告导致其他报告中的崩溃，也未查到可直接用于当前版本的已确认修复。Qt 实现选择逻辑可见[上游源码](https://github.com/qt/qtquickcontrols/blob/5.15/src/dialogs/plugin.cpp)。
- 本次结论：**没有找到可靠、保持现有功能的项目配置修复；警告未消失。** 真正修复需针对上游对话框布局实现或经验证的软件包修复，本轮不修改系统Qt、不更换Gazebo版本、不降低日志级别。

### GUI 复开与验证边界

- 原场景在本次检查开始前已处于运行状态；只读查询读到281.513 s、281513次迭代。本次没有发送播放、暂停、重置或车辆指令。
- 为保留当前场景，使用相同 `GZ_PARTITION=offroad_stage2_v1` 启动临时 `gz sim -g -v 4` 客户端，没有启动第二个服务端。GUI插件正常加载，文件对话框警告仍出现。当前GUI渲染截图显示车身和四个车轮；截图服务当时有两个GUI提供者，因此该截图不用于证明一定来自临时客户端。
- **新发现的限制**：临时客户端通过 `timeout --signal=INT --kill-after=5s 35s` 结束时，日志记录段错误，栈涉及 `libgz-tools2-backward` 信号处理；发生在限时退出阶段，尚未确定根因，不能认定由文件对话框警告导致。不能宣称GUI退出流程已通过验证。原GUI、原服务端PID保持不变，结束后两项只读服务继续成功返回。
- 日志还包含独立的 ComponentInspector `implicitHeight`、WorldStats `x` 布局警告，以及 `vector<double>` 组件反序列化警告。它们没有作为本次文件对话框修复对象，也没有被隐藏；完整日志保留。渲染成功不代表所有GUI功能、文件选择交互或动力学已验证。

### 服务命令：已规范并实测

- 搜索项目脚本和文档，未发现仍在使用的错误 `gz service` 命令；之前文档仅记录了修正历史。现在 README 明确给出完整正确命令，不新增包装脚本。
- 运行时 `--info` 确认 `/world/stage2/scene/info` 为 `gz.msgs.Empty -> gz.msgs.Scene`，`/world/stage2/state` 为 `gz.msgs.Empty -> gz.msgs.SerializedStepMap`。
- 实际请求统一使用 `--reqtype`、`--reptype`、`--timeout 5000`、`--req ''`；临时GUI启动前后查询均成功，并通过系统 protobuf 消息类解析结果。
- 场景返回 ground、four_wheel，车辆含 chassis/fl/fr/rl/rr 五个link；状态返回实体组件、sim_time、iterations。后一次状态为461.899 s、461899次迭代，原场景继续运行，未被重置。
- `run.sh` 和分区未修改；FourWheelSystem.cc、vehicle.json、生成器、模型和世界SDF的哈希复核一致。

证据目录：`logs/gui_service_20261117/`。其中包含服务类型、两次原始响应、Qt最小复现源码与日志、GUI启动日志、版本、截图和验证摘要。最小复现源码仅为诊断存档，不参与车辆构建或启动。

## 补充：构建环境清理（2026-11-17）

- 删除工具链前，在独立临时目录使用 `/usr/bin/g++`、系统PATH配置并编译通过，未设置 Anaconda 排除项。
- 删除工具链后，使用简化后的 `scripts/build.sh` 重新配置、编译、链接通过。
- CMake 缓存确认：编译器 `/usr/bin/g++`，Protobuf 头文件 `/usr/include`，库 `/usr/lib/x86_64-linux-gnu/libprotobuf.so`，工具 `/usr/bin/protoc`。
- 保留 VS Code 设置和 CMake 的编译数据库导出配置；重新生成的数据库使用系统编译器，Gazebo 头文件路径检查通过。
- 哈希核对确认模型、SDF、vehicle.json、generate.py、FourWheelSystem.cc 均未改动。本次未启动仿真。
- 本次证据：`logs/build_cleanup_20261117/independent_configure.log`、`independent_build.log`、`final_build.log`、`verification.txt`；首次加载日志保留。

## 补充：编辑器头文件配置检查（2026-11-17）

- 系统 `/usr/bin/g++` 13.3.0 已可用，本次重新配置和编译使用系统编译器。
- CMake 导出 `build/compile_commands.json`；VS Code 工作区已配置读取该文件。
- 已确认编译数据库包含 `FourWheelSystem.cc`，并可通过其中路径找到 plugin、sim、transport、msgs 头文件。
- 插件重新编译、链接成功，日志：`logs/editor_build_20261117.log`。
- 未直接观察用户编辑器刷新后的红线状态；如有旧提示，重新加载窗口或重置 IntelliSense 数据库。
- 本次只修复截图中的编辑器配置并验证编译，未运行仿真或正式物理测试；下方为首次加载历史记录。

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
1. 编译环境已于2026-11-17统一为系统 `/usr/bin/g++` 13.3.0，项目内下载的工具链和包装脚本已删除。
2. 首次构建曾选中Conda旧Protobuf。当前脚本保留系统PATH；独立配置和编译已证明无需 `CMAKE_IGNORE_PREFIX_PATH`，因此删除该排除项。历史原始日志保留，不代表当前配置。
3. `gz sdf -k`解析include需SDF_PATH；运行Gazebo使用GZ_SIM_RESOURCE_PATH。已分别配置。
4. GUI的Qt文件对话框implicitHeight警告仍存在；独立Qt复现、项目级修复边界和GUI退出异常见上方2026-11-17复核记录。
5. 只读服务查询统一使用 `--reqtype` / `--reptype`；完整有效命令见 README“只读服务查询”，已与当前服务类型核对并实测。

## 当前限制与下一阶段入口
- 实际四轮接触承载、加速、制动效果、改变质量的响应及坡道表现均未测试。
- 制动是平滑耗散扭矩，不包含静态停车锁，低速可能有蠕动；当前没有真实轮胎、土壤、悬架模型。
- 接触参数只是求解器参数，未经牵引标定。
- 非零指令的执行、超时及reset逻辑已实现但尚未进行动态验证；applied_nm是执行器命令日志而非力传感器。
- Fuel Utility Cart/ELM4-Chassis 和 SmartDrive 完整源码未成功取证，不能宣称兼容或经过验证。
- GUI保留暂停供用户检查；不应同时启动第二个同名partition实例。

用户可查看GUI的four_wheel实体树、四个轮碰撞体和关节，检查源码与参数；本轮不点击播放。正式物理测试须另行开始。
