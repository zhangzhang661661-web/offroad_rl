# 第二阶段选择记录（2026-11-15）
读取 AGENTS.md、科研指导书、空的根 README；已有成果为 docs/installation.md 和 models/tutorial_robot 内官方示例。未改动这些文件。

仅保留两个有价值的改造参考，最终使用本项目原创最小模型。

| 条件 | 官方 Ackermann 8.15.0 | Cart rigid suspension（官方旧模型库） |
|---|---|---|
| 四轮 collision | 四圆柱，已读源码 | 四圆柱，已读完整 SDF |
| 质量/质心/惯量 | 有参数，轮惯量需重算 | 有参数，车身 COM x=0.1，惯量需复核 |
| 直接扭矩 | 原版轮速命令，需替换 | 无驱动插件，需新增 |
| 制动 | 需新增 | 需新增 |
| 实际速度 | 需车身物理状态接口 | 需新增 |
| 接触参数 | 可配置，需验证 | 可增加 SDF surface，需验证 |
| 8.15.0 | 同版示例，上一轮未运行 | SDF1.5，未运行验证 |
| 来源许可 | 官方 Apache-2.0 | osrf/gazebo_models CC BY 3.0；未将其复制进工程 |

来源：
- https://gazebosim.org/docs/harmonic/building_robot/ （两轮+脚轮，排除）
- https://github.com/gazebosim/gz-sim/blob/gz-sim8_8.15.0/examples/worlds/ackermann_steering.sdf
- https://github.com/gazebosim/gz-sim/blob/gz-sim8_8.15.0/LICENSE
- https://raw.githubusercontent.com/osrf/gazebo_models/master/cart_rigid_suspension/model.sdf
- https://raw.githubusercontent.com/osrf/gazebo_models/master/LICENSE

Fuel 指定名称逐项复核：
- Cart: front steering：取得旧官方库 cart_front_steer/model.sdf（完整233行），前轮 universal 关节含转向，额外改造不划算。
- Cart: soft suspension：取得旧官方库 cart_soft_suspension/model.sdf（完整436行），包含 prismatic 弹簧/阻尼悬架，不符合最小结构目标。
- Cart: rigid suspension：取得旧官方库完整216行 SDF，结构接近但缺控制和状态接口；列为参考。
上述旧库 SDF 包含 Classic 材质脚本引用；未证明与 Fuel 某个具体版本字节相同。旧库源码不能冒充已核实的 Fuel 下载包。
- Utility Cart、ELM4-Chassis：Fuel 资产页面/API 无法经本轮工具读取，完整资源、驱动、许可和精确版本均未核实，排除。
源文件入口：https://raw.githubusercontent.com/osrf/gazebo_models/master/cart_front_steer/model.sdf 和 cart_soft_suspension/model.sdf。

GitHub： https://github.com/SmartDrive-UniPi/gazebo_simulator
复用前轮调研并复核 README，声明 Noble/Jazzy/Harmonic、逐轮扭矩与铰接转向，但源码目录获取失败；完整物理参数、制动、实际速度、8.15.0及子模块许可未核实，不保留为可用候选。

停止继续搜索：两个可改造参考都必须补齐控制、制动、物理状态读取并重核惯量，直接写一个参数透明的五连杆四关节 SDF 成本更低。本目录模型、生成脚本及插件为原创实现，无外部网格/材质依赖；没有复制第三方模型，不宣称通过任何动力学测试。
