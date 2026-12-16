# Slope comparison

第一轮统一使用原有两辆刚性四轮车和纯 polyline 路面，原车在该轮候选中建议选每端 6 段，新车建议选每端 4 段。下面保留第一轮记录，文末新增相同顶面几何的 box 闭环对照。所有推荐都限于本次试验条件。

## 对照条件

- 道路水平总长 100 m、宽 20 m。坡底平地 x=0–10 m；进坡 x=10–15 m；恒定 5° 坡道 x=15–35 m；出坡 x=35–40 m；坡顶平地 x=40–100 m。两端过渡均为水平长 5 m 的对称圆弧，理想半径约 57.368566 m，坡顶高约 2.186383 m。
- 每端分别用 500、4、5、6 个直线小段拟合同一理想圆弧。500 段版水平点间距为 1 cm。这里的“段”指折线小段数，和旧试验“五次角度变化”的含义不同。所有路面的宽度、理想曲线、端点和恒坡相同，只有过渡折线数变化。每条路只有一个完整 polyline 碰撞体，显示使用同一轮廓。
- Gazebo Sim 8.15.0，DART，seed=42，物理步长 0.001 s，PID 周期 0.02 s。两车均从模型坐标 x=2 m、轮底离地 2 mm、零速度出发，自动重置后运行 30 s，目标速度 3 m/s。8 次均驶过坡顶，末位置约 x=91.86 m，每次得到 30,001 个完整同步采样点，指令最大刷新间隔为 0.02 s。
- 原车总质量 24 kg、轮半径 0.15 m，PID 为 Kp=1.3、Ki=0.3、Kd=0.1，单轮扭矩上限 5 N·m。新车总质量 793.8 kg、轮半径 0.3175 m，增益及扭矩上限按质量×轮半径比例 70.00875 换算，即 Kp=91.011375、Ki=21.002625、Kd=7.000875，上限 350.04375 N·m。每辆车的控制参数在四条道路间固定。
- 两车复用原插件的轮端力矩控制。实际速度来自 /four_wheel/body_twist 的 linear.x，姿态和原始接触也来自插件。车辆、插件、接触参数、碰撞轮形状均未修改，没有启用临时柔顺性设置。坡角只用于记录。单个连续 polyline 的查询没有独立板端的拼缝容差问题。

## 结果

0 表示未报告轮地接触，不能单凭它断定车辆真实离地。下表“0 占比”统计 t>0.1 s 后四轮的全部观测，避免把固定的起步下落混入道路评价。图中仍保留起步的 0 和暂停时刻的 −1。速度变化使用统一的 20 ms 间隔；扭矩变化为相邻采样的最大指令变化。后两项仅统计车身 x=8–17 m 或 33–42 m，覆盖两段过渡及前后轮通过端点的期间。新车扭矩除以 70.00875，换算到原车尺度；图里展示各车实际的扭矩指令。

| Vehicle | Segments per end | Zero share | Longest zero | Max speed change / 20 ms | Max command change, original scale |
|---|---:|---:|---:|---:|---:|
| original | 500 | 6.957% | 441 ms | 0.0527 m/s | 0.2492 N·m |
| utv | 500 | 5.932% | 392 ms | 0.0135 m/s | 0.0745 N·m |
| original | 4 | 0.758% | 204 ms | 0.0732 m/s | 0.4191 N·m |
| utv | 4 | 0.467% | 184 ms | 0.0096 m/s | 0.0527 N·m |
| original | 5 | 0.984% | 165 ms | 0.0753 m/s | 0.3731 N·m |
| utv | 5 | 1.447% | 173 ms | 0.0710 m/s | 0.3748 N·m |
| original | 6 | 0.348% | 146 ms | 0.0363 m/s | 0.2008 N·m |
| utv | 6 | 0.948% | 164 ms | 0.0884 m/s | 0.5081 N·m |

原车的 6 段方案在上表四项指标上都优于其余三个候选。新车的 4 段方案在 0 占比、速度变化和扭矩变化上最好，但最长连续 0 为 184 ms，比其 5 段、6 段方案稍长。新车 4 段的最大实际扭矩指令变化约 3.693 N·m。

密集拟合并未改善原始接触报告。原车、新车在进坡范围的 0 占比分别为约 30.39%、27.34%，出坡范围为约 41.11%、33.10%。原车 6 段对应约 0.12%、3.45%，新车 4 段对应约 1.91%、2.89%。这些是限定空间窗口内的比例，不能与整段 30 s 的比例混为一谈。

## 图和选定坡面

每张图统一沿用早期 curves.png 的四行布局，依次为速度、扭矩指令、路面坡角与车身俯仰角、四轮原始接触。图中 pitch 保持插件约定，车头上仰时为负；道路上坡角为正。

| Fitting | Original | UTV |
|---|---|---|
| Dense / 500 | [Curve](../results/longitudinal_control/slope_comparison/original_dense_pid.png) | [Curve](../results/longitudinal_control/slope_comparison/utv_dense_pid.png) |
| 4 | [Curve](../results/longitudinal_control/slope_comparison/original_segments_04_pid.png) | [Curve](../results/longitudinal_control/slope_comparison/utv_segments_04_pid.png) |
| 5 | [Curve](../results/longitudinal_control/slope_comparison/original_segments_05_pid.png) | [Curve](../results/longitudinal_control/slope_comparison/utv_segments_05_pid.png) |
| 6 | [Curve](../results/longitudinal_control/slope_comparison/original_segments_06_pid.png) | [Curve](../results/longitudinal_control/slope_comparison/utv_segments_06_pid.png) |

- 全部图片位于 [slope_comparison](../results/longitudinal_control/slope_comparison/)，该目录只存 PNG。
- 四个候选位于 [SDF folder](../scenes/slope/slope_comparison/)。候选默认包含原车；新车试验仅替换 include 的模型 URI 并保留 name=four_wheel，其余世界与地面几何相同。
- 原车推荐 [flat_slope5_flat_best_original.sdf](../scenes/slope/flat_slope5_flat_best_original.sdf)，新车推荐 [flat_slope5_flat_best_utv.sdf](../scenes/slope/flat_slope5_flat_best_utv.sdf)。原有场景未覆盖。

## 结论和限制

这组对照说明，当前碰撞与求解组合下，更密的 polyline 不一定带来更好的接触报告。它尚不能区分碰撞网格处理、接触求解和真实微小分离各自的贡献。没有直接测量接触力或碰撞冲量，不能声称选定路面完全无冲击。原车、新车仍有约 3.41 m/s 的 PID 超调，30 s 末速都约 3.006 m/s。

两车同时存在质量、轴距、轮胎尺寸和惯量差异。这里比较的是两辆完整车辆在相同道路上的表现，不能把差异单独归因于轮胎直径。与旧 box 路面或柔顺性试验也不能作为单因素比较。本次固定过渡长度，未重新验证长度因素、柔顺性或 10° 坡道。

每种工况只有 seed 42 的一次运行，推荐只适用于本次条件，不代表全局最优。按要求不保留本次 CSV、配置快照和日志归档，仅保留图片、SDF 与本报告中的统计。已有历史结果未删除。

## 相同顶面几何的 box 对照

在相同的 4、5、6 段 polyline 文件基础上，仅将路面碰撞体换成各段对应的 box。每块板法向厚 0.5 m、宽 20 m。板顶端点与原 polyline 逐点核对，误差低于 10⁻¹¹ m；显示外观仍用原 polyline。box 的地下部分与原多边形实体不同，因此这里对照的是“相同可行驶上表面的不同碰撞实现”，不能推断体积内所有几何都相同。

其余条件沿用上一轮，包括两车的模型、初始位姿、PID、限幅、摩擦、DART、seed 42、1 ms 步长、20 ms 刷新和 30 s 时长。新增 6 次均完整通过坡顶，每次 30,001 个同步采样点，无缺失字段、无正仿真时间的未知接触值。指标和统计窗口沿用上文，未做滤波。

| Vehicle | Segments | Collision | Zero share | Longest zero | Max speed change / 20 ms | Max command change, original scale |
|---|---:|---|---:|---:|---:|---:|
| original | 4 | polyline | 0.758% | 204 ms | 0.0732 m/s | 0.4191 N·m |
| original | 4 | box | 0.161% | 15 ms | 0.0122 m/s | 0.0841 N·m |
| utv | 4 | polyline | 0.467% | 184 ms | 0.0096 m/s | 0.0527 N·m |
| utv | 4 | box | 0.151% | 12 ms | 0.0098 m/s | 0.0550 N·m |
| original | 5 | polyline | 0.984% | 165 ms | 0.0753 m/s | 0.3731 N·m |
| original | 5 | box | 0.154% | 10 ms | 0.0106 m/s | 0.0767 N·m |
| utv | 5 | polyline | 1.447% | 173 ms | 0.0710 m/s | 0.3748 N·m |
| utv | 5 | box | 0.154% | 10 ms | 0.0090 m/s | 0.0484 N·m |
| original | 6 | polyline | 0.348% | 146 ms | 0.0363 m/s | 0.2008 N·m |
| original | 6 | box | 0.161% | 9 ms | 0.0097 m/s | 0.0592 N·m |
| utv | 6 | polyline | 0.948% | 164 ms | 0.0884 m/s | 0.5081 N·m |
| utv | 6 | box | 0.154% | 9 ms | 0.0089 m/s | 0.0453 N·m |

| Box fitting | Original | UTV |
|---|---|---|
| 4 | [Curve](../results/longitudinal_control/slope_comparison/original_box_segments_04_pid.png) | [Curve](../results/longitudinal_control/slope_comparison/utv_box_segments_04_pid.png) |
| 5 | [Curve](../results/longitudinal_control/slope_comparison/original_box_segments_05_pid.png) | [Curve](../results/longitudinal_control/slope_comparison/utv_box_segments_05_pid.png) |
| 6 | [Curve](../results/longitudinal_control/slope_comparison/original_box_segments_06_pid.png) | [Curve](../results/longitudinal_control/slope_comparison/utv_box_segments_06_pid.png) |

对应 SDF 位于同一个 [slope_comparison](../scenes/slope/slope_comparison/) 文件夹，文件名包含 box。图片仍采用原来的四行 curves.png 样式。与第一轮一样，本次每种工况只跑一次，polyline 数值引用前一轮报告，未删除或更改前一轮曲线。

本轮建议将 6 段 box 作为两车统一使用的候选。两车的 6 段均有本轮最短的最长连续 0（9 ms），速度变化和扭矩指令变化也最小。但原车 5 段的 0 占比略低，新车 4 段的 0 占比略低，因此不是所有指标都由 6 段领先。原车 6 段的最大实际扭矩指令变化约 0.0592 N·m，新车约 3.1694 N·m；两车仍存在约 3.41 m/s 的 PID 超调。

对应的新增推荐场景为 [original box](../scenes/slope/flat_slope5_flat_best_box_original.sdf) 和 [UTV box](../scenes/slope/flat_slope5_flat_best_box_utv.sdf)。原 polyline 推荐场景保留，文件名包含 best_box 的才是本轮 box 候选。

本轮结果支持“碰撞体实现会影响原始接触报告及控制波动”的判断。它不证明所有 polyline 都不适用，也不能把接触记录的 0 直接等同于真实离地。每种工况只跑了 seed 42 的一次试验；没有直接测量接触冲量，仍不能宣称完全无冲击。按之前要求，本轮 CSV、配置快照和日志只临时用于核对，完成后不保留归档。

## 7 段 box 补充对照

保持前述两车、PID、100×20 m 道路、每端 5 m 过渡、理想圆弧和全部物理设置不变，只把每端 6 个直线小段增加到 7 个。两车各运行 30 s、seed 42 一次，均得到 30,001 个完整同步采样点，无正仿真时间的未知接触值。统计方法和区间与上文一致。

| Vehicle | Box segments | Zero share | Longest zero | Max speed change / 20 ms | Max command change, original scale |
|---|---:|---:|---:|---:|---:|
| original | 6 | 0.161% | 9 ms | 0.0097 m/s | 0.0592 N·m |
| original | 7 | 0.167% | 10 ms | 0.0126 m/s | 0.0774 N·m |
| utv | 6 | 0.154% | 9 ms | 0.0089 m/s | 0.0453 N·m |
| utv | 7 | 0.162% | 8 ms | 0.0081 m/s | 0.0464 N·m |

本次原车 7 段在这四项指标上均未优于 6 段。新车 7 段的最长连续 0 和速度变化稍小，但 0 占比和扭矩变化稍大，因此没有统一领先的方案。仍保留 6 段 box 作为两车的共同推荐，现有 best_box 文件未改动。差异来自单次运行，尚不能作统计显著性结论。

- [Original 7-segment curve](../results/longitudinal_control/slope_comparison/original_box_segments_07_pid.png)
- [UTV 7-segment curve](../results/longitudinal_control/slope_comparison/utv_box_segments_07_pid.png)
- [7-segment box SDF](../scenes/slope/slope_comparison/flat_slope5_flat_box_segments_07.sdf)

图保持同样的四行样式。本次新增试验的 CSV、配置快照和日志按之前要求仅临时用于检查，完成后不保留归档。

## 进坡 6 段、出坡直接接平地

基于两端各 6 段 box 的版本，完整保留进坡和恒坡的 8 个碰撞板，仅移除出坡的 6 块过渡板。恒坡仍在 x=35 m 结束，此处直接从 5° 转为 0°，上表面高度连续。坡顶平台改为 x=35–100 m，其高度由 2.186383 m 调整为 1.968078 m，与恒坡末端相接；道路总长、宽度和进坡保持不变。平台位置和高度的变化是移除出坡过渡后的几何结果。

两车各用相同闭环参数运行 30 s、seed 42 一次，均完整通过坡顶，30,001 个同步采样点无缺失。统计仍采用上文方法。

| Vehicle | Exit | Zero share | Longest zero | Max speed change / 20 ms | Max command change, original scale |
|---|---|---:|---:|---:|---:|
| original | 6-segment transition | 0.161% | 9 ms | 0.0097 m/s | 0.0592 N·m |
| original | Direct crest | 0.152% | 47 ms | 0.0350 m/s | 0.1763 N·m |
| utv | 6-segment transition | 0.154% | 9 ms | 0.0089 m/s | 0.0453 N·m |
| utv | Direct crest | 0.152% | 44 ms | 0.0318 m/s | 0.1863 N·m |

进坡范围内，两车均是前轮未出现 0、两个后轮各出现 1 帧 0。移除出坡过渡后，总的 0 占比略低，但 0 集中在直接出坡处，最长连续未报告接触延长，速度和扭矩指令变化也增大。新车直接出坡的最大实际扭矩指令变化约 13.044 N·m，原 6 段出坡约 3.169 N·m。因此不能仅凭总次数较少就判定更平稳。

- [Original direct-exit curve](../results/longitudinal_control/slope_comparison/original_box_entry06_exit00_pid.png)
- [UTV direct-exit curve](../results/longitudinal_control/slope_comparison/utv_box_entry06_exit00_pid.png)
- [Entry 6 / direct exit SDF](../scenes/slope/slope_comparison/flat_slope5_flat_box_entry06_exit00.sdf)

本文件默认包含原车；新车测试仅更换 include 的模型 URI。原有两端过渡版本和 best_box 推荐文件保留。每种工况只有一次运行，0 仍表示未报告接触；没有把它直接当作真实离地，也未直接测量碰撞冲量。本轮临时 CSV、配置快照和日志按要求在核对后清理。
