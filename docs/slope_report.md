# 坡面接触问题与方案选择

日期：2026-12-16。最终保留原来的24 kg四轮车，采用box碰撞板，进坡5米分6段，出坡直接接平地。道路水平总长100米、宽20米。不采用新车或接触柔顺性设置。

## 最初的问题

车辆经过折线拟合的进坡、出坡时，接触话题频繁出现0，伴有速度、扭矩指令的小幅变化。加密折线没有稳定解决问题。

1表示插件取得轮地接触记录，0表示未报告轮地接触，−1表示未知。0不能单独证明真实离地，1也不能证明支撑力足够。本报告保留原始值，没有滤波、补1或修改判定。扭矩曲线是控制指令，不是测得的实际轮端扭矩。

## 对照方法

统一对照只跑PID。Gazebo Sim 8.15.0、DART、seed 42，物理步长0.001 s、控制周期0.02 s、目标3 m/s、时长30 s。每组一次，完成启动重置和零初速检查，均通过坡顶，各有30,001个同步样本。四行图分别为速度、指令、坡角与俯仰角、原始四轮接触。上坡角为正，插件中车头上仰的pitch为负，因此两条角度曲线符号相反。

道路分区：x=0–10 m平地，10–15 m进坡，15–35 m恒定5°坡道，35–40 m出坡，40–100 m顶部平地。两端均拟合同一半径约57.3686 m的圆弧，水平长度各5 m。

| 对照 | 改变的因素 | 保持不变 |
|---|---|---|
| polyline 500、4、5、6段 | 每端折线段数 | 理想曲线、端点、宽度、车辆、控制器 |
| 同段数polyline与box | 碰撞几何实现 | 可行驶顶面端点及全部控制条件 |
| box 4、5、6、7段 | 每端板数 | 理想曲线和其余条件 |
| 两端6段与直接出坡 | 出坡几何 | 进坡6段及中间恒坡 |

500段版水平间距1 cm。box法向厚0.5 m，板顶端点与对应polyline误差小于10⁻¹¹ m。显示仍用polyline，实际碰撞用box。两种实现地下体积不同，只保证可行驶顶面一致。取消出坡过渡后，顶部平台相应改为x=35–100 m，高度从2.18638 m降到1.96808 m，与恒坡末端连续。

原车总质量24 kg、轮半径0.15 m、轴距0.70 m，PID为1.3 / 0.3 / 0.1，单轮限幅±5 N·m。新车总质量793.8 kg、轮半径0.3175 m、轴距1.83 m，其增益和限幅按质量×轮半径比例70.00875换算，为91.011375 / 21.002625 / 7.000875、±350.04375 N·m。每辆车在不同道路间保持参数不变。两车都没有悬架。

车辆比较同时改变尺寸、质量和惯量，属于整车方案比较，不能将差异单独归因于轮胎直径。

## 统一对照结果

0占比统计t>0.1 s后四轮的全部观测，图中仍保留起步0和暂停时的−1。最长0为单轮连续未报告接触的最长时间。速度变化按固定20 ms计算，指令变化取相邻采样最大差值，两者限定车身x=8–17 m或33–42 m的过渡窗口。新车指令变化除以70.00875换算至原车尺度，图中仍为实际指令。

| 车辆 | 碰撞 | 每端段数 | 0占比 | 最长0/ms | 最大速度变化/(m/s) | 最大指令变化/(N·m) |
|---|---|---:|---:|---:|---:|---:|
| 原车 | polyline | 500 | 6.957% | 441 | 0.0527 | 0.2492 |
| 原车 | polyline | 4 | 0.758% | 204 | 0.0732 | 0.4191 |
| 原车 | polyline | 5 | 0.984% | 165 | 0.0753 | 0.3731 |
| 原车 | polyline | 6 | 0.348% | 146 | 0.0363 | 0.2008 |
| 原车 | box | 4 | 0.161% | 15 | 0.0122 | 0.0841 |
| 原车 | box | 5 | 0.154% | 10 | 0.0106 | 0.0767 |
| 原车 | box | 6 | 0.161% | 9 | 0.0097 | 0.0592 |
| 原车 | box | 7 | 0.167% | 10 | 0.0126 | 0.0774 |
| 新车 | polyline | 500 | 5.932% | 392 | 0.0135 | 0.0745 |
| 新车 | polyline | 4 | 0.467% | 184 | 0.0096 | 0.0527 |
| 新车 | polyline | 5 | 1.447% | 173 | 0.0710 | 0.3748 |
| 新车 | polyline | 6 | 0.948% | 164 | 0.0884 | 0.5081 |
| 新车 | box | 4 | 0.151% | 12 | 0.0098 | 0.0550 |
| 新车 | box | 5 | 0.154% | 10 | 0.0090 | 0.0484 |
| 新车 | box | 6 | 0.154% | 9 | 0.0089 | 0.0453 |
| 新车 | box | 7 | 0.162% | 8 | 0.0081 | 0.0464 |

本组条件下，密集polyline的接触报告更差，相同顶面的box明显缩短连续0，但没有完全消除。原车box 6段的速度变化、指令变化和最长连续0优于4、5、7段，5段的总0占比略低。因此6段是折中选择，不是所有指标的绝对最优。

| 车辆 | 出坡方式 | 0占比 | 最长0/ms | 最大速度变化/(m/s) | 最大指令变化/(N·m) |
|---|---|---:|---:|---:|---:|
| 原车 | 6段过渡 | 0.161% | 9 | 0.0097 | 0.0592 |
| 原车 | 直接接平地 | 0.152% | 47 | 0.0350 | 0.1763 |
| 新车 | 6段过渡 | 0.154% | 9 | 0.0089 | 0.0453 |
| 新车 | 直接接平地 | 0.152% | 44 | 0.0318 | 0.1863 |

直接出坡的总0略少，但集中在坡顶，连续时长及控制变化更大。两车进坡窗口内均为前轮没有0，两个后轮各1帧0。按最后确认，正式保留进坡6段、直接出坡，但不能称其比双端过渡更平稳，更不能称为全程接触或完全无冲击。PID仍有约3.41 m/s的超调，本次没有重新整定。

## 历史长度对照与舍弃的尝试

早期“五次变化”使用1°、2°、3°、4°中间板，从0°到5°共五次变化，不等于本次圆弧拟合的小段数。下表两次均为原车、PID 1.3 / 0.3 / 0.1、20 s、同一恒坡长度及接触设置，仅拉长中间板，后续平台位置、高度随之变化。两者宽6 m，因此不要与上面20 m宽、30 s试验直接排名。

| 每端水平过渡长度 | 四轮0总数，t>0.1 s | 0占比 | 最长0 |
|---|---:|---:|---:|
| 约2.8073 m | 202 | 0.254% | 11 ms |
| 5 m | 190 | 0.239% | 10 ms |

延长后略有改善，不足以证明越长越好。这两张历史图及对应SDF已保存。更早的步长、极小角度增量等探索条件不完全一致，未纳入定量对照，旧输出已清理。

独立探索还尝试了接触柔顺性设置，曾使原始接触全为1，但存在接触压入，运动响应也改变。例如一组最大压入约0.824 mm，5°开环末速从约2.958降到2.850 m/s，10°从约2.707降到2.543 m/s。部分更软设置出现明显沉陷，已排除。这不是标定过的弹性轮胎，会影响动力学，故舍弃，不并入上述单因素对照。结果未保留在当前材料中，历史记录可从Git提交c929102恢复。

新车也未完全消除问题。原车已完成基础物理验证、S1等实验，换车需要重新建立基准，而新车收益没有解决当前问题，因此最终舍弃换车方案，继续使用原车。

## 文件位置和保留范围

| 方案 | 原车曲线 | 新车曲线 |
|---|---|---|
| polyline 500 | [PNG](../results/longitudinal_control/slope_comparison/figures/original_dense_pid.png) | [PNG](../results/longitudinal_control/slope_comparison/figures/utv_dense_pid.png) |
| polyline 4 | [PNG](../results/longitudinal_control/slope_comparison/figures/original_segments_04_pid.png) | [PNG](../results/longitudinal_control/slope_comparison/figures/utv_segments_04_pid.png) |
| polyline 5 | [PNG](../results/longitudinal_control/slope_comparison/figures/original_segments_05_pid.png) | [PNG](../results/longitudinal_control/slope_comparison/figures/utv_segments_05_pid.png) |
| polyline 6 | [PNG](../results/longitudinal_control/slope_comparison/figures/original_segments_06_pid.png) | [PNG](../results/longitudinal_control/slope_comparison/figures/utv_segments_06_pid.png) |
| box 4 | [PNG](../results/longitudinal_control/slope_comparison/figures/original_box_segments_04_pid.png) | [PNG](../results/longitudinal_control/slope_comparison/figures/utv_box_segments_04_pid.png) |
| box 5 | [PNG](../results/longitudinal_control/slope_comparison/figures/original_box_segments_05_pid.png) | [PNG](../results/longitudinal_control/slope_comparison/figures/utv_box_segments_05_pid.png) |
| box 6 | [PNG](../results/longitudinal_control/slope_comparison/figures/original_box_segments_06_pid.png) | [PNG](../results/longitudinal_control/slope_comparison/figures/utv_box_segments_06_pid.png) |
| box 7 | [PNG](../results/longitudinal_control/slope_comparison/figures/original_box_segments_07_pid.png) | [PNG](../results/longitudinal_control/slope_comparison/figures/utv_box_segments_07_pid.png) |
| 进坡6段、直接出坡 | [PNG](../results/longitudinal_control/slope_comparison/figures/original_box_entry06_exit00_pid.png) | [PNG](../results/longitudinal_control/slope_comparison/figures/utv_box_entry06_exit00_pid.png) |
| 历史短过渡 | [PNG](../results/longitudinal_control/slope_comparison/figures/legacy_five_changes_short_pid.png) | — |
| 历史5米过渡 | [PNG](../results/longitudinal_control/slope_comparison/figures/legacy_five_changes_5m_pid.png) | — |

候选SDF集中在[scenes/](../results/longitudinal_control/slope_comparison/scenes/)，默认加载原车。新车对照当时仅更换include的模型URI并保留模型名four_wheel。新车已清理，复现需从备份恢复其模型和配置。图像没有改写接触结果。

正式场景为[组合5°](../scenes/slope/flat_slope5_flat.sdf)、[组合10°](../scenes/slope/flat_slope10_flat.sdf)、[恒定10°](../scenes/slope/slope10.sdf)，恒定5°保留原slope.sdf。运行命令见[COMMANDS.md](../COMMANDS.md)。组合道路分区为0–10米平地、10–15米六段进坡、15–35米恒坡、35–100米顶部平地，坡顶高度分别约1.9681米、3.9640米。

按要求，本轮对照不保留CSV、配置、日志归档，只保留报告、图片及候选SDF，因此当前材料不能重新计算全部统计。整理前版本已保存为Git提交80f315e，被清理的旧文件可从该提交恢复。S1、原车基础验证及恒定5°的代码和历史数据保留。新增正式实验正常保存CSV、曲线、参数、场景快照和日志。

推荐只适用于当前车辆、PID及seed 42的单次试验。尚未分离真实微小分离、碰撞实现、接触求解各自的贡献，本轮未测接触力或冲量，不作真实轮胎附着结论。

## 正式入口复跑检查

以下是最终程序无界面启动、重置后的实际复跑，不与上表30秒对照混算。三组均先开环后PID，所有CSV字段齐全，覆盖配置结束时刻，采样间隔1 ms、指令最大刷新间隔20 ms。正式场景SDF通过Gazebo解析检查，Python与Shell语法、配置引用及可执行权限通过。原车、插件、S1、恒定5°及原车物理验证程序与整理前提交一致。

| 场景/控制 | 时长/s | 样本数 | 峰值车速/(m/s) | 末速/(m/s) | 最长连续0/ms | 结果 |
|---|---:|---:|---:|---:|---:|---|
| 组合5°/开环 | 10 | 10001 | 6.008 | 3.082 | 48 | [曲线](../results/longitudinal_control/slope5_flat/open_loop/20261216_202014_838650/curves.png) · [CSV](../results/longitudinal_control/slope5_flat/open_loop/20261216_202014_838650/timeseries.csv) |
| 组合5°/PID | 30 | 30001 | 3.416 | 3.004 | 47 | [曲线](../results/longitudinal_control/slope5_flat/pid_loop/20261216_202057_317124/curves.png) · [CSV](../results/longitudinal_control/slope5_flat/pid_loop/20261216_202057_317124/timeseries.csv) |
| 组合10°/开环 | 10 | 10001 | 7.884 | 5.749 | 185 | [曲线](../results/longitudinal_control/slope10_flat/open_loop/20261216_202029_000920/curves.png) · [CSV](../results/longitudinal_control/slope10_flat/open_loop/20261216_202029_000920/timeseries.csv) |
| 组合10°/PID | 30 | 30001 | 3.828 | 3.011 | 95 | [曲线](../results/longitudinal_control/slope10_flat/pid_loop/20261216_202131_817043/curves.png) · [CSV](../results/longitudinal_control/slope10_flat/pid_loop/20261216_202131_817043/timeseries.csv) |
| 恒定10°/开环 | 10 | 10001 | 3.000 | -4.862 | 0 | [曲线](../results/longitudinal_control/slope10/open_loop/20261216_202043_247994/curves.png) · [CSV](../results/longitudinal_control/slope10/open_loop/20261216_202043_247994/timeseries.csv) |
| 恒定10°/PID | 20 | 20001 | 2.994 | 2.994 | 0 | [曲线](../results/longitudinal_control/slope10/pid_loop/20261216_202206_374365/curves.png) · [CSV](../results/longitudinal_control/slope10/pid_loop/20261216_202206_374365/timeseries.csv) |

组合道路的PID均驶过坡顶，5°末位置约91.88 m、10°约91.60 m。10°组合坡道的超调和连续0更明显，沿用当前参数仍不能称为完全平顺或全程接触。恒定10°开环撤驱动后倒滑，负速度如实保存。其PID起步有短时倒滑，最低约−0.157 m/s，随后恢复前进，末速约2.994 m/s。

开环仍是前5秒固定驱动、后5秒零驱动和零制动。5°每轮1.3545 N·m，10°每轮2.11813976 N·m，后者按同样的重力补偿估算方法选取。因为驱动扭矩也改变，两种坡角的开环不能视为只改变坡角的对照。组合道路起步是平地，故该初始开环扭矩会使速度超过3 m/s，参考线并未参与控制。
