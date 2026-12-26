# 跨仿真验证

## 实验设置

将Python环境训练的策略冻结后部署到Gazebo Sim 8.15.0（DART）。复用原车和`scenes/flat/flat2.sdf`，初速度0、目标3 m/s、时长20 s、控制周期0.02 s。一条命令依次运行配置中的训练seed 12、13、14，每组对比对应seed的Original SAC、Full-Random SAC及PI、PID，结果按seed分别保存。PI/PID本身没有训练seed，分别运行只为便于各组独立查看，不作为三个独立训练样本。

观测为`[v, v_ref, v_ref-v, previous_action]`，使用未经归一化的float32数值。正动作映射为每轮驱动扭矩，负动作映射为每轮制动扭矩，满幅均为5 N·m。PI/PID复用同一接口，参数见`configs/sim_to_sim/flat.yaml`。

每组重新启动服务器加载场景，完成独立物理重置；确认指令被插件接收后推进20个1 ms物理步。实际速度读取`/four_wheel/body_twist.linear.x`，未直接设置车辆速度或位姿。另用相同配置运行Python对照。

## 结果

下表为此前8组测试的记录，SAC报告三个训练seed的均值，±数值为样本标准差。当前按seed分别保存的测试结果，以各seed目录中的CSV为准。

| 控制器 | Python RMSE（m/s） | Gazebo RMSE（m/s） | Gazebo末速度绝对误差（m/s） | Gazebo ±5%稳定时间（s） |
|---|---:|---:|---:|---:|
| PI | 0.4019 | 0.4020 | 0.0407 | 1.80 |
| PID | 0.4222 | 0.4223 | 0.0454 | 1.96 |
| Original SAC | 0.2915 ± 0.0006 | 0.2919 ± 0.0006 | 0.0342 | 0.59 |
| Full-Random SAC | 0.2957 ± 0.0050 | 0.2961 ± 0.0050 | 0.0482 | 0.59 |

8组均完成1000次控制，末速度均在目标±5%以内，按原满幅判据统计的执行器饱和比例均为0。插件实际施加扭矩与映射的最大校验差为`2.4e-7 N·m`，处于Float_V数值精度量级。

## 发现与处理

- 多路状态订阅时，Python同步步进请求超时；改用独立通信进程请求步进后通过验证。仅修改新部署接口，原车辆、插件、场景及模型权重未改动。
- Python与Gazebo曲线基本重合。启动阶段最大车速差约0.043 m/s；1 s后八组最大差小于0.00025 m/s。标准平地未观察到明显迁移退化，Full-Random也未优于Original；不能据此推断其他工况。
- 按0.02 s保存的接触采样中，每组前轮在0.02 s各有一次0，0.04～20 s四轮均为1，无未知值。0只表示未报告接触，不作为真实离地证明，也不代表已检查每个1 ms物理步。
- 首批运行进程被中断（退出码143）；保留六组完整轨迹，剩余seed 14两组从零初速度重新运行完成，记录见`run.log`。

当前仍沿用无显式滚动阻力、无空气阻力的标准模型。平地接口验证通过；恒定坡道迁移及失配诊断尚未开展。

## 文件

结果统一保存在`results/sim_to_sim/flat/SAC_seed12_test/`、`SAC_seed13_test/`、`SAC_seed14_test/`。每个seed目录中有`pi/`、`pid/`、`original_sac/`、`full_random_sac/`四组结果，各组保存`timeseries.csv`、`python.csv`、`metrics.json`、`interface_checks.json`、`gazebo.log`及`curves.png`。每个seed目录中的`comparison.png`对比四个控制器的速度与动作，`summary.png`对比两种仿真环境的RMSE与最终误差，`model_metrics.csv`保存指标，`run.log`保存版本、配置与文件校验值。不混合不同seed求平均。

- 测试全部seed：`bash scripts/sim_to_sim/test_flat.sh --gui`（已有结果时拒绝覆盖）。窗口加载后在终端按Enter开始，不点击GUI播放；省略`--gui`则无界面运行。
- 绘制全部seed：`bash scripts/sim_to_sim/plot_flat.sh`。
- seed列表取自`configs/sim_to_sim/flat.yaml`中的`training_seeds`，无需命令行指定。

## 恒定坡道测试（待运行）

使用现有`scenes/slope/slope.sdf`与`slope10.sdf`，从碰撞平面法向量核对坡角分别为5°、10°。目标仍为3 m/s、初速度0、时长20 s，车辆、模型权重、PI/PID参数、动作映射及控制周期沿用平地设置；Python对照只改变车辆配置中的测试坡度。

5°与10°使用独立启动命令，共用Python程序和配置。每个坡度的一条命令依次测试seed 12、13、14，每个seed对比PI、PID、Original SAC与Full-Random SAC。CSV记录实测纵向速度、控制指令、插件送入关节的净扭矩、车身俯仰、原始四轮接触状态及几何坡角。俯仰角为rad，绘图转为deg；车头抬起时pitch为负。

结果分别保存到`results/sim_to_sim/slope5/SAC_seed12_test/`与`slope10/SAC_seed12_test/`等目录，数据和图的组织方式与平地一致。配置为`configs/sim_to_sim/slope.yaml`，运行命令见`COMMANDS.md`。本次仅编写程序，尚未运行坡道迁移仿真，不能提前判定迁移是否成功。

- 5°测试／绘图：`bash scripts/sim_to_sim/test_slope5.sh --gui`、`bash scripts/sim_to_sim/plot_slope5.sh`。
- 10°测试／绘图：`bash scripts/sim_to_sim/test_slope10.sh --gui`、`bash scripts/sim_to_sim/plot_slope10.sh`。

## 双端6段与100段box路线（程序已准备）

两套独立入口分别使用正式5°双端6段`scenes/slope/flat_slope5_flat.sdf`、双端100段`scenes/slope/flat_slope5_flat_100.sdf`；与此前对照目录中的相应几何完全一致。两端过渡各5米，总道路100×20米。第七阶段条件为目标3 m/s、初速0、20秒、控制周期0.02秒，seed 12、13、14，每组比较PI/PID、Original SAC与Full-Random SAC。PI为1.3/0.1，PID为1.3/0.1/0.1，满幅每轮5 N·m。与坡面筛选的30秒、Ki=0.3实验分开，不混用结果。

Python从相同碰撞几何读取坡形，自SDF的x=2 m起步，每1 ms更新坡角并复用原VehicleModel积分；动作仍每20 ms更新，网络冻结。它不模拟车身俯仰、独立轮速或接触细节。Gazebo独立读取物理速度、姿态及四轮状态。

结果分别保存到`results/sim_to_sim/slope5_flat_box6/`、`slope5_flat_box100/`，按seed分开，当前已有本地测试结果。常规`timeseries.csv`为20 ms控制采样；`wheel_contact.csv`保存已有回调中的1 ms接触及位置，缺失值留空，接触图使用该文件。控制、车辆与插件不变，本次只更新场景路径，没有重新运行实验。命令见COMMANDS.md。10°也保留相同两类SDF，尚未完成双端路线迁移对照。

10°已补齐独立入口`test_box6_slope10.sh`、`test_box100_slope10.sh`及对应绘图入口，复用相同测试逻辑，只替换场景、标签和结果目录；目标仍为3 m/s，不是10 m/s。结果分别保存到`results/sim_to_sim/slope10_flat_box6/`、`slope10_flat_box100/`，每条命令依次运行三个seed。新增入口尚未运行仿真。

## 分段摩擦迁移：低摩擦起步

基于原`scenes/mixed_friction/mixed_friction.sdf`生成临时运行副本，只交换两区mu、mu2与对应显示颜色：前50米为0.2，后50米为0.8，车轮仍为0.8；源SDF不变。采用低摩擦起步，让加速阶段更容易出现牵引限制。沿用原车、3 m/s、零初速、20秒、20 ms控制周期和训练seed 12/13/14，每组独立比较PI、PID、Original SAC与Full-Random SAC，网络冻结。现有S3固定驱动/制动结果已确认两档路面参数影响牵引响应，见[mixed_friction_report.md](mixed_friction_report.md)。

Python从SDF的x=2米起步，每1 ms按自身车身位置切换牵引上限；两档牵引系数在新YAML中按运行路面顺序显式配置为0.2、0.8。这是与SDF同数值的名义近似，未经等效标定；不模拟前后轴跨界期间的分区接触、独立轮速或空转能量。Gazebo速度与轮速均从插件物理状态读取，不用Python计算值代替。

结果在`results/sim_to_sim/mixed_friction_low_high/SAC_seed12_test/`等目录，之前高→低结果留在`mixed_friction/`，不覆盖。每个控制器保存原始CSV、指标、接口检查及日志；日志额外记录临时场景完整XML和校验值，便于重建实际运行场景。`timeseries.csv`记录车身位置对应的路面mu和四轮`rω−v`，采样20 ms；`wheel_contact.csv`保存1 ms原始接触。`friction_entries.json`记录按物理位姿和轴距估计、20 ms样本插值得到的前后轴心过界时刻，不视为接触斑精确过界时间。

每个控制器的`curves.png`包含速度、动作、俯仰、轮速差、接触五行，前后轴进入高摩擦区用垂直线标注；每个seed另有速度/动作`comparison.png`和Python/Gazebo误差`summary.png`。

三个seed的已有结果均完成20秒、1000次控制，按原始CSV重算RMSE与保存指标一致。下表SAC为三个训练seed的均值±样本标准差，PI/PID为确定性基线结果，不将重复运行视为独立训练样本。

| 控制器 | Python RMSE/(m/s) | Gazebo RMSE/(m/s) | Gazebo末速度绝对误差/(m/s) |
|---|---:|---:|---:|
| PI | 0.4935 | 0.4873 | 0.0395 |
| PID | 0.4972 | 0.4851 | 0.0444 |
| Original SAC | 0.4754 ± 0.0003 | 0.5304 ± 0.0030 | 0.0342 |
| Full-Random SAC | 0.4771 ± 0.0034 | 0.5376 ± 0.0162 | 0.0482 |

主要失配出现在低摩擦起步，三组SAC的Gazebo RMSE均高于各自Python结果，末速度误差则基本一致，所有控制器末速均在3 m/s的±5%内。以seed 13为例，Original/Full-Random的速度峰值由Python的3.040/3.048升至Gazebo的4.412/4.443 m/s，±5%稳定时间由1.46秒延长到3.22秒。Original在2秒已输出−0.951制动动作、插件施加约−4.75 N·m，但前后轮仍有约32.39/19.20 m/s的正轮速差，车身尚在加速。

上述现象支持“简化模型未描述独立轮速及空转储能，导致瞬态响应失配”的诊断，尚未分离名义牵引系数近似等其他因素。Full-Random只随机化原模型参数，没有补齐该动力学机制；其三个seed平均RMSE未改善，不能仅凭末速接近目标宣称迁移良好。样本仅三个seed，不作普遍优劣结论。进入高摩擦区约在16秒，此时已接近匀速，不能将起步差异归因于过界，也不能用过界扰动小证明低摩擦鲁棒性。

可复核案例：[seed 13曲线](../results/sim_to_sim/mixed_friction_low_high/SAC_seed13_test/original_sac/curves.png)、[原始CSV](../results/sim_to_sim/mixed_friction_low_high/SAC_seed13_test/original_sac/timeseries.csv)、[指标](../results/sim_to_sim/mixed_friction_low_high/SAC_seed13_test/model_metrics.csv)及[版本与参数日志](../results/sim_to_sim/mixed_friction_low_high/SAC_seed13_test/run.log)。本次仅核对已有数据并补充报告，未重新运行实验或修改控制程序。

后续独立轮速模型复测已完成，保留上述旧模型结果作为对照。Original/Full-Random SAC的两平台速度曲线差异RMSE由0.2328/0.2351降至0.0067/0.0071 m/s，SAC超调仍存在；模型假设、验证及结果见[独立轮速模型](#独立轮速模型)。

## 独立轮速模型

本版本用于检查原一维模型缺少车轮转动状态的影响，独立保存，不替换原有实验入口。没有使用Gazebo的峰值速度、过界时刻或前后轮打滑结果来拟合参数。

### 方程与假设

状态为车身纵向位置、速度和四轮角速度，顺序fl、fr、rl、rr。质量、轮径、轮惯量、扭矩上限、制动平滑参数及时间步长沿用原车，见`configs/sim_to_sim/wheel_vehicle.yaml`。轴距0.70 m、车身质心高度0.30 m、车身质心位于两轴中间，均取原车SDF；加上四轮质量后，整车重心距后轴0.35 m、距路面0.275 m。

\[
m\dot v=\sum_i F_{x,i}-mg\sin\alpha-F_r-F_d,
\qquad
I\dot\omega_i=\tau_d-\tau_b\tanh(\omega_i/\epsilon)-rF_{x,i}.
\]

显式计算车轮转动后，平动质量只用整车24 kg，不再额外叠加轮惯量折算的质量。默认滚阻、风阻仍为0；非零阻力若启用，按整车重心处的集中阻力处理。单一μ同时用于黏着和滑动，满足`|F_x,i|≤μN_i`。

前后轴法向载荷每1 ms由竖向及俯仰力矩平衡求解，左右轮均分各自轴载荷。设重心到前、后轴的距离为`lf、lr`，重心高度为`h`，轴距`L=lf+lr`，每轮净驱动/制动力矩为`τ_i`：

\[
N_f+N_r=mg\cos\alpha,
\qquad
l_rN_r-l_fN_f-h\sum F_{x,i}=\sum I\dot\omega_i.
\]

代入车轮转动方程得到：

\[
N_f=\frac{l_rmg\cos\alpha-(h-r)\sum F_{x,i}-\sum\tau_i}{L},
\qquad N_r=mg\cos\alpha-N_f.
\]

车轮自转角动量的变化因此已计入；不只套用`mah/L`。法向力影响摩擦上限，摩擦力又影响法向力，程序在同一物理步联立求解，而非使用上一时刻加速度。车身采用准静态俯仰假设，俯仰角加速度为0；它仍不是带悬架的完整俯仰模型。若约束要求某轴法向力为负，停止并报告适用范围问题，不截成0继续模拟。CSV中的`normal_force_轮名_n`是20 ms控制周期平均值，不是Gazebo实测力。

每个1 ms物理步先计算驱动、制动等外力作用下的自由速度，再联立平动、转动和库仑摩擦约束求接触冲量：未触及摩擦边界时允许纯滚动，滑动时摩擦抵抗接触点相对运动。没有将运行中的轮速直接赋成`v/r`；只有默认初始条件采用纯滚动。接触功率为`ΣF_x,i*(v-rω_i)≤0`，无驱动时接触不能凭空增加总动能。

接触求解采用标量方程二分法，试算速度时同时更新轴载荷和各轮摩擦上限。求解区间受摩擦总上限和轴载荷非负条件约束；精度和最大迭代次数仅是数值参数，写在同一YAML中。速度层摩擦约束的物理依据可参考[Drake干摩擦说明](https://drake.mit.edu/doxygen_cxx/group__friction__model.html)；本实现只处理一维切向接触，未调用Drake，也不等同于Gazebo的三维接触求解器。

### 环境接口

`src/sim_to_sim/wheel_model.py`负责受力、接触冲量和积分；`wheel_env.py`继承原速度环境，只替换车辆模型。动作仍为[-1,1]、正驱动负制动，控制周期20 ms；给定相同实验配置时，奖励、目标速度和终止规则复用原逻辑。

观测暂时保持`[v, v_ref, v_ref-v, previous_action]`，四轮轮速、轮速差、平均接触力及总动能放在`info`中。旧SAC输入维度兼容，但轮速对策略不可见；新物理状态下不能据此宣称这四维观测仍是完整的马尔可夫状态。此处不重新训练控制器。

### 验证状态与边界

保留四项载荷验证和低→高摩擦迁移对照；早期九项探索测试及能量图已清理。尚未与Gazebo法向接触力直接对照。

随后仅按四项标准新增精简入口：`bash scripts/sim_to_sim/check_wheel_loads.sh`，条件见`configs/sim_to_sim/check_wheel_loads.yaml`。检查平地静态轴荷、正向驱动前轴减载、前进行驶制动时前轴增载，以及所有记录状态的`N_f+N_r=mg*cos(alpha)`；第四项另检查0°、5°、10°恒定坡角。驱动从静止开始，制动从3 m/s纯滚动开始，默认每轮1 N·m、各1秒，其他参数保持一致。比较容差仅用于浮点数核对。

结果保存到`results/sim_to_sim/wheel_vehicle/load_validation/时间戳/`，含原始`timeseries.csv`、四项判定`checks.json`及记录参数、版本和校验值的`run.log`。`20261226_121644_186794`四项全部通过，总轴荷最大残差约`5.68e-14 N`。CSV中的轴荷为20 ms控制周期平均值。

单独绘图：`bash scripts/sim_to_sim/plot_wheel_loads.sh`，默认读取最新结果，也可在末尾指定结果目录。静止、驱动、制动三张图分别为前后轴荷和车身加速度两行；第四张上方对比0°、5°、10°的总轴荷与`mg*cos(alpha)`，下方显示全部工况在各时刻的最大绝对平衡误差。四张PNG直接保存在对应结果目录，不修改原始数据。

修改前的均分载荷模型版本备份仍保留在`/tmp/offroad-wheel-uniform-20261226_114721.tar.gz`。

本模型假定四轮持续接触，计算前后轴载荷转移，左右轮对称；没有独立的车身俯仰/竖向运动、悬架、轮胎变形或轮胎土壤模型。它允许相同扭矩、μ下前后轮因法向载荷不同而产生不同响应，但不预设哪一轴打滑。接触系数仍是名义参数，未标定为真实轮胎—土壤附着系数。

### 低→高摩擦迁移复测

新入口为`bash scripts/sim_to_sim/test_wheel_mixed_friction.sh --gui`，绘图为`bash scripts/sim_to_sim/plot_wheel_mixed_friction.sh`，配置为`configs/sim_to_sim/wheel_mixed_friction.yaml`。沿用3 m/s、零初速、20秒、三个训练seed及原PI/PID和冻结SAC；Gazebo车辆、插件与运行路面保持原设置。原测试入口和历史结果保留，新结果单独写入`results/sim_to_sim/wheel_vehicle/mixed_friction_low_high/SAC_seedXX_test/`。

Python每1 ms按前、后轮轴心世界X分别查询0.2/0.8名义系数，接缝处允许前后轴属于不同分区。车轮轮速与法向载荷由模型求解，不从Gazebo曲线取值。位置参考为车身质心，忽略俯仰造成的轴心X偏移及接触斑宽度；默认四轮持续接触，不能用此模型验证离地。CSV额外保存四轮角速度、轮速差、法向力、接触力及分区系数，法向力和接触力为控制周期平均值，分区系数为周期末值。

每个控制器保留原五行`curves.png`，另外用四行`wheel_slip.png`逐轮对照Python与Gazebo的`rω−v`；不画能量。每个seed仍有控制器对比图与RMSE/末速度误差汇总图。

三个seed均完成20秒、1000次控制，原始CSV重算指标一致。新旧对照的网络、任务配置、运行SDF及Gazebo车辆与插件校验值相同；Gazebo速度记录一致，仅Python动力学不同。下表为两平台速度曲线之间的RMSE，区别于对目标3 m/s的跟踪RMSE；SAC取三个训练seed均值，PI/PID为确定性基线。

| 控制器 | 旧模型差异/(m/s) | 新模型差异/(m/s) |
|---|---:|---:|
| PI | 0.1054 | 0.0146 |
| PID | 0.0841 | 0.0130 |
| Original SAC | 0.2328 | 0.0067 |
| Full-Random SAC | 0.2351 | 0.0071 |

以seed 13 Original SAC为例，速度峰值由旧Python的3.040变为新Python的4.349 m/s，Gazebo为4.412 m/s；四轮空转及制动过程也更接近。PID主要残差位于1～3秒打滑恢复阶段，最大速度差约0.085 m/s，最终差约0.000061 m/s。轮速差异与简化接触假设是可能因素，未用实测法向力进一步分解原因。

结论：补充四轮转动和载荷转移后，该工况主要瞬态失配显著缩小，SAC的大超调仍存在，模型一致性改善不代表控制性能改善。Gazebo原始接触0仅出现在启动最初23～24 ms，之后均为1；不据此验证Python模型的离地行为。结果支持本工况的模型补充验证，不推广为所有道路上的等效性。

目录整理后，独立轮速模型、配置、脚本和结果统一归入跨仿真阶段。历史日志中的旧路径和源码校验值保留原样，记录整理前的运行版本；原始CSV、图片和日志未改写。
