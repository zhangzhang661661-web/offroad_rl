# 一维车辆模型与速度控制环境

模型在 `src/simple_vehicle/model.py`，本阶段参数集中在 `configs/simple_vehicle/`，按用途分开：

```text
configs/simple_vehicle/
├── vehicle.yaml       # 车辆、扭矩、阻力、牵引上限和物理步长
├── environment.yaml   # 目标、初速、时长、奖励、seed和评价标准
├── pi_loop.yaml       # PI控制参数
├── pid_loop.yaml      # PID控制参数
├── sac.yaml           # SAC训练参数与测试模型选择
└── checks.yaml        # 物理与接口验证工况
```

原 `configs/simple_vehicle.yaml` 已拆分并移除，数值保持不变。
运动模型负责受力与速度、位置的积分计算；`src/simple_vehicle/env.py` 在此基础上封装Gymnasium控制环境。PI/PID基线及独立SAC训练、测试入口已建立。

一维模型及后续强化学习统一使用Conda环境 `offroad_rl`。已安装Gymnasium 1.4.0、PyYAML 6.0.5、Stable-Baselines3 2.9.2和PyTorch 2.16.0+cpu，版本记录在根目录 `environment.yml`。PyTorch使用官方CPU安装包并已校验SHA256；不含CUDA运行库。依赖和环境兼容检查通过；早期SAC预算对照结果作为历史记录保留；当前新奖励50000步组的10个seed均满足目标±2%和±5%的末段误差带。原Gazebo实验继续使用 `/usr/bin/python3`。基础安装方式参考 [SB3官方说明](https://stable-baselines3.readthedocs.io/en/master/guide/install.html)。

- 原车整车质量24 kg，车轮半径0.15 m，四轮每轮驱动/制动限幅5 N·m。
- 单轮转轴惯量0.01125 kg·m²。未触及牵引上限的纯滚动等效质量为26 kg。
- 动作范围−1至1；正动作按比例映射每轮驱动，负动作映射每轮制动，不作为倒车驱动。
- 制动采用原插件的 `tanh(omega/0.5)` 平滑形式，但本模型用 `omega≈v/r`，没有独立轮速状态，也没有静态驻车锁止。
- 物理步长0.001 s，动作保持周期0.02 s。滚动阻力系数及空气阻力合并系数默认均为0，因此默认平地零动作时保持当前速度。

计算过程：先用四轮扭矩、坡道阻力及两项运动阻力，结合等效质量求纯滚动加速度；再由 `F=ma+mg*sin(坡角)+滚动阻力+空气阻力` 求所需驱动接触力，将其限制在 `±traction_coefficient*mg*cos(坡角)`，最后用受力积分更新车速。速度由计算得到，不按目标速度强制赋值。

滚动阻力为 `Cr*mg*cos(坡角)*tanh(v/v0)`，其中 `Cr` 对应配置的 `rolling_resistance_coefficient`，`v0` 对应 `rolling_speed_regularization_m_s`。用低速平滑方式处理方向切换，静止时没有驻车锁止。空气阻力为 `k*v*|v|`，`k=0.5*rho*Cd*A` 对应配置的 `air_drag_factor_kg_per_m`，可直接填写合并参数，无需分别指定密度、风阻系数和面积。前进或后退时阻力都反对运动方向。

默认将Cr和k设为0，是为了保留原Gazebo实验未加入额外阻力的条件，不是老师要求忽略阻力。验证中的Cr=0.01、k=0.5 kg/m仅用于检查计算方向和减速效果，未经过实车或Gazebo标定，不能作为原车的阻力参数。

这个牵引力上限是简化模型假设，不是实测轮胎附着系数。牵引受限标志仅说明计算触及该上限，不能解释为测得真实打滑；模型没有车轮接触、载荷转移或轮胎储能释放。尤其在打滑和恢复接触阶段，不保证与Gazebo逐时刻一致。

运行基础验证：

```bash
bash scripts/simple_vehicle/check_physics.sh
```

验证包括原8个工况，以及滚动阻力、空气阻力各自的前进和后退滑行，共12个工况。高、低牵引对照仅改变牵引上限参数；质量对照仅改变车身质量；每个阻力工况只启用一种阻力。每次输出到 `results/simple_vehicle/validation/时间戳/`，保存各工况CSV、配置、Python版本、seed、源码校验值、检查摘要与日志。CSV记录两项阻力的有符号数值，从第一控制步结束时开始记录，初始条件见配置。当前没有随机采样，seed只作记录。

这些是Python模型自身的基础物理检查，不替代Gazebo验证，也不表示已完成环境迁移。

## 统一控制接口

当前为平地、固定牵引参数0.8、零初速、目标3 m/s，回合时长20 s。`environment.yaml` 保存目标、初速、时长、奖励权重、seed和评价标准；底层运动参数在 `vehicle.yaml`，验证工况在 `checks.yaml`。

```python
from src.simple_vehicle.env import SpeedControlEnv

env = SpeedControlEnv()
observation, info = env.reset(seed=42)
observation, reward, terminated, truncated, info = env.step([0.4])
env.close()
```

观测是4维float32数组，顺序固定为 `[实际速度, 目标速度, 目标减实际速度, 上一次动作]`。动作是形状为 `(1,)` 的数组，范围为−1至1；例如 `[0.4]` 对应每轮驱动2 N·m，`[-0.4]` 对应每轮制动2 N·m。不接受越界、非有限值或错误形状的动作。

每步保持动作0.02 s，再返回积分后的状态。返回状态中的“上一次动作”是刚执行的动作，供下一次决策使用。奖励根据更新后的速度误差计算：

`reward = -w_v*误差² - w_a*本步动作² - w_delta*(本步动作-前一步动作)²`

默认权重分别为1、0.01、0.05，是尚未训练调优的起点；速度误差单位为m/s，动作无量纲，按每控制步计算，不额外乘dt。各项分别放在 `info` 中，便于检查。达到目标速度不会提前结束持续跟踪任务，20 s时间上限返回 `terminated=False, truncated=True`；结束后必须先重置。

运行接口检查：

```bash
bash scripts/simple_vehicle/check_interface.sh
```

检查包括Gymnasium官方 `check_env`、观测顺序、制动映射、奖励公式、重置、同seed重复性和时间上限。结果在 `results/simple_vehicle/interface/时间戳/`，保存配置、版本、源码校验值、CSV、摘要和日志。这里用固定动作序列测试接口，不是速度跟踪成绩或训练结果。官方检查对未设速度上下界会有提示，保存在日志中；未为消除提示而强行限制物理车速。接口规范参考 [Gymnasium官方教程](https://gymnasium.farama.org/introduction/create_custom_env/)。

## PI/PID速度控制基线

```bash
bash scripts/simple_vehicle/pi_loop.sh
bash scripts/simple_vehicle/pid_loop.sh
```

`src/simple_vehicle/common_tools.py` 集中放置PI/PID控制器、实验运行、数据记录、指标和绘图工具。`pi_loop.py`、`pid_loop.py` 分别调用公共工具，独立运行各自实验。两个Shell脚本自动定位项目根目录，通过 `conda run -n offroad_rl` 使用同一Conda环境，不依赖终端当前所在目录；需要 `conda` 命令可用。

两组使用同一车辆、环境配置和seed，分别从零初速重置。默认平地、目标3 m/s、运行20 s、两项阻力为0。控制器参数分别位于 `pi_loop.yaml` 和 `pid_loop.yaml`：PI为Kp=1.3、Ki=0.3、Kd=0；PID为Kp=1.3、Ki=0.3、Kd=0.1。初始PID增益沿用现有S3设置，PI仅去掉微分项，未自动整定。

公共工具中的 `TorquePI` 和 `TorquePID` 分别计算每轮有符号扭矩，并做条件积分抗饱和。PID首步微分为0，PI不计算微分项。扭矩限幅后，正值除以最大驱动扭矩、负值除以最大制动扭矩，转换为环境动作。负动作调用制动映射，区别于旧Gazebo PID直接发送负驱动扭矩的做法。原Gazebo脚本未改，尚不能直接宣称两者控制行为完全一致。每个回合重置积分及PID历史误差；控制器只读取环境观测中的速度误差。

PI结果位于 `results/simple_vehicle/pi_loop/时间戳/`，PID位于 `results/simple_vehicle/pid_loop/时间戳/`。每次仅保留以下4个文件：

```text
时间戳/
├── timeseries.csv   # 原始数据
├── curves.png       # 实验曲线
├── metrics.json     # 性能指标
└── run.log          # 实际配置、seed、版本、代码校验值和运行记录
```

配置与版本信息统一写入 `run.log`，不再单独保存config、metadata或summary文件。旧PI/PID结果也已按此方式合并，原文保存在日志中，CSV、图片和指标未改。物理、接口检查结果的保存方式维持原样。

图中包含当前控制器的速度与归一化动作；每轮驱动、制动指令在CSV中。`command_time_s` 是指令开始执行的时刻，`time_s` 是执行一个控制周期后的采样时刻。

记录全程RMSE、最大速度误差、峰值和末速度、最后4秒平均绝对误差、动作饱和比例、动作平均绝对变化率、简化牵引受限比例及累计奖励。误差指标按每个控制步结束后的样本计算。当前统一报告最后2秒全部采样点是否满足目标±2%和±5%。相对误差按实际目标逐点计算；目标3 m/s对应±0.06 m/s和±0.15 m/s。目标为0时百分比无定义，相关字段为null，汇总中的percentage_evaluable_count单独记录可评价数量。时间窗和误差带是本项目的评价约定。

默认配置基线结果：[PI结果](../results/simple_vehicle/pi_loop/20261218_122646_629266/)和[PID结果](../results/simple_vehicle/pid_loop/20261218_122723_827061/)。参数拆分后结果保持一致，历史数据按现存记录保留，物理与接口验证数据未清理。

| 控制器 | 全程RMSE | 末速度 | 末段±2% / ±5% |
| --- | --- | --- | --- |
| PI | 0.4025 m/s | 3.0032 m/s | 通过 / 通过 |
| PID | 0.4229 m/s | 3.0032 m/s | 通过 / 通过 |

PID在这组参数下的RMSE略高于PI，不预设PID一定更优。这只是无额外阻力、固定目标的初始基线，不代表变化目标、坡道或牵引受限条件下的性能，也不是SAC结果。后续比较SAC时需使用相同环境、动作映射和评价条件。

## SAC批量实验：训练与测试分开

单模型固定3 m/s训练使用 `configs/simple_vehicle/sac_fixed_3m.yaml`，程序为 `src/simple_vehicle/train_sac_fixed_3m.py`。运行 `bash scripts/simple_vehicle/train_sac_fixed_3m.sh`，使用Conda环境 `offroad_rl`，从头训练seed 11、50000步。目标全程3 m/s，初速0，每回合20秒，控制周期沿用车辆配置0.02秒。奖励权重为0.5、0.01、0.5，SAC参数沿用第5组已验证设置，未重新调参。

模型保存为 `models/sac/fixed_3m/SAC_50000_11.zip`，训练记录保存在 `results/simple_vehicle/sac_fixed_3m/train/SAC_50000_11/`，仅包含 `episodes.monitor.csv` 和 `run.log`。日志保存实际参数、seed、版本、源码和配置校验值。现有模型或结果不覆盖。此程序只训练，不自动测试或绘图，调参历史继续保留在 `sac_tuning/`。

PI/PID/SAC比较先运行 `bash scripts/simple_vehicle/compare_fixed_3m.sh`，再运行 `bash scripts/simple_vehicle/plot_compare_fixed_3m.sh`。比较配置为 `configs/simple_vehicle/compare_fixed_3m.yaml`，其中 `target_speed_m_s` 设置三者共同的测试目标，默认3 m/s；默认使用seed 11训练的50000步模型，测试seed=100。三个控制器各自重置，沿用模型保存的车辆、奖励及动作映射，运行20秒，初速0。修改测试目标不改变模型的训练目标。PI/PID增益分别读取当前 `pi_loop.yaml`、`pid_loop.yaml`，不调参；SAC使用冻结的确定性预测，不训练。

结果固定保存在 `results/simple_vehicle/sac_fixed_3m/comparison/`。各控制器子目录 `pi/`、`pid/`、`sac/` 保存原始 `timeseries.csv`、`metrics.json`，根目录保存三行指标表 `metrics.csv` 和共用 `run.log`。日志记录实际参数、PI/PID增益、模型校验值、训练seed和测试seed。绘图单独读取CSV，在该目录生成 `curves.png`，上图为目标与三者实际速度，下图为保留正负号的归一化动作。评价包括RMSE、超调、稳态误差、动作变化率以及最后2秒全部采样点是否满足目标±2%/±5%。已有结果不覆盖，单个SAC模型的比较不代替之前10个seed的稳定性结果。

固定5 m/s比较使用 `configs/simple_vehicle/compare_fixed_5m.yaml`，仅将共同测试目标改为5 m/s，仍使用3 m/s训练的同一SAC模型，其他条件和PI/PID参数不变。运行 `bash scripts/simple_vehicle/compare_fixed_5m.sh`，再运行 `bash scripts/simple_vehicle/plot_compare_fixed_5m.sh`。结果单独保存到 `results/simple_vehicle/sac_fixed_5m/comparison/`，与 `sac_fixed_3m/` 并列，图和指标格式相同。这组检验已训练策略对新目标速度的表现，不重新训练SAC。

### 固定3 m/s和5 m/s比较结果（2026-12-20核对）

两组均从静止运行20秒，控制周期0.02秒，测试seed=100；SAC为固定3 m/s训练50000步的seed 11模型，冻结后测试。每个控制器各1000条CSV记录，时间、动作范围及结束标志正常；从原始CSV重算的指标与JSON、汇总表一致。训练记录为50个完整回合，共50000步。两组车辆、奖励、PI/PID参数及评价条件一致，仅测试目标速度不同。

| 目标（m/s） | 控制器 | 全程RMSE（m/s） | 超调（m/s） | 最后4秒平均绝对相对误差 | 最后2秒±2% / ±5% |
| --- | --- | --- | --- | --- | --- |
| 3 | PI | 0.4025 | 0.3162 | 0.204% | 通过 / 通过 |
| 3 | PID | 0.4229 | 0.3383 | 0.211% | 通过 / 通过 |
| 3 | SAC | 0.2936 | 0.0630 | 1.629% | 通过 / 通过 |
| 5 | PI | 0.6947 | 0.3972 | 0.165% | 通过 / 通过 |
| 5 | PID | 0.7169 | 0.4723 | 0.186% | 通过 / 通过 |
| 5 | SAC | 0.6366 | 0.1170 | 2.112% | 未通过 / 通过 |

SAC达到目标90%的时间在两组中分别为0.56秒、0.90秒，响应更快、超调更小，全程RMSE更低；PI/PID的稳态精度更高。SAC末速度分别为3.0489和5.1056 m/s，5 m/s末段最大相对误差2.112%，未满足±2%，因此不能称三者在所有指标上均达标。3 m/s下SAC的平均绝对动作变化率也高于PI/PID，不能只凭曲线平滑就认定控制输入更平缓。

本轮是单个SAC、固定初始条件、零滚阻和零空气阻力下的简化模型对照，不代表多训练seed结论或Gazebo迁移结果。原始数据和曲线见 [3 m/s结果](../results/simple_vehicle/sac_fixed_3m/comparison/) 与 [5 m/s结果](../results/simple_vehicle/sac_fixed_5m/comparison/)。下一步保持现有模型及控制参数，先测试加速和减速阶跃，再测试分段目标；记录逐段误差及动作，检查目标变化后的响应能力。

```bash
bash scripts/simple_vehicle/sac_tuning/original_reward_1/train.sh
bash scripts/simple_vehicle/sac_tuning/original_reward_1/plot_training.sh
```

这些命令自动使用Conda环境 `offroad_rl`。配置在 `configs/simple_vehicle/sac_tuning/original_reward_1/sac.yaml`，不改车辆、PI/PID或共用奖励参数。当前奖励权重保持为2、0.01、2；新批量结果不能与旧奖励下的历史试跑混作单因素对照。

训练与训练曲线绘图分开：`train_sac.py` 只保存模型、回合CSV和日志；`plot_sac_training.py` 按配置清单读取已有的 `episodes.monitor.csv`，累计回合步数作为横轴、回合总奖励作为纵轴，在各训练结果目录生成 `learning_curve.png`。可直接绘制已经完成的训练记录，无需重训；重复绘图只替换同名PNG，不修改模型、CSV和日志。测试程序的绘图暂保持原样。

批量训练分两类：

- `fixed_3m`：目标全程3 m/s。
- `random_segments`：每回合1000步，四段各250步，目标0、1、2、3 m/s各出现一次，每次重置时随机排列。默认控制周期0.02 s，对应每回合20 s、每段5 s。每段值恒定，控制器只看到当前目标。

两类各用训练seed 1～10；每类、每个seed连续训练到50000步，在10000、20000、50000步分别保存。因此是20条独立训练轨迹、60个预算模型，同一种子下的三个预算是配对检查点，不是三个独立seed。后两段调用 `learn(reset_num_timesteps=False)` 保留经验池、优化器和当前环境状态，只补足到下一预算，不重新预热。没有参数扫描或自动调整其他超参数。

模型与结果目录示例：

```text
src/simple_vehicle/sac_tuning/实验组/          # Python程序
configs/simple_vehicle/sac_tuning/实验组/      # 配置
scripts/simple_vehicle/sac_tuning/实验组/      # 启动脚本
models/sac/sac_tuning/实验组/                   # 模型
results/simple_vehicle/sac_tuning/实验组/     # CSV、日志、指标和图片
```

这里的 `models/sac` 是新策略目录，原车辆模型仍在 `models/four_wheel`。旧试跑模型和数据保持原位置，不移动、不删除。每个训练预算目录保存截至该预算的回合记录和曲线；训练CSV额外记录每回合的目标顺序。模型本身仍附带车辆、任务、奖励、SAC配置、工况名和实际训练步数，供独立测试核对。

固定速度的30个模型已完成一轮评价，变速模型尚未评价。当前 `test_sac.py` 仍是旧版单模型程序，读取 `testing.model_path` 并查找旧目录，与现有配置及批量目录不兼容，暂不运行。固定速度模型使用下方新增的 `compare_sac.py` 评价；变速评价暂未整理。评价应冻结网络，保持车辆、初始条件和目标一致，保存逐步CSV及指标，不继续训练。本轮固定速度评价使用测试seed=100。

### SAC调参记录按训练先后整理

程序、配置、Shell脚本、模型和结果均放入各自的 `sac_tuning/`，采用相同的实验组目录名。共用的车辆模型、环境、PI/PID及 `common_tools.py` 仍在原位。目录编号表示实验先后，与训练seed和训练步数无关。

| 编号与目录 | 目的 | 奖励权重（速度/动作/动作变化） | 训练seed |
| --- | --- | --- | --- |
| original_reward_1 | 原奖励与训练步数对照 | 2.0 / 0.01 / 2.0 | 1～10 |
| speed_weight_trial_2 | 减小速度误差权重的小规模验证 | 0.5 / 0.01 / 2.0 | 3、4、8 |
| speed_weight_full_3 | 同一权重扩展到10个seed | 0.5 / 0.01 / 2.0 | 1～10 |
| action_weight_trial_4 | 减小动作变化惩罚的小规模验证 | 0.5 / 0.01 / 0.5 | 1、4、9 |
| action_weight_full_5 | 同一权重扩展到10个seed | 0.5 / 0.01 / 0.5 | 1～10 |

所有实验保留10000、20000、50000步检查点，同seed的三个训练步数为配对检查点。第1组同时保留原先的随机分段目标训练模型和CSV，位于该组的 `random_segments/` 分类中，不计入固定3 m/s对比。第3组复用第2组的已完成seed，第5组复用第4组的已完成seed；复用前核对模型、参数和完整回合记录，复制到新组，不重新训练这些seed。其余seed从头训练。已有完整结果跳过，不完整或配置冲突则报错，不覆盖数据。

当前选用 `models/sac/sac_tuning/action_weight_full_5/50000/` 的10个模型作为后续对比组。该组最后2秒在目标±2%和±5%下均为10/10，最后4秒平均绝对相对误差约0.46%。其余模型和历史数据继续保留。

最后一组的命令如下，训练、测试和绘图分别运行。

```bash
bash scripts/simple_vehicle/sac_tuning/action_weight_full_5/train.sh
bash scripts/simple_vehicle/sac_tuning/action_weight_full_5/test.sh
bash scripts/simple_vehicle/sac_tuning/action_weight_full_5/plot.sh
```

结果放在 `results/simple_vehicle/sac_tuning/action_weight_full_5/`，其中 `train/预算/SAC_预算_seed/` 保存训练CSV、日志及奖励曲线，`test/` 保存测试CSV、指标、日志和汇总图，`test/compare/` 保存逐seed对比图。最后四组均采用这种固定目录结构。第1组保留原有结构，训练数据在 `train/工况/预算/`，固定速度评价在 `test/fixed_3m/时间戳/`。全部运行命令见项目根目录 `COMMANDS.md`。

PI/PID及SAC评价统一报告目标±2%和±5%，要求最后2秒全部采样点满足。最后4秒计算平均绝对相对误差，汇总表还保存模型间样本标准差。零目标速度的相对误差不适用，相关字段为null。累计奖励因权重不同不可直接比较。

此次整理只移动文件并修正当前路径。模型权重、原始CSV、指标数值、图片及历史日志保持整理前原样。历史日志和模型内部保存的原文件路径、源码校验值保留原文，用于追溯当时的实验。它们不代表当前目录位置。此前已完成的百分比指标重算继续保留。

第1组的预算评价与绘图命令如下。

```bash
bash scripts/simple_vehicle/sac_tuning/original_reward_1/test.sh
bash scripts/simple_vehicle/sac_tuning/original_reward_1/plot.sh
```

评价与绘图是两个程序。配置在 `configs/simple_vehicle/sac_tuning/original_reward_1/sac_comparison.yaml`：10000、20000、50000步，每组训练seed 1～10，共30个模型；测试seed=100，从静止开始运行20秒，目标全程3 m/s。车辆、奖励与动作映射读取模型保存的配置，三组不一致则停止。本轮不运行PI/PID，不改模型，不继续训练；已有一轮30模型的评价结果。

结果目录：

```text
results/simple_vehicle/sac_tuning/original_reward_1/test/fixed_3m/时间戳/
├── run.log
├── model_metrics.csv       # 30个模型分别计算的指标
├── budget_summary.csv      # 每种预算的均值、样本标准差和末段达标数量
├── curves.png              # 上图平均速度，下图平均绝对动作
├── actions_by_seed.png     # 3×1：每种训练预算下十个seed的原始动作
└── 10000/、20000/、50000/
    └── SAC_预算_seed/
        ├── timeseries.csv
        ├── metrics.json
        └── run.log
```

汇总五项指标：速度RMSE、最后4秒平均绝对速度误差、速度超调量（m/s）、平均绝对动作、平均绝对动作变化率。末段误差带分别报告目标±2%和±5%，要求最后2秒全部采样点满足；同时保留各模型的饱和比例等共用指标。动作变化率按相邻动作之差除以控制周期计算，首步以前一动作0为基准。平均绝对动作表示指令大小，不等于实际能耗。先逐个模型计算指标，再跨训练seed汇总，不从平均速度或动作曲线计算成绩。

绘图默认读取最新一份完整评价结果，也可在命令末尾填写结果目录。`curves.png` 采用与原PI/PID相同的上下两幅线图布局：上图为目标速度和三种预算的平均速度，下图为三种预算的平均绝对动作。横轴时间单位s，速度单位m/s，归一化动作无量纲。动作先逐模型取绝对值，再跨seed平均。只保留曲线、坐标、图例和网格，不显示阴影或脚注。

模型间标准差保留在 `budget_summary.csv` 和结果说明中，按每个模型单独计算的指标跨seed统计（ddof=1）。平均曲线不能代替这些统计，也不能代表某个模型实际执行的动作。绝对动作不能区分驱动、制动，判断振荡仍需查看原始带符号动作和动作变化率。绘图只读取已有CSV并生成 `curves.png`，不运行环境。

本轮结果说明见 [comparison_report.md](../results/simple_vehicle/sac_tuning/original_reward_1/test/fixed_3m/20261219_122603_602144/comparison_report.md)。

同一绘图命令还生成 `actions_by_seed.png`：从上到下为10000、20000、50000步，每个子图显示该预算下十个seed的原始动作。横轴时间（s），纵轴为无量纲动作，范围[-1,1]；正值驱动、负值制动，不取绝对值、不求平均。

先根据三组统计结果决定预算；本程序不自动宣布最优或挑选最好seed。后续可从选中预算中挑RMSE接近该组中位数的代表模型，与PI/PID展示对比，并保留完整统计依据。本轮数据用于预算选择，不能再当成完全独立的最终验证。

分段边界的约定：第1～250次动作使用第一个目标，第251次动作开始使用第二个。每次先按刚执行动作对应的目标计算奖励，再返回含下一目标的观测；曲线按指令开始时间绘制目标阶跃。指标仍由 `common_tools.py` 计算，不因目标切换而忽略误差。最后2秒的容差仅评价最后一段，不能替代整条分段曲线的RMSE。

训练脚本会提前检查同名路径，已存在则停止，不覆盖历史结果。若想只训练部分工况或seed，可先修改 `sac.yaml` 中的清单。中断训练会保留已完成模型及部分记录；当前未实现自动断点续训，重新运行前需自行移走对应旧文件或调整清单，不会自动删除。

本批训练已经完成：两类目标×三个预算，共6组，每组10个训练seed，共60个模型。已核对模型文件、预算、seed和训练记录完整性；固定速度组已有评价，早期奖励组三种预算的±2%达标数量为3/10、2/10、3/10，±5%为4/10、4/10、5/10，尚不能认为训练稳定，变速组尚未评价。变速训练模型和记录暂时保留，后续可能舍弃；先评价固定3 m/s组，再决定后续使用的预算和训练任务。算法接口参考 [SAC官方说明](https://stable-baselines3.readthedocs.io/en/master/modules/sac.html)。

## 旧版试跑记录（原奖励与旧目录）

以下表格保留当时±0.05 m/s判据的历史记录，不代表现行评价规则。

首次10,000步试跑：[训练结果](../results/simple_vehicle/sac_tuning/original_reward_1/train/20261218_215645_958095/)、[独立测试曲线](../results/simple_vehicle/sac_tuning/original_reward_1/legacy_test/20261218_215735_568738/curves.png)及[测试指标](../results/simple_vehicle/sac_tuning/original_reward_1/legacy_test/20261218_215735_568738/metrics.json)。车辆、目标、初速、周期及评价容差与上述PI/PID一致。

| 控制器 | 全程RMSE | 末速度 | 最后2秒误差均不超过0.05 m/s |
| --- | --- | --- | --- |
| PI | 0.4025 m/s | 3.0032 m/s | 是 |
| PID | 0.4229 m/s | 3.0032 m/s | 是 |
| SAC（10,000步试跑） | 0.2974 m/s | 2.9370 m/s | 否 |
| SAC（50,000步） | 0.3142 m/s | 3.1985 m/s | 否 |

10,000步SAC的全程RMSE较低，但末段跟踪不满足容差，不能据此宣称优于PI/PID或已收敛。当前只完成固定目标、单个训练seed的预算对照，没有调参或进行泛化实验。

50,000步对照：[训练结果](../results/simple_vehicle/sac_tuning/original_reward_1/train/20261218_222123_121628/)、[测试曲线](../results/simple_vehicle/sac_tuning/original_reward_1/legacy_test/20261218_222502_551178/curves.png)、[指标](../results/simple_vehicle/sac_tuning/original_reward_1/legacy_test/20261218_222502_551178/metrics.json)。使用相同seed从头训练，仅改变训练步数；前10个回合的奖励和长度与10,000步试跑一致。延长训练后RMSE和末段误差没有改善，仍未达标，因此未再增加训练步数，也未调整奖励、网络或其他超参数。
