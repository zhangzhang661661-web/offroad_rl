# 越野四轮车辆纵向控制

**项目指导书：[Offroad RL 学生指导书](reports/Offroad_RL_Student_Guide.md)**

**研究报告：[PDF](reports/study_report.pdf) · [Word](reports/study_report.docx)**

**复现入口：[常用命令](COMMANDS.md) · [交付清单](reports/DELIVERY.md) · [MIT许可证](LICENSE)**

基于 Gazebo Harmonic、Python 和 Stable-Baselines3，研究质量、坡度和接触条件变化对车辆速度控制的影响。包含车辆物理验证、PI/PID基线、SAC训练、动力学失配、随机化训练与跨仿真对照。

## 演示视频

https://github.com/user-attachments/assets/812b8648-02c4-4433-90a7-bb5e0dc84b52

视频使用冻结的 Full-Random SAC，展示平地、平地—5°坡道—坡顶平地，以及0.5/1.0/1.5倍整车质量对照。

## 1. 运行环境

本机已验证的主要版本如下，其他操作系统及版本组合尚未验证。

| 主要依赖 | 已验证版本 | 许可证 |
| --- | --- | --- |
| Python（Conda / 系统） | 3.12.16 / 3.12.3 | [PSF](https://docs.python.org/3/license.html) |
| Gazebo Sim | 8.15.0（Harmonic） | [Apache-2.0](https://github.com/gazebosim/gz-sim/blob/gz-sim8/LICENSE) |
| DART | 6.13.2 | [BSD-2-Clause，部分组件另有许可](https://github.com/dartsim/dart/blob/main/LICENSE) |
| PyTorch（CPU） | 2.16.0+cpu | [BSD-3-Clause及所含第三方组件许可](https://github.com/pytorch/pytorch/blob/main/LICENSE) |
| Stable-Baselines3 | 2.9.2 | [MIT](https://github.com/DLR-RM/stable-baselines3/blob/master/LICENSE) |
| Gymnasium | 1.4.0 | [MIT](https://github.com/Farama-Foundation/Gymnasium/blob/main/LICENSE) |
| NumPy | 2.5.4 | [BSD-3-Clause及所含第三方组件许可](https://github.com/numpy/numpy/blob/main/LICENSE.txt) |
| Matplotlib | 3.11.2 | [Matplotlib许可协议](https://matplotlib.org/stable/project/license.html) |
| PyYAML | 6.0.5 | [MIT](https://github.com/yaml/pyyaml/blob/main/LICENSE) |
| Pillow | 13.0.0 | [MIT-CMU](https://github.com/python-pillow/Pillow/blob/main/LICENSE) |

验证平台为Ubuntu 24.04 LTS、x86_64；G++ 13.3.0、C++17、CMake 3.28.3。Gazebo通信组件为gz-transport 13.6.0、gz-msgs 10.4.0、gz-physics 7.9.0。系统Python使用APT安装的NumPy 1.26.4、Matplotlib 3.6.3、PyYAML 6.0.1及Protobuf 4.21.12，与Conda环境分开。

Gazebo纵向控制与车辆验证脚本使用 `/usr/bin/python3`；一维模型、训练及跨仿真脚本使用名为 `offroad_rl` 的Conda环境。跨仿真程序会加载系统Gazebo Python绑定。当前CMake要求 `gz-sim8 >= 8.15`。

## 2. 安装

### 获取项目

```bash
sudo apt-get update
sudo apt-get install -y git
git clone https://github.com/zhangzhang661661-web/offroad_rl.git
cd offroad_rl
```

以下命令均在项目根目录执行。已经安装的组件可跳过对应步骤。

### Gazebo与系统依赖

Ubuntu 24.04上按 [Gazebo官方安装说明](https://gazebosim.org/docs/harmonic/install_ubuntu/) 添加软件源：

```bash
sudo apt-get update
sudo apt-get install -y curl lsb-release gnupg build-essential cmake pkg-config
sudo curl https://packages.osrfoundation.org/gazebo.gpg \
  --output /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" | sudo tee /etc/apt/sources.list.d/gazebo-stable.list > /dev/null
sudo apt-get update
sudo apt-get install -y gz-harmonic libgz-sim8-dev libgz-plugin2-dev \
  libgz-transport13-dev python3-gz-transport13 python3-gz-msgs10 \
  python3-gz-math7 python3-numpy python3-matplotlib python3-yaml python3-protobuf
```

APT安装软件源当前的Harmonic 8.x版本，本项目历史实验使用8.15.0；新安装可能得到较新的8.x版本。先记录下面的版本输出，再进行物理测试。

检查版本和系统Python绑定：

```bash
gz sim --versions
/usr/bin/python3 -c "from gz.transport13 import Node; from gz.msgs10.double_pb2 import Double; print('Gazebo Python OK')"
```

### Python训练环境

先安装 [Conda](https://docs.conda.io/projects/conda/en/stable/user-guide/install/linux.html)，再创建项目环境。这里使用CPU版PyTorch，无需安装CUDA。

```bash
conda create -n offroad_rl python=3.12 pip -y
conda activate offroad_rl
python -m pip install torch==2.16.0 --index-url https://download.pytorch.org/whl/cpu
python -m pip install -r requirements.txt
python -m pip check
python -c "import torch, gymnasium, stable_baselines3; print(torch.__version__, gymnasium.__version__, stable_baselines3.__version__)"
```

以上主要依赖版本取自已运行环境；安装方式参考 [PyTorch](https://pytorch.org/get-started/locally/) 和 [Stable-Baselines3](https://stable-baselines3.readthedocs.io/en/master/guide/install.html) 官方说明。已有 `offroad_rl` 环境且可运行时，无需重新安装。

## 3. 最小运行流程

仓库附带历史结果，固定目录的测试会拒绝覆盖。建议在新克隆的副本中复跑，先执行 `mv results results_history` 完整保留原数据；之后的测试会生成新的 `results/`。不要在已有同名备份时重复执行该命令。只查看历史曲线时无需移动数据，直接运行绘图入口。

### 编译与车辆验证

```bash
bash scripts/vehicle_validation/build.sh
/usr/bin/python3 src/vehicle_validation/test_vehicle.py rest --gui
```

编译生成 `build/libFourWheelSystem.so`。静置验证会自动启动Gazebo；按终端提示开始仿真、关闭窗口，随后保存CSV、检查报告和曲线。无需另外启动场景；省略 `--gui` 可无界面运行。

也可只备份并移走将要重跑的目录，例如静置为 `results/vehicle_validation/rest/`，平地PID为 `results/longitudinal_control/flat/pid_loop/`。

### Gazebo平地速度跟踪

```bash
bash scripts/longitudinal_control/flat/pid_loop.sh
bash scripts/longitudinal_control/flat/plot_pid_loop.sh
```

测试保存CSV、配置和日志，绘图命令单独生成PNG，结果位于 `results/longitudinal_control/flat/pid_loop/`。此PID入口始终无界面运行，无需加 `--headless`。车辆由关节扭矩驱动，Gazebo实际纵向速度读取 `/four_wheel/body_twist` 的 `linear.x`。

### Python环境检查与基线

```bash
bash scripts/simple_vehicle/check_physics.sh
bash scripts/simple_vehicle/check_interface.sh
bash scripts/simple_vehicle/pi_loop.sh
bash scripts/simple_vehicle/pid_loop.sh
```

脚本自动使用Conda环境。PI/PID结果分别写入 `results/simple_vehicle/pi_loop/时间戳/` 和 `pid_loop/时间戳/`，包含原始CSV、曲线、指标和日志。

## 4. 训练、测试与绘图

完整命令按实验顺序整理在 [COMMANDS.md](COMMANDS.md)。标注 `(test+plot)` 的入口会自动绘图，其余测试和绘图分别运行。

例如，使用仓库已有模型和结果进行平地跨仿真对照：

```bash
bash scripts/sim_to_sim/test_flat.sh --gui
bash scripts/sim_to_sim/plot_flat.sh
```

配置为 `configs/sim_to_sim/flat.yaml`，依次比较PI、PID、Original SAC与Full-Random SAC，使用训练seed 12、13、14。结果保存到 `results/sim_to_sim/flat/SAC_seedXX_test/`；各控制器的 `python.csv`、`timeseries.csv` 分别来自Python和Gazebo独立闭环运行。

**仓库包含历史结果。** 采用固定结果目录的测试会拒绝覆盖已有数据；已有数据可直接运行绘图命令。若要重跑，先将对应旧结果完整备份并移出原路径；支持 `result_dir` 的实验也可在配置中指定新的结果目录。

训练只使用训练入口，评价时冻结网络并使用确定性预测；已有模型位于 `models/sac/`，通常无需从头训练。各训练命令、配置和模型位置见命令清单及对应阶段目录。

## 5. 目录结构

```text
offroad_rl/
├── configs/         # 车辆、训练和实验配置
├── models/          # Gazebo车辆、插件源码、已训练SAC模型
├── scenes/          # 平地、5°/10°坡道、分段摩擦道路
├── src/             # Python模型、环境及各阶段训练/测试/绘图源码
├── scripts/         # 对应的Shell启动脚本
├── results/         # 原始CSV、指标、曲线、参数记录及日志
├── reports/         # 研究报告PDF/Word、阶段说明、安装记录及交付清单
├── environments/    # 环境位置说明，当前不作为代码入口
├── controllers/     # 控制器位置说明，当前不作为代码入口
├── CMakeLists.txt   # Gazebo插件编译配置
├── COMMANDS.md      # 全部常用命令
├── requirements.txt # Python训练环境的主要依赖版本
├── LICENSE          # 本项目原创代码的MIT许可证
└── AGENTS.md        # 项目规则
```

`src/`、`scripts/`、`configs/` 按 `vehicle_validation`、`longitudinal_control`、`simple_vehicle`、`mismatch`、`randomization`、`sim_to_sim`、`demonstration` 分类。

Python动力学模型仍在 `src/simple_vehicle/model.py` 和 `src/sim_to_sim/wheel_model.py`；基础环境仍在 `src/simple_vehicle/env.py`，共用PI/PID在 `src/simple_vehicle/common_tools.py`。目录说明见 [models/README.md](models/README.md)、[environments/README.md](environments/README.md) 和 [controllers/README.md](controllers/README.md)。

## 6. 参数与结果说明

- 原车总质量24 kg，四轮半径0.15 m，无悬架；基础参数在 `configs/vehicle.json`。各实验的质量、坡度、接触条件及控制器参数以实际配置和运行日志为准。
- 统一环境与迁移实验的观测为 `[车速, 目标车速, 速度误差, 上一动作]`；动作在 `[-1,1]` 内，正值驱动、负值制动，满幅每轮5 N·m，控制周期20 ms、物理步长1 ms。
- Python车速由相应动力学模型积分得到；Gazebo车速来自插件读取的物理状态。原始CSV、seed、参数及版本/源码校验记录随实验保存在 `results/`。
- 基础Python模型仅用牵引力上限近似接触约束；独立轮速版本补充四轮转动和载荷转移，仍未模拟悬架、轮胎变形及土壤沉陷。
- 基础Python模型的牵引系数与SDF摩擦设置只采用名义对应。迁移诊断的第三步模型采用平地低摩擦测试中测得的前后轮力比；高摩擦取1.0仅为已测扭矩范围内的近似。它们均不是经真实轮胎—土壤试验标定的系数。接触状态0表示未报告轮地接触，不能仅据此判定车辆离地。

## 7. 演示录制（可选）

录制需要X11桌面；程序只录制自身新建的Gazebo窗口，并保存同次实测CSV。安装系统录屏与合成依赖：

```bash
sudo apt-get install -y python3-gi gir1.2-gstreamer-1.0 \
  gstreamer1.0-tools gstreamer1.0-plugins-base gstreamer1.0-plugins-good \
  python3-pil python3-gz-math7 x11-utils fonts-noto-cjk
bash scripts/demonstration/record_video.sh
bash scripts/demonstration/compose_video.sh
```

录制自动依次运行，无需按Enter确认；合成视频位于 `results/demonstration/时间戳/demonstration.webm`，保留原始录像、CSV与日志。

## 许可证

本项目原创代码采用 [MIT许可证](LICENSE)。第三方依赖及外部材料遵循各自的许可证，不因本仓库的MIT许可而改变。上表列出主要依赖的版本与许可来源；依赖包内附带的第三方组件声明以其安装包中的LICENSE/NOTICE为准。
