# Gazebo Harmonic 安装与验证记录

## 1. 安装目标

本阶段的目标是完成 Gazebo Harmonic 仿真平台的安装，并通过官方提供的最小示例验证仿真环境是否能够正常运行。

选择 Gazebo Harmonic 作为本项目的仿真平台，主要用于后续四轮车辆模型构建、地形场景搭建以及车辆动力学仿真实验。

## 2. 系统环境

| 项目 | 配置信息 |
|---|---|
| 操作系统 | Ubuntu 24.04.5 LTS |
| Ubuntu 发行代号 | Noble |
| CPU | Intel Core i7-13700HX |
| GPU | NVIDIA GeForce RTX 4080 Laptop GPU |
| NVIDIA 驱动 | 580.173.02 |
| 安装方式 | 官方 APT 二进制安装 |
| 仿真平台 | Gazebo Harmonic |

## 3. 官方安装文档

采用 Gazebo 官方提供的 Ubuntu 二进制安装方式。

官方文档：

https://gazebosim.org/docs/harmonic/install_ubuntu/

选择 Ubuntu Binary Installation，而非源码安装。

## 4. 安装过程

### 4.1 更新软件包索引并安装必要工具

首先更新 Ubuntu 软件包索引：

```bash
sudo apt-get update
```

安装必要工具：

```bash
sudo apt-get install curl lsb-release gnupg
```

检查结果：上述三个工具均已安装，无需额外安装。

### 4.2 添加 Gazebo 官方软件源密钥

执行：

```bash
sudo curl https://packages.osrfoundation.org/gazebo.gpg \
--output /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
```

检查密钥文件：

```bash
ls -lh /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
```

检查结果：密钥文件下载成功，文件大小约为 1.2 KB。

### 4.3 添加 Gazebo 官方软件源

执行：

```bash
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" | sudo tee /etc/apt/sources.list.d/gazebo-stable.list > /dev/null
```

该命令自动识别系统架构和 Ubuntu 发行版本，并添加 Gazebo 官方稳定版软件源。

本机对应的软件源信息：

- CPU 架构：amd64
- Ubuntu 发行代号：noble
- 软件源：Gazebo OSRF Ubuntu Stable

### 4.4 更新软件包索引并安装 Gazebo Harmonic

更新软件包索引：

```bash
sudo apt-get update
```

安装 Gazebo Harmonic：

```bash
sudo apt-get install gz-harmonic
```

安装过程中，系统自动安装了 Gazebo Sim、物理引擎、渲染引擎、传感器和相关依赖库。

安装结果：软件包成功配置，没有出现安装失败信息。

## 5. 安装结果验证

### 5.1 检查 Gazebo 版本

执行：

```bash
gz sim --versions
```

输出结果：

```text
8.15.0
```

同时，安装日志显示：

```text
gz-harmonic (1.0.0-1~noble)
libgz-sim8 (8.15.0-1~noble)
```

说明 Gazebo Harmonic 已成功安装。

### 5.2 运行官方示例

执行：

```bash
gz sim shapes.sdf
```

Gazebo Sim 成功启动，并加载官方提供的 `shapes.sdf` 示例场景。

场景中包含以下模型：

- ground_plane：地面
- box：立方体
- cylinder：圆柱体
- sphere：球体
- capsule：胶囊体
- ellipsoid：椭球体
- cone：圆锥体
- sun：光源

运行结果：场景正常加载，各几何体能够正常显示，图形界面运行正常。

### 5.3 仿真运行与暂停测试

通过 Gazebo 图形界面左下角的控制按钮进行测试：

1. 点击播放按钮，仿真开始运行。
2. 观察仿真界面和时间进度变化。
3. 点击暂停按钮，仿真停止推进。

测试结果：播放和暂停功能均正常。

## 6. 测试结果汇总

| 测试项目 | 测试结果 |
|---|---|
| Gazebo Harmonic 安装 | 成功 |
| 版本检查 | 8.15.0 |
| 官方示例加载 | 成功 |
| 地面与几何体渲染 | 正常 |
| 仿真启动 | 正常 |
| 仿真暂停 | 正常 |

综合测试结果表明，Gazebo Harmonic 已在本机 Ubuntu 24.04.5 LTS 环境中完成安装，基本仿真功能正常，可以进入后续车辆模型构建阶段。

## 7. 截图记录

截图统一存放于：

`docs/screenshots/`

计划保存以下截图：

| 截图文件 | 内容 |
|---|---|
| gazebo_harmonic_shapes_loaded.png | 官方 shapes.sdf 场景加载结果 |
| gazebo_harmonic_running.png | 仿真运行状态 |
| gazebo_harmonic_paused.png | 仿真暂停状态 |

## 8. 注意事项

1. 本项目采用 Gazebo Harmonic（新 Gazebo），不使用 Gazebo Classic（Gazebo 11）的安装和启动命令。
2. 当前阶段暂不安装 ROS 2 和 Conda，后续根据项目研究进度配置。
3. 本阶段仅验证 Gazebo 基础仿真能力，尚未建立四轮车辆模型。
4. 不执行官方文档中的卸载命令。

## 9. 当前阶段总结

已完成 Gazebo Harmonic 的官方二进制安装，并成功运行 `shapes.sdf` 示例，验证了场景加载、图形渲染、仿真播放和暂停功能。

下一阶段将根据项目研究要求，选择或构建四轮车辆模型，并逐步验证车辆动力学行为。