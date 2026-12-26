# 硬件与环境检查记录

检查日期：2026年11月14日。

| 项目 | 配置 |
| --- | --- |
| CPU | Intel Core i7-13700HX，16核24线程 |
| 内存 | 16 GB |
| GPU | NVIDIA GeForce RTX 4080 Laptop GPU，约12 GB显存 |
| NVIDIA驱动 | 580.173.02 |
| 操作系统 | Ubuntu 24.04.5 LTS，x86_64 |
| 图形会话 | X11 |

检查时显卡驱动正常加载，Ubuntu根分区可用空间约165 GB；

选择Gazebo Harmonic开展四轮车辆、坡道和接触条件实验。考虑16 GB内存限制，控制仿真规模与并行任务数量。

Gazebo安装验证见[安装验证记录](installation.md)。当前软件版本与安装方法见[README](../README.md)。

检查命令：

```bash
lscpu
free -h
df -h
lsb_release -a
nvidia-smi
```
