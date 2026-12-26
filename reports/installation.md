# Gazebo Harmonic安装验证记录

在Ubuntu 24.04.5 LTS上通过官方APT软件源安装Gazebo Harmonic，验证安装后的基本运行能力。完整安装步骤见[README](../README.md)。

## 最小检查

```bash
gz sim --versions
gz sim shapes.sdf
```

版本输出为 `8.15.0`。官方几何体场景正常加载；点击播放后仿真时间推进，点击暂停后停止推进。

| 检查项目 | 结果 |
| --- | --- |
| 场景加载与几何体显示 | 正常 |
| 仿真播放 | 正常 |
| 仿真暂停 | 正常 |

## 截图记录

截图保存在 `results/simulator_check/`：

- [场景加载](../results/simulator_check/gazebo_harmonic_shapes_loaded.png)
- [仿真运行](../results/simulator_check/gazebo_harmonic_running.png)
- [仿真暂停](../results/simulator_check/gazebo_harmonic_paused.png)

该检查确认模拟器能够加载、显示和运行基础场景；车辆动力学与控制接口由后续实验单独验证。
