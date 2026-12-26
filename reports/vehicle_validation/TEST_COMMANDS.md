# 四轮车物理测试运行命令

本文件记录吴老师要求的五项基础物理测试。**所有命令都从项目根目录运行**，测试程序统一为 `src/vehicle_validation/test_vehicle.py`。

## 1. 进入项目

```bash
cd ~/Projects/offroad_rl
```

无需提前执行 `bash scripts/vehicle_validation/run.sh`：自动测试脚本会自行启动和管理 Gazebo 仿真（以当前脚本实现为准）。

## 2. 五项测试

### ① 静置（rest）
检查车辆是否明显穿地、持续跳动或无故翻转。

```bash
/usr/bin/python3 src/vehicle_validation/test_vehicle.py rest --gui
```

结果目录：`results/vehicle_validation/rest/`。

### ② 固定驱动（drive）
给车轮施加恒定驱动扭矩，检查车辆是否合理加速。

```bash
/usr/bin/python3 src/vehicle_validation/test_vehicle.py drive --gui
```

结果目录：`results/vehicle_validation/drive/`。

### ③ 固定制动（brake）
车辆先加速，再施加制动，检查速度是否下降、制动方向是否正确。

```bash
/usr/bin/python3 src/vehicle_validation/test_vehicle.py brake --gui
```

结果目录：`results/vehicle_validation/brake/`。

### ④ 变质量（mass）
改变车辆质量，对比相同测试条件下的加速响应。

```bash
/usr/bin/python3 src/vehicle_validation/test_vehicle.py mass --gui
```

结果目录：`results/vehicle_validation/mass/`。

### ⑤ 固定坡道（slope）
检查车辆在坡道上的运动及驱动力不足时的响应。

```bash
/usr/bin/python3 src/vehicle_validation/test_vehicle.py slope --gui
```

结果目录：`results/vehicle_validation/slope/`。

> 每次运行会在对应测试目录下创建一个以运行时间命名的子目录。例如制动结果保存在 `results/vehicle_validation/brake/20261121_143000_123456/`。`--gui` 显示 Gazebo 窗口，省略该参数则使用无 GUI 模式。

## 3. `/usr/bin/python3` 是什么？

- `/usr/bin/`：Linux 系统中存放很多可执行程序的目录。
- `python3`：其中的 Python 3 解释器。
- `/usr/bin/python3`：**明确指定使用系统自带的 Python 3** 来运行脚本。
- `src/vehicle_validation/test_vehicle.py`：交给 Python 执行的测试程序。
- `rest`、`drive` 等：传给测试程序的测试类型参数。
- `--gui`：由测试脚本解析的选项，通常用于打开 Gazebo 图形界面。

即使终端已经激活 Conda 环境 `offroad_rl`，写 `/usr/bin/python3` 也会指定系统 Python，而非 Conda 环境中的 Python。这能避免某些 Gazebo Python 依赖与 Conda 冲突。直接写 `python3` 时则可能运行当前 Conda 环境的解释器，依赖情况可能不同。

## 4. 如何看结果？

通常每项测试会输出：

```text
results/vehicle_validation/<测试名称>/
└── <运行时间>/
    ├── timeseries.csv  # 原始采样数据
    ├── curves.png      # 物理量随时间变化曲线
    └── report.md       # PASS/FAIL 与异常诊断
```

只有实际已运行并成功生成的数据才会出现在对应目录中。运行完成后先检查 `report.md`，再对照曲线与 CSV 分析是否符合物理规律。
