# offroad_rl：五项基础测试运行命令

在终端进入项目根目录：

```bash
cd ~/Projects/offroad_rl
```

## 1. 静置测试（Rest）

```bash
/usr/bin/python3 src/vehicle_validation/test_vehicle_simple_enter.py rest --gui
```

## 2. 驱动测试（Drive）

```bash
/usr/bin/python3 src/vehicle_validation/test_vehicle_simple_enter.py drive --gui
```

## 3. 制动测试（Brake）

```bash
/usr/bin/python3 src/vehicle_validation/test_vehicle_simple_enter.py brake --gui
```

## 4. 质量变化测试（Mass）

```bash
/usr/bin/python3 src/vehicle_validation/test_vehicle_simple_enter.py mass --gui
```

## 5. 坡道测试（Slope）

```bash
/usr/bin/python3 src/vehicle_validation/test_vehicle_simple_enter.py slope --gui
```

## 操作说明

- Gazebo 窗口加载后，回到终端按 **Enter** 开始连续仿真。
- 达到设定仿真时间后，仿真暂停，窗口保持打开。
- 观察结束后，手动关闭 Gazebo 窗口，由脚本保存 CSV 和 PNG 曲线。
- 质量变化实验包含 **24 kg** 和 **44 kg** 两组工况，分别按 Enter 开始、手动关闭窗口。

> 以上命令适用于已将 `test_vehicle_simple_enter.py` 放在项目 `src/vehicle_validation/` 目录中的情况。
