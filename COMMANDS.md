# 常用命令

以下命令在项目根目录执行。

- 编译车辆插件：`bash scripts/vehicle_validation/build.sh`。
- 运行车辆物理验证：`/usr/bin/python3 src/vehicle_validation/test_vehicle.py rest --gui`，`rest` 可替换为 `drive`、`brake`、`mass`、`slope`。
- 运行平地开环实验：`bash scripts/longitudinal_control/flat/open_loop.sh`。
- 运行平地 PI 实验：`bash scripts/longitudinal_control/flat/pi_loop.sh`。
- 运行平地 PID 实验：`bash scripts/longitudinal_control/flat/pid_loop.sh`。
# 恒定坡道开环控制实验
`bash scripts/longitudinal_control/slope/open_loop.sh`
# 恒定坡道pid控制实验
`bash scripts/longitudinal_control/slope/pid_loop.sh`

- 从平地上方 3 m 自由落下并检查四轮接触变化：`bash scripts/vehicle_validation/contact_drop.sh`。

- 运行平地—5°坡道—坡顶平地 PID 实验：`bash scripts/longitudinal_control/slope5/pid_loop.sh`。

- 运行平地—5°坡道—坡顶平地开环实验：`bash scripts/longitudinal_control/slope5/open_loop.sh`。

- 将已有 CSV 的四轮接触状态画为 4×1 子图：`/usr/bin/python3 src/vehicle_validation/plot_wheel_contact.py 实验目录/timeseries.csv`。

- 运行新车纯5°坡道开环实验：`bash scripts/longitudinal_control/utv_slope/open_loop.sh`，前5秒每轮94.826851875 N·m，后5秒零驱动、零制动。
- 运行新车纯5°坡道PID实验：`bash scripts/longitudinal_control/utv_slope/pid_loop.sh`，目标3 m/s，运行20秒。

新车这两项实验的参数位于 `configs/longitudinal_control/utv_slope/`，结果位于 `results/longitudinal_control/utv_slope/`。扭矩及PID增益按新旧整车质量×轮半径比例70.00875换算，作为初始实验参数。

- 运行新车100×20米平地—5°坡道—坡顶平地开环实验：`bash scripts/longitudinal_control/utv_slope5/open_loop.sh`，前5秒恒定驱动，后5秒零驱动、零制动；不保证驶完整条道路。
- 运行同一场景的新车PID实验：`bash scripts/longitudinal_control/utv_slope5/pid_loop.sh`，目标3 m/s，运行30秒。

这两项使用 `scenes/slope/flat_slope5_flat_utv_100x20.sdf`；参数位于 `configs/longitudinal_control/utv_slope5/`，结果位于 `results/longitudinal_control/utv_slope5/`。
