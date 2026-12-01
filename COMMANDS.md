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

