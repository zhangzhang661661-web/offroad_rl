# 常用命令

在项目根目录执行。

- 编译车辆插件：`bash scripts/vehicle_validation/build.sh`。
- 车辆静置验证：`/usr/bin/python3 src/vehicle_validation/test_vehicle.py rest --gui`。
- 平地开环：`bash scripts/longitudinal_control/flat/open_loop.sh`。
- 平地PI：`bash scripts/longitudinal_control/flat/pi_loop.sh`。
- 平地PID：`bash scripts/longitudinal_control/flat/pid_loop.sh`。
- 恒定5°开环：`bash scripts/longitudinal_control/slope/open_loop.sh`。
- 恒定5°PID：`bash scripts/longitudinal_control/slope/pid_loop.sh`。
- 恒定10°开环：`bash scripts/longitudinal_control/slope10/open_loop.sh`。
- 恒定10°PID：`bash scripts/longitudinal_control/slope10/pid_loop.sh`。
- 平地—5°坡道—平地开环：`bash scripts/longitudinal_control/slope5_flat/open_loop.sh`。
- 平地—5°坡道—平地PID：`bash scripts/longitudinal_control/slope5_flat/pid_loop.sh`。
- 平地—10°坡道—平地开环：`bash scripts/longitudinal_control/slope10_flat/open_loop.sh`。
- 平地—10°坡道—平地PID：`bash scripts/longitudinal_control/slope10_flat/pid_loop.sh`。
- 3米落下测试：`bash scripts/vehicle_validation/contact_drop.sh`。
