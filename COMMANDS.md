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
- 固定驱动测试：`bash scripts/longitudinal_control/mixed_friction/traction_test.sh`。
- 固定制动测试：`bash scripts/longitudinal_control/mixed_friction/brake_test.sh`。
- 分段摩擦开环：`bash scripts/longitudinal_control/mixed_friction/open_loop.sh`。
- 分段摩擦PID：`bash scripts/longitudinal_control/mixed_friction/pid_loop.sh`。
- 低摩擦到高摩擦PID（目标3 m/s）：`bash scripts/longitudinal_control/mixed_friction/pid_step.sh`。
- 一维车辆模型基础检查：`bash scripts/simple_vehicle/check_physics.sh`。
- 统一速度环境接口检查：`bash scripts/simple_vehicle/check_interface.sh`。
- 一维PI基线：`bash scripts/simple_vehicle/pi_loop.sh`。
- 一维PID基线：`bash scripts/simple_vehicle/pid_loop.sh`。
- SAC批量训练（60个模型）：`bash scripts/simple_vehicle/train_sac.sh`。
- SAC训练曲线：`bash scripts/simple_vehicle/plot_sac_training.sh`。
- SAC三种训练步数对比：`bash scripts/simple_vehicle/compare_sac.sh`。
- SAC对比曲线：`bash scripts/simple_vehicle/plot_sac_comparison.sh`。
- SAC奖励对照训练（seed 3、4、8）：`bash scripts/simple_vehicle/train_sac_reward.sh`。
- SAC奖励对照测试：`bash scripts/simple_vehicle/test_sac_reward.sh`。
- SAC奖励对照绘图：`bash scripts/simple_vehicle/plot_sac_reward.sh`。
- 固定3 m/s SAC扩展训练（10个seed）：`bash scripts/simple_vehicle/train_sac_fixed_3m.sh`。
- 固定3 m/s SAC独立测试：`bash scripts/simple_vehicle/test_sac_fixed_3m.sh`。
- 固定3 m/s SAC绘图：`bash scripts/simple_vehicle/plot_sac_fixed_3m.sh`。
- SAC动作变化权重对照训练：`bash scripts/simple_vehicle/train_sac_action_change.sh`。
- SAC动作变化权重对照测试：`bash scripts/simple_vehicle/test_sac_action_change.sh`。
- SAC动作变化权重对照绘图：`bash scripts/simple_vehicle/plot_sac_action_change.sh`。
