# 常用命令

在项目根目录执行。以下按实验推进顺序分组，调参实验按编号1～5排列。`(test+plot)`表示测试程序会自动绘图，无需另运行绘图命令。

## 1. 车辆与插件验证

- 编译车辆插件：`bash scripts/vehicle_validation/build.sh`。
- 打开平地场景（仅启动Gazebo）：`bash scripts/vehicle_validation/run.sh`。
- 打开5°坡道场景（仅启动Gazebo）：`bash scripts/vehicle_validation/run_slope.sh`。
- 车辆静置验证 (test+plot)：`/usr/bin/python3 src/vehicle_validation/test_vehicle.py rest --gui`。
- 车辆固定驱动验证 (test+plot)：`/usr/bin/python3 src/vehicle_validation/test_vehicle.py drive --gui`。
- 车辆固定制动验证 (test+plot)：`/usr/bin/python3 src/vehicle_validation/test_vehicle.py brake --gui`。
- 车辆变质量验证 (test+plot)：`/usr/bin/python3 src/vehicle_validation/test_vehicle.py mass --gui`。
- 车辆坡道验证 (test+plot)：`/usr/bin/python3 src/vehicle_validation/test_vehicle.py slope --gui`。
- 3米落下测试 (test+plot)：`bash scripts/vehicle_validation/contact_drop.sh`。

## 2. S1：Gazebo平地速度控制

平地PID始终无界面运行；平地开环、PI及下节恒定5°测试可加 `--headless`，不显示GUI、无需按Enter。

- 平地开环测试：`bash scripts/longitudinal_control/flat/open_loop.sh`。
- 平地开环绘图：`bash scripts/longitudinal_control/flat/plot_open_loop.sh`。
- 平地PI测试：`bash scripts/longitudinal_control/flat/pi_loop.sh`。
- 平地PI绘图：`bash scripts/longitudinal_control/flat/plot_pi_loop.sh`。
- 平地PID测试：`bash scripts/longitudinal_control/flat/pid_loop.sh`。
- 平地PID绘图：`bash scripts/longitudinal_control/flat/plot_pid_loop.sh`。
- 平地开环、PI、PID汇总绘图：`bash scripts/longitudinal_control/flat/plot_comparison.sh`。

## 3. S2：Gazebo坡道速度控制

- 恒定5°开环测试：`bash scripts/longitudinal_control/slope/open_loop.sh`。
- 恒定5°开环绘图：`bash scripts/longitudinal_control/slope/plot_open_loop.sh`。
- 恒定5°PID测试：`bash scripts/longitudinal_control/slope/pid_loop.sh`。
- 恒定5°PID绘图：`bash scripts/longitudinal_control/slope/plot_pid_loop.sh`。
- 平地—5°坡道—平地开环测试：`bash scripts/longitudinal_control/slope5_flat/open_loop.sh`。
- 平地—5°坡道—平地开环绘图：`bash scripts/longitudinal_control/slope5_flat/plot_open_loop.sh`。
- 平地—5°坡道—平地PID测试：`bash scripts/longitudinal_control/slope5_flat/pid_loop.sh`。
- 平地—5°坡道—平地PID绘图：`bash scripts/longitudinal_control/slope5_flat/plot_pid_loop.sh`。
- 恒定10°开环测试：`bash scripts/longitudinal_control/slope10/open_loop.sh`。
- 恒定10°开环绘图：`bash scripts/longitudinal_control/slope10/plot_open_loop.sh`。
- 恒定10°PID测试：`bash scripts/longitudinal_control/slope10/pid_loop.sh`。
- 恒定10°PID绘图：`bash scripts/longitudinal_control/slope10/plot_pid_loop.sh`。
- 平地—10°坡道—平地开环测试：`bash scripts/longitudinal_control/slope10_flat/open_loop.sh`。
- 平地—10°坡道—平地开环绘图：`bash scripts/longitudinal_control/slope10_flat/plot_open_loop.sh`。
- 平地—10°坡道—平地PID测试：`bash scripts/longitudinal_control/slope10_flat/pid_loop.sh`。
- 平地—10°坡道—平地PID绘图：`bash scripts/longitudinal_control/slope10_flat/plot_pid_loop.sh`。

组合坡道默认双端6段；测试100段时，将对应JSON的`scene`改为`scenes/slope/flat_slope5_flat_100.sdf`或`scenes/slope/flat_slope10_flat_100.sdf`。两种结果分别保存至`box6/`、`box100/`，绘图读取当前JSON所选版本。


## 4. S3：Gazebo分段摩擦路面

- 固定驱动测试：`bash scripts/longitudinal_control/mixed_friction/traction_test.sh`。
- 固定驱动绘图：`bash scripts/longitudinal_control/mixed_friction/plot_traction_test.sh`。
- 固定制动测试：`bash scripts/longitudinal_control/mixed_friction/brake_test.sh`。
- 固定制动绘图：`bash scripts/longitudinal_control/mixed_friction/plot_brake_test.sh`。
- 分段摩擦开环测试：`bash scripts/longitudinal_control/mixed_friction/open_loop.sh`。
- 分段摩擦开环绘图：`bash scripts/longitudinal_control/mixed_friction/plot_open_loop.sh`。
- 分段摩擦PID测试：`bash scripts/longitudinal_control/mixed_friction/pid_loop.sh`。
- 分段摩擦PID绘图：`bash scripts/longitudinal_control/mixed_friction/plot_pid_loop.sh`。
- 低到高摩擦PID（目标3 m/s）测试：`bash scripts/longitudinal_control/mixed_friction/pid_step.sh`。
- 低到高摩擦PID（目标3 m/s）绘图：`bash scripts/longitudinal_control/mixed_friction/plot_pid_step.sh`。
- 撤驱动与前后轮差异诊断绘图：`bash scripts/longitudinal_control/mixed_friction/plot_diagnostics.sh`。

## 5. 一维模型与PI/PID基线

- 一维车辆模型基础检查：`bash scripts/simple_vehicle/check_physics.sh`。
- 统一速度环境接口检查：`bash scripts/simple_vehicle/check_interface.sh`。
- 一维PI基线 (test+plot)：`bash scripts/simple_vehicle/pi_loop.sh`。
- 一维PID基线 (test+plot)：`bash scripts/simple_vehicle/pid_loop.sh`。

## 6. SAC训练与调参

### 6.1 原奖励与训练步数对照（实验组1）

- SAC批量训练（60个模型）：`bash scripts/simple_vehicle/sac_tuning/original_reward_1/train.sh`。
- SAC训练曲线：`bash scripts/simple_vehicle/sac_tuning/original_reward_1/plot_training.sh`。
- SAC三种训练步数对比：`bash scripts/simple_vehicle/sac_tuning/original_reward_1/test.sh`。
- SAC对比曲线：`bash scripts/simple_vehicle/sac_tuning/original_reward_1/plot.sh`。

### 6.2 速度误差权重小规模对照（实验组2）

- SAC奖励对照训练（seed 3、4、8）：`bash scripts/simple_vehicle/sac_tuning/speed_weight_trial_2/train.sh`。
- SAC奖励对照测试：`bash scripts/simple_vehicle/sac_tuning/speed_weight_trial_2/test.sh`。
- SAC奖励对照绘图：`bash scripts/simple_vehicle/sac_tuning/speed_weight_trial_2/plot.sh`。

### 6.3 速度误差权重十种子验证（实验组3）

- 固定3 m/s SAC扩展训练（10个seed）：`bash scripts/simple_vehicle/sac_tuning/speed_weight_full_3/train.sh`。
- 固定3 m/s SAC独立测试：`bash scripts/simple_vehicle/sac_tuning/speed_weight_full_3/test.sh`。
- 固定3 m/s SAC绘图：`bash scripts/simple_vehicle/sac_tuning/speed_weight_full_3/plot.sh`。

### 6.4 动作变化权重小规模对照（实验组4）

- SAC动作变化权重对照训练：`bash scripts/simple_vehicle/sac_tuning/action_weight_trial_4/train.sh`。
- SAC动作变化权重对照测试：`bash scripts/simple_vehicle/sac_tuning/action_weight_trial_4/test.sh`。
- SAC动作变化权重对照绘图：`bash scripts/simple_vehicle/sac_tuning/action_weight_trial_4/plot.sh`。

### 6.5 动作变化权重十种子验证（实验组5）

- SAC新奖励完整训练（10个seed）：`bash scripts/simple_vehicle/sac_tuning/action_weight_full_5/train.sh`。
- SAC新奖励完整测试（2%/5%）：`bash scripts/simple_vehicle/sac_tuning/action_weight_full_5/test.sh`。
- SAC新奖励完整绘图：`bash scripts/simple_vehicle/sac_tuning/action_weight_full_5/plot.sh`。

## 7. 选定SAC与PI/PID对比

### 7.1 单模型训练与固定速度

- 固定3 m/s单模型SAC训练（seed 11）：`bash scripts/simple_vehicle/train_sac_fixed_3m.sh`。
- 固定3 m/s PI/PID/SAC比较：`bash scripts/simple_vehicle/compare_fixed_3m.sh`。
- 固定3 m/s PI/PID/SAC绘图：`bash scripts/simple_vehicle/plot_compare_fixed_3m.sh`。
- 固定5 m/s PI/PID/SAC比较：`bash scripts/simple_vehicle/compare_fixed_5m.sh`。
- 固定5 m/s PI/PID/SAC绘图：`bash scripts/simple_vehicle/plot_compare_fixed_5m.sh`。

### 7.2 阶跃与初步分段目标

- 阶跃目标PI/PID/SAC比较：`bash scripts/simple_vehicle/compare_step.sh`。
- 阶跃目标PI/PID/SAC绘图：`bash scripts/simple_vehicle/plot_compare_step.sh`。
- 初步分段PI/PID/SAC比较（每段5秒）：`bash scripts/simple_vehicle/compare_segments.sh`。
- 分段目标PI/PID/SAC绘图：`bash scripts/simple_vehicle/plot_compare_segments.sh`。

### 7.3 随机分段十测试种子（每段10秒）

- 随机分段十种子比较（每段10秒）：`bash scripts/simple_vehicle/compare_random_segments.sh`。
- 随机分段十种子绘图：`bash scripts/simple_vehicle/plot_compare_random_segments.sh`。

## 8. 动力学失配实验

- Original SAC三种子训练（12、13、14）：`bash scripts/mismatch/train_original_sac.sh`。
- 质量失配测试：`bash scripts/mismatch/test_mass.sh`。
- 质量失配绘图：`bash scripts/mismatch/plot_mass.sh`。
- 恒定坡度失配测试：`bash scripts/mismatch/test_constant_slope.sh`。
- 恒定坡度失配绘图：`bash scripts/mismatch/plot_constant_slope.sh`。
- 平地—坡道切换测试：`bash scripts/mismatch/test_switch_slope.sh`。
- 平地—坡道切换绘图：`bash scripts/mismatch/plot_switch_slope.sh`。
- 三档牵引开环测试：`bash scripts/mismatch/test_traction_open_loop.sh`。
- 三档牵引开环绘图：`bash scripts/mismatch/plot_traction_open_loop.sh`。
- 三档牵引冻结SAC测试：`bash scripts/mismatch/test_traction_sac.sh`。
- 三档牵引冻结SAC绘图：`bash scripts/mismatch/plot_traction_sac.sh`。
- 组合工况冻结SAC测试：`bash scripts/mismatch/test_combined.sh`。
- 组合工况冻结SAC绘图：`bash scripts/mismatch/plot_combined.sh`。
- C7专用SAC三种子训练（12、13、14）：`bash scripts/mismatch/train_c7_sac.sh`。
- C7专用SAC逐seed测试对比：`bash scripts/mismatch/test_c7_sac.sh`。
- C7专用SAC逐seed对照绘图：`bash scripts/mismatch/plot_c7_sac.sh`。
- C4专用SAC三种子训练（12、13、14）：`bash scripts/mismatch/train_c4_sac.sh`。
- C4专用SAC逐seed测试对比：`bash scripts/mismatch/test_c4_sac.sh`。
- C4专用SAC逐seed对照绘图：`bash scripts/mismatch/plot_c4_sac.sh`。
- C4同工况PI/PID测试：`bash scripts/mismatch/test_c4_baselines.sh`。
- C4同工况PI/PID绘图：`bash scripts/mismatch/plot_c4_baselines.sh`。
- C4两种SAC与PI/PID汇总绘图：`bash scripts/mismatch/plot_c4_summary.sh`。

## 9. 动力学随机化训练

- 3 m/s扩展训练（Original、Mass、Friction各10个，seed 15–24，从头训练）：`bash scripts/randomization/train_sac_3m_10seeds.sh`。
- 3 m/s补充训练（Slope、Full各10个，seed 15–24，从头训练）：`bash scripts/randomization/train_slope_full_3m_10seeds.sh`。
- 十个seed的Slope/Full标准测试（分别与Original及PID对比）：`bash scripts/randomization/test_standard_slope_full_3m_10seeds.sh`。
- 十个seed的Slope/Full标准绘图：`bash scripts/randomization/plot_standard_slope_full_3m_10seeds.sh`。
- 十个seed范围内坡度测试：`bash scripts/randomization/test_slope_3m_10seeds.sh`。
- 十个seed范围内坡度绘图：`bash scripts/randomization/plot_slope_3m_10seeds.sh`。
- 十个seed范围内组合测试：`bash scripts/randomization/test_full_3m_10seeds.sh`。
- 十个seed范围内组合绘图：`bash scripts/randomization/plot_full_3m_10seeds.sh`。
- 十个seed范围外坡度测试：`bash scripts/randomization/test_out_slope_3m_10seeds.sh`。
- 十个seed范围外坡度绘图：`bash scripts/randomization/plot_out_slope_3m_10seeds.sh`。
- 十个seed范围外C4/C7测试：`bash scripts/randomization/test_out_full_3m_10seeds.sh`。
- 十个seed范围外C4/C7绘图：`bash scripts/randomization/plot_out_full_3m_10seeds.sh`。
- 十个seed标准测试（Mass、Friction分别与Original及PID对比）：`bash scripts/randomization/test_standard_3m_10seeds.sh`。
- 十个seed标准绘图：`bash scripts/randomization/plot_standard_3m_10seeds.sh`。
- 十个seed范围内质量测试：`bash scripts/randomization/test_mass_3m_10seeds.sh`。
- 十个seed范围内质量绘图：`bash scripts/randomization/plot_mass_3m_10seeds.sh`。
- 十个seed范围内牵引条件测试：`bash scripts/randomization/test_friction_3m_10seeds.sh`。
- 十个seed范围内牵引条件绘图：`bash scripts/randomization/plot_friction_3m_10seeds.sh`。
- 十个seed范围外质量测试：`bash scripts/randomization/test_out_mass_3m_10seeds.sh`。
- 十个seed范围外质量绘图：`bash scripts/randomization/plot_out_mass_3m_10seeds.sh`。
- 十个seed范围外牵引条件测试：`bash scripts/randomization/test_out_friction_3m_10seeds.sh`。
- 十个seed范围外牵引条件绘图：`bash scripts/randomization/plot_out_friction_3m_10seeds.sh`。
- 四组随机化SAC训练（每组seed 12、13、14）：`bash scripts/randomization/train_sac.sh`。
- 范围内质量测试：`bash scripts/randomization/test_mass.sh`。
- 范围内质量绘图：`bash scripts/randomization/plot_mass.sh`。
- 范围内坡度测试：`bash scripts/randomization/test_slope.sh`。
- 范围内坡度绘图：`bash scripts/randomization/plot_slope.sh`。
- 范围内牵引条件测试：`bash scripts/randomization/test_friction.sh`。
- 范围内牵引条件绘图：`bash scripts/randomization/plot_friction.sh`。
- 范围内组合测试：`bash scripts/randomization/test_full.sh`。
- 范围内组合绘图：`bash scripts/randomization/plot_full.sh`。
- 标准工况测试（复用已有数据，补测其余三类SAC）：`bash scripts/randomization/test_standard.sh`。
- 标准工况绘图：`bash scripts/randomization/plot_standard.sh`。
- 范围外质量测试：`bash scripts/randomization/test_out_mass.sh`。
- 范围外质量绘图：`bash scripts/randomization/plot_out_mass.sh`。
- 范围外坡度测试：`bash scripts/randomization/test_out_slope.sh`。
- 范围外坡度绘图：`bash scripts/randomization/plot_out_slope.sh`。
- 范围外牵引条件测试：`bash scripts/randomization/test_out_friction.sh`。
- 范围外牵引条件绘图：`bash scripts/randomization/plot_out_friction.sh`。
- 范围外组合C4/C7测试：`bash scripts/randomization/test_out_full.sh`。
- 范围外组合C4/C7绘图：`bash scripts/randomization/plot_out_full.sh`。
- 固定10 m/s的Original SAC训练（seed 12、13、14）：`bash scripts/randomization/train_original_10m.sh`。
- 固定10 m/s的四种随机化SAC训练（各seed 12、13、14）：`bash scripts/randomization/train_sac_10m.sh`。
- 10 m/s范围内质量测试：`bash scripts/randomization/test_mass_10m.sh`。
- 10 m/s范围内质量绘图：`bash scripts/randomization/plot_mass_10m.sh`。
- 10 m/s范围内坡度测试：`bash scripts/randomization/test_slope_10m.sh`。
- 10 m/s范围内坡度绘图：`bash scripts/randomization/plot_slope_10m.sh`。
- 10 m/s范围内牵引条件测试：`bash scripts/randomization/test_friction_10m.sh`。
- 10 m/s范围内牵引条件绘图：`bash scripts/randomization/plot_friction_10m.sh`。
- 10 m/s范围内组合测试：`bash scripts/randomization/test_full_10m.sh`。
- 10 m/s范围内组合绘图：`bash scripts/randomization/plot_full_10m.sh`。
- 10 m/s标准测试（先完成范围内质量测试）：`bash scripts/randomization/test_standard_10m.sh`。
- 10 m/s标准绘图：`bash scripts/randomization/plot_standard_10m.sh`。
- 10 m/s范围外十组质量测试：`bash scripts/randomization/test_out_mass_10m.sh`。
- 10 m/s范围外十组质量绘图：`bash scripts/randomization/plot_out_mass_10m.sh`。
- 10 m/s范围外坡度测试：`bash scripts/randomization/test_out_slope_10m.sh`。
- 10 m/s范围外坡度绘图：`bash scripts/randomization/plot_out_slope_10m.sh`。
- 10 m/s范围外牵引条件测试：`bash scripts/randomization/test_out_friction_10m.sh`。
- 10 m/s范围外牵引条件绘图：`bash scripts/randomization/plot_out_friction_10m.sh`。
- 10 m/s范围外C4/C7测试：`bash scripts/randomization/test_out_full_10m.sh`。
- 10 m/s范围外C4/C7绘图：`bash scripts/randomization/plot_out_full_10m.sh`。

## 10. 跨仿真迁移

- 3 m/s平地迁移测试（三个seed、GUI）：`bash scripts/sim_to_sim/test_flat.sh --gui`。
- 3 m/s平地迁移绘图（三个seed）：`bash scripts/sim_to_sim/plot_flat.sh`。
- 3 m/s恒定5°坡道迁移测试（三个seed、GUI）：`bash scripts/sim_to_sim/test_slope5.sh --gui`。
- 3 m/s恒定5°坡道迁移绘图（三个seed）：`bash scripts/sim_to_sim/plot_slope5.sh`。
- 3 m/s恒定10°坡道迁移测试（三个seed、GUI）：`bash scripts/sim_to_sim/test_slope10.sh --gui`。
- 3 m/s恒定10°坡道迁移绘图（三个seed）：`bash scripts/sim_to_sim/plot_slope10.sh`。
- 3 m/s双端6段5°路线迁移测试（三个seed、GUI）：`bash scripts/sim_to_sim/test_box6.sh --gui`。
- 3 m/s双端6段5°路线迁移绘图（三个seed）：`bash scripts/sim_to_sim/plot_box6.sh`。
- 3 m/s双端100段5°路线迁移测试（三个seed、GUI）：`bash scripts/sim_to_sim/test_box100.sh --gui`。
- 3 m/s双端100段5°路线迁移绘图（三个seed）：`bash scripts/sim_to_sim/plot_box100.sh`。
- 3 m/s双端6段10°路线迁移测试（三个seed、GUI）：`bash scripts/sim_to_sim/test_box6_slope10.sh --gui`。
- 3 m/s双端6段10°路线迁移绘图（三个seed）：`bash scripts/sim_to_sim/plot_box6_slope10.sh`。
- 3 m/s双端100段10°路线迁移测试（三个seed、GUI）：`bash scripts/sim_to_sim/test_box100_slope10.sh --gui`。
- 3 m/s双端100段10°路线迁移绘图（三个seed）：`bash scripts/sim_to_sim/plot_box100_slope10.sh`。
- 3 m/s低摩擦起步→高摩擦迁移测试（三个seed、GUI）：`bash scripts/sim_to_sim/test_mixed_friction.sh --gui`。
- 3 m/s低摩擦起步→高摩擦迁移绘图（三个seed）：`bash scripts/sim_to_sim/plot_mixed_friction.sh`。
- 第一步独立轮速低→高摩擦测试（三个seed、GUI）：`bash scripts/sim_to_sim/test_wheel_step1_mixed_friction.sh --gui`。
- 第一步独立轮速低→高摩擦绘图：`bash scripts/sim_to_sim/plot_wheel_step1_mixed_friction.sh`。
- 第二步加入载荷转移低→高摩擦测试（三个seed、GUI）：`bash scripts/sim_to_sim/test_wheel_step2_mixed_friction.sh --gui`。
- 第二步加入载荷转移低→高摩擦绘图：`bash scripts/sim_to_sim/plot_wheel_step2_mixed_friction.sh`。
- 第三步牵引标定（mu=0.2/0.8、每轮1～5 N·m）：`bash scripts/sim_to_sim/test_traction_calibration.sh --gui`。
- 第三步牵引标定绘图：`bash scripts/sim_to_sim/plot_traction_calibration.sh`。
- 第三步平均系数对照（低摩擦前轮0.21882、后轮0.18870；高摩擦1.0；Gazebo原参数重新运行、GUI）：`bash scripts/sim_to_sim/test_wheel_step3_mixed_friction.sh --gui`。
- 第三步近似系数对照绘图：`bash scripts/sim_to_sim/plot_wheel_step3_mixed_friction.sh`。
- 第三步模型平地测试（Python新模型、原Gazebo，另存结果）：`bash scripts/sim_to_sim/test_wheel_step3_flat.sh --gui`。
- 第三步模型平地绘图：`bash scripts/sim_to_sim/plot_wheel_step3_flat.sh`。

## 11. 演示视频

- 录制平地、5°双端100段路线及三组质量：`bash scripts/demonstration/record_video.sh`。
- 合成最新一次完整录制：`bash scripts/demonstration/compose_video.sh`。
