# 关机前保存记录

用户要求暂停，测试已停止。下次先读本文件、AGENTS.md和docs/Offroad_RL_Student_Guide.md，等待用户要求再继续。

## 新增模型与道路

- models/four_wheel_utv_test/model.sdf、model.config、README.md：独立新车，不替换原车。刚性长方体车身+四圆柱轮，无悬架，原有扭矩插件。
- configs/vehicle_utv_test.json：尺寸和质量参考2020 Polaris RANGER EV，793.8 kg、轴距1.83 m、轮半径0.3175 m。轮质量、车身盒子、质心和惯量是估计值，不是实车复刻。
- scenes/slope/flat_slope5_flat_utv_100x20.sdf：用户已确认整条路总长100 m、宽20 m。坡底平地15 m、进坡15 m、5°主坡30 m、出坡15 m、坡顶平地25 m。两端各五次1°坡角变化，分段斜面，不是光滑圆弧。包含新车；原有道路保留。gz sdf -k检查Valid（需设置模型搜索路径）。

## 已完成

新车五项基本物理检查均PASS：静置、固定驱动、制动、变车身质量、固定5°坡道。数据/报告在basic_workspace/results/vehicle_validation，原始接触记录在basic_workspace/audit。
基础测试驱动/制动幅值70.00875 N·m。新车PID输出和扭矩上限按整车质量×轮半径比例70.00875换算，PID公式不变，非厂商电机参数。基本评估副本用上一步轮速核对本步制动、容差按扭矩尺度换算；生产代码和插件不修改。
原五段坡flat_slope5_flat_gradual_both.sdf（每端约2.807 m）对照各做3次，seed42、步长1 ms、20 s、目标3 m/s。original_r1..r3为原车，utv_r1..r3为新车。三次结果一致：原车最长连续0为11 ms，新车12 ms；新车前轮各45帧0、后轮各55帧0（t>=0.1 s）。换大车未解决接触0，不能归因于单一尺寸因素。

## 100×20 m新道路

wide_original_r1为原车新道路；wide_utv_r1..r3为新车新道路，计划30 s。用户关机前中止后续测试，是否完整请查看contact_summary.json与run.log；空CSV/未到30 s均不能当作完成。
所有已有CSV、日志、配置、实际执行的脚本、生成脚本与源文件快照已归档在本目录。接触状态保留插件原始数值，无滤波/补值；0仅表示未报告轮地接触。
尚未整理最终图和完整报告；下次继续完成。旧模型、旧SDF、源程序及原配置哈希检查见original_files_check.json，全部未修改。

## 恢复工作

临时工作区/tmp/offroad-utv-validation-1254m7cn已复制到本目录，关机后以此为准。run_ramp.py和cases.json保留测试方式，但恢复时要改cases.json中的临时场景路径，并使用新输出目录，避免覆盖已有数据。暂时不要直接执行create_model.py或make_100x20.py，它们用于记录生成过程，并会因目标已存在而拒绝运行。
