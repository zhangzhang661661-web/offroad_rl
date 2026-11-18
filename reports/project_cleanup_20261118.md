# 2026-11-18 最终精简记录

保留一个测试入口 scripts/test_vehicle.py、一个分析辅助 scripts/analyze_vehicle.py，以及必要的只读 PhysicsRecorder。未修改这些程序的功能，也未修改 FourWheelSystem.cc、基准SDF、质量/惯量/摩擦参数或五项测试配置。

## 删除

- experiments/stage2_vehicle_v1/scripts/test_static.py、run_static.sh：仅转发到统一入口，已删除。
- results/my_checks：与正式静置测试raw.csv逐字节一致，指标相同，属于重复运行结果。
- results/archive_stage2_physics_v1：过时源代码、两次配置失败、一份不完整记录及重复静置结果；完整静置raw.csv与正式结果一致，无当前运行依赖。用户已在GitHub备份，故不再建立第二份归档。
- __pycache__、.matplotlib缓存，旧cleanup_protected_sha256.json临时整理清单。
- 空的environments、controllers、scenes及其flat/slope/friction子目录、models/four_wheel_vehicle。不删除工具自身的隐藏目录。

重复静置raw.csv的SHA256为 c96cd263337057861e2b70a665b7c208edd125c9bb2942f7586a08de0f627684。

## 保留理由

- experiments/stage2_vehicle_v1保持原位：编译、生成、运行脚本、VS Code以及正式实验的历史快照引用这些路径，搬迁收益不足以抵消改动范围。
- results/vehicle_checks_20261118完整保留（除可再生绘图缓存），包括原始CSV、指令、姿态/接触数据、曲线、PASS诊断、版本、种子、场景及基准快照。快照属于实验溯源材料。
- 原手动静置数据保留在车辆工程results/static中；其时间窗口不同，不当作完全重复数据删除。
- 模型调研、首次加载与Qt诊断日志保留，避免破坏CHECKS中的证据链接；models/tutorial_robot为已有学习示例，保留。
- 记录插件只读物理状态，补充原接口不提供的同步姿态、四轮接触和每步扭矩，仍为五项测试所必需。

## 检查结果

- 系统g++重新编译FourWheelSystem和PhysicsRecorder成功。
- 在临时副本运行原generate.py，生成的模型和世界SDF与基准逐字节一致，gz sdf -k返回Valid。
- 独立分区无GUI暂停加载成功：paused=true、iterations=0，车辆插件ready、29实体、正常退出码0。未执行物理实验。第一次检查过早读取缓冲日志，修正为退出后检查完整日志后通过。
- test_vehicle.py --help、两个Python脚本语法和拒绝覆盖正式结果检查通过；五个测试入口保留。compile_commands.json路径有效。
- 整理前后哈希核验：基准模型/配置/控制源码、测试程序和正式实验全部数据、旧手动数据未变。
- 更新两个README，删除当前文档中已失效的旧脚本和归档入口；历史日志保持原样。

正式静置结果仍为PASS：5秒5000物理步，最大穿透0.0601mm，收敛后四轮接触率100%，总法向力235.44N。其余四项仍未实测，本轮只精简与基本检查。GUI历史Qt警告和信号退出异常不在本次清理中修复。
