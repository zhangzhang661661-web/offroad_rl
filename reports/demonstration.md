# 演示视频复现

复用原车、冻结Full-Random SAC seed 13（`models/sac/randomization/full/SAC_50000_13.zip`），最终视频分三段：平地、平地→5°坡道→坡顶平地、三组质量并排对比。坡道使用`scenes/slope/flat_slope5_flat_100.sdf`，两端过渡各5米、各100段。每组零初速、目标3 m/s、仿真20秒。质量片段前2秒统一以0.5倍播放，曲线仍显示真实仿真时间；加上三个2秒标题，视频共68秒、1280×720、无音频。配置为`configs/demonstration/video.yaml`，实验参数复用`configs/sim_to_sim/flat.yaml`，不改变原始车辆、插件或源SDF。

三组质量分别为原车的0.5、1.0、1.5倍，总质量12、24、36 kg。沿用`src/mismatch/test_mass.py`的整车同比缩放假设，在Gazebo运行副本中将车身和四轮的质量、各自惯量张量全部乘相同比例，几何及各局部质心位置保持不变。三组都在同一平地、相同初始位姿运行，同一网络、扭矩上限及接触设置不变。

## 运行

在本机X11桌面终端执行：

```bash
bash scripts/demonstration/record_video.sh
bash scripts/demonstration/compose_video.sh
```

脚本自动依次录制五次：平地、5°路线、质量0.5倍、1.0倍、1.5倍。每个Gazebo窗口及跟随视角就绪后自动开始，无需按Enter，也不要点击GUI播放。录制时不要缩放窗口或用其他窗口遮挡。程序只捕获本次新建的Gazebo窗口，每次结果单独存入`results/demonstration/时间戳/`。

合成时前两个片段保持原布局；第三段同时排列三列，上方分别显示三组车辆视频，下方分别显示对应的目标速度和实际速度曲线。三组录像按仿真时间对齐，横纵坐标范围相同，曲线各自读取对应CSV，不用同一条曲线替代。

录制程序使用Conda `offroad_rl`；合成程序使用`/usr/bin/python3`，调用本机已有的GStreamer、gi、Pillow、NumPy、PyYAML和Noto中文字体，窗口识别使用`xwininfo`。不自动安装依赖。

默认合成最新的完整录制。只重新合成已有录像时可指定目录，无需再运行仿真：

```bash
bash scripts/demonstration/compose_video.sh results/demonstration/20261226_161651_843770
```

合成会重建指定目录的`demonstration.webm`和`summary.json`，原始录像和CSV不变。

## 文件与边界

`record_video.py`负责Gazebo运行、窗口录屏及数据记录；`compose_video.py`只读取录像和同次CSV，为画面加入实测速度、每轮驱动/制动指令及速度曲线。控制器标签取自每次录制的`config.json`，已有Original录像重新合成不会被标成Full-Random；三组质量录像需使用相同控制器、seed和网络权重。

每个场景保存`capture.webm`、`timeseries.csv`、`config.json`、`capture_timing.json`、`gui.config`及日志；质量组另存`mass_scene.sdf`和`mass_parameters.json`，记录实际修改的各link质量、惯量及整车总质量。新录制根目录还保存`video_config.yaml`和含版本、参数及源码校验值的`run.log`。原模型与源SDF保持不变。

运行副本`display_scene.sdf`只替换路面的visual，直接复制原碰撞面的姿态和几何用于显示，碰撞元素保持原样。平地为浅灰，坡面随坡角逐渐变深；坡道片段相机偏移为`(0,-8,2.5) m`，从侧面展示坡形。已逐项核对副本去除visual后与输入场景相同。

网格覆盖整条道路及坡道过渡段，间距1米、线宽2厘米。网格合并保存为`road_grid.stl`，只作为visual，沿路面法向抬高2毫米以避免显示重叠；没有碰撞体。运行副本关闭仅位于世界原点附近的默认网格。已验证碰撞和车辆参数不变，新网格画面由用户重新录制确认，旧录像不会自动出现网格。

120帧版本`20261226_152821_422945`仍有卡顿。原始平地录像前约10秒实际解码301帧，平均约30帧/秒、最大帧间隔76 ms；8～10秒片段约35.7帧/秒，说明采集不均匀，120只是目标。平地1秒后的车身俯仰逐步变化约`1e-7°`，明显画面卡顿不能直接归因于车辆跳动。每20 ms仿真控制步的墙钟间隔中位数约23 ms，GUI和截图仍异步。

后续录制改为30帧/秒以降低采集负担。相机改用`/gui/track`指定`FOLLOW`，偏移仍为`(-5,-6,3.5) m`，`camera_follow_gain=1.0`直接保持相对偏移，避免默认低增益带来的追赶滞后；只调整相机，不改变车辆运动。跟随与追踪两个增益均显式设定，依据为[Gazebo相机跟随实现](https://github.com/gazebosim/gz-gui/blob/gz-gui8/src/plugins/camera_tracking/CameraTracking.cc)。合成仍沿用各次录制保存的目标帧率，并在`summary.json`中另外保存按解码时间戳测得的帧率与最大帧间隔，避免把目标帧率当成实际采集能力。

画面按墙钟时间与CSV对应，再按仿真时间播放；录屏启动偏移采用0.4秒近似，GUI渲染与物理步进异步，因此不是逐物理步精确同步，也未启用原生录像插件的lockstep。已有30帧版本的相机追赶抖动已明显减少，但采集仍有不均匀帧间隔，不保证完全消除卡顿。

## 本次验证

当前保留结果：`results/demonstration/20261226_161651_843770/`。五个工况均完成1000个控制采样、20秒仿真，共用冻结Full-Random SAC seed 13，末速度均约3.0297 m/s；源车辆及源SDF未修改。质量0.5、1.0、1.5倍的RMSE分别约0.2494、0.2920、0.3599 m/s。交付前已检查压缩版`demonstration_github.webm`可完整解码。

修正坡道着色的局部坐标转换后补录了坡道；1.0倍质量录像曾出现2.117秒采集间隔，也单独补录。两次补录的物理CSV除墙钟字段外均与原录制完全一致，旧录像保留在本次结果目录，补录日志分别随场景保存。最终视频68秒；仍有短时采集掉帧，不作为严格逐帧同步视频。
