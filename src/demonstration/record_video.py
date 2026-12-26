"""录制已有Gazebo工况，不修改车辆、源场景或控制算法。"""
from pathlib import Path
from datetime import datetime
from copy import deepcopy
import hashlib
import json
import math
import os
import re
import shutil
import signal
import struct
import subprocess
import time
import xml.etree.ElementTree as ET

import numpy as np
import yaml
import torch
from stable_baselines3 import SAC

from src.simple_vehicle.model import ROOT
from src.sim_to_sim.gazebo import GazeboFlat, WHEELS
# gazebo模块已加入系统Gazebo绑定路径。
from gz.msgs10.cameratrack_pb2 import CameraTrack
from gz.math7 import Quaterniond, Vector3d
from src.sim_to_sim.test_flat import prepare_cases
from src.simple_vehicle.comparison_tools import write_csv, write_log

CONFIG = ROOT / "configs/demonstration/video.yaml"


def make_mass_scene(source, folder, ratio):
    """按既有整车质量实验同比缩放，在运行副本中嵌入车辆，不改原文件。"""
    if not math.isfinite(ratio) or ratio <= 0:
        raise ValueError("质量比例必须有限且为正")
    tree = ET.parse(ROOT / source)
    world = tree.getroot().find("world")
    include = world.find("include")
    if include is None or include.findtext("uri") != "four_wheel":
        raise ValueError("质量演示应使用原四轮车场景")
    model = ET.parse(ROOT / "models/four_wheel/model.sdf").getroot().find("model")
    if model.find("pose") is not None:
        raise ValueError("原车存在模型级pose，请先核对与include的组合方式")
    ET.SubElement(model, "pose").text = include.findtext("pose")
    if include.findtext("name"):
        model.set("name", include.findtext("name"))
    parameters = []
    for link in model.findall("link"):
        inertial = link.find("inertial")
        mass = inertial.find("mass")
        mass.text = str(float(mass.text) * ratio)
        for value in inertial.find("inertia"):
            value.text = str(float(value.text) * ratio)
        parameters.append({"link": link.get("name"), "mass_kg": float(mass.text),
                           "inertia_kg_m2": {v.tag: float(v.text) for v in inertial.find("inertia")}})
    world.remove(include)
    world.append(model)
    path = folder / "mass_scene.sdf"
    tree.write(path, encoding="utf-8", xml_declaration=True)
    (folder / "mass_parameters.json").write_text(json.dumps(
        {"mass_ratio": ratio, "total_mass_kg": sum(p["mass_kg"] for p in parameters),
         "assumption": "各link质量与惯量同比缩放，几何和各局部质心不变", "links": parameters},
        ensure_ascii=False, indent=2)+"\n")
    return path


def add_road_grid(link, folder, settings):
    """把路面网格合为一个视觉网格文件，避免创建几千个visual；没有collision。"""
    spacing, width = settings["spacing_m"], settings["line_width_m"]
    offset = settings["surface_offset_m"]
    if not 0 < width < spacing or not 0 < offset < .01:
        raise ValueError("网格线宽须小于间距，显示偏移须在0～0.01米之间")
    triangles = []

    def rectangle(center, along, across, x0, x1, y0, y1):
        points = [center+along*x+across*y for x,y in ((x0,y0),(x1,y0),(x1,y1),(x0,y1))]
        triangles.extend(((points[0],points[1],points[2]),(points[0],points[2],points[3])))

    # 两种现有路面：水平plane，以及link旋转90°后的分段box路面。
    for collision in link.findall("collision"):
        pose = list(map(float,collision.findtext("pose","0 0 0 0 0 0").split()))
        rotation = Quaterniond(*pose[3:])
        plane = collision.find("geometry/plane")
        if plane is not None:
            length, breadth = map(float,plane.findtext("size").split())
            normal, across, height = Vector3d(0,0,1), Vector3d(0,1,0), 0.
        else:
            length, thickness, breadth = map(float,collision.findtext("geometry/box/size").split())
            normal, across, height = Vector3d(0,1,0), Vector3d(0,0,-1), thickness/2
        along = rotation.rotate_vector(Vector3d(1,0,0))
        across = rotation.rotate_vector(across)
        center = Vector3d(*pose[:3])+rotation.rotate_vector(normal)*(height+offset)
        # 当前道路均沿世界x方向，link旋转不会改变x坐标。
        start, end = center.x()-along.x()*length/2, center.x()+along.x()*length/2
        for tick in range(math.ceil(start/spacing),math.floor(end/spacing)+1):
            x = (tick*spacing-center.x())/along.x()
            rectangle(center,along,across,max(-length/2,x-width/2),min(length/2,x+width/2),-breadth/2,breadth/2)
        for tick in range(math.ceil(-breadth/(2*spacing)),math.floor(breadth/(2*spacing))+1):
            y = tick*spacing
            rectangle(center,along,across,-length/2,length/2,max(-breadth/2,y-width/2),min(breadth/2,y+width/2))

    mesh_path = folder/"road_grid.stl"
    with mesh_path.open("wb") as file:
        file.write(b"Visual road grid; no collision".ljust(80,b"\0"))
        file.write(struct.pack("<I",len(triangles)))
        for triangle in triangles:
            a,b,c = [np.array([p.x(),p.y(),p.z()]) for p in triangle]
            normal = np.cross(b-a,c-a)
            normal /= np.linalg.norm(normal)
            file.write(struct.pack("<12fH",*normal,*a,*b,*c,0))
    visual = ET.SubElement(link,"visual",name="demo_road_grid")
    ET.SubElement(visual,"cast_shadows").text = "false"
    mesh = ET.SubElement(ET.SubElement(visual,"geometry"),"mesh")
    ET.SubElement(mesh,"uri").text = mesh_path.resolve().as_uri()
    material = ET.SubElement(visual,"material")
    for tag in ("ambient","diffuse","emissive"):
        ET.SubElement(material,tag).text = " ".join(map(str,settings["color"]))


def make_display_scene(source, folder, colors, grid=None):
    """运行副本只替换地面visual：显示贴合已有碰撞面，碰撞元素原样保留。"""
    tree = ET.parse(source)
    ground = tree.getroot().find("world/model[@name='ground']")
    link = ground.find("link")
    collisions = link.findall("collision")

    def rotation(element):
        angles = list(map(float,element.findtext("pose","0 0 0 0 0 0").split()))[3:]
        return Quaterniond(*angles)

    # 路段局部x轴沿道路；先转到世界坐标，兼容路面link旋转后的建模方式。
    parent_rotation = rotation(ground)*rotation(link)
    pitches = []
    for collision in collisions:
        tangent = (parent_rotation*rotation(collision)).rotate_vector(Vector3d(1,0,0))
        pitches.append(abs(math.atan2(tangent.z(),math.hypot(tangent.x(),tangent.y()))))
    maximum = max(pitches, default=0.)
    for visual in list(link.findall("visual")):
        link.remove(visual)
    for collision, pitch in zip(collisions, pitches):
        visual = ET.SubElement(link,"visual",name="demo_"+collision.get("name"))
        for tag in ("pose", "geometry"):
            element = collision.find(tag)
            if element is not None:
                visual.append(deepcopy(element))
        fraction = pitch/maximum if maximum else 0.
        rgba = [(1-fraction)*a+fraction*b for a,b in zip(colors["flat"],colors["slope"])]
        material = ET.SubElement(visual,"material")
        for tag in ("ambient","diffuse"):
            ET.SubElement(material,tag).text = " ".join(map(str,rgba))
        ET.SubElement(material,"specular").text = "0 0 0 1"
    if grid is not None:
        add_road_grid(link,folder,grid)
        # 用贴合整条道路的网格替代世界原点附近的默认网格。
        world = tree.getroot().find("world")
        scene = world.find("scene")
        if scene is None:
            scene = ET.SubElement(world,"scene")
        enabled = scene.find("grid")
        if enabled is None:
            enabled = ET.SubElement(scene,"grid")
        enabled.text = "false"
    path = folder/"display_scene.sdf"
    tree.write(path,encoding="utf-8",xml_declaration=True)
    return path


def configure_camera(node, offset, gain):
    """仅调整用户相机：gain=1直接保持跟随偏移，不缓慢追赶目标。"""
    publisher = node.advertise('/gui/track', CameraTrack)
    message = CameraTrack(track_mode=CameraTrack.FOLLOW, follow_pgain=gain, track_pgain=gain)
    message.follow_target.name = 'four_wheel'
    message.follow_offset.x, message.follow_offset.y, message.follow_offset.z = offset
    # 给Transport发现订阅者的时间，重复同一相机指令，不发送任何车辆指令。
    for _ in range(10):
        if not publisher.publish(message):
            raise RuntimeError('相机跟随配置发送失败')
        time.sleep(.1)
    return publisher


def gui_config(pose, folder, offset):
    x,y,z = pose[:3]
    dx,dy,dz = offset
    body_z = z + .3
    pitch=math.atan2(dz,math.hypot(dx,dy)); yaw=math.atan2(-dy,-dx)
    config = f'''<?xml version="1.0"?>
<dialog name="quick_start" show_again="false"/>
<window><width>1280</width><height>780</height><menus><drawer default="false"/></menus><dialog_on_exit>false</dialog_on_exit></window>
<plugin filename="MinimalScene" name="3D View">
<gz-gui><title>3D View</title><property type="bool" key="showTitleBar">false</property><property type="string" key="state">docked</property></gz-gui>
<engine>ogre2</engine><scene>scene</scene><ambient_light>0.6 0.6 0.6</ambient_light><background_color>0.83 0.89 0.95</background_color>
<camera_pose>{x+dx} {y+dy} {body_z+dz} 0 {pitch} {yaw}</camera_pose>
</plugin>
'''
    for plugin in ['GzSceneManager','CameraTracking']:
        config += f'''<plugin filename="{plugin}" name="{plugin}"><gz-gui><property type="bool" key="resizable">false</property><property type="double" key="width">5</property><property type="double" key="height">5</property><property type="string" key="state">floating</property><property type="bool" key="showTitleBar">false</property></gz-gui></plugin>\n'''
    path=folder/'gui.config'; path.write_text(config)
    return path


def main():
    plan = yaml.safe_load(CONFIG.read_text())
    offset = plan["camera_offset_m"]
    if len(offset) != 3 or not all(math.isfinite(v) for v in offset) or offset[2] <= 0:
        raise ValueError("相机偏移须为三个有限数值，且高度为正")
    gain = plan["camera_follow_gain"]
    if not math.isfinite(gain) or not 0 < gain <= 1:
        raise ValueError("相机跟随增益应在(0,1]内")
    if os.environ.get("XDG_SESSION_TYPE") == "wayland" or not os.environ.get("DISPLAY"):
        raise RuntimeError("本程序使用X11窗口录制，请在X11桌面终端中运行")
    for command in ("gst-launch-1.0", "xwininfo", "gz"):
        if shutil.which(command) is None:
            raise RuntimeError(f"缺少录制工具：{command}")
    OUTPUT = ROOT / plan["result_dir"] / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    OUTPUT.mkdir(parents=True, exist_ok=False)
    (OUTPUT / "video_config.yaml").write_text(CONFIG.read_text())
    os.environ.update(GZ_PARTITION=f"offroad_demo_{os.getpid()}",
                      GZ_SIM_RESOURCE_PATH=str(ROOT / "models"),
                      GZ_SIM_SYSTEM_PLUGIN_PATH=str(ROOT / "build"))
    torch.set_num_threads(1)
    base_settings = yaml.safe_load((ROOT / plan["experiment_config"]).read_text())
    if (base_settings["target_speed_m_s"] != 3.0 or base_settings["duration_s"] != 20.0
            or base_settings["control_dt_s"] != .02 or base_settings["initial_speed_m_s"] != 0.0):
        raise ValueError("本演示布局用于3 m/s、零初速、20秒、20 ms控制周期，请保持参考实验设置")
    if type(plan["fps"]) is not int or plan["fps"] <= 0:
        raise ValueError("录制帧率必须为正整数")
    base_settings["training_seeds"] = [plan["training_seed"]]
    base, cases = prepare_cases(base_settings)
    dt = base_settings["control_dt_s"]
    controller = plan["controller"]
    if controller not in ("original_sac", "full_random_sac"):
        raise ValueError("演示控制器应为original_sac或full_random_sac")
    model_path = next(c["path"] for c in cases if c["controller"] == controller)
    policy = SAC.load(model_path, device="cpu")
    with (OUTPUT / "run.log").open("w") as log:
        write_log(log, {"video_config": plan, "experiment_config": base,
                       "gazebo": subprocess.check_output(["/usr/bin/gz", "sim", "--versions"], text=True).strip(),
                       "model_sha256": hashlib.sha256(model_path.read_bytes()).hexdigest(),
                       "policy": f"冻结{controller}，确定性预测，不调用learn",
                       "capture": "异步捕获本程序新建的Gazebo窗口，非逐物理步渲染"},
                  [CONFIG, ROOT / plan["experiment_config"], Path(__file__),
                   ROOT / "src/sim_to_sim/gazebo.py", ROOT / "configs/vehicle.json",
                   ROOT / "models/four_wheel/model.sdf", ROOT / "models/four_wheel/FourWheelSystem.cc",
                   ROOT / "build/libFourWheelSystem.so"])
    print(f"结果：{OUTPUT}", flush=True)
    for scenario in plan["scenes"]:
        name, source, angle = scenario["name"], scenario["scene"], scenario["slope_deg"]
        folder=OUTPUT/name;folder.mkdir()
        settings=deepcopy(base_settings)
        settings.update(scene=source,gui=False)
        if "mass_ratio" in scenario:
            settings["scene"] = str(make_mass_scene(source, folder, scenario["mass_ratio"]))
        if "road_visual_colors" in plan:
            settings["scene"] = str(make_display_scene(ROOT/settings["scene"],folder,plan["road_visual_colors"],plan.get("road_grid")))
        scene=ROOT/settings['scene']
        world = ET.parse(scene).getroot().find('world')
        pose_text = (world.findtext("model[@name='four_wheel']/pose") if "mass_ratio" in scenario
                     else world.findtext('include/pose'))
        pose=list(map(float,pose_text.split()))
        camera_offset = scenario.get("camera_offset_m",offset)
        camera=gui_config(pose,folder,camera_offset)
        (folder/'config.json').write_text(json.dumps({'settings':settings,'controller':controller,
            'training_seed':plan['training_seed'],'model_path':str(model_path.relative_to(ROOT)),
            'model_sha256':hashlib.sha256(model_path.read_bytes()).hexdigest(),
            'source_scene':source,'source_scene_sha256':hashlib.sha256((ROOT/source).read_bytes()).hexdigest(),
            'nominal_slope_deg':angle,'mass_ratio':scenario.get('mass_ratio',1.0),
            'runtime_scene_sha256':hashlib.sha256(scene.read_bytes()).hexdigest()},indent=2)+'\n')
        print(f'PREPARING {name} -> {folder}',flush=True)
        bridge=GazeboFlat(settings,base['vehicle'],folder/'gazebo.log')
        recorder=None;capture_log=None;rows=[]
        try:
            speed=bridge.reset()
            inventory = subprocess.run(["xwininfo", "-root", "-tree"],capture_output=True,text=True).stdout
            old_windows = set(re.findall(r'(0x[0-9a-f]+) "Gazebo', inventory))
            gui_env={**os.environ,'DBUS_SESSION_BUS_ADDRESS':'unix:path=/dev/null','GSETTINGS_BACKEND':'memory',
                     'QT_SCALE_FACTOR':'1','QT_AUTO_SCREEN_SCALE_FACTOR':'0'}
            bridge.gui_process=subprocess.Popen(['/usr/bin/gz','sim','-g','--gui-config',str(camera)],
                 stdout=bridge.log,stderr=subprocess.STDOUT,env=gui_env,start_new_session=True)
            deadline=time.monotonic()+40
            window=None
            while time.monotonic()<deadline:
                inventory=subprocess.run(['xwininfo','-root','-tree'],capture_output=True,text=True).stdout
                windows=re.findall(r'\s+(0x[0-9a-f]+) "Gazebo[^"\n]*"[^\n]*?(\d+)x(\d+)\+',inventory)
                if windows:
                    candidates=[(int(w,16),int(width),int(height)) for w,width,height in windows if int(width)>700 and w not in old_windows]
                    if candidates:
                        window=max(candidates,key=lambda v:v[1]*v[2]);break
                if bridge.gui_process.poll() is not None:raise RuntimeError('GUI exited')
                time.sleep(.2)
            if window is None:raise RuntimeError('Gazebo window not found')
            # 只操作Gazebo自己的窗口；不抓取桌面或其他应用。
            import ctypes
            lib=ctypes.CDLL('libX11.so.6');lib.XOpenDisplay.restype=ctypes.c_void_p
            display=lib.XOpenDisplay(None)
            if display:
                lib.XMapRaised.argtypes=[ctypes.c_void_p,ctypes.c_ulong]
                lib.XFlush.argtypes=[ctypes.c_void_p]
                lib.XMapRaised(display,window[0]);lib.XFlush(display)
                lib.XCloseDisplay.argtypes=[ctypes.c_void_p]
                lib.XCloseDisplay(display)
            deadline=time.monotonic()+30
            while time.monotonic()<deadline:
                services=subprocess.run(['/usr/bin/gz','service','-l'],capture_output=True,text=True,timeout=5).stdout
                if '/gui/follow/offset' in services:break
                time.sleep(.3)
            camera_publisher = configure_camera(bridge.node,camera_offset,gain)
            time.sleep(2)
            print(f"{name}：视角已就绪，自动开始录制",flush=True)
            capture_log=(folder/'capture.log').open('w')
            capture=['gst-launch-1.0','-e','ximagesrc',f'xid={window[0]}','use-damage=false','show-pointer=false',
                     '!',f'video/x-raw,framerate={plan["fps"]}/1','!','videoscale','!','video/x-raw,width=1280,height=780',
                     '!','videoconvert','!','vp8enc','deadline=1','cpu-used=6','target-bitrate=3500000',
                     '!','webmmux','!', 'filesink',f'location={folder/"capture.webm"}']
            recorder=subprocess.Popen(capture,stdout=capture_log,stderr=subprocess.STDOUT,start_new_session=True)
            time.sleep(.4)
            if recorder.poll() is not None:raise RuntimeError('Capture failed')
            previous=0.;begin=time.monotonic()
            for step in range(round(settings["duration_s"]/dt)):
                target = settings["target_speed_m_s"]
                obs=np.array([speed,target,target-speed,previous],dtype=np.float32)
                action=float(policy.predict(obs,deterministic=True)[0][0])
                wall_before=time.monotonic()-begin
                sample=bridge.step(action)
                row={'command_time_s':round(step*dt,2),'time_s':round((step+1)*dt,2),
                     'speed_before_m_s':speed,'target_speed_m_s':target,'speed_m_s':sample['speed'],
                     'speed_error_m_s':target-sample['speed'],'action':action,'wall_time_s':time.monotonic()-begin,
                     'wall_command_s':wall_before,'drive_per_wheel_nm':sample['drive'],'brake_per_wheel_nm':sample['brake']}
                row.update(zip(('x_m','y_m','z_m','roll_rad','pitch_rad','yaw_rad'),sample['pose']))
                for j,w in enumerate(WHEELS):row.update({f'omega_{w}_rad_s':sample['state'][j+4],f'contact_{w}':sample['contact'][j]})
                rows.append(row);speed,previous=sample['speed'],action
                delay=(step+1)*dt-(time.monotonic()-begin)
                if delay>0:time.sleep(delay)
                if (step+1)%250==0:print(f'{name}: sim {row["time_s"]:.0f}s, actual speed {speed:.3f} m/s',flush=True)
            time.sleep(.3)
            print(f'RECORDED {name}: wall {time.monotonic()-begin:.2f}s',flush=True)
            (folder/'capture_timing.json').write_text(json.dumps({'record_start_lead_s':.4,'simulation_wall_duration_s':time.monotonic()-begin,'raw_capture_fps':plan['fps']},indent=2)+'\n')
        finally:
            if recorder is not None and recorder.poll() is None:
                os.killpg(recorder.pid,signal.SIGINT)
                try:recorder.wait(timeout=12)
                except subprocess.TimeoutExpired:os.killpg(recorder.pid,signal.SIGKILL);recorder.wait()
            if rows:write_csv(folder/'timeseries.csv',rows)
            bridge.close()
            if capture_log is not None:
                capture_log.close()
        print(f'FINISHED {name}',flush=True)
    print(f'ALL_RECORDINGS_COMPLETE {OUTPUT}',flush=True)


if __name__ == "__main__":
    main()
