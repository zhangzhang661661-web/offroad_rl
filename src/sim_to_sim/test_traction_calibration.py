"""原车固定扭矩牵引标定：测四轮接触力和轮速，不自动修改Python参数。"""
import argparse
from copy import deepcopy
import json
import math
import os
from pathlib import Path
import statistics
import subprocess
import tempfile
import xml.etree.ElementTree as ET

import yaml

from src.simple_vehicle.model import ROOT
from src.simple_vehicle.comparison_tools import write_csv, write_log
from .gazebo import GazeboFlat, WHEELS
from .friction_tools import surface_at
from src.longitudinal_control.mixed_friction.experiment import read_road
from gz.msgs10.contacts_pb2 import Contacts

CONFIG = ROOT / "configs/sim_to_sim/traction_calibration.yaml"


def make_scene(settings, mu, directory):
    """临时副本只设置路面mu，并添加观测传感器；原模型及碰撞几何不变。"""
    tree = ET.parse(ROOT / settings["scene"])
    world = tree.getroot().find("world")
    read_road(world)
    ground = world.find("model[@name='ground']/link[@name='ground_link']")
    for collision in ground.findall("collision"):
        for key in ("mu", "mu2"):
            collision.find(f"surface/friction/ode/{key}").text = str(mu)
    original = ET.parse(ROOT / "models/four_wheel/model.sdf").getroot().find("model")
    model = deepcopy(original)
    include = world.find("include")
    pose = ET.Element("pose")
    pose.text = include.findtext("pose")
    model.insert(0, pose)
    for wheel in WHEELS:
        link = model.find(f"link[@name='{wheel}']")
        sensor = ET.SubElement(link, "sensor", name="calibration_contact", type="contact")
        ET.SubElement(sensor, "always_on").text = "true"
        ET.SubElement(sensor, "update_rate").text = "1000"
        contact = ET.SubElement(sensor, "contact")
        ET.SubElement(contact, "collision").text = f"{wheel}_collision"
        ET.SubElement(contact, "topic").text = f"/calibration/{wheel}/contact"
    clean = deepcopy(model)
    clean.remove(clean.find("pose"))
    for link in clean.findall("link"):
        sensor = link.find("sensor[@name='calibration_contact']")
        if sensor is not None:
            link.remove(sensor)
    if ET.tostring(clean) != ET.tostring(original):
        raise ValueError("添加接触观测时意外改变车辆模型")
    world.remove(include)
    world.append(model)
    ET.SubElement(world, "plugin", filename="gz-sim-contact-system", name="gz::sim::systems::Contact")
    path = directory / "scene.sdf"
    tree.write(path, encoding="utf-8", xml_declaration=True)
    return path, read_road(world)


def contact_force(message, wheel):
    """返回作用于车轮的世界X、Z方向合力；数据无效时不填0。"""
    fx = normal = 0.0
    count = 0
    for contact in message.contact:
        first, second = contact.collision1.name, contact.collision2.name
        if first.split("::")[-1] == f"{wheel}_collision":
            side, other = 1, second
        elif second.split("::")[-1] == f"{wheel}_collision":
            side, other = 2, first
        else:
            return None, None, "无法识别车轮碰撞体"
        if ("ground" not in other.split("::") or len(contact.wrench) != len(contact.position)
                or len(contact.normal) != len(contact.wrench)):
            return None, None, "不是轮地接触或接触力字段不完整"
        if any(not all(math.isfinite(v) for v in (n.x, n.y, n.z))
               or abs(n.x) + abs(n.y) > 1e-5 or abs(abs(n.z) - 1) > 1e-5 for n in contact.normal):
            return None, None, "接触面不是水平顶面，不能直接用Fz作为支持力"
        for wrench in contact.wrench:
            body = wrench.body_1_wrench if side == 1 else wrench.body_2_wrench
            if not body.HasField("force"):
                return None, None, "缺少车轮接触力字段"
            force = body.force
            if not all(math.isfinite(v) for v in (force.x, force.y, force.z)) or force.z < -1e-6:
                return None, None, "车轮接触力无效或方向异常，未擅自翻转符号"
            fx += force.x
            normal += force.z
            count += 1
    return (fx, normal, "ok") if count else (None, None, "未报告带力的接触")


def run_case(settings, parameters, torque, scene, road, folder):
    bridge = GazeboFlat({**settings, "scene": str(scene)}, parameters, folder / "gazebo.log")
    contacts = {w: {} for w in WHEELS}
    callbacks, rows, force_rows = [], [], []

    def receive(wheel, message):
        ns = bridge.stamp(message)
        if ns is None:
            return
        force = contact_force(message, wheel)
        with bridge.condition:
            # 暂停时的同时间戳空消息不覆盖已收到的物理接触力。
            if ns not in contacts[wheel] or force[0] is not None:
                contacts[wheel][ns] = force
            bridge.condition.notify_all()

    try:
        for wheel in WHEELS:
            callback = lambda message, w=wheel: receive(w, message)
            callbacks.append(callback)
            topic = f"/calibration/{wheel}/contact"
            if not bridge.node.subscribe(Contacts, topic, callback):
                raise RuntimeError(f"接触订阅失败：{wheel}")
            bridge.topics.append(topic)
        bridge.reset()
        dt = settings["control_dt_s"]
        previous_speed = settings["initial_speed_m_s"]
        for i in range(round(settings["duration_s"] / dt)):
            command_time = i * dt
            drive = torque if settings["drive_start_s"] <= command_time < settings["drive_end_s"] else 0.0
            start = bridge.time_ns
            sample = bridge.step(drive / parameters["max_drive_nm"])
            ns = bridge.time_ns
            if ns / 1e9 >= settings["drive_start_s"]:
                bridge.wait(lambda: all(t in contacts[w] for w in WHEELS
                                        for t in range(start + bridge.physics_ns, ns + 1, bridge.physics_ns)))
            if surface_at(road, sample["pose"][0]) is None:
                raise RuntimeError("车辆超出标定道路")
            row = {"time_s": ns / 1e9, "command_time_s": round(command_time, 2),
                   "drive_per_wheel_nm": drive, "speed_m_s": sample["speed"],
                   "acceleration_m_s2": (sample["speed"] - previous_speed) / dt}
            row.update(zip(("x_m", "y_m", "z_m", "roll_rad", "pitch_rad", "yaw_rad"), sample["pose"]))
            with bridge.condition:
                for j, wheel in enumerate(WHEELS):
                    values = [contacts[wheel].get(t) for t in range(start + bridge.physics_ns, ns + 1, bridge.physics_ns)]
                    valid = [v for v in values if v is not None and v[0] is not None]
                    row.update({f"omega_{wheel}_rad_s": sample["state"][j + 4],
                                f"applied_{wheel}_nm": sample["state"][j],
                                f"slip_speed_{wheel}_m_s": parameters["wheel_radius_m"] * sample["state"][j + 4] - sample["speed"],
                                f"fx_{wheel}_n": statistics.mean(v[0] for v in valid) if valid else None,
                                f"normal_{wheel}_n": statistics.mean(v[1] for v in valid) if valid else None,
                                f"contact_{wheel}": sample["contact"][j],
                                f"force_samples_{wheel}": len(valid)})
            rows.append(row)
            previous_speed = sample["speed"]
    finally:
        bridge.close()
        if rows:
            write_csv(folder / "timeseries.csv", rows)
        with bridge.condition:
            for ns in range(bridge.physics_ns, bridge.time_ns + 1, bridge.physics_ns):
                row = {"time_s": ns / 1e9}
                for wheel in WHEELS:
                    fx, normal, status = contacts[wheel].get(ns, (None, None, "消息缺失"))
                    row.update({f"fx_{wheel}_n": fx, f"normal_{wheel}_n": normal, f"status_{wheel}": status})
                force_rows.append(row)
        if force_rows:
            write_csv(folder / "contact_forces.csv", force_rows)
    return rows


def summarize(rows, settings, mu, torque):
    selected = [r for r in rows if settings["measure_start_s"] <= r["time_s"] <= settings["measure_end_s"]]
    expected = round(settings["control_dt_s"] / .001)
    if not selected:
        raise RuntimeError("标定测量窗口为空")
    result = []
    for wheel in WHEELS:
        if any(r[f"force_samples_{wheel}"] != expected or r[f"normal_{wheel}_n"] <= 0 for r in selected):
            raise RuntimeError(f"{wheel}测量窗口内接触力不完整或支持力无效，请检查contact_forces.csv")
        if any(abs(r[f"applied_{wheel}_nm"] - torque) > 1e-4 for r in selected):
            raise RuntimeError(f"{wheel}实测轮端执行器扭矩与标定指令不符")
        fx = statistics.mean(r[f"fx_{wheel}_n"] for r in selected)
        normal = statistics.mean(r[f"normal_{wheel}_n"] for r in selected)
        slip_min = min(r[f"slip_speed_{wheel}_m_s"] for r in selected)
        result.append({"surface_mu": mu, "drive_per_wheel_nm": torque, "wheel": wheel,
                       "mean_fx_n": fx, "mean_normal_n": normal, "force_ratio": fx / normal,
                       "mean_slip_speed_m_s": statistics.mean(r[f"slip_speed_{wheel}_m_s"] for r in selected),
                       "minimum_slip_speed_m_s": slip_min,
                       "sustained_wheel_spin": slip_min > settings["slip_speed_threshold_m_s"]})
    return result


def calibration_candidates(records, settings):
    """仅报告持续滑移区间的实测力比及范围，不把未受限点当作最大系数。"""
    result = {}
    for mu in settings["surface_mu"]:
        wheels = {}
        for wheel in WHEELS:
            points = [r for r in records if r["surface_mu"] == mu and r["wheel"] == wheel]
            sliding = [r["force_ratio"] for r in points if r["sustained_wheel_spin"]]
            wheels[wheel] = {"sustained_spin_case_count": len(sliding),
                             "sliding_force_ratio_mean": statistics.mean(sliding) if sliding else None,
                             "sliding_force_ratio_min": min(sliding) if sliding else None,
                             "sliding_force_ratio_max": max(sliding) if sliding else None,
                             "maximum_observed_force_ratio": max(r["force_ratio"] for r in points),
                             "status": "有持续滑移，需比较不同扭矩下的力比" if sliding else "未测到牵引上限，系数待定"}
        result[str(mu)] = wheels
    return {"note": "这些是当前工况的实测滑移力比；不保证一个常数覆盖各轮或所有载荷，不自动回填Python配置。",
            "surfaces": result}


def main():
    settings = yaml.safe_load(CONFIG.read_text())
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--gui", action="store_true", help="逐组显示Gazebo，按终端提示开始")
    settings["gui"] = parser.parse_args().gui
    parameters = yaml.safe_load((ROOT / settings["vehicle_config"]).read_text())
    if (any(not 0 < t <= parameters["max_drive_nm"] for t in settings["drive_per_wheel_nm"])
            or parameters["physics_dt_s"] != .001
            or not 0 <= settings["drive_start_s"] < settings["measure_start_s"] < settings["measure_end_s"] < settings["drive_end_s"] <= settings["duration_s"]):
        raise ValueError("扭矩须在原车限幅内，测量窗口须位于驱动阶段，物理步长须为1ms")
    output = ROOT / settings["result_dir"]
    output.mkdir(parents=True, exist_ok=False)
    os.environ["GZ_SIM_RESOURCE_PATH"] = str(ROOT / "models")
    os.environ["GZ_SIM_SYSTEM_PLUGIN_PATH"] = str(ROOT / "build")
    sources = [CONFIG, ROOT / settings["vehicle_config"], ROOT / settings["scene"],
               ROOT / "models/four_wheel/model.sdf", ROOT / "models/four_wheel/FourWheelSystem.cc",
               ROOT / "build/libFourWheelSystem.so", Path(__file__), ROOT / "src/sim_to_sim/gazebo.py"]
    records = []
    with (output / "run.log").open("w") as log:
        write_log(log, {"settings": settings, "vehicle": parameters,
                       "gazebo": subprocess.check_output(["/usr/bin/gz", "sim", "--versions"], text=True).strip(),
                       "method": "固定扭矩开环；四轮支持力与纵向力直接读取接触消息，不使用扭矩/r代替；不改车、不提高限幅；无SAC训练"}, sources)
        for mu in settings["surface_mu"]:
            with tempfile.TemporaryDirectory(prefix="offroad-calibration-") as directory:
                scene, road = make_scene(settings, mu, Path(directory))
                log.write(json.dumps({"surface_mu": mu, "runtime_scene_sdf": scene.read_text()}, ensure_ascii=False) + "\n")
                for torque in settings["drive_per_wheel_nm"]:
                    os.environ["GZ_PARTITION"] = f"offroad_calibration_{os.getpid()}_{mu}_{torque}"
                    folder = output / f"mu_{mu:g}" / f"torque_{torque:g}nm"
                    folder.mkdir(parents=True)
                    print(f"标定 mu={mu:g}，每轮{torque:g} N·m", flush=True)
                    rows = run_case(settings, parameters, torque, scene, road, folder)
                    records.extend(summarize(rows, settings, mu, torque))
                    write_csv(output / "summary.csv", records)
                    log.write(f"完成 mu={mu:g}，每轮{torque:g} N·m\n")
                    log.flush()
        (output / "calibration.json").write_text(json.dumps(calibration_candidates(records, settings), ensure_ascii=False, indent=2) + "\n")
    print(f"结果：{output}。尚未修改Python系数，请先检查标定曲线。", flush=True)


if __name__ == "__main__":
    main()
