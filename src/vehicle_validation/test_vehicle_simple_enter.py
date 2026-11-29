#!/usr/bin/python3
"""四轮车的五项基础实验：Gazebo 连续运行，保存 CSV 和图片。

运行示例：/usr/bin/python3 src/vehicle_validation/test_vehicle_simple_enter.py drive --gui
带 --gui 时：窗口加载后按回车开始；指定仿真时间结束后保持窗口打开，手动关闭。
依赖当前项目的 four_wheel 模型、场景和已编译的 FourWheelSystem 插件。
"""

import argparse
import bisect
import csv
from datetime import datetime
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
WHEELS = ("fl", "fr", "rl", "rr")


def commands_for(test, t):
    """输入当前仿真时间，返回每个轮子的驱动、制动扭矩。"""
    if test in ("rest", "slope") or t < 2:
        return 0.0, 0.0
    if test == "brake" and t >= 5:
        return 0.0, 1.0
    return 1.0, 0.0


def make_world(test, mass_factor, folder):
    """选择平地/坡道；变质量时只制作临时场景，不改原模型。"""
    path = ROOT / ("scenes/slope/slope.sdf" if test == "slope" else "scenes/flat/flat.sdf")
    tree = ET.parse(path)
    world = tree.getroot().find("world")
    normal = [float(v) for v in world.findtext(
        "model[@name='ground']/link/collision/geometry/plane/normal").split()]

    if test == "mass":
        model = ET.parse(ROOT / "models/four_wheel/model.sdf").getroot().find("model")
        inertial = model.find("link[@name='chassis']/inertial")
        mass = inertial.find("mass")
        mass.text = str(float(mass.text) * mass_factor)
        for item in inertial.find("inertia"):
            item.text = str(float(item.text) * mass_factor)
        include = world.find("include")
        ET.SubElement(model, "pose").text = include.findtext("pose")
        world.remove(include)
        world.append(model)
        path = Path(folder) / "mass.sdf"
        tree.write(path, encoding="unicode", xml_declaration=True)
    return path, normal


def simulate(test, mass_factor, gui_enabled, config):
    """最重要的部分：运行仿真、发送力矩、接收实际状态。"""
    from gz.transport13 import Node
    from gz.msgs10.double_pb2 import Double
    from gz.msgs10.empty_pb2 import Empty
    from gz.msgs10.float_v_pb2 import Float_V
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.msgs10.scene_pb2 import Scene
    from gz.msgs10.twist_pb2 import Twist
    from gz.math7 import Pose3d, Quaterniond, Vector3d

    duration = 9 if test == "brake" else 5
    # 一次测试使用独立通信空间，避免其他 Gazebo 窗口干扰。
    env = os.environ.copy()
    env["GZ_PARTITION"] = f"offroad_{test}_{os.getpid()}_{mass_factor}"
    env["GZ_SIM_RESOURCE_PATH"] = str(ROOT / "models")
    env["GZ_SIM_SYSTEM_PLUGIN_PATH"] = str(ROOT / "build")
    os.environ["GZ_PARTITION"] = env["GZ_PARTITION"]

    with tempfile.TemporaryDirectory(prefix="offroad-case-") as tmp:
        world_path, ground = make_world(test, mass_factor, tmp)
        normal = Vector3d(*ground)
        wheel_model = ET.parse(ROOT / "models/four_wheel/model.sdf").getroot().find("model")
        cylinder = wheel_model.find("link[@name='fl']/collision/geometry/cylinder")
        radius = float(cylinder.findtext("radius"))
        width = float(cylinder.findtext("length"))
        node = Node()
        position_data, speed_data, torque_data = {}, {}, {}
        sent_commands = []
        latest_sim_ns = 0
        next_command_time = -1
        last_command = None

        def timestamp(msg):
            return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nsec

        # Gazebo 会调用这些函数。这里记录真实仿真数据，而不是自己计算运动。
        publishers = [node.advertise(f"/four_wheel/{wheel}/{kind}_nm", Double)
                      for kind in ("drive", "brake") for wheel in WHEELS]

        def receive_speed(msg):
            nonlocal next_command_time, last_command, latest_sim_ns
            ns = timestamp(msg)
            speed_data[ns] = msg
            latest_sim_ns = max(latest_sim_ns, ns)
            drive, brake = commands_for(test, ns / 1e9)
            if ns >= next_command_time or last_command != (drive, brake):
                for pub, value in zip(publishers, [drive] * 4 + [brake] * 4):
                    pub.publish(Double(data=value))
                sent_commands.append((ns, drive, brake))
                next_command_time = ns + 20_000_000  # 每 0.02 仿真秒刷新，防止指令超时。
                last_command = (drive, brake)

        def receive_torque(msg):
            if msg.HasField("header") and msg.header.HasField("stamp"):
                torque_data[timestamp(msg)] = list(msg.data)

        topics = [
            (Pose_V, "/world/stage2/pose/info", lambda msg: position_data.__setitem__(timestamp(msg), msg)),
            (Twist, "/four_wheel/body_twist", receive_speed),
            (Float_V, "/four_wheel/applied_state", receive_torque),
        ]
        for message_type, topic, callback in topics:
            if not node.subscribe(message_type, topic, callback):
                raise RuntimeError(f"无法订阅 {topic}")

        # 不使用 --iterations 自动结束服务端：到时间后暂停，GUI 由用户关闭。
        server = subprocess.Popen(
            ["gz", "sim", "-s", "--seed", str(config["seed"]),
             "-v", "2", str(world_path)],
            env=env, start_new_session=True)
        gui = None
        vehicle = None
        link_ids = None
        try:
            # 获取每个模型部件的 ID，后续才能读取正确的位姿。
            for _ in range(50):
                ok, scene = node.request("/world/stage2/scene/info", Empty(), Empty, Scene, 300)
                if ok:
                    vehicle = next((m for m in scene.model if m.name == "four_wheel"), None)
                    if vehicle:
                        link_ids = {link.name: link.id for link in vehicle.link}
                        break
                if server.poll() is not None:
                    break
                time.sleep(.1)
            if vehicle is None:
                raise RuntimeError("找不到 four_wheel 模型，请检查场景和插件。")

            if gui_enabled:
                # 保留原程序针对当前电脑 Qt GUI 退出问题的环境设置。
                gui_env = {**env, "DBUS_SESSION_BUS_ADDRESS": "unix:path=/dev/null",
                           "GSETTINGS_BACKEND": "memory"}
                gui = subprocess.Popen(["gz", "sim", "-g"],
                                       env=gui_env, start_new_session=True)
                for _ in range(300):
                    if "/gui/move_to" in node.service_list():
                        break
                    if gui.poll() is not None:
                        raise RuntimeError("Gazebo GUI 启动失败。")
                    time.sleep(.1)
                else:
                    raise RuntimeError("Gazebo GUI 加载超时。")

            # 等待初始状态到达，再开始连续仿真。
            for _ in range(500):
                if 0 in speed_data and 0 in torque_data:
                    break
                if server.poll() is not None:
                    raise RuntimeError("Gazebo 服务端提前退出。")
                time.sleep(.02)
            else:
                raise RuntimeError("没有初始数据，请确认 FourWheelSystem 已重新编译。")

            # 每次控制都是一次请求；不是每 0.1 秒暂停一次的分段仿真。
            def set_pause(paused):
                request = "pause: true" if paused else "pause: false"
                command = ["gz", "service", "--service", "/world/stage2/control",
                           "--reqtype", "gz.msgs.WorldControl", "--reptype", "gz.msgs.Boolean",
                           "--timeout", "5000", "--req", request]
                reply = subprocess.run(command, env=env, capture_output=True,
                                       text=True, check=True, timeout=10)
                if "data: true" not in reply.stdout:
                    raise RuntimeError("Gazebo 控制失败：" + reply.stdout)

            if gui_enabled:
                print(f"Gazebo 已加载：{test}，整车 "
                      f"{config['chassis_mass']*mass_factor + 4*config['wheel_mass']:g} kg。")
                input("回到此终端，按 Enter 开始连续仿真（请勿在 GUI 里提前点击播放）：")
                if gui.poll() is not None:
                    raise RuntimeError("Gazebo 窗口已关闭，无法开始测试。")

            set_pause(False)
            print(f"开始连续仿真：预计运行 {duration} 仿真秒。", flush=True)

            # 根据 Gazebo 的仿真时间判断是否完成，而不是墙上时钟时间。
            end_time_ns = duration * 1_000_000_000
            deadline = time.monotonic() + 90
            while latest_sim_ns < end_time_ns:
                if server.poll() is not None:
                    raise RuntimeError("Gazebo 服务端提前退出。")
                if time.monotonic() > deadline:
                    raise RuntimeError("仿真运行超时。")
                time.sleep(.01)

            # 达到实验时长后只暂停物理仿真，不关闭窗口或服务端。
            set_pause(True)
            time.sleep(.2)  # 接收最后一批通信消息。
            print(f"仿真已到 {duration} 秒，现已暂停。", flush=True)
            if gui is not None and gui.poll() is None:
                print("Gazebo 窗口将保持打开；观察完毕后，点击窗口右上角 × 关闭。", flush=True)
                print("关闭窗口后，程序将保存本次数据并继续后续步骤。", flush=True)
                gui.wait()  # 用户决定什么时候关闭，不自动关闭 GUI。
        finally:
            # 异常情况下才主动关闭 GUI；正常运行会在上面等用户手动关闭。
            for process in (gui, server):
                if process is not None and process.poll() is None:
                    os.killpg(process.pid, signal.SIGINT)
                    try:
                        process.wait(timeout=10)
                    except subprocess.TimeoutExpired:
                        os.killpg(process.pid, signal.SIGKILL)
                        process.wait()
            for _, topic, _ in topics:
                node.unsubscribe(topic)

        if server.returncode != 0:
            raise RuntimeError(f"Gazebo 物理服务端退出异常：{server.returncode}")
        if gui is not None and gui.returncode != 0:
            print(f"注意：GUI 退出码 {gui.returncode}，但车辆仿真数据仍可单独检查。")

        def to_pose(msg):
            p, q = msg.position, msg.orientation
            return Pose3d(Vector3d(p.x, p.y, p.z), Quaterniond(q.w, q.x, q.y, q.z))

        # 用同一个仿真时间戳匹配位置、速度和力矩，避免把不同时间的数据混在一起。
        times = sorted(position_data.keys() & speed_data.keys() & torque_data.keys())
        send_times = [x[0] for x in sent_commands]
        rows = []
        for ns in times:
            if not 0 < ns <= duration * 1_000_000_000:
                continue
            states = torque_data[ns]
            if len(states) != 8 or not sent_commands:
                continue
            pose_by_id = {p.id: p for p in position_data[ns].pose}
            if any(i not in pose_by_id for i in (vehicle.id, *link_ids.values())):
                continue
            model_pose = to_pose(pose_by_id[vehicle.id])
            chassis = model_pose * to_pose(pose_by_id[link_ids["chassis"]])
            speed = speed_data[ns].linear
            angle = chassis.rot().euler()
            event = sent_commands[max(0, bisect.bisect_right(send_times, ns) - 1)]
            mass = config["chassis_mass"] * mass_factor + 4 * config["wheel_mass"]
            row = {
                "time_s": ns / 1e9, "total_mass_kg": mass,
                "x_m": chassis.pos().x(), "z_m": chassis.pos().z(),
                "vx_body_m_s": speed.x, "vz_body_m_s": speed.z,
                "roll_rad": angle.x(), "pitch_rad": angle.y(),
                "drive_sent_nm": event[1], "brake_sent_nm": event[2],
            }
            for i, wheel in enumerate(WHEELS):
                row[wheel + "_applied_nm"] = states[i]  # 实际传给轮关节的扭矩。
                row[wheel + "_omega_rad_s"] = states[4 + i]
                wheel_pose = model_pose * to_pose(pose_by_id[link_ids[wheel]])
                # 在静置实验中，计算每个圆柱车轮底部离地的高度。
                axis_z = wheel_pose.rot().rotate_vector(Vector3d(0, 0, 1)).z()
                bottom = radius * math.sqrt(max(0, 1 - axis_z**2)) + width / 2 * abs(axis_z)
                row[wheel + "_bottom_z_m"] = wheel_pose.pos().z() - bottom
                axis = wheel_pose.rot().rotate_vector(Vector3d(0, 0, 1))
                a = normal.dot(axis)
                extent = radius * math.sqrt(max(0, 1 - a*a)) + width / 2 * abs(a)
                row[wheel + "_ground_clearance_m"] = normal.dot(wheel_pose.pos()) - extent
            rows.append(row)

        if len(rows) < 3:
            raise RuntimeError("有效同步数据太少，请检查 /four_wheel/applied_state 话题。")
        if rows[-1]["time_s"] < duration - .05:
            raise RuntimeError("仿真数据不完整：没有采集到末尾时刻。")
        return rows


def save_results(rows, test, directory):
    """把数据写成 CSV，再画出本次实验的四幅曲线。"""
    import numpy as np
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    directory.mkdir(parents=True, exist_ok=True)
    fig, axes = plt.subplots(4, 1, figsize=(10, 10), sharex=True)
    masses = sorted(set(row["total_mass_kg"] for row in rows))
    for mass in masses:
        case = [r for r in rows if r["total_mass_kg"] == mass]
        t = np.array([r["time_s"] for r in case])
        v = np.array([r["vx_body_m_s"] for r in case])
        a = np.gradient(v, t)  # 加速度 = 真实速度对时间的数值导数。
        for r, value in zip(case, a):
            r["ax_body_m_s2"] = float(value)
        name = f"{mass:g} kg" if test == "mass" else None
        if test == "rest":
            axes[0].plot(t, [r["z_m"] for r in case])
            axes[1].plot(t, [r["vz_body_m_s"] for r in case])
            axes[2].plot(t, [math.degrees(r["roll_rad"]) for r in case], label="roll")
            axes[2].plot(t, [math.degrees(r["pitch_rad"]) for r in case], label="pitch")
            for wheel in WHEELS:
                axes[3].plot(t, [1000 * r[wheel + "_bottom_z_m"] for r in case], label=wheel)
        else:
            axes[0].plot(t, v, label=name)
            axes[1].plot(t, a, label=name)
            if test == "mass":
                axes[2].plot(t, [r["fl_applied_nm"] for r in case], label=name)
            else:
                for wheel in WHEELS:
                    axes[2].plot(t, [r[wheel + "_applied_nm"] for r in case], label=wheel)
            axes[3].plot(t, [math.degrees(r["pitch_rad"]) for r in case],
                         label=(name + " pitch" if name else "pitch"))
            axes[3].plot(t, [math.degrees(r["roll_rad"]) for r in case],
                         label=(name + " roll" if name else "roll"))

    labels = (["Chassis height (m)", "Vertical velocity (m/s)",
               "Attitude (deg)", "Wheel bottom (mm)"] if test == "rest" else
              ["Longitudinal speed (m/s)", "Acceleration (m/s²)",
               "Wheel torque (N m)", "Attitude (deg)"])
    for ax, label in zip(axes, labels):
        ax.set_ylabel(label)
        ax.grid(True, alpha=.3)
        if ax.get_legend_handles_labels()[0]:
            ax.legend(loc="best")
        if test not in ("rest", "slope"):
            ax.axvline(2, color="gray", linestyle=":")
        if test == "brake":
            ax.axvline(5, color="gray", linestyle=":")
    axes[-1].set_xlabel("Simulation time (s)")
    fig.tight_layout()
    fig.savefig(directory / "curves.png", dpi=150)
    plt.close(fig)

    # CSV 同时保存指令、真实速度、计算得到的加速度和车身姿态。
    with (directory / "timeseries.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)



def quick_check(rows, test):
    """只做几项最基本的物理检查；详细数据以 CSV 为准。"""
    groups = sorted(set(row["total_mass_kg"] for row in rows))
    results = []
    for mass in groups:
        case = [r for r in rows if r["total_mass_kg"] == mass]
        final_speed = case[-1]["vx_body_m_s"]
        penetration = min(r[w + "_ground_clearance_m"] for r in case for w in WHEELS)
        results.append((f"{mass:g} kg 无明显穿地", penetration >= -.002))
        if test == "rest":
            results.append(("静置后车速接近零", max(abs(r["vx_body_m_s"]) for r in case if r["time_s"] >= 2) < .01))
        elif test == "slope":
            results.append(("坡道上向后下滑", final_speed < -.2))
        else:
            results.append((f"{mass:g} kg 驱动后向前运动", next(r["vx_body_m_s"] for r in reversed(case) if r["time_s"] <= 5) > .5))
            if test == "brake":
                results.append(("制动后速度下降", abs(final_speed) < .15))
    if test == "mass" and len(groups) == 2:
        cases = [[r for r in rows if r["total_mass_kg"] == m] for m in groups]
        results.append(("重车加速更慢", cases[1][-1]["vx_body_m_s"] < cases[0][-1]["vx_body_m_s"]))
    for label, ok in results:
        print(("通过：" if ok else "请检查：") + label)


def main():
    parser = argparse.ArgumentParser(description="四轮车连续仿真：GUI 加载后按回车开始，结束后手动关闭窗口")
    parser.add_argument("test", choices=("rest", "drive", "brake", "mass", "slope"))
    parser.add_argument("--gui", action="store_true", help="显示 Gazebo 窗口：按回车开始，结束后手动关闭")
    args = parser.parse_args()
    if not (ROOT / "build/libFourWheelSystem.so").exists():
        parser.error("请先运行 bash scripts/vehicle_validation/build.sh")
    config = json.loads((ROOT / "configs/vehicle.json").read_text())
    output = ROOT / "results" / "vehicle_validation" / args.test / datetime.now().strftime("%Y%m%d_%H%M%S")

    rows = []
    for factor in ((1, 2) if args.test == "mass" else (1,)):
        mass = config["chassis_mass"] * factor + 4 * config["wheel_mass"]
        print(f"开始 {args.test} 实验：整车 {mass:g} kg")
        rows.extend(simulate(args.test, factor, args.gui, config))
    save_results(rows, args.test, output)
    quick_check(rows, args.test)
    print(f"完成。CSV：{output / 'timeseries.csv'}")
    print(f"完成。图片：{output / 'curves.png'}")


if __name__ == "__main__":
    main()
