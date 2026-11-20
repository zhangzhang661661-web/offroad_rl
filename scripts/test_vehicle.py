#!/usr/bin/python3
"""Run the five basic vehicle physics checks using existing Gazebo interfaces."""
import argparse
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import threading
import time
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "results/rest"
TEST = "rest"
WHEELS = ("fl", "fr", "rl", "rr")


def plot():
    # Reuse the installed plotting interpreter. Its cache exists only temporarily.
    with tempfile.TemporaryDirectory(prefix="offroad-plot-") as cache:
        os.environ["MPLCONFIGDIR"] = cache
        # Use system fc-list; the active Conda environment has older fontconfig.
        os.environ["PATH"] = "/usr/bin:/bin"
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        import numpy as np
        data = np.genfromtxt(OUT / "timeseries.csv", delimiter=",", names=True)
        t = data["time_s"]
        fig, axes = plt.subplots(4, 1, figsize=(10, 10), sharex=True)
        if TEST in ("brake", "mass", "slope"):
            for mass in np.unique(data["total_mass_kg"]):
                sample = data[data["total_mass_kg"] == mass]
                label = f"{mass:g} kg"
                axes[0].plot(sample["time_s"], sample["vx_body_m_s"], label=label)
                axes[1].plot(sample["time_s"], sample["ax_body_m_s2"], label=label)
                for wheel in WHEELS:
                    axes[2].plot(sample["time_s"], sample[wheel+"_applied_nm"], ".", label=label+" "+wheel)
                for angle in ("roll", "pitch"):
                    axes[3].plot(sample["time_s"], np.degrees(sample[angle+"_rad"]), label=label+" "+angle)
            for ax, label in zip(axes, ("Longitudinal speed (m/s)", "Velocity derivative (m/s²)",
                                       "Endpoint actuator torque (N m)", "Attitude (deg)")):
                ax.set_ylabel(label)
                ax.legend(loc="best")
            lower = min(0, data["ax_body_m_s2"].min())
            upper = max(0, data["ax_body_m_s2"].max())
            padding = max(.05, .1 * (upper - lower))
            axes[1].set_ylim(lower - padding, upper + padding)
            axes[1].ticklabel_format(axis="y", style="plain", useOffset=False)
            lower_angle = min(-.1, np.degrees(data["pitch_rad"]).min(), np.degrees(data["roll_rad"]).min())
            upper_angle = max(.1, np.degrees(data["pitch_rad"]).max(), np.degrees(data["roll_rad"]).max())
            axes[3].set_ylim(lower_angle - .05, upper_angle + .05)
            axes[3].set_xlabel("Simulation time (s)")
        elif TEST == "drive":
            axes[0].plot(t, data["vx_body_m_s"])
            axes[0].set_ylabel("Longitudinal velocity (m/s)")
            axes[1].plot(t, data["ax_body_m_s2"])
            axes[1].set_ylabel("Velocity derivative (m/s²)")
            for wheel in WHEELS:
                axes[2].step(t, data[wheel + "_applied_nm"], where="post", label=wheel)
            axes[2].set_ylabel("Actuator torque (N m)")
            for angle in ("roll", "pitch"):
                axes[3].plot(t, data[angle + "_rad"] * 180 / math.pi, label=angle)
            axes[3].set_ylabel("Attitude (deg)")
            axes[3].set_xlabel("Simulation time (s)")
        else:
            axes[0].plot(t, data["z_m"])
            axes[0].set_ylabel("Chassis height (m)")
            axes[1].plot(t, data["speed_m_s"], label="Speed")
            axes[1].plot(t, data["vz_body_m_s"], label="Body vertical velocity")
            axes[1].set_ylabel("Velocity (m/s)")
            for angle in ("roll", "pitch", "yaw"):
                axes[2].plot(t, data[angle + "_rad"] * 180 / math.pi, label=angle)
            axes[2].set_ylabel("Attitude (deg)")
            for wheel in WHEELS:
                axes[3].plot(t, data[wheel + "_bottom_z_m"] * 1000, label=wheel)
            axes[3].axhline(-2, color="red", linestyle="--", label="Failure threshold")
            axes[3].set_ylabel("Wheel bottom (mm)")
            axes[3].set_xlabel("Simulation time (s)")
        for ax in axes:
            ax.grid(True, alpha=0.3)
            if TEST != "slope":
                ax.axvline(2, color="gray", linestyle=":")
            if TEST == "brake":
                ax.axvline(5, color="gray", linestyle=":")
        for ax in axes[1:]:
            if ax.get_legend_handles_labels()[0]:
                ax.legend(loc="best")
        fig.tight_layout()
        fig.savefig(OUT / "curves.png", dpi=150)
        plt.close(fig)


def main(mass_factor=1):
    from gz.transport13 import Node
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.msgs10.twist_pb2 import Twist
    from gz.msgs10.double_v_pb2 import Double_V
    from gz.msgs10.double_pb2 import Double
    from gz.msgs10.empty_pb2 import Empty
    from gz.msgs10.scene_pb2 import Scene
    from gz.math7 import Pose3d, Quaterniond, Vector3d

    if any(OUT.glob("*")):
        raise RuntimeError(f"{OUT} already contains results. Preserve them before rerunning.")
    if not (ROOT / "build/libFourWheelSystem.so").exists():
        raise RuntimeError("Build the existing plugin first with bash scripts/build.sh")

    stepped = TEST != "rest"
    extended = TEST in ("brake", "mass", "slope")
    duration = 9 if TEST == "brake" else 5
    drive_nm = 1.0
    brake_nm = 1.0
    config = json.loads((ROOT / "configs/vehicle.json").read_text())
    if stepped and not (drive_nm <= config["max_drive_nm"] and .1 < config["command_timeout_sim_s"]):
        raise RuntimeError("Test torque or refresh interval exceeds actuator limits.")
    if TEST == "brake" and brake_nm > config["max_brake_nm"]:
        raise RuntimeError("Brake command exceeds actuator limit.")
    model_path = ROOT / "models/four_wheel/model.sdf"
    model = ET.parse(model_path).getroot().find("model")
    cylinders = {}
    for wheel in WHEELS:
        collision = model.find(f"link[@name='{wheel}']/collision")
        if collision.find("pose") is not None:
            raise RuntimeError("This test expects collision frames coincident with wheel links.")
        cylinder = collision.find("geometry/cylinder")
        cylinders[wheel] = (float(cylinder.findtext("radius")),
                            float(cylinder.findtext("length")))
    world_path = ROOT / "scenes/flat/flat.sdf"
    if TEST == "slope":
        world_path = ROOT / "scenes/slope/slope.sdf"
    world_tree = ET.parse(world_path)
    world = world_tree.getroot().find("world")
    temporary = tempfile.TemporaryDirectory(prefix="offroad-mass-") if TEST == "mass" else None
    if temporary:
        inertial = model.find("link[@name='chassis']/inertial")
        mass_element = inertial.find("mass")
        mass_element.text = str(float(mass_element.text) * mass_factor)
        for element in inertial.find("inertia"):
            element.text = str(float(element.text) * mass_factor)
        include = world.find("include")
        ET.SubElement(model, "pose").text = include.findtext("pose")
        world.remove(include)
        world.append(model)
        world_path = Path(temporary.name) / "mass.sdf"
        world_tree.write(world_path, encoding="unicode", xml_declaration=True)
    ground = world.find("model[@name='ground']")
    if ground.find("pose") is not None or ground.find("link/pose") is not None:
        raise RuntimeError("This test expects the baseline ground frame at world origin.")
    normal_values = [float(x) for x in ground.findtext("link/collision/geometry/plane/normal").split()]
    normal = Vector3d(*normal_values)
    slope_rad = math.atan2(-normal.x(), normal.z())
    if TEST != "slope":
        assert normal_values == [0, 0, 1]
    step = float(world.findtext("physics/max_step_size"))
    iterations = round(duration / step)

    # Isolate this owned server from GUI sessions and other command publishers.
    os.environ["GZ_PARTITION"] = f"offroad_{TEST}_{os.getpid()}"
    env = os.environ.copy()
    env["GZ_SIM_RESOURCE_PATH"] = str(ROOT / "models")
    env["GZ_SIM_SYSTEM_PLUGIN_PATH"] = str(ROOT / "build")
    node = Node()
    poses, velocities, torques, commands = {}, {}, [], []
    logs = []
    endpoint_torques = {}
    publishers = [node.advertise(f"/four_wheel/{w}/drive_nm", Double) for w in WHEELS] if stepped else []
    brake_publishers = [node.advertise(f"/four_wheel/{w}/brake_nm", Double) for w in WHEELS] if TEST == "brake" else []
    def stamp(msg):
        return msg.header.stamp.sec * 1000000000 + msg.header.stamp.nsec

    def on_pose(msg):
        poses[stamp(msg)] = msg

    def on_velocity(msg):
        velocities[stamp(msg)] = msg

    node.subscribe(Pose_V, "/world/stage2/pose/info", on_pose)
    node.subscribe(Twist, "/four_wheel/body_twist", on_velocity)
    node.subscribe(Double_V, "/four_wheel/applied_nm",
                   lambda msg: torques.append(tuple(msg.data)))
    node.subscribe(Double_V, "/four_wheel/accepted_commands",
                   lambda msg: commands.append(tuple(msg.data)))
    server = subprocess.Popen(
        ["gz", "sim", "-s", "--seed", str(config["seed"]), "-v", "2", str(world_path)],
        env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
        text=True, start_new_session=True)
    reader = threading.Thread(target=lambda: logs.extend(server.stdout), daemon=True)
    reader.start()
    gui = None
    simulation_complete = False
    try:
        scene = None
        for _ in range(20):
            ok, response = node.request("/world/stage2/scene/info", Empty(),
                                        Empty, Scene, 500)
            if ok:
                scene = response
                break
            if server.poll() is not None:
                raise RuntimeError("Gazebo exited during startup.")
            time.sleep(0.2)
        if scene is None:
            raise RuntimeError("Scene service unavailable.")
        vehicle = next(m for m in scene.model if m.name == "four_wheel")
        link_ids = {link.name: link.id for link in vehicle.link}
        assert all(name in link_ids for name in ("chassis", *WHEELS))
        if args.gui:
            # Qt 5.15's desktop AT-SPI bridge crashes while destroying QML items.
            # Isolate only this GUI from desktop D-Bus; use temporary preferences.
            gui_env = {**env, "DBUS_SESSION_BUS_ADDRESS": "unix:path=/dev/null",
                       "GSETTINGS_BACKEND": "memory"}
            gui = subprocess.Popen(["gz", "sim", "-g"], env=gui_env, start_new_session=True)
            input("Gazebo 窗口加载后，回到此终端按 Enter 开始测试。播放/暂停由脚本控制。")
            if gui.poll() is not None:
                raise RuntimeError("Gazebo GUI exited before the test started.")
        time.sleep(0.5)
        def advance(target_ns, count):
            response = subprocess.run([
                "gz", "service", "--service", "/world/stage2/control",
                "--reqtype", "gz.msgs.WorldControl", "--reptype", "gz.msgs.Boolean",
                "--timeout", "5000", "--req", f"pause: true multi_step: {count}"],
                env=env, capture_output=True, text=True, timeout=10, check=True)
            if "data: true" not in response.stdout:
                raise RuntimeError("Stepping request failed: " + response.stdout)
            deadline = time.monotonic() + 30
            while max(velocities, default=0) < target_ns:
                if time.monotonic() > deadline or server.poll() is not None:
                    raise RuntimeError("Target simulation time was not received.")
                time.sleep(.01)

        if stepped:
            for endpoint in range(1, duration * 10 + 1):
                target_ns = endpoint * 100_000_000
                value = drive_nm if endpoint > 20 else 0.0
                braking = brake_nm if TEST == "brake" and endpoint > 50 else 0.0
                if braking or TEST == "slope":
                    value = 0.0
                # Pausing preserves physical state. Refresh before each 0.1 s segment.
                for _ in range(3):
                    for publisher in publishers:
                        publisher.publish(Double(data=value))
                    for publisher in brake_publishers:
                        publisher.publish(Double(data=braking))
                    time.sleep(.02)
                advance(target_ns, round(.1 / step))
                # Paused PostUpdate republishes the last SetForce values.
                # Require fresh, stable replies and an exact endpoint pose.
                previous = len(torques)
                deadline = time.monotonic() + 5
                while len(torques) < previous + 3 or target_ns not in poses:
                    if time.monotonic() > deadline:
                        raise RuntimeError("Endpoint pose/torque feedback unavailable.")
                    time.sleep(.01)
                samples = torques[-3:]
                if any(len(x) != 4 or x != samples[0] for x in samples):
                    raise RuntimeError("Endpoint actuator feedback is not stable.")
                endpoint_torques[target_ns] = samples[-1]
                if endpoint == 20 and TEST != "slope":
                    v = velocities[target_ns].linear
                    if not extended and math.sqrt(v.x*v.x + v.y*v.y + v.z*v.z) > .01:
                        raise RuntimeError("Vehicle has not settled before drive.")
        else:
            advance(5_000_000_000, iterations)
            time.sleep(.3)
        simulation_complete = True
    finally:
        if gui is not None:
            if simulation_complete and gui.poll() is None:
                print("物理仿真已结束。请用窗口右上角 × 关闭 Gazebo，随后保存测试报告。", flush=True)
                gui.wait()
            elif gui.poll() is None:
                gui.terminate()
                try:
                    gui.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(gui.pid, signal.SIGKILL)
                    gui.wait()
        if server.poll() is None:
            os.killpg(server.pid, signal.SIGINT)
            try:
                server.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(server.pid, signal.SIGKILL)
                server.wait()
        reader.join(timeout=2)
        if temporary:
            temporary.cleanup()

    def pose(msg):
        p, q = msg.position, msg.orientation
        return Pose3d(Vector3d(p.x, p.y, p.z), Quaterniond(q.w, q.x, q.y, q.z))

    rows = []
    previous_wheels = {}
    for ns in sorted(poses.keys() & velocities.keys()):
        if stepped and ns not in endpoint_torques:
            continue
        if not 0 < ns <= duration * 1_000_000_000:
            continue
        by_id = {p.id: p for p in poses[ns].pose}
        if not all(i in by_id for i in (vehicle.id, *link_ids.values())):
            continue
        model_pose = pose(by_id[vehicle.id])
        chassis = model_pose * pose(by_id[link_ids["chassis"]])
        v = velocities[ns]
        angles = chassis.rot().euler()
        row = dict(time_s=ns / 1e9, x_m=chassis.pos().x(),
                   y_m=chassis.pos().y(), z_m=chassis.pos().z(),
                   vx_body_m_s=v.linear.x, vy_body_m_s=v.linear.y,
                   vz_body_m_s=v.linear.z,
                   speed_m_s=math.sqrt(v.linear.x**2 + v.linear.y**2 + v.linear.z**2),
                   wx_body_rad_s=v.angular.x, wy_body_rad_s=v.angular.y,
                   wz_body_rad_s=v.angular.z,
                   roll_rad=angles.x(), pitch_rad=angles.y(), yaw_rad=angles.z())
        if extended:
            chassis_mass = config["chassis_mass"] * mass_factor
            total_mass = chassis_mass + 4 * config["wheel_mass"]
            phase = 0 if ns <= 2_000_000_000 else 1
            if TEST == "brake" and ns > 5_000_000_000:
                phase = 2
            if TEST == "slope":
                phase = 3
            row.update(chassis_mass_kg=chassis_mass, total_mass_kg=total_mass,
                       slope_deg=math.degrees(slope_rad), phase=phase,
                       ground_normal_height_m=normal.dot(chassis.pos()))
        for wheel in WHEELS:
            wheel_pose = model_pose * pose(by_id[link_ids[wheel]])
            axis_z = wheel_pose.rot().rotate_vector(Vector3d(0, 0, 1)).z()
            radius, length = cylinders[wheel]
            extent = radius * math.sqrt(max(0, 1 - axis_z**2)) + length / 2 * abs(axis_z)
            row[wheel + "_center_z_m"] = wheel_pose.pos().z()
            row[wheel + "_bottom_z_m"] = wheel_pose.pos().z() - extent
            row[wheel + "_drive_command_nm"] = drive_nm if TEST == "drive" and ns > 2_000_000_000 else 0
            if TEST == "drive":
                row[wheel + "_applied_nm"] = endpoint_torques[ns][WHEELS.index(wheel)]
            row[wheel + "_brake_command_nm"] = 0
            if extended:
                row[wheel + "_drive_command_nm"] = drive_nm if phase == 1 else 0
                row[wheel + "_brake_command_nm"] = brake_nm if phase == 2 else 0
                row[wheel + "_applied_nm"] = endpoint_torques[ns][WHEELS.index(wheel)]
                axis_normal = normal.dot(wheel_pose.rot().rotate_vector(Vector3d(0, 0, 1)))
                extent = radius * math.sqrt(max(0, 1-axis_normal**2)) + length/2 * abs(axis_normal)
                row[wheel + "_ground_clearance_m"] = normal.dot(wheel_pose.pos()) - extent
                rotation = pose(by_id[link_ids[wheel]]).rot()
                omega = float("nan")
                if wheel in previous_wheels:
                    prev_ns, prev_rotation = previous_wheels[wheel]
                    delta = rotation * prev_rotation.inverse()
                    angle = 2 * math.atan2(delta.y(), delta.w())
                    angle = (angle + math.pi) % (2*math.pi) - math.pi
                    omega = angle / ((ns-prev_ns)/1e9)
                previous_wheels[wheel] = (ns, rotation)
                row[wheel + "_omega_interval_rad_s"] = omega
        rows.append(row)
    if len(rows) < 2:
        raise RuntimeError("Insufficient synchronized pose and velocity samples.")
    if stepped:
        for index, row in enumerate(rows):
            before, after = rows[max(0, index-1)], rows[min(len(rows)-1, index+1)]
            row["ax_body_m_s2"] = ((after["vx_body_m_s"] - before["vx_body_m_s"])
                                      / (after["time_s"] - before["time_s"]))
    if extended:
        return rows, server.returncode, gui.returncode if gui is not None else None, "".join(logs)
    OUT.mkdir(parents=True, exist_ok=True)
    with (OUT / "timeseries.csv").open("w") as handle:
        writer = csv.DictWriter(handle, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
    settled = [r for r in rows if r["time_s"] >= 2]
    if not settled:
        raise RuntimeError("No settled-state samples.")
    gap = max(b["time_s"] - a["time_s"] for a, b in zip(rows, rows[1:]))
    penetration = max(0, -min(r[w + "_bottom_z_m"] for r in rows for w in WHEELS))
    height_range = max(r["z_m"] for r in settled) - min(r["z_m"] for r in settled)
    vertical_speed = max(abs(r["vz_body_m_s"]) for r in settled)
    speed = max(r["speed_m_s"] for r in settled)
    tilt = max(abs(r[a]) for r in rows for a in ("roll_rad", "pitch_rad")) * 180 / math.pi
    zero_commands = bool(commands and torques) and all(
        len(values) == count and all(x == 0 for x in values)
        for messages, count in ((commands, 8), (torques, 4)) for values in messages)
    checks = {
        "数据覆盖（首样本≤0.05 s，末样本≥4.95 s，最大间隔≤0.05 s）":
            rows[0]["time_s"] <= .05 and rows[-1]["time_s"] >= 4.95 and gap <= .05,
        "全部接收的指令和执行器合扭矩为零": zero_commands,
        "明显穿地（全程几何穿透≤2 mm）": penetration <= .002,
        "持续跳动（2–5 s 高度极差≤2 mm，竖直速度≤0.01 m/s）":
            height_range <= .002 and vertical_speed <= .01,
        "异常翻转（全程横滚、俯仰绝对值≤5°）": tilt <= 5,
        "静置速度（2–5 s 三维速度≤0.01 m/s）": speed <= .01,
        "仿真服务端正常退出": server.returncode == 0,
    }
    if TEST == "drive":
        driven = [r for r in rows if r["time_s"] > 2.0]
        stable = [r for r in rows if 1.5 <= r["time_s"] <= 2.0]
        start_row = next(r for r in rows if r["time_s"] == 2.0)
        delta_x = rows[-1]["x_m"] - start_row["x_m"]
        delta_v = rows[-1]["vx_body_m_s"] - start_row["vx_body_m_s"]
        mean_accel = delta_v / 3
        mass = config["chassis_mass"] + 4 * config["wheel_mass"]
        ideal_accel = 4 * drive_nm / (config["wheel_radius"] * mass)
        min_increment = min(b["vx_body_m_s"] - a["vx_body_m_s"]
                            for a, b in zip(driven, driven[1:]))
        torque_error = max(abs(r[w + "_applied_nm"] - r[w + "_drive_command_nm"])
                           for r in rows for w in WHEELS)
        checks = {
            "完整端点数据（50 组，0.1–5.0 s）": len(rows) == 50 and gap < .101,
            "驱动前稳定（1.5–2 s 速度≤0.01 m/s）":
                bool(stable) and max(r["speed_m_s"] for r in stable) <= .01,
            "各轮端点扭矩等于指令（误差≤1e-6 N·m）": torque_error <= 1e-6,
            "向前运动（驱动阶段位移>0.1 m，速度增量>0.1 m/s）":
                delta_x > .1 and delta_v > .1,
            "速度增长（相邻速度下降≤0.02 m/s）": min_increment >= -.02,
            "平均加速度合理（理想参考值的0.5–1.5倍）":
                .5 * ideal_accel <= mean_accel <= 1.5 * ideal_accel,
            "明显穿地（采样几何穿透≤2 mm）": penetration <= .002,
            "跳动（驱动阶段高度极差≤2 mm，竖直速度≤0.01 m/s）":
                height_range <= .002 and vertical_speed <= .01,
            "异常翻转（横滚、俯仰绝对值≤5°）": tilt <= 5,
            "服务端正常退出": server.returncode == 0,
        }
    if gui is not None:
        checks[f"GUI 正常退出（退出码 {gui.returncode}）"] = gui.returncode == 0
    passed = all(checks.values())
    versions = subprocess.run(["gz", "sim", "--versions"], capture_output=True,
                              text=True, check=True).stdout.strip()
    hashes = "\n".join(f"- {p.relative_to(ROOT)} SHA256 {hashlib.sha256(p.read_bytes()).hexdigest()}"
                       for p in (model_path, world_path, ROOT / "configs/vehicle.json",
                                 ROOT / "models/four_wheel/FourWheelSystem.cc",
                                 ROOT / "build/libFourWheelSystem.so"))
    diagnostics = "\n".join(f"- {'PASS' if ok else 'FAIL'} {name}" for name, ok in checks.items())
    report = f"""# 静置测试 {'PASS' if passed else 'FAIL'}

运行命令 `/usr/bin/python3 scripts/test_vehicle.py rest{' --gui' if args.gui else ''}`

Gazebo Sim {versions}，随机种子 {config['seed']}，步长 {step} s，运行 {iterations} 步。
使用独立通信分区 {env['GZ_PARTITION']}。只运行已有平地场景，驱动与制动指令均为零。
CSV 的指令列为本次工况值，接收的 accepted_commands 和 applied_nm 全部为零检查结果为 {zero_commands}。
applied_nm 是插件送入关节的执行器合扭矩，轮地牵引力未测量。

{diagnostics}

## 关键指标

- 同时间戳配对样本 {len(rows)}，范围 {rows[0]['time_s']:.6f}–{rows[-1]['time_s']:.6f} s，最大间隔 {gap:.6f} s。
- 最大车轮几何穿透 {penetration * 1000:.6g} mm。
- 2–5 s 车身高度极差 {height_range * 1000:.6g} mm。
- 2–5 s 最大竖直速度 {vertical_speed:.6g} m/s，最大三维速度 {speed:.6g} m/s。
- 全程最大横滚或俯仰绝对值 {tilt:.6g}°。
- 初始车轮离地间隙配置 {config['spawn_clearance'] * 1000:g} mm，前 2 s 包含落地过程。
- 接收指令消息 {len(commands)} 条，执行器合扭矩消息 {len(torques)} 条。
- 服务端退出码 {server.returncode}。

## 数据来源与判断限制

位置和姿态来自 /world/stage2/pose/info 的真实模型与 Link 相对姿态，组合得到世界姿态。
速度来自 /four_wheel/body_twist，分量在车身坐标系，姿态角以弧度存入 CSV。
只使用仿真时间戳完全相同的姿态和速度，采样间隙内的短暂现象可能遗漏。
圆柱轴为车轮局部 Z 轴，最低点为中心高度减去
r·sqrt(1−axis_z²)+length/2·|axis_z|，地面为 z=0。
这是碰撞几何的穿透估计，接触力、求解器接触点深度和轮胎变形未通过现有接口测量。
2 mm 穿透阈值约为轮半径的 1.3%，允许数值接触误差，5°用于筛查异常倾斜。
2–5 s 的速度与高度阈值用于识别持续运动，均为本次基础筛查标准。
{'采样数据满足本次静置判断阈值。' if passed else '异常项见上方 FAIL 条目，应先排查对应数据或物理行为。'}

## 复现信息

配置内容 `{json.dumps(config, ensure_ascii=False)}`

{hashes}

服务端输出（内存捕获，仅在报告内保留）

```text
{''.join(logs).strip()}
```
"""
    if TEST == "drive":
        report = f"""# 固定驱动测试 {'PASS' if passed else 'FAIL'}

运行命令 `/usr/bin/python3 scripts/test_vehicle.py drive{' --gui' if args.gui else ''}`

Gazebo Sim {versions}，seed={config['seed']}，物理步长 {step} s。
0–2 s 自然落地，2–5 s 每轮驱动 +{drive_nm} N·m（限幅 {config['max_drive_nm']} N·m），四轮制动为零。
每推进 0.1 仿真秒前刷新指令，低于 {config['command_timeout_sim_s']} s 超时。
独立通信分区 {env['GZ_PARTITION']}，运行原有平地场景。
每段结束保持物理状态暂停，收取三个新到达且相同的 applied_nm 消息，
与该端点同时间戳的姿态和速度配对。暂停期间物理时间不推进。

{diagnostics}

## 关键结果

- 样本 {len(rows)}，最大间隔 {gap:.6g} s。
- 驱动起点纵向速度 {start_row['vx_body_m_s']:.6g} m/s，终点 {rows[-1]['vx_body_m_s']:.6g} m/s。
- 驱动阶段向前位移 {delta_x:.6g} m，速度增量 {delta_v:.6g} m/s。
- 平均加速度 {mean_accel:.6g} m/s²，理想参考 {ideal_accel:.6g} m/s²。
- 相邻驱动样本最小速度增量 {min_increment:.6g} m/s。
- 四轮端点实际执行器扭矩与指令最大误差 {torque_error:.6g} N·m。
- 最大采样几何穿透 {penetration*1000:.6g} mm。
- 2–5 s 高度极差 {height_range*1000:.6g} mm，最大竖直速度 {vertical_speed:.6g} m/s。
- 最大横滚、俯仰绝对值 {tilt:.6g}°，退出码 {server.returncode}。

## 合理性分析及限制

速度来自现有 body_twist 物理状态接口，位置和姿态来自 pose/info，
按模型与 Link 的相对位姿组合。CSV 速度分量位于车身坐标系。
加速度为采样纵向速度的中心差分，首尾使用单边差分，时间窗约 0.2 s。
该值描述车身纵向速度分量变化率。扭矩切换附近差分跨越切换时刻，
应结合平均加速度理解，不能把单点微分波动直接视作异常。

applied_nm 是插件实际传给 Joint::SetForce 的执行器合扭矩反馈，
没有仿真时间戳。此处在暂停端点读取最后一物理步的稳定反馈，CSV 不填造运行中扭矩时间戳。
每个端点均验证四轮反馈，端点间短暂通信或执行异常无法由端点采样完全排除。
制动指令为插件初始零值，驱动指令列是本次发出的工况值。
轮地实际牵引力与接触力未测量，执行器扭矩不代表实测牵引力。

总质量 {mass:g} kg、轮半径 {config['wheel_radius']:g} m。
4τ/(r·m)={ideal_accel:.6g} m/s² 仅作忽略车轮转动惯量、滑移及损耗的理想参考。
车轮转动惯量会降低加速度。0.5–1.5 倍参考范围为宽松基础筛查阈值。
姿态≤5°、高度极差≤2 mm、竖直速度≤0.01 m/s 用于筛查异常运动。
穿透由车轮真实姿态和圆柱几何相对 z=0 地面计算，非求解器接触深度。
采样间隔 0.1 s，可能遗漏更短暂的峰值。
{'端点数据满足固定驱动筛查条件。' if passed else '存在异常，请依据上方 FAIL 项检查执行器反馈、接触或运动方向。'}

## 复现信息

配置 `{json.dumps(config, ensure_ascii=False)}`

{hashes}

服务端输出

```text
{''.join(logs).strip()}
```
"""
    if args.gui:
        report += "\nGUI 使用进程级桌面 D-Bus 隔离，规避 Qt AT-SPI 清理崩溃；该窗口的读屏辅助功能和桌面偏好持久化受限。\n"
    (OUT / "report.md").write_text(report)
    # Use the same system environment for Gazebo bindings and plotting.
    subprocess.run(["/usr/bin/python3", str(Path(__file__)),
                    TEST, "--plot"], check=True, env={**os.environ, "PYTHONDONTWRITEBYTECODE": "1"})
    print(report.split("## 数据来源")[0])
    return 0 if passed else 1


def run_remaining():
    """Collect the new cases with main(), then evaluate and save one result set."""
    config = json.loads((ROOT / "configs/vehicle.json").read_text())
    factors = (1, 2) if TEST == "mass" else (1,)
    runs = []
    for factor in factors:
        print(f"Running {TEST}, chassis mass {config['chassis_mass']*factor:g} kg", flush=True)
        runs.append(main(factor))
    rows = [row for data, _, _, _ in runs for row in data]
    checks = {}
    metrics = []
    for index, (data, exitcode, guicode, log) in enumerate(runs):
        mass = data[0]["total_mass_kg"]
        prefix = f"{mass:g} kg"
        expected = 90 if TEST == "brake" else 50
        checks[prefix+" 数据完整且有限"] = (
            len(data) == expected and
            all(math.isfinite(r[k]) for r in data for k in
                ("vx_body_m_s", "ax_body_m_s2", "x_m", "z_m", "roll_rad", "pitch_rad")) and
            max(b["time_s"]-a["time_s"] for a,b in zip(data,data[1:])) < .101)
        checks[prefix+" 服务端正常退出"] = exitcode == 0
        if guicode is not None:
            checks[prefix+" GUI 正常退出"] = guicode == 0
        expected_pitch = -math.radians(data[0]["slope_deg"])
        roll = max(abs(r["roll_rad"]) for r in data)
        pitch_error = max(abs(r["pitch_rad"]-expected_pitch) for r in data)
        penetration = max(0, -min(r[w+"_ground_clearance_m"] for r in data for w in WHEELS))
        late = [r for r in data if r["time_s"] >= 2]
        height_range = max(r["ground_normal_height_m"] for r in late)-min(r["ground_normal_height_m"] for r in late)
        checks[prefix+" 姿态偏差≤5°、采样穿透≤2 mm、法向高度极差≤2 mm"] = (
            max(roll, pitch_error) <= math.radians(5) and penetration <= .002 and height_range <= .002)
        metrics.append(f"- {prefix}，最大采样穿透 {penetration*1000:.6g} mm，"
                       f"2 s 后法向高度极差 {height_range*1000:.6g} mm，"
                       f"最大横滚/相对坡面俯仰偏差 {math.degrees(max(roll,pitch_error)):.6g}°。")
        if TEST != "slope":
            settled = [r for r in data if 1.5 <= r["time_s"] <= 2]
            checks[prefix+" 驱动前速度≤0.01 m/s"] = max(r["speed_m_s"] for r in settled) <= .01

    if TEST == "brake":
        data = runs[0][0]
        braking = [r for r in data if r["phase"] == 2]
        onset = next(r for r in data if r["time_s"] == 5)
        final = data[-1]
        max_increase = max(b["vx_body_m_s"]-a["vx_body_m_s"] for a,b in zip(braking,braking[1:]))
        powers = [r[w+"_applied_nm"]*r[w+"_omega_interval_rad_s"] for r in braking for w in WHEELS]
        checks["制动前速度>0.5 m/s"] = onset["vx_body_m_s"] > .5
        checks["制动后速度降低≥80%，末速绝对值≤0.15 m/s"] = (
            abs(final["vx_body_m_s"]) <= .2*onset["vx_body_m_s"] and abs(final["vx_body_m_s"]) <= .15)
        checks["制动阶段速度无明显反向或增长（容差0.02 m/s）"] = (
            min(r["vx_body_m_s"] for r in braking) >= -.02 and max_increase <= .02)
        checks["制动幅值在0–1 N·m内，扭矩反向耗散"] = (
            all(abs(r[w+"_applied_nm"]) <= 1.000001 for r in braking for w in WHEELS) and
            all(math.isfinite(power) and power <= 1e-5 for power in powers) and
            any(power < -.1 for power in powers))
        checks["驱动阶段反馈等于指令"] = all(
            abs(r[w+"_applied_nm"]-r[w+"_drive_command_nm"]) < 1e-6
            for r in data if r["phase"] != 2 for w in WHEELS)
        mean_deceleration = (final["vx_body_m_s"]-onset["vx_body_m_s"])/4
        metrics.extend([
            f"- 制动起点速度 {onset['vx_body_m_s']:.6g} m/s，末速 {final['vx_body_m_s']:.6g} m/s。",
            f"- 制动期间位移 {final['x_m']-onset['x_m']:.6g} m，平均加速度 {mean_deceleration:.6g} m/s²。",
            f"- 最大估计 τ·ω {max(powers):.6g} W，最小值 {min(powers):.6g} W。"])
        conditions = "0–2 s 静置，2–5 s 每轮驱动 +1 N·m，5–9 s 驱动归零、每轮制动指令恒定 1 N·m。"
        interpretation = (
            "插件制动规律为 −b·tanh(ω/0.5)。固定的是制动幅值指令，实际扭矩在低轮速时自然减小。"
            "轮速由相邻车轮 Link 相对模型的旋转四元数差、绕关节模型 Y 轴的有符号角增量除以 0.1 s 估算。"
            "τ·ω 结合端点扭矩与区间平均轮速检查耗散方向，不能视为精确瞬时功率。"
            "当前工况区间轮转角低于 π，首个无前样本的轮速记为 NaN。")
    elif TEST == "mass":
        accelerations = []
        for data, _, _, _ in runs:
            start = next(r for r in data if r["time_s"] == 2)
            acceleration = (data[-1]["vx_body_m_s"]-start["vx_body_m_s"])/3
            accelerations.append(acceleration)
            metrics.append(f"- 整车 {data[0]['total_mass_kg']:g} kg，末速 {data[-1]['vx_body_m_s']:.6g} m/s，平均加速度 {acceleration:.6g} m/s²。")
        checks["两工况均向前加速，重车加速度降低至少15%"] = (
            accelerations[0] > .1 and 0 < accelerations[1] < .85*accelerations[0])
        checks["两工况四轮实际执行器扭矩均等于相同指令"] = all(
            abs(r[w+"_applied_nm"]-r[w+"_drive_command_nm"]) < 1e-6 for r in rows for w in WHEELS)
        inertia = ET.parse(ROOT/"models/four_wheel/model.sdf").find("model/link[@name='chassis']/inertial")
        original_diagonal = [float(inertia.findtext("inertia/"+key)) for key in ("ixx","iyy","izz")]
        for factor in factors:
            chassis_mass = config["chassis_mass"]*factor
            total = chassis_mass+4*config["wheel_mass"]
            com_z = (chassis_mass*config["chassis_z"]+4*config["wheel_mass"]*config["wheel_radius"])/total
            metrics.append(f"- 车身质量 {chassis_mass:g} kg，整车质量 {total:g} kg，模型坐标系整车质心 (0,0,{com_z:.8g}) m，"
                           f"车身局部惯量对角项 {[v*factor for v in original_diagonal]} kg·m²。")
        metrics.append(f"- 实测加速度比（重/基准）{accelerations[1]/accelerations[0]:.6g}。")
        conditions = "两工况各静置 2 s，然后每轮 +1 N·m 驱动 3 s。仅车身质量由20增至40 kg，车轮各1 kg。"
        interpretation = (
            "将增加质量视为相同长方体内均匀增加密度，车身局部质心保持原点，完整惯量张量同比乘2。"
            "整车质心由各 Link 质量加权计算，随车身质量增加略向上移动。"
            "工况世界仅在临时目录内生成，运行结束删除，基准模型保持可追溯。"
            "相同执行器扭矩下观察到的加速度差只用于比较响应。"
            "法向载荷、接触状态和实际净牵引力可能变化，牵引力未测量，不能据此验证严格质量反比关系。")
    else:
        data = runs[0][0]
        first = next(r for r in data if r["time_s"] == 1)
        final = data[-1]
        acceleration = (final["vx_body_m_s"]-first["vx_body_m_s"])/4
        gravity_along = -9.81*math.sin(math.radians(5))
        checks["坡角5°，所有驱动、制动、执行器扭矩为零"] = (
            abs(data[0]["slope_deg"]-5)<1e-8 and all(
                abs(r[w+suffix])<1e-8 for r in data for w in WHEELS
                for suffix in ("_drive_command_nm","_brake_command_nm","_applied_nm")))
        checks["后退下滑（末速<−0.2 m/s，沿世界X位移<−0.2 m）"] = (
            final["vx_body_m_s"] < -.2 and final["x_m"]-first["x_m"] < -.2)
        checks["下滑平均加速度为负且量级合理"] = .2*abs(gravity_along) <= -acceleration <= 1.5*abs(gravity_along)
        metrics.extend([
            f"- 末速 {final['vx_body_m_s']:.6g} m/s，1–5 s 世界X位移 {final['x_m']-first['x_m']:.6g} m。",
            f"- 1–5 s 平均加速度 {acceleration:.6g} m/s²，坡向重力分量除以质量 {gravity_along:.6g} m/s²。",
            f"- 最终俯仰角 {math.degrees(final['pitch_rad']):.6g}°。"])
        conditions = "5° 恒定平面，世界+X为上坡方向。车辆初始姿态与坡面对齐，驱动和制动均为零，运行5 s。"
        interpretation = (
            "Gazebo俯仰−5°对应车头向+X上仰。车辆自由落地后自然向−X运动。"
            "法向高度与穿透依据坡面单位法向量计算。"
            "−g·sin(5°)给出重力的坡向作用量级，车轮转动惯量、接触和滑移会影响实际加速度。"
            "本工况观察无驱动下的自然后退，不含上坡驱动或驻车制动验证。")

    OUT.mkdir(parents=True, exist_ok=True)
    with (OUT/"timeseries.csv").open("w") as handle:
        writer = csv.DictWriter(handle, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
    passed = all(checks.values())
    diagnostics = "\n".join(f"- {'PASS' if ok else 'FAIL'} {name}" for name,ok in checks.items())
    version = subprocess.run(["gz","sim","--versions"],capture_output=True,text=True,check=True).stdout.strip()
    paths = [ROOT/"configs/vehicle.json",ROOT/"models/four_wheel/model.sdf",
             ROOT/"models/four_wheel/FourWheelSystem.cc",ROOT/"build/libFourWheelSystem.so",
             ROOT/"scenes/flat/flat.sdf"]
    if TEST == "slope":
        paths.append(ROOT/"scenes/slope/slope.sdf")
    hashes = "\n".join(f"- {p.relative_to(ROOT)} SHA256 {hashlib.sha256(p.read_bytes()).hexdigest()}" for p in paths)
    report = f"""# {TEST} {'PASS' if passed else 'FAIL'}

运行命令 `/usr/bin/python3 scripts/test_vehicle.py {TEST}{' --gui' if args.gui else ''}`

{conditions}

Gazebo Sim {version}，seed={config['seed']}，物理步长 {config['step_size_s']} s。
每0.1仿真秒刷新指令并推进，暂停端点采集同时间戳的姿态、真实速度和稳定执行器反馈。

{diagnostics}

## 关键结果

{chr(10).join(metrics)}

## 分析与限制

{interpretation}

加速度采用纵向真实速度的中心差分，首尾单边差分，约0.2 s时间窗，控制切换附近会平滑阶跃。
CSV phase为0静置、1驱动、2制动、3坡道自由运动；total_mass_kg区分质量工况。
applied_nm来自插件最后一次Joint::SetForce值，是实际施加的执行器扭矩；轮地牵引力和接触力未测量。
扭矩反馈无仿真时间戳，保持暂停后读取三个新到达的相同值，与端点状态配对。
0.1 s采样可能遗漏短暂峰值，所有结论限定于本次基础筛查。
姿态和几何穿透阈值用于识别明显异常，不等同于真实轮胎标定。
{'本次采样满足所列条件。' if passed else '存在FAIL项，停止后续测试，保留数据并分析对应异常。'}

## 复现信息

参数 `{json.dumps(config,ensure_ascii=False)}`

{hashes}

服务端输出

```text
{chr(10).join(run[3] for run in runs).strip()}
```
"""
    if args.gui:
        report += "\nGUI 使用进程级桌面 D-Bus 隔离，规避 Qt AT-SPI 清理崩溃；该窗口的读屏辅助功能和桌面偏好持久化受限。\n"
    (OUT/"report.md").write_text(report)
    subprocess.run(["/usr/bin/python3",str(Path(__file__)),TEST,"--plot"],
                   check=True,env={**os.environ,"PYTHONDONTWRITEBYTECODE":"1"})
    print(report.split("## 分析")[0], flush=True)
    return 0 if passed else 1


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("test", choices=("rest", "drive", "brake", "mass", "slope"), default="rest", nargs="?")
    parser.add_argument("--gui", action="store_true", help="Show Gazebo and wait for Enter before testing")
    parser.add_argument("--plot", action="store_true", help=argparse.SUPPRESS)
    args = parser.parse_args()
    TEST = args.test
    OUT = ROOT / "results" / TEST
    if args.plot:
        plot()
    else:
        try:
            sys.exit(run_remaining() if TEST in ("brake", "mass", "slope") else main())
        except Exception as error:
            print(f"Vehicle test incomplete: {error}", file=sys.stderr)
            sys.exit(1)
