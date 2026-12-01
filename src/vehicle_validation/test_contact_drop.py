#!/usr/bin/python3
"""四轮最低点从平地上方 3 m 自由落下；检验离地和落地接触状态。"""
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


def save_plot(rows, output):
    with tempfile.TemporaryDirectory(prefix="offroad-plot-") as cache:
        os.environ["MPLCONFIGDIR"] = cache
        os.environ["PATH"] = "/usr/bin:/bin:" + os.environ.get("PATH", "")
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, axes = plt.subplots(2, 1, figsize=(9, 6), sharex=True)
        for wheel in WHEELS:
            axes[0].plot([r["time_s"] for r in rows],
                         [r[wheel + "_clearance_m"] for r in rows], label=wheel)
            axes[1].step([r["time_s"] for r in rows],
                         [r[wheel + "_contact"] for r in rows], where="post", label=wheel)
        axes[0].axhline(0, color="gray", linestyle="--")
        axes[0].set_ylabel("Wheel-ground clearance (m)")
        axes[1].set_ylabel("Reported contact")
        axes[1].set_yticks([-1, 0, 1])
        axes[1].set_xlabel("Simulation time (s)")
        for ax in axes:
            ax.grid(True, alpha=0.3)
            ax.legend()
        fig.tight_layout()
        fig.savefig(output / "curves.png", dpi=150)
        plt.close(fig)


def main():
    config = json.loads((ROOT / "configs/vehicle_validation/contact_drop.json").read_text())
    vehicle = json.loads((ROOT / "configs/vehicle.json").read_text())
    tree = ET.parse(ROOT / "scenes/flat/flat.sdf")
    world = tree.getroot().find("world")
    model = ET.parse(ROOT / "models/four_wheel/model.sdf").getroot().find("model")
    # 当前原模型的轮胎最低点位于模型坐标 z=0；只改变初始高度，不在运行中设置位姿。
    for wheel in WHEELS:
        link = model.find(f"link[@name='{wheel}']")
        initial = [float(v) for v in link.findtext("pose").split()]
        cylinder = link.find("collision/geometry/cylinder")
        radius = float(cylinder.findtext("radius"))
        assert abs(initial[2] - radius) < 1e-9 and abs(abs(initial[3]) - math.pi / 2) < 1e-9
    normal = world.findtext("model[@name='ground']/link/collision/geometry/plane/normal")
    if [float(v) for v in normal.split()] != [0, 0, 1]:
        raise RuntimeError("下落测试需要原有水平地面。")
    pose_values = world.find("include/pose").text.split()
    pose_values[2] = str(config["height_m"])
    world.find("include/pose").text = " ".join(pose_values)
    step = float(world.findtext("physics/max_step_size"))
    output = ROOT / "results/vehicle_validation/contact_drop" / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    output.mkdir(parents=True)
    world_file = output / "world.sdf"
    tree.write(world_file, encoding="unicode", xml_declaration=True)
    (output / "config.json").write_text(json.dumps(
        {"test": config, "vehicle": vehicle, "physics_step_s": step}, indent=2) + "\n")
    os.environ["GZ_PARTITION"] = f"offroad_drop_{os.getpid()}"
    os.environ["GZ_SIM_RESOURCE_PATH"] = str(ROOT / "models")
    os.environ["GZ_SIM_SYSTEM_PLUGIN_PATH"] = str(ROOT / "build")
    os.environ["GZ_SIM_LOG_PATH"] = str(output)
    from gz.transport13 import Node
    from gz.msgs10.double_pb2 import Double
    from gz.msgs10.empty_pb2 import Empty
    from gz.msgs10.float_v_pb2 import Float_V
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.msgs10.scene_pb2 import Scene
    from gz.msgs10.twist_pb2 import Twist
    from gz.math7 import Pose3d, Quaterniond, Vector3d

    node = Node()
    poses, contacts, applied, speeds = {}, {}, {}, {}
    publishers = [node.advertise(f"/four_wheel/{w}/{kind}_nm", Double)
                  for kind in ("drive", "brake") for w in WHEELS]
    next_send = 0

    def stamp(msg):
        return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nsec

    def receive_speed(msg):
        nonlocal next_send
        ns = stamp(msg)
        speeds[ns] = (msg.linear.x, msg.linear.y, msg.linear.z)
        if ns >= next_send:
            for pub in publishers:
                pub.publish(Double(data=0.0))  # 全程零驱动、零制动，自由落下。
            next_send = ns + 20_000_000

    subscriptions = [
        (Pose_V, f"/world/{world.get('name')}/pose/info", lambda m: poses.__setitem__(stamp(m), m)),
        (Float_V, "/four_wheel/wheel_contact", lambda m: contacts.__setitem__(stamp(m), tuple(m.data))),
        (Float_V, "/four_wheel/applied_state", lambda m: applied.__setitem__(stamp(m), tuple(m.data))),
        (Twist, "/four_wheel/body_twist", receive_speed),
    ]
    for kind, topic, callback in subscriptions:
        if not node.subscribe(kind, topic, callback):
            raise RuntimeError(f"订阅失败：{topic}")
    command = ["gz", "sim", "-s", "--iterations", str(round(config["duration_s"] / step)),
               "--seed", str(vehicle["seed"]), "-v", "2", str(world_file)]
    print(f"四轮最低点从 {config['height_m']:g} m 自由落下，结果：{output}", flush=True)
    with (output / "run.log").open("w") as log:
        server = None
        try:
            version = subprocess.check_output(["gz", "sim", "--versions"], text=True, timeout=10)
            log.write(f"Gazebo Sim: {version.strip()}\nseed: {vehicle['seed']}\nCommand: {' '.join(command)}\n")
            log.flush()
            server = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            deadline = time.monotonic() + 15
            scene_model = None
            while time.monotonic() < deadline:
                ok, scene = node.request(f"/world/{world.get('name')}/scene/info", Empty(), Empty, Scene, 300)
                if ok:
                    scene_model = next((m for m in scene.model if m.name == "four_wheel"), None)
                if scene_model is not None and 0 in speeds and 0 in contacts and 0 in applied:
                    break
                if server.poll() is not None:
                    raise RuntimeError("服务端启动失败，请查看 run.log。")
                time.sleep(0.02)
            else:
                raise RuntimeError("等待初始状态超时，请确认插件包含接触话题。")
            if any(abs(v) > 1e-9 for v in speeds[0]):
                raise RuntimeError("初始物理速度不为零。")
            reply = subprocess.check_output([
                "gz", "service", "--service", f"/world/{world.get('name')}/control",
                "--reqtype", "gz.msgs.WorldControl", "--reptype", "gz.msgs.Boolean",
                "--timeout", "5000", "--req", "pause: false"], text=True, timeout=10)
            if "data: true" not in reply or server.wait(timeout=60) != 0:
                raise RuntimeError("Gazebo 控制或运行失败。")
            time.sleep(0.2)
        except Exception as error:
            log.write(f"失败：{error}\n")
            raise
        finally:
            if server is not None and server.poll() is None:
                os.killpg(server.pid, signal.SIGINT)
                try:
                    server.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    os.killpg(server.pid, signal.SIGKILL)
                    server.wait()
            for _, topic, _ in subscriptions:
                node.unsubscribe(topic)

    def to_pose(msg):
        p, q = msg.position, msg.orientation
        return Pose3d(Vector3d(p.x, p.y, p.z), Quaterniond(q.w, q.x, q.y, q.z))

    link_ids = {link.name: link.id for link in scene_model.link}
    rows = []
    for ns in sorted(poses.keys() & contacts.keys() & applied.keys()):
        if not 0 <= ns / 1e9 <= config["duration_s"]:
            continue
        by_id = {p.id: p for p in poses[ns].pose}
        if not all(i in by_id for i in (scene_model.id, *link_ids.values())):
            continue
        model_pose = to_pose(by_id[scene_model.id])
        chassis = model_pose * to_pose(by_id[link_ids["chassis"]])
        row = {"time_s": ns / 1e9, "chassis_z_m": chassis.pos().z()}
        if len(contacts[ns]) != 4 or len(applied[ns]) != 8:
            raise RuntimeError("接触或扭矩消息长度错误。")
        for i, wheel in enumerate(WHEELS):
            wheel_pose = model_pose * to_pose(by_id[link_ids[wheel]])
            cylinder = model.find(f"link[@name='{wheel}']/collision/geometry/cylinder")
            radius, width = float(cylinder.findtext("radius")), float(cylinder.findtext("length"))
            axis_z = wheel_pose.rot().rotate_vector(Vector3d(0, 0, 1)).z()
            extent = radius * math.sqrt(max(0, 1 - axis_z * axis_z)) + width / 2 * abs(axis_z)
            row[wheel + "_clearance_m"] = wheel_pose.pos().z() - extent
            row[wheel + "_contact"] = contacts[ns][i]
            row[wheel + "_applied_nm"] = applied[ns][i]
        rows.append(row)
    if len(rows) < 3:
        raise RuntimeError("同步数据不足。")
    with (output / "timeseries.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
    # 原始接触和执行器数据也保存，避免低频 pose/info 掩盖瞬态错误。
    with (output / "raw_state.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["time_s"] + [w + "_contact" for w in WHEELS] + [w + "_applied_nm" for w in WHEELS])
        for ns in sorted(contacts.keys() | applied.keys()):
            if 0 <= ns / 1e9 <= config["duration_s"]:
                writer.writerow([ns / 1e9, *contacts.get(ns, (None,) * 4), *applied.get(ns, (None,) * 8)[:4]])
    gap = max(b["time_s"] - a["time_s"] for a, b in zip(rows, rows[1:]))
    flight = math.sqrt(2 * config["height_m"] / abs(float(world.findtext("gravity").split()[2])))
    checks = {
        "同步数据覆盖全程且间隔合格": rows[0]["time_s"] <= 0.05 and rows[-1]["time_s"] >= config["duration_s"] - 0.05 and gap <= config["max_sample_gap_s"],
        "所有同步数据为有限数": all(math.isfinite(v) for r in rows for v in r.values()),
        "全程实际执行器扭矩为零": bool(applied) and all(len(s) == 8 and all(abs(v) < 1e-8 for v in s[:4]) for s in applied.values()),
        "正时间接触数据有效": bool(contacts) and all(len(s) == 4 and all(v in (0, 1) for v in s) for ns, s in contacts.items() if ns > 0),
        "初始轮胎离地高度为设定值": all(abs(rows[0][w + "_clearance_m"] - config["height_m"]) < 0.001 for w in WHEELS),
    }
    metrics = []
    for wheel in WHEELS:
        air = [r for r in rows if r["time_s"] > 0 and r[wheel + "_clearance_m"] > config["air_clearance_m"]]
        late = [r for r in rows if r["time_s"] >= config["settled_from_s"]]
        first = next((r for r in rows if r[wheel + "_contact"] == 1), None)
        checks[wheel + " 离地时为0"] = len(air) >= 3 and all(r[wheel + "_contact"] == 0 for r in air)
        checks[wheel + " 落地后稳定接触"] = bool(late) and all(r[wheel + "_contact"] == 1 and abs(r[wheel + "_clearance_m"]) <= config["contact_tolerance_m"] for r in late)
        checks[wheel + " 首次接触时间及几何位置合理"] = first is not None and abs(first["time_s"] - flight) <= config["max_sample_gap_s"] + 0.02 and abs(first[wheel + "_clearance_m"]) <= config["contact_tolerance_m"]
        metrics.append(f"{wheel} 首次接触：{None if first is None else first['time_s']} s")
    save_plot(rows, output)
    passed = all(checks.values())
    report = [f"# 3 m 自由落下接触测试 {'PASS' if passed else 'FAIL'}", "",
              "只在场景初始时抬高车辆；零驱动、零制动，不在仿真过程中设定速度或位姿。",
              "轮胎离地高度由真实轮子位姿和碰撞圆柱尺寸独立计算，不由接触标志推算。",
              f"理想自由落体时间参考：{flight:.6f} s；同步采样最大间隔：{gap:.6f} s。", "",
              *[f"- {'PASS' if ok else 'FAIL'} {name}" for name, ok in checks.items()], "",
              *metrics, "",
              "范围：本测试只验证当前平地、当前模型下的离地→落地基本变化。",
              "未验证其他物体碰撞过滤、数据不可用识别、Reset、真实轮胎土壤附着或强冲击物理精度。"]
    (output / "report.md").write_text("\n".join(report) + "\n")
    print("\n".join(report))
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
