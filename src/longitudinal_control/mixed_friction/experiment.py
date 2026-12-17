#!/usr/bin/python3
"""固定驱动与固定制动测试共用的启动、数据记录和绘图。"""
import csv
from datetime import datetime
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

ROOT = Path(__file__).resolve().parents[3]
WHEELS = ("fl", "fr", "rl", "rr")
COLUMNS = ["time_s", "target_speed_m_s", "actual_speed_m_s"]
for suffix in ("drive_command_nm", "brake_command_nm", "actuator_nm", "omega_rad_s"):
    COLUMNS += [f"{wheel}_{suffix}" for wheel in WHEELS]
COLUMNS += ["x_m", "y_m", "z_m", "roll_rad", "pitch_rad", "yaw_rad"]
COLUMNS += [f"{wheel}_contact" for wheel in WHEELS]
COLUMNS += ["slope_deg", "surface_mu_body"]


def stamp(msg):
    if not msg.HasField("header") or not msg.header.HasField("stamp"):
        raise ValueError("消息缺少仿真时间戳")
    return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nsec


def read_road(world):
    """读取实际碰撞板，检查它们等高、无缝且覆盖100×20米。"""
    ground = world.find("model[@name='ground']")
    link = ground.find("link[@name='ground_link']")
    if ground.find("pose") is not None or link.find("pose") is not None:
        raise ValueError("S3地面坐标系应与世界一致")
    road = []
    for collision in link.findall("collision"):
        x, y, z, roll, pitch, yaw = map(float, collision.findtext("pose").split())
        length, width, height = map(float, collision.findtext("geometry/box/size").split())
        mu = float(collision.findtext("surface/friction/ode/mu"))
        mu2 = float(collision.findtext("surface/friction/ode/mu2"))
        if (length <= 0 or height <= 0 or abs(width-20) > 1e-9
                or abs(z+height/2) > 1e-9 or abs(y)+abs(roll)+abs(pitch)+abs(yaw) > 1e-9
                or not math.isfinite(mu) or mu < 0 or mu != mu2):
            raise ValueError("S3需要等高、沿X排列且mu=mu2的水平碰撞板")
        visual = link.find(f"visual[@name='{collision.get('name').replace('_collision', '_visual')}']")
        if (visual is None or visual.findtext("pose") != collision.findtext("pose")
                or visual.findtext("geometry/box/size") != collision.findtext("geometry/box/size")):
            raise ValueError("路面显示几何与碰撞几何不一致")
        road.append((x-length/2, x+length/2, mu))
    road.sort()
    if (not road or road[0][0] != 0 or road[-1][1] != 100
            or any(abs(a[1]-b[0]) > 1e-9 for a, b in zip(road, road[1:]))):
        raise ValueError("道路范围或接缝错误")
    return road


def surface_at(road, x):
    for x0, x1, mu in road:
        if x0 <= x < x1:
            return mu
    return road[-1][2] if x == road[-1][1] else None


def at_time(entries, ns):
    current = entries[0]
    for entry in entries[1:]:
        if ns < round(entry["start_s"] * 1e9):
            break
        current = entry
    return current


def pid_control(error, previous_error, integral, dt, config, maximum):
    # 沿用S2的离散PID、条件积分抗饱和和有符号驱动接口。
    derivative = (error - previous_error) / dt
    updated = integral + error * dt
    torque = config["kp"]*error + config["ki"]*updated + config["kd"]*derivative
    if (torque > maximum and error > 0) or (torque < -maximum and error < 0):
        updated = integral
    torque = config["kp"]*error + config["ki"]*updated + config["kd"]*derivative
    return max(-maximum, min(maximum, torque)), updated


def friction_entries(rows, vehicle, road):
    """用物理位姿求前、后轴过界时刻，按行驶方向标注进入高或低摩擦区。"""
    transition = next(((a, b) for a, b in zip(road, road[1:]) if b[2] != a[2]), None)
    entries = []
    if transition is None:
        return entries
    left, right = transition
    boundary = right[0]
    for axle, dx in (("Front", vehicle["wheelbase"]/2), ("Rear", -vehicle["wheelbase"]/2)):
        previous = None
        for row in rows:
            pose = [row[key] for key in ("x_m", "roll_rad", "pitch_rad", "yaw_rad")]
            if any(value is None or not math.isfinite(value) for value in pose):
                previous = None
                continue
            x, roll, pitch, yaw = pose
            dz = vehicle["wheel_radius"] - vehicle["chassis_z"]
            axle_x = (x + math.cos(yaw)*math.cos(pitch)*dx
                      + (math.cos(yaw)*math.sin(pitch)*math.cos(roll)
                         + math.sin(yaw)*math.sin(roll))*dz)
            current = (row["time_s"], axle_x)
            forward = previous is not None and previous[1] < boundary <= axle_x
            reverse = previous is not None and previous[1] > boundary >= axle_x
            if forward or reverse:
                fraction = (boundary-previous[1])/(axle_x-previous[1])
                increasing_mu = right[2] > left[2] if forward else left[2] > right[2]
                label = axle + (" enters high friction" if increasing_mu else " enters low friction")
                entries.append((label, previous[0]+fraction*(current[0]-previous[0])))
                break
            previous = current
    return entries


def plot(rows, output, radius, entries=()):
    with tempfile.TemporaryDirectory(prefix="offroad-plot-") as cache:
        os.environ["MPLCONFIGDIR"] = cache
        os.environ["PATH"] = "/usr/bin:/bin:" + os.environ.get("PATH", "")
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        def values(key):
            return [row[key] if row[key] is not None else math.nan for row in rows]

        t = values("time_s")
        fig, axes = plt.subplots(4, 1, figsize=(10, 10), sharex=True)
        axes[0].plot(t, values("target_speed_m_s"), "--", label="Reference speed")
        axes[0].plot(t, values("actual_speed_m_s"), label="Actual speed")
        axes[0].set_ylabel("Speed (m/s)")
        axes[1].step(t, values("fl_drive_command_nm"), where="post", label="Drive / wheel")
        axes[1].step(t, values("fl_brake_command_nm"), where="post", label="Brake / wheel")
        axes[1].set_ylabel("Command (N m)")
        for i, wheel in enumerate(WHEELS):
            slip = [radius*w-v for w, v in zip(values(wheel+"_omega_rad_s"), values("actual_speed_m_s"))]
            axes[2].plot(t, slip, label=wheel.upper(), linestyle=("-", "--", "-.", ":")[i])
            axes[3].step(t, values(wheel+"_contact"), where="post", label=wheel.upper(),
                         linestyle=("-", "--", "-.", ":")[i])
        axes[2].set_ylabel("r*omega - v (m/s)")
        axes[3].set_ylabel("Wheel contact")
        axes[3].set_yticks([-1, 0, 1], ["Unknown", "No report", "Contact"])
        axes[3].set_ylim(-1.2, 1.2)
        axes[3].set_xlabel("Simulation time (s)")
        for ax in axes:
            for (label, entry_time), color in zip(entries, ("purple", "brown")):
                ax.axvline(entry_time, color=color, linestyle=":", linewidth=1.2,
                           label=f"{label} ({entry_time:.3f} s)" if ax is axes[0] else "_nolegend_")
            ax.grid(True, alpha=.3)
            ax.legend(loc="best")
        fig.tight_layout()
        fig.savefig(output / "curves.png", dpi=150)
        plt.close(fig)


def scene_signature(tree):
    """忽略出生位置，保存场景校验值用于两组对照，不保存SDF副本。"""
    pose = tree.getroot().find("world/include/pose")
    original = pose.text
    try:
        pose.text = "initial pose omitted for comparison"
        return hashlib.sha256(ET.tostring(tree.getroot(), encoding="utf-8")).hexdigest()
    finally:
        pose.text = original


def reverse_friction(world):
    """仅在加载副本中互换两块路面的摩擦及对应显示颜色。"""
    link = world.find("model[@name='ground']/link[@name='ground_link']")
    collisions = link.findall("collision")
    if len(collisions) != 2:
        raise ValueError("摩擦顺序互换需要两块路面")
    for key in ("mu", "mu2"):
        a, b = [collision.find("surface/friction/ode/"+key) for collision in collisions]
        a.text, b.text = b.text, a.text
    visuals = [link.find(f"visual[@name='{collision.get('name').replace('_collision', '_visual')}']")
               for collision in collisions]
    for key in ("ambient", "diffuse"):
        a, b = [visual.find("material/"+key) for visual in visuals]
        a.text, b.text = b.text, a.text


def run(experiment, case_name):
    with tempfile.TemporaryDirectory(prefix="offroad-s3-") as directory:
        run_case(experiment, case_name, Path(directory))


def run_case(experiment, case_name, temporary):
    config = json.loads((ROOT/f"configs/longitudinal_control/mixed_friction/{experiment}.json").read_text())
    case = next(case for case in config["cases"] if case["name"] == case_name)
    vehicle = json.loads((ROOT/"configs/vehicle.json").read_text())
    scene = ROOT/case["scene"]
    tree = ET.parse(scene)
    world = tree.getroot().find("world")
    if case.get("reverse_friction", False):
        reverse_friction(world)
    road = read_road(world)
    # 复用同一路面，仅在加载前选择出生位置和朝向，不在运行中设置位姿或速度。
    if "start_x_m" in case:
        pose = world.find("include/pose")
        values = pose.text.split()
        values[0] = str(case["start_x_m"])
        if "start_yaw_rad" in case:
            if not math.isfinite(case["start_yaw_rad"]):
                raise ValueError("初始朝向无效")
            values[5] = str(case["start_yaw_rad"])
        pose.text = " ".join(values)
    step = float(world.findtext("physics/max_step_size"))
    duration_ns = round(config["duration_s"]*1e9)
    refresh_ns = round(config["refresh_s"]*1e9)
    if (step <= 0 or not math.isclose(round(config["duration_s"]/step)*step, config["duration_s"])
            or not 0 < config["refresh_s"] < vehicle["command_timeout_sim_s"]):
        raise ValueError("时长、步长或指令刷新间隔无效")
    for entries in [config["target_speed_steps"]] + ([config["phases"]] if "phases" in config else []):
        starts = [entry["start_s"] for entry in entries]
        if starts[0] != 0 or any(b <= a for a, b in zip(starts, starts[1:])) or starts[-1] >= config["duration_s"]:
            raise ValueError("实验阶段时间必须从0开始严格递增且小于实验时长")
    for phase in config.get("phases", []):
        if abs(phase["drive_nm"]) > vehicle["max_drive_nm"] or not 0 <= phase["brake_nm"] <= vehicle["max_brake_nm"]:
            raise ValueError("驱动或制动指令超过原车限幅")
    if not (ROOT/"build/libFourWheelSystem.so").is_file():
        raise RuntimeError("请先运行 bash scripts/vehicle_validation/build.sh")
    run_stamp = os.environ.get("OFFROAD_S3_RUN_STAMP") or datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    output = ROOT/f"results/longitudinal_control/mixed_friction/{experiment}"/run_stamp/case_name
    output.mkdir(parents=True)
    snapshot = {"experiment": config, "case": case, "vehicle": vehicle,
                "physics_step_s": step, "road_x0_x1_mu": road,
                "initial_pose": list(map(float, world.findtext("include/pose").split())),
                "scene_geometry_sha256": scene_signature(tree),
                "git_commit": subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip()}
    snapshot["sha256"] = {str(path.relative_to(ROOT)): hashlib.sha256(path.read_bytes()).hexdigest()
                          for path in (scene, Path(__file__), ROOT/"models/four_wheel/model.sdf",
                                       ROOT/"models/four_wheel/FourWheelSystem.cc", ROOT/"build/libFourWheelSystem.so")}
    (output/"config.json").write_text(json.dumps(snapshot, indent=2, ensure_ascii=False)+"\n")
    run_scene = temporary/"scene.sdf"
    tree.write(run_scene, encoding="utf-8", xml_declaration=True)

    os.environ["GZ_PARTITION"] = f"offroad_s3_{os.getpid()}"
    os.environ["GZ_SIM_RESOURCE_PATH"] = str(ROOT/"models")
    os.environ["GZ_SIM_SYSTEM_PLUGIN_PATH"] = str(ROOT/"build")
    os.environ["GZ_SIM_LOG_PATH"] = str(output)
    from gz.transport13 import Node
    from gz.msgs10.double_pb2 import Double
    from gz.msgs10.double_v_pb2 import Double_V
    from gz.msgs10.twist_pb2 import Twist
    from gz.msgs10.float_v_pb2 import Float_V

    node = Node()
    publishers = [node.advertise(f"/four_wheel/{wheel}/{mode}_nm", Double)
                  for mode in ("drive", "brake") for wheel in WHEELS]
    samples, poses, contacts, states = {}, {}, {}, {}
    accepted, send_times, errors = [], [], []
    lock = threading.Lock()
    integral = 0.
    previous_error = config["target_speed_steps"][0]["speed_m_s"]
    drive = min(vehicle["max_drive_nm"], config["kp"]*previous_error) if config["controller"] == "pid" else 0.
    brake = 0.

    def send_commands(drive_nm, brake_nm):
        for publisher, value in zip(publishers, [drive_nm]*4+[brake_nm]*4):
            if not publisher.publish(Double(data=value)):
                errors.append("扭矩指令发送失败")

    def on_speed(msg):
        nonlocal drive, brake, integral, previous_error
        try:
            ns = stamp(msg)
            if not 0 <= ns <= duration_ns:
                return
            if not msg.HasField("linear") or not math.isfinite(msg.linear.x):
                raise ValueError("速度消息无效")
            with lock:
                if send_times and ns < send_times[-1]:
                    raise ValueError("速度消息时间戳倒序")
                target = at_time(config["target_speed_steps"], ns)["speed_m_s"]
                need_send = not send_times or ns-send_times[-1] >= refresh_ns
                if config["controller"] == "open_loop":
                    phase = at_time(config["phases"], ns)
                    need_send |= (drive, brake) != (phase["drive_nm"], phase["brake_nm"])
                    drive, brake = phase["drive_nm"], phase["brake_nm"]
                elif need_send and send_times:
                    error = target-msg.linear.x
                    drive, integral = pid_control(error, previous_error, integral,
                                                 (ns-send_times[-1])/1e9, config, vehicle["max_drive_nm"])
                    previous_error = error
                if need_send:
                    send_commands(drive, brake)
                    send_times.append(ns)
                samples[ns] = (target, msg.linear.x, drive, brake)
        except ValueError as error:
            errors.append(str(error))

    def vector_callback(destination, size, contact=False):
        def receive(msg):
            try:
                ns = stamp(msg)
                values = tuple(msg.data)
                if len(values) != size or not all(map(math.isfinite, values)):
                    raise ValueError("状态向量长度或数值无效")
                if contact and any(v not in (-1, 0, 1) for v in values):
                    raise ValueError("接触状态无效")
                if 0 <= ns <= duration_ns:
                    with lock:
                        destination[ns] = values
            except ValueError as error:
                errors.append(str(error))
        return receive

    def on_accepted(msg):
        with lock:
            accepted[:] = msg.data

    subscriptions = [(Twist, "body_twist", on_speed),
                     (Double_V, "accepted_commands", on_accepted),
                     (Float_V, "body_pose", vector_callback(poses, 6)),
                     (Float_V, "wheel_contact", vector_callback(contacts, 4, True)),
                     (Float_V, "applied_state", vector_callback(states, 8))]
    command = ["gz", "sim", "-s", "--iterations", str(round(config["duration_s"]/step)+1),
               "--seed", str(vehicle["seed"]), "-v", "2", str(run_scene)]
    print(f"S3 {experiment} / {case_name}，仿真 {config['duration_s']:g} s。\n结果目录：{output}", flush=True)
    server = gui = None
    failure = None
    topics = []
    with (output/"run.log").open("w") as log:
        def control(request):
            reply = subprocess.check_output([
                "gz", "service", "--service", f"/world/{world.get('name')}/control",
                "--reqtype", "gz.msgs.WorldControl", "--reptype", "gz.msgs.Boolean",
                "--timeout", "5000", "--req", request], text=True, timeout=10)
            if "data: true" not in reply:
                raise RuntimeError("Gazebo世界控制请求失败")

        try:
            for msg_type, name, callback in subscriptions:
                topic = "/four_wheel/"+name
                if not node.subscribe(msg_type, topic, callback):
                    raise RuntimeError("订阅失败："+topic)
                topics.append(topic)
            version = subprocess.check_output(["gz", "sim", "--versions"], text=True, timeout=10).strip()
            log.write(f"Gazebo Sim: {version}\nengine: DART\nseed: {vehicle['seed']}\n")
            log.write("Command: "+" ".join(command)+"\n")
            log.write(f"Source scene: {case['scene']}；初始位姿：{world.findtext('include/pose')}。\n")
            log.write(f"实际加载的路面区间与mu：{road}；互换摩擦顺序：{case.get('reverse_friction', False)}。\n")
            log.write("场景加载副本放在临时目录，初始位姿及摩擦顺序按上述配置设置，源SDF不变，结束后自动清理。\n")
            log.write("实际速度来自body_twist.linear.x；actuator_nm是插件上次SetForce的数值，不是求解器测量值。\n")
            log.write("r*omega-v仅为水平直行时的滑动诊断量，不是另算的车速；mu是仿真设置，不代表真实轮胎附着。\n")
            log.write("接触1=存在轮地记录，0=未报告，-1=未知；不滤波、不补值。\n")
            log.flush()
            server = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            deadline = time.monotonic()+20
            while 0 not in poses:
                if server.poll() is not None or time.monotonic() > deadline:
                    raise RuntimeError("Gazebo启动超时")
                time.sleep(.02)
            control("pause: true reset: {all: true}")
            with lock:
                accepted.clear()
            expected = [drive]*4+[brake]*4
            deadline = time.monotonic()+15
            while not (0 in samples and 0 in poses and 0 in contacts and 0 in states and accepted == expected):
                if server.poll() is not None or time.monotonic() > deadline:
                    raise RuntimeError(f"重置后初始状态或指令确认超时：accepted={accepted}，expected={expected}")
                send_commands(drive, brake)
                time.sleep(.02)
            if abs(samples[0][1]) > 1e-9:
                raise RuntimeError("初始纵向速度不为零")
            if abs(poses[0][0]-float(world.findtext("include/pose").split()[0])) > 1e-5:
                raise RuntimeError("初始出生位置不符合测试配置")
            if any(ns > 0 for ns in samples):
                raise RuntimeError("初始化期间仿真提前运行")
            log.write("reset all成功，零初速检查通过，8个控制指令已确认。\n")
            if "--headless" not in sys.argv:
                gui = subprocess.Popen(["gz", "sim", "-g"], stdout=log, stderr=subprocess.STDOUT,
                                       env={**os.environ, "DBUS_SESSION_BUS_ADDRESS": "unix:path=/dev/null",
                                            "GSETTINGS_BACKEND": "memory"}, start_new_session=True)
                input("Gazebo加载完成，按Enter开始：")
                if gui.poll() is not None:
                    raise RuntimeError("GUI提前退出")
            control("pause: false")
            if server.wait(timeout=max(90, config["duration_s"]*5)) != 0:
                raise RuntimeError("Gazebo Server异常退出")
            time.sleep(.2)
        except (Exception, KeyboardInterrupt) as error:
            failure = error
            log.write(f"实验失败：{error}\n")
        finally:
            for process in (gui, server):
                if process is not None and process.poll() is None:
                    try:
                        os.killpg(process.pid, signal.SIGINT)
                        process.wait(timeout=10)
                    except ProcessLookupError:
                        pass
                    except subprocess.TimeoutExpired:
                        os.killpg(process.pid, signal.SIGKILL)
                        process.wait()
            if gui is not None:
                log.write(f"GUI退出码：{gui.returncode}\n")
                if gui.returncode != 0 and failure is None:
                    failure = RuntimeError("GUI异常退出，请查看日志")
            for topic in topics:
                node.unsubscribe(topic)

        rows = []
        for ns in sorted(samples.keys() | poses.keys() | contacts.keys() | states.keys()):
            target, speed, drive_nm, brake_nm = samples.get(ns, (None,)*4)
            pose = poses.get(ns, (None,)*6)
            values = [ns/1e9, target, speed]+[drive_nm]*4+[brake_nm]*4
            values += list(states.get(ns, (None,)*8))+list(pose)+list(contacts.get(ns, (None,)*4))
            values += [0., surface_at(road, pose[0]) if pose[0] is not None else None]
            rows.append(dict(zip(COLUMNS, values)))
        with (output/"timeseries.csv").open("w", newline="") as file:
            writer = csv.DictWriter(file, COLUMNS)
            writer.writeheader()
            writer.writerows(rows)
        if rows:
            entries = friction_entries(rows, vehicle, road) if experiment in ("open_loop", "pid_loop", "pid_step") else ()
            plot(rows, output, vehicle["wheel_radius"], entries)
        if failure is not None:
            raise failure
        expected_count = round(config["duration_s"]/step)+1
        complete = samples.keys() == poses.keys() == contacts.keys() == states.keys()
        gap = max((b-a)/1e9 for a, b in zip(send_times, send_times[1:])) if len(send_times) > 1 else math.inf
        unknown = sum(v == -1 for ns, values in contacts.items() if ns > 0 for v in values)
        log.write(f"样本数 {len(rows)}，预期 {expected_count}；四话题完全同步：{complete}；正时间未知接触 {unknown}。\n")
        log.write(f"最大指令刷新间隔 {gap:g} s。\n")
        if (errors or not complete or len(rows) != expected_count or rows[-1]["time_s"] != config["duration_s"]
                or gap > config["refresh_s"]+2*step or any(row["surface_mu_body"] is None for row in rows)):
            raise RuntimeError(f"采样、通信或道路范围检查失败：{errors}，请查看CSV与日志")
        log.write("时间覆盖、同步和通信检查通过；不等于接触或摩擦物理验证已经通过。\n")
    print(f"实验完成：{output}", flush=True)


def main(experiment):
    # 每个工况使用独立进程和通信分区，避免沿用上一工况的数据。
    config = json.loads((ROOT/f"configs/longitudinal_control/mixed_friction/{experiment}.json").read_text())
    run_stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    for case in config["cases"]:
        command = ["/usr/bin/python3", str(Path(__file__).resolve()), experiment, case["name"]]
        if "--headless" in sys.argv:
            command.append("--headless")
        subprocess.run(command, check=True, env={**os.environ, "OFFROAD_S3_RUN_STAMP": run_stamp})
    return ROOT/f"results/longitudinal_control/mixed_friction/{experiment}"/run_stamp


if __name__ == "__main__":
    run(sys.argv[1], sys.argv[2])
