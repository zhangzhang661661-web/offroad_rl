#!/usr/bin/python3
"""平地—10°坡道—坡顶平地 PID 实验：复用原有速度控制。"""
import csv
import json
import math
import os
import signal
import sys
import subprocess
import tempfile
import time
import xml.etree.ElementTree as ET
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
WHEELS = ("fl", "fr", "rl", "rr")
SPEED_TOPIC = "/four_wheel/body_twist"
ACCEPTED_TOPIC = "/four_wheel/accepted_commands"
POSE_TOPIC = "/four_wheel/body_pose"
CONTACT_TOPIC = "/four_wheel/wheel_contact"

COLUMNS = ["time_s", "slope_deg", "target_speed_m_s", "actual_speed_m_s",
           "fl_drive_command_nm", "fr_drive_command_nm",
           "rl_drive_command_nm", "rr_drive_command_nm",
           "x_m", "y_m", "z_m", "roll_rad", "pitch_rad", "yaw_rad",
           "fl_contact", "fr_contact", "rl_contact", "rr_contact"]


def read_road_profile(world):
    """从实际 box 碰撞体还原顶面，坡角只用于记录。"""
    ground = world.find("model[@name='ground']")
    link = ground.find("link[@name='ground_link']") if ground is not None else None
    if link is None or ground.find("pose") is not None:
        raise ValueError("地面模型或坐标系不符合当前实验")
    pose = list(map(float, link.findtext("pose", "").split()))
    expected = [0, 10, 0, math.pi / 2, 0, 0]
    if len(pose) != 6 or any(abs(a-b) > 1e-9 for a,b in zip(pose, expected)):
        raise ValueError("道路坐标系不符合当前实验")
    profile = []
    for collision in link.findall("collision"):
        cx, cz, cy, roll, pitch, theta = map(float, collision.findtext("pose").split())
        length, thickness, width = map(float, collision.findtext("geometry/box/size").split())
        if abs(cy-10) > 1e-9 or abs(roll)+abs(pitch) > 1e-9 or abs(width-20) > 1e-9:
            raise ValueError("道路碰撞板的坐标或宽度不符合当前实验")
        ends = [(cx + side*length/2*math.cos(theta) - thickness/2*math.sin(theta),
                 cz + side*length/2*math.sin(theta) + thickness/2*math.cos(theta))
                for side in (-1, 1)]
        if profile and math.dist(profile[-1], ends[0]) > 1e-8:
            raise ValueError("道路顶面接缝不连续")
        if not profile:
            profile.append(ends[0])
        profile.append(ends[1])
    if len(profile) < 2:
        raise ValueError("缺少道路碰撞板")
    return profile


def slope_at_x(profile, x):
    """只用于记录和绘图，不参与 PID；超出道路范围时留空。"""
    if not profile[0][0] <= x <= profile[-1][0]:
        return None
    for (x0, z0), (x1, z1) in zip(profile, profile[1:]):
        if x < x1:
            return math.degrees(math.atan2(z1 - z0, x1 - x0))
    x0, z0 = profile[-2]
    x1, z1 = profile[-1]
    return math.degrees(math.atan2(z1 - z0, x1 - x0))


def get_time_ns(msg):
    if not msg.HasField("header") or not msg.header.HasField("stamp"):
        return None
    stamp = msg.header.stamp
    return stamp.sec * 1_000_000_000 + stamp.nsec


def make_rows(samples, poses, contacts, profile, target):
    # 使用相同的整数纳秒时间戳合并。保留所有观测，不用前一时刻补值。
    rows = []
    for ns in sorted(samples.keys() | poses.keys() | contacts.keys()):
        speed_and_commands = samples.get(ns, (None,) * 5)
        pose = poses.get(ns, (None,) * 6)
        contact = contacts.get(ns, (None,) * 4)
        slope = slope_at_x(profile, pose[0]) if pose[0] is not None else None
        rows.append((ns / 1_000_000_000, slope, target,
                     *speed_and_commands, *pose, *contact))
    return rows


def save_csv(rows, output):
    with (output / "timeseries.csv").open("w", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(COLUMNS)
        writer.writerows(rows)  # None 写为空字段，不伪造缺失的物理量。


def save_plot(rows, output):
    with tempfile.TemporaryDirectory(prefix="offroad-plot-") as cache:
        os.environ["MPLCONFIGDIR"] = cache
        os.environ["PATH"] = "/usr/bin:/bin:" + os.environ.get("PATH", "")
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        def values(index):
            return [row[index] if row[index] is not None else math.nan for row in rows]

        times = values(0)
        fig, axes = plt.subplots(4, 1, figsize=(10, 10), sharex=True)
        axes[0].plot(times, values(2), "--", label="Target speed")
        axes[0].plot(times, values(3), label="Actual speed")
        axes[0].set_ylabel("Speed (m/s)")
        axes[1].step(times, values(4), where="post", label="Each wheel")
        axes[1].set_ylabel("Drive command (N m)")
        axes[2].plot(times, values(1), "--", label="Road grade (+ uphill)")
        axes[2].plot(times, [math.degrees(v) for v in values(12)],
                     label="Body pitch (+ nose down)")
        axes[2].set_ylabel("Angle (deg)")
        for i, wheel in enumerate(WHEELS):
            axes[3].step(times, values(14 + i), where="post", label=wheel.upper(),
                         linestyle=("-", "--", "-.", ":")[i])
        axes[3].set_yticks([-1, 0, 1], ["Unknown", "No report", "Contact"])
        axes[3].set_ylim(-1.2, 1.2)
        axes[3].set_ylabel("Wheel contact")
        axes[3].set_xlabel("Simulation time (s)")
        for ax in axes:
            ax.grid(True, alpha=0.3)
            ax.legend(loc="best")
        fig.tight_layout()
        fig.savefig(output / "curves.png", dpi=150)
        plt.close(fig)


def limit_torque(torque, max_torque):
    """将单轮驱动扭矩限制在允许范围内。"""
    if torque > max_torque:
        return max_torque
    if torque < -max_torque:
        return -max_torque
    return torque


def pid_control(error, previous_error, integral, dt, kp, ki, kd, max_torque):
    """根据速度误差计算 PID 扭矩，返回扭矩和更新后的积分。"""
    # P：当前速度误差。
    p_term = kp * error

    # D：速度误差的变化率。
    derivative = (error - previous_error) / dt
    d_term = kd * derivative

    # I：累积速度误差。
    new_integral = integral + error * dt
    i_term = ki * new_integral

    torque = p_term + i_term + d_term

    # 抗积分饱和：如果积分使扭矩进一步超限，就保留原来的积分。
    if torque > max_torque and error > 0:
        new_integral = integral
    elif torque < -max_torque and error < 0:
        new_integral = integral

    # 用最终积分重新计算扭矩，再限制输出范围。
    i_term = ki * new_integral
    torque = p_term + i_term + d_term
    torque = limit_torque(torque, max_torque)
    return torque, new_integral


def main():
    # 1. 读取实验参数、场景与结果目录。
    config = json.loads((ROOT / "configs/longitudinal_control/slope10_flat/pid_loop.json").read_text())
    vehicle = json.loads((ROOT / "configs/vehicle.json").read_text())
    world_path = ROOT / config["scene"]
    duration = config["duration_s"]
    kp = config["kp"]
    ki = config["ki"]
    kd = config["kd"]
    max_torque = vehicle["max_drive_nm"]
    target_speed = config["target_speed_m_s"]
    refresh_interval = config["refresh_s"]
    world = ET.parse(world_path).getroot().find("world")
    profile = read_road_profile(world)
    step = float(world.findtext("physics/max_step_size"))
    if not all(map(math.isfinite, (duration, kp, ki, kd, max_torque,
                                  target_speed, refresh_interval, step))):
        raise ValueError("实验参数必须为有限数")
    if duration <= 0 or step <= 0 or min(kp, ki, kd) < 0 or max_torque <= 0:
        raise ValueError("实验时长、物理步长、PID 参数或扭矩上限不合理")
    if not 0 < refresh_interval < vehicle["command_timeout_sim_s"]:
        raise ValueError("指令刷新间隔不合理")
    iterations = round(duration / step)
    if not math.isclose(iterations * step, duration):
        raise ValueError("仿真时长必须是物理步长的整数倍")
    if not (ROOT / "build/libFourWheelSystem.so").exists():
        raise RuntimeError("请先运行 bash scripts/vehicle_validation/build.sh")
    duration_ns = round(duration * 1_000_000_000)
    refresh_ns = round(refresh_interval * 1_000_000_000)

    output = ROOT / "results/longitudinal_control/slope10_flat/pid_loop" / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    output.mkdir(parents=True)
    snapshot = {"experiment": config, "vehicle": vehicle,
                "scene": str(world_path.relative_to(ROOT)),
                "physics_step_s": step, "road_profile_x_z_m": profile}
    (output / "config.json").write_text(json.dumps(snapshot, indent=2, ensure_ascii=False) + "\n")

    (output / "scene.sdf").write_bytes(world_path.read_bytes())

    # 2. 建立 Gazebo 通信。先设置分区，再导入通信库。
    os.environ["GZ_PARTITION"] = f"offroad_slope10_flat_pid_{os.getpid()}"
    os.environ["GZ_SIM_RESOURCE_PATH"] = str(ROOT / "models")
    os.environ["GZ_SIM_SYSTEM_PLUGIN_PATH"] = str(ROOT / "build")
    os.environ["GZ_SIM_LOG_PATH"] = str(output)
    from gz.transport13 import Node
    from gz.msgs10.double_pb2 import Double
    from gz.msgs10.double_v_pb2 import Double_V
    from gz.msgs10.twist_pb2 import Twist
    from gz.msgs10.float_v_pb2 import Float_V

    node = Node()
    drive_publishers = []
    brake_publishers = []
    for wheel in WHEELS:
        drive_publishers.append(node.advertise(f"/four_wheel/{wheel}/drive_nm", Double))
        brake_publishers.append(node.advertise(f"/four_wheel/{wheel}/brake_nm", Double))

    samples = {}   # 仿真时间戳 -> 速度与四轮控制指令
    poses = {}     # 仿真时间戳 -> 六维位姿
    contacts = {}  # 仿真时间戳 -> 四轮接触状态
    accepted_commands = []
    errors = []
    send_times = []
    integral = 0.0
    previous_error = target_speed  # 初始车速为零
    initial_torque = limit_torque(kp * target_speed, max_torque)
    last_torque = initial_torque

    def send_torque(torque):
        for publisher in drive_publishers:
            if not publisher.publish(Double(data=torque)):
                errors.append("驱动指令发送失败")
        for publisher in brake_publishers:
            if not publisher.publish(Double(data=0.0)):
                errors.append("制动指令发送失败")

    # 3. PID 控制核心：每隔一个控制周期更新扭矩，每条速度消息均记录。
    def receive_speed(msg):
        nonlocal last_torque, integral, previous_error
        ns = get_time_ns(msg)
        if ns is None:
            errors.append("速度消息缺少时间戳")
            return
        if not 0 <= ns <= duration_ns:
            return
        if not msg.HasField("linear") or not math.isfinite(msg.linear.x):
            errors.append("速度消息无效")
            return
        if send_times and ns < send_times[-1]:
            errors.append("速度消息时间戳倒序")
            return
        error = target_speed - msg.linear.x
        # 初始时刻仅使用比例项，积分和微分项初值为零。
        if not send_times:
            send_torque(initial_torque)
            send_times.append(ns)
            last_torque = initial_torque
            previous_error = error
        elif ns - send_times[-1] >= refresh_ns:
            dt = (ns - send_times[-1]) / 1_000_000_000
            last_torque, integral = pid_control(
                error, previous_error, integral, dt, kp, ki, kd, max_torque
            )
            previous_error = error
            send_torque(last_torque)
            send_times.append(ns)
        # 记录本次计算后持有的控制指令，而非实际生效扭矩。
        samples[ns] = (msg.linear.x, last_torque, last_torque, last_torque, last_torque)

    def receive_accepted(msg):
        accepted_commands[:] = msg.data

    def receive_pose(msg):
        ns = get_time_ns(msg)
        if ns is None or len(msg.data) != 6 or not all(map(math.isfinite, msg.data)):
            errors.append("位姿消息无效")
            return
        if 0 <= ns <= duration_ns:
            poses[ns] = tuple(msg.data)

    def receive_contact(msg):
        ns = get_time_ns(msg)
        if ns is None or len(msg.data) != 4 or any(v not in (-1, 0, 1) for v in msg.data):
            errors.append("接触消息无效")
            return
        if 0 <= ns <= duration_ns:
            contacts[ns] = tuple(int(v) for v in msg.data)

    # 4. 订阅并启动独立 Gazebo Server 与 GUI，按 Enter 开始仿真。
    command = ["gz", "sim", "-s", "--iterations", str(iterations + 1),
               "--seed", str(vehicle["seed"]), "-v", "2", str(world_path)]
    subscriptions = [(Twist, SPEED_TOPIC, receive_speed),
                     (Double_V, ACCEPTED_TOPIC, receive_accepted),
                     (Float_V, POSE_TOPIC, receive_pose),
                     (Float_V, CONTACT_TOPIC, receive_contact)]
    subscribed = []
    print(f"平地—10°坡道—坡顶平地；PID 目标 {target_speed:g} m/s，Kp={kp:g}，Ki={ki:g}，Kd={kd:g}，仿真 {duration:g} s。")
    print(f"结果目录：{output}", flush=True)
    with (output / "run.log").open("w") as log:
        server = None
        gui = None
        failure = None
        try:
            for msg_type, topic, callback in subscriptions:
                if not node.subscribe(msg_type, topic, callback):
                    raise RuntimeError(f"话题订阅失败：{topic}")
                subscribed.append(topic)
            version = subprocess.check_output(["gz", "sim", "--versions"], text=True, timeout=10)
            log.write(f"Gazebo Sim: {version.strip()}\nseed: {vehicle['seed']}\n")
            log.write("Command: " + " ".join(command) + "\n")
            log.write("slope_deg 是车身当前位置对应的路面坡角，仅用于记录，不参与 PID。\n")
            log.write("扭矩为控制指令，不代表物理引擎实际生效的扭矩。\n")
            log.write("接触状态来自插件：1=报告轮地接触，0=未报告轮地接触，-1=未知；空字段=消息缺失。\n")
            log.write("0 的可靠性仍需接触有效性与重置专项验证。\n")
            log.flush()
            server = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                      start_new_session=True)
            deadline = time.monotonic() + 15
            while 0 not in poses:
                if server.poll() is not None or time.monotonic() > deadline:
                    raise RuntimeError("等待 Gazebo 启动超时")
                time.sleep(0.02)
            reset_reply = subprocess.check_output([
                "gz", "service", "--service", f"/world/{world.get('name')}/control",
                "--reqtype", "gz.msgs.WorldControl", "--reptype", "gz.msgs.Boolean",
                "--timeout", "5000", "--req", "reset: {all: true}"], text=True, timeout=10)
            if "data: true" not in reset_reply:
                raise RuntimeError("重置仿真失败")
            log.write("启动时执行 reset all，随后检查零初速并重新发送指令。\n")
            accepted_commands.clear()
            deadline = time.monotonic() + 15
            expected = [initial_torque] * 4 + [0.0] * 4
            while (0 not in samples or 0 not in poses or 0 not in contacts
                   or accepted_commands != expected):
                if server.poll() is not None or time.monotonic() > deadline:
                    raise RuntimeError("等待初始速度、位姿、接触或扭矩确认超时")
                send_torque(initial_torque)
                time.sleep(0.02)
            if abs(samples[0][0]) > 1e-9:
                raise RuntimeError("初始纵向速度不为零")

            if "--headless" not in sys.argv:
                gui = subprocess.Popen(
                    ["gz", "sim", "-g"], stdout=log, stderr=subprocess.STDOUT,
                    env={**os.environ, "DBUS_SESSION_BUS_ADDRESS": "unix:path=/dev/null",
                         "GSETTINGS_BACKEND": "memory"}, start_new_session=True)
                input("Gazebo 加载完成，按 Enter 开始仿真：")
                if gui.poll() is not None:
                    raise RuntimeError("Gazebo GUI 已提前退出，请查看 run.log")

            reply = subprocess.check_output([
                "gz", "service", "--service", f"/world/{world.get('name')}/control",
                "--reqtype", "gz.msgs.WorldControl", "--reptype", "gz.msgs.Boolean",
                "--timeout", "5000", "--req", "pause: false"], text=True, timeout=10)
            if "data: true" not in reply:
                raise RuntimeError("无法开始仿真")
            if server.wait(timeout=max(90, duration * 5)) != 0:
                raise RuntimeError("Gazebo 异常退出")
            time.sleep(0.2)
        except (Exception, KeyboardInterrupt) as error:
            failure = error
            log.write(f"实验失败：{error}\n")
        finally:
            for process in (gui, server):
                if process is not None and process.poll() is None:
                    try:
                        os.killpg(process.pid, signal.SIGINT)
                    except ProcessLookupError:
                        pass
                    try:
                        process.wait(timeout=10)
                    except subprocess.TimeoutExpired:
                        log.write("进程退出超时，强制结束。\n")
                        try:
                            os.killpg(process.pid, signal.SIGKILL)
                        except ProcessLookupError:
                            pass
                        process.wait()
            if gui is not None:
                log.write(f"GUI 退出码：{gui.returncode}\n")
                if gui.returncode != 0 and failure is None:
                    failure = RuntimeError(f"Gazebo GUI 异常退出：{gui.returncode}，请查看 run.log")
                    log.write(f"实验失败：{failure}\n")
            for topic in subscribed:
                node.unsubscribe(topic)

        # 5. 合并数据、保存并检查。即使实验失败也保留已采集数据。
        rows = make_rows(samples, poses, contacts, profile, target_speed)
        save_csv(rows, output)
        complete_ns = sorted(samples.keys() & poses.keys() & contacts.keys())
        log.write(f"速度 {len(samples)} 条；位姿 {len(poses)} 条；接触 {len(contacts)} 条；完全同步 {len(complete_ns)} 条。\n")
        log.write(f"不完整行数：{len(rows) - len(complete_ns)}（CSV 中缺失字段留空）。\n")
        unknown_count = sum(v == -1 for ns, values in contacts.items() if ns > 0 for v in values)
        log.write(f"正仿真时间的未知接触值数量：{unknown_count}。\n")
        if rows:
            save_plot(rows, output)
        if failure is not None:
            raise failure
        if len(complete_ns) < 3 or len(send_times) < 2:
            raise RuntimeError("有效同步数据或指令不足，请查看 run.log")
        max_sample_gap = max((b - a) / 1e9 for a, b in zip(complete_ns, complete_ns[1:]))
        max_send_gap = max((b - a) / 1e9 for a, b in zip(send_times, send_times[1:]))
        complete = complete_ns[0] == 0 and complete_ns[-1] / 1e9 >= duration - 0.05
        refresh_ok = (max_send_gap <= max(0.05, refresh_interval + 2 * step)
                      and max_send_gap < vehicle["command_timeout_sim_s"])
        log.write(f"同步采样最大间隔 {max_sample_gap:g} s；指令最大刷新间隔 {max_send_gap:g} s。\n")
        if errors or not complete or max_sample_gap > 0.05 or not refresh_ok:
            log.write(f"数据或通信异常：{errors}；时间覆盖完整：{complete}\n")
            raise RuntimeError("实验数据检查失败，请查看 CSV 和 run.log")
        if unknown_count or len(rows) != len(complete_ns):
            log.write("注意：存在未知或缺失观测，分析接触状态前需检查。\n")
        log.write("实验时间及通信检查通过；不代表接触数据已完成物理验证。\n")

    print(f"实验完成：{output}")


if __name__ == "__main__":
    main()
