#!/usr/bin/python3
"""PID 闭环实验：根据速度误差调整四轮驱动扭矩。"""
import csv
import json
import math
import os
import signal
import subprocess
import tempfile
import time
import xml.etree.ElementTree as ET
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
WORLD = ROOT / "scenes/flat/flat2.sdf"
WHEELS = ("fl", "fr", "rl", "rr")
SPEED_TOPIC = "/four_wheel/body_twist"
ACCEPTED_TOPIC = "/four_wheel/accepted_commands"


def save_csv(rows, output):
    with (output / "timeseries.csv").open("w", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(["time_s", "target_speed_m_s", "actual_speed_m_s",
                         "fl_drive_command_nm", "fr_drive_command_nm",
                         "rl_drive_command_nm", "rr_drive_command_nm"])
        writer.writerows(rows)


def save_plot(rows, output):
    # 保留原程序的 Matplotlib 环境设置，避免影响当前 Ubuntu 环境。
    with tempfile.TemporaryDirectory(prefix="offroad-plot-") as cache:
        os.environ["MPLCONFIGDIR"] = cache
        os.environ["PATH"] = "/usr/bin:/bin:" + os.environ.get("PATH", "")
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        times = []
        targets = []
        speeds = []
        torques = []
        for row in rows:
            times.append(row[0])
            targets.append(row[1])
            speeds.append(row[2])
            torques.append(row[3])  # 四轮指令相同，只画左前轮即可。

        fig, (speed_ax, torque_ax) = plt.subplots(2, 1, figsize=(9, 6), sharex=True)
        speed_ax.plot(times, targets, "--", label="Target speed")
        speed_ax.plot(times, speeds, label="Actual speed (Gazebo)")
        speed_ax.set_ylabel("Speed (m/s)")
        torque_ax.step(times, torques, where="post", label="Each wheel")
        torque_ax.set_ylabel("Drive command (N m)")
        torque_ax.set_xlabel("Simulation time (s)")
        for ax in (speed_ax, torque_ax):
            ax.grid(True, alpha=0.3)
            ax.legend()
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
    # 1. 读取实验参数，准备结果目录。
    config = json.loads((ROOT / "configs/longitudinal_control/flat/pid_loop.json").read_text())
    vehicle = json.loads((ROOT / "configs/vehicle.json").read_text())
    duration = config["duration_s"]
    kp = config["kp"]
    ki = config["ki"]
    kd = config["kd"]
    max_torque = vehicle["max_drive_nm"]
    target_speed = config["target_speed_m_s"]
    refresh_interval = config["refresh_s"]
    world = ET.parse(WORLD).getroot().find("world")
    step = float(world.findtext("physics/max_step_size"))
    iterations = round(duration / step)
    if duration <= 0 or kp < 0 or ki < 0 or kd < 0 or max_torque <= 0:
        raise ValueError("实验时长、PID 参数或最大扭矩不合理。")
    if not 0 < refresh_interval < vehicle["command_timeout_sim_s"]:
        raise ValueError("刷新间隔必须大于零且小于指令超时时间。")
    if not math.isclose(iterations * step, duration):
        raise ValueError("仿真时长必须是物理步长的整数倍。")
    if not (ROOT / "build/libFourWheelSystem.so").exists():
        raise RuntimeError("请先运行 bash scripts/vehicle_validation/build.sh")

    output = ROOT / "results/longitudinal_control/flat/pid_loop" / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    output.mkdir(parents=True)
    snapshot = {"experiment": config, "vehicle": vehicle,
                "scene": str(WORLD.relative_to(ROOT)), "physics_step_s": step}
    (output / "config.json").write_text(json.dumps(snapshot, indent=2, ensure_ascii=False) + "\n")

    # 2. 建立 Gazebo 通信。使用独立分区，避免与其他仿真串扰。
    os.environ["GZ_PARTITION"] = f"offroad_pid_loop_{os.getpid()}"
    os.environ["GZ_SIM_RESOURCE_PATH"] = str(ROOT / "models")
    os.environ["GZ_SIM_SYSTEM_PLUGIN_PATH"] = str(ROOT / "build")
    os.environ["GZ_SIM_LOG_PATH"] = str(output)
    # 先设置通信分区，再导入 Gazebo 通信库。
    from gz.transport13 import Node
    from gz.msgs10.double_pb2 import Double
    from gz.msgs10.double_v_pb2 import Double_V
    from gz.msgs10.twist_pb2 import Twist

    node = Node()
    drive_publishers = []
    brake_publishers = []
    for wheel in WHEELS:
        drive_publishers.append(node.advertise(f"/four_wheel/{wheel}/drive_nm", Double))
        brake_publishers.append(node.advertise(f"/four_wheel/{wheel}/brake_nm", Double))

    samples = {}  # 使用仿真时间戳作为键，避免重复记录。
    accepted_commands = []
    errors = []
    send_times = []
    integral = 0.0  # 速度误差的时间积分。
    previous_error = target_speed  # 初始速度为零，初始微分项为零。
    initial_torque = limit_torque(kp * target_speed, max_torque)
    last_torque = initial_torque
    refresh_ns = round(refresh_interval * 1_000_000_000)

    def send_torque(torque):
        for publisher in drive_publishers:
            if not publisher.publish(Double(data=torque)):
                errors.append("驱动指令发送失败")
        for publisher in brake_publishers:
            if not publisher.publish(Double(data=0.0)):
                errors.append("制动指令发送失败")

    # 3. PID 控制和数据采集。
    def receive_speed(msg):
        nonlocal integral, last_torque, previous_error
        if not msg.HasField("header") or not msg.header.HasField("stamp"):
            errors.append("速度消息缺少时间戳")
            return
        stamp = msg.header.stamp
        time_ns = stamp.sec * 1_000_000_000 + stamp.nsec
        sim_time = time_ns / 1_000_000_000
        if not 0 <= sim_time <= duration:
            return

        actual_speed = msg.linear.x  # 来自 Gazebo 车身物理状态。
        if not math.isfinite(actual_speed):
            errors.append("实际速度不是有限数")
            return

        error = target_speed - actual_speed

        # 第一次发送初始扭矩，积分和微分项初值为零。
        if len(send_times) == 0:
            send_torque(initial_torque)
            send_times.append(time_ns)
            last_torque = initial_torque
            previous_error = error

        # 每隔一个控制周期，计算一次新的 PID 扭矩。
        elif time_ns - send_times[-1] >= refresh_ns:
            dt = (time_ns - send_times[-1]) / 1_000_000_000
            last_torque, integral = pid_control(
                error, previous_error, integral, dt, kp, ki, kd, max_torque
            )
            previous_error = error
            send_torque(last_torque)
            send_times.append(time_ns)

        # 两次控制更新之间保持上次指令，但仍然采集实际速度。
        # 记录的是控制指令，不是物理引擎实际施加的力矩。
        samples[time_ns] = (sim_time, target_speed, actual_speed,
                            last_torque, last_torque, last_torque, last_torque)

    def receive_accepted(msg):
        accepted_commands[:] = msg.data

    if not node.subscribe(Twist, SPEED_TOPIC, receive_speed):
        raise RuntimeError("速度话题订阅失败")
    if not node.subscribe(Double_V, ACCEPTED_TOPIC, receive_accepted):
        node.unsubscribe(SPEED_TOPIC)
        raise RuntimeError("指令确认话题订阅失败")

    # 4. 启动 Gazebo，等待初始状态，然后连续运行。
    command = ["gz", "sim", "-s", "--iterations", str(iterations),
               "--seed", str(vehicle["seed"]), "-v", "2", str(WORLD)]
    print(f"PID 控制：目标 {target_speed} m/s，Kp={kp}，Ki={ki}，Kd={kd}，仿真 {duration} s。")
    print(f"结果目录：{output}", flush=True)
    with (output / "run.log").open("w") as log:
        server = None
        try:
            version = subprocess.check_output(["gz", "sim", "--versions"], text=True, timeout=10)
            log.write(f"Gazebo Sim: {version.strip()}\nseed: {vehicle['seed']}\n")
            log.write("Command: " + " ".join(command) + "\n")
            log.write("记录的是控制指令，实际生效可能有通信延迟。\n")
            log.flush()
            server = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                      start_new_session=True)
            deadline = time.monotonic() + 15
            expected = [initial_torque] * 4 + [0.0] * 4
            while 0 not in samples or accepted_commands != expected:
                if server.poll() is not None or time.monotonic() > deadline:
                    raise RuntimeError("等待初始速度和扭矩确认超时")
                send_torque(initial_torque)
                time.sleep(0.02)
            if abs(samples[0][2]) > 1e-9:
                raise RuntimeError("初始纵向速度不为零")

            reply = subprocess.check_output([
                "gz", "service", "--service", f"/world/{world.get('name')}/control",
                "--reqtype", "gz.msgs.WorldControl", "--reptype", "gz.msgs.Boolean",
                "--timeout", "5000", "--req", "pause: false"], text=True, timeout=10)
            if "data: true" not in reply:
                raise RuntimeError("无法开始仿真")
            if server.wait(timeout=max(90, duration * 5)) != 0:
                raise RuntimeError("Gazebo 异常退出")
            time.sleep(0.2)  # 等待最后一批消息到达。
        except Exception as error:
            log.write(f"实验失败：{error}\n")
            raise
        finally:
            # 如果发生异常，关闭遗留的 Gazebo 进程。
            if server is not None and server.poll() is None:
                os.killpg(server.pid, signal.SIGINT)
                try:
                    server.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    os.killpg(server.pid, signal.SIGKILL)
                    server.wait()
            node.unsubscribe(SPEED_TOPIC)
            node.unsubscribe(ACCEPTED_TOPIC)

        # 5. 按时间排序并保存数据，检查是否存在明显缺失。
        rows = []
        for timestamp in sorted(samples):
            rows.append(samples[timestamp])
        save_csv(rows, output)
        if len(rows) < 3 or len(send_times) < 2:
            log.write("数据或控制指令数量不足。\n")
            raise RuntimeError("数据不足，请查看 run.log")

        max_sample_gap = 0.0
        for i in range(1, len(rows)):
            gap = rows[i][0] - rows[i - 1][0]
            max_sample_gap = max(max_sample_gap, gap)
        max_send_gap = 0.0
        for i in range(1, len(send_times)):
            gap = (send_times[i] - send_times[i - 1]) / 1_000_000_000
            max_send_gap = max(max_send_gap, gap)

        complete = rows[0][0] == 0 and rows[-1][0] >= duration - 0.05
        valid_numbers = True
        for row in rows:
            for value in row:
                if not math.isfinite(value):
                    valid_numbers = False
        refresh_ok = max_send_gap <= max(0.05, refresh_interval + 2 * step)
        refresh_ok = refresh_ok and max_send_gap < vehicle["command_timeout_sim_s"]
        if errors or not complete or not valid_numbers or max_sample_gap > 0.05 or not refresh_ok:
            log.write(f"数据或通信异常：{errors}；采样最大间隔 {max_sample_gap:g} s；"
                      f"刷新最大间隔 {max_send_gap:g} s\n")
            raise RuntimeError("实验数据检查失败，请查看 CSV 和 run.log")
        log.write(f"完成：{len(rows)} 条数据；最大指令刷新间隔 {max_send_gap:g} s\n")

    save_plot(rows, output)
    print(f"实验完成：{output}")


if __name__ == "__main__":
    main()
