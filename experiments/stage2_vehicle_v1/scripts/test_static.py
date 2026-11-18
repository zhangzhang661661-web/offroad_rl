
#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
四轮车辆静置测试

记录：
1. 仿真时间
2. 车身线速度、角速度
3. 车身加速度（由速度差分计算）
4. 四轮实际施加扭矩

不发送任何控制指令。
"""

import os
import re
import csv
import time
import queue
import threading
import subprocess
from pathlib import Path
from datetime import datetime

import numpy as np
import matplotlib.pyplot as plt


# =========================
# 1. 基本配置
# =========================

ROOT = Path(__file__).resolve().parents[1]

RESULT_DIR = ROOT / "results" / "static"

PARTITION = "offroad_stage2_v1"

BODY_TOPIC = "/four_wheel/body_twist"
TORQUE_TOPIC = "/four_wheel/applied_nm"

DURATION = 10.0       # 仿真测试时长（秒）
WALL_TIMEOUT = 60.0   # 墙钟超时
ZERO_TORQUE = 0.01    # 扭矩零值判断阈值（N·m）

# 工程诊断阈值，不是物理定律
MAX_LINEAR_SPEED = 0.02
MAX_VERTICAL_SPEED = 0.01
MAX_ANGULAR_SPEED = 0.02

FLOAT = r"[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?"


# =========================
# 2. Gazebo 通信
# =========================

env = os.environ.copy()
env["GZ_PARTITION"] = PARTITION


def check_topics():
    result = subprocess.run(
        ["gz", "topic", "-l"],
        capture_output=True,
        text=True,
        env=env,
        timeout=8
    )

    if result.returncode != 0:
        raise RuntimeError("无法连接 Gazebo Transport")

    topics = set(result.stdout.splitlines())

    for topic in (BODY_TOPIC, TORQUE_TOPIC):
        if topic not in topics:
            raise RuntimeError(f"缺少话题：{topic}")

    return topics


def start_subscriber(topic, events):
    process = subprocess.Popen(
        ["gz", "topic", "-e", "-t", topic],
        stdout=subprocess.PIPE,
        stderr=subprocess.DEVNULL,
        text=True,
        bufsize=1,
        env=env
    )

    def reader():
        buffer = []

        for line in process.stdout:
            if not line.strip():
                if buffer:
                    events.put((
                        topic,
                        time.monotonic(),
                        "\n".join(buffer)
                    ))
                    buffer = []
            else:
                buffer.append(line.rstrip())

        if buffer:
            events.put((
                topic,
                time.monotonic(),
                "\n".join(buffer)
            ))

    thread = threading.Thread(
        target=reader,
        daemon=True
    )
    thread.start()

    return process


# =========================
# 3. 数据解析
# =========================

def get_vector(block, name):
    match = re.search(
        rf"{name}\s*\{{(.*?)\}}",
        block,
        re.S
    )

    if not match:
        raise ValueError(f"缺少字段 {name}")

    content = match.group(1)

    values = []

    for axis in ("x", "y", "z"):
        m = re.search(
            rf"\b{axis}:\s*({FLOAT})",
            content
        )

        if not m:
            raise ValueError(f"缺少 {name}.{axis}")

        values.append(float(m.group(1)))

    return values


def parse_body(block):
    sec = re.search(r"\bsec:\s*(\d+)", block)
    nsec = re.search(r"\bnsec:\s*(\d+)", block)

    if not sec or not nsec:
        raise ValueError("缺少仿真时间戳")

    sim_time = (
        int(sec.group(1))
        + int(nsec.group(1)) * 1e-9
    )

    linear = get_vector(block, "linear")
    angular = get_vector(block, "angular")

    return sim_time, linear, angular


def parse_torque(block):
    values = re.findall(
        rf"\bdata:\s*({FLOAT})",
        block
    )

    if len(values) < 4:
        return None

    return [float(v) for v in values[:4]]


# =========================
# 4. 加速度计算
# =========================

def calculate_acceleration(t, velocity):
    return np.gradient(
        velocity,
        t,
        edge_order=2 if len(t) >= 3 else 1
    )


# =========================
# 5. 保存实验结果
# =========================

def save_results(rows, torque_seen, pose_topics):

    RESULT_DIR.mkdir(parents=True, exist_ok=True)

    timestamp = datetime.now().strftime(
        "%Y%m%d_%H%M%S"
    )

    csv_path = RESULT_DIR / f"static_{timestamp}.csv"
    plot_path = RESULT_DIR / f"static_{timestamp}.png"
    acc_path = RESULT_DIR / f"acceleration_{timestamp}.png"
    report_path = RESULT_DIR / f"summary_{timestamp}.txt"

    t = np.array([r["elapsed"] for r in rows])

    vx = np.array([r["vx"] for r in rows])
    vy = np.array([r["vy"] for r in rows])
    vz = np.array([r["vz"] for r in rows])

    wx = np.array([r["wx"] for r in rows])
    wy = np.array([r["wy"] for r in rows])
    wz = np.array([r["wz"] for r in rows])

    ax = calculate_acceleration(t, vx)
    ay = calculate_acceleration(t, vy)
    az = calculate_acceleration(t, vz)

    for i, r in enumerate(rows):
        r["ax"] = ax[i]
        r["ay"] = ay[i]
        r["az"] = az[i]

    fields = [
        "sim_time", "elapsed",
        "vx", "vy", "vz",
        "wx", "wy", "wz",
        "ax", "ay", "az",
        "tau_fl", "tau_fr", "tau_rl", "tau_rr"
    ]

    with open(csv_path, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)

    # 速度、角速度、实际轮端扭矩
    fig, axes = plt.subplots(
        3, 1, figsize=(11, 9), sharex=True
    )

    axes[0].plot(t, vx, label="vx")
    axes[0].plot(t, vy, label="vy")
    axes[0].plot(t, vz, label="vz")
    axes[0].set_ylabel("Velocity (m/s)")
    axes[0].legend()
    axes[0].grid()

    axes[1].plot(t, wx, label="wx")
    axes[1].plot(t, wy, label="wy")
    axes[1].plot(t, wz, label="wz")
    axes[1].set_ylabel("Angular velocity (rad/s)")
    axes[1].legend()
    axes[1].grid()

    for key, label in [
        ("tau_fl", "FL"),
        ("tau_fr", "FR"),
        ("tau_rl", "RL"),
        ("tau_rr", "RR")
    ]:
        values = np.array([r[key] for r in rows])
        axes[2].plot(t, values, label=label)

    axes[2].set_ylabel("Torque (N·m)")
    axes[2].set_xlabel("Simulation time (s)")
    axes[2].legend()
    axes[2].grid()

    fig.tight_layout()
    fig.savefig(plot_path, dpi=160)
    plt.close(fig)

    # 加速度曲线
    fig, ax_plot = plt.subplots(figsize=(10, 5))

    ax_plot.plot(t, ax, label="ax")
    ax_plot.plot(t, ay, label="ay")
    ax_plot.plot(t, az, label="az")

    ax_plot.set_xlabel("Simulation time (s)")
    ax_plot.set_ylabel("Acceleration (m/s²)")
    ax_plot.legend()
    ax_plot.grid()

    fig.tight_layout()
    fig.savefig(acc_path, dpi=160)
    plt.close(fig)

    # 异常诊断
    horizontal = np.hypot(vx, vy)
    angular = np.sqrt(wx**2 + wy**2 + wz**2)

    max_horizontal = float(np.max(horizontal))
    max_vertical = float(np.max(np.abs(vz)))
    max_angular = float(np.max(angular))

    torque_values = [
        abs(r[k])
        for r in rows
        for k in ("tau_fl", "tau_fr", "tau_rl", "tau_rr")
        if np.isfinite(r[k])
    ]

    max_torque = max(torque_values, default=float("nan"))

    if np.isfinite(max_torque):
        torque_ok = max_torque <= ZERO_TORQUE
    else:
        torque_ok = False

    velocity_ok = (
        max_horizontal <= MAX_LINEAR_SPEED
        and max_vertical <= MAX_VERTICAL_SPEED
        and max_angular <= MAX_ANGULAR_SPEED
    )

    sample_rate = (
        1.0 / np.median(np.diff(t))
        if len(t) >= 2 else float("nan")
    )

    if velocity_ok and torque_ok:
        diagnosis = "速度稳定性与实际扭矩指标通过"
    else:
        diagnosis = "未通过或数据不完整，需要检查"

    report = f"""
四轮车辆静置测试报告
====================

仿真时长：{t[-1] - t[0]:.6f} s
采样点数：{len(rows)}
平均采样频率：{sample_rate:.2f} Hz

最大水平速度：{max_horizontal:.8e} m/s
最大垂向速度：{max_vertical:.8e} m/s
最大角速度：{max_angular:.8e} rad/s
最大实际轮端扭矩：{max_torque:.8e} N·m

工程诊断阈值：
水平速度 <= {MAX_LINEAR_SPEED} m/s
垂向速度 <= {MAX_VERTICAL_SPEED} m/s
角速度 <= {MAX_ANGULAR_SPEED} rad/s
实际轮端扭矩 <= {ZERO_TORQUE} N·m

速度稳定性：{"PASS" if velocity_ok else "FAIL"}
扭矩检查：{"PASS" if torque_ok else "FAIL"}

综合诊断：{diagnosis}

注意：
当前 body_twist 只提供速度和角速度。
本脚本没有将位置、姿态或四轮接触状态伪装成已测数据。
位置和姿态仍需通过实际可用的 Gazebo Pose 话题补充。

发现的 Pose 相关话题：
{chr(10).join(pose_topics) if pose_topics else "未发现"}

本次没有发送驱动或制动指令。
"""

    report_path.write_text(report, encoding="utf-8")

    print("\n测试结果已保存：")
    print(csv_path)
    print(plot_path)
    print(acc_path)
    print(report_path)

    print("\n" + report)


# =========================
# 6. 主程序
# =========================

def main():

    print("检查 Gazebo 话题...")

    topics = check_topics()

    pose_topics = [
        t for t in topics
        if "pose" in t.lower()
    ]

    events = queue.Queue()

    processes = []

    rows = []

    latest_torque = None
    latest_torque_wall = 0

    start_sim = None
    last_sim = None
    last_progress_wall = time.monotonic()

    print("开始订阅车身速度和实际扭矩...")

    try:
        processes.append(
            start_subscriber(BODY_TOPIC, events)
        )

        processes.append(
            start_subscriber(TORQUE_TOPIC, events)
        )

        print(f"等待仿真时间推进，目标 {DURATION} 秒...")

        while True:

            now = time.monotonic()

            if now - last_progress_wall > 15:
                raise RuntimeError(
                    "仿真时间没有推进。"
                    "请检查 Gazebo 是否处于播放状态。"
                )

            try:
                topic, wall_time, block = events.get(
                    timeout=1
                )
            except queue.Empty:
                continue

            if topic == TORQUE_TOPIC:
                values = parse_torque(block)

                if values is not None:
                    latest_torque = values
                    latest_torque_wall = wall_time

                continue

            try:
                sim_time, linear, angular = parse_body(block)
            except ValueError:
                continue

            if latest_torque is None:
                continue

            if wall_time - latest_torque_wall > 0.2:
                torque = [float("nan")] * 4
            else:
                torque = latest_torque.copy()

            if start_sim is None:

                if any(
                    abs(v) > ZERO_TORQUE
                    for v in torque
                    if np.isfinite(v)
                ):
                    raise RuntimeError(
                        "检测到非零实际轮端扭矩。"
                        "请先停止外部控制指令，再运行静置测试。"
                    )

                start_sim = sim_time
                last_sim = sim_time
                last_progress_wall = wall_time

            if sim_time <= last_sim:
                continue

            last_sim = sim_time
            last_progress_wall = wall_time

            elapsed = sim_time - start_sim

            rows.append({
                "sim_time": sim_time,
                "elapsed": elapsed,

                "vx": linear[0],
                "vy": linear[1],
                "vz": linear[2],

                "wx": angular[0],
                "wy": angular[1],
                "wz": angular[2],

                "ax": 0.0,
                "ay": 0.0,
                "az": 0.0,

                "tau_fl": torque[0],
                "tau_fr": torque[1],
                "tau_rl": torque[2],
                "tau_rr": torque[3],
            })

            if elapsed >= DURATION:
                break

    finally:
        for process in processes:
            process.terminate()

        for process in processes:
            try:
                process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                process.kill()

    if len(rows) < 3:
        raise RuntimeError("有效采样点不足，无法完成测试")

    save_results(rows, True, pose_topics)


if __name__ == "__main__":
    main()
