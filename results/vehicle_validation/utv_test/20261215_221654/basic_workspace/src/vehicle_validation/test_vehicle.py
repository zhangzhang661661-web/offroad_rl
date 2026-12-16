#!/usr/bin/python3
"""Run the five basic vehicle physics checks using existing Gazebo interfaces."""
import argparse
import bisect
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

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "results/vehicle_validation/rest"
TEST = "rest"
TEST_TORQUE = 70.00875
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
                                       "Actuator torque (N m)", "Attitude (deg)")):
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


def phase_at(ns):
    """Nominal schedule, evaluated using simulation time only."""
    if TEST == "slope":
        return 3
    if TEST == "rest" or ns < 2_000_000_000:
        return 0
    if TEST == "brake" and ns >= 5_000_000_000:
        return 2
    return 1


def collect(config, mass_factor):
    from gz.transport13 import Node
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.msgs10.twist_pb2 import Twist
    from gz.msgs10.float_v_pb2 import Float_V
    from gz.msgs10.double_pb2 import Double
    from gz.msgs10.empty_pb2 import Empty
    from gz.msgs10.scene_pb2 import Scene
    from gz.msgs10.world_stats_pb2 import WorldStatistics
    from gz.math7 import Pose3d, Quaterniond, Vector3d

    duration = 9 if TEST == "brake" else 5
    end_ns = duration * 1_000_000_000
    world_path = ROOT / ("scenes/slope/slope.sdf" if TEST == "slope" else "scenes/flat/flat.sdf")
    world_tree = ET.parse(world_path)
    world = world_tree.getroot().find("world")
    step = float(world.findtext("physics/max_step_size"))
    if step != .001:
        raise RuntimeError("Expected the unchanged 0.001 s physics step.")
    if min(config["max_drive_nm"], config["max_brake_nm"]) < 1:
        raise RuntimeError("Test commands exceed existing actuator limits.")
    normal = Vector3d(*map(float, world.findtext(
        "model[@name='ground']/link/collision/geometry/plane/normal").split()))
    slope = math.atan2(-normal.x(), normal.z())
    model = ET.parse(ROOT / "models/four_wheel/model.sdf").getroot().find("model")
    cylinders = {}
    for wheel in WHEELS:
        collision = model.find(f"link[@name='{wheel}']/collision")
        if collision.find("pose") is not None:
            raise RuntimeError("Expected baseline collision frames at wheel origins.")
        cylinder = collision.find("geometry/cylinder")
        cylinders[wheel] = (float(cylinder.findtext("radius")), float(cylinder.findtext("length")))

    # Only this temporary mass case changes; the baseline files are read-only.
    temporary = tempfile.TemporaryDirectory(prefix="offroad-case-")
    if TEST == "mass":
        inertial = model.find("link[@name='chassis']/inertial")
        mass = inertial.find("mass")
        mass.text = str(float(mass.text) * mass_factor)
        for element in inertial.find("inertia"):
            element.text = str(float(element.text) * mass_factor)
        include = world.find("include")
        ET.SubElement(model, "pose").text = include.findtext("pose")
        world.remove(include)
        world.append(model)
        world_path = Path(temporary.name) / "mass.sdf"
        world_tree.write(world_path, encoding="unicode", xml_declaration=True)

    env = {**os.environ, "GZ_PARTITION": f"offroad_{TEST}_{os.getpid()}_{mass_factor}",
           "GZ_SIM_RESOURCE_PATH": str(ROOT / "models"),
           "GZ_SIM_SYSTEM_PLUGIN_PATH": str(ROOT / "build")}
    os.environ["GZ_PARTITION"] = env["GZ_PARTITION"]
    node = Node()
    publishers = [node.advertise(f"/four_wheel/{w}/{mode}_nm", Double)
                  for mode in ("drive", "brake") for w in WHEELS]
    poses, velocities, feedback, stats = {}, {}, {}, {}
    sent = []
    errors = []
    next_refresh = 0
    last_phase = None
    latest_ns = 0

    def stamp(msg):
        return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nsec

    def on_velocity(msg):
        nonlocal next_refresh, last_phase, latest_ns
        ns = stamp(msg)
        velocities[ns] = msg
        latest_ns = max(latest_ns, ns)
        # Refresh at 50 Hz of observed simulation time, plus every phase change.
        # Publishing is asynchronous; actual transition times are checked below.
        phase = phase_at(ns)
        if ns >= next_refresh or phase != last_phase:
            drive, brake = TEST_TORQUE * float(phase == 1), TEST_TORQUE * float(phase == 2)
            for publisher, value in zip(publishers, [drive]*4 + [brake]*4):
                if not publisher.publish(Double(data=value)):
                    errors.append(f"Publish failed at observed simulation time {ns/1e9}")
            sent.append((ns, drive, brake))
            next_refresh = ns + 20_000_000
            last_phase = phase

    def on_feedback(msg):
        if not msg.HasField("header") or not msg.header.HasField("stamp"):
            errors.append("Missing torque timestamp; rebuild FourWheelSystem.")
            return
        feedback[stamp(msg)] = tuple(msg.data)

    def on_stats(msg):
        ns = msg.sim_time.sec * 1_000_000_000 + msg.sim_time.nsec
        stats[ns] = bool(msg.paused)

    contact_trace = {}
    subscriptions = (
        (Float_V, "/four_wheel/wheel_contact", lambda m: contact_trace.__setitem__(stamp(m), tuple(m.data))),
        (Pose_V, "/world/stage2/pose/info", lambda m: poses.__setitem__(stamp(m), m)),
        (Twist, "/four_wheel/body_twist", on_velocity),
        (Float_V, "/four_wheel/applied_state", on_feedback),
        (WorldStatistics, "/world/stage2/stats", on_stats))
    for message, topic, callback in subscriptions:
        node.subscribe(message, topic, callback)

    def control(paused):
        # Separate CLI process leaves the Python subscription callbacks unblocked.
        reply = subprocess.run(
            ["gz", "service", "--service", "/world/stage2/control",
             "--reqtype", "gz.msgs.WorldControl", "--reptype", "gz.msgs.Boolean",
             "--timeout", "5000", "--req", "pause: " + str(paused).lower()],
            env=env, capture_output=True, text=True, timeout=10, check=True)
        if "data: true" not in reply.stdout:
            raise RuntimeError("World control request failed: " + reply.stdout)

    logs = []
    server = subprocess.Popen(
        ["gz", "sim", "-s", "--iterations", str(round(duration/step)),
         "--seed", str(config["seed"]), "-v", "2", str(world_path)],
        env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
        text=True, start_new_session=True)
    reader = threading.Thread(target=lambda: logs.extend(server.stdout), daemon=True)
    reader.start()
    gui = None
    try:
        scene = None
        for _ in range(30):
            ok, response = node.request("/world/stage2/scene/info", Empty(), Empty, Scene, 300)
            if ok:
                scene = response
                break
            if server.poll() is not None:
                raise RuntimeError("Server exited at startup.")
            time.sleep(.1)  # Startup discovery uses wall time; experiment phases do not.
        if scene is None:
            raise RuntimeError("Scene service unavailable.")
        vehicle = next(m for m in scene.model if m.name == "four_wheel")
        link_ids = {link.name: link.id for link in vehicle.link}
        if args.gui:
            # Verified workaround for Qt's AT-SPI destructor crash, GUI process only.
            gui_env = {**env, "DBUS_SESSION_BUS_ADDRESS": "unix:path=/dev/null",
                       "GSETTINGS_BACKEND": "memory"}
            gui = subprocess.Popen(["gz", "sim", "-g"], env=gui_env, start_new_session=True)
            deadline = time.monotonic() + 30
            while "/gui/move_to" not in node.service_list():
                if gui.poll() is not None or time.monotonic() > deadline:
                    raise RuntimeError("GUI did not initialize.")
                time.sleep(.1)
        deadline = time.monotonic() + 10
        while 0 not in velocities or 0 not in feedback:
            if time.monotonic() > deadline:
                raise RuntimeError("Stamped feedback unavailable; run bash scripts/vehicle_validation/build.sh.")
            time.sleep(.02)
        if gui is not None:
            input("Gazebo 已准备就绪。回到终端按 Enter 开始测试，播放由脚本控制。")
            if gui.poll() is not None:
                raise RuntimeError("GUI was closed before the test started.")
            if latest_ns != 0:
                raise RuntimeError("仿真已提前运行，请重新测试，并通过终端 Enter 开始。")
        # One start request; no pauses occur inside the measured interval.
        control(False)
        deadline = time.monotonic() + 90
        # Gazebo counts only running physics iterations, then exits itself.
        # This bounds the experiment duration without an external stop RPC.
        while server.poll() is None:
            if time.monotonic() > deadline:
                raise RuntimeError("Continuous simulation did not finish.")
            time.sleep(.01)
        time.sleep(.1)  # Drain final transport messages after server completion.
        if gui is not None and gui.poll() is None:
            print("仿真已完成，窗口保留供查看。请手动关闭 Gazebo，随后保存结果与报告。", flush=True)
            gui.wait()
    finally:
        try:
            for process in (gui, server):
                if process is not None and process.poll() is None:
                    os.killpg(process.pid, signal.SIGINT)
                    try:
                        process.wait(timeout=10)
                    except subprocess.TimeoutExpired:
                        os.killpg(process.pid, signal.SIGKILL)
                        process.wait()
        finally:
            reader.join(timeout=2)
            for _, topic, _ in subscriptions:
                node.unsubscribe(topic)
            temporary.cleanup()

    trace = ROOT / "audit" / TEST / str(mass_factor)
    trace.mkdir(parents=True, exist_ok=True)
    with (trace/"contact.csv").open("w") as stream:
        writer = csv.writer(stream)
        writer.writerow(["time_ns","fl","fr","rl","rr"])
        for ns, values in sorted(contact_trace.items()): writer.writerow([ns, *values])
    (trace/"server.log").write_text("".join(logs))
    def pose(message):
        p, q = message.position, message.orientation
        return Pose3d(Vector3d(p.x, p.y, p.z), Quaterniond(q.w, q.x, q.y, q.z))

    rows = []
    sent_times = [entry[0] for entry in sent]
    for ns in sorted(poses.keys() & velocities.keys() & feedback.keys()):
        if not 0 < ns <= end_ns:
            continue
        by_id = {p.id: p for p in poses[ns].pose}
        if not all(i in by_id for i in (vehicle.id, *link_ids.values())):
            continue
        state = feedback[ns]
        if len(state) != 8:
            raise RuntimeError("Expected four torque and four wheel-speed values.")
        model_pose = pose(by_id[vehicle.id])
        chassis = model_pose * pose(by_id[link_ids["chassis"]])
        v = velocities[ns]
        angles = chassis.rot().euler()
        sent_ns, drive, brake = sent[max(0, bisect.bisect_right(sent_times, ns)-1)]
        row = dict(time_s=ns/1e9, phase=phase_at(ns),
                   chassis_mass_kg=config["chassis_mass"]*mass_factor,
                   total_mass_kg=config["chassis_mass"]*mass_factor+4*config["wheel_mass"],
                   slope_deg=math.degrees(slope), command_observed_sim_s=sent_ns/1e9,
                   x_m=chassis.pos().x(), y_m=chassis.pos().y(), z_m=chassis.pos().z(),
                   vx_body_m_s=v.linear.x, vy_body_m_s=v.linear.y, vz_body_m_s=v.linear.z,
                   speed_m_s=math.sqrt(v.linear.x**2+v.linear.y**2+v.linear.z**2),
                   wx_body_rad_s=v.angular.x, wy_body_rad_s=v.angular.y, wz_body_rad_s=v.angular.z,
                   roll_rad=angles.x(), pitch_rad=angles.y(), yaw_rad=angles.z(),
                   ground_normal_height_m=normal.dot(chassis.pos()))
        for i, wheel in enumerate(WHEELS):
            wheel_pose = model_pose * pose(by_id[link_ids[wheel]])
            radius, length = cylinders[wheel]
            axis = wheel_pose.rot().rotate_vector(Vector3d(0, 0, 1))
            extent = radius*math.sqrt(max(0, 1-axis.z()**2))+length/2*abs(axis.z())
            axis_normal = normal.dot(axis)
            normal_extent = radius*math.sqrt(max(0, 1-axis_normal**2))+length/2*abs(axis_normal)
            row[wheel+"_center_z_m"] = wheel_pose.pos().z()
            row[wheel+"_bottom_z_m"] = wheel_pose.pos().z()-extent
            row[wheel+"_ground_clearance_m"] = normal.dot(wheel_pose.pos())-normal_extent
            row[wheel+"_drive_command_nm"] = drive
            row[wheel+"_brake_command_nm"] = brake
            row[wheel+"_applied_nm"] = state[i]
            row[wheel+"_omega_rad_s"] = state[4+i]
        rows.append(row)
    if len(rows) < 3:
        raise RuntimeError("Insufficient exactly synchronized state/torque samples.")

    # Differentiate over approximately 0.1 s to reduce numerical noise.
    import numpy as np
    t = np.array([r["time_s"] for r in rows])
    vx = np.array([r["vx_body_m_s"] for r in rows])
    for i, row in enumerate(rows):
        lo = max(0, int(np.searchsorted(t, t[i]-.05)))
        hi = min(len(rows)-1, int(np.searchsorted(t, t[i]+.05)))
        row["ax_body_m_s2"] = (vx[hi]-vx[lo])/(t[hi]-t[lo])

    raw = sorted((ns, data) for ns, data in feedback.items() if 0 < ns <= end_ns)
    max_raw_gap = max((b[0]-a[0])/1e9 for a, b in zip(raw, raw[1:]))
    refresh_gap = max((b[0]-a[0])/1e9 for a, b in zip(sent, sent[1:]))
    return dict(rows=rows, raw=raw, errors=errors, max_raw_gap=max_raw_gap,
                refresh_gap=refresh_gap, final_sim_s=latest_ns/1e9, partition=env["GZ_PARTITION"],
                unexpected_pause=any(paused for ns, paused in stats.items() if 0 < ns < end_ns),
                server_exit=server.returncode, gui_exit=gui.returncode if gui is not None else None,
                log="".join(logs))


def evaluate(run, config):
    rows, raw = run["rows"], run["raw"]
    duration = 9 if TEST == "brake" else 5
    t = [r["time_s"] for r in rows]
    gap = max(b-a for a, b in zip(t, t[1:]))
    checks = {
        "状态完整、有限且时间递增（覆盖起止50 ms内，最大间隔≤50 ms）":
            rows[0]["time_s"] <= .05 and rows[-1]["time_s"] >= duration-.05 and
            0 < min(b-a for a, b in zip(t, t[1:])) and gap <= .05 and
            all(math.isfinite(v) for row in rows for v in row.values()),
        "带时间戳扭矩连续覆盖（最大间隔≤10 ms）":
            bool(raw) and raw[0][0] <= 10_000_000 and raw[-1][0] >= (duration-.01)*1e9 and
            run["max_raw_gap"] <= .01 and all(len(s)==8 and all(math.isfinite(v) for v in s) for _,s in raw),
        "仿真区间未暂停": not run["unexpected_pause"],
        "指令刷新间隔≤50 ms且无通信错误": run["refresh_gap"] <= .05 and not run["errors"],
    }
    metrics = [f"- {len(rows)} 组精确时间戳同步样本，{t[0]:.6f}–{t[-1]:.6f} s，最大间隔 {gap:.6f} s。",
               f"- 指令最大仿真时间刷新间隔 {run['refresh_gap']:.6f} s；停机前最后观测仿真时间 {run['final_sim_s']:.6f} s。"]
    transitions = [2] if TEST in ("drive", "brake", "mass") else []
    if TEST == "brake":
        transitions.append(5)
    for target in transitions:
        window = [(ns,s) for ns,s in raw if (target-.1)*1e9 <= ns <= (target+.2)*1e9]
        threshold = (lambda x: x > .5) if target == 2 else (lambda x: x < -.5)
        first = []
        for i in range(4):
            first.append(next((ns/1e9 for ns,s in window if threshold(s[i])), None))
        ok = all(v is not None and target <= v <= target+.05 for v in first)
        checks[f"{target} s 四轮实际扭矩切换误差0–50 ms"] = ok
        metrics.append(f"- {target} s 切换，各轮首次实测生效时间 {first} s；"
                       f"相对计划误差 {[None if v is None else round((v-target)*1000,3) for v in first]} ms。")
    # Exclude only the explicitly checked transition allowance, not steady-state dropouts.
    steady = [(ns,s) for ns,s in raw
              if all(not target <= ns/1e9 <= target+.05 for target in transitions)]
    if TEST in ("rest", "slope"):
        checks["零驱动、零制动，实测扭矩为零"] = all(all(abs(v)<1e-8 for v in s[:4]) for _,s in raw)
    else:
        previous = {b[0]: a[1] for a, b in zip(raw, raw[1:])}
        torque_matches = True
        for ns, state in steady:
            phase = phase_at(ns)
            for i in range(4):
                expected, tolerance = 0.0, 1e-6 * TEST_TORQUE
                if phase == 1:
                    expected = TEST_TORQUE
                elif phase == 2:
                    expected = -TEST_TORQUE * math.tanh(previous.get(ns, state)[i+4]/config["brake_regularization_rad_s"])
                    tolerance = .02 * TEST_TORQUE
                torque_matches = torque_matches and abs(state[i]-expected) <= tolerance
        checks["稳定阶段实际执行器扭矩符合指令，无超时归零"] = torque_matches
        settled = [r for r in rows if 1.5 <= r["time_s"] < 2]
        checks["驱动前速度≤0.01 m/s"] = bool(settled) and max(r["speed_m_s"] for r in settled) <= .01

    penetration = max(0,-min(r[w+"_ground_clearance_m"] for r in rows for w in WHEELS))
    late = [r for r in rows if r["time_s"] >= 2]
    height_range = max(r["ground_normal_height_m"] for r in late)-min(r["ground_normal_height_m"] for r in late)
    tilt = max(max(abs(r["roll_rad"]),abs(r["pitch_rad"]+math.radians(r["slope_deg"]))) for r in rows)
    checks["几何穿透≤2 mm，横滚及相对坡面俯仰≤5°"] = penetration <= .002 and tilt <= math.radians(5)
    checks["2 s后法向高度极差≤2 mm"] = height_range <= .002
    metrics.append(f"- 最大采样穿透 {penetration*1000:.6g} mm；2 s后法向高度极差 {height_range*1000:.6g} mm；最大姿态偏差 {math.degrees(tilt):.6g}°。")
    if TEST != "slope":
        checks["2 s后竖直速度≤0.01 m/s"] = max(abs(r["vz_body_m_s"]) for r in late) <= .01

    def near(target):
        return min(rows, key=lambda r:abs(r["time_s"]-target))

    if TEST == "rest":
        checks["静置三维速度≤0.01 m/s"] = max(r["speed_m_s"] for r in late) <= .01
        metrics.append(f"- 稳定后三维最大速度 {max(r['speed_m_s'] for r in late):.6g} m/s。")
    if TEST in ("drive", "mass", "brake"):
        start, stop = near(2), near(5)
        accel = (stop["vx_body_m_s"]-start["vx_body_m_s"])/(stop["time_s"]-start["time_s"])
        ideal = 4*TEST_TORQUE/(config["wheel_radius"]*start["total_mass_kg"])
        driven = [r for r in rows if 2.05 < r["time_s"] < 5]
        checks["向前运动且速度增长"] = (
            stop["x_m"]-start["x_m"]>.1 and stop["vx_body_m_s"]-start["vx_body_m_s"]>.1 and
            min(b["vx_body_m_s"]-a["vx_body_m_s"] for a,b in zip(driven,driven[1:])) >= -.02)
        checks["平均加速度在理想参考值0.5–1.5倍内"] = .5*ideal <= accel <= 1.5*ideal
        metrics.append(f"- 整车 {start['total_mass_kg']:g} kg，驱动末速 {stop['vx_body_m_s']:.6g} m/s，平均加速度 {accel:.6g} m/s²，理想参考 {ideal:.6g} m/s²。")
        run["acceleration"] = accel
    if TEST == "brake":
        onset, final = near(5), rows[-1]
        braking = [r for r in rows if r["time_s"] > 5.05]
        powers = [s[i]*s[i+4] for ns,s in raw if ns > 5.05e9 for i in range(4)]
        checks["制动前速度>0.5，末速≤0.15 m/s且降低≥80%"] = (
            onset["vx_body_m_s"]>.5 and abs(final["vx_body_m_s"]) <= min(.15,.2*onset["vx_body_m_s"]))
        checks["制动期间速度无明显增长或反向（容差0.02 m/s）"] = (
            min(r["vx_body_m_s"] for r in braking) >= -.02 and
            max(b["vx_body_m_s"]-a["vx_body_m_s"] for a,b in zip(braking,braking[1:])) <= .02)
        checks["制动扭矩幅值≤70.00875 N·m且耗散（τω≤1e-5 W）"] = (
            max(powers) <= 1e-5 and min(powers)<-.1 and
            all(abs(s[i])<=TEST_TORQUE*1.000001 for ns,s in raw if ns>5.05e9 for i in range(4)))
        metrics.append(f"- 制动起点 {onset['vx_body_m_s']:.6g} m/s，末速 {final['vx_body_m_s']:.6g} m/s；最大τ·ω {max(powers):.6g} W。")
    if TEST == "slope":
        first, final = near(1), rows[-1]
        accel = (final["vx_body_m_s"]-first["vx_body_m_s"])/(final["time_s"]-first["time_s"])
        gravity = -9.81*math.sin(math.radians(5))
        checks["5°坡道无驱动后退下滑"] = (
            abs(first["slope_deg"]-5)<1e-8 and final["vx_body_m_s"]<-.2 and final["x_m"]-first["x_m"]<-.2)
        checks["下滑平均加速度为负，量级在重力参考0.2–1.5倍"] = .2*abs(gravity) <= -accel <= 1.5*abs(gravity)
        metrics.append(f"- 坡道末速 {final['vx_body_m_s']:.6g} m/s，平均加速度 {accel:.6g} m/s²，重力参考 {gravity:.6g} m/s²，末俯仰 {math.degrees(final['pitch_rad']):.6g}°。")
    return checks, metrics


def main():
    if not (ROOT / "build/libFourWheelSystem.so").exists():
        raise RuntimeError("Run bash scripts/vehicle_validation/build.sh first.")
    config = json.loads((ROOT / "configs/vehicle.json").read_text())
    runs, checks, metrics, runtime = [], {}, [], []
    for factor in ((1, 2) if TEST == "mass" else (1,)):
        print(f"Running {TEST}: chassis {config['chassis_mass']*factor:g} kg, continuous simulation", flush=True)
        run = collect(config, factor)
        runs.append(run)
        case_checks, case_metrics = evaluate(run, config)
        prefix = f"{run['rows'][0]['total_mass_kg']:g} kg "
        checks.update({prefix+k:v for k,v in case_checks.items()})
        metrics.extend(case_metrics)
        runtime.append(f"- {prefix}Server退出码 {run['server_exit']}；GUI退出码 {run['gui_exit'] if args.gui else '未启用'}；通信分区 {run['partition']}。")
        runtime.extend(f"- 通信异常 {error}" for error in run["errors"])
        if not all(case_checks.values()):
            break
    if TEST == "mass" and len(runs)==2:
        checks["重车加速度降低至少15%"] = 0 < runs[1]["acceleration"] < .85*runs[0]["acceleration"]
        metrics.append(f"- 重/基准加速度比 {runs[1]['acceleration']/runs[0]['acceleration']:.6g}。")
    if TEST == "mass":
        inertia = ET.parse(ROOT/"models/four_wheel/model.sdf").find("model/link[@name='chassis']/inertial")
        for factor in (1,2):
            mass = config["chassis_mass"]*factor
            total = mass+4*config["wheel_mass"]
            com = (mass*config["chassis_z"]+4*config["wheel_mass"]*config["wheel_radius"])/total
            diag = [float(inertia.findtext("inertia/"+k))*factor for k in ("ixx","iyy","izz")]
            metrics.append(f"- 车身{mass:g} kg / 整车{total:g} kg：车身均匀增密、局部质心不变，惯量对角项{diag} kg·m²；整车质心(0,0,{com:.8g}) m。")
        checks["两种质量工况均完成"] = len(runs)==2
    rows = [r for run in runs for r in run["rows"]]
    OUT.mkdir(parents=True, exist_ok=False)
    with (OUT/"timeseries.csv").open("w") as stream:
        writer = csv.DictWriter(stream,fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
    passed = all(checks.values())
    runtime_ok = all(run["server_exit"]==0 and (not args.gui or run["gui_exit"]==0) for run in runs)
    versions = subprocess.run(["gz","sim","--versions"],capture_output=True,text=True,check=True).stdout.strip()
    paths = [ROOT/"configs/vehicle.json", ROOT/"models/four_wheel/model.sdf",
             ROOT/"models/four_wheel/FourWheelSystem.cc", ROOT/"build/libFourWheelSystem.so",
             ROOT/"scenes/flat/flat.sdf", Path(__file__)]
    if TEST=="slope":
        paths.append(ROOT/"scenes/slope/slope.sdf")
    hashes = "\n".join(f"- {p.relative_to(ROOT)} SHA256 {hashlib.sha256(p.read_bytes()).hexdigest()}" for p in paths)
    report = f"""# {TEST} 动力学与采集检查 {'PASS' if passed else 'FAIL'}

运行命令 `/usr/bin/python3 src/vehicle_validation/test_vehicle.py {TEST}{' --gui' if args.gui else ''}`

Gazebo Sim {versions}，seed={config['seed']}，物理步长0.001 s。
启动发现阶段保持暂停，准备就绪后只解除暂停一次，随后连续运行。
使用Gazebo原生--iterations限制5000步（5 s）或9000步（9 s），服务端自行结束，结束时刻不依赖Python停止请求。
drive/mass在2 s切换为每轮+70.00875 N·m；brake在5 s切为每轮70.00875 N·m制动幅值、驱动归零；rest/slope均为零。
CSV phase表示预定阶段，0静置、1驱动、2制动、3坡道自由运动。

## 判断

{chr(10).join(f"- {'PASS' if ok else 'FAIL'} {key}" for key,ok in checks.items())}

## 关键结果

{chr(10).join(metrics)}

## 进程运行检查 {'PASS' if runtime_ok else 'FAIL'}

{chr(10).join(runtime)}

GUI采用已验证的进程级D-Bus隔离和内存偏好设置以规避Qt退出崩溃，该窗口读屏和桌面偏好持久化受限。
GUI加载后等待终端Enter开始；服务端完成限定步数后自行退出，窗口保留，手动关闭后保存报告。
异常中断时清理仍运行的进程；真实退出码保留。
GUI退出状态独立于动力学结果；运行期间GUI异常会另记通信/运行错误。

## 数据来源和精度

车身速度来自body_twist，位置姿态来自pose/info。对模型和Link相对位姿组合，姿态、速度、
applied_state仅按完全相同的仿真时间戳取交集；最大缺口超过50 ms判失败。
新观测话题 /four_wheel/applied_state 类型gz.msgs.Float_V，Header为PostUpdate仿真时刻，
data顺序为fl/fr/rl/rr的实际执行器合扭矩(N·m)，再接四轮关节速度(rad/s)。
数据为Float_V的float32精度；扭矩是本步传入Joint::SetForce的值，轮地牵引力和接触力未测量。
原无时间戳反馈不参与时间匹配。

指令以每20 ms观测仿真时间刷新，并在阶段切换时立即发送。CSV的drive_command_nm/brake_command_nm
表示在command_observed_sim_s对应的仿真时间回调中发出的指令，非执行器接收时刻。
外部Python调度和话题传输无法保证严格1 ms同步。报告用高频带时间戳实际扭矩逐轮寻找生效时间，
要求无提前切换且延迟≤50 ms，检测50 ms允许切换区间以外的稳定扭矩丢失，超限判失败。
制动切换存在短暂异步到达窗口，幅值误差按现有平滑制动规律与轮速核对，2e-2 N·m容差允许
PreUpdate读轮速与PostUpdate当前轮速相差一个物理步；同时独立检查耗散方向。
上述时序指标是本次实测验收，无法保证任意机器负载下仍达标。

加速度采用真实纵向速度在约0.1 s窗口上的差分（边界单边），用于降低数值噪声，
切换附近会平滑阶跃，数据没有据此修改速度。车轮轮速直接读现有关节物理状态。
穿透由真实圆柱姿态、半径和宽度计算相对坡面最低点，非接触求解器深度。
2 mm穿透、高度极差，0.01 m/s稳定速度及5°姿态阈值沿用原基础判断。
4τ/(rm)和−g·sin坡角仅提供理想量级，车轮转动惯量、接触和滑移影响实际响应；
质量对照未测实际净牵引力，不能验证严格质量反比关系。
mass仅在临时世界修改车身质量与惯量；wheel质量、基准文件及接触参数保持原值。

## 复现信息

配置 `{json.dumps(config,ensure_ascii=False)}`

{hashes}

服务端输出

```text
{chr(10).join(run['log'] for run in runs).strip()}
```
"""
    (OUT/"report.md").write_text(report)
    plot()
    print(report.split("## 数据来源")[0],flush=True)
    print(f"Results saved to {OUT}",flush=True)
    return 0 if passed and runtime_ok else 1


if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("test", choices=("rest","drive","brake","mass","slope"), default="rest", nargs="?")
    parser.add_argument("--gui",action="store_true",help="Show Gazebo; press Enter to start, close the window manually")
    args = parser.parse_args()
    TEST = args.test
    OUT = ROOT/"results"/"vehicle_validation"/TEST/datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    try:
        sys.exit(main())
    except Exception as error:
        print(f"Vehicle test incomplete: {error}",file=sys.stderr)
        sys.exit(1)
