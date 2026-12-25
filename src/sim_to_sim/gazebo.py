"""Gazebo通信：确认指令后推进固定物理步，不设置车辆速度或位姿。"""
import math
import os
import signal
import subprocess
import sys
import threading
import time
import xml.etree.ElementTree as ET

from src.simple_vehicle.model import ROOT

# 使用系统Gazebo绑定，其他依赖仍来自offroad_rl环境。
sys.path.append("/usr/lib/python3/dist-packages")
from gz.transport13 import Node
from gz.msgs10.double_pb2 import Double
from gz.msgs10.double_v_pb2 import Double_V
from gz.msgs10.float_v_pb2 import Float_V
from gz.msgs10.twist_pb2 import Twist

WHEELS = ("fl", "fr", "rl", "rr")


class GazeboFlat:
    def __init__(self, settings, parameters, logfile):
        self.settings, self.parameters = settings, parameters
        self.condition = threading.Condition()
        self.data = {key: {} for key in ("speed", "pose", "contact", "state")}
        self.accepted = []
        self.process = None
        self.gui_process = None
        self.control_process = None
        self.time_ns = 0
        self.topics = []
        self.log = logfile.open("a")
        scene = ROOT / settings["scene"]
        world = ET.parse(scene).getroot().find("world")
        self.service = f"/world/{world.get('name')}/control"
        physics_dt = float(world.findtext("physics/max_step_size"))
        self.physics_ns = round(physics_dt*1e9)
        self.steps = round(settings["control_dt_s"]/physics_dt)
        if not math.isclose(self.steps*physics_dt, settings["control_dt_s"], abs_tol=1e-12):
            raise ValueError("控制周期必须为物理步长的整数倍")
        self.node = Node()
        self.drives = [self.node.advertise(f"/four_wheel/{w}/drive_nm", Double) for w in WHEELS]
        self.brakes = [self.node.advertise(f"/four_wheel/{w}/brake_nm", Double) for w in WHEELS]
        subscriptions = [(Twist, "/four_wheel/body_twist", self.receive_speed),
                         (Float_V, "/four_wheel/body_pose", lambda m: self.receive_vector("pose", m)),
                         (Float_V, "/four_wheel/wheel_contact", lambda m: self.receive_vector("contact", m)),
                         (Float_V, "/four_wheel/applied_state", lambda m: self.receive_vector("state", m)),
                         (Double_V, "/four_wheel/accepted_commands", self.receive_accepted)]
        for msg_type, topic, callback in subscriptions:
            if not self.node.subscribe(msg_type, topic, callback):
                raise RuntimeError(f"订阅失败：{topic}")
            self.topics.append(topic)
        command = ["/usr/bin/gz", "sim", "-s", "--seed", str(settings["simulator_seed"]),
                   "-v", "2", str(scene)]
        self.log.write("Command: "+" ".join(command)+"\n")
        self.log.flush()
        self.process = subprocess.Popen(command, stdout=self.log, stderr=subprocess.STDOUT,
                                        start_new_session=True)
        self.control_process = subprocess.Popen(
            ["/usr/bin/python3", "-u", "-m", "src.sim_to_sim.control_service", self.service],
            cwd=ROOT, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=self.log, text=True)

    @staticmethod
    def stamp(msg):
        if not msg.HasField("header") or not msg.header.HasField("stamp"):
            return None
        return msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nsec

    def receive_speed(self, msg):
        ns = self.stamp(msg)
        if ns is not None:
            with self.condition:
                self.data["speed"][ns] = float(msg.linear.x)
                self.condition.notify_all()

    def receive_vector(self, key, msg):
        ns = self.stamp(msg)
        if ns is not None:
            values = tuple(msg.data)
            with self.condition:
                # 同一时刻的暂停消息为-1，不覆盖该物理步已报告的接触状态。
                if key != "contact" or ns not in self.data[key] or any(v >= 0 for v in values):
                    self.data[key][ns] = values
                self.condition.notify_all()

    def receive_accepted(self, msg):
        with self.condition:
            self.accepted = list(msg.data)
            self.condition.notify_all()

    def wait(self, predicate, timeout=10):
        deadline = time.monotonic()+timeout
        with self.condition:
            while not predicate():
                if self.process.poll() is not None:
                    raise RuntimeError(f"Gazebo提前退出：{self.process.returncode}")
                if self.gui_process is not None and self.gui_process.poll() is not None:
                    raise RuntimeError("Gazebo窗口已关闭")
                remaining = deadline-time.monotonic()
                if remaining <= 0:
                    raise TimeoutError("等待Gazebo状态超时")
                self.condition.wait(min(remaining, .02))

    def advance_physics(self):
        self.control_process.stdin.write(f"{self.steps}\n")
        self.control_process.stdin.flush()
        if self.control_process.stdout.readline().strip() != "ok":
            raise RuntimeError("Gazebo步进请求失败，请查看gazebo.log")

    def reset(self):
        self.wait(lambda: 0 in self.data["speed"] and 0 in self.data["pose"], timeout=20)
        # 每条轨迹使用新服务器重新加载场景，完成完整物理重置。
        # 此处不在启动后再异步重建世界，避免与控制服务重新注册竞争。
        self.send_action(0.0)
        self.time_ns = 0
        speed = self.data["speed"][0]
        if abs(speed-self.settings["initial_speed_m_s"]) > 1e-7:
            raise RuntimeError("物理初速度与配置不一致")
        if self.settings.get("gui", False):
            # 与Server分开启动，继承相同通信分区；沿用已有脚本的GUI环境设置。
            self.gui_process = subprocess.Popen(
                ["/usr/bin/gz", "sim", "-g"], stdout=self.log, stderr=subprocess.STDOUT,
                env={**os.environ, "DBUS_SESSION_BUS_ADDRESS": "unix:path=/dev/null",
                     "GSETTINGS_BACKEND": "memory"}, start_new_session=True)
            input("窗口加载后，在终端按 Enter 开始本组（不要点击GUI播放）：")
            if self.gui_process.poll() is not None:
                raise RuntimeError("Gazebo窗口提前退出，请查看gazebo.log")
        return speed

    def send_action(self, action):
        drive = max(action, 0.0)*self.parameters["max_drive_nm"]
        brake = max(-action, 0.0)*self.parameters["max_brake_nm"]
        expected = [drive]*4+[brake]*4
        deadline = time.monotonic()+5
        while True:
            for publisher in self.drives:
                if not publisher.publish(Double(data=drive)):
                    raise RuntimeError("驱动指令发送失败")
            for publisher in self.brakes:
                if not publisher.publish(Double(data=brake)):
                    raise RuntimeError("制动指令发送失败")
            with self.condition:
                if self.accepted == expected:
                    return drive, brake
                if time.monotonic() >= deadline:
                    raise TimeoutError("插件未确认全部八个指令")
                self.condition.wait(.002)

    def step(self, action):
        if not math.isfinite(action) or not -1 <= action <= 1:
            raise ValueError("动作必须位于[-1,1]")
        drive, brake = self.send_action(action)
        start = self.time_ns
        self.advance_physics()
        self.time_ns += round(self.settings["control_dt_s"]*1e9)
        ns = self.time_ns
        self.wait(lambda: all(ns in self.data[key] for key in self.data)
                  and start+self.physics_ns in self.data["state"])
        with self.condition:
            sample = {key: values[ns] for key, values in self.data.items()}
            first = self.data["state"][start+self.physics_ns][:4]
            previous = self.data["state"].get(start, (0.0,)*8)[4:]
        if (not math.isfinite(sample["speed"]) or len(sample["pose"]) != 6
                or len(sample["contact"]) != 4 or len(sample["state"]) != 8):
            raise RuntimeError("物理状态缺失或无效")
        expected = [drive-brake*math.tanh(w/self.parameters["brake_regularization_rad_s"])
                    for w in previous]
        mapping_error = max(abs(a-b) for a, b in zip(first, expected))
        if mapping_error > 1e-4:
            raise RuntimeError(f"指令实际生效与预期不符：{mapping_error}")
        sample.update(drive=drive, brake=brake, mapping_error=mapping_error)
        return sample

    def close(self):
        if self.gui_process is not None:
            if self.gui_process.poll() is None:
                os.killpg(self.gui_process.pid, signal.SIGINT)
                try:
                    self.gui_process.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    os.killpg(self.gui_process.pid, signal.SIGKILL)
                    self.gui_process.wait()
            self.log.write(f"GUI return code: {self.gui_process.returncode}\n")
        if self.control_process is not None:
            self.control_process.stdin.close()
            self.control_process.wait(timeout=10)
        if self.process is not None and self.process.poll() is None:
            os.killpg(self.process.pid, signal.SIGINT)
            try:
                self.process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(self.process.pid, signal.SIGKILL)
                self.process.wait()
        for topic in self.topics:
            self.node.unsubscribe(topic)
        self.log.write(f"Server return code: {self.process.returncode if self.process else None}\n")
        self.log.close()
