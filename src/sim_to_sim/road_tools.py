"""从现有碰撞道路读取坡形；给Python测试模型增加按位置变化的坡度。"""
from copy import deepcopy
import math
import xml.etree.ElementTree as ET

from src.simple_vehicle.env import SpeedControlEnv
from src.simple_vehicle.model import ROOT, VehicleModel
from src.longitudinal_control.slope5_flat.pid_loop import read_road_profile, slope_at_x


def load_road(scene):
    world = ET.parse(ROOT / scene).getroot().find("world")
    profile = read_road_profile(world)  # 从box碰撞体读取，沿用原实验的几何检查。
    pose = list(map(float, world.findtext("include/pose").split()))
    if len(pose) != 6 or any(abs(v) > 1e-9 for v in pose[3:]):
        raise ValueError("路线测试应从坡底平地、零姿态起步")
    road_angle(profile, pose[0])
    return profile, pose


def road_angle(profile, x):
    angle = slope_at_x(profile, x)
    if angle is None:
        raise ValueError(f"位置x={x:g} m已超出道路范围")
    return angle


class RoadModel:
    """继续使用原受力计算；每1 ms按世界x查询坡角，不重置速度。"""

    def __init__(self, parameters, profile, initial_x):
        self.parameters = dict(parameters)
        self.profile, self.initial_x = profile, initial_x
        self.dt = parameters["control_dt_s"]
        self.substeps = round(self.dt/parameters["physics_dt_s"])
        # 内层每次只推进一个物理子步；外层仍保持原0.02 s控制周期。
        inner = dict(parameters)
        inner["control_dt_s"] = parameters["physics_dt_s"]
        self.integrator = VehicleModel(inner)
        self.reset()

    @property
    def speed_m_s(self):
        return self.integrator.speed_m_s

    def reset(self, speed_m_s=0.0):
        self.integrator.reset(speed_m_s)
        self.x_m, self.elapsed_steps = self.initial_x, 0

    def advance(self, action):
        mean_keys = ("mean_contact_force_n", "mean_acceleration_m_s2", "mean_rolling_resistance_n",
                     "mean_air_resistance_n", "traction_limited_fraction")
        totals = dict.fromkeys(mean_keys, 0.0)
        for _ in range(self.substeps):
            angle = road_angle(self.profile, self.x_m)
            self.integrator.slope = math.radians(angle)
            self.integrator.parameters["slope_deg"] = angle
            previous_s = self.integrator.position_m
            info = self.integrator.advance(action)
            # 原模型position_m是沿路里程，投影成道路的世界x用于查坡角。
            self.x_m += (info["position_m"]-previous_s)*math.cos(self.integrator.slope)
            for key in mean_keys:
                totals[key] += info[key]
        self.elapsed_steps += 1
        info.update({key: value/self.substeps for key, value in totals.items()})
        info.update(time_s=self.elapsed_steps*round(self.dt*1e9)/1e9, x_m=self.x_m,
                    slope_deg=road_angle(self.profile, self.x_m))
        return info


class RoadSpeedEnv(SpeedControlEnv):
    """只替换测试时的道路模型，观测、奖励、动作映射和终止逻辑均复用。"""

    def __init__(self, config, profile, initial_x):
        super().__init__(config=config)
        self.model = RoadModel(deepcopy(config["vehicle"]), profile, initial_x)
