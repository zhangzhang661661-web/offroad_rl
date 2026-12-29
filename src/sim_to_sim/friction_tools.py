"""分段路面的读取及Python牵引上限近似，不修改车辆或Gazebo场景。"""
from copy import deepcopy
import math
import xml.etree.ElementTree as ET

from src.simple_vehicle.env import SpeedControlEnv
from src.simple_vehicle.model import ROOT, VehicleModel
from src.longitudinal_control.mixed_friction.experiment import read_road, surface_at, friction_entries

WHEELS = ("fl", "fr", "rl", "rr")


def make_run_scene(settings, directory):
    """只在运行副本交换两区mu和显示颜色，保留源SDF。"""
    tree = ET.parse(ROOT / settings["scene"])
    world = tree.getroot().find("world")
    road = read_road(world)
    if settings["reverse_friction"]:
        if len(road) != 2:
            raise ValueError("当前反向摩擦实验只支持两个路面区域")
        link = world.find("model[@name='ground']/link[@name='ground_link']")
        collisions = sorted(link.findall("collision"),
                            key=lambda c: float(c.findtext("pose").split()[0]))
        visuals = [link.find(f"visual[@name='{c.get('name').replace('_collision', '_visual')}']")
                   for c in collisions]
        materials = [deepcopy(v.find("material")) for v in visuals]
        for collision, mu in zip(collisions, [r[2] for r in reversed(road)]):
            for key in ("mu", "mu2"):
                collision.find(f"surface/friction/ode/{key}").text = str(mu)
        for visual, material in zip(visuals, reversed(materials)):
            if material is not None:
                visual.remove(visual.find("material"))
                visual.append(material)
    path = directory / "mixed_friction.sdf"
    tree.write(path, encoding="utf-8", xml_declaration=True)
    return path


def load_scene(settings):
    world = ET.parse(ROOT / settings["scene"]).getroot().find("world")
    road = read_road(world)  # 沿用已有检查：等高、无缝、无重叠的100×20米道路。
    coefficients = settings["python_traction_coefficients"]
    if len(road) != len(coefficients) or any(not math.isfinite(c) or c < 0 for c in coefficients):
        raise ValueError("Python牵引系数须与路面分区一一对应，且有限、非负")
    pose = list(map(float, world.findtext("include/pose").split()))
    if (len(pose) != 6 or not all(map(math.isfinite, pose))
            or abs(pose[1]) > 1e-9 or any(abs(v) > 1e-9 for v in pose[3:])
            or surface_at(road, pose[0]) is None):
        raise ValueError("分段路面应从道路内、零姿态、沿X方向起步")
    profile = [(x0, x1, coefficient) for (x0, x1, _), coefficient in zip(road, coefficients)]
    return road, profile, pose


class FrictionModel:
    """每1 ms按车身x查询系数；默认使用原模型，允许对照时替换积分器。"""

    mean_keys = ("mean_contact_force_n", "mean_acceleration_m_s2", "mean_rolling_resistance_n",
                 "mean_air_resistance_n", "traction_limited_fraction")

    def __init__(self, parameters, profile, initial_x, integrator_class=VehicleModel):
        self.parameters = dict(parameters)
        self.profile, self.initial_x = profile, initial_x
        self.dt = parameters["control_dt_s"]
        self.substeps = round(self.dt / parameters["physics_dt_s"])
        inner = dict(parameters)
        inner["control_dt_s"] = parameters["physics_dt_s"]
        self.integrator = integrator_class(inner)
        self.reset()

    @property
    def speed_m_s(self):
        return self.integrator.speed_m_s

    def reset(self, speed_m_s=0.0):
        self.integrator.reset(speed_m_s)
        self.x_m, self.elapsed_steps = self.initial_x, 0

    def advance(self, action):
        totals = dict.fromkeys(self.mean_keys, 0.0)
        for _ in range(self.substeps):
            coefficient = surface_at(self.profile, self.x_m)
            if coefficient is None:
                raise ValueError(f"Python车辆已超出道路：x={self.x_m:g} m")
            self.integrator.parameters["traction_coefficient"] = coefficient
            previous = self.integrator.position_m
            info = self.integrator.advance(action)
            self.x_m += info["position_m"] - previous  # 本场景为水平直路。
            for key in self.mean_keys:
                totals[key] += info[key]
        self.elapsed_steps += 1
        info.update({key: value / self.substeps for key, value in totals.items()})
        info.update(time_s=self.elapsed_steps * round(self.dt * 1e9) / 1e9,
                    x_m=self.x_m, traction_coefficient_body=surface_at(self.profile, self.x_m))
        return info


class FrictionSpeedEnv(SpeedControlEnv):
    """复用原观测、奖励、重置和终止逻辑，只替换测试车辆的路面查询。"""

    def __init__(self, config, profile, initial_x):
        super().__init__(config=config)
        self.model = FrictionModel(deepcopy(config["vehicle"]), profile, initial_x)


def add_physical_fields(rows, road, vehicle):
    """速度和轮速均已来自插件；此处只计算轮速差、标注路面设置。"""
    for row in rows:
        mu = surface_at(road, row["x_m"])
        if mu is None:
            raise ValueError(f"Gazebo车辆已超出道路：x={row['x_m']:g} m")
        row["surface_mu_body"] = mu
        for wheel in WHEELS:
            row[f"slip_speed_{wheel}_m_s"] = vehicle["wheel_radius"] * row[f"omega_{wheel}_rad_s"] - row["speed_m_s"]
    # 复用已有的位姿投影和插值，时间不是按理论车速预先指定。
    return [{"label": label, "time_s": time} for label, time in friction_entries(rows, vehicle, road)]
