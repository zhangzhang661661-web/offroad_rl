"""水平分段摩擦道路：每1 ms按前后轮各自位置查询接触系数。"""
from copy import deepcopy

import numpy as np

from src.simple_vehicle.env import SpeedControlEnv
from src.sim_to_sim.friction_tools import surface_at
from .wheel_model import WheelVehicleModel, WHEELS


class WheelFrictionModel(WheelVehicleModel):
    def __init__(self, parameters, profile, initial_x):
        self.profile, self.initial_x = profile, initial_x
        super().__init__(parameters)
        if self.slope != 0:
            raise ValueError("当前分段摩擦测试仅用于水平直路")

    def reset(self, speed_m_s=0.0, wheel_omega_rad_s=None):
        super().reset(speed_m_s, wheel_omega_rad_s)
        # position_m在本测试中是世界X；初始位置来自SDF，不在运行中指定位置。
        self.position_m = self.initial_x

    def traction_coefficients(self):
        # x参考为车身质心；水平直行，无独立车身俯仰状态。
        rear_x = self.position_m - self.parameters["chassis_cg_from_rear_axle_m"]
        front_x = rear_x + self.wheelbase
        coefficients = [surface_at(self.profile, x) for x in (front_x, front_x, rear_x, rear_x)]
        if any(value is None for value in coefficients):
            raise ValueError(f"Python车轮已超出道路：车身x={self.position_m:g} m")
        return np.array(coefficients, dtype=float)

    def advance(self, action):
        info = super().advance(action)
        info.update(x_m=self.position_m,
                    traction_coefficient_body=surface_at(self.profile, self.position_m))
        info.update({f"traction_coefficient_{wheel}": float(mu)
                     for wheel, mu in zip(WHEELS, self.traction_coefficients())})
        return info


class WheelFrictionEnv(SpeedControlEnv):
    """沿用原观测、奖励及终止规则，仅替换车辆动力学和路面查询。"""
    def __init__(self, config, profile, initial_x):
        super().__init__(config=config)
        self.model = WheelFrictionModel(deepcopy(config["vehicle"]), profile, initial_x)

    def reset(self, *, seed=None, options=None):
        observation, info = super().reset(seed=seed, options=options)
        info.update(position_m=self.model.position_m, x_m=self.model.position_m)
        return observation, info
