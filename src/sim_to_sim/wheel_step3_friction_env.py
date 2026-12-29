"""第三步：前后轮分别使用持续打滑组的平均力比，原动力学求解不变。"""
from copy import deepcopy
import math

import numpy as np

from src.simple_vehicle.env import SpeedControlEnv
from .friction_tools import FrictionModel, surface_at
from .wheel_model import WheelVehicleModel
from .wheel_step2_friction_env import WheelStep2FrictionModel


class CalibratedWheelModel(WheelVehicleModel):
    def traction_coefficients(self):
        p = self.parameters
        return np.array([p["traction_coefficient"]] * 2 + [p["rear_traction_coefficient"]] * 2)


class WheelStep3FrictionModel(WheelStep2FrictionModel):
    def __init__(self, parameters, profile, initial_x, rear):
        if len(rear) != len(profile) or any(not math.isfinite(v) or v < 0 for v in rear):
            raise ValueError("后轮牵引系数须与路面分区一一对应，且有限、非负")
        self.rear_profile = [(x0, x1, value) for (x0, x1, _), value in zip(profile, rear)]
        FrictionModel.__init__(self, parameters, profile, initial_x, integrator_class=CalibratedWheelModel)

    def advance(self, action):
        # 沿用第二步的1 ms推进和车身X查询，只让前后轮使用各自的系数。
        totals = dict.fromkeys(self.mean_keys, 0.0)
        for _ in range(self.substeps):
            front = surface_at(self.profile, self.x_m)
            rear = surface_at(self.rear_profile, self.x_m)
            if front is None or rear is None:
                raise ValueError(f"Python车辆已超出道路：x={self.x_m:g} m")
            self.integrator.parameters.update(traction_coefficient=front, rear_traction_coefficient=rear)
            previous = self.integrator.position_m
            info = self.integrator.advance(action)
            self.x_m += info["position_m"] - previous
            for key in self.mean_keys:
                totals[key] += info[key]
        self.elapsed_steps += 1
        info.update({key: value / self.substeps for key, value in totals.items()})
        info.update(time_s=self.elapsed_steps * round(self.dt * 1e9) / 1e9, x_m=self.x_m,
                    traction_coefficient_body=surface_at(self.profile, self.x_m),
                    rear_traction_coefficient_body=surface_at(self.rear_profile, self.x_m))
        return info


class WheelStep3FrictionEnv(SpeedControlEnv):
    def __init__(self, config, profile, initial_x):
        super().__init__(config=config)
        self.model = WheelStep3FrictionModel(deepcopy(config["vehicle"]), profile, initial_x,
                                             config["rear_traction_coefficients"])
