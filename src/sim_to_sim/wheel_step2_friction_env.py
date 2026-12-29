"""第二步：在独立轮速基础上加入载荷转移，保持第一步的路面查询方式。"""
from copy import deepcopy

from src.simple_vehicle.env import SpeedControlEnv
from .friction_tools import FrictionModel
from .wheel_model import WheelVehicleModel, WHEELS


class WheelStep2FrictionModel(FrictionModel):
    # 轮速取周期末值，接触力、驱动扭矩和支持力取控制周期内平均值。
    mean_keys = FrictionModel.mean_keys + tuple(
        key for wheel in WHEELS
        for key in (f"mean_contact_force_{wheel}_n", f"mean_actuator_{wheel}_nm",
                    f"normal_force_{wheel}_n"))

    def __init__(self, parameters, profile, initial_x):
        # 复用已有载荷转移模型，但仍按车身X给四轮查询同一个系数。
        # 不同时引入“前后轮分别进入摩擦区”的变化，便于与第一步对照。
        super().__init__(parameters, profile, initial_x, integrator_class=WheelVehicleModel)


class WheelStep2FrictionEnv(SpeedControlEnv):
    def __init__(self, config, profile, initial_x):
        super().__init__(config=config)
        self.model = WheelStep2FrictionModel(deepcopy(config["vehicle"]), profile, initial_x)
