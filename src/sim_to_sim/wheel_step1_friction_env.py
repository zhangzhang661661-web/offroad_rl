"""第一步迁移对照：独立轮速、均分载荷，路面查询方式沿用原环境。"""
from copy import deepcopy

from src.simple_vehicle.env import SpeedControlEnv
from .friction_tools import FrictionModel
from .wheel_model_step1 import WheelModelStep1, WHEELS


class WheelStep1FrictionModel(FrictionModel):
    # 轮速保存控制周期末值，力和扭矩保存该控制周期内的平均值。
    mean_keys = FrictionModel.mean_keys + tuple(
        key for wheel in WHEELS
        for key in (f"mean_contact_force_{wheel}_n", f"mean_actuator_{wheel}_nm"))

    def __init__(self, parameters, profile, initial_x):
        # 仍每1 ms按车身X为整车查询同一个系数；本步不引入前后轴分区。
        super().__init__(parameters, profile, initial_x, integrator_class=WheelModelStep1)


class WheelStep1FrictionEnv(SpeedControlEnv):
    def __init__(self, config, profile, initial_x):
        super().__init__(config=config)
        self.model = WheelStep1FrictionModel(deepcopy(config["vehicle"]), profile, initial_x)
