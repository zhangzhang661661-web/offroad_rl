"""独立轮速环境：保留旧四维观测、动作映射、奖励和时间上限接口。"""
from copy import deepcopy

from src.simple_vehicle.env import SpeedControlEnv
from src.simple_vehicle.model import load_config
from .wheel_model import WheelVehicleModel, load_parameters


class WheelSpeedEnv(SpeedControlEnv):
    def __init__(self, config=None):
        if config is None:
            config = load_config()
            config["vehicle"] = load_parameters()
        else:
            config = deepcopy(config)
        super().__init__(config=config)
        self.model = WheelVehicleModel(config["vehicle"])
        self.config["vehicle"] = dict(self.model.parameters)
