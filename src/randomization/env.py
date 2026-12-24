"""复用原速度环境，只在每回合开始时随机化车辆参数。"""
from copy import deepcopy
import math

from src.simple_vehicle.env import SpeedControlEnv
from src.simple_vehicle.model import VehicleModel

PARAMETER_FIELDS = ("episode", "mass_ratio", "chassis_mass_kg", "wheel_mass_kg",
                    "wheel_inertia_kg_m2", "total_mass_kg", "slope_deg", "traction_coefficient")


class RandomizedSpeedEnv(SpeedControlEnv):
    def __init__(self, config, group, settings):
        super().__init__(config=config)
        if group not in ("mass", "slope", "friction", "full"):
            raise ValueError("随机化组必须为mass、slope、friction或full")
        for key in ("mass_ratio_range", "slope_deg_range", "traction_coefficient_range"):
            low, high = settings[key]
            if not (math.isfinite(low) and math.isfinite(high) and low <= high):
                raise ValueError(f"无效范围：{key}")
        if (settings["mass_ratio_range"][0] <= 0
                or not 0 <= settings["slope_deg_range"][0] <= settings["slope_deg_range"][1] < 90
                or settings["traction_coefficient_range"][0] < 0):
            raise ValueError("质量比例、坡角或牵引系数范围无效")
        self.standard_vehicle = deepcopy(config["vehicle"])
        self.group = group
        self.settings = deepcopy(settings)
        self.parameter_history = []
        self.episode = 0

    def reset(self, *, seed=None, options=None):
        _, info = super().reset(seed=seed, options=options)
        # 每次从标准参数开始，避免质量和惯量被反复乘比例。
        p = deepcopy(self.standard_vehicle)
        ratio = 1.0
        if self.group in ("mass", "full"):
            ratio = float(self.np_random.uniform(*self.settings["mass_ratio_range"]))
            for key in ("chassis_mass_kg", "wheel_mass_kg", "wheel_inertia_kg_m2"):
                p[key] *= ratio
        if self.group in ("slope", "full"):
            p["slope_deg"] = float(self.np_random.uniform(*self.settings["slope_deg_range"]))
        if self.group in ("friction", "full"):
            p["traction_coefficient"] = float(self.np_random.uniform(*self.settings["traction_coefficient_range"]))
        self.model = VehicleModel(p)
        self.model.reset(self.initial_speed)
        self.episode += 1
        self.episode_parameters = {
            "episode": self.episode, "mass_ratio": ratio,
            **{key: p[key] for key in ("chassis_mass_kg", "wheel_mass_kg", "wheel_inertia_kg_m2",
                                       "slope_deg", "traction_coefficient")},
            "total_mass_kg": self.model.mass,
        }
        info.update(self.episode_parameters)
        return self._observation(), info

    def step(self, action):
        result = super().step(action)  # 直接复用原受力、奖励和终止逻辑。
        if result[3]:
            # 只保留完成回合的参数，不包含最后一次自动reset的未训练回合。
            self.parameter_history.append(self.episode_parameters.copy())
        return result
