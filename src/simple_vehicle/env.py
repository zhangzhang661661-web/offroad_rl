"""基于一维运动模型的最小Gymnasium速度控制环境，无渲染。"""
import math
from bisect import bisect_right
from copy import deepcopy

import gymnasium as gym
import numpy as np

from .model import CONFIG_DIR, VehicleModel, load_config


class SpeedControlEnv(gym.Env):
    metadata = {"render_modes": []}

    def __init__(self, config_path=CONFIG_DIR, config=None):
        super().__init__()
        # 独立测试可读取模型保存的配置，默认仍使用当前YAML。
        self.config = load_config(config_path) if config is None else deepcopy(config)
        self.model = VehicleModel(self.config["vehicle"])
        settings = self.config["environment"]
        self.target_speed = settings["target_speed_m_s"]
        self.initial_speed = settings["initial_speed_m_s"]
        self.duration_s = settings["duration_s"]
        self.weights = dict(settings["reward_weights"])
        if (not all(math.isfinite(v) for v in (self.target_speed, self.initial_speed, self.duration_s))
                or self.target_speed < 0 or self.duration_s <= 0):
            raise ValueError("目标速度、初始速度或实验时长无效")
        if (set(self.weights) != {"speed_error", "action", "action_change"}
                or any(not math.isfinite(v) or v < 0 for v in self.weights.values())):
            raise ValueError("奖励权重必须完整、有限且非负")
        dt = self.model.parameters["control_dt_s"]
        self.max_steps = round(self.duration_s/dt)
        if self.max_steps < 1 or not math.isclose(self.max_steps*dt, self.duration_s, abs_tol=1e-12):
            raise ValueError("实验时长必须是控制周期的整数倍")
        self.target_mode = settings.get("target_mode", "fixed")
        if self.target_mode not in ("fixed", "random_segments", "scheduled"):
            raise ValueError("目标模式必须为fixed、random_segments或scheduled")
        self.segment_steps = settings.get("segment_steps", self.max_steps)
        self.target_values = settings.get("target_speeds_m_s", [self.target_speed])
        if self.target_mode == "random_segments":
            if (not isinstance(self.segment_steps, int) or self.segment_steps <= 0
                    or self.segment_steps*len(self.target_values) != self.max_steps
                    or len(set(self.target_values)) != len(self.target_values)
                    or any(not math.isfinite(v) or v < 0 for v in self.target_values)):
                raise ValueError("分段目标必须唯一、非负，各段合计步数必须等于回合步数")
        if self.target_mode == "scheduled":
            schedule = settings["target_schedule"]
            if not isinstance(schedule, list) or not schedule:
                raise ValueError("阶跃目标时间表不能为空")
            self.target_change_steps = []
            self.target_values = []
            for segment in schedule:
                start, target = segment["start_time_s"], segment["target_speed_m_s"]
                if (not math.isfinite(start) or not 0 <= start < self.duration_s
                        or not math.isfinite(target) or target < 0):
                    raise ValueError("阶跃开始时间和目标速度无效")
                step = round(start/dt)
                if (not math.isclose(step*dt, start, rel_tol=0, abs_tol=1e-9)
                        or (self.target_change_steps and step <= self.target_change_steps[-1])):
                    raise ValueError("阶跃时间必须递增，并对齐控制周期")
                self.target_change_steps.append(step)
                self.target_values.append(target)
            if self.target_change_steps[0] != 0 or self.target_values[0] != self.target_speed:
                raise ValueError("阶跃时间表必须从0秒和初始目标速度开始")
        self.fixed_target = self.target_speed
        self.target_order = [self.target_speed]
        self.action_space = gym.spaces.Box(-1.0, 1.0, shape=(1,), dtype=np.float32)
        # 不为检查工具人为截断车速；这里声明范围，不限制物理状态。
        self.observation_space = gym.spaces.Box(
            low=np.array([-np.inf, 0.0, -np.inf, -1.0], dtype=np.float32),
            high=np.array([np.inf, np.inf, np.inf, 1.0], dtype=np.float32),
            dtype=np.float32,
        )
        self.previous_action = 0.0
        self.elapsed_steps = 0
        self.needs_reset = True

    def _observation(self):
        speed = self.model.speed_m_s
        return np.array([speed, self.target_speed, self.target_speed-speed, self.previous_action],
                        dtype=np.float32)

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        if options:
            raise ValueError("当前环境不支持额外重置选项，请在YAML中设置初始条件")
        self.model.reset(self.initial_speed)
        self.previous_action = 0.0
        self.elapsed_steps = 0
        self.needs_reset = False
        if self.target_mode == "random_segments":
            self.target_order = self.np_random.permutation(self.target_values).tolist()
        elif self.target_mode == "scheduled":
            self.target_order = list(self.target_values)
        else:
            self.target_order = [self.fixed_target]
        self.target_speed = self.target_order[0]
        info = {"time_s": 0.0, "position_m": 0.0, "speed_m_s": self.model.speed_m_s,
                "target_speed_m_s": self.target_speed, "target_order": tuple(self.target_order)}
        return self._observation(), info

    def step(self, action):
        if self.needs_reset:
            raise gym.error.ResetNeeded("请先调用reset()，再调用step()")
        values = np.asarray(action, dtype=np.float64)
        if values.shape != (1,) or not np.isfinite(values).all() or abs(values[0]) > 1:
            raise ValueError("动作必须为形状(1,)的有限数组，数值在[-1,1]内")
        value = float(values[0])
        info = self.model.advance(value)
        error = self.target_speed - self.model.speed_m_s
        reward_speed = -self.weights["speed_error"]*error**2
        reward_action = -self.weights["action"]*value**2
        reward_change = -self.weights["action_change"]*(value-self.previous_action)**2
        reward = float(reward_speed+reward_action+reward_change)
        # reward和CSV中的目标对应刚执行的动作所在段。
        info.update(target_speed_m_s=self.target_speed, speed_error_m_s=error,
                    reward_speed=reward_speed, reward_action=reward_action,
                    reward_action_change=reward_change, target_order=tuple(self.target_order))
        self.previous_action = value
        self.elapsed_steps += 1
        # 先按本步目标记录奖励，再切换下一步观测的目标，不重置车辆状态。
        if self.target_mode == "random_segments" and self.elapsed_steps < self.max_steps:
            self.target_speed = self.target_order[self.elapsed_steps//self.segment_steps]
        elif self.target_mode == "scheduled" and self.elapsed_steps < self.max_steps:
            index = bisect_right(self.target_change_steps, self.elapsed_steps)-1
            self.target_speed = self.target_order[index]
        info["next_target_speed_m_s"] = self.target_speed
        # 跟踪任务不因短暂达到目标而结束；达到时间上限属于truncated。
        terminated = False
        truncated = self.elapsed_steps >= self.max_steps
        self.needs_reset = truncated
        return self._observation(), reward, terminated, truncated, info
