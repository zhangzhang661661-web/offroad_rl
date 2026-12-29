"""第一步：在原一维模型上加入四轮独立转速，暂不计算载荷转移。

四轮支持力均取 m*g*cos(alpha)/4；采用刚性库仑接触近似。
牵引系数仍是配置设定值，尚未与Gazebo等效标定。
"""
import math

import numpy as np
import yaml

from src.simple_vehicle.model import ROOT, VehicleModel

CONFIG = ROOT / "configs/sim_to_sim/wheel_step1.yaml"
WHEELS = ("fl", "fr", "rl", "rr")


def load_parameters():
    parameters = yaml.safe_load((ROOT / "configs/simple_vehicle/vehicle.yaml").read_text())
    parameters.update(yaml.safe_load(CONFIG.read_text()))
    return parameters


class WheelModelStep1(VehicleModel):
    def __init__(self, parameters=None):
        p = load_parameters()
        if parameters is not None:
            p.update(parameters)
        # 复用原模型的参数检查、总质量计算和正驱动/负制动映射。
        super().__init__(p)
        if p["wheel_count"] != 4:
            raise ValueError("当前模型固定为四轮，顺序fl/fr/rl/rr")
        if (p["contact_velocity_tolerance_m_s"] <= 0
                or type(p["contact_max_iterations"]) is not int
                or p["contact_max_iterations"] < 1):
            raise ValueError("接触求解精度和迭代次数必须为正")

    def reset(self, speed_m_s=0.0, wheel_omega_rad_s=None):
        super().reset(speed_m_s)
        radius = self.parameters["wheel_radius_m"]
        # 仅在重置时默认从纯滚动状态开始；运行中不强制omega=v/r。
        omega = ([speed_m_s / radius] * 4 if wheel_omega_rad_s is None else wheel_omega_rad_s)
        omega = np.asarray(omega, dtype=float)
        if omega.shape != (4,) or not np.isfinite(omega).all():
            raise ValueError("初始轮速须为四个有限数值，顺序fl/fr/rl/rr")
        self.omega_rad_s = omega.copy()

    def _contact_impulses(self, free_speed, free_omega, impulse_limit):
        """求一个物理步的四轮接触冲量J，同时满足车身和车轮运动方程。

        v_next = v_free + sum(J)/m
        omega_next = omega_free - r*J/I
        每轮|J|不超过mu*N*dt；未受限时，方程自然给出近似纯滚动。
        """
        p = self.parameters
        radius, inertia = p["wheel_radius_m"], p["wheel_inertia_kg_m2"]
        lower = free_speed - 4 * impulse_limit / self.mass
        upper = free_speed + 4 * impulse_limit / self.mass
        for _ in range(p["contact_max_iterations"]):
            speed = (lower + upper) / 2
            impulses = np.clip(inertia / radius**2 * (radius * free_omega - speed),
                               -impulse_limit, impulse_limit)
            residual = speed - free_speed - float(impulses.sum()) / self.mass
            if abs(residual) <= p["contact_velocity_tolerance_m_s"]:
                return impulses
            if residual > 0:
                upper = speed
            else:
                lower = speed
        raise RuntimeError("接触方程未收敛")

    def advance(self, action):
        """动作保持原控制周期，内部仍按原物理步长积分。"""
        drive, brake = self.action_to_torque(action)
        p = self.parameters
        dt, radius, inertia = p["physics_dt_s"], p["wheel_radius_m"], p["wheel_inertia_kg_m2"]
        normal = self.mass * p["gravity_m_s2"] * math.cos(self.slope) / 4
        impulse_limit = p["traction_coefficient"] * normal * dt
        force_sum, torque_sum = np.zeros(4), np.zeros(4)
        acceleration_sum = rolling_sum = air_sum = limited_steps = 0.0

        for _ in range(self.substeps):
            old_speed = self.speed_m_s
            # 制动使用各轮自身转速，不再用v/r代替实际轮速。
            torques = drive - brake * np.tanh(self.omega_rad_s / p["brake_regularization_rad_s"])
            rolling = (p["rolling_resistance_coefficient"] * self.mass * p["gravity_m_s2"]
                       * math.cos(self.slope)
                       * math.tanh(old_speed / p["rolling_speed_regularization_m_s"]))
            air = p["air_drag_factor_kg_per_m"] * old_speed * abs(old_speed)
            external = -self.mass * p["gravity_m_s2"] * math.sin(self.slope) - rolling - air
            free_speed = old_speed + external / self.mass * dt
            free_omega = self.omega_rad_s + torques / inertia * dt

            # 纯滚动所需冲量仅用于统计是否受限，不用它指定实际车速或轮速。
            rolling_speed = ((self.mass * free_speed + inertia / radius * float(free_omega.sum()))
                             / (self.mass + 4 * inertia / radius**2))
            required = inertia / radius**2 * (radius * free_omega - rolling_speed)
            impulses = self._contact_impulses(free_speed, free_omega, impulse_limit)
            # 车轮惯量已由转动方程计算，车身方程不再叠加父类的等效质量。
            self.speed_m_s = free_speed + float(impulses.sum()) / self.mass
            self.omega_rad_s = free_omega - radius * impulses / inertia
            self.position_m += (old_speed + self.speed_m_s) * dt / 2
            force_sum += impulses / dt
            torque_sum += torques
            acceleration_sum += (self.speed_m_s - old_speed) / dt
            rolling_sum += rolling
            air_sum += air
            limited_steps += bool(np.any(np.abs(required) > impulse_limit + 1e-12))

        self.time_s += p["control_dt_s"]
        forces, torques = force_sum / self.substeps, torque_sum / self.substeps
        info = {"time_s": self.time_s, "position_m": self.position_m, "speed_m_s": self.speed_m_s,
                "action": max(-1.0, min(1.0, action)), "drive_per_wheel_nm": drive,
                "brake_per_wheel_nm": brake, "mean_contact_force_n": float(forces.sum()),
                "mean_acceleration_m_s2": acceleration_sum / self.substeps,
                "mean_rolling_resistance_n": rolling_sum / self.substeps,
                "mean_air_resistance_n": air_sum / self.substeps,
                "traction_limited_fraction": limited_steps / self.substeps}
        for i, wheel in enumerate(WHEELS):
            info.update({f"omega_{wheel}_rad_s": float(self.omega_rad_s[i]),
                         f"slip_speed_{wheel}_m_s": float(radius * self.omega_rad_s[i] - self.speed_m_s),
                         f"mean_contact_force_{wheel}_n": float(forces[i]),
                         f"normal_force_{wheel}_n": normal,
                         f"mean_actuator_{wheel}_nm": float(torques[i])})
        return info
