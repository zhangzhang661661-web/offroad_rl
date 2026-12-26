"""车身纵向运动、四轮自转和前后轴载荷；刚性库仑接触。"""
import math

import numpy as np
import yaml

from src.simple_vehicle.model import ROOT, VehicleModel

CONFIG = ROOT / "configs/sim_to_sim/wheel_vehicle.yaml"
WHEELS = ("fl", "fr", "rl", "rr")


def load_parameters():
    return yaml.safe_load(CONFIG.read_text())


class WheelVehicleModel:
    def __init__(self, parameters=None):
        self.parameters = load_parameters()
        if parameters is not None:
            self.parameters.update(parameters)
        p = self.parameters
        # 只复用原参数合法性检查和质量计算，不调用旧模型推进运动。
        reference = VehicleModel(p)
        self.mass, self.slope, self.substeps = reference.mass, reference.slope, reference.substeps
        if p["wheel_count"] != 4:
            raise ValueError("当前模型固定为四轮")
        if (p["contact_velocity_tolerance_m_s"] <= 0
                or type(p["contact_max_iterations"]) is not int or p["contact_max_iterations"] < 1):
            raise ValueError("接触求解精度和迭代次数必须为正")
        self.radius, self.inertia = p["wheel_radius_m"], p["wheel_inertia_kg_m2"]
        self.wheelbase = p["wheelbase_m"]
        if (self.wheelbase <= 0 or p["chassis_cg_height_m"] <= 0
                or not 0 <= p["chassis_cg_from_rear_axle_m"] <= self.wheelbase):
            raise ValueError("轴距和重心位置无效")
        # 后轴为x=0，前轴为x=L；质量变化时仍按真实质量分布计算重心。
        self.cg_from_rear = (p["chassis_mass_kg"] * p["chassis_cg_from_rear_axle_m"]
                             + 2 * p["wheel_mass_kg"] * self.wheelbase) / self.mass
        self.cg_height = (p["chassis_mass_kg"] * p["chassis_cg_height_m"]
                          + 4 * p["wheel_mass_kg"] * self.radius) / self.mass
        self.reset()

    def reset(self, speed_m_s=0.0, wheel_omega_rad_s=None):
        """默认以纯滚动作为初始条件；推进时轮速由转动方程求解。"""
        if not math.isfinite(speed_m_s):
            raise ValueError("初始车速必须有限")
        omega = ([speed_m_s / self.radius] * 4 if wheel_omega_rad_s is None else wheel_omega_rad_s)
        omega = np.asarray(omega, dtype=float)
        if omega.shape != (4,) or not np.isfinite(omega).all():
            raise ValueError("初始轮速须为四个有限数值，顺序fl/fr/rl/rr")
        self.speed_m_s = float(speed_m_s)
        self.omega_rad_s = omega.copy()
        self.position_m = self.time_s = 0.0
        self.elapsed_steps = 0

    def action_to_torque(self, action):
        if not math.isfinite(action):
            raise ValueError("动作必须有限")
        action = max(-1.0, min(1.0, action))
        return (max(action, 0.0) * self.parameters["max_drive_nm"],
                max(-action, 0.0) * self.parameters["max_brake_nm"])

    def kinetic_energy_j(self):
        return .5 * self.mass * self.speed_m_s**2 + .5 * self.inertia * float(self.omega_rad_s @ self.omega_rad_s)

    def traction_coefficients(self):
        """默认四轮处于同一路面；分段路面可按各轮位置返回四个系数。"""
        return np.full(4, self.parameters["traction_coefficient"], dtype=float)

    def _normal_loads(self, total_contact_force, torques):
        """整车竖向平衡、俯仰力矩平衡；保留车轮自转角动量变化。

        N_front + N_rear = m*g*cos(alpha)
        lr*N_rear - lf*N_front - h*sum(Fx) = sum(I*omega_dot)
        sum(I*omega_dot) = sum(torque) - r*sum(Fx)
        车身无独立俯仰加速度；左右对称分担各轴载荷。
        """
        total_normal = self.mass * self.parameters["gravity_m_s2"] * math.cos(self.slope)
        front = (self.cg_from_rear * total_normal
                 - (self.cg_height - self.radius) * total_contact_force
                 - float(torques.sum())) / self.wheelbase
        rear = total_normal - front
        return np.array([front / 2, front / 2, rear / 2, rear / 2])

    def _contact_impulses(self, free_speed, free_omega, torques, mu, dt):
        """联立接触冲量J和前后轴载荷：|J_i|≤mu*N_i*dt。

        v_next = v_free + sum(J_i)/m
        omega_next_i = omega_free_i - r*J_i/I
        J_i = clip(I/r² * (r*omega_free_i-v_next), -limit, limit)
        每次试算v_next时，同时由力矩平衡更新N_i；不使用上一时刻加速度滞后估计。
        """
        p = self.parameters
        normal_total = self.mass * p["gravity_m_s2"] * math.cos(self.slope)
        # 各轮mu可不同；max(mu)*总载荷给出覆盖所有可行总接触力的外界。
        force_bound = float(np.max(mu)) * normal_total
        force_lower, force_upper = -force_bound, force_bound
        # 二分区间同时满足前后轴法向力非负；不把负载荷截成0掩盖离地。
        height_offset = self.cg_height - self.radius
        offset = self.cg_from_rear * normal_total - float(torques.sum())
        if abs(height_offset) > 1e-12:
            bounds = sorted(((offset - self.wheelbase * normal_total) / height_offset,
                             offset / height_offset))
            force_lower, force_upper = max(force_lower, bounds[0]), min(force_upper, bounds[1])
        elif not 0 <= offset <= self.wheelbase * normal_total:
            raise ValueError("力矩平衡要求轴离地，超出当前无俯仰/竖向运动模型的适用范围")
        if force_lower > force_upper:
            raise ValueError("摩擦和法向载荷约束无共同解，不能继续假定四轮贴地")
        lower = free_speed + force_lower / self.mass * dt
        upper = free_speed + force_upper / self.mass * dt
        for _ in range(p["contact_max_iterations"]):
            speed = (lower + upper) / 2
            total_force = self.mass * (speed - free_speed) / dt
            normal = self._normal_loads(total_force, torques)
            impulse_limit = mu * normal * dt
            impulses = np.clip(self.inertia / self.radius**2 * (self.radius * free_omega - speed),
                               -impulse_limit, impulse_limit)
            residual = speed - free_speed - float(impulses.sum()) / self.mass
            if abs(residual) <= p["contact_velocity_tolerance_m_s"]:
                # 用最终冲量重新计算载荷，保证记录的力矩平衡与实际速度更新一致。
                normal = self._normal_loads(float(impulses.sum()) / dt, torques)
                if np.any(normal < 0):
                    raise ValueError("计算得到负法向载荷，不能用当前模型描述轴离地")
                return impulses, normal
            if residual > 0:
                upper = speed
            else:
                lower = speed
        raise RuntimeError("接触方程未收敛，未返回未经检查的状态")

    def advance(self, action):
        """动作保持一个控制周期，内部逐个物理步积分；目标速度不参与受力。"""
        drive, brake = self.action_to_torque(action)
        p, dt = self.parameters, self.parameters["physics_dt_s"]
        force_sum, torque_sum, normal_sum = np.zeros(4), np.zeros(4), np.zeros(4)
        acceleration_sum = rolling_sum = air_sum = limited_steps = 0.0
        for _ in range(self.substeps):
            mu = np.asarray(self.traction_coefficients(), dtype=float)
            if mu.shape != (4,) or not np.isfinite(mu).all() or np.any(mu < 0):
                raise ValueError("四轮牵引系数必须有限且非负，顺序fl/fr/rl/rr")
            old_speed = self.speed_m_s
            torque = drive - brake * np.tanh(self.omega_rad_s / p["brake_regularization_rad_s"])
            rolling = (p["rolling_resistance_coefficient"] * self.mass * p["gravity_m_s2"]
                       * math.cos(self.slope) * math.tanh(old_speed / p["rolling_speed_regularization_m_s"]))
            air = p["air_drag_factor_kg_per_m"] * old_speed * abs(old_speed)
            external = -self.mass * p["gravity_m_s2"] * math.sin(self.slope) - rolling - air
            free_speed = old_speed + external / self.mass * dt
            free_omega = self.omega_rad_s + torque / self.inertia * dt

            # 无摩擦限幅时，实现四轮纯滚动需要的冲量，仅用于统计牵引受限。
            rolling_speed = ((self.mass * free_speed + self.inertia / self.radius * float(free_omega.sum()))
                             / (self.mass + 4 * self.inertia / self.radius**2))
            required = self.inertia / self.radius**2 * (self.radius * free_omega - rolling_speed)
            impulses, normal = self._contact_impulses(free_speed, free_omega, torque, mu, dt)
            limits = mu * normal * dt
            self.speed_m_s = free_speed + float(impulses.sum()) / self.mass
            self.omega_rad_s = free_omega - self.radius / self.inertia * impulses
            self.position_m += (old_speed + self.speed_m_s) * dt / 2
            force_sum += impulses / dt
            torque_sum += torque
            normal_sum += normal
            acceleration_sum += (self.speed_m_s - old_speed) / dt
            rolling_sum += rolling
            air_sum += air
            limited_steps += bool(np.any(np.abs(required) > limits + 1e-12))
        self.elapsed_steps += 1
        self.time_s = self.elapsed_steps * round(p["control_dt_s"] * 1e9) / 1e9
        forces, torques = force_sum / self.substeps, torque_sum / self.substeps
        normals = normal_sum / self.substeps
        info = {"time_s": self.time_s, "position_m": self.position_m, "speed_m_s": self.speed_m_s,
                "action": max(-1.0, min(1.0, action)), "drive_per_wheel_nm": drive, "brake_per_wheel_nm": brake,
                "mean_contact_force_n": float(forces.sum()),
                "mean_acceleration_m_s2": acceleration_sum / self.substeps,
                "mean_rolling_resistance_n": rolling_sum / self.substeps,
                "mean_air_resistance_n": air_sum / self.substeps,
                "traction_limited_fraction": limited_steps / self.substeps,
                "kinetic_energy_j": self.kinetic_energy_j()}
        for i, wheel in enumerate(WHEELS):
            info.update({f"omega_{wheel}_rad_s": float(self.omega_rad_s[i]),
                         f"slip_speed_{wheel}_m_s": float(self.radius * self.omega_rad_s[i] - self.speed_m_s),
                         f"mean_contact_force_{wheel}_n": float(forces[i]),
                         f"normal_force_{wheel}_n": float(normals[i]),
                         f"mean_actuator_{wheel}_nm": float(torques[i])})
        return info
