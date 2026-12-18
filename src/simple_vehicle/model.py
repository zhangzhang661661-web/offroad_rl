"""一维纵向运动计算；不是Gazebo状态，也尚不是Gymnasium环境。"""
import math
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[2]
CONFIG_DIR = ROOT / "configs/simple_vehicle"
CONFIG_FILES = tuple(CONFIG_DIR/name for name in
                     ("vehicle.yaml", "environment.yaml", "pi_loop.yaml", "pid_loop.yaml", "checks.yaml"))


def load_config(directory=CONFIG_DIR):
    """分别读取车辆、任务、控制器及检查配置，组合供原有程序使用。"""
    directory = Path(directory)

    def read(name):
        with (directory/name).open() as file:
            return yaml.safe_load(file)

    environment = read("environment.yaml")
    seed = environment.pop("seed")
    evaluation = environment.pop("evaluation")
    checks = read("checks.yaml")
    return {"vehicle": read("vehicle.yaml"), "seed": seed, "environment": environment,
            "baselines": {"pi": read("pi_loop.yaml"), "pid": read("pid_loop.yaml"), **evaluation},
            **checks}


class VehicleModel:
    def __init__(self, parameters):
        self.parameters = dict(parameters) #浅拷贝
        p = self.parameters
        for key, value in p.items():
            if not isinstance(value, (int, float)) or not math.isfinite(value):
                raise ValueError("参数必须为有限数值：" + key)
        positive = ("chassis_mass_kg", "wheel_mass_kg", "wheel_radius_m", "wheel_count",
                    "wheel_inertia_kg_m2", "max_drive_nm", "max_brake_nm",
                    "brake_regularization_rad_s", "rolling_speed_regularization_m_s",
                    "gravity_m_s2", "physics_dt_s", "control_dt_s")
        if any(p[key] <= 0 for key in positive):
            raise ValueError("质量、轮径、惯量、限幅及时间步长必须为正")
        if int(p["wheel_count"]) != p["wheel_count"] or p["traction_coefficient"] < 0 or abs(p["slope_deg"]) >= 90:
            raise ValueError("车轮数量、牵引参数或坡角无效")
        if p["rolling_resistance_coefficient"] < 0 or p["air_drag_factor_kg_per_m"] < 0:
            raise ValueError("滚动阻力及空气阻力系数不能为负")
        self.substeps = round(p["control_dt_s"] / p["physics_dt_s"])
        if self.substeps < 1 or not math.isclose(self.substeps*p["physics_dt_s"], p["control_dt_s"], abs_tol=1e-12):
            raise ValueError("控制周期必须是物理步长的整数倍")
        self.mass = p["chassis_mass_kg"] + p["wheel_count"]*p["wheel_mass_kg"]
        self.effective_mass = self.mass + p["wheel_count"]*p["wheel_inertia_kg_m2"]/p["wheel_radius_m"]**2
        self.slope = math.radians(p["slope_deg"])
        self.reset()

    def reset(self, speed_m_s=0.0):
        """只设置一次初始条件，运行时速度由受力积分得到。"""
        if not math.isfinite(speed_m_s):
            raise ValueError("初始速度无效")
        self.time_s = 0.0
        self.position_m = 0.0
        self.speed_m_s = float(speed_m_s)

    def action_to_torque(self, action):
        if not math.isfinite(action):
            raise ValueError("动作必须是有限数值")
        action = max(-1.0, min(1.0, action))
        p = self.parameters
        return max(action, 0.0)*p["max_drive_nm"], max(-action, 0.0)*p["max_brake_nm"]

    def advance(self, action):
        """保持一个动作0.02 s，内部按配置的小步长积分，不强制跟踪目标速度。"""
        drive, brake = self.action_to_torque(action)
        p = self.parameters
        dt = p["physics_dt_s"]
        slope_force = self.mass*p["gravity_m_s2"]*math.sin(self.slope)
        force_limit = p["traction_coefficient"]*self.mass*p["gravity_m_s2"]*math.cos(self.slope)
        limited_steps = 0
        force_sum = acceleration_sum = 0.0
        rolling_sum = air_sum = 0.0
        for _ in range(self.substeps):
            # 不单独模拟轮速；仅在制动映射中用纯滚动近似omega=v/r。
            omega_approx = self.speed_m_s/p["wheel_radius_m"]
            torque = drive - brake*math.tanh(omega_approx/p["brake_regularization_rad_s"])
            nominal_force = p["wheel_count"]*torque/p["wheel_radius_m"]
            # 两项均随速度反向变号，静止时为0；滚阻低速平滑，避免过零抖动。
            rolling_resistance = (p["rolling_resistance_coefficient"]*self.mass*p["gravity_m_s2"]
                                  *math.cos(self.slope)
                                  *math.tanh(self.speed_m_s/p["rolling_speed_regularization_m_s"]))
            air_resistance = p["air_drag_factor_kg_per_m"]*self.speed_m_s*abs(self.speed_m_s)
            resistance = rolling_resistance + air_resistance
            rolling_acceleration = (nominal_force-slope_force-resistance)/self.effective_mass
            # 先求纯滚动所需接触力，再限制实际接触力；限制的是力，不是速度。
            required_force = self.mass*rolling_acceleration + slope_force + resistance
            force = max(-force_limit, min(force_limit, required_force))
            acceleration = (force-slope_force-resistance)/self.mass
            limited_steps += abs(required_force) > force_limit
            force_sum += force
            acceleration_sum += acceleration
            rolling_sum += rolling_resistance
            air_sum += air_resistance
            old_speed = self.speed_m_s
            self.speed_m_s += acceleration*dt
            self.position_m += (old_speed+self.speed_m_s)*dt/2
        self.time_s += p["control_dt_s"]
        return {
            "time_s": self.time_s, "position_m": self.position_m, "speed_m_s": self.speed_m_s,
            "action": max(-1.0, min(1.0, action)), "drive_per_wheel_nm": drive,
            "brake_per_wheel_nm": brake, "mean_contact_force_n": force_sum/self.substeps,
            "mean_acceleration_m_s2": acceleration_sum/self.substeps,
            "mean_rolling_resistance_n": rolling_sum/self.substeps,
            "mean_air_resistance_n": air_sum/self.substeps,
            "traction_limited_fraction": limited_steps/self.substeps,
        }
