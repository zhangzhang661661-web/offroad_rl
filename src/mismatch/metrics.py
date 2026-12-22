"""共用失配评价指标，从采样数据计算，不运行车辆。"""
import math
import statistics


def response_metrics(rows, tolerance_percent):
    """稳定时间：进入误差带后，在本次记录剩余时间内不再越界。"""
    target = float(rows[0]["target_speed_m_s"])
    initial = float(rows[0]["speed_before_m_s"])
    times = [float(rows[0]["command_time_s"])]+[float(r["time_s"]) for r in rows]
    speeds = [initial]+[float(r["speed_m_s"]) for r in rows]
    band = abs(target)*tolerance_percent/100
    outside = [i for i, speed in enumerate(speeds) if abs(speed-target) > band+1e-12]
    if not outside:
        settling_time = times[0]
    elif outside[-1] == len(times)-1:
        settling_time = None  # 记录结束时仍未满足稳定条件
    else:
        settling_time = times[outside[-1]+1]
    return {"overshoot_m_s": max(0.0, max(speeds)-target),
            "settling_time_s": settling_time}


def evaluate(rows, settings):
    """原七项指标加超调量、稳定时间；成功仍只判断终点。"""
    final_error = abs(rows[-1]["speed_error_m_s"])
    dt = rows[0]["time_s"]-rows[0]["command_time_s"]
    actions = [0.0]+[r["action"] for r in rows]
    return {
        "speed_rmse_m_s": math.sqrt(statistics.mean(r["speed_error_m_s"]**2 for r in rows)),
        "max_abs_speed_error_m_s": max(abs(r["speed_error_m_s"]) for r in rows),
        "final_abs_speed_error_m_s": final_error,
        "mean_abs_action_rate_per_s": statistics.mean(abs(b-a)/dt for a, b in zip(actions, actions[1:])),
        "saturation_fraction": statistics.mean(abs(r["action"]) >= 1-1e-7 for r in rows),
        "traction_limited_fraction": statistics.mean(r["traction_limited_fraction"] for r in rows),
        "task_success": final_error <= settings["target_speed_m_s"]
                        *settings["success_tolerance_percent"]/100+1e-12,
        **response_metrics(rows, settings["success_tolerance_percent"]),
    }
