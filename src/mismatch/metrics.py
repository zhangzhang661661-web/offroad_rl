"""从已有采样数据计算超调量和稳定时间，不运行车辆。"""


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
