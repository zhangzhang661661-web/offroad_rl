# rest: PASS

通过所配置的基本工程阈值，不代表真实轮胎/土壤已标定。

数据：每个case的 raw.csv（物理步原始值）、commands.csv（已确认指令区间）、timeseries.csv（合并指令与派生量）、curves.png/pdf、parameters.json 和 server.log。

加速度为物理速度的一阶后向差分，第一行无前一帧，保留NaN；不平滑冲击峰值。轮胎接触力选取朝路面外侧的压缩力方向，并保留raw_fx/fy/fz；只有接触力与整车质心动量检查通过，才使用有符号纵向力解释结果。

## baseline

```json
{
  "max_penetration_m": 6.00999999278429e-05,
  "min_wheel_clearance_m": -6.00999999997942e-05,
  "max_roll_rad": 5.66386348170005e-18,
  "max_pitch_error_rad": 7.52143082790506e-19,
  "max_lateral_m": 1.17222102547404e-18,
  "contact_fraction": {
    "fl": 1.0,
    "fr": 1.0,
    "rl": 1.0,
    "rr": 1.0
  },
  "mean_normal_N": 235.4399998743135,
  "expected_normal_N": 235.44,
  "max_torque_error_nm": 0.0,
  "final_vx_m_s": 4.243041920347141e-17,
  "max_settled_speed_m_s": 4.248032192132374e-17,
  "settled_z_range_m": 0.0,
  "max_settled_vertical_speed_m_s": 1.12418523385421e-06,
  "max_settled_angular_speed_rad_s": 1.3123188273622695e-17
}
```


异常诊断：先查时间戳/缺失数据和扭矩匹配，再查四轮接触、穿透、姿态、滑移，最后比较接触力与动量。不得仅凭轮端扭矩换算的F=tau/r宣称实际受力。
