"""固定驱动、固定制动的两组结果检查和对比图。"""
import csv
import json
import math
import os
import statistics
import tempfile


def summarize(output, experiment):
    results, data, configs = {}, {}, {}
    failures = []
    for name in ("high", "low"):
        folder = output/name
        config = json.loads((folder/"config.json").read_text())
        configs[name] = config
        rows = [{key: float(value) for key, value in row.items()}
                for row in csv.DictReader((folder/"timeseries.csv").open())]
        data[name] = rows
        vehicle = config["vehicle"]
        region = config["case"]["region_x_m"]
        # 原车无悬架：此球形包络包含车身及四轮，任何姿态下都成立。
        # 用整个包络检查区域，避免车身中心未过界但前轮已越界。
        chassis_bound = math.sqrt(sum((size/2)**2 for size in vehicle["chassis_size"]))
        wheel_bound = math.sqrt((vehicle["wheelbase"]/2)**2+(vehicle["track"]/2)**2
                                +(vehicle["wheel_radius"]-vehicle["chassis_z"])**2)
        wheel_bound += math.hypot(vehicle["wheel_radius"], vehicle["wheel_width"]/2)
        margin = max(chassis_bound, wheel_bound)+.01
        stays_in_region = all(region[0]+margin < row["x_m"] < region[1]-margin for row in rows)
        result = {"source_scene": config["case"]["scene"],
                  "initial_x_m": rows[0]["x_m"], "region_x_m": region,
                  "samples": len(rows), "whole_vehicle_stays_in_region": stays_in_region,
                  "zero_contact_count_after_0p1_s": sum(row[wheel+"_contact"] == 0 for row in rows
                                                       if row["time_s"] > .1 for wheel in ("fl", "fr", "rl", "rr")),
                  "unknown_contact_count_after_0p1_s": sum(row[wheel+"_contact"] == -1 for row in rows
                                                          if row["time_s"] > .1 for wheel in ("fl", "fr", "rl", "rr"))}
        if not stays_in_region:
            failures.append(name+"组车辆越过路面边界，不能当作单一区域对照")
        if result["zero_contact_count_after_0p1_s"] or result["unknown_contact_count_after_0p1_s"]:
            failures.append(name+"组存在未报告或未知接触，需要检查")
        phases = config["experiment"]["phases"]
        if experiment == "traction_test":
            t0, t1 = phases[1]["start_s"]+.2, phases[2]["start_s"]-.2
            first = min(rows, key=lambda row: abs(row["time_s"]-t0))
            last = min(rows, key=lambda row: abs(row["time_s"]-t1))
            result["acceleration_window_s"] = [first["time_s"], last["time_s"]]
            result["mean_acceleration_m_s2"] = ((last["actual_speed_m_s"]-first["actual_speed_m_s"])
                                               /(last["time_s"]-first["time_s"]))
            result["mean_abs_r_omega_minus_v_m_s"] = statistics.mean(
                abs(vehicle["wheel_radius"]*row[wheel+"_omega_rad_s"]-row["actual_speed_m_s"])
                for row in rows if t0 <= row["time_s"] <= t1 for wheel in ("fl", "fr", "rl", "rr"))
        else:
            start_s = next(phase["start_s"] for phase in phases if phase["brake_nm"] > 0)
            prepare_start = next(phase["start_s"] for phase in phases if phase["drive_nm"] > 0)
            prepare_rows = [row for row in rows if prepare_start <= row["time_s"] < start_s]
            prepare_slip = max(abs(vehicle["wheel_radius"]*row[wheel+"_omega_rad_s"]-row["actual_speed_m_s"])
                               for row in prepare_rows for wheel in ("fl", "fr", "rl", "rr"))
            tolerance = config["experiment"].get("preparation_slip_tolerance_m_s", .001)
            result["preparation_window_s"] = [prepare_start, start_s]
            result["preparation_max_abs_r_omega_minus_v_m_s"] = prepare_slip
            result["preparation_slip_tolerance_m_s"] = tolerance
            if prepare_slip > tolerance:
                failures.append(name+"组加速准备阶段轮速差超限，不能用于制动对照")
            initial = min(rows, key=lambda row: abs(row["time_s"]-start_s))
            stop = next((row for row in rows if row["time_s"] >= start_s
                         and abs(row["actual_speed_m_s"]) <= .05), None)
            result["brake_initial_speed_m_s"] = initial["actual_speed_m_s"]
            result["brake_initial_wheel_speed_difference_m_s"] = max(
                abs(vehicle["wheel_radius"]*initial[wheel+"_omega_rad_s"]-initial["actual_speed_m_s"])
                for wheel in ("fl", "fr", "rl", "rr"))
            result["stop_threshold_m_s"] = .05
            result["stop_time_s"] = stop["time_s"]-start_s if stop else None
            result["stop_distance_m"] = stop["x_m"]-initial["x_m"] if stop else None
            if stop is None:
                failures.append(name+"组未在测试结束前降至0.05 m/s")
            if result["brake_initial_wheel_speed_difference_m_s"] > .05:
                failures.append(name+"组制动前已有明显轮速差，初始状态不适合比较")
        results[name] = result

    # 用配置中保存的校验值核对场景，结果目录无需保留SDF副本。
    scene_hash = configs["high"].get("scene_geometry_sha256")
    same_scene = (bool(scene_hash) and scene_hash == configs["low"].get("scene_geometry_sha256")
                  and configs["high"]["vehicle"] == configs["low"]["vehicle"]
                  and configs["high"]["sha256"]["models/four_wheel/model.sdf"]
                      == configs["low"]["sha256"]["models/four_wheel/model.sdf"])
    same_parameters = configs["high"]["experiment"] == configs["low"]["experiment"]
    command_columns = [wheel+suffix for suffix in ("_drive_command_nm", "_brake_command_nm")
                       for wheel in ("fl", "fr", "rl", "rr")]
    same_commands = (len(data["high"]) == len(data["low"])
                     and all(a["time_s"] == b["time_s"] and all(a[key] == b[key] for key in command_columns)
                             for a, b in zip(data["high"], data["low"])))
    if not (same_scene and same_commands and same_parameters):
        failures.append("两组的场景、参数或指令序列不一致")
    if experiment == "brake_test":
        speed_difference = abs(results["high"]["brake_initial_speed_m_s"]-results["low"]["brake_initial_speed_m_s"])
        if speed_difference > .01:
            failures.append("两组制动初速差超过0.01 m/s，不能直接比较制动距离")
    summary = {"experiment": experiment, "same_road_and_vehicle": same_scene,
               "same_command_sequence": same_commands, "cases": results,
               "comparison_valid": not failures, "issues": failures}
    (output/"summary.json").write_text(json.dumps(summary, indent=2, ensure_ascii=False)+"\n")

    with tempfile.TemporaryDirectory(prefix="offroad-plot-") as cache:
        os.environ["MPLCONFIGDIR"] = cache
        os.environ["PATH"] = "/usr/bin:/bin:"+os.environ.get("PATH", "")
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, axes = plt.subplots(4, 1, figsize=(10, 10), sharex=True)
        for name in ("high", "low"):
            rows = data[name]
            t = [row["time_s"] for row in rows]
            label = name.capitalize()+" friction"
            axes[0].plot(t, [row["actual_speed_m_s"] for row in rows], label=label)
            axes[2].plot(t, [statistics.mean(configs[name]["vehicle"]["wheel_radius"]*row[wheel+"_omega_rad_s"]
                                            -row["actual_speed_m_s"] for wheel in ("fl", "fr", "rl", "rr"))
                             for row in rows], label=label)
            axes[3].plot(t, [row["surface_mu_body"] for row in rows], label=label)
        rows = data["high"]
        t = [row["time_s"] for row in rows]
        axes[1].step(t, [row["fl_drive_command_nm"] for row in rows], where="post", label="Drive / wheel")
        axes[1].step(t, [row["fl_brake_command_nm"] for row in rows], where="post", label="Brake / wheel")
        for ax, label in zip(axes, ("Speed (m/s)", "Command (N m)", "Mean r*omega - v (m/s)", "Surface setting")):
            ax.set_ylabel(label)
            ax.grid(True, alpha=.3)
            ax.legend(loc="best")
        axes[3].set_xlabel("Simulation time (s)")
        fig.tight_layout()
        fig.savefig(output/"comparison.png", dpi=150)
        plt.close(fig)

    print("两组比较检查："+("通过" if not failures else "未通过"))
    for name, result in results.items():
        if experiment == "traction_test":
            print(f"{name}：平均加速度 {result['mean_acceleration_m_s2']:.4f} m/s²。")
        else:
            print(f"{name}：制动初速 {result['brake_initial_speed_m_s']:.4f} m/s，"
                  f"降至0.05 m/s的距离 {result['stop_distance_m']} m。")
    print(f"对比图：{output/'comparison.png'}")
    if failures:
        raise RuntimeError("；".join(failures))
