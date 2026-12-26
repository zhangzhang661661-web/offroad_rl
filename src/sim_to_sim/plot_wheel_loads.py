"""读取四项载荷验证CSV绘图，不运行模型或修改原始数据。"""
import argparse
import csv
import json

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from src.simple_vehicle.model import ROOT

RESULTS = ROOT / "results/sim_to_sim/wheel_vehicle/load_validation"
CASES = {"flat_rest": "Flat road | rest", "forward_drive": "Forward acceleration",
         "forward_brake": "Braking while moving forward"}


def finish(fig, axes, path):
    for ax in axes:
        ax.grid(alpha=.3)
        ax.legend(fontsize=10)
    axes[-1].set_xlabel("Time (s)")
    fig.tight_layout()
    fig.savefig(path, dpi=180)
    plt.close(fig)
    print(f"图片：{path}")


def plot_case(folder, name, label, rows, reference):
    times = [row["time_s"] for row in rows]
    fig, axes = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
    fig.suptitle(f"{label}\nStatic axle loads: front {reference['expected_front_axle_n']:.2f} N, "
                 f"rear {reference['expected_rear_axle_n']:.2f} N", fontsize=12)
    axes[0].plot(times, [row["front_axle_load_n"] for row in rows], label="Front axle")
    axes[0].plot(times, [row["rear_axle_load_n"] for row in rows], "--", label="Rear axle")
    axes[0].set_ylabel("Axle normal load (N)")
    axes[1].plot(times, [row["acceleration_m_s2"] for row in rows], label="Body acceleration")
    axes[1].set_ylabel("Acceleration (m/s²)")
    finish(fig, axes, folder / f"{name}.png")


def plot_balance(folder, records):
    fig, axes = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
    fig.suptitle("Normal load balance")
    names = sorted({row["case"] for row in records if row["case"].startswith("balance_slope_")},
                   key=lambda name: next(row["slope_deg"] for row in records if row["case"] == name))
    for i, name in enumerate(names):
        rows = [row for row in records if row["case"] == name]
        times = [row["time_s"] for row in rows]
        axes[0].plot(times, [row["front_axle_load_n"] + row["rear_axle_load_n"] for row in rows],
                     color=f"C{i}", label=f"Total load | {rows[0]['slope_deg']:g} deg")
        axes[0].plot(times, [row["expected_total_load_n"] for row in rows], "--", color="black",
                     linewidth=1.2, label="mg*cos(alpha)" if i == 0 else "_nolegend_")
    axes[0].set_ylabel("Total normal load (N)")
    # 最大残差涵盖所有工况，避免多条零误差曲线重叠，仍保留原始数值。
    errors = {}
    for row in records:
        time = row["time_s"]
        errors[time] = max(errors.get(time, 0.0), abs(row["load_balance_error_n"]))
    times = sorted(errors)
    axes[1].plot(times, [errors[time] for time in times], label="Max absolute error | all cases")
    extent = max(1e-6, max(errors.values()) * 1.2)
    axes[1].set_ylim(-.1 * extent, extent)
    axes[1].set_ylabel("Balance error (N)")
    finish(fig, axes, folder / "normal_load_balance.png")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("result_dir", nargs="?", help="结果目录；省略时读取最新一次载荷验证")
    args = parser.parse_args()
    if args.result_dir:
        folder = ROOT / args.result_dir
    else:
        folders = sorted(path for path in RESULTS.glob("*")
                         if (path / "timeseries.csv").is_file() and (path / "checks.json").is_file())
        if not folders:
            parser.error("没有载荷验证数据，请先运行 bash scripts/sim_to_sim/check_wheel_loads.sh")
        folder = folders[-1]
    summary = json.loads((folder / "checks.json").read_text())
    reference = next(test for test in summary["tests"] if test["test"] == "flat_rest")
    with (folder / "timeseries.csv").open() as file:
        records = [{key: value if key == "case" else float(value) for key, value in row.items()}
                   for row in csv.DictReader(file)]
    if (any(not any(row["case"] == name for row in records) for name in CASES)
            or not any(row["case"].startswith("balance_slope_") for row in records)):
        parser.error("四项验证数据不完整，请先完成载荷验证")
    plt.rcParams.update({"font.size": 12, "lines.linewidth": 1.8})
    print(f"读取数据：{folder}")
    for name, label in CASES.items():
        plot_case(folder, name, label, [row for row in records if row["case"] == name], reference)
    plot_balance(folder, records)


if __name__ == "__main__":
    main()
