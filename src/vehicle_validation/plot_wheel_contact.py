#!/usr/bin/python3
"""读取实验 CSV，将四轮原始接触状态分别画成 4×1 子图。"""
import argparse
import csv
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

WHEELS = ("fl", "fr", "rl", "rr")


def plot_contact(csv_path):
    times = []
    contacts = {wheel: [] for wheel in WHEELS}
    with csv_path.open(newline="") as file:
        reader = csv.DictReader(file)
        required = {"time_s", *(wheel + "_contact" for wheel in WHEELS)}
        if not required.issubset(reader.fieldnames or []):
            raise ValueError("CSV 需要 time_s 和 fl/fr/rl/rr_contact 列")
        for row_number, row in enumerate(reader, start=2):
            t = float(row["time_s"])
            if not math.isfinite(t):
                raise ValueError(f"第 {row_number} 行仿真时间无效")
            times.append(t)
            for wheel in WHEELS:
                raw = row[wheel + "_contact"]
                value = float(raw) if raw and raw.strip() else math.nan
                if not math.isnan(value) and value not in (-1, 0, 1):
                    raise ValueError(f"第 {row_number} 行 {wheel}_contact 无效")
                contacts[wheel].append(value)
    if not times:
        raise ValueError("CSV 没有数据")

    fig, axes = plt.subplots(4, 1, figsize=(10, 8), sharex=True)
    for ax, wheel, color in zip(axes, WHEELS, ("C0", "C1", "C2", "C3")):
        ax.step(times, contacts[wheel], where="post", color=color)
        ax.set_ylabel(wheel.upper())
        ax.set_yticks([-1, 0, 1], ["Unknown", "No report", "Contact"])
        ax.set_ylim(-1.2, 1.2)
        ax.grid(True, alpha=0.3)
    axes[-1].set_xlabel("Simulation time (s)")
    fig.tight_layout()
    output = csv_path.with_name("wheel_contact_4x1.png")
    fig.savefig(output, dpi=150)
    plt.close(fig)
    return output


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv_path", type=Path, help="已有实验的 timeseries.csv 路径")
    args = parser.parse_args()
    try:
        output = plot_contact(args.csv_path)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    print(f"接触状态图片：{output}")


if __name__ == "__main__":
    main()
