"""读取随机分段结果，绘制各seed曲线、平均指标及平均速度。"""
import csv
import os
import tempfile

import numpy as np

from .model import ROOT

OUTPUT = ROOT / "results/simple_vehicle/random_segments_10s"
CONTROLLERS = ("pi", "pid", "sac")


def read_rows(path):
    with path.open(newline="") as file:
        rows = list(csv.DictReader(file))
    if not rows:
        raise ValueError(f"CSV为空：{path}")
    return rows


def main():
    summary = read_rows(OUTPUT / "summary.csv")
    cases = read_rows(OUTPUT / "seed_metrics.csv")
    seeds = sorted({int(row["test_seed"]) for row in cases})
    if len(cases) != len(seeds)*len(CONTROLLERS):
        raise ValueError("各控制器的seed结果不完整")
    time_grid = None
    data = {seed: {} for seed in seeds}
    target_curves = []
    speed_curves = {name: [] for name in CONTROLLERS}
    # 先核对同seed的三条目标曲线，绘图只读取实际CSV，不重新生成随机目标。
    for seed in seeds:
        reference = None
        for name in CONTROLLERS:
            folder = OUTPUT / f"seed_{seed}"
            rows = read_rows(folder / f"{name}_timeseries.csv")
            for row in rows:
                for key in ("command_time_s", "time_s", "speed_before_m_s", "target_speed_m_s", "speed_m_s", "action"):
                    row[key] = float(row[key])
                    if not np.isfinite(row[key]):
                        raise ValueError(f"CSV包含无效数值：{folder}")
            grid = np.array([[row['command_time_s'], row['time_s'], row['target_speed_m_s']] for row in rows])
            if reference is None:
                reference = grid
                target_curves.append(grid[:, 2])
                if time_grid is None:
                    time_grid = grid[:, :2]
                elif time_grid.shape != grid[:, :2].shape or not np.allclose(time_grid, grid[:, :2], rtol=0, atol=1e-9):
                    raise ValueError("不同seed的采样时间不一致，不能逐时刻平均")
            elif reference.shape != grid.shape or not np.allclose(reference, grid, rtol=0, atol=1e-9):
                raise ValueError(f"seed {seed}的时间或目标不一致")
            speed_curves[name].append([rows[0]["speed_before_m_s"]]+[row["speed_m_s"] for row in rows])
            data[seed][name] = rows
    if [row["controller"] for row in summary] != [name.upper() for name in CONTROLLERS]:
        raise ValueError("综合结果控制器清单不正确")
    with tempfile.TemporaryDirectory(prefix="offroad-random-plots-") as cache:
        os.environ["MPLCONFIGDIR"] = cache
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        colors = ["tab:orange", "tab:green", "tab:purple"]
        labels = [name.upper() for name in CONTROLLERS]
        for seed in seeds:
            fig, axes = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
            reference = data[seed]["pi"]
            duration = reference[-1]["time_s"]
            target_times = [row["command_time_s"] for row in reference]+[duration]
            targets = [row["target_speed_m_s"] for row in reference]
            axes[0].step(target_times, targets+[targets[-1]], where="post",
                         linestyle="--", label="Target speed")
            for name, color in zip(CONTROLLERS, colors):
                rows = data[seed][name]
                axes[0].plot([rows[0]["command_time_s"]]+[row["time_s"] for row in rows],
                             [rows[0]["speed_before_m_s"]]+[row["speed_m_s"] for row in rows],
                             color=color, label=name.upper())
                actions = [row["action"] for row in rows]
                axes[1].step(target_times, actions+[actions[-1]], where="post",
                             color=color, label=name.upper())
            axes[0].set_title(f"Seed {seed}")
            axes[0].set_ylabel("Speed (m/s)")
            axes[1].set_ylabel("Action (+ drive, - brake)")
            axes[1].set_ylim(-1.05, 1.05)
            axes[1].set_xlabel("Time (s)")
            for ax in axes:
                ax.grid(True, alpha=.3)
                ax.legend(loc="best")
            fig.tight_layout()
            fig.savefig(OUTPUT / f"seed_{seed}" / "curves.png", dpi=150)
            plt.close(fig)
        fig, axes = plt.subplots(2, 1, figsize=(10, 7))
        axes[0].bar(labels, [float(row["mean_speed_rmse_m_s"]) for row in summary], color=colors)
        axes[1].bar(labels, [100*float(row["mean_saturation_fraction"]) for row in summary], color=colors)
        axes[0].set_ylabel("Mean RMSE (m/s)")
        axes[1].set_ylabel("Mean saturation (%)")
        for ax in axes:
            ax.set_xlabel("Controller")
            ax.set_ylim(bottom=0)
            ax.grid(True, axis="y", alpha=.3)
            ax.set_axisbelow(True)
        fig.tight_layout()
        fig.savefig(OUTPUT / "summary.png", dpi=150)
        plt.close(fig)
        # 平均曲线只作概览，原有RMSE仍按各seed分别计算后平均。
        fig, ax = plt.subplots(figsize=(10, 4.5))
        mean_target = np.mean(target_curves, axis=0)
        target_times = np.r_[time_grid[:, 0], time_grid[-1, 1]]
        speed_times = np.r_[time_grid[0, 0], time_grid[:, 1]]
        ax.step(target_times, np.r_[mean_target, mean_target[-1]], where="post",
                linestyle="--", label="Mean target speed")
        for name, color in zip(CONTROLLERS, colors):
            ax.plot(speed_times, np.mean(speed_curves[name], axis=0),
                    color=color, label=f"{name.upper()} mean")
        ax.set_xlabel("Time (s)")
        ax.set_ylabel("Speed (m/s)")
        ax.grid(True, alpha=.3)
        ax.legend(loc="best")
        fig.tight_layout()
        fig.savefig(OUTPUT / "mean_speed.png", dpi=150)
        plt.close(fig)
    print(f"每个seed的组合图：{OUTPUT}/seed_编号/curves.png")
    print(f"已生成summary.png及平均速度图：{OUTPUT / 'mean_speed.png'}")


if __name__ == "__main__":
    main()
