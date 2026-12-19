"""冻结新旧策略，在相同初始条件下测试，不训练、不绘图。"""
from copy import deepcopy
import hashlib
import json
from pathlib import Path

import torch
import yaml

from ...common_tools import sac_jobs, sac_paths
from ..original_reward_1.compare_sac import evaluate_model, summarize, write_csv
from ...model import ROOT
from .train_sac_reward import CONFIG_PATH, prepare_experiment, read_model_config, reward_paths


def main():
    plan, base, settings = prepare_experiment()
    test_plan = {**plan, **base["baselines"], **base["environment"]}
    test_plan.pop("speed_tolerance_m_s", None)
    test_plan["relative_error_bands_percent"] = [2.0, 5.0]
    jobs = []
    # 先核对9个新模型与9个原模型，只有速度误差奖励权重允许不同。
    for scenario, seed, budget in sac_jobs(settings):
        for group, paths in (("original", sac_paths), ("adjusted", reward_paths)):
            path = paths(scenario, seed, budget)[0]
            saved = read_model_config(path, budget, seed)
            expected = deepcopy(base)
            expected["seed"] = seed
            if group != "original":
                expected["environment"]["reward_weights"]["speed_error"] = plan["speed_error_weight"]
            if (saved["experiment_config"] != expected
                    or saved["sac_config"]["training"] != settings["training"]):
                raise ValueError(f"新旧模型存在其他参数差异：{path}")
            expected["seed"] = plan["test_seed"]
            jobs.append((group, budget, seed, path, expected))
    torch.set_num_threads(settings["training"]["cpu_threads"])
    output = ROOT / "results/simple_vehicle/sac_tuning/speed_weight_trial_2/test"
    output.mkdir(parents=True, exist_ok=False)
    rows = []
    with (output / "run.log").open("w") as log:
        log.write(yaml.safe_dump(plan, allow_unicode=True))
        log.write(f"程序SHA256：{hashlib.sha256(Path(__file__).read_bytes()).hexdigest()}\n")
        log.write("相同seed、相同训练预算配对比较；3个seed仅作初步诊断。\n")
        log.write("新旧奖励权重不同，累计奖励不能直接比较。\n")
        log.write("最后2秒全部采样点满足目标±2%/±5%才计入对应数量；目标为0时百分比不适用。\n")
        log.flush()
        for group, budget, seed, path, config in jobs:
            relative = f"{group}/{budget}/SAC_{budget}_{seed}"
            metrics = evaluate_model(path, budget, seed, config, test_plan,
                                     output / relative, config_path=CONFIG_PATH)
            rows.append({"group": group, "budget": budget, "training_seed": seed,
                         "result_dir": relative, **metrics})
            log.write(f"完成：{relative}\n")
            log.flush()
        write_csv(output / "model_metrics.csv", rows)
        summary = []
        for group in ("original", "adjusted"):
            records = [row for row in rows if row["group"] == group]
            summary.extend({"group": group, **record} for record in summarize(records, plan["budgets"]))
        write_csv(output / "budget_summary.csv", summary)
        log.write("测试全部完成，均值和样本标准差已保存。\n")
    print(f"测试结果：{output}", flush=True)


if __name__ == "__main__":
    main()
