"""独立的10个seed验证，复用3个已完成seed，只训练其余7个。"""
import hashlib
import shutil

import torch

from ...common_tools import write_sac_log
from ..original_reward_1.train_sac import train_seed
from .sac_fixed_3m_v2_tools import (RESULTS, check_completed_seed, experiment_paths,
                          prepare_experiment, previous_paths)


def main():
    plan, base, settings = prepare_experiment()
    base["environment"]["reward_weights"] = dict(plan["reward_weights"])
    reuse, pending = [], []
    # 写入前检查所有seed，防止中途才发现参数或文件冲突。
    for seed in plan["seeds"]:
        if check_completed_seed(experiment_paths, base, settings, seed):
            print(f"seed={seed}已完成，跳过。", flush=True)
        elif seed in plan["reuse_seeds"]:
            if not check_completed_seed(previous_paths, base, settings, seed):
                raise FileNotFoundError(f"找不到需要复用的seed={seed}")
            reuse.append(seed)
        else:
            pending.append(seed)
    print(f"复用seed：{reuse}；待训练seed：{pending}。", flush=True)
    if not reuse and not pending:
        return
    torch.set_num_threads(settings["training"]["cpu_threads"])
    output = RESULTS / "train"
    output.mkdir(parents=True, exist_ok=True)
    with (output / "run.log").open("a") as log:
        write_sac_log(log, base, settings, __file__)
        log.write("已有seed仅复制模型、回合CSV和日志，不重新训练；原文件保持不变。\n")
        try:
            for seed in reuse:
                for budget in plan["budgets"]:
                    old_model, old_output, _ = previous_paths("fixed_3m", seed, budget)
                    model, folder, _ = experiment_paths("fixed_3m", seed, budget)
                    model.parent.mkdir(parents=True, exist_ok=True)
                    folder.mkdir(parents=True, exist_ok=False)
                    shutil.copy2(old_model, model)
                    for name in ("episodes.monitor.csv", "run.log"):
                        shutil.copy2(old_output / name, folder / name)
                    digest = hashlib.sha256(old_model.read_bytes()).hexdigest()
                    log.write(f"复用：{old_model}\n目标：{model}\n模型SHA256：{digest}\n")
                print(f"seed={seed}复用完成。", flush=True)
            log.flush()
            for seed in pending:
                log.write(f"开始训练seed={seed}\n")
                log.flush()
                train_seed(base, settings, "fixed_3m", seed, paths=experiment_paths)
                log.write(f"完成训练seed={seed}\n")
                log.flush()
        except Exception as error:
            log.write(f"未完成：{error}\n")
            raise


if __name__ == "__main__":
    main()
