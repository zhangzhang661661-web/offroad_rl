"""检查Gymnasium接口、奖励、重置和时间上限；不运行PID或SAC。"""
import csv
from datetime import datetime
import hashlib
import json
import math
from pathlib import Path
import platform
import subprocess
import warnings

import gymnasium as gym
from gymnasium.utils.env_checker import check_env
import numpy as np
import yaml

from .env import SpeedControlEnv
from .model import CONFIG_FILES, ROOT


def main():
    env = SpeedControlEnv()
    config = env.config
    output = ROOT/"results/simple_vehicle/interface"/datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    output.mkdir(parents=True)
    (output/"config.yaml").write_text(yaml.safe_dump(config, allow_unicode=True, sort_keys=False))
    paths = (*CONFIG_FILES, ROOT/"src/simple_vehicle/model.py", ROOT/"src/simple_vehicle/env.py", Path(__file__).resolve())
    metadata = {"python": platform.python_version(), "gymnasium": gym.__version__,
                "numpy": np.__version__, "pyyaml": yaml.__version__, "seed": config["seed"],
                "git_commit": subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip(),
                "sha256": {str(path.relative_to(ROOT)): hashlib.sha256(path.read_bytes()).hexdigest() for path in paths}}
    (output/"metadata.json").write_text(json.dumps(metadata, indent=2)+"\n")
    with (output/"run.log").open("w") as log:
        try:
            with warnings.catch_warnings(record=True) as notices:
                warnings.simplefilter("always")
                check_env(env, skip_render_check=True)
            for notice in notices:
                log.write(f"Gymnasium提示：{notice.message}\n")
            log.write("Gymnasium官方check_env通过，无渲染功能。\n")
            observation, _ = env.reset(seed=config["seed"])
            assert np.allclose(observation, [env.initial_speed, env.target_speed, env.target_speed-env.initial_speed, 0])
            first_action = np.array([.2], dtype=np.float32)
            first = env.step(first_action)
            env.reset(seed=config["seed"])
            repeated = env.step(first_action)
            assert np.array_equal(first[0], repeated[0]) and first[1:] == repeated[1:]
            # 重置必须清除位置、时间及上一次动作；负动作必须送往制动话题映射。
            observation, info = env.reset(seed=config["seed"])
            assert observation[-1] == 0 and info["time_s"] == 0 and info["position_m"] == 0
            _, _, _, _, info = env.step(np.array([-.4], dtype=np.float32))
            assert info["drive_per_wheel_nm"] == 0 and math.isclose(info["brake_per_wheel_nm"], 2, abs_tol=1e-6)
            for bad in ([float("nan")], [1.1], [0, 0]):
                try:
                    env.step(bad)
                except ValueError:
                    pass
                else:
                    raise AssertionError("未拒绝无效动作")

            env.reset(seed=config["seed"])
            settings = config["interface_check"]
            segment_steps = round(settings["segment_s"]/config["vehicle"]["control_dt_s"])
            assert segment_steps > 0
            previous_action = 0.0
            rows = []
            for i in range(env.max_steps):
                action = float(settings["actions"][min(i//segment_steps, len(settings["actions"])-1)])
                observation, reward, terminated, truncated, info = env.step(np.array([action], dtype=np.float32))
                applied = info["action"]
                w = env.weights
                expected = (-w["speed_error"]*info["speed_error_m_s"]**2-w["action"]*applied**2
                            -w["action_change"]*(applied-previous_action)**2)
                assert math.isclose(reward, expected, abs_tol=1e-12)
                assert np.allclose(observation, [info["speed_m_s"], env.target_speed, info["speed_error_m_s"], applied])
                assert not terminated and truncated == (i == env.max_steps-1)
                rows.append({**info, "reward": reward, "terminated": terminated, "truncated": truncated})
                previous_action = applied
            try:
                env.step(np.array([0], dtype=np.float32))
            except gym.error.ResetNeeded:
                pass
            else:
                raise AssertionError("回合结束后应要求重置")
            with (output/"timeseries.csv").open("w", newline="") as file:
                writer = csv.DictWriter(file, rows[0].keys())
                writer.writeheader()
                writer.writerows(rows)
            summary = {"passed": True, "steps": len(rows), "duration_s": env.duration_s,
                       "total_reward": sum(row["reward"] for row in rows),
                       "note": "固定动作序列，仅验证接口，不是速度跟踪或训练结果"}
            (output/"summary.json").write_text(json.dumps(summary, indent=2, ensure_ascii=False)+"\n")
            log.write("状态、动作、奖励、重置、重复性及时间截断检查通过。\n固定动作序列不代表PID或SAC控制结果。\n")
        except Exception as error:
            log.write(f"接口检查失败：{error}\n")
            raise
        finally:
            env.close()
    print("Gymnasium官方接口检查及功能检查通过。")
    print(f"结果：{output}")


if __name__ == "__main__":
    main()
