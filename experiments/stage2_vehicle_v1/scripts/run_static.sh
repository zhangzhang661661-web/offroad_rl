
#!/usr/bin/env bash
set -e

cd ~/Projects/offroad_rl/experiments/stage2_vehicle_v1

export GZ_PARTITION=offroad_stage2_v1

python scripts/test_static.py
