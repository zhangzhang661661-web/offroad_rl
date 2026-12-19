#!/bin/bash
set -e
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../../.." && pwd)"
cd "$ROOT"
exec conda run --no-capture-output -n offroad_rl python -m src.simple_vehicle.sac_tuning.action_weight_full_5.plot_sac_fixed_3m_v2 "$@"
