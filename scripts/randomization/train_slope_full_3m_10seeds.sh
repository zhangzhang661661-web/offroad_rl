#!/bin/bash
set -e
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT"
exec conda run --no-capture-output -n offroad_rl python -m src.randomization.train_slope_full_3m_10seeds
