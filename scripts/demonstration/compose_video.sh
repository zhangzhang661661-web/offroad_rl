#!/bin/bash
set -e
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT"
# GStreamer的gi绑定来自系统Python。
exec /usr/bin/python3 -m src.demonstration.compose_video "$@"
