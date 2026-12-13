#!/usr/bin/env bash
# RoboMiniSim 一键自动打靶演示（工作区便捷入口）
# 真正实现在仿真工程 scripts/demo_auto_aim.sh，本脚本只做转发。
set -euo pipefail
SIM_SCRIPT="/home/hsy-ghost/Projects/Grain_shooting/scripts/demo_auto_aim.sh"
if [[ ! -f "$SIM_SCRIPT" ]]; then
  echo "找不到仿真工程脚本: $SIM_SCRIPT" >&2
  exit 1
fi
exec bash "$SIM_SCRIPT" "$@"
