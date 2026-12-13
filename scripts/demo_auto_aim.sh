#!/usr/bin/env bash
# ============================================================
# RoboMiniSim 一键自动打靶演示（Gazebo + 自动瞄准 + 裁判三阶段）
# ============================================================
# 一条命令启动整套闭环：
#   Gazebo 仿真 -> 相机/灯态桥接 -> 裁判状态机 -> 云台 -> 自动瞄准射击
#
# 规则（与 robomini_sim 裁判一致）：
#   pending(4条亮)=唯一可击打目标 -> 命中后变 active(2条亮，已激活)
#   -> 5 个靶全部激活完成本阶段 -> 自动进入下一阶段（固定/随机/小/大能量机关）
#
# 用法：
#   scripts/demo_auto_aim.sh                 # 无头一键演示（推荐）
#   scripts/demo_auto_aim.sh --gui           # 打开 Gazebo GUI（需 DISPLAY）
#   scripts/demo_auto_aim.sh --side red      # 红方
#   scripts/demo_auto_aim.sh --manual        # 人工分值档
#   scripts/demo_auto_aim.sh --no-vision     # 关闭视觉识别（更省资源）
#   scripts/demo_auto_aim.sh --visualize     # 保存带识别框的调试图到 /tmp
#   scripts/demo_auto_aim.sh --verbose       # 打印 gz 详细日志
#
# 其余参数原样透传给 sim.launch.py，例如：
#   scripts/demo_auto_aim.sh --ros-args fire_speed:=13.0
# ============================================================
set -euo pipefail

SIM_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ROS_SETUP="${ROS_SETUP:-/opt/ros/lyrical/setup.bash}"
WS_SETUP="$SIM_ROOT/ros2_ws/install/setup.bash"
PLUGIN_SO="$SIM_ROOT/gz_plugins/install/lib/librobomini_sim_system.so"

GUI=false
SIDE=blue
CONTROL_MODE=auto
VISION=true
VISUALIZE=false
VERBOSE=false
AUTO_ADVANCE=true
EXTRA_ARGS=()

usage() {
  sed -n '2,28p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --gui)        GUI=true; shift ;;
    --side)       SIDE="${2:?--side 需要 blue/red}"; shift 2 ;;
    --manual)     CONTROL_MODE=manual; shift ;;
    --no-vision)  VISION=false; shift ;;
    --visualize)  VISUALIZE=true; shift ;;
    --verbose)    VERBOSE=true; shift ;;
    --no-advance) AUTO_ADVANCE=false; shift ;;
    -h|--help)    usage; exit 0 ;;
    --ros-args)   shift; EXTRA_ARGS+=("$@"); break ;;
    *)            echo "[demo] 未知参数: $1（其余参数请用 --ros-args 后接）" >&2; shift ;;
  esac
done

# ---- 前置检查 ----
[[ -f "$ROS_SETUP" ]] || { echo "[demo] 找不到 ROS 环境: $ROS_SETUP" >&2; exit 1; }
[[ -f "$WS_SETUP" ]]  || { echo "[demo] 工作空间未编译，请先运行: scripts/build.sh" >&2; exit 1; }
[[ -f "$PLUGIN_SO" ]] || { echo "[demo] gz 插件未编译: $PLUGIN_SO" >&2; exit 1; }
[[ "$SIDE" == "blue" || "$SIDE" == "red" ]] || { echo "[demo] --side 只能是 blue/red" >&2; exit 1; }

# ---- 加载环境 ----
# 注意系统 Python 优先，避免 IDE 自带 Python 导致消息模块不兼容
export PATH="/usr/bin:/bin:$PATH"
set +u
# shellcheck disable=SC1090
source "$ROS_SETUP"
# shellcheck disable=SC1090
source "$WS_SETUP"
set -u

export ROBOMINI_SIM_ROOT="$SIM_ROOT"
# 用 pid 做 GZ_PARTITION，避免多次演示之间 gz 全局话题串扰
export GZ_PARTITION="robomini_$$"

GUI_ARG=false; $GUI && GUI_ARG=true
VISION_ARG=false; $VISION && VISION_ARG=true
VIS_ARG=false; $VISUALIZE && VIS_ARG=true
ADV_ARG=false; $AUTO_ADVANCE && ADV_ARG=true
VERB=3; $VERBOSE && VERB=4

echo "============================================================"
echo " RoboMiniSim 一键自动打靶演示"
echo "------------------------------------------------------------"
echo "  仿真根 : $SIM_ROOT"
echo "  阵营   : $SIDE"
echo "  分值档 : $CONTROL_MODE"
echo "  GUI    : $GUI_ARG"
echo "  视觉   : $VISION_ARG   调试图: $VIS_ARG"
echo "  自动推进: $ADV_ARG"
echo "  GZ分区 : $GZ_PARTITION"
echo "============================================================"
echo " 提示：Ctrl+C 退出；命中后 pending→active，5靶全激活自动进下一阶段"
echo "============================================================"

exec ros2 launch robomini_sim sim.launch.py \
  gui:="$GUI_ARG" \
  side:="$SIDE" \
  control_mode:="$CONTROL_MODE" \
  auto_advance:="$ADV_ARG" \
  auto_aim:=true \
  aim_source:=geometric \
  aim_vision:="$VISION_ARG" \
  aim_visualize:="$VIS_ARG" \
  verbosity:="$VERB" \
  "${EXTRA_ARGS[@]}"
