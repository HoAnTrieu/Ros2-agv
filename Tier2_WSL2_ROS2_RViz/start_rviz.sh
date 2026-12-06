#!/usr/bin/env bash
# Open RViz2 for the 4-wheel Mecanum AGV on WSL2 / ROS 2 Humble.
#
# Usage:
#   ./start_rviz.sh            # auto-detect Nav2 or SLAM mode
#   ./start_rviz.sh nav2       # force Nav2 config
#   ./start_rviz.sh mapping    # force SLAM config
#
# Override the asset location with AGV_ROBOT_DIR if you installed the
# robot/ directory somewhere else.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROBOT_DIR="${AGV_ROBOT_DIR:-$SCRIPT_DIR/robot}"

if [ -n "${CYCLONEDDS_URI:-}" ]; then
    DDS_URI="$CYCLONEDDS_URI"
elif [ -f "$ROBOT_DIR/dds/cyclonedds.xml" ]; then
    DDS_URI="file://$ROBOT_DIR/dds/cyclonedds.xml"
else
    # Tracked, publishable template (the runtime name cyclonedds.xml is gitignored).
    DDS_URI="file://$SCRIPT_DIR/dds/cyclonedds.lan.example.xml"
fi

# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="$DDS_URI"

# WSLg / Mesa fallback for machines where the D3D12 path crashes RViz2.
# Set LIBGL_ALWAYS_SOFTWARE=0 to use the GPU path instead.
export LIBGL_ALWAYS_SOFTWARE="${LIBGL_ALWAYS_SOFTWARE:-1}"
export MESA_GL_VERSION_OVERRIDE="${MESA_GL_VERSION_OVERRIDE:-4.1}"

MODE="${1:-}"
if [ -z "$MODE" ]; then
    TOPICS="$(timeout 3.5 ros2 topic list --no-daemon 2>/dev/null || true)"
    if printf '%s\n' "$TOPICS" | grep -Eq '/global_costmap|/bt_navigator|/amcl'; then
        MODE="nav2"
    elif printf '%s\n' "$TOPICS" | grep -Eq '/slam_toolbox|/karto'; then
        MODE="mapping"
    else
        MODE="nav2"
    fi
fi

case "$MODE" in
    mapping)
        CONFIG="$ROBOT_DIR/rviz_mapping.rviz"
        ;;
    nav2)
        CONFIG="$ROBOT_DIR/rviz_nav2.rviz"
        ;;
    *)
        echo "Unknown mode '$MODE' (expected 'nav2' or 'mapping')" >&2
        exit 2
        ;;
esac

if [ ! -f "$CONFIG" ]; then
    echo "RViz config not found: $CONFIG" >&2
    echo "Set AGV_ROBOT_DIR to the directory that contains rviz_*.rviz." >&2
    exit 1
fi

echo "[+] Opening RViz2 ($MODE): $CONFIG"
exec ros2 run rviz2 rviz2 -d "$CONFIG"
