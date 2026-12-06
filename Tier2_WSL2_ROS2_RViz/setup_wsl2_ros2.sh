#!/usr/bin/env bash
# ==============================================================================
# WSL2 / Ubuntu 22.04 + ROS 2 Humble workspace setup for the 4-wheel Mecanum AGV
# ==============================================================================
# Prerequisite: ROS 2 Humble must already be installed and its apt repository
# configured using the official Ubuntu instructions:
#   https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html
#
# This script:
#   1. Installs only the extra ROS/RViz runtime packages that are missing
#      (sudo is used for apt-get; nothing else runs as root)
#   2. Copies the RViz configs / URDF / mesh into your own $HOME/robot
#   3. Writes $HOME/robot/setup_env.sh for your shell
#
# It does NOT add ROS apt keys/repositories, install SSH keys, copy
# known_hosts, modify ~/.bashrc, or forward an SSH agent.
#
# Run as your normal WSL user (not with sudo):
#   bash setup_wsl2_ros2.sh
# ==============================================================================
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ASSET_DIR="${AGV_ROBOT_DIR:-$HOME/robot}"

if [ ! -f /opt/ros/humble/setup.bash ]; then
    cat >&2 <<'EOF'
ERROR: /opt/ros/humble/setup.bash was not found.

Install ROS 2 Humble first using the official Ubuntu instructions:
  https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html
Then re-run this script as your normal user.
EOF
    exit 1
fi

if [ "$(id -u)" -eq 0 ]; then
    SUDO=""
else
    SUDO="sudo"
fi

echo "=== [1/3] Installing missing RViz/Cyclone DDS runtime packages ==="
# The ROS apt repository and key are expected to exist already.
$SUDO apt-get update
$SUDO apt-get install -y \
    ros-humble-rviz2 \
    ros-humble-rmw-cyclonedds-cpp \
    ros-humble-cyclonedds \
    ros-humble-nav2-msgs \
    ros-humble-nav2-rviz-plugins \
    ros-humble-tf2-tools

echo "=== [2/3] Copying RViz configs, URDF and mesh to $ASSET_DIR ==="
mkdir -p "$ASSET_DIR/dds"
cp -a "$SCRIPT_DIR/robot/." "$ASSET_DIR/"
cp "$SCRIPT_DIR/dds/cyclonedds.lan.example.xml" "$ASSET_DIR/dds/cyclonedds.xml"

echo "=== [3/3] Writing $ASSET_DIR/setup_env.sh ==="
cat > "$ASSET_DIR/setup_env.sh" <<EOF
# Source this file in each shell that opens RViz2.
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=42
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file://$ASSET_DIR/dds/cyclonedds.xml
export LIBGL_ALWAYS_SOFTWARE=1
export MESA_GL_VERSION_OVERRIDE=4.1
EOF

cat <<EOF
======================================================================
Done (assets owned by $(id -un): $ASSET_DIR)
  Env : source $ASSET_DIR/setup_env.sh

Open RViz2 from this checkout:
  bash start_rviz.sh mapping
  bash start_rviz.sh nav2

The tracked DDS template is dds/cyclonedds.lan.example.xml. The local runtime
copy is $ASSET_DIR/dds/cyclonedds.xml (gitignored).
======================================================================
EOF
