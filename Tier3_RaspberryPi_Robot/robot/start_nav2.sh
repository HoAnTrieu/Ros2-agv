#!/usr/bin/env bash
# ==============================================================================
# Standalone Nav2 launcher: exactly one Nav2 stack, no gamepad controller.
#
# This wrapper never kills other stacks. Stop the current mapping / Nav2 /
# mobile / SCADA mode first so only one process publishes /cmd_vel.
# ==============================================================================
set -euo pipefail

usage() {
    cat >&2 <<EOF
Usage: $(basename "$0") <map-name|/path/to/map.yaml>

Starts only:
  ros2 launch mecanum_base agv_nav2.launch.py map:=<resolved.yaml>

Environment:
  AGV_MAP_DIR          map directory (default: \$HOME/ros2_ws/maps)
  AGV_WS               workspace (default: \$HOME/ros2_ws)
  ROS_DOMAIN_ID        default 42
  RMW_IMPLEMENTATION   default rmw_cyclonedds_cpp
  CYCLONEDDS_URI       used if set, else \$HOME/dds/cyclonedds.xml when present

No gamepad controller is started. No session manager is created. Stop any
running mode first: this launcher never kills processes.
EOF
}

if [ "$#" -ne 1 ] || [ -z "${1:-}" ]; then
    echo "[!] Missing map argument." >&2
    usage
    exit 2
fi

MAP_ARG="$1"
MAP_DIR="${AGV_MAP_DIR:-$HOME/ros2_ws/maps}"

if [ -f "$MAP_ARG" ]; then
    MAP_FILE="$MAP_ARG"
elif [ -f "$MAP_DIR/$MAP_ARG" ]; then
    MAP_FILE="$MAP_DIR/$MAP_ARG"
elif [ -f "$MAP_DIR/${MAP_ARG}.yaml" ]; then
    MAP_FILE="$MAP_DIR/${MAP_ARG}.yaml"
else
    echo "[!] Map not found: $MAP_ARG" >&2
    echo "    Looked in: $MAP_DIR" >&2
    found=0
    for candidate in "$MAP_DIR"/*.yaml; do
        [ -e "$candidate" ] || continue
        if [ "$found" -eq 0 ]; then
            echo "    Available maps:" >&2
            found=1
        fi
        printf '      - %s\n' "$(basename "$candidate" .yaml)" >&2
    done
    if [ "$found" -eq 0 ]; then
        echo "    No .yaml maps found; run mapping and save_map.sh first." >&2
    fi
    exit 1
fi

case "$MAP_FILE" in
    *.yaml|*.yml) ;;
    *)
        echo "[!] Invalid map (not .yaml/.yml): $MAP_FILE" >&2
        exit 1
        ;;
esac

if [ ! -r "$MAP_FILE" ]; then
    echo "[!] Invalid map (not readable): $MAP_FILE" >&2
    exit 1
fi

IMAGE_LINE="$(grep -m1 -E '^[[:space:]]*image[[:space:]]*:' "$MAP_FILE" || true)"
if [ -z "$IMAGE_LINE" ]; then
    echo "[!] Invalid map (no 'image:' entry): $MAP_FILE" >&2
    exit 1
fi

IMAGE_REL="${IMAGE_LINE#*:}"
IMAGE_REL="$(printf '%s' "$IMAGE_REL" | sed \
    -e 's/^[[:space:]]*//' -e 's/[[:space:]]*$//' \
    -e 's/^"//' -e 's/"$//' -e "s/^'//" -e "s/'$//" -e 's/\r$//')"
if [ -z "$IMAGE_REL" ]; then
    echo "[!] Invalid map (empty 'image:' entry): $MAP_FILE" >&2
    exit 1
fi

case "$IMAGE_REL" in
    /*) MAP_IMAGE="$IMAGE_REL" ;;
    *)  MAP_IMAGE="$(dirname "$MAP_FILE")/$IMAGE_REL" ;;
esac
if [ ! -f "$MAP_IMAGE" ]; then
    echo "[!] Invalid map (image not found): $MAP_IMAGE" >&2
    exit 1
fi

if [ -z "${ROS_DISTRO:-}" ] && [ -f /opt/ros/humble/setup.bash ]; then
    set +u
    # shellcheck disable=SC1091
    source /opt/ros/humble/setup.bash
    set -u
fi

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
if [ -z "${CYCLONEDDS_URI:-}" ] && [ -f "$HOME/dds/cyclonedds.xml" ]; then
    export CYCLONEDDS_URI="file://$HOME/dds/cyclonedds.xml"
fi

WS="${AGV_WS:-$HOME/ros2_ws}"
if [ -f "$WS/install/setup.bash" ]; then
    set +u
    # shellcheck disable=SC1091
    source "$WS/install/setup.bash"
    set -u
fi

echo "[+] Standalone Nav2 (no gamepad), map: $MAP_FILE"
echo "[+] Stop any running mapping/Nav2/mobile/SCADA mode first (one /cmd_vel owner)."
exec ros2 launch mecanum_base agv_nav2.launch.py "map:=$MAP_FILE"
