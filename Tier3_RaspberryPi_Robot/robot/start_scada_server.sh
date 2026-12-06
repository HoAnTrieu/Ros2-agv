#!/usr/bin/env bash
# ==============================================================================
# AGV Mecanum Web SCADA / ground-station launcher.
#
# The SCADA backend has NO authentication layer. It therefore binds to
# loopback (127.0.0.1) by default. Exposing it on a LAN/Tailscale interface is
# an explicit operator decision made with AGV_SCADA_HOST; do not expose it to
# an untrusted network.
# ==============================================================================
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="${AGV_WS:-$HOME/ros2_ws}"

if [ -f /opt/ros/humble/setup.bash ]; then
    # shellcheck disable=SC1091
    source /opt/ros/humble/setup.bash
fi
if [ -f "$WS/install/setup.bash" ]; then
    # shellcheck disable=SC1091
    source "$WS/install/setup.bash"
fi

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
if [ -f "$HOME/dds/cyclonedds.xml" ]; then
    export CYCLONEDDS_URI="file://$HOME/dds/cyclonedds.xml"
fi

cd "$HERE"
export PYTHONPATH="$HERE${PYTHONPATH:+:$PYTHONPATH}"

HOST="${AGV_SCADA_HOST:-127.0.0.1}"
PORT="${AGV_SCADA_PORT:-8000}"

if [ "$HOST" != "127.0.0.1" ] && [ "$HOST" != "localhost" ]; then
    echo "[!] WARNING: the SCADA backend is unauthenticated."
    echo "[!] Binding to '$HOST:$PORT' exposes robot motion endpoints to that interface."
    echo "[!] Keep it on loopback and use an SSH tunnel for remote access."
fi

echo "========================================================================"
echo "  AGV Mecanum Web SCADA: http://${HOST}:${PORT}/"
echo "  Ctrl+C to stop."
echo "========================================================================"

exec python3 -m uvicorn scada_backend.server:app \
    --host "$HOST" \
    --port "$PORT" \
    --log-level info
