#!/bin/bash
# ==============================================================================
# AGV MECANUM - LAUNCHER CHO MOBILE TELEOP GATEWAY (IPHONE / MOBILE BROWSER)
# Port: 8001 | Môi trường ROS 2 CycloneDDS | Độc lập hoàn toàn với Web SCADA cũ
# ==============================================================================

set -e

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export PYTHONPATH="${DIR}:${DIR}/mobile_teleop:${PYTHONPATH}"

# Sourcing ROS 2 environment
if [ -f "/opt/ros/humble/setup.bash" ]; then
    source /opt/ros/humble/setup.bash
fi

WS="${AGV_WS:-$HOME/ros2_ws}"
if [ -f "${WS}/install/setup.bash" ]; then
    source "${WS}/install/setup.bash"
fi

export ROS_DOMAIN_ID=42
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
if [ -f "$HOME/dds/cyclonedds.xml" ]; then
    export CYCLONEDDS_URI=file://$HOME/dds/cyclonedds.xml
fi

# Load or generate PIN safely in ~/.config/agv-mobile/pin (mode 600)
CONFIG_DIR="${HOME}/.config/agv-mobile"
mkdir -p "${CONFIG_DIR}"
chmod 700 "${CONFIG_DIR}" 2>/dev/null || true

PIN_FILE="${CONFIG_DIR}/pin"
if [ ! -f "${PIN_FILE}" ]; then
    # Generate 6-digit random PIN
    NEW_PIN=$(shuf -i 100000-999999 -n 1 2>/dev/null || od -An -N3 -i /dev/urandom | awk '{print ($1 % 900000) + 100000}')
    echo "${NEW_PIN}" > "${PIN_FILE}"
    chmod 600 "${PIN_FILE}"
fi

PIN=$(cat "${PIN_FILE}" | tr -d '[:space:]')
export AGV_MOBILE_PIN="${PIN}"

echo "========================================================================"
echo "    AGV MECANUM - IPHONE MOBILE TELEOP GATEWAY"
echo "========================================================================"
echo "  [+] Cổng dịch vụ : 8001"
echo "  [+] File PIN : ${PIN_FILE} (được bảo vệ mode 600)"
echo "  [+] Giao diện URL : http://$(hostname -I | awk '{print $1}'):8001"
echo "  [!] Lưu ý an toàn : Robot khởi động ở trạng thái STOPPED."
echo "========================================================================"

exec python3 -m uvicorn mobile_teleop.server:create_app \
    --factory \
    --host "${AGV_MOBILE_HOST:-0.0.0.0}" \
    --port 8001 \
    --log-level info
