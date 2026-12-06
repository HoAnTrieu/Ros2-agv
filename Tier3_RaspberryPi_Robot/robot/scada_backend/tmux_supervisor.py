"""
TMUX Supervisor for AGV Mecanum Web SCADA on Raspberry Pi 4.
Manages isolated background tmux sessions for ROS 2 Stacks:
1. 'agv_mapping': SLAM Mapping (slam_toolbox + RPLiDAR C1 + ESP32 Base + Teleop Gamepad)
2. 'agv_nav2': Autonomous Navigation (Nav2 + AMCL + Costmaps)
3. 'agv_teleop': Dedicated Manual Teleop (ESP32 Base + DualShock 4 / Xbox Gamepad)

Features:
- Runs headless in background via tmux daemon.
- Zero risk to FastAPI SCADA server.
- Engineers can SSH into Pi 4 anytime and attach via 'tmux a -t <session>'.
- Real-time terminal log capture via 'tmux capture-pane -p -t <session>'.
"""

import glob
import os
import re
import shutil
import subprocess
import threading
import time
from typing import Any, Dict, List, Optional

ROS_ENV = (
    "source /opt/ros/humble/setup.bash && "
    "source $HOME/ros2_ws/install/setup.bash && "
    "export ROS_DOMAIN_ID=42 && "
    "export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp"
)


def sanitize_floor_name(value: str) -> str:
    """Restrict a floor profile name to a safe shell/tmux token."""
    value = (value or "").strip()
    return value if re.fullmatch(r"[\w][\w-]{0,63}", value, flags=re.UNICODE) else "san_moi"


def sanitize_map_arg(value: str) -> str:
    """Restrict a map name to characters that are inert in tmux send-keys."""
    value = (value or "").strip()
    return value if re.fullmatch(r"[\w][\w .\-]{0,119}", value, flags=re.UNICODE) else ""


def default_maps_dir() -> str:
    return os.environ.get("AGV_MAP_DIR", os.path.expanduser("~/ros2_ws/maps"))


class TmuxSupervisor:
    _instance: Optional["TmuxSupervisor"] = None
    _lock = threading.Lock()

    def __init__(self):
        self.active_session: Optional[str] = None
        self._check_tmux_availability()

    @classmethod
    def get_instance(cls) -> "TmuxSupervisor":
        with cls._lock:
            if cls._instance is None:
                cls._instance = TmuxSupervisor()
            return cls._instance

    def _check_tmux_availability(self) -> bool:
        return shutil.which("tmux") is not None

    def list_sessions(self) -> List[Dict[str, Any]]:
        """Lists active tmux sessions on the system."""
        if not self._check_tmux_availability():
            return []

        sessions = []
        try:
            res = subprocess.run(
                ["tmux", "list-sessions", "-F", "#{session_name}|#{session_windows}|#{session_created}"],
                capture_output=True,
                text=True,
                timeout=3
            )
            if res.returncode == 0:
                for line in res.stdout.strip().split("\n"):
                    if not line:
                        continue
                    parts = line.split("|")
                    if len(parts) >= 2:
                        sessions.append({
                            "name": parts[0],
                            "windows": parts[1],
                            "created": parts[2] if len(parts) > 2 else "",
                            "is_agv_stack": parts[0] in ("agv_mapping", "agv_nav2", "agv_teleop", "agv_base")
                        })
        except Exception:
            pass
        return sessions

    def kill_session(self, session_name: str) -> bool:
        """Kills a specific tmux session and cleans up child processes."""
        try:
            subprocess.run(["tmux", "kill-session", "-t", session_name], capture_output=True, timeout=3)
            # Cleanup common ROS 2 children if killing main stack
            if any(k in session_name for k in ["nav2", "mapping", "slam", "teleop", "calib", "ekf"]):
                for proc in ["slam_toolbox", "nav2_", "mecanum_base_node", "sllidar_node", "teleop_gamepad", "ekf_node", "robot_state_publisher", "auto_floor_calib"]:
                    subprocess.run(["pkill", "-9", "-f", proc], capture_output=True, timeout=2)
            if self.active_session == session_name:
                self.active_session = None
            return True
        except Exception:
            return False

    def kill_all_agv_sessions(self) -> None:
        """Stops all AGV background ROS 2 stacks cleanly."""
        for s in ["agv_mapping", "agv_slam", "agv_nav2", "agv_teleop", "agv_base", "agv_calib", "agv_ekf_tune"]:
            self.kill_session(s)
        time.sleep(1.0)

    def start_slam_mapping(self) -> Dict[str, Any]:
        """Launches SLAM Mapping Stack in background tmux session 'agv_mapping'."""
        self.kill_all_agv_sessions()

        session = "agv_mapping"
        cmd = f"tmux new-session -d -s '{session}' -n 'SLAM_Teleop'"
        subprocess.run(cmd, shell=True, capture_output=True, timeout=5)

        # Pane 0: SLAM Stack
        cmd_slam = f"tmux send-keys -t '{session}:0.0' '{ROS_ENV} && clear && echo \"=== [PANE 1: SLAM MAPPING STACK] ===\" && ros2 launch mecanum_base agv_slam.launch.py' C-m"
        subprocess.run(cmd_slam, shell=True, capture_output=True, timeout=5)

        # Split window for Pane 1: Teleop Gamepad
        subprocess.run(f"tmux split-window -v -p 40 -t '{session}:0'", shell=True, capture_output=True, timeout=5)
        cmd_teleop = f"tmux send-keys -t '{session}:0.1' '{ROS_ENV} && clear && echo \"=== [PANE 2: TELEOP GAMEPAD CONTROLLER] ===\" && sleep 2 && ros2 run mecanum_base teleop_gamepad' C-m"
        subprocess.run(cmd_teleop, shell=True, capture_output=True, timeout=5)

        self.active_session = session
        return {
            "success": True,
            "session": session,
            "message": "Đã khởi chạy SLAM Mapping + Teleop Gamepad trong tmux session 'agv_mapping'.",
            "attach_cmd": f"tmux attach -t {session}",
        }

    def start_nav2(self, map_file: Optional[str] = None) -> Dict[str, Any]:
        """Launches Nav2 Stack in background tmux session 'agv_nav2'."""
        self.kill_all_agv_sessions()

        maps_dir = default_maps_dir()
        safe_map = sanitize_map_arg(map_file or "")
        if safe_map:
            target_map = os.path.join(maps_dir, safe_map)
            if not target_map.endswith(".yaml"):
                target_map += ".yaml"
        else:
            candidates = sorted(glob.glob(os.path.join(maps_dir, "*.yaml")))
            target_map = candidates[0] if candidates else os.path.join(maps_dir, "map.yaml")

        session = "agv_nav2"
        cmd = f"tmux new-session -d -s '{session}' -n 'Nav2'"
        subprocess.run(cmd, shell=True, capture_output=True, timeout=5)

        # Pane 0: Nav2 Stack
        cmd_nav2 = f"tmux send-keys -t '{session}:0.0' '{ROS_ENV} && clear && echo \"=== [PANE 1: NAV2 AUTONOMOUS NAVIGATION] ===\" && echo \"[+] Bản đồ: {target_map}\" && ros2 launch mecanum_base agv_nav2.launch.py map:=\"{target_map}\"' C-m"
        subprocess.run(cmd_nav2, shell=True, capture_output=True, timeout=5)

        self.active_session = session
        return {
            "success": True,
            "session": session,
            "map": target_map,
            "message": f"Đã khởi chạy Nav2 Navigation với map [{os.path.basename(target_map)}] trong tmux session 'agv_nav2'.",
            "attach_cmd": f"tmux attach -t {session}",
        }

    def start_teleop_manual(self) -> Dict[str, Any]:
        """Launches dedicated Base Motor Driver + Gamepad in tmux session 'agv_teleop'."""
        self.kill_all_agv_sessions()

        session = "agv_teleop"
        cmd = f"tmux new-session -d -s '{session}' -n 'Manual_Base'"
        subprocess.run(cmd, shell=True, capture_output=True, timeout=5)

        # Pane 0: ESP32 Mecanum Base Node + EKF
        cmd_base = f"tmux send-keys -t '{session}:0.0' '{ROS_ENV} && clear && echo \"=== [PANE 1: ESP32 MECANUM BASE DRIVER] ===\" && ros2 launch mecanum_base agv_base.launch.py' C-m"
        subprocess.run(cmd_base, shell=True, capture_output=True, timeout=5)

        # Split window for Pane 1: Teleop Gamepad
        subprocess.run(f"tmux split-window -v -p 45 -t '{session}:0'", shell=True, capture_output=True, timeout=5)
        cmd_pad = f"tmux send-keys -t '{session}:0.1' '{ROS_ENV} && clear && echo \"=== [PANE 2: DUALSHOCK 4 TELEOP] ===\" && sleep 2 && ros2 run mecanum_base teleop_gamepad' C-m"
        subprocess.run(cmd_pad, shell=True, capture_output=True, timeout=5)

        self.active_session = session
        return {
            "success": True,
            "session": session,
            "message": "Đã khởi chạy Robot Base Driver + Teleop Gamepad trong tmux session 'agv_teleop'. Bạn có thể gạt cần lái ngay!",
            "attach_cmd": f"tmux attach -t {session}",
        }

    def start_auto_floor_calib(self, floor_name: str = "san_moi") -> Dict[str, Any]:
        """Launches Auto Floor Calibrator script in background tmux session 'agv_calib'."""
        floor_name = sanitize_floor_name(floor_name)
        self.kill_all_agv_sessions()

        session = "agv_calib"
        cmd = f"tmux new-session -d -s '{session}' -n 'Auto_Floor_Calib'"
        subprocess.run(cmd, shell=True, capture_output=True, timeout=5)

        calib_cmd = f"tmux send-keys -t '{session}:0.0' '{ROS_ENV} && clear && echo \"=== [AUTO FLOOR CALIBRATOR: {floor_name}] ===\" && bash $HOME/robot/auto_floor_calib.sh {floor_name}' C-m"
        subprocess.run(calib_cmd, shell=True, capture_output=True, timeout=5)

        self.active_session = session
        return {
            "success": True,
            "session": session,
            "message": f"Đã khởi chạy Auto Floor Calibrator cho sàn [{floor_name}] trong tmux session 'agv_calib'. Xe sẽ tự động tiến/lùi và dạt ngang để đo hệ số trượt!",
            "attach_cmd": f"tmux attach -t {session}",
        }

    def start_network_ekf_tune(self) -> Dict[str, Any]:
        """Launches Network Latency & EKF Offset Tuner in background tmux session 'agv_ekf_tune'."""
        self.kill_all_agv_sessions()

        session = "agv_ekf_tune"
        cmd = f"tmux new-session -d -s '{session}' -n 'EKF_Tuning'"
        subprocess.run(cmd, shell=True, capture_output=True, timeout=5)

        tune_cmd = f"tmux send-keys -t '{session}:0.0' '{ROS_ENV} && clear && echo \"=== [NETWORK & EKF AUTO TUNER] ===\" && bash $HOME/robot/tune_network_ekf.sh' C-m"
        subprocess.run(tune_cmd, shell=True, capture_output=True, timeout=5)

        self.active_session = session
        return {
            "success": True,
            "session": session,
            "message": "Đã khởi chạy Công cụ đo độ trễ mạng & Auto Calibrate EKF trong tmux session 'agv_ekf_tune'.",
            "attach_cmd": f"tmux attach -t {session}",
        }


    def get_session_logs(self, session_name: Optional[str] = None, lines: int = 60) -> str:
        """Captures real-time terminal output from a tmux pane."""
        target = session_name or self.active_session
        if not target:
            active = self.list_sessions()
            if active:
                target = active[0]["name"]
            else:
                return "Chưa có tiến trình ROS 2 nào đang chạy trong tmux."

        try:
            # Capture pane 0
            p0 = subprocess.run(
                ["tmux", "capture-pane", "-p", "-t", f"{target}:0.0", "-S", f"-{lines}"],
                capture_output=True,
                text=True,
                timeout=3
            ).stdout

            # Check if pane 1 exists
            p1 = subprocess.run(
                ["tmux", "capture-pane", "-p", "-t", f"{target}:0.1", "-S", f"-{lines}"],
                capture_output=True,
                text=True,
                timeout=3
            ).stdout

            output = []
            output.append(f"================ [TMUX SESSION: {target} | PANE 0: STACK] ================")
            output.append(p0.strip() or "(Chưa có output)")
            if p1 and p1.strip():
                output.append(f"\n================ [TMUX SESSION: {target} | PANE 1: TELEOP] ================")
                output.append(p1.strip())

            return "\n".join(output)
        except Exception as e:
            return f"Lỗi đọc log tmux: {str(e)}"
