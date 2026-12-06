"""
Process manager for Mobile Teleop stack.
Supports switching between 'manual' (agv_base.launch.py) and 'mapping' (agv_slam.launch.py).
Refuses launch if unmanaged external base/teleop is running; resets stop latches and readiness during transitions.
Monitors managed session health with bounded/cached checks and direct-process tmux sessions.
"""

import os
import shutil
import subprocess
import threading
import time
from typing import List, Optional, Set, Tuple


class ProcessManager:
    SESSION_NAME = "agv_mobile"

    def __init__(self, dry_run: bool = False, cache_ttl_s: float = 0.5):
        self.dry_run = dry_run
        self._cache_ttl_s = cache_ttl_s
        self._lock = threading.Lock()
        self._current_mode = "idle"
        self._last_error: Optional[str] = None

        # Bounded cache for session health
        self._cached_alive: bool = False
        self._cached_alive_time: float = 0.0

        # Dry-run test hooks
        self._dry_run_alive: bool = False
        self._mock_competing: Optional[str] = None

    def set_dry_run_alive(self, alive: bool) -> None:
        """Test hook: simulates managed process alive/dead in dry_run mode."""
        with self._lock:
            self._dry_run_alive = alive
            self._cached_alive = alive
            self._cached_alive_time = time.monotonic()

    def set_mock_competing(self, details: Optional[str]) -> None:
        """Test hook: simulates competing processes detected in dry_run mode."""
        with self._lock:
            self._mock_competing = details

    def is_managed_session_alive(self) -> bool:
        """
        Cheap bounded/cached callable to check if the managed session/process is alive.
        Caches results within cache_ttl_s (default 0.5s) to avoid subprocess thrashing.
        Inspects tmux has-session, #{pane_dead}, and pane process membership.
        """
        now = time.monotonic()
        with self._lock:
            if self.dry_run:
                return self._dry_run_alive and (self._current_mode in ("manual", "mapping"))

            if self._current_mode == "idle":
                return False

            if (now - self._cached_alive_time) < self._cache_ttl_s:
                return self._cached_alive

        alive = False
        try:
            if shutil.which("tmux"):
                # 1. Inspect session existence
                res_sess = subprocess.run(
                    ["tmux", "has-session", "-t", self.SESSION_NAME],
                    capture_output=True,
                    timeout=2.0,
                )
                if res_sess.returncode == 0:
                    # 2. Inspect pane_dead (dead if '1')
                    res_dead = subprocess.run(
                        ["tmux", "display-message", "-p", "-t", self.SESSION_NAME, "#{pane_dead}"],
                        capture_output=True,
                        text=True,
                        timeout=2.0,
                    )
                    pane_dead = res_dead.stdout.strip() if res_dead.returncode == 0 else "1"
                    if pane_dead != "1":
                        # 3. Inspect pane PID membership
                        res_pid = subprocess.run(
                            ["tmux", "list-panes", "-t", self.SESSION_NAME, "-F", "#{pane_pid}"],
                            capture_output=True,
                            text=True,
                            timeout=2.0,
                        )
                        if res_pid.returncode == 0 and res_pid.stdout.strip():
                            alive = True
        except Exception:
            alive = False  # Fail closed on inspection exception

        with self._lock:
            self._cached_alive = alive
            self._cached_alive_time = time.monotonic()
            return self._cached_alive

    @staticmethod
    def _is_descendant_of_any(child_pid: str, root_pids: Set[str]) -> bool:
        """
        Walks process ancestry up to PID 1.
        Returns True if child_pid itself or any ancestor is in root_pids.
        Unknown or unverified ancestry returns False (fail-closed).
        """
        curr = str(child_pid).strip()
        visited: Set[str] = set()
        while curr and curr not in ("0", "1") and curr not in visited:
            if curr in root_pids:
                return True
            visited.add(curr)
            parent: Optional[str] = None
            stat_path = f"/proc/{curr}/stat"
            if os.path.exists(stat_path):
                try:
                    with open(stat_path, "r") as f:
                        stat = f.read()
                    parent = stat.rsplit(")", 1)[1].split()[1]
                except Exception:
                    parent = None
            if not parent:
                try:
                    ps_res = subprocess.run(["ps", "-o", "ppid=", "-p", curr], capture_output=True, text=True, timeout=2.0)
                    if ps_res.returncode == 0 and ps_res.stdout.strip():
                        parent = ps_res.stdout.strip()
                except Exception:
                    parent = None
            if not parent or parent.strip() == curr:
                break
            curr = parent.strip()

        return curr in root_pids

    def check_competing_sources(self) -> Tuple[bool, Optional[str]]:
        """
        Detects if competing publishers (gamepad, nav2, unmanaged base) are running.
        Unknown or unmanaged base processes are strictly refused (fail-closed).
        Returns (has_competing: bool, details: Optional[str]).
        """
        with self._lock:
            if self.dry_run:
                if self._mock_competing:
                    return True, self._mock_competing
                return False, None
            current_mode = self._current_mode

        competing_patterns = [
            ("teleop_gamepad", "Physical gamepad teleop"),
            ("teleop_gamepad_node", "Physical gamepad teleop node"),
            ("teleop_twist_keyboard", "Keyboard teleop"),
            ("agv_nav2.launch.py", "Nav2 navigation stack"),
            ("nav2_container", "Nav2 container"),
        ]

        detected: List[str] = []
        if shutil.which("pgrep"):
            for pat, desc in competing_patterns:
                try:
                    res = subprocess.run(["pgrep", "-f", pat], capture_output=True, text=True, timeout=2.0)
                    if res.returncode == 0 and res.stdout.strip():
                        detected.append(desc)
                except Exception as e:
                    detected.append(f"{desc} inspection failed (fail closed: {e})")

        # Check for unmanaged base driver or launch processes
        base_patterns = [
            ("mecanum_base_node", "Mecanum base driver node"),
            ("agv_base.launch.py", "agv_base launch"),
            ("agv_slam.launch.py", "agv_slam launch"),
        ]

        if shutil.which("pgrep"):
            for bpat, bdesc in base_patterns:
                try:
                    res = subprocess.run(["pgrep", "-f", bpat], capture_output=True, text=True, timeout=2.0)
                    if res.returncode == 0 and res.stdout.strip():
                        pids = [p.strip() for p in res.stdout.strip().split() if p.strip()]
                        if not pids:
                            continue

                        tmux_available = bool(shutil.which("tmux"))
                        session_exists = False
                        pane_pids: Set[str] = set()

                        if tmux_available:
                            try:
                                t_chk = subprocess.run(["tmux", "has-session", "-t", self.SESSION_NAME], capture_output=True, timeout=2.0)
                                if t_chk.returncode == 0:
                                    session_exists = True
                                    p_chk = subprocess.run(
                                        ["tmux", "list-panes", "-t", self.SESSION_NAME, "-F", "#{pane_pid}"],
                                        capture_output=True,
                                        text=True,
                                        timeout=2.0,
                                    )
                                    if p_chk.returncode == 0 and p_chk.stdout.strip():
                                        pane_pids = set(p_chk.stdout.strip().split())
                            except Exception:
                                pass

                        # If idle, or session missing, or pane_pids empty: ANY running base is unmanaged!
                        if current_mode == "idle" or not session_exists or not pane_pids:
                            detected.append(f"Unmanaged external base process running: {bdesc} (PIDs: {', '.join(pids)})")
                        else:
                            # Unknown unmanaged base must refuse: verify ancestry under managed pane
                            for pid in pids:
                                if not self._is_descendant_of_any(pid, pane_pids):
                                    detected.append(f"Unmanaged base process running outside managed session: {bdesc} (PID: {pid})")
                                    break
                except Exception as e:
                    # Fail closed on any base inspection error
                    detected.append(f"Failed checking base process {bdesc} (fail closed: {e})")

        if detected:
            return True, f"Competing processes detected: {', '.join(detected)}"
        return False, None

    def get_current_mode(self) -> str:
        with self._lock:
            return self._current_mode

    def switch_mode(self, target_mode: str) -> Tuple[bool, Optional[str]]:
        """
        Target mode: 'manual' | 'mapping' | 'idle'.
        Fails closed if competing sources exist or if unknown unmanaged base is running.
        Launches tmux via direct bash -lc command so session disappears immediately on process exit.
        """
        if target_mode not in ("manual", "mapping", "idle"):
            return False, f"Unknown mode '{target_mode}'. Allowed: manual, mapping, idle"

        has_competing, details = self.check_competing_sources()
        if has_competing:
            return False, f"Refusing mode launch: {details}."

        with self._lock:
            if self.dry_run:
                self._current_mode = target_mode
                self._dry_run_alive = (target_mode in ("manual", "mapping"))
                self._cached_alive = self._dry_run_alive
                self._cached_alive_time = time.monotonic()
                return True, None

            # Kill existing mobile session cleanly
            if shutil.which("tmux"):
                try:
                    subprocess.run(["tmux", "kill-session", "-t", "=" + self.SESSION_NAME], capture_output=True, timeout=2.0)
                except Exception:
                    pass

            self._cached_alive_time = 0.0

            if target_mode == "idle":
                self._current_mode = "idle"
                self._cached_alive = False
                self._cached_alive_time = time.monotonic()
                return True, None

            ros_env = (
                "source /opt/ros/humble/setup.bash && "
                "source $HOME/ros2_ws/install/setup.bash && "
                "export ROS_DOMAIN_ID=42 && "
                "export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp"
            )
            if os.path.exists(os.path.expanduser("~/dds/cyclonedds.xml")):
                ros_env += " && export CYCLONEDDS_URI=file://$HOME/dds/cyclonedds.xml"

            launch_cmd = ""
            if target_mode == "manual":
                launch_cmd = "ros2 launch mecanum_base agv_base.launch.py"
            elif target_mode == "mapping":
                launch_cmd = "ros2 launch mecanum_base agv_slam.launch.py"

            if not shutil.which("tmux"):
                return False, "tmux is not installed or available"

            try:
                # Direct bash -lc fixed launch command:
                # Shell does not persist after crash; tmux session disappears automatically on process exit.
                full_cmd = f"{ros_env} && exec {launch_cmd}"
                subprocess.run(
                    [
                        "tmux", "new-session", "-d",
                        "-s", self.SESSION_NAME,
                        "-n", f"Mobile_{target_mode}",
                        "bash", "-lc", full_cmd,
                    ],
                    check=True,
                    capture_output=True,
                    timeout=5.0,
                )
                self._current_mode = target_mode
                self._cached_alive = True
                self._cached_alive_time = time.monotonic()
                return True, None
            except Exception as e:
                self._last_error = str(e)
                self._cached_alive = False
                self._cached_alive_time = time.monotonic()
                return False, f"Failed to launch {target_mode} via tmux: {e}"
