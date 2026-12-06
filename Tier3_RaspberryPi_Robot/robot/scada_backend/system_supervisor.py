"""
System Supervisor for AGV Mecanum Web SCADA.
Safely supervises background ROS 2 launch processes (SLAM, Nav2, Floor Calibrator)
without terminating the SCADA server daemon.
"""

import collections
import os
import subprocess
import threading
from typing import Any, Dict, List, Optional


class SystemSupervisor:
    _instance: Optional["SystemSupervisor"] = None
    _lock = threading.Lock()

    def __init__(self):
        self.current_service = "IDLE"  # IDLE, MAPPING, NAV2, CALIBRATION
        self.active_process: Optional[subprocess.Popen] = None
        self.log_buffer = collections.deque(maxlen=200)
        self.my_pid = os.getpid()

    @classmethod
    def get_instance(cls) -> "SystemSupervisor":
        with cls._lock:
            if cls._instance is None:
                cls._instance = SystemSupervisor()
            return cls._instance

    def get_status(self) -> Dict[str, Any]:
        is_running = self.active_process is not None and self.active_process.poll() is None
        if not is_running:
            self.current_service = "IDLE"
        return {
            "current_service": self.current_service,
            "is_running": is_running,
            "pid": self.active_process.pid if is_running and self.active_process else None,
            "recent_logs": list(self.log_buffer)[-20:],
        }

    def append_log(self, text: str) -> None:
        self.log_buffer.append(text.strip())

    def stop_current_service(self) -> bool:
        with self._lock:
            if self.active_process and self.active_process.poll() is None:
                self.append_log(f"Stopping service {self.current_service} (PID: {self.active_process.pid})...")
                try:
                    self.active_process.terminate()
                    self.active_process.wait(timeout=3)
                except Exception:
                    try:
                        self.active_process.kill()
                    except Exception:
                        pass
                self.active_process = None
                self.current_service = "IDLE"
                self.append_log("Service stopped successfully.")
                return True
            self.current_service = "IDLE"
            return True

    def run_script_safely(self, service_name: str, cmd: List[str]) -> bool:
        """Executes a bash or python command while protecting the SCADA Server process."""
        self.stop_current_service()
        with self._lock:
            self.append_log(f"Starting {service_name}: {' '.join(cmd)}")
            try:
                # Use environment that inherits current system
                env = os.environ.copy()
                env["SCADA_PID"] = str(self.my_pid)

                # Start process
                proc = subprocess.Popen(
                    cmd,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT,
                    text=True,
                    bufsize=1,
                    env=env
                )
                self.active_process = proc
                self.current_service = service_name

                # Start log collector thread
                def log_reader(p: subprocess.Popen):
                    if p.stdout:
                        for line in iter(p.stdout.readline, ''):
                            if line:
                                self.append_log(line)
                        p.stdout.close()

                t = threading.Thread(target=log_reader, args=(proc,), daemon=True)
                t.start()
                return True
            except Exception as e:
                self.append_log(f"Error starting {service_name}: {str(e)}")
                self.current_service = "IDLE"
                return False
