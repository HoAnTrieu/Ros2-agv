"""
Configuration and PIN management for AGV Mobile Teleop.
"""

import os
import secrets
import stat
from dataclasses import dataclass
from typing import Optional


@dataclass
class MobileTeleopConfig:
    host: str = "0.0.0.0"
    port: int = 8001
    pin: Optional[str] = None
    pin_file_path: Optional[str] = None
    controller_profiles_path: Optional[str] = None
    maps_directory: str = os.path.join(os.path.expanduser('~'), 'ros2_ws', 'maps')
    maps_backup_directory: str = os.path.join(os.path.expanduser('~'), 'maps')
    session_cookie_name: str = "agv_session"
    audio_dir: str = "/tmp/agv_audio"
    dry_run: bool = False
    max_speed_linear: float = 0.30      # m/s planar command safety bound
    max_speed_angular: float = 0.45     # rad/s
    lease_timeout_s: float = 1.0        # lease expiry
    cmd_timeout_s: float = 0.25         # velocity command freshness watchdog
    publish_rate_hz: float = 25.0       # velocity command output rate
    max_audio_duration_s: int = 120     # maximum ALSA recording duration
    max_audio_files: int = 10           # bounded storage limit


def get_default_config_path() -> str:
    home = os.path.expanduser("~")
    return os.path.join(home, ".config", "agv-mobile")


def load_or_generate_pin(config_dir: Optional[str] = None) -> tuple[str, str]:
    """
    Loads PIN from ~/.config/agv-mobile/pin (or custom dir) with mode 600.
    If not exists, generates a random 6-digit PIN and persists it.
    Env var AGV_MOBILE_PIN overrides.
    """
    env_pin = os.environ.get("AGV_MOBILE_PIN")
    if env_pin and len(env_pin.strip()) > 0:
        return env_pin.strip(), "env:AGV_MOBILE_PIN"

    if config_dir is None:
        config_dir = get_default_config_path()

    os.makedirs(config_dir, exist_ok=True)
    pin_file = os.path.join(config_dir, "pin")

    if os.path.exists(pin_file):
        try:
            with open(pin_file, "r", encoding="utf-8") as f:
                pin = f.read().strip()
                if pin:
                    return pin, pin_file
        except Exception:
            pass

    # Generate random 6-digit PIN
    pin = f"{secrets.randbelow(900000) + 100000:06d}"
    try:
        # Create with mode 0600
        flags = os.O_WRONLY | os.O_CREAT | os.O_TRUNC
        mode = stat.S_IRUSR | stat.S_IWUSR  # 0600
        fd = os.open(pin_file, flags, mode)
        with open(fd, "w", encoding="utf-8") as f:
            f.write(pin + "\n")
        # Ensure mode 600 if OS supports chmod
        try:
            os.chmod(pin_file, stat.S_IRUSR | stat.S_IWUSR)
        except Exception:
            pass
    except Exception as e:
        print(f"[MobileTeleop] Warning: Could not write PIN to {pin_file}: {e}")

    return pin, pin_file
