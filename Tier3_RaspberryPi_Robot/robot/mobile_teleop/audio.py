"""
Safe ALSA WAV Audio Recorder for Robot Microphone (CameraB409241).
Features:
- Cached hardware discovery (5s TTL) to prevent repeated subprocess calls during 250ms polling.
- Specific matching for CameraB409241 / USB Camera audio, rejecting generic audio cards.
- Collision-free unique filenames with timestamp_ns and random token in private directory.
- Natural reaping of arecord reaching max duration (120s) with stderr drain to avoid PIPE deadlock.
- Validates WAV header and format with standard library wave reader.
- Strict download fallback: excludes active _current_file from download and prunes invalid WAVs.
- Safe termination: SIGINT first -> SIGTERM -> SIGKILL fallback.
- Bounded stderr capture (max 2KB) and pruning of partial/excess recording files.
"""

import glob
import os
import re
import secrets
import shutil
import signal
import subprocess
import threading
import time
import wave
from typing import Any, Dict, Optional, Tuple


_cached_device: Optional[str] = None
_cache_time: float = 0.0
_CACHE_TTL_S = 5.0
_cache_lock = threading.Lock()


def is_valid_wav_file(filepath: str) -> bool:
    """Validates that file exists, size > 44 bytes, and can be read by wave module."""
    if not filepath or not os.path.exists(filepath):
        return False
    try:
        if os.path.getsize(filepath) <= 44:
            return False
        with wave.open(filepath, "rb") as wf:
            channels = wf.getnchannels()
            framerate = wf.getframerate()
            frames = wf.getnframes()
            return channels > 0 and framerate > 0 and frames >= 0
    except Exception:
        return False


def detect_camera_microphone_alsa(force_refresh: bool = False) -> Optional[str]:
    """
    Identifies ALSA card for USB Camera (CameraB409241 or similar).
    Uses 5-second TTL cache to avoid spawning `arecord -l` on every UI status poll.
    """
    global _cached_device, _cache_time
    with _cache_lock:
        now = time.monotonic()
        if not force_refresh and _cached_device is not None and (now - _cache_time < _CACHE_TTL_S):
            return _cached_device

        if not shutil.which("arecord"):
            _cached_device = None
            _cache_time = now
            return None

        # Check /proc/asound/cards first (fast file read, no subprocess)
        if os.path.exists("/proc/asound/cards"):
            try:
                with open("/proc/asound/cards", "r", encoding="utf-8") as f:
                    content = f.read()
                    for line in content.splitlines():
                        m = re.search(r"^\s*(\d+)\s*\[.*?(?:CameraB409241|USB Camera)", line, re.IGNORECASE)
                        if m:
                            card = m.group(1)
                            _cached_device = f"plughw:{card},0"
                            _cache_time = now
                            return _cached_device
            except Exception:
                pass

        try:
            out = subprocess.run(["arecord", "-l"], capture_output=True, text=True, timeout=2).stdout
            for line in out.splitlines():
                # Specific match for camera microphone only
                m = re.search(r"card\s+(\d+):.*?(?:CameraB409241|USB Camera-B4\.09\.24\.1).*?device\s+(\d+)", line, re.IGNORECASE)
                if m:
                    card, dev = m.group(1), m.group(2)
                    _cached_device = f"plughw:{card},{dev}"
                    _cache_time = now
                    return _cached_device
        except Exception:
            pass

        # Fallback to direct device node if present
        if os.path.exists("/dev/snd/pcmC3D0c") or os.path.exists("/proc/asound/CameraB409241"):
            _cached_device = "plughw:CameraB409241,0"
            _cache_time = now
            return _cached_device

        _cached_device = None
        _cache_time = now
        return None


class AudioRecorder:
    def __init__(
        self,
        audio_dir: str = "/tmp/agv_audio",
        max_duration_s: int = 120,
        max_files: int = 10,
    ):
        self.audio_dir = audio_dir
        self.max_duration_s = max_duration_s
        self.max_files = max_files

        os.makedirs(self.audio_dir, mode=0o700, exist_ok=True)
        self._lock = threading.Lock()
        self._proc: Optional[subprocess.Popen] = None
        self._current_file: Optional[str] = None
        self._start_time: float = 0.0
        self._latest_recording_file: Optional[str] = None
        self._error: Optional[str] = None
        self._stderr_buffer: list[str] = []

    def _reap_proc_locked(self) -> None:
        """Checks if active recording subprocess finished (e.g. natural 120s timeout)."""
        if self._proc is not None:
            ret = self._proc.poll()
            if ret is not None:
                # Process ended naturally
                stderr_output = ""
                try:
                    if self._proc.stderr:
                        # Read bounded stderr (max 2KB)
                        err_bytes = self._proc.stderr.read(2048)
                        if err_bytes:
                            stderr_output = err_bytes.decode("utf-8", errors="replace").strip()
                        self._proc.stderr.close()
                except Exception:
                    pass

                valid = False
                if ret == 0 and self._current_file and is_valid_wav_file(self._current_file):
                    self._latest_recording_file = self._current_file
                    valid = True

                if not valid and self._current_file and os.path.exists(self._current_file):
                    # Remove corrupt or unreadable WAV
                    try:
                        os.remove(self._current_file)
                    except Exception:
                        pass
                    if ret != 0:
                        self._error = stderr_output or f"arecord exited with error code {ret}"

                self._proc = None
                self._current_file = None

    def get_status(self) -> Dict[str, Any]:
        with self._lock:
            self._reap_proc_locked()

            is_recording = self._proc is not None
            now = time.monotonic()
            duration_s = round(now - self._start_time, 1) if is_recording else 0.0

            # Discovery uses cached device
            alsa_dev = detect_camera_microphone_alsa()
            has_arecord = shutil.which("arecord") is not None
            available = has_arecord and (alsa_dev is not None)

            latest = self._get_latest_recording_locked()
            download_available = latest is not None

            return {
                "available": bool(available),
                "recording": bool(is_recording),
                "duration_s": duration_s,
                "download_available": bool(download_available),
                "error": self._error,
            }

    def start_recording(self, device_override: Optional[str] = None) -> Tuple[bool, Optional[str]]:
        with self._lock:
            self._reap_proc_locked()
            if self._proc is not None:
                return False, "Already recording"

            self._error = None
            device = device_override or detect_camera_microphone_alsa(force_refresh=True)
            if not device:
                self._error = "Camera microphone CameraB409241 not detected"
                return False, self._error

            if not shutil.which("arecord"):
                self._error = "arecord binary not found"
                return False, self._error

            self._prune_recordings_locked()

            # Unique filename using nanosecond timestamp and random token
            ns = time.time_ns()
            rnd = secrets.token_hex(4)
            filename = f"robot_mic_{ns}_{rnd}.wav"
            filepath = os.path.join(self.audio_dir, filename)

            cmd = [
                "arecord",
                "-D", device,
                "-f", "cd",       # 16-bit 44100Hz stereo
                "-t", "wav",
                "-d", str(self.max_duration_s),
                filepath,
            ]

            try:
                # Run subprocess with bounded stderr pipe
                self._proc = subprocess.Popen(
                    cmd,
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.PIPE,
                )
                self._current_file = filepath
                self._start_time = time.monotonic()
                return True, None
            except Exception as e:
                self._error = str(e)
                self._proc = None
                self._current_file = None
                return False, self._error

    def stop_recording(self) -> Tuple[bool, Optional[str]]:
        with self._lock:
            if self._proc is None:
                return True, None

            proc = self._proc
            file_to_finalize = self._current_file

            # Send SIGINT first so arecord can gracefully write the WAV file size header
            try:
                if hasattr(signal, "SIGINT"):
                    proc.send_signal(signal.SIGINT)
                else:
                    proc.terminate()
            except Exception:
                try:
                    proc.terminate()
                except Exception:
                    pass

            try:
                proc.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                try:
                    proc.kill()
                    proc.wait(timeout=1.0)
                except Exception:
                    pass

            # Read bounded stderr
            stderr_msg = ""
            try:
                if proc.stderr:
                    err_bytes = proc.stderr.read(2048)
                    if err_bytes:
                        stderr_msg = err_bytes.decode("utf-8", errors="replace").strip()
                    proc.stderr.close()
            except Exception:
                pass

            if file_to_finalize and os.path.exists(file_to_finalize):
                if is_valid_wav_file(file_to_finalize):
                    self._latest_recording_file = file_to_finalize
                else:
                    try:
                        os.remove(file_to_finalize)
                    except Exception:
                        pass
                    if stderr_msg:
                        self._error = stderr_msg

            self._proc = None
            self._current_file = None
            return True, None

    def _get_latest_recording_locked(self) -> Optional[str]:
        """Internal helper: returns latest valid finalized wav path, excluding active _current_file."""
        if self._latest_recording_file and os.path.exists(self._latest_recording_file):
            if is_valid_wav_file(self._latest_recording_file):
                return self._latest_recording_file

        # Fallback: scan audio_dir for newest valid finalized WAV
        wavs = sorted(glob.glob(os.path.join(self.audio_dir, "robot_mic_*.wav")), key=os.path.getmtime, reverse=True)
        for wav in wavs:
            # Strictly exclude active in-flight recording file
            if self._current_file and os.path.abspath(wav) == os.path.abspath(self._current_file):
                continue
            if is_valid_wav_file(wav):
                self._latest_recording_file = wav
                return wav
        return None

    def get_latest_recording_path(self) -> Optional[str]:
        with self._lock:
            self._reap_proc_locked()
            return self._get_latest_recording_locked()

    def _prune_recordings_locked(self) -> None:
        try:
            # Clean up partial / invalid files first (excluding current file being recorded)
            for f in glob.glob(os.path.join(self.audio_dir, "robot_mic_*.wav")):
                if f != self._current_file and os.path.exists(f) and not is_valid_wav_file(f):
                    try:
                        os.remove(f)
                    except Exception:
                        pass

            wavs = sorted(glob.glob(os.path.join(self.audio_dir, "robot_mic_*.wav")), key=os.path.getmtime)
            while len(wavs) >= self.max_files:
                oldest = wavs.pop(0)
                if oldest != self._current_file:
                    try:
                        os.remove(oldest)
                    except Exception:
                        pass
        except Exception:
            pass
