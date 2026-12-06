"""
Production Camera Streamer for AGV Mecanum Web SCADA (FastAPI + GStreamer / OpenCV).
Ported and perfected from ~/CAM-MIC-TEST/app.py on Raspberry Pi 4.

Key Architecture:
1. Auto-detects physical USB Camera (/dev/video0 or v4l2 device).
2. Hardware Resolution: Discrete 640x480 @ 15fps (native sensor mode of USB Camera-B4.09.24.1).
3. GStreamer Pipeline (gst-launch-1.0):
   v4l2src device=/dev/video0 ! video/x-raw,format=YUY2,width=640,height=480,framerate=15/1 !
   videoconvert ! jpegenc quality=80 ! multipartmux boundary=frame ! fdsink fd=1
4. Persistent daemon capture pump with asynchronous stderr draining (prevents pipe deadlock).
5. Zero-latency multi-client broadcast via threading.Condition.
6. Fail-safe: Always produces bright Cyber HUD frames if hardware camera is detached (never pitch black).
"""

import datetime
import os
import re
import shutil
import subprocess
import threading
import time
from collections import deque
from typing import Any, Dict, Generator, Optional
import cv2
import numpy as np

BOUNDARY = b"--frame\r\n"


def detect_camera_device() -> Optional[str]:
    """Detects primary USB camera on Linux via v4l2-ctl or devfs."""
    if shutil.which("v4l2-ctl"):
        try:
            out = subprocess.run(
                ["v4l2-ctl", "--list-devices"],
                capture_output=True,
                text=True,
                timeout=3,
            ).stdout
            for block in out.split("\n\n"):
                lines = [line.strip() for line in block.split("\n") if line.strip()]
                if not lines:
                    continue
                if "usb" in lines[0].lower() or "camera" in lines[0].lower():
                    m = re.search(r"/dev/video\d+", block)
                    if m:
                        return m.group(0)
        except Exception:
            pass

    for node in ["/dev/video0", "/dev/video1", "/dev/video2"]:
        if os.path.exists(node):
            return node

    return None


class CameraStreamer(threading.Thread):
    _instance: Optional["CameraStreamer"] = None
    _lock = threading.Lock()

    def __init__(
        self,
        device: Optional[str] = None,
        width: int = 640,
        height: int = 480,
        fps: int = 15,
        quality: int = 80,
    ):
        super().__init__(daemon=True, name="CameraCaptureWorker")
        self.device = device or detect_camera_device()
        self.width = width
        self.height = height
        self.fps = fps
        self.quality = quality

        self.ok = False
        self.error = "Đang khởi tạo camera..."
        self.measured_fps = 0.0
        self.frames_total = 0
        self.active_viewers = 0

        self._jpeg: Optional[bytes] = None
        self._seq = 0
        self._cond = threading.Condition()
        self._stop_event = threading.Event()
        self._proc: Optional[subprocess.Popen] = None
        self._cap: Optional[cv2.VideoCapture] = None

        # Pre-generate an immediate initial frame so client never sees black
        initial_frame = self._generate_synthetic_frame("ĐANG KẾT NỐI CAMERA PHẦN CỨNG...")
        _, buf = cv2.imencode(".jpg", initial_frame, [cv2.IMWRITE_JPEG_QUALITY, 80])
        self._jpeg = buf.tobytes()

        # Start persistent capture thread
        self.start()

    @classmethod
    def get_instance(cls) -> "CameraStreamer":
        with cls._lock:
            if cls._instance is None:
                cls._instance = CameraStreamer()
            return cls._instance

    def get_status(self) -> Dict[str, Any]:
        with self._cond:
            return {
                "ok": self.ok,
                "device": self.device,
                "resolution": f"{self.width}x{self.height}",
                "fps": round(self.measured_fps, 1),
                "total_frames": self.frames_total,
                "active_viewers": self.active_viewers,
                "error": self.error,
            }

    def _gst_cmd(self) -> list:
        caps = f"video/x-raw,format=YUY2,width={self.width},height={self.height},framerate={self.fps}/1"
        return [
            "gst-launch-1.0",
            "-q",
            "v4l2src",
            f"device={self.device}",
            "!",
            caps,
            "!",
            "videoconvert",
            "!",
            "jpegenc",
            f"quality={self.quality}",
            "!",
            "multipartmux",
            "boundary=frame",
            "!",
            "fdsink",
            "fd=1",
        ]

    def _generate_synthetic_frame(self, custom_msg: str = "") -> np.ndarray:
        """High-tech Cyber HUD frame. Guaranteed bright, vivid, and informative."""
        frame = np.zeros((self.height, self.width, 3), dtype=np.uint8)
        # Background gradient: Dark Cyber Navy
        for y in range(self.height):
            prog = y / self.height
            frame[y, :, 0] = int(18 + prog * 10)  # B
            frame[y, :, 1] = int(24 + prog * 12)  # G
            frame[y, :, 2] = int(36 + prog * 15)  # R

        # Cyan Grid
        for x in range(0, self.width, 40):
            cv2.line(frame, (x, 0), (x, self.height), (45, 55, 75), 1)
        for y in range(0, self.height, 40):
            cv2.line(frame, (0, y), (self.width, y), (45, 55, 75), 1)

        # Center Targeting Reticle
        cx, cy = self.width // 2, self.height // 2
        cv2.circle(frame, (cx, cy), 45, (0, 240, 255), 1)
        cv2.circle(frame, (cx, cy), 18, (0, 240, 255), 1)
        cv2.line(frame, (cx - 30, cy), (cx + 30, cy), (0, 240, 255), 1)
        cv2.line(frame, (cx, cy - 30), (cx, cy + 30), (0, 240, 255), 1)

        # Green Artificial Horizon Lines
        cv2.line(frame, (cx - 120, cy), (cx - 55, cy), (16, 185, 129), 2)
        cv2.line(frame, (cx + 55, cy), (cx + 120, cy), (16, 185, 129), 2)

        # Header HUD
        now_str = datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S")
        cv2.putText(
            frame,
            "AGV MECANUM - LIVE CAMERA HUD",
            (20, 32),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.65,
            (0, 240, 255),
            2,
        )
        cv2.putText(
            frame,
            f"DEVICE: {self.device or 'EMBEDDED_HUD'} | TIME: {now_str}",
            (20, 60),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.45,
            (200, 210, 230),
            1,
        )

        # Footer Status
        msg = custom_msg or ("CAMERA READY (640x480 @ 15FPS)" if self.ok else self.error)
        color = (16, 185, 129) if self.ok else (245, 158, 11)
        cv2.putText(
            frame,
            f"STATUS: {msg}",
            (20, self.height - 20),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.50,
            color,
            2,
        )
        return frame

    def _pump_gstreamer(self) -> bool:
        """Pumps JPEG frames from out-of-process GStreamer pipeline."""
        if not self.device or not os.path.exists(self.device):
            self.error = f"Không tìm thấy thiết bị camera ({self.device})"
            return False

        if not shutil.which("gst-launch-1.0"):
            self.error = "gst-launch-1.0 không có sẵn trên hệ thống"
            return False

        cmd = self._gst_cmd()
        try:
            proc = subprocess.Popen(
                cmd,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                bufsize=0,
            )
            self._proc = proc
        except Exception as e:
            self.error = f"Lỗi khởi chạy GStreamer: {e}"
            return False

        # Drain stderr asynchronously to avoid pipe buffer deadlocks
        def drain_stderr():
            try:
                for line in proc.stderr:
                    pass
            except Exception:
                pass

        threading.Thread(target=drain_stderr, daemon=True).start()

        buf = b""
        got = 0
        t0 = time.time()
        frames_win = 0

        while not self._stop_event.is_set() and proc.poll() is None:
            data = proc.stdout.read(65536)
            if not data:
                break
            buf += data
            while True:
                idx = buf.find(BOUNDARY)
                if idx < 0:
                    if len(buf) > len(BOUNDARY):
                        buf = buf[-len(BOUNDARY) :]
                    break
                if idx:
                    buf = buf[idx:]
                hend = buf.find(b"\r\n\r\n")
                if hend < 0:
                    break
                headers = buf[len(BOUNDARY) : hend]
                m = re.search(rb"Content-Length:\s*(\d+)", headers, re.I)
                if not m:
                    buf = buf[hend + 4 :]
                    continue
                clen = int(m.group(1))
                start = hend + 4
                if len(buf) < start + clen:
                    break
                jpeg = buf[start : start + clen]
                buf = buf[start + clen :]
                got += 1
                frames_win += 1

                with self._cond:
                    self._jpeg = jpeg
                    self._seq += 1
                    self.ok = True
                    self.error = ""
                    self._cond.notify_all()

                now = time.time()
                if now - t0 >= 1.0:
                    self.measured_fps = frames_win / (now - t0)
                    self.frames_total += got
                    t0, frames_win, got = now, 0, 0

        try:
            proc.kill()
        except Exception:
            pass
        self._proc = None
        return self.ok

    def _pump_opencv_or_synthetic(self) -> None:
        """Fallback to OpenCV VideoCapture or Synthetic HUD generator."""
        cap = None
        try:
            target_dev = self.device if self.device else 0
            cap = cv2.VideoCapture(target_dev)
            if cap.isOpened():
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
                cap.set(cv2.CAP_PROP_FPS, self.fps)
                self._cap = cap
        except Exception:
            cap = None

        frames_win = 0
        t0 = time.time()

        for _ in range(50):  # Run in chunks of ~3-4 seconds, then re-check GStreamer
            if self._stop_event.is_set():
                break

            frame = None
            if cap and cap.isOpened():
                ret, f = cap.read()
                if ret and f is not None:
                    frame = f

            if frame is None:
                frame = self._generate_synthetic_frame()

            ret, buf = cv2.imencode(
                ".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, self.quality]
            )
            if ret:
                jpeg = buf.tobytes()
                with self._cond:
                    self._jpeg = jpeg
                    self._seq += 1
                    self.ok = (cap is not None and cap.isOpened())
                    self.error = "" if self.ok else "Chạy mô phỏng HUD (chưa cắm camera)"
                    self._cond.notify_all()

                frames_win += 1
                self.frames_total += 1
                now = time.time()
                if now - t0 >= 1.0:
                    self.measured_fps = frames_win / (now - t0)
                    t0, frames_win = now, 0

            time.sleep(1.0 / self.fps)

        if cap:
            try:
                cap.release()
            except Exception:
                pass
            self._cap = None

    def run(self) -> None:
        """Main persistent capture loop."""
        while not self._stop_event.is_set():
            gst_success = False
            try:
                gst_success = self._pump_gstreamer()
            except Exception as e:
                self.error = f"GStreamer lỗi: {e}"

            if self._stop_event.is_set():
                break

            if not gst_success:
                try:
                    self._pump_opencv_or_synthetic()
                except Exception as e:
                    self.error = f"Fallback lỗi: {e}"

            time.sleep(1.0)

    def add_viewer(self) -> None:
        with self._lock:
            self.active_viewers += 1

    def remove_viewer(self) -> None:
        with self._lock:
            self.active_viewers = max(0, self.active_viewers - 1)

    def snapshot(self) -> Optional[bytes]:
        with self._cond:
            if self._jpeg:
                return self._jpeg
        frame = self._generate_synthetic_frame()
        _, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 80])
        return buf.tobytes()

    def generate_mjpeg_frames(self) -> Generator[bytes, None, None]:
        """Continuous MJPEG generator for streaming clients."""
        self.add_viewer()
        last_seq = -1
        try:
            # Yield first frame immediately to eliminate initial black flash
            with self._cond:
                initial_jpeg = self._jpeg or self.snapshot()
            if initial_jpeg:
                yield (
                    b"--frame\r\n"
                    b"Content-Type: image/jpeg\r\n"
                    b"Content-Length: "
                    + str(len(initial_jpeg)).encode()
                    + b"\r\n\r\n"
                    + initial_jpeg
                    + b"\r\n"
                )

            while True:
                with self._cond:
                    while self._seq == last_seq and not self._stop_event.is_set():
                        self._cond.wait(timeout=0.2)
                    jpeg = self._jpeg
                    last_seq = self._seq

                if jpeg:
                    yield (
                        b"--frame\r\n"
                        b"Content-Type: image/jpeg\r\n"
                        b"Content-Length: "
                        + str(len(jpeg)).encode()
                        + b"\r\n\r\n"
                        + jpeg
                        + b"\r\n"
                    )
                time.sleep(0.01)
        finally:
            self.remove_viewer()
