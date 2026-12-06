"""
Camera capture adapter for Mobile Teleop.
Provides genuine MJPEG stream or fail-closed error.
Architecture:
- Single background capture producer thread.
- Multiple consumers subscribe to cached JPEG frames without owning the camera.
- Cached status with honest frame age, error tracking, and bounded retries.
- Does NOT output synthetic mock graphics: fails closed if camera cannot yield frames.
- Orderly shutdown releasing capture resource cleanly.
"""

import os
import threading
import time
from typing import Generator, Optional, Tuple
import cv2

BOUNDARY = b"--frame\r\n"


class MobileCamera:
    """
    Direct genuine V4L2/OpenCV camera capturer with single shared producer.
    Never marks camera available just because /dev/video0 exists; validates ability to read real frame.
    Does NOT output synthetic mock graphics: fails closed if camera cannot yield frames.
    """
    def __init__(
        self,
        device_path: Optional[str] = None,
        target_fps: float = 15.0,
        max_frame_age_s: float = 2.0,
        max_consecutive_errors: int = 5,
        test_mode: bool = False,
    ):
        self.device_path = device_path or self._detect_device()
        self.target_fps = target_fps
        self.max_frame_age_s = max_frame_age_s
        self.max_consecutive_errors = max_consecutive_errors
        self.test_mode = test_mode

        self._lock = threading.Lock()
        self._new_frame_event = threading.Event()

        # Shared frame state
        self._last_jpeg: Optional[bytes] = None
        self._last_frame_time: float = 0.0
        self._error: Optional[str] = None
        self._consecutive_errors: int = 0
        self._is_available: bool = False

        # Producer lifecycle
        self._running = False
        self._producer_thread: Optional[threading.Thread] = None
        self._cap: Optional[cv2.VideoCapture] = None

        if not self.test_mode:
            self._start_producer()

    def _detect_device(self) -> Optional[str]:
        for node in ["/dev/video0", "/dev/video1"]:
            if os.path.exists(node):
                return node
        return None

    def _start_producer(self) -> None:
        with self._lock:
            if self._running:
                return
            self._running = True
            self._producer_thread = threading.Thread(
                target=self._capture_worker,
                daemon=True,
                name="MobileCameraProducer",
            )
            self._producer_thread.start()

    def _open_camera(self) -> Optional[cv2.VideoCapture]:
        if not self.device_path or not os.path.exists(self.device_path):
            with self._lock:
                self._error = "Camera hardware device (/dev/video0) not found"
                self._is_available = False
            return None

        try:
            backend = cv2.CAP_V4L2 if hasattr(cv2, "CAP_V4L2") else cv2.CAP_ANY
            cap = cv2.VideoCapture(self.device_path, backend)
            if not cap.isOpened():
                with self._lock:
                    self._error = "Camera device node exists but failed to open"
                    self._is_available = False
                cap.release()
                return None

            fourcc = cv2.VideoWriter_fourcc(*"YUYV") if hasattr(cv2, "VideoWriter_fourcc") else -1
            if fourcc != -1:
                cap.set(cv2.CAP_PROP_FOURCC, fourcc)
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
            cap.set(cv2.CAP_PROP_FPS, self.target_fps)

            return cap
        except Exception as e:
            with self._lock:
                self._error = f"Camera open exception: {e}"
                self._is_available = False
            return None

    def _capture_worker(self) -> None:
        interval = 1.0 / self.target_fps
        cap: Optional[cv2.VideoCapture] = None

        while self._running:
            loop_start = time.monotonic()

            if cap is None or not cap.isOpened():
                cap = self._open_camera()
                with self._lock:
                    self._cap = cap
                if cap is None or not cap.isOpened():
                    time.sleep(1.0)
                    continue

            try:
                ret, frame = cap.read()
                if not ret or frame is None:
                    with self._lock:
                        self._consecutive_errors += 1
                        if self._consecutive_errors >= self.max_consecutive_errors:
                            self._is_available = False
                            self._error = f"Camera failed to yield frames ({self._consecutive_errors} consecutive drops)"
                    time.sleep(0.1)
                    continue

                enc_ok, jpeg_buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 75])
                if not enc_ok:
                    with self._lock:
                        self._consecutive_errors += 1
                    time.sleep(0.05)
                    continue

                jpeg_bytes = jpeg_buf.tobytes()
                now = time.monotonic()
                with self._lock:
                    self._last_jpeg = jpeg_bytes
                    self._last_frame_time = now
                    self._error = None
                    self._consecutive_errors = 0
                    self._is_available = True

                self._new_frame_event.set()

            except Exception as e:
                with self._lock:
                    self._consecutive_errors += 1
                    self._error = f"Camera capture loop exception: {e}"
                    if self._consecutive_errors >= self.max_consecutive_errors:
                        self._is_available = False

            elapsed = time.monotonic() - loop_start
            time.sleep(max(0.005, interval - elapsed))

        if cap is not None:
            try:
                cap.release()
            except Exception:
                pass
            with self._lock:
                self._cap = None

    def check_available(self) -> Tuple[bool, Optional[str]]:
        """
        Fast cached availability check based on producer state and honest frame age.
        Does not spawn a new cv2.VideoCapture on each invocation.
        """
        with self._lock:
            now = time.monotonic()
            if not self._is_available or self._last_jpeg is None:
                err = self._error or "Camera not initialized or no frames received"
                return False, err

            age_s = now - self._last_frame_time
            if age_s > self.max_frame_age_s:
                return False, f"Camera frame is stale ({round(age_s, 2)}s > {self.max_frame_age_s}s)"

            return True, None

    def get_status(self) -> dict:
        """Cached status inspectable without hardware contention."""
        with self._lock:
            now = time.monotonic()
            age_s = round(now - self._last_frame_time, 2) if self._last_frame_time > 0 else None
            is_stale = (age_s is not None) and (age_s > self.max_frame_age_s)
            avail = self._is_available and (not is_stale) and (self._last_jpeg is not None)
            err = self._error
            if is_stale and not err:
                err = f"Camera frame stale (age {age_s}s)"
            elif not avail and not err:
                err = "Camera not available"

            return {
                "available": bool(avail),
                "frame_age_s": age_s,
                "consecutive_errors": self._consecutive_errors,
                "error": err,
            }

    def generate_mjpeg_stream(self) -> Generator[bytes, None, None]:
        """
        Consumer generator streaming frames produced by the background capture worker.
        Multiple consumers stream simultaneously without re-opening or conflicting on the hardware device.
        """
        last_yielded_time = 0.0
        interval = 1.0 / self.target_fps

        while self._running:
            self._new_frame_event.wait(timeout=interval)
            self._new_frame_event.clear()

            with self._lock:
                frame_bytes = self._last_jpeg
                frame_time = self._last_frame_time
                avail = self._is_available

            if not avail or not frame_bytes:
                time.sleep(interval)
                continue

            if frame_time == last_yielded_time:
                time.sleep(0.01)
                continue

            last_yielded_time = frame_time
            yield (
                BOUNDARY
                + b"Content-Type: image/jpeg\r\n"
                + f"Content-Length: {len(frame_bytes)}\r\n\r\n".encode("utf-8")
                + frame_bytes
                + b"\r\n"
            )

    def shutdown(self) -> None:
        """Orderly shutdown: stop producer loop, wake waiters, join producer thread, release camera."""
        self._running = False
        self._new_frame_event.set()

        if self._producer_thread is not None and self._producer_thread.is_alive():
            try:
                self._producer_thread.join(timeout=2.0)
            except Exception:
                pass

        with self._lock:
            if self._cap is not None:
                try:
                    self._cap.release()
                except Exception:
                    pass
                self._cap = None
            self._is_available = False
