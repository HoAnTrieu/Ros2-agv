"""
Lease, Watchdog, Control Epoch Barrier, and Velocity Safety Controller.
"""

import math
import logging
import threading
import time
from typing import Dict, Optional, Tuple


class LeaseController:
    def __init__(
        self,
        max_speed_linear: float = 0.30,
        max_speed_angular: float = 0.45,
        lease_timeout_s: float = 1.0,
        cmd_timeout_s: float = 0.25,
    ):
        self.max_speed_linear = max_speed_linear
        self.max_speed_angular = max_speed_angular
        self.lease_timeout_s = lease_timeout_s
        self.cmd_timeout_s = cmd_timeout_s

        self._lock = threading.Lock()
        self._current_owner_session: Optional[str] = None
        self._lease_last_heartbeat: float = 0.0

        # State latches
        self._is_stopped: bool = True  # New sessions & stack restarts start STOPPED
        self._stack_ready: bool = False
        self._mode: str = "idle"  # 'idle' | 'manual' | 'mapping'

        # Control Epoch / Barrier token to invalidate in-flight commands from before stop
        self._control_epoch: int = 1
        self._stop_reason = 'startup'


        # Command freshness per owner
        self._last_cmd_seq: int = -1
        self._last_cmd_time: float = 0.0
        self._cmd_vx: float = 0.0
        self._cmd_vy: float = 0.0
        self._cmd_wz: float = 0.0
        self._cmd_active: bool = False  # Track if a velocity command was actively commanded

    def _check_expiry_locked(self, now: float) -> None:
        """
        Central lease and command expiration check.
        Latches STOP, bumps control epoch, and clears owner/command.
        If a previously active command expired past cmd_timeout_s, it immediately
        latches STOP and bumps epoch so late/stale commands cannot restart movement.
        """
        # 1. Check lease timeout
        if self._current_owner_session is not None:
            if now - self._lease_last_heartbeat > self.lease_timeout_s:
                self._current_owner_session = None
                self._is_stopped = True
                self._cmd_vx = 0.0
                self._cmd_vy = 0.0
                self._cmd_wz = 0.0
                self._cmd_active = False
                self._last_cmd_seq = -1
                self._bump_epoch_locked('lease_timeout')

        # 2. Check command freshness: if actively commanded and expired, latch STOP and bump epoch
        if not self._is_stopped and self._cmd_active:
            if now - self._last_cmd_time > self.cmd_timeout_s:
                self._is_stopped = True
                self._cmd_vx = 0.0
                self._cmd_vy = 0.0
                self._cmd_wz = 0.0
                self._cmd_active = False
                self._bump_epoch_locked('command_timeout')

    def _bump_epoch_locked(self, reason: str) -> None:
        self._control_epoch += 1
        self._stop_reason = reason
        logging.getLogger(__name__).info('control_epoch=%s reason=%s', self._control_epoch, reason)

    def snapshot(self, session_id: str, now: Optional[float] = None) -> dict:
        """One locked, expiry-checked control snapshot; no slow diagnostics."""
        with self._lock:
            self._check_expiry_locked(time.monotonic() if now is None else now)
            return {
                'lease_owned': self._current_owner_session == session_id,
                'stopped': self._is_stopped,
                'control_epoch': self._control_epoch,
                'stop_reason': self._stop_reason,
                'command': {'vx': self._cmd_vx, 'vy': self._cmd_vy, 'wz': self._cmd_wz},
            }

    def is_lease_valid(self, now: Optional[float] = None) -> bool:
        with self._lock:
            now = now or time.monotonic()
            self._check_expiry_locked(now)
            return self._current_owner_session is not None

    def is_owner(self, session_id: str, now: Optional[float] = None) -> bool:
        with self._lock:
            now = now or time.monotonic()
            self._check_expiry_locked(now)
            if not session_id or not self._current_owner_session:
                return False
            return self._current_owner_session == session_id

    def get_control_epoch(self) -> int:
        with self._lock:
            return self._control_epoch

    def acquire_lease(self, session_id: str) -> bool:
        with self._lock:
            now = time.monotonic()
            self._check_expiry_locked(now)

            # If owned by another active session, reject
            if self._current_owner_session is not None and self._current_owner_session != session_id:
                return False

            # If acquiring new lease or re-acquiring after expiration
            if self._current_owner_session != session_id:
                self._current_owner_session = session_id
                self._last_cmd_seq = -1  # Reset seq for new session ownership
                self._is_stopped = True  # New ownership always starts STOPPED
                self._bump_epoch_locked('lease_acquired')
                self._cmd_vx = 0.0
                self._cmd_vy = 0.0
                self._cmd_wz = 0.0
                self._cmd_active = False

            self._lease_last_heartbeat = now
            return True

    def heartbeat(self, session_id: str) -> bool:
        """
        Refreshes lease expiry ONLY if currently valid owner.
        Cannot resurrect an expired lease! Does NOT renew velocity.
        """
        with self._lock:
            now = time.monotonic()
            self._check_expiry_locked(now)
            if self._current_owner_session != session_id:
                return False
            self._lease_last_heartbeat = now
            return True

    def stop(self, reason: str = 'operator_stop') -> None:
        """Authenticated any client may STOP. Increments control epoch, latches stop."""
        with self._lock:
            self._is_stopped = True
            self._bump_epoch_locked(reason)
            self._cmd_vx = 0.0
            self._cmd_vy = 0.0
            self._cmd_wz = 0.0
            self._cmd_active = False

    def resume(self, session_id: str) -> Tuple[bool, Optional[str], int]:
        """
        Resume requires lease ownership and stack_ready.
        Bumps epoch and returns it. Sets fresh baseline for velocity timer
        so operator can deliberately send first command.
        """
        with self._lock:
            now = time.monotonic()
            self._check_expiry_locked(now)
            if self._current_owner_session != session_id:
                return False, "Not lease owner or lease expired", self._control_epoch
            if not self._stack_ready:
                return False, "Robot stack is not ready", self._control_epoch

            self._is_stopped = False
            self._bump_epoch_locked('explicit_resume')
            self._last_cmd_seq = -1  # Reset sequence barrier for new active epoch
            self._last_cmd_time = now  # Baseline timestamp so it does not immediately expire before 1st cmd
            self._cmd_vx = 0.0
            self._cmd_vy = 0.0
            self._cmd_wz = 0.0
            self._cmd_active = False  # Not yet actively commanded until first accept_cmd
            return True, None, self._control_epoch

    def accept_cmd(
        self, session_id: str, vx: float, vy: float, wz: float, seq: int, epoch: int
    ) -> Tuple[bool, Optional[str]]:
        with self._lock:
            now = time.monotonic()
            self._check_expiry_locked(now)

            # 1. Strict required epoch check: MUST match current control_epoch exactly
            if epoch != self._control_epoch:
                return False, f"Stale control epoch ({epoch} != {self._control_epoch})"

            # 2. Lease check
            if self._current_owner_session != session_id:
                return False, "Not lease owner or lease expired"

            # 3. Stop latch check
            if self._is_stopped:
                return False, "Vehicle is stopped (STOP latched). Explicit resume required."

            # 4. Stack ready check
            if not self._stack_ready:
                return False, "Stack not ready"

            # 5. Strict monotonic seq check
            if seq <= self._last_cmd_seq:
                return False, f"Stale command seq ({seq} <= {self._last_cmd_seq})"

            # 6. Finite check
            for val, name in [(vx, "vx"), (vy, "vy"), (wz, "wz")]:
                if math.isnan(val) or math.isinf(val):
                    return False, f"Velocity component {name} is not finite"

            # 7. Safety bound check: norm(vx, vy) <= max_speed_linear (+ tolerance)
            linear_norm = math.hypot(vx, vy)
            if linear_norm > self.max_speed_linear + 1e-4:
                return False, f"Linear speed {linear_norm:.3f} m/s exceeds max bound {self.max_speed_linear:.3f} m/s"

            if abs(wz) > self.max_speed_angular + 1e-4:
                return False, f"Angular speed {abs(wz):.3f} rad/s exceeds max bound {self.max_speed_angular:.3f} rad/s"

            # Accepted: refresh lease heartbeat and velocity timestamp
            self._lease_last_heartbeat = now
            self._last_cmd_time = now
            self._last_cmd_seq = seq
            self._cmd_vx = float(vx)
            self._cmd_vy = float(vy)
            self._cmd_wz = float(wz)
            # A confirmed neutral command needs no motion watchdog latch: it
            # already requests zero. Lease expiry still latches STOP normally.
            self._cmd_active = any(abs(v) > 0.0 for v in (vx, vy, wz))
            return True, None

    def get_active_command(self, now: Optional[float] = None) -> Dict[str, float]:
        """Returns active command if fresh, valid lease, and not stopped; otherwise zeroes."""
        with self._lock:
            now = now or time.monotonic()
            self._check_expiry_locked(now)
            if self._is_stopped or (now - self._last_cmd_time > self.cmd_timeout_s):
                return {"vx": 0.0, "vy": 0.0, "wz": 0.0}
            return {"vx": self._cmd_vx, "vy": self._cmd_vy, "wz": self._cmd_wz}

    def is_stopped(self) -> bool:
        with self._lock:
            return self._is_stopped

    def set_stack_ready(self, ready: bool) -> None:
        """
        Called when stack health changes.
        If ready drops to False, latches STOP and bumps epoch immediately.
        """
        with self._lock:
            was_ready = self._stack_ready
            self._stack_ready = ready
            if was_ready and not ready:
                self._is_stopped = True
                self._bump_epoch_locked('stack_not_ready')
                self._cmd_vx = 0.0
                self._cmd_vy = 0.0
                self._cmd_wz = 0.0
                self._cmd_active = False
            elif not ready:
                self._is_stopped = True
                self._cmd_vx = 0.0
                self._cmd_vy = 0.0
                self._cmd_wz = 0.0
                self._cmd_active = False

    def get_stack_ready(self) -> bool:
        with self._lock:
            return self._stack_ready

    def set_mode(self, mode: str) -> None:
        with self._lock:
            self._mode = mode

    def get_mode(self) -> str:
        with self._lock:
            return self._mode
