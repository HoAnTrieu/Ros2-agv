"""Hardware-free UPS monitoring calculations (Python 3.10+).

Public API:
* ``bus_voltage_from_register(raw) -> float`` decodes an INA219 bus-voltage
  register (16-bit integer or two big-endian bytes), in volts. Rejects
  conversion-not-ready (CNVR=0) and math-overflow (OVF=1).
* ``shunt_voltage_from_register(raw) -> float`` decodes the signed INA219
  shunt-voltage register (16-bit integer or two big-endian bytes), in volts.
* ``charge_percent(volts) -> float`` estimates a 2-cell battery's 0..100%
  charge: 6 V = 0%, 8.4 V = 100%, linear and clamped outside that interval.
* ``BatterySmoother(alpha=0.25).update(volts) -> float | None`` is a
  first-sample-initialized exponential moving average of *voltage*. Invalid
  readings return None and leave the last valid average in ``.voltage``;
  callers must not present the retained average as a current reading.
* ``AlarmMachine().update(percent) -> AlarmStatus`` takes charge percentage
  (preferably from smoothed voltage). ``status.event`` is ``'notice'`` only
  when first reaching <=70 after startup/rearm at >=75; ``'urgent'`` only on
  entering <=50 when not muted; otherwise None. ``status.urgent_active`` is
  the repeating-urgent indication for every *valid* <=50 reading while
  unmuted; schedule sound repetition in the caller, not in this module.
  ``mute_urgent()`` mutes until a valid >=55 reading (even if temporarily
  above 50). Invalid readings retain state and mute, emit no event and have
  ``valid=False``, ``urgent_active=False``; UI should show stale/unknown data.

Inputs never access hardware. Values with wrong type, NaN or infinity are
rejected; smoother treats invalid readings as missing instead of zeros.
"""

from dataclasses import dataclass
import math


def _finite_number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def _register(raw):
    if isinstance(raw, (bytes, bytearray, memoryview)):
        if len(raw) != 2:
            raise ValueError("INA219 register must contain exactly two bytes")
        return int.from_bytes(raw, "big")
    if isinstance(raw, bool) or not isinstance(raw, int):
        raise TypeError("INA219 register must be a 16-bit integer or two bytes")
    if not 0 <= raw <= 0xFFFF:
        raise ValueError("INA219 register must be an unsigned 16-bit integer")
    return raw


def bus_voltage_from_register(raw):
    """Return INA219 bus voltage in V, requiring CNVR=1 and OVF=0."""
    value = _register(raw)
    if not value & 0x2:
        raise ValueError("INA219 conversion not ready")
    if value & 0x1:
        raise ValueError("INA219 math overflow")
    return (value >> 3) * 0.004


def shunt_voltage_from_register(raw):
    """Return signed INA219 shunt voltage in V (10 microvolts per bit)."""
    value = _register(raw)
    if value & 0x8000:
        value -= 0x10000
    return value * 0.00001


def charge_percent(volts):
    """Linear 6..8.4 V charge estimate; reject invalid/unphysical input."""
    if not _finite_number(volts):
        raise TypeError("voltage must be a finite number")
    if not 0 <= volts <= 16:
        raise ValueError("voltage outside plausible battery range (0..16 V)")
    return min(100.0, max(0.0, (volts - 6.0) / 2.4 * 100.0))


class BatterySmoother:
    """EMA voltage smoother; absent/invalid samples return None without updating."""

    def __init__(self, alpha=0.25):
        if not _finite_number(alpha) or not 0 < alpha <= 1:
            raise ValueError("alpha must be finite and in (0, 1]")
        self.alpha = alpha
        self.voltage = None

    def update(self, volts):
        if not _finite_number(volts) or not 0 <= volts <= 16:
            return None
        if self.voltage is None:
            self.voltage = float(volts)
        else:
            self.voltage += self.alpha * (volts - self.voltage)
        return self.voltage


@dataclass(frozen=True)
class AlarmStatus:
    """Snapshot: state is 'unknown', 'normal', 'notice', or 'urgent'."""

    state: str
    event: str | None
    valid: bool
    muted: bool
    urgent_active: bool


class AlarmMachine:
    """Threshold state machine; does not play sound or schedule alerts."""

    def __init__(self):
        self.state = "unknown"
        self.muted = False
        self._notice_armed = True

    def mute_urgent(self):
        """Mute the active urgent alarm until a valid >=55% recovery."""
        if self.state != "urgent":
            return False
        self.muted = True
        return True

    def update(self, percent):
        """Consume a percentage; invalid data returns a stale, silent snapshot."""
        if not _finite_number(percent) or not 0 <= percent <= 100:
            return AlarmStatus(self.state, None, False, self.muted, False)

        previous = self.state
        if percent >= 75:
            self._notice_armed = True
        if percent >= 55:
            self.muted = False

        if percent <= 50:
            self.state = "urgent"
        elif percent <= 70 or (previous in ("notice", "urgent") and percent < 75):
            self.state = "notice"
        else:
            self.state = "normal"

        event = None
        if self.state == "urgent":
            if previous != "urgent" and not self.muted:
                event = "urgent"
            self._notice_armed = False
        elif self.state == "notice" and self._notice_armed:
            event = "notice"
            self._notice_armed = False

        return AlarmStatus(self.state, event, True, self.muted,
                           self.state == "urgent" and not self.muted)
