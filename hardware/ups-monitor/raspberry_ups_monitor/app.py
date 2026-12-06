"""Raspberry Pi runtime for the hardware-independent UPS core and dashboard."""

import argparse
import logging
import math
from pathlib import Path
import time

from raspberry_ups_monitor.core import (
    AlarmMachine, BatterySmoother, bus_voltage_from_register,
    charge_percent, shunt_voltage_from_register,
)
from raspberry_ups_monitor.ui import render_dashboard


LOG = logging.getLogger(__name__)
DEFAULT_MUTE_FILE = Path("/run/ups-monitor/mute")


class INA219Sensor:
    """INA219 at 0x42, 0.1-ohm shunt; SMBus word transfer is byte-swapped."""

    def __init__(self, bus, address=0x42, sleep=time.sleep):
        self.bus = bus
        self.address = address
        self.sleep = sleep
        self._write(0x00, 0x3EEF)  # Waveshare: 32V, gain 8, 12-bit, continuous
        self._write(0x05, 0x1000)  # Waveshare calibration

    @staticmethod
    def _swap(value):
        return ((value & 0xFF) << 8) | (value >> 8)

    def _write(self, register, value):
        self.bus.write_word_data(self.address, register, self._swap(value))

    def _read(self, register):
        return self._swap(self.bus.read_word_data(self.address, register))

    def read(self):
        """Retry transient CNVR=0 briefly; never accept OVF or stale data."""
        for attempt in range(3):
            raw = self._read(0x02)
            if raw & 0x1:
                raise ValueError("INA219 math overflow")
            if raw & 0x2:
                voltage = bus_voltage_from_register(raw)
                break
            if attempt < 2:
                self.sleep(0.07)  # 0x3eef uses averaged conversions; allow ~68 ms
        else:
            raise ValueError("INA219 conversion not ready after retries")
        shunt_volts = shunt_voltage_from_register(self._read(0x01))
        return voltage, shunt_volts / 0.1


def read_system_stats(temp_path=Path("/sys/class/thermal/thermal_zone0/temp"),
                      mem_path=Path("/proc/meminfo")):
    """Return (CPU degrees Celsius, RAM usage percent), None per failed source."""
    try:
        temp = float(Path(temp_path).read_text().strip()) / 1000
        if not math.isfinite(temp) or not -40 <= temp <= 150:
            temp = None
    except (OSError, ValueError, OverflowError):
        temp = None
    try:
        entries = {}
        for line in Path(mem_path).read_text().splitlines():
            name, _, value = line.partition(":")
            if name in ("MemTotal", "MemAvailable"):
                amount, unit = value.split()
                if unit != "kB":
                    raise ValueError("unexpected memory unit")
                entries[name] = int(amount)
        total, available = entries["MemTotal"], entries["MemAvailable"]
        if total <= 0 or not 0 <= available <= total:
            raise ValueError("invalid RAM counters")
        ram = 100 * (total - available) / total
    except (OSError, ValueError, KeyError):
        ram = None
    return temp, ram


class AlarmBuzzer:
    """Timed, nonblocking active-buzzer pulse patterns; no GPIO by default."""

    def __init__(self, pin, repeat_seconds=10.0, pulse_seconds=0.25):
        self.pin = pin
        self.repeat_seconds = repeat_seconds
        self.pulse_seconds = pulse_seconds
        self.next_pulse = None
        self.active = False
        self.pattern = None
        self.started_at = None
        self.pin.off()

    def update(self, status, now):
        if not status.valid or status.muted or not (status.urgent_active or status.state == "notice"):
            self.pin.off()
            self.active = False
            self.pattern = None
            self.started_at = None
            self.next_pulse = None
            return

        if status.urgent_active:
            if self.pattern != "urgent" or self.next_pulse is None or now >= self.next_pulse:
                if self.active and self.pattern == "urgent":
                    self.pin.off()  # guarantee a low edge between repeat cycles
                    self.active = False
                self.pattern = "urgent"
                self.started_at = now
                self.next_pulse = now + self.repeat_seconds
        elif status.event == "notice":
            self.pattern = "notice"
            self.started_at = now
            self.next_pulse = None
        elif self.pattern != "notice":
            self.pin.off()
            self.active = False
            return

        # Evaluate from absolute start time: slow display/I²C loops may skip a
        # pulse, but must never stretch a GPIO HIGH past the end of a window.
        elapsed = now - self.started_at
        windows = ((0, self.pulse_seconds), (0.5, self.pulse_seconds))
        if self.pattern == "urgent":
            windows += ((1.0, 0.65),)
        should_sound = any(start <= elapsed < start + duration for start, duration in windows)
        if should_sound and not self.active:
            self.pin.on()
        elif not should_sound and self.active:
            self.pin.off()
        self.active = should_sound

    def close(self):
        self.pin.off()
        self.pin.close()


class NullBuzzer:
    def update(self, status, now):
        pass

    def close(self):
        pass


class PassivePin:
    """PWM at 2 kHz while audible; zero duty when silent."""

    def __init__(self, device):
        self.device = device

    def on(self):
        self.device.value = 0.5

    def off(self):
        self.device.value = 0

    def close(self):
        self.off()
        self.device.close()


def make_buzzer(mode):
    """Only load GPIO hardware when the operator explicitly opts in."""
    if mode == "off":
        return NullBuzzer()
    if mode not in ("active", "passive"):
        raise ValueError("unsupported buzzer mode")
    from gpiozero import OutputDevice, PWMOutputDevice
    if mode == "active":
        pin = OutputDevice(18, active_high=True, initial_value=False)
    else:
        pin = PassivePin(PWMOutputDevice(18, active_high=True, initial_value=0,
                                       frequency=2000))
    return AlarmBuzzer(pin)


class OLEDDisplay:
    """Lazy OLED connection: failed displays are retried on the next sample."""

    def __init__(self, model="sh1106", port=1, address=0x3C):
        if model not in ("sh1106", "ssd1306"):
            raise ValueError("unsupported OLED controller")
        self.model, self.port, self.address = model, port, address
        self.device = None

    def display(self, image):
        if self.device is None:
            from luma.core.interface.serial import i2c
            from luma.oled import device
            self.device = getattr(device, self.model)(i2c(port=self.port, address=self.address),
                                                      width=128, height=64)
        try:
            self.device.display(image)
        except (OSError, IOError):
            self.device = None
            raise


class Monitor:
    def __init__(self, sensor, display, buzzer, stats=read_system_stats,
                 mute_file=DEFAULT_MUTE_FILE):
        self.sensor, self.display, self.buzzer = sensor, display, buzzer
        self.stats, self.mute_file = stats, Path(mute_file)
        self.smoother, self.alarm = BatterySmoother(), AlarmMachine()

    def step(self, now=None):
        """Read once and render once; missing power samples never reuse previous data."""
        if now is None:
            now = time.monotonic()
        try:
            voltage, current = self.sensor.read()
            percent = charge_percent(self.smoother.update(voltage))
            if not math.isfinite(current):
                raise ValueError("invalid current")
            error = None
        except (OSError, ValueError, TypeError, OverflowError) as exc:
            LOG.warning("UPS power reading unavailable: %s", exc)
            voltage = current = percent = None
            error = str(exc) or "read failure"
            self.smoother = BatterySmoother()  # recovery must start with a fresh reading
        status = self.alarm.update(percent)
        try:
            if self.mute_file.exists() or self.mute_file.is_symlink():
                self.mute_file.unlink()
                self.alarm.mute_urgent()
                status = self.alarm.update(percent)
        except OSError as exc:
            LOG.warning("Cannot consume mute request: %s", exc)
        try:
            self.buzzer.update(status, now)
        except OSError as exc:
            LOG.error("Buzzer failure: %s", exc)
        try:
            cpu_temp, ram_percent = self.stats()
        except (OSError, ValueError) as exc:
            LOG.warning("System statistics unavailable: %s", exc)
            cpu_temp = ram_percent = None
        readings = dict(percent=percent, voltage=voltage, current=current,
                        cpu_temp=cpu_temp, ram_percent=ram_percent,
                        alarm=status.valid and status.state == "urgent", error=error)
        try:
            self.display.display(render_dashboard(**readings))
        except (OSError, ImportError) as exc:
            LOG.warning("OLED unavailable: %s", exc)
        return readings


def main(argv=None):
    parser = argparse.ArgumentParser(description="Local Raspberry Pi UPS OLED monitor")
    parser.add_argument("--i2c-bus", type=int, default=1)
    parser.add_argument("--oled", choices=("sh1106", "ssd1306"), default="sh1106")
    parser.add_argument("--interval", type=float, default=0.25)
    parser.add_argument("--buzzer", choices=("off", "active", "passive"), default="off",
                        help="GPIO18 sound; OFF unless explicitly enabled after physical wiring check")
    parser.add_argument("--mute-file", type=Path, default=DEFAULT_MUTE_FILE)
    args = parser.parse_args(argv)
    if not math.isfinite(args.interval) or args.interval <= 0:
        parser.error("--interval must be a positive finite number")
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    from smbus2 import SMBus
    with SMBus(args.i2c_bus) as bus:
        sensor = INA219Sensor(bus)
        display = OLEDDisplay(args.oled, args.i2c_bus)
        buzzer = make_buzzer(args.buzzer)
        monitor = Monitor(sensor, display, buzzer, mute_file=args.mute_file)
        try:
            while True:
                monitor.step()
                time.sleep(args.interval)
        finally:
            buzzer.close()


if __name__ == "__main__":
    main()
