"""Hardware-independent runtime contract tests."""

import tempfile
import sys
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from raspberry_ups_monitor import app


class FakeBus:
    def __init__(self):
        self.registers = {0x02: 0x4652, 0x01: 0xFF9C}
        self.writes = []
        self.bus_reads = []

    def write_word_data(self, addr, reg, value):
        self.writes.append((addr, reg, value))

    def read_word_data(self, addr, reg):
        if reg == 0x02:
            value = self.bus_reads.pop(0) if self.bus_reads else self.registers[reg]
        else:
            value = self.registers[reg]
        # SMBus swaps bytes relative to INA219's big-endian registers.
        return ((value & 0xFF) << 8) | (value >> 8)


class SensorTests(unittest.TestCase):
    def test_configures_ina_and_decodes_signed_current_and_bus_voltage(self):
        bus = FakeBus()
        sensor = app.INA219Sensor(bus)
        self.assertEqual(bus.writes, [(0x42, 0x00, 0xEF3E), (0x42, 0x05, 0x0010)])
        voltage, current = sensor.read()
        self.assertAlmostEqual(voltage, 9.0)  # 0x4652 >> 3 = 2250 * 4mV
        self.assertAlmostEqual(current, -0.01)  # -1mV / 0.1 ohm = -10mA

    def test_transient_unready_conversion_retries_and_returns_fresh_sample(self):
        bus = FakeBus()
        bus.bus_reads = [0x4650, 0x4652]
        waits = []
        sensor = app.INA219Sensor(bus, sleep=waits.append)
        self.assertEqual(sensor.read(), (9.0, -0.01))
        self.assertGreaterEqual(sum(waits), 0.02)  # allow configured averaging to finish
        self.assertEqual(bus.bus_reads, [])

    def test_overflow_or_persistent_unready_never_returns_reading(self):
        bus = FakeBus()
        sensor = app.INA219Sensor(bus, sleep=lambda _: None)
        for raw in (0x2EE3, 0x2EE0):
            with self.subTest(raw=raw), self.assertRaises(ValueError):
                bus.registers[0x02] = raw
                sensor.read()

    def test_transient_unready_does_not_trigger_monitor_read_error_or_silence_alarm(self):
        bus = FakeBus()
        bus.bus_reads = [0x36B0, 0x36B2]  # 7.0 V, first read not converted
        bus.registers[0x01] = 0
        monitor = app.Monitor(app.INA219Sensor(bus, sleep=lambda _: None), Mock(), Mock(),
                              stats=lambda: (None, None))
        result = monitor.step(now=0)
        self.assertIsNone(result["error"])
        self.assertTrue(result["alarm"])


class RuntimeTests(unittest.TestCase):
    def test_startup_normal_then_notice_renders_warning_only_at_urgent(self):
        sensor = Mock()
        sensor.read.side_effect = [(8.4, 0.0), (6.8, 0.0)]
        monitor = app.Monitor(sensor, Mock(), Mock(), stats=lambda: (None, None))
        normal = monitor.step(now=0)
        self.assertFalse(normal["alarm"])
        self.assertIsNone(normal["error"])
        notice = monitor.step(now=1)
        self.assertFalse(notice["alarm"])
        self.assertIsNone(notice["error"])

    def test_error_clears_visual_readings_even_if_previous_alarm_is_muted(self):
        with tempfile.TemporaryDirectory() as directory:
            mute = Path(directory) / "mute"
            sensor = Mock()
            sensor.read.side_effect = [(7.0, 0.0), OSError("I2C unavailable")]
            display = Mock()
            monitor = app.Monitor(sensor, display, Mock(), stats=lambda: (None, None),
                                  mute_file=mute)
            mute.touch()
            self.assertTrue(monitor.step(now=0)["alarm"])
            failure = monitor.step(now=1)
            self.assertFalse(failure["alarm"])
            self.assertTrue(failure["error"])
            self.assertIsNone(failure["percent"])
            self.assertIsNone(failure["voltage"])
            self.assertIsNone(failure["current"])

    def test_invalid_current_does_not_seed_smoother_before_recovery(self):
        sensor = Mock()
        sensor.read.side_effect = [(7.0, float("nan")), (8.4, 0.0)]
        monitor = app.Monitor(sensor, Mock(), Mock(), stats=lambda: (None, None))
        self.assertIsNotNone(monitor.step(now=0)["error"])
        self.assertEqual(monitor.step(now=1)["percent"], 100.0)

    def test_failure_clears_display_and_sound_and_recovery_uses_fresh_reading(self):
        sensor = Mock()
        sensor.read.side_effect = [(7.0, 0.2), OSError("i2c offline"), (8.4, 0.1)]
        display = Mock()
        buzzer = Mock()
        monitor = app.Monitor(sensor, display, buzzer, stats=lambda: (50.0, 25.0))
        first = monitor.step(now=0)
        self.assertIsNone(first["error"])
        self.assertTrue(first["alarm"])
        failed = monitor.step(now=1)
        self.assertIsNotNone(failed["error"])
        for key in ("percent", "voltage", "current"):
            self.assertIsNone(failed[key])
        self.assertFalse(buzzer.update.call_args.args[0].valid)
        recovered = monitor.step(now=2)
        self.assertEqual(recovered["percent"], 100.0)
        self.assertEqual(recovered["voltage"], 8.4)
        self.assertIsNone(recovered["error"])
        self.assertEqual(display.display.call_count, 3)

    def test_mute_signal_only_consumed_during_urgent_alarm(self):
        with tempfile.TemporaryDirectory() as directory:
            mute = Path(directory) / "mute"
            sensor = Mock(read=Mock(return_value=(7.0, 0.0)))
            buzzer = Mock()
            monitor = app.Monitor(sensor, Mock(), buzzer, stats=lambda: (None, None), mute_file=mute)
            mute.touch()
            shown = monitor.step(now=0)
            self.assertFalse(mute.exists())
            self.assertTrue(monitor.alarm.muted)
            self.assertFalse(buzzer.update.call_args.args[0].urgent_active)
            self.assertTrue(shown["alarm"])  # mute affects sound, never the visual warning
            self.assertTrue(monitor.step(now=0.25)["alarm"])
            sensor.read.return_value = (8.4, 0.0)
            monitor.step(now=1)
            self.assertFalse(monitor.alarm.muted)


class BuzzerTests(unittest.TestCase):
    def test_notice_plays_two_distinct_pulses_across_several_loops(self):
        pin = Mock()
        buzzer = app.AlarmBuzzer(pin, pulse_seconds=0.25)
        from raspberry_ups_monitor.core import AlarmMachine
        machine = AlarmMachine()
        buzzer.update(machine.update(69), now=0)  # startup notice
        self.assertTrue(buzzer.active)
        buzzer.update(machine.update(69), now=0.30)
        self.assertFalse(buzzer.active)
        buzzer.update(machine.update(69), now=0.55)
        self.assertTrue(buzzer.active)  # notice event already consumed, melody continues
        buzzer.update(machine.update(69), now=0.8)
        self.assertFalse(buzzer.active)
        buzzer.update(machine.update(69), now=11)
        self.assertFalse(buzzer.active)  # notice never repeats

    def test_slow_loop_does_not_leave_gpio_high_after_pulse_window(self):
        pin = Mock()
        buzzer = app.AlarmBuzzer(pin)
        from raspberry_ups_monitor.core import AlarmMachine
        machine = AlarmMachine()
        buzzer.update(machine.update(69), now=0)
        buzzer.update(machine.update(69), now=3)
        self.assertFalse(buzzer.active)
        self.assertGreaterEqual(pin.off.call_count, 2)

    def test_repeat_starts_new_urgent_pattern_after_missed_off_window(self):
        pin = Mock()
        buzzer = app.AlarmBuzzer(pin, repeat_seconds=10)
        from raspberry_ups_monitor.core import AlarmMachine
        machine = AlarmMachine()
        buzzer.update(machine.update(40), now=0)
        pin.reset_mock()
        buzzer.update(machine.update(40), now=10)  # display delayed every intermediate step
        self.assertEqual([call[0] for call in pin.method_calls], ["off", "on"])

    def test_urgent_pattern_repeats_until_mute_then_silent_on_invalid(self):
        pin = Mock()
        buzzer = app.AlarmBuzzer(pin, repeat_seconds=10, pulse_seconds=0.25)
        from raspberry_ups_monitor.core import AlarmMachine
        machine = AlarmMachine()
        buzzer.update(machine.update(40), now=0)
        self.assertTrue(buzzer.active)
        buzzer.update(machine.update(40), now=0.3)
        self.assertFalse(buzzer.active)
        buzzer.update(machine.update(40), now=0.55)
        self.assertTrue(buzzer.active)
        buzzer.update(machine.update(40), now=0.8)
        self.assertFalse(buzzer.active)
        buzzer.update(machine.update(40), now=1.05)
        self.assertTrue(buzzer.active)  # third, longer pulse distinguishes urgent
        buzzer.update(machine.update(40), now=2)
        self.assertFalse(buzzer.active)
        buzzer.update(machine.update(40), now=10)
        self.assertTrue(buzzer.active)
        machine.mute_urgent()
        buzzer.update(machine.update(40), now=10.25)
        self.assertFalse(buzzer.active)
        pin.on.reset_mock()
        buzzer.update(machine.update(None), now=20)
        self.assertFalse(pin.on.called)

    def test_default_off_does_not_import_or_initialize_gpio(self):
        with patch.dict(sys.modules, {"gpiozero": None}):
            self.assertIsInstance(app.make_buzzer("off"), app.NullBuzzer)

    def test_passive_pin_generates_half_duty_pwm_not_constant_high(self):
        pwm = Mock()
        with patch.dict(sys.modules, {"gpiozero": Mock(PWMOutputDevice=Mock(return_value=pwm))}):
            buzzer = app.make_buzzer("passive")
            from raspberry_ups_monitor.core import AlarmMachine
            buzzer.update(AlarmMachine().update(40), now=0)
            self.assertEqual(pwm.value, 0.5)
            buzzer.update(AlarmMachine().update(None), now=1)
            self.assertEqual(pwm.value, 0)
            buzzer.close()
            pwm.close.assert_called_once()

    def test_alarm_repeat_mute_and_invalid_sample_silence(self):
        pin = Mock()
        buzzer = app.AlarmBuzzer(pin, repeat_seconds=10, pulse_seconds=0.5)
        from raspberry_ups_monitor.core import AlarmMachine
        machine = AlarmMachine()
        buzzer.update(machine.update(40), now=0)
        self.assertTrue(pin.on.called)
        buzzer.update(machine.update(40), now=1)
        self.assertTrue(pin.off.called)
        pin.on.reset_mock()
        buzzer.update(machine.update(40), now=9)
        self.assertFalse(pin.on.called)
        buzzer.update(machine.update(40), now=10)
        self.assertTrue(pin.on.called)
        machine.mute_urgent()
        buzzer.update(machine.update(40), now=10.1)
        self.assertFalse(buzzer.active)
        buzzer.update(machine.update(None), now=11)
        self.assertFalse(buzzer.active)


class StatsTests(unittest.TestCase):
    def test_cpu_and_ram_parse_and_missing_files_are_unknown(self):
        with tempfile.TemporaryDirectory() as directory:
            temp = Path(directory) / "temp"
            mem = Path(directory) / "mem"
            temp.write_text("47250\n")
            mem.write_text("MemTotal: 1000 kB\nMemFree: 100 kB\nMemAvailable: 250 kB\n")
            self.assertEqual(app.read_system_stats(temp, mem), (47.25, 75.0))
            mem.unlink()
            self.assertEqual(app.read_system_stats(temp, mem), (47.25, None))


class OLEDTests(unittest.TestCase):
    def test_display_reconnects_after_transient_device_failure(self):
        serial = Mock()
        first, second = Mock(), Mock()
        first.display.side_effect = OSError("oled unplugged")
        device = Mock(sh1106=Mock(side_effect=[first, second]))
        with patch.dict(sys.modules, {"luma": Mock(), "luma.core": Mock(),
                                      "luma.core.interface": Mock(),
                                      "luma.core.interface.serial": Mock(i2c=serial),
                                      "luma.oled": Mock(device=device)}):
            display = app.OLEDDisplay("sh1106")
            with self.assertRaises(OSError):
                display.display(object())
            display.display(object())
            self.assertEqual(device.sh1106.call_count, 2)
            self.assertTrue(second.display.called)


if __name__ == "__main__":
    unittest.main()
