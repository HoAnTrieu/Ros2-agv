"""Pure logic contract tests; run with python -m unittest raspberry_ups_monitor.test_core."""

import math
import unittest

from raspberry_ups_monitor.core import (
    AlarmMachine,
    BatterySmoother,
    bus_voltage_from_register,
    charge_percent,
    shunt_voltage_from_register,
)


class RegisterTests(unittest.TestCase):
    def test_bus_register_masks_status_bits_and_scales_four_millivolts(self):
        # 0x2ee0 is 1500 * 8: 6 V. Status bits must not affect voltage.
        self.assertEqual(bus_voltage_from_register(0x2EE2), 6.0)
        self.assertEqual(bus_voltage_from_register(bytes.fromhex("2e e2")), 6.0)

    def test_bus_register_rejects_overflow_and_unready_conversion(self):
        with self.assertRaises(ValueError):
            bus_voltage_from_register(0x2EE3)
        with self.assertRaises(ValueError):
            bus_voltage_from_register(0x2EE0)

    def test_shunt_register_is_signed_and_in_ten_microvolt_units(self):
        self.assertAlmostEqual(shunt_voltage_from_register(0x0064), 0.001)
        self.assertAlmostEqual(shunt_voltage_from_register(0xFF9C), -0.001)

    def test_registers_reject_invalid_types_and_ranges(self):
        for raw in (True, -1, 65536, 1.0, b"\x00", "0x2ee2"):
            with self.subTest(raw=raw), self.assertRaises((TypeError, ValueError)):
                bus_voltage_from_register(raw)


class ChargeTests(unittest.TestCase):
    def test_linear_voltage_estimate_clamps_at_endpoints(self):
        for voltage, expected in ((0, 0), (6, 0), (7.2, 50), (8.4, 100), (12, 100)):
            with self.subTest(voltage=voltage):
                self.assertAlmostEqual(charge_percent(voltage), expected)

    def test_nonfinite_and_unphysical_voltage_is_invalid_not_empty(self):
        for voltage in (None, True, -0.01, math.nan, math.inf, "7.2"):
            with self.subTest(voltage=voltage), self.assertRaises((TypeError, ValueError)):
                charge_percent(voltage)

    def test_ema_smooths_only_valid_samples_and_exposes_missing_data(self):
        smoother = BatterySmoother(alpha=0.25)
        self.assertIsNone(smoother.update(None))
        self.assertAlmostEqual(smoother.update(8.0), 8.0)
        self.assertAlmostEqual(smoother.update(6.0), 7.5)
        self.assertIsNone(smoother.update(float("nan")))
        self.assertIsNone(smoother.update(-1))
        self.assertAlmostEqual(smoother.update(7.5), 7.5)

    def test_smoother_rejects_bad_configuration_and_out_of_range_samples(self):
        for alpha in (0, 1.1, math.nan, True):
            with self.subTest(alpha=alpha), self.assertRaises((TypeError, ValueError)):
                BatterySmoother(alpha=alpha)
        smoother = BatterySmoother()
        self.assertIsNone(smoother.update(33))
        self.assertIsNone(smoother.voltage)


class AlarmTests(unittest.TestCase):
    def test_startup_below_threshold_selects_correct_alarm(self):
        self.assertEqual(AlarmMachine().update(69).event, "notice")
        result = AlarmMachine().update(45)
        self.assertEqual((result.state, result.event, result.urgent_active),
                         ("urgent", "urgent", True))

    def test_notice_only_once_until_rearmed_at_75(self):
        machine = AlarmMachine()
        self.assertIsNone(machine.update(71).event)
        self.assertEqual(machine.update(70).event, "notice")
        self.assertIsNone(machine.update(65).event)
        self.assertIsNone(machine.update(74).event)
        self.assertIsNone(machine.update(70).event)
        machine.update(75)
        self.assertEqual(machine.update(70).event, "notice")

    def test_urgent_remains_active_but_mute_holds_until_55(self):
        machine = AlarmMachine()
        self.assertEqual(machine.update(50).event, "urgent")
        self.assertTrue(machine.mute_urgent())
        for percent in (49, 51, 50):
            result = machine.update(percent)
            self.assertIsNone(result.event)
            self.assertEqual(result.state, "urgent" if percent <= 50 else "notice")
            self.assertTrue(result.muted)
        self.assertFalse(machine.update(55).muted)
        self.assertEqual(machine.update(50).event, "urgent")

    def test_urgent_repeats_as_state_without_repeating_event(self):
        machine = AlarmMachine()
        machine.update(49)
        result = machine.update(48)
        self.assertIsNone(result.event)
        self.assertTrue(result.urgent_active)

    def test_invalid_samples_do_not_clear_alarm_or_cross_threshold(self):
        machine = AlarmMachine()
        machine.update(48)
        for invalid in (None, math.nan, -1, 101, "75"):
            with self.subTest(invalid=invalid):
                result = machine.update(invalid)
                self.assertFalse(result.valid)
                self.assertIsNone(result.event)
                self.assertEqual(result.state, "urgent")
                self.assertFalse(result.urgent_active)  # stale samples never request sound
        self.assertEqual(machine.update(48).state, "urgent")


if __name__ == "__main__":
    unittest.main()
