import json
import math
import unittest

from calibration_core import (
    WHEEL_LABELS,
    normalize_sample,
    validate_sample_freshness,
    count_delta,
    counts_per_rev,
    mm_per_count,
    nominal_wheel_to_body,
    body_to_wheels,
    empirical_forward_scale,
    empirical_strafe_scale,
    empirical_yaw_scale,
    stationary_noise_summary,
    build_profile,
    cpp_constants,
)


class CalibrationTests(unittest.TestCase):
    def test_normalize_and_validation(self):
        sample = normalize_sample({"esp_timestamp": 10, "FL": 1, "FR": 2, "RR": 3, "RL": 4})
        self.assertEqual(sample, {"esp_timestamp": 10, "FL": 1, "FR": 2, "RR": 3, "RL": 4})
        validate_sample_freshness(sample, previous_timestamp=9, now_timestamp=10, max_age_ms=2)
        with self.assertRaises(ValueError):
            normalize_sample({"esp_timestamp": 10, "FL": 1, "FR": 2, "RR": 3, "bad": 4})
        with self.assertRaises(ValueError):
            validate_sample_freshness(sample, previous_timestamp=11)

    def test_counts_and_scale(self):
        d = count_delta({x: 10 for x in WHEEL_LABELS}, {x: 10 + i for i, x in enumerate(WHEEL_LABELS)})
        self.assertEqual(d, {"FL": 0, "FR": 1, "RR": 2, "RL": 3})
        cpr = counts_per_rev({x: 100 for x in WHEEL_LABELS}, 2)
        self.assertEqual(cpr["FL"], 50)
        self.assertAlmostEqual(mm_per_count(100, 50), math.pi * 2)
        with self.assertRaises(ValueError):
            counts_per_rev(d, 0)

    def test_nominal_and_empirical_calculations(self):
        wheels = {x: 10.0 for x in WHEEL_LABELS}
        body = nominal_wheel_to_body(wheels, wheelbase_mm=200, track_width_mm=100)
        self.assertAlmostEqual(body["forward_mm"], 10)
        self.assertAlmostEqual(body["strafe_mm"], 0)
        self.assertAlmostEqual(body["yaw_rad"], 0)
        self.assertEqual(body_to_wheels(body["forward_mm"], 0, 0, 200, 100), wheels)
        self.assertAlmostEqual(empirical_forward_scale(wheels, 11, 1), 1.1)
        self.assertAlmostEqual(empirical_strafe_scale({"FL": -10, "FR": 10, "RR": 10, "RL": -10}, 11, 1), 1.1)
        k = (200 + 100) / 2
        self.assertAlmostEqual(empirical_yaw_scale({"FL": -k * math.pi, "FR": k * math.pi, "RR": -k * math.pi, "RL": k * math.pi}, math.pi, 200, 100, 1), 1.0)

    def test_noise_profile_and_cpp_are_json_ready(self):
        summary = stationary_noise_summary([
            {"FL": 1, "FR": 2, "RR": 3, "RL": 4},
            {"FL": 2, "FR": 2, "RR": 5, "RL": 3},
        ])
        self.assertEqual(summary["max_abs_change"], 2)
        profile = build_profile(measured={"forward": 1}, entered={"diameter_mm": 100}, fitted={"forward_scale": 1.1})
        json.dumps(profile)
        self.assertIn("CAL_FORWARD_SCALE", cpp_constants(profile))


if __name__ == "__main__":
    unittest.main()
