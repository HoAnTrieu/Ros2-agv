import unittest
from unittest.mock import patch

from PIL import ImageDraw

from raspberry_ups_monitor.ui import render_dashboard


class DashboardTests(unittest.TestCase):
    def render(self, **changes):
        values = dict(percent=75, voltage=12.34, current=-0.56,
                      cpu_temp=48.2, ram_percent=63, alarm=False, error=None)
        values.update(changes)
        return render_dashboard(**values)

    def texts(self, **changes):
        drawn = []
        original = ImageDraw.ImageDraw.text

        def capture(draw, xy, text, *args, **kwargs):
            drawn.append(str(text))
            return original(draw, xy, text, *args, **kwargs)

        with patch.object(ImageDraw.ImageDraw, "text", capture):
            self.render(**changes)
        return " ".join(drawn)

    def test_image_is_oled_ready_and_deterministic(self):
        image = self.render()
        self.assertEqual((image.mode, image.size), ("1", (128, 64)))
        self.assertEqual(image.tobytes(), self.render().tobytes())
        self.assertIsNotNone(image.getbbox())

    def test_values_and_sign_are_visible(self):
        text = self.texts()
        for value in ("75", "%", "12.34V", "-0.56A", "48", "63%"):
            self.assertIn(value, text)

    def test_alarm_and_failure_have_clear_messages(self):
        self.assertIn("CHARGE NOW", self.texts(alarm=True))
        text = self.texts(error="sensor offline")
        self.assertIn("READ ERROR", text)
        self.assertNotIn("12.34V", text)

    def test_missing_and_nonfinite_values_show_fallback(self):
        text = self.texts(percent=None, voltage=float("nan"), current=None,
                          cpu_temp=None, ram_percent=None)
        self.assertIn("--", text)
        self.assertNotIn("nan", text.lower())

    def test_bar_clamps_out_of_range(self):
        self.assertEqual(self.render(percent=-10).tobytes(), self.render(percent=0).tobytes())
        self.assertEqual(self.render(percent=110).tobytes(), self.render(percent=100).tobytes())
        self.assertNotEqual(self.render(percent=0).tobytes(), self.render(percent=100).tobytes())


if __name__ == "__main__":
    unittest.main()
