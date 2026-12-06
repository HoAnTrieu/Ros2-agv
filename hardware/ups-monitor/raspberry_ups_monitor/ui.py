"""Hardware-independent, monochrome 128 x 64 UPS display artwork."""

import math

from PIL import Image, ImageDraw, ImageFont


def _number(value):
    """Return a finite numeric reading, or None for unavailable readings."""
    try:
        number = float(value)
    except (TypeError, ValueError, OverflowError):
        return None
    return number if math.isfinite(number) else None


def _reading(value, precision, suffix):
    number = _number(value)
    return (f"{number:.{precision}f}" if number is not None else "--") + suffix


def render_dashboard(*, percent, voltage, current, cpu_temp, ram_percent,
                     alarm, error):
    """Render readings as a 1-bit image; no display or sensor access occurs.

    Readings may be None or non-finite when unavailable. ``error`` is a
    truthy value if the power reading has failed; in that case no stale
    readings are presented. Current is in amperes and temperature in Celsius.
    """
    image = Image.new("1", (128, 64), 0)
    draw = ImageDraw.Draw(image)
    font = ImageFont.load_default()

    if error:
        draw.rectangle((0, 0, 127, 13), fill=1)
        draw.text((4, 1), "READ ERROR", font=font, fill=0)
        draw.text((4, 22), "Power data unavailable", font=font, fill=1)
        draw.text((4, 40), "Check sensor connection", font=font, fill=1)
        if alarm:
            draw.text((4, 53), "CHARGE NOW", font=font, fill=1)
        return image

    level = _number(percent)
    level = min(100, max(0, level)) if level is not None else None
    level_text = str(round(level)) if level is not None else "--"

    # A nearest-neighbour enlargement keeps the primary reading crisp on OLED.
    digits = Image.new("1", (40, 14), 0)
    ImageDraw.Draw(digits).text((0, 0), level_text, font=font, fill=1)
    image.paste(digits.resize((80, 28), Image.Resampling.NEAREST), (2, 0))
    draw.text((53, 14), "%", font=font, fill=1)
    draw.text((76, 2), _reading(voltage, 2, "V"), font=font, fill=1)
    draw.text((76, 16), _reading(current, 2, "A"), font=font, fill=1)

    # The battery gauge has a distinct outline even for a zero reading.
    draw.rectangle((2, 31, 125, 37), outline=1)
    if level is not None:
        width = round(120 * level / 100)
        if width:
            draw.rectangle((4, 33, 3 + width, 35), fill=1)

    draw.text((2, 40), "CPU " + _reading(cpu_temp, 0, "C"), font=font, fill=1)
    draw.text((68, 40), "RAM " + _reading(ram_percent, 0, "%"), font=font, fill=1)
    if alarm:
        draw.rectangle((0, 52, 127, 63), fill=1)
        draw.text((34, 52), "CHARGE NOW", font=font, fill=0)
    return image
