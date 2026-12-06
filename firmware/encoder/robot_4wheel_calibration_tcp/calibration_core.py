"""Pure, stdlib-only calculations for the four-wheel Mecanum calibration tool.

Wheel labels and signs are intentionally not inferred here: ``FL, FR, RR, RL``
and the signs present in telemetry are the contract supplied by the firmware.
Distances are millimetres, angles radians, and encoder counts are integer-like
numbers (though numeric values are accepted for synthetic data).
"""

import math
from datetime import datetime, timezone

WHEEL_LABELS = ("FL", "FR", "RR", "RL")


def _positive(value, name):
    if not isinstance(value, (int, float)) or isinstance(value, bool) or value <= 0:
        raise ValueError(name + " must be positive")
    return float(value)


def _wheels(values, name="wheel values"):
    if not isinstance(values, dict) or set(values) != set(WHEEL_LABELS):
        raise ValueError(name + " must contain exactly FL, FR, RR, RL")
    if any(not isinstance(values[x], (int, float)) or isinstance(values[x], bool) for x in WHEEL_LABELS):
        raise ValueError(name + " must be numeric")
    return {x: values[x] for x in WHEEL_LABELS}


def normalize_sample(sample):
    """Return a canonical sample with an integer/numeric ``esp_timestamp``."""
    if not isinstance(sample, dict):
        raise ValueError("sample must be a mapping")
    if set(sample) != {"esp_timestamp", *WHEEL_LABELS}:
        raise ValueError("sample requires esp_timestamp and exactly FL, FR, RR, RL")
    timestamp = sample["esp_timestamp"]
    if not isinstance(timestamp, (int, float)) or isinstance(timestamp, bool):
        raise ValueError("esp_timestamp must be numeric")
    return {"esp_timestamp": timestamp, **_wheels({x: sample[x] for x in WHEEL_LABELS})}


def validate_sample_freshness(sample, previous_timestamp=None, now_timestamp=None, max_age_ms=None):
    """Validate labels, monotonic ESP time, and optional age in milliseconds."""
    sample = normalize_sample(sample)
    timestamp = sample["esp_timestamp"]
    if previous_timestamp is not None and timestamp <= previous_timestamp:
        raise ValueError("sample timestamp must be strictly increasing")
    if now_timestamp is not None:
        if timestamp > now_timestamp:
            raise ValueError("sample timestamp is in the future")
        if max_age_ms is not None:
            _positive(max_age_ms, "max_age_ms")
            if now_timestamp - timestamp > max_age_ms:
                raise ValueError("sample is stale")
    return sample


def count_delta(start, end):
    """Compute signed end-minus-start encoder counts per wheel."""
    a, b = _wheels(start, "start"), _wheels(end, "end")
    return {x: b[x] - a[x] for x in WHEEL_LABELS}


def counts_per_rev(delta, turns):
    """CPR is ``abs(count delta) / marked turns`` for each wheel."""
    turns = _positive(turns, "turns")
    return {x: abs(v) / turns for x, v in _wheels(delta).items()}


def mm_per_count(diameter_mm, cpr):
    """Wheel circumference divided by counts per revolution."""
    diameter_mm = _positive(diameter_mm, "diameter_mm")
    cpr = _positive(cpr, "cpr")
    return math.pi * diameter_mm / cpr


def nominal_wheel_to_body(wheel_distances, wheelbase_mm, track_width_mm):
    """Convert wheel travel to body travel using the standard Mecanum model.

    ``k=(wheelbase+track)/2`` and wheel signs are:
    FL=f-s-k*yaw, FR=f+s+k*yaw, RR=f+s-k*yaw, RL=f-s+k*yaw.
    """
    w = _wheels(wheel_distances)
    k = (_positive(wheelbase_mm, "wheelbase_mm") + _positive(track_width_mm, "track_width_mm")) / 2
    return {
        "forward_mm": (w["FL"] + w["FR"] + w["RR"] + w["RL"]) / 4,
        "strafe_mm": (-w["FL"] + w["FR"] + w["RR"] - w["RL"]) / 4,
        "yaw_rad": (-w["FL"] + w["FR"] - w["RR"] + w["RL"]) / (4 * k),
    }


def body_to_wheels(forward_mm, strafe_mm, yaw_rad, wheelbase_mm, track_width_mm):
    """Inverse of :func:`nominal_wheel_to_body`, preserving the label order."""
    if not all(isinstance(v, (int, float)) for v in (forward_mm, strafe_mm, yaw_rad)):
        raise ValueError("body values must be numeric")
    k = (_positive(wheelbase_mm, "wheelbase_mm") + _positive(track_width_mm, "track_width_mm")) / 2
    return {"FL": forward_mm - strafe_mm - k * yaw_rad, "FR": forward_mm + strafe_mm + k * yaw_rad,
            "RR": forward_mm + strafe_mm - k * yaw_rad, "RL": forward_mm - strafe_mm + k * yaw_rad}


def empirical_forward_scale(delta_mm, measured_distance_mm, turns=1):
    measured_distance_mm = _positive(measured_distance_mm, "distance_mm")
    nominal = nominal_wheel_to_body(delta_mm, 1, 1)["forward_mm"]
    if nominal == 0: raise ValueError("encoder delta produces zero forward travel")
    return measured_distance_mm / (nominal * _positive(turns, "turns"))


def empirical_strafe_scale(delta_mm, measured_distance_mm, turns=1):
    measured_distance_mm = _positive(measured_distance_mm, "distance_mm")
    nominal = nominal_wheel_to_body(delta_mm, 1, 1)["strafe_mm"]
    if nominal == 0: raise ValueError("encoder delta produces zero strafe travel")
    return measured_distance_mm / (nominal * _positive(turns, "turns"))


def empirical_yaw_scale(delta_mm, measured_angle_rad, wheelbase_mm, track_width_mm, turns=1):
    measured_angle_rad = _positive(measured_angle_rad, "angle_rad")
    nominal = nominal_wheel_to_body(delta_mm, wheelbase_mm, track_width_mm)["yaw_rad"]
    if nominal == 0: raise ValueError("encoder delta produces zero yaw")
    return measured_angle_rad / (nominal * _positive(turns, "turns"))


def stationary_noise_summary(samples):
    if not samples: raise ValueError("samples are required")
    rows = [_wheels(s, "stationary sample") for s in samples]
    changes = [{x: rows[i][x] - rows[i - 1][x] for x in WHEEL_LABELS} for i in range(1, len(rows))]
    return {"sample_count": len(rows), "max_abs_change": max((abs(v) for d in changes for v in d.values()), default=0),
            "total_abs_change": {x: sum(abs(d[x]) for d in changes) for x in WHEEL_LABELS},
            "net_change": {x: rows[-1][x] - rows[0][x] for x in WHEEL_LABELS}}


def build_profile(measured=None, entered=None, fitted=None, **metadata):
    """Build a JSON-ready profile while keeping measured/entered/fitted separate."""
    profile = {"measured": measured or {}, "entered": entered or {}, "fitted": fitted or {}}
    profile.update(metadata)
    profile.setdefault("created_utc", datetime.now(timezone.utc).isoformat())
    return profile


def cpp_constants(profile):
    fitted = profile.get("fitted", {})
    names = {"forward_scale": "CAL_FORWARD_SCALE", "strafe_scale": "CAL_STRAFE_SCALE", "yaw_scale": "CAL_YAW_SCALE"}
    return "\n".join("constexpr double %s = %.17g;" % (cpp, float(fitted[key])) for key, cpp in names.items() if key in fitted)
