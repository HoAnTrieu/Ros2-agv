"""Offline Mecanum measurements; never sends commands to the robot."""
import csv
import math
from calibration_core import WHEEL_LABELS, counts_per_rev, nominal_wheel_to_body


def wheel_calibration(forward, reverse, turns):
    if turns <= 0:
        raise ValueError('Turns must be positive')
    if set(forward) != set(WHEEL_LABELS) or set(reverse) != set(WHEEL_LABELS):
        raise ValueError('Four labeled wheel counts required')
    signs = {}
    for wheel in WHEEL_LABELS:
        a, b = forward[wheel], reverse[wheel]
        if a == 0 or b == 0 or a * b >= 0:
            raise ValueError('Forward/reverse wheel signs must oppose: ' + wheel)
        signs[wheel] = 1 if a > 0 else -1
    cpr = counts_per_rev({w: (abs(forward[w]) + abs(reverse[w])) / 2 for w in WHEEL_LABELS}, turns)
    return cpr, signs


def fit_run(delta, measured, mode, diameter, wheelbase, track, cpr, signs):
    if mode not in ('forward', 'strafe_right', 'yaw_ccw'):
        raise ValueError('Choose forward, strafe_right or yaw_ccw')
    if not math.isfinite(measured) or measured <= 0:
        raise ValueError('Measured positive distance (mm) or angle (rad) required')
    if any(not math.isfinite(v) or v <= 0 for v in (diameter, wheelbase, track)):
        raise ValueError('Dimensions must be positive')
    if any(set(x) != set(WHEEL_LABELS) for x in (delta, cpr, signs)):
        raise ValueError('Four labeled wheel values required')
    travel = {}
    for w in WHEEL_LABELS:
        if cpr[w] <= 0 or signs[w] not in (-1, 1):
            raise ValueError('Valid CPR and sign required for ' + w)
        travel[w] = delta[w] * signs[w] * math.pi * diameter / cpr[w]
    nominal = nominal_wheel_to_body(travel, wheelbase, track)
    key = {'forward': 'forward_mm', 'strafe_right': 'strafe_mm', 'yaw_ccw': 'yaw_rad'}[mode]
    predicted = nominal[key]
    if predicted <= 0:
        raise ValueError('Wheel counts do not indicate requested positive direction')
    return {'mode': mode, 'predicted': predicted, 'measured': measured, 'scale': measured / predicted, 'wheel_mm': travel}


def load_run(file):
    rows = list(csv.DictReader(file))
    if len(rows) < 2:
        raise ValueError('CSV needs at least two samples')
    required = {'esp_timestamp', *WHEEL_LABELS}
    if not required.issubset(rows[0]):
        raise ValueError('CSV lacks ESP time or wheel counts')
    try:
        times = [int(row['esp_timestamp']) for row in rows]
        if any(b <= a for a, b in zip(times, times[1:])):
            raise ValueError('CSV timestamps must increase')
        delta = {w: int(rows[-1][w]) - int(rows[0][w]) for w in WHEEL_LABELS}
    except (TypeError, ValueError) as exc:
        raise ValueError('Invalid CSV counts/timestamps: ' + str(exc)) from exc
    return delta, rows[0].get('mode', ''), rows[0].get('surface', ''), len(rows)
