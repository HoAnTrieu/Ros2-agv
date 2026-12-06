"""Hold-to-move intent and one-run encoder CSV capture."""
import csv
from calibration_core import WHEEL_LABELS, normalize_sample


def speed_command(value):
    try:
        percent = int(value)
    except (TypeError, ValueError) as exc:
        raise ValueError('Speed must be a whole percent from 20 to 100') from exc
    if str(percent) != str(value).strip() or not 20 <= percent <= 100:
        raise ValueError('Speed must be a whole percent from 20 to 100')
    return 'SPEED,pct=' + str(percent)


class HoldController:
    def __init__(self):
        self.armed = False
        self.direction = None
        self.last_sent = None
        self.last_command = None

    def arm(self, now_ms=None):
        self.armed = True
        self.last_command = now_ms

    def press(self, direction, now_ms):
        if not self.armed or direction not in ('FWD', 'BACK', 'LEFT', 'RIGHT', 'CW', 'CCW'):
            return None
        self.direction = direction
        self.last_sent = now_ms
        self.last_command = now_ms
        return 'MAN,vector=' + direction

    def tick(self, now_ms):
        if self.armed and self.direction and now_ms - self.last_sent >= 100:
            self.last_sent = now_ms
            self.last_command = now_ms
            return 'MAN,vector=' + self.direction
        if self.armed and self.last_command is not None and now_ms - self.last_command >= 100:
            self.last_command = now_ms
            return 'PING'
        return None

    def stop(self):
        self.direction = None
        self.last_sent = None
        return 'STOP'

    def release(self):
        if self.direction:
            return self.stop()
        return None

    def disconnect(self):
        self.stop()
        self.armed = False
        self.last_command = None


class CaptureRun:
    fields = ('mode', 'surface', 'esp_timestamp', *WHEEL_LABELS)

    def __init__(self):
        self.rows = []
        self.active = False
        self.finished = False

    def start(self, mode, surface):
        if not mode.strip() or not surface.strip():
            raise ValueError('Enter run name and floor/surface')
        self.mode, self.surface = mode.strip(), surface.strip()
        self.rows = []
        self.finished = False
        self.active = True

    def add(self, sample):
        if not self.active:
            return
        sample = normalize_sample(sample)
        if self.rows and sample['esp_timestamp'] <= self.rows[-1]['esp_timestamp']:
            raise ValueError('ESP timestamp must increase')
        self.rows.append({'mode': self.mode, 'surface': self.surface, **sample})

    def finish(self):
        self.active = False
        if len(self.rows) < 2:
            raise ValueError('Run needs at least two telemetry samples')
        self.finished = True

    def invalidate(self):
        self.active = False
        self.finished = False

    def write_csv(self, file):
        if not self.finished:
            raise ValueError('Finish a valid run before exporting')
        writer = csv.DictWriter(file, fieldnames=self.fields)
        writer.writeheader()
        writer.writerows(self.rows)
