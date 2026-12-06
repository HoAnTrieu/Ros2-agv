"""Bounded, atomic storage for device-bound controller mappings (not motion state)."""
import json
import math
import os
import tempfile
import threading


def validate_profile(value):
    if not isinstance(value, dict) or set(value) != {'name', 'mapping'}:
        raise ValueError('Invalid profile')
    name, m = value['name'], value['mapping']
    if not isinstance(name, str) or not 1 <= len(name.strip()) <= 64 or not isinstance(m, dict):
        raise ValueError('Invalid profile name or mapping')
    if set(m) != {'device', 'x', 'y', 'yaw', 'xSign', 'ySign', 'yawSign', 'rt', 'stop'}:
        raise ValueError('Invalid mapping fields')
    device = m['device']
    if not isinstance(device, str) or len(device) > 1024:
        raise ValueError('Invalid device')
    identity = json.loads(device)
    if not isinstance(identity, list) or len(identity) != 4:
        raise ValueError('Invalid device identity')
    label, mapping, axes, buttons = identity
    if not isinstance(label, str) or not isinstance(mapping, str) or type(axes) is not int or type(buttons) is not int or not 4 <= axes <= 64 or not 8 <= buttons <= 128:
        raise ValueError('Invalid device shape')
    def index(v, count):
        return type(v) is int and 0 <= v < count
    if not all(index(m[k], axes) for k in ('x', 'y', 'yaw')) or len({m['x'], m['y'], m['yaw']}) != 3:
        raise ValueError('Invalid axes')
    if not all(type(m[k]) is int and m[k] in (-1, 1) for k in ('xSign', 'ySign', 'yawSign')) or not index(m['stop'], buttons):
        raise ValueError('Invalid signs or STOP')
    r = m['rt']
    if not isinstance(r, dict) or set(r) != {'kind', 'index', 'rest', 'full'} or r['kind'] not in ('button', 'axis'):
        raise ValueError('Invalid RT')
    button = r['kind'] == 'button'
    if not index(r['index'], buttons if button else axes) or not all(type(r[k]) in (int, float) and math.isfinite(r[k]) and (0 if button else -1) <= r[k] <= 1 for k in ('rest', 'full')) or abs(r['full'] - r['rest']) < .5:
        raise ValueError('Invalid RT range')
    if (button and r['index'] == m['stop']) or (not button and r['index'] in (m['x'], m['y'], m['yaw'])):
        raise ValueError('RT overlaps another control')
    # Canonical JS-compatible identity, independent of JSON spacing.
    m = {**m, 'device': json.dumps(identity, ensure_ascii=False, separators=(',', ':'))}
    return {'name': name.strip(), 'mapping': m}


class ControllerProfiles:
    def __init__(self, path):
        self.path = os.path.expanduser(path)
        self.lock = threading.Lock()

    def _read(self):
        try:
            with open(self.path, encoding='utf-8') as f:
                raw = f.read(131073)
        except FileNotFoundError:
            return []
        if len(raw) > 131072:
            raise ValueError('Profile store too large')
        data = json.loads(raw)
        if not isinstance(data, list) or len(data) > 32:
            raise ValueError('Invalid profile store')
        return [validate_profile(p) for p in data]

    def list(self):
        with self.lock:
            return self._read()

    def save(self, profile):
        with self.lock:
            items = self._read()
            items = [p for p in items if p['mapping']['device'] != profile['mapping']['device']]
            if len(items) >= 32:
                raise ValueError('Maximum 32 controller profiles')
            items.append(profile)
            folder = os.path.dirname(os.path.abspath(self.path))
            os.makedirs(folder, exist_ok=True)
            fd, temporary = tempfile.mkstemp(dir=folder, prefix='.controller-')
            try:
                with os.fdopen(fd, 'w', encoding='utf-8') as f:
                    json.dump(items, f, ensure_ascii=False)
                    f.flush()
                    os.fsync(f.fileno())
                os.replace(temporary, self.path)
            finally:
                if os.path.exists(temporary):
                    os.unlink(temporary)
            return profile
