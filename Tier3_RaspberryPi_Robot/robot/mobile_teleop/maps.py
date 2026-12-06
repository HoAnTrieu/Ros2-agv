"""Navigation map export without overwriting any existing saved name."""
import os
from pathlib import Path
import subprocess
import tempfile
import threading
import unicodedata
import yaml


class MapStore:
    def __init__(self, directory, backup_directory, saver=None):
        self.directory = Path(directory).expanduser()
        self.backup = Path(backup_directory).expanduser()
        self.saver = saver or self._ros_save
        self.lock = threading.Lock()

    @staticmethod
    def name(value):
        value = unicodedata.normalize('NFC', value.strip())
        if not 1 <= len(value) <= 64 or not value[0].isalnum() or any(not (c.isalnum() or c in ' _-') for c in value):
            raise ValueError('Tên map: 1–64 chữ/số, dấu cách, _ hoặc -; bắt đầu bằng chữ/số')
        return value

    def list_maps(self):
        result = {}
        for folder in (self.directory, self.backup):
            if not folder.exists():
                continue
            for path in sorted(folder.iterdir()):
                if path.suffix.lower() not in ('.yaml', '.pgm', '.png') or path.name.startswith('.'):
                    continue
                key = unicodedata.normalize('NFC', path.stem).casefold()
                entry = result.setdefault(key, {'name': path.stem, 'available': False, 'modified': 0})
                entry['modified'] = max(entry['modified'], path.stat().st_mtime)
                y = folder / (path.stem + '.yaml')
                if y.is_file() and y.stat().st_size > 0:
                    try:
                        data = yaml.safe_load(y.read_text(encoding='utf-8'))
                        image = (folder / data['image']).resolve()
                        # Listing is read-only; do not follow map references outside this directory.
                        entry['available'] |= image.parent == folder.resolve() and image.is_file() and image.stat().st_size > 0
                    except (OSError, ValueError, TypeError, KeyError, yaml.YAMLError):
                        pass
        return sorted(result.values(), key=lambda m: m['name'].casefold())

    @staticmethod
    def _ros_save(prefix):
        # Gateway inherits the launcher's ROS environment; user name is an argv, never shell syntax.
        result = subprocess.run(['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', str(prefix),
                                 '--fmt', 'pgm', '--occ', '0.65', '--free', '0.25',
                                 '--ros-args', '-p', 'save_map_timeout:=10.0'],
                                capture_output=True, text=True, timeout=25)
        if result.returncode:
            raise RuntimeError('ROS map saver failed: ' + (result.stderr or result.stdout)[-600:])

    def save(self, name):
        name = self.name(name)
        with self.lock:
            if any(unicodedata.normalize('NFC', m['name']).casefold() == name.casefold() for m in self.list_maps()):
                raise FileExistsError('Tên map đã tồn tại (kể cả map chưa hoàn chỉnh)')
            self.directory.mkdir(parents=True, exist_ok=True)
            with tempfile.TemporaryDirectory(prefix='.map-', dir=self.directory) as temp:
                prefix = Path(temp) / 'map'
                self.saver(prefix)
                image = prefix.with_suffix('.pgm'); description = prefix.with_suffix('.yaml')
                if not image.is_file() or image.stat().st_size < 10 or not description.is_file():
                    raise RuntimeError('Map saver did not produce a complete map')
                data = yaml.safe_load(description.read_text(encoding='utf-8'))
                if not isinstance(data, dict) or not all(k in data for k in ('resolution', 'origin', 'negate', 'occupied_thresh', 'free_thresh')):
                    raise RuntimeError('Invalid map YAML')
                data['image'] = name + '.pgm'
                description.write_text(yaml.safe_dump(data, allow_unicode=True), encoding='utf-8')
                published = []
                try:
                    # Hard links fail atomically if a target appeared; YAML published last.
                    for source, suffix in ((image, '.pgm'), (description, '.yaml')):
                        target = self.directory / (name + suffix)
                        os.link(source, target)
                        published.append(target)
                except Exception:
                    for path in published:
                        path.unlink()  # Only files this operation exclusively created.
                    raise
            return next(m for m in self.list_maps() if m['name'] == name)
