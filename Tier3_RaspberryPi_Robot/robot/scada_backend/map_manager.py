"""
Map Manager for AGV Mecanum Web SCADA.
Discovers, parses, and converts ROS 2 Humble Occupancy Grid maps (.yaml + .pgm)
into high-contrast, cyber-physical RGBA PNG images for HTML5 Canvas rendering.
"""

import io
import os
import re
from typing import Any, Dict, List, Optional, Tuple
import cv2
import numpy as np

# Candidate map directories (Pi 4 ROS 2 workspace or local backend directory)
MAP_DIRS = [
    os.environ.get("AGV_MAP_DIR", os.path.expanduser("~/ros2_ws/maps")),
    os.path.join(os.path.dirname(__file__), "maps"),
]


class MapManager:
    _instance: Optional["MapManager"] = None

    def __init__(self):
        self.active_map_id = "phong_lam_viec"
        self._cache_png: Dict[str, bytes] = {}
        self._meta_cache: Dict[str, Dict[str, Any]] = {}

    @classmethod
    def get_instance(cls) -> "MapManager":
        if cls._instance is None:
            cls._instance = MapManager()
        return cls._instance

    def _find_map_paths(self, map_id: str) -> Tuple[Optional[str], Optional[str]]:
        """Finds .yaml and .pgm file paths for a given map_id."""
        for base_dir in MAP_DIRS:
            if not os.path.exists(base_dir):
                continue
            yaml_path = os.path.join(base_dir, f"{map_id}.yaml")
            if os.path.exists(yaml_path):
                # Parse image path from yaml
                pgm_filename = f"{map_id}.pgm"
                try:
                    with open(yaml_path, "r", encoding="utf-8") as f:
                        for line in f:
                            if line.strip().startswith("image:"):
                                pgm_filename = line.split(":", 1)[1].strip()
                                break
                except Exception:
                    pass
                pgm_path = os.path.join(base_dir, pgm_filename)
                if not os.path.exists(pgm_path):
                    pgm_path = os.path.join(base_dir, f"{map_id}.pgm")
                return yaml_path, pgm_path

        return None, None

    def list_maps(self) -> List[Dict[str, Any]]:
        """Scans directories and lists all available ROS 2 maps."""
        maps = []
        seen = set()

        for base_dir in MAP_DIRS:
            if not os.path.exists(base_dir):
                continue
            for f in os.listdir(base_dir):
                if f.endswith(".yaml"):
                    map_id = f[:-5]
                    if map_id in seen:
                        continue
                    seen.add(map_id)
                    info = self.get_map_info(map_id)
                    if info:
                        maps.append(info)

        # If empty, add a default warehouse layout
        if not maps:
            maps.append({
                "id": "kho_mac_dinh",
                "name": "Bản Đồ Mặc Định (5m x 5m)",
                "resolution": 0.05,
                "origin": [-2.5, -2.5, 0.0],
                "width": 100,
                "height": 100,
                "is_active": True,
            })
        return maps

    def get_map_info(self, map_id: str) -> Optional[Dict[str, Any]]:
        """Reads YAML metadata and image dimensions for a map."""
        if map_id in self._meta_cache:
            meta = dict(self._meta_cache[map_id])
            meta["is_active"] = (map_id == self.active_map_id)
            return meta

        yaml_path, pgm_path = self._find_map_paths(map_id)
        if not yaml_path or not os.path.exists(yaml_path):
            return None

        resolution = 0.05
        origin = [-2.5, -2.5, 0.0]
        occupied_thresh = 0.65
        free_thresh = 0.25

        try:
            with open(yaml_path, "r", encoding="utf-8") as f:
                content = f.read()
                res_match = re.search(r"resolution:\s*([\d\.]+)", content)
                if res_match:
                    resolution = float(res_match.group(1))
                orig_match = re.search(r"origin:\s*\[([^\]]+)\]", content)
                if orig_match:
                    parts = [float(x.strip()) for x in orig_match.group(1).split(",")]
                    if len(parts) >= 2:
                        origin = [parts[0], parts[1], parts[2] if len(parts) > 2 else 0.0]
        except Exception:
            pass

        # Read dimensions from PGM
        width = 100
        height = 100
        if pgm_path and os.path.exists(pgm_path):
            try:
                img = cv2.imread(pgm_path, cv2.IMREAD_GRAYSCALE)
                if img is not None:
                    height, width = img.shape
            except Exception:
                pass

        title = map_id.replace("_", " ").title()
        if map_id == "phong_lam_viec":
            title = "Phòng Làm Việc (Bản đồ chuẩn)"
        elif map_id == "phong_khach":
            title = "Phòng Khách (Rộng)"

        meta = {
            "id": map_id,
            "name": title,
            "resolution": resolution,
            "origin": origin,
            "width": width,
            "height": height,
            "is_active": (map_id == self.active_map_id),
            "image_url": f"/api/map/image?id={map_id}",
        }
        self._meta_cache[map_id] = meta
        return meta

    def get_active_map_info(self) -> Dict[str, Any]:
        info = self.get_map_info(self.active_map_id)
        if not info:
            # Fallback to first available map
            all_maps = self.list_maps()
            if all_maps:
                self.active_map_id = all_maps[0]["id"]
                return all_maps[0]
            return {
                "id": "kho_mac_dinh",
                "name": "Bản Đồ Mặc Định (5m x 5m)",
                "resolution": 0.05,
                "origin": [-2.5, -2.5, 0.0],
                "width": 100,
                "height": 100,
                "is_active": True,
                "image_url": "/api/map/image?id=kho_mac_dinh",
            }
        return info

    def set_active_map(self, map_id: str) -> bool:
        yaml_path, _ = self._find_map_paths(map_id)
        if yaml_path and os.path.exists(yaml_path):
            self.active_map_id = map_id
            return True
        return False

    def get_map_rgba_png(self, map_id: str) -> bytes:
        """Converts raw PGM grayscale occupancy grid into a stylized cyber RGBA PNG."""
        if map_id in self._cache_png:
            return self._cache_png[map_id]

        _, pgm_path = self._find_map_paths(map_id)
        raw_img = None

        if pgm_path and os.path.exists(pgm_path):
            try:
                raw_img = cv2.imread(pgm_path, cv2.IMREAD_GRAYSCALE)
            except Exception:
                raw_img = None

        if raw_img is None:
            # Generate synthetic 100x100 room with walls
            h, w = 100, 100
            raw_img = np.full((h, w), 205, dtype=np.uint8)  # unknown
            # Free floor
            raw_img[10:90, 10:90] = 254
            # Walls
            raw_img[10, 10:90] = 0
            raw_img[89, 10:90] = 0
            raw_img[10:90, 10] = 0
            raw_img[10:90, 89] = 0
            # Doorway
            raw_img[10, 45:55] = 254
        else:
            h, w = raw_img.shape

        # Create 4-channel BGRA image
        rgba = np.zeros((h, w, 4), dtype=np.uint8)

        # 1. Free Space (values > 240): Dark navy floor with subtle transparency
        # B=42, G=23, R=15, Alpha=160
        free_mask = raw_img > 240
        rgba[free_mask] = [42, 23, 15, 160]

        # 2. Obstacles / Walls (values < 60): High-voltage Cyber Cyan
        # B=255, G=240, R=0, Alpha=255
        wall_mask = raw_img < 60
        rgba[wall_mask] = [255, 240, 0, 255]

        # Dilate walls by 1 pixel for glowing halo effect on canvas
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
        wall_halo = cv2.dilate(wall_mask.astype(np.uint8), kernel) > 0
        halo_only = wall_halo & ~wall_mask
        rgba[halo_only] = [200, 160, 0, 90]

        # 3. Unknown space (values ~205): transparent (alpha=0), let dark grid show
        # already zeros

        # Encode to PNG with maximum speed / minimal compression delay
        ret, buf = cv2.imencode(".png", rgba, [cv2.IMWRITE_PNG_COMPRESSION, 3])
        if ret:
            png_bytes = buf.tobytes()
            self._cache_png[map_id] = png_bytes
            return png_bytes

        return b""
