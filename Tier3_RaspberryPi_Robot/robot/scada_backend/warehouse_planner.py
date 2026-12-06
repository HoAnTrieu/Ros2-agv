"""
Warehouse Planner & Optimization module for AGV Mecanum Web SCADA.
Calculates optimal bin placement (Euclidean shortest path) and enforces
strict atomic Occupancy Locks to prevent collision or double-stacking.
"""

import math
from typing import Any, Dict, Optional, Tuple

try:
    from Tier3_RaspberryPi_Robot.robot.scada_backend.database import (
        get_all_racks,
        get_connection,
        update_rack_status,
    )
except ImportError:
    from scada_backend.database import (
        get_all_racks,
        get_connection,
        update_rack_status,
    )



def find_optimal_rack_for_inbound(
    db_path: str, current_pose: Tuple[float, float]
) -> Optional[Dict[str, Any]]:
    """
    Finds the nearest EMPTY rack from current_pose (x, y) to minimize travel distance and battery usage.
    Returns None if warehouse is fully occupied.
    """
    all_racks = get_all_racks(db_path)
    empty_racks = [r for r in all_racks if r["status"] == "EMPTY"]
    if not empty_racks:
        return None

    cur_x, cur_y = current_pose
    best_rack = None
    min_dist_sq = float("inf")

    for rack in empty_racks:
        dx = rack["x"] - cur_x
        dy = rack["y"] - cur_y
        dist_sq = dx * dx + dy * dy
        if dist_sq < min_dist_sq:
            min_dist_sq = dist_sq
            best_rack = rack

    return best_rack


def is_rack_available(db_path: str, rack_id: str) -> bool:
    """Checks if a rack is currently in 'EMPTY' status."""
    with get_connection(db_path) as conn:
        cursor = conn.cursor()
        cursor.execute("SELECT status FROM racks WHERE rack_id = ?", (rack_id,))
        row = cursor.fetchone()
        if not row:
            return False
        return row["status"] == "EMPTY"


def allocate_rack(db_path: str, rack_id: str, item_id: str) -> bool:
    """
    Atomically allocates a rack for an item.
    Enforces Occupancy Lock: Only updates if status is currently 'EMPTY'.
    Returns True if successfully reserved/occupied, False if already taken.
    """
    with get_connection(db_path) as conn:
        cursor = conn.cursor()
        cursor.execute("""
            UPDATE racks
            SET status = 'OCCUPIED', item_id = ?, updated_at = CURRENT_TIMESTAMP
            WHERE rack_id = ? AND status = 'EMPTY';
        """, (item_id, rack_id))
        conn.commit()
        return cursor.rowcount > 0


def release_rack(db_path: str, rack_id: str) -> bool:
    """Releases an occupied rack back to 'EMPTY' status."""
    with get_connection(db_path) as conn:
        cursor = conn.cursor()
        cursor.execute("""
            UPDATE racks
            SET status = 'EMPTY', item_id = NULL, updated_at = CURRENT_TIMESTAMP
            WHERE rack_id = ?;
        """, (rack_id,))
        conn.commit()
        return cursor.rowcount > 0
