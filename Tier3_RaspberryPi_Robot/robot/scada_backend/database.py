"""
Database module for AGV Mecanum Web SCADA & Warehouse Management (SQLite).
Handles warehouse profiles, racks matrix, orders, and mission telemetry logs.
"""

import contextlib
import json
import sqlite3
from typing import Any, Dict, List, Optional


@contextlib.contextmanager
def get_connection(db_path: str):
    conn = sqlite3.connect(db_path)
    conn.row_factory = sqlite3.Row
    try:
        yield conn
    finally:
        conn.close()


def init_db(db_path: str) -> None:
    """Initialize database tables with indexes and foreign keys."""
    with get_connection(db_path) as conn:
        cursor = conn.cursor()

        # 1. Warehouse configs (Profiles)
        cursor.execute("""
            CREATE TABLE IF NOT EXISTS warehouse_configs (
                id INTEGER PRIMARY KEY AUTOINCREMENT,
                name TEXT UNIQUE NOT NULL,
                map_path TEXT NOT NULL,
                floor_profile TEXT NOT NULL,
                stations_json TEXT NOT NULL,
                created_at TIMESTAMP DEFAULT CURRENT_TIMESTAMP,
                updated_at TIMESTAMP DEFAULT CURRENT_TIMESTAMP
            );
        """)

        # 2. Racks & Bins matrix
        cursor.execute("""
            CREATE TABLE IF NOT EXISTS racks (
                rack_id TEXT PRIMARY KEY,
                x REAL NOT NULL,
                y REAL NOT NULL,
                yaw REAL NOT NULL,
                status TEXT NOT NULL DEFAULT 'EMPTY', -- EMPTY, RESERVED, OCCUPIED
                item_id TEXT,
                updated_at TIMESTAMP DEFAULT CURRENT_TIMESTAMP
            );
        """)

        # 3. Orders queue
        cursor.execute("""
            CREATE TABLE IF NOT EXISTS orders (
                order_id INTEGER PRIMARY KEY AUTOINCREMENT,
                order_type TEXT NOT NULL, -- INBOUND, OUTBOUND
                rack_id TEXT NOT NULL,
                item_id TEXT NOT NULL,
                status TEXT NOT NULL DEFAULT 'PENDING', -- PENDING, IN_PROGRESS, COMPLETED, CANCELLED
                created_at TIMESTAMP DEFAULT CURRENT_TIMESTAMP,
                completed_at TIMESTAMP,
                FOREIGN KEY (rack_id) REFERENCES racks(rack_id)
            );
        """)

        # 4. Mission logs
        cursor.execute("""
            CREATE TABLE IF NOT EXISTS mission_logs (
                id INTEGER PRIMARY KEY AUTOINCREMENT,
                order_id INTEGER,
                distance REAL DEFAULT 0.0,
                v_bat_start REAL,
                v_bat_end REAL,
                status TEXT NOT NULL, -- SUCCESS, FAILED, ABORTED_ESTOP
                timestamp TIMESTAMP DEFAULT CURRENT_TIMESTAMP,
                FOREIGN KEY (order_id) REFERENCES orders(order_id)
            );
        """)

        conn.commit()


def save_warehouse_config(db_path: str, name: str, map_path: str, floor_profile: str, stations: Dict[str, Any]) -> None:
    stations_json = json.dumps(stations)
    with get_connection(db_path) as conn:
        cursor = conn.cursor()
        cursor.execute("""
            INSERT INTO warehouse_configs (name, map_path, floor_profile, stations_json, updated_at)
            VALUES (?, ?, ?, ?, CURRENT_TIMESTAMP)
            ON CONFLICT(name) DO UPDATE SET
                map_path = excluded.map_path,
                floor_profile = excluded.floor_profile,
                stations_json = excluded.stations_json,
                updated_at = CURRENT_TIMESTAMP;
        """, (name, map_path, floor_profile, stations_json))
        conn.commit()


def get_warehouse_config(db_path: str, name: str) -> Optional[Dict[str, Any]]:
    with get_connection(db_path) as conn:
        cursor = conn.cursor()
        cursor.execute("SELECT name, map_path, floor_profile, stations_json FROM warehouse_configs WHERE name = ?", (name,))
        row = cursor.fetchone()
        if not row:
            return None
        return {
            "name": row["name"],
            "map_path": row["map_path"],
            "floor_profile": row["floor_profile"],
            "stations": json.loads(row["stations_json"])
        }


def list_warehouse_configs(db_path: str) -> List[str]:
    with get_connection(db_path) as conn:
        cursor = conn.cursor()
        cursor.execute("SELECT name FROM warehouse_configs ORDER BY name ASC")
        return [row["name"] for row in cursor.fetchall()]


def add_rack(db_path: str, rack_id: str, x: float, y: float, yaw: float, status: str = "EMPTY", item_id: Optional[str] = None) -> None:
    with get_connection(db_path) as conn:
        cursor = conn.cursor()
        cursor.execute("""
            INSERT INTO racks (rack_id, x, y, yaw, status, item_id, updated_at)
            VALUES (?, ?, ?, ?, ?, ?, CURRENT_TIMESTAMP)
            ON CONFLICT(rack_id) DO UPDATE SET
                x = excluded.x,
                y = excluded.y,
                yaw = excluded.yaw,
                status = excluded.status,
                item_id = excluded.item_id,
                updated_at = CURRENT_TIMESTAMP;
        """, (rack_id, x, y, yaw, status, item_id))
        conn.commit()


def get_all_racks(db_path: str) -> List[Dict[str, Any]]:
    with get_connection(db_path) as conn:
        cursor = conn.cursor()
        cursor.execute("SELECT rack_id, x, y, yaw, status, item_id FROM racks ORDER BY rack_id ASC")
        return [dict(row) for row in cursor.fetchall()]


def update_rack_status(db_path: str, rack_id: str, status: str, item_id: Optional[str] = None) -> None:
    with get_connection(db_path) as conn:
        cursor = conn.cursor()
        cursor.execute("""
            UPDATE racks
            SET status = ?, item_id = ?, updated_at = CURRENT_TIMESTAMP
            WHERE rack_id = ?
        """, (status, item_id, rack_id))
        conn.commit()


def create_order(db_path: str, order_type: str, rack_id: str, item_id: str) -> int:
    with get_connection(db_path) as conn:
        cursor = conn.cursor()
        cursor.execute("""
            INSERT INTO orders (order_type, rack_id, item_id, status)
            VALUES (?, ?, ?, 'PENDING')
        """, (order_type, rack_id, item_id))
        conn.commit()
        return cursor.lastrowid


def update_order_status(db_path: str, order_id: int, status: str) -> None:
    with get_connection(db_path) as conn:
        cursor = conn.cursor()
        if status in ("COMPLETED", "CANCELLED"):
            cursor.execute("""
                UPDATE orders
                SET status = ?, completed_at = CURRENT_TIMESTAMP
                WHERE order_id = ?
            """, (status, order_id))
        else:
            cursor.execute("""
                UPDATE orders
                SET status = ?
                WHERE order_id = ?
            """, (status, order_id))
        conn.commit()


def get_active_orders(db_path: str) -> List[Dict[str, Any]]:
    with get_connection(db_path) as conn:
        cursor = conn.cursor()
        cursor.execute("""
            SELECT order_id, order_type, rack_id, item_id, status, created_at
            FROM orders
            WHERE status IN ('PENDING', 'IN_PROGRESS')
            ORDER BY order_id ASC
        """)
        return [dict(row) for row in cursor.fetchall()]


def get_all_orders(db_path: str, limit: int = 50) -> List[Dict[str, Any]]:
    with get_connection(db_path) as conn:
        cursor = conn.cursor()
        cursor.execute("""
            SELECT order_id, order_type, rack_id, item_id, status, created_at, completed_at
            FROM orders
            ORDER BY order_id DESC
            LIMIT ?
        """, (limit,))
        return [dict(row) for row in cursor.fetchall()]


def reset_standard_racks(db_path: str) -> List[Dict[str, Any]]:
    standard_racks = [
        {"rack_id": "A1", "x": 1.0, "y": 1.0, "yaw": 0.0, "status": "EMPTY", "item_id": None},
        {"rack_id": "A2", "x": 1.0, "y": 2.0, "yaw": 0.0, "status": "EMPTY", "item_id": None},
        {"rack_id": "B1", "x": 2.5, "y": 1.0, "yaw": 0.0, "status": "EMPTY", "item_id": None},
        {"rack_id": "B2", "x": 2.5, "y": 2.0, "yaw": 0.0, "status": "EMPTY", "item_id": None},
    ]
    for r in standard_racks:
        add_rack(db_path, r["rack_id"], r["x"], r["y"], r["yaw"], r["status"], r["item_id"])
    return standard_racks


def log_mission(db_path: str, order_id: Optional[int], distance: float, v_bat_start: float, v_bat_end: float, status: str) -> None:
    with get_connection(db_path) as conn:
        cursor = conn.cursor()
        cursor.execute("""
            INSERT INTO mission_logs (order_id, distance, v_bat_start, v_bat_end, status)
            VALUES (?, ?, ?, ?, ?)
        """, (order_id, distance, v_bat_start, v_bat_end, status))
        conn.commit()


def get_mission_logs(db_path: str) -> List[Dict[str, Any]]:
    with get_connection(db_path) as conn:
        cursor = conn.cursor()
        cursor.execute("""
            SELECT id, order_id, distance, v_bat_start, v_bat_end, status, timestamp
            FROM mission_logs
            ORDER BY id DESC
        """)
        return [dict(row) for row in cursor.fetchall()]
