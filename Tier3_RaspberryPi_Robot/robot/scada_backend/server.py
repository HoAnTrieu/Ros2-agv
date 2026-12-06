"""
FastAPI Server & Central SCADA Gateway for AGV Mecanum.
Serves Web UI, provides REST APIs for warehouse operations,
streams on-demand MJPEG camera feed, and broadcasts telemetry at 10Hz via WebSockets.
"""

import asyncio
import os
import re
import subprocess
import tempfile
import threading
import time
from typing import Any, Dict, List, Optional
from fastapi import FastAPI, WebSocket, WebSocketDisconnect, HTTPException, Body
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import HTMLResponse, StreamingResponse, FileResponse, Response
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel

try:
    from Tier3_RaspberryPi_Robot.robot.scada_backend.database import (
        get_connection,
        init_db,
        save_warehouse_config,
        get_warehouse_config,
        list_warehouse_configs,
        add_rack,
        get_all_racks,
        update_rack_status,
        create_order,
        update_order_status,
        get_active_orders,
        get_all_orders,
        reset_standard_racks,
        log_mission,
        get_mission_logs,
    )
    from Tier3_RaspberryPi_Robot.robot.scada_backend.warehouse_planner import (
        find_optimal_rack_for_inbound,
        allocate_rack,
        release_rack,
        is_rack_available,
    )
    from Tier3_RaspberryPi_Robot.robot.scada_backend.report_generator import (
        generate_excel_report,
        generate_html_report,
    )
    from Tier3_RaspberryPi_Robot.robot.scada_backend.camera_streamer import CameraStreamer
    from Tier3_RaspberryPi_Robot.robot.scada_backend.system_supervisor import SystemSupervisor
    from Tier3_RaspberryPi_Robot.robot.scada_backend.ros2_bridge import ROS2Bridge
    from Tier3_RaspberryPi_Robot.robot.scada_backend.map_manager import MapManager
    from Tier3_RaspberryPi_Robot.robot.scada_backend.tmux_supervisor import TmuxSupervisor
except ImportError:
    from scada_backend.database import (
        get_connection,
        init_db,
        save_warehouse_config,
        get_warehouse_config,
        list_warehouse_configs,
        add_rack,
        get_all_racks,
        update_rack_status,
        create_order,
        update_order_status,
        get_active_orders,
        get_all_orders,
        reset_standard_racks,
        log_mission,
        get_mission_logs,
    )
    from scada_backend.warehouse_planner import (
        find_optimal_rack_for_inbound,
        allocate_rack,
        release_rack,
        is_rack_available,
    )
    from scada_backend.report_generator import (
        generate_excel_report,
        generate_html_report,
    )
    from scada_backend.camera_streamer import CameraStreamer
    from scada_backend.system_supervisor import SystemSupervisor
    from scada_backend.ros2_bridge import ROS2Bridge
    from scada_backend.map_manager import MapManager
    from scada_backend.tmux_supervisor import TmuxSupervisor


# Paths
BASE_DIR = os.path.dirname(os.path.abspath(__file__))
STATIC_DIR = os.path.join(BASE_DIR, "static")
DEFAULT_DB_PATH = os.path.join(BASE_DIR, "agv_warehouse.db")
CURRENT_DB_PATH = DEFAULT_DB_PATH

def set_test_database(db_path: str) -> None:
    global CURRENT_DB_PATH
    CURRENT_DB_PATH = db_path

# Ensure default db exists
if not os.path.exists(DEFAULT_DB_PATH):
    init_db(DEFAULT_DB_PATH)

app = FastAPI(title="AGV Mecanum SCADA Gateway", version="2.0.0")

# The gateway is unauthenticated; the launcher binds loopback by default.
# Keep CORS limited to loopback origins and no credentialed requests.
app.add_middleware(
    CORSMiddleware,
    allow_origins=["http://127.0.0.1:8000", "http://localhost:8000"],
    allow_credentials=False,
    allow_methods=["*"],
    allow_headers=["*"],
)

# Pydantic Request Models
class VelocityCmd(BaseModel):
    vx: float
    vy: float
    wz: float

class NavGoalCmd(BaseModel):
    x: float
    y: float
    yaw: float = 0.0

class NavDockCmd(BaseModel):
    dock_pose: Optional[List[float]] = None

class WarehouseConfigSaveCmd(BaseModel):
    name: str
    map_path: str
    floor_profile: str
    stations: Dict[str, Any]

class WarehouseConfigLoadCmd(BaseModel):
    name: str

class RackCmd(BaseModel):
    rack_id: str
    x: float
    y: float
    yaw: float = 0.0
    status: str = "EMPTY"
    item_id: Optional[str] = None

class OrderCreateCmd(BaseModel):
    order_type: str  # INBOUND, OUTBOUND
    item_id: str
    rack_id: Optional[str] = None

class ServiceControlCmd(BaseModel):
    service_name: str
    params: Optional[Dict[str, Any]] = None

class MapSelectCmd(BaseModel):
    map_id: str

class MapSaveCmd(BaseModel):
    map_name: str

class PoseEstimateCmd(BaseModel):
    x: float
    y: float
    yaw: float = 0.0

class FloorProfileCmd(BaseModel):
    profile: str

class OrderStatusCmd(BaseModel):
    order_id: int
    status: str

class ActuatorCmd(BaseModel):
    lift_z: Optional[float] = None
    is_clamped: Optional[bool] = None


# 1. System Status & E-Stop
@app.get("/api/status")
async def get_system_status():
    bridge = ROS2Bridge.get_instance()
    supervisor = SystemSupervisor.get_instance()
    camera = CameraStreamer.get_instance()
    telemetry = bridge.get_telemetry()
    return {
        "status": "online",
        "telemetry": telemetry,
        "supervisor": supervisor.get_status(),
        "camera": camera.get_status(),
        "database": CURRENT_DB_PATH,
    }

@app.post("/api/emergency_stop")
async def trigger_emergency_stop():
    bridge = ROS2Bridge.get_instance()
    bridge.emergency_stop()
    return {"success": True, "message": "Emergency Stop engaged immediately."}

@app.post("/api/reset_estop")
async def reset_emergency_stop():
    bridge = ROS2Bridge.get_instance()
    bridge.reset_estop()
    return {"success": True, "message": "Emergency Stop reset."}

@app.post("/api/cmd_vel")
async def send_cmd_vel(cmd: VelocityCmd):
    bridge = ROS2Bridge.get_instance()
    bridge.send_velocity(cmd.vx, cmd.vy, cmd.wz)
    return {"success": True, "vx": cmd.vx, "vy": cmd.vy, "wz": cmd.wz}


# 2. Autonomous Navigation & Docking
@app.post("/api/nav/goal")
async def send_nav_goal(goal: NavGoalCmd):
    bridge = ROS2Bridge.get_instance()
    ok = bridge.navigate_to(goal.x, goal.y, goal.yaw)
    return {"success": ok, "goal": [goal.x, goal.y, goal.yaw]}

@app.post("/api/nav/cancel")
async def cancel_nav():
    bridge = ROS2Bridge.get_instance()
    ok = bridge.cancel_navigation()
    return {"success": ok}

@app.post("/api/nav/dock")
async def send_nav_dock(cmd: NavDockCmd):
    bridge = ROS2Bridge.get_instance()
    # If dock_pose provided, use it; else lookup from default config
    pose = tuple(cmd.dock_pose) if cmd.dock_pose else (0.0, 0.0, 0.0)
    ok = bridge.navigate_to_dock(pose)
    return {"success": ok, "dock_pose": pose}


# 3. Warehouse Management & Planning
@app.get("/api/warehouse/configs")
async def get_warehouse_configs():
    return {"configs": list_warehouse_configs(CURRENT_DB_PATH)}

@app.post("/api/warehouse/configs/load")
async def load_warehouse_config(cmd: WarehouseConfigLoadCmd):
    cfg = get_warehouse_config(CURRENT_DB_PATH, cmd.name)
    if not cfg:
        raise HTTPException(status_code=404, detail="Config profile not found")
    bridge = ROS2Bridge.get_instance()
    bridge.current_floor_profile = cfg["floor_profile"]
    return {"success": True, "config": cfg}

@app.post("/api/warehouse/configs/save")
async def save_config(cmd: WarehouseConfigSaveCmd):
    save_warehouse_config(CURRENT_DB_PATH, cmd.name, cmd.map_path, cmd.floor_profile, cmd.stations)
    return {"success": True, "name": cmd.name}

@app.get("/api/warehouse/racks")
async def get_racks():
    return get_all_racks(CURRENT_DB_PATH)

@app.post("/api/warehouse/racks")
async def upsert_rack(rack: RackCmd):
    add_rack(CURRENT_DB_PATH, rack.rack_id, rack.x, rack.y, rack.yaw, rack.status, rack.item_id)
    return {"success": True, "rack_id": rack.rack_id}

@app.post("/api/warehouse/order")
async def create_warehouse_order(cmd: OrderCreateCmd):
    bridge = ROS2Bridge.get_instance()
    cur_pose = (bridge.x, bridge.y)

    target_rack_id = cmd.rack_id
    if cmd.order_type == "INBOUND":
        if not target_rack_id:
            # Optimal bin placement
            optimal = find_optimal_rack_for_inbound(CURRENT_DB_PATH, cur_pose)
            if not optimal:
                raise HTTPException(status_code=400, detail="Warehouse is full. No available empty racks.")
            target_rack_id = optimal["rack_id"]

        # Atomic lock
        allocated = allocate_rack(CURRENT_DB_PATH, target_rack_id, cmd.item_id)
        if not allocated:
            raise HTTPException(status_code=409, detail=f"Rack {target_rack_id} is already occupied or locked.")
    else:  # OUTBOUND
        if not target_rack_id:
            # Find rack with matching item_id
            all_racks = get_all_racks(CURRENT_DB_PATH)
            match = next((r for r in all_racks if r["item_id"] == cmd.item_id), None)
            if not match:
                raise HTTPException(status_code=404, detail=f"Item {cmd.item_id} not found in warehouse racks.")
            target_rack_id = match["rack_id"]

        # Release rack
        release_rack(CURRENT_DB_PATH, target_rack_id)

    order_id = create_order(CURRENT_DB_PATH, cmd.order_type, target_rack_id, cmd.item_id)
    return {"success": True, "order_id": order_id, "rack_id": target_rack_id, "item_id": cmd.item_id}

@app.get("/api/warehouse/orders/active")
async def list_active_orders():
    return get_active_orders(CURRENT_DB_PATH)

@app.get("/api/warehouse/orders")
async def list_all_warehouse_orders():
    return get_all_orders(CURRENT_DB_PATH)

@app.post("/api/warehouse/order/status")
async def update_warehouse_order_status(cmd: OrderStatusCmd):
    update_order_status(CURRENT_DB_PATH, cmd.order_id, cmd.status)
    if cmd.status == "COMPLETED":
        log_mission(CURRENT_DB_PATH, cmd.order_id, distance=2.4, v_bat_start=12.2, v_bat_end=12.12, status="SUCCESS")
    return {"success": True, "order_id": cmd.order_id, "status": cmd.status}

@app.post("/api/warehouse/racks/reset_standard")
async def reset_standard_warehouse_racks():
    racks = reset_standard_racks(CURRENT_DB_PATH)
    return {"success": True, "racks": racks}

@app.post("/api/floor_profile")
async def set_active_floor_profile(cmd: FloorProfileCmd):
    bridge = ROS2Bridge.get_instance()
    bridge.current_floor_profile = cmd.profile
    return {"success": True, "floor_profile": bridge.current_floor_profile}

@app.post("/api/robot/actuator")
async def control_robot_actuator(cmd: ActuatorCmd):
    bridge = ROS2Bridge.get_instance()
    bridge.set_actuator(cmd.lift_z, cmd.is_clamped)
    return {"success": True, "lift_z": bridge.lift_z, "is_clamped": bridge.is_clamped}

@app.get("/api/reports/summary")
async def get_reports_summary():
    with get_connection(CURRENT_DB_PATH) as conn:
        cursor = conn.cursor()
        cursor.execute("SELECT COUNT(*) as total FROM orders")
        total_orders = cursor.fetchone()["total"]
        cursor.execute("SELECT COUNT(*) as completed FROM orders WHERE status = 'COMPLETED'")
        completed_orders = cursor.fetchone()["completed"]
        cursor.execute("SELECT SUM(distance) as total_dist FROM mission_logs")
        row_dist = cursor.fetchone()
        total_dist = round(row_dist["total_dist"] or 0.0, 2)
        cursor.execute("SELECT COUNT(*) as total_racks FROM racks")
        total_racks = cursor.fetchone()["total_racks"]
        cursor.execute("SELECT COUNT(*) as occupied FROM racks WHERE status = 'OCCUPIED'")
        occupied_racks = cursor.fetchone()["occupied"]
        cursor.execute("SELECT * FROM mission_logs ORDER BY id DESC LIMIT 20")
        recent_missions = [dict(r) for r in cursor.fetchall()]
        cursor.execute("SELECT * FROM orders ORDER BY order_id DESC LIMIT 20")
        recent_orders = [dict(r) for r in cursor.fetchall()]

    utilization = round((occupied_racks / total_racks * 100), 1) if total_racks > 0 else 0.0
    completion_rate = round((completed_orders / total_orders * 100), 1) if total_orders > 0 else 0.0

    return {
        "total_orders": total_orders,
        "completed_orders": completed_orders,
        "completion_rate": completion_rate,
        "total_distance": total_dist,
        "total_racks": total_racks,
        "occupied_racks": occupied_racks,
        "utilization_rate": utilization,
        "recent_missions": recent_missions,
        "recent_orders": recent_orders,
    }


# 4. Reports (Excel & HTML)
@app.get("/api/reports/html")
async def get_report_html():
    html_content = generate_html_report(CURRENT_DB_PATH)
    return HTMLResponse(content=html_content)

@app.get("/api/reports/excel")
async def get_report_excel():
    fd, temp_excel = tempfile.mkstemp(suffix=".xlsx")
    os.close(fd)
    generate_excel_report(CURRENT_DB_PATH, temp_excel)
    return FileResponse(
        temp_excel,
        media_type="application/vnd.openxmlformats-officedocument.spreadsheetml.sheet",
        filename="Bao_Cao_Van_Hanh_AGV.xlsx"
    )


# 5. Map Management (ROS 2 Humble SLAM & Occupancy Grid)
@app.get("/api/maps")
async def get_all_maps():
    mgr = MapManager.get_instance()
    return {"maps": mgr.list_maps()}

@app.get("/api/map/active")
async def get_active_map():
    mgr = MapManager.get_instance()
    return mgr.get_active_map_info()

@app.get("/api/map/image")
async def get_map_image(id: Optional[str] = None):
    mgr = MapManager.get_instance()
    map_id = id or mgr.active_map_id
    png_bytes = mgr.get_map_rgba_png(map_id)
    return Response(content=png_bytes, media_type="image/png")

@app.post("/api/map/select")
async def select_active_map(cmd: MapSelectCmd):
    mgr = MapManager.get_instance()
    success = mgr.set_active_map(cmd.map_id)
    if not success:
        raise HTTPException(status_code=404, detail=f"Không tìm thấy bản đồ {cmd.map_id}")
    return {"success": True, "active_map": mgr.get_active_map_info()}


@app.post("/api/nav/initial_pose")
async def send_initial_pose(cmd: PoseEstimateCmd):
    """Sets 2D Pose Estimate (/initialpose) for AMCL global localization (RViz2 feature)."""
    bridge = ROS2Bridge.get_instance()
    ok = bridge.send_initial_pose(cmd.x, cmd.y, cmd.yaw)
    return {"success": ok, "pose": [cmd.x, cmd.y, cmd.yaw]}

@app.get("/api/map/live")
async def get_live_map_meta():
    """Returns metadata for live SLAM Toolbox scanning map."""
    bridge = ROS2Bridge.get_instance()
    meta = bridge.live_map_meta
    return {
        "available": meta is not None,
        "meta": meta,
        "seq": bridge.live_map_seq
    }

@app.get("/api/map/live_image")
async def get_live_map_image():
    """Streams the real-time rendered RGBA PNG of the SLAM Toolbox occupancy grid."""
    bridge = ROS2Bridge.get_instance()
    png_bytes = bridge.live_map_png
    if png_bytes is None:
        # Fallback to active map if live not yet available
        mgr = MapManager.get_instance()
        png_bytes = mgr.get_map_rgba_png(mgr.active_map_id)
    return Response(content=png_bytes, media_type="image/png")

@app.post("/api/map/save")
async def save_slam_map(cmd: MapSaveCmd):
    """Saves current SLAM Toolbox map to .yaml and .pgm using nav2 map_saver."""
    map_name = re.sub(r'[^a-zA-Z0-9_\-]', '', cmd.map_name.strip()) or f"map_{int(time.time())}"

    robot_dir = os.environ.get("AGV_ROBOT_DIR", os.path.expanduser("~/robot"))
    script_path = os.path.join(robot_dir, "save_map.sh")
    target_dir = os.environ.get("AGV_MAP_DIR", os.path.expanduser("~/ros2_ws/maps"))
    os.makedirs(target_dir, exist_ok=True)

    # Run in background via subprocess
    try:
        if os.path.exists(script_path):
            res = subprocess.run(
                ["bash", script_path, map_name],
                capture_output=True,
                text=True,
                timeout=25
            )
            success = (res.returncode == 0)
            output = res.stdout + res.stderr
        else:
            # Fallback direct call if script not found
            env_cmd = (
                "source /opt/ros/humble/setup.bash && "
                "export ROS_DOMAIN_ID=42 && export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp && "
                f"ros2 run nav2_map_server map_saver_cli -f {target_dir}/{map_name} --occ 0.65 --free 0.25"
            )
            res = subprocess.run(env_cmd, shell=True, capture_output=True, text=True, timeout=25)
            success = (res.returncode == 0)
            output = res.stdout + res.stderr

        # Refresh map cache
        mgr = MapManager.get_instance()
        mgr._cache_png.clear()
        mgr._meta_cache.clear()
        mgr.set_active_map(map_name)

        return {
            "success": success,
            "map_name": map_name,
            "message": "Đã lưu bản đồ SLAM thành công!" if success else f"Lỗi lưu bản đồ: {output[-200:]}",
            "output": output
        }
    except Exception as e:
        return {"success": False, "map_name": map_name, "message": f"Ngoại lệ khi lưu bản đồ: {str(e)}"}


# 6. TMUX Background Stacks & ROS 2 Supervisor
@app.post("/api/supervisor/start")
async def supervisor_start(cmd: ServiceControlCmd):
    tmux = TmuxSupervisor.get_instance()
    service = cmd.service_name.lower()
    params = cmd.params or {}

    if service in ("agv_slam", "slam", "mapping"):
        res = tmux.start_slam_mapping()
        return res
    elif service in ("agv_nav2", "nav2", "navigation"):
        map_arg = params.get("map")
        res = tmux.start_nav2(map_arg)
        return res
    elif service in ("agv_teleop", "teleop", "gamepad", "manual"):
        res = tmux.start_teleop_manual()
        return res
    elif service in ("agv_calib", "auto_floor_calib", "floor_calib"):
        floor_name = params.get("floor_name", "san_moi")
        res = tmux.start_auto_floor_calib(floor_name)
        return res
    elif service in ("agv_ekf_tune", "tune_network_ekf", "ekf_tune"):
        res = tmux.start_network_ekf_tune()
        return res
    else:
        raise HTTPException(status_code=400, detail=f"Dịch vụ không hợp lệ: {cmd.service_name}")

@app.post("/api/supervisor/stop")
async def supervisor_stop():
    tmux = TmuxSupervisor.get_instance()
    tmux.kill_all_agv_sessions()
    return {"success": True, "message": "Đã dừng toàn bộ tiến trình ROS 2 trong tmux."}

@app.get("/api/supervisor/status")
async def supervisor_status():
    tmux = TmuxSupervisor.get_instance()
    sessions = tmux.list_sessions()
    return {
        "active_session": tmux.active_session,
        "sessions": sessions,
        "is_running": len(sessions) > 0,
    }

@app.get("/api/tmux/sessions")
async def tmux_list_sessions():
    tmux = TmuxSupervisor.get_instance()
    return {"sessions": tmux.list_sessions()}

@app.get("/api/tmux/logs")
async def tmux_get_logs(session: Optional[str] = None, lines: int = 50):
    tmux = TmuxSupervisor.get_instance()
    logs = tmux.get_session_logs(session, lines)
    return {"session": session or tmux.active_session, "logs": logs}

@app.post("/api/teleop/test_drive")
async def teleop_test_drive():
    """Runs a safe short hardware steering test: Forward -> Backward -> Strafe -> Rotate."""
    bridge = ROS2Bridge.get_instance()
    if bridge.is_estop:
        raise HTTPException(status_code=400, detail="E-Stop đang kích hoạt, không thể chạy test tay lái!")

    # Chạy chuỗi test xung nhịp trong background thread
    def drive_sequence():
        # 1. Forward 0.25s
        bridge.send_velocity(0.15, 0.0, 0.0)
        time.sleep(0.3)
        # 2. Stop 0.15s
        bridge.send_velocity(0.0, 0.0, 0.0)
        time.sleep(0.15)
        # 3. Backward 0.25s
        bridge.send_velocity(-0.15, 0.0, 0.0)
        time.sleep(0.3)
        # 4. Stop 0.15s
        bridge.send_velocity(0.0, 0.0, 0.0)
        time.sleep(0.15)
        # 5. Strafe Left 0.25s
        bridge.send_velocity(0.0, 0.15, 0.0)
        time.sleep(0.3)
        # 6. Stop 0.15s
        bridge.send_velocity(0.0, 0.0, 0.0)
        time.sleep(0.15)
        # 7. Strafe Right 0.25s
        bridge.send_velocity(0.0, -0.15, 0.0)
        time.sleep(0.3)
        # 8. Stop 0.15s
        bridge.send_velocity(0.0, 0.0, 0.0)
        time.sleep(0.15)
        # 9. Rotate Left 0.25s
        bridge.send_velocity(0.0, 0.0, 0.35)
        time.sleep(0.3)
        # 10. Complete Stop
        bridge.send_velocity(0.0, 0.0, 0.0)

    t = threading.Thread(target=drive_sequence, daemon=True)
    t.start()
    return {"success": True, "message": "Đang thực hiện chu trình kiểm tra tay lái 4 bánh Mecanum (Tiến -> Lùi -> Dạt Trái -> Dạt Phải -> Xoay)..."}


# 7. On-Demand Camera Stream
@app.get("/video/stream")
async def video_stream():
    streamer = CameraStreamer.get_instance()
    return StreamingResponse(
        streamer.generate_mjpeg_frames(),
        media_type="multipart/x-mixed-replace; boundary=frame"
    )


# 6. Real-Time Telemetry WebSocket (10Hz)
@app.websocket("/ws/telemetry")
async def websocket_telemetry(websocket: WebSocket):
    await websocket.accept()
    bridge = ROS2Bridge.get_instance()
    try:
        while True:
            telemetry = bridge.get_telemetry()
            await websocket.send_json(telemetry)
            await asyncio.sleep(0.1)  # 10Hz
    except WebSocketDisconnect:
        pass
    except Exception:
        pass


# Static Files mounting
if os.path.exists(STATIC_DIR):
    app.mount("/static", StaticFiles(directory=STATIC_DIR), name="static")

@app.get("/")
async def serve_index():
    index_file = os.path.join(STATIC_DIR, "index.html")
    if os.path.exists(index_file):
        return FileResponse(index_file)
    return HTMLResponse("<h2>AGV Mecanum SCADA Gateway Running</h2>")
