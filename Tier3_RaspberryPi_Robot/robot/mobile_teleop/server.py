"""
FastAPI Server and REST Endpoints for Mobile Teleop.
Adheres strictly to docs/superpowers/plans/2026-11-03-mobile-api-contract.md.
"""

import contextlib
import asyncio
import anyio
from collections import deque
import math
import os
import secrets
import time
import threading
from functools import wraps
from typing import Any, Dict, List, Literal, Optional
from urllib.parse import urlparse

from fastapi import Depends, FastAPI, HTTPException, Request, Response, WebSocket, WebSocketDisconnect, status
from fastapi.responses import FileResponse, HTMLResponse, Response, StreamingResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, StrictInt

from .audio import AudioRecorder
from .camera import MobileCamera
from .config import MobileTeleopConfig, load_or_generate_pin
from .controller_profiles import ControllerProfiles, validate_profile
from .maps import MapStore
from .lease import LeaseController
from .process_manager import ProcessManager
from .ros_bridge import MobileRosBridge


class LoginRequest(BaseModel):
    pin: str


class CmdRequest(BaseModel):
    vx: float
    vy: float
    wz: float
    seq: StrictInt
    epoch: StrictInt  # Required contract field; no replay bypass


class ModeRequest(BaseModel):
    mode: Literal["manual", "mapping", "idle"]


class SaveMapRequest(BaseModel):
    name: str


class ResetMapRequest(BaseModel):
    confirm: Literal[True]


def create_app(config: Optional[MobileTeleopConfig] = None) -> FastAPI:
    if config is None:
        pin, pin_file = load_or_generate_pin()
        config = MobileTeleopConfig(
            pin=pin,
            pin_file_path=pin_file,
            dry_run=os.environ.get("MOBILE_TELEOP_DRY_RUN", "0") == "1",
        )

    lease_ctrl = LeaseController(
        max_speed_linear=config.max_speed_linear,
        max_speed_angular=config.max_speed_angular,
        lease_timeout_s=config.lease_timeout_s,
        cmd_timeout_s=config.cmd_timeout_s,
    )

    ros_bridge = MobileRosBridge(
        dry_run=config.dry_run,
        publish_rate_hz=config.publish_rate_hz,
    )
    ros_bridge.cmd_provider = lease_ctrl.get_active_command

    # Wire background health callback immediately so lease controller latches STOP on health drop
    ros_bridge.on_health_change = lease_ctrl.set_stack_ready

    audio_rec = AudioRecorder(
        audio_dir=config.audio_dir,
        max_duration_s=config.max_audio_duration_s,
        max_files=config.max_audio_files,
    )

    proc_mgr = ProcessManager(dry_run=config.dry_run)
    ros_bridge.set_managed_process_checker(proc_mgr.is_managed_session_alive)
    camera = MobileCamera()
    controller_profiles = ControllerProfiles(config.controller_profiles_path or '~/.config/agv-mobile/controller-profiles.json')
    map_store = MapStore(config.maps_directory, config.maps_backup_directory)
    map_operation = threading.Lock()

    def serialized_map_operation(function):
        @wraps(function)
        def wrapped(*args, **kwargs):
            if not map_operation.acquire(blocking=False):
                raise HTTPException(status_code=409, detail='Đang lưu map / khởi động SLAM. Hãy chờ hoàn tất.')
            try:
                return function(*args, **kwargs)
            finally:
                map_operation.release()
        return wrapped

    @contextlib.asynccontextmanager
    async def lifespan(app: FastAPI):
        yield
        ros_bridge.shutdown()
        camera.shutdown()
        audio_rec.stop_recording()

    app = FastAPI(title="AGV Mobile Teleop Gateway", version="1.0.0", lifespan=lifespan)

    @app.middleware("http")
    async def prevent_stale_controller(request: Request, call_next):
        response = await call_next(request)
        if request.url.path == "/" or request.url.path.startswith("/static/") or request.url.path == '/api/mobile/controller-profiles':
            response.headers["Cache-Control"] = "no-store"
        return response

    sessions: Dict[str, Dict[str, Any]] = {}
    MAX_SESSIONS = 50

    failed_attempts: Dict[str, List[float]] = {}
    MAX_ATTEMPTS = 5
    WINDOW_S = 60.0

    static_dir = os.path.join(os.path.dirname(__file__), "static")
    if os.path.exists(static_dir):
        app.mount("/static", StaticFiles(directory=static_dir), name="static")

    @app.get("/", response_class=HTMLResponse)
    async def get_root():
        index_file = os.path.join(static_dir, "index.html")
        if os.path.exists(index_file):
            return FileResponse(index_file)
        return HTMLResponse(
            "<!DOCTYPE html><html><head><title>AGV Mobile Teleop</title></head>"
            "<body><h3>AGV Mobile Teleop Gateway</h3><p>Static interface pending designer asset sync.</p></body></html>"
        )

    def validate_same_origin(request: Request):
        sec_fetch_site = request.headers.get("sec-fetch-site")
        if sec_fetch_site and sec_fetch_site.lower() == "cross-site":
            raise HTTPException(
                status_code=status.HTTP_403_FORBIDDEN,
                detail="Cross-site request rejected (Sec-Fetch-Site)",
            )

        if request.method in ("POST", "PUT", "DELETE", "PATCH"):
            origin = request.headers.get("origin")
            if origin:
                parsed_origin = urlparse(origin)
                host_header = request.headers.get("host", "")
                if parsed_origin.netloc != host_header:
                    raise HTTPException(
                        status_code=status.HTTP_403_FORBIDDEN,
                        detail="Cross-origin host mismatch",
                    )
                req_scheme = request.url.scheme
                if parsed_origin.scheme and parsed_origin.scheme != req_scheme:
                    raise HTTPException(
                        status_code=status.HTTP_403_FORBIDDEN,
                        detail="Cross-origin scheme mismatch",
                    )

    def get_session(request: Request) -> Optional[str]:
        cookie_val = request.cookies.get(config.session_cookie_name)
        if cookie_val and cookie_val in sessions:
            sessions[cookie_val]["last_seen"] = time.monotonic()
            return cookie_val
        return None

    def require_auth(request: Request, session_id: Optional[str] = Depends(get_session)) -> str:
        validate_same_origin(request)
        if not session_id:
            raise HTTPException(
                status_code=status.HTTP_401_UNAUTHORIZED,
                detail="Authentication required",
            )
        return session_id

    # -------------------------------------------------------------------------
    # Routes
    # -------------------------------------------------------------------------

    @app.get('/api/mobile/controller-profiles')
    def list_controller_profiles(session_id: str = Depends(require_auth)):
        try:
            return {'profiles': controller_profiles.list()}
        except (OSError, ValueError, TypeError, KeyError) as error:
            raise HTTPException(status_code=503, detail='Cannot read controller profiles') from error

    @app.put('/api/mobile/controller-profiles')
    async def save_controller_profile(request: Request, session_id: str = Depends(require_auth)):
        snapshot = lease_ctrl.snapshot(session_id)
        if not snapshot['lease_owned'] or not snapshot['stopped']:
            raise HTTPException(status_code=409, detail='STOP and owned lease required')
        body = bytearray()
        async for chunk in request.stream():
            body.extend(chunk)
            if len(body) > 8192:
                raise HTTPException(status_code=413, detail='Profile too large')
        try:
            import json
            profile = validate_profile(json.loads(body))
        except (ValueError, TypeError, KeyError) as error:
            raise HTTPException(status_code=422, detail='Invalid controller profile') from error
        snapshot = lease_ctrl.snapshot(session_id)
        if not snapshot['lease_owned'] or not snapshot['stopped']:
            raise HTTPException(status_code=409, detail='STOP and owned lease required')
        try:
            return {'profile': controller_profiles.save(profile)}
        except (OSError, ValueError, TypeError, KeyError) as error:
            raise HTTPException(status_code=503, detail='Cannot save controller profile; existing data preserved') from error

    @app.post("/api/mobile/login")
    async def login(req: LoginRequest, request: Request, response: Response):
        validate_same_origin(request)
        client_ip = request.client.host if request.client else "unknown"
        now = time.monotonic()

        attempts = [t for t in failed_attempts.get(client_ip, []) if now - t < WINDOW_S]
        if len(attempts) >= MAX_ATTEMPTS:
            raise HTTPException(
                status_code=status.HTTP_429_TOO_MANY_REQUESTS,
                detail="Too many failed PIN attempts. Please wait 1 minute.",
            )

        if req.pin != config.pin:
            attempts.append(now)
            failed_attempts[client_ip] = attempts
            raise HTTPException(status_code=status.HTTP_401_UNAUTHORIZED, detail="Invalid PIN")

        failed_attempts.pop(client_ip, None)

        if len(sessions) >= MAX_SESSIONS:
            oldest = sorted(sessions.items(), key=lambda kv: kv[1].get("last_seen", 0.0))[0][0]
            sessions.pop(oldest, None)

        session_id = secrets.token_urlsafe(32)
        sessions[session_id] = {"created_at": now, "last_seen": now}

        response.set_cookie(
            key=config.session_cookie_name,
            value=session_id,
            httponly=True,
            samesite="strict",
            secure=False,
            path="/",
        )
        return {"authenticated": True}

    @app.get("/api/mobile/status")
    def get_status(request: Request):
        session_id = get_session(request)
        if not session_id:
            return {"authenticated": False}

        stack_ready = ros_bridge.is_stack_ready()
        lease_ctrl.set_stack_ready(stack_ready)

        competing_ros, comp_ros_details = ros_bridge.check_competing_publisher()
        competing_proc, comp_proc_details = proc_mgr.check_competing_sources()
        competing = competing_ros or competing_proc
        error_msg = comp_ros_details or comp_proc_details

        pose = ros_bridge.get_pose()
        map_meta = ros_bridge.get_map_meta()
        control = lease_ctrl.snapshot(session_id)

        return {
            "authenticated": True,
            **control,
            "mode": proc_mgr.get_current_mode(),
            "stack_ready": stack_ready,
            "ros_connected": ros_bridge.is_connected(),
            "competing_source": competing,
            "error": error_msg,
            "pose": pose,
            "map": map_meta,
            "camera": camera.get_status(),
            "audio": audio_rec.get_status(),
        }

    @app.websocket('/api/mobile/control')
    async def control_stream(ws: WebSocket):
        session_id = ws.cookies.get(config.session_cookie_name)
        origin = urlparse(ws.headers.get('origin', ''))
        scheme = 'https' if ws.url.scheme == 'wss' else 'http'
        if (session_id not in sessions or origin.scheme != scheme
                or origin.netloc != ws.headers.get('host')
                or ws.headers.get('sec-fetch-site') == 'cross-site'):
            await ws.close(code=1008)
            return
        await ws.accept()
        # Tickets use only server time. A queued frame cannot become fresh merely
        # because TCP finally delivered it. Ticket age includes the full round
        # trip, unlike the unchanged 250ms inter-command motion watchdog.
        ticket_ttl_s = .5
        tickets = deque(maxlen=16)
        latest = {'status': 'ready'}
        changed = asyncio.Event()

        async def sender():
            while True:
                # ACK bursts must not evict a still-fresh ticket. Rotate by
                # elapsed time, not by number of responses sent.
                now = time.monotonic()
                if not tickets or now - tickets[-1][1] >= .05:
                    tickets.append((secrets.token_urlsafe(16), now))
                ticket = tickets[-1][0]
                data = {**latest, **lease_ctrl.snapshot(session_id), 'ticket': ticket}
                await asyncio.wait_for(ws.send_json(data), timeout=.25)
                changed.clear()
                try:
                    await asyncio.wait_for(changed.wait(), timeout=.05)
                except asyncio.TimeoutError:
                    pass

        async def receiver():
            nonlocal latest
            while True:
                raw = await ws.receive_json()
                if session_id not in sessions:
                    return
                if isinstance(raw, dict) and raw.get('type') == 'heartbeat':
                    lease_ctrl.heartbeat(session_id)
                    continue
                try:
                    req = CmdRequest(**raw)
                    issued = next((at for token, at in tickets if token == raw.get('ticket')), None)
                    if issued is None or time.monotonic() - issued > ticket_ttl_s:
                        # Drop obsolete input, never renew motion with it. The
                        # independent command watchdog still stops active motion
                        # if no fresh frame arrives. Idle jitter is not STOP.
                        latest = {'status': 'discarded', 'seq': req.seq}
                        changed.set()
                        continue
                    elif not all(math.isfinite(v) for v in (req.vx, req.vy, req.wz)):
                        ok, err = False, 'Velocity must be finite'
                    else:
                        # Background ROS health callback owns readiness; never run
                        # process discovery or blocking ROS queries in this lane.
                        ok, err = lease_ctrl.accept_cmd(session_id, req.vx, req.vy, req.wz, req.seq, req.epoch)
                    latest = {'status': 'accepted' if ok else 'rejected', 'seq': req.seq, 'error': err}
                except (ValueError, TypeError):
                    lease_ctrl.stop('invalid_stream_frame')
                    latest = {'status': 'rejected', 'error': 'Invalid command frame'}
                changed.set()

        tasks = [asyncio.create_task(sender()), asyncio.create_task(receiver())]
        try:
            done, _ = await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
            for task in done:
                task.result()
        except (WebSocketDisconnect, asyncio.TimeoutError, RuntimeError, asyncio.CancelledError):
            pass
        finally:
            if lease_ctrl.is_owner(session_id):
                lease_ctrl.stop('control_disconnected')
            for task in tasks:
                task.cancel()
            with anyio.CancelScope(shield=True):
                await asyncio.gather(*tasks, return_exceptions=True)

    @app.post("/api/mobile/lease")
    async def acquire_lease(session_id: str = Depends(require_auth)):
        owned = lease_ctrl.acquire_lease(session_id)
        return {"owned": owned, "control_epoch": lease_ctrl.get_control_epoch()}

    @app.post("/api/mobile/heartbeat")
    async def heartbeat(session_id: str = Depends(require_auth)):
        ok = lease_ctrl.heartbeat(session_id)
        if not ok:
            return {"status": "lost_lease", "owned": False}
        return {"status": "ok", "owned": True}

    @app.post("/api/mobile/cmd")
    def post_cmd(req: CmdRequest, session_id: str = Depends(require_auth)):
        for val, name in [(req.vx, "vx"), (req.vy, "vy"), (req.wz, "wz")]:
            if math.isnan(val) or math.isinf(val):
                raise HTTPException(
                    status_code=status.HTTP_422_UNPROCESSABLE_ENTITY,
                    detail=f"Value {name} must be finite",
                )

        stack_ready = ros_bridge.is_stack_ready()
        lease_ctrl.set_stack_ready(stack_ready)
        if not stack_ready:
            raise HTTPException(status_code=status.HTTP_409_CONFLICT, detail="Stack not ready or competing publishers detected")

        ok, err = lease_ctrl.accept_cmd(
            session_id=session_id,
            vx=req.vx,
            vy=req.vy,
            wz=req.wz,
            seq=req.seq,
            epoch=req.epoch,
        )
        if not ok:
            if "stale control epoch" in (err or "").lower():
                raise HTTPException(status_code=status.HTTP_409_CONFLICT, detail=err)
            if "stopped" in (err or "").lower():
                raise HTTPException(status_code=status.HTTP_409_CONFLICT, detail=err)
            if "exceeds max bound" in (err or "").lower():
                raise HTTPException(status_code=status.HTTP_400_BAD_REQUEST, detail=err)
            if "lease" in (err or "").lower():
                raise HTTPException(status_code=status.HTTP_403_FORBIDDEN, detail=err)
            raise HTTPException(status_code=status.HTTP_400_BAD_REQUEST, detail=err)

        return {"status": "accepted"}

    @app.post("/api/mobile/stop")
    async def stop_robot(session_id: str = Depends(require_auth)):
        lease_ctrl.stop()
        return {"stopped": True, "control_epoch": lease_ctrl.get_control_epoch()}

    @app.post("/api/mobile/resume")
    @serialized_map_operation
    def resume_robot(session_id: str = Depends(require_auth)):
        stack_ready = ros_bridge.is_stack_ready()
        lease_ctrl.set_stack_ready(stack_ready)
        if not stack_ready:
            raise HTTPException(status_code=status.HTTP_400_BAD_REQUEST, detail="Robot stack is not ready")

        ok, err, epoch = lease_ctrl.resume(session_id)
        if not ok:
            raise HTTPException(status_code=status.HTTP_400_BAD_REQUEST, detail=err)
        return {"stopped": False, "control_epoch": epoch}

    @app.post("/api/mobile/mode")
    @serialized_map_operation
    def switch_mode(req: ModeRequest, session_id: str = Depends(require_auth)):
        if not lease_ctrl.is_owner(session_id):
            raise HTTPException(status_code=status.HTTP_403_FORBIDDEN, detail="Only lease owner may switch mode")
        if not lease_ctrl.is_stopped():
            raise HTTPException(status_code=status.HTTP_400_BAD_REQUEST, detail="Must be STOPPED to switch mode")

        # Invalidate readiness and set barrier in ros_bridge
        lease_ctrl.stop()
        ros_bridge.reset_transition_barrier()
        ros_bridge.set_managed_mode_alive(False)

        ok, err = proc_mgr.switch_mode(req.mode)
        if not ok:
            raise HTTPException(status_code=status.HTTP_409_CONFLICT, detail=err)

        # If launched manual or mapping mode, mark managed mode alive
        if req.mode in ("manual", "mapping"):
            ros_bridge.set_managed_mode_alive(True)
        else:
            ros_bridge.set_managed_mode_alive(False)

        return {"mode": req.mode, "status": "initiated", "control_epoch": lease_ctrl.get_control_epoch()}

    @app.get('/api/mobile/maps')
    def list_saved_maps(session_id: str = Depends(require_auth)):
        try:
            return {'maps': map_store.list_maps()}
        except OSError as error:
            raise HTTPException(status_code=503, detail='Không đọc được danh sách map') from error

    @app.post('/api/mobile/maps')
    @serialized_map_operation
    def save_current_map(req: SaveMapRequest, session_id: str = Depends(require_auth)):
        if not lease_ctrl.is_owner(session_id):
            raise HTTPException(status_code=403, detail='Cần quyền điều khiển để lưu map')
        meta = ros_bridge.get_map_meta()
        if not lease_ctrl.is_stopped() or proc_mgr.get_current_mode() != 'mapping' or not meta or meta.get('age_s', 999) > 5:
            raise HTTPException(status_code=409, detail='Cần STOP và map SLAM mới cập nhật (không quá 5 giây)')
        lease_ctrl.stop()
        try:
            return {'map': map_store.save(req.name)}
        except FileExistsError as error:
            raise HTTPException(status_code=409, detail=str(error)) from error
        except ValueError as error:
            raise HTTPException(status_code=422, detail=str(error)) from error
        except Exception as error:
            raise HTTPException(status_code=503, detail=('Lưu map thất bại: '+str(error))[:800]) from error

    @app.post('/api/mobile/maps/reset')
    def reset_current_map(req: ResetMapRequest, session_id: str = Depends(require_auth)):
        if not lease_ctrl.is_owner(session_id):
            raise HTTPException(status_code=403, detail='Cần quyền điều khiển')
        if proc_mgr.get_current_mode() != 'mapping':
            raise HTTPException(status_code=409, detail='Chọn chế độ SLAM trước khi quét lại')
        return switch_mode(ModeRequest(mode='mapping'), session_id)

    @app.get("/api/mobile/map.png")
    async def get_map_png(session_id: str = Depends(require_auth)):
        png_bytes = ros_bridge.get_map_png()
        if not png_bytes:
            raise HTTPException(status_code=status.HTTP_503_SERVICE_UNAVAILABLE, detail="No map available")
        return Response(content=png_bytes, media_type="image/png")

    @app.get("/api/mobile/camera.mjpg")
    async def get_camera_stream(session_id: str = Depends(require_auth)):
        avail, err = camera.check_available()
        if not avail:
            raise HTTPException(status_code=status.HTTP_503_SERVICE_UNAVAILABLE, detail=err)
        return StreamingResponse(
            camera.generate_mjpeg_stream(),
            media_type="multipart/x-mixed-replace; boundary=frame",
        )

    @app.post("/api/mobile/audio/start")
    def audio_start(session_id: str = Depends(require_auth)):
        ok, err = audio_rec.start_recording()
        if not ok:
            raise HTTPException(status_code=status.HTTP_400_BAD_REQUEST, detail=err)
        return audio_rec.get_status()

    @app.post("/api/mobile/audio/stop")
    def audio_stop(session_id: str = Depends(require_auth)):
        ok, err = audio_rec.stop_recording()
        if not ok:
            raise HTTPException(status_code=status.HTTP_400_BAD_REQUEST, detail=err)
        return audio_rec.get_status()

    @app.get("/api/mobile/audio/download")
    async def audio_download(session_id: str = Depends(require_auth)):
        latest_file = audio_rec.get_latest_recording_path()
        if not latest_file or not os.path.exists(latest_file):
            raise HTTPException(status_code=status.HTTP_404_NOT_FOUND, detail="No recording available for download")
        return FileResponse(latest_file, media_type="audio/wav", filename=os.path.basename(latest_file))

    # Helper to inject stack readiness for tests or real bridge
    def set_test_stack_ready(ready: bool):
        with ros_bridge._lock:
            ros_bridge._stack_ready = ready
        lease_ctrl.set_stack_ready(ready)

    app.state.lease_ctrl = lease_ctrl
    app.state.ros_bridge = ros_bridge
    app.state.proc_mgr = proc_mgr
    app.state.set_test_stack_ready = set_test_stack_ready

    return app
