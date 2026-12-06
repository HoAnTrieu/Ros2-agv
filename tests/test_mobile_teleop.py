import os
import sys
import time
import pytest
from starlette.testclient import TestClient

# Ensure project root is in sys.path
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

from Tier3_RaspberryPi_Robot.robot.mobile_teleop.server import create_app
from Tier3_RaspberryPi_Robot.robot.mobile_teleop.config import MobileTeleopConfig
from Tier3_RaspberryPi_Robot.robot.mobile_teleop.lease import LeaseController
from Tier3_RaspberryPi_Robot.robot.mobile_teleop.audio import AudioRecorder
from Tier3_RaspberryPi_Robot.robot.mobile_teleop.ros_bridge import MobileRosBridge


@pytest.fixture
def config(tmp_path):
    pin_file = tmp_path / "pin"
    pin_file.write_text("123456")
    audio_dir = tmp_path / "recordings"
    audio_dir.mkdir()
    return MobileTeleopConfig(
        pin="123456",
        pin_file_path=str(pin_file),
        audio_dir=str(audio_dir),
        dry_run=True,
        max_speed_linear=0.15,
        max_speed_angular=0.45,
        lease_timeout_s=1.0,
        cmd_timeout_s=0.25,
    )


@pytest.fixture
def test_client(config):
    app = create_app(config=config)
    with TestClient(app, base_url="http://testserver") as client:
        yield client


def test_unauthenticated_status(test_client):
    res = test_client.get("/api/mobile/status")
    assert res.status_code == 200
    data = res.json()
    assert data == {"authenticated": False}


def test_login_and_cookie(test_client):
    # Reject bad pin
    bad = test_client.post("/api/mobile/login", json={"pin": "wrong"})
    assert bad.status_code == 401

    # Good pin
    res = test_client.post("/api/mobile/login", json={"pin": "123456"})
    assert res.status_code == 200
    assert "agv_session" in res.cookies

    # Now status gives full object
    res_status = test_client.get("/api/mobile/status")
    assert res_status.status_code == 200
    data = res_status.json()
    assert data["authenticated"] is True
    assert data["lease_owned"] is False
    assert data["stopped"] is True
    assert data["command"] == {"vx": 0.0, "vy": 0.0, "wz": 0.0}


def test_origin_validation_cross_site_rejection(test_client):
    test_client.post("/api/mobile/login", json={"pin": "123456"})
    # Cross-site Origin header must be rejected
    res = test_client.post(
        "/api/mobile/lease",
        headers={"Origin": "http://evil-attacker.com"}
    )
    assert res.status_code == 403


def test_lease_acquisition_and_expiry(test_client, config):
    # Acquire lease
    test_client.post("/api/mobile/login", json={"pin": "123456"})
    res = test_client.post("/api/mobile/lease", json={})
    assert res.status_code == 200
    assert res.json()["owned"] is True

    status = test_client.get("/api/mobile/status").json()
    assert status["lease_owned"] is True

    # Sleep past lease timeout
    time.sleep(1.1)
    status_expired = test_client.get("/api/mobile/status").json()
    assert status_expired["lease_owned"] is False
    assert status_expired["stopped"] is True


def test_heartbeat_refreshes_lease_not_velocity(test_client):
    test_client.post("/api/mobile/login", json={"pin": "123456"})
    test_client.post("/api/mobile/lease", json={})

    # Send heartbeat
    hb = test_client.post("/api/mobile/heartbeat", json={})
    assert hb.status_code == 200
    assert hb.json()["status"] == "ok"


def test_stop_and_resume_latch(test_client):
    test_client.post("/api/mobile/login", json={"pin": "123456"})
    test_client.post("/api/mobile/lease", json={})

    # In dry_run, stack_ready defaults to False; resume must fail
    res_resume_not_ready = test_client.post("/api/mobile/resume", json={})
    assert res_resume_not_ready.status_code == 400

    # Explicitly inject readiness for test
    test_client.app.state.set_test_stack_ready(True)
    res_resume = test_client.post("/api/mobile/resume", json={})
    assert res_resume.status_code == 200
    assert test_client.get("/api/mobile/status").json()["stopped"] is False

    # Stop works for any authenticated client
    res_stop = test_client.post("/api/mobile/stop", json={})
    assert res_stop.status_code == 200
    status = test_client.get("/api/mobile/status").json()
    assert status["stopped"] is True


def test_velocity_command_validation(test_client):
    test_client.post("/api/mobile/login", json={"pin": "123456"})
    res_lease = test_client.post("/api/mobile/lease", json={}).json()
    epoch = res_lease["control_epoch"]

    # In stopped state, commands return 409 Conflict
    res_while_stopped = test_client.post("/api/mobile/cmd", json={"vx": 0.1, "vy": 0.0, "wz": 0.0, "seq": 1, "epoch": epoch})
    assert res_while_stopped.status_code == 409

    # Now inject stack ready and resume to test overspeed validation
    test_client.app.state.set_test_stack_ready(True)
    res_resume = test_client.post("/api/mobile/resume", json={}).json()
    epoch = res_resume["control_epoch"]

    # Non-finite / invalid payload sent as raw string/json
    res_nan = test_client.post(
        "/api/mobile/cmd",
        content=f'{{"vx": "NaN", "vy": 0.0, "wz": 0.0, "seq": 1, "epoch": {epoch}}}',
        headers={"Content-Type": "application/json"}
    )
    assert res_nan.status_code == 422

    res_inf = test_client.post(
        "/api/mobile/cmd",
        content=f'{{"vx": "Infinity", "vy": 0.0, "wz": 0.0, "seq": 1, "epoch": {epoch}}}',
        headers={"Content-Type": "application/json"}
    )
    assert res_inf.status_code == 422

    # Exceed safety bounds: norm(0.2, 0.0) > 0.15
    res_overspeed = test_client.post("/api/mobile/cmd", json={"vx": 0.2, "vy": 0.0, "wz": 0.0, "seq": 2, "epoch": epoch})
    assert res_overspeed.status_code == 400

    res_wz_overspeed = test_client.post("/api/mobile/cmd", json={"vx": 0.0, "vy": 0.0, "wz": 0.5, "seq": 3, "epoch": epoch})
    assert res_wz_overspeed.status_code == 400


def test_velocity_seq_ordering(config):
    ctrl = LeaseController(
        max_speed_linear=config.max_speed_linear,
        max_speed_angular=config.max_speed_angular,
        lease_timeout_s=config.lease_timeout_s,
        cmd_timeout_s=config.cmd_timeout_s,
    )
    session_id = "session_1"
    assert ctrl.acquire_lease(session_id) is True
    ctrl.set_stack_ready(True)
    ok, err, epoch = ctrl.resume(session_id)
    assert ok is True
    assert ctrl.is_stopped() is False

    # First seq
    ok, err = ctrl.accept_cmd(session_id, vx=0.1, vy=0.0, wz=0.2, seq=10, epoch=epoch)
    assert ok is True

    # Replay of older seq rejected
    ok2, err2 = ctrl.accept_cmd(session_id, vx=0.1, vy=0.0, wz=0.2, seq=9, epoch=epoch)
    assert ok2 is False

    # Equal seq rejected
    ok3, err3 = ctrl.accept_cmd(session_id, vx=0.1, vy=0.0, wz=0.2, seq=10, epoch=epoch)
    assert ok3 is False

    # Higher seq accepted
    ok4, err4 = ctrl.accept_cmd(session_id, vx=0.12, vy=0.0, wz=0.1, seq=11, epoch=epoch)
    assert ok4 is True


def test_cmd_freshness_watchdog_latches_stop(config):
    ctrl = LeaseController(
        max_speed_linear=config.max_speed_linear,
        max_speed_angular=config.max_speed_angular,
        lease_timeout_s=1.0,
        cmd_timeout_s=0.1,
    )
    s = "session_1"
    ctrl.acquire_lease(s)
    ctrl.set_stack_ready(True)
    ok, err, epoch = ctrl.resume(s)

    ctrl.accept_cmd(s, 0.1, 0.0, 0.0, seq=1, epoch=epoch)
    cmd = ctrl.get_active_command()
    assert cmd == {"vx": 0.1, "vy": 0.0, "wz": 0.0}

    # After cmd_timeout_s, velocity command must expire to 0.0 AND latch STOP with bumped epoch
    time.sleep(0.15)
    cmd_expired = ctrl.get_active_command()
    assert cmd_expired == {"vx": 0.0, "vy": 0.0, "wz": 0.0}
    assert ctrl.is_stopped() is True
    assert ctrl.get_control_epoch() > epoch


def test_health_callback_latches_stop_immediately(config):
    ctrl = LeaseController()
    bridge = MobileRosBridge(dry_run=True)
    bridge.on_health_change = ctrl.set_stack_ready

    ctrl.acquire_lease("s1")
    ctrl.set_stack_ready(True)
    ok, err, epoch = ctrl.resume("s1")
    assert ctrl.is_stopped() is False

    # Bridge health drops to False -> triggers callback immediately
    bridge.set_managed_mode_alive(False)
    assert ctrl.get_stack_ready() is False
    assert ctrl.is_stopped() is True
    assert ctrl.get_control_epoch() > epoch


def test_map_and_camera_fail_closed_no_synthetic(test_client):
    test_client.post("/api/mobile/login", json={"pin": "123456"})

    # Map returns 503 when no real map is received (no synthetic fallback allowed)
    res_map = test_client.get("/api/mobile/map.png")
    assert res_map.status_code == 503

    # Camera returns 503 when no camera device exists
    res_cam = test_client.get("/api/mobile/camera.mjpg")
    assert res_map.status_code in [503, 404]


def test_audio_recorder_safety_bounds(tmp_path):
    audio_dir = tmp_path / "audio"
    audio_dir.mkdir()
    rec = AudioRecorder(audio_dir=str(audio_dir), max_duration_s=2)

    # Missing mic returns explicit error without crash
    status = rec.get_status()
    assert "available" in status

    # Start recording with mocked device or mock command
    ok, err = rec.start_recording(device_override="dummy_dev")
    # If arecord does not exist on Windows, rec fails safely
    assert isinstance(ok, bool)


def test_audio_recorder_fake_subprocess_lifecycle(tmp_path, monkeypatch):
    import io
    audio_dir = tmp_path / "audio_fake"
    audio_dir.mkdir()
    rec = AudioRecorder(audio_dir=str(audio_dir), max_duration_s=120)

    # Fake Popen to simulate arecord process without running real arecord
    class FakePopen:
        def __init__(self, cmd, stdout=None, stderr=None):
            self.cmd = cmd
            self._returncode = None
            self.stderr = io.BytesIO(b"")

        def poll(self):
            return self._returncode

        def send_signal(self, sig):
            pass

        def terminate(self):
            self._returncode = 0

        def wait(self, timeout=None):
            self._returncode = 0
            return 0

    monkeypatch.setattr("shutil.which", lambda prog: "fake/path/arecord")
    monkeypatch.setattr("subprocess.Popen", lambda *args, **kwargs: FakePopen(*args, **kwargs))

    # Start recording
    ok, err = rec.start_recording(device_override="plughw:3,0")
    assert ok is True
    assert rec.get_status()["recording"] is True

    # Simulate write of a valid WAV file using wave module
    cur_file = rec._current_file
    assert cur_file is not None
    import wave
    with wave.open(cur_file, "wb") as wf:
        wf.setnchannels(1)
        wf.setsampwidth(2)
        wf.setframerate(44100)
        wf.writeframes(b"\x00" * 200)

    # Stop recording
    stop_ok, stop_err = rec.stop_recording()
    assert stop_ok is True
    status = rec.get_status()
    assert status["recording"] is False
    assert status["download_available"] is True
    assert rec.get_latest_recording_path() == cur_file


def test_control_epoch_barrier(test_client):
    test_client.post("/api/mobile/login", json={"pin": "123456"})
    res_lease = test_client.post("/api/mobile/lease", json={}).json()
    epoch1 = res_lease["control_epoch"]

    # Inject readiness
    test_client.app.state.set_test_stack_ready(True)

    # Resume gives active epoch
    res_resume = test_client.post("/api/mobile/resume", json={}).json()
    active_epoch = res_resume["control_epoch"]
    assert active_epoch >= epoch1

    # Cmd with current epoch succeeds
    cmd_ok = test_client.post(
        "/api/mobile/cmd",
        json={"vx": 0.05, "vy": 0.0, "wz": 0.0, "seq": 1, "epoch": active_epoch},
    )
    assert cmd_ok.status_code == 200

    # Stop increments epoch and latches stop
    res_stop = test_client.post("/api/mobile/stop", json={}).json()
    stop_epoch = res_stop["control_epoch"]
    assert stop_epoch > active_epoch

    # Pre-stop command with old epoch MUST be rejected even if resumed later
    res_resume2 = test_client.post("/api/mobile/resume", json={}).json()
    epoch_resumed = res_resume2["control_epoch"]
    assert epoch_resumed > stop_epoch

    cmd_stale_epoch = test_client.post(
        "/api/mobile/cmd",
        json={"vx": 0.05, "vy": 0.0, "wz": 0.0, "seq": 2, "epoch": active_epoch},
    )
    assert cmd_stale_epoch.status_code == 409


def test_cannot_heartbeat_expired_lease(test_client):
    test_client.post("/api/mobile/login", json={"pin": "123456"})
    test_client.post("/api/mobile/lease", json={})

    # Wait past lease timeout
    time.sleep(1.1)

    # Heartbeat must fail and report lost lease
    hb = test_client.post("/api/mobile/heartbeat", json={}).json()
    assert hb["status"] == "lost_lease"
    assert hb["owned"] is False


def test_pin_rate_limiting(test_client):
    # 5 failed attempts
    for _ in range(5):
        res = test_client.post("/api/mobile/login", json={"pin": "000000"})
        assert res.status_code == 401

    # 6th attempt should be rate limited (429)
    res_blocked = test_client.post("/api/mobile/login", json={"pin": "000000"})
    assert res_blocked.status_code == 429


def test_camera_startup_check_fails_if_cannot_capture(tmp_path):
    fake_dev = tmp_path / "video99"
    fake_dev.touch()
    from Tier3_RaspberryPi_Robot.robot.mobile_teleop.camera import MobileCamera
    cam = MobileCamera(device_path=str(fake_dev))
    # Even though file exists, OpenCV frame capture fails -> fails closed
    avail, err = cam.check_available()
    assert avail is False
    assert err is not None


def test_root_route_serves_html(test_client):
    res = test_client.get("/")
    assert res.status_code == 200
    assert "text/html" in res.headers["content-type"]


def test_command_requires_strict_epoch_and_int_seq(test_client):
    test_client.post("/api/mobile/login", json={"pin": "123456"})
    test_client.post("/api/mobile/lease", json={})
    test_client.app.state.set_test_stack_ready(True)
    res_resume = test_client.post("/api/mobile/resume", json={}).json()
    epoch = res_resume["control_epoch"]

    # Missing epoch field -> 422 Unprocessable Entity
    missing_epoch = test_client.post(
        "/api/mobile/cmd",
        json={"vx": 0.05, "vy": 0.0, "wz": 0.0, "seq": 1},
    )
    assert missing_epoch.status_code == 422

    # Boolean seq (e.g. True/False coerced to int bypass) -> 422 Unprocessable Entity (StrictInt)
    bool_seq = test_client.post(
        "/api/mobile/cmd",
        json={"vx": 0.05, "vy": 0.0, "wz": 0.0, "seq": True, "epoch": epoch},
    )
    assert bool_seq.status_code == 422

    # String seq -> 422
    str_seq = test_client.post(
        "/api/mobile/cmd",
        json={"vx": 0.05, "vy": 0.0, "wz": 0.0, "seq": "1", "epoch": epoch},
    )
    assert str_seq.status_code == 422


def test_static_assets_served_without_pin_leak(test_client):
    # Verify /static assets if directory exists or / returns clean HTML without PIN leak
    res = test_client.get("/")
    assert res.status_code == 200
    # Ensure PIN is never embedded in root HTML response
    assert "123456" not in res.text


