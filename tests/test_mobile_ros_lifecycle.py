"""
Tests for Mobile ROS Lifecycle, Process Health, and Invariant Verification.
Covers:
- Managed mode process health callable and bounded caching
- Tmux session inspection (pane_dead and pane membership)
- Unmanaged base refusal and fail-closed competing checks
- Publisher self-identity in Humble (missing endpoint_gid fallback, duplicate detection)
- Fail-closed graph errors
- TF age bounds [0.0, 1.0)
- Synchronous health loss latching before publish
- Orderly shutdown: join before destroy
"""

import os
import sys
import threading
import time
from typing import Any, List, Optional
from unittest.mock import MagicMock, patch

import pytest

# Ensure project root is in sys.path
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

from Tier3_RaspberryPi_Robot.robot.mobile_teleop.process_manager import ProcessManager
from Tier3_RaspberryPi_Robot.robot.mobile_teleop.ros_bridge import MobileRosBridge


# ---------------------------------------------------------------------------
# 1. Managed Mode Process Health Callable & Caching
# ---------------------------------------------------------------------------

def test_managed_session_health_callable_dry_run():
    pm = ProcessManager(dry_run=True, cache_ttl_s=0.5)

    # Idle mode -> alive is False
    assert pm.get_current_mode() == "idle"
    assert pm.is_managed_session_alive() is False

    # Switch to manual -> alive is True
    ok, err = pm.switch_mode("manual")
    assert ok is True
    assert pm.get_current_mode() == "manual"
    assert pm.is_managed_session_alive() is True

    # Simulate process crash in dry run
    pm.set_dry_run_alive(False)
    assert pm.is_managed_session_alive() is False

    # Switch back to idle
    pm.switch_mode("idle")
    assert pm.is_managed_session_alive() is False


def test_managed_session_health_caching_and_tmux_inspection():
    pm = ProcessManager(dry_run=False, cache_ttl_s=0.2)
    pm._current_mode = "manual"

    # Mock shutil.which so tmux is present
    with patch("shutil.which", return_value="/usr/bin/tmux"):
        # Scenario A: tmux has-session fails -> session dead
        with patch("subprocess.run") as mock_sub:
            mock_sub.return_value = MagicMock(returncode=1, stdout="", stderr="")
            assert pm.is_managed_session_alive() is False

        # Scenario B: tmux has-session ok, but pane_dead is '1' -> dead
        pm._cached_alive_time = 0.0  # bypass cache
        with patch("subprocess.run") as mock_sub:
            def side_effect(cmd, **kwargs):
                if cmd[1] == "has-session":
                    return MagicMock(returncode=0, stdout="")
                if cmd[1] == "display-message" and "#{pane_dead}" in cmd:
                    return MagicMock(returncode=0, stdout="1\n")
                return MagicMock(returncode=0, stdout="")
            mock_sub.side_effect = side_effect
            assert pm.is_managed_session_alive() is False

        # Scenario C: tmux has-session ok, pane_dead '0', pane_pid '4567' -> alive
        pm._cached_alive_time = 0.0
        with patch("subprocess.run") as mock_sub:
            def side_effect(cmd, **kwargs):
                if cmd[1] == "has-session":
                    return MagicMock(returncode=0, stdout="")
                if cmd[1] == "display-message" and "#{pane_dead}" in cmd:
                    return MagicMock(returncode=0, stdout="0\n")
                if cmd[1] == "list-panes":
                    return MagicMock(returncode=0, stdout="4567\n")
                return MagicMock(returncode=0, stdout="")
            mock_sub.side_effect = side_effect
            assert pm.is_managed_session_alive() is True

            # Verify caching: within 0.2s, does not call subprocess again
            mock_sub.reset_mock()
            assert pm.is_managed_session_alive() is True
            mock_sub.assert_not_called()


# ---------------------------------------------------------------------------
# 2. Unmanaged Base Refusal & Fail-Closed Checks
# ---------------------------------------------------------------------------

def test_unmanaged_base_refused_when_idle():
    pm = ProcessManager(dry_run=False)
    pm._current_mode = "idle"

    with patch("shutil.which", side_effect=lambda x: f"/usr/bin/{x}"):
        with patch("subprocess.run") as mock_sub:
            def side_effect(cmd, **kwargs):
                if len(cmd) > 2 and cmd[0] == "pgrep" and cmd[2] == "mecanum_base_node":
                    # External base node running with PID 9999
                    return MagicMock(returncode=0, stdout="9999\n")
                return MagicMock(returncode=1, stdout="")
            mock_sub.side_effect = side_effect

            has_competing, details = pm.check_competing_sources()
            assert has_competing is True
            assert "Unmanaged external base process running" in (details or "")

            # Attempting switch_mode must refuse
            ok, err = pm.switch_mode("manual")
            assert ok is False
            assert "Refusing mode launch" in (err or "")


def test_unmanaged_base_refused_outside_managed_pane():
    pm = ProcessManager(dry_run=False)
    pm._current_mode = "manual"

    with patch("shutil.which", side_effect=lambda x: f"/usr/bin/{x}"):
        with patch("subprocess.run") as mock_sub:
            def side_effect(cmd, **kwargs):
                if len(cmd) > 2 and cmd[0] == "pgrep" and cmd[2] == "mecanum_base_node":
                    return MagicMock(returncode=0, stdout="8888\n")
                if len(cmd) > 1 and cmd[0] == "tmux" and cmd[1] == "has-session":
                    return MagicMock(returncode=0, stdout="")
                if len(cmd) > 1 and cmd[0] == "tmux" and cmd[1] == "list-panes":
                    # Managed pane PID is 1111
                    return MagicMock(returncode=0, stdout="1111\n")
                if len(cmd) > 3 and cmd[0] == "ps" and "-p" in cmd:
                    # PID 8888 has parent 1 (systemd/init, not managed pane)
                    return MagicMock(returncode=0, stdout="1\n")
                return MagicMock(returncode=1, stdout="")
            mock_sub.side_effect = side_effect

            has_competing, details = pm.check_competing_sources()
            assert has_competing is True
            assert "Unmanaged base process running outside managed session" in (details or "")


def test_managed_base_inside_pane_accepted():
    pm = ProcessManager(dry_run=False)
    pm._current_mode = "manual"

    with patch("shutil.which", side_effect=lambda x: f"/usr/bin/{x}"):
        with patch("subprocess.run") as mock_sub:
            def side_effect(cmd, **kwargs):
                if len(cmd) > 2 and cmd[0] == "pgrep" and cmd[2] == "mecanum_base_node":
                    return MagicMock(returncode=0, stdout="2222\n")
                if len(cmd) > 1 and cmd[0] == "tmux" and cmd[1] == "has-session":
                    return MagicMock(returncode=0, stdout="")
                if len(cmd) > 1 and cmd[0] == "tmux" and cmd[1] == "list-panes":
                    return MagicMock(returncode=0, stdout="1111\n")
                if len(cmd) >= 5 and cmd[0] == "ps" and cmd[4] == "2222":
                    # PID 2222 parent is managed pane PID 1111
                    return MagicMock(returncode=0, stdout="1111\n")
                return MagicMock(returncode=1, stdout="")
            mock_sub.side_effect = side_effect

            has_competing, details = pm.check_competing_sources()
            assert has_competing is False
            assert details is None


# ---------------------------------------------------------------------------
# 3. Bridge Readiness & Managed Process Monitoring
# ---------------------------------------------------------------------------

def test_bridge_readiness_requires_live_managed_process_and_fresh_odom():
    bridge = MobileRosBridge(dry_run=True)
    bridge._dry_run_ros_ok = True

    # 1. No odom received yet -> not ready
    assert bridge.evaluate_readiness() is False

    # 2. Managed process health checker wired
    process_alive = True
    bridge.set_managed_process_checker(lambda: process_alive)

    # 3. Simulate mode transition barrier
    now = time.monotonic()
    bridge.reset_transition_barrier()
    assert bridge.is_stack_ready() is False

    # 4. Old odom with stamp before barrier is rejected
    with bridge._lock:
        bridge._last_odom_time = now - 0.5
    assert bridge.evaluate_readiness(now=now) is False

    # 5. Fresh odom strictly after barrier
    fresh_stamp = now + 0.1
    with bridge._lock:
        bridge._last_odom_time = fresh_stamp
    # Evaluated at now + 0.2 (age is 0.1s < 1.0s) -> READY!
    assert bridge.evaluate_readiness(now=now + 0.2) is True
    assert bridge.is_stack_ready() is True

    # 6. If managed process dies -> readiness drops immediately
    process_alive = False
    assert bridge.evaluate_readiness(now=now + 0.25) is False
    assert bridge.is_stack_ready() is False


# ---------------------------------------------------------------------------
# 4. Synchronous Health Latch Before Publish
# ---------------------------------------------------------------------------

def test_synchronous_health_loss_latching_callback():
    bridge = MobileRosBridge(dry_run=True)
    bridge._dry_run_ros_ok = True

    health_history = []
    bridge.on_health_change = lambda healthy: health_history.append(healthy)

    now = time.monotonic()
    bridge.reset_transition_barrier()
    with bridge._lock:
        bridge._managed_mode_alive = True
        bridge._last_odom_time = now + 0.1

    # Transition to healthy
    ready = bridge.evaluate_readiness(now=now + 0.2)
    assert ready is True
    assert health_history[-1] is True

    # Health loss via managed mode drop: callback must fire synchronously
    bridge.set_managed_mode_alive(False)
    assert bridge.is_stack_ready() is False
    assert health_history[-1] is False

    # Resetting transition barrier when ready also fires synchronously
    with bridge._lock:
        bridge._stack_ready = True
    bridge.reset_transition_barrier()
    assert bridge.is_stack_ready() is False
    assert health_history[-1] is False


# ---------------------------------------------------------------------------
# 5. Publisher Self-Identity & Fail-Closed Graph Errors in Humble
# ---------------------------------------------------------------------------

class FakeEndpoint:
    def __init__(self, node_name: str, node_namespace: str, endpoint_gid: Optional[str] = None):
        self.node_name = node_name
        self.node_namespace = node_namespace
        self.endpoint_gid = endpoint_gid


def test_publisher_self_identity_humble_without_endpoint_gid():
    bridge = MobileRosBridge(dry_run=False, node_name="agv_bridge_test", namespace="/agv_teleop")

    mock_node = MagicMock()
    mock_node.get_name.return_value = "agv_bridge_test"
    mock_node.get_namespace.return_value = "/agv_teleop"

    mock_pub = MagicMock()
    # In Humble rclpy, pub_cmd_vel has NO endpoint_gid
    del mock_pub.endpoint_gid
    if hasattr(mock_pub, "handle"):
        del mock_pub.handle.endpoint_gid

    bridge.node = mock_node
    bridge.pub_cmd_vel = mock_pub

    # Scenario 1: Graph returns exactly one matching endpoint -> identified as SELF, no competing
    mock_node.get_publishers_info_by_topic.return_value = [
        FakeEndpoint(node_name="agv_bridge_test", node_namespace="/agv_teleop"),
    ]
    competing, details = bridge._inspect_cmd_vel_publishers()
    assert competing is False
    assert details is None

    # Scenario 2: Graph returns duplicate endpoint with same name & namespace -> foreign duplicate!
    mock_node.get_publishers_info_by_topic.return_value = [
        FakeEndpoint(node_name="agv_bridge_test", node_namespace="/agv_teleop"),
        FakeEndpoint(node_name="agv_bridge_test", node_namespace="/agv_teleop"),
    ]
    competing, details = bridge._inspect_cmd_vel_publishers()
    assert competing is True
    assert "duplicate endpoint" in (details or "")

    # Scenario 3: Graph returns foreign node name
    mock_node.get_publishers_info_by_topic.return_value = [
        FakeEndpoint(node_name="agv_bridge_test", node_namespace="/agv_teleop"),
        FakeEndpoint(node_name="teleop_twist_joy", node_namespace="/"),
    ]
    competing, details = bridge._inspect_cmd_vel_publishers()
    assert competing is True
    assert "teleop_twist_joy" in (details or "")

    # Scenario 4: Fail closed on graph exception
    mock_node.get_publishers_info_by_topic.side_effect = RuntimeError("RCL graph timeout")
    competing, details = bridge._inspect_cmd_vel_publishers()
    assert competing is True
    assert "ROS graph inspection exception" in (details or "")


# ---------------------------------------------------------------------------
# 6. TF Age Bounds [0.0, 1.0) Validation
# ---------------------------------------------------------------------------

def test_tf_age_bounds():
    bridge = MobileRosBridge(dry_run=False)

    mock_node = MagicMock()
    mock_clock = MagicMock()
    # ROS clock now is 100.0s
    mock_clock.now.return_value.to_msg.return_value = MagicMock(sec=100, nanosec=0)
    mock_node.get_clock.return_value = mock_clock
    mock_node.get_name.return_value = "test_node"
    mock_node.get_namespace.return_value = "/teleop"

    mock_tf_buffer = MagicMock()
    mock_tf_buffer.can_transform.return_value = True

    bridge.node = mock_node
    bridge.tf_buffer = mock_tf_buffer

    # Sub-case A: Negative TF age (stamp 100.5s > clock 100.0s) -> REJECTED
    t_future = MagicMock()
    t_future.header.stamp = MagicMock(sec=100, nanosec=500_000_000)
    mock_tf_buffer.lookup_transform.return_value = t_future

    with patch.object(bridge, "_inspect_cmd_vel_publishers", return_value=(False, None)):
        # Run one tick of health check manually
        bridge._running = True
        th = threading.Thread(target=bridge._health_worker)
        th.start()
        time.sleep(0.05)
        bridge._running = False
        th.join()

    # Pose frame should NOT have been updated to "map"
    assert bridge.get_pose() is None or bridge.get_pose()["frame"] != "map"

    # Sub-case B: Stale TF age (stamp 98.0s, age 2.0s >= 1.0s) -> REJECTED
    t_stale = MagicMock()
    t_stale.header.stamp = MagicMock(sec=98, nanosec=0)
    mock_tf_buffer.lookup_transform.return_value = t_stale

    bridge._running = True
    th = threading.Thread(target=bridge._health_worker)
    th.start()
    time.sleep(0.05)
    bridge._running = False
    th.join()

    assert bridge.get_pose() is None or bridge.get_pose()["frame"] != "map"

    # Sub-case C: Fresh TF (stamp 99.8s, age 0.2s: 0.0 <= 0.2 < 1.0) -> ACCEPTED
    t_fresh = MagicMock()
    t_fresh.header.stamp = MagicMock(sec=99, nanosec=800_000_000)
    t_fresh.transform.translation = MagicMock(x=1.23, y=4.56)
    t_fresh.transform.rotation = MagicMock(x=0.0, y=0.0, z=0.0, w=1.0)
    mock_tf_buffer.lookup_transform.return_value = t_fresh

    bridge._running = True
    th = threading.Thread(target=bridge._health_worker)
    th.start()
    time.sleep(0.05)
    bridge._running = False
    th.join()

    pose = bridge.get_pose()
    assert pose is not None
    assert pose["frame"] == "map"
    assert pose["x"] == 1.23
    assert pose["y"] == 4.56


# ---------------------------------------------------------------------------
# 7. Orderly Shutdown: Join Before Destroy
# ---------------------------------------------------------------------------

def test_shutdown_order_join_before_destroy():
    bridge = MobileRosBridge(dry_run=True)

    execution_order = []

    mock_executor = MagicMock()
    mock_executor.shutdown.side_effect = lambda: execution_order.append("executor_shutdown")

    mock_node = MagicMock()
    mock_node.destroy_node.side_effect = lambda: execution_order.append("destroy_node")

    mock_thread = MagicMock()
    mock_thread.is_alive.return_value = True
    mock_thread.join.side_effect = lambda timeout=None: execution_order.append("thread_join")

    bridge.executor = mock_executor
    bridge.node = mock_node
    bridge.spin_thread = mock_thread
    bridge.pub_thread = None
    bridge.health_thread = None

    bridge.shutdown()

    # Verify execution sequence: executor shutdown -> thread join -> destroy node
    assert execution_order == ["executor_shutdown", "thread_join", "destroy_node"]


# ---------------------------------------------------------------------------
# 8. Camera: Shared Producer, Cached Status, Stale Age, Consumer Independence
# ---------------------------------------------------------------------------

def test_camera_cached_status_and_stale_age():
    from Tier3_RaspberryPi_Robot.robot.mobile_teleop.camera import MobileCamera

    cam = MobileCamera(test_mode=True, max_frame_age_s=1.0)
    # Initial state: no frames
    status = cam.get_status()
    assert status["available"] is False
    avail, err = cam.check_available()
    assert avail is False

    # Inject frame
    fake_jpeg = b"\xff\xd8\xff\xe0\x00\x10JFIF"
    now = time.monotonic()
    with cam._lock:
        cam._last_jpeg = fake_jpeg
        cam._last_frame_time = now
        cam._is_available = True
        cam._error = None

    status = cam.get_status()
    assert status["available"] is True
    assert status["frame_age_s"] is not None
    assert status["frame_age_s"] >= 0.0
    avail, err = cam.check_available()
    assert avail is True
    assert err is None

    # Stale frame age > max_frame_age_s
    with cam._lock:
        cam._last_frame_time = now - 1.5

    status = cam.get_status()
    assert status["available"] is False
    assert "stale" in (status["error"] or "").lower()
    avail, err = cam.check_available()
    assert avail is False
    assert "stale" in (err or "").lower()


def test_camera_multiple_consumers_stream_shared_frames():
    from Tier3_RaspberryPi_Robot.robot.mobile_teleop.camera import MobileCamera

    cam = MobileCamera(test_mode=True, target_fps=30.0)
    cam._running = True

    consumer1_frames = []
    consumer2_frames = []

    def consume(target_list, count=2):
        gen = cam.generate_mjpeg_stream()
        for chunk in gen:
            target_list.append(chunk)
            if len(target_list) >= count:
                break

    t1 = threading.Thread(target=consume, args=(consumer1_frames, 2))
    t2 = threading.Thread(target=consume, args=(consumer2_frames, 2))
    t1.start()
    t2.start()

    # Emit frame 1
    fake_jpeg1 = b"frame1_bytes"
    with cam._lock:
        cam._last_jpeg = fake_jpeg1
        cam._last_frame_time = time.monotonic()
        cam._is_available = True
    cam._new_frame_event.set()
    time.sleep(0.05)

    # Emit frame 2
    fake_jpeg2 = b"frame2_bytes"
    with cam._lock:
        cam._last_jpeg = fake_jpeg2
        cam._last_frame_time = time.monotonic()
    cam._new_frame_event.set()

    t1.join(timeout=1.0)
    t2.join(timeout=1.0)
    cam.shutdown()

    assert len(consumer1_frames) == 2
    assert len(consumer2_frames) == 2
    assert b"frame1_bytes" in consumer1_frames[0]
    assert b"frame1_bytes" in consumer2_frames[0]
    assert b"frame2_bytes" in consumer1_frames[1]
    assert b"frame2_bytes" in consumer2_frames[1]


# ---------------------------------------------------------------------------
# 9. Audio: Finalized Download Exclusion & Wave Validation
# ---------------------------------------------------------------------------

def _create_test_wav(filepath: str, duration_sec: float = 0.1) -> None:
    import struct
    import wave
    with wave.open(filepath, "wb") as wf:
        wf.setnchannels(1)
        wf.setsampwidth(2)
        wf.setframerate(44100)
        nframes = int(44100 * duration_sec)
        data = struct.pack(f"<{nframes}h", *([0] * nframes))
        wf.writeframes(data)


def test_audio_excludes_current_file_and_validates_wave(tmp_path):
    from Tier3_RaspberryPi_Robot.robot.mobile_teleop.audio import AudioRecorder, is_valid_wav_file

    audio_dir = tmp_path / "audio"
    audio_dir.mkdir()

    recorder = AudioRecorder(audio_dir=str(audio_dir))

    # 1. Zero recordings -> get_latest_recording_path returns None
    assert recorder.get_latest_recording_path() is None
    status = recorder.get_status()
    assert status["download_available"] is False

    # 2. Corrupt / non-WAV file (size > 44 bytes but invalid header) -> rejected
    corrupt_file = audio_dir / "robot_mic_corrupt.wav"
    corrupt_file.write_bytes(b"A" * 100)
    assert is_valid_wav_file(str(corrupt_file)) is False
    assert recorder.get_latest_recording_path() is None

    # 3. Create valid finalized WAV 1
    valid_file1 = str(audio_dir / "robot_mic_100_abc1.wav")
    _create_test_wav(valid_file1, duration_sec=0.1)
    assert is_valid_wav_file(valid_file1) is True

    # Latest should be valid_file1
    assert recorder.get_latest_recording_path() == valid_file1
    assert recorder.get_status()["download_available"] is True

    # 4. Now simulate an active in-flight recording session (_current_file)
    active_in_flight = str(audio_dir / "robot_mic_200_active.wav")
    _create_test_wav(active_in_flight, duration_sec=0.2)  # valid wav on disk while being written

    with recorder._lock:
        recorder._proc = MagicMock()
        recorder._proc.poll.return_value = None  # in flight
        recorder._current_file = active_in_flight
        recorder._latest_recording_file = None  # simulate fallback scan

    # In-flight file must be strictly excluded from download fallback
    download_target = recorder.get_latest_recording_path()
    assert download_target == valid_file1
    assert download_target != active_in_flight
