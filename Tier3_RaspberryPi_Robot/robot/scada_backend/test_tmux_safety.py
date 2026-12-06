"""Safety tests for shell arguments built by the SCADA tmux supervisor."""

import pytest

from Tier3_RaspberryPi_Robot.robot.scada_backend import tmux_supervisor as ts
from Tier3_RaspberryPi_Robot.robot.scada_backend.tmux_supervisor import (
    TmuxSupervisor,
    sanitize_floor_name,
    sanitize_map_arg,
)


@pytest.mark.parametrize(
    "raw",
    [
        "san_moi",
        "san_gym",
        "san-gach-men",
    ],
)
def test_valid_floor_names_pass(raw):
    assert sanitize_floor_name(raw) == raw


@pytest.mark.parametrize(
    "raw",
    [
        "",
        "san moi",
        "san; reboot",
        "san$(id)",
        "san`id`",
        "san\nrm -rf /",
        "../etc/passwd",
        "x" * 65,
    ],
)
def test_invalid_floor_names_are_rejected(raw):
    assert sanitize_floor_name(raw) == "san_moi"


@pytest.mark.parametrize(
    "raw",
    ["map", "phong khach", "phòng_khách", "a-b_c.1"],
)
def test_valid_map_names_pass(raw):
    assert sanitize_map_arg(raw) == raw


@pytest.mark.parametrize(
    "raw",
    ["", "map; reboot", "$(id)", "`id`", "a/b", "a\nb", "x" * 121],
)
def test_invalid_map_names_are_dropped(raw):
    assert sanitize_map_arg(raw) == ""


class _Result:
    returncode = 0
    stdout = ""
    stderr = ""


def _record_dispatch(monkeypatch, tmp_path):
    calls = []

    def fake_run(*args, **kwargs):
        command = args[0] if args else kwargs.get("args", "")
        calls.append(str(command))
        return _Result()

    monkeypatch.setattr(ts.subprocess, "run", fake_run)
    monkeypatch.setattr(ts.time, "sleep", lambda *_: None)
    monkeypatch.setenv("AGV_MAP_DIR", str(tmp_path))
    return TmuxSupervisor(), calls


def _dispatch_text(calls):
    """Forward only tmux stack-dispatch commands, not cleanup kills."""
    wanted = ("new-session", "send-keys", "split-window")
    return "\n".join(call for call in calls if any(token in call for token in wanted))


def test_nav2_dispatch_is_one_stack_without_teleop(monkeypatch, tmp_path):
    supervisor, calls = _record_dispatch(monkeypatch, tmp_path)

    result = supervisor.start_nav2("phong")

    dispatch = _dispatch_text(calls)
    assert "ros2 launch mecanum_base agv_nav2.launch.py" in dispatch
    assert dispatch.count("ros2 launch") == 1, dispatch
    assert "ros2 run" not in dispatch, dispatch
    assert "teleop_gamepad" not in dispatch, dispatch
    assert "split-window" not in dispatch, dispatch
    assert "teleop" not in result["message"].lower(), result["message"]
    assert "gamepad" not in result["message"].lower(), result["message"]


def test_mapping_dispatch_keeps_its_teleop_pane(monkeypatch, tmp_path):
    supervisor, calls = _record_dispatch(monkeypatch, tmp_path)

    supervisor.start_slam_mapping()

    dispatch = _dispatch_text(calls)
    assert "ros2 launch mecanum_base agv_slam.launch.py" in dispatch
    assert "teleop_gamepad" in dispatch, dispatch
    assert "split-window" in dispatch, dispatch
