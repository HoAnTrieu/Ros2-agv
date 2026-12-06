#!/usr/bin/env python3
"""Contract tests for the standalone Nav2 launcher.

No robot, ROS, serial device or real ``ros2`` command is used. A fake ``ros2``
on PATH records its argv, and the script is exercised with absent hardware.
"""

import os
import pathlib
import shutil
import subprocess

import pytest

SCRIPT = pathlib.Path(__file__).resolve().parent / "start_nav2.sh"


def find_bash():
    candidates = []
    if os.name == "nt":
        candidates.extend(
            [
                r"C:\Program Files\Git\bin\bash.exe",
                r"C:\Program Files\Git\usr\bin\bash.exe",
            ]
        )
    candidates.append(shutil.which("bash"))
    for candidate in candidates:
        if not candidate or not os.path.exists(candidate):
            continue
        # WSL bash mangles Windows-style script paths; only use a native bash.
        if os.name == "nt" and "system32" in candidate.lower():
            continue
        try:
            result = subprocess.run(
                [candidate, "-c", "printf ok"], capture_output=True, text=True, timeout=5
            )
        except Exception:
            continue
        if result.returncode == 0 and result.stdout == "ok":
            return candidate
    pytest.skip("bash is not available")


def norm(path):
    return str(path).replace("\\", "/")


def write_map(path: pathlib.Path, image="map.pgm", make_image=True):
    path.write_text(
        "image: {}\nresolution: 0.05\norigin: [0, 0, 0]\n"
        "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n".format(image),
        encoding="utf-8",
    )
    if make_image:
        (path.parent / image).write_bytes(b"P5\n1 1\n255\n\xff")
    return path


def setup_env(tmp_path, map_dir=None):
    bindir = tmp_path / "bin"
    bindir.mkdir()
    args_file = tmp_path / "ros2-args.txt"
    fake = bindir / "ros2"
    fake.write_text(
        "#!/usr/bin/env bash\n"
        "printf '%s\\n' \"$@\" > \"$NAV2_ARGS_FILE\"\n"
        "printf '%s\\n' \"${ROS_DOMAIN_ID:-unset}\" > \"$NAV2_ENV_FILE\"\n",
        encoding="utf-8",
    )
    fake.chmod(0o755)
    env = os.environ.copy()
    env.update(
        {
            "PATH": str(bindir) + os.pathsep + env.get("PATH", ""),
            "HOME": str(tmp_path / "home"),
            "AGV_WS": str(tmp_path / "ws"),
            "AGV_MAP_DIR": str(map_dir or (tmp_path / "maps")),
            "NAV2_ARGS_FILE": str(args_file),
            "NAV2_ENV_FILE": str(tmp_path / "ros2-env.txt"),
            "ROS_DISTRO": "humble",  # caller already sourced ROS; do not source /opt
            "CYCLONEDDS_URI": "",
        }
    )
    return env, args_file


def run_script(tmp_path, *args, map_dir=None, extra_env=None):
    env, args_file = setup_env(tmp_path, map_dir=map_dir)
    env.pop("ROS_DOMAIN_ID", None)
    env.update(extra_env or {})
    result = subprocess.run(
        [find_bash(), str(SCRIPT), *args],
        cwd=str(tmp_path),
        env=env,
        capture_output=True,
        text=True,
        timeout=30,
    )
    return result, args_file, tmp_path / "ros2-env.txt"


# ---------------------------------------------------------------------------
# Static safety contract: no second /cmd_vel owner, no broad process control
# ---------------------------------------------------------------------------
def test_script_does_not_start_teleop_or_kill_processes():
    text = SCRIPT.read_text(encoding="utf-8")
    for forbidden in ("teleop_gamepad", "pkill", "killall", "sudo", "systemctl",
                      "tmux", "unbind"):
        assert forbidden not in text, "start_nav2.sh must not contain %r" % forbidden


# ---------------------------------------------------------------------------
# Argument / map validation
# ---------------------------------------------------------------------------
def test_missing_argument_is_explicit_and_does_not_launch(tmp_path):
    result, args_file, env_file = run_script(tmp_path)
    assert result.returncode == 2
    assert "Missing map" in result.stderr
    assert not args_file.exists()


def test_unknown_map_is_explicit_and_does_not_fall_back(tmp_path):
    maps = tmp_path / "maps"
    maps.mkdir()
    write_map(maps / "available.yaml")
    result, args_file, env_file = run_script(tmp_path, "missing", map_dir=maps)
    assert result.returncode == 1
    assert "Map not found" in result.stderr
    assert "available" in result.stderr
    assert not args_file.exists()


def test_map_without_image_entry_is_rejected(tmp_path):
    maps = tmp_path / "maps"
    maps.mkdir()
    (maps / "noimage.yaml").write_text("resolution: 0.05\n", encoding="utf-8")
    result, args_file, env_file = run_script(tmp_path, "noimage", map_dir=maps)
    assert result.returncode == 1
    assert "Invalid map" in result.stderr
    assert not args_file.exists()


def test_map_with_missing_image_is_rejected(tmp_path):
    maps = tmp_path / "maps"
    maps.mkdir()
    write_map(maps / "broken.yaml", make_image=False)
    result, args_file, env_file = run_script(tmp_path, "broken", map_dir=maps)
    assert result.returncode == 1
    assert "image" in result.stderr.lower()
    assert not args_file.exists()


# ---------------------------------------------------------------------------
# Happy path: exactly one Nav2 launch, correct map, env passthrough
# ---------------------------------------------------------------------------
def test_map_name_is_resolved_and_launches_only_nav2(tmp_path):
    maps = tmp_path / "maps"
    maps.mkdir()
    map_file = write_map(maps / "phong.yaml")
    result, args_file, env_file = run_script(tmp_path, "phong", map_dir=maps)
    assert result.returncode == 0, result.stderr
    argv = args_file.read_text(encoding="utf-8").splitlines()
    assert argv[:3] == ["launch", "mecanum_base", "agv_nav2.launch.py"]
    assert norm(argv[3]) == "map:={}".format(norm(map_file))
    assert env_file.read_text(encoding="utf-8").strip() == "42"


def test_absolute_map_path_is_accepted(tmp_path):
    maps = tmp_path / "maps"
    maps.mkdir()
    map_file = write_map(maps / "abs.yaml")
    result, args_file, env_file = run_script(tmp_path, str(map_file), map_dir=maps)
    assert result.returncode == 0, result.stderr
    argv = args_file.read_text(encoding="utf-8").splitlines()
    assert argv[-1] == "map:={}".format(map_file)


def test_map_directory_and_domain_from_environment(tmp_path):
    custom = tmp_path / "custom-maps"
    custom.mkdir()
    map_file = write_map(custom / "floor.yaml")
    result, args_file, env_file = run_script(
        tmp_path, "floor", map_dir=custom, extra_env={"ROS_DOMAIN_ID": "7"}
    )
    assert result.returncode == 0, result.stderr
    assert env_file.read_text(encoding="utf-8").strip() == "7"
    assert norm(args_file.read_text(encoding="utf-8").splitlines()[-1]) == "map:={}".format(norm(map_file))
