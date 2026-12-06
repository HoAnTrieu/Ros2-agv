"""Launcher contract tests; never access the robot or real process signals."""
import types
from pathlib import Path
from unittest.mock import Mock

import pytest

SCRIPT = Path(__file__).resolve().parents[1] / 'Tier3_RaspberryPi_Robot/robot/UI-AGV-MAPPING.sh'


def launcher():
    assert SCRIPT.exists(), 'Missing one-shot UI-AGV-MAPPING.sh launcher'
    text = SCRIPT.read_text(encoding='utf-8')
    code = text.split("<<'PYTHON'\n", 1)[1].rsplit('\nPYTHON', 1)[0]
    module = types.ModuleType('mapping_launcher_test')
    exec(compile(code, str(SCRIPT), 'exec'), module.__dict__)
    return module


def prepare(monkeypatch, tmp_path, running=False):
    m = launcher()
    (tmp_path / 'start_mobile_teleop.sh').touch()
    monkeypatch.setenv('HOME', str(tmp_path))
    m.require_tools = Mock()
    m.session_exists = Mock(side_effect=lambda name: running)
    m.gateway_responding = Mock(return_value=running)
    m.authenticate = Mock(return_value=object())
    m.request = Mock(return_value={'stopped': True, 'owned': True})
    m.stop_session = Mock()
    m.assert_port_free = Mock()
    m.start_gateway = Mock()
    m.wait_gateway = Mock()
    m.wait_ready = Mock(return_value=True)
    # Replace the launcher's binding, not the shared time module used by other tests.
    m.time = types.SimpleNamespace(sleep=Mock(), monotonic=m.time.monotonic)
    return m


@pytest.mark.parametrize('running', [False, True])
def test_start_and_restart_end_in_mapping_without_resume(monkeypatch, tmp_path, running):
    m = prepare(monkeypatch, tmp_path, running)
    m.run(tmp_path)
    calls = [(c.args[1], c.args[2] if len(c.args) > 2 else None) for c in m.request.call_args_list]
    assert ('mode', {'mode': 'mapping'}) in calls
    assert not any(path in ('resume', 'cmd') for path, _ in calls)
    m.start_gateway.assert_called_once_with(tmp_path)
    if running:
        assert calls[0] == ('stop', {})
    m.stop_session.assert_any_call('agv_mobile')


def test_stop_failure_does_not_kill_or_restart(monkeypatch, tmp_path):
    m = prepare(monkeypatch, tmp_path, True)
    m.request.side_effect = RuntimeError('STOP rejected')
    with pytest.raises(RuntimeError, match='STOP rejected'):
        m.run(tmp_path)
    m.stop_session.assert_not_called()
    m.start_gateway.assert_not_called()


def test_foreign_gateway_is_not_touched(monkeypatch, tmp_path):
    m = prepare(monkeypatch, tmp_path)
    m.gateway_responding.return_value = True
    with pytest.raises(RuntimeError, match='mobile_gateway'):
        m.run(tmp_path)
    m.authenticate.assert_not_called()
    m.stop_session.assert_not_called()


def test_failed_stack_teardown_never_starts_second_stack(monkeypatch, tmp_path):
    m = prepare(monkeypatch, tmp_path, True)
    m.stop_session.side_effect = RuntimeError('process remains')
    with pytest.raises(RuntimeError, match='process remains'):
        m.run(tmp_path)
    m.start_gateway.assert_not_called()


def test_readiness_timeout_is_not_reported_as_success(monkeypatch, tmp_path):
    m = prepare(monkeypatch, tmp_path)
    m.wait_ready.return_value = False
    with pytest.raises(RuntimeError, match='STOP'):
        m.run(tmp_path)
    assert any(c.args[1] == 'stop' for c in m.request.call_args_list)
