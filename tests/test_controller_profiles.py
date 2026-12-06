import json
from starlette.testclient import TestClient
from Tier3_RaspberryPi_Robot.robot.mobile_teleop.config import MobileTeleopConfig
from Tier3_RaspberryPi_Robot.robot.mobile_teleop.server import create_app


def profile():
    return {'name': 'G8 của tôi', 'mapping': {'device': json.dumps(['GameSir-G8', '', 4, 17], separators=(',', ':')),
        'x': 0, 'y': 1, 'yaw': 2, 'xSign': 1, 'ySign': 1, 'yawSign': 1,
        'rt': {'kind': 'button', 'index': 7, 'rest': 0, 'full': 1}, 'stop': 1}}


def test_profiles_persist_across_app_restart_and_require_auth(tmp_path):
    cfg = MobileTeleopConfig(pin='123456', dry_run=True, audio_dir=str(tmp_path / 'audio'), controller_profiles_path=str(tmp_path / 'profiles.json'))
    with TestClient(create_app(cfg)) as c:
        assert c.get('/api/mobile/controller-profiles').status_code == 401
        c.post('/api/mobile/login', json={'pin': '123456'})
        assert c.put('/api/mobile/controller-profiles', json=profile()).status_code == 409
        c.post('/api/mobile/lease')
        assert c.put('/api/mobile/controller-profiles', json=profile()).status_code == 200
        assert c.get('/api/mobile/controller-profiles').headers['cache-control'] == 'no-store'
        assert c.put('/api/mobile/controller-profiles', content='x' * 8193).status_code == 413
        bad = profile(); bad['mapping']['stop'] = 7
        assert c.put('/api/mobile/controller-profiles', json=bad).status_code == 422
        assert c.put('/api/mobile/controller-profiles', json=profile(), headers={'origin': 'http://evil.test'}).status_code == 403
    with TestClient(create_app(cfg)) as c:
        c.post('/api/mobile/login', json={'pin': '123456'})
        assert c.get('/api/mobile/controller-profiles').json()['profiles'] == [profile()]
        c.post('/api/mobile/lease'); c.app.state.set_test_stack_ready(True)
        c.post('/api/mobile/resume')
        assert c.put('/api/mobile/controller-profiles', json=profile()).status_code == 409


def test_corrupt_profile_file_is_not_silently_overwritten(tmp_path):
    path = tmp_path / 'profiles.json'; path.write_text('invalid json')
    cfg = MobileTeleopConfig(pin='123456', dry_run=True, controller_profiles_path=str(path))
    with TestClient(create_app(cfg)) as c:
        c.post('/api/mobile/login', json={'pin': '123456'}); c.post('/api/mobile/lease')
        assert c.get('/api/mobile/controller-profiles').status_code == 503
        assert c.put('/api/mobile/controller-profiles', json=profile()).status_code == 503
    assert path.read_text() == 'invalid json'
