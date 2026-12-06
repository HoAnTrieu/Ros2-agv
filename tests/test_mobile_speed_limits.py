from starlette.testclient import TestClient
from Tier3_RaspberryPi_Robot.robot.mobile_teleop.config import MobileTeleopConfig
from Tier3_RaspberryPi_Robot.robot.mobile_teleop.server import create_app
from Tier3_RaspberryPi_Robot.robot.mobile_teleop.lease import LeaseController


def test_new_default_planar_cap_and_unchanged_watchdog():
    config = MobileTeleopConfig()
    assert config.max_speed_linear == .30
    assert config.max_speed_angular == .45
    assert config.cmd_timeout_s == .25
    ctrl = LeaseController()
    assert ctrl.max_speed_linear == .30


def test_rest_accepts_lateral_above_old_cap_and_rejects_excess(tmp_path):
    with TestClient(create_app(MobileTeleopConfig(pin='123456', dry_run=True, audio_dir=str(tmp_path)))) as c:
        c.post('/api/mobile/login', json={'pin':'123456'})
        c.post('/api/mobile/lease')
        c.app.state.set_test_stack_ready(True)
        epoch = c.post('/api/mobile/resume').json()['control_epoch']
        assert c.post('/api/mobile/cmd',json=dict(vx=0,vy=.25,wz=.1,seq=1,epoch=epoch)).status_code == 200
        assert c.post('/api/mobile/cmd',json=dict(vx=.25,vy=.25,wz=0,seq=2,epoch=epoch)).status_code == 400
        assert c.post('/api/mobile/cmd',json=dict(vx=0,vy=0,wz=.46,seq=3,epoch=epoch)).status_code == 400


def test_stream_uses_same_planar_ceiling(tmp_path):
    with TestClient(create_app(MobileTeleopConfig(pin='123456', dry_run=True, audio_dir=str(tmp_path)))) as c:
        c.post('/api/mobile/login', json={'pin':'123456'})
        c.post('/api/mobile/lease')
        c.app.state.set_test_stack_ready(True)
        with c.websocket_connect('/api/mobile/control', headers={'origin':'http://testserver'}) as ws:
            ticket = ws.receive_json()['ticket']
            epoch = c.post('/api/mobile/resume').json()['control_epoch']
            ws.send_json(dict(vx=0,vy=.25,wz=0,seq=1,epoch=epoch,ticket=ticket))
            for _ in range(30):
                result = ws.receive_json()
                if result.get('seq') == 1:
                    break
            assert result['status'] == 'accepted'
            assert result['command']['vy'] == .25
            ws.send_json(dict(vx=.25,vy=.25,wz=0,seq=2,epoch=epoch,ticket=result['ticket']))
            for _ in range(30):
                result = ws.receive_json()
                if result.get('seq') == 2:
                    break
            assert result['status'] == 'rejected'
            # Rejection does not refresh or replace the last valid command;
            # browser rejection handling and independent watchdog latch STOP.
            assert result['command']['vy'] == .25
