import time

import pytest
from starlette.testclient import TestClient
from starlette.websockets import WebSocketDisconnect

from Tier3_RaspberryPi_Robot.robot.mobile_teleop.config import MobileTeleopConfig
from Tier3_RaspberryPi_Robot.robot.mobile_teleop.server import create_app
from Tier3_RaspberryPi_Robot.robot.mobile_teleop.lease import LeaseController


@pytest.fixture
def client(tmp_path):
    with TestClient(create_app(MobileTeleopConfig(pin='123456', dry_run=True, audio_dir=str(tmp_path)))) as c:
        c.post('/api/mobile/login', json={'pin': '123456'})
        c.post('/api/mobile/lease')
        c.app.state.set_test_stack_ready(True)
        yield c


def reply(ws, seq):
    for _ in range(30):
        data = ws.receive_json()
        if data.get('seq') == seq:
            return data
    pytest.fail('No command result')


def test_stream_continuous_diagonal_and_disconnect_stop(client):
    with client.websocket_connect('/api/mobile/control', headers={'origin': 'http://testserver'}) as ws:
        ticket = ws.receive_json()['ticket']
        epoch = client.post('/api/mobile/resume').json()['control_epoch']
        for seq in range(1, 9):
            ws.send_json(dict(vx=.02, vy=.02, wz=.01, seq=seq, epoch=epoch, ticket=ticket))
            data = reply(ws, seq)
            assert data['status'] == 'accepted'
            assert data['control_epoch'] == epoch
            ticket = data['ticket']
            time.sleep(.04)
    status = client.get('/api/mobile/status').json()
    assert status['stopped'] is True
    assert status['stop_reason'] == 'control_disconnected'
    assert status['command'] == dict(vx=0, vy=0, wz=0)


def test_stream_discards_old_idle_frame_without_latching_stop(client):
    with client.websocket_connect('/api/mobile/control', headers={'origin': 'http://testserver'}) as ws:
        ticket = ws.receive_json()['ticket']
        epoch = client.post('/api/mobile/resume').json()['control_epoch']
        time.sleep(.6)
        ws.send_json(dict(vx=.02, vy=0, wz=0, seq=1, epoch=epoch, ticket=ticket))
        result = reply(ws, 1)
        assert result['status'] == 'discarded'
        assert result['stopped'] is False
        assert result['command'] == dict(vx=0, vy=0, wz=0)
        ws.send_json(dict(vx=.02, vy=0, wz=0, seq=2, epoch=epoch, ticket=result['ticket']))
        assert reply(ws, 2)['status'] == 'accepted'


def test_stream_ticket_not_evicted_by_ack_burst(client):
    with client.websocket_connect('/api/mobile/control', headers={'origin': 'http://testserver'}) as ws:
        ticket = ws.receive_json()['ticket']
        epoch = client.post('/api/mobile/resume').json()['control_epoch']
        for seq in range(1, 12):
            ws.send_json(dict(vx=0, vy=0, wz=0, seq=seq, epoch=epoch, ticket=ticket))
            assert reply(ws, seq)['status'] == 'accepted'


def test_ticket_round_trip_budget_independent_of_motion_watchdog(client):
    with client.websocket_connect('/api/mobile/control', headers={'origin': 'http://testserver'}) as ws:
        ticket = ws.receive_json()['ticket']
        epoch = client.post('/api/mobile/resume').json()['control_epoch']
        time.sleep(.3)
        ws.send_json(dict(vx=0, vy=0, wz=0, seq=1, epoch=epoch, ticket=ticket))
        assert reply(ws, 1)['status'] == 'accepted'


def test_stream_heartbeat_keeps_lease_without_enabling_motion(client):
    with client.websocket_connect('/api/mobile/control', headers={'origin': 'http://testserver'}) as ws:
        ws.receive_json()
        for _ in range(6):
            ws.send_json({'type': 'heartbeat'})
            time.sleep(.2)
        # More than the 1s lease interval, no REST heartbeat involved.
        status = client.get('/api/mobile/status').json()
        assert status['lease_owned'] is True
        assert status['stopped'] is True
        assert status['command'] == dict(vx=0, vy=0, wz=0)


@pytest.mark.parametrize('origin', ['http://evil.test', 'https://testserver', None])
def test_stream_requires_same_origin(client, origin):
    with pytest.raises(WebSocketDisconnect):
        with client.websocket_connect('/api/mobile/control', headers={'origin': origin} if origin else {}):
            pytest.fail('Untrusted stream accepted')


def test_stream_requires_session(tmp_path):
    with TestClient(create_app(MobileTeleopConfig(pin='123456', dry_run=True, audio_dir=str(tmp_path)))) as c:
        with pytest.raises(WebSocketDisconnect):
            with c.websocket_connect('/api/mobile/control', headers={'origin': 'http://testserver'}):
                pytest.fail('Unauthenticated stream accepted')


def test_snapshot_expires_atomically_and_reports_watchdog():
    lease = LeaseController()
    lease.set_stack_ready(True)
    lease.acquire_lease('owner')
    epoch = lease.resume('owner')[2]
    lease.accept_cmd('owner', .01, 0, 0, 1, epoch)
    snapshot = lease.snapshot('owner', now=time.monotonic() + .3)
    assert snapshot['stopped'] is True
    assert snapshot['stop_reason'] == 'command_timeout'
    assert snapshot['control_epoch'] == epoch + 1
    assert snapshot['command']['vx'] == 0


def test_stream_strict_sequence_epoch_and_reconnect_never_resumes(client):
    with client.websocket_connect('/api/mobile/control', headers={'origin': 'http://testserver'}) as ws:
        ticket = ws.receive_json()['ticket']
        epoch = client.post('/api/mobile/resume').json()['control_epoch']
        frame = dict(vx=.02, vy=0, wz=0, seq=1, epoch=epoch, ticket=ticket)
        ws.send_json(frame)
        assert reply(ws, 1)['status'] == 'accepted'
        ws.send_json(frame)
        assert 'seq' in reply(ws, 1)['error']
        frame.update(seq=2, epoch=epoch-1)
        ws.send_json(frame)
        assert 'epoch' in reply(ws, 2)['error']
    with client.websocket_connect('/api/mobile/control', headers={'origin': 'http://testserver'}) as ws:
        ready = ws.receive_json()
        assert ready['stopped'] is True
        frame.update(seq=3, epoch=ready['control_epoch'], ticket=ready['ticket'])
        ws.send_json(frame)
        assert reply(ws, 3)['status'] == 'rejected'
