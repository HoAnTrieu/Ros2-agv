from Tier3_RaspberryPi_Robot.robot.mobile_teleop.lease import LeaseController


def test_confirmed_zero_does_not_require_resume_again(monkeypatch):
    clock = [100.0]
    monkeypatch.setattr('time.monotonic', lambda: clock[0])
    ctrl = LeaseController()
    assert ctrl.acquire_lease('operator')
    ctrl.set_stack_ready(True)
    ok, _, epoch = ctrl.resume('operator')
    assert ok
    assert ctrl.accept_cmd('operator', .05, 0, 0, 1, epoch)[0]
    assert ctrl.accept_cmd('operator', 0, 0, 0, 2, epoch)[0]
    clock[0] += .4
    assert ctrl.heartbeat('operator')
    assert ctrl.get_active_command() == {'vx': 0.0, 'vy': 0.0, 'wz': 0.0}
    assert not ctrl.is_stopped()
    assert ctrl.accept_cmd('operator', .05, 0, 0, 3, epoch)[0]
    clock[0] += .3
    assert ctrl.get_active_command() == {'vx': 0.0, 'vy': 0.0, 'wz': 0.0}
    assert ctrl.is_stopped()
