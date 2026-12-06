"""Blocking process inspection must never delay software STOP on the ASGI loop."""
import asyncio
import threading
import time

import httpx

from Tier3_RaspberryPi_Robot.robot.mobile_teleop.config import MobileTeleopConfig
from Tier3_RaspberryPi_Robot.robot.mobile_teleop.server import create_app
from Tier3_RaspberryPi_Robot.robot.mobile_teleop.process_manager import ProcessManager


def test_process_health_cache_starts_after_inspection(monkeypatch):
    from types import SimpleNamespace
    clock = [10.0]
    calls = []
    monkeypatch.setattr('Tier3_RaspberryPi_Robot.robot.mobile_teleop.process_manager.time.monotonic', lambda: clock[0])
    monkeypatch.setattr('Tier3_RaspberryPi_Robot.robot.mobile_teleop.process_manager.shutil.which', lambda _: '/usr/bin/tmux')
    def run(cmd, **kwargs):
        calls.append(cmd)
        clock[0] += 0.3
        return SimpleNamespace(returncode=0, stdout='123' if cmd[1]=='list-panes' else '0')
    monkeypatch.setattr('Tier3_RaspberryPi_Robot.robot.mobile_teleop.process_manager.subprocess.run', run)
    pm = ProcessManager()
    pm._current_mode = 'mapping'
    assert pm.is_managed_session_alive()
    assert pm.is_managed_session_alive()
    assert len(calls) == 3, 'Slow inspection immediately expired its own cache'


def test_slow_status_does_not_block_stop(monkeypatch, tmp_path):
    entered = threading.Event()

    def slow_inspection(self):
        entered.set()
        time.sleep(0.5)
        return False, None

    monkeypatch.setattr(ProcessManager, 'check_competing_sources', slow_inspection)
    app = create_app(MobileTeleopConfig(pin='123456', dry_run=True, audio_dir=str(tmp_path)))

    async def scenario():
        async with httpx.AsyncClient(transport=httpx.ASGITransport(app=app), base_url='http://robot') as client:
            assert (await client.post('/api/mobile/login', json={'pin':'123456'})).status_code == 200
            status = asyncio.create_task(client.get('/api/mobile/status'))
            start = time.monotonic()
            # Polling the thread event also measures event-loop starvation.
            while not entered.is_set():
                await asyncio.sleep(0.001)
            stop = await client.post('/api/mobile/stop', json={})
            elapsed = time.monotonic() - start
            await status
            assert stop.status_code == 200
            assert elapsed < 0.3, f'STOP blocked by process inspection for {elapsed:.3f}s'

    asyncio.run(scenario())
